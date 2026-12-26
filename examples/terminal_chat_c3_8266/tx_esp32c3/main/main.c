/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/*
 * Ví dụ Terminal Chat TX (ESP32-C3, COM9 @ 115200 baud) -> RX (ESP8266EX, COM11 @ 230400 baud).
 *
 * Chức năng:
 *   - Nhập một chuỗi bất kỳ trên terminal TX rồi nhấn Enter để gửi qua 2 dây Data-Strobe.
 *   - Trước khi gửi dữ liệu chuỗi thật, chương trình tự chèn một số lượng gói giả (warmup)
 *     mặc định bằng số lượng mode truyền (`DS_RATE_COUNT = 12` gói giả x 16 B = 192 B)
 *     ngay đầu phiên truyền DSAd để thuật toán thích nghi (`ds_adapt`) đánh giá kênh và
 *     leo tới tốc độ ổn định trước khi truyền chuỗi người dùng.
 *   - Có thể thay đổi cấu hình ngay trên terminal bằng lệnh `/` (`/help`, `/warmup`, `/rate`,
 *     `/fixed`, `/auto`).
 *
 * Sơ đồ nối dây (chỉ 3.3V, KHÔNG nối chung 3V3/5V khi cả 2 cắm USB):
 *   - ESP32-C3 GPIO 3 (D) <---> ESP8266 GPIO 4 / D2 (D)
 *   - ESP32-C3 GPIO 4 (S) <---> ESP8266 GPIO 5 / D1 (S)
 *   - GND                 <---> GND
 *   (Tránh GPIO 5..10 trên ESP32-C3 vì đang bị thiết bị khác chiếm.)
 *
 * Định dạng khung ứng dụng (DSCH envelope, đóng gói trong 1 phiên ds_tx_send_stream):
 *   - offset 0..3 : magic 'D','S','C','H' (0x44, 0x53, 0x43, 0x48)
 *   - offset 4..5 : warmup_bytes (uint16_t LE, mặc định 12 * 16 = 192 B)
 *   - offset 6..7 : msg_len      (uint16_t LE, 1..16384 B)
 *   - offset 8 .. 8+warmup_bytes-1 : dữ liệu giả xen kẽ mật độ chuyển cạnh cao (0xAA/0x55/PRBS)
 *   - offset 8+warmup_bytes .. end : đúng chuỗi ký tự người dùng nhập từ terminal
 *
 * Trường `CTRL_SYNC.pattern_id` mang thông tin mode để RX hiển thị đồng bộ:
 *   - bit 7    : 0 = ADAPTIVE, 1 = FIXED
 *   - bits 3:0 : target_rate (max_rate khi ADAPTIVE, fixed_rate khi FIXED)
 */

#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "driver/gpio.h"
#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
#  include "driver/usb_serial_jtag.h"
#  include "driver/usb_serial_jtag_vfs.h"
#endif
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "ds_diag.h"
#include "ds_tx.h"
#include "ds_types.h"

/* Chân Data-Strobe an toàn trên ESP32-C3 (tránh GPIO 5..10 và USB 18,19). */
#define APP_TX_PIN_D       3
#define APP_TX_PIN_S       4

/* Kích thước bộ đệm tĩnh (0 malloc trên vòng lặp chính). */
#define CLI_MAX_LEN        16384U
#define DSCH_HDR_LEN       8U
#define WARMUP_PKT_BYTES   16U              /* Kích thước 1 gói ở tốc độ nền RATE 0 */
#define DEFAULT_WARMUP_PKT DS_RATE_COUNT    /* Mặc định 12 gói giả = số lượng mode RATE 0..11 */
#define MAX_WARMUP_PKT     32U

/* Ngữ cảnh tĩnh truyền vào callback streaming `tx_fill_cb()`. */
typedef struct {
    const uint8_t *msg;
    uint16_t       msg_len;
    uint16_t       warmup_bytes;
} tx_envelope_ctx_t;

static ds_tx_handle_t    s_tx = NULL;
static char              s_line_buf[CLI_MAX_LEN + 1U];
static uint8_t           s_msg_buf[CLI_MAX_LEN];
static tx_envelope_ctx_t s_env_ctx;

/* Trạng thái cấu hình truyền hiện hành trên terminal TX. */
static uint8_t  s_warmup_pkts = DEFAULT_WARMUP_PKT;
static uint8_t  s_fixed_mode  = 0U;                 /* 0 = ADAPTIVE, 1 = FIXED */
static uint8_t  s_fixed_rate  = 3U;                 /* RATE 3 mặc định nếu chuyển sang FIXED */
static uint8_t  s_max_rate    = DS_RATE_COUNT - 1U; /* Kẹp theo năng lực HAL & RX */
static uint8_t  s_next_sid    = 1U;                 /* Mã phiên 1..255 xoay vòng */

/* Đưa 2 chân tín hiệu về trạng thái nghỉ an toàn INPUT + PULL-UP (dòng lái thấp). */
static void safe_pins_idle(void)
{
    uint64_t mask = (1ULL << (uint32_t)APP_TX_PIN_D) | (1ULL << (uint32_t)APP_TX_PIN_S);
    gpio_config_t cfg = {
        .pin_bit_mask = mask,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&cfg);
    gpio_set_drive_capability((gpio_num_t)APP_TX_PIN_D, GPIO_DRIVE_CAP_0);
    gpio_set_drive_capability((gpio_num_t)APP_TX_PIN_S, GPIO_DRIVE_CAP_0);
}

/* Sinh byte dữ liệu giả xác định theo offset tuyệt đối (nhiều chuyển cạnh để đo kênh chuẩn). */
static inline uint8_t warmup_byte_at(uint32_t w_idx)
{
    /* Xen kẽ 0xAA / 0x55 ở nửa đầu và giá trị xorshift đơn giản để kiểm tra đa dạng mẫu bit */
    if ((w_idx & 15U) < 8U) {
        return (w_idx & 1U) ? 0x55U : 0xAAU;
    }
    uint32_t x = (w_idx + 1U) ^ 0x5A3C9E21UL;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return (uint8_t)(x & 0xFFU);
}

/*
 * Callback cung cấp dữ liệu streaming cho `ds_tx_send_stream()`.
 * BẮT BUỘC tính theo byte `offset` tuyệt đối (KHÔNG dùng biến đếm gói) để an toàn
 * tuyệt đối nếu giao thức tự động cắt lại gói (C1 re-slice giữa 64/32/16 B).
 */
static void tx_fill_cb(uint32_t offset, uint8_t *dst, size_t len, void *user_ctx)
{
    const tx_envelope_ctx_t *env = (const tx_envelope_ctx_t *)user_ctx;
    const uint32_t hdr_end = DSCH_HDR_LEN;
    const uint32_t msg_start = DSCH_HDR_LEN + (uint32_t)env->warmup_bytes;

    for (size_t i = 0U; i < len; i++) {
        uint32_t pos = offset + (uint32_t)i;
        if (pos < hdr_end) {
            /* 8 byte tiêu đề DSCH */
            switch (pos) {
                case 0U: dst[i] = (uint8_t)'D'; break;
                case 1U: dst[i] = (uint8_t)'S'; break;
                case 2U: dst[i] = (uint8_t)'C'; break;
                case 3U: dst[i] = (uint8_t)'H'; break;
                case 4U: dst[i] = (uint8_t)(env->warmup_bytes & 0xFFU); break;
                case 5U: dst[i] = (uint8_t)((env->warmup_bytes >> 8) & 0xFFU); break;
                case 6U: dst[i] = (uint8_t)(env->msg_len & 0xFFU); break;
                default: dst[i] = (uint8_t)((env->msg_len >> 8) & 0xFFU); break;
            }
        } else if (pos < msg_start) {
            /* Vùng gói giả (warmup) thích nghi đường truyền */
            dst[i] = warmup_byte_at(pos - hdr_end);
        } else {
            /* Dữ liệu chuỗi thật người dùng nhập từ terminal */
            uint32_t m_idx = pos - msg_start;
            dst[i] = (m_idx < (uint32_t)env->msg_len) ? env->msg[m_idx] : 0U;
        }
    }
}

/* In dấu nhắc sẵn sàng trên terminal TX (115200 baud). */
static void print_prompt(void)
{
    printf("TX> ");
    fflush(stdout);
}

/* In hướng dẫn các lệnh điều khiển bắt đầu bằng dấu '/'. */
static void print_help(void)
{
    printf("\nLenh dieu khien TX (go chuoi bat ky + Enter de gui sang RX):\n");
    printf("  /help           : Xem huong dan\n");
    printf("  /status         : Xem cau hinh mode, warmup, toc do\n");
    printf("  /warmup <0..32> : So goi gia thich nghi truoc khi gui (mac dinh %u)\n",
           (unsigned)DEFAULT_WARMUP_PKT);
    printf("  /rate <0..11>   : Dat tran toc do cho che do ADAPTIVE\n");
    printf("  /fixed <0..11>  : Khoa cung toc do (che do FIXED)\n");
    printf("  /auto           : Quay ve che do ADAPTIVE\n");
}

/* In trạng thái cấu hình hiện tại của TX. */
static void print_status(void)
{
    uint16_t wb = (uint16_t)((uint16_t)s_warmup_pkts * WARMUP_PKT_BYTES);
    printf("TX_STATUS baud=115200 D=GPIO%d S=GPIO%d mode=%s target_R=%u warmup=%u goi (%u B)\n",
           APP_TX_PIN_D, APP_TX_PIN_S,
           (s_fixed_mode != 0U) ? "FIXED" : "ADAPTIVE",
           (unsigned)((s_fixed_mode != 0U) ? s_fixed_rate : s_max_rate),
           (unsigned)s_warmup_pkts, (unsigned)wb);
}

/* Đóng gói chuỗi người dùng vào DSCH envelope (header + warmup + chuỗi) và phát đi. */
static void send_user_message(const char *line, size_t len)
{
    if (s_tx == NULL || len == 0U) {
        return;
    }
    if (len > CLI_MAX_LEN) {
        len = CLI_MAX_LEN;
    }

    memcpy(s_msg_buf, line, len);
    uint16_t warmup_bytes = (uint16_t)((uint16_t)s_warmup_pkts * WARMUP_PKT_BYTES);
    uint32_t total_bytes = (uint32_t)DSCH_HDR_LEN + (uint32_t)warmup_bytes + (uint32_t)len;

    s_env_ctx.msg = s_msg_buf;
    s_env_ctx.msg_len = (uint16_t)len;
    s_env_ctx.warmup_bytes = warmup_bytes;

    /* Cập nhật mode tốc độ cho handle TX trước khi gửi phiên mới. */
    (void)ds_tx_set_rate_cfg(s_tx, s_fixed_mode, s_fixed_rate, s_max_rate);

    /* Mã hóa thông tin mode vào CTRL_SYNC.pattern_id để RX in đúng mode. */
    uint8_t target_r = (s_fixed_mode != 0U) ? s_fixed_rate : s_max_rate;
    uint8_t mode_tag = (uint8_t)((s_fixed_mode ? 0x80U : 0x00U) | (target_r & 0x0FU));
    uint8_t sid = s_next_sid;
    s_next_sid = (s_next_sid == 255U) ? 1U : (uint8_t)(s_next_sid + 1U);

    if (len <= 120U) {
        printf("\nTX_SEND sid=%u mode=%s warmup=%u goi (%u B) msg=\"%.*s\" (%u B) total=%" PRIu32 " B\n",
               (unsigned)sid,
               (s_fixed_mode != 0U) ? "FIXED" : "ADAPTIVE",
               (unsigned)s_warmup_pkts, (unsigned)warmup_bytes,
               (int)len, line, (unsigned)len, total_bytes);
    } else {
        printf("\nTX_SEND sid=%u mode=%s warmup=%u goi (%u B) msg=\"%.80s...\" (%u B) total=%" PRIu32 " B\n",
               (unsigned)sid,
               (s_fixed_mode != 0U) ? "FIXED" : "ADAPTIVE",
               (unsigned)s_warmup_pkts, (unsigned)warmup_bytes,
               line, (unsigned)len, total_bytes);
    }
    fflush(stdout);

    ds_tx_stats_t st;
    memset(&st, 0, sizeof(st));
    int64_t t0 = esp_timer_get_time();
    ds_err_t err = ds_tx_send_stream(s_tx, sid, mode_tag, total_bytes, &st);
    int64_t t1 = esp_timer_get_time();
    safe_pins_idle();

    int64_t dt_us = t1 - t0;
    if (err == DS_OK) {
        uint32_t kbps_x100 = (dt_us > 0)
            ? (uint32_t)(((uint64_t)total_bytes * 800000ULL) / (uint64_t)dt_us)
            : 0U;
        printf("TX_DONE status=OK frames=%" PRIu32 " retries=%" PRIu32 " time=%" PRId64
               " us total_rate=%" PRIu32 ".%02" PRIu32 " kbps crc32=0x%08" PRIX32 "\n",
               st.total_tx_frames, st.retransmissions, dt_us,
               kbps_x100 / 100U, kbps_x100 % 100U, st.global_crc32);
    } else {
        printf("TX_DONE status=ERR code=%s frames=%" PRIu32 " retries=%" PRIu32 "\n",
               ds_diag_err_name(err), st.total_tx_frames, st.retransmissions);
    }
}

/* Xử lý dòng người dùng nhập: lệnh bắt đầu bằng '/' hoặc chuỗi dữ liệu cần gửi. */
static void handle_line(char *line)
{
    size_t len = strlen(line);
    while (len > 0U && (line[len - 1U] == '\r' || line[len - 1U] == '\n')) {
        line[--len] = '\0';
    }
    if (len == 0U) {
        print_prompt();
        return;
    }

    if (line[0] == '/') {
        if (strcmp(line, "/help") == 0) {
            print_help();
        } else if (strcmp(line, "/status") == 0) {
            print_status();
        } else if (strcmp(line, "/auto") == 0) {
            s_fixed_mode = 0U;
            printf("OK mode=ADAPTIVE max_rate=R%u\n", (unsigned)s_max_rate);
        } else if (strncmp(line, "/warmup ", 8) == 0) {
            long val = strtol(line + 8, NULL, 10);
            if (val < 0L) val = 0L;
            if (val > (long)MAX_WARMUP_PKT) val = (long)MAX_WARMUP_PKT;
            s_warmup_pkts = (uint8_t)val;
            printf("OK warmup=%u goi (%u B)\n",
                   (unsigned)s_warmup_pkts,
                   (unsigned)((uint16_t)s_warmup_pkts * WARMUP_PKT_BYTES));
        } else if (strncmp(line, "/rate ", 6) == 0) {
            long val = strtol(line + 6, NULL, 10);
            if (val < 0L) val = 0L;
            if (val >= (long)DS_RATE_COUNT) val = (long)(DS_RATE_COUNT - 1U);
            s_fixed_mode = 0U;
            s_max_rate = (uint8_t)val;
            printf("OK mode=ADAPTIVE max_rate=R%u\n", (unsigned)s_max_rate);
        } else if (strncmp(line, "/fixed ", 7) == 0) {
            long val = strtol(line + 7, NULL, 10);
            if (val < 0L) val = 0L;
            if (val >= (long)DS_RATE_COUNT) val = (long)(DS_RATE_COUNT - 1U);
            s_fixed_mode = 1U;
            s_fixed_rate = (uint8_t)val;
            printf("OK mode=FIXED rate=R%u\n", (unsigned)s_fixed_rate);
        } else {
            printf("ERR lenh khong hop le (go /help)\n");
        }
    } else {
        send_user_message(line, len);
    }

    print_prompt();
}

/* Task đọc terminal non-blocking (không treo khi không cắm Serial Monitor). */
static void tx_cli_task(void *arg)
{
    (void)arg;
    size_t cli_len = 0U;
    bool cli_truncated = false;
    unsigned char rx_chunk[256];

    setvbuf(stdin, NULL, _IONBF, 0);
#if !CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
    int fd = fileno(stdin);
    int flags = fcntl(fd, F_GETFL, 0);
    if (flags >= 0) {
        (void)fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    }
#endif

    for (;;) {
#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
        int n = usb_serial_jtag_read_bytes(rx_chunk, sizeof(rx_chunk), pdMS_TO_TICKS(10));
        if (n <= 0) {
            continue;
        }
#else
        ssize_t n = read(fd, rx_chunk, sizeof(rx_chunk));
        if (n <= 0) {
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }
#endif
        for (int i = 0; i < n; i++) {
            unsigned char ch = rx_chunk[i];
            if (ch == '\r' || ch == '\n') {
                if (cli_len > 0U) {
                    if (cli_truncated) {
                        printf("\nWARN: chuoi vuot qua %u B, da cat o %u B\n",
                               (unsigned)CLI_MAX_LEN, (unsigned)CLI_MAX_LEN);
                        cli_truncated = false;
                    }
                    s_line_buf[cli_len] = '\0';
                    cli_len = 0U;
                    handle_line(s_line_buf);
                }
            } else if (ch == 0x08U || ch == 0x7FU) {
                /* Hỗ trợ phím Backspace cơ bản trên terminal. */
                if (!cli_truncated && cli_len > 0U) {
                    cli_len--;
                }
            } else if (cli_len < CLI_MAX_LEN) {
                s_line_buf[cli_len++] = (char)ch;
            } else {
                cli_truncated = true;
            }
        }
    }
}

void app_main(void)
{
    /* Luôn đưa cặp chân về INPUT + PULL-UP an toàn ngay khi khởi động. */
    safe_pins_idle();

#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
    /* ESP-IDF v6.0.2 yêu cầu cài driver USB-Serial/JTAG trước khi đọc non-blocking trên C3. */
    usb_serial_jtag_driver_config_t usj_cfg = {
        .tx_buffer_size = 2048U,
        .rx_buffer_size = 20480U,
    };
    if (usb_serial_jtag_driver_install(&usj_cfg) == ESP_OK) {
        usb_serial_jtag_vfs_use_driver();
    }
#endif

    ds_tx_config_t tx_cfg = DS_TX_CONFIG_DEFAULT(APP_TX_PIN_D, APP_TX_PIN_S);
    tx_cfg.enable_trace = false;
    tx_cfg.fill_payload_cb = tx_fill_cb;
    tx_cfg.user_ctx = &s_env_ctx;
    ds_err_t err = ds_tx_init(&tx_cfg, &s_tx);
    if (err != DS_OK) {
        printf("ERR ds_tx_init=%s\n", ds_diag_err_name(err));
    }

    printf("\n=== DSAd Terminal Chat TX (ESP32-C3) ===\n");
    printf("Terminal baud: 115200 | max=%u B | DSAd pins: D=GPIO%d, S=GPIO%d\n",
           (unsigned)CLI_MAX_LEN, APP_TX_PIN_D, APP_TX_PIN_S);
    printf("Mac dinh: ADAPTIVE, warmup=%u goi gia (%u B) truoc khi gui chuoi.\n",
           (unsigned)s_warmup_pkts,
           (unsigned)((uint16_t)s_warmup_pkts * WARMUP_PKT_BYTES));
    printf("Go chuoi bat ky + Enter de gui, hoac /help de xem lenh.\n");
    print_prompt();

    xTaskCreate(tx_cli_task, "dsad_tx_cli", 8192, NULL, 8, NULL);
}
