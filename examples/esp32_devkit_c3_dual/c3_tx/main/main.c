/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/*
 * Ví dụ ESP32-C3 SuperMini (160 MHz) — Firmware TX riêng (`c3_tx`).
 *
 * Chức năng:
 *   - Phát chuỗi hoặc payload benchmark `/bench` qua cặp chân cố định `GPIO 3 (D)`, `GPIO 4 (S)`
 *     (tránh hoàn toàn `GPIO 5..10` và USB `18/19`).
 *   - Tương thích 100% khung ứng dụng DSCH (8 B header + gói giả warmup + payload tới 16384 B)
 *     với `devkit_dual_core` (RX trên ESP32 DevKit v1) và `c3_rx`.
 *   - Trần tốc độ mặc định trên ESP32-C3 (160 MHz): mở toàn dải `RATE 0..13` (tự thích nghi hoặc khóa cứng).
 *   - Nối dây kiểm thử với ESP32 DevKit v1 RX:
 *       C3 GPIO 3 (D) <-> DevKit GPIO 25 (RX_D)
 *       C3 GPIO 4 (S) <-> DevKit GPIO 26 (RX_S)
 *       C3 GND        <-> DevKit GND (dây ngắn đi cặp sát D, S)
 */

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

/* Chân Data-Strobe cố định cho ESP32-C3 SuperMini (né GPIO 5..10 và USB 18/19). */
#define APP_TX_PIN_D       3
#define APP_TX_PIN_S       4

/* Hằng số khung ứng dụng DSCH & bộ đệm tĩnh (0 malloc trong vòng lặp). */
#define CLI_MAX_LEN        16384U
#define DSCH_HDR_LEN       8U
#define WARMUP_PKT_BYTES   16U
#define DEFAULT_WARMUP_PKT DS_RATE_COUNT    /* Mặc định 14 gói giả = số bậc RATE 0..13 */
#define MAX_WARMUP_PKT     32U
#define BENCH_DEFAULT_LEN  4096U
#define C3_DEFAULT_MAX_R   (DS_RATE_COUNT - 1U) /* Mở toàn dải RATE 0..13 (không kẹp cứng) */

typedef struct {
    const uint8_t *msg;
    uint16_t       msg_len;
    uint16_t       warmup_bytes;
} tx_envelope_ctx_t;

static ds_tx_handle_t    s_tx = NULL;
static char              s_line_buf[CLI_MAX_LEN + 1U];
static uint8_t           s_msg_buf[CLI_MAX_LEN];
static tx_envelope_ctx_t s_env_ctx;

static uint8_t s_warmup_pkts = DEFAULT_WARMUP_PKT;
static uint8_t s_fixed_mode  = 0U;                 /* 0 = ADAPTIVE, 1 = FIXED */
static uint8_t s_fixed_rate  = 3U;
static uint8_t s_max_rate    = C3_DEFAULT_MAX_R;
static uint8_t s_next_sid    = 1U;

/* Đưa 2 chân tín hiệu về trạng thái nghỉ an toàn INPUT + PULL-UP (dòng lái ~5 mA). */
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
    (void)gpio_config(&cfg);
    (void)gpio_set_drive_capability((gpio_num_t)APP_TX_PIN_D, GPIO_DRIVE_CAP_0);
    (void)gpio_set_drive_capability((gpio_num_t)APP_TX_PIN_S, GPIO_DRIVE_CAP_0);
}

/* Sinh byte dữ liệu giả xác định theo offset tuyệt đối (nhiều chuyển cạnh để thích nghi kênh). */
static inline uint8_t warmup_byte_at(uint32_t w_idx)
{
    if ((w_idx & 15U) < 8U) {
        return (w_idx & 1U) ? 0x55U : 0xAAU;
    }
    uint32_t x = (w_idx + 1U) ^ 0x5A3C9E21UL;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return (uint8_t)(x & 0xFFU);
}

/* Callback streaming theo `offset` tuyệt đối (an toàn với cơ chế C1 re-slice). */
static void tx_fill_cb(uint32_t offset, uint8_t *dst, size_t len, void *user_ctx)
{
    const tx_envelope_ctx_t *env = (const tx_envelope_ctx_t *)user_ctx;
    const uint32_t hdr_end = DSCH_HDR_LEN;
    const uint32_t msg_start = DSCH_HDR_LEN + (uint32_t)env->warmup_bytes;

    for (size_t i = 0U; i < len; i++) {
        uint32_t pos = offset + (uint32_t)i;
        if (pos < hdr_end) {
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
            dst[i] = warmup_byte_at(pos - hdr_end);
        } else {
            uint32_t m_idx = pos - msg_start;
            dst[i] = (m_idx < (uint32_t)env->msg_len) ? env->msg[m_idx] : 0U;
        }
    }
}

static void print_prompt(void)
{
    printf("C3_TX> ");
    fflush(stdout);
}

static void print_help(void)
{
    printf("\nLenh dieu khien C3 TX (go chuoi bat ky + Enter de gui sang RX):\n");
    printf("  /help             : Xem huong dan\n");
    printf("  /status           : Xem cau hinh mode, warmup, toc do\n");
    printf("  /warmup <0..32>   : So goi gia thich nghi truoc khi gui (mac dinh %u)\n",
           (unsigned)DEFAULT_WARMUP_PKT);
    printf("  /rate <0..13>     : Dat tran toc do ADAPTIVE (R0..R13)\n");
    printf("  /fixed <0..13>    : Khoa cung toc do (FIXED R0..R13)\n");
    printf("  /auto             : Quay ve che do ADAPTIVE\n");
    printf("  /bench [1..16384] : Gui chuoi ASCII kiem thu (mac dinh %u B)\n",
           (unsigned)BENCH_DEFAULT_LEN);
}

static void print_status(void)
{
    uint16_t wb = (uint16_t)((uint16_t)s_warmup_pkts * WARMUP_PKT_BYTES);
    printf("C3_TX_STATUS CPU=160MHz D=GPIO%d S=GPIO%d mode=%s target_R=%u warmup=%u goi (%u B)\n",
           APP_TX_PIN_D, APP_TX_PIN_S,
           (s_fixed_mode != 0U) ? "FIXED" : "ADAPTIVE",
           (unsigned)((s_fixed_mode != 0U) ? s_fixed_rate : s_max_rate),
           (unsigned)s_warmup_pkts, (unsigned)wb);
}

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

    (void)ds_tx_set_rate_cfg(s_tx, s_fixed_mode, s_fixed_rate, s_max_rate);

    uint8_t target_r = (s_fixed_mode != 0U) ? s_fixed_rate : s_max_rate;
    uint8_t mode_tag = (uint8_t)((s_fixed_mode ? 0x80U : 0x00U) | (target_r & 0x0FU));
    uint8_t sid = s_next_sid;
    s_next_sid = (s_next_sid == 255U) ? 1U : (uint8_t)(s_next_sid + 1U);

    if (len <= 100U) {
        printf("\n[C3_TX] SEND sid=%u mode=%s warmup=%u goi (%u B) msg=\"%.*s\" (%u B) total=%" PRIu32 " B\n",
               (unsigned)sid,
               (s_fixed_mode != 0U) ? "FIXED" : "ADAPTIVE",
               (unsigned)s_warmup_pkts, (unsigned)warmup_bytes,
               (int)len, line, (unsigned)len, total_bytes);
    } else {
        printf("\n[C3_TX] SEND sid=%u mode=%s warmup=%u goi (%u B) msg=\"%.60s...\" (%u B) total=%" PRIu32 " B\n",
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
        printf("[C3_TX] DONE status=OK frames=%" PRIu32 " retries=%" PRIu32 " time=%" PRId64
               " us total_rate=%" PRIu32 ".%02" PRIu32 " kbps crc32=0x%08" PRIX32 "\n",
               st.total_tx_frames, st.retransmissions, dt_us,
               kbps_x100 / 100U, kbps_x100 % 100U, st.global_crc32);
    } else {
        printf("[C3_TX] DONE status=ERR code=%s frames=%" PRIu32 " retries=%" PRIu32 "\n",
               ds_diag_err_name(err), st.total_tx_frames, st.retransmissions);
    }
}

static void send_bench_payload(size_t bench_len)
{
    static char bench_buf[CLI_MAX_LEN];
    if (bench_len == 0U) {
        bench_len = BENCH_DEFAULT_LEN;
    }
    if (bench_len > CLI_MAX_LEN) {
        bench_len = CLI_MAX_LEN;
    }
    for (size_t i = 0U; i < bench_len; i++) {
        bench_buf[i] = (char)('A' + (i % 26U));
    }
    send_user_message(bench_buf, bench_len);
}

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
            if (val > (long)C3_DEFAULT_MAX_R) val = (long)C3_DEFAULT_MAX_R;
            s_fixed_mode = 0U;
            s_max_rate = (uint8_t)val;
            printf("OK mode=ADAPTIVE max_rate=R%u\n", (unsigned)s_max_rate);
        } else if (strncmp(line, "/fixed ", 7) == 0) {
            long val = strtol(line + 7, NULL, 10);
            if (val < 0L) val = 0L;
            if (val > (long)C3_DEFAULT_MAX_R) val = (long)C3_DEFAULT_MAX_R;
            s_fixed_mode = 1U;
            s_fixed_rate = (uint8_t)val;
            printf("OK mode=FIXED rate=R%u\n", (unsigned)s_fixed_rate);
        } else if (strcmp(line, "/bench") == 0) {
            send_bench_payload(BENCH_DEFAULT_LEN);
        } else if (strncmp(line, "/bench ", 7) == 0) {
            long val = strtol(line + 7, NULL, 10);
            if (val < 1L) val = 1L;
            if (val > (long)CLI_MAX_LEN) val = (long)CLI_MAX_LEN;
            send_bench_payload((size_t)val);
        } else {
            printf("ERR lenh khong hop le (go /help)\n");
        }
    } else {
        send_user_message(line, len);
    }

    print_prompt();
}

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
    safe_pins_idle();

#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
    usb_serial_jtag_driver_config_t usj_cfg = {
        .tx_buffer_size = 2048U,
        .rx_buffer_size = 20480U,
    };
    if (usb_serial_jtag_driver_install(&usj_cfg) == ESP_OK) {
        usb_serial_jtag_vfs_use_driver();
    }
#endif

    ds_tx_config_t tx_cfg = DS_TX_CONFIG_DEFAULT(APP_TX_PIN_D, APP_TX_PIN_S);
    tx_cfg.max_rate_id = C3_DEFAULT_MAX_R;
    tx_cfg.enable_trace = false;
    tx_cfg.fill_payload_cb = tx_fill_cb;
    tx_cfg.user_ctx = &s_env_ctx;

    ds_err_t err = ds_tx_init(&tx_cfg, &s_tx);
    if (err != DS_OK) {
        printf("ERR ds_tx_init=%s\n", ds_diag_err_name(err));
    }

    printf("\n=== DSAd TX (ESP32-C3 SuperMini, 160 MHz) ===\n");
    printf("Terminal baud: 115200 | max=%u B | DSAd pins: D=GPIO%d, S=GPIO%d\n",
           (unsigned)CLI_MAX_LEN, APP_TX_PIN_D, APP_TX_PIN_S);
    printf("Mac dinh: ADAPTIVE (max R%u), warmup=%u goi gia (%u B).\n",
           (unsigned)s_max_rate, (unsigned)s_warmup_pkts,
           (unsigned)((uint16_t)s_warmup_pkts * WARMUP_PKT_BYTES));
    printf("Go chuoi bat ky + Enter, /bench [bytes], hoac /help.\n");
    print_prompt();

    xTaskCreate(tx_cli_task, "dsad_c3_tx_cli", 8192, NULL, 8, NULL);
}
