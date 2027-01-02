/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/*
 * Ví dụ ESP32 DevKit v1 (WROOM-32, 240 MHz): chạy đồng thời TX (Core 0) và RX (Core 1).
 *
 * Vai trò:
 *   - Core 0 (`tx_cli_task`, ưu tiên 8, stack 8192): nhận chuỗi hoặc lệnh `/` qua UART0
 *     (115200 baud, hỗ trợ paste tới 16384 B), đóng gói DSCH envelope kèm gói giả warmup
 *     và phát trên cặp chân TX (`GPIO 18 = D`, `GPIO 19 = S`).
 *   - Core 1 (`rx_task`, ưu tiên 10, stack 6144): lắng nghe độc lập trên cặp chân RX
 *     (`GPIO 25 = D`, `GPIO 26 = S`), tách DSCH envelope và in báo cáo `[RX REPORT]` đầy đủ
 *     (thông lượng Effective/Steady, PDR/Drop/AppLoss, histogram tốc độ, đối chiếu CRC-32).
 *   - Dùng mutex `s_console_mtx` khóa mọi khối in `printf()` đa dòng để log `[TX]` và
 *     `[RX REPORT]` không bị xen lẫn trên cổng Serial Monitor UART0 duy nhất của DevKit v1.
 *   - Chừa trống `GPIO 16/17` (UART2) nếu bạn muốn mở rộng tách thêm USB-TTL riêng cho RX.
 *
 * Định dạng khung ứng dụng (DSCH envelope, dùng chung với `c3_tx` và `c3_rx`):
 *   - offset 0..3 : magic 'D','S','C','H' (0x44, 0x53, 0x43, 0x48)
 *   - offset 4..5 : warmup_bytes (uint16_t LE, mặc định 14 * 16 = 224 B)
 *   - offset 6..7 : msg_len      (uint16_t LE, 1..16384 B)
 *   - offset 8 .. 8+warmup_bytes-1 : dữ liệu giả mật độ chuyển cạnh cao thích nghi đường truyền
 *   - offset 8+warmup_bytes .. end : chuỗi payload ứng dụng
 *
 * Trường `CTRL_SYNC.pattern_id` mang thông tin mode để RX hiển thị đồng bộ:
 *   - bit 7    : 0 = ADAPTIVE, 1 = FIXED
 *   - bits 3:0 : target_rate (max_rate khi ADAPTIVE, fixed_rate khi FIXED)
 */

#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "ds_diag.h"
#include "ds_rx.h"
#include "ds_tx.h"
#include "ds_types.h"

/* Cặp chân độc lập cho TX (Core 0) và RX (Core 1) — chừa trống UART2 (GPIO 16/17). */
#define TX_PIN_D           18
#define TX_PIN_S           19
#define RX_PIN_D           25
#define RX_PIN_S           26

/* Hằng số giao thức ứng dụng DSCH & giới hạn bộ đệm tĩnh (0 malloc trong vòng lặp). */
#define CLI_MAX_LEN        16384U
#define DSCH_HDR_LEN       8U
#define WARMUP_PKT_BYTES   16U
#define DEFAULT_WARMUP_PKT DS_RATE_COUNT    /* Mặc định 14 gói giả = số bậc RATE 0..13 */
#define MAX_WARMUP_PKT     32U
#define BENCH_DEFAULT_LEN  4096U
#define RX_WAIT_SLICE_MS   500U

/* Bảng thông số tốc độ thô (kbps), T_hold (0.01 µs) và max payload để hiển thị báo cáo RX. */
static const uint16_t RATE_RAW_KBPS[DS_RATE_COUNT] = {
    25U, 50U, 80U, 125U, 200U, 300U, 400U, 500U, 667U, 833U, 1110U, 1670U, 2000U, 2500U
};
static const uint16_t RATE_THOLD_X100_US[DS_RATE_COUNT] = {
    4000U, 2000U, 1250U, 800U, 500U, 333U, 250U, 200U, 150U, 120U, 90U, 60U, 50U, 40U
};
static const uint8_t RATE_MAX_PAYLOAD[DS_RATE_COUNT] = {
    20U, 44U, 76U, 120U, 127U, 127U, 127U, 127U, 127U, 127U, 127U, 127U, 127U, 127U
};

/* Ngữ cảnh tĩnh truyền cho callback streaming `tx_fill_cb()` của phía TX. */
typedef struct {
    const uint8_t *msg;
    uint16_t       msg_len;
    uint16_t       warmup_bytes;
} tx_envelope_ctx_t;

static SemaphoreHandle_t s_console_mtx = NULL;

/* Trạng thái & bộ đệm tĩnh của phía TX (Core 0). */
static ds_tx_handle_t    s_tx = NULL;
static char              s_line_buf[CLI_MAX_LEN + 1U];
static uint8_t           s_tx_msg[CLI_MAX_LEN];
static tx_envelope_ctx_t s_env_ctx;
static uint8_t           s_warmup_pkts = DEFAULT_WARMUP_PKT;
static uint8_t           s_fixed_mode  = 0U;                 /* 0 = ADAPTIVE, 1 = FIXED */
static uint8_t           s_fixed_rate  = 3U;
static uint8_t           s_max_rate    = DS_RATE_COUNT - 1U; /* Trần RATE 13 ở 240 MHz */
static uint8_t           s_next_sid    = 1U;

/* Trạng thái & bộ đệm tĩnh của phía RX (Core 1). */
static ds_rx_handle_t    s_rx = NULL;
static uint8_t           s_rx_hdr[DSCH_HDR_LEN];
static uint8_t           s_hdr_mask = 0U;
static bool              s_hdr_valid = false;
static uint16_t          s_warmup_bytes = 0U;
static uint16_t          s_msg_expected = 0U;
static uint16_t          s_msg_received = 0U;
static uint8_t           s_session_mode_tag = 0U;
static char              s_rx_msg[CLI_MAX_LEN + 1U];
static char              s_hist[160];

static inline void console_lock(void)
{
    if (s_console_mtx != NULL) {
        xSemaphoreTake(s_console_mtx, portMAX_DELAY);
    }
}

static inline void console_unlock(void)
{
    if (s_console_mtx != NULL) {
        xSemaphoreGive(s_console_mtx);
    }
}

/* Đưa 1 cặp chân tín hiệu về trạng thái nghỉ an toàn INPUT + PULL-UP (dòng lái ~5 mA). */
static void safe_pins_idle(int pin_d, int pin_s)
{
    uint64_t mask = (1ULL << (uint32_t)pin_d) | (1ULL << (uint32_t)pin_s);
    gpio_config_t cfg = {
        .pin_bit_mask = mask,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    (void)gpio_config(&cfg);
    (void)gpio_set_drive_capability((gpio_num_t)pin_d, GPIO_DRIVE_CAP_0);
    (void)gpio_set_drive_capability((gpio_num_t)pin_s, GPIO_DRIVE_CAP_0);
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

/*
 * Callback cung cấp dữ liệu streaming cho `ds_tx_send_stream()`.
 * Luôn tính theo byte `offset` tuyệt đối để an toàn tuyệt đối khi cắt lại gói (C1 re-slice).
 */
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

/* Callback đầu phiên RX (CTRL_SYNC): đặt lại bộ đệm tách DSCH. KHÔNG in log tại đây. */
static void rx_on_session_start(uint8_t session_id, uint8_t pattern_id,
                                uint32_t total_bytes, void *user_ctx)
{
    (void)session_id;
    (void)total_bytes;
    (void)user_ctx;
    s_hdr_mask = 0U;
    s_hdr_valid = false;
    s_warmup_bytes = 0U;
    s_msg_expected = 0U;
    s_msg_received = 0U;
    s_session_mode_tag = pattern_id;
    s_rx_msg[0] = '\0';
}

/*
 * Callback nhận từng lát payload duy nhất đúng thứ tự của RX.
 * KHÔNG gọi `printf()` hoặc `ESP_LOG*` trong callback để giữ chặt deadline ACK < 400 µs.
 */
static bool rx_on_payload(uint32_t offset, const uint8_t *src, size_t len,
                          void *user_ctx)
{
    (void)user_ctx;
    for (size_t i = 0U; i < len; i++) {
        uint32_t pos = offset + (uint32_t)i;
        if (pos < DSCH_HDR_LEN) {
            s_rx_hdr[pos] = src[i];
            s_hdr_mask |= (uint8_t)(1U << pos);
            if (s_hdr_mask == 0xFFU && !s_hdr_valid) {
                if (s_rx_hdr[0] == (uint8_t)'D' && s_rx_hdr[1] == (uint8_t)'S' &&
                    s_rx_hdr[2] == (uint8_t)'C' && s_rx_hdr[3] == (uint8_t)'H') {
                    s_warmup_bytes = (uint16_t)s_rx_hdr[4] | ((uint16_t)s_rx_hdr[5] << 8);
                    uint16_t mlen  = (uint16_t)s_rx_hdr[6] | ((uint16_t)s_rx_hdr[7] << 8);
                    if (mlen > CLI_MAX_LEN) {
                        mlen = CLI_MAX_LEN;
                    }
                    s_msg_expected = mlen;
                    s_hdr_valid = true;
                }
            }
        } else if (s_hdr_valid) {
            uint32_t msg_start = DSCH_HDR_LEN + (uint32_t)s_warmup_bytes;
            uint32_t msg_end = msg_start + (uint32_t)s_msg_expected;
            if (pos >= msg_start && pos < msg_end) {
                uint16_t idx = (uint16_t)(pos - msg_start);
                if (idx < CLI_MAX_LEN) {
                    s_rx_msg[idx] = (char)src[i];
                    s_msg_received++;
                    uint16_t nul_pos = (s_msg_received <= s_msg_expected)
                                           ? s_msg_received : s_msg_expected;
                    if (nul_pos > CLI_MAX_LEN) {
                        nul_pos = CLI_MAX_LEN;
                    }
                    s_rx_msg[nul_pos] = '\0';
                }
            }
        }
    }
    return true;
}

/* Định dạng histogram tốc độ dạng "R0:12 R6:10 R9:40". */
static void build_rate_hist_str(const uint32_t hist[DS_RATE_COUNT], char *dst, size_t dst_sz)
{
    size_t pos = 0U;
    dst[0] = '\0';
    for (uint8_t r = 0U; r < DS_RATE_COUNT; r++) {
        if (hist[r] > 0U && pos + 16U < dst_sz) {
            int n = snprintf(dst + pos, dst_sz - pos, "%sR%u:%" PRIu32,
                             (pos > 0U) ? " " : "", (unsigned)r, hist[r]);
            if (n > 0) {
                pos += (size_t)n;
            }
        }
    }
    if (pos == 0U) {
        snprintf(dst, dst_sz, "(none)");
    }
}

/* In báo cáo kết quả phiên RX có khóa mutex để không trộn lẫn với log TX trên Core 0. */
static void print_rx_report(const ds_rx_stats_t *st)
{
    int64_t dt_eff = st->t_end_us - st->t_wake_us;
    int64_t dt_ss  = st->t_end_us - st->t_data_start_us;
    int64_t t_setup = (st->t_data_start_us > st->t_wake_us)
                          ? (st->t_data_start_us - st->t_wake_us) : 0;

    uint32_t eff_x100 = (dt_eff > 0)
        ? (uint32_t)((st->valid_unique_payload_bytes * 800000ULL) / (uint64_t)dt_eff) : 0U;
    uint32_t ss_x100 = (dt_ss > 0)
        ? (uint32_t)((st->valid_unique_payload_bytes * 800000ULL) / (uint64_t)dt_ss) : 0U;

    uint32_t phy_err = st->err_ds_violation + st->err_bit_timeout +
                       st->err_bad_len + st->err_bad_stop + st->err_glitch_flood;
    int32_t sync_miss = 0;
    uint32_t pdr_x100 = 0U;
    uint32_t drop_x100 = 0U;
    bool crc_match = false;
    if (st->has_tx_stats && st->reported_tx_frames > 0U) {
        sync_miss = (int32_t)st->reported_tx_frames -
                    (int32_t)(st->rx_valid + st->rx_crc_err + phy_err);
        pdr_x100 = (uint32_t)(((uint64_t)st->rx_valid * 10000ULL) / st->reported_tx_frames);
        drop_x100 = (pdr_x100 <= 10000U) ? (10000U - pdr_x100) : 0U;
        crc_match = (st->global_crc32 == st->reported_tx_crc32);
    }

    uint32_t app_loss_x100 = 0U;
    if (st->expected_total_bytes > 0U &&
        st->valid_unique_payload_bytes < (uint64_t)st->expected_total_bytes) {
        uint64_t lost = (uint64_t)st->expected_total_bytes - st->valid_unique_payload_bytes;
        app_loss_x100 = (uint32_t)((lost * 10000ULL) / st->expected_total_bytes);
    }

    uint8_t dom_r = 0U;
    uint32_t dom_cnt = 0U;
    uint8_t max_r = 0U;
    for (uint8_t r = 0U; r < DS_RATE_COUNT; r++) {
        if (st->rate_hist[r] > 0U) {
            max_r = r;
            if (st->rate_hist[r] >= dom_cnt) {
                dom_cnt = st->rate_hist[r];
                dom_r = r;
            }
        }
    }
    build_rate_hist_str(st->rate_hist, s_hist, sizeof(s_hist));

    bool is_fixed = ((s_session_mode_tag & 0x80U) != 0U);
    uint8_t req_rate = (uint8_t)(s_session_mode_tag & 0x0FU);
    uint16_t warmup_pkts = (uint16_t)(s_warmup_bytes / WARMUP_PKT_BYTES);

    console_lock();
    printf("\n================ [RX REPORT] ================\n");
    if (s_hdr_valid) {
        uint16_t print_len = (s_msg_received <= s_msg_expected) ? s_msg_received : s_msg_expected;
        if (print_len > CLI_MAX_LEN) {
            print_len = CLI_MAX_LEN;
        }
        s_rx_msg[print_len] = '\0';
        printf("[RX] MSG (sid=%u, %u/%u B): \"",
               (unsigned)st->session_id,
               (unsigned)s_msg_received, (unsigned)s_msg_expected);
        if (print_len <= 160U) {
            fwrite(s_rx_msg, 1U, print_len, stdout);
        } else {
            fwrite(s_rx_msg, 1U, 100U, stdout);
            printf(" ... (%u B)", (unsigned)print_len);
        }
        printf("\"\n");
    } else {
        printf("[RX] MSG (sid=%u, raw=%" PRIu64 " B): (khong tim thay header DSCH)\n",
               (unsigned)st->session_id, st->valid_unique_payload_bytes);
    }

    printf("[RX] MODE     : %s (TX yeu cau R%u) | Warmup: %u goi gia (%u B)\n",
           is_fixed ? "FIXED" : "ADAPTIVE",
           (unsigned)req_rate, (unsigned)warmup_pkts, (unsigned)s_warmup_bytes);
    printf("[RX] SPEED    : max=R%u (%u kbps tho, Thold=%u.%02u us, maxPL=%u B) | dom=R%u (%" PRIu32 " f)\n",
           (unsigned)max_r, (unsigned)RATE_RAW_KBPS[max_r],
           (unsigned)(RATE_THOLD_X100_US[max_r] / 100U),
           (unsigned)(RATE_THOLD_X100_US[max_r] % 100U),
           (unsigned)RATE_MAX_PAYLOAD[max_r],
           (unsigned)dom_r, dom_cnt);
    printf("[RX] RATE_HIST: %s\n", s_hist);
    printf("[RX] GOODPUT  : eff=%" PRIu32 ".%02" PRIu32 " kbps | steady=%" PRIu32 ".%02" PRIu32
           " kbps | setup=%" PRId64 " us | total=%" PRId64 ".%02" PRId64 " ms\n",
           eff_x100 / 100U, eff_x100 % 100U,
           ss_x100 / 100U, ss_x100 % 100U,
           t_setup,
           dt_eff / 1000LL,
           (dt_eff >= 0 ? (dt_eff % 1000LL) : 0LL) / 10LL);
    printf("[RX] LOSS/PDR : RawPDR=%" PRIu32 ".%02" PRIu32 "%% | Drop=%" PRIu32 ".%02" PRIu32
           "%% | AppLoss=%" PRIu32 ".%02" PRIu32 "%% | tx_f=%" PRIu32 " rx_ok=%" PRIu32 " dup=%" PRIu32 "\n",
           pdr_x100 / 100U, pdr_x100 % 100U,
           drop_x100 / 100U, drop_x100 % 100U,
           app_loss_x100 / 100U, app_loss_x100 % 100U,
           st->reported_tx_frames, st->rx_valid, st->frames_dup);
    printf("[RX] ERRORS   : sync_miss=%" PRId32 " crc_err=%" PRIu32 " phy_err=%" PRIu32
           " (ds=%" PRIu32 " to=%" PRIu32 " len=%" PRIu32 " stp=%" PRIu32 " gf=%" PRIu32 ")"
           " glitch=%" PRIu32 " revert=%" PRIu32 " fb=%" PRIu32 "\n",
           sync_miss, st->rx_crc_err, phy_err,
           st->err_ds_violation, st->err_bit_timeout, st->err_bad_len,
           st->err_bad_stop, st->err_glitch_flood,
           st->err_glitch_total, st->trial_reverts, st->base_fallbacks);
    printf("[RX] CRC32    : RX=0x%08" PRIX32 " | TX=0x%08" PRIX32 " | %s\n",
           st->global_crc32, st->reported_tx_crc32,
           st->has_tx_stats ? (crc_match ? "MATCH (OK)" : "MISMATCH") : "(chua nhan CTRL_STATS)");
    printf("=============================================\n");
    fflush(stdout);
    console_unlock();
}

static void print_prompt(void)
{
    console_lock();
    printf("TX> ");
    fflush(stdout);
    console_unlock();
}

static void print_help(void)
{
    console_lock();
    printf("\n[TX] Lenh dieu khien (go chuoi bat ky + Enter de gui):\n");
    printf("  /help             : Xem huong dan\n");
    printf("  /status           : Xem cau hinh TX/RX va mode hien tai\n");
    printf("  /warmup <0..32>   : So goi gia thich nghi truoc payload (mac dinh %u)\n",
           (unsigned)DEFAULT_WARMUP_PKT);
    printf("  /rate <0..13>     : Dat tran toc do ADAPTIVE\n");
    printf("  /fixed <0..13>    : Khoa cung toc do (FIXED)\n");
    printf("  /auto             : Quay ve ADAPTIVE\n");
    printf("  /bench [1..16384] : Gui chuoi ASCII kiem thu (mac dinh %u B)\n",
           (unsigned)BENCH_DEFAULT_LEN);
    fflush(stdout);
    console_unlock();
}

static void print_status(void)
{
    uint16_t wb = (uint16_t)((uint16_t)s_warmup_pkts * WARMUP_PKT_BYTES);
    console_lock();
    printf("[TX] STATUS CPU=240MHz | TX=(D:GPIO%d, S:GPIO%d) | RX=(D:GPIO%d, S:GPIO%d)\n",
           TX_PIN_D, TX_PIN_S, RX_PIN_D, RX_PIN_S);
    printf("[TX] MODE=%s target_R=%u warmup=%u goi (%u B)\n",
           (s_fixed_mode != 0U) ? "FIXED" : "ADAPTIVE",
           (unsigned)((s_fixed_mode != 0U) ? s_fixed_rate : s_max_rate),
           (unsigned)s_warmup_pkts, (unsigned)wb);
    fflush(stdout);
    console_unlock();
}

/* Đóng gói payload vào DSCH envelope và truyền bằng `ds_tx_send_stream()`. */
static void send_user_message(const char *data, size_t len)
{
    if (s_tx == NULL || len == 0U) {
        return;
    }
    if (len > CLI_MAX_LEN) {
        len = CLI_MAX_LEN;
    }

    memcpy(s_tx_msg, data, len);
    uint16_t warmup_bytes = (uint16_t)((uint16_t)s_warmup_pkts * WARMUP_PKT_BYTES);
    uint32_t total_bytes = (uint32_t)DSCH_HDR_LEN + (uint32_t)warmup_bytes + (uint32_t)len;

    s_env_ctx.msg = s_tx_msg;
    s_env_ctx.msg_len = (uint16_t)len;
    s_env_ctx.warmup_bytes = warmup_bytes;

    (void)ds_tx_set_rate_cfg(s_tx, s_fixed_mode, s_fixed_rate, s_max_rate);

    uint8_t target_r = (s_fixed_mode != 0U) ? s_fixed_rate : s_max_rate;
    uint8_t mode_tag = (uint8_t)((s_fixed_mode ? 0x80U : 0x00U) | (target_r & 0x0FU));
    uint8_t sid = s_next_sid;
    s_next_sid = (s_next_sid == 255U) ? 1U : (uint8_t)(s_next_sid + 1U);

    console_lock();
    if (len <= 100U) {
        printf("\n[TX] SEND sid=%u mode=%s warmup=%u goi (%u B) msg=\"%.*s\" (%u B) total=%" PRIu32 " B\n",
               (unsigned)sid,
               (s_fixed_mode != 0U) ? "FIXED" : "ADAPTIVE",
               (unsigned)s_warmup_pkts, (unsigned)warmup_bytes,
               (int)len, data, (unsigned)len, total_bytes);
    } else {
        printf("\n[TX] SEND sid=%u mode=%s warmup=%u goi (%u B) msg=\"%.60s...\" (%u B) total=%" PRIu32 " B\n",
               (unsigned)sid,
               (s_fixed_mode != 0U) ? "FIXED" : "ADAPTIVE",
               (unsigned)s_warmup_pkts, (unsigned)warmup_bytes,
               data, (unsigned)len, total_bytes);
    }
    fflush(stdout);
    console_unlock();

    ds_tx_stats_t st;
    memset(&st, 0, sizeof(st));
    int64_t t0 = esp_timer_get_time();
    ds_err_t err = ds_tx_send_stream(s_tx, sid, mode_tag, total_bytes, &st);
    int64_t t1 = esp_timer_get_time();
    safe_pins_idle(TX_PIN_D, TX_PIN_S);

    int64_t dt_us = t1 - t0;
    console_lock();
    if (err == DS_OK) {
        uint32_t kbps_x100 = (dt_us > 0)
            ? (uint32_t)(((uint64_t)total_bytes * 800000ULL) / (uint64_t)dt_us)
            : 0U;
        printf("[TX] DONE status=OK frames=%" PRIu32 " retries=%" PRIu32 " time=%" PRId64
               " us total_rate=%" PRIu32 ".%02" PRIu32 " kbps crc32=0x%08" PRIX32 "\n",
               st.total_tx_frames, st.retransmissions, dt_us,
               kbps_x100 / 100U, kbps_x100 % 100U, st.global_crc32);
    } else {
        printf("[TX] DONE status=ERR code=%s frames=%" PRIu32 " retries=%" PRIu32 "\n",
               ds_diag_err_name(err), st.total_tx_frames, st.retransmissions);
    }
    fflush(stdout);
    console_unlock();
}

/* Sinh mẫu chuỗi ASCII dễ đọc và lặp lại được để đo tốc độ bằng lệnh `/bench`. */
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
            console_lock();
            printf("[TX] OK mode=ADAPTIVE max_rate=R%u\n", (unsigned)s_max_rate);
            fflush(stdout);
            console_unlock();
        } else if (strncmp(line, "/warmup ", 8) == 0) {
            long val = strtol(line + 8, NULL, 10);
            if (val < 0L) val = 0L;
            if (val > (long)MAX_WARMUP_PKT) val = (long)MAX_WARMUP_PKT;
            s_warmup_pkts = (uint8_t)val;
            console_lock();
            printf("[TX] OK warmup=%u goi (%u B)\n",
                   (unsigned)s_warmup_pkts,
                   (unsigned)((uint16_t)s_warmup_pkts * WARMUP_PKT_BYTES));
            fflush(stdout);
            console_unlock();
        } else if (strncmp(line, "/rate ", 6) == 0) {
            long val = strtol(line + 6, NULL, 10);
            if (val < 0L) val = 0L;
            if (val >= (long)DS_RATE_COUNT) val = (long)(DS_RATE_COUNT - 1U);
            s_fixed_mode = 0U;
            s_max_rate = (uint8_t)val;
            console_lock();
            printf("[TX] OK mode=ADAPTIVE max_rate=R%u\n", (unsigned)s_max_rate);
            fflush(stdout);
            console_unlock();
        } else if (strncmp(line, "/fixed ", 7) == 0) {
            long val = strtol(line + 7, NULL, 10);
            if (val < 0L) val = 0L;
            if (val >= (long)DS_RATE_COUNT) val = (long)(DS_RATE_COUNT - 1U);
            s_fixed_mode = 1U;
            s_fixed_rate = (uint8_t)val;
            console_lock();
            printf("[TX] OK mode=FIXED rate=R%u\n", (unsigned)s_fixed_rate);
            fflush(stdout);
            console_unlock();
        } else if (strcmp(line, "/bench") == 0) {
            send_bench_payload(BENCH_DEFAULT_LEN);
        } else if (strncmp(line, "/bench ", 7) == 0) {
            long val = strtol(line + 7, NULL, 10);
            if (val < 1L) val = 1L;
            if (val > (long)CLI_MAX_LEN) val = (long)CLI_MAX_LEN;
            send_bench_payload((size_t)val);
        } else {
            console_lock();
            printf("[TX] ERR lenh khong hop le (go /help)\n");
            fflush(stdout);
            console_unlock();
        }
    } else {
        send_user_message(line, len);
    }

    print_prompt();
}

/* Task RX chạy độc lập trên Core 1 (ưu tiên cao hơn TX để đảm bảo timing lấy mẫu & ACK). */
static void rx_task(void *arg)
{
    (void)arg;
    ds_rx_config_t rx_cfg = DS_RX_CONFIG_DEFAULT(RX_PIN_D, RX_PIN_S);
    rx_cfg.enable_trace = false;
    rx_cfg.on_session_start_cb = rx_on_session_start;
    rx_cfg.on_payload_cb = rx_on_payload;

    ds_err_t err = ds_rx_init(&rx_cfg, &s_rx);
    if (err != DS_OK) {
        console_lock();
        printf("[RX] ERR ds_rx_init=%s\n", ds_diag_err_name(err));
        fflush(stdout);
        console_unlock();
        vTaskDelete(NULL);
        return;
    }

    console_lock();
    printf("[RX] Ready on Core 1 | D=GPIO%d, S=GPIO%d | max=%u B\n",
           RX_PIN_D, RX_PIN_S, (unsigned)CLI_MAX_LEN);
    fflush(stdout);
    console_unlock();

    for (;;) {
        ds_rx_stats_t st;
        memset(&st, 0, sizeof(st));
        err = ds_rx_receive_session(s_rx, RX_WAIT_SLICE_MS, &st);
        if (err == DS_OK) {
            print_rx_report(&st);
            print_prompt();
        } else if (err != DS_ERR_TIMEOUT_WAKE) {
            safe_pins_idle(RX_PIN_D, RX_PIN_S);
            console_lock();
            printf("[RX] ERR code=%s sid=%u bytes=%" PRIu64 "\n",
                   ds_diag_err_name(err), (unsigned)st.session_id,
                   st.valid_unique_payload_bytes);
            fflush(stdout);
            console_unlock();
        }
    }
}

/* Task TX + CLI UART0 chạy trên Core 0. */
static void tx_cli_task(void *arg)
{
    (void)arg;
    ds_tx_config_t tx_cfg = DS_TX_CONFIG_DEFAULT(TX_PIN_D, TX_PIN_S);
    tx_cfg.enable_trace = false;
    tx_cfg.fill_payload_cb = tx_fill_cb;
    tx_cfg.user_ctx = &s_env_ctx;

    ds_err_t err = ds_tx_init(&tx_cfg, &s_tx);
    if (err != DS_OK) {
        console_lock();
        printf("[TX] ERR ds_tx_init=%s\n", ds_diag_err_name(err));
        fflush(stdout);
        console_unlock();
        vTaskDelete(NULL);
        return;
    }

    /* Dùng driver UART0 với tx_buffer_size=0 để đọc không chặn (paste 16KB+) mà không xung đột printf(). */
    (void)uart_driver_install(UART_NUM_0, 20480, 0, 0, NULL, 0);

    console_lock();
    printf("[TX] Ready on Core 0 | D=GPIO%d, S=GPIO%d | UART0=115200 | warmup=%u goi (%u B)\n",
           TX_PIN_D, TX_PIN_S,
           (unsigned)s_warmup_pkts,
           (unsigned)((uint16_t)s_warmup_pkts * WARMUP_PKT_BYTES));
    printf("[TX] Go chuoi bat ky + Enter, /bench [bytes], hoac /help de xem lenh.\n");
    fflush(stdout);
    console_unlock();
    print_prompt();

    size_t cli_len = 0U;
    bool cli_truncated = false;
    uint8_t rx_chunk[256];

    for (;;) {
        int n = uart_read_bytes(UART_NUM_0, rx_chunk, sizeof(rx_chunk), pdMS_TO_TICKS(20));
        if (n <= 0) {
            continue;
        }
        for (int i = 0; i < n; i++) {
            uint8_t ch = rx_chunk[i];
            if (ch == '\r' || ch == '\n') {
                if (cli_len > 0U) {
                    if (cli_truncated) {
                        console_lock();
                        printf("\n[TX] WARN: chuoi vuot qua %u B, da cat o %u B\n",
                               (unsigned)CLI_MAX_LEN, (unsigned)CLI_MAX_LEN);
                        fflush(stdout);
                        console_unlock();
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
    safe_pins_idle(TX_PIN_D, TX_PIN_S);
    safe_pins_idle(RX_PIN_D, RX_PIN_S);

    s_console_mtx = xSemaphoreCreateMutex();

    console_lock();
    printf("\n=== DSAd Dual-Core TX+RX (ESP32 DevKit v1, 240 MHz) ===\n");
    printf("TX (Core 0): GPIO%d(D), GPIO%d(S) | RX (Core 1): GPIO%d(D), GPIO%d(S)\n",
           TX_PIN_D, TX_PIN_S, RX_PIN_D, RX_PIN_S);
    printf("Loopback noi bo: 18<->25, 19<->26 | UART2 (16/17) de trong.\n");
    fflush(stdout);
    console_unlock();

#if !CONFIG_FREERTOS_UNICORE
    xTaskCreatePinnedToCore(rx_task, "dsad_rx", 6144, NULL, 10, NULL, 1);
    xTaskCreatePinnedToCore(tx_cli_task, "dsad_tx_cli", 8192, NULL, 8, NULL, 0);
#else
    xTaskCreate(rx_task, "dsad_rx", 6144, NULL, 10, NULL);
#endif
}
