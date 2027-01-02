/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/*
 * Ví dụ ESP32-C3 SuperMini (160 MHz) — Firmware RX riêng (`c3_rx`).
 *
 * Chức năng:
 *   - Lắng nghe phiên DSAd trên cặp chân cố định `GPIO 3 (D)`, `GPIO 4 (S)`
 *     (dùng chung cặp chân với `c3_tx`, tránh hoàn toàn `GPIO 5..10` và USB `18/19`).
 *   - Tách tiêu đề ứng dụng DSCH (8 B), bỏ qua phần gói giả warmup, in chuỗi nhận được
 *     cùng báo cáo `[RX REPORT]` đầy đủ (Goodput Effective/Steady, PDR/Drop/AppLoss,
 *     histogram tốc độ R0..R13, lỗi vật lý, đối chiếu CRC-32 với TX).
 *   - Nối dây kiểm thử với ESP32 DevKit v1 TX:
 *       DevKit GPIO 18 (TX_D) <-> C3 GPIO 3 (D)
 *       DevKit GPIO 19 (TX_S) <-> C3 GPIO 4 (S)
 *       DevKit GND            <-> C3 GND (dây ngắn đi cặp sát D, S)
 */

#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "ds_diag.h"
#include "ds_rx.h"
#include "ds_types.h"

/* Chân Data-Strobe cố định cho ESP32-C3 SuperMini (né GPIO 5..10 và USB 18/19). */
#define APP_RX_PIN_D       3
#define APP_RX_PIN_S       4

#define MAX_MSG_LEN        16384U
#define DSCH_HDR_LEN       8U
#define WARMUP_PKT_BYTES   16U
#define RX_WAIT_SLICE_MS   500U

/* Bảng tốc độ bit thô (kbps), T_hold (0.01 µs) và max payload tương ứng RATE 0..13. */
static const uint16_t RATE_RAW_KBPS[DS_RATE_COUNT] = {
    25U, 50U, 80U, 125U, 200U, 300U, 400U, 500U, 667U, 833U, 1110U, 1670U, 2000U, 2500U
};
static const uint16_t RATE_THOLD_X100_US[DS_RATE_COUNT] = {
    4000U, 2000U, 1250U, 800U, 500U, 333U, 250U, 200U, 150U, 120U, 90U, 60U, 50U, 40U
};
static const uint8_t RATE_MAX_PAYLOAD[DS_RATE_COUNT] = {
    20U, 44U, 76U, 120U, 127U, 127U, 127U, 127U, 127U, 127U, 127U, 127U, 127U, 127U
};

static ds_rx_handle_t s_rx = NULL;

/* Bộ đệm tĩnh tách gói DSCH (0 malloc, không in log trong callback). */
static uint8_t  s_hdr_buf[DSCH_HDR_LEN];
static uint8_t  s_hdr_mask = 0U;
static bool     s_hdr_valid = false;
static uint16_t s_warmup_bytes = 0U;
static uint16_t s_msg_expected = 0U;
static uint16_t s_msg_received = 0U;
static uint8_t  s_session_mode_tag = 0U;
static char     s_msg_buf[MAX_MSG_LEN + 1U];
static char     s_hist[160];

/* Đưa 2 chân tín hiệu về trạng thái nghỉ an toàn INPUT + PULL-UP (dòng lái ~5 mA). */
static void safe_pins_idle(void)
{
    uint64_t mask = (1ULL << (uint32_t)APP_RX_PIN_D) | (1ULL << (uint32_t)APP_RX_PIN_S);
    gpio_config_t cfg = {
        .pin_bit_mask = mask,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    (void)gpio_config(&cfg);
    (void)gpio_set_drive_capability((gpio_num_t)APP_RX_PIN_D, GPIO_DRIVE_CAP_0);
    (void)gpio_set_drive_capability((gpio_num_t)APP_RX_PIN_S, GPIO_DRIVE_CAP_0);
}

/* Callback đầu phiên (CTRL_SYNC): đặt lại bộ đệm tách tiêu đề & chuỗi. KHÔNG in log ở đây. */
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
    s_msg_buf[0] = '\0';
}

/*
 * Callback nhận payload theo `offset` tuyệt đối (an toàn với C1 re-slice 64/32/16 B).
 * KHÔNG gọi `printf()` hay `ESP_LOG*` trong callback để giữ deadline phản hồi ACK < 400 µs.
 */
static bool rx_on_payload(uint32_t offset, const uint8_t *src, size_t len,
                          void *user_ctx)
{
    (void)user_ctx;
    for (size_t i = 0U; i < len; i++) {
        uint32_t pos = offset + (uint32_t)i;
        if (pos < DSCH_HDR_LEN) {
            s_hdr_buf[pos] = src[i];
            s_hdr_mask |= (uint8_t)(1U << pos);
            if (s_hdr_mask == 0xFFU && !s_hdr_valid) {
                if (s_hdr_buf[0] == (uint8_t)'D' && s_hdr_buf[1] == (uint8_t)'S' &&
                    s_hdr_buf[2] == (uint8_t)'C' && s_hdr_buf[3] == (uint8_t)'H') {
                    s_warmup_bytes = (uint16_t)s_hdr_buf[4] | ((uint16_t)s_hdr_buf[5] << 8);
                    uint16_t mlen  = (uint16_t)s_hdr_buf[6] | ((uint16_t)s_hdr_buf[7] << 8);
                    if (mlen > MAX_MSG_LEN) {
                        mlen = MAX_MSG_LEN;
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
                if (idx < MAX_MSG_LEN) {
                    s_msg_buf[idx] = (char)src[i];
                    s_msg_received++;
                    uint16_t nul_pos = (s_msg_received <= s_msg_expected)
                                           ? s_msg_received : s_msg_expected;
                    if (nul_pos > MAX_MSG_LEN) {
                        nul_pos = MAX_MSG_LEN;
                    }
                    s_msg_buf[nul_pos] = '\0';
                }
            }
        }
    }
    return true;
}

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

    printf("\n================ [RX REPORT] ================\n");
    if (s_hdr_valid) {
        uint16_t print_len = (s_msg_received <= s_msg_expected) ? s_msg_received : s_msg_expected;
        if (print_len > MAX_MSG_LEN) {
            print_len = MAX_MSG_LEN;
        }
        s_msg_buf[print_len] = '\0';
        printf("MSG (sid=%u, %u/%u B): \"",
               (unsigned)st->session_id,
               (unsigned)s_msg_received, (unsigned)s_msg_expected);
        if (print_len <= 160U) {
            fwrite(s_msg_buf, 1U, print_len, stdout);
        } else {
            fwrite(s_msg_buf, 1U, 100U, stdout);
            printf(" ... (%u B)", (unsigned)print_len);
        }
        printf("\"\n");
    } else {
        printf("MSG (sid=%u, raw=%" PRIu64 " B): (khong tim thay header DSCH)\n",
               (unsigned)st->session_id, st->valid_unique_payload_bytes);
    }

    printf("MODE     : %s (TX yeu cau R%u) | Warmup: %u goi gia (%u B)\n",
           is_fixed ? "FIXED" : "ADAPTIVE",
           (unsigned)req_rate, (unsigned)warmup_pkts, (unsigned)s_warmup_bytes);
    printf("SPEED    : max=R%u (%u kbps tho, Thold=%u.%02u us, maxPL=%u B) | dom=R%u (%" PRIu32 " f)\n",
           (unsigned)max_r, (unsigned)RATE_RAW_KBPS[max_r],
           (unsigned)(RATE_THOLD_X100_US[max_r] / 100U),
           (unsigned)(RATE_THOLD_X100_US[max_r] % 100U),
           (unsigned)RATE_MAX_PAYLOAD[max_r],
           (unsigned)dom_r, dom_cnt);
    printf("RATE_HIST: %s\n", s_hist);
    printf("GOODPUT  : eff=%" PRIu32 ".%02" PRIu32 " kbps | steady=%" PRIu32 ".%02" PRIu32
           " kbps | setup=%" PRId64 " us | total=%" PRId64 ".%02" PRId64 " ms\n",
           eff_x100 / 100U, eff_x100 % 100U,
           ss_x100 / 100U, ss_x100 % 100U,
           t_setup,
           dt_eff / 1000LL,
           (dt_eff >= 0 ? (dt_eff % 1000LL) : 0LL) / 10LL);
    printf("LOSS/PDR : RawPDR=%" PRIu32 ".%02" PRIu32 "%% | Drop=%" PRIu32 ".%02" PRIu32
           "%% | AppLoss=%" PRIu32 ".%02" PRIu32 "%% | tx_f=%" PRIu32 " rx_ok=%" PRIu32 " dup=%" PRIu32 "\n",
           pdr_x100 / 100U, pdr_x100 % 100U,
           drop_x100 / 100U, drop_x100 % 100U,
           app_loss_x100 / 100U, app_loss_x100 % 100U,
           st->reported_tx_frames, st->rx_valid, st->frames_dup);
    printf("ERRORS   : sync_miss=%" PRId32 " crc_err=%" PRIu32 " phy_err=%" PRIu32
           " glitch=%" PRIu32 " revert=%" PRIu32 " fb=%" PRIu32 "\n",
           sync_miss, st->rx_crc_err, phy_err,
           st->err_glitch_total, st->trial_reverts, st->base_fallbacks);
    printf("CRC32    : RX=0x%08" PRIX32 " | TX=0x%08" PRIX32 " | %s\n",
           st->global_crc32, st->reported_tx_crc32,
           st->has_tx_stats ? (crc_match ? "MATCH (OK)" : "MISMATCH") : "(chua nhan CTRL_STATS)");
    printf("=============================================\n");
    fflush(stdout);
}

static void rx_task(void *arg)
{
    (void)arg;
    ds_rx_config_t rx_cfg = DS_RX_CONFIG_DEFAULT(APP_RX_PIN_D, APP_RX_PIN_S);
    rx_cfg.enable_trace = false;
    rx_cfg.on_session_start_cb = rx_on_session_start;
    rx_cfg.on_payload_cb = rx_on_payload;

    ds_err_t err = ds_rx_init(&rx_cfg, &s_rx);
    if (err != DS_OK) {
        printf("ERR ds_rx_init=%s\n", ds_diag_err_name(err));
        fflush(stdout);
        vTaskDelete(NULL);
        return;
    }

    printf("\n=== DSAd RX (ESP32-C3 SuperMini, 160 MHz) ===\n");
    printf("Terminal baud: 115200 | max=%u B | DSAd pins: D=GPIO%d, S=GPIO%d\n",
           (unsigned)MAX_MSG_LEN, APP_RX_PIN_D, APP_RX_PIN_S);
    printf("Dang lang nghe chuoi tu TX...\n");
    fflush(stdout);

    for (;;) {
        ds_rx_stats_t st;
        memset(&st, 0, sizeof(st));
        err = ds_rx_receive_session(s_rx, RX_WAIT_SLICE_MS, &st);
        if (err == DS_OK) {
            print_rx_report(&st);
        } else if (err != DS_ERR_TIMEOUT_WAKE) {
            safe_pins_idle();
            printf("[C3_RX] ERR code=%s sid=%u bytes=%" PRIu64 "\n",
                   ds_diag_err_name(err), (unsigned)st.session_id,
                   st.valid_unique_payload_bytes);
            fflush(stdout);
        }
    }
}

void app_main(void)
{
    safe_pins_idle();
    xTaskCreate(rx_task, "dsad_c3_rx", 6144, NULL, 10, NULL);
}
