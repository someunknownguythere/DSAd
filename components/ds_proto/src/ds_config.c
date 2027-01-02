/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/**
 * @file ds_config.c
 * @brief Bảng cấu hình 14 mức tốc độ vật lý, quy đổi chu kỳ CPU động và kiểm chứng bất biến thời gian.
 *
 * Vai trò trong kiến trúc 4 tầng:
 * - Thuộc Tầng 2 (PHY & Cấu hình thời gian).
 * - Lưu trữ bảng `s_rate_table[0..13]` từ 25 kbps (RATE 0, 40 us/bit) đến 2.50 Mbps (RATE 13, 0.40 us/bit).
 * - Thực hiện thuật toán quy đổi động từ `hold_ns` + `cpu_freq_mhz` sang chu kỳ CPU cho từng nền tảng
 *   (ESP32 240 MHz, ESP32-C3 160 MHz, ESP8266 80 MHz, Mock,...) và xác minh 6 bất biến an toàn thời gian
 *   nhằm đảm bảo không xảy ra xung đột bus bán song công hay chết khóa (deadlock) giữa Tx và Rx.
 */
#include "ds_config_priv.h"
#include "hal/ds_hal.h"

/*
 * Bảng tốc độ có thể cập nhật trường chu kỳ; khởi tạo sẵn giá trị tham chiếu ở 240 MHz
 * và sẽ được quy đổi lại trong `ds_config_init()` nếu CPU chạy ở tần số khác.
 */
static ds_rate_profile_t s_rate_table[DS_RATE_COUNT] = {
    /* RATE 0 (Cơ sở): T_hold = 40.00 us (~25 kbps), bỏ phiếu N=9, drive_low=1 (5mA), payload=20B (T_data_max=7.76 ms < 8.30 ms) */
    { .hold_ns = 40000U, .hold_cycles = 9600U, .win_start_cycles = 1440U, .win_step_cycles = 480U,
      .vote_n = 9U, .vote_thresh = 5U, .drive_low = 1U, .max_payload = 20U },
    /* RATE 1: T_hold = 20.00 us (~50 kbps), payload=44B (T_data_max=7.72 ms) */
    { .hold_ns = 20000U, .hold_cycles = 4800U, .win_start_cycles = 720U,  .win_step_cycles = 240U,
      .vote_n = 9U, .vote_thresh = 5U, .drive_low = 1U, .max_payload = 44U },
    /* RATE 2: T_hold = 12.50 us (~80 kbps), payload=76B (T_data_max=8.03 ms) */
    { .hold_ns = 12500U, .hold_cycles = 3000U, .win_start_cycles = 450U,  .win_step_cycles = 150U,
      .vote_n = 9U, .vote_thresh = 5U, .drive_low = 1U, .max_payload = 76U },
    /* RATE 3: T_hold = 8.00 us (~125 kbps), bỏ phiếu N=7 (ngưỡng 4), payload=120B (T_data_max=7.96 ms) */
    { .hold_ns = 8000U,  .hold_cycles = 1920U, .win_start_cycles = 288U,  .win_step_cycles = 128U,
      .vote_n = 7U, .vote_thresh = 4U, .drive_low = 1U, .max_payload = 120U },
    /* RATE 4: T_hold = 5.00 us (~200 kbps), N=7, payload=127B (tối đa 7-bit LEN, T_data_max=5.25 ms) */
    { .hold_ns = 5000U,  .hold_cycles = 1200U, .win_start_cycles = 180U,  .win_step_cycles = 80U,
      .vote_n = 7U, .vote_thresh = 4U, .drive_low = 1U, .max_payload = 127U },
    /* RATE 5: T_hold = 3.33 us (~300 kbps), N=7, payload=127B */
    { .hold_ns = 3333U,  .hold_cycles = 800U,  .win_start_cycles = 120U,  .win_step_cycles = 53U,
      .vote_n = 7U, .vote_thresh = 4U, .drive_low = 1U, .max_payload = 127U },
    /* RATE 6: T_hold = 2.50 us (~400 kbps), drive tiêu chuẩn (20mA), N=5 (ngưỡng 3), payload=127B */
    { .hold_ns = 2500U,  .hold_cycles = 600U,  .win_start_cycles = 90U,   .win_step_cycles = 60U,
      .vote_n = 5U, .vote_thresh = 3U, .drive_low = 0U, .max_payload = 127U },
    /* RATE 7: T_hold = 2.00 us (~500 kbps), N=5, payload=127B */
    { .hold_ns = 2000U,  .hold_cycles = 480U,  .win_start_cycles = 72U,   .win_step_cycles = 48U,
      .vote_n = 5U, .vote_thresh = 3U, .drive_low = 0U, .max_payload = 127U },
    /* RATE 8: T_hold = 1.50 us (~667 kbps), N=1 (lấy mẫu 20% + trễ APB), payload=127B */
    { .hold_ns = 1500U,  .hold_cycles = 360U,  .win_start_cycles = 72U,   .win_step_cycles = 0U,
      .vote_n = 1U, .vote_thresh = 1U, .drive_low = 0U, .max_payload = 127U },
    /* RATE 9: T_hold = 1.20 us (~833 kbps), N=1 (lấy mẫu 20% + trễ APB), payload=127B */
    { .hold_ns = 1200U,  .hold_cycles = 288U,  .win_start_cycles = 58U,   .win_step_cycles = 0U,
      .vote_n = 1U, .vote_thresh = 1U, .drive_low = 0U, .max_payload = 127U },
    /* RATE 10: T_hold = 0.90 us (~1.11 Mbps), N=1 (lấy mẫu 20% + trễ APB), payload=127B */
    { .hold_ns = 900U,   .hold_cycles = 216U,  .win_start_cycles = 43U,   .win_step_cycles = 0U,
      .vote_n = 1U, .vote_thresh = 1U, .drive_low = 0U, .max_payload = 127U },
    /* RATE 11: T_hold = 0.60 us (~1.67 Mbps), N=1 (lấy mẫu 20% + trễ APB), payload=127B */
    { .hold_ns = 600U,   .hold_cycles = 144U,  .win_start_cycles = 29U,   .win_step_cycles = 0U,
      .vote_n = 1U, .vote_thresh = 1U, .drive_low = 0U, .max_payload = 127U },
    /* RATE 12: T_hold = 0.50 us (~2.00 Mbps), N=1 (lấy mẫu 20% + trễ APB), payload=127B */
    { .hold_ns = 500U,   .hold_cycles = 120U,  .win_start_cycles = 24U,   .win_step_cycles = 0U,
      .vote_n = 1U, .vote_thresh = 1U, .drive_low = 0U, .max_payload = 127U },
    /* RATE 13: T_hold = 0.40 us (~2.50 Mbps), N=1 (lấy mẫu 20% + trễ APB), payload=127B */
    { .hold_ns = 400U,   .hold_cycles = 96U,   .win_start_cycles = 19U,   .win_step_cycles = 0U,
      .vote_n = 1U, .vote_thresh = 1U, .drive_low = 0U, .max_payload = 127U },
};

/* Tần số CPU hiện đang được dùng để tính các giá trị chu kỳ trong `s_rate_table`. */
static uint32_t s_configured_mhz = 240U;

/* Làm tròn lên từ nanosecond sang microsecond: ceil(ns / 1000). */
static uint32_t DS_IRAM_ATTR ds_ceil_us_from_ns(uint64_t ns) {
    return (uint32_t)((ns + 999ULL) / 1000ULL);
}

/*
 * Thuật toán quy đổi động chu kỳ CPU từ `hold_ns` và `cpu_freq_mhz`:
 * 1. Bỏ qua nếu `cpu_freq_mhz == 0` hoặc trùng tần số đã cấu hình (đảm bảo idempotent).
 * 2. Với mỗi mức tốc độ 0..13:
 *    - `hold_cycles = round(hold_ns * cpu_freq_mhz / 1000)` (cộng 500 trước khi chia 1000 để làm tròn gần nhất).
 *      Kẹp tối thiểu 4 chu kỳ để vòng chờ phần cứng luôn hợp lệ ngay cả ở tần số thấp.
 *    - Nếu `vote_n > 1`: `win_start_cycles = round(hold_cycles * 15%)`, `win_span = floor(hold_cycles * 40%)`
 *      để trải đều `vote_n` mẫu trong khoảng ổn định [15% .. 55%] của bit, và `win_step_cycles = win_span / (vote_n - 1)`.
 *    - Nếu `vote_n == 1`: lấy mẫu đơn tại `win_start_cycles = round(hold_cycles * 20%)`, `win_step_cycles = 0`
 *      (cộng trễ đọc APB GPIO tự nhiên để mẫu rơi quanh giữa bit ở RATE 8..13).
 */
void ds_config_init(uint32_t cpu_freq_mhz) {
    if (cpu_freq_mhz == 0U || cpu_freq_mhz == s_configured_mhz) {
        return;
    }

    for (uint8_t i = 0U; i < DS_RATE_COUNT; i++) {
        ds_rate_profile_t *p = &s_rate_table[i];
        uint32_t hold_cyc = (uint32_t)(((uint64_t)p->hold_ns * (uint64_t)cpu_freq_mhz + 500ULL) / 1000ULL);
        if (hold_cyc < 4U) {
            hold_cyc = 4U;
        }
        uint32_t win_start;
        uint32_t win_step;
        if (p->vote_n > 1U) {
            win_start = (hold_cyc * 15U + 50U) / 100U;
            uint32_t win_span = (hold_cyc * 40U) / 100U;
            win_step = win_span / (uint32_t)(p->vote_n - 1U);
        } else {
            win_start = (hold_cyc * 20U + 50U) / 100U;
            win_step = 0U;
        }

        p->hold_cycles = hold_cyc;
        p->win_start_cycles = win_start;
        p->win_step_cycles = win_step;
    }
    s_configured_mhz = cpu_freq_mhz;
}

const ds_rate_profile_t *ds_config_get_rate_table(void) {
    return s_rate_table;
}

const ds_rate_profile_t *DS_IRAM_ATTR ds_config_get_rate(uint8_t rate_id) {
    if (rate_id >= DS_RATE_COUNT) {
        rate_id = (uint8_t)(DS_RATE_COUNT - 1U);
    }
    return &s_rate_table[rate_id];
}

uint8_t DS_IRAM_ATTR ds_config_max_payload(uint8_t rate_id) {
    return ds_config_get_rate(rate_id)->max_payload;
}

uint32_t DS_IRAM_ATTR ds_config_idle_rearm_us(uint8_t rate_id) {
    uint32_t two_hold = ds_ceil_us_from_ns(2ULL * (uint64_t)ds_config_get_rate(rate_id)->hold_ns);
    return (two_hold < DS_T_IDLE_REARM_MAX_US) ? two_hold : DS_T_IDLE_REARM_MAX_US;
}

uint32_t ds_config_guard_rx_us(uint8_t rate_id) {
    uint32_t four_hold = ds_ceil_us_from_ns(4ULL * (uint64_t)ds_config_get_rate(rate_id)->hold_ns);
    return (four_hold > DS_T_GUARD_RX_MIN_US) ? four_hold : DS_T_GUARD_RX_MIN_US;
}

uint32_t ds_config_guard_tx_us(uint8_t rate_id) {
    uint32_t four_hold = ds_ceil_us_from_ns(4ULL * (uint64_t)ds_config_get_rate(rate_id)->hold_ns);
    return (four_hold > DS_T_GUARD_TX_MIN_US) ? four_hold : DS_T_GUARD_TX_MIN_US;
}

/*
 * Kiểm chứng toàn bộ 6 bất biến an toàn thời gian (Safety Timing Invariants):
 *
 * Bất biến 0 (Thứ tự thời gian toàn cục ở mức phiên & RATE 0):
 *  - `T_hold(0) < T_wake_min_valid < T_wake`: phân biệt rạch ròi 1 bit (0,0) ở RATE 0 với xung Wake.
 *  - `T_ctrl_stats_max + T_guard_tx(0) < T_rx_eof_linger`: khung CTRL_STATS (106 chuyển trạng thái)
 *    phát xong gọn bên trong cửa sổ lưu lại EOF của Rx.
 *  - `T_rx_fallback_base < T_tx_re_wake_delay`: đảm bảo Rx đã hạ về RATE 0 TRƯỚC khi Tx phát lại Wake.
 *  - `T_rx_session_timeout < T_tx_session_abort`: Rx kết thúc phiên trước khi Tx từ bỏ hoàn toàn.
 *
 * Với mỗi mức tốc độ `r` từ 0..13, kiểm tra tính hợp lệ của hồ sơ (`vote_n` lẻ >= 1: 1, 3, 5, 7 hoặc 9,
 * `vote_thresh = vote_n/2 + 1`, `max_payload` hợp lệ) và 5 bất biến theo từng tốc độ:
 *  - Bất biến 1: `T_guard_rx(R) <= T_rx_ack_deadline < T_tx_ack_timeout`
 *                (Rx kịp đổi chiều gửi ACK trước deadline, và deadline phải nhỏ hơn timeout chờ ACK của Tx).
 *  - Bất biến 2: `T_guard_tx(R) < T_rx_commit`
 *                (Tx kịp đổi chiều phát khung thử nghiệm trong cửa sổ TRIAL của Rx).
 *  - Bất biến 3: Biên độ chờ truyền lại (Retry wait margins):
 *                + Cùng tốc độ: `T_rx_ack_deadline + T_ack_max(R) < T_tx_retry_wait_same`
 *                + Có chuyển tốc độ: `T_rx_ack_deadline + T_ack_max(R) + T_rx_commit < T_tx_retry_wait_switch`
 *                (đảm bảo ACK trễ hoặc cửa sổ TRIAL của Rx đã kết thúc hoàn toàn trước khi Tx phát lại).
 *  - Bất biến 4: `4 * (T_data_max(R) + T_tx_retry_wait_switch) < T_rx_fallback_base`
 *                (cả 4 lượt truyền — 1 lần đầu + 3 lần retry — đều nằm gọn trước khi Rx tự hạ về RATE 0).
 *  - Bất biến 5: `T_tx_retry_wait_same + T_data_max(R) < T_rx_eof_linger`
 *                (nếu ACK của khung DATA_EOF bị mất, lần truyền lại cuối vẫn kịp đến trong `EOF_LINGER`).
 */
bool ds_config_verify_invariants(void) {
    const uint32_t hold0_us = ds_ceil_us_from_ns(s_rate_table[DS_BASE_RATE_ID].hold_ns);
    const uint32_t guard_tx0_us = ds_config_guard_tx_us(DS_BASE_RATE_ID);
    /* Khung CTRL_STATS gồm: SOF(1) + (HDR(2) + LEN(9) + CRC16(2))*8 + STOP(1) = 106 lần chuyển trạng thái */
    const uint32_t ctrl_stats_max_us = ds_ceil_us_from_ns(
        106ULL * (uint64_t)s_rate_table[DS_BASE_RATE_ID].hold_ns);

    /* Bất biến toàn cục: thứ tự ngưỡng Wake, CTRL_STATS nằm trong EOF linger, và thứ tự fallback/abort. */
    if (!(hold0_us < DS_T_WAKE_MIN_VALID_US &&
          DS_T_WAKE_MIN_VALID_US < DS_T_WAKE_US)) {
        return false;
    }
    if (!((ctrl_stats_max_us + guard_tx0_us) < (DS_T_RX_EOF_LINGER_MS * 1000U))) {
        return false;
    }
    if (!(DS_T_RX_FALLBACK_BASE_MS < DS_T_TX_RE_WAKE_DELAY_MS)) {
        return false;
    }
    if (!(DS_T_RX_SESSION_TIMEOUT_MS < DS_T_TX_SESSION_ABORT_MS)) {
        return false;
    }

    for (uint8_t r = 0U; r < DS_RATE_COUNT; r++) {
        const ds_rate_profile_t *p = &s_rate_table[r];
        if (p->hold_ns == 0U || p->vote_n < 1U || (p->vote_n & 1U) == 0U) {
            return false;
        }
        if (p->vote_thresh != (uint8_t)((p->vote_n / 2U) + 1U)) {
            return false;
        }
        if (p->max_payload == 0U || p->max_payload > DS_MAX_PAYLOAD_LEN) {
            return false;
        }

        const uint32_t guard_rx = ds_config_guard_rx_us(r);
        const uint32_t guard_tx = ds_config_guard_tx_us(r);
        /* Số chuyển trạng thái tối đa của DATA: SOF(1) + (HDR(2)+CRC16(2))*8(32) + STOP(1) + payload*8 = 34 + 8*max_payload */
        const uint64_t data_tr = 34ULL + 8ULL * (uint64_t)p->max_payload;
        /* Số chuyển trạng thái của ACK: SOF(1) + 3*8(24) + STOP(1) = 26 */
        const uint64_t ack_tr = 2ULL + 8ULL * (uint64_t)DS_ACK_BYTES;
        const uint32_t data_max_us = ds_ceil_us_from_ns(data_tr * (uint64_t)p->hold_ns);
        const uint32_t ack_max_us = ds_ceil_us_from_ns(ack_tr * (uint64_t)p->hold_ns);

        /* 1. T_guard_rx(R) <= T_rx_ack_deadline < T_tx_ack_timeout */
        if (!(guard_rx <= DS_T_RX_ACK_DEADLINE_US &&
              DS_T_RX_ACK_DEADLINE_US < DS_T_TX_ACK_TIMEOUT_US)) {
            return false;
        }
        /* 2. T_guard_tx(R) < T_rx_commit */
        if (!(guard_tx < DS_T_RX_COMMIT_US)) {
            return false;
        }
        /* 3. Biên độ chờ truyền lại cho trường hợp giữ nguyên tốc độ và có chuyển tốc độ */
        if (!((DS_T_RX_ACK_DEADLINE_US + ack_max_us) < DS_T_TX_RETRY_WAIT_SAME_US)) {
            return false;
        }
        if (!((DS_T_RX_ACK_DEADLINE_US + ack_max_us + DS_T_RX_COMMIT_US) <
              DS_T_TX_RETRY_WAIT_SWITCH_US)) {
            return false;
        }
        /* 4. Toàn bộ (1 + DS_MAX_RETRIES) lượt truyền tối đa nằm gọn trước mốc Rx hạ về RATE 0 */
        if (!(((1U + DS_MAX_RETRIES) * (data_max_us + DS_T_TX_RETRY_WAIT_SWITCH_US)) <
              (DS_T_RX_FALLBACK_BASE_MS * 1000U))) {
            return false;
        }
        /* 5. Lần truyền lại khung cuối DATA_EOF nằm gọn trong cửa sổ EOF linger */
        if (!((DS_T_TX_RETRY_WAIT_SAME_US + data_max_us) <
              (DS_T_RX_EOF_LINGER_MS * 1000U))) {
            return false;
        }
    }

    return true;
}
