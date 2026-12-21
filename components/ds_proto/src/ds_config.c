#include "ds_config_priv.h"

/* Mutable rate table initialized with 240 MHz reference cycles; scaled on init(). */
static ds_rate_profile_t s_rate_table[DS_RATE_COUNT] = {
    /* rate 0 (Base): 40.00 us, 25 kbps, N=9, drive_low=1, payload=16B */
    { .hold_ns = 40000U, .hold_cycles = 9600U, .win_start_cycles = 1920U, .win_step_cycles = 660U,
      .vote_n = 9U, .vote_thresh = 5U, .drive_low = 1U, .max_payload = 16U },
    /* rate 1: 20.00 us, 50 kbps */
    { .hold_ns = 20000U, .hold_cycles = 4800U, .win_start_cycles = 960U,  .win_step_cycles = 330U,
      .vote_n = 9U, .vote_thresh = 5U, .drive_low = 1U, .max_payload = 16U },
    /* rate 2: 12.50 us, 80 kbps */
    { .hold_ns = 12500U, .hold_cycles = 3000U, .win_start_cycles = 600U,  .win_step_cycles = 206U,
      .vote_n = 9U, .vote_thresh = 5U, .drive_low = 1U, .max_payload = 16U },
    /* rate 3: 8.00 us, 125 kbps */
    { .hold_ns = 8000U,  .hold_cycles = 1920U, .win_start_cycles = 384U,  .win_step_cycles = 132U,
      .vote_n = 9U, .vote_thresh = 5U, .drive_low = 1U, .max_payload = 16U },
    /* rate 4: 5.00 us, 200 kbps */
    { .hold_ns = 5000U,  .hold_cycles = 1200U, .win_start_cycles = 240U,  .win_step_cycles = 82U,
      .vote_n = 9U, .vote_thresh = 5U, .drive_low = 1U, .max_payload = 16U },
    /* rate 5: 3.33 us, 300 kbps */
    { .hold_ns = 3333U,  .hold_cycles = 800U,  .win_start_cycles = 160U,  .win_step_cycles = 55U,
      .vote_n = 9U, .vote_thresh = 5U, .drive_low = 1U, .max_payload = 16U },
    /* rate 6: 2.50 us, 400 kbps, drive_low=0, payload=32B */
    { .hold_ns = 2500U,  .hold_cycles = 600U,  .win_start_cycles = 120U,  .win_step_cycles = 41U,
      .vote_n = 9U, .vote_thresh = 5U, .drive_low = 0U, .max_payload = 32U },
    /* rate 7: 2.00 us, 500 kbps */
    { .hold_ns = 2000U,  .hold_cycles = 480U,  .win_start_cycles = 96U,   .win_step_cycles = 33U,
      .vote_n = 9U, .vote_thresh = 5U, .drive_low = 0U, .max_payload = 32U },
    /* rate 8: 1.50 us, 667 kbps, N=7 */
    { .hold_ns = 1500U,  .hold_cycles = 360U,  .win_start_cycles = 72U,   .win_step_cycles = 33U,
      .vote_n = 7U, .vote_thresh = 4U, .drive_low = 0U, .max_payload = 32U },
    /* rate 9: 1.20 us, 833 kbps, N=5, payload=64B */
    { .hold_ns = 1200U,  .hold_cycles = 288U,  .win_start_cycles = 58U,   .win_step_cycles = 39U,
      .vote_n = 5U, .vote_thresh = 3U, .drive_low = 0U, .max_payload = 64U },
    /* rate 10: 0.90 us, 1.11 Mbps, N=5 */
    { .hold_ns = 900U,   .hold_cycles = 216U,  .win_start_cycles = 43U,   .win_step_cycles = 29U,
      .vote_n = 5U, .vote_thresh = 3U, .drive_low = 0U, .max_payload = 64U },
    /* rate 11: 0.60 us, 1.67 Mbps, N=3 */
    { .hold_ns = 600U,   .hold_cycles = 144U,  .win_start_cycles = 29U,   .win_step_cycles = 39U,
      .vote_n = 3U, .vote_thresh = 2U, .drive_low = 0U, .max_payload = 64U },
};

static uint32_t s_configured_mhz = 240U;

static uint32_t ds_ceil_us_from_ns(uint64_t ns) {
    return (uint32_t)((ns + 999ULL) / 1000ULL);
}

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
        uint32_t win_start = (hold_cyc * 20U + 50U) / 100U;
        uint32_t win_span = (hold_cyc * 55U) / 100U;
        uint32_t win_step = (p->vote_n > 1U) ? (win_span / (uint32_t)(p->vote_n - 1U)) : 0U;

        p->hold_cycles = hold_cyc;
        p->win_start_cycles = win_start;
        p->win_step_cycles = win_step;
    }
    s_configured_mhz = cpu_freq_mhz;
}

const ds_rate_profile_t *ds_config_get_rate_table(void) {
    return s_rate_table;
}

const ds_rate_profile_t *ds_config_get_rate(uint8_t rate_id) {
    if (rate_id >= DS_RATE_COUNT) {
        rate_id = (uint8_t)(DS_RATE_COUNT - 1U);
    }
    return &s_rate_table[rate_id];
}

uint8_t ds_config_max_payload(uint8_t rate_id) {
    return ds_config_get_rate(rate_id)->max_payload;
}

uint32_t ds_config_idle_rearm_us(uint8_t rate_id) {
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

bool ds_config_verify_invariants(void) {
    const uint32_t hold0_us = ds_ceil_us_from_ns(s_rate_table[DS_BASE_RATE_ID].hold_ns);
    const uint32_t guard_tx0_us = ds_config_guard_tx_us(DS_BASE_RATE_ID);
    /* CTRL_STATS: SOF(1) + (HDR(2) + LEN(9) + CRC16(2))*8 + STOP(1) = 106 transitions */
    const uint32_t ctrl_stats_max_us = ds_ceil_us_from_ns(
        106ULL * (uint64_t)s_rate_table[DS_BASE_RATE_ID].hold_ns);

    /* Wake threshold ordering and CTRL_STATS inside EOF linger window. */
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
        if (p->hold_ns == 0U || p->vote_n < 3U || (p->vote_n & 1U) == 0U) {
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
        const uint64_t data_tr = 34ULL + 8ULL * (uint64_t)p->max_payload;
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
        /* 3. Retry wait margins for same-rate and rate-switch */
        if (!((DS_T_RX_ACK_DEADLINE_US + ack_max_us) < DS_T_TX_RETRY_WAIT_SAME_US)) {
            return false;
        }
        if (!((DS_T_RX_ACK_DEADLINE_US + ack_max_us + DS_T_RX_COMMIT_US) <
              DS_T_TX_RETRY_WAIT_SWITCH_US)) {
            return false;
        }
        /* 4. 4 attempts fit before Rx base fallback */
        if (!((4U * (data_max_us + DS_T_TX_RETRY_WAIT_SWITCH_US)) <
              (DS_T_RX_FALLBACK_BASE_MS * 1000U))) {
            return false;
        }
        /* 5. Final DATA_EOF retry fits within EOF linger */
        if (!((DS_T_TX_RETRY_WAIT_SAME_US + data_max_us) <
              (DS_T_RX_EOF_LINGER_MS * 1000U))) {
            return false;
        }
    }

    return true;
}
