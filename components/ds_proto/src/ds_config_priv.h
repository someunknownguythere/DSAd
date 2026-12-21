#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ds_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * Timing & Timeout Constants (fixed worst-case for RATE 0 per design spec)
 * ========================================================================= */
#define DS_T_WAKE_US                 150U   /* Wake (0,0) drive duration */
#define DS_T_WAKE_MIN_VALID_US       80U    /* Min (0,0) width to accept Wake */
#define DS_T_WAKE_GAP_US             200U   /* IDLE gap after Wake before CTRL_SYNC */
#define DS_T_BIT_TIMEOUT_US          200U   /* 5 * T_hold(0) */
#define DS_T_IDLE_REARM_MAX_US       80U    /* IDLE_QUALIFY = min(80, 2 * T_hold) */
#define DS_MAX_GLITCH_PER_BIT        3U     /* Max consecutive glitches per bit */
#define DS_GLITCH_WARN_THRESH        2U     /* C4: >= 2 glitches sets GLITCH_WARN */
#define DS_T_GUARD_RX_MIN_US         15U    /* max(15, 4 * T_hold(R)) */
#define DS_T_GUARD_TX_MIN_US         20U    /* max(20, 4 * T_hold(R)) */
#define DS_T_RX_ACK_DEADLINE_US      400U   /* Rx aborts ACK if past this */
#define DS_T_TX_ACK_TIMEOUT_US       500U   /* Tx ACK SOF wait limit */
#define DS_T_RX_COMMIT_US            800U   /* Rx TRIAL commit window */
#define DS_T_TX_RETRY_WAIT_SAME_US   1700U  /* Retry delay without rate switch */
#define DS_T_TX_RETRY_WAIT_SWITCH_US 2600U  /* Retry delay with rate switch */
#define DS_MAX_RETRIES               3U     /* 1 initial + 3 retries = 4 attempts */
#define DS_T_RX_FALLBACK_BASE_MS     50U    /* Rx auto-fallback to RATE 0 */
#define DS_T_TX_RE_WAKE_DELAY_MS     65U    /* Tx wait before re-Wake on RATE 0 */
#define DS_T_SYNC_PERIOD_MS          100U   /* Tx Wake + CTRL_SYNC retry period */
#define DS_T_SYNC_WAIT_MS            100U   /* Rx wait for CTRL_SYNC after Wake */
#define DS_T_RX_EOF_LINGER_MS        10U    /* Rx post-EOF linger (DUP / CTRL_STATS) */
#define DS_T_RX_SESSION_TIMEOUT_MS   2000U  /* Rx session abort at RATE 0 */
#define DS_T_TX_SESSION_ABORT_MS     3000U  /* Tx finite abort on total link loss */

/* Convenience accessor compatible with DS_RATE_TABLE[rate_id] */
#define DS_RATE_TABLE (ds_config_get_rate_table())

/**
 * @brief Scale hold_cycles, win_start_cycles, win_step_cycles from hold_ns.
 * Safe to call repeatedly with the same frequency (idempotent).
 */
void ds_config_init(uint32_t cpu_freq_mhz);

/** Return read-only pointer to DS_RATE_TABLE[0..DS_RATE_COUNT-1]. */
const ds_rate_profile_t *ds_config_get_rate_table(void);

/** Return profile for rate_id (clamped to DS_RATE_COUNT - 1). */
const ds_rate_profile_t *ds_config_get_rate(uint8_t rate_id);

/** Return max payload bytes for rate_id (16 / 32 / 64). */
uint8_t ds_config_max_payload(uint8_t rate_id);

/** Return T_idle_rearm(R) = min(80 us, 2 * T_hold(R)) in microseconds. */
uint32_t ds_config_idle_rearm_us(uint8_t rate_id);

/** Return T_guard_rx(R) = max(15 us, 4 * T_hold(R)) in microseconds. */
uint32_t ds_config_guard_rx_us(uint8_t rate_id);

/** Return T_guard_tx(R) = max(20 us, 4 * T_hold(R)) in microseconds. */
uint32_t ds_config_guard_tx_us(uint8_t rate_id);

/**
 * @brief Verify all 5 timing safety inequalities across RATE 0..11 (B5).
 * @return true if every invariant holds, false otherwise.
 */
bool ds_config_verify_invariants(void);

#ifdef __cplusplus
}
#endif
