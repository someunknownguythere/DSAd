#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DS_ADAPT_TH_UP_PCT     3U   /* Upgrade when err_ratio_pct < 3% */
#define DS_ADAPT_TH_DOWN_PCT   15U  /* Downgrade when err_ratio_pct > 15% */
#define DS_ADAPT_K_UP_FAST     2U   /* Consecutive good ACKs before step-up */
#define DS_ADAPT_COOLDOWN      12U  /* Hold-off packets after fail/downgrade */

/** Tx link-rate adaptation state (3-zone hysteresis). */
typedef struct {
    uint8_t cur_rate;      /* Committed R_old */
    uint8_t next_rate;     /* Candidate R_new for next DATA HDR1.RATE_ID */
    uint8_t max_rate;      /* Upper allowed rate (clamped to DS_RATE_COUNT-1) */
    uint8_t good_streak;   /* Consecutive clean ACKs */
    uint8_t cooldown_cnt;  /* Remaining hold-off packets before stepping up */
    uint8_t fixed_mode;    /* 1 = lock to fixed_rate */
    uint8_t fixed_rate;    /* Target fixed rate when fixed_mode == 1 */
} ds_adapt_ctx_t;

/**
 * @brief Initialize adaptation context. Starts at base rate (or fixed_rate).
 */
void ds_adapt_init(ds_adapt_ctx_t *ctx, uint8_t fixed_mode,
                   uint8_t fixed_rate, uint8_t max_rate);

/**
 * @brief Feed CH_QUALITY from a valid ACK; updates and returns next_rate.
 * Does NOT advance cur_rate; call ds_adapt_on_rate_commit() when echoed ACK arrives.
 */
uint8_t ds_adapt_on_ack(ds_adapt_ctx_t *ctx, uint8_t glitch_warn,
                        uint8_t err_ratio_pct);

/**
 * @brief Commit a rate transition after Rx echoes the new rate in ACK.
 */
void ds_adapt_on_rate_commit(ds_adapt_ctx_t *ctx, uint8_t committed_rate);

/**
 * @brief React to ACK timeout / CRC error / echo mismatch.
 * Cancels pending upgrade, steps down by 1 (if not fixed), and arms cooldown.
 * @return Updated rate (R_old / next_rate).
 */
uint8_t ds_adapt_on_timeout(ds_adapt_ctx_t *ctx);

/**
 * @brief Reset adaptation back to base rate (0) on link recovery or new session.
 */
void ds_adapt_on_link_reset(ds_adapt_ctx_t *ctx);

#ifdef __cplusplus
}
#endif
