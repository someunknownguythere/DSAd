#include "ds_adapt.h"

#include "ds_types.h"

void ds_adapt_init(ds_adapt_ctx_t *ctx, uint8_t fixed_mode,
                   uint8_t fixed_rate, uint8_t max_rate) {
    if (ctx == NULL) {
        return;
    }
    if (max_rate >= DS_RATE_COUNT) {
        max_rate = (uint8_t)(DS_RATE_COUNT - 1U);
    }
    if (fixed_rate > max_rate) {
        fixed_rate = max_rate;
    }

    ctx->max_rate = max_rate;
    ctx->fixed_mode = (fixed_mode != 0U) ? 1U : 0U;
    ctx->fixed_rate = fixed_rate;
    ctx->cur_rate = ctx->fixed_mode ? fixed_rate : DS_BASE_RATE_ID;
    ctx->next_rate = ctx->cur_rate;
    ctx->good_streak = 0U;
    ctx->cooldown_cnt = 0U;
}

uint8_t ds_adapt_on_ack(ds_adapt_ctx_t *ctx, uint8_t glitch_warn,
                        uint8_t err_ratio_pct) {
    if (ctx == NULL) {
        return DS_BASE_RATE_ID;
    }
    if (ctx->fixed_mode != 0U) {
        ctx->cur_rate = ctx->fixed_rate;
        ctx->next_rate = ctx->fixed_rate;
        return ctx->fixed_rate;
    }

    if (err_ratio_pct > DS_ADAPT_TH_DOWN_PCT) {
        ctx->next_rate = (ctx->cur_rate > DS_BASE_RATE_ID)
                             ? (uint8_t)(ctx->cur_rate - 1U)
                             : DS_BASE_RATE_ID;
        ctx->good_streak = 0U;
        ctx->cooldown_cnt = DS_ADAPT_COOLDOWN;
        return ctx->next_rate;
    }

    if (glitch_warn != 0U || err_ratio_pct >= DS_ADAPT_TH_UP_PCT) {
        ctx->next_rate = ctx->cur_rate;
        ctx->good_streak = 0U;
        return ctx->next_rate;
    }

    /* Clean ACK: err_ratio_pct < TH_UP and glitch_warn == 0 */
    if (ctx->cooldown_cnt > 0U) {
        ctx->cooldown_cnt--;
        ctx->good_streak = 0U;
        ctx->next_rate = ctx->cur_rate;
        return ctx->next_rate;
    }

    ctx->good_streak++;
    if (ctx->good_streak >= DS_ADAPT_K_UP_FAST && ctx->cur_rate < ctx->max_rate) {
        ctx->next_rate = (uint8_t)(ctx->cur_rate + 1U);
        ctx->good_streak = 0U;
    } else {
        ctx->next_rate = ctx->cur_rate;
    }

    return ctx->next_rate;
}

void ds_adapt_on_rate_commit(ds_adapt_ctx_t *ctx, uint8_t committed_rate) {
    if (ctx == NULL) {
        return;
    }
    if (ctx->fixed_mode != 0U) {
        ctx->cur_rate = ctx->fixed_rate;
        ctx->next_rate = ctx->fixed_rate;
        return;
    }
    if (committed_rate > ctx->max_rate) {
        committed_rate = ctx->max_rate;
    }
    ctx->cur_rate = committed_rate;
    ctx->next_rate = committed_rate;
}

uint8_t ds_adapt_on_timeout(ds_adapt_ctx_t *ctx) {
    if (ctx == NULL) {
        return DS_BASE_RATE_ID;
    }
    if (ctx->fixed_mode != 0U) {
        ctx->cur_rate = ctx->fixed_rate;
        ctx->next_rate = ctx->fixed_rate;
        return ctx->fixed_rate;
    }

    /* Cancel failed trial upgrade back to cur_rate; otherwise step down by 1. */
    if (ctx->next_rate > ctx->cur_rate) {
        ctx->next_rate = ctx->cur_rate;
    } else if (ctx->cur_rate > DS_BASE_RATE_ID) {
        ctx->cur_rate--;
        ctx->next_rate = ctx->cur_rate;
    } else {
        ctx->next_rate = DS_BASE_RATE_ID;
    }

    ctx->good_streak = 0U;
    ctx->cooldown_cnt = DS_ADAPT_COOLDOWN;
    return ctx->cur_rate;
}

void ds_adapt_on_link_reset(ds_adapt_ctx_t *ctx) {
    if (ctx == NULL) {
        return;
    }
    ctx->cur_rate = (ctx->fixed_mode != 0U) ? ctx->fixed_rate : DS_BASE_RATE_ID;
    ctx->next_rate = ctx->cur_rate;
    ctx->good_streak = 0U;
    ctx->cooldown_cnt = 0U;
}
