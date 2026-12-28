/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/**
 * @file ds_adapt.c
 * @brief Triển khai thuật toán điều chỉnh tốc độ 3 vùng trễ (3-zone hysteresis) và hủy thử nghiệm (trial-cancel).
 *
 * Vai trò trong kiến trúc 4 tầng:
 * - Thuộc Tầng 3 (Link Rate Adaptation).
 * - Ba vùng quyết định dựa trên `CH_QUALITY` từ ACK:
 *   + Vùng 3 (Xấu: `err_ratio_pct > 15%`): giảm `next_rate = cur_rate - 1`, xóa `good_streak`, bật `cooldown_cnt = 12`.
 *   + Vùng 2 (Giữ/Trễ: `3% <= err_ratio_pct <= 15%` HOẶC `glitch_warn == 1`): giữ nguyên `cur_rate`, xóa `good_streak`.
 *   + Vùng 1 (Sạch: `err_ratio_pct < 3%` VÀ `glitch_warn == 0`): nếu còn `cooldown_cnt` thì giảm dần về 0;
 *     hết cooldown thì tăng `good_streak`, đủ `K_UP = 2` gói sạch liên tiếp và chưa chạm `max_rate` thì đề nghị `cur_rate + 1`.
 */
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
    ctx->fail_rate = DS_ADAPT_NO_FAIL_RATE;
    ctx->fail_streak = 0U;
}

uint8_t ds_adapt_on_ack(ds_adapt_ctx_t *ctx, uint8_t glitch_warn,
                        uint8_t err_ratio_pct) {
    if (ctx == NULL) {
        return DS_BASE_RATE_ID;
    }
    /* Chế độ khóa cứng tốc độ: luôn giữ nguyên fixed_rate */
    if (ctx->fixed_mode != 0U) {
        ctx->cur_rate = ctx->fixed_rate;
        ctx->next_rate = ctx->fixed_rate;
        return ctx->fixed_rate;
    }

    /* Vùng 3 (Đỏ: err_ratio_pct > TH_DOWN = 15%): hạ 1 bậc tốc độ và kích hoạt cooldown 12 gói */
    if (err_ratio_pct > DS_ADAPT_TH_DOWN_PCT) {
        ctx->next_rate = (ctx->cur_rate > DS_BASE_RATE_ID)
                             ? (uint8_t)(ctx->cur_rate - 1U)
                             : DS_BASE_RATE_ID;
        ctx->good_streak = 0U;
        ctx->cooldown_cnt = DS_ADAPT_COOLDOWN;
        return ctx->next_rate;
    }

    /* Vùng 2 (Vàng - vùng trễ hysteresis): 3% <= err_ratio_pct <= 15% hoặc có cảnh báo nhiễu glitch -> giữ tốc độ */
    if (glitch_warn != 0U || err_ratio_pct >= DS_ADAPT_TH_UP_PCT) {
        ctx->next_rate = ctx->cur_rate;
        ctx->good_streak = 0U;
        return ctx->next_rate;
    }

    /* Vùng 1 (Xanh - ACK sạch: err_ratio_pct < TH_UP = 3% và glitch_warn == 0) */
    if (ctx->cooldown_cnt > 0U) {
        /* Đang trong giai đoạn hồi sau lỗi/giảm tốc: đếm ngược cooldown, chưa tích lũy good_streak */
        ctx->cooldown_cnt--;
        ctx->good_streak = 0U;
        ctx->next_rate = ctx->cur_rate;
        return ctx->next_rate;
    }

    /* Hết cooldown: tích lũy chuỗi ACK sạch; đủ K_UP = 2 thì đề nghị thử tăng 1 bậc tốc độ */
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

/*
 * Xử lý khi xảy ra timeout hoặc lỗi ACK (logic Trial-Cancel):
 * - Trường hợp 1 (`next_rate > cur_rate`): gói vừa gửi là gói thử nghiệm tăng tốc (TRIAL) nhưng thất bại.
 *   Chỉ hủy đề nghị (`next_rate = cur_rate`) mà KHÔNG phạt hạ `cur_rate` vì tốc độ cũ `cur_rate` vẫn đang ổn.
 *   Nếu lặp lỗi cùng `fail_rate`, tăng `fail_streak` (tối đa 4) để nhân đôi `cooldown_cnt` (`12..192`, trần `200`).
 * - Trường hợp 2 (`next_rate <= cur_rate`): lỗi xảy ra ở ngay tốc độ đã cam kết -> hạ `cur_rate` xuống 1 bậc
 *   và nạp `cooldown_cnt = 12`.
 * - Cả hai trường hợp đều đặt lại `good_streak = 0`.
 */
uint8_t ds_adapt_on_timeout(ds_adapt_ctx_t *ctx) {
    if (ctx == NULL) {
        return DS_BASE_RATE_ID;
    }
    if (ctx->fixed_mode != 0U) {
        ctx->cur_rate = ctx->fixed_rate;
        ctx->next_rate = ctx->fixed_rate;
        return ctx->fixed_rate;
    }

    /* Hủy bước thử nghiệm tăng tốc về lại cur_rate kèm backoff mũ nếu lặp lỗi cùng mức;
     * ngược lại hạ cur_rate xuống 1 bậc với cooldown cơ sở. */
    if (ctx->next_rate > ctx->cur_rate) {
        uint8_t failed_r = ctx->next_rate;
        ctx->next_rate = ctx->cur_rate;
        if (failed_r == ctx->fail_rate) {
            if (ctx->fail_streak < 4U) {
                ctx->fail_streak++;
            }
        } else {
            ctx->fail_rate = failed_r;
            ctx->fail_streak = 0U;
        }
        uint16_t cd = (uint16_t)DS_ADAPT_COOLDOWN << ctx->fail_streak;
        ctx->cooldown_cnt = (cd > DS_ADAPT_MAX_COOLDOWN) ? (uint8_t)DS_ADAPT_MAX_COOLDOWN : (uint8_t)cd;
    } else if (ctx->cur_rate > DS_BASE_RATE_ID) {
        ctx->cur_rate--;
        ctx->next_rate = ctx->cur_rate;
        ctx->cooldown_cnt = DS_ADAPT_COOLDOWN;
    } else {
        ctx->next_rate = DS_BASE_RATE_ID;
        ctx->cooldown_cnt = DS_ADAPT_COOLDOWN;
    }

    ctx->good_streak = 0U;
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
    ctx->fail_rate = DS_ADAPT_NO_FAIL_RATE;
    ctx->fail_streak = 0U;
}
