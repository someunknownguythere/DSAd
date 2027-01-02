/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/**
 * @file ds_tx.c
 * @brief Máy trạng thái truyền (Tx FSM) theo giao thức Stop-and-Wait ARQ của ds_proto.
 *
 * Luồng hoạt động chính của một phiên truyền:
 * 1. `TX_STATE_WAKE_SYNC`: phát xung Wake + khung `CTRL_SYNC` ở tốc độ nền `RATE 0`,
 *    chờ `DS_ATYPE_CTRL_ACK` (hoặc `DS_ATYPE_DONE` nếu phiên đã hoàn tất ở Rx).
 *    Khi hồi phục về `RATE 0`, áp dụng quy tắc C1 để cắt lại lát payload (`re-slice`)
 *    dựa trên `ack_seq` từ Rx.
 * 2. `TX_STATE_SEND_DATA` -> `TX_STATE_WAIT_ACK`: phát từng khung dữ liệu ở tốc độ `r_old`,
 *    đề xuất tốc độ mới `r_send_hdr` trong header (khóa tốc độ khi retry, `DATA_EOF`, hoặc khung thăm dò `trial_active`
 *    ngay sau khi tăng tốc). Chờ ACK trên đúng tốc độ `r_send_hdr`; nếu khung thăm dò sau tăng tốc lỗi ACK thì lùi ngay về
 *    `trial_prev_rate` để retry (`2600 µs`) kèm backoff mũ, tránh hiệu ứng răng cưa rơi về `RATE 0`.
 * 3. `TX_STATE_RETRY_WAIT`: khi mất/lỗi ACK, chờ `1700 µs` (giữ tốc độ) hoặc `2600 µs`
 *    (vừa chuyển tốc độ) tính từ `t_data_end_us` trước khi phát lại.
 * 4. `TX_STATE_RECOVER_BASE`: nếu vượt quá `DS_MAX_RETRIES`, nghỉ `65 ms` (`DS_T_TX_RE_WAKE_DELAY_MS`)
 *    để Rx kịp fallback về `RATE 0`, sau đó quay lại `TX_STATE_WAKE_SYNC`.
 *    Nếu đồng bộ quá `3000 ms` (`DS_T_TX_SESSION_ABORT_MS`) -> hủy phiên với `DS_ERR_LINK_LOST`.
 * 5. `TX_STATE_DONE`: sau ACK cuối cùng của `DATA_EOF`, phát khung `CTRL_STATS` ở `R_old`
 *    chứa tổng số khung đã phát và CRC-32 toàn phiên.
 */
#include "ds_tx.h"

#include <stdlib.h>
#include <string.h>

#include "ds_adapt.h"
#include "ds_config_priv.h"
#include "ds_crc.h"
#include "ds_frame.h"
#include "ds_hal.h"
#include "ds_phy.h"

/** Ngữ cảnh nội bộ của một thực thể Tx (handle). */
typedef struct ds_tx_ctx_s {
    ds_hal_port_t  port;      /* Cổng phần cứng HAL (chân D, S và trạng thái bus) */
    ds_tx_config_t cfg;       /* Cấu hình phiên truyền do ứng dụng cung cấp */
    ds_adapt_ctx_t adapt;     /* Bộ điều khiển thích ứng tốc độ (Rate Adaptation) */
    ds_trace_buf_t trace;     /* Bộ đệm nhật ký chẩn đoán sự kiện */
    uint8_t        max_rate;  /* Tốc độ tối đa cho phép (0..DS_RATE_COUNT-1, mặc định R13) */
} ds_tx_ctx_t;

/* Ghi một bản ghi chẩn đoán (trace) kèm dấu thời gian hiện tại. */
static void tx_log(ds_tx_ctx_t *ctx, uint8_t ev, uint8_t rate_id,
                   uint8_t seq, ds_err_t err, uint8_t quality, uint32_t info) {
    ds_diag_log(&ctx->trace, ds_hal_time_us(), ev, rate_id, seq, err, quality, info);
}

/* Chờ nhận và giải nén khung ACK cố định (DS_ACK_BYTES) trên tốc độ `rx_rate`. */
static ds_err_t tx_wait_ack(ds_tx_ctx_t *ctx, uint8_t rx_rate,
                            ds_ack_frame_t *ack_out) {
    uint8_t raw[DS_ACK_BYTES];
    size_t out_len = 0U;
    ds_phy_rx_metrics_t metrics;

    ds_err_t err = ds_phy_recv_raw(&ctx->port, raw, sizeof(raw), DS_ACK_BYTES,
                                   NULL, NULL, rx_rate, DS_T_TX_ACK_TIMEOUT_US,
                                   &out_len, &metrics);
    if (err != DS_OK) {
        return err;
    }
    return ds_frame_unpack_ack(raw, out_len, ack_out);
}

/* Thực hiện chu trình Wake + CTRL_SYNC lặp lại ở RATE 0 cho đến khi nhận CTRL_ACK/DONE
 * hoặc quá hạn không tiến triển `abort_deadline_us` -> trả về DS_ERR_LINK_LOST. */
static ds_err_t tx_do_wake_sync(ds_tx_ctx_t *ctx, uint8_t session_id,
                                uint8_t pattern_id, uint8_t tx_seq,
                                uint32_t total_bytes, bool is_recovery,
                                int64_t abort_deadline_us,
                                ds_ack_frame_t *ack_out,
                                ds_tx_stats_t *stats) {
    ds_ctrl_sync_t sync = {
        .session_id = session_id,
        .pattern_id = pattern_id,
        .tx_seq = tx_seq,
        .total_bytes = total_bytes,
    };
    ds_data_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.seq = tx_seq;
    frame.type = DS_TYPE_CTRL;
    frame.retry = is_recovery ? 1U : 0U;
    frame.rate_id = DS_BASE_RATE_ID;
    frame.len = (uint8_t)ds_frame_pack_ctrl_sync(&sync, frame.payload);

    uint8_t raw[DS_MAX_DATA_BYTES];
    size_t raw_len = ds_frame_pack_data(&frame, raw);

    while (ds_hal_time_us() < abort_deadline_us) {
        tx_log(ctx, DS_EV_TX_WAKE, DS_BASE_RATE_ID, tx_seq, DS_OK, 0U, session_id);
        (void)ds_phy_send_wake(&ctx->port);

        int64_t t_end_us = 0;
        tx_log(ctx, DS_EV_TX_SYNC, DS_BASE_RATE_ID, tx_seq, DS_OK,
               is_recovery ? 1U : 0U, total_bytes);
        ds_err_t err = ds_phy_send_raw(&ctx->port, raw, raw_len,
                                       DS_BASE_RATE_ID, &t_end_us);
        if (err == DS_OK) {
            err = tx_wait_ack(ctx, DS_BASE_RATE_ID, ack_out);
        }

        if (err == DS_OK) {
            /* Trường hợp Rx đã kết thúc phiên trước đó (mất ACK của DATA_EOF):
             * Rx phản hồi DS_ATYPE_DONE -> thoát thành công ngay. */
            if (ack_out->atype == DS_ATYPE_DONE) {
                return DS_OK;
            }
            /* Đồng bộ thành công khi nhận CTRL_ACK đúng echo tốc độ nền RATE 0. */
            if (ack_out->atype == DS_ATYPE_CTRL_ACK &&
                ack_out->cur_rate_echo == DS_BASE_RATE_ID) {
                return DS_OK;
            }
            err = DS_ERR_BAD_ECHO;
        }

        stats->ack_timeouts++;
        tx_log(ctx, DS_EV_TX_ACK_ERR, DS_BASE_RATE_ID, tx_seq, err, 0U, 0U);
        if (ds_hal_time_us() >= abort_deadline_us) {
            break;
        }
        ds_hal_sleep_ms(DS_T_SYNC_PERIOD_MS);
    }

    return DS_ERR_LINK_LOST;
}

/* Gửi khung thống kê CTRL_STATS sau khi nhận ACK của DATA_EOF.
 * Khung được gửi ở đúng tốc độ R_old mà Rx đang nghe trong giai đoạn EOF_LINGER. */
static void tx_send_ctrl_stats(ds_tx_ctx_t *ctx, uint8_t rate_id,
                               uint8_t tx_seq, const ds_tx_stats_t *stats) {
    ds_ctrl_stats_t cs = {
        .total_tx_frames = stats->total_tx_frames,
        .global_crc32 = stats->global_crc32,
    };
    ds_data_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.seq = tx_seq;
    frame.type = DS_TYPE_CTRL;
    frame.retry = 0U;
    frame.rate_id = rate_id;
    frame.len = (uint8_t)ds_frame_pack_ctrl_stats(&cs, frame.payload);

    uint8_t raw[DS_MAX_DATA_BYTES];
    size_t raw_len = ds_frame_pack_data(&frame, raw);

    ds_hal_delay_us(ds_config_guard_tx_us(rate_id));
    (void)ds_phy_send_raw(&ctx->port, raw, raw_len, rate_id, NULL);
    tx_log(ctx, DS_EV_TX_STATS, rate_id, tx_seq, DS_OK, 0U, stats->total_tx_frames);
}

/* Nạp dữ liệu payload cho lát hiện tại từ bộ đệm phẳng hoặc callback streaming. */
static void tx_fill_chunk(ds_tx_ctx_t *ctx, const uint8_t *src_buf,
                          uint32_t offset, uint8_t *dst, size_t len) {
    if (len == 0U) {
        return;
    }
    if (src_buf != NULL) {
        memcpy(dst, src_buf + offset, len);
    } else if (ctx->cfg.fill_payload_cb != NULL) {
        ctx->cfg.fill_payload_cb(offset, dst, len, ctx->cfg.user_ctx);
    } else {
        memset(dst, 0, len);
    }
}

/* Chờ phần thời gian còn lại tính từ mốc `t_origin_us` đến đủ `target_us`. */
static void tx_wait_remaining_us(int64_t t_origin_us, uint32_t target_us) {
    int64_t elapsed = ds_hal_time_us() - t_origin_us;
    if (elapsed < (int64_t)target_us) {
        ds_hal_delay_us((uint32_t)((int64_t)target_us - elapsed));
    }
}

/* Chạy toàn bộ máy trạng thái Stop-and-Wait cho một phiên truyền. */
static ds_err_t tx_run_session(ds_tx_ctx_t *ctx, uint8_t session_id,
                               uint8_t pattern_id, const uint8_t *src_buf,
                               uint32_t total_bytes, ds_tx_stats_t *out_stats) {
    ds_err_t result = DS_OK;
    ds_tx_stats_t stats;
    memset(&stats, 0, sizeof(stats));

    ds_diag_reset(&ctx->trace, ds_hal_time_us());
    ds_adapt_on_link_reset(&ctx->adapt);

    /* Luôn bắt đầu sạch bằng đồng bộ ở tốc độ nền RATE 0, sau đó mới chuyển tốc độ nếu cần. */
    uint8_t state = TX_STATE_WAKE_SYNC;
    uint8_t tx_seq = 0U;
    uint32_t offset = 0U;
    uint8_t last_len = 0U;
    bool have_slice = false;
    uint8_t payload_buf[DS_MAX_PAYLOAD_LEN];
    uint8_t raw_buf[DS_MAX_DATA_BYTES];
    uint8_t retry_cnt = 0U;
    bool is_recovery = false;
    bool is_eof = false;
    bool was_switch = false;
    bool pending_downgrade = false;
    bool trial_active = false;
    uint8_t trial_prev_rate = DS_BASE_RATE_ID;
    uint8_t r_old = DS_BASE_RATE_ID;
    uint8_t r_send_hdr = DS_BASE_RATE_ID;
    int64_t t_data_end_us = 0;
    int64_t t_last_progress_us = ds_hal_time_us();

    while (state != TX_STATE_IDLE) {
        if (state == TX_STATE_WAKE_SYNC) {
            ds_ack_frame_t sync_ack;
            memset(&sync_ack, 0, sizeof(sync_ack));
            int64_t abort_deadline_us =
                t_last_progress_us + (int64_t)DS_T_TX_SESSION_ABORT_MS * 1000LL;
            result = tx_do_wake_sync(ctx, session_id, pattern_id, tx_seq,
                                     total_bytes, is_recovery,
                                     abort_deadline_us, &sync_ack, &stats);
            if (result != DS_OK) {
                tx_log(ctx, DS_EV_ERR, DS_BASE_RATE_ID, tx_seq, result, 0U, offset);
                goto cleanup;
            }
            /* Rx báo phiên này đã kết thúc (mất ACK ở khung cuối trước đó) -> chốt CRC-32 lát cuối rồi sang DONE. */
            if (sync_ack.atype == DS_ATYPE_DONE) {
                if (is_recovery && have_slice) {
                    stats.global_crc32 = ds_crc32_update(stats.global_crc32,
                                                         payload_buf, last_len);
                    offset += (uint32_t)last_len;
                    tx_seq ^= 1U;
                    have_slice = false;
                    last_len = 0U;
                }
                t_last_progress_us = ds_hal_time_us();
                state = TX_STATE_DONE;
                continue;
            }
            /* Bắt tay đầu phiên thành công: cấp trọn cửa sổ 3000 ms cho khung dữ liệu đầu tiên. */
            if (!is_recovery && offset == 0U) {
                t_last_progress_us = ds_hal_time_us();
            }

            /* Quy tắc C1: cắt lại lát payload an toàn khi hồi phục về RATE 0 dựa trên `ack_seq`
             * (chính là `expected_seq` của Rx):
             * - Nếu `sync_ack.ack_seq != tx_seq`: khung trước đó thực ra Rx ĐÃ nhận thành công
             *   nhưng bị mất ACK -> cập nhật CRC-32, tịnh tiến `offset` và đảo `tx_seq`.
             * - Nếu `sync_ack.ack_seq == tx_seq`: Rx chưa nhận được lát trước -> hủy lát cũ để
             *   cắt lại từ `offset` với giới hạn `max_payload = 16 B` của RATE 0. */
            if (is_recovery && have_slice && sync_ack.ack_seq != tx_seq) {
                stats.global_crc32 = ds_crc32_update(stats.global_crc32,
                                                     payload_buf, last_len);
                offset += (uint32_t)last_len;
                tx_seq ^= 1U;
                have_slice = false;
                last_len = 0U;
                t_last_progress_us = ds_hal_time_us();
            } else if (is_recovery && have_slice) {
                /* Hủy lát cũ (có thể > 16 B ở tốc độ cao) để cắt lại đúng chuẩn RATE 0 (16 B). */
                have_slice = false;
                last_len = 0U;
            }

            r_old = DS_BASE_RATE_ID;
            ctx->adapt.cur_rate = DS_BASE_RATE_ID;
            ctx->adapt.next_rate = (ctx->adapt.fixed_mode != 0U)
                                       ? ctx->adapt.fixed_rate
                                       : DS_BASE_RATE_ID;
            ctx->adapt.good_streak = 0U;
            ctx->adapt.cooldown_cnt = 0U;
            retry_cnt = 0U;
            is_recovery = false;
            pending_downgrade = false;
            trial_active = false;
            ds_hal_delay_us(ds_config_guard_tx_us(DS_BASE_RATE_ID));
            state = TX_STATE_SEND_DATA;
        } else if (state == TX_STATE_SEND_DATA) {
            /* Cắt lát dữ liệu mới nếu chưa có lát đang chờ ACK (tránh thay đổi nội dung khi retry). */
            if (!have_slice) {
                uint32_t rem = (offset <= total_bytes) ? (total_bytes - offset) : 0U;
                uint8_t max_pl = ds_config_max_payload(r_old);
                if (trial_active) {
                    uint8_t prev_pl = ds_config_max_payload(trial_prev_rate);
                    if (prev_pl < max_pl) {
                        max_pl = prev_pl;
                    }
                }
                last_len = (rem < (uint32_t)max_pl) ? (uint8_t)rem : max_pl;
                tx_fill_chunk(ctx, src_buf, offset, payload_buf, last_len);
                have_slice = true;
            }

            is_eof = ((offset + (uint32_t)last_len) >= total_bytes);
            if (retry_cnt > 0U || is_eof || trial_active) {
                r_send_hdr = r_old; /* Khóa tốc độ khi retry, DATA_EOF, hoặc đang kiểm chứng khung đầu sau tăng tốc */
            } else {
                r_send_hdr = ctx->adapt.next_rate;
            }
            was_switch = (r_send_hdr != r_old);

            ds_data_frame_t frame;
            memset(&frame, 0, sizeof(frame));
            frame.seq = tx_seq;
            frame.len = last_len;
            frame.type = is_eof ? DS_TYPE_DATA_EOF : DS_TYPE_DATA;
            frame.retry = (retry_cnt > 0U) ? 1U : 0U;
            frame.rate_id = r_send_hdr;
            if (last_len > 0U) {
                memcpy(frame.payload, payload_buf, last_len);
            }

            size_t raw_len = ds_frame_pack_data(&frame, raw_buf);
            tx_log(ctx, DS_EV_TX_SEND, r_old, tx_seq, DS_OK, r_send_hdr, offset);

            /* Luôn phát khung DATA ở tốc độ `r_old` hiện hành; tốc độ mới `r_send_hdr` chỉ có hiệu lực từ ACK kế tiếp. */
            ds_err_t perr = ds_phy_send_raw(&ctx->port, raw_buf, raw_len,
                                            r_old, &t_data_end_us);
            stats.total_tx_frames++;
            if (retry_cnt > 0U) {
                stats.retransmissions++;
            }
            if (perr != DS_OK) {
                stats.ack_timeouts++;
                retry_cnt++;
                state = TX_STATE_RETRY_WAIT;
                continue;
            }
            state = TX_STATE_WAIT_ACK;
        } else if (state == TX_STATE_WAIT_ACK) {
            ds_ack_frame_t ack;
            memset(&ack, 0, sizeof(ack));
            /* Lắng nghe ACK trên tốc độ `r_send_hdr` (nếu đổi tốc độ, Rx sẽ phản hồi ACK ở tốc độ mới). */
            ds_err_t aerr = tx_wait_ack(ctx, r_send_hdr, &ack);
            if (aerr == DS_OK &&
                (ack.atype != DS_ATYPE_ACK ||
                 ack.ack_seq != tx_seq ||
                 ack.cur_rate_echo != r_send_hdr)) {
                aerr = DS_ERR_BAD_ECHO;
            }

            if (aerr == DS_OK) {
                /* ACK hợp lệ: chốt tốc độ `r_send_hdr`, cộng dồn CRC-32 và chuyển sang lát tiếp theo. */
                uint8_t prev_rate = r_old;
                ds_adapt_on_rate_commit(&ctx->adapt, r_send_hdr);
                r_old = r_send_hdr;
                if (was_switch && r_send_hdr > prev_rate) {
                    trial_active = true;
                    trial_prev_rate = prev_rate;
                } else {
                    if (trial_active && r_old >= ctx->adapt.fail_rate) {
                        ctx->adapt.fail_rate = DS_ADAPT_NO_FAIL_RATE;
                        ctx->adapt.fail_streak = 0U;
                    }
                    trial_active = false;
                }
                stats.global_crc32 = ds_crc32_update(stats.global_crc32,
                                                     payload_buf, last_len);
                offset += (uint32_t)last_len;
                tx_seq ^= 1U;
                have_slice = false;
                last_len = 0U;
                retry_cnt = 0U;
                t_last_progress_us = ds_hal_time_us();

                /* Cập nhật bộ thích ứng tốc độ theo chất lượng kênh báo về trong ACK. */
                (void)ds_adapt_on_ack(&ctx->adapt, ack.glitch_warn, ack.err_ratio_pct);
                if (pending_downgrade) {
                    /* Nếu gói này từng bị timeout trên cùng tốc độ trước đó, chủ động hạ 1 bậc cho gói kế tiếp. */
                    if (ctx->adapt.fixed_mode == 0U && r_old > DS_BASE_RATE_ID) {
                        ctx->adapt.next_rate = (uint8_t)(r_old - 1U);
                    }
                    pending_downgrade = false;
                }

                tx_log(ctx, DS_EV_TX_ACK_OK, r_old, ack.ack_seq, DS_OK,
                       ack.err_ratio_pct, ctx->adapt.next_rate);

                if (is_eof) {
                    state = TX_STATE_DONE;
                } else {
                    ds_hal_delay_us(ds_config_guard_tx_us(r_old));
                    state = TX_STATE_SEND_DATA;
                }
            } else {
                stats.ack_timeouts++;
                if (trial_active) {
                    /* Khung DATA đầu tiên ngay sau khi tăng tốc thất bại: lùi ngay về trial_prev_rate để retry. */
                    uint8_t failed_r = r_old;
                    r_old = trial_prev_rate;
                    trial_active = false;
                    was_switch = true;
                    if (ctx->adapt.fixed_mode == 0U) {
                        ctx->adapt.cur_rate = trial_prev_rate;
                        ctx->adapt.next_rate = failed_r;
                        (void)ds_adapt_on_timeout(&ctx->adapt);
                    }
                } else if (was_switch) {
                    /* Thử chuyển tốc độ thất bại -> báo bộ thích ứng hủy tăng tốc / hạ tốc. */
                    (void)ds_adapt_on_timeout(&ctx->adapt);
                } else {
                    /* Lỗi trên cùng tốc độ: đánh dấu hạ tốc sau khi gói hiện tại được ACK, đồng thời đặt cooldown. */
                    pending_downgrade = true;
                    ctx->adapt.good_streak = 0U;
                    ctx->adapt.cooldown_cnt = DS_ADAPT_COOLDOWN;
                }
                retry_cnt++;
                tx_log(ctx, DS_EV_TX_ACK_ERR, r_send_hdr, tx_seq, aerr, retry_cnt, offset);
                state = TX_STATE_RETRY_WAIT;
            }
        } else if (state == TX_STATE_RETRY_WAIT) {
            if (retry_cnt <= DS_MAX_RETRIES) {
                /* Thời gian chờ phát lại tính từ `t_data_end_us`:
                 * - 2600 µs (DS_T_TX_RETRY_WAIT_SWITCH_US) khi vừa thử chuyển tốc độ (đợi Rx auto-revert 800 µs).
                 * - 1700 µs (DS_T_TX_RETRY_WAIT_SAME_US) khi giữ nguyên tốc độ. */
                uint32_t wait_us = was_switch ? DS_T_TX_RETRY_WAIT_SWITCH_US
                                              : DS_T_TX_RETRY_WAIT_SAME_US;
                tx_log(ctx, DS_EV_TX_RETRY, r_old, tx_seq, DS_OK, retry_cnt, wait_us);
                tx_wait_remaining_us(t_data_end_us, wait_us);
                state = TX_STATE_SEND_DATA;
            } else {
                state = TX_STATE_RECOVER_BASE;
            }
        } else if (state == TX_STATE_RECOVER_BASE) {
            /* Kiểm tra hạn chót không tiến triển 3000 ms trước khi tiếp tục thử phục hồi. */
            int64_t abort_deadline_us =
                t_last_progress_us + (int64_t)DS_T_TX_SESSION_ABORT_MS * 1000LL;
            if (ds_hal_time_us() >= abort_deadline_us) {
                result = DS_ERR_LINK_LOST;
                tx_log(ctx, DS_EV_ERR, r_old, tx_seq, result, 0U, offset);
                goto cleanup;
            }
            /* Hết số lần phát lại cho phép: nghỉ 65 ms (DS_T_TX_RE_WAKE_DELAY_MS) để Rx vượt ngưỡng
             * fallback 50 ms về RATE 0, rồi đặt lại thích ứng tốc độ và phát lại Wake + CTRL_SYNC. */
            stats.link_recoveries++;
            tx_log(ctx, DS_EV_TX_RECOVER, r_old, tx_seq, DS_ERR_MAX_RETRIES, 0U, offset);
            ds_hal_sleep_ms(DS_T_TX_RE_WAKE_DELAY_MS);
            ds_adapt_on_link_reset(&ctx->adapt);
            is_recovery = true;
            pending_downgrade = false;
            trial_active = false;
            retry_cnt = 0U;
            state = TX_STATE_WAKE_SYNC;
        } else if (state == TX_STATE_DONE) {
            /* Phát khung CTRL_STATS ở R_old ngay sau ACK cuối để Rx đối chiếu tổng khung & CRC-32. */
            tx_send_ctrl_stats(ctx, r_old, tx_seq, &stats);
            tx_log(ctx, DS_EV_TX_DONE, r_old, tx_seq, DS_OK, 0U, offset);
            state = TX_STATE_IDLE;
        }
    }

cleanup:
    /* Luôn nhả bus về trạng thái an toàn INPUT + PULL-UP khi kết thúc hoặc gặp lỗi phiên. */
    ds_hal_bus_release(&ctx->port);
    if (out_stats != NULL) {
        *out_stats = stats;
    }
    return result;
}

/* Kẹp dải tốc độ hợp lệ [0..R13] và đồng bộ lại cấu hình thích ứng cho handle Tx. */
static void tx_apply_rate_cfg(ds_tx_ctx_t *ctx, uint8_t fixed_rate_mode,
                              uint8_t fixed_rate_id, uint8_t max_rate_id) {
    const uint8_t rate_cap = (uint8_t)(DS_RATE_COUNT - 1U);
    uint8_t fixed_r = (fixed_rate_id <= rate_cap) ? fixed_rate_id : rate_cap;
    uint8_t max_r = (max_rate_id <= rate_cap) ? max_rate_id : rate_cap;
    if (fixed_rate_mode != 0U && fixed_r > max_r) {
        max_r = fixed_r;
    }
    ctx->max_rate = max_r;
    ctx->cfg.fixed_rate_mode = fixed_rate_mode;
    ctx->cfg.fixed_rate_id = fixed_r;
    ctx->cfg.max_rate_id = max_r;
    ds_adapt_init(&ctx->adapt, fixed_rate_mode, fixed_r, max_r);
}

/* Khởi tạo handle Tx: cấu hình bảng tốc độ theo tần số CPU, CRC, cổng HAL và bộ thích ứng tốc độ. */
ds_err_t ds_tx_init(const ds_tx_config_t *cfg, ds_tx_handle_t *out_handle) {
    if (cfg == NULL || out_handle == NULL) {
        return DS_ERR_ARG;
    }
    *out_handle = NULL;

    ds_config_init(ds_hal_cpu_freq_mhz());
    ds_crc_init();

    ds_tx_ctx_t *ctx = (ds_tx_ctx_t *)calloc(1U, sizeof(*ctx));
    if (ctx == NULL) {
        return DS_ERR_NO_MEM;
    }

    ds_err_t err = ds_hal_port_init(&ctx->port, cfg->pin_d, cfg->pin_s, false);
    if (err != DS_OK) {
        free(ctx);
        return err;
    }

    ctx->cfg = *cfg;
    tx_apply_rate_cfg(ctx, cfg->fixed_rate_mode, cfg->fixed_rate_id, cfg->max_rate_id);
    ds_diag_init(&ctx->trace, cfg->enable_trace, ds_hal_time_us());

    *out_handle = ctx;
    return DS_OK;
}

/* Giải phóng cổng HAL và bộ nhớ của handle Tx. */
ds_err_t ds_tx_deinit(ds_tx_handle_t handle) {
    if (handle == NULL) {
        return DS_ERR_ARG;
    }
    ds_hal_port_deinit(&handle->port);
    free(handle);
    return DS_OK;
}

/* Cập nhật cấu hình chế độ tốc độ (cố định hoặc thích ứng) giữa các phiên truyền. */
ds_err_t ds_tx_set_rate_cfg(ds_tx_handle_t handle, uint8_t fixed_rate_mode,
                            uint8_t fixed_rate_id, uint8_t max_rate_id) {
    if (handle == NULL) {
        return DS_ERR_ARG;
    }
    tx_apply_rate_cfg(handle, fixed_rate_mode, fixed_rate_id, max_rate_id);
    return DS_OK;
}

/* Truyền một luồng dữ liệu có tổng kích thước `total_bytes` lấy qua `fill_payload_cb`. */
ds_err_t ds_tx_send_stream(ds_tx_handle_t handle, uint8_t session_id,
                           uint8_t pattern_id, uint32_t total_bytes,
                           ds_tx_stats_t *out_stats) {
    if (handle == NULL) {
        return DS_ERR_ARG;
    }
    if (total_bytes > 0U && handle->cfg.fill_payload_cb == NULL) {
        return DS_ERR_ARG;
    }
    return tx_run_session(handle, session_id, pattern_id, NULL, total_bytes, out_stats);
}

/* Truyền một vùng đệm liên tiếp trong RAM (`buf`, độ dài `len`). */
ds_err_t ds_tx_send_buf(ds_tx_handle_t handle, uint8_t session_id,
                        const uint8_t *buf, size_t len,
                        ds_tx_stats_t *out_stats) {
    if (handle == NULL || (len > 0U && buf == NULL)) {
        return DS_ERR_ARG;
    }
    return tx_run_session(handle, session_id, 0U, buf, (uint32_t)len, out_stats);
}

/* Trả về con trỏ chỉ đọc tới bộ đệm trace sự kiện của lần truyền gần nhất. */
const ds_trace_buf_t *ds_tx_get_trace(ds_tx_handle_t handle) {
    if (handle == NULL) {
        return NULL;
    }
    return &handle->trace;
}
