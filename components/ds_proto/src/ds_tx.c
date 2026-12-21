#include "ds_tx.h"

#include <stdlib.h>
#include <string.h>

#include "ds_adapt.h"
#include "ds_config_priv.h"
#include "ds_crc.h"
#include "ds_frame.h"
#include "ds_hal.h"
#include "ds_phy.h"

typedef struct ds_tx_ctx_s {
    ds_hal_port_t  port;
    ds_tx_config_t cfg;
    ds_adapt_ctx_t adapt;
    ds_trace_buf_t trace;
    uint8_t        max_rate;
} ds_tx_ctx_t;

static void tx_log(ds_tx_ctx_t *ctx, uint8_t ev, uint8_t rate_id,
                   uint8_t seq, ds_err_t err, uint8_t quality, uint32_t info) {
    ds_diag_log(&ctx->trace, ds_hal_time_us(), ev, rate_id, seq, err, quality, info);
}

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

static ds_err_t tx_do_wake_sync(ds_tx_ctx_t *ctx, uint8_t session_id,
                                uint8_t pattern_id, uint8_t tx_seq,
                                uint32_t total_bytes, bool is_recovery,
                                ds_ack_frame_t *ack_out,
                                ds_tx_stats_t *stats) {
    const int64_t abort_deadline_us =
        ds_hal_time_us() + (int64_t)DS_T_TX_SESSION_ABORT_MS * 1000LL;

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
            if (ack_out->atype == DS_ATYPE_DONE) {
                return DS_OK;
            }
            if (ack_out->atype == DS_ATYPE_CTRL_ACK &&
                ack_out->cur_rate_echo == DS_BASE_RATE_ID) {
                return DS_OK;
            }
            err = DS_ERR_BAD_ECHO;
        }

        stats->ack_timeouts++;
        tx_log(ctx, DS_EV_TX_ACK_ERR, DS_BASE_RATE_ID, tx_seq, err, 0U, 0U);
        ds_hal_sleep_ms(DS_T_SYNC_PERIOD_MS);
    }

    return DS_ERR_LINK_LOST;
}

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

static void tx_wait_remaining_us(int64_t t_origin_us, uint32_t target_us) {
    int64_t elapsed = ds_hal_time_us() - t_origin_us;
    if (elapsed < (int64_t)target_us) {
        ds_hal_delay_us((uint32_t)((int64_t)target_us - elapsed));
    }
}

static ds_err_t tx_run_session(ds_tx_ctx_t *ctx, uint8_t session_id,
                               uint8_t pattern_id, const uint8_t *src_buf,
                               uint32_t total_bytes, ds_tx_stats_t *out_stats) {
    ds_err_t result = DS_OK;
    ds_tx_stats_t stats;
    memset(&stats, 0, sizeof(stats));

    ds_diag_reset(&ctx->trace, ds_hal_time_us());
    ds_adapt_on_link_reset(&ctx->adapt);

    /* Ensure fixed mode starts cleanly via BASE sync, then switches if needed. */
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
    uint8_t r_old = DS_BASE_RATE_ID;
    uint8_t r_send_hdr = DS_BASE_RATE_ID;
    int64_t t_data_end_us = 0;

    while (state != TX_STATE_IDLE) {
        if (state == TX_STATE_WAKE_SYNC) {
            ds_ack_frame_t sync_ack;
            memset(&sync_ack, 0, sizeof(sync_ack));
            result = tx_do_wake_sync(ctx, session_id, pattern_id, tx_seq,
                                     total_bytes, is_recovery, &sync_ack, &stats);
            if (result != DS_OK) {
                tx_log(ctx, DS_EV_ERR, DS_BASE_RATE_ID, tx_seq, result, 0U, offset);
                goto cleanup;
            }
            if (sync_ack.atype == DS_ATYPE_DONE) {
                state = TX_STATE_DONE;
                continue;
            }

            /* C1: safe re-slice on RATE 0 recovery using Rx expected_seq. */
            if (is_recovery && have_slice && sync_ack.ack_seq != tx_seq) {
                stats.global_crc32 = ds_crc32_update(stats.global_crc32,
                                                     payload_buf, last_len);
                offset += (uint32_t)last_len;
                tx_seq ^= 1U;
                have_slice = false;
                last_len = 0U;
            } else if (is_recovery && have_slice) {
                /* Re-slice from offset using RATE 0 max_payload (16 B). */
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
            ds_hal_delay_us(ds_config_guard_tx_us(DS_BASE_RATE_ID));
            state = TX_STATE_SEND_DATA;
        } else if (state == TX_STATE_SEND_DATA) {
            if (!have_slice) {
                uint32_t rem = (offset <= total_bytes) ? (total_bytes - offset) : 0U;
                uint8_t max_pl = ds_config_max_payload(r_old);
                last_len = (rem < (uint32_t)max_pl) ? (uint8_t)rem : max_pl;
                tx_fill_chunk(ctx, src_buf, offset, payload_buf, last_len);
                have_slice = true;
            }

            is_eof = ((offset + (uint32_t)last_len) >= total_bytes);
            if (retry_cnt > 0U) {
                r_send_hdr = r_old; /* Case A1/B1: retry stays on R_old */
            } else if (is_eof) {
                r_send_hdr = r_old; /* Rule: no rate switch on DATA_EOF */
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
            ds_err_t aerr = tx_wait_ack(ctx, r_send_hdr, &ack);
            if (aerr == DS_OK &&
                (ack.atype != DS_ATYPE_ACK ||
                 ack.ack_seq != tx_seq ||
                 ack.cur_rate_echo != r_send_hdr)) {
                aerr = DS_ERR_BAD_ECHO;
            }

            if (aerr == DS_OK) {
                ds_adapt_on_rate_commit(&ctx->adapt, r_send_hdr);
                r_old = r_send_hdr;
                stats.global_crc32 = ds_crc32_update(stats.global_crc32,
                                                     payload_buf, last_len);
                offset += (uint32_t)last_len;
                tx_seq ^= 1U;
                have_slice = false;
                last_len = 0U;
                retry_cnt = 0U;

                (void)ds_adapt_on_ack(&ctx->adapt, ack.glitch_warn, ack.err_ratio_pct);
                if (pending_downgrade) {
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
                if (was_switch) {
                    (void)ds_adapt_on_timeout(&ctx->adapt);
                } else {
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
                uint32_t wait_us = was_switch ? DS_T_TX_RETRY_WAIT_SWITCH_US
                                              : DS_T_TX_RETRY_WAIT_SAME_US;
                tx_log(ctx, DS_EV_TX_RETRY, r_old, tx_seq, DS_OK, retry_cnt, wait_us);
                tx_wait_remaining_us(t_data_end_us, wait_us);
                state = TX_STATE_SEND_DATA;
            } else {
                state = TX_STATE_RECOVER_BASE;
            }
        } else if (state == TX_STATE_RECOVER_BASE) {
            stats.link_recoveries++;
            tx_log(ctx, DS_EV_TX_RECOVER, r_old, tx_seq, DS_ERR_MAX_RETRIES, 0U, offset);
            ds_hal_sleep_ms(DS_T_TX_RE_WAKE_DELAY_MS);
            ds_adapt_on_link_reset(&ctx->adapt);
            is_recovery = true;
            pending_downgrade = false;
            retry_cnt = 0U;
            state = TX_STATE_WAKE_SYNC;
        } else if (state == TX_STATE_DONE) {
            tx_send_ctrl_stats(ctx, r_old, tx_seq, &stats);
            tx_log(ctx, DS_EV_TX_DONE, r_old, tx_seq, DS_OK, 0U, offset);
            state = TX_STATE_IDLE;
        }
    }

cleanup:
    ds_hal_bus_release(&ctx->port);
    if (out_stats != NULL) {
        *out_stats = stats;
    }
    return result;
}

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
    uint8_t hal_max = ds_hal_max_supported_rate();
    ctx->max_rate = (cfg->max_rate_id < hal_max) ? cfg->max_rate_id : hal_max;
    ds_adapt_init(&ctx->adapt, cfg->fixed_rate_mode, cfg->fixed_rate_id, ctx->max_rate);
    ds_diag_init(&ctx->trace, cfg->enable_trace, ds_hal_time_us());

    *out_handle = ctx;
    return DS_OK;
}

ds_err_t ds_tx_deinit(ds_tx_handle_t handle) {
    if (handle == NULL) {
        return DS_ERR_ARG;
    }
    ds_hal_port_deinit(&handle->port);
    free(handle);
    return DS_OK;
}

ds_err_t ds_tx_set_rate_cfg(ds_tx_handle_t handle, uint8_t fixed_rate_mode,
                            uint8_t fixed_rate_id, uint8_t max_rate_id) {
    if (handle == NULL) {
        return DS_ERR_ARG;
    }
    uint8_t hal_max = ds_hal_max_supported_rate();
    handle->max_rate = (max_rate_id < hal_max) ? max_rate_id : hal_max;
    handle->cfg.fixed_rate_mode = fixed_rate_mode;
    handle->cfg.fixed_rate_id = fixed_rate_id;
    handle->cfg.max_rate_id = handle->max_rate;
    ds_adapt_init(&handle->adapt, fixed_rate_mode, fixed_rate_id, handle->max_rate);
    return DS_OK;
}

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

ds_err_t ds_tx_send_buf(ds_tx_handle_t handle, uint8_t session_id,
                        const uint8_t *buf, size_t len,
                        ds_tx_stats_t *out_stats) {
    if (handle == NULL || (len > 0U && buf == NULL)) {
        return DS_ERR_ARG;
    }
    return tx_run_session(handle, session_id, 0U, buf, (uint32_t)len, out_stats);
}

const ds_trace_buf_t *ds_tx_get_trace(ds_tx_handle_t handle) {
    if (handle == NULL) {
        return NULL;
    }
    return &handle->trace;
}
