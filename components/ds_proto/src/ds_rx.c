#include "ds_rx.h"

#include <stdlib.h>
#include <string.h>

#include "ds_config_priv.h"
#include "ds_crc.h"
#include "ds_frame.h"
#include "ds_hal.h"
#include "ds_phy.h"

typedef struct ds_rx_ctx_s {
    ds_hal_port_t  port;
    ds_rx_config_t cfg;
    ds_trace_buf_t trace;
    ds_rx_stats_t  stats;
    uint8_t        max_rate;
    uint8_t        last_session_id;
    uint8_t        has_last_session;
    uint8_t        last_session_done;
    uint8_t        last_eof_seq;
    uint8_t        expected_seq;
    uint32_t       current_offset;
} ds_rx_ctx_t;

static void rx_log(ds_rx_ctx_t *ctx, uint8_t ev, uint8_t rate_id,
                   uint8_t seq, ds_err_t err, uint8_t quality, uint32_t info) {
    ds_diag_log(&ctx->trace, ds_hal_time_us(), ev, rate_id, seq, err, quality, info);
}

static void rx_count_error(ds_rx_ctx_t *ctx, ds_err_t err,
                           const ds_phy_rx_metrics_t *m) {
    ctx->stats.err_glitch_total += m->glitch_count;
    switch (err) {
        case DS_ERR_BAD_CRC:
            ctx->stats.rx_crc_err++;
            break;
        case DS_ERR_DS_VIOLATION:
            ctx->stats.err_ds_violation++;
            break;
        case DS_ERR_TIMEOUT_BIT:
        case DS_ERR_WIRE_OPEN_D:
        case DS_ERR_WIRE_OPEN_S:
            ctx->stats.err_bit_timeout++;
            break;
        case DS_ERR_BAD_LEN:
            ctx->stats.err_bad_len++;
            break;
        case DS_ERR_TIMEOUT_STOP:
            ctx->stats.err_bad_stop++;
            break;
        case DS_ERR_GLITCH_FLOOD:
            ctx->stats.err_glitch_flood++;
            break;
        default:
            break;
    }
}

static ds_err_t rx_recv_frame(ds_rx_ctx_t *ctx, uint8_t rate_id,
                              uint32_t sof_timeout_us,
                              ds_data_frame_t *frame_out,
                              ds_phy_rx_metrics_t *metrics_out) {
    uint8_t raw[DS_MAX_DATA_BYTES];
    size_t out_len = 0U;
    uint8_t rate_ctx = rate_id;

    ds_err_t err = ds_phy_recv_raw(&ctx->port, raw, sizeof(raw), 0U,
                                   ds_frame_expected_len_cb, &rate_ctx,
                                   rate_id, sof_timeout_us,
                                   &out_len, metrics_out);
    if (err != DS_OK) {
        return err;
    }
    return ds_frame_unpack_data(raw, out_len, rate_id, frame_out);
}

static ds_err_t rx_send_ack(ds_rx_ctx_t *ctx, uint8_t guard_rate,
                            uint8_t send_rate, int64_t t_frame_end_us,
                            uint8_t atype, uint8_t ack_seq, uint8_t dup_flag,
                            const ds_phy_rx_metrics_t *m) {
    /* A4 safety check: abort ACK if past DS_T_RX_ACK_DEADLINE_US (400 us). */
    int64_t elapsed_us = ds_hal_time_us() - t_frame_end_us;
    if (elapsed_us >= (int64_t)DS_T_RX_ACK_DEADLINE_US) {
        rx_log(ctx, DS_EV_RX_DEADLINE_MISS, send_rate, ack_seq,
               DS_ERR_DEADLINE_MISS, 0U, (uint32_t)elapsed_us);
        return DS_ERR_DEADLINE_MISS;
    }

    uint32_t guard_us = ds_config_guard_rx_us(guard_rate);
    if (elapsed_us < (int64_t)guard_us) {
        ds_hal_delay_us((uint32_t)((int64_t)guard_us - elapsed_us));
    }

    /* Re-check deadline right before enabling outputs. */
    if ((ds_hal_time_us() - t_frame_end_us) >= (int64_t)DS_T_RX_ACK_DEADLINE_US) {
        rx_log(ctx, DS_EV_RX_DEADLINE_MISS, send_rate, ack_seq,
               DS_ERR_DEADLINE_MISS, 0U, 0U);
        return DS_ERR_DEADLINE_MISS;
    }

    uint8_t chq = ds_frame_calc_ch_quality(m->wrong_samples, m->right_samples,
                                           m->glitch_count);
    ds_ack_frame_t ack = {
        .atype = atype,
        .ack_seq = ack_seq,
        .dup_flag = dup_flag,
        .cur_rate_echo = send_rate,
        .glitch_warn = (uint8_t)((chq & DS_CHQ_GLITCH_WARN_MASK) ? 1U : 0U),
        .err_ratio_pct = (uint8_t)(chq & DS_CHQ_ERR_RATIO_MASK),
    };
    uint8_t raw[DS_ACK_BYTES];
    size_t raw_len = ds_frame_pack_ack(&ack, raw);
    ds_err_t err = ds_phy_send_raw(&ctx->port, raw, raw_len, send_rate, NULL);
    rx_log(ctx, DS_EV_RX_ACK_TX, send_rate, ack_seq, err,
           ack.err_ratio_pct, (uint32_t)atype | ((uint32_t)dup_flag << 8));
    return err;
}

/* Handle CTRL_SYNC in WAIT_SYNC / WAIT_BASE_RECOVERY / EOF_LINGER.
 * Returns: 0 = new or active session (proceed to WAIT_DATA),
 *          1 = completed session (sent DONE),
 *         -1 = malformed CTRL_SYNC. */
static int rx_handle_ctrl_sync(ds_rx_ctx_t *ctx, const ds_data_frame_t *frame,
                               const ds_phy_rx_metrics_t *m,
                               int64_t t_wake_cand_us, bool has_wake_cand) {
    ds_ctrl_sync_t sync;
    if (ds_frame_unpack_ctrl_sync(frame->payload, frame->len, &sync) != DS_OK) {
        return -1;
    }

    if (ctx->has_last_session == 0U || sync.session_id != ctx->last_session_id) {
        /* New session: commit t_wake, reset trace/stats & sequence tracking. */
        int64_t t_wake = has_wake_cand ? t_wake_cand_us : ds_hal_time_us();
        ds_diag_reset(&ctx->trace, t_wake);
        memset(&ctx->stats, 0, sizeof(ctx->stats));
        ctx->stats.t_wake_us = t_wake;
        ctx->stats.session_id = sync.session_id;
        ctx->stats.pattern_id = sync.pattern_id;
        ctx->stats.expected_total_bytes = sync.total_bytes;

        ctx->has_last_session = 1U;
        ctx->last_session_id = sync.session_id;
        ctx->last_session_done = 0U;
        ctx->expected_seq = 0U;
        ctx->current_offset = 0U;

        if (ctx->cfg.on_session_start_cb != NULL) {
            ctx->cfg.on_session_start_cb(sync.session_id, sync.pattern_id,
                                         sync.total_bytes, ctx->cfg.user_ctx);
        }

        rx_log(ctx, DS_EV_RX_SYNC, DS_BASE_RATE_ID, 0U, DS_OK, 0U, sync.total_bytes);
        (void)rx_send_ack(ctx, DS_BASE_RATE_ID, DS_BASE_RATE_ID,
                          m->t_frame_end_us, DS_ATYPE_CTRL_ACK, 0U, 0U, m);
        return 0;
    }

    if (ctx->last_session_done == 0U) {
        /* Resync same active session: keep stats and expected_seq. */
        rx_log(ctx, DS_EV_RX_SYNC, DS_BASE_RATE_ID, ctx->expected_seq,
               DS_OK, 1U, ctx->current_offset);
        (void)rx_send_ack(ctx, DS_BASE_RATE_ID, DS_BASE_RATE_ID,
                          m->t_frame_end_us, DS_ATYPE_CTRL_ACK,
                          ctx->expected_seq, 1U, m);
        return 0;
    }

    /* Case D2 / A4: session already finished -> reply DS_ATYPE_DONE. */
    rx_log(ctx, DS_EV_RX_SYNC, DS_BASE_RATE_ID, ctx->last_eof_seq,
           DS_OK, 2U, sync.session_id);
    (void)rx_send_ack(ctx, DS_BASE_RATE_ID, DS_BASE_RATE_ID,
                      m->t_frame_end_us, DS_ATYPE_DONE,
                      ctx->last_eof_seq, 1U, m);
    return 1;
}

static ds_err_t rx_process_data_frame(ds_rx_ctx_t *ctx,
                                      const ds_data_frame_t *frame,
                                      uint8_t r_old,
                                      const ds_phy_rx_metrics_t *m,
                                      uint8_t *ack_rate_out,
                                      bool *is_eof_out) {
    if (ctx->stats.t_data_start_us == 0) {
        ctx->stats.t_data_start_us = ds_hal_time_us();
    }

    ctx->stats.rx_valid++;
    ctx->stats.err_glitch_total += m->glitch_count;
    ctx->stats.rate_hist[r_old]++;

    bool is_eof = (frame->type == DS_TYPE_DATA_EOF);
    bool is_dup = (frame->seq != ctx->expected_seq);

    if (!is_dup) {
        bool payload_ok = true;
        if (frame->len > 0U && ctx->cfg.on_payload_cb != NULL) {
            payload_ok = ctx->cfg.on_payload_cb(ctx->current_offset,
                                                frame->payload, frame->len,
                                                ctx->cfg.user_ctx);
        }
        if (!payload_ok) {
            ctx->stats.frames_payload_err++;
        }
        ctx->stats.global_crc32 = ds_crc32_update(ctx->stats.global_crc32,
                                                  frame->payload, frame->len);
        ctx->stats.valid_unique_payload_bytes += (uint64_t)frame->len;
        ctx->stats.unique_packets_ok++;
        ctx->current_offset += (uint32_t)frame->len;
        ctx->expected_seq ^= 1U;
    } else {
        ctx->stats.frames_dup++;
    }

    if (is_eof && ctx->last_session_done == 0U) {
        ctx->stats.t_end_us = ds_hal_time_us();
        ctx->last_session_done = 1U;
        ctx->last_eof_seq = frame->seq;
    }

    uint8_t ack_rate = r_old;
    if (!is_eof && frame->rate_id != r_old && frame->rate_id <= ctx->max_rate) {
        ack_rate = frame->rate_id;
    }

    rx_log(ctx, DS_EV_RX_DATA_OK, r_old, frame->seq, DS_OK,
           is_dup ? 1U : 0U, ctx->current_offset);
    (void)rx_send_ack(ctx, r_old, ack_rate, m->t_frame_end_us,
                      DS_ATYPE_ACK, frame->seq, is_dup ? 1U : 0U, m);

    *ack_rate_out = ack_rate;
    *is_eof_out = is_eof;
    return DS_OK;
}

ds_err_t ds_rx_receive_session(ds_rx_handle_t handle, uint32_t wait_wake_ms,
                               ds_rx_stats_t *out_stats) {
    ds_rx_ctx_t *ctx = handle;
    ds_err_t result = DS_OK;
    if (ctx == NULL) {
        return DS_ERR_ARG;
    }

    uint8_t state = RX_STATE_IDLE;
    uint8_t r_old = DS_BASE_RATE_ID;
    uint8_t r_trial = DS_BASE_RATE_ID;
    int64_t t_wake_cand_us = 0;
    bool has_wake_cand = false;
    int64_t t_state_start_us = ds_hal_time_us();
    int64_t t_last_valid_us = t_state_start_us;
    int64_t t_eof_start_us = 0;
    bool done_flag = false;

    while (!done_flag) {
        if (state == RX_STATE_IDLE) {
            ds_err_t werr = ds_phy_wait_wake(&ctx->port, wait_wake_ms, &t_wake_cand_us);
            if (werr != DS_OK) {
                result = werr;
                goto cleanup;
            }
            has_wake_cand = true;
            r_old = DS_BASE_RATE_ID;
            t_state_start_us = ds_hal_time_us();
            rx_log(ctx, DS_EV_RX_WAKE, DS_BASE_RATE_ID, 0U, DS_OK, 0U, 0U);
            state = RX_STATE_WAIT_SYNC;
        } else if (state == RX_STATE_WAIT_SYNC || state == RX_STATE_WAIT_BASE_RECOVERY) {
            int64_t limit_ms = (state == RX_STATE_WAIT_SYNC)
                                   ? (int64_t)DS_T_SYNC_WAIT_MS
                                   : (int64_t)DS_T_RX_SESSION_TIMEOUT_MS;
            int64_t rem_us = limit_ms * 1000LL - (ds_hal_time_us() - t_state_start_us);
            if (rem_us <= 0) {
                if (state == RX_STATE_WAIT_SYNC) {
                    rx_log(ctx, DS_EV_RX_FALSE_WAKE, DS_BASE_RATE_ID, 0U,
                           DS_ERR_TIMEOUT_SOF, 0U, 0U);
                    result = DS_ERR_TIMEOUT_WAKE;
                } else {
                    result = DS_ERR_TIMEOUT_SESSION;
                }
                goto cleanup;
            }

            ds_data_frame_t frame;
            ds_phy_rx_metrics_t m;
            uint32_t wait_us = (rem_us > 50000LL) ? 50000U : (uint32_t)rem_us;
            ds_err_t err = rx_recv_frame(ctx, DS_BASE_RATE_ID, wait_us, &frame, &m);
            if (err == DS_ERR_TIMEOUT_SOF) {
                continue;
            }
            if (err == DS_ERR_WAKE_DETECTED) {
                rx_log(ctx, DS_EV_WAKE_DET, DS_BASE_RATE_ID, 0U,
                       DS_ERR_WAKE_DETECTED, 0U, 0U);
                t_wake_cand_us = ds_hal_time_us();
                has_wake_cand = true;
                continue;
            }
            if (err != DS_OK) {
                rx_count_error(ctx, err, &m);
                (void)ds_phy_idle_qualify(&ctx->port, DS_BASE_RATE_ID, 2000U);
                continue;
            }

            if (frame.type == DS_TYPE_CTRL && frame.len >= 1U &&
                frame.payload[0] == DS_CTRL_SYNC) {
                int rc = rx_handle_ctrl_sync(ctx, &frame, &m,
                                             t_wake_cand_us, has_wake_cand);
                has_wake_cand = false;
                if (rc == 0) {
                    r_old = DS_BASE_RATE_ID;
                    t_last_valid_us = ds_hal_time_us();
                    t_state_start_us = t_last_valid_us;
                    state = RX_STATE_WAIT_DATA;
                } else if (rc == 1) {
                    /* Late CTRL_SYNC for finished session -> return DONE cleanly. */
                    result = DS_OK;
                    goto cleanup;
                }
            } else {
                (void)ds_phy_idle_qualify(&ctx->port, DS_BASE_RATE_ID, 2000U);
            }
        } else if (state == RX_STATE_WAIT_DATA || state == RX_STATE_WAIT_DATA_TRIAL) {
            bool is_trial = (state == RX_STATE_WAIT_DATA_TRIAL);
            uint8_t listen_rate = is_trial ? r_trial : r_old;
            uint32_t sof_wait_us;

            if (is_trial) {
                sof_wait_us = DS_T_RX_COMMIT_US;
            } else {
                int64_t idle_elapsed = ds_hal_time_us() - t_last_valid_us;
                if (r_old > DS_BASE_RATE_ID &&
                    idle_elapsed >= (int64_t)DS_T_RX_FALLBACK_BASE_MS * 1000LL) {
                    ctx->stats.base_fallbacks++;
                    rx_log(ctx, DS_EV_RX_BASE_FALLBACK, r_old,
                           ctx->expected_seq, DS_ERR_TIMEOUT_SOF, 0U,
                           ctx->current_offset);
                    r_old = DS_BASE_RATE_ID;
                    t_state_start_us = ds_hal_time_us();
                    state = RX_STATE_WAIT_BASE_RECOVERY;
                    continue;
                }
                if (r_old == DS_BASE_RATE_ID &&
                    idle_elapsed >= (int64_t)DS_T_RX_SESSION_TIMEOUT_MS * 1000LL) {
                    result = DS_ERR_TIMEOUT_SESSION;
                    goto cleanup;
                }
                sof_wait_us = 10000U;
            }

            ds_data_frame_t frame;
            ds_phy_rx_metrics_t m;
            ds_err_t err = rx_recv_frame(ctx, listen_rate, sof_wait_us, &frame, &m);
            if (err == DS_ERR_TIMEOUT_SOF) {
                if (is_trial) {
                    ctx->stats.trial_reverts++;
                    rx_log(ctx, DS_EV_RX_TRIAL_REVERT, r_trial,
                           ctx->expected_seq, DS_ERR_TIMEOUT_SOF, 0U, r_old);
                    state = RX_STATE_WAIT_DATA;
                }
                continue;
            }
            if (err == DS_ERR_WAKE_DETECTED) {
                /* A2: drop to RATE 0 without incrementing err_ds_violation. */
                rx_log(ctx, DS_EV_WAKE_DET, listen_rate, ctx->expected_seq,
                       DS_ERR_WAKE_DETECTED, 0U, 0U);
                r_old = DS_BASE_RATE_ID;
                t_state_start_us = ds_hal_time_us();
                state = RX_STATE_WAIT_SYNC;
                continue;
            }

            if (is_trial) {
                /* Commit r_trial on any received SOF (data or CRC error). */
                r_old = r_trial;
                rx_log(ctx, DS_EV_RX_TRIAL_COMMIT, r_old,
                       ctx->expected_seq, err, 0U, 0U);
                state = RX_STATE_WAIT_DATA;
            }

            if (err != DS_OK) {
                rx_count_error(ctx, err, &m);
                rx_log(ctx, DS_EV_ERR, r_old, ctx->expected_seq,
                       err, (uint8_t)m.glitch_count, ctx->current_offset);
                (void)ds_phy_idle_qualify(&ctx->port, r_old, 2000U);
                continue;
            }

            t_last_valid_us = ds_hal_time_us();

            if (frame.type == DS_TYPE_CTRL) {
                if (frame.len >= 1U && frame.payload[0] == DS_CTRL_SYNC) {
                    int rc = rx_handle_ctrl_sync(ctx, &frame, &m, 0, false);
                    if (rc == 1) {
                        result = DS_OK;
                        goto cleanup;
                    }
                    if (rc == 0) {
                        r_old = DS_BASE_RATE_ID;
                        t_last_valid_us = ds_hal_time_us();
                        t_state_start_us = t_last_valid_us;
                    }
                }
                continue;
            }

            uint8_t ack_rate = r_old;
            bool is_eof = false;
            (void)rx_process_data_frame(ctx, &frame, r_old, &m, &ack_rate, &is_eof);
            if (is_eof) {
                t_eof_start_us = ds_hal_time_us();
                state = RX_STATE_EOF_LINGER;
            } else if (ack_rate != r_old) {
                r_trial = ack_rate;
                rx_log(ctx, DS_EV_RX_TRIAL_START, r_trial, frame.seq,
                       DS_OK, 0U, r_old);
                state = RX_STATE_WAIT_DATA_TRIAL;
            }
        } else if (state == RX_STATE_EOF_LINGER) {
            int64_t rem_us = (int64_t)DS_T_RX_EOF_LINGER_MS * 1000LL -
                             (ds_hal_time_us() - t_eof_start_us);
            if (rem_us <= 0) {
                rx_log(ctx, DS_EV_RX_DONE, r_old, ctx->last_eof_seq,
                       DS_OK, 0U, ctx->current_offset);
                done_flag = true;
                break;
            }

            ds_data_frame_t frame;
            ds_phy_rx_metrics_t m;
            ds_err_t err = rx_recv_frame(ctx, r_old, (uint32_t)rem_us, &frame, &m);
            if (err == DS_ERR_TIMEOUT_SOF) {
                done_flag = true;
                break;
            }
            if (err == DS_ERR_WAKE_DETECTED) {
                /* Tx started a new session (or recovery Wake) during linger. */
                rx_log(ctx, DS_EV_WAKE_DET, r_old, ctx->last_eof_seq,
                       DS_ERR_WAKE_DETECTED, 0U, 0U);
                r_old = DS_BASE_RATE_ID;
                t_wake_cand_us = ds_hal_time_us();
                has_wake_cand = true;
                t_state_start_us = t_wake_cand_us;
                state = RX_STATE_WAIT_SYNC;
                continue;
            }
            if (err != DS_OK) {
                (void)ds_phy_idle_qualify(&ctx->port, r_old, 2000U);
                continue;
            }

            if (frame.type == DS_TYPE_CTRL && frame.len >= 1U) {
                if (frame.payload[0] == DS_CTRL_STATS) {
                    ds_ctrl_stats_t cs;
                    if (ds_frame_unpack_ctrl_stats(frame.payload, frame.len, &cs) == DS_OK) {
                        ctx->stats.has_tx_stats = true;
                        ctx->stats.reported_tx_frames = cs.total_tx_frames;
                        ctx->stats.reported_tx_crc32 = cs.global_crc32;
                        rx_log(ctx, DS_EV_RX_STATS, r_old, frame.seq,
                               DS_OK, 0U, cs.total_tx_frames);
                    }
                } else if (frame.payload[0] == DS_CTRL_SYNC) {
                    int rc = rx_handle_ctrl_sync(ctx, &frame, &m, 0, false);
                    if (rc == 0) {
                        r_old = DS_BASE_RATE_ID;
                        t_last_valid_us = ds_hal_time_us();
                        t_state_start_us = t_last_valid_us;
                        state = RX_STATE_WAIT_DATA;
                    } else if (rc == 1) {
                        result = DS_OK;
                        goto cleanup;
                    }
                }
            } else if (frame.type == DS_TYPE_DATA_EOF) {
                /* Do NOT modify t_end_us on duplicate DATA_EOF during linger. */
                ctx->stats.rx_valid++;
                ctx->stats.frames_dup++;
                (void)rx_send_ack(ctx, r_old, r_old, m.t_frame_end_us,
                                  DS_ATYPE_ACK, frame.seq, 1U, &m);
            }
        }
    }

cleanup:
    ds_hal_bus_release(&ctx->port);
    if (out_stats != NULL) {
        *out_stats = ctx->stats;
    }
    return result;
}

ds_err_t ds_rx_init(const ds_rx_config_t *cfg, ds_rx_handle_t *out_handle) {
    if (cfg == NULL || out_handle == NULL) {
        return DS_ERR_ARG;
    }
    *out_handle = NULL;

    ds_config_init(ds_hal_cpu_freq_mhz());
    ds_crc_init();

    ds_rx_ctx_t *ctx = (ds_rx_ctx_t *)calloc(1U, sizeof(*ctx));
    if (ctx == NULL) {
        return DS_ERR_NO_MEM;
    }

    ds_err_t err = ds_hal_port_init(&ctx->port, cfg->pin_d, cfg->pin_s, true);
    if (err != DS_OK) {
        free(ctx);
        return err;
    }

    ctx->cfg = *cfg;
    uint8_t hal_max = ds_hal_max_supported_rate();
    ctx->max_rate = (cfg->fixed_rate_mode != 0U && cfg->fixed_rate_id < hal_max)
                        ? cfg->fixed_rate_id
                        : hal_max;
    ds_diag_init(&ctx->trace, cfg->enable_trace, ds_hal_time_us());

    *out_handle = ctx;
    return DS_OK;
}

ds_err_t ds_rx_deinit(ds_rx_handle_t handle) {
    if (handle == NULL) {
        return DS_ERR_ARG;
    }
    ds_hal_port_deinit(&handle->port);
    free(handle);
    return DS_OK;
}

const ds_trace_buf_t *ds_rx_get_trace(ds_rx_handle_t handle) {
    if (handle == NULL) {
        return NULL;
    }
    return &handle->trace;
}
