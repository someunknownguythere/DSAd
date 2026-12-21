#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ds_diag.h"
#include "ds_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Opaque handle to one independent Rx instance. */
typedef struct ds_rx_ctx_s *ds_rx_handle_t;

/** Configuration for initializing an Rx driver instance. */
typedef struct {
    int      pin_d;            /* Data GPIO pin (provided by app) */
    int      pin_s;            /* Strobe GPIO pin (provided by app) */
    uint8_t  fixed_rate_mode;  /* 0 = auto adaptive, 1 = fixed_rate_id */
    uint8_t  fixed_rate_id;    /* Fixed rate (0..11) when fixed_rate_mode == 1 */
    bool     enable_trace;     /* Enable in-RAM trace buffer */
    /** Optional notification when CTRL_SYNC starts a new session. */
    void   (*on_session_start_cb)(uint8_t session_id, uint8_t pattern_id,
                                  uint32_t total_bytes, void *user_ctx);
    /** Optional callback invoked once per unique in-order payload chunk. */
    bool   (*on_payload_cb)(uint32_t offset, const uint8_t *src, size_t len,
                            void *user_ctx);
    void    *user_ctx;
} ds_rx_config_t;

#define DS_RX_CONFIG_DEFAULT(pd, ps) { \
    .pin_d = (pd), .pin_s = (ps), \
    .fixed_rate_mode = 0U, .fixed_rate_id = 0U, \
    .enable_trace = true, .on_session_start_cb = NULL, \
    .on_payload_cb = NULL, .user_ctx = NULL \
}

/**
 * @brief Initialize an Rx instance and configure pins to safe INPUT + PULL-UP.
 */
ds_err_t ds_rx_init(const ds_rx_config_t *cfg, ds_rx_handle_t *out_handle);

/**
 * @brief Deinitialize an Rx instance and leave pins in safe INPUT + PULL-UP.
 */
ds_err_t ds_rx_deinit(ds_rx_handle_t handle);

/**
 * @brief Wait for Wake + CTRL_SYNC and receive one complete session.
 * @param wait_wake_ms Max time to wait in RX_IDLE for a valid Wake pulse.
 * @param out_stats    Optional output statistics struct (may be NULL).
 */
ds_err_t ds_rx_receive_session(ds_rx_handle_t handle, uint32_t wait_wake_ms,
                               ds_rx_stats_t *out_stats);

/**
 * @brief Access the read-only in-RAM trace buffer owned by this Rx handle.
 */
const ds_trace_buf_t *ds_rx_get_trace(ds_rx_handle_t handle);

#ifdef __cplusplus
}
#endif
