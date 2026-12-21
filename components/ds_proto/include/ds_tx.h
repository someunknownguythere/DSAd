#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ds_diag.h"
#include "ds_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Opaque handle to one independent Tx instance. */
typedef struct ds_tx_ctx_s *ds_tx_handle_t;

/** Configuration for initializing a Tx driver instance. */
typedef struct {
    int      pin_d;            /* Data GPIO pin (provided by app) */
    int      pin_s;            /* Strobe GPIO pin (provided by app) */
    uint8_t  fixed_rate_mode;  /* 0 = auto adaptive, 1 = lock fixed_rate_id */
    uint8_t  fixed_rate_id;    /* Fixed rate (0..11) when fixed_rate_mode == 1 */
    uint8_t  max_rate_id;      /* Upper cap (0..11), clamped by HAL */
    bool     enable_trace;     /* Enable in-RAM trace buffer */
    /** Optional offset-based payload provider (NULL when using ds_tx_send_buf). */
    void   (*fill_payload_cb)(uint32_t offset, uint8_t *dst, size_t len, void *user_ctx);
    void    *user_ctx;
} ds_tx_config_t;

#define DS_TX_CONFIG_DEFAULT(pd, ps) { \
    .pin_d = (pd), .pin_s = (ps), \
    .fixed_rate_mode = 0U, .fixed_rate_id = 0U, \
    .max_rate_id = (DS_RATE_COUNT - 1U), \
    .enable_trace = true, .fill_payload_cb = NULL, .user_ctx = NULL \
}

/**
 * @brief Initialize a Tx instance and configure pins to safe INPUT + PULL-UP.
 */
ds_err_t ds_tx_init(const ds_tx_config_t *cfg, ds_tx_handle_t *out_handle);

/**
 * @brief Deinitialize a Tx instance and leave pins in safe INPUT + PULL-UP.
 */
ds_err_t ds_tx_deinit(ds_tx_handle_t handle);

/**
 * @brief Update rate mode/cap between sessions without reinitializing pins.
 */
ds_err_t ds_tx_set_rate_cfg(ds_tx_handle_t handle, uint8_t fixed_rate_mode,
                            uint8_t fixed_rate_id, uint8_t max_rate_id);

/**
 * @brief Send a stream using fill_payload_cb indexed by absolute byte offset.
 */
ds_err_t ds_tx_send_stream(ds_tx_handle_t handle, uint8_t session_id,
                           uint8_t pattern_id, uint32_t total_bytes,
                           ds_tx_stats_t *out_stats);

/**
 * @brief Send a caller-provided contiguous byte buffer.
 */
ds_err_t ds_tx_send_buf(ds_tx_handle_t handle, uint8_t session_id,
                        const uint8_t *buf, size_t len,
                        ds_tx_stats_t *out_stats);

/**
 * @brief Access the read-only in-RAM trace buffer owned by this Tx handle.
 */
const ds_trace_buf_t *ds_tx_get_trace(ds_tx_handle_t handle);

#ifdef __cplusplus
}
#endif
