#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ds_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Maximum number of trace events retained per handle (256 * 12B = 3 KB). */
#define DS_TRACE_CAPACITY 256U

/** Diagnostic trace event identifiers. */
typedef enum {
    DS_EV_NONE = 0,
    DS_EV_TX_WAKE,
    DS_EV_TX_SYNC,
    DS_EV_TX_SEND,
    DS_EV_TX_ACK_OK,
    DS_EV_TX_ACK_ERR,
    DS_EV_TX_RETRY,
    DS_EV_TX_RECOVER,
    DS_EV_TX_STATS,
    DS_EV_TX_DONE,
    DS_EV_RX_WAKE,
    DS_EV_RX_FALSE_WAKE,
    DS_EV_RX_SYNC,
    DS_EV_RX_DATA_OK,
    DS_EV_RX_ACK_TX,
    DS_EV_RX_DEADLINE_MISS,
    DS_EV_RX_TRIAL_START,
    DS_EV_RX_TRIAL_COMMIT,
    DS_EV_RX_TRIAL_REVERT,
    DS_EV_RX_BASE_FALLBACK,
    DS_EV_RX_STATS,
    DS_EV_RX_DONE,
    DS_EV_WAKE_DET,
    DS_EV_ERR,
} ds_trace_ev_t;

/** Single 12-byte ring-buffer trace record. */
typedef struct {
    uint32_t t_rel_us;  /* Timestamp relative to t_origin_us */
    uint8_t  ev;        /* ds_trace_ev_t */
    uint8_t  rate_id;   /* Active RATE_ID (0..11) */
    uint8_t  seq_err;   /* bit[7]=seq, bit[6:0]=ds_err_t */
    uint8_t  quality;   /* ERR_RATIO_PCT or glitch_count */
    uint32_t info;      /* len / wrong_samples / byte offset */
} ds_trace_event_t;

/** Per-handle in-RAM circular trace buffer. */
typedef struct {
    ds_trace_event_t events[DS_TRACE_CAPACITY];
    uint32_t         head;        /* Next write slot (0..DS_TRACE_CAPACITY-1) */
    uint32_t         count;       /* Number of valid entries stored */
    uint32_t         total_ev;    /* Cumulative events recorded since reset */
    int64_t          t_origin_us; /* Origin timestamp for t_rel_us */
    bool             enabled;
} ds_trace_buf_t;

/**
 * @brief Initialize a trace ring buffer.
 */
void ds_diag_init(ds_trace_buf_t *buf, bool enabled, int64_t t_origin_us);

/**
 * @brief Clear a trace ring buffer and set a new origin timestamp.
 */
void ds_diag_reset(ds_trace_buf_t *buf, int64_t t_origin_us);

/**
 * @brief Append one trace record in RAM (hot-path safe, no I/O).
 */
void ds_diag_log(ds_trace_buf_t *buf, int64_t now_us, uint8_t ev,
                 uint8_t rate_id, uint8_t seq, ds_err_t err,
                 uint8_t quality, uint32_t info);

/**
 * @brief Copy stored trace events oldest-to-newest into caller buffer.
 * @return Number of events copied.
 */
size_t ds_diag_snapshot(const ds_trace_buf_t *buf, ds_trace_event_t *out,
                        size_t max_items);

/** Return static string name for a ds_err_t code. */
const char *ds_diag_err_name(ds_err_t err);

/** Return static string name for a ds_trace_ev_t code. */
const char *ds_diag_ev_name(uint8_t ev);

/** Return static string name for a ds_tx_state_t value. */
const char *ds_diag_tx_state_name(uint8_t state);

/** Return static string name for a ds_rx_state_t value. */
const char *ds_diag_rx_state_name(uint8_t state);

/**
 * @brief Format one trace event into dst using snprintf (never calls printf).
 * @return snprintf return value (chars required excluding NUL), or 0 on bad args.
 */
int ds_diag_format_event(const ds_trace_event_t *e, char *dst, size_t dst_size);

/**
 * @brief Format up to max_events (0 = all) oldest-to-newest into dst.
 * @return Number of bytes written excluding NUL.
 */
size_t ds_diag_format_trace(const ds_trace_buf_t *buf, char *dst,
                            size_t dst_size, size_t max_events);

/**
 * @brief Format Tx stats summary into caller buffer using snprintf.
 * @return snprintf return value, or 0 on bad args.
 */
int ds_diag_format_tx_stats(const ds_tx_stats_t *st, char *dst, size_t dst_size);

/**
 * @brief Format Rx stats summary into caller buffer using snprintf.
 * @return snprintf return value, or 0 on bad args.
 */
int ds_diag_format_rx_stats(const ds_rx_stats_t *st, char *dst, size_t dst_size);

#ifdef __cplusplus
}
#endif
