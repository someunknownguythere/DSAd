#pragma once

#include <stddef.h>
#include <stdint.h>

#include "ds_hal.h"
#include "ds_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** PHY reception quality metrics collected during one frame. */
typedef struct {
    uint32_t wrong_samples;   /* Wrong on changing wire + static crosstalk */
    uint32_t right_samples;   /* A3: ONLY right samples on changing wire */
    uint16_t glitch_count;    /* Number of Glitch Reject events */
    uint16_t ds_violations;   /* Both wires changed simultaneously */
    int64_t  t_frame_end_us;  /* Timestamp immediately after STOP */
} ds_phy_rx_metrics_t;

/** Callback invoked after byte 0 (HDR0) to determine expected total frame length. */
typedef size_t (*ds_phy_len_cb_t)(uint8_t hdr0_byte, void *ctx);

/**
 * @brief Transmit a Wake pulse: (0,0) for T_wake (150 us), release, gap 200 us.
 * Always releases bus to INPUT + PULL-UP via single-exit cleanup.
 */
ds_err_t ds_phy_send_wake(ds_hal_port_t *p);

/**
 * @brief Wait for Wake pulse from RX_IDLE, debounce >= T_wake_min_valid (80 us),
 * then confirm release to (1,1).
 */
ds_err_t ds_phy_wait_wake(ds_hal_port_t *p, uint32_t timeout_ms,
                          int64_t *t_wake_us_out);

/**
 * @brief Require bus IDLE (1,1) continuously for T_idle_rearm(rate_id).
 * Called after any framing/PHY error before re-arming SOF detection.
 */
ds_err_t ds_phy_idle_qualify(const ds_hal_port_t *p, uint8_t rate_id,
                             uint32_t timeout_us);

/**
 * @brief Encode and transmit one raw Data-Strobe frame (SOF + MSB-first bits + STOP).
 * A1: computes t_next = ds_hal_get_cycles() + hold_cycles after each edge write.
 * B4: does NOT wrap Tx in a critical section.
 * Single-exit cleanup always releases pins to INPUT + PULL-UP.
 */
ds_err_t ds_phy_send_raw(ds_hal_port_t *p, const uint8_t *buf, size_t len,
                         uint8_t rate_id, int64_t *t_end_us_out);

/**
 * @brief Detect SOF and decode one raw Data-Strobe frame with majority voting.
 * B4: wraps full frame reception in critical section (single-exit cleanup).
 * A2: if (0,0) persists >= T_wake_min_valid (80 us) before bit 0 -> exits
 *     critical section, waits for (1,1), returns DS_ERR_WAKE_DETECTED.
 * A3: right_samples counts only the changing wire; wrong_samples counts both.
 */
ds_err_t ds_phy_recv_raw(ds_hal_port_t *p, uint8_t *buf, size_t max_len,
                         size_t fixed_len, ds_phy_len_cb_t len_cb, void *cb_ctx,
                         uint8_t rate_id, uint32_t sof_timeout_us,
                         size_t *out_len, ds_phy_rx_metrics_t *metrics);

#ifdef __cplusplus
}
#endif
