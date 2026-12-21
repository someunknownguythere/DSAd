#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ds_diag.h"
#include "ds_rx.h"
#include "ds_tx.h"
#include "ds_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Caller-owned Wire.h-style facade instance.
 * Zero global state: safe to place separate Tx/Rx instances on two CPU cores.
 */
typedef struct {
    int            pin_d;
    int            pin_s;
    ds_tx_handle_t tx;
    ds_rx_handle_t rx;
    uint8_t        next_session_id;
    uint8_t        max_rate_id;
    uint8_t        fixed_rate_mode;
    uint8_t        fixed_rate_id;
    bool           initialized;
    ds_err_t       last_err;
    ds_tx_stats_t  last_tx_stats;
    ds_rx_stats_t  last_rx_stats;

    /* Temporary receive target active only inside ds_receive() */
    uint8_t       *rx_buf;
    size_t         rx_max_len;
    size_t         rx_len;
    bool           rx_overflow;
} ds_link_t;

/**
 * @brief Initialize a link instance (lazy hardware allocation on first send/receive).
 */
ds_err_t ds_begin(ds_link_t *link, int pin_d, int pin_s);

/**
 * @brief Release any active Tx/Rx handle and return pins to safe INPUT + PULL-UP.
 */
void ds_end(ds_link_t *link);

/**
 * @brief Set upper adaptive rate limit (0..DS_RATE_COUNT-1).
 */
ds_err_t ds_set_max_rate(ds_link_t *link, uint8_t max_rate_id);

/**
 * @brief Send a binary buffer in one call (auto-switches from Rx to Tx if needed).
 */
ds_err_t ds_send(ds_link_t *link, const void *data, size_t len);

/**
 * @brief Send a NUL-terminated string in one call.
 */
ds_err_t ds_send_str(ds_link_t *link, const char *str);

/**
 * @brief Wait for and receive one session into buf (auto-switches from Tx to Rx).
 * @return >0 bytes received (or 0 on timeout), <0 negated ds_err_t on error.
 */
int ds_receive(ds_link_t *link, void *buf, size_t max_len, uint32_t timeout_ms);

/** Return the ds_err_t recorded by the most recent operation. */
ds_err_t ds_last_err(const ds_link_t *link);

/** Return read-only pointer to stats from the most recent ds_send(). */
const ds_tx_stats_t *ds_last_tx_stats(const ds_link_t *link);

/** Return read-only pointer to stats from the most recent ds_receive(). */
const ds_rx_stats_t *ds_last_rx_stats(const ds_link_t *link);

#ifdef __cplusplus
}

/**
 * Optional header-only C++ wrapper mimicking Arduino's Wire.h ergonomics.
 */
class DSWire {
public:
    DSWire() : link_{} {}
    ~DSWire() { end(); }

    DSWire(const DSWire &) = delete;
    DSWire &operator=(const DSWire &) = delete;

    ds_err_t begin(int pin_d, int pin_s) { return ds_begin(&link_, pin_d, pin_s); }
    void     end() { ds_end(&link_); }
    ds_err_t setMaxRate(uint8_t max_rate_id) { return ds_set_max_rate(&link_, max_rate_id); }

    ds_err_t send(const void *data, size_t len) { return ds_send(&link_, data, len); }
    ds_err_t send(const char *str) { return ds_send_str(&link_, str); }

    int receive(void *buf, size_t max_len, uint32_t timeout_ms = 500U) {
        return ds_receive(&link_, buf, max_len, timeout_ms);
    }

    ds_err_t             lastError() const { return ds_last_err(&link_); }
    const ds_tx_stats_t *lastTxStats() const { return ds_last_tx_stats(&link_); }
    const ds_rx_stats_t *lastRxStats() const { return ds_last_rx_stats(&link_); }

private:
    ds_link_t link_;
};
#endif /* __cplusplus */
