#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ds_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * Portable IRAM / inline attributes (zero SDK leakage outside hal/)
 * ========================================================================= */
#if defined(ESP_PLATFORM)
#  include "esp_attr.h"
#  define DS_IRAM_ATTR IRAM_ATTR
#elif defined(ESP8266)
#  define DS_IRAM_ATTR __attribute__((section(".iram.text")))
#else
#  define DS_IRAM_ATTR
#endif

#ifndef DS_ALWAYS_INLINE
#  if defined(__GNUC__) || defined(__clang__)
#    define DS_ALWAYS_INLINE static inline __attribute__((always_inline))
#  else
#    define DS_ALWAYS_INLINE static inline
#  endif
#endif

/** Fixed inline storage size for platform-private HAL data (zero malloc). */
#define DS_HAL_PRIV_WORDS 8U

/** Portable HAL port instance (no global state shared between Tx and Rx). */
typedef struct {
    int      pin_d;
    int      pin_s;
    uint32_t mask_d;
    uint32_t mask_s;
    uint8_t  drive_low;      /* Cached: 1 = low (~5mA), 0 = std (~20mA) */
    uint8_t  is_rx;          /* 1 if Wake ISR is configured */
    uint8_t  endpoint_id;    /* Mock endpoint identifier (0=Tx, 1=Rx) */
    uint8_t  initialized;
    uint64_t platform_buf[DS_HAL_PRIV_WORDS]; /* Spinlock / IRQ handle storage */
} ds_hal_port_t;

/* =========================================================================
 * Pin safety & target capability queries
 * ========================================================================= */
/** Return true if a single GPIO pin is safe for D-S use on this target. */
bool ds_hal_is_pin_safe(int pin);

/** Validate a (pin_d, pin_s) pair (safe, distinct, same bank where required). */
ds_err_t ds_hal_validate_pins(int pin_d, int pin_s);

/** Return current CPU frequency in MHz (e.g., 240, 160, 80). */
uint32_t ds_hal_cpu_freq_mhz(void);

/** Return highest RATE_ID (0..DS_RATE_COUNT-1) reliably supported on this target. */
uint8_t ds_hal_max_supported_rate(void);

/** Convert microseconds to CPU cycles using current CPU frequency. */
uint32_t ds_hal_us_to_cycles(uint32_t us);

/** Convert nanoseconds to CPU cycles using current CPU frequency (rounded). */
uint32_t ds_hal_ns_to_cycles(uint32_t ns);

/* =========================================================================
 * Port lifecycle & GPIO direction/output/input primitives
 * ========================================================================= */
/** Configure pins to safe INPUT + PULL-UP IDLE and optionally attach Wake ISR. */
ds_err_t ds_hal_port_init(ds_hal_port_t *p, int pin_d, int pin_s,
                          bool with_wake_isr);

/** Detach ISR (if any) and return pins to safe INPUT + PULL-UP. */
void ds_hal_port_deinit(ds_hal_port_t *p);

/**
 * @brief Acquire bus for push-pull driving (0 glitch):
 * preload (D,S)=(1,1) BEFORE enabling outputs.
 */
void ds_hal_bus_acquire_tx(ds_hal_port_t *p);

/** Disable outputs and return both wires to safe INPUT + PULL-UP. */
void ds_hal_bus_release(ds_hal_port_t *p);

/** Switch pins between Open-Drain (enable=true) and Input-Pullup/Push-Pull. */
void ds_hal_bus_set_opendrain(ds_hal_port_t *p, bool enable);

/** Read both wires in one atomic snapshot: bit0 = D, bit1 = S. */
uint8_t ds_hal_read_pair(const ds_hal_port_t *p);

/** Drive (d, s) atomically (0 or 1 each) using w1ts/w1tc. */
void ds_hal_write_pair(const ds_hal_port_t *p, uint8_t d, uint8_t s);

/** Update drive capability only when value changes (no-op on ESP8266/Mock). */
void ds_hal_set_drive_if_changed(ds_hal_port_t *p, uint8_t drive_low);

/* =========================================================================
 * Critical section (Rx whole-frame sampling per B4)
 * ========================================================================= */
void ds_hal_crit_enter(ds_hal_port_t *p);
void ds_hal_crit_exit(ds_hal_port_t *p);

/* =========================================================================
 * Cycle counter, delays, and monotonic timestamps
 * ========================================================================= */
uint32_t ds_hal_get_cycles(void);
void     ds_hal_wait_until(uint32_t target_cycles);
void     ds_hal_delay_us(uint32_t us);
void     ds_hal_sleep_ms(uint32_t ms);
int64_t  ds_hal_time_us(void);
uint32_t ds_hal_time_ms(void);

DS_ALWAYS_INLINE void ds_hal_delay_ms(uint32_t ms) {
    ds_hal_sleep_ms(ms);
}

/* =========================================================================
 * Wake IRQ wait & CRC-32 acceleration
 * ========================================================================= */
/** Sleep until Wake falling-edge IRQ or timeout_ms expires. Returns true if woken. */
bool ds_hal_wait_wake_irq(ds_hal_port_t *p, uint32_t timeout_ms);

/** IEEE CRC-32 update (uses ROM helper when available, else pure C fallback). */
uint32_t ds_hal_crc32_le(uint32_t crc, const uint8_t *buf, size_t len);

/* =========================================================================
 * Mock fault-injection & simulation hooks (only when DS_PROTO_USE_MOCK set)
 * ========================================================================= */
#ifdef DS_PROTO_USE_MOCK

typedef enum {
    DS_MOCK_FAULT_NONE = 0,
    DS_MOCK_FAULT_BIT_FLIP_DATA,
    DS_MOCK_FAULT_DROP_DATA,
    DS_MOCK_FAULT_DROP_ACK,
    DS_MOCK_FAULT_CORRUPT_ACK,
    DS_MOCK_FAULT_GLITCH,
    DS_MOCK_FAULT_WAKE_INJECT,
    DS_MOCK_FAULT_WIRE_OPEN_D,
    DS_MOCK_FAULT_WIRE_OPEN_S,
    DS_MOCK_FAULT_WIRE_DISCONNECT,
    DS_MOCK_FAULT_WIRE_SHORT_GND,
    DS_MOCK_FAULT_DS_VIOLATION,
    DS_MOCK_FAULT_DEADLINE_DELAY_US,
} ds_mock_fault_t;

void     ds_hal_mock_reset(void);
void     ds_hal_mock_set_cpu_freq_mhz(uint32_t mhz);
void     ds_hal_mock_set_max_rate(uint8_t max_rate_id);
void     ds_hal_mock_set_fault(ds_mock_fault_t fault, uint32_t target_frame_idx,
                               uint32_t param);
void     ds_hal_mock_clear_faults(void);
void     ds_hal_mock_set_wire_open(bool d_open, bool s_open);
void     ds_hal_mock_inject_wake(uint32_t width_us);
void     ds_hal_mock_inject_bit_flip_next(uint32_t bit_index);
void     ds_hal_mock_advance_time_us(uint32_t us);
void     ds_hal_mock_set_step_cb(void (*cb)(void *ctx), void *ctx);
uint32_t ds_hal_mock_get_contention_count(void);
uint32_t ds_hal_mock_get_glitch_injected(void);

#endif /* DS_PROTO_USE_MOCK */

#ifdef __cplusplus
}
#endif
