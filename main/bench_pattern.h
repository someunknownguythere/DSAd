#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ds_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Deterministic payload pattern identifiers (strictly offset-indexed per C1). */
typedef enum {
    BENCH_PAT_PRBS      = 0,  /**< Pseudo-random CRC-friendly byte hash of offset. */
    BENCH_PAT_ALT_AA55  = 1,  /**< Alternating 0xAA / 0x55 high-frequency stress. */
    BENCH_PAT_RAMP      = 2,  /**< Linear ramp (offset & 0xFF). */
    BENCH_PAT_ALL_00    = 3,  /**< Constant 0x00 (D-S strobe transition test). */
    BENCH_PAT_ALL_FF    = 4,  /**< Constant 0xFF (D-S strobe transition test). */
    BENCH_PAT_WALKING_1 = 5,  /**< Walking-1 bit pattern (1 << (offset & 7)). */
} bench_pattern_id_t;

#define BENCH_PATTERN_SEED 0xA5C35A3CU

/** Return human-readable name for pattern_id. */
const char *bench_pattern_name(uint8_t pattern_id);

/** Compute a single deterministic byte strictly from (pattern_id, offset). */
uint8_t bench_pattern_byte(uint8_t pattern_id, uint32_t offset);

/** Fill dst[0..len-1] starting at stream byte offset. */
void bench_pattern_fill(uint8_t pattern_id, uint32_t offset, uint8_t *dst, size_t len);

/**
 * Verify src[0..len-1] against expected bytes starting at stream byte offset.
 * Returns true if all bytes match; otherwise returns false and writes the
 * stream offset of the first mismatch (if first_mismatch_off != NULL).
 */
bool bench_pattern_verify(uint8_t pattern_id, uint32_t offset,
                          const uint8_t *src, size_t len,
                          uint32_t *first_mismatch_off);

/**
 * Format Tx statistics summary into caller buffer using bounded snprintf.
 * Returns number of characters written (excluding NUL), or negative on error.
 */
int bench_format_tx_report(const ds_tx_stats_t *st, uint32_t total_bytes,
                           int64_t elapsed_us, char *buf, size_t buf_len);

/**
 * Format Rx statistics summary (Goodput, Raw PDR, elapsed us, rate histogram,
 * errors) into caller buffer using bounded snprintf.
 * Returns number of characters written (excluding NUL), or negative on error.
 */
int bench_format_rx_report(const ds_rx_stats_t *st, char *buf, size_t buf_len);

#ifdef __cplusplus
}
#endif
