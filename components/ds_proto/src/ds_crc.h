#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize CRC-16-CCITT and CRC-8-AUTOSAR RAM lookup tables.
 * Idempotent; safe to call during ds_tx_init() / ds_rx_init().
 */
void ds_crc_init(void);

/**
 * @brief Compute CRC-16-CCITT (poly 0x1021, init 0xFFFF, non-reflected, xorout 0x0000).
 * Test vector: "123456789" -> 0x29B1.
 */
uint16_t ds_crc16_ccitt(const uint8_t *data, size_t len);

/**
 * @brief Compute CRC-8-AUTOSAR (poly 0x2F, init 0xFF, non-reflected, xorout 0xFF).
 * Test vector: "123456789" -> 0xDF.
 */
uint8_t ds_crc8_autosar(const uint8_t *data, size_t len);

/**
 * @brief Update IEEE 802.3 CRC-32 (reflected poly 0xEDB88320).
 * Uses ds_hal_crc32_le() (ROM helper if available, else pure C fallback).
 * Test vector: ds_crc32_update(0, "123456789", 9) -> 0xCBF43926.
 */
uint32_t ds_crc32_update(uint32_t crc, const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif
