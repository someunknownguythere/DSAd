#include "ds_crc.h"

#include <stdbool.h>

#include "hal/ds_hal.h"

static uint16_t s_crc16_lut[256];
static uint8_t  s_crc8_lut[256];
static bool     s_crc_inited = false;

void ds_crc_init(void) {
    if (s_crc_inited) {
        return;
    }

    for (uint32_t i = 0U; i < 256U; i++) {
        uint16_t c16 = (uint16_t)(i << 8);
        for (uint8_t b = 0U; b < 8U; b++) {
            if ((c16 & 0x8000U) != 0U) {
                c16 = (uint16_t)((c16 << 1) ^ 0x1021U);
            } else {
                c16 = (uint16_t)(c16 << 1);
            }
        }
        s_crc16_lut[i] = c16;

        uint8_t c8 = (uint8_t)i;
        for (uint8_t b = 0U; b < 8U; b++) {
            if ((c8 & 0x80U) != 0U) {
                c8 = (uint8_t)((c8 << 1) ^ 0x2FU);
            } else {
                c8 = (uint8_t)(c8 << 1);
            }
        }
        s_crc8_lut[i] = c8;
    }

    s_crc_inited = true;
}

DS_IRAM_ATTR uint16_t ds_crc16_ccitt(const uint8_t *data, size_t len) {
    if (data == NULL && len > 0U) {
        return 0U;
    }
    if (!s_crc_inited) {
        ds_crc_init();
    }

    uint16_t crc = 0xFFFFU;
    for (size_t i = 0U; i < len; i++) {
        uint8_t idx = (uint8_t)(((crc >> 8) ^ data[i]) & 0xFFU);
        crc = (uint16_t)((crc << 8) ^ s_crc16_lut[idx]);
    }
    return crc;
}

DS_IRAM_ATTR uint8_t ds_crc8_autosar(const uint8_t *data, size_t len) {
    if (data == NULL && len > 0U) {
        return 0U;
    }
    if (!s_crc_inited) {
        ds_crc_init();
    }

    uint8_t crc = 0xFFU;
    for (size_t i = 0U; i < len; i++) {
        crc = s_crc8_lut[crc ^ data[i]];
    }
    return (uint8_t)(crc ^ 0xFFU);
}

uint32_t ds_crc32_update(uint32_t crc, const uint8_t *data, size_t len) {
    if (data == NULL || len == 0U) {
        return crc;
    }
    return ds_hal_crc32_le(crc, data, len);
}
