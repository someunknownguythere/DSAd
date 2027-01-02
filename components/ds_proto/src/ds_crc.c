/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/**
 * @file ds_crc.c
 * @brief Triển khai tính CRC-16-CCITT, CRC-8-AUTOSAR bằng bảng tra cứu (LUT) trong RAM và CRC-32 qua HAL.
 *
 * Vai trò trong kiến trúc 4 tầng:
 * - Thuộc Tầng 3 (Đóng gói khung & Kiểm tra toàn vẹn dữ liệu).
 * - Các hàm tính CRC-16 và CRC-8 được đặt thuộc tính `DS_IRAM_ATTR` để thực thi trực tiếp từ IRAM
 *   với độ trễ cực thấp (tránh cache miss từ Flash), giúp Rx kịp đáp ứng hạn chót `T_rx_ack_deadline` (400 us).
 */
#include "ds_crc.h"

#include <stdbool.h>

#include "hal/ds_hal.h"

/* Bảng tra cứu 256 phần tử cho CRC-16-CCITT (512 byte RAM) và CRC-8-AUTOSAR (256 byte RAM). */
static uint16_t s_crc16_lut[256];
static uint8_t  s_crc8_lut[256];
static bool     s_crc_inited = false;

/*
 * Sinh trước cả hai bảng LUT 256 phần tử bằng phép chia đa thức theo từng bit (MSB-first, không đảo bit):
 * - CRC-16-CCITT (đa thức 0x1021):
 *   Đưa byte `i` vào 8 bit cao (`c16 = i << 8`), lặp 8 lần: nếu bit MSB (`0x8000`) là 1 thì dịch trái 1 bit
 *   rồi XOR với đa thức `0x1021`; ngược lại chỉ dịch trái 1 bit.
 * - CRC-8-AUTOSAR (đa thức 0x2F):
 *   Khởi tạo `c8 = i`, lặp 8 lần: nếu bit MSB (`0x80`) là 1 thì dịch trái 1 bit rồi XOR với đa thức `0x2F`;
 *   ngược lại chỉ dịch trái 1 bit.
 */
DS_IRAM_ATTR void ds_crc_init(void) {
    if (s_crc_inited) {
        return;
    }

    for (uint32_t i = 0U; i < 256U; i++) {
        /* Vòng lặp 8 bit cho CRC-16-CCITT (poly 0x1021, MSB-first) */
        uint16_t c16 = (uint16_t)(i << 8);
        for (uint8_t b = 0U; b < 8U; b++) {
            if ((c16 & 0x8000U) != 0U) {
                c16 = (uint16_t)((c16 << 1) ^ 0x1021U);
            } else {
                c16 = (uint16_t)(c16 << 1);
            }
        }
        s_crc16_lut[i] = c16;

        /* Vòng lặp 8 bit cho CRC-8-AUTOSAR (poly 0x2F, MSB-first) */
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

/*
 * Tính CRC-16-CCITT theo từng byte bằng bảng tra `s_crc16_lut`:
 * - Khởi tạo thanh ghi `crc = 0xFFFF`.
 * - Với mỗi byte dữ liệu: chỉ số tra bảng là `idx = (crc >> 8) ^ data[i]`,
 *   sau đó cập nhật `crc = (crc << 8) ^ s_crc16_lut[idx]`.
 * - Không thực hiện XOR đầu ra (`xorout = 0x0000`).
 */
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

/*
 * Tính CRC-8-AUTOSAR theo từng byte bằng bảng tra `s_crc8_lut`:
 * - Khởi tạo `crc = 0xFF`.
 * - Với mỗi byte dữ liệu: `crc = s_crc8_lut[crc ^ data[i]]`.
 * - Kết thúc bằng phép XOR đầu ra `crc ^ 0xFF` theo đúng chuẩn AUTOSAR.
 */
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

/* Cập nhật CRC-32 toàn phiên thông qua lớp HAL (bỏ qua an toàn nếu data NULL hoặc len == 0). */
uint32_t ds_crc32_update(uint32_t crc, const uint8_t *data, size_t len) {
    if (data == NULL || len == 0U) {
        return crc;
    }
    return ds_hal_crc32_le(crc, data, len);
}
