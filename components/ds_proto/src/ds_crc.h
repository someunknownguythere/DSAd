/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/**
 * @file ds_crc.h
 * @brief Giao diện tính toán mã kiểm tra toàn vẹn CRC-16-CCITT, CRC-8-AUTOSAR và IEEE CRC-32.
 *
 * Vai trò trong kiến trúc 4 tầng:
 * - Thuộc Tầng 3 (Đóng gói khung & Kiểm tra toàn vẹn dữ liệu).
 * - Cung cấp 3 thuật toán CRC phục vụ từng mục đích cụ thể trong giao thức:
 *   + CRC-16-CCITT: bảo vệ khung DATA/CTRL (`HDR0 + HDR1 + PAYLOAD`).
 *   + CRC-8-AUTOSAR: bảo vệ khung phản hồi ACK 3 byte (`ACTRL + CH_QUALITY`).
 *   + IEEE 802.3 CRC-32: kiểm tra toàn vẹn xuyên suốt toàn bộ payload của một phiên truyền.
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Khởi tạo bảng tra cứu (LUT 256 phần tử) trong RAM cho CRC-16-CCITT và CRC-8-AUTOSAR.
 *
 * Hàm có tính idempotent (gọi lặp lại sẽ bỏ qua); an toàn khi gọi trong `ds_tx_init()` / `ds_rx_init()`.
 */
void ds_crc_init(void);

/**
 * @brief Tính mã CRC-16-CCITT (đa thức `0x1021`, khởi tạo `0xFFFF`, không đảo bit, `xorout = 0x0000`).
 *
 * Vector kiểm chuẩn: `"123456789"` -> `0x29B1`.
 *
 * @param data Con trỏ tới vùng dữ liệu đầu vào.
 * @param len  Độ dài dữ liệu tính theo byte.
 * @return Giá trị CRC-16 (hoặc `0` nếu `data == NULL && len > 0`).
 */
uint16_t ds_crc16_ccitt(const uint8_t *data, size_t len);

/**
 * @brief Tính mã CRC-8-AUTOSAR (đa thức `0x2F`, khởi tạo `0xFF`, không đảo bit, `xorout = 0xFF`).
 *
 * Vector kiểm chuẩn: `"123456789"` -> `0xDF`.
 *
 * @param data Con trỏ tới vùng dữ liệu đầu vào.
 * @param len  Độ dài dữ liệu tính theo byte.
 * @return Giá trị CRC-8 (hoặc `0` nếu `data == NULL && len > 0`).
 */
uint8_t ds_crc8_autosar(const uint8_t *data, size_t len);

/**
 * @brief Cập nhật lũy tiến mã IEEE 802.3 CRC-32 (đa thức đảo bit `0xEDB88320`).
 *
 * Ủy quyền cho `ds_hal_crc32_le()` (tận dụng hàm ROM tăng tốc phần cứng nếu nền tảng hỗ trợ,
 * ngược lại tự động dùng triển khai C thuần).
 * Vector kiểm chuẩn: `ds_crc32_update(0, "123456789", 9)` -> `0xCBF43926`.
 *
 * @param crc  Giá trị CRC-32 tích lũy từ khối trước (bắt đầu bằng `0`).
 * @param data Con trỏ tới khối dữ liệu mới.
 * @param len  Số byte của khối dữ liệu mới.
 * @return Giá trị CRC-32 sau khi cập nhật.
 */
uint32_t ds_crc32_update(uint32_t crc, const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif
