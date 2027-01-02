/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/**
 * @file ds_frame.h
 * @brief Định dạng bit-level và API đóng gói/giải mã khung DATA, CTRL và ACK của giao thức `ds_proto`.
 *
 * Vai trò trong kiến trúc 4 tầng:
 * - Thuộc Tầng 3 (Đóng gói khung — Framing Layer), nằm giữa Tầng 2 (PHY) và Tầng 4 (Tx/Rx FSM).
 * - Quy định cấu trúc từng bit của các byte tiêu đề `HDR0`, `HDR1`, `ACTRL`, `CH_QUALITY` (quy tắc A3/C4),
 *   cũng như các bản tin điều khiển phiên `CTRL_SYNC` (8 byte) và `CTRL_STATS` (9 byte).
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ds_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Bố cục bit của HDR0: bit[7] = SEQ (0/1), bit[6:0] = LEN (độ dài payload 0..127 byte) */
#define DS_HDR0_SEQ_MASK         0x80U
#define DS_HDR0_SEQ_SHIFT        7U
#define DS_HDR0_LEN_MASK         0x7FU

/* Bố cục bit của HDR1: bit[7:6] = TYPE, bit[5] = RETRY, bit[4] = RSVD (luôn = 0), bit[3:0] = RATE_ID (0..13) */
#define DS_HDR1_TYPE_MASK        0xC0U
#define DS_HDR1_TYPE_SHIFT       6U
#define DS_HDR1_RETRY_MASK       0x20U
#define DS_HDR1_RETRY_SHIFT      5U
#define DS_HDR1_RSVD_MASK        0x10U
#define DS_HDR1_RATE_MASK        0x0FU

/* Bố cục bit của ACTRL (byte 0 của ACK): bit[7:6] = ATYPE, bit[5] = ACK_SEQ, bit[4] = DUP_FLAG, bit[3:0] = CUR_RATE_ECHO */
#define DS_ACTRL_ATYPE_MASK      0xC0U
#define DS_ACTRL_ATYPE_SHIFT     6U
#define DS_ACTRL_SEQ_MASK        0x20U
#define DS_ACTRL_SEQ_SHIFT       5U
#define DS_ACTRL_DUP_MASK        0x10U
#define DS_ACTRL_DUP_SHIFT       4U
#define DS_ACTRL_RATE_MASK       0x0FU

/* Bố cục bit của CH_QUALITY (byte 1 của ACK): bit[7] = GLITCH_WARN (C4), bit[6:0] = ERR_RATIO_PCT (0..100, A3) */
#define DS_CHQ_GLITCH_WARN_MASK  0x80U
#define DS_CHQ_ERR_RATIO_MASK    0x7FU

/* Độ dài payload cố định cho hai khung điều khiển CTRL_SYNC và CTRL_STATS */
#define DS_CTRL_SYNC_LEN         8U
#define DS_CTRL_STATS_LEN        9U

/** Loại khung DATA/CTRL (mã hóa trong `HDR1[7:6]`). */
typedef enum {
    DS_TYPE_DATA     = 0U, /**< Khung mang dữ liệu payload thông thường. */
    DS_TYPE_DATA_EOF = 1U, /**< Khung dữ liệu cuối cùng của phiên (End-Of-Frame/Session). */
    DS_TYPE_CTRL     = 2U, /**< Khung điều khiển phiên (payload[0] chứa `ds_ctrl_op_t`). */
} ds_frame_type_t;

/** Loại khung phản hồi ACK (mã hóa trong `ACTRL[7:6]`). */
typedef enum {
    DS_ATYPE_ACK      = 0U, /**< Xác nhận khung DATA hoặc DATA_EOF. */
    DS_ATYPE_DONE     = 1U, /**< Báo phiên đã hoàn tất khi Rx nhận CTRL_SYNC trễ trùng `last_session_id`. */
    DS_ATYPE_CTRL_ACK = 2U, /**< Xác nhận khung điều khiển CTRL_SYNC (CTRL_STATS gửi 1 chiều không cần ACK). */
} ds_ack_type_t;

/** Mã lệnh điều khiển (`payload[0]` khi `HDR1.TYPE == DS_TYPE_CTRL`). */
typedef enum {
    DS_CTRL_SYNC  = 0x01U, /**< Khởi tạo phiên mới: truyền `session_id`, `pattern_id`, `tx_seq`, `total_bytes`. */
    DS_CTRL_STATS = 0x03U, /**< Tổng kết cuối phiên: truyền `total_tx_frames` và `global_crc32` để Rx đối chiếu. */
} ds_ctrl_op_t;

/** Cấu trúc biểu diễn một khung DATA hoặc CTRL sau khi giải mã hoặc chuẩn bị đóng gói. */
typedef struct {
    uint8_t seq;      /**< `HDR0[7]`: số thứ tự xoay vòng 1-bit (0 hoặc 1) cho Stop-and-Wait ARQ. */
    uint8_t len;      /**< `HDR0[6:0]`: độ dài payload (0..127 byte). */
    uint8_t type;     /**< `HDR1[7:6]`: loại khung (`ds_frame_type_t`). */
    uint8_t retry;    /**< `HDR1[5]`: cờ đánh dấu khung đang được truyền lại (0 hoặc 1). */
    uint8_t rate_id;  /**< `HDR1[3:0]`: tốc độ Tx đề nghị/yêu cầu cho bước tiếp theo (`R_new`, 0..13). */
    uint8_t payload[DS_MAX_PAYLOAD_LEN]; /**< Dữ liệu payload của khung. */
} ds_data_frame_t;

/** Cấu trúc biểu diễn một khung phản hồi ACK 3 byte. */
typedef struct {
    uint8_t atype;          /**< `ACTRL[7:6]`: loại ACK (`ds_ack_type_t`). */
    uint8_t ack_seq;        /**< `ACTRL[5]`: số thứ tự khung đang được xác nhận (0 hoặc 1). */
    uint8_t dup_flag;       /**< `ACTRL[4]`: 1 nếu Rx nhận khung trùng lặp (DUP) và bỏ qua payload. */
    uint8_t cur_rate_echo;  /**< `ACTRL[3:0]`: phản hồi mức tốc độ Rx đang dùng/cam kết (0..13). */
    uint8_t glitch_warn;    /**< `CH_QUALITY[7]`: 1 khi số glitch trong khung >= `DS_GLITCH_WARN_THRESH` (2). */
    uint8_t err_ratio_pct;  /**< `CH_QUALITY[6:0]`: tỷ lệ mẫu bỏ phiếu sai (0..100%) đo bởi PHY Rx. */
} ds_ack_frame_t;

/** Các trường nội dung của bản tin điều khiển `CTRL_SYNC` (opcode `0x01`, cố định 8 byte). */
typedef struct {
    uint8_t  session_id;  /**< Mã định danh phiên truyền (0..255). */
    uint8_t  pattern_id;  /**< Mã mẫu dữ liệu (phục vụ kiểm thử/benchmark). */
    uint8_t  tx_seq;      /**< Bit `seq` khởi đầu (0 hoặc 1) cho gói DATA đầu tiên của phiên. */
    uint32_t total_bytes; /**< Tổng số byte payload dự kiến truyền trong phiên (little-endian). */
} ds_ctrl_sync_t;

/** Các trường nội dung của bản tin điều khiển `CTRL_STATS` (opcode `0x03`, cố định 9 byte). */
typedef struct {
    uint32_t total_tx_frames; /**< Tổng số khung Tx đã phát trong phiên (little-endian). */
    uint32_t global_crc32;    /**< Mã CRC-32 tích lũy trên toàn bộ payload đã gửi (little-endian). */
} ds_ctrl_stats_t;

/**
 * @brief Đóng gói khung DATA/CTRL gồm `HDR0`, `HDR1`, `payload` và mã `CRC-16` (big-endian).
 *
 * @param f   Con trỏ tới cấu trúc khung nguồn.
 * @param out Mảng đích chứa chuỗi byte thô (tối thiểu `DS_MAX_DATA_BYTES` byte).
 * @return Tổng số byte của khung (`2 + len + 2`), hoặc `0` nếu tham số không hợp lệ.
 */
size_t ds_frame_pack_data(const ds_data_frame_t *f, uint8_t out[DS_MAX_DATA_BYTES]);

/**
 * @brief Kiểm tra độ dài, CRC-16, tính hợp lệ tiêu đề và giải mã khung DATA/CTRL.
 *
 * @param raw        Mảng byte thô nhận từ PHY.
 * @param raw_len    Độ dài thực tế của `raw`.
 * @param rx_rate_id Mức tốc độ đang nhận `R_old`, dùng để kiểm tra ràng buộc `len <= max_payload(R_old)`.
 * @param out        Cấu trúc nhận kết quả giải mã.
 * @return `DS_OK` nếu hợp lệ; `DS_ERR_ARG`, `DS_ERR_BAD_LEN`, hoặc `DS_ERR_BAD_CRC` nếu lỗi.
 */
ds_err_t ds_frame_unpack_data(const uint8_t *raw, size_t raw_len,
                              uint8_t rx_rate_id, ds_data_frame_t *out);

/**
 * @brief Đóng gói khung ACK cố định 3 byte: `ACTRL`, `CH_QUALITY` và `CRC-8-AUTOSAR`.
 *
 * @param f   Con trỏ tới cấu trúc ACK nguồn.
 * @param out Mảng đích 3 byte.
 * @return `DS_ACK_BYTES` (3) nếu thành công, hoặc `0` nếu con trỏ NULL / trường vượt miền.
 */
size_t ds_frame_pack_ack(const ds_ack_frame_t *f, uint8_t out[DS_ACK_BYTES]);

/**
 * @brief Kiểm tra CRC-8, tính hợp lệ trường echo và giải mã khung ACK 3 byte.
 *
 * @param raw     Mảng byte thô nhận từ PHY.
 * @param raw_len Độ dài của `raw` (bắt buộc bằng `DS_ACK_BYTES`).
 * @param out     Cấu trúc nhận kết quả giải mã.
 * @return `DS_OK` nếu hợp lệ; `DS_ERR_ARG`, `DS_ERR_BAD_LEN`, `DS_ERR_BAD_CRC`, hoặc `DS_ERR_BAD_ECHO`.
 */
ds_err_t ds_frame_unpack_ack(const uint8_t *raw, size_t raw_len,
                             ds_ack_frame_t *out);

/**
 * @brief Tính byte chất lượng kênh `CH_QUALITY` từ các bộ đếm mẫu PHY (quy tắc A3, C4).
 *
 * - Bit[7] (`GLITCH_WARN`) = `1` khi `glitch_count >= DS_GLITCH_WARN_THRESH` (2).
 * - Bit[6:0] (`ERR_RATIO_PCT`) = `min(100, (wrong_samples * 100) / right_samples)`
 *   (hoặc `100` nếu `right_samples == 0 && wrong_samples > 0`).
 *
 * @param wrong_samples Tổng số mẫu bỏ phiếu sai lệch trong khung.
 * @param right_samples Tổng số mẫu bỏ phiếu đúng trong khung.
 * @param glitch_count  Tổng số xung nhiễu glitch đo được trong khung.
 * @return Byte `CH_QUALITY` đã đóng gói.
 */
uint8_t ds_frame_calc_ch_quality(uint32_t wrong_samples,
                                 uint32_t right_samples,
                                 uint16_t glitch_count);

/**
 * @brief Callback báo độ dài khung cho lớp PHY ngay sau khi PHY giải mã xong byte đầu tiên `HDR0`.
 *
 * @param hdr0_byte Byte `HDR0` vừa nhận được.
 * @param ctx       Con trỏ tới `const uint8_t *rx_rate_id` (mặc định `DS_BASE_RATE_ID` nếu NULL).
 * @return Tổng số byte kỳ vọng của khung (`4 + LEN`), hoặc `0` nếu `LEN` vượt trần hợp lệ.
 */
size_t ds_frame_expected_len_cb(uint8_t hdr0_byte, void *ctx);

/** Tuần tự hóa bản tin `CTRL_SYNC` (8 byte, trường `total_bytes` dạng little-endian). */
size_t ds_frame_pack_ctrl_sync(const ds_ctrl_sync_t *s, uint8_t out[DS_CTRL_SYNC_LEN]);

/** Giải tuần tự bản tin `CTRL_SYNC` (8 byte) từ payload của khung CTRL. */
ds_err_t ds_frame_unpack_ctrl_sync(const uint8_t *payload, size_t len,
                                   ds_ctrl_sync_t *out);

/** Tuần tự hóa bản tin `CTRL_STATS` (9 byte, hai trường uint32 dạng little-endian). */
size_t ds_frame_pack_ctrl_stats(const ds_ctrl_stats_t *s, uint8_t out[DS_CTRL_STATS_LEN]);

/** Giải tuần tự bản tin `CTRL_STATS` (9 byte) từ payload của khung CTRL. */
ds_err_t ds_frame_unpack_ctrl_stats(const uint8_t *payload, size_t len,
                                    ds_ctrl_stats_t *out);

#ifdef __cplusplus
}
#endif
