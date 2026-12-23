/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/**
 * @file ds_rx.h
 * @brief Giao diện công khai của trình điều khiển bên nhận (Rx Driver).
 *
 * Vai trò trong kiến trúc 4 tầng:
 * - Thuộc Tầng 4 (Giao thức phiên & API công khai).
 * - Quản lý máy trạng thái bên nhận cho từng thực thể độc lập (`ds_rx_handle_t`), bao gồm:
 *   chờ xung Wake, đồng bộ phiên CTRL_SYNC, nhận dữ liệu, gửi ACK kèm chất lượng kênh (`CH_QUALITY`),
 *   xử lý cửa sổ thử nghiệm chuyển tốc độ (TRIAL), tự động hạ về RATE 0 và giai đoạn EOF_LINGER.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ds_diag.h"
#include "ds_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Con trỏ mờ (opaque handle) đại diện cho một thực thể Rx độc lập. */
typedef struct ds_rx_ctx_s *ds_rx_handle_t;

/**
 * @brief Cấu trúc cấu hình dùng để khởi tạo một thực thể Rx.
 */
typedef struct {
    int      pin_d;            /**< Chân GPIO cho dây Data (D), do ứng dụng chỉ định. */
    int      pin_s;            /**< Chân GPIO cho dây Strobe (S), do ứng dụng chỉ định. */
    uint8_t  fixed_rate_mode;  /**< 0 = tự động theo tốc độ Tx đề nghị, 1 = khóa cứng tại `fixed_rate_id`. */
    uint8_t  fixed_rate_id;    /**< Mức tốc độ cố định (0..11) khi `fixed_rate_mode == 1`. */
    bool     enable_trace;     /**< `true` để bật bộ đệm vòng ghi vết chẩn đoán trong RAM. */
    /**
     * Callback tùy chọn được gọi ngay khi nhận khung CTRL_SYNC bắt đầu một phiên mới.
     */
    void   (*on_session_start_cb)(uint8_t session_id, uint8_t pattern_id,
                                  uint32_t total_bytes, void *user_ctx);
    /**
     * Callback tùy chọn được gọi đúng một lần cho mỗi khối payload duy nhất đúng thứ tự.
     * Trả về `true` nếu ứng dụng xử lý thành công, `false` nếu lỗi (ví dụ tràn bộ đệm).
     */
    bool   (*on_payload_cb)(uint32_t offset, const uint8_t *src, size_t len,
                            void *user_ctx);
    void    *user_ctx;         /**< Con trỏ ngữ cảnh người dùng truyền lại vào các callback. */
} ds_rx_config_t;

/**
 * @brief Macro khởi tạo giá trị mặc định cho `ds_rx_config_t` với cặp chân `(pd, ps)`.
 * Mặc định: chế độ thích nghi tự động, bật trace RAM, không gắn callback.
 */
#define DS_RX_CONFIG_DEFAULT(pd, ps) { \
    .pin_d = (pd), .pin_s = (ps), \
    .fixed_rate_mode = 0U, .fixed_rate_id = 0U, \
    .enable_trace = true, .on_session_start_cb = NULL, \
    .on_payload_cb = NULL, .user_ctx = NULL \
}

/**
 * @brief Khởi tạo một thực thể Rx và cấu hình cặp chân GPIO ở trạng thái an toàn INPUT + PULL-UP.
 *
 * @param cfg        Con trỏ tới cấu hình Rx (không được NULL).
 * @param out_handle Con trỏ nhận handle Rx sau khi khởi tạo thành công (không được NULL).
 * @return `DS_OK` nếu thành công; `DS_ERR_ARG`, `DS_ERR_UNSAFE_PIN`, hoặc `DS_ERR_NO_MEM` nếu lỗi.
 */
ds_err_t ds_rx_init(const ds_rx_config_t *cfg, ds_rx_handle_t *out_handle);

/**
 * @brief Giải phóng thực thể Rx, gỡ ngắt Wake (nếu có) và trả chân GPIO về INPUT + PULL-UP.
 *
 * @param handle Handle Rx cần hủy.
 * @return `DS_OK` nếu thành công, `DS_ERR_ARG` nếu `handle == NULL`.
 */
ds_err_t ds_rx_deinit(ds_rx_handle_t handle);

/**
 * @brief Chờ xung Wake + khung CTRL_SYNC và thu nhận trọn vẹn một phiên dữ liệu.
 *
 * @param handle       Handle Rx hợp lệ.
 * @param wait_wake_ms Thời gian chờ tối đa (ms) ở trạng thái `RX_STATE_IDLE` để phát hiện xung Wake hợp lệ.
 * @param out_stats    Con trỏ nhận bảng thống kê phiên nhận (có thể NULL).
 * @return `DS_OK` khi nhận xong phiên; `DS_ERR_TIMEOUT_WAKE` nếu không có xung Wake;
 *         `DS_ERR_TIMEOUT_SESSION` hoặc mã lỗi `ds_err_t` khác khi phiên bị gián đoạn.
 */
ds_err_t ds_rx_receive_session(ds_rx_handle_t handle, uint32_t wait_wake_ms,
                               ds_rx_stats_t *out_stats);

/**
 * @brief Truy cập chỉ-đọc vào bộ đệm vòng chẩn đoán (trace buffer) trong RAM thuộc handle Rx này.
 *
 * @param handle Handle Rx hợp lệ.
 * @return Con trỏ `const ds_trace_buf_t *`, hoặc `NULL` nếu `handle == NULL`.
 */
const ds_trace_buf_t *ds_rx_get_trace(ds_rx_handle_t handle);

#ifdef __cplusplus
}
#endif
