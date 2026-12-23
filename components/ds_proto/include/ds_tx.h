/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/**
 * @file ds_tx.h
 * @brief Giao diện công khai của trình điều khiển bên gửi (Tx Driver).
 *
 * Vai trò trong kiến trúc 4 tầng:
 * - Thuộc Tầng 4 (Giao thức phiên & API công khai).
 * - Cung cấp API quản lý vòng đời phiên truyền dữ liệu độc lập theo từng handle (`ds_tx_handle_t`),
 *   không dùng biến toàn cục nên có thể chạy song song nhiều instance (ví dụ Tx và Rx trên 2 lõi CPU).
 * - Tích hợp máy trạng thái Stop-and-Wait ARQ, tự động điều chỉnh tốc độ (Adaptive Rate)
 *   và khôi phục liên kết về RATE 0.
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

/** Con trỏ mờ (opaque handle) đại diện cho một thực thể Tx độc lập. */
typedef struct ds_tx_ctx_s *ds_tx_handle_t;

/**
 * @brief Cấu trúc cấu hình dùng để khởi tạo một thực thể Tx.
 */
typedef struct {
    int      pin_d;            /**< Chân GPIO cho dây Data (D), do ứng dụng chỉ định. */
    int      pin_s;            /**< Chân GPIO cho dây Strobe (S), do ứng dụng chỉ định. */
    uint8_t  fixed_rate_mode;  /**< 0 = tự động thích nghi tốc độ, 1 = khóa cứng tại `fixed_rate_id`. */
    uint8_t  fixed_rate_id;    /**< Mức tốc độ cố định (0..11) khi `fixed_rate_mode == 1`. */
    uint8_t  max_rate_id;      /**< Trần tốc độ tối đa (0..11), sẽ bị giới hạn thêm bởi phần cứng HAL. */
    bool     enable_trace;     /**< `true` để bật bộ đệm vòng ghi vết chẩn đoán trong RAM. */
    /**
     * Callback tùy chọn cung cấp payload theo offset byte tuyệt đối (dùng với `ds_tx_send_stream()`).
     * Đặt `NULL` khi chỉ dùng `ds_tx_send_buf()`.
     */
    void   (*fill_payload_cb)(uint32_t offset, uint8_t *dst, size_t len, void *user_ctx);
    void    *user_ctx;         /**< Con trỏ ngữ cảnh người dùng truyền lại vào `fill_payload_cb`. */
} ds_tx_config_t;

/**
 * @brief Macro khởi tạo giá trị mặc định cho `ds_tx_config_t` với cặp chân `(pd, ps)`.
 * Mặc định: chế độ thích nghi tự động, trần tối đa `DS_RATE_COUNT - 1`, bật trace RAM.
 */
#define DS_TX_CONFIG_DEFAULT(pd, ps) { \
    .pin_d = (pd), .pin_s = (ps), \
    .fixed_rate_mode = 0U, .fixed_rate_id = 0U, \
    .max_rate_id = (DS_RATE_COUNT - 1U), \
    .enable_trace = true, .fill_payload_cb = NULL, .user_ctx = NULL \
}

/**
 * @brief Khởi tạo một thực thể Tx và đưa cặp chân GPIO về trạng thái an toàn INPUT + PULL-UP.
 *
 * @param cfg        Con trỏ tới cấu hình Tx (không được NULL).
 * @param out_handle Con trỏ nhận handle Tx sau khi khởi tạo thành công (không được NULL).
 * @return `DS_OK` nếu thành công; `DS_ERR_ARG`, `DS_ERR_UNSAFE_PIN`, hoặc `DS_ERR_NO_MEM` nếu lỗi.
 */
ds_err_t ds_tx_init(const ds_tx_config_t *cfg, ds_tx_handle_t *out_handle);

/**
 * @brief Giải phóng thực thể Tx và trả cặp chân GPIO về trạng thái an toàn INPUT + PULL-UP.
 *
 * @param handle Handle Tx cần hủy.
 * @return `DS_OK` nếu thành công, `DS_ERR_ARG` nếu `handle == NULL`.
 */
ds_err_t ds_tx_deinit(ds_tx_handle_t handle);

/**
 * @brief Cập nhật chế độ tốc độ và trần tốc độ giữa các phiên mà không cần khởi tạo lại chân GPIO.
 *
 * @param handle          Handle Tx hợp lệ.
 * @param fixed_rate_mode 0 = tự động thích nghi, 1 = khóa tốc độ cố định.
 * @param fixed_rate_id   Mức tốc độ khóa cứng (0..11) khi `fixed_rate_mode == 1`.
 * @param max_rate_id     Trần tốc độ tối đa (0..11), tự động kẹp theo khả năng phần cứng HAL.
 * @return `DS_OK` nếu thành công, `DS_ERR_ARG` nếu tham số không hợp lệ.
 */
ds_err_t ds_tx_set_rate_cfg(ds_tx_handle_t handle, uint8_t fixed_rate_mode,
                            uint8_t fixed_rate_id, uint8_t max_rate_id);

/**
 * @brief Truyền một luồng dữ liệu có tổng kích thước `total_bytes` bằng cách gọi `fill_payload_cb`.
 *
 * Thực hiện trọn vẹn chu trình: phát Wake -> CTRL_SYNC -> truyền các khung DATA/DATA_EOF -> CTRL_STATS.
 *
 * @param handle      Handle Tx hợp lệ (phải đã cấu hình `fill_payload_cb` khi `total_bytes > 0`).
 * @param session_id  Mã định danh phiên (0..255) gửi trong CTRL_SYNC.
 * @param pattern_id  Mã mẫu dữ liệu (0..255) gửi trong CTRL_SYNC.
 * @param total_bytes Tổng số byte cần truyền trong phiên.
 * @param out_stats   Con trỏ nhận thống kê phiên truyền (có thể NULL).
 * @return `DS_OK` nếu hoàn tất phiên; mã lỗi `ds_err_t` (ví dụ `DS_ERR_LINK_LOST`) nếu thất bại.
 */
ds_err_t ds_tx_send_stream(ds_tx_handle_t handle, uint8_t session_id,
                           uint8_t pattern_id, uint32_t total_bytes,
                           ds_tx_stats_t *out_stats);

/**
 * @brief Truyền một vùng đệm byte liên tục do người gọi cung cấp.
 *
 * @param handle     Handle Tx hợp lệ.
 * @param session_id Mã định danh phiên gửi trong CTRL_SYNC.
 * @param buf        Con trỏ tới dữ liệu nguồn (chỉ được NULL khi `len == 0`).
 * @param len        Độ dài dữ liệu tính theo byte.
 * @param out_stats  Con trỏ nhận thống kê phiên truyền (có thể NULL).
 * @return `DS_OK` nếu thành công; mã lỗi `ds_err_t` nếu thất bại.
 */
ds_err_t ds_tx_send_buf(ds_tx_handle_t handle, uint8_t session_id,
                        const uint8_t *buf, size_t len,
                        ds_tx_stats_t *out_stats);

/**
 * @brief Truy cập chỉ-đọc vào bộ đệm vòng chẩn đoán (trace buffer) trong RAM thuộc handle Tx này.
 *
 * @param handle Handle Tx hợp lệ.
 * @return Con trỏ `const ds_trace_buf_t *`, hoặc `NULL` nếu `handle == NULL`.
 */
const ds_trace_buf_t *ds_tx_get_trace(ds_tx_handle_t handle);

#ifdef __cplusplus
}
#endif
