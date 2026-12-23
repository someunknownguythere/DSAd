/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/**
 * @file ds_phy.h
 * @brief Giao diện lớp vật lý (PHY) cho giao thức 2 dây Pure Data-Strobe (D/S).
 *
 * Lớp PHY chịu trách nhiệm:
 * - Phát và nhận xung đánh thức (Wake) để đồng bộ phiên mới hoặc hồi phục liên kết.
 * - Mã hóa/giải mã khung thô theo nguyên lý Pure Data-Strobe:
 *   với mỗi bit dữ liệu `b`, nếu `b != d_prev` thì đổi dây D (`d_new = b`),
 *   ngược lại giữ nguyên dây D và đảo trạng thái dây S (`s_new = s_prev ^ 1`).
 *   Nhờ đó luôn có đúng 1 trong 2 dây chuyển trạng thái ở mỗi chu kỳ bit (tự đồng bộ xung nhịp).
 * - Đóng khung bằng SOF `(0,0)` ở đầu khung và Active Push-Pull STOP `(1,1)` ở cuối khung.
 * - Thu thập các chỉ số chất lượng kênh truyền (sai mẫu, xuyên âm, glitch, vi phạm D-S)
 *   phục vụ cơ chế thích ứng tốc độ (Rate Adaptation).
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "ds_hal.h"
#include "ds_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Các chỉ số chất lượng thu nhận ở lớp PHY được thu thập trong một khung.
 *
 * Quy ước A3:
 * - `right_samples`: chỉ đếm các mẫu đúng trên dây đang chuyển trạng thái để phản ánh
 *   chính xác độ sạch của cạnh chuyển mạch.
 * - `wrong_samples`: đếm cả mẫu sai trên dây đang chuyển trạng thái lẫn nhiễu xuyên âm
 *   (crosstalk) trên dây đứng yên.
 */
typedef struct {
    uint32_t wrong_samples;   /* Tổng mẫu sai trên dây đổi trạng thái + xuyên âm (crosstalk) trên dây đứng yên */
    uint32_t right_samples;   /* Quy tắc A3: CHỈ đếm mẫu đúng trên dây đang chuyển trạng thái */
    uint16_t glitch_count;    /* Số lần xảy ra sự kiện lọc nhiễu (Glitch Reject) trong khung */
    uint16_t ds_violations;   /* Số lần cả 2 dây D và S đổi trạng thái đồng thời (vi phạm mã D-S) */
    int64_t  t_frame_end_us;  /* Dấu thời gian (µs) ngay sau khi kết thúc STOP hoặc thoát lỗi */
} ds_phy_rx_metrics_t;

/**
 * @brief Hàm callback được gọi ngay sau khi giải mã xong byte 0 (HDR0)
 *        để xác định tổng chiều dài khung (tính bằng byte) cần thu tiếp.
 */
typedef size_t (*ds_phy_len_cb_t)(uint8_t hdr0_byte, void *ctx);

/**
 * @brief Phát xung đánh thức Wake: kéo `(0,0)` trong `T_wake` (150 µs),
 *        chủ động đẩy trước (Active Pre-charge) về `(1,1)`, nhả bus rồi chờ hết khoảng nghỉ 200 µs.
 *
 * Luôn đảm bảo nhả 2 chân về trạng thái an toàn `INPUT + PULL-UP`.
 */
ds_err_t ds_phy_send_wake(ds_hal_port_t *p);

/**
 * @brief Chờ xung Wake từ trạng thái `RX_IDLE`, chống rung (debounce) mức `(0,0)`
 *        liên tục ít nhất `T_wake_min_valid` (80 µs), sau đó xác nhận bus nhả về `(1,1)`.
 */
ds_err_t ds_phy_wait_wake(ds_hal_port_t *p, uint32_t timeout_ms,
                          int64_t *t_wake_us_out);

/**
 * @brief Kiểm chuẩn trạng thái rỗi (`IDLE_QUALIFY`): yêu cầu bus giữ `(1,1)` liên tục
 *        trong khoảng `T_idle_rearm(rate_id)`.
 *
 * Được gọi sau mọi lỗi PHY/framing trước khi kích hoạt lại bộ dò SOF nhằm tránh
 * bắt nhầm vào giữa một khung đang truyền dở.
 */
ds_err_t ds_phy_idle_qualify(const ds_hal_port_t *p, uint8_t rate_id,
                             uint32_t timeout_us);

/**
 * @brief Mã hóa và phát một khung Data-Strobe thô (SOF + các bit MSB-first + STOP).
 *
 * - Quy tắc A1 (không cộng dồn sai số): tính `t_next = ds_hal_get_cycles() + hold_cycles`
 *   ngay sau mỗi lần ghi cạnh thay vì cộng dồn vào mốc cũ.
 * - Quy tắc B4: phía Tx KHÔNG bọc khung trong critical section (tránh khóa ngắt lâu).
 * - STOP sử dụng chế độ Active Push-Pull pre-charge `(1,1)` trong `1 * T_hold` trước khi
 *   nhả chân về trạng thái an toàn `INPUT + PULL-UP`.
 */
ds_err_t ds_phy_send_raw(ds_hal_port_t *p, const uint8_t *buf, size_t len,
                         uint8_t rate_id, int64_t *t_end_us_out);

/**
 * @brief Dò SOF `(0,0)` và giải mã một khung Data-Strobe thô bằng lấy mẫu biểu quyết đa số.
 *
 * - Quy tắc B4: bọc toàn bộ phần thu khung trong critical section và luôn giải phóng qua
 *   điểm thoát duy nhất (`goto cleanup:`).
 * - Quy tắc A2 (tách Wake khỏi SOF): nếu `(0,0)` giữ liên tục `>= T_wake_min_valid` (80 µs)
 *   trước khi có cạnh bit 0 -> thoát critical section, chờ nhả về `(1,1)` và trả về
 *   `DS_ERR_WAKE_DETECTED` (không bị tính là `DS_VIOLATION`).
 * - Quy tắc A3: `right_samples` chỉ đếm trên dây đổi trạng thái; `wrong_samples` đếm cả 2 dây.
 */
ds_err_t ds_phy_recv_raw(ds_hal_port_t *p, uint8_t *buf, size_t max_len,
                         size_t fixed_len, ds_phy_len_cb_t len_cb, void *cb_ctx,
                         uint8_t rate_id, uint32_t sof_timeout_us,
                         size_t *out_len, ds_phy_rx_metrics_t *metrics);

#ifdef __cplusplus
}
#endif
