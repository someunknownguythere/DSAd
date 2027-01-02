/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/**
 * @file ds_diag.h
 * @brief Hệ thống ghi vết chẩn đoán trong RAM (ring buffer) và định dạng chuỗi thống kê.
 *
 * Vai trò trong kiến trúc 4 tầng:
 * - Thuộc Tầng 3 (Tiện ích giao thức & Chẩn đoán), hỗ trợ trực tiếp cho Tầng 4 (Tx/Rx FSM)
 *   và tầng ứng dụng khi cần phân tích sự cố thời gian thực.
 * - Thiết kế không thực hiện bất kỳ thao tác I/O (`printf`/UART) nào trên đường nóng (hot path):
 *   mọi sự kiện được ghi trực tiếp vào bộ đệm vòng 256 phần tử trong RAM (256 * 12B = 3 KB)
 *   rồi mới định dạng ra chuỗi bằng `snprintf` sau khi phiên kết thúc.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ds_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Số sự kiện trace tối đa lưu giữ trên mỗi handle (256 * 12 byte = 3 KB RAM). */
#define DS_TRACE_CAPACITY 256U

/**
 * @brief Danh mục mã sự kiện chẩn đoán được ghi nhận bởi Tx/Rx FSM.
 */
typedef enum {
    DS_EV_NONE = 0,          /**< Không có sự kiện (giá trị khởi tạo). */
    DS_EV_TX_WAKE,           /**< Tx vừa phát xung Wake (0,0). */
    DS_EV_TX_SYNC,           /**< Tx gửi/đồng bộ khung CTRL_SYNC. */
    DS_EV_TX_SEND,           /**< Tx bắt đầu phát một khung DATA / DATA_EOF. */
    DS_EV_TX_ACK_OK,         /**< Tx nhận được khung ACK hợp lệ và khớp echo. */
    DS_EV_TX_ACK_ERR,        /**< Tx nhận ACK bị lỗi (timeout, CRC, echo không khớp). */
    DS_EV_TX_RETRY,          /**< Tx chuẩn bị truyền lại khung sau khoảng chờ backoff. */
    DS_EV_TX_RECOVER,        /**< Tx hạ về RATE 0 để khôi phục liên kết. */
    DS_EV_TX_STATS,          /**< Tx gửi khung tổng kết CTRL_STATS cuối phiên. */
    DS_EV_TX_DONE,           /**< Tx hoàn tất phiên truyền. */
    DS_EV_RX_WAKE,           /**< Rx phát hiện xung Wake hợp lệ (>= 80 us). */
    DS_EV_RX_FALSE_WAKE,     /**< Hết thời gian chờ CTRL_SYNC (100 ms) sau xung Wake hợp lệ. */
    DS_EV_RX_SYNC,           /**< Rx nhận thành công khung CTRL_SYNC. */
    DS_EV_RX_DATA_OK,        /**< Rx nhận khung DATA/DATA_EOF hợp lệ. */
    DS_EV_RX_ACK_TX,         /**< Rx đã phát khung ACK phản hồi. */
    DS_EV_RX_DEADLINE_MISS,  /**< Rx trễ hạn `T_rx_ack_deadline`, hủy gửi ACK. */
    DS_EV_RX_TRIAL_START,    /**< Rx bắt đầu cửa sổ thử nghiệm chuyển sang tốc độ mới `R_new`. */
    DS_EV_RX_TRIAL_COMMIT,   /**< Rx chốt chuyển sang tốc độ mới `R_new` thành công. */
    DS_EV_RX_TRIAL_REVERT,   /**< Rx hoàn tác từ `R_new` về `R_old` do hết hạn TRIAL hoặc lỗi. */
    DS_EV_RX_BASE_FALLBACK,  /**< Rx tự động hạ về tốc độ cơ sở RATE 0 do mất tín hiệu. */
    DS_EV_RX_STATS,          /**< Rx nhận thành công khung CTRL_STATS từ Tx. */
    DS_EV_RX_DONE,           /**< Rx kết thúc phiên nhận. */
    DS_EV_WAKE_DET,          /**< Phát hiện xung Wake xen ngang khi đang chờ SOF (A2). */
    DS_EV_ERR,               /**< Sự kiện lỗi chung (xem trường `seq_err` để biết `ds_err_t`). */
} ds_trace_ev_t;

/**
 * @brief Một bản ghi sự kiện trace kích thước gọn đúng 12 byte trong bộ đệm vòng.
 */
typedef struct {
    uint32_t t_rel_us;  /**< Mốc thời gian tương đối so với `t_origin_us` (microsecond). */
    uint8_t  ev;        /**< Mã sự kiện thuộc `ds_trace_ev_t`. */
    uint8_t  rate_id;   /**< Mức tốc độ đang hoạt động `RATE_ID` (0..13). */
    uint8_t  seq_err;   /**< Đóng gói bit: bit[7] = `seq` (0/1), bit[6:0] = mã lỗi `ds_err_t`. */
    uint8_t  quality;   /**< Giá trị chất lượng kênh (`ERR_RATIO_PCT`) hoặc số glitch. */
    uint32_t info;      /**< Thông tin phụ tùy sự kiện (độ dài, số mẫu sai, offset byte,...). */
} ds_trace_event_t;

/**
 * @brief Bộ đệm vòng (circular ring buffer) lưu vết sự kiện trong RAM cho mỗi handle.
 *
 * Bất biến (invariants):
 * - `0 <= head < DS_TRACE_CAPACITY` (chỉ số slot sẽ ghi tiếp theo).
 * - `0 <= count <= DS_TRACE_CAPACITY` (số phần tử hợp lệ hiện có).
 * - Khi bộ đệm đầy (`count == DS_TRACE_CAPACITY`), slot cũ nhất nằm tại vị trí `head`
 *   và các sự kiện mới sẽ ghi đè tuần hoàn theo modulo `DS_TRACE_CAPACITY`.
 */
typedef struct {
    ds_trace_event_t events[DS_TRACE_CAPACITY]; /**< Mảng lưu cố định 256 bản ghi sự kiện. */
    uint32_t         head;        /**< Vị trí ghi tiếp theo (0..DS_TRACE_CAPACITY-1). */
    uint32_t         count;       /**< Số bản ghi hợp lệ đang lưu (tối đa `DS_TRACE_CAPACITY`). */
    uint32_t         total_ev;    /**< Tổng số sự kiện đã ghi từ lần reset gần nhất (có thể > 256). */
    int64_t          t_origin_us; /**< Mốc thời gian gốc (us) dùng để tính `t_rel_us`. */
    bool             enabled;     /**< Cờ bật/tắt ghi vết; khi `false`, `ds_diag_log()` bỏ qua ngay. */
} ds_trace_buf_t;

/**
 * @brief Khởi tạo bộ đệm vòng trace (xóa trắng toàn bộ struct).
 *
 * @param buf         Con trỏ tới bộ đệm trace.
 * @param enabled     `true` để cho phép ghi log, `false` để tắt.
 * @param t_origin_us Mốc thời gian gốc tính bằng microsecond.
 */
void ds_diag_init(ds_trace_buf_t *buf, bool enabled, int64_t t_origin_us);

/**
 * @brief Xóa các chỉ số của bộ đệm vòng và đặt lại mốc thời gian gốc (giữ nguyên cờ `enabled`).
 *
 * @param buf         Con trỏ tới bộ đệm trace.
 * @param t_origin_us Mốc thời gian gốc mới (us).
 */
void ds_diag_reset(ds_trace_buf_t *buf, int64_t t_origin_us);

/**
 * @brief Ghi thêm một bản ghi sự kiện vào bộ đệm vòng trong RAM (an toàn trên hot-path, không I/O).
 *
 * @param buf     Con trỏ tới bộ đệm trace (bỏ qua nếu NULL hoặc `!buf->enabled`).
 * @param now_us  Thời điểm hiện tại (us) từ `ds_hal_time_us()`.
 * @param ev      Mã sự kiện (`ds_trace_ev_t`).
 * @param rate_id Mức tốc độ đang hoạt động (0..13).
 * @param seq     Số thứ tự khung (0 hoặc 1), lưu vào bit 7 của `seq_err`.
 * @param err     Mã lỗi (`ds_err_t`), lưu vào bit 6..0 của `seq_err`.
 * @param quality Chỉ số chất lượng kênh hoặc số glitch.
 * @param info    Dữ liệu ngữ cảnh 32-bit bổ sung.
 */
void ds_diag_log(ds_trace_buf_t *buf, int64_t now_us, uint8_t ev,
                 uint8_t rate_id, uint8_t seq, ds_err_t err,
                 uint8_t quality, uint32_t info);

/**
 * @brief Sao chép các sự kiện đang lưu theo thứ tự từ cũ nhất đến mới nhất vào mảng người gọi.
 *
 * Nếu `max_items < buf->count`, hàm sao chép `max_items` sự kiện gần nhất.
 *
 * @param buf       Bộ đệm trace nguồn.
 * @param out       Mảng đích nhận các bản ghi `ds_trace_event_t`.
 * @param max_items Số phần tử tối đa của mảng `out`.
 * @return Số lượng bản ghi đã sao chép.
 */
size_t ds_diag_snapshot(const ds_trace_buf_t *buf, ds_trace_event_t *out,
                        size_t max_items);

/** Trả về tên chuỗi tĩnh mô tả mã lỗi `ds_err_t`. */
const char *ds_diag_err_name(ds_err_t err);

/** Trả về tên chuỗi tĩnh mô tả mã sự kiện `ds_trace_ev_t`. */
const char *ds_diag_ev_name(uint8_t ev);

/** Trả về tên chuỗi tĩnh mô tả trạng thái `ds_tx_state_t`. */
const char *ds_diag_tx_state_name(uint8_t state);

/** Trả về tên chuỗi tĩnh mô tả trạng thái `ds_rx_state_t`. */
const char *ds_diag_rx_state_name(uint8_t state);

/**
 * @brief Định dạng một bản ghi `ds_trace_event_t` thành chuỗi văn bản bằng `snprintf` (không gọi `printf`).
 *
 * @param e        Con trỏ tới bản ghi sự kiện.
 * @param dst      Vùng đệm đích chứa chuỗi kết quả.
 * @param dst_size Kích thước vùng đệm đích (byte).
 * @return Giá trị trả về của `snprintf` (số ký tự cần thiết không tính NUL), hoặc 0 nếu tham số lỗi.
 */
int ds_diag_format_event(const ds_trace_event_t *e, char *dst, size_t dst_size);

/**
 * @brief Định dạng tối đa `max_events` sự kiện gần nhất (`0` = toàn bộ) theo thứ tự cũ -> mới vào `dst`.
 *
 * @param buf        Bộ đệm trace nguồn.
 * @param dst        Vùng đệm chuỗi đích.
 * @param dst_size   Kích thước vùng đệm đích (byte).
 * @param max_events Số sự kiện tối đa cần xuất (0 = xuất tất cả sự kiện hiện có).
 * @return Số byte thực tế đã ghi vào `dst` (không tính ký tự kết thúc NUL).
 */
size_t ds_diag_format_trace(const ds_trace_buf_t *buf, char *dst,
                            size_t dst_size, size_t max_events);

/**
 * @brief Định dạng bảng thống kê Tx (`ds_tx_stats_t`) thành một dòng tóm tắt bằng `snprintf`.
 *
 * @param st       Con trỏ tới thống kê Tx.
 * @param dst      Vùng đệm chuỗi đích.
 * @param dst_size Kích thước vùng đệm đích (byte).
 * @return Giá trị trả về của `snprintf`, hoặc 0 nếu tham số không hợp lệ.
 */
int ds_diag_format_tx_stats(const ds_tx_stats_t *st, char *dst, size_t dst_size);

/**
 * @brief Định dạng bảng thống kê Rx (`ds_rx_stats_t`) thành một dòng tóm tắt bằng `snprintf`.
 *
 * @param st       Con trỏ tới thống kê Rx.
 * @param dst      Vùng đệm chuỗi đích.
 * @param dst_size Kích thước vùng đệm đích (byte).
 * @return Giá trị trả về của `snprintf`, hoặc 0 nếu tham số không hợp lệ.
 */
int ds_diag_format_rx_stats(const ds_rx_stats_t *st, char *dst, size_t dst_size);

#ifdef __cplusplus
}
#endif
