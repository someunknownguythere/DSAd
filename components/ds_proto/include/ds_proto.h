/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/**
 * @file ds_proto.h
 * @brief Giao diện mặt tiền (Facade API) mức cao kiểu `Wire.h` cho giao thức `ds_proto`.
 *
 * Vai trò trong kiến trúc 4 tầng:
 * - Thuộc Tầng 4 (lớp bọc cấp cao nhất trên `ds_tx.h` và `ds_rx.h`).
 * - Cung cấp API bán song công (half-duplex) đơn giản `ds_begin` / `ds_send` / `ds_receive` / `ds_end`
 *   (và lớp C++ `DSWire` tùy chọn) với cơ chế cấp phát phần cứng lười (lazy allocation) và tự động
 *   chuyển đổi qua lại giữa vai trò Tx và Rx trên cùng một cặp chân GPIO.
 * - Hoàn toàn không dùng trạng thái toàn cục (zero global state): an toàn khi tạo nhiều thực thể
 *   `ds_link_t` tách biệt chạy đồng thời trên 2 lõi CPU.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ds_diag.h"
#include "ds_rx.h"
#include "ds_tx.h"
#include "ds_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Cấu trúc ngữ cảnh liên kết bán song công (do người gọi cấp phát và sở hữu).
 *
 * Bất biến (invariants):
 * - Tại bất kỳ thời điểm nào, tối đa chỉ một trong hai handle `tx` hoặc `rx` khác `NULL`
 *   (hoặc cả hai đều `NULL` trước khi gọi `ds_send`/`ds_receive` lần đầu hoặc sau `ds_end`).
 * - Không lưu biến toàn cục; có thể đặt hai `ds_link_t` trên hai cặp chân độc lập ở 2 core khác nhau.
 */
typedef struct {
    int            pin_d;           /**< Chân GPIO dây Data (D). */
    int            pin_s;           /**< Chân GPIO dây Strobe (S). */
    ds_tx_handle_t tx;              /**< Handle Tx đang hoạt động (NULL nếu đang ở chế độ Rx hoặc chưa cấp phát). */
    ds_rx_handle_t rx;              /**< Handle Rx đang hoạt động (NULL nếu đang ở chế độ Tx hoặc chưa cấp phát). */
    uint8_t        next_session_id; /**< Mã phiên tự tăng (1..255, quay vòng về 1) cho mỗi lần `ds_send()`. */
    uint8_t        max_rate_id;     /**< Trần tốc độ tối đa cho chế độ thích nghi (0..DS_RATE_COUNT-1). */
    uint8_t        fixed_rate_mode; /**< 0 = tự động thích nghi, 1 = khóa cố định tại `fixed_rate_id`. */
    uint8_t        fixed_rate_id;   /**< Mức tốc độ khóa cứng khi `fixed_rate_mode == 1`. */
    bool           initialized;     /**< `true` sau khi `ds_begin()` thành công và chưa gọi `ds_end()`. */
    ds_err_t       last_err;        /**< Mã lỗi của thao tác gần nhất. */
    ds_tx_stats_t  last_tx_stats;   /**< Thống kê của lần gọi `ds_send()` gần nhất. */
    ds_rx_stats_t  last_rx_stats;   /**< Thống kê của lần gọi `ds_receive()` gần nhất. */

    /* Bộ đệm nhận tạm thời, chỉ có hiệu lực bên trong phạm vi gọi `ds_receive()` */
    uint8_t       *rx_buf;          /**< Con trỏ vùng đệm đích do người gọi truyền vào `ds_receive()`. */
    size_t         rx_max_len;      /**< Sức chứa tối đa của `rx_buf` (byte). */
    size_t         rx_len;          /**< Số byte thực tế đã ghi nhận trong phiên đang nhận. */
    bool           rx_overflow;     /**< `true` nếu dữ liệu đến vượt quá `rx_max_len`. */
} ds_link_t;

/**
 * @brief Khởi tạo cấu trúc `ds_link_t` (cấp phát phần cứng theo cơ chế lười ở lần gửi/nhận đầu tiên).
 *
 * @param link  Con trỏ tới cấu trúc `ds_link_t` của người gọi.
 * @param pin_d Chân GPIO dây Data (>= 0, khác `pin_s`).
 * @param pin_s Chân GPIO dây Strobe (>= 0, khác `pin_d`).
 * @return `DS_OK` nếu hợp lệ, `DS_ERR_ARG` nếu tham số sai.
 */
ds_err_t ds_begin(ds_link_t *link, int pin_d, int pin_s);

/**
 * @brief Giải phóng handle Tx hoặc Rx đang mở và trả cặp chân GPIO về trạng thái an toàn INPUT + PULL-UP.
 *
 * @param link Con trỏ tới `ds_link_t` (an toàn khi gọi với NULL hoặc gọi lặp lại).
 */
void ds_end(ds_link_t *link);

/**
 * @brief Đặt giới hạn trên cho tốc độ thích nghi (`0..DS_RATE_COUNT-1`).
 *
 * Nếu handle Tx đang tồn tại, cấu hình mới được áp dụng ngay qua `ds_tx_set_rate_cfg()`.
 *
 * @param link        Con trỏ tới `ds_link_t` đã khởi tạo.
 * @param max_rate_id Mức tốc độ tối đa cho phép (0..11).
 * @return `DS_OK` nếu thành công, `DS_ERR_ARG` nếu tham số không hợp lệ.
 */
ds_err_t ds_set_max_rate(ds_link_t *link, uint8_t max_rate_id);

/**
 * @brief Gửi một vùng đệm nhị phân trong một lời gọi duy nhất (tự động chuyển từ Rx sang Tx nếu cần).
 *
 * @param link Con trỏ tới `ds_link_t` đã khởi tạo.
 * @param data Con trỏ dữ liệu nguồn (chỉ được NULL khi `len == 0`).
 * @param len  Số byte cần gửi.
 * @return `DS_OK` nếu thành công; mã lỗi `ds_err_t` nếu khởi tạo Tx hoặc truyền phiên thất bại.
 */
ds_err_t ds_send(ds_link_t *link, const void *data, size_t len);

/**
 * @brief Gửi một chuỗi ký tự kết thúc bằng NUL (`'\0'`) trong một lời gọi duy nhất.
 *
 * @param link Con trỏ tới `ds_link_t` đã khởi tạo.
 * @param str  Chuỗi C hợp lệ (không được NULL).
 * @return `DS_OK` nếu thành công, `DS_ERR_ARG` hoặc mã lỗi truyền nếu thất bại.
 */
ds_err_t ds_send_str(ds_link_t *link, const char *str);

/**
 * @brief Chờ và nhận một phiên dữ liệu hoàn chỉnh vào `buf` (tự động chuyển từ Tx sang Rx nếu cần).
 *
 * @param link       Con trỏ tới `ds_link_t` đã khởi tạo.
 * @param buf        Vùng đệm đích lưu payload nhận được.
 * @param max_len    Kích thước tối đa của `buf` (tối đa `INT_MAX`).
 * @param timeout_ms Thời gian chờ xung Wake tối đa (ms).
 * @return `> 0`: số byte đã nhận; `0`: hết thời gian chờ Wake (`DS_ERR_TIMEOUT_WAKE`) hoặc phiên 0 byte;
 *         `< 0`: giá trị âm của mã lỗi `-(int)ds_err_t` (ví dụ `-(int)DS_ERR_NO_MEM` khi tràn `buf`).
 */
int ds_receive(ds_link_t *link, void *buf, size_t max_len, uint32_t timeout_ms);

/** Trả về mã lỗi `ds_err_t` được ghi nhận ở thao tác gần nhất (hoặc `DS_ERR_ARG` nếu `link == NULL`). */
ds_err_t ds_last_err(const ds_link_t *link);

/** Trả về con trỏ chỉ-đọc tới thống kê của lần `ds_send()` gần nhất (NULL nếu `link == NULL`). */
const ds_tx_stats_t *ds_last_tx_stats(const ds_link_t *link);

/** Trả về con trỏ chỉ-đọc tới thống kê của lần `ds_receive()` gần nhất (NULL nếu `link == NULL`). */
const ds_rx_stats_t *ds_last_rx_stats(const ds_link_t *link);

#ifdef __cplusplus
}

/**
 * @brief Lớp bọc C++ chỉ-header (header-only) mô phỏng phong cách tiện dụng của `Wire.h` trên Arduino.
 *
 * Tự động gọi `end()` trong destructor (RAII) và cấm sao chép để tránh xung đột sở hữu phần cứng GPIO.
 */
class DSWire {
public:
    DSWire() : link_{} {}
    ~DSWire() { end(); }

    DSWire(const DSWire &) = delete;
    DSWire &operator=(const DSWire &) = delete;

    /** Khởi tạo liên kết trên cặp chân `(pin_d, pin_s)`. */
    ds_err_t begin(int pin_d, int pin_s) { return ds_begin(&link_, pin_d, pin_s); }
    /** Giải phóng phần cứng GPIO và đưa chân về trạng thái an toàn. */
    void     end() { ds_end(&link_); }
    /** Thiết lập trần tốc độ tối đa cho thuật toán thích nghi. */
    ds_err_t setMaxRate(uint8_t max_rate_id) { return ds_set_max_rate(&link_, max_rate_id); }

    /** Gửi mảng byte nhị phân. */
    ds_err_t send(const void *data, size_t len) { return ds_send(&link_, data, len); }
    /** Gửi chuỗi C kết thúc bằng NUL. */
    ds_err_t send(const char *str) { return ds_send_str(&link_, str); }

    /** Nhận một phiên dữ liệu vào `buf` với thời gian chờ mặc định 500 ms. */
    int receive(void *buf, size_t max_len, uint32_t timeout_ms = 500U) {
        return ds_receive(&link_, buf, max_len, timeout_ms);
    }

    /** Lấy mã lỗi của thao tác gần nhất. */
    ds_err_t             lastError() const { return ds_last_err(&link_); }
    /** Lấy thống kê phiên gửi gần nhất. */
    const ds_tx_stats_t *lastTxStats() const { return ds_last_tx_stats(&link_); }
    /** Lấy thống kê phiên nhận gần nhất. */
    const ds_rx_stats_t *lastRxStats() const { return ds_last_rx_stats(&link_); }

private:
    ds_link_t link_;
};
#endif /* __cplusplus */
