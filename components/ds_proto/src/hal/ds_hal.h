/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/**
 * @file ds_hal.h
 * @brief Giao diện Lớp Trừu Tượng Phần Cứng (HAL) độc lập nền tảng cho `ds_proto`.
 *
 * Vai trò trong kiến trúc 4 tầng:
 * - Thuộc Tầng 1 (HAL — tầng thấp nhất).
 * - Đóng gói toàn bộ tương tác phần cứng đặc thù (ESP32, ESP32-C3, ESP8266, Host Mock) để
 *   không để rò rỉ bất kỳ header SDK nào lên Tầng 2 (PHY), Tầng 3 (CRC/Frame/Diag) hay Tầng 4 (Tx/Rx).
 * - Cung cấp các thao tác nguyên tử đọc/ghi đồng thời cặp dây `(D, S)`, kiểm tra an toàn chân GPIO,
 *   bộ đếm chu kỳ CPU, vùng găng (critical section), ngắt Wake và tăng tốc CRC-32 ROM.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ds_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * Thuộc tính đặt hàm trong IRAM và ép inline (không rò rỉ SDK ra ngoài hal/)
 * ========================================================================= */
#if defined(ESP_PLATFORM)
#  include "esp_attr.h"
#  define DS_IRAM_ATTR IRAM_ATTR
#elif defined(ESP8266)
#  define DS_IRAM_ATTR __attribute__((section(".iram.text")))
#else
#  define DS_IRAM_ATTR
#endif

#ifndef DS_ALWAYS_INLINE
#  if defined(__GNUC__) || defined(__clang__)
#    define DS_ALWAYS_INLINE static inline __attribute__((always_inline))
#  else
#    define DS_ALWAYS_INLINE static inline
#  endif
#endif

/** Kích thước vùng lưu trữ nội tuyến cố định cho dữ liệu riêng của nền tảng HAL (không dùng malloc). */
#define DS_HAL_PRIV_WORDS 8U

/**
 * @brief Cấu trúc đại diện cho một cổng HAL độc lập (không chia sẻ trạng thái toàn cục giữa Tx và Rx).
 */
typedef struct {
    int      pin_d;                            /**< Số hiệu chân GPIO cho dây Data (D). */
    int      pin_s;                            /**< Số hiệu chân GPIO cho dây Strobe (S). */
    uint32_t mask_d;                           /**< Mặt nạ bit thanh ghi GPIO của dây D (`1UL << pin_d`). */
    uint32_t mask_s;                           /**< Mặt nạ bit thanh ghi GPIO của dây S (`1UL << pin_s`). */
    volatile const uint32_t *reg_in;           /**< Con trỏ thanh ghi đọc GPIO (NULL ở Mock). */
    volatile uint32_t *reg_w1ts;               /**< Con trỏ thanh ghi đặt bit nguyên tử (NULL ở Mock). */
    volatile uint32_t *reg_w1tc;               /**< Con trỏ thanh ghi xóa bit nguyên tử (NULL ở Mock). */
    uint32_t cpu_mhz;                          /**< Tần số CPU (MHz) cache sẵn cho fast-path. */
    uint8_t  drive_low;                        /**< Giá trị cache dòng lái: 1 = thấp (~5 mA), 0 = tiêu chuẩn (~20 mA). */
    uint8_t  is_rx;                            /**< 1 nếu cổng đã gắn ngắt đánh thức (Wake ISR). */
    uint8_t  endpoint_id;                      /**< Định danh đầu cuối trong chế độ Mock (0 = Tx, 1 = Rx). */
    uint8_t  initialized;                      /**< 1 nếu cổng đã được khởi tạo qua `ds_hal_port_init()`. */
    uint64_t platform_buf[DS_HAL_PRIV_WORDS];  /**< Vùng lưu nội tuyến cho spinlock / handle IRQ riêng từng nền tảng. */
} ds_hal_port_t;

/* =========================================================================
 * Kiểm tra an toàn chân GPIO & truy vấn năng lực nền tảng mục tiêu
 * ========================================================================= */
/** Trả về `true` nếu chân GPIO đơn lẻ an toàn để dùng cho bus D-S trên chip hiện tại. */
bool ds_hal_is_pin_safe(int pin);

/**
 * @brief Kiểm tra tính hợp lệ của cặp chân `(pin_d, pin_s)` (an toàn, khác nhau, cùng bank thanh ghi nếu yêu cầu).
 * @return `DS_OK` nếu hợp lệ, `DS_ERR_UNSAFE_PIN` nếu từ chối (trùng chân, ngoài vùng, khác bank hoặc chân cấm).
 */
ds_err_t ds_hal_validate_pins(int pin_d, int pin_s);

/** Trả về tần số CPU hiện tại tính bằng MHz (ví dụ: 240, 160, 80). */
uint32_t ds_hal_cpu_freq_mhz(void);

/** Quy đổi thời gian từ microsecond sang số chu kỳ CPU theo tần số hiện tại. */
uint32_t ds_hal_us_to_cycles(uint32_t us);

/** Quy đổi thời gian từ nanosecond sang số chu kỳ CPU (có làm tròn) theo tần số hiện tại. */
uint32_t ds_hal_ns_to_cycles(uint32_t ns);

/* =========================================================================
 * Vòng đời cổng HAL & các thao tác hướng/đọc/ghi GPIO nguyên tử
 * ========================================================================= */
/**
 * @brief Khởi tạo cổng HAL, đưa cặp chân về trạng thái nhàn rỗi an toàn INPUT + PULL-UP
 *        và tùy chọn gắn ngắt cạnh xuống cho Wake (`with_wake_isr`).
 */
ds_err_t ds_hal_port_init(ds_hal_port_t *p, int pin_d, int pin_s,
                          bool with_wake_isr);

/** Gỡ ngắt Wake (nếu có) và trả cặp chân về trạng thái an toàn INPUT + PULL-UP. */
void ds_hal_port_deinit(ds_hal_port_t *p);

/**
 * @brief Chiếm quyền lái bus ở chế độ push-pull không sinh xung nhiễu (0 glitch):
 *        nạp trước mức xuất `(D, S) = (1, 1)` TRƯỚC khi bật chiều OUTPUT.
 */
void ds_hal_bus_acquire_tx(ds_hal_port_t *p);

/** Tắt chiều OUTPUT và đưa cả hai dây về trạng thái an toàn INPUT + PULL-UP (nhả bus). */
void ds_hal_bus_release(ds_hal_port_t *p);

/** Chuyển đổi cặp chân giữa chế độ cực máng hở Open-Drain (`enable=true`) và Input-Pullup/Push-Pull. */
void ds_hal_bus_set_opendrain(ds_hal_port_t *p, bool enable);

/** Đọc đồng thời cả hai dây trong một ảnh chụp nguyên tử: `bit0 = D`, `bit1 = S`. */
uint8_t ds_hal_read_pair(const ds_hal_port_t *p);

/** Xuất đồng thời mức `(d, s)` (mỗi dây 0 hoặc 1) một cách nguyên tử bằng thanh ghi `w1ts`/`w1tc`. */
void ds_hal_write_pair(const ds_hal_port_t *p, uint8_t d, uint8_t s);

/** Cập nhật cường độ dòng lái GPIO chỉ khi giá trị thay đổi (không làm gì trên ESP8266/Mock). */
void ds_hal_set_drive_if_changed(ds_hal_port_t *p, uint8_t drive_low);

/* =========================================================================
 * Vùng găng (Critical Section) bảo vệ toàn khung lấy mẫu bên Rx (mục B4)
 * ========================================================================= */
/** Vào vùng găng (tắt ngắt cục bộ / khóa spinlock) để tránh giật thời gian khi lấy mẫu bit. */
void ds_hal_crit_enter(ds_hal_port_t *p);
/** Thoát vùng găng và khôi phục trạng thái ngắt trước đó. */
void ds_hal_crit_exit(ds_hal_port_t *p);

/* =========================================================================
 * Bộ đếm chu kỳ CPU, hàm trễ và mốc thời gian đơn điệu (monotonic)
 * ========================================================================= */
/** Đọc giá trị bộ đếm chu kỳ CPU 32-bit hiện tại (tự quay vòng theo modulo 2^32). */
uint32_t ds_hal_get_cycles(void);

#if defined(ESP_PLATFORM) && !defined(DS_PROTO_USE_MOCK)
#  include "esp_cpu.h"
DS_ALWAYS_INLINE uint32_t ds_hal_fast_cycles(void) {
    return (uint32_t)esp_cpu_get_cycle_count();
}
#elif defined(ESP8266) && !defined(DS_PROTO_USE_MOCK)
DS_ALWAYS_INLINE uint32_t ds_hal_fast_cycles(void) {
    uint32_t c;
    __asm__ __volatile__("rsr %0, ccount" : "=a"(c));
    return c;
}
#else
DS_ALWAYS_INLINE uint32_t ds_hal_fast_cycles(void) {
    return ds_hal_get_cycles();
}
#endif
/** Chờ tích cực (busy-wait) cho đến khi bộ đếm chu kỳ đạt hoặc vượt `target_cycles` (xử lý đúng wrap-around). */
void     ds_hal_wait_until(uint32_t target_cycles);
/** Trễ chính xác theo microsecond (busy-wait). */
void     ds_hal_delay_us(uint32_t us);
/** Ngủ nhường CPU theo millisecond (ví dụ `vTaskDelay` trên FreeRTOS). */
void     ds_hal_sleep_ms(uint32_t ms);
/** Đọc đồng hồ đơn điệu hiện tại tính bằng microsecond. */
int64_t  ds_hal_time_us(void);
/** Đọc đồng hồ đơn điệu hiện tại tính bằng millisecond. */
uint32_t ds_hal_time_ms(void);

/** Hàm bí danh nội tuyến của `ds_hal_sleep_ms()`. */
DS_ALWAYS_INLINE void ds_hal_delay_ms(uint32_t ms) {
    ds_hal_sleep_ms(ms);
}

/* =========================================================================
 * Chờ ngắt đánh thức (Wake IRQ) & tăng tốc tính CRC-32
 * ========================================================================= */
/**
 * @brief Ngủ chờ ngắt cạnh xuống Wake trên dây D/S hoặc cho đến khi hết `timeout_ms`.
 * @return `true` nếu được đánh thức bởi ngắt Wake, `false` nếu hết thời gian chờ.
 */
bool ds_hal_wait_wake_irq(ds_hal_port_t *p, uint32_t timeout_ms);

/**
 * @brief Cập nhật mã IEEE 802.3 CRC-32 (dùng hàm ROM phần cứng khi có, ngược lại dùng bản C thuần).
 */
uint32_t ds_hal_crc32_le(uint32_t crc, const uint8_t *buf, size_t len);

/* =========================================================================
 * Các hook tiêm lỗi (fault-injection) & mô phỏng cho kiểm thử Host Mock
 * (chỉ biên dịch khi định nghĩa macro DS_PROTO_USE_MOCK)
 * ========================================================================= */
#ifdef DS_PROTO_USE_MOCK

/** Các loại lỗi vật lý và giao thức có thể tiêm vào bus giả lập. */
typedef enum {
    DS_MOCK_FAULT_NONE = 0,          /**< Không tiêm lỗi. */
    DS_MOCK_FAULT_BIT_FLIP_DATA,     /**< Lật 1 bit trong khung DATA. */
    DS_MOCK_FAULT_DROP_DATA,         /**< Đánh rơi toàn bộ khung DATA. */
    DS_MOCK_FAULT_DROP_ACK,          /**< Đánh rơi khung ACK phản hồi. */
    DS_MOCK_FAULT_CORRUPT_ACK,       /**< Làm hỏng nội dung/CRC khung ACK. */
    DS_MOCK_FAULT_GLITCH,            /**< Tiêm xung nhiễu glitch vào đường dây. */
    DS_MOCK_FAULT_WAKE_INJECT,       /**< Tiêm xung Wake xen ngang. */
    DS_MOCK_FAULT_WIRE_OPEN_D,       /**< Giả lập đứt dây D (kẹt mức cao). */
    DS_MOCK_FAULT_WIRE_OPEN_S,       /**< Giả lập đứt dây S (kẹt mức cao). */
    DS_MOCK_FAULT_WIRE_DISCONNECT,   /**< Giả lập ngắt hoàn toàn cả 2 dây. */
    DS_MOCK_FAULT_WIRE_SHORT_GND,    /**< Giả lập chập dây xuống GND (0,0). */
    DS_MOCK_FAULT_DS_VIOLATION,      /**< Giả lập vi phạm D-S (cả 2 dây đổi đồng thời). */
    DS_MOCK_FAULT_DEADLINE_DELAY_US, /**< Tiêm độ trễ xử lý để kích hoạt `DS_ERR_DEADLINE_MISS`. */
} ds_mock_fault_t;

void     ds_hal_mock_reset(void);
void     ds_hal_mock_set_cpu_freq_mhz(uint32_t mhz);
void     ds_hal_mock_set_fault(ds_mock_fault_t fault, uint32_t target_frame_idx,
                               uint32_t param);
void     ds_hal_mock_clear_faults(void);
void     ds_hal_mock_set_wire_open(bool d_open, bool s_open);
void     ds_hal_mock_inject_wake(uint32_t width_us);
void     ds_hal_mock_inject_bit_flip_next(uint32_t bit_index);
void     ds_hal_mock_advance_time_us(uint32_t us);
void     ds_hal_mock_set_step_cb(void (*cb)(void *ctx), void *ctx);
uint32_t ds_hal_mock_get_contention_count(void);
uint32_t ds_hal_mock_get_glitch_injected(void);

#endif /* DS_PROTO_USE_MOCK */

#ifdef __cplusplus
}
#endif
