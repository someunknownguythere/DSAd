/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/**
 * @file ds_hal_esp8266.c
 * @brief Lớp trừu tượng phần cứng (HAL) cho chip ESP8266 (nhân Xtensa LX106, không có RTOS đa nhân).
 *
 * Đặc điểm kỹ thuật chính:
 * - Điều khiển trực tiếp thanh ghi GPIO: `GPOS` (set), `GPOC` (clear), `GPES` (bật output),
 *   `GPEC` (tắt output), `GPI` (đọc đồng thời GPIO 0..15) để đạt độ trễ tối thiểu trên LX106.
 * - Chặn tuyệt đối `GPIO 16` (thuộc miền RTC, không có pull-up nội/mux chuẩn); chỉ cho phép
 *   các chân an toàn `4 (D2), 5 (D1), 12 (D6), 13 (D7), 14 (D5)`.
 * - Vùng găng bằng lệnh hợp ngữ Xtensa `xt_rsil(15)` (chặn toàn bộ ngắt mức <= 15 và lưu PS)
 *   và `xt_wsr_ps()` (khôi phục PS).
 * - Cho ăn Watchdog mềm `system_soft_wdt_feed()` có giới hạn tần suất (mỗi 20 ms) và CHỈ thực hiện
 *   khi ở ngoài critical section (`s_in_crit == 0U`) để tránh reset WDT trong vòng chờ dài.
 * - Lưu đệm tần số CPU (`s_cpu_freq_mhz`) trong RAM để tránh gọi hàm nằm trên Flash ở hot-path.
 * - Giới hạn tốc độ tối đa: `RATE 3 @ 160 MHz` (125 kbps, `T_hold = 8.0 µs`, đã chứng minh 0 lỗi)
 *   và `RATE 2 @ 80 MHz`.
 * - Dự phòng CRC-32 thuần C (đa thức phản chiếu `0xEDB88320UL`) vì ESP8266 không có ROM CRC-32.
 */
#include "ds_hal.h"

#if defined(ESP8266) && !defined(DS_PROTO_USE_MOCK)

#include <string.h>

#include "c_types.h"
#include "esp8266_peri.h"
#include "ets_sys.h"
#include "osapi.h"
#include "user_interface.h"

/* Macro hợp ngữ Xtensa đặt/khôi phục mức chặn ngắt (dùng khi core Arduino ESP8266 chưa định nghĩa sẵn). */
#ifndef xt_rsil
#define xt_rsil(level) (__extension__({ \
    uint32_t state; \
    __asm__ __volatile__("rsil %0," #level : "=a"(state) : : "memory"); \
    state; \
}))
#endif
#ifndef xt_wsr_ps
#define xt_wsr_ps(state) do { \
    __asm__ __volatile__("wsr %0,ps; rsync" : : "a"(state) : "memory"); \
} while (0)
#endif

/* Trạng thái riêng cho từng cổng trên ESP8266, đặt trong `ds_hal_port_t.platform_buf`. */
typedef struct {
    uint32_t saved_ps;   /* Thanh ghi trạng thái PS lưu lại từ `xt_rsil(15)` để khôi phục khi thoát crit */
    uint32_t last_t32;   /* Mốc thời gian 32-bit gần nhất lúc khởi tạo */
    uint32_t hi_t32;     /* Phần cao 32-bit dự phòng */
    uint8_t  crit_held;  /* Cờ đang giữ vùng găng */
    uint8_t  od_enabled; /* Cờ đang bật chế độ Open-Drain */
    uint8_t  rsvd[2];
} ds_esp8266_priv_t;

_Static_assert(sizeof(ds_esp8266_priv_t) <= sizeof(((ds_hal_port_t *)0)->platform_buf),
               "ds_esp8266_priv_t exceeds ds_hal_port_t.platform_buf");

DS_ALWAYS_INLINE ds_esp8266_priv_t *esp8266_priv(ds_hal_port_t *p) {
    return (ds_esp8266_priv_t *)(void *)p->platform_buf;
}

/* Lưu đệm tần số CPU (MHz) và trạng thái WDT/critical section trong RAM
 * để tuyệt đối tránh gọi hàm Flash (`system_get_cpu_freq`, v.v.) trong hot-path IRAM. */
static uint32_t s_cpu_freq_mhz = 0U;
static uint32_t s_last_wdt_feed_us = 0U;
static volatile uint8_t s_in_crit = 0U;

/* Cấu hình 1 chân GPIO (0..15) về trạng thái an toàn: tắt output (`GPEC`), chọn chức năng GPIO +
 * bật pull-up nội (`GPFPU`), và đặt driver về Open-Drain (`GPCD`) để không tranh chấp bus. */
static void ds_esp8266_cfg_input_pullup(uint8_t pin) {
    uint32_t mask = (1UL << pin);
    GPEC = mask;
    GPF(pin) = GPFFS(GPFFS_GPIO(pin)) | (1UL << GPFPU);
    GPC(pin) = (GPC(pin) & (0xFUL << GPCI)) | (1UL << GPCD);
}

/* Kiểm tra chân GPIO an toàn trên ESP8266:
 * - Chặn GPIO 16 (thuộc miền RTC, không có pull-up nội / không nằm trong thanh ghi GPI/GPOS/GPOC).
 * - Chặn SPI Flash (6..11), UART0 (1,3) và chân strapping boot (0,2,15).
 * - Các chân an toàn: GPIO 4 (D2), 5 (D1), 12 (D6), 13 (D7), 14 (D5). */
bool ds_hal_is_pin_safe(int pin) {
    /* GPIO 16 thuộc miền RTC (không có pull-up nội / mux chuẩn) -> BỊ CHẶN. */
    if (pin < 0 || pin > 15) {
        return false;
    }
    /* Chặn SPI Flash (6..11), UART0 (1,3), chân strapping khởi động (0,2,15). */
    if (pin == 0 || pin == 1 || pin == 2 || pin == 3 || pin == 15) {
        return false;
    }
    if (pin >= 6 && pin <= 11) {
        return false;
    }
    /* Chân an toàn: GPIO 4 (D2), 5 (D1), 12 (D6), 13 (D7), 14 (D5). */
    return true;
}

ds_err_t ds_hal_validate_pins(int pin_d, int pin_s) {
    if (pin_d == pin_s) {
        return DS_ERR_UNSAFE_PIN;
    }
    if (!ds_hal_is_pin_safe(pin_d) || !ds_hal_is_pin_safe(pin_s)) {
        return DS_ERR_UNSAFE_PIN;
    }
    return DS_OK;
}

/* Trả về tần số CPU đã lưu đệm trong RAM (chỉ gọi `system_get_cpu_freq()` đúng 1 lần đầu). */
uint32_t ds_hal_cpu_freq_mhz(void) {
    if (s_cpu_freq_mhz == 0U) {
        uint32_t mhz = (uint32_t)system_get_cpu_freq();
        s_cpu_freq_mhz = (mhz > 0U) ? mhz : 160U;
    }
    return s_cpu_freq_mhz;
}

/* Kẹp tốc độ tối đa trên ESP8266:
 * - 160 MHz: tối đa RATE 3 (125 kbps, T_hold = 8.0 µs) — đã kiểm chứng 0 lỗi trên LX106.
 * - 80 MHz: tối đa RATE 2 (80 kbps, T_hold = 12.5 µs). */
uint8_t ds_hal_max_supported_rate(void) {
    uint32_t mhz = ds_hal_cpu_freq_mhz();
    if (mhz >= 160U) {
        return 3U; /* RATE 3 (125 kbps, T_hold=8.0 µs) đã chứng minh 0 lỗi trên LX106 @ 160 MHz */
    }
    return 2U;     /* RATE 2 (80 kbps, T_hold=12.5 µs) @ 80 MHz */
}

uint32_t ds_hal_us_to_cycles(uint32_t us) {
    return (uint32_t)((uint64_t)us * (uint64_t)ds_hal_cpu_freq_mhz());
}

uint32_t ds_hal_ns_to_cycles(uint32_t ns) {
    uint32_t mhz = ds_hal_cpu_freq_mhz();
    return (uint32_t)(((uint64_t)ns * (uint64_t)mhz + 500ULL) / 1000ULL);
}

/* Khởi tạo cổng HAL ESP8266: lưu đệm tần số CPU, đặt IDLE an toàn (INPUT + PULL-UP)
 * và nạp trước chốt ngõ ra lên (1,1) qua `GPOS`. */
ds_err_t ds_hal_port_init(ds_hal_port_t *p, int pin_d, int pin_s,
                          bool with_wake_isr) {
    if (p == NULL) {
        return DS_ERR_ARG;
    }
    ds_err_t verr = ds_hal_validate_pins(pin_d, pin_s);
    if (verr != DS_OK) {
        return verr;
    }

    memset(p, 0, sizeof(*p));
    ds_esp8266_priv_t *priv = esp8266_priv(p);

    p->pin_d = pin_d;
    p->pin_s = pin_s;
    p->mask_d = (1UL << (uint32_t)pin_d);
    p->mask_s = (1UL << (uint32_t)pin_s);
    p->drive_low = 1U;
    p->is_rx = with_wake_isr ? 1U : 0U;
    s_cpu_freq_mhz = (uint32_t)system_get_cpu_freq();
    if (s_cpu_freq_mhz == 0U) {
        s_cpu_freq_mhz = 160U;
    }
    priv->last_t32 = system_get_time();
    s_last_wdt_feed_us = priv->last_t32;

    /* Trạng thái IDLE an toàn: INPUT + PULL-UP, đồng thời nạp trước chốt ngõ ra lên (1,1). */
    ds_esp8266_cfg_input_pullup((uint8_t)pin_d);
    ds_esp8266_cfg_input_pullup((uint8_t)pin_s);
    GPOS = p->mask_d | p->mask_s;

    p->initialized = 1U;
    return DS_OK;
}

void ds_hal_port_deinit(ds_hal_port_t *p) {
    if (p == NULL || p->initialized == 0U) {
        return;
    }
    ds_esp8266_priv_t *priv = esp8266_priv(p);
    if (priv->crit_held != 0U) {
        ds_hal_crit_exit(p);
    }
    ds_esp8266_cfg_input_pullup((uint8_t)p->pin_d);
    ds_esp8266_cfg_input_pullup((uint8_t)p->pin_s);
    p->initialized = 0U;
}

/* Chiếm quyền phát bus bằng thanh ghi trực tiếp:
 * Nạp trước (1,1) vào `GPOS`, xóa bit `GPCD` để chọn Push-Pull, rồi mới bật output bằng `GPES` (0 glitch). */
void DS_IRAM_ATTR ds_hal_bus_acquire_tx(ds_hal_port_t *p) {
    uint32_t mask = p->mask_d | p->mask_s;
    /* Nạp trước (1,1) TRƯỚC KHI chuyển sang push-pull output (0 glitch). */
    GPOS = mask;
    GPC((uint8_t)p->pin_d) &= ~(1UL << GPCD);
    GPC((uint8_t)p->pin_s) &= ~(1UL << GPCD);
    GPES = mask;
}

/* Nhả quyền phát bus: tắt output bằng `GPEC` và trả bit `GPCD` về Open-Drain an toàn. */
void DS_IRAM_ATTR ds_hal_bus_release(ds_hal_port_t *p) {
    uint32_t mask = p->mask_d | p->mask_s;
    GPEC = mask;
    GPC((uint8_t)p->pin_d) |= (1UL << GPCD);
    GPC((uint8_t)p->pin_s) |= (1UL << GPCD);
}

/* Bật/tắt chế độ Open-Drain trên 2 chân D và S. */
void ds_hal_bus_set_opendrain(ds_hal_port_t *p, bool enable) {
    if (p == NULL || p->initialized == 0U) {
        return;
    }
    ds_esp8266_priv_t *priv = esp8266_priv(p);
    uint32_t mask = p->mask_d | p->mask_s;
    if (enable) {
        GPOS = mask;
        GPF((uint8_t)p->pin_d) = GPFFS(GPFFS_GPIO((uint8_t)p->pin_d)) | (1UL << GPFPU);
        GPF((uint8_t)p->pin_s) = GPFFS(GPFFS_GPIO((uint8_t)p->pin_s)) | (1UL << GPFPU);
        GPC((uint8_t)p->pin_d) = (GPC((uint8_t)p->pin_d) & (0xFUL << GPCI)) | (1UL << GPCD);
        GPC((uint8_t)p->pin_s) = (GPC((uint8_t)p->pin_s) & (0xFUL << GPCI)) | (1UL << GPCD);
        GPES = mask;
        priv->od_enabled = 1U;
    } else {
        ds_esp8266_cfg_input_pullup((uint8_t)p->pin_d);
        ds_esp8266_cfg_input_pullup((uint8_t)p->pin_s);
        priv->od_enabled = 0U;
    }
}

/* Đọc đồng thời cặp dây (D, S) từ thanh ghi `GPI`: bit 0 = D, bit 1 = S. */
uint8_t DS_IRAM_ATTR ds_hal_read_pair(const ds_hal_port_t *p) {
    uint32_t raw = GPI;
    uint32_t d = (raw >> (uint32_t)p->pin_d) & 1U;
    uint32_t s = (raw >> (uint32_t)p->pin_s) & 1U;
    return (uint8_t)(d | (s << 1));
}

/* Ghi trực tiếp cặp dây (D, S) qua thanh ghi `GPOS` (set) và `GPOC` (clear), không RMW. */
void DS_IRAM_ATTR ds_hal_write_pair(const ds_hal_port_t *p, uint8_t d, uint8_t s) {
    uint32_t set_m = (d ? p->mask_d : 0U) | (s ? p->mask_s : 0U);
    uint32_t clr_m = (d ? 0U : p->mask_d) | (s ? 0U : p->mask_s);
    if (set_m != 0U) {
        GPOS = set_m;
    }
    if (clr_m != 0U) {
        GPOC = clr_m;
    }
}

void DS_IRAM_ATTR ds_hal_set_drive_if_changed(ds_hal_port_t *p, uint8_t drive_low) {
    /* Không tác dụng trên ESP8266 (dòng lái pad cố định ~12 mA). */
    p->drive_low = (drive_low != 0U) ? 1U : 0U;
}

/* Vào vùng găng bằng `xt_rsil(15)`: chặn toàn bộ ngắt mức <= 15 và đánh dấu `s_in_crit = 1`
 * để ngăn `ds_hal_time_us()` gọi `system_soft_wdt_feed()` trong khi đang khóa ngắt. */
void DS_IRAM_ATTR ds_hal_crit_enter(ds_hal_port_t *p) {
    ds_esp8266_priv_t *priv = esp8266_priv(p);
    if (priv->crit_held == 0U) {
        priv->saved_ps = xt_rsil(15);
        priv->crit_held = 1U;
        s_in_crit = 1U;
    }
}

/* Thoát vùng găng: khôi phục thanh ghi PS bằng `xt_wsr_ps()` và xóa cờ `s_in_crit`. */
void DS_IRAM_ATTR ds_hal_crit_exit(ds_hal_port_t *p) {
    ds_esp8266_priv_t *priv = esp8266_priv(p);
    if (priv->crit_held != 0U) {
        uint32_t ps = priv->saved_ps;
        priv->crit_held = 0U;
        s_in_crit = 0U;
        xt_wsr_ps(ps);
    }
}

/* Đọc trực tiếp thanh ghi chu kỳ CPU `ccount` của nhân Xtensa LX106. */
uint32_t DS_IRAM_ATTR ds_hal_get_cycles(void) {
    uint32_t ccount;
    __asm__ __volatile__("rsr %0, ccount" : "=a"(ccount));
    return ccount;
}

void DS_IRAM_ATTR ds_hal_wait_until(uint32_t target_cycles) {
    while ((int32_t)(ds_hal_get_cycles() - target_cycles) < 0) {
        /* chờ bận an toàn tràn số 32-bit */
    }
}

void DS_IRAM_ATTR ds_hal_delay_us(uint32_t us) {
    uint32_t start = ds_hal_get_cycles();
    uint32_t ticks = us * ds_hal_cpu_freq_mhz();
    ds_hal_wait_until(start + ticks);
}

/* Ngủ theo từng mili-giây kèm cho ăn Soft WDT để tránh bị reset trên ESP8266. */
void ds_hal_sleep_ms(uint32_t ms) {
    for (uint32_t i = 0U; i < ms; i++) {
        os_delay_us(1000U);
        system_soft_wdt_feed();
    }
}

/* Mở rộng bộ đếm `system_get_time()` 32-bit (tràn sau ~71.5 phút) thành 64-bit đơn điệu (µs). */
static uint32_t s_time_last32 = 0U;
static uint32_t s_time_hi32 = 0U;

int64_t DS_IRAM_ATTR ds_hal_time_us(void) {
    uint32_t now = system_get_time();
    if (now < s_time_last32) {
        s_time_hi32++;
    }
    s_time_last32 = now;
    /* Cho ăn Soft WDT có giới hạn tần suất (tối đa mỗi 20 ms) và CHỈ khi ở ngoài critical section
     * (`s_in_crit == 0U`), phục vụ các vòng polling dài như RX_STATE_WAIT_DATA / WAIT_SYNC (tới 2000 ms). */
    if (s_in_crit == 0U && (uint32_t)(now - s_last_wdt_feed_us) >= 20000U) {
        s_last_wdt_feed_us = now;
        system_soft_wdt_feed();
    }
    return (int64_t)(((uint64_t)s_time_hi32 << 32) | (uint64_t)now);
}

uint32_t ds_hal_time_ms(void) {
    return (uint32_t)(ds_hal_time_us() / 1000LL);
}

/* Chờ xung Wake trên ESP8266 bằng polling chu kỳ 50 µs kèm cho ăn Soft WDT (không dùng RTOS semaphore). */
bool ds_hal_wait_wake_irq(ds_hal_port_t *p, uint32_t timeout_ms) {
    if (p == NULL || p->initialized == 0U) {
        return false;
    }
    int64_t deadline = ds_hal_time_us() + (int64_t)timeout_ms * 1000LL;
    while (ds_hal_time_us() < deadline) {
        if (ds_hal_read_pair(p) != 0x03U) {
            return true;
        }
        system_soft_wdt_feed();
        os_delay_us(50U);
    }
    return false;
}

/* CRC-32 thuần C dự phòng (chuẩn IEEE 802.3 little-endian, đa thức phản chiếu 0xEDB88320UL)
 * dùng trên ESP8266 do không có hàm ROM CRC-32 như ESP-IDF. */
uint32_t ds_hal_crc32_le(uint32_t crc, const uint8_t *buf, size_t len) {
    if (buf == NULL || len == 0U) {
        return crc;
    }
    uint32_t c = ~crc;
    for (size_t i = 0U; i < len; i++) {
        c ^= (uint32_t)buf[i];
        for (uint8_t b = 0U; b < 8U; b++) {
            uint32_t mask = -(c & 1U);
            c = (c >> 1) ^ (0xEDB88320UL & mask);
        }
    }
    return ~c;
}

#endif /* defined(ESP8266) && !defined(DS_PROTO_USE_MOCK) */
