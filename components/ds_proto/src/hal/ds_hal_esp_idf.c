/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/**
 * @file ds_hal_esp_idf.c
 * @brief Lớp trừu tượng phần cứng (HAL) cho họ chip ESP32 trên ESP-IDF (ESP32, S2, S3, C3, C6).
 *
 * Đặc điểm kỹ thuật nổi bật:
 * - Truy cập thanh ghi GPIO nguyên tử `W1TS` / `W1TC` (`GPIO_OUT_W1TS_REG`, `GPIO_OUT_W1TC_REG`,
 *   `GPIO_ENABLE_W1TS_REG`, `GPIO_ENABLE_W1TC_REG` và bank 1 `OUT1`/`ENABLE1`): an toàn đa nhân
 *   (dual-core safe), tuyệt đối không dùng read-modify-write (RMW).
 * - Nạp trước mức `(1,1)` vào thanh ghi `OUT_W1TS` TRƯỚC KHI bật `ENABLE_W1TS` -> 0 glitch khi
 *   chuyển chiều từ INPUT sang OUTPUT.
 * - Ngắt Wake (`GPIO_INTR_NEGEDGE`) chạy trong IRAM, đánh thức task qua binary semaphore FreeRTOS.
 * - Lưu đệm cường độ dòng lái (`drive_low`: `GPIO_DRIVE_CAP_0` ~5 mA / `GPIO_DRIVE_CAP_2` ~20 mA)
 *   để tránh gọi API cấu hình GPIO lặp lại trên hot-path.
 * - Ma trận kiểm tra chân an toàn riêng cho từng dòng ESP32/S2/S3/C3/C6 và bắt buộc D & S cùng bank 32-bit.
 * - Tính CRC-32 tốc độ cao bằng hàm ROM `esp_rom_crc32_le`.
 */
#include "ds_hal.h"

#if defined(ESP_PLATFORM) && !defined(DS_PROTO_USE_MOCK)

#include <string.h>

#include "driver/gpio.h"
#include "esp_cpu.h"
#include "esp_idf_version.h"
#include "esp_rom_crc.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include "soc/gpio_reg.h"
#include "soc/soc.h"

#if ESP_IDF_VERSION_MAJOR >= 5
#include "esp_private/esp_clk.h"
#endif

/* Trạng thái riêng của từng cổng HAL ESP-IDF, đặt gọn trong `ds_hal_port_t.platform_buf` (64 byte). */
typedef struct {
    portMUX_TYPE      mux;        /* Spinlock FreeRTOS dùng cho vùng găng `portENTER_CRITICAL` */
    SemaphoreHandle_t wake_sem;   /* Binary semaphore đánh thức task từ Wake ISR */
    uint8_t           bank;       /* 0 = GPIO 0..31, 1 = GPIO 32..63 */
    uint8_t           shift_d;    /* Vị trí bit của dây D trong bank 32-bit */
    uint8_t           shift_s;    /* Vị trí bit của dây S trong bank 32-bit */
    uint8_t           crit_held;  /* Cờ theo dõi trạng thái đang giữ critical section */
    uint8_t           isr_added;  /* Cờ đã gắn ISR handler cho 2 chân D và S */
    uint8_t           od_enabled; /* Cờ đang bật chế độ Open-Drain hay không */
    uint8_t           rsvd[2];
} ds_idf_priv_t;

_Static_assert(sizeof(ds_idf_priv_t) <= sizeof(((ds_hal_port_t *)0)->platform_buf),
               "ds_idf_priv_t exceeds ds_hal_port_t.platform_buf");

DS_ALWAYS_INLINE ds_idf_priv_t *idf_priv(ds_hal_port_t *p) {
    return (ds_idf_priv_t *)(void *)p->platform_buf;
}

DS_ALWAYS_INLINE const ds_idf_priv_t *idf_priv_c(const ds_hal_port_t *p) {
    return (const ds_idf_priv_t *)(const void *)p->platform_buf;
}

/* Trình phục vụ ngắt Wake (đặt trong IRAM): kích hoạt khi có cạnh xuống (GPIO_INTR_NEGEDGE)
 * trên D hoặc S và nhả `wake_sem` để đánh thức task đang chờ ở `ds_hal_wait_wake_irq`. */
static void IRAM_ATTR ds_idf_wake_isr(void *arg) {
    ds_hal_port_t *p = (ds_hal_port_t *)arg;
    ds_idf_priv_t *priv = idf_priv(p);
    BaseType_t hpw = pdFALSE;
    if (priv->wake_sem != NULL) {
        xSemaphoreGiveFromISR(priv->wake_sem, &hpw);
        if (hpw == pdTRUE) {
            portYIELD_FROM_ISR();
        }
    }
}

/* Ma trận an toàn chân GPIO cho từng dòng chip ESP32:
 * Chặn các chân strapping/boot, SPI Flash/PSRAM, UART0, USB D+/D- và chân chỉ nhận (input-only). */
bool ds_hal_is_pin_safe(int pin) {
    if (pin < 0) {
        return false;
    }

#if defined(CONFIG_IDF_TARGET_ESP32)
    /* ESP32: chặn boot/strapping (0,2,5,12,15), UART0 (1,3), Flash (6..11), input-only (34..39). */
    if (pin > 33) {
        return false;
    }
    if (pin == 0 || pin == 1 || pin == 2 || pin == 3 ||
        pin == 5 || pin == 12 || pin == 15) {
        return false;
    }
    if (pin >= 6 && pin <= 11) {
        return false;
    }
    return true;
#elif defined(CONFIG_IDF_TARGET_ESP32S2)
    /* ESP32-S2: chặn strapping (0,45), USB (19,20), Flash/PSRAM (26..32), UART0/strapping (>=43). */
    if (pin > 45) {
        return false;
    }
    if (pin == 0 || pin == 19 || pin == 20 || pin >= 43) {
        return false;
    }
    if (pin >= 26 && pin <= 32) {
        return false;
    }
    return true;
#elif defined(CONFIG_IDF_TARGET_ESP32S3)
    /* ESP32-S3: chặn strapping (0,3,45,46), USB (19,20), Flash/PSRAM (26..37), UART0 (43,44), LED (48). */
    if (pin > 48) {
        return false;
    }
    if (pin == 0 || pin == 3 || pin == 19 || pin == 20 ||
        pin == 43 || pin == 44 || pin == 45 || pin == 46 || pin == 48) {
        return false;
    }
    if (pin >= 26 && pin <= 37) {
        return false;
    }
    return true;
#elif defined(CONFIG_IDF_TARGET_ESP32C3)
    /* ESP32-C3: chặn strapping (2,8,9), VDD_SPI/Flash (11..17), USB (18,19), UART0 (20,21). */
    if (pin > 21) {
        return false;
    }
    if (pin == 2 || pin == 8 || pin == 9) {
        return false;
    }
    if (pin >= 11 && pin <= 21) {
        return false;
    }
    return true;
#elif defined(CONFIG_IDF_TARGET_ESP32C6)
    /* ESP32-C6: chặn strapping (8,9,15), USB (12,13), UART0 (16,17), Flash (>=24). */
    if (pin > 30) {
        return false;
    }
    if (pin == 8 || pin == 9 || pin == 12 || pin == 13 ||
        pin == 15 || pin == 16 || pin == 17 || pin >= 24) {
        return false;
    }
    return true;
#else
    return (pin < 32);
#endif
}

/* Kiểm tra hợp lệ cặp chân (D, S): không trùng nhau, đều an toàn và phải nằm cùng 1 bank 32-bit
 * để đọc đồng thời cả 2 dây trong một lệnh REG_READ duy nhất (atomic sampling). */
ds_err_t ds_hal_validate_pins(int pin_d, int pin_s) {
    if (pin_d == pin_s) {
        return DS_ERR_UNSAFE_PIN;
    }
    if (!ds_hal_is_pin_safe(pin_d) || !ds_hal_is_pin_safe(pin_s)) {
        return DS_ERR_UNSAFE_PIN;
    }
    /* Cả 2 dây bắt buộc thuộc cùng bank GPIO 32-bit (0..31 hoặc 32..63) để lấy mẫu nguyên tử. */
    if ((pin_d < 32) != (pin_s < 32)) {
        return DS_ERR_UNSAFE_PIN;
    }
    return DS_OK;
}

/* Lấy tần số CPU hiện tại tính bằng MHz (dùng `esp_clk_cpu_freq` trên IDF v5+). */
uint32_t ds_hal_cpu_freq_mhz(void) {
#if ESP_IDF_VERSION_MAJOR >= 5
    uint32_t hz = (uint32_t)esp_clk_cpu_freq();
    if (hz >= 1000000U) {
        return (hz + 500000U) / 1000000U;
    }
#endif
    uint32_t mhz = esp_rom_get_cpu_ticks_per_us();
    return (mhz > 0U) ? mhz : 160U;
}

/* Xác định bậc tốc độ tối đa an toàn tương ứng với xung nhịp CPU. */
uint32_t ds_hal_us_to_cycles(uint32_t us) {
    return (uint32_t)((uint64_t)us * (uint64_t)ds_hal_cpu_freq_mhz());
}

uint32_t ds_hal_ns_to_cycles(uint32_t ns) {
    uint32_t mhz = ds_hal_cpu_freq_mhz();
    return (uint32_t)(((uint64_t)ns * (uint64_t)mhz + 500ULL) / 1000ULL);
}

/* Chọn cường độ dòng lái pad GPIO:
 * - `drive_low != 0`: GPIO_DRIVE_CAP_0 (~5 mA) giảm overshoot/EMI ở tốc độ thấp.
 * - `drive_low == 0`: GPIO_DRIVE_CAP_2 (~20 mA) cho cạnh lên/xuống sắc ở tốc độ cao. */
static void ds_idf_set_drive_cap(int pin, uint8_t drive_low) {
    gpio_drive_cap_t cap = (drive_low != 0U) ? GPIO_DRIVE_CAP_0 : GPIO_DRIVE_CAP_2;
    (void)gpio_set_drive_capability((gpio_num_t)pin, cap);
}

/* Khởi tạo cổng HAL: kiểm tra chân, cấu hình IDLE an toàn (INPUT + PULL-UP), nạp trước chốt
 * ngõ ra (1,1), đặt dòng lái ~5 mA và cài đặt Wake ISR nếu `with_wake_isr == true`. */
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
    ds_idf_priv_t *priv = idf_priv(p);

    priv->bank = (pin_d >= 32) ? 1U : 0U;
    priv->shift_d = (uint8_t)(pin_d - (priv->bank * 32));
    priv->shift_s = (uint8_t)(pin_s - (priv->bank * 32));

    p->pin_d = pin_d;
    p->pin_s = pin_s;
    p->mask_d = (1UL << priv->shift_d);
    p->mask_s = (1UL << priv->shift_s);
#if defined(GPIO_IN1_REG) && defined(GPIO_OUT1_W1TS_REG) && defined(GPIO_OUT1_W1TC_REG)
    if (priv->bank != 0U) {
        p->reg_in = (volatile const uint32_t *)(uintptr_t)GPIO_IN1_REG;
        p->reg_w1ts = (volatile uint32_t *)(uintptr_t)GPIO_OUT1_W1TS_REG;
        p->reg_w1tc = (volatile uint32_t *)(uintptr_t)GPIO_OUT1_W1TC_REG;
    } else
#endif
    {
        p->reg_in = (volatile const uint32_t *)(uintptr_t)GPIO_IN_REG;
        p->reg_w1ts = (volatile uint32_t *)(uintptr_t)GPIO_OUT_W1TS_REG;
        p->reg_w1tc = (volatile uint32_t *)(uintptr_t)GPIO_OUT_W1TC_REG;
    }
    p->cpu_mhz = ds_hal_cpu_freq_mhz();
    p->drive_low = 1U; /* Khởi động ở mức dòng lái thấp an toàn (~5 mA) theo safety_rule.md */
    p->is_rx = with_wake_isr ? 1U : 0U;
    portMUX_INITIALIZE(&priv->mux);

    /* Cấu hình trạng thái IDLE an toàn: INPUT + PULL-UP nội, tắt ngõ ra. */
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << pin_d) | (1ULL << pin_s),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&io) != ESP_OK) {
        return DS_ERR_ARG;
    }

    /* Nạp trước chốt ngõ ra lên mức HIGH (1,1) trước mọi lần bật output sau này để tránh glitch. */
    (void)gpio_set_level((gpio_num_t)pin_d, 1);
    (void)gpio_set_level((gpio_num_t)pin_s, 1);
    ds_idf_set_drive_cap(pin_d, 1U);
    ds_idf_set_drive_cap(pin_s, 1U);

    if (with_wake_isr) {
        priv->wake_sem = xSemaphoreCreateBinary();
        if (priv->wake_sem == NULL) {
            return DS_ERR_NO_MEM;
        }
        esp_err_t ierr = gpio_install_isr_service(ESP_INTR_FLAG_IRAM);
        if (ierr != ESP_OK && ierr != ESP_ERR_INVALID_STATE) {
            vSemaphoreDelete(priv->wake_sem);
            priv->wake_sem = NULL;
            return DS_ERR_ARG;
        }
        if (gpio_isr_handler_add((gpio_num_t)pin_d, ds_idf_wake_isr, p) != ESP_OK ||
            gpio_isr_handler_add((gpio_num_t)pin_s, ds_idf_wake_isr, p) != ESP_OK) {
            (void)gpio_isr_handler_remove((gpio_num_t)pin_d);
            (void)gpio_isr_handler_remove((gpio_num_t)pin_s);
            vSemaphoreDelete(priv->wake_sem);
            priv->wake_sem = NULL;
            return DS_ERR_ARG;
        }
        /* Cấu hình sẵn ngắt cạnh xuống NEGEDGE; khi chờ Wake chỉ cần bật/tắt `gpio_intr_enable/disable`. */
        (void)gpio_set_intr_type((gpio_num_t)pin_d, GPIO_INTR_NEGEDGE);
        (void)gpio_set_intr_type((gpio_num_t)pin_s, GPIO_INTR_NEGEDGE);
        (void)gpio_intr_disable((gpio_num_t)pin_d);
        (void)gpio_intr_disable((gpio_num_t)pin_s);
        priv->isr_added = 1U;
    }

    p->initialized = 1U;
    return DS_OK;
}

/* Hủy khởi tạo cổng HAL: nhả bus, gỡ Wake ISR, xóa semaphore, thoát critical section nếu còn giữ
 * và trả 2 chân về trạng thái INPUT + PULL-UP an toàn. */
void ds_hal_port_deinit(ds_hal_port_t *p) {
    if (p == NULL || p->initialized == 0U) {
        return;
    }
    ds_idf_priv_t *priv = idf_priv(p);

    ds_hal_bus_release(p);

    (void)gpio_set_intr_type((gpio_num_t)p->pin_d, GPIO_INTR_DISABLE);
    (void)gpio_set_intr_type((gpio_num_t)p->pin_s, GPIO_INTR_DISABLE);
    if (priv->isr_added != 0U) {
        (void)gpio_isr_handler_remove((gpio_num_t)p->pin_d);
        (void)gpio_isr_handler_remove((gpio_num_t)p->pin_s);
        priv->isr_added = 0U;
    }
    if (priv->wake_sem != NULL) {
        vSemaphoreDelete(priv->wake_sem);
        priv->wake_sem = NULL;
    }
    if (priv->crit_held != 0U) {
        portEXIT_CRITICAL(&priv->mux);
        priv->crit_held = 0U;
    }

    gpio_config_t io = {
        .pin_bit_mask = (1ULL << p->pin_d) | (1ULL << p->pin_s),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    (void)gpio_config(&io);
    p->initialized = 0U;
}

/* Chiếm quyền phát bus bằng thanh ghi nguyên tử W1TS (dual-core safe, không RMW):
 * BẮT BUỘC nạp trước (1,1) vào OUT_W1TS TRƯỚC KHI bật ENABLE_W1TS để chuyển hướng 0 glitch. */
void DS_IRAM_ATTR ds_hal_bus_acquire_tx(ds_hal_port_t *p) {
    const ds_idf_priv_t *priv = idf_priv_c(p);
    uint32_t mask = p->mask_d | p->mask_s;
#if defined(GPIO_OUT1_W1TS_REG)
    if (priv->bank != 0U) {
        /* Nạp trước (1,1) TRƯỚC KHI bật ngõ ra (0 glitch). */
        REG_WRITE(GPIO_OUT1_W1TS_REG, mask);
        REG_WRITE(GPIO_ENABLE1_W1TS_REG, mask);
        return;
    }
#else
    (void)priv;
#endif
    REG_WRITE(GPIO_OUT_W1TS_REG, mask);
    REG_WRITE(GPIO_ENABLE_W1TS_REG, mask);
}

/* Nhả quyền phát bus về INPUT + PULL-UP bằng thanh ghi nguyên tử ENABLE_W1TC (không RMW). */
void DS_IRAM_ATTR ds_hal_bus_release(ds_hal_port_t *p) {
    const ds_idf_priv_t *priv = idf_priv_c(p);
    uint32_t mask = p->mask_d | p->mask_s;
#if defined(GPIO_ENABLE1_W1TC_REG)
    if (priv->bank != 0U) {
        REG_WRITE(GPIO_ENABLE1_W1TC_REG, mask);
        return;
    }
#else
    (void)priv;
#endif
    REG_WRITE(GPIO_ENABLE_W1TC_REG, mask);
}

/* Chuyển đổi chế độ Open-Drain (dùng cho thử nghiệm/an toàn bus) hoặc trả về INPUT + PULL-UP. */
void ds_hal_bus_set_opendrain(ds_hal_port_t *p, bool enable) {
    if (p == NULL || p->initialized == 0U) {
        return;
    }
    ds_idf_priv_t *priv = idf_priv(p);
    gpio_mode_t mode = enable ? GPIO_MODE_INPUT_OUTPUT_OD : GPIO_MODE_INPUT;
    /* Nạp trước mức HIGH để chế độ Open-Drain nhả sạch về pull-up. */
    (void)gpio_set_level((gpio_num_t)p->pin_d, 1);
    (void)gpio_set_level((gpio_num_t)p->pin_s, 1);
    (void)gpio_set_direction((gpio_num_t)p->pin_d, mode);
    (void)gpio_set_direction((gpio_num_t)p->pin_s, mode);
    (void)gpio_pullup_en((gpio_num_t)p->pin_d);
    (void)gpio_pullup_en((gpio_num_t)p->pin_s);
    priv->od_enabled = enable ? 1U : 0U;
}

/* Đọc đồng thời cặp dây (D, S) từ 1 thanh ghi bank 32-bit duy nhất: bit 0 = D, bit 1 = S. */
uint8_t DS_IRAM_ATTR ds_hal_read_pair(const ds_hal_port_t *p) {
    const ds_idf_priv_t *priv = idf_priv_c(p);
    uint32_t raw;
#if defined(GPIO_IN1_REG)
    if (priv->bank != 0U) {
        raw = REG_READ(GPIO_IN1_REG);
    } else {
        raw = REG_READ(GPIO_IN_REG);
    }
#else
    raw = REG_READ(GPIO_IN_REG);
#endif
    uint32_t d = (raw >> priv->shift_d) & 1U;
    uint32_t s = (raw >> priv->shift_s) & 1U;
    return (uint8_t)(d | (s << 1));
}

/* Ghi cặp dây (D, S) bằng thanh ghi nguyên tử W1TS (đặt bit 1) và W1TC (xóa bit 0).
 * An toàn đa nhân (dual-core safe), không có thao tác đọc-sửa-ghi (zero RMW). */
void DS_IRAM_ATTR ds_hal_write_pair(const ds_hal_port_t *p, uint8_t d, uint8_t s) {
    const ds_idf_priv_t *priv = idf_priv_c(p);
    uint32_t set_m = (d ? p->mask_d : 0U) | (s ? p->mask_s : 0U);
    uint32_t clr_m = (d ? 0U : p->mask_d) | (s ? 0U : p->mask_s);
#if defined(GPIO_OUT1_W1TS_REG)
    if (priv->bank != 0U) {
        if (set_m != 0U) {
            REG_WRITE(GPIO_OUT1_W1TS_REG, set_m);
        }
        if (clr_m != 0U) {
            REG_WRITE(GPIO_OUT1_W1TC_REG, clr_m);
        }
        return;
    }
#else
    (void)priv;
#endif
    if (set_m != 0U) {
        REG_WRITE(GPIO_OUT_W1TS_REG, set_m);
    }
    if (clr_m != 0U) {
        REG_WRITE(GPIO_OUT_W1TC_REG, clr_m);
    }
}

/* Bộ nhớ đệm cường độ dòng lái (5 mA / 20 mA): chỉ gọi API `gpio_set_drive_capability`
 * khi mức `drive_low` thực sự thay đổi, tránh overhead mỗi khung. */
void DS_IRAM_ATTR ds_hal_set_drive_if_changed(ds_hal_port_t *p, uint8_t drive_low) {
    uint8_t want = (drive_low != 0U) ? 1U : 0U;
    if (p->drive_low == want) {
        return;
    }
    ds_idf_set_drive_cap(p->pin_d, want);
    ds_idf_set_drive_cap(p->pin_s, want);
    p->drive_low = want;
}

/* Vào vùng găng FreeRTOS (chặn ngắt + spinlock đa nhân); có cờ `crit_held` chống lồng nhau. */
void DS_IRAM_ATTR ds_hal_crit_enter(ds_hal_port_t *p) {
    ds_idf_priv_t *priv = idf_priv(p);
    if (priv->crit_held == 0U) {
        portENTER_CRITICAL(&priv->mux);
        priv->crit_held = 1U;
    }
}

/* Thoát vùng găng FreeRTOS. */
void DS_IRAM_ATTR ds_hal_crit_exit(ds_hal_port_t *p) {
    ds_idf_priv_t *priv = idf_priv(p);
    if (priv->crit_held != 0U) {
        priv->crit_held = 0U;
        portEXIT_CRITICAL(&priv->mux);
    }
}

/* Đọc bộ đếm chu kỳ CPU 32-bit (CCOUNT / mcycle). */
uint32_t DS_IRAM_ATTR ds_hal_get_cycles(void) {
    return (uint32_t)esp_cpu_get_cycle_count();
}

/* Chờ bận đến đúng mốc chu kỳ `target_cycles` dùng hiệu có dấu an toàn tràn 32-bit (wrap-safe). */
void DS_IRAM_ATTR ds_hal_wait_until(uint32_t target_cycles) {
    while ((int32_t)(ds_hal_get_cycles() - target_cycles) < 0) {
        /* chờ bận an toàn tràn số 32-bit */
    }
}

void DS_IRAM_ATTR ds_hal_delay_us(uint32_t us) {
    esp_rom_delay_us(us);
}

void ds_hal_sleep_ms(uint32_t ms) {
    if (ms == 0U) {
        taskYIELD();
        return;
    }
    TickType_t ticks = pdMS_TO_TICKS(ms);
    if (ticks == 0) {
        ticks = 1;
    }
    vTaskDelay(ticks);
}

int64_t DS_IRAM_ATTR ds_hal_time_us(void) {
    return esp_timer_get_time();
}

uint32_t ds_hal_time_ms(void) {
    return (uint32_t)(esp_timer_get_time() / 1000LL);
}

/* Chờ sự kiện kéo xuống trên bus bằng ngắt cạnh xuống `GPIO_INTR_NEGEDGE` + binary semaphore
 * (không đốt CPU khi ở RX_IDLE); tự động tắt ngắt sau khi tỉnh dậy hoặc hết `timeout_ms`. */
bool ds_hal_wait_wake_irq(ds_hal_port_t *p, uint32_t timeout_ms) {
    if (p == NULL || p->initialized == 0U) {
        return false;
    }
    ds_idf_priv_t *priv = idf_priv(p);

    if (ds_hal_read_pair(p) != 0x03U) {
        return true;
    }
    if (priv->wake_sem == NULL) {
        /* Phương án dự phòng bằng polling nếu cổng được khởi tạo không có Wake ISR. */
        int64_t deadline = ds_hal_time_us() + (int64_t)timeout_ms * 1000LL;
        while (ds_hal_time_us() < deadline) {
            if (ds_hal_read_pair(p) != 0x03U) {
                return true;
            }
            ds_hal_sleep_ms(1U);
        }
        return false;
    }

    (void)xSemaphoreTake(priv->wake_sem, 0);
    /* Luôn bảo đảm đã cài kiểu ngắt NEGEDGE phòng trường hợp ứng dụng vừa gọi lại gpio_config(IDLE). */
    (void)gpio_set_intr_type((gpio_num_t)p->pin_d, GPIO_INTR_NEGEDGE);
    (void)gpio_set_intr_type((gpio_num_t)p->pin_s, GPIO_INTR_NEGEDGE);
    (void)gpio_intr_enable((gpio_num_t)p->pin_d);
    (void)gpio_intr_enable((gpio_num_t)p->pin_s);

    bool woken = false;
    if (ds_hal_read_pair(p) != 0x03U) {
        /* Kiểm tra lại sau khi bật ngắt để tránh race condition nếu bus vừa xuống trước đó. */
        woken = true;
    } else {
        TickType_t ticks = pdMS_TO_TICKS(timeout_ms);
        if (timeout_ms > 0U && ticks == 0) {
            ticks = 1;
        }
        woken = (xSemaphoreTake(priv->wake_sem, ticks) == pdTRUE);
    }

    (void)gpio_intr_disable((gpio_num_t)p->pin_d);
    (void)gpio_intr_disable((gpio_num_t)p->pin_s);
    return woken;
}

/* Tính CRC-32 (IEEE 802.3 little-endian) dùng hàm ROM phần cứng của ESP-IDF. */
uint32_t ds_hal_crc32_le(uint32_t crc, const uint8_t *buf, size_t len) {
    if (buf == NULL || len == 0U) {
        return crc;
    }
    return esp_rom_crc32_le(crc, buf, (uint32_t)len);
}

#endif /* defined(ESP_PLATFORM) && !defined(DS_PROTO_USE_MOCK) */
