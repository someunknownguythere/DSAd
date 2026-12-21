#include "ds_hal.h"

#if defined(ESP8266) && !defined(DS_PROTO_USE_MOCK)

#include <string.h>

#include "c_types.h"
#include "esp8266_peri.h"
#include "ets_sys.h"
#include "osapi.h"
#include "user_interface.h"

/* Xtensa interrupt level helpers provided by Arduino ESP8266 core. */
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

typedef struct {
    uint32_t saved_ps;
    uint32_t last_t32;
    uint32_t hi_t32;
    uint8_t  crit_held;
    uint8_t  od_enabled;
    uint8_t  rsvd[2];
} ds_esp8266_priv_t;

_Static_assert(sizeof(ds_esp8266_priv_t) <= sizeof(((ds_hal_port_t *)0)->platform_buf),
               "ds_esp8266_priv_t exceeds ds_hal_port_t.platform_buf");

DS_ALWAYS_INLINE ds_esp8266_priv_t *esp8266_priv(ds_hal_port_t *p) {
    return (ds_esp8266_priv_t *)(void *)p->platform_buf;
}

/* Cached CPU frequency (MHz) and WDT guard to avoid Flash calls in hot-path. */
static uint32_t s_cpu_freq_mhz = 0U;
static uint32_t s_last_wdt_feed_us = 0U;
static volatile uint8_t s_in_crit = 0U;

static void ds_esp8266_cfg_input_pullup(uint8_t pin) {
    uint32_t mask = (1UL << pin);
    GPEC = mask;
    GPF(pin) = GPFFS(GPFFS_GPIO(pin)) | (1UL << GPFPU);
    GPC(pin) = (GPC(pin) & (0xFUL << GPCI)) | (1UL << GPCD);
}

bool ds_hal_is_pin_safe(int pin) {
    /* GPIO 16 is RTC domain (no internal pull-up / standard mux) -> BLOCKED. */
    if (pin < 0 || pin > 15) {
        return false;
    }
    /* Reject SPI Flash (6..11), UART0 (1,3), boot strapping (0,2,15). */
    if (pin == 0 || pin == 1 || pin == 2 || pin == 3 || pin == 15) {
        return false;
    }
    if (pin >= 6 && pin <= 11) {
        return false;
    }
    /* Safe pins: GPIO 4 (D2), 5 (D1), 12 (D6), 13 (D7), 14 (D5). */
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

uint32_t ds_hal_cpu_freq_mhz(void) {
    if (s_cpu_freq_mhz == 0U) {
        uint32_t mhz = (uint32_t)system_get_cpu_freq();
        s_cpu_freq_mhz = (mhz > 0U) ? mhz : 160U;
    }
    return s_cpu_freq_mhz;
}

uint8_t ds_hal_max_supported_rate(void) {
    uint32_t mhz = ds_hal_cpu_freq_mhz();
    if (mhz >= 160U) {
        return 3U; /* RATE 3 (125 kbps, T_hold=8.0 us) proven 0-err on LX106 @ 160 MHz */
    }
    return 2U;     /* RATE 2 (80 kbps, T_hold=12.5 us) @ 80 MHz */
}

uint32_t ds_hal_us_to_cycles(uint32_t us) {
    return (uint32_t)((uint64_t)us * (uint64_t)ds_hal_cpu_freq_mhz());
}

uint32_t ds_hal_ns_to_cycles(uint32_t ns) {
    uint32_t mhz = ds_hal_cpu_freq_mhz();
    return (uint32_t)(((uint64_t)ns * (uint64_t)mhz + 500ULL) / 1000ULL);
}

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

    /* Safe IDLE: INPUT + PULL-UP, preload output latches to (1,1). */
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

void DS_IRAM_ATTR ds_hal_bus_acquire_tx(ds_hal_port_t *p) {
    uint32_t mask = p->mask_d | p->mask_s;
    /* Preload (1,1) BEFORE switching to push-pull output (zero glitch). */
    GPOS = mask;
    GPC((uint8_t)p->pin_d) &= ~(1UL << GPCD);
    GPC((uint8_t)p->pin_s) &= ~(1UL << GPCD);
    GPES = mask;
}

void DS_IRAM_ATTR ds_hal_bus_release(ds_hal_port_t *p) {
    uint32_t mask = p->mask_d | p->mask_s;
    GPEC = mask;
    GPC((uint8_t)p->pin_d) |= (1UL << GPCD);
    GPC((uint8_t)p->pin_s) |= (1UL << GPCD);
}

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

uint8_t DS_IRAM_ATTR ds_hal_read_pair(const ds_hal_port_t *p) {
    uint32_t raw = GPI;
    uint32_t d = (raw >> (uint32_t)p->pin_d) & 1U;
    uint32_t s = (raw >> (uint32_t)p->pin_s) & 1U;
    return (uint8_t)(d | (s << 1));
}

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
    /* No-op on ESP8266 (fixed ~12 mA pad drive). */
    p->drive_low = (drive_low != 0U) ? 1U : 0U;
}

void DS_IRAM_ATTR ds_hal_crit_enter(ds_hal_port_t *p) {
    ds_esp8266_priv_t *priv = esp8266_priv(p);
    if (priv->crit_held == 0U) {
        priv->saved_ps = xt_rsil(15);
        priv->crit_held = 1U;
        s_in_crit = 1U;
    }
}

void DS_IRAM_ATTR ds_hal_crit_exit(ds_hal_port_t *p) {
    ds_esp8266_priv_t *priv = esp8266_priv(p);
    if (priv->crit_held != 0U) {
        uint32_t ps = priv->saved_ps;
        priv->crit_held = 0U;
        s_in_crit = 0U;
        xt_wsr_ps(ps);
    }
}

uint32_t DS_IRAM_ATTR ds_hal_get_cycles(void) {
    uint32_t ccount;
    __asm__ __volatile__("rsr %0, ccount" : "=a"(ccount));
    return ccount;
}

void DS_IRAM_ATTR ds_hal_wait_until(uint32_t target_cycles) {
    while ((int32_t)(ds_hal_get_cycles() - target_cycles) < 0) {
        /* wrap-safe signed delta busy-wait */
    }
}

void DS_IRAM_ATTR ds_hal_delay_us(uint32_t us) {
    uint32_t start = ds_hal_get_cycles();
    uint32_t ticks = us * ds_hal_cpu_freq_mhz();
    ds_hal_wait_until(start + ticks);
}

void ds_hal_sleep_ms(uint32_t ms) {
    for (uint32_t i = 0U; i < ms; i++) {
        os_delay_us(1000U);
        system_soft_wdt_feed();
    }
}

/* Extend 32-bit system_get_time() to monotonic 64-bit microseconds. */
static uint32_t s_time_last32 = 0U;
static uint32_t s_time_hi32 = 0U;

int64_t DS_IRAM_ATTR ds_hal_time_us(void) {
    uint32_t now = system_get_time();
    if (now < s_time_last32) {
        s_time_hi32++;
    }
    s_time_last32 = now;
    /* Feed ESP8266 Soft WDT periodically during non-critical polling loops
     * (e.g. RX_STATE_WAIT_DATA / RX_STATE_WAIT_SYNC up to 2000 ms). */
    if (s_in_crit == 0U && (uint32_t)(now - s_last_wdt_feed_us) >= 20000U) {
        s_last_wdt_feed_us = now;
        system_soft_wdt_feed();
    }
    return (int64_t)(((uint64_t)s_time_hi32 << 32) | (uint64_t)now);
}

uint32_t ds_hal_time_ms(void) {
    return (uint32_t)(ds_hal_time_us() / 1000LL);
}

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
