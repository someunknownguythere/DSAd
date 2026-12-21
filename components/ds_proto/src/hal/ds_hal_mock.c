#include "ds_hal.h"

#ifdef DS_PROTO_USE_MOCK

#include <string.h>

/* Simulated 2-wire bus state in RAM (only compiled when DS_PROTO_USE_MOCK). */
typedef struct {
    bool     active;
    bool     out_en;
    bool     od_en;
    uint8_t  out_d;
    uint8_t  out_s;
    uint8_t  crit_held;
} ds_mock_ep_t;

typedef struct {
    ds_mock_ep_t     ep[2];
    uint32_t         cpu_freq_mhz;
    uint8_t          max_rate_id;
    uint64_t         time_ns;
    int64_t          time_us_cached;
    uint32_t         cycles_cached;
    uint32_t         contention_count;
    uint32_t         glitch_injected;
    bool             wire_open_d;
    bool             wire_open_s;
    bool             wire_disconnect;
    bool             wire_short_gnd;
    bool             wake_active;
    uint64_t         wake_end_ns;
    ds_mock_fault_t  fault;
    uint32_t         fault_target_frame;
    uint32_t         fault_param;
    uint32_t         next_flip_bit;
    bool             next_flip_armed;
    uint32_t         glitch_pulse_left;
    uint8_t          glitch_saved_pair;
    uint32_t         frame_counter;
    void           (*step_cb)(void *ctx);
    void            *step_ctx;
    uint8_t          next_ep_id;
} ds_mock_bus_t;

static ds_mock_bus_t s_bus;

static void mock_sync_clock_cache(void) {
    uint32_t mhz = (s_bus.cpu_freq_mhz > 0U) ? s_bus.cpu_freq_mhz : 240U;
    s_bus.time_us_cached = (int64_t)(s_bus.time_ns / 1000ULL);
    s_bus.cycles_cached = (uint32_t)((s_bus.time_ns * (uint64_t)mhz) / 1000ULL);
}

static void mock_add_ns(uint64_t ns) {
    s_bus.time_ns += ns;
    mock_sync_clock_cache();
}

static void mock_ensure_defaults(void) {
    if (s_bus.cpu_freq_mhz == 0U) {
        s_bus.cpu_freq_mhz = 240U;
    }
    if (s_bus.max_rate_id == 0U) {
        s_bus.max_rate_id = (uint8_t)(DS_RATE_COUNT - 1U);
    }
}

static void mock_check_contention(void) {
    const ds_mock_ep_t *a = &s_bus.ep[0];
    const ds_mock_ep_t *b = &s_bus.ep[1];
    if (!a->active || !b->active || !a->out_en || !b->out_en) {
        return;
    }
    /* Open-drain cannot cause push-pull short unless opposite push-pull. */
    if (a->od_en && b->od_en) {
        return;
    }
    if (a->out_d != b->out_d || a->out_s != b->out_s) {
        s_bus.contention_count++;
    }
}

static uint8_t mock_resolve_bus(void) {
    if (s_bus.wire_short_gnd) {
        return 0x00U;
    }
    if (s_bus.wake_active && s_bus.time_ns < s_bus.wake_end_ns) {
        return 0x00U;
    }
    if (s_bus.wake_active && s_bus.time_ns >= s_bus.wake_end_ns) {
        s_bus.wake_active = false;
    }
    if (s_bus.wire_disconnect) {
        return 0x03U;
    }

    uint8_t d = 1U;
    uint8_t s = 1U;
    for (int i = 0; i < 2; i++) {
        const ds_mock_ep_t *e = &s_bus.ep[i];
        if (e->active && e->out_en) {
            if (e->out_d == 0U) {
                d = 0U;
            }
            if (e->out_s == 0U) {
                s = 0U;
            }
        }
    }
    if (s_bus.wire_open_d) {
        d = 1U;
    }
    if (s_bus.wire_open_s) {
        s = 1U;
    }
    return (uint8_t)(d | (s << 1));
}

void ds_hal_mock_reset(void) {
    memset(&s_bus, 0, sizeof(s_bus));
    s_bus.cpu_freq_mhz = 240U;
    s_bus.max_rate_id = (uint8_t)(DS_RATE_COUNT - 1U);
}

void ds_hal_mock_set_cpu_freq_mhz(uint32_t mhz) {
    s_bus.cpu_freq_mhz = (mhz > 0U) ? mhz : 240U;
    mock_sync_clock_cache();
}

void ds_hal_mock_set_max_rate(uint8_t max_rate_id) {
    if (max_rate_id >= DS_RATE_COUNT) {
        max_rate_id = (uint8_t)(DS_RATE_COUNT - 1U);
    }
    s_bus.max_rate_id = max_rate_id;
}

void ds_hal_mock_set_fault(ds_mock_fault_t fault, uint32_t target_frame_idx,
                           uint32_t param) {
    s_bus.fault = fault;
    s_bus.fault_target_frame = target_frame_idx;
    s_bus.fault_param = param;
    if (fault == DS_MOCK_FAULT_WIRE_OPEN_D) {
        s_bus.wire_open_d = true;
    } else if (fault == DS_MOCK_FAULT_WIRE_OPEN_S) {
        s_bus.wire_open_s = true;
    } else if (fault == DS_MOCK_FAULT_WIRE_DISCONNECT) {
        s_bus.wire_disconnect = true;
    } else if (fault == DS_MOCK_FAULT_WIRE_SHORT_GND) {
        s_bus.wire_short_gnd = true;
    } else if (fault == DS_MOCK_FAULT_WAKE_INJECT) {
        ds_hal_mock_inject_wake(param);
    } else if (fault == DS_MOCK_FAULT_GLITCH) {
        s_bus.glitch_pulse_left = (param > 0U) ? param : 1U;
        s_bus.glitch_saved_pair = mock_resolve_bus();
    }
}

void ds_hal_mock_clear_faults(void) {
    s_bus.fault = DS_MOCK_FAULT_NONE;
    s_bus.fault_target_frame = 0U;
    s_bus.fault_param = 0U;
    s_bus.wire_open_d = false;
    s_bus.wire_open_s = false;
    s_bus.wire_disconnect = false;
    s_bus.wire_short_gnd = false;
    s_bus.wake_active = false;
    s_bus.next_flip_armed = false;
    s_bus.glitch_pulse_left = 0U;
}

void ds_hal_mock_set_wire_open(bool d_open, bool s_open) {
    s_bus.wire_open_d = d_open;
    s_bus.wire_open_s = s_open;
}

void ds_hal_mock_inject_wake(uint32_t width_us) {
    s_bus.wake_active = true;
    s_bus.wake_end_ns = s_bus.time_ns + (uint64_t)width_us * 1000ULL;
}

void ds_hal_mock_inject_bit_flip_next(uint32_t bit_index) {
    s_bus.next_flip_armed = true;
    s_bus.next_flip_bit = bit_index;
}

void ds_hal_mock_advance_time_us(uint32_t us) {
    mock_add_ns((uint64_t)us * 1000ULL);
}

void ds_hal_mock_set_step_cb(void (*cb)(void *ctx), void *ctx) {
    s_bus.step_cb = cb;
    s_bus.step_ctx = ctx;
}

uint32_t ds_hal_mock_get_contention_count(void) {
    return s_bus.contention_count;
}

uint32_t ds_hal_mock_get_glitch_injected(void) {
    return s_bus.glitch_injected;
}

bool ds_hal_is_pin_safe(int pin) {
    /* Mirror ESP32-WROOM-32 pin safety rules for UT-05. */
    if (pin < 0 || pin > 33) {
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
}

ds_err_t ds_hal_validate_pins(int pin_d, int pin_s) {
    if (pin_d == pin_s) {
        return DS_ERR_UNSAFE_PIN;
    }
    if (!ds_hal_is_pin_safe(pin_d) || !ds_hal_is_pin_safe(pin_s)) {
        return DS_ERR_UNSAFE_PIN;
    }
    if ((pin_d < 32) != (pin_s < 32)) {
        return DS_ERR_UNSAFE_PIN;
    }
    return DS_OK;
}

uint32_t ds_hal_cpu_freq_mhz(void) {
    mock_ensure_defaults();
    return s_bus.cpu_freq_mhz;
}

uint8_t ds_hal_max_supported_rate(void) {
    mock_ensure_defaults();
    return s_bus.max_rate_id;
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
    mock_ensure_defaults();
    memset(p, 0, sizeof(*p));

    uint8_t id = with_wake_isr ? 1U : 0U;
    if (s_bus.ep[id].active) {
        id = (uint8_t)((s_bus.next_ep_id++) & 1U);
    }

    p->pin_d = pin_d;
    p->pin_s = pin_s;
    p->mask_d = (1UL << (uint32_t)(pin_d & 31));
    p->mask_s = (1UL << (uint32_t)(pin_s & 31));
    p->drive_low = 1U;
    p->is_rx = with_wake_isr ? 1U : 0U;
    p->endpoint_id = id;
    p->initialized = 1U;

    s_bus.ep[id].active = true;
    s_bus.ep[id].out_en = false;
    s_bus.ep[id].od_en = false;
    s_bus.ep[id].out_d = 1U;
    s_bus.ep[id].out_s = 1U;
    s_bus.ep[id].crit_held = 0U;
    return DS_OK;
}

void ds_hal_port_deinit(ds_hal_port_t *p) {
    if (p == NULL || p->initialized == 0U) {
        return;
    }
    ds_hal_bus_release(p);
    s_bus.ep[p->endpoint_id & 1U].active = false;
    p->initialized = 0U;
}

void ds_hal_bus_acquire_tx(ds_hal_port_t *p) {
    ds_mock_ep_t *e = &s_bus.ep[p->endpoint_id & 1U];
    /* Preload (1,1) BEFORE enabling output. */
    e->out_d = 1U;
    e->out_s = 1U;
    e->out_en = true;
    mock_check_contention();
}

void ds_hal_bus_release(ds_hal_port_t *p) {
    ds_mock_ep_t *e = &s_bus.ep[p->endpoint_id & 1U];
    e->out_en = false;
    e->out_d = 1U;
    e->out_s = 1U;
}

void ds_hal_bus_set_opendrain(ds_hal_port_t *p, bool enable) {
    ds_mock_ep_t *e = &s_bus.ep[p->endpoint_id & 1U];
    e->od_en = enable;
    e->out_d = 1U;
    e->out_s = 1U;
    e->out_en = enable;
}

uint8_t ds_hal_read_pair(const ds_hal_port_t *p) {
    (void)p;
    /* Advance simulated clock (200 ns/poll: 3 samples per RATE 11 bit, 4x faster). */
    mock_add_ns(200ULL);
    if (s_bus.step_cb != NULL) {
        s_bus.step_cb(s_bus.step_ctx);
    }

    if (s_bus.glitch_pulse_left > 0U) {
        s_bus.glitch_pulse_left--;
        s_bus.glitch_injected++;
        return (uint8_t)(s_bus.glitch_saved_pair ^ 0x01U);
    }
    return mock_resolve_bus();
}

void ds_hal_write_pair(const ds_hal_port_t *p, uint8_t d, uint8_t s) {
    ds_mock_ep_t *e = &s_bus.ep[p->endpoint_id & 1U];
    e->out_d = d ? 1U : 0U;
    e->out_s = s ? 1U : 0U;
    mock_check_contention();
    if (s_bus.step_cb != NULL) {
        s_bus.step_cb(s_bus.step_ctx);
    }
}

void ds_hal_set_drive_if_changed(ds_hal_port_t *p, uint8_t drive_low) {
    p->drive_low = (drive_low != 0U) ? 1U : 0U;
}

void ds_hal_crit_enter(ds_hal_port_t *p) {
    s_bus.ep[p->endpoint_id & 1U].crit_held = 1U;
}

void ds_hal_crit_exit(ds_hal_port_t *p) {
    s_bus.ep[p->endpoint_id & 1U].crit_held = 0U;
}

uint32_t ds_hal_get_cycles(void) {
    return s_bus.cycles_cached;
}

void ds_hal_wait_until(uint32_t target_cycles) {
    uint32_t mhz = ds_hal_cpu_freq_mhz();
    int32_t delta = (int32_t)(target_cycles - s_bus.cycles_cached);
    if (delta > 0) {
        mock_add_ns(((uint64_t)(uint32_t)delta * 1000ULL + (mhz - 1U)) / mhz);
    }
    if (s_bus.step_cb != NULL) {
        s_bus.step_cb(s_bus.step_ctx);
    }
}

void ds_hal_delay_us(uint32_t us) {
    mock_add_ns((uint64_t)us * 1000ULL);
    if (s_bus.step_cb != NULL) {
        s_bus.step_cb(s_bus.step_ctx);
    }
}

void ds_hal_sleep_ms(uint32_t ms) {
    mock_add_ns((uint64_t)ms * 1000000ULL);
    if (s_bus.step_cb != NULL) {
        s_bus.step_cb(s_bus.step_ctx);
    }
}

int64_t ds_hal_time_us(void) {
    return s_bus.time_us_cached;
}

uint32_t ds_hal_time_ms(void) {
    return (uint32_t)(s_bus.time_us_cached / 1000LL);
}

bool ds_hal_wait_wake_irq(ds_hal_port_t *p, uint32_t timeout_ms) {
    uint64_t end_ns = s_bus.time_ns + (uint64_t)timeout_ms * 1000000ULL;
    while (s_bus.time_ns < end_ns) {
        if (ds_hal_read_pair(p) != 0x03U) {
            return true;
        }
        mock_add_ns(10000ULL); /* 10 us simulated poll step */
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

#endif /* DS_PROTO_USE_MOCK */
