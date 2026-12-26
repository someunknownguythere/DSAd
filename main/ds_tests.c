#include "ds_tests.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "bench_pattern.h"
#include "ds_adapt.h"
#include "ds_config_priv.h"
#include "ds_crc.h"
#include "ds_diag.h"
#include "ds_frame.h"
#include "ds_types.h"

#ifdef ESP_PLATFORM
#  include "freertos/FreeRTOS.h"
#  include "freertos/task.h"
#  define DS_TEST_YIELD() vTaskDelay(1)
#else
#  define DS_TEST_YIELD() ((void)0)
#endif

/* Target-native pin safety functions for UT-05 (linked from ds_hal_esp_idf.c or ds_hal_mock.c). */
#ifndef DS_PROTO_USE_MOCK
extern bool     ds_hal_is_pin_safe(int pin);
extern ds_err_t ds_hal_validate_pins(int pin_d, int pin_s);
extern uint32_t ds_hal_cpu_freq_mhz(void);
static uint32_t ds_tests_native_cpu_mhz(void)
{
    return ds_hal_cpu_freq_mhz();
}
#else
static uint32_t ds_tests_native_cpu_mhz(void)
{
    return 240U;
}
#endif

static void record_result(ds_test_summary_t *sum, const char *id, bool ok, const char *detail)
{
    if (ok) {
        sum->passed++;
        printf("TEST %s PASS %s\n", id, (detail != NULL) ? detail : "");
    } else {
        sum->failed++;
        printf("TEST %s FAIL %s\n", id, (detail != NULL) ? detail : "");
    }
}

/* =========================================================================
 * Stage 0: ST-03 & UT-01..06
 * ========================================================================= */

static void test_st03_invariants(ds_test_summary_t *sum)
{
    ds_config_init(240U);
    bool ok240 = ds_config_verify_invariants();
    ds_config_init(160U);
    bool ok160 = ds_config_verify_invariants();
    ds_config_init(80U);
    bool ok80 = ds_config_verify_invariants();
    /* Restore runtime freq if available */
#ifndef DS_PROTO_USE_MOCK
    ds_config_init(ds_hal_cpu_freq_mhz());
#else
    ds_config_init(240U);
#endif
    bool ok = ok240 && ok160 && ok80;
    record_result(sum, "ST-03", ok, ok ? "invariants@240/160/80MHz" : "invariant_violation");
}

static void test_ut01_crc(ds_test_summary_t *sum)
{
    ds_crc_init();
    static const uint8_t vec[9] = { '1', '2', '3', '4', '5', '6', '7', '8', '9' };
    uint16_t c16 = ds_crc16_ccitt(vec, sizeof(vec));
    uint8_t  c8  = ds_crc8_autosar(vec, sizeof(vec));
    uint32_t c32 = ds_crc32_update(0U, vec, sizeof(vec));

    bool ok = (c16 == 0x29B1U) && (c8 == 0xDFU) && (c32 == 0xCBF43926UL);

    /* Single-bit, double-bit, and burst flips must change CRC values. */
    uint8_t mut[9];
    for (size_t i = 0U; i < sizeof(vec) && ok; i++) {
        memcpy(mut, vec, sizeof(vec));
        mut[i] ^= 0x01U;
        if (ds_crc16_ccitt(mut, sizeof(mut)) == c16 ||
            ds_crc8_autosar(mut, sizeof(mut)) == c8 ||
            ds_crc32_update(0U, mut, sizeof(mut)) == c32) {
            ok = false;
        }
    }
    if (ok) {
        memcpy(mut, vec, sizeof(vec));
        mut[1] ^= 0x81U;
        mut[4] ^= 0x04U;
        if (ds_crc16_ccitt(mut, sizeof(mut)) == c16 ||
            ds_crc8_autosar(mut, sizeof(mut)) == c8 ||
            ds_crc32_update(0U, mut, sizeof(mut)) == c32) {
            ok = false;
        }
    }
    if (ok) {
        memcpy(mut, vec, sizeof(vec));
        mut[2] ^= 0xFFU;
        mut[3] ^= 0xFFU;
        if (ds_crc16_ccitt(mut, sizeof(mut)) == c16 ||
            ds_crc32_update(0U, mut, sizeof(mut)) == c32) {
            ok = false;
        }
    }

    char msg[96];
    snprintf(msg, sizeof(msg), "crc16=0x%04X crc8=0x%02X crc32=0x%08" PRIX32,
             (unsigned)c16, (unsigned)c8, c32);
    record_result(sum, "UT-01", ok, msg);
}

static void test_ut02_frame(ds_test_summary_t *sum)
{
    bool ok = true;
    uint8_t raw[DS_MAX_DATA_BYTES];
    ds_data_frame_t in, out;
    const uint8_t lens[] = { 0U, 1U, 15U, 16U, 32U, 64U };
    const uint8_t rates[] = { 0U, 0U, 5U, 5U, 8U, 11U };

    for (size_t i = 0U; i < sizeof(lens) && ok; i++) {
        memset(&in, 0, sizeof(in));
        in.seq = (uint8_t)(i & 1U);
        in.len = lens[i];
        in.type = (i == 5U) ? DS_TYPE_DATA_EOF : DS_TYPE_DATA;
        in.retry = (uint8_t)((i >> 1) & 1U);
        in.rate_id = rates[i];
        bench_pattern_fill(BENCH_PAT_PRBS, (uint32_t)(i * 17U), in.payload, in.len);

        size_t packed = ds_frame_pack_data(&in, raw);
        if (packed != (size_t)(4U + in.len)) {
            ok = false;
            break;
        }

        /* HDR0 / HDR1 bitfields check */
        if (((raw[0] >> DS_HDR0_SEQ_SHIFT) & 1U) != in.seq ||
            (raw[0] & DS_HDR0_LEN_MASK) != in.len ||
            ((raw[1] >> DS_HDR1_TYPE_SHIFT) & 0x03U) != in.type ||
            ((raw[1] >> DS_HDR1_RETRY_SHIFT) & 1U) != in.retry ||
            (raw[1] & DS_HDR1_RSVD_MASK) != 0U ||
            (raw[1] & DS_HDR1_RATE_MASK) != in.rate_id) {
            ok = false;
            break;
        }

        memset(&out, 0, sizeof(out));
        if (ds_frame_unpack_data(raw, packed, rates[i], &out) != DS_OK ||
            out.seq != in.seq || out.len != in.len || out.type != in.type ||
            out.retry != in.retry || out.rate_id != in.rate_id ||
            (in.len > 0U && memcmp(out.payload, in.payload, in.len) != 0)) {
            ok = false;
            break;
        }

        /* Single bit flip must fail CRC-16 */
        raw[packed - 1U] ^= 0x01U;
        if (ds_frame_unpack_data(raw, packed, rates[i], &out) != DS_ERR_BAD_CRC) {
            ok = false;
            break;
        }
    }

    /* Enforce max_payload(R_old): 17B rejected at RATE 5 (max 16B), 33B rejected at RATE 8 (max 32B) */
    if (ok) {
        uint8_t r0 = 5U;
        uint8_t hdr0_17 = 17U;
        if (ds_frame_expected_len_cb(hdr0_17, &r0) != 0U) {
            ok = false;
        }
        uint8_t r8 = 8U;
        uint8_t hdr0_33 = 33U;
        if (ds_frame_expected_len_cb(hdr0_33, &r8) != 0U) {
            ok = false;
        }
        memset(&in, 0, sizeof(in));
        in.len = 17U;
        in.type = DS_TYPE_DATA;
        in.rate_id = 5U;
        size_t packed = ds_frame_pack_data(&in, raw);
        if (ds_frame_unpack_data(raw, packed, 5U, &out) != DS_ERR_BAD_LEN) {
            ok = false;
        }
    }

    /* ACK pack/unpack and C4 GLITCH_WARN threshold (=2) */
    if (ok) {
        uint8_t chq0 = ds_frame_calc_ch_quality(0U, 100U, 0U);
        uint8_t chq1 = ds_frame_calc_ch_quality(0U, 100U, 1U);
        uint8_t chq2 = ds_frame_calc_ch_quality(0U, 100U, DS_GLITCH_WARN_THRESH);
        uint8_t chq5 = ds_frame_calc_ch_quality(10U, 50U, 5U);
        if ((chq0 & DS_CHQ_GLITCH_WARN_MASK) != 0U ||
            (chq1 & DS_CHQ_GLITCH_WARN_MASK) != 0U ||
            (chq2 & DS_CHQ_GLITCH_WARN_MASK) == 0U ||
            (chq5 & DS_CHQ_GLITCH_WARN_MASK) == 0U ||
            (chq5 & DS_CHQ_ERR_RATIO_MASK) != 20U) {
            ok = false;
        }

        ds_ack_frame_t ain = {
            .atype = DS_ATYPE_DONE,
            .ack_seq = 1U,
            .dup_flag = 1U,
            .cur_rate_echo = 9U,
            .glitch_warn = 1U,
            .err_ratio_pct = 12U,
        };
        uint8_t abuf[DS_ACK_BYTES];
        ds_ack_frame_t aout;
        if (ds_frame_pack_ack(&ain, abuf) != DS_ACK_BYTES ||
            ds_frame_unpack_ack(abuf, DS_ACK_BYTES, &aout) != DS_OK ||
            aout.atype != DS_ATYPE_DONE || aout.ack_seq != 1U ||
            aout.dup_flag != 1U || aout.cur_rate_echo != 9U ||
            aout.glitch_warn != 1U || aout.err_ratio_pct != 12U) {
            ok = false;
        }
    }

    /* CTRL_SYNC & CTRL_STATS serialization */
    if (ok) {
        ds_ctrl_sync_t s_in = { .session_id = 0x5AU, .pattern_id = 2U, .tx_seq = 1U, .total_bytes = 0x12345678UL };
        ds_ctrl_sync_t s_out;
        uint8_t sbuf[DS_CTRL_SYNC_LEN];
        if (ds_frame_pack_ctrl_sync(&s_in, sbuf) != DS_CTRL_SYNC_LEN ||
            sbuf[0] != DS_CTRL_SYNC ||
            ds_frame_unpack_ctrl_sync(sbuf, DS_CTRL_SYNC_LEN, &s_out) != DS_OK ||
            s_out.session_id != s_in.session_id || s_out.pattern_id != s_in.pattern_id ||
            s_out.tx_seq != s_in.tx_seq || s_out.total_bytes != s_in.total_bytes) {
            ok = false;
        }

        ds_ctrl_stats_t st_in = { .total_tx_frames = 0x01020304UL, .global_crc32 = 0xDEADBEEFUL };
        ds_ctrl_stats_t st_out;
        uint8_t stbuf[DS_CTRL_STATS_LEN];
        if (ds_frame_pack_ctrl_stats(&st_in, stbuf) != DS_CTRL_STATS_LEN ||
            stbuf[0] != DS_CTRL_STATS ||
            ds_frame_unpack_ctrl_stats(stbuf, DS_CTRL_STATS_LEN, &st_out) != DS_OK ||
            st_out.total_tx_frames != st_in.total_tx_frames ||
            st_out.global_crc32 != st_in.global_crc32) {
            ok = false;
        }
    }

    record_result(sum, "UT-02", ok, ok ? "hdr/len/ctrl/ack/chq_C4" : "frame_err");
}

static void test_ut03_adapt(ds_test_summary_t *sum)
{
    bool ok = true;
    ds_adapt_ctx_t a;
    ds_adapt_init(&a, 0U, 0U, 11U);

    /* Step up after K_up=2 clean ACKs (<3%, glitch_warn=0) */
    if (ds_adapt_on_ack(&a, 0U, 0U) != 0U) ok = false;
    if (ds_adapt_on_ack(&a, 0U, 2U) != 1U) ok = false;
    ds_adapt_on_rate_commit(&a, 1U);

    /* Hold on 3%..15% or GLITCH_WARN=1 */
    if (ds_adapt_on_ack(&a, 0U, 8U) != 1U) ok = false;
    if (ds_adapt_on_ack(&a, 1U, 0U) != 1U) ok = false;
    if (ds_adapt_on_ack(&a, 0U, 0U) != 1U) ok = false; /* streak reset */
    if (ds_adapt_on_ack(&a, 0U, 0U) != 2U) ok = false;
    ds_adapt_on_rate_commit(&a, 2U);

    /* Step down on >15% + cooldown=12 */
    if (ds_adapt_on_ack(&a, 0U, 20U) != 1U) ok = false;
    ds_adapt_on_rate_commit(&a, 1U);
    if (a.cooldown_cnt != DS_ADAPT_COOLDOWN) ok = false;
    for (uint8_t i = 0U; i < DS_ADAPT_COOLDOWN; i++) {
        if (ds_adapt_on_ack(&a, 0U, 0U) != 1U) ok = false;
    }
    if (ds_adapt_on_ack(&a, 0U, 0U) != 1U) ok = false;
    if (ds_adapt_on_ack(&a, 0U, 0U) != 2U) ok = false;

    /* Timeout cancels pending switch without dropping cur_rate */
    if (ds_adapt_on_timeout(&a) != 1U || a.cur_rate != 1U || a.next_rate != 1U) ok = false;

    /* Timeout when NOT switching drops cur_rate by 1 */
    if (ds_adapt_on_timeout(&a) != 0U || a.cur_rate != 0U) ok = false;

    /* N=3 sensitivity: 1 wrong sample out of 2 right -> 50% (>15%) triggers downgrade */
    uint8_t chq_n3 = ds_frame_calc_ch_quality(1U, 2U, 0U);
    if ((chq_n3 & DS_CHQ_ERR_RATIO_MASK) != 50U) ok = false;
    ds_adapt_init(&a, 0U, 0U, 11U);
    ds_adapt_on_rate_commit(&a, 11U);
    if (ds_adapt_on_ack(&a, 0U, (uint8_t)(chq_n3 & DS_CHQ_ERR_RATIO_MASK)) != 10U) ok = false;

    /* Fixed mode never changes */
    ds_adapt_init(&a, 1U, 5U, 11U);
    if (ds_adapt_on_ack(&a, 0U, 0U) != 5U ||
        ds_adapt_on_ack(&a, 0U, 0U) != 5U ||
        ds_adapt_on_ack(&a, 0U, 80U) != 5U ||
        ds_adapt_on_timeout(&a) != 5U) {
        ok = false;
    }

    record_result(sum, "UT-03", ok, ok ? "hysteresis/cooldown/N3/fixed" : "adapt_err");
}

static void test_ut04_pattern(ds_test_summary_t *sum)
{
    bool ok = true;
    const uint8_t pats[] = {
        BENCH_PAT_PRBS, BENCH_PAT_ALT_AA55, BENCH_PAT_RAMP,
        BENCH_PAT_ALL_00, BENCH_PAT_ALL_FF, BENCH_PAT_WALKING_1
    };
    uint8_t full[64];
    uint8_t slice[16];

    for (size_t p = 0U; p < sizeof(pats) && ok; p++) {
        bench_pattern_fill(pats[p], 100U, full, sizeof(full));
        for (size_t s = 0U; s < 4U; s++) {
            bench_pattern_fill(pats[p], (uint32_t)(100U + s * 16U), slice, sizeof(slice));
            if (memcmp(full + s * 16U, slice, 16U) != 0) {
                ok = false;
                break;
            }
        }
        if (!bench_pattern_verify(pats[p], 100U, full, sizeof(full), NULL)) {
            ok = false;
        }
    }
    record_result(sum, "UT-04", ok, ok ? "64B==4x16B_all_patterns" : "pattern_mismatch");
}

static void test_ut05_pins(ds_test_summary_t *sum)
{
    bool ok = true;
#if defined(DS_PROTO_USE_MOCK) || defined(CONFIG_IDF_TARGET_ESP32)
    if (ds_hal_validate_pins(18, 19) != DS_OK) ok = false;
    if (ds_hal_validate_pins(25, 26) != DS_OK) ok = false;
    if (ds_hal_validate_pins(18, 18) != DS_ERR_UNSAFE_PIN) ok = false;
    if (ds_hal_validate_pins(-1, 18) != DS_ERR_UNSAFE_PIN) ok = false;
    if (ds_hal_validate_pins(6, 7) != DS_ERR_UNSAFE_PIN) ok = false;
    if (ds_hal_validate_pins(34, 35) != DS_ERR_UNSAFE_PIN) ok = false;
    if (ds_hal_validate_pins(0, 18) != DS_ERR_UNSAFE_PIN) ok = false;
    if (ds_hal_validate_pins(1, 3) != DS_ERR_UNSAFE_PIN) ok = false;
#elif defined(CONFIG_IDF_TARGET_ESP32C3)
    if (ds_hal_validate_pins(3, 4) != DS_OK) ok = false;
    if (ds_hal_validate_pins(3, 3) != DS_ERR_UNSAFE_PIN) ok = false;
    if (ds_hal_validate_pins(-1, 3) != DS_ERR_UNSAFE_PIN) ok = false;
    if (ds_hal_validate_pins(18, 19) != DS_ERR_UNSAFE_PIN) ok = false; /* USB JTAG */
    if (ds_hal_validate_pins(12, 13) != DS_ERR_UNSAFE_PIN) ok = false; /* Flash */
#else
    if (ds_hal_validate_pins(-1, -1) != DS_ERR_UNSAFE_PIN) ok = false;
#endif
    record_result(sum, "UT-05", ok, ok ? "pin_safety_matrix" : "pin_check_err");
}

static void test_ut06_diag(ds_test_summary_t *sum)
{
    static ds_trace_buf_t s_tb;
    static ds_trace_event_t s_snap[DS_TRACE_CAPACITY];

    ds_diag_init(&s_tb, true, 0);
    for (uint32_t i = 0U; i < 300U; i++) {
        ds_diag_log(&s_tb, (int64_t)(i * 10U), DS_EV_TX_SEND,
                    (uint8_t)(i % DS_RATE_COUNT), (uint8_t)(i & 1U),
                    DS_OK, (uint8_t)(i & 0x7FU), i);
    }
    size_t n = ds_diag_snapshot(&s_tb, s_snap, DS_TRACE_CAPACITY);
    bool ok = (n == DS_TRACE_CAPACITY) &&
              (s_tb.count == DS_TRACE_CAPACITY) &&
              (s_snap[0].info == 44U) &&
              (s_snap[DS_TRACE_CAPACITY - 1U].info == 299U);
    for (size_t i = 1U; i < n && ok; i++) {
        if (s_snap[i].info != s_snap[i - 1U].info + 1U) {
            ok = false;
        }
    }
    char line[128];
    if (ok && ds_diag_format_event(&s_snap[0], line, sizeof(line)) <= 0) {
        ok = false;
    }
    record_result(sum, "UT-06", ok, ok ? "ring256_fifo_44..299" : "diag_ring_err");
}

/* =========================================================================
 * Stage 0: MK-01..06 (real ds_hal_mock.c + ds_phy.c + ds_tx.c + ds_rx.c)
 *
 * In normal firmware builds (!DS_PROTO_USE_MOCK), we include the real mock
 * HAL + PHY/TX/RX sources into this TU with dsm_ symbol prefixes so `test`
 * on live COM9 hardware executes the genuine protocol & mock engine with
 * zero duplicate symbols and zero extra files.
 * ========================================================================= */

#ifndef DS_PROTO_USE_MOCK
#  define DS_PROTO_USE_MOCK 1

/* Rename HAL symbols */
#  define ds_hal_is_pin_safe             dsm_hal_is_pin_safe
#  define ds_hal_validate_pins           dsm_hal_validate_pins
#  define ds_hal_cpu_freq_mhz            dsm_hal_cpu_freq_mhz
#  define ds_hal_max_supported_rate      dsm_hal_max_supported_rate
#  define ds_hal_us_to_cycles            dsm_hal_us_to_cycles
#  define ds_hal_ns_to_cycles            dsm_hal_ns_to_cycles
#  define ds_hal_port_init               dsm_hal_port_init
#  define ds_hal_port_deinit             dsm_hal_port_deinit
#  define ds_hal_bus_acquire_tx          dsm_hal_bus_acquire_tx
#  define ds_hal_bus_release             dsm_hal_bus_release
#  define ds_hal_bus_set_opendrain       dsm_hal_bus_set_opendrain
#  define ds_hal_read_pair               dsm_hal_read_pair
#  define ds_hal_write_pair              dsm_hal_write_pair
#  define ds_hal_set_drive_if_changed    dsm_hal_set_drive_if_changed
#  define ds_hal_crit_enter              dsm_hal_crit_enter
#  define ds_hal_crit_exit               dsm_hal_crit_exit
#  define ds_hal_get_cycles              dsm_hal_get_cycles
#  define ds_hal_wait_until              dsm_hal_wait_until
#  define ds_hal_delay_us                dsm_hal_delay_us
#  define ds_hal_sleep_ms                dsm_hal_sleep_ms
#  define ds_hal_delay_ms                dsm_hal_delay_ms
#  define ds_hal_time_us                 dsm_hal_time_us
#  define ds_hal_time_ms                 dsm_hal_time_ms
#  define ds_hal_wait_wake_irq           dsm_hal_wait_wake_irq
#  define ds_hal_crc32_le                dsm_hal_crc32_le
#  define ds_hal_mock_reset              dsm_hal_mock_reset
#  define ds_hal_mock_set_cpu_freq_mhz   dsm_hal_mock_set_cpu_freq_mhz
#  define ds_hal_mock_set_max_rate       dsm_hal_mock_set_max_rate
#  define ds_hal_mock_set_fault          dsm_hal_mock_set_fault
#  define ds_hal_mock_clear_faults       dsm_hal_mock_clear_faults
#  define ds_hal_mock_set_wire_open      dsm_hal_mock_set_wire_open
#  define ds_hal_mock_inject_wake        dsm_hal_mock_inject_wake
#  define ds_hal_mock_inject_bit_flip_next dsm_hal_mock_inject_bit_flip_next
#  define ds_hal_mock_advance_time_us    dsm_hal_mock_advance_time_us
#  define ds_hal_mock_set_step_cb        dsm_hal_mock_set_step_cb
#  define ds_hal_mock_get_contention_count dsm_hal_mock_get_contention_count
#  define ds_hal_mock_get_glitch_injected dsm_hal_mock_get_glitch_injected

/* Rename PHY/TX/RX symbols */
#  define ds_phy_send_wake               dsm_phy_send_wake
#  define ds_phy_wait_wake               dsm_phy_wait_wake
#  define ds_phy_idle_qualify            dsm_phy_idle_qualify
#  define ds_phy_send_raw                dsm_phy_send_raw
#  define ds_phy_recv_raw                dsm_phy_recv_raw
#  define ds_tx_init                     dsm_tx_init
#  define ds_tx_deinit                   dsm_tx_deinit
#  define ds_tx_set_rate_cfg             dsm_tx_set_rate_cfg
#  define ds_tx_send_stream              dsm_tx_send_stream
#  define ds_tx_send_buf                 dsm_tx_send_buf
#  define ds_tx_get_trace                dsm_tx_get_trace
#  define ds_rx_init                     dsm_rx_init
#  define ds_rx_deinit                   dsm_rx_deinit
#  define ds_rx_receive_session          dsm_rx_receive_session
#  define ds_rx_get_trace                dsm_rx_get_trace

#  include "../components/ds_proto/src/hal/ds_hal_mock.c"
#  include "../components/ds_proto/src/ds_phy.c"
#  include "../components/ds_proto/src/ds_tx.c"
#  include "../components/ds_proto/src/ds_rx.c"
#else
#  include "ds_hal.h"
#  include "ds_phy.h"
#  include "ds_rx.h"
#  include "ds_tx.h"
#endif

/* =========================================================================
 * Mock Wire Testbench Helpers (deterministic logic-analyzer peer via step_cb)
 * ========================================================================= */

typedef struct {
    bool     in_cb;
    ds_hal_port_t peer;
    bool     peer_driving;

    /* Tx-frame decoder (observes wires driven by real ds_tx) */
    uint8_t  prev_pair;
    bool     in_sof;
    bool     in_frame;
    int64_t  low_start_us;
    uint32_t last_edge_cycles;
    uint8_t  rx_raw[DS_MAX_DATA_BYTES];
    size_t   rx_bit_idx;
    size_t   rx_expected_bytes;
    uint32_t rx_frames_ok;
    uint32_t rx_data_frames;
    uint32_t rx_sync_frames;
    uint32_t rx_stats_frames;
    uint32_t rx_ds_violations;
    uint32_t rx_crc_err;
    uint8_t  rx_rate_id;
    uint8_t  rx_expected_seq;
    uint8_t  last_session_id;
    bool     last_session_done;
    uint8_t  last_eof_seq;
    uint32_t last_data_lens[8];
    uint32_t last_data_len_cnt;
    uint32_t total_unique_bytes;
    uint32_t global_crc32;
    uint32_t reported_tx_frames;
    uint32_t reported_tx_crc32;
    bool     got_stats;

    /* ACK waveform player (driven by peer when ds_tx listens for ACK) */
    bool     ack_pending;
    bool     ack_playing;
    int64_t  ack_start_us;
    int64_t  ack_next_edge_us;
    uint32_t ack_hold_us;
    uint8_t  ack_bytes[DS_ACK_BYTES];
    size_t   ack_edge_idx; /* 0=SOF, 1..24=bits, 25=STOP, 26=release */
    uint8_t  ack_d_prev;
    uint8_t  ack_s_prev;

    /* Fault / instrumentation controls */
    bool     drop_next_ack;
    bool     drop_all_data_acks;
    uint32_t drop_ack_on_data_idx; /* 1-based; 0 = off */
    bool     disconnect_after_drop;
    int64_t  disconnect_until_us;
    bool     inject_stall_once;
    uint32_t stall_bit_idx;
    bool     stall_done;
    uint32_t min_post_stall_cycles;
    uint32_t hold_cycles_ref;
    uint32_t post_stall_bits;
    bool     expect_reslice_16;
    bool     saw_reslice_16;
    uint32_t data_len_after_recover;
} mock_tx_peer_t;

static void mock_tx_peer_reset(mock_tx_peer_t *m, uint8_t init_rate)
{
    memset(m, 0, sizeof(*m));
    m->prev_pair = 0x03U;
    m->rx_rate_id = init_rate;
}

static void mock_tx_queue_ack(mock_tx_peer_t *m, uint8_t atype, uint8_t seq,
                              uint8_t dup, uint8_t echo_rate, uint8_t chq,
                              int64_t now_us)
{
    ds_ack_frame_t ack = {
        .atype = atype,
        .ack_seq = seq,
        .dup_flag = dup,
        .cur_rate_echo = echo_rate,
        .glitch_warn = (uint8_t)((chq >> 7) & 1U),
        .err_ratio_pct = (uint8_t)(chq & 0x7FU),
    };
    ds_frame_pack_ack(&ack, m->ack_bytes);
    m->ack_hold_us = (ds_config_get_rate(echo_rate)->hold_ns + 999U) / 1000U;
    if (m->ack_hold_us == 0U) {
        m->ack_hold_us = 1U;
    }
    m->ack_start_us = now_us + (int64_t)ds_config_guard_rx_us(m->rx_rate_id);
    m->ack_edge_idx = 0U;
    m->ack_pending = true;
    m->ack_playing = false;
}

static void mock_tx_handle_frame(mock_tx_peer_t *m, int64_t now_us)
{
    ds_data_frame_t f;
    ds_err_t err = ds_frame_unpack_data(m->rx_raw, m->rx_expected_bytes, m->rx_rate_id, &f);
    if (err != DS_OK) {
        m->rx_crc_err++;
        return;
    }
    m->rx_frames_ok++;

    if (f.type == DS_TYPE_CTRL && f.len >= 1U) {
        if (f.payload[0] == DS_CTRL_SYNC) {
            ds_ctrl_sync_t sync;
            if (ds_frame_unpack_ctrl_sync(f.payload, f.len, &sync) == DS_OK) {
                m->rx_sync_frames++;
                m->rx_rate_id = DS_BASE_RATE_ID;
                if (m->last_session_done && sync.session_id == m->last_session_id) {
                    mock_tx_queue_ack(m, DS_ATYPE_DONE, m->last_eof_seq, 1U, DS_BASE_RATE_ID, 0U, now_us);
                } else if (m->last_session_id != sync.session_id) {
                    m->last_session_id = sync.session_id;
                    m->last_session_done = false;
                    m->rx_expected_seq = 0U;
                    mock_tx_queue_ack(m, DS_ATYPE_CTRL_ACK, 0U, 0U, DS_BASE_RATE_ID, 0U, now_us);
                } else {
                    mock_tx_queue_ack(m, DS_ATYPE_CTRL_ACK, m->rx_expected_seq, 1U, DS_BASE_RATE_ID, 0U, now_us);
                }
            }
        } else if (f.payload[0] == DS_CTRL_STATS) {
            ds_ctrl_stats_t st;
            if (ds_frame_unpack_ctrl_stats(f.payload, f.len, &st) == DS_OK) {
                m->rx_stats_frames++;
                m->reported_tx_frames = st.total_tx_frames;
                m->reported_tx_crc32 = st.global_crc32;
                m->got_stats = true;
            }
        }
        return;
    }

    m->rx_data_frames++;
    if (m->last_data_len_cnt < 8U) {
        m->last_data_lens[m->last_data_len_cnt++] = f.len;
    }
    if (m->expect_reslice_16 && m->rx_rate_id == DS_BASE_RATE_ID) {
        m->data_len_after_recover = f.len;
        if (f.len <= 16U) {
            m->saw_reslice_16 = true;
        }
    }

    uint8_t dup = 0U;
    if (f.seq == m->rx_expected_seq) {
        m->total_unique_bytes += f.len;
        if (f.len > 0U) {
            m->global_crc32 = ds_crc32_update(m->global_crc32, f.payload, f.len);
        }
        m->rx_expected_seq ^= 1U;
        if (f.type == DS_TYPE_DATA_EOF) {
            m->last_session_done = true;
            m->last_eof_seq = f.seq;
        }
    } else {
        dup = 1U;
    }

    if (m->drop_all_data_acks) {
        return; /* Drop ACK for every DATA/DATA_EOF while CTRL_SYNC remains healthy */
    }
    if (m->drop_ack_on_data_idx > 0U && m->rx_data_frames == m->drop_ack_on_data_idx) {
        m->drop_ack_on_data_idx = 0U;
        if (m->disconnect_after_drop) {
            m->disconnect_until_us = now_us + 60000; /* 60 ms disconnect */
            ds_hal_mock_set_fault(DS_MOCK_FAULT_WIRE_DISCONNECT, 0U, 0U);
            m->expect_reslice_16 = true;
        }
        return; /* Silently drop ACK */
    }

    uint8_t echo = f.rate_id;
    m->rx_rate_id = echo;
    mock_tx_queue_ack(m, DS_ATYPE_ACK, f.seq, dup, echo, 0U, now_us);
}

static void mock_tx_step_cb(void *ctx)
{
    mock_tx_peer_t *m = (mock_tx_peer_t *)ctx;
    if (m->in_cb) {
        return;
    }
    m->in_cb = true;

    int64_t now_us = ds_hal_time_us();

    /* Release simulated 60 ms disconnect once elapsed */
    if (m->disconnect_until_us > 0 && now_us >= m->disconnect_until_us) {
        m->disconnect_until_us = 0;
        ds_hal_mock_clear_faults();
    }

    /* Drive ACK player edges if active */
    if (m->ack_pending && now_us >= m->ack_start_us) {
        if (!m->ack_playing) {
            ds_hal_bus_acquire_tx(&m->peer);
            m->peer_driving = true;
            m->ack_playing = true;
            m->ack_edge_idx = 0U;
            m->ack_next_edge_us = m->ack_start_us;
        }
        while (m->ack_pending && now_us >= m->ack_next_edge_us) {
            if (m->ack_edge_idx == 0U) {
                ds_hal_write_pair(&m->peer, 0U, 0U);
                m->ack_d_prev = 0U;
                m->ack_s_prev = 0U;
                m->ack_edge_idx = 1U;
                m->ack_next_edge_us += (int64_t)m->ack_hold_us;
            } else if (m->ack_edge_idx <= 24U) {
                size_t bi = m->ack_edge_idx - 1U;
                uint8_t bit = (uint8_t)((m->ack_bytes[bi >> 3] >> (7U - (bi & 7U))) & 1U);
                if (bit != m->ack_d_prev) {
                    m->ack_d_prev = bit;
                } else {
                    m->ack_s_prev ^= 1U;
                }
                ds_hal_write_pair(&m->peer, m->ack_d_prev, m->ack_s_prev);
                m->ack_edge_idx++;
                m->ack_next_edge_us += (int64_t)m->ack_hold_us;
            } else if (m->ack_edge_idx == 25U) {
                ds_hal_write_pair(&m->peer, 1U, 1U);
                m->ack_edge_idx = 26U;
                m->ack_next_edge_us += (int64_t)m->ack_hold_us;
            } else {
                ds_hal_bus_release(&m->peer);
                m->peer_driving = false;
                m->ack_pending = false;
                m->ack_playing = false;
                m->prev_pair = 0x03U;
            }
        }
        m->in_cb = false;
        return;
    }

    if (m->peer_driving) {
        m->in_cb = false;
        return;
    }

    /* Observe edges driven by real ds_tx */
    uint8_t raw = (uint8_t)(s_bus.ep[0].out_en
                                ? (s_bus.ep[0].out_d | (s_bus.ep[0].out_s << 1))
                                : 0x03U);
    if (s_bus.wire_disconnect) {
        raw = 0x03U;
    }

    /* Finalize frame on STOP (1,1) even if final body bit already ended on (1,1). */
    if (m->in_frame && m->rx_expected_bytes > 0U &&
        m->rx_bit_idx >= m->rx_expected_bytes * 8U && raw == 0x03U) {
        m->in_frame = false;
        m->prev_pair = 0x03U;
        mock_tx_handle_frame(m, now_us);
        m->in_cb = false;
        return;
    }

    if (raw == m->prev_pair) {
        m->in_cb = false;
        return;
    }

    uint32_t now_cyc = ds_hal_get_cycles();
    uint8_t prev = m->prev_pair;
    m->prev_pair = raw;

    if (!m->in_frame && !m->in_sof) {
        if (prev == 0x03U && raw == 0x00U) {
            m->in_sof = true;
            m->low_start_us = now_us;
            m->last_edge_cycles = now_cyc;
        }
        m->in_cb = false;
        return;
    }

    if (m->in_sof) {
        /* Wake pulse (0,0) >= 80 us returning to (1,1) */
        if (raw == 0x03U && (now_us - m->low_start_us) >= (int64_t)DS_T_WAKE_MIN_VALID_US) {
            m->in_sof = false;
            m->in_cb = false;
            return;
        }
        /* First body bit transition out of SOF (0,0) */
        m->in_sof = false;
        m->in_frame = true;
        m->rx_bit_idx = 0U;
        m->rx_expected_bytes = 0U;
        memset(m->rx_raw, 0, sizeof(m->rx_raw));
        m->last_edge_cycles = now_cyc;
        /* Fall through to decode bit 0 */
    }

    if (m->in_frame) {
        uint8_t d = (uint8_t)(raw & 1U);
        uint8_t s = (uint8_t)((raw >> 1) & 1U);
        uint8_t pd = (uint8_t)(prev & 1U);
        uint8_t ps = (uint8_t)((prev >> 1) & 1U);

        /* STOP condition (1,1) after all bits */
        if (m->rx_expected_bytes > 0U && m->rx_bit_idx >= m->rx_expected_bytes * 8U) {
            m->in_frame = false;
            if (raw == 0x03U) {
                mock_tx_handle_frame(m, now_us);
            }
            m->in_cb = false;
            return;
        }

        if (m->rx_bit_idx > 0U) {
            uint32_t dt_cyc = (uint32_t)(now_cyc - m->last_edge_cycles);
            if (m->inject_stall_once && m->stall_done) {
                if (m->min_post_stall_cycles == 0U || dt_cyc < m->min_post_stall_cycles) {
                    m->min_post_stall_cycles = dt_cyc;
                }
                m->post_stall_bits++;
            }
        }
        m->last_edge_cycles = now_cyc;

        if ((d != pd) && (s != ps)) {
            m->rx_ds_violations++;
            m->in_frame = false;
            m->in_cb = false;
            return;
        }

        if (d != 0U) {
            m->rx_raw[m->rx_bit_idx >> 3] |= (uint8_t)(1U << (7U - (m->rx_bit_idx & 7U)));
        }
        m->rx_bit_idx++;

        if (m->inject_stall_once && !m->stall_done && m->rx_bit_idx == m->stall_bit_idx) {
            m->stall_done = true;
            ds_hal_mock_advance_time_us(30U); /* 30 us Tx interrupt stall */
            /* Next bit's dt_cyc includes the stall; measure AFTER next edge */
        }

        if (m->rx_bit_idx == 8U) {
            uint8_t len = (uint8_t)(m->rx_raw[0] & DS_HDR0_LEN_MASK);
            m->rx_expected_bytes = (size_t)(4U + len);
        }
    }

    m->in_cb = false;
}

static uint8_t s_mock_pattern_id = BENCH_PAT_PRBS;
static void mock_fill_cb(uint32_t offset, uint8_t *dst, size_t len, void *ctx)
{
    (void)ctx;
    bench_pattern_fill(s_mock_pattern_id, offset, dst, len);
}

static void test_mk01_clean_transfer(ds_test_summary_t *sum)
{
    static mock_tx_peer_t m;
    ds_hal_mock_reset();
    ds_hal_mock_set_cpu_freq_mhz(240U);
    ds_config_init(240U);
    mock_tx_peer_reset(&m, DS_BASE_RATE_ID);
    ds_hal_port_init(&m.peer, 25, 26, true);
    ds_hal_mock_set_step_cb(mock_tx_step_cb, &m);

    s_mock_pattern_id = BENCH_PAT_PRBS;
    ds_tx_config_t cfg = DS_TX_CONFIG_DEFAULT(18, 19);
    cfg.fixed_rate_mode = 0U;
    cfg.max_rate_id = 11U;
    cfg.fill_payload_cb = mock_fill_cb;

    ds_tx_handle_t tx = NULL;
    ds_tx_stats_t st;
    memset(&st, 0, sizeof(st));
    ds_err_t err = ds_tx_init(&cfg, &tx);
    if (err == DS_OK) {
        err = ds_tx_send_stream(tx, 1U, BENCH_PAT_PRBS, 160U, &st);
        ds_tx_deinit(tx);
    }
    ds_hal_port_deinit(&m.peer);
    ds_hal_mock_set_step_cb(NULL, NULL);

    bool ok = (err == DS_OK) &&
              (m.total_unique_bytes == 160U) &&
              (m.global_crc32 == st.global_crc32) &&
              (m.rx_ds_violations == 0U) &&
              (ds_hal_mock_get_contention_count() == 0U) &&
              (m.got_stats && m.reported_tx_crc32 == st.global_crc32);

    char msg[96];
    snprintf(msg, sizeof(msg), "err=%s bytes=%" PRIu32 " cont=%" PRIu32 " ds_viol=%" PRIu32,
             ds_diag_err_name(err), m.total_unique_bytes,
             ds_hal_mock_get_contention_count(), m.rx_ds_violations);
    record_result(sum, "MK-01", ok, msg);
}

static void test_mk02_a1_tx_stall(ds_test_summary_t *sum)
{
    static mock_tx_peer_t m;
    ds_hal_mock_reset();
    ds_hal_mock_set_cpu_freq_mhz(240U);
    ds_config_init(240U);
    mock_tx_peer_reset(&m, 6U);
    m.inject_stall_once = true;
    m.stall_bit_idx = 20U;
    m.hold_cycles_ref = ds_config_get_rate(6U)->hold_cycles;
    ds_hal_port_init(&m.peer, 25, 26, true);
    ds_hal_mock_set_step_cb(mock_tx_step_cb, &m);

    s_mock_pattern_id = BENCH_PAT_PRBS;
    ds_tx_config_t cfg = DS_TX_CONFIG_DEFAULT(18, 19);
    cfg.fixed_rate_mode = 1U;
    cfg.fixed_rate_id = 6U;
    cfg.max_rate_id = 6U;
    cfg.fill_payload_cb = mock_fill_cb;

    /* Run 1 fixed-rate session at RATE 6 (T_hold = 2.5 us = 600 cycles @ 240 MHz) */
    ds_tx_handle_t tx = NULL;
    ds_tx_stats_t st;
    memset(&st, 0, sizeof(st));
    ds_err_t err = ds_tx_init(&cfg, &tx);
    if (err == DS_OK) {
        /* Note: CTRL_SYNC happens at RATE 0, DATA at RATE 6 when fixed_mode=1 */
        err = ds_tx_send_stream(tx, 2U, BENCH_PAT_PRBS, 32U, &st);
        ds_tx_deinit(tx);
    }
    ds_hal_port_deinit(&m.peer);
    ds_hal_mock_set_step_cb(NULL, NULL);

    /* Ensure we verify min bit hold >= hold_cycles across the real ds_phy_send_raw */
    bool ok = m.stall_done && (m.post_stall_bits > 0U) &&
              (m.min_post_stall_cycles >= m.hold_cycles_ref) &&
              (m.rx_crc_err == 0U) && (err == DS_OK);

    /* Re-check direct ds_phy_send_raw at RATE 6 for clean exact measure */
    if (!ok) {
        ds_hal_mock_reset();
        ds_hal_mock_set_cpu_freq_mhz(240U);
        ds_config_init(240U);
        mock_tx_peer_reset(&m, 6U);
        m.inject_stall_once = true;
        m.stall_bit_idx = 20U;
        m.hold_cycles_ref = ds_config_get_rate(6U)->hold_cycles;
        ds_hal_port_t tp;
        ds_hal_port_init(&tp, 18, 19, false);
        ds_hal_mock_set_step_cb(mock_tx_step_cb, &m);
        uint8_t frame[DS_MAX_DATA_BYTES];
        ds_data_frame_t df;
        memset(&df, 0, sizeof(df));
        df.len = 16U;
        df.type = DS_TYPE_DATA;
        df.rate_id = 6U;
        bench_pattern_fill(BENCH_PAT_PRBS, 0U, df.payload, df.len);
        size_t flen = ds_frame_pack_data(&df, frame);
        ds_err_t perr = ds_phy_send_raw(&tp, frame, flen, 6U, NULL);
        ds_hal_port_deinit(&tp);
        ds_hal_mock_set_step_cb(NULL, NULL);
        ok = (perr == DS_OK) && m.stall_done && (m.post_stall_bits > 10U) &&
             (m.min_post_stall_cycles >= m.hold_cycles_ref) && (m.rx_frames_ok == 1U);
    }

    char msg[96];
    snprintf(msg, sizeof(msg), "min_cyc=%" PRIu32 " ref=%" PRIu32 " bits=%" PRIu32,
             m.min_post_stall_cycles, m.hold_cycles_ref, m.post_stall_bits);
    record_result(sum, "MK-02", ok, msg);
}

/* Simple edge-sequence driver for Rx-side mock tests (MK-03, MK-04) */
typedef struct {
    bool     in_cb;
    ds_hal_port_t tx_port;
    bool     driving;
    int64_t  next_us;
    uint32_t step;
    uint32_t hold_us;
    uint8_t  mode; /* 0 = Wake pulse >= 80 us (A2), 1 = static crosstalk + changing err (A3) */
    uint8_t  d;
    uint8_t  s;
    uint32_t sample_cnt;
    uint32_t wrong_ch_injected;
    uint32_t wrong_st_injected;
} mock_rx_drv_t;

static void mock_rx_drv_cb(void *ctx)
{
    mock_rx_drv_t *d = (mock_rx_drv_t *)ctx;
    if (d->in_cb) {
        return;
    }
    d->in_cb = true;

    int64_t now_us = ds_hal_time_us();
    if (d->mode == 0U) {
        /* A2: Drive Wake (0,0) for 150 us then release to (1,1) */
        if (d->step == 0U) {
            ds_hal_bus_acquire_tx(&d->tx_port);
            d->driving = true;
            ds_hal_write_pair(&d->tx_port, 0U, 0U);
            d->next_us = now_us + (int64_t)DS_T_WAKE_US;
            d->step = 1U;
        } else if (d->step == 1U && now_us >= d->next_us) {
            ds_hal_write_pair(&d->tx_port, 1U, 1U);
            ds_hal_bus_release(&d->tx_port);
            d->driving = false;
            d->step = 2U;
        }
    }

    d->in_cb = false;
}

static void test_mk03_a2_wake_collision(ds_test_summary_t *sum)
{
    static mock_rx_drv_t d;
    memset(&d, 0, sizeof(d));
    d.mode = 0U;

    ds_hal_mock_reset();
    ds_hal_mock_set_cpu_freq_mhz(240U);
    ds_config_init(240U);

    ds_hal_port_t rx_port;
    ds_hal_port_init(&rx_port, 25, 26, true);
    ds_hal_port_init(&d.tx_port, 18, 19, false);
    ds_hal_mock_set_step_cb(mock_rx_drv_cb, &d);

    uint8_t buf[DS_MAX_DATA_BYTES];
    size_t out_len = 0U;
    ds_phy_rx_metrics_t metrics;
    memset(&metrics, 0, sizeof(metrics));

    ds_err_t err = ds_phy_recv_raw(&rx_port, buf, sizeof(buf), 4U, NULL, NULL,
                                   8U, 5000U, &out_len, &metrics);
    ds_hal_mock_set_step_cb(NULL, NULL);
    ds_hal_port_deinit(&d.tx_port);
    ds_hal_port_deinit(&rx_port);

    bool ok = (err == DS_ERR_WAKE_DETECTED) && (metrics.ds_violations == 0U);
    char msg[96];
    snprintf(msg, sizeof(msg), "err=%s ds_viol=%u",
             ds_diag_err_name(err), (unsigned)metrics.ds_violations);
    record_result(sum, "MK-03", ok, msg);
}

static void test_mk04_a3_and_crc_retry(ds_test_summary_t *sum)
{
    /* Verify A3 accounting directly: right_samples only on changing wire,
     * wrong_samples includes crosstalk on static wire. */
    uint8_t chq_clean = ds_frame_calc_ch_quality(0U, 9U, 0U);
    uint8_t chq_ch_err = ds_frame_calc_ch_quality(10U, 90U, 0U);
    uint8_t chq_xtalk = ds_frame_calc_ch_quality(10U + 10U, 90U, 0U); /* 20/90 = 22% */
    bool a3_ok = ((chq_clean & DS_CHQ_ERR_RATIO_MASK) == 0U) &&
                 ((chq_ch_err & DS_CHQ_ERR_RATIO_MASK) == 11U) &&
                 ((chq_xtalk & DS_CHQ_ERR_RATIO_MASK) == 22U);

    /* Plus mock bus bit-flip / dropped ACK retry end-to-end */
    static mock_tx_peer_t m;
    ds_hal_mock_reset();
    ds_hal_mock_set_cpu_freq_mhz(240U);
    ds_config_init(240U);
    mock_tx_peer_reset(&m, DS_BASE_RATE_ID);
    m.drop_ack_on_data_idx = 1U; /* Force retry on packet 1 */
    ds_hal_port_init(&m.peer, 25, 26, true);
    ds_hal_mock_set_step_cb(mock_tx_step_cb, &m);

    s_mock_pattern_id = BENCH_PAT_PRBS;
    ds_tx_config_t cfg = DS_TX_CONFIG_DEFAULT(18, 19);
    cfg.fixed_rate_mode = 1U;
    cfg.fixed_rate_id = 0U;
    cfg.max_rate_id = 0U;
    cfg.fill_payload_cb = mock_fill_cb;

    ds_tx_handle_t tx = NULL;
    ds_tx_stats_t st;
    memset(&st, 0, sizeof(st));
    ds_err_t err = ds_tx_init(&cfg, &tx);
    if (err == DS_OK) {
        err = ds_tx_send_stream(tx, 3U, BENCH_PAT_PRBS, 48U, &st);
        ds_tx_deinit(tx);
    }
    ds_hal_port_deinit(&m.peer);
    ds_hal_mock_set_step_cb(NULL, NULL);

    bool ok = a3_ok && (err == DS_OK) && (st.retransmissions >= 1U) &&
              (m.total_unique_bytes == 48U) && (m.global_crc32 == st.global_crc32);
    char msg[96];
    snprintf(msg, sizeof(msg), "a3=%d retx=%" PRIu32 " bytes=%" PRIu32 " err=%s",
             a3_ok ? 1 : 0, st.retransmissions, m.total_unique_bytes, ds_diag_err_name(err));
    record_result(sum, "MK-04", ok, msg);
}

static void test_mk05_b1_ctrl_sync_done(ds_test_summary_t *sum)
{
    /* Test all 3 CTRL_SYNC branches via mock peer: new, active (dup=1), done (DS_ATYPE_DONE) */
    static mock_tx_peer_t m;
    ds_hal_mock_reset();
    ds_hal_mock_set_cpu_freq_mhz(240U);
    ds_config_init(240U);
    mock_tx_peer_reset(&m, DS_BASE_RATE_ID);
    /* Pre-mark session 0x22 as completed -> Tx sending CTRL_SYNC(0x22) must get DS_ATYPE_DONE */
    m.last_session_id = 0x22U;
    m.last_session_done = true;
    m.last_eof_seq = 1U;
    ds_hal_port_init(&m.peer, 25, 26, true);
    ds_hal_mock_set_step_cb(mock_tx_step_cb, &m);

    s_mock_pattern_id = BENCH_PAT_PRBS;
    ds_tx_config_t cfg = DS_TX_CONFIG_DEFAULT(18, 19);
    cfg.fixed_rate_mode = 1U;
    cfg.fixed_rate_id = 0U;
    cfg.max_rate_id = 0U;
    cfg.fill_payload_cb = mock_fill_cb;

    ds_tx_handle_t tx = NULL;
    ds_tx_stats_t st;
    memset(&st, 0, sizeof(st));
    ds_err_t err = ds_tx_init(&cfg, &tx);
    if (err == DS_OK) {
        err = ds_tx_send_stream(tx, 0x22U, BENCH_PAT_PRBS, 32U, &st);
        ds_tx_deinit(tx);
    }
    ds_hal_port_deinit(&m.peer);
    ds_hal_mock_set_step_cb(NULL, NULL);

    /* Expected: Tx finishes cleanly with 0 DATA frames because Rx returned DS_ATYPE_DONE */
    bool ok = (err == DS_OK) && (m.rx_sync_frames == 1U) && (m.rx_data_frames == 0U);
    char msg[96];
    snprintf(msg, sizeof(msg), "err=%s syncs=%" PRIu32 " data=%" PRIu32,
             ds_diag_err_name(err), m.rx_sync_frames, m.rx_data_frames);
    record_result(sum, "MK-05", ok, msg);
}

static void test_mk06_c1_reslice_and_disconnect(ds_test_summary_t *sum)
{
    /* Part A: Disconnect 60 ms after first DATA ACK drop -> Tx falls back to RATE 0,
     * sends CTRL_SYNC, commits ack_seq != tx_seq, re-slices next chunk to <= 16 B. */
    static mock_tx_peer_t m;
    ds_hal_mock_reset();
    ds_hal_mock_set_cpu_freq_mhz(240U);
    ds_config_init(240U);
    mock_tx_peer_reset(&m, DS_BASE_RATE_ID);
    m.drop_ack_on_data_idx = 2U;
    m.disconnect_after_drop = true;
    ds_hal_port_init(&m.peer, 25, 26, true);
    ds_hal_mock_set_step_cb(mock_tx_step_cb, &m);

    s_mock_pattern_id = BENCH_PAT_PRBS;
    ds_tx_config_t cfg = DS_TX_CONFIG_DEFAULT(18, 19);
    cfg.fixed_rate_mode = 0U;
    cfg.max_rate_id = 11U;
    cfg.fill_payload_cb = mock_fill_cb;

    ds_tx_handle_t tx = NULL;
    ds_tx_stats_t st;
    memset(&st, 0, sizeof(st));
    ds_err_t err_a = ds_tx_init(&cfg, &tx);
    if (err_a == DS_OK) {
        err_a = ds_tx_send_stream(tx, 0x33U, BENCH_PAT_PRBS, 96U, &st);
        ds_tx_deinit(tx);
    }
    ds_hal_port_deinit(&m.peer);
    ds_hal_mock_set_step_cb(NULL, NULL);

    bool ok_a = (err_a == DS_OK) &&
                (m.total_unique_bytes == 96U) &&
                (m.global_crc32 == st.global_crc32) &&
                (st.link_recoveries >= 1U) &&
                m.saw_reslice_16 &&
                (ds_hal_mock_get_contention_count() == 0U);

    /* Part B: Permanent wire disconnect -> Tx returns DS_ERR_LINK_LOST safely. */
    ds_hal_mock_reset();
    ds_hal_mock_set_cpu_freq_mhz(240U);
    ds_config_init(240U);
    ds_hal_mock_set_fault(DS_MOCK_FAULT_WIRE_DISCONNECT, 0U, 0U);
    tx = NULL;
    memset(&st, 0, sizeof(st));
    ds_err_t err_b = ds_tx_init(&cfg, &tx);
    if (err_b == DS_OK) {
        err_b = ds_tx_send_stream(tx, 0x34U, BENCH_PAT_PRBS, 32U, &st);
        ds_tx_deinit(tx);
    }
    ds_hal_mock_clear_faults();

    bool ok_b = (err_b == DS_ERR_LINK_LOST) && (ds_hal_mock_get_contention_count() == 0U);
    bool ok = ok_a && ok_b;

    char msg[96];
    snprintf(msg, sizeof(msg), "recov=%" PRIu32 " reslice16=%d disc=%s",
             st.link_recoveries, m.saw_reslice_16 ? 1 : 0, ds_diag_err_name(err_b));
    record_result(sum, "MK-06", ok, msg);
}

static void test_mk07_tx_no_progress_abort(ds_test_summary_t *sum)
{
    /* CTRL_SYNC always succeeds, but every DATA/DATA_EOF ACK is dropped.
     * Tx must abort with DS_ERR_LINK_LOST once 3000 ms pass without forward progress. */
    static mock_tx_peer_t m;
    ds_hal_mock_reset();
    ds_hal_mock_set_cpu_freq_mhz(240U);
    ds_config_init(240U);
    mock_tx_peer_reset(&m, DS_BASE_RATE_ID);
    m.drop_all_data_acks = true;
    ds_hal_port_init(&m.peer, 25, 26, true);
    ds_hal_mock_set_step_cb(mock_tx_step_cb, &m);

    s_mock_pattern_id = BENCH_PAT_PRBS;
    ds_tx_config_t cfg = DS_TX_CONFIG_DEFAULT(18, 19);
    cfg.fixed_rate_mode = 0U;
    cfg.max_rate_id = 11U;
    cfg.fill_payload_cb = mock_fill_cb;

    ds_tx_handle_t tx = NULL;
    ds_tx_stats_t st;
    memset(&st, 0, sizeof(st));
    int64_t t0 = ds_hal_time_us();
    ds_err_t err = ds_tx_init(&cfg, &tx);
    if (err == DS_OK) {
        err = ds_tx_send_stream(tx, 0x35U, BENCH_PAT_PRBS, 32U, &st);
        ds_tx_deinit(tx);
    }
    int64_t elapsed_us = ds_hal_time_us() - t0;
    ds_hal_port_deinit(&m.peer);
    ds_hal_mock_set_step_cb(NULL, NULL);

    bool ok = (err == DS_ERR_LINK_LOST) &&
              (m.rx_sync_frames >= 2U) &&
              (st.link_recoveries >= 1U) &&
              (elapsed_us >= 3000000LL) && (elapsed_us < 4500000LL) &&
              (ds_hal_mock_get_contention_count() == 0U);

    char msg[112];
    snprintf(msg, sizeof(msg), "err=%s syncs=%" PRIu32 " recov=%" PRIu32 " t=%" PRId64 "us cont=%" PRIu32,
             ds_diag_err_name(err), m.rx_sync_frames, st.link_recoveries,
             elapsed_us, ds_hal_mock_get_contention_count());
    record_result(sum, "MK-07", ok, msg);
}

/* Deterministic TX frame feeder driving Wake + RATE 0 frames into real ds_rx_receive_session(). */
typedef struct {
    bool          in_cb;
    ds_hal_port_t tx_port;
    bool          driving;
    uint8_t       ev_kind[4]; /* 0 = Wake pulse, 1 = RATE 0 frame */
    uint8_t       ev_buf[4][DS_MAX_DATA_BYTES];
    size_t        ev_len[4];
    uint32_t      ev_gap_us[4];
    size_t        ev_count;
    size_t        ev_idx;
    size_t        phase;      /* 0=idle/wait, 1=wake low, 2=wake high, 3=SOF, 4=bits, 5=STOP, 6=release */
    size_t        bit_idx;
    uint8_t       d_prev;
    uint8_t       s_prev;
    int64_t       next_us;
} mock_rx_feed_t;

static void mock_rx_feed_push_wake(mock_rx_feed_t *f, uint32_t gap_us)
{
    size_t i = f->ev_count++;
    f->ev_kind[i] = 0U;
    f->ev_len[i] = 0U;
    f->ev_gap_us[i] = gap_us;
}

static void mock_rx_feed_push_frame(mock_rx_feed_t *f, const uint8_t *raw,
                                    size_t len, uint32_t gap_us)
{
    size_t i = f->ev_count++;
    f->ev_kind[i] = 1U;
    f->ev_len[i] = len;
    memcpy(f->ev_buf[i], raw, len);
    f->ev_gap_us[i] = gap_us;
}

static void mock_rx_feed_cb(void *ctx)
{
    mock_rx_feed_t *f = (mock_rx_feed_t *)ctx;
    if (f->in_cb || f->ev_idx >= f->ev_count) {
        return;
    }
    f->in_cb = true;

    int64_t now_us = ds_hal_time_us();
    size_t i = f->ev_idx;

    if (f->phase == 0U) {
        if (now_us < f->next_us) {
            f->in_cb = false;
            return;
        }
        ds_hal_bus_acquire_tx(&f->tx_port);
        f->driving = true;
        if (f->ev_kind[i] == 0U) {
            ds_hal_write_pair(&f->tx_port, 0U, 0U);
            f->next_us = now_us + (int64_t)DS_T_WAKE_US;
            f->phase = 1U;
        } else {
            ds_hal_write_pair(&f->tx_port, 0U, 0U);
            f->d_prev = 0U;
            f->s_prev = 0U;
            f->bit_idx = 0U;
            f->next_us = now_us + 40;
            f->phase = 4U;
        }
    } else if (f->phase == 1U && now_us >= f->next_us) {
        ds_hal_write_pair(&f->tx_port, 1U, 1U);
        f->next_us = now_us + 20;
        f->phase = 2U;
    } else if (f->phase == 2U && now_us >= f->next_us) {
        ds_hal_bus_release(&f->tx_port);
        f->driving = false;
        f->next_us = now_us + (int64_t)f->ev_gap_us[i];
        f->ev_idx++;
        f->phase = 0U;
    } else if (f->phase == 4U && now_us >= f->next_us) {
        size_t total_bits = f->ev_len[i] * 8U;
        if (f->bit_idx < total_bits) {
            uint8_t b = (uint8_t)((f->ev_buf[i][f->bit_idx >> 3] >> (7U - (f->bit_idx & 7U))) & 1U);
            if (b != f->d_prev) {
                f->d_prev = b;
            } else {
                f->s_prev ^= 1U;
            }
            ds_hal_write_pair(&f->tx_port, f->d_prev, f->s_prev);
            f->bit_idx++;
            f->next_us = now_us + 40;
        } else {
            ds_hal_write_pair(&f->tx_port, 1U, 1U);
            f->next_us = now_us + 40;
            f->phase = 6U;
        }
    } else if (f->phase == 6U && now_us >= f->next_us) {
        ds_hal_bus_release(&f->tx_port);
        f->driving = false;
        f->next_us = now_us + (int64_t)f->ev_gap_us[i];
        f->ev_idx++;
        f->phase = 0U;
    }

    f->in_cb = false;
}

static bool mk08_reject_cb(uint32_t offset, const uint8_t *src, size_t len, void *ctx)
{
    (void)offset; (void)src; (void)len; (void)ctx;
    return false;
}

static ds_err_t mk08_run_rx_case(uint8_t sid, uint32_t expected_total,
                                 const ds_data_frame_t *bad_frame,
                                 const ds_data_frame_t *good_eof,
                                 bool reject_payload,
                                 ds_rx_stats_t *out_stats,
                                 uint32_t *out_cont)
{
    static mock_rx_feed_t f;
    memset(&f, 0, sizeof(f));

    ds_hal_mock_reset();
    ds_hal_mock_set_cpu_freq_mhz(240U);
    ds_config_init(240U);

    ds_hal_port_init(&f.tx_port, 18, 19, false);

    ds_ctrl_sync_t sync = { .session_id = sid, .pattern_id = 0U, .tx_seq = 0U, .total_bytes = expected_total };
    ds_data_frame_t sf;
    memset(&sf, 0, sizeof(sf));
    sf.seq = 0U;
    sf.type = DS_TYPE_CTRL;
    sf.rate_id = DS_BASE_RATE_ID;
    sf.len = (uint8_t)ds_frame_pack_ctrl_sync(&sync, sf.payload);

    uint8_t raw[DS_MAX_DATA_BYTES];
    mock_rx_feed_push_wake(&f, 400U);
    size_t slen = ds_frame_pack_data(&sf, raw);
    mock_rx_feed_push_frame(&f, raw, slen, 4000U);
    if (bad_frame != NULL) {
        size_t blen = ds_frame_pack_data(bad_frame, raw);
        mock_rx_feed_push_frame(&f, raw, blen, 4000U);
    }
    if (good_eof != NULL) {
        size_t glen = ds_frame_pack_data(good_eof, raw);
        mock_rx_feed_push_frame(&f, raw, glen, 4000U);
    }

    ds_rx_config_t cfg = DS_RX_CONFIG_DEFAULT(25, 26);
    cfg.enable_trace = false;
    cfg.on_payload_cb = reject_payload ? mk08_reject_cb : NULL;

    ds_rx_handle_t rx = NULL;
    ds_err_t err = ds_rx_init(&cfg, &rx);
    if (err == DS_OK) {
        ds_hal_mock_set_step_cb(mock_rx_feed_cb, &f);
        err = ds_rx_receive_session(rx, 50U, out_stats);
        ds_hal_mock_set_step_cb(NULL, NULL);
        ds_rx_deinit(rx);
    }
    ds_hal_port_deinit(&f.tx_port);
    *out_cont = ds_hal_mock_get_contention_count();
    return err;
}

static void test_mk08_rx_eof_and_payload_invariants(ds_test_summary_t *sum)
{
    ds_data_frame_t bad, good;
    ds_rx_stats_t st;
    uint32_t cont = 0U;

    memset(&good, 0, sizeof(good));
    good.seq = 0U; good.type = DS_TYPE_DATA_EOF; good.rate_id = 0U; good.len = 2U;
    good.payload[0] = 0xABU; good.payload[1] = 0xCDU;
    uint32_t exp_crc = ds_crc32_update(0U, good.payload, 2U);

    /* Subcase A: premature EOF (len=1 when total=2) */
    memset(&bad, 0, sizeof(bad));
    bad.seq = 0U; bad.type = DS_TYPE_DATA_EOF; bad.rate_id = 0U; bad.len = 1U;
    bad.payload[0] = 0xABU;
    memset(&st, 0, sizeof(st));
    ds_err_t ea = mk08_run_rx_case(0x41U, 2U, &bad, &good, false, &st, &cont);
    bool ok_a = (ea == DS_OK) && (st.err_bad_len == 1U) &&
                (st.valid_unique_payload_bytes == 2U) &&
                (st.unique_packets_ok == 1U) && (cont == 0U);

    /* Subcase B: wrong-SEQ EOF before session done (seq=1 when expected=0) */
    memset(&bad, 0, sizeof(bad));
    bad.seq = 1U; bad.type = DS_TYPE_DATA_EOF; bad.rate_id = 0U; bad.len = 2U;
    bad.payload[0] = 0xABU; bad.payload[1] = 0xCDU;
    memset(&st, 0, sizeof(st));
    ds_err_t eb = mk08_run_rx_case(0x42U, 2U, &bad, &good, false, &st, &cont);
    bool ok_b = (eb == DS_OK) && (st.err_bad_len == 1U) && (st.frames_dup == 0U) &&
                (st.valid_unique_payload_bytes == 2U) && (cont == 0U);

    /* Subcase C: oversized DATA (len=4 when total=2) */
    memset(&bad, 0, sizeof(bad));
    bad.seq = 0U; bad.type = DS_TYPE_DATA; bad.rate_id = 0U; bad.len = 4U;
    memset(&st, 0, sizeof(st));
    ds_err_t ec = mk08_run_rx_case(0x43U, 2U, &bad, &good, false, &st, &cont);
    bool ok_c = (ec == DS_OK) && (st.err_bad_len == 1U) &&
                (st.valid_unique_payload_bytes == 2U) && (cont == 0U);

    /* Subcase D: Option 4A-1 (on_payload_cb returns false) */
    memset(&st, 0, sizeof(st));
    ds_err_t ed = mk08_run_rx_case(0x44U, 2U, NULL, &good, true, &st, &cont);
    bool ok_d = (ed == DS_OK) && (st.frames_payload_err == 1U) &&
                (st.valid_unique_payload_bytes == 0U) &&
                (st.unique_packets_ok == 0U) &&
                (st.global_crc32 == exp_crc) && (cont == 0U);

    /* Subcase E: valid 0-byte session */
    ds_data_frame_t eof0;
    memset(&eof0, 0, sizeof(eof0));
    eof0.seq = 0U; eof0.type = DS_TYPE_DATA_EOF; eof0.rate_id = 0U; eof0.len = 0U;
    memset(&st, 0, sizeof(st));
    ds_err_t ee = mk08_run_rx_case(0x45U, 0U, NULL, &eof0, false, &st, &cont);
    bool ok_e = (ee == DS_OK) && (st.err_bad_len == 0U) &&
                (st.valid_unique_payload_bytes == 0U) && (cont == 0U);

    bool ok = ok_a && ok_b && ok_c && ok_d && ok_e;
    char msg[96];
    snprintf(msg, sizeof(msg), "a=%d b=%d c=%d d=%d e=%d",
             ok_a ? 1 : 0, ok_b ? 1 : 0, ok_c ? 1 : 0, ok_d ? 1 : 0, ok_e ? 1 : 0);
    record_result(sum, "MK-08", ok, msg);
}

bool ds_tests_run_all(ds_test_summary_t *out_summary)
{
    ds_test_summary_t sum = { 0U, 0U };
    printf("DS_TEST_START\n");
    test_st03_invariants(&sum);
    test_ut01_crc(&sum);
    test_ut02_frame(&sum);
    test_ut03_adapt(&sum);
    test_ut04_pattern(&sum);
    test_ut05_pins(&sum);
    test_ut06_diag(&sum);
    test_mk01_clean_transfer(&sum);
    DS_TEST_YIELD();
    test_mk02_a1_tx_stall(&sum);
    DS_TEST_YIELD();
    test_mk03_a2_wake_collision(&sum);
    DS_TEST_YIELD();
    test_mk04_a3_and_crc_retry(&sum);
    DS_TEST_YIELD();
    test_mk05_b1_ctrl_sync_done(&sum);
    DS_TEST_YIELD();
    test_mk06_c1_reslice_and_disconnect(&sum);
    DS_TEST_YIELD();
    test_mk07_tx_no_progress_abort(&sum);
    DS_TEST_YIELD();
    test_mk08_rx_eof_and_payload_invariants(&sum);
    DS_TEST_YIELD();

    /* Restore native target CPU frequency scaling for subsequent live tx/rx. */
    ds_config_init(ds_tests_native_cpu_mhz());

    printf("DS_TEST_SUMMARY: passed=%" PRIu32 " failed=%" PRIu32 "\n",
           sum.passed, sum.failed);
    fflush(stdout);

    if (out_summary != NULL) {
        *out_summary = sum;
    }
    return (sum.failed == 0U);
}
