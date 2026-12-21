#include "bench_pattern.h"

#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>

static uint32_t bench_mix32(uint32_t x)
{
    x ^= x >> 16;
    x *= 0x7FEB352DU;
    x ^= x >> 15;
    x *= 0x846CA68BU;
    x ^= x >> 16;
    return x;
}

static int append_fmt(char *buf, size_t buf_len, int pos, const char *fmt, ...)
    __attribute__((format(printf, 4, 5)));

static int append_fmt(char *buf, size_t buf_len, int pos, const char *fmt, ...)
{
    if (buf == NULL || buf_len == 0 || pos < 0) {
        return pos;
    }
    if ((size_t)pos >= buf_len) {
        return (int)(buf_len - 1U);
    }

    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(buf + pos, buf_len - (size_t)pos, fmt, args);
    va_end(args);

    if (n < 0) {
        return n;
    }
    if ((size_t)pos + (size_t)n >= buf_len) {
        return (int)(buf_len - 1U);
    }
    return pos + n;
}

const char *bench_pattern_name(uint8_t pattern_id)
{
    switch (pattern_id) {
        case BENCH_PAT_PRBS:      return "PRBS";
        case BENCH_PAT_ALT_AA55:  return "AA_55";
        case BENCH_PAT_RAMP:      return "RAMP";
        case BENCH_PAT_ALL_00:    return "ALL_00";
        case BENCH_PAT_ALL_FF:    return "ALL_FF";
        case BENCH_PAT_WALKING_1: return "WALK1";
        default:                  return "PRBS";
    }
}

uint8_t bench_pattern_byte(uint8_t pattern_id, uint32_t offset)
{
    switch (pattern_id) {
        case BENCH_PAT_PRBS:
            return (uint8_t)(bench_mix32(BENCH_PATTERN_SEED ^ offset) & 0xFFU);
        case BENCH_PAT_ALT_AA55:
            return ((offset & 1U) == 0U) ? 0xAAU : 0x55U;
        case BENCH_PAT_RAMP:
            return (uint8_t)(offset & 0xFFU);
        case BENCH_PAT_ALL_00:
            return 0x00U;
        case BENCH_PAT_ALL_FF:
            return 0xFFU;
        case BENCH_PAT_WALKING_1:
            return (uint8_t)(1U << (offset & 7U));
        default:
            return (uint8_t)(bench_mix32(BENCH_PATTERN_SEED ^ offset) & 0xFFU);
    }
}

void bench_pattern_fill(uint8_t pattern_id, uint32_t offset, uint8_t *dst, size_t len)
{
    if (dst == NULL) {
        return;
    }
    for (size_t i = 0; i < len; i++) {
        dst[i] = bench_pattern_byte(pattern_id, offset + (uint32_t)i);
    }
}

bool bench_pattern_verify(uint8_t pattern_id, uint32_t offset,
                          const uint8_t *src, size_t len,
                          uint32_t *first_mismatch_off)
{
    if (src == NULL && len > 0U) {
        if (first_mismatch_off != NULL) {
            *first_mismatch_off = offset;
        }
        return false;
    }
    for (size_t i = 0; i < len; i++) {
        uint8_t expected = bench_pattern_byte(pattern_id, offset + (uint32_t)i);
        if (src[i] != expected) {
            if (first_mismatch_off != NULL) {
                *first_mismatch_off = offset + (uint32_t)i;
            }
            return false;
        }
    }
    return true;
}

static void calc_rate_x100(uint64_t num_bytes, int64_t elapsed_us,
                           uint32_t *out_int, uint32_t *out_frac)
{
    if (elapsed_us <= 0) {
        *out_int = 0U;
        *out_frac = 0U;
        return;
    }
    /* kbps * 100 = (bytes * 8 * 1000000 / elapsed_us) / 1000 * 100 = (bytes * 800000) / elapsed_us */
    uint64_t kbps_x100 = (num_bytes * 800000ULL) / (uint64_t)elapsed_us;
    *out_int = (uint32_t)(kbps_x100 / 100ULL);
    *out_frac = (uint32_t)(kbps_x100 % 100ULL);
}

int bench_format_tx_report(const ds_tx_stats_t *st, uint32_t total_bytes,
                           int64_t elapsed_us, char *buf, size_t buf_len)
{
    if (st == NULL || buf == NULL || buf_len == 0U) {
        return -1;
    }

    uint32_t gp_int = 0U;
    uint32_t gp_frac = 0U;
    calc_rate_x100((uint64_t)total_bytes, elapsed_us, &gp_int, &gp_frac);

    int pos = 0;
    pos = append_fmt(buf, buf_len, pos,
                     "TX_REPORT bytes=%" PRIu32 " elapsed_us=%" PRId64
                     " goodput_kbps=%" PRIu32 ".%02" PRIu32
                     " frames=%" PRIu32 " retries=%" PRIu32
                     " ack_to=%" PRIu32 " recoveries=%" PRIu32
                     " crc32=0x%08" PRIX32 "\n",
                     total_bytes, elapsed_us, gp_int, gp_frac,
                     st->total_tx_frames, st->retransmissions,
                     st->ack_timeouts, st->link_recoveries,
                     st->global_crc32);
    return pos;
}

int bench_format_rx_report(const ds_rx_stats_t *st, char *buf, size_t buf_len)
{
    if (st == NULL || buf == NULL || buf_len == 0U) {
        return -1;
    }

    int64_t eff_us = (st->t_end_us > st->t_wake_us) ? (st->t_end_us - st->t_wake_us) : 0;
    int64_t ss_us  = (st->t_end_us > st->t_data_start_us && st->t_data_start_us > 0)
                         ? (st->t_end_us - st->t_data_start_us)
                         : 0;
    int64_t setup_us = (st->t_data_start_us > st->t_wake_us && st->t_wake_us > 0)
                           ? (st->t_data_start_us - st->t_wake_us)
                           : 0;

    uint32_t eff_int = 0U, eff_frac = 0U;
    uint32_t ss_int = 0U, ss_frac = 0U;
    calc_rate_x100(st->valid_unique_payload_bytes, eff_us, &eff_int, &eff_frac);
    calc_rate_x100(st->valid_unique_payload_bytes, ss_us, &ss_int, &ss_frac);

    uint32_t rx_phy_err = st->err_ds_violation + st->err_bit_timeout +
                          st->err_bad_len + st->err_bad_stop +
                          st->err_glitch_flood;

    int pos = 0;
    pos = append_fmt(buf, buf_len, pos,
                     "RX_REPORT bytes=%" PRIu64 " eff_us=%" PRId64 " ss_us=%" PRId64
                     " setup_us=%" PRId64
                     " eff_kbps=%" PRIu32 ".%02" PRIu32
                     " ss_kbps=%" PRIu32 ".%02" PRIu32
                     " crc32=0x%08" PRIX32 "\n",
                     st->valid_unique_payload_bytes, eff_us, ss_us, setup_us,
                     eff_int, eff_frac, ss_int, ss_frac, st->global_crc32);

    pos = append_fmt(buf, buf_len, pos,
                     "RX_COUNTS valid=%" PRIu32 " uniq_ok=%" PRIu32
                     " dup=%" PRIu32 " payload_err=%" PRIu32
                     " crc_err=%" PRIu32 " phy_err=%" PRIu32
                     " (ds=%" PRIu32 " to=%" PRIu32 " len=%" PRIu32
                     " stop=%" PRIu32 " gf=%" PRIu32 " gt=%" PRIu32 ")"
                     " reverts=%" PRIu32 " fallbacks=%" PRIu32 "\n",
                     st->rx_valid, st->unique_packets_ok,
                     st->frames_dup, st->frames_payload_err,
                     st->rx_crc_err, rx_phy_err,
                     st->err_ds_violation, st->err_bit_timeout,
                     st->err_bad_len, st->err_bad_stop,
                     st->err_glitch_flood, st->err_glitch_total,
                     st->trial_reverts, st->base_fallbacks);

    if (st->has_tx_stats && st->reported_tx_frames > 0U) {
        int32_t sync_miss = (int32_t)st->reported_tx_frames -
                            (int32_t)st->rx_valid -
                            (int32_t)st->rx_crc_err -
                            (int32_t)rx_phy_err;
        uint32_t drop_x100 = 0U;
        if (st->rx_valid < st->reported_tx_frames) {
            uint64_t lost = (uint64_t)(st->reported_tx_frames - st->rx_valid);
            drop_x100 = (uint32_t)((lost * 10000ULL) / (uint64_t)st->reported_tx_frames);
        }
        uint32_t delivery_x100 = (uint32_t)(((uint64_t)st->rx_valid * 10000ULL) /
                                            (uint64_t)st->reported_tx_frames);
        if (delivery_x100 > 10000U) {
            delivery_x100 = 10000U;
        }
        uint32_t retx_x100 = 0U;
        if (st->unique_packets_ok < st->reported_tx_frames) {
            uint64_t extra = (uint64_t)(st->reported_tx_frames - st->unique_packets_ok);
            retx_x100 = (uint32_t)((extra * 10000ULL) / (uint64_t)st->reported_tx_frames);
        }
        bool crc_match = (st->global_crc32 == st->reported_tx_crc32);
        pos = append_fmt(buf, buf_len, pos,
                         "RX_STATS tx_frames=%" PRIu32 " sync_miss=%" PRId32
                         " raw_pdr_pct=%" PRIu32 ".%02" PRIu32
                         " raw_drop_pct=%" PRIu32 ".%02" PRIu32
                         " retx_pct=%" PRIu32 ".%02" PRIu32
                         " tx_crc32=0x%08" PRIX32 " crc_match=%d\n",
                         st->reported_tx_frames, sync_miss,
                         delivery_x100 / 100U, delivery_x100 % 100U,
                         drop_x100 / 100U, drop_x100 % 100U,
                         retx_x100 / 100U, retx_x100 % 100U,
                         st->reported_tx_crc32, crc_match ? 1 : 0);
    } else {
        pos = append_fmt(buf, buf_len, pos, "RX_STATS has_tx_stats=0\n");
    }

    pos = append_fmt(buf, buf_len, pos, "RX_RATE_HIST:");
    for (uint32_t r = 0U; r < DS_RATE_COUNT; r++) {
        if (st->rate_hist[r] > 0U) {
            pos = append_fmt(buf, buf_len, pos, " R%" PRIu32 "=%" PRIu32,
                             r, st->rate_hist[r]);
        }
    }
    pos = append_fmt(buf, buf_len, pos, "\n");
    return pos;
}
