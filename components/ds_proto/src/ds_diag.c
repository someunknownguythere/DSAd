/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/**
 * @file ds_diag.c
 * @brief Triển khai bộ đệm vòng chẩn đoán 256 phần tử trong RAM và các hàm chuyển chuỗi/định dạng.
 *
 * Vai trò trong kiến trúc 4 tầng:
 * - Thuộc Tầng 3 (Chẩn đoán & Ghi vết sự kiện).
 * - Cơ chế bộ đệm vòng 256 slot (`DS_TRACE_CAPACITY = 256`):
 *   + Ghi O(1) trực tiếp vào RAM (`DS_IRAM_ATTR`), tuyệt đối không gọi `printf` hay cấp phát động.
 *   + Con trỏ `head` luôn trỏ tới slot ghi tiếp theo (quay vòng về 0 khi chạm 256).
 *   + Khi chưa đầy (`count < 256`), dữ liệu hợp lệ nằm ở `[0 .. count-1]`.
 *   + Khi đã đầy (`count == 256`), dữ liệu mới ghi đè phần tử cũ nhất tại `head`; do đó
 *     để đọc `n` sự kiện gần nhất theo đúng thứ tự cũ -> mới, chỉ số bắt đầu là:
 *     `start_idx = (head + (256 - n)) % 256`.
 */
#include "ds_diag.h"

#include <stdio.h>
#include <string.h>

#include "hal/ds_hal.h"

void ds_diag_init(ds_trace_buf_t *buf, bool enabled, int64_t t_origin_us) {
    if (buf == NULL) {
        return;
    }
    memset(buf, 0, sizeof(*buf));
    buf->enabled = enabled;
    buf->t_origin_us = t_origin_us;
}

void ds_diag_reset(ds_trace_buf_t *buf, int64_t t_origin_us) {
    if (buf == NULL) {
        return;
    }
    buf->head = 0U;
    buf->count = 0U;
    buf->total_ev = 0U;
    buf->t_origin_us = t_origin_us;
}

/*
 * Ghi một bản ghi sự kiện 12 byte vào slot `events[head]` trong IRAM:
 * - Tính thời gian tương đối `t_rel_us = max(0, now_us - t_origin_us)`.
 * - Nén `seq` (1 bit cao) và `err` (7 bit thấp) vào chung một byte `seq_err`.
 * - Tiến `head` theo modulo `DS_TRACE_CAPACITY` (256), tăng `count` đến tối đa 256 và luôn tăng `total_ev`.
 */
DS_IRAM_ATTR void ds_diag_log(ds_trace_buf_t *buf, int64_t now_us, uint8_t ev,
                              uint8_t rate_id, uint8_t seq, ds_err_t err,
                              uint8_t quality, uint32_t info) {
    if (buf == NULL || !buf->enabled) {
        return;
    }

    int64_t dt = now_us - buf->t_origin_us;
    uint32_t t_rel = (dt > 0) ? (uint32_t)dt : 0U;

    ds_trace_event_t *slot = &buf->events[buf->head];
    slot->t_rel_us = t_rel;
    slot->ev = ev;
    slot->rate_id = rate_id;
    slot->seq_err = (uint8_t)(((seq & 1U) << 7) | ((uint8_t)err & 0x7FU));
    slot->quality = quality;
    slot->info = info;

    buf->head++;
    if (buf->head >= DS_TRACE_CAPACITY) {
        buf->head = 0U;
    }
    if (buf->count < DS_TRACE_CAPACITY) {
        buf->count++;
    }
    buf->total_ev++;
}

/* Tính chỉ số slot cũ nhất khi trích xuất `n` sự kiện gần nhất từ bộ đệm vòng. */
static uint32_t diag_ring_start(const ds_trace_buf_t *buf, size_t n) {
    if (buf->count < DS_TRACE_CAPACITY) {
        return (uint32_t)(buf->count - (uint32_t)n);
    }
    return (buf->head + (uint32_t)(DS_TRACE_CAPACITY - n)) % DS_TRACE_CAPACITY;
}

static const char *diag_lookup_name(const char *const *tbl, size_t tbl_len,
                                    uint32_t idx, const char *fallback) {
    return (idx < tbl_len && tbl[idx] != NULL) ? tbl[idx] : fallback;
}

/*
 * Trích xuất `to_copy = min(count, max_items)` sự kiện gần nhất theo thứ tự thời gian tăng dần (cũ -> mới):
 */
size_t ds_diag_snapshot(const ds_trace_buf_t *buf, ds_trace_event_t *out,
                        size_t max_items) {
    if (buf == NULL || out == NULL || max_items == 0U || buf->count == 0U) {
        return 0U;
    }

    size_t to_copy = (buf->count < max_items) ? (size_t)buf->count : max_items;
    uint32_t start_idx = diag_ring_start(buf, to_copy);
    for (size_t i = 0U; i < to_copy; i++) {
        out[i] = buf->events[(start_idx + (uint32_t)i) % DS_TRACE_CAPACITY];
    }
    return to_copy;
}

static const char *const s_err_names[] = {
    [DS_OK]                  = "OK",
    [DS_ERR_ARG]             = "ERR_ARG",
    [DS_ERR_UNSAFE_PIN]      = "ERR_UNSAFE_PIN",
    [DS_ERR_NO_MEM]          = "ERR_NO_MEM",
    [DS_ERR_WAKE_DETECTED]   = "ERR_WAKE_DETECTED",
    [DS_ERR_TIMEOUT_WAKE]    = "ERR_TIMEOUT_WAKE",
    [DS_ERR_TIMEOUT_SOF]     = "ERR_TIMEOUT_SOF",
    [DS_ERR_TIMEOUT_BIT]     = "ERR_TIMEOUT_BIT",
    [DS_ERR_TIMEOUT_STOP]    = "ERR_TIMEOUT_STOP",
    [DS_ERR_TIMEOUT_SESSION] = "ERR_TIMEOUT_SESSION",
    [DS_ERR_LINK_LOST]       = "ERR_LINK_LOST",
    [DS_ERR_DS_VIOLATION]    = "ERR_DS_VIOLATION",
    [DS_ERR_GLITCH_FLOOD]    = "ERR_GLITCH_FLOOD",
    [DS_ERR_BAD_LEN]         = "ERR_BAD_LEN",
    [DS_ERR_BAD_CRC]         = "ERR_BAD_CRC",
    [DS_ERR_BAD_ECHO]        = "ERR_BAD_ECHO",
    [DS_ERR_DEADLINE_MISS]   = "ERR_DEADLINE_MISS",
    [DS_ERR_MAX_RETRIES]     = "ERR_MAX_RETRIES",
    [DS_ERR_WIRE_OPEN_D]     = "ERR_WIRE_OPEN_D",
    [DS_ERR_WIRE_OPEN_S]     = "ERR_WIRE_OPEN_S",
};

static const char *const s_ev_names[] = {
    [DS_EV_NONE]             = "NONE",
    [DS_EV_TX_WAKE]          = "TX_WAKE",
    [DS_EV_TX_SYNC]          = "TX_SYNC",
    [DS_EV_TX_SEND]          = "TX_SEND",
    [DS_EV_TX_ACK_OK]        = "TX_ACK_OK",
    [DS_EV_TX_ACK_ERR]       = "TX_ACK_ERR",
    [DS_EV_TX_RETRY]         = "TX_RETRY",
    [DS_EV_TX_RECOVER]       = "TX_RECOVER",
    [DS_EV_TX_STATS]         = "TX_STATS",
    [DS_EV_TX_DONE]          = "TX_DONE",
    [DS_EV_RX_WAKE]          = "RX_WAKE",
    [DS_EV_RX_FALSE_WAKE]    = "RX_FALSE_WAKE",
    [DS_EV_RX_SYNC]          = "RX_SYNC",
    [DS_EV_RX_DATA_OK]       = "RX_DATA_OK",
    [DS_EV_RX_ACK_TX]        = "RX_ACK_TX",
    [DS_EV_RX_DEADLINE_MISS] = "RX_DEADLINE_MISS",
    [DS_EV_RX_TRIAL_START]   = "RX_TRIAL_START",
    [DS_EV_RX_TRIAL_COMMIT]  = "RX_TRIAL_COMMIT",
    [DS_EV_RX_TRIAL_REVERT]  = "RX_TRIAL_REVERT",
    [DS_EV_RX_BASE_FALLBACK] = "RX_BASE_FALLBACK",
    [DS_EV_RX_STATS]         = "RX_STATS",
    [DS_EV_RX_DONE]          = "RX_DONE",
    [DS_EV_WAKE_DET]         = "WAKE_DET",
    [DS_EV_ERR]              = "ERR",
};

static const char *const s_tx_state_names[] = {
    [TX_STATE_IDLE]         = "TX_IDLE",
    [TX_STATE_WAKE_SYNC]    = "TX_WAKE_SYNC",
    [TX_STATE_SEND_DATA]    = "TX_SEND_DATA",
    [TX_STATE_WAIT_ACK]     = "TX_WAIT_ACK",
    [TX_STATE_RETRY_WAIT]   = "TX_RETRY_WAIT",
    [TX_STATE_RECOVER_BASE] = "TX_RECOVER_BASE",
    [TX_STATE_DONE]         = "TX_DONE",
};

static const char *const s_rx_state_names[] = {
    [RX_STATE_IDLE]               = "RX_IDLE",
    [RX_STATE_WAIT_SYNC]          = "RX_WAIT_SYNC",
    [RX_STATE_WAIT_DATA]          = "RX_WAIT_DATA",
    [RX_STATE_SEND_ACK]           = "RX_SEND_ACK",
    [RX_STATE_WAIT_DATA_TRIAL]    = "RX_WAIT_DATA_TRIAL",
    [RX_STATE_WAIT_BASE_RECOVERY] = "RX_WAIT_BASE_RECOVERY",
    [RX_STATE_EOF_LINGER]         = "RX_EOF_LINGER",
};

const char *ds_diag_err_name(ds_err_t err) {
    if ((int)err < 0) {
        return "ERR_UNKNOWN";
    }
    return diag_lookup_name(s_err_names, sizeof(s_err_names) / sizeof(s_err_names[0]),
                            (uint32_t)err, "ERR_UNKNOWN");
}

const char *ds_diag_ev_name(uint8_t ev) {
    return diag_lookup_name(s_ev_names, sizeof(s_ev_names) / sizeof(s_ev_names[0]),
                            (uint32_t)ev, "EV_UNKNOWN");
}

const char *ds_diag_tx_state_name(uint8_t state) {
    return diag_lookup_name(s_tx_state_names, sizeof(s_tx_state_names) / sizeof(s_tx_state_names[0]),
                            (uint32_t)state, "TX_UNKNOWN");
}

const char *ds_diag_rx_state_name(uint8_t state) {
    return diag_lookup_name(s_rx_state_names, sizeof(s_rx_state_names) / sizeof(s_rx_state_names[0]),
                            (uint32_t)state, "RX_UNKNOWN");
}

int ds_diag_format_event(const ds_trace_event_t *e, char *dst, size_t dst_size) {
    if (e == NULL || dst == NULL || dst_size == 0U) {
        return 0;
    }
    const uint8_t seq = (uint8_t)((e->seq_err >> 7) & 1U);
    const ds_err_t err = (ds_err_t)(e->seq_err & 0x7FU);
    return snprintf(dst, dst_size,
                    "[+%luus] %-16s R=%u seq=%u err=%s q=%u info=%lu",
                    (unsigned long)e->t_rel_us,
                    ds_diag_ev_name(e->ev),
                    (unsigned)e->rate_id,
                    (unsigned)seq,
                    ds_diag_err_name(err),
                    (unsigned)e->quality,
                    (unsigned long)e->info);
}

/*
 * Định dạng nối tiếp tối đa `n` sự kiện gần nhất thành văn bản nhiều dòng (phân tách bởi '\n').
 * Luôn kiểm tra biên `dst_size` để tránh tràn bộ đệm và đảm bảo chuỗi kết thúc bằng '\0'.
 */
size_t ds_diag_format_trace(const ds_trace_buf_t *buf, char *dst,
                            size_t dst_size, size_t max_events) {
    if (buf == NULL || dst == NULL || dst_size == 0U) {
        return 0U;
    }
    dst[0] = '\0';
    if (buf->count == 0U) {
        return 0U;
    }

    size_t n = (max_events == 0U || max_events > (size_t)buf->count)
                   ? (size_t)buf->count
                   : max_events;
    uint32_t start_idx = diag_ring_start(buf, n);

    size_t pos = 0U;
    for (size_t i = 0U; i < n && (pos + 2U) < dst_size; i++) {
        const ds_trace_event_t *ev = &buf->events[(start_idx + (uint32_t)i) % DS_TRACE_CAPACITY];
        int w = ds_diag_format_event(ev, dst + pos, dst_size - pos);
        if (w <= 0) {
            break;
        }
        size_t adv = (size_t)w;
        if (adv >= (dst_size - pos)) {
            pos = dst_size - 1U;
            break;
        }
        pos += adv;
        if ((pos + 1U) < dst_size) {
            dst[pos++] = '\n';
            dst[pos] = '\0';
        }
    }
    return pos;
}

int ds_diag_format_tx_stats(const ds_tx_stats_t *st, char *dst, size_t dst_size) {
    if (st == NULL || dst == NULL || dst_size == 0U) {
        return 0;
    }
    return snprintf(dst, dst_size,
                    "TX_STATS frames=%lu retries=%lu ack_to=%lu recov=%lu crc32=0x%08lX",
                    (unsigned long)st->total_tx_frames,
                    (unsigned long)st->retransmissions,
                    (unsigned long)st->ack_timeouts,
                    (unsigned long)st->link_recoveries,
                    (unsigned long)st->global_crc32);
}

int ds_diag_format_rx_stats(const ds_rx_stats_t *st, char *dst, size_t dst_size) {
    if (st == NULL || dst == NULL || dst_size == 0U) {
        return 0;
    }
    return snprintf(dst, dst_size,
                    "RX_STATS sid=%u pat=%u bytes=%llu/%lu valid=%lu uniq=%lu dup=%lu "
                    "crc_err=%lu ds_viol=%lu bit_to=%lu bad_len=%lu bad_stop=%lu "
                    "gl_flood=%lu gl_tot=%lu revert=%lu fb=%lu crc32=0x%08lX",
                    (unsigned)st->session_id,
                    (unsigned)st->pattern_id,
                    (unsigned long long)st->valid_unique_payload_bytes,
                    (unsigned long)st->expected_total_bytes,
                    (unsigned long)st->rx_valid,
                    (unsigned long)st->unique_packets_ok,
                    (unsigned long)st->frames_dup,
                    (unsigned long)st->rx_crc_err,
                    (unsigned long)st->err_ds_violation,
                    (unsigned long)st->err_bit_timeout,
                    (unsigned long)st->err_bad_len,
                    (unsigned long)st->err_bad_stop,
                    (unsigned long)st->err_glitch_flood,
                    (unsigned long)st->err_glitch_total,
                    (unsigned long)st->trial_reverts,
                    (unsigned long)st->base_fallbacks,
                    (unsigned long)st->global_crc32);
}
