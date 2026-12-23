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

/*
 * Trích xuất `to_copy = min(count, max_items)` sự kiện gần nhất theo thứ tự thời gian tăng dần (cũ -> mới):
 * - Nếu bộ đệm chưa vòng (`count < 256`): bắt đầu từ `count - to_copy`.
 * - Nếu bộ đệm đã vòng (`count == 256`): `head` là vị trí cũ nhất, lùi `to_copy` từ `head` bằng phép cộng modulo 256.
 */
size_t ds_diag_snapshot(const ds_trace_buf_t *buf, ds_trace_event_t *out,
                        size_t max_items) {
    if (buf == NULL || out == NULL || max_items == 0U || buf->count == 0U) {
        return 0U;
    }

    size_t to_copy = (buf->count < max_items) ? (size_t)buf->count : max_items;
    uint32_t start_idx;
    if (buf->count < DS_TRACE_CAPACITY) {
        start_idx = (uint32_t)(buf->count - (uint32_t)to_copy);
    } else {
        start_idx = (buf->head + (uint32_t)(DS_TRACE_CAPACITY - to_copy)) % DS_TRACE_CAPACITY;
    }

    for (size_t i = 0U; i < to_copy; i++) {
        out[i] = buf->events[(start_idx + (uint32_t)i) % DS_TRACE_CAPACITY];
    }
    return to_copy;
}

const char *ds_diag_err_name(ds_err_t err) {
    switch (err) {
        case DS_OK:                  return "OK";
        case DS_ERR_ARG:             return "ERR_ARG";
        case DS_ERR_UNSAFE_PIN:      return "ERR_UNSAFE_PIN";
        case DS_ERR_NO_MEM:          return "ERR_NO_MEM";
        case DS_ERR_WAKE_DETECTED:   return "ERR_WAKE_DETECTED";
        case DS_ERR_TIMEOUT_WAKE:    return "ERR_TIMEOUT_WAKE";
        case DS_ERR_TIMEOUT_SOF:     return "ERR_TIMEOUT_SOF";
        case DS_ERR_TIMEOUT_BIT:     return "ERR_TIMEOUT_BIT";
        case DS_ERR_TIMEOUT_STOP:    return "ERR_TIMEOUT_STOP";
        case DS_ERR_TIMEOUT_SESSION: return "ERR_TIMEOUT_SESSION";
        case DS_ERR_LINK_LOST:       return "ERR_LINK_LOST";
        case DS_ERR_DS_VIOLATION:    return "ERR_DS_VIOLATION";
        case DS_ERR_GLITCH_FLOOD:    return "ERR_GLITCH_FLOOD";
        case DS_ERR_BAD_LEN:         return "ERR_BAD_LEN";
        case DS_ERR_BAD_CRC:         return "ERR_BAD_CRC";
        case DS_ERR_BAD_ECHO:        return "ERR_BAD_ECHO";
        case DS_ERR_DEADLINE_MISS:   return "ERR_DEADLINE_MISS";
        case DS_ERR_MAX_RETRIES:     return "ERR_MAX_RETRIES";
        case DS_ERR_WIRE_OPEN_D:     return "ERR_WIRE_OPEN_D";
        case DS_ERR_WIRE_OPEN_S:     return "ERR_WIRE_OPEN_S";
        default:                     return "ERR_UNKNOWN";
    }
}

const char *ds_diag_ev_name(uint8_t ev) {
    switch ((ds_trace_ev_t)ev) {
        case DS_EV_NONE:             return "NONE";
        case DS_EV_TX_WAKE:          return "TX_WAKE";
        case DS_EV_TX_SYNC:          return "TX_SYNC";
        case DS_EV_TX_SEND:          return "TX_SEND";
        case DS_EV_TX_ACK_OK:        return "TX_ACK_OK";
        case DS_EV_TX_ACK_ERR:       return "TX_ACK_ERR";
        case DS_EV_TX_RETRY:         return "TX_RETRY";
        case DS_EV_TX_RECOVER:       return "TX_RECOVER";
        case DS_EV_TX_STATS:         return "TX_STATS";
        case DS_EV_TX_DONE:          return "TX_DONE";
        case DS_EV_RX_WAKE:          return "RX_WAKE";
        case DS_EV_RX_FALSE_WAKE:    return "RX_FALSE_WAKE";
        case DS_EV_RX_SYNC:          return "RX_SYNC";
        case DS_EV_RX_DATA_OK:       return "RX_DATA_OK";
        case DS_EV_RX_ACK_TX:        return "RX_ACK_TX";
        case DS_EV_RX_DEADLINE_MISS: return "RX_DEADLINE_MISS";
        case DS_EV_RX_TRIAL_START:   return "RX_TRIAL_START";
        case DS_EV_RX_TRIAL_COMMIT:  return "RX_TRIAL_COMMIT";
        case DS_EV_RX_TRIAL_REVERT:  return "RX_TRIAL_REVERT";
        case DS_EV_RX_BASE_FALLBACK: return "RX_BASE_FALLBACK";
        case DS_EV_RX_STATS:         return "RX_STATS";
        case DS_EV_RX_DONE:          return "RX_DONE";
        case DS_EV_WAKE_DET:         return "WAKE_DET";
        case DS_EV_ERR:              return "ERR";
        default:                     return "EV_UNKNOWN";
    }
}

const char *ds_diag_tx_state_name(uint8_t state) {
    switch ((ds_tx_state_t)state) {
        case TX_STATE_IDLE:         return "TX_IDLE";
        case TX_STATE_WAKE_SYNC:    return "TX_WAKE_SYNC";
        case TX_STATE_SEND_DATA:    return "TX_SEND_DATA";
        case TX_STATE_WAIT_ACK:     return "TX_WAIT_ACK";
        case TX_STATE_RETRY_WAIT:   return "TX_RETRY_WAIT";
        case TX_STATE_RECOVER_BASE: return "TX_RECOVER_BASE";
        case TX_STATE_DONE:         return "TX_DONE";
        default:                    return "TX_UNKNOWN";
    }
}

const char *ds_diag_rx_state_name(uint8_t state) {
    switch ((ds_rx_state_t)state) {
        case RX_STATE_IDLE:               return "RX_IDLE";
        case RX_STATE_WAIT_SYNC:          return "RX_WAIT_SYNC";
        case RX_STATE_WAIT_DATA:          return "RX_WAIT_DATA";
        case RX_STATE_SEND_ACK:           return "RX_SEND_ACK";
        case RX_STATE_WAIT_DATA_TRIAL:    return "RX_WAIT_DATA_TRIAL";
        case RX_STATE_WAIT_BASE_RECOVERY: return "RX_WAIT_BASE_RECOVERY";
        case RX_STATE_EOF_LINGER:         return "RX_EOF_LINGER";
        default:                          return "RX_UNKNOWN";
    }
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
    uint32_t start_idx;
    if (buf->count < DS_TRACE_CAPACITY) {
        start_idx = (uint32_t)(buf->count - (uint32_t)n);
    } else {
        start_idx = (buf->head + (uint32_t)(DS_TRACE_CAPACITY - n)) % DS_TRACE_CAPACITY;
    }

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
