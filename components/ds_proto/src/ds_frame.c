#include "ds_frame.h"

#include <string.h>

#include "ds_config_priv.h"
#include "ds_crc.h"

static void ds_write_le32(uint8_t *dst, uint32_t v) {
    dst[0] = (uint8_t)(v & 0xFFU);
    dst[1] = (uint8_t)((v >> 8) & 0xFFU);
    dst[2] = (uint8_t)((v >> 16) & 0xFFU);
    dst[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static uint32_t ds_read_le32(const uint8_t *src) {
    return ((uint32_t)src[0]) |
           ((uint32_t)src[1] << 8) |
           ((uint32_t)src[2] << 16) |
           ((uint32_t)src[3] << 24);
}

size_t ds_frame_pack_data(const ds_data_frame_t *f, uint8_t out[DS_MAX_DATA_BYTES]) {
    if (f == NULL || out == NULL) {
        return 0U;
    }
    if (f->len > DS_MAX_PAYLOAD_LEN || f->type > DS_TYPE_CTRL || f->rate_id >= DS_RATE_COUNT) {
        return 0U;
    }

    out[0] = (uint8_t)(((f->seq & 1U) << DS_HDR0_SEQ_SHIFT) | (f->len & DS_HDR0_LEN_MASK));
    out[1] = (uint8_t)(((f->type & 0x03U) << DS_HDR1_TYPE_SHIFT) |
                       ((f->retry & 1U) << DS_HDR1_RETRY_SHIFT) |
                       (f->rate_id & DS_HDR1_RATE_MASK));

    if (f->len > 0U) {
        memcpy(&out[2], f->payload, f->len);
    }

    const size_t body_len = 2U + (size_t)f->len;
    const uint16_t crc = ds_crc16_ccitt(out, body_len);
    out[body_len] = (uint8_t)(crc >> 8);
    out[body_len + 1U] = (uint8_t)(crc & 0xFFU);

    return body_len + 2U;
}

ds_err_t ds_frame_unpack_data(const uint8_t *raw, size_t raw_len,
                              uint8_t rx_rate_id, ds_data_frame_t *out) {
    if (raw == NULL || out == NULL || rx_rate_id >= DS_RATE_COUNT) {
        return DS_ERR_ARG;
    }
    if (raw_len < 4U || raw_len > DS_MAX_DATA_BYTES) {
        return DS_ERR_BAD_LEN;
    }

    const uint8_t len = (uint8_t)(raw[0] & DS_HDR0_LEN_MASK);
    const uint8_t max_len = ds_config_max_payload(rx_rate_id);
    if (len > max_len || len > DS_MAX_PAYLOAD_LEN || raw_len != (size_t)(4U + len)) {
        return DS_ERR_BAD_LEN;
    }

    const size_t body_len = 2U + (size_t)len;
    const uint16_t calc_crc = ds_crc16_ccitt(raw, body_len);
    const uint16_t rx_crc = (uint16_t)(((uint16_t)raw[body_len] << 8) | raw[body_len + 1U]);
    if (calc_crc != rx_crc) {
        return DS_ERR_BAD_CRC;
    }

    const uint8_t type = (uint8_t)((raw[1] & DS_HDR1_TYPE_MASK) >> DS_HDR1_TYPE_SHIFT);
    const uint8_t rate_id = (uint8_t)(raw[1] & DS_HDR1_RATE_MASK);
    if (type > DS_TYPE_CTRL || rate_id >= DS_RATE_COUNT || (raw[1] & DS_HDR1_RSVD_MASK) != 0U) {
        return DS_ERR_BAD_CRC;
    }

    out->seq = (uint8_t)((raw[0] & DS_HDR0_SEQ_MASK) >> DS_HDR0_SEQ_SHIFT);
    out->len = len;
    out->type = type;
    out->retry = (uint8_t)((raw[1] & DS_HDR1_RETRY_MASK) >> DS_HDR1_RETRY_SHIFT);
    out->rate_id = rate_id;
    if (len > 0U) {
        memcpy(out->payload, &raw[2], len);
    }

    return DS_OK;
}

size_t ds_frame_pack_ack(const ds_ack_frame_t *f, uint8_t out[DS_ACK_BYTES]) {
    if (f == NULL || out == NULL) {
        return 0U;
    }
    if (f->atype > DS_ATYPE_CTRL_ACK || f->cur_rate_echo >= DS_RATE_COUNT) {
        return 0U;
    }

    const uint8_t pct = (f->err_ratio_pct > 100U) ? 100U : f->err_ratio_pct;
    out[0] = (uint8_t)(((f->atype & 0x03U) << DS_ACTRL_ATYPE_SHIFT) |
                       ((f->ack_seq & 1U) << DS_ACTRL_SEQ_SHIFT) |
                       ((f->dup_flag & 1U) << DS_ACTRL_DUP_SHIFT) |
                       (f->cur_rate_echo & DS_ACTRL_RATE_MASK));
    out[1] = (uint8_t)(((f->glitch_warn & 1U) << 7) | (pct & DS_CHQ_ERR_RATIO_MASK));
    out[2] = ds_crc8_autosar(out, 2U);

    return DS_ACK_BYTES;
}

ds_err_t ds_frame_unpack_ack(const uint8_t *raw, size_t raw_len,
                             ds_ack_frame_t *out) {
    if (raw == NULL || out == NULL) {
        return DS_ERR_ARG;
    }
    if (raw_len != DS_ACK_BYTES) {
        return DS_ERR_BAD_LEN;
    }
    if (ds_crc8_autosar(raw, 2U) != raw[2]) {
        return DS_ERR_BAD_CRC;
    }

    const uint8_t atype = (uint8_t)((raw[0] & DS_ACTRL_ATYPE_MASK) >> DS_ACTRL_ATYPE_SHIFT);
    const uint8_t rate_echo = (uint8_t)(raw[0] & DS_ACTRL_RATE_MASK);
    if (atype > DS_ATYPE_CTRL_ACK || rate_echo >= DS_RATE_COUNT) {
        return DS_ERR_BAD_ECHO;
    }

    uint8_t pct = (uint8_t)(raw[1] & DS_CHQ_ERR_RATIO_MASK);
    if (pct > 100U) {
        pct = 100U;
    }

    out->atype = atype;
    out->ack_seq = (uint8_t)((raw[0] & DS_ACTRL_SEQ_MASK) >> DS_ACTRL_SEQ_SHIFT);
    out->dup_flag = (uint8_t)((raw[0] & DS_ACTRL_DUP_MASK) >> DS_ACTRL_DUP_SHIFT);
    out->cur_rate_echo = rate_echo;
    out->glitch_warn = (uint8_t)((raw[1] & DS_CHQ_GLITCH_WARN_MASK) >> 7);
    out->err_ratio_pct = pct;

    return DS_OK;
}

uint8_t ds_frame_calc_ch_quality(uint32_t wrong_samples,
                                 uint32_t right_samples,
                                 uint16_t glitch_count) {
    const uint8_t glitch_warn = (glitch_count >= DS_GLITCH_WARN_THRESH) ? 1U : 0U;
    uint32_t pct = 0U;

    if (right_samples > 0U) {
        uint64_t scaled = ((uint64_t)wrong_samples * 100ULL) / (uint64_t)right_samples;
        pct = (scaled > 100ULL) ? 100U : (uint32_t)scaled;
    } else if (wrong_samples > 0U) {
        pct = 100U;
    }

    return (uint8_t)((glitch_warn << 7) | (uint8_t)(pct & DS_CHQ_ERR_RATIO_MASK));
}

size_t ds_frame_expected_len_cb(uint8_t hdr0_byte, void *ctx) {
    const uint8_t rx_rate_id = (ctx != NULL) ? *(const uint8_t *)ctx : DS_BASE_RATE_ID;
    if (rx_rate_id >= DS_RATE_COUNT) {
        return 0U;
    }
    const uint8_t len = (uint8_t)(hdr0_byte & DS_HDR0_LEN_MASK);
    if (len > ds_config_max_payload(rx_rate_id) || len > DS_MAX_PAYLOAD_LEN) {
        return 0U;
    }
    return (size_t)(4U + len);
}

size_t ds_frame_pack_ctrl_sync(const ds_ctrl_sync_t *s, uint8_t out[DS_CTRL_SYNC_LEN]) {
    if (s == NULL || out == NULL) {
        return 0U;
    }
    out[0] = (uint8_t)DS_CTRL_SYNC;
    out[1] = s->session_id;
    out[2] = s->pattern_id;
    out[3] = (uint8_t)(s->tx_seq & 1U);
    ds_write_le32(&out[4], s->total_bytes);
    return DS_CTRL_SYNC_LEN;
}

ds_err_t ds_frame_unpack_ctrl_sync(const uint8_t *payload, size_t len,
                                   ds_ctrl_sync_t *out) {
    if (payload == NULL || out == NULL) {
        return DS_ERR_ARG;
    }
    if (len != DS_CTRL_SYNC_LEN || payload[0] != (uint8_t)DS_CTRL_SYNC) {
        return DS_ERR_BAD_LEN;
    }
    out->session_id = payload[1];
    out->pattern_id = payload[2];
    out->tx_seq = (uint8_t)(payload[3] & 1U);
    out->total_bytes = ds_read_le32(&payload[4]);
    return DS_OK;
}

size_t ds_frame_pack_ctrl_stats(const ds_ctrl_stats_t *s, uint8_t out[DS_CTRL_STATS_LEN]) {
    if (s == NULL || out == NULL) {
        return 0U;
    }
    out[0] = (uint8_t)DS_CTRL_STATS;
    ds_write_le32(&out[1], s->total_tx_frames);
    ds_write_le32(&out[5], s->global_crc32);
    return DS_CTRL_STATS_LEN;
}

ds_err_t ds_frame_unpack_ctrl_stats(const uint8_t *payload, size_t len,
                                    ds_ctrl_stats_t *out) {
    if (payload == NULL || out == NULL) {
        return DS_ERR_ARG;
    }
    if (len != DS_CTRL_STATS_LEN || payload[0] != (uint8_t)DS_CTRL_STATS) {
        return DS_ERR_BAD_LEN;
    }
    out->total_tx_frames = ds_read_le32(&payload[1]);
    out->global_crc32 = ds_read_le32(&payload[5]);
    return DS_OK;
}
