#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ds_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* HDR0 bitfields: SEQ[7], LEN[6:0] (0..64) */
#define DS_HDR0_SEQ_MASK         0x80U
#define DS_HDR0_SEQ_SHIFT        7U
#define DS_HDR0_LEN_MASK         0x7FU

/* HDR1 bitfields: TYPE[7:6], RETRY[5], RSVD[4]=0, RATE_ID[3:0] */
#define DS_HDR1_TYPE_MASK        0xC0U
#define DS_HDR1_TYPE_SHIFT       6U
#define DS_HDR1_RETRY_MASK       0x20U
#define DS_HDR1_RETRY_SHIFT      5U
#define DS_HDR1_RSVD_MASK        0x10U
#define DS_HDR1_RATE_MASK        0x0FU

/* ACK ACTRL bitfields: ATYPE[7:6], ACK_SEQ[5], DUP_FLAG[4], CUR_RATE_ECHO[3:0] */
#define DS_ACTRL_ATYPE_MASK      0xC0U
#define DS_ACTRL_ATYPE_SHIFT     6U
#define DS_ACTRL_SEQ_MASK        0x20U
#define DS_ACTRL_SEQ_SHIFT       5U
#define DS_ACTRL_DUP_MASK        0x10U
#define DS_ACTRL_DUP_SHIFT       4U
#define DS_ACTRL_RATE_MASK       0x0FU

/* ACK CH_QUALITY bitfields: GLITCH_WARN[7], ERR_RATIO_PCT[6:0] (0..100) */
#define DS_CHQ_GLITCH_WARN_MASK  0x80U
#define DS_CHQ_ERR_RATIO_MASK    0x7FU

/* Fixed CTRL payload lengths */
#define DS_CTRL_SYNC_LEN         8U
#define DS_CTRL_STATS_LEN        9U

/** DATA/CTRL frame type (HDR1[7:6]). */
typedef enum {
    DS_TYPE_DATA     = 0U,
    DS_TYPE_DATA_EOF = 1U,
    DS_TYPE_CTRL     = 2U,
} ds_frame_type_t;

/** ACK frame type (ACTRL[7:6]). */
typedef enum {
    DS_ATYPE_ACK      = 0U,
    DS_ATYPE_DONE     = 1U,
    DS_ATYPE_CTRL_ACK = 2U,
} ds_ack_type_t;

/** Control frame opcodes (payload[0] when TYPE == DS_TYPE_CTRL). */
typedef enum {
    DS_CTRL_SYNC  = 0x01U,
    DS_CTRL_STATS = 0x03U,
} ds_ctrl_op_t;

/** Parsed or to-be-packed DATA / CTRL frame. */
typedef struct {
    uint8_t seq;      /* HDR0[7]: 0 or 1 */
    uint8_t len;      /* HDR0[6:0]: 0..64 */
    uint8_t type;     /* HDR1[7:6]: ds_frame_type_t */
    uint8_t retry;    /* HDR1[5]: 0 or 1 */
    uint8_t rate_id;  /* HDR1[3:0]: 0..11 */
    uint8_t payload[DS_MAX_PAYLOAD_LEN];
} ds_data_frame_t;

/** Parsed or to-be-packed ACK frame. */
typedef struct {
    uint8_t atype;          /* ACTRL[7:6]: ds_ack_type_t */
    uint8_t ack_seq;        /* ACTRL[5]: 0 or 1 */
    uint8_t dup_flag;       /* ACTRL[4]: 0 or 1 */
    uint8_t cur_rate_echo;  /* ACTRL[3:0]: 0..11 */
    uint8_t glitch_warn;    /* CH_QUALITY[7]: 1 when glitch_count >= 2 */
    uint8_t err_ratio_pct;  /* CH_QUALITY[6:0]: 0..100 */
} ds_ack_frame_t;

/** CTRL_SYNC payload fields (opcode 0x01, len 8). */
typedef struct {
    uint8_t  session_id;
    uint8_t  pattern_id;
    uint8_t  tx_seq;
    uint32_t total_bytes;
} ds_ctrl_sync_t;

/** CTRL_STATS payload fields (opcode 0x03, len 9). */
typedef struct {
    uint32_t total_tx_frames;
    uint32_t global_crc32;
} ds_ctrl_stats_t;

/**
 * @brief Pack a DATA/CTRL frame with HDR0, HDR1, payload, and big-endian CRC-16.
 * @return Total frame byte length (2 + len + 2), or 0 if invalid.
 */
size_t ds_frame_pack_data(const ds_data_frame_t *f, uint8_t out[DS_MAX_DATA_BYTES]);

/**
 * @brief Validate length/header/CRC-16 and unpack a DATA/CTRL frame.
 * @param rx_rate_id Active receive rate used to enforce max_payload(R_old).
 */
ds_err_t ds_frame_unpack_data(const uint8_t *raw, size_t raw_len,
                              uint8_t rx_rate_id, ds_data_frame_t *out);

/**
 * @brief Pack a 3-byte ACK frame with ACTRL, CH_QUALITY, and CRC-8.
 * @return DS_ACK_BYTES (3), or 0 on NULL pointer.
 */
size_t ds_frame_pack_ack(const ds_ack_frame_t *f, uint8_t out[DS_ACK_BYTES]);

/**
 * @brief Validate CRC-8 and unpack a 3-byte ACK frame.
 */
ds_err_t ds_frame_unpack_ack(const uint8_t *raw, size_t raw_len,
                             ds_ack_frame_t *out);

/**
 * @brief Compute CH_QUALITY byte from PHY counters (A3, C4).
 * GLITCH_WARN = (glitch_count >= DS_GLITCH_WARN_THRESH).
 * ERR_RATIO_PCT = min(100, (wrong_samples * 100) / right_samples) (or 100 if right==0 && wrong>0).
 */
uint8_t ds_frame_calc_ch_quality(uint32_t wrong_samples,
                                 uint32_t right_samples,
                                 uint16_t glitch_count);

/**
 * @brief PHY length callback: given HDR0 and ctx=(uint8_t *rx_rate_id),
 * return expected total frame bytes (2 + LEN + 2), or 0 if LEN is invalid.
 */
size_t ds_frame_expected_len_cb(uint8_t hdr0_byte, void *ctx);

/** Serialize CTRL_SYNC (8 bytes, little-endian total_bytes). */
size_t ds_frame_pack_ctrl_sync(const ds_ctrl_sync_t *s, uint8_t out[DS_CTRL_SYNC_LEN]);

/** Deserialize CTRL_SYNC (8 bytes). */
ds_err_t ds_frame_unpack_ctrl_sync(const uint8_t *payload, size_t len,
                                   ds_ctrl_sync_t *out);

/** Serialize CTRL_STATS (9 bytes, little-endian uint32 fields). */
size_t ds_frame_pack_ctrl_stats(const ds_ctrl_stats_t *s, uint8_t out[DS_CTRL_STATS_LEN]);

/** Deserialize CTRL_STATS (9 bytes). */
ds_err_t ds_frame_unpack_ctrl_stats(const uint8_t *payload, size_t len,
                                    ds_ctrl_stats_t *out);

#ifdef __cplusplus
}
#endif
