#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Number of physical rate profiles (RATE_ID 0..11). */
#define DS_RATE_COUNT       12U
/** Base recovery/handshake rate profile index. */
#define DS_BASE_RATE_ID     0U
/** Maximum payload length across all profiles (RATE 9..11). */
#define DS_MAX_PAYLOAD_LEN  64U
/** Maximum raw DATA/CTRL frame bytes: HDR0 + HDR1 + PAYLOAD + CRC16. */
#define DS_MAX_DATA_BYTES   (2U + DS_MAX_PAYLOAD_LEN + 2U)
/** Fixed ACK frame bytes: ACTRL + CH_QUALITY + CRC8. */
#define DS_ACK_BYTES        3U

/** Protocol and HAL error codes. */
typedef enum {
    DS_OK = 0,
    DS_ERR_ARG,
    DS_ERR_UNSAFE_PIN,       /* ds_hal_validate_pins() rejected GPIO pair */
    DS_ERR_NO_MEM,           /* Allocation failed during init() */
    DS_ERR_WAKE_DETECTED,    /* A2: (0,0) held >= 80 us while waiting for SOF */
    DS_ERR_TIMEOUT_WAKE,     /* No valid Wake pulse within timeout */
    DS_ERR_TIMEOUT_SOF,      /* No SOF within wait window (ACK or TRIAL) */
    DS_ERR_TIMEOUT_BIT,      /* Exceeded T_bit_timeout (200 us) */
    DS_ERR_TIMEOUT_STOP,     /* Missing STOP (1,1) after final bit */
    DS_ERR_TIMEOUT_SESSION,  /* Rx exceeded T_rx_session_timeout (2000 ms) */
    DS_ERR_LINK_LOST,        /* Tx exceeded T_tx_session_abort (3000 ms) */
    DS_ERR_DS_VIOLATION,     /* Both wires toggled within frame body */
    DS_ERR_GLITCH_FLOOD,     /* Exceeded DS_MAX_GLITCH_PER_BIT on one bit */
    DS_ERR_BAD_LEN,          /* LEN > max_payload(R_old) or frame too short */
    DS_ERR_BAD_CRC,          /* CRC-16 (DATA/CTRL) or CRC-8 (ACK) mismatch */
    DS_ERR_BAD_ECHO,         /* CUR_RATE_ECHO or ACK_SEQ mismatch */
    DS_ERR_DEADLINE_MISS,    /* Rx exceeded T_rx_ack_deadline -> ACK aborted */
    DS_ERR_MAX_RETRIES,      /* Exhausted retries on current rate */
    DS_ERR_WIRE_OPEN_D,      /* Diagnostic: wire D stuck high */
    DS_ERR_WIRE_OPEN_S,      /* Diagnostic: wire S stuck high */
} ds_err_t;

/** Tx state machine states (shared for diagnostics). */
typedef enum {
    TX_STATE_IDLE = 0,
    TX_STATE_WAKE_SYNC,
    TX_STATE_SEND_DATA,
    TX_STATE_WAIT_ACK,
    TX_STATE_RETRY_WAIT,
    TX_STATE_RECOVER_BASE,
    TX_STATE_DONE,
} ds_tx_state_t;

/** Rx state machine states (shared for diagnostics). */
typedef enum {
    RX_STATE_IDLE = 0,
    RX_STATE_WAIT_SYNC,
    RX_STATE_WAIT_DATA,
    RX_STATE_SEND_ACK,
    RX_STATE_WAIT_DATA_TRIAL,
    RX_STATE_WAIT_BASE_RECOVERY,
    RX_STATE_EOF_LINGER,
} ds_rx_state_t;

/** Per-rate timing, majority-vote, drive, and payload configuration. */
typedef struct {
    uint32_t hold_ns;           /* Nominal T_hold in nanoseconds */
    uint32_t hold_cycles;       /* Dynamically scaled via ds_hal_cpu_freq_mhz() */
    uint32_t win_start_cycles;  /* 20% of hold_cycles (skip rise/ringing) */
    uint32_t win_step_cycles;   /* Step inside [20%..75%] for vote_n samples */
    uint8_t  vote_n;            /* Odd majority-vote count: 9, 7, 5, or 3 */
    uint8_t  vote_thresh;       /* Threshold (> N/2): 5, 4, 3, or 2 */
    uint8_t  drive_low;         /* 1 = low drive (5mA, long wire), 0 = std (20mA) */
    uint8_t  max_payload;       /* 16 (RATE 0..5), 32 (6..8), 64 (9..11) */
} ds_rate_profile_t;

/** Tx session summary statistics. */
typedef struct {
    uint32_t total_tx_frames;
    uint32_t retransmissions;
    uint32_t ack_timeouts;
    uint32_t link_recoveries;
    uint32_t global_crc32;
} ds_tx_stats_t;

/** Rx session summary statistics and measurement timestamps. */
typedef struct {
    int64_t  t_wake_us;
    int64_t  t_data_start_us;
    int64_t  t_end_us;
    uint32_t rx_valid;
    uint32_t rx_crc_err;
    uint32_t err_ds_violation;
    uint32_t err_bit_timeout;
    uint32_t err_bad_len;
    uint32_t err_bad_stop;
    uint32_t err_glitch_flood;
    uint32_t err_glitch_total;
    uint32_t unique_packets_ok;
    uint32_t frames_dup;
    uint32_t frames_payload_err;
    uint32_t trial_reverts;
    uint32_t base_fallbacks;
    uint32_t rate_hist[DS_RATE_COUNT];
    uint64_t valid_unique_payload_bytes;
    uint32_t global_crc32;
    bool     has_tx_stats;
    uint32_t reported_tx_frames; /* Received via CTRL_STATS */
    uint32_t reported_tx_crc32;  /* Received via CTRL_STATS */
    uint8_t  session_id;         /* Session metadata from CTRL_SYNC */
    uint8_t  pattern_id;         /* Pattern ID from CTRL_SYNC */
    uint32_t expected_total_bytes; /* Expected payload size from CTRL_SYNC */
} ds_rx_stats_t;

#ifdef __cplusplus
}
#endif
