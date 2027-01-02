/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/**
 * @file ds_types.h
 * @brief Các kiểu dữ liệu, hằng số, mã lỗi và cấu trúc thống kê dùng chung toàn thư viện `ds_proto`.
 *
 * Vai trò trong kiến trúc 4 tầng:
 * - Được chia sẻ xuyên suốt cả 4 tầng (Tầng 1 HAL -> Tầng 2 PHY -> Tầng 3 Frame/Adapt/Diag
 *   -> Tầng 4 Phiên Tx/Rx & Facade API) nhằm đảm bảo hợp đồng dữ liệu thống nhất và không phụ thuộc
 *   vào SDK của nền tảng cụ thể.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Tổng số mức cấu hình tốc độ vật lý (RATE_ID từ 0 đến 13). */
#define DS_RATE_COUNT       14U
/** Chỉ số tốc độ cơ sở dùng cho bắt tay (handshake) và khôi phục liên kết (25 kbps). */
#define DS_BASE_RATE_ID     0U
/** Kích thước payload tối đa tính theo byte trên tất cả các mức tốc độ (giới hạn 7-bit `HDR0.LEN`, RATE 4..13). */
#define DS_MAX_PAYLOAD_LEN  127U
/** Kích thước thô tối đa của khung DATA/CTRL: HDR0(1) + HDR1(1) + PAYLOAD(<=127) + CRC16(2). */
#define DS_MAX_DATA_BYTES   (2U + DS_MAX_PAYLOAD_LEN + 2U)
/** Kích thước cố định của khung phản hồi ACK: ACTRL(1) + CH_QUALITY(1) + CRC8(1) = 3 byte. */
#define DS_ACK_BYTES        3U

/**
 * @brief Bảng mã lỗi chung cho toàn bộ giao thức `ds_proto` và lớp HAL.
 */
typedef enum {
    DS_OK = 0,               /**< Thành công, không có lỗi. */
    DS_ERR_ARG,              /**< Tham số truyền vào không hợp lệ (NULL, vượt miền, trùng chân). */
    DS_ERR_UNSAFE_PIN,       /**< `ds_hal_validate_pins()` từ chối cặp chân GPIO không an toàn. */
    DS_ERR_NO_MEM,           /**< Cấp phát bộ nhớ thất bại trong `init()` hoặc tràn bộ đệm nhận. */
    DS_ERR_WAKE_DETECTED,    /**< A2: Phát hiện mức (0,0) giữ >= 80 us khi đang chờ SOF (tín hiệu đánh thức mới). */
    DS_ERR_TIMEOUT_WAKE,     /**< Hết thời gian chờ xung Wake hợp lệ ở trạng thái nhàn rỗi. */
    DS_ERR_TIMEOUT_SOF,      /**< Không thấy ký hiệu SOF trong cửa sổ chờ (ACK hoặc TRIAL). */
    DS_ERR_TIMEOUT_BIT,      /**< Vượt quá `T_bit_timeout` (200 us) giữa hai lần chuyển trạng thái dây. */
    DS_ERR_TIMEOUT_STOP,     /**< Thiếu điều kiện STOP (1,1) sau bit cuối cùng của khung. */
    DS_ERR_TIMEOUT_SESSION,  /**< Bên nhận (Rx) vượt quá `T_rx_session_timeout` (2000 ms) không có dữ liệu. */
    DS_ERR_LINK_LOST,        /**< Bên gửi (Tx) vượt quá `T_tx_session_abort` (3000 ms) do mất kết nối hoàn toàn. */
    DS_ERR_DS_VIOLATION,     /**< Vi phạm mã hóa Data-Strobe: cả 2 dây D và S đổi trạng thái đồng thời trong thân khung. */
    DS_ERR_GLITCH_FLOOD,     /**< Số xung nhiễu (glitch) liên tiếp trên một bit vượt `DS_MAX_GLITCH_PER_BIT`. */
    DS_ERR_BAD_LEN,          /**< Trường LEN vượt `max_payload(R_old)` hoặc độ dài khung thô không khớp. */
    DS_ERR_BAD_CRC,          /**< Sai mã kiểm tra CRC-16 (khung DATA/CTRL) hoặc CRC-8 (khung ACK). */
    DS_ERR_BAD_ECHO,         /**< Sai trường phản hồi `CUR_RATE_ECHO` hoặc `ACK_SEQ` trong khung ACK. */
    DS_ERR_DEADLINE_MISS,    /**< Rx xử lý quá hạn `T_rx_ack_deadline` (400 us) nên phải hủy gửi ACK để tránh xung đột bus. */
    DS_ERR_MAX_RETRIES,      /**< Hết số lần truyền lại cho phép ở mức tốc độ hiện tại. */
    DS_ERR_WIRE_OPEN_D,      /**< Chẩn đoán: dây D bị hở mạch (luôn kẹt ở mức cao). */
    DS_ERR_WIRE_OPEN_S,      /**< Chẩn đoán: dây S bị hở mạch (luôn kẹt ở mức cao). */
} ds_err_t;

/**
 * @brief Các trạng thái máy trạng thái bên gửi (Tx FSM), dùng chung cho lớp chẩn đoán.
 */
typedef enum {
    TX_STATE_IDLE = 0,       /**< Nhàn rỗi, chưa có phiên truyền nào hoạt động. */
    TX_STATE_WAKE_SYNC,      /**< Đang phát xung Wake (0,0) và gửi khung điều khiển CTRL_SYNC. */
    TX_STATE_SEND_DATA,      /**< Đang truyền khung DATA hoặc DATA_EOF. */
    TX_STATE_WAIT_ACK,       /**< Đang chờ khung ACK phản hồi từ Rx. */
    TX_STATE_RETRY_WAIT,     /**< Đang chờ khoảng lùi (backoff) trước khi truyền lại khung. */
    TX_STATE_RECOVER_BASE,   /**< Đang hạ về RATE 0 và phát lại Wake để khôi phục liên kết. */
    TX_STATE_DONE,           /**< Đã hoàn tất phiên truyền (sau khi gửi CTRL_STATS nếu có). */
} ds_tx_state_t;

/**
 * @brief Các trạng thái máy trạng thái bên nhận (Rx FSM), dùng chung cho lớp chẩn đoán.
 */
typedef enum {
    RX_STATE_IDLE = 0,            /**< Nhàn rỗi, đang chờ xung Wake từ Tx. */
    RX_STATE_WAIT_SYNC,           /**< Đã nhận Wake hợp lệ, đang chờ khung CTRL_SYNC ở RATE 0. */
    RX_STATE_WAIT_DATA,           /**< Đang chờ khung DATA tiếp theo ở tốc độ đã cam kết `R_old`. */
    RX_STATE_SEND_ACK,            /**< Đang chuẩn bị và gửi khung ACK phản hồi. */
    RX_STATE_WAIT_DATA_TRIAL,     /**< Cửa sổ thử nghiệm (TRIAL) chờ khung đầu tiên ở tốc độ mới `R_new`. */
    RX_STATE_WAIT_BASE_RECOVERY,  /**< Đã tự động hạ về RATE 0 sau khi mất liên lạc, chờ Tx khôi phục. */
    RX_STATE_EOF_LINGER,          /**< Đã nhận DATA_EOF, lưu lại một khoảng ngắn để nhận bản sao (DUP) hoặc CTRL_STATS. */
} ds_rx_state_t;

/**
 * @brief Hồ sơ tham số vật lý cho từng mức tốc độ (RATE 0..13).
 *
 * Bất biến (invariants):
 * - `vote_n` phải là số lẻ >= 1 (1, 3, 5, 7 hoặc 9).
 * - `vote_thresh == (vote_n / 2) + 1`.
 * - `hold_cycles`, `win_start_cycles`, `win_step_cycles` được quy đổi động từ `hold_ns`
 *   theo tần số CPU thực tế thông qua `ds_config_init()`.
 */
typedef struct {
    uint32_t hold_ns;           /**< Thời gian giữ mỗi bit danh định `T_hold` (nanosecond). */
    uint32_t hold_cycles;       /**< Số chu kỳ CPU ứng với `T_hold`, quy đổi động qua `ds_hal_cpu_freq_mhz()`. */
    uint32_t win_start_cycles;  /**< Điểm bắt đầu lấy mẫu: 15% của `hold_cycles` (`vote_n > 1`) hoặc 20% (`vote_n == 1`). */
    uint32_t win_step_cycles;   /**< Bước nhảy chu kỳ giữa các mẫu bỏ phiếu trong dải [15%..55%] (`0` khi `vote_n == 1`). */
    uint8_t  vote_n;            /**< Số lần lấy mẫu lẻ cho bỏ phiếu đa số: 9, 7, 5, 3 hoặc 1. */
    uint8_t  vote_thresh;       /**< Ngưỡng thắng đa số (> N/2): tương ứng 5, 4, 3, 2 hoặc 1. */
    uint8_t  drive_low;         /**< 1 = dòng lái thấp (~5 mA, chống rung dây dài), 0 = dòng tiêu chuẩn (~20 mA). */
    uint8_t  max_payload;       /**< Payload tối đa mỗi khung (byte): 20 (R0), 44 (R1), 76 (R2), 120 (R3), 127 (R4..R13). */
} ds_rate_profile_t;

/**
 * @brief Bảng thống kê tổng kết một phiên truyền bên gửi (Tx).
 */
typedef struct {
    uint32_t total_tx_frames;   /**< Tổng số khung đã phát đi (bao gồm cả các lần truyền lại). */
    uint32_t retransmissions;   /**< Số lần phải truyền lại khung do lỗi/mất ACK. */
    uint32_t ack_timeouts;      /**< Số lần hết thời gian chờ ACK (`T_tx_ack_timeout`). */
    uint32_t link_recoveries;   /**< Số lần phải hạ về RATE 0 để khôi phục liên kết. */
    uint32_t global_crc32;      /**< Mã CRC-32 (IEEE 802.3) tích lũy trên toàn bộ dữ liệu payload đã gửi. */
} ds_tx_stats_t;

/**
 * @brief Bảng thống kê tổng kết và mốc thời gian đo đạc một phiên nhận bên nhận (Rx).
 */
typedef struct {
    int64_t  t_wake_us;                  /**< Mốc thời gian nhận được xung Wake hợp lệ (us). */
    int64_t  t_data_start_us;            /**< Mốc thời gian nhận khung dữ liệu hợp lệ đầu tiên (us). */
    int64_t  t_end_us;                   /**< Mốc thời gian kết thúc phiên nhận (us). */
    uint32_t rx_valid;                   /**< Tổng số khung qua kiểm tra CRC hợp lệ (gồm cả khung trùng lặp). */
    uint32_t rx_crc_err;                 /**< Số khung bị lỗi CRC-16 hoặc trường header không hợp lệ. */
    uint32_t err_ds_violation;           /**< Số lần vi phạm quy tắc mã hóa Data-Strobe (2 dây đổi cùng lúc). */
    uint32_t err_bit_timeout;            /**< Số lần quá thời gian chờ chuyển bit (`T_bit_timeout`). */
    uint32_t err_bad_len;                /**< Số khung có độ dài `LEN` không hợp lệ. */
    uint32_t err_bad_stop;               /**< Số khung thiếu điều kiện STOP (1,1) hợp lệ. */
    uint32_t err_glitch_flood;           /**< Số lần tràn ngưỡng nhiễu glitch liên tiếp trên một bit. */
    uint32_t err_glitch_total;           /**< Tổng số xung nhiễu glitch được phát hiện trong suốt phiên. */
    uint32_t unique_packets_ok;          /**< Số gói dữ liệu duy nhất (đúng thứ tự, không trùng lặp) đã nhận thành công. */
    uint32_t frames_dup;                 /**< Số khung trùng lặp (DUP) đã nhận (do ACK trước bị mất). */
    uint32_t frames_payload_err;         /**< Số lần callback ứng dụng `on_payload_cb` trả về `false`. */
    uint32_t trial_reverts;              /**< Số lần cửa sổ TRIAL chuyển tốc độ thất bại và quay lui về `R_old`. */
    uint32_t base_fallbacks;             /**< Số lần Rx tự động hạ về tốc độ cơ sở RATE 0 do mất tín hiệu. */
    uint32_t rate_hist[DS_RATE_COUNT];   /**< Biểu đồ tần suất số khung hợp lệ nhận được theo từng `RATE_ID` (0..13). */
    uint64_t valid_unique_payload_bytes; /**< Tổng số byte payload duy nhất hợp lệ đã bàn giao cho ứng dụng. */
    uint32_t global_crc32;               /**< Mã CRC-32 tích lũy trên toàn bộ payload duy nhất nhận được. */
    bool     has_tx_stats;               /**< `true` nếu đã nhận thành công khung CTRL_STATS từ Tx cuối phiên. */
    uint32_t reported_tx_frames;         /**< Tổng số khung Tx báo cáo qua CTRL_STATS. */
    uint32_t reported_tx_crc32;          /**< Mã CRC-32 toàn phiên do Tx báo cáo qua CTRL_STATS để đối chiếu. */
    uint8_t  session_id;                 /**< Mã định danh phiên nhận từ CTRL_SYNC. */
    uint8_t  pattern_id;                 /**< Mã mẫu dữ liệu (phục vụ benchmark/test) nhận từ CTRL_SYNC. */
    uint32_t expected_total_bytes;       /**< Tổng số byte payload kỳ vọng của phiên nhận từ CTRL_SYNC. */
} ds_rx_stats_t;

#ifdef __cplusplus
}
#endif
