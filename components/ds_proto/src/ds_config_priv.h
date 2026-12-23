/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/**
 * @file ds_config_priv.h
 * @brief Các hằng số thời gian nội bộ và giao diện tra cứu bảng cấu hình tốc độ (RATE 0..11).
 *
 * Vai trò trong kiến trúc 4 tầng:
 * - Thuộc Tầng 2 (Cấu hình PHY & Tham số thời gian), dùng nội bộ bởi PHY (`ds_phy.c`),
 *   Framing (`ds_frame.c`) và máy trạng thái Tx/Rx (`ds_tx.c`, `ds_rx.c`).
 * - Định nghĩa các ngưỡng timeout cố định theo trường hợp xấu nhất (RATE 0) và các hàm tính
 *   khoảng bảo vệ (`T_guard_rx`, `T_guard_tx`, `T_idle_rearm`) cùng hàm kiểm chứng bất biến thời gian.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ds_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * Các hằng số thời gian & Timeout (tính theo trường hợp xấu nhất ở RATE 0)
 * ========================================================================= */
#define DS_T_WAKE_US                 150U   /**< Độ rộng xung Wake (0,0) mà Tx phát ra (us). */
#define DS_T_WAKE_MIN_VALID_US       80U    /**< Độ rộng tối thiểu của mức (0,0) để Rx chấp nhận là Wake hợp lệ (us). */
#define DS_T_WAKE_GAP_US             200U   /**< Khoảng nghỉ IDLE (1,1) sau xung Wake trước khi Tx gửi CTRL_SYNC (us). */
#define DS_T_BIT_TIMEOUT_US          200U   /**< Giới hạn chờ chuyển trạng thái bit = 5 * T_hold(0) = 200 us. */
#define DS_T_IDLE_REARM_MAX_US       80U    /**< Trần của IDLE_QUALIFY = min(80 us, 2 * T_hold(R)) để tái sẵn sàng bus. */
#define DS_MAX_GLITCH_PER_BIT        3U     /**< Số xung nhiễu (glitch) liên tiếp tối đa trên 1 bit trước khi báo GLITCH_FLOOD. */
#define DS_GLITCH_WARN_THRESH        2U     /**< Quy tắc C4: >= 2 glitch trong khung sẽ bật cờ `GLITCH_WARN` trong ACK. */
#define DS_T_GUARD_RX_MIN_US         15U    /**< Sàn khoảng bảo vệ đổi chiều bus của Rx: max(15 us, 4 * T_hold(R)). */
#define DS_T_GUARD_TX_MIN_US         20U    /**< Sàn khoảng bảo vệ đổi chiều bus của Tx: max(20 us, 4 * T_hold(R)). */
#define DS_T_RX_ACK_DEADLINE_US      400U   /**< Hạn chót Rx phải phát ACK; quá mốc này Rx hủy ACK để tránh đụng độ bus. */
#define DS_T_TX_ACK_TIMEOUT_US       500U   /**< Giới hạn thời gian Tx chờ SOF của khung ACK từ Rx (us). */
#define DS_T_RX_COMMIT_US            800U   /**< Độ dài cửa sổ TRIAL mà Rx chờ khung đầu tiên ở tốc độ mới `R_new` (us). */
#define DS_T_TX_RETRY_WAIT_SAME_US   1700U  /**< Thời gian lùi trước khi Tx truyền lại khi KHÔNG chuyển tốc độ (us). */
#define DS_T_TX_RETRY_WAIT_SWITCH_US 2600U  /**< Thời gian lùi trước khi Tx truyền lại khi CÓ chuyển tốc độ/TRIAL (us). */
#define DS_MAX_RETRIES               3U     /**< Số lần truyền lại tối đa ở 1 tốc độ (1 lần đầu + 3 lần retry = 4 lượt). */
#define DS_T_RX_FALLBACK_BASE_MS     50U    /**< Thời gian im lặng để Rx tự động hạ về tốc độ cơ sở RATE 0 (ms). */
#define DS_T_TX_RE_WAKE_DELAY_MS     65U    /**< Thời gian Tx chờ trước khi phát lại Wake ở RATE 0 để khôi phục liên kết (ms). */
#define DS_T_SYNC_PERIOD_MS          100U   /**< Chu kỳ Tx lặp lại cặp Wake + CTRL_SYNC khi chưa bắt tay được (ms). */
#define DS_T_SYNC_WAIT_MS            100U   /**< Thời gian Rx chờ khung CTRL_SYNC ngay sau khi nhận xung Wake (ms). */
#define DS_T_RX_EOF_LINGER_MS        10U    /**< Khoảng lưu lại sau DATA_EOF để Rx nhận gói trùng lặp (DUP) hoặc CTRL_STATS (ms). */
#define DS_T_RX_SESSION_TIMEOUT_MS   2000U  /**< Thời gian tối đa Rx chờ dữ liệu ở RATE 0 trước khi hủy phiên (ms). */
#define DS_T_TX_SESSION_ABORT_MS     3000U  /**< Giới hạn thời gian Tx cố khôi phục trước khi báo `DS_ERR_LINK_LOST` (ms). */

/** Macro tiện lợi cho phép truy cập bảng tốc độ dạng mảng `DS_RATE_TABLE[rate_id]`. */
#define DS_RATE_TABLE (ds_config_get_rate_table())

/**
 * @brief Quy đổi động `hold_cycles`, `win_start_cycles`, `win_step_cycles` từ `hold_ns`
 *        theo tần số CPU thực tế (`cpu_freq_mhz`).
 *
 * Hàm có tính bất biến khi gọi lại (idempotent) với cùng một tần số CPU.
 *
 * @param cpu_freq_mhz Tần số đồng hồ CPU hiện tại tính bằng MHz (ví dụ 240, 160, 80).
 */
void ds_config_init(uint32_t cpu_freq_mhz);

/** Trả về con trỏ chỉ-đọc tới toàn bộ mảng `DS_RATE_TABLE[0..DS_RATE_COUNT-1]`. */
const ds_rate_profile_t *ds_config_get_rate_table(void);

/** Trả về hồ sơ tốc độ ứng với `rate_id` (tự động kẹp trần về `DS_RATE_COUNT - 1` nếu vượt). */
const ds_rate_profile_t *ds_config_get_rate(uint8_t rate_id);

/** Trả về kích thước payload tối đa (byte) của mức tốc độ `rate_id` (16 / 32 / 64). */
uint8_t ds_config_max_payload(uint8_t rate_id);

/** Trả về thời gian đủ chuẩn IDLE `T_idle_rearm(R) = min(80 us, 2 * T_hold(R))` (us). */
uint32_t ds_config_idle_rearm_us(uint8_t rate_id);

/** Trả về khoảng bảo vệ đổi chiều của Rx: `T_guard_rx(R) = max(15 us, 4 * T_hold(R))` (us). */
uint32_t ds_config_guard_rx_us(uint8_t rate_id);

/** Trả về khoảng bảo vệ đổi chiều của Tx: `T_guard_tx(R) = max(20 us, 4 * T_hold(R))` (us). */
uint32_t ds_config_guard_tx_us(uint8_t rate_id);

/**
 * @brief Kiểm chứng toàn bộ 6 nhóm bất biến an toàn thời gian (toàn cục và từng mức RATE 0..11, mục B5).
 *
 * @return `true` nếu mọi bất đẳng thức an toàn và tham số hồ sơ đều thỏa mãn, ngược lại `false`.
 */
bool ds_config_verify_invariants(void);

#ifdef __cplusplus
}
#endif
