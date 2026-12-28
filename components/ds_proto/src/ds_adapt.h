/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/**
 * @file ds_adapt.h
 * @brief Giao diện thuật toán điều chỉnh tốc độ liên kết thích nghi 3 vùng trễ (3-zone hysteresis).
 *
 * Vai trò trong kiến trúc 4 tầng:
 * - Thuộc Tầng 3 (Điều khiển thích nghi — Link Rate Adaptation), được sử dụng bởi Tầng 4 (Tx FSM).
 * - Dựa trên phản hồi `CH_QUALITY` (`GLITCH_WARN`, `ERR_RATIO_PCT`) từ khung ACK và sự kiện timeout,
 *   quyết định tốc độ đề nghị `next_rate` (`R_new`) cho khung kế tiếp mà không gây dao động tốc độ
 *   (ping-pong) nhờ vùng trễ [3%..15%], chuỗi sạch `K_UP=2`, `COOLDOWN=12` gói và backoff mũ (`12..200`)
 *   khi tăng tốc thất bại lặp lại cùng một mức tốc độ.
 */
#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Ngưỡng tăng tốc (Vùng 1 - Xanh): `err_ratio_pct < 3%` và không có `glitch_warn`. */
#define DS_ADAPT_TH_UP_PCT     3U
/** Ngưỡng giảm tốc (Vùng 3 - Đỏ): `err_ratio_pct > 15%` -> lập tức đề nghị hạ 1 bậc và kích hoạt cooldown. */
#define DS_ADAPT_TH_DOWN_PCT   15U
/** Số ACK sạch liên tiếp cần tích lũy (2 gói) trước khi đề nghị tăng 1 bậc tốc độ. */
#define DS_ADAPT_K_UP_FAST     2U
/** Số gói sạch phải giữ ổn định (12 gói) sau mỗi lần lỗi/giảm tốc trước khi được phép tăng tốc lại. */
#define DS_ADAPT_COOLDOWN      12U
/** Giá trị đánh dấu chưa có mức tốc độ thử nghiệm tăng tốc thất bại gần đây. */
#define DS_ADAPT_NO_FAIL_RATE  0xFFU
/** Trần tối đa của bộ đếm hồi cooldown khi tăng tốc thất bại lặp lại cùng mức tốc độ. */
#define DS_ADAPT_MAX_COOLDOWN  200U

/**
 * @brief Ngữ cảnh trạng thái điều chỉnh tốc độ bên gửi (Tx) theo mô hình trễ 3 vùng.
 *
 * Bất biến (invariants):
 * - `0 <= cur_rate <= max_rate < DS_RATE_COUNT`.
 * - Khi đang thử nghiệm tăng tốc (TRIAL), `next_rate == cur_rate + 1`; chỉ cập nhật `cur_rate`
 *   sau khi Rx xác nhận qua `CUR_RATE_ECHO` (gọi `ds_adapt_on_rate_commit()`).
 */
typedef struct {
    uint8_t cur_rate;      /**< Tốc độ hiện tại đã được hai bên cam kết (`R_old`). */
    uint8_t next_rate;     /**< Tốc độ ứng viên (`R_new`) đưa vào trường `HDR1.RATE_ID` của khung DATA tiếp theo. */
    uint8_t max_rate;      /**< Trần tốc độ tối đa cho phép (đã kẹp <= `DS_RATE_COUNT - 1`). */
    uint8_t good_streak;   /**< Bộ đếm số ACK sạch liên tiếp (Vùng 1). */
    uint8_t cooldown_cnt;  /**< Số gói sạch còn lại phải chờ trước khi bắt đầu đếm `good_streak` trở lại. */
    uint8_t fixed_mode;    /**< 1 = khóa cố định tại `fixed_rate`, bỏ qua toàn bộ logic thích nghi. */
    uint8_t fixed_rate;    /**< Mức tốc độ cố định khi `fixed_mode == 1`. */
    uint8_t fail_rate;     /**< Mức tốc độ thử nghiệm tăng tốc thất bại gần nhất (`DS_ADAPT_NO_FAIL_RATE` nếu chưa có). */
    uint8_t fail_streak;   /**< Số lần thất bại liên tiếp tại `fail_rate` để nhân đôi cooldown (backoff mũ). */
} ds_adapt_ctx_t;

/**
 * @brief Khởi tạo ngữ cảnh thích nghi tốc độ. Bắt đầu từ RATE 0 (hoặc `fixed_rate` nếu khóa cứng).
 *
 * @param ctx        Con trỏ tới ngữ cảnh thích nghi.
 * @param fixed_mode 0 = tự động thích nghi, khác 0 = khóa tốc độ cố định.
 * @param fixed_rate Mức tốc độ khóa cứng (tự động kẹp <= `max_rate`).
 * @param max_rate   Trần tốc độ tối đa (tự động kẹp <= `DS_RATE_COUNT - 1`).
 */
void ds_adapt_init(ds_adapt_ctx_t *ctx, uint8_t fixed_mode,
                   uint8_t fixed_rate, uint8_t max_rate);

/**
 * @brief Nạp thông số `CH_QUALITY` từ một khung ACK hợp lệ để tính và trả về `next_rate`.
 *
 * Lưu ý: Hàm này KHÔNG cập nhật `cur_rate`; chỉ sau khi nhận ACK tiếp theo có `CUR_RATE_ECHO`
 * xác nhận tốc độ mới thì mới gọi `ds_adapt_on_rate_commit()`.
 *
 * @param ctx           Ngữ cảnh thích nghi.
 * @param glitch_warn   Cờ `CH_QUALITY[7]` (1 nếu có >= 2 glitch trên khung vừa gửi).
 * @param err_ratio_pct Tỷ lệ mẫu bỏ phiếu sai `CH_QUALITY[6:0]` (0..100%).
 * @return Giá trị `next_rate` (`R_new`) cho khung DATA kế tiếp.
 */
uint8_t ds_adapt_on_ack(ds_adapt_ctx_t *ctx, uint8_t glitch_warn,
                        uint8_t err_ratio_pct);

/**
 * @brief Chốt chuyển đổi tốc độ sau khi Rx phản hồi xác nhận `committed_rate` trong `CUR_RATE_ECHO`.
 *
 * @param ctx            Ngữ cảnh thích nghi.
 * @param committed_rate Mức tốc độ đã được cả hai bên đồng bộ.
 */
void ds_adapt_on_rate_commit(ds_adapt_ctx_t *ctx, uint8_t committed_rate);

/**
 * @brief Xử lý sự kiện lỗi ACK (timeout / sai CRC / sai echo).
 *
 * Thực hiện logic hủy thử nghiệm (trial-cancel) kèm backoff mũ: nếu đang có đề nghị tăng tốc chưa cam kết
 * (`next_rate > cur_rate`), chỉ hủy đề nghị về lại `cur_rate` và nhân đôi `cooldown_cnt` (`12 → 24 → 48 → 96 → 192`,
 * kẹp trần `DS_ADAPT_MAX_COOLDOWN = 200`) khi lặp lỗi tại cùng `fail_rate`; ngược lại hạ `cur_rate` xuống 1 bậc
 * và nạp lại `COOLDOWN = 12`.
 *
 * @param ctx Ngữ cảnh thích nghi.
 * @return Mức tốc độ hiện hành sau khi điều chỉnh (`cur_rate`).
 */
uint8_t ds_adapt_on_timeout(ds_adapt_ctx_t *ctx);

/**
 * @brief Đặt lại trạng thái thích nghi về tốc độ cơ sở RATE 0 (hoặc `fixed_rate`) khi khôi phục liên kết / bắt đầu phiên mới.
 *
 * @param ctx Ngữ cảnh thích nghi.
 */
void ds_adapt_on_link_reset(ds_adapt_ctx_t *ctx);

#ifdef __cplusplus
}
#endif
