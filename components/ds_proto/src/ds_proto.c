/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/**
 * @file ds_proto.c
 * @brief Triển khai lớp mặt tiền (Facade API) bán song công `ds_link_t` với cơ chế chuyển đổi Tx/Rx lười.
 *
 * Vai trò trong kiến trúc 4 tầng:
 * - Thuộc Tầng 4 (API mức cao bọc quanh `ds_tx` và `ds_rx`).
 * - Cơ chế chuyển đổi bán song công lười (Lazy Half-Duplex Switching):
 *   + `ds_begin()` chỉ lưu cấu hình chân GPIO mà chưa chiếm phần cứng.
 *   + Khi gọi `ds_send()`: nếu đang mở handle `rx` thì tự động hủy (`ds_rx_deinit`), rồi khởi tạo `tx`
 *     lần đầu (nếu chưa có) và tái sử dụng `tx` cho các lần gửi liên tiếp.
 *   + Khi gọi `ds_receive()`: nếu đang mở handle `tx` thì tự động hủy (`ds_tx_deinit`), rồi khởi tạo `rx`
 *     (gắn callback nội bộ gom payload vào `link->rx_buf`) và tái sử dụng `rx` cho các lần nhận liên tiếp.
 *   + Nhờ đó chỉ một vai trò (Tx hoặc Rx) sở hữu cặp chân GPIO tại mỗi thời điểm, tránh xung đột ISR/bus.
 */
#include "ds_proto.h"

#include <limits.h>
#include <string.h>

/* Callback nội bộ khi Rx nhận CTRL_SYNC: đặt lại chiều dài nhận và cờ tràn cho phiên mới. */
static void link_on_session_start(uint8_t session_id, uint8_t pattern_id,
                                  uint32_t total_bytes, void *user_ctx)
{
    (void)session_id;
    (void)pattern_id;
    (void)total_bytes;
    ds_link_t *link = (ds_link_t *)user_ctx;
    if (link != NULL) {
        link->rx_len = 0U;
        link->rx_overflow = false;
    }
}

/*
 * Callback nội bộ nhận từng khối payload duy nhất đúng thứ tự từ `ds_rx`:
 * - Kiểm tra an toàn biên chống tràn số nguyên (`offset > rx_max_len` hoặc `len > rx_max_len - offset`).
 * - Nếu vượt sức chứa `rx_buf`, đánh dấu `rx_overflow = true` và trả về `false`.
 * - Ngược lại sao chép vào `rx_buf[offset]` và cập nhật `rx_len`.
 */
static bool link_on_payload(uint32_t offset, const uint8_t *src, size_t len,
                            void *user_ctx)
{
    ds_link_t *link = (ds_link_t *)user_ctx;
    if (link == NULL || link->rx_buf == NULL) {
        return false;
    }
    if ((size_t)offset > link->rx_max_len || len > link->rx_max_len - (size_t)offset) {
        link->rx_overflow = true;
        return false;
    }
    if (len > 0U) {
        memcpy(&link->rx_buf[offset], src, len);
    }
    size_t end = (size_t)offset + len;
    if (end > link->rx_len) {
        link->rx_len = end;
    }
    return true;
}

ds_err_t ds_begin(ds_link_t *link, int pin_d, int pin_s)
{
    if (link == NULL || pin_d < 0 || pin_s < 0 || pin_d == pin_s) {
        return DS_ERR_ARG;
    }
    memset(link, 0, sizeof(*link));
    link->pin_d = pin_d;
    link->pin_s = pin_s;
    link->next_session_id = 1U;
    link->max_rate_id = (uint8_t)(DS_RATE_COUNT - 1U);
    link->initialized = true;
    link->last_err = DS_OK;
    return DS_OK;
}

void ds_end(ds_link_t *link)
{
    if (link == NULL) {
        return;
    }
    if (link->tx != NULL) {
        (void)ds_tx_deinit(link->tx);
        link->tx = NULL;
    }
    if (link->rx != NULL) {
        (void)ds_rx_deinit(link->rx);
        link->rx = NULL;
    }
    link->rx_buf = NULL;
    link->rx_max_len = 0U;
    link->rx_len = 0U;
    link->rx_overflow = false;
    link->initialized = false;
}

ds_err_t ds_set_max_rate(ds_link_t *link, uint8_t max_rate_id)
{
    if (link == NULL || !link->initialized || max_rate_id >= DS_RATE_COUNT) {
        return DS_ERR_ARG;
    }
    link->max_rate_id = max_rate_id;
    if (link->tx != NULL) {
        ds_err_t err = ds_tx_set_rate_cfg(link->tx, link->fixed_rate_mode,
                                          link->fixed_rate_id, link->max_rate_id);
        link->last_err = err;
        return err;
    }
    link->last_err = DS_OK;
    return DS_OK;
}

ds_err_t ds_send(ds_link_t *link, const void *data, size_t len)
{
    if (link == NULL || !link->initialized || (data == NULL && len > 0U)) {
        return DS_ERR_ARG;
    }

    /* Chuyển đổi bán song công lười: giải phóng handle Rx trước khi chiếm bus cho Tx */
    if (link->rx != NULL) {
        (void)ds_rx_deinit(link->rx);
        link->rx = NULL;
    }

    /* Cấp phát lười handle Tx nếu chưa khởi tạo */
    if (link->tx == NULL) {
        ds_tx_config_t cfg = DS_TX_CONFIG_DEFAULT(link->pin_d, link->pin_s);
        cfg.max_rate_id = link->max_rate_id;
        cfg.fixed_rate_mode = link->fixed_rate_mode;
        cfg.fixed_rate_id = link->fixed_rate_id;
        ds_err_t init_err = ds_tx_init(&cfg, &link->tx);
        if (init_err != DS_OK) {
            link->last_err = init_err;
            return init_err;
        }
    }

    /* Cấp mã phiên tuần hoàn 1..255 (tránh 0) để Rx phân biệt phiên mới */
    memset(&link->last_tx_stats, 0, sizeof(link->last_tx_stats));
    uint8_t sid = link->next_session_id;
    link->next_session_id = (sid == 255U) ? 1U : (uint8_t)(sid + 1U);

    ds_err_t err = ds_tx_send_buf(link->tx, sid, (const uint8_t *)data, len,
                                  &link->last_tx_stats);
    link->last_err = err;
    return err;
}

ds_err_t ds_send_str(ds_link_t *link, const char *str)
{
    if (str == NULL) {
        return DS_ERR_ARG;
    }
    return ds_send(link, str, strlen(str));
}

int ds_receive(ds_link_t *link, void *buf, size_t max_len, uint32_t timeout_ms)
{
    if (link == NULL || !link->initialized ||
        (buf == NULL && max_len > 0U) || max_len > (size_t)INT_MAX) {
        return -(int)DS_ERR_ARG;
    }

    /* Chuyển đổi bán song công lười: giải phóng handle Tx trước khi chuyển sang Rx */
    if (link->tx != NULL) {
        (void)ds_tx_deinit(link->tx);
        link->tx = NULL;
    }

    /* Cấp phát lười handle Rx kèm các callback gom payload vào `link->rx_buf` */
    if (link->rx == NULL) {
        ds_rx_config_t cfg = DS_RX_CONFIG_DEFAULT(link->pin_d, link->pin_s);
        cfg.fixed_rate_mode = link->fixed_rate_mode;
        cfg.fixed_rate_id = link->fixed_rate_id;
        cfg.on_session_start_cb = link_on_session_start;
        cfg.on_payload_cb = link_on_payload;
        cfg.user_ctx = link;
        ds_err_t init_err = ds_rx_init(&cfg, &link->rx);
        if (init_err != DS_OK) {
            link->last_err = init_err;
            return -(int)init_err;
        }
    }

    /* Gắn bộ đệm nhận tạm thời, chỉ tồn tại trong lời gọi `ds_rx_receive_session()` */
    memset(&link->last_rx_stats, 0, sizeof(link->last_rx_stats));
    link->rx_buf = (uint8_t *)buf;
    link->rx_max_len = max_len;
    link->rx_len = 0U;
    link->rx_overflow = false;

    ds_err_t err = ds_rx_receive_session(link->rx, timeout_ms, &link->last_rx_stats);

    /* Xóa tham chiếu con trỏ bộ đệm tạm ngay sau khi nhận xong để tránh dangling pointer */
    size_t received = link->rx_len;
    bool overflow = link->rx_overflow;
    link->rx_buf = NULL;
    link->rx_max_len = 0U;

    /* Quy ước trả về: >=0 là số byte (0 nếu timeout Wake), <0 là mã lỗi âm -(int)ds_err_t */
    if (err == DS_OK) {
        if (overflow) {
            link->last_err = DS_ERR_NO_MEM;
            return -(int)DS_ERR_NO_MEM;
        }
        link->last_err = DS_OK;
        return (int)received;
    }
    if (err == DS_ERR_TIMEOUT_WAKE) {
        link->last_err = DS_ERR_TIMEOUT_WAKE;
        return 0;
    }
    link->last_err = err;
    return -(int)err;
}

ds_err_t ds_last_err(const ds_link_t *link)
{
    return (link != NULL) ? link->last_err : DS_ERR_ARG;
}

const ds_tx_stats_t *ds_last_tx_stats(const ds_link_t *link)
{
    return (link != NULL) ? &link->last_tx_stats : NULL;
}

const ds_rx_stats_t *ds_last_rx_stats(const ds_link_t *link)
{
    return (link != NULL) ? &link->last_rx_stats : NULL;
}
