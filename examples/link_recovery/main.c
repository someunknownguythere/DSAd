/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/*
 * Ví dụ 6: Phục hồi mất kết nối / rút cắm dây nóng (Link Recovery & Reconnect).
 *
 * Mục đích:
 *   - Minh họa cách ứng dụng xử lý cả 2 tình huống gián đoạn đường truyền thực tế:
 *     1. Rút/cắm dây nhanh (< 2 giây) hoặc đổi dây nóng: giao thức tự động hạ về
 *        tốc độ nền RATE 0, cắt lại (re-slice) payload 16 B và nối tiếp phiên
 *        mà không mất hay lặp byte (`link_recoveries > 0`, `frames_payload_err == 0`).
 *     2. Đứt dây lâu (> 3 giây): TX trả về `DS_ERR_LINK_LOST`, RX trả về
 *        `DS_ERR_TIMEOUT_SESSION`; cả hai xuất trace chẩn đoán 12 sự kiện gần
 *        nhất, giữ chân ở trạng thái an toàn INPUT + PULL-UP và tự kết nối lại
 *        ngay khi cắm dây trở lại.
 *
 * Cách nối dây trên ESP32-WROOM-32 (chạy loopback nội bộ 2 lõi):
 *   - TX (Core 0): GPIO 18 (D) <---> GPIO 25 (D) của RX (Core 1)
 *   - TX (Core 0): GPIO 19 (S) <---> GPIO 26 (S) của RX (Core 1)
 *   - (Thử rút 1 hoặc cả 2 dây trong lúc đang truyền để quan sát log phục hồi).
 *
 * Luồng hoạt động:
 *   1. Bật `enable_trace = true` cho cả TX và RX để ghi vòng đệm sự kiện chẩn đoán.
 *   2. TX phát luồng 8 KB mỗi phiên bằng `ds_tx_send_stream()`; RX kiểm tra từng
 *      byte theo `offset` tuyệt đối trong `rx_verify_cb()`.
 *   3. Khi đứt kết nối hẳn, cả hai phía in 12 sự kiện trace gần nhất bằng buffer
 *      tĩnh riêng cho từng lõi rồi tiếp tục thử kết nối lại ở phiên mới.
 */

#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "ds_diag.h"
#include "ds_rx.h"
#include "ds_tx.h"

/* Nhãn log cho ESP_LOGx */
#define TAG          "ds_recovery"
/* Cặp chân GPIO của phía phát TX (Core 0) */
#define TX_PIN_D     18
#define TX_PIN_S     19
/* Cặp chân GPIO của phía thu RX (Core 1) */
#define RX_PIN_D     25
#define RX_PIN_S     26
/* Kích thước mỗi phiên (8 KB) đủ dài để người dùng kịp thao tác rút/cắm dây giữa phiên */
#define SESSION_SIZE 8192U

/*
 * Hàm sinh mẫu dữ liệu tất định theo byte `offset` tuyệt đối.
 * Phải dùng `offset` (không dùng chỉ số gói) để đảm bảo dữ liệu luôn khớp khi
 * giao thức fallback về RATE 0 và thực hiện C1 re-slice từ 64 B/32 B xuống 16 B.
 */
static inline uint8_t pat_byte(uint32_t offset)
{
    return (uint8_t)((offset * 37U + 13U) & 0xFFU);
}

/* Callback sinh dữ liệu theo byte offset cho `ds_tx_send_stream()` (0 buffer 8 KB) */
static void tx_fill_cb(uint32_t offset, uint8_t *dst, size_t len, void *ctx)
{
    (void)ctx;
    for (size_t i = 0U; i < len; i++) {
        dst[i] = pat_byte(offset + (uint32_t)i);
    }
}

/*
 * Callback xác minh dữ liệu tại chỗ của phía thu (RX).
 * - Đối chiếu theo byte `offset + i` để an toàn với C1 re-slice và gói truyền lại.
 * - KHÔNG gọi `ESP_LOG*` trong callback để giữ đúng deadline phản hồi ACK 400 µs.
 */
static bool rx_verify_cb(uint32_t offset, const uint8_t *src, size_t len, void *ctx)
{
    (void)ctx;
    for (size_t i = 0U; i < len; i++) {
        if (src[i] != pat_byte(offset + (uint32_t)i)) {
            return false;
        }
    }
    return true;
}

/*
 * Hàm trợ giúp định dạng và in 12 sự kiện trace gần nhất từ vòng đệm chẩn đoán.
 * Nhận vào `buf` cấp phát tĩnh riêng của từng lõi (0 malloc, không race giữa Core 0/1).
 */
static void log_recent_trace(const char *side, const ds_trace_buf_t *tb,
                             char *buf, size_t buf_sz)
{
    if (tb == NULL || buf == NULL) {
        return;
    }
    size_t written = ds_diag_format_trace(tb, buf, buf_sz, 12U);
    if (written > 0U) {
        ESP_LOGW(TAG, "--- %s trace (12 su kien gan nhat) ---\n%s", side, buf);
    }
}

/* Task phía thu (RX) — chạy trên Core 1 */
static void rx_task(void *arg)
{
    (void)arg;
    ds_rx_handle_t rx = NULL;
    ds_rx_config_t cfg = DS_RX_CONFIG_DEFAULT(RX_PIN_D, RX_PIN_S);
    cfg.enable_trace = true;          /* Bật ghi vòng đệm trace để chẩn đoán khi đứt dây */
    cfg.on_payload_cb = rx_verify_cb; /* Gắn callback xác minh từng byte */

    if (ds_rx_init(&cfg, &rx) != DS_OK) {
        ESP_LOGE(TAG, "ds_rx_init loi");
        vTaskDelete(NULL);
        return;
    }

    /* Vòng lặp nhận phiên và xử lý tình huống mất kết nối */
    for (;;) {
        ds_rx_stats_t st = {0};
        ds_err_t err = ds_rx_receive_session(rx, 500U, &st);
        if (err == DS_OK) {
            /*
             * Phiên hoàn tất: in cả số lần hạ về tốc độ nền (`base_fallbacks`),
             * số lần hoàn tác thử tốc độ (`trial_reverts`), gói trùng (`frames_dup`)
             * và lỗi payload (`frames_payload_err`).
             */
            ESP_LOGI(TAG, "RX OK sid=%u: %" PRIu64 " B, base_fb=%" PRIu32 ", trial_rev=%" PRIu32
                          ", dup=%" PRIu32 ", pay_err=%" PRIu32 ", CRC32=0x%08" PRIX32,
                     (unsigned)st.session_id, st.valid_unique_payload_bytes,
                     st.base_fallbacks, st.trial_reverts,
                     st.frames_dup, st.frames_payload_err, st.global_crc32);
        } else if (err == DS_ERR_TIMEOUT_SESSION) {
            /* Mất tín hiệu giữa phiên quá ngưỡng timeout (> 2 s): xuất trace rồi quay lại chờ phiên mới */
            ESP_LOGW(TAG, "RX MAT KET NOI (>2s) sid=%u: da nhan %" PRIu64 "/%" PRIu32 " B -> cho ket noi lai",
                     (unsigned)st.session_id, st.valid_unique_payload_bytes, st.expected_total_bytes);
            /* Buffer tĩnh riêng cho RX (Core 1), không dùng chung với TX (Core 0), 0 malloc */
            static char s_rx_trace[1024];
            log_recent_trace("RX", ds_rx_get_trace(rx), s_rx_trace, sizeof(s_rx_trace));
        } else if (err != DS_ERR_TIMEOUT_WAKE) {
            /* `DS_ERR_TIMEOUT_WAKE` là timeout rảnh 500 ms bình thường, chỉ log các lỗi khác */
            ESP_LOGW(TAG, "RX ERR: %s", ds_diag_err_name(err));
        }
    }
}

/* Task phía phát (TX) — chạy trên Core 0 */
static void tx_task(void *arg)
{
    (void)arg;
    ds_tx_handle_t tx = NULL;
    ds_tx_config_t cfg = DS_TX_CONFIG_DEFAULT(TX_PIN_D, TX_PIN_S);
    cfg.enable_trace = true;          /* Bật ghi vòng đệm trace để chẩn đoán khi mất kết nối */
    cfg.fill_payload_cb = tx_fill_cb; /* Gắn callback điền dữ liệu theo offset */

    if (ds_tx_init(&cfg, &tx) != DS_OK) {
        ESP_LOGE(TAG, "ds_tx_init loi");
        vTaskDelete(NULL);
        return;
    }

    /* Đợi 500 ms cho `rx_task` sẵn sàng */
    vTaskDelay(pdMS_TO_TICKS(500));
    uint8_t sid = 1U; /* Session ID quay vòng 1..255 */

    /* Vòng lặp phát liên tục và tự động thử kết nối lại sau khi đứt dây */
    for (;;) {
        ds_tx_stats_t st = {0};
        ds_err_t err = ds_tx_send_stream(tx, sid, /*pattern_id=*/0U, SESSION_SIZE, &st);
        if (err == DS_OK) {
            /* Nếu vừa rút/cắm dây nhanh trong phiên, `st.link_recoveries` sẽ > 0 */
            ESP_LOGI(TAG, "TX OK sid=%u: frames=%" PRIu32 ", retries=%" PRIu32
                          ", recoveries=%" PRIu32 ", CRC32=0x%08" PRIX32,
                     (unsigned)sid, st.total_tx_frames, st.retransmissions,
                     st.link_recoveries, st.global_crc32);
            sid = (sid == 255U) ? 1U : (uint8_t)(sid + 1U);
            vTaskDelay(pdMS_TO_TICKS(1500));
        } else if (err == DS_ERR_LINK_LOST) {
            /* Đứt kết nối quá giới hạn phục hồi (> 3 s): in trace, tăng `sid` và thử lại sau 2 s */
            ESP_LOGW(TAG, "TX MAT KET NOI (>3s) sid=%u -> doi 2s roi thu lai voi phien moi",
                     (unsigned)sid);
            /* Buffer tĩnh riêng cho TX (Core 0), tách biệt hoàn toàn với `s_rx_trace`, 0 malloc */
            static char s_tx_trace[1024];
            log_recent_trace("TX", ds_tx_get_trace(tx), s_tx_trace, sizeof(s_tx_trace));
            sid = (sid == 255U) ? 1U : (uint8_t)(sid + 1U);
            vTaskDelay(pdMS_TO_TICKS(2000));
        } else {
            ESP_LOGW(TAG, "TX ERR: %s", ds_diag_err_name(err));
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }
}

/*
 * Phân bổ lõi CPU trên ESP32 dual-core:
 * - Core 1: `rx_task` (ưu tiên 10) giữ độ trễ thấp cho nhận xung và phản hồi ACK 400 µs.
 * - Core 0: `tx_task` (ưu tiên 8, stack 8192 B) phát luồng và xử lý retry/recovery.
 * - Hệ thống unicore chỉ tạo `rx_task`.
 */
void app_main(void)
{
#if !CONFIG_FREERTOS_UNICORE
    xTaskCreatePinnedToCore(rx_task, "ds_rx", 6144, NULL, 10, NULL, 1);
    xTaskCreatePinnedToCore(tx_task, "ds_tx", 8192, NULL,  8, NULL, 0);
#else
    xTaskCreate(rx_task, "ds_rx", 6144, NULL, 10, NULL);
#endif
}
