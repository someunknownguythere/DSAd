/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/*
 * Ví dụ 8: Ghi & trích xuất vòng đệm chẩn đoán (Diagnostics & Trace Dump).
 *
 * Mục đích:
 *   - Minh họa cách dùng `ds_diag.h` để định dạng thống kê chuẩn (TX/RX stats)
 *     và xuất chi tiết từng sự kiện trong vòng đệm trace (`TX_WAKE`, `RX_SYNC`,
 *     `RX_TRIAL_START`, `RX_TRIAL_COMMIT`, `DEADLINE_MISS`, ...) kèm mốc thời
 *     gian tương đối (µs), bậc tốc độ `RATE_ID`, số thứ tự `SEQ` và chất lượng
 *     kênh `CH_QUALITY`.
 *   - Mọi sự kiện được ghi gọn vào RAM (ring buffer) trong lúc truyền và chỉ
 *     định dạng / in ra UART SAU KHI kết thúc phiên, giúp không gây trễ trên
 *     hot-path và không làm vỡ deadline ACK 400 µs.
 *
 * Cách nối dây trên ESP32-WROOM-32 (chạy loopback nội bộ 2 lõi):
 *   - TX (Core 0): GPIO 18 (D) <---> GPIO 25 (D) của RX (Core 1)
 *   - TX (Core 0): GPIO 19 (S) <---> GPIO 26 (S) của RX (Core 1)
 *
 * Luồng hoạt động:
 *   1. Cả `rx_task` (Core 1) và `tx_task` (Core 0) đều bật `enable_trace = true`.
 *   2. TX gửi đúng 1 phiên 256 byte bằng `ds_tx_send_buf()`; RX lặp chờ cho tới
 *      khi nhận xong phiên đầu tiên (bỏ qua `DS_ERR_TIMEOUT_WAKE`).
 *   3. Cả hai phía định dạng thống kê và tối đa 20 sự kiện trace gần nhất vào
 *      các buffer tĩnh riêng biệt (0 malloc), in ra log, rồi gọi `deinit()` và
 *      tự kết thúc task.
 */

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "ds_diag.h"
#include "ds_rx.h"
#include "ds_tx.h"

/* Nhãn log cho ESP_LOGx */
#define TAG      "ds_diag_ex"
/* Cặp chân GPIO của phía phát TX (Core 0) */
#define TX_PIN_D 18
#define TX_PIN_S 19
/* Cặp chân GPIO của phía thu RX (Core 1) */
#define RX_PIN_D 25
#define RX_PIN_S 26

/*
 * Các buffer định dạng văn bản cấp phát tĩnh (0 malloc, không chiếm stack task)
 * và TÁCH RIÊNG cho từng lõi để tránh race condition khi TX và RX cùng in log:
 *   - `s_rx_stats_buf`, `s_rx_trace_buf`: chỉ dùng bởi `rx_task` trên Core 1.
 *   - `s_tx_stats_buf`, `s_tx_trace_buf`: chỉ dùng bởi `tx_task` trên Core 0.
 */
static char s_rx_stats_buf[512];
static char s_rx_trace_buf[2048];
static char s_tx_stats_buf[512];
static char s_tx_trace_buf[2048];

/* Task phía thu (RX) — chạy trên Core 1 */
static void rx_task(void *arg)
{
    (void)arg;
    ds_rx_handle_t rx = NULL;
    ds_rx_config_t cfg = DS_RX_CONFIG_DEFAULT(RX_PIN_D, RX_PIN_S);
    cfg.enable_trace = true; /* Bật vòng đệm ghi sự kiện chẩn đoán */

    if (ds_rx_init(&cfg, &rx) != DS_OK) {
        ESP_LOGE(TAG, "ds_rx_init loi");
        vTaskDelete(NULL);
        return;
    }

    /*
     * Lặp chờ phiên đầu tiên: `DS_ERR_TIMEOUT_WAKE` là timeout rảnh 500 ms
     * bình thường khi TX chưa bắt đầu phát, nên tiếp tục lặp cho tới khi nhận được phiên.
     */
    ds_rx_stats_t st = {0};
    while (ds_rx_receive_session(rx, 500U, &st) == DS_ERR_TIMEOUT_WAKE) {
        /* Chờ phiên đầu tiên */
    }

    /* Định dạng thống kê & tối đa 20 sự kiện trace gần nhất bằng buffer tĩnh (0 malloc) */
    ds_diag_format_rx_stats(&st, s_rx_stats_buf, sizeof(s_rx_stats_buf));
    ds_diag_format_trace(ds_rx_get_trace(rx), s_rx_trace_buf, sizeof(s_rx_trace_buf), 20U);
    ESP_LOGI(TAG, "=== RX STATS ===\n%s", s_rx_stats_buf);
    ESP_LOGI(TAG, "=== RX TRACE (toi da 20 su kien) ===\n%s", s_rx_trace_buf);

    /* Giải phóng tài nguyên RX và tự kết thúc task */
    ds_rx_deinit(rx);
    vTaskDelete(NULL);
}

/* Task phía phát (TX) — chạy trên Core 0 */
static void tx_task(void *arg)
{
    (void)arg;
    ds_tx_handle_t tx = NULL;
    ds_tx_config_t cfg = DS_TX_CONFIG_DEFAULT(TX_PIN_D, TX_PIN_S);
    cfg.enable_trace = true; /* Bật vòng đệm ghi sự kiện chẩn đoán */

    if (ds_tx_init(&cfg, &tx) != DS_OK) {
        ESP_LOGE(TAG, "ds_tx_init loi");
        vTaskDelete(NULL);
        return;
    }

    /* Đợi 500 ms để `rx_task` sẵn sàng lắng nghe */
    vTaskDelay(pdMS_TO_TICKS(500));

    /* Buffer payload mẫu 256 byte cấp phát tĩnh (0 malloc, không chiếm stack) */
    static uint8_t payload[256];
    for (size_t i = 0U; i < sizeof(payload); i++) {
        payload[i] = (uint8_t)i;
    }

    /* Gửi 1 phiên duy nhất rồi xuất toàn bộ thống kê + 20 sự kiện trace gần nhất */
    ds_tx_stats_t st = {0};
    ds_err_t err = ds_tx_send_buf(tx, /*session_id=*/1U, payload, sizeof(payload), &st);
    ESP_LOGI(TAG, "TX ket qua: %s", ds_diag_err_name(err));

    ds_diag_format_tx_stats(&st, s_tx_stats_buf, sizeof(s_tx_stats_buf));
    ds_diag_format_trace(ds_tx_get_trace(tx), s_tx_trace_buf, sizeof(s_tx_trace_buf), 20U);
    ESP_LOGI(TAG, "=== TX STATS ===\n%s", s_tx_stats_buf);
    ESP_LOGI(TAG, "=== TX TRACE (toi da 20 su kien) ===\n%s", s_tx_trace_buf);

    /* Giải phóng tài nguyên TX và tự kết thúc task */
    ds_tx_deinit(tx);
    vTaskDelete(NULL);
}

/*
 * Ghim lõi CPU trên ESP32 dual-core:
 * - Core 1: `rx_task` (ưu tiên 10) giữ timing thu và deadline ACK 400 µs ổn định.
 * - Core 0: `tx_task` (ưu tiên 8, stack 8192 B) phát gói và xuất trace độc lập.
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
