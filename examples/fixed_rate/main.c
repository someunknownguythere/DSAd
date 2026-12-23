/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/*
 * Ví dụ 2: Truyền Non-Adaptive — Khóa cố định bậc tốc độ (Fixed Rate Mode).
 *
 * Mục đích:
 *   - Minh họa cách tắt cơ chế tự thích nghi tốc độ (Adaptive Rate Control)
 *     của giao thức bằng API tầng thấp `ds_tx.h` và `ds_rx.h`.
 *   - Ứng dụng khi cần đo đạc benchmark cố định theo từng bậc tốc độ (R0..R11),
 *     hoặc khi hệ thống yêu cầu độ trễ truyền tất định, không muốn giao thức
 *     tự thăm dò / nhảy tốc độ (ví dụ: khóa ở RATE 3 = 125 kbps, 16 B/frame).
 *
 * Cách nối dây trên ESP32-WROOM-32 (chạy loopback nội bộ 2 lõi):
 *   - TX (Core 0): GPIO 18 (D) <---> GPIO 25 (D) của RX (Core 1)
 *   - TX (Core 0): GPIO 19 (S) <---> GPIO 26 (S) của RX (Core 1)
 *
 * Luồng hoạt động:
 *   1. Cả TX và RX đều đặt `fixed_rate_mode = 1` và `fixed_rate_id = FIXED_RATE_ID`
 *      (TX đặt thêm `max_rate_id = FIXED_RATE_ID` để giới hạn trần tốc độ).
 *   2. RX đăng ký 2 callback: `rx_on_start` (đặt lại chiều dài khi bắt đầu phiên)
 *      và `rx_on_payload` (ghi từng mảnh dữ liệu vào `s_rx_buf` theo byte `offset`).
 *   3. TX gửi chuỗi định kỳ mỗi 2 giây bằng `ds_tx_send_buf()`; RX nhận trọn
 *      phiên qua `ds_rx_receive_session()` và in số frame đã nhận đúng tại bậc R3.
 */

#include <inttypes.h>
#include <stdbool.h>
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
#define TAG           "ds_fixed_rate"
/* Cặp chân GPIO của phía phát TX (Core 0): D = Data, S = Strobe */
#define TX_PIN_D      18
#define TX_PIN_S      19
/* Cặp chân GPIO của phía thu RX (Core 1): D = Data, S = Strobe */
#define RX_PIN_D      25
#define RX_PIN_S      26
/*
 * Bậc tốc độ cố định (0..11):
 *   RATE 3 tương ứng tốc độ 125 kbps, chu kỳ giữ bit T_hold = 8 µs, kích thước
 *   payload mỗi frame = 16 byte.
 */
#define FIXED_RATE_ID 3U

/*
 * Buffer tĩnh riêng cho task RX (0 malloc, không cấp phát trên stack).
 * Chỉ được truy cập bởi `rx_task` trên Core 1 nên an toàn luồng.
 */
static uint8_t s_rx_buf[256];
static size_t  s_rx_len = 0U; /* Tổng số byte hợp lệ đã gom được trong phiên hiện tại */

/*
 * Callback gọi khi RX bắt đầu nhận một phiên mới (đã xong bắt tay WAKE/SYNC).
 * Lưu ý: KHÔNG gọi `ESP_LOG*` trong callback RX để tránh vượt deadline phản hồi
 * ACK 400 µs của giao thức.
 */
static void rx_on_start(uint8_t sid, uint8_t pat, uint32_t total, void *ctx)
{
    (void)sid; (void)pat; (void)total; (void)ctx;
    s_rx_len = 0U; /* Xóa độ dài phiên cũ, chuẩn bị gom phiên mới */
}

/*
 * Callback nhận từng mảnh payload đã qua kiểm tra CRC khung.
 * - Phải ghi theo `offset` byte tuyệt đối (KHÔNG dùng chỉ số gói/frame) để đảm bảo
 *   tính nhất quán ngay cả khi giao thức cắt lại (re-slice C1) kích thước frame
 *   giữa 64 B / 32 B / 16 B hoặc nhận gói truyền lại.
 * - KHÔNG gọi `ESP_LOG*` hay tác vụ chặn (blocking) ở đây để giữ kịp deadline
 *   phản hồi ACK 400 µs.
 */
static bool rx_on_payload(uint32_t offset, const uint8_t *src, size_t len, void *ctx)
{
    (void)ctx;
    /* Kiểm tra tràn buffer (chừa sẵn 1 byte cuối cho '\0') */
    if ((size_t)offset + len >= sizeof(s_rx_buf)) {
        return false;
    }
    memcpy(&s_rx_buf[offset], src, len);
    if ((size_t)offset + len > s_rx_len) {
        s_rx_len = (size_t)offset + len;
    }
    s_rx_buf[s_rx_len] = '\0'; /* Luôn kết thúc chuỗi để in an toàn sau khi xong phiên */
    return true;
}

/* Task phía thu (RX) — chạy trên Core 1 */
static void rx_task(void *arg)
{
    (void)arg;
    ds_rx_handle_t rx = NULL;
    ds_rx_config_t cfg = DS_RX_CONFIG_DEFAULT(RX_PIN_D, RX_PIN_S);
    cfg.fixed_rate_mode = 1U;             /* Tắt cơ chế tự thích nghi tốc độ */
    cfg.fixed_rate_id = FIXED_RATE_ID;    /* Khóa đúng bậc tốc độ mong muốn */
    cfg.on_session_start_cb = rx_on_start;
    cfg.on_payload_cb = rx_on_payload;

    if (ds_rx_init(&cfg, &rx) != DS_OK) {
        ESP_LOGE(TAG, "ds_rx_init loi");
        vTaskDelete(NULL);
        return;
    }

    /* Vòng lặp chính lắng nghe từng phiên truyền */
    for (;;) {
        ds_rx_stats_t st = {0};
        /* Chờ phiên mới với timeout đánh thức 500 ms */
        ds_err_t err = ds_rx_receive_session(rx, 500U, &st);
        if (err == DS_OK) {
            /* Phiên hoàn tất: in dữ liệu, số byte hợp lệ, số frame ở bậc cố định và CRC32 toàn phiên */
            ESP_LOGI(TAG, "RX FIXED R%u OK: \"%s\" (%" PRIu64 " B, frames@R%u=%" PRIu32 ", CRC32=0x%08" PRIX32 ")",
                     (unsigned)FIXED_RATE_ID, (const char *)s_rx_buf,
                     st.valid_unique_payload_bytes,
                     (unsigned)FIXED_RATE_ID, st.rate_hist[FIXED_RATE_ID],
                     st.global_crc32);
        } else if (err != DS_ERR_TIMEOUT_WAKE) {
            /*
             * `DS_ERR_TIMEOUT_WAKE` là trạng thái bình thường khi hết 500 ms mà
             * đường truyền rảnh (không có tín hiệu WAKE), chỉ cảnh báo các lỗi khác.
             */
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
    cfg.fixed_rate_mode = 1U;             /* Tắt cơ chế tự thích nghi tốc độ */
    cfg.fixed_rate_id = FIXED_RATE_ID;    /* Bậc tốc độ cố định */
    cfg.max_rate_id = FIXED_RATE_ID;      /* Đặt trần bằng đúng bậc cố định */

    if (ds_tx_init(&cfg, &tx) != DS_OK) {
        ESP_LOGE(TAG, "ds_tx_init loi");
        vTaskDelete(NULL);
        return;
    }

    /* Đợi 500 ms để `rx_task` khởi tạo xong và sẵn sàng lắng nghe */
    vTaskDelay(pdMS_TO_TICKS(500));

    /* Buffer tĩnh riêng cho task TX (0 malloc, không chiếm stack) */
    static char msg[80];
    uint8_t sid = 1U;  /* Session ID quay vòng 1..255 (tránh 0) để RX phân biệt phiên mới */
    uint32_t seq = 0U; /* Bộ đếm gói tin minh họa */

    /* Vòng lặp gửi bản tin mỗi 2 giây */
    for (;;) {
        int n = snprintf(msg, sizeof(msg), "Fixed-rate R%u packet #%" PRIu32,
                         (unsigned)FIXED_RATE_ID, seq++);
        if (n > 0) {
            size_t len = ((size_t)n < sizeof(msg)) ? (size_t)n : (sizeof(msg) - 1U);
            ds_tx_stats_t st = {0};
            ds_err_t err = ds_tx_send_buf(tx, sid, (const uint8_t *)msg, len, &st);
            if (err == DS_OK) {
                ESP_LOGI(TAG, "TX FIXED R%u OK: sid=%u frames=%" PRIu32 " retries=%" PRIu32,
                         (unsigned)FIXED_RATE_ID, (unsigned)sid,
                         st.total_tx_frames, st.retransmissions);
            } else {
                ESP_LOGW(TAG, "TX ERR: %s", ds_diag_err_name(err));
            }
        }
        sid = (sid == 255U) ? 1U : (uint8_t)(sid + 1U);
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

/*
 * Khởi tạo hệ thống và phân bổ lõi CPU:
 * - Core 1: `rx_task` (ưu tiên 10) chuyên xử lý nhận tín hiệu và đáp ứng deadline ACK 400 µs.
 * - Core 0: `tx_task` (ưu tiên 8, stack 8192 B cho trạng thái TX) phát dữ liệu độc lập.
 * - Hệ thống unicore chỉ chạy `rx_task`.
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
