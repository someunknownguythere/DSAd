/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/*
 * Ví dụ 5: Giao tiếp bán song công 2 chiều (Half-Duplex Request <-> Reply)
 *          trên cùng 1 cặp dây D/S.
 *
 * Mục đích:
 *   - Minh họa khả năng đảo chiều truyền TX <-> RX tự động trên cùng một đối
 *     tượng `ds_link_t` của facade `ds_proto.h` mà không xung đột ngắt GPIO.
 *   - Khi ở trạng thái rảnh, cả hai phía luôn trả chân D/S về chế độ an toàn
 *     INPUT + PULL-UP để tránh ngắn mạch đầu ra (bus contention).
 *
 * Cách nối dây giữa 2 board riêng (ví dụ: 2 board ESP32 hoặc 2 board ESP32-C3):
 *   - Board A (nạp với `ROLE_INITIATOR = 1`): D <---> D của Board B
 *   - Board A (nạp với `ROLE_INITIATOR = 1`): S <---> S của Board B
 *   - Nối chung GND <---> GND (TUYỆT ĐỐI KHÔNG nối nguồn 3V3 / 5V giữa 2 board).
 *   - Chân mặc định: ESP32 dùng GPIO 18 (D), 19 (S); ESP32-C3 dùng GPIO 3 (D), 4 (S).
 *
 * Luồng hoạt động:
 *   - Board A (Initiator): gửi "PING #n" bằng `ds_send_str()`, sau đó lập tức
 *     chuyển sang lắng nghe "PONG(...)" bằng `ds_receive()` (timeout 1500 ms),
 *     lặp lại mỗi 1,5 giây.
 *   - Board B (Responder): liên tục lắng nghe bằng `ds_receive()` (timeout 500 ms);
 *     khi nhận được gói, đợi 20 ms để Board A chuyển sang chế độ RX rồi gửi lại
 *     "PONG(<nội dung>)" bằng `ds_send_str()`.
 */

#include <inttypes.h>
#include <stdio.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "ds_proto.h"

/* Nhãn log cho ESP_LOGx */
#define TAG            "ds_pingpong"
/*
 * Chọn vai trò khi biên dịch cho từng board:
 *   1 = Board A (Initiator: chủ động gửi PING rồi đợi PONG)
 *   0 = Board B (Responder: chờ PING rồi trả lời PONG)
 */
#define ROLE_INITIATOR 1

/* Cấu hình cặp chân D/S phù hợp theo dòng chip đích */
#if CONFIG_IDF_TARGET_ESP32C3
#  define BUS_PIN_D 3   /* Chân Data (D) trên ESP32-C3 */
#  define BUS_PIN_S 4   /* Chân Strobe (S) trên ESP32-C3 */
#else
#  define BUS_PIN_D 18  /* Chân Data (D) trên ESP32 */
#  define BUS_PIN_S 19  /* Chân Strobe (S) trên ESP32 */
#endif

/*
 * Một đối tượng liên kết duy nhất (cấp phát tĩnh, 0 malloc) dùng chung cho cả
 * chiều gửi và chiều nhận bán song công trên cùng 1 task.
 */
static ds_link_t s_bus;

/* Task chính xử lý luồng bán song công theo vai trò đã chọn */
static void pingpong_task(void *arg)
{
    (void)arg;
    /* Khởi tạo liên kết trên cặp chân D/S (trạng thái ban đầu: INPUT + PULL-UP) */
    if (ds_begin(&s_bus, BUS_PIN_D, BUS_PIN_S) != DS_OK) {
        ESP_LOGE(TAG, "ds_begin loi");
        vTaskDelete(NULL);
        return;
    }

    /* Hai buffer tĩnh riêng cho chiều phát và chiều thu (0 malloc, tiết kiệm stack) */
    static char tx_buf[64];
    static char rx_buf[128];

#if ROLE_INITIATOR
    /* ===== VAI TRÒ BOARD A (INITIATOR) ===== */
    uint32_t seq = 0U;
    for (;;) {
        snprintf(tx_buf, sizeof(tx_buf), "PING #%" PRIu32, seq++);
        ds_err_t err = ds_send_str(&s_bus, tx_buf);
        if (err == DS_OK) {
            ESP_LOGI(TAG, "Gui: %s -> cho PONG...", tx_buf);
            /*
             * Tự động chuyển `s_bus` sang chế độ RX trên cùng cặp dây D/S
             * và chờ phản hồi PONG tối đa 1500 ms.
             */
            int n = ds_receive(&s_bus, rx_buf, sizeof(rx_buf) - 1U, 1500U);
            if (n > 0) {
                rx_buf[n] = '\0';
                ESP_LOGI(TAG, "Nhan phan hoi (%d B): %s", n, rx_buf);
            } else if (n == 0) {
                /* Hết timeout 1500 ms (tương ứng `DS_ERR_TIMEOUT_WAKE`) mà Board B chưa đáp */
                ESP_LOGW(TAG, "Timeout khong nhan duoc PONG");
            } else {
                ESP_LOGW(TAG, "Loi nhan PONG: %s", ds_diag_err_name(ds_last_err(&s_bus)));
            }
        } else {
            ESP_LOGW(TAG, "Loi gui PING: %s", ds_diag_err_name(err));
        }
        vTaskDelay(pdMS_TO_TICKS(1500));
    }
#else
    /* ===== VAI TRÒ BOARD B (RESPONDER) ===== */
    for (;;) {
        /*
         * Lắng nghe yêu cầu từ Board A với timeout rảnh 500 ms.
         * Khi `n == 0` (`DS_ERR_TIMEOUT_WAKE`), bus đang rảnh bình thường -> tiếp tục vòng lặp.
         */
        int n = ds_receive(&s_bus, rx_buf, sizeof(rx_buf) - 1U, 500U);
        if (n > 0) {
            rx_buf[n] = '\0';
            ESP_LOGI(TAG, "Nhan (%d B): %s -> gui PONG", n, rx_buf);
            /*
             * Trễ ngắn 20 ms để đảm bảo Board A đã thoát hàm `ds_send_str()`,
             * thả bus về INPUT + PULL-UP và kịp vào trạng thái nghe `ds_receive()`.
             */
            vTaskDelay(pdMS_TO_TICKS(20));
            snprintf(tx_buf, sizeof(tx_buf), "PONG(%s)", rx_buf);
            ds_err_t err = ds_send_str(&s_bus, tx_buf);
            if (err != DS_OK) {
                ESP_LOGW(TAG, "Loi gui PONG: %s", ds_diag_err_name(err));
            }
        } else if (n < 0) {
            ESP_LOGW(TAG, "RX loi: %s", ds_diag_err_name(ds_last_err(&s_bus)));
        }
    }
#endif
}

/*
 * Khởi tạo một task duy nhất (stack 8192 B, ưu tiên 8) vì ví dụ này chạy trên
 * 2 board riêng biệt; không cần ghim lõi riêng giữa TX và RX trên cùng 1 board.
 */
void app_main(void)
{
    xTaskCreate(pingpong_task, "ds_pingpong", 8192, NULL, 8, NULL);
}
