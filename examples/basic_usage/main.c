/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/*
 * Ví dụ 1: Sử dụng tối giản kiểu Wire.h thông qua lớp facade `ds_proto.h`
 *          (1 dòng gửi `ds_send_str()`, 1 dòng nghe `ds_receive()`).
 *
 * Mục đích:
 *   - Minh họa cách khởi tạo nhanh liên kết Dual-Signal (D/S) bằng API bậc cao
 *     `ds_proto.h`, phù hợp cho ứng dụng gửi/nhận thông điệp chuỗi ngắn mà
 *     không cần cấu hình sâu tầng `ds_tx.h` / `ds_rx.h`.
 *   - Ghi chú cho C++ / Arduino: có thể dùng lớp bọc `DSWire` tương đương:
 *       DSWire wire; wire.begin(18, 19); wire.send("Hi");
 *
 * Cách nối dây trên ESP32-WROOM-32 (chạy loopback nội bộ 2 lõi):
 *   - TX (Core 0): GPIO 18 (D - Data) <---> GPIO 25 (D - Data) của RX (Core 1)
 *   - TX (Core 0): GPIO 19 (S - Strobe) <---> GPIO 26 (S - Strobe) của RX (Core 1)
 *   - (Nếu chạy trên 2 board riêng, nối thêm GND <-> GND, không nối 3V3/5V).
 *
 * Luồng hoạt động:
 *   1. `app_main()` tạo `rx_task` ghim cố định trên Core 1 (ưu tiên 10) và
 *      `tx_task` ghim trên Core 0 (ưu tiên 8) để không tranh chấp CPU.
 *   2. `rx_task` gọi `ds_begin()` gắn chân 25/26, sau đó vòng lặp chờ phiên
 *      bằng `ds_receive()` với timeout 500 ms.
 *   3. `tx_task` đợi 500 ms cho RX sẵn sàng, sau đó gửi chuỗi "Hello DS #n"
 *      mỗi 2 giây bằng `ds_send_str()`.
 */

#include <stdio.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "ds_proto.h"

/* Nhãn (tag) dùng cho hệ thống log ESP_LOGx của ví dụ này */
#define TAG "ds_example"

/*
 * Hai đối tượng liên kết riêng biệt (cấp phát tĩnh, 0 malloc):
 *   - `s_tx`: giữ trạng thái phía phát (chạy trên Core 0).
 *   - `s_rx`: giữ trạng thái phía thu (chạy trên Core 1).
 * Tách riêng struct cho từng lõi giúp tránh tranh chấp dữ liệu (data race)
 * và không tốn stack của task FreeRTOS.
 */
static ds_link_t s_tx;
static ds_link_t s_rx;

/* Task phía thu (RX) — chạy trên Core 1 */
static void rx_task(void *arg)
{
    (void)arg;
    /*
     * Buffer tĩnh riêng cho task RX (0 malloc, không chiếm stack của task).
     * Kích thước 256 byte (dành 1 byte cuối cho ký tự kết thúc chuỗi '\0').
     */
    static char buf[256];

    /* Khởi tạo liên kết RX trên cặp chân D = GPIO25, S = GPIO26 */
    if (ds_begin(&s_rx, 25, 26) != DS_OK) {
        ESP_LOGE(TAG, "ds_begin RX loi");
        vTaskDelete(NULL);
        return;
    }

    /* Vòng lặp chính liên tục lắng nghe gói tin mới */
    for (;;) {
        /*
         * Chờ nhận dữ liệu tối đa `sizeof(buf) - 1` byte với timeout đánh thức 500 ms.
         * Giá trị trả về của `ds_receive()`:
         *   > 0 : số byte nhận được hợp lệ.
         *   == 0: hết timeout chờ đánh thức (tương ứng `DS_ERR_TIMEOUT_WAKE`,
         *         trạng thái bình thường khi đường truyền rảnh -> tiếp tục lặp).
         *   < 0 : lỗi giao thức hoặc lỗi CRC/timeout phiên thực sự.
         */
        int n = ds_receive(&s_rx, buf, sizeof(buf) - 1U, 500U);
        if (n > 0) {
            buf[n] = '\0'; /* Đảm bảo kết thúc chuỗi hợp lệ trước khi in */
            ESP_LOGI(TAG, "RX (%d B): %s", n, buf);
        } else if (n < 0) {
            /* Tra cứu mã lỗi chi tiết của lần nhận gần nhất qua `ds_last_err()` */
            ESP_LOGW(TAG, "RX loi: %s", ds_diag_err_name(ds_last_err(&s_rx)));
        }
    }
}

/* Task phía phát (TX) — chạy trên Core 0 */
static void tx_task(void *arg)
{
    (void)arg;
    /* Buffer tĩnh riêng cho task TX (0 malloc, tránh cấp phát trên stack) */
    static char msg[64];
    uint32_t counter = 0U;

    /* Khởi tạo liên kết TX trên cặp chân D = GPIO18, S = GPIO19 */
    if (ds_begin(&s_tx, 18, 19) != DS_OK) {
        ESP_LOGE(TAG, "ds_begin TX loi");
        vTaskDelete(NULL);
        return;
    }
    /* Chờ 500 ms để đảm bảo `rx_task` đã khởi tạo xong và vào trạng thái nghe */
    vTaskDelay(pdMS_TO_TICKS(500));

    /* Vòng lặp gửi chuỗi định kỳ mỗi 2 giây */
    for (;;) {
        snprintf(msg, sizeof(msg), "Hello DS #%lu", (unsigned long)counter++);
        ds_err_t err = ds_send_str(&s_tx, msg);
        if (err == DS_OK) {
            ESP_LOGI(TAG, "TX OK: %s", msg);
        } else {
            /* Ghi nhận lỗi gửi (ví dụ: không có RX phản hồi hoặc mất kết nối) */
            ESP_LOGW(TAG, "TX loi: %s", ds_diag_err_name(err));
        }
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

/*
 * Điểm vào chính của ESP-IDF.
 * - Trên chip dual-core (ESP32): ghim `rx_task` vào Core 1 với mức ưu tiên cao hơn (10)
 *   để đáp ứng kịp thời các xung phần cứng và deadline phản hồi ACK (400 µs);
 *   ghim `tx_task` vào Core 0 (ưu tiên 8) để hai đầu TX/RX chạy song song thực sự,
 *   không bị xen kẽ làm lệch timing vi giây.
 * - Trên chip đơn lõi (unicore, vd. ESP32-C3): chỉ chạy `rx_task` làm node nhận.
 */
void app_main(void)
{
#if !CONFIG_FREERTOS_UNICORE
    xTaskCreatePinnedToCore(rx_task, "ds_rx", 6144, NULL, 10, NULL, 1);
    xTaskCreatePinnedToCore(tx_task, "ds_tx", 6144, NULL,  8, NULL, 0);
#else
    xTaskCreate(rx_task, "ds_rx", 6144, NULL, 10, NULL);
#endif
}
