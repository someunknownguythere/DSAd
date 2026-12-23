/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/*
 * Ví dụ 3: Truyền dữ liệu nhị phân / struct cảm biến qua lớp facade `ds_proto.h`.
 *
 * Mục đích:
 *   - Minh họa cách gửi trực tiếp một `struct` nhị phân nguyên khối bằng `ds_send()`
 *     và nhận đúng kích thước vào `struct` đích bằng `ds_receive()`, không cần
 *     tuần tự hóa (serialize) sang JSON hay chuỗi văn bản.
 *   - Sử dụng trường `magic` và kiểm tra kích thước byte nhận được để xác thực
 *     đúng định dạng gói tin ở tầng ứng dụng (bổ sung cho CRC32 của giao thức).
 *
 * Cách nối dây trên ESP32-WROOM-32 (chạy loopback nội bộ 2 lõi):
 *   - TX (Core 0): GPIO 18 (D) <---> GPIO 25 (D) của RX (Core 1)
 *   - TX (Core 0): GPIO 19 (S) <---> GPIO 26 (S) của RX (Core 1)
 *
 * Luồng hoạt động:
 *   1. Định nghĩa `sensor_packet_t` với `__attribute__((packed))` để không có
 *      byte đệm (padding) khác nhau giữa các kiến trúc/trình biên dịch.
 *   2. `tx_task` (Core 0) đóng gói dữ liệu cảm biến giả lập kèm dấu thời gian
 *      `esp_timer_get_time()` và gửi mỗi 1,5 giây.
 *   3. `rx_task` (Core 1) nhận trực tiếp vào biến `sensor_packet_t`, kiểm tra
 *      đúng kích thước + `magic` rồi in giá trị nhiệt độ, độ ẩm, áp suất và CRC32.
 */

#include <inttypes.h>
#include <stdint.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "ds_proto.h"

/* Nhãn log cho ESP_LOGx */
#define TAG "ds_binary_struct"

/*
 * Cấu trúc gói dữ liệu cảm biến nhị phân.
 * Thuộc tính `packed` loại bỏ byte đệm căn chỉnh (alignment padding) giúp kích thước
 * struct cố định (24 byte) và đồng nhất giữa bên gửi và bên nhận.
 */
typedef struct __attribute__((packed)) {
    uint32_t magic;       /* Mã nhận diện gói: 0x53454E53 (ASCII "SENS") */
    uint32_t seq;         /* Số thứ tự gói tăng dần theo từng lần gửi */
    int64_t  timestamp_us;/* Dấu thời gian lấy mẫu từ boot (micro giây) */
    int16_t  temp_c_x100; /* Nhiệt độ dạng số nguyên cố định ×100 (vd. 2535 = 25.35 °C) */
    uint16_t hum_pct_x100;/* Độ ẩm tương đối ×100 (vd. 6420 = 64.20 %) */
    uint32_t pressure_pa; /* Áp suất khí quyển tính theo Pascal (vd. 101325 Pa) */
} sensor_packet_t;

/*
 * Hai đối tượng liên kết cấp phát tĩnh (0 malloc), tách riêng cho từng lõi:
 *   - `s_tx`: chỉ truy cập bởi `tx_task` trên Core 0.
 *   - `s_rx`: chỉ truy cập bởi `rx_task` trên Core 1.
 */
static ds_link_t s_tx;
static ds_link_t s_rx;

/* Task phía thu (RX) — chạy trên Core 1 */
static void rx_task(void *arg)
{
    (void)arg;
    /* Khởi tạo liên kết RX trên GPIO25 (D) và GPIO26 (S) */
    if (ds_begin(&s_rx, 25, 26) != DS_OK) {
        ESP_LOGE(TAG, "ds_begin RX loi");
        vTaskDelete(NULL);
        return;
    }

    /* Vòng lặp nhận gói nhị phân liên tục */
    for (;;) {
        sensor_packet_t pkt = {0};
        /*
         * Chờ nhận tối đa `sizeof(pkt)` byte với timeout đánh thức 500 ms.
         * - `n == 0`: hết timeout chờ rảnh (`DS_ERR_TIMEOUT_WAKE`), bỏ qua và chờ tiếp.
         * - `n < 0`: lỗi giao thức thực sự (in qua `ds_last_err()`).
         */
        int n = ds_receive(&s_rx, &pkt, sizeof(pkt), 500U);
        if (n == (int)sizeof(pkt) && pkt.magic == 0x53454E53UL) {
            /* Đúng kích thước struct và mã magic -> giải mã số nguyên cố định để in không cần float */
            ESP_LOGI(TAG, "RX struct #%03" PRIu32 ": T=%d.%02d C, RH=%u.%02u%%, P=%" PRIu32 " Pa (CRC32=0x%08" PRIX32 ")",
                     pkt.seq,
                     (int)(pkt.temp_c_x100 / 100), (int)(pkt.temp_c_x100 % 100),
                     (unsigned)(pkt.hum_pct_x100 / 100U), (unsigned)(pkt.hum_pct_x100 % 100U),
                     pkt.pressure_pa,
                     ds_last_rx_stats(&s_rx)->global_crc32);
        } else if (n > 0) {
            /* Nhận được dữ liệu hợp lệ ở tầng link nhưng sai định dạng ứng dụng */
            ESP_LOGW(TAG, "RX kich thuoc/magic khong khop: %d B", n);
        } else if (n < 0) {
            ESP_LOGW(TAG, "RX loi: %s", ds_diag_err_name(ds_last_err(&s_rx)));
        }
    }
}

/* Task phía phát (TX) — chạy trên Core 0 */
static void tx_task(void *arg)
{
    (void)arg;
    /* Khởi tạo liên kết TX trên GPIO18 (D) và GPIO19 (S) */
    if (ds_begin(&s_tx, 18, 19) != DS_OK) {
        ESP_LOGE(TAG, "ds_begin TX loi");
        vTaskDelete(NULL);
        return;
    }
    /* Chờ 500 ms cho `rx_task` vào trạng thái lắng nghe */
    vTaskDelay(pdMS_TO_TICKS(500));

    uint32_t seq = 0U;
    /* Vòng lặp tạo và gửi struct cảm biến mỗi 1,5 giây */
    for (;;) {
        sensor_packet_t pkt = {
            .magic        = 0x53454E53UL,
            .seq          = seq++,
            .timestamp_us = esp_timer_get_time(),
            .temp_c_x100  = (int16_t)(2500 + (seq % 50U)),   /* 25.00 .. 25.49 °C */
            .hum_pct_x100 = (uint16_t)(6000U + (seq % 100U)),/* 60.00 .. 60.99 %  */
            .pressure_pa  = 101325UL,                        /* 1 atm chuẩn       */
        };

        ds_err_t err = ds_send(&s_tx, &pkt, sizeof(pkt));
        if (err == DS_OK) {
            ESP_LOGI(TAG, "TX struct #%03" PRIu32 " (%u B) OK", pkt.seq, (unsigned)sizeof(pkt));
        } else {
            ESP_LOGW(TAG, "TX loi: %s", ds_diag_err_name(err));
        }
        vTaskDelay(pdMS_TO_TICKS(1500));
    }
}

/*
 * Phân bổ task theo lõi trên ESP32 dual-core:
 * - Core 1: `rx_task` (ưu tiên 10) giữ timing nhận và deadline ACK 400 µs ổn định.
 * - Core 0: `tx_task` (ưu tiên 8, stack 8192 B) phát gói độc lập.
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
