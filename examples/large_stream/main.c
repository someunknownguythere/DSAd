/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/*
 * Ví dụ 4: Truyền luồng dữ liệu lớn 16 KB không tốn RAM (Streaming + Goodput/PDR).
 *
 * Mục đích:
 *   - Minh họa chế độ truyền luồng (zero-copy / zero-buffer streaming) bằng
 *     `ds_tx_send_stream()` với callback `fill_payload_cb` và `on_payload_cb`,
 *     không cần cấp phát buffer 16 KB trong RAM.
 *   - Minh họa quy tắc bắt buộc C1: mọi dữ liệu sinh/kiểm tra theo luồng phải
 *     tính theo byte `offset` tuyệt đối (KHÔNG dùng chỉ số gói/frame) để an toàn
 *     khi giao thức tự cắt lại (re-slice) kích thước frame giữa 64 B / 32 B / 16 B.
 *   - Tính toán Effective Goodput, Steady-State Goodput và PDR hoàn toàn bằng
 *     số nguyên (integer math, không dùng float) để tránh tốn chu kỳ FPU.
 *
 * Cách nối dây trên ESP32-WROOM-32 (chạy loopback nội bộ 2 lõi):
 *   - TX (Core 0): GPIO 18 (D) <---> GPIO 25 (D) của RX (Core 1)
 *   - TX (Core 0): GPIO 19 (S) <---> GPIO 26 (S) của RX (Core 1)
 *
 * Luồng hoạt động:
 *   1. `tx_task` (Core 0) gọi `ds_tx_send_stream()` phát 16384 byte mỗi 3 giây;
 *      khi cần dữ liệu cho mỗi frame, giao thức gọi `tx_fill_cb(offset, dst, len)`.
 *   2. `rx_task` (Core 1) nhận từng mảnh trong `rx_verify_cb(offset, src, len)`
 *      và đối chiếu ngay với hàm giả ngẫu nhiên `stream_byte_at(offset)`.
 *   3. Cuối mỗi phiên, RX tính và in thông lượng thực tế (eff), thông lượng ổn
 *      định (ss), tỷ lệ giao thành công (PDR) và đối chiếu CRC32 giữa TX và RX.
 */

#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "ds_diag.h"
#include "ds_rx.h"
#include "ds_tx.h"

/* Nhãn log cho ESP_LOGx */
#define TAG          "ds_stream"
/* Cặp chân GPIO của phía phát TX (Core 0) */
#define TX_PIN_D     18
#define TX_PIN_S     19
/* Cặp chân GPIO của phía thu RX (Core 1) */
#define RX_PIN_D     25
#define RX_PIN_S     26
/* Tổng số byte truyền trong mỗi phiên luồng (16 KB) */
#define STREAM_BYTES 16384U

/*
 * Hàm sinh byte tất định (xorshift32) chỉ phụ thuộc vào byte `offset` tuyệt đối.
 * BẮT BUỘC dùng `offset` thay vì chỉ số gói (packet index): khi giao thức thích
 * nghi tốc độ và re-slice (C1) kích thước payload giữa 64 B / 32 B / 16 B hoặc
 * truyền lại một đoạn, giá trị tại mỗi vị trí byte vẫn luôn khớp tuyệt đối.
 */
static inline uint8_t stream_byte_at(uint32_t offset)
{
    uint32_t x = offset ^ 0xA5A55A5AUL;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return (uint8_t)(x & 0xFFU);
}

/*
 * Callback điền dữ liệu của phía phát (TX).
 * Giao thức gọi ngay trước khi đóng gói từng frame tại vị trí `offset` với độ
 * dài `len`, giúp truyền luồng 16 KB mà không cần giữ toàn bộ mảng trong RAM.
 */
static void tx_fill_cb(uint32_t offset, uint8_t *dst, size_t len, void *ctx)
{
    (void)ctx;
    for (size_t i = 0U; i < len; i++) {
        dst[i] = stream_byte_at(offset + (uint32_t)i);
    }
}

/*
 * Callback kiểm tra dữ liệu tại chỗ của phía thu (RX).
 * - Tính đối chiếu theo `offset + i` để tương thích với C1 re-slice.
 * - KHÔNG gọi `ESP_LOG*` hay thao tác chậm trong callback này để đảm bảo phản
 *   hồi ACK kịp deadline 400 µs.
 * - Trả về `false` nếu phát hiện sai lệch dữ liệu (sẽ tăng bộ đếm `frames_payload_err`).
 */
static bool rx_verify_cb(uint32_t offset, const uint8_t *src, size_t len, void *ctx)
{
    (void)ctx;
    /* Không gọi ESP_LOG trong callback để đảm bảo kịp deadline 400 µs */
    for (size_t i = 0U; i < len; i++) {
        if (src[i] != stream_byte_at(offset + (uint32_t)i)) {
            return false;
        }
    }
    return true;
}

/* Task phía thu (RX) — chạy trên Core 1 */
static void rx_task(void *arg)
{
    (void)arg;
    ds_rx_handle_t rx = NULL;
    ds_rx_config_t cfg = DS_RX_CONFIG_DEFAULT(RX_PIN_D, RX_PIN_S);
    cfg.on_payload_cb = rx_verify_cb;

    if (ds_rx_init(&cfg, &rx) != DS_OK) {
        ESP_LOGE(TAG, "ds_rx_init loi");
        vTaskDelete(NULL);
        return;
    }

    /* Vòng lặp nhận phiên và tính toán các chỉ số hiệu năng */
    for (;;) {
        ds_rx_stats_t st = {0};
        ds_err_t err = ds_rx_receive_session(rx, 500U, &st);
        if (err == DS_OK) {
            /* Thời gian toàn phiên (gồm cả WAKE + SYNC): từ t_wake_us đến t_end_us */
            int64_t dt_eff = st.t_end_us - st.t_wake_us;
            /* Thời gian pha truyền dữ liệu ổn định (không tính setup): từ t_data_start_us đến t_end_us */
            int64_t dt_ss  = st.t_end_us - st.t_data_start_us;

            /*
             * Công thức số nguyên tính Goodput nhân 100 (đơn vị 0.01 kbps, in ra XX.YY kbps):
             *   Goodput (kbps) = (bytes * 8 bits) / (dt_us / 1e6 s) / 1000
             *                  = (bytes * 8000) / dt_us
             *   => Goodput_x100 = (bytes * 800000ULL) / dt_us
             */
            uint32_t eff_x100 = (dt_eff > 0)
                ? (uint32_t)((st.valid_unique_payload_bytes * 800000ULL) / (uint64_t)dt_eff) : 0U;
            uint32_t ss_x100 = (dt_ss > 0)
                ? (uint32_t)((st.valid_unique_payload_bytes * 800000ULL) / (uint64_t)dt_ss) : 0U;

            /*
             * Công thức số nguyên tính PDR nhân 100 (đơn vị 0.01%, in ra XX.YY%):
             *   PDR (%) = (rx_valid / reported_tx_frames) * 100
             *   => PDR_x100 = (rx_valid * 10000ULL) / reported_tx_frames
             */
            uint32_t pdr_x100 = (st.has_tx_stats && st.reported_tx_frames > 0U)
                ? (uint32_t)(((uint64_t)st.rx_valid * 10000ULL) / st.reported_tx_frames) : 0U;

            /* Đối chiếu CRC32 toàn phiên do RX tự tính với CRC32 mà TX báo cáo trong gói END */
            bool crc_ok = st.has_tx_stats && (st.global_crc32 == st.reported_tx_crc32);

            ESP_LOGI(TAG, "RX 16KB OK: eff=%" PRIu32 ".%02" PRIu32 " kbps, ss=%" PRIu32 ".%02" PRIu32
                          " kbps, PDR=%" PRIu32 ".%02" PRIu32 "%%, pay_err=%" PRIu32 ", crc_match=%d",
                     eff_x100 / 100U, eff_x100 % 100U,
                     ss_x100 / 100U, ss_x100 % 100U,
                     pdr_x100 / 100U, pdr_x100 % 100U,
                     st.frames_payload_err, crc_ok ? 1 : 0);
        } else if (err != DS_ERR_TIMEOUT_WAKE) {
            /* Bỏ qua `DS_ERR_TIMEOUT_WAKE` (timeout rảnh bình thường), chỉ cảnh báo lỗi thật */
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
    cfg.fill_payload_cb = tx_fill_cb; /* Gắn callback sinh dữ liệu theo byte offset */

    if (ds_tx_init(&cfg, &tx) != DS_OK) {
        ESP_LOGE(TAG, "ds_tx_init loi");
        vTaskDelete(NULL);
        return;
    }

    /* Chờ 500 ms để `rx_task` sẵn sàng lắng nghe */
    vTaskDelay(pdMS_TO_TICKS(500));
    uint8_t sid = 1U; /* Session ID quay vòng 1..255 */

    /* Vòng lặp phát luồng 16 KB mỗi 3 giây */
    for (;;) {
        ds_tx_stats_t st = {0};
        ds_err_t err = ds_tx_send_stream(tx, sid, /*pattern_id=*/0U, STREAM_BYTES, &st);
        if (err == DS_OK) {
            ESP_LOGI(TAG, "TX 16KB OK: sid=%u frames=%" PRIu32 " retries=%" PRIu32 " CRC32=0x%08" PRIX32,
                     (unsigned)sid, st.total_tx_frames, st.retransmissions, st.global_crc32);
        } else {
            ESP_LOGW(TAG, "TX ERR: %s", ds_diag_err_name(err));
        }
        sid = (sid == 255U) ? 1U : (uint8_t)(sid + 1U);
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}

/*
 * Ghim lõi CPU trên ESP32 dual-core:
 * - Core 1: `rx_task` (ưu tiên 10) giữ độ trễ ngắt/ACK thấp (< 400 µs).
 * - Core 0: `tx_task` (ưu tiên 8, stack 8192 B) phát luồng liên tục không cản trở RX.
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
