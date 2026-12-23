/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/*
 * Ví dụ 7: Đo băng thông & tỷ lệ mất gói lặp lại N lần (Bandwidth Benchmark).
 *
 * Mục đích:
 *   - Chạy lặp `BENCH_RUNS` = 5 phiên truyền liên tiếp, mỗi phiên 16 KB
 *     (hỗ trợ chọn mẫu dữ liệu PRBS / 0xAA-0x55 / 0x00), báo cáo chi tiết từng
 *     lần và tổng kết trung bình / min / max:
 *       + Effective Goodput (kbps, tính từ `t_wake_us` -> `t_end_us`)
 *       + Steady-State Goodput (kbps, tính từ `t_data_start_us` -> `t_end_us`)
 *       + Setup Time (µs, `t_data_start_us - t_wake_us`)
 *       + Raw Delivery Ratio — PDR (%) & Raw Drop Rate (%)
 *       + Phân bố tốc độ thực tế (Rate Histogram R0..R11)
 *   - Tắt vòng đệm trace (`enable_trace = false`) để loại bỏ overhead ghi log
 *     nội bộ, phản ánh đúng hiệu năng cực đại của giao thức.
 *
 * Cách nối dây trên ESP32-WROOM-32 (chạy loopback nội bộ 2 lõi):
 *   - TX (Core 0): GPIO 18 (D) <---> GPIO 25 (D) của RX (Core 1)
 *   - TX (Core 0): GPIO 19 (S) <---> GPIO 26 (S) của RX (Core 1)
 *
 * Luồng hoạt động:
 *   1. `tx_task` (Core 0) gửi 5 phiên 16 KB liên tiếp (cách nhau 300 ms) bằng
 *      `ds_tx_send_stream()` truyền kèm `pattern_id`, sau đó giải phóng handle
 *      và tự kết thúc.
 *   2. `rx_task` (Core 1) nhận `pattern_id` trong `rx_on_start()`, đối chiếu
 *      từng byte theo `offset` trong `rx_verify_cb()`, in kết quả từng lần và
 *      in bảng tổng kết sau đủ 5 lần thành công.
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
#define TAG          "ds_bench"
/* Cặp chân GPIO của phía phát TX (Core 0) */
#define TX_PIN_D     18
#define TX_PIN_S     19
/* Cặp chân GPIO của phía thu RX (Core 1) */
#define RX_PIN_D     25
#define RX_PIN_S     26
/* Số lần chạy đo liên tiếp trong một đợt benchmark */
#define BENCH_RUNS   5U
/* Kích thước dữ liệu mỗi lần đo (16 KB) */
#define BENCH_BYTES  16384U

/* Các mẫu dữ liệu kiểm thử: giả ngẫu nhiên (PRBS), xen kẽ 0xAA/0x55, hoặc toàn 0x00 */
enum { PAT_PRBS = 0, PAT_AA_55 = 1, PAT_ALL_00 = 2 };

/*
 * Mã mẫu dữ liệu của phiên RX hiện tại (cập nhật trong `rx_on_start()`, đọc
 * trong `rx_verify_cb()`). Dùng `volatile` để tránh trình biên dịch cache giá trị.
 */
static volatile uint8_t s_rx_pat = PAT_PRBS;

/*
 * Hàm sinh byte kiểm thử theo mẫu `pat` và byte `offset` tuyệt đối.
 * BẮT BUỘC tính theo byte `offset` (KHÔNG dùng chỉ số gói) để luôn khớp khi
 * giao thức tự thay đổi bậc tốc độ và thực hiện C1 re-slice 64 B / 32 B / 16 B.
 */
static inline uint8_t bench_byte(uint8_t pat, uint32_t offset)
{
    if (pat == PAT_AA_55) {
        return (offset & 1U) ? 0x55U : 0xAAU;
    }
    if (pat == PAT_ALL_00) {
        return 0x00U;
    }
    /* Mẫu PRBS (xorshift32) với hằng số tỷ lệ vàng 0x9E3779B9 */
    uint32_t x = offset ^ 0x9E3779B9UL;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return (uint8_t)(x & 0xFFU);
}

/* Callback điền payload theo byte offset cho phía phát TX (truyền `cur_pat` qua `ctx`) */
static void tx_fill_cb(uint32_t offset, uint8_t *dst, size_t len, void *ctx)
{
    uint8_t pat = *(const uint8_t *)ctx;
    for (size_t i = 0U; i < len; i++) {
        dst[i] = bench_byte(pat, offset + (uint32_t)i);
    }
}

/*
 * Callback đầu phiên của RX: lưu lại `pattern_id` mà TX gửi trong gói SYNC.
 * Không gọi `ESP_LOG*` trong callback để giữ deadline phản hồi ACK 400 µs.
 */
static void rx_on_start(uint8_t sid, uint8_t pat, uint32_t total, void *ctx)
{
    (void)sid; (void)total; (void)ctx;
    s_rx_pat = pat;
}

/*
 * Callback xác minh payload tại chỗ của RX theo byte `offset + i`.
 * Không gọi `ESP_LOG*` để không làm trễ deadline phản hồi ACK 400 µs.
 */
static bool rx_verify_cb(uint32_t offset, const uint8_t *src, size_t len, void *ctx)
{
    (void)ctx;
    uint8_t pat = s_rx_pat;
    for (size_t i = 0U; i < len; i++) {
        if (src[i] != bench_byte(pat, offset + (uint32_t)i)) {
            return false;
        }
    }
    return true;
}

/* Định dạng mảng phân bố tốc độ `rate_hist[0..11]` thành chuỗi gọn dạng "R0:2 R8:15 ..." */
static void format_rate_hist(const uint32_t hist[DS_RATE_COUNT], char *dst, size_t dst_sz)
{
    size_t pos = 0U;
    dst[0] = '\0';
    for (uint8_t r = 0U; r < DS_RATE_COUNT; r++) {
        if (hist[r] > 0U && pos + 16U < dst_sz) {
            int n = snprintf(dst + pos, dst_sz - pos, "%sR%u:%" PRIu32,
                             (pos > 0U) ? " " : "", (unsigned)r, hist[r]);
            if (n > 0) {
                pos += (size_t)n;
            }
        }
    }
}

/* Task phía thu (RX) — chạy trên Core 1 */
static void rx_task(void *arg)
{
    (void)arg;
    ds_rx_handle_t rx = NULL;
    ds_rx_config_t cfg = DS_RX_CONFIG_DEFAULT(RX_PIN_D, RX_PIN_S);
    cfg.enable_trace = false;             /* Tắt trace khi benchmark để đo băng thông tối đa */
    cfg.on_session_start_cb = rx_on_start;
    cfg.on_payload_cb = rx_verify_cb;

    if (ds_rx_init(&cfg, &rx) != DS_OK) {
        ESP_LOGE(TAG, "ds_rx_init loi");
        vTaskDelete(NULL);
        return;
    }

    /* Các biến tích lũy thống kê cho đợt `BENCH_RUNS` lần đo (tính bằng số nguyên ×100) */
    uint32_t ok_runs = 0U;
    uint64_t sum_eff_x100 = 0ULL;
    uint64_t sum_ss_x100 = 0ULL;
    uint32_t min_eff_x100 = UINT32_MAX;
    uint32_t max_eff_x100 = 0U;
    /* Buffer tĩnh riêng của task RX để định dạng chuỗi phân bố tốc độ (0 malloc) */
    static char hist_str[160];

    /* Vòng lặp nhận phiên và báo cáo kết quả benchmark */
    for (;;) {
        ds_rx_stats_t st = {0};
        ds_err_t err = ds_rx_receive_session(rx, 500U, &st);
        if (err == DS_OK) {
            int64_t dt_eff = st.t_end_us - st.t_wake_us;        /* Tổng thời gian phiên (µs) */
            int64_t dt_ss  = st.t_end_us - st.t_data_start_us;  /* Thời gian truyền dữ liệu ổn định (µs) */
            int64_t t_setup = st.t_data_start_us - st.t_wake_us;/* Thời gian khởi tạo WAKE + SYNC (µs) */

            /*
             * Công thức số nguyên (nhân 100 để lấy 2 chữ số thập phân mà không dùng float):
             *   Goodput (kbps) = (bytes * 8) / (dt_us / 1e6) / 1000 = (bytes * 8000) / dt_us
             *   => eff, ss (0.01 kbps) = (valid_unique_payload_bytes * 800000ULL) / dt_us
             */
            uint32_t eff = (dt_eff > 0)
                ? (uint32_t)((st.valid_unique_payload_bytes * 800000ULL) / (uint64_t)dt_eff) : 0U;
            uint32_t ss = (dt_ss > 0)
                ? (uint32_t)((st.valid_unique_payload_bytes * 800000ULL) / (uint64_t)dt_ss) : 0U;

            /*
             * Công thức số nguyên tính PDR & Drop Rate (nhân 100, đơn vị 0.01%):
             *   PDR_x100  = (rx_valid * 10000ULL) / reported_tx_frames
             *   Drop_x100 = 10000 - PDR_x100 (tương ứng 100.00% - PDR%)
             */
            uint32_t pdr = (st.has_tx_stats && st.reported_tx_frames > 0U)
                ? (uint32_t)(((uint64_t)st.rx_valid * 10000ULL) / st.reported_tx_frames) : 0U;
            uint32_t drop = (pdr <= 10000U) ? (10000U - pdr) : 0U;
            bool crc_ok = st.has_tx_stats && (st.global_crc32 == st.reported_tx_crc32);

            ok_runs++;
            sum_eff_x100 += eff;
            sum_ss_x100 += ss;
            if (eff < min_eff_x100) min_eff_x100 = eff;
            if (eff > max_eff_x100) max_eff_x100 = eff;
            format_rate_hist(st.rate_hist, hist_str, sizeof(hist_str));

            ESP_LOGI(TAG, "[Run %" PRIu32 "/%u] eff=%" PRIu32 ".%02" PRIu32 " kbps | ss=%" PRIu32 ".%02" PRIu32
                          " kbps | setup=%" PRId64 " us | PDR=%" PRIu32 ".%02" PRIu32 "%% (drop %" PRIu32 ".%02" PRIu32
                          "%%) | crc_ok=%d | %s",
                     ok_runs, (unsigned)BENCH_RUNS,
                     eff / 100U, eff % 100U, ss / 100U, ss % 100U, t_setup,
                     pdr / 100U, pdr % 100U, drop / 100U, drop % 100U,
                     crc_ok ? 1 : 0, hist_str);

            /* Đủ `BENCH_RUNS` lần: in tổng kết trung bình / min / max rồi đặt lại bộ tích lũy */
            if (ok_runs == BENCH_RUNS) {
                uint32_t avg_eff = (uint32_t)(sum_eff_x100 / ok_runs);
                uint32_t avg_ss  = (uint32_t)(sum_ss_x100 / ok_runs);
                ESP_LOGI(TAG, "=== TONG KET (%u x %u B) === avg_eff=%" PRIu32 ".%02" PRIu32
                              " kbps (min=%" PRIu32 ".%02" PRIu32 ", max=%" PRIu32 ".%02" PRIu32
                              ") | avg_ss=%" PRIu32 ".%02" PRIu32 " kbps",
                         (unsigned)BENCH_RUNS, (unsigned)BENCH_BYTES,
                         avg_eff / 100U, avg_eff % 100U,
                         min_eff_x100 / 100U, min_eff_x100 % 100U,
                         max_eff_x100 / 100U, max_eff_x100 % 100U,
                         avg_ss / 100U, avg_ss % 100U);
                ok_runs = 0U;
                sum_eff_x100 = 0ULL;
                sum_ss_x100 = 0ULL;
                min_eff_x100 = UINT32_MAX;
                max_eff_x100 = 0U;
            }
        } else if (err != DS_ERR_TIMEOUT_WAKE) {
            /* Bỏ qua `DS_ERR_TIMEOUT_WAKE` (timeout rảnh 500 ms bình thường) */
            ESP_LOGW(TAG, "RX ERR: %s", ds_diag_err_name(err));
        }
    }
}

/* Task phía phát (TX) — chạy trên Core 0 */
static void tx_task(void *arg)
{
    (void)arg;
    /* Biến tĩnh giữ mẫu dữ liệu đang chạy để truyền con trỏ an toàn qua `cfg.user_ctx` */
    static uint8_t cur_pat = PAT_PRBS;
    ds_tx_handle_t tx = NULL;
    ds_tx_config_t cfg = DS_TX_CONFIG_DEFAULT(TX_PIN_D, TX_PIN_S);
    cfg.enable_trace = false;         /* Tắt trace khi benchmark */
    cfg.fill_payload_cb = tx_fill_cb;
    cfg.user_ctx = &cur_pat;

    if (ds_tx_init(&cfg, &tx) != DS_OK) {
        ESP_LOGE(TAG, "ds_tx_init loi");
        vTaskDelete(NULL);
        return;
    }

    /* Chờ 500 ms cho `rx_task` sẵn sàng */
    vTaskDelay(pdMS_TO_TICKS(500));
    uint8_t sid = 1U;

    /* Phát đủ `BENCH_RUNS` phiên liên tiếp, nghỉ 300 ms giữa mỗi phiên */
    for (uint32_t i = 0U; i < BENCH_RUNS; i++) {
        ds_tx_stats_t st = {0};
        ds_err_t err = ds_tx_send_stream(tx, sid, cur_pat, BENCH_BYTES, &st);
        if (err != DS_OK) {
            ESP_LOGW(TAG, "TX Run %" PRIu32 " ERR: %s", i + 1U, ds_diag_err_name(err));
        }
        sid = (sid == 255U) ? 1U : (uint8_t)(sid + 1U);
        vTaskDelay(pdMS_TO_TICKS(300));
    }

    /* Dọn tài nguyên TX sau khi hoàn tất đợt đo và tự kết thúc task */
    ds_tx_deinit(tx);
    ESP_LOGI(TAG, "Hoan tat %u lan do bang thong.", (unsigned)BENCH_RUNS);
    vTaskDelete(NULL);
}

/*
 * Ghim lõi CPU trên ESP32 dual-core:
 * - Core 1: `rx_task` (ưu tiên 10) bảo đảm timing thu và deadline ACK 400 µs chính xác.
 * - Core 0: `tx_task` (ưu tiên 8, stack 8192 B) phát benchmark độc lập.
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
