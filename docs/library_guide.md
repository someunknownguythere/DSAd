# Hướng dẫn sử dụng & tích hợp thư viện DSAd (`ds_proto`)

Tài liệu này mô tả cấu trúc, API công khai, cách tích hợp (copy-paste ready) và cách port thư viện giao thức **DSAd (Data Strobe Adaptive Transfer protocol)** 2 dây bán song công (`components/ds_proto/`) sang các nền tảng vi điều khiển khác.

Xem thêm các tài liệu thiết kế gốc:
- [protocol_design.md](file:///c:/workspace/project_tf_protocol/docs/protocol_design.md) — Đặc tả giao thức & timing
- [coding_rule.md](file:///c:/workspace/project_tf_protocol/docs/coding_rule.md) — Quy tắc kiến trúc thư viện & C11
- [safety_rule.md](file:///c:/workspace/project_tf_protocol/docs/safety_rule.md) — An toàn điện & xung đột bus
- [co_che_do_luong.md](file:///c:/workspace/project_tf_protocol/docs/co_che_do_luong.md) — Cơ chế đo Goodput / Raw PDR

---

## 1. Tổng quan & cấu trúc thư viện (`components/ds_proto/`)

`ds_proto` được thiết kế theo mô hình **driver thuần** tương tự driver I2C/UART/SPI: toàn bộ trạng thái nằm trong handle riêng (`ds_tx_handle_t`, `ds_rx_handle_t`), không chứa logic ứng dụng hay quản lý luồng.

```text
components/ds_proto/
├── CMakeLists.txt               # Đăng ký component ESP-IDF (tự chọn HAL IDF hoặc Mock)
├── include/                     # Public API (chỉ cần include thư mục này ở app)
│   ├── ds_types.h               # Hằng số, ds_err_t, state, profile, Tx/Rx stats
│   ├── ds_tx.h                  # API phía phát (Tx handle, config, send_buf/stream)
│   ├── ds_rx.h                  # API phía nhận (Rx handle, config, receive_session)
│   ├── ds_diag.h                # Trace ring buffer & formatter (snprintf)
│   └── ds_proto.h               # Facade kiểu Wire.h (ds_link_t C / DSWire C++)
└── src/                         # Triển khai nội bộ (không leak SDK ra ngoài hal/)
    ├── ds_config_priv.h / .c    # Bảng DS_RATE_TABLE[0..11], timeout & kiểm tra bất biến
    ├── ds_crc.h / .c            # CRC-16-CCITT, CRC-8-AUTOSAR, CRC-32 IEEE
    ├── ds_frame.h / .c          # Đóng/mở HDR0/HDR1, ACK, CTRL_SYNC, CTRL_STATS
    ├── ds_adapt.h / .c          # Thuật toán thích nghi tốc độ (hysteresis 3 vùng, cooldown)
    ├── ds_phy.h / .c            # Bit-banging Pure Data-Strobe 2 dây (D, S)
    ├── ds_tx.c                  # Máy trạng thái Stop-and-Wait phía Tx
    ├── ds_rx.c                  # Máy trạng thái Stop-and-Wait phía Rx
    ├── ds_diag.c                # Ghi trace 256 slot (3 KB) & format chuỗi an toàn
    ├── ds_proto.c               # Triển khai facade ds_begin/ds_send/ds_receive
    └── hal/                     # Lớp trừu tượng phần cứng (duy nhất nơi gọi SDK/thanh ghi)
        ├── ds_hal.h             # Contract HAL khả chuyển
        ├── ds_hal_esp_idf.c     # ESP-IDF v5/v6.0.2 (ESP32, S2, S3, C3, C6)
        ├── ds_hal_esp8266.c     # ESP8266 Arduino core / RTOS SDK (160/80 MHz)
        └── ds_hal_mock.c        # Bus giả lập 2 dây trong RAM + fault injection
```

### Ranh giới kiến trúc giữa `ds_proto` và `main/`

| Thuộc về `components/ds_proto/` | Thuộc về ứng dụng (`main/`) |
| :--- | :--- |
| Giao thức D-S, CRC, framing, adaptive rate, recovery | Chọn chân GPIO cho từng board |
| Quản lý trạng thái nội bộ theo từng handle (`ctx`) | Tạo task / ghim core (`xTaskCreatePinnedToCore`) |
| Single-exit `goto cleanup:` trả chân về `INPUT + PULL-UP` | Cung cấp / kiểm tra dữ liệu payload qua callback |
| Không `xTaskCreate*`, không GPIO cứng, không global chung giữa Tx/Rx | CLI Serial, log `printf`/`ESP_LOG`, benchmark |
| Không `printf`/`ESP_LOG`/`malloc` trong hot-path (`calloc`/`free` chỉ ở `init`/`deinit`) | Xử lý vòng đời & hiển thị thống kê |

---

## 2. Tham chiếu Public API

### 2.1. Hằng số, lỗi & thống kê — [ds_types.h](file:///c:/workspace/project_tf_protocol/components/ds_proto/include/ds_types.h)

- `DS_RATE_COUNT = 12U` (`RATE_ID` từ `0` đến `11`), `DS_BASE_RATE_ID = 0U`
- `DS_MAX_PAYLOAD_LEN = 64U` (`16 B` ở RATE `0..5`, `32 B` ở `6..8`, `64 B` ở `9..11`)
- `DS_MAX_DATA_BYTES = 68U` (`HDR0 + HDR1 + 64B + CRC16`), `DS_ACK_BYTES = 3U`
- Các mã lỗi `ds_err_t` thường gặp:
  - `DS_OK`: thành công.
  - `DS_ERR_ARG`, `DS_ERR_UNSAFE_PIN`, `DS_ERR_NO_MEM`: lỗi tham số / chân không an toàn / thiếu RAM khi `init`.
  - `DS_ERR_TIMEOUT_WAKE`: hết thời gian chờ xung Wake trong `RX_IDLE` (**bình thường** khi poll vòng lặp).
  - `DS_ERR_WAKE_DETECTED`: phát hiện xung Wake mới (`>= 80 µs`) khi đang đợi SOF (`A2`).
  - `DS_ERR_TIMEOUT_SOF`, `DS_ERR_TIMEOUT_BIT`, `DS_ERR_TIMEOUT_STOP`: timeout vật lý trong frame.
  - `DS_ERR_TIMEOUT_SESSION` (Rx > `2000 ms`), `DS_ERR_LINK_LOST` (Tx > `3000 ms`): mất kết nối.
  - `DS_ERR_DS_VIOLATION`, `DS_ERR_GLITCH_FLOOD`, `DS_ERR_BAD_LEN`, `DS_ERR_BAD_CRC`, `DS_ERR_BAD_ECHO`, `DS_ERR_DEADLINE_MISS`, `DS_ERR_MAX_RETRIES`.
- `ds_tx_stats_t`: `total_tx_frames`, `retransmissions`, `ack_timeouts`, `link_recoveries`, `global_crc32`.
- `ds_rx_stats_t`: `t_wake_us`, `t_data_start_us`, `t_end_us`, `rx_valid`, `rx_crc_err`, các bộ đếm lỗi PHY, `unique_packets_ok`, `frames_dup`, `frames_payload_err`, `trial_reverts`, `base_fallbacks`, `rate_hist[12]`, `valid_unique_payload_bytes`, `global_crc32`, `has_tx_stats`, `reported_tx_frames`, `reported_tx_crc32`, `session_id`, `pattern_id`, `expected_total_bytes`.

### 2.2. API phía phát (Tx) — [ds_tx.h](file:///c:/workspace/project_tf_protocol/components/ds_proto/include/ds_tx.h)

| Hàm / Macro | Chức năng |
| :--- | :--- |
| `DS_TX_CONFIG_DEFAULT(pd, ps)` | Macro khởi tạo `ds_tx_config_t` mặc định (auto adaptive, `max_rate_id = 11`, bật trace). |
| `ds_tx_init(const ds_tx_config_t *cfg, ds_tx_handle_t *out_handle)` | Cấp phát handle, kiểm tra chân an toàn và đưa `(D, S)` về `INPUT + PULL-UP`. |
| `ds_tx_deinit(ds_tx_handle_t handle)` | Giải phóng handle và trả chân về `INPUT + PULL-UP`. |
| `ds_tx_set_rate_cfg(handle, fixed_rate_mode, fixed_rate_id, max_rate_id)` | Đổi chế độ tốc độ / trần tốc độ giữa các phiên mà không cần init lại chân. |
| `ds_tx_send_buf(handle, session_id, buf, len, out_stats)` | Truyền 1 bộ đệm liên tiếp có sẵn trong RAM (`pattern_id` không cần callback). |
| `ds_tx_send_stream(handle, session_id, pattern_id, total_bytes, out_stats)` | Truyền luồng dữ liệu qua `fill_payload_cb(offset, dst, len, user_ctx)`. |
| `ds_tx_get_trace(handle)` | Trả con trỏ chỉ đọc tới `ds_trace_buf_t` nội bộ của handle Tx. |

### 2.3. API phía nhận (Rx) — [ds_rx.h](file:///c:/workspace/project_tf_protocol/components/ds_proto/include/ds_rx.h)

| Hàm / Macro | Chức năng |
| :--- | :--- |
| `DS_RX_CONFIG_DEFAULT(pd, ps)` | Macro khởi tạo `ds_rx_config_t` mặc định (auto adaptive, bật trace, callback `NULL`). |
| `ds_rx_init(const ds_rx_config_t *cfg, ds_rx_handle_t *out_handle)` | Cấp phát handle, gắn cấu hình Wake IRQ và đưa `(D, S)` về `INPUT + PULL-UP`. |
| `ds_rx_deinit(ds_rx_handle_t handle)` | Tắt IRQ, giải phóng handle và trả chân về `INPUT + PULL-UP`. |
| `ds_rx_receive_session(handle, wait_wake_ms, out_stats)` | Đợi Wake + `CTRL_SYNC` tối đa `wait_wake_ms`, nhận trọn 1 phiên (kể cả `CTRL_STATS`). |
| `on_session_start_cb(session_id, pattern_id, total_bytes, user_ctx)` | Gọi khi nhận `CTRL_SYNC` hợp lệ mở phiên mới (dùng để reset buffer / chọn pattern). |
| `on_payload_cb(offset, src, len, user_ctx)` | Gọi **đúng 1 lần** cho mỗi đoạn payload hợp lệ, duy nhất, đúng thứ tự; trả `false` sẽ tăng `frames_payload_err`. |
| `ds_rx_get_trace(handle)` | Trả con trỏ chỉ đọc tới `ds_trace_buf_t` nội bộ của handle Rx. |

### 2.4. API chẩn đoán — [ds_diag.h](file:///c:/workspace/project_tf_protocol/components/ds_proto/include/ds_diag.h)

- `ds_diag_err_name(err)` / `ds_diag_ev_name(ev)` / `ds_diag_tx_state_name(state)` / `ds_diag_rx_state_name(state)` — trả chuỗi tên tĩnh.
- `ds_diag_snapshot(buf, out, max_items)` — sao chép các bản ghi `ds_trace_event_t` (12 B/bản ghi, tối đa `DS_TRACE_CAPACITY = 256`) theo thứ tự cũ → mới.
- `ds_diag_format_event(e, dst, dst_size)` — format 1 sự kiện bằng `snprintf`.
- `ds_diag_format_trace(buf, dst, dst_size, max_events)` — format tối đa `max_events` (`0` = tất cả) vào buffer của caller.
- `ds_diag_format_tx_stats(st, dst, dst_size)` / `ds_diag_format_rx_stats(st, dst, dst_size)` — format thống kê vào buffer của caller.

---

## 3. Hướng dẫn implement & tích hợp (copy-paste ready)

### 3.0. Cách dùng nhanh kiểu `Wire.h` — [ds_proto.h](file:///c:/workspace/project_tf_protocol/components/ds_proto/include/ds_proto.h) *(khuyến nghị)*

Nếu không cần callback streaming hay cấu hình sâu, chỉ cần include `ds_proto.h` để gửi/nhận bằng **1 dòng lệnh** (handle tự khởi tạo lazy và tự chuyển vai trò Tx/Rx bán song công):

```c
/* Ngôn ngữ C (ESP-IDF) */
#include "ds_proto.h"

ds_link_t wire;
ds_begin(&wire, 18, 19);               /* D=GPIO18, S=GPIO19 */
ds_send_str(&wire, "Hello!");          /* Gửi 1 dòng */

char buf[128];
int n = ds_receive(&wire, buf, sizeof(buf) - 1U, 500U); /* >0 byte, 0 timeout, <0 lỗi */
ds_end(&wire);                         /* Trả chân về INPUT + PULL-UP */
```

```cpp
/* Ngôn ngữ C++ / Arduino (tương tự Wire.h) */
#include "ds_proto.h"

DSWire wire;
wire.begin(18, 19);
wire.send("Hello!");

char buf[128];
int n = wire.receive(buf, sizeof(buf) - 1, 500);
```

Xem ví dụ hoàn chỉnh tại [examples/basic_usage/main.c](file:///c:/workspace/project_tf_protocol/examples/basic_usage/main.c). *(Với dual-core, khai báo 2 biến `ds_link_t` riêng cho Tx và Rx vì facade không dùng biến toàn cục.)*

### 3.1. Thêm `ds_proto` vào dự án ESP-IDF

1. Sao chép thư mục `components/ds_proto/` vào thư mục `components/` của dự án.
2. Khai báo dependency trong `main/CMakeLists.txt` (chỉ cần `REQUIRES ds_proto` hoặc `PRIV_REQUIRES ds_proto`):

```cmake
idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES ds_proto
)
```

> Chỉ cần thêm `PRIV_INCLUDE_DIRS "../components/ds_proto/src" "../components/ds_proto/src/hal"` nếu file app của bạn gọi trực tiếp API nội bộ như trong `main/ds_tests.c` (xem [main/CMakeLists.txt](file:///c:/workspace/project_tf_protocol/main/CMakeLists.txt)).

### 3.2. Ví dụ Tx tối giản — gửi bộ đệm (`ds_tx_send_buf`)

```c
#include "ds_tx.h"
#include "ds_diag.h"

void send_example(void)
{
    ds_tx_handle_t tx = NULL;
    ds_tx_config_t cfg = DS_TX_CONFIG_DEFAULT(18, 19); /* D=GPIO18, S=GPIO19 */
    if (ds_tx_init(&cfg, &tx) != DS_OK) {
        return;
    }

    static const uint8_t payload[] = "Hello Data-Strobe!";
    ds_tx_stats_t st = {0};
    ds_err_t err = ds_tx_send_buf(tx, /*session_id=*/1U, payload, sizeof(payload) - 1U, &st);
    printf("Tx result: %s frames=%" PRIu32 " crc=0x%08" PRIX32 "\n",
           ds_diag_err_name(err), st.total_tx_frames, st.global_crc32);

    ds_tx_deinit(tx);
}
```

### 3.3. Ví dụ Tx dạng stream (`ds_tx_send_stream`)

Sử dụng khi payload lớn hoặc được sinh động để không tốn RAM chứa toàn bộ bản tin.

> **Quan trọng (C1 re-slice):** `fill_payload_cb` **bắt buộc** sinh dữ liệu theo **byte `offset` tuyệt đối**, tuyệt đối không dựa vào biến đếm gói (`pkt_idx`). Khi tốc độ tụt từ `64 B/frame` (`RATE 9..11`) về `16 B/frame` (`RATE 0`) để khôi phục, thư viện sẽ tự động cắt lại khung từ `offset` hiện tại; nếu callback dùng `pkt_idx` dữ liệu sẽ bị lệch.

```c
#include <string.h>
#include "ds_tx.h"

static void fill_from_offset(uint32_t offset, uint8_t *dst, size_t len, void *user_ctx)
{
    (void)user_ctx;
    for (size_t i = 0; i < len; i++) {
        dst[i] = (uint8_t)((offset + (uint32_t)i) & 0xFFU);
    }
}

ds_err_t send_4kb_stream(ds_tx_handle_t tx, uint8_t session_id, ds_tx_stats_t *st)
{
    ds_tx_config_t cfg = DS_TX_CONFIG_DEFAULT(18, 19);
    cfg.fill_payload_cb = fill_from_offset;
    (void)cfg; /* Gán fill_payload_cb lúc gọi ds_tx_init() */
    return ds_tx_send_stream(tx, session_id, /*pattern_id=*/2U, 4096U, st);
}
```

### 3.4. Ví dụ Rx tối giản & tính Goodput / Raw PDR

```c
#include "ds_rx.h"
#include "ds_diag.h"

static uint8_t s_rx_buf[4096];

static void on_start(uint8_t sid, uint8_t pat, uint32_t total, void *ctx)
{
    (void)sid; (void)pat; (void)total; (void)ctx;
    /* Reset state ứng dụng hoặc chọn pattern tương ứng */
}

static bool on_data(uint32_t offset, const uint8_t *src, size_t len, void *ctx)
{
    (void)ctx;
    if (offset + len > sizeof(s_rx_buf)) {
        return false;
    }
    memcpy(&s_rx_buf[offset], src, len);
    return true;
}

void rx_task_loop(void)
{
    ds_rx_handle_t rx = NULL;
    ds_rx_config_t cfg = DS_RX_CONFIG_DEFAULT(25, 26); /* D=GPIO25, S=GPIO26 */
    cfg.on_session_start_cb = on_start;
    cfg.on_payload_cb = on_data;
    if (ds_rx_init(&cfg, &rx) != DS_OK) {
        return;
    }

    for (;;) {
        ds_rx_stats_t st = {0};
        ds_err_t err = ds_rx_receive_session(rx, /*wait_wake_ms=*/500U, &st);
        if (err == DS_OK) {
            int64_t dt_eff = st.t_end_us - st.t_wake_us;
            int64_t dt_ss  = st.t_end_us - st.t_data_start_us;
            double goodput_eff_kbps = (dt_eff > 0)
                ? (double)(st.valid_unique_payload_bytes * 8000ULL) / (double)dt_eff : 0.0;
            double goodput_ss_kbps = (dt_ss > 0)
                ? (double)(st.valid_unique_payload_bytes * 8000ULL) / (double)dt_ss : 0.0;
            double raw_pdr_pct = (st.has_tx_stats && st.reported_tx_frames > 0U)
                ? (100.0 * (double)st.rx_valid / (double)st.reported_tx_frames) : 0.0;
            printf("RX OK: %.2f kbps eff / %.2f kbps ss, Raw PDR=%.2f%%, CRC32=0x%08" PRIX32 "\n",
                   goodput_eff_kbps, goodput_ss_kbps, raw_pdr_pct, st.global_crc32);
        } else if (err != DS_ERR_TIMEOUT_WAKE) {
            /* Lỗi thật cần log; DS_ERR_TIMEOUT_WAKE chỉ là hết 500ms chưa có Wake */
            printf("RX ERR: %s\n", ds_diag_err_name(err));
        }
    }
}
```

### 3.5. Chạy Dual-Core trên ESP32-WROOM-32

Thư viện hoàn toàn **không** có global state dùng chung giữa `ds_tx_handle_t` và `ds_rx_handle_t`, nên hai core có thể chạy song song mà không cần mutex ngoài:

```c
/* Core 0: Tx (D=GPIO18, S=GPIO19) | Core 1: Rx (D=GPIO25, S=GPIO26) */
xTaskCreatePinnedToCore(rx_task, "ds_rx", 6144, NULL, 10, NULL, 1);
xTaskCreatePinnedToCore(tx_task, "ds_tx", 8192, NULL,  8, NULL, 0);
```

### 3.6. Tích hợp cho ESP8266 (Arduino CLI)

Arduino CLI sao chép sketch sang thư mục tạm khi compile, nên dự án dùng script [sync_ds_proto.ps1](file:///c:/workspace/project_tf_protocol/tools/esp8266_partner/sync_ds_proto.ps1) để đồng bộ nguồn `components/ds_proto/` kèm `ds_hal_esp8266.c` (loại bỏ HAL IDF/Mock) vào `tools/esp8266_partner/src/`:

```powershell
# 1. Đồng bộ thư viện về sketch ESP8266
& 'c:\workspace\project_tf_protocol\tools\esp8266_partner\sync_ds_proto.ps1'

# 2. Biên dịch ở 160 MHz (bắt buộc xtal=160)
& 'C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe' `
    compile --fqbn esp8266:esp8266:nodemcuv2:xtal=160 tools/esp8266_partner
```

**Lưu ý riêng trên ESP8266:**
- `ds_hal_max_supported_rate()` tự động kẹp ở **`RATE 3` (`8 µs`)** ở `160 MHz` (và `RATE 2` ở `80 MHz`).
- **`GPIO 16`** bị chặn bởi `ds_hal_is_pin_safe()` (không có pull-up nội chuẩn / nằm ngoài bank `GPES/GPEC`). Dùng **`GPIO 4 (D2)` = `D`**, **`GPIO 5 (D1)` = `S`**.
- `ds_hal_time_us()` tự gọi `system_soft_wdt_feed()` ngoài critical section mỗi ~20 ms để tránh Soft WDT reset khi chờ phiên.

---

## 4. Hướng dẫn port sang nền tảng khác (`ds_hal.h`)

Để chạy `ds_proto` trên vi điều khiển khác (STM32, RP2040, Linux Mock, ...), chỉ cần tạo 1 file mới `components/ds_proto/src/hal/ds_hal_<mcu>.c` hiện thực các nhóm hàm khai báo trong [ds_hal.h](file:///c:/workspace/project_tf_protocol/components/ds_proto/src/hal/ds_hal.h) (không phải sửa bất kỳ file logic nào trong `src/`):

| Nhóm hàm HAL | Yêu cầu tối thiểu |
| :--- | :--- |
| **An toàn & khả năng MCU** | `ds_hal_is_pin_safe`, `ds_hal_validate_pins`, `ds_hal_cpu_freq_mhz`, `ds_hal_max_supported_rate`, `ds_hal_us_to_cycles`, `ds_hal_ns_to_cycles` |
| **Vòng đời port** | `ds_hal_port_init` (đưa về `INPUT + PULL-UP`, gắn Wake ISR nếu `with_wake_isr`), `ds_hal_port_deinit` (tắt ISR, trả `INPUT + PULL-UP`) |
| **Điều khiển bus 2 dây** | `ds_hal_bus_acquire_tx` (nạp `(1,1)` trước khi bật output), `ds_hal_bus_release`, `ds_hal_bus_set_opendrain`, `ds_hal_read_pair` (atomic bit0=D, bit1=S), `ds_hal_write_pair` (atomic w1ts/w1tc), `ds_hal_set_drive_if_changed` (no-op nếu MCU không hỗ trợ) |
| **Critical section** | `ds_hal_crit_enter` / `ds_hal_crit_exit` (lưu spinlock/IRQ state vào `p->platform_buf[]`, không `malloc`) |
| **Định thời & chu kỳ** | `ds_hal_get_cycles`, `ds_hal_wait_until`, `ds_hal_delay_us`, `ds_hal_sleep_ms`, `ds_hal_time_us`, `ds_hal_time_ms` |
| **Wake IRQ & CRC-32** | `ds_hal_wait_wake_irq` (ngủ đến khi có sườn xuống hoặc hết `timeout_ms`), `ds_hal_crc32_le` (dùng ROM nếu có hoặc fallback C thuần; vector `"123456789"` phải ra `0xCBF43926`) |

---

## 5. Lưu ý an toàn & pitfalls thường gặp

1. **An toàn điện**:
   - Chỉ nối chung **`GND`** giữa hai board; **không** nối chung `3V3`/`5V` khi cả hai cùng cắm USB.
   - **Không** nối trực tiếp board logic 5 V (như Arduino Uno) vào GPIO 3.3 V của ESP32/ESP8266.
   - Tránh chân strapping, flash, USB, UART0, input-only (trên ESP32-C3 board hiện tại không dùng `GPIO 5..10`). Chi tiết trong [safety_rule.md](file:///c:/workspace/project_tf_protocol/docs/safety_rule.md).
2. **Callback phải nhanh & không blocking**:
   - Không gọi `printf`, `ESP_LOG`, hoặc I/O chậm trong `fill_payload_cb` / `on_payload_cb` vì dễ làm Rx trễ mốc `T_rx_ack_deadline = 400 µs`.
3. **Xử lý `ds_err_t` đúng cách**:
   - Trong vòng lặp `ds_rx_receive_session()`, `DS_ERR_TIMEOUT_WAKE` là kết quả bình thường khi chưa có bên gửi — không tính là lỗi.
4. **Hàng đợi & tài nguyên**:
   - Nếu chạy `ds_tests_run_all()` (có thay đổi giả lập tần số CPU 240/160/80 MHz), đảm bảo gọi lại `ds_config_init(ds_hal_cpu_freq_mhz())` trước khi truyền thật (đã được xử lý tự động ở cuối `main/ds_tests.c`).
   - Không dùng `while (!Serial);` không có timeout trong firmware headless.
