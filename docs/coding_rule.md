# Quy chuẩn Lập trình & Kiến trúc Thư viện DSAd (`coding_rule.md`)

Tài liệu quy định kiến trúc đóng gói thư viện, ranh giới trách nhiệm giữa **Thư viện giao thức (`ds_proto`)** và **Firmware ứng dụng (`main`)**, chiến lược tương thích đa nền tảng ESP (ESP32 mọi revision, ESP32-S2/S3/C3/C6, ESP8266), cùng các quy chuẩn viết code C đơn giản, dễ đọc, dễ kiểm soát và an toàn phần cứng.

Tài liệu liên quan:
- Yêu cầu bài toán: [yêu cầu.md](file:///c:/workspace/project_tf_protocol/yêu%20cầu.md)
- Thiết kế giao thức tổng thể: [protocol_design.md](file:///c:/workspace/project_tf_protocol/docs/protocol_design.md)
- Đặc tả 8 module kỹ thuật: [protocol_spec_modules.md](file:///c:/workspace/project_tf_protocol/docs/protocol_spec_modules.md)
- Quy tắc an toàn phần cứng & điện: [safety_rule.md](file:///c:/workspace/project_tf_protocol/docs/safety_rule.md)
- Cơ chế phục hồi lỗi: [recovery_spec.md](file:///c:/workspace/project_tf_protocol/docs/recovery_spec.md)

---

## 1. Triết lý thiết kế & Kiến trúc dạng Thư viện (Driver-Style)

- Giao thức được đóng gói thành một **component/thư viện độc lập (`components/ds_proto/`)** theo đúng mô hình các thư viện driver truyền thống của ESP-IDF (`driver/uart.h`, `driver/i2c_master.h`, `driver/spi_master.h`).
- Firmware ứng dụng (`main/`) chỉ nhận input từ người dùng, khởi tạo cấu hình, quản lý Task/Core và gọi Public API của thư viện.

### Cây thư mục chuẩn đề xuất
```text
project_tf_protocol/
├── CMakeLists.txt
├── docs/                          # Toàn bộ tài liệu đặc tả & quy chuẩn
├── components/
│   └── ds_proto/                  # THƯ VIỆN GIAO THỨC (tái sử dụng độc lập)
│       ├── CMakeLists.txt
│       ├── include/               # CHỈ chứa Public API (ẩn chi tiết nội bộ)
│       │   ├── ds_types.h         # ds_err_t, ds_rate_profile_t, stats, config
│       │   ├── ds_tx.h            # Public API phía phát (ds_tx_handle_t)
│       │   ├── ds_rx.h            # Public API phía thu (ds_rx_handle_t)
│       │   └── ds_diag.h          # API dump trace & báo cáo thống kê (tùy chọn)
│       └── src/                   # Mã nguồn nội bộ (không expose ra app)
│           ├── ds_config_priv.h   # Bảng tốc độ, hằng số timing/timeout, assert
│           ├── ds_crc.h / .c      # Pure logic: CRC-16, CRC-8, CRC-32
│           ├── ds_frame.h / .c    # Pure logic: Pack/Unpack HDR0/HDR1/ACK, CH_QUALITY
│           ├── ds_adapt.h / .c    # Pure logic: Hysteresis thích nghi RATE_ID
│           ├── ds_phy.h / .c      # Data-Strobe encode/decode, voting, IDLE_QUALIFY
│           ├── ds_tx.c            # State Machine Tx (gắn theo ds_tx_handle_t)
│           ├── ds_rx.c            # State Machine Rx (gắn theo ds_rx_handle_t)
│           ├── ds_diag.c          # Ring trace buffer gắn theo từng handle
│           └── hal/               # CÔ LẬP 100% mã phụ thuộc phần cứng / SDK
│               ├── ds_hal.h       # Hợp đồng HAL chung (không lộ soc/*.h)
│               ├── ds_hal_esp32x.c    # ESP32 (mọi rev), S2, S3 (ESP-IDF v4/v5)
│               ├── ds_hal_riscv.c     # ESP32-C3, C6 (RISC-V, nếu tách riêng)
│               ├── ds_hal_esp8266.c   # ESP8266 (RTOS SDK / NonOS)
│               └── ds_hal_mock.c      # Mock bus trong RAM cho unit test PC/Stage 0
└── main/                          # FIRMWARE ỨNG DỤNG (chứa logic đề bài)
    ├── CMakeLists.txt
    ├── main.c                     # CLI input, chọn GPIO, tạo/pin Task Core 0 & Core 1
    └── bench_pattern.c            # Deterministic payload generator & báo cáo đo
```

---

## 2. Ranh giới trách nhiệm: Thư viện (`ds_proto`) vs. Firmware (`main`)

| Khía cạnh | Thư viện `components/ds_proto/` | Firmware `main/` |
| :--- | :--- | :--- |
| **Quản lý Task / Core** | **CẤM** gọi `xTaskCreate*`, không giả định đang chạy 1 nhân hay 2 nhân, 1 bo hay 2 bo | **Chịu trách nhiệm 100%**: tạo `Tx Task` (Core 0), `Rx Task` (Core 1), đặt độ ưu tiên & stack |
| **Chọn chân GPIO** | Nhận `pin_d`, `pin_s` qua struct config; kiểm tra hợp lệ bằng `ds_hal_validate_pins()` | Quyết định số chân theo sơ đồ nối dây của từng bo |
| **Trạng thái toàn cục** | **CẤM** biến global/static chia sẻ giữa Tx & Rx — mọi state nằm trong **`ds_tx_handle_t`** / **`ds_rx_handle_t`** | Giữ handle của Tx và Rx tách biệt (không đọc chéo buffer dữ liệu giữa 2 nhân) |
| **Input / Output người dùng** | **CẤM** đọc UART/CLI, **CẤM** gọi `ESP_LOG*` / `printf` trong hot-path | Nhận lệnh CLI (kích thước, pattern, fixed/auto rate, độ dài dây), gọi API và in báo cáo |
| **Dữ liệu ứng dụng** | Truyền/nhận mảng byte nhị phân bất kỳ hoặc qua callback `read_cb` / `write_cb` | Cung cấp dữ liệu test (`PRBS`, `0x00`, `0xFF`, `0xAA/0x55`, kích thước lẻ) và kiểm tra `CRC-32` |
| **Đo đạc hiệu năng** | Ghi nhận thụ động các mốc (`t_wake_us`, `t_data_start_us`, `t_end_us`) và bộ đếm vào `rx_stats` gắn theo handle | Tính toán, định dạng và xuất báo cáo Goodput / Raw PDR / Histogram ra UART sau khi phiên kết thúc |

---

## 3. Quy tắc tương thích đa nền tảng ESP

### 3.1. Nguyên tắc cô lập HAL tuyệt đối
- Các file core (`ds_crc.c`, `ds_frame.c`, `ds_adapt.c`, `ds_phy.c`, `ds_tx.c`, `ds_rx.c`, `ds_diag.c`) **TUYỆT ĐỐI KHÔNG** `#include`:
  - `soc/*.h`, `hal/gpio_ll.h`, `driver/gpio.h`
  - `freertos/*.h`
  - `esp_timer.h`, `esp_rom_crc.h`, `xtensa/*.h`
- Mọi thao tác thanh ghi GPIO, đếm chu kỳ CPU, thời gian micro-giây, critical section, ngủ ngắn và ISR đều đi qua giao diện duy nhất **`src/hal/ds_hal.h`**.

### 3.2. Bảng ánh xạ HAL cho các họ nền tảng ESP

| Nền tảng | Thanh ghi GPIO Atomic | Bộ đếm chu kỳ (`CCOUNT`) | Thuộc tính RAM nóng | Drive Strength | Lưu ý riêng |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **ESP32 (rev0/1/3), S2, S3** *(Xtensa, IDF v4/v5)* | `GPIO.out_w1ts` / `out_w1tc` / `enable_w1ts` / `enable_w1tc` / `in` *(dùng `gpio_ll_*` nếu muốn 1 file cho cả IDF v4 & v5)* | `esp_cpu_get_cycle_count()` *(fallback `cpu_hal_get_cycle_count()` ở IDF v4)* | `IRAM_ATTR` | `gpio_set_drive_capability()` | Chọn chân cùng bank `0..31`; lưu ý rev0/1/3 không đổi logic giao thức, chỉ chú ý bug cũ không liên quan chân sạch `16..27` |
| **ESP32-C3, C6** *(RISC-V, 1 nhân)* | `GPIO.out_w1ts.val` / `gpio_ll_*` | `esp_cpu_get_cycle_count()` (`mcycle`) | `IRAM_ATTR` | `gpio_set_drive_capability()` | Chỉ 1 nhân → chạy loopback hợp tác hoặc 2 bo rời (tránh `GPIO 18, 19` USB trên C3) |
| **ESP8266** *(RTOS SDK / NonOS, 80/160 MHz)* | `GPIO_REG_WRITE(GPIO_OUT_W1TS_ADDRESS, m)` / `GPIO_ENABLE_W1TS_ADDRESS` / `GPIO_INPUT_GET` | `xthal_get_ccount()` | `ICACHE_RAM_ATTR` | **No-op** (cố định ~12 mA) | Tránh `GPIO 16` (miền RTC); tự hạ trần `RATE_ID` theo xung CPU (`ds_hal_max_rate_id()`) |
| **PC / Host Mock** *(Unit test Stage 0)* | Mảng biến mô phỏng dây `D, S` trong RAM | Bộ đếm giả lập | Trống (`/* empty */`) | No-op | Chạy test thuần logic & state machine không cần bo mạch |

### 3.3. Quy tắc viết code di động (Portability Rules)
1. **Không giả định cứng `240 MHz` trong core**: `ds_hal.h` cung cấp `ds_hal_cpu_freq_mhz()` và `ds_hal_us_to_cycles(us)` (tính sẵn bảng `ds_rate_cycles_t` khi gọi `init()`). Trên ESP8266 (80/160 MHz), `ds_hal_max_supported_rate()` tự động giới hạn `RATE_ID` cao nhất có `win_step_cycles` khả thi.
2. **Macro di động chuẩn hóa trong `ds_hal.h`**:
   - `DS_IRAM_ATTR`: map sang `IRAM_ATTR` (ESP32x), `ICACHE_RAM_ATTR` (ESP8266), hoặc rỗng (Host).
   - `DS_ALWAYS_INLINE`: `static inline __attribute__((always_inline))`.
   - `DS_HAS_ROM_CRC32`: nếu có ROM helper (`esp_rom_crc32_le`) thì dùng; nếu không (ESP8266 / Host) fallback sang vòng tính C thuần (cùng đa thức IEEE `0xEDB88320`).
3. **Kiểm tra chân GPIO an toàn tại Runtime theo từng target**:
   - Bên cạnh `_Static_assert` ở `main.c`, thư viện gọi **`ds_hal_validate_pins(pin_d, pin_s)`** trong `init()` để chặn chân input-only, chân Flash nội, chân USB-UART/native USB, hoặc `GPIO 16` (ESP8266).
4. **Hỗ trợ cả ESP-IDF v4.x và v5.x**:
   - Dùng `CMakeLists.txt` khai báo `PRIV_REQUIRES driver esp_timer` có điều kiện phiên bản (`IDF_VERSION_MAJOR`) thay vì hardcode header riêng của IDF v5.
   - Đọc/ghi chu kỳ CPU qua wrapper `ds_hal_get_cycles()` (bên trong chọn `esp_cpu_get_cycle_count()` cho IDF v5+, `xthal_get_ccount()` cho IDF v4/ESP8266).

---

## 4. Quy chuẩn cấu trúc & Phong cách Code C (Đơn giản, Dễ đọc, Dễ kiểm soát)

- **Chuẩn ngôn ngữ**: C11 (`gnu11`), biên dịch sạch 0 warning với `-Wall -Wextra -Werror=implicit-function-declaration -Werror=return-type`.
- **Kiểu dữ liệu tường minh**: luôn dùng `uint8_t`, `uint16_t`, `uint32_t`, `int64_t`, `size_t`, `bool`; cấm dùng `int`/`long` mơ hồ cho trường khung truyền, bộ đếm chu kỳ hoặc bitmask thanh ghi.
- **Quy ước đặt tên**:
  - Hàm public: `ds_tx_<verb>()`, `ds_rx_<verb>()`, `ds_diag_<verb>()` (vd. `ds_tx_init()`, `ds_rx_receive()`).
  - Hàm nội bộ module: `ds_<mod>_<verb>()` (vd. `ds_frame_pack_data()`, `ds_phy_recv_raw()`).
  - Hàm/biến `static` trong 1 file: tiền tố `s_` cho biến tĩnh (vd. `s_crc16_lut`).
  - Kiểu dữ liệu: hậu tố `_t` (`ds_tx_config_t`, `ds_err_t`).
  - Hằng số & macro: `DS_<UPPER_SNAKE_CASE>`.
- **Giữ code đơn giản & dễ kiểm tra**:
  - Mỗi hàm làm **1 việc rõ ràng**, khuyến nghị **≤ 50–60 dòng**; độ lồng `if`/`for`/`while` tối đa **3 cấp** (dùng early return hoặc tách hàm helper tĩnh).
  - **Cấm** macro ẩn luồng điều khiển (`return`, `goto`, `break` bên trong macro).
  - **Header tự đủ**: mọi `.h` đều có `#pragma once` (hoặc include guard), tự `#include` đủ header nó cần, và bọc `#ifdef __cplusplus extern "C" { #endif` để dùng được từ cả `.c` lẫn `.cpp`/Arduino.
  - Mọi hàm public đều có comment ngắn gọn (vai trò, tham số, giá trị trả về `ds_err_t`).
- **Tách Pure Logic khỏi IO**:
  - `ds_crc`, `ds_frame`, `ds_adapt` là **Pure Logic** — không chạm phần cứng, không giữ global mutable state → dễ đọc, dễ chứng minh đúng, dễ chạy unit test.

---

## 5. Quản lý Bộ nhớ & Hiệu năng Nhúng (Zero-Churn)

- **Không cấp phát động (`malloc`/`free`) trong vòng lặp truyền/nhận**: chỉ cấp phát 1 lần trong `init()` (hoặc ưu tiên hỗ trợ buffer cấp phát tĩnh `ds_tx_init_static()` / `ds_rx_init_static()` để tương thích tốt nhất với ESP8266 ít heap).
- **Tránh phình stack Task**: mảng tạm trên stack của mọi hàm trong thư viện nên `≤ 128 B`; các buffer lớn (trace ring buffer, LUT CRC) đặt trong handle hoặc `static const` (`RODATA`/`DRAM`).
- **Tiết kiệm IRAM** (đặc biệt trên ESP8266 và ESP32 rev0/1): **chỉ** gắn `DS_IRAM_ATTR` cho các hàm hot-path thực sự (`ds_hal_*` inline, `ds_phy_send_raw`, `ds_phy_recv_raw`, `ds_crc16_ccitt`, `ds_crc8_autosar`, `ds_diag_log`). Các hàm khởi tạo, `ds_bench_print_report`, `ds_diag_dump_uart` để ở Flash bình thường.
- **Không dùng `float`/`double`** trong thư viện: toàn bộ chu kỳ `CCOUNT` và tỉ lệ `ERR_RATIO_PCT` dùng số nguyên (`uint32_t`).

---

## 6. Xử lý Lỗi, An toàn Phần cứng & Quy tắc Debug

- **Luôn kiểm tra và truyền trả `ds_err_t`**: cấm bỏ qua giá trị trả về của hàm `init`, `send`, `recv`, `validate_pins`.
- **Single-Exit `goto cleanup;` bắt buộc**: mọi hàm có gọi `ds_hal_bus_acquire_tx()` hoặc `ds_hal_crit_enter()` bắt buộc có đúng **1 nhãn `cleanup:`** ở cuối hàm để luôn trả chân về `INPUT + PULL-UP` và nhả critical section trên mọi nhánh thoát (tuân thủ [safety_rule.md](file:///c:/workspace/project_tf_protocol/docs/safety_rule.md)).
- **Mọi vòng lặp `while` chờ tín hiệu phần cứng đều phải có timeout hữu hạn**:
  - So sánh chu kỳ 32-bit bắt buộc dùng hiệu có dấu: `(int32_t)(ds_hal_get_cycles() - target) < 0` (chống lỗi tràn 32-bit `CCOUNT`).
- **Không log UART trong hot-path**: cấm `ESP_LOG*` / `printf` trong `ds_phy`, `ds_hal`, vòng lặp `ds_tx` / `ds_rx`. Mọi sự kiện debug ghi vào `ds_diag_log()` (`< 100 ns` trong RAM) và do `main.c` gọi `ds_diag_dump_uart()` sau khi phiên kết thúc hoặc timeout.
- **Không tự tạo Task / Không chặn vĩnh viễn không nhường CPU**: các khoảng chờ dài (`65 ms`, `100 ms`, `RX_IDLE`) dùng `ds_hal_delay_ms()` / `ds_hal_wait_wake_irq()` để nhường CPU cho Idle Task (không kích hoạt TWDT).

---

## 7. Khung Public API chuẩn (Tham khảo `driver/uart.h`, `driver/i2c_master.h`)

```c
/* components/ds_proto/include/ds_tx.h */
typedef struct ds_tx_ctx_s *ds_tx_handle_t;

typedef struct {
    int      pin_d;            // Chân Data (bắt buộc truyền từ main.c)
    int      pin_s;            // Chân Strobe (bắt buộc truyền từ main.c)
    uint8_t  fixed_rate_mode;  // 0 = auto adaptive, 1 = khóa cứng fixed_rate_id
    uint8_t  fixed_rate_id;    // 0..11
    bool     enable_trace;     // Bật ghi In-RAM ring buffer debug
    // Callback lấy dữ liệu theo byte offset (NULL nếu dùng ds_tx_send_buf())
    void   (*fill_payload_cb)(uint32_t offset, uint8_t *dst, size_t len, void *user_ctx);
    void    *user_ctx;
} ds_tx_config_t;

#define DS_TX_CONFIG_DEFAULT(pd, ps) { \
    .pin_d = (pd), .pin_s = (ps), \
    .fixed_rate_mode = 0, .fixed_rate_id = 0, \
    .enable_trace = true, .fill_payload_cb = NULL, .user_ctx = NULL \
}

ds_err_t ds_tx_init(const ds_tx_config_t *cfg, ds_tx_handle_t *out_handle);
ds_err_t ds_tx_deinit(ds_tx_handle_t handle);
ds_err_t ds_tx_send_stream(ds_tx_handle_t handle, uint8_t session_id,
                           uint8_t pattern_id, uint32_t total_bytes,
                           ds_tx_stats_t *out_stats);
ds_err_t ds_tx_send_buf(ds_tx_handle_t handle, uint8_t session_id,
                        const uint8_t *buf, size_t len, ds_tx_stats_t *out_stats);
```

```c
/* components/ds_proto/include/ds_rx.h */
typedef struct ds_rx_ctx_s *ds_rx_handle_t;

typedef struct {
    int      pin_d;
    int      pin_s;
    uint8_t  fixed_rate_mode;
    uint8_t  fixed_rate_id;
    bool     enable_trace;
    // Callback xử lý/xác minh dữ liệu theo byte offset khi nhận được gói mới
    bool   (*on_payload_cb)(uint32_t offset, const uint8_t *src, size_t len, void *user_ctx);
    void    *user_ctx;
} ds_rx_config_t;

#define DS_RX_CONFIG_DEFAULT(pd, ps) { \
    .pin_d = (pd), .pin_s = (ps), \
    .fixed_rate_mode = 0, .fixed_rate_id = 0, \
    .enable_trace = true, .on_payload_cb = NULL, .user_ctx = NULL \
}

ds_err_t ds_rx_init(const ds_rx_config_t *cfg, ds_rx_handle_t *out_handle);
ds_err_t ds_rx_deinit(ds_rx_handle_t handle);
ds_err_t ds_rx_receive_session(ds_rx_handle_t handle, uint32_t wait_wake_ms,
                               ds_rx_stats_t *out_stats);
```

### Ví dụ cách `main.c` dùng thư viện (rõ ranh giới Core 0 / Core 1)
```c
static void tx_task(void *arg) {
    ds_tx_handle_t tx = (ds_tx_handle_t)arg;
    // Nhận lệnh từ CLI queue ở main.c -> gọi ds_tx_send_stream(...)
}

static void rx_task(void *arg) {
    ds_rx_handle_t rx = (ds_rx_handle_t)arg;
    while (1) {
        ds_rx_stats_t st;
        ds_err_t err = ds_rx_receive_session(rx, 5000, &st);
        if (err == DS_OK) { /* main.c tự in báo cáo Goodput / Raw PDR ra UART */ }
    }
}

void app_main(void) {
    ds_tx_config_t tx_cfg = DS_TX_CONFIG_DEFAULT(18, 19);
    ds_rx_config_t rx_cfg = DS_RX_CONFIG_DEFAULT(25, 26);
    ds_tx_handle_t tx;
    ds_rx_handle_t rx;
    ESP_ERROR_CHECK(ds_tx_init(&tx_cfg, &tx) == DS_OK ? ESP_OK : ESP_FAIL);
    ESP_ERROR_CHECK(ds_rx_init(&rx_cfg, &rx) == DS_OK ? ESP_OK : ESP_FAIL);
    xTaskCreatePinnedToCore(rx_task, "ds_rx", 4096, rx, 10, NULL, 1); // Core 1
    xTaskCreatePinnedToCore(tx_task, "ds_tx", 4096, tx, 10, NULL, 0); // Core 0
}
```

---

## 8. Checklist Rà soát Code (Code Review Gate)

Kiểm tra trước khi chuyển sang module hoặc stage tiếp theo:

- [ ] **Compile sạch 0 warning** với `-Wall -Wextra`.
- [ ] **Không rò rỉ header phần cứng**: không file nào ngoài `components/ds_proto/src/hal/` `#include` `soc/*`, `driver/*`, `freertos/*`, `esp_timer.h`.
- [ ] **Đúng ranh giới thư viện**: không có `xTaskCreate*`, CLI, `ESP_LOG*`/`printf`, hay gán cứng số chân GPIO trong `components/ds_proto/`.
- [ ] **Không có global mutable state** dùng chung giữa `ds_tx` và `ds_rx` (an toàn chạy đa nhân lẫn 2 bo rời).
- [ ] **Single-exit `goto cleanup;`**: mọi đường thoát sau `ds_hal_bus_acquire_tx()` đều gọi `ds_hal_bus_release()`.
- [ ] **Zero heap churn & an toàn stack**: 0 `malloc`/`free` trong hot-path, mảng cục bộ `<= 128 B`.
- [ ] **Timeout đầy đủ**: mọi `while` chờ dây đều có timeout và xử lý tràn 32-bit `CCOUNT` bằng phép trừ signed.
- [ ] **Định thời di động**: không hardcode `240 MHz` trong core; mọi phép đổi `µs ↔ cycles` đi qua `ds_hal`.
- [ ] **Đúng quy ước đặt tên & header tự đủ** (có include guard + `extern "C"`).
- [ ] **Pass kiểm chứng tự động**: `ds_config_verify_invariants()` và các unit test Stage 0 (`ds_crc`, `ds_frame`, `ds_adapt`, `ds_bench`).
