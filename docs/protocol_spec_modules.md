# Đặc tả Module Kỹ thuật DSAd — Thư viện `components/ds_proto/` (ESP-IDF)

Tài liệu phân rã [protocol_design.md](file:///c:/workspace/project_tf_protocol/docs/protocol_design.md) thành **8 module độc lập** theo kiến trúc thư viện driver chuẩn trong [coding_rule.md](file:///c:/workspace/project_tf_protocol/docs/coding_rule.md), kèm API contract, cấu trúc dữ liệu, bất biến an toàn (invariants), checklist bring-up 5 giai đoạn và bảng debug nhanh. Đã đồng bộ **`A1–A4, B1, B2, B4, B5, C1, C4, D`** từ [design_review.md](file:///c:/workspace/project_tf_protocol/docs/design_review.md). *(Các mục `B3, C2, C3` hoãn sau thực nghiệm Stage 2.)*

Tài liệu tham chiếu:
- Thiết kế tổng thể: [protocol_design.md](file:///c:/workspace/project_tf_protocol/docs/protocol_design.md)
- Quy chuẩn lập trình & kiến trúc thư viện: [coding_rule.md](file:///c:/workspace/project_tf_protocol/docs/coding_rule.md)
- Quy tắc an toàn điện & GPIO: [safety_rule.md](file:///c:/workspace/project_tf_protocol/docs/safety_rule.md)
- Phương pháp đo Goodput & PDR: [co_che_do_luong.md](file:///c:/workspace/project_tf_protocol/docs/co_che_do_luong.md)
- Đặc tả phục hồi & edge cases: [recovery_spec.md](file:///c:/workspace/project_tf_protocol/docs/recovery_spec.md)
- Kế hoạch kiểm thử & hành vi kỳ vọng: [test_plan.md](file:///c:/workspace/project_tf_protocol/docs/test_plan.md)
- Nhật ký rà soát: [design_review.md](file:///c:/workspace/project_tf_protocol/docs/design_review.md)

---

## 1. Kiến trúc phân lớp & Cấu trúc thư mục Thư viện

```text
project_tf_protocol/
├── CMakeLists.txt
├── docs/                          # Toàn bộ tài liệu đặc tả & quy chuẩn
├── components/
│   └── ds_proto/                  # THƯ VIỆN GIAO THỨC (độc lập với Task/Core/CLI)
│       ├── CMakeLists.txt
│       ├── include/               # CHỈ chứa Public API
│       │   ├── ds_types.h         # [M1a] ds_err_t, ds_tx_stats_t, ds_rx_stats_t, config chung
│       │   ├── ds_tx.h            # [M7a] Public API phía phát (ds_tx_handle_t)
│       │   ├── ds_rx.h            # [M7b] Public API phía thu (ds_rx_handle_t)
│       │   └── ds_diag.h          # [M8]  In-RAM circular trace buffer & dump UART
│       └── src/                   # Nội bộ thư viện (không expose ra app)
│           ├── ds_config_priv.h   # [M1b] Bảng DS_RATE_TABLE[12], hằng số timing/timeout, assert
│           ├── ds_crc.h / .c      # [M2]  Pure logic: CRC-16, CRC-8, CRC-32 (+ C fallback)
│           ├── ds_frame.h / .c    # [M5]  Pure logic: Pack/Unpack HDR0/HDR1/ACK, CH_QUALITY
│           ├── ds_adapt.h / .c    # [M6]  Pure logic: Hysteresis thích nghi RATE_ID
│           ├── ds_phy.h / .c      # [M4]  Data-Strobe (Tx A1, Rx Wake A2, IDLE_QUALIFY, Voting A3)
│           ├── ds_tx.c            # [M7a] Tx State Machine (gắn theo ds_tx_handle_t)
│           ├── ds_rx.c            # [M7b] Rx State Machine (gắn theo ds_rx_handle_t)
│           ├── ds_diag.c          # [M8]  Ring trace buffer gắn theo từng handle
│           └── hal/               # [M3]  CÔ LẬP 100% mã phụ thuộc phần cứng / SDK
│               ├── ds_hal.h
│               ├── ds_hal_esp32x.c    # ESP32 (mọi rev), S2, S3 (ESP-IDF v4/v5)
│               ├── ds_hal_riscv.c     # ESP32-C3, C6 (RISC-V)
│               ├── ds_hal_esp8266.c   # ESP8266 (RTOS SDK / NonOS)
│               └── ds_hal_mock.c      # Mock bus trong RAM cho unit test PC/Stage 0
└── main/                          # FIRMWARE ỨNG DỤNG (chứa logic đề bài)
    ├── CMakeLists.txt
    ├── main.c                     # CLI input, chọn chân GPIO, pin Tx Core 0 / Rx Core 1
    └── bench_pattern.c            # Deterministic payload generator theo offset & in báo cáo
```

### Quy tắc ranh giới bắt buộc
- **`ds_tx.c` và `ds_rx.c` tuyệt đối KHÔNG include lẫn nhau**, không giữ biến global/static mutable dùng chung; mọi trạng thái nằm trong `ds_tx_handle_t` và `ds_rx_handle_t`.
- **Thư viện không gọi `xTaskCreate*`**, không gán cứng chân GPIO (nhận `pin_d`, `pin_s` qua struct config), không đọc CLI hay gọi `ESP_LOG*`/`printf` trong hot-path.
- **Không file nào ngoài `components/ds_proto/src/hal/`** được `#include` `soc/*.h`, `driver/gpio.h`, `freertos/*.h`, `esp_timer.h` hay thanh ghi phần cứng.
- **Tất cả hàm hot-path (`ds_hal_*`, `ds_phy_*`, `ds_crc16*`, `ds_crc8*`, `ds_diag_log`)** gắn **`DS_IRAM_ATTR`**.

```mermaid
flowchart TB
    MAIN["main.c (CLI / Pinning Core 0 & Core 1 / GPIO)"] --> BENCH["bench_pattern.c (PRNG / Report)"]
    MAIN --> TX["ds_tx.h / ds_tx.c (ds_tx_handle_t)"]
    MAIN --> RX["ds_rx.h / ds_rx.c (ds_rx_handle_t)"]
    MAIN --> DIAG["ds_diag.h / .c (Trace Dump)"]
    TX --> ADAPT["ds_adapt (Hysteresis)"]
    TX --> FRAME["ds_frame (Pack / Unpack)"]
    RX --> FRAME
    TX --> PHY["ds_phy (Data-Strobe + Voting)"]
    RX --> PHY
    TX --> DIAG
    RX --> DIAG
    FRAME --> CRC["ds_crc (CRC-16 / 8 / 32)"]
    PHY --> HAL["hal/ds_hal.h (ESP32x / RISC-V / ESP8266 / Mock)"]
    HAL --> CFG["ds_config_priv.h + include/ds_types.h"]
    PHY --> CFG
    FRAME --> CFG
    ADAPT --> CFG
```

---

## 2. Đặc tả chi tiết 8 Module

### Module 1: `include/ds_types.h` & `src/ds_config_priv.h` — Kiểu chung, Bảng Tốc độ & Kiểm chứng (`B2, B4, B5, C1`)

#### 1.1. Ánh xạ chân GPIO (đặt ở `main.c`, kiểm tra trong thư viện)
- Trong **`main.c`** (ví dụ cho ESP32-WROOM-32):
  ```c
  #define APP_TX_PIN_D  18
  #define APP_TX_PIN_S  19
  #define APP_RX_PIN_D  25
  #define APP_RX_PIN_S  26
  ```
- Trong thư viện (`ds_tx_init()` / `ds_rx_init()`): gọi **`ds_hal_validate_pins(cfg->pin_d, cfg->pin_s)`** để kiểm tra an toàn runtime theo từng target (chặn chân input-only, chân Flash nội, strapping nguy hiểm, USB-UART/native USB, chân trùng nhau, hoặc `GPIO 16` trên ESP8266).

#### 1.2. Struct cấu hình tốc độ tính sẵn chu kỳ (di động theo `ds_hal_cpu_freq_mhz()`)
```c
#define DS_RATE_COUNT       12U
#define DS_BASE_RATE_ID     0U
#define DS_MAX_PAYLOAD_LEN  64U
#define DS_MAX_DATA_BYTES   (2U + DS_MAX_PAYLOAD_LEN + 2U) // HDR0 + HDR1 + PAYLOAD(<=64) + CRC16 = 68B
#define DS_ACK_BYTES        3U                             // ACTRL + CH_QUALITY + CRC8 = 3B

typedef struct {
    uint32_t hold_us_x100;      // T_hold * 100 (µs) để tính chu kỳ không dùng float
    uint32_t hold_cycles;       // Giá trị tính khi init(): ds_hal_us_x100_to_cycles()
    uint32_t win_start_cycles;  // 20% * hold_cycles (né T_rise / ringing)
    uint32_t win_step_cycles;   // (55% * hold_cycles) / (vote_n - 1) -> kết thúc <= 75%
    uint8_t  vote_n;            // 9, 7, 5, 3
    uint8_t  vote_thresh;       // 5, 4, 3, 2 (ngưỡng majority > N/2)
    uint8_t  drive_low;         // 1 = yếu (5mA, dây dài), 0 = chuẩn (20mA, dây ngắn)
    uint8_t  max_payload;       // 16B (RATE 0..5), 32B (RATE 6..8), 64B (RATE 9..11)
} ds_rate_profile_t;
```

Bảng giá trị **tham chiếu tại `240 MHz` (ESP32-WROOM-32)**; khi chạy trên nền tảng khác xung CPU (vd. ESP8266 80/160 MHz), tầng HAL tự tính lại `cycles` từ `hold_us_x100` và `ds_hal_cpu_freq_mhz()`, đồng thời giới hạn trần tốc độ qua `ds_hal_max_supported_rate()`:

| `RATE_ID` | `hold_cycles` *(240 MHz)* | `win_start_cycles` | `win_step_cycles` | `vote_n` (`thresh`) | `drive_low` | `max_payload` | Mốc lấy mẫu cuối |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **0 (Base)** | 9600 | 1920 | 660 | 9 (5) | 1 | **16** | 7200 (`75.0%`) |
| **1** | 4800 | 960 | 330 | 9 (5) | 1 | **16** | 3600 (`75.0%`) |
| **2** | 3000 | 600 | 206 | 9 (5) | 1 | **16** | 2248 (`74.9%`) |
| **3** | 1920 | 384 | 132 | 9 (5) | 1 | **16** | 1440 (`75.0%`) |
| **4** | 1200 | 240 | 82 | 9 (5) | 1 | **16** | 896 (`74.7%`) |
| **5** | 800 | 160 | 55 | 9 (5) | 1 | **16** | 600 (`75.0%`) |
| **6** | 600 | 120 | 41 | 9 (5) | 0 | **32** | 448 (`74.7%`) |
| **7** | 480 | 96 | 33 | 9 (5) | 0 | **32** | 360 (`75.0%`) |
| **8** | 360 | 72 | 33 | 7 (4) | 0 | **32** | 270 (`75.0%`) |
| **9** | 288 | 58 | 39 | 5 (3) | 0 | **64** | 214 (`74.3%`) |
| **10** | 216 | 43 | 29 | 5 (3) | 0 | **64** | 159 (`73.6%`) |
| **11** | 144 | 29 | 39 | 3 (2) | 0 | **64** | 107 (`74.3%`) |

#### 1.3. Hằng số Timing, Timeout & Kiểm chứng tự động (`B5, C4, D`)
```c
#define DS_T_WAKE_US                 150U
#define DS_T_WAKE_MIN_VALID_US       80U
#define DS_T_WAKE_GAP_US             200U
#define DS_T_BIT_TIMEOUT_US          200U   // 5 * T_hold(0)
#define DS_T_IDLE_REARM_MAX_US       80U    // IDLE_QUALIFY = min(80 µs, 2 * T_hold(R))
#define DS_MAX_GLITCH_PER_BIT        3U     // Trần Glitch Reject trên 1 bit
#define DS_GLITCH_WARN_THRESH        2U     // C4: >= 2 glitch/khung mới bật GLITCH_WARN
#define DS_T_GUARD_RX_MIN_US         15U    // max(15, 4 * T_hold(R)), max 160 µs
#define DS_T_GUARD_TX_MIN_US         20U    // max(20, 4 * T_hold(R)), max 160 µs
#define DS_T_RX_ACK_DEADLINE_US      400U
#define DS_T_TX_ACK_TIMEOUT_US       500U
#define DS_T_RX_COMMIT_US            800U
#define DS_T_TX_RETRY_WAIT_SAME_US   1700U
#define DS_T_TX_RETRY_WAIT_SWITCH_US 2600U
#define DS_MAX_RETRIES               3U
#define DS_T_RX_FALLBACK_BASE_MS     50U
#define DS_T_TX_RE_WAKE_DELAY_MS     65U
#define DS_T_SYNC_PERIOD_MS          100U   // Chu kỳ Tx lặp lại Wake + CTRL_SYNC
#define DS_T_RX_EOF_LINGER_MS        10U
#define DS_T_RX_SESSION_TIMEOUT_MS   2000U
#define DS_T_TX_SESSION_ABORT_MS     3000U  // Giới hạn hữu hạn phía Tx khi đứt dây hẳn
#define DS_T_SYNC_WAIT_MS            100U   // Hết hạn chờ CTRL_SYNC sau Wake

// B5: Gọi ở Stage 0 / init() để kiểm chứng mọi bất đẳng thức an toàn cho toàn bảng RATE_ID
bool ds_config_verify_invariants(void);
```
Nội dung kiểm tra trong `ds_config_verify_invariants()`:
1. `guard_rx <= DS_T_RX_ACK_DEADLINE_US < DS_T_TX_ACK_TIMEOUT_US`
2. `guard_tx < DS_T_RX_COMMIT_US`
3. `DS_T_RX_ACK_DEADLINE_US + ack_max_us < DS_T_TX_RETRY_WAIT_SAME_US` và `+ DS_T_RX_COMMIT_US < DS_T_TX_RETRY_WAIT_SWITCH_US`
4. `4 * (data_max_us + DS_T_TX_RETRY_WAIT_SWITCH_US) < DS_T_RX_FALLBACK_BASE_MS * 1000 < DS_T_TX_RE_WAKE_DELAY_MS * 1000`
5. `DS_T_TX_RETRY_WAIT_SAME_US + data_max_us < DS_T_RX_EOF_LINGER_MS * 1000`, `hold_us(0) < DS_T_WAKE_MIN_VALID_US < DS_T_WAKE_US`, và `ctrl_stats_max_us + guard_tx(0) < DS_T_RX_EOF_LINGER_MS * 1000` (`4.24 + 0.16 = 4.40 ms < 10 ms`).

#### 1.4. Mã lỗi (`ds_err_t`) & Thống kê công khai (`include/ds_types.h`)
```c
typedef enum {
    DS_OK = 0,
    DS_ERR_ARG,
    DS_ERR_UNSAFE_PIN,       // ds_hal_validate_pins() từ chối chân GPIO
    DS_ERR_NO_MEM,           // Hết bộ nhớ trong init()
    DS_ERR_WAKE_DETECTED,    // A2: (0,0) giữ >= 80 µs khi đang chờ SOF -> hạ RATE 0 đón CTRL_SYNC
    DS_ERR_TIMEOUT_WAKE,     // Không thấy Wake hợp lệ
    DS_ERR_TIMEOUT_SOF,      // Không thấy SOF trong cửa sổ chờ (ACK hoặc TRIAL)
    DS_ERR_TIMEOUT_BIT,      // Hết T_bit_timeout = 200 µs (Bit Slip hoặc đứt 1/2 dây)
    DS_ERR_TIMEOUT_STOP,     // Không thấy STOP (1,1) sau bit cuối
    DS_ERR_TIMEOUT_SESSION,  // Rx hết T_rx_session_timeout = 2000 ms
    DS_ERR_LINK_LOST,        // Tx hết T_tx_session_abort = 3000 ms (đứt dây hẳn)
    DS_ERR_DS_VIOLATION,     // Cả 2 dây cùng đổi trạng thái trong thân khung
    DS_ERR_GLITCH_FLOOD,     // Quá DS_MAX_GLITCH_PER_BIT lần kích giả liên tiếp trên 1 bit
    DS_ERR_BAD_LEN,          // LEN > max_payload(R_old) hoặc frame ngắn hơn tối thiểu
    DS_ERR_BAD_CRC,          // Sai CRC-16 (DATA/CTRL) hoặc CRC-8 (ACK)
    DS_ERR_BAD_ECHO,         // CUR_RATE_ECHO hoặc ACK_SEQ không khớp
    DS_ERR_DEADLINE_MISS,    // Rx trễ quá T_rx_ack_deadline -> hủy gửi ACK
    DS_ERR_MAX_RETRIES,      // Đã thử lại tối đa trên R_old
    DS_ERR_WIRE_OPEN_D,      // Chẩn đoán: dây D kẹt HIGH
    DS_ERR_WIRE_OPEN_S,      // Chẩn đoán: dây S kẹt HIGH
} ds_err_t;

typedef struct {
    uint32_t total_tx_frames;
    uint32_t retransmissions;
    uint32_t ack_timeouts;
    uint32_t link_recoveries;
    uint32_t global_crc32;
} ds_tx_stats_t;

typedef struct {
    int64_t  t_wake_us;
    int64_t  t_data_start_us;
    int64_t  t_end_us;
    uint32_t rx_valid;
    uint32_t rx_crc_err;
    uint32_t err_ds_violation;
    uint32_t err_bit_timeout;
    uint32_t err_bad_len;
    uint32_t err_bad_stop;
    uint32_t err_glitch_flood;
    uint32_t err_glitch_total;
    uint32_t unique_packets_ok;
    uint32_t frames_dup;
    uint32_t frames_payload_err;
    uint32_t trial_reverts;
    uint32_t base_fallbacks;
    uint32_t rate_hist[DS_RATE_COUNT];
    uint64_t valid_unique_payload_bytes;
    uint32_t global_crc32;
    bool     has_tx_stats;
    uint32_t reported_tx_frames; // Nhận từ CTRL_STATS (nếu có)
    uint32_t reported_tx_crc32;  // Nhận từ CTRL_STATS (nếu có)
} ds_rx_stats_t;
```

---

### Module 2: `src/ds_crc.h / .c` — Kiểm tra Toàn vẹn (Pure Logic, LUT RAM)

#### API Contract
```c
void     ds_crc_init(void); // Khởi tạo LUT 512B + 256B (idempotent, gọi khi init)
uint16_t ds_crc16_ccitt(const uint8_t *data, size_t len); // DS_IRAM_ATTR, poly 0x1021, init 0xFFFF
uint8_t  ds_crc8_autosar(const uint8_t *data, size_t len); // DS_IRAM_ATTR, poly 0x2F, init 0xFF, xorout 0xFF
uint32_t ds_crc32_update(uint32_t crc, const uint8_t *data, size_t len); // Qua ds_hal_crc32_le() (ROM hoặc C fallback)
```
- **Test vector bắt buộc (`UT-01`)** với chuỗi ASCII `"123456789"` (9 byte):
  - `ds_crc16_ccitt("123456789", 9) == 0x29B1`
  - `ds_crc8_autosar("123456789", 9) == 0xDF`
  - `ds_crc32_update(0, "123456789", 9) == 0xCBF43926`

---

### Module 3: `src/hal/ds_hal.h` — Lớp Cô lập Phần cứng Đa nền tảng ESP

*(Cô lập 100% thanh ghi GPIO, `CCOUNT`, timer, critical section, ISR, CPU freq, và CRC-32 ROM cho **ESP32/S2/S3**, **ESP32-C3/C6**, **ESP8266**, và **Host Mock** theo [coding_rule.md](file:///c:/workspace/project_tf_protocol/docs/coding_rule.md)).*

#### API Contract & Invariants
| Hàm / Macro | Thuộc tính | Hành vi & Bất biến an toàn |
| :--- | :--- | :--- |
| `DS_IRAM_ATTR` | Macro | Map sang `IRAM_ATTR` (ESP32x), `ICACHE_RAM_ATTR` (ESP8266), hoặc rỗng (Host). |
| `ds_hal_validate_pins(int pin_d, int pin_s)` | Init | Kiểm tra chân hợp lệ theo target (cấm Flash, strapping, input-only, USB, `GPIO 16` ESP8266, trùng chân). |
| `ds_hal_cpu_freq_mhz(void)` | Init | Trả về xung CPU thực tế (`240`, `160`, `80` MHz). |
| `ds_hal_max_supported_rate(void)` | Init | Trả về `RATE_ID` cao nhất khả thi với xung CPU hiện tại. |
| `ds_hal_port_init(ds_hal_port_t *p, int pin_d, int pin_s, bool with_wake_isr)` | Init | Cấu hình `INPUT + PULL-UP`, mức lái thấp nhất (no-op trên ESP8266); gắn ISR cạnh xuống nếu `with_wake_isr == true`. |
| `ds_hal_port_deinit(ds_hal_port_t *p)` | Cleanup | Gỡ ISR, đưa chân về `INPUT + PULL-UP` an toàn. |
| `ds_hal_bus_acquire_tx(ds_hal_port_t *p)` | `DS_IRAM_ATTR` | **Thứ tự bắt buộc**: nạp mức `(1, 1)` trước → bật đồng thời `OUTPUT` (0 glitch). |
| `ds_hal_bus_release(ds_hal_port_t *p)` | `DS_IRAM_ATTR` | Tắt đồng thời `OUTPUT`, trả chân về `INPUT + PULL-UP`. |
| `ds_hal_read_pair(const ds_hal_port_t *p)` | `DS_IRAM_ATTR` | **01 lệnh đọc đồng thời** cả 2 dây → trả `(d << 0) \| (s << 1)`. |
| `ds_hal_write_pair(const ds_hal_port_t *p, uint8_t d, uint8_t s)` | `DS_IRAM_ATTR` | Dùng `w1ts`/`w1tc` atomic; `(0,0)` / `(1,1)` chỉ ghi 01 lệnh. |
| `ds_hal_set_drive_if_changed(ds_hal_port_t *p, uint8_t drive_low)` | Fast-path | Chỉ gọi SDK khi giá trị đổi (no-op trên ESP8266). |
| `ds_hal_get_cycles(void)` / `ds_hal_wait_until(uint32_t target)` | `DS_IRAM_ATTR` | So sánh signed `(int32_t)(ds_hal_get_cycles() - target) < 0` (chống tràn 32-bit `CCOUNT`). |
| `ds_hal_time_us(void)` / `ds_hal_delay_ms(uint32_t ms)` | Normal/IRAM | Lấy thời gian `int64_t` µs và ngủ nhường CPU cho Idle Task. |
| `ds_hal_crit_enter(ds_hal_port_t *p)` / `exit()` | `DS_IRAM_ATTR` | Chỉ Rx dùng khi lấy mẫu nguyên khung (`B4`). |
| `ds_hal_wait_wake_irq(ds_hal_port_t *p, uint32_t timeout_ms)` | Normal | Ngủ chờ ngắt GPIO ở `RX_IDLE` (0% CPU). |
| `ds_hal_crc32_le(uint32_t crc, const uint8_t *buf, size_t len)` | Normal | Dùng ROM `esp_rom_crc32_le()` nếu có, else C thuần IEEE `0xEDB88320`. |

---

### Module 4: `src/ds_phy.h / .c` — Data-Strobe Encoder/Decoder & Majority Voting (`A1, A2, A3, B2, B4, D`)

#### Struct kết quả đo PHY
```c
typedef struct {
    uint32_t wrong_samples;   // Mẫu sai trên dây vừa đổi + mẫu sai tĩnh (xuyên âm) trên dây đứng yên
    uint32_t right_samples;   // A3: CHỈ cộng mẫu đúng từ dây vừa đổi trạng thái
    uint16_t glitch_count;    // Số lần Glitch Reject
    uint16_t ds_violations;   // Số lần 2 dây đổi cùng lúc (nếu > 0 -> lỗi khung)
    int64_t  t_frame_end_us;  // ds_hal_time_us() ngay khi xong STOP (gốc deadline/timeout)
} ds_phy_rx_metrics_t;

typedef size_t (*ds_phy_len_cb_t)(uint8_t hdr0_byte, void *ctx);
```

#### API Contract
```c
ds_err_t ds_phy_send_wake(ds_hal_port_t *p);
ds_err_t ds_phy_wait_wake(ds_hal_port_t *p, uint32_t timeout_ms, int64_t *t_wake_us_out);
ds_err_t ds_phy_idle_qualify(const ds_hal_port_t *p, uint8_t rate_id, uint32_t timeout_us);

ds_err_t ds_phy_send_raw(ds_hal_port_t *p, const uint8_t *buf, size_t len,
                         uint8_t rate_id, int64_t *t_end_us_out);

ds_err_t ds_phy_recv_raw(ds_hal_port_t *p, uint8_t *buf, size_t max_len,
                         size_t fixed_len, ds_phy_len_cb_t len_cb, void *cb_ctx,
                         uint8_t rate_id, uint32_t sof_timeout_us,
                         size_t *out_len, ds_phy_rx_metrics_t *metrics);
```

#### Logic cốt lõi
- **`ds_phy_send_raw` (`A1, B4`, Single-Exit)**:
  1. Tra `prof = &DS_RATE_TABLE[rate_id]`; cập nhật `drive_low` nếu đổi; **không** khóa ngắt (`B4`).
  2. `ds_hal_bus_acquire_tx(p)` → phát `SOF (0,0)` → chờ `ds_hal_get_cycles() + prof->hold_cycles`.
  3. Mỗi bit (MSB-first): đổi đúng 1 dây (`D` nếu `b != d_prev`, `S` nếu `b == d_prev`) bằng 1 lệnh atomic; **`A1`**: tính lại `t_next = ds_hal_get_cycles() + prof->hold_cycles` ngay sau lệnh ghi để **không co ngắn bit** nếu dính ngắt.
  4. Phát `STOP (1,1)` pre-charge giữ `1 × hold_cycles`.
  5. Nhãn `cleanup:` (luôn chạy): `ds_hal_bus_release(p)` → ghi `*t_end_us_out = ds_hal_time_us()`.
- **`ds_phy_recv_raw` (6 bước, `A2, A3, B4`)**:
  1. Chờ `SOF (0,0)` (debounce 2 mẫu liên tiếp) trong `sof_timeout_us`; hết hạn trả `DS_ERR_TIMEOUT_SOF`.
  2. Vào `ds_hal_crit_enter(p)` bọc **nguyên khung** (`B4`, ≤ `6.48 ms` ở `RATE 0`). **`A2`**: nếu `(0,0)` giữ liên tục `>= 80 µs` khi chưa vào bit 0 → thoát critical section, đợi về `(1,1)` và trả **`DS_ERR_WAKE_DETECTED`**.
  3. Chờ cạnh đổi `raw != prev` (timeout `200 µs` → chẩn đoán `DS_ERR_WIRE_OPEN_D`/`S` hoặc `DS_ERR_TIMEOUT_BIT`). Chốt `t_edge = ds_hal_get_cycles()`.
  4. Lấy `N = prof->vote_n` mẫu lẻ trong `[20% .. 75%] * hold_cycles`.
  5. Nếu `curr == prev` → Glitch Reject (`glitch_count++`, tối đa `3`/bit, vượt trả `DS_ERR_GLITCH_FLOOD`). Nếu cả 2 dây đổi → `DS_ERR_DS_VIOLATION`. Nếu đúng 1 dây đổi (`A3`): `right_samples` **chỉ** cộng từ dây vừa đổi; `wrong_samples` cộng từ dây vừa đổi **cộng thêm** mẫu sai tĩnh trên dây đứng yên (xuyên âm).
  6. Gọi `len_cb(buf[0], cb_ctx)` sau byte 0 (chặn `LEN > max_payload(rate_id)`); kiểm tra `STOP (1,1)` sau bit cuối; nhãn `cleanup:` thoát critical section và ghi `*t_frame_end_us = ds_hal_time_us()`.

---

### Module 5: `src/ds_frame.h / .c` — Đóng gói / Giải mã Khung & `CH_QUALITY` (Pure Logic)

```c
typedef enum { DS_TYPE_DATA = 0, DS_TYPE_DATA_EOF = 1, DS_TYPE_CTRL = 2 } ds_frame_type_t;
typedef enum { DS_ATYPE_ACK = 0, DS_ATYPE_DONE = 1, DS_ATYPE_CTRL_ACK = 2 } ds_ack_type_t;
typedef enum { DS_CTRL_SYNC = 0x01, DS_CTRL_STATS = 0x03 } ds_ctrl_op_t;

typedef struct {
    uint8_t seq;         // HDR0[7]: 0 hoặc 1
    uint8_t len;         // HDR0[6:0]: 0..64 (<= max_payload(rate_id))
    uint8_t type;        // HDR1[7:6]: ds_frame_type_t
    uint8_t retry;       // HDR1[5]: 0 hoặc 1
    uint8_t rate_id;     // HDR1[3:0]: 0..11
    uint8_t payload[DS_MAX_PAYLOAD_LEN];
} ds_data_frame_t;

typedef struct {
    uint8_t atype;          // ds_ack_type_t (2 bit)
    uint8_t ack_seq;        // 0 hoặc 1
    uint8_t dup_flag;       // 0 hoặc 1
    uint8_t cur_rate_echo;  // 0..11
    uint8_t glitch_warn;    // C4: 1 khi glitch_count >= DS_GLITCH_WARN_THRESH (2)
    uint8_t err_ratio_pct;  // 0..100
} ds_ack_frame_t;

size_t   ds_frame_pack_data(const ds_data_frame_t *f, uint8_t out[DS_MAX_DATA_BYTES]);
ds_err_t ds_frame_unpack_data(const uint8_t *raw, size_t raw_len, uint8_t rx_rate_id, ds_data_frame_t *out);
size_t   ds_frame_pack_ack(const ds_ack_frame_t *f, uint8_t out[DS_ACK_BYTES]);
ds_err_t ds_frame_unpack_ack(const uint8_t *raw, size_t raw_len, ds_ack_frame_t *out);
uint8_t  ds_frame_calc_ch_quality(const ds_phy_rx_metrics_t *m);
size_t   ds_frame_expected_len_cb(uint8_t hdr0_byte, void *ctx); // ctx = uint8_t *rx_rate_id
```
- **`DS_CTRL_SYNC`** (`len = 8`): `[0]=0x01`, `[1]=session_id`, `[2]=pattern_id`, `[3]=tx_seq`, `[4..7]=total_bytes (LE uint32)`
- **`DS_CTRL_STATS`** (`len = 9`): `[0]=0x03`, `[1..4]=total_tx_frames`, `[5..8]=global_crc32` *(Tx gửi ở `R_old` ngay sau `ACK` cuối của `DATA_EOF`, gọn trong `RX_EOF_LINGER = 10 ms`)*

---

### Module 6: `src/ds_adapt.h / .c` — Điều khiển Thích nghi Tốc độ (Pure Logic)

```c
#define DS_ADAPT_TH_UP_PCT     3U
#define DS_ADAPT_TH_DOWN_PCT   15U
#define DS_ADAPT_K_UP_FAST     2U
#define DS_ADAPT_COOLDOWN      12U

typedef struct {
    uint8_t cur_rate;        // R_old đã chốt
    uint8_t next_rate;       // R_new ghi vào HDR1.RATE_ID của gói tiếp theo
    uint8_t max_rate;        // Trần tốc độ từ ds_hal_max_supported_rate()
    uint8_t good_streak;
    uint8_t cooldown_cnt;
    uint8_t fixed_mode;      // 1 = khóa cứng fixed_rate
} ds_adapt_ctx_t;

void    ds_adapt_init(ds_adapt_ctx_t *ctx, uint8_t fixed_mode, uint8_t fixed_rate, uint8_t max_rate);
uint8_t ds_adapt_on_ack(ds_adapt_ctx_t *ctx, uint8_t glitch_warn, uint8_t err_ratio_pct);
uint8_t ds_adapt_on_timeout(ds_adapt_ctx_t *ctx);
void    ds_adapt_on_link_reset(ds_adapt_ctx_t *ctx);
```
- `ds_adapt_on_ack()` chỉ cập nhật `ctx->next_rate`; khi nhận `ACK` khớp `CUR_RATE_ECHO` của gói đổi tốc độ Tx mới chốt `ctx->cur_rate = ctx->next_rate`. Ở gói `DATA_EOF`, Tx **luôn giữ `HDR1.RATE_ID = ctx->cur_rate`**.

---

### Module 7: `include/ds_tx.h`, `include/ds_rx.h`, `src/ds_tx.c`, `src/ds_rx.c` — Public Driver API & State Machines

#### Public API (khớp hoàn toàn [coding_rule.md](file:///c:/workspace/project_tf_protocol/docs/coding_rule.md))
```c
/* include/ds_tx.h */
typedef struct ds_tx_ctx_s *ds_tx_handle_t;
ds_err_t ds_tx_init(const ds_tx_config_t *cfg, ds_tx_handle_t *out_handle);
ds_err_t ds_tx_deinit(ds_tx_handle_t handle);
ds_err_t ds_tx_send_stream(ds_tx_handle_t handle, uint8_t session_id,
                           uint8_t pattern_id, uint32_t total_bytes,
                           ds_tx_stats_t *out_stats);
ds_err_t ds_tx_send_buf(ds_tx_handle_t handle, uint8_t session_id,
                        const uint8_t *buf, size_t len, ds_tx_stats_t *out_stats);

/* include/ds_rx.h */
typedef struct ds_rx_ctx_s *ds_rx_handle_t;
ds_err_t ds_rx_init(const ds_rx_config_t *cfg, ds_rx_handle_t *out_handle);
ds_err_t ds_rx_deinit(ds_rx_handle_t handle);
ds_err_t ds_rx_receive_session(ds_rx_handle_t handle, uint32_t wait_wake_ms,
                               ds_rx_stats_t *out_stats);
```

#### Bảng chuyển trạng thái kiểm chứng nhanh (`Tx`)
| State | Sự kiện | Hành động | Next State |
| :--- | :--- | :--- | :--- |
| `TX_IDLE` | Gọi `send_stream/buf` | `ds_adapt_on_link_reset()`, `seq=0`, `offset=0`, `last_sent_len=0`, `retry_cnt=0` | `TX_WAKE_SYNC` |
| `TX_WAKE_SYNC` | `CTRL_ACK(ack_seq)` OK | Nếu phục hồi & `ack_seq != seq`: commit `offset += last_sent_len`, `seq ^= 1`; cắt gói mới theo `max_payload(0)=16 B` | `TX_SEND_DATA` |
| `TX_WAKE_SYNC` | `ACK(ATYPE=DONE)` | Phiên đã hoàn tất phía Rx | `TX_DONE` |
| `TX_WAKE_SYNC` | Timeout | Đợi `100 ms` lặp lại; quá `3000 ms` trả `DS_ERR_LINK_LOST` | `TX_WAKE_SYNC` / `TX_IDLE` |
| `TX_SEND_DATA` | Phát xong `DATA`/`DATA_EOF` | Lưu `was_switch = (R_new != R_old)` (`DATA_EOF` ép `R_new = R_old`), `t_data_end` | `TX_WAIT_ACK` |
| `TX_WAIT_ACK` | `ACK` OK & khớp `seq`, `echo` | Commit `R_old=R_new`, `offset += last_sent_len`, `ds_adapt_on_ack()`, đảo `seq`, `retry_cnt=0`, đợi `T_guard_tx(R_new)` | `TX_DONE` (EOF) / `TX_SEND_DATA` |
| `TX_WAIT_ACK` | Timeout / CRC / Viol / Echo sai | `ds_adapt_on_timeout()`, `retry_cnt++` | `TX_RETRY_WAIT` |
| `TX_RETRY_WAIT` | `retry_cnt <= 3` | Đợi từ `t_data_end` đủ `2600 µs` (`was_switch`) hoặc `1700 µs`; gửi lại `last_sent_len`, `retry=1`, `RATE_ID=R_old` | `TX_SEND_DATA` |
| `TX_RETRY_WAIT` | `retry_cnt > 3` | Đợi `65 ms`, `ds_adapt_on_link_reset()` | `TX_RECOVER_BASE` |
| `TX_RECOVER_BASE` | Hết `65 ms` | Giữ `session_id`, `offset`, `last_sent_len`, `seq` | `TX_WAKE_SYNC` |
| `TX_DONE` | Kết thúc phiên | Đợi `T_guard_tx(R_old)`, gửi `CTRL_STATS` ở `R_old` (gọn trong `10 ms` linger) | `TX_IDLE` |

#### Bảng chuyển trạng thái kiểm chứng nhanh (`Rx`)
| State | Sự kiện | Hành động | Next State |
| :--- | :--- | :--- | :--- |
| `RX_IDLE` | `Wake` hợp lệ (≥ 80 µs) | Tạm ghi `t_wake_cand`, đặt `R_old=0` | `RX_WAIT_SYNC` |
| `RX_WAIT_SYNC` | `CTRL_SYNC` phiên mới | **Chốt `t_wake_us = t_wake_cand`**, reset `ds_rx_stats_t`, `last_session_id=sid`, `last_session_done=0`, `expected_seq=0`, gửi `CTRL_ACK(0, dup=0)` | `RX_WAIT_DATA` |
| `RX_WAIT_SYNC` | `CTRL_SYNC` cùng phiên đang chạy | Giữ stats & `expected_seq`, gửi `CTRL_ACK(expected_seq, dup=1)` | `RX_WAIT_DATA` |
| `RX_WAIT_SYNC` | `CTRL_SYNC` cùng phiên đã xong | Gửi `ACK(ATYPE=DONE, last_eof_seq, dup=1)` | `RX_EOF_LINGER` / `RX_IDLE` |
| `RX_WAIT_SYNC` | Timeout (`100 ms`) | Ghi trace `FALSE_WAKE`, hủy `t_wake_cand` | `RX_IDLE` |
| `RX_WAIT_DATA` | `DS_ERR_WAKE_DETECTED` | Hạ `R_old=0` | `RX_WAIT_SYNC` |
| `RX_WAIT_DATA` | `DATA`/`DATA_EOF` hợp lệ | Gói đầu: **chốt `t_data_start_us`**; gọi `on_payload_cb` nếu `seq==expected_seq` (else `dup_flag=1`); `DATA_EOF`: **chốt `t_end_us`**, `last_session_done=1`; nếu `RATE_ID != R_old` đặt `is_trial=1, r_trial=RATE_ID` | `RX_SEND_ACK` |
| `RX_WAIT_DATA` | Lỗi khung | Tăng bộ đếm lỗi, **im lặng**, chạy **`ds_phy_idle_qualify()`** | `RX_WAIT_DATA` |
| `RX_WAIT_DATA` | Hết `50 ms` (`R_old > 0`) | Hạ `R_old=0` | `RX_WAIT_BASE_RECOVERY` |
| `RX_WAIT_DATA` | Hết `2000 ms` (`R_old == 0`) | Trả `DS_ERR_TIMEOUT_SESSION` cho `main.c` | `RX_IDLE` |
| `RX_SEND_ACK` | `now - t_frame_end < 400 µs` | Đợi `T_guard_rx(R_old)`, phát `ACK` ở `r_send` (`r_trial` hoặc `R_old`) | `RX_EOF_LINGER` / `RX_WAIT_DATA_TRIAL` / `RX_WAIT_DATA` |
| `RX_SEND_ACK` | Quá `400 µs` | **Hủy phát ACK**, ghi trace `DEADLINE_MISS` | `RX_WAIT_DATA` |
| `RX_WAIT_DATA_TRIAL` | `DS_ERR_WAKE_DETECTED` | Hạ `R_old=0` | `RX_WAIT_SYNC` |
| `RX_WAIT_DATA_TRIAL` | Thấy `SOF` ở `r_trial` | **Chốt `R_old = r_trial`**, xử lý như `RX_WAIT_DATA` | `RX_SEND_ACK` (hoặc `IDLE_QUALIFY` → `RX_WAIT_DATA`) |
| `RX_WAIT_DATA_TRIAL` | Hết `800 µs` | **Auto-Revert về `R_old`**, ghi trace `TRIAL_REVERT` | `RX_WAIT_DATA` |
| `RX_WAIT_BASE_RECOVERY` | `CTRL_SYNC` hợp lệ | Xử lý như `RX_WAIT_SYNC` | `RX_WAIT_DATA` / `RX_EOF_LINGER` |
| `RX_WAIT_BASE_RECOVERY` | Hết `2000 ms` | Trả `DS_ERR_TIMEOUT_SESSION` cho `main.c` | `RX_IDLE` |
| `RX_EOF_LINGER` | `DATA_EOF` trùng / `CTRL_SYNC` cùng phiên / `CTRL_STATS` | Trả `ACK(dup=1)` / `DONE` / lưu `reported_tx_frames, reported_tx_crc32` (không sửa `t_end_us`) | `RX_EOF_LINGER` |
| `RX_EOF_LINGER` | Hết `10 ms` | Sao chép `out_stats`, trả `DS_OK` cho `main.c` (để `main.c` in báo cáo) | `RX_IDLE` |

---

### Module 8: `include/ds_diag.h`, `src/ds_diag.c` & `main/bench_pattern.c`

- **`ds_diag` (nằm trong thư viện, gắn riêng theo handle)**: ring buffer **256 mục × 12 byte = 3 KB RAM**, ghi `< 100 ns` bằng `DS_IRAM_ATTR`:
  ```c
  typedef struct {
      uint32_t t_rel_us;
      uint8_t  ev;        // DS_EV_TX_SEND, DS_EV_TX_ACK_OK, DS_EV_RX_DATA_OK, DS_EV_WAKE_DET, DS_EV_ERR, ...
      uint8_t  rate_id;
      uint8_t  seq_err;   // bit[7]=seq, bit[6:0]=ds_err_t
      uint8_t  quality;   // ERR_RATIO_PCT hoặc glitch_count
      uint32_t info;      // len / wrong_samples / byte offset
  } ds_trace_event_t;
  ```
- **`main/bench_pattern.c` (nằm ở Firmware, không nằm trong thư viện)**: sinh payload xác định **theo byte `offset`** cho 4 mẫu (`PRBS`, `ALL_00`, `ALL_FF`, `AA_55`) để vẫn khớp tuyệt đối khi `max_payload` thay đổi (`16 ↔ 32 ↔ 64 B`), và in báo cáo Goodput / Raw PDR / Histogram ra UART.

---

## 3. Master Checklist Bring-up (Chi tiết đầy đủ tại [test_plan.md](file:///c:/workspace/project_tf_protocol/docs/test_plan.md))

- [ ] **Stage 0 (`ST-01..03`, `UT-01..06`, `MK-01..06`)**: Compile 0 warning, `ds_config_verify_invariants()`, unit test thuần logic & mock HAL simulation.
- [ ] **Stage 1 (`HW-01..02`)**: An toàn điện `GPIO_DRIVE_CAP_0`, kiểm tra thông mạch `D`/`S`, debounce `Wake`.
- [ ] **Stage 2 (`HW-03..05`)**: Fixed-Rate Sweep `RATE 0..11` trên dây 10 cm, đo `T_rx_proc`/`T_tx_proc`, kiểm chứng `N=3` ở `RATE 11`, đánh giá có áp dụng **`B3, C2, C3`** hay không.
- [ ] **Stage 3 (`AD-01..04`)**: Full Adaptive với 4 mẫu stress, kích thước lẻ, đa độ dài dây, xác minh `global_crc32` & Raw PDR từ `CTRL_STATS`.
- [ ] **Stage 4 (`RC-01..10`)**: Đủ 10 bài test tiêm lỗi `T1..T10` theo [recovery_spec.md](file:///c:/workspace/project_tf_protocol/docs/recovery_spec.md).

---

## 4. Bảng Debug & Xử lý Sự cố nhanh (Troubleshooting Matrix)

| Mã lỗi / Triệu chứng | Nguyên nhân gốc thường gặp | Cách kiểm tra nhanh (`ds_diag`) | Hướng xử lý |
| :--- | :--- | :--- | :--- |
| **Không bắt được `Wake`** | Cắm sai chân, đứt 1 dây, hoặc `Wake` ngắn hơn debounce | Check `ds_hal_read_pair()` lúc nghỉ == `(1,1)` | Sửa đấu nối; check `DS_T_WAKE_US=150 > 80` |
| **`DS_ERR_UNSAFE_PIN`** | Truyền chân Flash/strapping/input-only/trùng từ `main.c` | Xem log return của `ds_tx_init/rx_init` | Đổi sang chân sạch (`16..27` trừ `20,24`) |
| **`DS_ERR_WAKE_DETECTED`** | Tx vừa gửi `Wake` để phục hồi phiên | Xem có kèm `TX_RECOVER_BASE` phía Tx không | Kiểm tra Rx tự hạ `RATE 0` và nhận `CTRL_SYNC` |
| **`DS_ERR_WIRE_OPEN_D` / `S`** | 1 trong 2 dây tuột / lỏng tiếp điểm, hoặc kẹt `OUTPUT` | Xem mã lỗi sau `T_bit_timeout = 200 µs` | Siết dây / kiểm tra nhãn `cleanup:` gọi `bus_release` |
| **`DS_ERR_TIMEOUT_BIT`** ở `RATE` cao | Sót bit (*Missed bit*) do `T_rise` chậm > 25% `T_hold` | Xem `rate_id` & `info` trong `g_rx_trace` | Hạ `RATE_ID` hoặc co cửa sổ voting (`75%` → `70%`) |
| **`DS_ERR_VIOLATION`** | Nhiễu đồng pha, **cắm ngược `D ↔ S`**, hoặc sai `SOF` | Xuất hiện ngay bit 0 mọi gói → nghi sai thứ tự dây | Kiểm tra `D ↔ S`; hạ `DRIVE_CAP_0` và xoắn nhẹ dây |
| **`DS_ERR_GLITCH_FLOOD`** | Ringing nặng lấn quá `75%` `T_hold` hoặc EMI gần AC | Tăng đột biến `glitch_count` ở rate cao | Giảm tốc độ, bật `DRIVE_LOW = 1`, né nguồn 220V |
| **`DS_ERR_BAD_STOP`** | Lệch số bit (*Bit Slip*) hoặc `T_hold` chưa đủ | Trace hiện `BAD_STOP` kèm `glitch_count > 0` | Check `Glitch Reject` và `IDLE_QUALIFY` |
| **`DS_ERR_BAD_CRC`** dù `STOP` OK | Vùng mắt tín hiệu đóng ở `RATE` hiện tại | Xem `ERR_RATIO_PCT` trước khi lỗi | Chỉnh `DS_ADAPT_TH_DOWN_PCT` hoặc hạ tốc độ |
| **Kẹt mãi ở `RATE 0`** | `ERR_RATIO_PCT` cao hoặc `glitch_count >= 2` liên tục | In `wrong_samples`, `right_samples`, `glitch_count` | Kiểm tra dây lỏng; cân nhắc cửa sổ `25%..75%` |
| **Tx retry liên tục dù Rx OK** | `ACK` mất / sai `echo` / `DEADLINE_MISS` | Đối chiếu `tx_trace` & `rx_trace` | Check không có `ESP_LOG` trong Rx loop; check `T_guard_rx` |
| **Brownout / Reset ngẫu nhiên** | **Bus Contention** hoặc **IWDT** | Kiểm tra `esp_reset_reason()` | Rà soát `cleanup:` nhả bus; Rx critical section ≤ `6.48 ms` |
