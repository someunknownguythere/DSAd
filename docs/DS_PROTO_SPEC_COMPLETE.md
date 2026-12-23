# Đặc tả Tổng thể Giao thức DSAd — Data Strobe Adaptive Transfer Protocol (`ds_proto`)

> **Phiên bản:** 1.0 (đồng bộ hoàn toàn với mã nguồn đã kiểm chứng trong `components/ds_proto/`, đã áp dụng toàn bộ cải tiến `A1–A4, B1, B2, B4, B5, C1, C4, D`).  
> **Phạm vi:** Tài liệu hợp nhất duy nhất mô tả từ tầng vật lý, cấu trúc khung, toàn bộ tham số định thời & bất biến toán học, thuật toán thích nghi, máy trạng thái, **18 kịch bản truyền & phục hồi**, đo lường Goodput/PDR, hướng dẫn sử dụng (`Wire.h`-style & Driver API) và tham chiếu mã lỗi.

---

## Mục lục

1. [Tổng quan kiến trúc & phạm vi IP](#1-tổng-quan-kiến-trúc--phạm-vi-ip)
2. [Đặc tả tầng vật lý (PHY — Pure Data-Strobe 2 dây)](#2-đặc-tả-tầng-vật-lý-phy--pure-data-strobe-2-dây)
3. [Bảng tốc độ, tham số định thời & bất biến kiểm chứng](#3-bảng-tốc-độ-tham-số-định-thời--bất-biến-kiểm-chứng)
4. [Đặc tả khung truyền, gói điều khiển, CRC & ví dụ byte-by-byte](#4-đặc-tả-khung-truyền-gói-điều-khiển-crc--ví-dụ-byte-by-byte)
5. [Thuật toán thích nghi tốc độ & máy trạng thái Tx / Rx](#5-thuật-toán-thích-nghi-tốc-độ--máy-trạng-thái-tx--rx)
6. [Toàn bộ các kịch bản truyền có thể (S1–S4 & A1–D4)](#6-toàn-bộ-các-kịch-bản-truyền-có-thể-s1s4--a1d4)
7. [Cơ chế đo lường thông lượng (Goodput) & Packet Drop Rate (PDR)](#7-cơ-chế-đo-lường-thông-lượng-goodput--packet-drop-rate-pdr)
8. [Hướng dẫn sử dụng (Usage), tích hợp & port HAL](#8-hướng-dẫn-sử-dụng-usage-tích-hợp--port-hal)
9. [Tham chiếu mã lỗi (`ds_err_t`) & cấu trúc thống kê](#9-tham-chiếu-mã-lỗi-ds_err_t--cấu-trúc-thống-kê)
10. [Số liệu kiểm chứng thực tế tham chiếu](#10-số-liệu-kiểm-chứng-thực-tế-tham-chiếu)

---

## 1. Tổng quan kiến trúc & phạm vi IP

### 1.1. Mục tiêu & ràng buộc thiết kế
- **Đường truyền:** Đúng **02 dây tín hiệu** **`D` (Data)** và **`S` (Strobe)** + `GND` chung. **Không** dùng ngoại vi chuyên dụng (UART, SPI, I2C, I2S), **không** dùng IC/linh kiện bổ sung ngoài đường dây.
- **Chế độ:** **Bán song công (Half-Duplex)** Stop-and-Wait (1 `ACK` ngay sau mỗi 1 `DATA` / `CTRL_SYNC`).
- **Tự đồng bộ & không LUT:** Mã hóa **Pure Data-Strobe** (chuẩn SpaceWire / IEEE 1355), `1 bit / transition`, tự khôi phục xung nhịp từng bit (`Clock_virtual = D ⊕ S`), miễn nhiễm lệch pha (skew) giữa hai dây.
- **Tự thích nghi theo độ dài dây (≥ 10 cm đến dây dài ~10–30 m):** Không cần biết trước độ dài dây; tự đo chất lượng kênh qua lấy mẫu Majority Vote và điều chỉnh 12 bậc tốc độ (`RATE 0..11`), kích thước payload động (`16 / 32 / 64 B`) và dòng lái (`5 mA / 20 mA`).
- **Toàn vẹn dữ liệu tuyệt đối:** 0 byte mất, 0 byte lặp, đúng thứ tự cho dữ liệu nhị phân bất kỳ (`CRC-16-CCITT` + `CRC-8-AUTOSAR` + `CRC-32 IEEE` toàn phiên + 1-bit `SEQ` + `DUP_FLAG`).

### 1.2. Kiến trúc phân lớp 4 tầng & ranh giới thư viện

```text
┌─────────────────────────────────────────────────────────────────────────┐
│ Tầng Ứng dụng (main/)                                                   │
│  - Chọn chân GPIO, tạo task & ghim nhân (xTaskCreatePinnedToCore)       │
│  - Cung cấp / kiểm tra payload, CLI, log ESP_LOG / printf               │
├─────────────────────────────────────────────────────────────────────────┤
│ Tầng 1 — Public API & Facade (components/ds_proto/include/)             │
│  - ds_proto.h : Facade kiểu Wire.h (ds_link_t cho C / DSWire cho C++)   │
│  - ds_tx.h / ds_rx.h / ds_diag.h / ds_types.h : Driver API đầy đủ       │
├─────────────────────────────────────────────────────────────────────────┤
│ Tầng 2 — Core Protocol FSM (không phụ thuộc phần cứng, thuần C11)       │
│  - ds_tx.c, ds_rx.c, ds_adapt.c, ds_frame.c, ds_crc.c, ds_config.c      │
├─────────────────────────────────────────────────────────────────────────┤
│ Tầng 3 — PHY Pure Data-Strobe (ds_phy.c)                                │
│  - Mã hóa/giải mã D-S, Wake/SOF/STOP, Majority Vote, IDLE_QUALIFY       │
├─────────────────────────────────────────────────────────────────────────┤
│ Tầng 4 — HAL (components/ds_proto/src/hal/ds_hal.h)                     │
│  - ds_hal_esp_idf.c | ds_hal_esp8266.c | ds_hal_mock.c                  │
└─────────────────────────────────────────────────────────────────────────┘
```

**Bất biến kiến trúc:**
- Thư viện `components/ds_proto/` **không** gọi `xTaskCreate*`, **không** hardcode số GPIO, **không** dùng `printf`/`ESP_LOG`/`malloc` trong hot-path (`calloc`/`free` chỉ dùng 1 lần trong `init`/`deinit`), và **không** có biến toàn cục dùng chung giữa `ds_tx_handle_t` và `ds_rx_handle_t` (an toàn tuyệt đối khi chạy song song trên 2 nhân ESP32).

### 1.3. Ma trận hỗ trợ phần cứng

| Nền tảng / HAL | Xung nhịp | Trần tốc độ tự động (`ds_hal_max_supported_rate`) | Ghi chú chân GPIO & đặc thù |
| :--- | :---: | :---: | :--- |
| **ESP32 (WROOM-32, mọi rev)** | 240 MHz | `RATE 11` (1.67 Mbps thô) | 2 nhân (Tx Core 0 `18,19` ↔ Rx Core 1 `25,26`), cùng bank `0..31` |
| **ESP32-S2 / S3** | 240 MHz | `RATE 11` | Tránh chân Flash/PSRAM/USB |
| **ESP32-C3 / C6** | 160 MHz | `RATE 9` (833 kbps thô) | 1 nhân RISC-V; tránh strapping/Flash/USB (`18,19`) |
| **ESP32x @ 80 MHz** | 80 MHz | `RATE 6` (400 kbps thô) | Tự scale chu kỳ theo `ds_hal_cpu_freq_mhz()` |
| **ESP8266EX (Arduino/RTOS)** | 160 / 80 MHz | `RATE 3` @ 160 MHz / `RATE 2` @ 80 MHz | **Chặn `GPIO 16`**; dùng `GPIO 4 (D2), 5 (D1)`; drive cap no-op; tự feed Soft WDT |
| **Host / On-target Mock** | Tùy cấu hình | `RATE 11` | Bus RAM 2 dây, phát hiện xung đột Push-Pull & tiêm lỗi tự động |

---

## 2. Đặc tả tầng vật lý (PHY — Pure Data-Strobe 2 dây)

### 2.1. Quy tắc mã hóa Data-Strobe & ký hiệu ngoài băng
- **Trạng thái `IDLE`:** Cả hai đầu ở **`INPUT + PULL-UP` nội** → mức logic `(D, S) = (1, 1)`.
- **Quy tắc phát bit `b ∈ {0, 1}`** (xuất phát từ `(D_prev, S_prev)`, truyền MSB trước trong mỗi byte):
  - Nếu **`b != D_prev`**: đổi dây **`D = b`**, giữ nguyên **`S`**.
  - Nếu **`b == D_prev`**: giữ nguyên **`D`**, đảo dây **`S = !S_prev`**.
- **Quy tắc thu bit tại Rx:** Sau mỗi chuyển trạng thái hợp lệ (đúng 1 dây đổi), giá trị bit luôn là **`b = D_curr`**, và đồng hồ ảo **`Clock_virtual = D ⊕ S`** luôn đảo mức ở 100% số bit (kể cả chuỗi `0x00` hay `0xFF`).
- **Ký hiệu đặc biệt ngoài băng** *(đều đổi đồng thời 2 dây nên không bao giờ trùng bit dữ liệu)*:
  1. **`Wake`**: Tx kéo `(1, 1) → (0, 0)` giữ **`150 µs`**, kéo `(1, 1)` pre-charge rồi nhả `INPUT + PULL-UP` nghỉ **`200 µs`**. Rx debounce mức `(0, 0)` liên tục **`>= 80 µs`** rồi thấy về `(1, 1)` mới công nhận `Wake` hợp lệ.
  2. **`SOF` (Start of Frame)**: Tx kéo `(1, 1) → (0, 0)` giữ **`1 × T_hold`**, khởi tạo `D_prev = 0, S_prev = 0`.
  3. **Tách bạch `Wake` và `SOF` (`A2`)**: Vì `SOF` dài nhất ở `RATE 0` chỉ `40 µs`, còn `Wake` dài `150 µs`, nên khi Rx đang đợi bit đầu tiên sau `(0, 0)` mà thấy `(0, 0)` giữ liên tục **`>= 80 µs`**, hàm `ds_phy_recv_raw()` lập tức thoát critical section, đợi dây về `(1, 1)` và trả **`DS_ERR_WAKE_DETECTED`** (không tính là `DS_VIOLATION`) để hạ về `RATE 0` đón `CTRL_SYNC`.
  4. **`STOP` (Active Push-Pull Pre-charge)**: Sau bit cuối cùng, Tx kéo chủ động Push-Pull **`(1, 1)`** giữ **`1 × T_hold`** để nạp cứng tụ ký sinh dây dài lên 3.3 V (tránh trễ RC ~80 µs qua pull-up nội 45 kΩ), sau đó mới nhả về `INPUT + PULL-UP`.

#### Minh họa dạng sóng chuẩn cho chuỗi 6 bit `1, 1, 0, 0, 1, 0`
```text
          IDLE  SOF   b0=1  b1=1  b2=0  b3=0  b4=1  b5=0  STOP  IDLE
Wire D:  ──────┐     ┌───────────┐           ┌─────┐     ┌──────────
               └─────┘           └───────────┘     └─────┘
Wire S:  ──────┐           ┌───────────┐                 ┌──────────
               └───────────┘           └─────────────────┘
D ⊕ S :  ────────────┌─────┐     ┌─────┐     ┌─────┐     ┌──────────
 (Clk)               │     └─────┘     └─────┘     └─────┘
Bit thu:             D=1   D=1   D=0   D=0   D=1   D=0
```

### 2.2. Định thời phát (`A1`), Critical Section (`B4`) & thao tác thanh ghi
- **Thao tác nguyên tử (Atomic):** Cấm read-modify-write (`GPIO.out = ...`). Bắt buộc dùng `W1TS`/`W1TC` (`GPIO_OUT_W1TS_REG`, `GPIO_OUT_W1TC_REG`, `GPIO_ENABLE_W1TS_REG`, `GPIO_ENABLE_W1TC_REG`) và đọc đồng thời 2 dây trong 1 lệnh `REG_READ(GPIO_IN_REG)`.
- **Giành bus 0-glitch (`INPUT → OUTPUT`):** Nạp trước mức `(1, 1)` vào `OUT_W1TS` **trước** khi bật `ENABLE_W1TS`.
- **Single-exit `goto cleanup:`:** Mọi nhánh thoát trong `ds_phy`, `ds_tx`, `ds_rx` đều đi qua `cleanup:` để thoát critical section (nếu đang giữ) và gọi `ds_hal_bus_release()` trả chân về `INPUT + PULL-UP`.
- **Định thời phía Tx (`A1`):** Sau mỗi lần ghi cạnh, Tx tính mốc giữ kế tiếp từ thời điểm ghi thực tế: `t_next = ds_hal_get_cycles() + prof->hold_cycles;` (không cộng dồn `target += hold_cycles`). Nhờ vậy, nếu bị ngắt hệ thống làm trễ 1 bit, bit sau vẫn giữ đủ `T_hold` (không bị co ngắn). **Tx không cần khóa ngắt** khi phát.
- **Critical Section phía Rx (`B4`):** Rx bọc `ds_hal_crit_enter()` / `ds_hal_crit_exit()` **nguyên khung** khi lấy mẫu (thời lượng tối đa `6.48 ms` ở `RATE 0`, thấp xa ngưỡng IWDT `300 ms`).

### 2.3. Lấy mẫu Majority Vote, chấm điểm kênh (`A3`) & lọc lỗi PHY
1. **Chốt cạnh từng bit (`t_edge[k]`):** Đợi `(D != D_prev) || (S != S_prev)` với hạn **`T_bit_timeout = 200 µs`**, chốt `t_edge[k] = ds_hal_get_cycles()`. Sai số timing reset về `0` ở mỗi bit → không tích lũy trôi pha.
2. **Cửa sổ lấy `N` mẫu lẻ (`[20% .. 75%]` của `T_hold`):**
   - Bỏ `20%` đầu để né $T_{\text{rise}}$ và ringing; dừng ở `75%` để kịp đón cạnh bit `k + 1`.
   - `win_start = round(0.20 × hold_cycles)`, `win_step = floor(0.55 × hold_cycles / (N - 1))`.
3. **Quy tắc tính mẫu đúng / sai (`A3`):**
   - **Dây đổi trạng thái:** mẫu khớp giá trị thắng cuộc cộng vào `right_samples`, mẫu ngược cộng vào `wrong_samples`.
   - **Dây đứng yên:** **không** cộng vào `right_samples`; nếu có mẫu lệch do xuyên âm (crosstalk) thì **chỉ cộng vào `wrong_samples`**.
4. **3 chế độ bảo vệ tầng PHY:**
   - **Glitch Reject:** Sau voting mà `(D_curr == D_prev && S_curr == S_prev)` → hủy cạnh giả (không tăng chỉ số bit), tăng `glitch_count`, tối đa **`DS_MAX_GLITCH_PER_BIT = 3`** lần/bit (vượt ngưỡng → `DS_ERR_GLITCH_FLOOD`).
   - **`DS_VIOLATION`:** Sau voting thấy cả 2 dây cùng đổi → hủy khung ngay, trả `DS_ERR_DS_VIOLATION`, **im lặng không phát ACK**.
   - **`IDLE_QUALIFY` (`T_idle_rearm`):** Sau mọi lỗi khung, Rx bắt buộc thấy `(1, 1)` liên tục tối thiểu **`min(80 µs, 2 × T_hold(R_old))`** rồi mới mở lại bộ bắt `SOF`, tránh bắt nhầm đuôi gói hỏng.

### 2.4. An toàn điện học bắt buộc
- **Không đấu `Push-Pull` ngược chiều:** Rx chỉ phát khi nhận khung hợp lệ trong hạn `T_rx_ack_deadline (400 µs)` và sau khoảng nghỉ `T_guard_rx`; im lặng tuyệt đối khi gặp bất kỳ lỗi nào.
- **Không nối chung `3V3`/`5V`** giữa hai board cùng cấp nguồn USB; chỉ nối chung **`GND`**.
- **Không nối trực tiếp logic 5 V** (Arduino Uno) vào GPIO 3.3 V của ESP32/ESP8266.
- **Kiểm tra chân runtime (`ds_hal_validate_pins`):** tự động từ chối chân trùng nhau, input-only (`GPIO 34–39` ESP32), Flash nội, USB/UART0, strapping nguy hiểm và `GPIO 16` trên ESP8266.

---

## 3. Bảng tốc độ, tham số định thời & bất biến kiểm chứng

### 3.1. Bảng cấu hình 12 tốc độ (`DS_RATE_TABLE[0..11]`)

*(Chu kỳ chuẩn tham chiếu ở `240 MHz`; khi gọi `ds_config_init(ds_hal_cpu_freq_mhz())`, thư viện tự scale `hold_cycles = round(hold_ns × MHz / 1000)` cho mọi tần số CPU `240 / 160 / 80 MHz`. **`vote_n`, `drive_low`, `max_payload`** tra từ bảng chung — không truyền trong header.)*

| `RATE_ID` | Tốc độ thô | `hold_ns` ($T_{\text{hold}}$) | Cycles @ 240 MHz (`start` / `step`) | `vote_n` (`thresh`) | `drive_low` | `max_payload` | `T_data_max` (transitions) | Dải dây mục tiêu |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **0 (Base)** | 25 kbps | 40,000 ns (40.00 µs) | 9600 (1920 / 660) | 9 (5) | `1` (5 mA) | **16 B** | **6.48 ms** (162 tr) | Mọi dây (mở phiên / hồi phục) |
| **1** | 50 kbps | 20,000 ns (20.00 µs) | 4800 (960 / 330) | 9 (5) | `1` (5 mA) | **16 B** | 3.24 ms (162 tr) | Dây rất dài (~20–30 m) |
| **2** | 80 kbps | 12,500 ns (12.50 µs) | 3000 (600 / 206) | 9 (5) | `1` (5 mA) | **16 B** | 2.03 ms (162 tr) | Dây dài (~10–20 m) |
| **3** | 125 kbps | 8,000 ns (8.00 µs) | 1920 (384 / 132) | 9 (5) | `1` (5 mA) | **16 B** | 1.30 ms (162 tr) | Dây dài (~5–10 m) / Trần ESP8266 |
| **4** | 200 kbps | 5,000 ns (5.00 µs) | 1200 (240 / 82) | 9 (5) | `1` (5 mA) | **16 B** | 0.81 ms (162 tr) | Dây trung bình (~3–5 m) |
| **5** | 300 kbps | 3,333 ns (3.33 µs) | 800 (160 / 55) | 9 (5) | `1` (5 mA) | **16 B** | 0.54 ms (162 tr) | Dây trung bình (~2–3 m) |
| **6** | 400 kbps | 2,500 ns (2.50 µs) | 600 (120 / 41) | 9 (5) | `0` (20 mA) | **32 B** | 0.725 ms (290 tr) | Dây ngắn–TB (~1–2 m) |
| **7** | 500 kbps | 2,000 ns (2.00 µs) | 480 (96 / 33) | 9 (5) | `0` (20 mA) | **32 B** | 0.580 ms (290 tr) | Dây ngắn (~0.5–1 m) |
| **8** | 667 kbps | 1,500 ns (1.50 µs) | 360 (72 / 33) | 7 (4) | `0` (20 mA) | **32 B** | 0.435 ms (290 tr) | Dây ngắn (~0.3–0.5 m) |
| **9** | 833 kbps | 1,200 ns (1.20 µs) | 288 (58 / 39) | 5 (3) | `0` (20 mA) | **64 B** | 0.655 ms (546 tr) | Dây 10–30 cm / Trần ESP32-C3 |
| **10** | 1.11 Mbps | 900 ns (0.90 µs) | 216 (43 / 29) | 5 (3) | `0` (20 mA) | **64 B** | 0.491 ms (546 tr) | Dây ngắn 10–20 cm (240 MHz) |
| **11** | 1.67 Mbps | 600 ns (0.60 µs) | 144 (29 / 39) | 3 (2) | `0` (20 mA) | **64 B** | 0.328 ms (546 tr) | Dây cực ngắn ~10 cm (240 MHz) |

> *Số transition của 1 khung = `SOF(1) + (2 + LEN + 2) × 8 + STOP(1) = 34 + 8 × LEN`; khung `ACK (3 B)` cố định `26 transitions` (`1.04 ms` ở `RATE 0`, `15.6 µs` ở `RATE 11`).*

### 3.2. Toàn bộ 21 tham số định thời & timeout (`ds_config_priv.h`)

| Hằng số | Giá trị | Công thức / Ý nghĩa |
| :--- | :---: | :--- |
| `DS_T_WAKE_US` | `150 µs` | Độ rộng xung kéo `(0,0)` để phát `Wake` |
| `DS_T_WAKE_MIN_VALID_US` | `80 µs` | Độ rộng tối thiểu để Rx công nhận `Wake` (tách biệt với `SOF ≤ 40 µs`) |
| `DS_T_WAKE_GAP_US` | `200 µs` | Khoảng nghỉ `IDLE` sau `Wake` trước khi phát `CTRL_SYNC` |
| `DS_T_BIT_TIMEOUT_US` | `200 µs` | Giới hạn chờ cạnh bit tiếp theo (`5 × T_hold(0)`) |
| `DS_T_IDLE_REARM_MAX_US` | `80 µs` | Trần của `T_idle_rearm(R) = min(80 µs, 2 × T_hold(R))` |
| `DS_MAX_GLITCH_PER_BIT` | `3` | Số gai giả liên tiếp tối đa trong 1 bit trước khi báo `DS_ERR_GLITCH_FLOOD` |
| `DS_GLITCH_WARN_THRESH` | `2` | (`C4`) Số gai/khung tối thiểu để bật cờ `GLITCH_WARN` (chặn tăng tốc) |
| `DS_T_GUARD_RX_MIN_US` | `15 µs` | `T_guard_rx(R) = max(15 µs, 4 × T_hold(R))` (tối đa `160 µs` ở `RATE 0`) |
| `DS_T_GUARD_TX_MIN_US` | `20 µs` | `T_guard_tx(R) = max(20 µs, 4 × T_hold(R))` (tối đa `160 µs` ở `RATE 0`) |
| `DS_T_RX_ACK_DEADLINE_US` | `400 µs` | Quá mốc này sau `STOP` của `DATA`, Rx hủy không phát `ACK` (`DEADLINE_MISS`) |
| `DS_T_TX_ACK_TIMEOUT_US` | `500 µs` | Hạn Tx chờ `SOF` của gói `ACK` |
| `DS_T_RX_COMMIT_US` | `800 µs` | Cửa sổ Rx chờ `SOF` ở `R_new` trong trạng thái `TRIAL` trước khi Auto-Revert |
| `DS_T_TX_RETRY_WAIT_SAME_US` | `1700 µs` | Độ trễ chờ của Tx trước khi retry khi **không** đổi tốc độ |
| `DS_T_TX_RETRY_WAIT_SWITCH_US` | `2600 µs` | Độ trễ chờ của Tx trước khi retry khi vừa đề nghị đổi tốc độ (`R_new != R_old`) |
| `DS_MAX_RETRIES` | `3` | Tổng tối đa **4 lần phát** (`1` lần đầu + `3` lần retry) trước khi rơi về `RATE 0` |
| `DS_T_RX_FALLBACK_BASE_MS` | `50 ms` | Rx im lặng quá mốc này ở `R_old > 0` → tự lùi về `RATE 0` (`RX_WAIT_BASE_RECOVERY`) |
| `DS_T_TX_RE_WAKE_DELAY_MS` | `65 ms` | Thời gian Tx nghỉ trước khi phát lại `Wake + CTRL_SYNC` ở `RATE 0` (`> 50 ms`) |
| `DS_T_SYNC_PERIOD_MS` | `100 ms` | Chu kỳ Tx lặp `Wake + CTRL_SYNC` khi chưa nhận được `CTRL_ACK` |
| `DS_T_SYNC_WAIT_MS` | `100 ms` | Hạn Rx chờ `CTRL_SYNC` sau `Wake` trước khi chốt `FALSE_WAKE` về `RX_IDLE` |
| `DS_T_RX_EOF_LINGER_MS` | `10 ms` | Cửa sổ Rx giữ sau `DATA_EOF` để đón `DATA_EOF` trùng và `CTRL_STATS` |
| `DS_T_RX_SESSION_TIMEOUT_MS` | `2000 ms` | Hạn Rx chờ ở `RATE 0` trước khi chốt phiên lỗi `DS_ERR_TIMEOUT_SESSION` |
| `DS_T_TX_SESSION_ABORT_MS` | `3000 ms` | Hạn Tx hủy phiên hữu hạn khi mất kết nối hoàn toàn (`DS_ERR_LINK_LOST`) |

### 3.3. Năm bất biến an toàn định thời (`ds_config_verify_invariants()` — `B5`)

Mọi tốc độ `R ∈ [0..11]` bắt buộc thỏa mãn đồng thời:
1. **Không xung đột ACK:** `T_guard_rx(R) ≤ T_rx_ack_deadline (400 µs) < T_tx_ack_timeout (500 µs)`
2. **Đủ thời gian commit Trial:** `T_guard_tx(R) < T_rx_commit (800 µs)`
3. **Đủ khoảng trống tránh đâm vào ACK trễ khi retry:**
   - Cùng rate: `T_rx_ack_deadline + T_ack_max(R) < T_tx_retry_wait_same (1700 µs)`
   - Đổi rate: `T_rx_ack_deadline + T_ack_max(R) + T_rx_commit < T_tx_retry_wait_switch (2600 µs)`
4. **Hội tụ trước fallback:** `4 × (T_data_max(R) + T_tx_retry_wait_switch) < T_rx_fallback_base (50 ms)`
5. **Đủ cửa sổ `EOF_LINGER`:** `T_tx_retry_wait_same + T_data_max(R) < T_rx_eof_linger (10 ms)` và `T_ctrl_stats_max(0) + T_guard_tx(0) = 4.40 ms < 10 ms`.
6. **Thứ tự Wake & Timeout phiên:** `T_hold(0) (40 µs) < T_wake_min_valid (80 µs) < T_wake (150 µs)`, `50 ms < 65 ms`, `2000 ms < 3000 ms`.

---

## 4. Đặc tả khung truyền, gói điều khiển, CRC & ví dụ byte-by-byte

### 4.1. Khung `DATA` / `DATA_EOF` / `CTRL` (Tx → Rx, `4 .. 68 byte`)

```text
+---------+---------+---------------------------+-----------------+
|  HDR0   |  HDR1   |     PAYLOAD (0..64 B)     |  CRC-16 (BE)    |
|  (1 B)  |  (1 B)  |  [<= max_payload(R_old)]  |  (2 B, MSB..LSB)|
+---------+---------+---------------------------+-----------------+
```

- **`HDR0` (1 byte):**
  - `bit[7]` — **`SEQ`**: số thứ tự luân phiên `0 / 1` (Stop-and-Wait).
  - `bit[6:0]` — **`LEN`**: số byte payload (`0..64`), bắt buộc `≤ max_payload(R_old)`.
- **`HDR1` (1 byte):**
  - `bit[7:6]` — **`TYPE`**: `00` = `DS_TYPE_DATA`, `01` = `DS_TYPE_DATA_EOF`, `10` = `DS_TYPE_CTRL`.
  - `bit[5]` — **`RETRY`**: `0` = lần phát đầu, `1` = phát lại.
  - `bit[4]` — **`RSVD`**: cố định `0`.
  - `bit[3:0]` — **`RATE_ID`**: `0..11` — tốc độ mục tiêu **`R_new`** cho khung `ACK` phản hồi và khung `DATA` kế tiếp *(trên `DATA_EOF` luôn khóa `RATE_ID = R_old`)*.
- **`CRC-16-CCITT` (2 byte Big-Endian):** tính trên `[HDR0, HDR1, PAYLOAD[0..LEN-1]]`.

### 4.2. Khung `ACK` (Rx → Tx, cố định `3 byte`)

```text
+------------+--------------+----------+
|   ACTRL    |  CH_QUALITY  |  CRC-8   |
|   (1 B)    |    (1 B)     |  (1 B)   |
+------------+--------------+----------+
```

- **`ACTRL` (1 byte):**
  - `bit[7:6]` — **`ATYPE`**: `00` = `DS_ATYPE_ACK`, `01` = `DS_ATYPE_DONE` (báo phiên `session_id` đã hoàn tất), `10` = `DS_ATYPE_CTRL_ACK` (phản hồi `CTRL_SYNC`).
  - `bit[5]` — **`ACK_SEQ`**: xác nhận `SEQ` vừa nhận (với `CTRL_ACK`, trả **`expected_seq`** hiện tại của Rx để Tx đồng bộ lại khi re-slice).
  - `bit[4]` — **`DUP_FLAG`**: `1` nếu là khung trùng `SEQ` hoặc nối tiếp phiên đã mở.
  - `bit[3:0]` — **`CUR_RATE_ECHO`**: xác nhận tốc độ mà Rx vừa dùng để phát gói `ACK` này (`R_new` nếu đổi tốc độ, hoặc `R_old`).
- **`CH_QUALITY` (1 byte — `A3, C4`):**
  - `bit[7]` — **`GLITCH_WARN`**: `1` khi `glitch_count >= 2` (`DS_GLITCH_WARN_THRESH`).
  - `bit[6:0]` — **`ERR_RATIO_PCT`**: `0..100`, tính bằng `min(100, (wrong_samples × 100) / right_samples)` (hoặc `100` nếu `right == 0 && wrong > 0`).
- **`CRC-8-AUTOSAR` (1 byte):** tính trên `[ACTRL, CH_QUALITY]`.

### 4.3. Hai gói điều khiển (`TYPE = DS_TYPE_CTRL`)

| Gói | `opcode` (`payload[0]`) | `LEN` | Cấu trúc payload (Little-Endian cho `uint32`) | Vai trò |
| :--- | :---: | :---: | :--- | :--- |
| **`CTRL_SYNC`** | `0x01` | `8 B` | `[0x01, session_id(1B), pattern_id(1B), tx_seq(1B), total_bytes(4B LE)]` | Mở phiên mới, nối tiếp phiên sau fallback `RATE 0`, hoặc xác nhận phiên đã xong (`DS_ATYPE_DONE`) |
| **`CTRL_STATS`** | `0x03` | `9 B` | `[0x03, total_tx_frames(4B LE), global_crc32(4B LE)]` | Gửi 1 chiều ở `R_old` ngay sau `ACK` cuối (nằm trong `RX_EOF_LINGER = 10 ms`) để Rx tính Raw PDR & kiểm tra CRC-32 |

### 4.4. Chuẩn CRC & vector kiểm chứng (`"123456789"`)

| Thuật toán | Đa thức | Init | XorOut | Kết quả trên `"123456789"` |
| :--- | :---: | :---: | :---: | :---: |
| **CRC-16-CCITT** | `0x1021` (MSB-first) | `0xFFFF` | `0x0000` | **`0x29B1`** |
| **CRC-8-AUTOSAR** | `0x2F` (MSB-first) | `0xFF` | `0xFF` | **`0xDF`** |
| **CRC-32 IEEE** | `0xEDB88320` (reflected) | `0x00000000` (`esp_rom_crc32_le`) | chuẩn IEEE | **`0xCBF43926`** |

### 4.5. Ví dụ khung thực tế từng byte (đã tính CRC chính xác)

1. **`CTRL_SYNC` mở phiên `session_id = 1`, `pattern_id = 0`, `tx_seq = 0`, `total_bytes = 4096 (0x00001000)` ở `RATE 0` (`12 B`, `98 tr`):**
   - `HDR0 = 0x08` (`SEQ=0, LEN=8`), `HDR1 = 0x80` (`TYPE=CTRL(2), RETRY=0, RATE=0`)
   - `PAYLOAD = 01 01 00 00 00 10 00 00`
   - `CRC-16 = A8 11` → Khung hoàn chỉnh: **`08 80 01 01 00 00 00 10 00 00 A8 11`**
2. **`DATA` mang 4 byte `"TEST"` (`54 45 53 54`), `SEQ = 0`, yêu cầu nâng lên `RATE 1` (`8 B`, `66 tr`):**
   - `HDR0 = 0x04` (`SEQ=0, LEN=4`), `HDR1 = 0x01` (`TYPE=DATA(0), RETRY=0, RATE=1`)
   - `CRC-16 = AA EA` → Khung hoàn chỉnh: **`04 01 54 45 53 54 AA EA`**
3. **`ACK` phản hồi ở `RATE 1` (`ATYPE = ACK`, `ACK_SEQ = 0`, `DUP = 0`, `ECHO = 1`, `GLITCH = 0`, `ERR = 0%`, `3 B`, `26 tr`):**
   - `ACTRL = 0x01`, `CH_QUALITY = 0x00`, `CRC-8 = AE` → Khung hoàn chỉnh: **`01 00 AE`**
4. **`CTRL_STATS` cuối phiên (`total_tx_frames = 256`, `global_crc32 = 0xE0E11C5A`) gửi ở `RATE 3` (`13 B`, `106 tr`):**
   - `HDR0 = 0x09`, `HDR1 = 0x83`, `PAYLOAD = 03 00 01 00 00 5A 1C E1 E0`, `CRC-16 = 9B 29`
   - Khung hoàn chỉnh: **`09 83 03 00 01 00 00 5A 1C E1 E0 9B 29`**

---

## 5. Thuật toán thích nghi tốc độ & máy trạng thái Tx / Rx

### 5.1. Thuật toán thích nghi Hysteresis 3 vùng (`ds_adapt.c`)
- **Tham số cố định:** `DS_ADAPT_TH_UP_PCT = 3%`, `DS_ADAPT_TH_DOWN_PCT = 15%`, `DS_ADAPT_K_UP_FAST = 2`, `DS_ADAPT_COOLDOWN = 12`.
- **Quyết định sau mỗi `ACK` hợp lệ (`ds_adapt_on_ack`):**
  - **Vùng xấu (`err_ratio_pct > 15%`):** giảm ngay `next_rate = max(0, cur_rate - 1)`, xóa `good_streak = 0`, đặt `cooldown_cnt = 12`.
  - **Vùng cảnh báo (`glitch_warn == 1` hoặc `3% ≤ err_ratio_pct ≤ 15%`):** giữ nguyên `next_rate = cur_rate`, xóa `good_streak = 0`.
  - **Vùng tốt (`err_ratio_pct < 3%` và `glitch_warn == 0`):** nếu `cooldown_cnt > 0` thì giảm `cooldown_cnt--`; ngược lại tăng `good_streak++`, đủ **`2` gói liên tiếp** (và `cur_rate < max_rate`) thì đề nghị `next_rate = cur_rate + 1` và reset `good_streak = 0`.
- **Khi timeout / hỏng ACK (`ds_adapt_on_timeout`):** nếu đang thử nâng tốc (`next_rate > cur_rate`) → chỉ hủy nâng tốc về `cur_rate`; ngược lại giảm `cur_rate--` (nếu `> 0`); luôn đặt `cooldown_cnt = 12`.
- **Cơ chế đổi tốc độ an toàn (2 pha — Trial / Commit):**
  1. Tx phát khung `DATA` ở **`R_old`** mang `HDR1.RATE_ID = R_new` (`!= R_old`).
  2. Rx nhận xong ở `R_old`, đổi sang **`R_new`**, gửi `ACK(CUR_RATE_ECHO = R_new)` rồi vào **`RX_STATE_WAIT_DATA_TRIAL`** chờ `SOF` kế tiếp tối đa `T_rx_commit (800 µs)`.
  3. Tx nhận được `ACK` ở `R_new` → chốt `R_old = R_new` (`ds_adapt_on_rate_commit`) và phát khung kế tiếp sau `T_guard_tx(R_new)`. Rx thấy `SOF` trong `800 µs` → chốt `R_old = R_new`; quá `800 µs` → **Auto-Revert** về `R_old`.
  4. Gói **`DATA_EOF`** luôn khóa `HDR1.RATE_ID = R_old` (không đổi tốc độ ở gói cuối).

### 5.2. Máy trạng thái Tx (`ds_tx_state_t`)

| Trạng thái | Hành động chính | Chuyển trạng thái |
| :--- | :--- | :--- |
| `TX_STATE_IDLE` | Chân ở `INPUT + PULL-UP`, chờ lệnh gửi | Nhận `send_buf`/`send_stream` → `TX_STATE_WAKE_SYNC` |
| `TX_STATE_WAKE_SYNC` | Ở `RATE 0`, phát `Wake (150 µs)` + nghỉ `200 µs` + gửi `CTRL_SYNC`, đợi `CTRL_ACK` (`500 µs`) | Nhận `CTRL_ACK` → đồng bộ `offset` theo `ack_seq` → `TX_STATE_SEND_DATA`; nhận `DS_ATYPE_DONE` → `TX_STATE_DONE`; lỗi → lặp mỗi `100 ms`; quá `3000 ms` → `DS_ERR_LINK_LOST` |
| `TX_STATE_SEND_DATA` | Cắt payload `≤ max_payload(R_old)` từ `offset`, đóng gói `DATA`/`DATA_EOF` (mang `R_new`), phát ở `R_old` | Sau `STOP` & nhả bus → `TX_STATE_WAIT_ACK` |
| `TX_STATE_WAIT_ACK` | Chờ `SOF` tối đa `500 µs`, thu `ACK (3 B)` ở `R_new`, kiểm tra `CRC-8` + `ACK_SEQ` + `CUR_RATE_ECHO` | `ACK` hợp lệ → commit `offset`, cập nhật `ds_adapt`; nếu là `DATA_EOF` → gửi `CTRL_STATS` ở `R_old` → `TX_STATE_DONE`, ngược lại chờ `T_guard_tx` → `TX_STATE_SEND_DATA`; lỗi/timeout → `TX_STATE_RETRY_WAIT` |
| `TX_STATE_RETRY_WAIT` | Gọi `ds_adapt_on_timeout()`, đợi đủ `1700 µs` (cùng rate) hoặc `2600 µs` (vừa đổi rate) | Còn `retries < 3` → phát lại gói cũ (`RETRY=1, RATE_ID=R_old`); đủ 4 lần fail → `TX_STATE_RECOVER_BASE` |
| `TX_STATE_RECOVER_BASE` | Nghỉ `T_tx_re_wake_delay (65 ms)`, hạ `R_old = 0`, reset `ds_adapt` | Hết `65 ms` (và chưa quá `3000 ms`) → `TX_STATE_WAKE_SYNC` |
| `TX_STATE_DONE` | Đảm bảo nhả bus `INPUT + PULL-UP`, trả `DS_OK` và `ds_tx_stats_t` | → `TX_STATE_IDLE` |

### 5.3. Máy trạng thái Rx (`ds_rx_state_t`)

| Trạng thái | Hành động chính | Chuyển trạng thái |
| :--- | :--- | :--- |
| `RX_STATE_IDLE` | Ngủ chờ Wake IRQ (`wait_wake_ms`), debounce `(0,0) ≥ 80 µs` rồi `(1,1)` | Hợp lệ → ghi `t_wake_cand` → `RX_STATE_WAIT_SYNC`; hết `wait_wake_ms` → trả `DS_ERR_TIMEOUT_WAKE` |
| `RX_STATE_WAIT_SYNC` | Ở `RATE 0`, chờ `CTRL_SYNC` tối đa `100 ms` | `session_id` mới → reset stats, `t_wake = t_wake_cand`, gửi `CTRL_ACK(0, dup=0)` → `RX_STATE_WAIT_DATA`; trùng & đang chạy → giữ stats, gửi `CTRL_ACK(expected_seq, dup=1)` → `RX_STATE_WAIT_DATA`; trùng & đã xong → gửi `ACK(DS_ATYPE_DONE)` → `RX_STATE_IDLE`; timeout → `FALSE_WAKE` → `RX_STATE_IDLE` |
| `RX_STATE_WAIT_DATA` | Thu khung D-S ở `R_old` (bọc critical section); kiểm tra `CRC-16` & `LEN` | `DATA`/`DATA_EOF` hợp lệ → `RX_STATE_SEND_ACK`; `DS_ERR_WAKE_DETECTED` → hạ `RATE 0` → `RX_STATE_WAIT_SYNC`; lỗi khung → im lặng + `IDLE_QUALIFY`; im lặng quá `50 ms` (`R_old > 0`) → `RX_STATE_WAIT_BASE_RECOVERY`; quá `2000 ms` → `DS_ERR_TIMEOUT_SESSION` |
| `RX_STATE_SEND_ACK` | Nếu `DATA` mới: gọi `on_payload_cb`, cập nhật `global_crc32` (`DATA_EOF` chốt `t_end`). Kiểm tra `deadline < 400 µs`, đợi `T_guard_rx`, phát `ACK` ở `R_new` | Quá `400 µs` → hủy `ACK` (`DEADLINE_MISS`); gửi xong `DATA_EOF` → `RX_STATE_EOF_LINGER`; `R_new != R_old` → `RX_STATE_WAIT_DATA_TRIAL`; ngược lại → `RX_STATE_WAIT_DATA` |
| `RX_STATE_WAIT_DATA_TRIAL` | Chờ `SOF` kế tiếp ở `R_new` tối đa `T_rx_commit (800 µs)` | Thấy `SOF` → chốt `R_old = R_new` → xử lý như `RX_STATE_WAIT_DATA`; hết `800 µs` → **Auto-Revert `R_old`** (`TRIAL_REVERT`) → `RX_STATE_WAIT_DATA` |
| `RX_STATE_WAIT_BASE_RECOVERY` | Ở `RATE 0` (giữ `expected_seq` & stats), chờ `Wake + CTRL_SYNC` tối đa `2000 ms` | Nhận `CTRL_SYNC` → trả `CTRL_ACK` → `RX_STATE_WAIT_DATA`; quá `2000 ms` → `DS_ERR_TIMEOUT_SESSION` |
| `RX_STATE_EOF_LINGER` | Giữ `INPUT + PULL-UP` trong `10 ms` sau `ACK` cuối | Nhận `CTRL_STATS` → lưu `reported_tx_frames`/`reported_tx_crc32` → trả `DS_OK`; nhận `DATA_EOF` trùng → gửi lại `ACK(dup=1)` (không sửa `t_end`); nhận `CTRL_SYNC` phiên mới → `RX_STATE_WAIT_DATA`; hết `10 ms` → trả `DS_OK` |

---

## 6. Toàn bộ các kịch bản truyền có thể (`S1–S4` & `A1–D4`)

### 6.1. Nhóm kịch bản chuẩn (Normal Operation — `S1–S4`)

- **S1 — Phiên đa khung đầy đủ có thích nghi tốc độ (Happy Path):**
  ```text
  Tx (R=0) : [Wake 150µs][gap 200µs][CTRL_SYNC] ──>         [DATA#0 R0->R0] ──>         [DATA#1 R0->R1] ──>        [DATA#2 ở R1] ... [DATA_EOF ở Rk] ──>         [CTRL_STATS ở Rk]
  Rx (R=0) : [IRQ>=80µs, t_wake]    [CTRL_ACK(0)] <──       [t_data_start, ACK(R0)] <── [ACK ở R1 + TRIAL] <──     [Commit R1]   ... [Chốt t_end, ACK] <──       [Lưu stats -> DS_OK]
  ```
- **S2 — Payload cực ngắn (`1 B`, `≤ 16 B`) hoặc kích thước lẻ (`1001 B`):**
  - Khi `total_bytes ≤ 16 B`, gói đầu tiên đồng thời là `DATA_EOF` (`RATE_ID = 0`, không thử tăng tốc).
  - Khi `total_bytes` không chia hết cho `max_payload` (ví dụ `1001 B`), gói cuối mang đúng phần dư và đánh dấu `DS_TYPE_DATA_EOF`; Rx kiểm tra `valid_unique_payload_bytes == expected_total_bytes` và `CRC-32`.
- **S3 — Truyền bán song công 2 chiều xen kẽ trên cùng 1 cặp dây (ví dụ ESP32-C3 ↔ ESP8266):**
  - Mọi phiên kết thúc đều trả chân về `INPUT + PULL-UP`. Bên A hoàn tất `ds_send()` rồi chuyển sang `ds_receive()`; bên B hoàn tất `ds_receive()` rồi chuyển sang `ds_send()`. Facade `ds_proto.h` tự động `deinit` vai trò cũ và `init` vai trò mới an toàn, không xung đột ISR.
- **S4 — Truyền song song 2 nhân trên cùng 1 board ESP32-WROOM-32:**
  - Core 0 giữ `ds_tx_handle_t` (`GPIO 18, 19`), Core 1 giữ `ds_rx_handle_t` (`GPIO 25, 26`), nối 2 dây vật lý ngoài. Không có biến toàn cục hay mutex dùng chung giữa hai handle; truy cập thanh ghi hoàn toàn atomic (`W1TS/W1TC`).

### 6.2. Nhóm A — Lỗi tầng PHY & khung dữ liệu (`A1–A4`)
- **Case A1 — `DATA` hỏng `CRC-16` / `DS_VIOLATION` / `BAD_LEN` / `GLITCH_FLOOD`:** Rx tăng bộ đếm lỗi, im lặng không phát `ACK`, chạy `IDLE_QUALIFY`. Tx hết `500 µs` gọi `ds_adapt_on_timeout()`, đợi đủ `1700 µs` phát lại đúng gói cũ (`RETRY = 1, RATE_ID = R_old`). → **0 mất, 0 lặp**.
- **Case A2 — `Bit Slip` hoặc `Wake` đến bất ngờ:** Dư/sót bit bị bắt bởi `T_bit_timeout (200 µs)`, `TIMEOUT_STOP` hoặc `BAD_CRC` rồi retry như A1. Nếu `(0,0)` giữ `≥ 80 µs` khi Rx đang chờ `SOF` → `DS_ERR_WAKE_DETECTED` (không tính `DS_VIOLATION`), hạ ngay về `RATE 0` đón `CTRL_SYNC`.
- **Case A3 — Mất / hỏng `ACK` (cùng rate):** Tx timeout `500 µs` hoặc lỗi `CRC-8`/`BAD_ECHO`, đợi `1700 µs` phát lại gói cũ. Rx thấy trùng `SEQ` → **không** gọi lại `on_payload_cb` / không cộng `global_crc32`, bật `DUP_FLAG = 1` và gửi lại `ACK`. → **0 mất, 0 lặp**.
- **Case A4 — Rx trễ hạn `DEADLINE_MISS` (`≥ 400 µs`):** Trước khi giành bus gửi `ACK`, nếu `now - t_frame_end_us ≥ 400 µs`, Rx chủ động hủy gửi `ACK`, giữ `INPUT + PULL-UP`, ghi trace `DS_EV_RX_DEADLINE_MISS`. Tx timeout `500 µs` và retry sạch (0% xung đột bus).

### 6.3. Nhóm B — Lỗi trong quá trình đổi tốc độ (`B1–B3`)
- **Case B1 — `DATA` tới Rx OK, nhưng `ACK` phát ở `R_new` bị mất/hỏng:**
  ```text
  Tx (R_old -> R_new): [DATA(RATE_ID=R_new) ở R_old] -> [Chờ ACK ở R_new: 500µs TO] --(chờ tới 2600µs)--> [RETRY DATA(RATE_ID=R_old) ở R_old]
  Rx (R_old -> TRIAL): [DATA OK] -> [ACK ở R_new (mất)] -> [Chờ SOF ở R_new: 800µs] -> [Auto-Revert R_old] ┘
  ```
- **Case B2 — `DATA` mang `RATE_ID = R_new` bị mất trước khi tới Rx:** Rx vẫn ở `R_old`. Tx chờ `2600 µs`, hủy `R_new`, bật `cooldown = 12`, phát lại ở `R_old`.
- **Case B3 — `ACK` ở `R_new` tới Tx OK (Tx chốt `R_new`), nhưng `DATA` kế tiếp ở `R_new` bị hỏng hoặc mất `SOF`:**
  - Nếu Rx vẫn bắt được `SOF` trong `800 µs` nhưng gói lỗi CRC → Rx chốt `R_new` rồi retry như Case A1.
  - Nếu Rx bỏ lỡ `SOF` trong `800 µs` → Rx Auto-Revert về `R_old` (lệch rate), Tx fail đủ 4 lần ở `R_new` → Tx nghỉ `65 ms`, Rx rơi về `RATE 0` sau `50 ms` → cả hai hội tụ tại `RATE 0` qua `CTRL_SYNC` và re-slice `16 B` (**Case C1**). → **0 mất, 0 lặp**.

### 6.4. Nhóm C — Đứt dây / rút dây / đổi dây sống giữa chừng (`C1–C3`)
- **Case C1 — Đứt 2 dây `< 2000 ms` hoặc đổi nóng dây ngắn (`64 B`) → dây dài (`16 B`):**
  ```text
  t = 0 ms     : Rút dây giữa phiên
  t ≈ 0.2 ms   : Rx dính T_bit_timeout (200 µs) -> hủy khung, im lặng, IDLE_QUALIFY
  t ≈ 10 ms    : Tx fail đủ 4 lần trên R_old -> vào TX_STATE_RECOVER_BASE
  t = 50 ms    : Rx hết T_rx_fallback_base -> hạ R_old = 0 (giữ nguyên expected_seq & stats!)
  t = 75 ms    : Tx hết 65 ms -> hạ RATE 0, lặp phát [Wake + CTRL_SYNC] mỗi 100 ms
  t = cắm lại  : Contact bounce bị lọc bởi debounce (>=80µs) + CRC-16 + IDLE_QUALIFY
                 -> Rx trả CTRL_ACK(ack_seq = expected_seq, dup = 1)
                 -> Quy tắc C1 Re-slice: nếu ack_seq != tx_seq thì commit offset += last_len;
                    sau đó cắt gói mới 16 B từ byte offset -> tự leo lại tốc độ tối ưu cho dây mới!
  ```
- **Case C2 — Đứt 1 trong 2 dây (`D` hoặc `S`):** Dây đứt bị pull-up kéo cố định `1`. Đang giữa khung, Rx dính `200 µs` timeout và ghi `DS_ERR_WIRE_OPEN_D` / `DS_ERR_WIRE_OPEN_S`. Lúc `IDLE`, vì `Wake`/`SOF` cần `(0,0)` nên không kích giả. Cắm lại `< 2 s` → phục hồi như C1; `> 2 s` → kết thúc như C3.
- **Case C3 — Đứt dây dài hạn (`> 2000 ms`):** Rx hết `2000 ms` → trả `DS_ERR_TIMEOUT_SESSION`, in thống kê `INCOMPLETE`, về `RX_IDLE`. Tx lặp `Wake + CTRL_SYNC` tới hết `3000 ms` → trả `DS_ERR_LINK_LOST`, về `TX_IDLE`. Phiên tiếp theo với `session_id` mới bắt tay sạch 100%.

### 6.5. Nhóm D — Đầu phiên, cuối phiên & hệ thống MCU (`D1–D4`)
- **Case D1 — `False Wake` (nhiễu EMI trên dây dài lúc `IDLE`):** Xung `< 80 µs` bị lọc ngay ở tầng debounce; xung `≥ 80 µs` không kèm `CTRL_SYNC` tự hủy sau `100 ms`, ghi `DS_EV_RX_FALSE_WAKE`, quay về `RX_IDLE`.
- **Case D2 — Mất `ACK` cuối của gói `DATA_EOF` (1 lần hoặc cả 4 lần):**
  - Mất 1–3 lần: Tx phát lại `DATA_EOF` trong cửa sổ `RX_EOF_LINGER (10 ms)` → Rx gửi lại `ACK(dup=1)` và **không sửa `t_end_us`**.
  - Mất cả 4 lần (Rx đã về `RX_IDLE`, `65 ms` sau Tx gửi `Wake + CTRL_SYNC` cùng `session_id`): Rx đối chiếu `session_id == last_session_id && last_session_done == 1` → trả **`ACK(ATYPE = DS_ATYPE_DONE)`** để Tx kết thúc sạch ngay lập tức thay vì chờ tới `3000 ms`.
- **Case D3 — Boot / Init Race giữa hai nhân / hai board:** Cả hai đưa chân về `INPUT + PULL-UP` khi khởi động; Tx lặp `Wake + CTRL_SYNC` mỗi `100 ms` cho đến khi Rx sẵn sàng.
- **Case D4 — Phòng chống Watchdog (TWDT/IWDT) & kẹt `OUTPUT`:** Mọi nhánh thoát đi qua `cleanup:` nhả bus; `RX_IDLE` dùng semaphore/IRQ, `TX_RECOVER_BASE` dùng `sleep_ms` (`vTaskDelay`); Tx không khóa ngắt (`A1`), Rx khóa tối đa `6.48 ms` (`B4`), ESP8266 tự feed Soft WDT mỗi `20 ms` ngoài critical section.

### 6.6. Bảng tổng hợp 18 kịch bản

| ID | Kịch bản | Cơ chế xử lý chính | Thời gian phục hồi / hoàn tất | Dữ liệu ứng dụng |
| :---: | :--- | :--- | :---: | :--- |
| **S1** | Phiên đa khung thích nghi | Wake → `CTRL_SYNC` → `DATA`/`ACK` → `DATA_EOF` → `CTRL_STATS` | Theo kích thước & tốc độ | Toàn vẹn 100% |
| **S2** | Payload `1 B` / `≤ 16 B` / lẻ | Gói cuối đặt `DATA_EOF`, khóa `RATE_ID = R_old` | 1–N khung | Toàn vẹn 100% |
| **S3** | Bán song công 2 chiều xen kẽ | Nhả `INPUT + PULL-UP` cuối mỗi phiên; facade tự đổi vai trò | Ngay lập tức | Toàn vẹn 100% |
| **S4** | Dual-core ESP32-WROOM-32 | 2 handle độc lập, thanh ghi atomic `W1TS/W1TC` | Chạy song song | Toàn vẹn 100% |
| **A1** | `DATA` hỏng CRC/PHY | Rx im lặng + `IDLE_QUALIFY`; Tx retry `1700 µs` | `~1.7 ms` | 0 mất, 0 lặp |
| **A2** | `Bit Slip` / `Wake` bất ngờ | `T_bit_timeout (200 µs)` / `DS_ERR_WAKE_DETECTED` | `~1.7 ms` / tức thời | 0 mất, 0 lặp |
| **A3** | Mất / hỏng `ACK` (cùng rate) | Tx retry `1700 µs`; Rx trả `ACK(DUP=1)` | `~1.7 ms` | 0 mất, 0 lặp |
| **A4** | Rx trễ `≥ 400 µs` | `DEADLINE_MISS` hủy gửi `ACK`; Tx retry | `~1.7 ms` | 0 mất, 0 lặp |
| **B1** | Mất `ACK` ở `R_new` | Rx Auto-Revert `800 µs`; Tx retry `2600 µs` ở `R_old` | `~2.6 ms` | 0 mất, 0 lặp |
| **B2** | Mất `DATA` mang `R_new` | Tx retry `2600 µs`, hủy `R_new`, `cooldown = 12` | `~2.6 ms` | 0 mất, 0 lặp |
| **B3** | Lệch rate sau `ACK` OK | 4 lần fail → `50 ms`/`65 ms` → `RATE 0` + `C1` re-slice | `~2–75 ms` | 0 mất, 0 lặp |
| **C1** | Đứt 2 dây `< 2 s` / đổi dây nóng | Fallback `RATE 0` + `CTRL_SYNC` + `C1` re-slice `16 B` | `< 100–200 ms` sau cắm | 0 mất, 0 lặp |
| **C2** | Đứt 1 dây (`D` hoặc `S`) | `T_bit_timeout` → `WIRE_OPEN_D/S`; phục hồi như C1/C3 | Như C1 / C3 | 0 mất, 0 lặp (nếu `< 2 s`) |
| **C3** | Đứt dây dài hạn `> 2 s` | Rx `2000 ms` (`TIMEOUT_SESSION`), Tx `3000 ms` (`LINK_LOST`) | Sạch về `IDLE` | Chốt `INCOMPLETE` |
| **D1** | `False Wake` EMI | Debounce `≥ 80 µs` + `SYNC` timeout `100 ms` | `≤ 100 ms` | Hủy `t_wake_cand` |
| **D2** | Mất `ACK` cuối `DATA_EOF` | Linger `10 ms` (1–3 lần) / `DS_ATYPE_DONE` (4 lần) | `~1.7 ms` / `~65 ms` | 0 mất, giữ `t_end` |
| **D3** | Boot / Init Race | `INPUT + PULL-UP` + lặp `Wake/CTRL_SYNC` mỗi `100 ms` | `≤ 100–200 ms` | Mở phiên sạch |
| **D4** | Watchdog / kẹt `OUTPUT` | `cleanup:` nhả bus, Tx mở ngắt, Rx `≤ 6.48 ms` | Ngăn ngừa từ thiết kế | 0 reset, 0 contention |

---

## 7. Cơ chế đo lường thông lượng (Goodput) & Packet Drop Rate (PDR)

Tất cả phép đo được tích hợp **độc lập trong Rx** (không chia sẻ buffer với Tx), dùng bộ đếm thời gian `1 µs` (`ds_hal_time_us()`):

- **3 mốc thời gian:** `t_wake_us` (nhận `Wake` + `CTRL_SYNC` phiên mới), `t_data_start_us` (bắt đầu nhận gói `DATA` đầu tiên), `t_end_us` (chốt ngay khi `CRC-16` gói `DATA_EOF` hợp lệ, không thay đổi nếu gửi lại).
- **Công thức:**
  - **Effective Goodput (kbps):** `(valid_unique_payload_bytes × 8000) / (t_end_us - t_wake_us)`
  - **Steady-State Goodput (kbps):** `(valid_unique_payload_bytes × 8000) / (t_end_us - t_data_start_us)`
  - **Setup Time (µs):** `t_data_start_us - t_wake_us`
  - **Frame không bắt được SOF (`sync_miss`):** `reported_tx_frames - rx_valid - rx_crc_err - rx_phy_err`
  - **Raw Delivery Ratio (%):** `100 × rx_valid / reported_tx_frames` *(và Raw Drop Rate = `100 - Raw Delivery Ratio`)*
  - **App Packet Loss (%):** `0%` khi `valid_unique_payload_bytes == expected_total_bytes` và `global_crc32 == reported_tx_crc32`.
- **Quy tắc sinh dữ liệu kiểm thử (`C1`):** Bộ sinh payload (`main/bench_pattern.c`) **bắt buộc** tính theo **byte `offset` tuyệt đối** (không theo chỉ số gói), đảm bảo khớp 100% dù kích thước gói đổi giữa `64 B`, `32 B` và `16 B`.

---

## 8. Hướng dẫn sử dụng (Usage), tích hợp & port HAL

### 8.1. Tích hợp vào dự án ESP-IDF
1. Đặt thư mục `components/ds_proto/` vào thư mục `components/` của dự án.
2. Thêm `REQUIRES ds_proto` vào `main/CMakeLists.txt`:
   ```cmake
   idf_component_register(SRCS "main.c" INCLUDE_DIRS "." REQUIRES ds_proto)
   ```

### 8.2. Mức 1 — Sử dụng nhanh 1 dòng kiểu `Wire.h` (`ds_proto.h`)

**C (ESP-IDF):**
```c
#include "ds_proto.h"

ds_link_t wire;
ds_begin(&wire, 18, 19);               /* D=GPIO18, S=GPIO19 */
ds_send_str(&wire, "Hello DS!");       /* 1 dòng gửi */

char buf[128];
int n = ds_receive(&wire, buf, sizeof(buf) - 1U, 500U); /* >0 byte, 0 timeout, <0 lỗi */
if (n > 0) {
    buf[n] = '\0';
}
ds_end(&wire);                         /* Trả chân về INPUT + PULL-UP */
```

**C++ / Arduino:**
```cpp
#include "ds_proto.h"

DSWire wire;
wire.begin(18, 19);
wire.send("Hello DS!");
char buf[128];
int n = wire.receive(buf, sizeof(buf) - 1, 500);
```

*(Xem ví dụ dual-core hoàn chỉnh tại [examples/basic_usage/main.c](file:///c:/workspace/project_tf_protocol/examples/basic_usage/main.c). Với dual-core, khai báo 2 biến `ds_link_t` tách biệt cho Tx và Rx.)*

### 8.3. Mức 2 — Driver API đầy đủ (Streaming lớn, Dual-Core & Trace)

```c
#include "ds_tx.h"
#include "ds_rx.h"
#include "ds_diag.h"

/* Callback phía Tx: sinh dữ liệu theo byte offset tuyệt đối (bắt buộc cho C1 re-slice) */
static void fill_cb(uint32_t offset, uint8_t *dst, size_t len, void *ctx) {
    (void)ctx;
    for (size_t i = 0; i < len; i++) dst[i] = (uint8_t)((offset + (uint32_t)i) & 0xFFU);
}

/* Callback phía Rx: KHÔNG gọi printf/ESP_LOG trong callback để tránh trễ deadline 400 us */
static bool rx_cb(uint32_t offset, const uint8_t *src, size_t len, void *ctx) {
    uint8_t *buf = (uint8_t *)ctx;
    memcpy(&buf[offset], src, len);
    return true;
}

/* Khởi tạo & gửi stream 4096 B */
ds_tx_handle_t tx = NULL;
ds_tx_config_t tcfg = DS_TX_CONFIG_DEFAULT(18, 19);
tcfg.fill_payload_cb = fill_cb;
ds_tx_init(&tcfg, &tx);
ds_tx_stats_t tst = {0};
ds_tx_send_stream(tx, /*session_id=*/1U, /*pattern_id=*/2U, 4096U, &tst);

/* Trích xuất trace sự kiện nội bộ (256 slot gần nhất) */
char trace_txt[1024];
ds_diag_format_trace(ds_tx_get_trace(tx), trace_txt, sizeof(trace_txt), 16U);
```

### 8.4. Mức 3 — Tích hợp ESP8266 & Port HAL sang MCU khác
- **ESP8266 (Arduino CLI, 160 MHz):** Chạy `tools/esp8266_partner/sync_ds_proto.ps1` để đồng bộ nguồn + `ds_hal_esp8266.c`, sau đó biên dịch với `--fqbn esp8266:esp8266:nodemcuv2:xtal=160` (dùng `GPIO 4/D2` = `D`, `GPIO 5/D1` = `S`, không dùng `GPIO 16`).
- **Port sang MCU mới (STM32, RP2040, ...):** Chỉ cần hiện thực 1 file `components/ds_proto/src/hal/ds_hal_<mcu>.c` theo contract trong `src/hal/ds_hal.h` (pin safety, `port_init`/`deinit`, `bus_acquire_tx`/`release`/`set_opendrain`, atomic `read_pair`/`write_pair`, `crit_enter`/`exit`, `get_cycles`/`wait_until`/`delay_us`/`sleep_ms`/`time_us`, `wait_wake_irq`, `crc32_le`). Không cần sửa bất kỳ file logic nào trong `src/`.

---

## 9. Tham chiếu mã lỗi (`ds_err_t`) & cấu trúc thống kê

### 9.1. Toàn bộ 20 mã `ds_err_t`

| Mã lỗi | Nguyên nhân | Cách ứng dụng xử lý |
| :--- | :--- | :--- |
| `DS_OK` | Thành công | Tiếp tục bình thường |
| `DS_ERR_ARG` | Con trỏ `NULL`, chân âm/trùng hoặc tham số vượt giới hạn | Kiểm tra lại tham số gọi hàm |
| `DS_ERR_UNSAFE_PIN` | `ds_hal_validate_pins()` từ chối chân không an toàn (strapping, Flash, input-only, `GPIO 16` trên 8266) | Đổi sang cặp chân GPIO an toàn |
| `DS_ERR_NO_MEM` | Hết heap khi `init()` hoặc buffer nhận nhỏ hơn payload (`ds_receive`) | Tăng RAM / kích thước buffer |
| `DS_ERR_WAKE_DETECTED` | Nội bộ (`A2`): gặp xung Wake `≥ 80 µs` khi đang chờ SOF | Thư viện tự xử lý, hạ về `RATE 0` |
| `DS_ERR_TIMEOUT_WAKE` | Hết `wait_wake_ms` mà chưa có bên nào phát `Wake` | **Bình thường** trong vòng lặp Rx, tiếp tục gọi lại |
| `DS_ERR_TIMEOUT_SOF` | Không thấy `SOF` trong cửa sổ chờ (`ACK` hoặc `TRIAL`) | Thư viện tự retry / revert |
| `DS_ERR_TIMEOUT_BIT` | Quá `200 µs` không có cạnh chuyển tiếp theo | Kiểm tra dây đứt / tiếp xúc |
| `DS_ERR_TIMEOUT_STOP` | Thiếu ký hiệu `STOP (1,1)` sau bit cuối | Thư viện tự hủy khung & retry |
| `DS_ERR_TIMEOUT_SESSION` | Rx chờ quá `2000 ms` ở `RATE 0` không nhận được khung hợp lệ | Báo phiên `INCOMPLETE`, sẵn sàng phiên mới |
| `DS_ERR_LINK_LOST` | Tx mất kết nối hoàn toàn quá `3000 ms` | Kiểm tra kết nối vật lý / trạng thái Rx rồi thử lại |
| `DS_ERR_DS_VIOLATION` | Cả hai dây cùng đổi trạng thái trong thân khung | Nhiễu mạnh hoặc lỗi điện học; kiểm tra dây/GND |
| `DS_ERR_GLITCH_FLOOD` | Quá `3` gai giả liên tiếp trong cùng 1 bit | Nhiễu EMI cao; hạ tốc độ hoặc rút ngắn/xoắn dây |
| `DS_ERR_BAD_LEN` | `LEN > max_payload(R_old)` hoặc khung quá ngắn | Khung bị hỏng header; thư viện tự bỏ qua |
| `DS_ERR_BAD_CRC` | Sai `CRC-16` (DATA/CTRL) hoặc sai `CRC-8` (ACK) | Thư viện tự retry |
| `DS_ERR_BAD_ECHO` | `CUR_RATE_ECHO` hoặc `ACK_SEQ` không khớp | Thư viện tự retry |
| `DS_ERR_DEADLINE_MISS` | Rx xử lý quá `400 µs` nên chủ động hủy `ACK` | Giảm công việc trong `on_payload_cb` |
| `DS_ERR_MAX_RETRIES` | Thất bại cả 4 lần phát trên `R_old` | Thư viện tự chuyển sang `TX_STATE_RECOVER_BASE` |
| `DS_ERR_WIRE_OPEN_D` | Chẩn đoán: dây `D` kẹt mức cao (đứt dây `D`) | Kiểm tra dây `D` |
| `DS_ERR_WIRE_OPEN_S` | Chẩn đoán: dây `S` kẹt mức cao (đứt dây `S`) | Kiểm tra dây `S` |

### 9.2. Các trường chính của `ds_tx_stats_t` & `ds_rx_stats_t`
- **`ds_tx_stats_t`:** `total_tx_frames`, `retransmissions`, `ack_timeouts`, `link_recoveries`, `global_crc32`.
- **`ds_rx_stats_t`:** `t_wake_us`, `t_data_start_us`, `t_end_us`, `rx_valid`, `rx_crc_err`, `err_ds_violation`, `err_bit_timeout`, `err_bad_len`, `err_bad_stop`, `err_glitch_flood`, `err_glitch_total`, `unique_packets_ok`, `frames_dup`, `frames_payload_err`, `trial_reverts`, `base_fallbacks`, `rate_hist[12]`, `valid_unique_payload_bytes`, `global_crc32`, `has_tx_stats`, `reported_tx_frames`, `reported_tx_crc32`, `session_id`, `pattern_id`, `expected_total_bytes`.

---

## 10. Số liệu kiểm chứng thực tế tham chiếu

Đã biên dịch sạch **0 lỗi, 0 warning** (`-Wall -Wextra`) cho 3 target (`esp32c3`, `esp32`, `esp8266`) và kiểm chứng trực tiếp trên cặp phần cứng **`ESP32-C3 (GPIO 3,4) ↔ ESP8266EX (GPIO 4/D2, 5/D1)`**:

| Hạng mục kiểm chứng | Kết quả xác nhận |
| :--- | :--- |
| Stage 0 (`ST-03`, `UT-01..06`, `MK-01..06`) trên `ESP32-C3` | **13/13 PASS** (`passed=13 failed=0`) |
| `8266 → C3`, `4096 B` PRBS (`RATE 3`) | **72.52 kbps** eff / **74.52 kbps** ss, `0` retry, `100.00%` PDR, `0%` App Loss, `CRC32=0xE0E11C5A` |
| `C3 → 8266`, `4096 B` PRBS (`RATE 3`) | **73.46 kbps** eff / **75.73 kbps** ss, `0` retry, `100.00%` PDR, `0%` App Loss, `CRC32=0xE0E11C5A` |
| `C3 → 8266`, `1001 B` RAMP & `1 B` ALL_FF | `54.57 / 59.42 kbps` (`0x7D7C173A`) & `1 B` (`0xFF000000`), `0` lỗi payload |
| Lỗi phần mềm `RC-01..06` (`bad_crc`, `short_wake`, `false_wake`, `ds_viol`, `early_stop`, `resync`, mất Rx) | **PASS 100%**, tự phục hồi sạch không crash / không WDT reset |
