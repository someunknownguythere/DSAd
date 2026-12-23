# Đặc tả Thiết kế Giao thức DSAd — Data Strobe Adaptive Transfer Protocol (2 Dây)

Tài liệu đặc tả chi tiết kiến trúc **Pure Data-Strobe (D-S — chuẩn SpaceWire / IEEE 1355)** trên 2 dây bán song công **`D` (Data)** và **`S` (Strobe)**, đã cập nhật các cải tiến từ [design_review.md](file:///c:/workspace/project_tf_protocol/docs/design_review.md) (`A1–A4, B1, B2, B4, B5, C1, C4, D`). *(Các mục `B3, C2, C3` giữ nguyên chờ sau thực nghiệm Stage 2.)*

Tài liệu liên quan:
- Yêu cầu bài toán: [yêu cầu.md](file:///c:/workspace/project_tf_protocol/yêu%20cầu.md)
- Quy tắc an toàn phần cứng & điện học: [safety_rule.md](file:///c:/workspace/project_tf_protocol/docs/safety_rule.md)
- Cơ chế đo lường thông lượng & PDR: [co_che_do_luong.md](file:///c:/workspace/project_tf_protocol/docs/co_che_do_luong.md)
- Đặc tả 8 module code: [protocol_spec_modules.md](file:///c:/workspace/project_tf_protocol/docs/protocol_spec_modules.md)
- Đặc tả phục hồi & edge cases: [recovery_spec.md](file:///c:/workspace/project_tf_protocol/docs/recovery_spec.md)
- Quy chuẩn lập trình & kiến trúc thư viện: [coding_rule.md](file:///c:/workspace/project_tf_protocol/docs/coding_rule.md)
- Kế hoạch kiểm thử & hành vi kỳ vọng: [test_plan.md](file:///c:/workspace/project_tf_protocol/docs/test_plan.md)
- Nhật ký rà soát thiết kế: [design_review.md](file:///c:/workspace/project_tf_protocol/docs/design_review.md)

---

## 1. Tổng quan Kiến trúc & Ràng buộc

| Hạng mục | Thiết kế đã chốt |
| :--- | :--- |
| Phần cứng mục tiêu | 01 bo mạch **ESP32-WROOM-32** (2 nhân 240 MHz, chung thạch anh 40 MHz → **0 ppm drift**) |
| Phân bổ Task | **Tx Task** (Core 0) phát dữ liệu / thu ACK; **Rx Task** (Core 1) thu dữ liệu / phát ACK |
| Đường truyền vật lý | **02 dây tín hiệu** **`D` (Data)** và **`S` (Strobe)** cùng bank `GPIO 0..31` (ví dụ Tx: `GPIO 18, 19` ↔ Rx: `GPIO 25, 26`) |
| Chế độ song công | **Bán song công (Half-Duplex)** — Stop-and-Wait (1 `ACK` sau mỗi 1 `DATA`) |
| Mã hóa & Đồng bộ | **Pure Data-Strobe (D-S)** tự đồng bộ từng bit (`1 bit / transition`, **`0` bảng tra LUT**), thoát hoàn toàn khỏi UART/SPI/I2C/I2S |
| Truy cập phần cứng | Thuần thanh ghi GPIO atomic (`GPIO.out_w1ts` / `w1tc`, `GPIO.enable_w1ts` / `w1tc`, `GPIO.in`), định thời **`CCOUNT`**, đặt trong **`IRAM_ATTR`**. **Không** linh kiện ngoài |
| Trạng thái IDLE chuẩn | Cả 2 phía đặt **`INPUT + PULL-UP` nội** (mức logic IDLE = `(D, S) = (1, 1)`) theo [safety_rule.md](file:///c:/workspace/project_tf_protocol/docs/safety_rule.md) |
| Xác minh & đo đạc | Tích hợp độc lập trong **Rx Task**, không chia sẻ buffer payload qua RAM với Tx (xem [co_che_do_luong.md](file:///c:/workspace/project_tf_protocol/docs/co_che_do_luong.md)) |
| Phạm vi độ dài dây | Từ **10 cm trở lên** (đến dây dài ~10–30 m trong điều kiện môi trường lab bình thường) |
| Kích thước Payload | Thay đổi theo `RATE_ID`: **`16 B`** (`RATE 0..5`), **`32 B`** (`RATE 6..8`), **`64 B`** (`RATE 9..11`) |
| Mã phát hiện lỗi | Không dùng FEC để tối giản & tối ưu tốc độ; dùng **CRC-16** cho khung Tx→Rx và **CRC-8** cho khung ACK |

---

## 2. Tầng Vật lý (PHY Layer — Data-Strobe 2 Dây)

### 2.1. Quy tắc mã hóa Data-Strobe & Ký hiệu ngoài băng
- **Trạng thái IDLE**: `(D, S) = (1, 1)` (hai đầu `INPUT + PULL-UP`).
- **Luật phát mỗi bit `b ∈ {0, 1}`** (từ trạng thái trước `(D_prev, S_prev)`):
  - Nếu **`b != D_prev`**: đổi dây **`D = b`**, giữ nguyên **`S`**.
  - Nếu **`b == D_prev`**: giữ nguyên **`D`**, đảo dây **`S = !S_prev`**.
- **Tính chất cốt lõi**:
  - **100% số bit** (kể cả chuỗi toàn `0x00` hay `0xFF`) đều có **đúng 01 và chỉ 01 dây đổi trạng thái** → đồng hồ ảo `Clock_virtual = D ⊕ S` lật ở mọi bit.
  - **0 skew giữa 2 dây** trong thân khung: mỗi bit chỉ cần đúng **01 lệnh ghi thanh ghi atomic** (`GPIO.out_w1ts` hoặc `GPIO.out_w1tc`).
  - Bit thu được ở Rx sau mỗi cạnh chuyển hợp lệ là **`b = D_curr`**.
- **Ký hiệu đặc biệt ngoài băng** (vì thân khung không bao giờ đổi cả 2 dây cùng lúc):
  - **`Wake`**: Tx kéo đồng thời `(1, 1) → (0, 0)` giữ liên tục **`T_wake = 150 µs`**, sau đó kéo `(1, 1)` nhả về `INPUT + PULL-UP` giữ khoảng trống **`T_wake_gap = 200 µs`**. Rx debounce tối thiểu **`≥ 80 µs`** liên tiếp ở `(0, 0)` rồi thấy về `(1, 1)` thì xác nhận `Wake` hợp lệ và **chốt mốc `t_wake`** (chỉ khi là phiên mới).
  - **`SOF` (Start of Frame)**: Kéo đồng thời `(1, 1) → (0, 0)` giữ **`1 × T_hold`**. (Khởi tạo `D_prev = 0, S_prev = 0`).
  - **Tách bạch `Wake` và `SOF` (cập nhật `A2`)**: Trong bộ bắt `SOF` (kể cả khi đang ở `RX_WAIT_DATA`), nếu `(0, 0)` giữ liên tục **`>= 80 µs`** (vì `SOF` dài nhất ở `RATE 0` chỉ `40 µs`, còn `Wake` dài `150 µs`), Rx trả về mã **`DS_ERR_WAKE_DETECTED`** (không tăng bộ đếm `DS_VIOLATION`) để hạ ngay về `RATE 0` đón `CTRL_SYNC`.
  - **`STOP` (Active Push-Pull Pre-charge)**: Kéo chủ động `(D, S) → (1, 1)` bằng Push-Pull giữ **`1 × T_hold`** để nạp cứng dây dài lên 3.3V (tránh trễ RC ~80 µs qua pull-up nội 45 kΩ), sau đó mới tắt `OUTPUT` về `INPUT + PULL-UP`.

#### Minh họa dạng sóng mẫu (`1, 1, 0, 0, 1, 0`)
```text
          IDLE  SOF   b0=1  b1=1  b2=0  b3=0  b4=1  b5=0  STOP  IDLE
Wire D:  ──────┐     ┌───────────┐           ┌─────┐     ┌──────────
               └─────┘           └───────────┘     └─────┘
Wire S:  ──────┐           ┌───────────┐                 ┌──────────
               └───────────┘           └─────────────────┘
D ⊕ S :  ────────────┌─────┐     ┌─────┐     ┌─────┐     ┌──────────
  (Clk)              │     └─────┘     └─────┘     └─────┘
```

### 2.2. Thao tác thanh ghi Dual-Core, Timing Tx & Critical Section (`A1, B4`)
Vì Core 0 (Tx) và Core 1 (Rx) cùng truy cập thanh ghi `GPIO 0..31`:
- **Cấm read-modify-write** (`GPIO.out = ...`). **Bắt buộc** dùng thanh ghi atomic (`out_w1ts`, `out_w1tc`, `enable_w1ts`, `enable_w1tc`).
- **Đọc đồng thời cả 2 dây trong 01 lệnh duy nhất** (0 ns skew nội bộ):
  ```c
  uint32_t raw = REG_READ(GPIO_IN_REG);
  uint32_t d   = (raw >> PIN_D) & 1U;
  uint32_t s   = (raw >> PIN_S) & 1U;
  ```
- **Giành bus `INPUT → OUTPUT` (0 glitch)**:
  1. `GPIO.out_w1ts = MASK_D | MASK_S;` *(nạp trước mức IDLE `(1, 1)`)*
  2. `GPIO.enable_w1ts = MASK_D | MASK_S;` *(bật đồng thời 2 chân)*
- **Nhả bus `OUTPUT → INPUT` (sau `STOP` pre-charge `(1, 1)`)**:
  1. `GPIO.enable_w1tc = MASK_D | MASK_S;` *(tắt đồng thời về `INPUT + PULL-UP`)*
- Mọi nhánh thoát của hàm phát đều phải đảm bảo thực hiện lệnh nhả bus về `INPUT + PULL-UP`.
- **Định thời phát phía Tx (`A1`)**: Sau mỗi lần ghi cạnh bit, tính mốc giữ kế tiếp từ **thời điểm ghi thực tế**:
  ```c
  t_next = esp_cpu_get_cycle_count() + prof->hold_cycles;
  ```
  Không cộng dồn `target += hold_cycles` để tránh phát dồn bit bị co ngắn sau khi dính ngắt. Do Data-Strobe chịu được bit kéo dài (miễn `< T_bit_timeout`), chỉ **không** chịu được bit co ngắn `< 20% T_hold`.
- **Critical Section (`B4`)**:
  - **Tx**: **không** cần khóa ngắt trong khi phát (vẫn đảm bảo không co bit nhờ `A1`).
  - **Rx**: bọc `portENTER_CRITICAL` **nguyên khung** khi lấy mẫu (thời lượng tối đa `6.48 ms` ở `RATE 0`, thấp xa ngưỡng IWDT mặc định `300 ms`). Bỏ hoàn toàn cờ `whole_frame_crit` theo từng tốc độ.

### 2.3. Cơ chế lấy mẫu theo mốc cạnh từng bit (`t_edge[k]`) & xử lý lỗi D-S (`A3`)
1. **Chốt mốc cạnh từng bit**: Từ `(D_prev, S_prev)`, Rx đọc liên tục `GPIO_IN_REG` cho tới khi **`(D != D_prev) || (S != S_prev)`** (có giới hạn **`T_bit_timeout = 200 µs`**). Khi phát hiện đổi trạng thái, chốt **`t_edge[k] = CCOUNT`**.
   - Mỗi bit tự reset mốc thời gian về `0` tại `t_edge[k]` → **không bao giờ tích lũy sai số timing theo chiều dài khung**.
2. **Lấy `N` mẫu lẻ Majority Vote trong cửa sổ `20% .. 75%` của `T_hold`**:
   $$t_{\text{sample}}[i] = t_{\text{edge}}[k] + \text{offset}_i, \qquad \text{offset}_i \in \big[0.20 \cdot T_{\text{hold}},\ 0.75 \cdot T_{\text{hold}}\big]$$
   - Bỏ qua `20%` đầu để né $T_{\text{rise}}$ và ringing; **dừng sớm ở `75%`** (chừa `25%` cuối) để kịp quay lại chờ cạnh của bit `k + 1`.
   - `N` mẫu lẻ được **tra trực tiếp từ `DS_RATE_TABLE[rate_id]`** (`9` ở `RATE 0..7`, `7` ở `RATE 8`, `5` ở `RATE 9..10`, `3` ở `RATE 11`).
3. **Quy tắc duy nhất tính `wrong_samples` / `right_samples` (`A3`)**:
   - **Dây vừa đổi trạng thái**: cộng cả `wrong` và `right` vào bộ đếm.
   - **Dây đứng yên (không đổi trạng thái)**: **không** cộng vào `right`; nếu có mẫu sai do xuyên âm (crosstalk), **chỉ cộng vào `wrong`**.
   - *(Lưu ý thực nghiệm: với `N = 3` ở `RATE 11`, chỉ 1 mẫu sai đã tương đương 50% của bit đó — cần kiểm chứng lại ngưỡng `TH_UP / TH_DOWN` riêng cho từng `N` ở Stage 2.)*
4. **Xử lý 3 lỗi đặc thù của Data-Strobe**:
   - **Glitch Reject**: nếu sau voting thấy `(D_curr == D_prev && S_curr == S_prev)` → hủy lần kích giả (**không tăng biến đếm bit**), tăng `glitch_count`, quay lại chờ cạnh thật (tối đa `DS_MAX_GLITCH_PER_BIT = 3` lần liên tiếp/bit).
   - **`DS_VIOLATION`**: nếu sau voting thấy **`(D_curr != D_prev) && (S_curr != S_prev)`** → đánh dấu lỗi khung (`ds_err = 1`), im lặng không phản hồi `ACK`.
   - **Bit Slip / Đứt 1 hoặc 2 dây**: phát hiện bằng **`T_bit_timeout (200 µs)`**, kiểm tra `STOP = (1, 1)` và `CRC-16`.
5. **`IDLE_QUALIFY` (`T_idle_rearm`) sau mọi lỗi khung (đồng bộ từ `recovery_spec.md`)**:
   - Sau mọi lỗi khung (`CRC`, `DS_VIOLATION`, `TIMEOUT_BIT`, `BAD_LEN`, `GLITCH_FLOOD`, `TIMEOUT_STOP`), Rx bắt buộc phải thấy đường dây giữ mức **`IDLE = (1, 1)` liên tục tối thiểu `min(80 µs, 2 × T_hold(R_old))`** rồi mới mở lại bộ bắt `SOF`, tránh bắt nhầm đuôi gói hỏng.

### 2.4. Bảng cấu hình tốc độ (`RATE_ID = 0..11`) cho dải dây ≥ 10 cm (`B2, C1`)

*(Giá trị `Cycles (240 MHz)` là tham chiếu cho **ESP32-WROOM-32**; trong code thư viện, chu kỳ thực tế được tính động qua `ds_hal_cpu_freq_mhz()` ở tầng HAL khi gọi `init()` theo [coding_rule.md](file:///c:/workspace/project_tf_protocol/docs/coding_rule.md). **`VOTE_MODE`, `DRIVE_LOW`, `max_payload`** đều tra từ bảng chung — không truyền trong header khung. Có thể tinh chỉnh lại sau thực nghiệm Stage 2.)*

| `RATE_ID` | Tốc độ bit thô (`D-S`) | $T_{\text{hold}}$ | Cycles (240 MHz) | `vote_n` (`thresh`) | `DRIVE_LOW` (mA) | `max_payload` | `T_data_max` (gồm HDR+CRC+SOF/STOP) | Dải dây mục tiêu |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **0 (Base)** | 25 kbps | 40.00 µs | 9600 | 9 (5) | `1` (5 mA) | **16 B** | **6.48 ms** (`162 tr`) | Mọi dây (mở phiên / phục hồi) |
| **1** | 50 kbps | 20.00 µs | 4800 | 9 (5) | `1` (5 mA) | **16 B** | 3.24 ms (`162 tr`) | Dây rất dài (~20–30 m) |
| **2** | 80 kbps | 12.50 µs | 3000 | 9 (5) | `1` (5 mA) | **16 B** | 2.03 ms (`162 tr`) | Dây dài (~10–20 m) |
| **3** | 125 kbps | 8.00 µs | 1920 | 9 (5) | `1` (5 mA) | **16 B** | 1.30 ms (`162 tr`) | Dây dài (~5–10 m) |
| **4** | 200 kbps | 5.00 µs | 1200 | 9 (5) | `1` (5 mA) | **16 B** | 0.81 ms (`162 tr`) | Dây trung bình (~3–5 m) |
| **5** | 300 kbps | 3.33 µs | 800 | 9 (5) | `1` (5 mA) | **16 B** | 0.54 ms (`162 tr`) | Dây trung bình (~2–3 m) |
| **6** | 400 kbps | 2.50 µs | 600 | 9 (5) | `0` (20 mA) | **32 B** | 0.725 ms (`290 tr`) | Dây ngắn–TB (~1–2 m) |
| **7** | 500 kbps | 2.00 µs | 480 | 9 (5) | `0` (20 mA) | **32 B** | 0.580 ms (`290 tr`) | Dây ngắn (~0.5–1 m) |
| **8** | 667 kbps | 1.50 µs | 360 | 7 (4) | `0` (20 mA) | **32 B** | 0.435 ms (`290 tr`) | Dây ngắn (~0.3–0.5 m) |
| **9** | 833 kbps | 1.20 µs | 288 | 5 (3) | `0` (20 mA) | **64 B** | 0.655 ms (`546 tr`) | Dây 10–30 cm |
| **10** | 1.11 Mbps | 0.90 µs | 216 | 5 (3) | `0` (20 mA) | **64 B** | 0.491 ms (`546 tr`) | Dây 10–20 cm |
| **11** | 1.67 Mbps | 0.60 µs | 144 | 3 (2) | `0` (20 mA) | **64 B** | 0.328 ms (`546 tr`) | Dây 10 cm (Goodput ước tính **~1.35 Mbps**, ~81%) |

---

## 3. Định dạng Khung truyền (Frame Format)

### 3.1. DATA / CTRL Frame (Chiều Tx → Rx) — `B2, C1`
Cố định **4 byte + 2 transitions** (`SOF 1` + `HDR0 8b` + `HDR1 8b` + `CRC-16 16b` + `STOP 1`) + **`0..64` byte Payload** (`0..512` bits).
- Khi `LEN = 16 B`: **`162 transitions`**.
- Khi `LEN = 32 B`: **`290 transitions`**.
- Khi `LEN = 64 B`: **`546 transitions`**.

```text
Transitions:  1      8 b       8 b         0..512 b (LEN B)       16 b      1
           ┌─────┬─────────┬───────────┬───────────────────────┬──────────┬──────┐
           │ SOF │  HDR0   │   HDR1    │    PAYLOAD (0..64 B)  │  CRC-16  │ STOP │
           │ 00  │ (Byte0) │  (Byte1)  │                       │ (2 Byte) │  11  │
           └─────┴─────────┴───────────┴───────────────────────┴──────────┴──────┘
                   └───────────── Bảo vệ bởi CRC-16 ───────────┘
```

#### Byte 0 — `HDR0`
| Bit | Trường | Ý nghĩa |
| :---: | :--- | :--- |
| `[7]` | `SEQ` | Alternating Bit (`0` / `1`), đảo sau mỗi gói dữ liệu thành công để chống ghi trùng payload khi mất `ACK` |
| `[6:0]` | `LEN` | Số byte payload thực tế (`0..64`); Rx đọc xong `HDR0` biết ngay tổng độ dài khung là `2 + LEN + 2`; nếu `LEN > max_payload(R_old)` (hoặc `> 64`) → hủy khung ngay |

#### Byte 1 — `HDR1`
| Bit | Trường | Ý nghĩa |
| :---: | :--- | :--- |
| `[7:6]` | `TYPE` | `00` = `DATA` (còn gói sau); `01` = `DATA_EOF` (gói payload cuối — Rx chốt **`t_end`** ngay sau CRC check; **không đổi tốc độ ở gói này**); `10` = `CTRL` (`CTRL_SYNC` / `CTRL_STATS`); `11` = dự phòng |
| `[5]` | `RETRY` | `0` = gửi lần đầu; `1` = gửi lại |
| `[4]` | `RSVD` | Dự phòng (`0`) |
| `[3:0]` | `RATE_ID` | Chỉ số bậc tốc độ mới (`0..11`, `12..15` dự phòng) mà Tx sẽ dùng chờ `ACK` và Rx dùng phát `ACK`. **`vote_n`, `drive_low`, `max_payload` tự động tra từ bảng chung Mục 2.4** |

#### Gói điều khiển `CTRL` (`TYPE = 10`, gộp `HELLO + RESYNC` thành `CTRL_SYNC` theo `B1, A4`)
- **`CTRL_SYNC` (`opcode = 0x01`, `LEN = 8`)**: `[0]=0x01`, `[1]=session_id (uint8)`, `[2]=pattern_id`, `[3]=tx_seq`, `[4..7]=total_bytes (uint32 LE)`.
  - Rx so `session_id`:
    - `session_id != last_session_id` → **Phiên mới**: reset thống kê, `expected_seq = 0`, trả `CTRL_ACK(ack_seq = 0, dup = 0)`.
    - `session_id == last_session_id && !last_session_done` → **Nối tiếp phiên**: giữ nguyên dữ liệu/thống kê/`expected_seq`, trả `CTRL_ACK(ack_seq = expected_seq, dup = 1)`.
    - `session_id == last_session_id && last_session_done` → **Phiên đã hoàn tất** (sửa `A4 / Case D2`): trả **`ATYPE = DONE`** (`ack_seq = last_eof_seq, dup = 1`).
- **`CTRL_STATS` (`opcode = 0x03`, `LEN = 9`)**: `[0]=0x03`, `[1..4]=total_tx_frames (uint32 LE)`, `[5..8]=global_crc32 (uint32 LE)`. *(Tx gửi ở **`R_old`** ngay sau khi nhận `ACK` cuối của `DATA_EOF`, nằm gọn trong cửa sổ `RX_EOF_LINGER = 10 ms` — ở `RATE 0` chỉ mất `106 tr = 4.24 ms`, và nằm ngoài cửa sổ đo `t_wake .. t_end` để không ảnh hưởng Effective Goodput; dùng tính chính xác Raw PDR & xác minh CRC32 theo [co_che_do_luong.md](file:///c:/workspace/project_tf_protocol/docs/co_che_do_luong.md)).*

#### `CRC-16` (2 byte)
- Đa thức **`0x1021` (CRC-16-CCITT, init `0xFFFF`)**, tính trên `HDR0 + HDR1 + PAYLOAD` (tối đa 66 byte = 528 bit; vẫn giữ **HD = 4** lên tới ~4 KB). Xác suất lọt lỗi ngẫu nhiên $1/65536$.

---

### 3.2. ACK Frame (Chiều Rx → Tx)
Cố định **3 byte + 2 transitions = `26 transitions`** (`1 + 8 + 8 + 8 + 1`). *(Thu gọn `ACK` còn 1 B + CRC-8 ở mục `B3` được hoãn sau thực nghiệm Stage 2.)*

```text
Transitions:  1      8 b        8 b           8 b        1
           ┌─────┬─────────┬────────────┬──────────┬──────┐
           │ SOF │  ACTRL  │ CH_QUALITY │  CRC-8   │ STOP │
           │ 00  │ (Byte0) │  (Byte1)   │ (Byte2)  │  11  │
           └─────┴─────────┴────────────┴──────────┴──────┘
                   └──── 2 byte bảo vệ CRC-8 ──────┘
```

#### Byte 0 — `ACTRL`
| Bit | Trường | Ý nghĩa |
| :---: | :--- | :--- |
| `[7:6]` | `ATYPE` | `00` = `ACK`; **`01` = `DONE`** (phản hồi `CTRL_SYNC` khi phiên đã hoàn tất); `10` = `CTRL_ACK`; `11` = dự phòng |
| `[5]` | `ACK_SEQ` | Xác nhận đúng bit `SEQ` của gói `DATA` vừa nhận (với `CTRL_ACK` của `CTRL_SYNC`: trả về `expected_seq` của Rx) |
| `[4]` | `DUP_FLAG` | `1` nếu gói `DATA` trùng `SEQ` (hoặc `CTRL_SYNC` nối tiếp/đã xong) |
| `[3:0]` | `CUR_RATE_ECHO` | Rx lặp lại đúng `RATE_ID` vừa chuyển sang để Tx xác nhận đồng bộ tốc độ |

#### Byte 1 — `CH_QUALITY` (`C4`)
| Bit | Trường | Ý nghĩa |
| :---: | :--- | :--- |
| `[7]` | `GLITCH_WARN` | `1` nếu **`glitch_count >= 2`** (`DS_GLITCH_WARN_THRESH = 2`) trong khung vừa nhận → Tx **không tăng tốc** |
| `[6:0]` | `ERR_RATIO_PCT` | Tỉ lệ mẫu sai/đúng chuẩn hóa `[0..100]`: `min(100, (wrong_samples * 100) / right_samples)` (theo quy tắc `A3`) |

#### `CRC-8` (1 byte)
- Đa thức **AUTOSAR `0x2F`**, tính trên `ACTRL + CH_QUALITY` (2 byte = 16 bit → giữ trọn **HD = 4**).

> **Quy tắc an toàn im lặng khi lỗi (theo [safety_rule.md](file:///c:/workspace/project_tf_protocol/docs/safety_rule.md))**: Nếu khung `DATA` bị lỗi `CRC-16`, `DS_VIOLATION`, `T_bit_timeout`, sai `STOP`, `GLITCH_FLOOD`, hoặc `LEN > max_payload(R_old)`, Rx **không được phát NACK** (giữ `INPUT + PULL-UP` và chạy `IDLE_QUALIFY`).

---

## 4. Cơ chế Thích nghi Đường truyền & Đổi Baud Rate In-Band

### 4.1. Thuật toán chọn bậc `RATE_ID` (Hysteresis 3 vùng phía Tx)
Sau mỗi `ACK` hợp lệ mang `CH_QUALITY`:
- **Tăng 1 bậc (`R_old + 1`)**: Khi `GLITCH_WARN == 0` **và** `ERR_RATIO_PCT < TH_UP` (**`3%`**) trong `K_up` gói liên tiếp (`K_up = 2` khi leo tốc ban đầu; chuyển sang `cooldown = 12` gói sau mỗi lần thử tăng bị fail hoặc phải hạ tốc).
- **Giữ nguyên (`R_old`)**: Khi `GLITCH_WARN == 1` (`glitch_count >= 2`), hoặc `3% <= ERR_RATIO_PCT <= 15%`.
- **Giảm 1 bậc (`R_old - 1`)**: Khi `ERR_RATIO_PCT > TH_DOWN` (**`15%`**), hoặc khi gặp `ACK Timeout` / `ACK CRC Error` (hạ ngay lập tức và đặt `cooldown`).
- **Quy tắc gói cuối `DATA_EOF`**: Luôn giữ **`HDR1.RATE_ID = R_old`**, không đổi tốc độ ở gói cuối cùng.
- *(Cơ chế slow-start `+2` bậc / nhớ rate tốt phiên trước ở mục `C3` được hoãn sau thực nghiệm Stage 2.)*

### 4.2. Luồng đổi Baud Rate (Trial Rate + Auto-Revert)
1. **Tx** tính xong `R_new` từ `CH_QUALITY` của `ACK` trước (không áp dụng nếu gói sắp gửi là `DATA_EOF`).
2. **Tx** truyền khung `DATA` hiện tại bằng **`R_old`**, mang trường `HDR1.RATE_ID = R_new` (kích thước payload vẫn tuân theo `max_payload(R_old)`).
3. Ngay sau khi phát `STOP (1, 1)` và trả chân về `INPUT + PULL-UP`, **Tx** chuyển bộ thu sang **`R_new`** chờ `ACK`.
4. **Rx** nhận `DATA` bằng **`R_old`**, kiểm tra `ds_err == 0` và `CRC-16` hợp lệ → đọc `HDR1.RATE_ID = R_new`.
   - Nếu `R_new != R_old`: **Rx** chuyển tạm sang **`R_new` (`TRIAL`)**, chờ `T_guard_rx(R_old)` rồi phát `ACK` (có `CUR_RATE_ECHO = R_new`) bằng **`R_new`**, sau đó bật đồng hồ **`T_rx_commit`**.
5. **Xác nhận / Khôi phục**:
   - **Thành công**: Tx nhận `ACK` hợp lệ ở `R_new` → chốt `R_old = R_new` → chờ `T_guard_tx(R_new)` → phát gói tiếp theo (`SEQ` đảo bit, cắt tối đa `max_payload(R_new)`) ở `R_new`. Rx nhận `DATA` hợp lệ (hoặc bắt được `SOF`) trước khi hết `T_rx_commit` → **Rx chốt `R_old = R_new`**.
   - **Thất bại (`ACK` ở `R_new` mất / lỗi CRC)**:
     - Rx hết `T_rx_commit` không thấy `SOF` ở `R_new` → **Auto-Revert về `R_old`**.
     - Tx chờ hết **`T_tx_retry_wait_switch`** rồi **phát lại đúng gói cũ (`last_sent_len`, `SEQ` giữ nguyên, `RETRY = 1`, `HDR1.RATE_ID = R_old`) bằng `R_old`**.
     - Rx nhận lại gói trùng `SEQ` ở `R_old` → không ghi trùng payload, trả lại `ACK` ở `R_old` → khớp lại 100%.

---

## 5. Ngân sách Xử lý & Hằng số Timeout cố định theo Worst-Case (`RATE 0`)

Toàn bộ các ngưỡng timeout được **chốt cố định theo Worst-Case ở mode thấp nhất (`RATE 0`: $T_{\text{hold}} = 40\text{ }\mu\text{s}$, `max_payload = 16 B`)**. *(Việc chuyển sang timeout tính sẵn theo từng `RATE_ID` ở mục `C2` được hoãn sau thực nghiệm Stage 2.)*

### 5.1. Thời gian cơ sở tại Worst-Case (`RATE 0`)
- Thời gian xử lý nội (`IRAM_ATTR` + CRC LUT @ 240 MHz):
  - `T_rx_proc` (check CRC-16 + copy payload + tính `ERR_RATIO_PCT` + ghép ACK & CRC-8): **~3 – 10 µs**.
  - `T_tx_proc` (check CRC-8 + tính `RATE_ID` mới + ghép payload + CRC-16): **~5 – 20 µs**.
- Thời lượng khung `DATA` dài nhất ở `RATE 0` (`16 B = 162 transitions`): **`T_data_max(0) = 162 × 40 µs = 6.48 ms`**. *(Các mức `32 B` ở `RATE 6..8` chỉ tối đa `0.725 ms`; `64 B` ở `RATE 9..11` chỉ tối đa `0.655 ms`.)*
- Thời lượng 1 khung `ACK` (`26 transitions`) ở `RATE 0`: **`T_ack_max(0) = 26 × 40 µs = 1.04 ms`**.

### 5.2. Bảng hằng số Timing & Timeout chốt cố định

| Hằng số | Giá trị chốt | Tính từ mốc | Vai trò & Hành vi khi hết hạn |
| :--- | :---: | :--- | :--- |
| **`T_wake`** | **`150 µs`** | Bắt đầu `Wake` | Độ rộng xung `(0, 0)` của tín hiệu `Wake` |
| **`T_wake_min_valid`** | **`80 µs`** | Cạnh xuống `(0, 0)` | Ngưỡng phân biệt `Wake` (`150 µs`) với nhiễu ngắn và `SOF` dài nhất (`40 µs` ở `RATE 0`) |
| **`T_wake_gap`** | **`200 µs`** | Sau khi thả `Wake` | Khoảng IDLE trước khi Tx gửi `CTRL_SYNC` ở `RATE 0` |
| **`T_bit_timeout`** | **`200 µs`** | Cạnh bit trước đó (`t_edge[k-1]`) | Quá hạn chờ cạnh chuyển D-S (`= 5 × T_hold(0)`) → hủy khung (Bit Slip / đứt dây), giữ im lặng |
| **`T_idle_rearm(R)`** | `min(80 µs, 2·T_hold(R))` | Sau mọi lỗi khung | **`IDLE_QUALIFY`**: yêu cầu `(1, 1)` ổn định trước khi mở lại bộ bắt `SOF` |
| **`T_guard_rx(R)`** | `max(15 µs, 4·T_hold(R))` *(max `160 µs`)* | Cuối `STOP` của `DATA` | Khoảng Break-before-Make trước khi Rx bật `OUTPUT` gửi `ACK` (bao gồm `T_rx_proc`) |
| **`T_guard_tx(R)`** | `max(20 µs, 4·T_hold(R))` *(max `160 µs`)* | Cuối `STOP` của `ACK` | Khoảng Break-before-Make trước khi Tx bật `OUTPUT` gửi `DATA` mới (bao gồm `T_tx_proc`) |
| **`T_rx_ack_deadline`** | **`400 µs`** | Cuối `STOP` của `DATA` | Nếu Rx bị trễ quá mốc này trước khi bật `OUTPUT` → **Rx hủy gửi `ACK`** tránh đụng bus |
| **`T_tx_ack_timeout`** | **`500 µs`** | Cuối `STOP` của `DATA` | Hết hạn Tx không thấy cạnh `SOF` của `ACK` → chuyển sang chờ retry |
| **`T_rx_commit`** | **`800 µs`** | Cuối `STOP` của `ACK` | Chỉ bật khi Rx ở trạng thái `TRIAL`. Hết hạn không thấy `SOF` ở `R_new` → **Auto-Revert về `R_old`** |
| **`T_tx_retry_wait_same`** | **`1700 µs`** | Cuối `STOP` của `DATA` | Không đổi rate: Tx đợi vượt `T_rx_ack_deadline + T_ack_max(0)` rồi mới phát lại trên `R_old` |
| **`T_tx_retry_wait_switch`** | **`2600 µs`** | Cuối `STOP` của `DATA` | Có đổi rate: Tx đợi vượt `T_rx_ack_deadline + T_ack_max(0) + T_rx_commit` để chắc chắn Rx đã về `R_old` |
| **`MAX_RETRIES`** | **`3` lần** | Trên cùng `R_old` | Tổng tối đa `4` lần gửi (`1` lần đầu + `3` retry). Quá hạn → Tx về `RATE 0` phục hồi |
| **`T_rx_fallback_base`** | **`50 ms`** | Lần nhận `DATA` hợp lệ cuối | Khi `R_old > 0` và chưa có `DATA_EOF`: hết hạn → **Rx tự về `RATE 0`** chờ `Wake + CTRL_SYNC` |
| **`T_tx_re_wake_delay`** | **`65 ms`** | Sau khi fail lần retry cuối | Tx chờ vượt `T_rx_fallback_base` rồi mới về `RATE 0` phát `Wake + CTRL_SYNC` |
| **`T_sync_period`** | **`100 ms`** | Mỗi lần gửi `CTRL_SYNC` lỗi | Chu kỳ Tx lặp lại `Wake + CTRL_SYNC` khi mở phiên / phục hồi |
| **`T_rx_eof_linger`** | **`10 ms`** | Sau khi phát `ACK` cho `DATA_EOF` | Rx đã chốt **`t_end`**; giữ chờ đề phòng `ACK` cuối mất |
| **`T_rx_session_timeout`** | **`2000 ms`** | Lúc đang ở `RATE 0` chưa có `EOF` | Hết hạn toàn phiên → Rx chốt `SESSION_TIMEOUT / INCOMPLETE`, reset về `RX_IDLE` |
| **`T_tx_session_abort`** | **`3000 ms`** | Bắt đầu `TX_RECOVER_BASE` | Giới hạn hữu hạn phía Tx khi mất kết nối hoàn toàn → trả `DS_ERR_LINK_LOST`, về `TX_IDLE` |

### 5.3. Kiểm chứng các bất đẳng thức an toàn (tự động hóa ở Stage 0 — `B5`)
Hàm `ds_config_verify_invariants()` trong Stage 0 chạy `assert` kiểm tra cả 5 bất đẳng thức cho **mọi `R = 0..11`**:
1. `T_guard_rx(R) <= T_rx_ack_deadline (400 µs) < T_tx_ack_timeout (500 µs)` ✓ *(max `160 µs`)*
2. `T_guard_tx(R) < T_rx_commit (800 µs)` ✓ *(max `160 µs`)*
3. `T_rx_ack_deadline + T_ack_max(R) < T_tx_retry_wait_same (1700 µs)` ✓ *(max `1440 µs`)* và `T_rx_ack_deadline + T_ack_max(R) + T_rx_commit < T_tx_retry_wait_switch (2600 µs)` ✓ *(max `2240 µs`)*
4. `4 * (T_data_max(R) + T_tx_retry_wait_switch) < T_rx_fallback_base (50 ms) < T_tx_re_wake_delay (65 ms)` ✓ *(max `36.32 ms` ở `RATE 0`, `13.30 ms` ở `RATE 6`, `13.02 ms` ở `RATE 9`)*
5. `T_tx_retry_wait_same + T_data_max(R) < T_rx_eof_linger (10 ms)` ✓ *(max `8.18 ms` ở `RATE 0`)* và `T_hold(0) (40 µs) < T_wake_min_valid (80 µs) < T_wake (150 µs)` ✓

---

## 6. Sơ đồ Trạng thái (State Machine)

### 6.1. Phía phát — Tx Task (Core 0)

| Trạng thái | Hành động chính | Điều kiện chuyển trạng thái |
| :--- | :--- | :--- |
| **`TX_IDLE`** | Chân `INPUT + PULL-UP`; chờ lệnh bắt đầu phiên | Có dữ liệu → tăng `session_id`, đặt `RATE 0`, vào `TX_WAKE_SYNC` |
| **`TX_WAKE_SYNC`** | Ở `RATE 0`, phát `Wake (150 µs)` → nghỉ `200 µs` → gửi `CTRL_SYNC` → chờ `CTRL_ACK`/`DONE` | • `CTRL_ACK`: kiểm tra `ack_seq` (nếu phục hồi & `ack_seq != tx_seq` thì commit `offset += last_sent_len, tx_seq ^= 1`), cắt gói mới theo `max_payload(0) = 16 B` → `TX_SEND_DATA`<br>• `DONE`: phiên đã xong bên Rx → `TX_DONE`<br>• Timeout: đợi `100 ms` lặp lại; quá `3000 ms` báo `DS_ERR_LINK_LOST` → `TX_IDLE` |
| **`TX_SEND_DATA`** | Mã hóa D-S (`t_next = t_write_actual + hold_cycles`, không khóa ngắt) phát `DATA` (hoặc `DATA_EOF` với `HDR1.RATE_ID = R_old`); phát `STOP (1,1)` rồi trả `INPUT + PULL-UP` | Phát xong `STOP` → chuyển bộ thu sang `R_new`, vào `TX_WAIT_ACK` |
| **`TX_WAIT_ACK`** | Chờ `SOF` trong `500 µs`, thu `24` bit D-S + `STOP` của `ACK` ở `R_new` | • `ACK` OK & khớp `SEQ` & khớp `CUR_RATE_ECHO`: cập nhật `R_old = R_new`, `offset += last_sent_len`, đảo `SEQ`, tính `R_new` từ `CH_QUALITY` → nếu là `DATA_EOF` vào `TX_DONE`, ngược lại đợi `T_guard_tx(R_new)` rồi `TX_SEND_DATA`<br>• Timeout / `DS_VIOLATION` / lỗi CRC → `TX_RETRY_WAIT` |
| **`TX_RETRY_WAIT`** | Giữ `INPUT + PULL-UP`, hủy `R_new` (bật cooldown nếu vừa thử tăng), tăng `retry_cnt` | • `retry_cnt <= MAX_RETRIES`: đợi đủ `1700 µs` (hoặc `2600 µs` nếu `was_switch`), gửi lại đúng `last_sent_len` với `RETRY = 1, RATE_ID = R_old` → `TX_SEND_DATA`<br>• `retry_cnt > MAX_RETRIES`: vào `TX_RECOVER_BASE` |
| **`TX_RECOVER_BASE`** | Giữ `INPUT + PULL-UP` đợi `65 ms`, hạ về `RATE 0` | Vào `TX_WAKE_SYNC` (giữ nguyên `session_id`, `offset`, `last_sent_len`, `tx_seq`) |
| **`TX_DONE`** | Trả chân về `INPUT + PULL-UP`, gửi 1 gói `CTRL_STATS` ở `R_old` (trong `RX_EOF_LINGER = 10 ms`, ngoài cửa sổ đo), báo hoàn tất | Về `TX_IDLE` |

### 6.2. Phía thu — Rx Task (Core 1)

| Trạng thái | Hành động chính | Điều kiện chuyển trạng thái |
| :--- | :--- | :--- |
| **`RX_IDLE`** | Chân `INPUT + PULL-UP`; chờ ngắt GPIO; debounce `Wake` (`(0,0) ≥ 80 µs`) | Xác nhận `Wake` → tạm ghi `t_wake_cand`, đặt `RATE 0`, vào `RX_WAIT_SYNC` |
| **`RX_WAIT_SYNC`** | Chờ `CTRL_SYNC` ở `RATE 0` (tối đa `100 ms`) | • Nhận `CTRL_SYNC`: nếu `session_id != last_session_id` → **chốt `t_wake = t_wake_cand`**, reset stats, `expected_seq = 0`, trả `CTRL_ACK(0, dup=0)` → `RX_WAIT_DATA`; nếu cùng `session_id` & `!last_session_done` → trả `CTRL_ACK(expected_seq, dup=1)` → `RX_WAIT_DATA`; nếu cùng `session_id` & `last_session_done` → trả `DONE` rồi về `RX_EOF_LINGER`/`RX_IDLE`<br>• Hết `100 ms` → hủy `t_wake_cand` (`FALSE_WAKE`), về `RX_IDLE` |
| **`RX_WAIT_DATA`** | Chờ `SOF` và thu khung D-S ở `R_old` (bọc critical section nguyên khung, `N` mẫu theo `DS_RATE_TABLE[R_old]`) | • `DS_ERR_WAKE_DETECTED` (`A2`): hạ `R_old = 0`, vào `RX_WAIT_SYNC` (giữ `session` đang chạy)<br>• Hợp lệ (`DATA`/`DATA_EOF`): gói data đầu **chốt `t_data_start`**; check `SEQ` (mới thì verify/lưu & đảo `expected_seq`, trùng bật `DUP_FLAG`); `DATA_EOF` **chốt `t_end`**, `last_session_done = 1`; tính `ERR_RATIO_PCT` & `GLITCH_WARN (glitch >= 2)`; nếu `HDR1.RATE_ID != R_old` chuyển tạm `TRIAL` sang `R_new` → `RX_SEND_ACK`<br>• Lỗi (`CRC`/`DS_VIOLATION`/`TIMEOUT_BIT`/`BAD_LEN`/`GLITCH_FLOOD`) → tăng thống kê lỗi, **im lặng**, chạy **`IDLE_QUALIFY`**, tiếp tục chờ<br>• Hết `50 ms` (khi `R_old > 0`) → hạ `R_old = 0`, vào `RX_WAIT_BASE_RECOVERY`<br>• Hết `2000 ms` (ở `RATE 0`) → chốt `SESSION_TIMEOUT`, in thống kê, về `RX_IDLE` |
| **`RX_SEND_ACK`** | Đợi `T_guard_rx(R_old)` (check `now - t_frame_end < 400 µs`); phát `SOF` + 24 bit D-S + `STOP (1,1)` ở `R_new`; trả `INPUT + PULL-UP` | • Nếu vừa `ACK` cho `DATA_EOF` → `RX_EOF_LINGER`<br>• Nếu `R_new != R_old` (`TRIAL`) → `RX_WAIT_DATA_TRIAL`<br>• Ngược lại → `RX_WAIT_DATA` |
| **`RX_WAIT_DATA_TRIAL`** | Chờ `SOF` kế tiếp ở `R_new` trong hạn `T_rx_commit (800 µs)` | • `DS_ERR_WAKE_DETECTED` → hạ `R_old = 0`, vào `RX_WAIT_SYNC`<br>• Thấy `SOF` ở `R_new` → **chốt `R_old = R_new`**, giải mã & sang `RX_SEND_ACK` (hoặc lỗi → `IDLE_QUALIFY` → `RX_WAIT_DATA`)<br>• Hết `800 µs` → **Auto-Revert về `R_old`**, vào `RX_WAIT_DATA` |
| **`RX_WAIT_BASE_RECOVERY`** | Ở `RATE 0`, chờ `Wake + CTRL_SYNC` trong hạn `2000 ms` | • Nhận `CTRL_SYNC` (cùng hoặc khác `session_id`) → xử lý thống nhất như `RX_WAIT_SYNC`<br>• Hết `2000 ms` → chốt `SESSION_TIMEOUT`, về `RX_IDLE` |
| **`RX_EOF_LINGER`** | Đã chốt `t_end`; giữ chờ `10 ms` ở `INPUT + PULL-UP` | • Nhận lại `DATA_EOF` trùng `SEQ` → gửi lại `ACK(dup=1)` (không sửa `t_end`)<br>• Nhận `CTRL_SYNC` cùng `session_id` → trả `DONE`<br>• Nhận `CTRL_STATS` → ghi nhận `tx_frames` / `tx_crc32` để đối chiếu Raw PDR<br>• Hết `10 ms` → xuất kết quả đo (ngoài vòng lặp nhận), về `RX_IDLE` |

---

## 7. Checklist Bắt buộc khi Triển khai Code (ESP-IDF)

- [ ] Chạy **`ds_config_verify_invariants()`** ngay khi khởi động ở Stage 0 để kiểm chứng tự động cả 5 bất đẳng thức an toàn cho mọi `RATE_ID = 0..11`.
- [ ] Mọi hàm ghi/đọc tầng PHY Data-Strobe đặt trong **`IRAM_ATTR`**; **cấm** `ESP_LOGI`/`printf` trong vòng lặp truyền/nhận.
- [ ] **Chỉ dùng thanh ghi atomic** (`out_w1ts`/`w1tc`, `enable_w1ts`/`w1tc`); đọc đồng thời cả 2 dây qua `REG_READ(GPIO_IN_REG)`.
- [ ] **Tx dùng `t_next = t_write_actual + hold_cycles`** (không cộng dồn, không cần khóa ngắt); **Rx bọc critical section nguyên khung** khi lấy mẫu (`≤ 6.48 ms`).
- [ ] **Ghi mức `(1, 1)` vào `GPIO.out_w1ts` TRƯỚC** khi bật `GPIO.enable_w1ts`; phát `STOP (1, 1)` Push-Pull pre-charge trước khi tắt `OUTPUT`; đảm bảo trả chân về `INPUT + PULL-UP` trước mọi nhánh thoát.
- [ ] Chạy **`IDLE_QUALIFY`** sau mọi lỗi khung và tách bạch **`DS_ERR_WAKE_DETECTED`** khỏi `DS_VIOLATION`.
- [ ] Dùng `GPIO_DRIVE_CAP_0` (5 mA) cho `RATE 0..5` và khi mới debug trên phần cứng thật.
- [ ] Kiểm thử đầy đủ các mẫu dữ liệu nhị phân (`PRBS`, `0x00`, `0xFF`, `0x55/0xAA`, kích thước lẻ không chia hết 16/32/64), kiểm thử rút/cắm dây và đo Goodput thực tế từ **10 cm trở lên**.
