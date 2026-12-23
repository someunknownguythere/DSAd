# UM-DSAD — Đặc tả Giao thức & Sổ tay Người dùng DSAd (Data Strobe Adaptive Transfer Protocol)

**Phiên bản:** Rev. 1.0 — 23/12/2026  
**Loại tài liệu:** Đặc tả giao thức & Sổ tay triển khai (Specification and User Manual — tham chiếu cấu trúc NXP UM10204)

---

### Thông tin tài liệu (Document Information)

| Trường | Nội dung |
| :--- | :--- |
| **Mã tài liệu** | `UM-DSAD` |
| **Từ khóa (Keywords)** | DSAd, Data Strobe Adaptive Transfer protocol, Pure Data-Strobe, 2-wire, Half-Duplex, Stop-and-Wait, Adaptive Rate, Majority Vote, GPIO bit-banging, ESP32, ESP32-C3, ESP8266, `ds_proto`, `DSWire` |
| **Tóm tắt (Abstract)** | Tài liệu đặc tả đầy đủ giao thức truyền thông nối tiếp 2 dây bán song công **DSAd (Data Strobe Adaptive Transfer protocol)** hoạt động trực tiếp trên chân GPIO (không dùng UART/SPI/I2C/I2S, không dùng IC ngoài). Giao thức tự đồng bộ từng bit (`1 bit / transition`, không bảng tra LUT), tự thích nghi 12 bậc tốc độ (`RATE 0..11`, từ `25 kbps` đến `1.67 Mbps` thô) với kích thước payload động (`16 / 32 / 64 byte`), bảo vệ toàn vẹn dữ liệu bằng `CRC-16-CCITT`, `CRC-8-AUTOSAR` và `CRC-32 IEEE`, đồng thời hỗ trợ phục hồi tự động cho mọi tình huống lỗi khung, lệch tốc độ và đứt/đổi dây nóng. |

### Table 1. Lịch sử sửa đổi (Revision History)

| Rev | Ngày | Mô tả thay đổi |
| :---: | :---: | :--- |
| **1.0** | 2026-12-23 | Bản phát hành chuẩn hóa hoàn chỉnh theo cấu trúc UM10204; đồng bộ 100% với thư viện đã kiểm chứng `components/ds_proto/` (`ds_proto.h` / `DSWire`, 3 HAL, kết quả đo live `ESP32-C3 ↔ ESP8266EX`). |
| **0.9** | 2026-12-21 | Áp dụng toàn bộ hạng mục rà soát `A1–A4, B1, B2, B4, B5, C1, C4, D`: gộp `CTRL_SYNC`, `DS_ATYPE_DONE`, `CTRL_STATS` trong `EOF_LINGER`, payload động `16/32/64 B`, re-slice an toàn theo byte `offset`, kiểm chứng bất biến `ds_config_verify_invariants()`. |
| **0.5** | 2026-12-20 | Chuyển sang tầng vật lý **Pure Data-Strobe 2 dây** (`D`, `S`), bỏ phụ thuộc định thời khung UART/bất đồng bộ. |
| **0.1** | 2026-12-19 | Bản nháp ban đầu: cơ chế đo lường tích hợp Rx, quy tắc an toàn điện & GPIO. |

---

## 1. Giới thiệu (Introduction)

Trong các hệ thống nhúng dùng vi điều khiển phổ thông (ESP32, ESP32-C3, ESP8266), nhu cầu truyền dữ liệu nhị phân tốc độ cao giữa hai nhân CPU hoặc giữa hai bo mạch chỉ qua **02 dây tín hiệu vật lý** mà **không sử dụng ngoại vi phần cứng** (UART, SPI, I2C, I2S) và **không có linh kiện đệm/điện trở kéo ngoài** đặt ra 3 bài toán cốt lõi:

1. **Khôi phục xung nhịp trên dây dài:** Dây dẫn từ 10 cm đến hàng chục mét làm tăng điện dung ký sinh $C_b$, kéo dài thời gian sườn lên $T_{\text{rise}}$ và gây lệch pha (skew) giữa hai dây nếu truyền tách riêng Clock và Data.
2. **Thích nghi không cần biết trước chiều dài dây:** Người dùng không cấu hình thủ công độ dài dây hay baud rate; hệ thống phải tự dò ngưỡng an toàn, tự tăng tốc khi dây ngắn và tự lùi tốc khi dây dài/nhiễu.
3. **An toàn phần cứng & phục hồi toàn vẹn:** Hai đầu bán song công phải tuyệt đối không đấu `Push-Pull` ngược chiều, chịu được nhiễu EMI, mất gói, rút/cắm dây nóng mà vẫn bảo đảm **0 byte mất, 0 byte lặp, đúng thứ tự**.

Tài liệu này giúp **kỹ sư thiết kế IP** nắm trọn đặc tả vật lý, khung truyền, định thời, bất biến toán học và máy trạng thái, đồng thời giúp **kỹ sư tích hợp hệ thống** đưa thư viện `ds_proto` vào ứng dụng ESP-IDF hoặc Arduino/ESP8266 chỉ trong vài dòng mã.

---

## 2. Đặc điểm & kiến trúc tổng quan của DSAd (Features & Overview)

### 2.1. Các đặc điểm cốt lõi
- **Chỉ cần 02 dây tín hiệu (`D` và `S`) + `GND` chung:** Trạng thái nghỉ chuẩn là **`INPUT + PULL-UP` nội** `(1, 1)`, không cần điện trở kéo ngoài hay IC đệm.
- **Mã hóa Pure Data-Strobe (chuẩn SpaceWire / IEEE 1355):** Đúng 1 và chỉ 1 dây đổi trạng thái ở mỗi bit → đồng hồ ảo `Clock_virtual = D ⊕ S` lật ở 100% số bit, `0` bảng tra LUT, miễn nhiễm skew giữa hai dây.
- **12 bậc tốc độ thích nghi (`RATE 0..11`):** Tốc độ bit thô từ `25 kbps` (`T_hold = 40 µs`, `16 B`) lên tới `1.67 Mbps` (`T_hold = 0.6 µs`, `64 B`), tự điều chỉnh số mẫu Majority Vote (`N = 9/7/5/3`) và dòng lái (`5 mA / 20 mA`).
- **Xử lý lỗi & phục hồi toàn diện:** Stop-and-Wait ARQ, `CRC-16-CCITT`, `CRC-8-AUTOSAR`, `CRC-32 IEEE`, `IDLE_QUALIFY`, `Trial/Auto-Revert`, `CTRL_SYNC` / `DS_ATYPE_DONE`, và re-slice an toàn theo byte `offset`.
- **Kiến trúc thư viện tách lớp kiểu driver:** Hỗ trợ cả **API 1 dòng kiểu `Wire.h`** (`ds_proto.h`: `ds_link_t` C / `DSWire` C++) lẫn **Driver API đầy đủ** (`ds_tx.h`, `ds_rx.h`, `ds_diag.h`) chạy song song 2 nhân không cần mutex ngoài.

### 2.2. Định nghĩa thuật ngữ

#### Table 2. Định nghĩa thuật ngữ trong giao thức DSAd

| Thuật ngữ | Mô tả |
| :--- | :--- |
| **Tx (Transmitter)** | Bên khởi xướng phiên truyền (`Wake` + `CTRL_SYNC`), phát các khung `DATA`/`DATA_EOF`/`CTRL_STATS` và thu `ACK`. |
| **Rx (Receiver)** | Bên lắng nghe ở `RX_IDLE`, nhận dữ liệu, đánh giá chất lượng kênh qua Majority Vote và phản hồi `ACK`. |
| **D (Data line)** | Dây dữ liệu; sau mỗi cạnh chuyển hợp lệ trong thân khung, mức logic của `D` chính là giá trị bit thu được. |
| **S (Strobe line)** | Dây đồng bộ; chỉ đảo trạng thái khi bit kế tiếp giống bit trước (`b == D_prev`) để bảo đảm luôn có 1 cạnh chuyển. |
| **Half-Duplex** | Bán song công: tại một thời điểm chỉ một bên được phép lái `OUTPUT` (Push-Pull); bên còn lại luôn ở `INPUT + PULL-UP`. |
| **Base Mode (`RATE 0`)** | Chế độ tốc độ nền an toàn nhất (`T_hold = 40 µs`, `N = 9`, `5 mA`, `16 B`), dùng để mở phiên và hội tụ phục hồi. |
| **Trial / Commit** | Cơ chế đổi tốc độ 2 pha: Rx gửi `ACK` ở tốc độ mới `R_new` và chờ `SOF` kế tiếp trong `800 µs`; quá hạn tự lùi về `R_old`. |
| **IDLE_QUALIFY** | Khoảng thời gian dây phải giữ yên ở `(1, 1)` (`min(80 µs, 2 × T_hold)`) sau lỗi khung trước khi Rx mở lại bộ bắt `SOF`. |
| **Re-slice (`C1`)** | Cắt lại kích thước gói về `16 B` từ đúng byte `offset` hiện tại khi phục hồi từ `RATE 6..11` (`32/64 B`) về `RATE 0`. |

### 2.3. Mô hình kết nối hệ thống

```text
  [Cấu hình A: Dual-Core ESP32-WROOM-32]         [Cấu hình B: Liên bo mạch ESP32-C3 <-> ESP8266]
  +-------------------------------------+        +------------------+         +------------------+
  |  ESP32-WROOM-32 (240 MHz, 2 Core)   |        | ESP32-C3 (160MHz)|   D     | ESP8266EX (160M) |
  |  +---------------+  +------------+  |        |   GPIO 3 (D) <---+---------+---> GPIO 4 (D2)  |
  |  | Core 0: Tx    |  | Core 1: Rx |  |        |   GPIO 4 (S) <---+---------+---> GPIO 5 (D1)  |
  |  | GPIO 18 (D) o-+--+-o GPIO 25  |  |        |   GND        ----+---------+---- GND          |
  |  | GPIO 19 (S) o-+--+-o GPIO 26  |  |        | (KHÔNG nối 3V3!) |   S     | (CẤM GPIO 16!)   |
  |  +---------------+  +------------+  |        +------------------+         +------------------+
  +-------------------------------------+
```
*Figure 1. Các mô hình kết nối vật lý chuẩn của DSAd (2 dây tín hiệu `D`, `S` + `GND` chung, không linh kiện ngoài).*

### 2.4. Khả năng áp dụng tính năng theo cấu hình

#### Table 3. Mức độ áp dụng tính năng DSAd (`M` = Bắt buộc, `O` = Tùy chọn, `n/a` = Không áp dụng)

| Tính năng | Dual-Core 1 MCU (ESP32) | Liên MCU 2 chiều (C3 ↔ 8266) | Mock Bus (Kiểm thử) |
| :--- | :---: | :---: | :---: |
| Mã hóa Data-Strobe 2 dây (`D`, `S`) | M | M | M |
| `Wake` / `SOF` / Active Push-Pull `STOP` | M | M | M |
| `CTRL_SYNC` & `DS_ATYPE_DONE` | M | M | M |
| `CRC-16-CCITT` & `CRC-8-AUTOSAR` | M | M | M |
| Thích nghi tốc độ 12 bậc (`RATE 0..11`) | M | M *(kẹp theo trần HAL)* | M |
| Điều khiển dòng lái (`5 mA / 20 mA`) | M | O *(no-op trên ESP8266)* | n/a |
| `CTRL_STATS` & đo Goodput / Raw PDR | O | O | O |
| Ghim 2 nhân (`xTaskCreatePinnedToCore`) | M *(ở `main.c`)* | n/a | n/a |
| Tiêm lỗi tự động (`DS_MOCK_FAULT_*`) | n/a | n/a | O |

---

## 3. Giao thức tầng Bus DSAd (The DSAd Bus Protocol)

### 3.1. Tín hiệu `D`, `S` và trạng thái nghỉ `IDLE`
Cả `D` và `S` đều là đường dây hai chiều bán song công được kéo lên nguồn dương `VDD` (3.3 V) bằng điện trở kéo lên nội của GPIO (`~45 kΩ`). Khi bus rỗi (**`IDLE`**), cả hai đầu đặt ở chế độ **`INPUT + PULL-UP`**, mức logic trên bus là **`(D, S) = (1, 1)`**.

### 3.2. Mức logic & ngưỡng chuyển mạch
DSAd hoạt động ở chuẩn CMOS 3.3 V (`VDD = 3.3 V`). Mức logic đầu vào tuân theo ngưỡng chuẩn CMOS:
- Mức thấp **`0` (LOW):** $V_{IL} \le 0.3 \times V_{DD}$ (`≤ 0.99 V` ở `3.3 V`).
- Mức cao **`1` (HIGH):** $V_{IH} \ge 0.7 \times V_{DD}$ (`≥ 2.31 V` ở `3.3 V`).

### 3.3. Quy tắc truyền bit & tính hợp lệ dữ liệu (Data-Strobe Encoding)
Mỗi byte được truyền nối tiếp theo thứ tự **MSB trước (bit 7 → bit 0)**. Giả sử trạng thái dây hiện tại là `(D_prev, S_prev)` (ngay sau `SOF`, `(D_prev, S_prev) = (0, 0)`), luật phát bit tiếp theo `b ∈ {0, 1}` là:

- Nếu **`b != D_prev`**: đổi dây **`D = b`**, giữ nguyên **`S = S_prev`**.
- Nếu **`b == D_prev`**: giữ nguyên **`D = D_prev`**, đảo dây **`S = !S_prev`**.

**Hai tính chất quyết định:**
1. **Không có skew giữa hai dây trong thân khung:** Mỗi bit chỉ thay đổi đúng 1 dây bằng đúng 1 lệnh ghi thanh ghi atomic (`W1TS` hoặc `W1TC`).
2. **Đồng hồ ẩn tự đồng bộ:** Biểu thức `Clock_virtual = D ⊕ S` đảo mức tại **mọi bit** kể cả chuỗi toàn `0x00` hay `0xFF`. Bên nhận đọc trực tiếp giá trị bit tại **`b = D_curr`**.

```text
          IDLE  SOF   b0=1  b1=1  b2=0  b3=0  b4=1  b5=0  STOP  IDLE
Wire D:  ──────┐     ┌───────────┐           ┌─────┐     ┌──────────
               └─────┘           └───────────┘     └─────┘
Wire S:  ──────┐           ┌───────────┐                 ┌──────────
               └───────────┘           └─────────────────┘
D ⊕ S :  ────────────┌─────┐     ┌─────┐     ┌─────┐     ┌──────────
 (Clk)               │     └─────┘     └─────┘     └─────┘
Bit thu:             D=1   D=1   D=0   D=0   D=1   D=0
Thời lượng:    1×Th  1×Th  1×Th  1×Th  1×Th  1×Th  1×Th  1×Th
```
*Figure 2. Quy tắc truyền bit Pure Data-Strobe cho chuỗi `1, 1, 0, 0, 1, 0` (Th = `T_hold`).*

### 3.4. Các ký hiệu ngoài băng: `Wake`, `SOF`, `STOP` và tách bạch `A2`
Vì trong thân khung hợp lệ không bao giờ có cả 2 dây đổi cùng lúc, sự kiện đổi đồng thời hai dây được dành riêng cho 3 ký hiệu điều khiển vật lý:

1. **Ký hiệu `Wake`:** Tx giành bus, kéo đồng thời `(1, 1) → (0, 0)` giữ liên tục **`T_wake = 150 µs`**, kéo pre-charge `(1, 1)` rồi nhả `INPUT + PULL-UP` nghỉ **`T_wake_gap = 200 µs`**. Rx phát hiện qua ngắt sườn xuống, kiểm tra debounce `(0, 0)` giữ liên tục **`≥ 80 µs`** rồi trở về `(1, 1)` mới công nhận `Wake` hợp lệ.
2. **Ký hiệu `SOF` (Start of Frame):** Tx kéo đồng thời `(1, 1) → (0, 0)` giữ đúng **`1 × T_hold(R)`** rồi phát ngay bit đầu tiên `b0` của `HDR0` (hoặc `ACTRL`).
3. **Tách bạch `Wake` và `SOF` (`A2`):** Vì `SOF` dài nhất ở `RATE 0` là `40 µs` trong khi `Wake` dài `150 µs`, nếu trong bộ thu `ds_phy_recv_raw()` thấy `(0, 0)` giữ liên tục **`≥ 80 µs`** trước bit 0, Rx lập tức thoát critical section, đợi dây về `(1, 1)` và trả mã **`DS_ERR_WAKE_DETECTED`** (không tăng `err_ds_violation`) để hạ về `RATE 0` đón `CTRL_SYNC`.
4. **Ký hiệu `STOP` (Active Push-Pull Pre-charge):** Sau bit cuối cùng của CRC, Tx **chủ động lái Push-Pull `(1, 1)`** giữ **`1 × T_hold(R)`** để nạp nhanh điện dung dây dài lên 3.3 V (triệt tiêu trễ RC ~80 µs nếu chỉ thả nổi qua pull-up nội 45 kΩ), sau đó mới tắt `OUTPUT` nhả về `INPUT + PULL-UP`.

```text
  [Ký hiệu Wake]                                [Ký hiệu SOF & STOP của 1 khung]
  D,S: ────┐         ┌──────────────            D,S: ────┐     ┌──[Thân khung D-S]──┐     ┌────
           └─────────┘                                   └─────┘                    └─────┘
         (0,0) 150µs  (1,1) gap 200µs                  SOF (0,0)                  STOP (1,1)
         Rx debounce >= 80µs                            1×T_hold                  PP 1×T_hold -> INPUT
```
*Figure 3. Ký hiệu ngoài băng `Wake`, `SOF` và `STOP` (Active Push-Pull Pre-charge).*

### 3.5. Cửa sổ lấy mẫu Majority Vote (`[20%..75%]`), chấm điểm kênh (`A3`) & `IDLE_QUALIFY`
Tại mỗi bit `k`, Rx theo dõi đồng thời hai dây trong một lệnh đọc thanh ghi duy nhất (`REG_READ(GPIO_IN_REG)`). Khi `(D != D_prev) || (S != S_prev)` (giới hạn `T_bit_timeout = 200 µs`), Rx chốt mốc **`t_edge[k] = CCOUNT`**:

```text
  t_edge[k]          0.20·Th                       0.75·Th        1.00·Th
     |◄── né T_rise ──►|◄──── lấy N mẫu lẻ (step) ────►|◄── chừa 25% ──►|
     |    & ringing    |  s0   s1   s2  ...  s(N-1)    |  đón cạnh k+1  |
  ───┘                 ▲    ▲    ▲         ▲           |                └─── cạnh k+1
```
*Figure 4. Cửa sổ lấy `N` mẫu lẻ Majority Vote quanh mốc cạnh `t_edge[k]` (reset mốc về 0 ở mỗi bit, không tích lũy trôi pha).*

- **Số mẫu `N` (`vote_n`) & ngưỡng thắng (`vote_thresh`):** Tra theo `DS_RATE_TABLE[rate_id]` (`N = 9 → 5`, `N = 7 → 4`, `N = 5 → 3`, `N = 3 → 2`).
- **Quy tắc tính mẫu đúng / sai (`A3`):**
  - **Dây đổi trạng thái:** mẫu khớp bit thắng cộng vào `right_samples`, mẫu ngược cộng vào `wrong_samples`.
  - **Dây đứng yên:** **không** cộng vào `right_samples`; nếu có mẫu lệch do xuyên âm (crosstalk) thì **chỉ cộng vào `wrong_samples`**.
- **Lọc lỗi PHY:**
  - **Glitch Reject:** Nếu sau voting `(D_curr == D_prev && S_curr == S_prev)` → hủy cạnh giả (không tăng chỉ số bit), tăng `glitch_count`, tối đa `3` lần liên tiếp/bit (vượt → `DS_ERR_GLITCH_FLOOD`).
  - **`DS_VIOLATION`:** Nếu sau voting cả hai dây cùng đổi → hủy khung ngay, trả `DS_ERR_DS_VIOLATION`, **im lặng không phát ACK**.
  - **`IDLE_QUALIFY` (`T_idle_rearm`):** Sau mọi lỗi khung, Rx bắt buộc thấy `(1, 1)` liên tục tối thiểu `min(80 µs, 2 × T_hold(R_old))` trước khi mở lại bộ bắt `SOF`.

### 3.6. Định dạng khung truyền, gói điều khiển & chuẩn CRC

```text
  Khung DATA / DATA_EOF / CTRL (4 .. 68 byte, Tx -> Rx):
  +-----------------------+-------------------------------+-------------------+-------------------+
  |         HDR0          |             HDR1              | PAYLOAD (0..64 B) |  CRC-16-CCITT BE  |
  | [7]SEQ | [6:0]LEN     | [7:6]TYPE [5]RTY [4]0 [3:0]R  | <= max_payload(R) |  MSB (1B) LSB (1B)|
  +-----------------------+-------------------------------+-------------------+-------------------+

  Khung ACK (cố định 3 byte, Rx -> Tx):
  +-----------------------------------------+-----------------------------+-----------------------+
  |                  ACTRL                  |         CH_QUALITY          |     CRC-8-AUTOSAR     |
  | [7:6]ATYPE [5]ASEQ [4]DUP [3:0]ECHO_R   | [7]GLITCH_W | [6:0]ERR_PCT  |        (1 byte)       |
  +-----------------------------------------+-----------------------------+-----------------------+
```
*Figure 5. Cấu trúc bit của khung `DATA`/`DATA_EOF`/`CTRL` và khung `ACK`.*

#### Table 4. Đặc tả từng trường bit của khung `DATA`/`CTRL` và `ACK`

| Byte | Bit | Tên trường | Giá trị & ý nghĩa |
| :--- | :---: | :--- | :--- |
| **`HDR0`** | `7` | `SEQ` | Số thứ tự Stop-and-Wait luân phiên `0 / 1`. |
| **`HDR0`** | `6:0` | `LEN` | Độ dài payload (`0..64`), phải `≤ max_payload(R_old)`. |
| **`HDR1`** | `7:6` | `TYPE` | `00` = `DS_TYPE_DATA`, `01` = `DS_TYPE_DATA_EOF`, `10` = `DS_TYPE_CTRL`. |
| **`HDR1`** | `5` | `RETRY` | `0` = lần phát đầu, `1` = phát lại. |
| **`HDR1`** | `4` | `RSVD` | Dự phòng, luôn đặt `0`. |
| **`HDR1`** | `3:0` | `RATE_ID` | `0..11` — tốc độ mục tiêu `R_new` cho `ACK` và khung kế tiếp *(khóa `= R_old` trên `DATA_EOF`)*. |
| **`ACTRL`** | `7:6` | `ATYPE` | `00` = `DS_ATYPE_ACK`, `01` = `DS_ATYPE_DONE`, `10` = `DS_ATYPE_CTRL_ACK`. |
| **`ACTRL`** | `5` | `ACK_SEQ` | Xác nhận `SEQ` vừa nhận; với `CTRL_ACK`, trả `expected_seq` của Rx. |
| **`ACTRL`** | `4` | `DUP_FLAG` | `1` nếu là gói trùng `SEQ` hoặc nối tiếp phiên đã mở. |
| **`ACTRL`** | `3:0` | `CUR_RATE_ECHO` | Tốc độ Rx thực sự dùng để phát gói `ACK` này (`R_new` hoặc `R_old`). |
| **`CH_QUALITY`** | `7` | `GLITCH_WARN` | `1` khi `glitch_count ≥ 2` (`DS_GLITCH_WARN_THRESH`, `C4`). |
| **`CH_QUALITY`** | `6:0` | `ERR_RATIO_PCT` | `0..100` = `min(100, (wrong_samples × 100) / right_samples)`. |

#### Table 5. Đặc tả 2 gói điều khiển (`TYPE = DS_TYPE_CTRL`)

| Gói | `opcode` | `LEN` | Bố cục payload (Little-Endian cho `uint32`) | Chức năng |
| :--- | :---: | :---: | :--- | :--- |
| **`CTRL_SYNC`** | `0x01` | `8 B` | `[0x01, session_id, pattern_id, tx_seq, total_bytes(4B LE)]` | Mở phiên mới (`session_id` mới), nối tiếp phiên (`dup=1`, trả `expected_seq`), hoặc báo xong (`DS_ATYPE_DONE`). |
| **`CTRL_STATS`** | `0x03` | `9 B` | `[0x03, total_tx_frames(4B LE), global_crc32(4B LE)]` | Gửi 1 chiều ở `R_old` ngay sau `ACK` cuối (nằm trong `RX_EOF_LINGER = 10 ms`) để Rx tính Raw PDR & đối chiếu `CRC-32`. |

#### Table 6. Đặc tả thuật toán CRC & vector kiểm chứng chuẩn

| Thuật toán | Phạm vi áp dụng | Đa thức | Init | XorOut | Vector `"123456789"` |
| :--- | :--- | :---: | :---: | :---: | :---: |
| **CRC-16-CCITT** | `[HDR0, HDR1, PAYLOAD]` (2 B Big-Endian) | `0x1021` (MSB-first) | `0xFFFF` | `0x0000` | **`0x29B1`** |
| **CRC-8-AUTOSAR** | `[ACTRL, CH_QUALITY]` (1 B) | `0x2F` (MSB-first) | `0xFF` | `0xFF` | **`0xDF`** |
| **CRC-32 IEEE** | Cộng dồn toàn bộ payload phiên | `0xEDB88320` (reflected) | `0x00000000` | chuẩn IEEE | **`0xCBF43926`** |

#### Table 7. Ví dụ khung thực tế từng byte (đã kiểm chứng CRC chính xác)

| Ví dụ | Tham số khung | Chuỗi byte hoàn chỉnh (Hex) | Độ dài |
| :--- | :--- | :--- | :---: |
| **1. `CTRL_SYNC`** | `SEQ=0, LEN=8, CTRL, RATE=0`, `sid=1, pat=0, tx_seq=0, total=4096` | `08 80 01 01 00 00 00 10 00 00 A8 11` | `12 B` (`98 tr`) |
| **2. `DATA` `"TEST"`** | `SEQ=0, LEN=4, DATA, RTY=0`, đề nghị nâng `RATE=1`, payload `"TEST"` | `04 01 54 45 53 54 AA EA` | `8 B` (`66 tr`) |
| **3. `ACK` phản hồi** | `ATYPE=ACK, ASEQ=0, DUP=0, ECHO=1`, `GLITCH=0, ERR=0%` | `01 00 AE` | `3 B` (`26 tr`) |
| **4. `CTRL_STATS`** | `SEQ=0, LEN=9, CTRL, RATE=3`, `frames=256`, `crc32=0xE0E11C5A` | `09 83 03 00 01 00 00 5A 1C E1 E0 9B 29` | `13 B` (`106 tr`) |

### 3.7. Quy trình một phiên truyền hoàn chỉnh

```text
  Tx (R=0) : [Wake 150µs][gap 200µs][CTRL_SYNC] ──>         [DATA#0 R0->R0] ──>         [DATA#1 R0->R1] ──>        [DATA#2 ở R1] ... [DATA_EOF ở Rk] ──>         [CTRL_STATS ở Rk]
  Rx (R=0) : [IRQ>=80µs, t_wake]    [CTRL_ACK(0)] <──       [t_data_start, ACK(R0)] <── [ACK ở R1 + TRIAL] <──     [Commit R1]   ... [Chốt t_end, ACK] <──       [Lưu stats -> DS_OK]
```
*Figure 6. Toàn bộ vòng đời một phiên truyền thành công từ xung `Wake` đến `CTRL_STATS`.*

### 3.8. Quy tắc định thời Tx (`A1`), Critical Section Rx (`B4`) & tranh chấp bus
- **Thao tác thanh ghi atomic:** Cấm read-modify-write; dùng `W1TS`/`W1TC` và nạp mức `(1, 1)` trước khi bật `OUTPUT` (0 glitch).
- **Single-exit `goto cleanup:`:** Mọi nhánh thoát trong `ds_phy`, `ds_tx`, `ds_rx` đều đi qua `cleanup:` để thoát critical section và nhả bus về `INPUT + PULL-UP`.
- **Tx không khóa ngắt (`A1`):** Sau mỗi cạnh bit, Tx tính `t_next = ds_hal_get_cycles() + hold_cycles` (không cộng dồn) → ngắt hệ thống không bao giờ làm co ngắn bit kế tiếp.
- **Rx bọc critical section nguyên khung (`B4`):** Tối đa `6.48 ms` ở `RATE 0` (thấp xa ngưỡng IWDT `300 ms`).
- **Khoảng đệm đảo chiều:** Rx đợi `T_guard_rx(R) = max(15 µs, 4 × T_hold(R))` và chỉ phát nếu `now - t_frame_end < 400 µs`; Tx đợi `T_guard_tx(R) = max(20 µs, 4 × T_hold(R))` sau `ACK`.

---

## 4. Điều khiển tốc độ thích nghi & máy trạng thái (Adaptive Rate & FSM)

### 4.1. Bảng 12 cấu hình tốc độ (`DS_RATE_TABLE[0..11]`)

#### Table 8. Bảng cấu hình tốc độ `DS_RATE_TABLE` (chu kỳ tham chiếu ở `240 MHz`, tự scale động theo `ds_hal_cpu_freq_mhz()`)

| `RATE_ID` | Tốc độ thô | $T_{\text{hold}}$ (`hold_ns`) | Cycles @ 240 MHz (`start`/`step`) | `vote_n` (`thresh`) | `drive_low` | `max_payload` | `T_data_max` (tr) | Dải dây mục tiêu |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **0 (Base)** | 25 kbps | 40.00 µs (40,000 ns) | 9600 (1920/660) | 9 (5) | `1` (5 mA) | **16 B** | **6.48 ms** (162) | Mọi dây (mở phiên / phục hồi) |
| **1** | 50 kbps | 20.00 µs (20,000 ns) | 4800 (960/330) | 9 (5) | `1` (5 mA) | **16 B** | 3.24 ms (162) | Dây rất dài (~20–30 m) |
| **2** | 80 kbps | 12.50 µs (12,500 ns) | 3000 (600/206) | 9 (5) | `1` (5 mA) | **16 B** | 2.03 ms (162) | Dây dài (~10–20 m) |
| **3** | 125 kbps | 8.00 µs (8,000 ns) | 1920 (384/132) | 9 (5) | `1` (5 mA) | **16 B** | 1.30 ms (162) | Dây dài (~5–10 m) / Trần 8266 |
| **4** | 200 kbps | 5.00 µs (5,000 ns) | 1200 (240/82) | 9 (5) | `1` (5 mA) | **16 B** | 0.81 ms (162) | Dây trung bình (~3–5 m) |
| **5** | 300 kbps | 3.33 µs (3,333 ns) | 800 (160/55) | 9 (5) | `1` (5 mA) | **16 B** | 0.54 ms (162) | Dây trung bình (~2–3 m) |
| **6** | 400 kbps | 2.50 µs (2,500 ns) | 600 (120/41) | 9 (5) | `0` (20 mA) | **32 B** | 0.725 ms (290) | Dây ngắn–TB (~1–2 m) |
| **7** | 500 kbps | 2.00 µs (2,000 ns) | 480 (96/33) | 9 (5) | `0` (20 mA) | **32 B** | 0.580 ms (290) | Dây ngắn (~0.5–1 m) |
| **8** | 667 kbps | 1.50 µs (1,500 ns) | 360 (72/33) | 7 (4) | `0` (20 mA) | **32 B** | 0.435 ms (290) | Dây ngắn (~0.3–0.5 m) |
| **9** | 833 kbps | 1.20 µs (1,200 ns) | 288 (58/39) | 5 (3) | `0` (20 mA) | **64 B** | 0.655 ms (546) | Dây 10–30 cm / Trần C3 |
| **10** | 1.11 Mbps | 0.90 µs (900 ns) | 216 (43/29) | 5 (3) | `0` (20 mA) | **64 B** | 0.491 ms (546) | Dây ngắn 10–20 cm (240 MHz) |
| **11** | 1.67 Mbps | 0.60 µs (600 ns) | 144 (29/39) | 3 (2) | `0` (20 mA) | **64 B** | 0.328 ms (546) | Dây cực ngắn ~10 cm (240 MHz) |

### 4.2. Thuật toán Hysteresis 3 vùng (`ds_adapt.c`)
- **Tham số:** `DS_ADAPT_TH_UP_PCT = 3%`, `DS_ADAPT_TH_DOWN_PCT = 15%`, `DS_ADAPT_K_UP_FAST = 2` gói tốt liên tiếp, `DS_ADAPT_COOLDOWN = 12` gói.
- **Vùng xấu (`err_ratio_pct > 15%`):** giảm ngay `next_rate = max(0, cur_rate - 1)`, xóa `good_streak`, đặt `cooldown_cnt = 12`.
- **Vùng cảnh báo (`glitch_warn == 1` hoặc `3% ≤ err_ratio_pct ≤ 15%`):** giữ nguyên `cur_rate`, xóa `good_streak`.
- **Vùng tốt (`err_ratio_pct < 3%` và `glitch_warn == 0`):** giảm `cooldown_cnt` nếu `> 0`; khi hết cooldown, đủ `2` ACK sạch liên tiếp thì đề nghị `next_rate = min(max_rate, cur_rate + 1)`.
- **Khi timeout / lỗi ACK (`ds_adapt_on_timeout`):** nếu đang thử tăng tốc (`next_rate > cur_rate`) → hủy về `cur_rate`; ngược lại giảm `cur_rate--`; luôn nạp `cooldown_cnt = 12`.

### 4.3. Đổi tốc độ 2 pha: Trial / Commit / Auto-Revert

```text
  [Nhánh thành công]
  Tx: [DATA ở R_old, mang RATE_ID=R_new] ──> [Nhận ACK ở R_new] -> Commit R_new -> [DATA kế tiếp ở R_new]
  Rx: [Nhận DATA ở R_old] -> [Đổi R_new, gửi ACK] -> [TRIAL chờ SOF <= 800µs] -> [Thấy SOF -> Commit R_new]

  [Nhánh mất ACK ở R_new — Case B1]
  Tx: [DATA ở R_old, RATE_ID=R_new] ──> [500µs TO] -----(chờ tới 2600µs)-----> [RETRY ở R_old, RATE_ID=R_old]
  Rx: [Nhận DATA] -> [ACK ở R_new (mất)] -> [TRIAL 800µs hết hạn -> Auto-Revert R_old] ──► đón đúng RETRY!
```
*Figure 7. Cơ chế đổi tốc độ 2 pha (Trial / Commit) và tự lùi an toàn (Auto-Revert) khi mất ACK ở tốc độ mới.*

### 4.4. Máy trạng thái Tx & Rx

#### Table 9. Máy trạng thái phía phát (`ds_tx_state_t`)

| Trạng thái | Hành động chính | Điều kiện chuyển |
| :--- | :--- | :--- |
| `TX_STATE_IDLE` | Chân ở `INPUT + PULL-UP`, chờ lệnh gửi | Gọi `send_buf`/`send_stream` → `TX_STATE_WAKE_SYNC` |
| `TX_STATE_WAKE_SYNC` | Ở `RATE 0`, phát `Wake (150 µs)` + nghỉ `200 µs` + `CTRL_SYNC`, đợi `CTRL_ACK` (`500 µs`) | `CTRL_ACK` → đồng bộ `offset`, vào `TX_STATE_SEND_DATA`; `DS_ATYPE_DONE` → `TX_STATE_DONE`; lặp mỗi `100 ms`; quá `3000 ms` → `DS_ERR_LINK_LOST` |
| `TX_STATE_SEND_DATA` | Cắt payload `≤ max_payload(R_old)` từ `offset`, phát `DATA`/`DATA_EOF` (mang `R_new`) ở `R_old` | Sau `STOP` & nhả bus → `TX_STATE_WAIT_ACK` |
| `TX_STATE_WAIT_ACK` | Đợi `SOF` (`500 µs`), thu `ACK (3 B)` ở `R_new`, kiểm tra `CRC-8`, `ACK_SEQ`, `ECHO` | OK → commit `offset`, cập nhật `ds_adapt`; nếu `DATA_EOF` → gửi `CTRL_STATS` ở `R_old` → `TX_STATE_DONE`; ngược lại đợi `T_guard_tx` → `TX_STATE_SEND_DATA`; lỗi → `TX_STATE_RETRY_WAIT` |
| `TX_STATE_RETRY_WAIT` | Gọi `ds_adapt_on_timeout()`, đợi đủ `1700 µs` (cùng rate) hoặc `2600 µs` (đổi rate) | `retries < 3` → phát lại gói cũ (`RETRY=1, RATE_ID=R_old`); đủ 4 lần fail → `TX_STATE_RECOVER_BASE` |
| `TX_STATE_RECOVER_BASE` | Nghỉ `65 ms`, hạ `R_old = 0`, reset `ds_adapt` | Hết `65 ms` (chưa quá `3000 ms`) → `TX_STATE_WAKE_SYNC` |
| `TX_STATE_DONE` | Nhả bus `INPUT + PULL-UP`, trả `DS_OK` & `ds_tx_stats_t` | → `TX_STATE_IDLE` |

#### Table 10. Máy trạng thái phía nhận (`ds_rx_state_t`)

| Trạng thái | Hành động chính | Điều kiện chuyển |
| :--- | :--- | :--- |
| `RX_STATE_IDLE` | Ngủ chờ Wake IRQ (`wait_wake_ms`), debounce `(0,0) ≥ 80 µs` rồi `(1,1)` | Hợp lệ → ghi `t_wake_cand` → `RX_STATE_WAIT_SYNC`; hết hạn → `DS_ERR_TIMEOUT_WAKE` |
| `RX_STATE_WAIT_SYNC` | Ở `RATE 0`, chờ `CTRL_SYNC` tối đa `100 ms` | Phiên mới → reset stats, `CTRL_ACK(0)` → `RX_STATE_WAIT_DATA`; trùng & đang mở → `CTRL_ACK(expected_seq, dup=1)` → `RX_STATE_WAIT_DATA`; trùng & đã xong → `ACK(DS_ATYPE_DONE)` → `RX_STATE_IDLE`; quá `100 ms` → `FALSE_WAKE` → `RX_STATE_IDLE` |
| `RX_STATE_WAIT_DATA` | Thu khung D-S ở `R_old` (bọc critical section); kiểm tra `CRC-16` & `LEN` | Hợp lệ → `RX_STATE_SEND_ACK`; `DS_ERR_WAKE_DETECTED` → `RATE 0` + `RX_STATE_WAIT_SYNC`; lỗi khung → im lặng + `IDLE_QUALIFY`; im lặng `> 50 ms` (`R_old > 0`) → `RX_STATE_WAIT_BASE_RECOVERY`; quá `2000 ms` → `DS_ERR_TIMEOUT_SESSION` |
| `RX_STATE_SEND_ACK` | Nếu `SEQ` mới: gọi `on_payload_cb`, cập nhật `CRC-32` (`DATA_EOF` chốt `t_end`). Kiểm tra `< 400 µs`, đợi `T_guard_rx`, phát `ACK` ở `R_new` | Quá `400 µs` → hủy `ACK` (`DEADLINE_MISS`); xong `DATA_EOF` → `RX_STATE_EOF_LINGER`; `R_new != R_old` → `RX_STATE_WAIT_DATA_TRIAL`; ngược lại → `RX_STATE_WAIT_DATA` |
| `RX_STATE_WAIT_DATA_TRIAL` | Chờ `SOF` kế tiếp ở `R_new` tối đa `800 µs` | Thấy `SOF` → chốt `R_new` → `RX_STATE_WAIT_DATA`; quá `800 µs` → Auto-Revert `R_old` → `RX_STATE_WAIT_DATA` |
| `RX_STATE_WAIT_BASE_RECOVERY` | Ở `RATE 0` (giữ `expected_seq` & stats), chờ `Wake + CTRL_SYNC` tối đa `2000 ms` | Nhận `CTRL_SYNC` → `CTRL_ACK` → `RX_STATE_WAIT_DATA`; quá `2000 ms` → `DS_ERR_TIMEOUT_SESSION` |
| `RX_STATE_EOF_LINGER` | Giữ `INPUT + PULL-UP` trong `10 ms` sau `ACK` cuối | Nhận `CTRL_STATS` → lưu stats → `DS_OK`; `DATA_EOF` trùng → `ACK(dup=1)` (giữ `t_end`); `CTRL_SYNC` mới → `RX_STATE_WAIT_DATA`; hết `10 ms` → `DS_OK` |

---

## 5. Toàn bộ 18 kịch bản truyền & phục hồi (Transmission Scenarios & Fault Recovery)

### 5.1. Nhóm kịch bản chuẩn (`S1–S4`)
- **S1 — Phiên đa khung thích nghi hoàn chỉnh:** Theo *Figure 6*: `Wake` → `CTRL_SYNC` → `DATA` (leo tốc độ dần từ `RATE 0` đến trần ổn định của dây) → `DATA_EOF` (khóa `R_old`) → `ACK` cuối → `CTRL_STATS` trong `RX_EOF_LINGER (10 ms)`.
- **S2 — Gói ngắn (`1 B`, `≤ 16 B`) & kích thước lẻ (`1001 B`):** Khi `total_bytes ≤ 16 B`, khung đầu là `DATA_EOF` (`RATE_ID = 0`). Khi không chia hết cho `max_payload`, gói cuối mang đúng phần dư; Rx xác nhận `valid_unique_payload_bytes == expected_total_bytes` và `CRC-32`.
- **S3 — Truyền bán song công 2 chiều xen kẽ trên cùng cặp dây:** Mọi hàm kết thúc đều nhả chân về `INPUT + PULL-UP`; bên A và bên B luân phiên gọi `ds_send()` / `ds_receive()` (facade `ds_proto.h` tự hủy/tạo handle sạch không xung đột ISR).
- **S4 — Song song 2 nhân trên 1 board ESP32-WROOM-32:** Core 0 chạy `ds_tx_handle_t` (`GPIO 18, 19`), Core 1 chạy `ds_rx_handle_t` (`GPIO 25, 26`), zero shared globals, zero mutex.

### 5.2. Nhóm A — Lỗi PHY & khung dữ liệu (`A1–A4`)
- **A1 (`DATA` hỏng `CRC-16` / `DS_VIOLATION` / `BAD_LEN` / `GLITCH_FLOOD`):** Rx im lặng + `IDLE_QUALIFY`; Tx đợi `500 µs` TO → `1700 µs` phát lại gói cũ (`RETRY=1, RATE_ID=R_old`).
- **A2 (`Bit Slip` & `Wake` đến bất ngờ):** Dư/sót bit bị bắt bởi `T_bit_timeout (200 µs)` / `TIMEOUT_STOP` / `BAD_CRC`. Nếu `(0,0) ≥ 80 µs` khi chờ SOF → `DS_ERR_WAKE_DETECTED`, hạ ngay về `RATE 0` đón `CTRL_SYNC`.
- **A3 (Mất / hỏng `ACK` cùng rate):** Tx retry sau `1700 µs`; Rx thấy trùng `SEQ` → không ghi lại payload/CRC-32, trả `ACK(DUP=1)`.
- **A4 (`DEADLINE_MISS ≥ 400 µs`):** Rx chủ động hủy gửi `ACK`, giữ `INPUT + PULL-UP`; Tx timeout `500 µs` và retry sạch (0% bus contention).

### 5.3. Nhóm B — Lỗi khi đổi tốc độ (`B1–B3`)
- **B1 (`DATA` OK, mất `ACK` ở `R_new`):** Rx hết `800 µs` Auto-Revert về `R_old`; Tx đợi `2600 µs`, hủy `R_new`, nạp `cooldown = 12`, phát lại ở `R_old` (*Figure 7*).
- **B2 (`DATA` mang `R_new` bị mất):** Rx vẫn ở `R_old`; Tx đợi `2600 µs`, hủy `R_new`, phát lại ở `R_old`.
- **B3 (`ACK` OK ở `R_new`, `DATA` mới hỏng hoặc mất `SOF`):** Nếu bắt được `SOF` nhưng lỗi CRC → Rx chốt `R_new` rồi retry như A1. Nếu mất `SOF` → Rx revert `R_old`, Tx fail 4 lần → cả hai hội tụ về `RATE 0` qua `50 ms`/`65 ms` + `CTRL_SYNC` + re-slice `16 B`.

### 5.4. Nhóm C — Đứt dây & đổi dây nóng (`C1–C3`)

```text
  t = 0 ms     : Rút 2 dây (hoặc đổi nóng dây 10cm 64B -> dây dài 16B)
  t ≈ 0.2 ms   : Rx dính T_bit_timeout (200 µs) -> hủy khung, im lặng, IDLE_QUALIFY
  t ≈ 10 ms    : Tx fail đủ 4 lần trên R_old -> vào TX_STATE_RECOVER_BASE
  t = 50 ms    : Rx hết T_rx_fallback_base -> hạ R_old = 0 (giữ expected_seq & stats!)
  t = 75 ms    : Tx hết 65 ms -> hạ RATE 0, lặp [Wake + CTRL_SYNC] mỗi 100 ms
  t = cắm lại  : Contact bounce bị lọc bởi debounce (>=80µs) + CRC-16 + IDLE_QUALIFY
                 -> Rx trả CTRL_ACK(ack_seq = expected_seq, dup = 1)
                 -> Quy tắc C1 Re-slice: commit offset nếu ack_seq != tx_seq, cắt gói 16 B từ offset
                 -> ds_adapt tự leo lại tốc độ tối ưu cho dây mới! (0 byte mất, 0 byte lặp)
```
*Figure 8. Timeline phục hồi khi rút/cắm dây `< 2 s` hoặc đổi nóng dây giữa phiên (Case C1).*

- **C2 (Đứt 1 dây `D` hoặc `S`):** Dây đứt bị pull-up kéo cố định `1`; giữa khung Rx báo `DS_ERR_WIRE_OPEN_D` / `DS_ERR_WIRE_OPEN_S`; khi `IDLE` không kích giả vì `Wake`/`SOF` cần `(0,0)`. Cắm lại `< 2 s` → phục hồi như C1; `> 2 s` → kết thúc như C3.
- **C3 (Đứt dây dài hạn `> 2 s`):** Rx hết `2000 ms` chốt `DS_ERR_TIMEOUT_SESSION (INCOMPLETE)` về `RX_IDLE`; Tx hết `3000 ms` trả `DS_ERR_LINK_LOST` về `TX_IDLE`.

### 5.5. Nhóm D — Đầu phiên, cuối phiên & an toàn MCU (`D1–D4`)
- **D1 (`False Wake` EMI):** Xung `< 80 µs` lọc ở debounce; xung `≥ 80 µs` không kèm `CTRL_SYNC` hủy sau `100 ms` về `RX_IDLE`.
- **D2 (Mất `ACK` cuối `DATA_EOF`):** Mất 1–3 lần → xử lý trong `RX_EOF_LINGER (10 ms)` bằng `ACK(dup=1)` (không sửa `t_end`). Mất cả 4 lần → Rx đã về `RX_IDLE`, khi nhận `CTRL_SYNC` trùng `session_id` với `last_session_done == 1` lập tức trả **`ACK(DS_ATYPE_DONE)`**.
- **D3 (Boot / Init Race):** Cả hai khởi tạo `INPUT + PULL-UP`; Tx lặp `Wake + CTRL_SYNC` mỗi `100 ms` đến khi Rx sẵn sàng.
- **D4 (Watchdog & kẹt `OUTPUT`):** Single-exit `cleanup:` nhả bus; Tx không khóa ngắt (`A1`), Rx khóa tối đa `6.48 ms` (`B4`), ESP8266 tự feed Soft WDT mỗi `20 ms`.

#### Table 11. Ma trận tổng hợp toàn bộ 18 kịch bản

| ID | Kịch bản | Cơ chế phát hiện / xử lý | Thời gian phục hồi | Toàn vẹn dữ liệu |
| :---: | :--- | :--- | :---: | :--- |
| **S1–S4** | Truyền chuẩn (đa khung, 1 B/lẻ, 2 chiều, dual-core) | Stop-and-Wait + `ds_adapt` + `CTRL_STATS` | Theo tốc độ dây | 100% |
| **A1–A4** | Lỗi CRC/PHY, Bit Slip, mất ACK, `DEADLINE_MISS` | Im lặng + `IDLE_QUALIFY` + retry `1700 µs` (`DUP=1`) | `~1.7 ms` | 0 mất, 0 lặp |
| **B1–B3** | Lỗi đổi rate (mất ACK/DATA ở `R_new`, lệch rate) | `T_rx_commit (800 µs)` Auto-Revert + `2600 µs` / `RATE 0` | `~2.6–75 ms` | 0 mất, 0 lặp |
| **C1–C2** | Đứt 1 hoặc 2 dây `< 2 s` / đổi dây nóng | Fallback `50/65 ms` + `CTRL_SYNC` + `C1` re-slice `16 B` | `< 100–200 ms` sau cắm | 0 mất, 0 lặp |
| **C3** | Đứt dây dài hạn `> 2 s` | Rx `2000 ms` (`TIMEOUT_SESSION`), Tx `3000 ms` (`LINK_LOST`) | Sạch về `IDLE` | Chốt `INCOMPLETE` |
| **D1–D4** | `False Wake`, mất `ACK` cuối, Boot Race, WDT | Debounce `80 µs`, `EOF_LINGER 10 ms`, `DS_ATYPE_DONE`, `cleanup:` | `≤ 100 ms` / tức thời | 0 mất, 0 reset |

---

## 6. Đặc tả điện học & định thời (Electrical & Timing Specifications)

### 6.1. Đặc tính điện học tầng I/O (3.3 V CMOS — ESP32 / ESP8266)

#### Table 12. Đặc tính điện học của tầng I/O dây `D` và `S`

| Ký hiệu | Tham số | Điều kiện | Min | Typ | Max | Đơn vị |
| :---: | :--- | :--- | :---: | :---: | :---: | :---: |
| $V_{DD}$ | Điện áp nguồn I/O | ESP32 / ESP32-C3 / ESP8266 | 3.0 | 3.3 | 3.6 | V |
| $V_{IL}$ | Điện áp đầu vào mức thấp | CMOS 3.3 V | -0.3 | — | $0.25\,V_{DD}$ (ESP) / $0.3\,V_{DD}$ | V |
| $V_{IH}$ | Điện áp đầu vào mức cao | CMOS 3.3 V | $0.75\,V_{DD}$ (ESP) / $0.7\,V_{DD}$ | — | $V_{DD} + 0.3$ | V |
| $R_{pu}$ | Điện trở kéo lên nội | Chế độ `INPUT + PULL-UP` (`IDLE`) | 30 | 45 | 60 | kΩ |
| $I_{\text{drv,low}}$ | Dòng lái chế độ dây dài | `DRIVE_LOW = 1` (`RATE 0..5`, `GPIO_DRIVE_CAP_0`) | — | 5 | — | mA |
| $I_{\text{drv,std}}$ | Dòng lái chế độ dây ngắn | `DRIVE_LOW = 0` (`RATE 6..11`, `GPIO_DRIVE_CAP_2`) | — | 20 | — | mA |
| $I_{\text{pin,max}}$ | Dòng tuyệt đối tối đa 1 chân | Theo datasheet ESP32 / ESP8266 | — | — | 40 (ESP32) / 12 (8266) | mA |

### 6.2. Đặc tả định thời & timeout (Bus Timing Specifications)

#### Table 13. Toàn bộ 21 tham số định thời & timeout cố định (`ds_config_priv.h`)

| Ký hiệu | Hằng số mã nguồn | Min | Typ / Giá trị | Max | Đơn vị | Ghi chú |
| :---: | :--- | :---: | :---: | :---: | :---: | :--- |
| $t_{\text{hold}}$ | `DS_RATE_TABLE[R].hold_ns` | 600 | — | 40,000 | ns | `RATE 11` → `RATE 0` |
| $t_{\text{wake}}$ | `DS_T_WAKE_US` | — | 150 | — | µs | Độ rộng xung `(0,0)` phía Tx |
| $t_{\text{wake,min}}$ | `DS_T_WAKE_MIN_VALID_US` | 80 | — | — | µs | Ngưỡng debounce `Wake` (`> 40 µs` SOF) |
| $t_{\text{wake,gap}}$ | `DS_T_WAKE_GAP_US` | — | 200 | — | µs | Khoảng nghỉ `IDLE` trước `CTRL_SYNC` |
| $t_{\text{bit,to}}$ | `DS_T_BIT_TIMEOUT_US` | — | — | 200 | µs | `5 × T_hold(0)` |
| $t_{\text{idle,rearm}}$ | `DS_T_IDLE_REARM_MAX_US` | — | `min(80, 2×Th)` | 80 | µs | Cửa sổ `IDLE_QUALIFY` sau lỗi khung |
| $N_{\text{glitch,bit}}$ | `DS_MAX_GLITCH_PER_BIT` | — | — | 3 | lần | Quá 3 → `DS_ERR_GLITCH_FLOOD` |
| $N_{\text{glitch,warn}}$ | `DS_GLITCH_WARN_THRESH` | 2 | — | — | lần/khung | Bật cờ `GLITCH_WARN` (`C4`) |
| $t_{\text{guard,rx}}$ | `DS_T_GUARD_RX_MIN_US` | 15 | `max(15, 4×Th)` | 160 | µs | Khoảng nghỉ trước khi Rx phát `ACK` |
| $t_{\text{guard,tx}}$ | `DS_T_GUARD_TX_MIN_US` | 20 | `max(20, 4×Th)` | 160 | µs | Khoảng nghỉ sau `ACK` trước `DATA` kế |
| $t_{\text{ack,dl}}$ | `DS_T_RX_ACK_DEADLINE_US` | — | — | 400 | µs | Quá hạn Rx hủy `ACK` (`DEADLINE_MISS`) |
| $t_{\text{ack,to}}$ | `DS_T_TX_ACK_TIMEOUT_US` | — | — | 500 | µs | Hạn Tx chờ `SOF` của `ACK` |
| $t_{\text{commit}}$ | `DS_T_RX_COMMIT_US` | — | — | 800 | µs | Hạn `TRIAL` trước khi Rx Auto-Revert |
| $t_{\text{rty,same}}$ | `DS_T_TX_RETRY_WAIT_SAME_US` | 1700 | — | — | µs | Chờ retry khi giữ nguyên rate |
| $t_{\text{rty,sw}}$ | `DS_T_TX_RETRY_WAIT_SWITCH_US` | 2600 | — | — | µs | Chờ retry khi vừa đề nghị đổi rate |
| $N_{\text{retry}}$ | `DS_MAX_RETRIES` | — | — | 3 | lần | Tổng 4 lần phát trước khi fallback |
| $t_{\text{fb,rx}}$ | `DS_T_RX_FALLBACK_BASE_MS` | — | 50 | — | ms | Rx tự lùi về `RATE 0` khi im lặng |
| $t_{\text{rewake,tx}}$ | `DS_T_TX_RE_WAKE_DELAY_MS` | — | 65 | — | ms | Tx nghỉ trước khi re-Wake ở `RATE 0` |
| $t_{\text{sync,per}}$ | `DS_T_SYNC_PERIOD_MS` | — | 100 | — | ms | Chu kỳ Tx lặp `Wake + CTRL_SYNC` |
| $t_{\text{sync,wait}}$ | `DS_T_SYNC_WAIT_MS` | — | — | 100 | ms | Hạn Rx chờ `CTRL_SYNC` sau `Wake` |
| $t_{\text{linger}}$ | `DS_T_RX_EOF_LINGER_MS` | — | 10 | — | ms | Cửa sổ đón `DATA_EOF` trùng & `CTRL_STATS` |
| $t_{\text{ses,rx}}$ | `DS_T_RX_SESSION_TIMEOUT_MS` | — | — | 2000 | ms | Hạn hủy phiên Rx ở `RATE 0` |
| $t_{\text{ses,tx}}$ | `DS_T_TX_SESSION_ABORT_MS` | — | — | 3000 | ms | Hạn hủy phiên Tx (`DS_ERR_LINK_LOST`) |

### 6.3. Sáu nhóm bất biến toán học (`ds_config_verify_invariants()` — `B5`)

#### Table 14. Các bất biến bắt buộc thỏa mãn trên toàn bộ `RATE 0..11`

| # | Bất biến | Mục đích đảm bảo |
| :---: | :--- | :--- |
| **1** | $t_{\text{guard,rx}}(R) \le 400\,\mu\text{s} < 500\,\mu\text{s}$ | Rx luôn kịp phát `ACK` trước khi Tx hết hạn, 0% xung đột bus |
| **2** | $t_{\text{guard,tx}}(R) < 800\,\mu\text{s}$ | Gói `DATA` mới luôn kịp chạm `SOF` trong cửa sổ `TRIAL` |
| **3** | $400 + t_{\text{ack,max}}(R) < 1700\,\mu\text{s}$ và $400 + t_{\text{ack,max}}(R) + 800 < 2600\,\mu\text{s}$ | Gói retry của Tx không bao giờ đâm vào `ACK` trễ hoặc cửa sổ `TRIAL` của Rx |
| **4** | $4 \times (t_{\text{data,max}}(R) + 2600\,\mu\text{s}) < 50\,\text{ms}$ | Tx kết thúc đủ 4 lần phát trước khi Rx rơi về `RATE 0` |
| **5** | $1700 + t_{\text{data,max}}(R) < 10\,\text{ms}$ và $t_{\text{stats,max}}(0) + 160 < 10\,\text{ms}$ | Retry cuối của `DATA_EOF` và `CTRL_STATS` luôn nằm gọn trong `RX_EOF_LINGER` |
| **6** | $40\,\mu\text{s} < 80\,\mu\text{s} < 150\,\mu\text{s}$; $50\,\text{ms} < 65\,\text{ms}$; $2000\,\text{ms} < 3000\,\text{ms}$ | Tách bạch `SOF`/`Wake`, đồng bộ fallback và kết thúc phiên hữu hạn |

---

## 7. Kết nối điện học, đi dây & an toàn phần cứng (Electrical Connections & Wiring)

### 7.1. Ảnh hưởng của điện trở kéo lên nội & lý do cần Active Push-Pull `STOP`
Với điện trở kéo lên nội $R_{pu} \approx 45\text{ k}\Omega$ và dây dài có điện dung $C_b \approx 1\text{–}2\text{ nF}$, thời gian tăng sườn thụ động từ 30% lên 70% theo hằng số RC là:
$$t_r = 0.8473 \times R_{pu} \times C_b \approx 38\text{–}76\,\mu\text{s}$$
Nếu nhả thẳng về `INPUT + PULL-UP` sau bit cuối, đường dây sẽ bò chậm lên 3.3 V khiến Rx bỏ lỡ `STOP` hoặc bắt nhầm cạnh giả. Do đó DSAd **bắt buộc phát `STOP` bằng Push-Pull `(1, 1)` trong `1 × T_hold`** để nạp cứng tụ dây trong vài chục nano-giây trước khi nhả về `INPUT + PULL-UP`.

### 7.2. Quy tắc chọn dây & bố trí vật lý
- **Dây ngắn (10 cm – 2 m):** Bất kỳ dây jumper chuẩn; `ds_adapt` tự leo lên `RATE 6..11` (`20 mA`, `32/64 B`).
- **Dây dài (2 m – 30 m):** Nên dùng cặp dây xoắn đi kèm `GND` chung (ví dụ 2 cặp trong cáp mạng Cat5e/Cat6: `D+GND`, `S+GND`) để giảm xuyên âm giữa `D` và `S`; giao thức tự hạ về `RATE 0..5` (`5 mA`, `16 B`, `N = 9`) giúp giảm ringing và overshoot.

### 7.3. Quy tắc an toàn bắt buộc & bảng chân GPIO

> **Cảnh báo an toàn điện:** (1) Chỉ nối chung **`GND`** giữa hai bo mạch — **tuyệt đối không nối chung `3V3`/`5V`** khi cả hai cùng cấp nguồn USB. (2) **Không nối trực tiếp board logic 5 V** (như Arduino Uno) vào chân GPIO 3.3 V của ESP32/ESP8266.

#### Table 15. Bảng chọn chân GPIO an toàn theo dòng chip

| Bo mạch / Chip | Chân khuyến nghị (`D`, `S`) | Chân CẤM dùng (bị `ds_hal_validate_pins` chặn) |
| :--- | :--- | :--- |
| **ESP32-WROOM-32** | Tx: `GPIO 18, 19`; Rx: `GPIO 25, 26` *(cùng bank `0..31`)* | `GPIO 6–11` (Flash), `GPIO 34–39` (input-only), `GPIO 0/2/12/15` (strapping), `GPIO 1/3` (UART0) |
| **ESP32-S3** | `GPIO 4, 5, 6, 7, 15, 16, 17, 18` | `GPIO 26–37` (Flash/PSRAM), `GPIO 19/20` (USB), `GPIO 0/3/45/46` (strapping) |
| **ESP32-C3 Mini** | **`GPIO 3` (`D`), `GPIO 4` (`S`)** *(tránh `5..10` nếu bị chiếm)* | `GPIO 11–17` (Flash), `GPIO 18/19` (USB-JTAG), `GPIO 2/8/9` (strapping), `GPIO 20/21` (UART0) |
| **ESP8266EX (NodeMCU)** | **`GPIO 4 (D2)` (`D`), `GPIO 5 (D1)` (`S`)** | **`GPIO 16 (D0)`** (không pull-up chuẩn / khác bank), `GPIO 6–11` (Flash), `GPIO 0/2/15` (strapping), `GPIO 1/3` (UART0) |

---

## 8. Kiến trúc phần mềm, hướng dẫn sử dụng (Usage) & port HAL

### 8.1. Tích hợp vào dự án ESP-IDF
Đặt `components/ds_proto/` vào thư mục `components/` của dự án và khai báo `REQUIRES ds_proto` trong `main/CMakeLists.txt`:
```cmake
idf_component_register(SRCS "main.c" INCLUDE_DIRS "." REQUIRES ds_proto)
```

### 8.2. Mức 1 — API 1 dòng kiểu `Wire.h` (`ds_proto.h` — khuyến nghị cho ứng dụng thông thường)

```c
/* Ngôn ngữ C (ESP-IDF) */
#include "ds_proto.h"

ds_link_t wire;
ds_begin(&wire, 18, 19);               /* Khởi tạo chân D=18, S=19 */
ds_send_str(&wire, "Hello DS!");       /* 1 dòng gửi chuỗi */

char buf[128];
int n = ds_receive(&wire, buf, sizeof(buf) - 1U, 500U); /* >0 byte, 0 timeout, <0 lỗi */
if (n > 0) {
    buf[n] = '\0';
}
ds_end(&wire);                         /* Giải phóng & trả chân về INPUT + PULL-UP */
```

```cpp
/* Ngôn ngữ C++ / Arduino (ESP8266 / ESP-IDF C++) */
#include "ds_proto.h"

DSWire wire;
wire.begin(4, 5);                      /* ESP8266: D=GPIO4 (D2), S=GPIO5 (D1) */
wire.send("Hello DS!");

char buf[128];
int n = wire.receive(buf, sizeof(buf) - 1, 500);
```

### 8.3. Mức 2 — Driver API đầy đủ (Streaming lớn, Dual-Core & Trace)

```c
#include "ds_tx.h"
#include "ds_rx.h"
#include "ds_diag.h"

/* Callback Tx: sinh dữ liệu theo byte offset tuyệt đối (bắt buộc để an toàn C1 re-slice) */
static void fill_cb(uint32_t offset, uint8_t *dst, size_t len, void *ctx) {
    (void)ctx;
    for (size_t i = 0; i < len; i++) dst[i] = (uint8_t)((offset + (uint32_t)i) & 0xFFU);
}

/* Callback Rx: nhanh, không gọi printf/ESP_LOG để bảo đảm < 400 us deadline */
static bool rx_cb(uint32_t offset, const uint8_t *src, size_t len, void *ctx) {
    memcpy(&((uint8_t *)ctx)[offset], src, len);
    return true;
}

/* Dual-Core ESP32-WROOM-32: đặt trong main.c, mỗi core giữ 1 handle độc lập */
xTaskCreatePinnedToCore(rx_task, "ds_rx", 6144, NULL, 10, NULL, 1); /* Core 1 */
xTaskCreatePinnedToCore(tx_task, "ds_tx", 8192, NULL,  8, NULL, 0); /* Core 0 */
```

### 8.4. Tích hợp ESP8266 & hợp đồng Port HAL (`src/hal/ds_hal.h`)
- **ESP8266 (160 MHz):** chạy `tools/esp8266_partner/sync_ds_proto.ps1` rồi biên dịch với `--fqbn esp8266:esp8266:nodemcuv2:xtal=160`.
- **Port sang MCU mới (STM32, RP2040, ...):** chỉ cần hiện thực 1 file `ds_hal_<mcu>.c` theo **Table 16** (không sửa logic giao thức trong `src/`).

#### Table 16. Các nhóm hàm HAL bắt buộc trong `src/hal/ds_hal.h`

| Nhóm HAL | Danh sách hàm cần hiện thực |
| :--- | :--- |
| **An toàn & tần số MCU** | `ds_hal_is_pin_safe`, `ds_hal_validate_pins`, `ds_hal_cpu_freq_mhz`, `ds_hal_max_supported_rate`, `ds_hal_us_to_cycles`, `ds_hal_ns_to_cycles` |
| **Vòng đời & điều khiển bus** | `ds_hal_port_init`, `ds_hal_port_deinit`, `ds_hal_bus_acquire_tx`, `ds_hal_bus_release`, `ds_hal_bus_set_opendrain`, `ds_hal_read_pair`, `ds_hal_write_pair`, `ds_hal_set_drive_if_changed` |
| **Critical section & thời gian** | `ds_hal_crit_enter`, `ds_hal_crit_exit`, `ds_hal_get_cycles`, `ds_hal_wait_until`, `ds_hal_delay_us`, `ds_hal_sleep_ms`, `ds_hal_time_us`, `ds_hal_time_ms` |
| **Wake IRQ & CRC-32** | `ds_hal_wait_wake_irq`, `ds_hal_crc32_le` (vector `"123456789"` = `0xCBF43926`) |

### 8.5. Tham chiếu đầy đủ 20 mã lỗi (`ds_err_t`)

#### Table 17. Mã lỗi `ds_err_t` và cách xử lý khuyến nghị ở tầng ứng dụng

| Mã lỗi | Nguyên nhân | Hành động khuyến nghị |
| :--- | :--- | :--- |
| `DS_OK` | Hoàn tất không lỗi | Tiếp tục bình thường |
| `DS_ERR_ARG` | Con trỏ `NULL` hoặc tham số không hợp lệ | Kiểm tra tham số gọi hàm |
| `DS_ERR_UNSAFE_PIN` | Chân GPIO bị chặn bởi `ds_hal_validate_pins()` | Đổi cặp chân theo Table 15 |
| `DS_ERR_NO_MEM` | Hết heap lúc `init` hoặc buffer `ds_receive` quá nhỏ | Tăng RAM / kích thước buffer |
| `DS_ERR_WAKE_DETECTED` | Nội bộ (`A2`): gặp `Wake ≥ 80 µs` khi chờ SOF | Thư viện tự xử lý |
| `DS_ERR_TIMEOUT_WAKE` | Hết `wait_wake_ms` chưa có bên phát `Wake` | **Bình thường**, tiếp tục vòng lặp Rx |
| `DS_ERR_TIMEOUT_SOF` | Hết hạn chờ `SOF` (`ACK` hoặc `TRIAL`) | Thư viện tự retry / revert |
| `DS_ERR_TIMEOUT_BIT` | Quá `200 µs` không có cạnh chuyển | Kiểm tra dây đứt / lỏng tiếp xúc |
| `DS_ERR_TIMEOUT_STOP` | Thiếu ký hiệu `STOP (1,1)` | Thư viện tự hủy khung & retry |
| `DS_ERR_TIMEOUT_SESSION` | Rx quá `2000 ms` ở `RATE 0` không nhận khung hợp lệ | Chốt phiên `INCOMPLETE`, sẵn sàng phiên mới |
| `DS_ERR_LINK_LOST` | Tx mất kết nối hoàn toàn quá `3000 ms` | Kiểm tra dây / trạng thái Rx rồi gửi lại |
| `DS_ERR_DS_VIOLATION` | Cả 2 dây đổi cùng lúc trong thân khung | Kiểm tra nhiễu / dây `GND` |
| `DS_ERR_GLITCH_FLOOD` | Quá `3` gai giả liên tiếp trong 1 bit | Kiểm tra EMI / hạ trần tốc độ |
| `DS_ERR_BAD_LEN` | `LEN > max_payload(R_old)` hoặc khung cụt | Thư viện tự bỏ qua |
| `DS_ERR_BAD_CRC` | Sai `CRC-16` hoặc `CRC-8` | Thư viện tự retry |
| `DS_ERR_BAD_ECHO` | `CUR_RATE_ECHO` hoặc `ACK_SEQ` không khớp | Thư viện tự retry |
| `DS_ERR_DEADLINE_MISS` | Rx xử lý quá `400 µs` nên tự hủy `ACK` | Tối ưu `on_payload_cb` (bỏ log/I/O) |
| `DS_ERR_MAX_RETRIES` | Thất bại cả 4 lần phát trên `R_old` | Thư viện tự lùi về `RATE 0` |
| `DS_ERR_WIRE_OPEN_D` | Chẩn đoán: dây `D` kẹt mức `1` (đứt dây `D`) | Kiểm tra kết nối dây `D` |
| `DS_ERR_WIRE_OPEN_S` | Chẩn đoán: dây `S` kẹt mức `1` (đứt dây `S`) | Kiểm tra kết nối dây `S` |

---

## 9. Phương pháp đo lường & số liệu kiểm chứng thực tế

### 9.1. Công thức đo Goodput & Packet Drop Rate (tích hợp độc lập trong Rx)
- **Effective Goodput (kbps):** $\dfrac{\text{valid\_unique\_payload\_bytes} \times 8000}{t_{\text{end}} - t_{\text{wake}}}$
- **Steady-State Goodput (kbps):** $\dfrac{\text{valid\_unique\_payload\_bytes} \times 8000}{t_{\text{end}} - t_{\text{data\_start}}}$
- **Raw Delivery Ratio (%):** $100 \times \dfrac{\text{rx\_valid}}{\text{reported\_tx\_frames}}$ *(và $\text{Raw Drop Rate} = 100\% - \text{Raw Delivery Ratio}$)*
- **Frame mất đồng bộ (`sync_miss`):** $\text{reported\_tx\_frames} - \text{rx\_valid} - \text{rx\_crc\_err} - \text{rx\_phy\_err}$

### 9.2. Kết quả kiểm chứng phần cứng (`ESP32-C3 ↔ ESP8266EX`)

#### Table 18. Tóm tắt kết quả build 3 target và kiểm chứng thực tế trên `COM9 ↔ COM10`

| Hạng mục kiểm chứng | Kết quả xác nhận |
| :--- | :--- |
| Build `esp32c3` / `esp32` / `esp8266` (160 MHz) | **0 lỗi, 0 warning** trong `components/ds_proto/` (`82%` / `83%` app free; 8266: `40%` RAM, `24%` Flash) |
| Stage 0 (`ST-03`, `UT-01..06`, `MK-01..06`) trên `COM9` | **13/13 PASS** (`passed=13 failed=0`) |
| `8266 → C3`, `4096 B` PRBS (`RATE 3`) | **72.52 kbps** eff / **74.52 kbps** ss, `0` retry, `100.00%` PDR, `0%` App Loss, `CRC32=0xE0E11C5A` |
| `C3 → 8266`, `4096 B` PRBS (`RATE 3`) | **73.46 kbps** eff / **75.73 kbps** ss, `0` retry, `100.00%` PDR, `0%` App Loss, `CRC32=0xE0E11C5A` |
| `C3 → 8266`, `1001 B` RAMP & `1 B` ALL_FF | `54.57 / 59.42 kbps` (`0x7D7C173A`) & `1 B` (`0xFF000000`), `0` lỗi payload |
| Kịch bản lỗi `RC-01..06` (`bad_crc`, `short_wake`, `false_wake`, `ds_viol`, `early_stop`, `resync`, mất Rx) | **PASS 100%**, tự phục hồi sạch, `0` crash / `0` WDT reset |

---

## 10. Bảng từ viết tắt (Abbreviations)

#### Table 19. Bảng các từ viết tắt sử dụng trong tài liệu

| Từ viết tắt | Diễn giải đầy đủ |
| :--- | :--- |
| **ACK** | Acknowledge (Khung xác nhận 3 byte từ Rx → Tx) |
| **ARQ** | Automatic Repeat Request (Cơ chế tự động gửi lại khi lỗi) |
| **CCOUNT** | CPU Cycle Counter (Bộ đếm chu kỳ phần cứng của CPU) |
| **CRC** | Cyclic Redundancy Check (Mã kiểm tra dư vòng: CRC-8, CRC-16, CRC-32) |
| **D / S** | Data / Strobe (Hai dây tín hiệu vật lý của giao thức) |
| **EMI** | Electromagnetic Interference (Nhiễu điện từ) |
| **EOF** | End of Frame / End of File (Đánh dấu khung dữ liệu cuối phiên) |
| **FSM** | Finite State Machine (Máy trạng thái hữu hạn) |
| **GPIO** | General-Purpose Input/Output |
| **HAL** | Hardware Abstraction Layer (Lớp trừu tượng phần cứng) |
| **IRAM** | Instruction RAM (Bộ nhớ RAM chứa mã thực thi tức thời không chờ Flash cache) |
| **IWDT / TWDT** | Interrupt Watchdog Timer / Task Watchdog Timer |
| **LUT** | Look-Up Table (Bảng tra mã hóa) |
| **MSB / LSB** | Most Significant Bit / Least Significant Bit |
| **PDR** | Packet Drop Rate / Packet Delivery Ratio |
| **PHY** | Physical Layer (Tầng vật lý) |
| **PRBS** | Pseudo-Random Binary Sequence (Chuỗi nhị phân giả ngẫu nhiên) |
| **SOF** | Start of Frame (Ký hiệu bắt đầu khung `(0, 0)`) |
| **W1TS / W1TC** | Write-1-To-Set / Write-1-To-Clear (Thanh ghi thao tác bit nguyên tử) |
