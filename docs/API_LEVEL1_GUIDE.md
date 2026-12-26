# Tài liệu Tham chiếu & Sử dụng API Mức 1 (`ds_proto.h`)

**Áp dụng cho:** `DSAd v1.0.1` (*Data Strobe Adaptive Transfer protocol* — thư viện `ds_proto`)  
**Tệp nguồn:** [`components/ds_proto/include/ds_proto.h`](../components/ds_proto/include/ds_proto.h) · [`components/ds_proto/src/ds_proto.c`](../components/ds_proto/src/ds_proto.c)

API Mức 1 là giao diện mặt tiền (**Facade API**) theo phong cách `Wire.h`, giúp gửi và nhận chuỗi, mảng byte hoặc cấu trúc dữ liệu qua 2 dây GPIO Data-Strobe chỉ bằng **1 dòng lệnh**, đồng thời tự động quản lý chuyển đổi bán song công (TX ↔ RX), cấp phát `session_id` và thu thập thống kê.

---

## 1. Khai báo Object & Cấu trúc `ds_link_t`

### 1.1. Cách khai báo Object (`ds_link_t`)

Nhờ bọc sẵn `extern "C"`, API Mức 1 dùng **một kiểu dữ liệu duy nhất (`ds_link_t`)** và **một bộ hàm duy nhất (`ds_*`)** cho cả **C (ESP-IDF)** lẫn **C++ / Arduino (`.cpp`, `.ino`)**. Người dùng tự cấp phát biến `ds_link_t` và quản lý bằng `ds_begin()` / `ds_end()`:

```c
#include "ds_proto.h"    // Trên ESP8266 Arduino: #include "src/ds_proto.h"

/* Cách 1: Khai báo tĩnh / toàn cục (khuyên dùng cho task chạy lâu dài hoặc loop() trên Arduino) */
static ds_link_t s_link;

/* Cách 2: Khai báo cục bộ trong hàm (bắt buộc gọi ds_end() trước khi thoát hàm) */
void send_once(void) {
    ds_link_t link;
    if (ds_begin(&link, 18, 19) == DS_OK) {
        (void)ds_send_str(&link, "Hello!");
        ds_end(&link);
    }
}

/* Cách 3: Hai object độc lập cho 2 nhân / 2 cặp chân trên ESP32-WROOM-32 */
static ds_link_t s_tx;   /* Core 0: GPIO 18 (D), 19 (S) */
static ds_link_t s_rx;   /* Core 1: GPIO 25 (D), 26 (S) */
```

> **Lưu ý khi khai báo & truyền object:**
> - **Bắt buộc** gọi `ds_begin()` trước khi gửi hoặc nhận.
> - **Bắt buộc** gọi `ds_end()` trước khi object cục bộ ra khỏi phạm vi (tránh rò rỉ handle / giữ ngắt Wake trên chân GPIO).
> - **Không** chia sẻ cùng 1 object `ds_link_t` cho 2 task gọi đồng thời (nếu cần chạy song song 2 nhân, tạo 2 object riêng trên 2 cặp chân khác nhau).
> - Khi truyền giữa các hàm, truyền bằng **con trỏ** (`ds_link_t *`) hoặc **con trỏ chỉ đọc** (`const ds_link_t *`).
> - Không cần xóa trắng `memset(&link, 0, sizeof(link))` trước `ds_begin()` vì hàm này tự gọi `memset()`.

### 1.2. Các trường của `ds_link_t`

Định nghĩa tại `components/ds_proto/include/ds_proto.h` (dòng 37–56). Người dùng **không** tự ý ghi trực tiếp vào các trường nội bộ:

| Nhóm | Trường | Kiểu | Vị trí (`ds_proto.h`) | Ý nghĩa |
| :--- | :--- | :--- | :---: | :--- |
| Cấu hình chân | `pin_d`, `pin_s` | `int` | L38–L39 | Cặp chân GPIO Data (`D`) và Strobe (`S`). |
| Handle nội bộ | `tx`, `rx` | `ds_tx_handle_t` / `ds_rx_handle_t` | L40–L41 | Tối đa 1 handle khác `NULL` tại một thời điểm. |
| Phiên & tốc độ | `next_session_id` | `uint8_t` | L42 | Mã phiên kế tiếp (`1..255`, tự quay vòng bỏ qua `0`). |
| | `max_rate_id` | `uint8_t` | L43 | Trần tốc độ thích nghi (`0..DS_RATE_COUNT-1`, mặc định `11`). |
| | `fixed_rate_mode`, `fixed_rate_id` | `uint8_t` | L44–L45 | Giữ cấu hình nội bộ khi truyền sang `ds_tx`/`ds_rx` (Mức 1 dùng `fixed_rate_mode = 0`). |
| Trạng thái & lỗi | `initialized` | `bool` | L46 | `true` sau khi `ds_begin()` thành công và chưa gọi `ds_end()`. |
| | `last_err` | `ds_err_t` | L47 | Mã lỗi của lời gọi API gần nhất. |
| Thống kê | `last_tx_stats` | `ds_tx_stats_t` | L48 | Thống kê của lần `ds_send()` / `ds_send_str()` gần nhất. |
| | `last_rx_stats` | `ds_rx_stats_t` | L49 | Thống kê của lần `ds_receive()` gần nhất. |
| Bộ đệm nhận tạm | `rx_buf`, `rx_max_len`, `rx_len`, `rx_overflow` | Con trỏ / `size_t` / `bool` | L52–L55 | Chỉ có hiệu lực **bên trong** lời gọi `ds_receive()`; bị xóa về `NULL`/`0` ngay trước khi trả về để tránh dangling pointer. |

---

## 2. Các kiểu dữ liệu trả về & Vị trí trong mã nguồn gốc

Trong nguyên mẫu hàm (ví dụ `ds_err_t ds_begin(ds_link_t *link, int pin_d, int pin_s);`), tên kiểu đứng **trước tên hàm** là **kiểu dữ liệu trả về (return type)**. Toàn bộ 9 hàm của API Mức 1 sử dụng 5 kiểu trả về sau:

| Kiểu trả về | Hàm sử dụng | Nơi định nghĩa trong mã nguồn gốc |
| :--- | :--- | :--- |
| **`ds_err_t`** | `ds_begin`, `ds_set_max_rate`, `ds_send`, `ds_send_str`, `ds_last_err` | `components/ds_proto/include/ds_types.h` (L35–L56) |
| **`const ds_tx_stats_t *`** | `ds_last_tx_stats` | `components/ds_proto/include/ds_types.h` (L106–L112) |
| **`const ds_rx_stats_t *`** | `ds_last_rx_stats` | `components/ds_proto/include/ds_types.h` (L117–L144) |
| **`int`** | `ds_receive` | `components/ds_proto/include/ds_proto.h` (L115) · `src/ds_proto.c` (L157–L215) |
| **`void`** | `ds_end` | `components/ds_proto/include/ds_proto.h` (L73) · `src/ds_proto.c` (L77–L95) |

### 2.1. Kiểu mã trạng thái / mã lỗi `ds_err_t`

Định nghĩa tại [`components/ds_proto/include/ds_types.h`](../components/ds_proto/include/ds_types.h) (**dòng 35–56**), theo cùng quy ước với `esp_err_t` của ESP-IDF: **`DS_OK == 0`** là thành công, **`> 0`** là mã lỗi cụ thể. Có thể đổi mọi giá trị sang chuỗi tên lỗi tĩnh bằng `ds_diag_err_name(err)` (trong `ds_diag.h`).

| Giá trị | Tên hằng `enum` | Vị trí (`ds_types.h`) | Ý nghĩa |
| :---: | :--- | :---: | :--- |
| `0` | `DS_OK` | L36 | Thành công, không có lỗi. |
| `1` | `DS_ERR_ARG` | L37 | Tham số truyền vào không hợp lệ (`NULL`, vượt miền, trùng chân). |
| `2` | `DS_ERR_UNSAFE_PIN` | L38 | `ds_hal_validate_pins()` từ chối cặp chân GPIO không an toàn hoặc khác bank 32-bit. |
| `3` | `DS_ERR_NO_MEM` | L39 | Cấp phát bộ nhớ thất bại trong `init()` hoặc tràn bộ đệm nhận `buf` ở `ds_receive()`. |
| `4` | `DS_ERR_WAKE_DETECTED` | L40 | A2: phát hiện mức `(0,0)` giữ `>= 80 µs` khi đang chờ SOF (tín hiệu đánh thức mới). |
| `5` | `DS_ERR_TIMEOUT_WAKE` | L41 | Hết thời gian chờ xung Wake hợp lệ ở trạng thái nhàn rỗi. |
| `6` | `DS_ERR_TIMEOUT_SOF` | L42 | Không thấy ký hiệu SOF trong cửa sổ chờ (ACK hoặc TRIAL). |
| `7` | `DS_ERR_TIMEOUT_BIT` | L43 | Vượt quá `T_bit_timeout` (`200 µs`) giữa hai lần chuyển trạng thái dây. |
| `8` | `DS_ERR_TIMEOUT_STOP` | L44 | Thiếu điều kiện STOP `(1,1)` sau bit cuối cùng của khung. |
| `9` | `DS_ERR_TIMEOUT_SESSION` | L45 | Bên nhận (Rx) vượt quá `T_rx_session_timeout` (`2000 ms`) không có dữ liệu. |
| `10` | `DS_ERR_LINK_LOST` | L46 | Bên gửi (Tx) vượt quá `T_tx_session_abort` (`3000 ms`) do mất kết nối hoặc không tiến triển. |
| `11` | `DS_ERR_DS_VIOLATION` | L47 | Vi phạm mã hóa Data-Strobe: cả 2 dây `D` và `S` đổi trạng thái đồng thời trong thân khung. |
| `12` | `DS_ERR_GLITCH_FLOOD` | L48 | Số xung nhiễu (glitch) liên tiếp trên 1 bit vượt `DS_MAX_GLITCH_PER_BIT` (`> 3`). |
| `13` | `DS_ERR_BAD_LEN` | L49 | Trường `LEN` vượt `max_payload(R_old)`, độ dài khung không khớp hoặc `DATA_EOF` sai biên/`SEQ`. |
| `14` | `DS_ERR_BAD_CRC` | L50 | Sai mã kiểm tra CRC-16 (khung DATA/CTRL) hoặc CRC-8 (khung ACK). |
| `15` | `DS_ERR_BAD_ECHO` | L51 | Sai trường phản hồi `CUR_RATE_ECHO` hoặc `ACK_SEQ` trong khung ACK. |
| `16` | `DS_ERR_DEADLINE_MISS` | L52 | Rx xử lý quá hạn `T_rx_ack_deadline` (`400 µs`) nên hủy gửi ACK để tránh xung đột bus. |
| `17` | `DS_ERR_MAX_RETRIES` | L53 | Hết số lần truyền lại cho phép ở mức tốc độ hiện tại. |
| `18` | `DS_ERR_WIRE_OPEN_D` | L54 | Chẩn đoán: dây `D` bị hở mạch (luôn kẹt ở mức cao). |
| `19` | `DS_ERR_WIRE_OPEN_S` | L55 | Chẩn đoán: dây `S` bị hở mạch (luôn kẹt ở mức cao). |

### 2.2. Kiểu thống kê phát `ds_tx_stats_t`

Định nghĩa tại [`components/ds_proto/include/ds_types.h`](../components/ds_proto/include/ds_types.h) (**dòng 106–112**); trả về dạng con trỏ chỉ đọc qua `ds_last_tx_stats()` (`ds_proto.h`, dòng 121):

| Trường | Kiểu | Vị trí (`ds_types.h`) | Ý nghĩa |
| :--- | :--- | :---: | :--- |
| `total_tx_frames` | `uint32_t` | L107 | Tổng số khung đã phát đi (bao gồm cả các lần truyền lại). |
| `retransmissions` | `uint32_t` | L108 | Số lần phải truyền lại khung do lỗi/mất ACK. |
| `ack_timeouts` | `uint32_t` | L109 | Số lần hết thời gian chờ ACK (`T_tx_ack_timeout`). |
| `link_recoveries` | `uint32_t` | L110 | Số lần phải hạ về `RATE 0` để khôi phục liên kết. |
| `global_crc32` | `uint32_t` | L111 | Mã CRC-32 (IEEE 802.3) tích lũy trên toàn bộ payload đã gửi. |

### 2.3. Kiểu thống kê nhận `ds_rx_stats_t`

Định nghĩa tại [`components/ds_proto/include/ds_types.h`](../components/ds_proto/include/ds_types.h) (**dòng 117–144**); trả về dạng con trỏ chỉ đọc qua `ds_last_rx_stats()` (`ds_proto.h`, dòng 124):

| Trường | Kiểu | Vị trí (`ds_types.h`) | Ý nghĩa |
| :--- | :--- | :---: | :--- |
| `t_wake_us` | `int64_t` | L118 | Mốc thời gian nhận xung Wake hợp lệ (`µs`). |
| `t_data_start_us` | `int64_t` | L119 | Mốc thời gian nhận khung DATA hợp lệ đầu tiên (`µs`). |
| `t_end_us` | `int64_t` | L120 | Mốc thời gian kết thúc phiên nhận khi nhận `DATA_EOF` hợp lệ đầu tiên (`µs`). |
| `rx_valid` | `uint32_t` | L121 | Tổng số khung qua kiểm tra CRC hợp lệ (gồm cả khung trùng lặp). |
| `rx_crc_err` | `uint32_t` | L122 | Số khung lỗi CRC-16 hoặc trường header không hợp lệ. |
| `err_ds_violation` | `uint32_t` | L123 | Số lần vi phạm Data-Strobe (2 dây đổi cùng lúc). |
| `err_bit_timeout` | `uint32_t` | L124 | Số lần quá thời gian chờ chuyển bit (`T_bit_timeout`). |
| `err_bad_len` | `uint32_t` | L125 | Số khung có `LEN` hoặc `DATA_EOF` sai biên/`SEQ`. |
| `err_bad_stop` | `uint32_t` | L126 | Số khung thiếu điều kiện STOP `(1,1)` hợp lệ. |
| `err_glitch_flood` | `uint32_t` | L127 | Số lần tràn ngưỡng nhiễu glitch liên tiếp trên 1 bit. |
| `err_glitch_total` | `uint32_t` | L128 | Tổng số xung nhiễu glitch phát hiện trong suốt phiên. |
| `unique_packets_ok` | `uint32_t` | L129 | Số gói dữ liệu duy nhất, đúng thứ tự được ứng dụng chấp nhận. |
| `frames_dup` | `uint32_t` | L130 | Số khung trùng lặp (`DUP`) đã nhận (do ACK trước bị mất). |
| `frames_payload_err` | `uint32_t` | L131 | Số lần callback `on_payload_cb` trả về `false` (với Mức 1 là do tràn `buf`). |
| `trial_reverts` | `uint32_t` | L132 | Số lần cửa sổ TRIAL đổi tốc độ thất bại và quay lui về `R_old`. |
| `base_fallbacks` | `uint32_t` | L133 | Số lần Rx tự hạ về `RATE 0` do mất tín hiệu quá `50 ms`. |
| `rate_hist[DS_RATE_COUNT]` | `uint32_t[12]` | L134 | Biểu đồ tần suất khung hợp lệ nhận được theo từng `RATE_ID` (`0..11`). |
| `valid_unique_payload_bytes` | `uint64_t` | L135 | Tổng số byte payload duy nhất hợp lệ đã bàn giao cho ứng dụng. |
| `global_crc32` | `uint32_t` | L136 | Mã CRC-32 tích lũy trên toàn bộ payload duy nhất nhận được. |
| `has_tx_stats` | `bool` | L137 | `true` nếu đã nhận thành công khung `CTRL_STATS` từ Tx cuối phiên. |
| `reported_tx_frames` | `uint32_t` | L138 | Tổng số khung Tx báo cáo qua `CTRL_STATS`. |
| `reported_tx_crc32` | `uint32_t` | L139 | Mã CRC-32 toàn phiên do Tx báo cáo qua `CTRL_STATS` để đối chiếu. |
| `session_id` | `uint8_t` | L140 | Mã định danh phiên nhận từ `CTRL_SYNC`. |
| `pattern_id` | `uint8_t` | L141 | Mã mẫu dữ liệu (phục vụ benchmark/test) nhận từ `CTRL_SYNC`. |
| `expected_total_bytes` | `uint32_t` | L142 | Tổng số byte payload kỳ vọng của phiên nhận từ `CTRL_SYNC`. |

### 2.4. Kiểu trả về `int` (`ds_receive`) và `void` (`ds_end`)

- **`int`** — dùng riêng cho `ds_receive()` (`ds_proto.h`, dòng 115; triển khai tại `ds_proto.c`, dòng 157–215):
  - `> 0`: số byte hợp lệ đã ghi vào `buf`.
  - `== 0`: hết `timeout_ms` (`ds_last_err() == DS_ERR_TIMEOUT_WAKE`) **hoặc** phiên hợp lệ `0 byte` (`ds_last_err() == DS_OK`).
  - `< 0`: mã lỗi âm `-(int)ds_err_t` (đổi ngược lại: `ds_err_t err = (ds_err_t)(-n);`).
- **`void`** — dùng cho `ds_end()` (`ds_proto.h`, dòng 73; triển khai tại `ds_proto.c`, dòng 77–95): không trả giá trị vì thao tác giải phóng luôn an toàn (kể cả `NULL` hoặc gọi lặp lại).

---

## 3. Tham chiếu chi tiết 9 hàm API (`ds_proto.h`)

Dùng thống nhất cho cả C và C++ / Arduino:
```c
#include "ds_proto.h"    // Trên ESP8266 Arduino: #include "src/ds_proto.h"
```
(`ds_proto.h` đã tự động include `ds_diag.h`, `ds_rx.h`, `ds_tx.h`, `ds_types.h`.)

### 3.1. `ds_begin`
*Vị trí:* `components/ds_proto/include/ds_proto.h` (**L66**) · `components/ds_proto/src/ds_proto.c` (**L62–L75**)
```c
ds_err_t ds_begin(ds_link_t *link, int pin_d, int pin_s);
```
- **Mô tả:** Xóa trắng `link`, lưu cặp chân `(pin_d, pin_s)`, đặt `next_session_id = 1`, `max_rate_id = 11` (`DS_RATE_COUNT - 1`), `initialized = true`, `last_err = DS_OK`.
- **Tham số:**
  - `link`: Con trỏ tới `ds_link_t` do người gọi cấp phát.
  - `pin_d`: Chân GPIO dây Data (`>= 0`, khác `pin_s`).
  - `pin_s`: Chân GPIO dây Strobe (`>= 0`, khác `pin_d`).
- **Trả về:** `DS_OK` nếu tham số hợp lệ; `DS_ERR_ARG` nếu `link == NULL`, `pin_d < 0`, `pin_s < 0` hoặc `pin_d == pin_s`.
- **Lưu ý quan trọng:** `ds_begin()` **chưa** kiểm tra chân có an toàn phần cứng hay không (chân strapping, Flash/PSRAM, input-only, khác bank 32-bit, hoặc `GPIO 16` trên ESP8266). Kiểm tra `ds_hal_validate_pins()` diễn ra ở lần gọi `ds_send()` hoặc `ds_receive()` đầu tiên và sẽ trả về `DS_ERR_UNSAFE_PIN`.

### 3.2. `ds_end`
*Vị trí:* `ds_proto.h` (**L73**) · `ds_proto.c` (**L77–L95**)
```c
void ds_end(ds_link_t *link);
```
- **Mô tả:** Giải phóng handle `tx` hoặc `rx` đang mở (gỡ ngắt Wake nếu có, trả 2 chân về `INPUT + PULL-UP` an toàn), xóa con trỏ tạm `rx_buf`/`rx_max_len`/`rx_len`/`rx_overflow` và đặt `initialized = false`.
- **Tham số:** `link` — an toàn khi truyền `NULL` hoặc gọi lặp lại nhiều lần.
- **Trả về:** `void`.

### 3.3. `ds_set_max_rate`
*Vị trí:* `ds_proto.h` (**L84**) · `ds_proto.c` (**L97–L111**)
```c
ds_err_t ds_set_max_rate(ds_link_t *link, uint8_t max_rate_id);
```
- **Mô tả:** Đặt giới hạn trên cho thuật toán thích nghi tốc độ (`0..11`). Nếu handle `tx` đang mở (`link->tx != NULL`), cấu hình được áp dụng ngay lập tức qua `ds_tx_set_rate_cfg()`; nếu chưa mở, giá trị được lưu và áp dụng khi `ds_send()` khởi tạo `tx`.
- **Tham số:**
  - `link`: Liên kết đã khởi tạo (`initialized == true`).
  - `max_rate_id`: Bậc tốc độ tối đa (`0..11`). *Lưu ý: tầng HAL vẫn tự kẹp trần theo CPU (`ESP32 @ 240 MHz → R11`, `ESP32-C3 @ 160 MHz → R9`, `ESP32 @ 80 MHz → R6`, `ESP8266 @ 160 MHz → R3`, `ESP8266 @ 80 MHz → R2`).*
- **Trả về:** `DS_OK` nếu thành công; `DS_ERR_ARG` nếu `link == NULL`, chưa gọi `ds_begin()`, hoặc `max_rate_id >= DS_RATE_COUNT` (`12`).
- **Lưu ý:** Không tự thay đổi `max_rate` của handle `rx` (bên RX luôn chấp nhận đến trần HAL `ds_hal_max_supported_rate()`).

### 3.4. `ds_send`
*Vị trí:* `ds_proto.h` (**L94**) · `ds_proto.c` (**L113–L147**)
```c
ds_err_t ds_send(ds_link_t *link, const void *data, size_t len);
```
- **Mô tả:** Gửi một vùng đệm nhị phân (`len` byte) trong một phiên hoàn chỉnh:
  1. Nếu `link->rx != NULL`: tự hủy `rx`.
  2. Nếu `link->tx == NULL`: tự khởi tạo `tx` với cấu hình `pin_d`, `pin_s`, `max_rate_id`.
  3. Xóa trắng `last_tx_stats`, cấp mã phiên `sid = next_session_id` và tăng quay vòng `1..255` (bỏ qua `0`).
  4. Gọi `ds_tx_send_buf(link->tx, sid, data, len, &link->last_tx_stats)`.
  5. Lưu kết quả vào `link->last_err` và trả về.
- **Tham số:**
  - `link`: Liên kết đã khởi tạo.
  - `data`: Con trỏ nguồn dữ liệu (chỉ được phép `NULL` khi `len == 0`).
  - `len`: Số byte cần gửi (hỗ trợ cả `0` byte).
- **Trả về:** `DS_OK` nếu truyền thành công; `DS_ERR_ARG`, `DS_ERR_UNSAFE_PIN`, `DS_ERR_NO_MEM`, `DS_ERR_LINK_LOST`, ... nếu lỗi.

### 3.5. `ds_send_str`
*Vị trí:* `ds_proto.h` (**L103**) · `ds_proto.c` (**L149–L155**)
```c
ds_err_t ds_send_str(ds_link_t *link, const char *str);
```
- **Mô tả:** Hàm tiện ích gọi `ds_send(link, str, strlen(str))` (gửi chuỗi ký tự kết thúc NUL, **không** gửi ký tự `'\0'` cuối cùng).
- **Tham số:**
  - `link`: Liên kết đã khởi tạo.
  - `str`: Con trỏ chuỗi C hợp lệ (không được `NULL`).
- **Trả về:** `DS_ERR_ARG` nếu `str == NULL`; ngược lại trả đúng mã của `ds_send()`.
- **Cảnh báo:** **Không** dùng cho dữ liệu nhị phân (struct, mảng ảnh, số nguyên nhiều byte) vì byte `0x00` đầu tiên sẽ làm cắt cụt dữ liệu.

### 3.6. `ds_receive`
*Vị trí:* `ds_proto.h` (**L115**) · `ds_proto.c` (**L157–L215**)
```c
int ds_receive(ds_link_t *link, void *buf, size_t max_len, uint32_t timeout_ms);
```
- **Mô tả:** Chờ tối đa `timeout_ms` để bắt xung `Wake` và nhận trọn một phiên dữ liệu vào `buf`:
  1. Kiểm tra `link`, `buf` (chỉ được `NULL` khi `max_len == 0`), và `max_len <= INT_MAX`.
  2. Nếu `link->tx != NULL`: tự hủy `tx`.
  3. Nếu `link->rx == NULL`: tự khởi tạo `rx` kèm 2 callback nội bộ `link_on_session_start` và `link_on_payload` (chống tràn số nguyên bằng kiểm tra `offset > rx_max_len || len > rx_max_len - offset`).
  4. Xóa trắng `last_rx_stats`, gắn tạm `rx_buf = buf`, `rx_max_len = max_len`, chạy `ds_rx_receive_session(link->rx, timeout_ms, &link->last_rx_stats)`.
  5. Ngay sau khi phiên kết thúc, **xóa ngay** `rx_buf = NULL` và `rx_max_len = 0` trước khi trả về.
- **Tham số:**
  - `link`: Liên kết đã khởi tạo.
  - `buf`: Vùng đệm đích do người gọi cấp phát (tồn tại suốt thời gian chờ).
  - `max_len`: Sức chứa tối đa của `buf` (byte, tối đa `INT_MAX`).
  - `timeout_ms`: Thời gian tối đa chờ xung `Wake` (ms).
- **Hợp đồng giá trị trả về (3 trường hợp):**

| Giá trị trả về `n` | `ds_last_err(link)` | Ý nghĩa |
| :---: | :---: | :--- |
| **`n > 0`** | `DS_OK` | Nhận thành công `n` byte hợp lệ vào `buf[0..n-1]`. |
| **`n == 0`** | `DS_ERR_TIMEOUT_WAKE` | Hết `timeout_ms` chưa có TX gọi — **trạng thái bình thường** khi lặp lắng nghe. |
| **`n == 0`** | `DS_OK` | TX đã gửi hợp lệ một phiên **0 byte**. |
| **`n < 0`** | `(ds_err_t)(-n)` | Lỗi (ví dụ `-(int)DS_ERR_NO_MEM` khi dữ liệu đến lớn hơn `max_len`, `-(int)DS_ERR_UNSAFE_PIN`, `-(int)DS_ERR_TIMEOUT_SESSION`). |

> **Lưu ý về tràn `buf`:** Khi TX gửi nhiều hơn `max_len` byte, callback nội bộ đặt `rx_overflow = true` và trả `false`. Theo cơ chế **4A-1** ở `v1.0.1`, tầng RX vẫn kết thúc sạch phiên trên dây (nhận `CTRL_STATS`), sau đó `ds_receive()` trả **`-(int)DS_ERR_NO_MEM`** và gán `link->last_err = DS_ERR_NO_MEM`.

### 3.7. `ds_last_err`
*Vị trí:* `ds_proto.h` (**L118**) · `ds_proto.c` (**L217–L220**)
```c
ds_err_t ds_last_err(const ds_link_t *link);
```
- Trả về mã `ds_err_t` của lời gọi gần nhất (`DS_ERR_ARG` nếu `link == NULL`).

### 3.8. `ds_last_tx_stats`
*Vị trí:* `ds_proto.h` (**L121**) · `ds_proto.c` (**L222–L225**)
```c
const ds_tx_stats_t *ds_last_tx_stats(const ds_link_t *link);
```
- Trả về con trỏ chỉ-đọc tới thống kê của lần `ds_send()` / `ds_send_str()` gần nhất (`NULL` nếu `link == NULL`).
- Các trường chính: `total_tx_frames`, `retransmissions`, `ack_timeouts`, `link_recoveries`, `global_crc32`.

### 3.9. `ds_last_rx_stats`
*Vị trí:* `ds_proto.h` (**L124**) · `ds_proto.c` (**L227–L230**)
```c
const ds_rx_stats_t *ds_last_rx_stats(const ds_link_t *link);
```
- Trả về con trỏ chỉ-đọc tới thống kê của lần `ds_receive()` gần nhất (`NULL` nếu `link == NULL`).
- Các trường chính: `t_wake_us`, `t_data_start_us`, `t_end_us`, `rx_valid`, `rx_crc_err`, `unique_packets_ok`, `frames_dup`, `frames_payload_err`, `rate_hist[12]`, `valid_unique_payload_bytes`, `expected_total_bytes`, `global_crc32`, `has_tx_stats`, `reported_tx_frames`, `reported_tx_crc32`, `session_id`.

---

## 4. Xử lý lỗi & Kiểm chứng toàn vẹn dữ liệu

### 4.1. Giải mã giá trị trả về của `ds_receive()`
```c
int n = ds_receive(&link, buf, sizeof(buf) - 1, 500U);
if (n > 0) {
    /* Nhận thành công n byte */
} else if (n == 0) {
    if (ds_last_err(&link) == DS_ERR_TIMEOUT_WAKE) {
        /* Bình thường: hết 500 ms chưa có TX gửi */
    } else {
        /* Phiên hợp lệ nhưng độ dài 0 byte */
    }
} else {
    ds_err_t err = (ds_err_t)(-n);
    printf("RX loi: %s\n", ds_diag_err_name(err));
}
```

### 4.2. Bảng mã lỗi thường gặp khi dùng API Mức 1

| Mã lỗi | Nguyên nhân | Cách xử lý |
| :--- | :--- | :--- |
| `DS_ERR_ARG` | `link == NULL`, chưa `ds_begin()`, `pin_d == pin_s`, `max_rate_id >= 12`, `max_len > INT_MAX` | Kiểm tra tham số trước khi gọi. |
| `DS_ERR_UNSAFE_PIN` | Chân cấm (strapping, Flash, USB, `GPIO 16` trên ESP8266) hoặc `D`/`S` khác bank 32-bit | Đổi sang cặp chân an toàn cùng bank (vd ESP32: `18,19` / `25,26`; C3: `3,4`; 8266: `4,5`). |
| `DS_ERR_NO_MEM` | Hết RAM heap khi khởi tạo handle, **hoặc** `ds_receive()` bị tràn `buf` | Tăng kích thước `buf` phía nhận hoặc giảm kích thước bản tin TX. |
| `DS_ERR_TIMEOUT_WAKE` | Hết `timeout_ms` chưa có TX gọi | Bình thường — tiếp tục vòng lặp lắng nghe. |
| `DS_ERR_TIMEOUT_SESSION` | Đang nhận dở thì mất tín hiệu `> 2000 ms` | Kiểm tra dây nối, đảm bảo không rút dây/mất nguồn TX. |
| `DS_ERR_LINK_LOST` | TX không bắt tay được hoặc không tiến dữ liệu `> 3000 ms` (cập nhật v1.0.1) | Kiểm tra RX đã bật lắng nghe, kiểm tra dây `D`/`S`/`GND`. |

### 4.3. Kiểm tra bổ sung mức toàn vẹn `v1.0.1`
Dù `ds_receive()` trả `n > 0`, với dữ liệu quan trọng nên đối chiếu thêm thống kê:
```c
const ds_rx_stats_t *st = ds_last_rx_stats(&link);
bool integrity_ok = (st != NULL) &&
                    (st->frames_payload_err == 0U) &&
                    (st->valid_unique_payload_bytes == (uint64_t)st->expected_total_bytes) &&
                    st->has_tx_stats &&
                    (st->global_crc32 == st->reported_tx_crc32);
```

---

## 5. Sáu Use Case thực tế (sẵn sàng sao chép)

### UC1 — Truyền chuỗi đơn giản 1 chiều (Loopback 2 nhân trên ESP32-WROOM-32)
```c
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "ds_proto.h"

static void rx_task(void *arg) {
    (void)arg;
    ds_link_t rx;
    static char buf[256];
    if (ds_begin(&rx, 25, 26) != DS_OK) { vTaskDelete(NULL); return; }

    for (;;) {
        int n = ds_receive(&rx, buf, sizeof(buf) - 1, 500U);
        if (n > 0) {
            buf[n] = '\0';
            printf("RX (%d B): %s\n", n, buf);
        } else if (n < 0) {
            printf("RX ERR: %s\n", ds_diag_err_name((ds_err_t)(-n)));
        }
    }
}

static void tx_task(void *arg) {
    (void)arg;
    ds_link_t tx;
    if (ds_begin(&tx, 18, 19) != DS_OK) { vTaskDelete(NULL); return; }

    vTaskDelay(pdMS_TO_TICKS(500)); /* Đợi RX sẵn sàng */
    for (int i = 1; ; i++) {
        char msg[64];
        snprintf(msg, sizeof(msg), "Xin chao DSAd #%d", i);
        ds_err_t err = ds_send_str(&tx, msg);
        printf("TX #%d: %s\n", i, ds_diag_err_name(err));
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

void app_main(void) {
    xTaskCreatePinnedToCore(rx_task, "ds_rx", 6144, NULL, 10, NULL, 1);
    xTaskCreatePinnedToCore(tx_task, "ds_tx", 8192, NULL,  8, NULL, 0);
}
```

### UC2 — Truyền cấu trúc nhị phân (`struct` chứa byte `0x00`)
Dùng `ds_send()` (tuyệt đối **không** dùng `ds_send_str()`), thống nhất `packed` để cùng bố cục bộ nhớ giữa các chip:
```c
typedef struct __attribute__((packed)) {
    uint32_t seq;
    int16_t  temp_x100;   /* 2534 = 25.34 °C */
    uint16_t hum_x100;    /* 6150 = 61.50 %  */
    uint8_t  flags;
} sensor_pkt_t;

/* Bên gửi */
sensor_pkt_t pkt = { .seq = 42, .temp_x100 = 2534, .hum_x100 = 6150, .flags = 0 };
ds_err_t err = ds_send(&tx, &pkt, sizeof(pkt));

/* Bên nhận */
sensor_pkt_t rx_pkt;
int n = ds_receive(&rx, &rx_pkt, sizeof(rx_pkt), 1000U);
if (n == (int)sizeof(rx_pkt)) {
    printf("seq=%lu temp=%.2f hum=%.2f\n",
           (unsigned long)rx_pkt.seq,
           rx_pkt.temp_x100 / 100.0f,
           rx_pkt.hum_x100 / 100.0f);
}
```

### UC3 — Hỏi–đáp bán song công 2 chiều (`PING`/`PONG` trên 1 cặp dây)
Một `ds_link_t` duy nhất tự động đảo chiều giữa `ds_send_str()` và `ds_receive()`:
```c
/* Bo A (Chủ động gửi PING -> chờ PONG) */
void board_a_poll(ds_link_t *link) {
    char reply[64];
    if (ds_send_str(link, "PING") == DS_OK) {
        int n = ds_receive(link, reply, sizeof(reply) - 1, 500U);
        if (n > 0) {
            reply[n] = '\0';
            printf("Bo A nhan: %s\n", reply);
        }
    }
}

/* Bo B (Lắng nghe PING -> nghỉ ngắn nhả bus -> gửi PONG) */
void board_b_loop(ds_link_t *link) {
    char req[64];
    int n = ds_receive(link, req, sizeof(req) - 1, 500U);
    if (n > 0) {
        req[n] = '\0';
        vTaskDelay(pdMS_TO_TICKS(10)); /* Cho bo A kịp chuyển sang RX */
        (void)ds_send_str(link, "PONG");
    }
}
```

### UC4 — Giới hạn trần tốc độ cho dây dài hoặc khi ghép với ESP8266
```c
ds_link_t tx;
ds_begin(&tx, 3, 4);        /* ESP32-C3: GPIO 3 (D), GPIO 4 (S) */
ds_set_max_rate(&tx, 3U);   /* Kẹp trần RATE 3 (125 kbps) để tránh thử lên R4 thừa khi RX là ESP8266 */
ds_send_str(&tx, "Gui sang ESP8266 khong bi dup retry!");
```

### UC5 — Đọc thống kê Goodput, PDR và kiểm tra CRC-32 trên API Mức 1
```c
static uint8_t buf[2048];
int n = ds_receive(&rx, buf, sizeof(buf), 1000U);
if (n > 0) {
    const ds_rx_stats_t *st = ds_last_rx_stats(&rx);
    int64_t dt_eff = st->t_end_us - st->t_wake_us;
    int64_t dt_ss  = st->t_end_us - st->t_data_start_us;
    uint32_t eff_x100 = (dt_eff > 0)
        ? (uint32_t)((st->valid_unique_payload_bytes * 800000ULL) / (uint64_t)dt_eff) : 0U;
    uint32_t ss_x100 = (dt_ss > 0)
        ? (uint32_t)((st->valid_unique_payload_bytes * 800000ULL) / (uint64_t)dt_ss) : 0U;
    uint32_t pdr_x100 = (st->has_tx_stats && st->reported_tx_frames > 0U)
        ? (uint32_t)(((uint64_t)st->rx_valid * 10000ULL) / st->reported_tx_frames) : 0U;
    bool crc_ok = st->has_tx_stats && (st->global_crc32 == st->reported_tx_crc32);

    printf("RX %d B | eff=%lu.%02lu kbps | steady=%lu.%02lu kbps | PDR=%lu.%02lu%% | crc_ok=%d\n",
           n,
           (unsigned long)(eff_x100 / 100U), (unsigned long)(eff_x100 % 100U),
           (unsigned long)(ss_x100 / 100U),  (unsigned long)(ss_x100 % 100U),
           (unsigned long)(pdr_x100 / 100U), (unsigned long)(pdr_x100 % 100U),
           crc_ok ? 1 : 0);
}
```

### UC6 — Sử dụng trên Arduino / ESP8266EX (hoặc ESP32 C++)
```cpp
#include <Arduino.h>
#include "src/ds_proto.h"   // Trên ESP-IDF C++: #include "ds_proto.h"

static ds_link_t s_bus;
static char s_rx_buf[256];

void setup() {
    Serial.begin(115200);
    ds_begin(&s_bus, 4, 5);         // NodeMCU v2: GPIO 4 (D2) = D, GPIO 5 (D1) = S (không dùng GPIO 16)
    ds_set_max_rate(&s_bus, 3U);    // ESP8266 @ 160 MHz: trần tối đa RATE 3
}

void loop() {
    int n = ds_receive(&s_bus, s_rx_buf, sizeof(s_rx_buf) - 1, 500U);
    if (n > 0) {
        s_rx_buf[n] = '\0';
        Serial.print("RX: ");
        Serial.println(s_rx_buf);
        delay(10);
        ds_send_str(&s_bus, "ACK_FROM_8266");
    }
}
```

---

## 6. Giới hạn & Các lỗi thường gặp (Anti-Patterns)

1. **Dùng `ds_send_str()` cho dữ liệu nhị phân:** `strlen()` sẽ dừng ở byte `0x00` đầu tiên → phải dùng `ds_send(link, &obj, sizeof(obj))`.
2. **Dùng chung 1 biến `ds_link_t` cho 2 task chạy đồng thời:** API Mức 1 không có mutex nội bộ. Nếu 2 task/core cần hoạt động độc lập, hãy tạo **2 biến `ds_link_t` riêng trên 2 cặp chân khác nhau**.
3. **Khai báo `buf` nhận lớn trên stack task:** trên ESP32/ESP8266 stack giới hạn (thường `4–8 KB`). Với buffer từ `1 KB` trở lên, hãy khai báo `static uint8_t buf[...];`.
4. **Chủ quan với kết quả `ds_begin() == DS_OK`:** lỗi chân không an toàn (`DS_ERR_UNSAFE_PIN`) chỉ được kiểm tra ở lần `ds_send()` / `ds_receive()` đầu tiên.
5. **Đảo chiều TX ↔ RX quá dồn dập (hàng trăm lần/giây):** vì mỗi lần đảo vai trò sẽ gọi `deinit` rồi `init` lại, hãy gom dữ liệu gửi theo lô và chừa một khoảng nghỉ nhỏ (~5–10 ms) để đối tác kịp chuyển sang lắng nghe.
6. **Khi nào cần chuyển sang API Mức 2 (`ds_tx.h` / `ds_rx.h`)?**
   - Cần truyền luồng lớn (`16 KB – 256 KB`) mà không cấp phát toàn bộ trong RAM (`ds_tx_send_stream()`).
   - Cần khóa tốc độ cố định (`fixed_rate_mode = 1`) để benchmark từng bậc `RATE 0..11`.
   - Cần truy xuất bộ đệm sự kiện `ds_tx_get_trace()` / `ds_rx_get_trace()` để chẩn đoán timing chi tiết.

---

**Tài liệu liên quan:**
- [`docs/library_guide.md`](library_guide.md) — Hướng dẫn tổng quan cả 2 mức API và cách port HAL.
- [`docs/DEVELOPER_INTERNALS.md`](DEVELOPER_INTERNALS.md) — Biến nội bộ, ngân sách RAM và cơ chế streaming.
- [`docs/UM_DS_PROTO.md`](UM_DS_PROTO.md) — Sổ tay đầy đủ giao thức `UM-DSAD`.
