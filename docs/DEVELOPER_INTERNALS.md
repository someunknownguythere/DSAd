# Đặc tả Nội bộ Mã nguồn Thư viện DSAd (`DEVELOPER_INTERNALS.md`)

> **Đối tượng:** Lập trình viên đọc hiểu, tích hợp sâu, debug hoặc bảo trì/mở rộng mã nguồn trong `components/ds_proto/`.  
> **Phạm vi:** Đặc tả chi tiết **toàn bộ biến & cấu trúc dữ liệu nội bộ**, **luồng xử lý Input/Output (App I/O ↔ PHY ↔ GPIO/HAL)**, **cơ chế Streaming theo `offset` & Re-slice `C1`**, cùng **cẩm nang chỉnh sửa/mở rộng mã nguồn an toàn** cho giao thức **DSAd (*Data Strobe Adaptive Transfer protocol*)**.

---

## Mục lục

1. [Bản đồ kiến trúc file & phụ thuộc nội bộ](#1-bản-đồ-kiến-trúc-file--phụ-thuộc-nội-bộ)
2. [Đặc tả toàn bộ biến tĩnh, struct nội bộ & ngân sách RAM](#2-đặc-tả-toàn-bộ-biến-tĩnh-struct-nội-bộ--ngân-sách-ram)
3. [Luồng xử lý Input / Output (Application I/O & Hardware GPIO I/O)](#3-luồng-xử-lý-input--output-application-io--hardware-gpio-io)
4. [Đặc tả cơ chế Streaming & Re-slice an toàn (`C1`)](#4-đặc-tả-cơ-chế-streaming--re-slice-an-toàn-c1)
5. [Cẩm nang bảo trì, cập nhật & mở rộng mã nguồn](#5-cẩm-nang-bảo-trì-cập-nhật--mở-rộng-mã-nguồn)

---

## 1. Bản đồ kiến trúc file & phụ thuộc nội bộ

```text
Tầng 4 — API & Facade (ứng dụng chỉ include thư mục include/)
  ds_proto.h / ds_proto.c   ──► Bọc ds_tx.h + ds_rx.h (lazy half-duplex switching)
  ds_tx.h    / ds_tx.c      ──► Tx FSM (Stop-and-Wait ARQ, streaming, recovery)
  ds_rx.h    / ds_rx.c      ──► Rx FSM (Wake, CTRL_SYNC, Trial/Commit, EOF_LINGER)

Tầng 3 — Lõi giao thức độc lập phần cứng (thuần C11, 0 SDK header)
  ds_adapt.h / ds_adapt.c   ──► Hysteresis 3 vùng (TH_UP=3%, TH_DOWN=15%, K_UP=2, COOLDOWN=12)
  ds_frame.h / ds_frame.c   ──► Pack/Unpack HDR0/HDR1/ACK/CTRL_SYNC/CTRL_STATS + CH_QUALITY
  ds_crc.h   / ds_crc.c     ──► LUT CRC-16-CCITT (0x1021), LUT CRC-8-AUTOSAR (0x2F), cầu nối CRC-32
  ds_diag.h  / ds_diag.c    ──► Ring buffer 256 slot (3 KB) + formatter snprintf
  ds_config_priv.h / .c     ──► Bảng DS_RATE_TABLE[0..11], 22 hằng số thời gian & verify_invariants()

Tầng 2 — PHY Pure Data-Strobe
  ds_phy.h   / ds_phy.c     ──► Wake, SOF, mã hóa/giải mã D-S, Majority Vote, IDLE_QUALIFY, STOP

Tầng 1 — HAL (nơi DUY NHẤT gọi thanh ghi / SDK)
  hal/ds_hal.h              ──► Hợp đồng HAL (inline platform_buf[8] = 64 B)
  hal/ds_hal_esp_idf.c      ──► ESP32 / S2 / S3 / C3 / C6 (W1TS/W1TC, portMUX, Wake ISR, ROM CRC-32)
  hal/ds_hal_esp8266.c      ──► ESP8266 LX106 (GPOS/GPOC/GPI, xt_rsil, Soft WDT feed, C CRC-32)
```

---

## 2. Đặc tả toàn bộ biến tĩnh, struct nội bộ & ngân sách RAM

### 2.1. Danh sách đầy đủ các biến tĩnh (`static` cấp file) trong toàn thư viện

Thư viện **tuyệt đối không có biến toàn cục dùng chung giữa Tx và Rx**. Chỉ có đúng 3 file chứa biến `static` cấp file:

| File | Biến `static` | Kiểu & kích thước | Vai trò & tính an toàn đa nhân (Thread/Core Safety) |
| :--- | :--- | :--- | :--- |
| `ds_config.c` | `s_rate_table[12]` | `ds_rate_profile_t[12]` (~240 B) | Lưu 12 hồ sơ tốc độ (`hold_ns`, `hold_cycles`, `win_start_cycles`, `win_step_cycles`, `vote_n`, `vote_thresh`, `drive_low`, `max_payload`). Ghi 1 lần trong `ds_config_init(cpu_mhz)` khi init; chỉ đọc trên hot-path. |
| `ds_config.c` | `s_configured_mhz` | `uint32_t` (4 B) | Ghi nhớ tần số CPU đã scale (mặc định `240`) để `ds_config_init()` trở nên idempotent (gọi lặp lại cùng MHz không tính lại). |
| `ds_crc.c` | `s_crc16_lut[256]` | `uint16_t[256]` (512 B) | Bảng tra cứu 256 phần tử cho `CRC-16-CCITT` (`0x1021`), đặt trong RAM để hàm `DS_IRAM_ATTR` tra trực tiếp không dính cache miss Flash. |
| `ds_crc.c` | `s_crc8_lut[256]` | `uint8_t[256]` (256 B) | Bảng tra cứu 256 phần tử cho `CRC-8-AUTOSAR` (`0x2F`). |
| `ds_crc.c` | `s_crc_inited` | `bool` (1 B) | Cờ đã sinh xong cả 2 bảng LUT (khởi tạo 1 lần trong `ds_crc_init()`). |
| `ds_hal_esp8266.c` *(chỉ ESP8266 đơn nhân)* | `s_cpu_freq_mhz`, `s_last_wdt_feed_us`, `s_in_crit`, `s_time_last32`, `s_time_hi32` | `4×uint32_t + 1×uint8_t` (17 B) | Lưu đệm tần số CPU (tránh gọi hàm Flash `system_get_cpu_freq()` ở hot-path), mở rộng `system_get_time()` 32-bit thành 64-bit đơn điệu, và khóa `system_soft_wdt_feed()` khi đang giữ critical section (`s_in_crit == 1`). |

> **Lưu ý khi bảo trì:** Vì `s_rate_table` và `s_crc*_lut` được khởi tạo trong `ds_tx_init()` / `ds_rx_init()`, nếu chạy dual-core nên khởi tạo handle trong `app_main()` (hoặc khởi tạo xong trước khi hai core cùng chạy) hoặc đảm bảo cùng `cpu_freq_mhz`. Trên thực tế cả hai core chia sẻ cùng một tần số CPU nên `ds_config_init()` an toàn.

---

### 2.2. Các cấu trúc trạng thái theo từng thực thể (Per-Instance Structs)

#### A. Ngữ cảnh Facade — `ds_link_t` (`include/ds_proto.h`, do caller cấp phát)

| Nhóm trường | Biến | Kiểu | Ý nghĩa & vòng đời |
| :--- | :--- | :--- | :--- |
| Cấu hình chân | `pin_d`, `pin_s` | `int` | Cặp chân GPIO `(D, S)` lưu từ `ds_begin()`. |
| Handle lười | `tx`, `rx` | `ds_tx_handle_t`, `ds_rx_handle_t` | **Bất biến:** tối đa chỉ **1 trong 2** khác `NULL` tại một thời điểm (chuyển đổi tự động khi gọi `ds_send` ↔ `ds_receive`). |
| Điều khiển phiên | `next_session_id` | `uint8_t` | Tự tăng `1..255` (quay vòng về `1`, bỏ `0`) cho mỗi lần `ds_send()`. |
| Tốc độ | `max_rate_id`, `fixed_rate_mode`, `fixed_rate_id` | `uint8_t` | Cấu hình tốc độ áp dụng khi tạo handle `tx`/`rx` hoặc gọi `ds_set_max_rate()`. |
| Trạng thái & kết quả | `initialized`, `last_err`, `last_tx_stats`, `last_rx_stats` | `bool`, `ds_err_t`, `ds_*_stats_t` | Trạng thái mở liên kết và bản sao kết quả/thống kê của thao tác gần nhất. |
| Buffer nhận tạm | `rx_buf`, `rx_max_len`, `rx_len`, `rx_overflow` | `uint8_t*`, `size_t`, `bool` | **Chỉ có hiệu lực bên trong `ds_receive()`**; được xóa `rx_buf = NULL` ngay trước khi trả về để chống dangling pointer. |

#### B. Ngữ cảnh phía phát — `ds_tx_ctx_t` (`src/ds_tx.c`, `calloc` 1 lần trong `ds_tx_init`)

| Trường | Kiểu | Vai trò |
| :--- | :--- | :--- |
| `port` | `ds_hal_port_t` | Trạng thái cổng HAL (`pin_d/s`, `mask_d/s`, `drive_low`, `platform_buf[8]`). |
| `cfg` | `ds_tx_config_t` | Bản sao cấu hình do ứng dụng truyền vào (`fill_payload_cb`, `user_ctx`, `enable_trace`, `fixed_rate_*`). |
| `adapt` | `ds_adapt_ctx_t` | Bộ điều khiển thích nghi 3 vùng (`cur_rate`, `next_rate`, `max_rate`, `good_streak`, `cooldown_cnt`, `fixed_mode`, `fixed_rate`). |
| `trace` | `ds_trace_buf_t` | Vòng đệm chẩn đoán 256 phần tử (`256 × 12 B = 3072 B` mảng sự kiện + metadata). |
| `max_rate` | `uint8_t` | Giá trị `min(cfg->max_rate_id, ds_hal_max_supported_rate())`. |

**Các biến cục bộ điều phối phiên trong `tx_run_session()` (cấp phát trên stack của Tx task):**

| Biến cục bộ | Kiểu | Vai trò trong vòng đời phiên |
| :--- | :--- | :--- |
| `state` | `uint8_t` | Trạng thái hiện tại của Tx FSM (`TX_STATE_WAKE_SYNC .. TX_STATE_DONE`). |
| `tx_seq` | `uint8_t` | Bit thứ tự Stop-and-Wait (`0` hoặc `1`), chỉ đảo `tx_seq ^= 1` sau khi xác nhận `ACK` hợp lệ (hoặc `C1` recovery). |
| `offset` | `uint32_t` | Vị trí byte tuyệt đối kế tiếp chưa được Rx xác nhận (`0 .. total_bytes`). |
| `last_len` | `uint8_t` | Độ dài (`0..64 B`) của lát payload đang nằm trong `payload_buf`. |
| `have_slice` | `bool` | `true` = `payload_buf[0..last_len-1]` đang giữ lát chờ ACK (không cắt lại khi retry). |
| `payload_buf[64]` | `uint8_t[64]` | Bộ đệm giữ đúng 1 lát payload hiện hành để phục vụ retry và tính `global_crc32` sau ACK. |
| `raw_buf[68]` | `uint8_t[68]` | Bộ đệm khung thô đã đóng gói (`HDR0 + HDR1 + payload + CRC16`) đưa xuống `ds_phy_send_raw()`. |
| `retry_cnt` | `uint8_t` | Số lần phát lại liên tiếp của lát hiện tại (`0..DS_MAX_RETRIES`, vượt `3` → `TX_STATE_RECOVER_BASE`). |
| `is_recovery` | `bool` | `true` khi `TX_STATE_WAKE_SYNC` là lần đồng bộ phục hồi sau lỗi (bật bit `RETRY=1` và kích hoạt nhánh `C1` re-slice). |
| `is_eof` | `bool` | `true` khi `offset + last_len >= total_bytes` → gửi `DS_TYPE_DATA_EOF` và khóa `r_send_hdr = r_old`. |
| `was_switch` | `bool` | `true` khi khung vừa phát đề nghị đổi tốc độ (`r_send_hdr != r_old`) → dùng `2600 µs` retry wait thay vì `1700 µs`. |
| `pending_downgrade` | `bool` | Đánh dấu có lỗi/timeout trên cùng tốc độ `r_old`; ngay khi lát hiện tại được ACK thành công sẽ hạ `next_rate = r_old - 1`. |
| `r_old`, `r_send_hdr` | `uint8_t` | `r_old`: tốc độ phát khung `DATA`; `r_send_hdr`: tốc độ ghi trong `HDR1.RATE_ID` và dùng để lắng nghe `ACK`. |
| `t_data_end_us` | `int64_t` | Mốc thời gian (µs) ngay sau `STOP` của `DATA` để `tx_wait_remaining_us()` chờ đúng đủ `1700/2600 µs`. |

#### C. Ngữ cảnh phía nhận — `ds_rx_ctx_t` (`src/ds_rx.c`, `calloc` 1 lần trong `ds_rx_init`)

| Trường | Kiểu | Bền vững qua các phiên? | Vai trò |
| :--- | :--- | :---: | :--- |
| `port`, `cfg`, `trace`, `stats`, `max_rate` | struct / `uint8_t` | Có | Cổng HAL (có Wake ISR), callback ứng dụng, vòng đệm trace, thống kê phiên và trần tốc độ. |
| `last_session_id` | `uint8_t` | **Có** | ID phiên gần nhất — dùng để phân biệt phiên mới, resync phiên đang chạy, hoặc phiên đã xong (`D2`). |
| `has_last_session` | `uint8_t` | **Có** | `0` lúc mới init; chuyển thành `1` từ phiên hợp lệ đầu tiên. |
| `last_session_done` | `uint8_t` | **Có** | Đặt `= 1` ngay lần đầu nhận `DATA_EOF` (khóa cứng `t_end_us`); nếu sau đó nhận `CTRL_SYNC` trùng `last_session_id` → trả `DS_ATYPE_DONE`. |
| `last_eof_seq` | `uint8_t` | **Có** | Lưu bit `SEQ` của khung `DATA_EOF` cuối để echo lại trong `DS_ATYPE_DONE`. |
| `expected_seq` | `uint8_t` | Trong phiên | Bit thứ tự Stop-and-Wait kế tiếp Rx mong đợi (`0` lúc mở phiên mới, đảo sau mỗi gói duy nhất hợp lệ). |
| `current_offset` | `uint32_t` | Trong phiên | Tổng số byte duy nhất hợp lệ đã giao cho `on_payload_cb` — truyền trực tiếp làm tham số `offset`. |

**Biến cục bộ trong `ds_rx_receive_session()`:** `state`, `r_old`, `r_trial` (tốc độ đang thử nghiệm trong cửa sổ `800 µs`), `t_wake_cand_us` + `has_wake_cand` (mốc Wake ứng viên — chỉ chốt thành `stats.t_wake_us` khi nhận đúng `CTRL_SYNC` mở phiên mới, tránh bị `False Wake` làm bẩn thống kê), `t_state_start_us`, `t_last_valid_us` (đếm `50 ms` fallback và `2000 ms` session timeout), `t_eof_start_us` (đếm `10 ms` `RX_EOF_LINGER`).

#### D. Ngữ cảnh HAL không `malloc` — `ds_hal_port_t` (`src/hal/ds_hal.h`)
- Trường `uint64_t platform_buf[8]` cấp sẵn **64 byte** canh lề 8-byte ngay bên trong `ds_hal_port_t`.
- `ds_hal_esp_idf.c` ép kiểu sang `ds_idf_priv_t` (`portMUX_TYPE mux`, `SemaphoreHandle_t wake_sem`, `bank`, `shift_d`, `shift_s`, `crit_held`, `isr_added`, `od_enabled`).
- `ds_hal_esp8266.c` ép kiểu sang `ds_esp8266_priv_t` (`saved_ps`, `last_t32`, `hi_t32`, `crit_held`, `od_enabled`).
- Cả hai file đều bảo vệ biên bộ nhớ ngay lúc biên dịch bằng `_Static_assert(sizeof(priv) <= sizeof(p->platform_buf))`.

#### E. Ngân sách bộ nhớ ước tính (Memory Footprint)

| Thành phần | Vị trí cấp phát | Kích thước xấp xỉ | Ghi chú |
| :--- | :--- | :---: | :--- |
| Biến tĩnh toàn thư viện (ESP-IDF) | `.bss` / `.data` | **~1.02 KB** | `s_rate_table` (240 B) + `s_crc16_lut` (512 B) + `s_crc8_lut` (256 B) |
| 1 `ds_tx_ctx_t` (`ds_tx_init`) | Heap (`calloc` 1 lần) | **~3.25 KB** | Trong đó `ds_trace_buf_t` chiếm `~3.0 KB` (`3,072 B` sự kiện + metadata) |
| 1 `ds_rx_ctx_t` (`ds_rx_init`) | Heap (`calloc` 1 lần) | **~3.45 KB** | Gồm `ds_trace_buf_t` (`~3.0 KB`) + `ds_rx_stats_t` (~192 B) |
| 1 `ds_link_t` (`ds_proto.h`) | Static / Stack caller | **~280 B** | Chưa tính handle `tx`/`rx` được cấp phát lười bên trong |
| Stack hoạt động trong `tx_run_session` / `ds_rx_receive_session` | Stack của task | **~450–600 B** | Gồm `payload_buf[64]`, `raw_buf[68]`, `ds_data_frame_t` (~72 B), `ds_phy_rx_metrics_t` (24 B) |
| **Stack khuyến nghị khi tạo FreeRTOS task** | `xTaskCreate*` | **6144 B (Rx) / 8192 B (Tx)** | Dư rộng cho `ESP_LOGI` / `snprintf` ở tầng ứng dụng |

---

## 3. Luồng xử lý Input / Output (Application I/O & Hardware GPIO I/O)

### 3.1. Luồng Input / Output tầng ứng dụng (Application Data Path)

```text
[ỨNG DỤNG — PHÍA PHÁT (TX)]
  1) ds_send / ds_tx_send_buf(buf, len)   ──► src_buf != NULL ──► memcpy(payload_buf, src_buf + offset, last_len)
  2) ds_tx_send_stream(total_bytes)       ──► fill_payload_cb(offset, payload_buf, last_len, user_ctx)
                                                       │
                                                       ▼
  ds_frame_pack_data(&frame, raw_buf) ──► HDR0 | HDR1 | PAYLOAD | CRC-16(BE) (4..68 B)
                                                       │
                                                       ▼
  ds_phy_send_raw(&port, raw_buf, raw_len, r_old) ──► Dây vật lý (D, S)

[ỨNG DỤNG — PHÍA NHẬN (RX)]
  Dây vật lý (D, S) ──► ds_phy_recv_raw() ──► raw[4..68 B] + ds_phy_rx_metrics_t
                                                       │
                                                       ▼
  ds_frame_unpack_data(raw, len, r_old, &frame) (kiểm tra LEN, CRC-16, HDR1.RSVD==0)
                                                       │
               ┌───────────────────────────────────────┴───────────────────────────────────────┐
               ▼ (!is_dup: gói mới đúng thứ tự)                                                ▼ (is_dup: gói trùng)
  on_payload_cb(current_offset, payload, len, user_ctx)                           Bỏ qua callback & CRC-32
  (hoặc link_on_payload() của ds_proto.c copy vào rx_buf[offset])                 chỉ tăng frames_dup++
  + cập nhật global_crc32 + current_offset += len + expected_seq ^= 1                          │
               └───────────────────────────────────────┬───────────────────────────────────────┘
                                                       ▼
  Kiểm tra deadline (< 400 µs) ──► tính CH_QUALITY (A3, C4) ──► ds_phy_send_raw(ACK 3 B)
```

**Các quy tắc I/O quan trọng cần nắm khi sửa code:**
1. **Bảo vệ tràn số nguyên ở `link_on_payload()` (`ds_proto.c`):** Luôn kiểm tra `offset > rx_max_len || len > rx_max_len - offset` (tránh phép cộng `offset + len` bị tràn) trước khi `memcpy`. Khi tràn, đặt `link->rx_overflow = true`, trả `false`, và `ds_receive()` trả `-(int)DS_ERR_NO_MEM`.
2. **Ràng buộc thời gian thực cho `on_payload_cb()`:** Callback chạy **trước** khi Rx phát `ACK`. Nếu tổng thời gian xử lý từ `t_frame_end_us` đến lúc phát `ACK` chạm **`DS_T_RX_ACK_DEADLINE_US = 400 µs`**, `rx_send_ack()` sẽ hủy `ACK` (`DS_ERR_DEADLINE_MISS`) để tránh đụng độ bus. Do đó **cấm gọi `printf`/`ESP_LOG`/Flash write** bên trong `on_payload_cb()`.
3. **Diagnostic Output không gây trễ:** Thư viện không bao giờ gọi `printf`/`ESP_LOG`. Mọi sự kiện ghi `O(1)` vào `ds_trace_buf_t` trong RAM (`DS_IRAM_ATTR ds_diag_log`), chỉ định dạng chuỗi qua `ds_diag_format_*()` bằng `snprintf` sau khi phiên kết thúc.

---

### 3.2. Luồng Input / Output tầng vật lý & thanh ghi GPIO (Hardware I/O Path)

#### 1. Chuyển hướng bus không tạo xung nhiễu (0-Glitch Turnaround)
- **Giành bus (`ds_hal_bus_acquire_tx`):**
  - *ESP-IDF:* ghi `REG_WRITE(GPIO_OUT_W1TS_REG, mask)` (nạp mức `(1,1)` trước) **rồi mới** ghi `REG_WRITE(GPIO_ENABLE_W1TS_REG, mask)`.
  - *ESP8266:* ghi `GPOS = mask`, xóa bit Open-Drain `GPC(pin) &= ~(1 << GPCD)` (chuyển sang Push-Pull), rồi mới ghi `GPES = mask`.
- **Nhả bus (`ds_hal_bus_release`):**
  - *ESP-IDF:* `REG_WRITE(GPIO_ENABLE_W1TC_REG, mask)` → chân lập tức quay về `INPUT + PULL-UP` (nhờ đã cấu hình `pull_up_en = ENABLE` lúc init).
  - *ESP8266:* `GPEC = mask` và đặt lại `GPC(pin) |= (1 << GPCD)`.
- **Đảm bảo an toàn single-exit:** Mọi hàm phát/thu (`ds_phy_send_raw`, `ds_phy_recv_raw`, `tx_run_session`, `ds_rx_receive_session`) đều đi qua nhãn `cleanup:` để chắc chắn nhả bus và thoát critical section.

#### 2. Đọc & ghi cặp dây nguyên tử (Atomic Pair I/O)
- **Mã hóa 2-bit chuẩn nội bộ:** `ds_hal_read_pair()` luôn trả `uint8_t` với **`bit[0] = D`, `bit[1] = S`**:
  - `0x00` = `(0, 0)` (`Wake` / `SOF`)
  - `0x01` = `(1, 0)` (`D=1, S=0`)
  - `0x02` = `(0, 1)` (`D=0, S=1`)
  - `0x03` = `(1, 1)` (`IDLE` / `STOP`)
- **Đọc không lệch pha (0-skew read):** `ds_hal_validate_pins()` bắt buộc `D` và `S` nằm **cùng một bank 32-bit** (`0..31` hoặc `32..63`), nên `ds_hal_read_pair()` đọc cả hai dây trong **đúng 1 lệnh đọc thanh ghi** (`REG_READ(GPIO_IN_REG)` hoặc `GPI`).
- **Ghi không RMW (dual-core safe):** `ds_hal_write_pair()` tách `set_m` và `clr_m`, chỉ ghi vào thanh ghi `W1TS`/`W1TC` (ESP-IDF) hoặc `GPOS`/`GPOC` (ESP8266), không bao giờ đọc-sửa-ghi `GPIO_OUT_REG` nên Core 0 và Core 1 không bao giờ ghi đè chân của nhau.

#### 3. Luồng nhận khung động trên đường bay (`ds_phy_recv_raw`)
1. **Bước 1 — Dò `SOF` (ngoài critical section):** Đọc 2 mẫu liên tiếp đều bằng `0x00` để lọc nhiễu gai đơn, lưu `t_sof_start = CCOUNT`. Hết `sof_timeout_us` → `DS_ERR_TIMEOUT_SOF`.
2. **Bước 2 — Vào critical section (`B4`) & tách `Wake` (`A2`):** Chờ bus rời khỏi `0x00`. Nếu giữ `0x00` liên tục `>= 80 µs` (`wake_min_cyc`) → thoát critical section ngay, chờ nhả về `0x03`, trả `DS_ERR_WAKE_DETECTED` (không cộng `ds_violations`).
3. **Bước 3–5 — Vòng lặp thu từng bit MSB-first:**
   - Đợi `raw != prev` (hạn `200 µs`; quá hạn gọi `phy_diagnose_timeout(raw)` phân biệt `WIRE_OPEN_D`, `WIRE_OPEN_S`, `TIMEOUT_BIT`).
   - Chốt `t_edge`, lấy `vote_n` mẫu từ `t_edge + win_start` bước `win_step`.
   - `curr == prev` → **Glitch Reject** (`glitch_count++`, cho phép `<= 3`/bit, vượt → `DS_ERR_GLITCH_FLOOD`).
   - `d_curr != d_prev && s_curr != s_prev` → **`DS_ERR_DS_VIOLATION`**.
   - Cộng chỉ số chất lượng theo **quy tắc `A3`** (`right_samples` chỉ tính dây đổi; `wrong_samples` tính cả dây đứng yên bị crosstalk).
   - Lưu `d_curr` vào `buf` qua `phy_store_bit()` (MSB-first).
4. **Bước 6 — Cắt chiều dài động ngay sau byte 0 (`bit_idx == 7`):** Khi `fixed_len == 0` (thu `DATA`/`CTRL`), gọi `ds_frame_expected_len_cb(buf[0], &rate_ctx)` để lấy `total_bytes = 4 + LEN`. Nếu `LEN > max_payload(rx_rate_id)` → dừng thu ngay (`DS_ERR_BAD_LEN`), không phải chờ hết 68 byte!
5. **Bước 7 — Xác nhận `STOP (0x03)` & `cleanup:`:** Nếu trạng thái cuối khác `0x03`, đợi tối đa `200 µs` thấy `0x03`; sau đó luôn thoát critical section, chốt `t_frame_end_us` và trả kết quả.

#### 4. Luồng chờ `Wake` giữa ESP-IDF và ESP8266
- **ESP-IDF (`ds_hal_wait_wake_irq`):** Cài lại `GPIO_INTR_NEGEDGE` (phòng trường hợp app vừa gọi `gpio_config` thủ công), bật ngắt 2 chân, kiểm tra lại `ds_hal_read_pair() != 0x03` để tránh race condition, rồi ngủ không đốt CPU bằng `xSemaphoreTake(priv->wake_sem, ticks)`. ISR `ds_idf_wake_isr` (trong IRAM) gọi `xSemaphoreGiveFromISR()` đánh thức task ngay khi có sườn xuống.
- **ESP8266 (`ds_hal_wait_wake_irq`):** Do không dùng FreeRTOS semaphore, thực hiện vòng lặp polling chu kỳ `50 µs` kèm `system_soft_wdt_feed()` để không kích hoạt Soft WDT.

---

## 4. Đặc tả cơ chế Streaming & Re-slice an toàn (`C1`)

### 4.1. Nguyên lý cốt lõi: Địa chỉ hóa bằng byte `offset` tuyệt đối
Thay vì yêu cầu ứng dụng cấp phát bộ đệm khổng lồ chứa toàn bộ tệp/bản tin (ví dụ 64 KB hay 1 MB), DSAd chỉ giữ đúng **1 lát dữ liệu tối đa 64 byte** tại mỗi thời điểm (`payload_buf[64]` trên stack Tx và `frame.payload[64]` trên stack Rx; tổng với `raw_buf[68]` chỉ là 132 byte trên stack).

- **Bất biến bắt buộc của Streaming:** Mọi lời gọi `fill_payload_cb(offset, dst, len, user_ctx)` ở Tx và `on_payload_cb(offset, src, len, user_ctx)` ở Rx đều định vị dữ liệu bằng **độ lệch byte tuyệt đối `offset` (`0 .. total_bytes - 1`)**, tuyệt đối **không** dựa vào biến đếm gói (`pkt_idx`).
- **Lý do:** Trong cùng một phiên, kích thước gói `max_payload(r_old)` thay đổi động giữa **`16 B` (`RATE 0..5`)**, **`32 B` (`RATE 6..8`)**, và **`64 B` (`RATE 9..11`)** — và có thể tụt đột ngột từ `64 B` về `16 B` khi phục hồi `RATE 0`!

### 4.2. Bốn trạng thái hoạt động của bộ cắt lát (Slicer State Machine)

| Kịch bản | Trạng thái biến (`have_slice`, `offset`, `last_len`, `tx_seq`) | Hành vi của `tx_run_session()` |
| :--- | :--- | :--- |
| **1. Cắt lát mới bình thường** | `have_slice == false` | Tính `rem = total_bytes - offset`, `last_len = min(rem, max_payload(r_old))`. Gọi `tx_fill_chunk()` nạp `last_len` byte vào `payload_buf`, đặt `have_slice = true`. |
| **2. Retry trên cùng tốc độ `r_old`** | `have_slice == true`, `retry_cnt > 0` | **KHÔNG** gọi lại `fill_payload_cb()`; đóng gói và phát lại y nguyên `payload_buf[0..last_len-1]` với `RETRY = 1, RATE_ID = r_old`. |
| **3. Nhận `ACK` hợp lệ** | `aerr == DS_OK` | Cộng dồn `stats.global_crc32` cho `payload_buf[0..last_len-1]`, tiến `offset += last_len`, đảo `tx_seq ^= 1`, đặt `have_slice = false, last_len = 0, retry_cnt = 0`. |
| **4. Phục hồi `RATE 0` (`C1` Re-slice)** | `is_recovery == true && have_slice == true` | Kiểm tra `sync_ack.ack_seq` (chính là `expected_seq` của Rx):<br>• **`ack_seq != tx_seq`**: Lát cũ (dù 32/64 B) thực chất đã được Rx nhận OK (chỉ mất ACK) → cập nhật `global_crc32`, commit `offset += last_len`, đảo `tx_seq ^= 1`, xóa `have_slice = false` → bước sau cắt lát mới `16 B` từ `offset` mới.<br>• **`ack_seq == tx_seq`**: Rx chưa nhận được lát cũ → giữ nguyên `offset` và `tx_seq`, đặt `have_slice = false` để **hủy lát 32/64 B cũ** và gọi lại `fill_payload_cb(offset, payload_buf, 16, ctx)` cắt đúng `16 B` đầu cho `RATE 0`. |

```text
Ví dụ C1 Re-slice khi đang truyền 64 B ở RATE 9 (offset = 1024, tx_seq = 0) thì bị rút dây:
  - Trường hợp A (Rx đã nhận 64 B [1024..1087], expected_seq của Rx đã là 1):
      CTRL_ACK trả ack_seq = 1 (!= tx_seq = 0)
      ──► Tx commit offset = 1024 + 64 = 1088, tx_seq = 1
      ──► Lát tiếp theo ở RATE 0: fill_payload_cb(offset=1088, len=16)  [1088..1103]
  - Trường hợp B (Rx chưa nhận 64 B [1024..1087], expected_seq của Rx vẫn là 0):
      CTRL_ACK trả ack_seq = 0 (== tx_seq = 0)
      ──► Tx hủy lát 64 B cũ, giữ offset = 1024, tx_seq = 0
      ──► Lát tiếp theo ở RATE 0: fill_payload_cb(offset=1024, len=16)  [1024..1039]
  Kết quả cả 2 trường hợp: 0 byte mất, 0 byte lặp, global_crc32 khớp 100%!
```

### 4.3. Streaming phía nhận (`ds_rx.c`) & đảm bảo Exactly-Once
- Rx giữ `current_offset` (bắt đầu từ `0` khi nhận `CTRL_SYNC` phiên mới) và `expected_seq` (`0`).
- Mỗi khi giải mã xong khung `DATA`/`DATA_EOF` hợp lệ:
  - Nếu `frame->seq == expected_seq` (`!is_dup`): gọi `on_payload_cb(current_offset, frame->payload, frame->len, user_ctx)` **đúng 1 lần**, cập nhật `global_crc32`, tăng `current_offset += frame->len`, đảo `expected_seq ^= 1`.
  - Nếu `frame->seq != expected_seq` (`is_dup`): **tuyệt đối không** gọi lại `on_payload_cb` và **không** cộng lại `global_crc32`; chỉ tăng `frames_dup++` và phát lại `ACK(dup_flag = 1)`.
- Nhờ cộng dồn `global_crc32` từng lát ngay khi nhận, Rx xác minh toàn vẹn cả luồng hàng megabyte mà **không cần lưu toàn bộ dữ liệu vào RAM**.

### 4.4. Lưu ý khi nối Streaming với nguồn dữ liệu thực tế (File / Flash / Sensor)
- **Nguồn đọc ngẫu nhiên được (`buffer`, `PSRAM`, `mmap`):** chỉ cần `memcpy(dst, base + offset, len)` — hỗ trợ sẵn `C1` re-slice mà không cần xử lý thêm.
- **Nguồn file / Flash (`FILE*`, `esp_partition_read`):** gọi `fseek(f, offset, SEEK_SET)` trước khi `fread` (hoặc lưu `last_pos` và chỉ `fseek` khi `offset != last_pos` trong trường hợp re-slice), lưu ý đặt `fill_payload_cb` chạy đủ nhanh.
- **Nguồn cảm biến / hàng đợi FIFO không seek lùi được:** nên gom vào 1 buffer trung gian kích thước 1 phiên (ví dụ 256 B – 4 KB) rồi truyền qua `ds_tx_send_buf()`, vì `C1` re-slice yêu cầu có thể đọc lại tối đa `64 B` gần nhất kể từ `offset`.

---

## 5. Cẩm nang bảo trì, cập nhật & mở rộng mã nguồn

### 5.1. Bản đồ chỉnh sửa nhanh ("Muốn thay đổi X → Sửa ở đâu?")

| Nhu cầu chỉnh sửa / nâng cấp | File cần sửa | Bất biến & kiểm tra bắt buộc sau khi sửa |
| :--- | :--- | :--- |
| Tinh chỉnh bậc tốc độ (`hold_ns`, `vote_n`, `drive_low`, `max_payload`) | `src/ds_config.c` | Bắt buộc chạy `ds_config_verify_invariants()` ở `240 / 160 / 80 MHz` (`ST-03`) phải trả `true`. |
| Thay đổi timeout / guard / retry | `src/ds_config_priv.h` | Đảm bảo 6 bất biến định thời trong `ds_config_verify_invariants()` không bị phá vỡ. |
| Đổi ngưỡng thích nghi tốc độ (`TH_UP`, `TH_DOWN`, `K_UP`, `COOLDOWN`) | `src/ds_adapt.h`, `src/ds_adapt.c` | Chạy lại `UT-03` kiểm tra hysteresis, cooldown và trial-cancel; đặc biệt lưu ý `N = 3` ở `RATE 11`. |
| Thay đổi cấu trúc khung hoặc thêm lệnh `DS_CTRL_*` mới | `src/ds_frame.h`, `src/ds_frame.c`, `src/ds_tx.c`, `src/ds_rx.c` | Giữ `HDR0[6:0] <= 127`, `HDR1[4] == 0`, cập nhật `UT-02` và kiểm tra gói mới nằm gọn trong `T_data_max` / `EOF_LINGER`. |
| Thêm hàm tiện ích vào API đơn giản `Wire.h` | `include/ds_proto.h`, `src/ds_proto.c` | Giữ bất biến chỉ 1 handle `tx` hoặc `rx` khác `NULL`; không thêm biến toàn cục; cập nhật cả wrapper C++ `DSWire`. |
| Port sang chip mới (STM32, RP2040, nRF52, ...) | Tạo `src/hal/ds_hal_<mcu>.c` (theo `src/hal/ds_hal.h`) | Đảm bảo `_Static_assert(sizeof(priv) <= 64)`, `ds_hal_read_pair()` nguyên tử 1 lệnh, `ds_hal_crc32_le(0, "123456789", 9) == 0xCBF43926`, và `ds_hal_port_deinit()` luôn trả chân về `INPUT + PULL-UP`. |

### 5.2. Bảy quy tắc vàng tuyệt đối không được phá vỡ khi update mã nguồn

1. **Không bao giờ thêm header phần cứng / FreeRTOS / ESP-IDF vào `include/*.h` hoặc `src/ds_*.{h,c}`** — mọi phụ thuộc SDK chỉ được phép nằm trong `src/hal/`.
2. **Không bao giờ dùng `printf`, `ESP_LOG*` hay `malloc`/`free` trên hot-path** (`ds_phy`, vòng lặp `tx_run_session`, `ds_rx_receive_session`, `ds_crc`, `ds_frame`, `ds_adapt`, `ds_diag_log`).
3. **Không bao giờ dùng read-modify-write trên thanh ghi GPIO** (như `GPIO.out |= ...`) — bắt buộc dùng thanh ghi atomic `W1TS`/`W1TC` hoặc `GPOS`/`GPOC`.
4. **Mọi hàm chạm vào bus hoặc critical section phải có duy nhất 1 điểm thoát `goto cleanup:`** luôn nhả bus về `INPUT + PULL-UP` và thoát critical section.
5. **Không cộng dồn mốc phát ở Tx (`A1`)** — luôn tính `t_next = ds_hal_get_cycles() + hold_cycles` sau mỗi lần ghi cạnh; **không** khóa ngắt ở Tx (`B4`).
6. **Không sửa `stats.t_end_us`** khi nhận bản sao `DATA_EOF` trùng (`last_session_done == 1`), và **không đổi tốc độ** trên gói `DATA_EOF`.
7. **Không tạo biến toàn cục dùng chung giữa Tx và Rx** để bảo toàn khả năng chạy song song 2 nhân không cần mutex.

### 5.3. Checklist kiểm chứng trước khi commit bản cập nhật thư viện
- [ ] Biên dịch sạch **0 lỗi, 0 warning** với `-Wall -Wextra -Werror` cho cả `esp32` (WROOM-32), `esp32c3` và `esp8266`.
- [ ] Chạy Stage 0 (`ST-03`, `UT-01..06`, `MK-01..06`) đạt `13/13 PASS`.
- [ ] Nếu thay đổi `components/ds_proto/`, chạy lại `tools/esp8266_partner/sync_ds_proto.ps1` và đồng bộ `ds_proto_release/` (nhánh `release`).
