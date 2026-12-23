# Kế hoạch Kiểm thử & Hành vi Kỳ vọng — Giao thức DSAd (`test_plan.md`)

Tài liệu đặc tả **chiến lược kiểm thử toàn diện 7 tầng** (`ST → UT → MK → HW → AD → RC → BM/PT`) và **hành vi kỳ vọng định lượng (Expected Behavior & Pass/Fail Criteria)** cho thư viện **`components/ds_proto/`** và firmware **`main/`** trên **ESP32-WROOM-32**.

Tài liệu liên quan:
- Yêu cầu bài toán: [yêu cầu.md](file:///c:/workspace/project_tf_protocol/yêu%20cầu.md)
- Thiết kế giao thức: [protocol_design.md](file:///c:/workspace/project_tf_protocol/docs/protocol_design.md)
- Đặc tả module & API: [protocol_spec_modules.md](file:///c:/workspace/project_tf_protocol/docs/protocol_spec_modules.md)
- Quy chuẩn lập trình & kiến trúc thư viện: [coding_rule.md](file:///c:/workspace/project_tf_protocol/docs/coding_rule.md)
- Đặc tả phục hồi lỗi: [recovery_spec.md](file:///c:/workspace/project_tf_protocol/docs/recovery_spec.md)
- An toàn phần cứng: [safety_rule.md](file:///c:/workspace/project_tf_protocol/docs/safety_rule.md)
- Cơ chế đo lường: [co_che_do_luong.md](file:///c:/workspace/project_tf_protocol/docs/co_che_do_luong.md)

---

## 1. Ma trận truy vết yêu cầu (Requirements Traceability)

| Yêu cầu từ [yêu cầu.md](file:///c:/workspace/project_tf_protocol/yêu%20cầu.md) / Tài liệu | Nhóm Test Case kiểm chứng |
| :--- | :--- |
| Dùng 01 ESP32-WROOM-32, ESP-IDF, 2 task trên 2 nhân, ≤ 2 dây, không UART/SPI/I2C/I2S, không linh kiện ngoài | `ST-02`, `HW-01`, `HW-04` |
| Dữ liệu nhị phân bất kỳ — đúng nội dung, kích thước, thứ tự (`App Loss = 0%`) | `UT-01`, `UT-02`, `UT-04`, `AD-01`, `AD-02` |
| High Throughput / Goodput tối ưu & báo cáo theo độ dài dây | `HW-03`, `AD-04`, `BM-01` |
| Tự thích nghi theo độ dài dây không cần người dùng can thiệp | `UT-03`, `MK-04`, `MK-06`, `AD-03` |
| Phát hiện lỗi, timeout, phục hồi khi kết nối lại | `MK-02`, `MK-03`, `MK-05`, `RC-01 .. RC-10` |
| Kiến trúc thư viện chuẩn driver, không rò rỉ phần cứng, đa nền tảng ESP | `ST-01`, `ST-02`, `UT-05`, `PT-01`, `PT-02` |
| An toàn điện học (0 Bus Contention, 0 kẹt `OUTPUT`, 0 WDT reset) | `ST-03`, `MK-01`, `HW-01`, `HW-04`, `RC-04` |

---

## 2. Tầng 0 — Kiểm tra tĩnh & Kiến trúc thư viện (`ST-01 .. ST-03`)

| ID | Mục tiêu / Thiết lập | Hành vi kỳ vọng (Expected Behavior) | Tiêu chí Pass |
| :--- | :--- | :--- | :--- |
| **`ST-01`** | Đối chiếu đồng bộ giữa toàn bộ tài liệu trong `docs/` | Không còn tên hàm/struct/constant cũ mâu thuẫn (`phy_frame_id`, `CTRL_HELLO`, `CTRL_RESYNC`, `whole_frame_crit`, `rx_bench_stats_t`, `ds_link_tx`, `DS_TX_PIN_D` trong thư viện) | 0 mâu thuẫn chưa giải thích |
| **`ST-02`** | Code Review Gate theo [coding_rule.md](file:///c:/workspace/project_tf_protocol/docs/coding_rule.md) | Compile `-Wall -Wextra -Werror=implicit-function-declaration -Werror=return-type`; quét `#include` ngoài `src/hal/`; quét `xTaskCreate`, `malloc`, `ESP_LOG`, `printf` trong `components/ds_proto/` | 0 warning; 0 vi phạm ranh giới thư viện; 0 `malloc` trong hot-path |
| **`ST-03`** | Gọi `ds_config_verify_invariants()` cho `RATE_ID = 0..11` | Tự động kiểm tra cả 5 bất đẳng thức an toàn timing (kể cả `CTRL_STATS` gọn trong `RX_EOF_LINGER = 10 ms` và `hold_us(0) < 80 µs < 150 µs`) | Trả `true`, 0 assert fail |

---

## 3. Tầng 1 — Unit Test Thuần Logic cho IP (`UT-01 .. UT-06`, không cần dây)

| ID | Module & Kịch bản đầu vào | Hành vi kỳ vọng (Expected Behavior) | Tiêu chí Pass |
| :--- | :--- | :--- | :--- |
| **`UT-01`** | `ds_crc`: chạy `"123456789"` (9 B) trên `CRC-16`, `CRC-8`, `CRC-32` (cả ROM lẫn C fallback); đảo 1/2/3 bit và burst ≤ 8b/16b | Khớp check vectors chuẩn; mọi lỗi bit tiêm vào đều làm đổi giá trị CRC | `0x29B1`, `0xDF`, `0xCBF43926`; 100% phát hiện lỗi |
| **`UT-02`** | `ds_frame`: round-trip `pack → unpack` với `LEN = 0, 1, 15, 16, 32, 64`; kiểm tra `LEN > max_payload(rate_id)`; `ds_frame_calc_ch_quality()` với `glitch_count = 0, 1, 2, 5` | Payload ra giống hệt vào; chặn ngay `LEN` vượt bậc tốc độ (`DS_ERR_BAD_LEN`); `C4`: `glitch=0/1 → GLITCH_WARN=0`, `glitch>=2 → GLITCH_WARN=1`; đảo 1 bit bất kỳ → `DS_ERR_BAD_CRC` | 100% pass mọi biên `LEN` và trường bit |
| **`UT-03`** | `ds_adapt`: kịch bản liên tiếp `ERR=0%`, `ERR=8%`, `GLITCH_WARN=1`, `ERR=20%`, timeout khi `was_switch=1`, timeout khi `was_switch=0`, `fixed_mode=1` | Leo `+1` sau `K_up=2` gói `< 3%`; giữ nguyên ở `3%..15%` hoặc khi `GLITCH_WARN=1`; hạ `-1` ngay ở `> 15%` hoặc timeout ở `R_old` + bật `cooldown=12`; hủy `R_new` khi fail switch; không đổi khi `fixed_mode=1` | Khớp từng bước 100% |
| **`UT-04`** | `bench_pattern`: sinh dữ liệu theo byte `offset` (`PRBS`, `ALL_00`, `ALL_FF`, `AA_55`) | 1 lần sinh `64 B` tại `offset = 100` trùng khớp tuyệt đối với 4 lần sinh `16 B` tại `offset = 100, 116, 132, 148` | `memcmp == 0` cho cả 4 mẫu |
| **`UT-05`** | `ds_hal_validate_pins()`: truyền chân cấm (`0, 1, 2, 3, 5, 6..12, 15, 34..39` trên ESP32; trùng nhau; âm) và chân sạch (`18,19`, `25,26`) | Từ chối toàn bộ chân không an toàn với `DS_ERR_UNSAFE_PIN`; chấp nhận cặp chân sạch | 100% phân loại đúng |
| **`UT-06`** | `ds_diag`: reset, ghi `300` event vào ring buffer `256` mục | Không tràn bộ nhớ; số phần tử giữ lại đúng `256`, thứ tự từ event thứ `44..299` | 0 ghi ngoài biên; đúng FIFO vòng |

---

## 4. Tầng 2 — IP Simulation trên Mock HAL (`MK-01 .. MK-06`, không cần bo mạch)

Chạy `ds_tx` + `ds_rx` nối qua `ds_hal_mock.c` (mô phỏng 2 dây `D, S` trong RAM, cho phép tiêm trễ ngắt, gai nhiễu, xuyên âm, mất gói).

| ID | Kịch bản mô phỏng | Hành vi kỳ vọng (Expected Behavior) | Tiêu chí Pass |
| :--- | :--- | :--- | :--- |
| **`MK-01`** | Truyền 100 gói bình thường qua Mock Bus có bộ giám sát điện học | Mọi bit thân khung chỉ đổi đúng 1 dây; mọi lần `acquire_tx` ghi `(1,1)` trước `enable`; không bao giờ `tx_drive && rx_drive` cùng lúc; sau mỗi `STOP` và khi thoát lỗi đều về `INPUT` | 0 glitch init, 0 contention, 0 stuck-output, 0 vi phạm DS |
| **`MK-02`** (`A1`) | Tiêm trễ ngắt `30 µs` vào giữa 1 bit phía Tx ở `RATE 6` (`T_hold = 2.5 µs`) | Bit bị trễ kéo dài `~32.5 µs` (< `T_bit_timeout = 200 µs`), **các bit kế tiếp vẫn giữ đủ `2.5 µs`** (không phát dồn/co bit); Rx thu đúng 100% | `min_tx_bit_cycles >= hold_cycles`; `CRC-16` Pass |
| **`MK-03`** (`A2`) | Khi Rx ở `RX_WAIT_DATA` (`RATE 8`), bơm xung `Wake (0,0)` kéo dài `150 µs` rồi `CTRL_SYNC` ở `RATE 0` | `ds_phy_recv_raw()` trả **`DS_ERR_WAKE_DETECTED`** (không tăng `err_ds_violation`); Rx hạ về `RATE 0` vào `RX_WAIT_SYNC` và phản hồi `CTRL_ACK` | `err_ds_violation == 0`; bắt tay lại thành công |
| **`MK-04`** (`A3`) | Tiêm 10 mẫu sai trên dây đang đổi vs 10 mẫu sai trên dây đứng yên (xuyên âm) với `N = 9` | `right_samples` **chỉ** tính trên dây vừa đổi; `wrong_samples` tính cả dây đổi lẫn mẫu sai tĩnh trên dây đứng yên | Khớp công thức chính xác từng đơn vị mẫu |
| **`MK-05`** (`B1+A4`) | Gửi `CTRL_SYNC`: (a) `sid` mới, (b) cùng `sid` đang chạy, (c) cùng `sid` đã xong | (a) reset stats, `CTRL_ACK(0, dup=0)`; (b) giữ stats, `CTRL_ACK(expected_seq, dup=1)`; (c) trả **`ATYPE = DS_ATYPE_DONE`** | Đúng cả 3 nhánh phản hồi |
| **`MK-06`** (`C1`) | Tx gửi `64 B` ở `RATE 9`; Rx nhận OK nhưng **Mock xóa `ACK` + cắt dây `60 ms`** | Cả hai về `RATE 0`; Tx gửi `CTRL_SYNC`, Rx trả `expected_seq != tx_seq`; Tx commit `offset += 64`, đảo `seq`, cắt gói tiếp theo **`16 B`** ở `RATE 0` | 0 byte mất, 0 byte lặp, `global_crc32` khớp 100% |

---

## 5. Tầng 3 — Hardware Bring-up & Calibration trên ESP32-WROOM-32 (`HW-01 .. HW-05`, dây 10 cm)

| ID | Setup & Thao tác | Hành vi kỳ vọng (Expected Behavior) | Tiêu chí Pass |
| :--- | :--- | :--- | :--- |
| **`HW-01`** | Nối dây `10 cm`: `GPIO 18 ↔ 25` (`D`), `19 ↔ 26` (`S`), `DRIVE_CAP_0` | Lúc nghỉ đọc cả 4 chân `(1,1)`. Kéo `TX_D=0` chỉ `RX_D=0` (`RX_S=1`); kéo `TX_S=0` chỉ `RX_S=0` (`RX_D=1`) | Thông mạch đúng chiều, 0 chập, 0 Brownout |
| **`HW-02`** | Kiểm tra `Wake` thật & nhiễu: (a) im lặng 10 s, (b) xung `20 µs`, (c) xung `150 µs` không kèm `CTRL_SYNC`, (d) `Wake` + `CTRL_SYNC` chuẩn | (a) 0 false wake; (b) bị chặn ở debounce `80 µs`; (c) tự hủy sau `100 ms` ghi trace `FALSE_WAKE` về `RX_IDLE`; (d) vào `RX_WAIT_DATA` và trả `CTRL_ACK` | Đúng cả 4 trường hợp |
| **`HW-03`** | **Fixed-Rate Sweep**: `fixed_mode = 1`, `PRBS`, `500–1000` gói/bậc từ **`RATE 0 → 11`** (dây `10 cm`) | Ghi nhận **`T_rx_proc`**, **`T_tx_proc`**, **`ERR_RATIO_PCT` TB/max**, **`glitch_count`**, **`Goodput`**. Kiểm chứng đặc biệt ngưỡng `ERR_RATIO_PCT` với `N=3` ở `RATE 11` và quyết định có áp dụng **`B3/C2/C3`** không | `T_rx_proc < 100 µs` (<< `400 µs`), `T_tx_proc < 100 µs` (<< `800 µs`); xác định rõ bậc tốc độ ổn định cao nhất trên `10 cm` |
| **`HW-04`** | Chạy `Tx Task` (Core 0) & `Rx Task` (Core 1) liên tục 60 s truyền + 30 s idle | Không reset WDT (TWDT/IWDT), không Brownout, không có dòng log UART nào xen giữa `t_wake .. t_end` | `esp_reset_reason() == POWERON`, 0 WDT warning |
| **`HW-05`** | Nhập lệnh CLI qua UART trên `main.c` (chọn `pattern`, `size`, `fixed/auto`, dump trace) | `main.c` phân tích input, gọi API thư viện đúng ranh giới và xuất báo cáo đầy đủ sau khi kết thúc phiên | Đổi tham số liên tục nhiều phiên không leak heap (`esp_get_free_heap_size()` không tụt) |

---

## 6. Tầng 4 — Full Adaptive & Toàn vẹn dữ liệu nhị phân (`AD-01 .. AD-04`)

| ID | Kịch bản | Hành vi kỳ vọng (Expected Behavior) | Tiêu chí Pass |
| :--- | :--- | :--- | :--- |
| **`AD-01`** | Bật auto-adapt, chạy **`256 KB`** cho mỗi mẫu: `PRBS`, `ALL_00`, `ALL_FF`, `AA_55` | Mọi mẫu đều có cạnh chuyển đều nhờ Data-Strobe; `ds_adapt` hoạt động ổn định trên cả `ALL_00`/`ALL_FF` | `App Loss = 0%`, `frames_payload_err = 0`, `global_crc32` Tx == Rx cho 4/4 mẫu |
| **`AD-02`** | Truyền kích thước biên & lẻ: **`1, 15, 16, 17, 31, 33, 63, 65, 1001, 262143 B`** | Xử lý đúng phần dư không chia hết `16/32/64`; gói cuối có `TYPE = DATA_EOF` và `RATE_ID = R_old` | `valid_unique_payload_bytes == total_bytes` và `global_crc32` khớp 10/10 |
| **`AD-03`** | Không sửa code, chạy lần lượt trên các độ dài dây (vd. `10 cm`, `1–2 m`, `5–10 m`, `15–30 m`) | Tự leo & hội tụ theo đặc tính dây (`rate_hist[]` tập trung ở vùng `9..11` cho `10 cm`, giảm dần khi dây dài hơn); không dao động lên–xuống liên tục (nhờ hysteresis + cooldown `12`) | `App Loss = 0%`, `global_crc32` khớp, `trial_reverts` thấp |
| **`AD-04`** | Kiểm tra bộ đo độc lập tại Rx & `CTRL_STATS` | `t_wake_us < t_data_start_us < t_end_us`; nhận `CTRL_STATS` trong `RX_EOF_LINGER (10 ms)` (`has_tx_stats == true`); công thức Goodput, `sync_miss`, `Raw PDR` khớp [co_che_do_luong.md](file:///c:/workspace/project_tf_protocol/docs/co_che_do_luong.md) | `sync_miss >= 0`, `Raw PDR ∈ [0, 1]`, số liệu tự nhất quán |

---

## 7. Tầng 5 — Fault Injection & Recovery (`RC-01 .. RC-10`, ánh xạ `T1..T10`)

| ID | Ánh xạ | Tiêm lỗi | Hành vi kỳ vọng & Trace Event | Thời gian / Kết quả Pass |
| :--- | :---: | :--- | :--- | :--- |
| **`RC-01`** | `T1` | Đảo 1 bit trong 1/50 gói `DATA` ở Tx | Rx bắt `DS_ERR_BAD_CRC`, im lặng + `IDLE_QUALIFY`; Tx timeout `500 µs` → retry `1700 µs` | `~1.7 ms`; `rx_crc_err > 0`, `global_crc32` khớp |
| **`RC-02`** | `T2` | Rx cố ý bỏ 1/50 gói `ACK` (cùng rate) | Tx timeout `500 µs` → retry `1700 µs`; Rx trả `ACK(DUP=1)`, không ghi trùng | `~1.7 ms`; `frames_dup > 0`, `frames_payload_err == 0`, `App Loss == 0%` |
| **`RC-03`** | `T3` | Khi `R_new != R_old`, Rx bỏ `ACK` ở `R_new` | Rx hết `800 µs` ghi `TRIAL_REVERT` về `R_old`; Tx chờ `2600 µs`, bật `cooldown=12`, retry ở `R_old` | `~2.6 ms`; không desync, 0 mất/0 lặp |
| **`RC-04`** | `T4` | Chèn trễ `450 µs` trước khi Rx gửi `ACK` ở 1 gói | Rx thấy `>= 400 µs` → hủy ACK, ghi `DEADLINE_MISS`; Tx retry sạch | `~1.7 ms`; 0 Brownout, 0 contention |
| **`RC-05`** | `T5` | Cố ý đổi đồng thời 2 dây trong 1 bit thân khung | Rx bắt `DS_ERR_DS_VIOLATION`, im lặng + `IDLE_QUALIFY`; Tx retry | `~1.7 ms`; `err_ds_violation > 0`, `App Loss == 0%` |
| **`RC-06`** | `T6` | Bỏ `ACK` cuối `DATA_EOF`: (a) 1 lần, (b) cả 4 lần | (a) Rx linger `10 ms` giữ nguyên `t_end_us`, trả `ACK(DUP=1)`; (b) Rx đã về `RX_IDLE`, khi Tx gửi `CTRL_SYNC` cùng `sid`, Rx trả **`DS_ATYPE_DONE`** | (a) `~1.7 ms`; (b) `~65 ms`; `t_end_us` không đổi, `TX_DONE` sạch |
| **`RC-07`** | `T7` | Rút & cắm lại dây `D` rồi dây `S` trong `< 1 s` | Rx bắt `DS_ERR_WIRE_OPEN_D`/`S`, fallback `RATE 0` (`50 ms`); Tx re-wake (`65 ms`) + `CTRL_SYNC` + re-slice `16 B` | `< 200 ms` sau cắm lại; 0 mất/0 lặp |
| **`RC-08`** | `T8` | Đổi nóng dây `10 cm` (`64 B`) → dây dài giữa phiên | Cả 2 rơi về `RATE 0`, `CTRL_SYNC` + re-slice `16 B`, leo lại tốc độ tối ưu của dây mới | `global_crc32` khớp; `rate_hist` chuyển sang rate thấp |
| **`RC-09`** | `T9` | Rút dây `> 3 s` | Rx chốt `DS_ERR_TIMEOUT_SESSION (INCOMPLETE)` ở `~2000 ms`; Tx trả `DS_ERR_LINK_LOST` ở `~3000 ms`; cắm lại chạy phiên mới OK | Không treo task; dump trace đầy đủ |
| **`RC-10`** | `T10` | Bơm xung `Wake` giả `20 µs` và `150 µs` không `CTRL_SYNC` | `20 µs` bị lọc ngay ở debounce; `150 µs` hủy sau `100 ms` về `RX_IDLE`, không tạo gói giả | `FALSE_WAKE` đúng 1 lần cho xung `150 µs` |

---

## 8. Tầng 6 — Thực nghiệm Báo cáo & Kiểm tra Đa nền tảng (`BM-01`, `PT-01 .. PT-02`)

### 8.1. `BM-01` — Thu thập số liệu thực nghiệm cho báo cáo
- Với mỗi độ dài dây (`10 cm`, `50 cm`, `1 m`, `2 m`, `5 m`, `10 m`, `20 m`), chạy **`N = 5` lần** (`256 KB`, `PRBS`, auto-adapt) và ghi lại **`Mean ± Std`**:

| Độ dài dây | `RATE_ID` hội tụ chính | Effective Goodput (kbps) | Steady-State Goodput (kbps) | Raw PDR (%) | Retransmit Rate (%) | App Loss (%) | CRC32 Match |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `10 cm` | *(điền sau đo)* | — | — | — | — | kỳ vọng `0%` | kỳ vọng `100%` |
| `50 cm` | — | — | — | — | — | `0%` | `100%` |
| `1 m` | — | — | — | — | — | `0%` | `100%` |
| `2 m` | — | — | — | — | — | `0%` | `100%` |
| `5 m` | — | — | — | — | — | `0%` | `100%` |
| `10 m` | — | — | — | — | — | `0%` | `100%` |
| `20 m` | — | — | — | — | — | `0%` | `100%` |

### 8.2. Kiểm tra Đa nền tảng (`PT-01 .. PT-02`)
- **`PT-01` (Portability Build)**: Biên dịch sạch thư viện `components/ds_proto/` cho `esp32`, `esp32s3`, `esp32c3` (và đối chiếu kiểm tra HAL `ds_hal_esp8266.c`: `ICACHE_RAM_ATTR`, no-op drive strength, chặn `GPIO 16`, giới hạn `max_supported_rate` theo `80/160 MHz`).
- **`PT-02` *(Tùy chọn)* (Two-Board Test)**: Nối 2 bo rời (chung `GND`) chạy `ds_tx` trên bo A và `ds_rx` trên bo B → `global_crc32` khớp 100%, chứng minh thư viện không phụ thuộc shared RAM hay cùng 1 chip.
