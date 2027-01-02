# Changelog

Mọi thay đổi đáng chú ý của **DSAd — Data Strobe Adaptive Transfer protocol** được ghi lại tại tệp này.
Dự án tuân theo quy ước [Keep a Changelog](https://keepachangelog.com/en/1.1.0/) và đánh số phiên bản theo [Semantic Versioning](https://semver.org/).

## [1.3.0] - 2027-01-02

### Tối ưu thông lượng (`max_payload` tối đa theo từng bậc tốc độ)
- **Mở rộng `DS_MAX_PAYLOAD_LEN` từ `64 B` → `127 B`** (tối đa 7-bit `HDR0.LEN`, `DS_MAX_DATA_BYTES = 131 B`) trong `components/ds_proto/include/ds_types.h`.
- **Tối ưu `max_payload` cho từng bậc `R0..R13` trong `components/ds_proto/src/ds_config.c`** (đều đơn điệu không giảm và thỏa mãn chặt toàn bộ 6 bất biến thời gian, gồm `T_data_max < 8.30 ms` cho `EOF_LINGER`):
  - `R0` (`40 µs`): `16 B → 20 B` (`T_data_max = 7.76 ms`)
  - `R1` (`20 µs`): `16 B → 44 B` (`T_data_max = 7.72 ms`)
  - `R2` (`12.5 µs`): `16 B → 76 B` (`T_data_max = 8.03 ms`)
  - `R3` (`8.0 µs`): `16 B → 120 B` (`T_data_max = 7.96 ms`)
  - `R4..R13` (`5.0 µs .. 0.40 µs`): `16/32/64 B → 127 B` (`T_data_max = 5.25 ms .. 0.42 ms`)
- Đồng bộ `RATE_MAX_PAYLOAD[DS_RATE_COUNT]` trong các ví dụ (`devkit_dual_core`, `c3_rx`, `rx_esp8266.ino`), cập nhật kiểm thử biên `UT-02` trong `main/ds_tests.c`, và đồng bộ bản sao ESP8266.

### Sửa lỗi & Đồng bộ mã nguồn (từ kiểm toán `v1.2.1`)
- **`ds_tx.c` (sửa lỗi thiếu `CRC-32` khi hồi phục `DS_ATYPE_DONE`):** trong `tx_run_session()`, khi phục hồi về `RATE 0` nhận `DS_ATYPE_DONE` (Rx đã nhận `DATA_EOF` cuối nhưng mất toàn bộ ACK), Tx cập nhật `stats.global_crc32` và `offset` cho lát cuối đang chờ (`is_recovery && have_slice`) trước khi chuyển sang `TX_STATE_DONE`.
- **`ds_config.c`:** thay hệ số viết cứng `4U` bằng `(1U + DS_MAX_RETRIES)` trong bất biến 4 của `ds_config_verify_invariants()`; gắn `DS_IRAM_ATTR` cho `ds_config_idle_rearm_us()` và `ds_ceil_us_from_ns()`.
- **`ds_rx.c`:** ghi nhận nhất quán sự kiện `DS_EV_RX_DONE` cả khi `RX_STATE_EOF_LINGER` thoát bằng `DS_ERR_TIMEOUT_SOF`.
- **`ds_phy.c` & `ds_crc.c`:** gắn `DS_IRAM_ATTR` cho `phy_wait_idle_release()` và `ds_crc_init()` để tránh gọi hàm Flash từ ngữ cảnh IRAM.
- **Đồng bộ manifest & docstring/comment:** cập nhật `components/ds_proto/idf_component.yml` trên nhánh `main` lên `"1.3.0"`; sửa docstring chính xác cho `DS_ATYPE_DONE`/`DS_ATYPE_CTRL_ACK` (`ds_frame.h`), `DS_EV_RX_FALSE_WAKE` (`ds_diag.h`), `ds_hal_validate_pins()` (`ds_hal.h`), và các comment cũ trong ví dụ (`c3_tx`, `c3_rx`, `devkit_dual_core`, `tx_esp32c3`).
- **Kết quả đo chuẩn `1 m`:** bổ sung thư mục `results/` (`benchmark_1m_summary.md`, `benchmark_1m_raw.csv`, `benchmark_1m_raw.json` — 140/140 lượt `CRC-32 MATCH`, `AppLoss = 0.00%`).

## [1.2.1] - 2026-12-29

### Đã thêm & Điều chỉnh (`components/ds_proto/`)
- **Mở rộng dải tốc độ lên 14 bậc (`DS_RATE_COUNT = 14U`, `R0..R13`; còn trống 2 slot `R14..R15` trong 4-bit `RATE_ID`)**:
  - **`RATE 12`**: `T_hold = 0.50 µs` (`500 ns`, `~2.00 Mbps` thô), `hold_cycles = 120` @240 MHz, `win_start = 24` (`20%`), `vote_n = 1`, `drive_low = 0` (20 mA), `max_payload = 64 B`.
  - **`RATE 13`**: `T_hold = 0.40 µs` (`400 ns`, `~2.50 Mbps` thô), `hold_cycles = 96` @240 MHz, `win_start = 19` (`20%`), `vote_n = 1`, `drive_low = 0` (20 mA), `max_payload = 64 B`.
- Cập nhật đồng bộ comments, header (`ds_types.h`, `ds_config.c`, `ds_config_priv.h`, `ds_frame.h`, `ds_phy.c`, `ds_tx.c`, `ds_diag.h`, `ds_rx.h`, `ds_proto.h`) và gỡ ghi chú cũ về kẹp cứng HAL trong `ds_tx.h`.

### Ví dụ & Tài liệu
- Đồng bộ bảng hiển thị tốc độ (`RATE_RAW_KBPS`, `RATE_THOLD_X100_US`, `RATE_MAX_PAYLOAD`), warmup mặc định `14` gói (`224 B`), và CLI `/rate <0..13>`, `/fixed <0..13>` trên `examples/esp32_devkit_c3_dual/` và `examples/terminal_chat_c3_8266/`.
- Đồng bộ bản sao ESP8266 (`rx_esp8266/src`, `tools/esp8266_partner/src`), `README.md`, và tái tạo `docs/API_LEVEL1_GUIDE.{md,pdf}` cho `R0..R13`.

### Kết quả kiểm chứng thực tế (`ESP32-C3 TX → ESP32 DevKit v1 RX`)
- **`FIXED R12` (`500 ns`, `/bench 16384`)**: **`eff = 1,145.30 kbps` / `steady = 1,276.11 kbps`**, **`116.06 ms`**, **`100.00%` Raw PDR**, **`0` retry / `0` lỗi / `0` glitch / `0` fallback**, `CRC-32` khớp (`0x638BC433`).
- **`FIXED R12` (`500 ns`, `/bench 4096`)**: `eff = 884.39 kbps` / `steady = 1,269.90 kbps`, `39.15 ms`, **`100.00%` Raw PDR**, `0` lỗi, `CRC-32` khớp (`0x6148AB77`).
- **`ADAPTIVE R13` (`/bench 16384`)**: leo mượt lên **`dom = R12` (`236 f`)** (`R11:15 R12:236`), `eff = 778.22 kbps` / `steady = 837.03 kbps`, `170.80 ms`, `RawPDR = 97.85%`, **`AppLoss = 0.00%`**, `CRC-32` khớp (`0x638BC433`).
- **`FIXED R13` (`400 ns`, `/bench 4096`)**: vượt trần polling APB nên hoàn tác về `R0` (`revert = 152`, `AppLoss = 0.00%`, `CRC-32` khớp).
- Biên dịch sạch `0` lỗi, `0` warning trên cả 4 target (`devkit_dual_core`, `c3_tx`, `c3_rx`, `tf_protocol`).

## [1.2.0] - 2026-12-29

### Đã tối ưu & cải tiến (`components/ds_proto/`)
- **Tối ưu lớp PHY & IRAM fast-path (`ds_phy.c`, `ds_config.c`, `ds_frame.c`, `ds_hal*.{h,c}`)**:
  - Lưu đệm con trỏ thanh ghi (`reg_in`, `reg_w1ts`, `reg_w1tc`, `cpu_mhz`) trong `ds_hal_port_t` và bổ sung `ds_hal_fast_cycles()` inline; `ds_phy_send_raw()` chỉ ghi đúng 1 dây đổi mỗi bit với sàn SOF `>= 3 µs`.
  - Tách 3 bộ giải mã RX tách biệt: `phy_recv_fast_1pt()` (lấy mẫu đơn 1 điểm bằng bitmask tại `20%` + trễ APB cho `R8..R11`), `phy_recv_fast_vote()` (bỏ phiếu đa số `N = 9/7/5` trong `[15%..55%]` cho `R0..R7`), và `phy_recv_mock()` (HAL giả lập).
  - Đưa toàn bộ hot-path framing/config (`ds_frame_pack/unpack_data/ack`, `ds_frame_calc_ch_quality`, `ds_frame_expected_len_cb`, `ds_config_get_rate`, `ds_config_max_payload`) vào `DS_IRAM_ATTR` để loại bỏ cache miss Flash.
- **Tối ưu thích nghi kênh truyền & chống hiệu ứng tụt răng cưa (`ds_rx.c`, `ds_tx.c`, `ds_adapt.{h,c}`)**:
  - Rx chỉ chốt tăng tốc TRIAL (`r_trial > r_old`) khi khung thăm dò đầu tiên hợp lệ (`err == DS_OK`); nếu lỗi PHY/CRC thì Auto-Revert ngay về `r_old` (`trial_reverts++`).
  - Tx bổ sung `trial_active` / `trial_prev_rate` khóa tốc độ & kích thước payload ở khung thăm dò đầu sau tăng tốc; khi lỗi ACK lập tức lùi về `trial_prev_rate` để retry (`2600 µs`) thay vì đốt 4 lượt rồi fallback `65 ms` về `RATE 0`.
  - Bổ sung backoff mũ (`fail_rate`, `fail_streak`) nhân đôi `cooldown_cnt` (`12 → 24 → 48 → 96 → 192`, trần `DS_ADAPT_MAX_COOLDOWN = 200`) khi thử tăng tốc thất bại lặp lại cùng mức.
- **Mở toàn dải `R0..R11` & rút gọn mã nguồn**:
  - Gỡ bỏ `ds_hal_max_supported_rate()` và `ds_hal_mock_set_max_rate()` khỏi HAL/TX/RX (cùng trần cứng `R9` trên `c3_tx`), cho phép mọi nền tảng chạy toàn dải `R0..R11` ở cả `ADAPTIVE` và `FIXED`.
  - Rút gọn `ds_phy.c` (`phy_wait_sof_and_edge_fast`, `phy_wait_stop_fast`, `phy_diagnose_timeout_mask`), `ds_diag.c` (`diag_ring_start`, bảng tra tên chỉ định tĩnh), và `ds_tx.c` (`tx_apply_rate_cfg`).

### Ví dụ, công cụ & tài liệu
- Thêm bộ 3 firmware mẫu `examples/esp32_devkit_c3_dual/` (`devkit_dual_core`, `c3_tx`, `c3_rx`), hỗ trợ gói `DSCH` tới `16 KB`, `/bench`, và toàn dải `R0..R11`.
- Công cụ mở Serial Monitor trên Windows (`tools/serial_monitor_app/`) đã có sẵn trên nhánh `main` từ commit `601f048`.
- Đồng bộ `README.md`, comments mã nguồn, và tái tạo `docs/API_LEVEL1_GUIDE.{md,pdf}` (gỡ tham chiếu `ds_hal_max_supported_rate()`).

### Kết quả kiểm chứng thực tế (`ESP32-C3 TX → ESP32 DevKit v1 RX`, `16 KB`)
- **`ADAPTIVE R11`**: leo mượt `R0:3 → R1:2 → ... → R10:2 → R11:250`, **`eff = 787.02 kbps` / `steady = 847.43 kbps`**, `168.57 ms`, **`100.00%` Raw PDR**, `0` retry, `0` lỗi, `0` fallback, `CRC-32` khớp (`0x6C9720DE`).
- **`FIXED R11`**: **`eff = 977.8–1008.6 kbps` / `steady = 1071.9–1108.9 kbps`**, `131.5–135.7 ms`, `AppLoss = 0.00%`, `CRC-32` khớp.
- Biên dịch sạch `0` lỗi, `0` warning trên cả 4 target (`devkit_dual_core`, `c3_tx`, `c3_rx` trên `esp32c3`, và project gốc `tf_protocol`).

## [1.1.0] - 2026-12-26

### Đã gỡ bỏ / Thay đổi (`components/ds_proto/`)
- **Gỡ lớp class phủ C++ `DSWire`** khỏi `components/ds_proto/include/ds_proto.h` (cùng chú thích liên quan trong `examples/basic_usage/main.c` và `library.properties`).
- API Mức 1 hiện thống nhất sử dụng duy nhất kiểu `ds_link_t` và bộ 9 hàm `ds_*` cho cả **C, C++ và Arduino** thông qua `extern "C"`.

### Tài liệu & Đóng gói
- Bổ sung tài liệu hướng dẫn & tham chiếu API Mức 1 (`docs/API_LEVEL1_GUIDE.md` và `docs/API_LEVEL1_GUIDE.pdf`), gồm cách khai báo object `ds_link_t`, bảng đầy đủ mọi kiểu trả về (`ds_err_t`, `ds_tx_stats_t`, `ds_rx_stats_t`, `int`, `void`) kèm vị trí dòng trong mã nguồn gốc và 6 use case thực tế.
- Ignore các tệp tài liệu nội bộ trong `docs/` và `docs_pdf/` trên repo (và tinh gọn gói phát hành `release`), chỉ giữ lại `docs/API_LEVEL1_GUIDE.{md,pdf}` và `docs/assets/*.svg`.

## [1.0.1] - 2026-12-26

### Đã sửa & Siết chặt bất biến giao thức (`components/ds_proto/`)
- **Timeout không tiến triển bên phát (`src/ds_tx.c`)**:
  - Bổ sung mốc tiến triển `t_last_progress_us` trong `tx_run_session()` và truyền chung `abort_deadline_us = t_last_progress_us + 3000 ms` vào `tx_do_wake_sync()`.
  - Chỉ làm mới hạn chót khi phiên thực sự tiến dữ liệu (bắt tay đầu phiên thành công, nhận `DS_ATYPE_DONE`, nhận `ACK` hợp lệ tăng `offset`, hoặc hồi phục C1 xác nhận `ack_seq != tx_seq`).
  - Kiểm tra hạn chót ngay trong `TX_STATE_RECOVER_BASE` và trước khi ngủ trong `tx_do_wake_sync()`, loại bỏ nguy cơ lặp vô hạn khi `CTRL_SYNC` qua nhưng `DATA` liên tục lỗi.
- **Kiểm tra biên độ dài & điều kiện chốt `DATA_EOF` bên nhận (`src/ds_rx.c`)**:
  - Chặn khung `DATA_EOF` sai `SEQ` khi phiên chưa kết thúc (cả ở `RX_STATE_WAIT_DATA` và `RX_STATE_EOF_LINGER`): không chốt `last_session_done`, không gửi ACK, tăng `err_bad_len++` và trả `DS_ERR_BAD_LEN`.
  - Ràng buộc độ dài an toàn chống tràn số `uint32_t` cho khung mới: `DS_TYPE_DATA` yêu cầu `len <= rem`, `DS_TYPE_DATA_EOF` yêu cầu `len == rem` (hỗ trợ cả phiên `0 byte`).
  - Chốt `t_end_us` và `last_session_done = 1` chỉ trong nhánh `!is_dup && is_eof` sau khi đã vượt qua kiểm tra biên.
  - Áp dụng phương án **4A-1** khi `on_payload_cb` trả `false`: vẫn tiến phiên trên dây để nhận đủ `CTRL_STATS` và trả `DS_OK` ở tầng vận chuyển, cập nhật `global_crc32`, nhưng tăng `frames_payload_err++` và **không** cộng byte bị từ chối vào `valid_unique_payload_bytes` / `unique_packets_ok`.

### Đã thêm
- **Ví dụ thứ 9 — `examples/terminal_chat_c3_8266/`**:
  - Truyền chuỗi trực tiếp từ terminal TX (`ESP32-C3 @ 115200 baud`) sang terminal RX (`ESP8266EX @ 230400 baud`).
  - Tự chèn `12` gói giả thích nghi (`warmup`, bằng số mức `RATE 0..11`) đầu phiên trước khi truyền chuỗi người dùng.
  - Hỗ trợ chuỗi đơn dòng tối đa **16,384 B (16 KB)** ở cả TX (ring buffer USB-Serial/JTAG `20480 B`, đọc chunk `256 B`) và RX (buffer tĩnh `16384 B`, xuất báo cáo chunk `128 B` kèm `yield()` chống Soft WDT).
  - Đo và in ngay trên RX: Goodput (`eff` / `steady`), `RawPDR` / `Drop` / `AppLoss`, `rate_hist`, lỗi chi tiết và đối chiếu `CRC-32`.
  - Đã nạp và kiểm chứng thực tế trên cặp `COM9 ↔ COM11`: Lorem Ipsum `2,607 / 2,607 B` và payload `16,384 / 16,384 B` đều khớp 100% từng byte (`CRC-32 MATCH`, `RawPDR=100.00%`, `AppLoss=0.00%`).
- **Tài liệu nội bộ**: `docs/DEVELOPER_INTERNALS.md` và `docs_pdf/DEVELOPER_INTERNALS.pdf` (đặc tả biến tĩnh/instance, ngân sách RAM, luồng I/O, cơ chế streaming `offset` & `C1 re-slice`).
- **Kiểm thử mock (`main/ds_tests.c`)**: bổ sung `MK-07` (timeout không tiến triển `3000 ms` khi `CTRL_SYNC` qua nhưng mọi ACK `DATA` bị rớt) và `MK-08` (5 ca biên EOF thiếu byte, EOF sai `SEQ`, `DATA` vượt tổng byte, callback trả `false` theo **4A-1**, phiên `0 byte`).
- Cập nhật `.gitignore` bỏ qua file sinh tự động của `terminal_chat_c3_8266` và file báo cáo cục bộ `docs/*.docx`.

### Tương thích
- Giữ nguyên **100% API công khai** (`ds_proto.h`, `ds_tx.h`, `ds_rx.h`, `ds_diag.h`, `ds_types.h`).
- Đã kiểm chứng biên dịch sạch (0 lỗi, 0 warning trên các file sửa) cho `esp32`, `esp32c3`, và `esp8266`.

## [1.0.0] - 2026-12-23

### Đã thêm
- Bản phát hành chính thức đầu tiên của **DSAd — Data Strobe Adaptive Transfer protocol**:
  - Thư viện C11 4 tầng (`components/ds_proto/`): không dùng biến toàn cục, không phụ thuộc UART/SPI/I2C/I2S hay linh kiện ngoài.
  - Hai lớp API: **Wire.h-style Facade API** (`ds_proto.h`: `ds_link_t` cho C, `DSWire` cho C++) và **Driver API** (`ds_tx.h`, `ds_rx.h`, `ds_diag.h`) hỗ trợ streaming theo byte `offset` và dual-core.
  - **12 bậc tốc độ thích nghi (`RATE 0..11`)**, payload động (`16 / 32 / 64 B`), Majority Vote (`N = 9/7/5/3`), hysteresis 3 vùng, Stop-and-Wait ARQ và tự hồi phục khi rút/cắm dây nóng.
  - Toàn vẹn dữ liệu 3 lớp: `CRC-16-CCITT` (DATA/CTRL), `CRC-8-AUTOSAR` (ACK), `CRC-32 IEEE` (toàn phiên).
  - HAL hỗ trợ **ESP-IDF** (`esp32`, `esp32s2`, `esp32s3`, `esp32c3`, `esp32c6`) và **ESP8266** (`nodemcuv2` @ 80/160 MHz), kèm HAL mock cho kiểm thử tự động.
  - Manifest đóng gói chuẩn cho ESP-IDF (`idf_component.yml`), PlatformIO (`library.json`), và Arduino (`library.properties`).
  - **8 ví dụ thực tế** có comment tiếng Việt (`basic_usage`, `fixed_rate`, `binary_struct`, `large_stream`, `half_duplex_pingpong`, `link_recovery`, `bandwidth_benchmark`, `diag_trace`).
  - **Sổ tay `UM-DSAD` (`UM_DS_PROTO.pdf`, 16 trang, 8 sơ đồ vector SVG)** cùng đầy đủ tài liệu đặc tả Markdown & PDF.
- Đã kiểm chứng biên dịch 0 lỗi, 0 warning (`-Wall -Wextra -Werror`) trên `esp32`, `esp32c3`, `esp8266` và chạy thực tế 2 chiều `ESP32-C3 ↔ ESP8266EX` (`72.52–75.73 kbps` @ `RATE 3`, `100%` PDR, `0%` App Loss).

[1.2.0]: https://github.com/someunknownguythere/DSAd/compare/v1.1.0...v1.2.0
[1.1.0]: https://github.com/someunknownguythere/DSAd/compare/v1.0.1...v1.1.0
[1.0.1]: https://github.com/someunknownguythere/DSAd/compare/v1.0.0...v1.0.1
[1.0.0]: https://github.com/someunknownguythere/DSAd/releases/tag/v1.0.0
