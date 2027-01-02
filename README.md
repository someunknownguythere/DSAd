# DSAd — Data Strobe Adaptive Transfer Protocol

Thư viện IP C11 (`components/ds_proto/`) và firmware triển khai giao thức truyền thông **DSAd (*Data Strobe Adaptive Transfer protocol*)** — giao thức nối tiếp **2 dây bán song công** sử dụng mã hóa Pure Data-Strobe (D-S), thiết kế theo mô hình driver khả chuyển cho **ESP32 (mọi revision), ESP32-S2/S3/C3/C6 và ESP8266**.

> **Tài liệu chính (đọc trước):** Tài liệu đặc tả tổng thể gồm 16 trang và 8 sơ đồ vector SVG — **[UM_DS_PROTO.pdf](docs_pdf/UM_DS_PROTO.pdf)** ([bản Markdown](docs/UM_DS_PROTO.md)).

![Sơ đồ kết nối DSAd](docs/assets/dsad_topology.svg)

![Dạng sóng Pure Data-Strobe của DSAd](docs/assets/dsad_waveform.svg)

## Tính năng nổi bật

- **2 dây tín hiệu (`D`, `S`) + `GND` chung:** giải mã Pure Data-Strobe `1 bit / transition` (`Clock_virtual = D ⊕ S`, 0 LUT, miễn nhiễm skew giữa hai dây), trạng thái nghỉ an toàn `INPUT + PULL-UP`.
- **Thích nghi tốc độ động (`RATE 0..13`, từ `25 kbps` đến `2.50 Mbps` thô trên mọi nền tảng; `R14..R15` dự phòng):** payload tối ưu hóa thông lượng theo từng bậc (`20 B` ở `R0`, `44 B` ở `R1`, `76 B` ở `R2`, `120 B` ở `R3`, `127 B` tối đa 7-bit `LEN` ở `R4..R13`), bỏ phiếu đa số `N = 9/7/5` (`[15%..55%]`, `R0..R7`) và lấy mẫu đơn 1 điểm bitmask (`N = 1`, `20%` + trễ APB, `R8..R13`), dòng lái động (`5 mA / 20 mA`) và hysteresis 3 vùng. Đã bỏ kẹp cứng `ds_hal_max_supported_rate()`.
- **Tin cậy, chống tụt răng cưa & phục hồi toàn diện:** Stop-and-Wait ARQ, `CRC-16-CCITT`, `CRC-8-AUTOSAR`, `CRC-32 IEEE` toàn phiên (`CTRL_STATS`), `CTRL_SYNC` / `DS_ATYPE_DONE`, **Trial-Commit an toàn** (chỉ chốt tăng tốc khi khung thăm dò đầu thành công, lỗi thì lùi tức thì về `R_old` không rơi về `R0`) + **backoff mũ** (`12..200`), và tự phục hồi về `RATE 0` (`C1` re-slice theo byte `offset`) khi đứt/đổi dây nóng.
- **2 tầng API linh hoạt:**
  - `ds_proto.h`: facade đơn giản kiểu `Wire.h` dùng chung **`ds_link_t`** cho cả C và C++ (đã lược bỏ lớp phủ `DSWire` từ v1.1.0).
  - `ds_tx.h` / `ds_rx.h` / `ds_diag.h`: Driver API đầy đủ hỗ trợ streaming callback không tốn RAM, chạy song song dual-core không dùng biến toàn cục và vòng đệm trace 256 slot (3 KB).
- **Tách lớp HAL khả chuyển (`src/hal/ds_hal.h`):** hỗ trợ sẵn ESP-IDF (ESP32/S2/S3/C3/C6), ESP8266 (Arduino/RTOS SDK) và Mock bus 2 dây; bộ đệm con trỏ thanh ghi trực tiếp (`reg_in`, `reg_w1ts`, `reg_w1tc`, `cpu_mhz`) + `DS_IRAM_ATTR` fast-path.

## Bắt đầu nhanh (kiểu `Wire.h`, dùng chung `ds_link_t` cho C/C++)

```c
#include "ds_proto.h"

ds_link_t wire;
ds_begin(&wire, 18, 19);               /* D=GPIO18, S=GPIO19 */
ds_send_str(&wire, "Hello DSAd!");

char buf[128];
int n = ds_receive(&wire, buf, sizeof(buf) - 1U, 500U); /* >0 byte, 0 timeout, <0 lỗi */
ds_end(&wire);
```

## Bộ 10 ví dụ sẵn dùng (`examples/`)

Tất cả ví dụ đều có chú thích chi tiết bằng tiếng Việt và đã kiểm tra biên dịch **0 lỗi, 0 warning**:

| # | Ví dụ | API | Tình huống sử dụng |
| :-: | :--- | :--- | :--- |
| 1 | [examples/basic_usage/main.c](examples/basic_usage/main.c) | `ds_proto.h` | **Truyền chuỗi đơn giản 1 dòng** kiểu `Wire.h` trên ESP32 dual-core |
| 2 | [examples/fixed_rate/main.c](examples/fixed_rate/main.c) | `ds_tx.h` / `ds_rx.h` | **Non-Adaptive (Fixed Rate)**: khóa cứng tốc độ (`fixed_rate_mode = 1`, `RATE 3`) |
| 3 | [examples/binary_struct/main.c](examples/binary_struct/main.c) | `ds_proto.h` | **Truyền dữ liệu nhị phân / `struct` cảm biến** trực tiếp |
| 4 | [examples/large_stream/main.c](examples/large_stream/main.c) | `ds_tx_send_stream` | **Streaming `16 KB` không tốn RAM** qua callback theo byte `offset` + Goodput & Raw PDR |
| 5 | [examples/half_duplex_pingpong/main.c](examples/half_duplex_pingpong/main.c) | `ds_proto.h` | **Bán song công 2 chiều `PING`/`PONG`** trên cùng 1 cặp dây giữa 2 board |
| 6 | [examples/link_recovery/main.c](examples/link_recovery/main.c) | `ds_tx/rx/diag.h` | **Phục hồi rút/cắm dây nóng (`< 2 s`) & đứt dài (`> 3 s`)** + tự nối lại phiên |
| 7 | [examples/bandwidth_benchmark/main.c](examples/bandwidth_benchmark/main.c) | `ds_tx_send_stream` | **Đo băng thông & PDR lặp `N = 5` lần (`16 KB`)** (avg/min/max, Setup Time, Rate Histogram) |
| 8 | [examples/diag_trace/main.c](examples/diag_trace/main.c) | `ds_diag.h` | **Chẩn đoán & trích xuất trace ring buffer** bằng buffer tĩnh (0 `malloc`) |
| 9 | [examples/terminal_chat_c3_8266/](examples/terminal_chat_c3_8266/README.md) | `ds_tx/rx` | **Chat & đo thông lượng `ESP32-C3 TX → ESP8266EX RX`** với 12 gói warmup & baud khác nhau |
| 10 | [examples/esp32_devkit_c3_dual/](examples/esp32_devkit_c3_dual/README.md) | `ds_tx/rx` | **3 firmware `DevKit v1 dual-core` ↔ `ESP32-C3 TX / RX`** (hỗ trợ `/bench`, `R0..R13`, `16 KB`) |

## Cấu trúc thư mục

| Đường dẫn | Mô tả |
| :--- | :--- |
| `components/ds_proto/` | Thư viện giao thức DSAd C11 tái sử dụng (`include/`, `src/`, `src/hal/`) |
| `examples/` | 10 ví dụ ứng dụng đầy đủ theo từng use case |
| *(nhánh `release`)* | Gói đóng gói sạch chỉ gồm thư viện + ví dụ + tài liệu (đã lược bỏ toàn bộ test case & mock) |
| `main/` | Firmware kiểm thử ESP-IDF (dual-core WROOM-32 & single-core C3, CLI, `ds_tests.c`, `bench_pattern.c`) |
| `tools/esp8266_partner/` | Sketch ESP8266 partner (160 MHz) + script đồng bộ `sync_ds_proto.ps1` |
| `tools/esp8266_idle/` | Sketch đưa ESP8266 về `INPUT_PULLUP` an toàn trước khi nối dây |
| `tools/serial_monitor_app/` | Ứng dụng Windows native mở Serial Monitor chọn COM/baud & quản lý phiên đang chạy |
| `docs/API_LEVEL1_GUIDE.{md,pdf}` | Hướng dẫn API Mức 1 (`ds_proto.h`) được theo dõi trên GitHub |
| `PROGRESS.md` | Checkpoint tiến độ, kết quả build/test và lệnh chạy |
| `yêu cầu.md` | Đề bài gốc của dự án |

## Biên dịch nhanh

### ESP-IDF v6.0.2 (`esp32` WROOM-32 / `esp32c3`)
```powershell
# ESP32-WROOM-32 (dual-core 240 MHz: TX GPIO 18/19 <-> RX GPIO 25/26)
idf.py -B build_wroom32 -DIDF_TARGET=esp32 build
idf.py -B build_wroom32 -p COMx flash monitor

# ESP32-C3 (single-core 160 MHz: GPIO 3/4)
idf.py -B build_c3 -DIDF_TARGET=esp32c3 build
idf.py -B build_c3 -p COM9 flash
```

### ESP8266 partner (Arduino CLI, 160 MHz)
```powershell
.\tools\esp8266_partner\sync_ds_proto.ps1
arduino-cli compile --fqbn esp8266:esp8266:nodemcuv2:xtal=160 tools/esp8266_partner
arduino-cli upload -p COM10 --fqbn esp8266:esp8266:nodemcuv2:xtal=160 tools/esp8266_partner
```

## Kết quả kiểm chứng tóm tắt

- **Build 4 target ESP-IDF (`0` lỗi, `0` warning)**: `devkit_dual_core` (`esp32`), `c3_tx` (`esp32c3`), `c3_rx` (`esp32c3`), và project gốc `tf_protocol` (`esp32c3`).
- **Test live 2 board (`ESP32-C3 TX → ESP32 DevKit v1 RX`, `16 KB`, dải `R0..R13`, `v1.2.1`)**:
  - **`FIXED R12` (`500 ns`, `2.00 Mbps` thô)**: **`eff = 1,145.30 kbps` / `steady = 1,276.11 kbps`**, **`116.06 ms`**, **`100.00%` Raw PDR**, **`0` retry / `0` lỗi / `0` glitch / `0` fallback**, `CRC-32` khớp (`0x638BC433`).
  - **`ADAPTIVE R13` (`max_rate=R13`)**: leo mượt lên **`dom = R12` (`236 f`)** (`R11:15 R12:236`), **`eff = 778.22 kbps` / `steady = 837.03 kbps`**, **`170.80 ms`**, `RawPDR = 97.85%`, **`AppLoss = 0.00%`**, `CRC-32` khớp (`0x638BC433`).
  - **`FIXED R13` (`400 ns`, `2.50 Mbps` thô, `4 KB`)**: chạm trần polling APB nên hoàn tác về `R0` (`revert = 152`, `AppLoss = 0.00%`, `CRC-32` khớp).
  - *(Mốc `v1.2.0` trước đó: `ADAPTIVE R11` đạt `787.02 / 847.43 kbps`, `100.00%` Raw PDR; `FIXED R11` đạt `977.8–1008.6 / 1071.9–1108.9 kbps`.)*
- **Stage 0 (`ST-03`, `UT-01..06`, `MK-01..08`)**: **15/15 PASS** (đủ 6 bất biến thời gian với `max_payload` tối ưu `20..127 B`).
- **Test live 2 board (`ESP32-C3 ↔ ESP8266EX`)**:
  - Truyền 2 chiều `4096 B` @ `RATE 3`: **`72.52–73.46 kbps` effective / `74.52–75.73 kbps` steady-state**, **`0` retry**, **`100.00%` Raw PDR**, **`0%` App Loss**, `CRC-32` khớp tuyệt đối.
  - Kịch bản lỗi phần mềm `RC-01..06` (`bad_crc`, `short_wake`, `false_wake`, `ds_viol`, `early_stop`, `resync`, mất Rx): **PASS 100%**.
- Các hạng mục cần phần cứng lab (`HW-04..05`, `RC-07..10`, `BM-01`, `PT-01..02`) được theo dõi trong [PROGRESS.md](PROGRESS.md).

## An toàn phần cứng

- Chỉ nối chung **`GND`** giữa hai board; **không** nối chung `3V3`/`5V` khi cả hai cùng cấp nguồn qua USB.
- **Không** nối trực tiếp board logic 5 V (như Arduino Uno) vào chân GPIO 3.3 V của ESP32/ESP8266.
- Chi tiết xem [docs/safety_rule.md](docs/safety_rule.md).

## Tài liệu

- **Sổ tay chuẩn UM10204 (`UM-DSAD`):** [docs_pdf/UM_DS_PROTO.pdf](docs_pdf/UM_DS_PROTO.pdf) · [docs/UM_DS_PROTO.md](docs/UM_DS_PROTO.md) · [docs/DS_PROTO_SPEC_COMPLETE.md](docs/DS_PROTO_SPEC_COMPLETE.md)
- **Tài liệu kỹ thuật (`docs/`):** [library_guide.md](docs/library_guide.md) · [protocol_design.md](docs/protocol_design.md) · [protocol_spec_modules.md](docs/protocol_spec_modules.md) · [recovery_spec.md](docs/recovery_spec.md) · [safety_rule.md](docs/safety_rule.md) · [co_che_do_luong.md](docs/co_che_do_luong.md) · [design_review.md](docs/design_review.md) · [coding_rule.md](docs/coding_rule.md) · [test_plan.md](docs/test_plan.md)
- **Bản PDF (`docs_pdf/`):** [UM_DS_PROTO.pdf](docs_pdf/UM_DS_PROTO.pdf) · [library_guide.pdf](docs_pdf/library_guide.pdf) · [protocol_design.pdf](docs_pdf/protocol_design.pdf) · [PROGRESS.pdf](docs_pdf/PROGRESS.pdf) · [yêu cầu.pdf](docs_pdf/yêu%20cầu.pdf)
