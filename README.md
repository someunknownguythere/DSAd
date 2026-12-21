# Pure Data-Strobe 2-Wire Half-Duplex Protocol (`project_tf_protocol`)

Thư viện IP C11 và firmware mẫu triển khai giao thức truyền thông **Pure Data-Strobe (D-S) 2 dây bán song công** trực tiếp qua chân GPIO (không dùng UART/SPI/I2C/I2S, không dùng IC ngoài), thiết kế theo mô hình driver khả chuyển cho **ESP32 (mọi revision), ESP32-S2/S3/C3/C6 và ESP8266**.

## Tính năng nổi bật

- **2 dây tín hiệu (`D`, `S`)**: giải mã Data-Strobe 1 bit / chuyển trạng thái (0 LUT, miễn nhiễm skew giữa hai dây), trạng thái nghỉ an toàn `INPUT + PULL-UP`.
- **Thích nghi tốc độ động (`RATE 0..11`)**: payload tự động co giãn `16 B` (`RATE 0..5`), `32 B` (`RATE 6..8`), `64 B` (`RATE 9..11`) cùng majority voting (`N = 9/7/5/3`) và hysteresis 3 vùng.
- **Tin cậy & phục hồi**: Stop-and-Wait ARQ, `CRC-16-CCITT` (DATA/CTRL), `CRC-8-AUTOSAR` (ACK), `CRC-32 IEEE` toàn phiên (`CTRL_STATS`), `CTRL_SYNC` / `DS_ATYPE_DONE` chống trùng phiên, và cơ chế tự hồi phục về `RATE 0` (`C1` re-slice theo byte `offset`).
- **API tách lớp rõ ràng**:
  - `ds_proto.h`: facade đơn giản kiểu `Wire.h` (`ds_link_t` cho C, `DSWire` cho C++).
  - `ds_tx.h` / `ds_rx.h` / `ds_diag.h`: API đầy đủ hỗ trợ streaming callback, dual-core không dùng biến toàn cục và trace ring buffer 256 slot (3 KB).
- **Khả chuyển đa nền tảng**: tách biệt hoàn toàn phần cứng qua `src/hal/ds_hal.h` (ESP-IDF, ESP8266 Arduino/RTOS SDK, và Mock bus 2 dây kèm fault injection).

## Bắt đầu nhanh (kiểu `Wire.h`)

**C (ESP-IDF):**
```c
#include "ds_proto.h"

ds_link_t wire;
ds_begin(&wire, 18, 19);               /* D=GPIO18, S=GPIO19 */
ds_send_str(&wire, "Hello!");

char buf[128];
int n = ds_receive(&wire, buf, sizeof(buf) - 1U, 500U); /* >0 byte, 0 timeout, <0 lỗi */
ds_end(&wire);
```

**C++ / Arduino:**
```cpp
#include "ds_proto.h"

DSWire wire;
wire.begin(18, 19);
wire.send("Hello!");

char buf[128];
int n = wire.receive(buf, sizeof(buf) - 1, 500);
```

Xem ví dụ hoàn chỉnh tại [examples/basic_usage/main.c](examples/basic_usage/main.c) và tài liệu chi tiết tại [docs/library_guide.md](docs/library_guide.md).

## Cấu trúc thư mục

| Đường dẫn | Mô tả |
| :--- | :--- |
| `components/ds_proto/` | Thư viện giao thức C11 tái sử dụng (`include/`, `src/`, `src/hal/`) |
| `main/` | Firmware ESP-IDF kiểm thử (dual-core WROOM-32 & single-core C3, CLI, `ds_tests.c`, `bench_pattern.c`) |
| `examples/basic_usage/` | Ví dụ `main.c` tối giản dùng facade `ds_proto.h` |
| `tools/esp8266_partner/` | Sketch ESP8266 partner (160 MHz) + script đồng bộ `sync_ds_proto.ps1` |
| `tools/esp8266_idle/` | Sketch đưa ESP8266 về `INPUT_PULLUP` an toàn trước khi nối dây |
| `docs/` | Toàn bộ tài liệu thiết kế, đặc tả module, recovery, safety, coding rule, test plan |
| `docs_pdf/` | Bản xuất PDF (A4, UTF-8) của toàn bộ tài liệu Markdown |
| `PROGRESS.md` | Checkpoint tiến độ, kết quả build/test và lệnh chạy |
| `yêu cầu.md` | Đề bài gốc của dự án |

## Biên dịch nhanh

### ESP-IDF v6.0.2 (`esp32c3` / `esp32`)
```powershell
# Windows PowerShell 5.1
idf.py -B build_c3 -DIDF_TARGET=esp32c3 build
idf.py -B build_c3 -p COM9 flash

# ESP32-WROOM-32 (dual-core)
idf.py -B build_wroom32 -DIDF_TARGET=esp32 build
```

### ESP8266 partner (Arduino CLI, 160 MHz)
```powershell
.\tools\esp8266_partner\sync_ds_proto.ps1
arduino-cli compile --fqbn esp8266:esp8266:nodemcuv2:xtal=160 tools/esp8266_partner
arduino-cli upload -p COM10 --fqbn esp8266:esp8266:nodemcuv2:xtal=160 tools/esp8266_partner
```

## Kết quả kiểm chứng tóm tắt

- **Build 3 target**: `esp32c3`, `esp32` (WROOM-32) và `esp8266` — **0 lỗi, 0 warning** trong `components/ds_proto/`.
- **Stage 0 (`ST-03`, `UT-01..06`, `MK-01..06`)**: **13/13 PASS** trên phần cứng `ESP32-C3`.
- **Test live 2 board (`ESP32-C3 ↔ ESP8266EX`)**:
  - Truyền 2 chiều `4096 B` @ `RATE 3`: **`72.52–73.46 kbps` effective / `74.52–75.73 kbps` steady-state**, **`0` retry**, **`100.00%` Raw PDR**, **`0%` App Loss**, `CRC-32` khớp tuyệt đối.
  - Đã kiểm chứng các kịch bản lỗi phần mềm `RC-01..06` (`bad_crc`, `short_wake`, `false_wake`, `ds_viol`, `early_stop`, `resync`, mất Rx).
- Các hạng mục cần phần cứng lab (`HW-04..05`, `RC-07..10`, `BM-01`, `PT-01..02`) được liệt kê trong [PROGRESS.md](PROGRESS.md).

## An toàn phần cứng

- Chỉ nối chung **`GND`** giữa hai board; **không** nối chung `3V3`/`5V` khi cả hai cùng cấp nguồn qua USB.
- **Không** nối trực tiếp board logic 5 V (như Arduino Uno) vào chân GPIO 3.3 V của ESP32/ESP8266.
- Chi tiết xem [docs/safety_rule.md](docs/safety_rule.md).

## Tài liệu

- **Markdown (`docs/`)**: [library_guide.md](docs/library_guide.md) · [protocol_design.md](docs/protocol_design.md) · [protocol_spec_modules.md](docs/protocol_spec_modules.md) · [recovery_spec.md](docs/recovery_spec.md) · [safety_rule.md](docs/safety_rule.md) · [co_che_do_luong.md](docs/co_che_do_luong.md) · [design_review.md](docs/design_review.md) · [coding_rule.md](docs/coding_rule.md) · [test_plan.md](docs/test_plan.md)
- **PDF (`docs_pdf/`)**: [library_guide.pdf](docs_pdf/library_guide.pdf) · [protocol_design.pdf](docs_pdf/protocol_design.pdf) · [PROGRESS.pdf](docs_pdf/PROGRESS.pdf) · [yêu cầu.pdf](docs_pdf/yêu%20cầu.pdf)
