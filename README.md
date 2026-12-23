# DSAd (`ds_proto`) — Gói Thư viện & Tài liệu (Clean Release)

Thư mục đóng gói sạch chỉ gồm **thư viện lõi `ds_proto`**, **ví dụ sử dụng cơ bản** và **tài liệu đặc tả/hướng dẫn** (đã loại bỏ toàn bộ mã test case, mock HAL, fault-injector và file build).

![Sơ đồ kết nối DSAd](docs/assets/dsad_topology.svg)

![Dạng sóng Pure Data-Strobe của DSAd](docs/assets/dsad_waveform.svg)

## Cấu trúc thư mục

| Đường dẫn | Nội dung |
| :--- | :--- |
| `components/ds_proto/` | Thư viện C11 tái sử dụng (`include/`, `src/`, `src/hal/` cho ESP-IDF & ESP8266; không gồm `ds_hal_mock.c`) |
| `examples/` | 8 ví dụ thực tế sẵn dùng (chuỗi, fixed rate, struct, stream 16 KB, ping-pong, link recovery, đo băng thông N lần, trace chẩn đoán) |
| `docs_pdf/UM_DS_PROTO.pdf` | Sổ tay đặc tả tổng thể 16 trang (chuẩn NXP UM10204, kèm 8 sơ đồ vector SVG) |
| `docs/` & `docs_pdf/` | Bộ tài liệu chi tiết (Markdown & PDF) về thiết kế giao thức, module, recovery, safety, đo lường, coding rule và hướng dẫn tích hợp |

## Danh sách 8 ví dụ theo từng tình huống sử dụng (`examples/`)

| Ví dụ | API sử dụng | Mục đích & tình huống áp dụng |
| :--- | :--- | :--- |
| [examples/basic_usage/main.c](examples/basic_usage/main.c) | `ds_proto.h` (`ds_link_t`) | **Truyền chuỗi đơn giản 1 dòng** kiểu `Wire.h` (`ds_begin`, `ds_send_str`, `ds_receive`) trên ESP32 dual-core |
| [examples/fixed_rate/main.c](examples/fixed_rate/main.c) | `ds_tx.h` / `ds_rx.h` | **Truyền Non-Adaptive (Fixed Rate)** — khóa cứng tốc độ (`fixed_rate_mode = 1`, `RATE 3`), tắt tự động đổi rate |
| [examples/binary_struct/main.c](examples/binary_struct/main.c) | `ds_proto.h` (`ds_send`) | **Truyền dữ liệu nhị phân / struct cảm biến** trực tiếp không cần serialize JSON/text |
| [examples/large_stream/main.c](examples/large_stream/main.c) | `ds_tx_send_stream` | **Truyền luồng lớn 16 KB không tốn RAM** qua callback theo byte `offset` (`C1` an toàn re-slice) + đo Goodput & Raw PDR |
| [examples/half_duplex_pingpong/main.c](examples/half_duplex_pingpong/main.c) | `ds_proto.h` (1 `ds_link_t`) | **Giao tiếp bán song công 2 chiều Request ↔ Reply (`PING`/`PONG`)** trên cùng 1 cặp dây giữa 2 board |
| [examples/link_recovery/main.c](examples/link_recovery/main.c) | `ds_tx.h` / `ds_rx.h` + `ds_diag.h` | **Phục hồi mất kết nối & rút/cắm dây nóng**: xử lý tự động cả đứt ngắn (`< 2 s`, re-slice `RATE 0`) lẫn đứt dài (`DS_ERR_LINK_LOST` / `DS_ERR_TIMEOUT_SESSION`) + tự nối lại |
| [examples/bandwidth_benchmark/main.c](examples/bandwidth_benchmark/main.c) | `ds_tx_send_stream` + `ds_rx_stats_t` | **Đo băng thông & PDR lặp `N = 5` lần (`16 KB`)**: tính Effective/Steady-State Goodput (avg/min/max), Setup Time, Raw PDR/Drop Rate & Rate Histogram (`R0..R11`) |
| [examples/diag_trace/main.c](examples/diag_trace/main.c) | `ds_diag.h` | **Chẩn đoán & trích xuất trace ring buffer** (`ds_diag_format_tx_stats`, `ds_diag_format_rx_stats`, `ds_diag_format_trace`) không làm trễ hot-path |

## Tích hợp nhanh vào dự án

### ESP-IDF Component Manager (`main/idf_component.yml`)
```yaml
dependencies:
  ds_proto:
    git: https://github.com/someunknownguythere/DSAd.git
    path: components/ds_proto
```

### PlatformIO (`platformio.ini`)
```ini
lib_deps =
  https://github.com/someunknownguythere/DSAd.git#release
```

### Hoặc copy thủ công (ESP-IDF)
1. Copy thư mục `components/ds_proto/` vào thư mục `components/` của dự án.
2. Thêm `REQUIRES ds_proto` vào `main/CMakeLists.txt`.
3. Sử dụng trong mã nguồn:

```c
#include "ds_proto.h"

ds_link_t wire;
ds_begin(&wire, 18, 19);               /* D=GPIO18, S=GPIO19 */
ds_send_str(&wire, "Hello DS!");

char buf[128];
int n = ds_receive(&wire, buf, sizeof(buf) - 1U, 500U);
ds_end(&wire);
```

Xem chi tiết đầy đủ tại [docs_pdf/UM_DS_PROTO.pdf](docs_pdf/UM_DS_PROTO.pdf) hoặc [docs/library_guide.md](docs/library_guide.md).
