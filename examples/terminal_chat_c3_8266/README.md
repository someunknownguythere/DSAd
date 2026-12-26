# Ví dụ Terminal Chat & Đo lường (`ESP32-C3 TX → ESP8266EX RX`)

Chương trình mẫu cho phép nhập một chuỗi bất kỳ trên terminal **TX (`ESP32-C3`)** và nhận lại chính xác chuỗi đó trên terminal **RX (`ESP8266EX`)** ở hai **baud rate terminal khác nhau**, đồng thời tự động chèn **`12` gói giả thích nghi đường truyền** (bằng số lượng mode `RATE 0..11`) trước chuỗi thật và đo đạc thông lượng, tỷ lệ mất gói, tốc độ, mode truyền ngay trên terminal RX.

## Sơ đồ nối dây (3.3 V ONLY — KHÔNG nối `3V3`/`5V`)

| ESP32-C3 (`COM9`, TX) | ESP8266EX (`COM11`, RX) | Chức năng |
| :--- | :--- | :--- |
| **`GPIO 3`** | **`GPIO 4` (`D2`)** | `D` (Data) |
| **`GPIO 4`** | **`GPIO 5` (`D1`)** | `S` (Strobe) |
| **`GND`** | **`GND`** | Mass chung |

*(Tránh `GPIO 5..10` trên ESP32-C3 và tuyệt đối không dùng `GPIO 16` trên ESP8266.)*

## Cấu hình Terminal (baud rate khác nhau)

- **TX (`ESP32-C3`, `COM9`):** **`115200` baud**
- **RX (`ESP8266EX`, `COM11`):** **`230400` baud**

## Cách hoạt động của bước thích nghi trước khi truyền

Mỗi phiên DSAd luôn bắt đầu ở tốc độ nền `RATE 0`. Do đó, `tx_esp32c3` đóng gói 1 phiên duy nhất qua `ds_tx_send_stream()` theo cấu trúc `DSCH`:
1. **Header (`8 B`):** `['D','S','C','H', warmup_bytes (LE16), msg_len (LE16)]`.
2. **Gói giả thích nghi (mặc định `12` gói × `16 B` = `192 B`):** dữ liệu mật độ chuyển cạnh cao (`0xAA/0x55/PRBS`) giúp `ds_adapt` leo tốc độ ổn định trước khi truyền chuỗi thật.
3. **Chuỗi người dùng:** truyền nguyên vẹn `1..16384 B (16 KB)`.

## Lệnh điều khiển trên Terminal TX (`TX> `)

- Nhập **chuỗi bất kỳ + Enter** để gửi ngay sang RX.
- `/help` — xem hướng dẫn.
- `/status` — xem cấu hình hiện tại.
- `/warmup <0..32>` — đổi số gói giả thích nghi (mặc định `12`).
- `/rate <0..11>` — đặt trần tốc độ cho chế độ `ADAPTIVE`.
- `/fixed <0..11>` — khóa cứng tốc độ (`FIXED`).
- `/auto` — quay lại chế độ `ADAPTIVE`.

## Lệnh build & nạp

```powershell
# 1. TX — ESP32-C3 (COM9, 115200 baud)
. 'C:\Espressif\tools\Microsoft.v6.0.2.PowerShell_profile.ps1'
idf.py -C examples/terminal_chat_c3_8266/tx_esp32c3 -B build_chat_tx -DIDF_TARGET=esp32c3 build
idf.py -C examples/terminal_chat_c3_8266/tx_esp32c3 -B build_chat_tx -p COM9 flash

# 2. RX — ESP8266EX (COM11, 230400 baud, 160 MHz)
.\examples\terminal_chat_c3_8266\rx_esp8266\sync_ds_proto.ps1
arduino-cli compile --fqbn esp8266:esp8266:nodemcuv2:xtal=160 examples/terminal_chat_c3_8266/rx_esp8266
arduino-cli upload -p COM11 --fqbn esp8266:esp8266:nodemcuv2:xtal=160 examples/terminal_chat_c3_8266/rx_esp8266
```
