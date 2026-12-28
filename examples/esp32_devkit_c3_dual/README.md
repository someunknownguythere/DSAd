# DSAd Dual-Core (ESP32 DevKit v1) ↔ ESP32-C3 (TX / RX riêng)

Bộ 3 firmware mẫu chạy **ESP-IDF**, cùng dùng chung định dạng gói ứng dụng **DSCH** (8 byte header + gói giả warmup + payload tối đa `16,384 B`) và tái sử dụng trực tiếp thư viện lõi [`components/ds_proto/`](../../components/ds_proto/).

## 1. Cấu trúc thư mục

| Thư mục | Chip đích | Vai trò | Cặp chân DSAd |
| :--- | :--- | :--- | :--- |
| `devkit_dual_core/` | `esp32` (240 MHz) | Chạy đồng thời **TX (Core 0)** và **RX (Core 1)**, khóa mutex UART0 (`115200`) để log `[TX]` và `[RX REPORT]` không xen lẫn | TX: `GPIO 18 (D)`, `19 (S)`<br>RX: `GPIO 25 (D)`, `26 (S)` |
| `c3_tx/` | `esp32c3` (160 MHz) | Firmware **TX riêng** qua USB-Serial/JTAG (`115200`, mở toàn dải `R0..R13` = `25 kbps..2.50 Mbps`) | `GPIO 3 (D)`, `GPIO 4 (S)` |
| `c3_rx/` | `esp32c3` (160 MHz) | Firmware **RX riêng** qua USB-Serial/JTAG (`115200`), in `[RX REPORT]` đầy đủ | `GPIO 3 (D)`, `GPIO 4 (S)` |

> Toàn bộ chân đều khớp `ds_hal_is_pin_safe()`, cùng bank 32-bit `0..31`, **né `GPIO 5..10`** trên ESP32-C3 SuperMini và **chừa trống `GPIO 16/17` (UART2)** trên ESP32 DevKit v1.

## 2. Sơ đồ nối dây theo 3 kịch bản kiểm thử

### Kịch bản A — Loopback nội bộ 2 nhân trên ESP32 DevKit v1
- `DevKit GPIO 18 (TX_D)` ↔ `DevKit GPIO 25 (RX_D)`
- `DevKit GPIO 19 (TX_S)` ↔ `DevKit GPIO 26 (RX_S)`

### Kịch bản B — `DevKit v1 (TX)` → `ESP32-C3 (nạp c3_rx)`
- `DevKit GPIO 18 (TX_D)` ↔ `C3 GPIO 3 (D)`
- `DevKit GPIO 19 (TX_S)` ↔ `C3 GPIO 4 (S)`
- `DevKit GND` ↔ `C3 GND` *(nên đi kèm 1 dây ngắn 10–15 cm sát D/S ngay cả khi cắm chung 1 USB hub để giảm ground loop & ringing ở tốc độ cao)*

### Kịch bản C — `ESP32-C3 (nạp c3_tx)` → `DevKit v1 (RX)`
- `C3 GPIO 3 (D)` ↔ `DevKit GPIO 25 (RX_D)`
- `C3 GPIO 4 (S)` ↔ `DevKit GPIO 26 (RX_S)`
- `C3 GND` ↔ `DevKit GND` *(dây ngắn đi cặp sát D/S)*

*(Tùy chọn: mắc nối tiếp điện trở `220 Ω – 330 Ω` trên mỗi dây `D` và `S` để bảo vệ chân khi cắm nhầm và giảm overshoot/ringing.)*

## 3. Lệnh biên dịch & nạp (`ESP-IDF`)

Mở terminal đã nạp môi trường ESP-IDF (`export.ps1`), thay `<COM_DEVKIT>` / `<COM_C3>` bằng cổng thực tế:

```powershell
# 1. ESP32 DevKit v1 (Dual-core TX + RX)
cd examples\esp32_devkit_c3_dual\devkit_dual_core
idf.py set-target esp32
idf.py build
idf.py -p <COM_DEVKIT> flash

# 2. ESP32-C3 (TX riêng)
cd ..\c3_tx
idf.py set-target esp32c3
idf.py build
idf.py -p <COM_C3> flash

# 3. ESP32-C3 (RX riêng)
cd ..\c3_rx
idf.py set-target esp32c3
idf.py build
idf.py -p <COM_C3> flash
```

## 4. Lệnh điều khiển tương tác trên Terminal TX (`115200 baud`, EOL `LF`)

Gõ **bất kỳ chuỗi ký tự nào + Enter** (hỗ trợ paste tới `16,384 B`) để phát ngay sang RX, hoặc dùng các lệnh `/`:

| Lệnh | Tác dụng |
| :--- | :--- |
| `/help` | Xem danh sách lệnh |
| `/status` | Xem cấu hình chân, tần số CPU, mode, tốc độ và số gói warmup |
| `/warmup <0..32>` | Đặt số gói giả thích nghi ở đầu phiên (mặc định `14` gói × 16 B = 224 B) |
| `/rate <0..13>` | Đặt trần tốc độ cho chế độ `ADAPTIVE` (hỗ trợ đầy đủ `R0..R13`) |
| `/fixed <0..13>` | Khóa cố định tốc độ (chế độ `FIXED`) |
| `/auto` | Quay về chế độ tự thích nghi `ADAPTIVE` |
| `/bench [1..16384]` | Tự sinh chuỗi ASCII kiểm thử (mặc định `4096 B`) để đo thông lượng ngay |

## 5. Lưu ý an toàn & hiệu năng
- Các callback `rx_on_session_start()` và `rx_on_payload()` **không** in `printf()`/`ESP_LOG*` để giữ deadline phản hồi ACK `< 400 µs`.
- Cả **DevKit v1 (240 MHz)** và **ESP32-C3 (160 MHz)** đều mở toàn dải **`R0..R13`** (`R14..R15` dự phòng trong 4-bit `RATE_ID`; đã bỏ kẹp cứng `ds_hal_max_supported_rate()` ở tầng HAL). Kiểm chứng thực tế `C3 TX → DevKit RX`:
  - `FIXED R12` (`500 ns`, `/bench 16384`): **`eff = 1,145.30 kbps` / `steady = 1,276.11 kbps`**, **`116.06 ms`**, **`100.00%` Raw PDR**, **`0` retry / `0` lỗi / `0` glitch / `0` fb**, `CRC32 MATCH` (`0x638BC433`).
  - `ADAPTIVE R13` (`/bench 16384`): leo mượt lên **`dom = R12` (`236 f`)**, `eff = 778.22 kbps` / `steady = 837.03 kbps`, `RawPDR = 97.85%`, `AppLoss = 0.00%`, `CRC32 MATCH` (`0x638BC433`).
  - `FIXED R13` (`400 ns`, `/bench 4096`): chạm trần polling APB nên hoàn tác về `R0` (`revert = 152`, `AppLoss = 0.00%`, `CRC32 MATCH`).
  - *(Mốc `v1.2.0`: `ADAPTIVE R11` đạt `787.02 / 847.43 kbps`, `100.00%` PDR; `FIXED R11` đạt `977.8–1008.6 / 1071.9–1108.9 kbps`.)*
- Để tách **2 cửa sổ Serial Monitor riêng** (1 TX, 1 RX) ngay trên DevKit v1, cần thêm 1 module USB-TTL gắn vào `UART2` (`GPIO 16 = RX2`, `GPIO 17 = TX2`).
