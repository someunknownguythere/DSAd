# DSAd Serial Monitor Launcher (Native Windows App)

Ứng dụng giao diện **native Windows** (WinForms .NET Framework 4.8, không cần cài thêm dependency) giúp chọn **cổng COM**, **baud rate** và mở **Serial Monitor** trên một **cửa sổ terminal mới** (`Windows Terminal` hoặc `Windows Console`).

## Tính năng chính
- **Tự quét cổng COM** kèm tên thiết bị thật (WMI) & nhận diện chip (`ESP32 USB-JTAG`, `CH340`, `CP210x`, `FTDI`, ...).
- **Tự làm mới khi cắm/rút USB** (`WM_DEVICECHANGE`), kèm trạng thái cổng (Sẵn sàng / Đang bận) và nút **Làm mới (`F5`)**.
- **Chọn Baud Rate linh hoạt**: danh sách chuẩn (`9600` → `2000000`), nhập tay bất kỳ giá trị `300..4000000`, và 4 nút chọn nhanh (`115200`, `230400`, `74880`, `921600`).
- **3 công cụ Serial Monitor**:
  1. **`Native Console (Tích hợp)`** (`SerialMonitorConsole.exe`) — mặc định, 0 dependency, bộ đệm 64 KB hỗ trợ **paste chuỗi dài 16 KB+**, UTF-8/ANSI, `Ctrl+C` hoặc `Ctrl+]` thoát sạch.
  2. **`pyserial miniterm`** — tự tìm `python.exe` của ESP-IDF venv hoặc `PATH`.
  3. **`arduino-cli monitor`** — tự tìm `arduino-cli.exe`.
- **Mở nhiều cửa sổ terminal song song** (rất tiện khi xem cùng lúc `ESP32-C3 TX @ 115200` và `ESP8266EX RX @ 230400`).
- **Quản lý phiên đang mở**: theo dõi thời gian chạy, đóng từng phiên hoặc **Đóng tất cả** để giải phóng cổng COM trước khi nạp firmware.
- **Lưu cấu hình tự động** tại `%APPDATA%\DSAdSerialMonitor\settings.ini`.

## Cách chạy
Mở trực tiếp file đã biên dịch:
```powershell
.\tools\serial_monitor_app\bin\SerialMonitorApp.exe
```

## Cách biên dịch lại (dùng `csc.exe` có sẵn trên Windows)
```powershell
.\tools\serial_monitor_app\build.ps1
```

## Các tham số CLI hỗ trợ (tiện cho tự động hóa / kiểm thử)
- **`SerialMonitorApp.exe`**:
  - `--self-test` — kiểm tra quét cổng COM, sinh lệnh terminal và lưu/đọc settings.
  - `--screenshot <file.png>` — xuất ảnh chụp giao diện hiện tại rồi thoát.
- **`SerialMonitorConsole.exe`**:
  - `--port <COMx> --baud <rate> [--eol LF|CRLF|CR] [--echo] [--raw] [--no-reset] [--title <text>] [--pidfile <path>]`
  - `--test-seconds <sec> [--test-send <text>] [--no-pause]` — chạy giới hạn thời gian để kiểm thử an toàn.
