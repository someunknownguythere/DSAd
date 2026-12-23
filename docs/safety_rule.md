# Quy tắc An toàn Điện & Phần cứng — Giao thức DSAd (`safety_rule.md`)

Tài liệu tổng hợp các rủi ro về điện học, giới hạn phần cứng ESP32, tranh chấp bus Half-Duplex và các quy tắc an toàn bắt buộc phải tuân thủ khi thiết kế và lập trình giao thức truyền thông 2 dây GPIO trực tiếp (không có linh kiện/điện trở bảo vệ ngoài).

---

## 1. Đặc tính điện trở nội & Giới hạn điện học ESP32

### 1.1. Hai loại điện trở cần phân biệt
- **Điện trở kéo nội (Internal Pull-up / Pull-down ~45 kΩ)**: **CÓ** trên cả 3 dòng (trừ một số chân ngoại lệ). Chỉ dùng để giữ mức logic nhàn rỗi (IDLE), không có tác dụng bảo vệ ngắn mạch.
- **Điện trở hạn dòng nối tiếp (Series current-limiting resistor)**: **KHÔNG CÓ** trên cả 3 dòng. Nội trở kênh dẫn MOSFET của chân GPIO (chỉ khoảng vài chục Ω ở mức lái mạnh) **không đủ bảo vệ** khi 2 chân Push-Pull đấu ngược mức nhau.

### 1.2. Giới hạn điện áp & dòng GPIO
- **Điện áp chân GPIO**: `-0.3V` đến `3.6V` (**tuyệt đối không chịu 5V**).
- **Ngưỡng logic CMOS**: `V_IL <= 0.825V`, `V_IH >= 2.475V` (vùng bất định: `0.825V` – `2.475V`).
- **Dòng tối đa tham khảo**:
  - **ESP32-WROOM-32 (v1)**: ~40 mA (khuyến nghị hoạt động thấp hơn nhiều).
  - **ESP32-S3 / ESP32-C3**: ~40 mA source / **~28 mA sink** (thấp hơn ESP32 cũ).

### 1.3. So sánh ngoại lệ chân giữa 3 dòng ESP32

| Bo mạch / Chip | Pull-up / Pull-down nội | Chân KHÔNG có pull / CẤM dùng | Strapping Pins nguy hiểm lúc Reset | Lưu ý riêng |
| :--- | :--- | :--- | :--- | :--- |
| **ESP32-WROOM-32 (v1)** *(mục tiêu đề bài)* | Có (~45 kΩ) trên hầu hết GPIO | • `GPIO 34–39`: **Input-only, KHÔNG có pull-up/down**<br>• `GPIO 6–11`: SPI Flash nội (**cấm dùng**) | • **`GPIO 12`**: chọn áp Flash (3.3V/1.8V) — bị kéo `HIGH` lúc boot sẽ **lỗi boot**<br>• `GPIO 0, 2, 5, 15`: ảnh hưởng boot/nạp code | 2 nhân (đúng yêu cầu). `GPIO 1, 3` nối chip USB-UART; `GPIO 2` thường có LED onboard. |
| **ESP32-S3** | Có (~45 kΩ) trên hầu hết GPIO (2 chiều) | • `GPIO 26–32`: SPI Flash nội<br>• `GPIO 33–37`: Octal Flash/PSRAM (bản R8/N16R8)<br>• `GPIO 19, 20`: USB native D-/D+ | • **`GPIO 45`**: chọn áp `VDD_SPI` — kéo `HIGH` lúc boot sẽ **treo boot**<br>• `GPIO 0, 3, 46` | 2 nhân. Dòng sink tối đa thấp hơn (~28 mA). |
| **ESP32-C3 Mini** | Có (~45 kΩ) trên các GPIO chuẩn | • `GPIO 12–17`: SPI Flash nội<br>• `GPIO 18, 19`: USB Serial/JTAG D-/D+ | • **`GPIO 2, 8, 9`**: kéo sai mức lúc reset sẽ treo boot hoặc vào Download mode | **Chỉ 1 nhân (Single-core)** — chỉ tham khảo, **không đạt** yêu cầu đề bài. `GPIO 8` thường gắn LED onboard. |

---

## 2. Ma trận điện học khi 2 bên cùng kéo 1 dây

| Bên A | Bên B | Hiện tượng điện học | Mức độ nguy hiểm |
| :--- | :--- | :--- | :--- |
| **Push-Pull `HIGH`** (3.3V) | **Push-Pull `LOW`** (0V) | **Ngắn mạch trực tiếp** 3.3V xuống GND qua MOSFET. Áp lơ lửng ~1.2–2.0V, dòng có thể vượt 40–100+ mA. | **Rất nguy hiểm**: Brownout Reset, nóng/hỏng vĩnh viễn chân GPIO. |
| **Push-Pull `HIGH`** | **Open-Drain `LOW`** | PMOS bên A đấu thẳng xuống NMOS bên B (tương tự ngắn mạch trên). | **Rất nguy hiểm** (ngắn mạch một chiều). |
| **Push-Pull `HIGH/LOW`** | **Push-Pull cùng mức** | Chưa đoản mạch ngay nhưng không đọc được nhau; khoảnh khắc 1 bên đổi bit sẽ **thành ngắn mạch**. | **Nguy hiểm tiềm ẩn** (lỗi logic + nguy cơ chập). |
| **Open-Drain `LOW`** | **Open-Drain `LOW`** | Wired-AND: cùng kéo xuống GND, không có dòng ngắn mạch. Chỉ bị dính mức `0` khi còn ≥ 1 bên kéo. | **An toàn điện** *(nhưng cạnh lên qua pull-up nội ~45 kΩ chậm trên dây dài)*. |
| **`INPUT` + Pull-up nội** | **`INPUT` + Pull-down nội** | Hai điện trở ~45 kΩ chia áp về **~1.65V** — đúng vùng bất định CMOS, đọc `0`/`1` loạn xạ, sinh `Wake` giả. | **An toàn phần cứng, hỏng logic & nhiễu cao**. |
| **`INPUT` + Pull-up nội** | **`INPUT` + Pull-up nội** | Hai điện trở song song (~22.5 kΩ lên 3.3V), giữ mức IDLE `1` vững. | **An toàn — trạng thái IDLE chuẩn**. |
| **Push-Pull `OUTPUT`** | **`INPUT` + Pull-up/down nội** | Dòng qua điện trở nội chỉ ~73 µA (`3.3V / 45 kΩ`). | **An toàn** (trạng thái truyền bình thường). |

---

## 3. Các Edge Case nguy hiểm về Điện & Giao thức Half-Duplex

### 3.1. Bus Contention (Tranh chấp `OUTPUT` trên cùng 1 dây)
7 kịch bản thực tế dễ gây chập `Push-Pull` đấu `Push-Pull`:
1. **Boot / Init Race giữa Core 0 và Core 1**: Một task cấu hình xong sớm và bật `OUTPUT` phát `Wake` khi task kia chưa đặt chân về `INPUT` (hoặc chân còn ở trạng thái mặc định của ROM bootloader).
2. **Turnaround Overlap (Đổi chiều quá gấp)**: Rx vừa nhận xong bit cuối liền bật `OUTPUT` trả ACK trong khi Tx bị ngắt FreeRTOS trễ vài µs chưa kịp trả chân về `INPUT` (hoặc do trễ RC trên dây dài).
3. **Late ACK Collision**: Tx hết `ACK_TIMEOUT` bật `OUTPUT` phát lại đúng lúc Rx vừa tính xong CRC và bật `OUTPUT` trả ACK cho gói trước.
4. **Wake / Reconnect Collision**: Sau timeout/mất kết nối, nếu cả 2 bên đều tự phát gói dò/đồng bộ thay vì giữ vai trò Master–Slave nghiêm ngặt → có thể cùng bật `OUTPUT`.
5. **Mode / Baud Desync**: Tx đang gửi frame chậm nhưng Rx đang ở tốc độ nhanh tưởng đã hết frame → Rx bật `OUTPUT` trả NACK ngay giữa lúc Tx vẫn đang phát.
6. **Stuck Output Bug (Thoát hàm sớm)**: Hàm phát gặp lỗi (`return` sớm) mà quên trả chân về `INPUT`, khiến chân kẹt ở `OUTPUT` mãi mãi.
7. **False EOP / Framing Error do nhiễu hoặc hot-plug**: Rx hiểu nhầm nhiễu rác là kết thúc gói hợp lệ và tự bật `OUTPUT` phản hồi khi Tx đang phát thật.

### 3.2. Glitch khi chuyển `INPUT` → `OUTPUT`
- Trên ESP32, nếu bật chế độ `OUTPUT` (`GPIO.enable_w1ts`) trước khi ghi mức logic mong muốn vào thanh ghi output (`GPIO.out_w1ts` / `w1tc`), chân có thể phát ra xung gai theo giá trị cũ → gây `Start`/`Wake` giả ở đầu kia.

### 3.3. Overshoot / Undershoot & Ringing trên dây dài
- Cạnh xung ESP32 rất sắc (~2–5 ns). Ở mức lái mạnh (`GPIO_DRIVE_CAP_2/3`) trên dây dài không phối hợp trở kháng, sóng phản xạ ở đầu hở mạch có thể **vọt lên > 4.5V (overshoot)** và **tụt xuống < -1V (undershoot)** trong vài chục ns.
- Diode kẹp ESD nội phải xả dòng liên tục → bơm nhiễu vào VDD/GND nội bộ, gây lỗi logic hàng loạt hoặc rủi ro latch-up.

### 3.4. Đấu nhầm Strapping Pin, USB-UART & LED onboard
- Nối dây giữa 2 chân có mức pull mặc định lúc Reset ngược nhau (ví dụ `GPIO 12` pull-down với `GPIO 14`/`GPIO 5` pull-up trên WROOM-32) → đổi áp Flash sang 1.8V, **treo boot**.
- Kéo chân `BOOT` (`GPIO 0` trên WROOM/S3, `GPIO 9` trên C3) xuống `LOW` lúc reset → rơi vào Download mode.
- Dùng `GPIO 1 (TX0)` / `GPIO 3 (RX0)` trên WROOM-32 DevKit → tranh chấp trực tiếp với chip cầu **CP2102/CH340**.
- Dùng chân có **LED onboard** (`GPIO 2` WROOM-32, `GPIO 8` C3 SuperMini, `GPIO 48` S3) → tải LED làm sụt mức IDLE và méo sóng dây dài.

### 3.5. ESD, Nhiễu cảm ứng & Back-powering
- **ESD & nhiễu dây dài**: Dây dài như ăng-ten thu nhiễu 50Hz/nguồn xung và dễ nhận tĩnh điện khi rút/cắm bằng tay (hot-plug) vì không có TVS/điện trở bảo vệ ngoài. Tránh đặt dây sát nguồn AC 220V hoặc adapter công suất lớn; xả tĩnh điện tay trước khi thao tác liên tục.
- **Back-powering (nếu test trên 2 bo rời nhau)**: Bo A cấp nguồn (`HIGH` 3.3V) nối sang Bo B tắt nguồn (0V) → dòng chạy qua diode ESD nội của Bo B nuôi ngược đường 3.3V, dễ cháy diode hoặc treo chip. *(Không xảy ra khi dùng chung 1 bo ESP32-WROOM-32 theo đúng yêu cầu đề bài).*

### 3.6. Lỗi logic khác khi dùng Giả vi sai (nếu cân nhắc)
- **Chập trực tiếp 2 dây `D+` và `D-` trần**: Vì Tx luôn lái 2 chân ngược mức (3.3V vs 0V) không có điện trở hạn dòng → chập 2 dây sẽ gây ngắn mạch trực tiếp giữa 2 chân GPIO.

---

## 4. Quy tắc an toàn bắt buộc khi triển khai (Checklist)

- [ ] **Chọn chân GPIO sạch trên ESP32-WROOM-32** (tránh `0, 1, 2, 3, 5, 6–11, 12, 15, 34–39`):
  - Danh sách ưu tiên (2 chiều, có pull-up/down nội): `GPIO 16, 17, 18, 19, 21, 22, 23, 25, 26, 27, 32, 33`.
  - Khuyến nghị chọn cùng bank `GPIO 0..31` để thao tác thanh ghi đồng thời, ví dụ: **Tx: `GPIO 18, 19`** nối sang **Rx: `GPIO 25, 26`** (hoặc `21, 22` nếu không dùng I2C).
- [ ] **Một chuẩn IDLE duy nhất**: Khi không phát (lúc boot, chờ `Wake`, timeout, kết thúc frame), **cả 2 bên luôn ở `INPUT + PULL-UP`**. Cấm một bên dùng `PULL-DOWN` đấu với bên kia `PULL-UP`.
- [ ] **Tránh Glitch khi bật `OUTPUT`**: Luôn **ghi mức IDLE (`1`) vào `GPIO.out_w1ts` TRƯỚC** khi bật `GPIO.enable_w1ts`.
- [ ] **Không bao giờ kẹt `OUTPUT`**: Mọi hàm/nhánh code có bật `OUTPUT` đều phải có cấu trúc đảm bảo trả chân về `INPUT + PULL-UP` trước khi thoát (kể cả khi lỗi/timeout).
- [ ] **An toàn lúc khởi động**: Đồng bộ bước khởi tạo (hoặc trễ an toàn ngắn sau khi cả 2 task đã đặt chân về `INPUT + PULL-UP`) trước khi Tx phát `Wake`.
- [ ] **Break-before-Make + Guard Time**: Bên đang phát luôn chuyển về `INPUT` trước → chờ khoảng **guard time** rõ ràng (vài µs, lớn hơn trễ RC + jitter) → bên kia mới được phép bật `OUTPUT`.
- [ ] **Mô hình Master–Slave nghiêm ngặt**:
  - Chỉ **Tx (Master)** được chủ động phát dữ liệu và phát tín hiệu phục hồi (`Wake`/Probe).
  - **Rx (Slave)** chỉ bật `OUTPUT` khi đã nhận **trọn vẹn frame hợp lệ** yêu cầu phản hồi (không phản hồi với nhiễu rác).
- [ ] **Chống Late ACK Collision**:
  - `T_ack_timeout` phía Tx phải lớn hơn rõ rệt tổng thời gian xử lý xấu nhất của Rx + thời lượng ACK + margin.
  - Phía Rx kiểm tra **deadline** trước khi bật `OUTPUT`: nếu đã quá ngưỡng an toàn thì **hủy gửi ACK**, nhường Tx timeout phát lại.
- [ ] **Auto-Fallback chống lệch cấu hình**: Nếu đổi mode/tốc độ mà mất liên lạc quá `T_fallback`, cả 2 bên tự quay về **Base Profile** chậm/an toàn nhất để bắt tay lại.
- [ ] **Giới hạn Drive Strength khi debug & trên dây dài**:
  - Dùng `gpio_set_drive_capability(pin, GPIO_DRIVE_CAP_0)` (~5 mA) khi mới debug để tăng nội trở MOSFET, giảm dòng đỉnh nếu lỡ bug tranh chấp bus.
  - Trên dây dài, ưu tiên `GPIO_DRIVE_CAP_0` hoặc `CAP_1` để làm mềm cạnh xung, cắt mạnh overshoot/undershoot và ringing.
- [ ] **Bảo vệ chống Watchdog khi polling**: Dùng GPIO interrupt đánh thức ở trạng thái chờ `Wake`, tránh tắt ngắt quá lâu (IWDT) ở tốc độ chậm trên dây rất dài.
