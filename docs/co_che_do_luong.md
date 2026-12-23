# Cơ chế đo lường kết quả DSAd (Throughput & Packet Drop Rate)

## 1. Nguyên tắc chung & Bối cảnh

- Cơ chế đo lường được **tích hợp trực tiếp trong Rx Task** (bên nhận).
- **Độc lập hoàn toàn với Tx Task**: không chia sẻ buffer payload hay biến trạng thái truyền qua RAM giữa hai nhân, đảm bảo số liệu khách quan như hai thiết bị rời giao tiếp qua dây dẫn vật lý.
- Dùng bộ đếm thời gian phần cứng `esp_timer_get_time()` (độ phân giải 1 µs) để bấm giờ.
- Áp dụng cho giao thức **2 dây Pure Data-Strobe (D-S) Half-Duplex** (xem [protocol_design.md](file:///c:/workspace/project_tf_protocol/docs/protocol_design.md)).

## 2. Các mốc thời gian đo

Trong mỗi phiên truyền, Rx ghi nhận 3 mốc thời gian:

| Mốc | Thời điểm ghi nhận | Vai trò |
| :--- | :--- | :--- |
| `t_wake` | Ngay sau khi Rx xác nhận `Wake` hợp lệ và nhận `CTRL_SYNC` của phiên mới | Bắt đầu phiên đo |
| `t_data_start` *(phụ)* | Khi bắt đầu nhận gói dữ liệu đầu tiên | Tách riêng thời gian mở kênh/bắt tay |
| `t_end` | Khi hoàn thành kiểm tra `CRC-16` cho gói `DATA_EOF` cuối cùng của payload *(không sửa nếu bị gửi lại)* | Kết thúc phiên đo |

## 3. Các chỉ số & Công thức tính

### 3.1. Thông lượng (Throughput / Goodput)

- **Effective Goodput** *(chỉ số chính)*: Tính cả thời gian mở giao thức, thích nghi, truyền tải, gửi lại (nếu có) và kiểm tra CRC.

  $$\text{Effective Goodput (bps)} = \frac{\text{valid\_unique\_payload\_bytes} \times 8}{t_{\text{end}} - t_{\text{wake}}}$$

- **Steady-State Goodput** *(chỉ số phụ)*: Tốc độ hữu ích riêng trong giai đoạn truyền dữ liệu.

  $$\text{Steady-State Goodput (bps)} = \frac{\text{valid\_unique\_payload\_bytes} \times 8}{t_{\text{end}} - t_{\text{data\_start}}}$$

- **Setup / Handshake Time** *(chỉ số phụ)*: Chi phí thời gian mở giao thức ban đầu.

  $$T_{\text{setup}} = t_{\text{data\_start}} - t_{\text{wake}}$$

### 3.2. Tỉ lệ mất gói (Packet Drop Rate — PDR)

*(Đã đồng bộ theo mục `D` trong [design_review.md](file:///c:/workspace/project_tf_protocol/docs/design_review.md): khung `DATA` không còn mang `phy_frame_id` để giữ header gọn 2 byte.)*

- **Tầng Link — Raw PDR**: Sau khi Rx đã chốt `t_end` và gửi `ACK` cuối của `DATA_EOF`, Tx gửi riêng 1 gói điều khiển **`CTRL_STATS`** ở **`R_old`** (nằm gọn trong cửa sổ `RX_EOF_LINGER = 10 ms`, tối đa `4.24 ms` ở `RATE 0`, và nằm ngoài cửa sổ đo `t_wake .. t_end`) mang `total_tx_frames` (tổng số frame vật lý `DATA`/`DATA_EOF` đã phát, gồm cả gửi lại) và `global_crc32`. Từ đó Rx tính:

  $$\text{sync\_miss} = \text{total\_tx\_frames} - \text{rx\_valid} - \text{rx\_crc\_err} - \text{rx\_phy\_err}$$

  $$\text{Raw PDR} = 1 - \frac{\text{rx\_valid}}{\text{total\_tx\_frames}}$$

  Trong đó:
  - `rx_valid`: tổng số frame `DATA`/`DATA_EOF` nhận được và vượt qua `CRC-16` (gồm cả frame trùng nếu có).
  - `rx_crc_err`: số frame thu đủ byte nhưng sai `CRC-16`.
  - `rx_phy_err`: số frame lỗi tầng PHY (`err_ds_violation + err_bit_timeout + err_bad_len + err_bad_stop + err_glitch_flood`).
  - `sync_miss`: số frame Tx đã phát nhưng Rx không nhận diện được đầu khung (`SOF`).

- **Tầng Ứng dụng — App Packet Loss & Retransmission Rate** *(khi bật ARQ)*:
  - **App Packet Loss**: tỉ lệ byte/gói dữ liệu gốc bị mất hẳn sau khi kết thúc phiên (mục tiêu: **0%** khi đường truyền hoạt động bình thường).
  - **Retransmission Rate**: `1 - (unique_packets_ok / total_tx_frames)`.

## 4. Xác minh toàn vẹn dữ liệu nhị phân

- Sử dụng **bộ sinh payload xác định theo byte `offset`** (ví dụ `xorshift32(SEED ^ offset)`): Tx và Rx cùng sinh nội dung từ vị trí byte trong luồng mà không dùng chung buffer bộ nhớ — đảm bảo vẫn khớp tuyệt đối khi `max_payload` thay đổi động (`16 B ↔ 32 B ↔ 64 B`) hoặc khi re-slice về `16 B` ở `RATE 0`.
- Hỗ trợ các mẫu kiểm thử nhị phân để kiểm tra mọi trường hợp đường truyền:
  - `PRBS` (giả ngẫu nhiên, mô phỏng dữ liệu nhị phân thực tế).
  - `0x00` và `0xFF` (giữ mức dữ liệu dài — kiểm tra thêm hiệu quả đồng bộ của Data-Strobe).
  - `0x55` / `0xAA` (chuyển mức tần số cao nhất, kiểm tra suy hao dây dài).
- Đối chiếu **thứ tự gói** (`SEQ`), **tổng kích thước dữ liệu** (`valid_unique_payload_bytes == total_bytes`) và **`CRC-32` cộng dồn toàn phiên** (từ `CTRL_STATS`) để xác nhận chính xác 100% nội dung, kích thước và thứ tự.

## 5. Lưu ý kỹ thuật khi triển khai trên ESP-IDF

- Lưu thống kê vào một struct nhẹ trong RAM (đồng bộ với [protocol_spec_modules.md](file:///c:/workspace/project_tf_protocol/docs/protocol_spec_modules.md)):

  ```c
  typedef struct {
      int64_t  t_wake_us;
      int64_t  t_data_start_us;
      int64_t  t_end_us;
      uint32_t rx_valid;
      uint32_t rx_crc_err;
      uint32_t err_ds_violation;
      uint32_t err_bit_timeout;
      uint32_t err_bad_len;
      uint32_t err_bad_stop;
      uint32_t err_glitch_flood;
      uint32_t err_glitch_total;
      uint32_t unique_packets_ok;
      uint32_t frames_dup;
      uint32_t frames_payload_err;
      uint32_t trial_reverts;
      uint32_t base_fallbacks;
      uint32_t rate_hist[DS_RATE_COUNT];
      uint64_t valid_unique_payload_bytes;
      uint32_t global_crc32;
  } ds_rx_stats_t;
  ```

- **Không gọi `ESP_LOGI` / `printf` trong vòng lặp nhận** vì I/O UART gây trễ và jitter lớn, làm sai lệch kết quả đo. Chỉ in kết quả sau khi đã chốt `t_end` và kết thúc `RX_EOF_LINGER` (hoặc khi hết timeout).
- **Cần có Session Timeout ở Rx (`2000 ms`)**: nếu đứt dây hoặc mất gói cuối khiến phiên không kết thúc được, Rx tự chốt trạng thái lỗi/thiếu gói (`INCOMPLETE`) và quay về trạng thái chờ `Wake` mới để phục hồi.
- **Chạy lặp lại thực nghiệm**: mỗi độ dài dây (từ 10 cm trở lên) nên đo lặp lại nhiều lần (ví dụ 3–5 lần) để báo cáo giá trị trung bình và độ lệch chuẩn.
