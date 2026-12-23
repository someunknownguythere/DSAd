# Rà soát thiết kế giao thức DSAd (Data Strobe Adaptive Transfer) — Điểm rút gọn & cải thiện

- **Ngày rà soát**: 2026-12-21
- **Phạm vi đối chiếu**:
  - [protocol_design.md](file:///c:/workspace/project_tf_protocol/docs/protocol_design.md)
  - [protocol_spec_modules.md](file:///c:/workspace/project_tf_protocol/docs/protocol_spec_modules.md)
  - [recovery_spec.md](file:///c:/workspace/project_tf_protocol/docs/recovery_spec.md)
  - [co_che_do_luong.md](file:///c:/workspace/project_tf_protocol/docs/co_che_do_luong.md)

---

## A. Lỗi cần sửa trước khi code

### A1. Tx đặt mốc thời gian cộng dồn sẽ làm bit bị co ngắn
- Hiện tại Tx tính mốc bit kế tiếp bằng `target += hold_cycles`. Nếu một ngắt làm Tx chậm 30 µs, các mốc phía sau đã trôi về quá khứ nên Tx phát dồn liền nhiều bit. Bit bị co ngắn hơn `20% T_hold` thì Rx bỏ sót.
- **Cách sửa**: tính mốc theo thời điểm ghi thực tế: `t_next = t_write_actual + hold_cycles`.
- Data-Strobe tự đồng bộ nên chịu được bit bị kéo dài (miễn dưới `T_bit_timeout`), chỉ không chịu được bit bị co ngắn.
- **Hệ quả**: phía Tx không bắt buộc phải khóa ngắt suốt cả khung. Chỉ phía Rx cần critical section khi lấy mẫu.

### A2. Tách bạch `Wake` với `SOF` khi Rx đang ở trạng thái chờ dữ liệu
- Ở `RX_WAIT_DATA`, xung `Wake` (`(0,0)` giữ 150 µs) sẽ bị bắt nhầm là `SOF`. Sau đó cả 2 dây cùng lên `(1,1)` thành `DS_VIOLATION`. Hậu quả vô hại nhưng lãng phí và làm bẩn thống kê lỗi.
- **Cách sửa**: bộ bắt `SOF` coi `(0,0)` kéo dài hơn `2 × T_hold` là `Wake` và xử lý riêng.

### A3. Định nghĩa `ERR_RATIO_PCT` đang không thống nhất
- [protocol_spec_modules.md](file:///c:/workspace/project_tf_protocol/docs/protocol_spec_modules.md) đưa ra 2 cách tính: chỉ đếm dây vừa đổi, hoặc đếm cả dây đứng yên. Cách thứ hai làm mẫu số `right` gần gấp đôi, nên ngưỡng `3% / 15%` sẽ cho kết quả khác hẳn.
- **Cách sửa**: chốt một cách duy nhất — `right` và `wrong` chỉ tính trên dây vừa đổi; mẫu sai trên dây đứng yên (xuyên âm) chỉ cộng vào `wrong`.
- **Lưu ý thêm**: với 3 mẫu (`VOTE_MODE = 11`), chỉ cần 1 mẫu sai đã là 50% của bit đó. Ngưỡng tăng/giảm tốc độ nên kiểm chứng lại riêng cho từng `VOTE_MODE`.

### A4. `RESYNC` gửi tới một Rx đã về IDLE chưa có hành vi định nghĩa
- **Kịch bản**: ở case D2, cả 4 lần `ACK` cuối đều mất, Rx đã về `RX_IDLE`. Tx chuyển sang `TX_RECOVER_BASE` và gửi `Wake + RESYNC`. Rx nhận `RESYNC` khi chưa có `HELLO` thì chưa có hướng xử lý.
- **Cách sửa**: gộp `HELLO` và `RESYNC` thành một lệnh duy nhất (xem mục **B1**).

---

## B. Rút gọn thiết kế

| # | Hiện tại | Đề xuất | Lợi ích |
| :---: | :--- | :--- | :--- |
| **B1** | 2 lệnh `CTRL_HELLO` và `CTRL_RESYNC`, thêm timeout bất đối xứng Tx `3000 ms` / Rx `2000 ms` | Gộp thành 1 lệnh **`CTRL_SYNC {session_id 8b, next_seq, total_bytes}`**. Rx so `session_id`: phiên mới thì reset, cùng phiên thì nối tiếp, phiên đã xong thì trả `ACK(DONE)` | Bỏ được quy tắc timeout bất đối xứng, sửa luôn **A4**, state machine ít nhánh hơn |
| **B2** | `RATE_CFG` mang cả `VOTE_MODE` (2 bit) và `DRIVE_LOW` (1 bit) | Hai giá trị này đều tra được từ `RATE_ID` qua bảng chung, nên bỏ khỏi khung | Dư ra 3 bit để mở rộng `LEN` (xem **C1**); bớt một loại lỗi "cấu hình lệch nhau" |
| **B3** | `ACK` có `CUR_RATE_ECHO` (4 bit) | Tx giải mã được `ACK` ở `R_new` thì đã ngầm chứng minh hai bên cùng tốc độ, echo là thừa. Có thể gói `ACK` còn **1 byte + CRC-8** (`ACK_SEQ`, `DUP`, `GLITCH`, mức chất lượng 5 bit) | `ACK` giảm từ 26 xuống 18 transitions |
| **B4** | Ở `RATE 0..5` tách critical section theo từng byte để tránh IWDT | IWDT mặc định là 300 ms, khung dài nhất chỉ 6.48 ms nên không chạm. Sau khi sửa **A1**, Tx chịu được ngắt. Chỉ cần: Rx bọc nguyên khung, Tx không cần bọc | Bỏ cờ `whole_frame_crit` và nhánh code theo tốc độ |
| **B5** | Bảng timeout chỉ kiểm bằng tay | Thêm 1 vòng `assert` ở Stage 0 kiểm 4 bất đẳng thức an toàn cho mọi `RATE_ID` | Sửa số liệu không sợ vô tình phá an toàn bus |

---

## C. Cải thiện hiệu năng (Goodput)

### C1. Mở rộng payload tối đa (nút thắt lớn nhất)
Data-Strobe tự đồng bộ từng bit, không bị trôi pha, nên khung dài hơn không có rủi ro timing. Ước lượng ở `RATE 11`:

| Payload | 1 vòng DATA + ACK + guard | Goodput ước tính | Hiệu suất |
| :---: | :---: | :---: | :---: |
| 16 B (hiện tại) | ~148 µs | ~0.86 Mbps | ~52% |
| 32 B | ~225 µs | ~1.14 Mbps | ~68% |
| 64 B | ~378 µs | ~1.35 Mbps | ~81% |

- CRC-16 vẫn giữ HD=4 tới khoảng 4 KB nên không cần đổi mã kiểm lỗi.
- **Đề xuất**: payload tối đa thay đổi theo tốc độ (ví dụ 16 B cho dây dài và tối đa 64 B cho dây ngắn), dùng 3 bit dư từ **B2** để mở rộng `LEN`.

### C2. Timeout theo từng `RATE_ID`
- Ở `RATE 11`, mỗi lần retry phải chờ `1700 µs`, tương đương khoảng 11 vòng truyền. Chỉ 1% gói lỗi đã làm mất khoảng 10% goodput.
- **Đề xuất**: giữ nguyên các giá trị hiện tại cho `RATE 0`, và tính sẵn cột timeout riêng cho từng tốc độ trong `ds_rate_profile_t`. Code vẫn chỉ tra bảng, độ phức tạp gần như không tăng, và **B5** sẽ tự kiểm chứng an toàn.

### C3. Tăng tốc giai đoạn leo bậc (cải thiện Effective Goodput)
- Vì Effective Goodput đo từ `t_wake`, leo từ `RATE 0` lên `RATE 11` với `K_up = 2` cần khoảng 22 gói đầu ở tốc độ thấp — chiếm tỉ trọng lớn với phiên truyền nhỏ.
- **Đề xuất** (chọn một hoặc kết hợp):
  - Khi khởi động và tỉ lệ lỗi bằng 0, cho phép nhảy `+2` bậc (kiểu slow-start của TCP).
  - Tx nhớ tốc độ tốt gần nhất của phiên trước và thử bắt đầu từ đó; nếu fail thì rơi về `RATE 0` như cũ.

### C4. Nới ngưỡng cờ `GLITCH_WARN`
- Hiện tại chỉ 1 gai nhiễu đã chặn tăng tốc. Trên dây dài có nhiễu EMI rải rác, cờ này có thể khóa tốc độ mãi.
- **Đề xuất**: đổi thành ngưỡng đếm, ví dụ từ `2` glitch/khung trở lên mới chặn.

---

## D. Điểm lệch giữa các tài liệu

- [co_che_do_luong.md](file:///c:/workspace/project_tf_protocol/docs/co_che_do_luong.md) vẫn tính Raw PDR qua trường `phy_frame_id` trong header, nhưng khung truyền hiện tại không còn trường này → cần đổi sang lấy `total_tx_frames` từ gói `CTRL_STATS` (hoặc từ `CTRL_SYNC` nếu áp dụng **B1**).
- [recovery_spec.md](file:///c:/workspace/project_tf_protocol/docs/recovery_spec.md) thêm mới `IDLE_QUALIFY`, `T_tx_session_abort_ms`, chu kỳ `RESYNC` `100 ms` và `DS_ERR_LINK_LOST`, nhưng chưa có trong [protocol_design.md](file:///c:/workspace/project_tf_protocol/docs/protocol_design.md) và enum `ds_err_t` của [protocol_spec_modules.md](file:///c:/workspace/project_tf_protocol/docs/protocol_spec_modules.md).
- Quy tắc **không đổi tốc độ ở gói `DATA_EOF`** mới chỉ có trong [recovery_spec.md](file:///c:/workspace/project_tf_protocol/docs/recovery_spec.md), cần đưa vào tài liệu gốc.

---

## E. Khuyến nghị ưu tiên & Theo dõi trạng thái

| Mục | Tóm tắt | Ưu tiên | Trạng thái |
| :---: | :--- | :--- | :---: |
| **A1** | Tx dùng `t_next = t_write_actual + hold_cycles` | Làm ngay | Đã áp dụng |
| **A2** | Phân biệt `Wake` (`(0,0) >= 80 µs`) với `SOF` (`DS_ERR_WAKE_DETECTED`) | Làm ngay | Đã áp dụng |
| **A3** | Chốt 1 cách tính `ERR_RATIO_PCT` (`right` chỉ dây đổi; xuyên âm cộng `wrong`) | Làm ngay | Đã áp dụng |
| **A4** | Xử lý `RESYNC` tới Rx đã về `IDLE` (qua `B1` + `DS_ATYPE_DONE`) | Làm ngay | Đã áp dụng |
| **B1** | Gộp `CTRL_HELLO` + `CTRL_RESYNC` thành `CTRL_SYNC` | Làm ngay | Đã áp dụng |
| **B2** | Bỏ `VOTE_MODE` & `DRIVE_LOW` khỏi `HDR1` (tra `DS_RATE_TABLE`) | Làm ngay | Đã áp dụng |
| **C1** | Mở rộng payload tối đa (`16 B` / `32 B` / `64 B` theo `RATE_ID`) | Làm ngay | Đã áp dụng |
| **B3** | Bỏ `CUR_RATE_ECHO`, thu gọn `ACK` còn 1 B + CRC-8 | Sau Stage 2 | Hoãn sau Stage 2 |
| **C2** | Tính sẵn timeout theo từng `RATE_ID` | Sau Stage 2 | Hoãn sau Stage 2 |
| **C3** | Slow-start `+2` bậc / nhớ rate tốt gần nhất | Sau Stage 2 | Hoãn sau Stage 2 |
| **B4** | Bỏ `whole_frame_crit`, chỉ Rx bọc critical section | Tùy chọn | Đã áp dụng |
| **B5** | `ds_config_verify_invariants()` kiểm 5 bất đẳng thức ở Stage 0 | Tùy chọn | Đã áp dụng |
| **C4** | Đổi `GLITCH_WARN` sang ngưỡng `>= 2` glitch/khung | Tùy chọn | Đã áp dụng |
| **D** | Đồng bộ lại các điểm lệch giữa 4 file tài liệu | Làm cùng đợt cập nhật | Đã áp dụng |


C2, C3 và B3 có thể áp dụng sau khi thực nghiệm với đường truyền thực tế