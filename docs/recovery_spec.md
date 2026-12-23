# Đặc tả Cơ chế Phục hồi & Xử lý Edge Cases — Giao thức DSAd (`recovery_spec.md`)

Tài liệu mô tả chi tiết cách **phát hiện, cô lập và tự động phục hồi** cho toàn bộ các tình huống lỗi (lỗi khung, bit slip, mất ACK, lỗi đổi baud rate, thả nối/đứt dây giữa chừng, contact bounce, false wake, boot race, watchdog) trong giao thức **DSAd (Data Strobe Adaptive Transfer protocol)** 2 dây bán song công trên **ESP32-WROOM-32** — đã đồng bộ các cải tiến **`A1–A4, B1, B2, B4, B5, C1, C4, D`** từ [design_review.md](file:///c:/workspace/project_tf_protocol/docs/design_review.md).

Tài liệu liên quan:
- Thiết kế tổng thể: [protocol_design.md](file:///c:/workspace/project_tf_protocol/docs/protocol_design.md)
- Đặc tả 8 module code: [protocol_spec_modules.md](file:///c:/workspace/project_tf_protocol/docs/protocol_spec_modules.md)
- Quy tắc an toàn điện & GPIO: [safety_rule.md](file:///c:/workspace/project_tf_protocol/docs/safety_rule.md)
- Cơ chế đo lường: [co_che_do_luong.md](file:///c:/workspace/project_tf_protocol/docs/co_che_do_luong.md)
- Nhật ký rà soát: [design_review.md](file:///c:/workspace/project_tf_protocol/docs/design_review.md)

---

## 1. Nguyên tắc phục hồi cốt lõi (Recovery Invariants)

### 1.1. Ba bất biến tuyệt đối
1. **An toàn phần cứng ưu tiên số 1**: Trong mọi nhánh lỗi hoặc timeout, cả Tx và Rx đều quay về **`INPUT + PULL-UP`** (single-exit `cleanup:`). Rx **im lặng hoàn toàn** khi nhận sai khung (không phát NACK) để triệt tiêu nguy cơ tranh chấp bus (`Push-Pull` đấu `Push-Pull`).
2. **Hội tụ về điểm neo duy nhất**:
   - Mọi lỗi cục bộ không tự giải quyết được sau `MAX_RETRIES = 3` đều hội tụ về **`RATE 0` (Base Mode, `T_hold = 40 µs`, `N = 9`, `DRIVE_LOW = 1`, `max_payload = 16 B`)**.
   - Mọi lỗi đứt kết nối kéo dài quá timeout phiên đều hội tụ sạch về **`TX_IDLE` / `RX_IDLE`**.
3. **Toàn vẹn dữ liệu tuyệt đối**: Với mọi lỗi có phục hồi thành công, luồng dữ liệu ứng dụng đảm bảo **0 byte mất, 0 byte lặp, đúng thứ tự** (nhờ 1-bit `SEQ` + `DUP_FLAG` + `CRC-16` + `global_crc32`). Riêng gói `DATA_EOF`, nếu bị gửi lại thì Rx **không sửa `t_end_us`**.

### 1.2. Bốn quy tắc gia cố phục hồi
1. **`IDLE_QUALIFY` (`T_idle_rearm`) sau mọi lỗi khung**:
   - Sau mọi lỗi khung (`DS_ERR_BAD_CRC`, `DS_ERR_DS_VIOLATION`, `DS_ERR_TIMEOUT_BIT`, `DS_ERR_BAD_LEN`, `DS_ERR_GLITCH_FLOOD`, `DS_ERR_TIMEOUT_STOP`), Rx bắt buộc phải thấy đường dây giữ mức **`IDLE = (1, 1)` liên tục tối thiểu `min(80 µs, 2 × T_hold(R_old))`** rồi mới mở lại bộ bắt `SOF`.
   - *Mục đích*: Tránh bắt nhầm phần đuôi của gói `DATA` đang phát dở làm `SOF` giả.
2. **Không đổi tốc độ ở gói cuối `DATA_EOF`**:
   - Tx luôn đặt **`HDR1.RATE_ID = R_old`** khi gửi gói có `TYPE = DS_TYPE_DATA_EOF`.
3. **Định danh phiên `session_id` trong `CTRL_SYNC` (`B1, A4`)**:
   - Thay thế việc tách `CTRL_HELLO` / `CTRL_RESYNC` bằng 1 lệnh duy nhất **`CTRL_SYNC {session_id, pattern_id, tx_seq, total_bytes}`**.
   - Nhờ `session_id`, Rx luôn biết chính xác đây là phiên mới (reset), nối tiếp phiên (trả `expected_seq`), hay phiên đã hoàn tất (trả `ATYPE = DS_ATYPE_DONE`) — không bị lệch trạng thái khi `CTRL_SYNC` tới lúc Rx đã về `RX_IDLE`.
   - Vẫn giữ **`T_tx_session_abort = 3000 ms`** (> `T_rx_session_timeout = 2000 ms`) như giới hạn hủy phiên hữu hạn phía Tx khi đứt dây hẳn (trả `DS_ERR_LINK_LOST`).
4. **Quy tắc an toàn Re-slice khi phục hồi về `RATE 0` (`C1`)**:
   - Khi **retry trên cùng `R_old`**: Tx gửi lại đúng gói cũ (`last_sent_len`).
   - Khi **phục hồi về `RATE 0`** (do `max_payload` giảm từ `32/64 B` về `16 B`): Rx trả `CTRL_ACK(ack_seq = expected_seq)`.
     - Nếu `ack_seq != tx_cur_seq`: gói `last_sent_len` trước đó đã được Rx nhận OK (chỉ mất `ACK`) → Tx commit `offset += last_sent_len` và đảo `tx_cur_seq`.
     - Nếu `ack_seq == tx_cur_seq`: giữ nguyên `offset`.
     - Sau đó Tx mới cắt gói mới từ `offset` với kích thước tối đa **`16 B`** của `RATE 0` (bộ sinh payload xác định theo byte **`offset`**). → **0 byte mất, 0 byte lặp**!

---

## 2. Nhóm A — Phục hồi lỗi khung & tầng PHY (Framing / Bit-level)

### Case A1: `DATA` hỏng `CRC-16` / `DS_VIOLATION` / `BAD_LEN` / `GLITCH_FLOOD` *(không đổi tốc độ)*
- **Phát hiện**: Rx bắt trong `ds_phy_recv_raw()` hoặc sau khi kiểm tra `CRC-16` (`DS_ERR_BAD_CRC`).
- **Phục hồi**:
  1. Rx tăng bộ đếm lỗi tương ứng, **im lặng không phát `ACK`**, chạy **`IDLE_QUALIFY` (`min(80 µs, 2 × T_hold)`)**.
  2. Tx đợi hết **`T_tx_ack_timeout (500 µs)`** → gọi `ds_adapt_on_timeout()`.
  3. Tx đợi đến đủ **`T_tx_retry_wait_same (1700 µs)`** tính từ cuối `STOP` của `DATA`, rồi phát lại đúng gói cũ (`last_sent_len`, `SEQ` cũ, `RETRY = 1`, `RATE_ID = R_old`).
- **Hệ quả dữ liệu**: **0 mất, 0 lặp**.

### Case A2: `Bit Slip` (Đếm dư hoặc sót bit) & `Wake` đến bất ngờ (`A2`)
- **Đếm dư / sót bit**: Rx bắt bằng `DS_ERR_TIMEOUT_STOP`, `DS_ERR_BAD_CRC`, hoặc `DS_ERR_TIMEOUT_BIT (200 µs)` → im lặng + `IDLE_QUALIFY` → Tx retry sau `1700 µs`.
- **`Wake` đến khi Rx đang chờ `SOF` (`A2`)**: nếu `(0,0)` giữ liên tục `>= 80 µs` (lớn hơn `SOF` dài nhất `40 µs` ở `RATE 0`), `ds_phy_recv_raw()` trả **`DS_ERR_WAKE_DETECTED`** (không tăng `DS_VIOLATION`); Rx lập tức hạ `R_old = 0` vào `RX_WAIT_SYNC` đón `CTRL_SYNC`.

### Case A3: Mất hoặc hỏng gói `ACK` *(không đổi tốc độ)*
- **Phát hiện**: Tx không thấy `SOF` trong `500 µs`, hoặc `ACK` lỗi `CRC-8` / `DS_VIOLATION` / `BAD_ECHO`.
- **Phục hồi**: Tx đợi `T_tx_retry_wait_same (1700 µs)` rồi phát lại gói cũ; Rx thấy trùng `SEQ` → **không** ghi lại payload / `global_crc32`, bật **`dup_flag = 1`** và trả lại `ACK(ack_seq = pkt.seq)`.
- **Hệ quả dữ liệu**: **0 mất, 0 lặp**.

### Case A4: Rx trễ deadline (`DEADLINE_MISS`)
- **Phát hiện**: Trước khi gọi `ds_hal_bus_acquire_tx()`, Rx thấy `(esp_timer_get_time() - t_frame_end_us) >= 400 µs`.
- **Phục hồi**: Rx **chủ động hủy không phát `ACK`**, giữ `INPUT + PULL-UP`, ghi trace `DEADLINE_MISS`. Tx timeout sau `500 µs` và retry như Case A3.
- **An toàn điện**: **0% Bus Contention**.

---

## 3. Nhóm B — Phục hồi lỗi đổi Baud Rate (Rate-Switch / Trial Recovery)

### Case B1: `DATA` tới Rx OK, nhưng `ACK` phát ở `R_new` bị mất / lỗi CRC

```text
Tx (R_old -> R_new): [DATA(seq=0, RATE_ID=R_new) ở R_old] -> [INPUT, chờ ACK ở R_new] ----(500µs TO)----(chờ tới 2600µs)----> [RETRY DATA(seq=0, RATE_ID=R_old) ở R_old]
                                                                 x (ACK hỏng/mất ở R_new)                                           ▲
Rx (R_old -> TRIAL): [Nhận DATA OK] -> [T_guard_rx] -> [ACK ở R_new] -> [Chờ SOF ở R_new: T_rx_commit=800µs] -> [Auto-Revert R_old] ┘
```

- **Phục hồi**: Rx hết `T_rx_commit (800 µs)` không thấy `SOF` → **Auto-Revert về `R_old`**, ghi trace `TRIAL_REVERT`. Tx timeout sau `500 µs`, hủy `R_new`, đặt `cooldown = 12`, đợi đủ `T_tx_retry_wait_switch (2600 µs)` rồi phát lại đúng gói cũ ở `R_old`.

### Case B2: `DATA` mang `RATE_ID = R_new` bị mất trước khi tới Rx
- Rx vẫn ở `R_old`. Tx chờ `2600 µs` → hủy `R_new`, đặt `cooldown = 12` → phát lại ở `R_old`.

### Case B3: `ACK` ở `R_new` tới Tx OK (Tx chốt `R_new`), nhưng `DATA` tiếp theo ở `R_new` bị lỗi / mất `SOF`
- Nếu Rx thấy `SOF` trong `800 µs` nhưng gói lỗi CRC → Rx **chốt `R_old = R_new`** rồi áp dụng Case A1.
- Nếu mất hẳn `SOF` trong `800 µs` → Rx lùi `R_old`, Tx thất bại đủ `MAX_RETRIES = 3` lần ở `R_new` → cả hai hội tụ về `RATE 0` qua **Case C1** (áp dụng **Quy tắc Re-slice** Mục 1.2 #4 → **0 mất, 0 lặp**).

```text
Nếu Rx bỏ lỡ SOF đầu ở R_new (Desync sau ACK OK):
Tx (R_new): [DATA #1 fail] [retry 1] [retry 2] [retry 3] -> [Nghỉ 65 ms] -> [RATE 0: Wake + CTRL_SYNC]
Rx (R_old): [Hết 800µs -> về R_old] ---- (im lặng chờ 50 ms) ----> [Hạ RATE 0] -> [Nhận CTRL_SYNC -> CTRL_ACK(expected_seq)]
                                                                                     (Re-slice 16 B, 0 mất / 0 lặp!)
```

---

## 4. Nhóm C — Phục hồi thả nối / đứt dây giữa chừng & đổi dây sống

### Case C1: Đứt cả 2 dây ngắn hạn (`< 2000 ms`) hoặc đổi nóng dây 10 cm → dây dài

```text
t = 0 ms       : Rút dây giữa phiên
t ≈ 0.2 ms     : Rx dính T_bit_timeout (200 µs) -> hủy khung, im lặng, IDLE_QUALIFY
t ≈ 10 ms      : Tx fail đủ 4 lần (1 gửi + 3 retry trên R_old) -> vào TX_RECOVER_BASE
t = 50 ms      : Rx hết T_rx_fallback_base -> hạ R_old = 0, vào RX_WAIT_BASE_RECOVERY (giữ expected_seq & stats!)
t = 75 ms      : Tx hết nghỉ T_tx_re_wake_delay (65 ms sau lần fail cuối) -> hạ R_old = 0
                 -> Tx lặp phát [Wake (150µs) + gap (200µs) + CTRL_SYNC] mỗi 100 ms ở RATE 0
t = cắm lại    : Contact bounce 5-20 ms bị lọc bởi debounce Wake (>=80µs) + CRC-16 + IDLE_QUALIFY
                 -> Rx nhận CTRL_SYNC (cùng session_id, !done) -> gửi CTRL_ACK(expected_seq, dup=1)
                 -> Tx đồng bộ offset theo ack_seq, cắt gói 16 B ở RATE 0 -> ds_adapt tự leo lại tốc độ tối ưu cho dây mới!
```

### Case C2: Đứt chỉ 1 trong 2 dây (`D` hoặc `S`)
- Dây đứt bị pull-up kéo cố định lên `1`. Đang giữa khung, Rx dính `T_bit_timeout (200 µs)` → ghi chẩn đoán **`DS_ERR_WIRE_OPEN_D`** hoặc **`DS_ERR_WIRE_OPEN_S`**.
- Đang chờ `Wake`/`SOF`: cả hai đều đòi hỏi `(0,0)` nên `(0,1)`/`(1,0)` **không bao giờ kích giả**.
- Cắm lại `< 2000 ms` → phục hồi theo **Case C1**; `> 2000 ms` → kết thúc sạch theo **Case C3**.

### Case C3: Đứt dây dài hạn (`> 2000 ms`)
- **Phía Rx**: Hết **`T_rx_session_timeout (2000 ms)`** ở `RATE 0` → chốt `DS_ERR_TIMEOUT_SESSION (INCOMPLETE)`, in thống kê + dump `g_rx_trace`, reset sạch về `RX_IDLE`.
- **Phía Tx**: Vẫn lặp `Wake + CTRL_SYNC` mỗi `100 ms` tới hết **`T_tx_session_abort (3000 ms)`** → trả **`DS_ERR_LINK_LOST`**, quay về `TX_IDLE`.
- Khi cắm lại dây sau đó: Tx mở phiên mới với `session_id` mới → bắt tay sạch 100%.

---

## 5. Nhóm D — Edge Cases Đầu phiên, Cuối phiên & Hệ thống ESP32

### Case D1: `False Wake` (Nhiễu EMI trên dây dài lúc IDLE)
- **Lớp 1 (PHY)**: GPIO ISR đánh thức từ `RX_IDLE`, debounce `(0,0)` liên tục ≥ **`80 µs`** rồi lên `(1,1)`. Gai ngắn bị bỏ qua ngay, không ghi `t_wake_cand`.
- **Lớp 2 (Protocol)**: Nếu lọt qua `80 µs`, Rx vào `RX_WAIT_SYNC` chờ `CTRL_SYNC` tối đa **`DS_T_SYNC_WAIT_MS (100 ms)`**. Hết hạn → hủy `t_wake_cand`, ghi trace `FALSE_WAKE`, về `RX_IDLE`.

### Case D2: Mất `ACK` cuối của gói `DATA_EOF` *(đã sửa triệt để `A4` bằng `B1`)*
- Ngay khi `CRC-16` của gói `DATA_EOF` hợp lệ: Rx **chốt `t_end_us`**, đặt `last_session_done = 1`, gửi `ACK` cuối (giữ `R_old`), vào **`RX_EOF_LINGER (10 ms)`**.
  - Nếu nhận lại `DATA_EOF` trùng `SEQ` trong `10 ms` → gửi lại `ACK(dup=1)` (không sửa `t_end_us`).
  - **Nếu cả 4 lần `DATA_EOF` đều mất `ACK`** (Rx đã hết `10 ms` về `RX_IDLE`, sau `65 ms` Tx gửi `Wake + CTRL_SYNC` cùng `session_id`): Rx nhận ra `session_id == last_session_id && last_session_done == 1` → trả **`ACK(ATYPE = DS_ATYPE_DONE)`** để Tx kết thúc sạch ngay lập tức (`TX_DONE`), không lặp vô ích tới `3000 ms`!

### Case D3: Boot / Init Race giữa Core 0 (Tx) và Core 1 (Rx)
- Cả 2 task gọi `ds_hal_port_init()` (`INPUT + PULL-UP`, `GPIO_DRIVE_CAP_0`).
- Tx chờ `100 ms` trước khi phát `Wake` lần đầu; nếu Rx chưa sẵn sàng thì lặp `Wake + CTRL_SYNC` mỗi `100 ms`.

### Case D4: Phòng chống Watchdog Reset (TWDT / IWDT) & Kẹt `OUTPUT` (`A1, B4`)
- **Không kẹt `OUTPUT`**: Mọi nhánh thoát trong `ds_phy_send_raw()` và `ds_phy_send_wake()` đi qua `cleanup:` gọi `ds_hal_bus_release()`.
- **Không dính TWDT**: `RX_IDLE` chờ semaphore từ GPIO ISR; `TX_RECOVER_BASE` (`65 ms`) / lặp `CTRL_SYNC` (`100 ms`) dùng `vTaskDelay()`.
- **Không dính IWDT (`A1, B4`)**: Tx **không** khóa ngắt (nhờ `t_next = t_write_actual + hold_cycles`); Rx chỉ bọc critical section nguyên khung tối đa **`6.48 ms`** (thấp xa ngưỡng IWDT mặc định **`300 ms`**).

---

## 6. Bảng tổng hợp & Checklist Kiểm thử Recovery (Fault Injection Matrix)

### 6.1. Bảng tóm tắt 14 kịch bản phục hồi

| ID | Tình huống lỗi | Cơ chế phát hiện | Thời gian phục hồi mục tiêu | Trạng thái dữ liệu |
| :---: | :--- | :--- | :---: | :--- |
| **A1** | `DATA` hỏng CRC / `DS_VIOLATION` / `BAD_LEN` / `GLITCH_FLOOD` | Rx PHY / CRC-16 + `IDLE_QUALIFY` + Tx `500 µs` TO | `~1.7 ms` | 0 mất, 0 lặp |
| **A2** | `Bit Slip` / `Wake` đến bất ngờ | `T_bit_timeout (200 µs)` / `DS_ERR_WAKE_DETECTED` | `~1.7 ms` / ngay lập tức | 0 mất, 0 lặp |
| **A3** | Mất / hỏng `ACK` (cùng rate) | Tx `500 µs` TO / CRC-8 | `~1.7 ms` | 0 mất, 0 lặp (`DUP=1`) |
| **A4** | Rx trễ `> 400 µs` (`DEADLINE_MISS`) | Rx check `t_frame_end_us` | `~1.7 ms` | 0 mất, 0 lặp |
| **B1** | Đổi rate: `ACK` ở `R_new` bị mất/hỏng | Rx `T_rx_commit (800 µs)` + Tx `2600 µs` | `~2.6 ms` | 0 mất, 0 lặp (revert `R_old`) |
| **B2** | Đổi rate: `DATA` mang `R_new` bị mất | Tx `500 µs` TO | `~2.6 ms` | 0 mất, 0 lặp (giữ `R_old`) |
| **B3** | Đổi rate: `ACK` OK, `DATA` mới ở `R_new` lỗi/mất `SOF` | `ds_adapt` hoặc 3 retry → `RATE 0` + Re-slice | `~2–75 ms` | 0 mất, 0 lặp |
| **C1** | Rút 2 dây `< 2 s` / đổi nóng dây ngắn → dài | `50 ms` fallback / `65 ms` re-wake / `CTRL_SYNC` | `< 100–200 ms` sau khi cắm lại | 0 mất, 0 lặp |
| **C2** | Đứt 1 dây (`D` hoặc `S`) | `T_bit_timeout` → `WIRE_OPEN_D/S` | Như C1 (nếu cắm lại `< 2 s`) | 0 mất, 0 lặp |
| **C3** | Đứt dây dài hạn `> 2 s` | Rx `2000 ms` / Tx `3000 ms` (`LINK_LOST`) | Sạch về `IDLE` | Chốt `INCOMPLETE`, báo rõ |
| **D1** | `False Wake` (nhiễu EMI dây dài) | Debounce `80 µs` + `SYNC` TO `100 ms` | `≤ 100 ms` | Hủy `t_wake_cand` |
| **D2** | Mất `ACK` cuối (1 lần hoặc cả 4 lần) | `RX_EOF_LINGER (10 ms)` + `ACK(DONE)` cho `CTRL_SYNC` | `~1.7 ms` / `~65 ms` | 0 mất, 0 lặp, giữ `t_end` |
| **D3** | Boot race Core 0 / Core 1 | Init trễ `100 ms` + lặp `Wake/CTRL_SYNC` | `≤ 100–200 ms` | Mở phiên sạch |
| **D4** | Treo WDT / kẹt `OUTPUT` | Single-exit `cleanup:` + Tx không khóa ngắt | Ngăn ngừa từ thiết kế | 0 reset, 0 contention |

### 6.2. Checklist 10 bài test tiêm lỗi thực tế (Verification & Demo)
- [ ] **T1 — Corrupt `DATA` CRC**: Đảo 1 bit trong 1/50 gói `DATA` phía Tx → Rx im lặng + `IDLE_QUALIFY`, Tx retry, `global_crc32` khớp 100%.
- [ ] **T2 — Drop `ACK` (Simulate)**: Rx bỏ không gửi 1/50 gói `ACK` → `frames_dup > 0`, `frames_payload_err == 0`, `App Loss == 0%`.
- [ ] **T3 — Drop Switch `ACK` (Case B1)**: Khi `R_new != R_old`, Rx bỏ `ACK` ở `R_new` → trace ghi `TRIAL_REVERT` và Tx retry thành công ở `R_old`.
- [ ] **T4 — Inject `DEADLINE_MISS`**: Chèn trễ `450 µs` trước khi Rx gửi `ACK` ở 1 gói → Rx hủy gửi ACK, Tx retry sạch, không Brownout.
- [ ] **T5 — Inject `DS_VIOLATION`**: Đổi đồng thời 2 dây trong 1 bit test → Rx bắt `DS_ERR_DS_VIOLATION` và im lặng.
- [ ] **T6 — Drop final `DATA_EOF` `ACK` (1 lần & cả 4 lần — Case D2)**: Bỏ 1 lần xác nhận linger `10 ms` giữ `t_end_us`; bỏ cả 4 lần xác nhận Rx trả **`DS_ATYPE_DONE`** cho `CTRL_SYNC` và Tx kết thúc sạch.
- [ ] **T7 — Rút/cắm nhanh dây `D` & dây `S` (`< 1 s`)**: Kiểm chứng `WIRE_OPEN_D`/`S` và tự nối lại qua `CTRL_SYNC` (bao gồm re-slice về `16 B`) không mất byte.
- [ ] **T8 — Đổi nóng dây 10 cm (`64 B`) → dây dài giữa phiên**: Xác nhận rơi về `RATE 0`, re-slice `16 B`, không mất/lặp byte, hội tụ về tốc độ thấp an toàn.
- [ ] **T9 — Rút dây `> 3 s`**: Rx timeout ở `~2000 ms`, Tx báo `DS_ERR_LINK_LOST` ở `~3000 ms`, dump thống kê `INCOMPLETE`; cắm lại chạy phiên mới bình thường.
- [ ] **T10 — `False Wake` pulse (`20 µs` & `150 µs` không kèm `CTRL_SYNC`)**: Xung `20 µs` chặn ở debounce; xung `150 µs` tự hủy sau `100 ms` về `RX_IDLE`.
