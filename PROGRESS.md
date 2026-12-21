# Progress Checkpoint — Pure Data-Strobe 2-Wire Half-Duplex Protocol (`project_tf_protocol`)

Last updated: 2026-12-21 (final verified checkpoint by `fw-app`)

## 1. Goal & Finalized Protocol Summary

Reusable driver-style C11 library (`components/ds_proto/`) + ESP-IDF / ESP8266 firmware for a **2-wire Pure Data-Strobe (D-S, SpaceWire / IEEE 1355 style) half-duplex Stop-and-Wait protocol** with zero external components and safe `INPUT + PULL-UP` idling.

Finalized design fixes (`A1–A4, B1, B2, B4, B5, C1, C4, D`; `B3, C2, C3` deferred post-Stage 2):
- **PHY**: `D` (Data) & `S` (Strobe), idle `(1,1)` via `INPUT + PULL-UP`; Wake `(0,0)` `150 us` (`>= 80 us` valid, `200 us` gap); SOF `(0,0)`; Push-Pull STOP `(1,1)` pre-charge for `1 * T_hold` then release.
- **Timing & Safety**:
  - `A1`: Tx sets `t_next = ds_hal_get_cycles() + hold_cycles` right after each edge write (no cumulative bit compression); Tx unlocked.
  - `B4`: Rx wraps frame reception in critical section (max `6.48 ms` @ `RATE 0`) with single-exit `goto cleanup:`.
  - `A2`: `(0,0)` held `>= 80 us` before bit 0 -> `DS_ERR_WAKE_DETECTED` (no `err_ds_violation`).
  - `A3`: `right_samples` changing wire only; `wrong_samples` includes crosstalk.
  - `B5`: `ds_config_verify_invariants()` passes across `240/160/80 MHz` and `RATE 0..11`.
  - `IDLE_QUALIFY = min(80 us, 2 * T_hold(R))` after every frame error.
- **Framing & Adaptation**:
  - `HDR0`: `SEQ[7]`, `LEN[6:0]` (`0..64`). `HDR1`: `TYPE[7:6]`, `RETRY[5]`, `RSVD[4]=0`, `RATE_ID[3:0]`.
  - `B2/C1`: `vote_n` (`9,7,5,3`), `drive_low` (`1` for `0..5`, `0` for `6..11`), `max_payload` (`16/32/64 B`) from `DS_RATE_TABLE[0..11]`.
  - `B1/A4`: Unified `CTRL_SYNC` (`0x01`, len=8) + `DS_ATYPE_DONE`. `D`: `CTRL_STATS` (`0x03`, len=9) in `RX_EOF_LINGER = 10 ms`.
  - `C4`: `DS_GLITCH_WARN_THRESH = 2`. CRCs: CRC-16 `0x29B1`, CRC-8 `0xDF`, CRC-32 `0xCBF43926` on `"123456789"`.
  - Payload generation strictly indexed by byte `offset` (safe `C1` re-slice).

## 2. Module Ownership Table

| Agent | Responsibility | Status |
| :--- | :--- | :--- |
| `core-lib` | `components/ds_proto/CMakeLists.txt`, `include/*.h`, `ds_config*`, `ds_crc*`, `ds_frame*`, `ds_adapt*`, `ds_diag.c`, `hal/ds_hal.h` | **DONE & VERIFIED** |
| `phy-hal` | `hal/ds_hal_esp_idf.c`, `hal/ds_hal_esp8266.c`, `hal/ds_hal_mock.c`, `ds_phy.*`, `ds_tx.c`, `ds_rx.c` | **DONE & VERIFIED** |
| `fw-app` | `PROGRESS.md`, `main/CMakeLists.txt`, `main/main.c`, `main/bench_pattern.*`, `main/ds_tests.*`, `tools/esp8266_partner/` | **DONE & VERIFIED** |
| `verifier` | `ST-02` gate, 3-target builds, flashing, Stage 0 & live `COM9 <-> COM10` verification | **DONE (FINAL SANITY PENDING)** |

## 3. Verified 3-Target Build Metrics (0 errors, 0 warnings in `components/ds_proto/`)

| Target | Toolchain / FQBN | Size / Usage | Status |
| :--- | :--- | :--- | :---: |
| **`esp32c3`** (`COM9`) | ESP-IDF v6.0.2 (`build_c3`) | App `0x2e610` B (**82% free**), bootloader `0x52b0` B (35% free) | **BUILT & FLASHED** |
| **`esp32`** (WROOM-32) | ESP-IDF v6.0.2 (`build_wroom32`) | App `0x2c6d0` B (**83% free**), bootloader `0x65f0` B (9% free) | **BUILT** |
| **`esp8266`** (`COM10`) | `esp8266:esp8266:nodemcuv2:xtal=160` | RAM `32092/80192` B (**40%**), IRAM `62571/65536` B (**95%**), Flash `255564/1048576` B (**24%**) | **BUILT & FLASHED** *(1 benign Arduino core warning in `lwip2/glue.h`)* |

## 4. Final Verified Test Matrix

| Test ID | Description | Status | Verified Result / Notes |
| :--- | :--- | :---: | :--- |
| `ST-01` | Docs cross-consistency | **PASS** | Docs aligned |
| `ST-02` | Code review gate (`coding_rule.md`) | **PASS** | 0 forbidden includes outside `src/hal/`, 0 `xTaskCreate`/`printf`/`ESP_LOG`, single-exit `goto cleanup:`, 0 shared Tx/Rx globals, `GPIO 16` blocked on 8266, `GPIO 5..10` unused on C3 |
| `ST-03` | `ds_config_verify_invariants()` | **PASS** | `invariants@240/160/80MHz` |
| `UT-01` | CRC-16/8/32 vectors & bit-flips | **PASS** | `0x29B1`, `0xDF`, `0xCBF43926` |
| `UT-02` | Frame pack/unpack, `LEN`, `CTRL`, `C4` | **PASS** | `hdr/len/ctrl/ack/chq_C4` |
| `UT-03` | `ds_adapt` hysteresis, `N=3`, cooldown | **PASS** | `hysteresis/cooldown/N3/fixed` |
| `UT-04` | Offset-based `bench_pattern` | **PASS** | `64B==4x16B` across all 6 patterns |
| `UT-05` | `ds_hal_validate_pins()` | **PASS** | `pin_safety_matrix` |
| `UT-06` | `ds_diag` 256-slot ring buffer | **PASS** | `ring256_fifo_44..299` |
| `MK-01..06` | Mock 2-wire bus (`A1,A2,A3,B1+A4,C1`) | **PASS** | **6/6 PASS** (`DS_TEST_SUMMARY: passed=13 failed=0` on live `COM9`) |
| `HW-01` | 4-phase OD wire continuity (`COM9 <-> COM10`) | **PASS** | `GPIO 3/4 <-> GPIO 4/5` clean |
| `HW-02` | Wake detection & debounce | **PASS** | Live bidirectional wake & `short_wake`/`false_wake` verified |
| `HW-03` | Bidirectional transfer (`C3 <-> 8266`) | **PASS** | 0 errors, `crc_match=1`, `raw_pdr_pct=100.00%`, `App Loss=0%` |
| `HW-04` | Dual-core WROOM-32 60s soak / WDT | BLOCKED | Requires physical ESP32-WROOM-32 board |
| `HW-05` | Interactive CLI & heap stability | BLOCKED | Requires dual-core WROOM-32 soak |
| `AD-01..04` | Adaptive rate, patterns, odd sizes, `CTRL_STATS` | **PASS** | ESP8266 clamped safely at `RATE 3`; `trace rx` preserved |
| `RC-01..06` | CLI/SW fault recovery (`bad_crc`, `short_wake`, `false_wake`, `ds_viol`, `early_stop`, `resync`) | **PASS** | `crc_err=1`, `20us` ignored, `150us` -> `RX_FALSE_WAKE` @ ~100ms, `resync sid=207` -> `DS_ATYPE_DONE`, post-fault `512B` PRBS `0xA08AC49F` PASS, no-RX -> `ERR_LINK_LOST` |
| `RC-07..10` | Physical unplug/replug, hot-swap, >3s pull | BLOCKED | Requires physical jumper pull / cable swap |
| `BM-01` | Multi-length benchmark (`10cm..20m` x N=5) | BLOCKED | Requires multiple wire lengths & WROOM-32 |
| `PT-01..02` | Real WROOM-32 / S3 / 2-ESP32 boards | BLOCKED | Build-checked `esp32` & live `C3 <-> 8266` verified; additional boards unavailable |

## 5. Live 2-Board Performance (`COM9` C3 <-> `COM10` ESP8266EX)

All transfers: `crc_match=1`, `payload_err=0`, `phy_err=0`, `raw_pdr_pct=100.00%`, `App Loss=0%`, 0 crashes/WDT resets.

| Direction | Size & Pattern | Rate Cap | Effective Goodput | Steady-State Goodput | Retries | CRC-32 |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| `8266 -> C3` | `4096 B` PRBS | `mr=7` | **72.52 kbps** | **74.52 kbps** | 0 | `0xE0E11C5A` |
| `8266 -> C3` | `1001 B` AA_55 | `mr=7` | **60.37 kbps** | **66.40 kbps** | 0 | `0x8DE32D3E` |
| `C3 -> 8266` | `4096 B` PRBS | `mr=3` (fixed) | **73.46 kbps** | **75.73 kbps** | 0 | `0xE0E11C5A` |
| `C3 -> 8266` | `4096 B` PRBS/AA_55/ALL_00/ALL_FF | `mr=7` (auto-clamp) | **63.53–63.66 kbps** | **65.05–65.18 kbps** | 18 dup (`R4` rejected) | match |
| `C3 -> 8266` | `1001 B` RAMP | `mr=7` | **54.57 kbps** | **59.42 kbps** | — | `0x7D7C173A` |
| `C3 -> 8266` | `1 B` ALL_FF | `mr=7` | — | — | 0 | `0xFF000000` |

## 6. Key Fixes Made During Verification

1. `ds_rx.c`: Fixed `RX_STATE_EOF_LINGER` `CTRL_SYNC` transition (`rc==0` -> `RATE 0` + `RX_STATE_WAIT_DATA`; `rc==1` -> `DS_OK`), guarded `r_old=0` on `rc==0` in `RX_STATE_WAIT_DATA`, moved `ds_diag_reset()` to new-session `CTRL_SYNC` so `trace rx` persists.
2. `main/main.c` + `main/CMakeLists.txt`: Installed `usb_serial_jtag_driver_install()` + `usb_serial_jtag_vfs_use_driver()` under `#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG` for non-blocking CLI input on C3. Added `trace [tx|rx]` CLI to both C3 and ESP8266.
3. `ds_hal_mock.c` + `main/ds_tests.c`: Sped up mock clock step (`50->200 ns`) + cached `time_us`/`cycles`; fixed `mock_tx_step_cb()` frame finalization on `(1,1)` and `while` ACK release; added `DS_TEST_YIELD()`; restored native target CPU freq after `ds_tests_run_all()`.
4. `ds_hal_esp8266.c`: Added rate-limited `system_soft_wdt_feed()` outside critical section, cached CPU freq, clamped `max_supported_rate()` to `3` @ 160 MHz (`2` @ 80 MHz).
5. `ds_hal_esp_idf.c`: Re-armed `GPIO_INTR_NEGEDGE` inside `ds_hal_wait_wake_irq()` (so `idle` never breaks Wake ISR).
6. `main/bench_pattern.c`: Fixed `calc_rate_x100` (`800ULL -> 800000ULL`) and printed both `raw_pdr_pct` (delivery ratio) and `raw_drop_pct` (drop rate).

## 7. Hardware Setup & Build/Flash Commands

- **`COM9`** (ESP32-C3 rev v0.4, 160 MHz, 4MB, USB-Serial/JTAG): `GPIO 3 = D`, `GPIO 4 = S` (**`GPIO 5..10` occupied — DO NOT USE!**)
- **`COM10`** (ESP8266EX NodeMCU v2, 160 MHz, 4MB, CH340): `GPIO 4/D2 = D`, `GPIO 5/D1 = S` (avoid `GPIO 16`).
- `GND <-> GND`; NO `3V3`/`5V` tie; NO Arduino Uno 5V direct connect.
- WROOM-32 pin map: Tx `GPIO 18 (D), 19 (S)` <-> Rx `GPIO 25 (D), 26 (S)`.

```powershell
# ESP-IDF v6.0.2 (Windows PowerShell 5.1 — use ';' instead of '&&')
. 'C:\Espressif\tools\Microsoft.v6.0.2.PowerShell_profile.ps1'
idf.py -B build_c3 -DIDF_TARGET=esp32c3 build; idf.py -B build_c3 -p COM9 flash
idf.py -B build_wroom32 -DIDF_TARGET=esp32 build

# Python venv (bounded pyserial scripts)
C:\Espressif\tools\python\v6.0.2\venv\Scripts\python.exe <script.py>

# ESP8266 partner (160 MHz)
& 'c:\workspace\project_tf_protocol\tools\esp8266_partner\sync_ds_proto.ps1'
& 'C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe' compile --fqbn esp8266:esp8266:nodemcuv2:xtal=160 tools/esp8266_partner
& 'C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe' upload -p COM10 --fqbn esp8266:esp8266:nodemcuv2:xtal=160 tools/esp8266_partner
```
