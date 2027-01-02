/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/*
 * Ví dụ Terminal Chat RX (ESP8266EX, COM11 @ 230400 baud) nhận từ TX (ESP32-C3, COM9 @ 115200 baud).
 *
 * Chức năng:
 *   - Đặt baud rate terminal RX ở 230400 (khác với TX 115200) theo yêu cầu.
 *   - Lắng nghe phiên DSAd trên 2 dây (GPIO 4/D2 = D, GPIO 5/D1 = S, KHÔNG dùng GPIO 16).
 *   - Tách riêng tiêu đề DSCH (8 B), bỏ qua phần gói giả thích nghi đường truyền (warmup),
 *     và in chính xác chuỗi ký tự TX vừa gửi lên terminal RX.
 *   - Đồng thời in đầy đủ các chỉ số đo lường:
 *       + Thông lượng: Effective Goodput (t_wake -> t_end) & Steady-State Goodput (t_data_start -> t_end)
 *       + Độ mất gói: Raw PDR (%), Raw Drop Rate (%), App Loss (%), sync_miss, crc_err, phy_err, dup
 *       + Tốc độ & mode truyền: ADAPTIVE / FIXED, R_dominant, R_max, tốc độ thô (kbps), T_hold, rate_hist
 *       + Toàn vẹn: đối chiếu CRC-32 giữa TX (từ CTRL_STATS) và RX
 *
 * Lưu ý an toàn:
 *   - KHÔNG chặn `while (!Serial);`
 *   - KHÔNG dùng `String` nối chuỗi trong vòng lặp (chỉ dùng buffer tĩnh + `snprintf`)
 *   - KHÔNG gọi `Serial.print` bên trong callback `on_payload_cb` (giữ deadline ACK < 400 µs)
 *   - Đồng bộ thư viện bằng `sync_ds_proto.ps1` trước khi biên dịch bằng Arduino CLI/IDE.
 */

#include <Arduino.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "src/ds_diag.h"
#include "src/ds_rx.h"
#include "src/ds_types.h"

/* Baud rate terminal RX (khác với TX 115200). */
static const uint32_t RX_TERM_BAUD = 230400UL;

/* Chân Data-Strobe an toàn trên NodeMCU v2 (tuyệt đối KHÔNG dùng GPIO 16). */
static const int PIN_DS_D = 4; /* D2 */
static const int PIN_DS_S = 5; /* D1 */

static const uint32_t RX_WAIT_SLICE_MS = 500U;
static const uint32_t DSCH_HDR_LEN     = 8U;
static const uint16_t MAX_MSG_LEN      = 16384U;
static const uint16_t WARMUP_PKT_BYTES = 16U;

/* Bảng tốc độ bit thô (kbps) & T_hold (0.01 µs) tương ứng RATE 0..13 để hiển thị. */
static const uint16_t RATE_RAW_KBPS[DS_RATE_COUNT] = {
  25U, 50U, 80U, 125U, 200U, 300U, 400U, 500U, 667U, 833U, 1110U, 1670U, 2000U, 2500U
};
static const uint16_t RATE_THOLD_X100_US[DS_RATE_COUNT] = {
  4000U, 2000U, 1250U, 800U, 500U, 333U, 250U, 200U, 150U, 120U, 90U, 60U, 50U, 40U
};
static const uint8_t RATE_MAX_PAYLOAD[DS_RATE_COUNT] = {
  20U, 44U, 76U, 120U, 127U, 127U, 127U, 127U, 127U, 127U, 127U, 127U, 127U, 127U
};

static ds_rx_handle_t s_rx = NULL;

/* Bộ đệm tĩnh tách gói DSCH (không cấp phát động, không in Serial trong callback). */
static uint8_t  s_hdr_buf[DSCH_HDR_LEN];
static uint8_t  s_hdr_mask = 0U;      /* Đếm bit byte tiêu đề đã nhận (đủ 0xFF là trọn 8 B) */
static bool     s_hdr_valid = false;
static uint16_t s_warmup_bytes = 0U;
static uint16_t s_msg_expected = 0U;
static uint16_t s_msg_received = 0U;
static uint8_t  s_session_mode_tag = 0U;
static char     s_msg_buf[MAX_MSG_LEN + 1U];

/* Bộ đệm tĩnh phục vụ định dạng báo cáo trên terminal RX. */
static char s_line[256];
static char s_hist[128];

static void safe_pins_idle(void) {
  pinMode((uint8_t)PIN_DS_D, INPUT_PULLUP);
  pinMode((uint8_t)PIN_DS_S, INPUT_PULLUP);
}

/* Callback khi bắt đầu phiên mới (CTRL_SYNC): đặt lại bộ đệm tách tiêu đề & chuỗi. */
static void rx_on_session_start(uint8_t session_id, uint8_t pattern_id,
                                uint32_t total_bytes, void *user_ctx) {
  (void)session_id;
  (void)total_bytes;
  (void)user_ctx;
  s_hdr_mask = 0U;
  s_hdr_valid = false;
  s_warmup_bytes = 0U;
  s_msg_expected = 0U;
  s_msg_received = 0U;
  s_session_mode_tag = pattern_id;
  s_msg_buf[0] = '\0';
}

/*
 * Callback nhận từng lát payload duy nhất đúng thứ tự từ `ds_rx`.
 * Xử lý an toàn dù ranh giới gói cắt ngang tiêu đề 8 byte, vùng warmup hay chuỗi thật.
 * KHÔNG gọi `Serial.print` ở đây để bảo đảm deadline phản hồi ACK (< 400 µs).
 */
static bool rx_on_payload(uint32_t offset, const uint8_t *src, size_t len,
                          void *user_ctx) {
  (void)user_ctx;
  for (size_t i = 0U; i < len; i++) {
    uint32_t pos = offset + (uint32_t)i;
    if (pos < DSCH_HDR_LEN) {
      s_hdr_buf[pos] = src[i];
      s_hdr_mask |= (uint8_t)(1U << pos);
      if (s_hdr_mask == 0xFFU && !s_hdr_valid) {
        if (s_hdr_buf[0] == (uint8_t)'D' && s_hdr_buf[1] == (uint8_t)'S' &&
            s_hdr_buf[2] == (uint8_t)'C' && s_hdr_buf[3] == (uint8_t)'H') {
          s_warmup_bytes = (uint16_t)s_hdr_buf[4] | ((uint16_t)s_hdr_buf[5] << 8);
          uint16_t mlen  = (uint16_t)s_hdr_buf[6] | ((uint16_t)s_hdr_buf[7] << 8);
          if (mlen > MAX_MSG_LEN) {
            mlen = MAX_MSG_LEN;
          }
          s_msg_expected = mlen;
          s_hdr_valid = true;
        }
      }
    } else if (s_hdr_valid) {
      uint32_t msg_start = DSCH_HDR_LEN + (uint32_t)s_warmup_bytes;
      uint32_t msg_end = msg_start + (uint32_t)s_msg_expected;
      if (pos >= msg_start && pos < msg_end) {
        uint16_t idx = (uint16_t)(pos - msg_start);
        if (idx < MAX_MSG_LEN) {
          s_msg_buf[idx] = (char)src[i];
          s_msg_received++;
          uint16_t nul_pos = (s_msg_received <= s_msg_expected) ? s_msg_received : s_msg_expected;
          if (nul_pos > MAX_MSG_LEN) {
            nul_pos = MAX_MSG_LEN;
          }
          s_msg_buf[nul_pos] = '\0';
        }
      }
    }
  }
  return true;
}

/* Định dạng chuỗi histogram tốc độ: "R0:12 R1:2 R2:2 R3:5". */
static void build_rate_hist_str(const uint32_t hist[DS_RATE_COUNT], char *dst, size_t dst_sz) {
  size_t pos = 0U;
  dst[0] = '\0';
  for (uint8_t r = 0U; r < DS_RATE_COUNT; r++) {
    if (hist[r] > 0U && pos + 16U < dst_sz) {
      int n = snprintf(dst + pos, dst_sz - pos, "%sR%u:%lu",
                       (pos > 0U) ? " " : "", (unsigned)r, (unsigned long)hist[r]);
      if (n > 0) {
        pos += (size_t)n;
      }
    }
  }
  if (pos == 0U) {
    snprintf(dst, dst_sz, "(none)");
  }
}

/* In báo cáo đầy đủ chuỗi nhận được và các chỉ số đo lường lên terminal RX (230400 baud). */
static void print_rx_report(const ds_rx_stats_t *st) {
  int64_t dt_eff = st->t_end_us - st->t_wake_us;
  int64_t dt_ss  = st->t_end_us - st->t_data_start_us;
  int64_t t_setup = (st->t_data_start_us > st->t_wake_us)
                        ? (st->t_data_start_us - st->t_wake_us) : 0;

  /* Thông lượng tính bằng số nguyên x100 để tránh kéo thư viện float printf trên ESP8266. */
  uint32_t eff_x100 = (dt_eff > 0)
      ? (uint32_t)((st->valid_unique_payload_bytes * 800000ULL) / (uint64_t)dt_eff) : 0U;
  uint32_t ss_x100 = (dt_ss > 0)
      ? (uint32_t)((st->valid_unique_payload_bytes * 800000ULL) / (uint64_t)dt_ss) : 0U;

  /* Phân tích lỗi vật lý & tỷ lệ mất gói. */
  uint32_t phy_err = st->err_ds_violation + st->err_bit_timeout +
                     st->err_bad_len + st->err_bad_stop + st->err_glitch_flood;
  int32_t sync_miss = 0;
  uint32_t pdr_x100 = 0U;
  uint32_t drop_x100 = 0U;
  bool crc_match = false;
  if (st->has_tx_stats && st->reported_tx_frames > 0U) {
    sync_miss = (int32_t)st->reported_tx_frames -
                (int32_t)(st->rx_valid + st->rx_crc_err + phy_err);
    pdr_x100 = (uint32_t)(((uint64_t)st->rx_valid * 10000ULL) / st->reported_tx_frames);
    drop_x100 = (pdr_x100 <= 10000U) ? (10000U - pdr_x100) : 0U;
    crc_match = (st->global_crc32 == st->reported_tx_crc32);
  }
  uint32_t app_loss_x100 = 0U;
  if (st->expected_total_bytes > 0U &&
      st->valid_unique_payload_bytes < (uint64_t)st->expected_total_bytes) {
    uint64_t lost = (uint64_t)st->expected_total_bytes - st->valid_unique_payload_bytes;
    app_loss_x100 = (uint32_t)((lost * 10000ULL) / st->expected_total_bytes);
  }

  /* Tìm tốc độ cao nhất & tốc độ sử dụng nhiều khung nhất trong phiên. */
  uint8_t dom_r = 0U;
  uint32_t dom_cnt = 0U;
  uint8_t max_r = 0U;
  for (uint8_t r = 0U; r < DS_RATE_COUNT; r++) {
    if (st->rate_hist[r] > 0U) {
      max_r = r;
      if (st->rate_hist[r] >= dom_cnt) {
        dom_cnt = st->rate_hist[r];
        dom_r = r;
      }
    }
  }
  build_rate_hist_str(st->rate_hist, s_hist, sizeof(s_hist));

  bool is_fixed = ((s_session_mode_tag & 0x80U) != 0U);
  uint8_t req_rate = (uint8_t)(s_session_mode_tag & 0x0FU);
  uint16_t warmup_pkts = (uint16_t)(s_warmup_bytes / WARMUP_PKT_BYTES);

  Serial.println(F("\n================ [RX REPORT] ================"));
  if (s_hdr_valid) {
    uint16_t print_len = (s_msg_received <= s_msg_expected) ? s_msg_received : s_msg_expected;
    if (print_len > MAX_MSG_LEN) {
      print_len = MAX_MSG_LEN;
    }
    s_msg_buf[print_len] = '\0';
    snprintf(s_line, sizeof(s_line), "MSG (sid=%u, %u/%u B): \"",
             (unsigned)st->session_id,
             (unsigned)s_msg_received, (unsigned)s_msg_expected);
    Serial.print(s_line);
    for (uint16_t off = 0U; off < print_len; ) {
      uint16_t chunk = (uint16_t)((print_len - off > 128U) ? 128U : (print_len - off));
      Serial.write((const uint8_t *)(s_msg_buf + off), chunk);
      off = (uint16_t)(off + chunk);
      yield();
    }
    Serial.println(F("\""));
  } else {
    snprintf(s_line, sizeof(s_line), "MSG (sid=%u, raw=%llu B): (khong tim thay header DSCH)",
             (unsigned)st->session_id,
             (unsigned long long)st->valid_unique_payload_bytes);
    Serial.println(s_line);
  }

  snprintf(s_line, sizeof(s_line), "MODE     : %s (TX yeu cau R%u) | Warmup: %u goi gia (%u B)",
           is_fixed ? "FIXED" : "ADAPTIVE",
           (unsigned)req_rate, (unsigned)warmup_pkts, (unsigned)s_warmup_bytes);
  Serial.println(s_line);

  snprintf(s_line, sizeof(s_line),
           "SPEED    : max=R%u (%u kbps tho, Thold=%u.%02u us, maxPL=%u B) | dom=R%u (%lu f)",
           (unsigned)max_r, (unsigned)RATE_RAW_KBPS[max_r],
           (unsigned)(RATE_THOLD_X100_US[max_r] / 100U),
           (unsigned)(RATE_THOLD_X100_US[max_r] % 100U),
           (unsigned)RATE_MAX_PAYLOAD[max_r],
           (unsigned)dom_r, (unsigned long)dom_cnt);
  Serial.println(s_line);

  snprintf(s_line, sizeof(s_line), "RATE_HIST: %s", s_hist);
  Serial.println(s_line);

  snprintf(s_line, sizeof(s_line),
           "GOODPUT  : eff=%lu.%02lu kbps | steady=%lu.%02lu kbps | setup=%ld us | total=%lu.%02lu ms",
           (unsigned long)(eff_x100 / 100U), (unsigned long)(eff_x100 % 100U),
           (unsigned long)(ss_x100 / 100U), (unsigned long)(ss_x100 % 100U),
           (long)t_setup,
           (unsigned long)(dt_eff / 1000LL),
           (unsigned long)((dt_eff >= 0 ? (dt_eff % 1000LL) : 0LL) / 10LL));
  Serial.println(s_line);

  snprintf(s_line, sizeof(s_line),
           "LOSS/PDR : RawPDR=%lu.%02lu%% | Drop=%lu.%02lu%% | AppLoss=%lu.%02lu%% | tx_f=%lu rx_ok=%lu dup=%lu",
           (unsigned long)(pdr_x100 / 100U), (unsigned long)(pdr_x100 % 100U),
           (unsigned long)(drop_x100 / 100U), (unsigned long)(drop_x100 % 100U),
           (unsigned long)(app_loss_x100 / 100U), (unsigned long)(app_loss_x100 % 100U),
           (unsigned long)st->reported_tx_frames,
           (unsigned long)st->rx_valid,
           (unsigned long)st->frames_dup);
  Serial.println(s_line);

  snprintf(s_line, sizeof(s_line),
           "ERRORS   : sync_miss=%ld crc_err=%lu phy_err=%lu glitch=%lu revert=%lu fb=%lu",
           (long)sync_miss,
           (unsigned long)st->rx_crc_err,
           (unsigned long)phy_err,
           (unsigned long)st->err_glitch_total,
           (unsigned long)st->trial_reverts,
           (unsigned long)st->base_fallbacks);
  Serial.println(s_line);

  snprintf(s_line, sizeof(s_line),
           "CRC32    : RX=0x%08lX | TX=0x%08lX | %s",
           (unsigned long)st->global_crc32,
           (unsigned long)st->reported_tx_crc32,
           st->has_tx_stats ? (crc_match ? "MATCH (OK)" : "MISMATCH") : "(chua nhan CTRL_STATS)");
  Serial.println(s_line);
  Serial.println(F("============================================="));
}

void setup(void) {
  /* Đưa 2 chân tín hiệu về INPUT_PULLUP ngay lập tức để bảo vệ phần cứng. */
  safe_pins_idle();
  Serial.begin(RX_TERM_BAUD);

  ds_rx_config_t rx_cfg = DS_RX_CONFIG_DEFAULT(PIN_DS_D, PIN_DS_S);
  rx_cfg.enable_trace = false;
  rx_cfg.on_session_start_cb = rx_on_session_start;
  rx_cfg.on_payload_cb = rx_on_payload;

  ds_err_t err = ds_rx_init(&rx_cfg, &s_rx);
  Serial.println();
  Serial.println(F("=== DSAd Terminal Chat RX (ESP8266EX) ==="));
  snprintf(s_line, sizeof(s_line),
           "Terminal baud: %lu | max=%u B | DSAd pins: D=GPIO%d(D2), S=GPIO%d(D1) | Init=%s",
           (unsigned long)RX_TERM_BAUD, (unsigned)MAX_MSG_LEN, PIN_DS_D, PIN_DS_S,
           ds_diag_err_name(err));
  Serial.println(s_line);
  Serial.println(F("Dang lang nghe chuoi tu TX..."));
}

void loop(void) {
  if (s_rx == NULL) {
    delay(200);
    return;
  }

  ds_rx_stats_t st;
  memset(&st, 0, sizeof(st));
  ds_err_t err = ds_rx_receive_session(s_rx, RX_WAIT_SLICE_MS, &st);
  if (err == DS_OK) {
    print_rx_report(&st);
  } else if (err != DS_ERR_TIMEOUT_WAKE) {
    /* DS_ERR_TIMEOUT_WAKE chỉ là hết 500 ms chưa có gói mới -> bỏ qua yên lặng. */
    safe_pins_idle();
    snprintf(s_line, sizeof(s_line), "RX_ERR code=%s sid=%u bytes=%llu",
             ds_diag_err_name(err), (unsigned)st.session_id,
             (unsigned long long)st.valid_unique_payload_bytes);
    Serial.println(s_line);
  }
  /* Nhường CPU cho nền ESP8266 và Watchdog mềm. */
  yield();
}
