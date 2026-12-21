/*
 * ESP8266EX Partner Firmware for Pure Data-Strobe 2-Wire Half-Duplex Protocol
 * Target: NodeMCU v2 (ESP8266EX, 160 MHz, 4MB Flash, CH340)
 * Wiring (3.3V ONLY, common GND, NO 3V3/5V tie):
 *   GPIO 4 (D2) <-> Data (D)
 *   GPIO 5 (D1) <-> Strobe (S)
 * Avoid GPIO 16 (no internal pull-up, RTC domain).
 *
 * Reuses components/ds_proto/ and main/bench_pattern.* via thin forwarding
 * wrappers inside this sketch directory (zero duplicated protocol logic).
 */

#include <Arduino.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "src/bench_pattern.h"
#include "src/ds_diag.h"
#include "src/ds_rx.h"
#include "src/ds_tx.h"

/* NodeMCU v2 safe Data-Strobe pins (do NOT use GPIO 16). */
static const int PIN_DS_D = 4; /* D2 */
static const int PIN_DS_S = 5; /* D1 */

static const size_t CLI_BUF_SIZE = 128U;
static const uint32_t RX_SLICE_MS = 1000U;

static char s_cli_buf[CLI_BUF_SIZE];
static size_t s_cli_len = 0U;

static ds_tx_handle_t s_tx = NULL;
static ds_rx_handle_t s_rx = NULL;
static bool s_rx_active = false;
static uint8_t s_tx_pattern = BENCH_PAT_PRBS;
static uint8_t s_rx_pattern = BENCH_PAT_PRBS;
static uint8_t s_next_session_id = 1U;
static uint8_t s_last_max_rate = 0U;
static uint32_t s_rx_sessions_ok = 0U;
static uint32_t s_rx_sessions_err = 0U;
static uint32_t s_tx_sessions_ok = 0U;
static uint32_t s_tx_sessions_err = 0U;

static char s_out_buf[512];

static void safe_pins_idle(void) {
  pinMode((uint8_t)PIN_DS_D, INPUT_PULLUP);
  pinMode((uint8_t)PIN_DS_S, INPUT_PULLUP);
}

static void print_prompt(void) {
  Serial.println(F("DS_READY8266>"));
}

static void tx_fill_cb(uint32_t offset, uint8_t *dst, size_t len, void *user_ctx) {
  (void)user_ctx;
  bench_pattern_fill(s_tx_pattern, offset, dst, len);
}

static void rx_session_start_cb(uint8_t session_id, uint8_t pattern_id,
                                uint32_t total_bytes, void *user_ctx) {
  (void)session_id;
  (void)total_bytes;
  (void)user_ctx;
  s_rx_pattern = pattern_id;
}

static bool rx_payload_cb(uint32_t offset, const uint8_t *src, size_t len,
                          void *user_ctx) {
  (void)user_ctx;
  return bench_pattern_verify(s_rx_pattern, offset, src, len, NULL);
}

static void init_handles(void) {
  if (s_tx == NULL) {
    ds_tx_config_t tx_cfg = DS_TX_CONFIG_DEFAULT(PIN_DS_D, PIN_DS_S);
    tx_cfg.enable_trace = true;
    tx_cfg.fill_payload_cb = tx_fill_cb;
    ds_err_t err = ds_tx_init(&tx_cfg, &s_tx);
    if (err != DS_OK) {
      snprintf(s_out_buf, sizeof(s_out_buf), "ERR ds_tx_init=%s", ds_diag_err_name(err));
      Serial.println(s_out_buf);
    }
  }
  if (s_rx == NULL) {
    ds_rx_config_t rx_cfg = DS_RX_CONFIG_DEFAULT(PIN_DS_D, PIN_DS_S);
    rx_cfg.enable_trace = true;
    rx_cfg.on_session_start_cb = rx_session_start_cb;
    rx_cfg.on_payload_cb = rx_payload_cb;
    ds_err_t err = ds_rx_init(&rx_cfg, &s_rx);
    if (err != DS_OK) {
      snprintf(s_out_buf, sizeof(s_out_buf), "ERR ds_rx_init=%s", ds_diag_err_name(err));
      Serial.println(s_out_buf);
    }
  }
}

static void enter_idle(void) {
  s_rx_active = false;
  safe_pins_idle();
  Serial.println(F("STATE IDLE (INPUT_PULLUP)"));
}

static void print_help(void) {
  Serial.println(F("Commands:"));
  Serial.println(F("  help"));
  Serial.println(F("  status"));
  Serial.println(F("  trace [tx|rx]"));
  Serial.println(F("  rx"));
  Serial.println(F("  tx <bytes> [pattern] [max_rate] [session_id]"));
  Serial.println(F("  idle"));
  Serial.println(F("  pincheck"));
}

static void dump_trace_buf(const char *label, const ds_trace_buf_t *tb) {
  if (tb == NULL) {
    snprintf(s_out_buf, sizeof(s_out_buf), "TRACE %s: null", label);
    Serial.println(s_out_buf);
    return;
  }
  uint32_t count = tb->count;
  if (count > DS_TRACE_CAPACITY) {
    count = DS_TRACE_CAPACITY;
  }
  uint32_t show = (count > 20U) ? 20U : count;
  uint32_t oldest = (count == DS_TRACE_CAPACITY) ? tb->head : 0U;
  uint32_t skip = count - show;
  snprintf(s_out_buf, sizeof(s_out_buf),
           "TRACE %s total=%lu stored=%lu showing=%lu",
           label, (unsigned long)tb->total_ev,
           (unsigned long)count, (unsigned long)show);
  Serial.println(s_out_buf);
  for (uint32_t i = 0U; i < show; i++) {
    uint32_t idx = (oldest + skip + i) % DS_TRACE_CAPACITY;
    ds_diag_format_event(&tb->events[idx], s_out_buf, sizeof(s_out_buf));
    Serial.print(F("  "));
    Serial.println(s_out_buf);
  }
}

static void handle_trace_cmd(const char *arg) {
  if (arg == NULL || arg[0] == '\0') {
    dump_trace_buf("TX", (s_tx != NULL) ? ds_tx_get_trace(s_tx) : NULL);
    dump_trace_buf("RX", (s_rx != NULL) ? ds_rx_get_trace(s_rx) : NULL);
  } else if (strcmp(arg, "tx") == 0) {
    dump_trace_buf("TX", (s_tx != NULL) ? ds_tx_get_trace(s_tx) : NULL);
  } else if (strcmp(arg, "rx") == 0) {
    dump_trace_buf("RX", (s_rx != NULL) ? ds_rx_get_trace(s_rx) : NULL);
  } else {
    Serial.println(F("USAGE: trace [tx|rx]"));
  }
}

static void print_status(void) {
  int d_lvl = digitalRead((uint8_t)PIN_DS_D);
  int s_lvl = digitalRead((uint8_t)PIN_DS_S);
  snprintf(s_out_buf, sizeof(s_out_buf),
           "STATUS mode=%s cpu_mhz=%u heap=%u D(GPIO%d)=%d S(GPIO%d)=%d "
           "rx_ok=%lu rx_err=%lu tx_ok=%lu tx_err=%lu",
           s_rx_active ? "RX" : "IDLE",
           (unsigned)ESP.getCpuFreqMHz(),
           (unsigned)ESP.getFreeHeap(),
           PIN_DS_D, d_lvl, PIN_DS_S, s_lvl,
           (unsigned long)s_rx_sessions_ok,
           (unsigned long)s_rx_sessions_err,
           (unsigned long)s_tx_sessions_ok,
           (unsigned long)s_tx_sessions_err);
  Serial.println(s_out_buf);
}

static void run_pincheck(void) {
  bool was_rx = s_rx_active;
  s_rx_active = false;
  Serial.println(F("PINCHECK_START"));
  int d0 = digitalRead((uint8_t)PIN_DS_D);
  int s0 = digitalRead((uint8_t)PIN_DS_S);
  snprintf(s_out_buf, sizeof(s_out_buf), "P0_IDLE read(D=%d,S=%d)", d0, s0);
  Serial.println(s_out_buf);

  pinMode((uint8_t)PIN_DS_D, OUTPUT_OPEN_DRAIN);
  pinMode((uint8_t)PIN_DS_S, OUTPUT_OPEN_DRAIN);

  digitalWrite((uint8_t)PIN_DS_D, LOW);
  digitalWrite((uint8_t)PIN_DS_S, HIGH);
  delay(20);
  snprintf(s_out_buf, sizeof(s_out_buf), "P1_PULL_D read(D=%d,S=%d)",
           digitalRead((uint8_t)PIN_DS_D), digitalRead((uint8_t)PIN_DS_S));
  Serial.println(s_out_buf);

  digitalWrite((uint8_t)PIN_DS_D, HIGH);
  digitalWrite((uint8_t)PIN_DS_S, LOW);
  delay(20);
  snprintf(s_out_buf, sizeof(s_out_buf), "P2_PULL_S read(D=%d,S=%d)",
           digitalRead((uint8_t)PIN_DS_D), digitalRead((uint8_t)PIN_DS_S));
  Serial.println(s_out_buf);

  digitalWrite((uint8_t)PIN_DS_D, LOW);
  digitalWrite((uint8_t)PIN_DS_S, LOW);
  delay(20);
  snprintf(s_out_buf, sizeof(s_out_buf), "P3_PULL_BOTH read(D=%d,S=%d)",
           digitalRead((uint8_t)PIN_DS_D), digitalRead((uint8_t)PIN_DS_S));
  Serial.println(s_out_buf);

  digitalWrite((uint8_t)PIN_DS_D, HIGH);
  digitalWrite((uint8_t)PIN_DS_S, HIGH);
  safe_pins_idle();
  Serial.println(F("PINCHECK_DONE"));
  s_rx_active = was_rx;
}

static void handle_tx_cmd(char *args) {
  s_rx_active = false;
  safe_pins_idle();
  init_handles();
  if (s_tx == NULL) {
    Serial.println(F("TX_ERR handle_null"));
    return;
  }

  unsigned long total_bytes = 256UL;
  unsigned long pattern = BENCH_PAT_PRBS;
  unsigned long max_rate = (unsigned long)(DS_RATE_COUNT - 1U);
  unsigned long sid = (unsigned long)s_next_session_id;

  int parsed = sscanf(args, "%lu %lu %lu %lu", &total_bytes, &pattern, &max_rate, &sid);
  if (parsed < 1) {
    Serial.println(F("USAGE: tx <bytes> [pattern] [max_rate] [session_id]"));
    return;
  }
  if (max_rate >= DS_RATE_COUNT) {
    max_rate = DS_RATE_COUNT - 1U;
  }
  if (parsed >= 4) {
    s_next_session_id = (uint8_t)((sid & 0xFFU) + 1U);
    if (s_next_session_id == 0U) {
      s_next_session_id = 1U;
    }
  } else {
    sid = s_next_session_id++;
    if (s_next_session_id == 0U) {
      s_next_session_id = 1U;
    }
  }

  s_tx_pattern = (uint8_t)(pattern & 0xFFU);
  s_last_max_rate = (uint8_t)max_rate;
  (void)ds_tx_set_rate_cfg(s_tx, 0U, 0U, s_last_max_rate);

  snprintf(s_out_buf, sizeof(s_out_buf),
           "TX_START sid=%lu bytes=%lu pat=%s(%lu) max_rate=%lu",
           sid, total_bytes, bench_pattern_name(s_tx_pattern),
           pattern, max_rate);
  Serial.println(s_out_buf);

  ds_tx_stats_t st;
  memset(&st, 0, sizeof(st));
  uint32_t t0 = micros();
  ds_err_t err = ds_tx_send_stream(s_tx, (uint8_t)sid, s_tx_pattern,
                                   (uint32_t)total_bytes, &st);
  uint32_t t1 = micros();
  safe_pins_idle();

  int64_t elapsed_us = (int64_t)(uint32_t)(t1 - t0);
  if (err == DS_OK) {
    s_tx_sessions_ok++;
    bench_format_tx_report(&st, (uint32_t)total_bytes, elapsed_us,
                           s_out_buf, sizeof(s_out_buf));
    Serial.print(s_out_buf);
    Serial.println(F("TX_DONE status=OK"));
  } else {
    s_tx_sessions_err++;
    snprintf(s_out_buf, sizeof(s_out_buf),
             "TX_DONE status=ERR code=%s frames=%lu retries=%lu",
             ds_diag_err_name(err),
             (unsigned long)st.total_tx_frames,
             (unsigned long)st.retransmissions);
    Serial.println(s_out_buf);
  }
}

static void process_cli_line(char *line) {
  while (*line == ' ' || *line == '\t') {
    line++;
  }
  size_t len = strlen(line);
  while (len > 0U && (line[len - 1U] == ' ' || line[len - 1U] == '\t' ||
                      line[len - 1U] == '\r' || line[len - 1U] == '\n')) {
    line[--len] = '\0';
  }
  if (len == 0U) {
    print_prompt();
    return;
  }

  if (strcmp(line, "help") == 0) {
    print_help();
  } else if (strcmp(line, "status") == 0) {
    print_status();
  } else if (strcmp(line, "trace") == 0) {
    handle_trace_cmd(NULL);
  } else if (strncmp(line, "trace ", 6) == 0) {
    handle_trace_cmd(line + 6);
  } else if (strcmp(line, "idle") == 0) {
    enter_idle();
  } else if (strcmp(line, "pincheck") == 0) {
    run_pincheck();
  } else if (strcmp(line, "rx") == 0) {
    init_handles();
    if (s_rx != NULL) {
      s_rx_active = true;
      Serial.println(F("RX_READY (listening on GPIO4/D2=D, GPIO5/D1=S)"));
    } else {
      Serial.println(F("RX_ERR handle_null"));
    }
  } else if (strncmp(line, "tx ", 3) == 0) {
    handle_tx_cmd(line + 3);
  } else if (strcmp(line, "tx") == 0) {
    Serial.println(F("USAGE: tx <bytes> [pattern] [max_rate] [session_id]"));
  } else {
    snprintf(s_out_buf, sizeof(s_out_buf), "ERR unknown_cmd: %s", line);
    Serial.println(s_out_buf);
  }
  print_prompt();
}

static void poll_serial_cli(void) {
  while (Serial.available() > 0) {
    int ch = Serial.read();
    if (ch < 0) {
      break;
    }
    if (ch == '\r' || ch == '\n') {
      if (s_cli_len > 0U) {
        s_cli_buf[s_cli_len] = '\0';
        s_cli_len = 0U;
        process_cli_line(s_cli_buf);
      }
    } else if (s_cli_len + 1U < CLI_BUF_SIZE) {
      s_cli_buf[s_cli_len++] = (char)ch;
    }
  }
}

void setup() {
  safe_pins_idle();
  Serial.begin(115200);
  /* Do NOT block on while (!Serial) */
  init_handles();
  snprintf(s_out_buf, sizeof(s_out_buf),
           "DS_BOOT8266 cpu_mhz=%u D=GPIO%d(D2) S=GPIO%d(D1) heap=%u",
           (unsigned)ESP.getCpuFreqMHz(), PIN_DS_D, PIN_DS_S,
           (unsigned)ESP.getFreeHeap());
  Serial.println(s_out_buf);
  print_prompt();
}

void loop() {
  poll_serial_cli();

  if (s_rx_active && s_rx != NULL) {
    ds_rx_stats_t st;
    memset(&st, 0, sizeof(st));
    ds_err_t err = ds_rx_receive_session(s_rx, RX_SLICE_MS, &st);
    if (err == DS_OK) {
      s_rx_sessions_ok++;
      bench_format_rx_report(&st, s_out_buf, sizeof(s_out_buf));
      Serial.print(s_out_buf);
      Serial.println(F("RX_DONE status=OK"));
      print_prompt();
    } else if (err != DS_ERR_TIMEOUT_WAKE) {
      s_rx_sessions_err++;
      safe_pins_idle();
      snprintf(s_out_buf, sizeof(s_out_buf),
               "RX_DONE status=ERR code=%s sid=%u bytes=%llu",
               ds_diag_err_name(err),
               (unsigned)st.session_id,
               (unsigned long long)st.valid_unique_payload_bytes);
      Serial.println(s_out_buf);
      print_prompt();
    }
    yield();
  } else {
    delay(2);
  }
}
