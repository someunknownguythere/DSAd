#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "driver/gpio.h"
#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
#  include "driver/usb_serial_jtag.h"
#  include "driver/usb_serial_jtag_vfs.h"
#endif
#include "esp_chip_info.h"
#include "esp_rom_sys.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "bench_pattern.h"
#include "ds_diag.h"
#include "ds_rx.h"
#include "ds_tests.h"
#include "ds_tx.h"

/* Target pin mapping:
 *   ESP32-C3 (COM9): GPIO 3 = D, GPIO 4 = S  (GPIO 5..10 occupied! USB=18,19)
 *   ESP32 WROOM-32:  Tx GPIO 18 = D, 19 = S; Rx GPIO 25 = D, 26 = S (dual-core)
 */
#if CONFIG_IDF_TARGET_ESP32C3
#  define APP_TX_PIN_D  3
#  define APP_TX_PIN_S  4
#  define APP_RX_PIN_D  3
#  define APP_RX_PIN_S  4
#  define APP_DUAL_CORE 0
#elif CONFIG_IDF_TARGET_ESP32
#  define APP_TX_PIN_D  18
#  define APP_TX_PIN_S  19
#  define APP_RX_PIN_D  25
#  define APP_RX_PIN_S  26
#  define APP_DUAL_CORE 1
#else
#  error "Unsupported IDF target for ds_proto app pin map"
#endif

#define CLI_BUF_SIZE 160U
#define RX_SLICE_MS  500U

static volatile bool s_rx_active = false;
static uint8_t s_tx_pattern = BENCH_PAT_PRBS;
static uint8_t s_rx_pattern = BENCH_PAT_PRBS;
static uint8_t s_next_session_id = 1U;
static uint32_t s_rx_ok = 0U;
static uint32_t s_rx_err = 0U;
static uint32_t s_tx_ok = 0U;
static uint32_t s_tx_err = 0U;

static ds_tx_handle_t s_tx = NULL;
static ds_rx_handle_t s_rx = NULL;
static char s_out_buf[768];

static void safe_pin_pair_idle(int pin_d, int pin_s)
{
    uint64_t mask = (1ULL << (uint32_t)pin_d) | (1ULL << (uint32_t)pin_s);
    gpio_config_t cfg = {
        .pin_bit_mask = mask,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&cfg);
    gpio_set_drive_capability((gpio_num_t)pin_d, GPIO_DRIVE_CAP_0);
    gpio_set_drive_capability((gpio_num_t)pin_s, GPIO_DRIVE_CAP_0);
}

static void safe_all_idle(void)
{
    safe_pin_pair_idle(APP_TX_PIN_D, APP_TX_PIN_S);
#if APP_DUAL_CORE
    safe_pin_pair_idle(APP_RX_PIN_D, APP_RX_PIN_S);
#endif
}

static void print_prompt(void)
{
    printf("DS_READY>\n");
    fflush(stdout);
}

static void tx_fill_cb(uint32_t offset, uint8_t *dst, size_t len, void *user_ctx)
{
    (void)user_ctx;
    bench_pattern_fill(s_tx_pattern, offset, dst, len);
}

static void rx_session_start_cb(uint8_t session_id, uint8_t pattern_id,
                                uint32_t total_bytes, void *user_ctx)
{
    (void)session_id;
    (void)total_bytes;
    (void)user_ctx;
    s_rx_pattern = pattern_id;
}

static bool rx_payload_cb(uint32_t offset, const uint8_t *src, size_t len,
                          void *user_ctx)
{
    (void)user_ctx;
    return bench_pattern_verify(s_rx_pattern, offset, src, len, NULL);
}

static void ensure_handles(void)
{
    if (s_tx == NULL) {
        ds_tx_config_t tx_cfg = DS_TX_CONFIG_DEFAULT(APP_TX_PIN_D, APP_TX_PIN_S);
        tx_cfg.enable_trace = true;
        tx_cfg.fill_payload_cb = tx_fill_cb;
        ds_err_t err = ds_tx_init(&tx_cfg, &s_tx);
        if (err != DS_OK) {
            printf("ERR ds_tx_init=%s\n", ds_diag_err_name(err));
        }
    }
    if (s_rx == NULL) {
        ds_rx_config_t rx_cfg = DS_RX_CONFIG_DEFAULT(APP_RX_PIN_D, APP_RX_PIN_S);
        rx_cfg.enable_trace = true;
        rx_cfg.on_session_start_cb = rx_session_start_cb;
        rx_cfg.on_payload_cb = rx_payload_cb;
        ds_err_t err = ds_rx_init(&rx_cfg, &s_rx);
        if (err != DS_OK) {
            printf("ERR ds_rx_init=%s\n", ds_diag_err_name(err));
        }
    }
}

static void run_pincheck(void)
{
    bool was_rx = s_rx_active;
    s_rx_active = false;
    printf("PINCHECK_START D=GPIO%d S=GPIO%d\n", APP_TX_PIN_D, APP_TX_PIN_S);

    int d0 = gpio_get_level((gpio_num_t)APP_TX_PIN_D);
    int s0 = gpio_get_level((gpio_num_t)APP_TX_PIN_S);
    printf("P0_IDLE read(D=%d,S=%d)\n", d0, s0);

    uint64_t mask = (1ULL << APP_TX_PIN_D) | (1ULL << APP_TX_PIN_S);
    gpio_set_level((gpio_num_t)APP_TX_PIN_D, 1);
    gpio_set_level((gpio_num_t)APP_TX_PIN_S, 1);
    gpio_config_t od = {
        .pin_bit_mask = mask,
        .mode = GPIO_MODE_INPUT_OUTPUT_OD,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&od);
    gpio_set_drive_capability((gpio_num_t)APP_TX_PIN_D, GPIO_DRIVE_CAP_0);
    gpio_set_drive_capability((gpio_num_t)APP_TX_PIN_S, GPIO_DRIVE_CAP_0);

    gpio_set_level((gpio_num_t)APP_TX_PIN_D, 0);
    gpio_set_level((gpio_num_t)APP_TX_PIN_S, 1);
    vTaskDelay(pdMS_TO_TICKS(20));
    printf("P1_PULL_D read(D=%d,S=%d)\n",
           gpio_get_level((gpio_num_t)APP_TX_PIN_D),
           gpio_get_level((gpio_num_t)APP_TX_PIN_S));

    gpio_set_level((gpio_num_t)APP_TX_PIN_D, 1);
    gpio_set_level((gpio_num_t)APP_TX_PIN_S, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    printf("P2_PULL_S read(D=%d,S=%d)\n",
           gpio_get_level((gpio_num_t)APP_TX_PIN_D),
           gpio_get_level((gpio_num_t)APP_TX_PIN_S));

    gpio_set_level((gpio_num_t)APP_TX_PIN_D, 0);
    gpio_set_level((gpio_num_t)APP_TX_PIN_S, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    printf("P3_PULL_BOTH read(D=%d,S=%d)\n",
           gpio_get_level((gpio_num_t)APP_TX_PIN_D),
           gpio_get_level((gpio_num_t)APP_TX_PIN_S));

    gpio_set_level((gpio_num_t)APP_TX_PIN_D, 1);
    gpio_set_level((gpio_num_t)APP_TX_PIN_S, 1);
    safe_all_idle();
    printf("PINCHECK_DONE\n");
    s_rx_active = was_rx;
}

static void emit_raw_pulse_pair(uint32_t low_us)
{
    uint64_t mask = (1ULL << APP_TX_PIN_D) | (1ULL << APP_TX_PIN_S);
    gpio_set_level((gpio_num_t)APP_TX_PIN_D, 1);
    gpio_set_level((gpio_num_t)APP_TX_PIN_S, 1);
    gpio_config_t pp = {
        .pin_bit_mask = mask,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&pp);
    gpio_set_level((gpio_num_t)APP_TX_PIN_D, 0);
    gpio_set_level((gpio_num_t)APP_TX_PIN_S, 0);
    esp_rom_delay_us(low_us);
    gpio_set_level((gpio_num_t)APP_TX_PIN_D, 1);
    gpio_set_level((gpio_num_t)APP_TX_PIN_S, 1);
    esp_rom_delay_us(40U);
    safe_pin_pair_idle(APP_TX_PIN_D, APP_TX_PIN_S);
}

static void emit_fault_frame_rate0(const uint8_t *bytes, size_t len, bool ds_viol)
{
    uint64_t mask = (1ULL << APP_TX_PIN_D) | (1ULL << APP_TX_PIN_S);
    gpio_set_level((gpio_num_t)APP_TX_PIN_D, 1);
    gpio_set_level((gpio_num_t)APP_TX_PIN_S, 1);
    gpio_config_t pp = {
        .pin_bit_mask = mask,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&pp);

    /* SOF (0,0) */
    gpio_set_level((gpio_num_t)APP_TX_PIN_D, 0);
    gpio_set_level((gpio_num_t)APP_TX_PIN_S, 0);
    esp_rom_delay_us(40U);
    uint8_t d = 0U, s = 0U;

    size_t total_bits = len * 8U;
    for (size_t i = 0U; i < total_bits; i++) {
        uint8_t bit = (uint8_t)((bytes[i >> 3] >> (7U - (i & 7U))) & 1U);
        if (ds_viol && i == 5U) {
            d ^= 1U;
            s ^= 1U; /* Intentional DS violation */
        } else if (bit != d) {
            d = bit;
        } else {
            s ^= 1U;
        }
        gpio_set_level((gpio_num_t)APP_TX_PIN_D, d);
        gpio_set_level((gpio_num_t)APP_TX_PIN_S, s);
        esp_rom_delay_us(40U);
    }
    gpio_set_level((gpio_num_t)APP_TX_PIN_D, 1);
    gpio_set_level((gpio_num_t)APP_TX_PIN_S, 1);
    esp_rom_delay_us(40U);
    safe_pin_pair_idle(APP_TX_PIN_D, APP_TX_PIN_S);
}

static void handle_tx_fault(const char *arg)
{
    s_rx_active = false;
    safe_all_idle();

    if (strcmp(arg, "none") == 0 || strcmp(arg, "0") == 0) {
        printf("TX_FAULT mode=none\n");
    } else if (strcmp(arg, "short_wake") == 0 || strcmp(arg, "4") == 0) {
        emit_raw_pulse_pair(20U);
        printf("TX_FAULT mode=short_wake width_us=20\n");
    } else if (strcmp(arg, "false_wake") == 0 || strcmp(arg, "5") == 0) {
        emit_raw_pulse_pair(150U);
        printf("TX_FAULT mode=false_wake width_us=150\n");
    } else if (strcmp(arg, "bad_crc") == 0 || strcmp(arg, "1") == 0) {
        uint8_t frame[8] = { 0x04U, 0x00U, 0xAAU, 0x55U, 0xAAU, 0x55U, 0xDEU, 0xADU };
        emit_raw_pulse_pair(150U);
        esp_rom_delay_us(200U);
        emit_fault_frame_rate0(frame, sizeof(frame), false);
        printf("TX_FAULT mode=bad_crc sent=8B\n");
    } else if (strcmp(arg, "early_stop") == 0 || strcmp(arg, "2") == 0) {
        uint8_t frame[2] = { 0x10U, 0x00U };
        emit_fault_frame_rate0(frame, sizeof(frame), false);
        printf("TX_FAULT mode=early_stop sent=2B\n");
    } else if (strcmp(arg, "ds_viol") == 0 || strcmp(arg, "6") == 0) {
        uint8_t frame[6] = { 0x02U, 0x00U, 0x11U, 0x22U, 0x00U, 0x00U };
        emit_fault_frame_rate0(frame, sizeof(frame), true);
        printf("TX_FAULT mode=ds_viol sent=6B\n");
    } else if (strcmp(arg, "resync") == 0 || strcmp(arg, "3") == 0) {
        ensure_handles();
        if (s_tx != NULL) {
            uint8_t sid = (s_next_session_id > 1U) ? (uint8_t)(s_next_session_id - 1U) : 1U;
            ds_tx_stats_t st;
            memset(&st, 0, sizeof(st));
            ds_err_t err = ds_tx_send_stream(s_tx, sid, s_tx_pattern, 32U, &st);
            safe_all_idle();
            printf("TX_FAULT mode=resync sid=%u err=%s\n", (unsigned)sid, ds_diag_err_name(err));
        }
    } else {
        printf("USAGE: tx_fault <none|bad_crc|early_stop|resync|short_wake|false_wake|ds_viol>\n");
    }
}

static void handle_tx_cmd(const char *args)
{
    s_rx_active = false;
    safe_all_idle();
    ensure_handles();
    if (s_tx == NULL) {
        printf("TX_ERR handle_null\n");
        return;
    }

    unsigned long total_bytes = 256UL;
    unsigned long pattern = BENCH_PAT_PRBS;
    unsigned long max_rate = (unsigned long)(DS_RATE_COUNT - 1U);
    unsigned long sid = (unsigned long)s_next_session_id;

    int parsed = sscanf(args, "%lu %lu %lu %lu", &total_bytes, &pattern, &max_rate, &sid);
    if (parsed < 1) {
        printf("USAGE: tx <bytes> [pattern] [max_rate] [session_id]\n");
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
    (void)ds_tx_set_rate_cfg(s_tx, 0U, 0U, (uint8_t)max_rate);

    printf("TX_START sid=%lu bytes=%lu pat=%s(%lu) max_rate=%lu\n",
           sid, total_bytes, bench_pattern_name(s_tx_pattern), pattern, max_rate);
    fflush(stdout);

    ds_tx_stats_t st;
    memset(&st, 0, sizeof(st));
    int64_t t0 = esp_timer_get_time();
    ds_err_t err = ds_tx_send_stream(s_tx, (uint8_t)sid, s_tx_pattern,
                                     (uint32_t)total_bytes, &st);
    int64_t t1 = esp_timer_get_time();
    safe_all_idle();

    if (err == DS_OK) {
        s_tx_ok++;
        bench_format_tx_report(&st, (uint32_t)total_bytes, t1 - t0,
                               s_out_buf, sizeof(s_out_buf));
        printf("%sTX_DONE status=OK\n", s_out_buf);
    } else {
        s_tx_err++;
        printf("TX_DONE status=ERR code=%s frames=%" PRIu32 " retries=%" PRIu32 "\n",
               ds_diag_err_name(err), st.total_tx_frames, st.retransmissions);
    }
}

static void print_help(void)
{
    printf("Commands:\n");
    printf("  help\n");
    printf("  status\n");
    printf("  test\n");
    printf("  trace [tx|rx]\n");
    printf("  rx\n");
    printf("  tx <bytes> [pattern] [max_rate] [session_id]\n");
    printf("  tx_fault <none|bad_crc|early_stop|resync|short_wake|false_wake|ds_viol>\n");
    printf("  idle\n");
    printf("  pincheck\n");
}

static void dump_trace_buf(const char *label, const ds_trace_buf_t *tb)
{
    static ds_trace_event_t s_snap[DS_TRACE_CAPACITY];
    static char s_line[128];
    if (tb == NULL) {
        printf("TRACE %s: null\n", label);
        return;
    }
    size_t n = ds_diag_snapshot(tb, s_snap, DS_TRACE_CAPACITY);
    size_t start = (n > 24U) ? (n - 24U) : 0U;
    printf("TRACE %s total=%" PRIu32 " stored=%u showing=%u\n",
           label, tb->total_ev, (unsigned)n, (unsigned)(n - start));
    for (size_t i = start; i < n; i++) {
        ds_diag_format_event(&s_snap[i], s_line, sizeof(s_line));
        printf("  %s\n", s_line);
    }
}

static void handle_trace_cmd(const char *arg)
{
    if (arg == NULL || arg[0] == '\0') {
        dump_trace_buf("TX", (s_tx != NULL) ? ds_tx_get_trace(s_tx) : NULL);
        dump_trace_buf("RX", (s_rx != NULL) ? ds_rx_get_trace(s_rx) : NULL);
    } else if (strcmp(arg, "tx") == 0) {
        dump_trace_buf("TX", (s_tx != NULL) ? ds_tx_get_trace(s_tx) : NULL);
    } else if (strcmp(arg, "rx") == 0) {
        dump_trace_buf("RX", (s_rx != NULL) ? ds_rx_get_trace(s_rx) : NULL);
    } else {
        printf("USAGE: trace [tx|rx]\n");
    }
}

static void print_status(void)
{
    printf("STATUS target=%s dual_core=%d mode=%s heap=%" PRIu32
           " D(GPIO%d)=%d S(GPIO%d)=%d rx_ok=%" PRIu32 " rx_err=%" PRIu32
           " tx_ok=%" PRIu32 " tx_err=%" PRIu32 "\n",
#if CONFIG_IDF_TARGET_ESP32C3
           "esp32c3",
#elif CONFIG_IDF_TARGET_ESP32
           "esp32",
#else
           "unknown",
#endif
           APP_DUAL_CORE,
           s_rx_active ? "RX" : "IDLE",
           esp_get_free_heap_size(),
           APP_TX_PIN_D, gpio_get_level((gpio_num_t)APP_TX_PIN_D),
           APP_TX_PIN_S, gpio_get_level((gpio_num_t)APP_TX_PIN_S),
           s_rx_ok, s_rx_err, s_tx_ok, s_tx_err);
}

static void process_cli_line(char *line)
{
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
    } else if (strcmp(line, "test") == 0) {
        s_rx_active = false;
        safe_all_idle();
        (void)ds_tests_run_all(NULL);
    } else if (strcmp(line, "trace") == 0) {
        handle_trace_cmd(NULL);
    } else if (strncmp(line, "trace ", 6) == 0) {
        handle_trace_cmd(line + 6);
    } else if (strcmp(line, "idle") == 0) {
        s_rx_active = false;
        safe_all_idle();
        printf("STATE IDLE (INPUT + PULL-UP)\n");
    } else if (strcmp(line, "pincheck") == 0) {
        run_pincheck();
    } else if (strcmp(line, "rx") == 0) {
        ensure_handles();
        if (s_rx != NULL) {
            s_rx_active = true;
            printf("RX_READY (listening on GPIO%d=D, GPIO%d=S)\n",
                   APP_RX_PIN_D, APP_RX_PIN_S);
        } else {
            printf("RX_ERR handle_null\n");
        }
    } else if (strncmp(line, "tx ", 3) == 0) {
        handle_tx_cmd(line + 3);
    } else if (strcmp(line, "tx") == 0) {
        printf("USAGE: tx <bytes> [pattern] [max_rate] [session_id]\n");
    } else if (strncmp(line, "tx_fault ", 9) == 0) {
        handle_tx_fault(line + 9);
    } else if (strcmp(line, "tx_fault") == 0) {
        printf("USAGE: tx_fault <none|bad_crc|early_stop|resync|short_wake|false_wake|ds_viol>\n");
    } else {
        printf("ERR unknown_cmd: %s\n", line);
    }
    print_prompt();
}

static void rx_poll_once(void)
{
    if (!s_rx_active || s_rx == NULL) {
        return;
    }
    ds_rx_stats_t st;
    memset(&st, 0, sizeof(st));
    ds_err_t err = ds_rx_receive_session(s_rx, RX_SLICE_MS, &st);
    if (err == DS_OK) {
        s_rx_ok++;
        bench_format_rx_report(&st, s_out_buf, sizeof(s_out_buf));
        printf("%sRX_DONE status=OK\n", s_out_buf);
        print_prompt();
    } else if (err != DS_ERR_TIMEOUT_WAKE) {
        s_rx_err++;
        safe_pin_pair_idle(APP_RX_PIN_D, APP_RX_PIN_S);
        printf("RX_DONE status=ERR code=%s sid=%u bytes=%" PRIu64 "\n",
               ds_diag_err_name(err), (unsigned)st.session_id,
               st.valid_unique_payload_bytes);
        print_prompt();
    }
}

#if APP_DUAL_CORE
static void rx_worker_task(void *arg)
{
    (void)arg;
    while (1) {
        if (s_rx_active && s_rx != NULL) {
            rx_poll_once();
        } else {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
}
#endif

static void cli_loop_task(void *arg)
{
    (void)arg;
    static char cli_buf[CLI_BUF_SIZE];
    size_t cli_len = 0U;

    setvbuf(stdin, NULL, _IONBF, 0);
#if !CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
    int fd = fileno(stdin);
    int flags = fcntl(fd, F_GETFL, 0);
    if (flags >= 0) {
        (void)fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    }
#endif

    while (1) {
        for (;;) {
            unsigned char ch = 0U;
#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
            int n = usb_serial_jtag_read_bytes(&ch, 1U, 0U);
            if (n <= 0) {
                break;
            }
#else
            ssize_t n = read(fd, &ch, 1);
            if (n <= 0) {
                if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
                    /* ignore transient read error */
                }
                break;
            }
#endif
            if (ch == '\r' || ch == '\n') {
                if (cli_len > 0U) {
                    cli_buf[cli_len] = '\0';
                    cli_len = 0U;
                    process_cli_line(cli_buf);
                }
            } else if (cli_len + 1U < CLI_BUF_SIZE) {
                cli_buf[cli_len++] = (char)ch;
            }
        }

#if !APP_DUAL_CORE
        if (s_rx_active && s_rx != NULL) {
            rx_poll_once();
        } else {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
#else
        vTaskDelay(pdMS_TO_TICKS(10));
#endif
    }
}

void app_main(void)
{
    safe_all_idle();
#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
    usb_serial_jtag_driver_config_t usj_cfg = {
        .tx_buffer_size = 512U,
        .rx_buffer_size = 512U,
    };
    if (usb_serial_jtag_driver_install(&usj_cfg) == ESP_OK) {
        usb_serial_jtag_vfs_use_driver();
    }
#endif
    ensure_handles();

    esp_chip_info_t info;
    esp_chip_info(&info);
    printf("DS_BOOT cores=%d rev=%u tx_d=%d tx_s=%d rx_d=%d rx_s=%d heap=%" PRIu32 "\n",
           info.cores, (unsigned)info.revision,
           APP_TX_PIN_D, APP_TX_PIN_S, APP_RX_PIN_D, APP_RX_PIN_S,
           esp_get_free_heap_size());
    print_prompt();

#if APP_DUAL_CORE
    xTaskCreatePinnedToCore(rx_worker_task, "ds_rx", 6144, NULL, 10, NULL, 1);
    xTaskCreatePinnedToCore(cli_loop_task, "ds_cli_tx", 8192, NULL, 8, NULL, 0);
#else
    xTaskCreate(cli_loop_task, "ds_cli", 8192, NULL, 8, NULL);
#endif
}
