/*
 * Vi du toi gian kieu Wire.h su dung facade ds_proto.h (1 dong gui / 1 dong nghe).
 *
 * Mac dinh cau hinh cho ESP32-WROOM-32 dual-core (noi day TX -> RX):
 *   TX (Core 0): D = GPIO18, S = GPIO19
 *   RX (Core 1): D = GPIO25, S = GPIO26
 *   (Tren C++ / Arduino co the dung: DSWire wire; wire.begin(18, 19); wire.send("Hi");)
 */

#include <stdio.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "ds_proto.h"

#define TAG "ds_example"

static ds_link_t s_tx;
static ds_link_t s_rx;

static void rx_task(void *arg)
{
    (void)arg;
    static char buf[256];

    if (ds_begin(&s_rx, 25, 26) != DS_OK) {
        ESP_LOGE(TAG, "ds_begin RX loi");
        vTaskDelete(NULL);
        return;
    }

    for (;;) {
        int n = ds_receive(&s_rx, buf, sizeof(buf) - 1U, 500U);
        if (n > 0) {
            buf[n] = '\0';
            ESP_LOGI(TAG, "RX (%d B): %s", n, buf);
        } else if (n < 0) {
            ESP_LOGW(TAG, "RX loi: %s", ds_diag_err_name(ds_last_err(&s_rx)));
        }
    }
}

static void tx_task(void *arg)
{
    (void)arg;
    static char msg[64];
    uint32_t counter = 0U;

    if (ds_begin(&s_tx, 18, 19) != DS_OK) {
        ESP_LOGE(TAG, "ds_begin TX loi");
        vTaskDelete(NULL);
        return;
    }
    vTaskDelay(pdMS_TO_TICKS(500));

    for (;;) {
        snprintf(msg, sizeof(msg), "Hello DS #%lu", (unsigned long)counter++);
        ds_err_t err = ds_send_str(&s_tx, msg);
        if (err == DS_OK) {
            ESP_LOGI(TAG, "TX OK: %s", msg);
        } else {
            ESP_LOGW(TAG, "TX loi: %s", ds_diag_err_name(err));
        }
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

void app_main(void)
{
#if !CONFIG_FREERTOS_UNICORE
    xTaskCreatePinnedToCore(rx_task, "ds_rx", 6144, NULL, 10, NULL, 1);
    xTaskCreatePinnedToCore(tx_task, "ds_tx", 6144, NULL,  8, NULL, 0);
#else
    xTaskCreate(rx_task, "ds_rx", 6144, NULL, 10, NULL);
#endif
}
