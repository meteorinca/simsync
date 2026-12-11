#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gptimer.h"
#include "esp_log.h"
#include "sdkconfig.h"

#include "nvs_store.h"
#include "pot_uart.h"
#include "limit_switches.h"
#include "mcpwm_drive.h"
#include "control_loop.h"
#include "usb_protocol.h"

static const char *TAG = "safemotion";
static TaskHandle_t s_rt_task_handle = NULL;

static bool IRAM_ATTR on_rt_timer_alarm(gptimer_handle_t timer,
                                        const gptimer_alarm_event_data_t *edata,
                                        void *user_ctx) {
    (void)timer; (void)edata; (void)user_ctx;
    BaseType_t hp_woken = pdFALSE;
    if (s_rt_task_handle != NULL) {
        vTaskNotifyGiveFromISR(s_rt_task_handle, &hp_woken);
    }
    return hp_woken == pdTRUE;
}

static void rt_control_task(void *arg) {
    (void)arg;
    while (1) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        control_loop_tick();
    }
}

void app_main(void) {
    ESP_LOGI(TAG, "=== SafeMotion ESP32-S3 Safety-First Motion Controller ===");

    ESP_ERROR_CHECK(nvs_store_init());
    ESP_ERROR_CHECK(limit_switches_init());
    ESP_ERROR_CHECK(mcpwm_drive_init()); // All IBT-2 EN pins start LOW!
    ESP_ERROR_CHECK(pot_uart_init());
    control_loop_init();
    ESP_ERROR_CHECK(usb_protocol_init());

    // Core 1: Deterministic 1 kHz real-time safety + PD control task
    xTaskCreatePinnedToCore(rt_control_task, "rt_ctrl", 4096, NULL,
                            configMAX_PRIORITIES - 1, &s_rt_task_handle, 1);

    // Core 0: Native USB Serial/JTAG binary protocol & NVS persistence
    xTaskCreatePinnedToCore(usb_protocol_task, "usb_proto", 6144, NULL,
                            5, NULL, 0);

    // Hardware 1 MHz gptimer firing Core 1 at exact CONFIG_SAFEMOTION_LOOP_HZ
    gptimer_handle_t timer = NULL;
    gptimer_config_t tcfg = {
        .clk_src       = GPTIMER_CLK_SRC_DEFAULT,
        .direction     = GPTIMER_COUNT_UP,
        .resolution_hz = 1000000,
    };
    ESP_ERROR_CHECK(gptimer_new_timer(&tcfg, &timer));

    gptimer_alarm_config_t alarm = {
        .alarm_count                = 1000000 / CONFIG_SAFEMOTION_LOOP_HZ,
        .reload_count               = 0,
        .flags.auto_reload_on_alarm = true,
    };
    ESP_ERROR_CHECK(gptimer_set_alarm_action(timer, &alarm));

    gptimer_event_callbacks_t cbs = { .on_alarm = on_rt_timer_alarm };
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(timer, &cbs, NULL));
    ESP_ERROR_CHECK(gptimer_enable(timer));
    ESP_ERROR_CHECK(gptimer_start(timer));

    ESP_LOGI(TAG, "System running: Arduino UART1 pots + 6x limit switches + 20kHz MCPWM + Native USB-C");
}
