/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "esp_log.h"
#include "esp_err.h"
#include "esp_check.h"
#include "tinyusb_vbus_monitor.h"

#include "freertos/FreeRTOS.h"
#include "freertos/timers.h" // VBUS debounce timer is implemented using FreeRTOS timers
#include "driver/gpio.h"     // This implementation of VBUS monitoring is based on GPIO interrupt
#include "device/dcd.h"      // For sending events to TinyUSB DCD layer

const static char *TAG = "VBUS mon";

/**
 * @brief VBUS monitoring context
 *
 * Note: This is a single-threaded implementation, so only one instance of VBUS monitoring is supported
 */
typedef struct {
    gpio_num_t gpio_num;            /*!< GPIO number used for VBUS monitoring */
    TimerHandle_t debounce_timer;   /*!< Debounce timer handle */
    int port;                        /*!< USB port number */
} vbus_monitor_context_t;

static vbus_monitor_context_t s_vbus_ctx = {
    .gpio_num = GPIO_NUM_NC,
    .debounce_timer = NULL,
    .port = 0,
};

// -------------- VBUS Internal Logic ------------------

/**
 * @brief GPIO interrupt handler for VBUS monitoring io
 *
 * @param arg GPIO number
 */
static void vbus_io_cb(void *arg)
{
    (void) arg;
    // disable interrupts for a while to debounce
    gpio_intr_disable(s_vbus_ctx.gpio_num);

    bool vbus_curr_state = gpio_get_level(s_vbus_ctx.gpio_num);

    if (!vbus_curr_state) {
        // Falling edge detected, start the debounce timer
        BaseType_t yield = pdFALSE;
        if (xTimerStartFromISR(s_vbus_ctx.debounce_timer, &yield) != pdPASS) {
            ESP_EARLY_LOGE(TAG, "Failed to start VBUS debounce timer");
        }
        if (yield == pdTRUE) {
            portYIELD_FROM_ISR();
        }
    } else {
        // Ignore unexpected level, re-enable interrupt
        ESP_ERROR_CHECK(gpio_intr_enable(s_vbus_ctx.gpio_num));
    }
}

/**
 * @brief VBUS debounce timer callback
 *
 * @param xTimer Timer handle
 */
static void vbus_debounce_timer_cb(TimerHandle_t xTimer)
{
    bool vbus_curr_state = gpio_get_level(s_vbus_ctx.gpio_num);

    if (!vbus_curr_state) {
        // VBUS disconnected:
        // Send event to DCD layer so it can update its state machine and then inform the application layer (from TinyUSB task).
        dcd_event_bus_signal(s_vbus_ctx.port, DCD_EVENT_UNPLUGGED, false);
    }
    // Re-enable GPIO interrupt
    ESP_ERROR_CHECK(gpio_intr_enable(s_vbus_ctx.gpio_num));
}

// -------------- Public API ------------------

esp_err_t tinyusb_vbus_monitor_init(const tinyusb_vbus_monitor_config_t *config)
{
    ESP_RETURN_ON_FALSE(config != NULL, ESP_ERR_INVALID_ARG, TAG, "Invalid argument: config is NULL");

    esp_err_t ret;
    // There could be only one instance of VBUS monitoring
    if (s_vbus_ctx.debounce_timer != NULL) {
        ESP_LOGE(TAG, "Already initialized");
        return ESP_ERR_INVALID_STATE;
    }

    s_vbus_ctx.gpio_num   = config->gpio_num;
    s_vbus_ctx.port       = config->port;

    // VBUS Debounce timer
    s_vbus_ctx.debounce_timer = xTimerCreate("vbus_debounce_timer",
                                             pdMS_TO_TICKS(config->debounce_delay_ms),
                                             pdFALSE,
                                             NULL,
                                             vbus_debounce_timer_cb);

    if (s_vbus_ctx.debounce_timer == NULL) {
        ESP_LOGE(TAG, "Create VBUS debounce timer failed");
        return ESP_ERR_NO_MEM;
    }

    // Init gpio IRQ for VBUS monitoring
    const gpio_config_t vbus_io_cfg = {
        .pin_bit_mask = BIT64(s_vbus_ctx.gpio_num),
        .mode = GPIO_MODE_INPUT,
        .intr_type = GPIO_INTR_NEGEDGE,
        .hys_ctrl_mode = GPIO_HYS_SOFT_ENABLE, // Enable hysteresis. Low->High = 1.7V, High->Low = 1.4V
    };

    ret = gpio_config(&vbus_io_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure VBUS GPIO%d: %s", s_vbus_ctx.gpio_num, esp_err_to_name(ret));
        goto gpio_fail;
    }

    ret = gpio_isr_handler_add(s_vbus_ctx.gpio_num, vbus_io_cb, (void *) NULL);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add ISR handler for GPIO%d: %s", s_vbus_ctx.gpio_num, esp_err_to_name(ret));
        goto isr_err;
    }

    ESP_LOGD(TAG, "Init GPIO%d, debounce delay: %"PRIu32" ms", config->gpio_num, config->debounce_delay_ms);
    return ESP_OK;

isr_err:
    gpio_reset_pin(s_vbus_ctx.gpio_num);
    s_vbus_ctx.gpio_num = GPIO_NUM_NC;
gpio_fail:
    if (s_vbus_ctx.debounce_timer) {
        xTimerDelete(s_vbus_ctx.debounce_timer, 0);
        s_vbus_ctx.debounce_timer = NULL;
    }
    return ret;
}

void tinyusb_vbus_monitor_deinit(void)
{
    if (s_vbus_ctx.debounce_timer == NULL) {
        return;
    }
    // Reset GPIO to the default state
    ESP_ERROR_CHECK(gpio_reset_pin(s_vbus_ctx.gpio_num));
    // Remove gpio IRQ for VBUS monitoring - this can fail only if another thread uninstalled GPIO ISR service-> nothing to do if it fails
    gpio_isr_handler_remove(s_vbus_ctx.gpio_num);
    s_vbus_ctx.gpio_num = GPIO_NUM_NC;

    // Disable Debounce timer
    if (xTimerIsTimerActive(s_vbus_ctx.debounce_timer) == pdTRUE) {
        xTimerStop(s_vbus_ctx.debounce_timer, 0);
    }
    xTimerDelete(s_vbus_ctx.debounce_timer, 0);
    s_vbus_ctx.debounce_timer = NULL;

    ESP_LOGD(TAG, "Deinit");
}
