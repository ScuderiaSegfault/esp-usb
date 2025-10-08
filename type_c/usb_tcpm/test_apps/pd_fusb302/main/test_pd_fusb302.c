/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "sdkconfig.h"
#include "esp_event.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "usb/usb_tcpm.h"
#include "usb/fusb302.h"
#include "unity.h"

static const char *TAG = "test_typec_fusb302";
#define VBUS_GPIO_PH CONFIG_TEST_VBUS_GPIO_PH   // active-high enable
#define VBUS_GPIO_N  CONFIG_TEST_VBUS_GPIO_N    // active-low enable (e.g., PW2609A)

/* --- I2C master bus --- */
#define I2C_SDA CONFIG_TEST_I2C_SDA_GPIO
#define I2C_SCL CONFIG_TEST_I2C_SCL_GPIO
#define INT_GPIO CONFIG_TEST_FUSB_INT_GPIO
#define FUSB_ADDR_7B 0x22

/* ===== Event callback ===== */
static void on_usb_tcpm_event(void *handler_arg, esp_event_base_t base, int32_t id, void *event_data)
{
    (void)handler_arg;
    (void)base;

    switch (id) {
    case USB_TCPM_EVENT_SINK_ATTACHED:
    case USB_TCPM_EVENT_SOURCE_ATTACHED: {
        const usb_tcpm_evt_attached_t *attached_event = (const usb_tcpm_evt_attached_t *)event_data;
        const char *role = (id == USB_TCPM_EVENT_SOURCE_ATTACHED) ? "SRC" : "SNK";
        const uint32_t rp_current_ma = attached_event ? attached_event->rp_cur_ma : 0;
        const bool cc2_active = attached_event ? attached_event->cc2_active : false;
        ESP_LOGI(TAG, "%s ATTACHED: cc2=%d, rp=%u mA", role, cc2_active, (unsigned)rp_current_ma);
        break;
    }
    case USB_TCPM_EVENT_SINK_DETACHED:
    case USB_TCPM_EVENT_SOURCE_DETACHED:
        ESP_LOGI(TAG, "%s DETACHED",
                 (id == USB_TCPM_EVENT_SOURCE_DETACHED) ? "SRC" : "SNK");
        break;
    case USB_TCPM_EVENT_ERROR:
    default:
        ESP_LOGW(TAG, "EVENT %d", (int)id);
        break;
    }
}

TEST_CASE("memory_leakage", "[type_c]")
{
    esp_err_t loop_err = esp_event_loop_create_default();
    TEST_ASSERT_TRUE_MESSAGE(loop_err == ESP_OK || loop_err == ESP_ERR_INVALID_STATE,
                             "Failed to create default event loop");
    const bool created_default_loop = (loop_err == ESP_OK);

    ESP_ERROR_CHECK(usb_tcpm_install(NULL));

    esp_err_t isr_err = gpio_install_isr_service(0);
    TEST_ASSERT_TRUE_MESSAGE(isr_err == ESP_OK || isr_err == ESP_ERR_INVALID_STATE,
                             "Failed to install GPIO ISR service");
    const bool created_isr_service = (isr_err == ESP_OK);

    i2c_master_bus_handle_t bus = NULL;
    const i2c_master_bus_config_t bus_cfg = {
        .i2c_port = 0,                         /* use I2C0 */
        .sda_io_num = I2C_SDA,
        .scl_io_num = I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags = { .enable_internal_pullup = 1 },
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus));

    /* --- Create typec port (FUSB302 backend) --- */
    usb_tcpm_port_handle_t port = NULL;

    const usb_tcpm_port_config_t port_cfg = {
        .task_stack = 4096,
        .task_prio  = 5,
        .default_power_role = USB_TCPM_PWR_SINK,
        .rp_current = USB_TCPM_RP_1A5,
        .src_vbus_gpio   = VBUS_GPIO_PH,
        .src_vbus_gpio_n = VBUS_GPIO_N,
    };

    const usb_tcpm_fusb302_config_t hw = {
        .i2c_bus  = bus,
        .i2c_addr_7b = FUSB_ADDR_7B,
        .gpio_int = INT_GPIO,
    };

    ESP_ERROR_CHECK(esp_event_handler_register(
                        USB_TCPM_EVENT,
                        ESP_EVENT_ANY_ID,
                        &on_usb_tcpm_event, NULL));
    ESP_ERROR_CHECK(usb_tcpm_port_create_fusb302(&port_cfg, &hw, &port));
    ESP_LOGI(TAG, "Waiting for attach/detach events...");

    vTaskDelay(pdMS_TO_TICKS(200));

    ESP_ERROR_CHECK(usb_tcpm_port_destroy(port));
    ESP_ERROR_CHECK(esp_event_handler_unregister(
                        USB_TCPM_EVENT,
                        ESP_EVENT_ANY_ID,
                        &on_usb_tcpm_event));
    ESP_ERROR_CHECK(i2c_del_master_bus(bus));
    ESP_ERROR_CHECK(usb_tcpm_uninstall());

    if (created_default_loop) {
        ESP_ERROR_CHECK(esp_event_loop_delete_default());
    }
    if (created_isr_service) {
        gpio_uninstall_isr_service();
    }
    vTaskDelay(pdMS_TO_TICKS(200));
}
