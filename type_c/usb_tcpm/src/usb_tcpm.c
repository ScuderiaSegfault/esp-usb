/*
 * SPDX-FileCopyrightText: 2025-2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "esp_check.h"
#include "esp_log.h"

#include "usb/usb_tcpm.h"
#include "usb_tcpm_backend.h"

#define TAG "usb_tcpm"

/* Define the event base */
ESP_EVENT_DEFINE_BASE(USB_TCPM_EVENT);

/* ---------- Per-port context ---------- */
/**
 * @brief Per-port runtime context.
 */
typedef struct typec_port {
    void *backend_ctx; /**< Backend device handle. */
    const typec_port_backend_t *backend; /**< Backend operations. */
    gpio_num_t gpio_int; /**< INT GPIO (active-low). */
    TaskHandle_t task; /**< Type-C task handle. */
    StaticSemaphore_t status_lock_storage; /**< Storage for status lock. */
    SemaphoreHandle_t status_lock; /**< Protects status snapshot fields. */
    bool attached; /**< True if attached. */
    bool cc2_active; /**< True if CC2 is active. */
    uint32_t rp_ma; /**< Advertised/observed Rp current in mA. */
    bool vbus_logged; /**< True once a VBUS event has been logged. */
    bool pending_attach; /**< True while waiting for VBUS after commit. */
    bool pending_attach_from_drp; /**< True if pending attach originated from DRP. */
    usb_tcpm_power_role_t role; /**< Current power role. */
    usb_tcpm_power_role_t policy_role; /**< Policy role for fallback decisions. */
    usb_tcpm_port_config_t cfg; /**< Configuration snapshot. */
} typec_port_t;

#define USB_TCPM_STATUS_LOCK(ctx) do { \
    if ((ctx)->status_lock) { \
        (void)xSemaphoreTake((ctx)->status_lock, portMAX_DELAY); \
    } \
} while (0)
#define USB_TCPM_STATUS_UNLOCK(ctx) do { \
    if ((ctx)->status_lock) { \
        (void)xSemaphoreGive((ctx)->status_lock); \
    } \
} while (0)

/* ---------- Tiny helpers ---------- */
static inline void usb_tcpm_emit_attached(typec_port_t *ctx)
{
    usb_tcpm_evt_attached_t evt = {
        .port       = (usb_tcpm_port_handle_t)ctx,
        .cc2_active = ctx->cc2_active,
        .rp_cur_ma  = ctx->rp_ma,
    };
    usb_tcpm_event_id_t event_id;
    if (ctx->role == USB_TCPM_PWR_SOURCE) {
        event_id = USB_TCPM_EVENT_SOURCE_ATTACHED;
    } else if (ctx->role == USB_TCPM_PWR_SINK) {
        event_id = USB_TCPM_EVENT_SINK_ATTACHED;
    } else {
        ESP_LOGW(TAG, "Attached event with non-source/sink role=%d", (int)ctx->role);
        return;
    }

    esp_err_t err = esp_event_post(
                        USB_TCPM_EVENT,
                        event_id,
                        &evt,
                        sizeof(evt),
                        portMAX_DELAY);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to post typec ATTACHED event: %s", esp_err_to_name(err));
    }
}

static inline void usb_tcpm_emit_detached(typec_port_t *ctx)
{
    (void)ctx; // if you don't yet have a payload

    usb_tcpm_event_id_t event_id;
    if (ctx->role == USB_TCPM_PWR_SOURCE) {
        event_id = USB_TCPM_EVENT_SOURCE_DETACHED;
    } else if (ctx->role == USB_TCPM_PWR_SINK) {
        event_id = USB_TCPM_EVENT_SINK_DETACHED;
    } else {
        ESP_LOGW(TAG, "Detached event with non-source/sink role=%d", (int)ctx->role);
        return;
    }

    esp_err_t err = esp_event_post(
                        USB_TCPM_EVENT,
                        event_id,
                        NULL,
                        0,
                        portMAX_DELAY);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to post typec DETACHED event: %s", esp_err_to_name(err));
    }
}

static inline void usb_tcpm_set_vbus_source(typec_port_t *ctx, bool enable)
{
    if (ctx->cfg.src_vbus_gpio != GPIO_NUM_NC) {
        gpio_set_level(ctx->cfg.src_vbus_gpio, enable); // active-high
    }
    if (ctx->cfg.src_vbus_gpio_n != GPIO_NUM_NC) {
        gpio_set_level(ctx->cfg.src_vbus_gpio_n, !enable); // active-low
    }
    ESP_LOGD(TAG, "VBUS=%d", enable);
}

static void usb_tcpm_handle_events(typec_port_t *ctx, typec_evt_mask_t ev)
{
    if (!(ev & (TYPEC_EVT_TOG | TYPEC_EVT_CC | TYPEC_EVT_VBUS))) {
        return;
    }

    if (ctx->role == USB_TCPM_PWR_DRP) {
        if (!(ev & TYPEC_EVT_TOG)) {
            return;
        }

        typec_cc_status_t st = {0};
        esp_err_t st_err = ctx->backend->get_status(ctx->backend_ctx, &st);
        if (st_err != ESP_OK) {
            ESP_LOGE(TAG, "get_status (DRP) failed: %s", esp_err_to_name(st_err));
            return;
        }

        usb_tcpm_power_role_t next_role = USB_TCPM_PWR_DRP;
        if (st.tog_result == TYPEC_TOG_RESULT_SRC) {
            next_role = USB_TCPM_PWR_SOURCE;
        } else if (st.tog_result == TYPEC_TOG_RESULT_SNK) {
            next_role = USB_TCPM_PWR_SINK;
        } else {
            return;
        }

        if (next_role == USB_TCPM_PWR_SINK) {
            usb_tcpm_set_vbus_source(ctx, false);
        }

        esp_err_t err = ctx->backend->set_role(ctx->backend_ctx, next_role);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "set_role(%d) failed: %s", (int)next_role, esp_err_to_name(err));
            return;
        }

        USB_TCPM_STATUS_LOCK(ctx);
        ctx->role = next_role;
        ctx->attached = false;
        ctx->cc2_active = false;
        ctx->rp_ma = 0;
        USB_TCPM_STATUS_UNLOCK(ctx);
        ctx->vbus_logged = false;
        ctx->pending_attach = false;
        ctx->pending_attach_from_drp = false;

        if (next_role == USB_TCPM_PWR_SOURCE) {
            if (ctx->backend->commit_attach) {
                esp_err_t c_err = ctx->backend->commit_attach(ctx->backend_ctx, st.cc2_active, true);
                if (c_err != ESP_OK) {
                    ESP_LOGE(TAG, "commit_attach failed: %s", esp_err_to_name(c_err));
                    return;
                }
            }
            USB_TCPM_STATUS_LOCK(ctx);
            ctx->attached   = true;
            ctx->cc2_active = st.cc2_active;
            ctx->rp_ma      = st.rp_cur_ma;
            USB_TCPM_STATUS_UNLOCK(ctx);

            usb_tcpm_set_vbus_source(ctx, true);
            if (ev & TYPEC_EVT_VBUS) {
                ctx->vbus_logged = true;
            }
            usb_tcpm_emit_attached(ctx);
            return;
        }

        if (next_role == USB_TCPM_PWR_SINK) {
            if (ctx->backend->commit_attach) {
                esp_err_t c_err = ctx->backend->commit_attach(ctx->backend_ctx, st.cc2_active, false);
                if (c_err != ESP_OK) {
                    ESP_LOGE(TAG, "commit_attach failed: %s", esp_err_to_name(c_err));
                    return;
                }
            }
            ctx->pending_attach = true;
            ctx->pending_attach_from_drp = true;
            ctx->vbus_logged = false;
            USB_TCPM_STATUS_LOCK(ctx);
            ctx->cc2_active = st.cc2_active;
            ctx->rp_ma = st.rp_cur_ma;
            USB_TCPM_STATUS_UNLOCK(ctx);
            if (ev & TYPEC_EVT_VBUS) {
                ctx->vbus_logged = true;
            }
            return;
        }
        return;
    }

    if (ctx->role == USB_TCPM_PWR_SOURCE) {
        if (!ctx->attached) {
            if (!(ev & TYPEC_EVT_TOG)) {
                return;
            }
        } else {
            if (!(ev & TYPEC_EVT_CC)) {
                return;
            }
        }

        typec_cc_status_t st = {0};
        esp_err_t st_err = ctx->backend->get_status(ctx->backend_ctx, &st);
        if (st_err != ESP_OK) {
            ESP_LOGE(TAG, "get_status (SRC) failed: %s", esp_err_to_name(st_err));
            return;
        }

        if (!ctx->attached) {
            if (st.tog_result != TYPEC_TOG_RESULT_SRC) {
                return;
            }

            if (ctx->backend->commit_attach) {
                esp_err_t c_err = ctx->backend->commit_attach(ctx->backend_ctx, st.cc2_active, true);
                if (c_err != ESP_OK) {
                    ESP_LOGE(TAG, "commit_attach failed: %s", esp_err_to_name(c_err));
                    return;
                }
            }
            USB_TCPM_STATUS_LOCK(ctx);
            ctx->attached   = true;
            ctx->cc2_active = st.cc2_active;
            ctx->rp_ma      = st.rp_cur_ma;
            USB_TCPM_STATUS_UNLOCK(ctx);
            ctx->vbus_logged = false;
            ctx->pending_attach = false;
            ctx->pending_attach_from_drp = false;

            usb_tcpm_set_vbus_source(ctx, true);
            if (ev & TYPEC_EVT_VBUS) {
                ctx->vbus_logged = true;
            }
            usb_tcpm_emit_attached(ctx);
            return;
        }

        if ((ev & TYPEC_EVT_VBUS) && !ctx->vbus_logged) {
            ctx->vbus_logged = true;
        }

        if (st.attached) {
            return;
        }

        USB_TCPM_STATUS_LOCK(ctx);
        ctx->attached = false;
        ctx->cc2_active = false;
        ctx->rp_ma = 0;
        USB_TCPM_STATUS_UNLOCK(ctx);
        ctx->vbus_logged = false;
        ctx->pending_attach = false;
        ctx->pending_attach_from_drp = false;

        usb_tcpm_set_vbus_source(ctx, false);
        usb_tcpm_emit_detached(ctx);

        if (ctx->policy_role == USB_TCPM_PWR_DRP) {
            esp_err_t err = ctx->backend->set_role(ctx->backend_ctx, USB_TCPM_PWR_DRP);
            if (err == ESP_OK) {
                USB_TCPM_STATUS_LOCK(ctx);
                ctx->role = USB_TCPM_PWR_DRP;
                USB_TCPM_STATUS_UNLOCK(ctx);
            } else {
                ESP_LOGE(TAG, "set_role(DRP) failed: %s", esp_err_to_name(err));
            }
        } else {
            esp_err_t err = ctx->backend->set_role(ctx->backend_ctx, USB_TCPM_PWR_SOURCE);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "set_role(SRC rearm) failed: %s", esp_err_to_name(err));
            }
        }
        return;
    }

    if (ctx->role == USB_TCPM_PWR_SINK) {
        if (ctx->pending_attach) {
            /* After commit_attach() we disable TOGGLE, so TOGSS is no longer meaningful here.
             * While pending_attach, only VBUS (and optionally CC) matters.
             */
            if (!(ev & (TYPEC_EVT_VBUS | TYPEC_EVT_CC))) {
                return;
            }

            typec_cc_status_t st = {0};
            esp_err_t st_err = ctx->backend->get_status(ctx->backend_ctx, &st);
            if (st_err != ESP_OK) {
                ESP_LOGE(TAG, "get_status (SNK pending) failed: %s", esp_err_to_name(st_err));
                return;
            }

            /* Optional cancel: if CC clearly disappeared while waiting for VBUS. */
            if ((ev & TYPEC_EVT_CC) && (st.rp_cur_ma == 0)) {
                ctx->pending_attach = false;
                ctx->pending_attach_from_drp = false;
                ctx->vbus_logged = false;
                // Re-arm toggle after commit_attach() disabled it.
                esp_err_t err = ctx->backend->set_role(ctx->backend_ctx, USB_TCPM_PWR_SINK);
                if (err != ESP_OK) {
                    ESP_LOGE(TAG, "set_role(SNK rearm) failed: %s", esp_err_to_name(err));
                } else {
                    USB_TCPM_STATUS_LOCK(ctx);
                    ctx->role = USB_TCPM_PWR_SINK;
                    USB_TCPM_STATUS_UNLOCK(ctx);
                }
                return;
            }

            if (!st.vbus_ok) {
                if ((ev & TYPEC_EVT_VBUS) && !ctx->vbus_logged) {
                    ctx->vbus_logged = true;
                }
                return;
            }

            /* VBUS is present => now we are really attached as Sink. */
            USB_TCPM_STATUS_LOCK(ctx);
            ctx->attached = true;
            ctx->rp_ma = st.rp_cur_ma;
            USB_TCPM_STATUS_UNLOCK(ctx);
            ctx->pending_attach = false;
            ctx->pending_attach_from_drp = false;
            usb_tcpm_emit_attached(ctx);
            return;
        }

        if (!ctx->attached) {
            if (!(ev & TYPEC_EVT_TOG)) {
                return;
            }
        } else {
            /* While attached, process VBUS for detach; CC can be used to track rp_ma updates. */
            if (!(ev & (TYPEC_EVT_VBUS | TYPEC_EVT_CC))) {
                return;
            }
        }

        typec_cc_status_t st = {0};
        esp_err_t st_err = ctx->backend->get_status(ctx->backend_ctx, &st);
        if (st_err != ESP_OK) {
            ESP_LOGE(TAG, "get_status (SNK) failed: %s", esp_err_to_name(st_err));
            return;
        }

        if (!ctx->attached) {
            if (st.tog_result != TYPEC_TOG_RESULT_SNK) {
                return;
            }

            /* Commit orientation now (disable toggle + route measurement to active CC). */
            if (ctx->backend->commit_attach) {
                esp_err_t c_err = ctx->backend->commit_attach(ctx->backend_ctx, st.cc2_active, false);
                if (c_err != ESP_OK) {
                    ESP_LOGE(TAG, "commit_attach (SNK) failed: %s", esp_err_to_name(c_err));
                    return;
                }
            }
            ctx->pending_attach = true;
            ctx->pending_attach_from_drp = false;
            ctx->vbus_logged = false;
            USB_TCPM_STATUS_LOCK(ctx);
            ctx->cc2_active = st.cc2_active;
            ctx->rp_ma = st.rp_cur_ma;
            USB_TCPM_STATUS_UNLOCK(ctx);
            if (ev & TYPEC_EVT_VBUS) {
                ctx->vbus_logged = true;
            }
            return;
        }

        /* Attached: detach based on VBUSOK drop. */
        if ((ev & TYPEC_EVT_VBUS) && !ctx->vbus_logged) {
            ctx->vbus_logged = true;
        }

        /* Optional: keep updating allowed current while attached. */
        if (ev & TYPEC_EVT_CC) {
            USB_TCPM_STATUS_LOCK(ctx);
            ctx->rp_ma = st.rp_cur_ma;
            USB_TCPM_STATUS_UNLOCK(ctx);
        }

        if (st.vbus_ok) {
            return;
        }

        USB_TCPM_STATUS_LOCK(ctx);
        ctx->attached = false;
        ctx->cc2_active = false;
        ctx->rp_ma = 0;
        USB_TCPM_STATUS_UNLOCK(ctx);
        ctx->vbus_logged = false;
        ctx->pending_attach = false;
        ctx->pending_attach_from_drp = false;
        usb_tcpm_emit_detached(ctx);

        if (ctx->policy_role == USB_TCPM_PWR_DRP) {
            esp_err_t err = ctx->backend->set_role(ctx->backend_ctx, USB_TCPM_PWR_DRP);
            if (err == ESP_OK) {
                USB_TCPM_STATUS_LOCK(ctx);
                ctx->role = USB_TCPM_PWR_DRP;
                USB_TCPM_STATUS_UNLOCK(ctx);
            } else {
                ESP_LOGE(TAG, "set_role(DRP) failed: %s", esp_err_to_name(err));
            }
        } else {
            esp_err_t err = ctx->backend->set_role(ctx->backend_ctx, USB_TCPM_PWR_SINK);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "set_role(SNK rearm) failed: %s", esp_err_to_name(err));
            }
        }
    }
}

/* ---------- ISR & Task ---------- */
static void IRAM_ATTR usb_tcpm_gpio_isr(void *arg)
{
    typec_port_t *ctx = (typec_port_t *)arg;
    // Gate further edges until the task drains the device
    gpio_intr_disable(ctx->gpio_int);
    BaseType_t hp = pdFALSE;
    vTaskNotifyGiveFromISR(ctx->task, &hp);
    if (hp) {
        portYIELD_FROM_ISR();
    }
}

static void usb_tcpm_task(void *arg)
{
    typec_port_t *ctx = arg;

    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        typec_evt_mask_t ev = 0;

        esp_err_t irq_err = ctx->backend->service_irq(ctx->backend_ctx, &ev);
        if (irq_err != ESP_OK) {
            ESP_LOGE(TAG, "service_irq failed: %s", esp_err_to_name(irq_err));
            gpio_intr_enable(ctx->gpio_int);
            continue;
        }

        ESP_LOGD(TAG, "usb_tcpm_task: policy=%d role=%d events=0x%02x attached=%d",
                 ctx->policy_role, ctx->role, ev, ctx->attached);
        usb_tcpm_handle_events(ctx, ev);

        /* Handle rare stuck-low INT: drain and process any new events */
        if (gpio_get_level(ctx->gpio_int) == 0) {
            vTaskDelay(pdMS_TO_TICKS(1));
            typec_evt_mask_t ev2 = 0;
            if (ctx->backend->service_irq(ctx->backend_ctx, &ev2) == ESP_OK && ev2) {
                ESP_LOGD(TAG, "usb_tcpm_task: extra events=0x%02x attached=%d", ev2, ctx->attached);
                usb_tcpm_handle_events(ctx, ev2);
            }
        }

        gpio_intr_enable(ctx->gpio_int);
    }
}

/* ---------- Public API ---------- */

esp_err_t usb_tcpm_install(const usb_tcpm_install_config_t *config)
{
    (void)config;

    // Make sure the default event loop exists.
    esp_err_t err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "Failed to create default event loop: %s", esp_err_to_name(err));
        return err;
    }
    return ESP_OK;
}

esp_err_t usb_tcpm_uninstall(void)
{
    return ESP_OK;
}

esp_err_t typec_port_new(const typec_port_backend_t *backend,
                         void *backend_ctx,
                         const usb_tcpm_port_config_t *port_cfg,
                         typec_port_handle_t *out)
{
    esp_err_t ret = ESP_OK;
    ESP_RETURN_ON_FALSE(backend && backend_ctx && port_cfg && out,
                        ESP_ERR_INVALID_ARG, TAG, "bad args");

    usb_tcpm_rp_current_t rp = port_cfg->rp_current;
    if (rp > USB_TCPM_RP_3A0) {
        ESP_LOGW(TAG, "Invalid rp_current=%d; using default", (int)rp);
        rp = USB_TCPM_RP_DEFAULT;
    }

    typec_port_t *ctx = (typec_port_t *)calloc(1, sizeof(*ctx));
    if (!ctx) {
        ret = ESP_ERR_NO_MEM;
        goto fail;
    }
    ctx->status_lock = xSemaphoreCreateMutexStatic(&ctx->status_lock_storage);
    if (!ctx->status_lock) {
        ret = ESP_ERR_NO_MEM;
        goto fail;
    }

    ctx->cfg = *port_cfg;
    ctx->cfg.rp_current = rp;
    ctx->backend = backend;
    ctx->backend_ctx = backend_ctx;
    ctx->policy_role = ctx->cfg.default_power_role;
    ctx->role = ctx->cfg.default_power_role;

    // Configure VBUS MOSFET GPIOs if present
    if (ctx->cfg.src_vbus_gpio != GPIO_NUM_NC) {
        const gpio_config_t io = {
            .pin_bit_mask = 1ULL << ctx->cfg.src_vbus_gpio,
                                 .mode         = GPIO_MODE_OUTPUT,
                                 .pull_up_en   = GPIO_PULLUP_DISABLE,
                                 .pull_down_en = GPIO_PULLDOWN_DISABLE,
                                 .intr_type    = GPIO_INTR_DISABLE,
        };
        ESP_GOTO_ON_ERROR(gpio_config(&io), fail, TAG, "src_vbus gpio_config failed");

        // Ensure VBUS is OFF at startup (active-high)
        gpio_set_level(ctx->cfg.src_vbus_gpio, 0);
    }
    if (ctx->cfg.src_vbus_gpio_n != GPIO_NUM_NC) {
        const gpio_config_t io2 = {
            .pin_bit_mask = 1ULL << ctx->cfg.src_vbus_gpio_n,
                                 .mode         = GPIO_MODE_OUTPUT,
                                 .pull_up_en   = GPIO_PULLUP_DISABLE,
                                 .pull_down_en = GPIO_PULLDOWN_DISABLE,
                                 .intr_type    = GPIO_INTR_DISABLE,
        };
        ESP_GOTO_ON_ERROR(gpio_config(&io2), fail, TAG, "src_vbus gpio_n config failed");

        // Ensure VBUS is OFF at startup (active-low)
        gpio_set_level(ctx->cfg.src_vbus_gpio_n, 1);
    }

    if ((ctx->cfg.default_power_role == USB_TCPM_PWR_SOURCE ||
            ctx->cfg.default_power_role == USB_TCPM_PWR_DRP) &&
            ctx->cfg.src_vbus_gpio == GPIO_NUM_NC &&
            ctx->cfg.src_vbus_gpio_n == GPIO_NUM_NC) {
        ESP_LOGW(TAG, "Source/DRP role requested but no VBUS GPIOs are set; VBUS will not be driven");
    }

    if (ctx->backend->init) {
        ESP_GOTO_ON_ERROR(ctx->backend->init(ctx->backend_ctx, &ctx->cfg),
                          fail, TAG, "backend init failed");
    }

    // Apply initial role from config when not default sink
    if (ctx->cfg.default_power_role == USB_TCPM_PWR_SOURCE ||
            ctx->cfg.default_power_role == USB_TCPM_PWR_DRP) {
        ESP_GOTO_ON_ERROR(ctx->backend->set_role(ctx->backend_ctx, ctx->cfg.default_power_role),
                          fail, TAG, "set role failed");
    }

    if (!ctx->backend->get_irq_gpio) {
        ret = ESP_ERR_NOT_SUPPORTED;
        goto fail;
    }
    ESP_GOTO_ON_ERROR(ctx->backend->get_irq_gpio(ctx->backend_ctx, &ctx->gpio_int),
                      fail, TAG, "get irq gpio failed");

    // Configure INT GPIO as input with pull-up; enable interrupt later
    const gpio_config_t gc = {
        .pin_bit_mask = 1ULL << ctx->gpio_int,
                             .mode = GPIO_MODE_INPUT,
                             .pull_up_en = GPIO_PULLUP_ENABLE,
                             .pull_down_en = GPIO_PULLDOWN_DISABLE,
                             .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_GOTO_ON_ERROR(gpio_config(&gc), fail, TAG, "gpio_config");

    const esp_err_t isr_ret = gpio_install_isr_service(0);
    if (isr_ret != ESP_OK && isr_ret != ESP_ERR_INVALID_STATE) {
        ret = isr_ret;
        goto fail;
    }
    ESP_GOTO_ON_ERROR(gpio_isr_handler_add(ctx->gpio_int, usb_tcpm_gpio_isr, ctx), fail, TAG, "gpio_isr_add");

    // Create task
    const uint32_t stack_words = (ctx->cfg.task_stack ? ctx->cfg.task_stack : 4096) / sizeof(StackType_t);
    const UBaseType_t prio     = (ctx->cfg.task_prio ? ctx->cfg.task_prio : (tskIDLE_PRIORITY + 2));

    BaseType_t ok = xTaskCreate(usb_tcpm_task, "typec_port", stack_words, ctx, prio, &ctx->task);
    if (ok != pdPASS) {
        ret = ESP_ERR_NO_MEM;
        goto fail_isr;
    }

    /* Drain any pre-existing latched causes before arming GPIO */
    typec_evt_mask_t ev = 0;

    ESP_GOTO_ON_ERROR(ctx->backend->service_irq(ctx->backend_ctx, &ev), fail_isr, TAG, "prime irq");

    /* Now arm the GPIO */
    ESP_GOTO_ON_ERROR(gpio_set_intr_type(ctx->gpio_int, GPIO_INTR_LOW_LEVEL),
                      fail_isr, TAG, "gpio_set_intr_type");
    gpio_intr_enable(ctx->gpio_int);

    *out = (typec_port_handle_t)ctx;
    ESP_LOGI(TAG, "Type-C task started");
    return ESP_OK;
fail_isr:
    gpio_intr_disable(ctx->gpio_int);
    gpio_isr_handler_remove(ctx->gpio_int);
fail:
    ESP_LOGE(TAG, "Init failed, err=%d", ret);
    if (ctx) {
        if (ctx->task) {
            vTaskDelete(ctx->task);
            ctx->task = NULL;
        }
        if (ctx->backend_ctx && ctx->backend && ctx->backend->deinit) {
            ctx->backend->deinit(ctx->backend_ctx);
            ctx->backend_ctx = NULL;
        }
        free(ctx);
    } else if (backend && backend->deinit) {
        backend->deinit(backend_ctx);
    }
    return ret;
}

esp_err_t typec_port_delete(typec_port_handle_t port_hdl)
{
    typec_port_t *ctx = (typec_port_t *)port_hdl;
    if (!ctx) {
        return ESP_ERR_INVALID_ARG;
    }

    gpio_intr_disable(ctx->gpio_int);
    gpio_isr_handler_remove(ctx->gpio_int);

    if (ctx->task) {
        vTaskDelete(ctx->task);
        ctx->task = NULL;
    }

    if (ctx->backend_ctx && ctx->backend && ctx->backend->deinit) {
        ctx->backend->deinit(ctx->backend_ctx);
        ctx->backend_ctx = NULL;
    }

    free(ctx);
    return ESP_OK;
}

esp_err_t usb_tcpm_port_destroy(usb_tcpm_port_handle_t port_hdl)
{
    return typec_port_delete((typec_port_handle_t)port_hdl);
}

esp_err_t usb_tcpm_get_status(usb_tcpm_port_handle_t port_hdl, usb_tcpm_port_status_t *status)
{
    typec_port_t *ctx = (typec_port_t *)port_hdl;
    if (!ctx || !status) {
        return ESP_ERR_INVALID_ARG;
    }
    USB_TCPM_STATUS_LOCK(ctx);
    *status = (usb_tcpm_port_status_t) {
        .attached = ctx->attached,
        .cc2_active = ctx->cc2_active,
        .rp_cur_ma = ctx->rp_ma,
        .role = ctx->role,
    };
    USB_TCPM_STATUS_UNLOCK(ctx);
    return ESP_OK;
}
