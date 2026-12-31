/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Clean-room pure-C implementation by 郭知秋, Grok Bot.
 *
 * Dual-bus CAN manager for OpenDIAG V2.2:
 *   - CAN0: ESP32-S3 TWAI (IO4 TX, IO5 RX, 74HC595 bit 9 CAN0_S)
 *   - CAN1: Dedicated SPI2 MCP2518FD (CS=IO6, INT=IO7, 74HC595 bit 10 CAN1_S)
 * Both buses operate independently and simultaneously.
 */

#include "drv_twai.h"
#include "can_backend.h"
#include "board_pins.h"
#include "drv_sr595.h"
#include "driver/gpio.h"
#include "driver/twai.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <string.h>

static const char *TAG = "drv_can";

typedef struct {
    drv_twai_status_t       status;
    drv_twai_filter_t       filter;
    bool                    listen_only;
    const od_can_backend_t *active;
} can_bus_ctx_t;

static StaticSemaphore_t s_lock_storage;
static SemaphoreHandle_t s_lock;
static portMUX_TYPE      s_guard = portMUX_INITIALIZER_UNLOCKED;

static od_can_bus_t s_selected_bus = OD_CAN_BUS0;
static int64_t      s_last_rx_us   = 0;

static can_bus_ctx_t s_buses[2] = {
    [OD_CAN_BUS0] = {
        .status = { .bus = OD_CAN_BUS0, .bitrate = DRV_TWAI_BITRATE_500K, .ready = false, .backend = "none" },
        .filter = { .acceptance_code = 0, .acceptance_mask = 0xFFFFFFFFU, .single_filter = true },
        .listen_only = false,
        .active = NULL,
    },
    [OD_CAN_BUS1] = {
        .status = { .bus = OD_CAN_BUS1, .bitrate = DRV_TWAI_BITRATE_500K, .ready = false, .backend = "none" },
        .filter = { .acceptance_code = 0, .acceptance_mask = 0xFFFFFFFFU, .single_filter = true },
        .listen_only = false,
        .active = NULL,
    },
};

/* --- TWAI Backend (CAN0 ONLY on V2.2: IO4 TX / IO5 RX) --- */
static bool s_twai_installed   = false;
static bool s_twai_listen_only = false;

static bool timing_from_bitrate(drv_twai_bitrate_t bitrate, twai_timing_config_t *t)
{
    switch (bitrate) {
        case DRV_TWAI_BITRATE_125K: *t = (twai_timing_config_t)TWAI_TIMING_CONFIG_125KBITS(); return true;
        case DRV_TWAI_BITRATE_250K: *t = (twai_timing_config_t)TWAI_TIMING_CONFIG_250KBITS(); return true;
        case DRV_TWAI_BITRATE_500K: *t = (twai_timing_config_t)TWAI_TIMING_CONFIG_500KBITS(); return true;
        case DRV_TWAI_BITRATE_1M:   *t = (twai_timing_config_t)TWAI_TIMING_CONFIG_1MBITS();   return true;
        default: return false;
    }
}

static esp_err_t tw_check(od_can_bus_t bus, drv_twai_bitrate_t bitrate)
{
    if (bus != OD_CAN_BUS0) return ESP_ERR_NOT_SUPPORTED;
    twai_timing_config_t t;
    if (!timing_from_bitrate(bitrate, &t)) return ESP_ERR_INVALID_ARG;
    if (!OPENDIAG_PIN_VALID(PIN_CAN_TX) || !OPENDIAG_PIN_VALID(PIN_CAN_RX)) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    return ESP_OK;
}

static esp_err_t tw_silence(od_can_bus_t bus)
{
    if (bus != OD_CAN_BUS0) return ESP_ERR_INVALID_ARG;
    return drv_sr595_set_bit(SR_BIT_CAN0_S, true);
}

static esp_err_t tw_prepare(od_can_bus_t bus)
{
    if (bus != OD_CAN_BUS0) return ESP_ERR_INVALID_ARG;
    return ESP_OK;
}

static esp_err_t tw_stop(void)
{
    if (!s_twai_installed) return ESP_OK;
    esp_err_t stop_err = twai_stop();
    esp_err_t uninst_err = twai_driver_uninstall();
    if (uninst_err != ESP_OK) return uninst_err;
    s_twai_installed = false;
    if (stop_err != ESP_OK && stop_err != ESP_ERR_INVALID_STATE) return stop_err;
    return ESP_OK;
}

static esp_err_t tw_start(od_can_bus_t bus, drv_twai_bitrate_t bitrate, const drv_twai_filter_t *filter)
{
    if (bus != OD_CAN_BUS0) return ESP_ERR_NOT_SUPPORTED;
    twai_timing_config_t t;
    if (!timing_from_bitrate(bitrate, &t)) return ESP_ERR_INVALID_ARG;

#ifdef ESP_PLATFORM
    twai_mode_t mode = s_twai_listen_only ? TWAI_MODE_LISTEN_ONLY : TWAI_MODE_NORMAL;
    twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(PIN_CAN_TX, PIN_CAN_RX, mode);
#else
    twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(PIN_CAN_TX, PIN_CAN_RX, TWAI_MODE_NORMAL);
#endif
    g.rx_queue_len = 32;
    g.tx_queue_len = 16;
    twai_filter_config_t f = {
        .acceptance_code = filter->acceptance_code,
        .acceptance_mask = filter->acceptance_mask,
        .single_filter   = filter->single_filter,
    };

    esp_err_t err = twai_driver_install(&g, &t, &f);
    if (err != ESP_OK) return err;
    s_twai_installed = true;

    err = twai_start();
    if (err != ESP_OK) {
        if (twai_driver_uninstall() == ESP_OK) s_twai_installed = false;
        return err;
    }
    return ESP_OK;
}

static esp_err_t tw_enable(od_can_bus_t bus)
{
    if (bus != OD_CAN_BUS0) return ESP_ERR_INVALID_ARG;
    esp_err_t err = drv_sr595_set_bit(SR_BIT_CAN0_S, false);
    if (err == ESP_OK) esp_rom_delay_us(100);
    return err;
}

static esp_err_t tw_send(const drv_twai_frame_t *frame, uint32_t timeout_ms)
{
    if (s_twai_listen_only) return ESP_ERR_NOT_ALLOWED;
    if (frame->fd) return ESP_ERR_NOT_SUPPORTED; /* TWAI is classic CAN only */
    twai_message_t msg;
    memset(&msg, 0, sizeof(msg));
    msg.identifier = frame->id;
    msg.extd = frame->extd ? 1 : 0;
    msg.rtr  = frame->rtr ? 1 : 0;
    msg.data_length_code = drv_can_frame_len(frame);
    memcpy(msg.data, frame->data, msg.data_length_code);
    return twai_transmit(&msg, pdMS_TO_TICKS(timeout_ms));
}

static esp_err_t tw_receive(drv_twai_frame_t *frame, uint32_t timeout_ms)
{
    twai_message_t msg;
    esp_err_t err = twai_receive(&msg, pdMS_TO_TICKS(timeout_ms));
    if (err != ESP_OK) return err;
    memset(frame, 0, sizeof(*frame));
    frame->id   = msg.identifier;
    frame->extd = (msg.extd != 0);
    frame->rtr  = (msg.rtr != 0);
    frame->dlc  = (msg.data_length_code > 8) ? 8 : msg.data_length_code;
    frame->len  = frame->dlc;
    memcpy(frame->data, msg.data, frame->dlc);
    drv_twai_note_rx_timestamp(esp_timer_get_time());
    return ESP_OK;
}

static esp_err_t tw_set_listen_only(bool listen_only)
{
    s_twai_listen_only = listen_only;
    return ESP_OK;
}

const od_can_backend_t od_can_backend_twai = {
    .name            = "TWAI",
    .check           = tw_check,
    .silence         = tw_silence,
    .stop            = tw_stop,
    .prepare         = tw_prepare,
    .start           = tw_start,
    .enable          = tw_enable,
    .send            = tw_send,
    .receive         = tw_receive,
    .clear_rx        = twai_clear_receive_queue,
    .set_listen_only = tw_set_listen_only,
    .enter_sleep     = NULL,
};

static const od_can_backend_t *backend_for(od_can_bus_t bus)
{
    if (bus == OD_CAN_BUS0) return &od_can_backend_twai;
#if CONFIG_OPENDIAG_CAN1_MCP2518FD
    if (bus == OD_CAN_BUS1) return &od_can_backend_mcp2518fd;
#endif
    return NULL;
}

/* =========================================================================
 * Dual-Bus Manager
 * ========================================================================= */

esp_err_t drv_twai_lock_init(void)
{
    if (!s_lock) {
        SemaphoreHandle_t lock = xSemaphoreCreateRecursiveMutexStatic(&s_lock_storage);
        portENTER_CRITICAL(&s_guard);
        s_lock = lock;
        portEXIT_CRITICAL(&s_guard);
    }
    return s_lock ? ESP_OK : ESP_ERR_NO_MEM;
}

esp_err_t drv_twai_transaction_begin(void)
{
    if (!s_lock) return ESP_ERR_INVALID_STATE;
    return xSemaphoreTakeRecursive(s_lock, 0) == pdTRUE ? ESP_OK : DRV_TWAI_ERR_BUSY;
}

void drv_twai_transaction_end(void)
{
    xSemaphoreGiveRecursive(s_lock);
}

void drv_twai_note_rx_timestamp(int64_t ts_us)
{
    portENTER_CRITICAL(&s_guard);
    if (ts_us > s_last_rx_us) s_last_rx_us = ts_us;
    portEXIT_CRITICAL(&s_guard);
}

int64_t drv_twai_get_last_rx_us(void)
{
    portENTER_CRITICAL(&s_guard);
    int64_t v = s_last_rx_us;
    portEXIT_CRITICAL(&s_guard);
    return v;
}

static void publish_bus_status(od_can_bus_t bus, drv_twai_bitrate_t bitrate, bool ready,
                               const od_can_backend_t *backend)
{
    portENTER_CRITICAL(&s_guard);
    s_buses[bus].status.bus     = bus;
    s_buses[bus].status.bitrate = bitrate;
    s_buses[bus].status.ready   = ready;
    s_buses[bus].status.backend = backend ? backend->name : "none";
    portEXIT_CRITICAL(&s_guard);
}

static esp_err_t configure_bus_locked(od_can_bus_t bus, drv_twai_bitrate_t bitrate,
                                      const drv_twai_filter_t *new_filter)
{
    if (bus != OD_CAN_BUS0 && bus != OD_CAN_BUS1) return ESP_ERR_INVALID_ARG;
    const od_can_backend_t *target = backend_for(bus);
    if (!target) return ESP_ERR_NOT_SUPPORTED;

    can_bus_ctx_t *ctx = &s_buses[bus];
    drv_twai_filter_t filter = new_filter ? *new_filter : ctx->filter;
    if (bitrate == DRV_TWAI_BITRATE_KEEP) bitrate = ctx->status.bitrate;

    esp_err_t err = target->check(bus, bitrate);
    if (err != ESP_OK) return err;

    /* 1. Silence this bus's transceiver before reconfiguring its controller.
     *    Does NOT disturb the other CAN bus. */
    err = target->silence(bus);
    if (err != ESP_OK) {
        publish_bus_status(bus, ctx->status.bitrate, false, target);
        if (ctx->active) {
            (void)ctx->active->stop();
            ctx->active = NULL;
        }
        return err;
    }
    publish_bus_status(bus, ctx->status.bitrate, false, target);

    /* 2. Stop previous instance of THIS bus if running. */
    if (ctx->active) {
        err = ctx->active->stop();
        if (err != ESP_OK) return err;
        ctx->active = NULL;
    }

    /* 3. Apply listen-only flag, prepare, start, and un-silence transceiver. */
    if (target->set_listen_only) {
        (void)target->set_listen_only(ctx->listen_only);
    }
    err = target->prepare(bus);
    if (err == ESP_OK) err = target->start(bus, bitrate, &filter);
    if (err == ESP_OK) err = target->enable(bus);
    if (err == ESP_OK) {
        ctx->active = target;
        ctx->filter = filter;
        publish_bus_status(bus, bitrate, true, target);
        ESP_LOGI(TAG, "CAN%d (%s) started at %lu bps (listen=%d)",
                 (int)bus, target->name, (unsigned long)bitrate, (int)ctx->listen_only);
        return ESP_OK;
    }

    (void)target->silence(bus);
    (void)target->stop();
    publish_bus_status(bus, bitrate, false, NULL);
    ESP_LOGE(TAG, "CAN%d (%s) start failed: %s", (int)bus, target->name, esp_err_to_name(err));
    return err;
}

esp_err_t drv_twai_bus_init(od_can_bus_t bus, drv_twai_bitrate_t bitrate, bool accept_all)
{
    (void)accept_all;
    if (bitrate == DRV_TWAI_BITRATE_KEEP) return ESP_ERR_INVALID_ARG;
    const drv_twai_filter_t all = {
        .acceptance_code = 0, .acceptance_mask = 0xFFFFFFFFU, .single_filter = true,
    };
    esp_err_t err = drv_twai_transaction_begin();
    if (err != ESP_OK) return err;
    err = configure_bus_locked(bus, bitrate, &all);
    drv_twai_transaction_end();
    return err;
}

esp_err_t drv_twai_bus_reconfigure(od_can_bus_t bus, drv_twai_bitrate_t bitrate,
                                   uint32_t accept_code, uint32_t accept_mask)
{
    if (bitrate == DRV_TWAI_BITRATE_KEEP) return ESP_ERR_INVALID_ARG;
    const drv_twai_filter_t f = {
        .acceptance_code = accept_code, .acceptance_mask = accept_mask, .single_filter = true,
    };
    esp_err_t err = drv_twai_transaction_begin();
    if (err != ESP_OK) return err;
    err = configure_bus_locked(bus, bitrate, &f);
    drv_twai_transaction_end();
    return err;
}

esp_err_t drv_twai_bus_deinit(od_can_bus_t bus)
{
    if (bus != OD_CAN_BUS0 && bus != OD_CAN_BUS1) return ESP_ERR_INVALID_ARG;
    esp_err_t err = drv_twai_transaction_begin();
    if (err != ESP_OK) return err;
    can_bus_ctx_t *ctx = &s_buses[bus];
    if (ctx->active) {
        publish_bus_status(bus, ctx->status.bitrate, false, ctx->active);
        esp_err_t se = ctx->active->silence(bus);
        esp_err_t te = ctx->active->stop();
        if (te == ESP_OK) ctx->active = NULL;
        err = (se != ESP_OK) ? se : te;
    }
    drv_twai_transaction_end();
    return err;
}

esp_err_t drv_twai_bus_enter_sleep(od_can_bus_t bus)
{
    if (bus != OD_CAN_BUS0 && bus != OD_CAN_BUS1) return ESP_ERR_INVALID_ARG;
    esp_err_t err = drv_twai_transaction_begin();
    if (err != ESP_OK) return err;
    const od_can_backend_t *be = backend_for(bus);
    can_bus_ctx_t *ctx = &s_buses[bus];
    publish_bus_status(bus, ctx->status.bitrate, false, be);
    if (be && be->enter_sleep) {
        err = be->enter_sleep();
        ctx->active = NULL;
    } else if (ctx->active) {
        (void)ctx->active->silence(bus);
        err = ctx->active->stop();
        if (err == ESP_OK) ctx->active = NULL;
    }
    drv_twai_transaction_end();
    return err;
}

esp_err_t drv_twai_bus_set_listen_only(od_can_bus_t bus, bool listen_only)
{
    if (bus != OD_CAN_BUS0 && bus != OD_CAN_BUS1) return ESP_ERR_INVALID_ARG;
    esp_err_t err = drv_twai_transaction_begin();
    if (err != ESP_OK) return err;
    can_bus_ctx_t *ctx = &s_buses[bus];
    if (ctx->listen_only != listen_only) {
        ctx->listen_only = listen_only;
        if (ctx->status.ready) {
            if (bus == OD_CAN_BUS1 && ctx->active && ctx->active->set_listen_only) {
                err = ctx->active->set_listen_only(listen_only);
            } else {
                err = configure_bus_locked(bus, ctx->status.bitrate, NULL);
            }
        }
    }
    drv_twai_transaction_end();
    return err;
}

bool drv_twai_bus_is_listen_only(od_can_bus_t bus)
{
    if (bus != OD_CAN_BUS0 && bus != OD_CAN_BUS1) return false;
    return s_buses[bus].listen_only;
}

esp_err_t drv_twai_bus_get_status(od_can_bus_t bus, drv_twai_status_t *status)
{
    if (!status || (bus != OD_CAN_BUS0 && bus != OD_CAN_BUS1)) return ESP_ERR_INVALID_ARG;
    portENTER_CRITICAL(&s_guard);
    *status = s_buses[bus].status;
    portEXIT_CRITICAL(&s_guard);
    return ESP_OK;
}

bool drv_twai_bus_is_ready(od_can_bus_t bus)
{
    drv_twai_status_t st;
    if (drv_twai_bus_get_status(bus, &st) != ESP_OK) return false;
    return st.ready;
}

esp_err_t drv_twai_bus_send(od_can_bus_t bus, const drv_twai_frame_t *frame, uint32_t timeout_ms)
{
    if (!frame || (bus != OD_CAN_BUS0 && bus != OD_CAN_BUS1)) return ESP_ERR_INVALID_ARG;
    esp_err_t err = drv_twai_transaction_begin();
    if (err != ESP_OK) return err;
    can_bus_ctx_t *ctx = &s_buses[bus];
    err = (ctx->status.ready && ctx->active) ? ctx->active->send(frame, timeout_ms) : ESP_ERR_INVALID_STATE;
    drv_twai_transaction_end();
    return err;
}

esp_err_t drv_twai_bus_receive(od_can_bus_t bus, drv_twai_frame_t *frame, uint32_t timeout_ms)
{
    if (!frame || (bus != OD_CAN_BUS0 && bus != OD_CAN_BUS1)) return ESP_ERR_INVALID_ARG;
    esp_err_t err = drv_twai_transaction_begin();
    if (err != ESP_OK) return err;
    can_bus_ctx_t *ctx = &s_buses[bus];
    err = (ctx->status.ready && ctx->active) ? ctx->active->receive(frame, timeout_ms) : ESP_ERR_INVALID_STATE;
    drv_twai_transaction_end();
    return err;
}

esp_err_t drv_twai_bus_clear_rx_queue(od_can_bus_t bus)
{
    if (bus != OD_CAN_BUS0 && bus != OD_CAN_BUS1) return ESP_ERR_INVALID_ARG;
    esp_err_t err = drv_twai_transaction_begin();
    if (err != ESP_OK) return err;
    can_bus_ctx_t *ctx = &s_buses[bus];
    err = (ctx->status.ready && ctx->active) ? ctx->active->clear_rx() : ESP_ERR_INVALID_STATE;
    drv_twai_transaction_end();
    return err;
}

/* =========================================================================
 * Selected-Bus Compatibility API (operates on s_selected_bus)
 * ========================================================================= */

esp_err_t drv_twai_init(drv_twai_bitrate_t bitrate, bool accept_all)
{
    return drv_twai_bus_init(s_selected_bus, bitrate, accept_all);
}

esp_err_t drv_twai_reconfigure(drv_twai_bitrate_t bitrate, uint32_t accept_code, uint32_t accept_mask)
{
    return drv_twai_bus_reconfigure(s_selected_bus, bitrate, accept_code, accept_mask);
}

esp_err_t drv_twai_select_bus(od_can_bus_t bus)
{
    return drv_twai_select_bus_bitrate(bus, DRV_TWAI_BITRATE_KEEP);
}

esp_err_t drv_twai_select_bus_bitrate(od_can_bus_t bus, drv_twai_bitrate_t bitrate)
{
    if (bus != OD_CAN_BUS0 && bus != OD_CAN_BUS1) return ESP_ERR_INVALID_ARG;
    esp_err_t err = drv_twai_transaction_begin();
    if (err != ESP_OK) return err;

    /* On V2.2, selecting a bus brings it up / reconfigures it WITHOUT stopping the other bus. */
    can_bus_ctx_t *ctx = &s_buses[bus];
    if (ctx->status.ready && (bitrate == DRV_TWAI_BITRATE_KEEP || bitrate == ctx->status.bitrate)) {
        s_selected_bus = bus;
        err = ESP_OK;
    } else {
        err = configure_bus_locked(bus, bitrate, NULL);
        if (err == ESP_OK) {
            s_selected_bus = bus;
        }
    }
    drv_twai_transaction_end();
    return err;
}

esp_err_t drv_twai_deinit(void)
{
    esp_err_t e0 = drv_twai_bus_deinit(OD_CAN_BUS0);
    esp_err_t e1 = drv_twai_bus_deinit(OD_CAN_BUS1);
    return (e0 != ESP_OK) ? e0 : e1;
}

esp_err_t drv_twai_get_status(drv_twai_status_t *status)
{
    return drv_twai_bus_get_status(s_selected_bus, status);
}

bool drv_twai_is_ready(void)
{
    return drv_twai_bus_is_ready(s_selected_bus);
}

esp_err_t drv_twai_send(const drv_twai_frame_t *frame, uint32_t timeout_ms)
{
    return drv_twai_bus_send(s_selected_bus, frame, timeout_ms);
}

esp_err_t drv_twai_receive(drv_twai_frame_t *frame, uint32_t timeout_ms)
{
    return drv_twai_bus_receive(s_selected_bus, frame, timeout_ms);
}

esp_err_t drv_twai_clear_rx_queue(void)
{
    return drv_twai_bus_clear_rx_queue(s_selected_bus);
}

esp_err_t drv_twai_set_listen_only(bool listen_only)
{
    return drv_twai_bus_set_listen_only(s_selected_bus, listen_only);
}

bool drv_twai_is_listen_only(void)
{
    return drv_twai_bus_is_listen_only(s_selected_bus);
}
