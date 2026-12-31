/*
 * OpenDIAG Firmware v0.1 — WS2812B Status LED Driver Implementation (ESP-IDF v5 RMT)
 * Authors: 郭知秋, Grok Bot
 * License: GPL-3.0-or-later
 */

#include "drv_led.h"
#include "board_pins.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_encoder.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"

static const char *TAG = "drv_led";

static rmt_channel_handle_t s_chan = NULL;
static rmt_encoder_handle_t s_enc = NULL;
static bool s_ready = false;

esp_err_t drv_led_init(void)
{
    if (!OPENDIAG_PIN_VALID(PIN_STATUS_LED)) {
        ESP_LOGW(TAG, "WS2812B LED pin is GPIO_NUM_NC (placeholder); driver disabled");
        return ESP_ERR_NOT_SUPPORTED;
    }

    if (s_ready) return ESP_OK;

    rmt_tx_channel_config_t tx_cfg = {
        .gpio_num = PIN_STATUS_LED,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10000000, /* 10 MHz = 0.1 us tick */
        .mem_block_symbols = 48, /* One ESP32-S3 RMT block; leaves 3 blocks for J1850 TX */
        .trans_queue_depth = 4,
    };
    esp_err_t err = rmt_new_tx_channel(&tx_cfg, &s_chan);
    if (err != ESP_OK) return err;

    /* WS2812B timing at 10 MHz: T0H=0.3us(3), T0L=0.9us(9), T1H=0.9us(9), T1L=0.3us(3) */
    rmt_bytes_encoder_config_t bcfg = {
        .bit0 = { .level0 = 1, .duration0 = 3, .level1 = 0, .duration1 = 9 },
        .bit1 = { .level0 = 1, .duration0 = 9, .level1 = 0, .duration1 = 3 },
        .flags.msb_first = 1,
    };
    err = rmt_new_bytes_encoder(&bcfg, &s_enc);
    if (err != ESP_OK) {
        rmt_del_channel(s_chan);
        s_chan = NULL;
        return err;
    }

    rmt_enable(s_chan);
    s_ready = true;
    return drv_led_set_state(DRV_LED_STATE_BOOT);
}

esp_err_t drv_led_deinit(void)
{
    if (!s_ready) return ESP_OK;
    if (s_chan) {
        rmt_disable(s_chan);
        rmt_del_channel(s_chan);
        s_chan = NULL;
    }
    if (s_enc) {
        rmt_del_encoder(s_enc);
        s_enc = NULL;
    }
    s_ready = false;
    return ESP_OK;
}

bool drv_led_is_ready(void)
{
    return s_ready;
}

esp_err_t drv_led_set_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    if (!s_ready) return ESP_ERR_NOT_SUPPORTED;
    uint8_t grb[3] = { g, r, b };
    rmt_transmit_config_t cfg = { .loop_count = 0 };
    esp_err_t err = rmt_transmit(s_chan, s_enc, grb, sizeof(grb), &cfg);
    if (err == ESP_OK) {
        rmt_tx_wait_all_done(s_chan, pdMS_TO_TICKS(20));
    }
    return err;
}

esp_err_t drv_led_set_state(drv_led_state_t state)
{
    switch (state) {
        case DRV_LED_STATE_OFF:         return drv_led_set_rgb(0, 0, 0);
        case DRV_LED_STATE_BOOT:        return drv_led_set_rgb(24, 24, 24);
        case DRV_LED_STATE_ADVERTISING: return drv_led_set_rgb(0, 0, 32);
        case DRV_LED_STATE_CONNECTED:   return drv_led_set_rgb(0, 32, 0);
        case DRV_LED_STATE_OBD_ACTIVE:  return drv_led_set_rgb(0, 24, 24);
        case DRV_LED_STATE_OTA:         return drv_led_set_rgb(32, 0, 32);
        case DRV_LED_STATE_ERROR:       return drv_led_set_rgb(48, 0, 0);
        default:                        return ESP_ERR_INVALID_ARG;
    }
}
