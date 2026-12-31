/*
 * OpenDIAG Firmware v0.1 — WS2812B Status LED Driver (RMT)
 * Authors: 郭知秋, Grok Bot
 * License: GPL-3.0-or-later
 */

#ifndef OPENDIAG_DRV_LED_H
#define OPENDIAG_DRV_LED_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

typedef enum {
    DRV_LED_STATE_OFF = 0,
    DRV_LED_STATE_BOOT,        /* White */
    DRV_LED_STATE_ADVERTISING, /* Blue */
    DRV_LED_STATE_CONNECTED,   /* Green */
    DRV_LED_STATE_OBD_ACTIVE,  /* Cyan */
    DRV_LED_STATE_OTA,         /* Purple */
    DRV_LED_STATE_ERROR,       /* Red */
} drv_led_state_t;

esp_err_t drv_led_init(void);
esp_err_t drv_led_deinit(void);
bool      drv_led_is_ready(void);
esp_err_t drv_led_set_rgb(uint8_t r, uint8_t g, uint8_t b);
esp_err_t drv_led_set_state(drv_led_state_t state);

#endif /* OPENDIAG_DRV_LED_H */
