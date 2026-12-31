/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Written from scratch by 郭知秋, Grok Bot.
 */

#include "drv_vario.h"
#include "drv_sr595.h"
#include "drv_power.h"
#include "board_pins.h"
#include "driver/ledc.h"
#include "esp_log.h"

static const char *TAG = "drv_vario";
static bool s_ready = false;

esp_err_t drv_vario_init(void)
{
    if (!OPENDIAG_PIN_VALID(PIN_VARIO_PWM)) {
        ESP_LOGW(TAG, "VARIO pins not configured; driver disabled");
        return ESP_ERR_NOT_SUPPORTED;
    }

    ledc_timer_config_t tcfg = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = 20000,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    esp_err_t err = ledc_timer_config(&tcfg);
    if (err != ESP_OK) return err;

    ledc_channel_config_t ccfg = {
        .gpio_num = PIN_VARIO_PWM,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
    };
    err = ledc_channel_config(&ccfg);
    if (err != ESP_OK) return err;

    if (drv_sr595_is_ready()) {
        drv_sr595_set_bit(SR_BIT_HS_EN, false); /* Safe OFF at boot */
    }
    s_ready = true;
    ESP_LOGI(TAG, "VARIO initialized (HS_VADJ=IO%d, HS_EN=SR_BIT_%u)", (int)PIN_VARIO_PWM, (unsigned)SR_BIT_HS_EN);
    return ESP_OK;
}

esp_err_t drv_vario_set_mv(uint32_t mv)
{
    if (!s_ready) return ESP_ERR_INVALID_STATE;
    if (mv == 0) {
        if (drv_sr595_is_ready()) drv_sr595_set_bit(SR_BIT_HS_EN, false);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
        return ESP_OK;
    }
    if (mv < BOARD_VARIO_MIN_MV || mv > BOARD_VARIO_MAX_MV) {
        return ESP_ERR_INVALID_ARG;
    }
    uint32_t span = BOARD_VARIO_MAX_MV - BOARD_VARIO_MIN_MV;
    uint32_t duty = ((mv - BOARD_VARIO_MIN_MV) * 1023U) / span;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    if (drv_sr595_is_ready()) {
        drv_sr595_set_bit(SR_BIT_HS_EN, true);
    }
    return ESP_OK;
}

esp_err_t drv_vario_read_mv(uint32_t *mv)
{
    return drv_power_read_hs_v_mv(mv);
}

bool drv_vario_is_ready(void) { return s_ready; }
