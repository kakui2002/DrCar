/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Clean-room pure-C implementation by 郭知秋, Grok Bot.
 *             Low-voltage sleep threshold pattern inspired by meatpiHQ/wican-fw (GPL-3.0).
 */

#include "drv_power.h"
#include "board_pins.h"
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_sleep.h"
#include "driver/rtc_io.h"
#include "nvs.h"
#include "drv_sr595.h"
#include "drv_led.h"
#include "drv_twai.h"
#include "drv_kline.h"
#include "esp_log.h"

static const char *TAG = "drv_power";
static adc_oneshot_unit_handle_t s_adc = NULL;
static bool s_vbat_ready = false;
static bool s_vario_ready = false;
static adc_cali_handle_t s_vbat_cali = NULL;
static adc_cali_handle_t s_vario_cali = NULL;

#define ADC_SAMPLES 8

static adc_cali_handle_t create_calibration(adc_unit_t unit, adc_channel_t channel)
{
    adc_cali_handle_t handle = NULL;
    esp_err_t err = ESP_ERR_NOT_SUPPORTED;
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t cfg = {
        .unit_id = unit,
        .chan = channel,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    err = adc_cali_create_scheme_curve_fitting(&cfg, &handle);
#endif
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "ADC calibration unavailable for channel %d (%s); using approximate conversion",
                 (int)channel, esp_err_to_name(err));
        return NULL;
    }
    return handle;
}

static esp_err_t setup_channel(adc_channel_t channel, adc_cali_handle_t *cali, bool *ready)
{
    adc_oneshot_chan_cfg_t ch_cfg = {
        .bitwidth = ADC_BITWIDTH_12,
        .atten = ADC_ATTEN_DB_12,
    };
    esp_err_t err = adc_oneshot_config_channel(s_adc, channel, &ch_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ADC channel %d config failed: %s", (int)channel, esp_err_to_name(err));
        return err;
    }
    *cali = create_calibration(ADC_UNIT_1, channel);
    *ready = true;
    return ESP_OK;
}

void drv_power_latch_boot(void)
{
    if (OPENDIAG_PIN_VALID(PIN_PWR_HOLD)) {
        gpio_set_level(PIN_PWR_HOLD, 1);
        gpio_config_t out_cfg = {
            .pin_bit_mask = opendiag_pin_bit(PIN_PWR_HOLD),
            .mode = GPIO_MODE_OUTPUT,
        };
        gpio_config(&out_cfg);
        gpio_set_level(PIN_PWR_HOLD, 1);
    }
}

esp_err_t drv_power_init(void)
{
    drv_power_latch_boot();

    if (OPENDIAG_PIN_VALID(PIN_PWR_BTN_SENSE)) {
        gpio_config_t in_cfg = {
            .pin_bit_mask = opendiag_pin_bit(PIN_PWR_BTN_SENSE),
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = BOARD_PWR_BTN_ACTIVE_LOW ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
        };
        gpio_config(&in_cfg);
    }

    esp_err_t result = ESP_OK;
    if (!s_adc) {
        /* ADC1 is shared by VBAT (IO1) and VARIO HS_V (IO2). */
        adc_oneshot_unit_init_cfg_t unit_cfg = {
            .unit_id = BOARD_VBAT_ADC_UNIT,
        };
        result = adc_oneshot_new_unit(&unit_cfg, &s_adc);
        if (result != ESP_OK) {
            s_adc = NULL;
            ESP_LOGE(TAG, "ADC1 init failed: %s", esp_err_to_name(result));
            return result;
        }
    }
    if (OPENDIAG_PIN_VALID(PIN_VBAT_ADC) && !s_vbat_ready) {
        esp_err_t err = setup_channel(BOARD_VBAT_ADC_CHANNEL, &s_vbat_cali, &s_vbat_ready);
        if (err != ESP_OK) result = err;
    }
    if (OPENDIAG_PIN_VALID(PIN_VARIO_V_ADC) && !s_vario_ready) {
        esp_err_t err = setup_channel(BOARD_VARIO_ADC_CHANNEL, &s_vario_cali, &s_vario_ready);
        if (err != ESP_OK) result = err;
    }

    ESP_LOGI(TAG, "Power management initialized (PWR_HOLD=IO%d HIGH, VBAT_ADC=IO%d x%.1f, calibrated=%d)",
             (int)PIN_PWR_HOLD, (int)PIN_VBAT_ADC, (double)BOARD_VBAT_DIV_RATIO, (int)(s_vbat_cali != NULL));
    return result;
}

static esp_err_t read_pin_mv(adc_channel_t channel, bool ready, adc_cali_handle_t cali, uint32_t *mv)
{
    if (!s_adc || !ready) return ESP_ERR_INVALID_STATE;
    uint32_t sum = 0;
    for (int i = 0; i < ADC_SAMPLES; ++i) {
        int raw = 0;
        int pin_mv = 0;
        esp_err_t err = adc_oneshot_read(s_adc, channel, &raw);
        if (err != ESP_OK) return err;
        if (cali) {
            err = adc_cali_raw_to_voltage(cali, raw, &pin_mv);
            if (err != ESP_OK) return err;
        } else {
            /* Uncalibrated conversion of the actual ADC sample only. */
            pin_mv = (int)(((int32_t)raw * 3100) / 4095);
        }
        if (pin_mv < 0) pin_mv = 0;
        sum += (uint32_t)pin_mv;
    }
    *mv = (sum + ADC_SAMPLES / 2U) / ADC_SAMPLES;
    return ESP_OK;
}

uint32_t drv_power_read_vbat_mv(void)
{
    uint32_t pin_mv = 0;
    if (read_pin_mv(BOARD_VBAT_ADC_CHANNEL, s_vbat_ready, s_vbat_cali, &pin_mv) != ESP_OK) {
        return 0U; /* No valid measurement */
    }
    /* V2.6: R_VB1 150k / R_VB2 10k divider -> battery voltage = pin voltage * 16.
     * 18 V -> 1125 mV at IO1, 24 V (jump start) -> 1500 mV: inside the 12 dB ADC range (~0..3100 mV). */
    return (uint32_t)(((uint64_t)pin_mv * (BOARD_VBAT_DIV_R1_OHM + BOARD_VBAT_DIV_R2_OHM)
                       + BOARD_VBAT_DIV_R2_OHM / 2U) / BOARD_VBAT_DIV_R2_OHM);
}

esp_err_t drv_power_read_hs_v_mv(uint32_t *mv)
{
    if (!mv) return ESP_ERR_INVALID_ARG;
    uint32_t pin_mv = 0;
    esp_err_t err = read_pin_mv(BOARD_VARIO_ADC_CHANNEL, s_vario_ready, s_vario_cali, &pin_mv);
    if (err != ESP_OK) return err;
    *mv = (uint32_t)(((uint64_t)pin_mv * (BOARD_VARIO_DIV_R1_OHM + BOARD_VARIO_DIV_R2_OHM)
                      + BOARD_VARIO_DIV_R2_OHM / 2U) / BOARD_VARIO_DIV_R2_OHM);
    return ESP_OK;
}

bool drv_power_button_pressed(void)
{
    if (!OPENDIAG_PIN_VALID(PIN_PWR_BTN_SENSE)) return false;
    int lvl = gpio_get_level(PIN_PWR_BTN_SENSE);
    return BOARD_PWR_BTN_ACTIVE_LOW ? (lvl == 0) : (lvl != 0);
}

void drv_power_shutdown(void)
{
    drv_kline_hold_recessive_for_deep_sleep();
    ESP_LOGW(TAG, "Releasing PWR_HOLD (IO%d) -> soft power-off", (int)PIN_PWR_HOLD);
    if (OPENDIAG_PIN_VALID(PIN_PWR_HOLD)) {
        gpio_set_level(PIN_PWR_HOLD, 0);
    }
}

void drv_power_enter_deep_sleep(uint32_t wake_timer_sec)
{
    ESP_LOGW(TAG, "Entering deep sleep (wake=%lu s)", (unsigned long)wake_timer_sec);
    drv_kline_hold_recessive_for_deep_sleep();
    if (wake_timer_sec > 0) {
        esp_sleep_enable_timer_wakeup((uint64_t)wake_timer_sec * 1000000ULL);
    }
    esp_deep_sleep_start();
}

/* --- Anti-drain sleep NVS config & wake implementation --- */
static drv_power_sleep_cfg_t s_sleep_cfg = {
    .ign_off_idle_sec = 300U,
    .ign_off_vbat_mv  = 13000U,
    .wake_vbat_mv     = 13200U,
    .cutoff_vbat_mv   = BOARD_SLEEP_VBAT_MV,
    .wake_poll_sec    = 30U,
    .sleep_mode       = DRV_POWER_SLEEP_DEEP,
};

void drv_power_load_sleep_cfg(void)
{
    nvs_handle_t h;
    if (nvs_open("opendiag_pwr", NVS_READONLY, &h) != ESP_OK) return;
    uint16_t v16 = 0;
    uint8_t  v8  = 0;
    if (nvs_get_u16(h, "idle_s", &v16) == ESP_OK && v16 >= 10U && v16 <= 3600U)  s_sleep_cfg.ign_off_idle_sec = v16;
    if (nvs_get_u16(h, "ign_mv", &v16) == ESP_OK && v16 >= 10000U && v16 <= 15000U) s_sleep_cfg.ign_off_vbat_mv = v16;
    if (nvs_get_u16(h, "wak_mv", &v16) == ESP_OK && v16 >= 10500U && v16 <= 15500U) s_sleep_cfg.wake_vbat_mv = v16;
    if (nvs_get_u16(h, "cut_mv", &v16) == ESP_OK && v16 >= 9500U && v16 <= 13000U)  s_sleep_cfg.cutoff_vbat_mv = v16;
    if (nvs_get_u16(h, "poll_s", &v16) == ESP_OK && v16 >= 5U && v16 <= 600U)    s_sleep_cfg.wake_poll_sec = v16;
    if (nvs_get_u8(h, "mode", &v8) == ESP_OK && v8 <= DRV_POWER_SLEEP_LIGHT)     s_sleep_cfg.sleep_mode = v8;
    nvs_close(h);
}

void drv_power_get_sleep_cfg(drv_power_sleep_cfg_t *out_cfg)
{
    if (out_cfg) *out_cfg = s_sleep_cfg;
}

esp_err_t drv_power_save_sleep_cfg(const drv_power_sleep_cfg_t *cfg)
{
    if (!cfg) return ESP_ERR_INVALID_ARG;
    if (cfg->ign_off_idle_sec < 10U || cfg->ign_off_idle_sec > 3600U) return ESP_ERR_INVALID_ARG;
    if (cfg->ign_off_vbat_mv < 10000U || cfg->ign_off_vbat_mv > 15000U) return ESP_ERR_INVALID_ARG;
    if (cfg->wake_vbat_mv < 10500U || cfg->wake_vbat_mv > 15500U) return ESP_ERR_INVALID_ARG;
    if (cfg->cutoff_vbat_mv < 9500U || cfg->cutoff_vbat_mv > 13000U) return ESP_ERR_INVALID_ARG;
    if (cfg->wake_poll_sec < 5U || cfg->wake_poll_sec > 600U) return ESP_ERR_INVALID_ARG;
    if (cfg->sleep_mode > DRV_POWER_SLEEP_LIGHT) return ESP_ERR_INVALID_ARG;

    nvs_handle_t h;
    esp_err_t err = nvs_open("opendiag_pwr", NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    nvs_set_u16(h, "idle_s", cfg->ign_off_idle_sec);
    nvs_set_u16(h, "ign_mv", cfg->ign_off_vbat_mv);
    nvs_set_u16(h, "wak_mv", cfg->wake_vbat_mv);
    nvs_set_u16(h, "cut_mv", cfg->cutoff_vbat_mv);
    nvs_set_u16(h, "poll_s", cfg->wake_poll_sec);
    nvs_set_u8(h,  "mode",   cfg->sleep_mode);
    err = nvs_commit(h);
    nvs_close(h);
    if (err == ESP_OK) s_sleep_cfg = *cfg;
    return err;
}

esp_err_t drv_power_enter_anti_drain_sleep(bool light_sleep, uint32_t wake_poll_sec)
{
    /* 1. Put CAN1 MCP2518FD into Sleep mode (WAKFIL+WAKIE enabled so CAN1 activity pulls IO7 LOW),
     *    turn off status LED, and latch 74HC595 to all-OFF + CAN0/CAN1 SILENT (0x0600).
     *    In TJA1051T/3 Silent mode (S=HIGH), TXD is disabled while RXD still mirrors CAN bus! */
    (void)drv_twai_bus_enter_sleep(OD_CAN_BUS1);
    drv_led_set_state(DRV_LED_STATE_OFF);
    /* K-Line TX must be recessive (IO17 HIGH) while asleep; held through deep sleep. */
    if (light_sleep) drv_kline_prepare_sleep();
    else             drv_kline_hold_recessive_for_deep_sleep();
    if (drv_sr595_is_ready()) {
        const uint16_t silent_only = (uint16_t)((1U << SR_BIT_CAN0_S) | (1U << SR_BIT_CAN1_S));
        drv_sr595_write_mask(0xFFFFU, silent_only);
    }

    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
    if (wake_poll_sec > 0U) {
        esp_sleep_enable_timer_wakeup((uint64_t)wake_poll_sec * 1000000ULL);
    }

    if (light_sleep) {
        /* Light sleep supports GPIO wakeup on CAN0 RX (IO5), CAN1 MCP2518FD INT (IO7),
         * and PWR_BTN_SENSE (IO14, active-low button). */
        gpio_wakeup_enable(PIN_CAN_RX, GPIO_INTR_LOW_LEVEL);
        gpio_wakeup_enable(PIN_MCP2518FD_INT, GPIO_INTR_LOW_LEVEL);
        gpio_wakeup_enable(PIN_PWR_BTN_SENSE, BOARD_PWR_BTN_ACTIVE_LOW ? GPIO_INTR_LOW_LEVEL : GPIO_INTR_HIGH_LEVEL);
        esp_sleep_enable_gpio_wakeup();
        ESP_LOGI(TAG, "Entering anti-drain LIGHT sleep (poll=%lu s, wake=CAN0_RX/CAN1_INT/BTN/TIMER)",
                 (unsigned long)wake_poll_sec);
        esp_err_t err = esp_light_sleep_start();
        gpio_wakeup_disable(PIN_CAN_RX);
        gpio_wakeup_disable(PIN_MCP2518FD_INT);
        gpio_wakeup_disable(PIN_PWR_BTN_SENSE);
        return err;
    }

    /* Deep sleep: PIN_CAN_RX (IO5 = RTC_GPIO5), PIN_MCP2518FD_INT (IO7 = RTC_GPIO7) and,
     * since V2.6, PIN_PWR_BTN_SENSE (IO14 = RTC_GPIO14, active LOW, R65 10k pull-up)
     * support ext1 active-LOW wake. */
    uint64_t ext1_mask = 0ULL;
    if (rtc_gpio_is_valid_gpio(PIN_CAN_RX)) {
        rtc_gpio_pullup_en(PIN_CAN_RX);
        rtc_gpio_pulldown_dis(PIN_CAN_RX);
        ext1_mask |= (1ULL << (uint32_t)PIN_CAN_RX);
    }
    if (rtc_gpio_is_valid_gpio(PIN_MCP2518FD_INT)) {
        /* R67 10k external pull-up on the board; internal pull-up kept as harmless backup. */
        rtc_gpio_pullup_en(PIN_MCP2518FD_INT);
        rtc_gpio_pulldown_dis(PIN_MCP2518FD_INT);
        ext1_mask |= (1ULL << (uint32_t)PIN_MCP2518FD_INT);
    }
    if (rtc_gpio_is_valid_gpio(PIN_PWR_BTN_SENSE)) {
        /* R65 10k external pull-up; button pulls IO14 LOW through D29. */
        rtc_gpio_pullup_en(PIN_PWR_BTN_SENSE);
        rtc_gpio_pulldown_dis(PIN_PWR_BTN_SENSE);
        ext1_mask |= (1ULL << (uint32_t)PIN_PWR_BTN_SENSE);
    }
    if (ext1_mask != 0ULL) {
        esp_sleep_enable_ext1_wakeup(ext1_mask, ESP_EXT1_WAKEUP_ANY_LOW);
    }
    ESP_LOGI(TAG, "Entering anti-drain DEEP sleep (poll=%lu s, wake=CAN0_RX/CAN1_INT/BTN_IO14_EXT1/TIMER)",
             (unsigned long)wake_poll_sec);
    esp_deep_sleep_start();
    return ESP_OK;
}
