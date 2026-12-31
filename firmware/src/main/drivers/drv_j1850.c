/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Pure-C ESP-IDF RMT v2 driver by 郭知秋, Grok Bot.
 *             Pulse timings & PWM codec derived from maximus64/opendiag-arduino (GPL-3.0-only).
 */

#include "drv_j1850.h"
#include "drv_sr595.h"
#include "board_pins.h"
#include "opendiag.h"
#include "protocols/j1850_pwm_codec.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_rx.h"
#include "driver/gpio.h"
#include "esp_rom_gpio.h"
#include "soc/gpio_struct.h"
#include "soc/gpio_sig_map.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <string.h>

static const char *TAG = "drv_j1850";

static bool                 s_ready    = false;
static drv_j1850_mode_t     s_mode     = DRV_J1850_MODE_PWM;
static rmt_channel_handle_t s_tx_ch    = NULL;
static rmt_channel_handle_t s_rx_ch    = NULL;
static rmt_encoder_handle_t s_copy_enc = NULL;
static SemaphoreHandle_t    s_rx_sem   = NULL;
static size_t               s_rx_num   = 0;

static bool IRAM_ATTR j1850_rx_done_cb(rmt_channel_handle_t ch,
                                       const rmt_rx_done_event_data_t *edata,
                                       void *user_ctx)
{
    (void)ch; (void)user_ctx;
    BaseType_t woken = pdFALSE;
    s_rx_num = edata->num_symbols;
    if (s_rx_sem) xSemaphoreGiveFromISR(s_rx_sem, &woken);
    return woken == pdTRUE;
}

uint8_t drv_j1850_crc8(const uint8_t *data, size_t len)
{
    return od_j1850_crc8(data, len);
}

/* Park J1850_TX_N low (passive). */
static esp_err_t j1850_tx_n_passive(void)
{
    if (!OPENDIAG_PIN_VALID(PIN_J1850_TX_N)) return ESP_OK;
    gpio_set_level(PIN_J1850_TX_N, 0);
    esp_rom_gpio_pad_select_gpio(PIN_J1850_TX_N);
    esp_rom_gpio_connect_out_signal(PIN_J1850_TX_N, SIG_GPIO_OUT_IDX, false, false);
    gpio_config_t cfg = {
        .pin_bit_mask = opendiag_pin_bit(PIN_J1850_TX_N),
        .mode = GPIO_MODE_OUTPUT,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
    };
    return gpio_config(&cfg);
}

esp_err_t drv_j1850_init(drv_j1850_mode_t mode)
{
    gpio_num_t rx_pin = (mode == DRV_J1850_MODE_PWM) ? PIN_J1850_PWM_RX : PIN_J1850_VPW_RX;
    if (!OPENDIAG_PIN_VALID(PIN_J1850_TX_P) || !OPENDIAG_PIN_VALID(rx_pin)) {
        ESP_LOGW(TAG, "J1850 pins not configured; RMT driver disabled");
        return ESP_ERR_NOT_SUPPORTED;
    }
    if (s_ready) drv_j1850_deinit();

    /* V2.6: select PWM (0, 6.07 V) vs VPW (1, 8.03 V) via 74HC595D U21 Q0 (J1850_MODE).
     * Polarity is inverted versus V2.2..V2.4 firmware: J1850_MODE HIGH turns on Q6, which
     * shorts R41 and raises the TPS7A1601 (U14) output to the VPW level. */
    if (drv_sr595_is_ready()) {
        drv_sr595_set_bit(SR_BIT_J1850_MODE, (mode == DRV_J1850_MODE_VPW));
    }

    s_mode = mode;
    esp_err_t n_err = j1850_tx_n_passive();
    if (n_err != ESP_OK) return n_err;
    s_rx_sem = xSemaphoreCreateBinary();
    if (!s_rx_sem) return ESP_ERR_NO_MEM;

    rmt_tx_channel_config_t tx_cfg = {
        .gpio_num = PIN_J1850_TX_P,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 1000000, /* 1 us per tick */
        .mem_block_symbols = 128,
        .trans_queue_depth = 4,
    };
    esp_err_t err = rmt_new_tx_channel(&tx_cfg, &s_tx_ch);
    if (err != ESP_OK) return err;

    rmt_copy_encoder_config_t enc_cfg = {};
    err = rmt_new_copy_encoder(&enc_cfg, &s_copy_enc);
    if (err != ESP_OK) return err;

    rmt_rx_channel_config_t rx_cfg = {
        .gpio_num = rx_pin,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 1000000,
        .mem_block_symbols = 128,
    };
    err = rmt_new_rx_channel(&rx_cfg, &s_rx_ch);
    if (err != ESP_OK) return err;

    rmt_rx_event_callbacks_t cbs = { .on_recv_done = j1850_rx_done_cb };
    rmt_rx_register_event_callbacks(s_rx_ch, &cbs, NULL);

    rmt_enable(s_tx_ch);
    rmt_enable(s_rx_ch);
    /* In differential PWM mode both TX drivers are active-high and must switch
     * together. Mirror the RMT output onto TX_N without using another RMT channel.
     * VPW is single-wire, so TX_N stays passive. */
    if (mode == DRV_J1850_MODE_PWM && OPENDIAG_PIN_VALID(PIN_J1850_TX_N)) {
        uint32_t sig = GPIO.func_out_sel_cfg[PIN_J1850_TX_P].func_sel;
        if (sig < RMT_SIG_OUT0_IDX || sig > RMT_SIG_OUT3_IDX) {
            ESP_LOGE(TAG, "Unexpected J1850 TX matrix signal %lu", (unsigned long)sig);
            s_ready = true;
            drv_j1850_deinit();
            return ESP_ERR_INVALID_STATE;
        }
        gpio_pulldown_dis(PIN_J1850_TX_N);
        esp_rom_gpio_connect_out_signal(PIN_J1850_TX_N, sig, false, false);
    }
    s_ready = true;
    ESP_LOGI(TAG, "J1850 RMT initialized (%s, TX_P=IO%d, RX=IO%d)",
             mode == DRV_J1850_MODE_PWM ? "PWM" : "VPW", (int)PIN_J1850_TX_P, (int)rx_pin);
    return ESP_OK;
}

esp_err_t drv_j1850_deinit(void)
{
    if (!s_ready) return ESP_OK;
    j1850_tx_n_passive();
    if (s_tx_ch)    { rmt_disable(s_tx_ch); rmt_del_channel(s_tx_ch); s_tx_ch = NULL; }
    if (s_rx_ch)    { rmt_disable(s_rx_ch); rmt_del_channel(s_rx_ch); s_rx_ch = NULL; }
    if (s_copy_enc) { rmt_del_encoder(s_copy_enc); s_copy_enc = NULL; }
    if (s_rx_sem)   { vSemaphoreDelete(s_rx_sem); s_rx_sem = NULL; }
    s_ready = false;
    return ESP_OK;
}

bool drv_j1850_is_ready(void) { return s_ready; }

esp_err_t drv_j1850_set_mode(drv_j1850_mode_t mode)
{
    return drv_j1850_init(mode);
}

esp_err_t drv_j1850_send(const uint8_t *frame, size_t len, bool append_crc)
{
    if (!s_ready || !frame || len == 0 || len > 11) return ESP_ERR_INVALID_ARG;

    uint8_t wire[12];
    memcpy(wire, frame, len);
    size_t total = len;
    if (append_crc) {
        wire[len] = od_j1850_crc8(frame, len);
        total = len + 1;
    }

    rmt_symbol_word_t syms[112];
    size_t idx = 0;

    if (s_mode == DRV_J1850_MODE_PWM) {
        /* Use upstream maximus64/opendiag-arduino PWM timing constants */
        syms[idx++] = (rmt_symbol_word_t){ .level0 = 1, .duration0 = J1850_PWM_TP7_NOM,
                                           .level1 = 0, .duration1 = J1850_PWM_TP4_NOM - J1850_PWM_TP7_NOM };
        for (size_t b = 0; b < total && idx < 110; ++b) {
            for (int bit = 7; bit >= 0 && idx < 110; --bit) {
                bool one = (wire[b] & (1U << bit)) != 0;
                uint16_t act = one ? J1850_PWM_TP1_NOM : J1850_PWM_TP2_NOM;
                syms[idx++] = (rmt_symbol_word_t){
                    .level0 = 1, .duration0 = act,
                    .level1 = 0, .duration1 = (uint16_t)(24U - act),
                };
            }
        }
        syms[idx++] = (rmt_symbol_word_t){ .level0 = 0, .duration0 = 48, .level1 = 0, .duration1 = 24 };
    } else {
        uint16_t pulses[128];
        size_t n = 0;
        pulses[n++] = 200;
        for (size_t b = 0; b < total; ++b) {
            for (int bit = 7; bit >= 0; --bit) {
                bool one = (wire[b] & (1U << bit)) != 0;
                bool active = (n % 2 == 0);
                pulses[n++] = (active ? (one ? 64 : 128) : (one ? 128 : 64));
            }
        }
        pulses[n++] = 200;
        for (size_t i = 0; i < n && idx < 112; i += 2) {
            syms[idx++] = (rmt_symbol_word_t){
                .level0 = 1, .duration0 = pulses[i],
                .level1 = 0, .duration1 = (i + 1 < n) ? pulses[i + 1] : 200,
            };
        }
    }

    rmt_transmit_config_t tx_cfg = { .loop_count = 0 };
    esp_err_t err = rmt_transmit(s_tx_ch, s_copy_enc, syms, idx * sizeof(rmt_symbol_word_t), &tx_cfg);
    if (err == ESP_OK) err = rmt_tx_wait_all_done(s_tx_ch, 100);
    return err;
}

esp_err_t drv_j1850_receive(uint8_t *buf, size_t max_len, size_t *out_len, bool verify_crc, uint32_t timeout_ms)
{
    if (!s_ready || !buf || !out_len) return ESP_ERR_INVALID_ARG;
    *out_len = 0;

    rmt_symbol_word_t raw[112];
    rmt_receive_config_t rx_cfg = {
        .signal_range_min_ns = 3000,
        .signal_range_max_ns = 500000,
    };
    esp_err_t err = rmt_receive(s_rx_ch, raw, sizeof(raw), &rx_cfg);
    if (err != ESP_OK) return err;

    if (xSemaphoreTake(s_rx_sem, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    if (s_mode == DRV_J1850_MODE_PWM && s_rx_num > 1) {
        j1850_pwm_rx_t rx;
        j1850_pwm_rx_status_t st = j1850_pwm_decode(raw, s_rx_num, &rx);
        if (st == J1850_PWM_RX_OK && rx.len >= 2) {
            size_t decoded = rx.len;
            if (verify_crc) {
                uint8_t expect = od_j1850_crc8(rx.data, decoded - 1);
                if (rx.data[decoded - 1] != expect) return ESP_ERR_INVALID_CRC;
                decoded -= 1;
            }
            if (decoded > max_len) decoded = max_len;
            memcpy(buf, rx.data, decoded);
            *out_len = decoded;
            return ESP_OK;
        }
    } else if (s_mode == DRV_J1850_MODE_VPW && s_rx_num > 1) {
        /* Flatten RMT symbol pairs into portable od_pulse_t array and decode via libopendiag */
        od_pulse_t pulses[224];
        size_t pcnt = 0;
        for (size_t i = 0; i < s_rx_num && pcnt + 2 <= 224; i++) {
            pulses[pcnt].level       = (uint8_t)raw[i].level0;
            pulses[pcnt].duration_us = (uint16_t)raw[i].duration0;
            pcnt++;
            if (raw[i].duration1 > 0 || i + 1 == s_rx_num) {
                pulses[pcnt].level       = (uint8_t)raw[i].level1;
                pulses[pcnt].duration_us = (uint16_t)raw[i].duration1;
                pcnt++;
            }
        }
        od_j1850_vpw_rx_t vrx;
        od_err_t derr = od_j1850_vpw_decode_pulses(pulses, pcnt, true, verify_crc, &vrx);
        if (derr == OD_ERR_PROTOCOL) {
            /* Fallback: try active-low polarity if transceiver inverts RX */
            derr = od_j1850_vpw_decode_pulses(pulses, pcnt, false, verify_crc, &vrx);
        }
        if (derr == OD_OK && vrx.len > 0) {
            size_t decoded = (vrx.len > max_len) ? max_len : vrx.len;
            memcpy(buf, vrx.data, decoded);
            *out_len = decoded;
            return ESP_OK;
        }
        if (derr == OD_ERR_CRC) return ESP_ERR_INVALID_CRC;
    }
    return ESP_ERR_INVALID_RESPONSE;
}
