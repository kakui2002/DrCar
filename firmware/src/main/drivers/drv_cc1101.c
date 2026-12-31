/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Written from scratch by 郭知秋, Grok Bot.
 */

#include "drv_cc1101.h"
#include "board_pins.h"
#include "driver/spi_master.h"
#include "esp_log.h"

static const char *TAG = "drv_cc1101";
static spi_device_handle_t s_spi = NULL;
static bool s_ready = false;

static esp_err_t cc1101_read_status_reg(uint8_t addr, uint8_t *val)
{
    uint8_t tx[2] = { (uint8_t)(addr | 0xC0U), 0x00 };
    uint8_t rx[2] = { 0 };
    spi_transaction_t t = { .length = 16, .tx_buffer = tx, .rx_buffer = rx };
    esp_err_t err = spi_device_transmit(s_spi, &t);
    if (err == ESP_OK && val) *val = rx[1];
    return err;
}

esp_err_t drv_cc1101_init(void)
{
    if (!OPENDIAG_PIN_VALID(PIN_CC1101_SCK) || !OPENDIAG_PIN_VALID(PIN_CC1101_MOSI) ||
        !OPENDIAG_PIN_VALID(PIN_CC1101_MISO) || !OPENDIAG_PIN_VALID(PIN_CC1101_CS)) {
        ESP_LOGW(TAG, "CC1101 SPI pins not configured; driver disabled");
        return ESP_ERR_NOT_SUPPORTED;
    }
    spi_bus_config_t buscfg = {
        .mosi_io_num = PIN_CC1101_MOSI,
        .miso_io_num = PIN_CC1101_MISO,
        .sclk_io_num = PIN_CC1101_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
    };
    /* Tolerate ESP_ERR_INVALID_STATE since SPI2 is shared with 74HC595D chain */
    esp_err_t err = spi_bus_initialize(BOARD_CC1101_SPI_HOST, &buscfg, SPI_DMA_CH_AUTO);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;

    gpio_config_t gdo_cfg = {
        .pin_bit_mask = opendiag_pin_bit(PIN_CC1101_GDO0) | opendiag_pin_bit(PIN_CC1101_GDO2),
        .mode = GPIO_MODE_INPUT,
    };
    err = gpio_config(&gdo_cfg);
    if (err != ESP_OK) return err;

    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = 2000000,
        .mode = 0,
        .spics_io_num = PIN_CC1101_CS,
        .queue_size = 4,
    };
    err = spi_bus_add_device(BOARD_CC1101_SPI_HOST, &devcfg, &s_spi);
    if (err == ESP_OK) {
        s_ready = true;
        ESP_LOGI(TAG, "CC1101 SPI2 device ready (CS=IO%d, GDO0=IO%d, GDO2=IO%d)",
                 (int)PIN_CC1101_CS, (int)PIN_CC1101_GDO0, (int)PIN_CC1101_GDO2);
    }
    return err;
}

bool drv_cc1101_is_ready(void) { return s_ready; }

esp_err_t drv_cc1101_read_partnum_version(uint8_t *partnum, uint8_t *version)
{
    if (!s_ready) return ESP_ERR_INVALID_STATE;
    esp_err_t e1 = cc1101_read_status_reg(0x30, partnum);
    esp_err_t e2 = cc1101_read_status_reg(0x31, version);
    return (e1 == ESP_OK) ? e2 : e1;
}

esp_err_t drv_cc1101_deinit(void)
{
    if (!s_ready) return ESP_OK;
    if (s_spi) {
        spi_bus_remove_device(s_spi);
        s_spi = NULL;
    }
    s_ready = false;
    return ESP_OK;
}

esp_err_t drv_cc1101_probe(drv_cc1101_info_t *info)
{
    if (!info) return ESP_ERR_INVALID_ARG;
    info->present = false;
    info->partnum = 0;
    info->version = 0;
    if (!s_ready) return ESP_ERR_NOT_SUPPORTED;

    uint8_t pn = 0, ver = 0;
    esp_err_t err = drv_cc1101_read_partnum_version(&pn, &ver);
    if (err != ESP_OK) return err;

    info->partnum = pn;
    info->version = ver;
    /* TI CC1101 typically reports PARTNUM=0x00, VERSION=0x14 (or 0x04) */
    info->present = (pn == 0x00 && (ver == 0x14 || ver == 0x04));
    return ESP_OK;
}
