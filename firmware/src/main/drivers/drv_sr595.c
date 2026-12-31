/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Written from scratch by 郭知秋, Grok Bot for OpenDIAG V2.0
 */

#include "drv_sr595.h"
#include "board_pins.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static const char *TAG = "drv_sr595";

static spi_device_handle_t s_spi_dev = NULL;
static SemaphoreHandle_t   s_lock    = NULL;
static uint16_t            s_shadow  = 0x0000;
static bool                s_ready   = false;

static esp_err_t sr595_flush_locked(uint16_t val)
{
    /* Shift U21 (high byte) first so it travels through U20 into U21, then U20 (low byte) */
    uint8_t tx[2] = {
        (uint8_t)((val >> 8) & 0xFFU), /* U21 (bits 15..8) */
        (uint8_t)(val & 0xFFU),        /* U20 (bits  7..0) */
    };
    spi_transaction_t t = {
        .length = 16,
        .tx_buffer = tx,
    };
    esp_err_t err = spi_device_transmit(s_spi_dev, &t);
    if (err != ESP_OK) return err;

    /* Rising edge on RCLK (SR_LATCH) transfers shift register -> storage register */
    gpio_set_level(PIN_SR_LATCH, 1);
    esp_rom_delay_us(1);
    gpio_set_level(PIN_SR_LATCH, 0);
    s_shadow = val;
    return ESP_OK;
}

esp_err_t drv_sr595_init(void)
{
    if (!OPENDIAG_PIN_VALID(PIN_SR_LATCH) || !OPENDIAG_PIN_VALID(PIN_SR_OE_N) ||
        !OPENDIAG_PIN_VALID(PIN_SPI2_SCK) || !OPENDIAG_PIN_VALID(PIN_SPI2_MOSI)) {
        ESP_LOGW(TAG, "74HC595 pins not configured; driver disabled");
        return ESP_ERR_NOT_SUPPORTED;
    }
    if (s_ready) return ESP_OK;

    /* 1. Keep SR_OE_N HIGH (outputs Hi-Z / disabled) BEFORE touching anything else */
    gpio_set_level(PIN_SR_OE_N, 1);
    gpio_set_level(PIN_SR_LATCH, 0);
    gpio_config_t io = {
        .pin_bit_mask = opendiag_pin_bit(PIN_SR_OE_N) | opendiag_pin_bit(PIN_SR_LATCH),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&io);
    gpio_set_level(PIN_SR_OE_N, 1);
    gpio_set_level(PIN_SR_LATCH, 0);

    /* Deselect CC1101 (RF_CSN = IO41 on V2.6) and MCP2518FD (IO6) before clocking the shared SPI2 bus.
     * IO6 has R66 10k external pull-up; RF_CSN has R78 10k external pull-up since V2.9 (V3.0).
     * The internal pull-ups are a harmless backup. */
    uint64_t cs_mask = 0ULL;
    if (OPENDIAG_PIN_VALID(PIN_CC1101_CS)) {
        gpio_set_level(PIN_CC1101_CS, 1);
        cs_mask |= opendiag_pin_bit(PIN_CC1101_CS);
    }
    if (OPENDIAG_PIN_VALID(PIN_MCP2518FD_CS)) {
        gpio_set_level(PIN_MCP2518FD_CS, 1);
        cs_mask |= opendiag_pin_bit(PIN_MCP2518FD_CS);
    }
    if (cs_mask != 0ULL) {
        gpio_config_t cs = {
            .pin_bit_mask = cs_mask,
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_ENABLE,
        };
        esp_err_t cs_err = gpio_config(&cs);
        if (cs_err != ESP_OK) return cs_err;
    }

    /* 2. Initialize shared SPI2 bus (tolerates ESP_ERR_INVALID_STATE if CC1101 already initialized it) */
    spi_bus_config_t buscfg = {
        .mosi_io_num = PIN_SPI2_MOSI,
        .miso_io_num = PIN_SPI2_MISO,
        .sclk_io_num = PIN_SPI2_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 512,
    };
    esp_err_t err = spi_bus_initialize(BOARD_SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }

    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = 2000000, /* 2 MHz safe for 74HC595D at 3.3V */
        .mode = 0,
        .spics_io_num = -1,        /* Manual latch via PIN_SR_LATCH */
        .queue_size = 2,
    };
    err = spi_bus_add_device(BOARD_SPI2_HOST, &devcfg, &s_spi_dev);
    if (err != ESP_OK) return err;

    s_lock = xSemaphoreCreateMutex();
    if (!s_lock) {
        spi_bus_remove_device(s_spi_dev);
        s_spi_dev = NULL;
        return ESP_ERR_NO_MEM;
    }

    /* 3. Shift and latch CAN0_S (bit 9) = 1 and CAN1_S (bit 10) = 1 (0x0600) while OE_N is HIGH,
     *    so both TJA1051 CAN transceivers start in SILENT mode and all other outputs stay 0. */
    const uint16_t boot_safe_val = BOARD_SR_BOOT_LATCH;
    err = sr595_flush_locked(boot_safe_val);
    if (err != ESP_OK) return err;

    /* 4. NOW drive SR_OE_N LOW to enable outputs cleanly at 0x0600 (CAN0/1 silent, all others 0) */
    gpio_set_level(PIN_SR_OE_N, 0);
    s_ready = true;
    ESP_LOGI(TAG, "74HC595D chain (U20+U21) initialized safely (shadow=0x%04x, CAN0/1 silent, OE_N=LOW)",
             (unsigned)boot_safe_val);
    return ESP_OK;
}

esp_err_t drv_sr595_deinit(void)
{
    if (!s_ready) return ESP_OK;
    gpio_set_level(PIN_SR_OE_N, 1); /* Disable outputs */
    if (s_spi_dev) {
        spi_bus_remove_device(s_spi_dev);
        s_spi_dev = NULL;
    }
    if (s_lock) {
        vSemaphoreDelete(s_lock);
        s_lock = NULL;
    }
    s_ready = false;
    return ESP_OK;
}

bool drv_sr595_is_ready(void) { return s_ready; }

esp_err_t drv_sr595_set_bit(uint8_t bit, bool level)
{
    if (!s_ready || bit >= 16U) {
        return s_ready ? ESP_ERR_INVALID_ARG : ESP_ERR_INVALID_STATE;
    }
    uint16_t mask = (uint16_t)(1U << bit);
    return drv_sr595_write_mask(mask, level ? mask : 0x0000U);
}

esp_err_t drv_sr595_write_mask(uint16_t mask, uint16_t value)
{
    if (!s_ready) return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    uint16_t next = (uint16_t)((s_shadow & (uint16_t)(~mask)) | (value & mask));
    esp_err_t err = sr595_flush_locked(next);
    xSemaphoreGive(s_lock);
    return err;
}

uint16_t drv_sr595_get_shadow(void)
{
    return s_shadow;
}

esp_err_t drv_sr595_set_oe(bool enable)
{
    if (!OPENDIAG_PIN_VALID(PIN_SR_OE_N)) return ESP_ERR_NOT_SUPPORTED;
    if (enable && !s_ready) return ESP_ERR_INVALID_STATE; /* Never enable before the zero latch */
    return gpio_set_level(PIN_SR_OE_N, enable ? 0 : 1);
}
