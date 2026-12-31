/*
 * OpenDIAG Firmware v0.1 — ATECC608B Secure Element I2C Driver (ESP-IDF v5 i2c_master)
 * Authors: 郭知秋, Grok Bot
 * License: GPL-3.0-or-later
 */

#include "drv_atecc608b.h"
#include "board_pins.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>

static const char *TAG = "drv_atecc608b";

static i2c_master_bus_handle_t s_bus = NULL;
static i2c_master_dev_handle_t s_dev = NULL;
static bool s_ready = false;

/* ATECC608B 16-bit CRC (poly 0x8005, bit-reversed) */
static void atecc_crc16(const uint8_t *data, size_t len, uint8_t crc_out[2])
{
    uint16_t crc = 0;
    for (size_t i = 0; i < len; i++) {
        for (uint8_t shift = 0x01; shift != 0; shift <<= 1) {
            uint8_t data_bit = (data[i] & shift) ? 1 : 0;
            uint8_t crc_bit  = (crc >> 15) & 1;
            crc <<= 1;
            if (data_bit != crc_bit) {
                crc ^= 0x8005;
            }
        }
    }
    crc_out[0] = (uint8_t)(crc & 0xFF);
    crc_out[1] = (uint8_t)((crc >> 8) & 0xFF);
}

static esp_err_t atecc_wake(void)
{
    /* Send 0x00 to general-call address to pull SDA low >= 60us, then wait tWHI >= 1.5ms */
    uint8_t zero = 0x00;
    i2c_master_transmit(s_dev, &zero, 1, 20); /* NACK expected on wake */
    vTaskDelay(pdMS_TO_TICKS(2));

    uint8_t resp[4] = {0};
    esp_err_t err = i2c_master_receive(s_dev, resp, sizeof(resp), 50);
    if (err != ESP_OK) return err;
    /* Expected wake response: 0x04 0x11 0x33 0x43 */
    if (resp[0] == 0x04 && resp[1] == 0x11) {
        return ESP_OK;
    }
    return ESP_ERR_INVALID_RESPONSE;
}

static esp_err_t atecc_command(uint8_t opcode, uint8_t param1, uint16_t param2,
                               uint32_t exec_ms, uint8_t *resp, size_t resp_len)
{
    uint8_t pkt[8];
    pkt[0] = 0x03; /* Word address: Command */
    pkt[1] = 0x07; /* Count = 7 (count + opcode + p1 + p2(2) + crc(2)) */
    pkt[2] = opcode;
    pkt[3] = param1;
    pkt[4] = (uint8_t)(param2 & 0xFF);
    pkt[5] = (uint8_t)((param2 >> 8) & 0xFF);
    atecc_crc16(&pkt[1], 5, &pkt[6]);

    esp_err_t err = i2c_master_transmit(s_dev, pkt, sizeof(pkt), 50);
    if (err != ESP_OK) return err;

    vTaskDelay(pdMS_TO_TICKS(exec_ms));
    return i2c_master_receive(s_dev, resp, resp_len, 50);
}

esp_err_t drv_atecc608b_init(void)
{
    if (!OPENDIAG_PIN_VALID(PIN_I2C_SDA) || !OPENDIAG_PIN_VALID(PIN_I2C_SCL)) {
        ESP_LOGW(TAG, "I2C pins are GPIO_NUM_NC (placeholder); ATECC608B driver disabled");
        return ESP_ERR_NOT_SUPPORTED;
    }

    if (s_ready) return ESP_OK;

    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = BOARD_I2C_PORT,
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_bus);
    if (err != ESP_OK) return err;

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = BOARD_ATECC608B_ADDR,
        .scl_speed_hz = 100000, /* 100 kHz so wake pulse >= 60us */
    };
    err = i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev);
    if (err != ESP_OK) {
        i2c_del_master_bus(s_bus);
        s_bus = NULL;
        return err;
    }

    s_ready = true;
    return ESP_OK;
}

esp_err_t drv_atecc608b_deinit(void)
{
    if (!s_ready) return ESP_OK;
    if (s_dev) {
        i2c_master_bus_rm_device(s_dev);
        s_dev = NULL;
    }
    if (s_bus) {
        i2c_del_master_bus(s_bus);
        s_bus = NULL;
    }
    s_ready = false;
    return ESP_OK;
}

bool drv_atecc608b_is_ready(void)
{
    return s_ready;
}

esp_err_t drv_atecc608b_probe(drv_atecc608b_info_t *info)
{
    if (!info) return ESP_ERR_INVALID_ARG;
    memset(info, 0, sizeof(*info));

    if (!s_ready) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    esp_err_t err = atecc_wake();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "ATECC608B wake failed: %s", esp_err_to_name(err));
        return err;
    }

    /* Info command (opcode 0x30, mode 0x00 Revision) -> 7 bytes: count + 4 data + 2 crc */
    uint8_t rev_resp[7] = {0};
    err = atecc_command(0x30, 0x00, 0x0000, 5, rev_resp, sizeof(rev_resp));
    if (err == ESP_OK && rev_resp[0] == 7) {
        memcpy(info->revision, &rev_resp[1], 4);
    }

    /* Read config zone word 0..3 (serial bytes 0..3, 8..12) via Read opcode 0x02 */
    uint8_t r0[7] = {0}, r2[7] = {0}, r3[7] = {0};
    if (atecc_command(0x02, 0x00, 0x0000, 5, r0, sizeof(r0)) == ESP_OK &&
        atecc_command(0x02, 0x00, 0x0002, 5, r2, sizeof(r2)) == ESP_OK &&
        atecc_command(0x02, 0x00, 0x0003, 5, r3, sizeof(r3)) == ESP_OK) {
        memcpy(&info->serial[0], &r0[1], 4);
        memcpy(&info->serial[4], &r2[1], 4);
        info->serial[8] = r3[1];
        info->present = true;
    }

    /* Send sleep word address 0x01 */
    uint8_t sleep_cmd = 0x01;
    i2c_master_transmit(s_dev, &sleep_cmd, 1, 20);
    return info->present ? ESP_OK : ESP_ERR_NOT_FOUND;
}

esp_err_t drv_atecc608b_verify_challenge(const uint8_t challenge[32],
                                         const uint8_t *response,
                                         size_t response_len,
                                         bool *out_valid)
{
    if (!challenge || !response || !out_valid) {
        return ESP_ERR_INVALID_ARG;
    }
    *out_valid = false;
    if (!s_ready) {
        /* Hardware not connected in v0.1 */
        return ESP_ERR_NOT_SUPPORTED;
    }
    (void)response_len;
    /* TODO: Implement ATECC608B Verify/MAC opcode once provisioned on V2.0 board */
    return ESP_ERR_NOT_SUPPORTED;
}
