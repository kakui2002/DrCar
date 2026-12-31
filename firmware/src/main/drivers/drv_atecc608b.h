/*
 * OpenDIAG Firmware v0.1 — ATECC608B Secure Element I2C Driver
 * Authors: 郭知秋, Grok Bot
 * License: GPL-3.0-or-later
 */

#ifndef OPENDIAG_DRV_ATECC608B_H
#define OPENDIAG_DRV_ATECC608B_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

typedef struct {
    bool    present;
    uint8_t serial[9];
    uint8_t revision[4];
} drv_atecc608b_info_t;

esp_err_t drv_atecc608b_init(void);
esp_err_t drv_atecc608b_deinit(void);
bool      drv_atecc608b_is_ready(void);

/* Wake device, read revision (Info opcode 0x30) and 9-byte serial number */
esp_err_t drv_atecc608b_probe(drv_atecc608b_info_t *info);

/* Hardware challenge-response verification hook.
 * When ATECC608B is present, verifies an ECDSA/HMAC response against the 32-byte challenge.
 * In v0.1 without real hardware, returns ESP_ERR_NOT_SUPPORTED so callers can apply documented stub policy. */
esp_err_t drv_atecc608b_verify_challenge(const uint8_t challenge[32],
                                         const uint8_t *response,
                                         size_t response_len,
                                         bool *out_valid);

#endif /* OPENDIAG_DRV_ATECC608B_H */
