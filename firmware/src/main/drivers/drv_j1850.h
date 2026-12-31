/*
 * OpenDIAG Firmware v0.1 — SAE J1850 PWM (41.6k) / VPW (10.4k) RMT Driver
 * Authors: 郭知秋, Grok Bot
 * License: GPL-3.0-or-later
 */

#ifndef OPENDIAG_DRV_J1850_H
#define OPENDIAG_DRV_J1850_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

typedef enum {
    DRV_J1850_MODE_PWM = 0, /* 41.6 kbps (Ford) */
    DRV_J1850_MODE_VPW = 1, /* 10.4 kbps (GM / Chrysler) */
} drv_j1850_mode_t;

esp_err_t drv_j1850_init(drv_j1850_mode_t mode);
esp_err_t drv_j1850_deinit(void);
bool      drv_j1850_is_ready(void);
esp_err_t drv_j1850_set_mode(drv_j1850_mode_t mode);

/* Transmit raw J1850 frame (caller includes header + data; driver appends CRC-8 if append_crc=true) */
esp_err_t drv_j1850_send(const uint8_t *frame, size_t len, bool append_crc);

/* Receive raw J1850 frame (verifies CRC-8 when verify_crc=true and strips CRC byte on return) */
esp_err_t drv_j1850_receive(uint8_t *buf, size_t max_len, size_t *out_len, bool verify_crc, uint32_t timeout_ms);

/* SAE J1850 CRC-8 (poly 0x1D, init 0xFF, xorout 0xFF) */
uint8_t   drv_j1850_crc8(const uint8_t *data, size_t len);

#endif /* OPENDIAG_DRV_J1850_H */
