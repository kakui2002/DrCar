/*
 * OpenDIAG Firmware v0.1 — CC1101 SPI Probe Driver
 * Authors: 郭知秋, Grok Bot
 * License: GPL-3.0-or-later
 */

#ifndef OPENDIAG_DRV_CC1101_H
#define OPENDIAG_DRV_CC1101_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

typedef struct {
    bool    present;
    uint8_t partnum;
    uint8_t version;
} drv_cc1101_info_t;

esp_err_t drv_cc1101_init(void);
esp_err_t drv_cc1101_deinit(void);
esp_err_t drv_cc1101_probe(drv_cc1101_info_t *info);

#endif /* OPENDIAG_DRV_CC1101_H */
