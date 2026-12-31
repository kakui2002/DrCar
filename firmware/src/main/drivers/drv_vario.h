/*
 * OpenDIAG Firmware v0.1 — VARIO Adjustable Voltage Driver
 * Authors: 郭知秋, Grok Bot
 * License: GPL-3.0-or-later
 */

#ifndef OPENDIAG_DRV_VARIO_H
#define OPENDIAG_DRV_VARIO_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

esp_err_t drv_vario_init(void);
bool      drv_vario_is_ready(void);
esp_err_t drv_vario_set_mv(uint32_t mv);
esp_err_t drv_vario_read_mv(uint32_t *mv);

/* Legacy declarations (not implemented; use drv_vario_set_mv). */
esp_err_t drv_vario_deinit(void);
esp_err_t drv_vario_set_voltage_mv(uint32_t mv);
uint32_t  drv_vario_get_voltage_mv(void);
esp_err_t drv_vario_enable(bool enable);

#endif /* OPENDIAG_DRV_VARIO_H */
