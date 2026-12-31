/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Written from scratch by 郭知秋, Grok Bot for OpenDIAG V2.0
 *
 * Dual daisy-chained 74HC595D (U20 + U21) driver sharing SPI2 (RF_SCK/RF_MOSI).
 * Safe-init sequence: keep SR_OE_N HIGH -> shift & latch 0x0000 -> drive SR_OE_N LOW.
 */

#ifndef OPENDIAG_DRV_SR595_H
#define OPENDIAG_DRV_SR595_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

esp_err_t drv_sr595_init(void);
esp_err_t drv_sr595_deinit(void);
bool      drv_sr595_is_ready(void);

esp_err_t drv_sr595_set_bit(uint8_t bit, bool level);
esp_err_t drv_sr595_write_mask(uint16_t mask, uint16_t value);
uint16_t  drv_sr595_get_shadow(void);
esp_err_t drv_sr595_set_oe(bool enable);

#endif /* OPENDIAG_DRV_SR595_H */
