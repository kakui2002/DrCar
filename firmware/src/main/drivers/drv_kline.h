/*
 * OpenDIAG Firmware v0.8 — K-Line (ISO 9141-2 / ISO 14230-4) UART Driver, board V3.0 (K-Line path unchanged since V2.6)
 * Authors: 郭知秋, Grok Bot
 * License: GPL-3.0-or-later
 */

#ifndef OPENDIAG_DRV_KLINE_H
#define OPENDIAG_DRV_KLINE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#define DRV_KLINE_DEFAULT_BAUD  10400

/* Call early at boot (after PWR_HOLD latch): releases any deep-sleep hold and drives
 * IO17 K_LINE_TX HIGH (recessive). */
void      drv_kline_boot_idle(void);
/* Before sleep/power-off: IO17 HIGH, held through deep sleep, K_LINE_NS -> sleep. */
void      drv_kline_prepare_sleep(void);
/* Same as prepare_sleep, plus hold IO17 HIGH through deep sleep. */
void      drv_kline_hold_recessive_for_deep_sleep(void);
/* Release the deep-sleep hold after waking from light sleep. */
void      drv_kline_release_hold(void);
/* Periodic safety check (call every elapsed_ms): if IO17 stays LOW longer than
 * BOARD_KLINE_MAX_DOMINANT_MS, force it HIGH and restart the UART. */
void      drv_kline_dominant_watchdog(uint32_t elapsed_ms);

esp_err_t drv_kline_init(uint32_t baud_rate);
esp_err_t drv_kline_deinit(void);
bool      drv_kline_is_ready(void);

/* Bit-banged 5-baud init on TX pin (1 start, 8 data LSB-first, 1 stop, 200ms/bit).
 * Switches TX back to UART mode after stop bit. */
esp_err_t drv_kline_send_5baud(uint8_t address);

/* KWP2000 Fast Init wakeup: 25ms LOW + 25ms HIGH on TX pin, then restore UART. */
esp_err_t drv_kline_fast_init_pulse(void);

/* Send bytes with inter-byte delay P4 (ms) and discard single-wire echo if enabled.
 * Returns ESP_OK, or the echo error (ESP_ERR_TIMEOUT / ESP_ERR_INVALID_RESPONSE). */
esp_err_t drv_kline_write(const uint8_t *data, size_t len, uint32_t p4_interbyte_ms, bool discard_echo);
int       drv_kline_read(uint8_t *buf, size_t max_len, uint32_t timeout_ms);
esp_err_t drv_kline_flush_rx(void);

#endif /* OPENDIAG_DRV_KLINE_H */
