/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * OpenDIAG Firmware v0.5 — Native USB CDC Virtual Serial (IO19/IO20)
 * Authors: 郭知秋, Grok Bot
 *
 * Uses ESP32-S3 hardware USB Serial/JTAG CDC-ACM controller on IO19 (D-) / IO20 (D+).
 * Supports 4 switchable modes on the same virtual COM port:
 *  - ELM327 text mode (default; ATUSB BIN/GVRET/SLCAN/ELM switches modes)
 *  - Binary protocol mode (len+type+seq+payload+CRC16, same as BLE HS service)
 *  - SavvyCAN GVRET binary mode (auto-entered on 0xE7 0xE7 or ATUSB GVRET)
 *  - SLCAN / Lawicel ASCII mode (S0..S8, O, L, C, t/T/r/R, V, N, Z0/Z1; +++ exits)
 */

#ifndef OPENDIAG_USB_CDC_H
#define OPENDIAG_USB_CDC_H

#include <stdbool.h>
#include "esp_err.h"

typedef enum {
    USB_CDC_MODE_ELM327 = 0,
    USB_CDC_MODE_BINARY = 1,
    USB_CDC_MODE_GVRET  = 2,
    USB_CDC_MODE_SLCAN  = 3,
} usb_cdc_mode_t;

esp_err_t      usb_cdc_init(void);
bool           usb_cdc_is_connected(void);
usb_cdc_mode_t usb_cdc_get_mode(void);
void           usb_cdc_set_mode(usb_cdc_mode_t mode);

#endif /* OPENDIAG_USB_CDC_H */
