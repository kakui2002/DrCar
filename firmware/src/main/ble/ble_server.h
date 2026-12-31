/*
 * OpenDIAG Firmware v0.5 — NimBLE GATT Server (ELM327 + High-Speed + OTA)
 * Authors: 郭知秋, Grok Bot
 * License: GPL-3.0-or-later
 */

#ifndef OPENDIAG_BLE_SERVER_H
#define OPENDIAG_BLE_SERVER_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

esp_err_t ble_server_init(void);
uint32_t  ble_server_get_passkey(void);
bool      ble_server_is_connected(void);
void      ble_server_stop(void);
void      ble_server_resume(void);

#endif /* OPENDIAG_BLE_SERVER_H */
