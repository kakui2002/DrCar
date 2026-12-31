/*
 * OpenDIAG Firmware v0.5 — Challenge-Response Authorization & Write-Session Gating
 * Authors: 郭知秋, Grok Bot
 * License: GPL-3.0-or-later
 *
 * Sensitive operations (Mode 04 Clear DTC, UDS 0x14, Feature Unlock, and UDS write/actuation
 * services 0x11/0x2E/0x2F/0x31/0x34-0x37) require ATECC608B challenge-response verification.
 * Write/actuation services are DISABLED by default and expire on disconnect or timeout.
 */

#ifndef OPENDIAG_AUTH_CHALLENGE_H
#define OPENDIAG_AUTH_CHALLENGE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#define AUTH_CHALLENGE_LEN          32U
#define AUTH_CHALLENGE_TTL_MS       30000U
#define AUTH_WRITE_DEFAULT_TTL_MS   300000U /* 5 minutes */

esp_err_t auth_challenge_generate(uint8_t out_challenge[AUTH_CHALLENGE_LEN]);
esp_err_t auth_challenge_verify_and_consume(const uint8_t *response, size_t response_len, bool *out_valid);

/* Temporary write/actuation permission session (default DISABLED) */
esp_err_t auth_write_authenticate(const uint8_t *response, size_t response_len,
                                  uint32_t ttl_ms, bool *out_granted);
bool      auth_write_is_granted(void);
uint32_t  auth_write_remaining_ms(void);
void      auth_write_revoke(void);

#endif /* OPENDIAG_AUTH_CHALLENGE_H */
