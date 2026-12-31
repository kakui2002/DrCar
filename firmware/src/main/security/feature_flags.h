/*
 * OpenDIAG Firmware v0.1 — NVS Feature Flag Unlock Manager
 * Authors: 郭知秋, Grok Bot
 * License: GPL-3.0-or-later
 */

#ifndef OPENDIAG_FEATURE_FLAGS_H
#define OPENDIAG_FEATURE_FLAGS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#define FEAT_FLAG_OBD_BASIC         (1ULL << 0) /* Always enabled */
#define FEAT_FLAG_UDS_ADVANCED      (1ULL << 1)
#define FEAT_FLAG_HIGHSPEED_STREAM  (1ULL << 2)
#define FEAT_FLAG_VARIO_VOLTAGE     (1ULL << 3)
#define FEAT_FLAG_CC1101_RF         (1ULL << 4)

esp_err_t feature_flags_init(void);
uint64_t  feature_flags_get(void);
bool      feature_flags_is_enabled(uint64_t flag);

/* Unlock feature bitmask after verifying challenge-response */
esp_err_t feature_flags_unlock(uint64_t mask, const uint8_t *auth_resp, size_t auth_len);

#endif /* OPENDIAG_FEATURE_FLAGS_H */
