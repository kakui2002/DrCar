/*
 * OpenDIAG Firmware v0.1 — Dual-Partition A/B OTA & Rollback Manager
 * Authors: 郭知秋, Grok Bot
 * License: GPL-3.0-or-later
 */

#ifndef OPENDIAG_OTA_MANAGER_H
#define OPENDIAG_OTA_MANAGER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

typedef struct {
    bool     in_progress;
    uint32_t expected_size;
    uint32_t bytes_written;
} ota_mgr_status_t;

/* Call during boot after self-test passes to cancel rollback on pending-verify image */
esp_err_t ota_mgr_confirm_boot_valid(void);

esp_err_t ota_mgr_begin(uint32_t expected_size);
esp_err_t ota_mgr_write_chunk(uint32_t offset, const uint8_t *data, size_t len);
esp_err_t ota_mgr_finish_and_verify(const uint8_t *sig_der, size_t sig_len);
esp_err_t ota_mgr_abort(void);
void      ota_mgr_get_status(ota_mgr_status_t *out);

#endif /* OPENDIAG_OTA_MANAGER_H */
