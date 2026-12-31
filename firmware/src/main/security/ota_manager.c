/*
 * OpenDIAG Firmware v0.1 — Dual-Partition A/B OTA & Rollback Implementation
 * Authors: 郭知秋, Grok Bot
 * License: GPL-3.0-or-later
 */

#include "ota_manager.h"
#include "ota_verify.h"
#include "esp_ota_ops.h"
#include "esp_log.h"
#include <string.h>

static const char *TAG = "ota_mgr";

static esp_ota_handle_t        s_handle = 0;
static const esp_partition_t  *s_part = NULL;
static bool                    s_in_progress = false;
static uint32_t                s_expected_size = 0;
static uint32_t                s_written = 0;

esp_err_t ota_mgr_confirm_boot_valid(void)
{
    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_ota_img_states_t ota_state = ESP_OTA_IMG_UNDEFINED;
    if (esp_ota_get_state_partition(running, &ota_state) == ESP_OK) {
        if (ota_state == ESP_OTA_IMG_PENDING_VERIFY) {
            ESP_LOGI(TAG, "Self-test OK on partition %s; cancelling rollback", running->label);
            return esp_ota_mark_app_valid_cancel_rollback();
        }
    }
    return ESP_OK;
}

esp_err_t ota_mgr_begin(uint32_t expected_size)
{
    if (s_in_progress) {
        ota_mgr_abort();
    }
    s_part = esp_ota_get_next_update_partition(NULL);
    if (!s_part) {
        ESP_LOGE(TAG, "No target OTA partition found");
        return ESP_ERR_NOT_FOUND;
    }
    if (expected_size == 0 || expected_size > s_part->size) {
        ESP_LOGE(TAG, "Invalid OTA size %lu (max %lu)", (unsigned long)expected_size, (unsigned long)s_part->size);
        return ESP_ERR_INVALID_SIZE;
    }

    esp_err_t err = esp_ota_begin(s_part, expected_size, &s_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_begin failed: %s", esp_err_to_name(err));
        return err;
    }

    s_in_progress = true;
    s_expected_size = expected_size;
    s_written = 0;
    ESP_LOGI(TAG, "OTA started on partition %s (%lu bytes)", s_part->label, (unsigned long)expected_size);
    return ESP_OK;
}

esp_err_t ota_mgr_write_chunk(uint32_t offset, const uint8_t *data, size_t len)
{
    if (!s_in_progress || !data || len == 0) {
        return ESP_ERR_INVALID_STATE;
    }
    if (offset != s_written || (s_written + len) > s_expected_size) {
        ESP_LOGE(TAG, "Chunk offset mismatch: got %lu, expected %lu",
                 (unsigned long)offset, (unsigned long)s_written);
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = esp_ota_write(s_handle, data, len);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_write failed: %s", esp_err_to_name(err));
        ota_mgr_abort();
        return err;
    }
    s_written += (uint32_t)len;
    return ESP_OK;
}

esp_err_t ota_mgr_finish_and_verify(const uint8_t *sig_der, size_t sig_len)
{
    if (!s_in_progress) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_written != s_expected_size) {
        ESP_LOGE(TAG, "Incomplete OTA: %lu / %lu bytes",
                 (unsigned long)s_written, (unsigned long)s_expected_size);
        ota_mgr_abort();
        return ESP_ERR_INVALID_SIZE;
    }

    esp_err_t err = esp_ota_end(s_handle);
    s_handle = 0;
    s_in_progress = false;
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_end failed (image validation error): %s", esp_err_to_name(err));
        return err;
    }

    /* Verify app-level ECDSA P-256 signature over the written partition before switching boot slot */
    err = ota_verify_partition_ecdsa(s_part, s_expected_size, sig_der, sig_len);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ECDSA signature check failed; refusing to activate OTA partition");
        return err;
    }

    err = esp_ota_set_boot_partition(s_part);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_set_boot_partition failed: %s", esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "OTA verified & boot partition set to %s; reboot to apply", s_part->label);
    return ESP_OK;
}

esp_err_t ota_mgr_abort(void)
{
    if (s_in_progress) {
        esp_ota_abort(s_handle);
        s_handle = 0;
        s_in_progress = false;
        s_expected_size = 0;
        s_written = 0;
        ESP_LOGW(TAG, "OTA aborted");
    }
    return ESP_OK;
}

void ota_mgr_get_status(ota_mgr_status_t *out)
{
    if (!out) return;
    out->in_progress   = s_in_progress;
    out->expected_size = s_expected_size;
    out->bytes_written = s_written;
}
