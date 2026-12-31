/*
 * OpenDIAG Firmware v0.1 — NVS Feature Flag Unlock Implementation
 * Authors: 郭知秋, Grok Bot
 * License: GPL-3.0-or-later
 */

#include "feature_flags.h"
#include "auth_challenge.h"
#include "nvs.h"
#include "esp_log.h"

static const char *TAG = "feat_flags";
static uint64_t s_flags = FEAT_FLAG_OBD_BASIC;

esp_err_t feature_flags_init(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open("opendiag", NVS_READONLY, &h);
    if (err == ESP_OK) {
        uint64_t val = FEAT_FLAG_OBD_BASIC;
        if (nvs_get_u64(h, "feat_mask", &val) == ESP_OK) {
            s_flags = val | FEAT_FLAG_OBD_BASIC;
        }
        nvs_close(h);
    }
    ESP_LOGI(TAG, "Loaded feature flags: 0x%016llX", (unsigned long long)s_flags);
    return ESP_OK;
}

uint64_t feature_flags_get(void)
{
    return s_flags;
}

bool feature_flags_is_enabled(uint64_t flag)
{
    return (s_flags & flag) == flag;
}

esp_err_t feature_flags_unlock(uint64_t mask, const uint8_t *auth_resp, size_t auth_len)
{
    bool valid = false;
    esp_err_t err = auth_challenge_verify_and_consume(auth_resp, auth_len, &valid);
    if (err != ESP_OK || !valid) {
        ESP_LOGW(TAG, "Feature unlock denied (auth failed)");
        return ESP_ERR_INVALID_STATE;
    }

    s_flags |= mask | FEAT_FLAG_OBD_BASIC;
    nvs_handle_t h;
    err = nvs_open("opendiag", NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_u64(h, "feat_mask", s_flags);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);

    ESP_LOGI(TAG, "Feature flags updated: 0x%016llX", (unsigned long long)s_flags);
    return err;
}
