/*
 * OpenDIAG Firmware v0.1 — Challenge-Response Authorization Implementation
 * Authors: 郭知秋, Grok Bot
 * License: GPL-3.0-or-later
 */

#include "auth_challenge.h"
#include "drivers/drv_atecc608b.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "mbedtls/sha256.h"
#include <string.h>

static const char *TAG = "auth_chal";

static uint8_t  s_challenge[AUTH_CHALLENGE_LEN];
static int64_t  s_challenge_ts_ms = 0;
static bool     s_challenge_active = false;

static int64_t now_ms(void)
{
    return esp_timer_get_time() / 1000LL;
}

esp_err_t auth_challenge_generate(uint8_t out_challenge[AUTH_CHALLENGE_LEN])
{
    if (!out_challenge) return ESP_ERR_INVALID_ARG;
    esp_fill_random(s_challenge, AUTH_CHALLENGE_LEN);
    s_challenge_ts_ms = now_ms();
    s_challenge_active = true;
    memcpy(out_challenge, s_challenge, AUTH_CHALLENGE_LEN);
    return ESP_OK;
}

esp_err_t auth_challenge_verify_and_consume(const uint8_t *response, size_t response_len, bool *out_valid)
{
    if (!response || !out_valid) return ESP_ERR_INVALID_ARG;
    *out_valid = false;

    if (!s_challenge_active) {
        ESP_LOGW(TAG, "No active challenge");
        return ESP_ERR_INVALID_STATE;
    }

    int64_t age = now_ms() - s_challenge_ts_ms;
    s_challenge_active = false; /* Single-use */
    if (age < 0 || age > AUTH_CHALLENGE_TTL_MS) {
        ESP_LOGW(TAG, "Challenge expired (%lld ms)", (long long)age);
        return ESP_ERR_TIMEOUT;
    }

    /* Try hardware ATECC608B first */
    bool hw_valid = false;
    esp_err_t err = drv_atecc608b_verify_challenge(s_challenge, response, response_len, &hw_valid);
    if (err == ESP_OK) {
        *out_valid = hw_valid;
        return ESP_OK;
    }

    /* v0.1 software stub when ATECC608B hardware is absent:
     * Expected 32-byte response = SHA-256(challenge[32] || "OPENDIAG-DEV-STUB") */
    if (err == ESP_ERR_NOT_SUPPORTED) {
        if (response_len != 32) {
            *out_valid = false;
            return ESP_OK;
        }
        static const char stub_tag[] = "OPENDIAG-DEV-STUB";
        uint8_t expected[32];
        mbedtls_sha256_context ctx;
        mbedtls_sha256_init(&ctx);
        mbedtls_sha256_starts(&ctx, 0);
        mbedtls_sha256_update(&ctx, s_challenge, AUTH_CHALLENGE_LEN);
        mbedtls_sha256_update(&ctx, (const unsigned char *)stub_tag, sizeof(stub_tag) - 1);
        mbedtls_sha256_finish(&ctx, expected);
        mbedtls_sha256_free(&ctx);

        uint8_t diff = 0;
        for (size_t i = 0; i < 32; i++) {
            diff |= (uint8_t)(expected[i] ^ response[i]);
        }
        *out_valid = (diff == 0);
        ESP_LOGW(TAG, "ATECC608B absent; used v0.1 software stub verify -> %s",
                 *out_valid ? "VALID" : "INVALID");
        return ESP_OK;
    }

    return err;
}

/* --- Temporary write/actuation permission session (DISABLED by default) --- */
static bool    s_write_granted   = false;
static int64_t s_write_expire_ms = 0;

esp_err_t auth_write_authenticate(const uint8_t *response, size_t response_len,
                                  uint32_t ttl_ms, bool *out_granted)
{
    if (!out_granted) return ESP_ERR_INVALID_ARG;
    *out_granted = false;
    bool valid = false;
    esp_err_t err = auth_challenge_verify_and_consume(response, response_len, &valid);
    if (err != ESP_OK || !valid) {
        s_write_granted = false;
        s_write_expire_ms = 0;
        return err;
    }
    if (ttl_ms == 0U || ttl_ms > 1800000U) ttl_ms = AUTH_WRITE_DEFAULT_TTL_MS;
    s_write_granted = true;
    s_write_expire_ms = now_ms() + (int64_t)ttl_ms;
    *out_granted = true;
    ESP_LOGW(TAG, "UDS write/actuation permission GRANTED for %lu ms", (unsigned long)ttl_ms);
    return ESP_OK;
}

bool auth_write_is_granted(void)
{
    if (!s_write_granted) return false;
    if (now_ms() >= s_write_expire_ms) {
        s_write_granted = false;
        s_write_expire_ms = 0;
        ESP_LOGI(TAG, "UDS write/actuation permission expired");
        return false;
    }
    return true;
}

uint32_t auth_write_remaining_ms(void)
{
    if (!auth_write_is_granted()) return 0U;
    int64_t rem = s_write_expire_ms - now_ms();
    return (rem > 0) ? (uint32_t)rem : 0U;
}

void auth_write_revoke(void)
{
    if (s_write_granted) {
        ESP_LOGI(TAG, "UDS write/actuation permission REVOKED");
    }
    s_write_granted = false;
    s_write_expire_ms = 0;
}
