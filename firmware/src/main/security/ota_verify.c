/*
 * OpenDIAG Firmware v0.1 — App-Level ECDSA (P-256) OTA Verification Implementation
 * Authors: 郭知秋, Grok Bot
 * License: GPL-3.0-or-later
 */

#include "ota_verify.h"
#include "ota_pubkey.h"
#include "esp_log.h"
#include "mbedtls/pk.h"
#include "mbedtls/sha256.h"
#include <stdlib.h>
#include <string.h>

static const char *TAG = "ota_verify";

#define OTA_HASH_CHUNK_SIZE 4096U

esp_err_t ota_verify_partition_ecdsa(const esp_partition_t *part,
                                     size_t image_size,
                                     const uint8_t *sig_der,
                                     size_t sig_len)
{
    if (!part || image_size == 0 || image_size > part->size || !sig_der || sig_len == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t *buf = malloc(OTA_HASH_CHUNK_SIZE);
    if (!buf) {
        return ESP_ERR_NO_MEM;
    }

    uint8_t hash[32];
    mbedtls_sha256_context sha;
    mbedtls_sha256_init(&sha);
    int mret = mbedtls_sha256_starts(&sha, 0);
    if (mret != 0) {
        free(buf);
        mbedtls_sha256_free(&sha);
        return ESP_FAIL;
    }

    size_t offset = 0;
    while (offset < image_size) {
        size_t chunk = image_size - offset;
        if (chunk > OTA_HASH_CHUNK_SIZE) chunk = OTA_HASH_CHUNK_SIZE;
        esp_err_t err = esp_partition_read(part, offset, buf, chunk);
        if (err != ESP_OK) {
            free(buf);
            mbedtls_sha256_free(&sha);
            return err;
        }
        mbedtls_sha256_update(&sha, buf, chunk);
        offset += chunk;
    }
    mbedtls_sha256_finish(&sha, hash);
    mbedtls_sha256_free(&sha);
    free(buf);

    mbedtls_pk_context pk;
    mbedtls_pk_init(&pk);
    mret = mbedtls_pk_parse_public_key(&pk,
                                       (const unsigned char *)OPENDIAG_OTA_PUBKEY_PEM,
                                       strlen(OPENDIAG_OTA_PUBKEY_PEM) + 1);
    if (mret != 0) {
        ESP_LOGE(TAG, "Failed to parse embedded OTA public key: -0x%04X", (unsigned)(-mret));
        mbedtls_pk_free(&pk);
        return ESP_ERR_INVALID_STATE;
    }

    mret = mbedtls_pk_verify(&pk, MBEDTLS_MD_SHA256, hash, sizeof(hash), sig_der, sig_len);
    mbedtls_pk_free(&pk);

    if (mret != 0) {
        ESP_LOGE(TAG, "OTA ECDSA signature verification FAILED: -0x%04X", (unsigned)(-mret));
        return ESP_ERR_INVALID_CRC;
    }

    ESP_LOGI(TAG, "OTA ECDSA P-256 signature verified OK (%u bytes)", (unsigned)image_size);
    return ESP_OK;
}
