/*
 * OpenDIAG Firmware v0.1 — App-Level ECDSA (P-256) OTA Signature Verification
 * Authors: 郭知秋, Grok Bot
 * License: GPL-3.0-or-later
 *
 * Verifies an ASN.1 DER ECDSA P-256 signature over SHA-256 of the firmware image
 * stored in an OTA flash partition using the embedded public key (ota_pubkey.h).
 * Note: For production hardening, ESP-IDF Secure Boot V2 (RSA-3072 / ECDSA-P256
 * hardware eFuse verification) can be enabled alongside this app-level check.
 */

#ifndef OPENDIAG_OTA_VERIFY_H
#define OPENDIAG_OTA_VERIFY_H

#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "esp_partition.h"

esp_err_t ota_verify_partition_ecdsa(const esp_partition_t *part,
                                     size_t image_size,
                                     const uint8_t *sig_der,
                                     size_t sig_len);

#endif /* OPENDIAG_OTA_VERIFY_H */
