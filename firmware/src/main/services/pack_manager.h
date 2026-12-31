/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * OpenDIAG Firmware v0.5 — Vehicle Pack Storage (SPIFFS) & PSRAM Multi-Pack Manager
 * Authors: 郭知秋, Grok Bot
 *
 * Stores compiled .odpb packs on the /storage SPIFFS partition (~2.9 MB).
 * Loads up to PACK_MGR_MAX_LOADED packs simultaneously into PSRAM (never on stack),
 * allowing one pack per ECU (Engine, Transmission, Body, ABS, etc.).
 */

#ifndef OPENDIAG_PACK_MANAGER_H
#define OPENDIAG_PACK_MANAGER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "od_decode.h"

#define PACK_MGR_MOUNT_POINT    "/storage"
#define PACK_MGR_MAX_LOADED     8U
#define PACK_MGR_MAX_NAME_LEN   20U
#define PACK_MGR_MAX_FILE_BYTES (256U * 1024U)

typedef struct {
    char     name[PACK_MGR_MAX_NAME_LEN + 1U];
    uint32_t size_bytes;
    bool     loaded;
} pack_file_info_t;

esp_err_t pack_mgr_init(void);
bool      pack_mgr_is_mounted(void);
esp_err_t pack_mgr_fs_info(size_t *out_total, size_t *out_used);

/* Chunked upload with CRC-32 verification and atomic replace */
esp_err_t pack_mgr_upload_begin(const char *name, uint32_t total_size, uint32_t expected_crc32);
esp_err_t pack_mgr_upload_chunk(uint32_t offset, const uint8_t *data, size_t len);
esp_err_t pack_mgr_upload_finish(void);
void      pack_mgr_upload_abort(void);

/* Storage & PSRAM slot management */
esp_err_t pack_mgr_list(pack_file_info_t *out_list, size_t max_items, size_t *out_count);
esp_err_t pack_mgr_delete(const char *name);
esp_err_t pack_mgr_load(const char *name);
esp_err_t pack_mgr_unload(const char *name);
void      pack_mgr_unload_all(void);
size_t    pack_mgr_loaded_count(void);

/* Auto-select & load matching packs by VIN (if vin_opt is NULL, reads Mode 09 PID 02) */
esp_err_t pack_mgr_auto_select_vin(const char *vin_opt, uint16_t year,
                                   char out_vin[18], size_t *out_loaded);

/* Query ECU for signal by key across all loaded packs & decode using od_decode */
od_err_t  pack_mgr_query_signal(const char *key, od_lang_t lang,
                                od_value_t *out_val, char *out_name, size_t max_name);

/* Decode a raw response PDU for a signal key across loaded packs */
od_err_t  pack_mgr_decode_raw(const char *key, const uint8_t *pdu, size_t pdu_len,
                              od_lang_t lang, od_value_t *out_val);

/* Lookup manufacturer DTC description across all loaded packs */
od_err_t  pack_mgr_lookup_dtc(const char *dtc_code, od_lang_t lang,
                              char *out_text, size_t max_text);

#endif /* OPENDIAG_PACK_MANAGER_H */
