/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * OpenDIAG Firmware v0.5 — Vehicle Pack Storage (SPIFFS) & PSRAM Multi-Pack Manager
 * Authors: 郭知秋, Grok Bot
 */

#include "pack_manager.h"
#include "obd_service.h"
#include "protocols/proto_manager.h"
#include "esp_spiffs.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <ctype.h>
#include <dirent.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

static const char *TAG = "pack_mgr";

#define PACK_TMP_PATH "/storage/_tmp.odpb"

typedef struct {
    bool       used;
    char       name[PACK_MGR_MAX_NAME_LEN + 1U];
    od_pack_t *pack; /* Allocated in PSRAM, NEVER on stack */
} pack_slot_t;

static SemaphoreHandle_t s_lock;
static bool              s_mounted;
static pack_slot_t       s_slots[PACK_MGR_MAX_LOADED];

/* Active chunked upload state */
static bool     s_up_active;
static char     s_up_name[PACK_MGR_MAX_NAME_LEN + 1U];
static uint32_t s_up_total;
static uint32_t s_up_written;
static uint32_t s_up_expected_crc;
static FILE    *s_up_fp;

static bool valid_pack_name(const char *name)
{
    if (!name || !name[0]) return false;
    size_t len = strlen(name);
    if (len > PACK_MGR_MAX_NAME_LEN) return false;
    for (size_t i = 0; i < len; i++) {
        unsigned char c = (unsigned char)name[i];
        if (!isalnum(c) && c != '_' && c != '-') return false;
    }
    return true;
}

static void build_pack_path(const char *name, char *out, size_t max_out)
{
    snprintf(out, max_out, "%s/p_%s.odpb", PACK_MGR_MOUNT_POINT, name);
}

static od_pack_t *alloc_pack_psram(void)
{
    od_pack_t *p = heap_caps_calloc(1, sizeof(od_pack_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!p) {
        ESP_LOGE(TAG, "Failed to allocate od_pack_t (%u B) in PSRAM", (unsigned)sizeof(od_pack_t));
    }
    return p;
}

static uint8_t *read_file_psram(const char *path, size_t *out_len)
{
    *out_len = 0;
    struct stat st;
    if (stat(path, &st) != 0 || st.st_size <= 0 || (size_t)st.st_size > PACK_MGR_MAX_FILE_BYTES) {
        return NULL;
    }
    FILE *fp = fopen(path, "rb");
    if (!fp) return NULL;
    uint8_t *buf = heap_caps_malloc((size_t)st.st_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf) buf = malloc((size_t)st.st_size);
    if (!buf) {
        fclose(fp);
        return NULL;
    }
    size_t n = fread(buf, 1, (size_t)st.st_size, fp);
    fclose(fp);
    if (n != (size_t)st.st_size) {
        free(buf);
        return NULL;
    }
    *out_len = n;
    return buf;
}

esp_err_t pack_mgr_init(void)
{
    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
        if (!s_lock) return ESP_ERR_NO_MEM;
    }
    if (s_mounted) return ESP_OK;

    esp_vfs_spiffs_conf_t conf = {
        .base_path              = PACK_MGR_MOUNT_POINT,
        .partition_label        = "storage",
        .max_files              = 8,
        .format_if_mount_failed = true,
    };
    esp_err_t err = esp_vfs_spiffs_register(&conf);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SPIFFS mount failed: %s", esp_err_to_name(err));
        return err;
    }
    s_mounted = true;
    size_t total = 0, used = 0;
    if (esp_spiffs_info("storage", &total, &used) == ESP_OK) {
        ESP_LOGI(TAG, "SPIFFS /storage mounted: %u/%u KB used (od_pack_t=%u KB in PSRAM)",
                 (unsigned)(used / 1024U), (unsigned)(total / 1024U),
                 (unsigned)(sizeof(od_pack_t) / 1024U));
    }
    return ESP_OK;
}

bool pack_mgr_is_mounted(void) { return s_mounted; }

esp_err_t pack_mgr_fs_info(size_t *out_total, size_t *out_used)
{
    if (!s_mounted) return ESP_ERR_INVALID_STATE;
    return esp_spiffs_info("storage", out_total, out_used);
}

esp_err_t pack_mgr_upload_begin(const char *name, uint32_t total_size, uint32_t expected_crc32)
{
    if (!s_mounted || !s_lock) return ESP_ERR_INVALID_STATE;
    if (!valid_pack_name(name) || total_size == 0U || total_size > PACK_MGR_MAX_FILE_BYTES) {
        return ESP_ERR_INVALID_ARG;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_up_fp) { fclose(s_up_fp); s_up_fp = NULL; }
    remove(PACK_TMP_PATH);
    s_up_fp = fopen(PACK_TMP_PATH, "wb");
    if (!s_up_fp) {
        xSemaphoreGive(s_lock);
        return ESP_FAIL;
    }
    snprintf(s_up_name, sizeof(s_up_name), "%s", name);
    s_up_total        = total_size;
    s_up_written      = 0U;
    s_up_expected_crc = expected_crc32;
    s_up_active       = true;
    xSemaphoreGive(s_lock);
    ESP_LOGI(TAG, "Pack upload begin: %s (%lu bytes)", name, (unsigned long)total_size);
    return ESP_OK;
}

esp_err_t pack_mgr_upload_chunk(uint32_t offset, const uint8_t *data, size_t len)
{
    if (!s_mounted || !s_lock || !data || len == 0U) return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (!s_up_active || !s_up_fp || offset != s_up_written || offset + len > s_up_total) {
        xSemaphoreGive(s_lock);
        return ESP_ERR_INVALID_STATE;
    }
    size_t w = fwrite(data, 1, len, s_up_fp);
    if (w != len) {
        xSemaphoreGive(s_lock);
        return ESP_FAIL;
    }
    s_up_written += (uint32_t)w;
    xSemaphoreGive(s_lock);
    return ESP_OK;
}

esp_err_t pack_mgr_upload_finish(void)
{
    if (!s_mounted || !s_lock) return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (!s_up_active || !s_up_fp || s_up_written != s_up_total) {
        xSemaphoreGive(s_lock);
        return ESP_ERR_INVALID_STATE;
    }
    fflush(s_up_fp);
    fclose(s_up_fp);
    s_up_fp = NULL;
    s_up_active = false;

    /* Read back temp file into PSRAM, verify CRC-32 and validate .odpb format */
    size_t flen = 0;
    uint8_t *raw = read_file_psram(PACK_TMP_PATH, &flen);
    if (!raw || flen != s_up_total) {
        free(raw);
        remove(PACK_TMP_PATH);
        xSemaphoreGive(s_lock);
        return ESP_FAIL;
    }
    if (s_up_expected_crc != 0U) {
        uint32_t crc = od_crc32(raw, flen);
        if (crc != s_up_expected_crc) {
            ESP_LOGE(TAG, "Pack CRC32 mismatch: got 0x%08lx expected 0x%08lx",
                     (unsigned long)crc, (unsigned long)s_up_expected_crc);
            free(raw);
            remove(PACK_TMP_PATH);
            xSemaphoreGive(s_lock);
            return ESP_ERR_INVALID_CRC;
        }
    }

    od_pack_t *test_pack = alloc_pack_psram();
    if (!test_pack) {
        free(raw);
        remove(PACK_TMP_PATH);
        xSemaphoreGive(s_lock);
        return ESP_ERR_NO_MEM;
    }
    od_pack_error_t perr;
    od_err_t derr = od_pack_load(test_pack, raw, flen, &perr);
    free(raw);
    free(test_pack);
    if (derr != OD_OK) {
        ESP_LOGE(TAG, "Uploaded pack validation failed: err=%d line=%u", (int)derr, (unsigned)perr.line);
        remove(PACK_TMP_PATH);
        xSemaphoreGive(s_lock);
        return ESP_ERR_INVALID_ARG;
    }

    /* Atomic replace: unlink existing target, rename temp file */
    char dst[64];
    build_pack_path(s_up_name, dst, sizeof(dst));
    remove(dst);
    int rc = rename(PACK_TMP_PATH, dst);
    xSemaphoreGive(s_lock);
    if (rc != 0) {
        remove(PACK_TMP_PATH);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "Pack saved atomically: %s (%lu bytes)", dst, (unsigned long)s_up_total);
    return ESP_OK;
}

void pack_mgr_upload_abort(void)
{
    if (!s_lock) return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_up_fp) { fclose(s_up_fp); s_up_fp = NULL; }
    s_up_active = false;
    remove(PACK_TMP_PATH);
    xSemaphoreGive(s_lock);
}

static bool is_loaded_locked(const char *name)
{
    for (size_t i = 0; i < PACK_MGR_MAX_LOADED; i++) {
        if (s_slots[i].used && strcmp(s_slots[i].name, name) == 0) return true;
    }
    return false;
}

esp_err_t pack_mgr_list(pack_file_info_t *out_list, size_t max_items, size_t *out_count)
{
    if (!s_mounted || !s_lock || !out_list || !out_count) return ESP_ERR_INVALID_ARG;
    *out_count = 0U;
    DIR *dir = opendir(PACK_MGR_MOUNT_POINT);
    if (!dir) return ESP_FAIL;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    struct dirent *ent;
    size_t cnt = 0U;
    while ((ent = readdir(dir)) != NULL && cnt < max_items) {
        const char *fn = ent->d_name;
        if (strncmp(fn, "p_", 2) != 0) continue;
        size_t fl = strlen(fn);
        if (fl <= 7U || strcmp(fn + fl - 5U, ".odpb") != 0) continue;
        size_t nlen = fl - 7U;
        if (nlen > PACK_MGR_MAX_NAME_LEN) continue;

        char name[PACK_MGR_MAX_NAME_LEN + 1U];
        memcpy(name, fn + 2, nlen);
        name[nlen] = '\0';

        char full[64];
        build_pack_path(name, full, sizeof(full));
        struct stat st;
        uint32_t sz = (stat(full, &st) == 0) ? (uint32_t)st.st_size : 0U;

        snprintf(out_list[cnt].name, sizeof(out_list[cnt].name), "%s", name);
        out_list[cnt].size_bytes = sz;
        out_list[cnt].loaded     = is_loaded_locked(name);
        cnt++;
    }
    xSemaphoreGive(s_lock);
    closedir(dir);
    *out_count = cnt;
    return ESP_OK;
}

esp_err_t pack_mgr_delete(const char *name)
{
    if (!s_mounted || !valid_pack_name(name)) return ESP_ERR_INVALID_ARG;
    (void)pack_mgr_unload(name);
    char path[64];
    build_pack_path(name, path, sizeof(path));
    return (remove(path) == 0) ? ESP_OK : ESP_ERR_NOT_FOUND;
}

esp_err_t pack_mgr_load(const char *name)
{
    if (!s_mounted || !s_lock || !valid_pack_name(name)) return ESP_ERR_INVALID_ARG;
    char path[64];
    build_pack_path(name, path, sizeof(path));

    size_t flen = 0;
    uint8_t *raw = read_file_psram(path, &flen);
    if (!raw) return ESP_ERR_NOT_FOUND;

    od_pack_t *pack = alloc_pack_psram();
    if (!pack) { free(raw); return ESP_ERR_NO_MEM; }

    od_pack_error_t perr;
    od_err_t derr = od_pack_load(pack, raw, flen, &perr);
    free(raw);
    if (derr != OD_OK) {
        free(pack);
        return ESP_ERR_INVALID_ARG;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    int slot = -1;
    for (size_t i = 0; i < PACK_MGR_MAX_LOADED; i++) {
        if (s_slots[i].used && strcmp(s_slots[i].name, name) == 0) {
            slot = (int)i;
            break;
        }
    }
    if (slot < 0) {
        for (size_t i = 0; i < PACK_MGR_MAX_LOADED; i++) {
            if (!s_slots[i].used) { slot = (int)i; break; }
        }
    }
    if (slot < 0) {
        xSemaphoreGive(s_lock);
        free(pack);
        return ESP_ERR_NO_MEM;
    }
    if (s_slots[slot].used && s_slots[slot].pack) {
        free(s_slots[slot].pack);
    }
    s_slots[slot].used = true;
    snprintf(s_slots[slot].name, sizeof(s_slots[slot].name), "%s", name);
    s_slots[slot].pack = pack;
    xSemaphoreGive(s_lock);

    ESP_LOGI(TAG, "Loaded pack '%s' into PSRAM slot %d (signals=%u, dtcs=%u)",
             name, slot, (unsigned)pack->signal_count, (unsigned)pack->dtc_count);
    return ESP_OK;
}

esp_err_t pack_mgr_unload(const char *name)
{
    if (!s_lock || !name) return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (size_t i = 0; i < PACK_MGR_MAX_LOADED; i++) {
        if (s_slots[i].used && strcmp(s_slots[i].name, name) == 0) {
            free(s_slots[i].pack);
            s_slots[i].pack = NULL;
            s_slots[i].used = false;
            s_slots[i].name[0] = '\0';
            xSemaphoreGive(s_lock);
            return ESP_OK;
        }
    }
    xSemaphoreGive(s_lock);
    return ESP_ERR_NOT_FOUND;
}

void pack_mgr_unload_all(void)
{
    if (!s_lock) return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (size_t i = 0; i < PACK_MGR_MAX_LOADED; i++) {
        if (s_slots[i].used) {
            free(s_slots[i].pack);
            s_slots[i].pack = NULL;
            s_slots[i].used = false;
            s_slots[i].name[0] = '\0';
        }
    }
    xSemaphoreGive(s_lock);
}

size_t pack_mgr_loaded_count(void)
{
    if (!s_lock) return 0U;
    size_t n = 0U;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (size_t i = 0; i < PACK_MGR_MAX_LOADED; i++) {
        if (s_slots[i].used) n++;
    }
    xSemaphoreGive(s_lock);
    return n;
}

esp_err_t pack_mgr_auto_select_vin(const char *vin_opt, uint16_t year,
                                   char out_vin[18], size_t *out_loaded)
{
    if (!s_mounted || !out_loaded) return ESP_ERR_INVALID_STATE;
    *out_loaded = 0U;

    char vin[18] = {0};
    if (vin_opt && vin_opt[0]) {
        snprintf(vin, sizeof(vin), "%.17s", vin_opt);
    } else {
        od_err_t err = obd_mode09_read_vin(vin);
        if (err != OD_OK) return ESP_ERR_NOT_FOUND;
    }
    if (out_vin) memcpy(out_vin, vin, 18);

    pack_file_info_t files[16];
    size_t fcnt = 0U;
    if (pack_mgr_list(files, 16, &fcnt) != ESP_OK) return ESP_FAIL;

    od_pack_t *scratch = alloc_pack_psram();
    if (!scratch) return ESP_ERR_NO_MEM;

    size_t loaded = 0U;
    for (size_t i = 0; i < fcnt && loaded < PACK_MGR_MAX_LOADED; i++) {
        char path[64];
        build_pack_path(files[i].name, path, sizeof(path));
        size_t flen = 0;
        uint8_t *raw = read_file_psram(path, &flen);
        if (!raw) continue;
        od_pack_error_t perr;
        if (od_pack_load(scratch, raw, flen, &perr) == OD_OK) {
            if (od_pack_match_vin(scratch, vin, year) > 0) {
                if (pack_mgr_load(files[i].name) == ESP_OK) {
                    loaded++;
                }
            }
        }
        free(raw);
    }
    free(scratch);
    *out_loaded = loaded;
    ESP_LOGI(TAG, "VIN '%s' auto-select loaded %u pack(s)", vin, (unsigned)loaded);
    return ESP_OK;
}

od_err_t pack_mgr_query_signal(const char *key, od_lang_t lang,
                               od_value_t *out_val, char *out_name, size_t max_name)
{
    if (!key || !out_val || !s_lock) return OD_ERR_INVALID_ARG;

    od_request_t req;
    memset(&req, 0, sizeof(req));
    int found_slot = -1;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (size_t i = 0; i < PACK_MGR_MAX_LOADED; i++) {
        if (!s_slots[i].used || !s_slots[i].pack) continue;
        int sidx = od_pack_find_signal(s_slots[i].pack, key);
        if (sidx >= 0) {
            od_err_t berr = od_pack_build_request(s_slots[i].pack, sidx, &req);
            if (berr != OD_OK) { xSemaphoreGive(s_lock); return berr; }
            const od_pack_signal_t *sig = &s_slots[i].pack->signals[sidx];
            if (out_name && max_name > 0U) {
                const char *nm = (lang == OD_LANG_ZH && sig->name_zh[0]) ? sig->name_zh :
                                 (lang == OD_LANG_JA && sig->name_ja[0]) ? sig->name_ja :
                                 (sig->name_en[0] ? sig->name_en : sig->key);
                snprintf(out_name, max_name, "%s", nm);
            }
            found_slot = (int)i;
            break;
        }
    }
    xSemaphoreGive(s_lock);
    if (found_slot < 0) return OD_ERR_NOT_FOUND;

    uint8_t resp[256];
    size_t rlen = 0U;
    od_err_t err;
    if (req.has_can_id && req.has_resp_can_id &&
        (req.bus == OD_BUS_CAN11 || req.bus == OD_BUS_CAN29)) {
        err = proto_manager_uds_exchange(req.can_id, req.resp_can_id, req.extd_id,
                                         req.pdu, req.pdu_len, resp, sizeof(resp), &rlen, 1500);
    } else {
        err = proto_manager_exchange(req.pdu, req.pdu_len, resp, sizeof(resp), &rlen, 1000);
    }
    if (err != OD_OK) return err;

    return pack_mgr_decode_raw(key, resp, rlen, lang, out_val);
}

od_err_t pack_mgr_decode_raw(const char *key, const uint8_t *pdu, size_t pdu_len,
                             od_lang_t lang, od_value_t *out_val)
{
    if (!key || !pdu || !out_val || !s_lock) return OD_ERR_INVALID_ARG;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (size_t i = 0; i < PACK_MGR_MAX_LOADED; i++) {
        if (!s_slots[i].used || !s_slots[i].pack) continue;
        int sidx = od_pack_find_signal(s_slots[i].pack, key);
        if (sidx >= 0) {
            uint8_t nrc = 0;
            od_err_t err = od_pack_decode(s_slots[i].pack, sidx, pdu, pdu_len, lang, out_val, &nrc);
            xSemaphoreGive(s_lock);
            return err;
        }
    }
    xSemaphoreGive(s_lock);
    return OD_ERR_NOT_FOUND;
}

od_err_t pack_mgr_lookup_dtc(const char *dtc_code, od_lang_t lang,
                             char *out_text, size_t max_text)
{
    if (!dtc_code || !out_text || max_text == 0U || !s_lock) return OD_ERR_INVALID_ARG;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (size_t i = 0; i < PACK_MGR_MAX_LOADED; i++) {
        if (!s_slots[i].used || !s_slots[i].pack) continue;
        const char *txt = NULL;
        uint8_t src = 0U;
        if (od_dtc_lookup(s_slots[i].pack, dtc_code, lang, &txt, &src) == OD_OK && txt) {
            snprintf(out_text, max_text, "%s", txt);
            xSemaphoreGive(s_lock);
            return OD_OK;
        }
    }
    xSemaphoreGive(s_lock);
    return OD_ERR_NOT_FOUND;
}
