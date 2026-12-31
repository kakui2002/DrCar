/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Written by 郭知秋, Grok Bot (thin wrapper over libopendiag + proto_manager)
 */

#include "uds_service.h"
#include "protocols/proto_manager.h"
#include "security/auth_challenge.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <string.h>

static const char *TAG = "uds_svc";

#define UDS_MAX_ALGOS       4U
#define UDS_KEEPALIVE_MS    2000U

typedef struct {
    char               name[24];
    od_uds_key_algo_fn fn;
    void              *user_ctx;
    bool               used;
} uds_algo_slot_t;

static uds_ecu_addr_t    s_ecu = { .tx_id = 0x7E0, .rx_id = 0x7E8, .extd = false };
static uint8_t           s_session = OD_UDS_SESSION_DEFAULT;
static volatile bool     s_keepalive_enabled = false;
static TaskHandle_t      s_keepalive_task = NULL;
static SemaphoreHandle_t s_uds_lock = NULL;
static uds_algo_slot_t   s_algos[UDS_MAX_ALGOS];

static void uds_lock(void)
{
    if (s_uds_lock) xSemaphoreTake(s_uds_lock, portMAX_DELAY);
}

static void uds_unlock(void)
{
    if (s_uds_lock) xSemaphoreGive(s_uds_lock);
}

static void uds_keepalive_task_fn(void *arg)
{
    (void)arg;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(UDS_KEEPALIVE_MS));
        if (!s_keepalive_enabled || s_session == OD_UDS_SESSION_DEFAULT) {
            continue;
        }
        if (s_uds_lock && xSemaphoreTake(s_uds_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
            if (s_keepalive_enabled && s_session != OD_UDS_SESSION_DEFAULT) {
                uint8_t req[2];
                od_uds_encode_tester_present(true, req);
                uint8_t dummy[8];
                size_t dlen = 0;
                /* Suppress positive response: short timeout, ignore NO_DATA/TIMEOUT */
                (void)proto_manager_uds_exchange(s_ecu.tx_id, s_ecu.rx_id, s_ecu.extd,
                                                 req, sizeof(req), dummy, sizeof(dummy), &dlen, 50);
            }
            xSemaphoreGive(s_uds_lock);
        }
    }
}

void uds_service_init(void)
{
    if (!s_uds_lock) {
        s_uds_lock = xSemaphoreCreateMutex();
    }
    /* Register ONLY the clearly-labeled example XOR stub; no real OEM algorithms shipped. */
    uds_register_key_algo("example_xor", od_uds_key_algo_example_xor, NULL);
    if (!s_keepalive_task) {
        xTaskCreate(uds_keepalive_task_fn, "uds_tp", 2560, NULL, 3, &s_keepalive_task);
    }
}

void uds_stop_keepalive(void)
{
    s_keepalive_enabled = false;
    s_session = OD_UDS_SESSION_DEFAULT;
}

void uds_on_disconnect(void)
{
    uds_stop_keepalive();
    auth_write_revoke();
}

void uds_set_ecu_addr(const uds_ecu_addr_t *addr)
{
    if (!addr) return;
    uds_lock();
    s_ecu = *addr;
    uds_unlock();
}

void uds_get_ecu_addr(uds_ecu_addr_t *out_addr)
{
    if (!out_addr) return;
    uds_lock();
    *out_addr = s_ecu;
    uds_unlock();
}

uint8_t uds_get_active_session(void)
{
    return s_session;
}

bool uds_is_keepalive_running(void)
{
    return s_keepalive_enabled && (s_session != OD_UDS_SESSION_DEFAULT);
}

od_err_t uds_read_did(uint16_t did, uint8_t *out_data, size_t max_len, size_t *out_len)
{
    if (!out_data || !out_len) return OD_ERR_INVALID_ARG;
    *out_len = 0;

    uint8_t req[3];
    od_uds_encode_read_did(did, req);
    uint8_t resp[256];
    size_t rlen = 0;
    uds_lock();
    od_err_t err = proto_manager_uds_exchange(s_ecu.tx_id, s_ecu.rx_id, s_ecu.extd,
                                              req, sizeof(req), resp, sizeof(resp), &rlen, 1500);
    uds_unlock();
    if (err != OD_OK) return err;

    const uint8_t *payload = NULL;
    size_t plen = 0;
    err = od_uds_decode_read_did(did, resp, rlen, &payload, &plen, NULL);
    if (err != OD_OK) return err;

    if (plen > max_len) plen = max_len;
    memcpy(out_data, payload, plen);
    *out_len = plen;
    return OD_OK;
}

od_err_t uds_read_dtc(uint8_t subfunc, uint8_t status_mask, uint8_t *out_data, size_t max_len, size_t *out_len)
{
    if (!out_data || !out_len) return OD_ERR_INVALID_ARG;
    *out_len = 0;

    uint8_t req[3];
    od_uds_encode_read_dtc(subfunc, status_mask, req);
    uint8_t resp[256];
    size_t rlen = 0;
    uds_lock();
    od_err_t err = proto_manager_uds_exchange(s_ecu.tx_id, s_ecu.rx_id, s_ecu.extd,
                                              req, sizeof(req), resp, sizeof(resp), &rlen, 1500);
    uds_unlock();
    if (err != OD_OK) return err;

    const uint8_t *payload = NULL;
    size_t plen = 0;
    err = od_uds_decode_read_dtc(subfunc, resp, rlen, &payload, &plen, NULL);
    if (err != OD_OK) return err;

    if (plen > max_len) plen = max_len;
    memcpy(out_data, payload, plen);
    *out_len = plen;
    return OD_OK;
}

od_err_t uds_clear_dtc(uint32_t group_of_dtc, bool app_confirmed)
{
    if (!app_confirmed) return OD_ERR_UNAUTHORIZED;

    uint8_t req[4];
    od_uds_encode_clear_dtc(group_of_dtc, req);
    uint8_t resp[16];
    size_t rlen = 0;
    uds_lock();
    od_err_t err = proto_manager_uds_exchange(s_ecu.tx_id, s_ecu.rx_id, s_ecu.extd,
                                              req, sizeof(req), resp, sizeof(resp), &rlen, 2000);
    uds_unlock();
    if (err != OD_OK) return err;

    return od_uds_decode_clear_dtc(resp, rlen, NULL);
}

od_err_t uds_session_control(uint8_t session, uint16_t *out_p2_ms, uint16_t *out_p2star_ms, uint8_t *out_nrc)
{
    uint8_t req[2];
    od_uds_encode_session_ctrl(session, req);
    uint8_t resp[16];
    size_t rlen = 0;
    uds_lock();
    od_err_t err = proto_manager_uds_exchange(s_ecu.tx_id, s_ecu.rx_id, s_ecu.extd,
                                              req, sizeof(req), resp, sizeof(resp), &rlen, 1500);
    if (err == OD_OK) {
        err = od_uds_decode_session_ctrl(session, resp, rlen, out_p2_ms, out_p2star_ms, out_nrc);
        if (err == OD_OK) {
            s_session = session;
            s_keepalive_enabled = (session != OD_UDS_SESSION_DEFAULT);
            ESP_LOGI(TAG, "UDS session -> 0x%02x (keep-alive=%s)",
                     (unsigned)session, s_keepalive_enabled ? "ON" : "OFF");
        }
    }
    uds_unlock();
    return err;
}

od_err_t uds_tester_present(bool suppress_pos_resp, uint8_t *out_nrc)
{
    uint8_t req[2];
    od_uds_encode_tester_present(suppress_pos_resp, req);
    uint8_t resp[16];
    size_t rlen = 0;
    uds_lock();
    od_err_t err = proto_manager_uds_exchange(s_ecu.tx_id, s_ecu.rx_id, s_ecu.extd,
                                              req, sizeof(req), resp, sizeof(resp), &rlen,
                                              suppress_pos_resp ? 100 : 1000);
    uds_unlock();
    if (suppress_pos_resp && (err == OD_ERR_TIMEOUT || err == OD_ERR_NO_DATA)) {
        return OD_OK;
    }
    if (err != OD_OK) return err;
    return od_uds_decode_tester_present(resp, rlen, out_nrc);
}

od_err_t uds_register_key_algo(const char *name, od_uds_key_algo_fn fn, void *user_ctx)
{
    if (!name || !name[0] || !fn) return OD_ERR_INVALID_ARG;
    for (size_t i = 0; i < UDS_MAX_ALGOS; i++) {
        if (s_algos[i].used && strcmp(s_algos[i].name, name) == 0) {
            s_algos[i].fn = fn;
            s_algos[i].user_ctx = user_ctx;
            return OD_OK;
        }
    }
    for (size_t i = 0; i < UDS_MAX_ALGOS; i++) {
        if (!s_algos[i].used) {
            snprintf(s_algos[i].name, sizeof(s_algos[i].name), "%s", name);
            s_algos[i].fn = fn;
            s_algos[i].user_ctx = user_ctx;
            s_algos[i].used = true;
            return OD_OK;
        }
    }
    return OD_ERR_OVERFLOW;
}

od_err_t uds_security_access_request_seed(uint8_t level, const uint8_t *data_rec, size_t data_len,
                                          uint8_t *out_seed, size_t max_seed, size_t *out_seed_len,
                                          uint8_t *out_nrc)
{
    if (!out_seed || !out_seed_len) return OD_ERR_INVALID_ARG;
    *out_seed_len = 0;
    uint8_t req[34];
    size_t req_len = od_uds_encode_sec_req_seed(level, data_rec, data_len, req, sizeof(req));
    if (req_len == 0) return OD_ERR_INVALID_ARG;

    uint8_t resp[64];
    size_t rlen = 0;
    uds_lock();
    od_err_t err = proto_manager_uds_exchange(s_ecu.tx_id, s_ecu.rx_id, s_ecu.extd,
                                              req, req_len, resp, sizeof(resp), &rlen, 1500);
    uds_unlock();
    if (err != OD_OK) return err;

    const uint8_t *seed = NULL;
    size_t slen = 0;
    err = od_uds_decode_sec_seed(level, resp, rlen, &seed, &slen, out_nrc);
    if (err != OD_OK) return err;
    if (slen > max_seed) return OD_ERR_OVERFLOW;
    if (slen > 0) memcpy(out_seed, seed, slen);
    *out_seed_len = slen;
    return OD_OK;
}

od_err_t uds_security_access_send_key(uint8_t level, const uint8_t *key, size_t key_len,
                                      uint8_t *out_nrc)
{
    uint8_t req[66];
    size_t req_len = od_uds_encode_sec_send_key(level, key, key_len, req, sizeof(req));
    if (req_len == 0) return OD_ERR_INVALID_ARG;

    uint8_t resp[16];
    size_t rlen = 0;
    uds_lock();
    od_err_t err = proto_manager_uds_exchange(s_ecu.tx_id, s_ecu.rx_id, s_ecu.extd,
                                              req, req_len, resp, sizeof(resp), &rlen, 1500);
    uds_unlock();
    if (err != OD_OK) return err;
    return od_uds_decode_sec_key_resp(level, resp, rlen, out_nrc);
}

od_err_t uds_security_access_unlock(uint8_t level, const char *algo_name,
                                    const uint8_t *data_rec, size_t data_len, uint8_t *out_nrc)
{
    if (!algo_name) return OD_ERR_INVALID_ARG;
    od_uds_key_algo_fn fn = NULL;
    void *ctx = NULL;
    for (size_t i = 0; i < UDS_MAX_ALGOS; i++) {
        if (s_algos[i].used && strcmp(s_algos[i].name, algo_name) == 0) {
            fn = s_algos[i].fn;
            ctx = s_algos[i].user_ctx;
            break;
        }
    }
    if (!fn) return OD_ERR_INVALID_ARG;

    uint8_t seed[32];
    size_t slen = 0;
    od_err_t err = uds_security_access_request_seed(level, data_rec, data_len,
                                                    seed, sizeof(seed), &slen, out_nrc);
    if (err != OD_OK) return err;

    /* Per ISO 14229: all-zero seed means security level is already unlocked */
    bool all_zero = (slen > 0);
    for (size_t i = 0; i < slen; i++) {
        if (seed[i] != 0) { all_zero = false; break; }
    }
    if (all_zero) return OD_OK;

    uint8_t key[32];
    size_t klen = 0;
    err = fn(level, seed, slen, key, sizeof(key), &klen, ctx);
    if (err != OD_OK) return err;
    return uds_security_access_send_key(level, key, klen, out_nrc);
}

od_err_t uds_ecu_reset(uint8_t reset_type, uint8_t *out_nrc)
{
    if (!auth_write_is_granted()) {
        ESP_LOGW(TAG, "UDS 0x11 ECUReset blocked: write permission not granted");
        return OD_ERR_UNAUTHORIZED;
    }
    uint8_t req[2];
    od_uds_encode_ecu_reset(reset_type, req);
    uint8_t resp[16];
    size_t rlen = 0;
    uds_lock();
    od_err_t err = proto_manager_uds_exchange(s_ecu.tx_id, s_ecu.rx_id, s_ecu.extd,
                                              req, sizeof(req), resp, sizeof(resp), &rlen, 1500);
    uds_unlock();
    if (err != OD_OK) return err;
    return od_uds_decode_ecu_reset(reset_type, resp, rlen, out_nrc);
}

od_err_t uds_raw_exchange(const uint8_t *req, size_t req_len,
                          uint8_t *resp, size_t max_resp, size_t *resp_len, uint32_t timeout_ms)
{
    if (!req || req_len == 0) return OD_ERR_INVALID_ARG;
    /* 0x14 ClearDTC always requires explicit confirmation flag via uds_clear_dtc() */
    if (req[0] == 0x14U) return OD_ERR_UNAUTHORIZED;
    /* Write / actuation / download SIDs (0x11, 0x2E, 0x2F, 0x31, 0x34..0x37) require ATECC608B auth */
    if (od_uds_is_write_or_actuation_sid(req[0]) && !auth_write_is_granted()) {
        ESP_LOGW(TAG, "UDS SID 0x%02x blocked: write permission not granted", (unsigned)req[0]);
        return OD_ERR_UNAUTHORIZED;
    }
    uds_lock();
    od_err_t err = proto_manager_uds_exchange(s_ecu.tx_id, s_ecu.rx_id, s_ecu.extd,
                                              req, req_len, resp, max_resp, resp_len, timeout_ms);
    uds_unlock();
    return err;
}
