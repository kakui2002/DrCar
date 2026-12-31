/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Written by 郭知秋, Grok Bot (thin ESP-IDF adapter over libopendiag)
 */

#include "proto_manager.h"
#include "kwp_hw.h"
#include "drivers/drv_twai.h"
#include "drivers/drv_kline.h"
#include "drivers/drv_j1850.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>
#include <stdatomic.h>

static const char *TAG = "proto_mgr";
static _Atomic int s_active = OD_PROTO_AUTO;
static _Atomic int s_manual_can = 0;

static od_err_t can_err(esp_err_t e)
{
    if (e == ESP_OK) return OD_OK;
    if (e == DRV_TWAI_ERR_BUSY) return PROTO_ERR_BUSY;
    if (e == ESP_ERR_TIMEOUT) return OD_ERR_TIMEOUT;
    if (e == ESP_ERR_INVALID_ARG) return OD_ERR_INVALID_ARG;
    if (e == ESP_ERR_INVALID_STATE || e == ESP_ERR_NOT_SUPPORTED) return OD_ERR_NO_HW;
    return OD_ERR_BUS;
}

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

static od_err_t twai_send_od(const od_can_frame_t *f, uint32_t timeout_ms)
{
    drv_twai_frame_t tf = { .id = f->id, .extd = f->extd, .rtr = false, .dlc = f->dlc };
    memcpy(tf.data, f->data, f->dlc);
    return can_err(drv_twai_send(&tf, timeout_ms));
}

static od_err_t isotp_run_exchange(const od_isotp_cfg_t *cfg,
                                   const uint8_t *req, size_t req_len,
                                   uint8_t *resp, size_t max_resp, size_t *resp_len,
                                   uint32_t timeout_ms)
{
    esp_err_t clear_err = drv_twai_clear_rx_queue();
    if (clear_err != ESP_OK) return can_err(clear_err);

    od_isotp_ctx_t ctx;
    od_isotp_init(&ctx, cfg);

    od_can_frame_t out_f;
    od_err_t err = od_isotp_begin_tx(&ctx, req, req_len, now_ms(), &out_f);
    if (err != OD_OK && err != OD_ERR_IN_PROGRESS) return err;
    od_err_t tx_err = twai_send_od(&out_f, cfg->n_as_ms);
    if (tx_err != OD_OK) return tx_err;

    while (ctx.state == OD_ISOTP_TX_WAIT_FC || ctx.state == OD_ISOTP_TX_SENDING_CF) {
        bool has_tx = false;
        err = od_isotp_poll(&ctx, now_ms(), &has_tx, &out_f);
        if (has_tx) {
            tx_err = twai_send_od(&out_f, cfg->n_as_ms);
            if (tx_err != OD_OK) return tx_err;
        }
        if (ctx.state == OD_ISOTP_TX_DONE) break;
        if (ctx.state == OD_ISOTP_ERROR) return ctx.last_err;

        drv_twai_frame_t rf;
        esp_err_t rx_err = drv_twai_receive(&rf, 10);
        if (rx_err == DRV_TWAI_ERR_BUSY) return PROTO_ERR_BUSY;
        if (rx_err == ESP_OK) {
            od_can_frame_t odf = { .id = rf.id, .extd = rf.extd, .dlc = rf.dlc };
            memcpy(odf.data, rf.data, rf.dlc);
            od_isotp_feed_rx(&ctx, &odf, now_ms(), NULL, NULL);
        }
    }

    od_isotp_begin_rx(&ctx, resp, max_resp, now_ms(), timeout_ms);
    while (ctx.state == OD_ISOTP_IDLE || ctx.state == OD_ISOTP_RX_RECEIVING_CF) {
        drv_twai_frame_t rf;
        esp_err_t rx_err = drv_twai_receive(&rf, 20);
        if (rx_err == DRV_TWAI_ERR_BUSY) return PROTO_ERR_BUSY;
        if (rx_err == ESP_OK) {
            od_can_frame_t odf = { .id = rf.id, .extd = rf.extd, .dlc = rf.dlc };
            memcpy(odf.data, rf.data, rf.dlc);
            bool has_fc = false;
            od_can_frame_t fc;
            err = od_isotp_feed_rx(&ctx, &odf, now_ms(), &has_fc, &fc);
            if (has_fc) {
                err = twai_send_od(&fc, cfg->n_as_ms);
                if (err != OD_OK) return err;
            }
            if (ctx.state == OD_ISOTP_RX_DONE) {
                *resp_len = ctx.rx_received;
                return OD_OK;
            }
            if (ctx.state == OD_ISOTP_ERROR) return ctx.last_err;
        } else {
            err = od_isotp_poll(&ctx, now_ms(), NULL, NULL);
            if (ctx.state == OD_ISOTP_ERROR) return ctx.last_err;
        }
    }
    return OD_ERR_TIMEOUT;
}

static od_err_t j1850_hw_exchange(bool is_pwm, const uint8_t *req, size_t req_len,
                                  uint8_t *resp, size_t max_resp, size_t *resp_len, uint32_t timeout_ms)
{
    if (!drv_j1850_is_ready()) return OD_ERR_NO_HW;
    drv_j1850_set_mode(is_pwm ? DRV_J1850_MODE_PWM : DRV_J1850_MODE_VPW);

    uint8_t tx[12];
    size_t tx_len = 0;
    od_err_t err = od_j1850_build_frame(is_pwm, req, req_len, tx, sizeof(tx), &tx_len, false);
    if (err != OD_OK) return err;
    if (drv_j1850_send(tx, tx_len, true) != ESP_OK) return OD_ERR_BUS;

    uint8_t rx[12];
    size_t rx_len = 0;
    esp_err_t rerr = drv_j1850_receive(rx, sizeof(rx), &rx_len, true, timeout_ms);
    if (rerr == ESP_ERR_TIMEOUT) return OD_ERR_TIMEOUT;
    if (rerr == ESP_ERR_INVALID_CRC) return OD_ERR_CRC;
    if (rerr != ESP_OK) return OD_ERR_BUS;

    return od_j1850_parse_frame(rx, rx_len, false, resp, max_resp, resp_len);
}

void proto_manager_init(void)
{
    (void)drv_twai_lock_init();
    if (drv_twai_transaction_begin() != ESP_OK) return;
    s_active = OD_PROTO_AUTO;
    s_manual_can = 0;
    drv_twai_transaction_end();
}
od_protocol_t proto_manager_get_active(void) { return (od_protocol_t)atomic_load(&s_active); }
bool proto_manager_can_is_manual(void) { return atomic_load(&s_manual_can) != 0; }

static od_err_t configure_hw(od_protocol_t proto)
{
    switch (proto) {
        case OD_PROTO_ISO15765_11B_500K:
        case OD_PROTO_ISO15765_29B_500K:
        case OD_PROTO_ISO15765_11B_250K:
        case OD_PROTO_ISO15765_29B_250K: {
            drv_twai_bitrate_t rate =
                (proto == OD_PROTO_ISO15765_11B_500K || proto == OD_PROTO_ISO15765_29B_500K)
                ? DRV_TWAI_BITRATE_500K : DRV_TWAI_BITRATE_250K;
            return can_err(drv_twai_init(rate, true));
        }
        case OD_PROTO_J1850_PWM:
            return (drv_j1850_init(DRV_J1850_MODE_PWM) == ESP_OK) ? OD_OK : OD_ERR_NO_HW;
        case OD_PROTO_J1850_VPW:
            return (drv_j1850_init(DRV_J1850_MODE_VPW) == ESP_OK) ? OD_OK : OD_ERR_NO_HW;
        case OD_PROTO_ISO9141_2:
        case OD_PROTO_KWP2000_FAST:
        case OD_PROTO_KWP2000_SLOW:
            return (drv_kline_init(DRV_KLINE_DEFAULT_BAUD) == ESP_OK) ? OD_OK : OD_ERR_NO_HW;
        default:
            return OD_OK;
    }
}

static od_err_t set_protocol_locked(od_protocol_t proto)
{
    if (proto == OD_PROTO_AUTO) {
        s_active = OD_PROTO_AUTO;
        return OD_OK;
    }
    od_err_t err = configure_hw(proto);
    s_active = proto;
    return err;
}

static od_err_t exchange_on(od_protocol_t proto, const uint8_t *req, size_t req_len,
                            uint8_t *resp, size_t max_resp, size_t *resp_len, uint32_t timeout_ms)
{
    switch (proto) {
        case OD_PROTO_ISO15765_11B_500K:
        case OD_PROTO_ISO15765_11B_250K: {
            od_isotp_cfg_t cfg;
            od_isotp_cfg_default(&cfg, 0x7DF, 0x7E8, false);
            cfg.rx_mask = 0x7F8;
            return isotp_run_exchange(&cfg, req, req_len, resp, max_resp, resp_len, timeout_ms);
        }
        case OD_PROTO_ISO15765_29B_500K:
        case OD_PROTO_ISO15765_29B_250K: {
            od_isotp_cfg_t cfg;
            od_isotp_cfg_default(&cfg, 0x18DB33F1, 0x18DAF100, true);
            cfg.rx_mask = 0x1FFFFF00;
            return isotp_run_exchange(&cfg, req, req_len, resp, max_resp, resp_len, timeout_ms);
        }
        case OD_PROTO_J1850_PWM:
            return j1850_hw_exchange(true, req, req_len, resp, max_resp, resp_len, timeout_ms);
        case OD_PROTO_J1850_VPW:
            return j1850_hw_exchange(false, req, req_len, resp, max_resp, resp_len, timeout_ms);
        case OD_PROTO_ISO9141_2:
        case OD_PROTO_KWP2000_FAST:
        case OD_PROTO_KWP2000_SLOW:
            return kwp_hw_exchange(proto, req, req_len, resp, max_resp, resp_len, timeout_ms);
        default:
            return OD_ERR_PROTOCOL;
    }
}

static od_err_t probe_protocol(od_protocol_t p, od_can_bus_t bus, od_protocol_t *detected)
{
    const uint8_t probe[2] = { 0x01, 0x00 };
    uint8_t resp[32];
    size_t rlen = 0;

    od_err_t cfg = configure_hw(p);
    if (cfg == PROTO_ERR_BUSY) return cfg;
    if (cfg != OD_OK) return OD_ERR_NO_DATA;

    if (p == OD_PROTO_ISO9141_2 || p == OD_PROTO_KWP2000_SLOW) {
        od_protocol_t det = p;
        if (kwp_hw_init_5baud(0x33U, &det, NULL, NULL) != OD_OK) return OD_ERR_NO_DATA;
        p = det;
    } else if (p == OD_PROTO_KWP2000_FAST) {
        if (kwp_hw_init_fast() != OD_OK) return OD_ERR_NO_DATA;
    }

    od_err_t err = exchange_on(p, probe, sizeof(probe), resp, sizeof(resp), &rlen, 250);
    if (err == PROTO_ERR_BUSY) return err;
    if (err == OD_OK && rlen >= 2 && resp[0] == 0x41 && resp[1] == 0x00) {
        s_active = p;
        if (detected) *detected = p;
        if (p >= OD_PROTO_ISO15765_11B_500K && p <= OD_PROTO_ISO15765_29B_250K) {
            ESP_LOGI(TAG, "Auto-detected protocol: %s on CAN%d", od_protocol_name(p), (int)bus);
        } else {
            ESP_LOGI(TAG, "Auto-detected protocol: %s", od_protocol_name(p));
        }
        return OD_OK;
    }
    return OD_ERR_NO_DATA;
}

static od_err_t auto_detect_locked(od_protocol_t *detected)
{
    static const od_protocol_t can_order[] = {
        OD_PROTO_ISO15765_11B_500K,
        OD_PROTO_ISO15765_29B_500K,
        OD_PROTO_ISO15765_11B_250K,
        OD_PROTO_ISO15765_29B_250K,
    };
    static const od_protocol_t legacy_order[] = {
        OD_PROTO_J1850_PWM,
        OD_PROTO_J1850_VPW,
        OD_PROTO_ISO9141_2,
        OD_PROTO_KWP2000_FAST,
        OD_PROTO_KWP2000_SLOW,
    };

    drv_twai_status_t st;
    drv_twai_get_status(&st);
    int first = s_manual_can ? (int)st.bus : (int)OD_CAN_BUS0;
    int last  = s_manual_can ? (int)st.bus : (int)OD_CAN_BUS1;

    for (int b = first; b <= last; b++) {
        od_can_bus_t bus = (od_can_bus_t)b;
        /* Move to this bus before configuring each CAN protocol. */
        esp_err_t selected = drv_twai_select_bus_bitrate(bus, DRV_TWAI_BITRATE_500K);
        if (selected == DRV_TWAI_ERR_BUSY) return PROTO_ERR_BUSY;
        if (selected != ESP_OK) {
            ESP_LOGW(TAG, "Skipping CAN%d: %s", b, esp_err_to_name(selected));
            continue;
        }
        for (size_t i = 0; i < sizeof(can_order) / sizeof(can_order[0]); i++) {
            od_err_t err = probe_protocol(can_order[i], bus, detected);
            if (err == OD_OK || err == PROTO_ERR_BUSY) return err;
        }
    }

    /* If a manual CAN selection specifies a nonstandard CAN rate, probe that
     * rate as well before trying the legacy protocols. */
    if (s_manual_can && st.bitrate != DRV_TWAI_BITRATE_500K &&
        st.bitrate != DRV_TWAI_BITRATE_250K) {
        esp_err_t selected = drv_twai_select_bus_bitrate(st.bus, st.bitrate);
        if (selected == DRV_TWAI_ERR_BUSY) return PROTO_ERR_BUSY;
        if (selected == ESP_OK) {
            const uint8_t probe[2] = { 0x01, 0x00 };
            const od_protocol_t ids[] = { OD_PROTO_ISO15765_11B_500K, OD_PROTO_ISO15765_29B_500K };
            for (size_t i = 0; i < 2; i++) {
                uint8_t resp[32];
                size_t rlen = 0;
                od_err_t err = exchange_on(ids[i], probe, sizeof(probe), resp, sizeof(resp), &rlen, 250);
                if (err == PROTO_ERR_BUSY) return err;
                if (err == OD_OK && rlen >= 2 && resp[0] == 0x41 && resp[1] == 0x00) {
                    s_active = ids[i];
                    if (detected) *detected = ids[i];
                    ESP_LOGI(TAG, "Detected CAN%d at %lu bps", (int)st.bus, (unsigned long)st.bitrate);
                    return OD_OK;
                }
            }
        }
    }

    for (size_t i = 0; i < sizeof(legacy_order) / sizeof(legacy_order[0]); i++) {
        od_err_t err = probe_protocol(legacy_order[i], OD_CAN_BUS0, detected);
        if (err == OD_OK || err == PROTO_ERR_BUSY) return err;
    }
    s_active = OD_PROTO_AUTO;
    return OD_ERR_NO_DATA;
}

#define PROTO_LOCK() do { \
    esp_err_t lock_err = drv_twai_transaction_begin(); \
    if (lock_err != ESP_OK) return can_err(lock_err); \
} while (0)

static od_err_t unlock_return(od_err_t err)
{
    drv_twai_transaction_end();
    return err;
}

od_err_t proto_manager_set_protocol(od_protocol_t proto)
{
    PROTO_LOCK();
    return unlock_return(set_protocol_locked(proto));
}

od_err_t proto_manager_auto_detect(od_protocol_t *detected)
{
    PROTO_LOCK();
    return unlock_return(auto_detect_locked(detected));
}

od_err_t proto_manager_exchange(const uint8_t *req, size_t req_len,
                                uint8_t *resp, size_t max_resp, size_t *resp_len,
                                uint32_t timeout_ms)
{
    PROTO_LOCK();
    if (resp_len) *resp_len = 0;
    if (s_active == OD_PROTO_AUTO) {
        od_protocol_t found = OD_PROTO_AUTO;
        od_err_t derr = auto_detect_locked(&found);
        if (derr != OD_OK) return unlock_return(derr);
    }
    return unlock_return(exchange_on((od_protocol_t)s_active, req, req_len, resp, max_resp, resp_len, timeout_ms));
}

od_err_t proto_manager_uds_exchange(uint32_t tx_id, uint32_t rx_id, bool extd,
                                    const uint8_t *req, size_t req_len,
                                    uint8_t *resp, size_t max_resp, size_t *resp_len,
                                    uint32_t timeout_ms)
{
    PROTO_LOCK();
    if (resp_len) *resp_len = 0;
    if (!drv_twai_is_ready()) {
        esp_err_t e = drv_twai_init(DRV_TWAI_BITRATE_500K, true);
        if (e != ESP_OK) return unlock_return(can_err(e));
    }
    od_isotp_cfg_t cfg;
    od_isotp_cfg_default(&cfg, tx_id, rx_id, extd);
    return unlock_return(isotp_run_exchange(&cfg, req, req_len, resp, max_resp, resp_len, timeout_ms));
}

od_err_t proto_manager_select_can(od_can_bus_t bus, drv_twai_bitrate_t bitrate)
{
    PROTO_LOCK();
    esp_err_t e = drv_twai_select_bus_bitrate(bus, bitrate);
    if (e == ESP_OK) {
        s_manual_can = 1;
        /* Rediscover the protocol on the selected bus for the next request. */
        s_active = OD_PROTO_AUTO;
    }
    return unlock_return(can_err(e));
}

od_err_t proto_manager_can_auto(void)
{
    PROTO_LOCK();
    s_manual_can = 0;
    s_active = OD_PROTO_AUTO;
    return unlock_return(OD_OK);
}
