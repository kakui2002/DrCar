/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: NimBLE 3-service GATT server written by 郭知秋, Grok Bot;
 *             ELM327/BLE service architecture references meatpiHQ/wican-fw (GPL-3.0);
 *             delegates protocol parsing & binary framing to cmd_dispatcher + libopendiag.
 */

#include "ble_server.h"
#include "ble_uuids.h"
#include "opendiag.h"
#include "drivers/drv_led.h"
#include "services/cmd_dispatcher.h"
#include "services/can_sniffer.h"
#include "services/pack_manager.h"
#include "services/uds_service.h"
#include "security/ota_manager.h"

#include "esp_log.h"
#include "esp_random.h"
#include "esp_system.h"
#include "nvs.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/ble_att.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include <string.h>

void ble_store_config_init(void);

static const char *TAG = "ble_srv";
static const char *DEVICE_NAME = "OpenDIAG-S3";

static uint8_t  s_own_addr_type = 0;
static uint16_t s_conn_handle   = BLE_HS_CONN_HANDLE_NONE;
static uint32_t s_ble_passkey   = 123456;
static bool     s_stopped       = false;

static uint16_t s_elm_notify_handle = 0;
static uint16_t s_hs_rx_handle      = 0;
static uint16_t s_ota_prog_handle   = 0;

static od_elm_ctx_t s_elm_ctx;
static char         s_elm_line_buf[96];
static size_t       s_elm_line_len = 0;

static const ble_uuid16_t  s_uuid_elm_svc  = BLE_UUID16_INIT(BLE_UUID_ELM327_SVC);
static const ble_uuid16_t  s_uuid_elm_ntf  = BLE_UUID16_INIT(BLE_UUID_ELM327_CHR_NOTIFY);
static const ble_uuid16_t  s_uuid_elm_wrt  = BLE_UUID16_INIT(BLE_UUID_ELM327_CHR_WRITE);

static const ble_uuid128_t s_uuid_hs_svc   = BLE_UUID128_INIT(BLE_UUID128_HS_SVC_BYTES);
static const ble_uuid128_t s_uuid_hs_tx    = BLE_UUID128_INIT(BLE_UUID128_HS_TX_BYTES);
static const ble_uuid128_t s_uuid_hs_rx    = BLE_UUID128_INIT(BLE_UUID128_HS_RX_BYTES);

static const ble_uuid128_t s_uuid_ota_svc  = BLE_UUID128_INIT(BLE_UUID128_OTA_SVC_BYTES);
static const ble_uuid128_t s_uuid_ota_ctrl = BLE_UUID128_INIT(BLE_UUID128_OTA_CTRL_BYTES);
static const ble_uuid128_t s_uuid_ota_data = BLE_UUID128_INIT(BLE_UUID128_OTA_DATA_BYTES);
static const ble_uuid128_t s_uuid_ota_prog = BLE_UUID128_INIT(BLE_UUID128_OTA_PROG_BYTES);

static void load_or_create_passkey(void)
{
    nvs_handle_t h;
    if (nvs_open("opendiag", NVS_READWRITE, &h) == ESP_OK) {
        uint32_t pk = 0;
        if (nvs_get_u32(h, "ble_passkey", &pk) == ESP_OK && pk >= 100000 && pk <= 999999) {
            s_ble_passkey = pk;
        } else {
            s_ble_passkey = 100000U + (esp_random() % 900000U);
            nvs_set_u32(h, "ble_passkey", s_ble_passkey);
            nvs_commit(h);
        }
        nvs_close(h);
    }
    ESP_LOGI(TAG, "BLE Passkey (print on device label): %06lu", (unsigned long)s_ble_passkey);
}

uint32_t ble_server_get_passkey(void) { return s_ble_passkey; }
bool     ble_server_is_connected(void) { return s_conn_handle != BLE_HS_CONN_HANDLE_NONE; }

static void ble_notify_bytes(uint16_t val_handle, const uint8_t *data, size_t len)
{
    if (s_conn_handle == BLE_HS_CONN_HANDLE_NONE || val_handle == 0 || !data || len == 0) return;
    struct os_mbuf *om = ble_hs_mbuf_from_flat(data, (uint16_t)len);
    if (om) ble_gatts_notify_custom(s_conn_handle, val_handle, om);
}

static void ble_hs_send_cb(const uint8_t *data, size_t len, void *ctx)
{
    (void)ctx;
    ble_notify_bytes(s_hs_rx_handle, data, len);
}

static void ble_sniffer_cb(const od_sniff_frame_t *frame, void *ctx)
{
    (void)ctx;
    if (!frame || s_conn_handle == BLE_HS_CONN_HANDLE_NONE) return;
    /* Classic: 17-byte record (unchanged). CAN FD: 11 + len bytes, FD flag in flags bit 5. */
    uint8_t pl[11 + OD_SNIFF_MAX_DATA];
    size_t plen = od_sniff_record_encode(frame, pl, sizeof(pl));
    if (plen == 0U) return;
    uint8_t wire[OD_BLE_FRAME_MAX_WIRE];
    size_t wlen = od_ble_frame_encode(OD_HS_EVT_SNIFF_FRAME, 0, pl, (uint16_t)plen, wire, sizeof(wire));
    if (wlen > 0U) ble_notify_bytes(s_hs_rx_handle, wire, wlen);
}

static int gatt_cb_elm(uint16_t conn_handle, uint16_t attr_handle,
                       struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle; (void)attr_handle; (void)arg;
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) return 0;

    uint8_t rx[96];
    uint16_t rx_len = 0;
    if (ble_hs_mbuf_to_flat(ctxt->om, rx, sizeof(rx), &rx_len) != 0) {
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }

    for (uint16_t i = 0; i < rx_len; i++) {
        char c = (char)rx[i];
        if (c == '\r' || c == '\n') {
            if (s_elm_line_len > 0 || c == '\r') {
                s_elm_line_buf[s_elm_line_len] = '\0';
                char out[256];
                size_t out_len = cmd_elm_process_line(&s_elm_ctx, s_elm_line_buf, out, sizeof(out));
                if (out_len > 0) ble_notify_bytes(s_elm_notify_handle, (const uint8_t *)out, out_len);
                s_elm_line_len = 0;
            }
        } else if (s_elm_line_len < sizeof(s_elm_line_buf) - 1) {
            s_elm_line_buf[s_elm_line_len++] = c;
        }
    }
    return 0;
}

static int gatt_cb_hs(uint16_t conn_handle, uint16_t attr_handle,
                      struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle; (void)attr_handle; (void)arg;
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) return 0;

    uint8_t wire[OD_BLE_FRAME_MAX_WIRE];
    uint16_t wlen = 0;
    if (ble_hs_mbuf_to_flat(ctxt->om, wire, sizeof(wire), &wlen) != 0) {
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }
    cmd_hs_dispatch(wire, wlen, ble_hs_send_cb, NULL);
    return 0;
}

static void ota_notify_progress(uint8_t status)
{
    ota_mgr_status_t st;
    ota_mgr_get_status(&st);
    uint8_t pkt[10];
    pkt[0] = status;
    memcpy(&pkt[1], &st.bytes_written, 4);
    memcpy(&pkt[5], &st.expected_size, 4);
    pkt[9] = (st.expected_size > 0) ? (uint8_t)((st.bytes_written * 100ULL) / st.expected_size) : 0;
    ble_notify_bytes(s_ota_prog_handle, pkt, sizeof(pkt));
}

static int gatt_cb_ota_ctrl(uint16_t conn_handle, uint16_t attr_handle,
                            struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle; (void)attr_handle; (void)arg;
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) return 0;

    uint8_t buf[128];
    uint16_t len = 0;
    if (ble_hs_mbuf_to_flat(ctxt->om, buf, sizeof(buf), &len) != 0 || len < 1) {
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }
    switch (buf[0]) {
        case 0x01:
            if (len < 5) { ota_notify_progress(0x01); break; }
            {
                uint32_t sz = 0;
                memcpy(&sz, &buf[1], 4);
                drv_led_set_state(DRV_LED_STATE_OTA);
                esp_err_t err = ota_mgr_begin(sz);
                ota_notify_progress(err == ESP_OK ? 0x00 : 0x02);
            }
            break;
        case 0x02:
            if (len < 3 || (size_t)(2 + buf[1]) > len) { ota_notify_progress(0x01); break; }
            {
                esp_err_t err = ota_mgr_finish_and_verify(&buf[2], buf[1]);
                ota_notify_progress(err == ESP_OK ? 0x10 : 0x11);
                if (err != ESP_OK) drv_led_set_state(DRV_LED_STATE_ERROR);
            }
            break;
        case 0x03:
            ota_mgr_abort();
            drv_led_set_state(DRV_LED_STATE_CONNECTED);
            ota_notify_progress(0x03);
            break;
        case 0x04:
            ota_notify_progress(0x20);
            vTaskDelay(pdMS_TO_TICKS(200));
            esp_restart();
            break;
        default:
            ota_notify_progress(0xFE);
            break;
    }
    return 0;
}

static int gatt_cb_ota_data(uint16_t conn_handle, uint16_t attr_handle,
                            struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle; (void)attr_handle; (void)arg;
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) return 0;

    uint8_t buf[256];
    uint16_t len = 0;
    if (ble_hs_mbuf_to_flat(ctxt->om, buf, sizeof(buf), &len) != 0 || len <= 4) {
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }
    uint32_t offset = 0;
    memcpy(&offset, &buf[0], 4);
    esp_err_t err = ota_mgr_write_chunk(offset, &buf[4], len - 4);
    if (err != ESP_OK) ota_notify_progress(0x04);
    else if ((offset % 4096) == 0) ota_notify_progress(0x00);
    return 0;
}

static int gatt_cb_noop(uint16_t conn_handle, uint16_t attr_handle,
                        struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle; (void)attr_handle; (void)ctxt; (void)arg;
    return 0;
}

static const struct ble_gatt_svc_def s_gatt_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_uuid_elm_svc.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            { .uuid = &s_uuid_elm_ntf.u, .access_cb = gatt_cb_noop, .val_handle = &s_elm_notify_handle, .flags = BLE_GATT_CHR_F_NOTIFY },
            { .uuid = &s_uuid_elm_wrt.u, .access_cb = gatt_cb_elm,
              .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP | BLE_GATT_CHR_F_WRITE_ENC | BLE_GATT_CHR_F_WRITE_AUTHEN },
            { 0 }
        },
    },
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_uuid_hs_svc.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            { .uuid = &s_uuid_hs_tx.u, .access_cb = gatt_cb_hs,
              .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP | BLE_GATT_CHR_F_WRITE_ENC | BLE_GATT_CHR_F_WRITE_AUTHEN },
            { .uuid = &s_uuid_hs_rx.u, .access_cb = gatt_cb_noop, .val_handle = &s_hs_rx_handle, .flags = BLE_GATT_CHR_F_NOTIFY },
            { 0 }
        },
    },
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_uuid_ota_svc.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            { .uuid = &s_uuid_ota_ctrl.u, .access_cb = gatt_cb_ota_ctrl,
              .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_ENC | BLE_GATT_CHR_F_WRITE_AUTHEN },
            { .uuid = &s_uuid_ota_data.u, .access_cb = gatt_cb_ota_data,
              .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP | BLE_GATT_CHR_F_WRITE_ENC | BLE_GATT_CHR_F_WRITE_AUTHEN },
            { .uuid = &s_uuid_ota_prog.u, .access_cb = gatt_cb_noop, .val_handle = &s_ota_prog_handle, .flags = BLE_GATT_CHR_F_NOTIFY },
            { 0 }
        },
    },
    { 0 }
};

static void ble_advertise(void);

static int ble_gap_event_cb(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    switch (event->type) {
        case BLE_GAP_EVENT_CONNECT:
            if (event->connect.status == 0) {
                s_conn_handle = event->connect.conn_handle;
                ESP_LOGI(TAG, "BLE connected (handle=%u)", s_conn_handle);
                drv_led_set_state(DRV_LED_STATE_CONNECTED);
                ble_gap_set_prefered_le_phy(s_conn_handle,
                                            BLE_GAP_LE_PHY_2M_MASK | BLE_GAP_LE_PHY_1M_MASK,
                                            BLE_GAP_LE_PHY_2M_MASK | BLE_GAP_LE_PHY_1M_MASK,
                                            BLE_GAP_LE_PHY_CODED_ANY);
            } else if (!s_stopped) {
                ble_advertise();
            }
            break;
        case BLE_GAP_EVENT_DISCONNECT:
            ESP_LOGI(TAG, "BLE disconnected (reason=%d)", event->disconnect.reason);
            s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
            ota_mgr_abort();
            pack_mgr_upload_abort();
            uds_on_disconnect(); /* Stop TesterPresent keep-alive + revoke write permission */
            if (!s_stopped) {
                drv_led_set_state(DRV_LED_STATE_ADVERTISING);
                ble_advertise();
            }
            break;
        case BLE_GAP_EVENT_MTU:
            ESP_LOGI(TAG, "BLE MTU updated: %u", event->mtu.value);
            break;
        case BLE_GAP_EVENT_PHY_UPDATE_COMPLETE:
            ESP_LOGI(TAG, "BLE PHY updated: tx=%u rx=%u", event->phy_updated.tx_phy, event->phy_updated.rx_phy);
            break;
        case BLE_GAP_EVENT_PASSKEY_ACTION:
            if (event->passkey.params.action == BLE_SM_IOACT_DISP) {
                struct ble_sm_io pkey = { .action = BLE_SM_IOACT_DISP, .passkey = s_ble_passkey };
                ble_sm_inject_io(event->passkey.conn_handle, &pkey);
            }
            break;
        case BLE_GAP_EVENT_ENC_CHANGE:
            ESP_LOGI(TAG, "BLE encryption status=%d", event->enc_change.status);
            break;
        case BLE_GAP_EVENT_REPEAT_PAIRING: {
            struct ble_gap_conn_desc desc;
            ble_gap_conn_find(event->repeat_pairing.conn_handle, &desc);
            ble_store_util_delete_peer(&desc.peer_id_addr);
            return BLE_GAP_REPEAT_PAIRING_RETRY;
        }
        default:
            break;
    }
    return 0;
}

static void ble_advertise(void)
{
    if (s_stopped) return;
    struct ble_hs_adv_fields fields = {0};
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.name = (uint8_t *)DEVICE_NAME;
    fields.name_len = (uint8_t)strlen(DEVICE_NAME);
    fields.name_is_complete = 1;
    fields.uuids16 = (ble_uuid16_t[]) { BLE_UUID16_INIT(BLE_UUID_ELM327_SVC) };
    fields.num_uuids16 = 1;
    fields.uuids16_is_complete = 0;
    ble_gap_adv_set_fields(&fields);

    struct ble_gap_adv_params adv_params = {
        .conn_mode = BLE_GAP_CONN_MODE_UND,
        .disc_mode = BLE_GAP_DISC_MODE_GEN,
    };
    if (ble_gap_adv_start(s_own_addr_type, NULL, BLE_HS_FOREVER, &adv_params, ble_gap_event_cb, NULL) == 0) {
        drv_led_set_state(DRV_LED_STATE_ADVERTISING);
        ESP_LOGI(TAG, "BLE advertising as %s", DEVICE_NAME);
    }
}

static void ble_on_sync(void)
{
    ble_hs_util_ensure_addr(0);
    ble_hs_id_infer_auto(0, &s_own_addr_type);
    ble_advertise();
}

static void ble_on_reset(int reason) { ESP_LOGW(TAG, "NimBLE reset: %d", reason); }
static void nimble_host_task(void *param) { (void)param; nimble_port_run(); nimble_port_freertos_deinit(); }

void ble_server_stop(void)
{
    s_stopped = true;
    ble_gap_adv_stop();
    if (s_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
        ble_gap_terminate(s_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
    }
}

void ble_server_resume(void)
{
    s_stopped = false;
    ble_advertise();
}

esp_err_t ble_server_init(void)
{
    load_or_create_passkey();
    cmd_elm_ctx_init(&s_elm_ctx);
    can_sniffer_set_ble_cb(ble_sniffer_cb, NULL);

    esp_err_t err = nimble_port_init();
    if (err != ESP_OK) return err;

    ble_hs_cfg.sync_cb = ble_on_sync;
    ble_hs_cfg.reset_cb = ble_on_reset;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;
    ble_hs_cfg.sm_io_cap = BLE_SM_IO_CAP_DISP_ONLY;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_mitm = 1;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_our_key_dist   = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;

    ble_att_set_preferred_mtu(256);
    ble_svc_gap_init();
    ble_svc_gatt_init();
    ble_svc_gap_device_name_set(DEVICE_NAME);

    if (ble_gatts_count_cfg(s_gatt_svcs) != 0) return ESP_FAIL;
    if (ble_gatts_add_svcs(s_gatt_svcs) != 0) return ESP_FAIL;

    ble_store_config_init();
    nimble_port_freertos_init(nimble_host_task);
    return ESP_OK;
}
