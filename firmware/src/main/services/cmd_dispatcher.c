/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * OpenDIAG Firmware v0.5 — Unified ELM327 + Binary Command Dispatcher (BLE & USB)
 * Authors: 郭知秋, Grok Bot
 */

#include "cmd_dispatcher.h"
#include "can_sniffer.h"
#include "pack_manager.h"
#include "obd_service.h"
#include "uds_service.h"
#include "protocols/proto_manager.h"
#include "drivers/drv_power.h"
#include "drivers/drv_cc1101.h"
#include "drivers/drv_atecc608b.h"
#include "drivers/drv_twai.h"
#include "drivers/drv_mcp2518fd.h"
#include "security/auth_challenge.h"
#include "security/feature_flags.h"
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint32_t rd_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint16_t rd_le16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void wr_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static void wr_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
}

static od_err_t elm_hook_exchange(void *ctx, const uint8_t *req, size_t req_len,
                                  uint8_t *resp, size_t max_resp, size_t *resp_len)
{
    (void)ctx;
    return proto_manager_exchange(req, req_len, resp, max_resp, resp_len, 500);
}

static od_err_t elm_hook_set_proto(void *ctx, od_protocol_t p)
{
    od_elm_ctx_t *elm = (od_elm_ctx_t *)ctx;
    if (p == OD_PROTO_AUTO && elm && elm->last_cmd[0] == '\0') {
        return proto_manager_can_auto();
    }
    return proto_manager_set_protocol(p);
}

static od_protocol_t elm_hook_get_proto(void *ctx)
{
    (void)ctx;
    return proto_manager_get_active();
}

static uint32_t elm_hook_vbat(void *ctx)
{
    (void)ctx;
    return drv_power_read_vbat_mv();
}

void cmd_elm_ctx_init(od_elm_ctx_t *elm)
{
    od_elm_hooks_t hooks = {
        .obd_exchange = elm_hook_exchange,
        .set_protocol = elm_hook_set_proto,
        .get_protocol = elm_hook_get_proto,
        .read_vbat_mv = elm_hook_vbat,
        .user_ctx     = elm,
    };
    od_elm_init(elm, &hooks);
}

static size_t format_elm_reply(const od_elm_ctx_t *elm, const char *echo_cmd,
                               const char *body, char *out, size_t max_out)
{
    const char *eol = elm->linefeeds ? "\r\n" : "\r";
    int len = snprintf(out, max_out, "%s%s%s%s%s>",
                       elm->echo ? echo_cmd : "", elm->echo ? eol : "",
                       body, eol, eol);
    if (len < 0) return 0U;
    return ((size_t)len < max_out) ? (size_t)len : (max_out - 1U);
}

/* Extended AT commands: ATCANBUS, ATSNIFF, ATPACK, ATSLEEP */
static bool try_extended_at(od_elm_ctx_t *elm, const char *raw_line,
                            char *out, size_t max_out, size_t *out_len)
{
    /* Preserve spaces for ATPACK/ATSNIFF arguments while upper-casing command prefix */
    char trimmed[96];
    size_t tlen = 0U;
    const char *p = raw_line;
    while (*p == ' ' || *p == '\t') p++;
    while (*p && *p != '\r' && *p != '\n' && tlen < sizeof(trimmed) - 1U) {
        trimmed[tlen++] = *p++;
    }
    while (tlen > 0U && (trimmed[tlen - 1U] == ' ' || trimmed[tlen - 1U] == '\t')) tlen--;
    trimmed[tlen] = '\0';

    char up[96];
    size_t ulen = 0U;
    for (size_t i = 0; i < tlen && ulen < sizeof(up) - 1U; i++) {
        if (trimmed[i] != ' ' && trimmed[i] != '\t') {
            up[ulen++] = (char)toupper((unsigned char)trimmed[i]);
        }
    }
    up[ulen] = '\0';

    const char *effective = ulen ? up : elm->last_cmd;

    /* 1. ATCANBUS */
    if (strncmp(effective, "ATCANBUS", 8) == 0) {
        if (ulen && ulen < sizeof(elm->last_cmd)) memcpy(elm->last_cmd, up, ulen + 1U);
        char saved[64];
        snprintf(saved, sizeof(saved), "%s", elm->last_cmd);
        const char *arg = saved + 8;
        od_err_t err = OD_OK;
        bool query = (arg[0] == '\0' || strcmp(arg, "?") == 0);
        if (query) {
            err = OD_OK;
        } else if (strcmp(arg, "A") == 0) {
            err = proto_manager_can_auto();
        } else if ((arg[0] == '0' || arg[0] == '1') &&
                   (arg[1] == '\0' || (arg[1] == ':' && arg[2] != '\0'))) {
            drv_twai_bitrate_t br = DRV_TWAI_BITRATE_KEEP;
            if (arg[1] == ':') {
                unsigned long v = strtoul(arg + 2, NULL, 10);
                if (v == 125000UL || v == 250000UL || v == 500000UL || v == 1000000UL) {
                    br = (drv_twai_bitrate_t)v;
                } else {
                    err = OD_ERR_INVALID_ARG;
                }
            }
            if (err == OD_OK) {
                err = proto_manager_select_can(arg[0] == '0' ? OD_CAN_BUS0 : OD_CAN_BUS1, br);
            }
        } else {
            err = OD_ERR_INVALID_ARG;
        }
        char body[96];
        if (err == OD_OK) {
            if (!query) elm->selected_proto = OD_PROTO_AUTO;
            drv_twai_status_t st;
            drv_twai_get_status(&st);
            snprintf(body, sizeof(body), "CAN%d(%s) %lu %s %s", (int)st.bus, st.backend ? st.backend : "none",
                     (unsigned long)st.bitrate,
                     proto_manager_can_is_manual() ? "MANUAL" : "AUTO", st.ready ? "READY" : "OFF");
        } else if (err == PROTO_ERR_BUSY) {
            snprintf(body, sizeof(body), "BUSY");
        } else if (err == OD_ERR_INVALID_ARG) {
            snprintf(body, sizeof(body), "?");
        } else {
            snprintf(body, sizeof(body), "CAN ERROR");
        }
        *out_len = format_elm_reply(elm, saved, body, out, max_out);
        return true;
    }

    /* 1b. ATCANFD [?|0|2M|5M] — CAN1 MCP2518FD Classic/FD mode selector */
    if (strncmp(up, "ATCANFD", 7) == 0) {
        char body[64];
        const char *arg = up + 7;
        if (arg[0] == '\0' || strcmp(arg, "?") == 0) {
            snprintf(body, sizeof(body), "CAN1 FD=%s", drv_mcp2518fd_is_fd_mode() ? "ON" : "OFF(CLASSIC)");
        } else if (strcmp(arg, "0") == 0 || strcmp(arg, "OFF") == 0) {
            esp_err_t e = drv_mcp2518fd_set_fd_mode(false, DRV_MCP_DATA_BITRATE_NONE);
            snprintf(body, sizeof(body), "%s", e == ESP_OK ? "OK CLASSIC" : "ERR");
        } else if (strcmp(arg, "2M") == 0 || strcmp(arg, "1") == 0) {
            esp_err_t e = drv_mcp2518fd_set_fd_mode(true, DRV_MCP_DATA_BITRATE_2M);
            snprintf(body, sizeof(body), "%s", e == ESP_OK ? "OK FD 2M" : "ERR");
        } else if (strcmp(arg, "5M") == 0) {
            esp_err_t e = drv_mcp2518fd_set_fd_mode(true, DRV_MCP_DATA_BITRATE_5M);
            snprintf(body, sizeof(body), "%s", e == ESP_OK ? "OK FD 5M" : "ERR");
        } else {
            snprintf(body, sizeof(body), "?");
        }
        *out_len = format_elm_reply(elm, trimmed, body, out, max_out);
        return true;
    }

    /* 2. ATSNIFF [STATUS|START|START0|START1|STARTBOTH|STOP|CLEAR] */
    if (strncmp(up, "ATSNIFF", 7) == 0) {
        char body[160];
        const char *arg = up + 7;
        if (arg[0] == '\0' || strcmp(arg, "?") == 0 || strcmp(arg, "STATUS") == 0) {
            can_sniffer_status_t st;
            can_sniffer_get_status(&st);
            snprintf(body, sizeof(body), "SNIFF %s CAN%d %lu RX=%lu DROP=%lu RING=%lu/%lu LOG=%luB",
                     st.running ? "RUN" : "STOP", (int)st.bus, (unsigned long)st.bitrate,
                     (unsigned long)st.rx_count, (unsigned long)st.dropped_count,
                     (unsigned long)st.ring_used, (unsigned long)st.ring_capacity,
                     (unsigned long)st.log_bytes);
        } else if (strcmp(arg, "START") == 0 || strcmp(arg, "START0") == 0) {
            esp_err_t e = can_sniffer_start(OD_CAN_BUS0, DRV_TWAI_BITRATE_500K, true, false, true, true);
            snprintf(body, sizeof(body), "%s", e == ESP_OK ? "OK" : "ERR");
        } else if (strcmp(arg, "START1") == 0) {
            esp_err_t e = can_sniffer_start(OD_CAN_BUS1, DRV_TWAI_BITRATE_500K, true, false, true, true);
            snprintf(body, sizeof(body), "%s", e == ESP_OK ? "OK" : "ERR");
        } else if (strcmp(arg, "STARTBOTH") == 0) {
            esp_err_t e = can_sniffer_start_mask(CAN_SNIFFER_BUS_MASK_BOTH, DRV_TWAI_BITRATE_500K, DRV_TWAI_BITRATE_500K,
                                                 true, true, false, true, true);
            snprintf(body, sizeof(body), "%s", e == ESP_OK ? "OK" : "ERR");
        } else if (strcmp(arg, "STOP") == 0) {
            can_sniffer_stop();
            snprintf(body, sizeof(body), "OK");
        } else if (strcmp(arg, "CLEAR") == 0) {
            can_sniffer_clear_ring();
            (void)can_sniffer_clear_log();
            snprintf(body, sizeof(body), "OK");
        } else {
            snprintf(body, sizeof(body), "?");
        }
        *out_len = format_elm_reply(elm, trimmed, body, out, max_out);
        return true;
    }

    /* 3. ATPACK [LIST|AUTO|LOAD <name>|UNLOAD <name>|DEC <key>|DTC <code>] */
    if (strncasecmp(trimmed, "ATPACK", 6) == 0) {
        char body[220] = {0};
        const char *arg = trimmed + 6;
        while (*arg == ' ') arg++;
        if (arg[0] == '\0' || strcasecmp(arg, "LIST") == 0) {
            pack_file_info_t list[8];
            size_t cnt = 0;
            if (pack_mgr_list(list, 8, &cnt) == ESP_OK) {
                if (cnt == 0) {
                    snprintf(body, sizeof(body), "NO PACKS (LOADED=%u)", (unsigned)pack_mgr_loaded_count());
                } else {
                    size_t pos = 0;
                    for (size_t i = 0; i < cnt && pos + 24 < sizeof(body); i++) {
                        pos += (size_t)snprintf(body + pos, sizeof(body) - pos, "%s%s(%luB%s)",
                                                i ? "," : "", list[i].name,
                                                (unsigned long)list[i].size_bytes,
                                                list[i].loaded ? "*" : "");
                    }
                }
            } else {
                snprintf(body, sizeof(body), "ERR");
            }
        } else if (strcasecmp(arg, "AUTO") == 0) {
            char vin[18] = {0};
            size_t loaded = 0;
            esp_err_t e = pack_mgr_auto_select_vin(NULL, 0, vin, &loaded);
            if (e == ESP_OK) snprintf(body, sizeof(body), "VIN=%s LOADED=%u", vin, (unsigned)loaded);
            else snprintf(body, sizeof(body), "NO VIN/MATCH");
        } else if (strncasecmp(arg, "LOAD ", 5) == 0) {
            esp_err_t e = pack_mgr_load(arg + 5);
            snprintf(body, sizeof(body), "%s", e == ESP_OK ? "OK" : "ERR");
        } else if (strncasecmp(arg, "UNLOAD ", 7) == 0) {
            esp_err_t e = pack_mgr_unload(arg + 7);
            snprintf(body, sizeof(body), "%s", e == ESP_OK ? "OK" : "ERR");
        } else if (strncasecmp(arg, "DEC ", 4) == 0) {
            od_value_t val;
            char name[64] = {0};
            od_err_t e = pack_mgr_query_signal(arg + 4, OD_LANG_EN, &val, name, sizeof(name));
            if (e == OD_OK) {
                if (val.has_enum && val.enum_known) {
                    snprintf(body, sizeof(body), "%s=%.2f %s [%s]", name, val.value, val.unit, val.text);
                } else {
                    snprintf(body, sizeof(body), "%s=%.2f %s", name, val.value, val.unit);
                }
            } else {
                snprintf(body, sizeof(body), "ERR %d", (int)e);
            }
        } else if (strncasecmp(arg, "DTC ", 4) == 0) {
            char txt[128] = {0};
            od_err_t e = pack_mgr_lookup_dtc(arg + 4, OD_LANG_EN, txt, sizeof(txt));
            snprintf(body, sizeof(body), "%s", (e == OD_OK) ? txt : "NOT FOUND");
        } else {
            snprintf(body, sizeof(body), "?");
        }
        *out_len = format_elm_reply(elm, trimmed, body, out, max_out);
        return true;
    }

    /* 4. ATSLEEP [? | MODE <0|1|2>] */
    if (strncasecmp(trimmed, "ATSLEEP", 7) == 0) {
        char body[160];
        drv_power_sleep_cfg_t cfg;
        drv_power_get_sleep_cfg(&cfg);
        const char *arg = trimmed + 7;
        while (*arg == ' ') arg++;
        if (arg[0] == '\0' || strcmp(arg, "?") == 0) {
            snprintf(body, sizeof(body), "MODE=%u IDLE=%us IGN=%umV WAKE=%umV CUT=%umV POLL=%us",
                     (unsigned)cfg.sleep_mode, (unsigned)cfg.ign_off_idle_sec,
                     (unsigned)cfg.ign_off_vbat_mv, (unsigned)cfg.wake_vbat_mv,
                     (unsigned)cfg.cutoff_vbat_mv, (unsigned)cfg.wake_poll_sec);
        } else if (strncasecmp(arg, "MODE ", 5) == 0) {
            int m = atoi(arg + 5);
            if (m >= 0 && m <= 2) {
                cfg.sleep_mode = (uint8_t)m;
                esp_err_t e = drv_power_save_sleep_cfg(&cfg);
                snprintf(body, sizeof(body), "%s", e == ESP_OK ? "OK" : "ERR");
            } else {
                snprintf(body, sizeof(body), "?");
            }
        } else {
            snprintf(body, sizeof(body), "?");
        }
        *out_len = format_elm_reply(elm, trimmed, body, out, max_out);
        return true;
    }

    return false;
}

size_t cmd_elm_process_line(od_elm_ctx_t *elm, const char *line, char *out_buf, size_t max_out)
{
    if (!elm || !line || !out_buf || max_out == 0U) return 0U;
    size_t out_len = 0U;
    if (try_extended_at(elm, line, out_buf, max_out, &out_len)) {
        return out_len;
    }
    out_len = od_elm_process_line(elm, line, out_buf, max_out);
    if (out_len > 0U) {
        char *id = strstr(out_buf, "OpenDIAG v0.2 (Guo Zhiqiu & Grok Bot)");
        if (id && strcmp(elm->last_cmd, "AT@1") == 0) id[12] = '5';
    }
    return out_len;
}

/* --- Unified Binary High-Speed Protocol Dispatcher --- */
static void send_hs_resp(cmd_send_fn_t send_fn, void *send_ctx,
                         uint8_t req_type, uint8_t seq, uint8_t status,
                         const uint8_t *data, size_t data_len)
{
    uint8_t payload[OD_BLE_FRAME_MAX_PAYLOAD];
    if (1U + data_len > sizeof(payload)) data_len = sizeof(payload) - 1U;
    payload[0] = status;
    if (data && data_len > 0U) memcpy(&payload[1], data, data_len);

    uint8_t wire[OD_BLE_FRAME_MAX_WIRE];
    size_t wlen = od_ble_frame_encode((uint8_t)(0x80U | req_type), seq,
                                      payload, (uint16_t)(1U + data_len),
                                      wire, sizeof(wire));
    if (wlen > 0U && send_fn) send_fn(wire, wlen, send_ctx);
}

void cmd_hs_dispatch(const uint8_t *wire, size_t wire_len, cmd_send_fn_t send_fn, void *send_ctx)
{
    od_ble_frame_t f;
    if (!wire || !od_ble_frame_decode(wire, wire_len, &f)) {
        send_hs_resp(send_fn, send_ctx, 0x00, 0x00, 0xFF, NULL, 0);
        return;
    }

    switch (f.type) {
        case OD_HS_CMD_PING: {
            uint32_t vbat = drv_power_read_vbat_mv();
            uint64_t flags = feature_flags_get();
            uint8_t info[15];
            info[0] = (uint8_t)OPENDIAG_API_VERSION_MAJOR;
            info[1] = (uint8_t)OPENDIAG_API_VERSION_MINOR;
            info[2] = (uint8_t)proto_manager_get_active();
            memcpy(&info[3], &vbat, 4);
            memcpy(&info[7], &flags, 8);
            send_hs_resp(send_fn, send_ctx, f.type, f.seq, 0x00, info, sizeof(info));
            break;
        }
        case OD_HS_CMD_SET_PROTOCOL: {
            if (f.payload_len < 1U) { send_hs_resp(send_fn, send_ctx, f.type, f.seq, 0x01, NULL, 0); break; }
            od_protocol_t p = (od_protocol_t)f.payload[0];
            od_err_t err = (p == OD_PROTO_AUTO) ? proto_manager_auto_detect(&p) : proto_manager_set_protocol(p);
            uint8_t active = (uint8_t)proto_manager_get_active();
            send_hs_resp(send_fn, send_ctx, f.type, f.seq, (err == OD_OK) ? 0x00 : (uint8_t)(-err), &active, 1);
            break;
        }
        case OD_HS_CMD_OBD_REQ: {
            if (f.payload_len < 1U) { send_hs_resp(send_fn, send_ctx, f.type, f.seq, 0x01, NULL, 0); break; }
            if (f.payload[0] == 0x04U) { send_hs_resp(send_fn, send_ctx, f.type, f.seq, 0x09, NULL, 0); break; }
            uint8_t resp[230];
            size_t rlen = 0;
            od_err_t err = proto_manager_exchange(f.payload, f.payload_len, resp, sizeof(resp), &rlen, 1000);
            send_hs_resp(send_fn, send_ctx, f.type, f.seq, (err == OD_OK) ? 0x00 : (uint8_t)(-err), resp, rlen);
            break;
        }
        case OD_HS_CMD_UDS_SET_ADDR: {
            if (f.payload_len < 9U) { send_hs_resp(send_fn, send_ctx, f.type, f.seq, 0x01, NULL, 0); break; }
            uds_ecu_addr_t addr = {
                .tx_id = rd_le32(&f.payload[0]),
                .rx_id = rd_le32(&f.payload[4]),
                .extd  = (f.payload[8] != 0),
            };
            uds_set_ecu_addr(&addr);
            send_hs_resp(send_fn, send_ctx, f.type, f.seq, 0x00, NULL, 0);
            break;
        }
        case OD_HS_CMD_UDS_REQ: {
            if (f.payload_len < 1U) { send_hs_resp(send_fn, send_ctx, f.type, f.seq, 0x01, NULL, 0); break; }
            uint8_t resp[230];
            size_t rlen = 0;
            od_err_t err = uds_raw_exchange(f.payload, f.payload_len, resp, sizeof(resp), &rlen, 1500);
            send_hs_resp(send_fn, send_ctx, f.type, f.seq, (err == OD_OK) ? 0x00 : (uint8_t)(-err), resp, rlen);
            break;
        }
        case OD_HS_CMD_AUTH_GET_CHALLENGE: {
            uint8_t chal[AUTH_CHALLENGE_LEN];
            esp_err_t err = auth_challenge_generate(chal);
            send_hs_resp(send_fn, send_ctx, f.type, f.seq, (err == ESP_OK) ? 0x00 : 0x02, chal, sizeof(chal));
            break;
        }
        case OD_HS_CMD_CLEAR_DTC_AUTH: {
            if (f.payload_len < 34U || f.payload[1] != 0xA5U) {
                send_hs_resp(send_fn, send_ctx, f.type, f.seq, 0x09, NULL, 0); break;
            }
            uint8_t mode = f.payload[0];
            size_t auth_off = (mode == 1U) ? 5U : 2U;
            if (f.payload_len <= auth_off) { send_hs_resp(send_fn, send_ctx, f.type, f.seq, 0x09, NULL, 0); break; }
            bool valid = false;
            esp_err_t aerr = auth_challenge_verify_and_consume(&f.payload[auth_off], f.payload_len - auth_off, &valid);
            if (aerr != ESP_OK || !valid) { send_hs_resp(send_fn, send_ctx, f.type, f.seq, 0x09, NULL, 0); break; }
            od_err_t oerr = (mode == 1U)
                ? uds_clear_dtc(((uint32_t)f.payload[2] << 16) | ((uint32_t)f.payload[3] << 8) | f.payload[4], true)
                : obd_mode04_clear_dtcs(true);
            send_hs_resp(send_fn, send_ctx, f.type, f.seq, (oerr == OD_OK) ? 0x00 : (uint8_t)(-oerr), NULL, 0);
            break;
        }
        case OD_HS_CMD_FEATURE_UNLOCK: {
            if (f.payload_len < 40U) { send_hs_resp(send_fn, send_ctx, f.type, f.seq, 0x01, NULL, 0); break; }
            uint64_t mask = 0;
            memcpy(&mask, &f.payload[0], 8);
            esp_err_t err = feature_flags_unlock(mask, &f.payload[8], f.payload_len - 8U);
            uint64_t cur = feature_flags_get();
            send_hs_resp(send_fn, send_ctx, f.type, f.seq, (err == ESP_OK) ? 0x00 : 0x09, (const uint8_t *)&cur, 8);
            break;
        }
        case OD_HS_CMD_HW_PROBE: {
            drv_cc1101_info_t cc = {0};
            drv_atecc608b_info_t at = {0};
            drv_cc1101_probe(&cc);
            drv_atecc608b_probe(&at);
            uint8_t out[13] = {0};
            out[0] = cc.present ? 1 : 0;
            out[1] = cc.partnum;
            out[2] = cc.version;
            out[3] = at.present ? 1 : 0;
            memcpy(&out[4], at.serial, 9);
            send_hs_resp(send_fn, send_ctx, f.type, f.seq, 0x00, out, sizeof(out));
            break;
        }
        case OD_HS_CMD_CAN_BUS: {
            od_err_t err = OD_OK;
            if (f.payload_len == 0U) {
                /* query only */
            } else if (f.payload_len == 1U && f.payload[0] == 0xFFU) {
                err = proto_manager_can_auto();
            } else if ((f.payload_len == 1U || f.payload_len == 5U) && f.payload[0] <= 1U) {
                uint32_t br = (f.payload_len == 5U) ? rd_le32(&f.payload[1]) : 0U;
                err = proto_manager_select_can((od_can_bus_t)f.payload[0], (drv_twai_bitrate_t)br);
            } else {
                err = OD_ERR_INVALID_ARG;
            }
            drv_twai_status_t st;
            drv_twai_get_status(&st);
            uint8_t out[8] = {
                (uint8_t)st.bus,
                (uint8_t)(st.bitrate & 0xFFU), (uint8_t)((st.bitrate >> 8) & 0xFFU),
                (uint8_t)((st.bitrate >> 16) & 0xFFU), (uint8_t)((st.bitrate >> 24) & 0xFFU),
                st.ready ? 1 : 0, proto_manager_can_is_manual() ? 1 : 0,
                strcmp(st.backend, "MCP2518FD") == 0 ? 1 : 0,
            };
            send_hs_resp(send_fn, send_ctx, f.type, f.seq, (uint8_t)(-err), out, sizeof(out));
            break;
        }
        /* --- v0.5: 0x0C CAN Sniffer --- */
        case OD_HS_CMD_SNIFFER: {
            if (f.payload_len < 1U) { send_hs_resp(send_fn, send_ctx, f.type, f.seq, 0x01, NULL, 0); break; }
            uint8_t sub = f.payload[0];
            if (sub == 0x00U) { /* STATUS */
                can_sniffer_status_t st;
                can_sniffer_get_status(&st);
                uint8_t out[22];
                out[0] = (uint8_t)((st.running ? 1 : 0) | (st.listen_only ? 2 : 0) | (st.log_to_file ? 4 : 0));
                out[1] = (uint8_t)st.bus;
                wr_le32(&out[2], (uint32_t)st.bitrate);
                wr_le32(&out[6], st.rx_count);
                wr_le32(&out[10], st.dropped_count);
                wr_le32(&out[14], st.ring_used);
                wr_le32(&out[18], st.log_bytes);
                send_hs_resp(send_fn, send_ctx, f.type, f.seq, 0x00, out, sizeof(out));
            } else if (sub == 0x01U && f.payload_len >= 7U) { /* START: [01 bus(0/1/2=both) br(4) flags(1)] */
                uint8_t bsel = f.payload[1];
                uint8_t mask = (bsel == 2U) ? CAN_SNIFFER_BUS_MASK_BOTH
                                            : ((bsel == 1U) ? CAN_SNIFFER_BUS_MASK_CAN1 : CAN_SNIFFER_BUS_MASK_CAN0);
                uint32_t br = rd_le32(&f.payload[2]);
                uint8_t fl = f.payload[6];
                bool lo = (fl & 1U) != 0;
                esp_err_t e = can_sniffer_start_mask(mask, (drv_twai_bitrate_t)br, (drv_twai_bitrate_t)br,
                                                     lo, lo, (fl & 2U) != 0, (fl & 4U) != 0, (fl & 8U) != 0);
                send_hs_resp(send_fn, send_ctx, f.type, f.seq, e == ESP_OK ? 0x00 : 0x02, NULL, 0);
            } else if (sub == 0x02U) { /* STOP */
                can_sniffer_stop();
                send_hs_resp(send_fn, send_ctx, f.type, f.seq, 0x00, NULL, 0);
            } else if (sub == 0x03U) { /* CLEAR_FILTERS */
                can_sniffer_clear_filters();
                send_hs_resp(send_fn, send_ctx, f.type, f.seq, 0x00, NULL, 0);
            } else if (sub == 0x04U && f.payload_len >= 10U) { /* ADD_FILTER: [04 id(4) mask(4) extd(1)] */
                esp_err_t e = can_sniffer_add_filter(rd_le32(&f.payload[1]), rd_le32(&f.payload[5]), f.payload[9] != 0);
                send_hs_resp(send_fn, send_ctx, f.type, f.seq, e == ESP_OK ? 0x00 : 0x06, NULL, 0);
            } else if (sub == 0x05U) { /* POP up to 8 frames from PSRAM ring */
                od_sniff_frame_t frames[8];
                /* Classic record 17 bytes (unchanged); CAN FD record 11 + len bytes (see opendiag.h). */
                uint8_t out[OD_BLE_FRAME_MAX_PAYLOAD - 1U];
                size_t cnt = can_sniffer_pop_frames_fit(frames, 8, sizeof(out) - 1U);
                size_t pos = 0;
                uint8_t emitted = 0U;
                out[pos++] = 0U;
                for (size_t i = 0; i < cnt; i++) {
                    size_t n = od_sniff_record_encode(&frames[i], &out[pos], sizeof(out) - pos);
                    if (n == 0U) break;
                    pos += n;
                    emitted++;
                }
                out[0] = emitted;
                send_hs_resp(send_fn, send_ctx, f.type, f.seq, 0x00, out, pos);
            } else if (sub == 0x06U && f.payload_len >= 5U) { /* READ_LOG chunk: [06 offset(4)] */
                uint8_t chunk[220];
                size_t clen = 0;
                esp_err_t e = can_sniffer_read_log(rd_le32(&f.payload[1]), chunk, sizeof(chunk), &clen);
                send_hs_resp(send_fn, send_ctx, f.type, f.seq, e == ESP_OK ? 0x00 : 0x08, chunk, clen);
            } else if (sub == 0x07U) { /* CLEAR_LOG & RING */
                can_sniffer_clear_ring();
                esp_err_t e = can_sniffer_clear_log();
                send_hs_resp(send_fn, send_ctx, f.type, f.seq, e == ESP_OK ? 0x00 : 0x02, NULL, 0);
            } else {
                send_hs_resp(send_fn, send_ctx, f.type, f.seq, 0x01, NULL, 0);
            }
            break;
        }
        /* --- v0.5: 0x0D Vehicle Pack Manager --- */
        case OD_HS_CMD_PACK_MGR: {
            if (f.payload_len < 1U) { send_hs_resp(send_fn, send_ctx, f.type, f.seq, 0x01, NULL, 0); break; }
            uint8_t sub = f.payload[0];
            if (sub == 0x00U) { /* LIST */
                pack_file_info_t list[8];
                size_t cnt = 0;
                esp_err_t e = pack_mgr_list(list, 8, &cnt);
                char txt[220] = {0};
                size_t pos = 0;
                for (size_t i = 0; i < cnt && pos + 32 < sizeof(txt); i++) {
                    pos += (size_t)snprintf(txt + pos, sizeof(txt) - pos, "%s%s:%lu:%d",
                                            i ? "\n" : "", list[i].name,
                                            (unsigned long)list[i].size_bytes, list[i].loaded ? 1 : 0);
                }
                send_hs_resp(send_fn, send_ctx, f.type, f.seq, e == ESP_OK ? 0x00 : 0x02, (const uint8_t *)txt, pos);
            } else if (sub == 0x01U && f.payload_len >= 10U) { /* UP_BEGIN: [01 size(4) crc32(4) name...] */
                uint32_t sz = rd_le32(&f.payload[1]);
                uint32_t crc = rd_le32(&f.payload[5]);
                char name[PACK_MGR_MAX_NAME_LEN + 1U];
                size_t nl = f.payload_len - 9U;
                if (nl > PACK_MGR_MAX_NAME_LEN) nl = PACK_MGR_MAX_NAME_LEN;
                memcpy(name, &f.payload[9], nl);
                name[nl] = '\0';
                esp_err_t e = pack_mgr_upload_begin(name, sz, crc);
                send_hs_resp(send_fn, send_ctx, f.type, f.seq, e == ESP_OK ? 0x00 : 0x02, NULL, 0);
            } else if (sub == 0x02U && f.payload_len > 5U) { /* UP_CHUNK: [02 offset(4) data...] */
                esp_err_t e = pack_mgr_upload_chunk(rd_le32(&f.payload[1]), &f.payload[5], f.payload_len - 5U);
                send_hs_resp(send_fn, send_ctx, f.type, f.seq, e == ESP_OK ? 0x00 : 0x02, NULL, 0);
            } else if (sub == 0x03U) { /* UP_FINISH */
                esp_err_t e = pack_mgr_upload_finish();
                send_hs_resp(send_fn, send_ctx, f.type, f.seq, e == ESP_OK ? 0x00 : 0x05, NULL, 0);
            } else if (sub == 0x04U && f.payload_len > 1U) { /* LOAD: [04 name...] */
                char name[PACK_MGR_MAX_NAME_LEN + 1U];
                size_t nl = f.payload_len - 1U;
                if (nl > PACK_MGR_MAX_NAME_LEN) nl = PACK_MGR_MAX_NAME_LEN;
                memcpy(name, &f.payload[1], nl); name[nl] = '\0';
                esp_err_t e = pack_mgr_load(name);
                send_hs_resp(send_fn, send_ctx, f.type, f.seq, e == ESP_OK ? 0x00 : 0x08, NULL, 0);
            } else if (sub == 0x05U && f.payload_len > 1U) { /* DELETE: [05 name...] */
                char name[PACK_MGR_MAX_NAME_LEN + 1U];
                size_t nl = f.payload_len - 1U;
                if (nl > PACK_MGR_MAX_NAME_LEN) nl = PACK_MGR_MAX_NAME_LEN;
                memcpy(name, &f.payload[1], nl); name[nl] = '\0';
                esp_err_t e = pack_mgr_delete(name);
                send_hs_resp(send_fn, send_ctx, f.type, f.seq, e == ESP_OK ? 0x00 : 0x08, NULL, 0);
            } else if (sub == 0x06U) { /* AUTO_VIN: [06 (optional 17-char VIN)] */
                char vin_in[18] = {0}, vin_out[18] = {0};
                if (f.payload_len >= 18U) { memcpy(vin_in, &f.payload[1], 17); }
                size_t loaded = 0;
                esp_err_t e = pack_mgr_auto_select_vin(vin_in[0] ? vin_in : NULL, 0, vin_out, &loaded);
                uint8_t out[19];
                out[0] = (uint8_t)loaded;
                memcpy(&out[1], vin_out, 18);
                send_hs_resp(send_fn, send_ctx, f.type, f.seq, e == ESP_OK ? 0x00 : 0x08, out, sizeof(out));
            } else if (sub == 0x07U && f.payload_len > 2U) { /* QUERY_SIGNAL: [07 lang key...] */
                od_lang_t lang = (f.payload[1] <= 2U) ? (od_lang_t)f.payload[1] : OD_LANG_EN;
                char key[32];
                size_t kl = f.payload_len - 2U;
                if (kl > 31U) kl = 31U;
                memcpy(key, &f.payload[2], kl); key[kl] = '\0';
                od_value_t val;
                char name[64] = {0};
                od_err_t e = pack_mgr_query_signal(key, lang, &val, name, sizeof(name));
                if (e == OD_OK) {
                    char out[192];
                    int n = snprintf(out, sizeof(out), "%s=%.3f %s%s%s",
                                     name, val.value, val.unit,
                                     (val.has_enum && val.enum_known) ? " " : "",
                                     (val.has_enum && val.enum_known) ? val.text : "");
                    send_hs_resp(send_fn, send_ctx, f.type, f.seq, 0x00, (const uint8_t *)out, n > 0 ? (size_t)n : 0);
                } else {
                    send_hs_resp(send_fn, send_ctx, f.type, f.seq, (uint8_t)(-e), NULL, 0);
                }
            } else if (sub == 0x08U && f.payload_len > 2U) { /* LOOKUP_DTC: [08 lang code...] */
                od_lang_t lang = (f.payload[1] <= 2U) ? (od_lang_t)f.payload[1] : OD_LANG_EN;
                char code[12];
                size_t cl = f.payload_len - 2U;
                if (cl > 11U) cl = 11U;
                memcpy(code, &f.payload[2], cl); code[cl] = '\0';
                char txt[128] = {0};
                od_err_t e = pack_mgr_lookup_dtc(code, lang, txt, sizeof(txt));
                send_hs_resp(send_fn, send_ctx, f.type, f.seq, e == OD_OK ? 0x00 : 0x08,
                             (const uint8_t *)txt, strlen(txt));
            } else {
                send_hs_resp(send_fn, send_ctx, f.type, f.seq, 0x01, NULL, 0);
            }
            break;
        }
        /* --- v0.5: 0x0E OBD Mode 02 / Mode 06 --- */
        case OD_HS_CMD_OBD_EXT: {
            if (f.payload_len < 2U) { send_hs_resp(send_fn, send_ctx, f.type, f.seq, 0x01, NULL, 0); break; }
            uint8_t sub = f.payload[0];
            if (sub == 0x02U && f.payload_len >= 3U) { /* Mode 02: [02 pid frame] */
                uint8_t raw[32]; size_t rlen = 0; float val = 0.0f;
                od_err_t e = obd_mode02_query_pid(f.payload[1], f.payload[2], &val, raw, sizeof(raw), &rlen);
                send_hs_resp(send_fn, send_ctx, f.type, f.seq, e == OD_OK ? 0x00 : (uint8_t)(-e), raw, rlen);
            } else if (sub == 0x06U) { /* Mode 06: [06 mid] */
                od_obd_mode06_record_t recs[12]; size_t cnt = 0;
                od_err_t e = obd_mode06_query_mid(f.payload[1], recs, 12, &cnt);
                uint8_t out[192]; size_t pos = 0;
                out[pos++] = (uint8_t)cnt;
                for (size_t i = 0; i < cnt && pos + 10U <= sizeof(out); i++) {
                    out[pos++] = recs[i].mid;
                    out[pos++] = recs[i].tid;
                    out[pos++] = recs[i].uasid;
                    out[pos++] = recs[i].passed ? 1 : 0;
                    wr_le16(&out[pos], recs[i].raw_val); pos += 2;
                    wr_le16(&out[pos], recs[i].raw_min); pos += 2;
                    wr_le16(&out[pos], recs[i].raw_max); pos += 2;
                }
                send_hs_resp(send_fn, send_ctx, f.type, f.seq, e == OD_OK ? 0x00 : (uint8_t)(-e), out, pos);
            } else {
                send_hs_resp(send_fn, send_ctx, f.type, f.seq, 0x01, NULL, 0);
            }
            break;
        }
        /* --- v0.5: 0x0F UDS Control (0x10 Session, 0x3E TP, 0x27 SecAccess, 0x11 Reset) --- */
        case OD_HS_CMD_UDS_CTRL: {
            if (f.payload_len < 1U) { send_hs_resp(send_fn, send_ctx, f.type, f.seq, 0x01, NULL, 0); break; }
            uint8_t sub = f.payload[0];
            uint8_t nrc = 0;
            if (sub == 0x10U && f.payload_len >= 2U) {
                uint16_t p2 = 0, p2s = 0;
                od_err_t e = uds_session_control(f.payload[1], &p2, &p2s, &nrc);
                uint8_t out[6] = { f.payload[1], nrc, 0, 0, 0, 0 };
                wr_le16(&out[2], p2); wr_le16(&out[4], p2s);
                send_hs_resp(send_fn, send_ctx, f.type, f.seq, e == OD_OK ? 0x00 : (uint8_t)(-e), out, sizeof(out));
            } else if (sub == 0x3EU) {
                bool spr = (f.payload_len >= 2U && f.payload[1] != 0U);
                od_err_t e = uds_tester_present(spr, &nrc);
                send_hs_resp(send_fn, send_ctx, f.type, f.seq, e == OD_OK ? 0x00 : (uint8_t)(-e), &nrc, 1);
            } else if (sub == 0x27U && f.payload_len >= 3U) {
                uint8_t action = f.payload[1]; /* 1=req_seed, 2=send_key, 3=unlock_with_algo */
                uint8_t level  = f.payload[2];
                if (action == 1U) {
                    uint8_t seed[32]; size_t slen = 0;
                    od_err_t e = uds_security_access_request_seed(level, NULL, 0, seed, sizeof(seed), &slen, &nrc);
                    uint8_t out[33]; out[0] = nrc;
                    if (slen > 0) memcpy(&out[1], seed, slen);
                    send_hs_resp(send_fn, send_ctx, f.type, f.seq, e == OD_OK ? 0x00 : (uint8_t)(-e), out, 1 + slen);
                } else if (action == 2U && f.payload_len > 3U) {
                    od_err_t e = uds_security_access_send_key(level, &f.payload[3], f.payload_len - 3U, &nrc);
                    send_hs_resp(send_fn, send_ctx, f.type, f.seq, e == OD_OK ? 0x00 : (uint8_t)(-e), &nrc, 1);
                } else if (action == 3U && f.payload_len > 3U) {
                    char algo[24];
                    size_t al = f.payload_len - 3U; if (al > 23U) al = 23U;
                    memcpy(algo, &f.payload[3], al); algo[al] = '\0';
                    od_err_t e = uds_security_access_unlock(level, algo, NULL, 0, &nrc);
                    send_hs_resp(send_fn, send_ctx, f.type, f.seq, e == OD_OK ? 0x00 : (uint8_t)(-e), &nrc, 1);
                } else {
                    send_hs_resp(send_fn, send_ctx, f.type, f.seq, 0x01, NULL, 0);
                }
            } else if (sub == 0x11U && f.payload_len >= 2U) {
                od_err_t e = uds_ecu_reset(f.payload[1], &nrc);
                send_hs_resp(send_fn, send_ctx, f.type, f.seq, e == OD_OK ? 0x00 : (uint8_t)(-e), &nrc, 1);
            } else {
                send_hs_resp(send_fn, send_ctx, f.type, f.seq, 0x01, NULL, 0);
            }
            break;
        }
        /* --- v0.5: 0x10 Anti-Drain Sleep Config (NVS) --- */
        case OD_HS_CMD_SLEEP_CFG: {
            drv_power_sleep_cfg_t cfg;
            drv_power_get_sleep_cfg(&cfg);
            esp_err_t e = ESP_OK;
            if (f.payload_len >= 11U) {
                cfg.ign_off_idle_sec = rd_le16(&f.payload[0]);
                cfg.ign_off_vbat_mv  = rd_le16(&f.payload[2]);
                cfg.wake_vbat_mv     = rd_le16(&f.payload[4]);
                cfg.cutoff_vbat_mv   = rd_le16(&f.payload[6]);
                cfg.wake_poll_sec    = rd_le16(&f.payload[8]);
                cfg.sleep_mode       = f.payload[10];
                e = drv_power_save_sleep_cfg(&cfg);
            }
            uint8_t out[11];
            wr_le16(&out[0], cfg.ign_off_idle_sec);
            wr_le16(&out[2], cfg.ign_off_vbat_mv);
            wr_le16(&out[4], cfg.wake_vbat_mv);
            wr_le16(&out[6], cfg.cutoff_vbat_mv);
            wr_le16(&out[8], cfg.wake_poll_sec);
            out[10] = cfg.sleep_mode;
            send_hs_resp(send_fn, send_ctx, f.type, f.seq, e == ESP_OK ? 0x00 : 0x01, out, sizeof(out));
            break;
        }
        /* --- v0.5: 0x11 Write/Actuation Permission Auth (ATECC608B Challenge-Response) --- */
        case OD_HS_CMD_WRITE_AUTH: {
            if (f.payload_len == 0U) {
                /* Query remaining ms */
                uint32_t rem = auth_write_remaining_ms();
                uint8_t out[5]; out[0] = auth_write_is_granted() ? 1 : 0;
                wr_le32(&out[1], rem);
                send_hs_resp(send_fn, send_ctx, f.type, f.seq, 0x00, out, sizeof(out));
            } else if (f.payload_len == 1U && f.payload[0] == 0x00U) {
                /* Explicit revoke */
                auth_write_revoke();
                send_hs_resp(send_fn, send_ctx, f.type, f.seq, 0x00, NULL, 0);
            } else if (f.payload_len >= 36U) {
                /* [ttl_ms(4) response(32..64)] */
                uint32_t ttl = rd_le32(&f.payload[0]);
                bool granted = false;
                esp_err_t e = auth_write_authenticate(&f.payload[4], f.payload_len - 4U, ttl, &granted);
                uint32_t rem = auth_write_remaining_ms();
                uint8_t out[5]; out[0] = granted ? 1 : 0; wr_le32(&out[1], rem);
                send_hs_resp(send_fn, send_ctx, f.type, f.seq, (e == ESP_OK && granted) ? 0x00 : 0x09, out, sizeof(out));
            } else {
                send_hs_resp(send_fn, send_ctx, f.type, f.seq, 0x01, NULL, 0);
            }
            break;
        }
        default:
            send_hs_resp(send_fn, send_ctx, f.type, f.seq, 0xFE, NULL, 0);
            break;
    }
}
