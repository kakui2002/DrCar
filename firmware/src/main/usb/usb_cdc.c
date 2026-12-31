/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * OpenDIAG Firmware v0.8 — Native USB CDC Virtual Serial (IO19/IO20)
 * Authors: 郭知秋, Grok Bot
 */

#include "usb_cdc.h"
#include "driver/usb_serial_jtag.h"
#include "services/cmd_dispatcher.h"
#include "services/can_sniffer.h"
#include "services/uds_service.h"
#include "drivers/drv_twai.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <ctype.h>
#include <stdio.h>
#include <string.h>

static const char *TAG = "usb_cdc";

static volatile usb_cdc_mode_t s_mode = USB_CDC_MODE_ELM327;
static bool                    s_slcan_ts = false;
static drv_twai_bitrate_t      s_slcan_br = DRV_TWAI_BITRATE_500K;
static SemaphoreHandle_t       s_tx_lock;
static od_elm_ctx_t            s_usb_elm;
static bool                    s_installed;

static void usb_write_bytes(const uint8_t *data, size_t len)
{
    if (!s_installed || !data || len == 0U || !usb_serial_jtag_is_connected()) return;
    if (s_tx_lock && xSemaphoreTake(s_tx_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        usb_serial_jtag_write_bytes(data, len, pdMS_TO_TICKS(50));
        xSemaphoreGive(s_tx_lock);
    }
}

static void usb_cmd_send_cb(const uint8_t *data, size_t len, void *ctx)
{
    (void)ctx;
    usb_write_bytes(data, len);
}

static void usb_sniffer_cb(const od_sniff_frame_t *frame, void *ctx)
{
    (void)ctx;
    if (!frame || !usb_serial_jtag_is_connected()) return;

    if (s_mode == USB_CDC_MODE_GVRET) {
        uint8_t gv[80];
        size_t n = od_gvret_encode_any_frame(frame, gv, sizeof(gv));
        if (n > 0U) usb_write_bytes(gv, n);
    } else if (s_mode == USB_CDC_MODE_SLCAN) {
        char sl[160];
        size_t n = od_slcan_format_frame(frame, s_slcan_ts, sl, sizeof(sl));
        if (n > 0U) usb_write_bytes((const uint8_t *)sl, n);
    } else if (s_mode == USB_CDC_MODE_BINARY) {
        uint8_t pl[11 + OD_SNIFF_MAX_DATA];
        size_t plen = od_sniff_record_encode(frame, pl, sizeof(pl));
        if (plen == 0U) return;
        uint8_t wire[OD_BLE_FRAME_MAX_WIRE];
        size_t wlen = od_ble_frame_encode(OD_HS_EVT_SNIFF_FRAME, 0, pl, (uint16_t)plen, wire, sizeof(wire));
        if (wlen > 0U) usb_write_bytes(wire, wlen);
    }
}

static void handle_slcan_line(const char *line)
{
    if (!line || !line[0]) return;
    if (strcmp(line, "+++") == 0) {
        can_sniffer_stop();
        s_mode = USB_CDC_MODE_ELM327;
        const char *msg = "OK\r\n>";
        usb_write_bytes((const uint8_t *)msg, strlen(msg));
        return;
    }
    const char *ack = "\r";
    const char *nak = "\a";
    switch (line[0]) {
        case 'S': /* Set bitrate S4=125k, S5=250k, S6=500k, S8=1M */
            if (line[1] == '4')      { s_slcan_br = DRV_TWAI_BITRATE_125K; usb_write_bytes((const uint8_t *)ack, 1); }
            else if (line[1] == '5') { s_slcan_br = DRV_TWAI_BITRATE_250K; usb_write_bytes((const uint8_t *)ack, 1); }
            else if (line[1] == '6') { s_slcan_br = DRV_TWAI_BITRATE_500K; usb_write_bytes((const uint8_t *)ack, 1); }
            else if (line[1] == '8') { s_slcan_br = DRV_TWAI_BITRATE_1M;   usb_write_bytes((const uint8_t *)ack, 1); }
            else                     { usb_write_bytes((const uint8_t *)nak, 1); }
            break;
        case 'O': /* Open normal */
            (void)can_sniffer_start(OD_CAN_BUS0, s_slcan_br, false, false, false, true);
            usb_write_bytes((const uint8_t *)ack, 1);
            break;
        case 'L': /* Open listen-only */
            (void)can_sniffer_start(OD_CAN_BUS0, s_slcan_br, true, false, false, true);
            usb_write_bytes((const uint8_t *)ack, 1);
            break;
        case 'C': /* Close */
            can_sniffer_stop();
            usb_write_bytes((const uint8_t *)ack, 1);
            break;
        case 'V': {
            const char *v = "V0500\r";
            usb_write_bytes((const uint8_t *)v, strlen(v));
            break;
        }
        case 'N': {
            const char *n = "NOD05\r";
            usb_write_bytes((const uint8_t *)n, strlen(n));
            break;
        }
        case 'Z':
            s_slcan_ts = (line[1] == '1');
            usb_write_bytes((const uint8_t *)ack, 1);
            break;
        case 't': case 'T': case 'r': case 'R': case 'd': case 'D': case 'b': case 'B': {
            od_sniff_frame_t sf;
            if (od_slcan_parse_frame(line, &sf) == OD_OK && !drv_twai_is_listen_only()) {
                drv_twai_frame_t tf = { .id = sf.id, .extd = sf.extd, .rtr = sf.rtr, .dlc = sf.dlc,
                                        .len = sf.len, .fd = sf.fd, .brs = sf.brs };
                memcpy(tf.data, sf.data, sf.fd ? sizeof(tf.data) : 8U);
                esp_err_t e = drv_twai_send(&tf, 50);
                const char *ok = sf.fd ? (sf.brs ? (sf.extd ? "B\r" : "b\r") : (sf.extd ? "D\r" : "d\r")) : (sf.extd ? "Z\r" : "z\r");
                usb_write_bytes((const uint8_t *)(e == ESP_OK ? ok : nak), e == ESP_OK ? 2 : 1);
            } else {
                usb_write_bytes((const uint8_t *)nak, 1);
            }
            break;
        }
        default:
            usb_write_bytes((const uint8_t *)nak, 1);
            break;
    }
}

static void handle_gvret_cmd(uint8_t cmd, const uint8_t *args, size_t arg_len)
{
    uint8_t resp[16];
    switch (cmd) {
        case OD_GVRET_CMD_TIME_SYNC: {
            size_t n = od_gvret_encode_time_sync((uint32_t)(esp_timer_get_time() & 0xFFFFFFFFULL), resp);
            usb_write_bytes(resp, n);
            break;
        }
        case OD_GVRET_CMD_GET_CANBUS: {
            drv_twai_status_t st0, st1;
            drv_twai_bus_get_status(OD_CAN_BUS0, &st0);
            drv_twai_bus_get_status(OD_CAN_BUS1, &st1);
            size_t n = od_gvret_encode_canbus_params(
                st0.ready, (uint32_t)st0.bitrate, drv_twai_bus_is_listen_only(OD_CAN_BUS0),
                st1.ready, (uint32_t)st1.bitrate, drv_twai_bus_is_listen_only(OD_CAN_BUS1),
                resp);
            usb_write_bytes(resp, n);
            break;
        }
        case OD_GVRET_CMD_GET_DEVINFO: {
            size_t n = od_gvret_encode_devinfo(500U, resp);
            usb_write_bytes(resp, n);
            break;
        }
        case OD_GVRET_CMD_KEEPALIVE: {
            size_t n = od_gvret_encode_keepalive(resp);
            usb_write_bytes(resp, n);
            break;
        }
        case OD_GVRET_CMD_GET_NUMBUSES: {
            resp[0] = OD_GVRET_SYNC_BYTE;
            resp[1] = OD_GVRET_CMD_GET_NUMBUSES;
            resp[2] = 2U; /* CAN0 (TWAI) + CAN1 (MCP2518FD) simultaneous */
            usb_write_bytes(resp, 3);
            break;
        }
        case OD_GVRET_CMD_SETUP_CANBUS: {
            if (arg_len >= 8U) {
                uint32_t c0_cfg = (uint32_t)args[0] | ((uint32_t)args[1] << 8) |
                                  ((uint32_t)args[2] << 16) | ((uint32_t)args[3] << 24);
                uint32_t c1_cfg = (uint32_t)args[4] | ((uint32_t)args[5] << 8) |
                                  ((uint32_t)args[6] << 16) | ((uint32_t)args[7] << 24);
                bool en0 = (c0_cfg & 0x80000000U) != 0U;
                bool en1 = (c1_cfg & 0x80000000U) != 0U;
                bool listen0 = (c0_cfg & 0x40000000U) != 0U;
                bool listen1 = (c1_cfg & 0x40000000U) != 0U;
                uint32_t b0 = c0_cfg & 0x1FFFFFFFU;
                uint32_t b1 = c1_cfg & 0x1FFFFFFFU;
                drv_twai_bitrate_t br0 = (b0 == 125000U || b0 == 250000U || b0 == 500000U || b0 == 1000000U)
                                         ? (drv_twai_bitrate_t)b0 : DRV_TWAI_BITRATE_500K;
                drv_twai_bitrate_t br1 = (b1 == 125000U || b1 == 250000U || b1 == 500000U || b1 == 1000000U)
                                         ? (drv_twai_bitrate_t)b1 : DRV_TWAI_BITRATE_500K;
                uint8_t mask = (uint8_t)((en0 ? CAN_SNIFFER_BUS_MASK_CAN0 : 0U) |
                                         (en1 ? CAN_SNIFFER_BUS_MASK_CAN1 : 0U));
                if (mask != 0U) {
                    (void)can_sniffer_start_mask(mask, br0, br1, listen0, listen1, false, false, true);
                } else {
                    can_sniffer_stop();
                }
            }
            break;
        }
        case OD_GVRET_CMD_BUILD_CAN_FD: {
            /* FD TX from host: id[4] (bit31 ext), bus, length (bits 0-6) | BRS (bit 7), data[length], trailer */
            if (arg_len >= 6U) {
                od_can_bus_t bus = (args[4] == 1U) ? OD_CAN_BUS1 : OD_CAN_BUS0;
                uint8_t len = args[5] & 0x7FU;
                if (len <= 64U && arg_len >= (size_t)(6U + len) && !drv_twai_bus_is_listen_only(bus)) {
                    uint32_t id = (uint32_t)args[0] | ((uint32_t)args[1] << 8) |
                                  ((uint32_t)args[2] << 16) | ((uint32_t)args[3] << 24);
                    drv_twai_frame_t tf = {
                        .id = id & 0x1FFFFFFFU,
                        .extd = (id & 0x80000000U) != 0U,
                        .dlc = od_can_len_to_dlc(len),
                        .len = len,
                        .fd = true,
                        .brs = (args[5] & 0x80U) != 0U,
                    };
                    if (len == 0U) tf.dlc = 0U;
                    memcpy(tf.data, &args[6], len);
                    (void)drv_twai_bus_send(bus, &tf, 50);
                }
            }
            break;
        }
        case OD_GVRET_CMD_BUILD_CAN: {
            if (arg_len >= 6U) {
                od_can_bus_t bus = (args[4] == 1U) ? OD_CAN_BUS1 : OD_CAN_BUS0;
                if (!drv_twai_bus_is_listen_only(bus)) {
                    uint32_t id = (uint32_t)args[0] | ((uint32_t)args[1] << 8) |
                                  ((uint32_t)args[2] << 16) | ((uint32_t)args[3] << 24);
                    uint8_t dlc = args[5] & 0x0FU;
                    if (dlc > 8U) dlc = 8U;
                    if (arg_len >= (size_t)(6U + dlc)) {
                        drv_twai_frame_t tf = {
                            .id = id & 0x1FFFFFFFU,
                            .extd = (id & 0x80000000U) != 0U,
                            .rtr = false,
                            .dlc = dlc,
                        };
                        memcpy(tf.data, &args[6], dlc);
                        (void)drv_twai_bus_send(bus, &tf, 50);
                    }
                }
            }
            break;
        }
        default:
            break;
    }
}

static bool handle_atusb_mode_cmd(const char *line)
{
    char up[32];
    size_t n = 0;
    for (size_t i = 0; line[i] && n < sizeof(up) - 1U; i++) {
        unsigned char c = (unsigned char)line[i];
        if (c == ' ' || c == '\t' || c == '\r' || c == '\n') continue;
        up[n++] = (char)toupper(c);
    }
    up[n] = '\0';
    if (strncmp(up, "ATUSB", 5) != 0) return false;
    const char *arg = up + 5;
    const char *reply = "OK\r\n>";
    if (strcmp(arg, "ELM") == 0) {
        can_sniffer_stop();
        s_mode = USB_CDC_MODE_ELM327;
    } else if (strcmp(arg, "BIN") == 0) {
        s_mode = USB_CDC_MODE_BINARY;
        reply = "OK BIN\r\n";
    } else if (strcmp(arg, "GVRET") == 0) {
        s_mode = USB_CDC_MODE_GVRET;
        (void)can_sniffer_start_mask(CAN_SNIFFER_BUS_MASK_BOTH, DRV_TWAI_BITRATE_500K, DRV_TWAI_BITRATE_500K, true, true, false, false, true);
        reply = "OK GVRET\r\n";
    } else if (strcmp(arg, "SLCAN") == 0) {
        s_mode = USB_CDC_MODE_SLCAN;
        reply = "OK SLCAN\r";
    } else {
        reply = "USB: ELM|BIN|GVRET|SLCAN\r\n>";
    }
    usb_write_bytes((const uint8_t *)reply, strlen(reply));
    return true;
}

static void usb_cdc_task(void *arg)
{
    (void)arg;
    uint8_t rx[128];
    char    line_buf[96];
    size_t  line_len = 0U;

    /* Binary frame reassembly buffer */
    uint8_t bin_buf[OD_BLE_FRAME_MAX_WIRE];
    size_t  bin_len = 0U;

    /* GVRET parser state */
    bool    gv_sync = false;
    uint8_t gv_cmd  = 0U;
    uint8_t gv_args[80];
    size_t  gv_arg_len = 0U;
    size_t  gv_expect  = 0U;
    uint8_t e7_count   = 0U;
    bool    was_conn   = false;

    for (;;) {
        bool conn = usb_serial_jtag_is_connected();
        if (was_conn && !conn) {
            /* Revoke write permission & stop UDS keep-alive on USB disconnect */
            uds_on_disconnect();
            if (s_mode == USB_CDC_MODE_GVRET || s_mode == USB_CDC_MODE_SLCAN) {
                can_sniffer_stop();
            }
            s_mode = USB_CDC_MODE_ELM327;
            line_len = 0; bin_len = 0; gv_sync = false; e7_count = 0;
        }
        was_conn = conn;

        int n = usb_serial_jtag_read_bytes(rx, sizeof(rx), pdMS_TO_TICKS(50));
        if (n <= 0) continue;

        for (int i = 0; i < n; i++) {
            uint8_t b = rx[i];

            /* SavvyCAN auto-detect: two consecutive 0xE7 bytes enter GVRET binary mode */
            if (b == OD_GVRET_ENTER_BINARY && s_mode != USB_CDC_MODE_BINARY) {
                if (++e7_count >= 2U) {
                    e7_count = 0U;
                    s_mode = USB_CDC_MODE_GVRET;
                    gv_sync = false;
                    (void)can_sniffer_start(OD_CAN_BUS0, DRV_TWAI_BITRATE_500K, true, false, false, true);
                    continue;
                }
                continue;
            } else {
                e7_count = 0U;
            }

            if (s_mode == USB_CDC_MODE_ELM327) {
                if (b == '\r' || b == '\n') {
                    if (line_len > 0U || b == '\r') {
                        line_buf[line_len] = '\0';
                        if (!handle_atusb_mode_cmd(line_buf)) {
                            char out[256];
                            size_t olen = cmd_elm_process_line(&s_usb_elm, line_buf, out, sizeof(out));
                            if (olen > 0U) usb_write_bytes((const uint8_t *)out, olen);
                        }
                        line_len = 0U;
                    }
                } else if (line_len < sizeof(line_buf) - 1U) {
                    line_buf[line_len++] = (char)b;
                }
            } else if (s_mode == USB_CDC_MODE_SLCAN) {
                if (b == '\r' || b == '\n') {
                    line_buf[line_len] = '\0';
                    handle_slcan_line(line_buf);
                    line_len = 0U;
                } else if (line_len < sizeof(line_buf) - 1U) {
                    line_buf[line_len++] = (char)b;
                }
            } else if (s_mode == USB_CDC_MODE_BINARY) {
                if (bin_len < sizeof(bin_buf)) bin_buf[bin_len++] = b;
                if (bin_len >= 2U) {
                    uint16_t plen = (uint16_t)((uint16_t)bin_buf[0] | ((uint16_t)bin_buf[1] << 8));
                    if (plen > OD_BLE_FRAME_MAX_PAYLOAD) {
                        bin_len = 0U; /* Invalid length: resync */
                    } else {
                        size_t need = (size_t)OD_BLE_FRAME_OVERHEAD + plen;
                        if (bin_len >= need) {
                            cmd_hs_dispatch(bin_buf, need, usb_cmd_send_cb, NULL);
                            bin_len = 0U;
                        }
                    }
                }
            } else if (s_mode == USB_CDC_MODE_GVRET) {
                if (!gv_sync) {
                    if (b == OD_GVRET_SYNC_BYTE) {
                        gv_sync = true;
                        gv_arg_len = 0U;
                        gv_expect = 0U;
                        gv_cmd = 0xFFU;
                    }
                } else if (gv_cmd == 0xFFU) {
                    gv_cmd = b;
                    if (gv_cmd == OD_GVRET_CMD_SETUP_CANBUS) gv_expect = 8U;
                    else if (gv_cmd == OD_GVRET_CMD_BUILD_CAN) gv_expect = 14U; /* max */
                    else if (gv_cmd == OD_GVRET_CMD_BUILD_CAN_FD) gv_expect = 6U + 64U + 1U; /* max */
                    else gv_expect = 0U;
                    if (gv_expect == 0U) {
                        handle_gvret_cmd(gv_cmd, NULL, 0U);
                        gv_sync = false;
                    }
                } else {
                    if (gv_arg_len < sizeof(gv_args)) gv_args[gv_arg_len++] = b;
                    if (gv_cmd == OD_GVRET_CMD_BUILD_CAN && gv_arg_len == 6U) {
                        uint8_t dlc = gv_args[5] & 0x0FU;
                        if (dlc > 8U) dlc = 8U;
                        gv_expect = 6U + dlc + 1U;
                    }
                    if (gv_cmd == OD_GVRET_CMD_BUILD_CAN_FD && gv_arg_len == 6U) {
                        uint8_t len = gv_args[5] & 0x7FU;
                        if (len > 64U) len = 64U;
                        gv_expect = 6U + len + 1U;
                    }
                    if (gv_arg_len >= gv_expect) {
                        handle_gvret_cmd(gv_cmd, gv_args, gv_arg_len);
                        gv_sync = false;
                    }
                }
            }
        }
    }
}

esp_err_t usb_cdc_init(void)
{
    if (s_installed) return ESP_OK;
    cmd_elm_ctx_init(&s_usb_elm);
    s_tx_lock = xSemaphoreCreateMutex();
    if (!s_tx_lock) return ESP_ERR_NO_MEM;

    usb_serial_jtag_driver_config_t cfg = {
        .tx_buffer_size = 1024,
        .rx_buffer_size = 1024,
    };
    esp_err_t err = usb_serial_jtag_driver_install(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "USB Serial/JTAG CDC install failed: %s", esp_err_to_name(err));
        return err;
    }
    s_installed = true;
    can_sniffer_set_usb_cb(usb_sniffer_cb, NULL);
    xTaskCreate(usb_cdc_task, "usb_cdc", 4096, NULL, 4, NULL);
    ESP_LOGI(TAG, "Native USB CDC (IO19/IO20) ready: ELM327 / Binary / GVRET / SLCAN");
    return ESP_OK;
}

bool usb_cdc_is_connected(void)
{
    return s_installed && usb_serial_jtag_is_connected();
}

usb_cdc_mode_t usb_cdc_get_mode(void)
{
    return s_mode;
}

void usb_cdc_set_mode(usb_cdc_mode_t mode)
{
    s_mode = mode;
}
