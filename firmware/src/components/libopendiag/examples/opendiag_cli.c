/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Written from scratch by 郭知秋, Grok Bot
 *
 * Host CLI example demonstrating libopendiag:
 *  - Simulates an ELM327 session (AndrOBD / Car Scanner style commands)
 *  - Decodes OBD PID 0x0C (Engine RPM)
 *  - Encodes & verifies a Custom High-Speed BLE binary frame
 */

#include "opendiag.h"
#include <stdio.h>
#include <string.h>

static od_err_t sim_obd_exchange(void *ctx, const uint8_t *req, size_t req_len,
                                 uint8_t *resp, size_t max_resp, size_t *resp_len)
{
    (void)ctx; (void)max_resp;
    if (req_len == 2 && req[0] == 0x01 && req[1] == 0x00) {
        const uint8_t r[6] = { 0x41, 0x00, 0xBE, 0x3F, 0xA8, 0x13 };
        memcpy(resp, r, 6); *resp_len = 6; return OD_OK;
    }
    if (req_len == 2 && req[0] == 0x01 && req[1] == 0x0C) {
        const uint8_t r[4] = { 0x41, 0x0C, 0x0B, 0xB8 };
        memcpy(resp, r, 4); *resp_len = 4; return OD_OK;
    }
    if (req_len == 1 && req[0] == 0x03) {
        const uint8_t r[6] = { 0x43, 0x02, 0x03, 0x00, 0xC1, 0x00 };
        memcpy(resp, r, 6); *resp_len = 6; return OD_OK;
    }
    return OD_ERR_NO_DATA;
}

static uint32_t sim_vbat(void *ctx) { (void)ctx; return 12800U; }

int main(void)
{
    printf("=== OpenDIAG libopendiag CLI Demo (v%u.%u.%u) ===\n",
           (unsigned)(od_api_version() >> 16),
           (unsigned)((od_api_version() >> 8) & 0xFFU),
           (unsigned)(od_api_version() & 0xFFU));

    od_elm_hooks_t hooks = {
        .obd_exchange = sim_obd_exchange,
        .read_vbat_mv = sim_vbat,
    };
    od_elm_ctx_t elm;
    od_elm_init(&elm, &hooks);

    const char *cmds[] = { "ATZ", "ATE0", "ATSP6", "ATDP", "ATRV", "0100", "010C", "03" };
    char out[128];
    for (size_t i = 0; i < sizeof(cmds) / sizeof(cmds[0]); i++) {
        od_elm_process_line(&elm, cmds[i], out, sizeof(out));
        printf("CMD: %-6s -> ", cmds[i]);
        for (size_t j = 0; out[j]; j++) {
            if (out[j] == '\r') printf("\\r");
            else putchar(out[j]);
        }
        printf("\n");
    }

    float rpm = 0.0f;
    uint8_t rpm_bytes[2] = { 0x0B, 0xB8 };
    if (od_pid_convert(0x0C, rpm_bytes, 2, &rpm) == OD_OK) {
        const od_pid_info_t *info = od_pid_lookup(0x0C);
        printf("Decoded PID 0x0C (%s): %.1f %s\n", info->name, rpm, info->unit);
    }

    uint8_t wire[OD_BLE_FRAME_MAX_WIRE];
    uint8_t ping_payload[2] = { 0x01, 0x0C };
    size_t wlen = od_ble_frame_encode(OD_HS_CMD_OBD_REQ, 1, ping_payload, 2, wire, sizeof(wire));
    od_ble_frame_t decoded;
    if (od_ble_frame_decode(wire, wlen, &decoded)) {
        printf("BLE Binary Frame OK: wire=%uB type=0x%02X seq=%u payload_len=%u\n",
               (unsigned)wlen, decoded.type, decoded.seq, decoded.payload_len);
    }
    return 0;
}
