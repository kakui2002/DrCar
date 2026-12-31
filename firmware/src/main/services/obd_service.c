/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Written by 郭知秋, Grok Bot (thin wrapper over libopendiag + proto_manager)
 */

#include "obd_service.h"
#include "protocols/proto_manager.h"
#include <string.h>

od_err_t obd_mode01_query(uint8_t pid, uint8_t *out_data, size_t max_len, size_t *out_len)
{
    if (!out_data || !out_len) return OD_ERR_INVALID_ARG;
    uint8_t req[2] = { 0x01, pid };
    uint8_t resp[64];
    size_t rlen = 0;
    od_err_t err = proto_manager_exchange(req, sizeof(req), resp, sizeof(resp), &rlen, 500);
    if (err != OD_OK) return err;
    if (rlen < 2 || resp[0] != 0x41 || resp[1] != pid) return OD_ERR_PROTOCOL;
    size_t dlen = rlen - 2;
    if (dlen > max_len) return OD_ERR_OVERFLOW;
    memcpy(out_data, &resp[2], dlen);
    *out_len = dlen;
    return OD_OK;
}

od_err_t obd_mode01_supported_pids(uint8_t base_pid, uint32_t *out_bitmap)
{
    if (!out_bitmap || (base_pid & 0x1F) != 0) return OD_ERR_INVALID_ARG;
    uint8_t req[2] = { 0x01, base_pid };
    uint8_t resp[16];
    size_t rlen = 0;
    od_err_t err = proto_manager_exchange(req, sizeof(req), resp, sizeof(resp), &rlen, 500);
    if (err != OD_OK) return err;
    return od_obd_parse_pid_bitmap(resp, rlen, base_pid, out_bitmap);
}

od_err_t obd_read_dtcs(uint8_t mode, od_dtc_t *out_dtcs, size_t max_dtcs, size_t *out_count)
{
    if (!out_dtcs || !out_count || (mode != 0x03 && mode != 0x07 && mode != 0x0A)) {
        return OD_ERR_INVALID_ARG;
    }
    *out_count = 0;
    uint8_t req[1] = { mode };
    uint8_t resp[256];
    size_t rlen = 0;
    od_err_t err = proto_manager_exchange(req, sizeof(req), resp, sizeof(resp), &rlen, 1000);
    if (err != OD_OK) return err;
    if (rlen < 1 || resp[0] != (uint8_t)(mode + 0x40)) return OD_ERR_PROTOCOL;

    od_protocol_t p = proto_manager_get_active();
    bool is_can = (p == OD_PROTO_ISO15765_11B_500K || p == OD_PROTO_ISO15765_29B_500K ||
                   p == OD_PROTO_ISO15765_11B_250K || p == OD_PROTO_ISO15765_29B_250K);
    *out_count = od_dtc_parse_response(resp, rlen, is_can, out_dtcs, max_dtcs);
    return OD_OK;
}

od_err_t obd_mode04_clear_dtcs(bool app_confirmed)
{
    if (!app_confirmed) return OD_ERR_UNAUTHORIZED;
    uint8_t req[1] = { 0x04 };
    uint8_t resp[16];
    size_t rlen = 0;
    od_err_t err = proto_manager_exchange(req, sizeof(req), resp, sizeof(resp), &rlen, 1000);
    if (err != OD_OK) return err;
    return (rlen >= 1 && resp[0] == 0x44) ? OD_OK : OD_ERR_PROTOCOL;
}

od_err_t obd_mode09_read_vin(char out_vin[18])
{
    if (!out_vin) return OD_ERR_INVALID_ARG;
    uint8_t req[2] = { 0x09, 0x02 };
    uint8_t resp[64];
    size_t rlen = 0;
    od_err_t err = proto_manager_exchange(req, sizeof(req), resp, sizeof(resp), &rlen, 1500);
    if (err != OD_OK) return err;
    return od_obd_parse_vin(resp, rlen, out_vin);
}

od_err_t obd_mode02_read_dtc(uint8_t frame_num, od_dtc_t *out_dtc)
{
    if (!out_dtc) return OD_ERR_INVALID_ARG;
    uint8_t req[3];
    od_obd_encode_mode02(0x02U, frame_num, req);
    uint8_t resp[32];
    size_t rlen = 0;
    od_err_t err = proto_manager_exchange(req, sizeof(req), resp, sizeof(resp), &rlen, 1000);
    if (err != OD_OK) return err;
    uint8_t got_frame = 0;
    return od_obd_decode_mode02_dtc(resp, rlen, &got_frame, out_dtc);
}

od_err_t obd_mode02_query_pid(uint8_t pid, uint8_t frame_num, float *out_value,
                              uint8_t *out_raw, size_t max_raw, size_t *out_raw_len)
{
    uint8_t req[3];
    od_obd_encode_mode02(pid, frame_num, req);
    uint8_t resp[32];
    size_t rlen = 0;
    od_err_t err = proto_manager_exchange(req, sizeof(req), resp, sizeof(resp), &rlen, 1000);
    if (err != OD_OK) return err;
    if (out_raw && out_raw_len) {
        size_t copy = (rlen > max_raw) ? max_raw : rlen;
        memcpy(out_raw, resp, copy);
        *out_raw_len = copy;
    }
    if (out_value) {
        uint8_t got_frame = 0;
        return od_obd_decode_mode02_pid(pid, resp, rlen, &got_frame, out_value);
    }
    return (rlen >= 4U && resp[0] == 0x42U && resp[1] == pid) ? OD_OK : OD_ERR_PROTOCOL;
}

od_err_t obd_mode06_supported_mids(uint8_t base_mid, uint32_t *out_bitmap)
{
    if (!out_bitmap || (base_mid & 0x1FU) != 0U) return OD_ERR_INVALID_ARG;
    uint8_t req[2] = { 0x06U, base_mid };
    uint8_t resp[32];
    size_t rlen = 0;
    od_err_t err = proto_manager_exchange(req, sizeof(req), resp, sizeof(resp), &rlen, 1000);
    if (err != OD_OK) return err;
    return od_obd_parse_mode06_supported_mids(resp, rlen, base_mid, out_bitmap);
}

od_err_t obd_mode06_query_mid(uint8_t mid, od_obd_mode06_record_t *out_recs,
                              size_t max_recs, size_t *out_count)
{
    if (!out_recs || !out_count) return OD_ERR_INVALID_ARG;
    uint8_t req[2] = { 0x06U, mid };
    uint8_t resp[256];
    size_t rlen = 0;
    od_err_t err = proto_manager_exchange(req, sizeof(req), resp, sizeof(resp), &rlen, 1500);
    if (err != OD_OK) return err;
    return od_obd_parse_mode06(resp, rlen, out_recs, max_recs, out_count);
}
