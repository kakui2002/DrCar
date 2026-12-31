/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Framing & checksum written by 郭知秋, Grok Bot;
 *             5-baud 7-bit + even parity sequence (od_kline_5baud_bits) and
 *             KW1/KW2 ISO 9141-2 vs KWP2000 Slow distinction (od_kline_classify_keywords)
 *             ported from muki01/OBD2_K-line_Reader (commit 1d9f569, GPL-3.0, Basic_Code/K_Line.ino).
 */

#include "opendiag.h"
#include <string.h>

uint8_t od_kwp_checksum(const uint8_t *data, size_t len)
{
    uint8_t sum = 0U;
    for (size_t i = 0U; i < len; i++) {
        sum = (uint8_t)(sum + data[i]);
    }
    return sum;
}

od_err_t od_iso9141_build_frame(const uint8_t *payload, size_t payload_len,
                                uint8_t *out_frame, size_t max_out, size_t *out_len)
{
    if (!payload || payload_len == 0U || payload_len > 7U || !out_frame || !out_len) {
        return OD_ERR_INVALID_ARG;
    }
    size_t total = 3U + payload_len + 1U;
    if (total > max_out) return OD_ERR_OVERFLOW;

    out_frame[0] = 0x68U;
    out_frame[1] = 0x6AU;
    out_frame[2] = 0xF1U;
    memcpy(&out_frame[3], payload, payload_len);
    out_frame[3U + payload_len] = od_kwp_checksum(out_frame, 3U + payload_len);
    *out_len = total;
    return OD_OK;
}

od_err_t od_iso9141_parse_frame(const uint8_t *frame, size_t frame_len,
                                uint8_t *out_payload, size_t max_out, size_t *out_len)
{
    if (!frame || frame_len < 5U || !out_payload || !out_len) {
        return OD_ERR_INVALID_ARG;
    }
    if (od_kwp_checksum(frame, frame_len - 1U) != frame[frame_len - 1U]) {
        return OD_ERR_CRC;
    }
    size_t plen = frame_len - 4U;
    if (plen > max_out) return OD_ERR_OVERFLOW;
    memcpy(out_payload, &frame[3], plen);
    *out_len = plen;
    return OD_OK;
}

od_err_t od_kwp_build_frame(uint8_t tgt, uint8_t src, const uint8_t *payload, size_t payload_len,
                            uint8_t *out_frame, size_t max_out, size_t *out_len)
{
    if (!payload || payload_len == 0U || payload_len > 255U || !out_frame || !out_len) {
        return OD_ERR_INVALID_ARG;
    }
    size_t hdr_len = (payload_len <= 63U) ? 3U : 4U;
    size_t total = hdr_len + payload_len + 1U;
    if (total > max_out) return OD_ERR_OVERFLOW;

    if (payload_len <= 63U) {
        out_frame[0] = (uint8_t)(0xC0U | (payload_len & 0x3FU));
        out_frame[1] = tgt;
        out_frame[2] = src;
    } else {
        out_frame[0] = 0xC0U;
        out_frame[1] = tgt;
        out_frame[2] = src;
        out_frame[3] = (uint8_t)payload_len;
    }
    memcpy(&out_frame[hdr_len], payload, payload_len);
    out_frame[hdr_len + payload_len] = od_kwp_checksum(out_frame, hdr_len + payload_len);
    *out_len = total;
    return OD_OK;
}

od_err_t od_kwp_parse_frame(const uint8_t *frame, size_t frame_len,
                            uint8_t *out_payload, size_t max_out, size_t *out_len)
{
    if (!frame || frame_len < 5U || !out_payload || !out_len) {
        return OD_ERR_INVALID_ARG;
    }
    uint8_t fmt = frame[0];
    bool has_addr = ((fmt & 0xC0U) == 0x80U || (fmt & 0xC0U) == 0xC0U);
    uint8_t len_field = fmt & 0x3FU;
    size_t hdr_len = has_addr ? 3U : 1U;
    size_t plen = len_field;
    if (len_field == 0U) {
        if (frame_len < hdr_len + 2U) return OD_ERR_PROTOCOL;
        plen = frame[hdr_len];
        hdr_len++;
    }
    if (hdr_len + plen + 1U > frame_len) {
        return OD_ERR_PROTOCOL;
    }
    if (od_kwp_checksum(frame, hdr_len + plen) != frame[hdr_len + plen]) {
        return OD_ERR_CRC;
    }
    if (plen > max_out) return OD_ERR_OVERFLOW;
    memcpy(out_payload, &frame[hdr_len], plen);
    *out_len = plen;
    return OD_OK;
}

/* Ported from muki01/OBD2_K-line_Reader Basic_Code/K_Line.ino::send5baud() (GPL-3.0) */
void od_kline_5baud_bits(uint8_t address, uint8_t out_bits[10])
{
    if (!out_bits) return;
    uint8_t even = 1U;
    out_bits[0] = 0U; /* Start bit */
    out_bits[9] = 1U; /* Stop bit */
    for (int i = 1; i <= 7; i++) {
        out_bits[i] = (uint8_t)((address >> (i - 1)) & 1U);
        even ^= out_bits[i];
    }
    out_bits[8] = (even == 0U) ? 1U : 0U; /* Parity bit */
}

/* Ported from muki01/OBD2_K-line_Reader Basic_Code/K_Line.ino::initOBD2() (GPL-3.0) */
od_protocol_t od_kline_classify_keywords(uint8_t kw1, uint8_t kw2)
{
    return (kw1 == kw2) ? OD_PROTO_ISO9141_2 : OD_PROTO_KWP2000_SLOW;
}
