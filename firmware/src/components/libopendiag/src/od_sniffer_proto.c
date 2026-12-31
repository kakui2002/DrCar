/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Clean-room pure-C implementation by 郭知秋, Grok Bot.
 *             Wire formats follow public Lawicel SLCAN, SavvyCAN GVRET, and Linux candump specs.
 */

#include "opendiag.h"
#include <stdio.h>
#include <string.h>


/* --- v0.7 CAN FD helpers --- */
uint8_t od_can_dlc_to_len(uint8_t dlc, bool fd)
{
    static const uint8_t fd_len[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64 };
    if (fd) return fd_len[dlc & 0x0FU];
    return (dlc > 8U) ? 8U : dlc;
}

uint8_t od_can_len_to_dlc(uint8_t len)
{
    if (len <= 8U)  return len;
    if (len <= 12U) return 9U;
    if (len <= 16U) return 10U;
    if (len <= 20U) return 11U;
    if (len <= 24U) return 12U;
    if (len <= 32U) return 13U;
    if (len <= 48U) return 14U;
    return 15U;
}

uint8_t od_sniff_frame_len(const od_sniff_frame_t *frame)
{
    if (!frame) return 0U;
    if (frame->fd) {
        uint8_t n = (frame->len != 0U) ? frame->len : od_can_dlc_to_len(frame->dlc, true);
        return (n > OD_SNIFF_MAX_DATA) ? (uint8_t)OD_SNIFF_MAX_DATA : n;
    }
    uint8_t n = (frame->len != 0U) ? frame->len : frame->dlc;
    return (n > 8U) ? 8U : n;
}

static uint8_t sniff_dlc_code(const od_sniff_frame_t *f)
{
    if (f->fd) {
        if (f->len != 0U || f->dlc == 0U) return od_can_len_to_dlc(od_sniff_frame_len(f));
        return (uint8_t)(f->dlc & 0x0FU);
    }
    return (uint8_t)(od_sniff_frame_len(f) & 0x0FU);
}

static int hex_val(char c)
{
    if (c >= '0' && c <= '9') return (int)(c - '0');
    if (c >= 'A' && c <= 'F') return (int)(c - 'A' + 10);
    if (c >= 'a' && c <= 'f') return (int)(c - 'a' + 10);
    return -1;
}

static char hex_char(uint8_t v)
{
    static const char h[] = "0123456789ABCDEF";
    return h[v & 0x0FU];
}

size_t od_slcan_format_frame(const od_sniff_frame_t *frame, bool with_timestamp,
                             char *out_buf, size_t max_out)
{
    if (!frame || !out_buf || max_out < 8U) return 0U;
    if (!frame->fd && frame->dlc > 8U && frame->len == 0U) return 0U;
    uint8_t dlen = od_sniff_frame_len(frame);

    size_t pos = 0U;
    char cmd;
    if (frame->fd) {
        /* SLCAN CAN FD: 'd'/'D' = FD without BRS, 'b'/'B' = FD with BRS */
        if (frame->extd) cmd = frame->brs ? 'B' : 'D';
        else             cmd = frame->brs ? 'b' : 'd';
    } else if (frame->extd) {
        cmd = frame->rtr ? 'R' : 'T';
    } else {
        cmd = frame->rtr ? 'r' : 't';
    }
    out_buf[pos++] = cmd;

    if (frame->extd) {
        uint32_t id = frame->id & 0x1FFFFFFFU;
        if (pos + 9U >= max_out) return 0U;
        for (int shift = 28; shift >= 0; shift -= 4) {
            out_buf[pos++] = hex_char((uint8_t)((id >> shift) & 0x0FU));
        }
    } else {
        uint32_t id = frame->id & 0x7FFU;
        if (pos + 4U >= max_out) return 0U;
        out_buf[pos++] = hex_char((uint8_t)((id >> 8) & 0x0FU));
        out_buf[pos++] = hex_char((uint8_t)((id >> 4) & 0x0FU));
        out_buf[pos++] = hex_char((uint8_t)(id & 0x0FU));
    }

    out_buf[pos++] = hex_char(sniff_dlc_code(frame));

    if (frame->fd || !frame->rtr) {
        if (pos + (size_t)dlen * 2U + 6U > max_out) return 0U;
        for (uint8_t i = 0U; i < dlen; i++) {
            out_buf[pos++] = hex_char((uint8_t)(frame->data[i] >> 4));
            out_buf[pos++] = hex_char((uint8_t)(frame->data[i] & 0x0FU));
        }
    }

    if (with_timestamp) {
        if (pos + 6U > max_out) return 0U;
        uint16_t ms = (uint16_t)((frame->ts_us / 1000ULL) % 60000ULL);
        out_buf[pos++] = hex_char((uint8_t)((ms >> 12) & 0x0FU));
        out_buf[pos++] = hex_char((uint8_t)((ms >> 8) & 0x0FU));
        out_buf[pos++] = hex_char((uint8_t)((ms >> 4) & 0x0FU));
        out_buf[pos++] = hex_char((uint8_t)(ms & 0x0FU));
    }

    if (pos + 2U > max_out) return 0U;
    out_buf[pos++] = '\r';
    out_buf[pos]   = '\0';
    return pos;
}

od_err_t od_slcan_parse_frame(const char *line, od_sniff_frame_t *out_frame)
{
    if (!line || !out_frame) return OD_ERR_INVALID_ARG;
    memset(out_frame, 0, sizeof(*out_frame));

    char cmd = line[0];
    bool extd = false;
    bool rtr  = false;
    size_t id_chars = 0U;

    bool fd   = false;
    bool brs  = false;
    if (cmd == 't')      { extd = false; rtr = false; id_chars = 3U; }
    else if (cmd == 'T') { extd = true;  rtr = false; id_chars = 8U; }
    else if (cmd == 'r') { extd = false; rtr = true;  id_chars = 3U; }
    else if (cmd == 'R') { extd = true;  rtr = true;  id_chars = 8U; }
    else if (cmd == 'd') { extd = false; fd = true; id_chars = 3U; }
    else if (cmd == 'D') { extd = true;  fd = true; id_chars = 8U; }
    else if (cmd == 'b') { extd = false; fd = true; brs = true; id_chars = 3U; }
    else if (cmd == 'B') { extd = true;  fd = true; brs = true; id_chars = 8U; }
    else return OD_ERR_PROTOCOL;

    size_t len = strlen(line);
    while (len > 0U && (line[len - 1U] == '\r' || line[len - 1U] == '\n')) len--;
    if (len < 1U + id_chars + 1U) return OD_ERR_PROTOCOL;

    uint32_t id = 0U;
    for (size_t i = 0U; i < id_chars; i++) {
        int v = hex_val(line[1U + i]);
        if (v < 0) return OD_ERR_PROTOCOL;
        id = (id << 4) | (uint32_t)v;
    }
    if (!extd && id > 0x7FFU) return OD_ERR_PROTOCOL;
    if (extd && id > 0x1FFFFFFFU) return OD_ERR_PROTOCOL;

    int dlc = hex_val(line[1U + id_chars]);
    if (dlc < 0 || (!fd && dlc > 8)) return OD_ERR_PROTOCOL;
    int nbytes = fd ? (int)od_can_dlc_to_len((uint8_t)dlc, true) : dlc;

    size_t pos = 1U + id_chars + 1U;
    if (!rtr) {
        if (len < pos + (size_t)nbytes * 2U) return OD_ERR_PROTOCOL;
        for (int i = 0; i < nbytes; i++) {
            int hi = hex_val(line[pos + (size_t)i * 2U]);
            int lo = hex_val(line[pos + (size_t)i * 2U + 1U]);
            if (hi < 0 || lo < 0) return OD_ERR_PROTOCOL;
            out_frame->data[i] = (uint8_t)((hi << 4) | lo);
        }
        pos += (size_t)nbytes * 2U;
    }

    /* Optional 4-hex-digit ms timestamp */
    if (len >= pos + 4U) {
        uint16_t ms = 0U;
        bool ok = true;
        for (size_t i = 0U; i < 4U; i++) {
            int v = hex_val(line[pos + i]);
            if (v < 0) { ok = false; break; }
            ms = (uint16_t)((ms << 4) | (uint16_t)v);
        }
        if (ok) out_frame->ts_us = (uint64_t)ms * 1000ULL;
    }

    out_frame->id   = id;
    out_frame->extd = extd;
    out_frame->rtr  = rtr;
    out_frame->dlc  = (uint8_t)dlc;
    out_frame->len  = (uint8_t)nbytes;
    out_frame->fd   = fd;
    out_frame->brs  = brs;
    return OD_OK;
}

/* --- SavvyCAN GVRET Binary Encoding --- */
static void put_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

size_t od_gvret_encode_can_frame(const od_sniff_frame_t *frame, uint8_t *out, size_t max_out)
{
    if (!frame || !out || frame->fd || (frame->dlc > 8U && frame->len == 0U)) return 0U;
    size_t needed = 11U + (size_t)frame->dlc + 1U; /* F1 00 ts(4) id(4) len_bus(1) data(dlc) checksum(1) */
    if (needed > max_out) return 0U;

    uint32_t ts32 = (uint32_t)(frame->ts_us & 0xFFFFFFFFULL);
    uint32_t id   = frame->extd ? ((frame->id & 0x1FFFFFFFU) | 0x80000000U)
                                : (frame->id & 0x7FFU);

    out[0] = OD_GVRET_SYNC_BYTE;
    out[1] = OD_GVRET_CMD_BUILD_CAN;
    put_le32(&out[2], ts32);
    put_le32(&out[6], id);
    out[10] = (uint8_t)((frame->dlc & 0x0FU) | ((frame->bus & 0x0FU) << 4));
    for (uint8_t i = 0U; i < frame->dlc; i++) {
        out[11U + i] = frame->data[i];
    }
    /* SavvyCAN trailing byte (0x00 terminator) */
    out[11U + frame->dlc] = 0x00U;
    return needed;
}

size_t od_gvret_encode_any_frame(const od_sniff_frame_t *frame, uint8_t *out, size_t max_out)
{
    if (!frame || !out) return 0U;
    if (!frame->fd) return od_gvret_encode_can_frame(frame, out, max_out);

    /* GVRET FD frame (ESP32RET / SavvyCAN opcode 0x14):
     * F1 14 ts[4] id[4] length bus data[length] 00 */
    uint8_t dlen = od_sniff_frame_len(frame);
    size_t needed = 12U + (size_t)dlen + 1U;
    if (needed > max_out) return 0U;
    uint32_t ts32 = (uint32_t)(frame->ts_us & 0xFFFFFFFFULL);
    uint32_t id   = frame->extd ? ((frame->id & 0x1FFFFFFFU) | 0x80000000U)
                                : (frame->id & 0x7FFU);
    out[0] = OD_GVRET_SYNC_BYTE;
    out[1] = OD_GVRET_CMD_BUILD_CAN_FD;
    put_le32(&out[2], ts32);
    put_le32(&out[6], id);
    out[10] = dlen;
    out[11] = (uint8_t)(frame->bus & 0x0FU);
    for (uint8_t i = 0U; i < dlen; i++) {
        out[12U + i] = frame->data[i];
    }
    out[12U + dlen] = 0x00U;
    return needed;
}

size_t od_gvret_encode_keepalive(uint8_t out[4])
{
    if (!out) return 0U;
    out[0] = OD_GVRET_SYNC_BYTE;
    out[1] = OD_GVRET_CMD_KEEPALIVE;
    out[2] = 0xA5U;
    out[3] = 0xA5U;
    return 4U;
}

size_t od_gvret_encode_time_sync(uint32_t ts_us, uint8_t out[6])
{
    if (!out) return 0U;
    out[0] = OD_GVRET_SYNC_BYTE;
    out[1] = OD_GVRET_CMD_TIME_SYNC;
    put_le32(&out[2], ts_us);
    return 6U;
}

size_t od_gvret_encode_devinfo(uint16_t build_num, uint8_t out[8])
{
    if (!out) return 0U;
    out[0] = OD_GVRET_SYNC_BYTE;
    out[1] = OD_GVRET_CMD_GET_DEVINFO;
    out[2] = (uint8_t)(build_num & 0xFFU);
    out[3] = (uint8_t)((build_num >> 8) & 0xFFU);
    out[4] = 0x20U; /* EEPROM version */
    out[5] = 0x00U; /* File output type */
    out[6] = 0x00U; /* Auto-start logging */
    out[7] = 0x00U; /* Singlewire disabled */
    return 8U;
}

size_t od_gvret_encode_canbus_params(bool can0_en, uint32_t can0_baud, bool can0_listen,
                                     bool can1_en, uint32_t can1_baud, bool can1_listen,
                                     uint8_t out[12])
{
    if (!out) return 0U;
    out[0] = OD_GVRET_SYNC_BYTE;
    out[1] = OD_GVRET_CMD_GET_CANBUS;
    out[2] = (uint8_t)((can0_en ? 0x01U : 0x00U) | (can0_listen ? 0x10U : 0x00U));
    put_le32(&out[3], can0_baud);
    out[7] = (uint8_t)((can1_en ? 0x01U : 0x00U) | (can1_listen ? 0x10U : 0x00U));
    put_le32(&out[8], can1_baud);
    return 12U;
}

/* --- Linux candump log line format: "(sec.usec) can0 123#11223344\n" --- */
size_t od_candump_format_frame(const od_sniff_frame_t *frame, char *out_buf, size_t max_out)
{
    if (!frame || !out_buf || max_out < 32U) return 0U;
    if (!frame->fd && frame->dlc > 8U && frame->len == 0U) return 0U;
    uint8_t dlen = od_sniff_frame_len(frame);
    unsigned long sec  = (unsigned long)(frame->ts_us / 1000000ULL);
    unsigned long usec = (unsigned long)(frame->ts_us % 1000000ULL);
    int n;
    if (frame->extd) {
        n = snprintf(out_buf, max_out, frame->fd ? "(%lu.%06lu) can%u %08lX##" : "(%lu.%06lu) can%u %08lX#",
                     sec, usec, (unsigned)frame->bus, (unsigned long)(frame->id & 0x1FFFFFFFU));
    } else {
        n = snprintf(out_buf, max_out, frame->fd ? "(%lu.%06lu) can%u %03lX##" : "(%lu.%06lu) can%u %03lX#",
                     sec, usec, (unsigned)frame->bus, (unsigned long)(frame->id & 0x7FFU));
    }
    if (n < 0 || (size_t)n >= max_out) return 0U;
    size_t pos = (size_t)n;

    if (frame->fd) {
        /* candump FD: '##' followed by one flags nibble (bit0 BRS, bit1 ESI) */
        if (pos + 1U >= max_out) return 0U;
        out_buf[pos++] = hex_char((uint8_t)((frame->brs ? 0x01U : 0U) | (frame->esi ? 0x02U : 0U)));
    }
    if (frame->rtr && !frame->fd) {
        if (pos + 2U >= max_out) return 0U;
        out_buf[pos++] = 'R';
    } else {
        if (pos + (size_t)dlen * 2U + 2U > max_out) return 0U;
        for (uint8_t i = 0U; i < dlen; i++) {
            out_buf[pos++] = hex_char((uint8_t)(frame->data[i] >> 4));
            out_buf[pos++] = hex_char((uint8_t)(frame->data[i] & 0x0FU));
        }
    }
    if (pos + 2U > max_out) return 0U;
    out_buf[pos++] = '\n';
    out_buf[pos]   = '\0';
    return pos;
}

size_t od_sniff_record_encode(const od_sniff_frame_t *frame, uint8_t *out, size_t max_out)
{
    if (!frame || !out) return 0U;
    uint8_t dlen = od_sniff_frame_len(frame);
    size_t need = frame->fd ? (11U + (size_t)dlen) : 17U;
    if (need > max_out) return 0U;
    uint32_t ts = (uint32_t)(frame->ts_us & 0xFFFFFFFFULL);
    out[0] = (uint8_t)(ts & 0xFFU);
    out[1] = (uint8_t)((ts >> 8) & 0xFFU);
    out[2] = (uint8_t)((ts >> 16) & 0xFFU);
    out[3] = (uint8_t)((ts >> 24) & 0xFFU);
    out[4] = (uint8_t)(frame->id & 0xFFU);
    out[5] = (uint8_t)((frame->id >> 8) & 0xFFU);
    out[6] = (uint8_t)((frame->id >> 16) & 0xFFU);
    out[7] = (uint8_t)((frame->id >> 24) & 0xFFU);
    out[8] = (uint8_t)((sniff_dlc_code(frame) & 0x0FU) | (frame->extd ? 0x80U : 0U) |
                       ((frame->rtr && !frame->fd) ? 0x40U : 0U) | ((frame->bus & 1U) << 4) |
                       (frame->fd ? OD_SNIFF_FLAG_FD : 0U));
    if (!frame->fd) {
        memset(&out[9], 0, 8);
        memcpy(&out[9], frame->data, dlen);
        return 17U;
    }
    out[9]  = dlen;
    out[10] = (uint8_t)((frame->brs ? OD_SNIFF_FDFLAG_BRS : 0U) | (frame->esi ? OD_SNIFF_FDFLAG_ESI : 0U));
    memcpy(&out[11], frame->data, dlen);
    return need;
}
