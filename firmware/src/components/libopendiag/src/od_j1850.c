/*
 * SPDX-License-Identifier: GPL-3.0-only
 * Provenance: CRC-8 algorithm (od_j1850_crc8, od_j1850_crc8_check) derived from
 *             maximus64/opendiag-arduino (commit 8ed3f61, src/internal/j1850_common.c, GPL-3.0-only);
 *             OBD-II J1850 framing helpers added by 郭知秋, Grok Bot.
 */

#include "opendiag.h"
#include <string.h>

uint8_t od_j1850_crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = 0xFFU; /* "all ones state during SOF" */
    if (!data) {
        return 0x00U;
    }
    for (size_t i = 0U; i < len; i++) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; bit++) {
            /* x^8 + x^4 + x^3 + x^2 + 1 */
            crc = (crc & 0x80U) ? (uint8_t)((crc << 1) ^ 0x1DU)
                                : (uint8_t)(crc << 1);
        }
    }
    return (uint8_t)(~crc);
}

bool od_j1850_crc8_check(const uint8_t *data, size_t len)
{
    if (!data || len < 2U) {
        return false;
    }
    return data[len - 1U] == od_j1850_crc8(data, len - 1U);
}

od_err_t od_j1850_build_frame(bool is_pwm, const uint8_t *payload, size_t payload_len,
                              uint8_t *out_frame, size_t max_out, size_t *out_len, bool append_crc)
{
    if (!payload || payload_len == 0U || payload_len > 7U || !out_frame || !out_len) {
        return OD_ERR_INVALID_ARG;
    }
    size_t total = 3U + payload_len + (append_crc ? 1U : 0U);
    if (total > max_out) return OD_ERR_OVERFLOW;

    out_frame[0] = is_pwm ? 0x61U : 0x68U;
    out_frame[1] = 0x6AU;
    out_frame[2] = 0xF1U;
    memcpy(&out_frame[3], payload, payload_len);
    if (append_crc) {
        out_frame[3U + payload_len] = od_j1850_crc8(out_frame, 3U + payload_len);
    }
    *out_len = total;
    return OD_OK;
}

od_err_t od_j1850_parse_frame(const uint8_t *frame, size_t frame_len, bool has_crc,
                              uint8_t *out_payload, size_t max_out, size_t *out_len)
{
    size_t min_len = has_crc ? 5U : 4U;
    if (!frame || frame_len < min_len || !out_payload || !out_len) {
        return OD_ERR_INVALID_ARG;
    }
    if (has_crc) {
        if (!od_j1850_crc8_check(frame, frame_len)) {
            return OD_ERR_CRC;
        }
        frame_len--;
    }
    size_t plen = frame_len - 3U;
    if (plen > max_out) return OD_ERR_OVERFLOW;
    memcpy(out_payload, &frame[3], plen);
    *out_len = plen;
    return OD_OK;
}

/* --- SAE J1850 VPW (10.4 kbps) Pulse-Level RX Decoder & TX Encoder ---
 * SAE J1850 VPW timing windows (microseconds):
 *   SOF (active):   nominal 200 us, valid 163 .. 239 us
 *   Short symbol:   nominal  64 us, valid  34 ..  96 us  (active='1', passive='0')
 *   Long symbol:    nominal 128 us, valid  96 .. 163 us  (active='0', passive='1')
 *   EOD (passive):  nominal 200 us, valid 163 .. 239 us  (followed by optional IFR)
 *   EOF (passive):  nominal 280 us, valid >= 239 us (or duration==0 RMT idle timeout)
 */
#define VPW_SHORT_MIN_US  34U
#define VPW_SHORT_MAX_US  96U
#define VPW_LONG_MAX_US   163U
#define VPW_SOF_MIN_US    163U
#define VPW_SOF_MAX_US    239U
#define VPW_EOD_MIN_US    163U
#define VPW_EOD_MAX_US    239U

od_err_t od_j1850_vpw_decode_pulses(const od_pulse_t *pulses, size_t count,
                                    bool active_high, bool verify_crc,
                                    od_j1850_vpw_rx_t *out)
{
    if (!pulses || count < 2U || !out) return OD_ERR_INVALID_ARG;
    memset(out, 0, sizeof(*out));

    uint8_t active_lvl = active_high ? 1U : 0U;

    /* 1. Locate SOF (active pulse 163..239 us) */
    size_t idx = 0U;
    bool found_sof = false;
    while (idx < count) {
        if (pulses[idx].level == active_lvl &&
            pulses[idx].duration_us >= VPW_SOF_MIN_US &&
            pulses[idx].duration_us <= VPW_SOF_MAX_US) {
            found_sof = true;
            idx++;
            break;
        }
        idx++;
    }
    if (!found_sof) return OD_ERR_PROTOCOL;

    /* 2. Decode data bits until EOD or EOF */
    uint8_t cur_byte = 0U;
    uint8_t bit_cnt  = 0U;
    bool    in_ifr   = false;

    for (; idx < count; idx++) {
        bool is_active = (pulses[idx].level == active_lvl);
        uint16_t dur   = pulses[idx].duration_us;

        /* Idle timeout (duration == 0) terminates frame or IFR */
        if (dur == 0U) {
            break;
        }

        if (!is_active && dur >= VPW_EOD_MIN_US) {
            if (dur <= VPW_EOD_MAX_US && !in_ifr) {
                /* EOD: main frame ended; subsequent symbols (if any) are IFR */
                if (bit_cnt != 0U) return OD_ERR_PROTOCOL;
                in_ifr = true;
                continue;
            }
            /* EOF (>= 239 us passive): end of entire transmission */
            break;
        }

        /* Data symbol: short (34..96 us) or long (97..163 us) */
        if (dur < VPW_SHORT_MIN_US || dur > VPW_LONG_MAX_US) {
            return OD_ERR_PROTOCOL;
        }

        bool is_short = (dur <= VPW_SHORT_MAX_US);
        /* VPW rule: active short = 1, active long = 0, passive short = 0, passive long = 1 */
        uint8_t bit = is_active ? (is_short ? 1U : 0U) : (is_short ? 0U : 1U);
        cur_byte = (uint8_t)((cur_byte << 1) | bit);
        bit_cnt++;

        if (bit_cnt == 8U) {
            if (!in_ifr) {
                if (out->len >= sizeof(out->data)) return OD_ERR_OVERFLOW;
                out->data[out->len++] = cur_byte;
            } else {
                if (out->ifr_len >= sizeof(out->ifr)) return OD_ERR_OVERFLOW;
                out->ifr[out->ifr_len++] = cur_byte;
                out->has_ifr = true;
            }
            cur_byte = 0U;
            bit_cnt  = 0U;
        }
    }

    if (bit_cnt != 0U || out->len < 2U) {
        return OD_ERR_PROTOCOL;
    }

    out->crc_ok = od_j1850_crc8_check(out->data, out->len);
    if (verify_crc) {
        if (!out->crc_ok) return OD_ERR_CRC;
        out->len -= 1U;
    }
    return OD_OK;
}

od_err_t od_j1850_vpw_encode_pulses(const uint8_t *frame, size_t frame_len,
                                    bool append_crc, bool active_high,
                                    od_pulse_t *out_pulses, size_t max_pulses,
                                    size_t *out_count)
{
    if (!frame || frame_len == 0U || frame_len > 11U || !out_pulses || !out_count) {
        return OD_ERR_INVALID_ARG;
    }
    uint8_t wire[12];
    memcpy(wire, frame, frame_len);
    size_t total = frame_len;
    if (append_crc) {
        wire[total++] = od_j1850_crc8(frame, frame_len);
    }

    size_t needed = 1U + (total * 8U) + 1U; /* SOF + bits + EOF */
    if (needed > max_pulses) return OD_ERR_OVERFLOW;

    uint8_t act = active_high ? 1U : 0U;
    uint8_t pas = active_high ? 0U : 1U;
    size_t n = 0U;

    /* SOF: 200 us active */
    out_pulses[n].level       = act;
    out_pulses[n].duration_us = 200U;
    n++;

    bool next_active = false; /* First bit after active SOF is passive */
    for (size_t b = 0U; b < total; b++) {
        for (int bit = 7; bit >= 0; bit--) {
            bool one = ((wire[b] >> bit) & 1U) != 0U;
            out_pulses[n].level = next_active ? act : pas;
            if (next_active) {
                out_pulses[n].duration_us = one ? 64U : 128U;
            } else {
                out_pulses[n].duration_us = one ? 128U : 64U;
            }
            n++;
            next_active = !next_active;
        }
    }

    /* EOF: 280 us passive */
    out_pulses[n].level       = pas;
    out_pulses[n].duration_us = 280U;
    n++;

    *out_count = n;
    return OD_OK;
}
