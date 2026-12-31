/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Written from scratch by 郭知秋, Grok Bot
 *
 * BLE Custom High-Speed Binary Frame Codec:
 *   [LENGTH(2B LE) | TYPE(1B) | SEQ(1B) | PAYLOAD(0..236B) | CRC16(2B LE)]
 *   CRC16 = CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, xorout 0x0000).
 */

#include "opendiag.h"
#include <string.h>

uint16_t od_crc16_ccitt_false(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFU;
    if (!data) return crc;
    for (size_t i = 0U; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (int b = 0; b < 8; b++) {
            if (crc & 0x8000U) {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

size_t od_ble_frame_encode(uint8_t type, uint8_t seq,
                           const uint8_t *payload, uint16_t payload_len,
                           uint8_t *out_wire, size_t max_wire)
{
    if (!out_wire || payload_len > OD_BLE_FRAME_MAX_PAYLOAD) return 0U;
    if (payload_len > 0U && !payload) return 0U;
    size_t total = OD_BLE_FRAME_OVERHEAD + payload_len;
    if (total > max_wire) return 0U;

    out_wire[0] = (uint8_t)(payload_len & 0xFFU);
    out_wire[1] = (uint8_t)((payload_len >> 8) & 0xFFU);
    out_wire[2] = type;
    out_wire[3] = seq;
    if (payload_len > 0U) {
        memcpy(&out_wire[4], payload, payload_len);
    }

    uint16_t crc = od_crc16_ccitt_false(out_wire, OD_BLE_FRAME_HEADER_SIZE + payload_len);
    out_wire[OD_BLE_FRAME_HEADER_SIZE + payload_len]      = (uint8_t)(crc & 0xFFU);
    out_wire[OD_BLE_FRAME_HEADER_SIZE + payload_len + 1U] = (uint8_t)((crc >> 8) & 0xFFU);
    return total;
}

bool od_ble_frame_decode(const uint8_t *wire, size_t wire_len, od_ble_frame_t *out_frame)
{
    if (!wire || !out_frame || wire_len < OD_BLE_FRAME_OVERHEAD) return false;
    uint16_t plen = (uint16_t)((uint16_t)wire[0] | ((uint16_t)wire[1] << 8));
    if (plen > OD_BLE_FRAME_MAX_PAYLOAD) return false;
    if (wire_len != (size_t)(OD_BLE_FRAME_OVERHEAD + plen)) return false;

    uint16_t calc   = od_crc16_ccitt_false(wire, OD_BLE_FRAME_HEADER_SIZE + plen);
    uint16_t rx_crc = (uint16_t)((uint16_t)wire[OD_BLE_FRAME_HEADER_SIZE + plen] |
                                 ((uint16_t)wire[OD_BLE_FRAME_HEADER_SIZE + plen + 1U] << 8));
    if (calc != rx_crc) return false;

    out_frame->type        = wire[2];
    out_frame->seq         = wire[3];
    out_frame->payload_len = plen;
    if (plen > 0U) {
        memcpy(out_frame->payload, &wire[4], plen);
    }
    return true;
}
