/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Written from scratch by 郭知秋, Grok Bot
 *
 * UDS (ISO 14229) 0x22 / 0x19 / 0x14 Request Builders & Response/NRC Decoders.
 */

#include "opendiag.h"

size_t od_uds_encode_read_did(uint16_t did, uint8_t out_req[3])
{
    if (!out_req) return 0U;
    out_req[0] = 0x22U;
    out_req[1] = (uint8_t)((did >> 8) & 0xFFU);
    out_req[2] = (uint8_t)(did & 0xFFU);
    return 3U;
}

od_err_t od_uds_decode_read_did(uint16_t expected_did, const uint8_t *resp, size_t resp_len,
                                const uint8_t **out_data, size_t *out_len, uint8_t *out_nrc)
{
    if (out_nrc) *out_nrc = 0U;
    if (!resp || !out_data || !out_len || resp_len < 3U) return OD_ERR_INVALID_ARG;
    if (resp[0] == 0x7FU && resp[1] == 0x22U) {
        if (out_nrc) *out_nrc = resp[2];
        return OD_ERR_PROTOCOL;
    }
    uint16_t got_did = (uint16_t)(((uint16_t)resp[1] << 8) | resp[2]);
    if (resp[0] != 0x62U || got_did != expected_did) return OD_ERR_PROTOCOL;
    *out_data = &resp[3];
    *out_len  = resp_len - 3U;
    return OD_OK;
}

size_t od_uds_encode_read_dtc(uint8_t subfunc, uint8_t status_mask, uint8_t out_req[3])
{
    if (!out_req) return 0U;
    out_req[0] = 0x19U;
    out_req[1] = subfunc;
    out_req[2] = status_mask;
    return 3U;
}

od_err_t od_uds_decode_read_dtc(uint8_t expected_subfunc, const uint8_t *resp, size_t resp_len,
                                const uint8_t **out_data, size_t *out_len, uint8_t *out_nrc)
{
    if (out_nrc) *out_nrc = 0U;
    if (!resp || !out_data || !out_len || resp_len < 2U) return OD_ERR_INVALID_ARG;
    if (resp[0] == 0x7FU && resp_len >= 3U && resp[1] == 0x19U) {
        if (out_nrc) *out_nrc = resp[2];
        return OD_ERR_PROTOCOL;
    }
    if (resp[0] != 0x59U || resp[1] != expected_subfunc) return OD_ERR_PROTOCOL;
    *out_data = &resp[2];
    *out_len  = resp_len - 2U;
    return OD_OK;
}

size_t od_uds_encode_clear_dtc(uint32_t group_of_dtc, uint8_t out_req[4])
{
    if (!out_req) return 0U;
    out_req[0] = 0x14U;
    out_req[1] = (uint8_t)((group_of_dtc >> 16) & 0xFFU);
    out_req[2] = (uint8_t)((group_of_dtc >> 8)  & 0xFFU);
    out_req[3] = (uint8_t)(group_of_dtc & 0xFFU);
    return 4U;
}

od_err_t od_uds_decode_clear_dtc(const uint8_t *resp, size_t resp_len, uint8_t *out_nrc)
{
    if (out_nrc) *out_nrc = 0U;
    if (!resp || resp_len < 1U) return OD_ERR_INVALID_ARG;
    if (resp[0] == 0x7FU && resp_len >= 3U && resp[1] == 0x14U) {
        if (out_nrc) *out_nrc = resp[2];
        return OD_ERR_PROTOCOL;
    }
    return (resp[0] == 0x54U) ? OD_OK : OD_ERR_PROTOCOL;
}

/* --- UDS 0x10 DiagnosticSessionControl --- */
size_t od_uds_encode_session_ctrl(uint8_t session, uint8_t out_req[2])
{
    if (!out_req) return 0U;
    out_req[0] = 0x10U;
    out_req[1] = session;
    return 2U;
}

od_err_t od_uds_decode_session_ctrl(uint8_t expected_session, const uint8_t *resp, size_t resp_len,
                                    uint16_t *out_p2_ms, uint16_t *out_p2star_ms, uint8_t *out_nrc)
{
    if (out_nrc) *out_nrc = 0U;
    if (out_p2_ms) *out_p2_ms = 0U;
    if (out_p2star_ms) *out_p2star_ms = 0U;
    if (!resp || resp_len < 2U) return OD_ERR_INVALID_ARG;
    if (resp[0] == 0x7FU && resp_len >= 3U && resp[1] == 0x10U) {
        if (out_nrc) *out_nrc = resp[2];
        return OD_ERR_PROTOCOL;
    }
    if (resp[0] != 0x50U || (resp[1] & 0x7FU) != (expected_session & 0x7FU)) {
        return OD_ERR_PROTOCOL;
    }
    if (resp_len >= 6U) {
        if (out_p2_ms)     *out_p2_ms     = (uint16_t)(((uint16_t)resp[2] << 8) | resp[3]);
        if (out_p2star_ms) *out_p2star_ms = (uint16_t)((((uint16_t)resp[4] << 8) | resp[5]) * 10U);
    }
    return OD_OK;
}

/* --- UDS 0x3E TesterPresent --- */
size_t od_uds_encode_tester_present(bool suppress_pos_resp, uint8_t out_req[2])
{
    if (!out_req) return 0U;
    out_req[0] = 0x3EU;
    out_req[1] = suppress_pos_resp ? 0x80U : 0x00U;
    return 2U;
}

od_err_t od_uds_decode_tester_present(const uint8_t *resp, size_t resp_len, uint8_t *out_nrc)
{
    if (out_nrc) *out_nrc = 0U;
    if (!resp || resp_len < 2U) return OD_ERR_INVALID_ARG;
    if (resp[0] == 0x7FU && resp_len >= 3U && resp[1] == 0x3EU) {
        if (out_nrc) *out_nrc = resp[2];
        return OD_ERR_PROTOCOL;
    }
    return (resp[0] == 0x7EU && (resp[1] & 0x7FU) == 0x00U) ? OD_OK : OD_ERR_PROTOCOL;
}

/* --- UDS 0x27 SecurityAccess --- */
od_err_t od_uds_key_algo_example_xor(uint8_t level, const uint8_t *seed, size_t seed_len,
                                     uint8_t *out_key, size_t max_key, size_t *out_key_len,
                                     void *user_ctx)
{
    /* EXAMPLE STUB ONLY — NOT a real OEM key algorithm. */
    (void)user_ctx;
    if (!seed || seed_len == 0U || !out_key || !out_key_len) return OD_ERR_INVALID_ARG;
    if (seed_len > max_key) return OD_ERR_OVERFLOW;
    uint8_t mask = (uint8_t)(0x5AU ^ level);
    for (size_t i = 0U; i < seed_len; i++) {
        out_key[i] = (uint8_t)(seed[i] ^ mask);
    }
    *out_key_len = seed_len;
    return OD_OK;
}

size_t od_uds_encode_sec_req_seed(uint8_t level, const uint8_t *data_rec, size_t data_len,
                                  uint8_t *out_req, size_t max_out)
{
    if (!out_req || (level & 1U) == 0U || level >= 0x7FU) return 0U;
    if (2U + data_len > max_out) return 0U;
    out_req[0] = 0x27U;
    out_req[1] = level;
    for (size_t i = 0U; i < data_len && data_rec; i++) {
        out_req[2U + i] = data_rec[i];
    }
    return 2U + data_len;
}

od_err_t od_uds_decode_sec_seed(uint8_t expected_level, const uint8_t *resp, size_t resp_len,
                                const uint8_t **out_seed, size_t *out_seed_len, uint8_t *out_nrc)
{
    if (out_nrc) *out_nrc = 0U;
    if (!resp || !out_seed || !out_seed_len || resp_len < 2U) return OD_ERR_INVALID_ARG;
    if (resp[0] == 0x7FU && resp_len >= 3U && resp[1] == 0x27U) {
        if (out_nrc) *out_nrc = resp[2];
        return OD_ERR_PROTOCOL;
    }
    if (resp[0] != 0x67U || resp[1] != expected_level) return OD_ERR_PROTOCOL;
    *out_seed     = &resp[2];
    *out_seed_len = resp_len - 2U;
    return OD_OK;
}

size_t od_uds_encode_sec_send_key(uint8_t level, const uint8_t *key, size_t key_len,
                                  uint8_t *out_req, size_t max_out)
{
    if (!out_req || !key || key_len == 0U || (level & 1U) == 0U || level >= 0x7FU) return 0U;
    if (2U + key_len > max_out) return 0U;
    out_req[0] = 0x27U;
    out_req[1] = (uint8_t)(level + 1U);
    for (size_t i = 0U; i < key_len; i++) {
        out_req[2U + i] = key[i];
    }
    return 2U + key_len;
}

od_err_t od_uds_decode_sec_key_resp(uint8_t expected_level, const uint8_t *resp, size_t resp_len,
                                    uint8_t *out_nrc)
{
    if (out_nrc) *out_nrc = 0U;
    if (!resp || resp_len < 2U) return OD_ERR_INVALID_ARG;
    if (resp[0] == 0x7FU && resp_len >= 3U && resp[1] == 0x27U) {
        if (out_nrc) *out_nrc = resp[2];
        return OD_ERR_PROTOCOL;
    }
    return (resp[0] == 0x67U && resp[1] == (uint8_t)(expected_level + 1U)) ? OD_OK : OD_ERR_PROTOCOL;
}

/* --- UDS 0x11 ECUReset --- */
size_t od_uds_encode_ecu_reset(uint8_t reset_type, uint8_t out_req[2])
{
    if (!out_req) return 0U;
    out_req[0] = 0x11U;
    out_req[1] = reset_type;
    return 2U;
}

od_err_t od_uds_decode_ecu_reset(uint8_t expected_type, const uint8_t *resp, size_t resp_len,
                                 uint8_t *out_nrc)
{
    if (out_nrc) *out_nrc = 0U;
    if (!resp || resp_len < 2U) return OD_ERR_INVALID_ARG;
    if (resp[0] == 0x7FU && resp_len >= 3U && resp[1] == 0x11U) {
        if (out_nrc) *out_nrc = resp[2];
        return OD_ERR_PROTOCOL;
    }
    return (resp[0] == 0x51U && (resp[1] & 0x7FU) == (expected_type & 0x7FU)) ? OD_OK : OD_ERR_PROTOCOL;
}

/* --- Write / Actuation / Download SID Classifier --- */
bool od_uds_is_write_or_actuation_sid(uint8_t sid)
{
    switch (sid) {
        case 0x11U: /* ECUReset */
        case 0x14U: /* ClearDiagnosticInformation */
        case 0x2EU: /* WriteDataByIdentifier */
        case 0x2FU: /* InputOutputControlByIdentifier */
        case 0x31U: /* RoutineControl */
        case 0x34U: /* RequestDownload */
        case 0x35U: /* RequestUpload */
        case 0x36U: /* TransferData */
        case 0x37U: /* RequestTransferExit */
            return true;
        default:
            return false;
    }
}
