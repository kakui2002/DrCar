/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Written from scratch by 郭知秋, Grok Bot
 *
 * Host unit test suite for libopendiag (run via CTest).
 */

#include "opendiag.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void test_isotp_single_frame(void)
{
    od_isotp_cfg_t tx_cfg, rx_cfg;
    od_isotp_cfg_default(&tx_cfg, 0x7E0, 0x7E8, false);
    od_isotp_cfg_default(&rx_cfg, 0x7E8, 0x7E0, false);

    od_isotp_ctx_t tx_ctx, rx_ctx;
    od_isotp_init(&tx_ctx, &tx_cfg);
    od_isotp_init(&rx_ctx, &rx_cfg);

    uint8_t pdu[] = { 0x01, 0x0C };
    od_can_frame_t frame;
    assert(od_isotp_begin_tx(&tx_ctx, pdu, sizeof(pdu), 100, &frame) == OD_OK);
    assert(tx_ctx.state == OD_ISOTP_TX_DONE);
    assert(frame.id == 0x7E0 && frame.dlc == 8 && frame.data[0] == 0x02 && frame.data[1] == 0x01 && frame.data[2] == 0x0C);

    uint8_t rx_buf[32];
    assert(od_isotp_begin_rx(&rx_ctx, rx_buf, sizeof(rx_buf), 100, 500) == OD_OK);
    bool has_fc = false;
    od_can_frame_t fc;
    assert(od_isotp_feed_rx(&rx_ctx, &frame, 105, &has_fc, &fc) == OD_OK);
    assert(!has_fc);
    assert(rx_ctx.state == OD_ISOTP_RX_DONE);
    assert(rx_ctx.rx_received == 2 && rx_buf[0] == 0x01 && rx_buf[1] == 0x0C);
}

static void test_isotp_multiframe_and_bs(void)
{
    od_isotp_cfg_t tx_cfg, rx_cfg;
    od_isotp_cfg_default(&tx_cfg, 0x7E8, 0x7E0, false);
    od_isotp_cfg_default(&rx_cfg, 0x7E0, 0x7E8, false);
    rx_cfg.fc_block_size = 2;
    rx_cfg.fc_stmin = 5;

    od_isotp_ctx_t tx_ctx, rx_ctx;
    od_isotp_init(&tx_ctx, &tx_cfg);
    od_isotp_init(&rx_ctx, &rx_cfg);

    const uint8_t vin_pdu[20] = {
        0x49, 0x02, 0x01,
        'J','T','D','B','R','3','2','E','5','2','0','1','2','3','4','5','6'
    };
    uint8_t rx_buf[64];
    uint32_t now = 1000;

    assert(od_isotp_begin_rx(&rx_ctx, rx_buf, sizeof(rx_buf), now, 1000) == OD_OK);

    od_can_frame_t f;
    assert(od_isotp_begin_tx(&tx_ctx, vin_pdu, sizeof(vin_pdu), now, &f) == OD_ERR_IN_PROGRESS);
    assert(tx_ctx.state == OD_ISOTP_TX_WAIT_FC);

    bool has_fc = false;
    od_can_frame_t fc;
    assert(od_isotp_feed_rx(&rx_ctx, &f, now + 1, &has_fc, &fc) == OD_ERR_IN_PROGRESS);
    assert(has_fc && (fc.data[0] & 0xF0) == 0x30 && fc.data[1] == 2 && fc.data[2] == 5);

    bool dummy = false;
    od_can_frame_t dummy_f;
    assert(od_isotp_feed_rx(&tx_ctx, &fc, now + 2, &dummy, &dummy_f) == OD_ERR_IN_PROGRESS);
    assert(tx_ctx.state == OD_ISOTP_TX_SENDING_CF);

    now += 2;
    int guard = 0;
    while (rx_ctx.state != OD_ISOTP_RX_DONE && guard++ < 50) {
        bool has_cf = false;
        od_can_frame_t cf;
        od_isotp_poll(&tx_ctx, now, &has_cf, &cf);
        if (has_cf) {
            bool need_fc2 = false;
            od_can_frame_t fc2;
            od_isotp_feed_rx(&rx_ctx, &cf, now, &need_fc2, &fc2);
            if (need_fc2) {
                od_isotp_feed_rx(&tx_ctx, &fc2, now, &dummy, &dummy_f);
            }
        }
        now += 5;
    }

    assert(tx_ctx.state == OD_ISOTP_TX_DONE);
    assert(rx_ctx.state == OD_ISOTP_RX_DONE);
    assert(rx_ctx.rx_received == 20);
    assert(memcmp(rx_buf, vin_pdu, 20) == 0);

    char vin[18];
    assert(od_obd_parse_vin(rx_buf, rx_ctx.rx_received, vin) == OD_OK);
    assert(strcmp(vin, "JTDBR32E520123456") == 0);

    od_isotp_init(&tx_ctx, &tx_cfg);
    assert(od_isotp_begin_tx(&tx_ctx, vin_pdu, sizeof(vin_pdu), 5000, &f) == OD_ERR_IN_PROGRESS);
    assert(od_isotp_poll(&tx_ctx, 5500, &dummy, &dummy_f) == OD_ERR_IN_PROGRESS);
    assert(od_isotp_poll(&tx_ctx, 6001, &dummy, &dummy_f) == OD_ERR_TIMEOUT);
    assert(tx_ctx.state == OD_ISOTP_ERROR);
}

static void test_obd_and_dtc(void)
{
    od_dtc_t d;
    od_dtc_decode(0x03, 0x00, &d); assert(strcmp(d.code, "P0300") == 0);
    od_dtc_decode(0x40, 0x35, &d); assert(strcmp(d.code, "C0035") == 0);
    od_dtc_decode(0x80, 0x01, &d); assert(strcmp(d.code, "B0001") == 0);
    od_dtc_decode(0xC1, 0x00, &d); assert(strcmp(d.code, "U0100") == 0);

    uint8_t dtc_resp[] = { 0x43, 0x02, 0x03, 0x00, 0xC1, 0x00, 0x00, 0x00 };
    od_dtc_t list[4];
    size_t n = od_dtc_parse_response(dtc_resp, sizeof(dtc_resp), true, list, 4);
    assert(n == 2 && strcmp(list[0].code, "P0300") == 0 && strcmp(list[1].code, "U0100") == 0);

    float val = 0.0f;
    uint8_t rpm_raw[2] = { 0x0B, 0xB8 };
    assert(od_pid_convert(0x0C, rpm_raw, 2, &val) == OD_OK);
    assert(fabsf(val - 750.0f) < 0.01f);

    uint8_t cool_raw[1] = { 130 };
    assert(od_pid_convert(0x05, cool_raw, 1, &val) == OD_OK);
    assert(fabsf(val - 90.0f) < 0.01f);

    uint8_t bmp_resp[6] = { 0x41, 0x00, 0xBE, 0x3F, 0xA8, 0x13 };
    uint32_t bmp = 0;
    assert(od_obd_parse_pid_bitmap(bmp_resp, sizeof(bmp_resp), 0x00, &bmp) == OD_OK);
    assert(bmp == 0xBE3FA813U);
}

static void test_uds(void)
{
    uint8_t req[4];
    assert(od_uds_encode_read_did(0xF190, req) == 3);
    assert(req[0] == 0x22 && req[1] == 0xF1 && req[2] == 0x90);

    uint8_t resp[] = { 0x62, 0xF1, 0x90, 'A', 'B', 'C' };
    const uint8_t *data = NULL;
    size_t dlen = 0;
    uint8_t nrc = 0;
    assert(od_uds_decode_read_did(0xF190, resp, sizeof(resp), &data, &dlen, &nrc) == OD_OK);
    assert(dlen == 3 && memcmp(data, "ABC", 3) == 0 && nrc == 0);

    uint8_t neg[] = { 0x7F, 0x22, 0x31 };
    assert(od_uds_decode_read_did(0xF190, neg, sizeof(neg), &data, &dlen, &nrc) == OD_ERR_PROTOCOL);
    assert(nrc == 0x31);

    assert(od_uds_encode_clear_dtc(0xFFFFFF, req) == 4);
    uint8_t clr_ok[] = { 0x54 };
    assert(od_uds_decode_clear_dtc(clr_ok, 1, &nrc) == OD_OK);
}

static void test_kwp_and_j1850(void)
{
    uint8_t start_payload[1] = { 0x81 };
    uint8_t frame[16];
    size_t flen = 0;
    assert(od_kwp_build_frame(0x33, 0xF1, start_payload, 1, frame, sizeof(frame), &flen) == OD_OK);
    assert(flen == 5 && frame[0] == 0xC1 && frame[1] == 0x33 && frame[2] == 0xF1 && frame[3] == 0x81 && frame[4] == 0x66);

    uint8_t out[16];
    size_t olen = 0;
    assert(od_kwp_parse_frame(frame, flen, out, sizeof(out), &olen) == OD_OK);
    assert(olen == 1 && out[0] == 0x81);
    frame[4] ^= 0x01;
    assert(od_kwp_parse_frame(frame, flen, out, sizeof(out), &olen) == OD_ERR_CRC);

    uint8_t bits[10];
    od_kline_5baud_bits(0x33, bits);
    assert(bits[0] == 0 && bits[9] == 1);
    assert(bits[1] == 1 && bits[2] == 1 && bits[3] == 0 && bits[4] == 0 &&
           bits[5] == 1 && bits[6] == 1 && bits[7] == 0 && bits[8] == 0);
    assert(od_kline_classify_keywords(0x08, 0x08) == OD_PROTO_ISO9141_2);
    assert(od_kline_classify_keywords(0x8F, 0xEF) == OD_PROTO_KWP2000_SLOW);

    uint8_t obd_req[2] = { 0x01, 0x00 };
    assert(od_j1850_build_frame(true, obd_req, 2, frame, sizeof(frame), &flen, true) == OD_OK);
    assert(flen == 6 && frame[0] == 0x61 && od_j1850_crc8_check(frame, flen));
    assert(od_j1850_parse_frame(frame, flen, true, out, sizeof(out), &olen) == OD_OK);
    assert(olen == 2 && out[0] == 0x01 && out[1] == 0x00);
}

static void test_ble_frame_and_crc16(void)
{
    const uint8_t check[] = "123456789";
    assert(od_crc16_ccitt_false(check, 9) == 0x29B1U);

    uint8_t payload[] = { 0x01, 0x0C, 0xAA, 0x55 };
    uint8_t wire[OD_BLE_FRAME_MAX_WIRE];
    size_t wlen = od_ble_frame_encode(OD_HS_CMD_OBD_REQ, 0x42, payload, sizeof(payload), wire, sizeof(wire));
    assert(wlen == OD_BLE_FRAME_OVERHEAD + sizeof(payload));

    od_ble_frame_t dec;
    assert(od_ble_frame_decode(wire, wlen, &dec));
    assert(dec.type == OD_HS_CMD_OBD_REQ && dec.seq == 0x42 && dec.payload_len == 4);
    assert(memcmp(dec.payload, payload, 4) == 0);

    wire[5] ^= 0x80;
    assert(!od_ble_frame_decode(wire, wlen, &dec));
}

static od_err_t mock_obd(void *ctx, const uint8_t *req, size_t req_len,
                         uint8_t *resp, size_t max_resp, size_t *resp_len)
{
    (void)ctx; (void)max_resp;
    if (req_len == 2 && req[0] == 0x01 && req[1] == 0x0C) {
        resp[0] = 0x41; resp[1] = 0x0C; resp[2] = 0x0B; resp[3] = 0xB8;
        *resp_len = 4;
        return OD_OK;
    }
    return OD_ERR_NO_DATA;
}

static uint32_t mock_vbat(void *ctx) { (void)ctx; return 12600U; }

static void test_elm327(void)
{
    od_elm_hooks_t hooks = {
        .obd_exchange = mock_obd,
        .read_vbat_mv = mock_vbat,
    };
    od_elm_ctx_t elm;
    od_elm_init(&elm, &hooks);

    char out[128];
    od_elm_process_line(&elm, "ATZ\r", out, sizeof(out));
    assert(strstr(out, "ELM327 v1.5") != NULL && out[strlen(out) - 1] == '>');

    od_elm_process_line(&elm, "ATE0\r", out, sizeof(out));
    assert(strcmp(out, "ATE0\rOK\r\r>") == 0);

    od_elm_process_line(&elm, "ATRV\r", out, sizeof(out));
    assert(strcmp(out, "12.6V\r\r>") == 0);

    od_elm_process_line(&elm, "ATSP6\r", out, sizeof(out));
    assert(strcmp(out, "OK\r\r>") == 0);

    od_elm_process_line(&elm, "ATDP\r", out, sizeof(out));
    assert(strstr(out, "ISO 15765-4 (CAN 11/500)") != NULL);

    od_elm_process_line(&elm, "010C\r", out, sizeof(out));
    assert(strcmp(out, "41 0C 0B B8\r\r>") == 0);

    od_elm_process_line(&elm, "04\r", out, sizeof(out));
    assert(strstr(out, "ERR:USE_AUTH_SVC") != NULL);
}


static void test_obd_mode02_and_mode06(void)
{
    /* Mode 02 freeze frame DTC (PID 02) */
    uint8_t req[3];
    assert(od_obd_encode_mode02(0x02U, 0x00U, req) == 3U);
    assert(req[0] == 0x02U && req[1] == 0x02U && req[2] == 0x00U);

    uint8_t resp_dtc[] = { 0x42, 0x02, 0x00, 0x03, 0x00 }; /* P0300 */
    uint8_t frame_num = 99U;
    od_dtc_t dtc;
    assert(od_obd_decode_mode02_dtc(resp_dtc, sizeof(resp_dtc), &frame_num, &dtc) == OD_OK);
    assert(frame_num == 0U && strcmp(dtc.code, "P0300") == 0);

    uint8_t resp_nodtc[] = { 0x42, 0x02, 0x00, 0x00, 0x00 };
    assert(od_obd_decode_mode02_dtc(resp_nodtc, sizeof(resp_nodtc), &frame_num, &dtc) == OD_ERR_NO_DATA);

    /* Mode 02 freeze frame RPM (PID 0C, frame 1): 0x0BB8 = 3000 -> 750 rpm */
    uint8_t resp_rpm[] = { 0x42, 0x0C, 0x01, 0x0B, 0xB8 };
    float rpm = 0.0f;
    assert(od_obd_decode_mode02_pid(0x0CU, resp_rpm, sizeof(resp_rpm), &frame_num, &rpm) == OD_OK);
    assert(frame_num == 1U && rpm > 749.9f && rpm < 750.1f);

    /* Mode 06 supported MIDs */
    uint8_t resp_mids[] = { 0x46, 0x00, 0xC0, 0x00, 0x00, 0x01 };
    uint32_t bm = 0U;
    assert(od_obd_parse_mode06_supported_mids(resp_mids, sizeof(resp_mids), 0x00U, &bm) == OD_OK);
    assert(bm == 0xC0000001UL);

    /* Mode 06 monitor results: 2 records (one unsigned pass, one signed fail) */
    uint8_t resp_m6[] = {
        0x46,
        /* Rec 0: MID=0x01, TID=0x81, UASID=0x0B (0.001V unsigned), val=450mV, min=100mV, max=900mV -> PASS */
        0x01, 0x81, 0x0B, 0x01, 0xC2, 0x00, 0x64, 0x03, 0x84,
        /* Rec 1: MID=0x02, TID=0x05, UASID=0x96 (0.1C signed), val=-50 (-5.0C), min=0, max=1000 (100C) -> FAIL */
        0x02, 0x05, 0x96, 0xFF, 0xCE, 0x00, 0x00, 0x03, 0xE8,
    };
    od_obd_mode06_record_t recs[4];
    size_t cnt = 0U;
    assert(od_obd_parse_mode06(resp_m6, sizeof(resp_m6), recs, 4U, &cnt) == OD_OK);
    assert(cnt == 2U);
    assert(recs[0].mid == 0x01U && recs[0].tid == 0x81U && recs[0].valid_uasid && recs[0].passed);
    assert(recs[0].value > 0.449f && recs[0].value < 0.451f && strcmp(recs[0].unit, "V") == 0);
    assert(recs[1].mid == 0x02U && recs[1].valid_uasid && !recs[1].passed);
    assert(recs[1].value > -5.1f && recs[1].value < -4.9f && strcmp(recs[1].unit, "C") == 0);
}

static void test_uds_v05(void)
{
    /* 0x10 DiagnosticSessionControl */
    uint8_t req2[2];
    assert(od_uds_encode_session_ctrl(OD_UDS_SESSION_EXTENDED, req2) == 2U);
    assert(req2[0] == 0x10U && req2[1] == 0x03U);
    uint8_t sess_resp[] = { 0x50, 0x03, 0x00, 0x32, 0x01, 0xF4 }; /* P2=50ms, P2*=5000ms */
    uint16_t p2 = 0, p2s = 0;
    uint8_t nrc = 0;
    assert(od_uds_decode_session_ctrl(OD_UDS_SESSION_EXTENDED, sess_resp, sizeof(sess_resp), &p2, &p2s, &nrc) == OD_OK);
    assert(p2 == 50U && p2s == 5000U && nrc == 0U);

    /* 0x3E TesterPresent */
    assert(od_uds_encode_tester_present(true, req2) == 2U);
    assert(req2[0] == 0x3EU && req2[1] == 0x80U);
    uint8_t tp_resp[] = { 0x7E, 0x00 };
    assert(od_uds_decode_tester_present(tp_resp, sizeof(tp_resp), &nrc) == OD_OK);

    /* 0x27 SecurityAccess + example XOR stub */
    uint8_t sec_req[16];
    assert(od_uds_encode_sec_req_seed(0x01U, NULL, 0U, sec_req, sizeof(sec_req)) == 2U);
    assert(sec_req[0] == 0x27U && sec_req[1] == 0x01U);
    uint8_t seed_resp[] = { 0x67, 0x01, 0x11, 0x22, 0x33, 0x44 };
    const uint8_t *seed = NULL;
    size_t seed_len = 0U;
    assert(od_uds_decode_sec_seed(0x01U, seed_resp, sizeof(seed_resp), &seed, &seed_len, &nrc) == OD_OK);
    assert(seed_len == 4U && seed[0] == 0x11U && seed[3] == 0x44U);

    uint8_t key[8];
    size_t key_len = 0U;
    assert(od_uds_key_algo_example_xor(0x01U, seed, seed_len, key, sizeof(key), &key_len, NULL) == OD_OK);
    assert(key_len == 4U && key[0] == (0x11U ^ 0x5BU) && key[3] == (0x44U ^ 0x5BU));
    assert(od_uds_encode_sec_send_key(0x01U, key, key_len, sec_req, sizeof(sec_req)) == 6U);
    assert(sec_req[0] == 0x27U && sec_req[1] == 0x02U);
    uint8_t key_resp[] = { 0x67, 0x02 };
    assert(od_uds_decode_sec_key_resp(0x01U, key_resp, sizeof(key_resp), &nrc) == OD_OK);
    uint8_t key_neg[] = { 0x7F, 0x27, 0x35 }; /* invalidKey */
    assert(od_uds_decode_sec_key_resp(0x01U, key_neg, sizeof(key_neg), &nrc) == OD_ERR_PROTOCOL && nrc == 0x35U);

    /* 0x11 ECUReset & write/actuation SID gating */
    assert(od_uds_encode_ecu_reset(OD_UDS_RESET_SOFT, req2) == 2U);
    uint8_t rst_resp[] = { 0x51, 0x03 };
    assert(od_uds_decode_ecu_reset(OD_UDS_RESET_SOFT, rst_resp, sizeof(rst_resp), &nrc) == OD_OK);

    assert(od_uds_is_write_or_actuation_sid(0x11U));
    assert(od_uds_is_write_or_actuation_sid(0x14U));
    assert(od_uds_is_write_or_actuation_sid(0x2EU));
    assert(od_uds_is_write_or_actuation_sid(0x2FU));
    assert(od_uds_is_write_or_actuation_sid(0x31U));
    assert(od_uds_is_write_or_actuation_sid(0x34U));
    assert(od_uds_is_write_or_actuation_sid(0x37U));
    assert(!od_uds_is_write_or_actuation_sid(0x22U));
    assert(!od_uds_is_write_or_actuation_sid(0x19U));
    assert(!od_uds_is_write_or_actuation_sid(0x10U));
    assert(!od_uds_is_write_or_actuation_sid(0x3EU));
}

static void test_j1850_vpw_rx(void)
{
    /* Standard OBD-II VPW response: 48 6B 10 41 0C 0B B8 + CRC */
    const uint8_t frame[] = { 0x48, 0x6B, 0x10, 0x41, 0x0C, 0x0B, 0xB8 };
    od_pulse_t pulses[128];
    size_t n = 0U;
    assert(od_j1850_vpw_encode_pulses(frame, sizeof(frame), true, true, pulses, 128U, &n) == OD_OK);

    od_j1850_vpw_rx_t rx;
    assert(od_j1850_vpw_decode_pulses(pulses, n, true, true, &rx) == OD_OK);
    assert(rx.crc_ok && !rx.has_ifr && rx.len == sizeof(frame));
    assert(memcmp(rx.data, frame, sizeof(frame)) == 0);

    /* Add timing jitter (+10 us / -10 us within SAE J1850 tolerances) */
    for (size_t i = 1U; i + 1U < n; i++) {
        pulses[i].duration_us = (uint16_t)(pulses[i].duration_us + ((i & 1U) ? 10U : (uint16_t)-10));
    }
    assert(od_j1850_vpw_decode_pulses(pulses, n, true, true, &rx) == OD_OK);
    assert(rx.len == sizeof(frame) && memcmp(rx.data, frame, sizeof(frame)) == 0);

    /* Inverted polarity (active_low) */
    assert(od_j1850_vpw_encode_pulses(frame, sizeof(frame), true, false, pulses, 128U, &n) == OD_OK);
    assert(od_j1850_vpw_decode_pulses(pulses, n, false, true, &rx) == OD_OK);
    assert(rx.len == sizeof(frame) && memcmp(rx.data, frame, sizeof(frame)) == 0);

    /* EOD + 1-byte IFR (0x10) + EOF */
    assert(od_j1850_vpw_encode_pulses(frame, sizeof(frame), true, true, pulses, 128U, &n) == OD_OK);
    /* Replace final EOF (280 us passive) with EOD (200 us passive), then append 1 byte 0x10 + EOF */
    size_t pos = n - 1U;
    pulses[pos++] = (od_pulse_t){ .level = 0, .duration_us = 200 }; /* EOD */
    uint8_t ifr_byte = 0x10U;
    bool next_act = true;
    for (int b = 7; b >= 0; b--) {
        bool one = ((ifr_byte >> b) & 1U) != 0U;
        pulses[pos].level = next_act ? 1U : 0U;
        pulses[pos].duration_us = next_act ? (one ? 64U : 128U) : (one ? 128U : 64U);
        pos++;
        next_act = !next_act;
    }
    pulses[pos++] = (od_pulse_t){ .level = 0, .duration_us = 280 }; /* EOF */
    assert(od_j1850_vpw_decode_pulses(pulses, pos, true, true, &rx) == OD_OK);
    assert(rx.has_ifr && rx.ifr_len == 1U && rx.ifr[0] == 0x10U);
    assert(rx.len == sizeof(frame) && memcmp(rx.data, frame, sizeof(frame)) == 0);

    /* Corrupt CRC -> OD_ERR_CRC */
    uint8_t bad_frame[8];
    memcpy(bad_frame, frame, sizeof(frame));
    bad_frame[7] = (uint8_t)(od_j1850_crc8(frame, sizeof(frame)) ^ 0xFFU);
    assert(od_j1850_vpw_encode_pulses(bad_frame, sizeof(bad_frame), false, true, pulses, 128U, &n) == OD_OK);
    assert(od_j1850_vpw_decode_pulses(pulses, n, true, true, &rx) == OD_ERR_CRC);
}

static void test_sniffer_protos(void)
{
    od_sniff_frame_t f = {
        .ts_us = 12345678ULL,
        .id = 0x7E8U,
        .bus = 0U,
        .extd = false,
        .rtr = false,
        .dlc = 4U,
        .data = { 0x03, 0x41, 0x0C, 0x1A },
    };

    /* SLCAN round-trip */
    char sl[64];
    size_t sl_len = od_slcan_format_frame(&f, true, sl, sizeof(sl));
    assert(sl_len > 0U && strncmp(sl, "t7E8403410C1A", 13) == 0);
    od_sniff_frame_t parsed;
    assert(od_slcan_parse_frame(sl, &parsed) == OD_OK);
    assert(parsed.id == 0x7E8U && !parsed.extd && parsed.dlc == 4U && parsed.data[2] == 0x0CU);

    /* Extended 29-bit SLCAN */
    od_sniff_frame_t fe = { .ts_us = 5000ULL, .id = 0x18DAF110U, .bus = 1U, .extd = true, .dlc = 2U, .data = { 0xAA, 0x55 } };
    assert(od_slcan_format_frame(&fe, false, sl, sizeof(sl)) > 0U);
    assert(strcmp(sl, "T18DAF1102AA55\r") == 0);
    assert(od_slcan_parse_frame(sl, &parsed) == OD_OK);
    assert(parsed.extd && parsed.id == 0x18DAF110U && parsed.dlc == 2U && parsed.data[1] == 0x55U);

    /* SavvyCAN GVRET binary frame */
    uint8_t gv[32];
    size_t gv_len = od_gvret_encode_can_frame(&f, gv, sizeof(gv));
    assert(gv_len == 16U && gv[0] == 0xF1U && gv[1] == 0x00U && gv[10] == 0x04U && gv[11] == 0x03U);
    uint8_t ka[4];
    assert(od_gvret_encode_keepalive(ka) == 4U && ka[2] == 0xA5U && ka[3] == 0xA5U);

    /* Linux candump format */
    char cd[80];
    size_t cd_len = od_candump_format_frame(&f, cd, sizeof(cd));
    assert(cd_len > 0U && strcmp(cd, "(12.345678) can0 7E8#03410C1A\n") == 0);
}

static void test_canfd_sniffer_protos(void)
{
    /* Classic record stays 17 bytes and byte-identical to v0.6 */
    od_sniff_frame_t c = { .ts_us = 0x01020304ULL, .id = 0x7E8U, .bus = 1U, .dlc = 4U,
                           .data = { 0x03, 0x41, 0x0C, 0x1A } };
    uint8_t rec[80];
    size_t n = od_sniff_record_encode(&c, rec, sizeof(rec));
    assert(n == 17U && rec[8] == (0x04U | 0x10U) && rec[9] == 0x03U && rec[12] == 0x1AU && rec[16] == 0U);

    /* 64-byte FD frame with BRS */
    od_sniff_frame_t f = { .ts_us = 1000ULL, .id = 0x18DAF110U, .bus = 1U, .extd = true,
                           .dlc = 15U, .len = 64U, .fd = true, .brs = true };
    for (uint8_t i = 0; i < 64U; i++) f.data[i] = i;
    assert(od_sniff_frame_len(&f) == 64U);
    n = od_sniff_record_encode(&f, rec, sizeof(rec));
    assert(n == 75U && (rec[8] & OD_SNIFF_FLAG_FD) && (rec[8] & 0x0FU) == 15U && (rec[8] & 0x80U));
    assert(rec[9] == 64U && rec[10] == OD_SNIFF_FDFLAG_BRS && rec[11] == 0U && rec[74] == 63U);

    /* Legacy init of an FD frame without len: length derived from DLC code */
    od_sniff_frame_t g = { .id = 0x123U, .dlc = 9U, .fd = true };
    assert(od_sniff_frame_len(&g) == 12U);
    assert(od_can_dlc_to_len(13U, true) == 32U && od_can_len_to_dlc(30U) == 13U && od_can_len_to_dlc(64U) == 15U);

    /* GVRET: classic unchanged, FD uses opcode 0x14 */
    uint8_t gv[96];
    assert(od_gvret_encode_can_frame(&c, gv, sizeof(gv)) == 16U);
    assert(od_gvret_encode_any_frame(&c, gv, sizeof(gv)) == 16U && gv[1] == 0x00U);
    n = od_gvret_encode_any_frame(&f, gv, sizeof(gv));
    assert(n == 77U && gv[0] == 0xF1U && gv[1] == 0x14U && gv[10] == 64U && gv[11] == 1U);
    assert(gv[12] == 0U && gv[75] == 63U && gv[76] == 0U);
    assert(od_gvret_encode_can_frame(&f, gv, sizeof(gv)) == 0U); /* classic encoder refuses FD */

    /* SLCAN FD: 'B' = extended FD with BRS, DLC F = 64 bytes; round trip */
    char sl[200];
    n = od_slcan_format_frame(&f, false, sl, sizeof(sl));
    assert(n > 0U && sl[0] == 'B' && strncmp(sl + 1, "18DAF110F000102", 15) == 0);
    od_sniff_frame_t p;
    assert(od_slcan_parse_frame(sl, &p) == OD_OK);
    assert(p.fd && p.brs && p.extd && p.len == 64U && p.data[63] == 63U && p.id == 0x18DAF110U);
    od_sniff_frame_t d = { .id = 0x321U, .dlc = 10U, .len = 16U, .fd = true };
    n = od_slcan_format_frame(&d, false, sl, sizeof(sl));
    assert(n > 0U && strncmp(sl, "d321A", 5) == 0);

    /* candump FD: ## + flags nibble */
    char cd[220];
    n = od_candump_format_frame(&f, cd, sizeof(cd));
    assert(n > 0U && strncmp(cd, "(0.001000) can1 18DAF110##1", 27) == 0);
    n = od_candump_format_frame(&c, cd, sizeof(cd));
    assert(n > 0U && strcmp(cd, "(16.909060) can1 7E8#03410C1A\n") == 0);
    printf("PASS: CAN FD sniffer protocol encoding (64-byte payloads\n");
}

int main(void)
{
    test_isotp_single_frame();
    test_isotp_multiframe_and_bs();
    test_obd_and_dtc();
    test_uds();
    test_kwp_and_j1850();
    test_ble_frame_and_crc16();
    test_elm327();
    test_obd_mode02_and_mode06();
    test_uds_v05();
    test_j1850_vpw_rx();
    test_sniffer_protos();
    test_canfd_sniffer_protos();
    printf("ALL libopendiag UNIT TESTS PASSED (v%u.%u.%u)\n",
           (unsigned)(od_api_version() >> 16),
           (unsigned)((od_api_version() >> 8) & 0xFFU),
           (unsigned)(od_api_version() & 0xFFU));
    return 0;
}
