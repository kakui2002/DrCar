/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: ESP-IDF K-Line handshake adapter by 郭知秋, Grok Bot;
 *             Handshake sequence ported from muki01/OBD2_K-line_Reader (commit 1d9f569, GPL-3.0).
 */

#include "kwp_hw.h"
#include "drivers/drv_kline.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

od_err_t kwp_hw_init_5baud(uint8_t address, od_protocol_t *detected, uint8_t *out_kw1, uint8_t *out_kw2)
{
    if (!drv_kline_is_ready()) return OD_ERR_NO_HW;
    if (drv_kline_send_5baud(address) != ESP_OK) return OD_ERR_BUS;

    uint8_t sync = 0;
    if (drv_kline_read(&sync, 1, 350) != 1 || sync != 0x55U) {
        return OD_ERR_TIMEOUT;
    }

    uint8_t kw[2] = {0};
    if (drv_kline_read(kw, 2, 100) != 2) {
        return OD_ERR_TIMEOUT;
    }
    if (out_kw1) *out_kw1 = kw[0];
    if (out_kw2) *out_kw2 = kw[1];

    vTaskDelay(pdMS_TO_TICKS(30));
    uint8_t inv_kw2 = (uint8_t)(~kw[1]);
    if (drv_kline_write(&inv_kw2, 1, 0, true) != ESP_OK) return OD_ERR_BUS;

    uint8_t inv_addr = 0;
    if (drv_kline_read(&inv_addr, 1, 100) != 1 || inv_addr != (uint8_t)(~address)) {
        return OD_ERR_PROTOCOL;
    }

    if (detected) *detected = od_kline_classify_keywords(kw[0], kw[1]);
    vTaskDelay(pdMS_TO_TICKS(OD_KLINE_P3_MIN_MS));
    return OD_OK;
}

od_err_t kwp_hw_init_fast(void)
{
    if (!drv_kline_is_ready()) return OD_ERR_NO_HW;
    if (drv_kline_fast_init_pulse() != ESP_OK) return OD_ERR_BUS;

    uint8_t start_req[1] = { 0x81U };
    uint8_t frame[16];
    size_t flen = 0;
    od_kwp_build_frame(0x33U, 0xF1U, start_req, 1, frame, sizeof(frame), &flen);
    if (drv_kline_write(frame, flen, OD_KLINE_P4_MIN_MS, true) != ESP_OK) {
        return OD_ERR_BUS;
    }

    uint8_t rx[32];
    int n = drv_kline_read(rx, sizeof(rx), 150);
    if (n < 5) return OD_ERR_TIMEOUT;

    uint8_t payload[16];
    size_t plen = 0;
    od_err_t err = od_kwp_parse_frame(rx, (size_t)n, payload, sizeof(payload), &plen);
    if (err != OD_OK) return err;
    if (plen < 1 || payload[0] != 0xC1U) return OD_ERR_PROTOCOL;

    vTaskDelay(pdMS_TO_TICKS(OD_KLINE_P3_MIN_MS));
    return OD_OK;
}

od_err_t kwp_hw_exchange(od_protocol_t proto, const uint8_t *req, size_t req_len,
                         uint8_t *resp, size_t max_resp, size_t *resp_len, uint32_t timeout_ms)
{
    if (!drv_kline_is_ready()) return OD_ERR_NO_HW;

    uint8_t tx[264];
    size_t tx_len = 0;
    od_err_t err = (proto == OD_PROTO_ISO9141_2)
        ? od_iso9141_build_frame(req, req_len, tx, sizeof(tx), &tx_len)
        : od_kwp_build_frame(0x33U, 0xF1U, req, req_len, tx, sizeof(tx), &tx_len);
    if (err != OD_OK) return err;

    drv_kline_flush_rx();
    if (drv_kline_write(tx, tx_len, OD_KLINE_P4_MIN_MS, true) != ESP_OK) {
        return OD_ERR_BUS;
    }

    uint8_t rx[264];
    int first = drv_kline_read(rx, 1, timeout_ms);
    if (first <= 0) return OD_ERR_TIMEOUT;
    size_t rx_total = (size_t)first;

    while (rx_total < sizeof(rx)) {
        int n = drv_kline_read(&rx[rx_total], sizeof(rx) - rx_total, OD_KLINE_P1_MAX_MS + 10);
        if (n <= 0) break;
        rx_total += (size_t)n;
    }

    return (proto == OD_PROTO_ISO9141_2)
        ? od_iso9141_parse_frame(rx, rx_total, resp, max_resp, resp_len)
        : od_kwp_parse_frame(rx, rx_total, resp, max_resp, resp_len);
}
