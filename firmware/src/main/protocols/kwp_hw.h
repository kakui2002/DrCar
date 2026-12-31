/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: ESP-IDF K-Line handshake & exchange adapter by 郭知秋, Grok Bot;
 *             5-baud init & KW1/KW2 flow ported from muki01/OBD2_K-line_Reader (GPL-3.0).
 */

#ifndef OPENDIAG_KWP_HW_H
#define OPENDIAG_KWP_HW_H

#include <stddef.h>
#include <stdint.h>
#include "opendiag.h"

od_err_t kwp_hw_init_5baud(uint8_t address, od_protocol_t *detected, uint8_t *out_kw1, uint8_t *out_kw2);
od_err_t kwp_hw_init_fast(void);
od_err_t kwp_hw_exchange(od_protocol_t proto, const uint8_t *req, size_t req_len,
                         uint8_t *resp, size_t max_resp, size_t *resp_len, uint32_t timeout_ms);

#endif /* OPENDIAG_KWP_HW_H */
