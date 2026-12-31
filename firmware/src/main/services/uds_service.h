/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Written by 郭知秋, Grok Bot (thin wrapper over libopendiag + proto_manager)
 *
 * UDS (ISO 14229) service layer:
 *  - Read services: 0x22 ReadDID, 0x19 ReadDTC
 *  - Session & Keep-Alive: 0x10 DiagnosticSessionControl, 0x3E TesterPresent (auto task)
 *  - SecurityAccess: 0x27 pluggable seed/key framework (ships only clearly-labeled example XOR stub)
 *  - Write/Actuation gating: 0x11, 0x14, 0x2E, 0x2F, 0x31, 0x34..0x37 are DISABLED by default
 *    and require ATECC608B challenge-response write session (auth_write_is_granted()).
 */

#ifndef OPENDIAG_UDS_SERVICE_H
#define OPENDIAG_UDS_SERVICE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "opendiag.h"

typedef struct {
    uint32_t tx_id;
    uint32_t rx_id;
    bool     extd;
} uds_ecu_addr_t;

void     uds_service_init(void);
void     uds_on_disconnect(void);

void     uds_set_ecu_addr(const uds_ecu_addr_t *addr);
void     uds_get_ecu_addr(uds_ecu_addr_t *out_addr);
uint8_t  uds_get_active_session(void);
bool     uds_is_keepalive_running(void);

od_err_t uds_read_did(uint16_t did, uint8_t *out_data, size_t max_len, size_t *out_len);
od_err_t uds_read_dtc(uint8_t subfunc, uint8_t status_mask, uint8_t *out_data, size_t max_len, size_t *out_len);
od_err_t uds_clear_dtc(uint32_t group_of_dtc, bool app_confirmed);

/* 0x10 DiagnosticSessionControl (auto-starts 0x3E keep-alive when session != 0x01) */
od_err_t uds_session_control(uint8_t session, uint16_t *out_p2_ms, uint16_t *out_p2star_ms, uint8_t *out_nrc);
/* 0x3E TesterPresent */
od_err_t uds_tester_present(bool suppress_pos_resp, uint8_t *out_nrc);
void     uds_stop_keepalive(void);

/* 0x27 SecurityAccess pluggable algorithm registry */
od_err_t uds_register_key_algo(const char *name, od_uds_key_algo_fn fn, void *user_ctx);
od_err_t uds_security_access_unlock(uint8_t level, const char *algo_name,
                                    const uint8_t *data_rec, size_t data_len, uint8_t *out_nrc);
od_err_t uds_security_access_request_seed(uint8_t level, const uint8_t *data_rec, size_t data_len,
                                          uint8_t *out_seed, size_t max_seed, size_t *out_seed_len,
                                          uint8_t *out_nrc);
od_err_t uds_security_access_send_key(uint8_t level, const uint8_t *key, size_t key_len,
                                      uint8_t *out_nrc);

/* 0x11 ECUReset (gated by ATECC608B write permission) */
od_err_t uds_ecu_reset(uint8_t reset_type, uint8_t *out_nrc);

/* Raw UDS exchange (blocks write/actuation SIDs unless auth_write_is_granted(); always blocks 0x14) */
od_err_t uds_raw_exchange(const uint8_t *req, size_t req_len,
                          uint8_t *resp, size_t max_resp, size_t *resp_len, uint32_t timeout_ms);

#endif /* OPENDIAG_UDS_SERVICE_H */
