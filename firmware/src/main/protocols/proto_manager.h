/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Written by 郭知秋, Grok Bot (thin ESP-IDF adapter over libopendiag)
 */

#ifndef OPENDIAG_PROTO_MANAGER_H
#define OPENDIAG_PROTO_MANAGER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "opendiag.h"
#include "drivers/drv_twai.h"

/* Firmware-local status; libopendiag errors end at -10. */
#define PROTO_ERR_BUSY ((od_err_t)-11)

void          proto_manager_init(void);
od_protocol_t proto_manager_get_active(void);
od_err_t      proto_manager_set_protocol(od_protocol_t proto);
od_err_t      proto_manager_auto_detect(od_protocol_t *detected);

od_err_t      proto_manager_exchange(const uint8_t *req, size_t req_len,
                                     uint8_t *resp, size_t max_resp, size_t *resp_len,
                                     uint32_t timeout_ms);

od_err_t      proto_manager_uds_exchange(uint32_t tx_id, uint32_t rx_id, bool extd,
                                         const uint8_t *req, size_t req_len,
                                         uint8_t *resp, size_t max_resp, size_t *resp_len,
                                         uint32_t timeout_ms);

/* Select a CAN bus and restrict subsequent auto-detection to that bus. */
od_err_t proto_manager_select_can(od_can_bus_t bus, drv_twai_bitrate_t bitrate);
/* Restore automatic detection: CAN0, then CAN1, then legacy protocols. */
od_err_t proto_manager_can_auto(void);
bool     proto_manager_can_is_manual(void);

#endif /* OPENDIAG_PROTO_MANAGER_H */
