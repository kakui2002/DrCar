/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Written by 郭知秋, Grok Bot (thin wrapper over libopendiag + proto_manager)
 */

#ifndef OPENDIAG_OBD_SERVICE_H
#define OPENDIAG_OBD_SERVICE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "opendiag.h"

od_err_t obd_mode01_query(uint8_t pid, uint8_t *out_data, size_t max_len, size_t *out_len);
od_err_t obd_mode01_supported_pids(uint8_t base_pid, uint32_t *out_bitmap);
od_err_t obd_mode02_read_dtc(uint8_t frame_num, od_dtc_t *out_dtc);
od_err_t obd_mode02_query_pid(uint8_t pid, uint8_t frame_num, float *out_value,
                              uint8_t *out_raw, size_t max_raw, size_t *out_raw_len);
od_err_t obd_read_dtcs(uint8_t mode, od_dtc_t *out_dtcs, size_t max_dtcs, size_t *out_count);
od_err_t obd_mode04_clear_dtcs(bool app_confirmed);
od_err_t obd_mode06_supported_mids(uint8_t base_mid, uint32_t *out_bitmap);
od_err_t obd_mode06_query_mid(uint8_t mid, od_obd_mode06_record_t *out_recs,
                              size_t max_recs, size_t *out_count);
od_err_t obd_mode09_read_vin(char out_vin[18]);

#endif /* OPENDIAG_OBD_SERVICE_H */
