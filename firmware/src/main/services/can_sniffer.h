/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * OpenDIAG Firmware v0.8 — Dual-Bus Raw CAN Sniffer & PSRAM Ring Buffer Logger
 * Authors: 郭知秋, Grok Bot
 */

#ifndef OPENDIAG_CAN_SNIFFER_H
#define OPENDIAG_CAN_SNIFFER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "opendiag.h"
#include "drivers/drv_twai.h"

#define CAN_SNIFFER_MAX_FILTERS     8U
#define CAN_SNIFFER_LOG_PATH        "/storage/canlog.log"
#define CAN_SNIFFER_LOG_MAX_BYTES   (512U * 1024U)
#define CAN_SNIFFER_BUS_MASK_CAN0   0x01U
#define CAN_SNIFFER_BUS_MASK_CAN1   0x02U
#define CAN_SNIFFER_BUS_MASK_BOTH   0x03U

typedef struct {
    uint32_t id;
    uint32_t mask;   /* 1 bits must match; 0 bits are don't-care */
    bool     extd;
} can_sniff_filter_t;

typedef struct {
    bool               running;
    bool               listen_only;
    bool               log_to_file;
    bool               stream_ble;
    bool               stream_usb;
    od_can_bus_t       bus;
    uint8_t            bus_mask;
    drv_twai_bitrate_t bitrate;
    drv_twai_bitrate_t bitrate1;
    uint32_t           rx_count;
    uint32_t           dropped_count;
    uint32_t           ring_capacity;
    uint32_t           ring_used;
    uint32_t           log_bytes;
    uint8_t            filter_count;
} can_sniffer_status_t;

typedef void (*can_sniffer_cb_t)(const od_sniff_frame_t *frame, void *user_ctx);

esp_err_t can_sniffer_init(void);
esp_err_t can_sniffer_set_ble_cb(can_sniffer_cb_t cb, void *ctx);
esp_err_t can_sniffer_set_usb_cb(can_sniffer_cb_t cb, void *ctx);

esp_err_t can_sniffer_clear_filters(void);
esp_err_t can_sniffer_add_filter(uint32_t id, uint32_t mask, bool extd);

esp_err_t can_sniffer_start(od_can_bus_t bus, drv_twai_bitrate_t bitrate,
                            bool listen_only, bool log_to_file,
                            bool stream_ble, bool stream_usb);
esp_err_t can_sniffer_start_mask(uint8_t bus_mask,
                                 drv_twai_bitrate_t br0, drv_twai_bitrate_t br1,
                                 bool listen0, bool listen1,
                                 bool log_to_file, bool stream_ble, bool stream_usb);
esp_err_t can_sniffer_stop(void);
bool      can_sniffer_is_running(void);
void      can_sniffer_get_status(can_sniffer_status_t *out_status);

/* Read up to max_frames oldest buffered frames from PSRAM ring buffer (popping them) */
size_t    can_sniffer_pop_frames(od_sniff_frame_t *out_frames, size_t max_frames);
void      can_sniffer_clear_ring(void);
/* Like pop_frames, but stops before the encoded records would exceed budget bytes. */
size_t    can_sniffer_pop_frames_fit(od_sniff_frame_t *out_frames, size_t max_frames, size_t budget);

/* Read chunk from /storage/canlog.log (candump text format) */
esp_err_t can_sniffer_read_log(uint32_t offset, uint8_t *out_buf, size_t max_len, size_t *out_len);
esp_err_t can_sniffer_clear_log(void);

#endif /* OPENDIAG_CAN_SNIFFER_H */
