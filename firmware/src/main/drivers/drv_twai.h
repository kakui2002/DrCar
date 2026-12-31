/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Clean-room pure-C implementation by 郭知秋, Grok Bot.
 *
 * Dual-bus CAN manager:
 *   - CAN0: ESP32-S3 TWAI controller (IO4 TX / IO5 RX, 74HC595 bit 9 CAN0_S)
 *   - CAN1: Dedicated SPI2 MCP2518FD controller (CS=IO6, INT=IO7, 74HC595 bit 10 CAN1_S)
 *
 * Both buses can operate simultaneously. Legacy drv_twai_* functions act on the
 * currently selected diagnostic bus (default CAN0) without disturbing the other bus.
 */

#ifndef OPENDIAG_DRV_TWAI_H
#define OPENDIAG_DRV_TWAI_H

#include "esp_err.h"
#include <stdint.h>
#include <stdbool.h>

/* Returned without waiting when another task holds the CAN transaction lock. */
#define DRV_TWAI_ERR_BUSY     ESP_ERR_INVALID_STATE
#define DRV_TWAI_BITRATE_KEEP ((drv_twai_bitrate_t)0)

typedef enum {
    OD_CAN_BUS0 = 0,
    OD_CAN_BUS1 = 1,
} od_can_bus_t;

typedef enum {
    DRV_TWAI_BITRATE_125K = 125000,
    DRV_TWAI_BITRATE_250K = 250000,
    DRV_TWAI_BITRATE_500K = 500000,
    DRV_TWAI_BITRATE_1M   = 1000000,
} drv_twai_bitrate_t;

#define DRV_CAN_MAX_DATA 64U

/* v0.7: classic CAN and CAN FD frames.
 *   dlc  : DLC code 0..15 (classic 0..8)
 *   len  : payload length in bytes (0..64). 0 with dlc > 0 means "derive from dlc"
 *          so classic v0.6 callers that only set dlc stay compatible.
 *   fd   : CAN FD frame (FDF)
 *   brs  : bit-rate switch (FD only)
 *   esi  : error-state indicator (FD RX only) */
typedef struct {
    uint32_t id;
    bool     extd;
    bool     rtr;
    uint8_t  dlc;
    uint8_t  data[DRV_CAN_MAX_DATA];
    uint8_t  len;
    bool     fd;
    bool     brs;
    bool     esi;
} drv_twai_frame_t;

static inline uint8_t drv_can_dlc_to_len(uint8_t dlc, bool fd)
{
    static const uint8_t fd_len[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64 };
    if (fd) return fd_len[dlc & 0x0FU];
    return (dlc > 8U) ? 8U : dlc;
}

static inline uint8_t drv_can_len_to_dlc(uint8_t len)
{
    if (len <= 8U)  return len;
    if (len <= 12U) return 9U;
    if (len <= 16U) return 10U;
    if (len <= 20U) return 11U;
    if (len <= 24U) return 12U;
    if (len <= 32U) return 13U;
    if (len <= 48U) return 14U;
    return 15U;
}

/* Payload length of a frame, honouring the v0.6 convention (len unset -> from dlc). */
static inline uint8_t drv_can_frame_len(const drv_twai_frame_t *f)
{
    if (f->fd) {
        uint8_t n = (f->len != 0U) ? f->len : drv_can_dlc_to_len(f->dlc, true);
        return (n > DRV_CAN_MAX_DATA) ? (uint8_t)DRV_CAN_MAX_DATA : n;
    }
    uint8_t n = (f->len != 0U) ? f->len : f->dlc;
    return (n > 8U) ? 8U : n;
}

typedef struct {
    od_can_bus_t       bus;
    drv_twai_bitrate_t bitrate;
    bool               ready;
    const char        *backend;
} drv_twai_status_t;

typedef struct {
    uint32_t acceptance_code;
    uint32_t acceptance_mask;
    bool     single_filter;
} drv_twai_filter_t;

/* Create the mutex before concurrent tasks start. Idempotent. */
esp_err_t drv_twai_lock_init(void);

/* Recursive, task-owned transaction. Other tasks receive DRV_TWAI_ERR_BUSY. */
esp_err_t drv_twai_transaction_begin(void);
void      drv_twai_transaction_end(void);

/* --- Per-bus simultaneous dual-CAN API (V2.2+) --- */
esp_err_t drv_twai_bus_init(od_can_bus_t bus, drv_twai_bitrate_t bitrate, bool accept_all);
esp_err_t drv_twai_bus_deinit(od_can_bus_t bus);
esp_err_t drv_twai_bus_reconfigure(od_can_bus_t bus, drv_twai_bitrate_t bitrate,
                                   uint32_t accept_code, uint32_t accept_mask);
esp_err_t drv_twai_bus_set_listen_only(od_can_bus_t bus, bool listen_only);
bool      drv_twai_bus_is_listen_only(od_can_bus_t bus);
esp_err_t drv_twai_bus_get_status(od_can_bus_t bus, drv_twai_status_t *status);
bool      drv_twai_bus_is_ready(od_can_bus_t bus);
esp_err_t drv_twai_bus_send(od_can_bus_t bus, const drv_twai_frame_t *frame, uint32_t timeout_ms);
esp_err_t drv_twai_bus_receive(od_can_bus_t bus, drv_twai_frame_t *frame, uint32_t timeout_ms);
esp_err_t drv_twai_bus_clear_rx_queue(od_can_bus_t bus);
esp_err_t drv_twai_bus_enter_sleep(od_can_bus_t bus);

/* --- Selected-bus compatibility API (acts on the selected diagnostic bus) --- */
esp_err_t drv_twai_init(drv_twai_bitrate_t bitrate, bool accept_all);
esp_err_t drv_twai_deinit(void);
esp_err_t drv_twai_reconfigure(drv_twai_bitrate_t bitrate, uint32_t accept_code, uint32_t accept_mask);

/* Selects the diagnostic bus (starts/reconfigures it without stopping the other bus). */
esp_err_t drv_twai_select_bus(od_can_bus_t bus);
esp_err_t drv_twai_select_bus_bitrate(od_can_bus_t bus, drv_twai_bitrate_t bitrate);
esp_err_t drv_twai_get_status(drv_twai_status_t *status);
bool      drv_twai_is_ready(void);
esp_err_t drv_twai_send(const drv_twai_frame_t *frame, uint32_t timeout_ms);
esp_err_t drv_twai_receive(drv_twai_frame_t *frame, uint32_t timeout_ms);
esp_err_t drv_twai_clear_rx_queue(void);

/* Listen-only mode for the currently selected bus */
esp_err_t drv_twai_set_listen_only(bool listen_only);
bool      drv_twai_is_listen_only(void);

/* Microsecond timestamp (esp_timer_get_time) of the most recent received CAN frame (either bus) */
int64_t   drv_twai_get_last_rx_us(void);
void      drv_twai_note_rx_timestamp(int64_t ts_us);

#endif /* OPENDIAG_DRV_TWAI_H */
