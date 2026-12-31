/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Written by 郭知秋, Grok Bot.
 *
 * Bus-agnostic CAN backend interface.
 * On V2.2 hardware, CAN0 uses od_can_backend_twai and CAN1 uses od_can_backend_mcp2518fd,
 * and both backends may be started and used simultaneously.
 */
#ifndef OPENDIAG_CAN_BACKEND_H
#define OPENDIAG_CAN_BACKEND_H

#include "sdkconfig.h"
#include "drv_twai.h"

typedef struct {
    const char *name;
    /* Validate support before disturbing the bus. */
    esp_err_t (*check)(od_can_bus_t bus, drv_twai_bitrate_t bitrate);
    esp_err_t (*silence)(od_can_bus_t bus);
    esp_err_t (*stop)(void);
    /* Prepare GPIOs / peripheral before start. */
    esp_err_t (*prepare)(od_can_bus_t bus);
    esp_err_t (*start)(od_can_bus_t bus, drv_twai_bitrate_t bitrate, const drv_twai_filter_t *filter);
    esp_err_t (*enable)(od_can_bus_t bus);
    esp_err_t (*send)(const drv_twai_frame_t *frame, uint32_t timeout_ms);
    esp_err_t (*receive)(drv_twai_frame_t *frame, uint32_t timeout_ms);
    esp_err_t (*clear_rx)(void);
    /* Optional: configure listen-only mode (applied on next start or live). */
    esp_err_t (*set_listen_only)(bool listen_only);
    /* Optional: put controller into low-power sleep with CAN wake enabled. */
    esp_err_t (*enter_sleep)(void);
} od_can_backend_t;

extern const od_can_backend_t od_can_backend_twai;
#if CONFIG_OPENDIAG_CAN1_MCP2518FD
extern const od_can_backend_t od_can_backend_mcp2518fd;
#endif

#endif /* OPENDIAG_CAN_BACKEND_H */
