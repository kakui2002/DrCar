/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * OpenDIAG Firmware v0.5 — Unified ELM327 + Binary Command Dispatcher (BLE & USB)
 * Authors: 郭知秋, Grok Bot
 */

#ifndef OPENDIAG_CMD_DISPATCHER_H
#define OPENDIAG_CMD_DISPATCHER_H

#include <stddef.h>
#include <stdint.h>
#include "opendiag.h"

typedef void (*cmd_send_fn_t)(const uint8_t *data, size_t len, void *ctx);

/* Initialize an ELM327 context wired to OpenDIAG firmware hooks */
void   cmd_elm_ctx_init(od_elm_ctx_t *elm);

/* Process one ELM327 line (handles ATCANBUS, ATSNIFF, ATPACK, ATSLEEP, and standard ELM327).
 * Writes response into out_buf and returns byte count. */
size_t cmd_elm_process_line(od_elm_ctx_t *elm, const char *line, char *out_buf, size_t max_out);

/* Process one decoded binary frame (len+type+seq+payload+CRC16) and send response via send_fn */
void   cmd_hs_dispatch(const uint8_t *wire, size_t wire_len, cmd_send_fn_t send_fn, void *send_ctx);

#endif /* OPENDIAG_CMD_DISPATCHER_H */
