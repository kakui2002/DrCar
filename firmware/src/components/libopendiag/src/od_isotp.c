/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Written from scratch by 郭知秋, Grok Bot
 *
 * ISO 15765-2 / 15765-4 (ISO-TP) Pure State Machine.
 * Zero dynamic allocation, zero global state, endianness-independent.
 */

#include "opendiag.h"
#include <string.h>

#define PCI_SF   0x00U
#define PCI_FF   0x10U
#define PCI_CF   0x20U
#define PCI_FC   0x30U

#define FC_CTS   0x00U
#define FC_WAIT  0x01U
#define FC_OVFLW 0x02U

static bool id_matches(const od_isotp_cfg_t *cfg, const od_can_frame_t *f)
{
    if (f->extd != cfg->extd) return false;
    if (cfg->rx_mask != 0U) {
        return (f->id & cfg->rx_mask) == (cfg->rx_id & cfg->rx_mask);
    }
    return f->id == cfg->rx_id;
}

static uint32_t stmin_to_ms(uint8_t stmin)
{
    if (stmin <= 0x7FU) return (uint32_t)stmin;
    if (stmin >= 0xF1U && stmin <= 0xF9U) return 1U; /* 100..900 us -> 1 ms */
    return 127U;
}

static bool time_reached(uint32_t now_ms, uint32_t target_ms)
{
    return (int32_t)(now_ms - target_ms) >= 0;
}

static void fill_tx_frame(const od_isotp_cfg_t *cfg, uint32_t tx_id, od_can_frame_t *f, uint8_t used)
{
    f->id   = tx_id;
    f->extd = cfg->extd;
    if (cfg->use_padding) {
        for (uint8_t i = used; i < 8U; i++) {
            f->data[i] = cfg->pad_byte;
        }
        f->dlc = 8U;
    } else {
        f->dlc = used;
    }
}

void od_isotp_cfg_default(od_isotp_cfg_t *cfg, uint32_t tx_id, uint32_t rx_id, bool extd)
{
    if (!cfg) return;
    memset(cfg, 0, sizeof(*cfg));
    cfg->tx_id         = tx_id;
    cfg->rx_id         = rx_id;
    cfg->rx_mask       = 0U;
    cfg->extd          = extd;
    cfg->use_padding   = true;
    cfg->pad_byte      = 0xCCU;
    cfg->fc_block_size = 0U;
    cfg->fc_stmin      = 0U;
    cfg->n_as_ms       = OD_ISOTP_DEFAULT_N_AS;
    cfg->n_bs_ms       = OD_ISOTP_DEFAULT_N_BS;
    cfg->n_cr_ms       = OD_ISOTP_DEFAULT_N_CR;
}

void od_isotp_init(od_isotp_ctx_t *ctx, const od_isotp_cfg_t *cfg)
{
    if (!ctx || !cfg) return;
    memset(ctx, 0, sizeof(*ctx));
    ctx->cfg   = *cfg;
    ctx->state = OD_ISOTP_IDLE;
}

od_err_t od_isotp_begin_tx(od_isotp_ctx_t *ctx, const uint8_t *pdu, size_t len, uint32_t now_ms,
                           od_can_frame_t *out_first_frame)
{
    if (!ctx || !pdu || len == 0U || len > OD_ISOTP_MAX_PDU || !out_first_frame) {
        return OD_ERR_INVALID_ARG;
    }

    memset(out_first_frame, 0, sizeof(*out_first_frame));
    ctx->tx_buf      = pdu;
    ctx->tx_len      = len;
    ctx->tx_offset   = 0U;
    ctx->tx_wait_cnt = 0U;
    ctx->last_err    = OD_OK;

    if (len <= 7U) {
        out_first_frame->data[0] = (uint8_t)(PCI_SF | (len & 0x0FU));
        memcpy(&out_first_frame->data[1], pdu, len);
        fill_tx_frame(&ctx->cfg, ctx->cfg.tx_id, out_first_frame, (uint8_t)(1U + len));
        ctx->tx_offset = len;
        ctx->state     = OD_ISOTP_TX_DONE;
        return OD_OK;
    }

    /* First Frame */
    out_first_frame->data[0] = (uint8_t)(PCI_FF | ((len >> 8) & 0x0FU));
    out_first_frame->data[1] = (uint8_t)(len & 0xFFU);
    memcpy(&out_first_frame->data[2], pdu, 6U);
    fill_tx_frame(&ctx->cfg, ctx->cfg.tx_id, out_first_frame, 8U);

    uint32_t n_bs = ctx->cfg.n_bs_ms ? ctx->cfg.n_bs_ms : OD_ISOTP_DEFAULT_N_BS;
    ctx->tx_offset      = 6U;
    ctx->tx_sn          = 1U;
    ctx->tx_deadline_ms = now_ms + n_bs;
    ctx->state          = OD_ISOTP_TX_WAIT_FC;
    return OD_ERR_IN_PROGRESS;
}

od_err_t od_isotp_begin_rx(od_isotp_ctx_t *ctx, uint8_t *rx_buf, size_t rx_cap,
                           uint32_t now_ms, uint32_t first_frame_timeout_ms)
{
    if (!ctx || !rx_buf || rx_cap == 0U) {
        return OD_ERR_INVALID_ARG;
    }
    ctx->rx_buf         = rx_buf;
    ctx->rx_cap         = rx_cap;
    ctx->rx_expected    = 0U;
    ctx->rx_received    = 0U;
    ctx->rx_locked_id   = 0U;
    ctx->rx_next_sn     = 1U;
    ctx->rx_block_cnt   = 0U;
    ctx->rx_deadline_ms = now_ms + first_frame_timeout_ms;
    ctx->state          = OD_ISOTP_IDLE;
    ctx->last_err       = OD_OK;
    return OD_OK;
}

static void build_fc_frame(const od_isotp_ctx_t *ctx, uint8_t fs, od_can_frame_t *out_fc)
{
    memset(out_fc, 0, sizeof(*out_fc));
    out_fc->data[0] = (uint8_t)(PCI_FC | (fs & 0x0FU));
    out_fc->data[1] = ctx->cfg.fc_block_size;
    out_fc->data[2] = ctx->cfg.fc_stmin;

    uint32_t fc_tx_id = ctx->cfg.tx_id;
    /* Functional 0x7DF request -> physical FC reply to (ecu_rx_id - 8) */
    if (!ctx->cfg.extd && fc_tx_id == 0x7DFU &&
        ctx->rx_locked_id >= 0x7E8U && ctx->rx_locked_id <= 0x7EFU) {
        fc_tx_id = ctx->rx_locked_id - 8U;
    }
    fill_tx_frame(&ctx->cfg, fc_tx_id, out_fc, 3U);
}

od_err_t od_isotp_feed_rx(od_isotp_ctx_t *ctx, const od_can_frame_t *frame, uint32_t now_ms,
                          bool *out_has_tx_frame, od_can_frame_t *out_tx_frame)
{
    if (out_has_tx_frame) *out_has_tx_frame = false;
    if (!ctx || !frame) return OD_ERR_INVALID_ARG;

    /* TX waiting for Flow Control */
    if (ctx->state == OD_ISOTP_TX_WAIT_FC) {
        if (!id_matches(&ctx->cfg, frame) || frame->dlc < 3U) {
            return OD_ERR_IN_PROGRESS;
        }
        if ((frame->data[0] & 0xF0U) != PCI_FC) {
            return OD_ERR_IN_PROGRESS;
        }
        uint8_t fs = frame->data[0] & 0x0FU;
        uint32_t n_bs = ctx->cfg.n_bs_ms ? ctx->cfg.n_bs_ms : OD_ISOTP_DEFAULT_N_BS;
        if (fs == FC_CTS) {
            ctx->tx_bs          = frame->data[1];
            ctx->tx_stmin_ms    = stmin_to_ms(frame->data[2]);
            ctx->tx_block_cnt   = 0U;
            ctx->tx_next_due_ms = now_ms;
            ctx->state          = OD_ISOTP_TX_SENDING_CF;
            return OD_ERR_IN_PROGRESS;
        }
        if (fs == FC_WAIT) {
            if (++ctx->tx_wait_cnt > 10U) {
                ctx->state = OD_ISOTP_ERROR;
                ctx->last_err = OD_ERR_TIMEOUT;
                return OD_ERR_TIMEOUT;
            }
            ctx->tx_deadline_ms = now_ms + n_bs;
            return OD_ERR_IN_PROGRESS;
        }
        ctx->state    = OD_ISOTP_ERROR;
        ctx->last_err = (fs == FC_OVFLW) ? OD_ERR_OVERFLOW : OD_ERR_PROTOCOL;
        return ctx->last_err;
    }

    /* RX waiting for SF or FF */
    if (ctx->state == OD_ISOTP_IDLE && ctx->rx_buf != NULL) {
        if (!id_matches(&ctx->cfg, frame) || frame->dlc < 2U) {
            return OD_ERR_IN_PROGRESS;
        }
        uint8_t pci = frame->data[0] & 0xF0U;
        if (pci == PCI_SF) {
            uint8_t sf_len = frame->data[0] & 0x0FU;
            if (sf_len == 0U || sf_len > 7U || (size_t)(1U + sf_len) > frame->dlc) {
                ctx->state = OD_ISOTP_ERROR;
                ctx->last_err = OD_ERR_PROTOCOL;
                return OD_ERR_PROTOCOL;
            }
            if (sf_len > ctx->rx_cap) {
                ctx->state = OD_ISOTP_ERROR;
                ctx->last_err = OD_ERR_OVERFLOW;
                return OD_ERR_OVERFLOW;
            }
            memcpy(ctx->rx_buf, &frame->data[1], sf_len);
            ctx->rx_expected  = sf_len;
            ctx->rx_received  = sf_len;
            ctx->rx_locked_id = frame->id;
            ctx->state        = OD_ISOTP_RX_DONE;
            return OD_OK;
        }
        if (pci == PCI_FF) {
            if (frame->dlc < 8U) {
                ctx->state = OD_ISOTP_ERROR;
                ctx->last_err = OD_ERR_PROTOCOL;
                return OD_ERR_PROTOCOL;
            }
            uint16_t total = (uint16_t)(((uint16_t)(frame->data[0] & 0x0FU) << 8) | frame->data[1]);
            if (total < 8U || total > OD_ISOTP_MAX_PDU) {
                ctx->state = OD_ISOTP_ERROR;
                ctx->last_err = OD_ERR_PROTOCOL;
                return OD_ERR_PROTOCOL;
            }
            ctx->rx_locked_id = frame->id;
            if (total > ctx->rx_cap) {
                if (out_has_tx_frame && out_tx_frame) {
                    build_fc_frame(ctx, FC_OVFLW, out_tx_frame);
                    *out_has_tx_frame = true;
                }
                ctx->state = OD_ISOTP_ERROR;
                ctx->last_err = OD_ERR_OVERFLOW;
                return OD_ERR_OVERFLOW;
            }
            memcpy(ctx->rx_buf, &frame->data[2], 6U);
            ctx->rx_expected  = total;
            ctx->rx_received  = 6U;
            ctx->rx_next_sn   = 1U;
            ctx->rx_block_cnt = 0U;
            uint32_t n_cr = ctx->cfg.n_cr_ms ? ctx->cfg.n_cr_ms : OD_ISOTP_DEFAULT_N_CR;
            ctx->rx_deadline_ms = now_ms + n_cr;
            ctx->state          = OD_ISOTP_RX_RECEIVING_CF;

            if (out_has_tx_frame && out_tx_frame) {
                build_fc_frame(ctx, FC_CTS, out_tx_frame);
                *out_has_tx_frame = true;
            }
            return OD_ERR_IN_PROGRESS;
        }
        return OD_ERR_IN_PROGRESS;
    }

    /* RX receiving Consecutive Frames */
    if (ctx->state == OD_ISOTP_RX_RECEIVING_CF) {
        if (frame->extd != ctx->cfg.extd || frame->id != ctx->rx_locked_id) {
            return OD_ERR_IN_PROGRESS;
        }
        if (frame->dlc < 2U || (frame->data[0] & 0xF0U) != PCI_CF) {
            return OD_ERR_IN_PROGRESS;
        }
        uint8_t sn = frame->data[0] & 0x0FU;
        if (sn != ctx->rx_next_sn) {
            ctx->state = OD_ISOTP_ERROR;
            ctx->last_err = OD_ERR_PROTOCOL;
            return OD_ERR_PROTOCOL;
        }
        ctx->rx_next_sn = (uint8_t)((ctx->rx_next_sn + 1U) & 0x0FU);

        size_t rem = ctx->rx_expected - ctx->rx_received;
        size_t take = (rem < 7U) ? rem : 7U;
        if ((size_t)(1U + take) > frame->dlc) {
            ctx->state = OD_ISOTP_ERROR;
            ctx->last_err = OD_ERR_PROTOCOL;
            return OD_ERR_PROTOCOL;
        }
        memcpy(ctx->rx_buf + ctx->rx_received, &frame->data[1], take);
        ctx->rx_received += take;

        if (ctx->rx_received >= ctx->rx_expected) {
            ctx->state = OD_ISOTP_RX_DONE;
            return OD_OK;
        }

        uint32_t n_cr = ctx->cfg.n_cr_ms ? ctx->cfg.n_cr_ms : OD_ISOTP_DEFAULT_N_CR;
        ctx->rx_deadline_ms = now_ms + n_cr;

        ctx->rx_block_cnt++;
        if (ctx->cfg.fc_block_size != 0U && ctx->rx_block_cnt >= ctx->cfg.fc_block_size) {
            ctx->rx_block_cnt = 0U;
            if (out_has_tx_frame && out_tx_frame) {
                build_fc_frame(ctx, FC_CTS, out_tx_frame);
                *out_has_tx_frame = true;
            }
        }
        return OD_ERR_IN_PROGRESS;
    }

    return OD_OK;
}

od_err_t od_isotp_poll(od_isotp_ctx_t *ctx, uint32_t now_ms,
                       bool *out_has_tx_frame, od_can_frame_t *out_tx_frame)
{
    if (out_has_tx_frame) *out_has_tx_frame = false;
    if (!ctx) return OD_ERR_INVALID_ARG;

    if (ctx->state == OD_ISOTP_TX_WAIT_FC) {
        if (time_reached(now_ms, ctx->tx_deadline_ms)) {
            ctx->state = OD_ISOTP_ERROR;
            ctx->last_err = OD_ERR_TIMEOUT;
            return OD_ERR_TIMEOUT;
        }
        return OD_ERR_IN_PROGRESS;
    }

    if (ctx->state == OD_ISOTP_TX_SENDING_CF) {
        if (!time_reached(now_ms, ctx->tx_next_due_ms)) {
            return OD_ERR_IN_PROGRESS;
        }
        if (!out_has_tx_frame || !out_tx_frame) {
            return OD_ERR_INVALID_ARG;
        }

        size_t rem = ctx->tx_len - ctx->tx_offset;
        size_t chunk = (rem > 7U) ? 7U : rem;

        memset(out_tx_frame, 0, sizeof(*out_tx_frame));
        out_tx_frame->data[0] = (uint8_t)(PCI_CF | (ctx->tx_sn & 0x0FU));
        memcpy(&out_tx_frame->data[1], ctx->tx_buf + ctx->tx_offset, chunk);
        fill_tx_frame(&ctx->cfg, ctx->cfg.tx_id, out_tx_frame, (uint8_t)(1U + chunk));
        *out_has_tx_frame = true;

        ctx->tx_offset += chunk;
        ctx->tx_sn = (uint8_t)((ctx->tx_sn + 1U) & 0x0FU);
        ctx->tx_block_cnt++;

        if (ctx->tx_offset >= ctx->tx_len) {
            ctx->state = OD_ISOTP_TX_DONE;
            return OD_OK;
        }

        if (ctx->tx_bs != 0U && ctx->tx_block_cnt >= ctx->tx_bs) {
            uint32_t n_bs = ctx->cfg.n_bs_ms ? ctx->cfg.n_bs_ms : OD_ISOTP_DEFAULT_N_BS;
            ctx->tx_deadline_ms = now_ms + n_bs;
            ctx->state = OD_ISOTP_TX_WAIT_FC;
        } else {
            ctx->tx_next_due_ms = now_ms + ctx->tx_stmin_ms;
        }
        return OD_ERR_IN_PROGRESS;
    }

    if ((ctx->state == OD_ISOTP_IDLE && ctx->rx_buf != NULL) ||
        ctx->state == OD_ISOTP_RX_RECEIVING_CF) {
        if (time_reached(now_ms, ctx->rx_deadline_ms)) {
            ctx->state = OD_ISOTP_ERROR;
            ctx->last_err = OD_ERR_TIMEOUT;
            return OD_ERR_TIMEOUT;
        }
        return OD_ERR_IN_PROGRESS;
    }

    return (ctx->state == OD_ISOTP_ERROR) ? ctx->last_err : OD_OK;
}
