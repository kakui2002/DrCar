/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Written in pure C by 郭知秋, Grok Bot;
 *             AT command subset & behavior aligned with fr3ts0n/AndrOBD (ElmProt.java, GPL-3.0),
 *             meatpiHQ/wican-fw (elm327.c, GPL-3.0), and Car Scanner (iOS) BLE 0xFFF0 expectations.
 */

#include "opendiag.h"
#include <ctype.h>
#include <stdio.h>
#include <string.h>

void od_elm_reset(od_elm_ctx_t *ctx)
{
    if (!ctx) return;
    ctx->echo            = true;
    ctx->linefeeds       = false;
    ctx->spaces          = true;
    ctx->headers         = false;
    ctx->auto_format     = true;
    ctx->memory          = false;
    ctx->adaptive_timing = 1U;
    ctx->timeout_units   = 0x32U; /* 50 * 4ms = 200ms */
    ctx->selected_proto  = OD_PROTO_AUTO;
    ctx->last_cmd[0]     = '\0';
}

void od_elm_init(od_elm_ctx_t *ctx, const od_elm_hooks_t *hooks)
{
    if (!ctx) return;
    memset(ctx, 0, sizeof(*ctx));
    if (hooks) {
        ctx->hooks = *hooks;
    }
    od_elm_reset(ctx);
}

static size_t append_str(char *dst, size_t max_out, size_t pos, const char *s)
{
    if (pos >= max_out) return pos;
    size_t n = strlen(s);
    if (pos + n >= max_out) n = max_out - 1U - pos;
    memcpy(dst + pos, s, n);
    pos += n;
    dst[pos] = '\0';
    return pos;
}

static size_t append_eol(const od_elm_ctx_t *ctx, char *dst, size_t max_out, size_t pos)
{
    pos = append_str(dst, max_out, pos, "\r");
    if (ctx->linefeeds) {
        pos = append_str(dst, max_out, pos, "\n");
    }
    return pos;
}

static int hex_val(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

size_t od_elm_process_line(od_elm_ctx_t *ctx, const char *line, char *out_buf, size_t max_out)
{
    if (!ctx || !line || !out_buf || max_out < 4U) return 0U;
    out_buf[0] = '\0';

    char clean[64];
    size_t clen = 0U;
    for (size_t i = 0U; line[i] != '\0' && clen < sizeof(clean) - 1U; i++) {
        unsigned char c = (unsigned char)line[i];
        if (c == '\r' || c == '\n' || c == ' ' || c == '	') continue;
        clean[clen++] = (char)toupper(c);
    }
    clean[clen] = '\0';

    if (clen == 0U) {
        if (ctx->last_cmd[0] == '\0') {
            return append_str(out_buf, max_out, 0U, ">");
        }
        strncpy(clean, ctx->last_cmd, sizeof(clean) - 1U);
        clean[sizeof(clean) - 1U] = '\0';
        clen = strlen(clean);
    } else {
        strncpy(ctx->last_cmd, clean, sizeof(ctx->last_cmd) - 1U);
        ctx->last_cmd[sizeof(ctx->last_cmd) - 1U] = '\0';
    }

    size_t pos = 0U;
    if (ctx->echo) {
        pos = append_str(out_buf, max_out, pos, clean);
        pos = append_eol(ctx, out_buf, max_out, pos);
    }

    /* AT Commands (covers AndrOBD ElmProt.java CMD + Car Scanner iOS subset) */
    if (clen >= 2U && clean[0] == 'A' && clean[1] == 'T') {
        const char *at = &clean[2];
        if (strcmp(at, "Z") == 0 || strcmp(at, "WS") == 0) {
            od_elm_reset(ctx);
            if (ctx->hooks.set_protocol) ctx->hooks.set_protocol(ctx->hooks.user_ctx, OD_PROTO_AUTO);
            pos = append_str(out_buf, max_out, pos, "ELM327 v1.5");
        } else if (strcmp(at, "I") == 0) {
            pos = append_str(out_buf, max_out, pos, "ELM327 v1.5");
        } else if (strcmp(at, "@1") == 0) {
            pos = append_str(out_buf, max_out, pos, "OpenDIAG v0.2 (Guo Zhiqiu & Grok Bot)");
        } else if (strcmp(at, "D") == 0 || strcmp(at, "PC") == 0 || strcmp(at, "LP") == 0) {
            if (strcmp(at, "D") == 0) od_elm_reset(ctx);
            pos = append_str(out_buf, max_out, pos, "OK");
        } else if (strcmp(at, "E0") == 0) {
            ctx->echo = false;
            pos = append_str(out_buf, max_out, pos, "OK");
        } else if (strcmp(at, "E1") == 0) {
            ctx->echo = true;
            pos = append_str(out_buf, max_out, pos, "OK");
        } else if (strcmp(at, "L0") == 0) {
            ctx->linefeeds = false;
            pos = append_str(out_buf, max_out, pos, "OK");
        } else if (strcmp(at, "L1") == 0) {
            ctx->linefeeds = true;
            pos = append_str(out_buf, max_out, pos, "OK");
        } else if (strcmp(at, "S0") == 0) {
            ctx->spaces = false;
            pos = append_str(out_buf, max_out, pos, "OK");
        } else if (strcmp(at, "S1") == 0) {
            ctx->spaces = true;
            pos = append_str(out_buf, max_out, pos, "OK");
        } else if (strcmp(at, "H0") == 0) {
            ctx->headers = false;
            pos = append_str(out_buf, max_out, pos, "OK");
        } else if (strcmp(at, "H1") == 0) {
            ctx->headers = true;
            pos = append_str(out_buf, max_out, pos, "OK");
        } else if (strcmp(at, "M0") == 0) {
            ctx->memory = false;
            pos = append_str(out_buf, max_out, pos, "OK");
        } else if (strcmp(at, "M1") == 0) {
            ctx->memory = true;
            pos = append_str(out_buf, max_out, pos, "OK");
        } else if (strcmp(at, "CAF0") == 0) {
            ctx->auto_format = false;
            pos = append_str(out_buf, max_out, pos, "OK");
        } else if (strcmp(at, "CAF1") == 0 || strcmp(at, "AL") == 0 ||
                   strncmp(at, "SH", 2) == 0 || strncmp(at, "CRA", 3) == 0 ||
                   strncmp(at, "CF", 2) == 0 || strncmp(at, "CM", 2) == 0) {
            pos = append_str(out_buf, max_out, pos, "OK");
        } else if (strncmp(at, "AT", 2) == 0 && at[2] >= '0' && at[2] <= '2' && at[3] == '\0') {
            ctx->adaptive_timing = (uint8_t)(at[2] - '0');
            pos = append_str(out_buf, max_out, pos, "OK");
        } else if (strncmp(at, "ST", 2) == 0 && strlen(at) == 4U) {
            int hi = hex_val(at[2]), lo = hex_val(at[3]);
            if (hi >= 0 && lo >= 0) {
                ctx->timeout_units = (uint8_t)((hi << 4) | lo);
                pos = append_str(out_buf, max_out, pos, "OK");
            } else {
                pos = append_str(out_buf, max_out, pos, "?");
            }
        } else if ((strncmp(at, "SP", 2) == 0 && at[2] >= '0' && at[2] <= '9' && at[3] == '\0') ||
                   (strncmp(at, "SPA", 3) == 0 && at[3] >= '0' && at[3] <= '9' && at[4] == '\0')) {
            char digit = (at[2] == 'A') ? at[3] : at[2];
            od_protocol_t p = (od_protocol_t)(digit - '0');
            ctx->selected_proto = p;
            if (ctx->hooks.set_protocol) ctx->hooks.set_protocol(ctx->hooks.user_ctx, p);
            pos = append_str(out_buf, max_out, pos, "OK");
        } else if (strcmp(at, "DP") == 0) {
            od_protocol_t active = ctx->hooks.get_protocol
                ? ctx->hooks.get_protocol(ctx->hooks.user_ctx) : ctx->selected_proto;
            if (ctx->selected_proto == OD_PROTO_AUTO && active != OD_PROTO_AUTO) {
                pos = append_str(out_buf, max_out, pos, "AUTO, ");
            }
            pos = append_str(out_buf, max_out, pos, od_protocol_name(active));
        } else if (strcmp(at, "DPN") == 0) {
            od_protocol_t active = ctx->hooks.get_protocol
                ? ctx->hooks.get_protocol(ctx->hooks.user_ctx) : ctx->selected_proto;
            char num[4];
            snprintf(num, sizeof(num), "%s%d", (ctx->selected_proto == OD_PROTO_AUTO) ? "A" : "", (int)active);
            pos = append_str(out_buf, max_out, pos, num);
        } else if (strcmp(at, "RV") == 0) {
            uint32_t mv = ctx->hooks.read_vbat_mv ? ctx->hooks.read_vbat_mv(ctx->hooks.user_ctx) : 0U;
            char vbuf[16];
            snprintf(vbuf, sizeof(vbuf), "%u.%uV", (unsigned)(mv / 1000U), (unsigned)((mv % 1000U) / 100U));
            pos = append_str(out_buf, max_out, pos, vbuf);
        } else if (strcmp(at, "MA") == 0) {
            pos = append_str(out_buf, max_out, pos, "STOPPED");
        } else {
            pos = append_str(out_buf, max_out, pos, "?");
        }

        pos = append_eol(ctx, out_buf, max_out, pos);
        pos = append_eol(ctx, out_buf, max_out, pos);
        pos = append_str(out_buf, max_out, pos, ">");
        return pos;
    }

    /* Hex OBD Request */
    if ((clen % 2U) != 0U || clen > 32U) {
        pos = append_str(out_buf, max_out, pos, "?");
        pos = append_eol(ctx, out_buf, max_out, pos);
        pos = append_str(out_buf, max_out, pos, ">");
        return pos;
    }

    uint8_t req[16];
    size_t req_len = clen / 2U;
    for (size_t i = 0U; i < req_len; i++) {
        int hi = hex_val(clean[i * 2U]);
        int lo = hex_val(clean[i * 2U + 1U]);
        if (hi < 0 || lo < 0) {
            pos = append_str(out_buf, max_out, pos, "?");
            pos = append_eol(ctx, out_buf, max_out, pos);
            pos = append_str(out_buf, max_out, pos, ">");
            return pos;
        }
        req[i] = (uint8_t)((hi << 4) | lo);
    }

    /* Protect Clear DTC (Mode 04): must use authenticated High-Speed service */
    if (req_len >= 1U && req[0] == 0x04U) {
        pos = append_str(out_buf, max_out, pos, "ERR:USE_AUTH_SVC");
        pos = append_eol(ctx, out_buf, max_out, pos);
        pos = append_eol(ctx, out_buf, max_out, pos);
        pos = append_str(out_buf, max_out, pos, ">");
        return pos;
    }

    uint8_t resp[256];
    size_t resp_len = 0U;
    od_err_t err = OD_ERR_NO_HW;
    if (ctx->hooks.obd_exchange) {
        err = ctx->hooks.obd_exchange(ctx->hooks.user_ctx, req, req_len, resp, sizeof(resp), &resp_len);
    }

    if (err == OD_OK && resp_len > 0U) {
        for (size_t i = 0U; i < resp_len; i++) {
            char hx[4];
            snprintf(hx, sizeof(hx), (ctx->spaces && i + 1U < resp_len) ? "%02X " : "%02X", resp[i]);
            pos = append_str(out_buf, max_out, pos, hx);
        }
    } else if (err == OD_ERR_NO_HW) {
        pos = append_str(out_buf, max_out, pos, "UNABLE TO CONNECT");
    } else {
        pos = append_str(out_buf, max_out, pos, "NO DATA");
    }

    pos = append_eol(ctx, out_buf, max_out, pos);
    pos = append_eol(ctx, out_buf, max_out, pos);
    pos = append_str(out_buf, max_out, pos, ">");
    return pos;
}
