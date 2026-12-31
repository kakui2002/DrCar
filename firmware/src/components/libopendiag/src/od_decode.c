/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Written from scratch by 郭知秋, Grok Bot (vehicle-pack decoding engine);
 *             record/field ideas inspired by the customisation format of
 *             fr3ts0n/AndrOBD (GPL-3.0). No AndrOBD data copied.
 */

#include "od_decode.h"
#include <string.h>
#include <stdio.h>

/* ======================================================================
 * Small helpers
 * ====================================================================== */

static char upcase(char c)
{
    return (c >= 'a' && c <= 'z') ? (char)(c - 'a' + 'A') : c;
}

uint32_t od_crc32(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFU;
    if (!data && len) return 0U;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            uint32_t mask = (uint32_t)(-(int32_t)(crc & 1U));
            crc = (crc >> 1) ^ (0xEDB88320U & mask);
        }
    }
    return crc ^ 0xFFFFFFFFU;
}

const char *od_decode_strerror(od_err_t err)
{
    switch ((int)err) {
        case OD_OK:              return "ok";
        case OD_ERR_INVALID_ARG: return "invalid argument";
        case OD_ERR_OVERFLOW:    return "buffer too small";
        case OD_ERR_PROTOCOL:    return "unexpected response";
        case OD_ERR_NO_DATA:     return "no data";
        case OD_ERR_PARSE:       return "malformed pack";
        case OD_ERR_NO_SPACE:    return "pack capacity exceeded";
        case OD_ERR_NOT_FOUND:   return "not found";
        case OD_ERR_NEGATIVE:    return "negative response";
        case OD_ERR_EXPR:        return "expression error";
        case OD_ERR_VERSION:     return "unsupported pack version";
        default:                 return "error";
    }
}

bool od_vin_is_valid(const char *vin)
{
    if (!vin) return false;
    size_t n = 0;
    while (n < 18U && vin[n] != '\0') {
        char c = upcase(vin[n]);
        bool ok = (c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z');
        if (!ok || c == 'I' || c == 'O' || c == 'Q') return false;
        n++;
    }
    return n == 17U;
}

/* ======================================================================
 * Expression evaluator
 * ====================================================================== */

typedef struct {
    const char *s;
    size_t      n;
    size_t      i;
    double      x;
    int         depth;
    bool        err;
} expr_ctx_t;

static double expr_sum(expr_ctx_t *e);

static void expr_skip(expr_ctx_t *e)
{
    while (e->i < e->n && (e->s[e->i] == ' ' || e->s[e->i] == '\t')) e->i++;
}

static double expr_atom(expr_ctx_t *e)
{
    expr_skip(e);
    if (e->depth > 16) { e->err = true; return 0.0; }
    if (e->i >= e->n) { e->err = true; return 0.0; }
    char c = e->s[e->i];
    if (c == '+' || c == '-') {
        e->i++;
        e->depth++;
        double v = expr_atom(e);
        e->depth--;
        return (c == '-') ? -v : v;
    }
    if (c == '(') {
        e->i++;
        e->depth++;
        double v = expr_sum(e);
        e->depth--;
        expr_skip(e);
        if (e->i >= e->n || e->s[e->i] != ')') { e->err = true; return 0.0; }
        e->i++;
        return v;
    }
    if (c == 'x' || c == 'X') {
        e->i++;
        return e->x;
    }
    if ((c >= '0' && c <= '9') || c == '.') {
        double v = 0.0;
        bool digits = false;
        while (e->i < e->n && e->s[e->i] >= '0' && e->s[e->i] <= '9') {
            v = v * 10.0 + (double)(e->s[e->i] - '0');
            e->i++;
            digits = true;
        }
        if (e->i < e->n && e->s[e->i] == '.') {
            double f = 0.1;
            e->i++;
            while (e->i < e->n && e->s[e->i] >= '0' && e->s[e->i] <= '9') {
                v += (double)(e->s[e->i] - '0') * f;
                f *= 0.1;
                e->i++;
                digits = true;
            }
        }
        if (!digits) { e->err = true; return 0.0; }
        if (e->i < e->n && (e->s[e->i] == 'e' || e->s[e->i] == 'E')) {
            e->i++;
            bool neg = false;
            if (e->i < e->n && (e->s[e->i] == '+' || e->s[e->i] == '-')) {
                neg = (e->s[e->i] == '-');
                e->i++;
            }
            int ex = 0;
            bool ed = false;
            while (e->i < e->n && e->s[e->i] >= '0' && e->s[e->i] <= '9') {
                if (ex < 1000) ex = ex * 10 + (e->s[e->i] - '0');
                e->i++;
                ed = true;
            }
            if (!ed) { e->err = true; return 0.0; }
            double p = 1.0;
            for (int k = 0; k < ex; k++) p *= 10.0;
            v = neg ? v / p : v * p;
        }
        return v;
    }
    e->err = true;
    return 0.0;
}

static double expr_product(expr_ctx_t *e)
{
    double v = expr_atom(e);
    for (;;) {
        expr_skip(e);
        if (e->i >= e->n) break;
        char c = e->s[e->i];
        if (c != '*' && c != '/') break;
        e->i++;
        double r = expr_atom(e);
        if (c == '*') {
            v *= r;
        } else {
            if (r == 0.0) { e->err = true; return 0.0; }
            v /= r;
        }
    }
    return v;
}

static double expr_sum(expr_ctx_t *e)
{
    double v = expr_product(e);
    for (;;) {
        expr_skip(e);
        if (e->i >= e->n) break;
        char c = e->s[e->i];
        if (c != '+' && c != '-') break;
        e->i++;
        double r = expr_product(e);
        v = (c == '+') ? v + r : v - r;
    }
    return v;
}

static bool expr_eval(const char *s, size_t n, double x, double *out)
{
    expr_ctx_t e;
    e.s = s; e.n = n; e.i = 0; e.x = x; e.depth = 0; e.err = false;
    if (n == 0U || n > OD_PACK_EXPR_MAX) return false;
    double v = expr_sum(&e);
    expr_skip(&e);
    if (e.err || e.i != e.n) return false;
    if (v != v) return false;
    if (out) *out = v;
    return true;
}

/* ======================================================================
 * Number parsing
 * ====================================================================== */

static bool parse_uint(const char *s, size_t n, uint64_t max, uint64_t *out)
{
    if (n == 0U) return false;
    uint64_t v = 0U;
    size_t i = 0;
    if (n > 2U && s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
        i = 2U;
        for (; i < n; i++) {
            char c = s[i];
            uint64_t d;
            if (c >= '0' && c <= '9') d = (uint64_t)(c - '0');
            else if (c >= 'a' && c <= 'f') d = (uint64_t)(c - 'a' + 10);
            else if (c >= 'A' && c <= 'F') d = (uint64_t)(c - 'A' + 10);
            else return false;
            if (v > (UINT64_MAX >> 4)) return false;
            v = (v << 4) | d;
        }
    } else {
        for (; i < n; i++) {
            char c = s[i];
            if (c < '0' || c > '9') return false;
            if (v > (UINT64_MAX - 9U) / 10U) return false;
            v = v * 10U + (uint64_t)(c - '0');
        }
    }
    if (v > max) return false;
    *out = v;
    return true;
}

static bool parse_int64(const char *s, size_t n, int64_t *out)
{
    bool neg = false;
    if (n > 0U && (s[0] == '-' || s[0] == '+')) {
        neg = (s[0] == '-');
        s++; n--;
    }
    uint64_t v;
    if (!parse_uint(s, n, neg ? 0x8000000000000000ULL : 0x7FFFFFFFFFFFFFFFULL, &v)) return false;
    if (neg) {
        *out = (v == 0x8000000000000000ULL) ? INT64_MIN : -(int64_t)v;
    } else {
        *out = (int64_t)v;
    }
    return true;
}

static bool parse_number(const char *s, size_t n, double *out)
{
    if (n == 0U) return false;
    char c = s[0];
    if (!((c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.')) return false;
    for (size_t i = 0; i < n; i++) {
        if (s[i] == 'x' || s[i] == 'X') {
            uint64_t v;
            bool neg = (s[0] == '-');
            const char *p = s;
            size_t m = n;
            if (s[0] == '-' || s[0] == '+') { p++; m--; }
            if (!parse_uint(p, m, UINT64_MAX, &v)) return false;
            *out = neg ? -(double)v : (double)v;
            return true;
        }
    }
    return expr_eval(s, n, 0.0, out);
}

static bool parse_hex_bytes(const char *s, size_t n, uint8_t *out, size_t cap, uint8_t *out_len)
{
    if (n >= 2U && s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) { s += 2; n -= 2U; }
    if (n == 0U || (n & 1U) != 0U || n / 2U > cap) return false;
    for (size_t i = 0; i < n; i += 2U) {
        uint8_t b = 0;
        for (size_t k = 0; k < 2U; k++) {
            char c = s[i + k];
            uint8_t d;
            if (c >= '0' && c <= '9') d = (uint8_t)(c - '0');
            else if (c >= 'a' && c <= 'f') d = (uint8_t)(c - 'a' + 10);
            else if (c >= 'A' && c <= 'F') d = (uint8_t)(c - 'A' + 10);
            else return false;
            b = (uint8_t)((b << 4) | d);
        }
        out[i / 2U] = b;
    }
    *out_len = (uint8_t)(n / 2U);
    return true;
}

/* ======================================================================
 * Text pack parser
 * ====================================================================== */

typedef struct { const char *s; size_t n; } tok_t;

typedef struct {
    od_pack_t       *p;
    od_pack_error_t *err;
    uint32_t         line;
} parse_ctx_t;

static od_err_t perr(parse_ctx_t *c, od_err_t code, const char *msg)
{
    if (c->err) {
        c->err->line = c->line;
        c->err->code = code;
        c->err->msg = msg;
    }
    return code;
}

static tok_t tok_trim(tok_t t)
{
    while (t.n && (t.s[0] == ' ' || t.s[0] == '\t' || t.s[0] == '\r')) { t.s++; t.n--; }
    while (t.n && (t.s[t.n - 1U] == ' ' || t.s[t.n - 1U] == '\t' || t.s[t.n - 1U] == '\r')) t.n--;
    return t;
}

static bool tok_eq(tok_t t, const char *lit)
{
    size_t n = strlen(lit);
    return t.n == n && memcmp(t.s, lit, n) == 0;
}

static bool tok_copy(tok_t t, char *dst, size_t cap)
{
    if (t.n + 1U > cap) return false;
    memcpy(dst, t.s, t.n);
    dst[t.n] = '\0';
    return true;
}

static bool key_chars_ok(tok_t t)
{
    if (t.n == 0U || t.n > OD_PACK_KEY_MAX) return false;
    for (size_t i = 0; i < t.n; i++) {
        char c = t.s[i];
        bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
                  c == '_' || c == '.' || c == '-';
        if (!ok) return false;
    }
    return true;
}

static bool parse_bus(tok_t t, od_bus_t *out)
{
    if (tok_eq(t, "can11") || tok_eq(t, "iso15765") || tok_eq(t, "can")) { *out = OD_BUS_CAN11; return true; }
    if (tok_eq(t, "can29")) { *out = OD_BUS_CAN29; return true; }
    if (tok_eq(t, "kwp2000") || tok_eq(t, "kline")) { *out = OD_BUS_KWP2000; return true; }
    if (tok_eq(t, "iso9141")) { *out = OD_BUS_ISO9141; return true; }
    if (tok_eq(t, "j1850_pwm")) { *out = OD_BUS_J1850_PWM; return true; }
    if (tok_eq(t, "j1850_vpw")) { *out = OD_BUS_J1850_VPW; return true; }
    if (tok_eq(t, "none")) { *out = OD_BUS_NONE; return true; }
    return false;
}

static bool vin_pattern_ok(tok_t t)
{
    if (t.n == 0U || t.n > 17U) return false;
    for (size_t i = 0; i < t.n; i++) {
        char c = upcase(t.s[i]);
        if (c == '?') continue;
        bool ok = (c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z');
        if (!ok || c == 'I' || c == 'O' || c == 'Q') return false;
    }
    return true;
}

static bool dtc_code_ok(tok_t t)
{
    if (t.n != 5U && t.n != 8U) return false;
    char c0 = upcase(t.s[0]);
    if (c0 != 'P' && c0 != 'C' && c0 != 'B' && c0 != 'U') return false;
    if (t.s[1] < '0' || t.s[1] > '3') return false;
    for (size_t i = 2; i < 5U; i++) {
        char c = upcase(t.s[i]);
        if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'F'))) return false;
    }
    if (t.n == 8U) {
        if (t.s[5] != '-') return false;
        for (size_t i = 6; i < 8U; i++) {
            char c = upcase(t.s[i]);
            if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'F'))) return false;
        }
    }
    return true;
}

static int find_ecu_name(const od_pack_t *p, tok_t name)
{
    for (uint8_t i = 0; i < p->ecu_count; i++) {
        if (strlen(p->ecus[i].name) == name.n && memcmp(p->ecus[i].name, name.s, name.n) == 0) return (int)i;
    }
    return -1;
}

enum { SEC_NONE = 0, SEC_PACK, SEC_ECU, SEC_MATCH, SEC_SIGNAL, SEC_ENUM, SEC_DTC };

typedef struct {
    bool has_service;
    bool has_id;
    bool has_offset;
    bool has_length;
    bool has_bit_start;
    bool has_bit_len;
    bool has_prefix;
    bool has_scale;
    bool has_bias;
    bool has_expr;
    uint8_t id_len_decl;
    char id_str[24];
    size_t id_n;
} sig_tmp_t;

static od_err_t finish_signal(parse_ctx_t *c, od_pack_signal_t *s, sig_tmp_t *t)
{
    if (!s) return OD_OK;
    if (!t->has_service) return perr(c, OD_ERR_PARSE, "signal without service");
    if (!t->has_offset) return perr(c, OD_ERR_PARSE, "signal without offset");
    if (!t->has_length) return perr(c, OD_ERR_PARSE, "signal without length");
    if ((t->has_scale || t->has_bias) && t->has_expr)
        return perr(c, OD_ERR_PARSE, "scale/bias and expr are exclusive");

    if (t->has_id) {
        uint8_t raw[OD_PACK_MAX_ID_LEN];
        uint8_t rawlen = 0;
        const char *is = t->id_str;
        size_t in = t->id_n;
        bool hexprefix = in > 2U && is[0] == '0' && (is[1] == 'x' || is[1] == 'X');
        if (hexprefix) {
            if (!parse_hex_bytes(is, in, raw, sizeof(raw), &rawlen))
                return perr(c, OD_ERR_PARSE, "bad signal id");
            if (t->id_len_decl != 0U && t->id_len_decl != rawlen)
                return perr(c, OD_ERR_PARSE, "id_len does not match id");
        } else {
            uint64_t v;
            if (!parse_uint(is, in, 0xFFFFFFU, &v)) return perr(c, OD_ERR_PARSE, "bad signal id");
            uint8_t want = t->id_len_decl;
            if (want == 0U) {
                if (s->service == 0x22U || s->service == 0x1AU) want = 2U;
                else want = 1U;
                if (v > 0xFFU && want < 2U) want = 2U;
                if (v > 0xFFFFU) want = 3U;
            }
            if (want < 1U || want > OD_PACK_MAX_ID_LEN) return perr(c, OD_ERR_PARSE, "bad id_len");
            if (want < 3U && (v >> (8U * want)) != 0U) return perr(c, OD_ERR_PARSE, "id does not fit id_len");
            for (uint8_t k = 0; k < want; k++) raw[k] = (uint8_t)(v >> (8U * (want - 1U - k)));
            rawlen = want;
        }
        memcpy(s->id, raw, rawlen);
        s->id_len = rawlen;
    } else {
        if (t->id_len_decl != 0U) return perr(c, OD_ERR_PARSE, "id_len without id");
        s->id_len = 0U;
    }

    if (!t->has_prefix) {
        s->prefix[0] = (uint8_t)(s->service + 0x40U);
        memcpy(&s->prefix[1], s->id, s->id_len);
        s->prefix_len = (uint8_t)(1U + s->id_len);
    }

    if (!t->has_bit_start) s->bit_start = 0U;
    if (s->bit_start >= (uint16_t)s->length * 8U) return perr(c, OD_ERR_PARSE, "bit_start beyond field");
    if (!t->has_bit_len) {
        uint32_t rest = (uint32_t)s->length * 8U - s->bit_start;
        s->bit_len = (uint8_t)(rest > 64U ? 64U : rest);
    }
    if (s->bit_len == 0U || s->bit_len > 64U) return perr(c, OD_ERR_PARSE, "bit_len must be 1..64");
    if ((uint32_t)s->bit_start + s->bit_len > (uint32_t)s->length * 8U)
        return perr(c, OD_ERR_PARSE, "bit field exceeds length");
    if (s->is_signed && s->bit_len < 2U) return perr(c, OD_ERR_PARSE, "signed field needs bit_len >= 2");
    if (s->has_min && s->has_max && s->min > s->max) return perr(c, OD_ERR_PARSE, "min > max");
    return OD_OK;
}

static bool copy_text(tok_t v, char *dst, size_t cap_with_nul)
{
    return tok_copy(v, dst, cap_with_nul);
}

static od_err_t set_year(parse_ctx_t *c, tok_t v, uint16_t *dst)
{
    uint64_t y;
    if (!parse_uint(v.s, v.n, 2200U, &y) || y < 1980U) return perr(c, OD_ERR_PARSE, "bad year");
    *dst = (uint16_t)y;
    return OD_OK;
}

static od_err_t parse_text(parse_ctx_t *c, const char *buf, size_t len)
{
    od_pack_t *p = c->p;
    int sec = SEC_NONE;
    od_pack_signal_t *sig = NULL;
    sig_tmp_t st;
    od_pack_ecu_t *ecu = NULL;
    od_pack_match_t *mt = NULL;
    char enum_name[OD_PACK_KEY_MAX + 1U];
    bool have_pack = false;
    bool version_seen = false;
    size_t pos = 0;

    memset(&st, 0, sizeof(st));
    enum_name[0] = '\0';

    if (len >= 3U && (uint8_t)buf[0] == 0xEFU && (uint8_t)buf[1] == 0xBBU && (uint8_t)buf[2] == 0xBFU) pos = 3U;

    while (pos < len) {
        size_t start = pos;
        while (pos < len && buf[pos] != '\n') {
            if (buf[pos] == '\0') return perr(c, OD_ERR_PARSE, "NUL byte in text pack");
            pos++;
        }
        size_t end = pos;
        if (pos < len) pos++;
        c->line++;
        if (end - start > 1024U) return perr(c, OD_ERR_PARSE, "line too long");

        tok_t line = tok_trim((tok_t){ buf + start, end - start });
        if (line.n == 0U || line.s[0] == '#' || line.s[0] == ';') continue;

        if (line.s[0] == '[') {
            od_err_t fe = finish_signal(c, sig, &st);
            if (fe != OD_OK) return fe;
            sig = NULL;
            ecu = NULL;
            mt = NULL;
            if (line.n < 3U || line.s[line.n - 1U] != ']') return perr(c, OD_ERR_PARSE, "bad section header");
            tok_t name = tok_trim((tok_t){ line.s + 1, line.n - 2U });
            tok_t word = name;
            tok_t arg = { NULL, 0 };
            for (size_t i = 0; i < name.n; i++) {
                if (name.s[i] == ' ' || name.s[i] == '\t') {
                    word = tok_trim((tok_t){ name.s, i });
                    arg = tok_trim((tok_t){ name.s + i, name.n - i });
                    break;
                }
            }
            if (!have_pack && !tok_eq(word, "pack")) return perr(c, OD_ERR_PARSE, "[pack] must be the first section");
            if (tok_eq(word, "pack")) {
                if (have_pack || arg.n) return perr(c, OD_ERR_PARSE, "duplicate or bad [pack]");
                have_pack = true;
                sec = SEC_PACK;
            } else if (tok_eq(word, "ecu")) {
                if (!key_chars_ok(arg)) return perr(c, OD_ERR_PARSE, "bad ecu name");
                if (find_ecu_name(p, arg) >= 0) return perr(c, OD_ERR_PARSE, "duplicate ecu");
                if (p->ecu_count >= OD_PACK_MAX_ECUS) return perr(c, OD_ERR_NO_SPACE, "too many ecus");
                ecu = &p->ecus[p->ecu_count++];
                memset(ecu, 0, sizeof(*ecu));
                (void)tok_copy(arg, ecu->name, sizeof(ecu->name));
                ecu->kwp_source = 0xF1U;
                sec = SEC_ECU;
            } else if (tok_eq(word, "match")) {
                if (arg.n) return perr(c, OD_ERR_PARSE, "bad [match]");
                if (p->match_count >= OD_PACK_MAX_MATCH) return perr(c, OD_ERR_NO_SPACE, "too many match rules");
                mt = &p->matches[p->match_count++];
                memset(mt, 0, sizeof(*mt));
                sec = SEC_MATCH;
            } else if (tok_eq(word, "signal")) {
                if (!key_chars_ok(arg)) return perr(c, OD_ERR_PARSE, "bad signal key");
                for (uint8_t i = 0; i < p->signal_count; i++) {
                    if (strlen(p->signals[i].key) == arg.n && memcmp(p->signals[i].key, arg.s, arg.n) == 0)
                        return perr(c, OD_ERR_PARSE, "duplicate signal key");
                }
                if (p->signal_count >= OD_PACK_MAX_SIGNALS) return perr(c, OD_ERR_NO_SPACE, "too many signals");
                sig = &p->signals[p->signal_count++];
                memset(sig, 0, sizeof(*sig));
                memset(&st, 0, sizeof(st));
                (void)tok_copy(arg, sig->key, sizeof(sig->key));
                sig->scale = 1.0;
                sig->bias = 0.0;
                sec = SEC_SIGNAL;
            } else if (tok_eq(word, "enum")) {
                if (!key_chars_ok(arg)) return perr(c, OD_ERR_PARSE, "bad enum table name");
                (void)tok_copy(arg, enum_name, sizeof(enum_name));
                sec = SEC_ENUM;
            } else if (tok_eq(word, "dtc")) {
                if (arg.n) return perr(c, OD_ERR_PARSE, "bad [dtc]");
                sec = SEC_DTC;
            } else {
                return perr(c, OD_ERR_PARSE, "unknown section");
            }
            continue;
        }

        if (sec == SEC_NONE) return perr(c, OD_ERR_PARSE, "content before first section");

        if (sec == SEC_ENUM || sec == SEC_DTC) {
            /* "lhs = zh | en | ja" */
            size_t eq = 0;
            while (eq < line.n && line.s[eq] != '=') eq++;
            if (eq >= line.n) return perr(c, OD_ERR_PARSE, "expected '='");
            tok_t lhs = tok_trim((tok_t){ line.s, eq });
            tok_t rhs = tok_trim((tok_t){ line.s + eq + 1U, line.n - eq - 1U });
            tok_t parts[3] = { { "", 0 }, { "", 0 }, { "", 0 } };
            size_t np = 0, ps = 0;
            for (size_t i = 0; i <= rhs.n; i++) {
                if (i == rhs.n || rhs.s[i] == '|') {
                    if (np >= 3U) return perr(c, OD_ERR_PARSE, "too many '|' fields (zh | en | ja)");
                    parts[np++] = tok_trim((tok_t){ rhs.s + ps, i - ps });
                    ps = i + 1U;
                }
            }
            if (sec == SEC_ENUM) {
                int64_t val;
                if (!parse_int64(lhs.s, lhs.n, &val)) return perr(c, OD_ERR_PARSE, "bad enum value");
                for (uint8_t i = 0; i < p->enum_count; i++) {
                    if (strcmp(p->enums[i].table, enum_name) == 0 && p->enums[i].value == val)
                        return perr(c, OD_ERR_PARSE, "duplicate enum value");
                }
                if (p->enum_count >= OD_PACK_MAX_ENUMS) return perr(c, OD_ERR_NO_SPACE, "too many enum entries");
                od_pack_enum_t *e = &p->enums[p->enum_count++];
                memset(e, 0, sizeof(*e));
                strcpy(e->table, enum_name);
                e->value = val;
                if (!copy_text(parts[0], e->zh, sizeof(e->zh)) || !copy_text(parts[1], e->en, sizeof(e->en)) ||
                    !copy_text(parts[2], e->ja, sizeof(e->ja)))
                    return perr(c, OD_ERR_PARSE, "enum text too long");
            } else {
                if (!dtc_code_ok(lhs)) return perr(c, OD_ERR_PARSE, "bad DTC code");
                char code[9];
                for (size_t i = 0; i < lhs.n; i++) code[i] = upcase(lhs.s[i]);
                code[lhs.n] = '\0';
                for (uint8_t i = 0; i < p->dtc_count; i++) {
                    if (strcmp(p->dtcs[i].code, code) == 0) return perr(c, OD_ERR_PARSE, "duplicate DTC code");
                }
                if (p->dtc_count >= OD_PACK_MAX_DTCS) return perr(c, OD_ERR_NO_SPACE, "too many DTCs");
                od_pack_dtc_t *d = &p->dtcs[p->dtc_count++];
                memset(d, 0, sizeof(*d));
                strcpy(d->code, code);
                if (!copy_text(parts[0], d->zh, sizeof(d->zh)) || !copy_text(parts[1], d->en, sizeof(d->en)) ||
                    !copy_text(parts[2], d->ja, sizeof(d->ja)))
                    return perr(c, OD_ERR_PARSE, "DTC text too long");
            }
            continue;
        }

        /* key = value */
        size_t eq = 0;
        while (eq < line.n && line.s[eq] != '=') eq++;
        if (eq >= line.n) return perr(c, OD_ERR_PARSE, "expected key = value");
        tok_t k = tok_trim((tok_t){ line.s, eq });
        tok_t v = tok_trim((tok_t){ line.s + eq + 1U, line.n - eq - 1U });
        if (k.n == 0U) return perr(c, OD_ERR_PARSE, "empty key");
        uint64_t u;

        if (sec == SEC_PACK) {
            od_pack_info_t *in = &p->info;
            if (tok_eq(k, "format")) {
                if (!parse_uint(v.s, v.n, 255U, &u)) return perr(c, OD_ERR_PARSE, "bad format");
                if (u != OD_PACK_TEXT_VERSION) return perr(c, OD_ERR_VERSION, "unsupported format version");
                in->format_version = (uint8_t)u;
                version_seen = true;
            } else if (tok_eq(k, "id")) {
                if (!key_chars_ok(v) || !tok_copy(v, in->id, sizeof(in->id))) return perr(c, OD_ERR_PARSE, "bad pack id");
            } else if (tok_eq(k, "make")) {
                if (!tok_copy(v, in->make, sizeof(in->make))) return perr(c, OD_ERR_PARSE, "make too long");
            } else if (tok_eq(k, "model")) {
                if (!tok_copy(v, in->model, sizeof(in->model))) return perr(c, OD_ERR_PARSE, "model too long");
            } else if (tok_eq(k, "status")) {
                if (!tok_copy(v, in->status, sizeof(in->status))) return perr(c, OD_ERR_PARSE, "status too long");
            } else if (tok_eq(k, "note")) {
                if (!tok_copy(v, in->note, sizeof(in->note))) return perr(c, OD_ERR_PARSE, "note too long");
            } else if (tok_eq(k, "year_from")) {
                od_err_t e = set_year(c, v, &in->year_from); if (e != OD_OK) return e;
            } else if (tok_eq(k, "year_to")) {
                od_err_t e = set_year(c, v, &in->year_to); if (e != OD_OK) return e;
            } else {
                return perr(c, OD_ERR_PARSE, "unknown key in [pack]");
            }
        } else if (sec == SEC_ECU) {
            if (tok_eq(k, "bus")) {
                if (!parse_bus(v, &ecu->bus)) return perr(c, OD_ERR_PARSE, "unknown bus");
                if (ecu->bus == OD_BUS_CAN29) ecu->extd_id = true;
            } else if (tok_eq(k, "req_id")) {
                if (!parse_uint(v.s, v.n, 0x1FFFFFFFU, &u)) return perr(c, OD_ERR_PARSE, "bad req_id");
                ecu->req_id = (uint32_t)u; ecu->has_req_id = true;
            } else if (tok_eq(k, "resp_id")) {
                if (!parse_uint(v.s, v.n, 0x1FFFFFFFU, &u)) return perr(c, OD_ERR_PARSE, "bad resp_id");
                ecu->resp_id = (uint32_t)u; ecu->has_resp_id = true;
            } else if (tok_eq(k, "kwp_target")) {
                if (!parse_uint(v.s, v.n, 0xFFU, &u)) return perr(c, OD_ERR_PARSE, "bad kwp_target");
                ecu->kwp_target = (uint8_t)u; ecu->has_kwp_target = true;
            } else if (tok_eq(k, "kwp_source")) {
                if (!parse_uint(v.s, v.n, 0xFFU, &u)) return perr(c, OD_ERR_PARSE, "bad kwp_source");
                ecu->kwp_source = (uint8_t)u;
            } else {
                return perr(c, OD_ERR_PARSE, "unknown key in [ecu]");
            }
        } else if (sec == SEC_MATCH) {
            if (tok_eq(k, "vin")) {
                if (!vin_pattern_ok(v)) return perr(c, OD_ERR_PARSE, "bad vin pattern");
                for (size_t i = 0; i < v.n; i++) mt->vin[i] = upcase(v.s[i]);
                mt->vin[v.n] = '\0';
                mt->vin_len = (uint8_t)v.n;
            } else if (tok_eq(k, "year_from")) {
                od_err_t e = set_year(c, v, &mt->year_from); if (e != OD_OK) return e;
            } else if (tok_eq(k, "year_to")) {
                od_err_t e = set_year(c, v, &mt->year_to); if (e != OD_OK) return e;
            } else {
                return perr(c, OD_ERR_PARSE, "unknown key in [match]");
            }
        } else if (sec == SEC_SIGNAL) {
            if (tok_eq(k, "ecu")) {
                int idx = find_ecu_name(p, v);
                if (idx < 0) return perr(c, OD_ERR_PARSE, "unknown ecu");
                sig->ecu = (uint8_t)idx;
            } else if (tok_eq(k, "service")) {
                if (!parse_uint(v.s, v.n, 0xBFU, &u) || u == 0U) return perr(c, OD_ERR_PARSE, "bad service");
                sig->service = (uint8_t)u; st.has_service = true;
            } else if (tok_eq(k, "id")) {
                if (v.n == 0U || v.n >= sizeof(st.id_str)) return perr(c, OD_ERR_PARSE, "bad signal id");
                memcpy(st.id_str, v.s, v.n); st.id_str[v.n] = '\0'; st.id_n = v.n;
                st.has_id = true;
            } else if (tok_eq(k, "id_len")) {
                if (!parse_uint(v.s, v.n, OD_PACK_MAX_ID_LEN, &u) || u == 0U) return perr(c, OD_ERR_PARSE, "bad id_len");
                st.id_len_decl = (uint8_t)u;
            } else if (tok_eq(k, "resp_prefix")) {
                if (!parse_hex_bytes(v.s, v.n, sig->prefix, OD_PACK_MAX_PREFIX, &sig->prefix_len))
                    return perr(c, OD_ERR_PARSE, "bad resp_prefix");
                st.has_prefix = true;
            } else if (tok_eq(k, "offset")) {
                if (!parse_uint(v.s, v.n, 4095U, &u)) return perr(c, OD_ERR_PARSE, "bad offset");
                sig->offset = (uint16_t)u; st.has_offset = true;
            } else if (tok_eq(k, "length")) {
                if (!parse_uint(v.s, v.n, 8U, &u) || u == 0U) return perr(c, OD_ERR_PARSE, "length must be 1..8");
                sig->length = (uint8_t)u; st.has_length = true;
            } else if (tok_eq(k, "bit_start")) {
                if (!parse_uint(v.s, v.n, 63U, &u)) return perr(c, OD_ERR_PARSE, "bad bit_start");
                sig->bit_start = (uint16_t)u; st.has_bit_start = true;
            } else if (tok_eq(k, "bit_len")) {
                if (!parse_uint(v.s, v.n, 64U, &u) || u == 0U) return perr(c, OD_ERR_PARSE, "bit_len must be 1..64");
                sig->bit_len = (uint8_t)u; st.has_bit_len = true;
            } else if (tok_eq(k, "signed")) {
                if (tok_eq(v, "yes") || tok_eq(v, "true") || tok_eq(v, "1")) sig->is_signed = true;
                else if (tok_eq(v, "no") || tok_eq(v, "false") || tok_eq(v, "0")) sig->is_signed = false;
                else return perr(c, OD_ERR_PARSE, "signed must be yes/no");
            } else if (tok_eq(k, "byte_order")) {
                if (tok_eq(v, "big") || tok_eq(v, "be")) sig->little_endian = false;
                else if (tok_eq(v, "little") || tok_eq(v, "le")) sig->little_endian = true;
                else return perr(c, OD_ERR_PARSE, "byte_order must be big/little");
            } else if (tok_eq(k, "scale")) {
                if (!parse_number(v.s, v.n, &sig->scale)) return perr(c, OD_ERR_PARSE, "bad scale");
                st.has_scale = true;
            } else if (tok_eq(k, "bias")) {
                if (!parse_number(v.s, v.n, &sig->bias)) return perr(c, OD_ERR_PARSE, "bad bias");
                st.has_bias = true;
            } else if (tok_eq(k, "expr")) {
                if (!expr_eval(v.s, v.n, 1.0, NULL) || !tok_copy(v, sig->expr, sizeof(sig->expr)))
                    return perr(c, OD_ERR_PARSE, "bad expr");
                st.has_expr = true;
            } else if (tok_eq(k, "unit")) {
                if (!tok_copy(v, sig->unit, sizeof(sig->unit))) return perr(c, OD_ERR_PARSE, "unit too long");
            } else if (tok_eq(k, "min")) {
                if (!parse_number(v.s, v.n, &sig->min)) return perr(c, OD_ERR_PARSE, "bad min");
                sig->has_min = true;
            } else if (tok_eq(k, "max")) {
                if (!parse_number(v.s, v.n, &sig->max)) return perr(c, OD_ERR_PARSE, "bad max");
                sig->has_max = true;
            } else if (tok_eq(k, "enum")) {
                if (!key_chars_ok(v) || !tok_copy(v, sig->enum_table, sizeof(sig->enum_table)))
                    return perr(c, OD_ERR_PARSE, "bad enum reference");
            } else if (tok_eq(k, "name_zh")) {
                if (!tok_copy(v, sig->name_zh, sizeof(sig->name_zh))) return perr(c, OD_ERR_PARSE, "name too long");
            } else if (tok_eq(k, "name_en")) {
                if (!tok_copy(v, sig->name_en, sizeof(sig->name_en))) return perr(c, OD_ERR_PARSE, "name too long");
            } else if (tok_eq(k, "name_ja")) {
                if (!tok_copy(v, sig->name_ja, sizeof(sig->name_ja))) return perr(c, OD_ERR_PARSE, "name too long");
            } else {
                return perr(c, OD_ERR_PARSE, "unknown key in [signal]");
            }
        }
    }

    od_err_t fe = finish_signal(c, sig, &st);
    if (fe != OD_OK) return fe;
    if (!have_pack) return perr(c, OD_ERR_PARSE, "missing [pack] section");
    if (!version_seen) return perr(c, OD_ERR_PARSE, "missing format version");
    if (p->info.year_from && p->info.year_to && p->info.year_from > p->info.year_to)
        return perr(c, OD_ERR_PARSE, "year_from > year_to");
    for (uint8_t i = 0; i < p->match_count; i++) {
        const od_pack_match_t *m = &p->matches[i];
        if (m->vin_len == 0U) return perr(c, OD_ERR_PARSE, "[match] without vin");
        if (m->year_from && m->year_to && m->year_from > m->year_to)
            return perr(c, OD_ERR_PARSE, "match year_from > year_to");
    }
    for (uint8_t i = 0; i < p->ecu_count; i++) {
        const od_pack_ecu_t *e = &p->ecus[i];
        if (!e->extd_id && ((e->has_req_id && e->req_id > 0x7FFU) || (e->has_resp_id && e->resp_id > 0x7FFU)))
            return perr(c, OD_ERR_PARSE, "11-bit CAN id out of range");
    }
    /* enum references must exist */
    for (uint8_t i = 0; i < p->signal_count; i++) {
        const od_pack_signal_t *s = &p->signals[i];
        if (s->ecu >= p->ecu_count && p->ecu_count > 0U) return perr(c, OD_ERR_PARSE, "signal ecu index invalid");
        if (p->ecu_count == 0U) return perr(c, OD_ERR_PARSE, "signal defined but no [ecu]");
        if (s->enum_table[0]) {
            bool found = false;
            for (uint8_t j = 0; j < p->enum_count; j++) {
                if (strcmp(p->enums[j].table, s->enum_table) == 0) { found = true; break; }
            }
            if (!found) return perr(c, OD_ERR_PARSE, "signal references unknown enum table");
        }
    }
    return OD_OK;
}

/* ======================================================================
 * Binary pack loader (.odpb), little-endian, see docs/车型解码包格式.md
 *
 * Header (24 bytes):
 *   0  "ODPB"      4  version u16   6  header_len u16 (=24)
 *   8  total_len u32  12 crc32 u32 (over whole file with bytes 12..15 = 0)
 *   16 ecu u8  17 match u8  18 signal u8  19 enum u8  20 dtc u8  21..23 reserved
 * Strings: u8 length + bytes (UTF-8). Doubles: IEEE-754 binary64 LE.
 * ====================================================================== */

typedef struct {
    const uint8_t *b;
    size_t         n;
    size_t         i;
    bool           bad;
} rd_t;

static uint8_t rd_u8(rd_t *r)
{
    if (r->i >= r->n) { r->bad = true; return 0U; }
    return r->b[r->i++];
}

static uint16_t rd_u16(rd_t *r)
{
    uint16_t a = rd_u8(r);
    uint16_t b = rd_u8(r);
    return (uint16_t)(a | (uint16_t)(b << 8));
}

static uint32_t rd_u32(rd_t *r)
{
    uint32_t v = 0;
    for (int k = 0; k < 4; k++) v |= (uint32_t)rd_u8(r) << (8 * k);
    return v;
}

static uint64_t rd_u64(rd_t *r)
{
    uint64_t v = 0;
    for (int k = 0; k < 8; k++) v |= (uint64_t)rd_u8(r) << (8 * k);
    return v;
}

static double rd_f64(rd_t *r)
{
    uint64_t bits = rd_u64(r);
    double d;
    uint8_t le[8];
    for (int k = 0; k < 8; k++) le[k] = (uint8_t)(bits >> (8 * k));
    /* assemble in native order via memcpy of bytes placed by significance */
    uint8_t native[8];
    const uint16_t one = 1U;
    bool host_le = (*(const uint8_t *)&one) == 1U;
    for (int k = 0; k < 8; k++) native[k] = host_le ? le[k] : le[7 - k];
    memcpy(&d, native, 8);
    return d;
}

static bool rd_str(rd_t *r, char *dst, size_t cap)
{
    uint8_t l = rd_u8(r);
    if (r->bad || (size_t)l + 1U > cap || r->i + l > r->n) { r->bad = true; return false; }
    for (uint8_t k = 0; k < l; k++) {
        if (r->b[r->i + k] == 0U) { r->bad = true; return false; }
    }
    memcpy(dst, r->b + r->i, l);
    dst[l] = '\0';
    r->i += l;
    return true;
}

static bool finite_d(double d)
{
    return d == d && d <= 1.7976931348623157e308 && d >= -1.7976931348623157e308;
}

static od_err_t parse_binary(parse_ctx_t *c, const uint8_t *buf, size_t len)
{
    od_pack_t *p = c->p;
    rd_t r = { buf, len, 0U, false };
    if (len < 24U) return perr(c, OD_ERR_PARSE, "binary pack too short");
    uint16_t ver = (uint16_t)(buf[4] | (buf[5] << 8));
    uint16_t hlen = (uint16_t)(buf[6] | (buf[7] << 8));
    uint32_t total = (uint32_t)buf[8] | ((uint32_t)buf[9] << 8) | ((uint32_t)buf[10] << 16) | ((uint32_t)buf[11] << 24);
    uint32_t crc = (uint32_t)buf[12] | ((uint32_t)buf[13] << 8) | ((uint32_t)buf[14] << 16) | ((uint32_t)buf[15] << 24);
    if (ver != OD_PACK_BIN_VERSION) return perr(c, OD_ERR_VERSION, "unsupported binary pack version");
    if (hlen != 24U) return perr(c, OD_ERR_PARSE, "bad binary header length");
    if (total != len) return perr(c, OD_ERR_PARSE, "binary length mismatch");
    /* CRC with the crc field treated as zero */
    uint32_t calc = 0xFFFFFFFFU;
    for (size_t i = 0; i < len; i++) {
        uint8_t byte = (i >= 12U && i < 16U) ? 0U : buf[i];
        calc ^= byte;
        for (int b = 0; b < 8; b++) {
            uint32_t mask = (uint32_t)(-(int32_t)(calc & 1U));
            calc = (calc >> 1) ^ (0xEDB88320U & mask);
        }
    }
    calc ^= 0xFFFFFFFFU;
    if (calc != crc) return perr(c, OD_ERR_PARSE, "binary CRC mismatch");
    uint8_t ne = buf[16], nm = buf[17], ns = buf[18], nn = buf[19], nd = buf[20];
    if (ne > OD_PACK_MAX_ECUS || nm > OD_PACK_MAX_MATCH || ns > OD_PACK_MAX_SIGNALS ||
        nn > OD_PACK_MAX_ENUMS || nd > OD_PACK_MAX_DTCS)
        return perr(c, OD_ERR_NO_SPACE, "binary pack exceeds capacity");
    if (buf[21] || buf[22] || buf[23]) return perr(c, OD_ERR_PARSE, "reserved bytes not zero");

    r.i = 24U;
    p->info.format_version = (uint8_t)ver;
    p->info.is_binary = true;
    c->line = 0U;
    if (!rd_str(&r, p->info.id, sizeof(p->info.id)) || !rd_str(&r, p->info.make, sizeof(p->info.make)) ||
        !rd_str(&r, p->info.model, sizeof(p->info.model)) || !rd_str(&r, p->info.status, sizeof(p->info.status)) ||
        !rd_str(&r, p->info.note, sizeof(p->info.note)))
        return perr(c, OD_ERR_PARSE, "bad binary metadata string");
    p->info.year_from = rd_u16(&r);
    p->info.year_to = rd_u16(&r);

    for (uint8_t i = 0; i < ne; i++) {
        od_pack_ecu_t *e = &p->ecus[i];
        c->line = i + 1U;
        memset(e, 0, sizeof(*e));
        if (!rd_str(&r, e->name, sizeof(e->name))) return perr(c, OD_ERR_PARSE, "bad ecu name");
        uint8_t bus = rd_u8(&r);
        uint8_t flags = rd_u8(&r);
        if (bus > OD_BUS_J1850_VPW) return perr(c, OD_ERR_PARSE, "bad ecu bus");
        e->bus = (od_bus_t)bus;
        e->has_req_id = (flags & 1U) != 0U;
        e->has_resp_id = (flags & 2U) != 0U;
        e->has_kwp_target = (flags & 4U) != 0U;
        e->extd_id = (flags & 8U) != 0U || e->bus == OD_BUS_CAN29;
        e->req_id = rd_u32(&r);
        e->resp_id = rd_u32(&r);
        e->kwp_target = rd_u8(&r);
        e->kwp_source = rd_u8(&r);
        if (!e->extd_id && ((e->has_req_id && e->req_id > 0x7FFU) || (e->has_resp_id && e->resp_id > 0x7FFU)))
            return perr(c, OD_ERR_PARSE, "11-bit CAN id out of range");
        if ((e->has_req_id && e->req_id > 0x1FFFFFFFU) || (e->has_resp_id && e->resp_id > 0x1FFFFFFFU))
            return perr(c, OD_ERR_PARSE, "CAN id out of range");
        p->ecu_count = (uint8_t)(i + 1U);
    }
    for (uint8_t i = 0; i < nm; i++) {
        od_pack_match_t *m = &p->matches[i];
        c->line = i + 1U;
        memset(m, 0, sizeof(*m));
        uint8_t vl = rd_u8(&r);
        if (r.bad || vl == 0U || vl > 17U || r.i + vl > r.n) return perr(c, OD_ERR_PARSE, "bad vin pattern");
        tok_t vt = { (const char *)(r.b + r.i), vl };
        if (!vin_pattern_ok(vt)) return perr(c, OD_ERR_PARSE, "bad vin pattern");
        for (uint8_t k = 0; k < vl; k++) m->vin[k] = upcase((char)r.b[r.i + k]);
        m->vin[vl] = '\0';
        m->vin_len = vl;
        r.i += vl;
        m->year_from = rd_u16(&r);
        m->year_to = rd_u16(&r);
        if (m->year_from && m->year_to && m->year_from > m->year_to) return perr(c, OD_ERR_PARSE, "match year_from > year_to");
        p->match_count = (uint8_t)(i + 1U);
    }
    for (uint8_t i = 0; i < ns; i++) {
        od_pack_signal_t *s = &p->signals[i];
        c->line = i + 1U;
        memset(s, 0, sizeof(*s));
        if (!rd_str(&r, s->key, sizeof(s->key)) || !key_chars_ok((tok_t){ s->key, strlen(s->key) }))
            return perr(c, OD_ERR_PARSE, "bad signal key");
        for (uint8_t j = 0; j < i; j++)
            if (strcmp(p->signals[j].key, s->key) == 0) return perr(c, OD_ERR_PARSE, "duplicate signal key");
        s->ecu = rd_u8(&r);
        s->service = rd_u8(&r);
        s->id_len = rd_u8(&r);
        for (int k = 0; k < 3; k++) s->id[k] = rd_u8(&r);
        s->prefix_len = rd_u8(&r);
        for (int k = 0; k < 8; k++) s->prefix[k] = rd_u8(&r);
        s->offset = rd_u16(&r);
        s->length = rd_u8(&r);
        s->bit_start = rd_u8(&r);
        s->bit_len = rd_u8(&r);
        uint8_t fl = rd_u8(&r);
        s->is_signed = (fl & 1U) != 0U;
        s->little_endian = (fl & 2U) != 0U;
        s->has_min = (fl & 4U) != 0U;
        s->has_max = (fl & 8U) != 0U;
        bool has_expr = (fl & 16U) != 0U;
        s->scale = rd_f64(&r);
        s->bias = rd_f64(&r);
        s->min = rd_f64(&r);
        s->max = rd_f64(&r);
        if (!rd_str(&r, s->expr, sizeof(s->expr)) || !rd_str(&r, s->unit, sizeof(s->unit)) ||
            !rd_str(&r, s->enum_table, sizeof(s->enum_table)) || !rd_str(&r, s->name_zh, sizeof(s->name_zh)) ||
            !rd_str(&r, s->name_en, sizeof(s->name_en)) || !rd_str(&r, s->name_ja, sizeof(s->name_ja)))
            return perr(c, OD_ERR_PARSE, "bad signal string");
        if (r.bad) return perr(c, OD_ERR_PARSE, "truncated binary signal");
        if (ne == 0U || s->ecu >= ne) return perr(c, OD_ERR_PARSE, "signal ecu index invalid");
        if (s->service == 0U || s->service > 0xBFU) return perr(c, OD_ERR_PARSE, "bad service");
        if (s->id_len > OD_PACK_MAX_ID_LEN) return perr(c, OD_ERR_PARSE, "bad id_len");
        if (s->prefix_len == 0U || s->prefix_len > OD_PACK_MAX_PREFIX) return perr(c, OD_ERR_PARSE, "bad resp_prefix");
        if (s->offset > 4095U) return perr(c, OD_ERR_PARSE, "bad offset");
        if (s->length == 0U || s->length > 8U) return perr(c, OD_ERR_PARSE, "length must be 1..8");
        if (s->bit_start >= (uint16_t)s->length * 8U) return perr(c, OD_ERR_PARSE, "bit_start beyond field");
        if (s->bit_len == 0U || s->bit_len > 64U) return perr(c, OD_ERR_PARSE, "bit_len must be 1..64");
        if ((uint32_t)s->bit_start + s->bit_len > (uint32_t)s->length * 8U)
            return perr(c, OD_ERR_PARSE, "bit field exceeds length");
        if (s->is_signed && s->bit_len < 2U) return perr(c, OD_ERR_PARSE, "signed field needs bit_len >= 2");
        if (!finite_d(s->scale) || !finite_d(s->bias) || !finite_d(s->min) || !finite_d(s->max))
            return perr(c, OD_ERR_PARSE, "non-finite number");
        if (s->has_min && s->has_max && s->min > s->max) return perr(c, OD_ERR_PARSE, "min > max");
        if (has_expr) {
            if (!expr_eval(s->expr, strlen(s->expr), 1.0, NULL)) return perr(c, OD_ERR_PARSE, "bad expr");
        } else if (s->expr[0]) {
            return perr(c, OD_ERR_PARSE, "expr present without flag");
        }
        p->signal_count = (uint8_t)(i + 1U);
    }
    for (uint8_t i = 0; i < nn; i++) {
        od_pack_enum_t *e = &p->enums[i];
        c->line = i + 1U;
        memset(e, 0, sizeof(*e));
        if (!rd_str(&r, e->table, sizeof(e->table)) || !key_chars_ok((tok_t){ e->table, strlen(e->table) }))
            return perr(c, OD_ERR_PARSE, "bad enum table name");
        e->value = (int64_t)rd_u64(&r);
        if (!rd_str(&r, e->zh, sizeof(e->zh)) || !rd_str(&r, e->en, sizeof(e->en)) || !rd_str(&r, e->ja, sizeof(e->ja)))
            return perr(c, OD_ERR_PARSE, "bad enum text");
        for (uint8_t j = 0; j < i; j++)
            if (strcmp(p->enums[j].table, e->table) == 0 && p->enums[j].value == e->value)
                return perr(c, OD_ERR_PARSE, "duplicate enum value");
        p->enum_count = (uint8_t)(i + 1U);
    }
    for (uint8_t i = 0; i < nd; i++) {
        od_pack_dtc_t *d = &p->dtcs[i];
        c->line = i + 1U;
        memset(d, 0, sizeof(*d));
        if (!rd_str(&r, d->code, sizeof(d->code)) || !dtc_code_ok((tok_t){ d->code, strlen(d->code) }))
            return perr(c, OD_ERR_PARSE, "bad DTC code");
        for (size_t k = 0; d->code[k]; k++) d->code[k] = upcase(d->code[k]);
        if (!rd_str(&r, d->zh, sizeof(d->zh)) || !rd_str(&r, d->en, sizeof(d->en)) || !rd_str(&r, d->ja, sizeof(d->ja)))
            return perr(c, OD_ERR_PARSE, "bad DTC text");
        for (uint8_t j = 0; j < i; j++)
            if (strcmp(p->dtcs[j].code, d->code) == 0) return perr(c, OD_ERR_PARSE, "duplicate DTC code");
        p->dtc_count = (uint8_t)(i + 1U);
    }
    if (r.bad) return perr(c, OD_ERR_PARSE, "truncated binary pack");
    if (r.i != r.n) return perr(c, OD_ERR_PARSE, "trailing bytes in binary pack");
    for (uint8_t i = 0; i < p->signal_count; i++) {
        const od_pack_signal_t *s = &p->signals[i];
        if (s->enum_table[0]) {
            bool found = false;
            for (uint8_t j = 0; j < p->enum_count; j++)
                if (strcmp(p->enums[j].table, s->enum_table) == 0) { found = true; break; }
            if (!found) return perr(c, OD_ERR_PARSE, "signal references unknown enum table");
        }
    }
    return OD_OK;
}

od_err_t od_pack_load(od_pack_t *pack, const void *buf, size_t len, od_pack_error_t *err)
{
    if (err) { err->line = 0U; err->code = OD_OK; err->msg = "ok"; }
    if (!pack) return OD_ERR_INVALID_ARG;
    memset(pack, 0, sizeof(*pack));
    parse_ctx_t c = { pack, err, 0U };
    if (!buf || len == 0U) return perr(&c, OD_ERR_INVALID_ARG, "empty input");
    const uint8_t *b = (const uint8_t *)buf;
    od_err_t rc;
    if (len >= 4U && memcmp(b, "ODPB", 4) == 0) {
        rc = parse_binary(&c, b, len);
    } else {
        rc = parse_text(&c, (const char *)buf, len);
    }
    if (rc != OD_OK) memset(pack, 0, sizeof(*pack));
    return rc;
}

/* ======================================================================
 * Lookup, request building, decoding
 * ====================================================================== */

int od_pack_find_signal(const od_pack_t *pack, const char *key)
{
    if (!pack || !key) return -1;
    for (uint8_t i = 0; i < pack->signal_count; i++)
        if (strcmp(pack->signals[i].key, key) == 0) return (int)i;
    return -1;
}

od_err_t od_pack_build_request(const od_pack_t *pack, int signal_idx, od_request_t *out)
{
    if (!pack || !out || signal_idx < 0 || signal_idx >= (int)pack->signal_count) return OD_ERR_INVALID_ARG;
    const od_pack_signal_t *s = &pack->signals[signal_idx];
    memset(out, 0, sizeof(*out));
    out->pdu[0] = s->service;
    memcpy(&out->pdu[1], s->id, s->id_len);
    out->pdu_len = (uint8_t)(1U + s->id_len);
    if (s->ecu < pack->ecu_count) {
        const od_pack_ecu_t *e = &pack->ecus[s->ecu];
        out->bus = e->bus;
        out->extd_id = e->extd_id;
        if (e->has_req_id) { out->can_id = e->req_id; out->has_can_id = true; }
        if (e->has_resp_id) { out->resp_can_id = e->resp_id; out->has_resp_can_id = true; }
        if (e->has_kwp_target) {
            out->kwp_target = e->kwp_target;
            out->kwp_source = e->kwp_source;
            out->has_kwp_addr = true;
        }
    }
    return OD_OK;
}

/* Extract bits. Big-endian: bit index 0 = MSB of byte 0, increasing toward LSB
 * then into the next byte. Little-endian: bit index 0 = LSB of byte 0,
 * increasing toward MSB then into the next byte. */
static uint64_t extract_bits(const uint8_t *f, const od_pack_signal_t *s)
{
    uint64_t v = 0U;
    for (uint32_t k = 0; k < s->bit_len; k++) {
        uint32_t idx = (uint32_t)s->bit_start + k;
        uint32_t byte = idx / 8U;
        uint32_t bit;
        if (s->little_endian) bit = idx % 8U;
        else bit = 7U - (idx % 8U);
        uint32_t b = (f[byte] >> bit) & 1U;
        if (s->little_endian) v |= (uint64_t)b << k;
        else v = (v << 1) | b;
    }
    return v;
}

static const char *pick_lang(od_lang_t lang, const char *zh, const char *en, const char *ja)
{
    const char *first = (lang == OD_LANG_ZH) ? zh : (lang == OD_LANG_JA) ? ja : en;
    if (first && first[0]) return first;
    if (en && en[0]) return en;
    if (zh && zh[0]) return zh;
    if (ja && ja[0]) return ja;
    return "";
}

od_err_t od_pack_decode(const od_pack_t *pack, int signal_idx,
                        const uint8_t *resp, size_t resp_len, od_lang_t lang,
                        od_value_t *out, uint8_t *out_nrc)
{
    if (out_nrc) *out_nrc = 0U;
    if (!pack || !resp || !out || signal_idx < 0 || signal_idx >= (int)pack->signal_count) return OD_ERR_INVALID_ARG;
    memset(out, 0, sizeof(*out));
    out->unit = ""; out->name = ""; out->text = "";
    const od_pack_signal_t *s = &pack->signals[signal_idx];

    if (resp_len >= 3U && resp[0] == 0x7FU && resp[1] == s->service) {
        if (out_nrc) *out_nrc = resp[2];
        return OD_ERR_NEGATIVE;
    }
    if (resp_len < s->prefix_len || memcmp(resp, s->prefix, s->prefix_len) != 0) return OD_ERR_PROTOCOL;
    size_t off = s->offset;
    if (off > resp_len || (size_t)s->length > resp_len - off) return OD_ERR_NO_DATA;

    uint64_t bits = extract_bits(resp + off, s);
    int64_t raw;
    if (s->is_signed && s->bit_len < 64U && (bits & (1ULL << (s->bit_len - 1U)))) {
        raw = (int64_t)(bits | ~((1ULL << s->bit_len) - 1ULL));
    } else {
        raw = (int64_t)bits; /* 64-bit unsigned values above INT64_MAX wrap; see docs */
    }
    double x = (s->is_signed || s->bit_len < 64U) ? (double)raw : (double)bits;
    double v;
    if (s->expr[0]) {
        if (!expr_eval(s->expr, strlen(s->expr), x, &v)) return OD_ERR_EXPR;
    } else {
        v = x * s->scale + s->bias;
    }

    out->source = OD_VAL_PACK;
    out->value = v;
    out->raw = raw;
    out->is_signed = s->is_signed;
    out->unit = s->unit;
    out->name = pick_lang(lang, s->name_zh, s->name_en, s->name_ja);
    if (out->name[0] == '\0') out->name = s->key;
    out->out_of_range = (s->has_min && v < s->min) || (s->has_max && v > s->max);
    if (s->enum_table[0]) {
        out->has_enum = true;
        for (uint8_t i = 0; i < pack->enum_count; i++) {
            const od_pack_enum_t *e = &pack->enums[i];
            if (strcmp(e->table, s->enum_table) == 0 && e->value == raw) {
                out->text = pick_lang(lang, e->zh, e->en, e->ja);
                out->enum_known = true;
                break;
            }
        }
    }
    return OD_OK;
}

/* ======================================================================
 * DTC lookup
 * ====================================================================== */

/* Generic SAE J2012 standardized DTC descriptions (small subset). */
typedef struct { const char *code; const char *zh; const char *en; const char *ja; } generic_dtc_t;
static const generic_dtc_t k_generic_dtc[] = {
    { "P0100", "空气流量传感器电路故障", "Mass or Volume Air Flow Circuit Malfunction", "エアフロメーター回路異常" },
    { "P0115", "发动机冷却液温度传感器电路故障", "Engine Coolant Temperature Circuit Malfunction", "水温センサー回路異常" },
    { "P0120", "节气门/踏板位置传感器电路故障", "Throttle/Pedal Position Sensor Circuit Malfunction", "スロットルポジションセンサー回路異常" },
    { "P0130", "氧传感器电路故障（第1列，传感器1）", "O2 Sensor Circuit Malfunction (Bank 1 Sensor 1)", "O2センサー回路異常（バンク1センサー1）" },
    { "P0171", "系统过稀（第1列）", "System Too Lean (Bank 1)", "燃料系統リーン（バンク1）" },
    { "P0172", "系统过浓（第1列）", "System Too Rich (Bank 1)", "燃料系統リッチ（バンク1）" },
    { "P0300", "检测到随机/多缸失火", "Random/Multiple Cylinder Misfire Detected", "ランダム/複数気筒失火検出" },
    { "P0301", "检测到1缸失火", "Cylinder 1 Misfire Detected", "1番気筒失火検出" },
    { "P0302", "检测到2缸失火", "Cylinder 2 Misfire Detected", "2番気筒失火検出" },
    { "P0303", "检测到3缸失火", "Cylinder 3 Misfire Detected", "3番気筒失火検出" },
    { "P0304", "检测到4缸失火", "Cylinder 4 Misfire Detected", "4番気筒失火検出" },
    { "P0420", "催化转化器效率低于阈值（第1列）", "Catalyst System Efficiency Below Threshold (Bank 1)", "触媒効率低下（バンク1）" },
    { "P0500", "车速传感器故障", "Vehicle Speed Sensor Malfunction", "車速センサー異常" },
};

static bool norm_code(const char *code, char out[9])
{
    if (!code) return false;
    size_t n = strlen(code);
    if (n > 8U) return false;
    tok_t t = { code, n };
    if (!dtc_code_ok(t)) return false;
    for (size_t i = 0; i < n; i++) out[i] = upcase(code[i]);
    out[n] = '\0';
    return true;
}

od_err_t od_dtc_lookup(const od_pack_t *pack, const char *code, od_lang_t lang,
                       const char **out_text, uint8_t *out_source)
{
    if (out_text) *out_text = "";
    if (out_source) *out_source = 0U;
    if (!out_text) return OD_ERR_INVALID_ARG;
    char c[9];
    if (!norm_code(code, c)) return OD_ERR_INVALID_ARG;
    if (pack) {
        for (int pass = 0; pass < 2; pass++) {
            if (pass == 1 && strlen(c) != 8U) break;
            char key[9];
            strcpy(key, c);
            if (pass == 1) key[5] = '\0';
            for (uint8_t i = 0; i < pack->dtc_count; i++) {
                if (strcmp(pack->dtcs[i].code, key) == 0) {
                    *out_text = pick_lang(lang, pack->dtcs[i].zh, pack->dtcs[i].en, pack->dtcs[i].ja);
                    if (out_source) *out_source = 1U;
                    return OD_OK;
                }
            }
        }
    }
    char base[6];
    memcpy(base, c, 5); base[5] = '\0';
    for (size_t i = 0; i < sizeof(k_generic_dtc) / sizeof(k_generic_dtc[0]); i++) {
        if (strcmp(k_generic_dtc[i].code, base) == 0) {
            *out_text = pick_lang(lang, k_generic_dtc[i].zh, k_generic_dtc[i].en, k_generic_dtc[i].ja);
            if (out_source) *out_source = 2U;
            return OD_OK;
        }
    }
    return OD_ERR_NOT_FOUND;
}

od_err_t od_dtc_format_uds(uint8_t hi, uint8_t mid, uint8_t ftb, char out[9])
{
    if (!out) return OD_ERR_INVALID_ARG;
    od_dtc_t d;
    od_dtc_decode(hi, mid, &d);
    static const char hexd[] = "0123456789ABCDEF";
    memcpy(out, d.code, 5);
    out[5] = '-';
    out[6] = hexd[ftb >> 4];
    out[7] = hexd[ftb & 0x0FU];
    out[8] = '\0';
    return OD_OK;
}

/* ======================================================================
 * VIN matching
 * ====================================================================== */

int od_pack_match_vin(const od_pack_t *pack, const char *vin, uint16_t year)
{
    if (!pack || !od_vin_is_valid(vin)) return -1;
    int best = 0;
    for (uint8_t i = 0; i < pack->match_count; i++) {
        const od_pack_match_t *m = &pack->matches[i];
        if (m->vin_len == 0U) continue;
        bool ok = true;
        for (uint8_t k = 0; k < m->vin_len; k++) {
            if (m->vin[k] != '?' && m->vin[k] != upcase(vin[k])) { ok = false; break; }
        }
        if (!ok) continue;
        if (year != 0U) {
            if (m->year_from && year < m->year_from) continue;
            if (m->year_to && year > m->year_to) continue;
        } else {
            /* year unknown: rules are still candidates */
        }
        if ((int)m->vin_len > best) best = (int)m->vin_len;
    }
    if (best > 0 && year != 0U) {
        if (pack->info.year_from && year < pack->info.year_from) return 0;
        if (pack->info.year_to && year > pack->info.year_to) return 0;
    }
    return best;
}

int od_pack_select(const od_pack_t *const *packs, size_t count, const char *vin, uint16_t year)
{
    if (!packs || count == 0U || !vin) return -1;
    int best = -1;
    int best_score = 0;
    for (size_t i = 0; i < count; i++) {
        if (!packs[i]) continue;
        int sc = od_pack_match_vin(packs[i], vin, year);
        if (sc > best_score) { best_score = sc; best = (int)i; }
    }
    return best;
}

/* ======================================================================
 * Standard fallback
 * ====================================================================== */

od_err_t od_decode_standard_mode01(const uint8_t *resp, size_t resp_len, od_value_t *out)
{
    if (!resp || !out) return OD_ERR_INVALID_ARG;
    memset(out, 0, sizeof(*out));
    out->unit = ""; out->name = ""; out->text = "";
    if (resp_len < 2U || resp[0] != 0x41U) return OD_ERR_PROTOCOL;
    uint8_t pid = resp[1];
    const od_pid_info_t *info = od_pid_lookup(pid);
    if (!info) return OD_ERR_NOT_FOUND;
    if (resp_len - 2U < info->data_bytes) return OD_ERR_NO_DATA;
    float v = 0.0f;
    od_err_t rc = od_pid_convert(pid, resp + 2, resp_len - 2U, &v);
    if (rc != OD_OK) return rc;
    uint32_t raw = resp[2];
    if (info->data_bytes == 2U) raw = ((uint32_t)resp[2] << 8) | resp[3];
    out->source = OD_VAL_STD;
    out->value = (double)v;
    out->raw = (int64_t)raw;
    out->unit = info->unit;
    out->name = info->name;
    out->std_pid = pid;
    return OD_OK;
}

od_err_t od_decode_auto(const od_pack_t *pack, const char *key,
                        const uint8_t *resp, size_t resp_len, od_lang_t lang,
                        od_value_t *out)
{
    if (!resp || !out) return OD_ERR_INVALID_ARG;
    if (pack && key) {
        int idx = od_pack_find_signal(pack, key);
        if (idx >= 0) return od_pack_decode(pack, idx, resp, resp_len, lang, out, NULL);
    }
    return od_decode_standard_mode01(resp, resp_len, out);
}
