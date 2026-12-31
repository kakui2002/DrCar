/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Written from scratch by 郭知秋, Grok Bot
 *
 * opendiag_decode_cli - host demo for the vehicle-pack decoding engine.
 *
 *   opendiag_decode_cli info    PACK
 *   opendiag_decode_cli list    PACK [zh|en|ja]
 *   opendiag_decode_cli request PACK SIGNAL
 *   opendiag_decode_cli decode  PACK SIGNAL HEXBYTES [zh|en|ja]
 *   opendiag_decode_cli dtc     PACK|- CODE [zh|en|ja]
 *   opendiag_decode_cli match   VIN [YEAR] PACK...
 *   opendiag_decode_cli std     HEXBYTES          (standard SAE J1979 Mode 01)
 */

#include "od_decode.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static od_pack_t g_packs[8];

static int read_file(const char *path, uint8_t **buf, size_t *len)
{
    FILE *f = fopen(path, "rb");
    if (!f) { fprintf(stderr, "cannot open %s\n", path); return -1; }
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (n < 0) { fclose(f); return -1; }
    *buf = (uint8_t *)malloc((size_t)n + 1U);
    if (!*buf) { fclose(f); return -1; }
    if (fread(*buf, 1, (size_t)n, f) != (size_t)n) { fclose(f); free(*buf); return -1; }
    fclose(f);
    *len = (size_t)n;
    return 0;
}

static int load_pack(od_pack_t *p, const char *path)
{
    uint8_t *buf;
    size_t len;
    od_pack_error_t err;
    if (read_file(path, &buf, &len) != 0) return -1;
    od_err_t rc = od_pack_load(p, buf, len, &err);
    free(buf);
    if (rc != OD_OK) {
        fprintf(stderr, "%s: %s at line %u: %s\n", path, od_decode_strerror(rc), (unsigned)err.line, err.msg);
        return -1;
    }
    return 0;
}

static od_lang_t parse_lang(const char *s)
{
    if (s && strcmp(s, "zh") == 0) return OD_LANG_ZH;
    if (s && strcmp(s, "ja") == 0) return OD_LANG_JA;
    return OD_LANG_EN;
}

static int hexval(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

/* Parse hex bytes, spaces allowed. */
static int parse_hex(const char *s, uint8_t *out, size_t cap, size_t *len)
{
    size_t n = 0;
    int hi = -1;
    for (; *s; s++) {
        if (*s == ' ' || *s == ',' || *s == ':') continue;
        int v = hexval(*s);
        if (v < 0) return -1;
        if (hi < 0) {
            hi = v;
        } else {
            if (n >= cap) return -1;
            out[n++] = (uint8_t)((hi << 4) | v);
            hi = -1;
        }
    }
    if (hi >= 0) return -1;
    *len = n;
    return 0;
}

static void print_hex(const uint8_t *b, size_t n)
{
    for (size_t i = 0; i < n; i++) printf("%s%02X", i ? " " : "", b[i]);
}

static const char *bus_name(od_bus_t b)
{
    switch (b) {
        case OD_BUS_CAN11: return "can11";
        case OD_BUS_CAN29: return "can29";
        case OD_BUS_KWP2000: return "kwp2000";
        case OD_BUS_ISO9141: return "iso9141";
        case OD_BUS_J1850_PWM: return "j1850_pwm";
        case OD_BUS_J1850_VPW: return "j1850_vpw";
        default: return "none";
    }
}

static void usage(void)
{
    printf("opendiag_decode_cli (libopendiag vehicle decoding, 郭知秋, Grok Bot)\n"
           "  info    PACK\n"
           "  list    PACK [zh|en|ja]\n"
           "  request PACK SIGNAL\n"
           "  decode  PACK SIGNAL HEXBYTES [zh|en|ja]\n"
           "  dtc     PACK|- CODE [zh|en|ja]\n"
           "  match   VIN [YEAR] PACK...\n"
           "  std     HEXBYTES\n");
}

int main(int argc, char **argv)
{
    if (argc < 2) { usage(); return 1; }
    const char *cmd = argv[1];

    if (strcmp(cmd, "info") == 0 && argc >= 3) {
        if (load_pack(&g_packs[0], argv[2]) != 0) return 1;
        const od_pack_t *p = &g_packs[0];
        printf("id=%s make=%s model=%s status=%s years=%u-%u format=%s\n", p->info.id, p->info.make,
               p->info.model, p->info.status, p->info.year_from, p->info.year_to,
               p->info.is_binary ? "binary" : "text");
        printf("ecus=%u match=%u signals=%u enums=%u dtcs=%u\n", p->ecu_count, p->match_count,
               p->signal_count, p->enum_count, p->dtc_count);
        for (uint8_t i = 0; i < p->ecu_count; i++) {
            const od_pack_ecu_t *e = &p->ecus[i];
            printf("  ecu %-10s bus=%s", e->name, bus_name(e->bus));
            if (e->has_req_id) printf(" req=0x%X", (unsigned)e->req_id);
            if (e->has_resp_id) printf(" resp=0x%X", (unsigned)e->resp_id);
            if (e->has_kwp_target) printf(" kwp_target=0x%02X", e->kwp_target);
            printf("\n");
        }
        for (uint8_t i = 0; i < p->match_count; i++)
            printf("  match vin=%s years=%u-%u\n", p->matches[i].vin, p->matches[i].year_from, p->matches[i].year_to);
        return 0;
    }

    if (strcmp(cmd, "list") == 0 && argc >= 3) {
        od_lang_t lang = parse_lang(argc >= 4 ? argv[3] : "en");
        if (load_pack(&g_packs[0], argv[2]) != 0) return 1;
        const od_pack_t *p = &g_packs[0];
        for (uint8_t i = 0; i < p->signal_count; i++) {
            const od_pack_signal_t *s = &p->signals[i];
            const char *nm = (lang == OD_LANG_ZH) ? s->name_zh : (lang == OD_LANG_JA) ? s->name_ja : s->name_en;
            printf("%-18s svc=0x%02X id=", s->key, s->service);
            print_hex(s->id, s->id_len);
            printf(" off=%u len=%u bits=%u+%u %s%s unit=%s  %s\n", s->offset, s->length, s->bit_start, s->bit_len,
                   s->little_endian ? "LE" : "BE", s->is_signed ? " signed" : "", s->unit, nm);
        }
        return 0;
    }

    if (strcmp(cmd, "request") == 0 && argc >= 4) {
        if (load_pack(&g_packs[0], argv[2]) != 0) return 1;
        int idx = od_pack_find_signal(&g_packs[0], argv[3]);
        if (idx < 0) { fprintf(stderr, "signal not found\n"); return 1; }
        od_request_t rq;
        if (od_pack_build_request(&g_packs[0], idx, &rq) != OD_OK) return 1;
        printf("request: ");
        print_hex(rq.pdu, rq.pdu_len);
        printf("  bus=%s", bus_name(rq.bus));
        if (rq.has_can_id) printf(" can_id=0x%X", (unsigned)rq.can_id);
        if (rq.has_resp_can_id) printf(" resp_can_id=0x%X", (unsigned)rq.resp_can_id);
        if (rq.has_kwp_addr) printf(" kwp=%02X<-%02X", rq.kwp_target, rq.kwp_source);
        printf("\n");
        return 0;
    }

    if (strcmp(cmd, "decode") == 0 && argc >= 5) {
        if (load_pack(&g_packs[0], argv[2]) != 0) return 1;
        int idx = od_pack_find_signal(&g_packs[0], argv[3]);
        if (idx < 0) { fprintf(stderr, "signal not found\n"); return 1; }
        uint8_t resp[512];
        size_t rlen;
        if (parse_hex(argv[4], resp, sizeof(resp), &rlen) != 0) { fprintf(stderr, "bad hex\n"); return 1; }
        od_value_t v;
        uint8_t nrc = 0;
        od_err_t rc = od_pack_decode(&g_packs[0], idx, resp, rlen, parse_lang(argc >= 6 ? argv[5] : "en"), &v, &nrc);
        if (rc != OD_OK) {
            printf("decode error: %s", od_decode_strerror(rc));
            if (rc == OD_ERR_NEGATIVE) printf(" (NRC 0x%02X)", nrc);
            printf("\n");
            return 1;
        }
        printf("%s: raw=%lld value=%g %s", v.name, (long long)v.raw, v.value, v.unit);
        if (v.has_enum) printf("  [%s]", v.enum_known ? v.text : "unknown enum value");
        if (v.out_of_range) printf("  (out of range)");
        printf("\n");
        return 0;
    }

    if (strcmp(cmd, "dtc") == 0 && argc >= 4) {
        const od_pack_t *p = NULL;
        if (strcmp(argv[2], "-") != 0) {
            if (load_pack(&g_packs[0], argv[2]) != 0) return 1;
            p = &g_packs[0];
        }
        const char *txt = "";
        uint8_t src = 0;
        od_err_t rc = od_dtc_lookup(p, argv[3], parse_lang(argc >= 5 ? argv[4] : "en"), &txt, &src);
        if (rc != OD_OK) { printf("%s: %s\n", argv[3], od_decode_strerror(rc)); return 1; }
        printf("%s: %s (%s)\n", argv[3], txt, src == 1 ? "vehicle pack" : "generic SAE J2012");
        return 0;
    }

    if (strcmp(cmd, "match") == 0 && argc >= 4) {
        const char *vin = argv[2];
        int ai = 3;
        uint16_t year = 0;
        if (strlen(argv[3]) == 4 && argv[3][0] == '2') { year = (uint16_t)atoi(argv[3]); ai = 4; }
        size_t n = 0;
        for (; ai < argc && n < 8U; ai++, n++)
            if (load_pack(&g_packs[n], argv[ai]) != 0) return 1;
        const od_pack_t *arr[8];
        for (size_t i = 0; i < n; i++) arr[i] = &g_packs[i];
        for (size_t i = 0; i < n; i++)
            printf("  %-40s score=%d\n", g_packs[i].info.id, od_pack_match_vin(&g_packs[i], vin, year));
        int sel = od_pack_select(arr, n, vin, year);
        if (sel < 0) printf("no pack matches -> use standard OBD-II decoding\n");
        else printf("selected: %s\n", g_packs[sel].info.id);
        return 0;
    }

    if (strcmp(cmd, "std") == 0 && argc >= 3) {
        uint8_t resp[64];
        size_t rlen;
        if (parse_hex(argv[2], resp, sizeof(resp), &rlen) != 0) { fprintf(stderr, "bad hex\n"); return 1; }
        od_value_t v;
        od_err_t rc = od_decode_standard_mode01(resp, rlen, &v);
        if (rc != OD_OK) { printf("decode error: %s\n", od_decode_strerror(rc)); return 1; }
        printf("%s: %g %s\n", v.name, v.value, v.unit);
        return 0;
    }

    usage();
    return 1;
}
