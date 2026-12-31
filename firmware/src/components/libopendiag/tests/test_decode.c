/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Written from scratch by 郭知秋, Grok Bot
 *
 * Unit tests for the vehicle-pack decoding engine (od_decode).
 * All signal definitions used here are EXAMPLE data, not real vendor values.
 */

#include "od_decode.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int g_checks = 0;
#define CHECK(cond) do { g_checks++; if (!(cond)) { fprintf(stderr, "CHECK failed %s:%d: %s\n", __FILE__, __LINE__, #cond); exit(1); } } while (0)
#define NEAR(a, b) (fabs((a) - (b)) < 1e-9)

static od_pack_t g_pack;

static uint8_t *read_file(const char *path, size_t *len)
{
    FILE *f = fopen(path, "rb");
    if (!f) { fprintf(stderr, "cannot open %s\n", path); exit(2); }
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    uint8_t *buf = (uint8_t *)malloc((size_t)n + 1U);
    assert(buf);
    assert(fread(buf, 1, (size_t)n, f) == (size_t)n);
    fclose(f);
    *len = (size_t)n;
    return buf;
}

static od_err_t load_str(od_pack_t *p, const char *s, od_pack_error_t *e)
{
    return od_pack_load(p, s, strlen(s), e);
}

static const char *HDR =
    "[pack]\nformat = 1\nid = t\n"
    "[ecu e]\nbus = can11\nreq_id = 0x7E0\nresp_id = 0x7E8\n";

static void mk(char *dst, size_t cap, const char *body)
{
    snprintf(dst, cap, "%s%s", HDR, body);
}

static void test_load_examples(const char *dir)
{
    char path[512];
    size_t len;
    od_pack_error_t err;
    snprintf(path, sizeof(path), "%s/example_generic_uds.odp", dir);
    uint8_t *b = read_file(path, &len);
    CHECK(od_pack_load(&g_pack, b, len, &err) == OD_OK);
    CHECK(strcmp(g_pack.info.id, "example_generic_uds") == 0);
    CHECK(strcmp(g_pack.info.status, "example") == 0);
    CHECK(g_pack.ecu_count == 2);
    CHECK(g_pack.signal_count == 7);
    CHECK(g_pack.enum_count == 4);
    CHECK(g_pack.dtc_count == 3);
    CHECK(g_pack.match_count == 1);
    CHECK(!g_pack.info.is_binary);
    free(b);

    snprintf(path, sizeof(path), "%s/changan_eado_plus_template.odp", dir);
    b = read_file(path, &len);
    CHECK(od_pack_load(&g_pack, b, len, &err) == OD_OK);
    CHECK(strcmp(g_pack.info.status, "template") == 0);
    CHECK(g_pack.match_count == 0); /* template is never auto-selected */
    CHECK(od_pack_match_vin(&g_pack, "LS5A2ABE0NA000001", 2022) == 0);
    free(b);
}

static void test_binary_roundtrip(const char *dir)
{
    char path[512];
    size_t tl, bl;
    od_pack_error_t err;
    static od_pack_t pt, pb;
    snprintf(path, sizeof(path), "%s/example_generic_uds.odp", dir);
    uint8_t *t = read_file(path, &tl);
    CHECK(od_pack_load(&pt, t, tl, &err) == OD_OK);
    snprintf(path, sizeof(path), "%s/example_generic_uds.odpb", dir);
    uint8_t *b = read_file(path, &bl);
    CHECK(od_pack_load(&pb, b, bl, &err) == OD_OK);
    CHECK(pb.info.is_binary);
    CHECK(pt.signal_count == pb.signal_count && pt.dtc_count == pb.dtc_count && pt.enum_count == pb.enum_count);
    for (uint8_t i = 0; i < pt.signal_count; i++) {
        od_pack_signal_t x = pt.signals[i], y = pb.signals[i];
        /* decimal -> double can differ by 1 ulp between parsers; compare numerically */
        CHECK(NEAR(x.scale, y.scale) && NEAR(x.bias, y.bias) && NEAR(x.min, y.min) && NEAR(x.max, y.max));
        x.scale = y.scale = x.bias = y.bias = x.min = y.min = x.max = y.max = 0.0;
        CHECK(memcmp(&x, &y, sizeof(x)) == 0);
    }
    CHECK(memcmp(pt.dtcs, pb.dtcs, sizeof(od_pack_dtc_t) * pt.dtc_count) == 0);
    CHECK(memcmp(pt.enums, pb.enums, sizeof(od_pack_enum_t) * pt.enum_count) == 0);
    CHECK(memcmp(pt.ecus, pb.ecus, sizeof(od_pack_ecu_t) * pt.ecu_count) == 0);
    CHECK(memcmp(pt.matches, pb.matches, sizeof(od_pack_match_t) * pt.match_count) == 0);

    /* corruption: flip a payload byte -> CRC mismatch */
    b[bl - 1U] ^= 0x01U;
    CHECK(od_pack_load(&pb, b, bl, &err) == OD_ERR_PARSE);
    CHECK(pb.signal_count == 0);
    b[bl - 1U] ^= 0x01U;
    /* truncation at every length must fail cleanly */
    for (size_t n = 1; n < bl; n++) {
        od_err_t rc = od_pack_load(&pb, b, n, &err);
        CHECK(rc != OD_OK);
    }
    /* trailing garbage */
    uint8_t *big = (uint8_t *)malloc(bl + 1U);
    memcpy(big, b, bl);
    big[bl] = 0;
    CHECK(od_pack_load(&pb, big, bl + 1U, &err) != OD_OK);
    free(big);
    free(t);
    free(b);
}

static void test_requests(void)
{
    size_t len;
    (void)len;
    /* g_pack currently template; reload example */
    od_request_t rq;
    /* use pack loaded by caller: reload in main via global */
    int idx = od_pack_find_signal(&g_pack, "ex_oil_temp");
    CHECK(idx >= 0);
    CHECK(od_pack_build_request(&g_pack, idx, &rq) == OD_OK);
    CHECK(rq.pdu_len == 3 && rq.pdu[0] == 0x22 && rq.pdu[1] == 0xF1 && rq.pdu[2] == 0xA0);
    CHECK(rq.has_can_id && rq.can_id == 0x7E0 && rq.has_resp_can_id && rq.resp_can_id == 0x7E8);
    CHECK(rq.bus == OD_BUS_CAN11 && !rq.extd_id);
    idx = od_pack_find_signal(&g_pack, "ex_body_batt");
    CHECK(od_pack_build_request(&g_pack, idx, &rq) == OD_OK);
    CHECK(rq.pdu_len == 2 && rq.pdu[0] == 0x21 && rq.pdu[1] == 0x01);
    CHECK(rq.bus == OD_BUS_KWP2000 && rq.has_kwp_addr && rq.kwp_target == 0x10 && rq.kwp_source == 0xF1);
    CHECK(!rq.has_can_id);
    idx = od_pack_find_signal(&g_pack, "std_coolant");
    CHECK(od_pack_build_request(&g_pack, idx, &rq) == OD_OK);
    CHECK(rq.pdu_len == 2 && rq.pdu[0] == 0x01 && rq.pdu[1] == 0x05);
    CHECK(od_pack_find_signal(&g_pack, "nope") == -1);
    CHECK(od_pack_build_request(&g_pack, 99, &rq) == OD_ERR_INVALID_ARG);
}

static void test_decode_examples(void)
{
    od_value_t v;
    uint8_t nrc = 0;
    int idx;

    /* signed big-endian: 0xFF9C = -100 -> -10.0 C */
    idx = od_pack_find_signal(&g_pack, "ex_oil_temp");
    const uint8_t r1[] = { 0x62, 0xF1, 0xA0, 0xFF, 0x9C };
    CHECK(od_pack_decode(&g_pack, idx, r1, sizeof(r1), OD_LANG_ZH, &v, &nrc) == OD_OK);
    CHECK(v.raw == -100 && NEAR(v.value, -10.0) && v.is_signed);
    CHECK(strcmp(v.unit, "C") == 0);
    CHECK(strcmp(v.name, "示例：机油温度") == 0);
    CHECK(v.source == OD_VAL_PACK && !v.out_of_range);
    CHECK(od_pack_decode(&g_pack, idx, r1, sizeof(r1), OD_LANG_JA, &v, NULL) == OD_OK);
    CHECK(strcmp(v.name, "例：オイル温度") == 0);
    const uint8_t r1b[] = { 0x62, 0xF1, 0xA0, 0x03, 0xE8 }; /* 1000 -> 100.0 */
    CHECK(od_pack_decode(&g_pack, idx, r1b, sizeof(r1b), OD_LANG_EN, &v, NULL) == OD_OK);
    CHECK(NEAR(v.value, 100.0));
    /* out of range: 0x0BB8 = 3000 -> 300 > max 215 */
    const uint8_t r1c[] = { 0x62, 0xF1, 0xA0, 0x0B, 0xB8 };
    CHECK(od_pack_decode(&g_pack, idx, r1c, sizeof(r1c), OD_LANG_EN, &v, NULL) == OD_OK);
    CHECK(v.out_of_range);
    /* wrong DID prefix */
    const uint8_t r1d[] = { 0x62, 0xF1, 0xA1, 0x00, 0x01 };
    CHECK(od_pack_decode(&g_pack, idx, r1d, sizeof(r1d), OD_LANG_EN, &v, NULL) == OD_ERR_PROTOCOL);
    /* short response */
    CHECK(od_pack_decode(&g_pack, idx, r1, 4, OD_LANG_EN, &v, NULL) == OD_ERR_NO_DATA);
    CHECK(od_pack_decode(&g_pack, idx, r1, 0, OD_LANG_EN, &v, NULL) == OD_ERR_PROTOCOL);
    /* negative response */
    const uint8_t neg[] = { 0x7F, 0x22, 0x31 };
    CHECK(od_pack_decode(&g_pack, idx, neg, sizeof(neg), OD_LANG_EN, &v, &nrc) == OD_ERR_NEGATIVE);
    CHECK(nrc == 0x31);

    /* little endian */
    idx = od_pack_find_signal(&g_pack, "ex_le_counter");
    const uint8_t r2[] = { 0x62, 0xF1, 0xA1, 0x34, 0x12 };
    CHECK(od_pack_decode(&g_pack, idx, r2, sizeof(r2), OD_LANG_EN, &v, NULL) == OD_OK);
    CHECK(v.raw == 0x1234 && NEAR(v.value, 0x1234));

    /* 12-bit field at bit 4, expr x*0.5-10. bytes: A5 6B -> bits: window = 0xA56B,
       MSB-first bit 4..15 = 0x56B = 1387 -> 683.5 */
    idx = od_pack_find_signal(&g_pack, "ex_pressure");
    const uint8_t r3[] = { 0x62, 0xF1, 0xA2, 0xA5, 0x6B };
    CHECK(od_pack_decode(&g_pack, idx, r3, sizeof(r3), OD_LANG_EN, &v, NULL) == OD_OK);
    CHECK(v.raw == 0x56B);
    CHECK(NEAR(v.value, 1387 * 0.5 - 10));

    /* enum nibble */
    idx = od_pack_find_signal(&g_pack, "ex_gear");
    const uint8_t r4[] = { 0x62, 0xF1, 0xA3, 0x3F };
    CHECK(od_pack_decode(&g_pack, idx, r4, sizeof(r4), OD_LANG_EN, &v, NULL) == OD_OK);
    CHECK(v.raw == 3 && v.has_enum && v.enum_known && strcmp(v.text, "Drive") == 0);
    CHECK(od_pack_decode(&g_pack, idx, r4, sizeof(r4), OD_LANG_ZH, &v, NULL) == OD_OK);
    CHECK(strcmp(v.text, "前进") == 0);
    const uint8_t r4b[] = { 0x62, 0xF1, 0xA3, 0x70 };
    CHECK(od_pack_decode(&g_pack, idx, r4b, sizeof(r4b), OD_LANG_EN, &v, NULL) == OD_OK);
    CHECK(v.raw == 7 && v.has_enum && !v.enum_known && strcmp(v.text, "") == 0);

    /* KWP local id: 61 01 7B -> 12.3 V */
    idx = od_pack_find_signal(&g_pack, "ex_body_batt");
    const uint8_t r5[] = { 0x61, 0x01, 0x7B };
    CHECK(od_pack_decode(&g_pack, idx, r5, sizeof(r5), OD_LANG_EN, &v, NULL) == OD_OK);
    CHECK(NEAR(v.value, 12.3));

    /* 32-bit big-endian * 0.001 */
    idx = od_pack_find_signal(&g_pack, "ex_mode22");
    const uint8_t r6[] = { 0x62, 0xF1, 0xA4, 0x00, 0x01, 0x86, 0xA0 };
    CHECK(od_pack_decode(&g_pack, idx, r6, sizeof(r6), OD_LANG_EN, &v, NULL) == OD_OK);
    CHECK(v.raw == 100000 && NEAR(v.value, 100.0));

    /* standard PID inside pack: 41 05 7B -> 83 C */
    idx = od_pack_find_signal(&g_pack, "std_coolant");
    const uint8_t r7[] = { 0x41, 0x05, 0x7B };
    CHECK(od_pack_decode(&g_pack, idx, r7, sizeof(r7), OD_LANG_EN, &v, NULL) == OD_OK);
    CHECK(NEAR(v.value, 83.0));
}

static void test_bitfields(void)
{
    static od_pack_t p;
    char buf[2048];
    od_value_t v;
    /* big-endian, Motorola-like: start bit counted MSB first */
    mk(buf, sizeof(buf),
       "[signal a]\nservice = 0x22\nid = 0xF101\noffset = 3\nlength = 3\nbit_start = 4\nbit_len = 12\n"
       "[signal b]\nservice = 0x22\nid = 0xF101\noffset = 3\nlength = 3\nbit_start = 20\nbit_len = 4\n"
       "[signal c]\nservice = 0x22\nid = 0xF101\noffset = 3\nlength = 2\nbit_start = 4\nbit_len = 12\nbyte_order = little\n"
       "[signal d]\nservice = 0x22\nid = 0xF101\noffset = 3\nlength = 2\nbit_start = 0\nbit_len = 12\nbyte_order = little\n"
       "[signal e]\nservice = 0x22\nid = 0xF101\noffset = 3\nlength = 1\nbit_start = 2\nbit_len = 3\n"
       "[signal f]\nservice = 0x22\nid = 0xF101\noffset = 3\nlength = 1\nbit_start = 2\nbit_len = 3\nbyte_order = little\n"
       "[signal g]\nservice = 0x22\nid = 0xF101\noffset = 3\nlength = 8\n"
       "[signal h]\nservice = 0x22\nid = 0xF101\noffset = 3\nlength = 8\nbyte_order = little\n"
       "[signal i]\nservice = 0x22\nid = 0xF101\noffset = 3\nlength = 1\nbit_start = 0\nbit_len = 4\nsigned = yes\n"
       "[signal j]\nservice = 0x22\nid = 0xF101\noffset = 3\nlength = 2\nsigned = yes\nbyte_order = little\n");
    CHECK(load_str(&p, buf, NULL) == OD_OK);
    const uint8_t r[] = { 0x62, 0xF1, 0x01, 0xA5, 0x6B, 0xC7, 0x00, 0x00, 0x00, 0x00, 0x00 };
    #define DEC(k) (od_pack_decode(&p, od_pack_find_signal(&p, k), r, sizeof(r), OD_LANG_EN, &v, NULL))
    CHECK(DEC("a") == OD_OK && v.raw == 0x56B);
    /* bit 20..23: byte2 = C7 = 1100 0111, MSB-first bits 4..7 of byte2 (C7 = 1100 0111) = 0111 = 0x7 */
    CHECK(DEC("b") == OD_OK && v.raw == 0x7);
    /* little-endian index: bit 0 = LSB of byte0. bytes A5 6B: bits 4..15.
       value = (window >> 4) & 0xFFF where window = A5 | 6B<<8 = 0x6BA5 -> 0x6BA */
    CHECK(DEC("c") == OD_OK && v.raw == 0x6BA);
    CHECK(DEC("d") == OD_OK && v.raw == 0xBA5);
    /* byte 0xA5 = 1010 0101. big MSB-first bit 2..4 = 100 = 4 ; little LSB-first bit 2..4 = bits 2,3,4 = 1,0,0 -> 1 */
    CHECK(DEC("e") == OD_OK && v.raw == 4);
    CHECK(DEC("f") == OD_OK && v.raw == 1);
    CHECK(DEC("g") == OD_OK && v.raw == (int64_t)0xA56BC70000000000LL);
    CHECK(DEC("h") == OD_OK);
    /* little 64-bit: A5 6B C7 00.. -> 0xC76BA5 */
    CHECK(v.raw == 0xC76BA5);
    /* signed 4-bit high nibble of A5 = 0xA = -6 */
    CHECK(DEC("i") == OD_OK && v.raw == -6 && NEAR(v.value, -6.0));
    /* signed LE 16-bit A5 6B -> 0x6BA5 positive */
    CHECK(DEC("j") == OD_OK && v.raw == 0x6BA5);
    const uint8_t rn[] = { 0x62, 0xF1, 0x01, 0x00, 0x80 };
    CHECK(od_pack_decode(&p, od_pack_find_signal(&p, "j"), rn, sizeof(rn), OD_LANG_EN, &v, NULL) == OD_OK);
    CHECK(v.raw == -32768);
    #undef DEC
}

static void test_expr(void)
{
    static od_pack_t p;
    char buf[1024];
    od_value_t v;
    mk(buf, sizeof(buf),
       "[signal a]\nservice = 0x01\nid = 0x0C\noffset = 2\nlength = 1\nexpr = (x + 2) * 3 / 2 - -1\n"
       "[signal b]\nservice = 0x01\nid = 0x0C\noffset = 2\nlength = 1\nexpr = 1 / (x - 4)\n"
       "[signal c]\nservice = 0x01\nid = 0x0C\noffset = 2\nlength = 1\nscale = 1/4\nbias = 1.5e1\n");
    CHECK(load_str(&p, buf, NULL) == OD_OK);
    const uint8_t r[] = { 0x41, 0x0C, 0x04 };
    CHECK(od_pack_decode(&p, 0, r, sizeof(r), OD_LANG_EN, &v, NULL) == OD_OK);
    CHECK(NEAR(v.value, (4 + 2) * 3 / 2.0 + 1));
    CHECK(od_pack_decode(&p, 1, r, sizeof(r), OD_LANG_EN, &v, NULL) == OD_ERR_EXPR);
    CHECK(od_pack_decode(&p, 2, r, sizeof(r), OD_LANG_EN, &v, NULL) == OD_OK);
    CHECK(NEAR(v.value, 16.0));
}

static void expect_bad(const char *body, od_err_t want)
{
    static od_pack_t p;
    char buf[2048];
    od_pack_error_t e;
    mk(buf, sizeof(buf), body);
    od_err_t rc = load_str(&p, buf, &e);
    if (rc != want) fprintf(stderr, "malformed case: rc=%d want=%d msg=%s\nbody:\n%s\n", rc, want, e.msg, body);
    CHECK(rc == want);
    CHECK(p.signal_count == 0 && p.ecu_count == 0);
    CHECK(e.msg != NULL);
}

static void test_malformed(void)
{
    static od_pack_t p;
    od_pack_error_t e;
    expect_bad("[signal a]\nservice = 0x22\nid = 0xF101\noffset = 3\n", OD_ERR_PARSE); /* no length */
    expect_bad("[signal a]\nservice = 0x22\noffset = 3\nlength = 9\n", OD_ERR_PARSE);
    expect_bad("[signal a]\nservice = 0x22\noffset = 3\nlength = 0\n", OD_ERR_PARSE);
    expect_bad("[signal a]\nservice = 0x22\noffset = 3\nlength = 1\nbit_len = 9\n", OD_ERR_PARSE);
    expect_bad("[signal a]\nservice = 0x22\noffset = 3\nlength = 1\nbit_start = 6\nbit_len = 4\n", OD_ERR_PARSE);
    expect_bad("[signal a]\nservice = 0x22\noffset = 3\nlength = 1\nbit_len = 0\n", OD_ERR_PARSE);
    expect_bad("[signal a]\nservice = 0x22\noffset = 3\nlength = 1\nbit_len = 65\n", OD_ERR_PARSE);
    expect_bad("[signal a]\nservice = 0x22\noffset = 3\nlength = 1\nfoo = 1\n", OD_ERR_PARSE);
    expect_bad("[signal a]\nservice = 0x22\noffset = 3\nlength = 1\nbyte_order = middle\n", OD_ERR_PARSE);
    expect_bad("[signal a]\nservice = 0x22\noffset = 3\nlength = 1\nexpr = x *\n", OD_ERR_PARSE);
    expect_bad("[signal a]\nservice = 0x22\noffset = 3\nlength = 1\nexpr = x * 2\nscale = 2\n", OD_ERR_PARSE);
    expect_bad("[signal a]\nservice = 0x22\noffset = 3\nlength = 1\nexpr = system(x)\n", OD_ERR_PARSE);
    expect_bad("[signal a]\nservice = 0x22\noffset = 3\nlength = 1\necu = ghost\n", OD_ERR_PARSE);
    expect_bad("[signal a]\nservice = 0x22\noffset = 3\nlength = 1\nenum = missing\n", OD_ERR_PARSE);
    expect_bad("[signal a]\nservice = 0x22\noffset = 3\nlength = 1\n[signal a]\nservice = 1\noffset = 0\nlength = 1\n", OD_ERR_PARSE);
    expect_bad("[signal a]\nservice = 0x22\noffset = 3\nlength = 1\nmin = 5\nmax = 1\n", OD_ERR_PARSE);
    expect_bad("[signal a]\nservice = 0x22\noffset = 3\nlength = 1\nid = 0xF1A\n", OD_ERR_PARSE);
    expect_bad("[signal a]\nservice = 0x22\noffset = 3\nlength = 1\nid = 0x1FF\nid_len = 1\n", OD_ERR_PARSE);
    expect_bad("[signal a]\nservice = 0x22\noffset = 3\nlength = 1\nscale = abc\n", OD_ERR_PARSE);
    expect_bad("[signal a]\noffset = 3\nlength = 1\n", OD_ERR_PARSE);
    expect_bad("[signal a]\nservice = 0x22\noffset = 3\nlength = 1\nsigned = yes\nbit_len = 1\n", OD_ERR_PARSE);
    expect_bad("[match]\nvin = IOQ\n", OD_ERR_PARSE);
    expect_bad("[match]\nvin = ZZZZZZZZZZZZZZZZZZ\n", OD_ERR_PARSE);
    expect_bad("[match]\nyear_from = 2000\n", OD_ERR_PARSE);
    expect_bad("[dtc]\nX1234 = a | b | c\n", OD_ERR_PARSE);
    expect_bad("[dtc]\nP123 = a\n", OD_ERR_PARSE);
    expect_bad("[dtc]\nP1234 = a\nP1234 = b\n", OD_ERR_PARSE);
    expect_bad("[weird]\n", OD_ERR_PARSE);
    expect_bad("[signal a]\nservice = 0x22\noffset = 3\nlength = 1\nno equals here\n", OD_ERR_PARSE);
    expect_bad("[ecu f]\nbus = can11\nreq_id = 0x800\n", OD_ERR_PARSE);
    expect_bad("[ecu e]\n", OD_ERR_PARSE); /* duplicate ecu name */
    expect_bad("[pack]\n", OD_ERR_PARSE);

    /* version */
    CHECK(load_str(&p, "[pack]\nformat = 2\n", &e) == OD_ERR_VERSION);
    CHECK(load_str(&p, "[pack]\nid = x\n", &e) == OD_ERR_PARSE);
    CHECK(load_str(&p, "[ecu e]\n", &e) == OD_ERR_PARSE);
    CHECK(load_str(&p, "", &e) == OD_ERR_INVALID_ARG);
    CHECK(od_pack_load(&p, NULL, 0, &e) == OD_ERR_INVALID_ARG);
    CHECK(od_pack_load(NULL, "x", 1, &e) == OD_ERR_INVALID_ARG);
    /* binary garbage with magic */
    const uint8_t junk[] = { 'O', 'D', 'P', 'B', 1, 0 };
    CHECK(od_pack_load(&p, junk, sizeof(junk), &e) == OD_ERR_PARSE);

    /* line number reported */
    CHECK(load_str(&p, "[pack]\nformat = 1\n[ecu e]\nbogus = 1\n", &e) == OD_ERR_PARSE);
    CHECK(e.line == 4);

    /* capacity: too many signals */
    {
        static char big[32768];
        size_t n = (size_t)snprintf(big, sizeof(big), "%s", HDR);
        for (int i = 0; i < (int)OD_PACK_MAX_SIGNALS + 1; i++)
            n += (size_t)snprintf(big + n, sizeof(big) - n, "[signal s%d]\nservice = 0x22\noffset = 3\nlength = 1\n", i);
        CHECK(load_str(&p, big, &e) == OD_ERR_NO_SPACE);
    }
    /* comments, CRLF, BOM accepted */
    CHECK(od_pack_load(&p, "\xEF\xBB\xBF# c\r\n[pack]\r\nformat = 1\r\n; x\r\n", 31, &e) == OD_OK ||
          od_pack_load(&p, "\xEF\xBB\xBF# c\r\n[pack]\r\nformat = 1\r\n; x\r\n", strlen("\xEF\xBB\xBF# c\r\n[pack]\r\nformat = 1\r\n; x\r\n"), &e) == OD_OK);
}

static void test_dtc(void)
{
    const char *txt = NULL;
    uint8_t src = 0;
    CHECK(od_dtc_lookup(&g_pack, "P1A00", OD_LANG_EN, &txt, &src) == OD_OK && src == 1);
    CHECK(strcmp(txt, "EXAMPLE: manufacturer fault A") == 0);
    CHECK(od_dtc_lookup(&g_pack, "p1a00", OD_LANG_ZH, &txt, &src) == OD_OK);
    CHECK(strcmp(txt, "示例：厂商故障码 A") == 0);
    CHECK(od_dtc_lookup(&g_pack, "P1A01-1C", OD_LANG_JA, &txt, &src) == OD_OK && src == 1);
    CHECK(strcmp(txt, "例：メーカー故障B（電圧範囲外）") == 0);
    /* FTB not in table -> falls back to bare code if present; P1A01 not present -> not found */
    CHECK(od_dtc_lookup(&g_pack, "P1A01-2D", OD_LANG_EN, &txt, &src) == OD_ERR_NOT_FOUND);
    CHECK(strcmp(txt, "") == 0);
    /* generic J2012 */
    CHECK(od_dtc_lookup(&g_pack, "P0301", OD_LANG_EN, &txt, &src) == OD_OK && src == 2);
    CHECK(strcmp(txt, "Cylinder 1 Misfire Detected") == 0);
    CHECK(od_dtc_lookup(NULL, "P0300", OD_LANG_ZH, &txt, &src) == OD_OK && src == 2);
    CHECK(strcmp(txt, "检测到随机/多缸失火") == 0);
    CHECK(od_dtc_lookup(NULL, "P1234", OD_LANG_EN, &txt, &src) == OD_ERR_NOT_FOUND);
    CHECK(od_dtc_lookup(NULL, "garbage", OD_LANG_EN, &txt, &src) == OD_ERR_INVALID_ARG);
    CHECK(od_dtc_lookup(NULL, NULL, OD_LANG_EN, &txt, &src) == OD_ERR_INVALID_ARG);
    char code[9];
    CHECK(od_dtc_format_uds(0x03, 0x01, 0x87, code) == OD_OK && strcmp(code, "P0301-87") == 0);
    CHECK(od_dtc_format_uds(0xC1, 0x00, 0x00, code) == OD_OK && strcmp(code, "U0100-00") == 0);
}

static void test_vin(void)
{
    static od_pack_t a, b, c;
    const od_pack_t *arr[3];
    CHECK(load_str(&a, "[pack]\nformat = 1\n[match]\nvin = ZZZ\n", NULL) == OD_OK);
    CHECK(load_str(&b, "[pack]\nformat = 1\n[match]\nvin = ZZZA2\nyear_from = 2020\nyear_to = 2024\n", NULL) == OD_OK);
    CHECK(load_str(&c, "[pack]\nformat = 1\n[match]\nvin = ?Z?\n", NULL) == OD_OK);
    arr[0] = &a; arr[1] = &b; arr[2] = &c;
    CHECK(od_vin_is_valid("ZZZA2ABE0NA000001"));
    CHECK(!od_vin_is_valid("ZZZA2ABE0NA00000"));
    CHECK(!od_vin_is_valid("ZZZA2ABE0NA00000I"));
    CHECK(od_pack_match_vin(&a, "ZZZA2ABE0NA000001", 0) == 3);
    CHECK(od_pack_match_vin(&a, "ZZYA2ABE0NA000001", 0) == 0);
    CHECK(od_pack_match_vin(&a, "short", 0) < 0);
    CHECK(od_pack_match_vin(&b, "ZZZA2ABE0NA000001", 2022) == 5);
    CHECK(od_pack_match_vin(&b, "ZZZA2ABE0NA000001", 2025) == 0);
    CHECK(od_pack_match_vin(&b, "zzza2abe0na000001", 2022) == 5);
    CHECK(od_pack_select(arr, 3, "ZZZA2ABE0NA000001", 2022) == 1);
    CHECK(od_pack_select(arr, 3, "ZZZA2ABE0NA000001", 2025) == 0);
    CHECK(od_pack_select(arr, 3, "XZXA2ABE0NA000001", 2022) == 2);
    CHECK(od_pack_select(arr, 3, "YYYY2ABE0NA000001", 2022) == -1);
    CHECK(od_pack_select(arr, 3, "bad", 0) == -1);
    CHECK(od_pack_select(NULL, 0, "ZZZA2ABE0NA000001", 0) == -1);
}

static void test_fallback(void)
{
    od_value_t v;
    const uint8_t rpm[] = { 0x41, 0x0C, 0x0B, 0xB8 };
    CHECK(od_decode_standard_mode01(rpm, sizeof(rpm), &v) == OD_OK);
    CHECK(v.source == OD_VAL_STD && NEAR(v.value, 750.0) && strcmp(v.unit, "rpm") == 0);
    /* no pack -> standard */
    CHECK(od_decode_auto(NULL, NULL, rpm, sizeof(rpm), OD_LANG_EN, &v) == OD_OK && v.source == OD_VAL_STD);
    /* pack without the key -> standard */
    CHECK(od_decode_auto(&g_pack, "unknown_key", rpm, sizeof(rpm), OD_LANG_EN, &v) == OD_OK && v.source == OD_VAL_STD);
    /* pack with key -> pack */
    const uint8_t ct[] = { 0x41, 0x05, 0x7B };
    CHECK(od_decode_auto(&g_pack, "std_coolant", ct, sizeof(ct), OD_LANG_EN, &v) == OD_OK && v.source == OD_VAL_PACK);
    CHECK(NEAR(v.value, 83.0));
    const uint8_t bad[] = { 0x62, 0x0C };
    CHECK(od_decode_standard_mode01(bad, sizeof(bad), &v) == OD_ERR_PROTOCOL);
    const uint8_t unk[] = { 0x41, 0x02, 0x00 };
    CHECK(od_decode_standard_mode01(unk, sizeof(unk), &v) == OD_ERR_NOT_FOUND);
    CHECK(od_decode_standard_mode01(rpm, 3, &v) == OD_ERR_NO_DATA);
}

static void test_crc(void)
{
    CHECK(od_crc32((const uint8_t *)"123456789", 9) == 0xCBF43926U);
    CHECK(od_crc32((const uint8_t *)"", 0) == 0U);
}

int main(int argc, char **argv)
{
    const char *dir = (argc > 1) ? argv[1] : "packs";
    char path[512];
    size_t len;
    test_crc();
    test_load_examples(dir);
    test_binary_roundtrip(dir);
    /* reload example into g_pack */
    snprintf(path, sizeof(path), "%s/example_generic_uds.odp", dir);
    uint8_t *b = read_file(path, &len);
    CHECK(od_pack_load(&g_pack, b, len, NULL) == OD_OK);
    free(b);
    test_requests();
    test_decode_examples();
    test_bitfields();
    test_expr();
    test_malformed();
    test_dtc();
    test_vin();
    test_fallback();
    printf("ALL od_decode UNIT TESTS PASSED (%d checks)\n", g_checks);
    return 0;
}
