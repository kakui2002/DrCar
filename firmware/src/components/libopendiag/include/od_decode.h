/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Written from scratch by 郭知秋, Grok Bot (vehicle-pack decoding engine);
 *             record/field ideas (svc, pid, byte offset, length, bit offset/length,
 *             linear factor/divisor/offset, enum "hash" tables) inspired by the
 *             customisation format of fr3ts0n/AndrOBD (GPL-3.0). No AndrOBD data copied.
 *
 * od_decode — data-driven, per-vehicle decoding for libopendiag.
 *
 * The firmware only moves raw frames. Manufacturer-specific data (UDS 0x22 DIDs,
 * Mode 21/22 enhanced PIDs, KWP2000 local identifiers) and manufacturer DTC texts
 * are described in vehicle definition packs (.odp text, or compiled .odpb binary).
 * A new model only needs a new pack file; no firmware reflash.
 *
 * Guarantees (same as opendiag.h):
 *  - Pure C99/C11, no ESP-IDF / OS dependency
 *  - No malloc: a pack is parsed into caller-provided od_pack_t storage
 *  - No global mutable state; all functions are reentrant
 *  - Endian-neutral: binary packs are read byte by byte (little-endian on wire)
 *  - Bounded: every read is checked against the buffer length; malformed packs
 *    are rejected with an error and a line number
 */

#ifndef OD_DECODE_H
#define OD_DECODE_H

#include "opendiag.h"

#ifdef __cplusplus
extern "C" {
#endif

#define OD_DECODE_API_VERSION 1U

#define OD_PACK_TEXT_VERSION 1U
#define OD_PACK_BIN_VERSION  1U

/* Fixed capacities of one loaded pack (caller-owned storage) */
#define OD_PACK_MAX_ECUS     8U
#define OD_PACK_MAX_MATCH    8U
#define OD_PACK_MAX_SIGNALS  128U
#define OD_PACK_MAX_ENUMS    128U
#define OD_PACK_MAX_DTCS     128U
#define OD_PACK_MAX_PREFIX   8U
#define OD_PACK_MAX_ID_LEN   3U
#define OD_PACK_EXPR_MAX     64U
#define OD_PACK_KEY_MAX      31U
#define OD_PACK_TEXT_MAX     95U   /* max bytes of one name / unit / DTC text */

/* Extra status codes (extend od_err_t values, no overlap) */
#define OD_ERR_PARSE       ((od_err_t)-20) /* malformed pack */
#define OD_ERR_NO_SPACE    ((od_err_t)-21) /* pack exceeds a capacity */
#define OD_ERR_NOT_FOUND   ((od_err_t)-22) /* signal / DTC / pack not found */
#define OD_ERR_NEGATIVE    ((od_err_t)-23) /* ECU negative response 7F */
#define OD_ERR_EXPR        ((od_err_t)-24) /* expression evaluation failed (e.g. div by 0) */
#define OD_ERR_VERSION     ((od_err_t)-25) /* unsupported pack format version */

typedef enum {
    OD_LANG_ZH = 0,
    OD_LANG_EN = 1,
    OD_LANG_JA = 2,
} od_lang_t;

typedef enum {
    OD_BUS_NONE        = 0,
    OD_BUS_CAN11       = 1, /* ISO 15765, 11-bit IDs */
    OD_BUS_CAN29       = 2, /* ISO 15765, 29-bit IDs */
    OD_BUS_KWP2000     = 3, /* ISO 14230 K-Line */
    OD_BUS_ISO9141     = 4,
    OD_BUS_J1850_PWM   = 5,
    OD_BUS_J1850_VPW   = 6,
} od_bus_t;

typedef struct {
    char     id[OD_PACK_KEY_MAX + 1U];
    char     make[OD_PACK_KEY_MAX + 1U];
    char     model[OD_PACK_TEXT_MAX + 1U];
    char     status[16];     /* "example", "template", "draft", "verified" */
    char     note[OD_PACK_TEXT_MAX + 1U];
    uint16_t year_from;      /* 0 = unspecified */
    uint16_t year_to;        /* 0 = unspecified */
    uint8_t  format_version;
    bool     is_binary;
} od_pack_info_t;

typedef struct {
    char     name[OD_PACK_KEY_MAX + 1U];
    od_bus_t bus;
    bool     has_req_id;
    bool     has_resp_id;
    bool     has_kwp_target;
    bool     extd_id;        /* 29-bit CAN identifiers */
    uint32_t req_id;
    uint32_t resp_id;
    uint8_t  kwp_target;
    uint8_t  kwp_source;     /* tester address, default 0xF1 */
} od_pack_ecu_t;

/* VIN selection rule. vin = prefix pattern over VIN chars 1..n (max 17),
 * '?' matches any single character. year 0 = unspecified. */
typedef struct {
    char     vin[18];
    uint8_t  vin_len;
    uint16_t year_from;
    uint16_t year_to;
} od_pack_match_t;

typedef struct {
    char     key[OD_PACK_KEY_MAX + 1U];
    uint8_t  ecu;            /* index into ecus[] */
    uint8_t  service;        /* request service: 0x01, 0x21, 0x22 ... */
    uint8_t  id_len;         /* identifier bytes following the service (0..3) */
    uint8_t  id[OD_PACK_MAX_ID_LEN];
    uint8_t  prefix_len;     /* expected positive-response prefix */
    uint8_t  prefix[OD_PACK_MAX_PREFIX];
    uint16_t offset;         /* byte offset of the field in the response PDU */
    uint8_t  length;         /* field window in bytes (1..8) */
    uint16_t bit_start;      /* see docs: MSB-first index (big) / LSB-first index (little) */
    uint8_t  bit_len;        /* 1..64 */
    bool     is_signed;
    bool     little_endian;
    double   scale;
    double   bias;
    char     expr[OD_PACK_EXPR_MAX + 1U]; /* "" = use scale/bias */
    char     unit[16];
    bool     has_min;
    bool     has_max;
    double   min;
    double   max;
    char     enum_table[OD_PACK_KEY_MAX + 1U]; /* "" = none */
    char     name_zh[OD_PACK_TEXT_MAX + 1U];
    char     name_en[OD_PACK_TEXT_MAX + 1U];
    char     name_ja[OD_PACK_TEXT_MAX + 1U];
} od_pack_signal_t;

typedef struct {
    char    table[OD_PACK_KEY_MAX + 1U];
    int64_t value;
    char    zh[OD_PACK_TEXT_MAX + 1U];
    char    en[OD_PACK_TEXT_MAX + 1U];
    char    ja[OD_PACK_TEXT_MAX + 1U];
} od_pack_enum_t;

typedef struct {
    char code[9];            /* "P0301", "P1234-87" ... upper case */
    char zh[OD_PACK_TEXT_MAX + 1U];
    char en[OD_PACK_TEXT_MAX + 1U];
    char ja[OD_PACK_TEXT_MAX + 1U];
} od_pack_dtc_t;

/* Caller-provided storage for one loaded pack. Treat as read-only after load.
 * Self-contained: the source buffer may be released after a successful load. */
typedef struct {
    od_pack_info_t   info;
    uint8_t          ecu_count;
    uint8_t          match_count;
    uint8_t          signal_count;
    uint8_t          enum_count;
    uint8_t          dtc_count;
    od_pack_ecu_t    ecus[OD_PACK_MAX_ECUS];
    od_pack_match_t  matches[OD_PACK_MAX_MATCH];
    od_pack_signal_t signals[OD_PACK_MAX_SIGNALS];
    od_pack_enum_t   enums[OD_PACK_MAX_ENUMS];
    od_pack_dtc_t    dtcs[OD_PACK_MAX_DTCS];
} od_pack_t;

typedef struct {
    uint32_t    line;    /* 1-based line (text) or record index (binary); 0 if n/a */
    od_err_t    code;
    const char *msg;     /* static English description */
} od_pack_error_t;

/* Load a text (.odp) or binary (.odpb, detected by magic "ODPB") pack.
 * On failure the pack is left empty and err (optional) describes the problem. */
od_err_t od_pack_load(od_pack_t *pack, const void *buf, size_t len, od_pack_error_t *err);

/* Find a signal by key. Returns index or -1. */
int od_pack_find_signal(const od_pack_t *pack, const char *key);

typedef struct {
    od_bus_t bus;
    bool     has_can_id;
    bool     extd_id;
    uint32_t can_id;          /* request CAN ID */
    uint32_t resp_can_id;     /* expected response CAN ID */
    bool     has_resp_can_id;
    bool     has_kwp_addr;
    uint8_t  kwp_target;
    uint8_t  kwp_source;
    uint8_t  pdu[1U + OD_PACK_MAX_ID_LEN]; /* service + identifier */
    uint8_t  pdu_len;
} od_request_t;

/* Build the diagnostic request PDU (and addressing) for a signal. */
od_err_t od_pack_build_request(const od_pack_t *pack, int signal_idx, od_request_t *out);

typedef enum {
    OD_VAL_NONE = 0,
    OD_VAL_PACK = 1,  /* decoded with a vehicle pack signal */
    OD_VAL_STD  = 2,  /* decoded with standard SAE J1979 Mode 01 table */
} od_value_source_t;

typedef struct {
    od_value_source_t source;
    double      value;        /* physical value */
    int64_t     raw;          /* extracted raw bits, sign-extended when signed */
    bool        is_signed;
    const char *unit;         /* never NULL */
    const char *name;         /* localized name, never NULL */
    const char *text;         /* enum text, "" if none / unknown enum value */
    bool        has_enum;
    bool        enum_known;
    bool        out_of_range; /* value < min or > max (when limits defined) */
    uint8_t     std_pid;      /* for OD_VAL_STD */
} od_value_t;

/* Decode a raw response PDU (reassembled, e.g. after ISO-TP; no CAN PCI bytes)
 * for signal signal_idx. Checks the positive-response prefix; a 7F xx NRC
 * response yields OD_ERR_NEGATIVE and *out_nrc (optional) is set. */
od_err_t od_pack_decode(const od_pack_t *pack, int signal_idx,
                        const uint8_t *resp, size_t resp_len, od_lang_t lang,
                        od_value_t *out, uint8_t *out_nrc);

/* Look up a DTC text. code is case-insensitive, e.g. "P0301" or "P1234-87".
 * Order: pack table (exact code, then the bare code without "-FTB") ->
 * generic SAE J2012 text for a few standardized codes -> OD_ERR_NOT_FOUND.
 * *out_text is set to "" on failure. *out_source (optional): 1 = pack, 2 = generic. */
od_err_t od_dtc_lookup(const od_pack_t *pack, const char *code, od_lang_t lang,
                       const char **out_text, uint8_t *out_source);

/* Format a 3-byte UDS DTC (ISO 14229-1) as "P0301-87" into out[9]. */
od_err_t od_dtc_format_uds(uint8_t hi, uint8_t mid, uint8_t ftb, char out[9]);

/* Score how well a pack matches a VIN (+ optional model year, 0 = unknown).
 * Returns matched prefix length (1..17) on match, 0 if no rule matches,
 * <0 on invalid VIN. The best (longest) matching rule decides. */
int od_pack_match_vin(const od_pack_t *pack, const char *vin, uint16_t year);

/* Select the best pack for a VIN from an array of loaded packs.
 * Returns the index, or -1 when none matches (caller then uses standard OBD).
 * Ties: earlier pack wins. */
int od_pack_select(const od_pack_t *const *packs, size_t count, const char *vin, uint16_t year);

/* Standard SAE J1979 Mode 01 fallback: resp = 41 PID data... */
od_err_t od_decode_standard_mode01(const uint8_t *resp, size_t resp_len, od_value_t *out);

/* Decode with the pack signal if pack != NULL and key exists; otherwise, if the
 * response is a standard Mode 01 reply, decode it with the standard table. */
od_err_t od_decode_auto(const od_pack_t *pack, const char *key,
                        const uint8_t *resp, size_t resp_len, od_lang_t lang,
                        od_value_t *out);

/* Validate a VIN: 17 chars, A-Z/0-9 without I, O, Q. */
bool od_vin_is_valid(const char *vin);

const char *od_decode_strerror(od_err_t err);

/* CRC-32 (IEEE 802.3, as zlib/PNG) used by the binary pack format. */
uint32_t od_crc32(const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* OD_DECODE_H */
