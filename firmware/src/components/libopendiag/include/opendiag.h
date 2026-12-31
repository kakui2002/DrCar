/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Written from scratch by 郭知秋, Grok Bot (stable C ABI header)
 *
 * libopendiag — Portable C99/C11 Diagnostic Protocol Core
 *
 * Design guarantees:
 *  - Pure C (C99/C11), zero ESP-IDF / OS / Arduino dependencies
 *  - Zero dynamic memory allocation (all state is caller-owned)
 *  - Zero global mutable state (reentrant & thread-safe)
 *  - Endianness-independent (explicit byte serialization)
 *  - Stable C ABI with extern "C" guards for C/C++/Swift/JNI/FFI bindings
 */

#ifndef OPENDIAG_H
#define OPENDIAG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* --- Library Version --- */
#define OPENDIAG_API_VERSION_MAJOR  0U
#define OPENDIAG_API_VERSION_MINOR  5U
#define OPENDIAG_API_VERSION_PATCH  0U

uint32_t od_api_version(void);

/* --- Common Status Codes --- */
typedef enum {
    OD_OK                =  0,
    OD_ERR_INVALID_ARG   = -1,
    OD_ERR_NO_HW         = -2,
    OD_ERR_TIMEOUT       = -3,
    OD_ERR_BUS           = -4,
    OD_ERR_CRC           = -5,
    OD_ERR_OVERFLOW      = -6,
    OD_ERR_PROTOCOL      = -7,
    OD_ERR_NO_DATA       = -8,
    OD_ERR_UNAUTHORIZED  = -9,
    OD_ERR_IN_PROGRESS   = -10,
} od_err_t;

/* --- Supported OBD-II / JOBD Protocols (aligned with ELM327 ATSPx numbering) --- */
typedef enum {
    OD_PROTO_AUTO               = 0,
    OD_PROTO_J1850_PWM          = 1,
    OD_PROTO_J1850_VPW          = 2,
    OD_PROTO_ISO9141_2          = 3,
    OD_PROTO_KWP2000_SLOW       = 4,
    OD_PROTO_KWP2000_FAST       = 5,
    OD_PROTO_ISO15765_11B_500K  = 6,
    OD_PROTO_ISO15765_29B_500K  = 7,
    OD_PROTO_ISO15765_11B_250K  = 8,
    OD_PROTO_ISO15765_29B_250K  = 9,
} od_protocol_t;

const char *od_protocol_name(od_protocol_t proto);

/* =========================================================================
 * 1. ISO 15765-2 / 15765-4 (ISO-TP) Pure State Machine
 * ========================================================================= */
#define OD_ISOTP_MAX_PDU        4095U
#define OD_ISOTP_DEFAULT_N_AS   1000U
#define OD_ISOTP_DEFAULT_N_BS   1000U
#define OD_ISOTP_DEFAULT_N_CR   1000U

typedef struct {
    uint32_t id;
    bool     extd;
    uint8_t  dlc;
    uint8_t  data[8];
} od_can_frame_t;

typedef struct {
    uint32_t tx_id;
    uint32_t rx_id;
    uint32_t rx_mask;       /* 0 = exact rx_id match; e.g. 0x7F8 matches 0x7E8..0x7EF */
    bool     extd;
    bool     use_padding;
    uint8_t  pad_byte;      /* Typically 0xCC or 0x55 */
    uint8_t  fc_block_size; /* Receiver FC BS (0 = unlimited) */
    uint8_t  fc_stmin;      /* Receiver FC STmin (ms) */
    uint32_t n_as_ms;
    uint32_t n_bs_ms;
    uint32_t n_cr_ms;
} od_isotp_cfg_t;

typedef enum {
    OD_ISOTP_IDLE = 0,
    OD_ISOTP_TX_WAIT_FC,
    OD_ISOTP_TX_SENDING_CF,
    OD_ISOTP_TX_DONE,
    OD_ISOTP_RX_RECEIVING_CF,
    OD_ISOTP_RX_DONE,
    OD_ISOTP_ERROR,
} od_isotp_state_t;

/* Caller-owned state machine context (no malloc, no globals, thread-safe per instance) */
typedef struct {
    od_isotp_cfg_t   cfg;
    od_isotp_state_t state;
    od_err_t         last_err;

    /* TX state */
    const uint8_t   *tx_buf;
    size_t           tx_len;
    size_t           tx_offset;
    uint8_t          tx_sn;
    uint8_t          tx_bs;
    uint8_t          tx_block_cnt;
    uint32_t         tx_stmin_ms;
    uint32_t         tx_next_due_ms;
    uint32_t         tx_deadline_ms;
    uint8_t          tx_wait_cnt;

    /* RX state */
    uint8_t         *rx_buf;
    size_t           rx_cap;
    size_t           rx_expected;
    size_t           rx_received;
    uint32_t         rx_locked_id;
    uint8_t          rx_next_sn;
    uint8_t          rx_block_cnt;
    uint32_t         rx_deadline_ms;
} od_isotp_ctx_t;

void     od_isotp_cfg_default(od_isotp_cfg_t *cfg, uint32_t tx_id, uint32_t rx_id, bool extd);
void     od_isotp_init(od_isotp_ctx_t *ctx, const od_isotp_cfg_t *cfg);

/* Start TX of a PDU; outputs the first CAN frame (SF or FF) immediately */
od_err_t od_isotp_begin_tx(od_isotp_ctx_t *ctx, const uint8_t *pdu, size_t len, uint32_t now_ms,
                           od_can_frame_t *out_first_frame);

/* Start RX into caller-supplied buffer */
od_err_t od_isotp_begin_rx(od_isotp_ctx_t *ctx, uint8_t *rx_buf, size_t rx_cap,
                           uint32_t now_ms, uint32_t first_frame_timeout_ms);

/* Feed an incoming CAN frame into the state machine (handles FC for TX, SF/FF/CF for RX).
 * If out_has_tx_frame is set to true, caller must transmit *out_tx_frame (e.g. Flow Control). */
od_err_t od_isotp_feed_rx(od_isotp_ctx_t *ctx, const od_can_frame_t *frame, uint32_t now_ms,
                          bool *out_has_tx_frame, od_can_frame_t *out_tx_frame);

/* Poll TX/timeouts at timestamp now_ms. If out_has_tx_frame is true, caller transmits *out_tx_frame. */
od_err_t od_isotp_poll(od_isotp_ctx_t *ctx, uint32_t now_ms,
                       bool *out_has_tx_frame, od_can_frame_t *out_tx_frame);

/* =========================================================================
 * 2. OBD-II Mode 01-0A Request/Response, PID Conversion Table & DTC Decoder
 * ========================================================================= */
typedef struct {
    char     code[6]; /* "P0300\0" */
    uint16_t raw;
} od_dtc_t;

typedef struct {
    uint8_t     pid;
    uint8_t     data_bytes;
    const char *name;
    const char *unit;
    float       scale;
    float       offset;
    bool        is_signed;
} od_pid_info_t;

void   od_dtc_decode(uint8_t b0, uint8_t b1, od_dtc_t *out);
size_t od_dtc_parse_response(const uint8_t *resp, size_t resp_len, bool has_count_byte,
                             od_dtc_t *out_dtcs, size_t max_dtcs);

const od_pid_info_t *od_pid_lookup(uint8_t pid);
od_err_t od_pid_convert(uint8_t pid, const uint8_t *data, size_t data_len, float *out_value);

od_err_t od_obd_parse_pid_bitmap(const uint8_t *resp, size_t resp_len, uint8_t base_pid, uint32_t *out_bitmap);
od_err_t od_obd_parse_vin(const uint8_t *resp, size_t resp_len, char out_vin[18]);

/* Mode 02 (Freeze Frame) */
size_t   od_obd_encode_mode02(uint8_t pid, uint8_t frame_num, uint8_t out_req[3]);
od_err_t od_obd_decode_mode02_dtc(const uint8_t *resp, size_t resp_len,
                                  uint8_t *out_frame, od_dtc_t *out_dtc);
od_err_t od_obd_decode_mode02_pid(uint8_t expected_pid, const uint8_t *resp, size_t resp_len,
                                  uint8_t *out_frame, float *out_value);

/* Mode 06 (On-Board Monitor Test Results, SAE J1979 CAN TID/MID + UASID) */
typedef struct {
    uint8_t     uasid;
    bool        is_signed;
    float       scale;
    float       offset;
    const char *unit;
} od_obd_uasid_info_t;

typedef struct {
    uint8_t     mid;
    uint8_t     tid;
    uint8_t     uasid;
    uint16_t    raw_val;
    uint16_t    raw_min;
    uint16_t    raw_max;
    float       value;
    float       min_val;
    float       max_val;
    const char *unit;
    bool        passed;
    bool        valid_uasid;
} od_obd_mode06_record_t;

const od_obd_uasid_info_t *od_obd_uasid_lookup(uint8_t uasid);
od_err_t od_obd_parse_mode06_supported_mids(const uint8_t *resp, size_t resp_len,
                                            uint8_t base_mid, uint32_t *out_bitmap);
od_err_t od_obd_parse_mode06(const uint8_t *resp, size_t resp_len,
                             od_obd_mode06_record_t *out_recs, size_t max_recs, size_t *out_count);

/* =========================================================================
 * 3. UDS (ISO 14229) 0x22 / 0x19 / 0x14 Encode & Decode
 * ========================================================================= */
size_t   od_uds_encode_read_did(uint16_t did, uint8_t out_req[3]);
od_err_t od_uds_decode_read_did(uint16_t expected_did, const uint8_t *resp, size_t resp_len,
                                const uint8_t **out_data, size_t *out_len, uint8_t *out_nrc);

size_t   od_uds_encode_read_dtc(uint8_t subfunc, uint8_t status_mask, uint8_t out_req[3]);
od_err_t od_uds_decode_read_dtc(uint8_t expected_subfunc, const uint8_t *resp, size_t resp_len,
                                const uint8_t **out_data, size_t *out_len, uint8_t *out_nrc);

size_t   od_uds_encode_clear_dtc(uint32_t group_of_dtc, uint8_t out_req[4]);
od_err_t od_uds_decode_clear_dtc(const uint8_t *resp, size_t resp_len, uint8_t *out_nrc);

/* UDS 0x10 DiagnosticSessionControl */
#define OD_UDS_SESSION_DEFAULT      0x01U
#define OD_UDS_SESSION_PROGRAMMING  0x02U
#define OD_UDS_SESSION_EXTENDED     0x03U

size_t   od_uds_encode_session_ctrl(uint8_t session, uint8_t out_req[2]);
od_err_t od_uds_decode_session_ctrl(uint8_t expected_session, const uint8_t *resp, size_t resp_len,
                                    uint16_t *out_p2_ms, uint16_t *out_p2star_ms, uint8_t *out_nrc);

/* UDS 0x3E TesterPresent */
size_t   od_uds_encode_tester_present(bool suppress_pos_resp, uint8_t out_req[2]);
od_err_t od_uds_decode_tester_present(const uint8_t *resp, size_t resp_len, uint8_t *out_nrc);

/* UDS 0x27 SecurityAccess (seed/key framework with pluggable key algorithm) */
typedef od_err_t (*od_uds_key_algo_fn)(uint8_t level, const uint8_t *seed, size_t seed_len,
                                       uint8_t *out_key, size_t max_key, size_t *out_key_len,
                                       void *user_ctx);

/* EXAMPLE STUB ONLY — NOT a real OEM algorithm. XORs each seed byte with (0x5A ^ level). */
od_err_t od_uds_key_algo_example_xor(uint8_t level, const uint8_t *seed, size_t seed_len,
                                     uint8_t *out_key, size_t max_key, size_t *out_key_len,
                                     void *user_ctx);

size_t   od_uds_encode_sec_req_seed(uint8_t level, const uint8_t *data_rec, size_t data_len,
                                    uint8_t *out_req, size_t max_out);
od_err_t od_uds_decode_sec_seed(uint8_t expected_level, const uint8_t *resp, size_t resp_len,
                                const uint8_t **out_seed, size_t *out_seed_len, uint8_t *out_nrc);
size_t   od_uds_encode_sec_send_key(uint8_t level, const uint8_t *key, size_t key_len,
                                    uint8_t *out_req, size_t max_out);
od_err_t od_uds_decode_sec_key_resp(uint8_t expected_level, const uint8_t *resp, size_t resp_len,
                                    uint8_t *out_nrc);

/* UDS 0x11 ECUReset */
#define OD_UDS_RESET_HARD           0x01U
#define OD_UDS_RESET_KEY_OFF_ON     0x02U
#define OD_UDS_RESET_SOFT           0x03U

size_t   od_uds_encode_ecu_reset(uint8_t reset_type, uint8_t out_req[2]);
od_err_t od_uds_decode_ecu_reset(uint8_t expected_type, const uint8_t *resp, size_t resp_len,
                                 uint8_t *out_nrc);

/* Returns true for write / actuation / download SIDs (0x11,0x14,0x2E,0x2F,0x31,0x34..0x37) */
bool     od_uds_is_write_or_actuation_sid(uint8_t sid);

/* =========================================================================
 * 4. ISO 9141-2 & ISO 14230-4 (KWP2000) Framing, Checksum & 5-Baud Bits
 * ========================================================================= */
#define OD_KLINE_P1_MAX_MS  20U
#define OD_KLINE_P2_MAX_MS  50U
#define OD_KLINE_P3_MIN_MS  55U
#define OD_KLINE_P4_MIN_MS  5U

uint8_t  od_kwp_checksum(const uint8_t *data, size_t len);
od_err_t od_iso9141_build_frame(const uint8_t *payload, size_t payload_len,
                                uint8_t *out_frame, size_t max_out, size_t *out_len);
od_err_t od_iso9141_parse_frame(const uint8_t *frame, size_t frame_len,
                                uint8_t *out_payload, size_t max_out, size_t *out_len);
od_err_t od_kwp_build_frame(uint8_t tgt, uint8_t src, const uint8_t *payload, size_t payload_len,
                            uint8_t *out_frame, size_t max_out, size_t *out_len);
od_err_t od_kwp_parse_frame(const uint8_t *frame, size_t frame_len,
                            uint8_t *out_payload, size_t max_out, size_t *out_len);

/* Generate 10-bit 5-baud sequence (Start + 7 data LSB + Even Parity + Stop)
 * Ported from muki01/OBD2_K-line_Reader (GPL-3.0). */
void     od_kline_5baud_bits(uint8_t address, uint8_t out_bits[10]);

/* Distinguish ISO 9141-2 vs ISO 14230-4 Slow from KW1/KW2 key bytes */
od_protocol_t od_kline_classify_keywords(uint8_t kw1, uint8_t kw2);

/* =========================================================================
 * 5. SAE J1850 PWM / VPW CRC-8 & Framing
 * ========================================================================= */
uint8_t  od_j1850_crc8(const uint8_t *data, size_t len);
bool     od_j1850_crc8_check(const uint8_t *data, size_t len);
od_err_t od_j1850_build_frame(bool is_pwm, const uint8_t *payload, size_t payload_len,
                              uint8_t *out_frame, size_t max_out, size_t *out_len, bool append_crc);
od_err_t od_j1850_parse_frame(const uint8_t *frame, size_t frame_len, bool has_crc,
                              uint8_t *out_payload, size_t max_out, size_t *out_len);

/* SAE J1850 VPW (10.4 kbps) pulse-level RX decoder & TX encoder (portable, no RMT dep) */
typedef struct {
    uint8_t  level;       /* 0 or 1 */
    uint16_t duration_us; /* pulse width in microseconds; 0 = idle/EOF timeout */
} od_pulse_t;

typedef struct {
    uint8_t data[12];
    size_t  len;
    uint8_t ifr[12];
    size_t  ifr_len;
    bool    has_ifr;
    bool    crc_ok;
} od_j1850_vpw_rx_t;

od_err_t od_j1850_vpw_decode_pulses(const od_pulse_t *pulses, size_t count,
                                    bool active_high, bool verify_crc,
                                    od_j1850_vpw_rx_t *out);
od_err_t od_j1850_vpw_encode_pulses(const uint8_t *frame, size_t frame_len,
                                    bool append_crc, bool active_high,
                                    od_pulse_t *out_pulses, size_t max_pulses,
                                    size_t *out_count);

/* =========================================================================
 * 6. BLE Custom High-Speed Binary Frame Codec (Length + Type + Seq + Payload + CRC16)
 * ========================================================================= */
#define OD_BLE_FRAME_HEADER_SIZE   4U
#define OD_BLE_FRAME_CRC_SIZE      2U
#define OD_BLE_FRAME_OVERHEAD      6U
#define OD_BLE_FRAME_MAX_PAYLOAD   236U
#define OD_BLE_FRAME_MAX_WIRE      (OD_BLE_FRAME_OVERHEAD + OD_BLE_FRAME_MAX_PAYLOAD)

typedef enum {
    OD_HS_CMD_PING               = 0x01,
    OD_HS_CMD_SET_PROTOCOL       = 0x02,
    OD_HS_CMD_OBD_REQ            = 0x03,
    OD_HS_CMD_UDS_SET_ADDR       = 0x04,
    OD_HS_CMD_UDS_REQ            = 0x05,
    OD_HS_CMD_CLEAR_DTC_AUTH     = 0x06,
    OD_HS_CMD_AUTH_GET_CHALLENGE = 0x07,
    OD_HS_CMD_FEATURE_UNLOCK     = 0x08,
    OD_HS_CMD_STREAM_CONFIG      = 0x09,
    OD_HS_CMD_HW_PROBE           = 0x0A,
    OD_HS_CMD_CAN_BUS            = 0x0B,
    OD_HS_CMD_SNIFFER            = 0x0C,
    OD_HS_CMD_PACK_MGR           = 0x0D,
    OD_HS_CMD_OBD_EXT            = 0x0E,
    OD_HS_CMD_UDS_CTRL           = 0x0F,
    OD_HS_CMD_SLEEP_CFG          = 0x10,
    OD_HS_CMD_WRITE_AUTH         = 0x11,
    OD_HS_EVT_STREAM_DATA        = 0xF0,
    OD_HS_EVT_SNIFF_FRAME        = 0xF1,
} od_hs_type_t;

/* =========================================================================
 * 8. Raw CAN Sniffer Wire Formats (SLCAN/Lawicel, SavvyCAN GVRET, candump)
 * ========================================================================= */
#define OD_SNIFF_MAX_DATA 64U

/* v0.7 adds CAN FD support. Classic frames keep dlc 0..8 and use data[0..7];
 * for FD frames dlc is the DLC code (0..15), len the byte count, and data holds up to 64 bytes.
 * len == 0 with dlc > 0 is treated as "length derived from dlc" (v0.6 callers). */
typedef struct {
    uint64_t ts_us;
    uint32_t id;
    uint8_t  bus;
    bool     extd;
    bool     rtr;
    uint8_t  dlc;
    uint8_t  data[OD_SNIFF_MAX_DATA];
    uint8_t  len;
    bool     fd;
    bool     brs;
    bool     esi;
} od_sniff_frame_t;

uint8_t od_can_dlc_to_len(uint8_t dlc, bool fd);
uint8_t od_can_len_to_dlc(uint8_t len);
/* Payload byte count of a sniff frame (handles len == 0 legacy initialisation). */
uint8_t od_sniff_frame_len(const od_sniff_frame_t *frame);

/* v0.7 BLE/USB binary sniff record (event 0xF1), backward compatible:
 *   classic: [ts u32][id u32][flags][data 8]                       = 17 bytes (unchanged)
 *   FD     : [ts u32][id u32][flags][len][fdflags][data len]       = 11 + len bytes
 *   flags  : dlc bits 0-3, bus bit 4, FD bit 5 (0x20), RTR bit 6, EXT bit 7
 *   fdflags: bit 0 BRS, bit 1 ESI */
#define OD_SNIFF_FLAG_FD            0x20U
#define OD_SNIFF_FDFLAG_BRS         0x01U
#define OD_SNIFF_FDFLAG_ESI         0x02U
size_t od_sniff_record_encode(const od_sniff_frame_t *frame, uint8_t *out, size_t max_out);

/* SLCAN / Lawicel ASCII format (t/T/r/R + optional 16-bit ms timestamp) */
size_t   od_slcan_format_frame(const od_sniff_frame_t *frame, bool with_timestamp,
                               char *out_buf, size_t max_out);
od_err_t od_slcan_parse_frame(const char *line, od_sniff_frame_t *out_frame);

/* SavvyCAN GVRET binary frame encoding (0xF1 0x00 ...) */
#define OD_GVRET_SYNC_BYTE          0xF1U
#define OD_GVRET_CMD_BUILD_CAN      0x00U
#define OD_GVRET_CMD_TIME_SYNC      0x01U
#define OD_GVRET_CMD_GET_DIG_IN     0x02U
#define OD_GVRET_CMD_GET_ANA_IN     0x03U
#define OD_GVRET_CMD_SET_DIG_OUT    0x04U
#define OD_GVRET_CMD_SETUP_CANBUS   0x05U
#define OD_GVRET_CMD_GET_CANBUS     0x06U
#define OD_GVRET_CMD_GET_DEVINFO    0x07U
#define OD_GVRET_CMD_SET_SW_MODE    0x08U
#define OD_GVRET_CMD_KEEPALIVE      0x09U
#define OD_GVRET_CMD_SET_SYSTYPE    0x0AU
#define OD_GVRET_CMD_ECHO_CAN       0x0BU
#define OD_GVRET_CMD_GET_NUMBUSES   0x0CU
#define OD_GVRET_CMD_GET_EXT_BUSES  0x0DU
#define OD_GVRET_CMD_SET_EXT_BUSES  0x0EU
#define OD_GVRET_ENTER_BINARY       0xE7U

size_t   od_gvret_encode_can_frame(const od_sniff_frame_t *frame, uint8_t *out, size_t max_out);
/* GVRET CAN FD frame (0xF1 0x14 ts[4] id[4] len lenflags bus data[len] 0x00), as ESP32RET/SavvyCAN */
#define OD_GVRET_CMD_BUILD_CAN_FD   0x14U
size_t   od_gvret_encode_any_frame(const od_sniff_frame_t *frame, uint8_t *out, size_t max_out);
size_t   od_gvret_encode_keepalive(uint8_t out[4]);
size_t   od_gvret_encode_time_sync(uint32_t ts_us, uint8_t out[6]);
size_t   od_gvret_encode_devinfo(uint16_t build_num, uint8_t out[8]);
size_t   od_gvret_encode_canbus_params(bool can0_en, uint32_t can0_baud, bool can0_listen,
                                       bool can1_en, uint32_t can1_baud, bool can1_listen,
                                       uint8_t out[12]);

/* Standard Linux candump log line: "(sec.usec) can0 123#11223344
" */
size_t   od_candump_format_frame(const od_sniff_frame_t *frame, char *out_buf, size_t max_out);

typedef struct {
    uint8_t  type;
    uint8_t  seq;
    uint16_t payload_len;
    uint8_t  payload[OD_BLE_FRAME_MAX_PAYLOAD];
} od_ble_frame_t;

uint16_t od_crc16_ccitt_false(const uint8_t *data, size_t len);
size_t   od_ble_frame_encode(uint8_t type, uint8_t seq,
                             const uint8_t *payload, uint16_t payload_len,
                             uint8_t *out_wire, size_t max_wire);
bool     od_ble_frame_decode(const uint8_t *wire, size_t wire_len, od_ble_frame_t *out_frame);

/* =========================================================================
 * 7. ELM327 Text Command Parser & Response Formatter (AndrOBD + Car Scanner)
 * ========================================================================= */
typedef struct {
    od_err_t      (*obd_exchange)(void *user_ctx, const uint8_t *req, size_t req_len,
                                  uint8_t *resp, size_t max_resp, size_t *resp_len);
    od_err_t      (*set_protocol)(void *user_ctx, od_protocol_t proto);
    od_protocol_t (*get_protocol)(void *user_ctx);
    uint32_t      (*read_vbat_mv)(void *user_ctx);
    void          *user_ctx;
} od_elm_hooks_t;

typedef struct {
    bool           echo;
    bool           linefeeds;
    bool           spaces;
    bool           headers;
    bool           auto_format;
    bool           memory;
    uint8_t        adaptive_timing;
    uint8_t        timeout_units; /* x4 ms */
    od_protocol_t  selected_proto;
    char           last_cmd[64];
    od_elm_hooks_t hooks;
} od_elm_ctx_t;

void   od_elm_init(od_elm_ctx_t *ctx, const od_elm_hooks_t *hooks);
void   od_elm_reset(od_elm_ctx_t *ctx);
size_t od_elm_process_line(od_elm_ctx_t *ctx, const char *line, char *out_buf, size_t max_out);

#ifdef __cplusplus
}
#endif

#endif /* OPENDIAG_H */
