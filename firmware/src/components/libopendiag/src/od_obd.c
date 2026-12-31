/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Written from scratch by 郭知秋, Grok Bot;
 *             Standard OBD-II Mode 01 PID metadata & conversion formulas referenced from
 *             fr3ts0n/AndrOBD (pids.csv, GPL-3.0) and muki01/OBD2_K-line_Reader (PIDs.h, GPL-3.0).
 */

#include "opendiag.h"
#include <stdio.h>
#include <string.h>

uint32_t od_api_version(void)
{
    return (OPENDIAG_API_VERSION_MAJOR << 16) |
           (OPENDIAG_API_VERSION_MINOR << 8)  |
           (OPENDIAG_API_VERSION_PATCH);
}

const char *od_protocol_name(od_protocol_t proto)
{
    switch (proto) {
        case OD_PROTO_AUTO:              return "AUTO";
        case OD_PROTO_J1850_PWM:         return "SAE J1850 PWM";
        case OD_PROTO_J1850_VPW:         return "SAE J1850 VPW";
        case OD_PROTO_ISO9141_2:         return "ISO 9141-2";
        case OD_PROTO_KWP2000_SLOW:      return "ISO 14230-4 (KWP 5BAUD)";
        case OD_PROTO_KWP2000_FAST:      return "ISO 14230-4 (KWP FAST)";
        case OD_PROTO_ISO15765_11B_500K: return "ISO 15765-4 (CAN 11/500)";
        case OD_PROTO_ISO15765_29B_500K: return "ISO 15765-4 (CAN 29/500)";
        case OD_PROTO_ISO15765_11B_250K: return "ISO 15765-4 (CAN 11/250)";
        case OD_PROTO_ISO15765_29B_250K: return "ISO 15765-4 (CAN 29/250)";
        default:                         return "UNKNOWN";
    }
}

void od_dtc_decode(uint8_t b0, uint8_t b1, od_dtc_t *out)
{
    if (!out) return;
    static const char prefix[4] = { 'P', 'C', 'B', 'U' };
    out->raw = (uint16_t)(((uint16_t)b0 << 8) | b1);
    out->code[0] = prefix[(b0 >> 6) & 0x03U];
    snprintf(&out->code[1], 5, "%1X%1X%02X",
             (unsigned)((b0 >> 4) & 0x03U),
             (unsigned)(b0 & 0x0FU),
             (unsigned)b1);
}

size_t od_dtc_parse_response(const uint8_t *resp, size_t resp_len, bool has_count_byte,
                             od_dtc_t *out_dtcs, size_t max_dtcs)
{
    if (!resp || !out_dtcs || max_dtcs == 0U || resp_len < 1U) return 0U;
    size_t idx = has_count_byte ? 2U : 1U;
    size_t count = 0U;
    while (idx + 1U < resp_len && count < max_dtcs) {
        uint8_t b0 = resp[idx];
        uint8_t b1 = resp[idx + 1U];
        idx += 2U;
        if (b0 == 0x00U && b1 == 0x00U) continue;
        od_dtc_decode(b0, b1, &out_dtcs[count++]);
    }
    return count;
}

/* Standard SAE J1979 Mode 01 PID conversion table */
static const od_pid_info_t k_pid_table[] = {
    { 0x04, 1, "Calculated Engine Load",      "%",     100.0f / 255.0f,    0.0f, false },
    { 0x05, 1, "Engine Coolant Temp",         "C",     1.0f,             -40.0f, false },
    { 0x06, 1, "Short Term Fuel Trim B1",     "%",     100.0f / 128.0f, -100.0f, false },
    { 0x07, 1, "Long Term Fuel Trim B1",      "%",     100.0f / 128.0f, -100.0f, false },
    { 0x0A, 1, "Fuel Pressure",               "kPa",   3.0f,               0.0f, false },
    { 0x0B, 1, "Intake Manifold Pressure",    "kPa",   1.0f,               0.0f, false },
    { 0x0C, 2, "Engine RPM",                  "rpm",   0.25f,              0.0f, false },
    { 0x0D, 1, "Vehicle Speed",               "km/h",  1.0f,               0.0f, false },
    { 0x0E, 1, "Timing Advance",              "deg",   0.5f,             -64.0f, false },
    { 0x0F, 1, "Intake Air Temp",             "C",     1.0f,             -40.0f, false },
    { 0x10, 2, "MAF Air Flow Rate",           "g/s",   0.01f,              0.0f, false },
    { 0x11, 1, "Throttle Position",           "%",     100.0f / 255.0f,    0.0f, false },
    { 0x1F, 2, "Run Time Since Engine Start", "s",     1.0f,               0.0f, false },
    { 0x21, 2, "Distance With MIL On",        "km",    1.0f,               0.0f, false },
    { 0x2F, 1, "Fuel Tank Level Input",       "%",     100.0f / 255.0f,    0.0f, false },
    { 0x33, 1, "Barometric Pressure",         "kPa",   1.0f,               0.0f, false },
    { 0x42, 2, "Control Module Voltage",      "V",     0.001f,             0.0f, false },
    { 0x46, 1, "Ambient Air Temp",            "C",     1.0f,             -40.0f, false },
    { 0x5C, 1, "Engine Oil Temp",             "C",     1.0f,             -40.0f, false },
};

const od_pid_info_t *od_pid_lookup(uint8_t pid)
{
    for (size_t i = 0; i < sizeof(k_pid_table) / sizeof(k_pid_table[0]); i++) {
        if (k_pid_table[i].pid == pid) {
            return &k_pid_table[i];
        }
    }
    return NULL;
}

od_err_t od_pid_convert(uint8_t pid, const uint8_t *data, size_t data_len, float *out_value)
{
    if (!data || !out_value) return OD_ERR_INVALID_ARG;
    const od_pid_info_t *info = od_pid_lookup(pid);
    if (!info) return OD_ERR_NO_DATA;
    if (data_len < info->data_bytes) return OD_ERR_PROTOCOL;

    uint32_t raw = 0U;
    if (info->data_bytes == 1U) {
        raw = data[0];
    } else if (info->data_bytes == 2U) {
        raw = ((uint32_t)data[0] << 8) | (uint32_t)data[1];
    } else {
        return OD_ERR_PROTOCOL;
    }

    *out_value = ((float)raw * info->scale) + info->offset;
    return OD_OK;
}

od_err_t od_obd_parse_pid_bitmap(const uint8_t *resp, size_t resp_len, uint8_t base_pid, uint32_t *out_bitmap)
{
    if (!resp || !out_bitmap || (base_pid & 0x1FU) != 0U) return OD_ERR_INVALID_ARG;
    if (resp_len < 6U || resp[0] != 0x41U || resp[1] != base_pid) return OD_ERR_PROTOCOL;
    *out_bitmap = ((uint32_t)resp[2] << 24) |
                  ((uint32_t)resp[3] << 16) |
                  ((uint32_t)resp[4] << 8)  |
                  ((uint32_t)resp[5]);
    return OD_OK;
}

od_err_t od_obd_parse_vin(const uint8_t *resp, size_t resp_len, char out_vin[18])
{
    if (!resp || !out_vin) return OD_ERR_INVALID_ARG;
    memset(out_vin, 0, 18U);
    if (resp_len < 20U || resp[0] != 0x49U || resp[1] != 0x02U) {
        return OD_ERR_PROTOCOL;
    }
    memcpy(out_vin, &resp[3], 17U);
    out_vin[17] = '\0';
    return OD_OK;
}

/* --- Mode 02 (Freeze Frame) --- */
size_t od_obd_encode_mode02(uint8_t pid, uint8_t frame_num, uint8_t out_req[3])
{
    if (!out_req) return 0U;
    out_req[0] = 0x02U;
    out_req[1] = pid;
    out_req[2] = frame_num;
    return 3U;
}

od_err_t od_obd_decode_mode02_dtc(const uint8_t *resp, size_t resp_len,
                                  uint8_t *out_frame, od_dtc_t *out_dtc)
{
    if (!resp || !out_dtc) return OD_ERR_INVALID_ARG;
    /* Response: 42 02 <frame> <b0> <b1> */
    if (resp_len < 5U || resp[0] != 0x42U || resp[1] != 0x02U) {
        return OD_ERR_PROTOCOL;
    }
    if (out_frame) *out_frame = resp[2];
    if (resp[3] == 0x00U && resp[4] == 0x00U) {
        memset(out_dtc, 0, sizeof(*out_dtc));
        return OD_ERR_NO_DATA;
    }
    od_dtc_decode(resp[3], resp[4], out_dtc);
    return OD_OK;
}

od_err_t od_obd_decode_mode02_pid(uint8_t expected_pid, const uint8_t *resp, size_t resp_len,
                                  uint8_t *out_frame, float *out_value)
{
    if (!resp || !out_value) return OD_ERR_INVALID_ARG;
    /* Response: 42 <pid> <frame> <data...> */
    if (resp_len < 4U || resp[0] != 0x42U || resp[1] != expected_pid) {
        return OD_ERR_PROTOCOL;
    }
    if (out_frame) *out_frame = resp[2];
    return od_pid_convert(expected_pid, &resp[3], resp_len - 3U, out_value);
}

/* --- Mode 06 (On-Board Monitor Test Results, SAE J1979 CAN TID/MID + UASID) --- */
static const od_obd_uasid_info_t s_uasid_table[] = {
    /* Unsigned UASIDs (0x01 .. 0x3F) */
    { 0x01U, false, 1.0f,         0.0f,    "count" },
    { 0x02U, false, 0.1f,         0.0f,    "count" },
    { 0x03U, false, 0.01f,        0.0f,    "count" },
    { 0x04U, false, 0.001f,       0.0f,    "count" },
    { 0x05U, false, 0.0000305f,   0.0f,    "V"     },
    { 0x06U, false, 0.000305f,    0.0f,    "V"     },
    { 0x07U, false, 0.25f,        0.0f,    "rpm"   },
    { 0x08U, false, 0.01f,        0.0f,    "km/h"  },
    { 0x09U, false, 1.0f,         0.0f,    "km/h"  },
    { 0x0AU, false, 0.122f,       0.0f,    "mV"    },
    { 0x0BU, false, 0.001f,       0.0f,    "V"     },
    { 0x0CU, false, 0.01f,        0.0f,    "V"     },
    { 0x0DU, false, 0.00390625f,  0.0f,    "mA"    },
    { 0x0EU, false, 0.001f,       0.0f,    "A"     },
    { 0x0FU, false, 0.01f,        0.0f,    "A"     },
    { 0x10U, false, 1.0f,         0.0f,    "ms"    },
    { 0x11U, false, 100.0f,       0.0f,    "ms"    },
    { 0x12U, false, 1.0f,         0.0f,    "s"     },
    { 0x13U, false, 1.0f,         0.0f,    "mOhm"  },
    { 0x14U, false, 1.0f,         0.0f,    "Ohm"   },
    { 0x15U, false, 1.0f,         0.0f,    "kOhm"  },
    { 0x16U, false, 0.1f,        -40.0f,   "C"     },
    { 0x17U, false, 0.01f,        0.0f,    "kPa"   },
    { 0x18U, false, 0.0117f,      0.0f,    "kPa"   },
    { 0x19U, false, 0.079f,       0.0f,    "kPa"   },
    { 0x1AU, false, 1.0f,         0.0f,    "kPa"   },
    { 0x1BU, false, 10.0f,        0.0f,    "kPa"   },
    { 0x1CU, false, 0.01f,        0.0f,    "deg"   },
    { 0x1DU, false, 0.5f,         0.0f,    "deg"   },
    { 0x1EU, false, 0.0000305f,   0.0f,    "ratio" },
    { 0x1FU, false, 0.05f,        0.0f,    "ratio" },
    { 0x20U, false, 0.00390625f,  0.0f,    "ratio" },
    { 0x21U, false, 1.0f,         0.0f,    "mHz"   },
    { 0x22U, false, 1.0f,         0.0f,    "Hz"    },
    { 0x23U, false, 1.0f,         0.0f,    "kHz"   },
    { 0x24U, false, 1.0f,         0.0f,    "count" },
    { 0x25U, false, 1.0f,         0.0f,    "km"    },
    { 0x26U, false, 0.1f,         0.0f,    "mV/ms" },
    { 0x27U, false, 0.01f,        0.0f,    "g/s"   },
    { 0x28U, false, 1.0f,         0.0f,    "g/s"   },
    { 0x29U, false, 0.25f,        0.0f,    "Pa/s"  },
    { 0x2AU, false, 0.001f,       0.0f,    "kg/h"  },
    { 0x2BU, false, 1.0f,         0.0f,    "switches" },
    { 0x2CU, false, 0.01f,        0.0f,    "g"     },
    { 0x2DU, false, 0.01f,        0.0f,    "mg"    },
    { 0x2EU, false, 1.0f,         0.0f,    "%"     },
    { 0x2FU, false, 0.01f,        0.0f,    "%"     },
    /* Signed (two's complement int16) UASIDs (0x81 .. 0xAF) */
    { 0x81U, true,  1.0f,         0.0f,    "count" },
    { 0x82U, true,  0.1f,         0.0f,    "count" },
    { 0x83U, true,  0.01f,        0.0f,    "count" },
    { 0x84U, true,  0.001f,       0.0f,    "count" },
    { 0x85U, true,  0.0000305f,   0.0f,    "V"     },
    { 0x8AU, true,  0.122f,       0.0f,    "mV"    },
    { 0x8BU, true,  0.001f,       0.0f,    "V"     },
    { 0x8CU, true,  0.01f,        0.0f,    "V"     },
    { 0x8DU, true,  0.00390625f,  0.0f,    "mA"    },
    { 0x8EU, true,  0.001f,       0.0f,    "A"     },
    { 0x90U, true,  1.0f,         0.0f,    "ms"    },
    { 0x96U, true,  0.1f,         0.0f,    "C"     },
    { 0x97U, true,  0.01f,        0.0f,    "kPa"   },
    { 0x9CU, true,  0.01f,        0.0f,    "deg"   },
    { 0x9DU, true,  0.5f,         0.0f,    "deg"   },
    { 0xA9U, true,  0.25f,        0.0f,    "Pa/s"  },
    { 0xAEU, true,  0.01f,        0.0f,    "%"     },
    { 0xAFU, true,  0.01f,        0.0f,    "%"     },
};

const od_obd_uasid_info_t *od_obd_uasid_lookup(uint8_t uasid)
{
    for (size_t i = 0U; i < sizeof(s_uasid_table) / sizeof(s_uasid_table[0]); i++) {
        if (s_uasid_table[i].uasid == uasid) {
            return &s_uasid_table[i];
        }
    }
    return NULL;
}

od_err_t od_obd_parse_mode06_supported_mids(const uint8_t *resp, size_t resp_len,
                                            uint8_t base_mid, uint32_t *out_bitmap)
{
    if (!resp || !out_bitmap || (base_mid & 0x1FU) != 0U) return OD_ERR_INVALID_ARG;
    if (resp_len < 6U || resp[0] != 0x46U || resp[1] != base_mid) return OD_ERR_PROTOCOL;
    *out_bitmap = ((uint32_t)resp[2] << 24) |
                  ((uint32_t)resp[3] << 16) |
                  ((uint32_t)resp[4] << 8)  |
                  ((uint32_t)resp[5]);
    return OD_OK;
}

static float uasid_convert(const od_obd_uasid_info_t *info, uint16_t raw)
{
    if (!info) return (float)raw;
    if (info->is_signed) {
        int16_t s = (int16_t)raw;
        return ((float)s * info->scale) + info->offset;
    }
    return ((float)raw * info->scale) + info->offset;
}

od_err_t od_obd_parse_mode06(const uint8_t *resp, size_t resp_len,
                             od_obd_mode06_record_t *out_recs, size_t max_recs, size_t *out_count)
{
    if (!resp || !out_recs || !out_count) return OD_ERR_INVALID_ARG;
    *out_count = 0U;
    /* CAN Mode 06 response: 0x46 followed by one or more 9-byte records:
     * [MID, TID, UASID, val_hi, val_lo, min_hi, min_lo, max_hi, max_lo] */
    if (resp_len < 10U || resp[0] != 0x46U) return OD_ERR_PROTOCOL;

    size_t pos = 1U;
    size_t cnt = 0U;
    while (pos + 9U <= resp_len && cnt < max_recs) {
        od_obd_mode06_record_t *r = &out_recs[cnt];
        r->mid     = resp[pos];
        r->tid     = resp[pos + 1U];
        r->uasid   = resp[pos + 2U];
        r->raw_val = (uint16_t)(((uint16_t)resp[pos + 3U] << 8) | resp[pos + 4U]);
        r->raw_min = (uint16_t)(((uint16_t)resp[pos + 5U] << 8) | resp[pos + 6U]);
        r->raw_max = (uint16_t)(((uint16_t)resp[pos + 7U] << 8) | resp[pos + 8U]);

        const od_obd_uasid_info_t *info = od_obd_uasid_lookup(r->uasid);
        r->valid_uasid = (info != NULL);
        r->unit        = info ? info->unit : "raw";
        r->value       = uasid_convert(info, r->raw_val);
        r->min_val     = uasid_convert(info, r->raw_min);
        r->max_val     = uasid_convert(info, r->raw_max);

        if (info && info->is_signed) {
            int16_t sv = (int16_t)r->raw_val;
            int16_t smin = (int16_t)r->raw_min;
            int16_t smax = (int16_t)r->raw_max;
            r->passed = (sv >= smin && sv <= smax);
        } else {
            r->passed = (r->raw_val >= r->raw_min && r->raw_val <= r->raw_max);
        }
        cnt++;
        pos += 9U;
    }
    *out_count = cnt;
    return (cnt > 0U) ? OD_OK : OD_ERR_NO_DATA;
}
