#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Provenance: Written from scratch by 郭知秋, Grok Bot
#
# od_pack_convert.py - host-side tool for OpenDIAG vehicle definition packs.
#
#   od_pack_convert.py check   PACK.odp [...]          validate (same rules as libopendiag, best effort)
#   od_pack_convert.py compile PACK.odp [-o OUT.odpb]  text -> compiled binary
#   od_pack_convert.py dump    PACK.odpb [-o OUT.odp]  binary -> text
#   od_pack_convert.py info    PACK                    summary
#
# Binary layout (.odpb), little-endian:
#   header 24 bytes: "ODPB", version u16=1, header_len u16=24, total_len u32,
#     crc32 u32 (IEEE, over the whole file with the crc field zeroed),
#     ecu u8, match u8, signal u8, enum u8, dtc u8, reserved 3 bytes = 0
#   strings: u8 byte-length + UTF-8 bytes
#   metadata: id, make, model, status, note, year_from u16, year_to u16
#   ecu:    name, bus u8, flags u8 (1 req, 2 resp, 4 kwp, 8 extd), req u32, resp u32,
#           kwp_target u8, kwp_source u8
#   match:  vin_len u8, vin bytes, year_from u16, year_to u16
#   signal: key, ecu u8, service u8, id_len u8, id[3], prefix_len u8, prefix[8],
#           offset u16, length u8, bit_start u8, bit_len u8, flags u8
#           (1 signed, 2 little, 4 has_min, 8 has_max, 16 has_expr),
#           scale f64, bias f64, min f64, max f64,
#           expr, unit, enum, name_zh, name_en, name_ja
#   enum:   table, value i64, zh, en, ja
#   dtc:    code, zh, en, ja
import argparse
import re
import struct
import sys
import zlib

KEY_RE = re.compile(r"^[A-Za-z0-9_.\-]{1,31}$")
BUSES = {"can11": 1, "iso15765": 1, "can": 1, "can29": 2, "kwp2000": 3, "kline": 3,
         "iso9141": 4, "j1850_pwm": 5, "j1850_vpw": 6, "none": 0}
BUS_NAMES = {0: "none", 1: "can11", 2: "can29", 3: "kwp2000", 4: "iso9141", 5: "j1850_pwm", 6: "j1850_vpw"}
MAX = {"ecu": 8, "match": 8, "signal": 64, "enum": 128, "dtc": 128}


class PackError(Exception):
    def __init__(self, line, msg):
        super().__init__(f"line {line}: {msg}")
        self.line = line
        self.msg = msg


def parse_uint(s, maxv):
    if not s:
        raise ValueError
    if s.lower().startswith("0x"):
        if len(s) <= 2 or not re.fullmatch(r"[0-9a-fA-F]+", s[2:]):
            raise ValueError
        v = int(s[2:], 16)
    else:
        if not re.fullmatch(r"[0-9]+", s):
            raise ValueError
        v = int(s, 10)
    if v > maxv:
        raise ValueError
    return v


def parse_int64(s):
    neg = s[:1] == "-"
    if s[:1] in "+-":
        s = s[1:]
    v = parse_uint(s, (1 << 63) if neg else (1 << 63) - 1)
    return -v if neg else v


def parse_number(s):
    if not s or s[0] not in "0123456789-+.":
        raise ValueError
    if "x" in s.lower():
        neg = s[0] == "-"
        t = s[1:] if s[0] in "+-" else s
        v = parse_uint(t, (1 << 64) - 1)
        return float(-v if neg else v)
    # decimal / fraction / arithmetic, evaluated with the same grammar as the C code
    if not re.fullmatch(r"[0-9eE+\-*/(). \t]+", s):
        raise ValueError
    return eval_expr(s, 0.0)


def eval_expr(s, x):
    toks = re.findall(r"\s*(?:(\d+\.?\d*(?:[eE][+\-]?\d+)?|\.\d+(?:[eE][+\-]?\d+)?)|([xX])|(.))", s)
    out = []
    for num, var, other in toks:
        out.append(num or var or other)
    pos = [0]

    def peek():
        return out[pos[0]] if pos[0] < len(out) else None

    def atom(depth):
        if depth > 16:
            raise ValueError
        t = peek()
        if t is None:
            raise ValueError
        if t in "+-":
            pos[0] += 1
            v = atom(depth + 1)
            return -v if t == "-" else v
        if t == "(":
            pos[0] += 1
            v = expr(depth + 1)
            if peek() != ")":
                raise ValueError
            pos[0] += 1
            return v
        pos[0] += 1
        if t in "xX":
            return x
        if re.fullmatch(r"(\d+\.?\d*|\.\d+)([eE][+\-]?\d+)?", t):
            return float(t)
        raise ValueError

    def prod(depth):
        v = atom(depth)
        while peek() in ("*", "/"):
            op = peek()
            pos[0] += 1
            r = atom(depth)
            if op == "*":
                v *= r
            else:
                if r == 0:
                    raise ValueError
                v /= r
        return v

    def expr(depth):
        v = prod(depth)
        while peek() in ("+", "-"):
            op = peek()
            pos[0] += 1
            r = prod(depth)
            v = v + r if op == "+" else v - r
        return v

    v = expr(0)
    if pos[0] != len(out):
        raise ValueError
    return v


def hex_bytes(s, cap):
    if s.lower().startswith("0x"):
        s = s[2:]
    if not s or len(s) % 2 or not re.fullmatch(r"[0-9a-fA-F]+", s) or len(s) // 2 > cap:
        raise ValueError
    return bytes.fromhex(s)


def vin_pattern_ok(s):
    if not 1 <= len(s) <= 17:
        return False
    for c in s.upper():
        if c == "?":
            continue
        if not (c.isdigit() or "A" <= c <= "Z") or c in "IOQ":
            return False
    return True


def dtc_ok(s):
    return re.fullmatch(r"[PCBU][0-3][0-9A-F]{3}(-[0-9A-F]{2})?", s.upper()) is not None and len(s) in (5, 8)


def year(s, line):
    try:
        y = parse_uint(s, 2200)
    except ValueError:
        raise PackError(line, "bad year")
    if y < 1980:
        raise PackError(line, "bad year")
    return y


def text_ok(s, n, line, what):
    if len(s.encode("utf-8")) > n:
        raise PackError(line, f"{what} too long")
    return s


def parse_text(data: bytes):
    try:
        txt = data.decode("utf-8")
    except UnicodeDecodeError:
        raise PackError(0, "not UTF-8")
    if txt.startswith("\ufeff"):
        txt = txt[1:]
    if "\x00" in txt:
        raise PackError(0, "NUL byte in text pack")
    pack = {"info": {"id": "", "make": "", "model": "", "status": "", "note": "", "year_from": 0, "year_to": 0},
            "ecus": [], "matches": [], "signals": [], "enums": [], "dtcs": []}
    sec = None
    cur = None
    sig = None
    st = None
    enum_name = None
    have_pack = False
    version_seen = False

    def finish(sig, st, line):
        if sig is None:
            return
        if not st["service"]:
            raise PackError(line, "signal without service")
        if not st["offset"]:
            raise PackError(line, "signal without offset")
        if not st["length"]:
            raise PackError(line, "signal without length")
        if (st["scale"] or st["bias"]) and st["expr"]:
            raise PackError(line, "scale/bias and expr are exclusive")
        if st["id"] is not None:
            s = st["id"]
            if s.lower().startswith("0x"):
                try:
                    raw = hex_bytes(s, 3)
                except ValueError:
                    raise PackError(line, "bad signal id")
                if st["id_len"] and st["id_len"] != len(raw):
                    raise PackError(line, "id_len does not match id")
            else:
                try:
                    v = parse_uint(s, 0xFFFFFF)
                except ValueError:
                    raise PackError(line, "bad signal id")
                want = st["id_len"]
                if not want:
                    want = 2 if sig["service"] in (0x22, 0x1A) else 1
                    if v > 0xFF and want < 2:
                        want = 2
                    if v > 0xFFFF:
                        want = 3
                if want < 3 and (v >> (8 * want)):
                    raise PackError(line, "id does not fit id_len")
                raw = v.to_bytes(want, "big")
            sig["id"] = raw
        elif st["id_len"]:
            raise PackError(line, "id_len without id")
        if not st["prefix"]:
            sig["prefix"] = bytes([sig["service"] + 0x40]) + sig["id"]
        if sig["bit_start"] >= sig["length"] * 8:
            raise PackError(line, "bit_start beyond field")
        if sig["bit_len"] is None:
            sig["bit_len"] = min(64, sig["length"] * 8 - sig["bit_start"])
        if not 1 <= sig["bit_len"] <= 64:
            raise PackError(line, "bit_len must be 1..64")
        if sig["bit_start"] + sig["bit_len"] > sig["length"] * 8:
            raise PackError(line, "bit field exceeds length")
        if sig["signed"] and sig["bit_len"] < 2:
            raise PackError(line, "signed field needs bit_len >= 2")
        if sig["has_min"] and sig["has_max"] and sig["min"] > sig["max"]:
            raise PackError(line, "min > max")

    lines = txt.split("\n")
    for ln, raw in enumerate(lines, 1):
        raw = raw.rstrip("\r")
        if len(raw.encode("utf-8")) > 1024:
            raise PackError(ln, "line too long")
        line = raw.strip(" \t")
        if not line or line[0] in "#;":
            continue
        if line[0] == "[":
            finish(sig, st, ln)
            sig = None
            if len(line) < 3 or line[-1] != "]":
                raise PackError(ln, "bad section header")
            name = line[1:-1].strip(" \t")
            parts = name.split(None, 1)
            word = parts[0] if parts else ""
            arg = parts[1].strip(" \t") if len(parts) > 1 else ""
            if not have_pack and word != "pack":
                raise PackError(ln, "[pack] must be the first section")
            if word == "pack":
                if have_pack or arg:
                    raise PackError(ln, "duplicate or bad [pack]")
                have_pack = True
                sec = "pack"
            elif word == "ecu":
                if not KEY_RE.match(arg):
                    raise PackError(ln, "bad ecu name")
                if any(e["name"] == arg for e in pack["ecus"]):
                    raise PackError(ln, "duplicate ecu")
                if len(pack["ecus"]) >= MAX["ecu"]:
                    raise PackError(ln, "too many ecus")
                cur = {"name": arg, "bus": 0, "req": None, "resp": None, "kwp_target": None, "kwp_source": 0xF1}
                pack["ecus"].append(cur)
                sec = "ecu"
            elif word == "match":
                if arg:
                    raise PackError(ln, "bad [match]")
                if len(pack["matches"]) >= MAX["match"]:
                    raise PackError(ln, "too many match rules")
                cur = {"vin": "", "year_from": 0, "year_to": 0}
                pack["matches"].append(cur)
                sec = "match"
            elif word == "signal":
                if not KEY_RE.match(arg):
                    raise PackError(ln, "bad signal key")
                if any(s["key"] == arg for s in pack["signals"]):
                    raise PackError(ln, "duplicate signal key")
                if len(pack["signals"]) >= MAX["signal"]:
                    raise PackError(ln, "too many signals")
                sig = {"key": arg, "ecu": 0, "service": 0, "id": b"", "prefix": b"", "offset": 0, "length": 0,
                       "bit_start": 0, "bit_len": None, "signed": False, "little": False, "scale": 1.0,
                       "bias": 0.0, "expr": "", "unit": "", "has_min": False, "has_max": False, "min": 0.0,
                       "max": 0.0, "enum": "", "name_zh": "", "name_en": "", "name_ja": ""}
                st = {"service": False, "offset": False, "length": False, "scale": False, "bias": False,
                      "expr": False, "id": None, "id_len": 0, "prefix": False}
                pack["signals"].append(sig)
                sec = "signal"
            elif word == "enum":
                if not KEY_RE.match(arg):
                    raise PackError(ln, "bad enum table name")
                enum_name = arg
                sec = "enum"
            elif word == "dtc":
                if arg:
                    raise PackError(ln, "bad [dtc]")
                sec = "dtc"
            else:
                raise PackError(ln, "unknown section")
            continue
        if sec is None:
            raise PackError(ln, "content before first section")
        if "=" not in line:
            raise PackError(ln, "expected '='")
        k, v = line.split("=", 1)
        k, v = k.strip(" \t"), v.strip(" \t")
        if sec in ("enum", "dtc"):
            parts = [p.strip(" \t") for p in v.split("|")]
            if len(parts) > 3:
                raise PackError(ln, "too many '|' fields (zh | en | ja)")
            parts += [""] * (3 - len(parts))
            for p in parts:
                text_ok(p, 95, ln, "text")
            if sec == "enum":
                try:
                    val = parse_int64(k)
                except ValueError:
                    raise PackError(ln, "bad enum value")
                if any(e["table"] == enum_name and e["value"] == val for e in pack["enums"]):
                    raise PackError(ln, "duplicate enum value")
                if len(pack["enums"]) >= MAX["enum"]:
                    raise PackError(ln, "too many enum entries")
                pack["enums"].append({"table": enum_name, "value": val, "t": parts})
            else:
                if not dtc_ok(k):
                    raise PackError(ln, "bad DTC code")
                code = k.upper()
                if any(d["code"] == code for d in pack["dtcs"]):
                    raise PackError(ln, "duplicate DTC code")
                if len(pack["dtcs"]) >= MAX["dtc"]:
                    raise PackError(ln, "too many DTCs")
                pack["dtcs"].append({"code": code, "t": parts})
            continue
        if not k:
            raise PackError(ln, "empty key")
        info = pack["info"]
        try:
            if sec == "pack":
                if k == "format":
                    if parse_uint(v, 255) != 1:
                        raise PackError(ln, "unsupported format version")
                    version_seen = True
                elif k == "id":
                    if not KEY_RE.match(v):
                        raise PackError(ln, "bad pack id")
                    info["id"] = v
                elif k in ("make",):
                    info[k] = text_ok(v, 31, ln, k)
                elif k in ("model", "note"):
                    info[k] = text_ok(v, 95, ln, k)
                elif k == "status":
                    info[k] = text_ok(v, 15, ln, k)
                elif k in ("year_from", "year_to"):
                    info[k] = year(v, ln)
                else:
                    raise PackError(ln, "unknown key in [pack]")
            elif sec == "ecu":
                if k == "bus":
                    if v not in BUSES:
                        raise PackError(ln, "unknown bus")
                    cur["bus"] = BUSES[v]
                elif k in ("req_id", "resp_id"):
                    cur["req" if k == "req_id" else "resp"] = parse_uint(v, 0x1FFFFFFF)
                elif k == "kwp_target":
                    cur["kwp_target"] = parse_uint(v, 0xFF)
                elif k == "kwp_source":
                    cur["kwp_source"] = parse_uint(v, 0xFF)
                else:
                    raise PackError(ln, "unknown key in [ecu]")
            elif sec == "match":
                if k == "vin":
                    if not vin_pattern_ok(v):
                        raise PackError(ln, "bad vin pattern")
                    cur["vin"] = v.upper()
                elif k in ("year_from", "year_to"):
                    cur[k] = year(v, ln)
                else:
                    raise PackError(ln, "unknown key in [match]")
            elif sec == "signal":
                if k == "ecu":
                    names = [e["name"] for e in pack["ecus"]]
                    if v not in names:
                        raise PackError(ln, "unknown ecu")
                    sig["ecu"] = names.index(v)
                elif k == "service":
                    sv = parse_uint(v, 0xBF)
                    if sv == 0:
                        raise ValueError
                    sig["service"] = sv
                    st["service"] = True
                elif k == "id":
                    if not v or len(v) >= 24:
                        raise PackError(ln, "bad signal id")
                    st["id"] = v
                elif k == "id_len":
                    n = parse_uint(v, 3)
                    if n == 0:
                        raise ValueError
                    st["id_len"] = n
                elif k == "resp_prefix":
                    sig["prefix"] = hex_bytes(v, 8)
                    st["prefix"] = True
                elif k == "offset":
                    sig["offset"] = parse_uint(v, 4095)
                    st["offset"] = True
                elif k == "length":
                    n = parse_uint(v, 8)
                    if n == 0:
                        raise PackError(ln, "length must be 1..8")
                    sig["length"] = n
                    st["length"] = True
                elif k == "bit_start":
                    sig["bit_start"] = parse_uint(v, 63)
                elif k == "bit_len":
                    n = parse_uint(v, 64)
                    if n == 0:
                        raise ValueError
                    sig["bit_len"] = n
                elif k == "signed":
                    if v in ("yes", "true", "1"):
                        sig["signed"] = True
                    elif v in ("no", "false", "0"):
                        sig["signed"] = False
                    else:
                        raise PackError(ln, "signed must be yes/no")
                elif k == "byte_order":
                    if v in ("big", "be"):
                        sig["little"] = False
                    elif v in ("little", "le"):
                        sig["little"] = True
                    else:
                        raise PackError(ln, "byte_order must be big/little")
                elif k == "scale":
                    sig["scale"] = parse_number(v)
                    st["scale"] = True
                elif k == "bias":
                    sig["bias"] = parse_number(v)
                    st["bias"] = True
                elif k == "expr":
                    eval_expr(v, 1.0)
                    sig["expr"] = text_ok(v, 64, ln, "expr")
                    st["expr"] = True
                elif k == "unit":
                    sig["unit"] = text_ok(v, 15, ln, "unit")
                elif k in ("min", "max"):
                    sig[k] = parse_number(v)
                    sig["has_" + k] = True
                elif k == "enum":
                    if not KEY_RE.match(v):
                        raise PackError(ln, "bad enum reference")
                    sig["enum"] = v
                elif k in ("name_zh", "name_en", "name_ja"):
                    sig[k] = text_ok(v, 95, ln, "name")
                else:
                    raise PackError(ln, "unknown key in [signal]")
        except ValueError:
            raise PackError(ln, f"bad value for {k}")
    finish(sig, st, len(lines))
    if not have_pack:
        raise PackError(0, "missing [pack] section")
    if not version_seen:
        raise PackError(0, "missing format version")
    info = pack["info"]
    if info["year_from"] and info["year_to"] and info["year_from"] > info["year_to"]:
        raise PackError(0, "year_from > year_to")
    for m in pack["matches"]:
        if not m["vin"]:
            raise PackError(0, "[match] without vin")
        if m["year_from"] and m["year_to"] and m["year_from"] > m["year_to"]:
            raise PackError(0, "match year_from > year_to")
    for e in pack["ecus"]:
        if e["bus"] != 2 and ((e["req"] is not None and e["req"] > 0x7FF) or (e["resp"] is not None and e["resp"] > 0x7FF)):
            raise PackError(0, "11-bit CAN id out of range")
    if pack["signals"] and not pack["ecus"]:
        raise PackError(0, "signal defined but no [ecu]")
    tables = {e["table"] for e in pack["enums"]}
    for s in pack["signals"]:
        if s["enum"] and s["enum"] not in tables:
            raise PackError(0, "signal references unknown enum table")
    return pack


def s_(txt):
    b = txt.encode("utf-8")
    if len(b) > 255:
        raise ValueError("string too long")
    return bytes([len(b)]) + b


def compile_pack(p):
    body = bytearray()
    i = p["info"]
    for k in ("id", "make", "model", "status", "note"):
        body += s_(i[k])
    body += struct.pack("<HH", i["year_from"], i["year_to"])
    for e in p["ecus"]:
        flags = (1 if e["req"] is not None else 0) | (2 if e["resp"] is not None else 0) | \
                (4 if e["kwp_target"] is not None else 0) | (8 if e["bus"] == 2 else 0)
        body += s_(e["name"]) + struct.pack("<BBIIBB", e["bus"], flags, e["req"] or 0, e["resp"] or 0,
                                            e["kwp_target"] or 0, e["kwp_source"])
    for m in p["matches"]:
        vb = m["vin"].encode("ascii")
        body += bytes([len(vb)]) + vb + struct.pack("<HH", m["year_from"], m["year_to"])
    for s in p["signals"]:
        fl = (1 if s["signed"] else 0) | (2 if s["little"] else 0) | (4 if s["has_min"] else 0) | \
             (8 if s["has_max"] else 0) | (16 if s["expr"] else 0)
        body += s_(s["key"]) + struct.pack("<BBB", s["ecu"], s["service"], len(s["id"]))
        body += s["id"].ljust(3, b"\0")
        body += bytes([len(s["prefix"])]) + s["prefix"].ljust(8, b"\0")
        body += struct.pack("<HBBBB", s["offset"], s["length"], s["bit_start"], s["bit_len"], fl)
        body += struct.pack("<dddd", s["scale"], s["bias"], s["min"], s["max"])
        for k in ("expr", "unit", "enum", "name_zh", "name_en", "name_ja"):
            body += s_(s[k])
    for e in p["enums"]:
        body += s_(e["table"]) + struct.pack("<q", e["value"])
        for t in e["t"]:
            body += s_(t)
    for d in p["dtcs"]:
        body += s_(d["code"])
        for t in d["t"]:
            body += s_(t)
    total = 24 + len(body)
    hdr = b"ODPB" + struct.pack("<HHII", 1, 24, total, 0) + bytes(
        [len(p["ecus"]), len(p["matches"]), len(p["signals"]), len(p["enums"]), len(p["dtcs"]), 0, 0, 0])
    blob = hdr + bytes(body)
    crc = zlib.crc32(blob) & 0xFFFFFFFF
    return blob[:12] + struct.pack("<I", crc) + blob[16:]


class Reader:
    def __init__(self, b):
        self.b = b
        self.i = 0

    def take(self, n):
        if self.i + n > len(self.b):
            raise PackError(0, "truncated binary pack")
        r = self.b[self.i:self.i + n]
        self.i += n
        return r

    def u8(self):
        return self.take(1)[0]

    def unpack(self, fmt):
        return struct.unpack("<" + fmt, self.take(struct.calcsize("<" + fmt)))

    def s(self):
        return self.take(self.u8()).decode("utf-8")


def read_binary(b):
    if len(b) < 24 or b[:4] != b"ODPB":
        raise PackError(0, "not a binary pack")
    ver, hlen, total, crc = struct.unpack("<HHII", b[4:16])
    if ver != 1:
        raise PackError(0, "unsupported binary pack version")
    if hlen != 24 or total != len(b):
        raise PackError(0, "bad binary header")
    if zlib.crc32(b[:12] + b"\0\0\0\0" + b[16:]) & 0xFFFFFFFF != crc:
        raise PackError(0, "binary CRC mismatch")
    ne, nm, ns, nn, nd = b[16:21]
    r = Reader(b)
    r.i = 24
    p = {"info": {}, "ecus": [], "matches": [], "signals": [], "enums": [], "dtcs": []}
    for k in ("id", "make", "model", "status", "note"):
        p["info"][k] = r.s()
    p["info"]["year_from"], p["info"]["year_to"] = r.unpack("HH")
    for _ in range(ne):
        name = r.s()
        bus, flags, req, resp, kt, ks = r.unpack("BBIIBB")
        p["ecus"].append({"name": name, "bus": bus, "req": req if flags & 1 else None,
                          "resp": resp if flags & 2 else None, "kwp_target": kt if flags & 4 else None,
                          "kwp_source": ks})
    for _ in range(nm):
        vl = r.u8()
        vin = r.take(vl).decode("ascii")
        yf, yt = r.unpack("HH")
        p["matches"].append({"vin": vin, "year_from": yf, "year_to": yt})
    for _ in range(ns):
        s = {"key": r.s()}
        s["ecu"], s["service"], idl = r.unpack("BBB")
        s["id"] = r.take(3)[:idl]
        pl = r.u8()
        s["prefix"] = r.take(8)[:pl]
        s["offset"], s["length"], s["bit_start"], s["bit_len"], fl = r.unpack("HBBBB")
        s["signed"], s["little"] = bool(fl & 1), bool(fl & 2)
        s["has_min"], s["has_max"] = bool(fl & 4), bool(fl & 8)
        s["scale"], s["bias"], s["min"], s["max"] = r.unpack("dddd")
        s["expr"], s["unit"], s["enum"], s["name_zh"], s["name_en"], s["name_ja"] = (r.s() for _ in range(6))
        p["signals"].append(s)
    for _ in range(nn):
        t = r.s()
        (v,) = r.unpack("q")
        p["enums"].append({"table": t, "value": v, "t": [r.s() for _ in range(3)]})
    for _ in range(nd):
        c = r.s()
        p["dtcs"].append({"code": c, "t": [r.s() for _ in range(3)]})
    if r.i != len(b):
        raise PackError(0, "trailing bytes in binary pack")
    return p


def fmt_num(x):
    if x == int(x) and abs(x) < 1e15:
        return str(int(x))
    return repr(x)


def to_text(p):
    o = ["# Generated by od_pack_convert.py (郭知秋, Grok Bot)", "", "[pack]", "format = 1"]
    i = p["info"]
    for k in ("id", "make", "model", "status", "note"):
        if i[k]:
            o.append(f"{k} = {i[k]}")
    for k in ("year_from", "year_to"):
        if i[k]:
            o.append(f"{k} = {i[k]}")
    for e in p["ecus"]:
        o += ["", f"[ecu {e['name']}]", f"bus = {BUS_NAMES.get(e['bus'], 'none')}"]
        if e["req"] is not None:
            o.append(f"req_id = 0x{e['req']:X}")
        if e["resp"] is not None:
            o.append(f"resp_id = 0x{e['resp']:X}")
        if e["kwp_target"] is not None:
            o.append(f"kwp_target = 0x{e['kwp_target']:02X}")
        if e["kwp_source"] != 0xF1:
            o.append(f"kwp_source = 0x{e['kwp_source']:02X}")
    for m in p["matches"]:
        o += ["", "[match]", f"vin = {m['vin']}"]
        if m["year_from"]:
            o.append(f"year_from = {m['year_from']}")
        if m["year_to"]:
            o.append(f"year_to = {m['year_to']}")
    for s in p["signals"]:
        o += ["", f"[signal {s['key']}]", f"ecu = {p['ecus'][s['ecu']]['name']}", f"service = 0x{s['service']:02X}"]
        if s["id"]:
            o.append("id = 0x" + s["id"].hex().upper())
            o.append(f"id_len = {len(s['id'])}")
        dflt = bytes([s["service"] + 0x40]) + s["id"]
        if s["prefix"] != dflt:
            o.append("resp_prefix = " + s["prefix"].hex().upper())
        o += [f"offset = {s['offset']}", f"length = {s['length']}", f"bit_start = {s['bit_start']}",
              f"bit_len = {s['bit_len']}", f"byte_order = {'little' if s['little'] else 'big'}"]
        if s["signed"]:
            o.append("signed = yes")
        if s["expr"]:
            o.append(f"expr = {s['expr']}")
        else:
            o += [f"scale = {fmt_num(s['scale'])}", f"bias = {fmt_num(s['bias'])}"]
        if s["unit"]:
            o.append(f"unit = {s['unit']}")
        if s["has_min"]:
            o.append(f"min = {fmt_num(s['min'])}")
        if s["has_max"]:
            o.append(f"max = {fmt_num(s['max'])}")
        if s["enum"]:
            o.append(f"enum = {s['enum']}")
        for k in ("name_zh", "name_en", "name_ja"):
            if s[k]:
                o.append(f"{k} = {s[k]}")
    tables = []
    for e in p["enums"]:
        if e["table"] not in tables:
            tables.append(e["table"])
    for t in tables:
        o += ["", f"[enum {t}]"]
        for e in p["enums"]:
            if e["table"] == t:
                o.append(f"{e['value']} = " + " | ".join(e["t"]))
    if p["dtcs"]:
        o += ["", "[dtc]"]
        for d in p["dtcs"]:
            o.append(f"{d['code']} = " + " | ".join(d["t"]))
    return "\n".join(o) + "\n"


def load_any(path):
    b = open(path, "rb").read()
    if b[:4] == b"ODPB":
        return read_binary(b), "binary"
    return parse_text(b), "text"


def main():
    ap = argparse.ArgumentParser(description="OpenDIAG vehicle pack tool (郭知秋, Grok Bot)")
    ap.add_argument("cmd", choices=["check", "compile", "dump", "info"])
    ap.add_argument("packs", nargs="+")
    ap.add_argument("-o", "--output")
    a = ap.parse_args()
    rc = 0
    for path in a.packs:
        try:
            p, kind = load_any(path)
        except (PackError, UnicodeDecodeError) as e:
            print(f"{path}: ERROR {e}", file=sys.stderr)
            rc = 1
            continue
        if a.cmd == "check":
            print(f"{path}: OK ({kind})")
        elif a.cmd == "info":
            i = p["info"]
            print(f"{path}: {kind} id={i['id']} make={i['make']} model={i['model']} status={i['status']} "
                  f"ecus={len(p['ecus'])} match={len(p['matches'])} signals={len(p['signals'])} "
                  f"enums={len(p['enums'])} dtcs={len(p['dtcs'])}")
        elif a.cmd == "compile":
            if kind != "text":
                print(f"{path}: already binary", file=sys.stderr)
                rc = 1
                continue
            out = a.output or re.sub(r"\.odp$", "", path) + ".odpb"
            blob = compile_pack(p)
            open(out, "wb").write(blob)
            print(f"{path} -> {out} ({len(blob)} bytes)")
        elif a.cmd == "dump":
            txt = to_text(p)
            if a.output:
                open(a.output, "w", encoding="utf-8").write(txt)
            else:
                sys.stdout.write(txt)
    return rc


if __name__ == "__main__":
    sys.exit(main())
