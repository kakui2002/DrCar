#!/usr/bin/env python3
"""
OpenDIAG OTA Firmware Signing Tool (ECDSA P-256 + SHA-256)
Authors: 郭知秋, Grok Bot
License: GPL-3.0-or-later

Usage:
    python3 scripts/sign_firmware.py <firmware.bin> <private_key.pem> [--out-prefix <prefix>]

Outputs:
    <prefix>.sig         Raw ASN.1 DER ECDSA signature (<= 72 bytes), used by BLE OTA_FINISH
    <prefix>.signed.bin  Original firmware + 128-byte fixed trailer:
                         [magic(4)="ODSG"][version(4 LE)=1][fw_len(4 LE)][sig_len(4 LE)][der_sig(sig_len)][zero_pad]
"""

import argparse
import hashlib
import os
import struct
import subprocess
import sys
import tempfile

TRAILER_MAGIC = b"ODSG"
TRAILER_VERSION = 1
TRAILER_SIZE = 128
MAX_SIG_LEN = TRAILER_SIZE - 16


def sign_with_openssl(fw_path: str, priv_key: str) -> bytes:
    with tempfile.NamedTemporaryFile(delete=False) as tf:
        sig_path = tf.name
    try:
        subprocess.run(
            ["openssl", "dgst", "-sha256", "-sign", priv_key, "-out", sig_path, fw_path],
            check=True,
        )
        with open(sig_path, "rb") as f:
            return f.read()
    finally:
        if os.path.exists(sig_path):
            os.remove(sig_path)


def main() -> int:
    parser = argparse.ArgumentParser(description="Sign OpenDIAG firmware with ECDSA P-256")
    parser.add_argument("firmware", help="Path to compiled firmware .bin")
    parser.add_argument("private_key", help="Path to ECDSA P-256 private key PEM")
    parser.add_argument("--out-prefix", default=None, help="Output file prefix")
    args = parser.parse_args()

    if not os.path.isfile(args.firmware):
        print(f"Error: firmware not found: {args.firmware}", file=sys.stderr)
        return 1
    if not os.path.isfile(args.private_key):
        print(f"Error: private key not found: {args.private_key}", file=sys.stderr)
        return 1

    with open(args.firmware, "rb") as f:
        fw_data = f.read()

    sha256_hex = hashlib.sha256(fw_data).hexdigest()
    sig_der = sign_with_openssl(args.firmware, args.private_key)
    if len(sig_der) > MAX_SIG_LEN:
        print(f"Error: signature too long ({len(sig_der)} > {MAX_SIG_LEN})", file=sys.stderr)
        return 1

    prefix = args.out_prefix or os.path.splitext(args.firmware)[0]
    sig_out = prefix + ".sig"
    signed_bin_out = prefix + ".signed.bin"

    with open(sig_out, "wb") as f:
        f.write(sig_der)

    header = struct.pack("<4sIII", TRAILER_MAGIC, TRAILER_VERSION, len(fw_data), len(sig_der))
    trailer = header + sig_der + b"\x00" * (TRAILER_SIZE - len(header) - len(sig_der))
    assert len(trailer) == TRAILER_SIZE

    with open(signed_bin_out, "wb") as f:
        f.write(fw_data)
        f.write(trailer)

    print(f"Firmware size : {len(fw_data)} bytes")
    print(f"SHA-256       : {sha256_hex}")
    print(f"Signature DER : {len(sig_der)} bytes -> {sig_out}")
    print(f"Signed image  : {len(fw_data) + TRAILER_SIZE} bytes -> {signed_bin_out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
