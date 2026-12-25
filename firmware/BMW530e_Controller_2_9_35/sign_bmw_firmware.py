#!/usr/bin/env python3
"""
BMW 530e ESP32-C6 - local OTA signer (development key)

Takes the ordinary Arduino application .bin and creates one *_signed.bin file.
The signed file is what you select in the ESP32 web page.

No third-party Python packages are required.
ECDSA: NIST P-256 / SHA-256, deterministic RFC6979.
"""

from __future__ import annotations

import argparse
import hashlib
import hmac
import struct
from pathlib import Path

MAGIC = b"BMWOTA12"
FORMAT_VERSION = 1
TRAILER_SIZE = 128

# NIST P-256 / secp256r1
P  = 0xFFFFFFFF00000001000000000000000000000000FFFFFFFFFFFFFFFFFFFFFFFF
A  = 0xFFFFFFFF00000001000000000000000000000000FFFFFFFFFFFFFFFFFFFFFFFC
B  = 0x5AC635D8AA3A93E7B3EBBD55769886BC651D06B0CC53B0F63BCE3C3E27D2604B
GX = 0x6B17D1F2E12C4247F8BCE6E563A440F277037D812DEB33A0F4A13945D898C296
GY = 0x4FE342E2FE1A7F9B8EE7EB4A7C0F9E162BCE33576B315ECECBB6406837BF51F5
N  = 0xFFFFFFFF00000000FFFFFFFFFFFFFFFFBCE6FAADA7179E84F3B9CAC2FC632551
G = (GX, GY)

def inv_mod(x: int, m: int) -> int:
    return pow(x % m, -1, m)

def point_add(p1, p2):
    if p1 is None:
        return p2
    if p2 is None:
        return p1

    x1, y1 = p1
    x2, y2 = p2

    if x1 == x2 and (y1 + y2) % P == 0:
        return None

    if p1 == p2:
        if y1 == 0:
            return None
        lam = ((3 * x1 * x1 + A) * inv_mod(2 * y1, P)) % P
    else:
        lam = ((y2 - y1) * inv_mod(x2 - x1, P)) % P

    x3 = (lam * lam - x1 - x2) % P
    y3 = (lam * (x1 - x3) - y1) % P
    return x3, y3

def scalar_mult(k: int, point=G):
    if k % N == 0 or point is None:
        return None

    result = None
    addend = point

    while k:
        if k & 1:
            result = point_add(result, addend)
        addend = point_add(addend, addend)
        k >>= 1

    return result

def rfc6979_k(private_scalar: int, digest: bytes) -> int:
    x = private_scalar.to_bytes(32, "big")
    h1 = (int.from_bytes(digest, "big") % N).to_bytes(32, "big")

    v = b"\x01" * 32
    k = b"\x00" * 32

    k = hmac.new(k, v + b"\x00" + x + h1, hashlib.sha256).digest()
    v = hmac.new(k, v, hashlib.sha256).digest()
    k = hmac.new(k, v + b"\x01" + x + h1, hashlib.sha256).digest()
    v = hmac.new(k, v, hashlib.sha256).digest()

    while True:
        t = b""
        while len(t) < 32:
            v = hmac.new(k, v, hashlib.sha256).digest()
            t += v

        candidate = int.from_bytes(t[:32], "big")
        if 1 <= candidate < N:
            return candidate

        k = hmac.new(k, v + b"\x00", hashlib.sha256).digest()
        v = hmac.new(k, v, hashlib.sha256).digest()

def ecdsa_sign(private_scalar: int, digest: bytes):
    z = int.from_bytes(digest, "big")

    # RFC6979 gives a deterministic k. In the astronomically unlikely event
    # r or s is zero, perturb the digest and retry.
    attempt_digest = digest
    while True:
        k = rfc6979_k(private_scalar, attempt_digest)
        x, _ = scalar_mult(k, G)
        r = x % N
        if r == 0:
            attempt_digest = hashlib.sha256(attempt_digest + b"r").digest()
            continue

        s = (inv_mod(k, N) * (z + r * private_scalar)) % N
        if s == 0:
            attempt_digest = hashlib.sha256(attempt_digest + b"s").digest()
            continue

        # Canonical low-S signature.
        if s > N // 2:
            s = N - s

        return r, s

def ecdsa_verify(public_point, digest: bytes, r: int, s: int) -> bool:
    if not (1 <= r < N and 1 <= s < N):
        return False

    z = int.from_bytes(digest, "big")
    w = inv_mod(s, N)
    u1 = (z * w) % N
    u2 = (r * w) % N

    p = point_add(scalar_mult(u1, G), scalar_mult(u2, public_point))
    return p is not None and (p[0] % N) == r

def read_private_scalar(path: Path) -> int:
    text = path.read_text(encoding="ascii").strip()
    d = int(text, 16)
    if not (1 <= d < N):
        raise ValueError("Private key is outside the valid P-256 range.")
    return d

def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("firmware", type=Path, help="Arduino application .bin")
    ap.add_argument(
        "--key",
        type=Path,
        default=Path(__file__).with_name("bmw_ota_private_key_DEV.hex"),
        help="32-byte private scalar as hexadecimal",
    )
    ap.add_argument(
        "-o", "--output", type=Path, default=None,
        help="Output signed .bin (default: <input>_signed.bin)"
    )
    args = ap.parse_args()

    fw = args.firmware.read_bytes()
    if not fw:
        raise SystemExit("Firmware file is empty.")
    if fw[0] != 0xE9:
        raise SystemExit(
            "This does not look like an ESP application .bin "
            "(expected image magic 0xE9). Select the main sketch .bin, "
            "not bootloader.bin or partitions.bin."
        )

    d = read_private_scalar(args.key)
    q = scalar_mult(d, G)
    if q is None:
        raise SystemExit("Invalid private key.")

    pubkey = b"\x04" + q[0].to_bytes(32, "big") + q[1].to_bytes(32, "big")
    key_id = hashlib.sha256(pubkey).digest()[:8]

    fw_hash = hashlib.sha256(fw).digest()
    header = (
        MAGIC
        + struct.pack("<I", FORMAT_VERSION)
        + struct.pack("<I", len(fw))
        + fw_hash
    )
    tbs = header + key_id
    assert len(tbs) == 56

    tbs_hash = hashlib.sha256(tbs).digest()
    r, s = ecdsa_sign(d, tbs_hash)

    if not ecdsa_verify(q, tbs_hash, r, s):
        raise SystemExit("Internal ECDSA self-check failed.")

    trailer = (
        header
        + r.to_bytes(32, "big")
        + s.to_bytes(32, "big")
        + key_id
        + b"\x00" * 8
    )
    assert len(trailer) == TRAILER_SIZE

    output = args.output
    if output is None:
        output = args.firmware.with_name(args.firmware.stem + "_signed.bin")

    output.write_bytes(fw + trailer)

    print("BMW OTA signed firmware created")
    print(f"Input       : {args.firmware}")
    print(f"Firmware    : {len(fw)} bytes")
    print(f"SHA-256     : {fw_hash.hex()}")
    print(f"Key ID      : {key_id.hex()}")
    print(f"Output      : {output}")
    print(f"Signed size : {output.stat().st_size} bytes")
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
