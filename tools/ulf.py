#!/usr/bin/env python3
"""uLink firmware container (.ulf): pack a raw app binary, or inspect a .ulf.

  ulf.py pack app.bin -o track_strip-1.2.3.ulf --vendor 1 --module 0x0010 --version 1.2.3 [--hw-rev 1]
  ulf.py info track_strip-1.2.3.ulf

The binary must be linked at app_base + 0x100 (PY32F003: 0x08001100).
Format: PROTOCOL.md section 4.4. MIT License - (c) 2026 - Romulo Silva.
"""
import argparse
import struct
import sys
import zlib

MAGIC = 0x31464C55  # "ULF1"
HEADER = struct.Struct("<IHHBBBBII8s")  # 28 bytes + hdr_crc
HW_ANY = 0xFF


def pack(image, vendor, module, version, hw_rev):
    major, minor, patch = (int(x) for x in version.split("."))
    body = HEADER.pack(MAGIC, vendor, module, hw_rev, major, minor, patch,
                       len(image), zlib.crc32(image) & 0xFFFFFFFF, bytes(8))
    return body + struct.pack("<I", zlib.crc32(body) & 0xFFFFFFFF) + image


def parse(data):
    if len(data) < 32:
        raise ValueError("too short for a .ulf header")
    magic, vendor, module, hw, ma, mi, pa, size, crc, _ = HEADER.unpack_from(data)
    (hdr_crc,) = struct.unpack_from("<I", data, 28)
    if magic != MAGIC:
        raise ValueError("bad magic")
    if hdr_crc != zlib.crc32(data[:28]) & 0xFFFFFFFF:
        raise ValueError("bad header crc")
    image = data[32:]
    if len(image) != size:
        raise ValueError(f"size mismatch: header {size}, file {len(image)}")
    if zlib.crc32(image) & 0xFFFFFFFF != crc:
        raise ValueError("bad image crc")
    return dict(vendor=vendor, module=module, hw_rev=hw, version=f"{ma}.{mi}.{pa}", size=size, crc=crc)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("pack")
    p.add_argument("bin")
    p.add_argument("-o", "--out", required=True)
    p.add_argument("--vendor", type=lambda s: int(s, 0), default=1)
    p.add_argument("--module", type=lambda s: int(s, 0), required=True)
    p.add_argument("--version", required=True)
    p.add_argument("--hw-rev", type=lambda s: int(s, 0), default=HW_ANY)
    i = sub.add_parser("info")
    i.add_argument("ulf")
    a = ap.parse_args()

    if a.cmd == "pack":
        with open(a.bin, "rb") as f:
            image = f.read()
        if not image:
            sys.exit("empty image")
        with open(a.out, "wb") as f:
            f.write(pack(image, a.vendor, a.module, a.version, a.hw_rev))
        print(f"{a.out}: {len(image)} bytes, crc32 {zlib.crc32(image) & 0xFFFFFFFF:08x}")
    else:
        with open(a.ulf, "rb") as f:
            info = parse(f.read())
        print(" ".join(f"{k}={v:#x}" if isinstance(v, int) and k != "size" else f"{k}={v}" for k, v in info.items()))


if __name__ == "__main__":
    main()
