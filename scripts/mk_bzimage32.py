#!/usr/bin/env python3
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
"""Pack the flat 32-bit x86 kernel behind its Linux bzImage setup code, with the manifest that kexec checks."""
import struct
import sys
import zlib

MANIFEST = 0x80  # start.S: magic, end in memory, bytes of the payload, checksum


def main() -> None:
    if len(sys.argv) != 5:
        sys.exit(f"usage: {sys.argv[0]} <bzimage_setup.bin> <krnl.bin> <krnl.elf> <out.bzImage>")
    setup, flat, elf = (bytearray(open(path, "rb").read()) for path in sys.argv[1:4])
    entry = struct.unpack_from("<I", elf, 24)[0]
    magic, end, size, checksum = struct.unpack_from("<8sIII", flat, MANIFEST)
    if len(setup) != 0x600 or magic != b"KRNLFB32" or size or checksum or end < 0x100000 + len(flat):
        sys.exit("unexpected bzImage setup or kernel layout")
    struct.pack_into("<I", setup, 0x1F4, (len(flat) + 15) // 16)
    struct.pack_into("<I", setup, 0x214, entry)
    struct.pack_into("<I", flat, MANIFEST + 12, len(flat))
    struct.pack_into("<I", flat, MANIFEST + 16, zlib.adler32(flat, zlib.adler32(setup)))
    with open(sys.argv[4], "wb") as f:
        f.write(setup)
        f.write(flat)


if __name__ == "__main__":
    main()
