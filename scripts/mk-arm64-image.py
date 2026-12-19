#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Seal the krnl manifest following the ARM64 Image header."""
from pathlib import Path
import struct
import sys
import zlib

image = bytearray(Path(sys.argv[1]).read_bytes())
if image[64:72] != b"KRNLFB01" or any(image[72:80]):
    raise ValueError("missing ARM64 reboot manifest")
struct.pack_into("<I", image, 72, len(image))
struct.pack_into("<I", image, 76, zlib.adler32(image))
Path(sys.argv[2]).write_bytes(image)
