#!/usr/bin/env python3
# Assemble a bootable PINE A64+ microSD image
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only

"""Create a PINE A64+ microSD image without mounting filesystems."""

import argparse
from pathlib import Path
import shutil
import struct
import subprocess
import tempfile

SECTOR = 512
SPL_OFFSET = 16 * SECTOR
PARTITION_START = 2048
PARTITION_SECTORS = 128 * 1024


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("firmware", type=Path, help="u-boot-sunxi-with-spl.bin")
    parser.add_argument("fit", type=Path)
    parser.add_argument("boot_script", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()

    partition_offset = PARTITION_START * SECTOR
    firmware = args.firmware.read_bytes()
    if firmware[4:12] != b"eGON.BT0" or SPL_OFFSET + len(firmware) > partition_offset:
        parser.error("expected sunxi SPL and U-Boot fitting between sector 16 and the first partition")
    if args.fit.stat().st_size + args.boot_script.stat().st_size >= PARTITION_SECTORS * SECTOR:
        parser.error("boot files exceed the partition size")
    if args.output.exists() and not args.output.is_file():
        parser.error("output must be a regular image file")

    args.output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=args.output.parent) as work:
        partition = Path(work) / "fat.img"
        with partition.open("wb") as disk:
            disk.truncate(PARTITION_SECTORS * SECTOR)
        subprocess.run(["mkfs.fat", "--invariant", "-F", "32", "-n", "KRNL",
                        "-h", str(PARTITION_START), str(partition)], check=True)
        subprocess.run(["mcopy", "-i", str(partition), str(args.fit), "::/pine-a64-plus.itb"], check=True)
        subprocess.run(["mcopy", "-i", str(partition), str(args.boot_script), "::/boot.scr"], check=True)

        mbr = bytearray(SECTOR)
        struct.pack_into("<B3sB3sII", mbr, 446, 0x80, b"\xfe\xff\xff",
                         0x0C, b"\xfe\xff\xff", PARTITION_START, PARTITION_SECTORS)
        mbr[510:512] = b"\x55\xaa"
        image = Path(work) / "sd.img"
        with image.open("wb") as disk:
            disk.write(mbr)
            disk.seek(SPL_OFFSET)
            disk.write(firmware)
            disk.seek(partition_offset)
            with partition.open("rb") as fat:
                shutil.copyfileobj(fat, disk)
        image.replace(args.output)


if __name__ == "__main__":
    main()
