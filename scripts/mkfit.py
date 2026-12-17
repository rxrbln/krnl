#!/usr/bin/env python3
# Pack a flat kernel binary into a U-Boot FIT image for VisionFive 2 via dtc
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
import os
import subprocess
import sys
import tempfile

TEMPLATE = os.environ.get("FIT_TEMPLATE") or os.path.join(os.path.dirname(os.path.abspath(__file__)), "vf2.its.in")


def parse_addr(text: str) -> int:
    try:
        value = int(text, 0)
    except ValueError:
        sys.exit(f"invalid address: {text}")
    if not 0 <= value <= 0xFFFFFFFF:
        sys.exit(f"address out of 32-bit range: {text}")
    return value


def main() -> None:
    if len(sys.argv) not in (5, 6):
        sys.exit(f"usage: {sys.argv[0]} <kernel.bin> <load_addr> <fdt.dtb> <out.itb> [out.its]")
    kernel_path = os.path.abspath(sys.argv[1])
    load_addr = parse_addr(sys.argv[2])
    fdt_load = parse_addr(os.environ.get("FIT_FDT_LOAD_ADDR", "0x46000000"))
    fdt_path = os.path.abspath(sys.argv[3])
    out_path = sys.argv[4]
    its_path = sys.argv[5] if len(sys.argv) == 6 else None

    if not os.path.isfile(kernel_path):
        sys.exit(f"kernel binary not found: {kernel_path}")
    if not os.path.isfile(fdt_path):
        sys.exit(f"device tree not found: {fdt_path}")

    try:
        with open(TEMPLATE, "r", encoding="utf-8") as f:
            its = f.read()
    except OSError as e:
        sys.exit(f"cannot read template {TEMPLATE}: {e}")

    addr = f"0x{load_addr:x}"
    fdt_addr = f"0x{fdt_load:x}"
    its = its.replace("@KERNEL@", kernel_path)
    its = its.replace("@LOAD@", addr)
    its = its.replace("@ENTRY@", addr)
    its = its.replace("@FDT@", fdt_path)
    its = its.replace("@FDT_LOAD@", fdt_addr)

    temp_its = None
    if its_path is None:
        fd, temp_its = tempfile.mkstemp(suffix=".its", prefix="krnl-vf2-")
        os.close(fd)
        its_path = temp_its
    else:
        its_dir = os.path.dirname(os.path.abspath(its_path))
        os.makedirs(its_dir, exist_ok=True)

    try:
        with open(its_path, "w", encoding="utf-8") as f:
            f.write(its)
        os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
        subprocess.run(
            ["dtc", "-I", "dts", "-O", "dtb", "-o", out_path, its_path],
            check=True,
        )
    finally:
        if temp_its is not None:
            try:
                os.unlink(temp_its)
            except OSError:
                pass

    size = os.path.getsize(out_path)
    print(f"FIT image: {out_path} ({size} bytes, load/entry {addr}, fdt {fdt_load:#x})")


if __name__ == "__main__":
    main()
