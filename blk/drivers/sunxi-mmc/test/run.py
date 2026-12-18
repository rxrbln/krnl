#!/usr/bin/env python3
# Exercise the sunxi SD driver on disposable SDSC and SDHC media
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only

from pathlib import Path
import os
import subprocess
import tempfile

with tempfile.TemporaryDirectory() as directory:
    binary = Path(directory) / "qtest"
    subprocess.run([os.getenv("CXX", "c++"), "-std=c++20", "-Iinclude", "-Wall", "-Wextra", "-Werror",
                    Path(__file__).with_name("qtest.cc"), "-o", binary], check=True)
    for blocks in (0, 1 << 17, 1 << 23):
        args = ["qemu-system-aarch64", "-M", "orangepi-pc", "-S", "-display", "none", "-serial", "none",
                "-monitor", "none", "-qtest", "stdio", "-qtest-log", os.devnull]
        if blocks:
            image = Path(directory) / "sd.raw"
            with image.open("wb") as stream:
                stream.truncate(blocks * 512)
                for sector in (1, blocks - 1):
                    stream.seek(sector * 512)
                    stream.write(bytes((sector + i) & 255 for i in range(512)))
            args += ["-drive", f"if=sd,format=raw,file={image}"]
        with subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE) as machine:
            try:
                subprocess.run([binary, str(blocks)], stdin=machine.stdout, stdout=machine.stdin, check=True, timeout=15)
            finally:
                machine.terminate()
                machine.wait(timeout=5)
