#!/usr/bin/env python3
# Run Allwinner SD host IDMA tests with disposable QEMU media and shared RAM
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only

from pathlib import Path
import os
import subprocess
import tempfile

with tempfile.TemporaryDirectory() as directory:
    binary = Path(directory) / "dma"
    ram = Path(directory) / "ram"
    image = Path(directory) / "sd.raw"
    subprocess.run([os.getenv("CXX", "c++"), "-std=c++20", "-Iinclude", "-Wall", "-Wextra", "-Werror",
                    Path(__file__).with_suffix(".cc"), "-o", binary], check=True)
    for blocks in (1 << 17, 1 << 23):
        with image.open("wb") as stream:
            stream.seek((blocks - 256) * 512)
            for sector in range(blocks - 256, blocks):
                stream.write(bytes((sector + i) & 255 for i in range(512)))
        args = ["qemu-system-aarch64", "-M", "orangepi-pc,memory-backend=ram", "-S",
                "-object", f"memory-backend-file,size=1G,mem-path={ram},share=on,id=ram",
                "-display", "none", "-serial", "none", "-monitor", "none", "-qtest", "stdio",
                "-qtest-log", os.devnull, "-drive", f"if=sd,format=raw,file={image}"]
        with subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE) as machine:
            try:
                subprocess.run([binary, str(blocks), ram], stdin=machine.stdout, stdout=machine.stdin,
                               check=True, timeout=15)
            finally:
                machine.terminate()
                machine.wait(timeout=5)
