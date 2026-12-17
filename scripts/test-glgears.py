#!/usr/bin/env python3
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
"""Boot the interactive x86_64 EFI image and check repeated GL clients over serial."""

import argparse
import os
from pathlib import Path
import re
import select
import shutil
import subprocess
import sys
import tempfile
import time


def prompt(proc, command=None):
    if command:
        proc.stdin.write((command + "\n").encode())
    deadline = time.monotonic() + 60
    output = bytearray()
    while b"krnl$ " not in output:
        remaining = deadline - time.monotonic()
        if remaining <= 0 or not select.select([proc.stdout], [], [], remaining)[0]:
            raise SystemExit(f"Timeout waiting for shell after {command or 'boot'}")
        data = os.read(proc.stdout.fileno(), 8192)
        if not data:
            raise SystemExit("QEMU exited before the shell prompt")
        sys.stdout.buffer.write(data)
        sys.stdout.buffer.flush()
        output.extend(data)
    if re.search(rb"exited \(code=[1-9]", output):
        raise SystemExit(f"Guest command failed after {command or 'boot'}")
    # The kernel can print the exit notification in the middle of a serial line.
    return re.sub(r"\[kern\] task #\d+ exited \(code=0\)\r?\n", "", output.decode(errors="replace"))


def check(proc, virgl):
    prompt(proc)
    # The shell can appear before the service manager publishes /proc/svc.
    for _ in range(20):
        out = prompt(proc, "echo start gpu-srv > /proc/svc")
        if "/proc/svc: no such file or directory" not in out:
            break
        time.sleep(0.1)
    else:
        raise SystemExit("Service manager did not publish /proc/svc")
    for _ in range(20):
        if "drv=" in prompt(proc, "cat /dev/fb0/ctl"):
            break
        time.sleep(0.1)
    else:
        raise SystemExit("gpu-srv did not start")

    driver = "virtio-virgl" if virgl else "boot-fb"
    demo = prompt(proc, "gldemo 2")
    if (f"[gldemo] drv={driver} " not in demo or
            not re.search(r"\[gldemo\] done rendered=2 ver=\d\.\d krnl-gl .* err=0\b", demo)):
        raise SystemExit(f"gldemo GLSL check failed on {driver}")

    info = prompt(proc, "glgears --info")
    if f"drv={driver} " not in info or f"hw3d={int(virgl)} " not in info or "[glgears] OpenGL " not in info:
        raise SystemExit(f"Expected GL context on {driver}")
    out = prompt(proc, "glgears --verify")
    poses = re.findall(r"\[glgears\] frame=(\d+) angle=(\d+) hash=([0-9a-f]{8}) ", out)
    if (f"drv={driver} " not in out or "[glgears] verify=PASS frames=3" not in out or
            [(i, angle) for i, angle, _ in poses] != [("0", "0"), ("1", "9"), ("2", "0")] or
            poses[0][2] != poses[2][2] or poses[0][2] == poses[1][2]):
        raise SystemExit(f"Reference frame check failed on {driver}")

    for args, frames, stress in [("--once", 1, 1), ("2 --stress 4 --vsync", 2, 4), ("600", 600, 1)]:
        out = prompt(proc, "glgears " + args)
        if (f"drv={driver} " not in out or f"stress={stress}" not in out or
                f"vsync_requested={int('--vsync' in args)} " not in out or
                (frames == 1 and "double=0 " not in out) or
                not re.search(rf"\[glgears\] done rendered={frames} .*submissions/frame=[1-9]\d*\.", out)):
            raise SystemExit(f"Failed glgears {args}")
    print(f"\nPASS glgears ({driver})")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--virgl", action="store_true", help="use virtio-vga-gl and offscreen SDL")
    args = parser.parse_args()
    image = Path(__file__).resolve().parents[1] / "build/x86_64-efi/esp/EFI/BOOT/BOOTX64.EFI"
    if not image.is_file():
        raise SystemExit(f"Build {image} first (see docs/glgears.md)")
    candidates = ["/usr/share/OVMF/OVMF_CODE_4M.fd", "/usr/share/qemu/edk2-x86_64-code.fd",
                  "/usr/share/OVMF/OVMF_CODE.fd"]
    firmware = os.getenv("OVMF") or next((f for f in candidates if Path(f).is_file()), None)
    if not firmware:
        raise SystemExit("Set OVMF to the x86_64 firmware code file")

    with tempfile.TemporaryDirectory() as esp:
        boot = Path(esp) / "EFI/BOOT"
        boot.mkdir(parents=True)
        shutil.copyfile(image, boot / image.name)
        cmd = ["qemu-system-x86_64", "-machine", "pc", "-smp", "2", "-m", "512M", "-no-reboot",
               "-serial", "stdio", "-monitor", "none",
               "-drive", f"if=pflash,format=raw,readonly=on,file={firmware}",
               "-drive", f"format=raw,file=fat:rw:{esp},if=ide"]
        env = os.environ.copy()
        if args.virgl:
            cmd += ["-display", "sdl,gl=on", "-vga", "none", "-device", "virtio-vga-gl"]
            env.update(SDL_VIDEODRIVER="offscreen", LIBGL_ALWAYS_SOFTWARE="1")
        else:
            cmd += ["-display", "none"]
        with subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT, bufsize=0, env=env) as proc:
            try:
                check(proc, args.virgl)
            finally:
                proc.terminate()
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    proc.kill()


if __name__ == "__main__":
    main()
