#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Exercise SDL on x86-64 krnl and sample an upstream renderer example."""

import argparse
import json
import os
from pathlib import Path
import select
import shutil
import socket
import subprocess
import sys
import tempfile
import time
import wave
from array import array


def prompt(proc, command=None):
    if command:
        proc.stdin.write((command + "\n").encode())
    output = bytearray()
    deadline = time.monotonic() + 45
    while b"krnl$ " not in output:
        remaining = deadline - time.monotonic()
        if remaining <= 0 or not select.select([proc.stdout], [], [], remaining)[0]:
            raise SystemExit(f"Timeout after {command or 'boot'}")
        data = os.read(proc.stdout.fileno(), 8192)
        if not data:
            raise SystemExit("QEMU exited before the shell prompt")
        sys.stdout.buffer.write(data)
        sys.stdout.buffer.flush()
        output.extend(data)
    return output


def qmp(stream, command, **args):
    stream.write(json.dumps({"execute": command, "arguments": args}).encode() + b"\n")
    while True:
        result = json.loads(stream.readline())
        if "error" in result:
            raise SystemExit(result["error"])
        if "return" in result:
            return


def check(proc, directory, api):
    prompt(proc)
    for service in ("gpu", "hid", "snd"):
        prompt(proc, f"svc start {service}-srv")
        time.sleep(0.35)
    if f"[{api}] PASS".encode() not in prompt(proc, f"/boot/{api}smoke"):
        raise SystemExit(f"{api} smoke test failed")

    # The unmodified examples run until interrupted. Sample the actual scanout.
    example = {"sdl12": "sdl12gray", "sdl2": "sdl2chess", "sdl3": "sdl3clear"}[api]
    with socket.socket(socket.AF_UNIX) as sock:
        sock.settimeout(10)
        sock.connect(str(directory / "monitor"))
        with sock.makefile("rwb", buffering=0) as stream:
            json.loads(stream.readline())
            qmp(stream, "qmp_capabilities")
            path = directory / "frame.ppm"
            if api == "sdl3":
                # Moving a 320x240 surface to (-80, 40) clears the old area
                # and moves its marker from (100, 60) to (20, 100).
                qmp(stream, "screendump", filename=str(path))
                _, size, _, pixels = path.read_bytes().split(b"\n", 3)
                width = int(size.split()[0])
                for x, y, rgb in ((32, 112, (220, 50, 60)), (160, 200, (40, 120, 200)), (280, 200, (0, 0, 0))):
                    off = 3 * (y * width + x)
                    if pixels[off:off + 3] != bytes(rgb):
                        raise SystemExit(f"Unexpected SDL3 pixel at {(x, y)}: {pixels[off:off+3].hex()}")
                print("PASS SDL3 window movement and clipping")
            proc.stdin.write(f"/boot/{example}\n".encode())
            colors = set()
            for _ in range(30):
                time.sleep(0.25)
                qmp(stream, "screendump", filename=str(path))
                magic, size, depth, pixels = path.read_bytes().split(b"\n", 3)
                width, height = map(int, size.split())
                if magic != b"P6" or depth != b"255" or width < 640 or height < 480:
                    raise SystemExit("Unexpected QEMU framebuffer format")
                if api == "sdl12":
                    # graywin sets a reversed 8-bit palette and fills by scanline.
                    def gray(x, y):
                        offset = 3 * (y * width + x)
                        return pixels[offset:offset + 3] == bytes([255 - y * 255 // 480]) * 3

                    if all(gray(x, y) for y in range(15, 480, 30) for x in (50, 320, 590)):
                        print("\nPASS SDL 1.2 upstream graywin")
                        return
                    continue
                if api == "sdl2":
                    # Check the centre of all 64 squares in testdrawchessboard.
                    def square(row, col):
                        offset = 3 * ((30 + row * 60) * width + 40 + col * 80)
                        return pixels[offset:offset + 3]

                    if all(square(r, c) == bytes([255 * ((r + c) % 2)]) * 3
                           for r in range(8) for c in range(8)):
                        print("\nPASS SDL2 upstream chessboard")
                        return
                    continue
                samples = set()
                for x, y in ((80, 60), (550, 70), (370, 280), (540, 410)):
                    offset = 3 * (y * width + x)
                    samples.add(pixels[offset:offset + 3])
                if len(samples) == 1:
                    rgb = samples.pop()
                    if max(rgb) - min(rgb) > 100 and 375 <= sum(rgb) <= 390:
                        colors.add(rgb)
                if len(colors) >= 2:
                    print("\nPASS SDL3 upstream clear", sorted(c.hex() for c in colors))
                    return
            raise SystemExit("Unexpected upstream renderer output")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--api", choices=("sdl12", "sdl2", "sdl3"), default="sdl3")
    api = parser.parse_args().api
    root = Path(__file__).resolve().parents[1]
    image = root / f"build/x86_64-efi-{api}/esp/EFI/BOOT/BOOTX64.EFI"
    candidates = ["/usr/share/OVMF/OVMF_CODE_4M.fd", "/usr/share/qemu/edk2-x86_64-code.fd",
                  "/usr/share/OVMF/OVMF_CODE.fd"]
    firmware = os.getenv("OVMF") or next((f for f in candidates if Path(f).is_file()), None)
    if not firmware:
        raise SystemExit("Set OVMF to the x86_64 firmware code file")
    with tempfile.TemporaryDirectory() as tmp:
        directory = Path(tmp)
        esp = directory / "esp"
        boot = esp / "EFI/BOOT"
        boot.mkdir(parents=True)
        shutil.copyfile(image, boot / image.name)
        cmd = ["qemu-system-x86_64", "-machine", "pc", "-smp", "2", "-m", "256M",
               "-display", "none", "-monitor", "none", "-serial", "stdio", "-no-reboot",
               "-qmp", f"unix:{directory}/monitor,server=on,wait=off",
               "-audiodev", f"wav,id=snd,path={directory}/audio.wav", "-device", "intel-hda", "-device", "hda-output,audiodev=snd",
               "-drive", f"if=pflash,format=raw,readonly=on,file={firmware}",
               "-drive", f"format=raw,file=fat:rw:{esp},if=ide"]
        with subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT, bufsize=0) as proc:
            try:
                check(proc, directory, api)
            finally:
                proc.terminate()
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    proc.kill()

        with wave.open(str(directory / "audio.wav"), "rb") as wav:
            if wav.getsampwidth() != 2:
                raise SystemExit("Expected 16-bit PCM")
            samples = array("h", wav.readframes(wav.getnframes()))
            if sys.byteorder != "little":
                samples.byteswap()
            if not samples or min(samples) > -500 or max(samples) < 500:
                raise SystemExit("Missing audio signal in QEMU capture")
            label = "SDL 1.2" if api == "sdl12" else api.upper()
            print(f"PASS {label} HDA playback", wav.getnframes(), "frames")


if __name__ == "__main__":
    main()
