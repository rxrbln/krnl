#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check dmesg from the VGA console of an interactive x86_64 bzImage."""
import argparse
from pathlib import Path
import socket
import subprocess
import tempfile
import time


def test(image, work):
    monitor = work / "monitor"
    vga = work / "screen"
    args = ["qemu-system-x86_64", "-machine", "q35", "-m", "512M", "-smp", "2",
            "-display", "none", "-serial", "none", "-nic", "none", "-no-reboot",
            "-monitor", f"unix:{monitor},server=on,wait=off", "-kernel", image,
            "-append", "console=vga rshd.disable"]
    with subprocess.Popen(args) as vm, socket.socket(socket.AF_UNIX) as sock:
        try:
            deadline = time.monotonic() + 10
            while not monitor.exists() and time.monotonic() < deadline:
                time.sleep(.05)
            sock.settimeout(5)
            sock.connect(str(monitor))

            def command(text):
                if text:
                    sock.sendall(text.encode() + b"\n")
                reply = b""
                while not reply.endswith(b"(qemu) "):
                    chunk = sock.recv(4096)
                    if not chunk:
                        raise RuntimeError("QEMU monitor closed")
                    reply += chunk

            def screen_until(marker):
                deadline = time.monotonic() + 20
                while time.monotonic() < deadline:
                    command(f'pmemsave 0xb8000 4000 "{vga}"')
                    cells = vga.read_bytes()[::2].decode("ascii", "replace")
                    lines = [cells[i:i+80].rstrip() for i in range(0, 2000, 80)]
                    if any(line == marker or (marker == "$" and "$" in line) for line in lines):
                        return lines
                    time.sleep(.15)
                raise RuntimeError(f"Missing {marker!r}: " + "\n".join(lines))

            def type_line(line):
                keys = {" ": "spc", "|": "shift-backslash", "_": "shift-minus"}
                for ch in line:
                    command(f"sendkey {keys.get(ch, ch)} 30")
                    time.sleep(.06)
                command("sendkey ret 30")
                time.sleep(.2)

            command("")
            screen_until("$")
            type_line("dmesg")
            type_line("echo dmesgdone")
            screen_until("dmesgdone")
            for i in range(2):
                type_line("dmesg | grep online_cpus")
                marker = f"done{i}"
                type_line(f"echo {marker}")
                lines = screen_until(marker)
                start = max((j for j, line in enumerate(lines) if "grep online_cpus" in line), default=-1)
                if start < 0 or sum("online_cpus=" in line for line in lines[start + 1:]) != 1:
                    raise RuntimeError("Missing or duplicated CPU log: " + "\n".join(lines))
        finally:
            vm.terminate()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("image", nargs="?", default="build/x86_64-efi/krnl.bzImage")
    with tempfile.TemporaryDirectory() as tmp:
        test(parser.parse_args().image, Path(tmp))
    print("PASS dmesg")
