#!/usr/bin/env python3
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
"""The time of a PC: from its clock at the boot, set by hand and by NTP, and still right after a restart.

Needs make INTERACTIVE=1, the ext2_* programs of test-users.py, and for NTP the right to use UDP port 123. usage: test-clock.py
"""
import importlib
import re
import socket
import struct
import tempfile
import threading
import time
from pathlib import Path

users = importlib.import_module("test-users")
START = 1804163696  # 2027-03-04 12:34:56 UTC
BY_HAND = 1893455999  # 2029-12-31 23:59:59 UTC, the next second changes every register
BY_NTP = 2240611200  # 2041-01-01, beyond the 32 bits of NTP and of a signed time
OFFSET = -3600


def answer(server, seconds):
    """Answers SNTP requests with a fixed time (RFC 4330)"""
    while True:
        request, client = server.recvfrom(512)
        reply = bytearray(48)
        reply[0], reply[1] = 0x24, 1  # version 4, server; stratum 1
        reply[24:32] = request[40:48]
        reply[40:44] = struct.pack(">I", (seconds + 2208988800) & 0xFFFFFFFF)
        server.sendto(reply, client)


def main():
    users.TOOLS += ["sleep"]
    with tempfile.TemporaryDirectory(dir="build") as work:
        disk = users.make_disk(Path(work) / "users", {"root": "secret-root"})
        machine = ["-rtc", "base=2027-03-04T12:34:56", "-action", "reboot=reset",
                   "-append", f"root=/dev/blk0 rshd.login rtc.offset={OFFSET}"]
        started = time.monotonic()
        g = users.Guest(disk, users.free_port(), [], machine)

        def expect(what, seconds, since):
            text, _ = g.run("cat /dev/rtc")
            found = re.search(r"epoch=(\d+) (\S+ \S+) UTC", text)
            late = int(found[1]) - seconds if found else None
            passed = time.monotonic() - since
            ok = found and -2 <= late - passed <= 2 and found[2] == time.strftime("%Y-%m-%d %H:%M:%S", time.gmtime(int(found[1])))
            g.passed, g.failed = g.passed + bool(ok), g.failed + (not ok)
            if not ok:
                print(f"FAIL: {what}: {text.strip()!r}, {late} s after the time set {passed:.1f} s ago")

        def restart():
            g.console.send(b"echo reboot > /dev/power\r")
            g.ready()

        try:
            g.ready()
            expect("the time at the boot", START + OFFSET, started)
            time.sleep(3)
            expect("the time goes on", START + OFFSET, started)

            g.check(f"echo epoch={BY_HAND} > /dev/rtc", True)
            started = time.monotonic()
            expect("set by hand", BY_HAND, started)
            for bad in ("epoch=", "noon", "epoch=253402300800"):
                g.check(f"echo {bad} > /dev/rtc", False)
            restart()
            expect("set by hand, after a restart", BY_HAND, started)

            server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                server.bind(("127.0.0.1", 123))
            except PermissionError:
                print("not tested: NTP, port 123 is not for this user")
            else:
                threading.Thread(target=answer, args=(server, BY_NTP), daemon=True).start()
                g.run("while ! test -e /dev/net/ntp; do sleep 1; done")
                g.run("echo 10.0.2.2 > /dev/net/ntp")
                started = time.monotonic()
                time.sleep(2)
                g.check("cat /dev/net/ntp", True, f"ntp={BY_NTP} synced")
                expect("set by NTP", BY_NTP, started)
                restart()
                expect("set by NTP, after a restart", BY_NTP, started)
        finally:
            g.vm.kill()
        print(f"{g.passed} passed, {g.failed} failed")
        return 1 if g.failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
