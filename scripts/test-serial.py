#!/usr/bin/env python3
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
"""The four serial ports of a PC, which share two interrupts: all at once, one that nobody reads, settings, and the console on another port.

Needs make INTERACTIVE=1, the ext2_* programs of test-users.py and those in PROGRAMS below. usage: test-serial.py
"""
import importlib
import random
import select
import socket
import tempfile
import time
from pathlib import Path

users = importlib.import_module("test-users")
PROGRAMS = ["dd", "kill"]
FURTHER = (1, 2, 3)  # /dev/ttyS<n>
WAITS = 65536  # bytes of input that wait for a reader


def echo(ports, total, timeout=60):
    """Sends total bytes to each port, where a task sends them back; returns what is wrong"""
    sent = {n: random.Random(n).randbytes(total) for n in ports}
    todo, got = dict(sent), {n: b"" for n in ports}
    by_socket = {ports[n]: n for n in ports}
    end = time.monotonic() + timeout
    while any(len(got[n]) < total for n in ports) and time.monotonic() < end:
        # some of it on the way: neither end drops input for want of a reader
        ready = [ports[n] for n in ports if todo[n] and len(sent[n]) - len(todo[n]) - len(got[n]) < WAITS // 2]
        readable, writable, _ = select.select(list(by_socket), ready, [], 1)
        for s in readable:
            got[by_socket[s]] += s.recv(65536)
        for s in writable:
            n = by_socket[s]
            todo[n] = todo[n][s.send(todo[n][:512]):]
    return [f"ttyS{n}: {len(got[n])} of {total} bytes" for n in ports if got[n] != sent[n]]


def main():
    users.TOOLS += PROGRAMS
    with tempfile.TemporaryDirectory(dir="build") as work:
        listeners, machine = {}, []
        for n in FURTHER:
            path = f"{work}/ttyS{n}"
            listeners[n] = socket.socket(socket.AF_UNIX)
            listeners[n].bind(path)
            listeners[n].listen()
            machine += ["-serial", f"unix:{path}"]
        g = users.Guest(users.make_disk(Path(work) / "users", {"root": "secret-root"}), users.free_port(), [], machine)

        def expect(what, ok, detail=""):
            g.passed, g.failed = g.passed + bool(ok), g.failed + (not ok)
            if not ok:
                print(f"FAIL: {what} {detail}")

        try:
            ports = {n: listeners[n].accept()[0] for n in FURTHER}
            g.ready()
            early = random.Random(0).randbytes(WAITS + 1000)
            ports[1].sendall(early)
            end = time.monotonic() + 20
            while "dropped=1000" not in g.run("cat /dev/ttyS1ctl")[0] and time.monotonic() < end:
                time.sleep(1)
            g.check("cat /dev/ttyS1ctl", True, "dropped=1000")
            for n in FURTHER:
                g.check(f"ls /dev/ttyS{n}", True, f"ttyS{n}")
                g.run(f"cat -u < /dev/ttyS{n} > /dev/ttyS{n} &")
            back, end = b"", time.monotonic() + 20
            while len(back) < WAITS and time.monotonic() < end:
                if select.select([ports[1]], [], [], 1)[0]:
                    back += ports[1].recv(65536)
            expect("what came before its reader", back == early[:WAITS], f"{len(back)} bytes")
            wrong = echo(ports, 65536)
            expect("all ports at once", not wrong, wrong)

            g.run("dd if=/dev/zero of=/dev/ttyS1 bs=4096 count=1000 &")  # more than the sockets hold, and nobody reads it
            time.sleep(2)
            start = time.monotonic()
            g.check("echo alive", True, "alive")
            expect("console beside a port that stands still", time.monotonic() - start < 1, f"{time.monotonic() - start:.1f} s")
            wrong = echo({n: ports[n] for n in (2, 3)}, 16384)
            expect("ports beside one that stands still", not wrong, wrong)
            taken, end = 0, time.monotonic() + 60
            while taken < 4096000 and time.monotonic() < end:
                if select.select([ports[1]], [], [], 1)[0]:
                    taken += len(ports[1].recv(1 << 20))
            expect("what waited for the port", taken == 4096000, f"{taken} bytes")
            time.sleep(1)
            g.console.send(b"\r")  # the shell reports the end of dd
            g.console.receive()

            g.check("echo baud 9600 > /dev/ttyS1ctl && cat /dev/ttyS1ctl", True, "baud=9600 fmt=8n1")
            g.check("echo fmt 7e2 > /dev/ttyS1ctl && cat /dev/ttyS1ctl", True, "baud=9600 fmt=7e2")
            for bad in ("baud 100000", "baud 0", "fmt 9n1", "nonsense", "com 2"):
                g.check(f"echo {bad} > /dev/ttyS1ctl", False)
            g.check("cat /dev/ttyS1ctl", True, "baud=9600 fmt=7e2")
            g.check("echo com 7 > /dev/consctl", False)

            g.console.send(b"echo com 3 > /dev/consctl; echo moved$((6 * 7))\r")
            text, end = b"", time.monotonic() + 10
            while b"moved42" not in text and time.monotonic() < end:
                if select.select([ports[2]], [], [], 1)[0]:
                    text += ports[2].recv(4096)
            expect("the console on the third port", b"moved42" in text, text)
            ports[2].sendall(b"echo com 1 > /dev/consctl\r")
            g.console.receive()
            g.check("echo back", True, "back")
        finally:
            g.vm.kill()
        print(f"{g.passed} passed, {g.failed} failed")
        return 1 if g.failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
