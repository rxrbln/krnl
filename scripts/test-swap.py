#!/usr/bin/env python3
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
"""Swap on disks of their own: a mkswap area keeps its header while pages go out and come in, a raw area its first page, the
kernel refuses a file system without a swap header, and a program that fills memory and swap ends without a lockup.

Builds what it needs (make INTERACTIVE=1, as test-users.py); needs mkswap and mke2fs on the host. scripts/test.sh runs it.
usage: test-swap.py
"""
import importlib
import re
import subprocess
import sys
import tempfile
from pathlib import Path

users = importlib.import_module("test-users")
PROGRAMS = ["swapon", "swapoff", "swaptest", "oomtest", "sleep"]
SWAP_MIB = 40
PAGE0 = b"krnl swap test: page 0 stays\n" * 141  # 4089 bytes


def body(g, line, timeout=60):
    """Output with the kernel log lines, which the console takes out of command()'s output"""
    _, text = g.console.command(line, timeout)
    return text.decode(errors="replace")


def expect(g, what, text, *patterns):
    joined = re.sub(r"\[kern\][^\n]*\n", "", text)  # a line of the kernel's log can part one of a program
    for pattern in patterns:
        good = re.search(pattern, text) is not None or re.search(pattern, joined) is not None
        g.passed += good
        g.failed += not good
        if not good:
            print(f"FAIL: {what}: no {pattern!r} in {text[-1500:]!r}")


def page0(image, patch=None):
    with image.open("r+b") as f:
        old = f.read(4096)
        if patch:
            f.seek(0)
            f.write(patch(bytearray(old)))
            f.flush()
    return old


def noswap_shell(g):
    """A shell whose pages stay in memory: the console session goes on when an area and its pages are lost"""
    g.console.send(b"exec usertest noswap /bin/sh\r")  # exec keeps kCapSuper, which kSpawnNoSwap and /proc/svc need
    started = re.search(rb"spawned task #(\d+) \(sh\)", g.console.receive(15, b"\r$ \x1b[K"))
    g.console.send(b"PS1='krnl-test$ '; export PATH=/bin:/boot\r")
    g.console.receive()
    g.check(f"cat /proc/{started.group(1).decode() if started else 'none'}/status", True, " noswap")


def check(g, line, ok, expected, timeout, kills=False):
    if kills:  # the console takes a kill in the log for a failure
        g.console.send(line.encode() + b"\r")
        out, status = g.console.receive(timeout).decode(errors="replace"), g.console.status()
    else:
        out, status = g.run(line, timeout)
    good = (status == 0) == ok and expected in out
    g.passed += good
    g.failed += not good
    if not good:
        print(f"FAIL: {line}\n  expected {'success' if ok else 'failure'} {expected!r}, got status {status}: {out.strip()[-600:]!r}")
    return out


def main():
    users.TOOLS += [name for name in PROGRAMS if name not in users.TOOLS]
    subprocess.run(["make", "--no-print-directory", "-j4", "ARCH=x86_64", "INTERACTIVE=1", "all"] +
                   [f"build/x86_64/user/ext2_{name}.elf" for name in users.TOOLS], check=True, stdout=subprocess.DEVNULL)
    with tempfile.TemporaryDirectory(dir=Path("tmp").resolve() if Path("tmp").is_dir() else Path("build").resolve()) as tmp:
        work = Path(tmp)
        swap, ext2, raw = work / "swap.img", work / "ext2.img", work / "raw.img"
        for image in (swap, raw):
            image.write_bytes(b"")
            image.open("r+b").truncate(SWAP_MIB << 20)
        subprocess.run([users.tool("mkswap"), "-q", swap], check=True)
        header = swap.read_bytes()[:4096]
        with raw.open("r+b") as f:
            f.write(PAGE0)
        subprocess.run([users.tool("mke2fs"), "-q", "-t", "ext2", "-F", ext2, "8M"], check=True)
        ext2_before = ext2.read_bytes()[:4096]
        g = users.Guest(users.make_disk(work / "users", {"root": "secret-root"}), users.free_port(), [swap, ext2, raw], ["-m", "64M"])
        try:
            g.ready()
            check(g, "oomtest", True, "oomtest: PASS", 180, kills=True)  # without swap first
            g.check("swapon /dev/blk2", False, "/dev/blk2 has an ext2, ext3 or ext4 file system and no swap header")
            g.check("swapon /dev/blk2 4M", False, "no swap header")
            g.check("swaptest /dev/blk2", False, "kSwapOn(/dev/blk2) failed (err=-9)")  # the kernel's check, without the tool
            for device, size in (("/dev/blk1", ""), ("/dev/blk3", f" {SWAP_MIB}M")):
                g.check(f"swapon {device}{size} && cat /proc/swaps", True, device)
                out = check(g, f"swaptest {device} on", True, "swaptest: PASS!", 120)
                found = re.search(r"after verify: .* swap_out=(\d+)", out)
                good = bool(found) and int(found.group(1)) > 0
                g.passed += good
                g.failed += not good
                if not good:
                    print(f"FAIL: no page went out to {device}: {out[-600:]!r}")
                for line in re.findall(r"swaptest: after (?:write|verify): .*", out):
                    print(f"{device}: {line}")
                own = re.search(r"swaptest: own status: .* swapped=(\d+)( noswap)?", out)  # a program is swapped
                good = bool(own) and int(own.group(1)) > 0 and not own.group(2)
                g.passed += good
                g.failed += not good
                if not good:
                    print(f"FAIL: swaptest itself was not swapped: {out[-400:]!r}")
            # after the pressure: init, blk-srv, devmgr and ext2-srv (pids 0, 2, 5, 9) have nothing in swap and never will
            out, _ = g.run("cat /proc/0/status /proc/2/status /proc/5/status /proc/9/status")
            rows = [re.search(r"name=(\S+) .* swapped=(\d+)( noswap)?", one) for one in re.split(r"(?=pid=)", out) if "name=" in one]
            rows = [row.groups() for row in rows if row]
            good = len(rows) == 4 and all(n == "0" and flag for _, n, flag in rows)
            g.passed += good
            g.failed += not good
            if not good:
                print(f"FAIL: the swap chain is not exempt: {out.strip()!r}")
            # programs start while swaptest holds most of memory: exec waits for pages instead of failing
            g.check("swapon /dev/blk1", True)
            g.run("swaptest /dev/blk1 hold 30 > /tmp/h.log &")
            g.run("sleep 4")
            for i in range(10):
                g.check("sleep 2; cat /proc/meminfo", True, "swap_out=")
            out = g.run("wait; cat /tmp/h.log", 120)[0]
            for expected in ("holding for 30 s", "swaptest: PASS!"):
                good = expected in out
                g.passed += good
                g.failed += not good
                if not good:
                    print(f"FAIL: programs beside a held memory: no {expected!r} in {out[-400:]!r}")
            # swap fills up: the program that touches more than memory and swap ends, the system goes on
            g.check("swapon /dev/blk3 8M", True)
            check(g, "oomtest", True, "oomtest: PASS", 180, kills=True)
            g.check("swapoff /dev/blk3 && echo alive", True, "alive")
            # A page-in finds no free page: the task waits for memory, the slot stays. This shell and a holder go on,
            # the holder's pages come back as they went out.
            for _ in range(5): # whoever needs a page then ends, that can be the process that counts
                g.check("swapon /dev/blk3 2M", True)
                g.run("oomtest keep 256 16 > /tmp/k.log &")
                g.console.send(b"oomtest many 64 8; wait; cat /tmp/k.log; swapoff /dev/blk3 && echo off\r")
                try:
                    out = g.console.receive(150).decode(errors="replace")
                except TimeoutError as e:
                    out = str(e)
                if "oomtest: many:" in out:
                    break
            expect(g, "page-in without memory", out, r"oomtest: many: \d+ of 64 started, [1-9]\d* killed",
                   r"oomtest: keep: PASS .* swapped up to [1-9]\d* pages", r"\noff\n")
            print(f"page-in without memory: {len(re.findall('no free page for a page-in', out))} waits")
            good = "page lost" not in out and "is lost" not in out
            g.passed += good
            g.failed += not good
            if not good:
                print(f"FAIL: page-in without memory: a page was taken for lost: {out[-1500:]!r}")
            g.run("sync")

            # From here on the area goes away, and the programs with pages in it wait or end, also login and the shell of
            # the console: the commands go on in a shell that has nothing in swap.
            noswap_shell(g)

            # Its server ends under memory pressure: the area is detached and goes on with the next blk-srv, which
            # init starts; swaptest's pages come back
            g.check("swapon /dev/blk1", True)
            g.run("swaptest /dev/blk1 hold 10 > /tmp/r.log &")
            out = body(g, "sleep 4; echo kill blk-srv > /proc/svc; sleep 3; echo kill blk-srv > /proc/svc; sleep 4; cat /proc/swaps", 60)
            out += body(g, "wait; cat /tmp/r.log", 120)
            expect(g, "reattach", out, r"swap: /dev/blk1 detached", r"swap: /dev/blk1 reattached after \d+ ms",
                   r"\[init\] swap: /dev/blk1 goes on with its new server", r"swaptest: PASS!")

            # Another UUID: refused, the area stays detached; the right header again: reattached, nothing lost
            g.check("swapon /dev/blk1", True)  # swaptest ends with swapoff
            g.run("swaptest /dev/blk1 hold 16 > /tmp/u.log &")
            out = body(g, "sleep 4", 30)
            header0 = page0(swap, lambda b: b[:1036] + bytes([b[1036] ^ 0xFF]) + b[1037:])
            out += body(g, "echo restart blk-srv > /proc/svc; sleep 3; cat /proc/swaps", 60)
            page0(swap, lambda b: header0)
            out += body(g, "echo restart blk-srv > /proc/svc; sleep 3; cat /proc/swaps", 60)
            out += body(g, "wait; cat /tmp/u.log", 120)
            expect(g, "another UUID", out, r"refused to reattach /dev/blk1: its swap header has another UUID or size",
                   r"/dev/blk1\t.*\tdetached", r"swap: /dev/blk1 reattached", r"swaptest: PASS!")

            # Another size and a deadline of 2 s: refused, the page-in waits 2 s, then the task faults; the area
            # goes on once the header is right again
            g.check("swapon -w 2000", True)
            g.check("swapon /dev/blk1", True)  # swaptest ends with swapoff
            g.run("swaptest /dev/blk1 hold 6 > /tmp/s.log &")
            out = body(g, "sleep 4", 30)
            page0(swap, lambda b: b[:1028] + (int.from_bytes(b[1028:1032], "little") - 1).to_bytes(4, "little") + b[1032:])
            out += body(g, "echo restart blk-srv > /proc/svc; wait; cat /tmp/s.log", 120)
            page0(swap, lambda b: header0)
            out += body(g, "echo restart blk-srv > /proc/svc; sleep 3; swapon -w 30000; swapoff /dev/blk1; cat /proc/swaps", 60)
            expect(g, "another size, deadline", out, r"refused to reattach /dev/blk1",
                   r"task #\d+ waited 2000 ms for a page of the detached /dev/blk1, it faults",
                   r"swapped-out page lost: killing task #\d+ \(swaptest\)", r"swap: /dev/blk1 reattached")

            # An area without a header ends with its server; a new swapon of it never resolves the old entries. Its
            # lost pages end their programs.
            g.run("swapon /dev/blk3 40M && swaptest /dev/blk3 hold 12 > /tmp/g.log &")
            out = body(g, "sleep 4; echo kill blk-srv > /proc/svc; sleep 3; swapon /dev/blk3 40M", 60)
            out += body(g, "swaptest /dev/blk3 hold 14 > /tmp/g2.log & wait; cat /tmp/g.log /tmp/g2.log; swapoff /dev/blk3", 120)
            expect(g, "old entries", out, r"own status: .* swapped=[1-9]\d*\n", r"swap: /dev/blk3 is gone, \d+ swapped-out pages are lost",
                   r"swapped-out page lost: killing task #\d+ \(swaptest\)", r"swaptest: PASS!")
            # Last: a writer beside the kernel overwrites the slots, also those of login, whose pages are lost then,
            # not loaded
            g.check("swapon /dev/blk1", True)
            g.console.send(b"swaptest /dev/blk1 lose\r")
            try:
                out = g.console.receive(120).decode(errors="replace")
            except RuntimeError:
                out = g.console.pending.decode(errors="replace")
            for expected in ("is not what went out", "swapped-out page lost: killing task"):
                good = expected in out
                g.passed += good
                g.failed += not good
                if not good:
                    print(f"FAIL: overwritten slots: no {expected!r} in {out[-800:]!r}")
        finally:
            g.vm.terminate()
            g.vm.wait(timeout=10)
        for what, good in (("the mkswap header", swap.read_bytes()[:4096] == header),
                           ("page 0 of the raw area", raw.read_bytes()[:len(PAGE0)] == PAGE0),
                           ("the ext2 volume", ext2.read_bytes()[:4096] == ext2_before)):
            g.passed += good
            g.failed += not good
            if not good:
                print(f"FAIL: {what} was overwritten")
    print(f"test-swap: {g.passed} passed, {g.failed} failed")
    return 1 if g.failed else 0


if __name__ == "__main__":
    sys.exit(main())
