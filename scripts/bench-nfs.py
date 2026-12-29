#!/usr/bin/env python3
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
"""Run after the same build as test-nfs.py, with build/x86_64/user/ext2_nfsbench.elf."""
import importlib
from pathlib import Path
import re
import statistics
import tempfile

nfs = importlib.import_module("test-nfs")
users = nfs.users


def benchmark(g):
    out, status = g.run("nfsbench --overwrite-disposable-file", 240)
    print(out)
    print(g.run("cat /nfs/ctl")[0])
    samples = re.findall(r"sample (\d+) (\d+) (\d+) (\d+) (\d+)", out)
    if status or len(samples) != 12:
        raise RuntimeError(f"nfsbench failed ({status})")
    for block, depth in sorted({row[:2] for row in samples}):
        rows = [row for row in samples if row[:2] == (block, depth) and row[2] != "0"]
        rates = [round(4e6 / statistics.median(int(row[i]) for row in rows), 2) for i in (3, 4)]
        print(block, depth, "median MiB/s write read", *rates)


def main():
    users.TOOLS += nfs.PROGRAMS + ["nfsbench"]
    with tempfile.TemporaryDirectory(dir="build") as work:
        port = users.free_port()
        disk = users.make_disk(Path(work) / "users", {"root": "secret-root"}, "96M")
        server = nfs.start_server(Path(work), port)
        g = None
        try:
            g = users.Guest(disk, users.free_port())
            g.ready()
            g.check(f"echo start nfs-srv > /proc/svc; sleep 2; echo mount 10.0.2.2 {port} /export > /nfs/ctl && sleep 1; cat /nfs/ctl", True, "mounted=1")
            if g.failed:
                raise RuntimeError("mount failed")
            g.check("echo ready > /nfs/bench.data", True)
            if g.failed:
                raise RuntimeError("server warmup failed")
            benchmark(g)
        finally:
            for vm in (server, g and g.vm):
                if vm:
                    vm.kill()
                    vm.wait()


if __name__ == "__main__":
    main()
