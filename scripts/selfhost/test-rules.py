#!/usr/bin/env python3
"""Detect source and product drift between the native and Linux x86-64 builds."""
# SPDX-License-Identifier: GPL-2.0-only
from collections import Counter
from pathlib import Path
import os
import shlex
import subprocess


def inventory(command):
    output = subprocess.check_output(command, text=True)
    files = Counter()
    for line in output.splitlines():
        if line.startswith("rm -rf build/x86_64/test-disk.img "):
            break
        if line.startswith("rm -f ") and " && " in line:
            line = line.split(" && ", 1)[1]
        if line.startswith("cp build/x86_64/user/"):
            files[shlex.split(line)[-1]] += 1
        if not line.startswith("rivr/build/rivr ") or line.startswith("rivr/build/rivr nm "):
            continue
        args = shlex.split(line)
        if "-c" in args:
            source = args[args.index("-c") + 1]
            # The host builds a second copy for compressed EFI modules.
            if not args[-1].endswith("/boot_mods_zst.o"):
                files[source] += 1
        elif args[1] == "ar":
            files[args[3]] += 1
        elif args[1] != "strip" and "-o" in args:
            files[args[args.index("-o") + 1]] += 1
        elif args[1] == "ld":
            files[next(arg[5:] for arg in args if arg.startswith("/out:"))] += 1
    return files


def main():
    os.chdir(Path(__file__).resolve().parents[2])
    disk = "build/x86_64/test-disk.img"
    host = inventory(["rivr/scripts/krnl-x86-64.sh", "-B", "-n", "-j1", "INTERACTIVE=1",
                      "DISK_IMG=" + disk, "all", disk])
    for tool in ("mkbz", "sparse"):
        host[f"scripts/selfhost/{tool}.cc"] += 1
        host[f"build/x86_64/user/{tool}.elf"] += 1
    native = inventory(["rivr/build/tools/make", "-B", "-n", "-j2", "-f",
                        "scripts/selfhost/system.mk", "B=build/x86_64", "CC=rivr/build/rivr", "world"])
    if native != host:
        raise SystemExit(f"missing from native: {host - native}\nextra in native: {native - host}")
    print("Native and host source and product inventories match")


if __name__ == "__main__":
    main()
