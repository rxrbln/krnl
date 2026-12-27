#!/usr/bin/env python3
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
"""Check the staged tools and exercise both krnl root layouts on disposable disks."""

import filecmp
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
from contextlib import contextmanager

from rivr_console import RivrConsole
from rivr_cases import KNOWN, check_commands


@contextmanager
def fixture(directory, name, *args):
    port = directory / (name + ".port")
    with subprocess.Popen([directory.parent / name, port, *args]) as server:
        try:
            for _ in range(100):
                if server.poll() is not None:
                    raise RuntimeError(f"{name} exited during startup")
                if port.exists() and (value := port.read_text().strip()):
                    yield int(value)
                    return
                time.sleep(.05)
            raise TimeoutError(f"{name} failed to start")
        finally:
            server.terminate()


def boot(command, prefix, suites, results, binaries, http):
    disk_root = not prefix
    cmdline = "root=/dev/blk0p2" if disk_root else ""
    with subprocess.Popen([*command, "CMDLINE=" + cmdline, "run"], stdin=subprocess.PIPE,
                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT, start_new_session=True) as guest:
        try:
            console = RivrConsole(guest)
            if not disk_root:
                console.mount_disk("/dev/blk0p2")
            tests = prefix + "/etc/rivr-tests"
            console.command(f"export PATH={tests}:{prefix}/bin:/boot; export TMPDIR={prefix}/tmp")
            listing = f'for t in $(cat {tests}/commands); do test -x "{prefix}/bin/$t" || echo "missing $t"; done'
            output, _ = console.command(listing, 45)
            if console.status() or b"missing " in output:
                raise RuntimeError(f"guest inventory failed: {output[-1000:]!r}")
            for script, (args, names) in suites.items():
                output, _ = console.command(f"sh {tests}/{script.name} {args}".rstrip(), 60)
                passed = console.status() == 0 and b"ok" in output.splitlines()
                print(prefix + "/bin", script.name, "pass" if passed else "FAIL", flush=True)
                if not passed:
                    print(output.decode(errors="replace"), flush=True)
                for name in names:
                    if not passed:
                        results[name] = "FAIL"
                    else:
                        results.setdefault(name, "pass")
            check_commands(console, prefix, binaries, results, http)
        finally:
            if guest.poll() is None:
                os.killpg(guest.pid, signal.SIGTERM)


def main(build, aliases, command):
    tools = Path("rivr/tests/tools")
    names = sorted(p.stem for p in tools.glob("*.rv"))
    staged = build / "image/ext2root"
    report = build / "rivr-tools.md"
    layouts = {"": {}, "/ext2": {}}
    suites = {}
    rows = {}
    for name in names:
        binary = name + "-rivr" if name in aliases else name
        elf = build / "user" / f"ext2_{binary}.elf"
        path = staged / "bin" / binary
        installed = elf.is_file() and os.access(path, os.X_OK) and filecmp.cmp(elf, path, shallow=False)
        rows[name] = (elf.is_file(), binary if installed else "missing")
    manifest = (staged / "etc/rivr-tests/commands").read_text().splitlines()
    if not names or sorted(manifest) != sorted(binary for _, binary in rows.values()):
        raise RuntimeError("missing or stale staged binaries: " + str([n for n in rows if rows[n][1] == "missing"]))
    with tempfile.TemporaryDirectory(dir=build) as d, fixture(Path(d), "dns-server") as dns, \
            fixture(Path(d), "http-server", "/dev/null") as http:
        args = {"krnl-legacy": f"10.0.2.2 {dns}", "krnl-extra": f"http://10.0.2.2:{http}"}
        for script in sorted(tools.glob("krnl-*.sh")):
            checks = [n for line in script.read_text().splitlines() if line.startswith("# checks: ")
                      for n in line.split()[2:]]
            if not checks or not set(checks) <= rows.keys():
                raise RuntimeError(f"missing or invalid tool names in {script}")
            suites[script] = (args.get(script.stem, ""), checks)
        if not suites:
            raise RuntimeError("no guest tests")
        try:
            for prefix, results in layouts.items():
                boot(command, prefix, suites, results, {n: row[1] for n, row in rows.items()}, http)
        finally:
            with report.open("w") as out:
                print("# Rivr tool compatibility\n", file=out)
                print("Pass means the selected check succeeded. XFAIL identifies a reproduced limitation.\n", file=out)
                print("| Tool | Compiled | Image name | /bin | /ext2/bin |\n|---|---|---|---|---|", file=out)
                for name, (built, binary) in rows.items():
                    run = [r.get(name, "untested") for r in layouts.values()]
                    print(f"| {name} | {'yes' if built else 'no'} | {binary} | {run[0]} | {run[1]} |", file=out)
                print("\n## Scope and observed limitations\n", file=out)
                print("SSH, SCP and sshd cover protocol identification only. The SFTP check negotiates a version. "
                      "DHCP runs in dry-run mode against a local fixture.", file=out)
                for name, (_, _, reason) in KNOWN.items():
                    if any(layout.get(name) == "XFAIL" for layout in layouts.values()):
                        print(f"\n- `{name}` — {reason}", file=out)
            print(f"Wrote {report}")
    accepted = {"pass"} if os.getenv("RIVR_STRICT") == "1" else {"pass", "XFAIL"}
    if any(set(r) != set(rows) or not set(r.values()) <= accepted for r in layouts.values()):
        raise SystemExit(1)


if __name__ == "__main__":
    main(Path(sys.argv[1]), sys.argv[2].split(), sys.argv[3:])
