#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Boot isolated krnl EFI guests and run SDL automation, retaining raw logs and JSON."""
import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import re
import select
import shutil
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
VERSIONS = ("3", "2", "12")
# Pinned upstream releases. A truncated listing must never count as full coverage.
EXPECTED = {"3": (26, 377), "2": (23, 318), "12": (1, 10)}
ANSI = re.compile(rb"\x1b\[[0-9;]*m")


def command(proc, log, cmd="", timeout=60):
    if cmd:
        proc.stdin.write((cmd + "\n").encode())
    data = bytearray()
    deadline = time.monotonic() + timeout
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0 or not select.select([proc.stdout], [], [], remaining)[0]:
            raise TimeoutError(f"timeout waiting for shell after {cmd or 'boot'}")
        chunk = os.read(proc.stdout.fileno(), 65536)
        if not chunk:
            raise RuntimeError(f"QEMU stopped during {cmd or 'boot'}")
        log.write(chunk)
        data.extend(chunk)
        # Background services can print after the prompt in the same read.
        if b"krnl$ " in data[-len(chunk)-6:]:
            break
    return ANSI.sub(b"", data).decode(errors="replace").replace("\r", "")


def inventory(text, version):
    suite = "Standalone"
    cases = {}
    for line in text.splitlines():
        if line.startswith("Test suite: "):
            suite = line.split(": ", 1)[1]
        elif line.strip().startswith("test: "):
            name = line.strip()[6:].removesuffix(" (disabled)")
            if name in cases:
                raise RuntimeError(f"duplicate test {name}")
            cases[name] = suite
    counts = len(set(cases.values())), len(cases)
    if counts != EXPECTED[version]:
        raise RuntimeError(f"unexpected suite and case counts {counts}, expected {EXPECTED[version]}")
    return cases


def verdict(result):
    if result in ("Passed", "Incomplete"):
        return result
    if result in ("Skipped (Disabled)", "Skipped (Programmatically)"):
        return "Skipped"
    return "Failed"


def parse(text, cases):
    results = {}
    active = None
    for line in text.splitlines():
        start = re.search(r"----- Test Case \d+\.\d+: '([^']+)' started", line)
        if start:
            active = start[1]
        if ">>> Suite Setup " in line and "Failed" in line and active:
            results[active] = "Failed (setup)"
        end = re.search(r">>> Test '([^']+)': (.+)", line)
        if end:
            # An aborted test emits both a detailed result and a final failure.
            results.setdefault(end[1], end[2].strip())
    summary = re.search(r"Run Summary: Total=(\d+) Passed=(\d+) Failed=(\d+) Skipped=(\d+)", text)
    if not summary or results.keys() != cases.keys():
        raise RuntimeError(f"incomplete harness output, last case {active}, missing {sorted(cases.keys()-results.keys())[:5]}")
    counts = Counter(map(verdict, results.values()))
    passed, failed, skipped = counts["Passed"], counts["Failed"], counts["Skipped"]
    if tuple(map(int, summary.groups())) != (len(results), passed, failed, skipped):
        raise RuntimeError("per-case results disagree with SDL run summary")
    if f"Exit code: {int(bool(failed))}" not in text:
        raise RuntimeError("missing or inconsistent SDL exit status")
    return results


def exercise(proc, log, version, args):
    command(proc, log)
    for service in ("gpu", "hid", "snd"):
        command(proc, log, f"svc start {service}-srv")
        time.sleep(0.35)
    # Tests create and unlink relative files. /fs is private to this boot.
    command(proc, log, "cd /fs")
    if "[sh] /fs" not in command(proc, log, "pwd"):
        raise RuntimeError("guest scratch filesystem unavailable")
    cases = inventory(command(proc, log, "/boot/sdlauto --list"), version)
    if args.filter:
        cases = {n: s for n, s in cases.items() if args.filter.lower() in (n.lower(), s.lower())}
        if not cases:
            raise RuntimeError(f"unknown test or suite {args.filter}")
    if version == "12":
        results = {}
        options = {"testsem": " 1", "testblitspeed": " --seconds 1"}
        for name in cases:
            text = command(proc, log, "/boot/sdlauto " + name + options.get(name, ""), args.timeout)
            match = re.search(rf"\[sdl12auto\] {re.escape(name)} exit=(-?\d+)", text)
            results[name] = ("Passed" if match[1] == "0" else "Failed") if match else "Incomplete"
    else:
        cmd = "/boot/sdlauto --seed " + args.seed
        if args.filter:
            cmd += " --filter " + args.filter
        results = parse(command(proc, log, cmd, args.timeout), cases)
    return {name: {"suite": suite, "result": results[name]} for name, suite in cases.items()}


def run(version, args):
    image = ROOT / f"build/x86_64-efi-sdl{version}auto/esp/EFI/BOOT/BOOTX64.EFI"
    prefix = args.output / f"sdl{version}"
    report = {"api": version, "seed": args.seed if version != "12" else None, "filter": args.filter}
    try:
        with tempfile.TemporaryDirectory() as tmp, prefix.with_suffix(".log").open("wb", buffering=0) as log:
            boot = Path(tmp) / "EFI/BOOT"
            boot.mkdir(parents=True)
            shutil.copyfile(image, boot / image.name)
            cmd = ["qemu-system-x86_64", "-machine", "pc", "-smp", "2", "-m", "256M",
                   "-display", "none", "-monitor", "none", "-serial", "stdio", "-no-reboot",
                   "-audiodev", "none,id=snd", "-device", "intel-hda", "-device", "hda-duplex,audiodev=snd",
                   "-drive", f"if=pflash,format=raw,readonly=on,file={args.firmware}",
                   "-drive", f"format=raw,file=fat:rw:{tmp},if=ide"]
            with subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  stderr=subprocess.STDOUT, bufsize=0) as proc:
                try:
                    report["cases"] = exercise(proc, log, version, args)
                finally:
                    proc.terminate()
                    try:
                        proc.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        proc.kill()
    except (RuntimeError, OSError) as exc:
        report["error"] = str(exc)
    counts = Counter(verdict(c["result"]) for c in report.get("cases", {}).values())
    if "cases" in report:
        report["summary"] = counts
    prefix.with_suffix(".json").write_text(json.dumps(report, indent=2) + "\n")
    if "error" in report:
        print(f"{prefix}: {report['error']}", file=sys.stderr)
        return 2
    for name, case in report["cases"].items():
        result = case["result"]
        if verdict(result) in ("Failed", "Incomplete"):
            print(f"SDL{version} {case['suite']}.{name}: {result}")
    print(f"{prefix}: {dict(counts)}", flush=True)
    return 2 if counts["Incomplete"] else int(bool(counts["Failed"]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--api", choices=VERSIONS, help="default: run all three")
    parser.add_argument("--filter", help="one suite or case, requires --api")
    parser.add_argument("--seed", default="KRNL")
    parser.add_argument("--timeout", type=int, default=600, help="seconds per guest invocation")
    parser.add_argument("--output", type=Path, default=ROOT / "build/sdl-results")
    args = parser.parse_args()
    if args.filter and not args.api:
        parser.error("--filter requires --api")
    for value in [args.seed, args.filter or "all"]:
        if not re.fullmatch(r"[a-zA-Z0-9_.-]+", value):
            parser.error("seed and filter must be shell-safe identifiers")
    locations = ["/usr/share/OVMF/OVMF_CODE_4M.fd", "/usr/share/qemu/edk2-x86_64-code.fd",
                 "/usr/share/OVMF/OVMF_CODE.fd"]
    args.firmware = os.getenv("OVMF") or next((p for p in locations if Path(p).is_file()), None)
    if not args.firmware:
        parser.error("set OVMF to the x86-64 firmware code file")
    args.output.mkdir(parents=True, exist_ok=True)
    with ThreadPoolExecutor(max_workers=3) as pool:
        return max(pool.map(lambda v: run(v, args), [args.api] if args.api else VERSIONS))


if __name__ == "__main__":
    sys.exit(main())
