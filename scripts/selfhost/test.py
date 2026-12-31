#!/usr/bin/env python3
"""Rebuild krnl in two generations of writable x86-64 development guests."""
# SPDX-License-Identifier: GPL-2.0-only
import argparse
import filecmp
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from rivr_console import RivrConsole


CHECK = ("make -n -f scripts/selfhost/system.mk --check-content=build/.world "
         "B=build/x86_64 CC=build/stage2 userspace")


def boot(kernel, disk, commands, timeout):
    with subprocess.Popen([HERE / "run.sh", disk, kernel], stdin=subprocess.PIPE,
                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT) as guest:
        try:
            console = RivrConsole(guest)
            for line in ["export PATH=/bin:/boot TMPDIR=/tmp", *commands, "sync"]:
                print("$", line, flush=True)
                output, body = console.command(line, timeout)
                sys.stdout.buffer.write(body)
                sys.stdout.flush()
                if console.status():
                    raise RuntimeError(f"guest command failed: {line}")
                if line == CHECK and b"build/stage2 " in output:
                    raise RuntimeError("unchanged userspace would rebuild")
                if line == "rivr --host-target" and b"x86-64-krnl" not in output:
                    raise RuntimeError("unexpected native compiler target")
        finally:
            guest.terminate()
            try:
                guest.wait(timeout=10)
            except subprocess.TimeoutExpired:
                guest.kill()


def extract(disk, dest, runtime=False):
    paths = ["stage1", "stage2", "x86_64/dev.img", "x86_64-efi/krnl.bzImage",
             "x86_64-efi/krnl64.elf", "x86_64-efi/esp/EFI/BOOT/BOOTX64.EFI"]
    if runtime:
        paths.append("x86_64/root.img")
    for path in paths:
        target = dest / Path(path).name
        print("Extracting", target, flush=True)
        subprocess.run([shutil.which("debugfs") or "/sbin/debugfs", "-R",
                        f"dump /src/krnl/build/{path} {target.name}", disk.absolute()],
                       cwd=dest, check=True)
        if not target.stat().st_size:
            raise RuntimeError(f"empty {target}")
        if target.suffix == ".img":
            # debugfs dump expands holes in the development volume.
            if target.name == "dev.img" and shutil.which("fallocate"):
                subprocess.run(["fallocate", "-d", target], check=False)
            subprocess.run([shutil.which("e2fsck") or "/sbin/e2fsck", "-fn", target], check=True)
    if not filecmp.cmp(dest / "stage1", dest / "stage2", shallow=False):
        raise RuntimeError("compiler stages differ")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("disk", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--timeout", type=int, default=3600, help="seconds per guest command")
    args = parser.parse_args()
    args.output.mkdir(parents=True)
    boot(HERE.parents[1] / "build/x86_64-efi/krnl.bzImage", args.disk,
         ["cd /src/krnl", "make -j2 all", CHECK, "cmp build/stage1 build/stage2",
          "make -j2 dev"], args.timeout)
    extract(args.disk, args.output, runtime=True)
    # The input disk is disposable. Check that the existing tree can discover
    # a new tool and rebuild an edited one without regenerating any rules.
    probe = "rivr/tests/tools/guestprobe.rv"
    program = "build/x86_64/user/ext2_guestprobe.elf"
    boot(args.output / "krnl.bzImage", args.disk,
         ["cd /src/rivr", "make -j2 selfhost", "cd /src/krnl", f"test ! -e {probe}",
          "echo 'import std.crypto; fn isize main() { return 0; }' > " + probe,
          "make -j2 userspace", program,
          "echo 'fn isize main() { return 3; }' > " + probe,
          "make -j2 userspace", program + "; test $? -eq 3",
          f"rm {probe}", "make clean", "test ! -e build"], args.timeout)
    boot(args.output / "krnl.bzImage", args.output / "root.img",
         ["rivr --host-target", "hello_rivr", "dltest",
          "echo 'import std.crypto; fn isize main() { return 0; }' > /tmp/test.rv",
          "rivr /tmp/test.rv -o /tmp/test", "/tmp/test"], args.timeout)
    # Keep the first development disk ready for a fresh build after testing.
    second = args.output / "second"
    second.mkdir()
    with tempfile.TemporaryDirectory(dir=second) as tmp:
        disk = Path(tmp) / "dev.img"
        subprocess.run(["cp", "--sparse=always", args.output / "dev.img", disk], check=True)
        boot(args.output / "krnl.bzImage", disk,
             ["rivr --host-target", "cd /src/krnl", "test ! -e build",
              "test -f /src/rivr/Makefile", "make -j2 dev",
              "cmp build/stage1 build/stage2"], args.timeout)
        extract(disk, second)
    for name in ("stage2", "krnl.bzImage", "krnl64.elf", "BOOTX64.EFI"):
        if not filecmp.cmp(args.output / name, second / name, shallow=False):
            raise RuntimeError(f"{name} differs between generations")
    print("x86-64 native bootstrap, runtime and development image reproduction passed")


if __name__ == "__main__":
    main()
