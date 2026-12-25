#!/usr/bin/env python3
# Exercise libc sockets through net-srv on the guest loopback interface
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only

from pathlib import Path
import shutil
import subprocess
import tempfile

from rivr_console import RivrConsole


def main():
    with tempfile.TemporaryDirectory(dir="build") as directory:
        root = Path(directory) / "root"
        (root / "bin").mkdir(parents=True)
        shutil.copy("build/x86_64/user/ext2_sockettest.elf", root / "bin/sockettest")
        disk = Path(directory) / "disk.img"
        subprocess.run([shutil.which("mke2fs") or "/usr/sbin/mke2fs", "-q", "-F", "-t", "ext2",
                        "-d", root, disk, "16M"], check=True)
        args = ["qemu-system-x86_64", "-machine", "pc", "-smp", "2", "-m", "256M",
                "-display", "none", "-serial", "stdio", "-monitor", "none", "-no-reboot",
                "-drive", f"file={disk},format=raw,if=none,id=hd0",
                "-device", "virtio-blk-pci,drive=hd0,disable-modern=on",
                "-kernel", "build/x86_64-efi/krnl.bzImage"]
        with subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT) as vm:
            try:
                console = RivrConsole(vm)
                console.mount_disk("/dev/blk0")
                output, _ = console.command("sockettest")
                print(output.decode(errors="replace").strip())
                if console.status() or b"sockettest passed" not in output:
                    raise SystemExit(1)
            finally:
                vm.kill()


if __name__ == "__main__":
    main()
