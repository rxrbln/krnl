#!/usr/bin/env python3
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
"""Exercise two consecutive kexec handoffs of an INTERACTIVE=1 x86, x86_64 or ARM64 build, optionally started by Linux."""
import argparse
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import time
import zlib

from rivr_console import RivrConsole


class Console(RivrConsole):
    def __init__(self, vm):
        super().__init__(vm)
        print(self.boot.decode(errors="replace"), flush=True)
        # The test disk is the root file system.
        self.run("export PATH=/bin:/boot")

    def run(self, line, timeout=60):
        output = self.command(line, timeout)[0]
        print(f"$ {line}{output.decode(errors='replace')}", flush=True)
        return output


def linux_initrd(image, directory):
    """An initramfs that loads krnl with the host's kexec-tools."""
    root = directory / "initrd"
    for name in ("proc", "sys", "dev"):
        (root / name).mkdir(parents=True)
    path = os.environ["PATH"] + ":/sbin:/usr/sbin"
    for tool in ("sh", "mount", "kexec"):
        source = shutil.which(tool, path=path)
        if not source:
            raise RuntimeError(f"Missing {tool}")
        libraries = subprocess.run(["ldd", source], capture_output=True, text=True).stdout
        for file, target in [(source, f"/bin/{tool}")] + [(f, f) for f in re.findall(r"/\S+", libraries)]:
            target = root / target[1:]
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(file, target)
            target.chmod(0o755)
    shutil.copyfile(image, root / "krnl")
    init = root / "init"
    init.write_text("""#!/bin/sh
export PATH=/bin
mount -t proc proc /proc
mount -t sysfs sysfs /sys
kexec -c -l /krnl --append="root=/dev/blk0 kexec_test=1" && kexec -e
echo "kexec from Linux failed"
""")
    init.chmod(0o755)
    files = subprocess.run(["find", "."], cwd=root, check=True, capture_output=True).stdout
    archive = directory / "initrd.cpio"
    with archive.open("wb") as output:
        subprocess.run(["cpio", "-o", "-H", "newc", "--quiet"], cwd=root, input=files, stdout=output, check=True)
    return archive


def test(build, ovmf, directory, q35, arm, linux, el2=False, x86=False, old=False):
    image = build / ("krnl.bin" if arm else "krnl.bzImage")
    root = directory / "root"
    root.mkdir()
    shutil.copyfile(image, root / "next")
    (root / "bin").mkdir()
    for tool in ("kexec", "cat", "ping"):
        shutil.copy(build.parent / ("aarch64" if arm else "x86" if x86 else "x86_64") / f"user/ext2_{tool}.elf", root / "bin" / tool)
    if el2:
        shutil.copy(build.parent / "aarch64/user/vmtest.elf", root / "bin/vmtest")
    (root / "bad").write_bytes(b"truncated image")
    damaged = bytearray(image.read_bytes())
    damaged[-1] ^= 1
    (root / "corrupt").write_bytes(damaged)
    failures = [("missing", -2), ("bad", -1), ("corrupt", -1)]
    if arm:
        # A valid checksum must not let a different board's kernel through.
        other = bytearray(image.read_bytes())
        other[80:84] = b"PINE"
        other[76:80] = bytes(4)
        other[76:80] = zlib.adler32(other).to_bytes(4, "little")
        (root / "other").write_bytes(other)
        failures.append(("other", -6))
    elif x86:
        # A valid header and checksum of the 64-bit kernel, which has another manifest
        other = bytearray(image.read_bytes())
        other[0x680:0x688] = b"KRNLFB01"
        other[0x690:0x694] = bytes(4)
        other[0x690:0x694] = zlib.adler32(other).to_bytes(4, "little")
        (root / "other").write_bytes(other)
        failures.append(("other", -1))
    disk = directory / "disk.img"
    # ARM64 and x86 also store an image for the wrong target.
    size_mib = max(96 if arm else 64, (3 if arm or x86 else 2) * image.stat().st_size // (1 << 20) + 32)
    subprocess.run([shutil.which("mke2fs") or "/sbin/mke2fs", "-q", "-t", "ext2",
                    "-F", "-d", root, disk, f"{size_mib}M"], check=True)
    machine = "q35" if q35 else "pc"
    cpus = 4 if q35 else 2
    disk_device = "ide-hd,bus=ide.0,drive=hd0" if q35 else "virtio-blk-pci,drive=hd0,disable-modern=on"
    args = ["qemu-system-x86_64", "-machine", machine, "-smp", str(cpus), "-m", "256M",
            "-display", "none", "-serial", "stdio", "-monitor", "none", "-no-reboot",
            "-drive", f"file={disk},format=raw,if=none,id=hd0",
            "-device", disk_device,
            "-netdev", "user,id=net0", "-device", "virtio-net-pci,netdev=net0,disable-modern=on"]
    if arm:
        cpus = arm
        image = build / "krnl.elf"
        # With 2 GiB, secondary CPU records can land above the first GiB of RAM.
        args = ["qemu-system-aarch64", "-machine", "virt,virtualization=on" if el2 else "virt", "-cpu", "cortex-a57", "-smp", str(cpus),
                "-m", "2G" if cpus == 4 else "256M", "-display", "none", "-serial", "stdio", "-monitor", "none", "-no-reboot",
                "-global", "virtio-mmio.force-legacy=false",
                "-drive", f"file={disk},format=raw,if=none,id=hd0",
                "-device", "virtio-blk-device,drive=hd0",
                "-netdev", "user,id=net0", "-device", "virtio-net-device,netdev=net0"]
    if x86:
        args[0] = "qemu-system-i386"
        args[args.index("-m") + 1] = "512M"
    if old:
        cpus = 1
        args[args.index("-smp") + 1] = "1"
        args += ["-cpu", "pentium2,-apic", "-machine", "pc,acpi=off,hpet=off"]
    if q35:
        args += ["-device", "qemu-xhci"]
    if ovmf:
        args += ["-drive", f"if=pflash,format=raw,readonly=on,file={ovmf}"]
        image = build / "esp/EFI/BOOT/BOOTX64.EFI"
    if linux:
        args[args.index("-m") + 1] = "1G"
        args += ["-kernel", linux, "-initrd", linux_initrd(build / "krnl.bzImage", directory),
                 "-append", "console=ttyS0 panic=-1"]
    else:
        args += ["-kernel", image, "-append", "root=/dev/blk0 kexec_test=1"]
    if linux and os.access("/dev/kvm", os.W_OK):
        args += ["-accel", "kvm", "-cpu", "kvm64"]
    if x86 and not old and os.access("/dev/kvm", os.W_OK):
        args += ["-accel", "kvm", "-cpu", "n270"]
    smp = f"online_cpus={cpus} mask={(1 << cpus) - 1:#x} ipi_all=OK".encode() if cpus > 1 else b"krnl booting on"
    with subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT) as vm:
        try:
            console = Console(vm)
            if linux and b"kexec_test=1" not in console.run("cat /proc/cmdline"):
                raise RuntimeError("Lost command line from Linux")
            if (linux or arm) and smp not in console.boot:
                raise RuntimeError("Missing CPU on initial boot")
            # The tool, started by the shell, has no kCapSuper; the shell of init has it and init logs the failures.
            if b"needs kCapSuper" not in console.run("kexec /next"):
                raise RuntimeError("kexec by a process without kCapSuper not refused")
            for name, error in failures:
                console.run(f"echo kexec /{name} > /proc/svc")
                if f"[init] kexec /{name} failed ({error})".encode() not in console.run(f"dmesg | grep 'kexec /{name} '"):
                    raise RuntimeError(f"Unexpected result loading {name}")
            for cycle in range(2):
                marker = f"saved-{cycle}"
                console.run(f"echo {marker} > /marker")
                start = time.monotonic()
                console.send(b"echo kexec /next > /proc/svc\r")
                console = Console(vm)
                print(f"Command to shell prompt: {time.monotonic() - start:.2f} s")
                if smp not in console.boot or (not arm and not x86 and b"paging ready (bzimage" not in console.boot):
                    raise RuntimeError("Missing fresh kernel or second CPU")
                if b"kexec_test=1" not in console.run("cat /proc/cmdline"):
                    raise RuntimeError("Lost command line")
                if marker.encode() not in console.run("cat /marker"):
                    raise RuntimeError("Lost write across reboot")
                # The new kernel was started in EL2 as the first one
                if el2 and b"arm-el2 PASS" not in console.run("vmtest"):
                    raise RuntimeError("No guests after kexec")
                console.run("ping 10.0.2.2")
                if console.status():
                    raise RuntimeError("Network unavailable after reboot")
                if b"pong6 " not in console.run("ping -6 fec0::2") or console.status():
                    raise RuntimeError("No answer over IPv6 after reboot")
        finally:
            vm.terminate()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path)
    parser.add_argument("--arm64", type=int, choices=(2, 4), help="test QEMU virt with this many CPUs")
    parser.add_argument("--ovmf", help="start the first kernel through this UEFI firmware")
    parser.add_argument("--linux", help="start this x86_64 Linux kernel first and kexec krnl from it")
    parser.add_argument("--q35", action="store_true", help="use four CPUs, AHCI and xHCI")
    parser.add_argument("--el2", action="store_true", help="with --arm64: start in EL2 and run a guest after each kexec")
    parser.add_argument("--x86", action="store_true", help="test the 32-bit kernel")
    parser.add_argument("--old", action="store_true", help="with --x86: one CPU without local APIC")
    options = parser.parse_args()
    if options.x86 and (options.arm64 or options.ovmf or options.linux):
        parser.error("--x86 goes only with --q35 and --old")
    if options.old and (not options.x86 or options.q35):
        parser.error("--old requires --x86 without --q35")
    if options.arm64 and (options.ovmf or options.q35 or options.linux):
        parser.error("--ovmf, --q35 and --linux require x86_64")
    if options.el2 and not options.arm64:
        parser.error("--el2 requires --arm64")
    if not options.build:
        options.build = Path("build/aarch64-qemu-virt" if options.arm64 else "build/x86-pc-bios" if options.x86 else "build/x86_64-efi")
        # Its own INTERACTIVE=1 build: another test may have left the selftest kernel there
        arch = "aarch64" if options.arm64 else "x86" if options.x86 else "x86_64"
        subprocess.run(["nice", "-n", "10", "make", "--no-print-directory", "-j4", f"ARCH={arch}", "INTERACTIVE=1", "GUI=0", "all"], check=True, stdout=subprocess.DEVNULL)
    with tempfile.TemporaryDirectory() as work:
        test(options.build, options.ovmf, Path(work), options.q35, options.arm64, options.linux, options.el2, options.x86, options.old)
    print("PASS kexec")
