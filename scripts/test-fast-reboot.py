#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Exercise two consecutive fast reboots of an INTERACTIVE=1 x86_64 or ARM64 build."""
import argparse
import os
from pathlib import Path
import select
import shutil
import subprocess
import tempfile
import time
import zlib


def prompt(vm, command=None):
    if command:
        vm.stdin.write(command.encode() + b"\r")
        vm.stdin.flush()
    output = bytearray()
    deadline = time.monotonic() + 60
    while b"krnl$ " not in output:
        remaining = deadline - time.monotonic()
        if remaining <= 0 or not select.select([vm.stdout], [], [], remaining)[0]:
            raise TimeoutError(f"Timeout after {command!r}")
        data = os.read(vm.stdout.fileno(), 65536)
        if not data:
            raise RuntimeError(f"QEMU exited after {command!r}")
        output.extend(data)
        print(data.decode(errors="replace"), end="", flush=True)
    return output.replace(b"\r", b"")


def test(build, ovmf, directory, q35, arm):
    image = build / ("krnl.bin" if arm else "krnl.bzImage")
    root = directory / "root"
    root.mkdir()
    shutil.copyfile(image, root / "next")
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
    disk = directory / "disk.img"
    subprocess.run([shutil.which("mke2fs") or "/usr/sbin/mke2fs", "-q", "-t", "ext2",
                    "-F", "-d", root, disk, "96M" if arm else "64M"], check=True)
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
        args = ["qemu-system-aarch64", "-machine", "virt", "-cpu", "cortex-a57", "-smp", str(cpus),
                "-m", "256M", "-display", "none", "-serial", "stdio", "-monitor", "none", "-no-reboot",
                "-global", "virtio-mmio.force-legacy=false",
                "-drive", f"file={disk},format=raw,if=none,id=hd0",
                "-device", "virtio-blk-device,drive=hd0",
                "-netdev", "user,id=net0", "-device", "virtio-net-device,netdev=net0"]
    if q35:
        args += ["-device", "qemu-xhci"]
    if ovmf:
        args += ["-drive", f"if=pflash,format=raw,readonly=on,file={ovmf}"]
        image = build / "esp/EFI/BOOT/BOOTX64.EFI"
    args += ["-kernel", image, "-append", "root=/dev/blk0 fastboot_test=1"]
    with subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT) as vm:
        try:
            prompt(vm)
            for name, error in failures:
                rejected = prompt(vm, f"reboot --fast /ext2/{name}")
                if f"fast reboot failed ({error})".encode() not in rejected:
                    raise RuntimeError(f"Unexpected result loading {name}")
            for cycle in range(2):
                marker = f"saved-{cycle}"
                prompt(vm, f"echo {marker} > /ext2/marker")
                start = time.monotonic()
                boot = prompt(vm, "reboot --fast /ext2/next")
                print(f"Command to shell prompt: {time.monotonic() - start:.2f} s")
                smp = f"online_cpus={cpus} mask={(1 << cpus) - 1:#x} ipi_all=OK".encode()
                if smp not in boot or (not arm and b"paging ready (bzimage" not in boot):
                    raise RuntimeError("Missing fresh kernel or second CPU")
                if b"fastboot_test=1" not in prompt(vm, "cat /proc/cmdline"):
                    raise RuntimeError("Lost command line")
                if marker.encode() not in prompt(vm, "cat /ext2/marker"):
                    raise RuntimeError("Lost write across reboot")
                if b"icmp_echo_reply" not in prompt(vm, "ping 10.0.2.2"):
                    raise RuntimeError("Network unavailable after reboot")
        finally:
            vm.terminate()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path)
    parser.add_argument("--arm64", type=int, choices=(2, 4), help="test QEMU virt with this many CPUs")
    parser.add_argument("--ovmf", help="start the first kernel through this UEFI firmware")
    parser.add_argument("--q35", action="store_true", help="use four CPUs, AHCI and xHCI")
    options = parser.parse_args()
    if options.arm64 and (options.ovmf or options.q35):
        parser.error("--ovmf and --q35 require x86_64")
    if not options.build:
        options.build = Path("build/aarch64-qemu-virt" if options.arm64 else "build/x86_64-efi")
    with tempfile.TemporaryDirectory() as work:
        test(options.build, options.ovmf, Path(work), options.q35, options.arm64)
    print("PASS fast reboot")
