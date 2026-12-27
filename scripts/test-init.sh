#!/bin/bash
# Exercise init on snapshot disks with the interactive Rivr shell.
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
# Build with make ARCH=x86_64 INTERACTIVE=1 DISK_IMG=build/test-disk.img all build/test-disk.img
set -eu
cd "$(dirname "$0")/.."
tmp=$(mktemp -d build/init.XXXXXX)
pid=
stop_guest() {
    if [ -n "$pid" ]; then
        kill "$pid" 2>/dev/null || true
        wait "$pid" 2>/dev/null || true
        pid=
    fi
}
trap 'stop_guest; rm -rf "$tmp"' EXIT
${CXX:-c++} -std=c++20 -O2 -Wall -Wextra -Werror scripts/test-init.cc -o "$tmp/test-init"
mkdir "$tmp/files"
for srv in net-srv nfs-srv; do
    cp "build/x86_64/user/$srv.elf" "$tmp/files/$srv"
done
MKFS_EXT2=$(command -v mkfs.ext2 2>/dev/null || echo /sbin/mkfs.ext2)
truncate -s 24M "$tmp/data.img"
"$MKFS_EXT2" -q -F -d "$tmp/files" "$tmp/data.img"
for test in memory disk cancel timeout; do
    root=root=/dev/blk0p2
    throttle=
    case "$test" in
        memory) root= ;;
        cancel|timeout) throttle=,throttling.bps-read=30720 ;;
    esac
    coproc VM {
        exec qemu-system-x86_64 -machine pc -smp 2 -m 512M -display none -monitor none \
            -serial stdio -no-reboot -nic none -kernel build/x86_64-efi/krnl.bzImage \
            -append "$root login.disable sshd.disable rshd.disable" \
            -drive file=build/test-disk.img,format=raw,if=none,id=d0,snapshot=on \
            -device virtio-blk-pci,drive=d0,disable-modern=on \
            -drive "file=$tmp/data.img,format=raw,if=none,id=d1,snapshot=on$throttle" \
            -device virtio-blk-pci,drive=d1,disable-modern=on
    }
    pid=$VM_PID
    "$tmp/test-init" "$test" <&"${VM[0]}" >&"${VM[1]}"
    stop_guest
done
