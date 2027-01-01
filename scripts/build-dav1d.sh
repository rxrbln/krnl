#!/bin/sh
# Optional AV1 library. Run from the krnl root. The AArch64 cross build
# needs krnl's libc.a and libusr.a for Meson's link probes.
# scripts/build-dav1d.sh build/av1-cross aarch64
# Compile the client with -DKRNL_MEDIA_DAV1D -Ibuild/av1-cross/include,
# link build/av1-cross/libdav1d.a, and ship COPYING.dav1d alongside it.
# Copyright (C) 2027 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -eu
root=$PWD
out=${1:?output directory required}
target=${2:-host}
case "$target" in
    host|aarch64) ;;
    *) echo "expected host or aarch64" >&2; exit 2 ;;
esac
mkdir -p "$out"
cd "$out"
archive=dav1d_1.5.5.orig.tar.xz
source=dav1d-1.5.5
if [ ! -f "$archive" ]; then
    curl -fsSL --max-time 120 "https://deb.debian.org/debian/pool/main/d/dav1d/$archive" -o "$archive.part"
    mv "$archive.part" "$archive"
fi
printf '%s  %s\n' ca96b1d0ba3f01f55de7231d775892b64994ba061aaeeaaa4f662a390b3abf9e "$archive" | sha256sum -c -
tar xf "$archive"
set -- --default-library static --buildtype release -Denable_tools=false -Denable_tests=false -Dlogging=false
if [ "$target" = aarch64 ]; then
    # krnl has ENOTSUP for unsupported options. Meson otherwise detects
    # the runtime and compiles the ARMv8 NEON implementation unchanged.
    cat >cross.ini <<END
[binaries]
c = 'clang'
ar = 'llvm-ar'
strip = 'llvm-strip'
[host_machine]
system = 'krnl'
cpu_family = 'aarch64'
cpu = 'cortex-a53'
endian = 'little'
[properties]
needs_exe_wrapper = true
[built-in options]
c_args = ['--target=aarch64-unknown-none-elf', '-mcpu=cortex-a53', '-ffreestanding',
          '-DENOPROTOOPT=ENOTSUP', '-fno-pie', '-ftls-model=local-exec',
          '-I$root/include/libc', '-I$root/include']
c_link_args = ['--target=aarch64-unknown-none-elf', '-nostdlib', '-T$root/user/user64.ld',
               '$root/build/aarch64/libc.a', '$root/build/aarch64/libusr.a']
END
    set -- "$@" --cross-file cross.ini
else
    set -- "$@" -Denable_asm=false
fi
meson setup --wipe "$target" "$source" "$@"
ninja -C "$target" -j "${JOBS:-4}"
mkdir -p include/dav1d
cp "$source"/include/dav1d/*.h include/dav1d/
cp "$target"/src/libdav1d.a .
cp "$source"/COPYING COPYING.dav1d
