#!/bin/bash
# Build the 64-bit HP PA-RISC 2.0 (hppa64-linux-gnu) cross toolchain for krnl into objs/hppa64-tc:
# binutils-2.47 + gcc-16.2.0 with C, C++, libgcc, and our ELF64 TLS fixes.
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -e
top=$(cd "$(dirname "$0")/.." && pwd)
D=$top/objs
PREFIX=${HPPA64_TC_PREFIX:-$D/hppa64-tc}
MIRROR=${T2_MIRROR:-/srv/t2/download/mirror}
BINUTILS_VER=${BINUTILS_VER:-2.47}
GCC_VER=${GCC_VER:-16.2.0}
T=hppa64-linux-gnu
JOBS=${JOBS:-$(nproc)}
SRC=${HPPA64_TC_SRC:-$D/hppa64-tc-src}
BLD=${HPPA64_TC_BLD:-$D/hppa64-tc-bld}

mkdir -p "$SRC" "$BLD" "$PREFIX"

if [ ! -d "$SRC/binutils-$BINUTILS_VER" ]; then
    tar -xf "$MIRROR/b/binutils-$BINUTILS_VER.tar.xz" -C "$SRC"
    patch -d "$SRC/binutils-$BINUTILS_VER" -p0 < "$top/scripts/binutils-hppa64-tls.patch"
fi
if [ ! -d "$SRC/gcc-$GCC_VER" ]; then
    tar -xf "$MIRROR/g/gcc-$GCC_VER.tar.xz" -C "$SRC"
    patch -d "$SRC/gcc-$GCC_VER" -p0 < "$top/scripts/gcc-hppa64-tls.patch"
fi

mkdir -p "$BLD/binutils"
cd "$BLD/binutils"
if [ ! -f Makefile ]; then
    "$SRC/binutils-$BINUTILS_VER/configure" --target=$T --prefix="$PREFIX" \
        --disable-nls --disable-werror --disable-gdb --disable-sim \
        --disable-gprofng --disable-gold --with-sysroot=/
fi
make -j"$JOBS"
make install

export PATH="$PREFIX/bin:$PATH"
mkdir -p "$BLD/gcc"
cd "$BLD/gcc"
if [ ! -f Makefile ]; then
    "$SRC/gcc-$GCC_VER/configure" --target=$T --prefix="$PREFIX" \
        --enable-languages=c,c++ --disable-multilib --disable-nls \
        --disable-shared --disable-threads --disable-libssp \
        --disable-libgomp --disable-libquadmath --disable-libatomic \
        --disable-libstdcxx --disable-libsanitizer --disable-libvtv \
        --disable-bootstrap --without-headers --with-newlib
fi
make -j"$JOBS" all-gcc all-target-libgcc
make install-gcc install-target-libgcc

echo "hppa64 toolchain installed in $PREFIX"
