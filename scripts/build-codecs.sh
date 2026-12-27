#!/bin/sh
# Build the optional filters from the Debian orig tarballs.
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -eu
root=$PWD
out=$1
mkdir -p "$out"
cd "$out"
unpack() {
    archive=${1##*/}
    if [ ! -f "$archive" ]; then
        curl -fsSL --max-time 120 "https://deb.debian.org/debian/pool/main/$1" -o "$archive.part"
        mv "$archive.part" "$archive"
    fi
    printf '%s  %s\n' "$2" "$archive" | sha256sum -c -
    tar xf "$archive"
}
unpack b/bzip2/bzip2_1.0.8.orig.tar.gz ab5a03176ee106d3f0fa90e381da478ddae405918153cca248e682cd0c4a2269
unpack x/xz-utils/xz-utils_5.8.1.orig.tar.xz 0b54f79df85912504de0b14aec7971e3f964491af1812d83447005807513cd9e
xz=xz-5.8.1
bz=bzip2-1.0.8
# The single-threaded library needs neither the CLI signal mask nor CPU and RAM detection.
sed '/^#if .*__wasm__)$/c\#if 0' "$xz/src/common/mythread.h" > "$xz/src/common/mythread.h.tmp"
mv "$xz/src/common/mythread.h.tmp" "$xz/src/common/mythread.h"
sed '/^if(NOT TUKLIB_CPUCORES_FOUND OR NOT TUKLIB_PHYSMEM_FOUND)/,/^endif()/s/message(SEND_ERROR/message(STATUS/' "$xz/CMakeLists.txt" > "$xz/CMakeLists.txt.tmp"
mv "$xz/CMakeLists.txt.tmp" "$xz/CMakeLists.txt"
cmake -S "$xz" -B lib -DCMAKE_C_COMPILER=clang -DCMAKE_C_FLAGS="$CFLAGS" \
    -DCMAKE_SYSTEM_NAME=Generic -DCMAKE_TRY_COMPILE_TARGET_TYPE=STATIC_LIBRARY \
    -DXZ_THREADS=no -DXZ_NLS=OFF -DXZ_CLMUL_CRC=OFF -DXZ_TOOL_XZ=OFF -DXZ_TOOL_XZDEC=OFF \
    -DXZ_TOOL_LZMADEC=OFF -DXZ_TOOL_LZMAINFO=OFF -DBUILD_SHARED_LIBS=OFF -DBUILD_TESTING=OFF \
    -DXZ_DOC=OFF -DXZ_ASM_I386=OFF
cmake --build lib --target liblzma
set -- "$root/user/ext2bin/codecs.c"
for src in blocksort huffman crctable randtable compress decompress bzlib; do
    set -- "$@" "$bz/$src.c"
done
clang $CFLAGS -DBZ_NO_STDIO -I"$bz" -I"$xz/src/liblzma/api" -c "$@"
