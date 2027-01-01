#!/bin/sh
# Build the optional AArch64 AV1 player and include the dav1d license.
# Copyright (C) 2027 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -eu
cd "$(dirname "$0")/../.."
out=build/aarch64/videoplay-dav1d
scripts/build-dav1d.sh "$out/av1" aarch64
OUT="$out" MEDIA_CXXFLAGS="-DKRNL_MEDIA_DAV1D -I$out/av1/include" \
    MEDIA_LIBS="$out/av1/libdav1d.a" tests/videoplay/build.sh
cp "$out/av1/COPYING.dav1d" "$out/"
