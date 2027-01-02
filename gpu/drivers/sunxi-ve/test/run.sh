#!/bin/sh
# Copyright (C) 2027 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -eu
cd "$(dirname "$0")/../../../.."
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
"${CXX:-g++}" -std=c++20 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined \
    -fno-sanitize-recover=undefined -ffunction-sections -fdata-sections -Wl,--gc-sections \
    -Iinclude -isystem user -Igpu -Ii2c -Iscripts gpu/drivers/sunxi-ve/test/ve_test.cc \
    gpu/video/annexb.cc gpu/video/h264.cc gpu/video/decode.cc gpu/video/hevc.cc \
    gpu/video/av1.cc gpu/video/jpeg.cc gpu/video/framing.cc \
    gpu/video/mpeg2.cc gpu/video/mpeg4.cc gpu/video/vc1.cc gpu/video/vp9.cc gpu/video/nv12.cc -o "$out/test"
for profile in baseline high; do
    ffmpeg -v error -f lavfi -i testsrc2=size=320x180:rate=30 -frames:v 30 \
        -c:v libx264 -profile:v "$profile" -x264-params 'aud=1:slices=2:keyint=15' \
        -f h264 "$out/$profile.h264"
done
"$out/test" "$out/baseline.h264" "$out/high.h264" "$@"
"${CXX:-g++}" -std=c++20 -O2 -Wall -Wextra -Werror -fsanitize=address,undefined \
    -fno-sanitize-recover=undefined -ffunction-sections -fdata-sections -Wl,--gc-sections \
    -Iinclude -isystem user -Igpu gpu/drivers/sunxi-ve/test/rows_test.cc gpu/video/nv12.cc -o "$out/rows"
"$out/rows"
