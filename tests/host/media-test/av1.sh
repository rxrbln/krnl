#!/bin/sh
# Compare the optional dav1d software backend with independent libaom output.
# Copyright (C) 2027 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -eu
cd "$(dirname "$0")/../../.."
out=build/av1-test
scripts/build-dav1d.sh "$out"
clang++ -std=c++20 -O1 -g -Wall -Wextra -Werror -fno-exceptions -fno-rtti \
    -fsanitize=undefined -fsanitize-trap=all -Iinclude -Iuser -Ilib -I"$out/include" -DKRNL_MEDIA_DAV1D \
    tests/host/media-test/decode_yuv_test.cc "$out/libdav1d.a" -pthread -o "$out/av1_test"
compare() {
    fmt=yuv420p
    if [ "$3" = 10 ]; then fmt=yuv420p10le; fi
    ffmpeg -loglevel error -y -c:v libaom-av1 -i "$1" -map 0:v:0 -fps_mode passthrough \
        -pix_fmt "$fmt" -f rawvideo "$out/reference.yuv"
    "$out/av1_test" "$1" "$out/reference.yuv" "$2" "$3"
}
ffmpeg -loglevel error -y -f lavfi -i testsrc2=size=320x180:rate=30 -frames:v 90 \
    -c:v libaom-av1 -cpu-used 8 -threads 2 -g 30 -crf 35 "$out/motion.ivf"
compare "$out/motion.ivf" 601 8
ffmpeg -loglevel error -y -f lavfi -i testsrc2=size=146x98:rate=24 -frames:v 16 \
    -c:v libaom-av1 -cpu-used 8 -threads 2 -pix_fmt yuv420p10le -colorspace bt709 -crf 28 "$out/709.ivf"
compare "$out/709.ivf" 709 10
if [ "$#" -gt 0 ]; then compare "$1" "${2:-601}" "${3:-8}"; fi
