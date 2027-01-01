#!/bin/sh
# Run the native VP9 decoder on real key and inter frames.
# Copyright (C) 2027 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -eu
cd "$(dirname "$0")/../../.."
out=build/vp9-test
mkdir -p "$out"
clang++ -std=c++20 -O1 -g -Wall -Wextra -Werror -fno-exceptions -fno-rtti \
    -fsanitize=undefined -fsanitize-trap=all -Iinclude -Iuser -Ilib \
    tests/host/media-test/decode_yuv_test.cc -o "$out/vp9_test"
compare() {
    ffmpeg -loglevel error -y -c:v vp9 -i "$1" -map 0:v:0 -fps_mode passthrough \
        -pix_fmt yuv420p -f rawvideo "$out/reference.yuv"
    "$out/vp9_test" "$1" "$out/reference.yuv" "$2"
}
ffmpeg -loglevel error -y -f lavfi -i testsrc2=size=320x180:rate=30 -frames:v 90 \
    -c:v libvpx-vp9 -g 30 -b:v 0 -crf 35 "$out/motion.webm"
compare "$out/motion.webm" 601
ffmpeg -loglevel error -y -f lavfi -i testsrc2=size=146x98:rate=24 -frames:v 16 \
    -c:v libvpx-vp9 -colorspace bt709 -b:v 0 -crf 28 "$out/709.webm"
compare "$out/709.webm" 709
if [ "$#" -gt 0 ]; then compare "$1" "${2:-601}"; fi
