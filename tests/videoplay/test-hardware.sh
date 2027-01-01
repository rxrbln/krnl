#!/bin/sh
# Test hardware player input framing on the host. No VE is emulated.
# Copyright (C) 2027 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -eu
cd "$(dirname "$0")/../.."
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
"${CXX:-g++}" -std=c++20 -O1 -g -Wall -Wextra -Werror -fno-exceptions -fno-rtti \
    -fsanitize=undefined,address -fno-sanitize-recover=undefined -Iinclude -Iuser -Ilib -Igpu \
    tests/videoplay/avc_input_test.cc gpu/video/annexb.cc gpu/video/h264.cc -o "$out/check"
compare() {
    "$out/check" "$1" "$out/converted.h264"
    ffmpeg -v error -y -i "$1" -map 0:v:0 -fps_mode passthrough -pix_fmt nv12 -f rawvideo "$out/ref"
    ffmpeg -v error -y -i "$out/converted.h264" -fps_mode passthrough -pix_fmt nv12 -f rawvideo "$out/raw"
    cmp "$out/ref" "$out/raw"
}
for profile in baseline high; do
    ffmpeg -v error -f lavfi -i testsrc2=size=320x180:rate=30 -frames:v 30 \
        -c:v libx264 -profile:v "$profile" -x264-params 'slices=2:keyint=15' "$out/$profile.mp4"
    compare "$out/$profile.mp4"
done
for clip do compare "$clip"; done
