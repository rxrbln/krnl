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
    tests/videoplay/nal_input_test.cc gpu/video/annexb.cc gpu/video/h264.cc gpu/video/hevc.cc -o "$out/check"
compare() {
    "$out/check" "$1" "$out/converted"
    ffmpeg -v error -y -i "$1" -map 0:v:0 -fps_mode passthrough -pix_fmt "${2:-nv12}" -f rawvideo "$out/ref"
    ffmpeg -v error -y -i "$out/converted" -fps_mode passthrough -pix_fmt "${2:-nv12}" -f rawvideo "$out/raw"
    cmp "$out/ref" "$out/raw"
}
for profile in baseline high; do
    ffmpeg -v error -f lavfi -i testsrc2=size=320x180:rate=30 -frames:v 30 \
        -c:v libx264 -profile:v "$profile" -x264-params 'slices=2:keyint=15' "$out/$profile.mp4"
    compare "$out/$profile.mp4"
done
ffmpeg -v error -f lavfi -i testsrc2=size=320x238:rate=30 -frames:v 30 -c:v libx265 \
    -x265-params 'log-level=error:pools=none:frame-threads=1:open-gop=0:keyint=15:aud=1:ref=3:bframes=3' \
    -tag:v hvc1 "$out/main.mp4"
compare "$out/main.mp4"
ffmpeg -v error -i "$out/main.mp4" -c copy -bsf:v hevc_mp4toannexb "$out/main.hevc"
compare "$out/main.hevc"
ffmpeg -v error -f lavfi -i testsrc2=size=320x238:rate=30,format=yuv420p10le -frames:v 30 -c:v libx265 \
    -x265-params 'log-level=error:pools=none:frame-threads=1:open-gop=0:keyint=15:aud=1:ref=3:bframes=3' \
    -tag:v hvc1 "$out/main10.mp4"
compare "$out/main10.mp4" p010le
for clip do compare "$clip"; done
