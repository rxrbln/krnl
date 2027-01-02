#!/bin/sh
# Copyright (C) 2027 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -eu
cd "$(dirname "$0")/../.."
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
"${CXX:-g++}" -std=c++20 -O1 -g -Wall -Wextra -Werror -Iinclude -Iuser -Igpu \
    -fsanitize=address,undefined -fno-sanitize-recover=all tests/videoplay/vp9_input_test.cc \
    gpu/video/decode.cc gpu/video/annexb.cc gpu/video/h264.cc gpu/video/hevc.cc gpu/video/av1.cc \
    gpu/video/jpeg.cc gpu/video/framing.cc gpu/video/mpeg2.cc gpu/video/mpeg4.cc gpu/video/vc1.cc \
    gpu/video/vp9.cc -o "$out/check"
generate() {
    ffmpeg -nostdin -y -loglevel error -f lavfi -i testsrc2=size=512x238:rate=30 -frames:v 40 \
        -c:v libvpx-vp9 -b:v 500k -threads 1 -f ivf "$@"
}
generate -tile-columns 0 -speed 6 -lag-in-frames 0 -g 12 "$out/basic.ivf"
generate -pix_fmt yuv420p10le -profile:v 2 -tile-columns 0 -speed 5 -lag-in-frames 0 -g 12 "$out/ten.ivf"
generate -speed 4 -lag-in-frames 0 -tile-columns 1 -tile-rows 1 -error-resilient 1 -aq-mode 1 "$out/tiles.ivf"
for pass in 1 2; do
    generate -tile-columns 0 -speed 3 -lag-in-frames 25 -auto-alt-ref 1 -frame-parallel 0 \
        -pass "$pass" -passlogfile "$out/pass" "$out/alt.ivf"
done
"$out/check" "$out/basic.ivf" "$out/tiles.ivf" "$out/alt.ivf" "$out/ten.ivf"
