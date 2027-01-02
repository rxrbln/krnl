#!/bin/sh
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
# Requires libjpeg development files and FFmpeg with libaom.
set -eu
if [ "$#" -gt 0 ]; then
    mkdir -p "$1"
    dir=$(cd "$1" && pwd)
else
    dir=$(mktemp -d)
    trap 'rm -rf "$dir"' EXIT
fi
cd "$(dirname "$0")/../../../.."
tests=gpu/drivers/amd-rdna/test
${CXX:-c++} -std=c++20 -O2 -Wall -Wextra -Werror "$tests/jpeg_samples.cc" -ljpeg -o "$dir/jpeg_samples"
(cd "$dir" && ./jpeg_samples)
ffmpeg -nostdin -y -loglevel error -f lavfi -i 'testsrc2=size=320x240:rate=30,format=gray' \
    -frames:v 40 -c:v libaom-av1 -cpu-used 8 -threads 1 -usage realtime -lag-in-frames 0 -g 20 -f ivf "$dir/mono.ivf"
ffmpeg -nostdin -y -loglevel error -i "$dir/mono.ivf" -pix_fmt gray -f rawvideo "$dir/mono.gray"
${CXX:-c++} -std=c++20 -O2 -Wall -Wextra -Werror -Iinclude -Iuser -Igpu \
    -fsanitize=address,undefined -fno-sanitize-recover=all "$tests/jpeg_mono_test.cc" \
    gpu/video/decode.cc gpu/video/annexb.cc gpu/video/h264.cc gpu/video/hevc.cc gpu/video/av1.cc \
    gpu/video/jpeg.cc gpu/video/framing.cc \
    gpu/video/mpeg2.cc gpu/video/mpeg4.cc gpu/video/vc1.cc gpu/video/vp9.cc \
    "$tests/../rdna_av1.cc" "$tests/../rdna_vcn_packets.cc" -o "$dir/jpeg_mono_test"
"$dir/jpeg_mono_test" "$dir/mono.ivf" "$dir/j400.jpg" "$dir/j420.jpg" "$dir/j422.jpg" "$dir/j440.jpg" "$dir/j444.jpg"
