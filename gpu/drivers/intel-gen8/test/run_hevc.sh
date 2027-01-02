#!/bin/sh
# Copyright (C) 2027 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
# Pass an output directory to keep Annex B fixtures and packed NV12 and P010 references.
set -eu
cd "$(dirname "$0")/../../../.."
if [ "$#" -gt 0 ]; then
    dir=$1
    mkdir -p "$dir"
else
    dir=$(mktemp -d)
    trap 'rm -rf "$dir"' EXIT
fi
${CXX:-c++} -std=c++20 -O1 -g -Wall -Wextra -Werror -Iinclude -Igpu -Iuser \
    -fsanitize=address,undefined -fno-sanitize-recover=all \
    gpu/drivers/intel-gen8/test/hevc_packets_test.cc gpu/video/annexb.cc gpu/video/hevc.cc \
    -o "$dir/hevc-test"

sample() {
    ffmpeg -nostdin -y -loglevel error -f lavfi -i "$2" -frames:v 40 -c:v libx265 \
        -x265-params "log-level=error:frame-threads=1:aud=1:repeat-headers=1:open-gop=0:keyint=20:ref=3:bframes=3:$3" \
        -f hevc "$dir/$1.hevc"
    ffmpeg -nostdin -y -loglevel error -i "$dir/$1.hevc" -pix_fmt "${4:-nv12}" -f rawvideo "$dir/$1.${4:-nv12}"
}
sample main testsrc2=size=320x238:rate=30 pools=none
sample fade testsrc2=size=384x256:rate=30,fade=t=in:st=0:d=1 pools=2:wpp=1:weightp=1:weightb=1:deblock=-2,2
sample main10 testsrc2=size=320x238:rate=30,format=yuv420p10le pools=2:wpp=1 p010le
"$dir/hevc-test" "$dir/main.hevc" "$dir/fade.hevc" "$dir/main10.hevc"
