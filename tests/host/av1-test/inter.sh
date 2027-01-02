#!/bin/sh
# Compare every displayed frame of short AV1 videos with the planes decoded by dav1d.
# Copyright (C) 2027 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
# Usage after build.sh: inter.sh [directory with av1_cmp]
# Needs ffmpeg with the libaom-av1 encoder and libdav1d decoder.
set -eu
bin=${1:-objs/host/av1-test}
dir=$(mktemp -d)
trap 'rm -rf "$dir"' EXIT

check() {
    name=$1 w=$2 h=$3 fmt=$4 q=$5
    shift 5
    frames=10
    if [ "$name" = lookahead ]; then frames=60; fi
    input="testsrc2=size=${w}x${h}:rate=24"
    if [ "$name" = rotation ]; then
        # One textured plane rotating about its centre encourages global motion.
        input="nullsrc=s=512x512,geq=lum='mod(37*X*Y+X*X+Y*Y,256)':cb=128:cr=128,gblur=sigma=1"
        input="$input,loop=loop=-1:size=1:start=0,setpts=N/(25*TB),rotate=0.007*n,crop=$w:$h"
    fi
    ffmpeg -nostdin -loglevel error -f lavfi -i "$input" \
        -frames:v "$frames" -c:v libaom-av1 -threads 1 -pix_fmt "$fmt" -crf "$q" -b:v 0 -g 30 \
        "$@" -f ivf "$dir/$name.ivf"
    ffmpeg -nostdin -loglevel error -xerror -c:v libdav1d -threads 1 -i "$dir/$name.ivf" \
        -fps_mode passthrough -pix_fmt "$fmt" -f rawvideo "$dir/$name.yuv"
    # Check that all pictures are present, including frames shown from reference slots.
    case "$fmt" in
        gray) bytes=$((w * h)) ;;
        yuv420p) bytes=$((w * h * 3 / 2)) ;;
        yuv422p) bytes=$((w * h * 2)) ;;
        yuv444p|yuv420p10le|yuv420p12le) bytes=$((w * h * 3)) ;;
    esac
    test "$(wc -c < "$dir/$name.yuv")" -eq "$((frames * bytes))"
    timeout 60 "$bin/av1_cmp" "$dir/$name.ivf" "$dir/$name.yuv"
}

realtime() {
    check "$@" -usage realtime -cpu-used 8 -lag-in-frames 0
}

lookahead() {
    check "$@" -cpu-used 5 -lag-in-frames 25
}

realtime realtime 160 90 yuv420p 32
realtime high-depth 128 96 yuv420p10le 35
realtime lossless 96 64 yuv420p 0
realtime tiles 256 256 yuv420p 30 -tiles 2x2
lookahead many-tiles 512 256 yuv420p 32 -tiles 4x2
lookahead lookahead 160 96 yuv420p 32
lookahead grain 192 128 yuv420p 31 -aom-params film-grain-test=1
lookahead resilient 192 128 yuv420p 31 -error-resilience default
lookahead no-hints 192 128 yuv420p 31 -aom-params enable-order-hint=0
for fmt in gray yuv422p yuv444p yuv420p12le; do
    lookahead "$fmt" 192 128 "$fmt" 31
done
check rotation 320 256 yuv420p 18 -cpu-used 2 -lag-in-frames 25
