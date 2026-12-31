#!/bin/bash
# random.sh: decodes random streams of vp9_gen and compares them with libvpx (profiles 0 and 1) or ffmpeg (2 and 3)
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
# Usage: random.sh <directory with vp9_gen and vp9_cmp> first-seed last-seed [jobs]
set -u
ulimit -c 0
one() {
    local bin=$1 s=$2 b info dec=libvpx-vp9 result
    b=$bin/random-$$-$s
    info=$(timeout 60 "$bin/vp9_gen" "$s" "$b.ivf") || { echo "FAIL seed $s: generator"; return; }
    [[ $info == *"profile "[23]* ]] && dec=vp9
    timeout 60 ffmpeg -nostdin -y -v error -threads 1 -c:v $dec -i "$b.ivf" -fps_mode passthrough -noautoscale \
        -f rawvideo "$b.yuv" 2> "$b.err"
    if result=$(timeout 60 "$bin/vp9_cmp" "$b.ivf" "$b.yuv"); then
        echo "OK $dec $info"
    else
        echo "FAIL $dec $info"; head -3 <<< "$result"; head -2 "$b.err"
    fi
    rm -f "$b.ivf" "$b.yuv" "$b.err"
}
export -f one
seq "$2" "$3" | xargs -P "${4:-4}" -I{} bash -c 'one "$0" {}' "$1"
