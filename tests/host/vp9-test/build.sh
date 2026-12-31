#!/bin/sh
# build.sh: VP9 decoder tests -> objs/host/vp9-test/{vp9_cmp,vp9_gen,vp9_fuzz}
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
# Usage: build.sh [run]; run needs ffmpeg with libvpx-vp9 and compares all streams
cd "$(dirname "$0")/../../.." || exit 1
T=tests/host/vp9-test O=objs/host/vp9-test; mkdir -p "$O"
F="-std=c++20 -g1 -Wall -Wextra -Werror -fno-exceptions -fno-rtti -Iinclude -Iuser -Ilib"
for p in vp9_cmp vp9_gen; do clang++ $F -O2 $T/$p.cc -o $O/$p || exit 1; done
g++ $F -O1 -fsanitize=address,undefined -fno-sanitize-recover=all $T/vp9_fuzz.cc -o $O/vp9_fuzz || exit 1
[ "$1" = run ] || exit 0
$T/streams.sh "$O/streams" || exit 1
{
    for f in "$O"/streams/*.webm; do timeout 60 "$O/vp9_cmp" "$f" "${f%.webm}.yuv"; done
    $T/random.sh "$O" 1 400
    timeout 300 "$O/vp9_fuzz" 1 1000 "$O"/streams/size-*.webm "$O"/streams/fmt*.webm || echo "FAIL damaged streams"
} | tee "$O/result.txt" | grep FAIL && exit 1
echo "all $(grep -c ^OK "$O/result.txt") VP9 tests passed"
