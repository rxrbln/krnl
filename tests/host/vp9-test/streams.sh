#!/bin/bash
# streams.sh: makes the VP9 test streams and their reference frames with ffmpeg and its libvpx-vp9
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
# Usage: streams.sh <directory> [name pattern]
set -u
out=$1; only=${2:-*}; mkdir -p "$out"
ulimit -c 0
F="ffmpeg -nostdin -y -v error"

# name, source filter, encoder arguments
enc() {
    local name=$1 src=$2; shift 2
    # shellcheck disable=SC2053
    [[ $name == $only ]] || return 0
    [ -s "$out/$name.yuv" ] && return 0
    local pass=()
    if [ "$1" = 2pass ]; then
        shift
        $F -f lavfi -i "$src" -c:v libvpx-vp9 -threads 2 "$@" -pass 1 -passlogfile "$out/$name.log" -f null - || echo "$name: pass 1 failed"
        pass=(-pass 2 -passlogfile "$out/$name.log")
    fi
    $F -f lavfi -i "$src" -c:v libvpx-vp9 -threads 2 "$@" "${pass[@]}" "$out/$name.webm" || { echo "$name: encoder failed"; return 1; }
    rm -f "$out/$name.log"*
    ref "$name"
}
ref() { $F -c:v libvpx-vp9 -i "$out/$1.webm" -fps_mode passthrough -noautoscale -f rawvideo "$out/$1.yuv" || echo "$1: reference failed"; }

T() { echo "testsrc2=size=$1:rate=25,format=${3:-yuv420p},trim=end_frame=$2"; }
# Moving picture with noise, texture and slow zoom, for all kinds of blocks and vectors
M() { echo "mandelbrot=size=$1:rate=25:start_scale=0.3:end_scale=0.05:end_pts=60,noise=alls=${4:-6}:allf=t,format=${3:-yuv420p},trim=end_frame=$2"; }

for s in 1x1 2x2 3x5 8x8 9x7 16x16 17x33 31x65 64x64 66x66 130x34 35x130; do
    enc "key-$s" "$(M $s 3)" -g 1 -crf 20 -b:v 0
    enc "size-$s" "$(M $s 12)" -crf 25 -b:v 0
done
enc key-352x288 "$(M 352x288 4)" -g 1 -crf 30 -b:v 0
enc key-360 "$(T 640x360 3)" -g 1 -crf 10 -b:v 0
enc inter-1 "$(T 352x288 2)" -crf 30 -b:v 0 -auto-alt-ref 0 -lag-in-frames 0
enc inter-10 "$(M 352x288 10)" -crf 30 -b:v 0 -auto-alt-ref 0 -lag-in-frames 0
enc par-off "$(M 352x288 20)" -crf 30 -b:v 0 -frame-parallel 0
enc par-on "$(M 352x288 20)" -crf 30 -b:v 0 -frame-parallel 1
enc resil "$(M 352x288 20)" -crf 30 -b:v 0 -error-resilient default
enc resil-arf "$(M 352x288 40)" -crf 30 -b:v 0 -error-resilient default -auto-alt-ref 1 -lag-in-frames 16
enc arf-1p "$(M 352x288 60)" -crf 32 -b:v 0 -auto-alt-ref 1 -lag-in-frames 25
enc arf-2p "$(M 352x288 60)" 2pass -crf 32 -b:v 0 -auto-alt-ref 1 -lag-in-frames 25
enc arf-6 "$(M 352x288 80)" 2pass -crf 36 -b:v 0 -auto-alt-ref 6 -lag-in-frames 25
enc arf-test "$(T 640x360 60)" 2pass -b:v 400k -auto-alt-ref 1 -lag-in-frames 25
enc lossless "$(M 178x146 8)" -lossless 1
enc lossless-t "$(T 320x180 8)" -lossless 1
enc q-low "$(M 352x288 10 yuv420p 20)" -crf 63 -b:v 0
enc q-high "$(M 352x288 6 yuv420p 30)" -crf 1 -b:v 0 -qmin 0 -qmax 2
enc q-zero "$(M 352x288 4 yuv420p 60)" -crf 0 -b:v 0 -qmin 0 -qmax 1
enc best "$(M 352x288 12)" -deadline best -crf 24 -b:v 0
enc rt-8 "$(M 640x360 20)" -deadline realtime -cpu-used 8 -b:v 500k
enc rt-0 "$(M 352x288 20)" -deadline realtime -cpu-used 0 -b:v 300k
enc screen "$(T 640x360 20)" -tune-content screen -deadline realtime -cpu-used 5 -b:v 500k
enc film "$(M 352x288 20)" -tune-content film -crf 30 -b:v 0
for a in 1 2 3 4; do enc "aq-$a" "$(M 640x360 20)" -aq-mode $a -b:v 300k; done
enc aq-rt "$(M 640x360 40)" -aq-mode 3 -deadline realtime -cpu-used 6 -b:v 250k -g 30
enc aq-2p "$(M 352x288 60)" 2pass -aq-mode 2 -b:v 200k -auto-alt-ref 1
enc sharp "$(M 352x288 12)" -crf 40 -b:v 0 -sharpness 5
enc static "color=gray:size=352x288:rate=25,format=yuv420p,trim=end_frame=20" -crf 30 -b:v 0
enc tiles-c "$(M 1280x360 8)" -tile-columns 2 -crf 34 -b:v 0
enc tiles-r "$(M 640x360 8)" -tile-rows 2 -crf 34 -b:v 0
enc tiles-rc "$(M 1100x500 10)" -tile-columns 2 -tile-rows 1 -crf 34 -b:v 0 -frame-parallel 1
enc tiles-key "$(M 1100x500 2)" -g 1 -tile-columns 2 -tile-rows 2 -crf 34 -b:v 0
enc row-mt "$(M 640x360 12)" -row-mt 1 -crf 34 -b:v 0
enc gop "$(M 352x288 60)" -g 15 -crf 34 -b:v 0
enc hd "$(M 1920x1080 12)" -tile-columns 2 -crf 34 -b:v 0
enc wide "$(T 4200x72 4)" -crf 34 -b:v 0 # more than 4096 samples need tile columns
# More than 8 bits only if libvpx was built for it, ffmpeg silently encodes 8 bits otherwise: see random.sh
for f in yuv422p yuv440p yuv444p gbrp; do
    enc "fmt-$f" "$(M 178x146 12 $f)" -crf 24 -b:v 0
    enc "fmtq-$f" "$(M 178x146 3 $f 40)" -crf 1 -b:v 0 -qmin 0 -qmax 4
    enc "fmtl-$f" "$(M 98x66 4 $f)" -lossless 1
done
