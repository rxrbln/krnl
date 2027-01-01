#!/bin/sh
# streams.sh: makes still pictures with the tools of AV1, and their planes as dav1d decodes them
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
# Usage: streams.sh directory [photo.y4m]; needs ffmpeg, aomenc, SvtAv1EncApp and dav1d
O=$1 PHOTO=$2
mkdir -p "$O" || exit 1
ff() { ffmpeg -v error -nostdin -y -threads 1 "$@"; }
T="The quick brown fox jumps over the lazy dog 0123456789"
TEXT="drawtext=text='$T':fontsize=14:x=20:y=40:fontcolor=white:box=1:boxcolor=navy"
TEXT="$TEXT,drawtext=text='$T':fontsize=14:x=20:y=300:fontcolor=black:box=1:boxcolor=white"
TEXT="$TEXT,drawtext=text='$T':fontsize=14:x=200:y=200:fontcolor=black:box=1:boxcolor=white"
[ -s "$O/screen.y4m" ] || ff -f lavfi -i "testsrc2=s=640x360:d=1:r=1,$TEXT,drawbox=x=300:y=50:w=300:h=130:color=gray:t=fill" \
    -frames:v 1 -strict -1 -pix_fmt yuv444p12le "$O/screen.y4m" || exit 1
if [ "$PHOTO" ]; then cp "$PHOTO" "$O/photo.y4m"
elif [ ! -s "$O/photo.y4m" ]; then
    ff -f lavfi -i "mandelbrot=s=700x500:start_scale=0.01:start_x=-0.7436:start_y=0.1318,noise=alls=6:all_seed=7,gblur=0.6" \
        -frames:v 1 -strict -1 -pix_fmt yuv444p12le "$O/photo.y4m" || exit 1
fi

# name, source, pixel format, size, encoder, options
encode() {
    n=$O/$1 src=$O/$2.y4m fmt=$3 size=$4 enc=$5; shift 5
    [ -s "$n.yuv" ] && return
    ff -i "$src" -vf "crop=$size:0:0" -strict -1 -pix_fmt "$fmt" "$n.y4m" || echo "FAIL $n: source"
    case $fmt in *444p12*|*422*|*420p12*) profile=2;; *444*) profile=1;; *) profile=0;; esac
    case $fmt in *10le) bits=10;; *12le) bits=12;; *) bits=8;; esac
    # aomenc cannot set the subsampling of 12 bit samples, libaom in ffmpeg does
    case $enc$fmt in aomyuv4[24][24]p12le)
        enc=libaom-av1 p=enable-qm=0 q=0
        for a; do case $a in --cq-level=*) q=${a#*=};; *) p=$p:${a#--};; esac; done
        set -- -cpu-used 3 -still-picture 1 -crf $q -aom-params "$p" ;;
    esac
    case $enc in
    aom) timeout 200 aomenc --obu --limit=1 --threads=1 --profile=$profile --bit-depth=$bits --end-usage=q --cpu-used=3 "$@" -o "$n.obu" "$n.y4m" ;;
    svt) timeout 200 SvtAv1EncApp -i "$n.y4m" -n 1 --lp 1 "$@" -b "$n.ivf" && ff -i "$n.ivf" -c copy -f obu "$n.obu" ;;
    *) ff -i "$n.y4m" -frames:v 1 -c:v "$enc" "$@" -f obu "$n.obu" ;;
    esac > "$n.log" 2>&1 || { echo "FAIL $n: encoder"; tail -2 "$n.log"; }
    dav1d -q --threads 1 -i "$n.obu" -o "$n.yuv" || echo "FAIL $n: dav1d"
    rm -f "$n.y4m" "$n.log" "$n.ivf"
}
i=0
add() { # four at once
    encode "$@" &
    i=$((i + 1)); [ $((i % 4)) = 0 ] && wait
}

# Formats, bit depths and sizes
for f in yuv420p yuv422p yuv444p yuv420p10le yuv422p10le yuv444p10le yuv420p12le yuv422p12le yuv444p12le; do
    add "fmt-$f" photo $f 300:220 aom --cq-level=24
    add "low-$f" photo $f 300:220 aom --cq-level=55
    add "high-$f" photo $f 200:150 aom --cq-level=4
    add "lossless-$f" photo $f 120:90 aom --lossless=1
    add "screen-$f" screen $f 320:200 aom --cq-level=20 --tune-content=screen
    add "screen-lossless-$f" screen $f 160:120 aom --lossless=1 --tune-content=screen
done
for b in yuv420p yuv420p10le yuv420p12le; do add "mono-$b" photo $b 260:190 aom --monochrome --cq-level=30; done
for s in 1:1 2:3 7:5 8:8 9:17 16:64 33:31 63:65 65:63 129:127 130:258 257:66; do
    add "size-420-${s%:*}x${s#*:}" photo yuv420p $s aom --cq-level=20
    add "size-444-${s%:*}x${s#*:}" photo yuv444p $s aom --cq-level=20
    add "size-422-${s%:*}x${s#*:}" photo yuv422p10le $s aom --cq-level=20 --sb-size=128
done
# Tiles and superblocks
add tiles-2x2 photo yuv420p 640:480 aom --tile-columns=1 --tile-rows=1 --cq-level=30
add tiles-8x4 photo yuv444p 700:490 aom --tile-columns=3 --tile-rows=2 --cq-level=35 --sb-size=64
add tiles-groups photo yuv420p 640:480 aom --tile-columns=2 --tile-rows=2 --num-tile-groups=4 --cq-level=30
add tiles-sb128 photo yuv420p10le 700:490 aom --tile-columns=1 --tile-rows=1 --cq-level=40 --sb-size=128
add sb64 photo yuv420p 400:300 aom --sb-size=64 --cq-level=40
add sb128 photo yuv444p 400:300 aom --sb-size=128 --cq-level=45
add sb128-low photo yuv420p 690:470 aom --sb-size=128 --cq-level=63
# Tools
add no-filters photo yuv420p 300:220 aom --enable-cdef=0 --enable-restoration=0 --loopfilter-control=0 --cq-level=40
add only-loopfilter photo yuv444p 300:220 aom --enable-cdef=0 --enable-restoration=0 --cq-level=50
add only-cdef photo yuv420p 300:220 aom --enable-restoration=0 --loopfilter-control=0 --cq-level=45
add restoration photo yuv420p 690:480 aom --cq-level=30 --cpu-used=1
add restoration-444 photo yuv444p10le 690:480 aom --cq-level=45 --cpu-used=1
add restoration-12 photo yuv420p12le 500:300 aom --cq-level=40 --cpu-used=1
add sharpness photo yuv420p 300:220 aom --cq-level=45 --sharpness=3
add sharpness-6 photo yuv420p 300:220 aom --cq-level=45 --sharpness=6
for a in 1 2 3; do add "aq-$a" photo yuv420p 400:300 aom --aq-mode=$a --cq-level=35; done
for a in 1 2 3 5; do add "deltaq-$a" photo yuv420p 400:300 aom --deltaq-mode=$a --enable-tpl-model=1 --cq-level=35; done
add deltaq-lf photo yuv444p 400:300 aom --deltaq-mode=3 --delta-lf-mode=1 --cq-level=45 --usage=2 --cpu-used=3
add deltaq-aq photo yuv420p10le 400:300 aom --deltaq-mode=3 --delta-lf-mode=1 --aq-mode=1 --cq-level=45
for d in 9 11 13 16; do add "superres-$d" photo yuv420p 401:300 aom --superres-mode=1 --superres-denominator=$d --superres-kf-denominator=$d --cq-level=35; done
add superres-444 photo yuv444p10le 399:301 aom --superres-mode=1 --superres-kf-denominator=14 --cq-level=40 --tile-columns=1
add superres-12 photo yuv420p12le 398:200 aom --superres-mode=1 --superres-kf-denominator=12 --cq-level=40
add superres-none photo yuv420p 400:200 aom --superres-mode=1 --superres-kf-denominator=12 --cq-level=40 --enable-cdef=0
add qm photo yuv420p 400:300 aom --enable-qm=1 --qm-min=0 --qm-max=4 --cq-level=30
add qm-444 photo yuv444p10le 400:300 aom --enable-qm=1 --qm-min=3 --qm-max=10 --cq-level=40
add qm-12 photo yuv422p12le 400:300 aom --enable-qm=1 --qm-min=0 --qm-max=14 --enable-chroma-deltaq=1 --cq-level=50
add chroma-deltaq photo yuv444p 300:220 aom --enable-chroma-deltaq=1 --cq-level=30
for g in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16; do add "grain-$g" photo yuv420p 351:233 aom --film-grain-test=$g --cq-level=40; done
for f in yuv444p yuv422p yuv420p10le yuv444p10le yuv444p12le; do add "grain-$f" photo $f 351:233 aom --film-grain-test=3 --cq-level=40; done
add grain-mono photo yuv420p 351:233 aom --film-grain-test=2 --cq-level=40 --monochrome
add grain-superres photo yuv420p 351:233 aom --film-grain-test=5 --cq-level=40 --superres-mode=1 --superres-kf-denominator=12
add grain-identity photo yuv444p 351:233 aom --film-grain-test=2 --cq-level=40 --matrix-coefficients=identity
add reduced-tx photo yuv420p 300:220 aom --reduced-tx-type-set=1 --cq-level=30
add no-tx64 photo yuv420p 300:220 aom --enable-tx64=0 --cq-level=50
add no-cdf-update photo yuv420p 300:220 aom --cdf-update-mode=0 --cq-level=30
add no-edge-filter photo yuv420p 300:220 aom --enable-intra-edge-filter=0 --cq-level=30
add no-rect photo yuv420p 300:220 aom --enable-rect-partitions=0 --enable-rect-tx=0 --cq-level=30
add small-blocks photo yuv444p 200:150 aom --max-partition-size=8 --cq-level=30
add full-header photo yuv420p 300:220 aom --full-still-picture-hdr --cq-level=30
add video-header photo yuv420p 300:220 aom --force-video-mode=1 --cq-level=30 --timing-info=constant
add allintra photo yuv420p 500:400 aom --usage=2 --cpu-used=0 --cq-level=32
add best photo yuv444p 200:150 aom --cpu-used=0 --cq-level=32
# Screen content
add screen-sb128 screen yuv444p 640:360 aom --tune-content=screen --sb-size=128 --cq-level=30
add screen-sb64 screen yuv420p 640:360 aom --tune-content=screen --sb-size=64 --cq-level=10
add screen-tiles screen yuv420p 640:360 aom --tune-content=screen --tile-columns=1 --tile-rows=1 --cq-level=30
add screen-no-ibc screen yuv420p 640:360 aom --tune-content=screen --enable-intrabc=0 --cq-level=40
add screen-ibc screen yuv444p10le 640:360 aom --tune-content=screen --enable-palette=0 --cq-level=30 --cpu-used=1
add screen-ibc-420 screen yuv420p 640:360 aom --tune-content=screen --enable-palette=0 --cq-level=40 --cpu-used=1
add screen-ibc-422 screen yuv422p10le 639:359 aom --tune-content=screen --enable-palette=0 --cq-level=40 --cpu-used=1
# Other encoders
for q in 15 35 60; do
    add "svt-$q" photo yuv420p 400:300 svt --crf $q --preset 4
    add "svt10-$q" photo yuv420p10le 400:300 svt --crf $q --preset 2 --enable-variance-boost 1
done
add svt-screen screen yuv420p 640:360 svt --crf 30 --preset 3 --scm 1
add svt-grain photo yuv420p 400:300 svt --crf 30 --preset 6 --film-grain 20
add svt-superres photo yuv420p 400:300 svt --crf 30 --preset 6 --superres-mode 1 --superres-kf-denom 13
add svt-tiles photo yuv420p 700:490 svt --crf 30 --preset 6 --tile-columns 1 --tile-rows 1
add svt-qm photo yuv420p 400:300 svt --crf 40 --preset 6 --enable-qm 1 --qm-min 0
add svt-avif photo yuv420p10le 400:300 svt --crf 40 --preset 4 --avif 1
for f in yuv420p yuv444p yuv422p10le yuv444p12le; do
    add "rav1e-$f" photo $f 400:300 librav1e -qp 90 -speed 3
    add "rav1e-high-$f" photo $f 200:150 librav1e -qp 20 -speed 5
done
add rav1e-tiles photo yuv420p 700:490 librav1e -qp 120 -speed 6 -tile-columns 2 -tile-rows 2
add ffmpeg-aom photo yuv420p 400:300 libaom-av1 -crf 30 -cpu-used 4 -still-picture 1
wait
