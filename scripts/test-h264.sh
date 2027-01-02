#!/bin/sh
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
# Reproducible software-only coverage. Pass a directory to keep the guest
# inputs and packed native reference output for hardware comparison.
set -eu
cd "$(dirname "$0")/.."
drv=gpu/drivers/amd-rdna
decode="gpu/video/decode.cc gpu/video/annexb.cc gpu/video/h264.cc gpu/video/hevc.cc gpu/video/av1.cc gpu/video/jpeg.cc gpu/video/framing.cc \
    gpu/video/mpeg2.cc gpu/video/mpeg4.cc gpu/video/vc1.cc gpu/video/vp9.cc"
if [ "$#" -gt 0 ]; then
    dir=$1
    mkdir -p "$dir"
else
    dir=$(mktemp -d)
    trap 'rm -rf "$dir"' EXIT
fi
${CXX:-c++} -std=c++20 -O2 -Wall -Wextra -Iinclude -Iuser -Igpu \
    -fsanitize=address,undefined -fno-sanitize-recover=all \
    "$drv/test/vcn_test.cc" "$drv/rdna_vcn_packets.cc" $decode -o "$dir/vcn-test"
for p in baseline main high pyramid refs; do
    profile=$p
    params=ref=1:bframes=0:weightp=0:slices=1
    case $p in
        pyramid) profile=high; params=ref=3:bframes=3:slices=4:b-adapt=0 ;;
        refs) profile=high; params=ref=6:bframes=0:slices=3 ;;
    esac
    ffmpeg -nostdin -y -loglevel error -f lavfi -i testsrc2=size=320x238:rate=30 \
        -frames:v 35 -c:v libx264 -threads 1 -profile:v "$profile" \
        -x264-params "$params:aud=1:keyint=20" -f h264 "$dir/$p.h264"
    ffmpeg -nostdin -y -loglevel error -i "$dir/$p.h264" -pix_fmt nv12 -f rawvideo "$dir/$p.nv12"
done
"$dir/vcn-test" "$dir/baseline.h264" "$dir/main.h264" "$dir/high.h264" "$dir/pyramid.h264" "$dir/refs.h264"

. scripts/host-rivr.sh
for shader in nv12 rgb; do
    ${CXX:-c++} -std=c++20 -O0 -Wall -Wextra -Werror -ffunction-sections -Wl,--gc-sections \
        -Iinclude -Iuser -Igpu -isystem rivr -isystem rivr/comp "$drv/test/${shader}_test.cc" "$drv/rdna_cg.cc" \
        gpu/video/convert.cc gpu/video/nv12.cc gpu/video/rgb.cc \
        gpu/core/shader/ir.cc gpu/core/shader/interp.cc gpu/core/shader/jit.cc gpu/core/pipe.cc rivr/build/librivr.a -lpthread -o "$dir/$shader-test"
    "$dir/$shader-test"
done

ffmpeg -nostdin -y -loglevel error -f lavfi -i testsrc2=size=320x238:rate=30 \
    -frames:v 40 -c:v libx265 -x265-params 'log-level=error:pools=none:frame-threads=1:aud=1:repeat-headers=1:open-gop=0:keyint=20:ref=3:bframes=3' -f hevc "$dir/main.hevc"
ffmpeg -nostdin -y -loglevel error -f lavfi -i testsrc2=size=320x240:rate=30 \
    -frames:v 40 -c:v libaom-av1 -cpu-used 8 -threads 1 -usage realtime -lag-in-frames 0 -g 20 -f ivf "$dir/main.ivf"
for clip in main.hevc main.ivf; do
    ffmpeg -nostdin -y -loglevel error -i "$dir/$clip" -pix_fmt nv12 -f rawvideo "$dir/$clip.nv12"
done

for codec in hevc av1; do
    clip=main.hevc
    sources="gpu/video/annexb.cc gpu/video/hevc.cc $drv/rdna_hevc.cc"
    if [ "$codec" = av1 ]; then
        clip=main.ivf
        sources="gpu/video/av1.cc $drv/rdna_av1.cc $drv/rdna_av1_cdf.cc"
    fi
    ${CXX:-c++} -std=c++20 -O2 -Wall -Wextra -Werror -Iinclude -Iuser -Igpu \
        -fsanitize=address,undefined -fno-sanitize-recover=all \
        "$drv/test/${codec}_vcn_test.cc" "$drv/rdna_vcn_packets.cc" $sources -o "$dir/$codec-test"
    "$dir/$codec-test" "$dir/$clip"
done

for fmt in yuv420p10le yuv444p; do
    make_sample() {
        ffmpeg -nostdin -y -loglevel error -f lavfi -i "testsrc2=size=320x240:rate=30,format=$fmt" -frames:v 40 "$@"
    }
    make_sample -c:v libx265 -preset veryfast \
        -x265-params 'log-level=error:pools=none:frame-threads=1:aud=1:repeat-headers=1:open-gop=0:ref=3:bframes=3:keyint=20' \
        -f hevc "$dir/$fmt.hevc"
    make_sample -c:v libaom-av1 -cpu-used 8 -threads 1 -usage realtime -lag-in-frames 0 -g 20 -f ivf "$dir/$fmt.ivf"
done
for ext in hevc ivf; do
    ffmpeg -nostdin -y -loglevel error -i "$dir/yuv420p10le.$ext" -pix_fmt p010le -f rawvideo "$dir/yuv420p10le.$ext.p010"
done
${CXX:-c++} -std=c++20 -O2 -Wall -Wextra -Werror -Iinclude -Iuser -Igpu \
    -fsanitize=address,undefined -fno-sanitize-recover=all "$drv/test/p010_test.cc" \
    "$drv/rdna_vcn_packets.cc" "$drv/rdna_hevc.cc" "$drv/rdna_av1.cc" $decode -o "$dir/p010-test"
"$dir/p010-test" "$dir/yuv420p10le.hevc" "$dir/yuv420p10le.ivf" "$dir/yuv444p.hevc" "$dir/yuv444p.ivf" \
    "$dir/main.hevc" "$dir/main.ivf"

"$drv/test/jpeg_mono_test.sh" "$dir"

# Optional physical test vectors. The nine NV12 references use about 370 MiB.
if [ "${2:-}" = --large ]; then
    large_clip() {
        ffmpeg -nostdin -y -loglevel error -f lavfi -i "testsrc2=size=$size:rate=30" -frames:v 5 "$@"
    }
    for size in 2560x1440 3440x1440 3840x2160; do
        large_clip -c:v libx264 -threads 3 -preset veryfast -x264-params 'aud=1:ref=3:bframes=3' \
            -f h264 "$dir/$size.h264"
        large_clip -c:v libx265 -preset veryfast \
            -x265-params 'log-level=error:pools=none:frame-threads=1:aud=1:repeat-headers=1:open-gop=0:ref=3:bframes=3' \
            -f hevc "$dir/$size.hevc"
        large_clip -c:v libaom-av1 -cpu-used 8 -threads 1 -usage realtime -lag-in-frames 0 \
            -f ivf "$dir/$size.ivf"
        for ext in h264 hevc ivf; do
            ffmpeg -nostdin -y -loglevel error -i "$dir/$size.$ext" -pix_fmt nv12 \
                -f rawvideo "$dir/$size.$ext.nv12"
        done
    done
fi
