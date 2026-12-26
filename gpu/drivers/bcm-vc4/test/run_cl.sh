#!/bin/sh
# Builds and runs the host test of the VideoCore IV packets and memory layouts
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
out=objs/bcm-vc4-cl src=gpu/drivers/bcm-vc4
mesa=${MESA_DIR:-$HOME/src/mesa}
mkdir -p $out/tmp && rm -f $out/cl_test || exit 1
export TMPDIR=$PWD/$out/tmp
mesa_flags= mesa_objs=
if [ -f "$mesa/src/gallium/drivers/vc4/vc4_tiling.c" ] && command -v python3 >/dev/null 2>&1; then
    python3 "$mesa/src/broadcom/cle/gen_pack_header.py" "$mesa/src/broadcom/cle/vc4_packet.xml" 21 > $out/v3d_packet_v21_pack.h || exit 1
    # Mesa's copies without its screen, context and pipe state
    cat > $out/mesa_tiling.c <<'C'
#include <assert.h>
#include <string.h>
#include <strings.h>
#include "util/macros.h"
#include "util/u_math.h"
#define VC4_SCREEN_H
#define VC4_CONTEXT_H
#define PIPE_STATE_H
struct pipe_box { int32_t x, width; int16_t y, height, z, depth; };
#define VC4_TILING_FORMAT_LINEAR 0
#define VC4_TILING_FORMAT_T 1
#define VC4_TILING_FORMAT_LT 2
#include "vc4_tiling.c"
#include "vc4_tiling_lt.c"
void mesa_store_tiled(void *dst, uint32_t dst_stride, void *src, uint32_t src_stride, uint8_t lt, int cpp, int x, int y, int w, int h)
{
    struct pipe_box box = {0};
    box.x = x, box.y = y, box.width = w, box.height = h, box.depth = 1;
    vc4_store_tiled_image(dst, dst_stride, src, src_stride, lt ? VC4_TILING_FORMAT_LT : VC4_TILING_FORMAT_T, cpp, &box);
}
C
    mesa_inc="-DUTIL_ARCH_LITTLE_ENDIAN=1 -DUTIL_ARCH_BIG_ENDIAN=0 -isystem $out -isystem $mesa/src -isystem $mesa/include -isystem $mesa/src/broadcom"
    ${CC:-gcc} -std=gnu11 -O1 -w -DHAVE_STRUCT_TIMESPEC -DHAVE_PTHREAD $mesa_inc -I$mesa/src/gallium/include -I$mesa/src/gallium/drivers/vc4 \
        -c $out/mesa_tiling.c -o $out/mesa_tiling.o || exit 1
    mesa_flags="-DVC4_MESA_CHECK $mesa_inc" mesa_objs=$out/mesa_tiling.o
else
    echo "Mesa sources or python3 not found: Mesa comparison skipped"
fi
${CXX:-g++} -std=c++20 -O1 -g -Wall -Wextra -Wno-missing-field-initializers -Werror -fsanitize=address,undefined -fno-sanitize-recover=undefined -Iinclude -Iuser -Igpu $mesa_flags \
    $src/tiling.cc $src/cl_decode.cc $src/test/cl_test.cc $mesa_objs -o $out/cl_test || exit 1
exec $out/cl_test
