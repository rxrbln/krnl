#!/bin/sh
# GFX9 fixed-function vertex and fragment shaders through LLVM's Renoir decoder.
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
. scripts/host-objs.sh
sh scripts/host-rivr.sh || exit 1
drv=gpu/drivers/amd-gcn
out=objs/gcn-test/gfx9
mkdir -p "$out" || exit 1
objs=""
for src in "$drv"/test/gfx9_test.cc "$drv"/gcn_cg*.cc "$drv"/gcn_pipe_state.cc gpu/gl/gl_ff_src.cc gpu/core/shader/glsl/*.cc \
           gpu/core/shader/ir.cc gpu/core/shader/doubles.cc gpu/core/pipe.cc tests/host/shader-test/host_usr.cc; do
    host_obj "$src" "${CXX:-clang++}" -std=c++20 -O1 -ffunction-sections -fdata-sections -Iinclude -Iuser -Igpu -isystem rivr -isystem rivr/comp
    objs="$objs $host_o"
done
host_wait || exit 1
set -e
"${CXX:-clang++}" -Wl,--gc-sections $objs rivr/build/librivr.a -lpthread -o "$out/test"
"$out/test" > "$out/code"
llvm-mc -disassemble -arch=amdgcn -mcpu=gfx90c "$out/code" > "$out/asm" 2> "$out/errors"
if test -s "$out/errors"; then cat "$out/errors" >&2; exit 1; fi
# The alpha-test variant includes an extra exit for a fully discarded wave.
for op in 'exp pos0' 'exp mrt0' 'image_sample'; do
    test "$(grep -c "$op" "$out/asm")" = 4
done
for op in 'v_add_u32' 'v_mul_hi_u32' 'buffer_load_format_xyzw' 's_waitcnt lgkmcnt(0)' 'v_interp_p2_f32'; do
    grep -Fq "$op" "$out/asm" || { echo "missing $op"; exit 1; }
done
echo "GFX9 wave64 fixed-function shaders passed"
