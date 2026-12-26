#!/bin/sh
# Builds and runs the host tests of the Adreno ir3 code generator: run_ir3_cg.sh [seed]
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
mkdir -p objs/ir3-cg-test
. scripts/host-objs.sh
. scripts/host-rivr.sh
# no contraction: the emulator rounds every float operation as the hardware does
export IR3_FLAGS="-std=c++20 -O2 -g -Wall -Wextra -Werror -ffp-contract=off -fno-rtti -fsanitize=address,undefined -fno-sanitize-recover=undefined -Iinclude -Iuser -Igpu -I. -isystem rivr -isystem rivr/comp"
d=gpu/drivers/qcom-adreno
common="gpu/core/shader/ir.cc gpu/core/shader/interp.cc gpu/core/shader/jit.cc gpu/core/shader/spirv.cc $(ls gpu/core/shader/glsl/*.cc | tr '\n' ' ')
      $d/ir3_isa.cc $d/ir3_cg.cc $d/ir3_ra.cc $d/ir3_emit.cc $d/test/ir3_emu.cc"
objs=""
for f in $common; do
    host_obj "$f" ${CXX:-g++} $IR3_FLAGS
    objs="$objs $host_o"
done
cg_objs=$objs gfx_objs=$objs
for f in $d/cs.cc $d/test/ir3_cg_test.cc; do host_obj "$f" ${CXX:-g++} $IR3_FLAGS; cg_objs="$cg_objs $host_o"; done
for f in $d/prog.cc $d/test/ir3_gfx_test.cc; do host_obj "$f" ${CXX:-g++} $IR3_FLAGS; gfx_objs="$gfx_objs $host_o"; done
host_wait || exit 1
link() { # binary, objects
    bin=objs/ir3-cg-test/$1
    shift
    rm -f "$bin"
    ${CXX:-g++} -fsanitize=address,undefined "$@" rivr/build/librivr.a -lpthread -o "$bin"
}
link ir3_cg_test $cg_objs || exit 1
link ir3_gfx_test $gfx_objs || exit 1
# rivr targets and the glsl prelude cache live as long as the process
export ASAN_OPTIONS="detect_leaks=0 ${ASAN_OPTIONS}"
objs/ir3-cg-test/ir3_gfx_test "$@" & gfx=$!
objs/ir3-cg-test/ir3_cg_test "$@"; cg=$?
wait $gfx; g=$?
[ $cg -eq 0 ] && [ $g -eq 0 ]
