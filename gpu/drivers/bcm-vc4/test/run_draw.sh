#!/bin/sh
# Builds and runs the host test of the VideoCore IV pipe on the V3D model: run_draw.sh [test [bus alias]], all for both aliases
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
O=$PWD/objs/bcm-vc4-draw
src=gpu/drivers/bcm-vc4
mkdir -p $O/tmp && rm -f $O/draw_test || exit 1
export TMPDIR=$O/tmp
. scripts/host-objs.sh
(. scripts/host-rivr.sh) || exit 1
F="-std=c++20 -O2 -ffp-contract=off -g -Wall -Wextra -Wno-missing-field-initializers -fsanitize=address,undefined -fno-sanitize=vptr -fno-sanitize-recover=undefined"
F="$F -Iinclude -Iuser -Igpu -isystem rivr -isystem rivr/comp"
SRC="$src/cg_isel.cc $src/cg_ra.cc $src/cg_sched.cc $src/qpu.cc $src/cl_decode.cc $src/tiling.cc $src/texture.cc $src/power.cc $src/job.cc $src/state.cc
    $src/batch.cc $src/draw.cc $src/clear.cc $src/query.cc $src/pipe.cc $src/selftest.cc $src/test/draw_test.cc gpu/core/util/fallback_geom.cc
    gpu/core/shader/ir.cc gpu/core/shader/interp.cc gpu/core/shader/jit.cc gpu/core/pipe.cc gpu/core/util/sw_pipe*.cc gpu/core/util/sw_2d*.cc
    gpu/core/util/sw_tess.cc gpu/core/util/sw_tex.cc gpu/core/util/sw_compute.cc tests/host/shader-test/host_usr.cc"
objs=""
for f in $SRC; do
    host_obj "$f" ${CXX:-g++} $F
    objs="$objs $host_o"
done
host_wait || exit 1
${CXX:-g++} -fsanitize=address,undefined $objs rivr/build/librivr.a -lpthread -o $O/draw_test || exit 1
[ $# -gt 0 ] && exec $O/draw_test "$@"
$O/draw_test "" 40000000 && exec $O/draw_test
