#!/bin/sh
# Host test of the vivante-gc draws against the shared software pipe: run_draw.sh [scenes per core [seed]]
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
out=objs/vivante-gc-test/draw
src=gpu/drivers/vivante-gc
mkdir -p $out || exit 1
. scripts/host-objs.sh
. scripts/host-rivr.sh
flags="-std=c++20 -ffp-contract=off -O1 -g -Wall -Wextra -Werror -fno-rtti -DKRNL_HOST_TEST -Iinclude -isystem user -Igpu -isystem rivr -isystem rivr/comp \
-fsanitize=address,undefined -fno-sanitize-recover=undefined"
files="$src/test/draw_test.cc $src/draw.cc $src/pipe.cc $src/batch.cc $src/hwdb.cc $src/cg.cc $src/tex.cc gpu/core/pipe.cc \
gpu/core/shader/ir.cc gpu/core/shader/interp.cc gpu/core/shader/jit.cc gpu/core/util/sw_pipe.cc $(ls gpu/core/util/sw_pipe_*.cc) \
gpu/core/util/sw_tex.cc gpu/core/util/sw_tess.cc gpu/core/util/sw_compute.cc gpu/core/util/sw_2d.cc gpu/core/util/sw_2d_jit.cc \
gpu/core/util/line_vs.cc gpu/core/util/prim_aa.cc"
objs=""
for f in $files; do
    host_obj "$f" ${CXX:-g++} $flags
    objs="$objs $host_o"
done
host_wait || exit 1
${CXX:-g++} -fsanitize=address,undefined $objs rivr/build/librivr.a -lpthread -o $out/draw_test || exit 1
exec $out/draw_test "$@"
