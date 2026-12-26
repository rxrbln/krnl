#!/bin/sh
# Builds and runs the host test of AGX blending against the software pipeline: run_blend.sh [random cases]
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
out=objs/host/apple-agx-blend
src=gpu/drivers/apple-agx
mkdir -p $out/tmp || exit 1
export TMPDIR=$PWD/$out/tmp
. scripts/host-objs.sh
. scripts/host-rivr.sh
export BLEND_FLAGS="-std=c++20 -ffp-contract=off -O1 -g -MD -Wall -Wextra -Werror -Wno-missing-field-initializers -fsanitize=address,undefined -fno-sanitize=vptr -fno-sanitize-recover=undefined -Iinclude -Iuser -Igpu -I. -isystem rivr -isystem rivr/comp"
drv="$src/isa.cc $src/cg.cc $src/cg_ra.cc $src/desc.cc $src/format.cc $src/layout.cc $src/encode.cc"
core="gpu/core/pipe.cc gpu/core/shader/ir.cc gpu/core/util/prim_aa.cc gpu/core/util/line_vs.cc gpu/core/shader/interp.cc gpu/core/shader/jit.cc gpu/core/util/sw_pipe.cc \
$(ls gpu/core/util/sw_pipe_*.cc | tr '\n' ' ') gpu/core/util/sw_tex.cc gpu/core/util/sw_tess.cc gpu/core/util/sw_compute.cc gpu/core/util/sw_2d.cc gpu/core/util/sw_2d_jit.cc"
srcs="$drv $core $src/test/blend_test.cc"
objs=""
for f in $srcs; do
    host_obj "$f" ${CXX:-g++} $BLEND_FLAGS
    objs="$objs $host_o"
done
host_wait || exit 1
${CXX:-g++} -fsanitize=address,undefined $objs rivr/build/librivr.a -lpthread -o $out/blend_test || exit 1
exec $out/blend_test "$@"
