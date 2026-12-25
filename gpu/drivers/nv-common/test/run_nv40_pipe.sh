#!/bin/sh
# Builds and runs the host test of the NV30 / NV40 pipe layer against the software pipe:
# run_nv40_pipe.sh [rounds [seed [device]]]
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
out=objs/nv-common-pipe
d=gpu/drivers/nv-common
mkdir -p $out/tmp || exit 1
export TMPDIR=$PWD/$out/tmp
. scripts/host-objs.sh
nice -n 10 sh scripts/host-rivr.sh || exit 1
flags="-std=c++20 -O1 -g -Wall -Wextra -Werror -Wno-missing-field-initializers -ffp-contract=off -fno-rtti -Iinclude -Iuser -Igpu -I. -isystem rivr -isystem rivr/comp -fsanitize=address,undefined -fno-sanitize=vptr -fno-sanitize-recover=undefined -fno-omit-frame-pointer"
srcs="gpu/core/shader/ir.cc gpu/core/shader/interp.cc gpu/core/shader/jit.cc gpu/core/shader/spirv.cc gpu/core/shader/webs.cc $(echo gpu/core/shader/glsl/*.cc)
      gpu/core/util/sw_pipe.cc $(echo gpu/core/util/sw_pipe_*.cc) gpu/core/util/sw_tess.cc gpu/core/util/prim_aa.cc gpu/core/util/sw_tex.cc gpu/core/util/sw_2d.cc gpu/core/util/sw_2d_jit.cc gpu/core/util/sw_compute.cc gpu/core/pipe.cc
      $d/fp/compile.cc $d/vp/compile.cc $d/vp/ra.cc $d/vp/emit.cc $d/test/nv40_pipe_test.cc"
objs=""
for f in $srcs; do
    host_obj "$f" ${CXX:-g++} $flags
    objs="$objs $host_o"
done
host_wait || exit 1
${CXX:-g++} -fsanitize=address,undefined $objs rivr/build/librivr.a -lpthread -o $out/nv40_pipe_test || exit 1
export ASAN_OPTIONS="detect_leaks=0 ${ASAN_OPTIONS}"
exec $out/nv40_pipe_test "$@"
