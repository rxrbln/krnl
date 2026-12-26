#!/bin/sh
# Builds and runs the host test of the fixed-function level: run_fixed.sh [scenes per kind [seed [directory for images]]]
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
. scripts/host-objs.sh
test=${TEST:-fixed_test} # another test of the whole server
mkdir -p objs/fixed-test
. scripts/host-rivr.sh
flags="-std=c++20 -ffp-contract=off -O2 -g -Wall -Wextra -fno-rtti -Iinclude -Iuser -Igpu -Ii2c -I. -isystem rivr -isystem rivr/comp -fsanitize=address,undefined -fno-sanitize-recover=undefined -fno-omit-frame-pointer"
objs=""
for f in gpu/core/shader/ir.cc gpu/core/shader/interp.cc gpu/core/shader/jit.cc gpu/core/shader/glsl/*.cc gpu/core/shader/spirv.cc gpu/core/util/sw_pipe.cc gpu/core/util/sw_pipe_*.cc gpu/core/util/sw_tess.cc gpu/core/util/sw_tex.cc \
         gpu/core/util/sw_2d.cc gpu/core/util/sw_2d_jit.cc gpu/core/util/sw_compute.cc gpu/core/pipe.cc gpu/drivers/common/tnl.cc \
         gpu/drivers/common/mode.cc gpu/video/*.cc gpu/gpu-srv/pipe_srv.cc gpu/gpu-srv/sw_backend.cc gpu/gpu-srv/draw2d.cc gpu/gpu-srv/draw2d_fs.cc \
         gpu/gpu-srv/test/$test.cc; do
    host_obj "$f" ${CXX:-g++} $flags
    objs="$objs $host_o"
done
host_wait || exit 1
${CXX:-g++} -fsanitize=address,undefined $objs rivr/build/librivr.a -lpthread -o objs/fixed-test/$test || exit 1
exec objs/fixed-test/$test "$@"
