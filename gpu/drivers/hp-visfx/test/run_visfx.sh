#!/bin/sh
# Builds and runs the host test of the VISUALIZE-FX driver: run_visfx.sh [rounds [seed]]
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
mkdir -p objs/visfx-test
. scripts/host-rivr.sh
. scripts/host-objs.sh
export VISFX_FLAGS="-std=c++20 -ffp-contract=off -O2 -g -Wall -Wextra -fno-rtti -Igpu/drivers/hp-visfx/test/shadow -Iinclude -Iuser -Igpu -Ii2c -I. -isystem rivr -isystem rivr/comp -fsanitize=address,undefined -fno-sanitize-recover=undefined -fno-omit-frame-pointer"
srcs="gpu/core/shader/ir.cc gpu/core/shader/interp.cc gpu/core/shader/jit.cc gpu/core/shader/spirv.cc $(ls gpu/core/shader/glsl/*.cc) gpu/core/util/sw_pipe.cc $(ls gpu/core/util/sw_pipe_*.cc) gpu/core/util/sw_tess.cc gpu/core/util/sw_tex.cc
      gpu/core/util/sw_2d.cc gpu/core/util/sw_2d_jit.cc gpu/core/util/sw_compute.cc gpu/core/pipe.cc gpu/drivers/common/tnl.cc
      gpu/drivers/common/mode.cc gpu/drivers/common/agp.cc i2c/core/algo_bit.cc i2c/core/core.cc gpu/gpu-srv/pipe_srv.cc gpu/gpu-srv/sw_backend.cc
      gpu/gpu-srv/draw2d.cc gpu/gpu-srv/draw2d_fs.cc gpu/drivers/hp-visfx/test/visfx_test.cc"
objs=""
for f in $srcs; do
    host_obj "$f" ${CXX:-g++} $VISFX_FLAGS -Wno-unused-function
    objs="$objs $host_o"
done
host_wait || exit 1
${CXX:-g++} -fsanitize=address,undefined $objs rivr/build/librivr.a -lpthread -o objs/visfx-test/visfx_test || exit 1
exec objs/visfx-test/visfx_test "$@"
