#!/bin/sh
# Builds and runs the host test of the PowerVR PCX2 driver: run_pcx.sh [rounds [seed]]
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
. scripts/host-objs.sh
mkdir -p objs/pcx-test
[ -f rivr/build/librivr.a ] || make -C rivr -j4 build/librivr.a || exit 1
flags="-std=c++20 -ffp-contract=off -O2 -g -Wall -Wextra -fno-rtti -Igpu/drivers/powervr-pcx/test/shadow -Iinclude -Iuser -Igpu -Ii2c -I. -isystem rivr -isystem rivr/comp -fsanitize=address,undefined -fno-sanitize-recover=undefined -fno-omit-frame-pointer"
objs=""
for f in gpu/core/shader/ir.cc gpu/core/shader/interp.cc gpu/core/shader/jit.cc gpu/core/shader/spirv.cc gpu/core/shader/glsl/*.cc gpu/core/util/sw_pipe.cc gpu/core/util/sw_pipe_*.cc gpu/core/util/sw_tess.cc gpu/core/util/sw_tex.cc \
         gpu/core/util/sw_2d.cc gpu/core/util/sw_2d_jit.cc gpu/core/util/sw_compute.cc gpu/core/pipe.cc gpu/drivers/common/tnl.cc \
         gpu/drivers/common/mode.cc gpu/drivers/common/agp.cc i2c/core/algo_bit.cc i2c/core/core.cc gpu/gpu-srv/pipe_srv.cc gpu/gpu-srv/sw_backend.cc gpu/gpu-srv/draw2d.cc gpu/gpu-srv/draw2d_fs.cc \
         gpu/drivers/powervr-pcx/driver.cc gpu/drivers/powervr-pcx/pcx_hw.cc gpu/drivers/powervr-pcx/pcx_render.cc gpu/drivers/powervr-pcx/pcx_scene.cc gpu/drivers/powervr-pcx/pcx_tsp.cc \
         gpu/drivers/powervr-pcx/pcx_tex.cc gpu/drivers/powervr-pcx/pcx_texfmt.cc gpu/drivers/powervr-pcx/pcx_tables.cc gpu/drivers/powervr-pcx/pcx_3d.cc \
         gpu/drivers/powervr-pcx/test/pcx_test.cc; do
    extra=""
    case "$f" in *pcx_test.cc) extra="-Wno-unused-function" ;; esac
    host_obj "$f" ${CXX:-g++} $flags $extra
    objs="$objs $host_o"
done
host_wait || exit 1
${CXX:-g++} -fsanitize=address,undefined $objs rivr/build/librivr.a -lpthread -o objs/pcx-test/pcx_test || exit 1
exec objs/pcx-test/pcx_test "$@"
