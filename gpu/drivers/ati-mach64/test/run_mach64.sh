#!/bin/sh
# Builds and runs the host test of the Mach64 driver: run_mach64.sh [scenes per card [seed]]
# M64_NOTES=1 lists the notes of missing modes, M64_TRACE="Rage Pro, DMA, scene 3" traces one scene
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
. scripts/host-objs.sh
mkdir -p objs/mach64-test
. scripts/host-rivr.sh
flags="-std=c++20 -ffp-contract=off -O2 -g -Wall -Wextra -fno-rtti -Igpu/drivers/ati-mach64/test/shadow -Iinclude -Iuser -Igpu -Ii2c -I. -isystem rivr -isystem rivr/comp -fsanitize=address,undefined -fno-sanitize-recover=undefined -fno-omit-frame-pointer"
objs=""
for f in gpu/core/shader/ir.cc gpu/core/shader/interp.cc gpu/core/shader/jit.cc gpu/core/shader/spirv.cc gpu/core/shader/glsl/*.cc gpu/core/util/sw_pipe.cc gpu/core/util/sw_pipe_*.cc gpu/core/util/sw_tess.cc gpu/core/util/sw_tex.cc \
         gpu/core/util/sw_2d.cc gpu/core/util/sw_2d_jit.cc gpu/core/util/sw_compute.cc gpu/core/pipe.cc gpu/drivers/common/tnl.cc \
         gpu/drivers/common/mode.cc i2c/core/algo_bit.cc i2c/core/core.cc gpu/gpu-srv/pipe_srv.cc gpu/gpu-srv/sw_backend.cc gpu/gpu-srv/draw2d.cc gpu/gpu-srv/draw2d_fs.cc \
         gpu/drivers/ati-mach64/test/mach64_test.cc; do
    extra=""
    case "$f" in *mach64_test.cc) extra="-Wno-unused-function" ;; esac
    host_obj "$f" ${CXX:-g++} $flags $extra
    objs="$objs $host_o"
done
host_wait || exit 1
${CXX:-g++} -fsanitize=address,undefined $objs rivr/build/librivr.a -lpthread -o objs/mach64-test/mach64_test || exit 1
exec objs/mach64-test/mach64_test "$@"
