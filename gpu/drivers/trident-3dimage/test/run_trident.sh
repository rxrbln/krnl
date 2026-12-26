#!/bin/sh
# Builds and runs the host test of the Trident 3DImage driver: run_trident.sh [rounds per card [seed]]
# QUICK=1 rebuilds only the test itself against the objects of the last run; TRIDENT_VECTORS: the directory of the
# vector headers of mesa-remeber (default ~/src/mesa-remeber/tools)
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
. scripts/host-objs.sh
mkdir -p objs/trident-test
. scripts/host-rivr.sh
flags="-I${TRIDENT_VECTORS:-$HOME/src/mesa-remeber/tools} -std=c++20 -ffp-contract=off -O2 -g -Wall -Wextra -fno-rtti -Igpu/drivers/trident-3dimage/test/shadow -Iinclude -Iuser -Igpu -Ii2c -I. -isystem rivr -isystem rivr/comp -fsanitize=address,undefined -fno-sanitize-recover=undefined -fno-omit-frame-pointer"
objs=""
for f in gpu/core/shader/ir.cc gpu/core/shader/interp.cc gpu/core/shader/jit.cc gpu/core/shader/spirv.cc gpu/core/shader/glsl/*.cc gpu/core/util/sw_pipe.cc gpu/core/util/sw_pipe_*.cc gpu/core/util/sw_tess.cc gpu/core/util/sw_tex.cc \
         gpu/core/util/sw_2d.cc gpu/core/util/sw_2d_jit.cc gpu/core/util/sw_compute.cc gpu/core/pipe.cc gpu/drivers/common/tnl.cc \
         gpu/drivers/common/mode.cc gpu/drivers/common/agp.cc i2c/core/algo_bit.cc i2c/core/core.cc gpu/gpu-srv/pipe_srv.cc gpu/gpu-srv/sw_backend.cc gpu/gpu-srv/draw2d.cc gpu/gpu-srv/draw2d_fs.cc \
         gpu/drivers/trident-3dimage/test/trident_test.cc; do
    extra=""
    case "$f" in *trident_test.cc) extra="-Wno-unused-function" ;; esac
    host_obj "$f" ${CXX:-g++} $flags $extra
    objs="$objs $host_o"
done
host_wait || exit 1
${CXX:-g++} -fsanitize=address,undefined $objs rivr/build/librivr.a -lpthread -o objs/trident-test/trident_test || exit 1
exec objs/trident-test/trident_test "$@"
