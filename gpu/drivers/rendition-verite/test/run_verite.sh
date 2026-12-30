#!/bin/sh
# Builds and runs the host test of the Verite driver: run_verite.sh [rounds [seed]] or run_verite.sh --dump words.txt
# VERITE_UC: the GL microcode v2000gl.uc, else the first of the firmware directories and mesa-remeber that has it
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
. scripts/host-objs.sh
mkdir -p objs/verite-test
. scripts/host-rivr.sh
flags="-std=c++20 -ffp-contract=off -O2 -g -Wall -Wextra -fno-rtti -Igpu/drivers/rendition-verite/test/shadow -Iinclude -Iuser -Igpu -Ii2c -I. -isystem rivr -isystem rivr/comp -fsanitize=address,undefined -fno-sanitize-recover=undefined -fno-omit-frame-pointer"
objs=""
for f in gpu/core/shader/ir.cc gpu/core/shader/interp.cc gpu/core/shader/jit.cc gpu/core/shader/spirv.cc gpu/core/shader/glsl/*.cc gpu/core/util/sw_pipe.cc gpu/core/util/sw_pipe_*.cc gpu/core/util/sw_tess.cc gpu/core/util/sw_tex.cc \
         gpu/core/util/sw_2d.cc gpu/core/util/sw_2d_jit.cc gpu/core/util/sw_compute.cc gpu/core/pipe.cc gpu/drivers/common/tnl.cc \
         gpu/video/*.cc gpu/drivers/common/mode.cc gpu/drivers/common/agp.cc i2c/core/algo_bit.cc i2c/core/core.cc gpu/gpu-srv/pipe_srv.cc gpu/gpu-srv/sw_backend.cc gpu/gpu-srv/draw2d.cc gpu/gpu-srv/draw2d_fs.cc \
         gpu/drivers/rendition-verite/test/verite_test.cc; do
    extra=""
    case "$f" in *verite_test.cc) extra="-Wno-unused-function" ;; esac
    host_obj "$f" ${CXX:-g++} $flags $extra
    objs="$objs $host_o"
done
host_wait || exit 1
${CXX:-g++} -fsanitize=address,undefined $objs rivr/build/librivr.a -lpthread -o objs/verite-test/verite_test || exit 1
if [ -z "$VERITE_UC" ]; then
    for f in /nfs/firmware/rendition/v2000gl.uc /lib/firmware/rendition/v2000gl.uc "$HOME/src/mesa-remeber/docs/rendition/v2000gl.uc"; do
        [ -f "$f" ] && { VERITE_UC=$f; export VERITE_UC; break; }
    done
fi
exec objs/verite-test/verite_test "$@"
