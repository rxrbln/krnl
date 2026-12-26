#!/bin/sh
# Builds and runs the host test of the VMware SVGA II driver: run_svga.sh [ops per depth [seed]]
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
mkdir -p objs/svga-test
. scripts/host-objs.sh
. scripts/host-rivr.sh || exit 1 # the JIT of the software pipe
flags="-std=c++20 -ffp-contract=off -O2 -g -Wall -Wextra -fno-rtti -Igpu/drivers/vmware-svga/test/shadow -Iinclude -Iuser -Igpu -I.
       -fsanitize=address,undefined -fno-sanitize-recover=undefined -fno-omit-frame-pointer"
# The shader IR, its interpreter and the software pipe: the reference of the draws and what the model runs them on
lib="gpu/core/shader/ir.cc gpu/core/shader/interp.cc gpu/core/shader/jit.cc tests/host/shader-test/host_usr.cc
     gpu/core/util/sw_pipe.cc gpu/core/util/sw_pipe_blit.cc gpu/core/util/sw_pipe_geom.cc gpu/core/util/sw_pipe_rast.cc
     gpu/core/util/sw_pipe_rast_jit.cc gpu/core/util/sw_2d.cc gpu/core/util/sw_2d_jit.cc gpu/core/util/sw_tess.cc
     gpu/core/util/sw_tex.cc gpu/core/util/sw_compute.cc gpu/core/pipe.cc"
objs=""
for src in $lib; do
    host_obj "$src" ${CXX:-g++} -std=c++20 -ffp-contract=off -O2 -g -Iinclude -Iuser -Igpu -I. -isystem rivr -isystem rivr/comp
    objs="$objs $host_o"
done
host_obj gpu/drivers/vmware-svga/test/svga_test.cc ${CXX:-g++} $flags -Wno-unused-function
o=$host_o
host_wait || exit 1
${CXX:-g++} -fsanitize=address,undefined -no-pie $o $objs rivr/build/librivr.a -lpthread -o objs/svga-test/svga_test || exit 1
[ $# -gt 0 ] && exec objs/svga-test/svga_test "$@"
objs/svga-test/svga_test 400 1 && objs/svga-test/svga_test 300 7
