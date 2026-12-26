#!/bin/sh
# Builds the JIT barrier host test from the tree it sits in -> objs/host/bin/jit_barrier_test
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
mkdir -p objs/host/bin
. scripts/host-rivr.sh
GLSL="gpu/core/shader/glsl/*.cc gpu/core/shader/spirv.cc"
CORE="gpu/core/shader/ir.cc gpu/core/shader/interp.cc gpu/core/shader/jit.cc tests/host/shader-test/host_usr.cc"
SW="gpu/core/util/sw_pipe.cc gpu/core/util/sw_pipe_blit.cc gpu/core/util/sw_pipe_geom.cc gpu/core/util/sw_pipe_rast.cc gpu/core/util/sw_pipe_rast_jit.cc gpu/core/util/sw_2d.cc gpu/core/util/sw_2d_jit.cc gpu/core/util/sw_tess.cc gpu/core/util/sw_tex.cc gpu/core/util/sw_compute.cc gpu/core/pipe.cc"
rm -f objs/host/bin/jit_barrier_test
exec clang++ -std=c++20 -ffp-contract=off -O1 -g -Wall -Wextra -Iinclude -Iuser -Igpu -isystem rivr -isystem rivr/comp \
    -fsanitize=undefined,bounds -fno-sanitize=function -fsanitize-trap=all \
    tests/host/jit-barrier-test/jit_barrier_test.cc $GLSL $CORE $SW -no-pie rivr/build/librivr.a -lpthread -o objs/host/bin/jit_barrier_test
