#!/bin/sh
# Host test of converted points, lines, polygon modes, stipple and smooth primitives on the USC model against the software pipe
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only

set -eu
cd "$(dirname "$0")/../../../.."
O=objs/pvr-prim-test
mkdir -p $O
rm -f $O/prim_test
. scripts/host-rivr.sh
SW="gpu/core/util/sw_pipe.cc gpu/core/util/sw_pipe_blit.cc gpu/core/util/sw_pipe_fixed.cc gpu/core/util/sw_pipe_geom.cc
    gpu/core/util/sw_pipe_rast.cc gpu/core/util/sw_pipe_rast_jit.cc gpu/core/util/sw_2d.cc gpu/core/util/sw_2d_jit.cc
    gpu/core/util/sw_tess.cc gpu/core/util/sw_tex.cc gpu/core/util/sw_compute.cc gpu/core/pipe.cc"
"${CXX:-g++}" -std=c++20 -ffp-contract=off -Wall -Wextra -Werror -O1 -g -fno-rtti -fsanitize=address,undefined -fno-sanitize=vptr \
    -fno-sanitize-recover=undefined -ffunction-sections -fdata-sections -Wl,--gc-sections \
    -Iinclude -Iuser -Igpu -I. -isystem rivr -isystem rivr/comp \
    gpu/drivers/pvr-rogue/test/prim_test.cc gpu/drivers/pvr-rogue/usc.cc gpu/drivers/pvr-rogue/pds.cc gpu/drivers/pvr-rogue/tri_capture.cc \
    gpu/core/util/prim_aa.cc gpu/core/shader/ir.cc gpu/core/shader/interp.cc gpu/core/shader/jit.cc \
    tests/host/shader-test/host_usr.cc $SW rivr/build/librivr.a -lpthread -o $O/prim_test
exec $O/prim_test "$@"
