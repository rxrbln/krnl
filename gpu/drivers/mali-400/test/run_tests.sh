#!/bin/sh
# Host test suite for Mali-400 GP vertex pipeline and PP VLIW shader compiler + job submission
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only

set -eu
cd "$(dirname "$0")/../../../.."
out=tmp/mali-400-test
mkdir -p "$out"

# 1. Existing GP vertex input/compiler tests
gpu/drivers/mali-400/test/gp_test.sh

# 2. PP streams use a clipped Hilbert traversal, including sparse coverage.
"${CXX:-g++}" -std=c++20 -Wall -Wextra -Werror -O1 -fsanitize=address,undefined \
    -fno-sanitize-recover=undefined -Igpu gpu/drivers/mali-400/test/tile_order_test.cc \
    -o "$out/tile_order_test"
"$out/tile_order_test"

# 3. PP VLIW instruction encoding, fragment lowering, render state/texture descriptors, and GP+PP submission
"${CXX:-g++}" -std=c++20 -Wall -Wextra -Werror -O1 -fsanitize=address,undefined \
    -fno-sanitize-recover=undefined \
    -Iinclude -isystem user -Igpu -Iscripts \
    gpu/core/pipe.cc \
    gpu/core/shader/ir.cc \
    gpu/core/shader/doubles.cc \
    gpu/core/shader/interp.cc \
    gpu/core/util/sw_pipe.cc \
    gpu/core/util/sw_pipe_geom.cc \
    gpu/core/util/sw_pipe_rast.cc \
    gpu/core/util/sw_pipe_fixed.cc \
    gpu/core/util/bc.cc \
    gpu/core/util/sw_tex.cc \
    gpu/core/util/sw_tess.cc \
    gpu/core/util/sw_compute.cc \
    gpu/core/util/prim_aa.cc \
    gpu/drivers/mali-400/test/pp_test.cc \
    -o "$out/pp_test"
"$out/pp_test"
