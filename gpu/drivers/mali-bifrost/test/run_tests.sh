#!/bin/sh
# Host unit tests for Mali Bifrost (JM v7): MMU config, v7.xml descriptors, ISA encoder, and 3D job submission
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only

set -eu
cd "$(dirname "$0")/../../../.."
out=tmp/mali-bifrost-test
mkdir -p "$out"
"${CXX:-g++}" -std=c++20 -Wall -Wextra -Werror -O1 -fsanitize=address,undefined \
    -fno-sanitize-recover=undefined -DMALI_MMIO_HOST \
    -Iinclude -isystem user -Igpu -Iscripts \
    gpu/core/pipe.cc \
    gpu/core/shader/ir.cc \
    gpu/core/shader/doubles.cc \
    gpu/core/shader/interp.cc \
    gpu/core/util/sw_pipe.cc \
    gpu/core/util/sw_pipe_geom.cc \
    gpu/core/util/sw_pipe_rast.cc \
    gpu/core/util/sw_pipe_fixed.cc \
    gpu/core/util/sw_tex.cc \
    gpu/core/util/sw_tess.cc \
    gpu/core/util/sw_compute.cc \
    gpu/core/util/prim_aa.cc \
    gpu/drivers/mali-bifrost/test/bifrost_test.cc \
    -o "$out/bifrost_test"
"$out/bifrost_test"
