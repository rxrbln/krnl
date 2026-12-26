#!/bin/sh
# Test the shared Intel NV12 compute shader
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only

set -eu
cd "$(dirname "$0")/../../../.."
. scripts/host-rivr.sh
mkdir -p build
${CXX:-g++} -std=c++20 -O0 -ffunction-sections -Wl,--gc-sections -DINTEL_GEN8 -Igpu -Iinclude -Iuser -Ii2c -isystem rivr -isystem rivr/comp \
    gpu/drivers/intel-gen8/test/video_output_test.cc gpu/drivers/intel-common/video_present.cc gpu/video/nv12.cc \
    gpu/drivers/intel-xe/eu/*.cc \
    gpu/core/shader/ir.cc gpu/core/shader/doubles.cc gpu/core/shader/interp.cc gpu/core/shader/jit.cc \
    gpu/core/pipe.cc rivr/build/librivr.a -lpthread -o build/gen8-video-test
build/gen8-video-test
