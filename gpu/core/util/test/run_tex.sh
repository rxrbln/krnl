#!/bin/sh
# Builds and runs the host test of the software texture units under ThreadSanitizer
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
O=objs/tex-test
mkdir -p $O
. scripts/host-rivr.sh
${CXX:-g++} -std=c++20 -ffp-contract=off -O1 -g -Wall -Wextra -fno-rtti -Iinclude -Iuser -Igpu -I. -isystem rivr -isystem rivr/comp -fsanitize=thread \
    gpu/core/util/test/tex_test.cc gpu/core/util/sw_tex.cc gpu/core/pipe.cc gpu/core/util/sw_pipe_rast_jit.cc rivr/build/librivr.a \
    -lpthread -o $O/test || exit 1
TSAN_OPTIONS="halt_on_error=1 ${TSAN_OPTIONS}" exec $O/test
