#!/bin/sh
# Builds and runs the host unit + SQ emulator test suite for AMD R600/R700 compute
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -e
cd "$(dirname "$0")/../../../.."
out=objs/r600-compute-test
mkdir -p "$out"
${CXX:-clang++} -std=c++20 -O1 -g -Wall -Wextra -Werror -fno-rtti \
    -fsanitize=undefined,bounds -fsanitize-trap=all \
    -Igpu/drivers/amd-r600/test -Iinclude -Iuser -Igpu -I. \
    gpu/core/shader/ir.cc \
    gpu/drivers/amd-r600/compile.cc \
    gpu/drivers/amd-r600/test/compute_test.cc \
    -o "$out/compute_test"
exec "$out/compute_test" "$@"
