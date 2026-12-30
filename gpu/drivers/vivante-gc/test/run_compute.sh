#!/bin/sh
# Builds and runs the host test of Vivante GC compute shader compilation and pipe_dispatch
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
out=objs/vivante-gc-compute-test
src=gpu/drivers/vivante-gc
mkdir -p $out/tmp || exit 1
export TMPDIR=$PWD/$out/tmp
freestanding="-std=c++20 -ffreestanding -fno-exceptions -fno-rtti -Wall -Wextra -Werror -Iinclude -Iuser -Igpu"
for f in cg draw pipe tex; do ${CXX:-g++} $freestanding -nostdinc++ -c $src/$f.cc -o $out/${f}_freestanding.o || exit 1; done
${CXX:-g++} -std=c++20 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize=vptr -fno-sanitize-recover=undefined \
    -Iinclude -Iuser -Igpu \
    $src/cg.cc $src/draw.cc $src/pipe.cc $src/batch.cc $src/tex.cc $src/hwdb.cc \
    gpu/core/pipe.cc gpu/core/shader/ir.cc gpu/core/util/line_vs.cc gpu/core/util/prim_aa.cc \
    $src/test/compute_test.cc -o $out/compute_test || exit 1
exec $out/compute_test "$@"
