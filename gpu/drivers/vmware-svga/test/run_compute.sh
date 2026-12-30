#!/bin/sh
# Builds and runs the host test of VMware SVGA3D SM5 compute shader DXBC translation and pipe_dispatch
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
out=objs/svga-compute-test
src=gpu/drivers/vmware-svga
mkdir -p $out/tmp || exit 1
export TMPDIR=$PWD/$out/tmp
freestanding="-std=c++20 -ffreestanding -fno-exceptions -fno-rtti -Wall -Wextra -Werror -Iinclude -Iuser -Igpu"
for f in sm4 mem pipe expand; do ${CXX:-g++} $freestanding -nostdinc++ -c $src/$f.cc -o $out/${f}_freestanding.o || exit 1; done
${CXX:-g++} -std=c++20 -O1 -g -Wall -Wextra -Werror -fno-rtti -fsanitize=address,undefined -fno-sanitize-recover=undefined \
    -I$src/test/shadow -Iinclude -Iuser -Igpu \
    $src/sm4.cc $src/expand.cc $src/mem.cc $src/pipe.cc \
    gpu/core/pipe.cc gpu/core/shader/ir.cc \
    $src/test/compute_test.cc -o $out/compute_test || exit 1
exec $out/compute_test "$@"
