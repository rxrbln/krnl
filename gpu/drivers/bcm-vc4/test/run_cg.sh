#!/bin/sh
# Builds and runs the host test of the VideoCore IV shader compiler against the QPU simulator: run_cg.sh [-v]
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
out=objs/bcm-vc4-cg
src=gpu/drivers/bcm-vc4
cg="$src/cg_isel.cc $src/cg_ra.cc $src/cg_sched.cc $src/qpu.cc"
mkdir -p $out/tmp || exit 1
export TMPDIR=$PWD/$out/tmp
freestanding="-std=c++20 -ffreestanding -fno-exceptions -fno-rtti -Wall -Wextra -Werror -Iinclude -Iuser -Igpu"
for f in $cg; do
    ${CXX:-g++} $freestanding -nostdinc++ -c $f -o $out/$(basename $f .cc)_freestanding.o || exit 1
done
. scripts/host-rivr.sh
. $src/test/mesa_qpu.sh
${CXX:-g++} -std=c++20 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize=vptr -fno-sanitize-recover=undefined \
    -Iinclude -Iuser -Igpu -isystem rivr -isystem rivr/comp $mesa_flags $cg $src/test/cg_test.cc \
    gpu/core/shader/ir.cc gpu/core/shader/interp.cc gpu/core/shader/jit.cc $mesa_objs rivr/build/librivr.a -lpthread \
    -o $out/cg_test || exit 1
exec $out/cg_test "$@"
