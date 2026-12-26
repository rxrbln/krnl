#!/bin/sh
# Builds and runs the host test of the NV30 / NV40 3D engine templates on the method-level model:
# run_nv40_3d.sh [device]
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
out=objs/nv-common-3d
d=gpu/drivers/nv-common
fp="$d/fp/compile.cc $d/vp/compile.cc $d/vp/ra.cc $d/vp/emit.cc gpu/core/shader/webs.cc"
mkdir -p $out/tmp || exit 1
. scripts/host-objs.sh
export TMPDIR=$PWD/$out/tmp
freestanding="-std=c++20 -ffreestanding -fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit -Wall -Wextra -Werror -Iinclude -Iuser -Igpu"
for f in $fp; do host_obj "$f" ${CXX:-g++} $freestanding -nostdinc++ -O2; done
. scripts/host-rivr.sh
export FP_FLAGS="-std=c++20 -O1 -g -Wall -Wextra -Werror -Wno-missing-field-initializers -ffp-contract=off -fsanitize=address,undefined -fno-sanitize=vptr -fno-sanitize-recover=undefined -Iinclude -Iuser -Igpu -I. -isystem rivr -isystem rivr/comp"
common="gpu/core/shader/ir.cc gpu/core/shader/interp.cc gpu/core/shader/jit.cc gpu/core/shader/spirv.cc $(ls gpu/core/shader/glsl/*.cc | tr '\n' ' ')"
srcs="$common $fp $d/test/nv40_3d_test.cc"
objs=""
for f in $srcs; do
    host_obj "$f" ${CXX:-g++} $FP_FLAGS
    objs="$objs $host_o"
done
host_wait || exit 1
rm -f $out/nv40_3d_test
${CXX:-g++} -fsanitize=address,undefined $objs rivr/build/librivr.a -lpthread -o $out/nv40_3d_test || exit 1
export ASAN_OPTIONS="detect_leaks=0 ${ASAN_OPTIONS}"
exec $out/nv40_3d_test "$@"
