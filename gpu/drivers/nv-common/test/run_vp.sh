#!/bin/sh
# Builds and runs the host test of the NV40-format vertex program compiler against the VP model: run_vp.sh [-v] [seed]
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
out=objs/nv-common-vp
d=gpu/drivers/nv-common
vp="$d/vp/compile.cc $d/vp/ra.cc $d/vp/emit.cc gpu/core/shader/webs.cc"
mkdir -p $out/tmp || exit 1
. scripts/host-objs.sh
export TMPDIR=$PWD/$out/tmp
freestanding="-std=c++20 -ffreestanding -fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit -Wall -Wextra -Werror -Iinclude -Iuser -Igpu"
for f in $vp; do host_obj "$f" ${CXX:-g++} $freestanding -nostdinc++ -O2; done
# The krnl user flags of ARCH=arm (Tegra 2/3) and ARCH=x86_64
if command -v clang++ >/dev/null 2>&1; then
    for f in $vp; do
        host_obj "$f" clang++ --target=arm-unknown-none-eabi -march=armv6k -marm -mfpu=vfp -mfloat-abi=softfp -mtp=cp15 -nostdinc++ \
            -fno-pic -fno-pie -ftls-model=local-exec -O2 -fno-c++-static-destructors -ffunction-sections -fdata-sections \
            $freestanding
        host_obj "$f" clang++ --target=x86_64-unknown-none-elf -mno-red-zone -mcmodel=large -nostdinc++ -fno-pic -fno-pie -O2 \
            -fno-c++-static-destructors $freestanding
    done
fi
. scripts/host-rivr.sh
export VP_FLAGS="-std=c++20 -O1 -g -Wall -Wextra -Werror -Wno-missing-field-initializers -ffp-contract=off -fsanitize=address,undefined -fno-sanitize=vptr -fno-sanitize-recover=undefined -Iinclude -Iuser -Igpu -I. -isystem rivr -isystem rivr/comp"
common="gpu/core/shader/ir.cc gpu/core/shader/interp.cc gpu/core/shader/jit.cc gpu/core/shader/spirv.cc $(ls gpu/core/shader/glsl/*.cc | tr '\n' ' ')"
srcs="$common $vp $d/test/vp_test.cc"
objs=""
for f in $srcs; do
    host_obj "$f" ${CXX:-g++} $VP_FLAGS
    objs="$objs $host_o"
done
host_wait || exit 1
rm -f $out/vp_test
${CXX:-g++} -fsanitize=address,undefined $objs rivr/build/librivr.a -lpthread -o $out/vp_test || exit 1
# rivr targets and the glsl prelude cache live as long as the process
export ASAN_OPTIONS="detect_leaks=0 ${ASAN_OPTIONS}"
exec $out/vp_test "$@"
