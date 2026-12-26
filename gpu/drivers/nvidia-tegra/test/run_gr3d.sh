#!/bin/sh
# Builds and runs the host test of the Tegra 3D part (gr3d state, uploads, layouts, clears) against the register model
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
out=objs/nvidia-tegra-gr3d
d=gpu/drivers/nvidia-tegra
gr3d="$d/gr3d_tex.cc $d/gr3d_job.cc $d/gr3d_prog.cc $d/gr3d_draw.cc $d/gr3d_pipe.cc $d/gr3d_fallback.cc gpu/core/util/fallback_geom.cc"
mkdir -p $out/tmp || exit 1
. scripts/host-objs.sh
export TMPDIR=$PWD/$out/tmp
# g++ -Wextra flags an enum conditional in user/common/ring_client.h (the clang builds take it)
# the krnl user flags of ARCH=arm (Tegra 2/3) and ARCH=x86_64 (Makefile)
free="-ffreestanding -fno-pic -fno-pie -Wall -Wextra -Werror -std=c++20 -O2 -fno-exceptions -fno-rtti -fno-threadsafe-statics
      -fno-use-cxa-atexit -fno-c++-static-destructors -nostdinc++ -Iinclude -Iuser -Igpu"
if command -v clang++ > /dev/null 2>&1; then
    for f in $gr3d; do
        host_obj "$f" clang++ --target=arm-unknown-none-eabi -march=armv6k -marm -mfpu=vfp -mfloat-abi=softfp -mtp=cp15 $free
        host_obj "$f" clang++ --target=x86_64-unknown-none-elf -mno-red-zone -mcmodel=large $free
    done
else
    echo "run_gr3d.sh: no clang++, freestanding cross checks skipped"
fi
. scripts/host-rivr.sh
export GR3D_FLAGS="-std=c++20 -O1 -g -Wall -Wextra -Werror -Wno-missing-field-initializers -Wno-extra -fno-rtti -fsanitize=address,undefined
      -fno-sanitize=vptr -fno-sanitize-recover=undefined -Iinclude -Iuser -Igpu -I. -isystem rivr -isystem rivr/comp"
core="gpu/core/pipe.cc gpu/core/shader/ir.cc gpu/core/shader/webs.cc gpu/core/shader/interp.cc gpu/core/shader/jit.cc gpu/core/shader/spirv.cc
      $(ls gpu/core/shader/glsl/*.cc | tr '\n' ' ')"
drv="$d/soc.cc $d/mmu.cc $d/host1x.cc $d/device.cc $d/gr2d.cc $d/accel2d.cc $(ls $d/fp/*.cc gpu/drivers/nv-common/vp/*.cc | tr '\n' ' ')"
srcs="$core $drv $gr3d $d/test/gr3d_test.cc"
objs=""
for f in $srcs; do
    host_obj "$f" ${CXX:-g++} $GR3D_FLAGS
    objs="$objs $host_o"
done
host_wait || exit 1
rm -f $out/gr3d_test
${CXX:-g++} -fsanitize=address,undefined $objs rivr/build/librivr.a -lpthread -o $out/gr3d_test || exit 1
# rivr targets and the glsl prelude cache live as long as the process
export ASAN_OPTIONS="detect_leaks=0 ${ASAN_OPTIONS}"
exec $out/gr3d_test "$@"
