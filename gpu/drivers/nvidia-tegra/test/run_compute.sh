#!/bin/sh
# Builds and runs the host test of NVIDIA Tegra20/30 GR3D compute shader lowering and pipe_dispatch
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
out=objs/nvidia-tegra-compute-test
d=gpu/drivers/nvidia-tegra
mkdir -p $out/tmp || exit 1
export TMPDIR=$PWD/$out/tmp
freestanding="-std=c++20 -ffreestanding -fno-exceptions -fno-rtti -Wall -Wextra -Werror -Iinclude -Iuser -Igpu"
for f in gr3d_pipe gr3d_draw; do
    ${CXX:-g++} $freestanding -nostdinc++ -c $d/$f.cc -o $out/${f}_freestanding.o || exit 1
done
${CXX:-g++} -std=c++20 -O1 -g -Wall -Wextra -Werror -Wno-missing-field-initializers -Wno-extra -fno-rtti \
    -fsanitize=address,undefined -fno-sanitize=vptr -fno-sanitize-recover=undefined \
    -Iinclude -Iuser -Igpu -I. \
    gpu/core/pipe.cc gpu/core/shader/ir.cc gpu/core/shader/webs.cc gpu/core/shader/interp.cc \
    $d/soc.cc $d/mmu.cc $d/host1x.cc $d/device.cc $d/gr2d.cc $d/accel2d.cc \
    $d/gr3d_tex.cc $d/gr3d_job.cc $d/gr3d_prog.cc $d/gr3d_draw.cc $d/gr3d_pipe.cc $d/gr3d_fallback.cc \
    gpu/core/util/fallback_geom.cc $d/fp/*.cc gpu/drivers/nv-common/vp/*.cc \
    $d/test/compute_test.cc -o $out/compute_test || exit 1
exec $out/compute_test "$@"
