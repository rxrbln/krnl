#!/bin/sh
# Builds and runs the host test of the Qualcomm Adreno 7xx driver against its GMU and GPU model
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
mkdir -p objs/adreno-test
. scripts/host-objs.sh
export ADRENO_FLAGS="-std=c++20 -O1 -g -Wall -Wextra -Werror -fno-rtti -Igpu/drivers/qcom-adreno/test/shadow -Iinclude -isystem user -Igpu -I. -fsanitize=address,undefined -fno-sanitize-recover=undefined -fno-omit-frame-pointer"
srcs="gpu/drivers/qcom-adreno/chip.cc gpu/drivers/qcom-adreno/hfi.cc gpu/drivers/qcom-adreno/rpmh.cc
      gpu/drivers/qcom-adreno/mmu.cc gpu/drivers/qcom-adreno/gmu.cc gpu/drivers/qcom-adreno/gpu.cc gpu/drivers/qcom-adreno/layout.cc gpu/drivers/qcom-adreno/cs.cc gpu/drivers/qcom-adreno/fmt.cc gpu/drivers/qcom-adreno/desc.cc gpu/drivers/qcom-adreno/border.cc gpu/drivers/qcom-adreno/rt.cc gpu/drivers/qcom-adreno/gfx.cc gpu/drivers/qcom-adreno/prim.cc gpu/drivers/qcom-adreno/vfd.cc gpu/drivers/qcom-adreno/blit.cc gpu/drivers/qcom-adreno/tex.cc gpu/drivers/qcom-adreno/mem.cc gpu/drivers/qcom-adreno/prog.cc gpu/drivers/qcom-adreno/surf.cc gpu/drivers/qcom-adreno/queue.cc gpu/drivers/qcom-adreno/hooks.cc gpu/drivers/qcom-adreno/draw.cc gpu/drivers/qcom-adreno/ir3_cg.cc gpu/drivers/qcom-adreno/ir3_ra.cc gpu/drivers/qcom-adreno/ir3_emit.cc gpu/drivers/qcom-adreno/compute.cc gpu/drivers/qcom-adreno/render.cc gpu/drivers/qcom-adreno/static_regs.cc gpu/drivers/qcom-adreno/ir3_isa.cc gpu/core/shader/ir.cc gpu/core/pipe.cc gpu/drivers/qcom-adreno/test/adreno_test.cc"
objs=""
for f in $srcs; do
    host_obj "$f" ${CXX:-g++} $ADRENO_FLAGS
    objs="$objs $host_o"
done
host_wait || exit 1
${CXX:-g++} -fsanitize=address,undefined $objs -o objs/adreno-test/adreno_test || exit 1
exec objs/adreno-test/adreno_test "$@"
