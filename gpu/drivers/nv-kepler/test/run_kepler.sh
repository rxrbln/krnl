#!/bin/sh
# Builds and runs the host test of the NVIDIA Kepler driver on its simulator: run_kepler.sh [seed]
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
. scripts/host-objs.sh
O=objs/kepler-test
mkdir -p $O
flags="-std=c++20 -O1 -g -Wall -Wextra -Werror -fno-rtti -Igpu/drivers/nv-kepler/test/shadow -Iinclude -Iuser -Igpu -Ii2c -I. -fsanitize=undefined,bounds -fsanitize-trap=all -fno-omit-frame-pointer -MD"
objs=""
N=gpu/drivers/nv-common
for f in $(ls gpu/drivers/nv-kepler/*.cc | grep -v grload.cc) $N/vm_gf100.cc $N/gr_gf100.cc $N/bios.cc $N/init.cc \
    $N/pll.cc $N/ddc.cc $N/disp.cc $N/dpaux.cc $N/disp_gf119.cc $N/disp_gf119_dp.cc gpu/drivers/common/mode.cc \
    i2c/core/core.cc i2c/core/algo_bit.cc gpu/drivers/nv-kepler/cg/kep_cg.cc gpu/drivers/nv-kepler/cg/sm35.cc \
    $(ls gpu/drivers/nv-fermi/cg/*.cc) gpu/core/pipe.cc gpu/core/shader/ir.cc \
    gpu/drivers/nv-kepler/test/host_i2c.cc gpu/drivers/nv-kepler/test/pipe_test.cc \
    gpu/drivers/nv-kepler/test/kepler_test.cc; do
    host_obj "$f" ${CXX:-clang++} $flags
    objs="$objs $host_o"
done
host_wait || exit 1
${CXX:-clang++} $objs -o $O/kepler_test || exit 1
exec $O/kepler_test "$@"
