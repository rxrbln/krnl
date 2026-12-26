#!/bin/sh
# Builds and runs the GF119+ display host test: gpu/drivers/nv-common/test/disp_gf119/run.sh
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../../.." || exit 1
. scripts/host-objs.sh
O=objs/disp-gf119-test
mkdir -p $O
flags="-std=c++20 -O1 -g -Wall -Wextra -Werror -fno-rtti -Igpu/drivers/nv-kepler/test/shadow -Iinclude -Iuser -Igpu -Ii2c -I. -fsanitize=undefined,bounds -fsanitize-trap=all -fno-omit-frame-pointer -MD"
D=gpu/drivers/nv-common
objs=""
for f in $D/bios.cc $D/init.cc $D/pll.cc $D/ddc.cc $D/disp.cc $D/dpaux.cc $D/disp_gf119.cc $D/disp_gf119_dp.cc \
    gpu/drivers/common/mode.cc i2c/core/core.cc i2c/core/algo_bit.cc $D/test/disp_gf119/disp_gf119_test.cc; do
    host_obj "$f" ${CXX:-clang++} $flags
    objs="$objs $host_o"
done
host_wait || exit 1
${CXX:-clang++} $objs -o $O/disp_gf119_test || exit 1
exec $O/disp_gf119_test "$@"
