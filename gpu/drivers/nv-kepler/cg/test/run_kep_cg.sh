#!/bin/sh
# Builds and runs the host test of the Kepler shader compiler: run_kep_cg.sh [-p piglit/tests] [-e envydis] [-d dump-dir]
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../../.." || exit 1
. scripts/host-objs.sh
O=objs/kep-cg-test
mkdir -p $O
flags="-std=c++20 -O1 -g -Wall -Wextra -Werror -fno-rtti ${CG_INC} -Iinclude -Iuser -Igpu -I. -fsanitize=undefined,bounds -fsanitize-trap=all -fno-omit-frame-pointer -MD"
objs=""
for f in gpu/drivers/nv-kepler/cg/*.cc gpu/drivers/nv-fermi/cg/*.cc gpu/core/shader/glsl/*.cc gpu/core/shader/spirv.cc \
    gpu/core/shader/ir.cc gpu/drivers/nv-kepler/cg/test/kep_cg_test.cc; do
    host_obj "$f" ${CXX:-clang++} $flags
    objs="$objs $host_o"
done
host_wait || exit 1
${CXX:-clang++} -fsanitize=undefined,bounds -fsanitize-trap=all $objs -o $O/kep_cg_test || exit 1
exec $O/kep_cg_test "$@"
