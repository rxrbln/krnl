#!/bin/sh
# Builds and runs the host test of the Maxwell/Pascal SM50/SM52/SM60/SM61 SASS encoder,
# 3-instruction scheduling bundles, SPH v3, QMD v1/v2, TIC v2, and IR-to-SASS compiler.
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../../.." || exit 1
. scripts/host-objs.sh
O=objs/sm50-test
mkdir -p $O
flags="-std=c++20 -O1 -g -Wall -Wextra -Werror -fno-rtti -Iinclude -Iuser -Igpu -I. -fsanitize=undefined,bounds -fsanitize-trap=all -fno-omit-frame-pointer -MD"
objs=""
for f in gpu/drivers/nv-maxwell/cg/sm50.cc gpu/drivers/nv-maxwell/cg/max_cg.cc \
    gpu/drivers/nv-fermi/cg/isel.cc gpu/drivers/nv-fermi/cg/ra.cc gpu/drivers/nv-fermi/cg/emit.cc \
    gpu/core/shader/ir.cc gpu/drivers/nv-maxwell/cg/test/sm50_enc_test.cc; do
    host_obj "$f" ${CXX:-clang++} $flags
    objs="$objs $host_o"
done
host_wait || exit 1
${CXX:-clang++} -fsanitize=undefined,bounds -fsanitize-trap=all $objs -o $O/sm50_enc_test || exit 1
exec $O/sm50_enc_test "$@"
