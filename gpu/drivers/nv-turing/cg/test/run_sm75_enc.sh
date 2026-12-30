#!/bin/sh
# Builds and runs the host test of the Turing/Ampere/Ada SM75/SM80/SM86/SM89 128-bit SASS encoder,
# inline control words, SPH v3/v4, QMD V02_02/V03_00, GSP-RM RPC framing, and IR-to-SASS compiler.
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../../.." || exit 1
. scripts/host-objs.sh
O=objs/sm75-test
mkdir -p $O
flags="-std=c++20 -O1 -g -Wall -Wextra -Werror -fno-rtti -Iinclude -Iuser -Igpu -I. -fsanitize=undefined,bounds -fsanitize-trap=all -fno-omit-frame-pointer -MD"
objs=""
for f in gpu/drivers/nv-turing/cg/sm75.cc gpu/drivers/nv-turing/cg/tur_cg.cc \
    gpu/drivers/nv-turing/gsp.cc \
    gpu/drivers/nv-fermi/cg/isel.cc gpu/drivers/nv-fermi/cg/ra.cc gpu/drivers/nv-fermi/cg/emit.cc \
    gpu/core/shader/ir.cc gpu/drivers/nv-turing/cg/test/sm75_enc_test.cc; do
    host_obj "$f" ${CXX:-clang++} $flags
    objs="$objs $host_o"
done
host_wait || exit 1
${CXX:-clang++} -fsanitize=undefined,bounds -fsanitize-trap=all $objs -o $O/sm75_enc_test || exit 1
exec $O/sm75_enc_test "$@"
