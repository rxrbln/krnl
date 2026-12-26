#!/bin/sh
# build.sh: pvr-sgx host test on a register model -> objs/host/pvr-sgx/sgx_test
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
O=objs/host/pvr-sgx
mkdir -p "$O" && rm -f "${O:?}"/*.o "${O:?}"/sgx_test
(. scripts/host-rivr.sh) || exit 1
F="-std=c++20 -ffp-contract=off -O1 -g -Wall -Wextra -Wno-missing-field-initializers -fsanitize=undefined,bounds -fno-sanitize=function -fsanitize-trap=all"
F="$F -Itests/host/intel-ids/mock -Iinclude -Iuser -Igpu -Itests/host/pvr-sgx -isystem rivr -isystem rivr/comp"
SRC="tests/host/pvr-sgx/*.cc gpu/drivers/pvr-sgx/*.cc gpu/drivers/ingenic-sgx/*.cc gpu/core/shader/ir.cc gpu/core/shader/interp.cc gpu/core/shader/jit.cc
    gpu/core/shader/spirv.cc gpu/core/shader/glsl/*.cc tests/host/shader-test/host_usr.cc gpu/core/pipe.cc gpu/core/util/sw_pipe*.cc gpu/core/util/sw_2d*.cc
    gpu/core/util/sw_tess.cc gpu/core/util/sw_tex.cc gpu/core/util/sw_compute.cc"
for f in $SRC; do echo "$f"; done |
    xargs -P"${JOBS:-4}" -I{} sh -c 'clang++ '"$F"' -c {} -o '"$O"'/$(echo {} | tr / _).o' || exit 1
clang++ -no-pie -fsanitize=undefined,bounds -fsanitize-trap=all "$O"/*.o rivr/build/librivr.a -lpthread -o "$O"/sgx_test
