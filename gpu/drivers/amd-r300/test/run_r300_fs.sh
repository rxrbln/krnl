#!/bin/sh
# Builds and runs the host test of the R300 to R500 fragment shader compiler: run_r300_fs.sh [rounds [seed]]
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
. scripts/host-objs.sh
out=objs/r300-fs-test
mkdir -p $out
. scripts/host-rivr.sh
flags="-std=c++20 -O2 -g -Wall -Wextra -fno-rtti -Igpu/drivers/amd-r300/test/shadow -Iinclude -Iuser -Igpu -I. -isystem rivr -isystem rivr/comp -fsanitize=address,undefined -fno-sanitize-recover=undefined -fno-omit-frame-pointer"
objs=""
for f in gpu/core/shader/ir.cc gpu/core/shader/interp.cc gpu/core/shader/jit.cc gpu/core/shader/spirv.cc gpu/core/shader/glsl/*.cc gpu/drivers/amd-r300/r300_us.cc gpu/drivers/amd-r300/r300_fs.cc \
         gpu/drivers/amd-r300/test/r300_fs_test.cc; do
    host_obj "$f" ${CXX:-g++} $flags
    objs="$objs $host_o"
done
host_wait || exit 1
${CXX:-g++} -fsanitize=address,undefined $objs rivr/build/librivr.a -lpthread -o $out/r300_fs_test || exit 1
exec $out/r300_fs_test "$@"
