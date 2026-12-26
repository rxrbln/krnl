#!/bin/sh
# Builds and runs the host test of the SM4 (VGPU10) token stream decoder of the VMware SVGA II device model
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
mkdir -p objs/svga-test
. scripts/host-objs.sh
nice -n 10 sh scripts/host-rivr.sh || exit 1 # the interpreter runs on the JIT
flags="-std=c++20 -O2 -g -Wall -Wextra -fno-rtti -Iinclude -Iuser -Igpu -I. -isystem rivr -isystem rivr/comp
       -fsanitize=address,undefined -fno-sanitize-recover=undefined -fno-omit-frame-pointer"
objs=""
for src in gpu/drivers/vmware-svga/test/sm4_decode_test.cc gpu/core/shader/ir.cc gpu/core/shader/interp.cc \
           gpu/core/shader/jit.cc tests/host/shader-test/host_usr.cc; do
    host_obj "$src" ${CXX:-g++} $flags
    objs="$objs $host_o"
done
host_wait || exit 1
${CXX:-g++} -fsanitize=address,undefined -no-pie $objs rivr/build/librivr.a -lpthread -o objs/svga-test/sm4_decode_test || exit 1
exec objs/svga-test/sm4_decode_test
