#!/bin/sh
# Host test of Rogue texture sampling on the USC/TPU model against the software pipe
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only

set -eu
cd "$(dirname "$0")/../../../.."
O=objs/pvr-tpu-test
mkdir -p $O
. scripts/host-rivr.sh
"${CXX:-g++}" -std=c++20 -ffp-contract=off -Wall -Wextra -Werror -O1 -fno-rtti -fsanitize=address,undefined -fno-sanitize-recover=undefined \
    -ffunction-sections -fdata-sections -Wl,--gc-sections -Iinclude -Iuser -Igpu -I. -isystem rivr -isystem rivr/comp \
    gpu/drivers/pvr-rogue/test/tpu_test.cc gpu/drivers/pvr-rogue/usc.cc gpu/drivers/pvr-rogue/pds.cc \
    gpu/core/shader/ir.cc gpu/core/util/sw_tex.cc gpu/core/pipe.cc gpu/core/util/sw_pipe_rast_jit.cc \
    rivr/build/librivr.a -lpthread -o $O/tpu_test
exec $O/tpu_test "$@"
