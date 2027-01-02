#!/bin/sh
# Copyright (C) 2027 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -eu
cd "$(dirname "$0")/../../../.."
mkdir -p objs/gen8-test
${CXX:-g++} -std=c++20 -O1 -g -Wall -Wextra -Werror -Iinclude -Iuser -Ilib -Igpu \
    -fsanitize=address,undefined -fno-sanitize-recover=undefined \
    gpu/drivers/intel-gen8/test/vp9_packets_test.cc -o objs/gen8-test/vp9-test
exec objs/gen8-test/vp9-test
