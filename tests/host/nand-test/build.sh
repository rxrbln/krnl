#!/bin/sh
# Builds the host test of the NAND layer and the JZ4780 NAND controller code
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -e
cd "$(dirname "$0")/../../.."
out=${OUT:-objs/host/nand-test}
mkdir -p "$out"
c++ -std=c++20 -O2 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=undefined -DKRNL_HOST_TEST \
    -Iinclude -Iuser -Iblk -Itests/host/nand-test tests/host/nand-test/nand_test.cc blk/nand/nand.cc blk/nand/nand_id.cc \
    blk/nand/nand_disk.cc blk/drivers/flash_parts.cc blk/blk-srv/partitions.cc -o "$out/nand_test"
