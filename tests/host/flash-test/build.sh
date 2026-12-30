#!/bin/sh
# Builds the host test of what NAND and NOR flash have in common, partitions and permission, and of the driver for NAND on a memory bus
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -e
cd "$(dirname "$0")/../../.."
out=${OUT:-objs/host/flash-test}
mkdir -p "$out"
c++ -std=c++20 -O2 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=undefined -DKRNL_HOST_TEST -DKRNL_HOST_MMIO \
    -Itests/host/intel-ids/mock -Iinclude -Iuser -Iblk tests/host/flash-test/flash_test.cc blk/drivers/flash_parts.cc \
    blk/drivers/bus-nand/driver.cc blk/nand/nand.cc blk/nand/nand_id.cc blk/nand/nand_disk.cc -o "$out/flash_test"
