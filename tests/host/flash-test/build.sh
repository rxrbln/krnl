#!/bin/sh
# Builds the host tests of flash_test.cc (NAND and NOR in common, NAND on a memory bus), spi_test.cc (the SPI server) and nor_test.cc (SPI NOR)
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -e
cd "$(dirname "$0")/../../.."
out=${OUT:-objs/host/flash-test}
mkdir -p "$out"
cxx="c++ -std=c++20 -O2 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=undefined -DKRNL_HOST_TEST
    -Itests/host/intel-ids/mock -Iinclude -Iuser -Iblk -Ispi"
$cxx -DKRNL_HOST_MMIO tests/host/flash-test/flash_test.cc blk/drivers/flash_parts.cc blk/drivers/bus-nand/driver.cc \
    blk/nand/nand.cc blk/nand/nand_id.cc blk/nand/nand_disk.cc -o "$out/flash_test"
$cxx tests/host/flash-test/spi_test.cc hwmon/core/hwmon.cc -Ihwmon -o "$out/spi_test"
$cxx tests/host/flash-test/nor_test.cc blk/nor/nor.cc blk/nor/nor_id.cc blk/drivers/spi-nor/driver.cc \
    blk/drivers/flash_parts.cc hwmon/core/hwmon.cc -Ihwmon -o "$out/nor_test"
