#!/bin/sh
# build.sh: I2C/SMBus completion and BCM SPI timeout checks -> objs/host/i2c-spi-test/i2c_spi_test
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
out=objs/host/i2c-spi-test
mkdir -p $out
rm -f $out/i2c_spi_test
clang++ -std=c++20 -O1 -g -Wall -Wextra -Werror -ffunction-sections -fdata-sections \
    -I. -Iinclude -Iuser -Ii2c tests/host/i2c-spi-test/i2c_spi_test.cc -Wl,--gc-sections -o $out/i2c_spi_test
