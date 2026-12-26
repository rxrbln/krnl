#!/bin/sh
# build.sh: chip layer and DMA rings of ath9k against a register model -> objs/host/ath9k-test/{ath9k,dma}_test
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
B=objs/host/ath9k-test
mkdir -p $B
rm -f $B/ath9k_test $B/dma_test
C="clang++ -std=c++20 -O1 -g -Wall -Wextra -Werror -fsanitize=undefined -fsanitize-trap=all -DKRNL_HOST_TEST"
I="-Itests/host/intel-ids/mock -Iinclude -Inet -Iuser"
$C $I tests/host/ath9k-test/ath9k_test.cc net/drivers/ath9k/hw.cc net/drivers/ath9k/eeprom.cc -o $B/ath9k_test &&
$C $I tests/host/ath9k-test/dma_test.cc net/drivers/ath9k/hw.cc net/drivers/ath9k/eeprom.cc -o $B/dma_test
