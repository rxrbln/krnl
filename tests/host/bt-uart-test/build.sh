#!/bin/sh
# build.sh: Bluetooth over the UART against a model of UART and chip -> objs/host/bt-uart-test/bt_uart_test
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
mkdir -p objs/host/bt-uart-test
rm -f objs/host/bt-uart-test/bt_uart_test
clang++ -std=c++20 -O1 -g -Wall -Wextra -Werror -DKRNL_HOST_MMIO -fsanitize=undefined -fsanitize-trap=all \
    -I. -Iinclude -Iuser tests/host/bt-uart-test/bt_uart_test.cc -o objs/host/bt-uart-test/bt_uart_test
