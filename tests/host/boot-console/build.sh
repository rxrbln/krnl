#!/bin/sh
# build.sh: text screens of the boot console -> objs/host/boot-console/boot_console_test
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
O=objs/host/boot-console; mkdir -p "$O"; rm -f "${O:?}"/*
clang++ -std=c++20 -O1 -g -Wall -Wextra -Werror -fsanitize=undefined -fsanitize-trap=all -Iinclude -I. \
    tests/host/boot-console/boot_console_test.cc -o "$O"/boot_console_test
