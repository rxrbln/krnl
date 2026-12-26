#!/bin/sh
# LVDS panel of the GMA 500 against a model of its display block -> objs/host/poulsbo-panel/panel_test
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
mkdir -p objs/host/poulsbo-panel
rm -f objs/host/poulsbo-panel/panel_test
${CXX:-g++} -std=c++20 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=undefined \
    -Iinclude -Iuser -Igpu -Ii2c -I. tests/host/poulsbo-panel/panel_test.cc gpu/drivers/common/mode.cc \
    i2c/core/core.cc -o objs/host/poulsbo-panel/panel_test
