#!/bin/sh
# Builds and runs the ASan+UBSan host test of the SGI Newport driver
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -e
cd "$(dirname "$0")/../../../.."
mkdir -p objs/newport-test
${CXX:-g++} -std=c++20 -O2 -g -Wall -Wextra -Werror -fno-rtti \
    -Igpu/drivers/sgi-newport/test/shadow -Iinclude -Iuser -Igpu -I. \
    -fsanitize=address,undefined -fno-sanitize-recover=undefined -fno-omit-frame-pointer \
    gpu/drivers/sgi-newport/test/newport_test.cc \
    -o objs/newport-test/newport_test
exec objs/newport-test/newport_test "$@"
