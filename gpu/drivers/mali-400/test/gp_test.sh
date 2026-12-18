#!/bin/sh
# Host checks for the Mali-400 vertex pipeline
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only

set -eu
cd "$(dirname "$0")/../../../.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
"${CXX:-g++}" -std=c++20 -Wall -Wextra -Werror -O1 -fsanitize=address,undefined \
    -fno-sanitize-recover=undefined -Iinclude -Iuser -Igpu gpu/core/pipe.cc gpu/core/shader/ir.cc \
    gpu/drivers/mali-400/test/gp_test.cc -o "$tmp/gp_test"
"$tmp/gp_test"
