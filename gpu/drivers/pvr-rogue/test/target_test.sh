#!/bin/sh
# Host checks for PowerVR Rogue target geometry and PBE state encodings
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only

set -eu
cd "$(dirname "$0")/../../../.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
"${CXX:-g++}" -std=c++20 -Wall -Wextra -Werror -O1 -fsanitize=address,undefined \
    -fno-sanitize-recover=undefined -Iinclude -Iuser -Igpu \
    gpu/drivers/pvr-rogue/test/target_test.cc -o "$tmp/target_test"
"$tmp/target_test"
