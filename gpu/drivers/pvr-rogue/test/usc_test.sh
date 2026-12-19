#!/bin/sh
# Host checks for PowerVR Rogue USC encoders, fragment emitter and PDS wrappers
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only

set -eu
cd "$(dirname "$0")/../../../.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
"${CXX:-g++}" -std=c++20 -Wall -Wextra -Werror -O1 -fsanitize=address,undefined \
    -fno-sanitize-recover=undefined -Iinclude -Iuser -Igpu \
    gpu/drivers/pvr-rogue/test/usc_test.cc gpu/drivers/pvr-rogue/usc.cc \
    gpu/drivers/pvr-rogue/pds.cc gpu/core/shader/ir.cc -o "$tmp/usc_test"
"$tmp/usc_test"
