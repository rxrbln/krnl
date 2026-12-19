#!/bin/sh
# Host checks for the PowerVR Rogue Phase 0 identification probe
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only

set -eu
cd "$(dirname "$0")/../../../.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
"${CXX:-g++}" -std=c++20 -Wall -Wextra -Werror -O1 -fsanitize=address,undefined \
    -fno-sanitize-recover=undefined -Iinclude -Iuser -Igpu \
    gpu/drivers/pvr-rogue/test/probe_test.cc -o "$tmp/probe_test"
"$tmp/probe_test"
