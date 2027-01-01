#!/bin/sh
# Exercise the A64 cluster governor with a host register model.
# Copyright (C) 2027 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -eu
cd "$(dirname "$0")/../../.."
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
# The host provides the HAL and PMIC. Only omit the AArch64 barriers.
sed 's@../../../power/cpu/governor.h@power/cpu/governor.h@; /^#include "audio.h"/d; /asm volatile("dsb sy/d' \
    hal/aarch64/pine-a64-plus/power.h > "$out/power.h"
"${CXX:-c++}" -std=c++20 -Wall -Wextra -Werror -I"$out" -I. -Iinclude -Ihal/aarch64/pine-a64-plus \
    tests/host/pine-power-test/check.cc power/cpu/governor.cc -o "$out/check"
for fault in write timeout partial stuck rollback-timeout offline unfinished; do
    "$out/check" "$fault"
done
