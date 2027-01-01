#!/bin/sh
# Copyright (C) 2027 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -eu
cd "$(dirname "$0")/../../.."
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
"${CXX:-c++}" -std=c++20 -Wall -Wextra -Werror -DKRNL_HOST_TEST -Itests/host/intel-ids/mock -fsanitize=address,undefined -fno-sanitize-recover=undefined -I. -Iinclude -Iuser tests/host/cluster-governor/check.cc power/cpu/governor.cc -o "$out/check"
"$out/check"
