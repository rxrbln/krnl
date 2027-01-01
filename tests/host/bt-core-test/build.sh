#!/bin/sh
# build.sh: Bluetooth core signaling and ACL teardown checks -> objs/host/bt-core-test/bt_core_test
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
out=objs/host/bt-core-test
mkdir -p $out
rm -f $out/bt_core_test
clang++ -std=c++20 -O1 -g -Wall -Wextra -Werror -fsanitize=undefined -fsanitize-trap=all \
    -I. tests/host/bt-core-test/bt_core_test.cc bt/core/hci.cc bt/core/l2cap.cc -o $out/bt_core_test
