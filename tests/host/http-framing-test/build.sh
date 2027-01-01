#!/bin/sh
# build.sh: HTTP request framing -> objs/host/http-framing-test/http_framing_test
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
out=objs/host/http-framing-test
mkdir -p $out
rm -f $out/http_framing_test
clang++ -std=c++20 -O1 -g -Wall -Wextra -Werror -I. -Iinclude -Iuser \
    tests/host/http-framing-test/http_framing_test.cc -o $out/http_framing_test
