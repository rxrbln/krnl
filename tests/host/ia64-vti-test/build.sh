#!/bin/sh
# build.sh: Host unit test for Intel IA-64 VT-i hypervisor core, bundle decoder, vTLB, and virtual SAPIC
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
O=objs/host/ia64-vti-test; mkdir -p "$O"; rm -f "${O:?}"/*
clang++ -std=c++20 -O1 -g -Wall -Wextra -Werror -fno-exceptions -fno-rtti \
    -fsanitize=undefined -fsanitize-trap=all -DKRNL_ABI_VM_IA64 -I. -Iinclude -Ihal/common \
    tests/host/ia64-vti-test/ia64_vti_test.cc -o "$O"/ia64_vti_test
