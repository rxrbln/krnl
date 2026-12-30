#!/bin/sh
# Host ASan+UBSan unit tests for ARM Mali Midgard (JM v4/v5):
# LPAE MMU, v4/v5 descriptors, 128-bit VLIW ISA, VS/FS/CS compiler, and 3D+compute JM execution
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
# Optional: MESA_V4_XML (genxml/v4.xml) and MESA_V5_XML (genxml/v5.xml) as read-only external references

set -eu
cd "$(dirname "$0")/../../../.."
out=tmp/mali-midgard-test
mkdir -p "$out"
"${CXX:-g++}" -std=c++20 -Wall -Wextra -Werror -O1 -fsanitize=address,undefined \
    -fno-sanitize-recover=undefined -DMALI_MMIO_HOST \
    -Iinclude -isystem user -Igpu -Iscripts \
    gpu/core/pipe.cc \
    gpu/core/shader/ir.cc \
    gpu/drivers/mali-midgard/test/midgard_test.cc \
    -o "$out/midgard_test"
"$out/midgard_test" "${MESA_V4_XML:-}" "${MESA_V5_XML:-}"
