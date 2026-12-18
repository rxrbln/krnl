#!/bin/sh
# Build the shared interpreter without optimising the template specialisations.
# SPDX-License-Identifier: GPL-2.0-only
set -eu
cd "$(dirname "$0")/../../../.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
drv=gpu/drivers/amd-rdna
"${CXX:-g++}" -std=c++20 -O0 -Wall -Wextra -Werror -ffunction-sections -Wl,--gc-sections \
    -Iinclude -Iuser -Igpu "$drv"/test/depth_test.cc "$drv"/rdna_draw.cc "$drv"/rdna_cg.cc "$drv"/rdna_format.cc "$drv"/rdna_pipe.cc \
    gpu/core/shader/ir.cc gpu/core/shader/interp.cc gpu/core/pipe.cc -o "$tmp/depth"
"$tmp/depth"
