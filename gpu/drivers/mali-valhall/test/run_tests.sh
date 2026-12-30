#!/bin/sh
# Host tests of mali-valhall: CS encoding, firmware image, CSF driver core against the GPU/firmware model
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
# Optional: MESA_V10_XML (genxml/v10.xml) and MALI_CSFFW (a mali_csffw.bin) as read-only external references
set -eu
cd "$(dirname "$0")/../../../.."
out=tmp/mali-valhall-test
mkdir -p "$out"
cxx() { "${CXX:-g++}" -std=c++20 -Wall -Wextra -Werror -O1 -fsanitize=address,undefined \
    -fno-sanitize-recover=undefined -Iinclude -isystem user -Igpu -Iscripts "$@"; }
cxx gpu/drivers/mali-valhall/test/cs_test.cc -o "$out/cs_test"
"$out/cs_test" ${MESA_V10_XML:+"$MESA_V10_XML"}
cxx -DMALI_MMIO_HOST gpu/drivers/mali-valhall/test/csf_test.cc -o "$out/csf_test"
"$out/csf_test" ${MALI_CSFFW:+"$MALI_CSFFW"}
cxx -DMALI_MMIO_HOST gpu/drivers/mali-valhall/test/pipe_test.cc gpu/core/pipe.cc gpu/core/shader/ir.cc -o "$out/pipe_test"
"$out/pipe_test" ${MESA_V10_XML:+"$MESA_V10_XML"}
