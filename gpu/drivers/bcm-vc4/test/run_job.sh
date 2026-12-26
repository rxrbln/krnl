#!/bin/sh
# Builds and runs the host test of the VideoCore IV job queue and power control
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
out=objs/bcm-vc4-job src=gpu/drivers/bcm-vc4
mkdir -p $out/tmp && rm -f $out/job_test || exit 1
export TMPDIR=$PWD/$out/tmp
${CXX:-g++} -std=c++20 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=undefined -Iinclude -Iuser -Igpu \
    $src/job.cc $src/power.cc $src/cl_decode.cc $src/test/job_test.cc -o $out/job_test || exit 1
exec $out/job_test
