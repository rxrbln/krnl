#!/bin/sh
# Builds and runs the host test of buffers that clients share with the GPU
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
TEST=shared_test exec sh "$(dirname "$0")/run_fixed.sh"
