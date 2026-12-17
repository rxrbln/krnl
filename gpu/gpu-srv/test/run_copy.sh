#!/bin/sh
# Builds and runs the host test of copies between images and buffers
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
TEST=copy_test exec sh "$(dirname "$0")/run_fixed.sh"
