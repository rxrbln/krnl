#!/bin/sh
# Builds and runs the host test of colour buffers in a tiled layout: run_color.sh [rounds [seed]]
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
TEST=color_test exec sh "$(dirname "$0")/run_fixed.sh" "$@"
