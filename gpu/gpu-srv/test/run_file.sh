#!/bin/sh
# Builds and runs the host test of the clients of gpu-srv: one per open of the device
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
TEST=file_test exec sh "$(dirname "$0")/run_fixed.sh"
