#!/bin/sh
# Builds and runs the host test of multi-CRTC DRM ops and /dev/fb0/crtcs in gpu-srv
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
TEST=crtc_test exec sh "$(dirname "$0")/run_fixed.sh"
