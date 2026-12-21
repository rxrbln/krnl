// Private bounded fragment programs on a fixed-function GL context.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#ifdef __cplusplus
extern "C" {
#endif
// Source length excludes the terminator. Constants are copied. Pass all zeros to unbind.
// Returns one on success. Enable all sampled 2D units before drawing.
int krnlFPBind(const char* source, unsigned bytes, const float (*env)[4], unsigned count);
#ifdef __cplusplus
}
#endif
