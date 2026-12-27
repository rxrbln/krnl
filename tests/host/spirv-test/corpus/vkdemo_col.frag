// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#version 450
// Valid equivalent of tests/vkdemo kSpirvFragCol
layout(location = 0) in vec4 in_col;
layout(location = 0) out vec4 out_col;
void main() { out_col = in_col; }
