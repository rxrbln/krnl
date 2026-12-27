// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#version 450
// Valid equivalent of tests/vkdemo kSpirvFragTex
layout(location = 0) in vec4 in_col;
layout(location = 1) in vec4 in_uv;
layout(set = 0, binding = 0) uniform sampler2D samp0;
layout(location = 0) out vec4 out_col;
void main() { out_col = texture(samp0, in_uv.xy) * in_col; }
