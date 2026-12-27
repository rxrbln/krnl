// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#version 450
// Valid equivalent of tests/vkdemo kSpirvVert
layout(location = 0) in vec4 in_pos;
layout(location = 1) in vec4 in_col;
layout(location = 2) in vec4 in_uv;
layout(location = 0) out vec4 out_col;
layout(location = 1) out vec4 out_uv;
void main() { gl_Position = in_pos; out_col = in_col; out_uv = in_uv; }
