// Blend mode multiply of Compositing 1, both premultiplied
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
vec4 multiply(vec4 top, vec4 below) {
    return vec4(top.rgb * (1.0 - below.a) + below.rgb * (1.0 - top.a) + top.rgb * below.rgb, top.a + below.a - top.a * below.a);
}
