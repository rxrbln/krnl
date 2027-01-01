// Two pictures on top of each other, see Composite in effect.h
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
uniform vec4 u_factor; // Composite::factors()
uniform vec2 u_more;

vec4 composite(vec4 top, vec4 below) {
    vec4 r = top * (u_factor.x + u_factor.y * below.a) + below * (u_factor.z + u_factor.w * top.a) + u_more.x * top * below + u_more.y;
    float a = clamp(r.a, 0.0, 1.0);
    return vec4(clamp(r.rgb, 0.0, a), a);
}
