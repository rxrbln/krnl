// Colour matrix, see matrix.h
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
uniform vec4 u_matrix[5]; // what R, G, B, A and 1 add to the result

vec4 matrix(vec4 s) {
    vec3 c = s.rgb * (s.a > 0.0 ? 1.0 / s.a : 0.0);
    vec4 r = clamp(u_matrix[0] * c.r + u_matrix[1] * c.g + u_matrix[2] * c.b + u_matrix[3] * s.a + u_matrix[4], 0.0, 1.0);
    return vec4(r.rgb * r.a, r.a);
}
