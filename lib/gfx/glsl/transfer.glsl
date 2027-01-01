// A curve for each channel, see Transfer in effect.h
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
uniform vec4 u_amplitude, u_exponent, u_offset;

vec4 transfer(vec4 p) {
    vec4 c = clamp(vec4(p.rgb / max(p.a, 1e-6), p.a), 0.0, 1.0);
    vec4 raised = pow(max(c, vec4(1e-6)), u_exponent) * max(step(vec4(1e-6), c), step(u_exponent, vec4(0.0))); // 0 stays 0
    c = clamp(u_amplitude * raised + u_offset, 0.0, 1.0);
    return vec4(c.rgb * c.a, c.a);
}
