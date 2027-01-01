// From sRGB to linear light by IEC 61966-2-1
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
vec4 to_linear(vec4 s) {
    vec3 c = clamp(s.rgb * (s.a > 0.0 ? 1.0 / s.a : 0.0), 0.0, 1.0);
    vec3 high = pow((c + 0.055) / 1.055, vec3(2.4));
    return vec4(mix(c / 12.92, high, vec3(greaterThan(c, vec3(0.04045)))) * s.a, s.a);
}
