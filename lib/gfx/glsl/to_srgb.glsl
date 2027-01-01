// From linear light to sRGB by IEC 61966-2-1
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
vec4 to_srgb(vec4 s) {
    vec3 c = clamp(s.rgb * (s.a > 0.0 ? 1.0 / s.a : 0.0), 0.0, 1.0);
    vec3 high = 1.055 * pow(max(c, 0.0001), vec3(1.0 / 2.4)) - 0.055; // pow() of 0 is not defined everywhere
    return vec4(mix(c * 12.92, high, vec3(greaterThan(c, vec3(0.0031308)))) * s.a, s.a);
}
