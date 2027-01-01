// The blend modes of Compositing 1 for two premultiplied pictures, in the order of Blend in effect.h
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Most formulas are multiplied by both alphas, which saves the division: T = top.rgb * below.a, B = below.rgb * top.a, a = top.a * below.a
#pragma effects multiply screen overlay darken lighten color_dodge color_burn hard_light soft_light difference exclusion hue saturation color luminosity

// `both` is what the mode gives where both pictures are
vec4 joined(vec4 top, vec4 below, vec3 both) {
    return vec4(top.rgb * (1.0 - below.a) + below.rgb * (1.0 - top.a) + both, top.a + below.a - top.a * below.a);
}
vec3 straight(vec4 c) { return min(c.rgb / max(c.a, 1e-6), vec3(1.0)); }

vec4 multiply(vec4 top, vec4 below) { return joined(top, below, top.rgb * below.rgb); }
vec4 screen(vec4 top, vec4 below) { return top + below - top * below; }
vec4 darken(vec4 top, vec4 below) { return joined(top, below, min(top.rgb * below.a, below.rgb * top.a)); }
vec4 lighten(vec4 top, vec4 below) { return joined(top, below, max(top.rgb * below.a, below.rgb * top.a)); }
vec4 difference(vec4 top, vec4 below) { return joined(top, below, abs(top.rgb * below.a - below.rgb * top.a)); }
vec4 exclusion(vec4 top, vec4 below) { return joined(top, below, top.rgb * below.a + below.rgb * top.a - 2.0 * top.rgb * below.rgb); }

vec3 hard(vec4 top, vec4 below) {
    vec3 dark = 2.0 * top.rgb * below.rgb, light = vec3(top.a * below.a) - 2.0 * (vec3(top.a) - top.rgb) * (vec3(below.a) - below.rgb);
    return mix(light, dark, step(2.0 * top.rgb, vec3(top.a)));
}
vec4 hard_light(vec4 top, vec4 below) { return joined(top, below, hard(top, below)); }
vec4 overlay(vec4 top, vec4 below) { return joined(top, below, hard(below, top)); }

vec4 color_dodge(vec4 top, vec4 below) {
    return joined(top, below, top.a * below.a * min(straight(below) / max(vec3(1.0) - straight(top), vec3(1e-6)), vec3(1.0)));
}
vec4 color_burn(vec4 top, vec4 below) {
    return joined(top, below, top.a * below.a * (vec3(1.0) - min((vec3(1.0) - straight(below)) / max(straight(top), vec3(1e-6)), vec3(1.0))));
}
vec4 soft_light(vec4 top, vec4 below) {
    vec3 s = 2.0 * straight(top) - vec3(1.0), b = straight(below);
    vec3 root = mix(sqrt(b), ((16.0 * b - vec3(12.0)) * b + vec3(4.0)) * b, step(b, vec3(0.25)));
    return joined(top, below, top.a * below.a * (b + s * mix(root - b, b * (vec3(1.0) - b), step(s, vec3(0.0)))));
}

// Colours up to `a` in place of 1
float lum(vec3 c) { return dot(c, vec3(0.3, 0.59, 0.11)); }
float sat(vec3 c) { return max(c.r, max(c.g, c.b)) - min(c.r, min(c.g, c.b)); }
vec3 set_lum(vec3 c, float l, float a) {
    c += vec3(l - lum(c));
    float n = min(c.r, min(c.g, c.b)), x = max(c.r, max(c.g, c.b));
    if (n < 0.0) c = vec3(l) + (c - vec3(l)) * (l / max(l - n, 1e-6));
    if (x > a) c = vec3(l) + (c - vec3(l)) * ((a - l) / max(x - l, 1e-6));
    return c;
}
vec3 set_sat(vec3 c, float s) { return (c - vec3(min(c.r, min(c.g, c.b)))) * (s / max(sat(c), 1e-6)); }

vec4 hue(vec4 top, vec4 below) {
    vec3 t = top.rgb * below.a, b = below.rgb * top.a;
    return joined(top, below, set_lum(set_sat(t, sat(b)), lum(b), top.a * below.a));
}
vec4 saturation(vec4 top, vec4 below) {
    vec3 t = top.rgb * below.a, b = below.rgb * top.a;
    return joined(top, below, set_lum(set_sat(b, sat(t)), lum(b), top.a * below.a));
}
vec4 color(vec4 top, vec4 below) { return joined(top, below, set_lum(top.rgb * below.a, lum(below.rgb * top.a), top.a * below.a)); }
vec4 luminosity(vec4 top, vec4 below) { return joined(top, below, set_lum(below.rgb * top.a, lum(top.rgb * below.a), top.a * below.a)); }
