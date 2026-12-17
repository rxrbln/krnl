#version 450
// A pixel for each domain point: (4.5, 4.5) + 24 (u, v)
layout(quads, fractional_even_spacing, cw, point_mode) in;
layout(location = 0) out vec4 g_col;
void main() {
    gl_Position = vec4((4.5 + 24.0 * gl_TessCoord.xy) / 16.0 - 1.0, 0.0, 1.0);
    gl_PointSize = 1.0;
    g_col = vec4(gl_TessCoord, 1.0);
}
