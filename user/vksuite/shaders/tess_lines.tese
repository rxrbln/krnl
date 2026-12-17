#version 450
// Lines through pixel centres: x from 4 to 28, y = 4.5 + 24 v
layout(isolines, equal_spacing) in;
layout(location = 0) out vec4 g_col;
void main() {
    gl_Position = vec4((4.0 + 24.0 * gl_TessCoord.x) / 16.0 - 1.0, (4.5 + 24.0 * gl_TessCoord.y) / 16.0 - 1.0, 0.0, 1.0);
    g_col = vec4(1.0, gl_TessCoord.y, 1.0, 1.0);
}
