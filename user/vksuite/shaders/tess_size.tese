#version 450
// The corners of the domain as points of 4 pixels, clipped at u + v > 1
layout(quads, equal_spacing, point_mode) in;
layout(location = 0) out vec4 g_col;
out gl_PerVertex { vec4 gl_Position; float gl_PointSize; float gl_ClipDistance[1]; };
void main() {
    gl_Position = vec4(gl_TessCoord.xy - 0.5, 0.0, 1.0);
    gl_PointSize = 4.0;
    gl_ClipDistance[0] = 1.5 - gl_TessCoord.x - gl_TessCoord.y;
    g_col = vec4(gl_TessCoord.xy, 1.0, 1.0);
}
