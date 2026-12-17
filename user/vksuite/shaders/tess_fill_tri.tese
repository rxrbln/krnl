#version 450
layout(triangles, fractional_odd_spacing, ccw) in;
layout(location = 0) in vec4 c_col[];
layout(location = 0) out vec4 g_col;
void main() {
    vec3 t = gl_TessCoord;
    gl_Position = t.x * gl_in[0].gl_Position + t.y * gl_in[1].gl_Position + t.z * gl_in[2].gl_Position;
    g_col = t.x * c_col[0] + t.y * c_col[1] + t.z * c_col[2];
}
