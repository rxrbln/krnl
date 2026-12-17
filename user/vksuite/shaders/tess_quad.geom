#version 450
// The bounding box of each triangle of the tessellator, blue from the patch number
layout(triangles) in;
layout(triangle_strip, max_vertices = 4) out;
layout(location = 0) in vec4 c_col[];
layout(location = 0) out vec4 g_col;
void main() {
    vec2 lo = min(min(gl_in[0].gl_Position.xy, gl_in[1].gl_Position.xy), gl_in[2].gl_Position.xy);
    vec2 hi = max(max(gl_in[0].gl_Position.xy, gl_in[1].gl_Position.xy), gl_in[2].gl_Position.xy);
    for (int i = 0; i < 4; ++i) {
        gl_Position = vec4((i & 1) == 0 ? lo.x : hi.x, (i & 2) == 0 ? lo.y : hi.y, 0.0, 1.0);
        g_col = vec4(c_col[0].rg, float(gl_PrimitiveIDIn) / 255.0, 1.0);
        EmitVertex();
    }
}
