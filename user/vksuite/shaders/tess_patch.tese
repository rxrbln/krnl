#version 450
layout(triangles, equal_spacing, cw) in;
layout(location = 0) in vec4 c_val[];
layout(location = 1) patch in vec4 p_val[3];
layout(location = 4) patch in Block { float sum; vec2 pos[3]; } p;
layout(location = 0) out vec4 g_col;
layout(set = 0, binding = 1) uniform Scale { vec4 scale; } u;
void main() {
    vec3 t = gl_TessCoord;
    gl_Position = vec4(t.x * p.pos[0] + t.y * p.pos[1] + t.z * p.pos[2], 0.0, 1.0);
    bool ok = p.sum == 45.0 && gl_PatchVerticesIn == 9;
    for (int i = 0; i < 9; ++i) ok = ok && c_val[i].xyz == vec3(i + 1, (i + 1) % 9 + 1, i + 1);
    g_col = ok ? p_val[gl_PrimitiveID % 3] * u.scale : vec4(1.0, 0.0, 1.0, 1.0);
    g_col.b += float(gl_PrimitiveID) / 255.0;
}
