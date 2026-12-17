#version 450
// Invocations hand values to their neighbours and to the patch through outputs; 3 vertices in, 9 out
layout(vertices = 9) out;
layout(location = 0) in vec4 v_col[];
layout(location = 0) out vec4 c_val[];
layout(location = 1) patch out vec4 p_val[3];
layout(location = 4) patch out Block { float sum; vec2 pos[3]; } p;
layout(set = 0, binding = 0) uniform Levels { vec4 level; } u;
void main() {
    c_val[gl_InvocationID] = vec4(gl_InvocationID + 1, 0.0, 0.0, 0.0);
    if (gl_InvocationID < gl_PatchVerticesIn) p.pos[gl_InvocationID] = gl_in[gl_InvocationID].gl_Position.xy;
    barrier();
    c_val[gl_InvocationID].y = c_val[(gl_InvocationID + 1) % 9].x;
    barrier();
    c_val[gl_InvocationID].z = c_val[(gl_InvocationID + 8) % 9].y;
    barrier();
    if (gl_InvocationID == 8) {
        float s = 0.0;
        for (int i = 0; i < 9; ++i) s += c_val[i].y;
        p.sum = s;
        for (int i = 0; i < 3; ++i) p_val[i] = v_col[i];
        gl_TessLevelOuter[0] = gl_TessLevelOuter[1] = gl_TessLevelOuter[2] = u.level.x;
        gl_TessLevelInner[0] = u.level.x;
    }
}
