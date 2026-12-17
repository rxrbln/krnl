#version 450
// Patches of 32 vertices with 15 outputs each, and 30 of the patch
layout(vertices = 32) out;
layout(location = 0) in vec4 v[][15];
layout(location = 0) out vec4 c[][14];
layout(location = 14) patch out vec4 p[30];
void main() {
    gl_out[gl_InvocationID].gl_Position = gl_in[31 - gl_InvocationID].gl_Position;
    for (int i = 0; i < 14; ++i) c[gl_InvocationID][i] = v[gl_InvocationID][i + 1];
    if (gl_InvocationID < 30) p[gl_InvocationID] = vec4(gl_InvocationID, gl_PrimitiveID, 0.0, 1.0);
    if (gl_InvocationID == 0) {
        gl_TessLevelOuter[0] = gl_TessLevelOuter[1] = gl_TessLevelOuter[2] = gl_TessLevelOuter[3] = 64.0;
        gl_TessLevelInner[0] = gl_TessLevelInner[1] = 64.0;
    }
}
