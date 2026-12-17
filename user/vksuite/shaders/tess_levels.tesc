#version 450
// Passes a patch on, with the levels of the push constants
layout(vertices = 4) out;
layout(location = 0) in vec4 v_col[];
layout(location = 0) out vec4 c_col[];
layout(push_constant) uniform Levels { vec4 outer; vec2 inner; } u;
void main() {
    gl_out[gl_InvocationID].gl_Position = gl_in[gl_InvocationID].gl_Position;
    c_col[gl_InvocationID] = v_col[gl_InvocationID];
    gl_TessLevelOuter[0] = u.outer.x;
    gl_TessLevelOuter[1] = u.outer.y;
    gl_TessLevelOuter[2] = u.outer.z;
    gl_TessLevelOuter[3] = u.outer.w;
    gl_TessLevelInner[0] = u.inner.x;
    gl_TessLevelInner[1] = u.inner.y;
}
