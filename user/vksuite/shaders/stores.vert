#version 450
// Vertex stores: an invocation counter and each vertex's position by gl_VertexIndex
layout(location = 0) in vec2 a_pos;
layout(location = 1) in vec4 a_col;
layout(location = 0) out vec4 v_col;
layout(std430, set = 0, binding = 0) buffer V { uint count; uint pad[3]; vec4 pos[]; } vb;
void main() {
    gl_Position = vec4(a_pos, 0.0, 1.0);
    v_col = a_col;
    atomicAdd(vb.count, 1u);
    vb.pos[gl_VertexIndex] = vec4(a_pos, float(gl_VertexIndex), 1.0);
}
