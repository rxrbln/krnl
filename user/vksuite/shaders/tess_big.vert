#version 450
// Every output of 64 components
layout(location = 0) out vec4 v[15];
void main() {
    gl_Position = vec4(gl_VertexIndex, 0.0, 0.0, 1.0);
    for (int i = 0; i < 15; ++i) v[i] = vec4(gl_VertexIndex * 16 + i, 1.0, 2.0, 3.0);
}
