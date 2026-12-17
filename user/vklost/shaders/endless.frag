#version 450
layout(push_constant) uniform P { int k, n; };
layout(location = 0) out vec4 c;
void main() {
    int s = int(gl_FragCoord.x);
    for (int i = 0; i != n || k != 0; i++) s = s * 5 + 2 * i;
    c = vec4(float(n & 1), 1.0, float(s & 1), 1.0);
}
