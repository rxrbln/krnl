#version 450
layout(quads, fractional_even_spacing, cw) in;
layout(location = 0) in vec4 c_col[];
layout(location = 0) out vec4 g_col;
void main() {
    vec2 t = gl_TessCoord.xy;
    gl_Position = mix(mix(gl_in[0].gl_Position, gl_in[1].gl_Position, t.x), mix(gl_in[3].gl_Position, gl_in[2].gl_Position, t.x), t.y);
    g_col = mix(mix(c_col[0], c_col[1], t.x), mix(c_col[3], c_col[2], t.x), t.y);
}
