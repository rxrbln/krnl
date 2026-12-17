#version 450
layout(location = 0) out vec4 o_col;
layout(set = 0, binding = 1) uniform sampler2D u_tex;
// Texels -8 to 7 of the 2x2 texture in both directions, two pixels for each
void main() { o_col = textureLod(u_tex, (floor(gl_FragCoord.xy / 2) - 7.5) / 2, 0); }
