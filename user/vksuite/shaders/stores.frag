#version 450
// Fragment stores: a fragment counter, a hit count per pixel and the pixel's index in a storage image
layout(early_fragment_tests) in;
layout(location = 0) in vec4 v_col;
layout(location = 0) out vec4 o_col;
layout(std430, set = 0, binding = 1) buffer F { uint count; uint hits[]; } fb;
layout(set = 0, binding = 2, r32ui) uniform writeonly uimage2D img;
void main() {
    const ivec2 p = ivec2(gl_FragCoord.xy);
    atomicAdd(fb.count, 1u);
    atomicAdd(fb.hits[p.y * 32 + p.x], 1u);
    imageStore(img, p, uvec4(uint(p.y * 1000 + p.x + 1)));
    o_col = v_col;
}
