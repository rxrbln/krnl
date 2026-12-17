#version 450
// Each patch fills 32 x 8 pixels
layout(quads, equal_spacing, ccw) in;
layout(location = 0) in vec4 c[][14];
layout(location = 14) patch in vec4 p[30];
layout(location = 0) out vec4 g_col;
void main() {
    float bad = 0.0, first = float(gl_PrimitiveID * 32);
    for (int k = 0; k < 32; k += 5) {
        bad += abs(gl_in[k].gl_Position.x - first - float(31 - k));
        for (int i = 0; i < 14; ++i) bad += abs(c[k][i].x - (first + float(k)) * 16.0 - float(i + 1)) + abs(c[k][i].w - 3.0);
    }
    for (int i = 0; i < 30; ++i) bad += abs(p[i].x - float(i)) + abs(p[i].y - float(gl_PrimitiveID));
    gl_Position = vec4(gl_TessCoord.x * 2.0 - 1.0, (float(gl_PrimitiveID) + gl_TessCoord.y) / 2.0 - 1.0, 0.0, 1.0);
    g_col = bad == 0.0 ? vec4(0.0, float(gl_PrimitiveID * 16 + 64) / 255.0, 0.0, 1.0) : vec4(1.0, 0.0, 0.0, 1.0);
}
