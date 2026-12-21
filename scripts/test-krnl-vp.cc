// Host test of the private CPU vertex stage.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "GL/krnl_vp.h"
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace usr {
void* malloc(size_t n) { return ::malloc(n); }
void free(void* p) { ::free(p); }
void* realloc(void* p, size_t n) { return ::realloc(p, n); }
}

int main() {
    auto compile = [](const char* s) { return krnlVPCreate(s, strlen(s)); };
    assert(!compile("!!ARBfp1.0 MOV result.color, fragment.color; END"));
    assert(!compile("!!ARBvp1.0 MOV result.position, program.local[16]; END"));
    assert(!compile("!!ARBvp1.0 MOV result.position, state.matrix.mvp.inverse.row[0]; END"));
    assert(!compile("!!ARBvp1.0 MOV result.position, vertex.position; MOV result.pointsize, 1; END"));
    assert(!krnlVPRun(nullptr, nullptr, nullptr, nullptr, 0));
    KrnlVP* vp = compile("!!ARBvp1.0\n"
        "PARAM m[4] = {state.matrix.mvp}; TEMP p; MUL p, vertex.position, program.local[0];"
        "MAD p, vertex.attrib[1], program.local[1], p;"
        "DP4 result.position.x, p, m[0]; DP4 result.position.y, p, m[1];"
        "DP4 result.position.z, p, m[2]; DP4 result.position.w, p, m[3];"
        "MOV result.color, vertex.color; MOV result.fogcoord, p.z;"
        "ADD result.texcoord[1], vertex.texcoord, program.env[0]; END");
    assert(vp);
    KrnlVPParams data{};
    KrnlVPInput in[33]{};
    KrnlVPOutput out[33]{};
    for (int k = 0; k < 4; ++k) {
        data.mvp[5*k] = 1;
        data.local[0][k] = .75f;
        data.local[1][k] = .25f;
    }
    data.mvp[12] = 5;
    for (int j = 0; j < 33; ++j) {
        in[j].attrib[0][0] = j;
        in[j].attrib[1][0] = j + 4;
        in[j].attrib[0][3] = in[j].attrib[1][3] = 1;
        in[j].attrib[1][2] = 4 * j;
        in[j].attrib[3][2] = 2 * j;
        in[j].attrib[8][1] = j;
    }
    for (int n = 0; n <= 33; ++n) {
        data.env[0][1] = n;
        assert(krnlVPRun(vp, &data, in, out, n));
        for (int j = 0; j < n; ++j) {
            assert(out[j].position[0] == j+6 && out[j].position[2] == j && out[j].position[3] == 1);
            assert(out[j].color[2] == j*2 && out[j].fog == j && out[j].texcoord[1][1] == j+n);
        }
    }
    krnlVPDestroy(vp);
    puts("CPU vertex stage PASS");
}
