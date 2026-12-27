// Host test: the hand-written SPIR-V blobs embedded in tests/vkdemo translate to IR
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "core/shader/spirv.h"
#include <cstdio>

using namespace gpu::shader;
#include "vkdemo_blobs.inc"

static int check(const char* name, const uint32_t* w, size_t n, Stage st) {
    SpirvOptions o;
    o.stage = st;
    Module m;
    SpirvError e;
    const bool ok = spirv_to_ir(w, n, o, m, nullptr, &e);
    printf("%s: %s%s (word %u, opcode %u)\n", name, ok ? "accepted" : "rejected: ", ok ? "" : e.msg, e.word, e.opcode);
    return !ok;
}

int main() {
    int f = check("kSpirvVert", kSpirvVert, sizeof kSpirvVert / 4, Stage::kVertex);
    f += check("kSpirvFragTex", kSpirvFragTex, sizeof kSpirvFragTex / 4, Stage::kFragment);
    f += check("kSpirvFragCol", kSpirvFragCol, sizeof kSpirvFragCol / 4, Stage::kFragment);
    printf("%d unexpected results\n", f);
    return f != 0;
}
