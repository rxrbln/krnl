// Execute ARB vertex assembly on a CPU before submitting fixed-function geometry.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "GL/krnl_vp.h"
#include "core/mem.h"
#include "core/shader/arb.h"
#include "core/shader/interp.h"

namespace S = gpu::shader;
namespace A = S::arb;
namespace I = S::interp;

struct KrnlVP {
    A::Program parsed;
    I::Program* program = nullptr;
    I::Machine machine;
    gpu::Vec<float> constants;
    ~KrnlVP() { I::destroy(program); }

    bool compile(const char* source, uint32_t bytes) {
        A::Limits limits;
        limits.local = limits.env = 16;
        limits.tex_coords = 2;
        if (!A::compile(S::Stage::kVertex, source, bytes, limits, parsed)) return false;
        for (const auto& p : parsed.params) {
            if (p.kind == A::ParamKind::kState && (p.state.kind != A::StateKind::kMatrix ||
                p.state.a != A::kMatMvp || p.state.b || p.state.c >= 4)) return false;
            if ((p.kind == A::ParamKind::kLocal || p.kind == A::ParamKind::kEnv) && p.index >= 16) return false;
        }
        program = I::create(parsed.m);
        if (!program || I::find_output(program, S::Sem::kPosition, 0) == ~0u) return false;
        for (uint32_t i = 0; i < I::info(program).inputs; ++i) {
            auto& a = I::input(program, i);
            if (a.sem != S::Sem::kGeneric || a.index >= 16) return false;
        }
        for (uint32_t i = 0; i < I::info(program).outputs; ++i) {
            auto& o = I::output(program, i);
            if (o.sem == S::Sem::kTexCoord && o.index < 2) continue;
            if (o.index || (o.sem != S::Sem::kPosition && o.sem != S::Sem::kColor && o.sem != S::Sem::kFog)) return false;
        }
        return constants.resize(parsed.params.size() * 4) && machine.bind(program);
    }

    void bind(const KrnlVPParams& state) {
        uint32_t n = 0;
        for (const auto& p : parsed.params)
            for (unsigned k = 0; k < 4; ++k) {
                switch (p.kind) {
                case A::ParamKind::kState: constants[n++] = state.mvp[4 * k + p.state.c]; break;
                case A::ParamKind::kLocal: constants[n++] = state.local[p.index][k]; break;
                case A::ParamKind::kEnv: constants[n++] = state.env[p.index][k]; break;
                case A::ParamKind::kConst: constants[n++] = p.v[k]; break;
                }
            }
        if (n) machine.set_cbuf(0, reinterpret_cast<const uint8_t*>(constants.data()), n * sizeof(float));
    }
};

KrnlVP* krnlVPCreate(const char* source, uint32_t bytes) {
    if (!source || !bytes || bytes > 65536) return nullptr;
    auto* vp = gpu::make<KrnlVP>();
    if (vp && vp->compile(source, bytes)) return vp;
    krnlVPDestroy(vp);
    return nullptr;
}

void krnlVPDestroy(KrnlVP* vp) { gpu::destroy(vp); }

int krnlVPRun(KrnlVP* vp, const KrnlVPParams* params, const KrnlVPInput* in, KrnlVPOutput* out, uint32_t count) {
    if (!vp || !params || (count && (!in || !out))) return 0;
    vp->bind(*params);
    auto& machine = vp->machine;
    auto* p = vp->program;
    while (count) {
        const uint32_t n = count < I::kRunLanes ? count : I::kRunLanes;
        const uint32_t mask = (1u << n) - 1;
        for (uint32_t i = 0; i < I::info(p).inputs; ++i) {
            const uint32_t slot = I::input(p, i).index;
            for (uint32_t j = 0; j < n; ++j)
                for (uint32_t k = 0; k < 4; ++k)
                    machine.in(i, 0, j / 4)->v[k][j % 4] = __builtin_bit_cast(uint32_t, in[j].attrib[slot][k]);
        }
        if (machine.run(mask, false) != mask) return 0;
        for (uint32_t j = 0; j < n; ++j) out[j] = {};
        for (uint32_t i = 0; i < I::info(p).outputs; ++i) {
            auto& o = I::output(p, i);
            for (uint32_t j = 0; j < n; ++j) {
                float* dst = o.sem == S::Sem::kPosition ? out[j].position : o.sem == S::Sem::kColor ? out[j].color :
                             o.sem == S::Sem::kFog ? &out[j].fog : out[j].texcoord[o.index];
                for (uint32_t k = 0; k < (o.sem == S::Sem::kFog ? 1u : 4u); ++k)
                    dst[k] = __builtin_bit_cast(float, machine.out(i, j / 4)->v[k][j % 4]);
            }
        }
        count -= n, out += n, in += n;
    }
    return 1;
}
