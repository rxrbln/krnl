// Host test. Link with gpu/core/shader/ir.cc using -Iinclude -Iuser -Igpu -Ii2c.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "drivers/intel-i915/fragment.h"
#include "drivers/intel-i915/test/emu.h"
#include <cassert>
#include <cstdlib>

namespace usr {
void* malloc(size_t n) { return std::malloc(n); }
void free(void* p) { std::free(p); }
} // namespace usr

namespace sh = gpu::shader;
using namespace fb::i915;

static sh::Module module() {
    sh::Module m;
    m.stage = sh::Stage::kFragment;
    m.input(sh::Sem::kColor);
    m.output(sh::Sem::kColor);
    return m;
}

static void reject(const sh::Module& m, const char* expected) {
    Commands c;
    const char* why = nullptr;
    assert(!lower_fragment(c, 1, m, nullptr, 0, &why));
    assert(why && std::strstr(why, expected));
}

static emu::Color execute(const sh::Module& m) {
    Commands c;
    assert(lower_fragment(c, 1, m, nullptr, 0));
    emu::Shader p;
    p.fail = [](const char*, uint32_t, uint32_t) { std::abort(); };
    p.dw.assign(c.dw + c.begin(kProgram) + 1, c.dw + c.n);
    p.verify();
    emu::Color t[11]{}, constants[kConsts]{};
    t[kTDiffuse] = {{0.125, 0.25, 0.25, 0.125}};
    for (unsigned i = 0; i < m.imm.size(); ++i) {
        float f;
        std::memcpy(&f, c.dw + 2 + i, sizeof(f));
        constants[i / 4].c[i % 4] = f;
    }
    return p.run(t, constants, m.imm.empty() ? 0 : c.dw[1], [](uint32_t unit, uint32_t, bool project, const emu::Color*) {
        assert(!unit && project);
        return emu::Color{{1, 0, 0, 1}};
    });
}

int main() {
    auto m = module();
    m.temp(32);
    auto k = sh::msrc(m.imm_f(1, 1, 1, 1));
    m.emit(sh::Op::kMov, sh::rdst(0), sh::isrc(0));
    for (unsigned i = 1; i < 32; ++i) m.emit(sh::Op::kMov, sh::rdst(i), sh::rsrc(i - 1));
    m.emit(sh::Op::kDp4, sh::odst(0), sh::rsrc(31), k);
    assert(execute(m).c[0] == 0.75);
    m.code[31].dst.mask = 3;
    reject(m, "unwritten lanes");
    m.code.back().op = sh::Op::kDp2;
    assert(execute(m).c[0] == 0.375);

    auto t = module();
    t.temp();
    t.emit(sh::Op::kTxp, sh::rdst(0), sh::isrc(t.input(sh::Sem::kTexCoord)));
    t.emit(sh::Op::kMov, sh::odst(0), sh::rsrc(0));
    assert(execute(t).c[0] == 1);

    auto math = module();
    auto half = sh::msrc(math.imm_f(.5f, .5f, .5f, .5f));
    auto quarter = sh::msrc(math.imm_f(.25f, .25f, .25f, .25f));
    auto one = sh::msrc(math.imm_f(1, 1, 1, 1));
    math.emit(sh::Op::kMad, sh::odst(0), half, sh::neg(quarter), one);
    assert(execute(math).c[0] == .875);
    math.code.clear();
    math.temp();
    for (unsigned i = 0; i < 21; ++i) math.emit(sh::Op::kMad, sh::rdst(0), half, quarter, one);
    math.emit(sh::Op::kMov, sh::odst(0), sh::rsrc(0));
    assert(execute(math).c[0] == 1);
    math.code.back().op = sh::Op::kAdd;
    math.code.back().src[0] = half;
    math.code.back().src[1] = one;
    reject(math, "arithmetic limit");

    auto live = module();
    live.temp(13);
    for (unsigned i = 0; i < 13; ++i) live.emit(sh::Op::kMov, sh::rdst(i), sh::isrc(0));
    for (unsigned i = 1; i < 13; ++i) live.emit(sh::Op::kAdd, sh::rdst(0), sh::rsrc(0), sh::rsrc(i));
    live.emit(sh::Op::kMov, sh::odst(0), sh::rsrc(0));
    reject(live, "register pressure");
    auto direct = module();
    direct.emit(sh::Op::kTxp, sh::odst(0), sh::isrc(direct.input(sh::Sem::kTexCoord)));
    reject(direct, "texture");
    pnvtime::options = 4096;
    pnvtime::s.running = true;
    assert(execute(direct).c[0] == 1);
    assert(execute(direct).c[0] == 1);
    assert(pnvtime::s.fp_misses == 1 && pnvtime::s.fp_hits == 1 && pnvtime::s.fp_saved == 1);
    // A shader object and its code allocation may be modified in place.
    direct.code[0].unit = 1;
    reject(direct, "texture");
    direct.code[0].unit = 0;
    direct.inputs[1].index = 1;
    reject(direct, "varying");
    direct.inputs[1].index = 0;
    direct.code[0].op = sh::Op::kDiv;
    reject(direct, "opcode");
    assert(pnvtime::s.fp_declines[6] && pnvtime::s.fp_declines[3] && pnvtime::s.fp_declines[2]);

    auto masked = module();
    masked.temp();
    masked.emit(sh::Op::kMov, sh::rdst(0), sh::isrc(0));
    masked.emit(sh::Op::kTxp, sh::rdst(0, 3), sh::isrc(masked.input(sh::Sem::kTexCoord)));
    masked.code.back().dst.sat = true;
    masked.emit(sh::Op::kMov, sh::odst(0), sh::rsrc(0));
    const auto rgba = execute(masked);
    assert(rgba.c[0] == 1 && rgba.c[1] == 0 && rgba.c[2] == .25 && rgba.c[3] == .125);

    auto folded = module();
    folded.temp();
    folded.emit(sh::Op::kMul, sh::rdst(0), sh::isrc(0), sh::msrc(folded.imm_f(2, 2, 2, 2)));
    folded.emit(sh::Op::kMov, sh::odst(0), sh::rsrc(0));
    Commands opt;
    assert(lower_fragment(opt, 1, folded, nullptr, 0));
    assert(opt.n - opt.begin(kProgram) == 1 + 3 * 4); // 3 declarations + MUL
    assert(execute(folded).c[0] == .25);
    folded.imm[0] = fb::i915::fm::bits(4.f);
    const auto hits = pnvtime::s.fp_hits;
    assert(execute(folded).c[0] == .5 && pnvtime::s.fp_hits == hits + 1);
    folded.code.back().src[0] = sh::neg(sh::rsrc(0));
    assert(execute(folded).c[0] == 0); // Output clamps negative values.
    folded.code.back().dst.sat = true;
    assert(execute(folded).c[0] == 0);

    auto dynamic = module();
    dynamic.emit(sh::Op::kMov, sh::odst(0), sh::csrc(0, 0));
    float env[1][4] = {{1, 2, 3, 4}};
    Commands first, second;
    assert(lower_fragment(first, 1, dynamic, env, 1));
    env[0][0] = 9;
    second.put(0x1234);
    second.close(kSamplers);
    assert(lower_fragment(second, 1, dynamic, env, 1));
    assert(first.same(second, kProgram) && !first.same(second, kConstants));
    assert(second.dw[0] == 0x1234 && second.dw[3] == fb::i915::fm::bits(9.f));
    reject(dynamic, "constant index");
    pnvtime::options = 0;
    reject(masked, "texture");

    // --- Full Gen3 96-bit Programmable Pixel Shader Compiler Tests ---
    auto run_pipe = [](const sh::Module& mod, const emu::Color* t_in, const emu::Color* c_in, uint32_t nconst,
                       bool* killed = nullptr, bool* wrote_z = nullptr, double* out_z = nullptr) -> emu::Color {
        PipeFragment pf{};
        const char* why = nullptr;
        if (!compile_pipe_fragment(mod, pf, &why)) {
            fprintf(stderr, "compile_pipe_fragment failed: %s\n", why ? why : "?");
            std::abort();
        }
        emu::Shader p;
        p.fail = [](const char* f, uint32_t a, uint32_t b) {
            fprintf(stderr, "emu::Shader fail: ");
            fprintf(stderr, f, a, b);
            fprintf(stderr, "\n");
            std::abort();
        };
        assert(pf.program_words > 1u && (pf.program[0] >> 16) == 0x7d05u);
        p.dw.assign(pf.program + 1, pf.program + pf.program_words);
        p.verify();
        emu::Color consts[32]{};
        for (uint32_t i = 0; i < nconst; ++i) consts[i] = c_in[i];
        for (uint32_t i = 0; i < pf.imm_slots * 4u; ++i) {
            float f;
            std::memcpy(&f, &pf.imm[i], sizeof(f));
            consts[pf.const_slots + i / 4u].c[i % 4u] = f;
        }
        const uint32_t tot = pf.const_slots + pf.imm_slots;
        const uint32_t have = tot == 32u ? 0xFFFFFFFFu : ((1u << tot) - 1u);
        return p.run(t_in, consts, have, [](uint32_t unit, uint32_t, bool proj, const emu::Color*) {
            if (unit == 0u) return proj ? emu::Color{{0.8, 0.2, 0.1, 1.0}} : emu::Color{{0.25, 0.5, 0.75, 1.0}};
            return emu::Color{{0.5, 0.25, 0.5, 1.0}};
        }, killed, wrote_z, out_z);
    };
    auto approx = [](double a, double b, double eps = 1e-4) { return std::fabs(a - b) <= eps; };
    auto rep = [](sh::Src s, uint8_t c) { s.swizzle = sh::swz_rep(c); return s; };

    // 1. ALU ops: ADD, MUL, MAD, DP2ADD, DP3, DP4, FRC, FLR, MIN, MAX, RCP, RSQ, EXP2, LOG2, SEL/CMP, abs/neg
    {
        sh::Module pm;
        pm.stage = sh::Stage::kFragment;
        pm.input(sh::Sem::kGeneric, 0);
        pm.output(sh::Sem::kColor, 0);
        pm.temp(8);
        auto c0 = sh::csrc(0, 0);
        auto c1 = sh::csrc(0, 1);
        auto k_half = sh::msrc(pm.imm_f(0.5f, 0.5f, 0.5f, 0.5f));
        // r0 = fract(in0) -> (0.25, 0.5, 0.75, 0.0) from (1.25, 2.5, 3.75, 4.0)
        pm.emit(sh::Op::kFract, sh::rdst(0), sh::isrc(0));
        // r1.x = dp2(r0, c0), r1.y = dp3(r0, c0), r1.z = dp4(r0, c0)
        pm.emit(sh::Op::kDp2, sh::rdst(1, 1), sh::rsrc(0), c0);
        pm.emit(sh::Op::kDp3, sh::rdst(1, 2), sh::rsrc(0), c0);
        pm.emit(sh::Op::kDp4, sh::rdst(1, 4), sh::rsrc(0), c0);
        // r1.w = rcp(2.0) = 0.5
        pm.emit(sh::Op::kRcp, sh::rdst(1, 8), rep(c1, 0));
        // r2.x = rsq(4.0) = 0.5, r2.y = exp2(-1.0) = 0.5, r2.z = log2(2.0)*0.5 = 0.5
        pm.emit(sh::Op::kRsq, sh::rdst(2, 1), rep(c1, 1));
        pm.emit(sh::Op::kExp2, sh::rdst(2, 2), rep(c1, 2));
        pm.emit(sh::Op::kLog2, sh::rdst(2, 4), rep(c1, 0));
        pm.emit(sh::Op::kMul, sh::rdst(2, 4), sh::rsrc(2), k_half);
        // r2.w = min(max(abs(-1.0), 0.5), 0.25) = 0.25 (tests abs, min, max, 2-const staging)
        auto neg_abs = rep(c1, 2);
        neg_abs.abs = true;
        pm.emit(sh::Op::kMax, sh::rdst(3, 8), neg_abs, k_half); // max(1.0, 0.5) = 1.0
        pm.emit(sh::Op::kMin, sh::rdst(2, 8), sh::rsrc(3), c0); // min(1.0, 0.25) = 0.25
        // r4 = slt(r0, k_half) -> (1, 0, 0, 1); sel(r4, r2, r1) -> (r2.x, r1.y, r1.z, r2.w)
        pm.emit(sh::Op::kSlt, sh::rdst(4), sh::rsrc(0), k_half);
        pm.emit(sh::Op::kSel, sh::odst(0), sh::rsrc(4), sh::rsrc(2), sh::rsrc(1));

        emu::Color t_in[11]{};
        t_in[0] = {{1.25, 2.5, 3.75, 4.0}};
        emu::Color c_in[2] = {{{0.2, 0.2, 0.2, 0.25}}, {{2.0, 4.0, -1.0, 1.0}}};
        const emu::Color res = run_pipe(pm, t_in, c_in, 2);
        // r2.x = 0.5, r1.y = (0.25+0.5+0.75)*0.2 = 0.3, r1.z = 0.3, r2.w = 0.25
        assert(approx(res.c[0], 0.5) && approx(res.c[1], 0.3) && approx(res.c[2], 0.3) && approx(res.c[3], 0.25));
    }

    // 2. Multi-texture TEXLD + TEXLDP + TEXLDB + partial output writes + oD depth output
    {
        sh::Module tm;
        tm.stage = sh::Stage::kFragment;
        tm.input(sh::Sem::kTexCoord, 0);
        tm.input(sh::Sem::kTexCoord, 1);
        tm.output(sh::Sem::kColor, 0);
        tm.output(sh::Sem::kDepth, 0);
        tm.temp(4);
        auto t0 = sh::isrc(0), t1 = sh::isrc(1);
        auto bias = sh::msrc(tm.imm_f(1.0f, 0.5f, 0.25f, 1.0f));
        sh::Inst i_tex{};
        i_tex.op = sh::Op::kTex; i_tex.dst = sh::rdst(0); i_tex.src[0] = t0; i_tex.unit = 0; i_tex.target = sh::TexTarget::k2D;
        tm.code.push(i_tex);
        sh::Inst i_txb{};
        i_txb.op = sh::Op::kTxb; i_txb.dst = sh::rdst(1); i_txb.src[0] = t1; i_txb.src[1] = bias; i_txb.unit = 1; i_txb.target = sh::TexTarget::k2D;
        tm.code.push(i_txb);
        tm.emit(sh::Op::kAdd, sh::odst(0, 7), sh::rsrc(0), sh::rsrc(1)); // rgb = (0.75, 0.75, 1.0)
        tm.emit(sh::Op::kMov, sh::odst(0, 8), rep(bias, 1)); // a = 0.5
        tm.emit(sh::Op::kMov, sh::odst(1, 1), rep(bias, 2)); // depth = 0.25

        emu::Color t_in[11]{};
        t_in[0] = {{0.25, 0.25, 0, 1}};
        t_in[1] = {{0.5, 0.5, 0, 1}};
        bool killed = false, wrote_z = false;
        double out_z = 0.0;
        const emu::Color res = run_pipe(tm, t_in, nullptr, 0, &killed, &wrote_z, &out_z);
        assert(!killed && wrote_z && approx(out_z, 0.25));
        assert(approx(res.c[0], 0.75) && approx(res.c[1], 0.75) && approx(res.c[2], 1.0) && approx(res.c[3], 0.5));
    }

    // 3. TEXKILL discard when cond.x != 0 and pass when cond.x == 0
    {
        sh::Module km;
        km.stage = sh::Stage::kFragment;
        km.input(sh::Sem::kColor, 0);
        km.output(sh::Sem::kColor, 0);
        km.temp(1);
        auto half_k = sh::msrc(km.imm_f(0.5f, 0.5f, 0.5f, 0.5f));
        km.emit(sh::Op::kSlt, sh::rdst(0), sh::isrc(0), half_k); // 1 if color.r < 0.5
        sh::Inst kil{};
        kil.op = sh::Op::kKill; kil.src[0] = sh::rsrc(0);
        km.code.push(kil);
        km.emit(sh::Op::kMov, sh::odst(0), sh::isrc(0));

        emu::Color t_in[11]{};
        bool killed = false;
        t_in[0] = {{0.25, 1.0, 0.0, 1.0}};
        (void)run_pipe(km, t_in, nullptr, 0, &killed);
        assert(killed);
        t_in[0] = {{0.75, 1.0, 0.0, 1.0}};
        const emu::Color res = run_pipe(km, t_in, nullptr, 0, &killed);
        assert(!killed && approx(res.c[0], 0.75));
    }

    // 4. Clean rejection of unsupported features (control flow, integer ops, >32 constants)
    {
        PipeFragment pf{};
        const char* why = nullptr;
        sh::Module cf = module();
        cf.emit(sh::Op::kIf, {}, sh::isrc(0));
        cf.emit(sh::Op::kMov, sh::odst(0), sh::isrc(0));
        cf.emit(sh::Op::kEndIf, {});
        assert(!compile_pipe_fragment(cf, pf, &why) && why && std::strstr(why, "control flow"));

        sh::Module iop = module();
        iop.emit(sh::Op::kIAdd, sh::odst(0), sh::isrc(0), sh::isrc(0));
        assert(!compile_pipe_fragment(iop, pf, &why) && why && std::strstr(why, "opcode"));

        sh::Module bigc = module();
        bigc.emit(sh::Op::kMov, sh::odst(0), sh::csrc(0, 32));
        assert(!compile_pipe_fragment(bigc, pf, &why) && why && std::strstr(why, "32"));
    }

    puts("Pineview + Gen3 programmable fragment lowering passed");
}
