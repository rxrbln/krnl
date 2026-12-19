// Host checks for PowerVR Rogue USC encoders, fragment emitter and PDS wrappers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/pvr-rogue/usc.h"
#include "drivers/pvr-rogue/pds.h"
#include "drivers/pvr-rogue/target.h"
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace usr {
void* malloc(size_t n) { return std::malloc(n); }
void free(void* p) { std::free(p); }
} // namespace usr

namespace {

using namespace pvr::rogue;

void expect_bytes(const uint8_t* got, const uint8_t* want, size_t n) {
    if (std::memcmp(got, want, n) != 0) {
        std::fprintf(stderr, "byte mismatch:\n got:");
        for (size_t i = 0; i < n; ++i) std::fprintf(stderr, " %02x", got[i]);
        std::fprintf(stderr, "\nwant:");
        for (size_t i = 0; i < n; ++i) std::fprintf(stderr, " %02x", want[i]);
        std::fprintf(stderr, "\n");
        std::abort();
    }
}

void test_encoders() {
    uint8_t b[16]{};
    {
        static const uint8_t w[] = {0x48, 0x20, 0xb0, 0x01, 0xc4, 0x40, 0x90, 0xc0,
                                    0x00, 0xc0, 0x00, 0x00, 0x00, 0xff, 0xf1, 0xff};
        assert(usc::enc_pixiter_w(b, usc::temp(0), 0, usc::coeff(4), usc::coeff(0), 1) == 16);
        expect_bytes(b, w, 16);
    }
    {
        static const uint8_t w[] = {0x02, 0x80, 0x6a, 0xff};
        assert(usc::enc_wdf(b, 0) == 4);
        expect_bytes(b, w, 4);
        static const uint8_t w1[] = {0x02, 0x80, 0xea, 0xff};
        assert(usc::enc_wdf(b, 1) == 4);
        expect_bytes(b, w1, 4);
        // pco align padding folded into the group length (captured form).
        static const uint8_t wp[] = {0x03, 0x80, 0x6a, 0xff, 0xf1, 0xff};
        assert(usc::enc_wdf(b, 0, 2) == 6);
        expect_bytes(b, wp, 6);
        static const uint8_t wp6[] = {0x05, 0x80, 0x6a, 0xff, 0xf3, 0xff,
                                      0xff, 0xff, 0xff, 0xff};
        assert(usc::enc_wdf(b, 0, 6) == 10);
        expect_bytes(b, wp6, 10);
    }
    {
        // Captured vendor smp2d (nncoords, 2-channel) and derived normalized
        // 4-channel float form.
        static const uint8_t cap[] = {0x57, 0x20, 0xe4, 0x54, 0x08, 0x84, 0x60,
                                      0x80, 0x00, 0x88, 0x80, 0xa1, 0x00, 0xff};
        assert(usc::enc_smp2d(b, usc::temp(1), 0, usc::temp(0), usc::shared(4),
                              usc::shared(0), 2, false, true) == 14);
        expect_bytes(b, cap, 14);
        static const uint8_t nrm[] = {0x57, 0x20, 0xf4, 0x5c, 0x00, 0x84, 0x60,
                                      0x80, 0x00, 0x88, 0x80, 0xa1, 0x00, 0xff};
        assert(usc::enc_smp2d(b, usc::temp(1), 0, usc::temp(0), usc::shared(4),
                              usc::shared(0), 4, true, false) == 14);
        expect_bytes(b, nrm, 14);
        // Larger destination temp uses the 3-byte upper-source variant and
        // still totals 14 bytes.
        uint8_t big[14]{};
        assert(usc::enc_smp2d(big, usc::temp(40), 0, usc::temp(8), usc::shared(4),
                              usc::shared(0), 4, true, false) == 14);
        assert(big[0] == 0x57 && big[1] == 0x20 && big[11] == 0xe8 &&
               big[12] == 0x01 && big[13] == 0x00);
    }
    {
        static const uint8_t w[] = {0x68, 0x42, 0xd0, 0x3c, 0xfa, 0x10, 0x87, 0xc0,
                                    0xc0, 0x80, 0x10, 0x00, 0x32, 0xc1, 0x00, 0xff};
        assert(usc::enc_max(b, usc::temp(1), usc::temp(0), usc::const_reg(0)) == 16);
        expect_bytes(b, w, 16);
    }
    {
        static const uint8_t w[] = {0x68, 0x42, 0xd0, 0x3c, 0xf0, 0x11, 0x87, 0xc1,
                                    0xc0, 0x82, 0x10, 0x00, 0x32, 0xa4, 0x00, 0xff};
        assert(usc::enc_min(b, usc::internal(0), usc::temp(1), usc::const_reg(64)) == 16);
        expect_bytes(b, w, 16);
    }
    {
        static const uint8_t w[] = {0x58, 0x92, 0x06, 0x9c, 0x20, 0xa4, 0x00, 0x00,
                                    0x00, 0x2c, 0xc0, 0x00, 0xf2, 0xff, 0xff, 0xff};
        assert(usc::enc_pack_u8888(b, usc::temp(0), usc::internal(0)) == 16);
        expect_bytes(b, w, 16);
    }
    {
        // repeat-4 unpck.u8888.scale from PIXOUT o0 into r4..r7.
        static const uint8_t w[] = {0x38, 0x8a, 0x06, 0x9c, 0x20, 0x20, 0x00, 0x00,
                                    0x44, 0xff, 0xf3, 0xff, 0xff, 0xff, 0xff, 0xff};
        assert(usc::enc_unpck_u8888(b, usc::temp(4)) == 16);
        expect_bytes(b, w, 16);
        assert(usc::enc_unpck_u8888(b, usc::const_reg(0)) == 0);
        assert(usc::enc_unpck_u8888(b, usc::temp(64)) == 0);
    }
    {
        static const uint8_t w[] = {0x48, 0x4a, 0xd0, 0x3f, 0x87, 0xc0, 0x00, 0x00,
                                    0x00, 0x00, 0xa0, 0x00, 0xf2, 0xff, 0xff, 0xff};
        assert(usc::enc_mov(b, usc::pixout(0), usc::temp(0), true) == 16);
        expect_bytes(b, w, 16);
    }
    {
        static const uint8_t w[] = {0x88, 0x92, 0x40, 0x91, 0x80, 0x80, 0x40, 0xff,
                                    0x00, 0x00, 0xc0, 0x00, 0xf2, 0xff, 0xff, 0xff};
        assert(usc::enc_mov_imm(b, usc::temp(0), 0xff408080u) == 16);
        expect_bytes(b, w, 16);
    }
    {
        static const uint8_t w[] = {0x04, 0x80, 0xee, 0x00, 0xf2, 0xff, 0xff, 0xff};
        assert(usc::enc_end_frag(b) == 8);
        expect_bytes(b, w, 8);
    }
    {
        // Single-source sngl groups: compact 8-byte form and the extended
        // register form (3-byte source, 2-byte destination).
        static const uint8_t rcp[] = {0x24, 0x02, 0x80, 0x41, 0x00, 0x00, 0x40, 0xff};
        assert(usc::enc_sngl(b, usc::temp(0), usc::temp(1), usc::SnglOp::kRcp) == 8);
        expect_bytes(b, rcp, 8);
        static const uint8_t exp[] = {0x24, 0x02, 0x83, 0x41, 0x00, 0x00, 0x40, 0xff};
        assert(usc::enc_sngl(b, usc::temp(0), usc::temp(1), usc::SnglOp::kExp2) == 8);
        expect_bytes(b, exp, 8);
        static const uint8_t ext[] = {0x25, 0x02, 0x80, 0xc8, 0x03, 0x00, 0x00, 0x00,
                                      0xe4, 0x01};
        uint8_t ex[16]{};
        assert(usc::enc_sngl(ex, usc::temp(100), usc::temp(200), usc::SnglOp::kRcp) == 10);
        expect_bytes(ex, ext, 10);
        assert(usc::enc_sngl(b, usc::const_reg(3000), usc::temp(0), usc::SnglOp::kRcp) == 0);
    }
    {
        // FMA source 0 modifiers (bits extracted from the vendor disassembler).
        static const uint8_t w[] = {0x28, 0x02, 0xdc, 0x00, 0xc0, 0x60, 0x80, 0x40,
                                    0x00, 0x00, 0x00, 0xc0, 0x00, 0xff, 0xf1, 0xff};
        assert(usc::enc_fma(b, usc::temp(0), usc::temp(0), usc::temp(0),
                            usc::temp(0), false, true, true) == 16);
        expect_bytes(b, w, 16);
    }
}

void test_fragment_ir() {
    // Matches the fixed-function Gouraud fragment shader IR:
    //   r0 = in0; r1 = max(r0, 0); r0 = min(r1, 1); out0 = r0
    gpu::shader::Module m;
    m.stage = gpu::shader::Stage::kFragment;
    const uint32_t in = m.input(gpu::shader::Sem::kColor, 0);
    const uint32_t i0 = m.imm_f(0.0f, 0.0f, 0.0f, 0.0f);
    const uint32_t i1 = m.imm_f(1.0f, 1.0f, 1.0f, 1.0f);
    const uint32_t out = m.output(gpu::shader::Sem::kColor, 0);
    const uint32_t r0 = m.temp(), r1 = m.temp();
    m.emit(gpu::shader::Op::kMov, gpu::shader::rdst(r0), gpu::shader::isrc(in));
    m.emit(gpu::shader::Op::kMax, gpu::shader::rdst(r1), gpu::shader::rsrc(r0),
           gpu::shader::msrc(i0));
    m.emit(gpu::shader::Op::kMin, gpu::shader::rdst(r0), gpu::shader::rsrc(r1),
           gpu::shader::msrc(i1));
    m.emit(gpu::shader::Op::kMov, gpu::shader::odst(out), gpu::shader::rsrc(r0));
    assert(!m.failed());

    usc::FragProgram p{};
    assert(usc::compile_fragment(m, p));
    assert(p.uses_varying);
    assert(p.bytes > 0 && (p.bytes & 15u) == 0);
    assert(p.temps > 0 && p.temps <= 64);
    // Must contain BXE ditr varying fetches and end.frag.
    uint32_t ditr = 0;
    bool end = false, olchk = false;
    for (uint32_t i = 0; i + 8 <= p.bytes; ++i) {
        if (p.code[i] == 0x04 && p.code[i + 1] == 0x80 && p.code[i + 2] == 0x78) ++ditr;
        if (p.code[i] == 0x04 && p.code[i + 1] == 0x80 && p.code[i + 2] == 0xee) end = true;
        if (p.code[i] == 0x48 && p.code[i + 1] == 0x4a) olchk = true;
    }
    assert(ditr == 4u && end && olchk);

    // Constant color shader.
    gpu::shader::Module mc;
    mc.stage = gpu::shader::Stage::kFragment;
    const uint32_t ci = mc.imm_f(1.0f, 0.5f, 0.25f, 1.0f);
    const uint32_t co = mc.output(gpu::shader::Sem::kColor, 0);
    mc.emit(gpu::shader::Op::kMov, gpu::shader::odst(co), gpu::shader::msrc(ci));
    usc::FragProgram pc{};
    assert(usc::compile_fragment(mc, pc));
    assert(!pc.uses_varying);
    assert(pc.bytes > 0 && (pc.bytes & 15u) == 0);

    // Fragment constant-buffer sources materialize exactly like immediates.
    {
        const float vals[4] = {0.25f, -0.5f, 2.0f, 1.0f};
        uint32_t words[4];
        std::memcpy(words, vals, sizeof(words));
        gpu::shader::Module mk;
        mk.stage = gpu::shader::Stage::kFragment;
        mk.cbuf(0, 1);
        const uint32_t ko = mk.output(gpu::shader::Sem::kColor, 0);
        mk.emit(gpu::shader::Op::kMov, gpu::shader::odst(ko),
                gpu::shader::csrc(0, 0));
        usc::FragConsts fc{};
        fc.data[0] = reinterpret_cast<const uint8_t*>(words);
        fc.bytes[0] = sizeof(words);
        usc::FragProgram pk{};
        assert(usc::compile_fragment(mk, pk, false, {}, &fc));
        assert(pk.bytes > 0);

        gpu::shader::Module mi;
        mi.stage = gpu::shader::Stage::kFragment;
        const uint32_t io = mi.output(gpu::shader::Sem::kColor, 0);
        const uint32_t im = mi.imm_f(vals[0], vals[1], vals[2], vals[3]);
        mi.emit(gpu::shader::Op::kMov, gpu::shader::odst(io), gpu::shader::msrc(im));
        usc::FragProgram pi{};
        assert(usc::compile_fragment(mi, pi, false, {}, &fc));
        assert(pk.bytes == pi.bytes &&
               std::memcmp(pk.code, pi.code, pk.bytes) == 0);

        // Absent or short buffers decline without emitting a program.
        usc::FragProgram pm{};
        assert(!usc::compile_fragment(mk, pm));
        assert(std::strcmp(pm.why, "unsupported source file") == 0);
        fc.bytes[0] = 8u;
        assert(!usc::compile_fragment(mk, pm, false, {}, &fc));
        assert(std::strcmp(pm.why, "constant buffer out of range") == 0);
    }

    // Negated and absolute source operands are lowered with an FMA modifier.
    {
        gpu::shader::Module mn;
        mn.stage = gpu::shader::Stage::kFragment;
        const uint32_t i = mn.input(gpu::shader::Sem::kColor, 0);
        const uint32_t o = mn.output(gpu::shader::Sem::kColor, 0);
        const uint32_t t = mn.temp();
        auto s = gpu::shader::isrc(i);
        s.neg = true;
        mn.emit(gpu::shader::Op::kMov, gpu::shader::rdst(t), s);
        auto a = gpu::shader::rsrc(t);
        a.abs = true;
        mn.emit(gpu::shader::Op::kMov, gpu::shader::odst(o), a);
        usc::FragProgram pn{};
        assert(usc::compile_fragment(mn, pn));
        assert(pn.bytes > 0);
    }

    // Texture fragment: sampler + kTex + kMul by immediate + output.
    {
        gpu::shader::Module mt;
        mt.stage = gpu::shader::Stage::kFragment;
        const uint32_t uv = mt.input(gpu::shader::Sem::kTexCoord, 0);
        const uint32_t out = mt.output(gpu::shader::Sem::kColor, 0);
        mt.sampler(0, gpu::shader::TexTarget::k2D, gpu::shader::TexRet::kFloat);
        const uint32_t ts = mt.temp();
        auto& op = mt.emit(gpu::shader::Op::kTex, gpu::shader::rdst(ts),
                           gpu::shader::isrc(uv));
        op.unit = 0;
        op.target = gpu::shader::TexTarget::k2D;
        const uint32_t one = mt.imm_f(1.0f, 1.0f, 1.0f, 1.0f);
        const uint32_t tm = mt.temp();
        mt.emit(gpu::shader::Op::kMul, gpu::shader::rdst(tm),
                gpu::shader::rsrc(ts), gpu::shader::msrc(one));
        mt.emit(gpu::shader::Op::kMov, gpu::shader::odst(out),
                gpu::shader::rsrc(tm));
        assert(!mt.failed());
        usc::FragProgram pt{};
        assert(usc::compile_fragment(mt, pt, false));
        assert(pt.uses_texture && pt.texture_unit == 0u);
        assert(pt.input_count == 1u);
        assert(pt.bytes > 0 && (pt.bytes & 15u) == 0u);
        bool smp = false, wdf = false;
        for (uint32_t i = 0; i + 14u <= pt.bytes; ++i) {
            if (pt.code[i] == 0x57 && pt.code[i + 1] == 0x20 &&
                pt.code[i + 2] == 0xf4 && pt.code[i + 3] == 0x5c &&
                pt.code[i + 4] == 0x00)
                smp = true;
        }
        for (uint32_t i = 0; i + 4u <= pt.bytes; ++i)
            if ((pt.code[i] == 0x02 || pt.code[i] == 0x03 || pt.code[i] == 0x05) &&
                pt.code[i + 1] == 0x80 && pt.code[i + 2] == 0x6a &&
                pt.code[i + 3] == 0xff)
                wdf = true;
        assert(smp && wdf);
    }
    // Masked texture destination: only written components are defined and
    // the other components come from a separate write.
    {
        gpu::shader::Module mm;
        mm.stage = gpu::shader::Stage::kFragment;
        const uint32_t uv = mm.input(gpu::shader::Sem::kTexCoord, 0);
        const uint32_t out = mm.output(gpu::shader::Sem::kColor, 0);
        mm.sampler(0, gpu::shader::TexTarget::k2D, gpu::shader::TexRet::kFloat);
        const uint32_t t = mm.temp();
        auto& op = mm.emit(gpu::shader::Op::kTex, gpu::shader::rdst(t, 0x3u),
                           gpu::shader::isrc(uv));
        op.unit = 0; op.target = gpu::shader::TexTarget::k2D;
        const uint32_t z = mm.imm_f(0.0f, 0.0f, 1.0f, 1.0f);
        mm.emit(gpu::shader::Op::kMov, gpu::shader::odst(out, 0x3u),
                gpu::shader::rsrc(t));
        mm.emit(gpu::shader::Op::kMov, gpu::shader::odst(out, 0xcu),
                gpu::shader::msrc(z));
        assert(!mm.failed());
        usc::FragProgram pm{};
        assert(usc::compile_fragment(mm, pm, false));
        assert(pm.uses_texture && pm.texture_mask == 1u);
    }
    // Dot products lower to a mul + fma chain and replicate to the mask.
    {
        static constexpr gpu::shader::Op kDots[] = {gpu::shader::Op::kDp2,
                                                    gpu::shader::Op::kDp3,
                                                    gpu::shader::Op::kDp4};
        for (gpu::shader::Op op : kDots) {
            gpu::shader::Module md;
            md.stage = gpu::shader::Stage::kFragment;
            const uint32_t i0 = md.input(gpu::shader::Sem::kColor, 0);
            const uint32_t i1 = md.input(gpu::shader::Sem::kTexCoord, 0);
            const uint32_t o = md.output(gpu::shader::Sem::kColor, 0);
            md.emit(op, gpu::shader::odst(o), gpu::shader::isrc(i0, gpu::shader::swz(0, 1, 2, 3)),
                    gpu::shader::isrc(i1, gpu::shader::swz(0, 1, 2, 3)));
            assert(!md.failed());
            usc::FragProgram pd{};
            assert(usc::compile_fragment(md, pd, false));
            assert(pd.bytes > 0 && pd.input_count == 2u);
        }
    }
    // Single-source, divide, power, floor/fract and projective texture ops.
    {
        static const gpu::shader::Op kUnary[] = {
            gpu::shader::Op::kRcp, gpu::shader::Op::kRsq,
            gpu::shader::Op::kSqrt, gpu::shader::Op::kLog2,
            gpu::shader::Op::kExp2, gpu::shader::Op::kFloor,
            gpu::shader::Op::kFract};
        for (gpu::shader::Op op : kUnary) {
            gpu::shader::Module mu;
            mu.stage = gpu::shader::Stage::kFragment;
            const uint32_t i = mu.input(gpu::shader::Sem::kColor, 0);
            const uint32_t o = mu.output(gpu::shader::Sem::kColor, 0);
            const uint32_t t = mu.temp();
            mu.emit(op, gpu::shader::rdst(t), gpu::shader::isrc(i));
            mu.emit(gpu::shader::Op::kMov, gpu::shader::odst(o), gpu::shader::rsrc(t));
            assert(!mu.failed());
            usc::FragProgram p{};
            assert(usc::compile_fragment(mu, p, false));
            assert(p.bytes > 0 && (p.bytes & 15u) == 0u);
        }
        static const gpu::shader::Op kBinary[] = {gpu::shader::Op::kDiv,
                                                   gpu::shader::Op::kPow};
        for (gpu::shader::Op op : kBinary) {
            gpu::shader::Module mb;
            mb.stage = gpu::shader::Stage::kFragment;
            const uint32_t i0 = mb.input(gpu::shader::Sem::kColor, 0);
            const uint32_t i1 = mb.input(gpu::shader::Sem::kTexCoord, 0);
            const uint32_t o = mb.output(gpu::shader::Sem::kColor, 0);
            const uint32_t t = mb.temp();
            mb.emit(op, gpu::shader::rdst(t), gpu::shader::isrc(i0), gpu::shader::isrc(i1));
            mb.emit(gpu::shader::Op::kMov, gpu::shader::odst(o), gpu::shader::rsrc(t));
            assert(!mb.failed());
            usc::FragProgram p{};
            assert(usc::compile_fragment(mb, p, false));
            assert(p.bytes > 0 && (p.bytes & 15u) == 0u);
        }
        // Projective 2D texture: Txp divides by coord.w before sampling.
        gpu::shader::Module mp;
        mp.stage = gpu::shader::Stage::kFragment;
        const uint32_t uv = mp.input(gpu::shader::Sem::kTexCoord, 0);
        const uint32_t o = mp.output(gpu::shader::Sem::kColor, 0);
        mp.sampler(0, gpu::shader::TexTarget::k2D, gpu::shader::TexRet::kFloat);
        const uint32_t t = mp.temp();
        auto& op = mp.emit(gpu::shader::Op::kTxp, gpu::shader::rdst(t),
                           gpu::shader::isrc(uv));
        op.unit = 0; op.target = gpu::shader::TexTarget::k2D;
        mp.emit(gpu::shader::Op::kMov, gpu::shader::odst(o), gpu::shader::rsrc(t));
        assert(!mp.failed());
        usc::FragProgram pp{};
        assert(usc::compile_fragment(mp, pp, false));
        assert(pp.uses_texture && pp.texture_mask == 1u && pp.input_count == 1u);
        assert(pp.bytes > 0 && (pp.bytes & 15u) == 0u);
    }
    // Rectangle sampler: unnormalized coordinates set nncoords in the
    // smp2d group while sharing the 2D sampling path.
    {
        gpu::shader::Module mr;
        mr.stage = gpu::shader::Stage::kFragment;
        const uint32_t uv = mr.input(gpu::shader::Sem::kTexCoord, 0);
        const uint32_t o = mr.output(gpu::shader::Sem::kColor, 0);
        mr.sampler(0, gpu::shader::TexTarget::kRect, gpu::shader::TexRet::kFloat);
        const uint32_t t = mr.temp();
        auto& op = mr.emit(gpu::shader::Op::kTex, gpu::shader::rdst(t),
                           gpu::shader::isrc(uv));
        op.unit = 0; op.target = gpu::shader::TexTarget::kRect;
        mr.emit(gpu::shader::Op::kMov, gpu::shader::odst(o), gpu::shader::rsrc(t));
        assert(!mr.failed());
        usc::FragProgram pr{};
        assert(usc::compile_fragment(mr, pr, false));
        bool nn = false;
        for (uint32_t i = 0; i + 5u <= pr.bytes; ++i)
            if (pr.code[i] == 0x57 && pr.code[i + 1] == 0x20 &&
                pr.code[i + 2] == 0xf4 && pr.code[i + 3] == 0x5c &&
                pr.code[i + 4] == 0x08)
                nn = true;
        assert(pr.uses_texture && nn);
    }
    // Texture result written directly to the colour output with saturated
    // destination (lower_color_clamp folds mov.sat into the tex op).
    {
        gpu::shader::Module mo;
        mo.stage = gpu::shader::Stage::kFragment;
        const uint32_t uv = mo.input(gpu::shader::Sem::kTexCoord, 0);
        const uint32_t o = mo.output(gpu::shader::Sem::kColor, 0);
        mo.sampler(0, gpu::shader::TexTarget::k2D, gpu::shader::TexRet::kFloat);
        auto d = gpu::shader::odst(o);
        d.sat = true;
        auto& op = mo.emit(gpu::shader::Op::kTex, d, gpu::shader::isrc(uv));
        op.unit = 0; op.target = gpu::shader::TexTarget::k2D;
        assert(!mo.failed());
        usc::FragProgram po{};
        assert(usc::compile_fragment(mo, po, false));
        assert(po.uses_texture && po.input_count == 1u);
        assert(po.bytes > 0 && (po.bytes & 15u) == 0u);
    }
    // Constant fragment shader with no varying inputs compiles to the
    // 12-byte immediate moves + pack/output path with input_count 0.
    {
        gpu::shader::Module m0;
        m0.stage = gpu::shader::Stage::kFragment;
        const uint32_t o = m0.output(gpu::shader::Sem::kColor, 0);
        const uint32_t c = m0.imm_f(0.25f, 0.5f, 0.75f, 1.0f);
        m0.emit(gpu::shader::Op::kMov, gpu::shader::odst(o), gpu::shader::msrc(c));
        assert(!m0.failed());
        usc::FragProgram p0{};
        assert(usc::compile_fragment(m0, p0, false));
        assert(p0.input_count == 0u && p0.bytes > 0 && (p0.bytes & 15u) == 0u);
        assert(!p0.uses_texture && p0.texture_mask == 0u);
    }
    // Two 2D float samplers sample through shared state units 0 and 1.
    {
        gpu::shader::Module m2;
        m2.stage = gpu::shader::Stage::kFragment;
        const uint32_t uv = m2.input(gpu::shader::Sem::kTexCoord, 0);
        const uint32_t o = m2.output(gpu::shader::Sem::kColor, 0);
        m2.sampler(0, gpu::shader::TexTarget::k2D, gpu::shader::TexRet::kFloat);
        m2.sampler(1, gpu::shader::TexTarget::k2D, gpu::shader::TexRet::kFloat);
        const uint32_t t0 = m2.temp(), t1 = m2.temp(), tm = m2.temp();
        auto& op0 = m2.emit(gpu::shader::Op::kTex, gpu::shader::rdst(t0), gpu::shader::isrc(uv));
        op0.unit = 0; op0.target = gpu::shader::TexTarget::k2D;
        auto& op1 = m2.emit(gpu::shader::Op::kTex, gpu::shader::rdst(t1), gpu::shader::isrc(uv));
        op1.unit = 1; op1.target = gpu::shader::TexTarget::k2D;
        m2.emit(gpu::shader::Op::kMul, gpu::shader::rdst(tm),
                gpu::shader::rsrc(t0), gpu::shader::rsrc(t1));
        m2.emit(gpu::shader::Op::kMov, gpu::shader::odst(o), gpu::shader::rsrc(tm));
        assert(!m2.failed());
        usc::FragProgram p2{};
        assert(usc::compile_fragment(m2, p2, false));
        assert(p2.uses_texture && p2.texture_mask == 0x3u && p2.input_count == 1u);
        assert(p2.bytes > 0 && (p2.bytes & 15u) == 0u);
        uint32_t smp = 0;
        for (uint32_t i = 0; i + 14u <= p2.bytes; ++i)
            if (p2.code[i] == 0x57 && p2.code[i + 1] == 0x20 &&
                p2.code[i + 2] == 0xf4 && p2.code[i + 3] == 0x5c)
                ++smp;
        assert(smp == 2u);
    }
    // Unsupported sampler target and multiple samplers are declined.
    {
        gpu::shader::Module mb;
        mb.stage = gpu::shader::Stage::kFragment;
        const uint32_t uv = mb.input(gpu::shader::Sem::kTexCoord, 0);
        const uint32_t out = mb.output(gpu::shader::Sem::kColor, 0);
        mb.sampler(0, gpu::shader::TexTarget::kCube, gpu::shader::TexRet::kFloat);
        const uint32_t t = mb.temp();
        auto& op = mb.emit(gpu::shader::Op::kTex, gpu::shader::rdst(t),
                           gpu::shader::isrc(uv));
        op.unit = 0;
        op.target = gpu::shader::TexTarget::kCube;
        mb.emit(gpu::shader::Op::kMov, gpu::shader::odst(out), gpu::shader::rsrc(t));
        usc::FragProgram pb{};
        assert(!usc::compile_fragment(mb, pb));
        assert(pb.why != nullptr);
    }

    // Fixed-function blend and colour mask are lowered into the fragment
    // program: unpck the destination from PIXOUT, compute per component and
    // pack through the normal kColor0 output.
    {
        gpu::shader::Module mbl;
        mbl.stage = gpu::shader::Stage::kFragment;
        const uint32_t bi = mbl.input(gpu::shader::Sem::kColor, 0);
        const uint32_t bo = mbl.output(gpu::shader::Sem::kColor, 0);
        mbl.emit(gpu::shader::Op::kMov, gpu::shader::odst(bo), gpu::shader::isrc(bi));
        assert(!mbl.failed());
        usc::FragBlend fb{};
        fb.enable = true;
        fb.src_rgb = 6; fb.dst_rgb = 7; fb.eq_rgb = 0; // SRC_ALPHA / 1-SRC_ALPHA / ADD
        fb.src_a = 6; fb.dst_a = 7; fb.eq_a = 0;
        fb.color_mask = 0xfu;
        usc::FragProgram pb{};
        assert(usc::compile_fragment(mbl, pb, false, fb));
        assert(pb.bytes > 32u && (pb.bytes & 15u) == 0u && pb.temps <= 64u);
        bool unp = false;
        for (uint32_t i = 0; i + 4u <= pb.bytes; ++i)
            if (pb.code[i] == 0x38 && pb.code[i + 1] == 0x8a &&
                pb.code[i + 2] == 0x06 && pb.code[i + 3] == 0x9c)
                unp = true;
        assert(unp);

        // Subtract / reverse subtract, min/max, const factors and masks.
        const uint8_t eqs[5] = {0, 1, 2, 3, 4};
        for (uint8_t e : eqs) {
            usc::FragBlend f2 = fb;
            f2.eq_rgb = e; f2.eq_a = e;
            if (e >= 3) {
                f2.src_rgb = 0; f2.dst_rgb = 0; f2.src_a = 1; f2.dst_a = 1;
            }
            usc::FragProgram p2{};
            assert(usc::compile_fragment(mbl, p2, false, f2));
            assert(p2.bytes > 0 && (p2.bytes & 15u) == 0u);
        }
        {
            usc::FragBlend f3{};
            f3.color_mask = 0x5; // keep R and B from destination, write G/A
            usc::FragProgram p3{};
            assert(usc::compile_fragment(mbl, p3, false, f3));
            bool unp = false;
            for (uint32_t i = 0; i + 4u <= p3.bytes; ++i)
                if (p3.code[i] == 0x38 && p3.code[i + 1] == 0x8a &&
                    p3.code[i + 2] == 0x06 && p3.code[i + 3] == 0x9c)
                    unp = true;
            assert(unp);
        }
        {
            usc::FragBlend f4 = fb;
            f4.src_rgb = 10; f4.dst_rgb = 11; f4.src_a = 12; f4.dst_a = 13;
            f4.color[0] = 0.25f; f4.color[1] = 0.5f;
            f4.color[2] = 0.75f; f4.color[3] = 0.6f;
            usc::FragProgram p4{};
            assert(usc::compile_fragment(mbl, p4, false, f4));
            assert(p4.bytes > 0 && (p4.bytes & 15u) == 0u);
        }
        {
            usc::FragBlend bad = fb;
            bad.src_rgb = 15; // dual-source factor is not supported
            usc::FragProgram pbad{};
            assert(!usc::compile_fragment(mbl, pbad, false, bad));
            assert(pbad.why != nullptr);
        }
    }

    // Unsupported op is declined cleanly.
    gpu::shader::Module mu;
    mu.stage = gpu::shader::Stage::kFragment;
    const uint32_t uo = mu.output(gpu::shader::Sem::kColor, 0);
    const uint32_t ui = mu.input(gpu::shader::Sem::kColor, 0);
    const uint32_t ut = mu.temp();
    mu.emit(gpu::shader::Op::kSin, gpu::shader::rdst(ut), gpu::shader::isrc(ui));
    mu.emit(gpu::shader::Op::kMov, gpu::shader::odst(uo), gpu::shader::rsrc(ut));
    usc::FragProgram pu{};
    assert(!usc::compile_fragment(mu, pu));
    assert(pu.why != nullptr && std::strcmp(pu.why, "unsupported shader op") == 0);
}

void test_pds() {
    // Captured vertex PDS (A04 +0x400).
    {
        const auto p = pds::vertex_passthrough(0x18000u, 0x200006000ULL, 8u);
        static const uint32_t dw[] = {0x00018000u, 0x00000000u, 0x00000020u, 0x00000000u,
                                      0x00006000u, 0x00000002u, 0x80000008u, 0x00000000u};
        static const uint32_t cw[] = {0xe0080083u, 0xfc000002u, 0xd3000000u};
        assert(p.data_words == 8u && p.code_words == 3u);
        for (uint32_t i = 0; i < 8u; ++i) assert(p.data[i] == dw[i]);
        for (uint32_t i = 0; i < 3u; ++i) assert(p.code[i] == cw[i]);
    }
    // Captured triangle pixel kick (A04 +0xa0).
    {
        const auto p = pds::pixel_kick(0x18560u, 8u);
        assert(p.data[0] == 0x00018560u && p.data[1] == 0x00000010u && p.data_words == 8u);
        assert(p.code[0] == 0xf4000002u && p.code_words == 1u);
        const auto p4 = pds::pixel_kick(0x184d0u, 4u);
        assert(p4.data[1] == 0x00000008u);
    }
    // Captured pixel event PDS (A04 +0x000) and PBE state words.
    {
        const auto p = pds::pixel_event(0x18480u, 0x200000000ULL);
        static const uint32_t dw[] = {0x00018480u, 0x00000008u, 0x80000000u, 0x00082000u, 0x90000002u};
        assert(p.data_words == 8u && p.code_words == 2u);
        for (uint32_t i = 0; i < 5u; ++i) assert(p.data[i] == dw[i]);
        for (uint32_t i = 5u; i < 8u; ++i) assert(p.data[i] == 0u);
        assert(p.code[0] == 0xf0040101u && p.code[1] == 0xf4000002u);
        const auto s = pds::pixel_event(0x18480u, 0x4000000000ULL);
        assert(s.data[2] == 0u && s.data[3] == 0x00082010u);
    }
    // Captured flat coefficient program and perspective W+vec4 variant.
    {
        const auto f = pds::coeff_flat_vec4();
        static const uint32_t fw[] = {0x000c0000u, 0x80000000u, 0u, 0u};
        for (uint32_t i = 0; i < 4u; ++i) assert(f.data[i] == fw[i]);
        assert(f.code[0] == 0xf4000004u && f.code_words == 1u);
        const auto p = pds::coeff_perspective_vec4();
        static const uint32_t pw[] = {0x03000000u, 0u, 0x030d0202u, 0x80400000u};
        for (uint32_t i = 0; i < 4u; ++i) assert(p.data[i] == pw[i]);
        assert(p.code[0] == 0xf0000004u && p.code[1] == 0xf4000104u && p.code_words == 2u);
        const auto n = pds::coeff_noperspective_vec4();
        assert(n.data[0] == 0x030c0000u && n.data[1] == 0x80000000u);
        assert(n.code[0] == 0xf4000004u && n.code_words == 1u);
    }
    // Texture state PDS data block and UniTex code.
    {
        const auto d = pds::texture_state_data(0x200017200ULL);
        assert(d.data_words == 4u && d.code_words == 0u);
        assert(d.data[0] == 0x00017200u && d.data[1] == 0x00000002u);
        assert(d.data[2] == 0x90000010u && d.data[3] == 0u);
        const auto c = pds::texture_unitex_code();
        assert(c.data_words == 0u && c.code_words == 2u);
        assert(c.code[0] == 0xf4020000u && c.code[1] == 0xd3000000u);
    }
}

} // namespace

int main() {
    test_encoders();
    test_fragment_ir();
    test_pds();
    std::puts("pvr-rogue usc/pds: ok");
    return 0;
}
