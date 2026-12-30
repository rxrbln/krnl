// Host unit tests for NVIDIA Turing / Ampere / Ada (SM75/SM80/SM86/SM89) 128-bit SASS encoder,
// inline control words, SPH v3/v4, QMD V02_02/V03_00, TIC v2, GSP-RM RPC framing, and IR-to-SASS compiler.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/nv-turing/cg/tur_cg.h"
#include "drivers/nv-turing/cg/sm75.h"
#include "drivers/nv-turing/qmd.h"
#include "drivers/nv-turing/gsp.h"
#include "core/shader/ir.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace usr {
void* malloc(size_t n) { return ::malloc(n); }
void free(void* p) { ::free(p); }
} // namespace usr

namespace {

using namespace fb::tur;
using namespace fb::tur::cg;
using fb::nvf::CBuf;
using fb::nvf::Cmp;
using fb::nvf::FImm;
using fb::nvf::IImm;
using fb::nvf::Insn;
using fb::nvf::kBadInsn;
using fb::nvf::Mod;
using fb::nvf::Pred;
using fb::nvf::PT;
using fb::nvf::Reg;
using fb::nvf::RZ;

int g_pass = 0, g_fail = 0;

void check_eq(const char* name, uint64_t got, uint64_t want, int line) {
    if (got == want) {
        ++g_pass;
        return;
    }
    ++g_fail;
    fprintf(stderr, "FAIL line %d (%s): got 0x%016llx, want 0x%016llx\n", line, name,
            static_cast<unsigned long long>(got), static_cast<unsigned long long>(want));
}

void check_true(const char* name, bool ok, int line) {
    if (ok) {
        ++g_pass;
        return;
    }
    ++g_fail;
    fprintf(stderr, "FAIL line %d (%s)\n", line, name);
}

#define CHECK_EQ(name, got, want) check_eq(name, static_cast<uint64_t>(got), static_cast<uint64_t>(want), __LINE__)
#define CHECK(name, cond) check_true(name, static_cast<bool>(cond), __LINE__)

constexpr uint64_t bits64(uint64_t v, unsigned lo, unsigned n) {
    return (v >> lo) & (n >= 64 ? ~uint64_t{0} : (uint64_t{1} << n) - 1);
}

void test_inline_ctrl_word() {
    // Control word layout in bits [127:105] (hi[63:41]):
    //   105..108 stall (4), 109 no_yield (1), 110..112 wr_bar (3), 113..115 rd_bar (3),
    //   116..121 wt_mask (6), 122..125 reuse (4), 126..127 reserved (0)
    const uint32_t c0 = ctrl_word(5, true, 2, 7, 0x15, 0x3);
    CHECK_EQ("ctrl stall", bits64(c0, 0, 4), 5);
    CHECK_EQ("ctrl no_yield", bits64(c0, 4, 1), 1);
    CHECK_EQ("ctrl wr_bar", bits64(c0, 5, 3), 2);
    CHECK_EQ("ctrl rd_bar", bits64(c0, 8, 3), 7);
    CHECK_EQ("ctrl wt_mask", bits64(c0, 11, 6), 0x15);
    CHECK_EQ("ctrl reuse", bits64(c0, 17, 4), 0x3);

    const Insn128 raw = sm75_ffma_r(3, 4, 5, 6, true, true);
    const Insn128 sched = with_ctrl(raw, c0);
    CHECK_EQ("sched keeps lo", sched.lo, raw.lo);
    CHECK_EQ("sched keeps hi payload", insn_bits(sched, 64, 41), insn_bits(raw, 64, 41));
    CHECK_EQ("sched stall [108:105]", insn_bits(sched, 105, 4), 5);
    CHECK_EQ("sched yield [109]", insn_bits(sched, 109, 1), 1);
    CHECK_EQ("sched wr_bar [112:110]", insn_bits(sched, 110, 3), 2);
    CHECK_EQ("sched rd_bar [115:113]", insn_bits(sched, 113, 3), 7);
    CHECK_EQ("sched wt_mask [121:116]", insn_bits(sched, 116, 6), 0x15);
    CHECK_EQ("sched reuse [125:122]", insn_bits(sched, 122, 4), 0x3);
    CHECK_EQ("sched top2 [127:126]", insn_bits(sched, 126, 2), 0);
}

void test_direct_builders() {
    // MOV reg, imm32, cbuf
    const Insn128 mr = sm75_mov_r(3, 5);
    CHECK_EQ("MOV.R opc", insn_bits(mr, 0, 12), 0x202);
    CHECK_EQ("MOV.R pred", insn_bits(mr, 12, 4), 7);
    CHECK_EQ("MOV.R dst", insn_bits(mr, 16, 8), 3);
    CHECK_EQ("MOV.R src", insn_bits(mr, 32, 8), 5);
    CHECK_EQ("MOV.R lanes", insn_bits(mr, 72, 4), 0xf);

    const Insn128 mi = sm75_mov_i(2, 0x3f800000u);
    CHECK_EQ("MOV.I opc", insn_bits(mi, 0, 12), 0x802);
    CHECK_EQ("MOV.I dst", insn_bits(mi, 16, 8), 2);
    CHECK_EQ("MOV.I imm32", insn_bits(mi, 32, 32), 0x3f800000u);

    const Insn128 mc = sm75_mov_c(4, 2, 0x140);
    CHECK_EQ("MOV.C opc", insn_bits(mc, 0, 12), 0xa02);
    CHECK_EQ("MOV.C off", insn_bits(mc, 38, 16), 0x140);
    CHECK_EQ("MOV.C bank", insn_bits(mc, 54, 5), 2);

    // FFMA / FADD / FMUL
    const Insn128 ff = sm75_ffma_r(7, 8, 9, 10, true, true, false, 0);
    CHECK_EQ("FFMA opc", insn_bits(ff, 0, 12), 0x223);
    CHECK_EQ("FFMA dst", insn_bits(ff, 16, 8), 7);
    CHECK_EQ("FFMA a", insn_bits(ff, 24, 8), 8);
    CHECK_EQ("FFMA b", insn_bits(ff, 32, 8), 9);
    CHECK_EQ("FFMA c", insn_bits(ff, 64, 8), 10);
    CHECK_EQ("FFMA sat", insn_bits(ff, 77, 1), 1);
    CHECK_EQ("FFMA ftz", insn_bits(ff, 80, 1), 1);

    const Insn128 fa = sm75_fadd_r(1, 2, 3, true, true);
    CHECK_EQ("FADD opc", insn_bits(fa, 0, 12), 0x221);
    CHECK_EQ("FADD sat", insn_bits(fa, 77, 1), 1);
    CHECK_EQ("FADD ftz", insn_bits(fa, 80, 1), 1);

    const Insn128 fm = sm75_fmul_r(4, 5, 6, true, false);
    CHECK_EQ("FMUL opc", insn_bits(fm, 0, 12), 0x220);
    CHECK_EQ("FMUL src2=RZ", insn_bits(fm, 64, 8), 255);
    CHECK_EQ("FMUL pdiv", insn_bits(fm, 84, 3), 4);

    // IADD3 / IMAD / IMAD.WIDE
    const Insn128 ia3 = sm75_iadd3_r(11, 12, 13, 14, true, false, true, 1, 7);
    CHECK_EQ("IADD3 opc", insn_bits(ia3, 0, 12), 0x210);
    CHECK_EQ("IADD3 a/b/c", insn_bits(ia3, 24, 8) | (insn_bits(ia3, 32, 8) << 8) | (insn_bits(ia3, 64, 8) << 16),
             0x0e0d0cu);
    CHECK_EQ("IADD3 neg_a", insn_bits(ia3, 72, 1), 1);
    CHECK_EQ("IADD3 neg_c", insn_bits(ia3, 75, 1), 1);
    CHECK_EQ("IADD3 pout0", insn_bits(ia3, 81, 3), 1);

    const Insn128 im = sm75_imad_r(1, 2, 3, 4, true);
    CHECK_EQ("IMAD opc", insn_bits(im, 0, 12), 0x224);
    CHECK_EQ("IMAD sgn", insn_bits(im, 73, 1), 1);

    const Insn128 imw = sm75_imad_wide_r(2, 4, 5, 6, false);
    CHECK_EQ("IMAD.WIDE opc", insn_bits(imw, 0, 12), 0x225);

    // ISETP / FSETP / SEL / SHF / LOP3
    const Insn128 isp = sm75_isetp_r(1, 7, 2, true, 4, 5);
    CHECK_EQ("ISETP opc", insn_bits(isp, 0, 12), 0x20c);
    CHECK_EQ("ISETP sgn", insn_bits(isp, 73, 1), 1);
    CHECK_EQ("ISETP cond3", insn_bits(isp, 76, 3), 2);
    CHECK_EQ("ISETP pd0", insn_bits(isp, 81, 3), 1);
    CHECK_EQ("ISETP pd1", insn_bits(isp, 84, 3), 7);

    const Insn128 fsp = sm75_fsetp_r(2, 3, 9, 6, 7, true);
    CHECK_EQ("FSETP opc", insn_bits(fsp, 0, 12), 0x20b);
    CHECK_EQ("FSETP cond4", insn_bits(fsp, 76, 4), 9);
    CHECK_EQ("FSETP ftz", insn_bits(fsp, 80, 1), 1);
    CHECK_EQ("FSETP pd0/pd1", insn_bits(fsp, 81, 6), 2u | (3u << 3));

    const Insn128 sl = sm75_sel_r(1, 2, 3, 0, true);
    CHECK_EQ("SEL opc", insn_bits(sl, 0, 12), 0x207);
    CHECK_EQ("SEL cond/inv", insn_bits(sl, 87, 4), 8u);

    const Insn128 shf = sm75_shf_r(1, 2, 3, 4, true, 2, true, false);
    CHECK_EQ("SHF.R opc", insn_bits(shf, 0, 12), 0x219);
    CHECK_EQ("SHF.R dtype", insn_bits(shf, 73, 2), 2);
    CHECK_EQ("SHF.R wrap/right", insn_bits(shf, 75, 2), 3);

    const Insn128 lop3 = sm75_lop3_r(5, 6, 7, 8, 0xca);
    CHECK_EQ("LOP3 opc", insn_bits(lop3, 0, 12), 0x212);
    CHECK_EQ("LOP3 lut", insn_bits(lop3, 72, 8), 0xca);

    // LD / ST / LDG / STG on SM75 vs SM80/SM86/SM89 (memory ordering differences!)
    const Insn128 ld75 = sm75_ld(1, 2, 16, 4, true, 75, MemOrder::kStrongGpu);
    const Insn128 ld86 = sm75_ld(1, 2, 16, 4, true, 86, MemOrder::kStrongGpu);
    CHECK_EQ("LD opc", insn_bits(ld75, 0, 12), 0x980);
    CHECK_EQ("LD SM75 mem_order", insn_bits(ld75, 77, 4), 2u | (2u << 2)); // scope=GPU(2), order=Strong(2)
    CHECK_EQ("LD SM86 mem_order", insn_bits(ld86, 77, 4), 0x7u);           // SM80+ Strong.GPU = 0x7
    CHECK_EQ("LD UGPR mode", insn_bits(ld75, 91, 1), 1);

    const Insn128 ldg75 = sm75_ldg(3, 4, 64, 5, true, 75, MemOrder::kStrongSys);
    const Insn128 ldg89 = sm75_ldg(3, 4, 64, 5, true, 89, MemOrder::kStrongSys);
    CHECK_EQ("LDG opc", insn_bits(ldg75, 0, 12), 0x981);
    CHECK_EQ("LDG off24", insn_bits(ldg75, 40, 24), 64);
    CHECK_EQ("LDG SM75 Strong.Sys", insn_bits(ldg75, 77, 4), 3u | (2u << 2));
    CHECK_EQ("LDG SM89 Strong.Sys", insn_bits(ldg89, 77, 4), 0xau);

    const Insn128 st80 = sm75_st(5, 6, -16, 4, true, 80, MemOrder::kWeak);
    CHECK_EQ("ST opc", insn_bits(st80, 0, 12), 0x985);
    CHECK_EQ("ST SM80 Weak", insn_bits(st80, 77, 4), 0x0u);

    const Insn128 stg80 = sm75_stg(5, 6, 32, 4, true, 80, MemOrder::kStrongCta);
    CHECK_EQ("STG opc", insn_bits(stg80, 0, 12), 0x986);
    CHECK_EQ("STG SM80 Strong.CTA", insn_bits(stg80, 77, 4), 0x5u);

    // ALD / AST / IPA / TEX / TLD / S2R / BRA / EXIT / KILL / BAR / ATOMG / ATOMG.CAS
    const Insn128 ald = sm75_ald(4, 0x80, 4);
    CHECK_EQ("ALD opc", insn_bits(ald, 0, 12), 0x321);
    CHECK_EQ("ALD addr", insn_bits(ald, 40, 10), 0x80);
    CHECK_EQ("ALD comps-1", insn_bits(ald, 74, 2), 3);

    const Insn128 ast = sm75_ast(4, 0x70, 4);
    CHECK_EQ("AST opc", insn_bits(ast, 0, 12), 0x322);
    CHECK_EQ("AST data", insn_bits(ast, 32, 8), 4);
    CHECK_EQ("AST addr", insn_bits(ast, 40, 10), 0x70);

    const Insn128 ipa = sm75_ipa(2, 0x80, 0, 1);
    CHECK_EQ("IPA opc", insn_bits(ipa, 0, 12), 0x326);
    CHECK_EQ("IPA addr/4", insn_bits(ipa, 64, 8), 0x20);
    CHECK_EQ("IPA loc", insn_bits(ipa, 76, 2), 1);

    const Insn128 tex = sm75_tex(4, 0, 2, 0x08, 1, 0xf, 1, true, true, false);
    CHECK_EQ("TEX opc", insn_bits(tex, 0, 12), 0xb60);
    CHECK_EQ("TEX handle", insn_bits(tex, 40, 14), 0x08);
    CHECK_EQ("TEX dim", insn_bits(tex, 61, 3), 1);
    CHECK_EQ("TEX mask", insn_bits(tex, 72, 4), 0xf);
    CHECK_EQ("TEX aoffi/shadow", insn_bits(tex, 76, 3), 0b101);
    CHECK_EQ("TEX lodm", insn_bits(tex, 87, 3), 1);

    const Insn128 tld = sm75_tld(4, 0, 2, 0x09, 5, 0xf, 1, true, false);
    CHECK_EQ("TLD opc", insn_bits(tld, 0, 12), 0xb66);
    CHECK_EQ("TLD dim 2D_ARR", insn_bits(tld, 61, 3), 5);
    CHECK_EQ("TLD ms", insn_bits(tld, 78, 1), 1);

    const Insn128 s2r = sm75_s2r(7, 0x21);
    CHECK_EQ("S2R opc", insn_bits(s2r, 0, 12), 0x919);
    CHECK_EQ("S2R sv", insn_bits(s2r, 72, 8), 0x21);

    const Insn128 bra = sm75_bra(-32);
    CHECK_EQ("BRA opc", insn_bits(bra, 0, 12), 0x947);
    CHECK_EQ("BRA rel_dw (-8)", insn_bits(bra, 34, 48), static_cast<uint64_t>(-8ll) & ((uint64_t{1} << 48) - 1));

    const Insn128 ex = sm75_exit();
    CHECK_EQ("EXIT opc", insn_bits(ex, 0, 12), 0x94d);
    const Insn128 kl = sm75_kill(1, false);
    CHECK_EQ("KILL opc", insn_bits(kl, 0, 12), 0x95b);
    CHECK_EQ("KILL pred", insn_bits(kl, 12, 3), 1);

    const Insn128 bar = sm75_bar_sync();
    CHECK_EQ("BAR opc", insn_bits(bar, 0, 12), 0xb1d);

    const Insn128 at = sm75_atomg(1, 2, 3, 16, 0, 0, true, 86);
    CHECK_EQ("ATOMG opc", insn_bits(at, 0, 12), 0x9a8);
    CHECK_EQ("ATOMG e64", insn_bits(at, 70, 1), 1);
    CHECK_EQ("ATOMG subop", insn_bits(at, 87, 4), 0);
    CHECK_EQ("ATOMG SM86 Strong.GPU", insn_bits(at, 77, 4), 0x7);

    const Insn128 cas = sm75_atomg_cas(1, 2, 3, 4, 0, false, true, 89);
    CHECK_EQ("ATOMG.CAS opc", insn_bits(cas, 0, 12), 0x3a9);
    CHECK_EQ("ATOMG.CAS cmpr", insn_bits(cas, 32, 8), 3);
    CHECK_EQ("ATOMG.CAS data", insn_bits(cas, 64, 8), 4);
}

void test_lir_translation() {
    // Check GK104 LIR -> SM75/SM86 translation for representative instructions
    const Insn128 add_r = sm75_encode(fb::nvf::fadd(Reg(1), Reg(2), Reg(3)), 75);
    CHECK("LIR FADD.R ok", add_r != kBadInsn128);
    CHECK_EQ("LIR FADD.R opc", insn_bits(add_r, 0, 12), 0x221);

    const Insn128 add_i = sm75_encode(fb::nvf::fadd(Reg(1), Reg(2), fb::nvf::fimm(1.0f)), 86);
    CHECK("LIR FADD.I ok", add_i != kBadInsn128);
    CHECK_EQ("LIR FADD.I form2", insn_bits(add_i, 0, 12), 0x421);
    CHECK_EQ("LIR FADD.I 1.0f", insn_bits(add_i, 32, 32), 0x3f800000u);

    const Insn128 iadd_r = sm75_encode(fb::nvf::iadd(Reg(4), Reg(5), Reg(6)), 80);
    CHECK("LIR IADD->IADD3 ok", iadd_r != kBadInsn128);
    CHECK_EQ("LIR IADD3 opc", insn_bits(iadd_r, 0, 12), 0x210);
    CHECK_EQ("LIR IADD3 src2=RZ", insn_bits(iadd_r, 64, 8), 255);

    const Insn128 shl_i = sm75_encode(fb::nvf::shl(Reg(1), Reg(2), IImm(4)), 89);
    CHECK("LIR SHL->SHF.L ok", shl_i != kBadInsn128);
    CHECK_EQ("LIR SHF.L form4", insn_bits(shl_i, 0, 12), 0x819);
    CHECK_EQ("LIR SHF.L shift=4", insn_bits(shl_i, 32, 32), 4);
    CHECK_EQ("LIR SHF.L hi=R2", insn_bits(shl_i, 64, 8), 2);

    const Insn128 xor_r = sm75_encode(fb::nvf::lop(Reg(1), fb::nvf::LogicOp::kXor, Reg(2), Reg(3)), 75);
    CHECK("LIR XOR->LOP3 ok", xor_r != kBadInsn128);
    CHECK_EQ("LIR LOP3 opc", insn_bits(xor_r, 0, 12), 0x212);
    CHECK_EQ("LIR LOP3 XOR lut", insn_bits(xor_r, 72, 8), 0x3c);

    // Invalid instruction must fail cleanly with kBadInsn128
    CHECK("LIR kBadInsn rejects", sm75_encode(kBadInsn, 75) == kBadInsn128);
}

void test_sph_v3_v4() {
    SphDesc d;
    d.shader_type = 1; // VS
    d.isbe_space_sharing = true;
    d.does_global_store = true;
    d.local_mem_low = 48;
    d.vtg_imap[2] = 0xf;
    d.vtg_omap[0] = 0xf;

    uint32_t h3[kSphV3Words]{};
    build_sph_v3(d, h3);
    CHECK_EQ("SPH v3 type VTG", bits64(h3[0], 0, 5), 1);
    CHECK_EQ("SPH v3 version", bits64(h3[0], 5, 5), 3);
    CHECK_EQ("SPH v3 shader_type VS", bits64(h3[0], 10, 4), 1);
    CHECK_EQ("SPH v3 sass_version", bits64(h3[0], 17, 4), 1);
    CHECK_EQ("SPH v3 isbe_sharing", bits64(h3[0], 25, 1), 1);
    CHECK_EQ("SPH v3 local_low", h3[1], 48);

    SphDesc ps;
    ps.shader_type = 5; // PS
    ps.mrt_enable = true;
    ps.kills_pixels = true;
    ps.ps_color_rts = 0x3;
    ps.ps_writes_depth = true;
    ps.reads_interlock_ticket = true;
    ps.uses_inner_coverage = true;

    uint32_t h4[kSphV4Words]{};
    build_sph_v4(ps, h4);
    CHECK_EQ("SPH v4 type PS", bits64(h4[0], 0, 5), 2);
    CHECK_EQ("SPH v4 version", bits64(h4[0], 5, 5), 4);
    CHECK_EQ("SPH v4 shader_type PS", bits64(h4[0], 10, 4), 5);
    CHECK_EQ("SPH v4 mrt", bits64(h4[0], 14, 1), 1);
    CHECK_EQ("SPH v4 kills", bits64(h4[0], 15, 1), 1);
    CHECK_EQ("SPH v4 color RTs", h4[18], 0xffu);
    CHECK_EQ("SPH v4 depth + interlock + inner_cov", h4[19], 0x2u | 0x4u | 0x8u);
    bool pad_zero = true;
    for (unsigned i = 20; i < kSphV4Words; ++i) pad_zero &= (h4[i] == 0);
    CHECK("SPH v4 words 20..31 zero padded", pad_zero);
}

void test_qmd_v02_02_and_v03_00() {
    // Turing QMD V02_02
    QmdDesc d2;
    d2.v3_0 = false;
    d2.program_va = 0x10000123400ull;
    d2.grid[0] = 32; d2.grid[1] = 16; d2.grid[2] = 4;
    d2.block[0] = 64; d2.block[1] = 2; d2.block[2] = 1;
    d2.shared_bytes = 16384;
    d2.shared_max_bytes = 64 * 1024;
    d2.local_low_bytes = 512;
    d2.local_high_bytes = 64;
    d2.crs_bytes = kCrsBytes;
    d2.gprs = 48;
    d2.barriers = 2;
    d2.cb[0] = {true, 0x10000200000ull, 0x400};
    d2.cb[1] = {true, 0x10000300000ull, 0x1000};

    uint32_t q2[kQmdWords]{};
    build_qmd(d2, q2);
    CHECK_EQ("QMD V02_02 major", qmd_get(q2, 583, 580), 2);
    CHECK_EQ("QMD V02_02 minor", qmd_get(q2, 579, 576), 2);
    CHECK_EQ("QMD V02_02 prog_lo", qmd_get(q2, 1567, 1536), 0x00123400u);
    CHECK_EQ("QMD V02_02 prog_hi", qmd_get(q2, 1584, 1568), 0x100u);
    CHECK_EQ("QMD V02_02 gprs_v", qmd_get(q2, 656, 648), 48);
    CHECK_EQ("QMD V02_02 grid", qmd_get(q2, 415, 384), 32);
    CHECK_EQ("QMD V02_02 block0", qmd_get(q2, 607, 592), 64);
    CHECK_EQ("QMD V02_02 local_low", qmd_get(q2, 951, 928), 512);
    CHECK_EQ("QMD V02_02 barriers", qmd_get(q2, 959, 955), 2);
    CHECK_EQ("QMD V02_02 local_high", qmd_get(q2, 983, 960), 64);
    CHECK_EQ("QMD V02_02 crs", qmd_get(q2, 1015, 992), kCrsBytes);
    CHECK_EQ("QMD V02_02 cb0 valid", qmd_get(q2, 640, 640), 1);
    CHECK_EQ("QMD V02_02 cb1 size>>4", qmd_get(q2, 1087 + 64, 1075 + 64), 0x100);

    // Ampere / Ada QMD V03_00 (shifted local_low, barriers, local_high; 6-bit SM shared config; no CRS)
    QmdDesc d3 = d2;
    d3.v3_0 = true;
    d3.shared_max_bytes = 100 * 1024;
    d3.crs_bytes = 0;

    uint32_t q3[kQmdWords]{};
    build_qmd(d3, q3);
    CHECK_EQ("QMD V03_00 major", qmd_get(q3, 583, 580), 3);
    CHECK_EQ("QMD V03_00 minor", qmd_get(q3, 579, 576), 0);
    CHECK_EQ("QMD V03_00 prog_lo", qmd_get(q3, 1567, 1536), 0x00123400u);
    CHECK_EQ("QMD V03_00 prog_hi", qmd_get(q3, 1584, 1568), 0x100u);
    CHECK_EQ("QMD V03_00 gprs_v", qmd_get(q3, 656, 648), 48);
    CHECK_EQ("QMD V03_00 local_low shifted", qmd_get(q3, 759, 736), 512);
    CHECK_EQ("QMD V03_00 barriers shifted", qmd_get(q3, 767, 763), 2);
    CHECK_EQ("QMD V03_00 local_high shifted", qmd_get(q3, 1623, 1600), 64);
    CHECK_EQ("QMD V03_00 old local_low clear", qmd_get(q3, 951, 928), 0);
    CHECK_EQ("QMD V03_00 cb0 addr_lo", qmd_get(q3, 1055, 1024), 0x00200000u);
    CHECK_EQ("QMD V03_00 cb0 addr_hi", qmd_get(q3, 1072, 1056), 0x100u);
}

void test_gsp_rpc_framing() {
    uint8_t buf[512]{};
    const uint32_t payload[5] = {0x11223344u, 0x55667788u, 0xdeadbeefu, 0xcafebabeu, 0x0000c997u};
    const size_t n = gsp_rpc_pack(buf, sizeof buf, 42, GspRpcFn::kRmAlloc, payload, sizeof payload);
    CHECK("GSP pack ok", n > 0);
    CHECK_EQ("GSP pack 64B aligned", n % kGspQueueElemAlign, 0);
    CHECK_EQ("GSP pack total bytes", n, 128); // 48 + 32 + 20 = 100 -> aligned to 128

    GspMsgHdr mh{};
    GspRpcHdr rh{};
    const uint8_t* p = nullptr;
    size_t plen = 0;
    CHECK("GSP parse ok", gsp_rpc_parse(buf, n, mh, rh, p, plen));
    CHECK_EQ("GSP seq", mh.seq_num, 42);
    CHECK_EQ("GSP elem_count", mh.elem_count, 2);
    CHECK_EQ("GSP sig", rh.signature, kGspRpcSignature);
    CHECK_EQ("GSP ver", rh.header_version, kGspRpcHeaderVersion);
    CHECK_EQ("GSP fn", rh.function, static_cast<uint32_t>(GspRpcFn::kRmAlloc));
    CHECK_EQ("GSP payload len", plen, sizeof payload);
    CHECK("GSP payload match", p != nullptr && memcmp(p, payload, sizeof payload) == 0);

    // Flipping any payload bit must fail checksum validation
    buf[sizeof(GspMsgHdr) + sizeof(GspRpcHdr) + 3] ^= 0x01;
    CHECK("GSP checksum detects corruption", !gsp_rpc_parse(buf, n, mh, rh, p, plen));

    // Empty payload pack/parse round-trip
    const size_t n0 = gsp_rpc_pack(buf, sizeof buf, 7, GspRpcFn::kGspInitDone, nullptr, 0);
    CHECK_EQ("GSP empty pack size", n0, 128); // 48 + 32 = 80 -> aligned to 128
    CHECK("GSP empty parse ok", gsp_rpc_parse(buf, n0, mh, rh, p, plen));
    CHECK_EQ("GSP empty payload len", plen, 0);
    CHECK("GSP empty payload null", p == nullptr);

    // Buffer too small must fail cleanly
    CHECK("GSP small buffer rejected", gsp_rpc_pack(buf, 64, 1, GspRpcFn::kGspInitDone, nullptr, 0) == 0);
}

void test_ir_to_sass_compilation() {
    using namespace gpu::shader;
    const unsigned sms[] = {75, 80, 86, 89};

    // 1. Vertex shader across SM75, SM80, SM86, SM89: pos = in[0] * c[0][0] + c[0][1]
    {
        Module vs;
        vs.stage = Stage::kVertex;
        const uint32_t in_pos = vs.input(Sem::kGeneric, 0);
        const uint32_t out_pos = vs.output(Sem::kPosition, 0);
        vs.cbuf(0, 2);
        vs.emit(Op::kMad, odst(out_pos), isrc(in_pos), csrc(0, 0), csrc(0, 1));
        vs.emit(Op::kRet);
        const char* val = nullptr;
        CHECK("VS IR valid", validate(vs, &val));

        for (unsigned sm : sms) {
            fb::nvf::Sm20Program sp;
            const char* err = nullptr;
            const bool ok = tur_compile(vs, sm, {}, sp, &err);
            if (!ok && err) fprintf(stderr, "VS sm%u err: %s\n", sm, err);
            CHECK("VS tur_compile ok", ok);
            CHECK("VS code has SPH v4 + 128-bit insns",
                  sp.code.size() == kSphV4Words + sp.insns * 4 && sp.insns >= 2);
            CHECK_EQ("VS SPH v4 version", bits64(sp.code[0], 5, 5), 4);
            CHECK_EQ("VS SPH v4 shader_type", bits64(sp.code[0], 10, 4), 1);
            // Last instruction must be EXIT (opcode 0x94d in bits [11:0])
            const uint32_t last_w0 = sp.code[sp.code.size() - 4];
            CHECK_EQ("VS ends with EXIT", last_w0 & 0xfffu, 0x94du);
        }
    }

    // 2. Fragment shader with texture sample + conditional discard + interpolation
    {
        Module fs;
        fs.stage = Stage::kFragment;
        const uint32_t t0 = fs.temp(), t1 = fs.temp();
        const uint32_t in_uv = fs.input(Sem::kGeneric, 0);
        const uint32_t out_col = fs.output(Sem::kColor, 0);
        fs.sampler(0, TexTarget::k2D, TexRet::kFloat);
        const uint32_t c_half = fs.imm_f(0.5f, 0.0f, 0.0f, 0.0f);
        Inst& tex = fs.emit(Op::kTex, rdst(t0), isrc(in_uv));
        tex.unit = 0;
        tex.target = TexTarget::k2D;
        fs.emit(Op::kSlt, rdst(t1, 1), rsrc(t0, swz_rep(3)), msrc(c_half, swz_rep(0)));
        fs.emit(Op::kKill, Dst{}, rsrc(t1, swz_rep(0)));
        fs.emit(Op::kMov, odst(out_col), rsrc(t0));
        fs.emit(Op::kRet);
        const char* val = nullptr;
        CHECK("FS IR valid", validate(fs, &val));

        fb::nvf::Sm20Program sp;
        const char* err = nullptr;
        const bool ok = tur_compile(fs, 86, {}, sp, &err);
        if (!ok && err) fprintf(stderr, "FS sm86 err: %s\n", err);
        CHECK("FS SM86 tur_compile ok", ok);
        CHECK("FS kills flag", sp.kills);
        CHECK_EQ("FS SPH v4 version", bits64(sp.code[0], 5, 5), 4);
        CHECK_EQ("FS SPH v4 kills", bits64(sp.code[0], 15, 1), 1);
        bool saw_tex = false, saw_kill = false, saw_ipa = false;
        for (size_t off = kSphV4Words; off + 4 <= sp.code.size(); off += 4) {
            const uint32_t opc = sp.code[off] & 0xfffu;
            if (opc == 0xb60) saw_tex = true;
            if (opc == 0x95b) saw_kill = true;
            if (opc == 0x326) saw_ipa = true;
        }
        CHECK("FS emitted IPA", saw_ipa);
        CHECK("FS emitted TEX", saw_tex);
        CHECK("FS emitted KILL", saw_kill);
    }

    // 3. Compute shader with SSBO load/store, shared memory, barrier, atomic, and no SPH header
    {
        Module cs;
        cs.stage = Stage::kCompute;
        cs.local_size[0] = 64, cs.local_size[1] = 1, cs.local_size[2] = 1;
        cs.shared_bytes = 256;
        const uint32_t t0 = cs.temp(), t1 = cs.temp(), t2 = cs.temp(), t3 = cs.temp(), t4 = cs.temp(), t5 = cs.temp();
        const uint32_t gid = cs.input(Sem::kGlobalId, 0, Interp::kFlat, 0x7);
        const uint32_t lid = cs.input(Sem::kLocalId, 0, Interp::kFlat, 0x7);
        cs.sbuf(0, false);
        cs.sbuf(1, true);
        const uint32_t k4_1 = cs.imm_u(4, 1, 0, 0);
        cs.emit(Op::kIMul, rdst(t0, 1), isrc(gid, swz_rep(0)), msrc(k4_1, swz_rep(0)));
        Inst& ld = cs.emit(Op::kLdG, rdst(t1, 1), rsrc(t0, swz_rep(0)));
        ld.unit = 0;
        cs.emit(Op::kIMul, rdst(t2, 1), isrc(lid, swz_rep(0)), msrc(k4_1, swz_rep(0)));
        cs.emit(Op::kStS, Dst{File::kNone, 1}, rsrc(t2, swz_rep(0)), rsrc(t1, swz_rep(0)));
        cs.emit(Op::kBarrier);
        cs.emit(Op::kLdS, rdst(t3, 1), rsrc(t2, swz_rep(0)));
        cs.emit(Op::kIAdd, rdst(t4, 1), rsrc(t3, swz_rep(0)), msrc(k4_1, swz_rep(1)));
        Inst& st = cs.emit(Op::kStG, Dst{File::kNone, 1}, rsrc(t0, swz_rep(0)), rsrc(t4, swz_rep(0)));
        st.unit = 1;
        Inst& at = cs.emit(Op::kAtomG, rdst(t5, 1), rsrc(t0, swz_rep(0)), msrc(k4_1, swz_rep(1)), msrc(k4_1, swz_rep(2)));
        at.unit = 1;
        at.atom = AtomOp::kAdd;
        cs.emit(Op::kRet);
        const char* val = nullptr;
        CHECK("CS IR valid", validate(cs, &val));

        for (unsigned sm : sms) {
            fb::nvf::Sm20Program sp;
            const char* err = nullptr;
            const bool ok = tur_compile(cs, sm, {}, sp, &err);
            if (!ok && err) fprintf(stderr, "CS sm%u err: %s\n", sm, err);
            CHECK("CS tur_compile ok", ok);
            CHECK_EQ("CS no SPH header", sp.code.size(), sp.insns * 4);
            CHECK("CS barriers flag", sp.barriers);
            CHECK("CS stores flag", sp.stores);
            bool saw_bar = false, saw_ldg = false, saw_stg = false, saw_lds = false, saw_sts = false, saw_atom = false;
            for (size_t off = 0; off + 4 <= sp.code.size(); off += 4) {
                const uint32_t opc = sp.code[off] & 0xfffu;
                if (opc == 0xb1d) saw_bar = true;
                if (opc == 0x981) saw_ldg = true;
                if (opc == 0x986) saw_stg = true;
                if (opc == 0x984) saw_lds = true;
                if (opc == 0x988) saw_sts = true;
                if (opc == 0x9a8) saw_atom = true;
            }
            CHECK("CS emitted BAR", saw_bar);
            CHECK("CS emitted LDG", saw_ldg);
            CHECK("CS emitted STG", saw_stg);
            CHECK("CS emitted LDS", saw_lds);
            CHECK("CS emitted STS", saw_sts);
            CHECK("CS emitted ATOMG", saw_atom);
        }
    }

    // 4. Unsupported SM rejected cleanly
    {
        Module m;
        m.stage = Stage::kCompute;
        m.local_size[0] = 1, m.local_size[1] = 1, m.local_size[2] = 1;
        m.emit(Op::kRet);
        fb::nvf::Sm20Program sp;
        const char* err = nullptr;
        CHECK("unsupported SM50 rejected", !tur_compile(m, 50, {}, sp, &err) && err != nullptr);
    }
}

} // namespace

int main() {
    test_inline_ctrl_word();
    test_direct_builders();
    test_lir_translation();
    test_sph_v3_v4();
    test_qmd_v02_02_and_v03_00();
    test_gsp_rpc_framing();
    test_ir_to_sass_compilation();
    printf("nv-turing SM75/SM80/SM86/SM89 test: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
