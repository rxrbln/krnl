// Host unit tests for NVIDIA Maxwell / Pascal (SM50/SM52/SM60/SM61) SASS encoder, scheduling bundles,
// SPH v3 headers, QMD v1/v2 descriptors, GM107 TIC v2 descriptors, and IR-to-SASS compilation.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/nv-maxwell/cg/max_cg.h"
#include "drivers/nv-maxwell/cg/sm50.h"
#include "drivers/nv-maxwell/qmd.h"
#include "core/shader/ir.h"

#include <stdio.h>
#include <stdlib.h>

namespace usr {
void* malloc(size_t n) { return ::malloc(n); }
void free(void* p) { ::free(p); }
} // namespace usr

namespace {

using namespace fb::max;
using namespace fb::max::cg;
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

constexpr uint64_t bits(uint64_t v, unsigned lo, unsigned n) {
    return (v >> lo) & (n >= 64 ? ~uint64_t{0} : (uint64_t{1} << n) - 1);
}

void test_sched_bundles() {
    // Slot bit layout: stall 0..3, no_yield 4, wr_bar 5..7, rd_bar 8..10, wt_mask 11..16, reuse 17..20
    const uint32_t s0 = sched_slot(6, true, 0, 7, 0, 0);
    CHECK_EQ("s0 stall", bits(s0, 0, 4), 6);
    CHECK_EQ("s0 no_yield", bits(s0, 4, 1), 1);
    CHECK_EQ("s0 wr_bar", bits(s0, 5, 3), 0);
    CHECK_EQ("s0 rd_bar", bits(s0, 8, 3), 7);
    CHECK_EQ("s0 wt_mask", bits(s0, 11, 6), 0);
    CHECK_EQ("s0 reuse", bits(s0, 17, 4), 0);

    const uint32_t s1 = sched_slot(1, false, 7, 5, 0x01, 0x3);
    CHECK_EQ("s1 stall", bits(s1, 0, 4), 1);
    CHECK_EQ("s1 yield", bits(s1, 4, 1), 0);
    CHECK_EQ("s1 wr_bar", bits(s1, 5, 3), 7);
    CHECK_EQ("s1 rd_bar", bits(s1, 8, 3), 5);
    CHECK_EQ("s1 wt_mask", bits(s1, 11, 6), 0x01);
    CHECK_EQ("s1 reuse", bits(s1, 17, 4), 0x3);

    const uint32_t s2 = sched_slot(15, false, 7, 7, 0x3f, 0);
    const uint32_t slots[3] = {s0, s1, s2};
    const Insn sw = sched_sm50(slots);
    CHECK_EQ("sched slot0", bits(sw, 0, 21), s0);
    CHECK_EQ("sched slot1", bits(sw, 21, 21), s1);
    CHECK_EQ("sched slot2", bits(sw, 42, 21), s2);
    CHECK_EQ("sched bit63 zero", bits(sw, 63, 1), 0);
}

void test_direct_builders() {
    // MOV reg & imm32
    const Insn m_r = sm50_mov_r(3, 5);
    CHECK_EQ("MOV.R opc", bits(m_r, 48, 16), 0x5c98);
    CHECK_EQ("MOV.R dst", bits(m_r, 0, 8), 3);
    CHECK_EQ("MOV.R src", bits(m_r, 20, 8), 5);
    CHECK_EQ("MOV.R lanes", bits(m_r, 39, 4), 0xf);
    CHECK_EQ("MOV.R pred", bits(m_r, 16, 3), 7);

    const Insn m_i = sm50_mov32i(2, 0x3f800000u);
    CHECK_EQ("MOV32I opc", bits(m_i, 52, 12), 0x010);
    CHECK_EQ("MOV32I dst", bits(m_i, 0, 8), 2);
    CHECK_EQ("MOV32I imm", bits(m_i, 20, 32), 0x3f800000u);

    // FADD / FMUL / FFMA
    const Insn fa = sm50_fadd_r(1, 2, 3, true, true);
    CHECK_EQ("FADD opc", bits(fa, 51, 13), 0x5c58 >> 3);
    CHECK_EQ("FADD ftz", bits(fa, 44, 1), 1);
    CHECK_EQ("FADD sat", bits(fa, 50, 1), 1);

    const Insn fm = sm50_fmul_r(4, 5, 6, true, false);
    CHECK_EQ("FMUL opc", bits(fm, 51, 13), 0x5c68 >> 3);
    CHECK_EQ("FMUL ftz", bits(fm, 44, 1), 1);

    const Insn ff = sm50_ffma_r(7, 8, 9, 10, true, true);
    CHECK_EQ("FFMA opc", bits(ff, 55, 9), 0x5980 >> 7);
    CHECK_EQ("FFMA dst/a/b/c", bits(ff, 0, 8) | (bits(ff, 8, 8) << 8) | (bits(ff, 20, 8) << 16) | (bits(ff, 39, 8) << 24),
             0x0a090807u);
    CHECK_EQ("FFMA sat", bits(ff, 50, 1), 1);
    CHECK_EQ("FFMA ftz", bits(ff, 53, 1), 1);

    // IADD3 (Maxwell/Pascal native 3-input add)
    const Insn ia3 = sm50_iadd3_r(11, 12, 13, 14, true, false, true, true, true, 1);
    CHECK_EQ("IADD3 opc", bits(ia3, 52, 12), 0x5cc);
    CHECK_EQ("IADD3 dst", bits(ia3, 0, 8), 11);
    CHECK_EQ("IADD3 a", bits(ia3, 8, 8), 12);
    CHECK_EQ("IADD3 b", bits(ia3, 20, 8), 13);
    CHECK_EQ("IADD3 c", bits(ia3, 39, 8), 14);
    CHECK_EQ("IADD3 shift", bits(ia3, 35, 2), 1);
    CHECK_EQ("IADD3 cc/x", bits(ia3, 47, 2), 3);
    CHECK_EQ("IADD3 negs", bits(ia3, 49, 3), 0b101);

    // ISETP / FSETP / SEL / SHL / SHR / LOP
    const Insn isp = sm50_isetp_r(1, 7, 2, true, 4, 5);
    CHECK_EQ("ISETP opc", bits(isp, 52, 12), 0x5b6);
    CHECK_EQ("ISETP pd0", bits(isp, 3, 3), 1);
    CHECK_EQ("ISETP pd1", bits(isp, 0, 3), 7);
    CHECK_EQ("ISETP sgn", bits(isp, 48, 1), 1);
    CHECK_EQ("ISETP cond3", bits(isp, 49, 3), 2);

    const Insn fsp = sm50_fsetp_r(2, 3, 9, 6, 7, true);
    CHECK_EQ("FSETP opc", bits(fsp, 52, 12), 0x5bb);
    CHECK_EQ("FSETP ftz", bits(fsp, 47, 1), 1);
    CHECK_EQ("FSETP cond4", bits(fsp, 48, 4), 9);

    const Insn sl = sm50_sel_r(1, 2, 3, 0, true);
    CHECK_EQ("SEL opc", bits(sl, 48, 16), 0x5ca0);
    CHECK_EQ("SEL inv", bits(sl, 42, 1), 1);

    const Insn shl = sm50_shl_r(1, 2, 3, true);
    CHECK_EQ("SHL opc", bits(shl, 48, 16), 0x5c48);
    CHECK_EQ("SHL wrap", bits(shl, 39, 1), 1);

    const Insn shr = sm50_shr_r(1, 2, 3, true, false);
    CHECK_EQ("SHR opc", bits(shr, 49, 15), 0x5c28 >> 1);
    CHECK_EQ("SHR sgn", bits(shr, 48, 1), 1);

    const Insn lp = sm50_lop_r(1, 2, 3, 4, true, false);
    CHECK_EQ("LOP opc", bits(lp, 51, 13), 0x5c40 >> 3);
    CHECK_EQ("LOP op", bits(lp, 41, 2), 2);
    CHECK_EQ("LOP invA", bits(lp, 39, 1), 1);
    CHECK_EQ("LOP PT", bits(lp, 48, 3), 7);

    // LD / ST / LDG / STG
    const Insn ld = sm50_ld(2, 4, 0x100, 4, true, 0);
    CHECK_EQ("LD opc", bits(ld, 61, 3), 0x4); // 0x8000 top 3 bits (bit 60 is pred[2])
    CHECK_EQ("LD pred", bits(ld, 58, 3), 7);
    CHECK_EQ("LD e64", bits(ld, 52, 1), 1);
    CHECK_EQ("LD type", bits(ld, 53, 3), 4);

    const Insn st = sm50_st(2, 4, 0x100, 4, true, 0);
    CHECK_EQ("ST opc", bits(st, 61, 3), 0x5); // 0xa000 top 3 bits (bit 60 is pred[2])
    CHECK_EQ("ST pred", bits(st, 58, 3), 7);

    const Insn ldg = sm50_ldg(2, 4, 16, 4, true, 1);
    CHECK_EQ("LDG opc", bits(ldg, 51, 13), 0xeed0 >> 3);
    CHECK_EQ("LDG off", bits(ldg, 20, 24), 16);
    CHECK_EQ("LDG e64", bits(ldg, 45, 1), 1);
    CHECK_EQ("LDG cache", bits(ldg, 46, 2), 1);
    CHECK_EQ("LDG type", bits(ldg, 48, 3), 4);

    const Insn stg = sm50_stg(2, 4, -16, 5, true, 2);
    CHECK_EQ("STG opc", bits(stg, 51, 13), 0xeed8 >> 3);
    CHECK_EQ("STG off", bits(stg, 20, 24), 0xfffff0u);
    CHECK_EQ("STG type", bits(stg, 48, 3), 5);

    // ALD / AST / IPA / TEX / TLD / S2R / BRA / EXIT / KILL / BAR / ATOMG
    const Insn al = sm50_ald(0, 0x080, 4);
    CHECK_EQ("ALD opc", bits(al, 49, 15), 0xefd8 >> 1);
    CHECK_EQ("ALD addr", bits(al, 20, 10), 0x080);
    CHECK_EQ("ALD comps", bits(al, 47, 2), 3);

    const Insn as = sm50_ast(0, 0x070, 4);
    CHECK_EQ("AST opc", bits(as, 49, 15), 0xeff0 >> 1);
    CHECK_EQ("AST addr", bits(as, 20, 10), 0x070);

    const Insn ip = sm50_ipa(2, 0x080, 1, 0, 1);
    CHECK_EQ("IPA opc", bits(ip, 56, 8), 0xe0);
    CHECK_EQ("IPA addr", bits(ip, 28, 10), 0x080);
    CHECK_EQ("IPA mode", bits(ip, 54, 2), 1);
    CHECK_EQ("IPA w", bits(ip, 20, 8), 1);

    const Insn tx = sm50_tex(4, 0, 2, 8, 1, false, 0xf, 1, false, false, false);
    CHECK_EQ("TEX opc", bits(tx, 57, 7), 0xc038 >> 9);
    CHECK_EQ("TEX handle", bits(tx, 36, 13), 8);
    CHECK_EQ("TEX dim", bits(tx, 29, 2), 1);
    CHECK_EQ("TEX mask", bits(tx, 31, 4), 0xf);
    CHECK_EQ("TEX lodm", bits(tx, 55, 2), 1);

    const Insn tl = sm50_tld(4, 0, 2, 9, 1, true, 0xf, true, false, true);
    CHECK_EQ("TLD opc", bits(tl, 56, 8), 0xdc);
    CHECK_EQ("TLD array", bits(tl, 28, 1), 1);
    CHECK_EQ("TLD aoffi", bits(tl, 35, 1), 1);
    CHECK_EQ("TLD lod", bits(tl, 55, 1), 1);

    const Insn sr = sm50_s2r(0, 0x21);
    CHECK_EQ("S2R opc", bits(sr, 48, 16), 0xf0c8);
    CHECK_EQ("S2R sv", bits(sr, 20, 8), 0x21);

    const Insn br = sm50_bra(32, 0, true);
    CHECK_EQ("BRA opc", bits(br, 48, 16), 0xe240);
    CHECK_EQ("BRA pred", bits(br, 16, 4), 0x8);
    CHECK_EQ("BRA rel", bits(br, 20, 24), 32);

    CHECK_EQ("EXIT opc", bits(sm50_exit(), 48, 16), 0xe300);
    CHECK_EQ("KILL opc", bits(sm50_kill(1, false), 48, 16), 0xe330);
    CHECK_EQ("BAR opc", bits(sm50_bar_sync(), 48, 16), 0xf0a8);
    CHECK_EQ("BAR subop", bits(sm50_bar_sync(), 32, 8), 0x80);

    const Insn at = sm50_atomg(2, 4, 6, 8, 0, 0, true);
    CHECK_EQ("ATOMG opc", bits(at, 56, 8), 0xed);
    CHECK_EQ("ATOMG e64", bits(at, 48, 1), 1);
    CHECK_EQ("ATOMG off", bits(at, 28, 20), 8);

    const Insn cas = sm50_atomg_cas(2, 4, 6, 0, false, true);
    CHECK_EQ("ATOMG.CAS opc", bits(cas, 56, 8), 0xee);
    CHECK_EQ("ATOMG.CAS subop", bits(cas, 52, 4), 15);
}

void test_gk104_to_sm50_reencode() {
    using namespace fb::nvf;
    // Verify GK104 LIR words re-encode cleanly to exact SM50 SASS words
    CHECK_EQ("enc NOP", sm50_encode(nop()), sm50_nop());
    CHECK_EQ("enc EXIT", sm50_encode(exit()), sm50_exit());
    CHECK_EQ("enc KILL", sm50_encode(kil(Pred{2, true})), sm50_kill(2, true));
    CHECK_EQ("enc SYNC", sm50_encode(nop_sync()), sm50_sync());
    CHECK_EQ("enc BRA", sm50_encode(bra(64)), sm50_bra(64));
    CHECK_EQ("enc SSY", sm50_encode(ssy(96)), sm50_ssy(96));
    CHECK_EQ("enc MOV R", sm50_encode(mov(Reg{3}, Reg{5})), sm50_mov_r(3, 5));
    CHECK_EQ("enc MOV32I", sm50_encode(mov(Reg{2}, FImm{0x3f800000u})), sm50_mov32i(2, 0x3f800000u));
    CHECK_EQ("enc FADD R", sm50_encode(fadd(Reg{1}, Reg{2}, Reg{3}, Mod::kFtz | Mod::kSat)),
             sm50_fadd_r(1, 2, 3, true, true));
    CHECK_EQ("enc FMUL R", sm50_encode(fmul(Reg{4}, Reg{5}, Reg{6}, Mod::kFtz)), sm50_fmul_r(4, 5, 6, true, false));
    CHECK_EQ("enc FFMA R", sm50_encode(ffma(Reg{7}, Reg{8}, Reg{9}, Reg{10}, Mod::kFtz | Mod::kSat)),
             sm50_ffma_r(7, 8, 9, 10, true, true));
    CHECK_EQ("enc IADD R", sm50_encode(iadd(Reg{1}, Reg{2}, Reg{3})), sm50_iadd_r(1, 2, 3));
    CHECK_EQ("enc ISETP R", sm50_encode(isetp(Pred{1}, Cmp::kEq, Reg{4}, Reg{5}, true)),
             sm50_isetp_r(1, 7, 2, true, 4, 5));
    CHECK_EQ("enc FSETP R", sm50_encode(fsetp(Pred{2}, Cmp::kLtu, Reg{6}, Reg{7}, Mod::kFtz)),
             sm50_fsetp_r(2, 7, 9, 6, 7, true));
    CHECK_EQ("enc SEL R", sm50_encode(selp(Reg{1}, Reg{2}, Reg{3}, Pred{0, true})), sm50_sel_r(1, 2, 3, 0, true));
    CHECK_EQ("enc SHL R", sm50_encode(shl(Reg{1}, Reg{2}, Reg{3})), sm50_shl_r(1, 2, 3, true));
    CHECK_EQ("enc SHR R", sm50_encode(shr(Reg{1}, Reg{2}, Reg{3}, true)), sm50_shr_r(1, 2, 3, true, true));
    CHECK_EQ("enc LOP XOR", sm50_encode(lop(Reg{1}, LogicOp::kXor, Reg{3}, Reg{4})), sm50_lop_r(1, 2, 3, 4));
    CHECK_EQ("enc ALD", sm50_encode(ald(Reg{0}, 0x080, 4)), sm50_ald(0, 0x080, 4));
    CHECK_EQ("enc AST", sm50_encode(ast(0x070, Reg{0}, 4)), sm50_ast(0, 0x070, 4));
    CHECK_EQ("enc IPA", sm50_encode(ipa(Reg{2}, 0x080, Ipa::kPerspective, Reg{1})), sm50_ipa(2, 0x080, 1, 0, 1));
    CHECK_EQ("enc S2R", sm50_encode(s2r(Reg{0}, SReg::kTidX)), sm50_s2r(0, 0x21));
    CHECK_EQ("enc BAR", sm50_encode(bar_sync()), sm50_bar_sync());
    CHECK_EQ("enc LDG 64", sm50_encode(ldg(Reg{2}, Reg{4}, 16, true, MemType::kB32)), sm50_ldg(2, 4, 16, 4, true, 0));
    CHECK_EQ("enc STG 64", sm50_encode(stg(Reg{4}, 16, Reg{2}, true, MemType::kB32)), sm50_stg(2, 4, 16, 4, true, 0));
    CHECK_EQ("enc ATOMG ADD", sm50_encode(atomg(AtomHw::kAdd, Reg{2}, Reg{4}, 8, Reg{6}, true, false)),
             sm50_atomg(2, 4, 6, 8, 0, 0, true));

    // CBuf + short immediate forms
    const Insn fc = sm50_encode(fadd(Reg{1}, Reg{2}, CBuf{3, 0x40}));
    CHECK("enc FADD CBuf ok", fc != kBadInsn);
    CHECK_EQ("enc FADD CBuf opc", bits(fc, 48, 16), 0x4c58);
    CHECK_EQ("enc FADD CBuf word", bits(fc, 20, 14), 0x10);
    CHECK_EQ("enc FADD CBuf bank", bits(fc, 34, 5), 3);

    const Insn ii = sm50_encode(iadd(Reg{1}, Reg{2}, IImm{0xffffffffu})); // -1 fits 20-bit signed
    CHECK("enc IADD imm20 ok", ii != kBadInsn);
    CHECK_EQ("enc IADD imm20 opc", bits(ii, 48, 8), 0x3810 & 0xff);
    CHECK_EQ("enc IADD imm20 sign", bits(ii, 56, 1), 1);
    CHECK_EQ("enc IADD imm20 low19", bits(ii, 20, 19), 0x7ffffu);

    // Invalid input rejected
    CHECK_EQ("bad insn", sm50_encode(kBadInsn), kBadInsn);
}

void test_sph_v3() {
    // Vertex shader SPH v3
    SphV3Desc vs;
    vs.shader_type = 1;
    vs.local_mem_low = 32;
    vs.does_load_or_store = true;
    vs.vtg_imap[1] = 0xf; // generic 0
    vs.vtg_omap[0] = 0xf0000000u;
    uint32_t h[kSphV3Words];
    build_sph_v3(vs, h);
    CHECK_EQ("SPH VS type", bits(h[0], 0, 5), 1);
    CHECK_EQ("SPH VS version", bits(h[0], 5, 5), 3);
    CHECK_EQ("SPH VS stage", bits(h[0], 10, 4), 1);
    CHECK_EQ("SPH VS sass_ver", bits(h[0], 17, 4), 1);
    CHECK_EQ("SPH VS load_or_store", bits(h[0], 26, 1), 1);
    CHECK_EQ("SPH VS local_low", h[1], 32);
    CHECK_EQ("SPH VS store_req", h[4], 0xff000u);
    CHECK_EQ("SPH VS imap1", h[6], 0xf);
    CHECK_EQ("SPH VS omap0", h[13], 0xf0000000u);

    // Fragment shader SPH v3 with MRT, kill, global store, depth write
    SphV3Desc ps;
    ps.shader_type = 5;
    ps.mrt_enable = true;
    ps.kills_pixels = true;
    ps.does_global_store = true;
    ps.does_load_or_store = true;
    ps.ps_color_rts = 0x3; // RT0 + RT1
    ps.ps_writes_depth = true;
    ps.ps_imap[0x080 / 4] = 2; // generic 0.x perspective
    build_sph_v3(ps, h);
    CHECK_EQ("SPH PS type", bits(h[0], 0, 5), 2);
    CHECK_EQ("SPH PS version", bits(h[0], 5, 5), 3);
    CHECK_EQ("SPH PS stage", bits(h[0], 10, 4), 5);
    CHECK_EQ("SPH PS mrt", bits(h[0], 14, 1), 1);
    CHECK_EQ("SPH PS kills", bits(h[0], 15, 1), 1);
    CHECK_EQ("SPH PS global_store", bits(h[0], 16, 1), 1);
    CHECK_EQ("SPH PS pos_w", bits(h[5], 31, 1), 1);
    CHECK_EQ("SPH PS omap_target", h[18], 0xffu);
    CHECK_EQ("SPH PS omap_depth", h[19], 0x2u);
}

void test_qmd_v1_v2() {
    // Maxwell QMD V01_07 (0xB0C0 / 0xB1C0)
    QmdDesc m;
    m.pascal_v2 = false;
    m.program_offset = 0x200;
    m.grid[0] = 16, m.grid[1] = 8, m.grid[2] = 4;
    m.block[0] = 32, m.block[1] = 4, m.block[2] = 2;
    m.shared_bytes = 24576;
    m.local_low_bytes = 64;
    m.gprs = 28;
    m.barriers = 1;
    m.sass_version = 0x50;
    m.cb[0] = {true, 0x100020000ull, 0x400};
    m.cb[1] = {true, 0x100030000ull, 0x1000};
    uint32_t q[kQmdWords];
    build_qmd(m, q);
    CHECK_EQ("QMDv1 caching", qmd_get(q, 198, 198), 1);
    CHECK_EQ("QMDv1 inv", qmd_get(q, 255, 250), 0x3f);
    CHECK_EQ("QMDv1 prog_off", qmd_get(q, 287, 256), 0x200);
    CHECK_EQ("QMDv1 grid.x", qmd_get(q, 415, 384), 16);
    CHECK_EQ("QMDv1 grid.y", qmd_get(q, 431, 416), 8);
    CHECK_EQ("QMDv1 grid.z", qmd_get(q, 447, 432), 4);
    CHECK_EQ("QMDv1 shared", qmd_get(q, 561, 544), 24576);
    CHECK_EQ("QMDv1 ver", qmd_get(q, 579, 576), 7);
    CHECK_EQ("QMDv1 major", qmd_get(q, 583, 580), 1);
    CHECK_EQ("QMDv1 block.x", qmd_get(q, 607, 592), 32);
    CHECK_EQ("QMDv1 block.y", qmd_get(q, 623, 608), 4);
    CHECK_EQ("QMDv1 block.z", qmd_get(q, 639, 624), 2);
    CHECK_EQ("QMDv1 l1_cfg", qmd_get(q, 671, 669), 2);
    CHECK_EQ("QMDv1 cb0 valid", qmd_get(q, 640, 640), 1);
    CHECK_EQ("QMDv1 cb1 valid", qmd_get(q, 641, 641), 1);
    CHECK_EQ("QMDv1 cb0 lo", qmd_get(q, 959, 928), 0x00020000u);
    CHECK_EQ("QMDv1 cb0 hi", qmd_get(q, 967, 960), 0x01u);
    CHECK_EQ("QMDv1 cb0 sz", qmd_get(q, 991, 975), 0x400u);
    CHECK_EQ("QMDv1 local_low", qmd_get(q, 1463, 1440), 64);
    CHECK_EQ("QMDv1 bar", qmd_get(q, 1471, 1467), 1);
    CHECK_EQ("QMDv1 gprs", qmd_get(q, 1503, 1496), 28);
    CHECK_EQ("QMDv1 crs", qmd_get(q, 1527, 1504), kCrsBytes);
    CHECK_EQ("QMDv1 sass", qmd_get(q, 1535, 1528), 0x50);

    // Pascal QMD V02_01 (0xC0C0 / 0xC1C0)
    QmdDesc p = m;
    p.pascal_v2 = true;
    p.sass_version = 0x60;
    build_qmd(p, q);
    CHECK_EQ("QMDv2 caching", qmd_get(q, 134, 134), 1);
    CHECK_EQ("QMDv2 inv", qmd_get(q, 191, 186), 0x3f);
    CHECK_EQ("QMDv2 prog_off", qmd_get(q, 287, 256), 0x200);
    CHECK_EQ("QMDv2 sampler_indep", qmd_get(q, 382, 382), 1);
    CHECK_EQ("QMDv2 grid.z", qmd_get(q, 463, 448), 4);
    CHECK_EQ("QMDv2 ver", qmd_get(q, 579, 576), 1);
    CHECK_EQ("QMDv2 major", qmd_get(q, 583, 580), 2);
    CHECK_EQ("QMDv2 local_low", qmd_get(q, 951, 928), 64);
    CHECK_EQ("QMDv2 bar", qmd_get(q, 959, 955), 1);
    CHECK_EQ("QMDv2 gprs", qmd_get(q, 991, 984), 28);
    CHECK_EQ("QMDv2 crs", qmd_get(q, 1015, 992), kCrsBytes);
    CHECK_EQ("QMDv2 sass", qmd_get(q, 1023, 1016), 0x60);
    CHECK_EQ("QMDv2 cb0 lo", qmd_get(q, 1055, 1024), 0x00020000u);
    CHECK_EQ("QMDv2 cb0 hi", qmd_get(q, 1072, 1056), 0x01u);
    CHECK_EQ("QMDv2 cb0 sz>>4", qmd_get(q, 1087, 1075), 0x400u >> 4);
    CHECK_EQ("QMDv2 cb1 sz>>4", qmd_get(q, 1151, 1139), 0x1000u >> 4);
}

void test_tic2() {
    Tic2Desc td;
    td.fmt_word0 = 0x12345678u;
    td.va = 0x000100020000ull;
    td.tex_type = 1; // 2D
    td.gob_h = 3;
    td.width = 512;
    td.height = 256;
    td.depth = 1;
    td.levels = 9;
    td.base_level = 0;
    td.max_level = 8;
    uint32_t w[8];
    build_tic2(td, w);
    CHECK_EQ("TIC2 w0", w[0], 0x12345678u);
    CHECK_EQ("TIC2 va lo", w[1], 0x00020000u);
    CHECK_EQ("TIC2 va hi", bits(w[2], 0, 16), 0x0001u);
    CHECK_EQ("TIC2 hdr_ver BL", bits(w[2], 21, 3), 3);
    CHECK_EQ("TIC2 gob_h", bits(w[3], 3, 3), 3);
    CHECK_EQ("TIC2 max_mip", bits(w[3], 28, 4), 8);
    CHECK_EQ("TIC2 w-1", bits(w[4], 0, 16), 511);
    CHECK_EQ("TIC2 type 2D", bits(w[4], 23, 4), 1);
    CHECK_EQ("TIC2 h-1", bits(w[5], 0, 16), 255);
    CHECK_EQ("TIC2 norm", bits(w[5], 31, 1), 1);
    CHECK_EQ("TIC2 max_lvl", bits(w[7], 4, 4), 8);
}

void test_ir_to_sass() {
    using namespace gpu::shader;
    const unsigned kSms[] = {50u, 52u, 60u, 61u};
    // 1) Vertex shader: position = in[0] * c[0][0] + c[0][1]
    {
        Module m;
        m.stage = Stage::kVertex;
        const uint32_t in0 = m.input(Sem::kGeneric, 0);
        const uint32_t out0 = m.output(Sem::kPosition, 0);
        m.cbuf(0, 2);
        m.emit(Op::kMad, odst(out0), isrc(in0), csrc(0, 0), csrc(0, 1));
        m.emit(Op::kRet);
        const char* val = nullptr;
        CHECK("VS IR valid", validate(m, &val));
        for (unsigned sm : kSms) {
            fb::nvf::Sm20Program sp;
            const char* err = nullptr;
            CHECK("VS max_compile", max_compile(m, sm, {}, sp, &err));
            CHECK("VS SPH v3 present", sp.code.size() > kSphV3Words);
            CHECK_EQ("VS SPH version 3", bits(sp.code[0], 5, 5), 3);
            // After 20 SPH dwords, bundle payload must be a multiple of 8 dwords (32 bytes)
            CHECK_EQ("VS bundle alignment", (sp.code.size() - kSphV3Words) % 8, 0);
            CHECK("VS insns > 0", sp.insns > 0);
        }
    }

    // 2) Fragment shader: sample texture 0, conditional discard, write color 0
    {
        Module m;
        m.stage = Stage::kFragment;
        const uint32_t t0 = m.temp(), t1 = m.temp();
        const uint32_t uv = m.input(Sem::kGeneric, 0);
        const uint32_t col = m.output(Sem::kColor, 0);
        m.sampler(0, TexTarget::k2D, TexRet::kFloat);
        const uint32_t c_half = m.imm_f(0.5f, 0.0f, 0.0f, 0.0f);
        Inst& tex = m.emit(Op::kTex, rdst(t0), isrc(uv));
        tex.unit = 0;
        tex.target = TexTarget::k2D;
        m.emit(Op::kSlt, rdst(t1, 1), rsrc(t0, swz_rep(3)), msrc(c_half, swz_rep(0)));
        m.emit(Op::kKill, Dst{}, rsrc(t1, swz_rep(0)));
        m.emit(Op::kMov, odst(col), rsrc(t0));
        m.emit(Op::kRet);
        const char* val = nullptr;
        CHECK("FS IR valid", validate(m, &val));
        fb::nvf::Sm20Program sp;
        const char* err = nullptr;
        CHECK("FS max_compile SM52", max_compile(m, 52, {}, sp, &err));
        CHECK_EQ("FS SPH type PS", bits(sp.code[0], 0, 5), 2);
        CHECK_EQ("FS SPH kills", bits(sp.code[0], 15, 1), 1);
        CHECK_EQ("FS tex_mask", sp.tex_mask, 1u);
        CHECK_EQ("FS bundle alignment", (sp.code.size() - kSphV3Words) % 8, 0);
    }

    // 3) Compute shader: global ID, storage buffer load/add/store, shared memory + barrier + atomic
    {
        Module m;
        m.stage = Stage::kCompute;
        m.local_size[0] = 64, m.local_size[1] = 1, m.local_size[2] = 1;
        m.shared_bytes = 256;
        const uint32_t t0 = m.temp(), t1 = m.temp(), t2 = m.temp(), t3 = m.temp(), t4 = m.temp(), t5 = m.temp();
        const uint32_t gid = m.input(Sem::kGlobalId, 0, Interp::kFlat, 0x7);
        const uint32_t lid = m.input(Sem::kLocalId, 0, Interp::kFlat, 0x7);
        m.sbuf(0, false);
        m.sbuf(1, true);
        const uint32_t k4_1 = m.imm_u(4, 1, 0, 0);
        m.emit(Op::kIMul, rdst(t0, 1), isrc(gid, swz_rep(0)), msrc(k4_1, swz_rep(0)));
        Inst& ld = m.emit(Op::kLdG, rdst(t1, 1), rsrc(t0, swz_rep(0)));
        ld.unit = 0;
        m.emit(Op::kIMul, rdst(t2, 1), isrc(lid, swz_rep(0)), msrc(k4_1, swz_rep(0)));
        m.emit(Op::kStS, Dst{File::kNone, 1}, rsrc(t2, swz_rep(0)), rsrc(t1, swz_rep(0)));
        m.emit(Op::kBarrier);
        m.emit(Op::kLdS, rdst(t3, 1), rsrc(t2, swz_rep(0)));
        m.emit(Op::kIAdd, rdst(t4, 1), rsrc(t3, swz_rep(0)), msrc(k4_1, swz_rep(1)));
        Inst& st = m.emit(Op::kStG, Dst{File::kNone, 1}, rsrc(t0, swz_rep(0)), rsrc(t4, swz_rep(0)));
        st.unit = 1;
        Inst& at = m.emit(Op::kAtomG, rdst(t5, 1), rsrc(t0, swz_rep(0)), msrc(k4_1, swz_rep(1)), msrc(k4_1, swz_rep(2)));
        at.unit = 1;
        at.atom = AtomOp::kAdd;
        m.emit(Op::kRet);
        const char* val = nullptr;
        const bool ok_ir = validate(m, &val);
        if (!ok_ir && val) fprintf(stderr, "CS IR validate error: %s\n", val);
        CHECK("CS IR valid", ok_ir);
        for (unsigned sm : kSms) {
            fb::nvf::Sm20Program sp;
            const char* err = nullptr;
            const bool ok_c = max_compile(m, sm, {}, sp, &err);
            if (!ok_c && err) fprintf(stderr, "CS max_compile sm%u error: %s\n", sm, err);
            CHECK("CS max_compile", ok_c);
            // Compute shaders have no SPH; total dwords must be a multiple of 8 (32-byte bundles)
            CHECK_EQ("CS bundle alignment", sp.code.size() % 8, 0);
            CHECK_EQ("CS sbuf_mask", sp.sbuf_mask, 0x3u);
            CHECK("CS barriers", sp.barriers);
            CHECK("CS stores", sp.stores);
            CHECK_EQ("CS shared_bytes", sp.shared_bytes, 256u);
        }
    }

    // Reject unsupported SM version
    {
        Module m;
        m.stage = Stage::kCompute;
        m.local_size[0] = 1, m.local_size[1] = 1, m.local_size[2] = 1;
        m.emit(Op::kRet);
        fb::nvf::Sm20Program sp;
        const char* err = nullptr;
        CHECK("reject SM35", !max_compile(m, 35, {}, sp, &err));
    }
}

} // namespace

int main() {
    test_sched_bundles();
    test_direct_builders();
    test_gk104_to_sm50_reencode();
    test_sph_v3();
    test_qmd_v1_v2();
    test_tic2();
    test_ir_to_sass();
    printf("nv-maxwell SM50/SM52/SM60/SM61 test: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
