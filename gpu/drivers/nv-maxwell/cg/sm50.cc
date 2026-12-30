// NVIDIA Maxwell / Pascal (SM50 / SM52 / SM60 / SM61) SASS instruction re-encoder and SPH v3 builder
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Encodings follow Mesa src/gallium/drivers/nouveau/codegen/nv50_ir_emit_gm107.cpp and
// src/nouveau/compiler/nak/sm50.rs. SPH v3 follows cla097sph.h / NAK sph.rs.

#include "drivers/nv-maxwell/cg/sm50.h"

namespace fb::max::cg {

void build_sph_v3(const SphV3Desc& d, uint32_t (&h)[kSphV3Words]) {
    for (uint32_t& w : h) w = 0;
    const bool ps = d.shader_type == 5;
    // SPH v3 word 0 (cla097sph.h):
    //   bits  4:0  SPH_TYPE (1 = VTG, 2 = PS)
    //   bits  9:5  VERSION (3 -> 0x60)
    //   bits 13:10 SHADER_TYPE (1=VS, 2=TCS, 3=TES, 4=GS, 5=PS)
    //   bit  14    MRT_ENABLE
    //   bit  15    KILLS_PIXELS
    //   bit  16    DOES_GLOBAL_STORE
    //   bits 20:17 SASS_VERSION (1 -> 0x20000, matching Mesa nvc0_program.c & NAK sph.rs)
    //   bit  26    DOES_LOAD_OR_STORE
    //   bit  27    DOES_FP64
    //   bits 31:28 STREAM_OUT_MASK
    h[0] = (ps ? 2u : 1u) | (3u << 5) | (uint32_t{d.shader_type & 0xfu} << 10) |
           (d.mrt_enable ? 1u << 14 : 0u) | (d.kills_pixels ? 1u << 15 : 0u) |
           (d.does_global_store ? 1u << 16 : 0u) | (1u << 17) |
           ((d.does_load_or_store || d.local_mem_low || d.local_mem_high) ? 1u << 26 : 0u) |
           (d.does_fp64 ? 1u << 27 : 0u) | (uint32_t{d.stream_out_mask & 0xfu} << 28);
    h[1] = (d.local_mem_low + 15u) & 0x00fffff0u;
    h[2] = ((d.local_mem_high + 15u) & 0x00fffff0u) |
           (d.shader_type == 4 ? uint32_t{d.gs_threads_per_prim} << 24 : 0u);
    h[3] = ((d.local_mem_crs + 15u) & 0x00fffff0u) |
           (d.shader_type == 4 ? uint32_t{d.gs_output_prim & 0xfu} << 24 : 0u);
    if (!ps) {
        if (d.shader_type == 4) {
            h[0] |= d.gs_output_prim == 1 ? 0xf0000000u : 0x10000000u;
            h[4] = d.gs_max_output_verts & 0xfffu;
        } else {
            h[4] = 0xff000u; // STORE_REQ_START/END initial min/max parallel output read address
        }
        for (unsigned i = 0; i < 8; ++i) h[5 + i] = d.vtg_imap[i];
        for (unsigned i = 0; i < 7; ++i) h[13 + i] = d.vtg_omap[i];
    } else {
        h[5] = 0x80000000u; // IMAP_POSITION_W
        for (unsigned a = 0; a < 256; ++a) {
            if (!d.ps_imap[a]) continue;
            if (a >= 0x060 / 4 && a <= 0x07c / 4) {
                h[5] |= 1u << (24 + a - 0x060 / 4);
            } else if (a >= 0x2c0 / 4 && a <= 0x2fc / 4) {
                h[14] |= (1u << (a - 0x280 / 4)) & 0x07ff0000u;
            } else if (a >= 0x040 / 4 && a <= 0x380 / 4) {
                const unsigned b = a * 2 - (a >= 0x300 / 4 ? 32 : 0);
                h[4 + b / 32] |= uint32_t(d.ps_imap[a] & 3u) << (b % 32);
            }
        }
        for (unsigned rt = 0; rt < 8; ++rt)
            if (d.ps_color_rts & (1u << rt)) h[18] |= 0xfu << (4 * rt);
        if (!d.ps_color_rts && !d.ps_writes_depth) h[18] |= 0xfu;
        if (d.ps_writes_depth) h[19] |= 0x2u;
    }
}

namespace {

constexpr Insn ones(unsigned n) { return n >= 64 ? ~Insn{0} : (Insn{1} << n) - 1; }

// Checked bit-level translator from GK104 LIR words to SM50/SM52/SM60/SM61 SASS words:
// any unread GK104 bit, out-of-range value, or overlapping SM50 output field yields kBadInsn.
class Enc {
public:
    explicit constexpr Enc(Insn w) : w_(w) {}

    constexpr uint32_t get(unsigned lo, unsigned n) {
        used_ |= ones(n) << lo;
        return uint32_t(w_ >> lo & ones(n));
    }
    [[nodiscard]] constexpr uint32_t peek(unsigned lo, unsigned n) const { return uint32_t(w_ >> lo & ones(n)); }
    [[nodiscard]] constexpr Insn word() const { return w_; }
    constexpr void consume_all() { used_ = ~Insn{0}; }

    constexpr void put(uint64_t v, unsigned lo, unsigned n) {
        const Insn m = ones(n) << lo;
        if ((v >> n) || (claim_ & m)) bad_ = true;
        claim_ |= m;
        out_ |= (v & ones(n)) << lo;
    }
    // Sets the high 16-bit opcode word (bits 48..63) without colliding with already-claimed bits;
    // low bits of `opc16` that are zero may still be written by modifiers/fields.
    constexpr void op16(uint16_t opc) {
        const Insn v = Insn{opc} << 48;
        if (claim_ & v) bad_ = true;
        claim_ |= v;
        out_ |= v;
    }
    constexpr void move(unsigned from, unsigned n, unsigned to) { put(get(from, n), to, n); }
    // GPR: GK104 6-bit (63 = RZ) -> SM50 8-bit (255 = RZ)
    constexpr void reg(unsigned from, unsigned to) {
        const uint32_t r = get(from, 6);
        put(r == 63 ? 255 : r, to, 8);
    }
    constexpr void need(bool ok) { bad_ |= !ok; }
    [[nodiscard]] constexpr Insn done() const { return bad_ || (w_ & ~used_) ? kBadInsn : out_; }

private:
    Insn w_, used_ = 0, out_ = 0, claim_ = 0;
    bool bad_ = false;
};

inline constexpr uint8_t kDrop = 0xff;

struct Mv {
    uint8_t from = 0, n = 0, to = 0;
};

template <size_t N> constexpr void moves(Enc& e, const Mv (&m)[N]) {
    for (const Mv& x : m)
        if (x.n && x.to == kDrop) e.get(x.from, x.n);
        else if (x.n) e.move(x.from, x.n, x.to);
}

// GK104 c[] source: byte offset 26..41, bank 42..45 -> SM50 word offset 20..33 (14 bits), bank 34..38 (5 bits)
constexpr void cbuf(Enc& e) {
    const uint32_t off = e.get(26, 16), bank = e.get(42, 4);
    e.need(!(off & 3));
    e.put(off >> 2, 20, 14);
    e.put(bank, 34, 5);
}

// SM50 20-bit immediate: bits 20..38 (19 bits) + sign bit at bit 56 (nv50_ir_emit_gm107.cpp emitIMMD)
constexpr void imm20(Enc& e, uint32_t v) {
    e.put(v & 0x7ffffu, 20, 19);
    e.put((v >> 19) & 1u, 56, 1);
}

enum class Imm : uint8_t { kNone, kInt, kShift, kSign, kNot };

// SM50 two- and three-source ALU form:
//   kind 0 (reg):  opc_r, Rb at 20..27
//   kind 1 (cbuf): opc_c, c[] at 20..38
//   kind 2 (c3 cbuf): opc_c3, c[] at 20..38, Rb moved from 49 to 39..46
//   kind 3 (imm):  opc_i, imm19 at 20..38 + sign at 56
struct Alu {
    uint16_t r, c, c3_op, i;
    bool d, a, c3; // dst 14 -> 0, src1 20 -> 8, src3 49 -> 39
    Mv mods[8];
    Mv bmods[2];
    Imm imm;
};

constexpr void alu(Enc& e, const Alu& a) {
    if (a.d) e.reg(14, 0);
    if (a.a) e.reg(20, 8);
    if (a.c3) e.reg(49, 39);
    moves(e, a.mods);
    const uint32_t kind = e.get(46, 2);
    if (kind == 3) {
        uint32_t v = e.get(26, 20);
        const uint32_t m0 = a.bmods[0].n ? e.get(a.bmods[0].from, 1) : 0;
        const uint32_t m1 = a.bmods[1].n ? e.get(a.bmods[1].from, 1) : 0;
        switch (a.imm) {
        case Imm::kNone: e.need(false); break;
        case Imm::kInt: break;
        case Imm::kShift: e.need(v < 64); break;
        case Imm::kSign: v = (m1 ? v & 0x7ffffu : v) ^ (m0 << 19); break;
        case Imm::kNot: v = m0 ? (~v & 0xfffffu) : v; break;
        }
        e.need(a.i != 0);
        e.op16(a.i);
        imm20(e, v);
        return;
    }
    moves(e, a.bmods);
    if (kind == 0) {
        e.op16(a.r);
        e.reg(26, 20);
    } else if (kind == 1) {
        e.op16(a.c);
        cbuf(e);
    } else {
        e.need(kind == 2 && a.c3 && a.c3_op != 0);
        e.op16(a.c3_op);
        cbuf(e);
    }
}

// ALU tables checked against Mesa nv50_ir_emit_gm107.cpp:
// FADD: ftz 5->44, absA 7->46, negA 9->48, sat 49->50; bmods: negB 8->45, absB 6->49
constexpr Alu kFadd{0x5c58, 0x4c58, 0, 0x3858, true, true, false,
                    {{5, 1, 44}, {7, 1, 46}, {9, 1, 48}, {49, 1, 50}}, {{8, 1, 45}, {6, 1, 49}}, Imm::kSign};
// FMUL: sat 5->50, ftz 6->44, dnz 7->45; bmods: neg 57->48
constexpr Alu kFmul{0x5c68, 0x4c68, 0, 0x3868, true, true, false,
                    {{5, 1, 50}, {6, 1, 44}, {7, 1, 45}}, {{57, 1, 48}}, Imm::kSign};
// FFMA: sat 5->50, ftz 6->53, negAB 9->48, negC 8->49
constexpr Alu kFfma{0x5980, 0x4980, 0x5180, 0x3280, true, true, true,
                    {{5, 1, 50}, {6, 1, 53}, {9, 1, 48}, {8, 1, 49}}, {}, Imm::kInt};
// FMNMX: ftz 5->44, absA 7->46, negA 9->48, pred 49->39, max/inv 52->42; bmods: negB 8->45, absB 6->49
constexpr Alu kFmnmx{0x5c60, 0x4c60, 0, 0x3860, true, true, false,
                     {{5, 1, 44}, {7, 1, 46}, {9, 1, 48}, {49, 3, 39}, {52, 1, 42}}, {{8, 1, 45}, {6, 1, 49}},
                     Imm::kSign};
// FSETP: pdst1 14->0, pdst0 17->3, absA 7->7, negA 9->43, predSrc 49->39, predInv 52->42, lop 53->45, cond[2:0] 55->48
//        bmods: negB 8->6, absB 6->44; cond[3] and ftz handled in fsetp()
constexpr Alu kFsetp{0x5bb0, 0x4bb0, 0, 0x36b0, false, true, false,
                     {{14, 3, 0}, {17, 3, 3}, {7, 1, 7}, {9, 1, 43}, {49, 3, 39}, {52, 1, 42}, {53, 2, 45}, {55, 3, 48}},
                     {{8, 1, 6}, {6, 1, 44}}, Imm::kSign};
// ISETP: pdst1 14->0, pdst0 17->3, sgn 5->48, cond3 55->49, predSrc 49->39, predInv 52->42, lop 53->45
constexpr Alu kIsetp{0x5b60, 0x4b60, 0, 0x3660, false, true, false,
                     {{14, 3, 0}, {17, 3, 3}, {5, 1, 48}, {55, 3, 49}, {49, 3, 39}, {52, 1, 42}, {53, 2, 45}}, {},
                     Imm::kInt};
// RRO: op 5->39, neg 8->45, abs 6->49
constexpr Alu kRro{0x5c90, 0x4c90, 0, 0x3890, true, false, false, {{5, 1, 39}}, {{8, 1, 45}, {6, 1, 49}}, Imm::kSign};
// MOV: lanes 5..8 -> 39..42
constexpr Alu kMov{0x5c98, 0x4c98, 0, 0x3898, true, false, false, {{5, 4, 39}}, {}, Imm::kInt};
// IADD: negB 8->48, negA 9->49, cc 48->47, x 6->43
constexpr Alu kIadd{0x5c10, 0x4c10, 0, 0x3810, true, true, false,
                    {{8, 1, 48}, {9, 1, 49}, {48, 1, 47}, {6, 1, 43}}, {}, Imm::kInt};
// IMUL: hi 5->39, dst_sgn 6->40, src_sgn 7->41
constexpr Alu kImul{0x5c38, 0x4c38, 0, 0x3838, true, true, false, {{5, 1, 39}, {6, 1, 40}, {7, 1, 41}}, {}, Imm::kInt};
// SHL: wrap 9->39
constexpr Alu kShl{0x5c48, 0x4c48, 0, 0x3848, true, true, false, {{9, 1, 39}}, {}, Imm::kShift};
// SHR: sgn 5->48, wrap 9->39
constexpr Alu kShr{0x5c28, 0x4c28, 0, 0x3828, true, true, false, {{5, 1, 48}, {9, 1, 39}}, {}, Imm::kShift};
// LOP: op 6..7 -> 41..42, invA 9->39; bmods: invB 8->40; PT at 48..50 added in lop()
constexpr Alu kLop{0x5c40, 0x4c40, 0, 0x3840, true, true, false, {{6, 2, 41}, {9, 1, 39}}, {{8, 1, 40}}, Imm::kNot};
// IMNMX: sgn 5->48, pred 49->39, max/inv 52->42
constexpr Alu kImnmx{0x5c20, 0x4c20, 0, 0x3820, true, true, false, {{5, 1, 48}, {49, 3, 39}, {52, 1, 42}}, {}, Imm::kInt};
// SEL: pred 49->39, inv 52->42
constexpr Alu kSelp{0x5ca0, 0x4ca0, 0, 0x38a0, true, true, false, {{49, 3, 39}, {52, 1, 42}}, {}, Imm::kInt};
// OUT (GS): emit 5->39, cut 6->40
constexpr Alu kGsOut{0xfbe0, 0xebe0, 0, 0xf6e0, true, true, false, {{5, 1, 39}, {6, 1, 40}}, {}, Imm::kInt};
// F2F / F2I / I2F / I2I (nv50_ir_emit_gm107.cpp: dst_sz 8..9, src_sz 10..11, dst_sgn 12, src_sgn 13, rnd 39..40,
//                        rint 42, ftz 44, neg 45, abs 49, sat 50)
constexpr Alu kF2f{0x5ca8, 0x4ca8, 0, 0x38a8, true, false, false,
                   {{5, 1, 50}, {6, 1, 49}, {7, 1, 42}, {8, 1, 45}, {49, 2, 39}, {55, 1, 44}, {20, 2, 8}, {23, 2, 10}},
                   {}, Imm::kInt};
constexpr Alu kF2i{0x5cb0, 0x4cb0, 0, 0x38b0, true, false, false,
                   {{5, 1, kDrop}, {6, 1, 49}, {7, 1, 12}, {8, 1, 45}, {49, 2, 39}, {55, 1, 44}, {20, 2, 8}, {23, 2, 10}},
                   {}, Imm::kInt};
constexpr Alu kI2f{0x5cb8, 0x4cb8, 0, 0x38b8, true, false, false,
                   {{9, 1, 13}, {49, 2, 39}, {20, 2, 8}, {23, 2, 10}}, {}, Imm::kInt};
constexpr Alu kI2i{0x5ce0, 0x4ce0, 0, 0x38e0, true, false, false,
                   {{6, 1, 49}, {7, 1, 12}, {8, 1, 45}, {9, 1, 13}, {20, 2, 8}, {23, 2, 10}}, {}, Imm::kInt};

struct Plain {
    uint16_t opc;
    uint8_t regs[4][2]; // {GK104, SM50}
    Mv mv[6];
};

constexpr void plain(Enc& e, const Plain& p) {
    e.op16(p.opc);
    for (const auto& r : p.regs)
        if (r[0]) e.reg(r[0], r[1]);
    moves(e, p.mv);
}

constexpr Plain kMufu{0x5080, {{14, 0}, {20, 8}}, {{26, 3, 20}, {5, 1, 50}}};
constexpr Plain kS2r{0xf0c8, {{14, 0}}, {{26, 8, 20}}};
constexpr Plain kMembar{0xef98, {}, {{5, 2, 8}}};
constexpr Plain kLdc{0xef90, {{14, 0}, {20, 8}}, {{5, 3, 48}, {26, 16, 20}, {42, 4, 36}}};
constexpr Plain kLdl{0xef40, {{14, 0}, {20, 8}}, {{5, 3, 48}, {26, 24, 20}}};
constexpr Plain kLds{0xef48, {{14, 0}, {20, 8}}, {{5, 3, 48}, {26, 24, 20}, {56, 1, kDrop}}};
constexpr Plain kStl{0xef50, {{14, 0}, {20, 8}}, {{5, 3, 48}, {26, 24, 20}}};
constexpr Plain kSts{0xef58, {{14, 0}, {20, 8}}, {{5, 3, 48}, {26, 24, 20}, {56, 1, kDrop}}};
constexpr Plain kAld{0xefd8, {{14, 0}, {20, 8}, {26, 39}}, {{5, 2, 47}, {32, 10, 20}, {57, 1, kDrop}}};
constexpr Plain kAst{0xeff0, {{26, 0}, {20, 8}, {49, 39}}, {{5, 2, 47}, {32, 10, 20}, {57, 1, kDrop}}};
// Long immediate forms: imm32 26 -> 20
constexpr Plain kIadd32{0x1c00, {{14, 0}, {20, 8}}, {{26, 32, 20}, {9, 1, 56}}};
constexpr Plain kImul32{0x1f00, {{14, 0}, {20, 8}}, {{26, 32, 20}, {6, 1, 54}, {7, 1, 55}, {5, 1, 53}}};
constexpr Plain kMov32{0x0100, {{14, 0}}, {{26, 32, 20}, {5, 4, 12}}};
constexpr Plain kFadd32{0x0800, {{14, 0}, {20, 8}}, {{26, 32, 20}, {5, 1, 55}, {7, 1, 54}, {9, 1, 56}}};
constexpr Plain kFmul32{0x1e00, {{14, 0}, {20, 8}}, {{26, 32, 20}, {6, 1, 53}, {7, 1, 54}, {5, 1, 55}}};
constexpr Plain kLop32{0x0400, {{14, 0}, {20, 8}}, {{26, 32, 20}, {6, 2, 53}, {9, 1, 55}}};

constexpr Plain flow(uint16_t opc, bool cc, bool target) {
    return {opc, {}, {cc ? Mv{5, 5, 0} : Mv{5, 5, kDrop}, target ? Mv{26, 24, 20} : Mv{}}};
}

constexpr void lop(Enc& e) {
    alu(e, kLop);
    e.put(7, 48, 3); // PT predicate output
}

constexpr void fsetp(Enc& e, unsigned opc) {
    alu(e, kFsetp);
    e.put(opc & 1u, 51, 1);        // cond4 bit 3
    e.put((opc >> 1) & 1u, 47, 1); // ftz
}

constexpr void iadd(Enc& e) {
    e.need(!(e.peek(8, 1) && e.peek(9, 1)));
    alu(e, kIadd);
}

// IPA (emitIPA): dst 0..7, idx 8..15 (if != RZ set bit 38 .idx), w 20..27, addr 28..37, off_reg 39..46,
//                pred 47..49 (7=PT), sat 51, sample 52..53, mode 54..55
constexpr void ipa(Enc& e) {
    e.op16(0xe000);
    e.reg(14, 0);
    const uint32_t idx = e.get(20, 6);
    e.put(idx == 63 ? 255 : idx, 8, 8);
    if (idx != 63) e.put(1, 38, 1);
    e.reg(26, 20);
    e.reg(49, 39);
    e.move(32, 10, 28); // a[] address
    e.move(6, 2, 54);   // interp mode
    e.move(8, 2, 52);   // sample mode
    e.move(5, 1, 51);   // sat
    e.put(7, 47, 3);    // PT
}

// NOP / SYNC (join bit 4 in GK104 NOP -> dedicated SYNC 0xf0f8 on SM50)
constexpr void nop_or_sync(Enc& e) {
    const uint32_t join = e.get(4, 1);
    if (join) {
        e.op16(0xf0f8);
        e.move(5, 5, 0);
    } else {
        e.op16(0x50b0);
        e.get(5, 5); // SM50 NOP has no cc field
    }
}

// QUADOP -> FSWZADD (0x50f8): swz 28..35, ndv 38
constexpr void quadop(Enc& e) {
    e.op16(0x50f8);
    e.reg(14, 0);
    e.reg(20, 8);
    e.reg(26, 20);
    e.move(32, 8, 28);
    e.get(6, 3); // lane mode
    const uint32_t dall = e.get(9, 1);
    e.put(dall ? 0u : 1u, 38, 1); // .ndv
}

// LDG / STG: use native LDG (0xeed0) / STG (0xeed8) when offset fits 24-bit signed, else generic LD (0x8000) / ST (0xa000)
constexpr void ldg_stg(Enc& e, bool is_store, unsigned opc) {
    const uint32_t mtype = e.get(5, 3);
    const uint32_t off32 = e.get(26, 32);
    const bool e64 = (opc & 1u) != 0;
    const bool fits24 = (off32 & 0xff800000u) == 0 || (off32 & 0xff800000u) == 0xff800000u;
    if (fits24) {
        e.op16(is_store ? 0xeed8 : 0xeed0);
        e.reg(14, 0);
        e.reg(20, 8);
        e.put(off32 & 0xffffffu, 20, 24);
        e.put(e64 ? 1u : 0u, 45, 1);
        e.put(mtype, 48, 3);
    } else {
        e.op16(is_store ? 0xa000 : 0x8000);
        e.reg(14, 0);
        e.reg(20, 8);
        e.put(off32, 20, 32);
        e.put(e64 ? 1u : 0u, 52, 1);
        e.put(mtype, 53, 3);
        e.put(7, 58, 3);
    }
}

// Shared lock/unlock from GK104 LIR (mapped to LDS/STS lock/unlock form with predicate in 45..47)
constexpr void ld_lock_st_unlock(Enc& e, bool is_store, unsigned opc) {
    e.op16(is_store ? 0xef58 : 0xef48);
    e.reg(14, 0);
    e.reg(20, 8);
    e.move(5, 3, 48);
    e.move(26, 24, 20);
    const uint32_t pd = e.get(8, 2) | ((opc & 1u) << 2);
    e.put(1, 44, 1);
    e.put(pd, 45, 3);
}

// ATOMG (nv50_ir_emit_gm107.cpp emitATOM: 0xed00 / CAS 0xee00)
constexpr void atom(Enc& e, unsigned opc) {
    const uint32_t sub = e.get(5, 4), sgn = e.get(9, 1), data = e.peek(14, 6), nw = e.get(49, 6);
    e.reg(43, 0); // dst
    e.reg(20, 8); // addr
    e.reg(14, 20); // data
    e.put(e.get(26, 17) | (e.get(55, 3) << 17), 28, 20); // off20
    e.put(opc & 1u, 48, 1); // e64
    e.need(sgn == ((opc >> 1) & 1u) && (!sgn || sub <= 2));
    if (sub == 9) {
        e.op16(0xee00);
        e.need(!sgn && data < 62 && nw == data + 1);
        e.put(15, 52, 4);
    } else {
        e.op16(0xed00);
        e.need(sub <= 8 && nw == 63);
        e.put(sgn, 49, 3);
        e.put(sub, 52, 4);
    }
}

// BAR.SYNC 0 for all threads (nv50_ir_emit_gm107.cpp emitBAR: bits 32..38 subop=0, bits 39..41 PT=7 -> byte 32..39 = 0x80)
constexpr void bar(Enc& e) {
    constexpr Insn kPred = Insn{0xf} << 10;
    e.need((e.word() & ~kPred) == (nvf::bar_sync() & ~kPred));
    e.consume_all();
    e.op16(0xf0a8);
    e.put(0, 32, 7); // SYNC low 7 bits (bit 39 comes from PT=7)
    e.put(7, 39, 3); // PT
    e.put(1, 43, 1); // barrier id immediate (0)
    e.put(1, 44, 1); // thread count immediate (0)
}

// PFETCH -> ISBERD (0xefd0)
constexpr void pfetch(Enc& e) {
    e.op16(0xefd0);
    e.reg(14, 0);
    e.reg(20, 8);
    const uint32_t v = e.get(26, 16);
    e.need(v < 0x80 || v >= 0xff80);
    e.put(v & 0xffu, 20, 8);
}

// Texture ops (nv50_ir_emit_gm107.cpp emitTEX / emitTLD / emitTLD4 / emitTXD / emitTMML / emitTXQ)
struct Tex {
    uint16_t opc;
    uint8_t dall, shadow, offs, ms, lod, lod_n, gcomp;
    uint8_t dims;
};
constexpr Tex kTex{0xc038, 35, 50, 54, 0, 55, 2, 0, 7};
constexpr Tex kTld{0xdc38, 0, 0, 35, 50, 55, 1, 0, 7};
constexpr Tex kTld4{0xc838, 0, 50, 54, 0, 0, 0, 56, 7};
constexpr Tex kTmml{0xdf58, 35, 0, 0, 0, 0, 0, 0, 7};
constexpr Tex kTxd{0xde38, 0, 0, 35, 0, 0, 0, 0, 3};

constexpr void opt(Enc& e, unsigned from, unsigned n, unsigned to) {
    const uint32_t v = e.get(from, n);
    if (to) e.put(v, to, n);
    else e.need(!v);
}

// GK104 TexHwDim (bits 51..53): 0=1D, 1=1D_ARRAY, 2=2D, 3=2D_ARRAY, 4=3D, 6=CUBE, 7=CUBE_ARRAY
// SM50 dim (bits 29..30) + array (bit 28):
//   1D=(0,0), 1D_ARRAY=(0,1), 2D=(1,0), 2D_ARRAY=(1,1), 3D=(2,0), CUBE=(3,0), CUBE_ARRAY=(3,1)
constexpr void tex_dim(Enc& e, uint32_t gk_dim) {
    e.put(gk_dim & 1u, 28, 1);        // array
    e.put((gk_dim >> 1) & 3u, 29, 2); // dim
}

constexpr void tex_common(Enc& e) {
    e.reg(14, 0);
    e.reg(20, 8);
    const uint32_t tm = e.get(7, 2);  // .t / .p (nodep = tm & 2)
    e.put((tm >> 1) & 1u, 49, 1);     // liveOnly / nodep
    e.move(46, 4, 31);                // write mask
    const uint32_t h = e.get(32, 8);  // c[0] word offset
    e.put(h, 36, 13);
    e.need(!e.get(40, 5));
}

constexpr void tex(Enc& e, const Tex& t) {
    e.op16(t.opc);
    tex_common(e);
    e.reg(26, 20);
    const uint32_t dim = e.get(51, 3);
    e.need(dim <= t.dims);
    tex_dim(e, dim);
    opt(e, 45, 1, t.dall);
    opt(e, 56, 1, t.shadow);
    opt(e, 54, 1, t.offs);
    opt(e, 55, 1, t.ms);
    const uint32_t lod = e.get(57, 2);
    if (t.lod) {
        if (t.lod_n == 2) {
            // GK104 lod: 0=none, 1=lz, 2=lb, 3=ll -> SM50 lodm: 0=none, 1=lz, 2=lb, 3=ll
            e.put(lod, t.lod, 2);
        } else {
            e.need(lod <= 1);
            e.put(lod, t.lod, 1);
        }
    } else {
        e.need(!lod);
    }
    opt(e, 5, 2, t.gcomp);
}

constexpr void txq(Enc& e) {
    e.op16(0xdf48);
    tex_common(e);
    e.need(e.get(26, 6) == 63);
    e.put(1, 22, 6); // TXQ_DIMS
}

constexpr void depbar(Enc& e) {
    e.op16(0xf0f0);
    e.get(5, 5);
    const uint32_t n = e.get(26, 6);
    e.put(n, 0, 6);
    e.put(n, 20, 6);
    e.put(5, 26, 3); // barrier 5
    e.put(1, 29, 1); // LE
}

constexpr unsigned key(unsigned unit, unsigned opc) { return unit << 6 | opc; }

constexpr void dispatch(Enc& e, unsigned unit, unsigned opc) {
    switch (key(unit, opc)) {
    case key(0, 0x02): return alu(e, kFmnmx);
    case key(0, 0x08): case key(0, 0x09): case key(0, 0x0a): case key(0, 0x0b): return fsetp(e, opc);
    case key(0, 0x0c): return alu(e, kFfma);
    case key(0, 0x12): return quadop(e);
    case key(0, 0x14): return alu(e, kFadd);
    case key(0, 0x16): return alu(e, kFmul);
    case key(0, 0x18): return alu(e, kRro);
    case key(0, 0x30): return ipa(e);
    case key(0, 0x32): return plain(e, kMufu);
    case key(2, 0x02): return plain(e, kIadd32);
    case key(2, 0x04): return plain(e, kImul32);
    case key(2, 0x06): return plain(e, kMov32);
    case key(2, 0x0a): return plain(e, kFadd32);
    case key(2, 0x0c): return plain(e, kFmul32);
    case key(2, 0x0e): return plain(e, kLop32);
    case key(3, 0x02): return alu(e, kImnmx);
    case key(3, 0x06): return alu(e, kIsetp);
    case key(3, 0x12): return iadd(e);
    case key(3, 0x14): return alu(e, kImul);
    case key(3, 0x16): return alu(e, kShr);
    case key(3, 0x18): return alu(e, kShl);
    case key(3, 0x1a): return lop(e);
    case key(4, 0x04): return alu(e, kF2f);
    case key(4, 0x05): return alu(e, kF2i);
    case key(4, 0x06): return alu(e, kI2f);
    case key(4, 0x07): return alu(e, kI2i);
    case key(4, 0x08): return alu(e, kSelp);
    case key(4, 0x0a): return alu(e, kMov);
    case key(4, 0x0b): return plain(e, kS2r);
    case key(4, 0x10): return nop_or_sync(e);
    case key(4, 0x14): return bar(e);
    case key(5, 0x14): case key(5, 0x15): case key(5, 0x16): case key(5, 0x17): return atom(e, opc);
    case key(5, 0x20): case key(5, 0x21): return ldg_stg(e, false, opc);
    case key(5, 0x24): case key(5, 0x25): return ldg_stg(e, true, opc);
    case key(5, 0x2a): case key(5, 0x2b): return ld_lock_st_unlock(e, false, opc);
    case key(5, 0x2e): case key(5, 0x2f): return ld_lock_st_unlock(e, true, opc);
    case key(5, 0x30): return plain(e, e.peek(56, 1) ? kLds : kLdl);
    case key(5, 0x32): return plain(e, e.peek(56, 1) ? kSts : kStl);
    case key(5, 0x38): return plain(e, kMembar);
    case key(6, 0x00): return pfetch(e);
    case key(6, 0x01): return plain(e, kAld);
    case key(6, 0x02): return plain(e, kAst);
    case key(6, 0x05): return plain(e, kLdc);
    case key(6, 0x07): return alu(e, kGsOut);
    case key(6, 0x20): case key(6, 0x21): return tex(e, kTex);
    case key(6, 0x24): case key(6, 0x25): return tex(e, kTld);
    case key(6, 0x28): case key(6, 0x29): return tex(e, kTld4);
    case key(6, 0x2c): case key(6, 0x2d): return tex(e, kTmml);
    case key(6, 0x30): return txq(e);
    case key(6, 0x38): case key(6, 0x39): return tex(e, kTxd);
    case key(6, 0x3c): return depbar(e);
    case key(7, 0x10): return plain(e, flow(0xe240, true, true));   // BRA
    case key(7, 0x18): return plain(e, flow(0xe290, false, true));  // SSY
    case key(7, 0x1a): return plain(e, flow(0xe2a0, false, true));  // PBK
    case key(7, 0x1c): return plain(e, flow(0xe2b0, false, true));  // PCNT
    case key(7, 0x20): return plain(e, flow(0xe300, true, false));  // EXIT
    case key(7, 0x26): return plain(e, flow(0xe330, true, false));  // KILL
    case key(7, 0x2a): return plain(e, flow(0xe340, true, false));  // BRK
    case key(7, 0x2c): return plain(e, flow(0xe350, true, false));  // CONT
    case key(7, 0x30): return plain(e, flow(0xe370, false, false)); // SAM (QUADON)
    case key(7, 0x32): return plain(e, flow(0xe380, false, false)); // RAM (QUADPOP)
    default: return e.need(false);
    }
}

} // namespace

Insn sm50_encode(Insn w) {
    if (w == kBadInsn) return kBadInsn;
    Enc e(w);
    const unsigned unit = e.get(0, 3), opc = e.get(58, 6);
    // Unpredicated flow setup instructions (SSY/PBK/PCNT/SAM/RAM) leave bits 16..19 clear in Mesa GM107.
    const bool unpred_flow = unit == 7 && (opc == 0x18 || opc == 0x1a || opc == 0x1c || opc == 0x30 || opc == 0x32);
    if (unpred_flow) e.get(10, 4);
    else e.move(10, 4, 16); // guard predicate 16..18 and not 19
    dispatch(e, unit, opc);
    return e.done();
}

} // namespace fb::max::cg
