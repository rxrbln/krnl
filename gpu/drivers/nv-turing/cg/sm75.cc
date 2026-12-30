// NVIDIA Turing / Ampere / Ada (SM75 / SM80 / SM86 / SM89) 128-bit SASS re-encoder & SPH v3/v4 builders
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Encodings follow Mesa src/nouveau/compiler/nak/sm70_encode.rs and sph.rs.

#include "drivers/nv-turing/cg/sm75.h"

namespace fb::tur::cg {

namespace {

void fill_sph_common(const SphDesc& d, uint32_t version, uint32_t* h) {
    const bool ps = d.shader_type == 5;
    // SPH word 0 (cla097sph.h / clc797sph.h):
    //   bits  4:0  SPH_TYPE (1 = VTG, 2 = PS)
    //   bits  9:5  VERSION (3 = v3, 4 = v4)
    //   bits 13:10 SHADER_TYPE (1=VS, 2=TCS, 3=TES, 4=GS, 5=PS)
    //   bit  14    MRT_ENABLE
    //   bit  15    KILLS_PIXELS
    //   bit  16    DOES_GLOBAL_STORE
    //   bits 20:17 SASS_VERSION (1 -> 0x20000)
    //   bit  25    ISBE_SPACE_SHARING_ENABLE (VS)
    //   bit  26    DOES_LOAD_OR_STORE
    //   bit  27    DOES_FP64
    //   bits 31:28 STREAM_OUT_MASK
    h[0] = (ps ? 2u : 1u) | ((version & 0x1fu) << 5) | (uint32_t{d.shader_type & 0xfu} << 10) |
           (d.mrt_enable ? 1u << 14 : 0u) | (d.kills_pixels ? 1u << 15 : 0u) |
           (d.does_global_store ? 1u << 16 : 0u) | (1u << 17) |
           (!ps && d.shader_type == 1 && d.isbe_space_sharing ? 1u << 25 : 0u) |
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
            h[4] = 0xff000u; // STORE_REQ_START/END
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
        if (version >= 4) {
            if (d.reads_interlock_ticket) h[19] |= 1u << 2; // MW(610:610)
            if (d.uses_inner_coverage) h[19] |= 1u << 3;    // MW(611:611)
        }
    }
}

constexpr uint64_t ones(unsigned n) { return n >= 64 ? ~uint64_t{0} : (uint64_t{1} << n) - 1; }

// Checked bit-level translator from GK104 LIR words to 128-bit SM75/SM80/SM86/SM89 SASS instructions.
class Enc {
public:
    constexpr Enc(Insn w, unsigned sm) : w_(w), sm_(sm) {}

    [[nodiscard]] constexpr unsigned sm() const { return sm_; }
    constexpr uint32_t get(unsigned lo, unsigned n) {
        used_ |= ones(n) << lo;
        return uint32_t((w_ >> lo) & ones(n));
    }
    [[nodiscard]] constexpr uint32_t peek(unsigned lo, unsigned n) const { return uint32_t((w_ >> lo) & ones(n)); }
    [[nodiscard]] constexpr Insn word() const { return w_; }
    constexpr void consume_all() { used_ = ~Insn{0}; }

    constexpr void put(uint64_t v, unsigned lo, unsigned n) {
        if (n < 64 && (v >> n)) {
            bad_ = true;
            return;
        }
        const uint64_t m = ones(n);
        if (lo + n <= 64) {
            const uint64_t bm = m << lo;
            if (claim_.lo & bm) bad_ = true;
            claim_.lo |= bm;
            out_.lo |= (v & m) << lo;
        } else if (lo >= 64) {
            const uint64_t bm = m << (lo - 64);
            if (claim_.hi & bm) bad_ = true;
            claim_.hi |= bm;
            out_.hi |= (v & m) << (lo - 64);
        } else {
            const unsigned lo_n = 64 - lo;
            const uint64_t lo_m = ones(lo_n) << lo;
            const uint64_t hi_m = ones(n - lo_n);
            if ((claim_.lo & lo_m) || (claim_.hi & hi_m)) bad_ = true;
            claim_.lo |= lo_m;
            claim_.hi |= hi_m;
            out_.lo |= (v & ones(lo_n)) << lo;
            out_.hi |= (v >> lo_n) & hi_m;
        }
    }
    constexpr void op12(uint16_t opc) { put(opc, 0, 12); }
    constexpr void alu_op(uint16_t base9, uint8_t form3) {
        put(base9, 0, 9);
        put(form3, 9, 3);
    }
    constexpr void move(unsigned from, unsigned n, unsigned to) { put(get(from, n), to, n); }
    // GPR: GK104 6-bit (63 = RZ) -> SM75 8-bit (255 = RZ)
    constexpr void reg(unsigned from, unsigned to) {
        const uint32_t r = get(from, 6);
        put(r == 63 ? 255u : r, to, 8);
    }
    constexpr void need(bool ok) { bad_ |= !ok; }
    constexpr void mem_order(MemOrder ord) {
        if (sm_ < 80) {
            uint32_t scope = 0, order = 1;
            switch (ord) {
            case MemOrder::kConstant:  scope = 3; order = 0; break;
            case MemOrder::kWeak:      scope = 0; order = 1; break;
            case MemOrder::kStrongCta: scope = 0; order = 2; break;
            case MemOrder::kStrongGpu: scope = 2; order = 2; break;
            case MemOrder::kStrongSys: scope = 3; order = 2; break;
            }
            put(scope, 77, 2);
            put(order, 79, 2);
        } else {
            uint32_t v = 0;
            switch (ord) {
            case MemOrder::kWeak:      v = 0x0; break;
            case MemOrder::kConstant:  v = 0x4; break;
            case MemOrder::kStrongCta: v = 0x5; break;
            case MemOrder::kStrongGpu: v = 0x7; break;
            case MemOrder::kStrongSys: v = 0xa; break;
            }
            put(v, 77, 4);
        }
    }
    [[nodiscard]] constexpr Insn128 done() const { return bad_ || (w_ & ~used_) ? kBadInsn128 : out_; }

private:
    Insn w_, used_ = 0;
    Insn128 out_{}, claim_{};
    unsigned sm_ = 75;
    bool bad_ = false;
};

// Sign-extend an N-bit value to 32-bit
constexpr uint32_t sext(uint32_t v, unsigned bits) {
    const uint32_t m = 1u << (bits - 1);
    return (v ^ m) - m;
}

// Expand GK104 20-bit float immediate (top 20 bits of IEEE-754 f32) to full 32-bit float
constexpr uint32_t fimm20_to_f32(uint32_t v20) { return v20 << 12; }

// GK104 c[] source: byte offset 26..41 (16-bit), bank 42..45 (4-bit)
// SM75 ALU cbuf in [58:32]: byte offset in [53:38] (16-bit), bank in [58:54] (5-bit)
constexpr void alu_cbuf(Enc& e) {
    const uint32_t off = e.get(26, 16), bank = e.get(42, 4);
    e.need(!(off & 3));
    e.put(off, 38, 16);
    e.put(bank, 54, 5);
}

// Standard 2-src/3-src SM75 ALU operand decoding from GK104 LIR
enum class ImmKind : uint8_t { kNone, kSInt20, kUInt20, kFloat20, kShift };

constexpr void alu_src_tail(Enc& e, uint16_t base9, bool has_c3, ImmKind ik, bool b_neg = false, bool b_abs = false) {
    const uint32_t kind = e.get(46, 2);
    if (kind == 0) {
        // Reg form (form 1)
        e.alu_op(base9, 1);
        e.reg(26, 32);
        if (has_c3) e.reg(49, 64);
        if (b_abs) e.put(1, 62, 1);
        if (b_neg) e.put(1, 63, 1);
    } else if (kind == 1) {
        // CBuf src1 (form 5)
        e.alu_op(base9, 5);
        alu_cbuf(e);
        if (has_c3) e.reg(49, 64);
        if (b_abs) e.put(1, 62, 1);
        if (b_neg) e.put(1, 63, 1);
    } else if (kind == 2) {
        // CBuf src2 (form 3): GK104 has c[] in 26..45, Rb in 49..54 -> SM75 puts c[] in [58:32] and Rb in [71:64]
        e.need(has_c3);
        e.alu_op(base9, 3);
        alu_cbuf(e);
        e.reg(49, 64);
        if (b_abs) e.put(1, 62, 1);
        if (b_neg) e.put(1, 63, 1);
    } else {
        // Imm (form 4): full 32-bit immediate in [63:32]
        uint32_t v = e.get(26, 20);
        uint32_t imm32 = 0;
        switch (ik) {
        case ImmKind::kNone: e.need(false); break;
        case ImmKind::kSInt20:
            imm32 = sext(v, 20);
            if (b_neg) imm32 = 0u - imm32;
            break;
        case ImmKind::kUInt20:
            imm32 = v;
            if (b_neg) imm32 = ~imm32;
            break;
        case ImmKind::kFloat20:
            imm32 = fimm20_to_f32(v);
            if (b_abs) imm32 &= 0x7fffffffu;
            if (b_neg) imm32 ^= 0x80000000u;
            break;
        case ImmKind::kShift:
            e.need(v < 64);
            imm32 = v;
            break;
        }
        e.alu_op(base9, 4);
        e.put(imm32, 32, 32);
        if (has_c3) e.reg(49, 64);
    }
}

// FADD (base 0x021): SM75 puts src1 in [39:32] for reg, or src1=RZ & src2=imm/cbuf (form 2/3) — wait:
// NAK OpFAdd uses form 1 (reg in src1) or form 2/3 (imm/cbuf in src2 with src1=RZ in [71:64])!
constexpr void enc_fadd(Enc& e) {
    e.reg(14, 16); // dst
    e.reg(20, 24); // src0
    const uint32_t ftz = e.get(5, 1), abs_b = e.get(6, 1), abs_a = e.get(7, 1);
    const uint32_t neg_b = e.get(8, 1), neg_a = e.get(9, 1), sat = e.get(49, 1);
    if (neg_a) e.put(1, 72, 1);
    if (abs_a) e.put(1, 73, 1);
    if (sat) e.put(1, 77, 1);
    if (ftz) e.put(1, 80, 1);
    const uint32_t kind = e.get(46, 2);
    if (kind == 0) {
        e.alu_op(0x021, 1);
        e.reg(26, 32);
        if (abs_b) e.put(1, 62, 1);
        if (neg_b) e.put(1, 63, 1);
    } else if (kind == 1) {
        e.alu_op(0x021, 3); // form 3: src2 = cbuf, src1 = RZ
        alu_cbuf(e);
        e.put(kRz, 64, 8);
        if (abs_b) e.put(1, 62, 1);
        if (neg_b) e.put(1, 63, 1);
    } else if (kind == 3) {
        uint32_t imm = fimm20_to_f32(e.get(26, 20));
        if (abs_b) imm &= 0x7fffffffu;
        if (neg_b) imm ^= 0x80000000u;
        e.alu_op(0x021, 2); // form 2: src2 = imm32, src1 = RZ
        e.put(imm, 32, 32);
        e.put(kRz, 64, 8);
    } else {
        e.need(false);
    }
}

constexpr void enc_fadd32(Enc& e) {
    e.alu_op(0x021, 2);
    e.reg(14, 16);
    e.reg(20, 24);
    const uint32_t ftz = e.get(5, 1), abs_a = e.get(7, 1), neg_a = e.get(9, 1);
    e.put(e.get(26, 32), 32, 32);
    e.put(kRz, 64, 8);
    if (neg_a) e.put(1, 72, 1);
    if (abs_a) e.put(1, 73, 1);
    if (ftz) e.put(1, 80, 1);
}

// FMUL (base 0x020): src2 = RZ, PDIV = 4 in [86:84]
constexpr void enc_fmul(Enc& e) {
    e.reg(14, 16);
    e.reg(20, 24);
    const uint32_t sat = e.get(5, 1), ftz = e.get(6, 1), dnz = e.get(7, 1), neg = e.get(57, 1);
    if (dnz) e.put(1, 76, 1);
    if (sat) e.put(1, 77, 1);
    if (ftz) e.put(1, 80, 1);
    e.put(4, 84, 3);
    e.put(kRz, 64, 8);
    alu_src_tail(e, 0x020, false, ImmKind::kFloat20, neg != 0, false);
}

constexpr void enc_fmul32(Enc& e) {
    e.alu_op(0x020, 4);
    e.reg(14, 16);
    e.reg(20, 24);
    const uint32_t sat = e.get(5, 1), ftz = e.get(6, 1), dnz = e.get(7, 1);
    e.put(e.get(26, 32), 32, 32);
    e.put(kRz, 64, 8);
    if (dnz) e.put(1, 76, 1);
    if (sat) e.put(1, 77, 1);
    if (ftz) e.put(1, 80, 1);
    e.put(4, 84, 3);
}

// FFMA (base 0x023): dst = a * b + c
constexpr void enc_ffma(Enc& e) {
    e.reg(14, 16);
    e.reg(20, 24);
    const uint32_t sat = e.get(5, 1), ftz = e.get(6, 1), neg_c = e.get(8, 1), neg_ab = e.get(9, 1);
    if (neg_ab) e.put(1, 72, 1);
    if (neg_c) e.put(1, 75, 1);
    if (sat) e.put(1, 77, 1);
    if (ftz) e.put(1, 80, 1);
    alu_src_tail(e, 0x023, true, ImmKind::kFloat20);
}

// FMNMX (base 0x009): pred [89:87], inv 90, ftz 80
constexpr void enc_fmnmx(Enc& e) {
    e.reg(14, 16);
    e.reg(20, 24);
    const uint32_t ftz = e.get(5, 1), abs_b = e.get(6, 1), abs_a = e.get(7, 1);
    const uint32_t neg_b = e.get(8, 1), neg_a = e.get(9, 1);
    if (neg_a) e.put(1, 72, 1);
    if (abs_a) e.put(1, 73, 1);
    if (ftz) e.put(1, 80, 1);
    e.move(49, 3, 87);
    e.move(52, 1, 90);
    alu_src_tail(e, 0x009, false, ImmKind::kFloat20, neg_b != 0, abs_b != 0);
}

// FSETP (base 0x00b): pdst0 [83:81], pdst1 [86:84], accum [89:87]/90, lop [75:74], cond4 [79:76], ftz 80
constexpr void enc_fsetp(Enc& e, unsigned opc) {
    e.reg(20, 24);
    const uint32_t abs_b = e.get(6, 1), abs_a = e.get(7, 1), neg_b = e.get(8, 1), neg_a = e.get(9, 1);
    e.move(14, 3, 84); // pdst1
    e.move(17, 3, 81); // pdst0
    e.move(49, 3, 87); // predSrc
    e.move(52, 1, 90); // predInv
    e.move(53, 2, 74); // lop
    const uint32_t cond4 = e.get(55, 3) | ((opc & 1u) << 3);
    e.put(cond4, 76, 4);
    e.put((opc >> 1) & 1u, 80, 1); // ftz
    if (neg_a) e.put(1, 72, 1);
    if (abs_a) e.put(1, 73, 1);
    alu_src_tail(e, 0x00b, false, ImmKind::kFloat20, neg_b != 0, abs_b != 0);
}

// ISETP (base 0x00c): pdst0 [83:81], pdst1 [86:84], accum [89:87]/90, sgn 73, lop [75:74], cond3 [78:76]
constexpr void enc_isetp(Enc& e) {
    e.reg(20, 24);
    e.move(5, 1, 73);  // signed
    e.move(14, 3, 84); // pdst1
    e.move(17, 3, 81); // pdst0
    e.move(49, 3, 87); // predSrc
    e.move(52, 1, 90); // predInv
    e.move(53, 2, 74); // lop
    e.move(55, 3, 76); // cond3
    e.put(kPt, 68, 3); // low_cmp = PT
    alu_src_tail(e, 0x00c, false, ImmKind::kSInt20);
}

// MOV (base 0x002)
constexpr void enc_mov(Enc& e) {
    e.reg(14, 16);
    e.move(5, 4, 72); // quad_lanes
    alu_src_tail(e, 0x002, false, ImmKind::kUInt20);
}

constexpr void enc_mov32(Enc& e) {
    e.alu_op(0x002, 4);
    e.reg(14, 16);
    e.move(5, 4, 72);
    e.put(e.get(26, 32), 32, 32);
}

// IADD -> SM75 IADD3 (base 0x010) with src2 = RZ
constexpr void enc_iadd(Enc& e) {
    e.reg(14, 16);
    e.reg(20, 24);
    const uint32_t x = e.get(6, 1), neg_b = e.get(8, 1), neg_a = e.get(9, 1), cc = e.get(48, 1);
    e.need(!(neg_a && neg_b));
    e.put(kRz, 64, 8);
    if (neg_a) e.put(1, 72, 1);
    e.put(kPt, 77, 3);
    e.put(1, 80, 1); // !PT = false carry-in 1
    e.put(cc ? 6u : kPt, 81, 3); // carry-out in P6 if cc requested, else PT
    e.put(kPt, 84, 3);
    e.put(x ? 6u : kPt, 87, 3);
    e.put(x ? 0u : 1u, 90, 1);
    alu_src_tail(e, 0x010, false, ImmKind::kSInt20, neg_b != 0, false);
}

constexpr void enc_iadd32(Enc& e) {
    e.alu_op(0x010, 4);
    e.reg(14, 16);
    e.reg(20, 24);
    const uint32_t neg_a = e.get(9, 1);
    e.put(e.get(26, 32), 32, 32);
    e.put(kRz, 64, 8);
    if (neg_a) e.put(1, 72, 1);
    e.put(kPt, 77, 3);
    e.put(1, 80, 1);
    e.put(kPt, 81, 3);
    e.put(kPt, 84, 3);
    e.put(kPt, 87, 3);
    e.put(1, 90, 1);
}

// IMUL -> SM75 IMAD (0x024) / IMAD.HI (0x027) with src2 = RZ
constexpr void enc_imul(Enc& e) {
    e.reg(14, 16);
    e.reg(20, 24);
    const uint32_t hi = e.get(5, 1), dst_sgn = e.get(6, 1), src_sgn = e.get(7, 1);
    e.put(kRz, 64, 8);
    e.put(dst_sgn | src_sgn, 73, 1);
    e.put(kPt, 81, 3);
    alu_src_tail(e, hi ? 0x027 : 0x024, false, ImmKind::kSInt20);
}

constexpr void enc_imul32(Enc& e) {
    const uint32_t hi = e.get(5, 1), dst_sgn = e.get(6, 1), src_sgn = e.get(7, 1);
    e.alu_op(hi ? 0x027 : 0x024, 4);
    e.reg(14, 16);
    e.reg(20, 24);
    e.put(e.get(26, 32), 32, 32);
    e.put(kRz, 64, 8);
    e.put(dst_sgn | src_sgn, 73, 1);
    e.put(kPt, 81, 3);
}

// SHL -> SM75 SHF.L (base 0x019, right=0, hi=src0, lo=RZ, dtype=U32=3)
constexpr void enc_shl(Enc& e) {
    e.reg(14, 16);
    const uint32_t a = e.get(20, 6);
    const uint32_t ra = a == 63 ? 255u : a;
    e.put(kRz, 24, 8); // low = RZ
    e.put(ra, 64, 8);  // high = a (shift left shifts [high:low] left and takes high!)
    e.put(3, 73, 2);   // U32
    e.move(9, 1, 75);  // wrap
    e.put(0, 76, 1);   // left
    e.put(1, 80, 1);   // dst_high = 1
    alu_src_tail(e, 0x019, false, ImmKind::kShift);
}

// SHR -> SM75 SHF.R (base 0x019, right=1, lo=src0, hi=RZ, dtype=sgn?I32(2):U32(3))
constexpr void enc_shr(Enc& e) {
    e.reg(14, 16);
    e.reg(20, 24);     // low = a
    e.put(kRz, 64, 8); // high = RZ
    const uint32_t sgn = e.get(5, 1);
    e.put(sgn ? 2u : 3u, 73, 2);
    e.move(9, 1, 75);  // wrap
    e.put(1, 76, 1);   // right
    alu_src_tail(e, 0x019, false, ImmKind::kShift);
}

// Convert GK104 2-input LOP (op 0=AND, 1=OR, 2=XOR, 3=PASS_B; invA, invB) into SM75 LOP3 8-bit truth table
constexpr uint8_t lop_to_lut3(uint32_t op, bool inv_a, bool inv_b) {
    const uint8_t a = inv_a ? uint8_t(~0xf0u) : uint8_t(0xf0u);
    const uint8_t b = inv_b ? uint8_t(~0xccu) : uint8_t(0xccu);
    switch (op & 3u) {
    case 0: return static_cast<uint8_t>(a & b);
    case 1: return static_cast<uint8_t>(a | b);
    case 2: return static_cast<uint8_t>(a ^ b);
    default: return b;
    }
}

// LOP -> SM75 LOP3.LUT (base 0x012)
constexpr void enc_lop(Enc& e) {
    e.reg(14, 16);
    e.reg(20, 24);
    e.put(kRz, 64, 8);
    const uint32_t op = e.get(6, 2), inv_b = e.get(8, 1), inv_a = e.get(9, 1);
    e.put(lop_to_lut3(op, inv_a != 0, inv_b != 0), 72, 8);
    e.put(kPt, 81, 3);
    e.put(kPt, 87, 3);
    e.put(1, 90, 1);
    alu_src_tail(e, 0x012, false, ImmKind::kUInt20);
}

constexpr void enc_lop32(Enc& e) {
    e.alu_op(0x012, 4);
    e.reg(14, 16);
    e.reg(20, 24);
    const uint32_t op = e.get(6, 2), inv_a = e.get(9, 1);
    e.put(e.get(26, 32), 32, 32);
    e.put(kRz, 64, 8);
    e.put(lop_to_lut3(op, inv_a != 0, false), 72, 8);
    e.put(kPt, 81, 3);
    e.put(kPt, 87, 3);
    e.put(1, 90, 1);
}

// IMNMX (base 0x017)
constexpr void enc_imnmx(Enc& e) {
    e.reg(14, 16);
    e.reg(20, 24);
    e.move(5, 1, 73);  // signed
    e.move(49, 3, 87); // pred
    e.move(52, 1, 90); // max/inv
    alu_src_tail(e, 0x017, false, ImmKind::kSInt20);
}

// SEL (base 0x007)
constexpr void enc_selp(Enc& e) {
    e.reg(14, 16);
    e.reg(20, 24);
    e.move(49, 3, 87);
    e.move(52, 1, 90);
    alu_src_tail(e, 0x007, false, ImmKind::kSInt20);
}

// MUFU (base 0x108): op in [79:74], sat ignored/0, src in src1
// GK104 MUFU op (26..28): 0=COS, 1=SIN, 2=EX2, 3=LG2, 4=RCP, 5=RSQ, 6=RCP64H, 7=RSQ64H (matches SM75 [79:74]!)
constexpr void enc_mufu(Enc& e) {
    e.alu_op(0x108, 1);
    e.reg(14, 16);
    e.reg(20, 32); // MUFU takes src in src1 ([39:32])
    e.get(5, 1);   // sat
    e.move(26, 3, 74);
}

// RRO on SM75 is a no-op range reduction (sin/cos accept full range directly); map to MOV!
constexpr void enc_rro(Enc& e) {
    e.reg(14, 16);
    e.get(5, 1); // rro op (sin/ex2)
    const uint32_t abs_b = e.get(6, 1), neg_b = e.get(8, 1);
    e.put(0xf, 72, 4);
    alu_src_tail(e, 0x002, false, ImmKind::kFloat20, neg_b != 0, abs_b != 0);
}

// Conversions F2F (0x104/0x110), F2I (0x105/0x111), I2F (0x106/0x112), I2I -> MOV/PRMT/F2I
constexpr void enc_f2f(Enc& e) {
    e.reg(14, 16);
    const uint32_t sat = e.get(5, 1), abs_s = e.get(6, 1), rint = e.get(7, 1), neg_s = e.get(8, 1);
    const uint32_t dsz = e.get(20, 2), ssz = e.get(23, 2);
    const uint32_t rnd = e.get(49, 2), ftz = e.get(55, 1);
    const uint16_t base = (dsz == 3 || ssz == 3) ? 0x110 : 0x104;
    e.put(dsz, 75, 2);
    if (sat) e.put(1, 77, 1);
    e.put(rnd, 78, 2);
    if (ftz) e.put(1, 80, 1);
    e.put(ssz, 84, 2);
    if (rint) e.put(1, 74, 1);
    alu_src_tail(e, base, false, ImmKind::kFloat20, neg_s != 0, abs_s != 0);
}

constexpr void enc_f2i(Enc& e) {
    e.reg(14, 16);
    e.get(5, 1); // sat
    const uint32_t abs_s = e.get(6, 1), dsgn = e.get(7, 1), neg_s = e.get(8, 1);
    const uint32_t dsz = e.get(20, 2), ssz = e.get(23, 2);
    const uint32_t rnd = e.get(49, 2), ftz = e.get(55, 1);
    const uint16_t base = (dsz == 3 || ssz == 3) ? 0x111 : 0x105;
    if (dsgn) e.put(1, 72, 1);
    e.put(dsz, 75, 2);
    e.put(rnd, 78, 2);
    if (ftz) e.put(1, 80, 1);
    e.put(ssz, 84, 2);
    alu_src_tail(e, base, false, ImmKind::kFloat20, neg_s != 0, abs_s != 0);
}

constexpr void enc_i2f(Enc& e) {
    e.reg(14, 16);
    const uint32_t ssgn = e.get(9, 1);
    const uint32_t dsz = e.get(20, 2), ssz = e.get(23, 2);
    const uint32_t rnd = e.get(49, 2);
    const uint16_t base = (dsz == 3 || ssz == 3) ? 0x112 : 0x106;
    if (ssgn) e.put(1, 74, 1);
    e.put(dsz, 75, 2);
    e.put(rnd, 78, 2);
    e.put(ssz, 84, 2);
    alu_src_tail(e, base, false, ImmKind::kSInt20);
}

constexpr void enc_i2i(Enc& e) {
    // SM75 handles integer sign/width/neg/abs via I2I/IABS/PRMT; for 32-bit pass/neg/abs use IADD3/IABS
    e.reg(14, 16);
    const uint32_t abs_s = e.get(6, 1), dsgn = e.get(7, 1), neg_s = e.get(8, 1), ssgn = e.get(9, 1);
    const uint32_t dsz = e.get(20, 2), ssz = e.get(23, 2);
    (void)dsgn;
    (void)ssgn;
    (void)dsz;
    (void)ssz;
    if (abs_s) {
        // IABS (base 0x013)
        alu_src_tail(e, 0x013, false, ImmKind::kSInt20);
    } else {
        // IADD3 dst, RZ, +/-src, RZ
        e.put(kRz, 24, 8);
        e.put(kRz, 64, 8);
        e.put(kPt, 77, 3);
        e.put(1, 80, 1);
        e.put(kPt, 81, 3);
        e.put(kPt, 84, 3);
        e.put(kPt, 87, 3);
        e.put(1, 90, 1);
        alu_src_tail(e, 0x010, false, ImmKind::kSInt20, neg_s != 0, false);
    }
}

// Memory loads/stores
constexpr void enc_ldg_stg(Enc& e, bool is_store, unsigned opc) {
    const uint32_t mtype = e.get(5, 3);
    const uint32_t off32 = e.get(26, 32);
    const bool e64 = (opc & 1u) != 0;
    const bool fits24 = (off32 & 0xff800000u) == 0 || (off32 & 0xff800000u) == 0xff800000u;
    e.need(fits24);
    e.op12(is_store ? 0x986 : 0x981);
    if (is_store) {
        e.reg(20, 24);     // addr
        e.reg(14, 32);     // data
        e.put(kUrz, 64, 6);
    } else {
        e.reg(14, 16);     // dst
        e.reg(20, 24);     // addr
        e.put(kUrz, 32, 6);
        e.put(kPt, 64, 3); // rev pred
        e.put(kPt, 81, 3); // pred dst
    }
    e.put(off32 & 0xffffffu, 40, 24);
    e.put(1, 72, 1);
    e.put(mtype, 73, 3);
    e.mem_order(MemOrder::kStrongGpu);
    e.put(1, 84, 3);
    e.put(e64 ? 1u : 0u, 90, 1);
    e.put(1, 91, 1);
}

constexpr void enc_ldl_lds_stl_sts(Enc& e, bool is_store) {
    const bool shared = e.peek(56, 1) != 0;
    if (shared) e.get(56, 1);
    const uint16_t opc = is_store ? (shared ? 0x988 : 0x987) : (shared ? 0x984 : 0x983);
    e.op12(opc);
    if (is_store) {
        e.reg(20, 24);
        e.reg(14, 32);
        e.put(kUrz, 64, 6);
    } else {
        e.reg(14, 16);
        e.reg(20, 24);
        e.put(kUrz, 32, 6);
    }
    e.move(26, 24, 40);
    e.move(5, 3, 73);
    if (!shared) e.put(1, 84, 3);
    e.put(1, 91, 1);
}

constexpr void enc_ldc(Enc& e) {
    e.op12(0xb82);
    e.reg(14, 16);
    e.reg(20, 24);
    e.move(26, 16, 38); // byte offset
    e.move(42, 4, 54);  // bank
    e.move(5, 3, 73);   // mem_type
}

constexpr void enc_ald(Enc& e) {
    e.op12(0x321);
    e.reg(14, 16);
    e.reg(20, 24);
    e.reg(26, 32);
    e.move(32, 10, 40);
    e.move(5, 2, 74);
    e.get(57, 1);
}

constexpr void enc_ast(Enc& e) {
    e.op12(0x322);
    e.reg(20, 24);
    e.reg(26, 32);
    e.reg(49, 64);
    e.move(32, 10, 40);
    e.move(5, 2, 74);
    e.get(57, 1);
}

// IPA (0x326)
constexpr void enc_ipa(Enc& e) {
    e.op12(0x326);
    e.reg(14, 16);
    e.get(20, 6);       // idx (RZ)
    e.get(26, 6);       // inv_w (SM75 IPA does perspective in HW, inv_w unused)
    e.reg(49, 32);      // offset reg
    const uint32_t addr10 = e.get(32, 10);
    e.need((addr10 & 3u) == 0);
    e.put((addr10 >> 2) & 0xffu, 64, 8);
    // GK104 interp mode (6..7): 0=pass, 1=pass_mul_w, 2=constant, 3=sc -> SM75 freq: 0=Pass, 1=Constant, 2=State
    const uint32_t mode = e.get(6, 2);
    e.put(mode == 2 ? 1u : mode == 3 ? 2u : 0u, 78, 2);
    e.move(8, 2, 76);   // sample loc
    e.get(5, 1);        // sat
    e.put(kPt, 81, 3);
}

// ATOMG (0x9a8) / ATOMG.CAS (0x3a9)
constexpr void enc_atom(Enc& e, unsigned opc) {
    const uint32_t sub = e.get(5, 4), sgn = e.get(9, 1), data = e.peek(14, 6), nw = e.get(49, 6);
    const uint32_t off20 = e.get(26, 17) | (e.get(55, 3) << 17);
    const uint32_t off24 = sext(off20, 20) & 0xffffffu;
    const bool e64 = (opc & 1u) != 0;
    e.need(sgn == ((opc >> 1) & 1u) && (!sgn || sub <= 2));
    if (sub == 9) {
        e.op12(0x3a9);
        e.need(!sgn && data < 62 && nw == data + 1);
        e.reg(43, 16); // dst
        e.reg(20, 24); // addr
        e.reg(14, 32); // cmpr
        e.put(off24, 40, 24);
        e.put(nw, 64, 8); // data
        e.put(e64 ? 1u : 0u, 72, 1);
        e.put(0, 73, 3); // U32
    } else {
        e.op12(0x9a8);
        e.need(sub <= 8 && nw == 63);
        e.reg(43, 16);
        e.reg(20, 24);
        e.reg(14, 32);
        e.put(off24, 40, 24);
        e.put(kUrz, 64, 6);
        e.put(e64 ? 1u : 0u, 70, 1);
        e.put(1, 72, 1);
        e.put(sgn ? 1u : 0u, 73, 3);
        e.put(sub, 87, 4);
        e.put(1, 91, 1);
    }
    e.mem_order(MemOrder::kStrongGpu);
    e.put(kPt, 81, 3);
    e.put(1, 84, 3);
}

// GK104 TexHwDim (0=1D, 1=1D_ARR, 2=2D, 3=2D_ARR, 4=3D, 6=CUBE, 7=CUBE_ARR)
// -> SM75 TexDim (0=1D, 4=1D_ARR, 1=2D, 5=2D_ARR, 2=3D, 3=CUBE, 7=CUBE_ARR)
constexpr uint32_t sm75_tex_dim(uint32_t gk) {
    return ((gk & 1u) << 2) | ((gk >> 1) & 3u);
}

constexpr void enc_tex_common(Enc& e, uint16_t opc12, uint8_t kind) {
    // kind: 0=TEX, 1=TLD, 2=TLD4, 3=TMML, 4=TXD
    e.op12(opc12);
    e.reg(14, 16);
    e.reg(20, 24);
    e.reg(26, 32);
    e.put(kRz, 64, 8);
    const uint32_t tm = e.get(7, 2);
    const uint32_t handle = e.get(32, 8);
    e.need(!e.get(40, 5));
    e.put(handle, 40, 14);
    e.put(0, 54, 5); // c[0]
    e.move(46, 4, 72); // write mask
    const uint32_t dim = e.get(51, 3);
    e.put(sm75_tex_dim(dim), 61, 3);
    const uint32_t dall = e.get(45, 1), offs = e.get(54, 1), ms = e.get(55, 1), shadow = e.get(56, 1);
    const uint32_t lod = e.get(57, 2), gcomp = e.get(5, 2);
    if (offs) e.put(1, 76, 1);
    if (kind == 0 || kind == 3) {
        if (dall) e.put(1, 77, 1); // ndv
    } else {
        e.need(!dall);
    }
    if (kind == 0 || kind == 2) {
        if (shadow) e.put(1, 78, 1);
    } else if (kind == 1) {
        e.need(!shadow);
        if (ms) e.put(1, 78, 1);
    } else {
        e.need(!shadow && !ms);
    }
    if (kind != 1) e.need(!ms);
    if (kind == 0 || kind == 1) {
        e.put(lod, 87, 3);
    } else if (kind == 2) {
        e.need(!lod);
        e.put(gcomp, 87, 2);
    } else {
        e.need(!lod && !gcomp);
    }
    if (kind != 2) e.need(!gcomp);
    if (kind != 3) {
        e.put(kPt, 81, 3);
        e.put(1, 84, 3);
    }
    e.put((tm >> 1) & 1u, 90, 1); // nodep
}

constexpr void enc_txq(Enc& e) {
    e.op12(0xb6f);
    e.reg(14, 16);
    e.reg(20, 24);
    e.need(e.get(26, 6) == 63);
    const uint32_t tm = e.get(7, 2);
    const uint32_t handle = e.get(32, 8);
    e.need(!e.get(40, 5));
    e.put(handle, 40, 14);
    e.put(0, 54, 5);
    e.put(0, 62, 2); // TexQuery::Dimension
    e.put(kRz, 64, 8);
    e.move(46, 4, 72);
    e.put((tm >> 1) & 1u, 90, 1);
}

// Control flow (BRA 0x947, BSSY 0x945, BSYNC 0x941, EXIT 0x94d, KILL 0x95b)
constexpr void enc_bra(Enc& e) {
    e.op12(0x947);
    e.get(5, 5); // cc
    const int64_t rel_bytes = static_cast<int32_t>(sext(e.get(26, 24), 24));
    e.put(static_cast<uint64_t>(rel_bytes >> 2) & ones(48), 34, 48);
    e.put(kPt, 87, 3);
}

constexpr void enc_bssy(Enc& e) {
    e.op12(0x945);
    e.get(5, 5);
    const int64_t rel_bytes = static_cast<int32_t>(sext(e.get(26, 24), 24));
    e.put(0, 16, 4); // B0
    e.put(static_cast<uint64_t>(rel_bytes >> 2) & ones(48), 34, 48);
}

constexpr void enc_bsync(Enc& e) {
    e.op12(0x941);
    e.get(5, 5);
    e.put(0, 16, 4); // B0
    e.put(kPt, 87, 3);
}

constexpr void enc_nop_or_sync(Enc& e) {
    const uint32_t join = e.get(4, 1);
    e.get(5, 5);
    if (join) {
        e.op12(0x941); // BSYNC B0
        e.put(0, 16, 4);
        e.put(kPt, 87, 3);
    } else {
        e.op12(0x918); // NOP
    }
}

constexpr void enc_bar(Enc& e) {
    constexpr Insn kPred = Insn{0xf} << 10;
    e.need((e.word() & ~kPred) == (nvf::bar_sync() & ~kPred));
    e.consume_all();
    e.op12(0xb1d);
}

constexpr void enc_membar(Enc& e) {
    e.op12(0x992);
    const uint32_t lvl = e.get(5, 2); // 0=CTA, 1=GL->GPU(2), 2=SYS->System(3)
    e.put(lvl == 0 ? 0u : lvl == 1 ? 2u : 3u, 76, 3);
}

constexpr void enc_s2r(Enc& e) {
    e.op12(0x919);
    e.reg(14, 16);
    e.move(26, 8, 72);
}

// GS OUT (base 0x124)
constexpr void enc_gs_out(Enc& e) {
    e.reg(14, 16);
    e.reg(20, 24);
    const uint32_t emit = e.get(5, 1), cut = e.get(6, 1);
    e.put(emit | (cut << 1), 78, 2);
    alu_src_tail(e, 0x124, false, ImmKind::kUInt20);
}

// QUADOP -> SHFL.BFLY / FSWZADD (SM75 SHFL 0x389)
constexpr void enc_quadop(Enc& e) {
    e.op12(0x389);
    e.reg(14, 16);
    e.reg(20, 24);
    e.reg(26, 32);
    e.get(32, 8);
    e.get(6, 3);
    e.get(9, 1);
    e.put(kPt, 81, 3);
}

// Shared lock/unlock fallback -> LDS / STS
constexpr void enc_lock_unlock(Enc& e, bool is_store) {
    e.op12(is_store ? 0x988 : 0x984);
    if (is_store) {
        e.reg(20, 24);
        e.reg(14, 32);
        e.put(kUrz, 64, 6);
    } else {
        e.reg(14, 16);
        e.reg(20, 24);
        e.put(kUrz, 32, 6);
    }
    e.move(26, 24, 40);
    e.move(5, 3, 73);
    e.get(8, 2);
    e.put(1, 91, 1);
}

// PFETCH -> ISBERD (0x323 on SM75)
constexpr void enc_pfetch(Enc& e) {
    e.op12(0x323);
    e.reg(14, 16);
    e.reg(20, 24);
    e.get(26, 16);
}

// DEPBAR -> NOP (SM75 encodes wait_mask inline in every instruction's control word [121:116])
constexpr void enc_depbar(Enc& e) {
    e.op12(0x918);
    e.get(5, 5);
    e.get(26, 6);
}

constexpr unsigned key(unsigned unit, unsigned opc) { return (unit << 6) | opc; }

constexpr void dispatch(Enc& e, unsigned unit, unsigned opc) {
    switch (key(unit, opc)) {
    case key(0, 0x02): return enc_fmnmx(e);
    case key(0, 0x08): case key(0, 0x09): case key(0, 0x0a): case key(0, 0x0b): return enc_fsetp(e, opc);
    case key(0, 0x0c): return enc_ffma(e);
    case key(0, 0x12): return enc_quadop(e);
    case key(0, 0x14): return enc_fadd(e);
    case key(0, 0x16): return enc_fmul(e);
    case key(0, 0x18): return enc_rro(e);
    case key(0, 0x30): return enc_ipa(e);
    case key(0, 0x32): return enc_mufu(e);
    case key(2, 0x02): return enc_iadd32(e);
    case key(2, 0x04): return enc_imul32(e);
    case key(2, 0x06): return enc_mov32(e);
    case key(2, 0x0a): return enc_fadd32(e);
    case key(2, 0x0c): return enc_fmul32(e);
    case key(2, 0x0e): return enc_lop32(e);
    case key(3, 0x02): return enc_imnmx(e);
    case key(3, 0x06): return enc_isetp(e);
    case key(3, 0x12): return enc_iadd(e);
    case key(3, 0x14): return enc_imul(e);
    case key(3, 0x16): return enc_shr(e);
    case key(3, 0x18): return enc_shl(e);
    case key(3, 0x1a): return enc_lop(e);
    case key(4, 0x04): return enc_f2f(e);
    case key(4, 0x05): return enc_f2i(e);
    case key(4, 0x06): return enc_i2f(e);
    case key(4, 0x07): return enc_i2i(e);
    case key(4, 0x08): return enc_selp(e);
    case key(4, 0x0a): return enc_mov(e);
    case key(4, 0x0b): return enc_s2r(e);
    case key(4, 0x10): return enc_nop_or_sync(e);
    case key(4, 0x14): return enc_bar(e);
    case key(5, 0x14): case key(5, 0x15): case key(5, 0x16): case key(5, 0x17): return enc_atom(e, opc);
    case key(5, 0x20): case key(5, 0x21): return enc_ldg_stg(e, false, opc);
    case key(5, 0x24): case key(5, 0x25): return enc_ldg_stg(e, true, opc);
    case key(5, 0x2a): case key(5, 0x2b): return enc_lock_unlock(e, false);
    case key(5, 0x2e): case key(5, 0x2f): return enc_lock_unlock(e, true);
    case key(5, 0x30): return enc_ldl_lds_stl_sts(e, false);
    case key(5, 0x32): return enc_ldl_lds_stl_sts(e, true);
    case key(5, 0x38): return enc_membar(e);
    case key(6, 0x00): return enc_pfetch(e);
    case key(6, 0x01): return enc_ald(e);
    case key(6, 0x02): return enc_ast(e);
    case key(6, 0x05): return enc_ldc(e);
    case key(6, 0x07): return enc_gs_out(e);
    case key(6, 0x20): case key(6, 0x21): return enc_tex_common(e, 0xb60, 0);
    case key(6, 0x24): case key(6, 0x25): return enc_tex_common(e, 0xb66, 1);
    case key(6, 0x28): case key(6, 0x29): return enc_tex_common(e, 0xb63, 2);
    case key(6, 0x2c): case key(6, 0x2d): return enc_tex_common(e, 0xb69, 3);
    case key(6, 0x30): return enc_txq(e);
    case key(6, 0x38): case key(6, 0x39): return enc_tex_common(e, 0xb6c, 4);
    case key(6, 0x3c): return enc_depbar(e);
    case key(7, 0x10): return enc_bra(e);
    case key(7, 0x18): case key(7, 0x1a): case key(7, 0x1c): return enc_bssy(e);
    case key(7, 0x20): e.op12(0x94d); e.get(5, 5); e.put(kPt, 87, 3); return; // EXIT
    case key(7, 0x26): e.op12(0x95b); e.get(5, 5); e.put(kPt, 87, 3); return; // KILL
    case key(7, 0x2a): case key(7, 0x2c): return enc_bsync(e);               // BRK / CONT -> BSYNC
    case key(7, 0x30): case key(7, 0x32): e.op12(0x918); e.get(5, 5); return; // SAM / RAM -> NOP
    default: return e.need(false);
    }
}

} // namespace

void build_sph_v3(const SphDesc& d, uint32_t (&h)[kSphV3Words]) {
    for (uint32_t& w : h) w = 0;
    fill_sph_common(d, 3, h);
}

void build_sph_v4(const SphDesc& d, uint32_t (&h)[kSphV4Words]) {
    for (uint32_t& w : h) w = 0;
    fill_sph_common(d, 4, h);
}

Insn128 sm75_encode(Insn w, unsigned sm) {
    if (w == kBadInsn) return kBadInsn128;
    Enc e(w, sm);
    const unsigned unit = e.get(0, 3), opc = e.get(58, 6);
    // Unpredicated convergence setup ops default to PT
    const bool unpred_flow = unit == 7 && (opc == 0x18 || opc == 0x1a || opc == 0x1c || opc == 0x30 || opc == 0x32);
    if (unpred_flow) {
        e.get(10, 4);
        e.put(kPt, 12, 3);
    } else {
        e.move(10, 4, 12); // guard pred [14:12] + inv [15]
    }
    dispatch(e, unit, opc);
    return e.done();
}

} // namespace fb::tur::cg
