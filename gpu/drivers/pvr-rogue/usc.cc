// PowerVR Rogue BXE-4-32 USC instruction encoder and small fragment shader emitter
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/pvr-rogue/usc.h"

namespace pvr::rogue::usc {

namespace {

struct Range {
    uint16_t start;
    uint8_t num;
};

// Distributes source bits across destination ranges ordered MSB..LSB (Mesa
// rogue_distribute_value()).
void distribute(uint64_t source, const Range* ranges, uint32_t nranges, uint32_t dest_size,
                uint8_t* dest) {
    int32_t total_bits_left = 0;
    for (uint32_t i = 0; i < nranges; ++i) total_bits_left += ranges[i].num;
    for (uint32_t i = 0; i < nranges; ++i) {
        int32_t dest_bit = ranges[i].start;
        int32_t bits_left = ranges[i].num;
        const uint32_t start = ranges[i].start, num = ranges[i].num;
        const uint32_t bytes_covered = ((num - 1u) / 8u) + ((num % 8u) > ((start % 8u) + 1u) ? 1u : 0u);
        const int32_t base_byte = static_cast<int32_t>(dest_size) - static_cast<int32_t>(start / 8u) - 1;
        for (uint32_t b = 0; b <= bytes_covered; ++b) {
            const int32_t max_bits = (dest_bit % 8) + 1;
            const int32_t bits_to_place = bits_left < max_bits ? bits_left : max_bits;
            const int32_t dest_byte_bit = dest_bit % 8;
            const int32_t source_bit = total_bits_left - 1;
            if (bits_to_place <= 0) break;
            const uint64_t mask = ((uint64_t{1} << bits_to_place) - 1u)
                                  << (source_bit - bits_to_place + 1);
            uint64_t value_masked = (source & mask) >> (1 + source_bit - bits_to_place);
            value_masked <<= (1 + dest_byte_bit - bits_to_place);
            dest[base_byte + static_cast<int32_t>(b)] |= static_cast<uint8_t>(value_masked & 0xffu);
            dest_bit -= max_bits;
            bits_left -= bits_to_place;
            total_bits_left -= bits_to_place;
        }
    }
}

uint32_t reg311(Reg r) { return static_cast<uint32_t>(r.num) | (static_cast<uint32_t>(r.bank) << 11u); }
uint32_t reg38(Reg r) { return static_cast<uint32_t>(r.num) | (static_cast<uint32_t>(r.bank) << 8u); }
uint32_t reg28(Reg r) { return static_cast<uint32_t>(r.num) | (static_cast<uint32_t>(r.bank) << 8u); }

void copy_base(uint8_t* out, const uint8_t* base, uint32_t size) {
    for (uint32_t i = 0; i < size; ++i) out[i] = base[i];
}

void put311(uint8_t* out, uint32_t size, uint32_t value, const Range* ranges, uint32_t n) {
    distribute(value, ranges, n, size, out);
}
void put28(uint8_t* out, uint32_t size, Reg r, const Range* ranges, uint32_t n) {
    distribute(reg28(r), ranges, n, size, out);
}

// Common destination register mapping (r3_11, five ranges).
constexpr Range kDst311[] = {{35, 2}, {46, 1}, {38, 3}, {33, 2}, {45, 6}};
constexpr Range kMaxDst311[] = {{11, 2}, {22, 1}, {14, 3}, {9, 2}, {21, 6}};
// Common source register mapping (r3_11, six ranges).
constexpr Range kSrc311[] = {{43, 1}, {52, 1}, {70, 1}, {47, 3}, {41, 1}, {50, 1}, {69, 6}};
// Common second source mapping (r2_8, five ranges).
constexpr Range kSrc28[] = {{51, 1}, {61, 1}, {40, 1}, {49, 2}, {60, 5}};
// Alternative r3_11 operand layout used by PACK/MOV sources.
constexpr Range kSrc311b[] = {{75, 2}, {86, 1}, {66, 3}, {73, 2}, {85, 6}};
// FMA/MUL operand layouts.
constexpr Range kFmaDst[] = {{27, 2}, {38, 1}, {30, 3}, {25, 2}, {37, 6}};
constexpr Range kFmaS0[] = {{59, 1}, {76, 1}, {94, 1}, {57, 1}, {74, 1}, {93, 6}};
constexpr Range kFmaS1[] = {{75, 1}, {85, 1}, {56, 1}, {73, 2}, {84, 5}};
constexpr Range kFmaS2[] = {{63, 1}, {71, 2}, {62, 2}, {69, 6}};
constexpr Range kMulDst[] = {{43, 2}, {54, 1}, {46, 3}, {41, 2}, {53, 6}};
constexpr Range kMulS0[] = {{75, 1}, {84, 1}, {102, 1}, {79, 3}, {73, 1}, {82, 1}, {101, 6}};
constexpr Range kMulS1[] = {{83, 1}, {93, 1}, {72, 1}, {81, 2}, {92, 5}};
// PIX_ITER_W operand layouts.
constexpr Range kPixDst[] = {{43, 2}, {54, 1}, {34, 3}, {41, 2}, {53, 6}};
constexpr Range kPixCoeff[] = {{59, 1}, {76, 1}, {94, 1}, {57, 1}, {74, 1}, {93, 6}};
constexpr Range kPixW[] = {{63, 1}, {71, 2}, {62, 2}, {69, 6}};
constexpr Range kPixCount[] = {{99, 4}};
// MOV_IMM immediate lanes.
constexpr Range kImmRanges[] = {{71, 8}, {79, 8}, {87, 8}, {95, 8}};
// PIX_ITER_W drc operand mapping sits in a different position than the source.
constexpr Range kPixDrc[] = {{59, 1}};
constexpr Range kSat[] = {{100, 1}};
constexpr Range kOlchk[] = {{115, 1}};
constexpr Range kFmaSat[] = {{104, 1}};
constexpr Range kMulSat[] = {{108, 1}};

} // namespace

uint32_t enc_nop(uint8_t* out) {
    static constexpr uint8_t kBase[8] = {0x04, 0x80, 0x6e, 0x00, 0xf2, 0xff, 0xff, 0xff};
    copy_base(out, kBase, 8);
    return 8;
}

uint32_t enc_end_frag(uint8_t* out) {
    static constexpr uint8_t kBase[8] = {0x04, 0x80, 0xee, 0x00, 0xf2, 0xff, 0xff, 0xff};
    copy_base(out, kBase, 8);
    return 8;
}

uint32_t enc_end_vert(uint8_t* out) {
    static constexpr uint8_t kBase[8] = {0x44, 0xa0, 0x80, 0x05, 0x00, 0x00, 0x00, 0xff};
    copy_base(out, kBase, 8);
    return 8;
}

uint32_t enc_wdf(uint8_t* out, uint32_t drc) {
    // BXE WDF is a 4-byte instruction (vendor shader stream packs it
    // compactly; no padding word after it).
    static constexpr uint8_t kBase[4] = {0x02, 0x80, 0x6a, 0xff};
    copy_base(out, kBase, 4);
    // DRC is bit 47 in the 8-byte Mesa layout -> bit 7 of byte 2 here.
    if (drc & 1u) out[2] |= 0x80u;
    return 4;
}

uint32_t enc_ditr(uint8_t* out, Reg dst, uint32_t drc, Reg coeff, uint32_t count,
                  uint32_t perspective_ctrl, Reg wcoeff, bool sat) {
    // Vendor BXE 8-byte DITR fetch with scheduled WDF (see captured
    // FFTB-generated Gouraud shader: 04 80 78 <dst> <coeff|pc> <wcf|mode> <count> <flags>).
    static constexpr uint8_t kBase[8] = {0x04, 0x80, 0x78, 0x00, 0x00, 0x00, 0x10, 0x08};
    copy_base(out, kBase, 8);
    out[3] = static_cast<uint8_t>(dst.num);
    out[4] = static_cast<uint8_t>(((coeff.num / 4u) << 2u) | (perspective_ctrl & 3u));
    out[5] = static_cast<uint8_t>(((wcoeff.num / 4u) << 2u) | 0u); // pixel mode
    out[6] = static_cast<uint8_t>(((count & 15u) << 4u));
    out[7] = static_cast<uint8_t>(0x08u | ((drc & 1u) << 1u) | (sat ? 1u : 0u));
    return 8;
}

uint32_t enc_pixiter_w(uint8_t* out, Reg dst, uint32_t drc, Reg c, Reg wc,
                       uint32_t components, bool sat) {
    static constexpr uint8_t kBase[16] = {0x48, 0x20, 0xb0, 0x01, 0x80, 0x40, 0x80, 0x00,
                                          0x00, 0x80, 0x00, 0x00, 0x00, 0xff, 0xf1, 0xff};
    copy_base(out, kBase, 16);
    if (sat) distribute(1u, kSat, 1, 16, out);
    // The Python/Mesa encoder uses operand index 0 as dst r3_11, index 1 as
    // drc, index 2 as coeff r3_8, index 3 as wcoeff r3_8 and index 4 count.
    distribute(reg311(dst), kPixDst, 5, 16, out);
    distribute(drc, kPixDrc, 1, 16, out);
    // coefficient registers use r3_8 layout (bits 59.. etc.)
    distribute(reg38(c), kPixCoeff, 6, 16, out);
    distribute(reg38(wc), kPixW, 4, 16, out);
    distribute(components & 15u, kPixCount, 1, 16, out);
    return 16;
}

uint32_t enc_max(uint8_t* out, Reg dst, Reg s0, Reg s1) {
    static constexpr uint8_t kBase[16] = {0x68, 0x42, 0xd0, 0x3c, 0xfa, 0x10, 0x87, 0x80,
                                          0xc0, 0x80, 0x10, 0x00, 0x32, 0x80, 0x00, 0xff};
    copy_base(out, kBase, 16);
    put311(out, 16, reg311(dst), kMaxDst311, 5);
    distribute(reg311(s0), kSrc311, 7, 16, out);
    put28(out, 16, s1, kSrc28, 5);
    return 16;
}

uint32_t enc_min(uint8_t* out, Reg dst, Reg s0, Reg s1) {
    static constexpr uint8_t kBase[16] = {0x68, 0x42, 0xd0, 0x3c, 0xf0, 0x11, 0x87, 0x80,
                                          0xc0, 0x80, 0x10, 0x00, 0x32, 0x80, 0x00, 0xff};
    copy_base(out, kBase, 16);
    put311(out, 16, reg311(dst), kMaxDst311, 5);
    distribute(reg311(s0), kSrc311, 7, 16, out);
    put28(out, 16, s1, kSrc28, 5);
    return 16;
}

uint32_t enc_pack_u8888(uint8_t* out, Reg dst, Reg src) {
    static constexpr uint8_t kBase[16] = {0x58, 0x92, 0x06, 0x9c, 0x20, 0x80, 0x00, 0x00,
                                          0x00, 0x2c, 0x80, 0x00, 0xf2, 0xff, 0xff, 0xff};
    copy_base(out, kBase, 16);
    distribute(reg311(dst), kDst311, 5, 16, out);
    distribute(reg311(src), kSrc311b, 5, 16, out);
    return 16;
}

uint32_t enc_mov(uint8_t* out, Reg dst, Reg src, bool olchk) {
    static constexpr uint8_t kBase[16] = {0x48, 0x42, 0xd0, 0x3f, 0x87, 0x80, 0x00, 0x00,
                                          0x00, 0x00, 0x80, 0x00, 0xf2, 0xff, 0xff, 0xff};
    copy_base(out, kBase, 16);
    if (olchk) distribute(1u, kOlchk, 1, 16, out);
    distribute(reg311(dst), kDst311, 5, 16, out);
    distribute(reg311(src), kSrc311b, 5, 16, out);
    return 16;
}

uint32_t enc_mov_imm(uint8_t* out, Reg dst, uint32_t imm) {
    static constexpr uint8_t kBase[16] = {0x88, 0x92, 0x40, 0x91, 0x00, 0x00, 0x00, 0x00,
                                          0x00, 0x00, 0x80, 0x00, 0xf2, 0xff, 0xff, 0xff};
    copy_base(out, kBase, 16);
    distribute(reg311(dst), kDst311, 5, 16, out);
    distribute(imm, kImmRanges, 4, 16, out);
    return 16;
}

uint32_t enc_fma(uint8_t* out, Reg dst, Reg s0, Reg s1, Reg s2, bool sat) {
    static constexpr uint8_t kBase[16] = {0x28, 0x02, 0xd0, 0x00, 0x80, 0x40, 0x80, 0x00,
                                          0x00, 0x00, 0x00, 0x80, 0x00, 0xff, 0xf1, 0xff};
    copy_base(out, kBase, 16);
    if (sat) distribute(1u, kFmaSat, 1, 16, out);
    distribute(reg311(dst), kFmaDst, 5, 16, out);
    distribute(reg38(s0), kFmaS0, 6, 16, out);
    distribute(reg28(s1), kFmaS1, 5, 16, out);
    distribute(reg38(s2), kFmaS2, 4, 16, out);
    return 16;
}

uint32_t enc_mul(uint8_t* out, Reg dst, Reg s0, Reg s1, bool sat) {
    static constexpr uint8_t kBase[16] = {0x28, 0x02, 0x40, 0x80, 0xc0, 0x80, 0x00, 0x00,
                                          0x00, 0x80, 0x00, 0xff, 0xf2, 0xff, 0xff, 0xff};
    copy_base(out, kBase, 16);
    if (sat) distribute(1u, kMulSat, 1, 16, out);
    distribute(reg311(dst), kMulDst, 5, 16, out);
    distribute(reg311(s0), kMulS0, 7, 16, out);
    distribute(reg28(s1), kMulS1, 5, 16, out);
    return 16;
}

namespace {

constexpr uint32_t kMaxIrTemps = 64u;
constexpr uint32_t kMaxTempRegs = 240u;

struct Compiler {
    const gpu::shader::Module& ir;
    FragProgram& out;
    uint8_t temp_map[kMaxIrTemps][4]{};
    bool input_loaded[4][4]{};
    uint8_t input_temp[4][4]{};
    uint32_t next_temp = 4;
    uint32_t out_written = 0;
    bool failed = false;

    bool init() {
        for (uint32_t i = 0; i < kMaxIrTemps; ++i)
            for (uint32_t c = 0; c < 4; ++c) temp_map[i][c] = 0xffu;
        for (uint32_t i = 0; i < 4u; ++i)
            for (uint32_t c = 0; c < 4u; ++c) input_temp[i][c] = 0xffu;
        // r0..r3 are the four consecutive scalar temps packed by pack.u8888.
        return true;
    }

    void fail(const char* why) {
        if (!failed) {
            failed = true;
            out.why = why;
        }
    }

    uint8_t alloc_temp() {
        if (next_temp >= kMaxTempRegs) {
            fail("too many temps");
            return 0xffu;
        }
        return static_cast<uint8_t>(next_temp++);
    }

    bool emit(const uint8_t* bytes, uint32_t n) {
        if (!n || out.bytes + n > FragProgram::kMaxBytes) {
            fail("fragment code too large");
            return false;
        }
        for (uint32_t i = 0; i < n; ++i) out.code[out.bytes + i] = bytes[i];
        out.bytes += n;
        return true;
    }

    uint16_t coeff_index(uint32_t input, uint32_t vcomp) const {
        if (out.perspective)
            return static_cast<uint16_t>(4u + 16u * input + 4u * vcomp);
        return static_cast<uint16_t>(16u * input + 4u * vcomp);
    }

    bool load_input_component(uint32_t input, uint32_t vcomp, Reg& result) {
        if (input >= 4u || vcomp >= 4u) {
            fail("bad varying input");
            return false;
        }
        out.uses_varying = true;
        if (!input_loaded[input][vcomp]) {
            const uint8_t t = alloc_temp();
            if (t == 0xffu) return false;
            uint8_t ins[16];
            const uint16_t cidx = coeff_index(input, vcomp);
            const uint32_t pctrl = out.perspective ? (vcomp == 0u ? 2u : 3u) : 0u;
            uint32_t n = enc_ditr(ins, temp(t), 0u, coeff(cidx), 1u, pctrl, coeff(0u));
            if (!emit(ins, n)) return false;
            input_loaded[input][vcomp] = true;
            input_temp[input][vcomp] = t;
        }
        result = temp(input_temp[input][vcomp]);
        return true;
    }

    bool load_input_into(uint8_t dst_temp, uint32_t input, uint32_t vcomp) {
        if (input >= 4u || vcomp >= 4u) {
            fail("bad varying input");
            return false;
        }
        out.uses_varying = true;
        uint8_t ins[16];
        const uint16_t cidx = coeff_index(input, vcomp);
        const uint32_t pctrl = out.perspective ? (vcomp == 0u ? 2u : 3u) : 0u;
        uint32_t n = enc_ditr(ins, temp(dst_temp), 0u, coeff(cidx), 1u, pctrl, coeff(0u));
        if (!emit(ins, n)) return false;
        return true;
    }

    uint32_t swz_lane(const gpu::shader::Src& s, uint32_t comp) const {
        return gpu::shader::swz_comp(s.swizzle, static_cast<uint8_t>(comp));
    }

    bool materialize_imm(uint32_t bits, Reg& result) {
        if (bits == 0u) {
            result = const_reg(kConstZero);
            return true;
        }
        if (bits == 0x3f800000u) {
            result = const_reg(kConstOne);
            return true;
        }
        const uint8_t t = alloc_temp();
        if (t == 0xffu) return false;
        uint8_t ins[16];
        const uint32_t n = enc_mov_imm(ins, temp(t), bits);
        if (!emit(ins, n)) return false;
        result = temp(t);
        return true;
    }

    // Most USC ALU operands only accept temp registers on BXE; move a
    // constant register operand into a fresh temp when required.
    bool to_temp(const Reg& r, Reg& out) {
        if (r.bank == 1u) {
            out = r;
            return true;
        }
        const uint8_t t = alloc_temp();
        if (t == 0xffu) return false;
        uint8_t ins[16];
        const uint32_t n = enc_mov(ins, temp(t), r);
        if (!emit(ins, n)) return false;
        out = temp(t);
        return true;
    }

    bool resolve_src(const gpu::shader::Src& s, uint32_t dst_comp, Reg& result) {
        if (s.rel != gpu::shader::kNoRel || s.buf != 0u) {
            fail("relative/array source");
            return false;
        }
        if (s.file == gpu::shader::File::kImm) {
            if (s.index >= ir.imm.size() / 4u) {
                fail("bad immediate index");
                return false;
            }
            uint32_t lane = swz_lane(s, dst_comp);
            if (lane >= 4u) {
                fail("bad immediate swizzle");
                return false;
            }
            uint32_t bits = ir.imm[s.index * 4u + lane];
            if (s.neg) bits ^= 0x80000000u;
            if (s.abs) bits &= 0x7fffffffu;
            return materialize_imm(bits, result);
        }
        if (s.neg || s.abs) {
            fail("negated/absolute source operand");
            return false;
        }
        if (s.file == gpu::shader::File::kInput) {
            if (s.index >= ir.inputs.size() || s.index >= 4u) {
                fail("bad shader input");
                return false;
            }
            const uint32_t vcomp = swz_lane(s, dst_comp);
            return load_input_component(s.index, vcomp, result);
        }
        if (s.file == gpu::shader::File::kTemp) {
            if (s.index >= kMaxIrTemps) {
                fail("temp index out of range");
                return false;
            }
            const uint32_t comp = swz_lane(s, dst_comp);
            if (comp >= 4u || temp_map[s.index][comp] == 0xffu) {
                fail("read of undefined temp component");
                return false;
            }
            result = temp(temp_map[s.index][comp]);
            return true;
        }
        fail("unsupported source file");
        return false;
    }

    bool resolve_dst(const gpu::shader::Dst& d, uint32_t comp, bool sat, Reg& result,
                     bool& to_internal) {
        to_internal = false;
        if (d.rel != gpu::shader::kNoRel) {
            fail("relative destination");
            return false;
        }
        if (d.file == gpu::shader::File::kTemp) {
            if (d.index >= kMaxIrTemps) {
                fail("temp index out of range");
                return false;
            }
            uint8_t& slot = temp_map[d.index][comp];
            if (sat) {
                const uint8_t t = alloc_temp();
                if (t == 0xffu) return false;
                result = temp(t);
                return true;
            }
            if (slot == 0xffu) {
                const uint8_t t = alloc_temp();
                if (t == 0xffu) return false;
                slot = t;
            }
            result = temp(slot);
            return true;
        }
        if (d.file == gpu::shader::File::kOutput) {
            if (d.index != 0u) {
                fail("multiple fragment outputs");
                return false;
            }
            if (sat) {
                const uint8_t t = alloc_temp();
                if (t == 0xffu) return false;
                result = temp(t);
                to_internal = true;
                return true;
            }
            result = temp(static_cast<uint16_t>(comp));
            return true;
        }
        fail("unsupported destination file");
        return false;
    }

    bool finish_dst(const gpu::shader::Dst& d, uint32_t comp, bool sat, Reg result,
                    bool to_internal) {
        if (sat) {
            uint8_t ins[16];
            const Reg c0 = const_reg(kConstZero), c1 = const_reg(kConstOne);
            uint32_t n = enc_max(ins, result, result, c0);
            if (!emit(ins, n)) return false;
            n = enc_min(ins, result, result, c1);
            if (!emit(ins, n)) return false;
            if (to_internal) {
                n = enc_mov(ins, temp(static_cast<uint16_t>(comp)), result);
                if (!emit(ins, n)) return false;
            } else if (d.file == gpu::shader::File::kTemp) {
                uint8_t& slot = temp_map[d.index][comp];
                const uint8_t t = static_cast<uint8_t>(slot == 0xffu ? (slot = alloc_temp()) : slot);
                if (t == 0xffu) return false;
                if (slot != result.num || result.bank != 1u) {
                    n = enc_mov(ins, temp(slot), result);
                    if (!emit(ins, n)) return false;
                }
            }
        }
        if (d.file == gpu::shader::File::kOutput && d.mask & (1u << comp)) out_written |= 1u << comp;
        return true;
    }

    bool emit_mov(const gpu::shader::Dst& d, const gpu::shader::Src& s) {
        // Direct input-to-temp Mov: load the varying straight into the
        // destination temp register (avoids a copy and extra temp per
        // component, matching Mesa's compact code).
        if (!d.sat && d.file == gpu::shader::File::kTemp && s.file == gpu::shader::File::kInput &&
            !s.neg && !s.abs && s.rel == gpu::shader::kNoRel && s.buf == 0u &&
            s.index < ir.inputs.size() && s.index < 4u && d.index < kMaxIrTemps) {
            for (uint32_t c = 0; c < 4u; ++c) {
                if (!(d.mask & (1u << c))) continue;
                uint8_t& slot = temp_map[d.index][c];
                if (slot == 0xffu) {
                    const uint8_t t = alloc_temp();
                    if (t == 0xffu) return false;
                    slot = t;
                }
                const uint32_t vcomp = swz_lane(s, c);
                if (!load_input_into(slot, s.index, vcomp)) return false;
            }
            return true;
        }
        for (uint32_t c = 0; c < 4u; ++c) {
            if (!(d.mask & (1u << c))) continue;
            Reg src{}, dst{};
            bool to_internal = false;
            if (!resolve_src(s, c, src)) return false;
            if (!resolve_dst(d, c, d.sat, dst, to_internal)) return false;
            uint8_t ins[16];
            const uint32_t n = enc_mov(ins, dst, src);
            if (!emit(ins, n)) return false;
            if (!finish_dst(d, c, d.sat, dst, to_internal)) return false;
        }
        return true;
    }

    bool emit_unary_binary(gpu::shader::Op op, const gpu::shader::Dst& d,
                           const gpu::shader::Src& s0, const gpu::shader::Src& s1) {
        for (uint32_t c = 0; c < 4u; ++c) {
            if (!(d.mask & (1u << c))) continue;
            Reg a{}, b{}, dst{};
            bool to_internal = false;
            if (!resolve_src(s0, c, a)) return false;
            if (!to_temp(a, a)) return false;
            if (!resolve_src(s1, c, b)) return false;
            if (op == gpu::shader::Op::kMul) {
                if (!to_temp(b, b)) return false;
            }
            if (!resolve_dst(d, c, d.sat, dst, to_internal)) return false;
            uint8_t ins[16];
            uint32_t n = 0;
            switch (op) {
            case gpu::shader::Op::kMax: n = enc_max(ins, dst, a, b); break;
            case gpu::shader::Op::kMin: n = enc_min(ins, dst, a, b); break;
            case gpu::shader::Op::kMul: n = enc_mul(ins, dst, a, b); break;
            default: fail("unsupported op"); return false;
            }
            if (!emit(ins, n)) return false;
            if (!finish_dst(d, c, d.sat, dst, to_internal)) return false;
        }
        return true;
    }

    bool emit_ternary(gpu::shader::Op op, const gpu::shader::Dst& d,
                      const gpu::shader::Src& s0, const gpu::shader::Src& s1,
                      const gpu::shader::Src& s2) {
        for (uint32_t c = 0; c < 4u; ++c) {
            if (!(d.mask & (1u << c))) continue;
            Reg a{}, b{}, cc{}, dst{};
            bool to_internal = false;
            if (!resolve_src(s0, c, a) || !resolve_src(s1, c, b)) return false;
            if (op == gpu::shader::Op::kMad && !resolve_src(s2, c, cc)) return false;
            if (!to_temp(a, a) || !to_temp(b, b)) return false;
            if (op == gpu::shader::Op::kMad && !to_temp(cc, cc)) return false;
            if (!resolve_dst(d, c, d.sat, dst, to_internal)) return false;
            uint8_t ins[16];
            uint32_t n = 0;
            if (op == gpu::shader::Op::kAdd) {
                // Add is lowered to FMA(a, 1.0, b).
                Reg one{};
                if (!to_temp(const_reg(kConstOne), one)) return false;
                n = enc_fma(ins, dst, a, one, b);
                if (!emit(ins, n)) return false;
                if (!finish_dst(d, c, d.sat, dst, to_internal)) return false;
            } else if (op == gpu::shader::Op::kMad) {
                n = enc_fma(ins, dst, a, b, cc);
                if (!emit(ins, n)) return false;
                if (!finish_dst(d, c, d.sat, dst, to_internal)) return false;
            } else {
                fail("unsupported ternary op");
                return false;
            }
        }
        return true;
    }

    bool run() {
        if (ir.stage != gpu::shader::Stage::kFragment) {
            fail("not a fragment shader");
            return false;
        }
        if (ir.outputs.size() != 1u || ir.outputs[0].sem != gpu::shader::Sem::kColor ||
            ir.outputs[0].index != 0u || ir.outputs[0].mask != 0xfu) {
            fail("fragment output must be kColor0 vec4");
            return false;
        }
        if (ir.inputs.size() > 4u) {
            fail("unsupported number of fragment inputs");
            return false;
        }
        out.input_count = static_cast<uint32_t>(ir.inputs.size());
        if (!ir.arrays.empty() || !ir.sbufs.empty() || !ir.images.empty() || !ir.samplers.empty()) {
            fail("unsupported shader resources");
            return false;
        }
        if (ir.temps > kMaxIrTemps) {
            fail("too many IR temps");
            return false;
        }
        out.input_index = 0u;
        for (const auto& ins : ir.code) {
            if (failed) break;
            switch (ins.op) {
            case gpu::shader::Op::kNop:
            case gpu::shader::Op::kRet:
                continue;
            case gpu::shader::Op::kMov:
                if (!emit_mov(ins.dst, ins.src[0])) return false;
                break;
            case gpu::shader::Op::kMax:
            case gpu::shader::Op::kMin:
            case gpu::shader::Op::kMul:
                if (!emit_unary_binary(ins.op, ins.dst, ins.src[0], ins.src[1])) return false;
                break;
            case gpu::shader::Op::kMad:
            case gpu::shader::Op::kAdd:
                if (!emit_ternary(ins.op, ins.dst, ins.src[0], ins.src[1], ins.src[2])) return false;
                break;
            default:
                fail("unsupported shader op");
                return false;
            }
        }
        if (failed) return false;
        if (out_written != 0xfu) {
            fail("fragment output components not all written");
            return false;
        }
        // Output components live in the consecutive scalar temps r0..r3;
        // pack.u8888 packs four consecutive scalar registers (repeat 4).
        const uint8_t pack_t = alloc_temp();
        if (pack_t == 0xffu) return false;
        uint8_t ins[16];
        uint32_t n = enc_pack_u8888(ins, temp(pack_t), temp(0u));
        if (!emit(ins, n)) return false;
        n = enc_mov(ins, pixout(0u), temp(pack_t), true);
        if (!emit(ins, n)) return false;
        n = enc_end_frag(ins);
        if (!emit(ins, n)) return false;
        // Pad to a 16-byte boundary with 0xff.
        while (out.bytes & 15u) {
            if (out.bytes >= FragProgram::kMaxBytes) {
                fail("fragment code too large");
                return false;
            }
            out.code[out.bytes++] = 0xffu;
        }
        out.temps = next_temp;
        return true;
    }
};

} // namespace

bool compile_fragment(const gpu::shader::Module& ir, FragProgram& out, bool perspective) {
    out = {};
    out.perspective = perspective;
    Compiler c{ir, out};
    c.init();
    return c.run();
}

} // namespace pvr::rogue::usc
