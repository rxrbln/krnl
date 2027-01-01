// Read draw-invariant shader operands from the host-addressed pipe.
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "abi/endian.h"
#include "core/pipe.h"
#include "core/shader/specialize.h"

namespace gpu::pipe {

// Specializations are for this draw only. Check the complete vertex range,
// including indices and base vertex. Never infer a constant from one primitive.
struct DrawConstant {
    const State& st;
    const Draw& draw;
    // Optional retry boundary for independent triangle lists. Never
    // suggest splitting a primitive, a restart group or a primitive ID.
    unsigned* split = nullptr;

    static bool mapped(const Mem& m) {
        return m.vram && m.vram <= UINTPTR_MAX && m.size <= UINTPTR_MAX - m.vram;
    }

    bool operator()(const shader::Src& src, unsigned lane, uint32_t& value) const {
        if (lane >= 4 || src.rel != shader::kNoRel) return false;
        if (src.file == shader::File::kConst) {
            if (src.buf >= kMaxCbufs) return false;
            const auto& cb = st.cb[kStageFs][src.buf];
            if (!cb.cpu && !mapped(cb.mem)) return false;
            const uint64_t size = cb.cpu || (cb.bytes && cb.bytes < cb.mem.size) ? cb.bytes : cb.mem.size;
            const uint64_t off = uint64_t(src.index) * 16 + lane * 4;
            if (off + 4 > size) return false;
            const auto* p = cb.cpu ? cb.cpu : reinterpret_cast<const uint8_t*>(uintptr_t(cb.mem.vram));
            value = abi::rd_le32(p + off);
            return true;
        }
        unsigned location, component;
        if (src.file != shader::File::kInput || !st.fs_ir || !st.vs_ir || st.gs_ir || st.tes_ir ||
            src.index >= st.fs_ir->inputs.size() || draw.instances != 1 || draw.count > UINT16_MAX ||
            !shader::flat_attribute(*st.vs_ir, st.fs_ir->inputs[src.index], lane, location, component)) return false;
        const Attrib* attr = nullptr;
        if (st.nattrib > kMaxAttribs) return false;
        for (unsigned i = 0; i < st.nattrib; ++i) {
            if (st.attrib[i].location != location) continue;
            if (attr) return false;
            attr = &st.attrib[i];
        }
        if (!attr || attr->slot >= kMaxVertexBuffers || component ||
            (attr->fmt != PipeFmt::kR32Uint && attr->fmt != PipeFmt::kR32Sint)) return false;
        const auto& vb = st.vb[attr->slot];
        const auto& ib = st.ib;
        const auto width = ib.index_bytes;
        if (!mapped(vb.mem) || vb.divisor) return false;
        if (draw.indexed && (!mapped(ib.mem) || (width != 1 && width != 2 && width != 4) ||
                             (uint64_t(draw.first) + draw.count) * width > ib.mem.size)) return false;
        bool found = false, restarted = false;
        for (unsigned i = 0; i < draw.count; ++i) {
            uint32_t id = draw.first + i;
            if (draw.indexed) {
                const auto* p = reinterpret_cast<const uint8_t*>(uintptr_t(ib.mem.vram)) + (uint64_t(draw.first) + i) * width;
                const uint32_t raw = width == 1 ? *p : width == 2 ? abi::rd_le16(p) : abi::rd_le32(p);
                if (ib.restart && raw == ib.restart_index) { restarted = true; continue; }
                id = raw + uint32_t(draw.base_vertex);
            }
            const uint64_t off = attr->offset + uint64_t(id) * vb.stride;
            if (off > vb.mem.size || vb.mem.size - off < 4) return false;
            const auto bits = abi::rd_le32(reinterpret_cast<const uint8_t*>(uintptr_t(vb.mem.vram)) + off);
            if (found && bits != value) {
                if (split && !restarted && i >= 3 && !(i % 3) && draw.prim == abi::PipePrim::kTriangles &&
                    draw.first <= UINT32_MAX - draw.count) {
                    for (const auto& input : st.fs_ir->inputs)
                        if (input.sem == shader::Sem::kPrimitiveId) return false;
                    *split = i;
                }
                return false;
            }
            found = true;
            value = bits;
        }
        return found;
    }

    // Inspect the exact FP32 operand for each written lane. A cached
    // shader must never assume that a later draw has the same exponent.
    bool unit_exponent(const shader::Src& s, unsigned mask) const {
        using namespace shader;
        if (s.file != File::kConst || s.neg || s.abs) return false;
        for (unsigned k = 0; k < 4; ++k) {
            if (!(mask & (1u << k))) continue;
            uint32_t bits;
            if (!(*this)(s, swz_comp(s.swizzle, k), bits) || bits != 0x3f800000u) return false;
        }
        return true;
    }
};

// Only an unsigned normalized sample without a border is guaranteed
// nonnegative. Keep signed zero and non-finite inputs observable.
inline bool unsigned_sample(const TexBinding& binding) {
    const auto& t = binding.tex;
    const auto& s = binding.samp;
    if ((t.fmt != PipeFmt::kR8G8B8A8Unorm && t.fmt != PipeFmt::kB8G8R8A8Unorm) ||
        t.target != abi::PipeTexTarget::k2D || t.samples != 1 || s.unnormalized ||
        s.compare != abi::kPipeNone) return false;
    for (unsigned k = 0; k < 2; ++k)
        if (s.wrap[k] != abi::PipeWrap::kRepeat && s.wrap[k] != abi::PipeWrap::kClampToEdge) return false;
    return true;
}

// A zero-weight texture can leave a uniform move and an accumulator
// add in every fragment. Remove the add only if the existing sum is
// known nonnegative (+0 added to -0 would change the sign).
inline void simplify_fragment_math(shader::Module& m, DrawConstant read) {
    using namespace shader;
    if (m.temps > 32) return;
    uint32_t nonnegative = 0, sample = 0, zero = 0;
    bool changed = false;
    auto plain = [](const Src& s) { return s.file == File::kTemp && !s.neg && !s.abs && s.swizzle == kSwzId; };
    for (auto& i : m.code) {
        const auto& d = i.dst;
        const auto& a = i.src[0];
        const auto& b = i.src[1];
        if (i.op == Op::kPow && !i.exact && read.unit_exponent(b, d.mask)) {
            bool identity = !d.sat && !a.abs && !a.neg && a.file == d.file && a.index == d.index;
            for (unsigned c = 0; c < 4; ++c)
                if (d.mask & (1u << c)) identity &= swz_comp(a.swizzle, c) == c;
            if (identity) {
                i = {};
                continue;
            }
            i.op = Op::kMov;
            i.src[1] = {};
        }
        if (d.file != File::kTemp) continue;
        const uint32_t bit = 1u << d.index;
        bool positive = false, clear = false, normalized = false;
        if (d.mask == kMaskAll) {
            if (i.op == Op::kTex && i.unit < kMaxUnits)
                normalized = positive = unsigned_sample(read.st.tex[kStageFs][i.unit]);
            if (i.op == Op::kMul && a.file == File::kTemp && !a.neg &&
                (sample & (1u << a.index)) && b.file == File::kConst && !b.neg && !b.abs) {
                positive = true;
                for (unsigned k = 0; k < 4; ++k) {
                    uint32_t bits;
                    if (!read(b, swz_comp(b.swizzle, k), bits) || bits > 0x477fe000u /* FP16 max */) positive = false;
                }
            }
            if (i.op == Op::kAdd && plain(a) && plain(b) && (nonnegative & (1u << a.index)) &&
                (nonnegative & (1u << b.index))) {
                positive = true;
                if (!d.sat && a.index == d.index && (zero & (1u << b.index))) {
                    i = {};
                    changed = true;
                    continue;
                }
            }
            if (i.op == Op::kMov && a.file == File::kConst && !a.neg && !a.abs) {
                clear = true;
                for (unsigned k = 0; k < 4; ++k) {
                    uint32_t bits;
                    if (!read(a, swz_comp(a.swizzle, k), bits) || bits) clear = false;
                }
                positive = clear;
            }
        }
        sample = (sample & ~bit) | (normalized ? bit : 0);
        zero = (zero & ~bit) | (clear ? bit : 0);
        nonnegative = (nonnegative & ~bit) | (positive ? bit : 0);
    }
    if (!changed) return;
    uint32_t live = 0;
    for (size_t pc = m.code.size(); pc--;) {
        auto& i = m.code[pc];
        if (i.dst.file == File::kTemp && i.dst.mask == kMaskAll) {
            const uint32_t bit = 1u << i.dst.index;
            if (i.op == Op::kMov && i.src[0].file == File::kConst && !(live & bit)) { i = {}; continue; }
            live &= ~bit;
        }
        for (unsigned k = 0; k < op_info(i.op).srcs; ++k)
            if (i.src[k].file == File::kTemp) live |= 1u << i.src[k].index;
    }
}

// For a straight-line specialized shader, an unsigned normalized sample
// multiplied by a uniform +0 is +0. Preserve signed zero, border colors
// and any texel that has another consumer. No image contents are read.
inline void prune_zero_samples(shader::Module& m, DrawConstant read) {
    using namespace shader;
    if (m.temps > 32) return;
    uint32_t live = 0;
    for (size_t pc = m.code.size(); pc--;) {
        auto& mul = m.code[pc];
        const auto& d = mul.dst;
        if (d.file == File::kTemp && d.mask == kMaskAll) live &= ~(1u << d.index);
        if (pc && mul.op == Op::kMul && d.mask == kMaskAll) {
            auto& tex = m.code[pc - 1];
            auto& a = mul.src[0];
            const auto& b = mul.src[1];
            if (tex.op == Op::kTex && tex.unit < kMaxUnits && tex.dst.file == File::kTemp &&
                tex.dst.mask == kMaskAll && a.file == File::kTemp && a.index == tex.dst.index &&
                !a.neg && !(live & (1u << a.index)) && b.file == File::kConst && !b.neg && !b.abs) {
                bool zero = unsigned_sample(read.st.tex[kStageFs][tex.unit]);
                for (unsigned k = 0; zero && k < 4; ++k) {
                    uint32_t bits;
                    zero = read(b, swz_comp(b.swizzle, k), bits) && !bits;
                }
                if (zero) {
                    tex = {};
                    mul.op = Op::kMov;
                    a = b;
                    mul.src[1] = {};
                }
            }
        }
        for (unsigned k = 0; k < op_info(mul.op).srcs; ++k)
            if (mul.src[k].file == File::kTemp) live |= 1u << mul.src[k].index;
    }
    simplify_fragment_math(m, read);
    size_t n = 0;
    for (const auto& i : m.code)
        if (i.op != Op::kNop) m.code[n++] = i;
    m.code.resize(n);
}

} // namespace gpu::pipe
