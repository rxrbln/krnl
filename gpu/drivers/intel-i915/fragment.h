// A bounded straight-line fragment program for Intel Gen3. No GL extension implied.
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "drivers/intel-i915/state.h"
#include "core/shader/ir.h"

namespace fb::i915 {

// The caller supplies validated fragment IR. Only one interpolated vec4 per active
// 2D sampler, diffuse colour and constant buffer zero are available. Emit into
// the local draw state, never the ring, until the whole program is accepted.
inline bool lower_fragment(Commands& c, uint32_t units, const gpu::shader::Module& m,
                           const float (*constants)[4], uint32_t count) {
    namespace s = gpu::shader;
    if (m.stage != s::Stage::kFragment || m.temps > 12 || units >> kUnits ||
        count > kConsts || (count && !constants) || m.outputs.size() != 1 ||
        m.outputs[0].sem != s::Sem::kColor || m.outputs[0].index || m.outputs[0].mask != 15 ||
        m.code.empty() || m.code.size() > 64 || c.n > 8 + 16 + 16 + 2 * (2 + 3 * kUnits)) return false;
    if (count) {
        c.put(0x7d060000u | count * 4u), c.put((1u << count) - 1u);
        for (uint32_t i = 0; i < count; ++i)
            for (unsigned j = 0; j < 4; ++j) c.put(fm::bits(constants[i][j]));
    }
    c.close(kConstants);
    Program p(c);
    p.declare(kRegT, kTDiffuse, kXyzw << 10);
    for (uint32_t i = 0; i < kUnits; ++i) {
        if (!(units >> i & 1u)) continue;
        p.declare(kRegT, i, kXyzw << 10);
        p.declare(kRegS, i, 0);
    }
    uint32_t written[12]{}, dependent = 0, textures = 0;
    bool result = false;
    for (const auto& ins : m.code) {
        const auto& d = ins.dst;
        const bool output = d.file == s::File::kOutput;
        if (result || d.rel != s::kNoRel || !d.mask || d.mask > 15) return false;
        if (output) {
            if (d.index || d.mask != 15) return false;
        } else if (d.file != s::File::kTemp || d.index >= m.temps) return false;
        Op op;
        unsigned n;
        switch (ins.op) {
        case s::Op::kMov: op = kMov; n = 1; break;
        case s::Op::kAdd: op = kAdd; n = 2; break;
        case s::Op::kMul: op = kMul; n = 2; break;
        case s::Op::kMad: op = kMad; n = 3; break;
        case s::Op::kDp3: op = kDp3; n = 2; break;
        case s::Op::kTex: op = kTexld; n = 1; break;
        default: return false;
        }
        Src a[3]{};
        uint32_t constant = ~0u;
        for (unsigned j = 0; j < n; ++j) {
            const auto& in = ins.src[j];
            if (in.rel != s::kNoRel || in.abs || in.buf) return false;
            if (in.file == s::File::kConst) {
                if (in.index >= count || (constant != ~0u && in.index != constant)) return false;
                constant = in.index;
                a[j] = {kRegC, in.index};
            } else if (in.file == s::File::kInput && in.index < m.inputs.size()) {
                const auto& io = m.inputs[in.index];
                if (io.sem == s::Sem::kColor && !io.index) a[j] = {kRegT, kTDiffuse};
                else if (io.sem == s::Sem::kTexCoord && io.index < kUnits && (units >> io.index & 1u))
                    a[j] = {kRegT, io.index};
                else return false;
            } else if (in.file == s::File::kTemp && in.index < m.temps) {
                a[j] = {kRegR, in.index};
                const uint32_t read = op == kDp3 ? 7 : op == kTexld ? 3 : d.mask;
                for (unsigned k = 0; k < 4; ++k)
                    if ((read >> k & 1u) && !(written[in.index] >> s::swz_comp(in.swizzle, k) & 1u)) return false;
            } else return false;
            a[j] = a[j].swizzle(s::swz_comp(in.swizzle, 0), s::swz_comp(in.swizzle, 1),
                                s::swz_comp(in.swizzle, 2), s::swz_comp(in.swizzle, 3));
            if (in.neg) a[j] = -a[j];
        }
        if (op == kTexld) {
            if (output || d.mask != 15 || d.sat || ins.unit >= kUnits || !(units >> ins.unit & 1u) ||
                ins.target != s::TexTarget::k2D || s::has_tex_offset(ins) || a[0].sel != 0x0123 ||
                (a[0].type == kRegT ? a[0].nr >= kUnits : a[0].type != kRegR || ++dependent > 3) ||
                ++textures > 32) return false;
            p.inst(kTexld << 24 | kRegR << 19 | d.index << 14 | ins.unit, a[0].type << 24 | a[0].nr << 17, 0);
        } else {
            p.op(op, d.index, d.mask, d.sat, a[0], a[1], a[2]);
            if (output) c.dw[p.last] |= kRegOut << 19, result = true;
        }
        if (!output) written[d.index] |= d.mask;
    }
    if (!result) return false;
    p.finish();
    c.close(kProgram);
    return true;
}

} // namespace fb::i915
