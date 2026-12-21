// A bounded straight-line fragment program for Intel Gen3. No GL extension implied.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "drivers/intel-i915/state.h"
#include "core/shader/ir.h"
#include "pnv_profile.h"

namespace fb::i915 {

// Cache only the instruction packet, never constant values or pointers to
// client state. Match the complete inputs read by the translator. Raw
// representation differences (including padding) can only cause a miss.
struct FragmentPacket {
    uint32_t units, temps, count, imm, inputs, code, words;
    unsigned char io[gpu::shader::kMaxIo * sizeof(gpu::shader::Io)];
    unsigned char ir[64 * sizeof(gpu::shader::Inst)];
    uint32_t packet[Commands::kMost];

    bool matches(const gpu::shader::Module& m, uint32_t mask, uint32_t slots) const {
        return words && units == mask && count == slots && temps == m.temps &&
               inputs == m.inputs.size() && code == m.code.size() && imm == m.imm.size() &&
               (!inputs || !__builtin_memcmp(io, &m.inputs[0], inputs * sizeof(m.inputs[0]))) &&
               !__builtin_memcmp(ir, &m.code[0], code * sizeof(m.code[0]));
    }

    void remember(const gpu::shader::Module& m, uint32_t mask, uint32_t slots, const Commands& c) {
        units = mask, temps = m.temps, count = slots, imm = m.imm.size();
        inputs = m.inputs.size(), code = m.code.size();
        if (inputs) __builtin_memcpy(io, &m.inputs[0], inputs * sizeof(m.inputs[0]));
        __builtin_memcpy(ir, &m.code[0], code * sizeof(m.code[0]));
        words = c.n - c.begin(kProgram);
        __builtin_memcpy(packet, c.dw + c.begin(kProgram), words * sizeof(uint32_t));
    }
};

// Single GPU service thread. Cache entries are independent of hardware state.
inline FragmentPacket fragment_cache[4]{};
inline unsigned fragment_next;

// The caller supplies validated fragment IR. Only one interpolated vec4 per active
// 2D sampler, diffuse colour and constant buffer zero are available. Emit into
// the local draw state, never the ring, until the whole program is accepted.
inline bool lower_fragment(Commands& c, uint32_t units, const gpu::shader::Module& m,
                           const float (*constants)[4], uint32_t count, const char** reason = nullptr) {
    namespace s = gpu::shader;
    enum Reject { Limits, Destination, Opcode, Source, Constant, Registers, Texture, Arithmetic };
    auto decline = [&](Reject reject, const char* why) {
        if (pnvtime::s.running) ++pnvtime::s.fp_declines[reject];
        if (reason) *reason = why;
        return false;
    };
    constexpr uint32_t kLogical = 64, kRegisters = (1u << 12) - 1u;
    if (m.stage != s::Stage::kFragment || m.temps > kLogical || units >> kUnits ||
        count > kConsts || (count && !constants) || m.outputs.size() != 1 ||
        m.outputs[0].sem != s::Sem::kColor || m.outputs[0].index || m.outputs[0].mask != 15 ||
        m.code.empty() || m.code.size() > 64 || c.n > 8 + 16 + 16 + 2 * (2 + 3 * kUnits)) return decline(Limits, "draw: fragment limits");

    // Immediate vectors share the same limited upload packet as program constants.
    if (m.imm.size() > 4 * (kConsts - count) || m.imm.size() % 4) return decline(Constant, "draw: fragment constant slots");
    const uint32_t immediates = m.imm.size() / 4;
    const uint32_t slots = count + immediates;
    if (slots) {
        c.put(0x7d060000u | slots * 4u), c.put((1u << slots) - 1u);
        for (uint32_t i = 0; i < count; ++i)
            for (unsigned j = 0; j < 4; ++j) c.put(fm::bits(constants[i][j]));
        for (uint32_t i = 0; i < immediates * 4; ++i) c.put(m.imm[i]);
    }
    c.close(kConstants);
    const bool extended = (pnvtime::options & 4096u) != 0;
    const bool cacheable = extended && m.inputs.size() <= s::kMaxIo;
    if (cacheable) {
        for (const auto& hit : fragment_cache) {
            if (!hit.matches(m, units, count) || hit.words > Commands::kMost - c.n) continue;
            __builtin_memcpy(c.dw + c.n, hit.packet, hit.words * sizeof(uint32_t));
            c.n += hit.words;
            c.close(kProgram);
            if (pnvtime::s.running) {
                ++pnvtime::s.fp_hits;
                pnvtime::s.fp_saved += m.code.size();
            }
            return true;
        }
        if (pnvtime::s.running) ++pnvtime::s.fp_misses;
    }
    // The straight-line subset has no indirect accesses or control flow. Keep a
    // temporary through its final read, including any intervening partial writes.
    uint8_t last[kLogical]{}, reg[kLogical]{}, written[kLogical]{};
    uint32_t occupied = 0;
    for (uint32_t i = 0; i < m.code.size(); ++i) {
        const auto& ins = m.code[i];
        for (unsigned j = 0; j < s::op_info(ins.op).srcs; ++j) {
            const auto& src = ins.src[j];
            if (src.file == s::File::kTemp && src.index < m.temps) last[src.index] = i;
        }
    }
    Program p(c);
    p.declare(kRegT, kTDiffuse, kXyzw << 10);
    for (uint32_t i = 0; i < kUnits; ++i) {
        if (!(units >> i & 1u)) continue;
        p.declare(kRegT, i, kXyzw << 10);
        p.declare(kRegS, i, 0);
    }
    uint32_t dependent = 0, textures = 0;
    uint32_t alu = 0;
    bool result = false;
    for (uint32_t pc = 0; pc < m.code.size(); ++pc) {
        const auto& ins = m.code[pc];
        if (extended && ins.op == s::Op::kNop) continue;
        const auto& d = ins.dst;
        const bool output = d.file == s::File::kOutput;
        if (result || d.rel != s::kNoRel || !d.mask || d.mask > 15) return decline(Destination, "draw: fragment destination");
        if (output) {
            if (d.index || d.mask != 15) return decline(Destination, "draw: fragment output");
        } else if (d.file != s::File::kTemp || d.index >= m.temps) return decline(Destination, "draw: fragment temporary");
        constexpr Op dp4 = static_cast<Op>(7);
        const bool texture = ins.op == s::Op::kTex || ins.op == s::Op::kTxp;
        Op op;
        unsigned n;
        switch (ins.op) {
        case s::Op::kMov: op = kMov; n = 1; break;
        case s::Op::kAdd: op = kAdd; n = 2; break;
        case s::Op::kMul: op = kMul; n = 2; break;
        case s::Op::kMad: op = kMad; n = 3; break;
        case s::Op::kDp2:
        case s::Op::kDp3: op = kDp3; n = 2; break;
        case s::Op::kDp4: op = dp4; n = 2; break;
        case s::Op::kTxp: op = kTexldp; n = 1; break;
        case s::Op::kTex: op = kTexld; n = 1; break;
        default: return decline(Opcode, "draw: fragment opcode");
        }
        Src a[3]{};
        for (unsigned j = 0; j < n; ++j) {
            const auto& in = ins.src[j];
            if (in.rel != s::kNoRel || in.abs || in.buf) return decline(Source, "draw: fragment source modifier");
            if (in.file == s::File::kConst || in.file == s::File::kImm) {
                const bool imm = in.file == s::File::kImm;
                if (in.index >= (imm ? immediates : count)) return decline(Constant, "draw: fragment constant index");
                const uint32_t slot = in.index + (imm ? count : 0);
                a[j] = {kRegC, slot};
            } else if (in.file == s::File::kInput && in.index < m.inputs.size()) {
                const auto& io = m.inputs[in.index];
                if (io.sem == s::Sem::kColor && !io.index) a[j] = {kRegT, kTDiffuse};
                else if (io.sem == s::Sem::kTexCoord && io.index < kUnits && (units >> io.index & 1u))
                    a[j] = {kRegT, io.index};
                else return decline(Source, "draw: fragment varying");
            } else if (in.file == s::File::kTemp && in.index < m.temps) {
                a[j] = {kRegR, reg[in.index]};
                const uint32_t read = ins.op == s::Op::kDp2 ? 3 : op == kDp3 ? 7 : op == dp4 ? 15 :
                                      op == kTexldp ? 11 : op == kTexld ? 3 : d.mask;
                for (unsigned k = 0; k < 4; ++k)
                    if ((read >> k & 1u) && !(written[in.index] >> s::swz_comp(in.swizzle, k) & 1u)) return decline(Source, "draw: fragment unwritten lanes");
            } else return decline(Source, "draw: fragment source");
            a[j] = a[j].swizzle(s::swz_comp(in.swizzle, 0), s::swz_comp(in.swizzle, 1),
                                s::swz_comp(in.swizzle, 2), s::swz_comp(in.swizzle, 3));
            if (in.neg) a[j] = -a[j];
        }
        if (ins.op == s::Op::kDp2) {
            for (unsigned j = 0; j < 2; ++j) a[j] = a[j].swizzle(0, 1, kZero, kZero);
        }
        if (!output && !written[d.index]) {
            const uint32_t free = ~occupied & kRegisters;
            if (!free) return decline(Registers, "draw: fragment register pressure");
            reg[d.index] = __builtin_ctz(free);
            occupied |= 1u << reg[d.index];
        }
        const uint32_t dst = output ? 0 : reg[d.index];
        if (texture) {
            const bool move = output || d.mask != 15 || d.sat;
            if ((!extended && move) || ins.unit >= kUnits || !(units >> ins.unit & 1u) ||
                ins.target != s::TexTarget::k2D || s::has_tex_offset(ins) || a[0].sel != 0x0123 ||
                (a[0].type == kRegT ? a[0].nr >= kUnits : a[0].type != kRegR || ++dependent > 3) ||
                ++textures > 32) return decline(Texture, "draw: fragment texture");
            // TEX writes all lanes of an R register. Preserve the other lanes
            // of partial destinations and route direct outputs through MOV.
            const uint32_t scratch = kRegisters & ~occupied;
            if (move && !scratch) return decline(Registers, "draw: fragment texture scratch");
            const uint32_t sample = move ? __builtin_ctz(scratch) : dst;
            p.inst(op << 24 | kRegR << 19 | sample << 14 | ins.unit, a[0].type << 24 | a[0].nr << 17, 0);
            if (move) {
                if (++alu > 64) return decline(Arithmetic, "draw: fragment arithmetic limit");
                p.op(kMov, dst, d.mask, d.sat, {kRegR, sample});
                if (output) c.dw[p.last] |= kRegOut << 19, result = true;
            }
        } else {
            // Forward an identity MOV of a complete ALU result to oC.
            // Do not fold a texture write, a partial write or a swizzle.
            if (extended && output && op == kMov && !d.sat && a[0].type == kRegR && a[0].sel == 0x0123) {
                const auto prev = c.dw[p.last];
                constexpr uint32_t mask = 7u << 19 | 31u << 14 | kXyzw << 10;
                if ((prev >> 24) < kTexld && (prev & mask) == (kRegR << 19 | a[0].nr << 14 | kXyzw << 10)) {
                    c.dw[p.last] = (prev & ~mask) | (kRegOut << 19) | (kXyzw << 10);
                    result = true;
                    continue;
                }
            }
            // A Gen3 instruction can access only one distinct constant register.
            // Stage extra operands, preserving their swizzles and signs.
            uint32_t constant = ~0u, scratch = kRegisters & ~occupied;
            for (unsigned j = 0; j < n; ++j) {
                if (a[j].type != kRegC) continue;
                if (constant == ~0u) constant = a[j].nr;
                if (constant == a[j].nr) continue;
                if (!scratch) return decline(Registers, "draw: fragment scratch registers");
                if (++alu > 64) return decline(Arithmetic, "draw: fragment arithmetic limit");
                const uint32_t r = __builtin_ctz(scratch);
                scratch &= scratch - 1;
                p.op(kMov, r, kXyzw, false, a[j]);
                a[j] = {kRegR, r};
            }
            if (++alu > 64) return decline(Arithmetic, "draw: fragment arithmetic limit");
            p.op(op, dst, d.mask, d.sat, a[0], a[1], a[2]);
            if (output) c.dw[p.last] |= kRegOut << 19, result = true;
        }
        if (!output) written[d.index] |= d.mask;
        auto release = [&](uint32_t i) {
            if (last[i] <= pc) {
                occupied &= ~(1u << reg[i]);
                written[i] = 0;
            }
        };
        for (unsigned j = 0; j < n; ++j)
            if (ins.src[j].file == s::File::kTemp) release(ins.src[j].index);
        if (!output) release(d.index);
    }
    if (!result) return decline(Destination, "draw: fragment missing result");
    p.finish();
    c.close(kProgram);
    if (cacheable) fragment_cache[fragment_next++ % 4].remember(m, units, count, c);
    return true;
}

} // namespace fb::i915
