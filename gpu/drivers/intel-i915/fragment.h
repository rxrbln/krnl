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

// ============================================================================
// Full Programmable Gen3 96-bit Pixel Shader ISA Compiler (pipe_shader_create)
// ============================================================================

struct PipeFragment {
    static constexpr uint32_t kMaxProgramDwords = 1u + 3u * (27u + 32u + 64u);
    static constexpr uint32_t kMaxVaryings = 4u; // matches gpu::sw::kMaxRasterInputs

    uint32_t program[kMaxProgramDwords]{};
    uint32_t program_words = 0;
    uint32_t const_slots = 0;
    uint32_t imm_slots = 0;
    uint32_t imm[kMaxPipeConsts * 4u]{};
    uint32_t tex_mask = 0;
    abi::PipeTexTarget tex_target[kMaxPipeUnits]{};
    uint32_t varying_count = 0;
    uint8_t varying_input[kMaxVaryings]{};
    bool varying_flat[kMaxVaryings]{};
    bool varying_np[kMaxVaryings]{};
    bool writes_color = false;
    bool writes_depth = false;
    bool uses_kill = false;
    uint32_t alu_count = 0;
    uint32_t tex_count = 0;
    uint32_t dcl_count = 0;
};

inline bool compile_pipe_fragment(const gpu::shader::Module& m, PipeFragment& out, const char** reason = nullptr) {
    namespace s = gpu::shader;
    auto fail = [&](const char* why) {
        if (reason) *reason = why;
        return false;
    };

    out = PipeFragment{};
    if (m.stage != s::Stage::kFragment) return fail("i915: not a fragment shader");
    if (m.code.empty() || m.code.size() > 256u) return fail("i915: fragment instruction count");
    if (m.temps > 64u) return fail("i915: fragment temps");
    if (!m.sbufs.empty() || !m.images.empty()) return fail("i915: storage buffers/images unsupported");

    // Validate outputs: optional color[0] and/or depth
    int32_t color_out_idx = -1, depth_out_idx = -1;
    for (uint32_t i = 0; i < m.outputs.size(); ++i) {
        const auto& io = m.outputs[i];
        if (io.sem == s::Sem::kColor && io.index == 0u) {
            if (color_out_idx >= 0) return fail("i915: duplicate color output");
            color_out_idx = static_cast<int32_t>(i);
        } else if (io.sem == s::Sem::kDepth && io.index == 0u) {
            if (depth_out_idx >= 0) return fail("i915: duplicate depth output");
            depth_out_idx = static_cast<int32_t>(i);
        } else {
            return fail("i915: unsupported fragment output");
        }
    }
    if (color_out_idx < 0 && depth_out_idx < 0) return fail("i915: missing fragment output");

    // Validate inputs: up to 4 varyings mapped to T0..T3 (full float4 precision)
    uint8_t input_to_t[s::kMaxIo]{};
    if (m.inputs.size() > PipeFragment::kMaxVaryings) return fail("i915: too many fragment varyings");
    for (uint32_t i = 0; i < m.inputs.size(); ++i) {
        const auto& io = m.inputs[i];
        if (io.sem == s::Sem::kFragCoord || io.sem == s::Sem::kFrontFace || io.sem == s::Sem::kPointCoord ||
            io.sem == s::Sem::kSampleId || io.sem == s::Sem::kSamplePos || io.sem == s::Sem::kLayer ||
            io.sem == s::Sem::kViewport) {
            return fail("i915: unsupported fragment system value");
        }
        input_to_t[i] = static_cast<uint8_t>(out.varying_count);
        out.varying_input[out.varying_count] = static_cast<uint8_t>(i);
        out.varying_flat[out.varying_count] = (io.interp == s::Interp::kFlat);
        out.varying_np[out.varying_count] = (io.interp == s::Interp::kNoPerspective);
        ++out.varying_count;
    }

    // Pre-scan IR for constants, samplers, temp liveness, and unsupported control flow
    uint32_t last_use[64]{};
    uint32_t max_const = 0;
    bool has_const = false;
    for (uint32_t pc = 0; pc < m.code.size(); ++pc) {
        const auto& ins = m.code[pc];
        if (ins.op == s::Op::kIf || ins.op == s::Op::kElse || ins.op == s::Op::kEndIf ||
            ins.op == s::Op::kLoop || ins.op == s::Op::kEndLoop || ins.op == s::Op::kBreak ||
            ins.op == s::Op::kCont) {
            return fail("i915: control flow unsupported");
        }
        if (ins.op == s::Op::kRet && pc + 1u != m.code.size()) return fail("i915: early return unsupported");
        const uint32_t nsrcs = s::op_info(ins.op).srcs;
        for (uint32_t j = 0; j < nsrcs; ++j) {
            const auto& in = ins.src[j];
            if (in.file == s::File::kNone) continue;
            if (in.rel != s::kNoRel) return fail("i915: indirect source unsupported");
            if (in.file == s::File::kConst) {
                if (in.buf != 0u) return fail("i915: non-zero UBO unsupported");
                if (!has_const || in.index > max_const) max_const = in.index;
                has_const = true;
            } else if (in.file == s::File::kTemp && in.index < m.temps) {
                last_use[in.index] = pc;
            }
        }
        if (ins.op == s::Op::kTex || ins.op == s::Op::kTxp || ins.op == s::Op::kTxb) {
            if (ins.unit >= kMaxPipeUnits) return fail("i915: sampler unit out of range");
            if (s::has_tex_offset(ins)) return fail("i915: tex offset unsupported");
            abi::PipeTexTarget tgt = abi::PipeTexTarget::k2D;
            switch (ins.target) {
            case s::TexTarget::k1D: tgt = abi::PipeTexTarget::k1D; break;
            case s::TexTarget::k2D: tgt = abi::PipeTexTarget::k2D; break;
            case s::TexTarget::k3D: tgt = abi::PipeTexTarget::k3D; break;
            case s::TexTarget::kCube: tgt = abi::PipeTexTarget::kCube; break;
            case s::TexTarget::kRect: tgt = abi::PipeTexTarget::kRect; break;
            default: return fail("i915: unsupported texture target");
            }
            if ((out.tex_mask & (1u << ins.unit)) && out.tex_target[ins.unit] != tgt)
                return fail("i915: conflicting sampler target");
            out.tex_mask |= 1u << ins.unit;
            out.tex_target[ins.unit] = tgt;
        }
    }

    if (m.imm.size() % 4u != 0u) return fail("i915: unaligned immediates");
    out.const_slots = has_const ? (max_const + 1u) : 0u;
    out.imm_slots = static_cast<uint32_t>(m.imm.size() / 4u);
    if (out.const_slots + out.imm_slots > kMaxPipeConsts) return fail("i915: >32 constant vec4s");
    for (uint32_t i = 0; i < out.imm_slots * 4u; ++i) out.imm[i] = m.imm[i];

    Commands cmd;
    Program p(cmd);

    // Emit declarations: varyings T0..T3 and samplers S0..S7
    for (uint32_t i = 0; i < out.varying_count; ++i) {
        p.declare(kRegT, i, kXyzw << 10);
        ++out.dcl_count;
    }
    for (uint32_t u = 0; u < kMaxPipeUnits; ++u) {
        if (!(out.tex_mask & (1u << u))) continue;
        const auto tgt = out.tex_target[u];
        const uint32_t stype = (tgt == abi::PipeTexTarget::kCube) ? (1u << 22)
                             : (tgt == abi::PipeTexTarget::k3D) ? (2u << 22) : 0u;
        p.declare(kRegS, u, stype);
        ++out.dcl_count;
    }
    if (out.dcl_count > 27u) return fail("i915: >27 declarations");

    // Register allocator over preserved R0..R11 (12 registers)
    constexpr uint32_t kAllR = (1u << 12) - 1u;
    uint32_t occupied = 0;
    uint8_t temp_reg[64]{};
    uint8_t temp_written[64]{};

    auto alloc_r = [&](uint32_t& r_out) -> bool {
        const uint32_t avail = kAllR & ~occupied;
        if (!avail) return false;
        r_out = static_cast<uint32_t>(__builtin_ctz(avail));
        occupied |= 1u << r_out;
        return true;
    };

    // Reserve dedicated R registers for color and/or depth outputs (handles partial writes cleanly)
    uint32_t color_r = 0, depth_r = 0;
    uint8_t color_written = 0, depth_written = 0;
    if (color_out_idx >= 0) {
        if (!alloc_r(color_r)) return fail("i915: register pressure");
    }
    if (depth_out_idx >= 0) {
        if (!alloc_r(depth_r)) return fail("i915: register pressure");
    }

    uint32_t dependent_depth = 0;
    const char* err = nullptr;

    auto emit_arith = [&](Op op, RegType dt, uint32_t dst, uint32_t mask, bool sat,
                          Src a, Src b, Src c, uint32_t nsrcs, uint32_t u_used) -> bool {
        // Stage extra distinct constant registers into U scratch registers (U0..U2)
        Src s_arr[3] = {a, b, c};
        uint32_t first_c = ~0u;
        for (uint32_t j = 0; j < nsrcs; ++j) {
            if (s_arr[j].type != kRegC) continue;
            if (first_c == ~0u) first_c = s_arr[j].nr;
            else if (first_c != s_arr[j].nr) {
                if (u_used >= 3u) return err = "i915: scratch register pressure", false;
                if (++out.alu_count > 64u) return err = "i915: >64 ALU instructions", false;
                const uint32_t u = u_used++;
                p.op_dst(kMov, kRegU, u, kXyzw, false, s_arr[j]);
                s_arr[j] = {kRegU, u, 0x0123};
            }
        }
        if (++out.alu_count > 64u) return err = "i915: >64 ALU instructions", false;
        p.op_dst(op, dt, dst, mask, sat, s_arr[0], s_arr[1], s_arr[2]);
        return true;
    };

    auto lower_src = [&](const s::Src& in, Src& out_s, uint32_t& u_used) -> bool {
        if (in.rel != s::kNoRel || in.buf != 0u) return err = "i915: unsupported source modifier", false;
        if (in.file == s::File::kConst) {
            out_s = {kRegC, in.index};
        } else if (in.file == s::File::kImm) {
            if (in.index >= out.imm_slots) return err = "i915: immediate index out of range", false;
            out_s = {kRegC, out.const_slots + in.index};
        } else if (in.file == s::File::kInput) {
            if (in.index >= m.inputs.size()) return err = "i915: input index out of range", false;
            out_s = {kRegT, input_to_t[in.index]};
        } else if (in.file == s::File::kTemp) {
            if (in.index >= m.temps || !temp_written[in.index]) return err = "i915: unwritten temp read", false;
            out_s = {kRegR, temp_reg[in.index]};
        } else {
            return err = "i915: unsupported source file", false;
        }
        out_s = out_s.swizzle(s::swz_comp(in.swizzle, 0), s::swz_comp(in.swizzle, 1),
                              s::swz_comp(in.swizzle, 2), s::swz_comp(in.swizzle, 3));
        if (in.abs) {
            if (u_used >= 3u) return err = "i915: scratch pressure for abs", false;
            const uint32_t u = u_used++;
            if (!emit_arith(kMax, kRegU, u, kXyzw, false, out_s, -out_s, {kRegR, 0}, 2u, u_used)) return false;
            out_s = {kRegU, u, 0x0123};
        }
        if (in.neg) out_s = -out_s;
        return true;
    };

    // Emit a scalar-replicated Gen3 op (RCP, RSQ, EXP, LOG) for each lane in dst_mask.
    auto emit_scalar_op = [&](Op op, RegType dt, uint32_t dst, uint32_t mask, bool sat, const Src& src0, uint32_t u_used) -> bool {
        // Fast path: if all active lanes pick the same swizzle component, one instruction suffices
        uint32_t first_sel = ~0u;
        bool uniform = true;
        for (uint32_t c = 0; c < 4u; ++c) {
            if (!(mask & (1u << c))) continue;
            const uint32_t sel_c = (src0.sel >> (12u - 4u * c)) & 15u;
            if (first_sel == ~0u) first_sel = sel_c;
            else if (first_sel != sel_c) uniform = false;
        }
        if (uniform) {
            const uint32_t rep = (first_sel << 12) | (first_sel << 8) | (first_sel << 4) | first_sel;
            return emit_arith(op, dt, dst, mask, sat, {src0.type, src0.nr, rep}, {kRegR, 0}, {kRegR, 0}, 1u, u_used);
        }
        for (uint32_t c = 0; c < 4u; ++c) {
            if (!(mask & (1u << c))) continue;
            const uint32_t sel_c = (src0.sel >> (12u - 4u * c)) & 15u;
            const uint32_t rep = (sel_c << 12) | (sel_c << 8) | (sel_c << 4) | sel_c;
            if (!emit_arith(op, dt, dst, 1u << c, sat, {src0.type, src0.nr, rep}, {kRegR, 0}, {kRegR, 0}, 1u, u_used))
                return false;
        }
        return true;
    };

    for (uint32_t pc = 0; pc < m.code.size(); ++pc) {
        const auto& ins = m.code[pc];
        if (ins.op == s::Op::kNop || ins.op == s::Op::kRet) continue;

        uint32_t u_used = 0;

        // Handle KILL (discard) — has no destination
        if (ins.op == s::Op::kKill) {
            out.uses_kill = true;
            if (++out.tex_count > 32u) return fail("i915: >32 texture/kill instructions");
            uint32_t r_kill = 0;
            if (!alloc_r(r_kill)) return fail("i915: register pressure for kill");
            if (ins.src[0].file == s::File::kNone) {
                // Always discard: r_kill = (-1, -1, -1, -1)
                const Src neg_one = -Src{kRegR, r_kill, 0x5555};
                if (!emit_arith(kMov, kRegR, r_kill, kXyzw, false, neg_one, {kRegR, 0}, {kRegR, 0}, 1u, u_used)) {
                    return fail(err);
                }
            } else {
                Src cond{};
                if (!lower_src(ins.src[0], cond, u_used)) return fail(err);
                const Src cx = cond.all(0);
                // r_kill = -abs(cond.x) -> < 0 iff cond.x != 0
                if (!emit_arith(kMax, kRegU, 0, kXyzw, false, cx, -cx, {kRegR, 0}, 2u, u_used + 1u)) return fail(err);
                if (!emit_arith(kMov, kRegR, r_kill, kXyzw, false, -Src{kRegU, 0, 0x0000}, {kRegR, 0}, {kRegR, 0}, 1u, u_used + 1u))
                    return fail(err);
            }
            p.texkill(kRegR, r_kill, kRegR, r_kill);
            occupied &= ~(1u << r_kill);
            continue;
        }

        // Resolve destination register
        const auto& d = ins.dst;
        if (d.rel != s::kNoRel || !d.mask || d.mask > 15u) return fail("i915: invalid destination");
        uint32_t dst_r = 0;
        const bool is_out = (d.file == s::File::kOutput);
        if (is_out) {
            if (static_cast<int32_t>(d.index) == color_out_idx) {
                dst_r = color_r;
                color_written |= d.mask;
            } else if (static_cast<int32_t>(d.index) == depth_out_idx) {
                dst_r = depth_r;
                depth_written |= d.mask;
            } else {
                return fail("i915: unknown output index");
            }
        } else if (d.file == s::File::kTemp && d.index < m.temps) {
            if (!temp_written[d.index]) {
                if (!alloc_r(dst_r)) return fail("i915: >12 live temporaries");
                temp_reg[d.index] = static_cast<uint8_t>(dst_r);
            } else {
                dst_r = temp_reg[d.index];
            }
        } else {
            return fail("i915: invalid destination file");
        }

        // Texture sampling: TEX (TEXLD), TXP (TEXLDP), TXB (TEXLDB)
        if (ins.op == s::Op::kTex || ins.op == s::Op::kTxp || ins.op == s::Op::kTxb) {
            if (++out.tex_count > 32u) return fail("i915: >32 texture instructions");
            Src coord{};
            if (!lower_src(ins.src[0], coord, u_used)) return fail(err);

            uint32_t tmp_coord_r = ~0u;
            RegType addr_t = static_cast<RegType>(coord.type);
            uint32_t addr_nr = coord.nr;

            if (ins.op == s::Op::kTxb) {
                Src bias{};
                if (!lower_src(ins.src[1], bias, u_used)) return fail(err);
                if (!alloc_r(tmp_coord_r)) return fail("i915: register pressure for TXB coord");
                if (!emit_arith(kMov, kRegR, tmp_coord_r, kXyz, false, coord, {kRegR, 0}, {kRegR, 0}, 1u, u_used) ||
                    !emit_arith(kMov, kRegR, tmp_coord_r, kW, false, bias.all(0), {kRegR, 0}, {kRegR, 0}, 1u, u_used)) {
                    return fail(err);
                }
                addr_t = kRegR;
                addr_nr = tmp_coord_r;
            } else if ((coord.type != kRegT && coord.type != kRegR) || coord.sel != 0x0123) {
                if (!alloc_r(tmp_coord_r)) return fail("i915: register pressure for TEX coord");
                if (!emit_arith(kMov, kRegR, tmp_coord_r, kXyzw, false, coord, {kRegR, 0}, {kRegR, 0}, 1u, u_used)) {
                    return fail(err);
                }
                addr_t = kRegR;
                addr_nr = tmp_coord_r;
            }
            if (addr_t == kRegR && ++dependent_depth > 3u) return fail("i915: >3 dependent texture reads");

            const Op tex_op = (ins.op == s::Op::kTxp) ? kTexldp : (ins.op == s::Op::kTxb) ? kTexldb : kTexld;
            const bool need_mov = (d.mask != 15u || d.sat);
            uint32_t sample_r = dst_r;
            uint32_t scratch_r = ~0u;
            if (need_mov) {
                if (!alloc_r(scratch_r)) return fail("i915: register pressure for masked TEX");
                sample_r = scratch_r;
            }
            p.tex(tex_op, kRegR, sample_r, ins.unit, addr_t, addr_nr);
            if (tmp_coord_r != ~0u) occupied &= ~(1u << tmp_coord_r);
            if (need_mov) {
                if (!emit_arith(kMov, kRegR, dst_r, d.mask, d.sat, {kRegR, sample_r, 0x0123}, {kRegR, 0}, {kRegR, 0}, 1u, 0u))
                    return fail(err);
                occupied &= ~(1u << scratch_r);
            }
        } else {
            // ALU instructions
            const uint32_t nsrcs = s::op_info(ins.op).srcs;
            Src a[3]{};
            for (uint32_t j = 0; j < nsrcs; ++j) {
                if (!lower_src(ins.src[j], a[j], u_used)) return fail(err);
            }
            bool ok = true;
            switch (ins.op) {
            case s::Op::kMov:   ok = emit_arith(kMov, kRegR, dst_r, d.mask, d.sat, a[0], {kRegR, 0}, {kRegR, 0}, 1u, u_used); break;
            case s::Op::kAdd:   ok = emit_arith(kAdd, kRegR, dst_r, d.mask, d.sat, a[0], a[1], {kRegR, 0}, 2u, u_used); break;
            case s::Op::kMul:   ok = emit_arith(kMul, kRegR, dst_r, d.mask, d.sat, a[0], a[1], {kRegR, 0}, 2u, u_used); break;
            case s::Op::kMad:   ok = emit_arith(kMad, kRegR, dst_r, d.mask, d.sat, a[0], a[1], a[2], 3u, u_used); break;
            case s::Op::kDp2:   ok = emit_arith(kDp2Add, kRegR, dst_r, d.mask, d.sat, a[0], a[1], {kRegR, 0, 0x4444}, 2u, u_used); break;
            case s::Op::kDp3:   ok = emit_arith(kDp3, kRegR, dst_r, d.mask, d.sat, a[0], a[1], {kRegR, 0}, 2u, u_used); break;
            case s::Op::kDp4:   ok = emit_arith(kDp4, kRegR, dst_r, d.mask, d.sat, a[0], a[1], {kRegR, 0}, 2u, u_used); break;
            case s::Op::kMin:   ok = emit_arith(kMin, kRegR, dst_r, d.mask, d.sat, a[0], a[1], {kRegR, 0}, 2u, u_used); break;
            case s::Op::kMax:   ok = emit_arith(kMax, kRegR, dst_r, d.mask, d.sat, a[0], a[1], {kRegR, 0}, 2u, u_used); break;
            case s::Op::kFract: ok = emit_arith(kFrc, kRegR, dst_r, d.mask, d.sat, a[0], {kRegR, 0}, {kRegR, 0}, 1u, u_used); break;
            case s::Op::kFloor: ok = emit_arith(kFlr, kRegR, dst_r, d.mask, d.sat, a[0], {kRegR, 0}, {kRegR, 0}, 1u, u_used); break;
            case s::Op::kTrunc: ok = emit_arith(kTrc, kRegR, dst_r, d.mask, d.sat, a[0], {kRegR, 0}, {kRegR, 0}, 1u, u_used); break;
            case s::Op::kCeil: {
                if (u_used >= 3u) return fail("i915: scratch pressure for ceil");
                const uint32_t u = u_used++;
                ok = emit_arith(kFlr, kRegU, u, d.mask, false, -a[0], {kRegR, 0}, {kRegR, 0}, 1u, u_used) &&
                     emit_arith(kMov, kRegR, dst_r, d.mask, d.sat, -Src{kRegU, u, 0x0123}, {kRegR, 0}, {kRegR, 0}, 1u, u_used);
                break;
            }
            case s::Op::kRcp:   ok = emit_scalar_op(kRcp, kRegR, dst_r, d.mask, d.sat, a[0], u_used); break;
            case s::Op::kRsq:   ok = emit_scalar_op(kRsq, kRegR, dst_r, d.mask, d.sat, a[0], u_used); break;
            case s::Op::kExp2:  ok = emit_scalar_op(kExp, kRegR, dst_r, d.mask, d.sat, a[0], u_used); break;
            case s::Op::kLog2:  ok = emit_scalar_op(kLog, kRegR, dst_r, d.mask, d.sat, a[0], u_used); break;
            case s::Op::kSqrt: {
                if (u_used >= 3u) return fail("i915: scratch pressure for sqrt");
                const uint32_t u = u_used++;
                ok = emit_scalar_op(kRsq, kRegU, u, d.mask, false, a[0], u_used) &&
                     emit_scalar_op(kRcp, kRegR, dst_r, d.mask, d.sat, {kRegU, u, 0x0123}, u_used);
                break;
            }
            case s::Op::kDiv: {
                if (u_used >= 3u) return fail("i915: scratch pressure for div");
                const uint32_t u = u_used++;
                ok = emit_scalar_op(kRcp, kRegU, u, d.mask, false, a[1], u_used) &&
                     emit_arith(kMul, kRegR, dst_r, d.mask, d.sat, a[0], {kRegU, u, 0x0123}, {kRegR, 0}, 2u, u_used);
                break;
            }
            case s::Op::kPow: {
                if (u_used >= 3u) return fail("i915: scratch pressure for pow");
                const uint32_t u = u_used++;
                ok = emit_scalar_op(kLog, kRegU, u, d.mask, false, a[0], u_used) &&
                     emit_arith(kMul, kRegU, u, d.mask, false, {kRegU, u, 0x0123}, a[1], {kRegR, 0}, 2u, u_used) &&
                     emit_scalar_op(kExp, kRegR, dst_r, d.mask, d.sat, {kRegU, u, 0x0123}, u_used);
                break;
            }
            case s::Op::kSlt:   ok = emit_arith(kSlt, kRegR, dst_r, d.mask, d.sat, a[0], a[1], {kRegR, 0}, 2u, u_used); break;
            case s::Op::kSge:   ok = emit_arith(kSge, kRegR, dst_r, d.mask, d.sat, a[0], a[1], {kRegR, 0}, 2u, u_used); break;
            case s::Op::kSgt:   ok = emit_arith(kSlt, kRegR, dst_r, d.mask, d.sat, a[1], a[0], {kRegR, 0}, 2u, u_used); break;
            case s::Op::kSle:   ok = emit_arith(kSge, kRegR, dst_r, d.mask, d.sat, a[1], a[0], {kRegR, 0}, 2u, u_used); break;
            case s::Op::kSel: {
                // Gen3 CMP: (src0 >= 0.0) ? src1 : src2. Using -abs(a[0]) selects a[2] when a[0]==0 else a[1].
                if (u_used >= 3u) return fail("i915: scratch pressure for sel");
                const uint32_t u = u_used++;
                ok = emit_arith(kMax, kRegU, u, d.mask, false, a[0], -a[0], {kRegR, 0}, 2u, u_used) &&
                     emit_arith(kCmp, kRegR, dst_r, d.mask, d.sat, -Src{kRegU, u, 0x0123}, a[2], a[1], 3u, u_used);
                break;
            }
            default:
                return fail("i915: unsupported fragment opcode");
            }
            if (!ok) return fail(err ? err : "i915: fragment emit failed");
        }

        if (!is_out) temp_written[d.index] |= d.mask;

        // Release dead temporaries
        auto release = [&](uint32_t idx) {
            if (idx < m.temps && last_use[idx] <= pc && temp_written[idx]) {
                occupied &= ~(1u << temp_reg[idx]);
                temp_written[idx] = 0;
            }
        };
        const uint32_t nsrcs = s::op_info(ins.op).srcs;
        for (uint32_t j = 0; j < nsrcs; ++j)
            if (ins.src[j].file == s::File::kTemp) release(ins.src[j].index);
        if (!is_out) release(d.index);
    }

    // Emit final output writes to oC (kRegOut) and optional oD (kRegDepth)
    if (color_out_idx >= 0) {
        if (!color_written) return fail("i915: color output never written");
        out.writes_color = true;
        // Forward final full ALU write directly to oC if possible, else emit MOV oC, color_r
        const uint32_t prev = cmd.dw[p.last];
        constexpr uint32_t kDstMask = (7u << 19) | (31u << 14) | (kXyzw << 10);
        if (p.insts > out.dcl_count && (prev >> 24) < kTexld &&
            (prev & kDstMask) == ((kRegR << 19) | (color_r << 14) | (kXyzw << 10))) {
            cmd.dw[p.last] = (prev & ~kDstMask) | (kRegOut << 19) | (kXyzw << 10);
        } else {
            if (!emit_arith(kMov, kRegOut, 0u, kXyzw, false, {kRegR, color_r, 0x0123}, {kRegR, 0}, {kRegR, 0}, 1u, 0u))
                return fail(err);
        }
    }
    if (depth_out_idx >= 0 && depth_written) {
        out.writes_depth = true;
        if (!emit_arith(kMov, kRegDepth, 0u, kW, false, {kRegR, depth_r, 0x0000}, {kRegR, 0}, {kRegR, 0}, 1u, 0u))
            return fail(err);
    }

    p.finish();
    if (cmd.n > PipeFragment::kMaxProgramDwords) return fail("i915: program exceeds packet size");
    out.program_words = cmd.n;
    __builtin_memcpy(out.program, cmd.dw, cmd.n * sizeof(uint32_t));
    return true;
}

} // namespace fb::i915
