// ARM Mali-400 (Utgard) Pixel Processor shader compiler lowering gpu::shader::Module IR to PP VLIW
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/mali-400/pp_lower.h"
#include "core/shader/ir.h"

namespace fb::pp {
namespace {

namespace S = gpu::shader;

constexpr uint8_t kScratch0 = 10u;
constexpr uint8_t kScratch1 = 11u;

struct ResolvedSrc {
    uint8_t reg = 0u;
    uint8_t swz = kSwzXyzw;
    bool    abs = false;
    bool    neg = false;
};

inline uint8_t convert_swz(uint8_t ir_swz) {
    return pack_swz(S::swz_comp(ir_swz, 0u), S::swz_comp(ir_swz, 1u),
                    S::swz_comp(ir_swz, 2u), S::swz_comp(ir_swz, 3u));
}

inline OutMod dst_outmod(const S::Dst& d) {
    return d.sat ? OutMod::kClampFraction : OutMod::kNone;
}

} // namespace

bool compile_fragment(const S::Module& ir, CompiledFragment& out) {
    out = CompiledFragment{};
    if (ir.stage != S::Stage::kFragment) return false;
    if (!ir.images.empty() || !ir.sbufs.empty()) return false;

    // Validate primary color output (Sem::kColor index 0)
    int color0_out = -1;
    for (size_t i = 0; i < ir.outputs.size(); ++i) {
        if (ir.outputs[i].sem == S::Sem::kColor && ir.outputs[i].index == 0u) {
            color0_out = int(i);
            break;
        }
    }
    if (color0_out < 0) return false;

    // Reject control flow (except Ret / Kill) and indirect indexing
    for (const auto& inst : ir.code) {
        switch (inst.op) {
        case S::Op::kIf: case S::Op::kElse: case S::Op::kEndIf:
        case S::Op::kLoop: case S::Op::kEndLoop: case S::Op::kBreak: case S::Op::kCont:
        case S::Op::kBarrier: case S::Op::kMemBar: case S::Op::kEmit: case S::Op::kEndPrim:
            return false;
        default: break;
        }
        if (inst.dst.rel != S::kNoRel) return false;
        for (unsigned s = 0; s < S::op_info(inst.op).srcs; ++s) {
            if (inst.src[s].rel != S::kNoRel) return false;
        }
    }

    // Fast path: single identity varying copy -> 1 VLIW instruction directly into $0 (frag_color)
    // Matches the optimal 3-word Mali-400 PP program!
    {
        int only_mov = -1;
        bool simple = true;
        for (size_t i = 0; i < ir.code.size(); ++i) {
            const auto& inst = ir.code[i];
            if (inst.op == S::Op::kNop || inst.op == S::Op::kRet) continue;
            if (only_mov >= 0) { simple = false; break; }
            if (inst.op == S::Op::kMov &&
                inst.dst.file == S::File::kOutput && int(inst.dst.index) == color0_out &&
                inst.dst.mask == S::kMaskAll && !inst.dst.sat &&
                inst.src[0].file == S::File::kInput && inst.src[0].index < ir.inputs.size() &&
                !inst.src[0].abs && !inst.src[0].neg && inst.src[0].swizzle == S::kSwzId &&
                ir.inputs[inst.src[0].index].sem != S::Sem::kFragCoord) {
                only_mov = int(i);
            } else {
                simple = false;
                break;
            }
        }
        if (simple && only_mov >= 0) {
            const uint32_t in_idx = ir.code[only_mov].src[0].index;
            out.varying_count = 1u;
            out.varying_inputs[0] = static_cast<uint8_t>(in_idx);
            out.varying_flat[0] = (ir.inputs[in_idx].interp == S::Interp::kFlat);
            Instruction ins{};
            ins.stop = true;
            ins.varying.active = true;
            ins.varying.alignment = 3u;
            ins.varying.offset_vector = 15u;
            ins.varying.index = 0u;
            ins.varying.dest = kRegFragColor;
            ins.varying.mask = 0xFu;
            return out.program.emit(ins);
        }
    }

    // General register allocation:
    //   $0: primary output color (Sem::kColor[0])
    //   $1..$9: inputs (varyings / fragcoord) and IR temporaries
    //   $10..$11: scratch registers
    uint8_t next_reg = 1u;
    uint8_t input_reg[S::kMaxIo]{};
    bool input_loaded[S::kMaxIo]{};
    uint8_t temp_reg[32]{};
    bool temp_alloc[32]{};

    auto alloc_reg = [&]() -> uint8_t {
        if (next_reg >= kScratch0) return 0xFFu;
        return next_reg++;
    };

    // Map inputs and emit initial varying loads
    for (size_t i = 0; i < ir.inputs.size(); ++i) {
        const auto& io = ir.inputs[i];
        const uint8_t r = alloc_reg();
        if (r == 0xFFu) return false;
        input_reg[i] = r;
        input_loaded[i] = true;

        Instruction ins{};
        ins.varying.active = true;
        ins.varying.dest = r;
        ins.varying.mask = 0xFu;
        ins.varying.offset_vector = 15u;

        if (io.sem == S::Sem::kFragCoord) {
            out.uses_fragcoord = true;
            ins.varying.source_type = 2u;
            ins.varying.perspective = 3u;
            ins.varying.alignment = 3u;
        } else {
            if (out.varying_count >= kMaxVaryings) return false;
            const uint8_t vslot = out.varying_count++;
            out.varying_inputs[vslot] = static_cast<uint8_t>(i);
            out.varying_flat[vslot] = (io.interp == S::Interp::kFlat);
            ins.varying.alignment = 3u; // vec4 FP32
            ins.varying.index = vslot;
        }
        if (!out.program.emit(ins)) return false;
    }

    auto find_or_add_uniform = [&](uint16_t buf, uint32_t vec4_idx) -> uint8_t {
        for (uint8_t i = 0u; i < out.uniform_vec4s; ++i) {
            if (out.uniforms[i].buf == buf && out.uniforms[i].vec4_index == vec4_idx) {
                return i;
            }
        }
        if (out.uniform_vec4s >= kMaxUniformVec4s) return 0xFFu;
        const uint8_t idx = out.uniform_vec4s++;
        out.uniforms[idx] = {buf, vec4_idx};
        return idx;
    };

    auto find_or_add_tex = [&](uint8_t unit) -> uint8_t {
        for (uint8_t i = 0u; i < out.texture_count; ++i) {
            if (out.tex_units[i] == unit) return i;
        }
        if (out.texture_count >= kMaxTextures) return 0xFFu;
        const uint8_t slot = out.texture_count++;
        out.tex_units[slot] = unit;
        return slot;
    };

    auto get_temp_reg = [&](uint32_t idx) -> uint8_t {
        if (idx >= 32u) return 0xFFu;
        if (!temp_alloc[idx]) {
            const uint8_t r = alloc_reg();
            if (r == 0xFFu) return 0xFFu;
            temp_reg[idx] = r;
            temp_alloc[idx] = true;
        }
        return temp_reg[idx];
    };

    auto get_dst_reg = [&](const S::Dst& d) -> uint8_t {
        if (d.file == S::File::kOutput) {
            return (int(d.index) == color0_out) ? kRegFragColor : 0xFEu;
        }
        if (d.file == S::File::kTemp) return get_temp_reg(d.index);
        return 0xFFu;
    };

    // Resolve a Src into a register / inline const / uniform field on the current Instruction.
    // If an extra uniform or immediate doesn't fit in the current instruction's slots, spills into scratch_reg.
    auto resolve_src = [&](Instruction& ins, const S::Src& s, uint8_t scratch_reg, ResolvedSrc& r) -> bool {
        r = ResolvedSrc{};
        r.swz = convert_swz(s.swizzle);
        r.abs = s.abs;
        r.neg = s.neg;
        switch (s.file) {
        case S::File::kInput:
            if (s.index >= ir.inputs.size() || !input_loaded[s.index]) return false;
            r.reg = input_reg[s.index];
            return true;
        case S::File::kTemp: {
            const uint8_t t = get_temp_reg(s.index);
            if (t == 0xFFu) return false;
            r.reg = t;
            return true;
        }
        case S::File::kOutput:
            if (int(s.index) != color0_out) return false;
            r.reg = kRegFragColor;
            return true;
        case S::File::kImm: {
            if (s.index * 4u + 3u >= ir.imm.size()) return false;
            uint16_t vals[4];
            for (unsigned c = 0; c < 4u; ++c) vals[c] = f32_bits_to_f16(ir.imm[s.index * 4u + c]);
            if (!ins.const0.active) {
                ins.const0.active = true;
                for (unsigned c = 0; c < 4u; ++c) ins.const0.fp16[c] = vals[c];
                r.reg = kRegConst0;
                return true;
            }
            if (!ins.const1.active) {
                ins.const1.active = true;
                for (unsigned c = 0; c < 4u; ++c) ins.const1.fp16[c] = vals[c];
                r.reg = kRegConst1;
                return true;
            }
            // Spill into scratch_reg
            Instruction ld{};
            ld.const0.active = true;
            for (unsigned c = 0; c < 4u; ++c) ld.const0.fp16[c] = vals[c];
            ld.vec4_mul.active = true;
            ld.vec4_mul.op = MulOp::kMov;
            ld.vec4_mul.arg0_src = kRegConst0;
            ld.vec4_mul.dest = scratch_reg;
            ld.vec4_mul.mask = 0xFu;
            if (!out.program.emit(ld)) return false;
            r.reg = scratch_reg;
            return true;
        }
        case S::File::kConst: {
            const uint8_t u_idx = find_or_add_uniform(s.buf, s.index);
            if (u_idx == 0xFFu) return false;
            if (!ins.uniform.active) {
                ins.uniform.active = true;
                ins.uniform.source = 0u;
                ins.uniform.alignment = 2u; // vec4
                ins.uniform.index = u_idx;
                r.reg = kRegUniform;
                return true;
            }
            if (ins.uniform.index == u_idx) {
                r.reg = kRegUniform;
                return true;
            }
            // Spill into scratch_reg
            Instruction ld{};
            ld.uniform.active = true;
            ld.uniform.source = 0u;
            ld.uniform.alignment = 2u;
            ld.uniform.index = u_idx;
            ld.vec4_mul.active = true;
            ld.vec4_mul.op = MulOp::kMov;
            ld.vec4_mul.arg0_src = kRegUniform;
            ld.vec4_mul.dest = scratch_reg;
            ld.vec4_mul.mask = 0xFu;
            if (!out.program.emit(ld)) return false;
            r.reg = scratch_reg;
            return true;
        }
        default:
            return false;
        }
    };

    // Materialize a Src into a general register (0..11) for ops that require a general reg (tex coords, combine, branch)
    auto ensure_general_reg = [&](const S::Src& s, uint8_t scratch_reg, uint8_t& out_reg, uint8_t& out_swz) -> bool {
        if (s.file == S::File::kInput && s.index < ir.inputs.size() && input_loaded[s.index] && !s.neg && !s.abs) {
            out_reg = input_reg[s.index];
            out_swz = convert_swz(s.swizzle);
            return true;
        }
        if (s.file == S::File::kTemp && !s.neg && !s.abs) {
            const uint8_t t = get_temp_reg(s.index);
            if (t == 0xFFu) return false;
            out_reg = t;
            out_swz = convert_swz(s.swizzle);
            return true;
        }
        if (s.file == S::File::kOutput && int(s.index) == color0_out && !s.neg && !s.abs) {
            out_reg = kRegFragColor;
            out_swz = convert_swz(s.swizzle);
            return true;
        }
        Instruction ld{};
        ResolvedSrc rs;
        if (!resolve_src(ld, s, scratch_reg, rs)) return false;
        ld.vec4_mul.active = true;
        ld.vec4_mul.op = MulOp::kMov;
        ld.vec4_mul.arg0_src = rs.reg;
        ld.vec4_mul.arg0_swz = rs.swz;
        ld.vec4_mul.arg0_abs = rs.abs;
        ld.vec4_mul.arg0_neg = rs.neg;
        ld.vec4_mul.dest = scratch_reg;
        ld.vec4_mul.mask = 0xFu;
        if (!out.program.emit(ld)) return false;
        out_reg = scratch_reg;
        out_swz = kSwzXyzw;
        return true;
    };

    for (const auto& inst : ir.code) {
        if (inst.op == S::Op::kNop || inst.op == S::Op::kRet) continue;

        if (inst.op == S::Op::kKill) {
            out.uses_discard = true;
            if (inst.src[0].file == S::File::kNone) {
                Instruction d{};
                d.branch.active = true;
                d.branch.discard = true;
                if (!out.program.emit(d)) return false;
            } else {
                // Conditional kill: load cond.x into kScratch0.x, compare against 0.0 (kScratch1.x)
                uint8_t creg = 0u, cswz = kSwzXyzw;
                if (!ensure_general_reg(inst.src[0], kScratch0, creg, cswz)) return false;
                const uint8_t cond_scalar = uint8_t(creg * 4u + (cswz & 3u));
                // Load 0.0 into kScratch1.x
                Instruction z{};
                z.const0.active = true;
                z.vec4_mul.active = true;
                z.vec4_mul.op = MulOp::kMov;
                z.vec4_mul.arg0_src = kRegConst0;
                z.vec4_mul.dest = kScratch1;
                z.vec4_mul.mask = 1u;
                if (!out.program.emit(z)) return false;
                // Emit conditional branch (if cond == 0, jump over discard)
                // Discard instruction is 4 words (1 ctrl + 73 bits = 3 payload words).
                Instruction br{};
                br.branch.active = true;
                br.branch.arg0_src = cond_scalar;
                br.branch.arg1_src = uint8_t(kScratch1 * 4u);
                br.branch.cond_eq = true;
                br.branch.target = 4 + 4; // skip branch(4w) + discard(4w) -> patched after next instr if needed
                const uint32_t br_word_pos = out.program.word_count;
                if (!out.program.emit(br)) return false;
                const uint32_t br_words = out.program.word_count - br_word_pos;
                Instruction disc{};
                disc.branch.active = true;
                disc.branch.discard = true;
                const uint32_t disc_pos = out.program.word_count;
                if (!out.program.emit(disc)) return false;
                const uint32_t disc_words = out.program.word_count - disc_pos;
                // Emit a dummy NOP-like mov $0 -> $0 as branch landing target (so target always exists)
                Instruction land{};
                land.vec4_mul.active = true;
                land.vec4_mul.op = MulOp::kMov;
                land.vec4_mul.arg0_src = kRegFragColor;
                land.vec4_mul.dest = kRegFragColor;
                land.vec4_mul.mask = 0u;
                const uint32_t land_pos = out.program.word_count;
                if (!out.program.emit(land)) return false;
                const uint32_t land_words = out.program.word_count - land_pos;
                // Re-encode branch instruction in-place with exact relative offset and next_count
                br.branch.target = int32_t(br_words + disc_words);
                br.branch.next_count = uint8_t(land_words);
                uint32_t patched[8]{};
                const uint32_t pn = encode_instruction(br, patched, 8u);
                if (pn != br_words) return false;
                // Preserve next_count & prefetch of ctrl word (pointing to discard)
                const uint32_t old_ctrl = abi::le32_to_cpu(out.program.words[br_word_pos]);
                const uint32_t new_ctrl = (abi::le32_to_cpu(patched[0]) & ~(0x7Fu << 19)) | (old_ctrl & (0x7Fu << 19));
                out.program.words[br_word_pos] = abi::cpu_to_le32(new_ctrl);
                for (uint32_t k = 1u; k < br_words; ++k) out.program.words[br_word_pos + k] = patched[k];
            }
            continue;
        }

        const uint8_t dreg = get_dst_reg(inst.dst);
        if (dreg == 0xFFu) return false;
        if (dreg == 0xFEu) continue;
        const uint8_t dmask = inst.dst.mask & 0xFu;
        if (!dmask) continue;
        const OutMod omod = dst_outmod(inst.dst);

        // Texture fetch ops: Tex, Txb, Txl, Txp
        if (inst.op == S::Op::kTex || inst.op == S::Op::kTxb ||
            inst.op == S::Op::kTxl || inst.op == S::Op::kTxp) {
            if (inst.target != S::TexTarget::k2D || S::has_tex_offset(inst)) return false;
            const uint8_t tslot = find_or_add_tex(inst.unit);
            if (tslot == 0xFFu) return false;

            uint8_t uv_reg = 0u, uv_swz = kSwzXyzw;
            if (!ensure_general_reg(inst.src[0], kScratch0, uv_reg, uv_swz)) return false;

            uint8_t lod_scalar = 0u;
            bool has_lod = (inst.op == S::Op::kTxb || inst.op == S::Op::kTxl);
            if (has_lod) {
                uint8_t lreg = 0u, lswz = kSwzXyzw;
                if (!ensure_general_reg(inst.src[1], kScratch1, lreg, lswz)) return false;
                lod_scalar = uint8_t(lreg * 4u + (lswz & 3u));
            }

            Instruction ins{};
            ins.sync = true;
            ins.varying.active = true;
            ins.varying.from_reg = true;
            ins.varying.source_type = 1u;
            ins.varying.perspective = (inst.op == S::Op::kTxp) ? 3u : 0u;
            ins.varying.src_reg = uv_reg;
            ins.varying.src_swizzle = uv_swz;
            ins.varying.dest = kRegDiscard;
            ins.varying.mask = 0xFu;

            ins.sampler.active = true;
            ins.sampler.index = tslot;
            ins.sampler.type = 0x00u;
            if (has_lod) {
                ins.sampler.lod_bias_en = true;
                ins.sampler.explicit_lod = (inst.op == S::Op::kTxl);
                ins.sampler.lod_bias = lod_scalar;
            }

            ins.vec4_mul.active = true;
            ins.vec4_mul.op = MulOp::kMov;
            ins.vec4_mul.arg0_src = kRegTexture;
            ins.vec4_mul.arg0_swz = kSwzXyzw;
            ins.vec4_mul.dest = dreg;
            ins.vec4_mul.mask = dmask;
            ins.vec4_mul.outmod = omod;

            if (!out.program.emit(ins)) return false;
            continue;
        }

        // Vector ALU ops
        switch (inst.op) {
        case S::Op::kMov: {
            Instruction ins{};
            ResolvedSrc a;
            if (!resolve_src(ins, inst.src[0], kScratch0, a)) return false;
            ins.vec4_mul.active = true;
            ins.vec4_mul.op = MulOp::kMov;
            ins.vec4_mul.arg0_src = a.reg;
            ins.vec4_mul.arg0_swz = a.swz;
            ins.vec4_mul.arg0_abs = a.abs;
            ins.vec4_mul.arg0_neg = a.neg;
            ins.vec4_mul.dest = dreg;
            ins.vec4_mul.mask = dmask;
            ins.vec4_mul.outmod = omod;
            if (!out.program.emit(ins)) return false;
            break;
        }
        case S::Op::kMul:
        case S::Op::kMin:
        case S::Op::kMax:
        case S::Op::kSeq:
        case S::Op::kSne:
        case S::Op::kSgt:
        case S::Op::kSge:
        case S::Op::kSlt:
        case S::Op::kSle: {
            Instruction ins{};
            ResolvedSrc a, b;
            const bool swap = (inst.op == S::Op::kSlt || inst.op == S::Op::kSle);
            if (!resolve_src(ins, inst.src[swap ? 1 : 0], kScratch0, a)) return false;
            if (!resolve_src(ins, inst.src[swap ? 0 : 1], kScratch1, b)) return false;
            ins.vec4_mul.active = true;
            ins.vec4_mul.op = (inst.op == S::Op::kMul) ? MulOp::kMul
                            : (inst.op == S::Op::kMin) ? MulOp::kMin
                            : (inst.op == S::Op::kMax) ? MulOp::kMax
                            : (inst.op == S::Op::kSeq) ? MulOp::kEq
                            : (inst.op == S::Op::kSne) ? MulOp::kNe
                            : (inst.op == S::Op::kSgt || inst.op == S::Op::kSlt) ? MulOp::kGt
                                                                                  : MulOp::kGe;
            ins.vec4_mul.arg0_src = a.reg; ins.vec4_mul.arg0_swz = a.swz;
            ins.vec4_mul.arg0_abs = a.abs; ins.vec4_mul.arg0_neg = a.neg;
            ins.vec4_mul.arg1_src = b.reg; ins.vec4_mul.arg1_swz = b.swz;
            ins.vec4_mul.arg1_abs = b.abs; ins.vec4_mul.arg1_neg = b.neg;
            ins.vec4_mul.dest = dreg;
            ins.vec4_mul.mask = dmask;
            ins.vec4_mul.outmod = omod;
            if (!out.program.emit(ins)) return false;
            break;
        }
        case S::Op::kAdd: {
            Instruction ins{};
            ResolvedSrc a, b;
            if (!resolve_src(ins, inst.src[0], kScratch0, a)) return false;
            if (!resolve_src(ins, inst.src[1], kScratch1, b)) return false;
            ins.vec4_acc.active = true;
            ins.vec4_acc.op = AccOp::kAdd;
            ins.vec4_acc.arg0_src = a.reg; ins.vec4_acc.arg0_swz = a.swz;
            ins.vec4_acc.arg0_abs = a.abs; ins.vec4_acc.arg0_neg = a.neg;
            ins.vec4_acc.arg1_src = b.reg; ins.vec4_acc.arg1_swz = b.swz;
            ins.vec4_acc.arg1_abs = b.abs; ins.vec4_acc.arg1_neg = b.neg;
            ins.vec4_acc.dest = dreg;
            ins.vec4_acc.mask = dmask;
            ins.vec4_acc.outmod = omod;
            if (!out.program.emit(ins)) return false;
            break;
        }
        case S::Op::kMad: {
            // Fused VLIW MAD: vec4_mul(a * b) -> pipeline -> vec4_acc(mul_in + c) in 1 instruction!
            Instruction ins{};
            ResolvedSrc a, b, c;
            if (!resolve_src(ins, inst.src[0], kScratch0, a)) return false;
            if (!resolve_src(ins, inst.src[1], kScratch1, b)) return false;
            if (!resolve_src(ins, inst.src[2], kScratch0, c)) return false;
            ins.vec4_mul.active = true;
            ins.vec4_mul.op = MulOp::kMul;
            ins.vec4_mul.arg0_src = a.reg; ins.vec4_mul.arg0_swz = a.swz;
            ins.vec4_mul.arg0_abs = a.abs; ins.vec4_mul.arg0_neg = a.neg;
            ins.vec4_mul.arg1_src = b.reg; ins.vec4_mul.arg1_swz = b.swz;
            ins.vec4_mul.arg1_abs = b.abs; ins.vec4_mul.arg1_neg = b.neg;
            ins.vec4_mul.dest = 0u;
            ins.vec4_mul.mask = 0u; // pipeline-only output to vec4_acc

            ins.vec4_acc.active = true;
            ins.vec4_acc.op = AccOp::kAdd;
            ins.vec4_acc.mul_in = true;
            ins.vec4_acc.arg0_swz = kSwzXyzw;
            ins.vec4_acc.arg1_src = c.reg; ins.vec4_acc.arg1_swz = c.swz;
            ins.vec4_acc.arg1_abs = c.abs; ins.vec4_acc.arg1_neg = c.neg;
            ins.vec4_acc.dest = dreg;
            ins.vec4_acc.mask = dmask;
            ins.vec4_acc.outmod = omod;
            if (!out.program.emit(ins)) return false;
            break;
        }
        case S::Op::kDp3:
        case S::Op::kDp4: {
            // Fused VLIW dot product: vec4_mul(a * b) -> pipeline -> vec4_acc(SUM3 / SUM4)
            Instruction ins{};
            ResolvedSrc a, b;
            if (!resolve_src(ins, inst.src[0], kScratch0, a)) return false;
            if (!resolve_src(ins, inst.src[1], kScratch1, b)) return false;
            ins.vec4_mul.active = true;
            ins.vec4_mul.op = MulOp::kMul;
            ins.vec4_mul.arg0_src = a.reg; ins.vec4_mul.arg0_swz = a.swz;
            ins.vec4_mul.arg0_abs = a.abs; ins.vec4_mul.arg0_neg = a.neg;
            ins.vec4_mul.arg1_src = b.reg; ins.vec4_mul.arg1_swz = b.swz;
            ins.vec4_mul.arg1_abs = b.abs; ins.vec4_mul.arg1_neg = b.neg;
            ins.vec4_mul.dest = 0u;
            ins.vec4_mul.mask = 0u;

            ins.vec4_acc.active = true;
            ins.vec4_acc.op = (inst.op == S::Op::kDp3) ? AccOp::kSum3 : AccOp::kSum4;
            ins.vec4_acc.mul_in = true;
            ins.vec4_acc.arg0_swz = kSwzXyzw;
            ins.vec4_acc.dest = dreg;
            ins.vec4_acc.mask = dmask;
            ins.vec4_acc.outmod = omod;
            if (!out.program.emit(ins)) return false;
            break;
        }
        case S::Op::kDp2: {
            // vec4_mul(a.xy * b.xy -> kScratch0.xy), then vec4_acc(kScratch0.xxxx + kScratch0.yyyy -> dreg)
            Instruction m{};
            ResolvedSrc a, b;
            if (!resolve_src(m, inst.src[0], kScratch0, a)) return false;
            if (!resolve_src(m, inst.src[1], kScratch1, b)) return false;
            m.vec4_mul.active = true;
            m.vec4_mul.op = MulOp::kMul;
            m.vec4_mul.arg0_src = a.reg; m.vec4_mul.arg0_swz = a.swz;
            m.vec4_mul.arg0_abs = a.abs; m.vec4_mul.arg0_neg = a.neg;
            m.vec4_mul.arg1_src = b.reg; m.vec4_mul.arg1_swz = b.swz;
            m.vec4_mul.arg1_abs = b.abs; m.vec4_mul.arg1_neg = b.neg;
            m.vec4_mul.dest = kScratch0;
            m.vec4_mul.mask = 0x3u;
            if (!out.program.emit(m)) return false;

            Instruction add{};
            add.vec4_acc.active = true;
            add.vec4_acc.op = AccOp::kAdd;
            add.vec4_acc.arg0_src = kScratch0;
            add.vec4_acc.arg0_swz = swz_splat(0u);
            add.vec4_acc.arg1_src = kScratch0;
            add.vec4_acc.arg1_swz = swz_splat(1u);
            add.vec4_acc.dest = dreg;
            add.vec4_acc.mask = dmask;
            add.vec4_acc.outmod = omod;
            if (!out.program.emit(add)) return false;
            break;
        }
        case S::Op::kFloor:
        case S::Op::kCeil:
        case S::Op::kFract:
        case S::Op::kDdx:
        case S::Op::kDdy: {
            Instruction ins{};
            ResolvedSrc a;
            if (!resolve_src(ins, inst.src[0], kScratch0, a)) return false;
            ins.vec4_acc.active = true;
            ins.vec4_acc.op = (inst.op == S::Op::kFloor) ? AccOp::kFloor
                            : (inst.op == S::Op::kCeil)  ? AccOp::kCeil
                            : (inst.op == S::Op::kFract) ? AccOp::kFract
                            : (inst.op == S::Op::kDdx)   ? AccOp::kDfdx
                                                         : AccOp::kDfdy;
            ins.vec4_acc.arg0_src = a.reg; ins.vec4_acc.arg0_swz = a.swz;
            ins.vec4_acc.arg0_abs = a.abs; ins.vec4_acc.arg0_neg = a.neg;
            ins.vec4_acc.dest = dreg;
            ins.vec4_acc.mask = dmask;
            ins.vec4_acc.outmod = omod;
            if (!out.program.emit(ins)) return false;
            break;
        }
        case S::Op::kRcp:
        case S::Op::kRsq:
        case S::Op::kSqrt:
        case S::Op::kExp2:
        case S::Op::kLog2:
        case S::Op::kSin:
        case S::Op::kCos: {
            // Scalar combiner executes 1 lane per instruction
            uint8_t sreg = 0u, sswz = kSwzXyzw;
            if (!ensure_general_reg(inst.src[0], kScratch0, sreg, sswz)) return false;
            const CombineOp cop = (inst.op == S::Op::kRcp)  ? CombineOp::kRcp
                                : (inst.op == S::Op::kRsq)  ? CombineOp::kRsqrt
                                : (inst.op == S::Op::kSqrt) ? CombineOp::kSqrt
                                : (inst.op == S::Op::kExp2) ? CombineOp::kExp2
                                : (inst.op == S::Op::kLog2) ? CombineOp::kLog2
                                : (inst.op == S::Op::kSin)  ? CombineOp::kSin
                                                            : CombineOp::kCos;
            for (uint8_t c = 0u; c < 4u; ++c) {
                if (!((dmask >> c) & 1u)) continue;
                Instruction ins{};
                ins.combine.active = true;
                ins.combine.op = cop;
                ins.combine.arg0_src = uint8_t(sreg * 4u + ((sswz >> (c * 2u)) & 3u));
                ins.combine.arg0_abs = inst.src[0].abs;
                ins.combine.arg0_neg = inst.src[0].neg;
                ins.combine.dest = uint8_t(dreg * 4u + c);
                ins.combine.outmod = omod;
                if (!out.program.emit(ins)) return false;
            }
            break;
        }
        case S::Op::kDiv: {
            // RCP b -> kScratch1, then MUL a * kScratch1 -> dreg
            uint8_t breg = 0u, bswz = kSwzXyzw;
            if (!ensure_general_reg(inst.src[1], kScratch1, breg, bswz)) return false;
            for (uint8_t c = 0u; c < 4u; ++c) {
                if (!((dmask >> c) & 1u)) continue;
                Instruction rcp{};
                rcp.combine.active = true;
                rcp.combine.op = CombineOp::kRcp;
                rcp.combine.arg0_src = uint8_t(breg * 4u + ((bswz >> (c * 2u)) & 3u));
                rcp.combine.arg0_abs = inst.src[1].abs;
                rcp.combine.arg0_neg = inst.src[1].neg;
                rcp.combine.dest = uint8_t(kScratch1 * 4u + c);
                if (!out.program.emit(rcp)) return false;
            }
            Instruction mul{};
            ResolvedSrc a;
            if (!resolve_src(mul, inst.src[0], kScratch0, a)) return false;
            mul.vec4_mul.active = true;
            mul.vec4_mul.op = MulOp::kMul;
            mul.vec4_mul.arg0_src = a.reg; mul.vec4_mul.arg0_swz = a.swz;
            mul.vec4_mul.arg0_abs = a.abs; mul.vec4_mul.arg0_neg = a.neg;
            mul.vec4_mul.arg1_src = kScratch1;
            mul.vec4_mul.arg1_swz = kSwzXyzw;
            mul.vec4_mul.dest = dreg;
            mul.vec4_mul.mask = dmask;
            mul.vec4_mul.outmod = omod;
            if (!out.program.emit(mul)) return false;
            break;
        }
        case S::Op::kSel: {
            // Per-component scalar select: float_mul(MOV cond.c -> ^fmul) + float_acc(SEL t.c, f.c -> dreg.c)
            uint8_t creg = 0u, cswz = kSwzXyzw;
            if (!ensure_general_reg(inst.src[0], kScratch0, creg, cswz)) return false;
            uint8_t treg = 0u, tswz = kSwzXyzw;
            if (!ensure_general_reg(inst.src[1], kScratch1, treg, tswz)) return false;
            // For f operand, resolve directly if general reg else we can't clobber scratch0/1 if used
            uint8_t freg = 0u, fswz = kSwzXyzw;
            if (inst.src[2].file == S::File::kInput && inst.src[2].index < ir.inputs.size()) {
                freg = input_reg[inst.src[2].index];
                fswz = convert_swz(inst.src[2].swizzle);
            } else if (inst.src[2].file == S::File::kTemp) {
                freg = get_temp_reg(inst.src[2].index);
                if (freg == 0xFFu) return false;
                fswz = convert_swz(inst.src[2].swizzle);
            } else if (inst.src[2].file == S::File::kOutput && int(inst.src[2].index) == color0_out) {
                freg = kRegFragColor;
                fswz = convert_swz(inst.src[2].swizzle);
            } else {
                // Allocate a free reg or decline if out of regs
                const uint8_t fr = alloc_reg();
                if (fr == 0xFFu) return false;
                if (!ensure_general_reg(inst.src[2], fr, freg, fswz)) return false;
            }
            for (uint8_t c = 0u; c < 4u; ++c) {
                if (!((dmask >> c) & 1u)) continue;
                Instruction ins{};
                ins.float_mul.active = true;
                ins.float_mul.op = MulOp::kMov;
                ins.float_mul.arg0_src = uint8_t(creg * 4u + ((cswz >> (c * 2u)) & 3u));
                ins.float_mul.output_en = false; // feed ^fmul into float_acc
                ins.float_acc.active = true;
                ins.float_acc.op = AccOp::kSel;
                ins.float_acc.arg0_src = uint8_t(treg * 4u + ((tswz >> (c * 2u)) & 3u));
                ins.float_acc.arg0_abs = inst.src[1].abs;
                ins.float_acc.arg0_neg = inst.src[1].neg;
                ins.float_acc.arg1_src = uint8_t(freg * 4u + ((fswz >> (c * 2u)) & 3u));
                ins.float_acc.arg1_abs = inst.src[2].abs;
                ins.float_acc.arg1_neg = inst.src[2].neg;
                ins.float_acc.dest = uint8_t(dreg * 4u + c);
                ins.float_acc.output_en = true;
                ins.float_acc.outmod = omod;
                if (!out.program.emit(ins)) return false;
            }
            break;
        }
        default:
            return false;
        }
    }

    if (out.program.instr_count == 0u) return false;
    out.program.mark_stop();
    return true;
}

} // namespace fb::pp
