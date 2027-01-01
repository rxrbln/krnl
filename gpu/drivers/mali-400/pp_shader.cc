// ARM Mali-400 (Utgard) Pixel Processor shader compiler lowering gpu::shader::Module IR to PP VLIW
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/mali-400/pp_lower.h"
#include "core/shader/ir.h"
#include "core/util/draw_constant.h"

namespace fb::pp {
namespace {

namespace S = gpu::shader;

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

// The combiner handles one scalar at a time. Its source is a register
// with any input modifiers already applied by ensure_general_reg().
bool combine_lanes(Program& program, CombineOp op, uint8_t src, uint8_t swizzle,
                   uint8_t dst, uint8_t mask, OutMod outmod = OutMod::kNone) {
    for (unsigned c = 0; c < 4; ++c) {
        if (!(mask & (1u << c))) continue;
        Instruction ins{};
        ins.combine.active = true;
        ins.combine.op = op;
        ins.combine.arg0_src = src * 4 + S::swz_comp(swizzle, c);
        ins.combine.dest = dst * 4 + c;
        ins.combine.outmod = outmod;
        if (!program.emit(ins)) return false;
    }
    return true;
}

// Recognize gl_ff_src.cc's terminal UNORM8 alpha test only:
//
//   if (floor(clamp(c.a, 0, 1) * 255 + 0.5) <fail> ff_alpha_ref) discard;
//   gl_FragColor = c;
//
// The PP tests the final color. Never fold a comparison of an earlier value,
// a different component or a shader with another side exit.
bool match_alpha_test(const S::Module& ir, CompiledFragment& out, size_t& alpha_pc) {
    using Op = S::Op;
    using File = S::File;
    using Cmp = abi::PipeCompare;
    if (ir.code.size() < 10 || ir.outputs.size() != 1 || ir.early_depth) return false;
    // The GLSL frontend lowers != to Seq followed by a boolean Not.
    const bool invert = ir.code[ir.code.size() - 5].op == Op::kNot;
    if (invert && ir.code.size() < 11) return false;
    const unsigned branch = invert ? 7 : 6;
    const size_t start = ir.code.size() - (branch + 4);
    const auto* a = ir.code.data() + start;
    const auto& color = a[branch + 3];
    if (color.op != Op::kMov || color.dst.file != File::kOutput || color.dst.mask != S::kMaskAll ||
        color.src[0].file != File::kTemp || color.src[0].swizzle != S::kSwzId ||
        color.src[0].abs || color.src[0].neg || color.dst.sat) return false;
    const auto reg = color.src[0].index;
    for (size_t i = 0; i < start; ++i) {
        const auto& inst = ir.code[i];
        if (inst.op == Op::kKill || inst.op == Op::kRet || inst.dst.file == File::kOutput) return false;
    }
    if (a[0].op != Op::kMax || a[1].op != Op::kMin || a[2].op != Op::kMul ||
        a[3].op != Op::kAdd || a[4].op != Op::kFloor || a[branch].op != Op::kIf ||
        a[branch + 1].op != Op::kKill || a[branch + 1].src[0].file != File::kNone ||
        a[branch + 2].op != Op::kEndIf || (invert && a[5].op != Op::kSeq))
        return false;
    constexpr uint32_t constants[] = {0x00000000, 0x3f800000, 0x437f0000, 0x3f000000}; // 0, 1, 255, 0.5
    for (unsigned i = 0; i <= branch; ++i) {
        const auto& d = a[i].dst;
        const auto& src = a[i].src[0];
        if (i < branch && (d.file != File::kTemp || d.mask != 1 || d.sat || d.index == reg)) return false;
        if (src.file != File::kTemp || src.index != (i ? a[i - 1].dst.index : reg) ||
            src.abs || src.neg || (src.swizzle & 3u) != (i ? 0u : 3u)) return false;
        if (i < 4) {
            const auto& imm = a[i].src[1];
            const size_t word = size_t(imm.index) * 4u + (imm.swizzle & 3u);
            if (imm.file != File::kImm || imm.abs || imm.neg || word >= ir.imm.size() ||
                ir.imm[word] != constants[i]) return false;
        }
    }
    const auto& ref = a[5].src[1];
    if (ref.file != File::kConst || ref.buf || ref.neg || ref.abs || ref.index > UINT32_MAX / 4u) return false;
    // GL emits the discard condition. The hardware comparison is the pass condition.
    switch (a[5].op) {
    case Op::kSge: out.alpha_func = Cmp::kLess; break;
    case Op::kSne: out.alpha_func = Cmp::kEqual; break;
    case Op::kSgt: out.alpha_func = Cmp::kLessEqual; break;
    case Op::kSle: out.alpha_func = Cmp::kGreater; break;
    case Op::kSeq: out.alpha_func = invert ? Cmp::kEqual : Cmp::kNotEqual; break;
    case Op::kSlt: out.alpha_func = Cmp::kGreaterEqual; break;
    default: return false;
    }
    out.alpha_word = ref.index * 4u + (ref.swizzle & 3u);
    alpha_pc = start;
    return true;
}

// Fixed-function texture environments often arrive as separate RGB and
// alpha expressions with temporary moves. Track each lane through those
// moves, accepting only a complete chain of clamped modulation stages.
// The sampler and both multipliers can run in one PP instruction.
bool modulation(const S::Module& ir, size_t end, CompiledFragment& out) {
    using S::File;
    using S::Op;
    if (ir.inputs.size() < 2 || ir.inputs.size() > kMaxVaryings ||
        ir.outputs.size() != 1 || ir.temps > 16 || end < 4) return false;
    for (const auto& in : ir.inputs) if (in.sem == S::Sem::kFragCoord) return false;
    struct Stage {
        const S::Inst* sample = nullptr;
        bool scale = false, alpha = false, decal = false;
    } stages[kMaxTextures];
    // Each symbol denotes four distinct lanes. Only the corresponding
    // component may be used, even when an alpha travels via temp.x.
    enum Kind : unsigned { Unknown, Color, Product, Scaled, Twice, Difference, Decal, Texture };
    struct Lane {
        unsigned kind = Unknown, channel = 0;
        bool is(unsigned k, unsigned c) const { return kind == k && channel == c; }
    };
    struct Value { Lane lane[4]; } regs[16]{};
    unsigned sampled = 0, combined = 0;
    auto read = [&](const S::Src& s, unsigned c) -> Lane {
        const unsigned lane = S::swz_comp(s.swizzle, c);
        if (s.abs || s.neg) return {};
        if (s.file == File::kTemp && s.index < 16) return regs[s.index].lane[lane];
        if (s.file == File::kInput && !s.index && !combined) return {Color, lane};
        if (s.file == File::kImm && s.index < ir.imm.size() / 4 &&
            ir.imm[s.index * 4 + lane] == 0x40000000u) return {Twice, 0};
        return {};
    };
    auto literal = [&](const S::Src& s, uint32_t bits) {
        if (s.file != File::kImm || s.neg || s.abs || s.index >= ir.imm.size() / 4) return false;
        for (unsigned i = 0; i < 4; ++i) if (ir.imm[s.index * 4 + S::swz_comp(s.swizzle, i)] != bits) return false;
        return true;
    };
    const auto& output = ir.code[ir.code.size() - 1];
    if (output.op != Op::kMov || output.dst.file != File::kOutput || output.dst.index ||
        output.dst.mask != 15 || output.dst.sat) return false;
    const size_t stop = end == ir.code.size() ? end - 1 : end;
    for (size_t pc = 0; pc < stop; ++pc) {
        const auto& op = ir.code[pc];
        const auto& d = op.dst;
        if (op.exact || d.file != File::kTemp || d.index >= 16 || d.sat) return false;
        const auto& a = op.src[0];
        const auto& b = op.src[1];
        if (op.op == Op::kMax) {
            if (combined >= sampled || d.mask != 15 || !literal(b, 0) || ++pc >= stop) return false;
            const auto& min = ir.code[pc];
            if (min.op != Op::kMin || min.exact || min.dst.file != File::kTemp || min.dst.index >= 16 ||
                min.dst.mask != 15 || min.dst.sat || min.src[0].file != File::kTemp || min.src[0].index != d.index ||
                min.src[0].swizzle != S::kSwzId || min.src[0].abs || min.src[0].neg ||
                !literal(min.src[1], 0x3f800000u)) return false;
            auto& stage = stages[combined];
            stage.scale = read(a, 0).kind == Scaled;
            stage.decal = read(a, 0).kind == Decal;
            const unsigned rgb = stage.decal ? Decal : stage.scale ? Scaled : Product;
            for (unsigned c = 0; c < 3; ++c) if (!read(a, c).is(rgb, c)) return false;
            stage.alpha = read(a, 3).is(Product, 3);
            if (!stage.alpha && !read(a, 3).is(Color, 3)) return false;
            if (stage.decal && (!combined || stage.alpha)) return false;
            ++combined;
            // Previous arithmetic values no longer denote the current color.
            for (auto& r : regs) for (auto& v : r.lane) if (v.kind < Texture) v = {};
            regs[d.index] = {};
            for (unsigned c = 0; c < 4; ++c) regs[min.dst.index].lane[c] = {Color, c};
            continue;
        }
        const bool sample = op.op == Op::kTex || op.op == Op::kTxp;
        if (sample) {
            if (sampled >= kMaxTextures || a.file != File::kInput || a.index >= ir.inputs.size() ||
                a.abs || a.neg || a.swizzle != S::kSwzId || S::has_tex_offset(op) || op.target != S::TexTarget::k2D)
                return false;
            stages[sampled++].sample = &op;
        } else if (op.op != Op::kMov && op.op != Op::kMul && op.op != Op::kAdd && op.op != Op::kMad) return false;
        auto value = regs[d.index];
        for (unsigned c = 0; c < 4; ++c) if (d.mask & (1u << c)) {
            auto& v = value.lane[c];
            if (sample) v = {Texture + sampled - 1, c};
            else if (op.op == Op::kMov) v = read(a, c);
            else if (op.op == Op::kAdd) {
                auto sub = b;
                sub.neg = false;
                const auto x = read(a, c);
                if (!b.neg || x.kind != Texture + combined || !read(sub, c).is(Color, x.channel)) return false;
                v = {Difference, x.channel};
            } else if (op.op == Op::kMad) {
                const auto x = read(a, c);
                if (x.kind != Difference || !read(b, c).is(Texture + combined, 3) ||
                    !read(op.src[2], c).is(Color, x.channel)) return false;
                v = {Decal, x.channel};
            } else {
                auto x = read(a, c), y = read(b, c);
                if (x.kind == Texture + combined || x.kind == Twice) { auto t = x; x = y; y = t; }
                if (x.kind == Color && y.is(Texture + combined, x.channel)) v = {Product, x.channel};
                else if (x.kind == Product && y.kind == Twice) v = {Scaled, x.channel};
                else return false;
            }
        }
        regs[d.index] = value;
    }
    if (!sampled || sampled != combined) return false;
    for (unsigned c = 0; c < 4; ++c) if (!read(output.src[0], c).is(Color, c)) return false;

    out.varying_count = ir.inputs.size();
    for (unsigned i = 0; i < out.varying_count; ++i) {
        out.varying_inputs[i] = i;
        out.varying_flat[i] = ir.inputs[i].interp == S::Interp::kFlat;
    }
    Instruction load{};
    load.varying.active = true;
    if (!out.program.emit(load)) return false;
    out.texture_count = sampled;
    for (unsigned i = 0; i < sampled; ++i) {
        const auto& stage = stages[i];
        const auto& tex = *stage.sample;
        out.tex_units[i] = tex.unit;
        Instruction ins{};
        ins.sync = true;
        ins.varying.active = true;
        ins.varying.index = tex.src[0].index;
        ins.varying.perspective = tex.op == Op::kTxp ? 3u : 0u;
        ins.varying.dest = kRegDiscard;
        ins.sampler.active = true;
        ins.sampler.index = i;
        if (stage.decal) {
            // Preserve the clamped alpha. Interpolate RGB with the new
            // texture alpha, in the same subtract and MAD order as the IR.
            ins.vec4_mul.active = true;
            ins.vec4_mul.arg0_src = kRegTexture;
            ins.vec4_mul.mask = 8;
            ins.vec4_mul.dest = 1;
            auto& diff = ins.vec4_acc;
            diff.active = true;
            diff.op = AccOp::kAdd;
            diff.arg0_src = kRegTexture;
            diff.arg0_swz = diff.arg1_swz = kSwzXyzw;
            diff.arg1_neg = true;
            diff.dest = 1;
            diff.mask = 7;
            if (!out.program.emit(ins)) return false;
            Instruction mix{};
            auto& mul = mix.vec4_mul;
            mul.active = true;
            mul.op = MulOp::kMul;
            mul.arg0_src = mul.arg1_src = 1;
            mul.arg1_swz = swz_splat(3);
            mul.mask = 0;
            auto& add = mix.vec4_acc;
            add.active = add.mul_in = true;
            add.op = AccOp::kAdd;
            add.arg0_swz = add.arg1_swz = kSwzXyzw;
            add.mask = 7;
            add.outmod = OutMod::kClampFraction;
            if (!out.program.emit(mix)) return false;
            continue;
        }
        auto& rgb = ins.vec4_mul;
        rgb.active = true;
        rgb.op = stage.scale ? MulOp::kMul2 : MulOp::kMul;
        rgb.arg1_src = kRegTexture;
        rgb.arg1_swz = kSwzXyzw;
        // A matching RGBA product needs just the vector multiplier. RGB
        // scaling still needs a separate unscaled alpha operation.
        rgb.mask = stage.alpha && !stage.scale ? 15 : 7;
        rgb.outmod = OutMod::kClampFraction;
        auto& alpha = ins.float_mul;
        // Later stages preserving alpha can keep the already clamped lane.
        alpha.active = rgb.mask == 7 && (stage.alpha || !i);
        alpha.op = stage.alpha ? MulOp::kMul : MulOp::kMov;
        alpha.arg0_src = alpha.dest = 3;
        alpha.arg1_src = kRegTexture * 4 + 3;
        alpha.outmod = OutMod::kClampFraction;
        if (!out.program.emit(ins)) return false;
        if (!i && !stage.scale) {
            out.after_sample = out.program.word_count;
            rgb.op = MulOp::kMov;
            rgb.arg0_src = kRegTexture;
            if (!stage.alpha) {
                // RGB-only texture environments preserve incoming alpha,
                // even if the backing RGBA sampler returns another value.
                ins.const0.active = true;
                ins.const0.fp16[0] = f32_to_f16(1.0f);
                alpha.arg0_src = kRegConst0 * 4;
            }
            out.white_words = encode_instruction(ins, out.white_sample, 9);
        }
    }
    out.program.mark_stop();
    if (out.white_words) {
        // Reuse the original sampler's stop, prefetch and next-count fields.
        const uint32_t link = abi::cpu_to_le32((1u << 5) | (0x7fu << 19));
        out.white_sample[0] |= out.program.words[out.program.first_instr_words] & link;
    }
    return true;
}

} // namespace

bool compile_fragment(const S::Module& ir, CompiledFragment& out, bool compact,
                      const gpu::pipe::DrawConstant* draw) {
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

    size_t alpha_pc = ir.code.size();
    match_alpha_test(ir, out, alpha_pc);
    // Only conditional discard and the recognized alpha test may branch.
    for (size_t pc = 0; pc < ir.code.size(); ++pc) {
        const auto& inst = ir.code[pc];
        if (inst.dst.rel != S::kNoRel) return false;
        for (unsigned s = 0; s < S::op_info(inst.op).srcs; ++s) {
            if (inst.src[s].rel != S::kNoRel) return false;
        }
        if (pc >= alpha_pc) continue;
        switch (inst.op) {
        case S::Op::kIf:
            // A condition can test a filtered alpha at fragment precision,
            // even when later instructions replace the output alpha. Only
            // the terminal fixed-function pattern above uses UNORM8.
            if (pc + 2 >= alpha_pc || inst.src[0].file == S::File::kNone ||
                ir.code[pc + 1].op != S::Op::kKill || ir.code[pc + 1].src[0].file != S::File::kNone ||
                ir.code[pc + 2].op != S::Op::kEndIf) return false;
            pc += 2;
            break;
        case S::Op::kElse: case S::Op::kEndIf:
        case S::Op::kLoop: case S::Op::kEndLoop: case S::Op::kBreak: case S::Op::kCont:
        case S::Op::kBarrier: case S::Op::kMemBar: case S::Op::kEmit: case S::Op::kEndPrim:
            return false;
        default: break;
        }
    }

    if (modulation(ir, alpha_pc, out)) return true;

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

    // Utgard exposes six writable vec4 registers including the colour
    // output. Recycle inputs and temporaries after their last use. The
    // scratch registers used by lowering live for one IR instruction.
    uint32_t input_end[S::kMaxIo]{}, temp_end[32]{};
    // A plain interpolated coordinate can feed the sampler in the same
    // instruction. Avoid materializing it in a temporary if no ALU reads it.
    bool needs_reg[S::kMaxIo]{};
    bool sequential = true;
    for (const auto& io : ir.inputs) sequential &= io.sem != S::Sem::kFragCoord;
    auto direct_uv = [&](const S::Inst& op) {
        const auto& uv = op.src[0];
        return sequential && (op.op == S::Op::kTex || op.op == S::Op::kTxp) && uv.file == S::File::kInput && uv.index < ir.inputs.size() &&
               ir.inputs[uv.index].sem != S::Sem::kFragCoord && !uv.abs && !uv.neg &&
               uv.swizzle == S::kSwzId;
    };
    for (size_t pc = 0; pc < ir.code.size(); ++pc) {
        if (pc == alpha_pc) pc = ir.code.size() - 1; // leave the final color move
        const auto& inst = ir.code[pc];
        for (unsigned i = 0; i < S::op_info(inst.op).srcs; ++i) {
            const auto& src = inst.src[i];
            if (src.file == S::File::kTemp && src.index < 32) temp_end[src.index] = pc;
            if (src.file == S::File::kInput && src.index < S::kMaxIo) {
                input_end[src.index] = pc;
                if (i || !direct_uv(inst)) needs_reg[src.index] = true;
            }
        }
    }
    // Retry small straight-line shaders under register pressure. Track
    // live components across each definition of a recycled temporary.
    // Before a full write to the output, its register can hold scratch
    // values that die before that write.
    constexpr size_t max_compact = 176;
    uint32_t at[max_compact];
    size_t color = ir.code.size();
    if (compact) {
        if (!sequential || ir.outputs.size() != 1 || ir.code.size() > max_compact || ir.temps > 32) return false;
        uint8_t mask[32]{};
        uint32_t used = 0;
        for (size_t pc = ir.code.size(); pc--;) {
            const auto& i = ir.code[pc];
            if (S::op_info(i.op).cls == S::OpClass::kCtl) return false;
            const auto& d = i.dst;
            if (d.file == S::File::kTemp) {
                mask[d.index] &= ~d.mask;
                if (!mask[d.index]) used &= ~(1u << d.index);
            }
            if (d.file == S::File::kOutput) color = pc;
            uint8_t lanes = 15;
            switch (i.op) {
            case S::Op::kMov: case S::Op::kMin: case S::Op::kMax: case S::Op::kAdd:
            case S::Op::kMul: case S::Op::kMad: case S::Op::kSqrt: case S::Op::kRsq:
                lanes = d.mask; break;
            case S::Op::kDp3: lanes = 7; break;
            default: break;
            }
            for (const auto& src : i.src) {
                if (src.file == S::File::kOutput && color >= pc) color = 0;
                if (src.file != S::File::kTemp) continue;
                used |= 1u << src.index;
                for (unsigned c = 0; c < 4; ++c)
                    if (lanes & (1u << c)) mask[src.index] |= 1u << S::swz_comp(src.swizzle, c);
            }
            at[pc] = used;
        }
    }
    if (color == ir.code.size() || ir.code[color].dst.mask != 15) color = 0;
    uint32_t live = 1;
    uint8_t input_reg[S::kMaxIo]{};
    bool input_loaded[S::kMaxIo]{};
    uint8_t temp_reg[32]{};
    bool temp_alloc[32]{};

    auto alloc_reg = [&]() -> uint8_t {
        for (uint8_t reg = 1; reg < 6u; ++reg) {
            if (live & (1u << reg)) continue;
            live |= 1u << reg;
            return reg;
        }
        if (!(live & 1)) { live |= 1; return kRegFragColor; }
        return 0xFFu;
    };

    // Map inputs and emit initial varying loads
    for (size_t i = 0; i < ir.inputs.size(); ++i) {
        const auto& io = ir.inputs[i];
        if (compact) needs_reg[i] = false;
        const uint8_t r = needs_reg[i] ? alloc_reg() : 0;
        if (r == 0xFFu) return false;
        input_reg[i] = r;
        input_loaded[i] = needs_reg[i];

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
            if (!needs_reg[i]) continue;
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
            if (r == 0xFFu || (!r && temp_end[idx] >= color)) return 0xFFu;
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
    auto resolve_src = [&](Instruction& ins, const S::Src& s, ResolvedSrc& r) -> bool {
        r = ResolvedSrc{};
        r.swz = convert_swz(s.swizzle);
        r.abs = s.abs;
        r.neg = s.neg;
        switch (s.file) {
        case S::File::kInput:
            if (s.index >= ir.inputs.size()) return false;
            if (compact) {
                // Load only at use, releasing the varying register after this operation.
                const auto reg = alloc_reg();
                if (reg == 0xff) return false;
                Instruction ld{};
                ld.varying.active = true;
                ld.varying.dest = reg;
                ld.varying.mask = 15;
                ld.varying.offset_vector = 15;
                ld.varying.alignment = 3;
                ld.varying.index = s.index;
                if (!out.program.emit(ld)) return false;
                r.reg = reg;
                return true;
            }
            if (!input_loaded[s.index]) return false;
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
            const uint8_t scratch_reg = alloc_reg();
            if (scratch_reg == 0xFFu) return false;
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
            const uint8_t scratch_reg = alloc_reg();
            if (scratch_reg == 0xFFu) return false;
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
    auto ensure_general_reg = [&](const S::Src& s, uint8_t& out_reg, uint8_t& out_swz) -> bool {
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
        const uint8_t scratch_reg = alloc_reg();
        if (scratch_reg == 0xFFu || !resolve_src(ld, s, rs)) return false;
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

    for (size_t pc = 0; pc < ir.code.size(); ++pc) {
        if (pc == alpha_pc) pc = ir.code.size() - 1; // leave the final color move
        const auto& inst = ir.code[pc];
        live = pc < color ? 0 : 1;
        if (!compact) {
            for (size_t i = 0; i < ir.inputs.size(); ++i)
                if (input_end[i] >= pc) live |= 1u << input_reg[i];
        }
        for (unsigned i = 0; i < 32; ++i) {
            if (compact ? !(at[pc] & (1u << i)) : temp_end[i] < pc) temp_alloc[i] = false;
            if (temp_alloc[i]) live |= 1u << temp_reg[i];
        }
        if (inst.op == S::Op::kNop || inst.op == S::Op::kRet) continue;

        if (inst.op == S::Op::kKill || inst.op == S::Op::kIf) {
            if (inst.op == S::Op::kIf) pc += 2; // consume the validated Kill and EndIf
            out.uses_discard = true;
            if (inst.src[0].file == S::File::kNone) {
                Instruction d{};
                d.branch.active = true;
                d.branch.discard = true;
                if (!out.program.emit(d)) return false;
            } else {
                // Conditional kill: compare cond.x against 0.0
                uint8_t creg = 0u, cswz = kSwzXyzw;
                if (!ensure_general_reg(inst.src[0], creg, cswz)) return false;
                const uint8_t cond_scalar = uint8_t(creg * 4u + (cswz & 3u));
                const uint8_t scratch = alloc_reg();
                if (scratch == 0xFFu) return false;
                // Load 0.0 into scratch.x
                Instruction z{};
                z.const0.active = true;
                z.vec4_mul.active = true;
                z.vec4_mul.op = MulOp::kMov;
                z.vec4_mul.arg0_src = kRegConst0;
                z.vec4_mul.dest = scratch;
                z.vec4_mul.mask = 1u;
                if (!out.program.emit(z)) return false;
                // Emit conditional branch (if cond == 0, jump over discard)
                // Discard instruction is 4 words (1 ctrl + 73 bits = 3 payload words).
                Instruction br{};
                br.branch.active = true;
                br.branch.arg0_src = cond_scalar;
                br.branch.arg1_src = uint8_t(scratch * 4u);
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
            if (!direct_uv(inst) && !ensure_general_reg(inst.src[0], uv_reg, uv_swz)) return false;

            uint8_t lod_scalar = 0u;
            bool has_lod = (inst.op == S::Op::kTxb || inst.op == S::Op::kTxl);
            if (has_lod) {
                uint8_t lreg = 0u, lswz = kSwzXyzw;
                if (!ensure_general_reg(inst.src[1], lreg, lswz)) return false;
                lod_scalar = uint8_t(lreg * 4u + (lswz & 3u));
            }

            Instruction ins{};
            ins.sync = true;
            ins.varying.active = true;
            if (direct_uv(inst)) {
                ins.varying.alignment = 3u;
                ins.varying.offset_vector = 15u;
                ins.varying.index = uint8_t(inst.src[0].index);
                ins.varying.perspective = inst.op == S::Op::kTxp ? 3u : 0u;
            } else {
                ins.varying.from_reg = true;
                ins.varying.source_type = 1u;
                ins.varying.perspective = (inst.op == S::Op::kTxp) ? 3u : 0u;
                ins.varying.src_reg = uv_reg;
                ins.varying.src_swizzle = uv_swz;
            }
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

            // An ordinary, unsaturated texture result can feed the same
            // instruction's vector multiplier. A masked RGB write keeps
            // sampled alpha via the independent scalar multiplier.
            if (inst.op == S::Op::kTex && pc + 1 < alpha_pc && inst.dst.file == S::File::kTemp &&
                !inst.dst.sat && dmask == S::kMaskAll && !inst.exact) {
                const auto& next = ir.code[pc + 1];
                const auto& a = next.src[0];
                const auto& b = next.src[1];
                const bool same = next.dst.index == inst.dst.index;
                if (next.op == S::Op::kMul && !next.exact && next.dst.file == S::File::kTemp &&
                    a.file == S::File::kTemp && a.index == inst.dst.index && !a.neg && !a.abs &&
                    b.file == S::File::kConst && (same || temp_end[inst.dst.index] == pc + 1) &&
                    (next.dst.mask == 15 || (same && next.dst.mask == 7))) {
                    const auto dest = get_dst_reg(next.dst);
                    if (dest < 6) {
                        ResolvedSrc scale;
                        if (!resolve_src(ins, b, scale)) return false;
                        auto& mul = ins.vec4_mul;
                        mul.op = MulOp::kMul;
                        mul.arg0_swz = convert_swz(a.swizzle);
                        mul.arg1_src = scale.reg;
                        mul.arg1_swz = scale.swz;
                        mul.arg1_abs = scale.abs;
                        mul.arg1_neg = scale.neg;
                        mul.mask = next.dst.mask;
                        mul.dest = dest;
                        mul.outmod = dst_outmod(next.dst);
                        if (mul.mask == 7) {
                            ins.float_mul.active = true;
                            ins.float_mul.arg0_src = kRegTexture * 4 + 3;
                            ins.float_mul.dest = dest * 4 + 3;
                        }
                        ++pc;
                    }
                }
            }

            if (!out.program.emit(ins)) return false;
            continue;
        }

        // Only uncached draws supply current uniform contents. Preserve
        // the source swizzle, write mask and output clamp on the move.
        const bool unit_power = inst.op == S::Op::kPow && !inst.exact && draw &&
                                draw->unit_exponent(inst.src[1], dmask);
        switch (unit_power ? S::Op::kMov : inst.op) {
        case S::Op::kMov: {
            Instruction ins{};
            ResolvedSrc a;
            if (!resolve_src(ins, inst.src[0], a)) return false;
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
            if (!resolve_src(ins, inst.src[swap ? 1 : 0], a)) return false;
            if (!resolve_src(ins, inst.src[swap ? 0 : 1], b)) return false;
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
            if (!resolve_src(ins, inst.src[0], a)) return false;
            if (!resolve_src(ins, inst.src[1], b)) return false;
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
            if (!resolve_src(ins, inst.src[0], a)) return false;
            if (!resolve_src(ins, inst.src[1], b)) return false;
            if (!resolve_src(ins, inst.src[2], c)) return false;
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
            if (!resolve_src(ins, inst.src[0], a)) return false;
            if (!resolve_src(ins, inst.src[1], b)) return false;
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
            const uint8_t scratch = alloc_reg();
            if (scratch == 0xFFu) return false;
            // vec4_mul(a.xy * b.xy -> scratch.xy), then vec4_acc(scratch.xxxx + scratch.yyyy -> dreg)
            Instruction m{};
            ResolvedSrc a, b;
            if (!resolve_src(m, inst.src[0], a)) return false;
            if (!resolve_src(m, inst.src[1], b)) return false;
            m.vec4_mul.active = true;
            m.vec4_mul.op = MulOp::kMul;
            m.vec4_mul.arg0_src = a.reg; m.vec4_mul.arg0_swz = a.swz;
            m.vec4_mul.arg0_abs = a.abs; m.vec4_mul.arg0_neg = a.neg;
            m.vec4_mul.arg1_src = b.reg; m.vec4_mul.arg1_swz = b.swz;
            m.vec4_mul.arg1_abs = b.abs; m.vec4_mul.arg1_neg = b.neg;
            m.vec4_mul.dest = scratch;
            m.vec4_mul.mask = 0x3u;
            if (!out.program.emit(m)) return false;

            Instruction add{};
            add.vec4_acc.active = true;
            add.vec4_acc.op = AccOp::kAdd;
            add.vec4_acc.arg0_src = scratch;
            add.vec4_acc.arg0_swz = swz_splat(0u);
            add.vec4_acc.arg1_src = scratch;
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
            if (!resolve_src(ins, inst.src[0], a)) return false;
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
            if (!ensure_general_reg(inst.src[0], sreg, sswz)) return false;
            const CombineOp cop = (inst.op == S::Op::kRcp)  ? CombineOp::kRcp
                                : (inst.op == S::Op::kRsq)  ? CombineOp::kRsqrt
                                : (inst.op == S::Op::kSqrt) ? CombineOp::kSqrt
                                : (inst.op == S::Op::kExp2) ? CombineOp::kExp2
                                : (inst.op == S::Op::kLog2) ? CombineOp::kLog2
                                : (inst.op == S::Op::kSin)  ? CombineOp::kSin
                                                            : CombineOp::kCos;
            if (!combine_lanes(out.program, cop, sreg, sswz, dreg, dmask, omod)) return false;
            break;
        }
        case S::Op::kPow: {
            // exp2(log2(x) * y). Preserve the original x for black texels:
            // pow(0, y) is zero for every positive y, even on a combiner
            // that saturates log2(0) to a finite value.
            uint8_t base, swz;
            if (!ensure_general_reg(inst.src[0], base, swz)) return false;
            Instruction mul{};
            ResolvedSrc y;
            if (!resolve_src(mul, inst.src[1], y)) return false;
            const uint8_t tmp = (dreg == base || dreg == y.reg) ? alloc_reg() : dreg;
            if (tmp == 0xff || !combine_lanes(out.program, CombineOp::kLog2, base, swz, tmp, dmask)) return false;
            mul.vec4_mul.active = true;
            mul.vec4_mul.op = MulOp::kMul;
            mul.vec4_mul.arg0_src = tmp;
            mul.vec4_mul.arg1_src = y.reg;
            mul.vec4_mul.arg1_swz = y.swz;
            mul.vec4_mul.arg1_abs = y.abs;
            mul.vec4_mul.arg1_neg = y.neg;
            mul.vec4_mul.dest = tmp;
            mul.vec4_mul.mask = dmask;
            if (!out.program.emit(mul) ||
                !combine_lanes(out.program, CombineOp::kExp2, tmp, kSwzXyzw, tmp, dmask, omod)) return false;
            for (unsigned c = 0; c < 4; ++c) {
                if (!(dmask & (1u << c))) continue;
                Instruction select{};
                select.const0.active = true; // zero
                select.float_mul.active = true;
                select.float_mul.op = MulOp::kNe;
                select.float_mul.arg0_src = base * 4 + S::swz_comp(swz, c);
                select.float_mul.arg1_src = kRegConst0 * 4;
                select.float_mul.output_en = false;
                select.float_acc.active = true;
                select.float_acc.op = AccOp::kSel;
                select.float_acc.arg0_src = tmp * 4 + c;
                select.float_acc.arg1_src = kRegConst0 * 4;
                select.float_acc.dest = tmp * 4 + c;
                if (!out.program.emit(select)) return false;
            }
            // The base or exponent may alias the destination through a swizzle.
            if (tmp != dreg) {
                Instruction mov{};
                mov.vec4_mul.active = true;
                mov.vec4_mul.arg0_src = tmp;
                mov.vec4_mul.dest = dreg;
                mov.vec4_mul.mask = dmask;
                if (!out.program.emit(mov)) return false;
            }
            break;
        }
        case S::Op::kDiv: {
            const uint8_t scratch = alloc_reg();
            if (scratch == 0xFFu) return false;
            // RCP b -> scratch, then MUL a * scratch -> dreg
            uint8_t breg = 0u, bswz = kSwzXyzw;
            if (!ensure_general_reg(inst.src[1], breg, bswz)) return false;
            for (uint8_t c = 0u; c < 4u; ++c) {
                if (!((dmask >> c) & 1u)) continue;
                Instruction rcp{};
                rcp.combine.active = true;
                rcp.combine.op = CombineOp::kRcp;
                rcp.combine.arg0_src = uint8_t(breg * 4u + ((bswz >> (c * 2u)) & 3u));
                rcp.combine.arg0_abs = inst.src[1].abs;
                rcp.combine.arg0_neg = inst.src[1].neg;
                rcp.combine.dest = uint8_t(scratch * 4u + c);
                if (!out.program.emit(rcp)) return false;
            }
            Instruction mul{};
            ResolvedSrc a;
            if (!resolve_src(mul, inst.src[0], a)) return false;
            mul.vec4_mul.active = true;
            mul.vec4_mul.op = MulOp::kMul;
            mul.vec4_mul.arg0_src = a.reg; mul.vec4_mul.arg0_swz = a.swz;
            mul.vec4_mul.arg0_abs = a.abs; mul.vec4_mul.arg0_neg = a.neg;
            mul.vec4_mul.arg1_src = scratch;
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
            if (!ensure_general_reg(inst.src[0], creg, cswz)) return false;
            uint8_t treg = 0u, tswz = kSwzXyzw;
            if (!ensure_general_reg(inst.src[1], treg, tswz)) return false;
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
                if (!ensure_general_reg(inst.src[2], freg, fswz)) return false;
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
