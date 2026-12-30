// ARM Mali Midgard VLIW shader compiler (gpu::shader::Module -> 128-bit VLIW bundles)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/mali-midgard/midgard_shader.h"

namespace fb::midgard {

namespace {

using namespace gpu::shader;
using namespace isa;

constexpr uint8_t kScratch0 = 13u;
constexpr uint8_t kScratch1 = 14u;
constexpr uint8_t kScratch2 = 15u;
constexpr uint8_t kMaxAllocRegs = 13u; // r0..r12 available for temps & outputs

inline uint32_t f32_u32(float f) {
    uint32_t u = 0;
    __builtin_memcpy(&u, &f, sizeof(u));
    return u;
}

uint8_t tex_dim_for(TexTarget t) {
    switch (t) {
    case TexTarget::k1D:
    case TexTarget::k1DArray:
    case TexTarget::kShadow1D:
    case TexTarget::kShadow1DArray:
    case TexTarget::kBuffer:
        return 1u;
    case TexTarget::k3D:
        return 3u;
    case TexTarget::kCube:
    case TexTarget::kCubeArray:
    case TexTarget::kShadowCube:
    case TexTarget::kShadowCubeArray:
        return 0u;
    default:
        return 2u;
    }
}

uint8_t sampler_type_for(TexRet r) {
    switch (r) {
    case TexRet::kUint: return kSamplerUint;
    case TexRet::kInt:  return kSamplerSint;
    default:            return kSamplerFloat;
    }
}

struct BundleRec {
    uint32_t byte_off = 0;
    uint32_t qw_off = 0;
    uint32_t qws = 0;
    uint8_t  tag = kTagBreak;
};

struct BranchFixup {
    uint32_t bundle_idx = 0;
    uint32_t br_byte_off = 0; // byte offset of 48-bit extended branch inside code[]
    uint32_t target_bundle = 0xFFFFFFFFu;
    BranchOp op = BranchOp::kCond;
    Cond     cond = Cond::kAlways;
};

struct IfFrame {
    uint32_t if_fixup = 0;
    uint32_t else_fixup = 0xFFFFFFFFu;
    bool     has_else = false;
};

struct LoopFrame {
    uint32_t start_bundle = 0;
    uint32_t first_break = 0; // index into break_fixups
};

struct Compiler {
    const Module& mod;
    CompiledMidgardShader& out;

    uint8_t temp_base = 0u;
    uint8_t out_base = 0u;
    uint8_t max_reg = 0u;
    uint32_t total_qws = 0u;

    // Input/output slot maps
    uint8_t in_vary_slot[kMaxIo]{};
    uint8_t in_attr_slot[kMaxIo]{};
    uint8_t out_vary_slot[kMaxIo]{};

    gpu::Vec<BundleRec> bundles;
    gpu::Vec<BranchFixup> fixups;
    gpu::Vec<IfFrame> if_stack;
    gpu::Vec<LoopFrame> loop_stack;
    gpu::Vec<uint32_t> break_fixups;

    const char* err = nullptr;

    Compiler(const Module& m, CompiledMidgardShader& o) : mod(m), out(o) {
        for (uint32_t i = 0; i < kMaxIo; ++i) {
            in_vary_slot[i] = 0xFFu;
            in_attr_slot[i] = 0xFFu;
            out_vary_slot[i] = 0xFFu;
        }
    }

    bool fail(const char* msg) {
        if (!err) err = msg;
        return false;
    }

    void touch_reg(uint8_t r) {
        if (r < kMaxWorkRegs && r > max_reg) max_reg = r;
    }

    uint8_t temp_reg(uint32_t idx) {
        const uint8_t r = static_cast<uint8_t>(temp_base + idx);
        touch_reg(r);
        return r;
    }

    uint8_t output_reg(uint32_t idx) {
        const uint8_t r = static_cast<uint8_t>(out_base + idx);
        touch_reg(r);
        return r;
    }

    bool append_bytes(const uint8_t* data, uint32_t n) {
        for (uint32_t i = 0; i < n; ++i) {
            if (!out.code.push(data[i])) return fail("OOM shader code");
        }
        return true;
    }

    bool emit_alu(const AluBundle& b, uint32_t* out_bundle_idx = nullptr, uint32_t* out_br_ext_off = nullptr) {
        uint8_t buf[64]{};
        uint8_t tag = kTagBreak;
        const uint32_t n = b.encode(buf, tag, kTagBreak);
        const uint32_t byte_off = static_cast<uint32_t>(out.code.size());
        const uint32_t idx = static_cast<uint32_t>(bundles.size());
        if (!append_bytes(buf, n)) return false;
        const uint32_t qws = n / 16u;
        if (!bundles.push(BundleRec{byte_off, total_qws, qws, tag})) return fail("OOM bundles");
        total_qws += qws;
        if (out_bundle_idx) *out_bundle_idx = idx;
        if (out_br_ext_off && b.has_br_ext) {
            // Compute byte offset of the 48-bit extended branch inside this bundle
            uint32_t off = 4u;
            if (b.has_vmul) off += 2u;
            if (b.has_sadd) off += 2u;
            if (b.has_vadd) off += 2u;
            if (b.has_smul) off += 2u;
            if (b.has_vlut) off += 2u;
            if (b.has_vmul) off += 6u;
            if (b.has_sadd) off += 4u;
            if (b.has_vadd) off += 6u;
            if (b.has_smul) off += 4u;
            if (b.has_vlut) off += 6u;
            if (b.has_br_compact) off += 2u;
            *out_br_ext_off = byte_off + off;
        }
        return true;
    }

    bool emit_ldst(const LdStWord& w0, const LdStWord& w1 = make_ldst_nop()) {
        uint8_t buf[16]{};
        pack_ldst_bundle(buf, w0, w1, kTagBreak);
        const uint32_t byte_off = static_cast<uint32_t>(out.code.size());
        if (!append_bytes(buf, 16u)) return false;
        if (!bundles.push(BundleRec{byte_off, total_qws, 1u, kTagLdSt4})) return fail("OOM bundles");
        total_qws += 1u;
        return true;
    }

    bool emit_tex(const TexWord& t) {
        uint8_t buf[16]{};
        t.encode(buf, kTagBreak);
        const uint32_t byte_off = static_cast<uint32_t>(out.code.size());
        if (!append_bytes(buf, 16u)) return false;
        if (!bundles.push(BundleRec{byte_off, total_qws, 1u, t.tag})) return fail("OOM bundles");
        total_qws += 1u;
        return true;
    }

    bool emit_barrier() {
        uint8_t buf[16]{};
        pack_barrier_bundle(buf, kTagBreak);
        const uint32_t byte_off = static_cast<uint32_t>(out.code.size());
        if (!append_bytes(buf, 16u)) return false;
        if (!bundles.push(BundleRec{byte_off, total_qws, 1u, kTagTex4Barrier})) return fail("OOM bundles");
        total_qws += 1u;
        return true;
    }

    // Emit single-unit VMUL or VADD move
    bool emit_mov(uint8_t dst, uint8_t src, uint8_t swz = kSwzXYZW, uint8_t mask4 = 0xFu,
                  uint8_t float_mod = 0u, bool sat = false, bool is_int = false) {
        touch_reg(dst);
        touch_reg(src);
        AluBundle b{};
        b.has_vmul = true;
        b.vmul.op = is_int ? AluOp::kIMov : AluOp::kFMov;
        b.vmul.src1_reg = kRegUnused;
        b.vmul.src2_reg = src;
        b.vmul.dst_reg = dst;
        b.vmul.src2 = pack_vec_src(swz, is_int ? 0u : float_mod);
        b.vmul.outmod = is_int ? kOutModIntKeepLo : (sat ? kOutModClamp0_1 : kOutModNone);
        b.vmul.mask8 = expand_mask32(mask4);
        return emit_alu(b);
    }

    // Load a 128-bit embedded constant into dst
    bool emit_const_vec4(uint8_t dst, uint32_t c0, uint32_t c1, uint32_t c2, uint32_t c3, uint8_t mask4 = 0xFu) {
        touch_reg(dst);
        AluBundle b{};
        b.has_vmul = true;
        b.has_const = true;
        b.consts[0] = c0;
        b.consts[1] = c1;
        b.consts[2] = c2;
        b.consts[3] = c3;
        b.vmul.op = AluOp::kIMov;
        b.vmul.src1_reg = kRegUnused;
        b.vmul.src2_reg = kRegConstant;
        b.vmul.dst_reg = dst;
        b.vmul.src2 = pack_vec_src(kSwzXYZW, 0u);
        b.vmul.outmod = kOutModIntKeepLo;
        b.vmul.mask8 = expand_mask32(mask4);
        return emit_alu(b);
    }

    // Stage an IR Src into a work register (may return existing reg directly if kTemp/kOutput with no load needed)
    bool load_src(const Src& s, uint8_t scratch, uint8_t& out_reg, uint8_t& out_swz, uint8_t& out_mod,
                  bool is_float_op) {
        out_swz = s.swizzle;
        out_mod = is_float_op ? static_cast<uint8_t>((s.abs ? kFloatModAbs : 0u) | (s.neg ? kFloatModNeg : 0u)) : 0u;
        if (s.rel != kNoRel) return fail("indirect operand indexing unsupported");

        switch (s.file) {
        case File::kTemp:
            out_reg = temp_reg(s.index);
            return true;
        case File::kOutput:
            out_reg = output_reg(s.index);
            return true;
        case File::kImm: {
            if (s.index * 4u + 3u >= mod.imm.size()) return fail("imm index out of range");
            const uint32_t base = s.index * 4u;
            if (!emit_const_vec4(scratch, mod.imm[base], mod.imm[base + 1u], mod.imm[base + 2u], mod.imm[base + 3u])) {
                return false;
            }
            out_reg = scratch;
            return true;
        }
        case File::kConst: {
            const uint32_t ubo = s.buf;
            if (ubo >= kSysUboSlot) return fail("UBO binding exceeds Midgard limit");
            if (ubo + 1u > out.ubo_count) out.ubo_count = static_cast<uint8_t>(ubo + 1u);
            touch_reg(scratch);
            if (!emit_ldst(make_ld_ubo128_imm(scratch, ubo, s.index))) return false;
            out_reg = scratch;
            return true;
        }
        case File::kInput: {
            if (s.index >= mod.inputs.size()) return fail("input index out of range");
            const Io& io = mod.inputs[s.index];
            touch_reg(scratch);
            if (mod.stage == Stage::kVertex) {
                if (io.sem == Sem::kVertexId || io.sem == Sem::kInstanceId) {
                    const uint8_t slot = in_attr_slot[s.index];
                    if (!emit_ldst(make_ld_attr(scratch, slot, 0x1u, LdStOp::kLdAttr32I))) return false;
                } else {
                    const uint8_t slot = in_attr_slot[s.index];
                    if (!emit_ldst(make_ld_attr(scratch, slot, 0xFu, LdStOp::kLdAttr32))) return false;
                }
            } else if (mod.stage == Stage::kFragment) {
                if (io.sem == Sem::kFragCoord) {
                    // Special varying selector 37 (FragCoord)
                    if (!emit_ldst(make_ld_special(scratch, 37u, 0xFu, LdStOp::kLdSpecial32F))) return false;
                } else if (io.sem == Sem::kFrontFace) {
                    if (!emit_ldst(make_ld_special(scratch, 38u, 0x1u, LdStOp::kLdSpecial32I))) return false;
                } else {
                    const uint8_t slot = in_vary_slot[s.index];
                    const bool flat = (io.interp == Interp::kFlat);
                    const bool persp = (io.interp == Interp::kSmooth);
                    if (!emit_ldst(make_ld_vary(scratch, slot, flat, persp, 0xFu, LdStOp::kLdVary32))) return false;
                }
            } else if (mod.stage == Stage::kCompute) {
                if (io.sem == Sem::kLocalId) {
                    if (!emit_ldst(make_ldst_mov(scratch, kLdStRegLocalId, 0x7u))) return false;
                } else if (io.sem == Sem::kGroupId) {
                    if (!emit_ldst(make_ldst_mov(scratch, kLdStRegGroupId, 0x7u))) return false;
                } else if (io.sem == Sem::kGlobalId) {
                    if (!emit_ldst(make_ldst_mov(scratch, kLdStRegGlobalId, 0x7u))) return false;
                } else if (io.sem == Sem::kNumGroups) {
                    // Stored in sys UBO vec4 32
                    out.uses_sys_ubo = true;
                    if (!emit_ldst(make_ld_ubo128_imm(scratch, kSysUboSlot, 32u, 0x7u))) return false;
                } else if (io.sem == Sem::kLocalIndex) {
                    // Flattened local index: local.x + local.y * lx + local.z * (lx * ly)
                    if (!emit_ldst(make_ldst_mov(scratch, kLdStRegLocalId, 0x7u))) return false;
                    const uint32_t lx = mod.local_size[0] ? mod.local_size[0] : 1u;
                    const uint32_t ly = mod.local_size[1] ? mod.local_size[1] : 1u;
                    if (ly > 1u || mod.local_size[2] > 1u) {
                        // t = scratch.y * lx; scratch.x += t; t = scratch.z * (lx*ly); scratch.x += t
                        if (!emit_const_vec4(kScratch2, lx, lx * ly, 0u, 0u)) return false;
                        AluBundle m1{};
                        m1.has_vmul = true;
                        m1.vmul.op = AluOp::kIMul;
                        m1.vmul.src1_reg = scratch;
                        m1.vmul.src2_reg = kScratch2;
                        m1.vmul.dst_reg = kScratch2;
                        m1.vmul.src1 = pack_vec_src(swizzle4(1, 2, 0, 0));
                        m1.vmul.src2 = pack_vec_src(kSwzXYZW);
                        m1.vmul.outmod = kOutModIntKeepLo;
                        m1.vmul.mask8 = expand_mask32(0x3u);
                        if (!emit_alu(m1)) return false;
                        AluBundle a1{};
                        a1.has_vmul = true;
                        a1.vmul.op = AluOp::kIAdd;
                        a1.vmul.src1_reg = scratch;
                        a1.vmul.src2_reg = kScratch2;
                        a1.vmul.dst_reg = scratch;
                        a1.vmul.src1 = pack_vec_src(kSwzXXXX);
                        a1.vmul.src2 = pack_vec_src(kSwzXXXX);
                        a1.vmul.outmod = kOutModIntKeepLo;
                        a1.vmul.mask8 = expand_mask32(0x1u);
                        a1.has_vadd = true;
                        a1.vadd.op = AluOp::kIAdd;
                        a1.vadd.src1_reg = scratch;
                        a1.vadd.src2_reg = kScratch2;
                        a1.vadd.dst_reg = scratch;
                        a1.vadd.src1 = pack_vec_src(kSwzXXXX);
                        a1.vadd.src2 = pack_vec_src(kSwzYYYY);
                        a1.vadd.outmod = kOutModIntKeepLo;
                        a1.vadd.mask8 = expand_mask32(0x1u);
                        if (!emit_alu(a1)) return false;
                    }
                } else {
                    return fail("unsupported compute input semantic");
                }
            } else {
                return fail("unsupported shader stage");
            }
            out_reg = scratch;
            return true;
        }
        default:
            return fail("unsupported source file");
        }
    }

    bool resolve_dst(const Dst& d, uint8_t& out_reg) {
        if (d.rel != kNoRel) return fail("indirect dst indexing unsupported");
        if (d.file == File::kTemp) {
            out_reg = temp_reg(d.index);
            return true;
        }
        if (d.file == File::kOutput) {
            out_reg = output_reg(d.index);
            return true;
        }
        return fail("unsupported dst file");
    }

    bool emit_vec_binop(AluOp op, bool use_vadd, const Inst& inst, bool is_float, bool swap_srcs = false) {
        uint8_t dst = 0u, r0 = 0u, r1 = 0u, sw0 = 0u, sw1 = 0u, m0 = 0u, m1 = 0u;
        if (!resolve_dst(inst.dst, dst)) return false;
        if (!load_src(inst.src[0], kScratch0, r0, sw0, m0, is_float)) return false;
        if (!load_src(inst.src[1], kScratch1, r1, sw1, m1, is_float)) return false;
        if (swap_srcs) {
            const uint8_t tr = r0; r0 = r1; r1 = tr;
            const uint8_t ts = sw0; sw0 = sw1; sw1 = ts;
            const uint8_t tm = m0; m0 = m1; m1 = tm;
        }
        AluBundle b{};
        VecAlu& u = use_vadd ? b.vadd : b.vmul;
        if (use_vadd) b.has_vadd = true;
        else b.has_vmul = true;
        u.op = op;
        u.src1_reg = r0;
        u.src2_reg = r1;
        u.dst_reg = dst;
        u.src1 = pack_vec_src(sw0, m0);
        u.src2 = pack_vec_src(sw1, m1);
        u.outmod = is_float ? (inst.dst.sat ? kOutModClamp0_1 : kOutModNone) : kOutModIntKeepLo;
        u.mask8 = expand_mask32(inst.dst.mask);
        return emit_alu(b);
    }

    // VLUT scalarized per-lane unary op (frcp, frsqrt, fsqrt, fexp2, flog2, fsinpi, fcospi)
    bool emit_vlut_unary(AluOp op, const Inst& inst, float pre_scale = 0.0f) {
        uint8_t dst = 0u, r0 = 0u, sw0 = 0u, m0 = 0u;
        if (!resolve_dst(inst.dst, dst)) return false;
        if (!load_src(inst.src[0], kScratch0, r0, sw0, m0, true)) return false;
        if (pre_scale != 0.0f) {
            const uint32_t s = f32_u32(pre_scale);
            if (!emit_const_vec4(kScratch1, s, s, s, s)) return false;
            AluBundle bm{};
            bm.has_vmul = true;
            bm.vmul.op = AluOp::kFMul;
            bm.vmul.src1_reg = r0;
            bm.vmul.src2_reg = kScratch1;
            bm.vmul.dst_reg = kScratch0;
            bm.vmul.src1 = pack_vec_src(sw0, m0);
            bm.vmul.src2 = pack_vec_src(kSwzXYZW, 0u);
            bm.vmul.mask8 = 0xFFu;
            if (!emit_alu(bm)) return false;
            r0 = kScratch0;
            sw0 = kSwzXYZW;
            m0 = 0u;
        }
        // Emit one VLUT bundle per enabled lane (Midgard VLUT is scalarized)
        for (uint8_t c = 0; c < 4u; ++c) {
            if ((inst.dst.mask & (1u << c)) == 0u) continue;
            const uint8_t sc = swz_comp(sw0, c);
            AluBundle b{};
            b.has_vlut = true;
            b.vlut.op = op;
            b.vlut.src1_reg = kRegUnused;
            b.vlut.src2_reg = r0;
            b.vlut.dst_reg = dst;
            b.vlut.src2 = pack_vec_src(swizzle4(sc, sc, sc, sc), m0);
            b.vlut.outmod = inst.dst.sat ? kOutModClamp0_1 : kOutModNone;
            b.vlut.mask8 = expand_mask32(static_cast<uint8_t>(1u << c));
            if (!emit_alu(b)) return false;
        }
        return true;
    }

    // VADD unary op (ffloor, fceil, ftrunc, froundeven, i2f, u2f, f2i, f2u)
    bool emit_vadd_unary(AluOp op, const Inst& inst, bool is_float_src, bool is_float_dst) {
        uint8_t dst = 0u, r0 = 0u, sw0 = 0u, m0 = 0u;
        if (!resolve_dst(inst.dst, dst)) return false;
        if (!load_src(inst.src[0], kScratch0, r0, sw0, m0, is_float_src)) return false;
        AluBundle b{};
        b.has_vadd = true;
        b.vadd.op = op;
        b.vadd.src1_reg = kRegUnused;
        b.vadd.src2_reg = r0;
        b.vadd.dst_reg = dst;
        b.vadd.src2 = pack_vec_src(sw0, m0);
        b.vadd.outmod = is_float_dst ? (inst.dst.sat ? kOutModClamp0_1 : kOutModNone) : kOutModIntKeepLo;
        b.vadd.mask8 = expand_mask32(inst.dst.mask);
        return emit_alu(b);
    }

    // Load 64-bit SSBO base pointer into r26.xy (from sys UBO) + byte offset into r26.z
    bool stage_ssbo_addr(uint8_t binding, const Src& addr_src) {
        if (binding >= 32u) return fail("SSBO binding >= 32");
        out.uses_sys_ubo = true;
        uint8_t r0 = 0u, sw0 = 0u, m0 = 0u;
        if (!load_src(addr_src, kScratch0, r0, sw0, m0, false)) return false;
        // Load SSBO descriptor vec4 (xy = 64-bit base ptr) into r26.xy
        if (!emit_ldst(make_ld_ubo128_imm(kRegLdStBase, kSysUboSlot, binding, 0x3u))) return false;
        // Move 32-bit byte offset into r26.z
        const uint8_t comp = swz_comp(sw0, 0u);
        return emit_mov(kRegLdStBase, r0, swizzle4(comp, comp, comp, comp), 0x4u, 0u, false, true);
    }

    bool compile_inst(const Inst& inst) {
        switch (inst.op) {
        case Op::kNop:
            return true;

        case Op::kMov: {
            uint8_t dst = 0u, r0 = 0u, sw0 = 0u, m0 = 0u;
            const bool fmod = inst.src[0].neg || inst.src[0].abs || inst.dst.sat;
            if (!resolve_dst(inst.dst, dst)) return false;
            if (!load_src(inst.src[0], kScratch0, r0, sw0, m0, fmod)) return false;
            return emit_mov(dst, r0, sw0, inst.dst.mask, m0, inst.dst.sat, !fmod);
        }

        case Op::kAdd: return emit_vec_binop(AluOp::kFAdd, true, inst, true);
        case Op::kMul: return emit_vec_binop(AluOp::kFMul, false, inst, true);
        case Op::kMin: return emit_vec_binop(AluOp::kFMin, true, inst, true);
        case Op::kMax: return emit_vec_binop(AluOp::kFMax, true, inst, true);

        case Op::kMad: {
            // Single VLIW bundle: VMUL fmul r24, s0, s1  +  VADD fadd dst, r24, s2
            uint8_t dst = 0u, r0 = 0u, r1 = 0u, r2 = 0u;
            uint8_t sw0 = 0u, sw1 = 0u, sw2 = 0u, m0 = 0u, m1 = 0u, m2 = 0u;
            if (!resolve_dst(inst.dst, dst)) return false;
            if (!load_src(inst.src[0], kScratch0, r0, sw0, m0, true)) return false;
            if (!load_src(inst.src[1], kScratch1, r1, sw1, m1, true)) return false;
            if (!load_src(inst.src[2], kScratch2, r2, sw2, m2, true)) return false;
            AluBundle b{};
            b.has_vmul = true;
            b.vmul.op = AluOp::kFMul;
            b.vmul.src1_reg = r0;
            b.vmul.src2_reg = r1;
            b.vmul.dst_reg = kRegUnused; // pipeline reg r24
            b.vmul.src1 = pack_vec_src(sw0, m0);
            b.vmul.src2 = pack_vec_src(sw1, m1);
            b.vmul.mask8 = 0xFFu;
            b.has_vadd = true;
            b.vadd.op = AluOp::kFAdd;
            b.vadd.src1_reg = kRegUnused; // reads r24 from VMUL in same bundle
            b.vadd.src2_reg = r2;
            b.vadd.dst_reg = dst;
            b.vadd.src1 = pack_vec_src(kSwzXYZW, 0u);
            b.vadd.src2 = pack_vec_src(sw2, m2);
            b.vadd.outmod = inst.dst.sat ? kOutModClamp0_1 : kOutModNone;
            b.vadd.mask8 = expand_mask32(inst.dst.mask);
            return emit_alu(b);
        }

        case Op::kDiv: {
            // rcp(s1) -> kScratch1, then fmul dst, s0, kScratch1
            uint8_t dst = 0u, r0 = 0u, r1 = 0u, sw0 = 0u, sw1 = 0u, m0 = 0u, m1 = 0u;
            if (!resolve_dst(inst.dst, dst)) return false;
            if (!load_src(inst.src[0], kScratch0, r0, sw0, m0, true)) return false;
            if (!load_src(inst.src[1], kScratch1, r1, sw1, m1, true)) return false;
            for (uint8_t c = 0; c < 4u; ++c) {
                if ((inst.dst.mask & (1u << c)) == 0u) continue;
                const uint8_t sc = swz_comp(sw1, c);
                AluBundle br{};
                br.has_vlut = true;
                br.vlut.op = AluOp::kFRcp;
                br.vlut.src1_reg = kRegUnused;
                br.vlut.src2_reg = r1;
                br.vlut.dst_reg = kScratch2;
                br.vlut.src2 = pack_vec_src(swizzle4(sc, sc, sc, sc), m1);
                br.vlut.mask8 = expand_mask32(static_cast<uint8_t>(1u << c));
                if (!emit_alu(br)) return false;
            }
            AluBundle bm{};
            bm.has_vmul = true;
            bm.vmul.op = AluOp::kFMul;
            bm.vmul.src1_reg = r0;
            bm.vmul.src2_reg = kScratch2;
            bm.vmul.dst_reg = dst;
            bm.vmul.src1 = pack_vec_src(sw0, m0);
            bm.vmul.src2 = pack_vec_src(kSwzXYZW, 0u);
            bm.vmul.outmod = inst.dst.sat ? kOutModClamp0_1 : kOutModNone;
            bm.vmul.mask8 = expand_mask32(inst.dst.mask);
            return emit_alu(bm);
        }

        case Op::kDp2:
        case Op::kDp3:
        case Op::kDp4: {
            uint8_t dst = 0u, r0 = 0u, r1 = 0u, sw0 = 0u, sw1 = 0u, m0 = 0u, m1 = 0u;
            if (!resolve_dst(inst.dst, dst)) return false;
            if (!load_src(inst.src[0], kScratch0, r0, sw0, m0, true)) return false;
            if (!load_src(inst.src[1], kScratch1, r1, sw1, m1, true)) return false;
            if (inst.op == Op::kDp2) {
                // DP2: VMUL (s0.xy * s1.xy) -> r24; VADD (r24.x + r24.y) -> dst
                AluBundle b{};
                b.has_vmul = true;
                b.vmul.op = AluOp::kFMul;
                b.vmul.src1_reg = r0;
                b.vmul.src2_reg = r1;
                b.vmul.dst_reg = kRegUnused;
                b.vmul.src1 = pack_vec_src(sw0, m0);
                b.vmul.src2 = pack_vec_src(sw1, m1);
                b.vmul.mask8 = expand_mask32(0x3u);
                b.has_vadd = true;
                b.vadd.op = AluOp::kFAdd;
                b.vadd.src1_reg = kRegUnused;
                b.vadd.src2_reg = kRegUnused;
                b.vadd.dst_reg = dst;
                b.vadd.src1 = pack_vec_src(kSwzXXXX);
                b.vadd.src2 = pack_vec_src(kSwzYYYY);
                b.vadd.outmod = inst.dst.sat ? kOutModClamp0_1 : kOutModNone;
                b.vadd.mask8 = expand_mask32(inst.dst.mask);
                return emit_alu(b);
            }
            // DP3 / DP4 native Midgard VMUL fdot3 / fdot4 -> scalar in .x, broadcast to dst.mask
            AluBundle b{};
            b.has_vmul = true;
            b.vmul.op = (inst.op == Op::kDp3) ? AluOp::kFDot3 : AluOp::kFDot4;
            b.vmul.src1_reg = r0;
            b.vmul.src2_reg = r1;
            b.vmul.dst_reg = kRegUnused;
            b.vmul.src1 = pack_vec_src(sw0, m0);
            b.vmul.src2 = pack_vec_src(sw1, m1);
            b.vmul.mask8 = expand_mask32(0x1u);
            b.has_vadd = true;
            b.vadd.op = AluOp::kFMov;
            b.vadd.src1_reg = kRegUnused;
            b.vadd.src2_reg = kRegUnused;
            b.vadd.dst_reg = dst;
            b.vadd.src2 = pack_vec_src(kSwzXXXX);
            b.vadd.outmod = inst.dst.sat ? kOutModClamp0_1 : kOutModNone;
            b.vadd.mask8 = expand_mask32(inst.dst.mask);
            return emit_alu(b);
        }

        case Op::kRcp:   return emit_vlut_unary(AluOp::kFRcp, inst);
        case Op::kRsq:   return emit_vlut_unary(AluOp::kFRsqrt, inst);
        case Op::kSqrt:  return emit_vlut_unary(AluOp::kFSqrt, inst);
        case Op::kExp2:  return emit_vlut_unary(AluOp::kFExp2, inst);
        case Op::kLog2:  return emit_vlut_unary(AluOp::kFLog2, inst);
        case Op::kSin:   return emit_vlut_unary(AluOp::kFSinPi, inst, 0.31830988618f); // 1/pi
        case Op::kCos:   return emit_vlut_unary(AluOp::kFCosPi, inst, 0.31830988618f); // 1/pi

        case Op::kPow: {
            // exp2(log2(s0) * s1)
            uint8_t dst = 0u, r0 = 0u, r1 = 0u, sw0 = 0u, sw1 = 0u, m0 = 0u, m1 = 0u;
            if (!resolve_dst(inst.dst, dst)) return false;
            if (!load_src(inst.src[0], kScratch0, r0, sw0, m0, true)) return false;
            if (!load_src(inst.src[1], kScratch1, r1, sw1, m1, true)) return false;
            for (uint8_t c = 0; c < 4u; ++c) {
                if ((inst.dst.mask & (1u << c)) == 0u) continue;
                const uint8_t sc = swz_comp(sw0, c);
                AluBundle bl{};
                bl.has_vlut = true;
                bl.vlut.op = AluOp::kFLog2;
                bl.vlut.src2_reg = r0;
                bl.vlut.dst_reg = kScratch2;
                bl.vlut.src2 = pack_vec_src(swizzle4(sc, sc, sc, sc), m0);
                bl.vlut.mask8 = expand_mask32(static_cast<uint8_t>(1u << c));
                if (!emit_alu(bl)) return false;
            }
            AluBundle bm{};
            bm.has_vmul = true;
            bm.vmul.op = AluOp::kFMul;
            bm.vmul.src1_reg = kScratch2;
            bm.vmul.src2_reg = r1;
            bm.vmul.dst_reg = kScratch2;
            bm.vmul.src1 = pack_vec_src(kSwzXYZW);
            bm.vmul.src2 = pack_vec_src(sw1, m1);
            bm.vmul.mask8 = expand_mask32(inst.dst.mask);
            if (!emit_alu(bm)) return false;
            for (uint8_t c = 0; c < 4u; ++c) {
                if ((inst.dst.mask & (1u << c)) == 0u) continue;
                AluBundle be{};
                be.has_vlut = true;
                be.vlut.op = AluOp::kFExp2;
                be.vlut.src2_reg = kScratch2;
                be.vlut.dst_reg = dst;
                be.vlut.src2 = pack_vec_src(swizzle4(c, c, c, c));
                be.vlut.outmod = inst.dst.sat ? kOutModClamp0_1 : kOutModNone;
                be.vlut.mask8 = expand_mask32(static_cast<uint8_t>(1u << c));
                if (!emit_alu(be)) return false;
            }
            return true;
        }

        case Op::kFloor: return emit_vadd_unary(AluOp::kFFloor, inst, true, true);
        case Op::kCeil:  return emit_vadd_unary(AluOp::kFCeil, inst, true, true);
        case Op::kTrunc: return emit_vadd_unary(AluOp::kFTrunc, inst, true, true);
        case Op::kRound: return emit_vadd_unary(AluOp::kFRoundEven, inst, true, true);

        case Op::kFract: {
            uint8_t dst = 0u, r0 = 0u, sw0 = 0u, m0 = 0u;
            if (!resolve_dst(inst.dst, dst)) return false;
            if (!load_src(inst.src[0], kScratch0, r0, sw0, m0, true)) return false;
            AluBundle bf{};
            bf.has_vadd = true;
            bf.vadd.op = AluOp::kFFloor;
            bf.vadd.src2_reg = r0;
            bf.vadd.dst_reg = kScratch1;
            bf.vadd.src2 = pack_vec_src(sw0, m0);
            bf.vadd.mask8 = expand_mask32(inst.dst.mask);
            if (!emit_alu(bf)) return false;
            AluBundle bs{};
            bs.has_vadd = true;
            bs.vadd.op = AluOp::kFAdd;
            bs.vadd.src1_reg = r0;
            bs.vadd.src2_reg = kScratch1;
            bs.vadd.dst_reg = dst;
            bs.vadd.src1 = pack_vec_src(sw0, m0);
            bs.vadd.src2 = pack_vec_src(kSwzXYZW, kFloatModNeg);
            bs.vadd.outmod = inst.dst.sat ? kOutModClamp0_1 : kOutModNone;
            bs.vadd.mask8 = expand_mask32(inst.dst.mask);
            return emit_alu(bs);
        }

        case Op::kSign: {
            // (s0 > 0 ? 1.0 : 0.0) - (s0 < 0 ? 1.0 : 0.0) using Midgard csel
            uint8_t dst = 0u, r0 = 0u, sw0 = 0u, m0 = 0u;
            if (!resolve_dst(inst.dst, dst)) return false;
            if (!load_src(inst.src[0], kScratch0, r0, sw0, m0, true)) return false;
            if (!emit_const_vec4(kScratch1, f32_u32(0.0f), f32_u32(1.0f), f32_u32(-1.0f), 0u)) return false;
            // pos: flt(0, s0) -> csel(1.0, 0.0)
            AluBundle bp{};
            bp.has_vmul = true;
            bp.vmul.op = AluOp::kFLt;
            bp.vmul.src1_reg = kScratch1;
            bp.vmul.src2_reg = r0;
            bp.vmul.dst_reg = kRegSelect;
            bp.vmul.src1 = pack_vec_src(kSwzXXXX);
            bp.vmul.src2 = pack_vec_src(sw0, m0);
            bp.vmul.mask8 = 0xFFu;
            bp.has_vadd = true;
            bp.vadd.op = AluOp::kFCselV;
            bp.vadd.src1_reg = kScratch1;
            bp.vadd.src2_reg = kScratch1;
            bp.vadd.dst_reg = kScratch2;
            bp.vadd.src1 = pack_vec_src(kSwzYYYY);
            bp.vadd.src2 = pack_vec_src(kSwzXXXX);
            bp.vadd.mask8 = 0xFFu;
            if (!emit_alu(bp)) return false;
            // neg: flt(s0, 0) -> csel(-1.0, kScratch2)
            AluBundle bn{};
            bn.has_vmul = true;
            bn.vmul.op = AluOp::kFLt;
            bn.vmul.src1_reg = r0;
            bn.vmul.src2_reg = kScratch1;
            bn.vmul.dst_reg = kRegSelect;
            bn.vmul.src1 = pack_vec_src(sw0, m0);
            bn.vmul.src2 = pack_vec_src(kSwzXXXX);
            bn.vmul.mask8 = 0xFFu;
            bn.has_vadd = true;
            bn.vadd.op = AluOp::kFCselV;
            bn.vadd.src1_reg = kScratch1;
            bn.vadd.src2_reg = kScratch2;
            bn.vadd.dst_reg = dst;
            bn.vadd.src1 = pack_vec_src(kSwzZZZZ);
            bn.vadd.src2 = pack_vec_src(kSwzXYZW);
            bn.vadd.outmod = inst.dst.sat ? kOutModClamp0_1 : kOutModNone;
            bn.vadd.mask8 = expand_mask32(inst.dst.mask);
            return emit_alu(bn);
        }

        case Op::kDdx:
        case Op::kDdy: {
            uint8_t dst = 0u, r0 = 0u, sw0 = 0u, m0 = 0u;
            if (!resolve_dst(inst.dst, dst)) return false;
            if (!load_src(inst.src[0], kScratch0, r0, sw0, m0, true)) return false;
            if (!emit_mov(kRegTexBase, r0, sw0, 0xFu, m0, false, false)) return false;
            TexWord tw{};
            tw.tag = kTagTex4;
            tw.op = TexOp::kDerivative;
            tw.mode = (inst.op == Op::kDdx) ? kTexModeDfdx : kTexModeDfdy;
            tw.mask = inst.dst.mask;
            tw.outmod = inst.dst.sat ? kOutModClamp0_1 : kOutModNone;
            if (!emit_tex(tw)) return false;
            out.uses_tex = true;
            return emit_mov(dst, kRegTexBase, kSwzXYZW, inst.dst.mask, 0u, false, false);
        }

        case Op::kSlt: return emit_vec_binop(AluOp::kFLt, false, inst, true, false);
        case Op::kSle: return emit_vec_binop(AluOp::kFLe, false, inst, true, false);
        case Op::kSeq: return emit_vec_binop(AluOp::kFEq, false, inst, true, false);
        case Op::kSne: return emit_vec_binop(AluOp::kFNe, false, inst, true, false);
        case Op::kSge: return emit_vec_binop(AluOp::kFLe, false, inst, true, true);
        case Op::kSgt: return emit_vec_binop(AluOp::kFLt, false, inst, true, true);

        case Op::kIAdd: return emit_vec_binop(AluOp::kIAdd, false, inst, false);
        case Op::kISub: return emit_vec_binop(AluOp::kISub, false, inst, false);
        case Op::kIMul: return emit_vec_binop(AluOp::kIMul, false, inst, false);
        case Op::kIMin: return emit_vec_binop(AluOp::kIMin, true, inst, false);
        case Op::kIMax: return emit_vec_binop(AluOp::kIMax, true, inst, false);
        case Op::kUMin: return emit_vec_binop(AluOp::kUMin, true, inst, false);
        case Op::kUMax: return emit_vec_binop(AluOp::kUMax, true, inst, false);
        case Op::kShl:  return emit_vec_binop(AluOp::kIShl, true, inst, false);
        case Op::kIShr: return emit_vec_binop(AluOp::kIAsr, true, inst, false);
        case Op::kUShr: return emit_vec_binop(AluOp::kILsr, true, inst, false);
        case Op::kAnd:  return emit_vec_binop(AluOp::kIAnd, false, inst, false);
        case Op::kOr:   return emit_vec_binop(AluOp::kIOr, false, inst, false);
        case Op::kXor:  return emit_vec_binop(AluOp::kIXor, false, inst, false);

        case Op::kINeg: {
            uint8_t dst = 0u, r0 = 0u, sw0 = 0u, m0 = 0u;
            if (!resolve_dst(inst.dst, dst)) return false;
            if (!load_src(inst.src[0], kScratch0, r0, sw0, m0, false)) return false;
            if (!emit_const_vec4(kScratch1, 0u, 0u, 0u, 0u)) return false;
            AluBundle b{};
            b.has_vmul = true;
            b.vmul.op = AluOp::kISub;
            b.vmul.src1_reg = kScratch1;
            b.vmul.src2_reg = r0;
            b.vmul.dst_reg = dst;
            b.vmul.src1 = pack_vec_src(kSwzXXXX);
            b.vmul.src2 = pack_vec_src(sw0);
            b.vmul.outmod = kOutModIntKeepLo;
            b.vmul.mask8 = expand_mask32(inst.dst.mask);
            return emit_alu(b);
        }

        case Op::kIAbs: {
            // max(x, -x)
            uint8_t dst = 0u, r0 = 0u, sw0 = 0u, m0 = 0u;
            if (!resolve_dst(inst.dst, dst)) return false;
            if (!load_src(inst.src[0], kScratch0, r0, sw0, m0, false)) return false;
            if (!emit_const_vec4(kScratch1, 0u, 0u, 0u, 0u)) return false;
            AluBundle b{};
            b.has_vmul = true;
            b.vmul.op = AluOp::kISub;
            b.vmul.src1_reg = kScratch1;
            b.vmul.src2_reg = r0;
            b.vmul.dst_reg = kRegUnused;
            b.vmul.src1 = pack_vec_src(kSwzXXXX);
            b.vmul.src2 = pack_vec_src(sw0);
            b.vmul.outmod = kOutModIntKeepLo;
            b.vmul.mask8 = 0xFFu;
            b.has_vadd = true;
            b.vadd.op = AluOp::kIMax;
            b.vadd.src1_reg = r0;
            b.vadd.src2_reg = kRegUnused;
            b.vadd.dst_reg = dst;
            b.vadd.src1 = pack_vec_src(sw0);
            b.vadd.src2 = pack_vec_src(kSwzXYZW);
            b.vadd.outmod = kOutModIntKeepLo;
            b.vadd.mask8 = expand_mask32(inst.dst.mask);
            return emit_alu(b);
        }

        case Op::kNot: {
            // ~(x & x) via inand
            uint8_t dst = 0u, r0 = 0u, sw0 = 0u, m0 = 0u;
            if (!resolve_dst(inst.dst, dst)) return false;
            if (!load_src(inst.src[0], kScratch0, r0, sw0, m0, false)) return false;
            AluBundle b{};
            b.has_vmul = true;
            b.vmul.op = AluOp::kINand;
            b.vmul.src1_reg = r0;
            b.vmul.src2_reg = r0;
            b.vmul.dst_reg = dst;
            b.vmul.src1 = pack_vec_src(sw0);
            b.vmul.src2 = pack_vec_src(sw0);
            b.vmul.outmod = kOutModIntKeepLo;
            b.vmul.mask8 = expand_mask32(inst.dst.mask);
            return emit_alu(b);
        }

        case Op::kILt: return emit_vec_binop(AluOp::kILt, false, inst, false, false);
        case Op::kIGe: return emit_vec_binop(AluOp::kILe, false, inst, false, true);
        case Op::kIEq: return emit_vec_binop(AluOp::kIEq, false, inst, false, false);
        case Op::kINe: return emit_vec_binop(AluOp::kINe, false, inst, false, false);
        case Op::kULt: return emit_vec_binop(AluOp::kULt, false, inst, false, false);
        case Op::kUGe: return emit_vec_binop(AluOp::kULe, false, inst, false, true);

        case Op::kI2F: return emit_vadd_unary(AluOp::kI2FRte, inst, false, true);
        case Op::kU2F: return emit_vadd_unary(AluOp::kU2FRte, inst, false, true);
        case Op::kF2I: return emit_vadd_unary(AluOp::kF2IRtz, inst, true, false);
        case Op::kF2U: return emit_vadd_unary(AluOp::kF2URtz, inst, true, false);

        case Op::kSel: {
            // Single VLIW bundle: VMUL ine r31, s0, #0  +  VADD icsel_v dst, s1, s2
            uint8_t dst = 0u, r0 = 0u, r1 = 0u, r2 = 0u;
            uint8_t sw0 = 0u, sw1 = 0u, sw2 = 0u, m0 = 0u, m1 = 0u, m2 = 0u;
            if (!resolve_dst(inst.dst, dst)) return false;
            if (!load_src(inst.src[0], kScratch0, r0, sw0, m0, false)) return false;
            if (!load_src(inst.src[1], kScratch1, r1, sw1, m1, false)) return false;
            if (!load_src(inst.src[2], kScratch2, r2, sw2, m2, false)) return false;
            AluBundle b{};
            b.has_vmul = true;
            b.vmul.op = AluOp::kINe;
            b.vmul.src1_reg = r0;
            b.vmul.src2_imm = true;
            b.vmul.imm16 = 0u;
            b.vmul.dst_reg = kRegSelect;
            b.vmul.src1 = pack_vec_src(sw0);
            b.vmul.outmod = kOutModIntKeepLo;
            b.vmul.mask8 = 0xFFu;
            b.has_vadd = true;
            b.vadd.op = AluOp::kICselV;
            b.vadd.src1_reg = r1;
            b.vadd.src2_reg = r2;
            b.vadd.dst_reg = dst;
            b.vadd.src1 = pack_vec_src(sw1);
            b.vadd.src2 = pack_vec_src(sw2);
            b.vadd.outmod = kOutModIntKeepLo;
            b.vadd.mask8 = expand_mask32(inst.dst.mask);
            return emit_alu(b);
        }

        case Op::kTex:
        case Op::kTxb:
        case Op::kTxl:
        case Op::kTxp:
        case Op::kTxf: {
            uint8_t dst = 0u, r0 = 0u, sw0 = 0u, m0 = 0u;
            if (!resolve_dst(inst.dst, dst)) return false;
            const bool is_fetch = (inst.op == Op::kTxf);
            if (!load_src(inst.src[0], kScratch0, r0, sw0, m0, !is_fetch)) return false;

            if (inst.op == Op::kTxp) {
                // Perspective divide coords.xyz by coords.w into r28
                const uint8_t wc = swz_comp(sw0, 3u);
                AluBundle br{};
                br.has_vlut = true;
                br.vlut.op = AluOp::kFRcp;
                br.vlut.src2_reg = r0;
                br.vlut.dst_reg = kScratch1;
                br.vlut.src2 = pack_vec_src(swizzle4(wc, wc, wc, wc), m0);
                br.vlut.mask8 = expand_mask32(0x1u);
                if (!emit_alu(br)) return false;
                AluBundle bm{};
                bm.has_vmul = true;
                bm.vmul.op = AluOp::kFMul;
                bm.vmul.src1_reg = r0;
                bm.vmul.src2_reg = kScratch1;
                bm.vmul.dst_reg = kRegTexBase;
                bm.vmul.src1 = pack_vec_src(sw0, m0);
                bm.vmul.src2 = pack_vec_src(kSwzXXXX);
                bm.vmul.mask8 = 0xFFu;
                if (!emit_alu(bm)) return false;
            } else {
                if (!emit_mov(kRegTexBase, r0, sw0, 0xFu, m0, false, is_fetch)) return false;
            }

            TexWord tw{};
            tw.tag = (mod.stage == Stage::kFragment) ? kTagTex4 : kTagTex4Vtx;
            tw.op = is_fetch ? TexOp::kFetch : (inst.op == Op::kTxl ? TexOp::kGradient : TexOp::kNormal);
            tw.dim = tex_dim_for(inst.target);
            tw.mask = inst.dst.mask;
            tw.outmod = inst.dst.sat ? kOutModClamp0_1 : kOutModNone;
            tw.sampler_handle = inst.unit;
            tw.texture_handle = inst.unit;
            // Find sampler return type from module declarations
            for (const auto& sp : mod.samplers) {
                if (sp.unit == inst.unit) {
                    tw.sampler_type = sampler_type_for(sp.ret);
                    break;
                }
            }
            if (inst.op == Op::kTxb || inst.op == Op::kTxl || inst.op == Op::kTxf) {
                uint8_t r1 = 0u, sw1 = 0u, m1 = 0u;
                if (!load_src(inst.src[1], kScratch1, r1, sw1, m1, !is_fetch)) return false;
                if (!emit_mov(kRegTexBase + 1u, r1, sw1, 0x1u, m1, false, is_fetch)) return false;
                tw.lod_reg = true;
                // midgard_tex_register_select: full=1, select=1 (r29), upper=0, comp=0 -> 0x03
                tw.bias = 0x03u;
            }
            if (!emit_tex(tw)) return false;
            out.uses_tex = true;
            if (uint16_t(inst.unit + 1u) > out.texture_count) out.texture_count = static_cast<uint16_t>(inst.unit + 1u);
            if (uint16_t(inst.unit + 1u) > out.sampler_count) out.sampler_count = static_cast<uint16_t>(inst.unit + 1u);
            return emit_mov(dst, kRegTexBase, kSwzXYZW, inst.dst.mask, 0u, false, true);
        }

        case Op::kLdG: {
            uint8_t dst = 0u;
            if (!resolve_dst(inst.dst, dst)) return false;
            if (!stage_ssbo_addr(inst.unit, inst.src[0])) return false;
            const LdStOp op = (inst.dst.mask == 0x1u) ? LdStOp::kLd32
                            : (inst.dst.mask == 0x3u) ? LdStOp::kLd64
                                                      : LdStOp::kLd128;
            return emit_ldst(make_ld_mem(op, dst, kLdStRegR26, 0u, kLdStRegR26, 2u, 0, inst.dst.mask));
        }

        case Op::kStG: {
            out.has_side_effects = true;
            if (!stage_ssbo_addr(inst.unit, inst.src[0])) return false;
            uint8_t r1 = 0u, sw1 = 0u, m1 = 0u;
            if (!load_src(inst.src[1], kScratch1, r1, sw1, m1, false)) return false;
            if (!emit_mov(kRegLdStBase + 1u, r1, sw1, 0xFu, 0u, false, true)) return false;
            const uint8_t mask = inst.dst.mask ? inst.dst.mask : 0xFu;
            const LdStOp op = (mask == 0x1u) ? LdStOp::kSt32
                            : (mask == 0x3u) ? LdStOp::kSt64
                                             : LdStOp::kSt128;
            return emit_ldst(make_st_mem(op, kRegLdStBase + 1u, kLdStRegR26, 0u, kLdStRegR26, 2u, 0, mask));
        }

        case Op::kLdS: {
            uint8_t dst = 0u, r0 = 0u, sw0 = 0u, m0 = 0u;
            if (!resolve_dst(inst.dst, dst)) return false;
            if (!load_src(inst.src[0], kScratch0, r0, sw0, m0, false)) return false;
            const uint8_t c0 = swz_comp(sw0, 0u);
            if (!emit_mov(kRegLdStBase, r0, swizzle4(c0, c0, c0, c0), 0x1u, 0u, false, true)) return false;
            const LdStOp op = (inst.dst.mask == 0x1u) ? LdStOp::kLd32
                            : (inst.dst.mask == 0x3u) ? LdStOp::kLd64
                                                      : LdStOp::kLd128;
            // WLS base pointer is in kLdStRegLocalPtr.zw (base_comp = 2)
            return emit_ldst(make_ld_mem(op, dst, kLdStRegLocalPtr, 2u, kLdStRegR26, 0u, 0, inst.dst.mask));
        }

        case Op::kStS: {
            out.has_side_effects = true;
            uint8_t r0 = 0u, sw0 = 0u, m0 = 0u, r1 = 0u, sw1 = 0u, m1 = 0u;
            if (!load_src(inst.src[0], kScratch0, r0, sw0, m0, false)) return false;
            if (!load_src(inst.src[1], kScratch1, r1, sw1, m1, false)) return false;
            const uint8_t c0 = swz_comp(sw0, 0u);
            if (!emit_mov(kRegLdStBase, r0, swizzle4(c0, c0, c0, c0), 0x1u, 0u, false, true)) return false;
            if (!emit_mov(kRegLdStBase + 1u, r1, sw1, 0xFu, 0u, false, true)) return false;
            const uint8_t mask = inst.dst.mask ? inst.dst.mask : 0xFu;
            const LdStOp op = (mask == 0x1u) ? LdStOp::kSt32
                            : (mask == 0x3u) ? LdStOp::kSt64
                                             : LdStOp::kSt128;
            return emit_ldst(make_st_mem(op, kRegLdStBase + 1u, kLdStRegLocalPtr, 2u, kLdStRegR26, 0u, 0, mask));
        }

        case Op::kAtomG:
        case Op::kAtomS: {
            out.has_side_effects = true;
            uint8_t dst = kScratch2;
            if (inst.dst.file != File::kNone && !resolve_dst(inst.dst, dst)) return false;
            uint8_t r1 = 0u, sw1 = 0u, m1 = 0u;
            if (!load_src(inst.src[1], kScratch1, r1, sw1, m1, false)) return false;
            if (inst.op == Op::kAtomG) {
                if (!stage_ssbo_addr(inst.unit, inst.src[0])) return false;
            } else {
                uint8_t r0 = 0u, sw0 = 0u, m0 = 0u;
                if (!load_src(inst.src[0], kScratch0, r0, sw0, m0, false)) return false;
                const uint8_t c0 = swz_comp(sw0, 0u);
                if (!emit_mov(kRegLdStBase, r0, swizzle4(c0, c0, c0, c0), 0x4u, 0u, false, true)) return false;
            }
            const uint8_t c1 = swz_comp(sw1, 0u);
            if (!emit_mov(kRegLdStBase + 1u, r1, swizzle4(c1, c1, c1, c1), 0x1u, 0u, false, true)) return false;
            LdStOp aop = LdStOp::kAtomicAdd;
            switch (inst.atom) {
            case AtomOp::kAdd:     aop = LdStOp::kAtomicAdd; break;
            case AtomOp::kAnd:     aop = LdStOp::kAtomicAnd; break;
            case AtomOp::kOr:      aop = LdStOp::kAtomicOr; break;
            case AtomOp::kXor:     aop = LdStOp::kAtomicXor; break;
            case AtomOp::kIMin:    aop = LdStOp::kAtomicIMin; break;
            case AtomOp::kUMin:    aop = LdStOp::kAtomicUMin; break;
            case AtomOp::kIMax:    aop = LdStOp::kAtomicIMax; break;
            case AtomOp::kUMax:    aop = LdStOp::kAtomicUMax; break;
            case AtomOp::kXchg:    aop = LdStOp::kAtomicXchg; break;
            case AtomOp::kCmpXchg: aop = LdStOp::kAtomicCmpXchg; break;
            }
            LdStWord w{};
            w.op = aop;
            w.reg = dst;
            w.mask = 0x1u;
            w.swizzle = (1u << 2) | 0u; // r27.x operand
            w.arg_reg = (inst.op == Op::kAtomG) ? kLdStRegR26 : kLdStRegLocalPtr;
            w.arg_comp = (inst.op == Op::kAtomG) ? 0u : 2u;
            w.bitsize_toggle = true;
            w.index_format = kIndexAddrU32;
            w.index_reg = kLdStRegR26;
            w.index_comp = 2u;
            return emit_ldst(w);
        }

        case Op::kBarrier:
        case Op::kMemBar:
            out.uses_barrier = true;
            return emit_barrier();

        case Op::kKill: {
            out.uses_discard = true;
            out.early_depth = false;
            AluBundle b{};
            if (inst.src[0].file != File::kNone) {
                uint8_t r0 = 0u, sw0 = 0u, m0 = 0u;
                if (!load_src(inst.src[0], kScratch0, r0, sw0, m0, false)) return false;
                const uint8_t c0 = swz_comp(sw0, 0u);
                b.has_vmul = true;
                b.vmul.op = AluOp::kINe;
                b.vmul.src1_reg = r0;
                b.vmul.src2_imm = true;
                b.vmul.imm16 = 0u;
                b.vmul.dst_reg = kRegSelect;
                b.vmul.src1 = pack_vec_src(swizzle4(c0, c0, c0, c0));
                b.vmul.outmod = kOutModIntKeepLo;
                b.vmul.mask8 = 0xFFu;
                b.has_br_compact = true;
                b.br_compact = pack_branch_cond_compact(BranchOp::kDiscard, 0u, 2, Cond::kTrue);
            } else {
                b.has_br_compact = true;
                b.br_compact = pack_branch_cond_compact(BranchOp::kDiscard, 0u, 2, Cond::kAlways);
            }
            return emit_alu(b);
        }

        case Op::kIf: {
            uint8_t r0 = 0u, sw0 = 0u, m0 = 0u;
            if (!load_src(inst.src[0], kScratch0, r0, sw0, m0, false)) return false;
            const uint8_t c0 = swz_comp(sw0, 0u);
            AluBundle b{};
            b.has_vmul = true;
            b.vmul.op = AluOp::kINe;
            b.vmul.src1_reg = r0;
            b.vmul.src2_imm = true;
            b.vmul.imm16 = 0u;
            b.vmul.dst_reg = kRegSelect;
            b.vmul.src1 = pack_vec_src(swizzle4(c0, c0, c0, c0));
            b.vmul.outmod = kOutModIntKeepLo;
            b.vmul.mask8 = 0xFFu;
            b.has_br_ext = true;
            b.br_ext = pack_branch_extended(BranchOp::kCond, kTagBreak, 0, Cond::kFalse);
            uint32_t bidx = 0u, broff = 0u;
            if (!emit_alu(b, &bidx, &broff)) return false;
            const uint32_t fidx = static_cast<uint32_t>(fixups.size());
            if (!fixups.push(BranchFixup{bidx, broff, 0xFFFFFFFFu, BranchOp::kCond, Cond::kFalse})) return fail("OOM fixups");
            if (!if_stack.push(IfFrame{fidx, 0xFFFFFFFFu, false})) return fail("OOM if_stack");
            return true;
        }

        case Op::kElse: {
            if (!if_stack.size()) return fail("unmatched ELSE");
            IfFrame& f = if_stack.back();
            AluBundle b{};
            b.has_br_ext = true;
            b.br_ext = pack_branch_extended(BranchOp::kCond, kTagBreak, 0, Cond::kAlways);
            uint32_t bidx = 0u, broff = 0u;
            if (!emit_alu(b, &bidx, &broff)) return false;
            const uint32_t efidx = static_cast<uint32_t>(fixups.size());
            if (!fixups.push(BranchFixup{bidx, broff, 0xFFFFFFFFu, BranchOp::kCond, Cond::kAlways})) return fail("OOM fixups");
            f.else_fixup = efidx;
            f.has_else = true;
            // Patch the IF branch to jump here (start of ELSE body)
            fixups[f.if_fixup].target_bundle = static_cast<uint32_t>(bundles.size());
            return true;
        }

        case Op::kEndIf: {
            if (!if_stack.size()) return fail("unmatched ENDIF");
            const IfFrame f = if_stack.back();
            if_stack.pop();
            const uint32_t target = static_cast<uint32_t>(bundles.size());
            fixups[f.has_else ? f.else_fixup : f.if_fixup].target_bundle = target;
            return true;
        }

        case Op::kLoop: {
            const uint32_t sb = static_cast<uint32_t>(bundles.size());
            const uint32_t fb = static_cast<uint32_t>(break_fixups.size());
            if (!loop_stack.push(LoopFrame{sb, fb})) return fail("OOM loop_stack");
            return true;
        }

        case Op::kBreak:
        case Op::kCont: {
            if (!loop_stack.size()) return fail("BREAK/CONT outside LOOP");
            AluBundle b{};
            b.has_br_ext = true;
            b.br_ext = pack_branch_extended(BranchOp::kCond, kTagBreak, 0, Cond::kAlways);
            uint32_t bidx = 0u, broff = 0u;
            if (!emit_alu(b, &bidx, &broff)) return false;
            const uint32_t fidx = static_cast<uint32_t>(fixups.size());
            const uint32_t target = (inst.op == Op::kCont) ? loop_stack.back().start_bundle : 0xFFFFFFFFu;
            if (!fixups.push(BranchFixup{bidx, broff, target, BranchOp::kCond, Cond::kAlways})) return fail("OOM fixups");
            if (inst.op == Op::kBreak) {
                if (!break_fixups.push(fidx)) return fail("OOM break_fixups");
            }
            return true;
        }

        case Op::kEndLoop: {
            if (!loop_stack.size()) return fail("unmatched ENDLOOP");
            const LoopFrame lf = loop_stack.back();
            loop_stack.pop();
            AluBundle b{};
            b.has_br_ext = true;
            b.br_ext = pack_branch_extended(BranchOp::kCond, kTagBreak, 0, Cond::kAlways);
            uint32_t bidx = 0u, broff = 0u;
            if (!emit_alu(b, &bidx, &broff)) return false;
            if (!fixups.push(BranchFixup{bidx, broff, lf.start_bundle, BranchOp::kCond, Cond::kAlways})) {
                return fail("OOM fixups");
            }
            const uint32_t end_target = static_cast<uint32_t>(bundles.size());
            while (break_fixups.size() > lf.first_break) {
                const uint32_t bf = break_fixups.back();
                break_fixups.pop();
                fixups[bf].target_bundle = end_target;
            }
            return true;
        }

        case Op::kRet:
            return true;

        default:
            return fail("unsupported shader IR op for Midgard");
        }
    }

    bool compile() {
        out = CompiledMidgardShader{};
        out.stage = mod.stage;
        out.early_depth = mod.early_depth || (mod.stage == Stage::kFragment);
        for (uint32_t i = 0; i < 3u; ++i) out.local_size[i] = mod.local_size[i] ? mod.local_size[i] : 1u;
        out.shared_bytes = mod.shared_bytes;

        if (mod.stage != Stage::kVertex && mod.stage != Stage::kFragment && mod.stage != Stage::kCompute) {
            return fail("Midgard supports VS, FS, and CS only");
        }

        // Map inputs & outputs
        uint8_t next_attr = 0u;
        uint8_t next_vary = 0u;
        for (uint32_t i = 0; i < mod.inputs.size(); ++i) {
            const Io& io = mod.inputs[i];
            if (mod.stage == Stage::kVertex) {
                if (next_attr >= kMaxMidgardAttribs) return fail("too many vertex attributes");
                in_attr_slot[i] = next_attr;
                out.attr_loc[next_attr] = io.index;
                if (io.sem == Sem::kVertexId) out.uses_vertex_id = true;
                if (io.sem == Sem::kInstanceId) out.uses_instance_id = true;
                ++next_attr;
            } else if (mod.stage == Stage::kFragment) {
                if (io.sem != Sem::kFragCoord && io.sem != Sem::kFrontFace) {
                    if (next_vary >= kMaxMidgardVaryings) return fail("too many fragment varyings");
                    in_vary_slot[i] = next_vary;
                    out.vary_sem[next_vary] = static_cast<uint8_t>(io.sem);
                    out.vary_sem_idx[next_vary] = io.index;
                    ++next_vary;
                }
            }
        }
        out.attrib_count = next_attr;

        if (mod.stage == Stage::kVertex) {
            // Position is always varying slot 0; user varyings start at 1
            uint8_t vs_vary = 1u;
            for (uint32_t i = 0; i < mod.outputs.size(); ++i) {
                const Io& io = mod.outputs[i];
                if (io.sem == Sem::kPosition) {
                    out.pos_out_idx = static_cast<uint8_t>(i);
                    out_vary_slot[i] = 0u;
                } else {
                    if (vs_vary >= kMaxMidgardVaryings) return fail("too many vertex outputs");
                    out_vary_slot[i] = vs_vary;
                    out.vary_sem[vs_vary - 1u] = static_cast<uint8_t>(io.sem);
                    out.vary_sem_idx[vs_vary - 1u] = io.index;
                    ++vs_vary;
                }
            }
            out.varying_count = vs_vary; // includes position slot 0
        } else if (mod.stage == Stage::kFragment) {
            out.varying_count = next_vary;
            for (uint32_t i = 0; i < mod.outputs.size(); ++i) {
                const Io& io = mod.outputs[i];
                if (io.sem == Sem::kColor && io.index < 8u) {
                    out.color_out_idx[io.index] = static_cast<uint8_t>(i);
                    if (uint8_t(io.index + 1u) > out.num_color_outs) out.num_color_outs = static_cast<uint8_t>(io.index + 1u);
                } else if (io.sem == Sem::kDepth) {
                    out.depth_out_idx = static_cast<uint8_t>(i);
                    out.writes_depth = true;
                    out.early_depth = false;
                }
            }
        }

        // Declared UBOs / samplers / SSBOs
        for (const auto& cb : mod.cbufs) {
            if (cb.binding < kSysUboSlot && uint8_t(cb.binding + 1u) > out.ubo_count) {
                out.ubo_count = static_cast<uint8_t>(cb.binding + 1u);
            }
        }
        for (const auto& sp : mod.samplers) {
            if (uint16_t(sp.unit + 1u) > out.texture_count) out.texture_count = static_cast<uint16_t>(sp.unit + 1u);
            if (uint16_t(sp.unit + 1u) > out.sampler_count) out.sampler_count = static_cast<uint16_t>(sp.unit + 1u);
        }
        for (const auto& sb : mod.sbufs) {
            out.uses_sys_ubo = true;
            if (sb.writes) out.has_side_effects = true;
        }

        // Work register assignment: temps first, then outputs
        const uint32_t total_live = mod.temps + static_cast<uint32_t>(mod.outputs.size());
        if (total_live > kMaxAllocRegs) return fail("shader exceeds Midgard work register budget");
        temp_base = 0u;
        out_base = static_cast<uint8_t>(mod.temps);

        // Compile IR instructions
        for (uint32_t i = 0; i < mod.code.size(); ++i) {
            if (!compile_inst(mod.code[i])) return false;
        }
        if (if_stack.size() || loop_stack.size()) return fail("unclosed control flow block");

        // Stage epilogue
        if (mod.stage == Stage::kVertex) {
            // Store all vertex outputs (position + varyings) via st_vary_32
            for (uint32_t i = 0; i < mod.outputs.size(); ++i) {
                const uint8_t slot = out_vary_slot[i];
                if (slot == 0xFFu) continue;
                const uint8_t oreg = output_reg(i);
                if (!emit_mov(kRegLdStBase, oreg, kSwzXYZW, 0xFu, 0u, false, true)) return false;
                if (!emit_ldst(make_st_vary(kRegLdStBase, slot, 0xFu, LdStOp::kStVary32))) return false;
            }
        } else if (mod.stage == Stage::kFragment) {
            // Emit Midgard fragment writeout bundle(s): move RT0 color into r0 + br.writeout.always
            const uint8_t col0 = (out.color_out_idx[0] != 0xFFu) ? output_reg(out.color_out_idx[0]) : 0u;
            AluBundle wb{};
            wb.is_writeout = true;
            wb.has_vmul = true;
            wb.vmul.op = AluOp::kFMov;
            wb.vmul.src1_reg = kRegUnused;
            wb.vmul.src2_reg = col0;
            wb.vmul.dst_reg = 0u; // r0 = color writeout register
            wb.vmul.src2 = pack_vec_src(kSwzXYZW);
            wb.vmul.mask8 = 0xFFu;
            // Set r1.w = r31.x + 0 (blend return address convention)
            wb.has_vadd = true;
            wb.vadd.op = AluOp::kIAdd;
            wb.vadd.src1_reg = kRegSelect;
            wb.vadd.src2_imm = true;
            wb.vadd.imm16 = 0u;
            wb.vadd.dst_reg = 1u;
            wb.vadd.src1 = pack_vec_src(kSwzXXXX);
            wb.vadd.outmod = kOutModIntKeepLo;
            wb.vadd.mask8 = expand_mask32(0x8u);
            if (out.writes_depth && out.depth_out_idx != 0xFFu) {
                wb.has_sadd = true;
                wb.sadd.op = AluOp::kFMov;
                wb.sadd.src1_reg = kRegUnused;
                wb.sadd.src2_reg = output_reg(out.depth_out_idx);
                wb.sadd.dst_reg = 1u; // r1.x = depth writeout
                wb.sadd.src2 = pack_scal_src(0u);
                wb.sadd.out_comp = 0u;
            }
            wb.has_br_compact = true;
            wb.br_compact = pack_branch_cond_compact(BranchOp::kWriteout, kTagBreak, 0, Cond::kAlways);
            if (!emit_alu(wb)) return false;
        }

        // Ensure at least one bundle exists (and any trailing branch target has a landing bundle)
        bool need_end_nop = (bundles.size() == 0u);
        for (const auto& fx : fixups) {
            if (fx.target_bundle >= bundles.size()) need_end_nop = true;
        }
        if (need_end_nop) {
            AluBundle nop{};
            nop.has_vmul = true;
            nop.vmul.op = AluOp::kIMov;
            nop.vmul.src1_reg = kRegUnused;
            nop.vmul.src2_reg = kRegUnused;
            nop.vmul.dst_reg = kRegUnused;
            nop.vmul.outmod = kOutModIntKeepLo;
            nop.vmul.mask8 = 0u;
            if (!emit_alu(nop)) return false;
        }

        // Backpatch extended branch offsets and destination tags
        for (const auto& fx : fixups) {
            const BundleRec& src_b = bundles[fx.bundle_idx];
            const uint32_t next_qw = src_b.qw_off + src_b.qws;
            const uint32_t tgt_idx = (fx.target_bundle < bundles.size()) ? fx.target_bundle : (bundles.size() - 1u);
            const BundleRec& tgt_b = bundles[tgt_idx];
            const int32_t qw_delta = static_cast<int32_t>(tgt_b.qw_off) - static_cast<int32_t>(next_qw);
            const uint64_t patched = pack_branch_extended(fx.op, tgt_b.tag, qw_delta, fx.cond);
            for (uint32_t i = 0; i < 6u; ++i) {
                out.code[fx.br_byte_off + i] = static_cast<uint8_t>((patched >> (i * 8u)) & 0xFFu);
            }
        }

        // Patch lookahead next_tag nibbles across all bundles
        for (uint32_t i = 0; i < bundles.size(); ++i) {
            const uint8_t next_tag = (i + 1u < bundles.size()) ? bundles[i + 1u].tag : kTagBreak;
            patch_next_tag(out.code.data() + bundles[i].byte_off, next_tag);
        }

        if (out.uses_sys_ubo) out.ubo_count = static_cast<uint8_t>(kSysUboSlot + 1u);
        out.first_tag = bundles[0].tag;
        out.work_reg_count = static_cast<uint8_t>(max_reg + 1u);
        if (out.work_reg_count < 1u) out.work_reg_count = 1u;
        if (out.work_reg_count > kMaxWorkRegs) out.work_reg_count = kMaxWorkRegs;
        out.bundle_count = static_cast<uint32_t>(bundles.size());
        out.quadword_count = total_qws;
        return true;
    }
};

} // namespace

bool compile_midgard_shader(const gpu::shader::Module& mod, CompiledMidgardShader& out) {
    Compiler c(mod, out);
    if (!c.compile()) {
        out.error = c.err ? c.err : "Midgard shader compilation failed";
        return false;
    }
    return true;
}

} // namespace fb::midgard
