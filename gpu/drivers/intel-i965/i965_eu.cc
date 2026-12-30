// Intel Gen4 / Gen4.5 / Gen5 (Ironlake) EU ISA encoder & shader IR lowering
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "i965_eu.h"

namespace fb::i965 {

namespace {

inline uint32_t round_up_pow2(uint32_t v, uint32_t align) {
    return (v + align - 1u) & ~(align - 1u);
}

inline uint8_t swz_comp(uint8_t s, uint8_t c) {
    return static_cast<uint8_t>((s >> (2u * c)) & 3u);
}

inline uint8_t make_swz(uint8_t x, uint8_t y, uint8_t z, uint8_t w) {
    return static_cast<uint8_t>((x & 3u) | ((y & 3u) << 2) | ((z & 3u) << 4) | ((w & 3u) << 6));
}

inline uint8_t rep_swz(uint8_t c) {
    return make_swz(c, c, c, c);
}

} // namespace

// ============================================================================
// Gen4 / Gen4.5 / Gen5 128-bit EU Instruction Encoder
// ============================================================================

EuInst* EuBuilder::emit_raw(EuOp op) {
    EuInst ins{};
    ins.set_bits(6, 0, static_cast<uint32_t>(op));
    ins.set_bits(8, 8, align16 ? 1u : 0u);
    ins.set_bits(9, 9, no_mask ? 1u : 0u);
    ins.set_bits(19, 16, static_cast<uint32_t>(pred));
    ins.set_bits(20, 20, pred_inv ? 1u : 0u);
    ins.set_bits(23, 21, static_cast<uint32_t>(exec));
    ins.set_bits(27, 24, static_cast<uint32_t>(cond));
    ins.set_bits(31, 31, saturate ? 1u : 0u);
    ins.set_bits(89, 89, flag_subreg & 1u);
    if (!code.push(ins)) {
        failed = true;
        return nullptr;
    }
    return &code[code.size() - 1];
}

void EuBuilder::encode_dst(EuInst& ins, const EuReg& d) const {
    ins.set_bits(33, 32, static_cast<uint32_t>(d.file));
    ins.set_bits(36, 34, static_cast<uint32_t>(d.type));
    ins.set_bits(60, 53, d.nr);
    ins.set_bits(63, 63, 0u); // direct addressing
    if (align16) {
        ins.set_bits(51, 48, d.writemask & 0xFu);
        ins.set_bits(52, 52, (d.subreg >> 4) & 1u);
        ins.set_bits(62, 61, kHStride1);
    } else {
        ins.set_bits(52, 48, d.subreg & 0x1Fu);
        ins.set_bits(62, 61, (d.hstride == 0u) ? kHStride1 : (d.hstride & 3u));
    }
}

void EuBuilder::encode_src0(EuInst& ins, const EuReg& s) const {
    ins.set_bits(38, 37, static_cast<uint32_t>(s.file));
    ins.set_bits(41, 39, static_cast<uint32_t>(s.type));
    if (s.file == EuFile::kImm) {
        // Gen4/4.5/5 always place 32-bit immediates in DW3 (bits 127:96).
        ins.dw[3] = s.imm;
        return;
    }
    ins.set_bits(76, 69, s.nr);
    ins.set_bits(77, 77, s.abs ? 1u : 0u);
    ins.set_bits(78, 78, s.negate ? 1u : 0u);
    ins.set_bits(79, 79, 0u); // direct addressing
    if (align16) {
        ins.set_bits(65, 64, swz_comp(s.swz, 0));
        ins.set_bits(67, 66, swz_comp(s.swz, 1));
        ins.set_bits(68, 68, (s.subreg >> 4) & 1u);
        ins.set_bits(81, 80, swz_comp(s.swz, 2));
        ins.set_bits(83, 82, swz_comp(s.swz, 3));
        ins.set_bits(84, 84, 0u);
        const uint8_t vs = (s.vstride == kVStride0) ? kVStride0 : kVStride4;
        ins.set_bits(88, 85, vs);
    } else {
        ins.set_bits(68, 64, s.subreg & 0x1Fu);
        ins.set_bits(81, 80, s.hstride & 3u);
        ins.set_bits(84, 82, s.width & 7u);
        ins.set_bits(88, 85, s.vstride & 0xFu);
    }
}

void EuBuilder::encode_src1(EuInst& ins, const EuReg& s) const {
    ins.set_bits(43, 42, static_cast<uint32_t>(s.file));
    ins.set_bits(46, 44, static_cast<uint32_t>(s.type));
    if (s.file == EuFile::kImm) {
        ins.dw[3] = s.imm;
        return;
    }
    ins.set_bits(108, 101, s.nr);
    ins.set_bits(109, 109, s.abs ? 1u : 0u);
    ins.set_bits(110, 110, s.negate ? 1u : 0u);
    ins.set_bits(111, 111, 0u); // direct addressing
    if (align16) {
        ins.set_bits(97, 96, swz_comp(s.swz, 0));
        ins.set_bits(99, 98, swz_comp(s.swz, 1));
        ins.set_bits(100, 100, (s.subreg >> 4) & 1u);
        ins.set_bits(113, 112, swz_comp(s.swz, 2));
        ins.set_bits(115, 114, swz_comp(s.swz, 3));
        ins.set_bits(116, 116, 0u);
        const uint8_t vs = (s.vstride == kVStride0) ? kVStride0 : kVStride4;
        ins.set_bits(120, 117, vs);
    } else {
        ins.set_bits(100, 96, s.subreg & 0x1Fu);
        ins.set_bits(113, 112, s.hstride & 3u);
        ins.set_bits(116, 114, s.width & 7u);
        ins.set_bits(120, 117, s.vstride & 0xFu);
    }
}

void EuBuilder::encode_send_desc(EuInst& ins, uint8_t sfid, uint8_t base_mrf,
                                 uint8_t mlen, uint8_t rlen, uint32_t func_ctrl,
                                 bool header_present, bool eot) const {
    // SEND uses DW0[27:24] as BaseMRF and Src1 as an immediate message descriptor.
    ins.set_bits(27, 24, base_mrf & 0xFu);
    ins.set_bits(43, 42, static_cast<uint32_t>(EuFile::kImm));
    ins.set_bits(46, 44, static_cast<uint32_t>(EuType::kUd));
    ins.dw[3] = 0u;
    if (gen == I965Gen::kGen5) {
        // Ironlake (Gen5): SFID is in DW2[31:28] (bits 95:92); header_present at bit 115.
        ins.set_bits(95, 92, sfid & 0xFu);
        ins.set_bits(114, 96, func_ctrl & 0x7FFFFu);
        ins.set_bits(115, 115, header_present ? 1u : 0u);
        ins.set_bits(120, 116, rlen & 0x1Fu);
        ins.set_bits(124, 121, mlen & 0xFu);
    } else {
        // Gen4 / Gen4.5: SFID is in DW3[27:24] (bits 123:120); no header_present bit.
        ins.set_bits(111, 96, func_ctrl & 0xFFFFu);
        ins.set_bits(115, 112, rlen & 0xFu);
        ins.set_bits(119, 116, mlen & 0xFu);
        ins.set_bits(123, 120, sfid & 0xFu);
    }
    ins.set_bits(127, 127, eot ? 1u : 0u);
}

void EuBuilder::emit_alu1(EuOp op, const EuReg& dst, const EuReg& s0) {
    EuInst* ins = emit_raw(op);
    if (!ins) return;
    encode_dst(*ins, dst);
    encode_src0(*ins, s0);
}

void EuBuilder::emit_alu2(EuOp op, const EuReg& dst, const EuReg& s0, const EuReg& s1) {
    EuInst* ins = emit_raw(op);
    if (!ins) return;
    encode_dst(*ins, dst);
    encode_src0(*ins, s0);
    encode_src1(*ins, s1);
}

void EuBuilder::mad(const EuReg& dst, const EuReg& s0, const EuReg& s1, const EuReg& s2, const EuReg& tmp) {
    const bool saved_sat = saturate;
    saturate = false;
    mul(tmp, s0, s1);
    saturate = saved_sat;
    add(dst, tmp, s2);
}

void EuBuilder::sel(const EuReg& dst, const EuReg& s0, const EuReg& s1, EuCond c) {
    const EuCond saved = cond;
    cond = c;
    emit_alu2(EuOp::kSel, dst, s0, s1);
    cond = saved;
}

void EuBuilder::cmp(const EuReg& dst, EuCond c, const EuReg& s0, const EuReg& s1) {
    const EuCond saved = cond;
    cond = c;
    emit_alu2(EuOp::kCmp, dst, s0, s1);
    cond = saved;
}

void EuBuilder::pln(const EuReg& dst, const EuReg& coeff, const EuReg& delta_xy) {
    if (i965_has_pln(gen)) {
        // Gen4.5 (G4X) & Gen5 (Ironlake): single-instruction plane evaluation (src1 must be even-aligned).
        emit_alu2(EuOp::kPln, dst, coeff.as_vec1(), delta_xy.as_vec8());
    } else {
        // Gen4 (965/GM965): LINE + MAC pair into accumulator.
        const bool saved_sat = saturate;
        saturate = false;
        EuReg c0 = coeff.as_vec1();
        EuReg c1 = coeff.sub(1).as_vec1();
        EuReg dx = delta_xy.as_vec8();
        EuReg dy = EuReg::grf(static_cast<uint8_t>(delta_xy.nr + 1u), 0, EuType::kF).as_vec8();
        line(EuReg::null_reg(EuType::kF), c0, dx);
        saturate = saved_sat;
        mac(dst, c1, dy);
    }
}

void EuBuilder::nop() {
    (void)emit_raw(EuOp::kNop);
}

uint32_t EuBuilder::emit_if(EuExec sz) {
    const uint32_t idx = size();
    const EuExec saved_exec = exec;
    const EuPred saved_pred = pred;
    const bool saved_nm = no_mask;
    exec = sz;
    pred = EuPred::kNormal;
    no_mask = false;
    EuInst* ins = emit_raw(EuOp::kIf);
    if (ins) {
        ins->set_bits(15, 14, 2u); // thread_control = SWITCH
        encode_dst(*ins, EuReg::ip());
        encode_src0(*ins, EuReg::ip());
        encode_src1(*ins, EuReg::imm_d(0));
    }
    exec = saved_exec;
    pred = saved_pred;
    no_mask = saved_nm;
    return idx;
}

uint32_t EuBuilder::emit_else(EuExec sz) {
    const uint32_t idx = size();
    const EuExec saved_exec = exec;
    const EuPred saved_pred = pred;
    const bool saved_nm = no_mask;
    exec = sz;
    pred = EuPred::kNone;
    no_mask = false;
    EuInst* ins = emit_raw(EuOp::kElse);
    if (ins) {
        ins->set_bits(15, 14, 2u); // thread_control = SWITCH
        encode_dst(*ins, EuReg::ip());
        encode_src0(*ins, EuReg::ip());
        encode_src1(*ins, EuReg::imm_d(0));
    }
    exec = saved_exec;
    pred = saved_pred;
    no_mask = saved_nm;
    return idx;
}

uint32_t EuBuilder::emit_endif(EuExec sz, uint32_t pop_count) {
    const uint32_t idx = size();
    const EuExec saved_exec = exec;
    const EuPred saved_pred = pred;
    const bool saved_nm = no_mask;
    exec = sz;
    pred = EuPred::kNone;
    no_mask = false;
    EuInst* ins = emit_raw(EuOp::kEndif);
    if (ins) {
        ins->set_bits(15, 14, 2u); // thread_control = SWITCH
        encode_dst(*ins, EuReg::null_reg(EuType::kUd));
        encode_src0(*ins, EuReg::null_reg(EuType::kUd));
        encode_src1(*ins, EuReg::imm_d(static_cast<int32_t>(pop_count)));
    }
    exec = saved_exec;
    pred = saved_pred;
    no_mask = saved_nm;
    return idx;
}

uint32_t EuBuilder::emit_do() {
    const uint32_t idx = size();
    EuInst* ins = emit_raw(EuOp::kDo);
    if (ins) {
        encode_dst(*ins, EuReg::null_reg(EuType::kUd));
        encode_src0(*ins, EuReg::null_reg(EuType::kUd));
        encode_src1(*ins, EuReg::null_reg(EuType::kUd));
    }
    return idx;
}

uint32_t EuBuilder::emit_while(EuExec sz, int32_t inst_delta) {
    const uint32_t idx = size();
    const EuExec saved_exec = exec;
    const EuPred saved_pred = pred;
    exec = sz;
    pred = EuPred::kNone;
    EuInst* ins = emit_raw(EuOp::kWhile);
    if (ins) {
        ins->set_bits(15, 14, 2u);
        encode_dst(*ins, EuReg::ip());
        encode_src0(*ins, EuReg::ip());
        encode_src1(*ins, EuReg::imm_d(inst_delta * static_cast<int32_t>(jump_scale())));
    }
    exec = saved_exec;
    pred = saved_pred;
    return idx;
}

uint32_t EuBuilder::emit_break(EuExec sz) {
    const uint32_t idx = size();
    const EuExec saved_exec = exec;
    exec = sz;
    EuInst* ins = emit_raw(EuOp::kBreak);
    if (ins) {
        ins->set_bits(15, 14, 2u);
        encode_dst(*ins, EuReg::ip());
        encode_src0(*ins, EuReg::ip());
        encode_src1(*ins, EuReg::imm_d(0));
    }
    exec = saved_exec;
    return idx;
}

uint32_t EuBuilder::emit_cont(EuExec sz) {
    const uint32_t idx = size();
    const EuExec saved_exec = exec;
    exec = sz;
    EuInst* ins = emit_raw(EuOp::kCont);
    if (ins) {
        ins->set_bits(15, 14, 2u);
        encode_dst(*ins, EuReg::ip());
        encode_src0(*ins, EuReg::ip());
        encode_src1(*ins, EuReg::imm_d(0));
    }
    exec = saved_exec;
    return idx;
}

void EuBuilder::emit_jmpi(const EuReg& offset) {
    const EuExec saved_exec = exec;
    const bool saved_nm = no_mask;
    exec = EuExec::k1;
    no_mask = true;
    EuInst* ins = emit_raw(EuOp::kJmpi);
    if (ins) {
        encode_dst(*ins, EuReg::ip());
        encode_src0(*ins, EuReg::ip());
        encode_src1(*ins, offset);
    }
    exec = saved_exec;
    no_mask = saved_nm;
}

void EuBuilder::patch_jump(uint32_t idx, int32_t inst_delta) {
    if (idx >= size()) return;
    const int32_t scaled = inst_delta * static_cast<int32_t>(jump_scale());
    // Gen4/4.5/5 jump count is in DW3[15:0] (or full DW3 for IF/ELSE/WHILE/BREAK/CONT).
    code[idx].dw[3] = static_cast<uint32_t>(scaled);
}

void EuBuilder::send_math(const EuReg& dst, uint8_t math_fn, uint8_t base_mrf,
                          const EuReg& src0, bool scalar, bool low_prec) {
    const bool sat = saturate;
    const EuPred saved_pred = pred;
    saturate = false;
    pred = EuPred::kNone;
    EuInst* ins = emit_raw(EuOp::kSend);
    saturate = sat;
    pred = saved_pred;
    if (!ins) return;

    const uint8_t mlen = (math_fn == kMathPow || math_fn == kMathIntDivQ || math_fn == kMathIntDivR) ? 2u : 1u;
    const uint8_t rlen = 1u;
    const uint32_t signed_int = (src0.type == EuType::kD) ? 1u : 0u;
    const uint32_t func_ctrl = (math_fn & 0xFu) |
                               (signed_int << 4) |
                               ((low_prec ? 1u : 0u) << 5) |
                               ((sat ? 1u : 0u) << 6) |
                               ((scalar ? 1u : 0u) << 7);

    encode_dst(*ins, dst);
    encode_src0(*ins, src0);
    encode_send_desc(*ins, kSfidMath, base_mrf, mlen, rlen, func_ctrl, false, false);
}

void EuBuilder::send_urb_write(const EuReg& dst, uint8_t base_mrf, const EuReg& header_src,
                               uint8_t mlen, uint8_t rlen, uint8_t urb_offset, uint8_t swizzle,
                               bool allocate, bool used, bool complete, bool eot) {
    EuInst* ins = emit_raw(EuOp::kSend);
    if (!ins) return;

    const uint32_t func_ctrl = (kUrbOpWriteHword & 0xFu) |
                               ((static_cast<uint32_t>(urb_offset) & 0x3Fu) << 4) |
                               ((static_cast<uint32_t>(swizzle) & 0x3u) << 10) |
                               ((allocate ? 1u : 0u) << 13) |
                               ((used ? 1u : 0u) << 14) |
                               ((complete ? 1u : 0u) << 15);
    encode_dst(*ins, dst);
    encode_src0(*ins, header_src);
    encode_send_desc(*ins, kSfidUrb, base_mrf, mlen, rlen, func_ctrl, true, eot);
}

void EuBuilder::send_ff_sync(const EuReg& dst, uint8_t base_mrf, const EuReg& header_src,
                             bool allocate, uint8_t rlen, bool eot) {
    EuInst* ins = emit_raw(EuOp::kSend);
    if (!ins) return;

    const uint32_t func_ctrl = (kUrbOpFfSync & 0xFu) |
                               ((allocate ? 1u : 0u) << 13);
    encode_dst(*ins, dst);
    encode_src0(*ins, header_src);
    encode_send_desc(*ins, kSfidUrb, base_mrf, 1u, rlen, func_ctrl, true, eot);
}

void EuBuilder::send_fb_write(uint8_t base_mrf, const EuReg& header_src, uint8_t bti,
                              uint8_t mlen, bool last_rt, bool eot) {
    const EuPred saved_pred = pred;
    pred = EuPred::kNone;
    EuInst* ins = emit_raw(EuOp::kSend);
    pred = saved_pred;
    if (!ins) return;

    const uint32_t func_ctrl = (bti & 0xFFu) |
                               ((kRtMsgSimd8Sub01 & 0x7u) << 8) |
                               ((last_rt ? 1u : 0u) << 11) |
                               ((kDpWriteRt & 0x7u) << 12);
    encode_dst(*ins, EuReg::null_reg(EuType::kUw));
    encode_src0(*ins, header_src);
    encode_send_desc(*ins, kSfidDpWrite, base_mrf, mlen, 0u, func_ctrl, true, eot);
}

void EuBuilder::send_sampler(const EuReg& dst, uint8_t base_mrf, const EuReg& header_src,
                             uint8_t bti, uint8_t sampler_idx, uint8_t msg_type,
                             uint8_t mlen, uint8_t rlen, uint8_t simd_mode) {
    const EuPred saved_pred = pred;
    pred = EuPred::kNone;
    EuInst* ins = emit_raw(EuOp::kSend);
    pred = saved_pred;
    if (!ins) return;

    uint32_t func_ctrl = (bti & 0xFFu) | ((static_cast<uint32_t>(sampler_idx) & 0xFu) << 8);
    if (gen == I965Gen::kGen4) {
        func_ctrl |= ((kSampGen4RetFloat32 & 0x3u) << 12) | ((static_cast<uint32_t>(msg_type) & 0x3u) << 14);
    } else if (gen == I965Gen::kGen45) {
        func_ctrl |= ((static_cast<uint32_t>(msg_type) & 0xFu) << 12);
    } else {
        func_ctrl |= ((static_cast<uint32_t>(msg_type) & 0xFu) << 12) | ((static_cast<uint32_t>(simd_mode) & 0x3u) << 16);
    }
    encode_dst(*ins, dst);
    encode_src0(*ins, header_src);
    encode_send_desc(*ins, kSfidSampler, base_mrf, mlen, rlen, func_ctrl, true, false);
}

// ============================================================================
// Vertex Shader Lowering (SIMD4x2 Align16)
// ============================================================================

namespace {

bool fail_compile(const char** err, const char* msg) {
    if (err) *err = msg;
    return false;
}

bool check_common_ir_limits(const gpu::shader::Module& ir, const char** err) {
    if (!ir.arrays.empty()) return fail_compile(err, "temp arrays unsupported");
    if (!ir.sbufs.empty() || !ir.images.empty()) return fail_compile(err, "storage buffers/images unsupported");
    for (uint32_t i = 0; i < ir.cbufs.size(); ++i) {
        if (ir.cbufs[i].binding != 0u) return fail_compile(err, "only cbuf 0 supported");
        if (ir.cbufs[i].vec4s > kMaxCurbeVec4s) return fail_compile(err, "cbuf exceeds CURBE limit");
    }
    for (uint32_t i = 0; i < ir.code.size(); ++i) {
        const gpu::shader::Inst& inst = ir.code[i];
        if (gpu::shader::is_double(inst.op)) return fail_compile(err, "fp64 unsupported");
        if (inst.dst.rel != gpu::shader::kNoRel) return fail_compile(err, "relative dst unsupported");
        const uint8_t nsrc = gpu::shader::op_info(inst.op).srcs;
        for (uint8_t s = 0; s < nsrc; ++s) {
            if (inst.src[s].rel != gpu::shader::kNoRel) return fail_compile(err, "relative src unsupported");
            if (inst.src[s].file == gpu::shader::File::kConst && inst.src[s].buf != 0u)
                return fail_compile(err, "non-zero cbuf binding unsupported");
        }
    }
    return true;
}

struct CfFrame {
    bool is_loop = false;
    uint32_t head_idx = 0;   // IF or DO index
    uint32_t else_idx = 0;   // ELSE index (if has_else)
    bool has_else = false;
    uint32_t breaks[8]{};
    uint32_t nbreaks = 0;
    uint32_t conts[8]{};
    uint32_t nconts = 0;
};

} // namespace

bool compile_vs(I965Gen gen, const gpu::shader::Module& ir, CompiledVs& out, const char** err) {
    using namespace gpu::shader;
    if (ir.stage != Stage::kVertex) return fail_compile(err, "not a vertex shader");
    if (!check_common_ir_limits(ir, err)) return false;
    if (!ir.samplers.empty()) return fail_compile(err, "VS texturing unsupported");
    if (ir.inputs.size() > kMaxVsInputs) return fail_compile(err, "too many VS inputs");

    out = CompiledVs{};
    out.vue.num_slots = 3u;
    out.vue.slots[0] = {Sem::kPointSize, 0, Interp::kFlat};
    out.vue.slots[1] = {Sem::kPosition,  1, Interp::kNoPerspective}; // NDC
    out.vue.slots[2] = {Sem::kPosition,  0, Interp::kNoPerspective}; // Clip Pos

    int pos_out_idx = -1;
    int psiz_out_idx = -1;
    int out_to_vue[kMaxIo];
    for (uint32_t i = 0; i < kMaxIo; ++i) out_to_vue[i] = -1;

    for (uint32_t i = 0; i < ir.outputs.size(); ++i) {
        const Io& o = ir.outputs[i];
        if (o.sem == Sem::kPosition) {
            pos_out_idx = static_cast<int>(i);
            out_to_vue[i] = 2;
        } else if (o.sem == Sem::kPointSize) {
            psiz_out_idx = static_cast<int>(i);
            out_to_vue[i] = 0;
            out.writes_psiz = true;
        } else if (o.sem == Sem::kGeneric || o.sem == Sem::kColor || o.sem == Sem::kTexCoord || o.sem == Sem::kFog) {
            if (out.vue.num_slots >= kMaxVueSlots) return fail_compile(err, "too many VS outputs");
            out_to_vue[i] = static_cast<int>(out.vue.num_slots);
            out.vue.slots[out.vue.num_slots++] = {o.sem, o.index, o.interp};
        } else {
            return fail_compile(err, "unsupported VS output semantic");
        }
    }
    if (pos_out_idx < 0) return fail_compile(err, "VS missing Position output");

    for (uint32_t i = 0; i < ir.inputs.size(); ++i) {
        if (ir.inputs[i].sem != Sem::kGeneric) return fail_compile(err, "unsupported VS input semantic");
        out.input_locs[i] = ir.inputs[i].index;
    }
    out.num_inputs = static_cast<uint32_t>(ir.inputs.size());

    uint32_t max_const = 0u;
    for (uint32_t i = 0; i < ir.cbufs.size(); ++i) {
        if (ir.cbufs[i].vec4s > max_const) max_const = ir.cbufs[i].vec4s;
    }
    for (uint32_t i = 0; i < ir.code.size(); ++i) {
        const uint8_t nsrc = op_info(ir.code[i].op).srcs;
        for (uint8_t s = 0; s < nsrc; ++s) {
            if (ir.code[i].src[s].file == File::kConst && ir.code[i].src[s].index + 1u > max_const) {
                max_const = ir.code[i].src[s].index + 1u;
            }
        }
    }
    if (max_const > kMaxCurbeVec4s) return fail_compile(err, "VS constants exceed CURBE");

    out.curbe_vec4s = max_const;
    // CURBE read length in 256-bit (GRF) units (2 vec4s per GRF, rounded to even GRF pair = 1 512-bit row).
    out.curbe_grfs = (max_const > 0u) ? round_up_pow2((max_const + 1u) / 2u, 2u) : 0u;

    // GRF layout (SIMD4x2 Align16):
    //   r0: thread header
    //   r1 .. r[curbe_grfs]: CURBE constants
    //   r[in_base .. in_base + num_inputs - 1]: vertex inputs
    //   r[out_base .. out_base + num_outputs - 1]: vertex outputs
    //   r[tmp_base .. tmp_base + temps - 1]: IR temps
    //   r[scr0 .. scr3]: 4 scratch GRFs
    const uint32_t curbe_base = 1u;
    const uint32_t in_base    = curbe_base + out.curbe_grfs;
    const uint32_t out_base   = in_base + (out.num_inputs > 0u ? out.num_inputs : 1u);
    const uint32_t tmp_base   = out_base + static_cast<uint32_t>(ir.outputs.size());
    const uint32_t scr_base   = tmp_base + ir.temps;
    const uint32_t total_grf  = scr_base + 4u;
    if (total_grf > 120u) return fail_compile(err, "VS exceeds 120 GRFs");

    out.total_grf = round_up_pow2(total_grf, 16u);
    out.urb_entry_rows = (out.vue.num_slots + 3u) / 4u; // 4 vec4s (64 bytes) per 512-bit URB row
    if (out.urb_entry_rows < 1u) out.urb_entry_rows = 1u;

    EuBuilder b(gen);
    b.align16 = true;
    b.exec = EuExec::k8;

    const EuReg scr0 = EuReg::grf(static_cast<uint8_t>(scr_base + 0u));
    const EuReg scr1 = EuReg::grf(static_cast<uint8_t>(scr_base + 1u));
    const EuReg scr2 = EuReg::grf(static_cast<uint8_t>(scr_base + 2u));
    const EuReg scr3 = EuReg::grf(static_cast<uint8_t>(scr_base + 3u));

    auto load_src = [&](const Src& s, const EuReg& imm_tmp, EuType ty) -> EuReg {
        EuReg r;
        if (s.file == File::kTemp) {
            r = EuReg::grf(static_cast<uint8_t>(tmp_base + s.index), 0, ty);
        } else if (s.file == File::kInput) {
            r = EuReg::grf(static_cast<uint8_t>(in_base + s.index), 0, ty);
        } else if (s.file == File::kOutput) {
            r = EuReg::grf(static_cast<uint8_t>(out_base + s.index), 0, ty);
        } else if (s.file == File::kConst) {
            const uint8_t grf = static_cast<uint8_t>(curbe_base + (s.index >> 1));
            const uint8_t sub = static_cast<uint8_t>((s.index & 1u) * 16u);
            r = EuReg::grf(grf, sub, ty);
            r.vstride = kVStride0; // broadcast vec4 to both vertices
        } else if (s.file == File::kImm) {
            // Load 4 immediate lanes into imm_tmp (replicated for both vertices in Align16).
            const bool saved_a16 = b.align16;
            const bool saved_sat = b.saturate;
            const uint32_t base = s.index * 4u;
            b.saturate = false;
            b.align16 = true;
            for (uint8_t c = 0; c < 4u; ++c) {
                const uint32_t val = (base + c < ir.imm.size()) ? ir.imm[base + c] : 0u;
                b.mov(imm_tmp.with_type(EuType::kUd).with_mask(static_cast<uint8_t>(1u << c)), EuReg::imm_u(val));
            }
            b.align16 = saved_a16;
            b.saturate = saved_sat;
            r = imm_tmp.with_type(ty);
        } else {
            r = EuReg::null_reg(ty);
        }
        r.swz = s.swizzle;
        if (ty == EuType::kF) {
            r.abs = s.abs;
            r.negate = s.neg;
        }
        return r;
    };

    auto get_dst = [&](const Dst& d, EuType ty) -> EuReg {
        EuReg r;
        if (d.file == File::kTemp) {
            r = EuReg::grf(static_cast<uint8_t>(tmp_base + d.index), 0, ty);
        } else if (d.file == File::kOutput) {
            r = EuReg::grf(static_cast<uint8_t>(out_base + d.index), 0, ty);
        } else {
            r = EuReg::null_reg(ty);
        }
        r.writemask = d.mask & 0xFu;
        return r;
    };

    // Emit Gen4/4.5/5 Align1 math helper on each active channel of SIMD4x2 vec4.
    auto emit_vs_math1 = [&](const Dst& d, uint8_t math_fn, const Src& s0) {
        const EuReg a = load_src(s0, scr0, EuType::kF);
        b.saturate = false;
        b.mov(scr1, a);
        const EuReg dst = get_dst(d, EuType::kF);
        b.align16 = false;
        b.exec = EuExec::k8;
        b.saturate = d.sat;
        b.send_math(scr2.as_vec8(), math_fn, 1u, scr1.as_vec8(), false, false);
        b.saturate = false;
        b.align16 = true;
        b.mov(dst, scr2);
    };

    CfFrame cf_stack[16]{};
    uint32_t cf_sp = 0u;

    for (uint32_t pc = 0; pc < ir.code.size(); ++pc) {
        const Inst& inst = ir.code[pc];
        const bool sat = inst.dst.sat;

        switch (inst.op) {
        case Op::kNop:
            break;
        case Op::kMov: {
            const EuType ty = (inst.src[0].neg || inst.src[0].abs || sat) ? EuType::kF : EuType::kUd;
            const EuReg a = load_src(inst.src[0], scr0, ty);
            b.saturate = sat;
            b.mov(get_dst(inst.dst, ty), a);
            b.saturate = false;
            break;
        }
        case Op::kSel: {
            const EuReg c = load_src(inst.src[0], scr0, EuType::kUd);
            const EuReg t = load_src(inst.src[1], scr1, EuType::kF);
            const EuReg f = load_src(inst.src[2], scr2, EuType::kF);
            b.saturate = false;
            b.cmp(EuReg::null_reg(EuType::kUd), EuCond::kNz, c, EuReg::imm_u(0u));
            b.pred = EuPred::kNormal;
            b.saturate = sat;
            b.sel(get_dst(inst.dst, EuType::kF), t, f, EuCond::kNone);
            b.pred = EuPred::kNone;
            b.saturate = false;
            break;
        }
        case Op::kAdd: {
            const EuReg a = load_src(inst.src[0], scr0, EuType::kF);
            const EuReg c = load_src(inst.src[1], scr1, EuType::kF);
            b.saturate = sat;
            b.add(get_dst(inst.dst, EuType::kF), a, c);
            b.saturate = false;
            break;
        }
        case Op::kMul: {
            const EuReg a = load_src(inst.src[0], scr0, EuType::kF);
            const EuReg c = load_src(inst.src[1], scr1, EuType::kF);
            b.saturate = sat;
            b.mul(get_dst(inst.dst, EuType::kF), a, c);
            b.saturate = false;
            break;
        }
        case Op::kMad: {
            const EuReg a = load_src(inst.src[0], scr0, EuType::kF);
            const EuReg c = load_src(inst.src[1], scr1, EuType::kF);
            const EuReg e = load_src(inst.src[2], scr2, EuType::kF);
            b.saturate = sat;
            b.mad(get_dst(inst.dst, EuType::kF), a, c, e, scr3);
            b.saturate = false;
            break;
        }
        case Op::kDiv: {
            const EuReg a = load_src(inst.src[0], scr0, EuType::kF);
            const EuReg c = load_src(inst.src[1], scr1, EuType::kF);
            b.saturate = false;
            b.mov(scr2, c);
            b.align16 = false;
            b.send_math(scr3.as_vec8(), kMathInv, 1u, scr2.as_vec8(), false, false);
            b.align16 = true;
            b.saturate = sat;
            b.mul(get_dst(inst.dst, EuType::kF), a, scr3);
            b.saturate = false;
            break;
        }
        case Op::kDp2:
        case Op::kDp3:
        case Op::kDp4: {
            const EuReg a = load_src(inst.src[0], scr0, EuType::kF);
            const EuReg c = load_src(inst.src[1], scr1, EuType::kF);
            const EuOp dop = (inst.op == Op::kDp2) ? EuOp::kDp2 : (inst.op == Op::kDp3) ? EuOp::kDp3 : EuOp::kDp4;
            b.saturate = sat;
            b.emit_alu2(dop, get_dst(inst.dst, EuType::kF), a, c);
            b.saturate = false;
            break;
        }
        case Op::kMin:
        case Op::kMax: {
            const EuReg a = load_src(inst.src[0], scr0, EuType::kF);
            const EuReg c = load_src(inst.src[1], scr1, EuType::kF);
            b.saturate = sat;
            b.sel(get_dst(inst.dst, EuType::kF), a, c, (inst.op == Op::kMin) ? EuCond::kL : EuCond::kGe);
            b.saturate = false;
            break;
        }
        case Op::kRcp:  emit_vs_math1(inst.dst, kMathInv,  inst.src[0]); break;
        case Op::kRsq:  emit_vs_math1(inst.dst, kMathRsq,  inst.src[0]); break;
        case Op::kSqrt: emit_vs_math1(inst.dst, kMathSqrt, inst.src[0]); break;
        case Op::kExp2: emit_vs_math1(inst.dst, kMathExp,  inst.src[0]); break;
        case Op::kLog2: emit_vs_math1(inst.dst, kMathLog,  inst.src[0]); break;
        case Op::kSin:  emit_vs_math1(inst.dst, kMathSin,  inst.src[0]); break;
        case Op::kCos:  emit_vs_math1(inst.dst, kMathCos,  inst.src[0]); break;
        case Op::kPow: {
            const EuReg a = load_src(inst.src[0], scr0, EuType::kF);
            const EuReg c = load_src(inst.src[1], scr1, EuType::kF);
            b.saturate = false;
            b.mov(scr2, a);
            b.mov(scr3, c);
            b.align16 = false;
            b.mov(EuReg::mrf(2u).as_vec8(), scr3.as_vec8());
            b.saturate = sat;
            b.send_math(scr2.as_vec8(), kMathPow, 1u, scr2.as_vec8(), false, false);
            b.saturate = false;
            b.align16 = true;
            b.mov(get_dst(inst.dst, EuType::kF), scr2);
            break;
        }
        case Op::kFloor:
        case Op::kCeil:
        case Op::kFract:
        case Op::kTrunc:
        case Op::kRound: {
            const EuReg a = load_src(inst.src[0], scr0, EuType::kF);
            const EuOp rop = (inst.op == Op::kFloor) ? EuOp::kRndd :
                             (inst.op == Op::kCeil)  ? EuOp::kRndu :
                             (inst.op == Op::kFract) ? EuOp::kFrc  :
                             (inst.op == Op::kTrunc) ? EuOp::kRndz : EuOp::kRnde;
            b.saturate = sat;
            b.emit_alu1(rop, get_dst(inst.dst, EuType::kF), a);
            b.saturate = false;
            break;
        }
        case Op::kSign: {
            const EuReg a = load_src(inst.src[0], scr0, EuType::kF);
            b.saturate = false;
            b.mov(scr1, EuReg::imm_f(0.0f));
            b.cmp(EuReg::null_reg(EuType::kF), EuCond::kG, a, EuReg::imm_f(0.0f));
            b.pred = EuPred::kNormal;
            b.mov(scr1, EuReg::imm_f(1.0f));
            b.pred = EuPred::kNone;
            b.cmp(EuReg::null_reg(EuType::kF), EuCond::kL, a, EuReg::imm_f(0.0f));
            b.pred = EuPred::kNormal;
            b.mov(scr1, EuReg::imm_f(-1.0f));
            b.pred = EuPred::kNone;
            b.saturate = sat;
            b.mov(get_dst(inst.dst, EuType::kF), scr1);
            b.saturate = false;
            break;
        }
        case Op::kSlt: case Op::kSle: case Op::kSeq: case Op::kSne: case Op::kSge: case Op::kSgt: {
            const EuReg a = load_src(inst.src[0], scr0, EuType::kF);
            const EuReg c = load_src(inst.src[1], scr1, EuType::kF);
            const EuCond cc = (inst.op == Op::kSlt) ? EuCond::kL :
                              (inst.op == Op::kSle) ? EuCond::kLe :
                              (inst.op == Op::kSeq) ? EuCond::kEq :
                              (inst.op == Op::kSne) ? EuCond::kNeq :
                              (inst.op == Op::kSge) ? EuCond::kGe : EuCond::kG;
            b.saturate = false;
            b.cmp(EuReg::null_reg(EuType::kF), cc, a, c);
            b.mov(scr2.with_type(EuType::kUd), EuReg::imm_u(0u));
            b.pred = EuPred::kNormal;
            b.mov(scr2.with_type(EuType::kUd), EuReg::imm_u(0xFFFFFFFFu));
            b.pred = EuPred::kNone;
            b.mov(get_dst(inst.dst, EuType::kUd), scr2.with_type(EuType::kUd));
            break;
        }
        case Op::kIAdd:
        case Op::kISub: {
            const EuReg a = load_src(inst.src[0], scr0, EuType::kD);
            EuReg c = load_src(inst.src[1], scr1, EuType::kD);
            if (inst.op == Op::kISub) c = c.neg();
            b.add(get_dst(inst.dst, EuType::kD), a, c);
            break;
        }
        case Op::kIMul: {
            const EuReg a = load_src(inst.src[0], scr0, EuType::kD);
            const EuReg c = load_src(inst.src[1], scr1, EuType::kD);
            b.mul(get_dst(inst.dst, EuType::kD), a, c);
            break;
        }
        case Op::kINeg: {
            const EuReg a = load_src(inst.src[0], scr0, EuType::kD);
            b.mov(get_dst(inst.dst, EuType::kD), a.neg());
            break;
        }
        case Op::kIAbs: {
            const EuReg a = load_src(inst.src[0], scr0, EuType::kD);
            b.mov(get_dst(inst.dst, EuType::kD), a.do_abs());
            break;
        }
        case Op::kIMin: case Op::kIMax: case Op::kUMin: case Op::kUMax: {
            const EuType ty = (inst.op == Op::kUMin || inst.op == Op::kUMax) ? EuType::kUd : EuType::kD;
            const EuCond cc = (inst.op == Op::kIMin || inst.op == Op::kUMin) ? EuCond::kL : EuCond::kGe;
            const EuReg a = load_src(inst.src[0], scr0, ty);
            const EuReg c = load_src(inst.src[1], scr1, ty);
            b.sel(get_dst(inst.dst, ty), a, c, cc);
            break;
        }
        case Op::kAnd: case Op::kOr: case Op::kXor: case Op::kShl: case Op::kUShr: case Op::kIShr: {
            const EuType ty = (inst.op == Op::kIShr) ? EuType::kD : EuType::kUd;
            const EuOp lop = (inst.op == Op::kAnd)  ? EuOp::kAnd :
                             (inst.op == Op::kOr)   ? EuOp::kOr  :
                             (inst.op == Op::kXor)  ? EuOp::kXor :
                             (inst.op == Op::kShl)  ? EuOp::kShl :
                             (inst.op == Op::kUShr) ? EuOp::kShr : EuOp::kAsr;
            const EuReg a = load_src(inst.src[0], scr0, ty);
            const EuReg c = load_src(inst.src[1], scr1, ty);
            b.emit_alu2(lop, get_dst(inst.dst, ty), a, c);
            break;
        }
        case Op::kNot: {
            const EuReg a = load_src(inst.src[0], scr0, EuType::kUd);
            b.not_op(get_dst(inst.dst, EuType::kUd), a);
            break;
        }
        case Op::kILt: case Op::kIGe: case Op::kIEq: case Op::kINe: case Op::kULt: case Op::kUGe: {
            const EuType ty = (inst.op == Op::kULt || inst.op == Op::kUGe) ? EuType::kUd : EuType::kD;
            const EuCond cc = (inst.op == Op::kILt || inst.op == Op::kULt) ? EuCond::kL :
                              (inst.op == Op::kIGe || inst.op == Op::kUGe) ? EuCond::kGe :
                              (inst.op == Op::kIEq) ? EuCond::kEq : EuCond::kNeq;
            const EuReg a = load_src(inst.src[0], scr0, ty);
            const EuReg c = load_src(inst.src[1], scr1, ty);
            b.cmp(EuReg::null_reg(ty), cc, a, c);
            b.mov(scr2.with_type(EuType::kUd), EuReg::imm_u(0u));
            b.pred = EuPred::kNormal;
            b.mov(scr2.with_type(EuType::kUd), EuReg::imm_u(0xFFFFFFFFu));
            b.pred = EuPred::kNone;
            b.mov(get_dst(inst.dst, EuType::kUd), scr2.with_type(EuType::kUd));
            break;
        }
        case Op::kI2F: case Op::kU2F: {
            const EuType st = (inst.op == Op::kI2F) ? EuType::kD : EuType::kUd;
            const EuReg a = load_src(inst.src[0], scr0, st);
            b.saturate = sat;
            b.mov(get_dst(inst.dst, EuType::kF), a);
            b.saturate = false;
            break;
        }
        case Op::kF2I: case Op::kF2U: {
            const EuType dt = (inst.op == Op::kF2I) ? EuType::kD : EuType::kUd;
            const EuReg a = load_src(inst.src[0], scr0, EuType::kF);
            b.mov(get_dst(inst.dst, dt), a);
            break;
        }
        case Op::kIf: {
            if (cf_sp >= 16u) return fail_compile(err, "control flow too deep");
            const EuReg c = load_src(inst.src[0], scr0, EuType::kUd);
            b.cmp(EuReg::null_reg(EuType::kUd), EuCond::kNz, c.with_swz(rep_swz(swz_comp(inst.src[0].swizzle, 0))), EuReg::imm_u(0u));
            cf_stack[cf_sp] = CfFrame{};
            cf_stack[cf_sp].is_loop = false;
            cf_stack[cf_sp].head_idx = b.emit_if(EuExec::k8);
            ++cf_sp;
            break;
        }
        case Op::kElse: {
            if (cf_sp == 0u || cf_stack[cf_sp - 1u].is_loop) return fail_compile(err, "mismatched ELSE");
            CfFrame& fr = cf_stack[cf_sp - 1u];
            fr.else_idx = b.emit_else(EuExec::k8);
            fr.has_else = true;
            b.patch_jump(fr.head_idx, static_cast<int32_t>(fr.else_idx - fr.head_idx));
            break;
        }
        case Op::kEndIf: {
            if (cf_sp == 0u || cf_stack[cf_sp - 1u].is_loop) return fail_compile(err, "mismatched ENDIF");
            CfFrame& fr = cf_stack[--cf_sp];
            const uint32_t end_idx = b.emit_endif(EuExec::k8, 1u);
            if (fr.has_else) {
                b.patch_jump(fr.else_idx, static_cast<int32_t>(end_idx - fr.else_idx));
            } else {
                b.patch_jump(fr.head_idx, static_cast<int32_t>(end_idx - fr.head_idx));
            }
            break;
        }
        case Op::kLoop: {
            if (cf_sp >= 16u) return fail_compile(err, "control flow too deep");
            cf_stack[cf_sp] = CfFrame{};
            cf_stack[cf_sp].is_loop = true;
            cf_stack[cf_sp].head_idx = b.emit_do();
            ++cf_sp;
            break;
        }
        case Op::kBreak: {
            int lp = static_cast<int>(cf_sp) - 1;
            while (lp >= 0 && !cf_stack[lp].is_loop) --lp;
            if (lp < 0 || cf_stack[lp].nbreaks >= 8u) return fail_compile(err, "invalid BREAK");
            cf_stack[lp].breaks[cf_stack[lp].nbreaks++] = b.emit_break(EuExec::k8);
            break;
        }
        case Op::kCont: {
            int lp = static_cast<int>(cf_sp) - 1;
            while (lp >= 0 && !cf_stack[lp].is_loop) --lp;
            if (lp < 0 || cf_stack[lp].nconts >= 8u) return fail_compile(err, "invalid CONT");
            cf_stack[lp].conts[cf_stack[lp].nconts++] = b.emit_cont(EuExec::k8);
            break;
        }
        case Op::kEndLoop: {
            if (cf_sp == 0u || !cf_stack[cf_sp - 1u].is_loop) return fail_compile(err, "mismatched ENDLOOP");
            CfFrame& fr = cf_stack[--cf_sp];
            const uint32_t wh_idx = b.emit_while(EuExec::k8, static_cast<int32_t>(fr.head_idx) - static_cast<int32_t>(b.size()));
            for (uint32_t k = 0; k < fr.nbreaks; ++k) {
                b.patch_jump(fr.breaks[k], static_cast<int32_t>(wh_idx - fr.breaks[k] + 1u));
            }
            for (uint32_t k = 0; k < fr.nconts; ++k) {
                b.patch_jump(fr.conts[k], static_cast<int32_t>(wh_idx - fr.conts[k]));
            }
            break;
        }
        case Op::kRet:
            break;
        default:
            return fail_compile(err, "unsupported VS opcode");
        }
    }

    // --- VS Epilogue: Compute NDC (x/w, y/w, z/w, 1/w) and write VUE to URB ---
    const EuReg pos_reg = EuReg::grf(static_cast<uint8_t>(out_base + static_cast<uint32_t>(pos_out_idx)));
    // Extract pos.w replicated into scr0, invert via SFID_MATH -> scr1, compute NDC into scr2.
    b.align16 = true;
    b.exec = EuExec::k8;
    b.saturate = false;
    b.mov(scr0, pos_reg.with_swz(rep_swz(3)));
    b.align16 = false;
    b.send_math(scr1.as_vec8(), kMathInv, 1u, scr0.as_vec8(), false, false);
    b.align16 = true;
    b.mul(scr2.with_mask(0x7u), pos_reg, scr1);
    b.mov(scr2.with_mask(0x8u), scr1);

    // Emit VUE slots in chunks of up to 12 MRFs (m1..m12) using URB INTERLEAVE swizzle.
    // Slot 0 = PSIZ/header, Slot 1 = NDC (scr2), Slot 2 = POS (pos_reg), Slot 3.. = varyings.
    uint32_t slot = 0u;
    while (slot < out.vue.num_slots) {
        const uint32_t urb_off = slot / 2u; // each 2 slots = 1 256-bit URB row for interleaved SIMD4x2
        uint32_t mrf = 1u;
        while (slot < out.vue.num_slots && mrf <= 12u) {
            const EuReg mdst = EuReg::mrf(static_cast<uint8_t>(mrf));
            if (slot == 0u) {
                b.mov(mdst.with_type(EuType::kUd), EuReg::imm_u(0u));
                if (psiz_out_idx >= 0) {
                    const EuReg ps = EuReg::grf(static_cast<uint8_t>(out_base + static_cast<uint32_t>(psiz_out_idx)));
                    b.mov(mdst.with_mask(0x8u), ps.with_swz(rep_swz(0)));
                }
            } else if (slot == 1u) {
                b.mov(mdst, scr2);
            } else if (slot == 2u) {
                b.mov(mdst, pos_reg);
            } else {
                // Find the IR output mapped to this VUE slot.
                int found = -1;
                for (uint32_t o = 0; o < ir.outputs.size(); ++o) {
                    if (out_to_vue[o] == static_cast<int>(slot)) {
                        found = static_cast<int>(o);
                        break;
                    }
                }
                if (found >= 0) {
                    b.mov(mdst, EuReg::grf(static_cast<uint8_t>(out_base + static_cast<uint32_t>(found))));
                } else {
                    b.mov(mdst.with_type(EuType::kUd), EuReg::imm_u(0u));
                }
            }
            ++mrf;
            ++slot;
        }
        // Align interleaved URB message length to odd number (header m0 + even number of slot MRFs).
        if ((mrf & 1u) == 0u) {
            b.mov(EuReg::mrf(static_cast<uint8_t>(mrf)).with_type(EuType::kUd), EuReg::imm_u(0u));
            ++mrf;
        }
        const bool complete = (slot >= out.vue.num_slots);
        b.align16 = false;
        b.no_mask = true;
        b.send_urb_write(EuReg::null_reg(EuType::kUd), 0u, EuReg::grf(0u, 0, EuType::kUd).as_vec8(),
                         static_cast<uint8_t>(mrf), 0u, static_cast<uint8_t>(urb_off),
                         kUrbSwzInterleave, false, true, complete, complete);
        b.no_mask = false;
        b.align16 = true;
    }

    if (b.failed) return fail_compile(err, "VS EU allocation failed");
    out.code = static_cast<gpu::Vec<EuInst>&&>(b.code);
    return true;
}

// ============================================================================
// Fragment / WM Shader Lowering (SIMD8 Align1)
// ============================================================================

bool compile_fs(I965Gen gen, const gpu::shader::Module& ir, const VueMap* vs_vue, CompiledFs& out, const char** err) {
    using namespace gpu::shader;
    if (ir.stage != Stage::kFragment) return fail_compile(err, "not a fragment shader");
    if (!check_common_ir_limits(ir, err)) return false;

    out = CompiledFs{};
    out.color0_all = ir.color0_all;

    // Inspect inputs, outputs, samplers, and kill usage.
    int in_to_varying[kMaxIo];
    for (uint32_t i = 0; i < kMaxIo; ++i) in_to_varying[i] = -1;

    for (uint32_t i = 0; i < ir.inputs.size(); ++i) {
        const Io& in = ir.inputs[i];
        if (in.sem == Sem::kFragCoord) {
            out.uses_frag_coord = true;
        } else if (in.sem == Sem::kFrontFace) {
            out.uses_front_face = true;
        } else if (in.sem == Sem::kGeneric || in.sem == Sem::kColor || in.sem == Sem::kTexCoord || in.sem == Sem::kFog) {
            if (out.num_varyings >= kMaxFsVaryings) return fail_compile(err, "too many FS varyings");
            in_to_varying[i] = static_cast<int>(out.num_varyings);
            out.varyings[out.num_varyings++] = {in.sem, in.index, in.interp};
        } else {
            return fail_compile(err, "unsupported FS input semantic");
        }
    }

    int color_out_idx[8];
    for (uint32_t i = 0; i < 8u; ++i) color_out_idx[i] = -1;
    int depth_out_idx = -1;
    for (uint32_t i = 0; i < ir.outputs.size(); ++i) {
        const Io& o = ir.outputs[i];
        if (o.sem == Sem::kColor) {
            if (o.index >= 4u) return fail_compile(err, "FS color output index >= 4");
            color_out_idx[o.index] = static_cast<int>(i);
            out.color_outputs |= (1u << o.index);
        } else if (o.sem == Sem::kDepth) {
            depth_out_idx = static_cast<int>(i);
            out.writes_depth = true;
        } else {
            return fail_compile(err, "unsupported FS output semantic");
        }
    }

    for (uint32_t i = 0; i < ir.samplers.size(); ++i) {
        if (ir.samplers[i].unit >= 16u) return fail_compile(err, "FS sampler unit >= 16");
        out.sampler_mask |= (1u << ir.samplers[i].unit);
    }
    for (uint32_t i = 0; i < ir.code.size(); ++i) {
        if (ir.code[i].op == Op::kKill) out.uses_kill = true;
    }

    uint32_t max_const = 0u;
    for (uint32_t i = 0; i < ir.cbufs.size(); ++i) {
        if (ir.cbufs[i].vec4s > max_const) max_const = ir.cbufs[i].vec4s;
    }
    for (uint32_t i = 0; i < ir.code.size(); ++i) {
        const uint8_t nsrc = op_info(ir.code[i].op).srcs;
        for (uint8_t s = 0; s < nsrc; ++s) {
            if (ir.code[i].src[s].file == File::kConst && ir.code[i].src[s].index + 1u > max_const) {
                max_const = ir.code[i].src[s].index + 1u;
            }
        }
    }
    if (max_const > kMaxCurbeVec4s) return fail_compile(err, "FS constants exceed CURBE");
    out.curbe_vec4s = max_const;
    out.curbe_grfs = (max_const > 0u) ? round_up_pow2((max_const + 1u) / 2u, 2u) : 0u;

    // Determine how many SF setup attributes arrive in WM payload (slot 0 = POS + varyings).
    const uint32_t num_setup_attrs = (vs_vue != nullptr) ? (vs_vue->num_slots - 2u) : (1u + out.num_varyings);
    out.setup_urb_read_len = num_setup_attrs * 2u; // 2 GRFs per vec4 attribute (4 components * 4 floats)

    // SIMD8 Align1 GRF allocation (each scalar channel of 8 pixels = 1 GRF):
    //   r0: thread header
    //   r1: pixel payload (start_x/y, subspan offsets)
    //   r2 .. r[2 + curbe_grfs - 1]: CURBE constants
    //   r[setup_base .. setup_base + setup_urb_read_len - 1]: SF setup plane coefficients
    //   r[delta_xy_reg .. delta_xy_reg + 1]: EVEN-aligned (delta_x, delta_y) for PLN!
    //   r[pix_x_reg, pix_y_reg, pos_z_reg, inv_w_reg, w_reg]: pixel coords & perspective 1/w, w
    //   r[in_base ..]: interpolated FS inputs (4 GRFs per input)
    //   r[out_base ..]: FS outputs (4 GRFs per output)
    //   r[tmp_base ..]: IR temps (4 GRFs per temp)
    //   r[scr0 .. scr3]: 4 scalar scratch GRFs
    const uint32_t curbe_base  = 2u;
    const uint32_t setup_base  = curbe_base + out.curbe_grfs;
    uint32_t next_reg          = setup_base + out.setup_urb_read_len;
    if ((next_reg & 1u) != 0u) ++next_reg; // PLN on Gen4.5/Gen5 requires even delta_xy register!
    const uint32_t delta_xy_r  = next_reg;
    const uint32_t pix_x_r     = delta_xy_r + 2u;
    const uint32_t pix_y_r     = delta_xy_r + 3u;
    const uint32_t pos_z_r     = delta_xy_r + 4u;
    const uint32_t inv_w_r     = delta_xy_r + 5u;
    const uint32_t w_r         = delta_xy_r + 6u;
    const uint32_t in_base     = delta_xy_r + 7u;
    const uint32_t out_base    = in_base + static_cast<uint32_t>(ir.inputs.size()) * 4u;
    const uint32_t tmp_base    = out_base + static_cast<uint32_t>(ir.outputs.size()) * 4u;
    const uint32_t scr_base    = tmp_base + ir.temps * 4u;
    const uint32_t total_grf   = scr_base + 4u;
    if (total_grf > 124u) return fail_compile(err, "FS exceeds 124 GRFs");

    out.total_grf = round_up_pow2(total_grf, 16u);

    EuBuilder b(gen);
    b.align16 = false;
    b.exec = EuExec::k8;

    const EuReg delta_x = EuReg::grf(static_cast<uint8_t>(delta_xy_r + 0u));
    const EuReg delta_y = EuReg::grf(static_cast<uint8_t>(delta_xy_r + 1u));
    const EuReg pix_x   = EuReg::grf(static_cast<uint8_t>(pix_x_r));
    const EuReg pix_y   = EuReg::grf(static_cast<uint8_t>(pix_y_r));
    const EuReg pos_z   = EuReg::grf(static_cast<uint8_t>(pos_z_r));
    const EuReg inv_w   = EuReg::grf(static_cast<uint8_t>(inv_w_r));
    const EuReg w_reg   = EuReg::grf(static_cast<uint8_t>(w_r));
    const EuReg scr0    = EuReg::grf(static_cast<uint8_t>(scr_base + 0u));
    const EuReg scr1    = EuReg::grf(static_cast<uint8_t>(scr_base + 1u));
    const EuReg scr2    = EuReg::grf(static_cast<uint8_t>(scr_base + 2u));
    // scr_base + 3 is the 4th return GRF for 4-component sampler messages.

    // --- Prologue: Pixel Centers, Deltas from v0, POS.z / 1/w / w, and Varying Interpolation ---
    b.no_mask = true;
    const EuReg r1_x_uw = EuReg::grf(1u, 8u, EuType::kUw).with_region(kVStride2, kWidth4, kHStride0);
    const EuReg r1_y_uw = EuReg::grf(1u, 10u, EuType::kUw).with_region(kVStride2, kWidth4, kHStride0);
    b.add(scr0.with_type(EuType::kUw), r1_x_uw, EuReg::imm_v(0x10101010u));
    b.add(scr1.with_type(EuType::kUw), r1_y_uw, EuReg::imm_v(0x11001100u));
    b.mov(pix_x, scr0.with_type(EuType::kUw));
    b.mov(pix_y, scr1.with_type(EuType::kUw));

    const EuReg neg_xstart = EuReg::grf(1u, 0u, EuType::kF).as_vec1().neg();
    const EuReg neg_ystart = EuReg::grf(1u, 4u, EuType::kF).as_vec1().neg();
    b.add(delta_x, pix_x, neg_xstart);
    b.add(delta_y, pix_y, neg_ystart);

    // Setup attribute 0 is POS (comp 2 = z at setup_base+1 subreg 0, comp 3 = 1/w at setup_base+1 subreg 16).
    const EuReg pos_z_coeff = EuReg::grf(static_cast<uint8_t>(setup_base + 1u), 0u, EuType::kF);
    const EuReg inv_w_coeff = EuReg::grf(static_cast<uint8_t>(setup_base + 1u), 16u, EuType::kF);
    b.pln(pos_z, pos_z_coeff, delta_x);
    b.pln(inv_w, inv_w_coeff, delta_x);
    b.send_math(w_reg, kMathInv, 1u, inv_w, false, false);

    // Interpolate each FS input into its dedicated 4 GRFs.
    for (uint32_t i = 0; i < ir.inputs.size(); ++i) {
        const Io& in = ir.inputs[i];
        const uint32_t dst_base = in_base + i * 4u;
        if (in.sem == Sem::kFragCoord) {
            b.add(EuReg::grf(static_cast<uint8_t>(dst_base + 0u)), pix_x, EuReg::imm_f(0.5f));
            b.add(EuReg::grf(static_cast<uint8_t>(dst_base + 1u)), pix_y, EuReg::imm_f(0.5f));
            b.mov(EuReg::grf(static_cast<uint8_t>(dst_base + 2u)), pos_z);
            b.mov(EuReg::grf(static_cast<uint8_t>(dst_base + 3u)), inv_w);
        } else if (in.sem == Sem::kFrontFace) {
            b.mov(EuReg::grf(static_cast<uint8_t>(dst_base + 0u), 0, EuType::kUd), EuReg::imm_u(0xFFFFFFFFu));
        } else {
            // Locate matching setup slot (0 = POS, 1.. = varyings).
            int setup_slot = -1;
            if (vs_vue != nullptr) {
                const int vue_s = vs_vue->find(in.sem, in.index);
                if (vue_s >= 3) setup_slot = vue_s - 2;
            } else if (in_to_varying[i] >= 0) {
                setup_slot = 1 + in_to_varying[i];
            }
            for (uint32_t c = 0; c < 4u; ++c) {
                const EuReg out_c = EuReg::grf(static_cast<uint8_t>(dst_base + c));
                if (setup_slot < 0) {
                    b.mov(out_c, EuReg::imm_f(c == 3u ? 1.0f : 0.0f));
                    continue;
                }
                const uint8_t s_grf = static_cast<uint8_t>(setup_base + static_cast<uint32_t>(setup_slot) * 2u + (c >> 1));
                const uint8_t s_sub = static_cast<uint8_t>((c & 1u) * 16u);
                const EuReg coeff = EuReg::grf(s_grf, s_sub, EuType::kF);
                if (in.interp == Interp::kFlat) {
                    // C0 is at float index 2 (byte offset +8) inside the 4-float plane equation (Cx, Cy, C0, 0).
                    b.mov(out_c, EuReg::grf(s_grf, static_cast<uint8_t>(s_sub + 8u), EuType::kF).as_vec1());
                } else if (in.interp == Interp::kNoPerspective) {
                    b.pln(out_c, coeff, delta_x);
                } else {
                    b.pln(scr0, coeff, delta_x);
                    b.mul(out_c, scr0, w_reg);
                }
            }
        }
    }

    if (out.uses_kill) {
        // Initialize live pixel mask in f0.1 from r0.0:uw (dispatched pixel enable mask).
        b.exec = EuExec::k1;
        b.mov(EuReg::flag(1u), EuReg::grf(0u, 0u, EuType::kUw).as_vec1());
        b.exec = EuExec::k8;
    }
    b.no_mask = false;

    auto load_comp = [&](const Src& s, uint8_t lane, EuType ty) -> EuReg {
        const uint8_t c = swz_comp(s.swizzle, lane);
        EuReg r;
        if (s.file == File::kTemp) {
            r = EuReg::grf(static_cast<uint8_t>(tmp_base + s.index * 4u + c), 0, ty);
        } else if (s.file == File::kInput) {
            r = EuReg::grf(static_cast<uint8_t>(in_base + s.index * 4u + c), 0, ty);
        } else if (s.file == File::kOutput) {
            r = EuReg::grf(static_cast<uint8_t>(out_base + s.index * 4u + c), 0, ty);
        } else if (s.file == File::kConst) {
            const uint32_t fidx = s.index * 4u + c;
            r = EuReg::grf(static_cast<uint8_t>(curbe_base + (fidx >> 3)), static_cast<uint8_t>((fidx & 7u) * 4u), ty).as_vec1();
        } else if (s.file == File::kImm) {
            const uint32_t idx = s.index * 4u + c;
            uint32_t bits = (idx < ir.imm.size()) ? ir.imm[idx] : 0u;
            if (ty == EuType::kF) {
                if (s.abs) bits &= 0x7FFFFFFFu;
                if (s.neg) bits ^= 0x80000000u;
                EuReg im = EuReg::imm_u(bits);
                im.type = EuType::kF;
                return im;
            }
            EuReg im = EuReg::imm_u(bits);
            im.type = ty;
            return im;
        } else {
            return EuReg::null_reg(ty);
        }
        if (ty == EuType::kF) {
            r.abs = s.abs;
            r.negate = s.neg;
        }
        return r;
    };

    auto dst_comp = [&](const Dst& d, uint8_t lane, EuType ty) -> EuReg {
        if (d.file == File::kTemp) {
            return EuReg::grf(static_cast<uint8_t>(tmp_base + d.index * 4u + lane), 0, ty);
        }
        if (d.file == File::kOutput) {
            return EuReg::grf(static_cast<uint8_t>(out_base + d.index * 4u + lane), 0, ty);
        }
        return EuReg::null_reg(ty);
    };

    // Ensure src0 is not an immediate (Gen4/4.5/5 require immediates only in src1 for 2-src ops).
    auto ensure_reg = [&](const EuReg& r, const EuReg& tmp) -> EuReg {
        if (r.file != EuFile::kImm) return r;
        const bool saved_sat = b.saturate;
        b.saturate = false;
        b.mov(tmp.with_type(r.type), r);
        b.saturate = saved_sat;
        return tmp.with_type(r.type);
    };

    CfFrame cf_stack[16]{};
    uint32_t cf_sp = 0u;

    for (uint32_t pc = 0; pc < ir.code.size(); ++pc) {
        const Inst& inst = ir.code[pc];
        const uint8_t mask = inst.dst.mask & 0xFu;
        const bool sat = inst.dst.sat;

        switch (inst.op) {
        case Op::kNop:
            break;
        case Op::kMov: {
            const EuType ty = (inst.src[0].neg || inst.src[0].abs || sat) ? EuType::kF : EuType::kUd;
            for (uint8_t c = 0; c < 4u; ++c) {
                if ((mask & (1u << c)) == 0u) continue;
                b.saturate = sat;
                b.mov(dst_comp(inst.dst, c, ty), load_comp(inst.src[0], c, ty));
                b.saturate = false;
            }
            break;
        }
        case Op::kSel: {
            for (uint8_t c = 0; c < 4u; ++c) {
                if ((mask & (1u << c)) == 0u) continue;
                const EuReg cond_r = ensure_reg(load_comp(inst.src[0], c, EuType::kUd), scr0);
                const EuReg t_r = ensure_reg(load_comp(inst.src[1], c, EuType::kF), scr1);
                const EuReg f_r = load_comp(inst.src[2], c, EuType::kF);
                b.saturate = false;
                b.cmp(EuReg::null_reg(EuType::kUd), EuCond::kNz, cond_r, EuReg::imm_u(0u));
                b.pred = EuPred::kNormal;
                b.saturate = sat;
                b.sel(dst_comp(inst.dst, c, EuType::kF), t_r, f_r, EuCond::kNone);
                b.pred = EuPred::kNone;
                b.saturate = false;
            }
            break;
        }
        case Op::kAdd:
        case Op::kMul: {
            const EuOp aop = (inst.op == Op::kAdd) ? EuOp::kAdd : EuOp::kMul;
            for (uint8_t c = 0; c < 4u; ++c) {
                if ((mask & (1u << c)) == 0u) continue;
                const EuReg a = ensure_reg(load_comp(inst.src[0], c, EuType::kF), scr0);
                const EuReg c_r = load_comp(inst.src[1], c, EuType::kF);
                b.saturate = sat;
                b.emit_alu2(aop, dst_comp(inst.dst, c, EuType::kF), a, c_r);
                b.saturate = false;
            }
            break;
        }
        case Op::kMad: {
            for (uint8_t c = 0; c < 4u; ++c) {
                if ((mask & (1u << c)) == 0u) continue;
                const EuReg a = ensure_reg(load_comp(inst.src[0], c, EuType::kF), scr0);
                const EuReg m = load_comp(inst.src[1], c, EuType::kF);
                const EuReg e = load_comp(inst.src[2], c, EuType::kF);
                b.saturate = sat;
                b.mad(dst_comp(inst.dst, c, EuType::kF), a, m, e, scr1);
                b.saturate = false;
            }
            break;
        }
        case Op::kDiv: {
            for (uint8_t c = 0; c < 4u; ++c) {
                if ((mask & (1u << c)) == 0u) continue;
                const EuReg a = ensure_reg(load_comp(inst.src[0], c, EuType::kF), scr0);
                const EuReg d = ensure_reg(load_comp(inst.src[1], c, EuType::kF), scr1);
                b.saturate = false;
                b.send_math(scr2, kMathInv, 1u, d, false, false);
                b.saturate = sat;
                b.mul(dst_comp(inst.dst, c, EuType::kF), a, scr2);
                b.saturate = false;
            }
            break;
        }
        case Op::kDp2:
        case Op::kDp3:
        case Op::kDp4: {
            const uint8_t n = (inst.op == Op::kDp2) ? 2u : (inst.op == Op::kDp3) ? 3u : 4u;
            b.saturate = false;
            const EuReg a0 = ensure_reg(load_comp(inst.src[0], 0, EuType::kF), scr0);
            b.mul(scr2, a0, load_comp(inst.src[1], 0, EuType::kF));
            for (uint8_t k = 1u; k < n; ++k) {
                const EuReg ak = ensure_reg(load_comp(inst.src[0], k, EuType::kF), scr0);
                b.mul(scr1, ak, load_comp(inst.src[1], k, EuType::kF));
                b.add(scr2, scr2, scr1);
            }
            for (uint8_t c = 0; c < 4u; ++c) {
                if ((mask & (1u << c)) == 0u) continue;
                b.saturate = sat;
                b.mov(dst_comp(inst.dst, c, EuType::kF), scr2);
                b.saturate = false;
            }
            break;
        }
        case Op::kMin:
        case Op::kMax: {
            const EuCond cc = (inst.op == Op::kMin) ? EuCond::kL : EuCond::kGe;
            for (uint8_t c = 0; c < 4u; ++c) {
                if ((mask & (1u << c)) == 0u) continue;
                const EuReg a = ensure_reg(load_comp(inst.src[0], c, EuType::kF), scr0);
                const EuReg c_r = load_comp(inst.src[1], c, EuType::kF);
                b.saturate = sat;
                b.sel(dst_comp(inst.dst, c, EuType::kF), a, c_r, cc);
                b.saturate = false;
            }
            break;
        }
        case Op::kRcp: case Op::kRsq: case Op::kSqrt: case Op::kExp2: case Op::kLog2: case Op::kSin: case Op::kCos: {
            const uint8_t fn = (inst.op == Op::kRcp)  ? kMathInv  :
                               (inst.op == Op::kRsq)  ? kMathRsq  :
                               (inst.op == Op::kSqrt) ? kMathSqrt :
                               (inst.op == Op::kExp2) ? kMathExp  :
                               (inst.op == Op::kLog2) ? kMathLog  :
                               (inst.op == Op::kSin)  ? kMathSin  : kMathCos;
            for (uint8_t c = 0; c < 4u; ++c) {
                if ((mask & (1u << c)) == 0u) continue;
                const EuReg a = ensure_reg(load_comp(inst.src[0], c, EuType::kF), scr0);
                b.saturate = sat;
                b.send_math(dst_comp(inst.dst, c, EuType::kF), fn, 1u, a, false, false);
                b.saturate = false;
            }
            break;
        }
        case Op::kPow: {
            for (uint8_t c = 0; c < 4u; ++c) {
                if ((mask & (1u << c)) == 0u) continue;
                const EuReg a = ensure_reg(load_comp(inst.src[0], c, EuType::kF), scr0);
                const EuReg e = load_comp(inst.src[1], c, EuType::kF);
                b.saturate = false;
                b.mov(EuReg::mrf(2u), e);
                b.saturate = sat;
                b.send_math(dst_comp(inst.dst, c, EuType::kF), kMathPow, 1u, a, false, false);
                b.saturate = false;
            }
            break;
        }
        case Op::kFloor: case Op::kCeil: case Op::kFract: case Op::kTrunc: case Op::kRound: {
            const EuOp rop = (inst.op == Op::kFloor) ? EuOp::kRndd :
                             (inst.op == Op::kCeil)  ? EuOp::kRndu :
                             (inst.op == Op::kFract) ? EuOp::kFrc  :
                             (inst.op == Op::kTrunc) ? EuOp::kRndz : EuOp::kRnde;
            for (uint8_t c = 0; c < 4u; ++c) {
                if ((mask & (1u << c)) == 0u) continue;
                b.saturate = sat;
                b.emit_alu1(rop, dst_comp(inst.dst, c, EuType::kF), load_comp(inst.src[0], c, EuType::kF));
                b.saturate = false;
            }
            break;
        }
        case Op::kSign: {
            for (uint8_t c = 0; c < 4u; ++c) {
                if ((mask & (1u << c)) == 0u) continue;
                const EuReg a = ensure_reg(load_comp(inst.src[0], c, EuType::kF), scr0);
                b.saturate = false;
                b.mov(scr1, EuReg::imm_f(0.0f));
                b.cmp(EuReg::null_reg(EuType::kF), EuCond::kG, a, EuReg::imm_f(0.0f));
                b.pred = EuPred::kNormal;
                b.mov(scr1, EuReg::imm_f(1.0f));
                b.pred = EuPred::kNone;
                b.cmp(EuReg::null_reg(EuType::kF), EuCond::kL, a, EuReg::imm_f(0.0f));
                b.pred = EuPred::kNormal;
                b.mov(scr1, EuReg::imm_f(-1.0f));
                b.pred = EuPred::kNone;
                b.saturate = sat;
                b.mov(dst_comp(inst.dst, c, EuType::kF), scr1);
                b.saturate = false;
            }
            break;
        }
        case Op::kDdx:
        case Op::kDdy: {
            // SIMD8 2x2 quad layout: (p0=(0,0), p1=(1,0), p2=(0,1), p3=(1,1)) per subspan.
            for (uint8_t c = 0; c < 4u; ++c) {
                if ((mask & (1u << c)) == 0u) continue;
                const EuReg a = ensure_reg(load_comp(inst.src[0], c, EuType::kF), scr0);
                b.saturate = sat;
                if (inst.op == Op::kDdx) {
                    const EuReg hi = a.sub(1).with_region(kVStride2, kWidth2, kHStride0);
                    const EuReg lo = a.with_region(kVStride2, kWidth2, kHStride0);
                    b.add(dst_comp(inst.dst, c, EuType::kF), hi, lo.neg());
                } else {
                    const EuReg hi = a.sub(2).with_region(kVStride4, kWidth2, kHStride1);
                    const EuReg lo = a.with_region(kVStride4, kWidth2, kHStride1);
                    b.add(dst_comp(inst.dst, c, EuType::kF), hi, lo.neg());
                }
                b.saturate = false;
            }
            break;
        }
        case Op::kSlt: case Op::kSle: case Op::kSeq: case Op::kSne: case Op::kSge: case Op::kSgt: {
            const EuCond cc = (inst.op == Op::kSlt) ? EuCond::kL :
                              (inst.op == Op::kSle) ? EuCond::kLe :
                              (inst.op == Op::kSeq) ? EuCond::kEq :
                              (inst.op == Op::kSne) ? EuCond::kNeq :
                              (inst.op == Op::kSge) ? EuCond::kGe : EuCond::kG;
            for (uint8_t c = 0; c < 4u; ++c) {
                if ((mask & (1u << c)) == 0u) continue;
                const EuReg a = ensure_reg(load_comp(inst.src[0], c, EuType::kF), scr0);
                const EuReg c_r = load_comp(inst.src[1], c, EuType::kF);
                b.saturate = false;
                b.cmp(EuReg::null_reg(EuType::kF), cc, a, c_r);
                b.mov(scr1.with_type(EuType::kUd), EuReg::imm_u(0u));
                b.pred = EuPred::kNormal;
                b.mov(scr1.with_type(EuType::kUd), EuReg::imm_u(0xFFFFFFFFu));
                b.pred = EuPred::kNone;
                b.mov(dst_comp(inst.dst, c, EuType::kUd), scr1.with_type(EuType::kUd));
            }
            break;
        }
        case Op::kIAdd: case Op::kISub: case Op::kIMul: {
            for (uint8_t c = 0; c < 4u; ++c) {
                if ((mask & (1u << c)) == 0u) continue;
                const EuReg a = ensure_reg(load_comp(inst.src[0], c, EuType::kD), scr0);
                EuReg c_r = load_comp(inst.src[1], c, EuType::kD);
                if (inst.op == Op::kISub) {
                    if (c_r.file == EuFile::kImm) c_r.imm = static_cast<uint32_t>(-static_cast<int32_t>(c_r.imm));
                    else c_r = c_r.neg();
                }
                b.emit_alu2(inst.op == Op::kIMul ? EuOp::kMul : EuOp::kAdd, dst_comp(inst.dst, c, EuType::kD), a, c_r);
            }
            break;
        }
        case Op::kINeg: case Op::kIAbs: {
            for (uint8_t c = 0; c < 4u; ++c) {
                if ((mask & (1u << c)) == 0u) continue;
                const EuReg a = ensure_reg(load_comp(inst.src[0], c, EuType::kD), scr0);
                b.mov(dst_comp(inst.dst, c, EuType::kD), (inst.op == Op::kINeg) ? a.neg() : a.do_abs());
            }
            break;
        }
        case Op::kIMin: case Op::kIMax: case Op::kUMin: case Op::kUMax: {
            const EuType ty = (inst.op == Op::kUMin || inst.op == Op::kUMax) ? EuType::kUd : EuType::kD;
            const EuCond cc = (inst.op == Op::kIMin || inst.op == Op::kUMin) ? EuCond::kL : EuCond::kGe;
            for (uint8_t c = 0; c < 4u; ++c) {
                if ((mask & (1u << c)) == 0u) continue;
                const EuReg a = ensure_reg(load_comp(inst.src[0], c, ty), scr0);
                b.sel(dst_comp(inst.dst, c, ty), a, load_comp(inst.src[1], c, ty), cc);
            }
            break;
        }
        case Op::kAnd: case Op::kOr: case Op::kXor: case Op::kShl: case Op::kUShr: case Op::kIShr: {
            const EuType ty = (inst.op == Op::kIShr) ? EuType::kD : EuType::kUd;
            const EuOp lop = (inst.op == Op::kAnd)  ? EuOp::kAnd :
                             (inst.op == Op::kOr)   ? EuOp::kOr  :
                             (inst.op == Op::kXor)  ? EuOp::kXor :
                             (inst.op == Op::kShl)  ? EuOp::kShl :
                             (inst.op == Op::kUShr) ? EuOp::kShr : EuOp::kAsr;
            for (uint8_t c = 0; c < 4u; ++c) {
                if ((mask & (1u << c)) == 0u) continue;
                const EuReg a = ensure_reg(load_comp(inst.src[0], c, ty), scr0);
                b.emit_alu2(lop, dst_comp(inst.dst, c, ty), a, load_comp(inst.src[1], c, ty));
            }
            break;
        }
        case Op::kNot: {
            for (uint8_t c = 0; c < 4u; ++c) {
                if ((mask & (1u << c)) == 0u) continue;
                b.not_op(dst_comp(inst.dst, c, EuType::kUd), load_comp(inst.src[0], c, EuType::kUd));
            }
            break;
        }
        case Op::kILt: case Op::kIGe: case Op::kIEq: case Op::kINe: case Op::kULt: case Op::kUGe: {
            const EuType ty = (inst.op == Op::kULt || inst.op == Op::kUGe) ? EuType::kUd : EuType::kD;
            const EuCond cc = (inst.op == Op::kILt || inst.op == Op::kULt) ? EuCond::kL :
                              (inst.op == Op::kIGe || inst.op == Op::kUGe) ? EuCond::kGe :
                              (inst.op == Op::kIEq) ? EuCond::kEq : EuCond::kNeq;
            for (uint8_t c = 0; c < 4u; ++c) {
                if ((mask & (1u << c)) == 0u) continue;
                const EuReg a = ensure_reg(load_comp(inst.src[0], c, ty), scr0);
                b.cmp(EuReg::null_reg(ty), cc, a, load_comp(inst.src[1], c, ty));
                b.mov(scr1.with_type(EuType::kUd), EuReg::imm_u(0u));
                b.pred = EuPred::kNormal;
                b.mov(scr1.with_type(EuType::kUd), EuReg::imm_u(0xFFFFFFFFu));
                b.pred = EuPred::kNone;
                b.mov(dst_comp(inst.dst, c, EuType::kUd), scr1.with_type(EuType::kUd));
            }
            break;
        }
        case Op::kI2F: case Op::kU2F: {
            const EuType st = (inst.op == Op::kI2F) ? EuType::kD : EuType::kUd;
            for (uint8_t c = 0; c < 4u; ++c) {
                if ((mask & (1u << c)) == 0u) continue;
                b.saturate = sat;
                b.mov(dst_comp(inst.dst, c, EuType::kF), load_comp(inst.src[0], c, st));
                b.saturate = false;
            }
            break;
        }
        case Op::kF2I: case Op::kF2U: {
            const EuType dt = (inst.op == Op::kF2I) ? EuType::kD : EuType::kUd;
            for (uint8_t c = 0; c < 4u; ++c) {
                if ((mask & (1u << c)) == 0u) continue;
                b.mov(dst_comp(inst.dst, c, dt), load_comp(inst.src[0], c, EuType::kF));
            }
            break;
        }
        case Op::kTex: case Op::kTxb: case Op::kTxl: case Op::kTxp: case Op::kTxf: {
            if (inst.unit >= 16u) return fail_compile(err, "FS sampler unit >= 16");
            if (inst.target != TexTarget::k2D && inst.target != TexTarget::kRect &&
                inst.target != TexTarget::kCube && inst.target != TexTarget::k1D &&
                inst.target != TexTarget::k3D && inst.target != TexTarget::kShadow2D) {
                return fail_compile(err, "unsupported FS texture target");
            }
            const uint8_t bti = static_cast<uint8_t>(8u + inst.unit); // BTI 0..7 = RTs, 8..23 = FS textures
            b.saturate = false;
            uint8_t mlen = 3u; // m0 (header from r0), m1 (u), m2 (v)
            if (inst.op == Op::kTxp) {
                const EuReg q = ensure_reg(load_comp(inst.src[0], 3, EuType::kF), scr0);
                b.send_math(scr1, kMathInv, 1u, q, false, false);
                const EuReg u = ensure_reg(load_comp(inst.src[0], 0, EuType::kF), scr0);
                b.mul(EuReg::mrf(1u), u, scr1);
                const EuReg v = ensure_reg(load_comp(inst.src[0], 1, EuType::kF), scr0);
                b.mul(EuReg::mrf(2u), v, scr1);
            } else {
                const EuType cty = (inst.op == Op::kTxf) ? EuType::kD : EuType::kF;
                b.mov(EuReg::mrf(1u, 0, cty), load_comp(inst.src[0], 0, cty));
                b.mov(EuReg::mrf(2u, 0, cty), load_comp(inst.src[0], 1, cty));
            }
            uint8_t msg_type = (gen == I965Gen::kGen4) ? kSampGen4Sample : kSampGen5Sample;
            if (inst.target == TexTarget::kCube || inst.target == TexTarget::k3D) {
                b.mov(EuReg::mrf(3u), load_comp(inst.src[0], 2, EuType::kF));
                mlen = 4u;
            }
            if (inst.op == Op::kTxb) {
                b.mov(EuReg::mrf(mlen), load_comp(inst.src[1], 0, EuType::kF));
                ++mlen;
                msg_type = (gen == I965Gen::kGen4) ? kSampGen4Sample : kSampGen5SampleBias;
            } else if (inst.op == Op::kTxl) {
                b.mov(EuReg::mrf(mlen), load_comp(inst.src[1], 0, EuType::kF));
                ++mlen;
                msg_type = (gen == I965Gen::kGen4) ? kSampGen4SampleLod : kSampGen5SampleLod;
            } else if (inst.op == Op::kTxf) {
                b.mov(EuReg::mrf(3u, 0, EuType::kD), EuReg::imm_d(0));
                b.mov(EuReg::mrf(4u, 0, EuType::kD), load_comp(inst.src[1], 0, EuType::kD));
                mlen = 5u;
                msg_type = (gen == I965Gen::kGen4) ? kSampGen4Ld : kSampGen5Ld;
            } else if (inst.target == TexTarget::kShadow2D) {
                b.mov(EuReg::mrf(3u), EuReg::imm_f(0.0f));
                b.mov(EuReg::mrf(4u), load_comp(inst.src[0], 2, EuType::kF));
                mlen = 5u;
                msg_type = (gen == I965Gen::kGen4) ? kSampGen4Sample : kSampGen5SampleCmp;
            }
            // Receive 4 GRFs (R, G, B, A) into scr0..scr3, then copy masked components to dst.
            b.send_sampler(scr0, 0u, EuReg::grf(0u, 0, EuType::kUd), bti, inst.unit, msg_type, mlen, 4u, kSampSimd8);
            for (uint8_t c = 0; c < 4u; ++c) {
                if ((mask & (1u << c)) == 0u) continue;
                b.saturate = sat;
                b.mov(dst_comp(inst.dst, c, EuType::kF), EuReg::grf(static_cast<uint8_t>(scr_base + c)));
                b.saturate = false;
            }
            break;
        }
        case Op::kKill: {
            if (inst.src[0].file == File::kNone) {
                b.flag_subreg = 1u;
                b.cmp(EuReg::null_reg(EuType::kUd), EuCond::kNz, EuReg::grf(0u, 0, EuType::kUd), EuReg::grf(0u, 0, EuType::kUd));
                b.flag_subreg = 0u;
            } else {
                const EuReg cond_r = ensure_reg(load_comp(inst.src[0], 0, EuType::kUd), scr0);
                b.flag_subreg = 1u;
                b.pred = EuPred::kNormal;
                b.cmp(EuReg::null_reg(EuType::kUd), EuCond::kEq, cond_r, EuReg::imm_u(0u));
                b.pred = EuPred::kNone;
                b.flag_subreg = 0u;
            }
            break;
        }
        case Op::kIf: {
            if (cf_sp >= 16u) return fail_compile(err, "control flow too deep");
            const EuReg c = ensure_reg(load_comp(inst.src[0], 0, EuType::kUd), scr0);
            b.cmp(EuReg::null_reg(EuType::kUd), EuCond::kNz, c, EuReg::imm_u(0u));
            cf_stack[cf_sp] = CfFrame{};
            cf_stack[cf_sp].is_loop = false;
            cf_stack[cf_sp].head_idx = b.emit_if(EuExec::k8);
            ++cf_sp;
            break;
        }
        case Op::kElse: {
            if (cf_sp == 0u || cf_stack[cf_sp - 1u].is_loop) return fail_compile(err, "mismatched ELSE");
            CfFrame& fr = cf_stack[cf_sp - 1u];
            fr.else_idx = b.emit_else(EuExec::k8);
            fr.has_else = true;
            b.patch_jump(fr.head_idx, static_cast<int32_t>(fr.else_idx - fr.head_idx));
            break;
        }
        case Op::kEndIf: {
            if (cf_sp == 0u || cf_stack[cf_sp - 1u].is_loop) return fail_compile(err, "mismatched ENDIF");
            CfFrame& fr = cf_stack[--cf_sp];
            const uint32_t end_idx = b.emit_endif(EuExec::k8, 1u);
            if (fr.has_else) {
                b.patch_jump(fr.else_idx, static_cast<int32_t>(end_idx - fr.else_idx));
            } else {
                b.patch_jump(fr.head_idx, static_cast<int32_t>(end_idx - fr.head_idx));
            }
            break;
        }
        case Op::kLoop: {
            if (cf_sp >= 16u) return fail_compile(err, "control flow too deep");
            cf_stack[cf_sp] = CfFrame{};
            cf_stack[cf_sp].is_loop = true;
            cf_stack[cf_sp].head_idx = b.emit_do();
            ++cf_sp;
            break;
        }
        case Op::kBreak: {
            int lp = static_cast<int>(cf_sp) - 1;
            while (lp >= 0 && !cf_stack[lp].is_loop) --lp;
            if (lp < 0 || cf_stack[lp].nbreaks >= 8u) return fail_compile(err, "invalid BREAK");
            cf_stack[lp].breaks[cf_stack[lp].nbreaks++] = b.emit_break(EuExec::k8);
            break;
        }
        case Op::kCont: {
            int lp = static_cast<int>(cf_sp) - 1;
            while (lp >= 0 && !cf_stack[lp].is_loop) --lp;
            if (lp < 0 || cf_stack[lp].nconts >= 8u) return fail_compile(err, "invalid CONT");
            cf_stack[lp].conts[cf_stack[lp].nconts++] = b.emit_cont(EuExec::k8);
            break;
        }
        case Op::kEndLoop: {
            if (cf_sp == 0u || !cf_stack[cf_sp - 1u].is_loop) return fail_compile(err, "mismatched ENDLOOP");
            CfFrame& fr = cf_stack[--cf_sp];
            const uint32_t wh_idx = b.emit_while(EuExec::k8, static_cast<int32_t>(fr.head_idx) - static_cast<int32_t>(b.size()));
            for (uint32_t k = 0; k < fr.nbreaks; ++k) {
                b.patch_jump(fr.breaks[k], static_cast<int32_t>(wh_idx - fr.breaks[k] + 1u));
            }
            for (uint32_t k = 0; k < fr.nconts; ++k) {
                b.patch_jump(fr.conts[k], static_cast<int32_t>(wh_idx - fr.conts[k]));
            }
            break;
        }
        case Op::kRet:
            break;
        default:
            return fail_compile(err, "unsupported FS opcode");
        }
    }

    // --- WM Epilogue: Render Target FB Write (SIMD8 Single-Source Subspan01) ---
    b.saturate = false;
    b.pred = EuPred::kNone;
    if (out.uses_kill) {
        b.no_mask = true;
        b.exec = EuExec::k1;
        b.mov(EuReg::grf(0u, 0u, EuType::kUw), EuReg::flag(1u));
        b.exec = EuExec::k8;
        b.no_mask = false;
    }

    // Find highest written render target (at least RT0 even if depth-only).
    uint32_t last_rt = 0u;
    for (uint32_t rt = 0; rt < 4u; ++rt) {
        if (color_out_idx[rt] >= 0) last_rt = rt;
    }
    for (uint32_t rt = 0; rt <= last_rt; ++rt) {
        const bool is_last = (rt == last_rt);
        if (rt > 0u && color_out_idx[rt] < 0) continue;

        // Header: m0 <- r0 (implied by SEND src0), m1 <- r1 (explicit MOV NoMask).
        b.no_mask = true;
        b.mov(EuReg::mrf(1u, 0, EuType::kUd), EuReg::grf(1u, 0, EuType::kUd));
        b.no_mask = false;

        if (color_out_idx[rt] >= 0) {
            const uint32_t ob = out_base + static_cast<uint32_t>(color_out_idx[rt]) * 4u;
            for (uint32_t c = 0; c < 4u; ++c) {
                b.mov(EuReg::mrf(static_cast<uint8_t>(2u + c)), EuReg::grf(static_cast<uint8_t>(ob + c)));
            }
        } else {
            for (uint32_t c = 0; c < 4u; ++c) {
                b.mov(EuReg::mrf(static_cast<uint8_t>(2u + c)), EuReg::imm_f(0.0f));
            }
        }
        uint8_t mlen = 6u;
        if (is_last && depth_out_idx >= 0) {
            const uint32_t db = out_base + static_cast<uint32_t>(depth_out_idx) * 4u;
            b.mov(EuReg::mrf(6u), EuReg::grf(static_cast<uint8_t>(db)));
            mlen = 7u;
        }
        b.send_fb_write(0u, EuReg::grf(0u, 0, EuType::kUw), static_cast<uint8_t>(rt), mlen, is_last, is_last);
    }

    if (b.failed) return fail_compile(err, "FS EU allocation failed");
    out.code = static_cast<gpu::Vec<EuInst>&&>(b.code);
    return true;
}

// ============================================================================
// Setup (SF) Kernel Compilation (Gen4 / Gen4.5 / Gen5)
// ============================================================================

bool compile_sf(const SfKey& key, CompiledSf& out) {
    out = CompiledSf{};
    const uint32_t num_attrs = (key.num_vue_slots >= 3u) ? (key.num_vue_slots - 2u) : 1u; // POS + varyings
    const uint32_t nr_attr_regs = (num_attrs + 1u) / 2u; // 2 vec4 attributes per GRF (8 floats)
    const uint32_t nr_verts = (key.prim == SfPrimKind::kTri) ? 3u : (key.prim == SfPrimKind::kLine) ? 2u : 1u;

    out.urb_read_offset = 1u; // Skip PSIZ(0) & NDC(1) -> start reading at POS(2) = 1 HWORD (32B)
    out.urb_read_len = nr_attr_regs;
    // Each setup reg emits 4 256-bit HWORDs (2 512-bit URB rows).
    out.urb_entry_rows = nr_attr_regs * 2u;
    if (out.urb_entry_rows < 1u) out.urb_entry_rows = 1u;

    // SF thread GRF layout (Gen4/4.5/5 PRM):
    //   r0: thread header (URB handle)
    //   r1.1=pv(D), r1.2=det, r1.3=dx0, r1.4=dx2, r1.5=dy0, r1.6=dy2
    //   r2.0=z0, r2.1=inv_w0, r2.2=z1, r2.3=inv_w1, r2.4=z2, r2.5=inv_w2
    //   r3 .. : vert[0], vert[1], vert[2] (each nr_attr_regs GRFs)
    const uint8_t vert_base[3] = {
        3u,
        static_cast<uint8_t>(3u + nr_attr_regs),
        static_cast<uint8_t>(3u + nr_attr_regs * 2u),
    };
    const uint8_t inv_det_r   = static_cast<uint8_t>(3u + nr_attr_regs * nr_verts);
    const uint8_t a1_sub_a0_r = static_cast<uint8_t>(inv_det_r + 1u);
    const uint8_t a2_sub_a0_r = static_cast<uint8_t>(inv_det_r + 2u);
    const uint8_t tmp_r       = static_cast<uint8_t>(inv_det_r + 3u);
    out.total_grf = round_up_pow2(static_cast<uint32_t>(tmp_r) + 1u, 16u);

    EuBuilder b(key.gen);
    b.align16 = false;
    b.no_mask = true;
    b.exec = EuExec::k8;

    const EuReg det     = EuReg::grf(1u, 8u).as_vec1();
    const EuReg dx0     = EuReg::grf(1u, 12u).as_vec1();
    const EuReg dx2     = EuReg::grf(1u, 16u).as_vec1();
    const EuReg dy0     = EuReg::grf(1u, 20u).as_vec1();
    const EuReg dy2     = EuReg::grf(1u, 24u).as_vec1();
    const EuReg inv_det = EuReg::grf(inv_det_r, 0u).as_vec1();
    const EuReg a1_sub  = EuReg::grf(a1_sub_a0_r, 0u).as_vec8();
    const EuReg a2_sub  = EuReg::grf(a2_sub_a0_r, 0u).as_vec8();
    const EuReg tmp     = EuReg::grf(tmp_r, 0u).as_vec8();
    const EuReg m1Cx    = EuReg::mrf(1u, 0u).as_vec8();
    const EuReg m2Cy    = EuReg::mrf(2u, 0u).as_vec8();
    const EuReg m3C0    = EuReg::mrf(3u, 0u).as_vec8();

    // 1. Invert determinant for triangle / line setup.
    if (nr_verts >= 2u) {
        b.exec = EuExec::k1;
        b.send_math(inv_det, kMathInv, 0u, det, true, false);
        b.exec = EuExec::k8;
    }

    // 2. Copy (z, 1/w) from r2 into lanes 2..3 of each vertex's POS attribute (slot 2).
    b.exec = EuExec::k2;
    for (uint32_t v = 0; v < nr_verts; ++v) {
        const EuReg dst_zw = EuReg::grf(vert_base[v], 8u).as_vec2();
        const EuReg src_zw = EuReg::grf(2u, static_cast<uint8_t>(v * 8u)).as_vec2();
        b.mov(dst_zw, src_zw);
    }
    b.exec = EuExec::k8;

    // 3. Emit plane coefficients (m1=dA/dx, m2=dA/dy, m3=C0) per pair of attributes.
    for (uint32_t i = 0; i < nr_attr_regs; ++i) {
        const bool is_last = (i + 1u == nr_attr_regs);
        const uint32_t slot0 = 2u + i * 2u;
        const uint32_t slot1 = slot0 + 1u;
        const bool has_slot1 = (slot1 < key.num_vue_slots);

        uint16_t pc_persp = 0u;
        uint16_t pc_linear = 0u;

        // Slot 0 (first 4 lanes): POS (slot 2) is linear non-perspective; varyings follow interp_modes[].
        if (slot0 == 2u) {
            pc_linear |= 0x0Fu;
        } else {
            const auto im = static_cast<gpu::shader::Interp>(key.interp_modes[slot0]);
            if (im == gpu::shader::Interp::kSmooth) {
                pc_persp |= 0x0Fu;
                pc_linear |= 0x0Fu;
            } else if (im == gpu::shader::Interp::kNoPerspective) {
                pc_linear |= 0x0Fu;
            }
        }
        if (has_slot1) {
            const auto im = static_cast<gpu::shader::Interp>(key.interp_modes[slot1]);
            if (im == gpu::shader::Interp::kSmooth) {
                pc_persp |= 0xF0u;
                pc_linear |= 0xF0u;
            } else if (im == gpu::shader::Interp::kNoPerspective) {
                pc_linear |= 0xF0u;
            }
        }

        const EuReg a0 = EuReg::grf(static_cast<uint8_t>(vert_base[0] + i), 0u).as_vec8();
        const EuReg a1 = EuReg::grf(static_cast<uint8_t>(vert_base[1] + i), 0u).as_vec8();
        const EuReg a2 = EuReg::grf(static_cast<uint8_t>(vert_base[2] + i), 0u).as_vec8();

        if (key.prim == SfPrimKind::kPoint) {
            b.mov(m1Cx, EuReg::imm_f(0.0f));
            b.mov(m2Cy, EuReg::imm_f(0.0f));
            b.mov(m3C0, a0);
        } else {
            // Perspective pre-multiply by inv_w for smooth varyings.
            if (pc_persp != 0u) {
                if (pc_persp != 0xFFu) {
                    b.exec = EuExec::k1;
                    b.mov(EuReg::flag(0u), EuReg::imm_uw(pc_persp));
                    b.exec = EuExec::k8;
                    b.pred = EuPred::kNormal;
                }
                b.mul(a0, a0, EuReg::grf(2u, 4u).as_vec1());
                b.mul(a1, a1, EuReg::grf(2u, 12u).as_vec1());
                if (nr_verts == 3u) b.mul(a2, a2, EuReg::grf(2u, 20u).as_vec1());
                b.pred = EuPred::kNone;
            }

            // Default dA/dx = dA/dy = 0 for flat channels.
            if (pc_linear != 0xFFu) {
                b.mov(m1Cx, EuReg::imm_f(0.0f));
                b.mov(m2Cy, EuReg::imm_f(0.0f));
            }
            if (pc_linear != 0u) {
                if (pc_linear != 0xFFu) {
                    b.exec = EuExec::k1;
                    b.mov(EuReg::flag(0u), EuReg::imm_uw(pc_linear));
                    b.exec = EuExec::k8;
                    b.pred = EuPred::kNormal;
                }
                b.add(a1_sub, a1, a0.neg());
                if (nr_verts == 3u) {
                    b.add(a2_sub, a2, a0.neg());
                    // dA/dx = ((a1 - a0)*dy2 - (a2 - a0)*dy0) * inv_det
                    b.mul(EuReg::null_reg(EuType::kF), a1_sub, dy2);
                    b.mac(tmp, a2_sub, dy0.neg());
                    b.mul(m1Cx, tmp, inv_det);
                    // dA/dy = ((a2 - a0)*dx0 - (a1 - a0)*dx2) * inv_det
                    b.mul(EuReg::null_reg(EuType::kF), a2_sub, dx0);
                    b.mac(tmp, a1_sub, dx2.neg());
                    b.mul(m2Cy, tmp, inv_det);
                } else {
                    // Line: dA/dx = (a1 - a0) * dx0 * inv_det, dA/dy = (a1 - a0) * dy0 * inv_det
                    b.mul(tmp, a1_sub, inv_det);
                    b.mul(m1Cx, tmp, dx0);
                    b.mul(m2Cy, tmp, dy0);
                }
                b.pred = EuPred::kNone;
            }
            b.mov(m3C0, a0);
        }

        // Write transposed plane coefficients to SF URB entry (4 HWORDs per setup reg).
        b.send_urb_write(EuReg::null_reg(EuType::kUd), 0u, EuReg::grf(0u, 0, EuType::kUd).as_vec8(),
                         4u, 0u, static_cast<uint8_t>(i * 4u), kUrbSwzTranspose,
                         false, true, is_last, is_last);
    }

    if (b.failed) return false;
    out.code = static_cast<gpu::Vec<EuInst>&&>(b.code);
    return true;
}

// ============================================================================
// Clipper (CLIP) Kernel Compilation (Gen4 / Gen4.5 / Gen5)
// ============================================================================

bool compile_clip(I965Gen gen, uint32_t num_vue_slots, CompiledClip& out) {
    out = CompiledClip{};
    out.urb_read_len = (num_vue_slots + 1u) / 2u;
    if (out.urb_read_len < 1u) out.urb_read_len = 1u;
    out.total_grf = 16u;

    EuBuilder b(gen);
    b.align16 = false;
    b.no_mask = true;
    b.exec = EuExec::k8;

    const EuReg r0 = EuReg::grf(0u, 0, EuType::kUd).as_vec8();
    if (gen == I965Gen::kGen5) {
        // Ironlake (Gen5) CLIP threads must execute FF_SYNC before releasing/writing URB entries.
        b.send_ff_sync(r0, 0u, r0, true, 1u, false);
    }
    // Terminate thread cleanly releasing any allocated URB entry (hardware guardband handles trivial accept/reject).
    b.send_urb_write(EuReg::null_reg(EuType::kUd), 0u, r0, 1u, 0u, 0u,
                     kUrbSwzNone, false, false, true, true);

    if (b.failed) return false;
    out.code = static_cast<gpu::Vec<EuInst>&&>(b.code);
    return true;
}

} // namespace fb::i965
