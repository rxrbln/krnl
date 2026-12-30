// ARM Mali Bifrost (JM v7) shader compiler lowering gpu::shader::Module IR to Bifrost ISA clauses
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/mali-bifrost/bifrost_isa.h"
#include "drivers/mali-bifrost/bifrost_regs.h"
#include "core/shader/ir.h"

namespace fb::bifrost::isa {
namespace {

namespace S = gpu::shader;

constexpr uint8_t kScratch0 = 52u;
constexpr uint8_t kScratch1 = 53u;
constexpr uint8_t kScratch2 = 54u;
constexpr uint8_t kScratch3 = 55u;

// High-level clause builder that stitches flow_control, next_message_type, and dependencies.
struct Builder {
    gpu::Vec<Clause> clauses;
    uint8_t pending_wait = 0u;
    uint32_t max_reg = 4u;
    bool failed = false;

    void touch_reg(uint8_t r) {
        if (r < 56u && uint32_t(r) + 1u > max_reg) max_reg = uint32_t(r) + 1u;
    }

    // Assign a register to a read port in RegCtrl; returns the assigned SrcPort.
    static SrcPort alloc_read(RegCtrl& rc, uint8_t reg) {
        if (rc.enabled[0] && rc.slot[0] == reg) return SrcPort::kPort0;
        if (rc.enabled[1] && rc.slot[1] == reg) return SrcPort::kPort1;
        if (rc.slot2_op == RegOp::kRead && rc.slot[2] == reg) return SrcPort::kPort2;
        if (!rc.enabled[0]) { rc.enabled[0] = true; rc.slot[0] = reg; return SrcPort::kPort0; }
        if (!rc.enabled[1]) { rc.enabled[1] = true; rc.slot[1] = reg; return SrcPort::kPort1; }
        rc.slot2_op = RegOp::kRead;
        rc.slot[2] = reg;
        return SrcPort::kPort2;
    }

    // Finalize slot ordering (63-x trick requires slot[1] > slot[0], so flip ports if swapped).
    static void fix_port_order(RegCtrl& rc, SrcPort* ports, unsigned nports) {
        if (rc.enabled[0] && rc.enabled[1] && rc.slot[1] < rc.slot[0]) {
            const uint8_t t = rc.slot[0];
            rc.slot[0] = rc.slot[1];
            rc.slot[1] = t;
            for (unsigned i = 0; i < nports; ++i) {
                if (ports[i] == SrcPort::kPort0)      ports[i] = SrcPort::kPort1;
                else if (ports[i] == SrcPort::kPort1) ports[i] = SrcPort::kPort0;
            }
        }
    }

    void push_clause(Clause c) {
        if (failed) return;
        c.header.dependency_wait |= pending_wait;
        pending_wait = 0u;
        if (!clauses.push(c)) failed = true;
    }

    void wait_slot(uint8_t slot) {
        pending_wait |= uint8_t(1u << (slot & 7u));
    }

    // Emit a single-tuple FMA-only clause writing dst_reg.
    void emit_fma1(uint8_t dst, uint32_t fma_word, RegCtrl rc,
                   const uint64_t* consts = nullptr, uint8_t nconsts = 0u) {
        touch_reg(dst);
        rc.first_instruction = true;
        rc.slot[3] = dst;
        rc.slot3_op = RegOp::kWrite;
        rc.slot3_fma = true;
        Clause c{};
        c.tuple_count = 1u;
        c.tuples[0] = pack_tuple(pack_regs(rc), fma_word, add_nop());
        for (uint8_t i = 0; i < nconsts && i < 6u; ++i) c.constants[i] = consts[i];
        c.constant_count = nconsts;
        push_clause(c);
    }

    // Emit a single-tuple ADD-only clause writing dst_reg (no message).
    void emit_add1(uint8_t dst, uint32_t add_word, RegCtrl rc,
                   const uint64_t* consts = nullptr, uint8_t nconsts = 0u) {
        touch_reg(dst);
        rc.first_instruction = true;
        rc.slot[3] = dst;
        rc.slot3_op = RegOp::kWrite;
        rc.slot3_fma = false;
        Clause c{};
        c.tuple_count = 1u;
        c.tuples[0] = pack_tuple(pack_regs(rc), fma_nop(), add_word);
        for (uint8_t i = 0; i < nconsts && i < 6u; ++i) c.constants[i] = consts[i];
        c.constant_count = nconsts;
        push_clause(c);
    }

    void emit_mov_imm32(uint8_t dst, uint32_t bits) {
        RegCtrl rc{};
        const uint64_t c0 = uint64_t(bits);
        rc.fau_idx = fau_const_slot(0u, c0);
        emit_fma1(dst, fma_mov_i32(SrcPort::kFauLo), rc, &c0, 1u);
    }

    void emit_mov_uniform(uint8_t dst, uint8_t push_word) {
        RegCtrl rc{};
        rc.fau_idx = fau_uniform(push_word >> 1);
        const SrcPort p = (push_word & 1u) ? SrcPort::kFauHi : SrcPort::kFauLo;
        emit_fma1(dst, fma_mov_i32(p), rc);
    }

    void emit_mov_reg(uint8_t dst, uint8_t src) {
        if (dst == src) return;
        touch_reg(src);
        RegCtrl rc{};
        const SrcPort p0 = alloc_read(rc, src);
        emit_fma1(dst, fma_mov_i32(p0), rc);
    }

    void emit_fadd(uint8_t dst, uint8_t a, uint8_t b,
                   bool neg0 = false, bool neg1 = false,
                   bool abs0 = false, bool abs1 = false,
                   Clamp clamp = Clamp::kNone) {
        touch_reg(a); touch_reg(b);
        RegCtrl rc{};
        SrcPort p[2] = {alloc_read(rc, a), alloc_read(rc, b)};
        fix_port_order(rc, p, 2u);
        emit_fma1(dst, fma_fadd_f32(p[0], p[1], neg0, neg1, abs0, abs1, clamp), rc);
    }

    void emit_fmul(uint8_t dst, uint8_t a, uint8_t b,
                   bool neg0 = false, bool neg1 = false,
                   bool abs0 = false, bool abs1 = false,
                   Clamp clamp = Clamp::kNone) {
        touch_reg(a); touch_reg(b);
        RegCtrl rc{};
        rc.fau_idx = kFauZero;
        SrcPort p[2] = {alloc_read(rc, a), alloc_read(rc, b)};
        fix_port_order(rc, p, 2u);
        emit_fma1(dst, fma_fma_f32(p[0], p[1], SrcPort::kFauLo, neg0, neg1, false, abs0, abs1, false, clamp), rc);
    }

    void emit_fma(uint8_t dst, uint8_t a, uint8_t b, uint8_t c,
                  bool neg0 = false, bool neg1 = false, bool neg2 = false,
                  bool abs0 = false, bool abs1 = false, bool abs2 = false,
                  Clamp clamp = Clamp::kNone) {
        touch_reg(a); touch_reg(b); touch_reg(c);
        RegCtrl rc{};
        SrcPort p[3] = {alloc_read(rc, a), alloc_read(rc, b), alloc_read(rc, c)};
        fix_port_order(rc, p, 3u);
        emit_fma1(dst, fma_fma_f32(p[0], p[1], p[2], neg0, neg1, neg2, abs0, abs1, abs2, clamp), rc);
    }

    void emit_fmin(uint8_t dst, uint8_t a, uint8_t b,
                   bool neg0 = false, bool neg1 = false,
                   bool abs0 = false, bool abs1 = false,
                   Clamp clamp = Clamp::kNone) {
        touch_reg(a); touch_reg(b);
        RegCtrl rc{};
        SrcPort p[2] = {alloc_read(rc, a), alloc_read(rc, b)};
        fix_port_order(rc, p, 2u);
        emit_add1(dst, add_fmin_f32(p[0], p[1], neg0, neg1, abs0, abs1, clamp), rc);
    }

    void emit_fmax(uint8_t dst, uint8_t a, uint8_t b,
                   bool neg0 = false, bool neg1 = false,
                   bool abs0 = false, bool abs1 = false,
                   Clamp clamp = Clamp::kNone) {
        touch_reg(a); touch_reg(b);
        RegCtrl rc{};
        SrcPort p[2] = {alloc_read(rc, a), alloc_read(rc, b)};
        fix_port_order(rc, p, 2u);
        emit_add1(dst, add_fmax_f32(p[0], p[1], neg0, neg1, abs0, abs1, clamp), rc);
    }

    void emit_frcp(uint8_t dst, uint8_t a, bool neg0 = false, bool abs0 = false) {
        touch_reg(a);
        RegCtrl rc{};
        const SrcPort p0 = alloc_read(rc, a);
        emit_add1(dst, add_frcp_f32(p0, neg0, abs0), rc);
    }

    void emit_frsq(uint8_t dst, uint8_t a, bool neg0 = false, bool abs0 = false) {
        touch_reg(a);
        RegCtrl rc{};
        const SrcPort p0 = alloc_read(rc, a);
        emit_add1(dst, add_frsq_f32(p0, neg0, abs0), rc);
    }

    void emit_fround(uint8_t dst, uint8_t a, RoundMode r, bool neg0 = false, bool abs0 = false) {
        touch_reg(a);
        RegCtrl rc{};
        const SrcPort p0 = alloc_read(rc, a);
        emit_fma1(dst, fma_fround_f32(p0, r, neg0, abs0), rc);
    }

    void emit_fcmp(uint8_t dst, uint8_t a, uint8_t b, Cmpf cmpf,
                   bool neg0 = false, bool neg1 = false,
                   bool abs0 = false, bool abs1 = false) {
        touch_reg(a); touch_reg(b);
        RegCtrl rc{};
        SrcPort p[2] = {alloc_read(rc, a), alloc_read(rc, b)};
        fix_port_order(rc, p, 2u);
        emit_fma1(dst, fma_fcmp_f32(p[0], p[1], cmpf, CmpResult::kM1, neg0, neg1, abs0, abs1), rc);
    }

    void emit_sel(uint8_t dst, uint8_t cond, uint8_t if_true, uint8_t if_false) {
        // CSEL.f32.ne(cond, 0.0, if_true, if_false) — uses FAU zero for operand 1
        touch_reg(cond); touch_reg(if_true); touch_reg(if_false);
        RegCtrl rc{};
        rc.fau_idx = kFauZero;
        SrcPort p[3] = {alloc_read(rc, cond), alloc_read(rc, if_true), alloc_read(rc, if_false)};
        fix_port_order(rc, p, 3u);
        emit_fma1(dst, fma_csel_f32(p[0], SrcPort::kFauLo, p[1], p[2], Cmpf::kNe), rc);
    }

    void emit_iadd(uint8_t dst, uint8_t a, uint8_t b) {
        touch_reg(a); touch_reg(b);
        RegCtrl rc{};
        SrcPort p[2] = {alloc_read(rc, a), alloc_read(rc, b)};
        fix_port_order(rc, p, 2u);
        emit_fma1(dst, fma_iadd_i32(p[0], p[1]), rc);
    }

    void emit_isub(uint8_t dst, uint8_t a, uint8_t b) {
        touch_reg(a); touch_reg(b);
        RegCtrl rc{};
        SrcPort p[2] = {alloc_read(rc, a), alloc_read(rc, b)};
        fix_port_order(rc, p, 2u);
        emit_fma1(dst, fma_isub_i32(p[0], p[1]), rc);
    }

    void emit_imul(uint8_t dst, uint8_t a, uint8_t b) {
        touch_reg(a); touch_reg(b);
        RegCtrl rc{};
        SrcPort p[2] = {alloc_read(rc, a), alloc_read(rc, b)};
        fix_port_order(rc, p, 2u);
        emit_fma1(dst, fma_imul_i32(p[0], p[1]), rc);
    }

    void emit_shl(uint8_t dst, uint8_t a, uint8_t shift) {
        touch_reg(a); touch_reg(shift);
        RegCtrl rc{};
        rc.fau_idx = kFauZero;
        SrcPort p[2] = {alloc_read(rc, a), alloc_read(rc, shift)};
        fix_port_order(rc, p, 2u);
        emit_fma1(dst, fma_lshift_or_i32(p[0], SrcPort::kFauLo, p[1]), rc);
    }

    void emit_u2f(uint8_t dst, uint8_t a) {
        touch_reg(a);
        RegCtrl rc{};
        const SrcPort p0 = alloc_read(rc, a);
        emit_fma1(dst, fma_u32_to_f32(p0), rc);
    }

    void emit_i2f(uint8_t dst, uint8_t a) {
        touch_reg(a);
        RegCtrl rc{};
        const SrcPort p0 = alloc_read(rc, a);
        emit_fma1(dst, fma_s32_to_f32(p0), rc);
    }

    void emit_load_buffer(uint8_t dst_base, uint8_t addr_lo, uint8_t addr_hi,
                          bool vec4, uint8_t dep_slot, uint8_t seg = 0u) {
        touch_reg(uint8_t(dst_base + (vec4 ? 3u : 0u)));
        touch_reg(addr_lo); touch_reg(addr_hi);
        RegCtrl rc{};
        rc.first_instruction = true;
        SrcPort p[2] = {alloc_read(rc, addr_lo), alloc_read(rc, addr_hi)};
        fix_port_order(rc, p, 2u);
        Clause c{};
        c.header.message_type = MessageType::kLoad;
        c.header.staging_register = dst_base;
        c.header.dependency_slot = dep_slot;
        c.tuple_count = 1u;
        c.tuples[0] = pack_tuple(pack_regs(rc), fma_nop(),
                                 vec4 ? add_load_i128(p[0], p[1], seg) : add_load_i32(p[0], p[1], seg));
        push_clause(c);
        wait_slot(dep_slot);
    }

    void emit_store_buffer(uint8_t src_base, uint8_t addr_lo, uint8_t addr_hi,
                           bool vec4, uint8_t dep_slot, uint8_t seg = 0u) {
        touch_reg(uint8_t(src_base + (vec4 ? 3u : 0u)));
        touch_reg(addr_lo); touch_reg(addr_hi);
        RegCtrl rc{};
        rc.first_instruction = true;
        SrcPort p[2] = {alloc_read(rc, addr_lo), alloc_read(rc, addr_hi)};
        fix_port_order(rc, p, 2u);
        Clause c{};
        c.header.message_type = MessageType::kStore;
        c.header.staging_register = src_base;
        c.header.dependency_slot = dep_slot;
        c.tuple_count = 1u;
        c.tuples[0] = pack_tuple(pack_regs(rc), fma_nop(),
                                 vec4 ? add_store_i128(p[0], p[1], seg) : add_store_i32(p[0], p[1], seg));
        push_clause(c);
        wait_slot(dep_slot);
    }

    void emit_barrier() {
        RegCtrl rc{};
        rc.first_instruction = true;
        Clause c{};
        c.header.message_type = MessageType::kBarrier;
        c.header.staging_barrier = true;
        c.header.dependency_slot = 6u;
        c.header.dependency_wait = 0x3Fu; // drain all pending load/store slots 0..5
        c.tuple_count = 1u;
        c.tuples[0] = pack_tuple(pack_regs(rc), fma_nop(), add_barrier());
        push_clause(c);
        wait_slot(6u);
    }

    void emit_st_varying_vec4(uint8_t src_base, uint8_t base_push_word, uint32_t var_slot,
                              uint32_t total_varyings, uint8_t dep_slot) {
        // Compute ptr = var_buf_base + (vertex_id * total_varyings + var_slot) * 16
        emit_mov_uniform(kScratch0, base_push_word);
        emit_mov_uniform(kScratch1, uint8_t(base_push_word + 1u));
        emit_mov_imm32(kScratch2, total_varyings * 16u);
        emit_imul(kScratch2, kRegVertexId, kScratch2);
        if (var_slot > 0u) {
            emit_mov_imm32(kScratch3, var_slot * 16u);
            emit_iadd(kScratch2, kScratch2, kScratch3);
        }
        emit_iadd(kScratch0, kScratch0, kScratch2);
        const uint32_t fmt = pack_pixel_format(kFmtRgba32f, kCompOrderRgba, false) | (uint32_t(kRegFileFmtF32) << 24);
        emit_mov_imm32(kScratch2, fmt);
        RegCtrl rc{};
        rc.first_instruction = true;
        SrcPort p[3] = {alloc_read(rc, kScratch0), alloc_read(rc, kScratch1), alloc_read(rc, kScratch2)};
        fix_port_order(rc, p, 3u);
        Clause c{};
        c.header.message_type = MessageType::kStore;
        c.header.staging_register = src_base;
        c.header.dependency_slot = dep_slot;
        c.tuple_count = 1u;
        c.tuples[0] = pack_tuple(pack_regs(rc), fma_nop(), add_st_cvt(p[0], p[1], p[2], 3u));
        push_clause(c);
        wait_slot(dep_slot);
    }

    void emit_ld_var(uint8_t dst_base, uint8_t var_idx, uint8_t vecsize_m1, bool flat, uint8_t dep_slot) {
        touch_reg(uint8_t(dst_base + vecsize_m1));
        RegCtrl rc{};
        rc.first_instruction = true;
        uint32_t add_w = 0u;
        if (flat) {
            add_w = add_ld_var_flat_imm_f32(var_idx, vecsize_m1);
        } else {
            const SrcPort p_samp = alloc_read(rc, kRegSampleId);
            add_w = add_ld_var_imm_f32(p_samp, var_idx, vecsize_m1, 0u);
        }
        Clause c{};
        c.header.message_type = MessageType::kVarying;
        c.header.staging_register = dst_base;
        c.header.dependency_slot = dep_slot;
        c.tuple_count = 1u;
        c.tuples[0] = pack_tuple(pack_regs(rc), fma_nop(), add_w);
        push_clause(c);
        wait_slot(dep_slot);
    }

    void emit_texs_2d(uint8_t dst_base, uint8_t u_reg, uint8_t v_reg,
                      uint8_t tex_slot, uint8_t samp_slot, uint8_t dep_slot) {
        touch_reg(uint8_t(dst_base + 3u));
        touch_reg(u_reg); touch_reg(v_reg);
        RegCtrl rc{};
        rc.first_instruction = true;
        SrcPort p[2] = {alloc_read(rc, u_reg), alloc_read(rc, v_reg)};
        fix_port_order(rc, p, 2u);
        Clause c{};
        c.header.message_type = MessageType::kTex;
        c.header.staging_register = dst_base;
        c.header.dependency_slot = dep_slot;
        c.tuple_count = 1u;
        c.tuples[0] = pack_tuple(pack_regs(rc), fma_nop(),
                                 add_texs_2d_f32(p[0], p[1], tex_slot, samp_slot, true, false));
        push_clause(c);
        wait_slot(dep_slot);
    }

    void emit_ld_attr(uint8_t dst_base, uint8_t attr_idx, uint8_t vecsize_m1, uint8_t dep_slot) {
        touch_reg(uint8_t(dst_base + vecsize_m1));
        RegCtrl rc{};
        rc.first_instruction = true;
        SrcPort p[2] = {alloc_read(rc, kRegVertexId), alloc_read(rc, kRegInstanceId)};
        fix_port_order(rc, p, 2u);
        Clause c{};
        c.header.message_type = MessageType::kAttribute;
        c.header.staging_register = dst_base;
        c.header.dependency_slot = dep_slot;
        c.tuple_count = 1u;
        c.tuples[0] = pack_tuple(pack_regs(rc), fma_nop(),
                                 add_ld_attr_imm_f32(p[0], p[1], attr_idx, vecsize_m1));
        push_clause(c);
        wait_slot(dep_slot);
    }

    void emit_st_pos(uint8_t src_base, uint8_t dep_slot) {
        touch_reg(uint8_t(src_base + 3u));
        // Put SNAP4 format descriptor into kScratch0, then ST_CVT to (r58, r59, kScratch0)
        const uint32_t fmt = pack_pixel_format(kFmtSnap4, kCompOrderRgba, false) | (uint32_t(kRegFileFmtF32) << 24);
        emit_mov_imm32(kScratch0, fmt);
        RegCtrl rc{};
        rc.first_instruction = true;
        SrcPort p[3] = {alloc_read(rc, kRegPosPtrLo), alloc_read(rc, kRegPosPtrHi), alloc_read(rc, kScratch0)};
        fix_port_order(rc, p, 3u);
        Clause c{};
        c.header.message_type = MessageType::kStore;
        c.header.staging_register = src_base;
        c.header.dependency_slot = dep_slot;
        c.tuple_count = 1u;
        c.tuples[0] = pack_tuple(pack_regs(rc), fma_nop(), add_st_cvt(p[0], p[1], p[2], 3u));
        push_clause(c);
        wait_slot(dep_slot);
    }

    void emit_discard(uint8_t cond_reg) {
        touch_reg(cond_reg);
        RegCtrl rc{};
        rc.first_instruction = true;
        rc.fau_idx = kFauZero;
        const SrcPort p0 = alloc_read(rc, cond_reg);
        Clause c{};
        c.header.terminate_discarded = true;
        c.tuple_count = 1u;
        c.tuples[0] = pack_tuple(pack_regs(rc), fma_nop(), add_discard_f32(p0, SrcPort::kFauLo, Cmpf::kNe));
        push_clause(c);
    }

    void emit_fragment_epilogue(uint8_t color_base, uint8_t rt_idx = 0u) {
        // 1. +ATEST: reads coverage (r60), alpha (color_base + 3), FAU atest_datum (5)
        {
            RegCtrl rc{};
            rc.first_instruction = true;
            rc.fau_idx = kFauAtestDatum;
            SrcPort p[2] = {alloc_read(rc, kRegCoverage), alloc_read(rc, uint8_t(color_base + 3u))};
            fix_port_order(rc, p, 2u);
            rc.slot[3] = kRegCoverage;
            rc.slot3_op = RegOp::kWrite;
            rc.slot3_fma = false;
            Clause c{};
            c.header.message_type = MessageType::kAtest;
            c.header.staging_register = kRegCoverage;
            c.header.dependency_slot = 6u; // BIFROST_SLOT_ELDEST_DEPTH
            c.tuple_count = 1u;
            c.tuples[0] = pack_tuple(pack_regs(rc), fma_nop(), add_atest(p[0], p[1]));
            push_clause(c);
            wait_slot(6u);
        }
        // 2. +BLEND: staging reads color_base..color_base+3, src0=r60, src1=blend_desc.lo, src2=blend_desc.hi
        {
            RegCtrl rc{};
            rc.first_instruction = true;
            rc.fau_idx = fau_blend_desc(rt_idx);
            const SrcPort p_cov = alloc_read(rc, kRegCoverage);
            Clause c{};
            c.header.message_type = MessageType::kBlend;
            c.header.staging_register = color_base;
            c.header.dependency_slot = 7u; // BIFROST_SLOT_ELDEST_COLOUR
            c.tuple_count = 1u;
            c.tuples[0] = pack_tuple(pack_regs(rc), fma_nop(),
                                     add_blend(p_cov, SrcPort::kFauLo, SrcPort::kFauHi));
            push_clause(c);
        }
    }

    bool finalize(CompiledShader& out) {
        if (failed || clauses.empty()) return false;
        out.code.clear();
        for (size_t i = 0; i < clauses.size(); ++i) {
            Clause& c = clauses[i];
            if (i + 1u < clauses.size()) {
                c.header.flow_control = Flow::kBtbNone;
                c.header.next_clause_prefetch = true;
                c.header.next_message_type = clauses[i + 1u].header.message_type;
            } else {
                c.header.flow_control = Flow::kEnd;
                c.header.next_clause_prefetch = false;
                c.header.next_message_type = MessageType::kNone;
            }
            if (!emit_clause(c, out.code)) return false;
        }
        out.max_reg_used = max_reg;
        out.crc32 = shader_crc32(out.code.data(), out.code.size() * sizeof(Quadword));
        return true;
    }
};

} // namespace

bool emit_solid_fs(float r, float g, float b, float a, CompiledShader& out) {
    out = CompiledShader{};
    out.is_fragment = true;
    out.preload_coverage = true;
    Builder bld;
    bld.emit_mov_imm32(0u, f32_bits(r));
    bld.emit_mov_imm32(1u, f32_bits(g));
    bld.emit_mov_imm32(2u, f32_bits(b));
    bld.emit_mov_imm32(3u, f32_bits(a));
    bld.emit_fragment_epilogue(0u, 0u);
    return bld.finalize(out);
}

bool emit_varying_color_fs(uint8_t var_idx, bool flat, CompiledShader& out) {
    out = CompiledShader{};
    out.is_fragment = true;
    out.varying_count = 1u;
    out.varying_inputs[0] = 0u;
    out.varying_flat[0] = flat;
    out.preload_coverage = true;
    out.preload_sample_id = !flat;
    Builder bld;
    bld.emit_ld_var(0u, var_idx, 3u, flat, 0u);
    bld.emit_fragment_epilogue(0u, 0u);
    return bld.finalize(out);
}

bool emit_textured_fs(uint8_t uv_var_idx, uint8_t tex_slot, bool modulate_color,
                      uint8_t color_var_idx, CompiledShader& out) {
    out = CompiledShader{};
    out.is_fragment = true;
    out.varying_count = modulate_color ? 2u : 1u;
    out.varying_inputs[0] = uv_var_idx;
    out.varying_flat[0] = false;
    if (modulate_color) {
        out.varying_inputs[1] = color_var_idx;
        out.varying_flat[1] = false;
    }
    out.texture_count = 1u;
    out.sampler_count = 1u;
    out.tex_units[0] = tex_slot;
    out.preload_coverage = true;
    out.preload_sample_id = true;
    Builder bld;
    // Load UV into r4..r5, sample texture into r0..r3
    bld.emit_ld_var(4u, uv_var_idx, 1u, false, 0u);
    bld.emit_texs_2d(0u, 4u, 5u, tex_slot, tex_slot, 1u);
    if (modulate_color) {
        bld.emit_ld_var(8u, color_var_idx, 3u, false, 2u);
        for (uint8_t c = 0u; c < 4u; ++c) {
            bld.emit_fmul(c, c, uint8_t(8u + c));
        }
    }
    bld.emit_fragment_epilogue(0u, 0u);
    return bld.finalize(out);
}

bool compile_shader(const S::Module& ir, CompiledShader& out) {
    out = CompiledShader{};
    if (ir.stage != S::Stage::kFragment && ir.stage != S::Stage::kVertex && ir.stage != S::Stage::kCompute) return false;
    if (!ir.images.empty()) return false;
    if (ir.stage != S::Stage::kCompute && !ir.sbufs.empty()) return false;
    out.is_fragment = (ir.stage == S::Stage::kFragment);
    out.is_compute = (ir.stage == S::Stage::kCompute);
    if (out.is_compute) {
        out.preload_coverage = false;
        for (uint32_t i = 0; i < 3u; ++i) out.local_size[i] = ir.local_size[i] ? ir.local_size[i] : 1u;
        out.shared_bytes = ir.shared_bytes;
        for (uint32_t i = 0; i < 8u; ++i) out.sbuf_push_word[i] = 0xFFu;
    }

    // Reject control flow (except Ret / Kill, and Barrier/MemBar in compute) or unsupported stages/arrays
    for (const auto& inst : ir.code) {
        switch (inst.op) {
        case S::Op::kIf: case S::Op::kElse: case S::Op::kEndIf:
        case S::Op::kLoop: case S::Op::kEndLoop: case S::Op::kBreak: case S::Op::kCont:
        case S::Op::kEmit: case S::Op::kEndPrim:
            return false;
        case S::Op::kBarrier: case S::Op::kMemBar:
            if (!out.is_compute) return false;
            break;
        default: break;
        }
        if (inst.dst.rel != S::kNoRel) return false;
        for (unsigned s = 0; s < S::op_info(inst.op).srcs; ++s) {
            if (inst.src[s].rel != S::kNoRel) return false;
        }
    }

    // Allocate registers:
    //   r0..r3: primary output (Sem::kColor[0] for FS, Sem::kPosition for VS)
    //   r4..r51: inputs, VS extra varyings, and temporaries (up to 12 vec4 slots)
    uint8_t next_reg = out.is_compute ? 0u : 4u;
    uint8_t input_reg[S::kMaxIo]{};
    bool input_has_reg[S::kMaxIo]{};
    uint8_t vs_out_reg[S::kMaxIo]{};
    bool vs_out_has_reg[S::kMaxIo]{};
    uint8_t vs_var_out_indices[8]{};
    uint8_t temp_reg[32]{};
    bool temp_has_reg[32]{};

    auto alloc_vec4 = [&]() -> uint8_t {
        if (next_reg + 4u > 52u) return 0xFFu;
        const uint8_t r = next_reg;
        next_reg = uint8_t(next_reg + 4u);
        return r;
    };

    // Map primary output (FS color0 or VS position; compute has no outputs)
    int primary_out = -1;
    if (!out.is_compute) {
        for (size_t i = 0; i < ir.outputs.size(); ++i) {
            if (out.is_fragment && ir.outputs[i].sem == S::Sem::kColor && ir.outputs[i].index == 0u) {
                primary_out = int(i);
                break;
            }
            if (!out.is_fragment && ir.outputs[i].sem == S::Sem::kPosition) {
                primary_out = int(i);
                break;
            }
        }
        if (primary_out < 0) return false;
        if (!out.is_fragment) {
            // Allocate vec4 regs for VS non-position outputs (varyings)
            for (size_t i = 0; i < ir.outputs.size(); ++i) {
                if (int(i) == primary_out) continue;
                if (out.vs_varying_count >= 8u) return false;
                const uint8_t r = alloc_vec4();
                if (r == 0xFFu) return false;
                vs_out_reg[i] = r;
                vs_out_has_reg[i] = true;
                vs_var_out_indices[out.vs_varying_count++] = static_cast<uint8_t>(i);
            }
        }
    }

    Builder bld;

    // Emit input loads up front
    if (out.is_fragment) {
        out.preload_coverage = true;
        uint8_t dep = 0u;
        for (size_t i = 0; i < ir.inputs.size(); ++i) {
            const auto& io = ir.inputs[i];
            if (io.sem == S::Sem::kFragCoord) return false; // needs special lowering
            if (out.varying_count >= 8u) return false;
            const uint8_t reg = alloc_vec4();
            if (reg == 0xFFu) return false;
            input_reg[i] = reg;
            input_has_reg[i] = true;
            const uint8_t vslot = out.varying_count++;
            out.varying_inputs[vslot] = static_cast<uint8_t>(i);
            const bool flat = (io.interp == S::Interp::kFlat);
            out.varying_flat[vslot] = flat;
            if (!flat) out.preload_sample_id = true;
            uint8_t top_comp = 0u;
            for (uint8_t c = 0; c < 4u; ++c) if ((io.mask >> c) & 1u) top_comp = c;
            bld.emit_ld_var(reg, vslot, top_comp, flat, uint8_t(dep++ % 6u));
        }
    } else if (out.is_compute) {
        // Map compute system value inputs from Bifrost v7 preload registers
        for (size_t i = 0; i < ir.inputs.size(); ++i) {
            const auto& io = ir.inputs[i];
            const uint8_t reg = alloc_vec4();
            if (reg == 0xFFu) return false;
            input_reg[i] = reg;
            input_has_reg[i] = true;
            if (io.sem == S::Sem::kGlobalId) {
                out.preload_global_id = true;
                bld.emit_mov_reg(reg, kRegGlobalIdX);
                bld.emit_mov_reg(uint8_t(reg + 1u), kRegGlobalIdY);
                bld.emit_mov_reg(uint8_t(reg + 2u), kRegGlobalIdZ);
                bld.emit_mov_imm32(uint8_t(reg + 3u), 0u);
            } else if (io.sem == S::Sem::kGroupId) {
                out.preload_wg_id = true;
                bld.emit_mov_reg(reg, kRegWorkgroupIdX);
                bld.emit_mov_reg(uint8_t(reg + 1u), kRegWorkgroupIdY);
                bld.emit_mov_reg(uint8_t(reg + 2u), kRegWorkgroupIdZ);
                bld.emit_mov_imm32(uint8_t(reg + 3u), 0u);
            } else if (io.sem == S::Sem::kLocalId) {
                out.preload_local_id = true;
                bld.emit_mov_reg(reg, kRegLocalId);
                bld.emit_mov_imm32(uint8_t(reg + 1u), 0u);
                bld.emit_mov_imm32(uint8_t(reg + 2u), 0u);
                bld.emit_mov_imm32(uint8_t(reg + 3u), 0u);
            } else {
                return false;
            }
        }
    } else {
        out.preload_pos_ptr = true;
        out.preload_vertex_id = true;
        out.preload_instance_id = true;
        uint8_t dep = 0u;
        for (size_t i = 0; i < ir.inputs.size(); ++i) {
            if (out.attr_count >= 8u) return false;
            const uint8_t reg = alloc_vec4();
            if (reg == 0xFFu) return false;
            input_reg[i] = reg;
            input_has_reg[i] = true;
            const uint8_t aslot = out.attr_count++;
            bld.emit_ld_attr(reg, aslot, 3u, uint8_t(dep++ % 6u));
        }
    }

    auto find_or_add_uniform = [&](uint16_t buf, uint32_t word_off) -> uint8_t {
        for (uint8_t i = 0; i < out.uniform_count; ++i) {
            if (out.uniforms[i].buf == buf && out.uniforms[i].word_off == word_off) {
                return out.uniforms[i].push_word;
            }
        }
        if (out.uniform_count >= 64u || out.push_uniform_words >= 128u) return 0xFFu;
        const uint8_t pw = out.push_uniform_words++;
        out.uniforms[out.uniform_count++] = {buf, word_off, pw};
        return pw;
    };

    auto alloc_push_pair = [&]() -> uint8_t {
        if (out.push_uniform_words & 1u) ++out.push_uniform_words;
        if (out.push_uniform_words + 2u > 128u) return 0xFFu;
        const uint8_t pw = out.push_uniform_words;
        out.push_uniform_words = uint8_t(out.push_uniform_words + 2u);
        return pw;
    };

    auto find_or_add_sbuf = [&](uint8_t unit) -> uint8_t {
        if (unit >= 8u) return 0xFFu;
        if (out.sbuf_push_word[unit] != 0xFFu) return out.sbuf_push_word[unit];
        const uint8_t pw = alloc_push_pair();
        if (pw == 0xFFu) return 0xFFu;
        out.sbuf_push_word[unit] = pw;
        out.sbuf_mask |= (1u << unit);
        return pw;
    };

    auto find_or_add_tex = [&](uint8_t unit) -> uint8_t {
        for (uint8_t i = 0; i < out.texture_count; ++i) {
            if (out.tex_units[i] == unit) return i;
        }
        if (out.texture_count >= 8u) return 0xFFu;
        const uint8_t slot = out.texture_count++;
        out.sampler_count = out.texture_count;
        out.tex_units[slot] = unit;
        return slot;
    };

    auto get_temp_base = [&](uint32_t idx) -> uint8_t {
        if (idx >= 32u) return 0xFFu;
        if (!temp_has_reg[idx]) {
            const uint8_t r = alloc_vec4();
            if (r == 0xFFu) return 0xFFu;
            temp_reg[idx] = r;
            temp_has_reg[idx] = true;
        }
        return temp_reg[idx];
    };

    auto get_dst_base = [&](const S::Dst& d) -> uint8_t {
        if (d.file == S::File::kOutput) {
            if (int(d.index) == primary_out) return 0u;
            if (!out.is_fragment && !out.is_compute && d.index < S::kMaxIo && vs_out_has_reg[d.index])
                return vs_out_reg[d.index];
            return 0xFEu;
        }
        if (d.file == S::File::kTemp) return get_temp_base(d.index);
        return 0xFFu;
    };

    // Materialize a single scalar component of a Src into a register (either directly or via scratch).
    auto load_src_comp = [&](const S::Src& s, uint8_t comp, uint8_t scratch) -> uint8_t {
        const uint8_t ch = S::swz_comp(s.swizzle, comp);
        switch (s.file) {
        case S::File::kInput:
            if (s.index < ir.inputs.size() && input_has_reg[s.index]) {
                return uint8_t(input_reg[s.index] + ch);
            }
            return 0xFFu;
        case S::File::kTemp: {
            const uint8_t b = get_temp_base(s.index);
            return b == 0xFFu ? 0xFFu : uint8_t(b + ch);
        }
        case S::File::kOutput:
            if (int(s.index) == primary_out) return ch;
            return 0xFFu;
        case S::File::kImm: {
            const uint32_t wi = s.index * 4u + ch;
            if (wi >= ir.imm.size()) return 0xFFu;
            bld.emit_mov_imm32(scratch, ir.imm[wi]);
            return scratch;
        }
        case S::File::kConst: {
            const uint8_t pw = find_or_add_uniform(s.buf, s.index * 4u + ch);
            if (pw == 0xFFu) return 0xFFu;
            bld.emit_mov_uniform(scratch, pw);
            return scratch;
        }
        default:
            return 0xFFu;
        }
    };

    uint8_t tex_dep = 3u;
    for (const auto& inst : ir.code) {
        if (inst.op == S::Op::kNop || inst.op == S::Op::kRet) continue;

        if (inst.op == S::Op::kBarrier || inst.op == S::Op::kMemBar) {
            out.uses_barrier = true;
            bld.emit_barrier();
            continue;
        }

        if (inst.op == S::Op::kStG) {
            if (!out.is_compute) return false;
            const uint8_t base_pw = find_or_add_sbuf(inst.unit);
            if (base_pw == 0xFFu) return false;
            const uint8_t off_r = load_src_comp(inst.src[0], 0u, kScratch2);
            if (off_r == 0xFFu) return false;
            bld.emit_mov_uniform(kScratch0, base_pw);
            bld.emit_mov_uniform(kScratch1, uint8_t(base_pw + 1u));
            bld.emit_iadd(kScratch0, kScratch0, off_r);
            const bool vec4 = (inst.dst.mask == S::kMaskAll || inst.dst.mask == 0u || __builtin_popcount(inst.dst.mask) > 1);
            // Stage value into contiguous temp regs if not already a plain temp
            uint8_t src_base = 0xFFu;
            if (inst.src[1].file == S::File::kTemp && inst.src[1].swizzle == S::kSwzId && !inst.src[1].neg && !inst.src[1].abs) {
                src_base = get_temp_base(inst.src[1].index);
            } else {
                const uint8_t st_r = alloc_vec4();
                if (st_r == 0xFFu) return false;
                for (uint8_t c = 0u; c < (vec4 ? 4u : 1u); ++c) {
                    const uint8_t v = load_src_comp(inst.src[1], c, kScratch3);
                    if (v == 0xFFu) return false;
                    bld.emit_mov_reg(uint8_t(st_r + c), v);
                }
                src_base = st_r;
            }
            if (src_base == 0xFFu) return false;
            bld.emit_store_buffer(src_base, kScratch0, kScratch1, vec4, uint8_t(tex_dep++ % 6u), 0u);
            continue;
        }

        if (inst.op == S::Op::kKill) {
            out.uses_discard = true;
            if (inst.src[0].file == S::File::kNone) {
                bld.emit_mov_imm32(kScratch0, f32_bits(1.0f));
                bld.emit_discard(kScratch0);
            } else {
                const uint8_t c0 = load_src_comp(inst.src[0], 0u, kScratch0);
                if (c0 == 0xFFu) return false;
                bld.emit_discard(c0);
            }
            continue;
        }

        const uint8_t dbase = get_dst_base(inst.dst);
        if (dbase == 0xFFu) return false;
        if (dbase == 0xFEu) continue;
        const Clamp clamp = inst.dst.sat ? Clamp::kClamp0To1 : Clamp::kNone;

        if (inst.op == S::Op::kLdG) {
            if (!out.is_compute) return false;
            const uint8_t base_pw = find_or_add_sbuf(inst.unit);
            if (base_pw == 0xFFu) return false;
            const uint8_t off_r = load_src_comp(inst.src[0], 0u, kScratch2);
            if (off_r == 0xFFu) return false;
            bld.emit_mov_uniform(kScratch0, base_pw);
            bld.emit_mov_uniform(kScratch1, uint8_t(base_pw + 1u));
            bld.emit_iadd(kScratch0, kScratch0, off_r);
            const bool vec4 = (__builtin_popcount(inst.dst.mask) > 1);
            bld.emit_load_buffer(dbase, kScratch0, kScratch1, vec4, uint8_t(tex_dep++ % 6u), 0u);
            continue;
        }

        if (inst.op == S::Op::kTex || inst.op == S::Op::kTxb || inst.op == S::Op::kTxl) {
            if (inst.target != S::TexTarget::k2D || S::has_tex_offset(inst)) return false;
            const uint8_t tslot = find_or_add_tex(inst.unit);
            if (tslot == 0xFFu) return false;
            const uint8_t u = load_src_comp(inst.src[0], 0u, kScratch0);
            const uint8_t v = load_src_comp(inst.src[0], 1u, kScratch1);
            if (u == 0xFFu || v == 0xFFu) return false;
            // Sample into dbase (if full mask & no sat) or kScratch0..3 then masked move
            if (inst.dst.mask == S::kMaskAll && !inst.dst.sat) {
                bld.emit_texs_2d(dbase, u, v, tslot, tslot, uint8_t(tex_dep++ % 6u));
            } else {
                bld.emit_texs_2d(kScratch0, u, v, tslot, tslot, uint8_t(tex_dep++ % 6u));
                for (uint8_t c = 0u; c < 4u; ++c) {
                    if (!((inst.dst.mask >> c) & 1u)) continue;
                    if (inst.dst.sat) {
                        bld.emit_mov_imm32(kScratch3, f32_bits(0.0f));
                        bld.emit_fadd(uint8_t(dbase + c), uint8_t(kScratch0 + c), kScratch3, false, false, false, false, clamp);
                    } else {
                        bld.emit_mov_reg(uint8_t(dbase + c), uint8_t(kScratch0 + c));
                    }
                }
            }
            continue;
        }

        if (inst.op == S::Op::kDp2 || inst.op == S::Op::kDp3 || inst.op == S::Op::kDp4) {
            const uint8_t n = (inst.op == S::Op::kDp2) ? 2u : (inst.op == S::Op::kDp3) ? 3u : 4u;
            for (uint8_t k = 0u; k < n; ++k) {
                const uint8_t a = load_src_comp(inst.src[0], k, kScratch0);
                const uint8_t b = load_src_comp(inst.src[1], k, kScratch1);
                if (a == 0xFFu || b == 0xFFu) return false;
                if (k == 0u) {
                    bld.emit_fmul(kScratch2, a, b, inst.src[0].neg, inst.src[1].neg,
                                  inst.src[0].abs, inst.src[1].abs);
                } else {
                    const Clamp cl = (k + 1u == n) ? clamp : Clamp::kNone;
                    bld.emit_fma(kScratch2, a, b, kScratch2, inst.src[0].neg, inst.src[1].neg, false,
                                 inst.src[0].abs, inst.src[1].abs, false, cl);
                }
            }
            for (uint8_t c = 0u; c < 4u; ++c) {
                if ((inst.dst.mask >> c) & 1u) bld.emit_mov_reg(uint8_t(dbase + c), kScratch2);
            }
            continue;
        }

        // Component-wise ALU ops
        for (uint8_t c = 0u; c < 4u; ++c) {
            if (!((inst.dst.mask >> c) & 1u)) continue;
            const uint8_t dr = uint8_t(dbase + c);
            switch (inst.op) {
            case S::Op::kMov: {
                const uint8_t a = load_src_comp(inst.src[0], c, kScratch0);
                if (a == 0xFFu) return false;
                if (inst.src[0].neg || inst.src[0].abs || inst.dst.sat) {
                    bld.emit_mov_imm32(kScratch1, f32_bits(0.0f));
                    bld.emit_fadd(dr, a, kScratch1, inst.src[0].neg, false, inst.src[0].abs, false, clamp);
                } else {
                    bld.emit_mov_reg(dr, a);
                }
                break;
            }
            case S::Op::kAdd: {
                const uint8_t a = load_src_comp(inst.src[0], c, kScratch0);
                const uint8_t b = load_src_comp(inst.src[1], c, kScratch1);
                if (a == 0xFFu || b == 0xFFu) return false;
                bld.emit_fadd(dr, a, b, inst.src[0].neg, inst.src[1].neg,
                              inst.src[0].abs, inst.src[1].abs, clamp);
                break;
            }
            case S::Op::kMul: {
                const uint8_t a = load_src_comp(inst.src[0], c, kScratch0);
                const uint8_t b = load_src_comp(inst.src[1], c, kScratch1);
                if (a == 0xFFu || b == 0xFFu) return false;
                bld.emit_fmul(dr, a, b, inst.src[0].neg, inst.src[1].neg,
                              inst.src[0].abs, inst.src[1].abs, clamp);
                break;
            }
            case S::Op::kMad: {
                const uint8_t a = load_src_comp(inst.src[0], c, kScratch0);
                const uint8_t b = load_src_comp(inst.src[1], c, kScratch1);
                const uint8_t s2 = load_src_comp(inst.src[2], c, kScratch2);
                if (a == 0xFFu || b == 0xFFu || s2 == 0xFFu) return false;
                bld.emit_fma(dr, a, b, s2, inst.src[0].neg, inst.src[1].neg, inst.src[2].neg,
                             inst.src[0].abs, inst.src[1].abs, inst.src[2].abs, clamp);
                break;
            }
            case S::Op::kMin: {
                const uint8_t a = load_src_comp(inst.src[0], c, kScratch0);
                const uint8_t b = load_src_comp(inst.src[1], c, kScratch1);
                if (a == 0xFFu || b == 0xFFu) return false;
                bld.emit_fmin(dr, a, b, inst.src[0].neg, inst.src[1].neg,
                              inst.src[0].abs, inst.src[1].abs, clamp);
                break;
            }
            case S::Op::kMax: {
                const uint8_t a = load_src_comp(inst.src[0], c, kScratch0);
                const uint8_t b = load_src_comp(inst.src[1], c, kScratch1);
                if (a == 0xFFu || b == 0xFFu) return false;
                bld.emit_fmax(dr, a, b, inst.src[0].neg, inst.src[1].neg,
                              inst.src[0].abs, inst.src[1].abs, clamp);
                break;
            }
            case S::Op::kRcp: {
                const uint8_t a = load_src_comp(inst.src[0], c, kScratch0);
                if (a == 0xFFu) return false;
                bld.emit_frcp(dr, a, inst.src[0].neg, inst.src[0].abs);
                break;
            }
            case S::Op::kRsq: {
                const uint8_t a = load_src_comp(inst.src[0], c, kScratch0);
                if (a == 0xFFu) return false;
                bld.emit_frsq(dr, a, inst.src[0].neg, inst.src[0].abs);
                break;
            }
            case S::Op::kDiv: {
                const uint8_t a = load_src_comp(inst.src[0], c, kScratch0);
                const uint8_t b = load_src_comp(inst.src[1], c, kScratch1);
                if (a == 0xFFu || b == 0xFFu) return false;
                bld.emit_frcp(kScratch2, b, inst.src[1].neg, inst.src[1].abs);
                bld.emit_fmul(dr, a, kScratch2, inst.src[0].neg, false, inst.src[0].abs, false, clamp);
                break;
            }
            case S::Op::kFloor:
            case S::Op::kCeil:
            case S::Op::kTrunc:
            case S::Op::kRound: {
                const uint8_t a = load_src_comp(inst.src[0], c, kScratch0);
                if (a == 0xFFu) return false;
                const RoundMode rm = (inst.op == S::Op::kFloor) ? RoundMode::kRtn
                                   : (inst.op == S::Op::kCeil)  ? RoundMode::kRtp
                                   : (inst.op == S::Op::kTrunc) ? RoundMode::kRtz
                                                                : RoundMode::kNone;
                bld.emit_fround(dr, a, rm, inst.src[0].neg, inst.src[0].abs);
                break;
            }
            case S::Op::kFract: {
                const uint8_t a = load_src_comp(inst.src[0], c, kScratch0);
                if (a == 0xFFu) return false;
                bld.emit_fround(kScratch1, a, RoundMode::kRtn, inst.src[0].neg, inst.src[0].abs);
                bld.emit_fadd(dr, a, kScratch1, inst.src[0].neg, true, inst.src[0].abs, false, clamp);
                break;
            }
            case S::Op::kSlt: case S::Op::kSle: case S::Op::kSeq:
            case S::Op::kSne: case S::Op::kSge: case S::Op::kSgt: {
                const uint8_t a = load_src_comp(inst.src[0], c, kScratch0);
                const uint8_t b = load_src_comp(inst.src[1], c, kScratch1);
                if (a == 0xFFu || b == 0xFFu) return false;
                const Cmpf cf = (inst.op == S::Op::kSlt) ? Cmpf::kLt
                              : (inst.op == S::Op::kSle) ? Cmpf::kLe
                              : (inst.op == S::Op::kSeq) ? Cmpf::kEq
                              : (inst.op == S::Op::kSne) ? Cmpf::kNe
                              : (inst.op == S::Op::kSge) ? Cmpf::kGe
                                                         : Cmpf::kGt;
                bld.emit_fcmp(dr, a, b, cf, inst.src[0].neg, inst.src[1].neg,
                              inst.src[0].abs, inst.src[1].abs);
                break;
            }
            case S::Op::kSel: {
                const uint8_t cond = load_src_comp(inst.src[0], c, kScratch0);
                const uint8_t tval = load_src_comp(inst.src[1], c, kScratch1);
                const uint8_t fval = load_src_comp(inst.src[2], c, kScratch2);
                if (cond == 0xFFu || tval == 0xFFu || fval == 0xFFu) return false;
                bld.emit_sel(dr, cond, tval, fval);
                break;
            }
            case S::Op::kIAdd: {
                const uint8_t a = load_src_comp(inst.src[0], c, kScratch0);
                const uint8_t b = load_src_comp(inst.src[1], c, kScratch1);
                if (a == 0xFFu || b == 0xFFu) return false;
                bld.emit_iadd(dr, a, b);
                break;
            }
            case S::Op::kISub: {
                const uint8_t a = load_src_comp(inst.src[0], c, kScratch0);
                const uint8_t b = load_src_comp(inst.src[1], c, kScratch1);
                if (a == 0xFFu || b == 0xFFu) return false;
                bld.emit_isub(dr, a, b);
                break;
            }
            case S::Op::kIMul: {
                const uint8_t a = load_src_comp(inst.src[0], c, kScratch0);
                const uint8_t b = load_src_comp(inst.src[1], c, kScratch1);
                if (a == 0xFFu || b == 0xFFu) return false;
                bld.emit_imul(dr, a, b);
                break;
            }
            case S::Op::kShl: {
                const uint8_t a = load_src_comp(inst.src[0], c, kScratch0);
                const uint8_t b = load_src_comp(inst.src[1], c, kScratch1);
                if (a == 0xFFu || b == 0xFFu) return false;
                bld.emit_shl(dr, a, b);
                break;
            }
            case S::Op::kU2F: {
                const uint8_t a = load_src_comp(inst.src[0], c, kScratch0);
                if (a == 0xFFu) return false;
                bld.emit_u2f(dr, a);
                break;
            }
            case S::Op::kI2F: {
                const uint8_t a = load_src_comp(inst.src[0], c, kScratch0);
                if (a == 0xFFu) return false;
                bld.emit_i2f(dr, a);
                break;
            }
            default:
                return false;
            }
        }
    }

    if (out.is_fragment) {
        bld.emit_fragment_epilogue(0u, 0u);
    } else if (!out.is_compute) {
        bld.emit_st_pos(0u, 0u);
        if (out.vs_varying_count > 0u) {
            out.vs_var_base_push_word = alloc_push_pair();
            if (out.vs_var_base_push_word == 0xFFu) return false;
            for (uint8_t v = 0u; v < out.vs_varying_count; ++v) {
                const uint8_t reg = vs_out_reg[vs_var_out_indices[v]];
                bld.emit_st_varying_vec4(reg, out.vs_var_base_push_word, v, out.vs_varying_count, uint8_t((1u + v) % 6u));
            }
        }
    }
    return bld.finalize(out);
}

} // namespace fb::bifrost::isa
