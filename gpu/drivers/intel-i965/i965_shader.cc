// intel-i965: i965_shader
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "i965_internal.h"

namespace fb::i965 {


// Helper to build a Gen4 EU instruction with GRF/MRF operands (optional src1 negate & saturate)
EuInst eu_op2(uint32_t op, uint32_t exec_sz,
              uint32_t dst_file, uint32_t dst_reg, uint32_t dst_type,
              uint32_t s0_file, uint32_t s0_reg, uint32_t s0_type,
              uint32_t s1_file, uint32_t s1_reg, uint32_t s1_type,
              uint32_t mask_ctl, bool neg_s1, bool sat) {
    EuInst ins{};
    ins.dw0 = (op & 0x7Fu) | exec_sz | (mask_ctl << 31) | (sat ? (1u << 31) : 0u);
    ins.dw1 = (dst_file & 3u) | ((dst_type & 7u) << 2) |
              ((s0_file & 3u) << 5) | ((s0_type & 7u) << 7) |
              ((s1_file & 3u) << 10) | ((s1_type & 7u) << 12) |
              ((dst_reg & 0x7Fu) << 16) | (1u << 29); // hstride=1
    ins.dw2 = ((s0_reg & 0x7Fu) << 0) | (4u << 16) | (3u << 20) | (1u << 23); // <8;8,1>
    ins.dw3 = ((s1_reg & 0x7Fu) << 0) | (4u << 16) | (3u << 20) | (1u << 23) |
              (neg_s1 ? (1u << 13) : 0u);
    return ins;
}

EuInst eu_mov_imm_f(uint32_t exec_sz, uint32_t dst_file, uint32_t dst_reg, float val) {
    EuInst ins{};
    ins.dw0 = kEuOpMov | exec_sz;
    ins.dw1 = (dst_file & 3u) | (kEuTypeF << 2) |
              (kEuFileImm << 5) | (kEuTypeF << 7) |
              ((dst_reg & 0x7Fu) << 16) | (1u << 29);
    ins.dw2 = 0u;
    ins.dw3 = f2u(val);
    return ins;
}

EuInst eu_send(uint32_t exec_sz, uint32_t dst_reg, uint32_t base_mrf,
               uint32_t target_sfid, uint32_t msg_len, uint32_t resp_len,
               uint32_t msg_desc, bool eot) {
    EuInst ins{};
    ins.dw0 = kEuOpSend | exec_sz | ((target_sfid & 0xFu) << 24);
    ins.dw1 = kEuFileGrf | (kEuTypeUd << 2) |
              (kEuFileGrf << 5) | (kEuTypeUd << 7) |
              (kEuFileImm << 10) | (kEuTypeUd << 12) |
              ((dst_reg & 0x7Fu) << 16) | (1u << 29);
    ins.dw2 = (base_mrf & 0xFu) << 24;
    ins.dw3 = (msg_desc & 0xFFFFu) |
              ((resp_len & 0xFu) << 16) |
              ((msg_len & 0xFu) << 20) |
              (eot ? (1u << 31) : 0u);
    return ins;
}

void write_kernel(I965Dev* d, uint32_t pool_off, const EuInst* prog, size_t count) {
    auto* dst = reinterpret_cast<volatile uint32_t*>(d->state_va + pool_off);
    for (size_t i = 0; i < count; ++i) {
        dst[i * 4u + 0u] = prog[i].dw0;
        dst[i * 4u + 1u] = prog[i].dw1;
        dst[i * 4u + 2u] = prog[i].dw2;
        dst[i * 4u + 3u] = prog[i].dw3;
    }
}

// Build a screen-space barycentric plane-equation SF EU kernel for `num_attrs` GRF attributes.
// Gen4 SF payload: r0 = header, r1 = edge deltas (inv_det, dx10, dy10, dx20, dy20),
// r3.. = v0 attrs, r3+N.. = v1 attrs, r3+2N.. = v2 attrs.
void emit_sf_barycentric_kernel(I965Dev* d, uint32_t pool_off, uint32_t num_attrs) {
    EuProg p{};
    p.emit(eu_op2(kEuOpMov, kEuExec8, kEuFileMrf, 0, kEuTypeUd, kEuFileGrf, 0, kEuTypeUd, 0, 0, 0, 1u));
    const uint32_t v0_base = 3u;
    const uint32_t v1_base = 3u + num_attrs;
    const uint32_t v2_base = 3u + 2u * num_attrs;
    for (uint32_t a = 0; a < num_attrs; ++a) {
        const uint32_t r_d10 = 16u;
        const uint32_t r_d20 = 17u;
        const uint32_t r_t0  = 18u;
        const uint32_t r_t1  = 19u;
        // d10 = v1 - v0; d20 = v2 - v0
        p.emit(eu_op2(kEuOpAdd, kEuExec4, kEuFileGrf, r_d10, kEuTypeF,
                      kEuFileGrf, v1_base + a, kEuTypeF, kEuFileGrf, v0_base + a, kEuTypeF, 0u, true));
        p.emit(eu_op2(kEuOpAdd, kEuExec4, kEuFileGrf, r_d20, kEuTypeF,
                      kEuFileGrf, v2_base + a, kEuTypeF, kEuFileGrf, v0_base + a, kEuTypeF, 0u, true));
        // dAttr/dx = (d10 * dy20 - d20 * dy10) * inv_det -> m[1 + 3*a]
        p.emit(eu_op2(kEuOpMul, kEuExec4, kEuFileGrf, r_t0, kEuTypeF, kEuFileGrf, r_d10, kEuTypeF, kEuFileGrf, 1u, kEuTypeF));
        p.emit(eu_op2(kEuOpMul, kEuExec4, kEuFileGrf, r_t1, kEuTypeF, kEuFileGrf, r_d20, kEuTypeF, kEuFileGrf, 1u, kEuTypeF));
        p.emit(eu_op2(kEuOpAdd, kEuExec4, kEuFileGrf, r_t0, kEuTypeF, kEuFileGrf, r_t0,  kEuTypeF, kEuFileGrf, r_t1, kEuTypeF, 0u, true));
        p.emit(eu_op2(kEuOpMul, kEuExec4, kEuFileMrf, 1u + a * 2u, kEuTypeF, kEuFileGrf, r_t0, kEuTypeF, kEuFileGrf, 1u, kEuTypeF));
        // Attr0 = v0 -> m[2 + 2*a]
        p.emit(eu_op2(kEuOpMov, kEuExec4, kEuFileMrf, 2u + a * 2u, kEuTypeF, kEuFileGrf, v0_base + a, kEuTypeF, 0, 0, 0));
    }
    const uint32_t msg_len = 1u + num_attrs * 2u;
    p.emit(eu_send(kEuExec8, 0, 0, kSfidUrb, msg_len > 15u ? 15u : msg_len, 0u, (1u << 11) | (1u << 12), true));
    write_kernel(d, pool_off, p.insns, p.count);
}

void i965_upload_eu_kernels(I965Dev* d) {
    if (d->kernels_uploaded || d->state_va == 0) return;
    // Pre-build barycentric plane-equation SF kernels for 1 (color+spec), 2 (+uv0), and 3 (+uv1) attributes.
    emit_sf_barycentric_kernel(d, kStKernelSf0, 1u);
    emit_sf_barycentric_kernel(d, kStKernelSf1, 2u);
    emit_sf_barycentric_kernel(d, kStKernelSf2, 3u);
    d->kernels_uploaded = true;
}

// Dynamically compile a Gen4 (line+mac) or Gen4.5 (pln) SIMD8 WM fragment kernel into kStKernelWmDyn.
void i965_compile_wm_kernel(I965Dev* d, uint32_t tex_count, uint32_t tex1_flags) {
    const uint32_t st = d->state_flags;
    const bool t0_add    = (st & abi::k3dStateTexAdd) != 0u;
    const bool t0_mod2x  = !t0_add && ((st & abi::k3dStateTexMod2x) != 0u);
    const bool t1_decal  = (tex_count >= 2u) && ((tex1_flags & abi::kDualTex1Decal) != 0u);
    const bool t1_add    = (tex_count >= 2u) && !t1_decal && ((tex1_flags & abi::kDualTex1Add) != 0u);
    const bool t1_mod2x  = (tex_count >= 2u) && !t1_decal && !t1_add && ((tex1_flags & abi::kDualTex1Mod2x) != 0u);
    const bool color_sum = (st & abi::k3dStateColorSum) != 0u;
    const bool fog       = d->fog_enabled;

    const uint32_t key = (tex_count & 3u) |
                         (t0_add ? (1u << 2) : 0u) |
                         (t0_mod2x ? (1u << 3) : 0u) |
                         (t1_decal ? (1u << 4) : 0u) |
                         (t1_add ? (1u << 5) : 0u) |
                         (t1_mod2x ? (1u << 6) : 0u) |
                         (color_sum ? (1u << 7) : 0u) |
                         (fog ? (1u << 8) : 0u);
    if (d->last_wm_key == key) return;

    // Gen4/Gen4.5 Data Port Render Target Write SIMD8 & Sampler SIMD8 descriptors
    const uint32_t kDpRtWriteSimd8 = (0u << 0) | (0x08u << 8) | (0x0Cu << 12);
    const uint32_t kSamplerSimd8T0 = (1u << 0) | (0u << 8) | (0u << 12);
    const uint32_t kSamplerSimd8T1 = (2u << 0) | (1u << 8) | (0u << 12);

    EuProg p{};
    // Copy r0 header to m0
    p.emit(eu_op2(kEuOpMov, kEuExec8, kEuFileMrf, 0, kEuTypeUd, kEuFileGrf, 0, kEuTypeUd, 0, 0, 0, 1u));

    // Interpolate primary RGBA -> r8..r11 (SF coeffs at r3..r6, xy deltas at r1, CURBE constants at r2)
    for (uint32_t c = 0; c < 4u; ++c) {
        p.emit_interp(d->gen, kEuFileGrf, 8u + c, 3u + c, 1u);
    }

    // Working color starts in r8..r11
    if (tex_count >= 1u) {
        // Sample TMU0 -> r12..r15
        p.emit_interp(d->gen, kEuFileMrf, 1, 7u, 1u); // U0
        p.emit_interp(d->gen, kEuFileMrf, 2, 8u, 1u); // V0
        p.emit(eu_send(kEuExec8, 12, 0, kSfidSampler, 3u, 4u, kSamplerSimd8T0, false));
        if (t0_add) {
            for (uint32_t c = 0; c < 3u; ++c)
                p.emit(eu_op2(kEuOpAdd, kEuExec8, kEuFileGrf, 8u + c, kEuTypeF, kEuFileGrf, 8u + c, kEuTypeF, kEuFileGrf, 12u + c, kEuTypeF, 0u, false, true));
            p.emit(eu_op2(kEuOpMul, kEuExec8, kEuFileGrf, 11u, kEuTypeF, kEuFileGrf, 11u, kEuTypeF, kEuFileGrf, 15u, kEuTypeF));
        } else if (t0_mod2x) {
            for (uint32_t c = 0; c < 4u; ++c)
                p.emit(eu_op2(kEuOpMul, kEuExec8, kEuFileGrf, 8u + c, kEuTypeF, kEuFileGrf, 8u + c, kEuTypeF, kEuFileGrf, 12u + c, kEuTypeF));
            for (uint32_t c = 0; c < 3u; ++c)
                p.emit(eu_op2(kEuOpAdd, kEuExec8, kEuFileGrf, 8u + c, kEuTypeF, kEuFileGrf, 8u + c, kEuTypeF, kEuFileGrf, 8u + c, kEuTypeF, 0u, false, true));
        } else {
            for (uint32_t c = 0; c < 4u; ++c)
                p.emit(eu_op2(kEuOpMul, kEuExec8, kEuFileGrf, 8u + c, kEuTypeF, kEuFileGrf, 8u + c, kEuTypeF, kEuFileGrf, 12u + c, kEuTypeF));
        }
    }

    if (tex_count >= 2u) {
        // Sample TMU1 -> r16..r19
        p.emit_interp(d->gen, kEuFileMrf, 1, 9u,  1u); // U1
        p.emit_interp(d->gen, kEuFileMrf, 2, 10u, 1u); // V1
        p.emit(eu_send(kEuExec8, 16, 0, kSfidSampler, 3u, 4u, kSamplerSimd8T1, false));
        if (t1_decal) {
            // GL_DECAL: rgb = r8 + r19 * (r16 - r8)
            for (uint32_t c = 0; c < 3u; ++c) {
                p.emit(eu_op2(kEuOpAdd, kEuExec8, kEuFileGrf, 20u + c, kEuTypeF, kEuFileGrf, 16u + c, kEuTypeF, kEuFileGrf, 8u + c, kEuTypeF, 0u, true));
                p.emit(eu_op2(kEuOpMul, kEuExec8, kEuFileGrf, 20u + c, kEuTypeF, kEuFileGrf, 20u + c, kEuTypeF, kEuFileGrf, 19u, kEuTypeF));
                p.emit(eu_op2(kEuOpAdd, kEuExec8, kEuFileGrf, 8u + c,  kEuTypeF, kEuFileGrf, 8u + c,  kEuTypeF, kEuFileGrf, 20u + c, kEuTypeF, 0u, false, true));
            }
        } else if (t1_add) {
            for (uint32_t c = 0; c < 3u; ++c)
                p.emit(eu_op2(kEuOpAdd, kEuExec8, kEuFileGrf, 8u + c, kEuTypeF, kEuFileGrf, 8u + c, kEuTypeF, kEuFileGrf, 16u + c, kEuTypeF, 0u, false, true));
            p.emit(eu_op2(kEuOpMul, kEuExec8, kEuFileGrf, 11u, kEuTypeF, kEuFileGrf, 11u, kEuTypeF, kEuFileGrf, 19u, kEuTypeF));
        } else if (t1_mod2x) {
            p.emit(eu_mov_imm_f(kEuExec8, kEuFileGrf, 20u, 2.0f));
            for (uint32_t c = 0; c < 4u; ++c)
                p.emit(eu_op2(kEuOpMul, kEuExec8, kEuFileGrf, 8u + c, kEuTypeF, kEuFileGrf, 8u + c, kEuTypeF, kEuFileGrf, 16u + c, kEuTypeF));
            for (uint32_t c = 0; c < 3u; ++c)
                p.emit(eu_op2(kEuOpMul, kEuExec8, kEuFileGrf, 8u + c, kEuTypeF, kEuFileGrf, 8u + c, kEuTypeF, kEuFileGrf, 20u, kEuTypeF, 0u, false, true));
        } else {
            for (uint32_t c = 0; c < 4u; ++c)
                p.emit(eu_op2(kEuOpMul, kEuExec8, kEuFileGrf, 8u + c, kEuTypeF, kEuFileGrf, 8u + c, kEuTypeF, kEuFileGrf, 16u + c, kEuTypeF));
        }
    }

    if (color_sum) {
        // GL 1.4 secondary specular color RGB addition from SF attr r11..r13
        for (uint32_t c = 0; c < 3u; ++c) {
            p.emit_interp(d->gen, kEuFileGrf, 20u + c, 11u + c, 1u);
            p.emit(eu_op2(kEuOpAdd, kEuExec8, kEuFileGrf, 8u + c, kEuTypeF, kEuFileGrf, 8u + c, kEuTypeF, kEuFileGrf, 20u + c, kEuTypeF, 0u, false, true));
        }
    }

    if (fog) {
        // Linear fog blend using CURBE fog RGB (r2) and interpolated fog factor (r14 -> r23)
        p.emit_interp(d->gen, kEuFileGrf, 23u, 14u, 1u);
        for (uint32_t c = 0; c < 3u; ++c) {
            p.emit(eu_op2(kEuOpAdd, kEuExec8, kEuFileGrf, 20u + c, kEuTypeF, kEuFileGrf, 8u + c, kEuTypeF, kEuFileGrf, 2u, kEuTypeF, 0u, true));
            p.emit(eu_op2(kEuOpMul, kEuExec8, kEuFileGrf, 20u + c, kEuTypeF, kEuFileGrf, 20u + c, kEuTypeF, kEuFileGrf, 23u, kEuTypeF));
            p.emit(eu_op2(kEuOpAdd, kEuExec8, kEuFileGrf, 8u + c,  kEuTypeF, kEuFileGrf, 2u, kEuTypeF, kEuFileGrf, 20u + c, kEuTypeF, 0u, false, true));
        }
    }

    // Move final RGBA r8..r11 into m2..m5 and emit Render Target Write + EOT
    for (uint32_t c = 0; c < 4u; ++c) {
        p.emit(eu_op2(kEuOpMov, kEuExec8, kEuFileMrf, 2u + c, kEuTypeF, kEuFileGrf, 8u + c, kEuTypeF, 0, 0, 0));
    }
    p.emit(eu_send(kEuExec8, 0, 0, kSfidDataPort, 6u, 0u, kDpRtWriteSimd8, true));

    write_kernel(d, kStKernelWmDyn, p.insns, p.count);
    d->last_wm_key = key;
}

// --- Primary Ring Buffer (PRB0) Management ---
bool i965_ring_init(I965Dev* d) {
    if (d->dma_va == 0 || d->dma_pa == 0 || d->ring_va == 0) return false;

    w32(d, kRegPrb0Ctl, 0u);
    w32(d, kRegMiMode, kMiModeMaskStopRing | kMiModeStopRing);
    for (uint32_t i = 0; i < 100000u; ++i) {
        if ((r32(d, kRegMiMode) & kMiModeIdle) != 0u) break;
    }

    auto* ring_mem = reinterpret_cast<volatile uint32_t*>(d->ring_va);
    for (uint32_t i = 0; i < kRingDwords; ++i) ring_mem[i] = kMiNoop;
    auto* hws = reinterpret_cast<volatile uint32_t*>(d->dma_va + kHwsOffset);
    for (uint32_t i = 0; i < 1024u; ++i) hws[i] = 0u;

    w32(d, kRegHwsPga, d->dma_pa + kHwsOffset);
    w32(d, kRegHwstam, ~kIrqUserInterrupt);
    w32(d, kRegIir, 0xFFFFFFFFu);
    w32(d, kRegImr, ~kIrqUserInterrupt);
    w32(d, kRegIer, kIrqUserInterrupt);

    w32(d, kRegPrb0Head, 0u);
    w32(d, kRegPrb0Tail, 0u);
    w32(d, kRegPrb0Start, d->ring_gtt_off);
    w32(d, kRegPrb0Ctl, (kRingBytes - 4096u) | kPrb0CtlValid);
    w32(d, kRegMiMode, kMiModeMaskStopRing); // Resume ring
    mmio_flush(d);

    d->ring_tail = 0u;
    d->fence_seq = 0u;
    d->ring_ready = true;
    d->pipeline_inited = false;
    d->state_dirty = true;
    d->last_wm_key = 0xFFFFFFFFu;
    d->last_fog_rgb = 0xFFFFFFFFu;
    d->last_dst_off = 0xFFFFFFFFu;
    d->last_z_off = 0xFFFFFFFFu;
    d->last_engine = 0u;
    return true;
}

} // namespace fb::i965
