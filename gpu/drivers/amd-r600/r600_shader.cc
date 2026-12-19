// amd-r600: r600_shader
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "r600_internal.h"

namespace fb::r600 {


// Build Fetch Shader (FS) for Gouraud (0 tex), 1-Tex, or 2-Tex vertex layouts.
// Vertex layout in VB:
//   off  0: float x, y, z, rhw  -> R1 (POS)
//   off 16: u32 color (BGRA8)   -> R2 (COLOR)
//   off 20: u32 spec  (BGRA8)   -> R3 (SPEC/FOG)
//   off 24: float u0, v0        -> R4 (UV0)  [tex_count >= 1]
//   off 32: float u1, v1        -> R5 (UV1)  [tex_count >= 2]
void r600_build_fetch_shader(R600Dev* d, uint32_t pool_off, uint32_t tex_count) {
    R600ShaderProg p{};
    // R0.x holds vertex ID; fetch from VS buffer resource 0 (offset 160)
    p.emit_vtx_fetch(0u, 0u, 1u,  0u, kFmt32_32_32_32_Float, 0u, 1u, 2u, 3u); // POS -> R1
    p.emit_vtx_fetch(0u, 0u, 2u, 16u, kFmt8_8_8_8,           2u, 1u, 0u, 3u); // BGRA -> R2.rgba
    p.emit_vtx_fetch(0u, 0u, 3u, 20u, kFmt8_8_8_8,           2u, 1u, 0u, 3u); // SPEC -> R3.rgba
    if (tex_count >= 1u) {
        p.emit_vtx_fetch(0u, 0u, 4u, 24u, kFmt32_32_Float, 0u, 1u, 4u, 5u);   // UV0 -> R4
    }
    if (tex_count >= 2u) {
        p.emit_vtx_fetch(0u, 0u, 5u, 32u, kFmt32_32_Float, 0u, 1u, 4u, 5u);   // UV1 -> R5
    }
    p.emit_cf(cf_ret());
    p.upload(d, pool_off);
}

// Build Pass-Through Vertex Shader (VS): calls FS, exports POS + 4 params (COLOR, SPEC, UV0, UV1).
void r600_build_pass_vs(R600Dev* d, uint32_t pool_off) {
    R600ShaderProg p{};
    p.emit_cf(cf_call_fs());
    p.emit_cf(cf_export(kExportPos,   60u, 1u, true,  false)); // POS0 = R1
    p.emit_cf(cf_export(kExportParam,  0u, 2u, false, false)); // PARAM0 = R2 (COLOR)
    p.emit_cf(cf_export(kExportParam,  1u, 3u, false, false)); // PARAM1 = R3 (SPEC/FOG)
    p.emit_cf(cf_export(kExportParam,  2u, 4u, false, false)); // PARAM2 = R4 (UV0)
    p.emit_cf(cf_export(kExportParam,  3u, 5u, true,  true));  // PARAM3 = R5 (UV1) + EOP
    p.upload(d, pool_off);
}

// Build Solid-Fill Pixel Shader (reads C0 -> R0 -> Export Pixel 0).
void r600_build_solid_ps(R600Dev* d, uint32_t pool_off) {
    R600ShaderProg p{};
    const uint32_t s = p.begin_alu();
    for (uint32_t c = 0; c < 4u; ++c) {
        p.emit_alu(alu_op2(kAluOp2Mov, 0u, c, kAluSrcConstBase + 0u, c, false,
                           kAluSrcZero, 0u, false, true, false, c == 3u));
    }
    p.end_alu(s);
    p.emit_cf(cf_export(kExportPixel, 0u, 0u, true, true));
    p.upload(d, pool_off);
}

// Build 2D-Blit Pixel Shader (samples TEX0 at R2.xy -> R0 -> Export Pixel 0).
void r600_build_blit2d_ps(R600Dev* d, uint32_t pool_off) {
    R600ShaderProg p{};
    p.emit_tex_sample(0u, 0u, 2u, 0u);
    p.emit_cf(cf_export(kExportPixel, 0u, 0u, true, true));
    p.upload(d, pool_off);
}

void r600_init_base_shaders(R600Dev* d) {
    if (d->shaders_inited || d->shader_va == 0) return;
    r600_build_fetch_shader(d, kShFsGouraud, 0u);
    r600_build_fetch_shader(d, kShFsTex1,    1u);
    r600_build_fetch_shader(d, kShFsTex2,    2u);
    r600_build_pass_vs(d, kShVsPass);
    r600_build_solid_ps(d, kShPsSolid);
    r600_build_blit2d_ps(d, kShPsBlit2d);
    d->shaders_inited = true;
}

// Dynamically compile R600/R700 VLIW5 3D Pixel Shader for current pipeline state.
// Inputs: R0=COLOR, R1=SPEC/FOG, R2=UV0, R3=UV1; Constants: C0=FogRGB, C1=(2.0,2.0,2.0,1.0).
void r600_compile_dyn_ps(R600Dev* d, uint32_t tex_count, uint32_t tex1_flags) {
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
    if (d->last_ps_key == key) return;

    R600ShaderProg p{};

    if (tex_count >= 1u) {
        p.emit_tex_sample(0u, 0u, 2u, 4u); // TEX0 -> R4
        const uint32_t s = p.begin_alu();
        if (t0_add) {
            for (uint32_t c = 0; c < 3u; ++c)
                p.emit_alu(alu_op2(kAluOp2Add, 0u, c, 0u, c, false, 4u, c, false, true, true, false));
            p.emit_alu(alu_op2(kAluOp2Mul, 0u, 3u, 0u, 3u, false, 4u, 3u, false, true, false, true));
        } else if (t0_mod2x) {
            for (uint32_t c = 0; c < 4u; ++c)
                p.emit_alu(alu_op2(kAluOp2Mul, 0u, c, 0u, c, false, 4u, c, false, true, false, c == 3u));
            for (uint32_t c = 0; c < 3u; ++c)
                p.emit_alu(alu_op2(kAluOp2Add, 0u, c, 0u, c, false, 0u, c, false, true, true, c == 2u));
        } else {
            for (uint32_t c = 0; c < 4u; ++c)
                p.emit_alu(alu_op2(kAluOp2Mul, 0u, c, 0u, c, false, 4u, c, false, true, false, c == 3u));
        }
        p.end_alu(s);
    }

    if (tex_count >= 2u) {
        p.emit_tex_sample(1u, 1u, 3u, 5u); // TEX1 -> R5
        const uint32_t s = p.begin_alu();
        if (t1_decal) {
            // R6.rgb = R5.rgb - R0.rgb; R0.rgb = MULADD(R6.rgb, R5.a, R0.rgb)
            for (uint32_t c = 0; c < 3u; ++c)
                p.emit_alu(alu_op2(kAluOp2Add, 6u, c, 5u, c, false, 0u, c, true, true, false, c == 2u));
            for (uint32_t c = 0; c < 3u; ++c)
                p.emit_alu(alu_op3(kAluOp3MulAdd, 0u, c, 6u, c, false, 5u, 3u, false, 0u, c, false, true, c == 2u));
        } else if (t1_add) {
            for (uint32_t c = 0; c < 3u; ++c)
                p.emit_alu(alu_op2(kAluOp2Add, 0u, c, 0u, c, false, 5u, c, false, true, true, false));
            p.emit_alu(alu_op2(kAluOp2Mul, 0u, 3u, 0u, 3u, false, 5u, 3u, false, true, false, true));
        } else if (t1_mod2x) {
            for (uint32_t c = 0; c < 4u; ++c)
                p.emit_alu(alu_op2(kAluOp2Mul, 0u, c, 0u, c, false, 5u, c, false, true, false, c == 3u));
            for (uint32_t c = 0; c < 3u; ++c)
                p.emit_alu(alu_op2(kAluOp2Add, 0u, c, 0u, c, false, 0u, c, false, true, true, c == 2u));
        } else {
            for (uint32_t c = 0; c < 4u; ++c)
                p.emit_alu(alu_op2(kAluOp2Mul, 0u, c, 0u, c, false, 5u, c, false, true, false, c == 3u));
        }
        p.end_alu(s);
    }

    if (color_sum) {
        const uint32_t s = p.begin_alu();
        for (uint32_t c = 0; c < 3u; ++c)
            p.emit_alu(alu_op2(kAluOp2Add, 0u, c, 0u, c, false, 1u, c, false, true, true, c == 2u));
        p.end_alu(s);
    }

    if (fog) {
        // Linear fog: R0.rgb = C0.rgb + R1.w * (R0.rgb - C0.rgb)
        const uint32_t s = p.begin_alu();
        for (uint32_t c = 0; c < 3u; ++c)
            p.emit_alu(alu_op2(kAluOp2Add, 6u, c, 0u, c, false, kAluSrcConstBase + 0u, c, true, true, false, c == 2u));
        for (uint32_t c = 0; c < 3u; ++c)
            p.emit_alu(alu_op3(kAluOp3MulAdd, 0u, c, 6u, c, false, 1u, 3u, false, kAluSrcConstBase + 0u, c, false, true, c == 2u));
        p.end_alu(s);
    }

    p.emit_cf(cf_export(kExportPixel, 0u, 0u, true, true));
    p.upload(d, kShPsDyn3d);
    d->last_ps_key = key;
}

bool r600_hw_create_shader(FbDev* self, uint32_t shader_id, uint32_t stage,
                           const char* tgsi, size_t len) {
    auto* d = reinterpret_cast<R600Dev*>(self);
    if (stage != 1u || shader_id == 0u || !tgsi || len == 0u || d->shader_va == 0) return false;

    R600ShaderProg p{};
    size_t pos = 0;
    uint32_t emitted = 0u;

    while (pos < len && p.cf_count < R600ShaderProg::kMaxCf - 2u &&
           p.clause_qw < R600ShaderProg::kMaxClauseQw - 8u) {
        size_t nl = pos;
        while (nl < len && tgsi[nl] != '\n') ++nl;
        TgsiInsn ins{};
        const bool ok = tgsi_parse_line(tgsi + pos, nl - pos, &ins);
        pos = (nl < len) ? (nl + 1u) : len;
        if (!ok) continue;

        if (ins.op == TgsiOp::kTex && ins.num_ops >= 3u) {
            uint32_t dst = 0, coord = 0, samp = 0;
            if (r600_map_tgsi_reg(ins.ops[0], &dst) &&
                r600_map_tgsi_reg(ins.ops[1], &coord) &&
                r600_map_tgsi_reg(ins.ops[2], &samp)) {
                p.emit_tex_sample(samp, samp, coord, dst);
                ++emitted;
            }
            continue;
        }

        if (ins.op == TgsiOp::kKil && ins.num_ops >= 1u) {
            uint32_t s0 = 0;
            if (r600_map_tgsi_reg(ins.ops[0], &s0)) {
                const uint32_t st = p.begin_alu();
                p.emit_alu(alu_op2(kAluOp2KillGt, 0u, 0u, kAluSrcZero, 0u, false,
                                   s0, ins.ops[0].swiz[0], ins.ops[0].neg, false, false, true));
                p.end_alu(st);
                ++emitted;
            }
            continue;
        }

        if (ins.op == TgsiOp::kMad && ins.num_ops >= 4u) {
            uint32_t dst = 0, s0 = 0, s1 = 0, s2 = 0;
            if (r600_map_tgsi_reg(ins.ops[0], &dst) &&
                r600_map_tgsi_reg(ins.ops[1], &s0) &&
                r600_map_tgsi_reg(ins.ops[2], &s1) &&
                r600_map_tgsi_reg(ins.ops[3], &s2)) {
                const uint32_t st = p.begin_alu();
                for (uint32_t c = 0; c < 4u; ++c) {
                    p.emit_alu(alu_op3(kAluOp3MulAdd, dst, c,
                                       s0, ins.ops[1].swiz[c], ins.ops[1].neg,
                                       s1, ins.ops[2].swiz[c], ins.ops[2].neg,
                                       s2, ins.ops[3].swiz[c], ins.ops[3].neg,
                                       ins.sat, c == 3u));
                }
                p.end_alu(st);
                ++emitted;
            }
            continue;
        }

        uint32_t op2 = 0xFFFFu;
        bool is_sub = false;
        switch (ins.op) {
            case TgsiOp::kMov: op2 = kAluOp2Mov; break;
            case TgsiOp::kAdd: op2 = kAluOp2Add; break;
            case TgsiOp::kSub: op2 = kAluOp2Add; is_sub = true; break;
            case TgsiOp::kMul: op2 = kAluOp2Mul; break;
            case TgsiOp::kDp3:
            case TgsiOp::kDp4: op2 = kAluOp2Dot4; break;
            case TgsiOp::kMax: op2 = kAluOp2Max; break;
            case TgsiOp::kMin: op2 = kAluOp2Min; break;
            case TgsiOp::kRcp: op2 = kAluOp2Rcp; break;
            case TgsiOp::kRsq: op2 = kAluOp2Rsq; break;
            default: break;
        }
        if (op2 != 0xFFFFu && ins.num_ops >= 2u) {
            uint32_t dst = 0, s0 = 0, s1 = kAluSrcZero;
            if (!r600_map_tgsi_reg(ins.ops[0], &dst)) continue;
            if (!r600_map_tgsi_reg(ins.ops[1], &s0)) continue;
            bool neg1 = false;
            if (ins.num_ops >= 3u) {
                (void)r600_map_tgsi_reg(ins.ops[2], &s1);
                neg1 = ins.ops[2].neg;
            }
            const uint32_t st = p.begin_alu();
            for (uint32_t c = 0; c < 4u; ++c) {
                const bool wmask = ((ins.ops[0].mask >> c) & 1u) != 0u;
                const uint32_t ch1 = (ins.num_ops >= 3u) ? ins.ops[2].swiz[c] : 0u;
                p.emit_alu(alu_op2(op2, dst, c,
                                   s0, ins.ops[1].swiz[c], ins.ops[1].neg,
                                   s1, ch1, is_sub ^ neg1,
                                   wmask, ins.sat, c == 3u));
            }
            p.end_alu(st);
            ++emitted;
        }
    }

    if (emitted == 0u) return false;
    p.emit_cf(cf_export(kExportPixel, 0u, 12u, true, true));

    size_t slot = kMaxR600Shaders;
    for (size_t i = 0; i < kMaxR600Shaders; ++i) {
        if (d->shader_valid[i] && d->shader_ids[i] == shader_id) { slot = i; break; }
        if (!d->shader_valid[i] && slot == kMaxR600Shaders) slot = i;
    }
    if (slot >= kMaxR600Shaders) slot = 0u;
    d->shader_valid[slot] = true;
    d->shader_ids[slot] = shader_id;
    p.upload(d, kShPsTgsiBase + static_cast<uint32_t>(slot) * kShPsTgsiStride);
    if (d->bound_fs_id == shader_id) d->state_dirty = true;
    return true;
}

bool r600_hw_bind_shader(FbDev* self, uint32_t stage, uint32_t shader_id) {
    auto* d = reinterpret_cast<R600Dev*>(self);
    if (stage != 1u) return false;
    d->bound_fs_id = shader_id;
    d->state_dirty = true;
    return true;
}

const char* r600_chip_name(uint16_t dev_id, R600Gen* out_gen) {
    switch (dev_id) {
        case abi::kPciDevAmdR600:
            *out_gen = R600Gen::kR600; return "amd-r600";
        case abi::kPciDevAmdRv610:
        case abi::kPciDevAmdRv610Pro:
            *out_gen = R600Gen::kR600; return "amd-rv610";
        case abi::kPciDevAmdRv630Xt:
        case abi::kPciDevAmdRv630Pro:
            *out_gen = R600Gen::kR600; return "amd-rv630";
        case abi::kPciDevAmdRv670Xt:
        case abi::kPciDevAmdRv670Pro:
            *out_gen = R600Gen::kR600; return "amd-rv670";
        case abi::kPciDevAmdRv620:
            *out_gen = R600Gen::kR600; return "amd-rv620";
        case abi::kPciDevAmdRv635:
            *out_gen = R600Gen::kR600; return "amd-rv635";
        case abi::kPciDevAmdRs780:
        case abi::kPciDevAmdRs780M:
            *out_gen = R600Gen::kR600; return "amd-rs780";
        case abi::kPciDevAmdRs880:
        case abi::kPciDevAmdRs880D:
            *out_gen = R600Gen::kR600; return "amd-rs880";
        case abi::kPciDevAmdRv770Xt:
        case abi::kPciDevAmdRv770Pro:
            *out_gen = R600Gen::kR700; return "amd-rv770";
        case abi::kPciDevAmdRv730Xt:
        case abi::kPciDevAmdRv730Pro:
            *out_gen = R600Gen::kR700; return "amd-rv730";
        case abi::kPciDevAmdRv710:
            *out_gen = R600Gen::kR700; return "amd-rv710";
        case abi::kPciDevAmdRv740:
            *out_gen = R600Gen::kR700; return "amd-rv740";
        default:
            *out_gen = R600Gen::kR600; return "amd-r600";
    }
}

} // namespace fb::r600
