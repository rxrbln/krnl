// amd-r300: r300_shader
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "r300_internal.h"

namespace fb::r300 {


void r300_hw_set_alpha_func(FbDev* self, uint32_t func, uint8_t ref8) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    d->alpha_func = func & 7u;
    d->alpha_ref  = ref8;
}

void r300_hw_set_fog(FbDev* self, bool enabled, uint32_t rgb) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    d->fog_enabled = enabled;
    d->fog_rgb     = rgb & 0x00FFFFFFu;
}

void r300_hw_set_stencil(FbDev* self, uint32_t func, uint8_t ref, uint8_t mask, uint8_t writemask,
                         uint32_t sfail, uint32_t zfail, uint32_t zpass) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    d->stencil_func      = func & 7u;
    d->stencil_ref       = ref;
    d->stencil_mask      = mask;
    d->stencil_writemask = writemask;
    d->stencil_sfail     = sfail & 7u;
    d->stencil_zfail     = zfail & 7u;
    d->stencil_zpass     = zpass & 7u;
}

void r300_hw_set_z_format(FbDev* self, bool z24s8) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    d->z_is_24s8 = z24s8;
}

void r300_hw_set_tex_meta(FbDev* self, uint32_t unit, uint8_t fmt,
                          uint8_t mip_levels, const uint32_t* mip_off) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    if (unit >= 2u) return;
    d->tex_meta[unit].fmt = fmt;
    d->tex_meta[unit].mip_levels = !mip_off || !mip_levels ? 1u : mip_levels < 5u ? mip_levels : 5u;
    for (uint32_t i = 0; i + 1u < d->tex_meta[unit].mip_levels; ++i) d->tex_meta[unit].mip_off[i] = mip_off[i];
}

bool r300_hw_upload_tex(FbDev* self, uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                        uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                        const uint32_t* pixels) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    if (!upload_tex_linear(d->base.pixels, d->base.vram_bytes, tex_vram_off, tex_w, tex_h,
                           x, y, w, h, pixels)) {
        return false;
    }
    r300_emit_reg(d, kRegTxInvalTags, 0u);
    return true;
}

// --- R300 / R400 US Fragment Shader Encoder ---
// Register convention:
//   R0 = diffuse color (IN[0]), R1 = specular/fog (IN[3]), R2 = UV0 (IN[1]), R3 = UV1 (IN[2])
//   R4..R11 = TEMP[0..7], R0 = final pixel output (OUT[0] writes to R0 with OMASK)
namespace r300_us {
constexpr uint32_t kRgbOpMad  = 0u << 23;
constexpr uint32_t kRgbOpDp3  = 1u << 23;
constexpr uint32_t kRgbOpDp4  = 2u << 23;
constexpr uint32_t kRgbOpMin  = 4u << 23;
constexpr uint32_t kRgbOpMax  = 5u << 23;
constexpr uint32_t kRgbOmod2x = 1u << 27;
constexpr uint32_t kRgbClamp  = 1u << 30;

constexpr uint32_t kAlpOpMad  = 0u << 25;
constexpr uint32_t kAlpOpDp   = 1u << 25;
constexpr uint32_t kAlpOpMin  = 2u << 25;
constexpr uint32_t kAlpOpMax  = 3u << 25;
constexpr uint32_t kAlpOpRcp  = 8u << 25;
constexpr uint32_t kAlpOpRsq  = 10u << 25;
constexpr uint32_t kAlpClamp  = 1u << 30;

// Swizzle codes for R300 RGB/Alpha sources
constexpr uint32_t kRgbSwizXyz  = 0u;  // RGB
constexpr uint32_t kRgbSwizXxx  = 4u;  // RRR
constexpr uint32_t kRgbSwizYyy  = 5u;  // GGG
constexpr uint32_t kRgbSwizZzz  = 6u;  // BBB
constexpr uint32_t kRgbSwizWww  = 7u;  // AAA
constexpr uint32_t kRgbSrcZero  = 20u; // 0.0
constexpr uint32_t kRgbSrcOne   = 22u; // 1.0
constexpr uint32_t kRgbNegBit   = 1u << 5;

constexpr uint32_t kAlpSrcA     = 3u;
constexpr uint32_t kAlpSrcZero  = 6u;
constexpr uint32_t kAlpSrcOne   = 8u;
constexpr uint32_t kAlpNegBit   = 1u << 5;

inline uint32_t encode_tex(uint32_t src_reg, uint32_t dst_reg, uint32_t tex_unit, bool kill = false) {
    const uint32_t op = kill ? 1u : 2u; // 1=TEXKILL, 2=TEXLD
    return (src_reg & 0x1Fu) | ((dst_reg & 0x1Fu) << 6) |
           ((tex_unit & 0xFu) << 11) | ((op & 0x7u) << 15);
}

inline uint32_t encode_rgb_inst(uint32_t op, uint32_t sw0, uint32_t sw1, uint32_t sw2,
                                uint32_t omod = 0u, bool clamp = true) {
    return op | ((sw0 & 0x3Fu) << 0) | ((sw1 & 0x3Fu) << 6) | ((sw2 & 0x3Fu) << 12) |
           omod | (clamp ? kRgbClamp : 0u);
}

inline uint32_t encode_rgb_addr(uint32_t s0, uint32_t s1, uint32_t s2,
                                uint32_t dst, uint32_t wmask = 7u, uint32_t omask = 0u) {
    return (s0 & 0x3Fu) | ((s1 & 0x3Fu) << 6) | ((s2 & 0x3Fu) << 12) |
           ((dst & 0x1Fu) << 18) | ((wmask & 7u) << 23) | ((omask & 7u) << 26);
}

inline uint32_t encode_alp_inst(uint32_t op, uint32_t sw0, uint32_t sw1, uint32_t sw2,
                                bool clamp = true) {
    return op | ((sw0 & 0x3Fu) << 0) | ((sw1 & 0x3Fu) << 6) | ((sw2 & 0x3Fu) << 12) |
           (clamp ? kAlpClamp : 0u);
}

inline uint32_t encode_alp_addr(uint32_t s0, uint32_t s1, uint32_t s2,
                                uint32_t dst, bool wmask = true, bool omask = false) {
    return (s0 & 0x3Fu) | ((s1 & 0x3Fu) << 6) | ((s2 & 0x3Fu) << 12) |
           ((dst & 0x1Fu) << 18) | (wmask ? (1u << 23) : 0u) | (omask ? (1u << 24) : 0u);
}

inline void add_alu(R300UsProgram& p,
                    uint32_t rgb_inst, uint32_t rgb_addr,
                    uint32_t alp_inst, uint32_t alp_addr, uint32_t dst_reg) {
    if (p.alu_count >= 32u) return;
    const uint32_t idx = p.alu_count++;
    p.alu_rgb_inst[idx]   = rgb_inst;
    p.alu_rgb_addr[idx]   = rgb_addr;
    p.alu_alpha_inst[idx] = alp_inst;
    p.alu_alpha_addr[idx] = alp_addr;
    if (dst_reg > p.max_temp) p.max_temp = dst_reg;
}

void build_fixed_func(R300UsProgram& p, uint32_t tex_count, uint32_t state_flags, uint32_t tex1_flags) {
    p = R300UsProgram{};
    const bool color_sum = (state_flags & abi::k3dStateColorSum) != 0u;
    const bool mod2x0    = (state_flags & abi::k3dStateTexMod2x) != 0u;
    const bool add0      = (state_flags & abi::k3dStateTexAdd) != 0u;

    if (tex_count >= 1u) {
        p.tex_inst[p.tex_count++] = encode_tex(2u, 4u, 0u); // T0 -> R4
        p.max_temp = 4u;
    }
    if (tex_count >= 2u) {
        p.tex_inst[p.tex_count++] = encode_tex(3u, 5u, 1u); // T1 -> R5
        p.max_temp = 5u;
    }

    if (tex_count == 0u) {
        if (color_sum) {
            // R0 = R0 + R1 (RGB), R0.a = R0.a
            add_alu(p,
                encode_rgb_inst(kRgbOpMad, kRgbSwizXyz, kRgbSrcOne, kRgbSwizXyz),
                encode_rgb_addr(0u, 0u, 1u, 0u, 7u, 7u),
                encode_alp_inst(kAlpOpMad, kAlpSrcA, kAlpSrcOne, kAlpSrcZero),
                encode_alp_addr(0u, 0u, 0u, 0u, true, true), 0u);
        } else {
            // R0 = R0 * 1 + 0
            add_alu(p,
                encode_rgb_inst(kRgbOpMad, kRgbSwizXyz, kRgbSrcOne, kRgbSrcZero),
                encode_rgb_addr(0u, 0u, 0u, 0u, 7u, 7u),
                encode_alp_inst(kAlpOpMad, kAlpSrcA, kAlpSrcOne, kAlpSrcZero),
                encode_alp_addr(0u, 0u, 0u, 0u, true, true), 0u);
        }
        return;
    }

    // Stage 0: combine R4 (T0) with R0 (diffuse) -> R4
    const bool final0 = (tex_count == 1u && !color_sum);
    const uint32_t om0 = final0 ? 7u : 0u;
    if (add0) {
        add_alu(p,
            encode_rgb_inst(kRgbOpMad, kRgbSwizXyz, kRgbSrcOne, kRgbSwizXyz),
            encode_rgb_addr(4u, 0u, 0u, 4u, 7u, om0),
            encode_alp_inst(kAlpOpMad, kAlpSrcA, kAlpSrcA, kAlpSrcZero),
            encode_alp_addr(4u, 0u, 0u, 4u, true, final0), 4u);
    } else {
        add_alu(p,
            encode_rgb_inst(kRgbOpMad, kRgbSwizXyz, kRgbSwizXyz, kRgbSrcZero,
                            mod2x0 ? kRgbOmod2x : 0u),
            encode_rgb_addr(4u, 0u, 0u, 4u, 7u, om0),
            encode_alp_inst(kAlpOpMad, kAlpSrcA, kAlpSrcA, kAlpSrcZero),
            encode_alp_addr(4u, 0u, 0u, 4u, true, final0), 4u);
    }

    // Stage 1: combine R4 with R5 (T1) -> R4
    if (tex_count >= 2u) {
        const bool final1 = !color_sum;
        const uint32_t om1 = final1 ? 7u : 0u;
        if (tex1_flags & abi::kDualTex1Add) {
            add_alu(p,
                encode_rgb_inst(kRgbOpMad, kRgbSwizXyz, kRgbSrcOne, kRgbSwizXyz),
                encode_rgb_addr(4u, 0u, 5u, 4u, 7u, om1),
                encode_alp_inst(kAlpOpMad, kAlpSrcA, kAlpSrcA, kAlpSrcZero),
                encode_alp_addr(4u, 5u, 0u, 4u, true, final1), 4u);
        } else if (tex1_flags & abi::kDualTex1Decal) {
            // R6 = T1.rgb - R4.rgb; R4 = R6 * T1.a + R4.rgb
            add_alu(p,
                encode_rgb_inst(kRgbOpMad, kRgbSwizXyz, kRgbSrcOne, kRgbSwizXyz | kRgbNegBit, 0u, false),
                encode_rgb_addr(5u, 0u, 4u, 6u, 7u, 0u),
                encode_alp_inst(kAlpOpMad, kAlpSrcA, kAlpSrcOne, kAlpSrcZero),
                encode_alp_addr(4u, 0u, 0u, 6u, true, false), 6u);
            add_alu(p,
                encode_rgb_inst(kRgbOpMad, kRgbSwizXyz, kRgbSwizWww, kRgbSwizXyz),
                encode_rgb_addr(6u, 5u, 4u, 4u, 7u, om1),
                encode_alp_inst(kAlpOpMad, kAlpSrcA, kAlpSrcOne, kAlpSrcZero),
                encode_alp_addr(4u, 0u, 0u, 4u, true, final1), 4u);
        } else {
            const bool mod2x1 = (tex1_flags & abi::kDualTex1Mod2x) != 0u;
            add_alu(p,
                encode_rgb_inst(kRgbOpMad, kRgbSwizXyz, kRgbSwizXyz, kRgbSrcZero,
                                mod2x1 ? kRgbOmod2x : 0u),
                encode_rgb_addr(4u, 5u, 0u, 4u, 7u, om1),
                encode_alp_inst(kAlpOpMad, kAlpSrcA, kAlpSrcA, kAlpSrcZero),
                encode_alp_addr(4u, 5u, 0u, 4u, true, final1), 4u);
        }
    }

    if (color_sum) {
        add_alu(p,
            encode_rgb_inst(kRgbOpMad, kRgbSwizXyz, kRgbSrcOne, kRgbSwizXyz),
            encode_rgb_addr(4u, 0u, 1u, 4u, 7u, 7u),
            encode_alp_inst(kAlpOpMad, kAlpSrcA, kAlpSrcOne, kAlpSrcZero),
            encode_alp_addr(4u, 0u, 0u, 4u, true, true), 4u);
    }
}
} // namespace r300_us

// --- R500 Unified US Fragment Shader Encoder ---
namespace r500_us {
constexpr uint32_t kTypeAlu        = 0u;
constexpr uint32_t kTypeOut        = 1u;
constexpr uint32_t kTypeTex        = 3u;
constexpr uint32_t kInstTexSemWait = 1u << 31;

constexpr uint32_t kRgbOpMad       = 0u;
constexpr uint32_t kRgbOpDp3       = 1u;
constexpr uint32_t kRgbOpDp4       = 2u;
constexpr uint32_t kRgbOpMin       = 4u;
constexpr uint32_t kRgbOpMax       = 5u;

constexpr uint32_t kAlpOpMad       = 0u;
constexpr uint32_t kAlpOpDp        = 1u;
constexpr uint32_t kAlpOpMin       = 2u;
constexpr uint32_t kAlpOpMax       = 3u;
constexpr uint32_t kAlpOpRcp       = 8u;
constexpr uint32_t kAlpOpRsq       = 10u;

constexpr uint32_t kSwizR          = 0u;
constexpr uint32_t kSwizG          = 1u;
constexpr uint32_t kSwizB          = 2u;
constexpr uint32_t kSwizA          = 3u;
constexpr uint32_t kSwizZero       = 4u;
constexpr uint32_t kSwizOne        = 6u;

inline uint32_t swiz_rgb(uint32_t r, uint32_t g, uint32_t b, bool neg = false) {
    return ((r & 7u) << 0) | ((g & 7u) << 3) | ((b & 7u) << 6) | (neg ? (1u << 9) : 0u);
}

inline void add_tex(R500UsProgram& p, uint32_t src_reg, uint32_t dst_reg, uint32_t unit, bool kill = false) {
    if (p.count >= 48u) return;
    R500UsInst ins{};
    ins.w[0] = kTypeTex | (1u << 23); // TEX_SEM_ACQUIRE
    ins.w[1] = ((unit & 0xFu) << 16) | ((kill ? 1u : 2u) << 22); // TEXKILL=1, TEXLD=2
    ins.w[2] = (src_reg & 0x7Fu) | (0u << 8) | (1u << 10) | (2u << 12) | (3u << 14);
    ins.w[3] = (dst_reg & 0x7Fu) | (0u << 8) | (1u << 10) | (2u << 12) | (3u << 14);
    ins.w[4] = 0u;
    ins.w[5] = 0u;
    p.inst[p.count++] = ins;
    if (dst_reg > p.max_temp) p.max_temp = dst_reg;
}

inline void add_alu(R500UsProgram& p, bool is_out, bool tex_wait,
                    uint32_t rgb_op, uint32_t alp_op,
                    uint32_t s0, uint32_t s1, uint32_t s2,
                    uint32_t rgb_sw0, uint32_t rgb_sw1, uint32_t rgb_sw2,
                    uint32_t alp_sw0, uint32_t alp_sw1, uint32_t alp_sw2,
                    uint32_t dst_reg, uint32_t wmask, bool clamp, bool mod2x = false) {
    if (p.count >= 48u) return;
    R500UsInst ins{};
    const uint32_t rgb_wm = wmask & 7u;
    const uint32_t alp_wm = (wmask >> 3) & 1u;
    ins.w[0] = (is_out ? kTypeOut : kTypeAlu) |
               (rgb_wm << 9) | (alp_wm << 12) |
               (is_out ? ((rgb_wm << 13) | (alp_wm << 16)) : 0u) |
               (tex_wait ? kInstTexSemWait : 0u);
    ins.w[1] = (s0 & 0x7Fu) | ((s1 & 0x7Fu) << 8) | ((s2 & 0x7Fu) << 16);
    ins.w[2] = (s0 & 0x7Fu) | ((s1 & 0x7Fu) << 8) | ((s2 & 0x7Fu) << 16);
    ins.w[3] = (0u << 0) | ((rgb_sw0 & 0x3FFu) << 2) | ((rgb_sw1 & 0x3FFu) << 14) |
               ((dst_reg & 0x7Fu) << 24);
    ins.w[4] = (alp_op & 0xFu) | ((alp_sw0 & 0xFu) << 4) | ((alp_sw1 & 0xFu) << 9) |
               ((alp_sw2 & 0xFu) << 14) | (clamp ? (1u << 21) : 0u) |
               ((dst_reg & 0x7Fu) << 24);
    ins.w[5] = (rgb_op & 0xFu) | ((rgb_sw2 & 0x3FFu) << 4) |
               (mod2x ? (1u << 16) : 0u) | (clamp ? (1u << 21) : 0u);
    p.inst[p.count++] = ins;
    if (dst_reg > p.max_temp) p.max_temp = dst_reg;
}

void build_fixed_func(R500UsProgram& p, uint32_t tex_count, uint32_t state_flags, uint32_t tex1_flags) {
    p = R500UsProgram{};
    const bool color_sum = (state_flags & abi::k3dStateColorSum) != 0u;
    const bool mod2x0    = (state_flags & abi::k3dStateTexMod2x) != 0u;
    const bool add0      = (state_flags & abi::k3dStateTexAdd) != 0u;

    const uint32_t kRgb = swiz_rgb(kSwizR, kSwizG, kSwizB);
    const uint32_t kOne = swiz_rgb(kSwizOne, kSwizOne, kSwizOne);
    const uint32_t kZer = swiz_rgb(kSwizZero, kSwizZero, kSwizZero);
    const uint32_t kAaa = swiz_rgb(kSwizA, kSwizA, kSwizA);

    if (tex_count >= 1u) add_tex(p, 2u, 4u, 0u);
    if (tex_count >= 2u) add_tex(p, 3u, 5u, 1u);

    if (tex_count == 0u) {
        if (color_sum) {
            add_alu(p, true, false, kRgbOpMad, kAlpOpMad,
                    0u, 0u, 1u, kRgb, kOne, kRgb, kSwizA, kSwizOne, kSwizZero, 0u, 0xFu, true);
        } else {
            add_alu(p, true, false, kRgbOpMad, kAlpOpMad,
                    0u, 0u, 0u, kRgb, kOne, kZer, kSwizA, kSwizOne, kSwizZero, 0u, 0xFu, true);
        }
        return;
    }

    const bool final0 = (tex_count == 1u && !color_sum);
    if (add0) {
        add_alu(p, final0, true, kRgbOpMad, kAlpOpMad,
                4u, 0u, 0u, kRgb, kOne, kRgb, kSwizA, kSwizA, kSwizZero, 4u, 0xFu, true);
    } else {
        add_alu(p, final0, true, kRgbOpMad, kAlpOpMad,
                4u, 0u, 0u, kRgb, kRgb, kZer, kSwizA, kSwizA, kSwizZero, 4u, 0xFu, true, mod2x0);
    }

    if (tex_count >= 2u) {
        const bool final1 = !color_sum;
        if (tex1_flags & abi::kDualTex1Add) {
            add_alu(p, final1, false, kRgbOpMad, kAlpOpMad,
                    4u, 0u, 5u, kRgb, kOne, kRgb, kSwizA, kSwizA, kSwizZero, 4u, 0xFu, true);
        } else if (tex1_flags & abi::kDualTex1Decal) {
            const uint32_t kNegRgb = swiz_rgb(kSwizR, kSwizG, kSwizB, true);
            add_alu(p, false, false, kRgbOpMad, kAlpOpMad,
                    5u, 0u, 4u, kRgb, kOne, kNegRgb, kSwizA, kSwizOne, kSwizZero, 6u, 0xFu, false);
            add_alu(p, final1, false, kRgbOpMad, kAlpOpMad,
                    6u, 5u, 4u, kRgb, kAaa, kRgb, kSwizA, kSwizOne, kSwizZero, 4u, 0xFu, true);
        } else {
            const bool mod2x1 = (tex1_flags & abi::kDualTex1Mod2x) != 0u;
            add_alu(p, final1, false, kRgbOpMad, kAlpOpMad,
                    4u, 5u, 0u, kRgb, kRgb, kZer, kSwizA, kSwizA, kSwizZero, 4u, 0xFu, true, mod2x1);
        }
    }

    if (color_sum) {
        add_alu(p, true, false, kRgbOpMad, kAlpOpMad,
                4u, 0u, 1u, kRgb, kOne, kRgb, kSwizA, kSwizOne, kSwizZero, 4u, 0xFu, true);
    }
}
} // namespace r500_us

// --- TGSI Fragment Shader Compiler (R300 & R500) ---
uint32_t r300_map_tgsi_reg(const TgsiReg& reg) {
    switch (reg.file) {
        case TgsiRegFile::kOut:   return 12u;
        case TgsiRegFile::kTemp:  return 4u + (reg.idx & 7u);
        case TgsiRegFile::kIn:
            if (reg.idx == 0u) return 0u;      // Diffuse
            if (reg.idx == 1u) return 2u;      // UV0
            if (reg.idx == 2u) return 3u;      // UV1
            return 1u;                         // Specular
        case TgsiRegFile::kConst: return 32u + (reg.idx & 0x1Fu);
        case TgsiRegFile::kSamp:  return reg.idx & 0xFu;
        default:                  return 0u;
    }
}

uint32_t r300_rgb_swiz_from_tgsi(const TgsiReg& r) {
    uint32_t sw = r300_us::kRgbSwizXyz;
    if (r.swiz[0] == r.swiz[1] && r.swiz[1] == r.swiz[2]) {
        if (r.swiz[0] == 0u) sw = r300_us::kRgbSwizXxx;
        else if (r.swiz[0] == 1u) sw = r300_us::kRgbSwizYyy;
        else if (r.swiz[0] == 2u) sw = r300_us::kRgbSwizZzz;
        else sw = r300_us::kRgbSwizWww;
    }
    if (r.neg) sw |= r300_us::kRgbNegBit;
    return sw;
}

bool r300_compile_tgsi(bool is_r500, const char* tgsi, size_t len, R300ShaderSlot* slot) {
    slot->is_r500 = is_r500;
    slot->r300 = R300UsProgram{};
    slot->r500 = R500UsProgram{};

    size_t pos = 0;
    uint32_t emitted = 0u;
    bool need_tex_wait = false;

    while (pos < len) {
        size_t nl = pos;
        while (nl < len && tgsi[nl] != '\n') ++nl;
        TgsiInsn ins{};
        const bool ok = tgsi_parse_line(tgsi + pos, nl - pos, &ins);
        pos = (nl < len) ? (nl + 1u) : len;
        if (!ok) continue;

        if (ins.op == TgsiOp::kTex && ins.num_ops >= 3u) {
            const uint32_t dst = r300_map_tgsi_reg(ins.ops[0]);
            const uint32_t crd = r300_map_tgsi_reg(ins.ops[1]);
            const uint32_t smp = r300_map_tgsi_reg(ins.ops[2]);
            if (is_r500) {
                r500_us::add_tex(slot->r500, crd, dst, smp, false);
                need_tex_wait = true;
            } else if (slot->r300.tex_count < 16u) {
                slot->r300.tex_inst[slot->r300.tex_count++] = r300_us::encode_tex(crd, dst, smp, false);
                if (dst > slot->r300.max_temp) slot->r300.max_temp = dst;
            }
            ++emitted;
            continue;
        }

        if (ins.op == TgsiOp::kKil && ins.num_ops >= 1u) {
            const uint32_t s0 = r300_map_tgsi_reg(ins.ops[0]);
            if (is_r500) {
                r500_us::add_tex(slot->r500, s0, 0u, 0u, true);
            } else if (slot->r300.tex_count < 16u) {
                slot->r300.tex_inst[slot->r300.tex_count++] = r300_us::encode_tex(s0, 0u, 0u, true);
            }
            ++emitted;
            continue;
        }

        if (ins.num_ops < 2u) continue;
        const uint32_t dst = r300_map_tgsi_reg(ins.ops[0]);
        const uint32_t s0  = r300_map_tgsi_reg(ins.ops[1]);
        const uint32_t s1  = (ins.num_ops >= 3u) ? r300_map_tgsi_reg(ins.ops[2]) : 0u;
        const uint32_t s2  = (ins.num_ops >= 4u) ? r300_map_tgsi_reg(ins.ops[3]) : 0u;
        const uint32_t wm  = ins.ops[0].mask;

        if (is_r500) {
            uint32_t rop = r500_us::kRgbOpMad, aop = r500_us::kAlpOpMad;
            uint32_t rsw0 = r500_us::swiz_rgb(ins.ops[1].swiz[0], ins.ops[1].swiz[1], ins.ops[1].swiz[2], ins.ops[1].neg);
            uint32_t rsw1 = r500_us::swiz_rgb(r500_us::kSwizOne, r500_us::kSwizOne, r500_us::kSwizOne);
            uint32_t rsw2 = r500_us::swiz_rgb(r500_us::kSwizZero, r500_us::kSwizZero, r500_us::kSwizZero);
            uint32_t asw0 = ins.ops[1].swiz[3] | (ins.ops[1].neg ? 8u : 0u);
            uint32_t asw1 = r500_us::kSwizOne;
            uint32_t asw2 = r500_us::kSwizZero;
            uint32_t rs1 = s1, rs2 = s2;

            switch (ins.op) {
                case TgsiOp::kMov: break;
                case TgsiOp::kAdd:
                    rs2 = s1;
                    rsw2 = r500_us::swiz_rgb(ins.ops[2].swiz[0], ins.ops[2].swiz[1], ins.ops[2].swiz[2], ins.ops[2].neg);
                    asw2 = ins.ops[2].swiz[3] | (ins.ops[2].neg ? 8u : 0u);
                    break;
                case TgsiOp::kSub:
                    rs2 = s1;
                    rsw2 = r500_us::swiz_rgb(ins.ops[2].swiz[0], ins.ops[2].swiz[1], ins.ops[2].swiz[2], !ins.ops[2].neg);
                    asw2 = ins.ops[2].swiz[3] | (!ins.ops[2].neg ? 8u : 0u);
                    break;
                case TgsiOp::kMul:
                    rsw1 = r500_us::swiz_rgb(ins.ops[2].swiz[0], ins.ops[2].swiz[1], ins.ops[2].swiz[2], ins.ops[2].neg);
                    asw1 = ins.ops[2].swiz[3] | (ins.ops[2].neg ? 8u : 0u);
                    break;
                case TgsiOp::kMad:
                    rsw1 = r500_us::swiz_rgb(ins.ops[2].swiz[0], ins.ops[2].swiz[1], ins.ops[2].swiz[2], ins.ops[2].neg);
                    rsw2 = r500_us::swiz_rgb(ins.ops[3].swiz[0], ins.ops[3].swiz[1], ins.ops[3].swiz[2], ins.ops[3].neg);
                    asw1 = ins.ops[2].swiz[3] | (ins.ops[2].neg ? 8u : 0u);
                    asw2 = ins.ops[3].swiz[3] | (ins.ops[3].neg ? 8u : 0u);
                    break;
                case TgsiOp::kDp3:
                    rop = r500_us::kRgbOpDp3; aop = r500_us::kAlpOpDp;
                    rsw1 = r500_us::swiz_rgb(ins.ops[2].swiz[0], ins.ops[2].swiz[1], ins.ops[2].swiz[2], ins.ops[2].neg);
                    asw1 = ins.ops[2].swiz[3];
                    break;
                case TgsiOp::kDp4:
                    rop = r500_us::kRgbOpDp4; aop = r500_us::kAlpOpDp;
                    rsw1 = r500_us::swiz_rgb(ins.ops[2].swiz[0], ins.ops[2].swiz[1], ins.ops[2].swiz[2], ins.ops[2].neg);
                    asw1 = ins.ops[2].swiz[3];
                    break;
                case TgsiOp::kMax:
                    rop = r500_us::kRgbOpMax; aop = r500_us::kAlpOpMax;
                    rsw1 = r500_us::swiz_rgb(ins.ops[2].swiz[0], ins.ops[2].swiz[1], ins.ops[2].swiz[2], ins.ops[2].neg);
                    asw1 = ins.ops[2].swiz[3];
                    break;
                case TgsiOp::kMin:
                    rop = r500_us::kRgbOpMin; aop = r500_us::kAlpOpMin;
                    rsw1 = r500_us::swiz_rgb(ins.ops[2].swiz[0], ins.ops[2].swiz[1], ins.ops[2].swiz[2], ins.ops[2].neg);
                    asw1 = ins.ops[2].swiz[3];
                    break;
                case TgsiOp::kRcp: aop = r500_us::kAlpOpRcp; break;
                case TgsiOp::kRsq: aop = r500_us::kAlpOpRsq; break;
                default: continue;
            }
            r500_us::add_alu(slot->r500, false, need_tex_wait, rop, aop,
                             s0, rs1, rs2, rsw0, rsw1, rsw2, asw0, asw1, asw2,
                             dst, wm, ins.sat);
            need_tex_wait = false;
            ++emitted;
        } else {
            uint32_t rop = r300_us::kRgbOpMad, aop = r300_us::kAlpOpMad;
            uint32_t rsw0 = r300_rgb_swiz_from_tgsi(ins.ops[1]);
            uint32_t rsw1 = r300_us::kRgbSrcOne;
            uint32_t rsw2 = r300_us::kRgbSrcZero;
            uint32_t asw0 = ins.ops[1].swiz[3] | (ins.ops[1].neg ? r300_us::kAlpNegBit : 0u);
            uint32_t asw1 = r300_us::kAlpSrcOne;
            uint32_t asw2 = r300_us::kAlpSrcZero;
            uint32_t rs1 = s1, rs2 = s2;

            switch (ins.op) {
                case TgsiOp::kMov: break;
                case TgsiOp::kAdd:
                    rs2 = s1;
                    rsw2 = r300_rgb_swiz_from_tgsi(ins.ops[2]);
                    asw2 = ins.ops[2].swiz[3] | (ins.ops[2].neg ? r300_us::kAlpNegBit : 0u);
                    break;
                case TgsiOp::kSub:
                    rs2 = s1;
                    rsw2 = r300_rgb_swiz_from_tgsi(ins.ops[2]) ^ r300_us::kRgbNegBit;
                    asw2 = ins.ops[2].swiz[3] | (!ins.ops[2].neg ? r300_us::kAlpNegBit : 0u);
                    break;
                case TgsiOp::kMul:
                    rsw1 = r300_rgb_swiz_from_tgsi(ins.ops[2]);
                    asw1 = ins.ops[2].swiz[3] | (ins.ops[2].neg ? r300_us::kAlpNegBit : 0u);
                    break;
                case TgsiOp::kMad:
                    rsw1 = r300_rgb_swiz_from_tgsi(ins.ops[2]);
                    rsw2 = r300_rgb_swiz_from_tgsi(ins.ops[3]);
                    asw1 = ins.ops[2].swiz[3] | (ins.ops[2].neg ? r300_us::kAlpNegBit : 0u);
                    asw2 = ins.ops[3].swiz[3] | (ins.ops[3].neg ? r300_us::kAlpNegBit : 0u);
                    break;
                case TgsiOp::kDp3:
                    rop = r300_us::kRgbOpDp3; aop = r300_us::kAlpOpDp;
                    rsw1 = r300_rgb_swiz_from_tgsi(ins.ops[2]);
                    asw1 = ins.ops[2].swiz[3];
                    break;
                case TgsiOp::kDp4:
                    rop = r300_us::kRgbOpDp4; aop = r300_us::kAlpOpDp;
                    rsw1 = r300_rgb_swiz_from_tgsi(ins.ops[2]);
                    asw1 = ins.ops[2].swiz[3];
                    break;
                case TgsiOp::kMax:
                    rop = r300_us::kRgbOpMax; aop = r300_us::kAlpOpMax;
                    rsw1 = r300_rgb_swiz_from_tgsi(ins.ops[2]);
                    asw1 = ins.ops[2].swiz[3];
                    break;
                case TgsiOp::kMin:
                    rop = r300_us::kRgbOpMin; aop = r300_us::kAlpOpMin;
                    rsw1 = r300_rgb_swiz_from_tgsi(ins.ops[2]);
                    asw1 = ins.ops[2].swiz[3];
                    break;
                case TgsiOp::kRcp: aop = r300_us::kAlpOpRcp; break;
                case TgsiOp::kRsq: aop = r300_us::kAlpOpRsq; break;
                default: continue;
            }
            r300_us::add_alu(slot->r300,
                r300_us::encode_rgb_inst(rop, rsw0, rsw1, rsw2, 0u, ins.sat),
                r300_us::encode_rgb_addr(s0, rs1, rs2, dst, wm & 7u, 0u),
                r300_us::encode_alp_inst(aop, asw0, asw1, asw2, ins.sat),
                r300_us::encode_alp_addr(s0, rs1, rs2, dst, (wm & 8u) != 0u, false),
                dst);
            ++emitted;
        }
    }

    if (emitted == 0u) return false;

    // Final export from OUT[0] (R12)
    if (is_r500) {
        const uint32_t kRgb = r500_us::swiz_rgb(r500_us::kSwizR, r500_us::kSwizG, r500_us::kSwizB);
        const uint32_t kOne = r500_us::swiz_rgb(r500_us::kSwizOne, r500_us::kSwizOne, r500_us::kSwizOne);
        const uint32_t kZer = r500_us::swiz_rgb(r500_us::kSwizZero, r500_us::kSwizZero, r500_us::kSwizZero);
        r500_us::add_alu(slot->r500, true, need_tex_wait, r500_us::kRgbOpMad, r500_us::kAlpOpMad,
                         12u, 0u, 0u, kRgb, kOne, kZer, r500_us::kSwizA, r500_us::kSwizOne, r500_us::kSwizZero,
                         0u, 0xFu, true);
    } else {
        r300_us::add_alu(slot->r300,
            r300_us::encode_rgb_inst(r300_us::kRgbOpMad, r300_us::kRgbSwizXyz, r300_us::kRgbSrcOne, r300_us::kRgbSrcZero),
            r300_us::encode_rgb_addr(12u, 0u, 0u, 0u, 7u, 7u),
            r300_us::encode_alp_inst(r300_us::kAlpOpMad, r300_us::kAlpSrcA, r300_us::kAlpSrcOne, r300_us::kAlpSrcZero),
            r300_us::encode_alp_addr(12u, 0u, 0u, 0u, true, true), 0u);
    }
    return true;
}

bool r300_hw_create_shader(FbDev* self, uint32_t shader_id, uint32_t stage,
                           const char* tgsi, size_t len) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    if (stage != 1u || shader_id == 0u || !tgsi || len == 0u) return false;

    size_t idx = kMaxCustomShaders;
    for (size_t i = 0; i < kMaxCustomShaders; ++i) {
        if (d->shaders[i].valid && d->shaders[i].id == shader_id) { idx = i; break; }
        if (!d->shaders[i].valid && idx == kMaxCustomShaders) idx = i;
    }
    if (idx >= kMaxCustomShaders) idx = 0u;

    R300ShaderSlot tmp{};
    if (!r300_compile_tgsi(d->is_r500, tgsi, len, &tmp)) return false;
    tmp.id = shader_id;
    tmp.valid = true;
    d->shaders[idx] = tmp;
    if (d->bound_fs_id == shader_id) d->last_shader_key = 0xFFFFFFFFu;
    return true;
}

bool r300_hw_bind_shader(FbDev* self, uint32_t stage, uint32_t shader_id) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    if (stage != 1u) return false;
    d->bound_fs_id = shader_id;
    d->last_shader_key = 0xFFFFFFFFu;
    return true;
}

// --- Emit Compiled US Fragment Shader to Hardware ---
void r300_emit_r300_us(R300Dev* d, const R300UsProgram& p) {
    const uint32_t alu_n = (p.alu_count > 0u) ? p.alu_count : 1u;
    const uint32_t tex_n = p.tex_count;
    const uint32_t nlevel = (tex_n > 0u) ? 1u : 0u;

    r300_emit_reg(d, kRegUsConfig, (nlevel & 3u) | (1u << 1)); // NLEVEL | ZERO_TIMES_ANYTHING_EQUALS_ZERO
    r300_emit_reg(d, kRegUsPixsize, p.max_temp & 0x1Fu);
    r300_emit_reg(d, kRegR300UsCodeOffset,
        (0u << 0) | (((alu_n - 1u) & 0x3Fu) << 6) |
        (0u << 12) | (((tex_n > 0u ? tex_n - 1u : 0u) & 0x1Fu) << 18));

    // Node 0..3 code addresses
    const uint32_t node_final = (0u << 0) | (((alu_n - 1u) & 0x3Fu) << 6) |
                                (0u << 12) | (((tex_n > 0u ? tex_n - 1u : 0u) & 0x1Fu) << 17) |
                                (1u << 22); // RGBA_OUT
    r300_emit_reg(d, kRegR300UsCodeAddr0, 0u);
    r300_emit_reg(d, kRegR300UsCodeAddr0 + 4u, 0u);
    r300_emit_reg(d, kRegR300UsCodeAddr0 + 8u, 0u);
    r300_emit_reg(d, kRegR300UsCodeAddr0 + 12u, node_final);

    if (tex_n > 0u) {
        r300_emit_reg_seq(d, kRegR300UsTexInst0, p.tex_inst, tex_n);
    }
    r300_emit_reg_seq(d, kRegR300UsAluRgbInst0, p.alu_rgb_inst, alu_n);
    r300_emit_reg_seq(d, kRegR300UsAluRgbAddr0, p.alu_rgb_addr, alu_n);
    r300_emit_reg_seq(d, kRegR300UsAluAlphaInst0, p.alu_alpha_inst, alu_n);
    r300_emit_reg_seq(d, kRegR300UsAluAlphaAddr0, p.alu_alpha_addr, alu_n);
    (void)kRegR300UsAluConstR0;
}

void r300_emit_r500_us(R300Dev* d, const R500UsProgram& p) {
    const uint32_t cnt = (p.count > 0u) ? p.count : 1u;
    r300_emit_reg(d, kRegUsConfig, 1u << 1); // ZERO_TIMES_ANYTHING_EQUALS_ZERO
    r300_emit_reg(d, kRegUsPixsize, p.max_temp & 0x7Fu);
    r300_emit_reg(d, kRegR500UsCodeAddr, (0u << 0) | (((cnt - 1u) & 0x1FFu) << 16));
    r300_emit_reg(d, kRegR500UsCodeStart, 0u);
    r300_emit_reg(d, kRegR500UsCodeRange, (0u << 0) | (((cnt - 1u) & 0x1FFu) << 16));
    r300_emit_reg(d, kRegR500UsCodeOffset, 0u);
    // ARGB8888 output format: C4_8 (0), B->C0, G->C1, R->C2, A->C3
    r300_emit_reg(d, kRegR500UsOutFmt0, (2u << 8) | (1u << 11) | (0u << 14) | (3u << 17));

    // Upload instructions via GA_US_VECTOR_INDEX / GA_US_VECTOR_DATA
    r300_emit_reg(d, kRegGaUsVectorIndex, 0u); // TYPE_INSTR (0) | INDEX 0
    for (uint32_t i = 0; i < cnt; ++i) {
        for (uint32_t w = 0; w < 6u; ++w) {
            r300_emit_reg(d, kRegGaUsVectorData, p.inst[i].w[w]);
        }
    }
}

} // namespace fb::r300
