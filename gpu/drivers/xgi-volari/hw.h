// XGI Volari (Z7/Z9/Z11, V3/V3XT/V5/V8) command queue, cursor, and 3D engine register definitions
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Command queue, 2D register blocks, MMIO hardware cursor, and SiS 315/Xabre/Volari XG40 3D packet
// definitions shared with the SiS/XGI architecture.

#pragma once

#include "drivers/sis-common/sis.h"
#include <stdint.h>

namespace fb::volari {

// --- MMIO registers (BAR1) ---
inline constexpr uint32_t kCursCtrl     = 0x8500u; // bit 30: ARGB64 enable, bits [18:0]: vram_off >> 10
inline constexpr uint32_t kCursColor0   = 0x8504u;
inline constexpr uint32_t kCursColor1   = 0x8508u;
inline constexpr uint32_t kCursX        = 0x850Cu; // [11:0]=x, [21:16]=hot_x
inline constexpr uint32_t kCursY        = 0x8510u; // [11:0]=y, [21:16]=hot_y
inline constexpr uint32_t kCursEnArgb64 = 0x40000000u;
inline constexpr uint32_t kCursorBytes  = 16384u;  // 64x64x4 ARGB8888

inline constexpr uint32_t kQBase        = 0x85C0u;
inline constexpr uint32_t kQWritePtr    = 0x85C4u;
inline constexpr uint32_t kQReadPtr     = 0x85C8u;
inline constexpr uint32_t kQStatus      = 0x85CCu;
inline constexpr uint32_t kQsIdle       = 1u << 31;
inline constexpr uint32_t kQs2dIdle     = 1u << 29;
inline constexpr uint32_t kQs2dEmpty    = 1u << 26;
inline constexpr uint32_t kFence        = 0x8B70u; // written through command queue, read via MMIO

// --- Queue setup (SR / CR behind BAR2 relocated VGA ports) ---
inline constexpr uint8_t  kSr06Extended = 0x02u;
inline constexpr uint8_t  kSr20Enable   = 0xA1u;
inline constexpr uint8_t  kSr1eEnable   = 0xDAu;
inline constexpr uint8_t  kSr27Thresh   = 0x1Fu;
inline constexpr uint8_t  kSr26Reset    = 0x01u;
inline constexpr uint8_t  kSr26Vram     = 0x40u;
inline constexpr uint8_t  kCr55Keep     = 0x33u;
inline constexpr uint32_t kQueueGap     = 0x200u;
inline constexpr uint32_t kQueueBytes   = 512u << 10;
inline constexpr uint32_t kScratchBytes = 4096u;
inline constexpr uint32_t kPublishAt    = 16384u;
inline constexpr uint32_t kStallPolls   = 500000u;

inline uint8_t sr26_size(uint32_t qsize) {
    uint32_t n = 0;
    while (((512u << 10) << n) < qsize && n < 3u) ++n;
    return static_cast<uint8_t>(n << 2);
}

// --- Command queue packets ---
inline constexpr uint32_t kReg2d       = 0x16800000u;
inline constexpr uint32_t kReg3d       = 0x36800000u;
inline constexpr uint32_t kNil2d       = 0x168F0000u;
inline constexpr uint32_t kNil3d       = 0x368F0000u;
inline constexpr uint32_t kVertexData  = 0xB68A0000u;
inline constexpr uint32_t kBurstDwords = 240u;
constexpr uint32_t pkt_len(uint32_t n) { return 0x62100000u | (n & 0xFFFFFu); }

// --- 3D engine registers (Volari V3/V3XT/V5/V8, shared SiS 315/XG40 register space) ---
inline constexpr uint32_t kVtxMask     = 0x8AACu;
inline constexpr uint32_t kVtxSlot0    = 0x8AB0u;
inline constexpr uint32_t kVtxSlot1    = 0x8AB4u;
inline constexpr uint32_t kVtx8adc     = 0x8ADCu;
inline constexpr uint32_t kVtxStride   = 0x8AE0u;
inline constexpr uint32_t kPrim        = 0x8AE8u;
inline constexpr uint32_t kEnable0     = 0x8B00u;
inline constexpr uint32_t kEnable1     = 0x8B04u;
inline constexpr uint32_t kZSet        = 0x8B08u;
inline constexpr uint32_t kZMask       = 0x8B0Cu;
inline constexpr uint32_t kZAddr       = 0x8B14u;
inline constexpr uint32_t kAlpha       = 0x8B18u;
inline constexpr uint32_t kDstSet      = 0x8B20u;
inline constexpr uint32_t kDstMask     = 0x8B24u;
inline constexpr uint32_t kDstAddr     = 0x8B28u;
inline constexpr uint32_t kFog         = 0x8B3Cu;
inline constexpr uint32_t kStencil     = 0x8B50u;
inline constexpr uint32_t kStencilOp   = 0x8B54u;
inline constexpr uint32_t kBlend       = 0x8B5Cu;
inline constexpr uint32_t kBlendColor  = 0x8B60u;
inline constexpr uint32_t kClipY       = 0x8B64u;
inline constexpr uint32_t kClipX       = 0x8B68u;
inline constexpr uint32_t kTexEnvColor = 0x8D30u;
inline constexpr uint32_t kEndList     = 0x8D60u;

constexpr uint32_t tex_stage(uint32_t s) { return 0x8BA0u + 0x60u * s; }
constexpr uint32_t comb_color(uint32_t s) { return 0x8D34u + 4u * s; }
constexpr uint32_t comb_alpha(uint32_t s) { return 0x8D44u + 4u * s; }

// Texture stage offsets
inline constexpr uint32_t kTexCtl      = 0x00u;
inline constexpr uint32_t kTexFilter   = 0x04u;
inline constexpr uint32_t kTexSize     = 0x08u;
inline constexpr uint32_t kTex0c       = 0x0Cu;
inline constexpr uint32_t kTex10       = 0x10u;
inline constexpr uint32_t kTexBorder   = 0x14u;
constexpr uint32_t tex_level(uint32_t l) { return 0x18u + 4u * l; }
constexpr uint32_t tex_pitch(uint32_t l) { return 0x48u + 4u * (l / 2u); }
inline constexpr uint32_t kTexLevels   = 12u;
inline constexpr uint32_t kTexStages   = 2u;
inline constexpr uint32_t kMaxTex      = 2048u;
inline constexpr uint32_t kMaxTarget   = 2048u;

// Enable bits
inline constexpr uint32_t kEn0Base      = 0x000000A0u;
inline constexpr uint32_t kEn0Blend     = 1u << 1;
inline constexpr uint32_t kEn0Fog       = 1u << 3;
inline constexpr uint32_t kEn0TexA      = 1u << 9;
inline constexpr uint32_t kEn0TexB      = 1u << 10;
inline constexpr uint32_t kEn0AlphaTest = 1u << 17;
inline constexpr uint32_t kEn0ZTest     = 1u << 19;
inline constexpr uint32_t kEn0ZWrite    = 1u << 20;
inline constexpr uint32_t kEn0Stencil   = 1u << 22;
constexpr uint32_t en0_stages(uint32_t n) { return n << 12; }

inline constexpr uint32_t kEn1Base      = 0x02592140u;
inline constexpr uint32_t kEn1Clear     = 0x00596140u;
inline constexpr uint32_t kEn1ZMask     = 1u << 11;
inline constexpr uint32_t kEn1CMask     = 1u << 14;
inline constexpr uint32_t kEn1Texture   = 1u << 17;
inline constexpr uint32_t kEn1Specular  = 1u << 18;
inline constexpr uint32_t kCc8b04       = 0x00208000u;
inline constexpr uint32_t kCc8b00       = 0x40200040u;
inline constexpr uint32_t kCc8b00Count  = 8u;
inline constexpr uint32_t kEndListCount = 4u;

inline constexpr uint32_t kZSetBase     = 0xF0000000u;
inline constexpr uint32_t kZFmtZ16      = 0x00u;
inline constexpr uint32_t kZFmtZ24S8    = 0x0Bu;
inline constexpr uint32_t kPrimTris     = 0x41B04088u;
inline constexpr uint32_t kPrimClear    = 0x300000A8u;

enum : uint32_t { kVcX = 0, kVcY = 1, kVcZ = 2, kVcRhw = 3, kVcDiffuse = 6, kVcSpecular = 7, kVcS0 = 8, kVcT0 = 9 };

inline constexpr uint32_t kTexA1R5G5B5  = 0x62u;
inline constexpr uint32_t kTexA4R4G4B4  = 0x63u;
inline constexpr uint32_t kTexA8R8G8B8  = 0x73u;
inline constexpr uint32_t kTexDxt1      = 0x19u;
inline constexpr uint32_t kTexDxt3      = 0x1Au;
inline constexpr uint32_t kTexDxt5      = 0x1Bu;

inline constexpr uint32_t kWrapRepeat   = 0x01u;
inline constexpr uint32_t kWrapMirror   = 0x04u;
inline constexpr uint32_t kWrapClamp    = 0x10u;
inline constexpr uint32_t kWrapBorder   = 0x44u;

inline constexpr uint32_t kFiltMinLin   = 1u << 15;
inline constexpr uint32_t kFiltMipNear  = 1u << 16;
inline constexpr uint32_t kFiltMipLin   = 1u << 17;
inline constexpr uint32_t kFiltMagLin   = 1u << 18;

// Combiner argument & word encoders
enum : uint32_t { kCsHalf = 0, kCsOne = 1, kCsConst = 2, kCsPrimary = 3, kCsSpecular = 4, kCsPrevious = 5, kCsTex0 = 6 };
constexpr uint32_t carg(uint32_t src, uint32_t op) { return (src << 2) | op; }
constexpr uint32_t aarg(uint32_t src, bool inv) { return (src << 1) | (inv ? 1u : 0u); }
inline constexpr uint32_t kCZero = carg(kCsOne, 1), kCOne = carg(kCsOne, 0);
inline constexpr uint32_t kAZero = aarg(kCsOne, true), kAOne = aarg(kCsOne, false);
constexpr uint32_t comb_cword(uint32_t a, uint32_t b, uint32_t c, uint32_t d, bool sub, uint32_t scale, bool dot3) {
    return (a << 26) | (b << 20) | (c << 14) | (d << 8) | (scale << 3) | (dot3 ? 3u : sub ? 1u : 0u);
}
constexpr uint32_t comb_aword(uint32_t a, uint32_t b, uint32_t c, uint32_t d, bool sub, uint32_t scale) {
    return (a << 27) | (b << 22) | (c << 17) | (d << 12) | (scale << 3) | (sub ? 1u : 0u);
}

inline uint32_t tex_pitch_code(uint32_t pitch) {
    uint32_t e = pitch ? static_cast<uint32_t>(__builtin_ctz(pitch)) : 0u;
    if (e > 15u) e = 15u;
    return (e << 9) | ((pitch >> e) & 0x1FFu);
}

constexpr uint32_t clip_range(uint32_t lo, uint32_t hi) { return (lo << 13) | hi; }

inline uint32_t z_e7m17(float z) {
    if (!(z > 0.0f)) return 0u;
    if (z >= 1.0f) return 64u << 17;
    uint32_t b;
    __builtin_memcpy(&b, &z, 4);
    const int32_t e = static_cast<int32_t>((b >> 23) & 0xFFu) - 127 + 64;
    return e <= 0 ? 0u : (static_cast<uint32_t>(e) << 17) | ((b & 0x7FFFFFu) >> 6);
}

inline float e7m17_z(uint32_t w) {
    w &= 0xFFFFFFu;
    const uint32_t e = w >> 17;
    if (!e) return 0.0f;
    const uint32_t b = ((e - 64u + 127u) << 23) | ((w & 0x1FFFFu) << 6);
    float z;
    __builtin_memcpy(&z, &b, 4);
    return z;
}

} // namespace fb::volari
