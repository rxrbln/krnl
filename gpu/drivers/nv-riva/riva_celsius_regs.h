// NVIDIA GeForce 256, GeForce2 and GeForce4 MX (NV10, NV11, NV15, NV17, NV18): the celsius 3D class and the PGRAPH
// state it needs (rnndb nv10_3d.xml, nouveau gr nv10.c, nouveau_vieux nv10_*)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/nv-riva/riva_tcl_regs.h"

namespace fb::riva::cv {

using namespace tcl;

// Classes: NV10, NV11/NV15, NV17/NV18 (nouveau gr nv10.c:1212, nv15.c:50, nv17.c:50)
constexpr uint32_t kClsCelsius10 = 0x0056, kClsCelsius15 = 0x0096, kClsCelsius17 = 0x0099;

// PGRAPH of NV1x (nouveau nv10_gr_init, nv10_gr_load_pipe)
constexpr uint32_t kGrDebug4 = 0x400090, kGrCtxSwitch = 0x40014c, kGrCtxUser = 0x400148, kGrSurface = 0x400710, kGrState = 0x400714;
constexpr uint32_t kGrFfintfcSt2 = 0x400764, kGrXfmode0 = 0x400f40, kGrXfmode1 = 0x400f44;
constexpr uint32_t kGrPipeAddress = 0x400f50, kGrPipeData = 0x400f54;

// Methods (nv10_3d.xml); the nv10tcl-base group is tcl's
constexpr uint32_t kNotify = 0x104, kFlipSetRead = 0x120, kDmaNotify = 0x180, kDmaVtxbuf = 0x18c;
constexpr uint32_t kUnk01ac = 0x1ac, kUnk0258 = 0x258;                           // NV17 (nv10_3d.xml:451-454)
constexpr uint32_t kColorMaterial = 0x298, kColorMaskEnable = 0x2bc;             // :280, :457
constexpr uint32_t kVertexWeightEnable = 0x328, kDepthRangeFar = 0x398, kNormalizeEnable = 0x3a4;
constexpr uint32_t kSeparateSpecular = 0x3b8, kEnabledLights = 0x3bc, kTexGenMode = 0x3c0, kTexMatrixEnable = 0x3e0;
constexpr uint32_t kViewMatrixEnable = 0x3e8, kPointSize = 0x3ec, kUnk03f0 = 0x3f0, kProvokingVertex = 0x3f4;
constexpr uint32_t kModelview0 = 0x400, kProjection = 0x500, kFogCoeff = 0x680, kViewportTranslate = 0x6e8;
constexpr uint32_t kVtxPos4f = 0xc18, kVtxCol4i = 0xc6c, kVtxCol23i = 0xc8c, kVtxFog1f = 0xce0, kEdgeflagEnable = 0xcec;
constexpr uint32_t kLogicOpEnable = 0xd40, kLogicOp = 0xd44;                     // NV15 and later (nv10_3d.xml:473-475)
constexpr uint32_t kUnk0d84 = 0xd84, kBeginEnd = 0xdfc, kPolyModeBack = 0x390, kModelview1 = 0x440;

constexpr uint32_t vtx_tex4f(uint32_t u) { return 0xca0 + 0x28 * u; }
constexpr uint32_t tex_offset(uint32_t u) { return 0x218 + 4 * u; }
constexpr uint32_t tex_format(uint32_t u) { return 0x220 + 4 * u; }
constexpr uint32_t tex_enable(uint32_t u) { return 0x228 + 4 * u; }
constexpr uint32_t tex_filter(uint32_t u) { return 0x248 + 4 * u; }
constexpr uint32_t tex_npot_pitch(uint32_t u) { return 0x230 + 4 * u; } // pitch << 16
constexpr uint32_t tex_npot_size(uint32_t u) { return 0x240 + 4 * u; }  // width << 16 | height
constexpr uint32_t rc_in_alpha(uint32_t s) { return kRcInAlpha + 4 * s; }
constexpr uint32_t rc_in_rgb(uint32_t s) { return 0x268 + 4 * s; }
constexpr uint32_t rc_color(uint32_t i) { return 0x270 + 4 * i; } // CONSTANT_COLOR0 and 1 of both stages
constexpr uint32_t rc_out_alpha(uint32_t s) { return 0x278 + 4 * s; }
constexpr uint32_t rc_out_rgb(uint32_t s) { return 0x280 + 4 * s; }

// Method values
constexpr uint32_t kRtZ24S8 = 0x00;                         // nv10_rt_depth_format of NV10 - NV17
constexpr uint32_t kRtLog2WShift = 16, kRtLog2HShift = 24;  // swizzled targets, as surfaces 3D have them (nv4_3d.xml)
constexpr uint32_t kClipEnable = 0x08000800;                // VIEWPORT_CLIP left/right, top/bottom enables
constexpr uint32_t kViewProjection = 0x4, kViewModelview0 = 0x2;
constexpr uint32_t kFogCoordFog = 0;                        // nv10_fog_coord
// A window coordinate offset that nouveau_vieux takes from the viewport translation (nv10_state_fb.c:185)
constexpr float kWindowBias = 2048.0f;
// RC_OUT_RGB(1) OPERATION (bits 27-29): the second general combiner runs or passes (nouveau_vieux nv10_state_frag.c:390)
constexpr uint32_t kRcOpShift = 27, kRcOpTwo = 5, kRcOpOne = 3;

// TEX_FORMAT: DMA, the texel origins and the one level word nouveau_vieux writes (nv10_state_tex.c:181-185), MIPMAP
// with the levels up to MIPMAP_MAX_LOD of TEX_ENABLE
constexpr uint32_t kTfDma0 = 0x1, kTfOrigins = 0x50, kTfLevel1 = 0x1000, kTfMipmap = 0x8000;
constexpr uint32_t kTfFmtShift = 7, kTfLog2UShift = 16, kTfLog2VShift = 20, kTfWrapSShift = 24, kTfWrapTShift = 28;
// TEX_ENABLE levels of detail 4.8 and TEX_FILTER bias 5.8 fixed point: rnndb and nouveau_vieux (nv10_state_tex.c:206-221)
// have the whole levels at bits 14, 26 and 8, the fractions below them are kelvin's layout (UNVERIFIED)
constexpr uint32_t kTeEnable = 0x40000000, kTeMaxLodShift = 6, kTeMinLodShift = 18, kTeLodMask = 0xfff;
constexpr uint32_t kTfiBiasMask = 0x1fff, kTfiMinShift = 24, kTfiMagShift = 28;

// Rectangle formats of texel coordinates and rows (nv_3ddefs.xml nv10_tex_format); rows 64 byte aligned as nouveau_vieux
// has them (nouveau_surface.c:66)
constexpr uint32_t kTfA1R5G5B5Rect = 0x10, kTfR5G6B5Rect = 0x11, kTfA8R8G8B8Rect = 0x12, kRectPitchAlign = 64;

constexpr uint32_t kUnits = 2, kStages = 2;

} // namespace fb::riva::cv
