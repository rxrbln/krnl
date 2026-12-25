// NVIDIA RIVA TNT to GeForce4 (NV04-NV2x): registers, instance memory layout, object classes and methods
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/nv-common/nv04_chan.h"

namespace fb::riva {

using namespace nv04; // channel 0, its push buffer and the 2D objects

// BAR0 units
constexpr uint32_t kPfbBoot0 = 0x100000, kPfbCfg0 = 0x100200, kPfbCfg1 = 0x100204, kPfbTile = 0x100240;
// Tile regions (nouveau fb nv10/nv20, gr nv10/nv20): 16 bytes apart, Z compression 4 apart
constexpr uint32_t kPfbZcomp = 0x100300;
constexpr uint32_t kGrTile10 = 0x400b00, kGrTile20 = 0x400900, kGrZcomp20 = 0x400980; // PGRAPH copies (nv_tile.h)
constexpr uint32_t kGrRdiIndex = 0x400750, kGrRdiData = 0x400754;
constexpr uint32_t kTileValid10 = 0x80000000u, kTileValid20 = 1, kTileComp20 = 2, kTileRegions = 8;
constexpr uint32_t kPfbZcompTags = 0x100320; // the last tag of Z compression (nouveau nv20_fb_tags)
// Z compression word: NV20 enable, Z24S8 and the first tag; NV25 Z16 or Z24S8 and the first tag
constexpr uint32_t kZcompEnable20 = 0x80000000u, kZcompZ24s8_20 = 0x04000000, kZcompZ16_25 = 0x00100000, kZcompZ24s8_25 = 0x00200000;
constexpr uint32_t kZetaZ16 = 1, kZetaZ24s8 = 2; // tile_touch of depth buffers, as nouveau's tile flags 16BPP and 32BPP
constexpr uint32_t kTilingRegion = 1; // ColorSurf::tiling of buffers that take a tile region
constexpr uint32_t kPush1Dma = 0x100;
constexpr uint32_t kFetch32 = 0x00010018; // 32 byte fetches, one at a time: longer ones read ahead of PUT

// PGRAPH
constexpr uint32_t kGrCtxCtl04 = 0x400170, kGrCtxCtl10 = 0x400144;

// Objects: handle kHandle + index, at kObjBase + 16 * index
enum Obj : uint32_t { kObjVram, kObjSurf2d, kObjRop, kObjPattern, kObjClip, kObjBlit, kObjGdi, kObjSurf3d, kObjTri, kObjTcl, kObjPush, kObjCount };
constexpr uint32_t kHandle = 0x80000010;
constexpr uint32_t kCtxGraph = 0x00010000;   // RAMHT context word: PGRAPH
constexpr uint32_t kObjFlags2d = 0x01008000; // valid, operation ROP_AND

// Classes
constexpr uint32_t kClsSurf3d04 = 0x53, kClsSurf3d10 = 0x93, kClsTri04 = 0x55, kClsTri10 = 0x95;

// The triangle class of NV04 and NV05 on subchannel 7, NV1x celsius, NV2x kelvin
constexpr uint32_t kScTri = kSc3d, kScTcl = kSc3d;

// 3D surface
constexpr uint32_t kS3DmaColor = 0x184, kS3DmaZeta = 0x188, kS3Format = 0x300, kS3Pitch = 0x308, kS3OffColor = 0x30c, kS3OffZeta = 0x310;
constexpr uint32_t kS3TypePitch = 0x100, kS3TypeSwizzle = 0x200;
constexpr uint32_t kS3X1R5G5B5 = 2, kS3R5G6B5 = 3, kS3X8R8G8B8 = 5, kS3A8R8G8B8 = 8;

// Multitexture triangle (DX6)
constexpr uint32_t kTriDmaA = 0x184, kTriDmaB = 0x188, kTriSurfaces = 0x18c;
constexpr uint32_t tri_offset(uint32_t u) { return 0x308 + 4 * u; }
constexpr uint32_t tri_format(uint32_t u) { return 0x310 + 4 * u; }
constexpr uint32_t tri_filter(uint32_t u) { return 0x318 + 4 * u; }
constexpr uint32_t tri_combine_a(uint32_t u) { return 0x320 + 12 * u; }
constexpr uint32_t tri_combine_c(uint32_t u) { return 0x324 + 12 * u; }
constexpr uint32_t kTriFactor = 0x334, kTriBlend = 0x338, kTriCtrl0 = 0x33c, kTriCtrl1 = 0x340, kTriCtrl2 = 0x344, kTriFog = 0x348;
constexpr uint32_t kTriVertex = 0x400, kTriVertexWords = 10, kTriSlots = 8, kTriDraw = 0x540;
constexpr uint32_t tri_vertex(uint32_t slot) { return kTriVertex + slot * kTriVertexWords * 4; }

// Texture format word
constexpr uint32_t kTfDmaA = 0x1, kTfOriginCorner = 0xa0; // zero and first order hold at texel corners
constexpr uint32_t kTfY8 = 0x100, kTfA1R5G5B5 = 0x200, kTfX1R5G5B5 = 0x300, kTfA4R4G4B4 = 0x400, kTfR5G6B5 = 0x500, kTfA8R8G8B8 = 0x600, kTfX8R8G8B8 = 0x700;
constexpr uint32_t kTfLevelsShift = 12, kTfLog2UShift = 16, kTfLog2VShift = 20, kTfWrapUShift = 24, kTfWrapVShift = 28;
constexpr uint32_t kWrapRepeat = 1, kWrapMirror = 2, kWrapClamp = 3;
// Filter word: kernel size bits, LOD bias in 1/8 (signed), minification and magnification filters
constexpr uint32_t kTfiBase = 0x1010, kTfiBiasShift = 16, kTfiMinShift = 24, kTfiMagShift = 28;
constexpr uint32_t kFilterNearest = 1, kFilterLinear = 2; // +2 nearest mip, +4 linear mip (min only)

// Combiners: out = map(in0 * in1 + in2 * in3), each input 8 bits: inverse, alpha replicate (colour), source << 2
constexpr uint32_t kCbInverse = 0x1, kCbAlpha = 0x2;
constexpr uint32_t kCbZero = 1, kCbConstant = 2, kCbPrimary = 3, kCbPrevious = 4, kCbTexture0 = 5, kCbTexture1 = 6;
constexpr uint32_t kCbMapIdentity = 0x20000000, kCbMapScale2 = 0x40000000, kCbMapScale4 = 0x60000000, kCbMapBias = 0x80000000, kCbMapBiasScale2 = 0xe0000000;

// Blend word
constexpr uint32_t kBlMaskMsb = 0x20, kBlGouraud = 0x80, kBlPerspective = 0x100, kBlSpecular = 0x1000, kBlFog = 0x10000, kBlEnable = 0x100000;
constexpr uint32_t kBlSrcShift = 24, kBlDstShift = 28;

// Control words
constexpr uint32_t kC0AlphaFuncShift = 8, kC0AlphaEnable = 0x1000, kC0OriginCorner = 0x2000, kC0ZEnable = 0x4000, kC0ZFuncShift = 16;
constexpr uint32_t kC0CullNone = 0x100000, kC0Dither = 0x400000, kC0ZWrite = 0x1000000, kC0StencilWrite = 0x2000000;
constexpr uint32_t kC0AlphaWrite = 0x4000000, kC0RedWrite = 0x8000000, kC0GreenWrite = 0x10000000, kC0BlueWrite = 0x20000000, kC0ZFixed = 0x40000000;
constexpr uint32_t kC1StencilEnable = 0x1;

// Limits
constexpr uint32_t kMaxTexLog2 = 11, kMaxLevels = 12, kTexAlign = 128, kMaxCoord = 4095;
constexpr uint32_t kMaxTex3dLog2 = 9; // kelvin 3D textures, as nv30_screen.c gives NV3x (UNVERIFIED)
constexpr uint32_t kPushBytes = 32u << 10;

constexpr uint32_t kScratchBytes = 4096, kCursorBytes = 16u << 10;

} // namespace fb::riva
