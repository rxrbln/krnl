// NVIDIA celsius (NV1x) and kelvin (NV2x) 3D classes: the methods of rnndb's shared group nv10tcl-base
// (nv10_3d.xml:49-148), the GL enum values both take and the register combiner words (nv_3ddefs.xml:241-343)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace fb::riva::tcl {

// Methods
constexpr uint32_t kDmaTex0 = 0x184, kDmaTex1 = 0x188, kDmaColor = 0x194, kDmaZeta = 0x198;
constexpr uint32_t kRtHoriz = 0x200, kRtVert = 0x204, kRtFormat = 0x208, kRtPitch = 0x20c, kColorOffset = 0x210, kZetaOffset = 0x214;
constexpr uint32_t kRcInAlpha = 0x260, kRcFinal0 = 0x288, kRcFinal1 = 0x28c, kUnk290 = 0x290, kLightModel = 0x294;
constexpr uint32_t kFogMode = 0x29c, kFogCoord = 0x2a0, kFogEnable = 0x2a4, kFogColor = 0x2a8;
constexpr uint32_t kClipMode = 0x2b4, kClipHoriz = 0x2c0, kClipVert = 0x2e0, kClipWindows = 8;
constexpr uint32_t kAlphaFuncEnable = 0x300, kBlendEnable = 0x304, kCullEnable = 0x308, kDepthTestEnable = 0x30c, kDitherEnable = 0x310;
constexpr uint32_t kLightingEnable = 0x314, kPointParamsEnable = 0x318, kPointSmoothEnable = 0x31c, kLineSmoothEnable = 0x320;
constexpr uint32_t kPolySmoothEnable = 0x324, kStencilEnable = 0x32c, kPolyOffsetPointEnable = 0x330;
constexpr uint32_t kAlphaFunc = 0x33c, kAlphaRef = 0x340, kBlendSrc = 0x344, kBlendDst = 0x348, kBlendColor = 0x34c, kBlendEquation = 0x350;
constexpr uint32_t kDepthFunc = 0x354, kColorMask = 0x358, kDepthWrite = 0x35c, kStencilMask = 0x360, kStencilFunc = 0x364;
constexpr uint32_t kStencilRef = 0x368, kStencilFuncMask = 0x36c, kStencilOpFail = 0x370, kStencilOpZfail = 0x374, kStencilOpZpass = 0x378;
constexpr uint32_t kShadeModel = 0x37c, kLineWidth = 0x380, kPolyOffsetFactor = 0x384, kPolyModeFront = 0x38c;
constexpr uint32_t kDepthRangeNear = 0x394, kCullFace = 0x39c, kFrontFace = 0x3a0;

// Method values
constexpr uint32_t kGlNever = 0x200;                                 // + PipeCompare
constexpr uint32_t kBeginStop = 0, kBeginTriangles = 5;              // nv10_begin_end
constexpr uint32_t kRtLinear = 0x100, kRtSwizzled = 0x200, kRtZ16 = 0x10;
constexpr uint32_t kRtR5G6B5 = 3, kRtX8R8G8B8 = 5, kRtA8R8G8B8 = 8;
constexpr uint32_t kFogLinear = 0x2601, kFogExp = 0x800;             // nv10_fog_mode
constexpr uint32_t kShadeSmooth = 0x1d01, kPolyFill = 0x1b02, kCullBack = 0x405, kFrontCcw = 0x901;
constexpr uint32_t kLogicClear = 0x1500, kLogicCopy = 0x1503, kStencilKeep = 0x1e00, kBlendAdd = 0x8006;
constexpr uint32_t kBlendEqs[5] = {0x8006, 0x800a, 0x800b, 0x8007, 0x8008}; // PipeBlendEq order
constexpr uint32_t kStencilOps[8] = {0x1e00, 0, 0x1e01, 0x1e02, 0x1e03, 0x150a, 0x8507, 0x8508};

// Texture words both classes share: nv10_tex_format, nv4_tex_wrap, nv4_tex_min_filter
constexpr uint32_t kTfA1R5G5B5 = 0x02, kTfA4R4G4B4 = 0x04, kTfR5G6B5 = 0x05, kTfA8R8G8B8 = 0x06, kTfX8R8G8B8 = 0x07;
constexpr uint32_t kWrapRepeat = 1, kWrapMirror = 2, kWrapEdge = 3, kWrapBorder = 4, kWrapClampGl = 5;
constexpr uint32_t kFilterNearest = 1, kFilterLinear = 2; // + 2 nearest level, + 4 between levels (minification)

// Register combiners: one input byte is source | usage | mapping
constexpr uint32_t kRcZero = 0x0, kRcConst0 = 0x1, kRcConst1 = 0x2, kRcFog = 0x3, kRcPrimary = 0x4, kRcSecondary = 0x5, kRcTexture0 = 0x8;
constexpr uint32_t kRcSpare0 = 0xc, kRcSpare1 = 0xd, kRcSpare0PlusSecondary = 0xe;
constexpr uint32_t kRcAlpha = 0x10; // RGB portion: alpha replicated; alpha portion: alpha, else blue
constexpr uint32_t kRcIdentity = 0x00, kRcInvert = 0x20, kRcExpand = 0x40, kRcExpandNegate = 0x60;
constexpr uint32_t kRcShiftA = 24, kRcShiftB = 16, kRcShiftC = 8, kRcShiftD = 0;
constexpr uint32_t kRcOutCdShift = 0, kRcOutAbShift = 4, kRcOutSumShift = 8;
constexpr uint32_t kRcCdDot = 0x1000, kRcAbDot = 0x2000, kRcMux = 0x4000, kRcBias = 0x8000, kRcScale2 = 0x10000, kRcScale4 = 0x20000;
constexpr uint32_t kRcFinalClampSum = 0x80; // spare0 + secondary clamped to [0, 1]

} // namespace fb::riva::tcl
