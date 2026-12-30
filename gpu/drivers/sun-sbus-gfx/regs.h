// Sun SBus cg6 (GX/GXplus/TurboGX) and TCX (S24) register definitions
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Register layouts and bitfields follow Linux drivers/video/fbdev/cg6.c and tcx.c.

#pragma once

#include <stdint.h>

namespace fb::sun_sbus {

// Brooktree Bt458 RAMDAC (32-bit big-endian registers, 8-bit value in bits [31:24])
inline constexpr uint32_t kBtAddr     = 0x00u;
inline constexpr uint32_t kBtColorMap = 0x04u;
inline constexpr uint32_t kBtControl  = 0x08u;
inline constexpr uint32_t kBtCursor   = 0x0Cu;

// cg6 / TurboGX SBus aperture offsets
inline constexpr uint32_t kCg6BtOff   = 0x200000u;
inline constexpr uint32_t kCg6FhcOff  = 0x300000u;
inline constexpr uint32_t kCg6ThcOff  = 0x301000u;
inline constexpr uint32_t kCg6FbcOff  = 0x700000u;
inline constexpr uint32_t kCg6TecOff  = 0x701000u;
inline constexpr uint32_t kCg6RamOff  = 0x800000u;
inline constexpr uint32_t kCg6MinSize = 0x900000u;

// cg6 FHC (Frame Buffer Hardware Control) bits
inline constexpr uint32_t kFhcFbidShift  = 24u;
inline constexpr uint32_t kFhcRevShift   = 20u;
inline constexpr uint32_t kFhcFropDis    = 1u << 19;
inline constexpr uint32_t kFhcRowDis     = 1u << 18;
inline constexpr uint32_t kFhcSrcDis     = 1u << 17;
inline constexpr uint32_t kFhcDstDis     = 1u << 16;
inline constexpr uint32_t kFhcReset      = 1u << 15;
inline constexpr uint32_t kFhcResMask    = 3u << 11;
inline constexpr uint32_t kFhcRes1024    = 0u << 11;
inline constexpr uint32_t kFhcRes1152    = 1u << 11;
inline constexpr uint32_t kFhcRes1280    = 2u << 11;
inline constexpr uint32_t kFhcRes1600    = 3u << 11;
inline constexpr uint32_t kFhcCpuMask    = 3u << 9;
inline constexpr uint32_t kFhcCpuSparc   = 0u << 9;

// cg6 FBC (Frame Buffer Controller) register offsets
inline constexpr uint32_t kFbcMode       = 0x004u;
inline constexpr uint32_t kFbcClip       = 0x008u;
inline constexpr uint32_t kFbcStatus     = 0x010u;
inline constexpr uint32_t kFbcDraw       = 0x014u;
inline constexpr uint32_t kFbcBlit       = 0x018u;
inline constexpr uint32_t kFbcFont       = 0x01Cu;
inline constexpr uint32_t kFbcX0         = 0x080u;
inline constexpr uint32_t kFbcY0         = 0x084u;
inline constexpr uint32_t kFbcX1         = 0x090u;
inline constexpr uint32_t kFbcY1         = 0x094u;
inline constexpr uint32_t kFbcX2         = 0x0A0u;
inline constexpr uint32_t kFbcY2         = 0x0A4u;
inline constexpr uint32_t kFbcX3         = 0x0B0u;
inline constexpr uint32_t kFbcY3         = 0x0B4u;
inline constexpr uint32_t kFbcOffX       = 0x0C0u;
inline constexpr uint32_t kFbcOffY       = 0x0C4u;
inline constexpr uint32_t kFbcIncX       = 0x0D0u;
inline constexpr uint32_t kFbcIncY       = 0x0D4u;
inline constexpr uint32_t kFbcClipMinX   = 0x0E0u;
inline constexpr uint32_t kFbcClipMinY   = 0x0E4u;
inline constexpr uint32_t kFbcClipMaxX   = 0x0F0u;
inline constexpr uint32_t kFbcClipMaxY   = 0x0F4u;
inline constexpr uint32_t kFbcFg         = 0x100u;
inline constexpr uint32_t kFbcBg         = 0x104u;
inline constexpr uint32_t kFbcAlu        = 0x108u;
inline constexpr uint32_t kFbcPm         = 0x10Cu;
inline constexpr uint32_t kFbcPixelM     = 0x110u;
inline constexpr uint32_t kFbcARectX     = 0x900u;
inline constexpr uint32_t kFbcARectY     = 0x904u;

// FBC mode & status bits
inline constexpr uint32_t kFbcStatBusy   = 0x10000000u;
inline constexpr uint32_t kFbcStatFull   = 0x20000000u;
inline constexpr uint32_t kFbcStatErr    = 0x80000000u;

inline constexpr uint32_t kFbcBlitNoSrc  = 0x00100000u;
inline constexpr uint32_t kFbcBlitSrc    = 0x00200000u;
inline constexpr uint32_t kFbcBlitMask   = 0x00300000u;
inline constexpr uint32_t kFbcModeColor8 = 0x00020000u;
inline constexpr uint32_t kFbcModeColor1 = 0x00040000u;
inline constexpr uint32_t kFbcModeMask   = 0x00060000u;
inline constexpr uint32_t kFbcDrawRender = 0x00008000u;
inline constexpr uint32_t kFbcDrawMask   = 0x00018000u;
inline constexpr uint32_t kFbcBWrite0En  = 0x00002000u;
inline constexpr uint32_t kFbcBWrite0Msk = 0x00006000u;
inline constexpr uint32_t kFbcBWrite1Dis = 0x00001000u;
inline constexpr uint32_t kFbcBWrite1Msk = 0x00001800u;
inline constexpr uint32_t kFbcBRead0     = 0x00000200u;
inline constexpr uint32_t kFbcBReadMask  = 0x00000600u;
inline constexpr uint32_t kFbcBDisp0     = 0x00000080u;
inline constexpr uint32_t kFbcBDispMask  = 0x00000180u;

// FBC ALU presets (Linux cg6.c)
inline constexpr uint32_t kFbcAluFill    = 0xEA80FF00u; // solid FG fill
inline constexpr uint32_t kFbcAluCopy    = 0xE880CCCCu; // screen-to-screen copy
inline constexpr uint32_t kFbcAluFont    = 0xE880FC30u; // 1bpp color expand (1->FG, 0->BG)

// TEC (Transform Engine and Cursor) offsets
inline constexpr uint32_t kTecMatrix     = 0x000u;
inline constexpr uint32_t kTecClip       = 0x004u;
inline constexpr uint32_t kTecVdc        = 0x008u;

// THC (Timing & Hardware Cursor) shared offsets (cg6 & TCX)
inline constexpr uint32_t kThcRev        = 0x000u;
inline constexpr uint32_t kThcHs         = 0x800u;
inline constexpr uint32_t kThcHsdvs      = 0x804u;
inline constexpr uint32_t kThcHd         = 0x808u;
inline constexpr uint32_t kThcVs         = 0x80Cu;
inline constexpr uint32_t kThcVd         = 0x810u;
inline constexpr uint32_t kThcRefresh    = 0x814u;
inline constexpr uint32_t kThcMisc       = 0x818u;
inline constexpr uint32_t kThcCursXy     = 0x8FCu;
inline constexpr uint32_t kThcCursMask   = 0x900u; // 32 x u32 (32x32 1-bit enable mask)
inline constexpr uint32_t kThcCursBits   = 0x980u; // 32 x u32 (32x32 1-bit color select)

inline constexpr uint32_t kThcMiscVSyncDis = 1u << 25;
inline constexpr uint32_t kThcMiscHSyncDis = 1u << 24;
inline constexpr uint32_t kThcMiscVideo    = 1u << 10;
inline constexpr uint32_t kThcCursOff      = ((65536u - 32u) << 16) | (65536u - 32u);

// TCX SBus default contiguous aperture offsets (SPARCstation 4/5 & QEMU sun4m)
inline constexpr uint32_t kTcxBtOff      = 0x00200000u;
inline constexpr uint32_t kTcxThcOff     = 0x00301000u;
inline constexpr uint32_t kTcxTecOff     = 0x00700000u;
inline constexpr uint32_t kTcxDfb8Off    = 0x00800000u;
inline constexpr uint32_t kTcxDfb24Off   = 0x02000000u;
inline constexpr uint32_t kTcxCPlaneOff  = 0x0A000000u;

// TCX CPlane mode bits (bits [25:24])
inline constexpr uint32_t kTcxCPlane8Bit  = 0x00000000u; // 8-bit indexed via Bt458 palette
inline constexpr uint32_t kTcxCPlane24Bit = 0x02000000u; // 24-bit raw BGR truecolor

} // namespace fb::sun_sbus
