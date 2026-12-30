// Cirrus Logic CL-GD5464 / 5464BD / 5465 (Laguna3D): registers of the display, the BitBLT engine and the 3D engine
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// From the mesa-remeber notes docs/cl-gd5465/{KMS,2D,3D}-NOTES.md: offsets in the MMIO BAR
// (BAR0 on 5464, BAR1 on 5464BD and 5465).

#pragma once

#include <stdint.h>

namespace fb::laguna {

constexpr uint16_t kPciVendCirrus = 0x1013, kDev5462 = 0x00d0, kDev5464 = 0x00d4, kDev5464Bd = 0x00d5, kDev5465 = 0x00d6;
constexpr uint32_t kMmioSize5464 = 0x8000, kMmioSize = 0xa000;

// Display: CRTC index n at n * 4, value in byte 0
constexpr uint32_t cr(uint32_t n) { return n * 4; }
constexpr uint32_t kMisc = 0x80, kSr0e = 0x84, kSr1e = 0x88, kBclk5464 = 0x8c;
constexpr uint32_t kPelMask = 0xa0, kPalRa = 0xa4, kPalWa = 0xa8, kPalData = 0xac, kPalState = 0xb0;
constexpr uint32_t kPalDacOff = 0x80, kPalCursor = 0x08;
constexpr uint32_t kFormat = 0xc0;
constexpr uint32_t kCurXy = 0xe0, kCurPreset = 0xe4, kCurCtl = 0xe6, kCurAddr = 0xe8;
constexpr uint32_t kDttc = 0xea;
constexpr uint32_t kRif = 0x200; // bits 2:0 memory MB - 1
constexpr uint32_t kDdcOut = 0x280, kDdcIn = 0x281, kDdcScl = 0x80, kDdcSda = 0x01;
constexpr uint32_t kBclk5465 = 0x2c0, kTileCtrl = 0x2c4; // 5465 only
constexpr uint32_t kVsc2 = 0x3f4, kVsc = 0x3fc, kVscNative = 1u << 28, kVscPost = 0x400;
constexpr uint32_t kCfgRev = 0x308; // mirror of the PCI revision

// BitBLT engine
constexpr uint32_t kStatus = 0x400, kControl = 0x402, kQfree = 0x404, kR405 = 0x405, kR406 = 0x406, kTile = 0x407;
constexpr uint32_t kCtlTile256 = 0x0800, kCtlRev2 = 0x0010, kCtlClear = 0x0500;
constexpr uint32_t kOp0Mrdram = 0x524, kOp1Mrdram = 0x544; // y << 16 | x in bytes
constexpr uint32_t kDrawDef = 0x584;                       // BLTDEF << 16 | DRAWDEF
constexpr uint32_t kDbdFill = 0x107000cc, kDbdCopy = 0x101000cc, kDbdBlitUp = 0x80000000, kDrawDef5ec = 0x2000;
constexpr uint32_t kBgColor = 0x5e4, kBitMask = 0x5e8, kR5ec = 0x5ec;
constexpr uint32_t kMbltextEx = 0x720; // h << 16 | w in bytes, starts the operation
constexpr uint32_t kQueueSlots = 25;   // the largest QFREE the vendor waits for

// 3D engine
constexpr uint32_t k3dParam = 0x4000, k3dCmd = 0x40fc, k3d4100 = 0x4100;
constexpr uint32_t kRender = 0x4104, kRtX = 0x4114, kBaseY = 0x4118, kTexCtl = 0x4120, kTexBase = 0x4124;
constexpr uint32_t kKeyLow = 0x4128, kKeyHigh = 0x412c, kFogColor = 0x4130, kDither = 0x4140;
constexpr uint32_t kClipX = 0x4160, kClipY = 0x4164, kClipMin = 0x4168, kClipOn = 0x80000000u;
constexpr uint32_t kBlendSrc = 0x40c4, kBlendDst = 0x40c8, kWidthStart = 0x401c;
constexpr uint32_t kTexLinBase = 0x4210, kTexLinOff = 0x4214, kTexLinear = 0x4240;
constexpr uint32_t kEngStatus = 0x4424, kEngClock = 0x4440, kPort = 0x4800;
constexpr uint32_t kEsRetrace = 0x0001, kEsPortBusy = 0x0040, kEsTexBusy = 0x02e0, kEsBusy = 0x0be0, kEsFlip = 0x0100;
constexpr uint32_t kEsDlStopped = 0x1000;
constexpr uint32_t kRegLast = 0x41fc; // last register of the 0x18 port packets

// Render control (0x4104)
constexpr uint32_t kRcDepth8 = 1, kRcDepth16 = 2, kRcDepth32 = 4;
constexpr uint32_t kRcBlendIter = 0x9000, kRcBlendTex = 0x8800, kRcBlendConst = 0x8000, kRcFog = 0xb000, kRcBlendMask = 0xf800;
constexpr uint32_t kRcZShift = 20, kRcZWriteOff = 1u << 28, kRcZAlways = 1u << 29;
enum ZFunc : uint32_t { kZGequal = 0, kZGreater = 1, kZLequal = 2, kZLess = 3, kZNotequal = 4, kZEqual = 5 };

// Texture control (0x4120)
constexpr uint32_t kTcWShift = 0, kTcClampU = 0x8, kTcHShift = 4, kTcClampV = 0x80, kTcFmtShift = 8;
constexpr uint32_t kTcBilinear = 1u << 18, kTcEnable = 1u << 23;
enum TexFmt : uint32_t { kTfPal4 = 0, kTfPal8 = 2, kTf332 = 3, kTf565 = 4, kTf1555 = 5, kTf8888 = 6, kTf4444 = 0xc };
constexpr uint32_t kKeyBilinear = 0x03000000; // top byte of 0x412c with the bilinear filter

// Primitive headers of the port
constexpr uint32_t kPrimTriangle = 0x11000000, kPrimOpMask = 0xff000000, kPrimCount = 0x3f;
constexpr uint32_t kPrimGouraud = 1u << 12, kPrimZ = 1u << 13, kPrimSpecular = 1u << 14, kPrimPersp = 1u << 16;
constexpr uint32_t kPrimTexture = 1u << 17, kPrimModulate = 1u << 18, kPrimDither = 1u << 21, kPrimAlpha = 1u << 22, kPrimBlend = 1u << 23;
constexpr uint32_t kXBias = 0xffff, kXFlags = 0x20000000, kXRight = 0x80000000u;
constexpr uint32_t port_regs(uint32_t reg, uint32_t n) { return 0x18000000u | (reg - k3dParam) << 4 | n; } // n <= 15

// Triangle setup words after the header
enum TriWord : uint32_t { kTwX = 0, kTwY, kTwR, kTwG, kTwB, kTwSlope, kTwRows, kTwW0, kTwWm, kTwDwUp, kTwDwLo, kTwMain };

constexpr uint32_t kMaxCoord = 2048; // rows and pixels of a render target
constexpr uint32_t kMinTexLog2 = 4, kMaxTexLog2 = 9;

} // namespace fb::laguna
