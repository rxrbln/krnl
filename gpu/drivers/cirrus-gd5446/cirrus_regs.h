// Cirrus Logic CL-GD543x / CL-GD5446 hardware register definitions (SR/GR/CRTC/PLL/BitBLT/Cursor)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// References: Linux drivers/gpu/drm/tiny/cirrus-qemu.c, drivers/video/fbdev/cirrusfb.c,
// and QEMU hw/display/cirrus_vga.c.

#pragma once

#include <stdint.h>

namespace fb::cirrus {

// Sequencer extended registers (0x3C4/0x3C5, unlocked via SR06 = 0x12)
inline constexpr uint8_t kSrUnlock         = 0x06u;
inline constexpr uint8_t kSrUnlockKey      = 0x12u;
inline constexpr uint8_t kSrExtMode        = 0x07u;
inline constexpr uint8_t kSrVclk0Num       = 0x0Bu;
inline constexpr uint8_t kSrVclk1Num       = 0x0Cu;
inline constexpr uint8_t kSrVclk2Num       = 0x0Du;
inline constexpr uint8_t kSrVclk3Num       = 0x0Eu;
inline constexpr uint8_t kSrDramCtrl       = 0x0Fu;
inline constexpr uint8_t kSrCursorX        = 0x10u; // Low 3 bits encoded in index bits [7:5]
inline constexpr uint8_t kSrCursorY        = 0x11u; // Low 3 bits encoded in index bits [7:5]
inline constexpr uint8_t kSrCursorAttr     = 0x12u;
inline constexpr uint8_t kSrCursorAddr     = 0x13u;
inline constexpr uint8_t kSrScratch3       = 0x15u; // Memory size code in QEMU/BIOS (3=2MB, 4=4MB)
inline constexpr uint8_t kSrPerfTuning     = 0x16u;
inline constexpr uint8_t kSrExtCtrl        = 0x17u;
inline constexpr uint8_t kSrVclk0Den       = 0x1Bu;
inline constexpr uint8_t kSrVclk1Den       = 0x1Cu;
inline constexpr uint8_t kSrVclk2Den       = 0x1Du;
inline constexpr uint8_t kSrVclk3Den       = 0x1Eu;
inline constexpr uint8_t kSrMclk           = 0x1Fu;

// SR07 Extended Sequencer Mode bits
inline constexpr uint8_t kSr07SvgaEnable   = 0x01u;
inline constexpr uint8_t kSr07LinearAddr   = 0x10u;
inline constexpr uint8_t kSr07Bpp8         = 0x00u;
inline constexpr uint8_t kSr07Bpp24        = 0x04u;
inline constexpr uint8_t kSr07Bpp16        = 0x06u;
inline constexpr uint8_t kSr07Bpp32        = 0x08u;

// SR12 Hardware Cursor Attributes
inline constexpr uint8_t kSr12CursorShow   = 0x01u;
inline constexpr uint8_t kSr12ExtraDac     = 0x02u; // Maps DAC 0x00/0x0F to cursor bg/fg colors
inline constexpr uint8_t kSr12Cursor64x64  = 0x04u; // 64x64 (cleared = 32x32)

// Hidden DAC register (0x3C6 after 4 consecutive reads of 0x3C6)
inline constexpr uint8_t kHdrBpp8          = 0x00u;
inline constexpr uint8_t kHdrBpp15         = 0xC0u;
inline constexpr uint8_t kHdrBpp16         = 0xC1u;
inline constexpr uint8_t kHdrBpp24_32      = 0xC5u;

// Extended CRTC registers (0x3D4/0x3D5)
inline constexpr uint8_t kCrExtDisplay     = 0x1Au; // H/V overflow bits
inline constexpr uint8_t kCrExtOverlay     = 0x1Bu; // Pitch bit 8 (bit 4), start addr [18:16]
inline constexpr uint8_t kCrExtOverlay2    = 0x1Du; // Start addr [19] (bit 7)
inline constexpr uint8_t kCrPartStatus     = 0x27u; // Chip ID in bits [7:2]

// Graphics Controller registers (0x3CE/0x3CF) including BitBLT engine (GR00..GR33)
inline constexpr uint8_t kGrBgColor0       = 0x00u; // Background color byte 0
inline constexpr uint8_t kGrFgColor0       = 0x01u; // Foreground color byte 0
inline constexpr uint8_t kGrMode           = 0x05u;
inline constexpr uint8_t kGrMisc           = 0x06u;
inline constexpr uint8_t kGrOffsetMode     = 0x0Bu; // Banking / extended writes control
inline constexpr uint8_t kGrBgColor1       = 0x10u; // Background color byte 1
inline constexpr uint8_t kGrFgColor1       = 0x11u; // Foreground color byte 1
inline constexpr uint8_t kGrBgColor2       = 0x12u; // Background color byte 2
inline constexpr uint8_t kGrFgColor2       = 0x13u; // Foreground color byte 2
inline constexpr uint8_t kGrBgColor3       = 0x14u; // Background color byte 3
inline constexpr uint8_t kGrFgColor3       = 0x15u; // Foreground color byte 3

inline constexpr uint8_t kGrBltWidthLo     = 0x20u; // Width in bytes - 1 (low)
inline constexpr uint8_t kGrBltWidthHi     = 0x21u; // Width in bytes - 1 (high)
inline constexpr uint8_t kGrBltHeightLo    = 0x22u; // Height in lines - 1 (low)
inline constexpr uint8_t kGrBltHeightHi    = 0x23u; // Height in lines - 1 (high)
inline constexpr uint8_t kGrBltDstPitchLo  = 0x24u; // Dest pitch in bytes (low)
inline constexpr uint8_t kGrBltDstPitchHi  = 0x25u; // Dest pitch in bytes (high)
inline constexpr uint8_t kGrBltSrcPitchLo  = 0x26u; // Src pitch in bytes (low)
inline constexpr uint8_t kGrBltSrcPitchHi  = 0x27u; // Src pitch in bytes (high)
inline constexpr uint8_t kGrBltDstAddr0    = 0x28u; // Dest address [7:0]
inline constexpr uint8_t kGrBltDstAddr1    = 0x29u; // Dest address [15:8]
inline constexpr uint8_t kGrBltDstAddr2    = 0x2Au; // Dest address [23:16]
inline constexpr uint8_t kGrBltSrcAddr0    = 0x2Cu; // Src address [7:0]
inline constexpr uint8_t kGrBltSrcAddr1    = 0x2Du; // Src address [15:8]
inline constexpr uint8_t kGrBltSrcAddr2    = 0x2Eu; // Src address [23:16]
inline constexpr uint8_t kGrBltWriteMask   = 0x2Fu; // BLT write mask / clip
inline constexpr uint8_t kGrBltMode        = 0x30u; // BLT mode
inline constexpr uint8_t kGrBltStatus      = 0x31u; // BLT start / status
inline constexpr uint8_t kGrBltRop         = 0x32u; // BLT ROP
inline constexpr uint8_t kGrBltModeExt     = 0x33u; // BLT mode extensions (5436/5446/5480)

// GR30 BLT Mode bits
inline constexpr uint8_t kBltModeBackwards     = 0x01u;
inline constexpr uint8_t kBltModeMemSysDst     = 0x02u;
inline constexpr uint8_t kBltModeMemSysSrc     = 0x04u;
inline constexpr uint8_t kBltModeTransp        = 0x08u;
inline constexpr uint8_t kBltModeWidth8        = 0x00u;
inline constexpr uint8_t kBltModeWidth16       = 0x10u;
inline constexpr uint8_t kBltModeWidth24       = 0x20u;
inline constexpr uint8_t kBltModeWidth32       = 0x30u;
inline constexpr uint8_t kBltModePatternCopy   = 0x40u;
inline constexpr uint8_t kBltModeColorExpand   = 0x80u;

// GR31 BLT Status / Start bits
inline constexpr uint8_t kBltStatusBusy        = 0x01u;
inline constexpr uint8_t kBltStatusStart       = 0x02u;
inline constexpr uint8_t kBltStatusReset       = 0x04u;
inline constexpr uint8_t kBltStatusFifoUsed    = 0x10u;
inline constexpr uint8_t kBltStatusAutoStart   = 0x80u;

// GR32 BLT ROP codes
inline constexpr uint8_t kBltRopSrc            = 0x0Du;

// GR33 BLT Mode Extension bits
inline constexpr uint8_t kBltExtDwordGran      = 0x01u;
inline constexpr uint8_t kBltExtColorExpInv    = 0x02u;
inline constexpr uint8_t kBltExtSolidFill      = 0x04u;

// Limits & cursor geometry
inline constexpr uint32_t kMaxPitch            = 0x1FFu << 3; // 4088 bytes
inline constexpr uint32_t kCursorRegionBytes   = 16u << 10;   // Top 16 KiB of VRAM
inline constexpr uint32_t kCursorDim           = 64u;
inline constexpr uint32_t kCursorRowBytes      = 16u;         // 8B plane0 + 8B plane1
inline constexpr uint32_t kCursorBitmapBytes   = kCursorDim * kCursorRowBytes; // 1024 bytes
inline constexpr uintptr_t kLinearBltOffset    = 0x1000000u;  // BAR0 + 16 MiB CPU-to-video aperture

} // namespace fb::cirrus
