// ASPEED AST2000-AST2600 hardware register definitions (modeset, DPLL, DDC, ASTDP, HWC, 2D/CMDQ)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// References: Linux drivers/gpu/drm/ast (ast_reg.h, ast_drv.h, ast_mode.c, ast_cursor.c, ast_dp.c)
// and xf86-video-ast (ast_2dtool.h, ast_accel.c).

#pragma once

#include <stdint.h>

namespace fb::ast {

// BAR1 MMIO VGA register window: 0x380 + reg_off (so 0x3C0 lives at BAR1 + 0x3C0).
inline constexpr uintptr_t kIoMmOffset = 0x380u;
inline constexpr uintptr_t kIoMmVga3c0 = 0x3C0u;
inline constexpr uintptr_t kIoMmLength = 0x80u;
inline constexpr uintptr_t kMinMmioSize = 0x20000u;

// VGA register offsets relative to kIoMmVga3c0 (0x3C0)
inline constexpr uint16_t kVgaEnableReg = 0x03u; // 0x3C3 (0x43 relative to 0x380)
inline constexpr uint8_t  kVgaEnableBit = 0x01u;

// Extended CRTC registers (0x3D4 / 0x3D5, unlocked by CR80 = 0xA8)
inline constexpr uint8_t kCrKey         = 0x80u;
inline constexpr uint8_t kCrKeyPassword = 0xA8u;

inline constexpr uint8_t kCrScratch8C   = 0x8Cu;
inline constexpr uint8_t kCrScratch8D   = 0x8Du;
inline constexpr uint8_t kCrScratch8E   = 0x8Eu;
inline constexpr uint8_t kCrScratch91   = 0x91u;
inline constexpr uint8_t kCrScratch92   = 0x92u;
inline constexpr uint8_t kCrScratch93   = 0x93u;
inline constexpr uint8_t kCrScratch94   = 0x94u;
inline constexpr uint8_t kCrScratch95   = 0x95u;
inline constexpr uint8_t kCrScratch96   = 0x96u;
inline constexpr uint8_t kCrScratch97   = 0x97u;
inline constexpr uint8_t kCrVramRsrv    = 0x99u; // [1:0]: 0=0M, 1=1M, 2=2M, 3=4M reserved
inline constexpr uint8_t kCrMemAccess   = 0xA0u;
inline constexpr uint8_t kCrIoCtrl      = 0xA1u;
inline constexpr uint8_t kCrColorMode   = 0xA3u;
inline constexpr uint8_t kCr2dCtrl      = 0xA4u;
inline constexpr uint8_t kCrThdLow      = 0xA6u;
inline constexpr uint8_t kCrThdHigh     = 0xA7u;
inline constexpr uint8_t kCrGammaCtrl   = 0xA8u;
inline constexpr uint8_t kCrVramSize    = 0xAAu; // [1:0]: 0=8M, 1=16M, 2=32M, 3=64M
inline constexpr uint8_t kCrHExt1       = 0xACu;
inline constexpr uint8_t kCrHExt2       = 0xADu;
inline constexpr uint8_t kCrVExt        = 0xAEu;
inline constexpr uint8_t kCrStartHi     = 0xAFu;
inline constexpr uint8_t kCrOffsetHi    = 0xB0u;
inline constexpr uint8_t kCrSyncCtrl    = 0xB6u;
inline constexpr uint8_t kCrDdc         = 0xB7u;
inline constexpr uint8_t kCrDclk3       = 0xBBu;
inline constexpr uint8_t kCrDclk1       = 0xC0u;
inline constexpr uint8_t kCrDclk2       = 0xC1u;

// Hardware cursor CRTC registers
inline constexpr uint8_t kCrHwcXOff     = 0xC2u;
inline constexpr uint8_t kCrHwcYOff     = 0xC3u;
inline constexpr uint8_t kCrHwcXLo      = 0xC4u;
inline constexpr uint8_t kCrHwcXHi      = 0xC5u;
inline constexpr uint8_t kCrHwcYLo      = 0xC6u;
inline constexpr uint8_t kCrHwcYHi      = 0xC7u;
inline constexpr uint8_t kCrHwcAddr0    = 0xC8u; // [10:3]
inline constexpr uint8_t kCrHwcAddr1    = 0xC9u; // [18:11]
inline constexpr uint8_t kCrHwcAddr2    = 0xCAu; // [26:19]
inline constexpr uint8_t kCrHwcCtrl     = 0xCBu;

// Scratch / TX / ASTDP CRTC registers
inline constexpr uint8_t kCrSocScratch0 = 0xD0u;
inline constexpr uint8_t kCrSocScratch1 = 0xD1u;
inline constexpr uint8_t kCrDpEdidPtrM  = 0xD6u;
inline constexpr uint8_t kCrDpEdidStat  = 0xD7u;
inline constexpr uint8_t kCrDpEdidData0 = 0xD8u;
inline constexpr uint8_t kCrDpLinkStat  = 0xDCu;
inline constexpr uint8_t kCrDpHpdStat   = 0xDFu;
inline constexpr uint8_t kCrDpMisc0     = 0xE0u;
inline constexpr uint8_t kCrDpMisc1     = 0xE1u;
inline constexpr uint8_t kCrDpModeIdx   = 0xE2u;
inline constexpr uint8_t kCrDpCtrl      = 0xE3u;
inline constexpr uint8_t kCrDpEdidPtr   = 0xE4u;
inline constexpr uint8_t kCrDpEdidDone  = 0xE5u;
inline constexpr uint8_t kCrHsyncAdd4   = 0xFCu;

// Bitfields
inline constexpr uint8_t kCr8cMode8     = 0x10u;
inline constexpr uint8_t kCr8cMode15    = 0x20u;
inline constexpr uint8_t kCr8cMode16    = 0x30u;
inline constexpr uint8_t kCr8cMode32    = 0x40u;

inline constexpr uint8_t kCrA0Chain4    = 0x40u;
inline constexpr uint8_t kCrA0Linear    = 0x20u;
inline constexpr uint8_t kCrA0Segmented = 0x10u;

inline constexpr uint8_t kCrA1VgaIoDis  = 0x02u;
inline constexpr uint8_t kCrA1MmioEn    = 0x04u;

inline constexpr uint8_t kCrA3DvoEn     = 0x80u;
inline constexpr uint8_t kCrA3Bpp32     = 0x08u;
inline constexpr uint8_t kCrA3Bpp16     = 0x04u;
inline constexpr uint8_t kCrA3Bpp15     = 0x02u;
inline constexpr uint8_t kCrA3Bpp8      = 0x01u;

inline constexpr uint8_t kCrA4Eng2dEn   = 0x01u;
inline constexpr uint8_t kCrA4CmdqEn    = 0x02u;

inline constexpr uint8_t kCrA8GammaEn   = 0x02u;

inline constexpr uint8_t kCrCbHwc16bpp  = 0x01u; // ARGB4444
inline constexpr uint8_t kCrCbHwcEn     = 0x02u;

inline constexpr uint8_t kCrD0VramInitByBmc = 0x80u;
inline constexpr uint8_t kCrD0VramReady     = 0x40u;
inline constexpr uint8_t kCrD0Widescreen    = 0x01u;

inline constexpr uint8_t kCrD1McuExecuting  = 0x20u;
inline constexpr uint8_t kCrD1TxTypeMask    = 0x0Eu;
inline constexpr uint8_t kCrD1TxNone        = 0x00u;
inline constexpr uint8_t kCrD1TxIte66121    = 0x02u;
inline constexpr uint8_t kCrD1TxSil164      = 0x04u;
inline constexpr uint8_t kCrD1TxCh7003      = 0x06u;
inline constexpr uint8_t kCrD1TxDp501       = 0x08u;
inline constexpr uint8_t kCrD1TxAnx9807     = 0x0Au;
inline constexpr uint8_t kCrD1TxDp501Fw     = 0x0Cu;
inline constexpr uint8_t kCrD1TxAstDp       = 0x0Eu;
inline constexpr uint8_t kCrD1Wuxga         = 0x01u;

// ASTDP bitfields
inline constexpr uint8_t kCrD7EdidValid     = 0x01u;
inline constexpr uint8_t kCrDcLinkSuccess   = 0x01u;
inline constexpr uint8_t kCrDfHpd           = 0x01u;
inline constexpr uint8_t kCrDfVideoEn       = 0x10u;
inline constexpr uint8_t kCrE0Bpp24         = 0x20u;
inline constexpr uint8_t kCrE3VideoEn       = 0x01u;
inline constexpr uint8_t kCrE3PhySleep      = 0x10u;
inline constexpr uint8_t kCrE5EdidReadDone  = 0x01u;

// P-Bus to AHB Bridge (BAR1 + 0xF000 / 0x10000)
inline constexpr uint32_t kP2aProtect       = 0xF000u;
inline constexpr uint32_t kP2aProtectKey    = 0x01u;
inline constexpr uint32_t kP2aBase          = 0xF004u;
inline constexpr uint32_t kP2aBaseMask      = 0xFFFF0000u;
inline constexpr uint32_t kP2aWindow        = 0x10000u;
inline constexpr uint32_t kScu07c           = 0x1E6E207Cu;
inline constexpr uint32_t kScu07cBondMask   = 0x0000FF00u;

// Hardware Cursor layout in VRAM (top of VRAM, 8-byte aligned)
inline constexpr uint32_t kHwcWidth         = 64u;
inline constexpr uint32_t kHwcHeight        = 64u;
inline constexpr uint32_t kHwcPitch         = kHwcWidth * 2u; // ARGB4444
inline constexpr uint32_t kHwcSize          = kHwcHeight * kHwcPitch; // 8192 bytes
inline constexpr uint32_t kHwcSigSize       = 32u;
inline constexpr uint32_t kHwcSigChecksum   = 0x00u;
inline constexpr uint32_t kHwcSigSizeX      = 0x04u;
inline constexpr uint32_t kHwcSigSizeY      = 0x08u;
inline constexpr uint32_t kHwcSigX          = 0x0Cu;
inline constexpr uint32_t kHwcSigY          = 0x10u;
inline constexpr uint32_t kHwcSigHotX       = 0x14u;
inline constexpr uint32_t kHwcSigHotY       = 0x18u;

// 2D Engine / CMDQ MMIO registers (BAR1 + 0x8000..0x804C)
inline constexpr uint32_t k2dSrcBase        = 0x8000u; // [27:3] Source base address (8-byte aligned)
inline constexpr uint32_t k2dSrcPitch       = 0x8004u; // [14:0] Source pitch in bytes (8-byte aligned)
inline constexpr uint32_t k2dDstBase        = 0x8008u; // [27:3] Dest base address (8-byte aligned)
inline constexpr uint32_t k2dDstPitch       = 0x800Cu; // [14:0] Dest pitch in bytes | [27:16] Dest height
inline constexpr uint32_t k2dDstXy          = 0x8010u; // [27:16] Dest X | [11:0] Dest Y
inline constexpr uint32_t k2dSrcXy          = 0x8014u; // [27:16] Src X | [11:0] Src Y
inline constexpr uint32_t k2dRectXy         = 0x8018u; // [27:16] Width | [11:0] Height
inline constexpr uint32_t k2dFg             = 0x801Cu; // Foreground color
inline constexpr uint32_t k2dBg             = 0x8020u; // Background color
inline constexpr uint32_t k2dMono1          = 0x8024u; // Mono pattern low 32b
inline constexpr uint32_t k2dMono2          = 0x8028u; // Mono pattern high 32b
inline constexpr uint32_t k2dClip1          = 0x802Cu; // [27:16] Clip left | [11:0] Clip top
inline constexpr uint32_t k2dClip2          = 0x8030u; // [27:16] Clip right | [11:0] Clip bottom
inline constexpr uint32_t k2dCmd            = 0x803Cu; // 2D Command trigger register
inline constexpr uint32_t k2dCmdqBase       = 0x8044u; // CMDQ base / size / MMIO control
inline constexpr uint32_t k2dCmdqWrPtr      = 0x8048u; // CMDQ write pointer
inline constexpr uint32_t k2dCmdqRdPtr      = 0x804Cu; // CMDQ read pointer & 2D engine status

// 0x803C Command register bitfields
inline constexpr uint32_t kCmdBitblt        = 0x00000000u;
inline constexpr uint32_t kCmdLineDraw      = 0x00000001u;
inline constexpr uint32_t kCmdColorExp      = 0x00000002u;
inline constexpr uint32_t kCmdColor08       = 0x00000000u;
inline constexpr uint32_t kCmdColor16       = 0x00000010u;
inline constexpr uint32_t kCmdColor32       = 0x00000020u;
inline constexpr uint32_t kCmdPatFgColor    = 0x00000000u;
inline constexpr uint32_t kCmdRopShift      = 8u;
inline constexpr uint32_t kCmdRopPatCopy    = 0xF0u << kCmdRopShift;
inline constexpr uint32_t kCmdRopSrcCopy    = 0xCCu << kCmdRopShift;
inline constexpr uint32_t kCmdXDec          = 0x00010000u;
inline constexpr uint32_t kCmdYDec          = 0x00020000u;
inline constexpr uint32_t kCmdEnableClip    = 0x00040000u;

// 0x8044 CMDQ control / 0x804C status bits
inline constexpr uint32_t kCmdqMmioMode     = 0x04000000u; // Direct MMIO mode enable
inline constexpr uint32_t kCmdqSize256K     = 0x00000000u;
inline constexpr uint32_t kCmdqSize512K     = 0x10000000u;
inline constexpr uint32_t kCmdqSize1M       = 0x20000000u;
inline constexpr uint32_t kCmdqSize2M       = 0x30000000u;
inline constexpr uint32_t k2dStatusBusy     = 0x80000000u;
inline constexpr uint32_t k2dCmdqBusy       = 0x40000000u;

// CMDQ single-register packet header: [31:28]=0x9 (single write), [23:16]=reg_off[7:0]
inline constexpr uint32_t kCmdqPktSingleHdr = 0x90000000u;
inline constexpr uint32_t k2dMaxDim         = 4095u;
inline constexpr uint32_t k2dMaxPitch       = 0x7FF8u;

} // namespace fb::ast
