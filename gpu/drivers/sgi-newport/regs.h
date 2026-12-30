// SGI Newport (NG1) Indy / Indigo2 hardware register definitions: REX3, DCB, VC2, XMAP9, CMAP, Bt445
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Register map and bitfields follow Linux include/video/newport.h and newport_con.c.

#pragma once

#include <stdint.h>

namespace fb::newport {

inline constexpr uint32_t kMmioSize = 0x2000u;

// REX3 register banks (offsets from Newport GIO64 MMIO base, typically 0x1f0f0000)
inline constexpr uint32_t kRexSet  = 0x0000u; // state writes (do not trigger execution)
inline constexpr uint32_t kRexGo   = 0x0800u; // shadow of kRexSet: writing triggers the command
inline constexpr uint32_t kRexCSet = 0x1300u; // configuration / status registers
inline constexpr uint32_t kRexCGo  = 0x1B00u; // configuration trigger shadow

// Offsets inside kRexSet / kRexGo
inline constexpr uint32_t kRegDrawMode1  = 0x0000u;
inline constexpr uint32_t kRegDrawMode0  = 0x0004u;
inline constexpr uint32_t kRegLsMode     = 0x0008u;
inline constexpr uint32_t kRegLsPattern  = 0x000Cu;
inline constexpr uint32_t kRegLsPatSave  = 0x0010u;
inline constexpr uint32_t kRegZPattern   = 0x0014u;
inline constexpr uint32_t kRegColorBack  = 0x0018u;
inline constexpr uint32_t kRegColorVram  = 0x001Cu;
inline constexpr uint32_t kRegAlphaRef   = 0x0020u;
inline constexpr uint32_t kRegSmask0X    = 0x0028u;
inline constexpr uint32_t kRegSmask0Y    = 0x002Cu;
inline constexpr uint32_t kRegXStart     = 0x0100u;
inline constexpr uint32_t kRegYStart     = 0x0104u;
inline constexpr uint32_t kRegXEnd       = 0x0108u;
inline constexpr uint32_t kRegYEnd       = 0x010Cu;
inline constexpr uint32_t kRegXSave      = 0x0110u;
inline constexpr uint32_t kRegXYMove     = 0x0114u;
inline constexpr uint32_t kRegXStartF    = 0x0138u;
inline constexpr uint32_t kRegYStartF    = 0x013Cu;
inline constexpr uint32_t kRegXEndF      = 0x0140u;
inline constexpr uint32_t kRegYEndF      = 0x0144u;
inline constexpr uint32_t kRegXStartI    = 0x0148u;
inline constexpr uint32_t kRegXEndF1     = 0x014Cu;
inline constexpr uint32_t kRegXYStartI   = 0x0150u;
inline constexpr uint32_t kRegXYEndI     = 0x0154u;
inline constexpr uint32_t kRegXStartEndI = 0x0158u;
inline constexpr uint32_t kRegColorRed   = 0x0200u;
inline constexpr uint32_t kRegColorAlpha = 0x0204u;
inline constexpr uint32_t kRegColorGrn   = 0x0208u;
inline constexpr uint32_t kRegColorBlue  = 0x020Cu;
inline constexpr uint32_t kRegSlopeRed   = 0x0210u;
inline constexpr uint32_t kRegSlopeAlpha = 0x0214u;
inline constexpr uint32_t kRegSlopeGrn   = 0x0218u;
inline constexpr uint32_t kRegSlopeBlue  = 0x021Cu;
inline constexpr uint32_t kRegWrMask     = 0x0220u;
inline constexpr uint32_t kRegColorI     = 0x0224u;
inline constexpr uint32_t kRegColorX     = 0x0228u;
inline constexpr uint32_t kRegSlopeRed1  = 0x022Cu;
inline constexpr uint32_t kRegHostRw0    = 0x0230u;
inline constexpr uint32_t kRegHostRw1    = 0x0234u;
inline constexpr uint32_t kRegDcbMode    = 0x0238u;
inline constexpr uint32_t kRegDcbData0   = 0x0240u;
inline constexpr uint32_t kRegDcbData1   = 0x0244u;

// Offsets inside kRexCSet / kRexCGo
inline constexpr uint32_t kCRegSmask1X   = 0x0000u;
inline constexpr uint32_t kCRegSmask1Y   = 0x0004u;
inline constexpr uint32_t kCRegSmask2X   = 0x0008u;
inline constexpr uint32_t kCRegSmask2Y   = 0x000Cu;
inline constexpr uint32_t kCRegSmask3X   = 0x0010u;
inline constexpr uint32_t kCRegSmask3Y   = 0x0014u;
inline constexpr uint32_t kCRegSmask4X   = 0x0018u;
inline constexpr uint32_t kCRegSmask4Y   = 0x001Cu;
inline constexpr uint32_t kCRegTopScan   = 0x0020u;
inline constexpr uint32_t kCRegXYWin     = 0x0024u;
inline constexpr uint32_t kCRegClipMode  = 0x0028u;
inline constexpr uint32_t kCRegConfig    = 0x0030u;
inline constexpr uint32_t kCRegStatus    = 0x0038u;
inline constexpr uint32_t kCRegUStatus   = 0x003Cu;
inline constexpr uint32_t kCRegDcbReset  = 0x0040u;

// DRAWMODE1 bits
inline constexpr uint32_t kDm1NoPlanes   = 0x00000000u;
inline constexpr uint32_t kDm1RgbPlanes  = 0x00000001u;
inline constexpr uint32_t kDm1RgbaPlanes = 0x00000002u;
inline constexpr uint32_t kDm1OlayPlanes = 0x00000004u;
inline constexpr uint32_t kDm1PupPlanes  = 0x00000005u;
inline constexpr uint32_t kDm1CidPlanes  = 0x00000006u;
inline constexpr uint32_t kDm1Dd4        = 0x00000000u;
inline constexpr uint32_t kDm1Dd8        = 0x00000008u;
inline constexpr uint32_t kDm1Dd12       = 0x00000010u;
inline constexpr uint32_t kDm1Dd24       = 0x00000018u;
inline constexpr uint32_t kDm1DSrc       = 0x00000020u;
inline constexpr uint32_t kDm1YFlip      = 0x00000040u;
inline constexpr uint32_t kDm1RwPckd     = 0x00000080u;
inline constexpr uint32_t kDm1Hd4        = 0x00000000u;
inline constexpr uint32_t kDm1Hd8        = 0x00000100u;
inline constexpr uint32_t kDm1Hd12       = 0x00000200u;
inline constexpr uint32_t kDm1Hd32       = 0x00000300u;
inline constexpr uint32_t kDm1RwDbl      = 0x00000400u;
inline constexpr uint32_t kDm1ESwap      = 0x00000800u;
inline constexpr uint32_t kDm1RgbMd      = 0x00008000u;
inline constexpr uint32_t kDm1FastClr    = 0x00020000u;
inline constexpr uint32_t kDm1LoSrc      = 0x30000000u;
inline constexpr uint32_t kDm1LoXor      = 0x60000000u;

// DRAWMODE0 bits
inline constexpr uint32_t kDm0Nop        = 0x00000000u;
inline constexpr uint32_t kDm0Rd         = 0x00000001u;
inline constexpr uint32_t kDm0Draw       = 0x00000002u;
inline constexpr uint32_t kDm0S2S        = 0x00000003u;
inline constexpr uint32_t kDm0Span       = 0x00000000u;
inline constexpr uint32_t kDm0Block      = 0x00000004u;
inline constexpr uint32_t kDm0ILine      = 0x00000008u;
inline constexpr uint32_t kDm0DoSetup    = 0x00000020u;
inline constexpr uint32_t kDm0CHost      = 0x00000040u;
inline constexpr uint32_t kDm0AHost      = 0x00000080u;
inline constexpr uint32_t kDm0StopX      = 0x00000100u;
inline constexpr uint32_t kDm0StopY      = 0x00000200u;
inline constexpr uint32_t kDm0ZpEnab     = 0x00001000u;
inline constexpr uint32_t kDm0L32        = 0x00008000u;
inline constexpr uint32_t kDm0ZOpaque    = 0x00010000u;
inline constexpr uint32_t kDm0Shade      = 0x00040000u;
inline constexpr uint32_t kDm0LrOnly     = 0x00080000u;
inline constexpr uint32_t kDm0XyOff      = 0x00100000u;

// CSET config & status bits
inline constexpr uint32_t kCfgGd0        = 0x00000100u;
inline constexpr uint32_t kStatVersMask  = 0x00000007u;
inline constexpr uint32_t kStatGBusy     = 0x00000008u;
inline constexpr uint32_t kStatBBusy     = 0x00000010u;
inline constexpr uint32_t kStatVrInt     = 0x00000020u;
inline constexpr uint32_t kClipModeDefault = 0x00001E00u;

// DCBMODE register (DCBMUX)
inline constexpr uint32_t kDcbW4         = 0x0u;
inline constexpr uint32_t kDcbW1         = 0x1u;
inline constexpr uint32_t kDcbW2         = 0x2u;
inline constexpr uint32_t kDcbW3         = 0x3u;
inline constexpr uint32_t kDcbEnDataPack = 1u << 2;
inline constexpr uint32_t kDcbEnCrsInc   = 1u << 3;
inline constexpr uint32_t kDcbCrsShift   = 4u;
inline constexpr uint32_t kDcbAddrShift  = 7u;
inline constexpr uint32_t kDcbVc2        = 0u << kDcbAddrShift;
inline constexpr uint32_t kDcbCmapAll    = 1u << kDcbAddrShift;
inline constexpr uint32_t kDcbCmap0      = 2u << kDcbAddrShift;
inline constexpr uint32_t kDcbCmap1      = 3u << kDcbAddrShift;
inline constexpr uint32_t kDcbXmapAll    = 4u << kDcbAddrShift;
inline constexpr uint32_t kDcbXmap0      = 5u << kDcbAddrShift;
inline constexpr uint32_t kDcbXmap1      = 6u << kDcbAddrShift;
inline constexpr uint32_t kDcbBt445      = 7u << kDcbAddrShift;
inline constexpr uint32_t kDcbEnSyncAck  = 1u << 11;
inline constexpr uint32_t kDcbEnAsyncAck = 1u << 12;
inline constexpr uint32_t kDcbSEndian    = 1u << 28;

constexpr uint32_t dcb_cycles(uint32_t setup, uint32_t hold, uint32_t width) {
    return (setup << 23) | (hold << 18) | (width << 13);
}

// VC2 DCB registers & indexed registers
inline constexpr uint32_t kVc2RegIndex   = 0u << kDcbCrsShift;
inline constexpr uint32_t kVc2RegIReg    = 1u << kDcbCrsShift;
inline constexpr uint32_t kVc2RegRam     = 3u << kDcbCrsShift;
inline constexpr uint32_t kVc2Protocol   = kDcbEnAsyncAck | dcb_cycles(1, 1, 0);

inline constexpr uint8_t kVc2IRegVEntry  = 0x00u;
inline constexpr uint8_t kVc2IRegCEntry  = 0x01u;
inline constexpr uint8_t kVc2IRegCursX   = 0x02u;
inline constexpr uint8_t kVc2IRegCursY   = 0x03u;
inline constexpr uint8_t kVc2IRegCCursX  = 0x04u;
inline constexpr uint8_t kVc2IRegRAddr   = 0x07u;
inline constexpr uint8_t kVc2IRegControl = 0x10u;
inline constexpr uint8_t kVc2IRegConfig  = 0x20u;

inline constexpr uint16_t kVc2CtrlEVIrq  = 0x0001u;
inline constexpr uint16_t kVc2CtrlEDisp  = 0x0002u;
inline constexpr uint16_t kVc2CtrlEVideo = 0x0004u;
inline constexpr uint16_t kVc2CtrlEDids  = 0x0008u;
inline constexpr uint16_t kVc2CtrlECurs  = 0x0010u;
inline constexpr uint16_t kVc2CtrlEGSync = 0x0020u;
inline constexpr uint16_t kVc2CtrlEIlace = 0x0040u;
inline constexpr uint16_t kVc2CtrlECDisp = 0x0080u;
inline constexpr uint16_t kVc2CtrlECCurs = 0x0100u;
inline constexpr uint16_t kVc2CtrlECG64  = 0x0200u;

// CMAP DCB registers
inline constexpr uint32_t kCmapRegAddr   = 0u << kDcbCrsShift;
inline constexpr uint32_t kCmapRegPBuf   = 2u << kDcbCrsShift;
inline constexpr uint32_t kCmapRegCReg   = 3u << kDcbCrsShift;
inline constexpr uint32_t kCmapRegSReg   = 4u << kDcbCrsShift;
inline constexpr uint32_t kCmapRegRReg   = 6u << kDcbCrsShift;
inline constexpr uint32_t kCmapProtocol  = dcb_cycles(1, 1, 4);
inline constexpr uint16_t kCmapCursBase  = 0x1F00u;

// XMAP9 DCB registers
inline constexpr uint32_t kXm9CrsConfig      = 0u << kDcbCrsShift;
inline constexpr uint32_t kXm9CrsRevision    = 1u << kDcbCrsShift;
inline constexpr uint32_t kXm9CrsFifoAvail   = 2u << kDcbCrsShift;
inline constexpr uint32_t kXm9CrsCursCmapMsb = 3u << kDcbCrsShift;
inline constexpr uint32_t kXm9CrsPupCmapMsb  = 4u << kDcbCrsShift;
inline constexpr uint32_t kXm9CrsModeRegData = 5u << kDcbCrsShift;
inline constexpr uint32_t kXm9CrsModeRegIdx  = 7u << kDcbCrsShift;

inline constexpr uint8_t  kXm9CfgPupMode     = 1u << 0;
inline constexpr uint8_t  kXm9Cfg8BitPlanes  = 1u << 2;
inline constexpr uint8_t  kXm9FifoEmpty      = 2u;

inline constexpr uint32_t kXm9WProtocol      = dcb_cycles(2, 1, 0);
inline constexpr uint32_t kXm9WSlowProtocol  = dcb_cycles(5, 5, 0);
inline constexpr uint32_t kXm9RProtocol      = dcb_cycles(2, 1, 3);

// XMAP9 24-bit mode register bits: depth & pixel mode (CI8 vs 24bpp RGB)
inline constexpr uint32_t kXm9ModeCi8        = 0x000004u; // 8-bit color index, CMAP0
inline constexpr uint32_t kXm9ModeRgb24      = 0x000000u | (3u << 2); // 24-bit RGB direct color

// Bt445 RAMDAC DCB registers
inline constexpr uint32_t kBt445Protocol     = dcb_cycles(1, 1, 3);
inline constexpr uint32_t kBt445CrsAddr      = 0u << kDcbCrsShift;
inline constexpr uint32_t kBt445CrsRevision  = 2u << kDcbCrsShift;
inline constexpr uint8_t  kBt445RevReg       = 0x01u;

// Probe signature
inline constexpr uint32_t kProbeTestVal      = 0xDEADBEEFu;
constexpr uint32_t xsti_to_fxstart(uint32_t v) { return (v & 0xFFFFu) << 11; }

} // namespace fb::newport
