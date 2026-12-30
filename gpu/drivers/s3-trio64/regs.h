// S3 Trio64 / Trio64V+ / Aurora64V+ / Vision864 / Vision968 register definitions
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Register addresses and bitfields follow the S3 Trio64/Trio64V+ Databook and xf86-video-s3.

#pragma once

#include <stdint.h>

namespace fb::trio64 {

// New MMIO window inside BAR0 (CR53 bit 3 = 0x08): 64 KiB at +16 MiB
inline constexpr uint32_t kNewMmioOffset = 0x01000000u;
inline constexpr uint32_t kNewMmioSize   = 0x00010000u;
inline constexpr uint32_t kNewMmioVga    = 0x83C0u; // VGA 0x3C0 base inside New MMIO window

// Classic S3 8514/A Enhanced 2D Command Engine MMIO offsets (0x82E8..0xE2E8)
inline constexpr uint32_t kRegSubsysStat = 0x8504u; // New MMIO subsystem status
inline constexpr uint32_t kRegSubsysCntl = 0x8504u;
inline constexpr uint32_t kRegAdvFunc    = 0x850Cu; // Advanced Function Control (0x4AE8 port)
inline constexpr uint32_t kRegCurY       = 0x82E8u;
inline constexpr uint32_t kRegCurX       = 0x86E8u;
inline constexpr uint32_t kRegDestYAxStp = 0x8AE8u;
inline constexpr uint32_t kRegDestXDiStp = 0x8EE8u;
inline constexpr uint32_t kRegErrTerm    = 0x92E8u;
inline constexpr uint32_t kRegMajAxisCnt = 0x96E8u;
inline constexpr uint32_t kRegGpStat     = 0x9AE8u; // read: GE status & FIFO
inline constexpr uint32_t kRegCmd        = 0x9AE8u; // write: draw command
inline constexpr uint32_t kRegShortStrk  = 0x9EE8u;
inline constexpr uint32_t kRegBkgdColor  = 0xA2E8u;
inline constexpr uint32_t kRegFrgdColor  = 0xA6E8u;
inline constexpr uint32_t kRegWrtMask    = 0xAAE8u;
inline constexpr uint32_t kRegRdMask     = 0xAEE8u;
inline constexpr uint32_t kRegColorCmp   = 0xB2E8u;
inline constexpr uint32_t kRegBkgdMix    = 0xB6E8u;
inline constexpr uint32_t kRegFrgdMix    = 0xBAE8u;
inline constexpr uint32_t kRegMultiFunc  = 0xBEE8u;
inline constexpr uint32_t kRegPixTrans   = 0xE2E8u; // Image transfer port (0x0000 in New MMIO or 0xE2E8)

// GP_STAT (0x9AE8 read) bits
inline constexpr uint16_t kGpStatFifoMask = 0x00FFu; // 8 FIFO slots: bit (8-n) set => <n free
inline constexpr uint16_t kGpStatBusy     = 0x0200u; // bit 9: GE busy
inline constexpr uint16_t kGpStatAllEmpty = 0x0400u; // bit 10: all FIFO empty (Trio64V+)

// CMD (0x9AE8 write) bits
inline constexpr uint16_t kCmdNop         = 0x0000u;
inline constexpr uint16_t kCmdLine        = 0x2000u;
inline constexpr uint16_t kCmdRect        = 0x4000u;
inline constexpr uint16_t kCmdBitBlt      = 0xC000u;
inline constexpr uint16_t kCmdBytSeq      = 0x1000u;
inline constexpr uint16_t kCmd16Bit       = 0x0200u;
inline constexpr uint16_t kCmd32Bit       = 0x0400u;
inline constexpr uint16_t kCmdPcData      = 0x0100u;
inline constexpr uint16_t kCmdIncY        = 0x0080u;
inline constexpr uint16_t kCmdIncX        = 0x0020u;
inline constexpr uint16_t kCmdDraw        = 0x0010u;
inline constexpr uint16_t kCmdPlanar      = 0x0002u;
inline constexpr uint16_t kCmdWrtData     = 0x0001u;

// FRGD_MIX / BKGD_MIX (0xBAE8 / 0xB6E8)
inline constexpr uint16_t kBssBkgdCol     = 0x0000u;
inline constexpr uint16_t kFssFrgdCol     = 0x0020u;
inline constexpr uint16_t kFssPcData      = 0x0040u;
inline constexpr uint16_t kFssBitBlt      = 0x0060u;
inline constexpr uint16_t kMixNew         = 0x0007u; // SRC copy

// MULTIFUNC_CNTL (0xBEE8) sub-register tags (bits [15:12])
inline constexpr uint16_t kMfMinAxisPcnt  = 0x0000u; // height - 1
inline constexpr uint16_t kMfScissorsT    = 0x1000u; // clip top (inclusive)
inline constexpr uint16_t kMfScissorsL    = 0x2000u; // clip left (inclusive)
inline constexpr uint16_t kMfScissorsB    = 0x3000u; // clip bottom (inclusive)
inline constexpr uint16_t kMfScissorsR    = 0x4000u; // clip right (inclusive)
inline constexpr uint16_t kMfPixCntl      = 0xA000u;
inline constexpr uint16_t kMfMultMisc2    = 0xD000u;
inline constexpr uint16_t kMfMultMisc     = 0xE000u;

// PIX_CNTL mix selector values
inline constexpr uint16_t kMixSelFrgdMix  = 0x0000u;
inline constexpr uint16_t kMixSelExpPc    = 0x0080u; // CPU data selects FG/BG mix

// ADVFUNC_CNTL bits
inline constexpr uint32_t kAdvEnhanced    = 0x0001u; // enable 8514/A enhanced mode

// CR50 (EXT_SYS_CNTL_1) pixel depth & screen width bits
inline constexpr uint8_t kCr50Depth8      = 0x00u;
inline constexpr uint8_t kCr50Depth16     = 0x10u;
inline constexpr uint8_t kCr50Depth24     = 0x20u;
inline constexpr uint8_t kCr50Depth32     = 0x30u;

// Hardware cursor registers (CR45..CR4F)
inline constexpr uint8_t kCrHgcMode       = 0x45u; // bit 0: enable, bit 4: X11/MS-Win mode
inline constexpr uint8_t kCrHgcOrgXHi     = 0x46u;
inline constexpr uint8_t kCrHgcOrgXLo     = 0x47u;
inline constexpr uint8_t kCrHgcOrgYHi     = 0x48u;
inline constexpr uint8_t kCrHgcOrgYLo     = 0x49u;
inline constexpr uint8_t kCrHgcFgStack    = 0x4Au;
inline constexpr uint8_t kCrHgcBgStack    = 0x4Bu;
inline constexpr uint8_t kCrHgcStartHi    = 0x4Cu;
inline constexpr uint8_t kCrHgcStartLo    = 0x4Du;
inline constexpr uint8_t kCrHgcDspDx      = 0x4Eu;
inline constexpr uint8_t kCrHgcDspDy      = 0x4Fu;

inline constexpr uint32_t kCursorBytes    = 1024u; // 64x64 2-bit cursor = 1 KiB
inline constexpr uint32_t kMaxCoord       = 2048u;

} // namespace fb::trio64
