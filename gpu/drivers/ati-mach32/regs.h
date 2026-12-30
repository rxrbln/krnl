// ATI Mach32 (68800AX) 8514/A + ATI extended register definitions
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Register addresses and bitfields follow the ATI 68800AX Mach32 Programmer's Guide.

#pragma once

#include <stdint.h>

namespace fb::mach32 {

// Standard 8514/A registers
inline constexpr uint16_t kRegDispStatus   = 0x02E8u; // read
inline constexpr uint16_t kRegHTotal       = 0x02E8u; // write
inline constexpr uint16_t kRegHDisp        = 0x06E8u;
inline constexpr uint16_t kRegHSyncStrt    = 0x0AE8u;
inline constexpr uint16_t kRegHSyncWid     = 0x0EE8u;
inline constexpr uint16_t kRegVTotal       = 0x12E8u;
inline constexpr uint16_t kRegVDisp        = 0x16E8u;
inline constexpr uint16_t kRegVSyncStrt    = 0x1AE8u;
inline constexpr uint16_t kRegVSyncWid     = 0x1EE8u;
inline constexpr uint16_t kRegDispCntl     = 0x22E8u;
inline constexpr uint16_t kRegSubsysStat   = 0x42E8u; // read
inline constexpr uint16_t kRegSubsysCntl   = 0x42E8u; // write
inline constexpr uint16_t kRegAdvFuncCntl  = 0x4AE8u;
inline constexpr uint16_t kRegCurY         = 0x82E8u;
inline constexpr uint16_t kRegCurX         = 0x86E8u;
inline constexpr uint16_t kRegDestYAxStp   = 0x8AE8u;
inline constexpr uint16_t kRegDestXDiStp   = 0x8EE8u;
inline constexpr uint16_t kRegErrTerm      = 0x92E8u;
inline constexpr uint16_t kRegMajAxisPcnt  = 0x96E8u;
inline constexpr uint16_t kRegGeStat       = 0x9AE8u; // read: GE_BUSY + FIFO
inline constexpr uint16_t kRegCmd          = 0x9AE8u; // write: draw command
inline constexpr uint16_t kRegShortStroke  = 0x9EE8u;
inline constexpr uint16_t kRegBkgdColor    = 0xA2E8u;
inline constexpr uint16_t kRegFrgdColor    = 0xA6E8u;
inline constexpr uint16_t kRegWrtMask      = 0xAAE8u;
inline constexpr uint16_t kRegRdMask       = 0xAEE8u;
inline constexpr uint16_t kRegBkgdMix      = 0xB6E8u;
inline constexpr uint16_t kRegFrgdMix      = 0xBAE8u;
inline constexpr uint16_t kRegMultiFunc    = 0xBEE8u;
inline constexpr uint16_t kRegPixTrans     = 0xE2E8u;

// 8514/A RAMDAC ports
inline constexpr uint16_t kRegDacMask      = 0x02EAu;
inline constexpr uint16_t kRegDacRIdx      = 0x02EBu;
inline constexpr uint16_t kRegDacWIdx      = 0x02ECu;
inline constexpr uint16_t kRegDacData      = 0x02EDu;

// ATI Mach32 Extended registers
inline constexpr uint16_t kRegConfigStat1  = 0x12EEu; // read
inline constexpr uint16_t kRegConfigStat2  = 0x16EEu; // read
inline constexpr uint16_t kRegCrtPitch     = 0x26EEu;
inline constexpr uint16_t kRegCrtOffsetLo  = 0x2AEEu;
inline constexpr uint16_t kRegCrtOffsetHi  = 0x2EEEu;
inline constexpr uint16_t kRegMiscOptions  = 0x36EEu;
inline constexpr uint16_t kRegMemBndry     = 0x42EEu;
inline constexpr uint16_t kRegShadowCtl    = 0x46EEu;
inline constexpr uint16_t kRegClockSel     = 0x4AEEu;
inline constexpr uint16_t kRegScratchPad0  = 0x52EEu;
inline constexpr uint16_t kRegScratchPad1  = 0x56EEu;
inline constexpr uint16_t kRegShadowSet    = 0x5AEEu;
inline constexpr uint16_t kRegMemCfg       = 0x5EEEu;
inline constexpr uint16_t kRegGeOffsetLo   = 0x72EEu;
inline constexpr uint16_t kRegGeOffsetHi   = 0x76EEu;
inline constexpr uint16_t kRegGePitch      = 0x7AEEu;
inline constexpr uint16_t kRegExtGeConfig  = 0x7EEEu;
inline constexpr uint16_t kRegExtFifoStat  = 0x9AEEu;

// SUBSYS_CNTL bits
inline constexpr uint16_t kSubsysReset     = 0x9000u;
inline constexpr uint16_t kSubsysNormal    = 0x5000u;

// ADVFUNC_CNTL bits
inline constexpr uint16_t kAdvEnable8514   = 0x0003u;

// CLOCK_SEL bits
inline constexpr uint16_t kClockPass8514   = 0x0001u; // route display through Mach32/8514 CRTC

// DISP_CNTL bits
inline constexpr uint16_t kDispEnable      = 0x0021u;
inline constexpr uint16_t kDispDisable     = 0x0041u;

// MEM_CFG linear aperture bits
inline constexpr uint16_t kMemCfgDis       = 0x0000u;
inline constexpr uint16_t kMemCfg4M        = 0x0001u;
inline constexpr uint16_t kMemCfg1M        = 0x0002u;

// EXT_GE_CONFIG pixel depth & DAC bits
inline constexpr uint16_t kExtGeDepth8     = 0x0010u;
inline constexpr uint16_t kExtGeDepth15    = 0x0020u; // 16bpp RGB555
inline constexpr uint16_t kExtGeDepth16    = 0x0060u; // 16bpp RGB565
inline constexpr uint16_t kExtGeDepth24    = 0x0030u; // 24bpp RGB888
inline constexpr uint16_t kExtGeDac8Bit    = 0x0008u;

// GE_STAT (0x9AE8 read) bits
inline constexpr uint16_t kGeStatBusy      = 0x0200u;
inline constexpr uint16_t kGeStatFifoMask  = 0x00FFu;

// CMD (0x9AE8 write) bits
inline constexpr uint16_t kCmdRect         = 0x4000u;
inline constexpr uint16_t kCmdBitBlt       = 0xC000u;
inline constexpr uint16_t kCmdBytSeq       = 0x1000u;
inline constexpr uint16_t kCmd16Bit        = 0x0200u;
inline constexpr uint16_t kCmdPcData       = 0x0100u;
inline constexpr uint16_t kCmdIncY         = 0x0080u;
inline constexpr uint16_t kCmdIncX         = 0x0020u;
inline constexpr uint16_t kCmdDraw         = 0x0010u;
inline constexpr uint16_t kCmdPlanar       = 0x0002u;
inline constexpr uint16_t kCmdWrtData      = 0x0001u;

// FRGD_MIX / BKGD_MIX
inline constexpr uint16_t kMixBkgdCol      = 0x0007u;
inline constexpr uint16_t kMixFrgdCol      = 0x0027u;
inline constexpr uint16_t kMixBitBlt       = 0x0067u;

// MULTIFUNC_CNTL sub-registers
inline constexpr uint16_t kMfMinAxisPcnt   = 0x0000u;
inline constexpr uint16_t kMfScissorsT     = 0x1000u;
inline constexpr uint16_t kMfScissorsL     = 0x2000u;
inline constexpr uint16_t kMfScissorsB     = 0x3000u;
inline constexpr uint16_t kMfScissorsR     = 0x4000u;
inline constexpr uint16_t kMfPixCntl       = 0xA000u;

inline constexpr uint16_t kPixCntlFrgdMix  = 0x0000u;
inline constexpr uint16_t kPixCntlExpPc    = 0x0080u;

inline constexpr uint32_t kMaxCoord        = 2048u;
inline constexpr uint32_t kMaxPitch        = 2048u * 4u;

} // namespace fb::mach32
