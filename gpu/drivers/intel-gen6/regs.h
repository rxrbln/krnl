// Intel Gen6 to Gen7.5 registers and commands (Linux i915: gt/intel_engine_regs.h, gt/intel_gt_regs.h, display/)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace fb::gen6::reg {

// PCI configuration space
inline constexpr uint32_t kCfgRevision = 0x08, kCfgGmch = 0x50, kCfgBdsm = 0x5c;

// Forcewake, GT reset, clocks
inline constexpr uint32_t kEcobus = 0xa180, kForcewakeMt = 0xa188, kForcewake = 0xa18c;
inline constexpr uint32_t kForcewakeAckMt = 0x130040, kForcewakeAckHsw = 0x130044, kForcewakeAck = 0x130090;
inline constexpr uint32_t kGtThreadStatus = 0x13805c, kGtFifoCtl = 0x120008;
inline constexpr uint32_t kResetRender = 1u << 1, kResetMedia = 1u << 2, kResetBlt = 1u << 3; // in GDRST
inline constexpr uint32_t kGdrst = 0x941c, kGfxFlushCntl = 0x101008, kStolenReserved = 0x1082c0;
inline constexpr uint32_t kRpnSwReq = 0xa008, kRpDownTimeout = 0xa010, kRpIntLimits = 0xa014, kRpControl = 0xa024;
inline constexpr uint32_t kRpIdleHyst = 0xa070, kRpStat = 0xa01c, kRpStateCap = 0x145998;

// Render standby: wake rates and thresholds in steps of 1.28 us (gt/intel_rc6.c)
inline constexpr uint32_t kRcControl = 0xa090, kRcState = 0xa094, kRc1WakeRate = 0xa098, kRc6WakeRate = 0xa09c, kRc6ppWakeRate = 0xa0a0;
inline constexpr uint32_t kRcInterval = 0xa0a8, kRcIdleHyst = 0xa0ac, kRcSleep = 0xa0b0;
inline constexpr uint32_t kRc1eThreshold = 0xa0b4, kRc6Threshold = 0xa0b8, kRc6pThreshold = 0xa0bc, kRc6ppThreshold = 0xa0c0;
inline constexpr uint32_t kRcHwEnable = 1u << 31, kRcEventMode = 1u << 27, kRcRc6 = 1u << 18;
inline constexpr uint32_t kMaxIdle = 0x54; // of each engine
inline constexpr uint32_t kRc6Time = 0x138108;
inline constexpr uint32_t kPcode = 0x138124, kPcodeData = 0x138128, kPcodeData1 = 0x13812c, kPcodeReady = 1u << 31;
inline constexpr uint32_t kPcodeWriteRc6Vids = 4, kPcodeReadRc6Vids = 5;
inline constexpr uint32_t kPcodeWriteClockFloor = 8; // lowest CPU and ring clock for a GT clock
inline constexpr uint32_t kDramClock = 0x145e04, kMemLatency = 0x145d10;

// Fences that show a tiled surface linear in the aperture, 8 bytes each
inline constexpr uint32_t kFenceLo = 0x100000, kFenceHi = 0x100004, kFenceValid = 1, kFenceTileY = 2;
// Whether the address bits of tiled surfaces are swizzled for two memory channels, for the GPU and the display (kArbCtl bit 13)
inline constexpr uint32_t kTileCtl = 0x101000, kTileSwizzle = 1, kArbMode = 0x4030, kDimmC0 = 0x145004, kDimmC1 = 0x145008;

// Engines, relative to the ring base
inline constexpr uint32_t kRcsBase = 0x2000, kVcsBase = 0x12000, kVecsBase = 0x1a000, kBcsBase = 0x22000;
inline constexpr uint32_t kRingTail = 0x30, kRingHead = 0x34, kRingStart = 0x38, kRingCtl = 0x3c;
inline constexpr uint32_t kIpeir = 0x64, kIpehr = 0x68, kInstdone = 0x6c, kActhd = 0x74, kHwstam = 0x98, kMiMode = 0x9c;
inline constexpr uint32_t kImr = 0xa8, kEir = 0xb0, kInstpm = 0xc0;
inline constexpr uint32_t kHwsPgaGen6 = 0x2080, kRcsHwsPgaGen7 = 0x4080, kVcsHwsPgaGen7 = 0x4180, kBcsHwsPgaGen7 = 0x4280;
inline constexpr uint32_t kRingValid = 1, kHeadAddr = 0x1ffffc, kStopRing = 1u << 8, kModeIdle = 1u << 9;
inline constexpr uint32_t kSyncFlush = 1u << 5, kTlbInvalidate = 1u << 9;

// Interrupts of the display and the GT; the first enable register has the switch for all of them
inline constexpr uint32_t kGtImr = 0x44014, kGtIir = 0x44018, kGtIer = 0x4401c, kPmIer = 0x4402c;
inline constexpr uint32_t kSdeIer = 0xc400c, kIrqMaster = 1u << 31, kIrqRcs = 1u << 0, kIrqBcs = 1u << 22; // user interrupts

// Command streamer and blitter commands
inline constexpr uint32_t kMiUserInterrupt = 0x2u << 23;
inline constexpr uint32_t kMiNoop = 0, kMiStoreDwordIndex = 0x21u << 23 | 1, kMiFlushDw = 0x26u << 23 | 1;
inline constexpr uint32_t kFlushInvalidateBsd = 1u << 7, kFlushInvalidateTlb = 1u << 18, kFlushStoreDw = 1u << 14, kFlushStoreIndex = 1u << 21, kFlushUseGtt = 1u << 2;
inline constexpr uint32_t kBatchStart = 0x31u << 23, kBatchEnd = 0xau << 23, kNoopWriteId = 1u << 22;
inline constexpr uint32_t kBltRgba = 3u << 20;
inline constexpr uint32_t kXyColorBlt = 2u << 29 | 0x50u << 22 | 4, kXySrcCopyBlt = 2u << 29 | 0x53u << 22 | 6;
inline constexpr uint32_t kXyMonoSrcCopyImm = 2u << 29 | 0x71u << 22 | 5;
inline constexpr uint32_t kRopSrcCopy = 0xccu << 16, kRopColorCopy = 0xf0u << 16;
inline constexpr uint32_t kBltDstTiled = 1u << 11, kBltSrcTiled = 1u << 15; // pitch in dwords

inline constexpr uint32_t kMiBatchBufferStart = 0x31u << 23; // 2 dwords, global GTT
inline constexpr uint32_t kMiArbOnOff = 0x8u << 23, kMiSetContext = 0x18u << 23;
inline constexpr uint32_t kCtxGtt = 1u << 8, kCtxSaveExt = 1u << 3, kCtxRestoreExt = 1u << 2, kCtxNoRestore = 1u << 0; // with the address
inline constexpr uint32_t kCcid = 0x2180; // logical context of the render engine
inline constexpr uint32_t kPsmiCtl = 0x50, kPsmiNoSleepMsg = 1u << 0; // of each engine
inline constexpr uint32_t kPipeControl4 = 3u << 29 | 3u << 27 | 2u << 24 | 2;
inline constexpr uint32_t kPcGtt = 1u << 24, kPcCsStall = 1u << 20, kPcTlbInvalidate = 1u << 18, kPcMediaClear = 1u << 16;
inline constexpr uint32_t kPcWrite = 1u << 14, kPcScoreboardStall = 1u << 1;
inline constexpr uint32_t kPcFlush = 1u << 12 | 1u << 0 | 1u << 5 | 1u << 7; // render target, depth and data caches
inline constexpr uint32_t kPcInvalidate = 1u << 11 | 1u << 10 | 1u << 4 | 1u << 3 | 1u << 2; // instructions to state

// Render engine workarounds
inline constexpr uint32_t kFfThreadMode = 0x20a0, kPredicateResult2 = 0x2214, kRcsMode = 0x229c, kRcsMiMode = 0x209c;
inline constexpr uint32_t kEcochk = 0x4090, kCacheMode0 = 0x7000, kGtMode = 0x7008, kIdicr = 0x9008, kSqChickenMbc = 0x9030;
inline constexpr uint32_t kScratch1 = 0xb038, kHalfSliceChicken3 = 0xe184, kRowChicken3 = 0xe49c, kEdramCap = 0x120010;
inline constexpr uint32_t kFfVsRefCnt = 1u << 15, kGfxPpgtt = 1u << 9, kGfxTlbExplicit = 1u << 13, kGfxReplay = 1u << 11;
inline constexpr uint32_t kRcsTimestamp = 0x2358;
inline constexpr uint32_t kChicken3d = 0x2084, kChicken3d3 = 0x2090, kGtModeGen6 = 0x20d0, kCacheMode0Gen6 = 0x2120, kRcsModeGen6 = 0x2520;
inline constexpr uint32_t kUcgCtl1 = 0x9400, kUcgCtl2 = 0x9404;
inline constexpr uint32_t kCxtSizeGen7 = 0x21a8, kCacheMode1 = 0x7004, kCommonSliceChicken1 = 0x7010, kMbcSnpcr = 0x900c;
inline constexpr uint32_t kL3CntlReg1 = 0xb01c, kL3ChickenMode = 0xb030, kL3SqcReg4 = 0xb034;
inline constexpr uint32_t kHalfSliceChicken1 = 0xe100, kRowChicken2 = 0xe4f4, kRowChicken2Gt2 = 0xf4f4;
inline constexpr uint32_t kPcGttGen6 = 1u << 2; // in the address

// Display pipes, 0x1000 apart
inline constexpr uint32_t kPipeStride = 0x1000;
inline constexpr uint32_t kPipeSrc = 0x6001c, kDdiFuncCtl = 0x60400, kDdiFuncCtlEdp = 0x6f400;
inline constexpr uint32_t kHtotal = 0x60000, kVtotal = 0x6000c, kTransEdp = 0xf000;
inline constexpr uint32_t kLinkM1 = 0x60040, kLinkN1 = 0x60044, kPortClkSelA = 0x46100;
inline constexpr uint32_t kDspCntr = 0x70180, kDspStride = 0x70188, kDspSurf = 0x7019c, kDspOffset = 0x701a4, kDspSurfLive = 0x701ac;
inline constexpr uint32_t kPipeConf = 0x70008, kScanline = 0x70000, kDspLinOff = 0x70184, kDvsCntr = 0x72180;
inline constexpr uint32_t kSnbCurStride = 0x40; // between the cursors of its pipes
inline constexpr uint32_t kSprCntr = 0x70280; // sprites from Gen7 on
// Planes and sprites, relative to their control register
inline constexpr uint32_t kPlaneLinOff = 0x4, kPlaneStride = 0x8, kSpriteSize = 0x10, kPlaneSurf = 0x1c, kPlaneOffset = 0x24, kPlaneLive = 0x2c;
inline constexpr uint32_t kCurMode = 0x27;
inline constexpr uint32_t kFrameCount = 0x70040;
inline constexpr uint32_t kDspEnable = 1u << 31, kDspGamma = 1u << 30, kDspCsc = 1u << 24, kDspTiled = 1u << 10;
inline constexpr uint32_t kCurCntr = 0x70080, kCurBase = 0x70084, kCurPos = 0x70088, kCurFbc = 0x700a0;
inline constexpr uint32_t kCurMode64Argb = 0x27, kCurGamma = 1u << 26, kCurCsc = 1u << 24;
inline constexpr uint32_t kNoTrickle = 1u << 14; // planes and cursors of Sandy Bridge: fetch in bursts only
inline constexpr uint32_t kDpA = 0x64000;            // the panel port of Sandy Bridge
inline constexpr uint32_t kWm0A = 0x45100, kWm0B = 0x45104, kWm0C = 0x45200, kWmLp1 = 0x45108, kWmLpEnable = 1u << 31;
inline constexpr uint32_t kWmLpSprite = 0x45120, kArbCtl = 0x45000, kArbCtlSwizzle = 1u << 13;
inline constexpr uint32_t kMemSelfRefresh = 0x145060; // of the memory controller: bit 16 on, 15:0 idle cycles before it
inline constexpr uint32_t kDispChicken1 = 0x42000, kDispChicken2 = 0x42004, kDispClockGate = 0x42020;
inline constexpr uint32_t kDeImr = 0x44004, kDeIir = 0x44008, kDeIer = 0x4400c;
inline constexpr uint32_t kErrInt = 0x44040; // Gen7: bit 3n = the FIFO of pipe n ran empty, 3n + 2 = its checksum is done
inline constexpr uint32_t kCrcCtl = 0x60050, kCrcEnable = 1u << 31, kCrcSnb = 0x60060, kCrcGen7 = 0x60064;
inline constexpr uint32_t kPfWinPos = 0x68070, kPfWinSize = 0x68074, kPfCtl = 0x68080, kPfStride = 0x800;
inline constexpr uint32_t kPfEnable = 1u << 31, kPfMedium = 1u << 23;
inline constexpr uint32_t kDpfcCtl = 0x43208, kDpfcStride = 0x40, kDpfcEnable = 1u << 31;
inline constexpr uint32_t kIpsCtl = 0x43408, kIpsEnable = 1u << 31;
// PCH ports (CPT/PPT): enable bit 31, transcoder select 30:29, strap "port detected" bit 2 (LVDS: bit 1)
inline constexpr uint32_t kPchDac = 0xe1100, kPchHdmiB = 0xe1140, kPchHdmiC = 0xe1150, kPchHdmiD = 0xe1160, kPchLvds = 0xe1180;
inline constexpr uint32_t kPortDetected = 1u << 2, kLvdsDetected = 1u << 1;
inline constexpr uint32_t kTransDpCtl = 0xe0300; // bit 31 output enable, 30:29 port B, C, D or none
inline constexpr uint32_t kPchDpB = 0xe4100, kPchPortStride = 0x100; // DP B, C, D: enable 31, detected bit 2
inline constexpr uint32_t kAuxDpA = 0x64010, kAuxPchB = 0xe4110;      // AUX control, five data registers behind it
inline constexpr uint32_t kRawclkFreq = 0xc6204;                      // 9:0 MHz
// Panel power sequencer of the PCH: status 31 on, 27 power cycle delay; control 31:16 key, 3 VDD, 2 backlight, 0 on
inline constexpr uint32_t kPpStatus = 0xc7200, kPpControl = 0xc7204, kPpOnDelays = 0xc7208, kPpOffDelays = 0xc720c, kPpDivisor = 0xc7210;
inline constexpr uint32_t kPpOn = 1u << 31, kPpCycleDelay = 1u << 27, kPpUnlock = 0xabcdu << 16;
inline constexpr uint32_t kPpVdd = 1u << 3, kPpBacklight = 1u << 2, kPpReset = 1u << 1, kPpPowerOn = 1u << 0;
// Pipe timings (minus one) and M/N, also in the PCH transcoders at 0xe0000 + t * 0x1000
inline constexpr uint32_t kHblank = 0x60004, kHsync = 0x60008, kVblank = 0x60010, kVsync = 0x60014, kVsyncShift = 0x60028;
inline constexpr uint32_t kDataM1 = 0x60030, kDataN1 = 0x60034, kTuShift = 25;
inline constexpr uint32_t kPipeEnable = 1u << 31, kPipeState = 1u << 30;
inline constexpr uint32_t kTransBase = 0xe0000 - 0x60000; // PCH transcoder timing block minus the pipe one
inline constexpr uint32_t kTransConf = 0xf0008, kTransChicken2 = 0xf0064, kTimingOverride = 1u << 31;
inline constexpr uint32_t kTransDpOn = 1u << 31, kTransDpNone = 3u << 29, kTransDpEnhanced = 1u << 18;
// FDI: CPU transmitter, PCH receiver
inline constexpr uint32_t kFdiTxCtl = 0x60100, kFdiRxCtl = 0xf000c, kFdiRxMisc = 0xf0010, kFdiRxIir = 0xf0014, kFdiRxImr = 0xf0018;
inline constexpr uint32_t kFdiRxTusize1 = 0xf0030;
inline constexpr uint32_t kFdiEnable = 1u << 31, kFdiTxPll = 1u << 14, kFdiRxPll = 1u << 13, kFdiPcdclk = 1u << 4;
inline constexpr uint32_t kFdiTxEnhanced = 1u << 18, kFdiRxEnhanced = 1u << 6, kFdiCompositeSync = 1u << 11, kFdiAutoTrain = 1u << 10;
inline constexpr uint32_t kFdiRxFsErrc = 1u << 27, kFdiRxFeErrc = 1u << 26;
inline constexpr uint32_t kFdiBitLock = 1u << 8, kFdiSymbolLock = 1u << 9;
inline constexpr uint32_t kSouthChicken1 = 0xc2000, kFdiBcBifurcation = 1u << 12;
inline constexpr uint32_t kSouthClockGate = 0xc2020; // bits 30 and 14: the second LVDS channel, 14 also PPS on DP D
// PCH display PLLs and their reference
inline constexpr uint32_t kPchDpll = 0xc6014, kPchFp0 = 0xc6040, kDpllSel = 0xc7000, kDrefCtl = 0xc6200;
inline constexpr uint32_t kDpllVco = 1u << 31, kDpllHighSpeed = 1u << 30, kDpllModeDac = 1u << 26, kDpllModeLvds = 2u << 26;
inline constexpr uint32_t kDpllP2Fast = 1u << 24, kDpllRefSsc = 3u << 13, kFpCbTune = 3u << 22;
inline constexpr uint32_t kDrefCpuMask = 3u << 13, kDrefCpuDownspread = 2u << 13, kDrefCpuNonspread = 3u << 13;
inline constexpr uint32_t kDrefSscMask = 3u << 11, kDrefSscOn = 2u << 11, kDrefNonspreadMask = 3u << 9, kDrefNonspreadOn = 2u << 9;
inline constexpr uint32_t kDrefSsc1 = 1u << 1;
// PCH and CPU port bits
inline constexpr uint32_t kPortEnable = 1u << 31, kPchPortSelShift = 29;
inline constexpr uint32_t kHdmiTmds = 2u << 10, kHdmiMode = 1u << 9, kPortVsHigh = 1u << 4, kPortHsHigh = 1u << 3;
inline constexpr uint32_t kLvdsPowerA = 3u << 8, kLvdsPowerA3 = 3u << 6, kLvdsPowerClkB = 3u << 4, kLvdsPowerB = 3u << 2;
inline constexpr uint32_t kLvdsVsLow = 1u << 21, kLvdsHsLow = 1u << 20;
inline constexpr uint32_t kDpPllEnable = 1u << 14, kDpPll162 = 1u << 16, kDpEnhanced = 1u << 18, kDpWidthShift = 19;
inline constexpr uint32_t kDpLevelsMask = 0x3fu << 22;
// Lynx Point fuse straps of the DDIs and the analog port
inline constexpr uint32_t kSfuseStrap = 0xc2014, kStrapCrtDisabled = 1u << 6, kStrapDdiB = 1u << 2, kStrapDdiC = 1u << 1, kStrapDdiD = 1u << 0;
inline constexpr uint32_t kPowerWellBios = 0x45400, kPowerWellDriver = 0x45404, kPowerWellOn = 1u << 30;
inline constexpr uint32_t kPowerWellReq = 1u << 31;
// Haswell: line time per pipe in 0.125 us (8:0), IPS line time of pipe A (24:16); TX ICOMP of the display IO
inline constexpr uint32_t kWmLinetime = 0x45270, kDispioBmuCr4 = 0x6c01c;
// Lynx Point: FDI mPHY reset (SOUTH_CHICKEN2 12, acknowledged in 13), sideband to iCLK and mPHY, VGA pixel clock gate
inline constexpr uint32_t kSouthChicken2 = 0xc2004, kMphyReset = 1u << 12, kMphyResetDone = 1u << 13;
inline constexpr uint32_t kSbiAddr = 0xc6000, kSbiData = 0xc6004, kSbiCtl = 0xc6008, kPixclkGate = 0xc6020;
inline constexpr uint32_t kSbiMphy = 1u << 16, kSbiBusy = 1u << 0, kSbiStatusMask = 3u << 1;
inline constexpr uint32_t kSbiIoRd = 2u << 8, kSbiIoWr = 3u << 8, kSbiCrRd = 6u << 8, kSbiCrWr = 7u << 8;
// FDI_RX_MISC: RX power down of lanes 1 and 0 (27:24, 10b each), TP1 to TP2 after 48 clocks, FDI delay
inline constexpr uint32_t kFdiRxPwrdnMask = 0xfu << 24, kFdiRxPwrdn = 0xau << 24, kFdiTp1Tp2 = 2u << 20, kFdiDelay90 = 0x90;
inline constexpr uint32_t kLcpllLock = 1u << 30; // in LCPLL_CTL (vol 11a "Package C8+")

} // namespace fb::gen6::reg
