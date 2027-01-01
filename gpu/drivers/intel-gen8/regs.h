// Intel Gen8 to Gen11 registers and commands used by the driver, from the PRMs
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Volume numbers are those of the Broadwell PRM unless a platform is named; SKL, KBL and ICL keep the offsets.

#pragma once

#include <stdint.h>

namespace fb::gen8::reg {

// PCI configuration space of 0:2.0 (vol 12): GGC (GMS 15:8, GGMS 7:6), BDSM; ICL has a 64-bit BDSM at 0xc0
inline constexpr uint32_t kCfgRevision = 0x08, kCfgGgc = 0x50, kCfgBdsm = 0x5c, kCfgBdsmIcl = 0xc0;

// Forcewake (vol 2c FORCE_WAKE, SKL/ICL vol 13 Force Wake Table, CHV RENFW_REQ / MEDFW_REQ)
inline constexpr uint32_t kFwMt = 0xa188, kFwMtAck = 0x130044;      // BDW: the GT; SKL+: GTI and blitter
inline constexpr uint32_t kFwRender = 0xa278, kFwRenderAck = 0x0d84; // SKL+
inline constexpr uint32_t kFwChvRender = 0x1300b0, kFwChvRenderAck = 0x1300b4;
inline constexpr uint32_t kFwChvMedia = 0x1300b8, kFwChvMediaAck = 0x1300bc;

// Gen9 Core GT frequency request and fused limits
inline constexpr uint32_t kRpStateCap = 0x145998, kRpnswreq = 0xa008;

// GT: reset, page tables
inline constexpr uint32_t kGdrst = 0x941c, kGdrstRender = 1u << 1, kGdrstBlt = 1u << 3; // vol 2c GDRST
inline constexpr uint32_t kGdrstBltIcl = 1u << 2; // the ICL PRM text lacks GDRST, DG1 vol 2c has this layout
inline constexpr uint32_t kGfxFlushCntl = 0x101008;                                  // GFX_FLSH_CNTL
inline constexpr uint32_t kPatLo = 0x40e0, kPatHi = 0x40e4;                          // PAT_INDEX_L / _H
inline constexpr uint32_t kGtModeHi = 0x7008;

// Engines, relative to their base (vol 2c)
inline constexpr uint32_t kRcsBase = 0x2000, kBcsBase = 0x22000;
inline constexpr uint32_t kRingTail = 0x30, kRingHead = 0x34, kRingStart = 0x38, kRingCtl = 0x3c;
inline constexpr uint32_t kIpeir = 0x64, kIpehr = 0x68, kInstdone = 0x6c, kActhd = 0x74, kHwsPga = 0x80;
inline constexpr uint32_t kHwstam = 0x98, kMiMode = 0x9c, kImr = 0xa8, kEir = 0xb0, kEmr = 0xb4, kEsr = 0xb8;
inline constexpr uint32_t kResetCtl = 0xd0, kResetRequest = 1u << 0, kResetReady = 1u << 1;
inline constexpr uint32_t kElsp = 0x230;                                 // EXECLIST_SUBMITPORT, Gen8 to Gen10
inline constexpr uint32_t kElStatus = 0x234, kCurLrca = 0x240;
inline constexpr uint32_t kRingMode = 0x29c, kRunListEnable = 1u << 15;  // GFX_MODE: execlists
inline constexpr uint32_t kDisableLegacyIcl = 1u << 3;                   // ICL GFX_MODE: execlists only
inline constexpr uint32_t kRingValid = 1u << 0, kHeadAddr = 0x1ffffc;
// CTXT_SR_CTL in the ring context: no bit table in the PRM text, the bits intel-xe uses on Gen12
inline constexpr uint32_t kCtxRestoreInhibit = 1u << 0, kCtxInhibitSyncSwitch = 1u << 3;
inline constexpr uint32_t kCsbBuf = 0x370, kCsbPtr = 0x3a0;              // CTXT_ST_BUF, CTXT_ST_PTR
inline constexpr uint32_t kElsq = 0x510, kElCtrl = 0x550, kElLoad = 1;   // ICL EXECLIST_SQ_CONTENTS, EXECLIST_CONTROL
inline constexpr uint32_t kStopRing = 1u << 8, kModeIdle = 1u << 9;

// Hardware status page, dwords (vol 2d Hardware Status Page Layout): CSB from 16, index of its last write at 31 (47 on ICL)
inline constexpr uint32_t kHwsCsb = 16, kHwsCsbWrite = 31, kHwsCsbWriteIcl = 47, kHwsSeqno = 64, kHwsScratch = 80;
inline constexpr uint32_t kCsbEntries = 6, kCsbEntriesIcl = 12;

// CONTEXT_STATUS bits (vol 2d Context Status)
inline constexpr uint32_t kCsIdleToActive = 1u << 0, kCsPreempted = 1u << 1, kCsElementSwitch = 1u << 2;
inline constexpr uint32_t kCsActiveToIdle = 1u << 3, kCsComplete = 1u << 4, kCsLiteRestore = 1u << 15;

// CONTEXT_DESCRIPTOR (vol 2d): valid, force restore, legacy context with 64-bit (48-bit) addresses, PPGTT;
// ICL context ID: engine class 63:61, engine instance 53:48, software context ID 47:37
inline constexpr uint32_t kDescValid = 1u << 0, kDescForceRestore = 1u << 2, kDescLegacy64 = 3u << 3, kDescPpgtt = 1u << 8;
inline constexpr uint32_t kIdClassShift = 29, kIdInstanceShift = 16, kIdSwShift = 5;

// MI commands (vol 2a)
inline constexpr uint32_t kMiNoop = 0, kMiUserInterrupt = 0x02u << 23, kMiBatchEnd = 0x0au << 23;
inline constexpr uint32_t kMiArbOnOff = 0x08u << 23, kMiArbEnable = 1;
inline constexpr uint32_t kMiLri = 0x22u << 23, kMiLriForcePosted = 1u << 12;
inline constexpr uint32_t kMiStoreDataImm = 0x20u << 23, kSdiGgtt = 1u << 22;   // length 2: 32-bit value
inline constexpr uint32_t kMiFlushDw = 0x26u << 23 | 2, kFlushStore = 1u << 14, kFlushTlb = 1u << 18, kFlushGgtt = 1u << 2;
inline constexpr uint32_t kMiBatchStart = 0x31u << 23 | 1, kBatchPpgtt = 1u << 8;  // 48-bit address follows

// PIPE_CONTROL, 6 dwords (vol 2a)
inline constexpr uint32_t kPipeControl = 3u << 29 | 3u << 27 | 2u << 24 | 4;
inline constexpr uint32_t kPcDepthCacheFlush = 1u << 0, kPcStallAtScoreboard = 1u << 1, kPcStateInvalidate = 1u << 2;
inline constexpr uint32_t kPcConstInvalidate = 1u << 3, kPcVfInvalidate = 1u << 4, kPcDcFlush = 1u << 5;
inline constexpr uint32_t kPcFlushEnable = 1u << 7, kPcTexInvalidate = 1u << 10, kPcInstInvalidate = 1u << 11;
inline constexpr uint32_t kPcRtFlush = 1u << 12, kPcWriteImm = 1u << 14, kPcTlbInvalidate = 1u << 18;
inline constexpr uint32_t kPcCsStall = 1u << 20, kPcGgtt = 1u << 24;

// Blitter (BDW vol 10, SKL vol 11): opcodes with their DWord Length for 48-bit addresses
inline constexpr uint32_t kXyColorBlt = 2u << 29 | 0x50u << 22 | 5, kXySrcCopyBlt = 2u << 29 | 0x53u << 22 | 8;
inline constexpr uint32_t kXyMonoSrcCopyImm = 2u << 29 | 0x71u << 22 | 6; // plus the bitmap dwords
inline constexpr uint32_t kBltWriteRgba = 3u << 20, kBltDstTiled = 1u << 11, kBltSrcTiled = 1u << 15;
inline constexpr uint32_t kRopSrcCopy = 0xccu << 16, kRopPatCopy = 0xf0u << 16;

// Display planes (BDW vol 11 DSPCNTR, SKL vol 12 PLANE_CTL), pipes 0x1000 apart
inline constexpr uint32_t kPipeStride = 0x1000;
// PIPE_SRC encodes width minus one in bits 28:16 and height minus one in 11:0.
inline constexpr uint32_t kSrcWidthMask = 0x1fff, kSrcHeightMask = 0xfff;
inline constexpr uint32_t kPipeSrcMask = kSrcWidthMask << 16 | kSrcHeightMask;
// TRANS_DDI_FUNC_CTL_EDP input select, in pipe register offsets.
inline constexpr bool edp_input(uint32_t ctl, uint32_t pipe) {
    const uint32_t in = ctl >> 12 & 7;
    return (in == 0 && !pipe) || (in == 5 && pipe == kPipeStride) || (in == 6 && pipe == 2 * kPipeStride);
}
inline constexpr uint32_t kSklDdbBlocks = 892; // SKL vol 12 p.164: blocks 0-891 for the driver
inline constexpr uint32_t kPlaneCtl = 0x70180, kPlaneStride = 0x70188, kPlaneSurf = 0x7019c, kPlaneSurfLive = 0x701ac;
inline constexpr uint32_t kPlaneOffset = 0x701a4, kPlaneSize = 0x70190, kPipeSrc = 0x6001c, kPipeConf = 0x70008;
inline constexpr uint32_t kPlaneEnable = 1u << 31;
inline constexpr uint32_t kDspTiledGen8 = 1u << 10, kDspFormatGen8 = 0xfu << 26;        // DSPCNTR
inline constexpr uint32_t kPlaneYGen9 = 4u << 10;
inline constexpr uint32_t kPlaneTilingGen9 = 7u << 10, kPlaneFormatGen9 = 0xfu << 24;   // PLANE_CTL
inline constexpr uint32_t kFmtXrgb8888Gen8 = 6u << 26, kFmtXrgb8888Gen9 = 4u << 24;
inline constexpr uint32_t kFrameCount = 0x70040, kPlanePos = 0x7018c; // PIPE_FRMCNT, PLANE_POS
// PIPE_FRMTMSTMP: TIMESTAMP_CTR (1 us) latched at each start of vertical blank (BDW, SKL part 2 p.540 and p.917,
// ICL part 2 p.374 and p.1019)
inline constexpr uint32_t kFrameStamp = 0x70048;

// Transcoder timing (vol 2c HTOTAL, VTOTAL, TRANS_DDI_FUNC_CTL_EDP), transcoders A-C follow the pipes
inline constexpr uint32_t kHtotal = 0x60000, kVtotal = 0x6000c, kTransEdp = 0xf000, kDdiFuncCtlEdp = 0x6f400;
inline constexpr uint32_t kDdiFuncEnable = 1u << 31;
// TRANS_DDI_FUNC_CTL A-C: DDI Select 30:28 (1 = DDI B), mode 26:24; the EDP transcoder drives DDI A
inline constexpr uint32_t kDdiFuncCtl = 0x60400, kDdiSelectShift = 28, kDdiModeShift = 24;
inline constexpr uint32_t kDdiModeHdmi = 0, kDdiModeDvi = 1, kDdiModeDpSst = 2;
// GMBUS0 Pin Pair Select of DDI A-D: LPT/SPT PCH from the PRM (BDW, SKL, KBL vol 2c GMBUS0); CNP (CFL, CML) and
// BXT/GLK from i915 (intel_hdmi.c:2821-2862), whose PRMs do not name them (BXT vol 2b lists pin pairs 1-3 only)
inline constexpr uint8_t kGmbusPinLpt[4] = {0, 5, 4, 6}, kGmbusPinCnp[4] = {0, 1, 2, 4}, kGmbusPinBxt[4] = {0, 1, 2, 0};
// ICP PCH (ICL, EHL, JSL): combo PHY port p has pin 1 + p, Type-C port t pin 9 + t (intel_hdmi.c:2864-2876, 2999)
inline constexpr uint32_t kGmbusPinCombo = 1, kGmbusPinTc = 9;

// DDI_AUX_CTL send bits on SKL and ICL: 1600 us timeout, 18 fast wake and 32 sync pulses (SKL vol 2c p.432, ICL
// vol 2c p.348-351); ICL bit 11 selects the Thunderbolt IO
inline constexpr uint32_t kAuxSendGen9 = 3u << 26 | (18 - 1) << 5 | (32 - 1), kAuxIoTbt = 1u << 11;
// RAWCLK_FREQ of the LPT PCH, the raw clock in MHz at 9:0 (BDW vol 2c p.1222)
inline constexpr uint32_t kRawclkFreq = 0xc6204, kAuxDivMask = 0x7ff;

// BDW transcoder timings, M/N and TRANS_CONF beside kHtotal, kVtotal, kPipeConf (vol 2c HBLANK p.649, HSYNC p.656,
// VBLANK p.1649, VSYNC p.1754, VSYNCSHIFT p.1755, TRANS_DATAM1 TU size 30:25, TRANS_DATAN1, TRANS_LINKM1,
// TRANS_LINKN1; TRANS_CONF p.1454 interlace 22:21)
inline constexpr uint32_t kHblank = 0x60004, kHsync = 0x60008, kVblank = 0x60010, kVsync = 0x60014, kVsyncShift = 0x60028;
inline constexpr uint32_t kDataM1 = 0x60030, kDataN1 = 0x60034, kLinkM1 = 0x60040, kLinkN1 = 0x60044, kTuShift = 25;
inline constexpr uint32_t kTransInterlaceMask = 3u << 21;

// BDW watermarks (vol 2c p.1786-1792): WM_PIPE per pipe (primary 23:16, sprite 15:8, cursor 5:0), WM_LP1-3
// (enable 31, latency 30:24, FBC 23:19, primary 18:8, cursor 7:0), WM_LP1-3_SPR, WM_LINETIME per pipe (IPS line
// time 24:16, line time 8:0, 0.125 us), WM_MISC data buffer partitioning 0; SSKPD the memory latencies (vol 11 p.191)
inline constexpr uint32_t kWmPipe = 0x45100, kWmLp1 = 0x45108, kWmLpSpr1 = 0x45120, kWmLinetime = 0x45270;
inline constexpr uint32_t kWmMisc = 0x45260, kWmLpEnable = 1u << 31, kSskpd = 0x145d10;
// HSW/BDW PWR_WELL_CTL2, the driver's request of the display power well (BDW vol 2c p.1198). Registers with Power
// "off/on" in vol 2c are in it: transcoders A-C, pipes B and C, DP_TP_CTL and AUX of DDI B-E.
inline constexpr uint32_t kPwrWellCtl2 = 0x45404, kPwrWellReq = 1u << 31, kPwrWellState = 1u << 30;
// SKL PWR_WELL_CTL2 (vol 2c part 2 p.690-692): power well 2 request 31, state 30; IO power request and state of DDI
// A and E 3:2, B 5:4, C 7:6, D 9:8. Power well 2 holds transcoders A-C, pipes B and C, DP_TP_CTL and AUX of DDI B-E
// (Power PG2 in vol 2c); pipe A, transcoder EDP and DDI A are in power well 1.
inline constexpr uint32_t kPw2Req = 1u << 31, kPw2State = 1u << 30;
constexpr uint32_t io_power_req(uint32_t port) { return port == 0 || port == 4 ? 1u << 3 : 1u << (2 * port + 3); }
// FUSE_STATUS PG2 distribution done 25: KBL vol 2c part 1 (the SKL PRM marks it reserved; the same display)
inline constexpr uint32_t kFuseStatus = 0x42000, kFusePg2Done = 1u << 25;
inline constexpr uint32_t kCdclkCtl = 0x46000;
// ICL (vol 2c part 2): PWR_WELL_CTL2 power well n request 2n-1, state 2n-2 (p.744); PWR_WELL_CTL_AUX2 and
// PWR_WELL_CTL_DDI2 request 2p+1, state 2p of DDI p (p.734, p.740); FUSE_STATUS PG n done 26-(n-1) (part 1 p.754);
// DBUF_CTL_S1/S2 request 31, state 30 (part 1 p.342); DSSM reference 31:29: 24, 19.2, 38.4 MHz (part 1 p.614)
inline constexpr uint32_t kPwrWellCtlAux2 = 0x45444, kPwrWellCtlDdi2 = 0x45454;
constexpr uint32_t icl_pw_req(uint32_t n) { return 1u << (2 * n - 1); }
constexpr uint32_t icl_fuse_pg(uint32_t n) { return 1u << (27 - n); }
inline constexpr uint32_t kDbufCtlS1 = 0x45008, kDbufCtlS2 = 0x44fe8, kDbufReq = 1u << 31, kDbufState = 1u << 30;
inline constexpr uint32_t kDssm = 0x51004;
// ICL combo PHY DPLL0/1 (part 1 p.489-493) and DPCLKA_CFGCR0 (p.465): DDI A/B clock select 2p+1:2p, clock off 10+p
constexpr uint32_t icl_dpll_enable(uint32_t n) { return 0x46010 + n * 4; }
constexpr uint32_t icl_dpll_cfgcr0(uint32_t n) { return 0x164000 + n * 0x80; }
constexpr uint32_t icl_dpll_cfgcr1(uint32_t n) { return 0x164004 + n * 0x80; }
inline constexpr uint32_t kDpclkaCfgcr0 = 0x164280;
constexpr uint32_t dpclka_off(uint32_t port) { return 1u << (10 + port); }

// PCH panel power sequencer of eDP (SKL vol 2c part 2 p.619-625, BDW the same addresses): PP_CONTROL power state
// target 0, backlight enable 2; PP_STATUS on 31, sequence progress 29:28 (01 up, 10 down); PP_ON_DELAYS T3 28:16 and
// T8 12:0, PP_OFF_DELAYS T10 28:16 and T9 12:0 in 100 us; PP_DIVISOR T12 4:0 in 100 ms, one more than the delay
inline constexpr uint32_t kPpStatus = 0xc7200, kPpControl = 0xc7204, kPpOnDelays = 0xc7208, kPpOffDelays = 0xc720c;
inline constexpr uint32_t kPpDivisor = 0xc7210, kPpOn = 1u << 0, kPpBacklight = 1u << 2;
inline constexpr uint32_t kPpStatusOn = 1u << 31, kPpSeqMask = 3u << 28, kPpSeqDown = 2u << 28;
// Kaby Lake PCH PWM: period in the upper half, duty cycle in the lower half.
inline constexpr uint32_t kPwmCtl = 0xc8250, kPwmPeriodDuty = 0xc8254, kPwmEnable = 1u << 31;
// Cannon Point and later PCHs (CFL, ICL) have no PP_DIVISOR: T12 is PP_CONTROL 8:4 (i915 intel_pps.c:518-523, 1393-1398)
inline constexpr uint32_t kPpCycleShift = 4;

// SKL universal plane 1 and cursor of pipe A (vol 2c part 2 p.558, p.608-612): PLANE_WM levels 0-7 (enable 31,
// lines 18:14, blocks 9:0), PLANE_WM_TRANS, PLANE_BUF_CFG and CUR_BUF_CFG (end 25:16 and start 9:0 in blocks)
inline constexpr uint32_t kPlaneWm = 0x70240, kPlaneWmTrans = 0x70268, kPlaneBufCfg = 0x7027c, kCurBufCfg = 0x7017c;
inline constexpr uint32_t kSklWmEnable = 1u << 31, kSklWmLinesShift = 14;
// GT driver mailbox: interface 0x138124 (run/busy 31, command 7:0, which reads back 0 on success), data0 0x138128 the
// operand and result, data1 0x13812c the high operand, written 0 (SKL vol 12 p.135 cdclk and p.199 latency sequences;
// the SAGV sequence on p.198 names 0x13812c as the interface, which p.135 gives to data1)
inline constexpr uint32_t kPcodeMailbox = 0x138124, kPcodeData0 = 0x138128, kPcodeData1 = 0x13812c, kPcodeBusy = 1u << 31;
inline constexpr uint32_t kPcodeReadLatency = 0x06, kPcodeSagv = 0x21;

// BDW panel fitter, one per pipe (vol 2c PF_CTRL): enable, pipe 30:29, medium filter 0
inline constexpr uint32_t kPfWinPos = 0x68070, kPfWinSize = 0x68074, kPfCtl = 0x68080, kPfPipeStride = 0x800;
// SKL, ICL pipe scaler 1 (vol 2c PS_CTRL): enable, binding 27:25 0 for the pipe, medium filter 0
inline constexpr uint32_t kPsWinPos = 0x68170, kPsWinSize = 0x68174, kPsCtrl = 0x68180, kPsStride = 0x100;
inline constexpr uint32_t kPsPipeStride = 0x800, kScalerEnable = 1u << 31;

// BCS_SWCTRL (vol 2c), masked: Y tiles for the tiled sources and destinations of the legacy blits
inline constexpr uint32_t kBcsSwctrl = 0x22200, kSwctrlTileYSrc = 1u << 0, kSwctrlTileYDst = 1u << 1;

// ---- VLV/CHV display (Gen8 LP): the public CHV PRM has no display volume, values from Linux 7.3 i915 ----

// Display MMIO base and the pipe, transcoder and cursor blocks of pipes A-C (intel_display_device.c:79-109, 158, 181)
inline constexpr uint32_t kVlvBase = 0x180000;                        // intel_display_reg_defs.h:46
inline constexpr uint32_t kChvPipeOff[3] = {0, 0x1000, 0x4000};       // from PIPE_A_OFFSET 0x70000
inline constexpr uint32_t kChvTransOff[3] = {0, 0x1000, 0x3000};      // from TRANSCODER_A_OFFSET 0x60000
inline constexpr uint32_t kChvCursorOff[3] = {0, 0x40, 0x60};         // from CURSOR_A_OFFSET 0x70080

// Primary plane (i9xx_plane_regs.h:14-87), by the pipe block; PIPESRC and timings by the transcoder block
inline constexpr uint32_t kDspLinOff = 0x70184, kDspTileOff = 0x701a4; // DSPSURF, DSPSTRIDE, DSPSURFLIVE as kPlane*
inline constexpr uint32_t kDspRotate180 = 1u << 15, kDspMirror = 1u << 8; // mirror: CHV pipe B only
inline constexpr uint32_t kDspFmtXrgb8888 = 6u << 26;                     // DISP_FORMAT_BGRX888

// Sprites, two per pipe at 0x100 * (2 * pipe + sprite) (intel_sprite_regs.h:229-301)
inline constexpr uint32_t kSpCntr = 0x72180, kSpLinOff = 0x72184, kSpStride = 0x72188, kSpSize = 0x72190;
inline constexpr uint32_t kSpSurf = 0x7219c, kSpTileOff = 0x721a4, kSpStep = 0x100;
inline constexpr uint32_t kSpEnable = 1u << 31, kSpTiled = 1u << 10;

// Cursor (intel_cursor_regs.h:11-45): mode in 5:0, 32 bits per pixel in modes 2, 3 and 7 (64, 128, 256 square)
inline constexpr uint32_t kCurCntr = 0x70080, kCurBase = 0x70084, kCurModeMask = 0x27;

// Pipe state (intel_display_regs.h:869, 1104): TRANSCONF, PIPE_FRMCOUNT_G4X as kPipeConf, kFrameCount
inline constexpr uint32_t kTransEnable = 1u << 31, kTransState = 1u << 30;

// GMCH panel fitter, one for all pipes (intel_pfit_regs.h:10-35)
inline constexpr uint32_t kPfitControl = 0x61230, kPfitEnable = 1u << 31, kPfitPipeShift = 29;

// DPLL and DPLL_MD per pipe (intel_display_regs.h:146-185, 315-349), CBR4 for DPLL_MD of pipes B, C (:1073)
inline constexpr uint32_t kChvDpll[3] = {0x6014, 0x6018, 0x6030}, kChvDpllMd[3] = {0x601c, 0x6020, 0x603c};
inline constexpr uint32_t kDpllVco = 1u << 31, kDpllRefClk = 1u << 29, kDpllVgaDis = 1u << 28, kDpllLock = 1u << 15;
inline constexpr uint32_t kDpllCriClk = 1u << 14, kDpllSscRefChv = 1u << 13, kDpllMdMultShift = 8;
inline constexpr uint32_t kCbr4 = 0x70450;
inline constexpr uint32_t cbr_dpllbmd(uint32_t pipe) { return 1u << (7 + pipe * 11); }

// CHV HDMI B, C, D port control: enable 31, pipe select 25:24 (intel_display_regs.h:645-712); their GMBUS pins
// (intel_gmbus.h:18-21: HDMI D has pin 3 on CHV)
inline constexpr uint32_t kChvHdmi[3] = {0x61140, 0x61160, 0x6116c}, kChvHdmiPin[3] = {5, 4, 3};
inline constexpr uint32_t kChvPortEnable = 1u << 31, kChvPipeSelShift = 24;

// IOSF sideband doorbell (i915_reg.h:155-181)
inline constexpr uint32_t kIosfDoorbell = 0x2100, kIosfData = 0x2104, kIosfAddr = 0x2108, kIosfBusy = 1u << 0;
inline constexpr uint32_t kIosfPortDpio = 0x12, kIosfPortDpio2 = 0x1a, kIosfPortCck = 0x14, kIosfPortPunit = 0x04;

} // namespace fb::gen8::reg
