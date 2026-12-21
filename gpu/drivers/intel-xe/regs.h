// Intel Xe (DG1) MMIO register offsets and fields, as defined by Linux i915 (file:line cited per group)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace fb::xe::reg {

constexpr uint32_t bit(uint32_t n) { return 1u << n; }
constexpr uint32_t masked_en(uint32_t b) { return b << 16 | b; }
constexpr uint32_t masked_dis(uint32_t b) { return b << 16; }
constexpr uint32_t masked_field(uint32_t mask, uint32_t v) { return mask << 16 | v; }

// ---- GT uncore: i915_reg.h:119-123, 738-739; gt/intel_gt_regs.h:54-56, 864-923, 1497-1500 ----
inline constexpr uint32_t kGuCntl = 0x101010, kGuCntlLmemInit = bit(7);
inline constexpr uint32_t kGsmBase = 0x108100, kDsmBase = 0x1080c0;
inline constexpr uint64_t kBdsmMask = 0xfffffffffff00000ull; // GEN11_BDSM_MASK, GENMASK_ULL(63, 20)
// Command streamer timestamp clock (gen11_read_clock_frequency, intel_gt_clock_utils.c)
inline constexpr uint32_t kRpmConfig0 = 0x0d00, kCtcMode = 0xa26c, kTimestampOverride = 0x44074;
inline constexpr uint32_t kRcsTimestamp = 0x2358; // 36 bits, the high dword follows
inline constexpr uint32_t kClInvocationCount = 0x2338, kSoNumPrimsWritten0 = 0x5200; // 64 bits each
inline constexpr uint32_t kSoPrimStorageNeeded0 = 0x5240; // like the one before 64 bits for each of four streams
// Command streamer predicate and general purpose registers, 64 bits each (Mesa genX_cmd_buffer.c, mi_builder.h)
inline constexpr uint32_t kForcewakeMt = 0xa188;              // sanity_check_mmio_access() (intel_uncore.c:2501-2526)
inline constexpr uint32_t kForcewakeRender = 0xa278, kForcewakeAckRender = 0x0d84;
inline constexpr uint32_t kForcewakeGt = 0xa188, kForcewakeAckGt = 0x130044;
inline constexpr uint32_t kForcewakeAckGtMtl = 0x0dfc;        // Xe2/MTL+: FORCEWAKE_ACK_GT_MTL (xe_gt_regs.h:50)
// SR-IOV VF capability register (xe_regs.h:64, xe_sriov.c:42)
inline constexpr uint32_t kVfCap = 0x1901f8, kVfCapVf = bit(0);
inline constexpr uint32_t kForcewakeVdbox0 = 0xa540, kForcewakeAckVdbox0 = 0x0d50;
inline constexpr uint32_t kForcewakeVdbox2 = 0xa548, kForcewakeAckVdbox2 = 0x0d58;
inline constexpr uint32_t kForcewakeVebox0 = 0xa560, kForcewakeAckVebox0 = 0x0d70;
inline constexpr uint32_t kForcewakeKernel = bit(0), kForcewakeKernelFallback = bit(15);
inline constexpr uint32_t kForcewakeAckTimeoutMs = 50; // intel_uncore.c:42

// ---- pcode mailbox: include/drm/intel/intel_pcode_regs.h ----
inline constexpr uint32_t kPcodeMailbox = 0x138124, kPcodeData = 0x138128, kPcodeData1 = 0x13812c;
inline constexpr uint32_t kPcodeReady = bit(31), kPcodeErrorMask = 0xff, kPcodeSuccess = 0;
inline constexpr uint32_t kPcodeDg1Status = 0x7e, kDg1UncoreGetInitStatus = 0, kDg1UncoreInitStatusComplete = 1;

// ---- GSC HECI2 firmware status, raw values for diagnosis only: i915_reg.h:272, 292-299 ----
inline constexpr uint32_t kDg1GscHeci2Base = 0x259000, kHeciFwsts1 = 0xc40, kHeciFwsts2 = 0xc48;

// ---- Display PLLs (display/intel_display_regs.h:2881-3042, intel_dpll_mgr.c:224-235) ----
inline constexpr uint32_t kDssm = 0x51004, kDssmRefShift = 29, kDssmRefMask = 7u << 29; // 0: 24, 1: 19.2, 2: 38.4 MHz
constexpr uint32_t dg1_dpll_enable(uint32_t pll) { return pll < 2 ? 0x46010 + pll * 4 : 0x46030 + (pll - 2) * 4; }
constexpr uint32_t dg1_dpll_cfgcr0(uint32_t pll) { return pll < 2 ? 0x164284 + pll * 8 : 0x16c284 + (pll - 2) * 8; }
constexpr uint32_t dg1_dpll_cfgcr1(uint32_t pll) { return pll < 2 ? 0x164288 + pll * 8 : 0x16c288 + (pll - 2) * 8; }
inline constexpr uint32_t kPllEnable = bit(31), kPllLock = bit(30), kPllPowerEnable = bit(27), kPllPowerState = bit(26);
inline constexpr uint32_t kCfgcr0DcoFracShift = 10, kCfgcr0DcoFracMask = 0x7fffu << 10, kCfgcr0DcoIntMask = 0x3ff;
inline constexpr uint32_t kCfgcr1QdivRatioShift = 10, kCfgcr1QdivRatioMask = 0xffu << 10, kCfgcr1QdivMode = bit(9);
inline constexpr uint32_t kCfgcr1KdivShift = 6, kCfgcr1KdivMask = 7u << 6, kCfgcr1PdivShift = 2, kCfgcr1PdivMask = 0xfu << 2;
// DG1_DPCLKA_CFGCR0: PHY A/B at 0x164280, C/D at 0x16c280; select (phy % 2) * 2, clock off bit (phy % 2) + 10.
constexpr uint32_t dg1_dpclka_cfgcr0(uint32_t phy) { return phy < 2 ? 0x164280 : 0x16c280; }
constexpr uint32_t dg1_dpclka_sel_shift(uint32_t phy) { return (phy % 2) * 2; }
constexpr uint32_t dg1_dpclka_off(uint32_t phy) { return bit((phy % 2) + 10); }

// ---- Display core, power wells, CDCLK, DBUF, MBUS (intel_display_regs.h, skl_watermark_regs.h) ----
inline constexpr uint32_t kGuCntlProtected = 0x10100c, kDePresent = bit(9);     // :9-10
inline constexpr uint32_t kDfsm = 0x51000, kDfsmPipeADisable = bit(30);         // :1748-1761
inline constexpr uint32_t kDcStateEn = 0x45504, kDcStateMask = 0x4000000b;      // DC5/DC6, DC9, DC3CO :3071-3079
inline constexpr uint32_t kNdeRstwrnOpt = 0x46408, kResetPchHandshake = bit(4); // :1735-1737
inline constexpr uint32_t kChickenDcpr2 = 0x46434;                               // :1739-1743, Wa_14011508470 bits 27:24
inline constexpr uint32_t kPchRawclkFreq = 0xc6204, kDg1RawclkValue = 0x10251000; // dg1_rawclk() 38.4 MHz
inline constexpr uint32_t kClkreqPolicy = 0x101038, kClkreqPolicyMemUpOvrd = bit(1); // Wa_14013723622 :3214-3215
inline constexpr uint32_t kClkgateDis0 = 0x46530, kDarbfGatingDis = bit(27);     // Wa_14010480278 :442-443
inline constexpr uint32_t kCpuVgaCntrl = 0x41000, kVgaDispDisable = bit(31);     // intel_vga_regs.h:13-14
inline constexpr uint32_t kFuseStatus = 0x42000;                                  // :2474-2476
constexpr uint32_t fuse_pg(uint32_t pg) { return bit(27 - pg); }
inline constexpr uint32_t kPwrWellCtlMain = 0x45404, kPwrWellCtlAux = 0x45444, kPwrWellCtlDdi = 0x45454; // DRIVER regs
inline constexpr uint32_t kPwrWellCtlMainBios = 0x45400;
constexpr uint32_t pw_req(uint32_t idx) { return bit(idx * 2 + 1); }
constexpr uint32_t pw_state(uint32_t idx) { return bit(idx * 2); }
inline constexpr uint32_t kCdclkCtl = 0x46000, kCdclkDecimalMask = 0x7ff, kCd2xDivShift = 22;
constexpr uint32_t cdclk_cd2x_pipe(uint32_t pipe) { return pipe << 20; }
inline constexpr uint32_t kCd2xPipeNone = 7u << 19;
inline constexpr uint32_t kDePllEnable = 0x46070, kDePllPllEnable = bit(31), kDePllLock = bit(30), kDePllRatioMask = 0xff;
inline constexpr uint32_t kPcodeReadMemLatency = 0x6, kPcodeReadSagvBlockTime = 0x23; // intel_pcode_regs.h:29,98
inline constexpr uint32_t kPcodeCdclkControl = 0x7, kCdclkPrepareForChange = 0x3, kCdclkReadyForChange = 0x1;
inline constexpr uint32_t kDbufCtlS0 = 0x45008, kDbufCtlS1 = 0x44fe8;
inline constexpr uint32_t kDbufPowerRequest = bit(31), kDbufPowerState = bit(30), kDbufTrackerMask = 0x1fu << 19;
inline constexpr uint32_t kMbusAbox0 = 0x45038, kMbusAbox1 = 0x45048, kMbusAbox2 = 0x4504c;
inline constexpr uint32_t kMbusAboxMask = 3u << 20 | 0xfu << 16 | 0x1fu << 8 | 0x1fu;
inline constexpr uint32_t kMbusAboxValue = 1u << 20 | 1u << 16 | 16u << 8 | 16u; // icl_mbus_init()
inline constexpr uint32_t kBwBuddy1Ctl = 0x45140, kBwBuddy2Ctl = 0x45150, kBwBuddyDisable = bit(31);

// ---- Combo PHY (intel_combo_phy_regs.h:11-155, intel_display_regs.h:3173-3180) ----
constexpr uint32_t combo_phy_base(uint32_t phy) {
    return phy == 0 ? 0x162000 : phy == 1 ? 0x6c000 : phy == 2 ? 0x160000 : 0x161000;
}
inline constexpr uint32_t kPhyClDw5 = 0x14, kPhyClDw10 = 0x28, kPhyCompDw0 = 0x100, kPhyCompDw1 = 0x104;
inline constexpr uint32_t kPhyCompDw3 = 0x10c, kPhyCompDw8 = 0x120, kPhyCompDw9 = 0x124, kPhyCompDw10 = 0x128;
inline constexpr uint32_t kPhyPcsDw1Grp = 0x604, kPhyPcsDw1Ln0 = 0x804;
inline constexpr uint32_t kPhyTxGrp = 0x680; // TX_DWn group: + 4n
constexpr uint32_t phy_tx_ln(uint32_t ln) { return 0x880 + ln * 0x100; }
inline constexpr uint32_t kClPowerDownEnable = bit(4), kSusClockConfig = 3, kCompInit = bit(31), kIrefgen = bit(24);
inline constexpr uint32_t kProcessVoltageMask = 0x1f000000;
inline constexpr uint32_t kDccModeSelectMask = 3u << 20, kCommonKeeperEn = bit(26);
inline constexpr uint32_t kOdccClkSel = bit(31), kOdccDivSelMask = 3u << 29, kOdccDivSel2 = 1u << 29;
constexpr uint32_t phy_misc(uint32_t phy) { return 0x64c00 + phy * 4; }
inline constexpr uint32_t kDeIoCompPwrDown = bit(23);
inline constexpr uint32_t kTxLoadgenSelect = bit(31), kTxPostCursor1Shift = 12, kTxPostCursor2Shift = 6;
inline constexpr uint32_t kTxTrainingEn = bit(31), kTxTap2Dis = bit(30), kTxTap3Dis = bit(29), kTxCursorProgram = bit(26);
inline constexpr uint32_t kTxCoeffPolarity = bit(25), kTxScalingModeShift = 18, kTxRtermShift = 3;
inline constexpr uint32_t kTxSwingUpper = bit(15), kTxSwingLowerShift = 11, kTxRcompScalarMask = 0xff;
inline constexpr uint32_t kTxNScalarShift = 24, kTxNScalarMask = 0x7fu << 24;

// ---- DDI, transcoder DDI function, DP transport (intel_display_regs.h:2479-2627, 2719-2726) ----
constexpr uint32_t ddi_buf_ctl(uint32_t port) { return 0x64000 + port * 0x100; }
inline constexpr uint32_t kDdiBufEnable = bit(31), kDdiBufIsIdle = bit(7), kDdiPortWidthShift = 1;
constexpr uint32_t ddi_port_width(uint32_t lanes) { return (lanes == 3 ? 4 : lanes - 1) << 1; }
constexpr uint32_t trans_clk_sel(uint32_t trans) { return 0x46140 + trans * 4; }
constexpr uint32_t tgl_trans_clk_sel_port(uint32_t port) { return (port + 1) << 28; }
constexpr uint32_t trans_ddi_func_ctl(uint32_t t) { return 0x60400 + t * 0x1000; }
constexpr uint32_t trans_ddi_func_ctl2(uint32_t t) { return 0x60404 + t * 0x1000; }
inline constexpr uint32_t kTransDdiEnable = bit(31), kTransDdiPortMask = 0xfu << 27;
constexpr uint32_t tgl_trans_ddi_port(uint32_t port) { return (port + 1) << 27; }
inline constexpr uint32_t kTransDdiModeHdmi = 0u << 24, kTransDdiModeDvi = 1u << 24, kTransDdiModeDpSst = 2u << 24;
inline constexpr uint32_t kTransDdiModeMask = 7u << 24, kTransDdiBpc8 = 0u << 20, kTransDdiPvsync = bit(17);
inline constexpr uint32_t kTransDdiPhsync = bit(16);
constexpr uint32_t dp_tp_ctl(uint32_t t) { return 0x60540 + t * 0x1000; }
constexpr uint32_t dp_tp_status(uint32_t t) { return 0x60544 + t * 0x1000; }
inline constexpr uint32_t kDpTpEnable = bit(31), kDpTpEnhancedFrame = bit(18), kDpTpTrainMask = 7u << 8;
inline constexpr uint32_t kDpTpPat1 = 0u << 8, kDpTpPat2 = 1u << 8, kDpTpIdle = 2u << 8, kDpTpNormal = 3u << 8;
inline constexpr uint32_t kDpTpPat3 = 4u << 8, kDpTpPat4 = 5u << 8, kDpTpStatusIdleDone = bit(25);
// DP M/N per transcoder (intel_display_regs.h:1171-1193): LINK_N1 is written last.
constexpr uint32_t trans_data_m1(uint32_t t) { return 0x60030 + t * 0x1000; }
constexpr uint32_t trans_data_n1(uint32_t t) { return 0x60034 + t * 0x1000; }
constexpr uint32_t trans_link_m1(uint32_t t) { return 0x60040 + t * 0x1000; }
constexpr uint32_t trans_link_n1(uint32_t t) { return 0x60044 + t * 0x1000; }
inline constexpr uint32_t kTuSizeShift = 25;

// ---- DP AUX (intel_dp_aux_regs.h:24-87) ----
constexpr uint32_t dp_aux_ch_ctl(uint32_t ch) { return 0x64010 + ch * 0x100; }
constexpr uint32_t dp_aux_ch_data(uint32_t ch, uint32_t i) { return 0x64014 + ch * 0x100 + i * 4; }
inline constexpr uint32_t kAuxSendBusy = bit(31), kAuxDone = bit(30), kAuxTimeOutError = bit(28);
inline constexpr uint32_t kAuxTimeOutMax = 3u << 26, kAuxReceiveError = bit(25), kAuxSizeShift = 20, kAuxSizeMask = 0x1fu << 20;
inline constexpr uint32_t kAuxFwSyncShift = 5;

// ---- South display hotplug (intel_display_regs.h:1890-1988, 3108-3120) ----
inline constexpr uint32_t kSdeIsr = 0xc4000, kShotplugCtlDdi = 0xc4030, kShpdFilterCnt = 0xc4038, kShpdFilter250 = 0xf8;
constexpr uint32_t sde_ddi_hotplug(uint32_t pin) { return bit(16 + pin); }
constexpr uint32_t shotplug_ddi_enable(uint32_t pin) { return 0x8u << (pin * 4); }
inline constexpr uint32_t kSouthChicken1 = 0xc2000, kInvertDdiAtoDHpd = 0xfu << 15;

} // namespace fb::xe::reg
