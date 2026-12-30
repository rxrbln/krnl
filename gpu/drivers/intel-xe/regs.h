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
// Integrated parts (TGL vol 2c "GMCH Graphics Control", "GFX_FLSH_CNT", "Mirror of GT VEBOX and VDBOX Disable")
inline constexpr uint32_t kGgc = 0x108040, kGgcGgmsShift = 6, kGgcGmsShift = 8;
inline constexpr uint32_t kGfxFlshCnt = 0x101008;
inline constexpr uint32_t kVdboxVeboxDisable = 0x9140, kVeboxDisableShift = 16;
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
// VF -> GuC MMIO HXG mailbox: 4 scratch registers and the host interrupt (xe_guc_regs.h VF_SW_FLAG, GUC_HOST_INTERRUPT)
inline constexpr uint32_t kVfSwFlag = 0x190240, kVfSwFlags = 4, kVfGucInterrupt = 0x1901f0;
// HXG message header (abi/guc_messages_abi.h): origin bit 31, type 30:28, data 27:0
inline constexpr uint32_t kHxgOrigin = bit(31), kHxgTypeShift = 28, kHxgData0Mask = 0xfffffffu;
inline constexpr uint32_t kHxgTypeRequest = 0, kHxgTypeEvent = 1, kHxgTypeFastRequest = 2, kHxgTypeBusy = 3,
                          kHxgTypeRetry = 5, kHxgTypeFailure = 6, kHxgTypeSuccess = 7;
inline constexpr uint32_t kHxgFailureError = 0xffff, kHxgFailureHintShift = 16;
// VF2GUC MMIO actions (abi/guc_actions_sriov_abi.h) and KLV keys (abi/guc_klvs_abi.h)
inline constexpr uint32_t kGucActionVfMatchVersion = 0x5500, kGucActionVfReset = 0x5507,
                          kGucActionVfQuerySingleKlv = 0x5509;
inline constexpr uint32_t kKlvGmdId = 0x3000; // GUC_KLV_GLOBAL_CFG_GMD_ID
inline constexpr uint32_t kKlvVfGgttStart = 0x0001, kKlvVfGgttSize = 0x0002, kKlvVfLmemSize = 0x0003,
                          kKlvVfNumContexts = 0x0004, kKlvVfTileMask = 0x0005, kKlvVfNumDoorbells = 0x0006;
// GuC command transport buffers (xe_guc_ct.c, abi/guc_communication_ctb_abi.h): descriptor at 0 (H2G) / 2 KiB (G2H),
// command rings at 4 KiB; the CT header holds fence 31:16, format 15:12 and the HXG dword count 7:0
inline constexpr uint32_t kCtbDescSize = 2048, kCtbBufOffset = 4096, kCtbH2gDwords = 4096, kCtbG2hDwords = 32768;
inline constexpr uint32_t kCtbFenceUntracked = bit(15);
// HOST2GUC_SELF_CFG KLV keys for the CTB descriptors, rings and sizes (abi/guc_klvs_abi.h)
inline constexpr uint32_t kKlvSelfCfgH2gCtbAddr = 0x0902, kKlvSelfCfgH2gCtbDesc = 0x0903, kKlvSelfCfgH2gCtbSize = 0x0904;
inline constexpr uint32_t kKlvSelfCfgG2hCtbAddr = 0x0905, kKlvSelfCfgG2hCtbDesc = 0x0906, kKlvSelfCfgG2hCtbSize = 0x0907;
// H2G actions over the CTB and G2H events (abi/guc_actions_abi.h, abi/guc_scheduler_abi.h)
inline constexpr uint32_t kGucActionSelfCfg = 0x0508, kGucActionControlCtb = 0x4509;
inline constexpr uint32_t kGucActionRegisterContext = 0x4502, kGucActionDeregisterContext = 0x4503,
                          kGucActionDeregisterContextDone = 0x4504, kGucActionUpdateContextPolicies = 0x100B;
inline constexpr uint32_t kGucActionSchedContext = 0x1000, kGucActionSchedContextModeSet = 0x1001,
                          kGucActionSchedContextModeDone = 0x1002;
inline constexpr uint32_t kGucActionNotifyMemoryCatError = 0x6000, kGucActionReportPageFaultReqDesc = 0x6002;
inline constexpr uint32_t kGucActionTlbInvalidation = 0x7000, kGucActionTlbInvalidationDone = 0x7001,
                          kGucActionNotifyContextReset = 0x7005;
inline constexpr uint32_t kGucTlbInvalFull = 0, kGucTlbInvalGuc = 3, kGucTlbInvalFlushCache = bit(31);
inline constexpr uint32_t kGucContextEnable = 1, kGucContextDisable = 0, kGucClientPriorityKmdNormal = 2;
inline constexpr uint32_t kGucKlvExecutionQuantum = 0x2001, kGucKlvPreemptionTimeout = 0x2002,
                          kGucKlvSchedulingPriority = 0x2003, kGucKlvSlpmGtFrequency = 0x2005;
inline constexpr uint32_t kGucClassRender = 0, kGucClassVideo = 1, kGucClassBlitter = 3, kGucCtxFlagKmd = 1;
// LRC descriptor flags passed to GuC as hwlrca (xe_lrc.c): valid, 64-bit legacy context, PPGTT (privileged) mode
inline constexpr uint64_t kLrcDescValid = 1, kLrcDescAddr64 = 3ull << 3, kLrcDescPrivilege = 1ull << 8;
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
// DPLL_ENABLE and CFGCR fields: drivers/intel-common/combo_phy.h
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

// ---- Display 14 core (intel_display_regs.h, skl_watermark_regs.h) ----
inline constexpr uint32_t kHoldPhyLatches = bit(21) | bit(20);                    // DC_STATE_EN :3075-3076
inline constexpr uint32_t kResetPicaHandshake = bit(6);                           // NDE_RSTWRN_OPT :1736
inline constexpr uint32_t kSouthDspclkGateD = 0xc2020, kPchDpmgunitGateDis = bit(15); // :3135-3139, Wa_14011294188
inline constexpr uint32_t kChickenDcpr3 = 0x46438, kDmdRspTimeoutDisable = bit(19); // :1745-1746, Wa_14016740474
inline constexpr uint32_t kPwIdxPipeA = 5;                                        // XELPD_PW_CTL_IDX_PW_A..D :2400-2403
inline constexpr uint32_t kClkgateDisDssdsc = 0x46548;                            // :2459-2463, Wa_22021048059
constexpr uint32_t dss_pipe_gating_dis(uint32_t pipe) { return bit(25 + 2 * pipe); }
inline constexpr uint32_t kCdclkSquashCtl = 0x46008, kSquashEnable = bit(31), kSquashWindow16 = 0xfu << 24; // :2793-2799
inline constexpr uint32_t kDePllFreqReq = bit(23), kDePllFreqReqAck = bit(22);  // :3065-3066
inline constexpr uint32_t kCd2xDivMask = 3u << 22;
inline constexpr uint32_t kPmdemandReq0 = 0x45230, kPmdemandReq1 = 0x45234, kPmdemandReqEnable = bit(31); // :1603-1616
inline constexpr uint32_t kDcprStatus1 = 0x46440, kPmdemandInflight = bit(26);   // :1618-1619
constexpr uint32_t dbuf_ctl(uint32_t slice) {                                    // skl_watermark_regs.h:56-64
    return slice == 0 ? 0x45008 : slice == 1 ? 0x44fe8 : 0x44300 + (slice - 2) * 4;
}
constexpr uint32_t bw_buddy_ctl(uint32_t abox) { return 0x45130 + abox * 0x10; } // :1720-1733
constexpr uint32_t bw_buddy_page_mask(uint32_t abox) { return 0x45134 + abox * 0x10; }
inline constexpr uint32_t kMemSsInfoGlobal = 0x45700;                             // :3230-3234
inline constexpr uint32_t kMtlLatency[] = {0x45780, 0x45784, 0x45788}, kMtlLatencySagv = 0x4578c; // skl_watermark_regs.h:74-81
// MBUS join (skl_watermark_regs.h:15-42, 71): 1x4 hashing, join pipe select none while the pipe is modeset
inline constexpr uint32_t kMbusCtl = 0x4438c, kMbusJoin = bit(31), kMbusHashing1x4 = bit(30), kMbusJoinPipeMask = 7u << 26;
inline constexpr uint32_t kMbusJoinPipeNone = 7u << 26, kDbufMinTrackerMask = 7u << 16;
// PIPE_MBUS_DBOX_CTL display 14.00, pipe A alone in its bank: I 2, B2B 16/1, regulate, BW 8 credits, B 0xa, A 12/8
inline constexpr uint32_t kPipeMbusDboxCtlA = 0x7003c, kMbusDbox14Joined = 0x0103ca4c, kMbusDbox14 = 0x0103ca48;

// ---- Display 14 CX0 PHY port registers (intel_cx0_phy_regs.h:11-224): ports A/B at 0x100, TC1.. at 0x200 stride ----
constexpr uint32_t xelpdp_port(uint32_t port, uint32_t a, uint32_t usbc1) {
    return port < 3 ? a + port * 0x100 : usbc1 + (port - 3) * 0x200;
}
constexpr uint32_t ddi_clk_valfreq(uint32_t port) { return 0x64030 + port * 0x100; }
constexpr uint32_t m2p_msgbus_ctl(uint32_t port, uint32_t lane) { return xelpdp_port(port, 0x64040, 0x16f240) + lane * 4; }
constexpr uint32_t p2m_msgbus_status(uint32_t port, uint32_t lane) { return m2p_msgbus_ctl(port, lane) + 8; }
inline constexpr uint32_t kM2pPending = bit(31), kM2pWriteUncommitted = 1u << 27, kM2pWriteCommitted = 2u << 27;
inline constexpr uint32_t kM2pRead = 3u << 27, kM2pReset = bit(15), kM2pAddrMask = 0xfff;
inline constexpr uint32_t kP2mReady = bit(31), kP2mReadAck = 4, kP2mWriteAck = 5, kP2mError = bit(15);
constexpr uint32_t port_buf_ctl1(uint32_t port) { return xelpdp_port(port, 0x64004, 0x16f200); }
constexpr uint32_t port_buf_ctl2(uint32_t port) { return port_buf_ctl1(port) + 4; }
constexpr uint32_t port_buf_ctl3(uint32_t port) { return port_buf_ctl1(port) + 8; }
inline constexpr uint32_t kSocPhyReady = bit(24), kPortReversal = bit(16), kTcPhyOwnership = bit(6);
inline constexpr uint32_t kPortBufD2dEnable = bit(29), kPortBufD2dState = bit(28), kPortBufDataWidthMask = 3u << 18;
inline constexpr uint32_t kPortBufIoSelectTbt = bit(11), kPortBufPhyIdle = bit(7), kPortBufWidthMask = 7u << 1;
inline constexpr uint32_t kTcssPowerRequest = bit(5), kTcssPowerState = bit(4);
constexpr uint32_t lane_pipe_reset(uint32_t lane) { return bit(31 - lane); }
constexpr uint32_t lane_phy_status(uint32_t lane) { return bit(29 - lane); }
constexpr uint32_t lane_pd_update(uint32_t lane) { return bit(25 - lane); }
constexpr uint32_t lane_pd_state(uint32_t lane, uint32_t v) { return v << (20 - 4 * lane); }
inline constexpr uint32_t kPowerStateReadyMask = 0xf0, kPowerStateActiveMask = 0xf, kLaneStaggerMask = 0xff00;
inline constexpr uint32_t kP0Active = 0, kP2Ready = 2, kP2Reset = 2, kP2pgDisable = 9, kP4pgDisable = 0xc;
constexpr uint32_t msgbus_timer(uint32_t port, uint32_t lane) { return xelpdp_port(port, 0x640d8, 0x16f258) + lane * 4; }
inline constexpr uint32_t kMsgbusTimerMask = 0xffffff, kMsgbusTimerVal = 0xa000;
constexpr uint32_t port_clock_ctl(uint32_t port) { return xelpdp_port(port, 0x640e0, 0x16f260); }
constexpr uint32_t pclk_pll_req(uint32_t lane) { return bit(31 - 4 * lane); }
constexpr uint32_t pclk_pll_ack(uint32_t lane) { return bit(30 - 4 * lane); }
constexpr uint32_t pclk_refclk_req(uint32_t lane) { return bit(29 - 4 * lane); }
constexpr uint32_t pclk_refclk_ack(uint32_t lane) { return bit(28 - 4 * lane); }
inline constexpr uint32_t kDdiClockSelMask = 0xfu << 12, kDdiClockSelMaxPclk = 8u << 12, kDdiClockSelDiv18 = 9u << 12;
inline constexpr uint32_t kForwardClockUngate = bit(10), kLane1PhyClockSel = bit(8), kSscPllA = bit(1), kSscPllB = bit(0);
// PHY registers behind the message bus (intel_cx0_phy_regs.h:231-379)
inline constexpr uint16_t kC10Pll0 = 0xc00, kC10Cmn0 = 0xc20, kC10Cmn3 = 0xc23, kC10Tx0 = 0xc30, kC10Tx1 = 0xc31;
inline constexpr uint16_t kC10VdrControl1 = 0xc70, kCx0CustomWidth = 0xd02, kC10VdrOvrd = 0xd71, kCx0VdrOvrd = 0xd80;
inline constexpr uint8_t kC10MsgbusAccess = 4, kC10MasterLane = 2, kC10UpdateCfg = 1, kC10OvrdTx1 = 1, kC10OvrdTx2 = 4;
inline constexpr uint8_t kC10Pll0FracEn = 0x10, kOvrdLevelMask = 0x3f, kTxvboostMask = 0xe0, kTermctlMask = 0xe0;
constexpr uint16_t cx0_tx_control(uint32_t tx, uint32_t control) { return static_cast<uint16_t>(0x400 + (tx - 1) * 0x200 + control); }
inline constexpr uint8_t kDisableSingleTx = 0x40;
inline constexpr uint16_t kC20WrAddrL = 0xc02, kC20WrAddrH = 0xc03, kC20WrDataL = 0xc04, kC20WrDataH = 0xc05;
inline constexpr uint16_t kC20RdAddrL = 0xc06, kC20RdAddrH = 0xc07, kC20RdDataL = 0xc08, kC20RdDataH = 0xc09;
inline constexpr uint16_t kC20SerdesRate = 0xd00, kC20HdmiRate = 0xd01;
inline constexpr uint8_t kC20IsHdmiFrl = 0x80, kC20IsDp = 0x40, kC20DpRateMask = 0x1e, kC20ContextToggle = 1;
inline constexpr uint16_t kC20TxCntx[2] = {0xcf2e, 0xcf2a}, kC20CmnCntx[2] = {0xcdaa, 0xcda5}; // context A, B; - index
inline constexpr uint16_t kC20MpllaCntx[2] = {0xccf0, 0xcce5}, kC20MpllbCntx[2] = {0xcb5a, 0xcb4e};
inline constexpr uint16_t kC20UseMpllb = 0x80;

// ---- Combo PHY: drivers/intel-common/combo_phy.h ----

// ---- DDI, transcoder DDI function, DP transport (intel_display_regs.h:2479-2627, 2719-2726) ----
constexpr uint32_t ddi_buf_ctl(uint32_t port) { return 0x64000 + port * 0x100; }
inline constexpr uint32_t kDdiBufEnable = bit(31), kDdiBufReversal = bit(16), kDdiBufIsIdle = bit(7), kDdiPortWidthShift = 1;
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
constexpr uint32_t trans_dp2_ctl(uint32_t t) { return 0x600a0 + t * 0x1000; }
constexpr uint32_t trans_set_context_latency(uint32_t t) { return 0x6007c + t * 0x1000; }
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

// ---- DP AUX: skl_get_aux_send_ctl(): interrupt, 1600 us timeout, fast wake sync 18 and sync 32 pulses
// (intel_dp_aux.c:153-235, intel_dp_aux_regs.h:24-87) ----
inline constexpr uint32_t kAuxSendSkl = bit(29) | 3u << 26 | (18 - 1) << 5 | (32 - 1);
inline constexpr uint32_t kAuxXelpdpPowerRequest = bit(19), kAuxXelpdpPowerStatus = bit(18); // :60-61

// ---- South display hotplug (intel_display_regs.h:1890-1988, 3108-3120) ----
inline constexpr uint32_t kSdeIsr = 0xc4000, kShotplugCtlDdi = 0xc4030, kShpdFilterCnt = 0xc4038, kShpdFilter250 = 0xf8;
constexpr uint32_t sde_ddi_hotplug(uint32_t pin) { return bit(16 + pin); }
constexpr uint32_t shotplug_ddi_enable(uint32_t pin) { return 0x8u << (pin * 4); }
inline constexpr uint32_t kSouthChicken1 = 0xc2000, kInvertDdiAtoDHpd = 0xfu << 15;
// MTP: DDI A-C, TC1-TC4, DDI D (MTP position) and E inverted (intel_display_regs.h:3108-3120)
inline constexpr uint32_t kInvertMtpHpd = 7u << 15 | 0x3fu << 23;
// Display 14 Type-C live status and detection (intel_display_regs.h:1578-1601, 1888-1984, 3197-3212)
inline constexpr uint32_t kPicaIsr = 0x16fe50, kShotplugCtlTc = 0xc4034;
constexpr uint32_t pica_dp_alt(uint32_t tc) { return bit(16 + tc); }
constexpr uint32_t pica_tbt(uint32_t tc) { return bit(tc); }
constexpr uint32_t sde_tc_hotplug(uint32_t tc) { return bit(24 + tc); }
constexpr uint32_t shotplug_tc_enable(uint32_t tc) { return 0x8u << (tc * 4); }
constexpr uint32_t port_hotplug_ctl(uint32_t tc) { return 0x16f270 + tc * 0x200; }
inline constexpr uint32_t kTbtHotplugEnable = bit(6), kDpAltHotplugEnable = bit(2), kHotplugSticky = 0x33;
constexpr uint32_t tcss_ddi_status(uint32_t tc) { return 0x161500 + tc * 4; }
inline constexpr uint32_t kTcssDdiReady = bit(2);
// PORT_TX_DFLEXPA1 of the modular FIA: two ports per FIA, a 4 bit pin assignment each
constexpr uint32_t port_tx_dflexpa1(uint32_t tc) { return (tc / 2 ? 0x16e000 : 0x163000) + 0x880; }
constexpr uint32_t dp_pin_shift(uint32_t tc) { return tc % 2 * 4; }

} // namespace fb::xe::reg
