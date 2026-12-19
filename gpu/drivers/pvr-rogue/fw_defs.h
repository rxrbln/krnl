// PowerVR Rogue (BXE-4-32, JH7110) firmware boot layout and register constants
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Values transcribed from the StarFive DDK 1.19 headers for
// rgxconfig_km_36.V.54.182.h (BXE-4-32).  Host tests check the sizes and
// offsets so a transcription error cannot silently break the handshake.

#pragma once

#include <stdint.h>

namespace pvr::rogue::fw {

// Firmware heap: 32 MiB at MIPS 0xc0000000, config heap is the top 192 KiB.
constexpr uint32_t kMipsHeapBase = 0xC0000000u;
constexpr uint32_t kBlockSize = 4096u;
constexpr uint32_t kFwRawHeapSize = 0x02000000u;
constexpr uint32_t kFwHeapMask = kFwRawHeapSize - 1u;
constexpr uint32_t kFwConfigHeapSize = 0x00030000u;
constexpr uint32_t kFwConfigHeapOffset = kFwRawHeapSize - kFwConfigHeapSize; // 0x1fd0000
constexpr uint32_t kFwConfigHeapAddr = kMipsHeapBase + kFwConfigHeapOffset;

// The three config-heap objects are one 64 KiB PMR each.
constexpr uint32_t kConfigGranularity = 0x10000u;
constexpr uint32_t kConfigConnectionCtlOffset = 0u;
constexpr uint32_t kConfigOsInitOffset = kConfigGranularity;
constexpr uint32_t kConfigSysInitOffset = 2u * kConfigGranularity;

// MIPS page table.  The DDK maps the 32 KiB table as two 16 KiB chunks.
constexpr uint32_t kMipsPtLog2PageSize = 14u;
constexpr uint32_t kMipsPtNumPages = 2u;
constexpr uint32_t kMipsPtBytes = 0x8000u;
constexpr uint32_t kMipsPtEntries = kMipsPtBytes / 4u;
constexpr uint32_t kMipsPtePfnMask = 0x3FFFFFC0u;
constexpr uint32_t kMipsPteFlags = 0x17u; // uncached, dirty, valid, global

// Boot data (RGXMIPSFW_BOOT_DATA) offsets inside the MIPS_BOOT_DATA section.
constexpr uint32_t kBootDataSize = 64u;
constexpr uint32_t kBootDataStackPhys = 0u;
constexpr uint32_t kBootDataRegBase = 8u;
constexpr uint32_t kBootDataPtPhys = 16u;
constexpr uint32_t kBootDataPtLog2PageSize = 48u;
constexpr uint32_t kBootDataPtNumPages = 52u;
constexpr uint32_t kBootDataReserved1 = 56u;
constexpr uint32_t kBootDataReserved2 = 60u;
constexpr uint32_t kBootErrStateOffset = 0x100u;
constexpr uint32_t kBootStageOffset = 0x400u;

// Auxiliary main-heap area: 128 KiB at offset 0x100000.
constexpr uint32_t kAuxHeapOffset = 0x100000u;
constexpr uint32_t kAuxBlockPages = 32u;
constexpr uint32_t kAuxBlockBytes = kAuxBlockPages * kBlockSize;
constexpr uint32_t kAuxFaultPage = 0x0000u;
constexpr uint32_t kAuxOsData = 0x1000u;
constexpr uint32_t kAuxSysData = 0x2000u;
constexpr uint32_t kAuxHwrInfoBuf = 0x3000u;
constexpr uint32_t kAuxTraceBuf = 0x4000u;
constexpr uint32_t kAuxGpuUtil = 0x5000u;
constexpr uint32_t kAuxRuntimeCfg = 0x9000u;
constexpr uint32_t kAuxKccbCtl = 0xA000u;
constexpr uint32_t kAuxKccb = 0xA100u;
constexpr uint32_t kAuxKccbRtn = 0xD000u;
constexpr uint32_t kAuxFwccbCtl = 0xE000u;
constexpr uint32_t kAuxFwccb = 0xE100u;
constexpr uint32_t kAuxPowerSync = 0xF000u;

constexpr uint32_t kKccbSizeLog2 = 7u; // PVRSRV_APPHINT_KCCB_SIZE_LOG2
constexpr uint32_t kKccbNumCmds = 1u << kKccbSizeLog2;
constexpr uint32_t kKccbCmdSize = 88u;
constexpr uint32_t kKccbBytes = kKccbNumCmds * kKccbCmdSize;
constexpr uint32_t kKccbRtnBytes = kKccbNumCmds * 4u;
constexpr uint32_t kFwccbSizeLog2 = 5u; // !SUPPORT_PDVFS
constexpr uint32_t kFwccbNumCmds = 1u << kFwccbSizeLog2;
constexpr uint32_t kFwccbCmdSize = 88u;
constexpr uint32_t kFwccbBytes = kFwccbNumCmds * kFwccbCmdSize;

// Firmware interface structure sizes and field offsets (DDK 1.19 build config).
constexpr uint32_t kConnSize = 16u;
constexpr uint32_t kConnFwState = 0u;
constexpr uint32_t kConnOsState = 4u;
constexpr uint32_t kConnAliveFwToken = 8u;
constexpr uint32_t kConnAliveOsToken = 12u;
constexpr uint32_t kConnFwOffline = 0u;
constexpr uint32_t kConnFwReady = 1u;
constexpr uint32_t kConnFwActive = 2u;
constexpr uint32_t kConnOsOffline = 0u;
constexpr uint32_t kConnOsReady = 1u;
constexpr uint32_t kConnOsActive = 2u;

constexpr uint32_t kOsInitSize = 104u;
constexpr uint32_t kOsInitKccbCtl = 0u;
constexpr uint32_t kOsInitKccb = 4u;
constexpr uint32_t kOsInitKccbRtn = 8u;
constexpr uint32_t kOsInitFwccbCtl = 12u;
constexpr uint32_t kOsInitFwccb = 16u;
constexpr uint32_t kOsInitWorkEstCtl = 20u;
constexpr uint32_t kOsInitWorkEstCcb = 24u;
constexpr uint32_t kOsInitHwrInfoBuf = 28u;
constexpr uint32_t kOsInitHwrDebugDumpLimit = 32u;
constexpr uint32_t kOsInitOsData = 36u;
constexpr uint32_t kOsInitCompChecks = 40u;

constexpr uint32_t kCompSize = 64u;
constexpr uint32_t kCompHwBvnc = 0u;
constexpr uint32_t kCompFwBvnc = 16u;
constexpr uint32_t kCompFwProcVer = 32u;
constexpr uint32_t kCompDdkVer = 36u;
constexpr uint32_t kCompDdkBuild = 40u;
constexpr uint32_t kCompBuildOpts = 44u;
constexpr uint32_t kCompInitOpts = 48u;
constexpr uint32_t kCompUpdated = 56u;
constexpr uint32_t kCompBvncLayout = 0u;
constexpr uint32_t kCompBvncValue = 8u;
constexpr uint32_t kCompLayoutVersion = 3u;

constexpr uint32_t kSysInitSize = 1104u;
constexpr uint32_t kSysInitMipsState = 0u;
constexpr uint32_t kSysInitFaultPhys = 560u;
constexpr uint32_t kSysInitPdsExecBase = 568u;
constexpr uint32_t kSysInitUscExecBase = 576u;
constexpr uint32_t kSysInitFbcdcBase = 584u;
constexpr uint32_t kSysInitFbcdcLargeBase = 592u;
constexpr uint32_t kSysInitTextureHeapBase = 600u;
constexpr uint32_t kSysInitRuntimeCfg = 876u;
constexpr uint32_t kSysInitTraceBufCtl = 880u;
constexpr uint32_t kSysInitFwSysData = 884u;
constexpr uint32_t kSysInitGpuUtilCb = 888u;
constexpr uint32_t kSysInitAlignChecks = 900u;
constexpr uint32_t kSysInitInitialCoreClockSpeed = 904u;
constexpr uint32_t kSysInitInitialActivePmLatency = 908u;
constexpr uint32_t kSysInitFirmwareStarted = 912u;
constexpr uint32_t kSysInitMarkerVal = 916u;
constexpr uint32_t kSysInitFirmwareStartedTimestamp = 920u;
constexpr uint32_t kSysInitJonesDisableMask = 924u;
constexpr uint32_t kSysInitFirmwarePerf = 928u;
constexpr uint32_t kSysInitCoreClockRate = 932u;
constexpr uint32_t kSysInitGpioValidationMode = 936u;
constexpr uint32_t kSysInitBvncKmFeatureFlags = 940u;
constexpr uint32_t kSysInitTfbcCompressionControl = 1100u;

constexpr uint64_t kPdsExecHeapBase = 0xDA00000000ULL;
constexpr uint64_t kUscExecHeapBase = 0xE000000000ULL;
constexpr uint64_t kFbcdcHeapBase = 0xEC00000000ULL;
constexpr uint64_t kFbcdcLargeHeapBase = 0xEC40000000ULL;
constexpr uint64_t kTextureHeapBase = 0xF000000000ULL;

constexpr uint32_t kOsDataSourceSize = 576u;
constexpr uint32_t kOsDataFwConfigFlags = 0u;
constexpr uint32_t kOsDataPowerSync = 568u;
constexpr uint32_t kOsDataConfigFlagsValue = 0x0Fu; // OS_CTXSWITCH_DM_ALL

constexpr uint32_t kSysDataSourceSize = 3608u;
constexpr uint32_t kSysDataConfigFlags = 0u;
constexpr uint32_t kSysDataPowState = 8u;
constexpr uint32_t kSysDataFwFaults = 3536u;
constexpr uint32_t kSysDataHwrStateFlags = 3560u;
constexpr uint32_t kSysDataPowOff = 0u;
constexpr uint32_t kSysDataPowOn = 1u;
constexpr uint32_t kSysDataPowIdle = 3u;

constexpr uint32_t kTraceBufSize = 448u;
constexpr uint32_t kTraceBufLogType = 0u;
constexpr uint32_t kTraceBufSpaces = 8u;
constexpr uint32_t kTraceBufSizeDwords = 440u;
constexpr uint32_t kTraceBufFlags = 444u;
constexpr uint32_t kTraceSpaceSize = 432u;
constexpr uint32_t kTraceSpacePointer = 0u;
constexpr uint32_t kTraceSpaceWrap = 4u;
constexpr uint32_t kTraceSpaceFwBuffer = 8u;
constexpr uint32_t kTraceSpaceHostBuffer = 16u;

constexpr uint32_t kHwrInfoBufSize = 2336u;
constexpr uint32_t kGpuUtilSize = 12584u;
constexpr uint32_t kGpuUtilLastWord = 10248u;
constexpr uint32_t kGpuUtilDmosLastWord = 10280u;

constexpr uint32_t kRuntimeCfgSize = 100u;
constexpr uint32_t kRuntimeActivePmLatency = 0u;
constexpr uint32_t kRuntimeCfgFlags = 4u;
constexpr uint32_t kRuntimeActivePmPersistent = 8u;
constexpr uint32_t kRuntimeCoreClockSpeed = 12u;
constexpr uint32_t kRuntimeDefaultDusts = 16u;
constexpr uint32_t kRuntimePhrMode = 20u;
constexpr uint32_t kRuntimeHcsDeadline = 24u;
constexpr uint32_t kRuntimeWdgPeriod = 28u;
constexpr uint32_t kRuntimeDriverPriority = 32u;
constexpr uint32_t kRuntimeDriverIsolation = 64u;
constexpr uint32_t kRuntimeHwPerfBuf = 96u;
constexpr uint32_t kDefaultCoreClockHz = 594000000u;
constexpr uint32_t kDefaultDusts = 1u;
constexpr uint32_t kDefaultHcsDeadlineMs = 0xFFFFFFFFu;

constexpr uint32_t kCcbCtlSize = 16u;
constexpr uint32_t kCcbCtlWriteOffset = 0u;
constexpr uint32_t kCcbCtlReadOffset = 4u;
constexpr uint32_t kCcbCtlWrapMask = 8u;
constexpr uint32_t kCcbCtlCmdSize = 12u;

constexpr uint32_t kMipsStateSize = 560u;
constexpr uint32_t kMipsStateErrorState = 0u;
constexpr uint32_t kMipsStateSync = 4u;
constexpr uint32_t kMipsStateErrorEpc = 8u;
constexpr uint32_t kMipsStateStatus = 12u;
constexpr uint32_t kMipsStateCause = 16u;
constexpr uint32_t kMipsStateBadReg = 20u;
constexpr uint32_t kMipsStateEpc = 24u;
constexpr uint32_t kMipsStateSp = 28u;
constexpr uint32_t kMipsStateDebug = 32u;
constexpr uint32_t kMipsStateDebugEpc = 36u;
constexpr uint32_t kMipsStateBadInstr = 40u;
constexpr uint32_t kMipsStateUnmappedAddr = 44u;

// GPU registers used by the MIPS wrapper boot sequence.
constexpr uint64_t kRegBasePhys = 0x18000000ULL;
constexpr uint32_t kRegSoftReset = 0x0100u;
constexpr uint64_t kSoftResetMask = 0x00E7FFFFFFFFFC3DULL;
constexpr uint64_t kSoftResetRascalDusts = 0x000001F8E0000000ULL;
constexpr uint64_t kSoftResetGarten = 0x0000000100000000ULL;
constexpr uint32_t kRegSysBusSecure = 0xA100u;
constexpr uint32_t kRegSlcCtrlMisc = 0x3800u;
constexpr uint32_t kSlcCtrlMiscPsgHazard = 0x00000002u;
constexpr uint32_t kSlcCtrlMiscAddrDecodePvrHash1 = 0x00200000u;
constexpr uint32_t kSlcCtrlMiscBypassBurstCombiner = 0x00000001u;
constexpr uint32_t kRegAxiAceLiteConfig = 0x38C0u;
constexpr uint64_t kAxiAceLiteConfigValue = 0x000000008882AF00ULL;
constexpr uint32_t kRegMipsWrapperConfig = 0x0810u;
constexpr uint32_t kMipsWrapperConfigValue = 0x0001CF80u;
constexpr uint32_t kRegMipsRemap1Cfg1 = 0x0818u;
constexpr uint32_t kRegMipsRemap1Cfg2 = 0x0820u;
constexpr uint32_t kRegMipsRemap2Cfg1 = 0x0828u;
constexpr uint32_t kRegMipsRemap2Cfg2 = 0x0830u;
constexpr uint32_t kRegMipsRemap3Cfg1 = 0x0838u;
constexpr uint32_t kRegMipsRemap3Cfg2 = 0x0840u;
constexpr uint32_t kRegMipsRemap5Cfg1 = 0x0858u;
constexpr uint32_t kRegMipsRemap5Cfg2 = 0x0860u;
constexpr uint32_t kMipsRemapBootPhysIn = 0x1FC00000u;
constexpr uint32_t kMipsRemapDataPhysIn = 0x1FC01000u;
constexpr uint32_t kMipsRemapCodePhysIn = 0x1FC02000u;
constexpr uint32_t kMipsRemapSegmentLog2 = 12u;
constexpr uint64_t kMipsRemapAddrOutClrMask = 0xFFFFFF0000000FFFULL;
constexpr uint64_t kMipsRemapAddrOutMask = ~kMipsRemapAddrOutClrMask;
constexpr uint64_t kMipsRemapModeEnable = 1ULL;
constexpr uint32_t kRegGartenWrapperConfig = 0x0B50u;
constexpr uint64_t kGartenIdleCtrlMeta = 0ULL;
constexpr uint32_t kRegMipsDebugConfig = 0x08C8u;
constexpr uint32_t kRegMipsIrqStatus = 0x08A8u;
constexpr uint32_t kRegMipsIrqClear = 0x08B0u;
constexpr uint32_t kRegMipsExceptionStatus = 0x08D0u;
constexpr uint32_t kRegMipsRemapUnmappedStatus = 0x0868u;

// MIPS page-table entry for a physical address.
inline uint32_t mips_pte(uint64_t phys) {
    return (static_cast<uint32_t>((phys >> 12) << 6) & kMipsPtePfnMask) | kMipsPteFlags;
}

inline uint32_t mips_pt_index(uint32_t heap_offset) {
    return heap_offset >> 12;
}

} // namespace pvr::rogue::fw
