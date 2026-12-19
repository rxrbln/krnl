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
constexpr uint32_t kAuxMmuCacheSync = 0xF100u;

// Phase 2 client objects placed in the free tail of the auxiliary heap block.
constexpr uint32_t kAuxClientBase = 0x10000u;
constexpr uint32_t kAuxFwMemCtx = kAuxClientBase + 0x0000u;
constexpr uint32_t kAuxFwTdmCtx = kAuxClientBase + 0x0100u;
constexpr uint32_t kAuxClientCcbCtl = kAuxClientBase + 0x0200u;
constexpr uint32_t kAuxClientCcb = kAuxClientBase + 0x0400u;
constexpr uint32_t kAuxClientCcbBytes = 0x2000u;
constexpr uint32_t kAuxClientCcbSizeLog2 = 13u;
constexpr uint32_t kAuxContextState = 0x14000u;
constexpr uint32_t kAuxContextStateBytes = 0x1000u;
constexpr uint32_t kAuxKickUfo = 0x1F000u;
constexpr uint32_t kAuxClearUfo = 0x1F004u;

constexpr uint32_t kKccbSizeLog2 = 7u; // PVRSRV_APPHINT_KCCB_SIZE_LOG2
constexpr uint32_t kKccbNumCmds = 1u << kKccbSizeLog2;
constexpr uint32_t kKccbCmdSize = 88u;
constexpr uint32_t kKccbCmdHealthCheck = 0x2ABC006Fu; // 111 | (0x2ABC << 16)
constexpr uint32_t kKccbCmdKick = 0x2ABC0065u;         // 101
constexpr uint32_t kKccbCmdMmucache = 0x2ABC0066u;     // 102
constexpr uint32_t kKccbCmdOsOnlineStateConfigure = 0x2ABC0072u; // 114
constexpr uint32_t kKccbCmdDataOffset = 8u;
constexpr uint32_t kKccbMmucacheFlagsOffset = 8u;
constexpr uint32_t kKccbMmucacheSyncOffset = 12u;
constexpr uint32_t kKccbMmucacheUpdateOffset = 16u;
constexpr uint32_t kKccbKickContextOffset = 8u;
constexpr uint32_t kKccbKickCwOffOffset = 12u;
constexpr uint32_t kKccbKickCwWrapOffset = 16u;
constexpr uint32_t kKccbKickNumCleanupOffset = 20u;
constexpr uint32_t kKccbKickCleanupOffset = 24u;
constexpr uint32_t kKccbMmucacheFlagPt = 0x1u;
constexpr uint32_t kKccbMmucacheFlagPd = 0x2u;
constexpr uint32_t kKccbMmucacheFlagPc = 0x4u;
constexpr uint32_t kKccbMmucacheFlagTlb = 0x18u;
constexpr uint32_t kKccbMmucacheFlagInterrupt = 0x04000000u;
constexpr uint32_t kKccbMmucacheFlagsAll = 0x1Fu;
constexpr uint32_t kKccbOsStateDriverIdOffset = 8u;
constexpr uint32_t kKccbOsStateOffset = 12u;
constexpr uint32_t kOsStateOnline = 1u;
constexpr uint32_t kOsStateOffline = 2u;
constexpr uint32_t kKccbRtnCmdExecuted = 1u;
constexpr uint32_t kCcbRtnNoResponse = 0u;
constexpr uint32_t kMmuCacheSyncInitial = 0xFFFFFFF6u;
constexpr uint32_t kMmuCacheSyncNext = 0xFFFFFFF7u;
constexpr uint32_t kKccbBytes = kKccbNumCmds * kKccbCmdSize;
constexpr uint32_t kKccbRtnBytes = kKccbNumCmds * 4u;
constexpr uint32_t kFwccbSizeLog2 = 5u; // !SUPPORT_PDVFS
constexpr uint32_t kFwccbNumCmds = 1u << kFwccbSizeLog2;
constexpr uint32_t kFwccbCmdSize = 88u;
constexpr uint32_t kFwccbBytes = kFwccbNumCmds * kFwccbCmdSize;

// Firmware memory/common context layouts (DDK 1.19, SUPPORT_AGP, MIPS).
constexpr uint32_t kFwMemCtxSize = 32u;
constexpr uint32_t kFwMemCtxPcDevPAddr = 0u;
constexpr uint32_t kFwMemCtxPageCatBaseRegSet = 8u;
constexpr uint32_t kFwMemCtxBreakpointAddr = 12u;
constexpr uint32_t kFwMemCtxBPHandlerAddr = 16u;
constexpr uint32_t kFwMemCtxBreakpointCtl = 20u;
constexpr uint32_t kFwMemCtxFlags = 24u;
constexpr uint32_t kFwMemCtxInvalidPcSet = 0xFFFFFFFFu;

constexpr uint32_t kFwCommonCtxSize = 176u;
constexpr uint32_t kFwTransferCtxSize = 176u; // RGXFWIF_FWTRANSFERCONTEXT == sTQContext common context
constexpr uint32_t kFwCommonCtxCcbCtl = 0u;
constexpr uint32_t kFwCommonCtxCcb = 4u;
constexpr uint32_t kFwCommonCtxCcbMetaDMA = 8u;
constexpr uint32_t kFwCommonCtxState = 24u;
constexpr uint32_t kFwCommonCtxFlags = 28u;
constexpr uint32_t kFwCommonCtxPriority = 32u;
constexpr uint32_t kFwCommonCtxPrioritySeq = 36u;
constexpr uint32_t kFwCommonCtxRFCmd = 40u;
constexpr uint32_t kFwCommonCtxMiscFlags = 44u;
constexpr uint32_t kFwCommonCtxStatsStores = 48u;
constexpr uint32_t kFwCommonCtxStatsOOM = 52u;
constexpr uint32_t kFwCommonCtxStatsPartial = 56u;
constexpr uint32_t kFwCommonCtxDM = 60u;
constexpr uint32_t kFwCommonCtxWaitSignalAddr = 64u;
constexpr uint32_t kFwCommonCtxWaitSignalNode = 72u;
constexpr uint32_t kFwCommonCtxBufStalledNode = 80u;
constexpr uint32_t kFwCommonCtxCBufQueueCtrl = 88u;
constexpr uint32_t kFwCommonCtxRobustnessAddr = 96u;
constexpr uint32_t kFwCommonCtxMaxDeadline = 104u;
constexpr uint32_t kFwCommonCtxReadOffsetNeedsReset = 108u;
constexpr uint32_t kFwCommonCtxWaitingNode = 112u;
constexpr uint32_t kFwCommonCtxRunNode = 120u;
constexpr uint32_t kFwCommonCtxLastFailedUFO = 128u;
constexpr uint32_t kFwCommonCtxFWMemCtx = 136u;
constexpr uint32_t kFwCommonCtxServerID = 140u;
constexpr uint32_t kFwCommonCtxPID = 144u;
constexpr uint32_t kFwCommonCtxGeomOOMDisabled = 148u;
constexpr uint32_t kFwCommonCtxProcName = 149u;
constexpr uint32_t kFwCommonCtxDeferCount = 168u;
constexpr uint32_t kFwCommonCtxMiscHasDeferCount = 0x2u;
constexpr uint32_t kFwCommonCtxNameLen = 16u;
constexpr uint32_t kFwMaxDeadlineMs = 40000u;

constexpr uint32_t kFwTdmCtxSize = 184u;
constexpr uint32_t kFwTdmCtxCommon = 0u;
constexpr uint32_t kFwTdmCtxWorkEstSubmitted = 176u;

constexpr uint32_t kFwCccbCtlSize = 24u; // SUPPORT_AGP adds a second read offset
constexpr uint32_t kFwCccbCtlWriteOffset = 0u;
constexpr uint32_t kFwCccbCtlReadOffset = 4u;
constexpr uint32_t kFwCccbCtlDepOffset = 8u;
constexpr uint32_t kFwCccbCtlWrapMask = 12u;
constexpr uint32_t kFwCccbCtlReadOffset2 = 16u;

constexpr uint32_t kFwCcbHeaderSize = 16u;
constexpr uint32_t kFwCcbHeaderType = 0u;
constexpr uint32_t kFwCcbHeaderSizeField = 4u;
constexpr uint32_t kFwCcbHeaderExtJobRef = 8u;
constexpr uint32_t kFwCcbHeaderIntJobRef = 12u;
constexpr uint32_t kFwCcbAlign = 8u;
constexpr uint32_t kFwCcbTypeTask = 0x8000u;
constexpr uint32_t kFwCcbCmdGeom = 0x2ABC80C9u;
constexpr uint32_t kFwCcbCmdTq3D = 0x2ABC80CAu;
constexpr uint32_t kFwCcbCmd3D = 0x2ABC80CBu;
constexpr uint32_t kFwCcbCmd3DPr = 0x2ABC80CCu;
constexpr uint32_t kFwCcbCmdCdm = 0x2ABC80CDu;
constexpr uint32_t kFwCcbCmdTqTdm = 0x2ABC80CEu;
constexpr uint32_t kFwCcbCmdTq2D = 0x2ABC80D0u;
constexpr uint32_t kFwCcbCmdNull = 0x2ABC80D2u;
constexpr uint32_t kFwCcbCmdAbort = 0x2ABC80D3u;
constexpr uint32_t kFwCcbCmdFence = 0x2ABC00D4u;
constexpr uint32_t kFwCcbCmdUpdate = 0x2ABC00D5u;
constexpr uint32_t kFwCcbCmdPriority = 0x2ABC00D8u;
constexpr uint32_t kFwCcbCmdPadding = 0x2ABC00DDu;
constexpr uint32_t kFwccbCmdContextResetNotification = 0x2ABC0069u;
constexpr uint32_t kFwUfoSize = 8u;
constexpr uint32_t kFwUfoAddr = 0u;
constexpr uint32_t kFwUfoValue = 4u;
constexpr uint32_t kKickUfoSentinel = 0xDEADBEEFu;
constexpr uint32_t kKickUfoExpected = 0x12345678u;
constexpr uint32_t kFwDmGp = 0u;
constexpr uint32_t kFwDmTdm = 1u;
constexpr uint32_t kFwDmGeom = 2u;
constexpr uint32_t kFwDm3D = 3u;
constexpr uint32_t kFwDmCdm = 4u;

// Client GPU MMU test mappings (all in one 2 MiB PD / 4 KiB PT window).
constexpr uint64_t kClientGpuVaBase = 0x0000000100000000ULL;
constexpr uint64_t kClientGpuVaCli = kClientGpuVaBase + 0x00000000ULL;
constexpr uint64_t kClientGpuVaUsc = kClientGpuVaBase + 0x00040000ULL;
constexpr uint64_t kClientGpuVaTest = kClientGpuVaBase + 0x00080000ULL;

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

// Phase 4 TQ_3D solid-color clear (DDK 1.19, BXE-4-32).
constexpr uint64_t kPdsHeapBase = kPdsExecHeapBase;
constexpr uint64_t kUscHeapBase = kUscExecHeapBase;
constexpr uint64_t kPdsPageOffset = 0x10000ULL;
constexpr uint64_t kPdsPageVa = kPdsExecHeapBase + kPdsPageOffset;
constexpr uint64_t kUscEotVa = kUscExecHeapBase + kPdsPageOffset;
constexpr uint32_t kClearUfoSentinel = 0xDEADBEEFu;
constexpr uint32_t kClearUfoExpected = 0x55AA1234u;
constexpr uint32_t kClearWidth = 16u;
constexpr uint32_t kClearHeight = 16u;
constexpr uint32_t kClearStrideTexels = 16u;
constexpr uint32_t kClearExpectedWord = 0xFF4080FFu;

// Phase 5 TQ_3D RGBA8 copy/blit (vendor TQ_3DCopyBlitCore capture).
constexpr uint64_t kBlitSrcVa = kClientGpuVaTest;
constexpr uint64_t kBlitDstVa = kClientGpuVaBase + 0x00090000ULL;
constexpr uint64_t kBlitStateVa = kClientGpuVaBase + 0x000C0000ULL;
constexpr uint64_t kUscCopyVa = kUscExecHeapBase + 0x0004B000ULL;
constexpr uint32_t kUscCopyPageOffset = 0x0000B000u;
constexpr uint32_t kBlitWidth = 16u;
constexpr uint32_t kBlitHeight = 16u;
constexpr uint32_t kBlitStrideTexels = 16u;
constexpr uint32_t kBlitPatternBase = 0xA5000000u;
constexpr uint32_t kBlitFormatWord = 0xC0002D84u; // public RGBA8 -> internal TQ fmt 54

// PDS clear program: ten dwords loaded from the PDS page at kPdsPageVa.
constexpr uint32_t kTq3dClearPdsWordCount = 10u;
constexpr uint32_t kTq3dRegsWords = 36u; // RGXFWIF_TRANSFERREGISTERS, 0x90 bytes
constexpr uint32_t kTq3dPebFmtClearRgba8 = 0x68800000u;
constexpr uint32_t kTq3dPebStrideBase = 0x02000000u;

// TQ_3D solid clear register block (verified against vendor TQ_3DCopyBlitCore).
inline void tq3d_clear_regs(uint64_t dest_va, uint32_t width, uint32_t height,
                            uint32_t stride_texels, uint32_t clear_word,
                            uint32_t (&r)[kTq3dRegsWords]) {
    for (uint32_t i = 0; i < kTq3dRegsWords; ++i) r[i] = 0;
    auto put64 = [&](uint32_t off, uint64_t v) {
        r[off / 4u] = static_cast<uint32_t>(v);
        r[off / 4u + 1u] = static_cast<uint32_t>(v >> 32);
    };
    r[0x00u / 4u] = 0u;          // BGOBJVALS (clear path)
    r[0x04u / 4u] = 0x00001FF8u; // USC_PIXEL_OUTPUT_CTRL
    r[0x08u / 4u] = clear_word;  // USC_CLEAR_REGISTER0
    r[0x18u / 4u] = (((width + 15u) / 16u) << 16) | ((height + 15u) / 16u); // ISP_MTILE_SIZE
    r[0x20u / 4u] = 0x00023000u; // ISP_CTL
    r[0x28u / 4u] = 0x00000202u; // EVENT_PIXEL_PDS_INFO
    r[0x2Cu / 4u] = 0x00010020u; // EVENT_PIXEL_PDS_CODE
    r[0x30u / 4u] = 0x00010000u; // EVENT_PIXEL_PDS_DATA
    r[0x34u / 4u] = 0x00000003u; // ISP_RENDER
    r[0x3Cu / 4u] = ((height - 1u) << 16) | (width - 1u); // FRAG_SCREEN
    const uint32_t stride_field = kTq3dPebStrideBase | (((stride_texels - 1u) / 2u) << 2);
    put64(0x60u, (uint64_t{stride_field} << 32) | kTq3dPebFmtClearRgba8); // PBE_WORDX_MRTY[0]
    put64(0x68u, (uint64_t{width - 1u} << 32) | (height - 1u));           // PBE_WORDX_MRTY[1]
    (void)dest_va;
}

constexpr void tq3d_clear_pds_words(uint64_t dest_va,
                                    uint32_t (&w)[kTq3dClearPdsWordCount]) {
    w[0] = 0x00010040u; // EOT address offset (kPdsPageOffset + 0x40)
    w[1] = 0u;
    w[2] = static_cast<uint32_t>((dest_va >> 2) & 0xFFFFFFFFu);
    w[3] = static_cast<uint32_t>((dest_va >> 34) & 0x3Fu) | 0x00082000u;
    w[4] = 0x90000002u;
    w[5] = 0u;
    w[6] = 0u;
    w[7] = 0u;
    w[8] = 0xf0040101u;
    w[9] = 0xf4000002u;
}

// USC EOT page: two NOP dwords at offset 0, 20-dword EOT program at 0x40.
constexpr uint32_t kTq3dClearEotNop[2] = {0x00ee8004u, 0xfffffff2u};
constexpr uint32_t kTq3dClearEotOffset = 0x40u;
constexpr uint32_t kTq3dClearEotCodeWords = 20u;
constexpr uint32_t kTq3dClearEotCode[kTq3dClearEotCodeWords] = {
    0xc280a046u, 0x01804080u, 0xff000088u, 0x80c02035u,
    0x88018040u, 0x80020000u, 0xa046ff68u, 0x4082c280u,
    0x00880380u, 0xcdcdff00u, 0x80c02035u, 0x88018040u,
    0x80020000u, 0x2035ff68u, 0x804082c0u, 0x00008803u,
    0xff688002u, 0xc280a046u, 0x05804084u, 0xff000088u,
};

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
constexpr uint32_t kSysDataHwrCrPollAddr = 3540u; // offset 0xdd4 from struct base
constexpr uint32_t kSysDataHwrCrPollMask = 3544u;
constexpr uint32_t kSysDataHwrCrPollCount = 3548u;
// RGXFWIF_INICFG bits used by the firmware GPU power-on path. The host must
// enable POW_RASCALDUST (the DDK's StarFive system layer enables RD power
// islanding); with flags=0 the firmware never brings up the RASCAL/DUST
// domains and its HWR idle poll on SIDEKICK_IDLE/SLC_IDLE times out.
constexpr uint32_t kInicfgPowRascalDust = 0x00000010u;
constexpr uint32_t kInicfgDisableClkGating = 0x00000100u;
constexpr uint32_t kInicfgCtxSwitchProfileMedium = 0x00020000u;
constexpr uint32_t kSysDataConfigFlagsValue =
    kInicfgPowRascalDust | kInicfgCtxSwitchProfileMedium;
constexpr uint32_t kDefaultActivePmLatencyMs = 100u;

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
constexpr uint64_t kSoftResetMask = 0xFFEFFFFFFFFFFC3DULL;
constexpr uint64_t kSoftResetRascalDusts = 0x000001F8E0000000ULL;
constexpr uint64_t kSoftResetGarten = 0x0000000100000000ULL;
constexpr uint32_t kRegSysBusSecure = 0xA100u;
constexpr uint32_t kRegSlcCtrlMisc = 0x3800u;
constexpr uint32_t kSlcCtrlMiscPsgHazard = 0x00000002u;
constexpr uint32_t kSlcCtrlMiscAddrDecodePvrHash1 = 0x00200000u;
constexpr uint32_t kSlcCtrlMiscBypassBurstCombiner = 0x00000001u;
constexpr uint32_t kRegAxiAceLiteConfig = 0x38C0u;
// PDS/USC execution base registers (normally programmed by the firmware's
// GPU init routine from SYSINIT sPDSExecBase/sUSCExecBase).
constexpr uint32_t kRegPdsExecBase = 0x0610u;
constexpr uint32_t kRegUscCodeBase0 = 0x4008u;
constexpr uint32_t kRegUscCodeBase1 = 0x4010u;
constexpr uint32_t kRegUscCodeBase2 = 0x4028u;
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
constexpr uint32_t kRegMipsIrqEnable = 0x08A0u;
constexpr uint32_t kRegMipsIrqStatus = 0x08A8u;
constexpr uint32_t kRegMipsIrqClear = 0x08B0u;
constexpr uint32_t kRegMtsDm0InterruptEnable = 0x0B58u;
constexpr uint32_t kRegMtsSchedule = 0x0B00u;
constexpr uint32_t kMtsScheduleDmGp = 0u;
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
