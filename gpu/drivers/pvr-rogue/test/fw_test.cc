// Host checks for PowerVR Rogue firmware parsing and boot constants
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/pvr-rogue/fw_defs.h"
#include "drivers/pvr-rogue/fw_image.h"
#include "drivers/pvr-rogue/mmu.h"
#include "drivers/pvr-rogue/regs.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {

namespace fw = pvr::rogue::fw;
namespace mmu = pvr::rogue::mmu;

void put16(std::vector<uint8_t>& v, size_t off, uint16_t x) {
    v[off + 0] = static_cast<uint8_t>(x);
    v[off + 1] = static_cast<uint8_t>(x >> 8);
}

void put32(std::vector<uint8_t>& v, size_t off, uint32_t x) {
    for (int i = 0; i < 4; ++i) v[off + i] = static_cast<uint8_t>(x >> (i * 8));
}

void put64(std::vector<uint8_t>& v, size_t off, uint64_t x) {
    for (int i = 0; i < 8; ++i) v[off + i] = static_cast<uint8_t>(x >> (i * 8));
}

void put_layout(std::vector<uint8_t>& v, size_t off, uint32_t id, uint32_t type,
                uint32_t base, uint32_t max_size, uint32_t alloc, uint32_t alloc_off) {
    put32(v, off + 0, id);
    put32(v, off + 4, type);
    put32(v, off + 8, base);
    put32(v, off + 12, max_size);
    put32(v, off + 16, alloc);
    put32(v, off + 20, alloc_off);
}

void put_phdr(std::vector<uint8_t>& v, size_t off, uint32_t vaddr, uint32_t file_off,
              uint32_t filesz, uint32_t memsz) {
    put32(v, off + 0, 1); // PT_LOAD
    put32(v, off + 4, file_off);
    put32(v, off + 8, vaddr);
    put32(v, off + 12, vaddr);
    put32(v, off + 16, filesz);
    put32(v, off + 20, memsz);
    put32(v, off + 24, 5); // RX
    put32(v, off + 28, 4);
}

std::vector<uint8_t> make_fw() {
    std::vector<uint8_t> v(3 * fw::kBlockSize, 0);
    // Minimal ELF32 LE MIPS executable with DATA + CODE segments.
    std::memcpy(v.data(), "\x7f" "ELF", 4);
    v[4] = 1; // ELFCLASS32
    v[5] = 1; // ELFDATA2LSB
    v[6] = 1;
    put16(v, 16, 2); // ET_EXEC
    put16(v, 18, 8); // EM_MIPS
    put32(v, 20, 1);
    put32(v, 28, 52); // e_phoff
    put16(v, 40, 52); // e_ehsize
    put16(v, 42, 32); // e_phentsize
    put16(v, 44, 5);  // e_phnum

    put_phdr(v, 52 + 0 * 32, 0x9fc02000, 0xd4, 4, 4);
    put_phdr(v, 52 + 1 * 32, 0xbfc00000, 0xd8, 4, 8);
    put_phdr(v, 52 + 2 * 32, 0xc0000000, 0xe0, 8, 8);
    put_phdr(v, 52 + 3 * 32, 0xc0032000, 0xe8, 0, 4);
    put_phdr(v, 52 + 4 * 32, 0xc0032008, 0xe8, 8, 8);
    v[0xd4] = 'E'; v[0xd5] = 'X'; v[0xd6] = 'C'; v[0xd7] = 'T';
    v[0xd8] = 'B'; v[0xd9] = 'O'; v[0xda] = 'O'; v[0xdb] = 'T';
    for (int i = 0; i < 8; ++i) v[0xe0 + i] = static_cast<uint8_t>(0x10 + i);
    for (int i = 0; i < 8; ++i) v[0xe8 + i] = static_cast<uint8_t>(0x30 + i);

    const size_t info = v.size() - fw::kBlockSize;
    put32(v, info + 0, fw::kFwInfoVersion);
    put32(v, info + 4, fw::kFwInfoHeaderSize);
    put32(v, info + 8, 6);
    put32(v, info + 12, fw::kLayoutEntrySize);
    put64(v, info + 16, fw::kExpectedBvnc);
    put32(v, info + 24, fw::kExpectedPageSize);
    put32(v, info + 28, 0);
    put16(v, info + 32, 1);
    put16(v, info + 34, 19);
    put32(v, info + 36, 6345021);

    const size_t t = info + fw::kFwInfoHeaderSize;
    put_layout(v, t + 0 * 24, fw::kMipsCode, fw::kFwCode, 0xc0000000, 0x2f000, 0x18000, 0);
    put_layout(v, t + 1 * 24, fw::kMipsExceptionsCode, fw::kFwCode, 0x9fc02000, 0x2000, 0x1000, 0x18000);
    put_layout(v, t + 2 * 24, fw::kMipsBootCode, fw::kFwCode, 0xbfc00000, 0x1000, 0x1000, 0x19000);
    put_layout(v, t + 3 * 24, fw::kMipsPrivateData, fw::kFwData, 0xc0032000, 0x8000, 0x3000, 0);
    put_layout(v, t + 4 * 24, fw::kMipsBootData, fw::kFwData, 0xbfc01000, 0x1000, 0x1000, 0x3000);
    put_layout(v, t + 5 * 24, fw::kMipsStack, fw::kFwData, 0xcf600000, 0x1000, 0x1000, 0x4000);
    return v;
}

std::vector<uint8_t> make_shader() {
    const uint32_t frag = 64, tdm = 16, client = fw::kShaderHeaderSize + 40;
    std::vector<uint8_t> v(client + frag, 0);
    put32(v, 0, fw::kShaderExpectedVersion);
    put32(v, 4, 3);
    put32(v, 8, frag);
    put32(v, 12, 2);
    put32(v, 16, tdm);
    put32(v, 20, client);
    return v;
}

void test_constants() {
    static_assert(fw::kMipsHeapBase == 0xC0000000u);
    static_assert(fw::kFwRawHeapSize == 0x02000000u);
    static_assert(fw::kFwConfigHeapOffset == 0x1FD0000u);
    static_assert(fw::kFwConfigHeapSize == 0x30000u);
    static_assert(fw::kConfigOsInitOffset == 0x10000u);
    static_assert(fw::kConfigSysInitOffset == 0x20000u);
    static_assert(fw::kMipsPtLog2PageSize == 14u);
    static_assert(fw::kMipsPtNumPages == 2u);
    static_assert(fw::kMipsPtBytes == 0x8000u);
    static_assert(fw::kMipsPtEntries == 8192u);
    static_assert(fw::kConnSize == 16u);
    static_assert(fw::kConnFwState == 0u && fw::kConnOsState == 4u);
    static_assert(fw::kOsInitSize == 104u);
    static_assert(fw::kOsInitKccbCtl == 0u && fw::kOsInitKccb == 4u && fw::kOsInitKccbRtn == 8u);
    static_assert(fw::kOsInitFwccbCtl == 12u && fw::kOsInitFwccb == 16u);
    static_assert(fw::kOsInitWorkEstCtl == 20u && fw::kOsInitWorkEstCcb == 24u);
    static_assert(fw::kOsInitHwrInfoBuf == 28u && fw::kOsInitHwrDebugDumpLimit == 32u);
    static_assert(fw::kOsInitOsData == 36u && fw::kOsInitCompChecks == 40u);
    static_assert(fw::kCompSize == 64u && fw::kCompHwBvnc == 0u && fw::kCompFwBvnc == 16u);
    static_assert(fw::kCompFwProcVer == 32u && fw::kCompDdkVer == 36u && fw::kCompDdkBuild == 40u);
    static_assert(fw::kCompBuildOpts == 44u && fw::kCompInitOpts == 48u && fw::kCompUpdated == 56u);
    static_assert(fw::kSysInitSize == 1104u);
    static_assert(fw::kSysInitMipsState == 0u && fw::kSysInitFaultPhys == 560u);
    static_assert(fw::kSysInitPdsExecBase == 568u && fw::kSysInitUscExecBase == 576u);
    static_assert(fw::kSysInitFbcdcBase == 584u && fw::kSysInitFbcdcLargeBase == 592u);
    static_assert(fw::kSysInitTextureHeapBase == 600u);
    static_assert(fw::kSysInitRuntimeCfg == 876u && fw::kSysInitTraceBufCtl == 880u);
    static_assert(fw::kSysInitFwSysData == 884u && fw::kSysInitGpuUtilCb == 888u);
    static_assert(fw::kSysInitAlignChecks == 900u && fw::kSysInitInitialCoreClockSpeed == 904u);
    static_assert(fw::kSysInitInitialActivePmLatency == 908u && fw::kSysInitFirmwareStarted == 912u);
    static_assert(fw::kSysInitMarkerVal == 916u && fw::kSysInitFirmwareStartedTimestamp == 920u);
    static_assert(fw::kSysInitJonesDisableMask == 924u && fw::kSysInitFirmwarePerf == 928u);
    static_assert(fw::kSysInitCoreClockRate == 932u && fw::kSysInitGpioValidationMode == 936u);
    static_assert(fw::kSysInitBvncKmFeatureFlags == 940u && fw::kSysInitTfbcCompressionControl == 1100u);
    static_assert(fw::kOsDataSourceSize == 576u && fw::kOsDataFwConfigFlags == 0u && fw::kOsDataPowerSync == 568u);
    static_assert(fw::kSysDataSourceSize == 3608u && fw::kSysDataConfigFlags == 0u && fw::kSysDataPowState == 8u);
    static_assert(fw::kSysDataFwFaults == 3536u && fw::kSysDataHwrStateFlags == 3560u);
    static_assert(fw::kSysDataHwrCrPollAddr == 3540u && fw::kSysDataHwrCrPollMask == 3544u &&
                  fw::kSysDataHwrCrPollCount == 3548u);
    static_assert(fw::kSysDataConfigFlagsValue ==
                  (fw::kInicfgPowRascalDust | fw::kInicfgCtxSwitchProfileMedium) &&
              fw::kDefaultActivePmLatencyMs == 100u);
    static_assert(fw::kTraceBufSize == 448u && fw::kTraceBufLogType == 0u && fw::kTraceBufSpaces == 8u);
    static_assert(fw::kTraceBufSizeDwords == 440u && fw::kTraceBufFlags == 444u);
    static_assert(fw::kTraceSpaceSize == 432u && fw::kTraceSpaceFwBuffer == 8u && fw::kTraceSpaceHostBuffer == 16u);
    static_assert(fw::kHwrInfoBufSize == 2336u);
    static_assert(fw::kGpuUtilSize == 12584u && fw::kGpuUtilLastWord == 10248u && fw::kGpuUtilDmosLastWord == 10280u);
    static_assert(fw::kRuntimeCfgSize == 100u && fw::kRuntimeActivePmLatency == 0u && fw::kRuntimeCfgFlags == 4u);
    static_assert(fw::kRuntimeActivePmPersistent == 8u && fw::kRuntimeCoreClockSpeed == 12u);
    static_assert(fw::kRuntimeDefaultDusts == 16u && fw::kRuntimePhrMode == 20u);
    static_assert(fw::kRuntimeHcsDeadline == 24u && fw::kRuntimeWdgPeriod == 28u);
    static_assert(fw::kRuntimeDriverPriority == 32u && fw::kRuntimeDriverIsolation == 64u && fw::kRuntimeHwPerfBuf == 96u);
    static_assert(fw::kCcbCtlSize == 16u && fw::kCcbCtlWriteOffset == 0u && fw::kCcbCtlReadOffset == 4u);
    static_assert(fw::kCcbCtlWrapMask == 8u && fw::kCcbCtlCmdSize == 12u);
    static_assert(fw::kMipsStateSize == 560u && fw::kMipsStateErrorState == 0u && fw::kMipsStateSync == 4u);
    static_assert(fw::kMipsStateErrorEpc == 8u && fw::kMipsStateCause == 16u && fw::kMipsStateEpc == 24u);
    static_assert(fw::kMipsStateSp == 28u && fw::kMipsStateUnmappedAddr == 44u);
    static_assert(fw::kBootDataSize == 64u && fw::kBootDataStackPhys == 0u && fw::kBootDataRegBase == 8u);
    static_assert(fw::kBootDataPtPhys == 16u && fw::kBootDataPtLog2PageSize == 48u && fw::kBootDataPtNumPages == 52u);

    static_assert(fw::kRegSoftReset == 0x100u);
    static_assert(fw::kSoftResetMask == 0xFFEFFFFFFFFFFC3DULL);
    static_assert(fw::kSoftResetRascalDusts == 0x000001F8E0000000ULL);
    static_assert(fw::kSoftResetGarten == 0x0000000100000000ULL);
    static_assert(fw::kRegSysBusSecure == 0xA100u);
    static_assert(fw::kRegSlcCtrlMisc == 0x3800u);
    static_assert(fw::kSlcCtrlMiscAddrDecodePvrHash1 == 0x00200000u);
    static_assert(fw::kSlcCtrlMiscBypassBurstCombiner == 0x1u);
    static_assert(fw::kRegAxiAceLiteConfig == 0x38C0u && fw::kAxiAceLiteConfigValue == 0x000000008882AF00ULL);
    static_assert(fw::kRegMipsWrapperConfig == 0x0810u && fw::kMipsWrapperConfigValue == 0x0001CF80u);
    static_assert(fw::kRegMipsRemap1Cfg1 == 0x0818u && fw::kRegMipsRemap1Cfg2 == 0x0820u);
    static_assert(fw::kRegMipsRemap2Cfg1 == 0x0828u && fw::kRegMipsRemap2Cfg2 == 0x0830u);
    static_assert(fw::kRegMipsRemap3Cfg1 == 0x0838u && fw::kRegMipsRemap3Cfg2 == 0x0840u);
    static_assert(fw::kRegMipsRemap5Cfg1 == 0x0858u && fw::kRegMipsRemap5Cfg2 == 0x0860u);
    static_assert(fw::kMipsRemapBootPhysIn == 0x1FC00000u && fw::kMipsRemapDataPhysIn == 0x1FC01000u &&
                  fw::kMipsRemapCodePhysIn == 0x1FC02000u);
    static_assert(fw::kMipsRemapSegmentLog2 == 12u && fw::kMipsRemapAddrOutMask == 0x000000FFFFFFF000ULL);
    static_assert(fw::kRegGartenWrapperConfig == 0x0B50u && fw::kGartenIdleCtrlMeta == 0u);
    static_assert(fw::kRegMipsDebugConfig == 0x08C8u && fw::kRegMipsIrqStatus == 0x08A8u);
    static_assert(fw::kRegMipsIrqEnable == 0x08A0u && fw::kRegMipsIrqClear == 0x08B0u && fw::kRegMipsExceptionStatus == 0x08D0u);
    static_assert(fw::kRegMtsDm0InterruptEnable == 0x0B58u && fw::kRegMtsSchedule == 0x0B00u);
    static_assert(fw::kKccbCmdHealthCheck == 0x2ABC006Fu && fw::kKccbRtnCmdExecuted == 1u);
    static_assert(fw::kRegMipsRemapUnmappedStatus == 0x0868u);
    static_assert(fw::kRegBasePhys == 0x18000000ULL && fw::kDefaultCoreClockHz == 594000000u);

    static_assert(fw::kAuxMmuCacheSync == 0xF100u);
    static_assert(fw::kAuxFwMemCtx == 0x10000u && fw::kAuxFwTdmCtx == 0x10100u);
    static_assert(fw::kAuxClientCcbCtl == 0x10200u && fw::kAuxClientCcb == 0x10400u);
    static_assert(fw::kAuxClientCcbBytes == 0x2000u && fw::kAuxClientCcbSizeLog2 == 13u);
    static_assert(fw::kAuxContextState == 0x14000u && fw::kAuxContextStateBytes == 0x1000u);
    static_assert(fw::kAuxKickUfo == 0x1F000u);
    static_assert(fw::kAuxContextState + fw::kAuxContextStateBytes <= fw::kAuxBlockBytes);
    static_assert(fw::kAuxKickUfo + sizeof(uint32_t) <= fw::kAuxBlockBytes);
    static_assert(fw::kKccbCmdKick == 0x2ABC0065u && fw::kKccbCmdMmucache == 0x2ABC0066u);
    static_assert(fw::kKccbCmdOsOnlineStateConfigure == 0x2ABC0072u);
    static_assert(fw::kKccbCmdDataOffset == 8u);
    static_assert(fw::kKccbMmucacheFlagsOffset == 8u && fw::kKccbMmucacheSyncOffset == 12u);
    static_assert(fw::kKccbMmucacheUpdateOffset == 16u);
    static_assert(fw::kKccbKickContextOffset == 8u && fw::kKccbKickCwOffOffset == 12u);
    static_assert(fw::kKccbKickCwWrapOffset == 16u && fw::kKccbKickNumCleanupOffset == 20u);
    static_assert(fw::kKccbKickCleanupOffset == 24u);
    static_assert(fw::kKccbMmucacheFlagPt == 1u && fw::kKccbMmucacheFlagPd == 2u);
    static_assert(fw::kKccbMmucacheFlagPc == 4u && fw::kKccbMmucacheFlagTlb == 0x18u);
    static_assert(fw::kKccbMmucacheFlagInterrupt == 0x04000000u && fw::kKccbMmucacheFlagsAll == 0x1Fu);
    static_assert(fw::kKccbOsStateDriverIdOffset == 8u && fw::kKccbOsStateOffset == 12u);
    static_assert(fw::kOsStateOnline == 1u && fw::kOsStateOffline == 2u);
    static_assert(fw::kMmuCacheSyncInitial == 0xFFFFFFF6u && fw::kMmuCacheSyncNext == 0xFFFFFFF7u);
    static_assert(fw::kFwMemCtxSize == 32u && fw::kFwMemCtxPcDevPAddr == 0u);
    static_assert(fw::kFwMemCtxPageCatBaseRegSet == 8u && fw::kFwMemCtxBreakpointAddr == 12u);
    static_assert(fw::kFwMemCtxBPHandlerAddr == 16u && fw::kFwMemCtxBreakpointCtl == 20u);
    static_assert(fw::kFwMemCtxFlags == 24u && fw::kFwMemCtxInvalidPcSet == 0xFFFFFFFFu);
    static_assert(fw::kFwCommonCtxSize == 176u && fw::kFwTransferCtxSize == 176u);
    static_assert(fw::kFwTransferCtxSize == fw::kFwCommonCtxSize);
    static_assert(fw::kFwCommonCtxCcbCtl == 0u);
    static_assert(fw::kFwCommonCtxCcb == 4u && fw::kFwCommonCtxCcbMetaDMA == 8u);
    static_assert(fw::kFwCommonCtxState == 24u && fw::kFwCommonCtxFlags == 28u);
    static_assert(fw::kFwCommonCtxPriority == 32u && fw::kFwCommonCtxPrioritySeq == 36u);
    static_assert(fw::kFwCommonCtxRFCmd == 40u && fw::kFwCommonCtxMiscFlags == 44u);
    static_assert(fw::kFwCommonCtxDM == 60u && fw::kFwCommonCtxWaitSignalAddr == 64u);
    static_assert(fw::kFwCommonCtxRobustnessAddr == 96u && fw::kFwCommonCtxMaxDeadline == 104u);
    static_assert(fw::kFwCommonCtxReadOffsetNeedsReset == 108u && fw::kFwCommonCtxFWMemCtx == 136u);
    static_assert(fw::kFwCommonCtxServerID == 140u && fw::kFwCommonCtxPID == 144u);
    static_assert(fw::kFwCommonCtxProcName == 149u && fw::kFwCommonCtxDeferCount == 168u);
    static_assert(fw::kFwCommonCtxMiscHasDeferCount == 0x2u && fw::kFwCommonCtxNameLen == 16u);
    static_assert(fw::kFwCommonCtxStatsStores == 48u && fw::kFwCommonCtxStatsOOM == 52u);
    static_assert(fw::kFwCommonCtxStatsPartial == 56u && fw::kFwCommonCtxWaitSignalNode == 72u);
    static_assert(fw::kFwCommonCtxBufStalledNode == 80u && fw::kFwCommonCtxCBufQueueCtrl == 88u);
    static_assert(fw::kFwCommonCtxWaitingNode == 112u && fw::kFwCommonCtxRunNode == 120u);
    static_assert(fw::kFwCommonCtxLastFailedUFO == 128u && fw::kFwCommonCtxGeomOOMDisabled == 148u);
    static_assert(fw::kFwMaxDeadlineMs == 40000u);
    static_assert(fw::kFwTdmCtxSize == 184u && fw::kFwTdmCtxCommon == 0u);
    static_assert(fw::kFwTdmCtxWorkEstSubmitted == 176u);
    static_assert(fw::kFwCccbCtlSize == 24u && fw::kFwCccbCtlWriteOffset == 0u);
    static_assert(fw::kFwCccbCtlReadOffset == 4u && fw::kFwCccbCtlDepOffset == 8u);
    static_assert(fw::kFwCccbCtlWrapMask == 12u && fw::kFwCccbCtlReadOffset2 == 16u);
    static_assert(fw::kFwCcbHeaderSize == 16u && fw::kFwCcbHeaderType == 0u);
    static_assert(fw::kFwCcbHeaderSizeField == 4u && fw::kFwCcbHeaderExtJobRef == 8u);
    static_assert(fw::kFwCcbHeaderIntJobRef == 12u && fw::kFwCcbAlign == 8u && fw::kFwCcbTypeTask == 0x8000u);
    static_assert(fw::kFwCcbCmdGeom == 0x2ABC80C9u && fw::kFwCcbCmdTqTdm == 0x2ABC80CEu);
    static_assert(fw::kFwCcbCmdTq2D == 0x2ABC80D0u && fw::kFwCcbCmdNull == 0x2ABC80D2u);
    static_assert(fw::kFwCcbCmdFence == 0x2ABC00D4u && fw::kFwCcbCmdUpdate == 0x2ABC00D5u);
    static_assert(fw::kFwCcbCmdPriority == 0x2ABC00D8u && fw::kFwCcbCmdPadding == 0x2ABC00DDu);
    static_assert(fw::kFwUfoSize == 8u && fw::kFwUfoAddr == 0u && fw::kFwUfoValue == 4u);
    static_assert(fw::kKickUfoSentinel == 0xDEADBEEFu && fw::kKickUfoExpected == 0x12345678u);
    static_assert(fw::kFwDmGp == 0u && fw::kFwDmTdm == 1u && fw::kFwDmGeom == 2u);
    static_assert(fw::kFwDm3D == 3u && fw::kFwCcbCmdTq3D == 0x2ABC80CAu);
    static_assert(fw::kClientGpuVaBase == 0x0000000100000000ULL);
    static_assert(fw::kClientGpuVaCli == 0x0000000100000000ULL);
    static_assert(fw::kClientGpuVaUsc == 0x0000000100040000ULL);
    static_assert(fw::kClientGpuVaTest == 0x0000000100080000ULL);

    static_assert(fw::kPdsHeapBase == 0x000000DA00000000ULL);
    static_assert(fw::kUscHeapBase == 0x000000E000000000ULL);
    static_assert(fw::kPdsHeapBase == fw::kPdsExecHeapBase);
    static_assert(fw::kUscHeapBase == fw::kUscExecHeapBase);
    static_assert(fw::kPdsPageOffset == 0x10000ULL);
    static_assert(fw::kPdsPageVa == 0x000000DA00010000ULL);
    static_assert(fw::kUscEotVa == 0x000000E000010000ULL);
    static_assert(fw::kPdsPageVa == fw::kPdsHeapBase + fw::kPdsPageOffset);
    static_assert(fw::kUscEotVa == fw::kUscHeapBase + fw::kPdsPageOffset);
    static_assert(((fw::kPdsPageVa >> 30) & 0x3FFu) == 0x368u);
    static_assert(((fw::kUscEotVa >> 30) & 0x3FFu) == 0x380u);
    static_assert(((fw::kPdsPageVa >> 21) & 0x1FFu) == 0u);
    static_assert(((fw::kUscEotVa >> 21) & 0x1FFu) == 0u);
    static_assert(((fw::kPdsPageVa >> 12) & 0x1FFu) == 0x10u);
    static_assert(((fw::kUscEotVa >> 12) & 0x1FFu) == 0x10u);
    static_assert(fw::kAuxClearUfo == 0x1F004u);
    static_assert(fw::kAuxClearUfo + sizeof(uint32_t) <= fw::kAuxBlockBytes);
    static_assert(fw::kAuxClearUfo >= fw::kAuxKickUfo + sizeof(uint32_t));
    static_assert(fw::kAuxClientCcb + 0xF0u <= fw::kAuxBlockBytes);
    static_assert(fw::kClearUfoSentinel == 0xDEADBEEFu);
    static_assert(fw::kClearUfoExpected == 0x55AA1234u);
    static_assert(fw::kClearWidth == 16u && fw::kClearHeight == 16u &&
                  fw::kClearStrideTexels == 16u);
    static_assert(fw::kClearExpectedWord == 0xFF4080FFu);
    static_assert(fw::kClearWidth * fw::kClearHeight * sizeof(uint32_t) == 1024u);
    static_assert(fw::kTq3dClearPdsWordCount == 10u);
    static_assert(fw::kTq3dClearPdsWordCount * sizeof(uint32_t) == 40u);
    static_assert(fw::kTq3dClearEotOffset == 0x40u);
    static_assert(fw::kTq3dClearEotOffset +
                  fw::kTq3dClearEotCodeWords * sizeof(uint32_t) <= fw::kBlockSize);
    static_assert(fw::kTq3dClearEotCodeWords == 20u);
    static_assert(sizeof(fw::kTq3dClearEotCode) / sizeof(fw::kTq3dClearEotCode[0]) == 20u);
    static_assert(sizeof(fw::kTq3dClearEotNop) / sizeof(fw::kTq3dClearEotNop[0]) == 2u);
    static_assert(fw::kPdsPageOffset + fw::kTq3dClearEotOffset == 0x10040u);

    static_assert(mmu::kPageSize == 4096u && mmu::kPageMask == 0x000000FFFFFFF000ULL);
    static_assert(mmu::kPcEntries == 1024u && mmu::kPdEntries == 512u && mmu::kPtEntries == 512u);
    static_assert(mmu::kPcBytes == 4096u && mmu::kPdBytes == 4096u && mmu::kPtBytes == 4096u);
    static_assert(mmu::kPcValid == 1u && mmu::kPcPending == 2u && mmu::kPcPdBaseMask == 0xFFFFFFF0u);
    static_assert(mmu::kPdValid == 1ULL && mmu::kPdPending == (1ULL << 40) && mmu::kPdPageSize4K == 0ULL);
    static_assert(mmu::kPteValid == 1ULL && mmu::kPteReadOnly == 2ULL);
    static_assert(mmu::kPteCacheCoherent == 4ULL && mmu::kPteSlcBypass == 8ULL);
    static_assert(mmu::kPtePending == 0x20ULL && mmu::kPtePmProtect == (1ULL << 62));

    assert(mmu::pc_index(0x0000000100000000ULL) == 4u);
    assert(mmu::pd_index(0x0000000100000000ULL) == 0u);
    assert(mmu::pt_index(0x0000000100000000ULL) == 0u);
    assert(mmu::pc_index(fw::kClientGpuVaUsc) == 4u);
    assert(mmu::pd_index(fw::kClientGpuVaUsc) == 0u);
    assert(mmu::pt_index(fw::kClientGpuVaUsc) == 0x40u);
    assert(mmu::pt_index(fw::kClientGpuVaTest) == 0x80u);
    assert(mmu::pc_index(0xFFFFFFFFFFULL) == 0x3FFu);
    assert(mmu::pd_index(0xFFFFFFFFFFULL) == 0x1FFu);
    assert(mmu::pt_index(0xFFFFFFFFFFULL) == 0x1FFu);
    assert(mmu::pc_entry(0x4A300000ULL) == 0x4A3001u);
    assert(mmu::pc_entry(0x00AB12345000ULL) == 0xAB123451u);
    assert(mmu::pd_entry(0x4A301000ULL) == 0x4A301001ULL);
    assert(mmu::pte_entry(0x4A302000ULL, mmu::kPteSlcBypass) == 0x4A302009ULL);
    assert(mmu::pte_entry(0x00AB12345000ULL, mmu::kPteSlcBypass | mmu::kPteReadOnly) ==
           0x00AB1234500BULL);

    assert(fw::mips_pte(0x40000000ULL) == 0x01000017u);
    assert(fw::mips_pte(0xF00000000ULL) == 0x3C000017u);
    assert(fw::mips_pte(0x00000000ULL) == 0x00000017u);
    assert(fw::mips_pt_index(0x0u) == 0u);
    assert(fw::mips_pt_index(0x32000u) == 0x32u);
    assert(fw::mips_pt_index(fw::kAuxHeapOffset) == 0x100u);
    assert(fw::mips_pt_index(fw::kFwConfigHeapOffset) == 0x1FD0u);
    assert(fw::mips_pt_index(fw::kFwConfigHeapOffset) + fw::kFwConfigHeapSize / fw::kBlockSize ==
           fw::kMipsPtEntries);
}

void test_image() {
    auto v = make_fw();
    fw::Image img{};
    const char* why = nullptr;
    assert(fw::parse_fw(v.data(), v.size(), img, &why));
    assert(img.fw_info_version == 2);
    assert(img.bvnc == fw::kExpectedBvnc);
    assert(img.fw_version_major == 1 && img.fw_version_minor == 19 && img.fw_version_build == 6345021);
    assert(img.entry_count == 6);
    assert(img.code_size == 0x1A000u);
    assert(img.data_size == 0x5000u);
    assert(img.data_heap_offset == 0x32000u);
    assert(img.find(fw::kMipsCode)->alloc_size == 0x18000u);
    assert(img.find(fw::kMipsBootData)->alloc_offset == 0x3000u);
    assert(img.find(fw::kMipsStack)->alloc_offset == 0x4000u);

    std::vector<uint8_t> code(img.code_size, 0), data(img.data_size, 0);
    assert(fw::load_elf(v.data(), v.size(), img, code.data(), img.code_size, data.data(), img.data_size, &why));
    assert(std::memcmp(code.data() + 0x18000, "EXCT", 4) == 0);
    assert(std::memcmp(code.data() + 0x19000, "BOOT", 4) == 0);
    assert(std::memcmp(code.data(), "\x10\x11\x12\x13\x14\x15\x16\x17", 8) == 0);
    assert(code[0x19004] == 0 && code[0x19007] == 0);
    assert(data[0] == 0 && data[3] == 0);
    assert(std::memcmp(data.data() + 8, "\x30\x31\x32\x33\x34\x35\x36\x37", 8) == 0);

    // Footer mutation failures.
    auto bad = v;
    put64(bad, bad.size() - fw::kBlockSize + 16, 0x00240032003600B7ULL);
    assert(!fw::parse_fw(bad.data(), bad.size(), img, &why));
    bad = v;
    put32(bad, bad.size() - fw::kBlockSize + 0, 3);
    assert(!fw::parse_fw(bad.data(), bad.size(), img, &why));
    assert(!fw::parse_fw(v.data(), v.size() - 1, img, &why));
    assert(!fw::parse_fw(v.data(), fw::kBlockSize, img, &why));
    bad = v;
    put32(bad, bad.size() - fw::kBlockSize + fw::kFwInfoHeaderSize + 12, 0x1000); // alloc > max
    assert(!fw::parse_fw(bad.data(), bad.size(), img, &why));
    bad = v;
    put32(bad, bad.size() - fw::kBlockSize + fw::kFwInfoHeaderSize + 2 * 24, 0); // remove boot code id
    assert(!fw::parse_fw(bad.data(), bad.size(), img, &why));
    bad = v;
    put32(bad, bad.size() - fw::kBlockSize + fw::kFwInfoHeaderSize + 2 * 24 + 20, 0x1a000); // outside code alloc
    assert(!fw::parse_fw(bad.data(), bad.size(), img, &why));

    // ELF mutation failures.
    assert(fw::parse_fw(v.data(), v.size(), img, &why));
    auto elf = v;
    elf[18] = 0; // wrong e_machine low byte
    assert(!fw::load_elf(elf.data(), elf.size(), img, code.data(), img.code_size, data.data(), img.data_size, &why));
    elf = v;
    put32(elf, 52 + 2 * 32 + 8, 0x40000000); // segment outside sections
    assert(!fw::load_elf(elf.data(), elf.size(), img, code.data(), img.code_size, data.data(), img.data_size, &why));
    elf = v;
    put32(elf, 52 + 2 * 32 + 16, 0x10000000); // filesz outside file
    assert(!fw::load_elf(elf.data(), elf.size(), img, code.data(), img.code_size, data.data(), img.data_size, &why));
}

void test_shader() {
    auto v = make_shader();
    fw::ShaderHeader h{};
    const char* why = nullptr;
    assert(fw::parse_shader(v.data(), v.size(), h, &why));
    assert(h.version == fw::kShaderExpectedVersion);
    assert(h.size_fragment == 64 && h.size_tdm_fragment == 16 && h.size_client == fw::kShaderHeaderSize + 40);

    auto bad = v;
    put32(bad, 0, fw::kShaderExpectedVersion - 1);
    assert(!fw::parse_shader(bad.data(), bad.size(), h, &why));
    assert(!fw::parse_shader(v.data(), v.size() - 1, h, &why));
    bad = v;
    put32(bad, 16, 65); // tdm larger than fragment
    assert(!fw::parse_shader(bad.data(), bad.size(), h, &why));
    bad = v;
    put32(bad, 20, 4); // client smaller than header
    assert(!fw::parse_shader(bad.data(), bad.size(), h, &why));
}

void test_phase4() {
    uint32_t pds[fw::kTq3dClearPdsWordCount]{};
    fw::tq3d_clear_pds_words(fw::kClientGpuVaTest, pds);
    assert(pds[0] == 0x00010040u);
    assert(pds[0] == fw::kPdsPageOffset + fw::kTq3dClearEotOffset);
    assert(pds[1] == 0u);
    assert(pds[2] == 0x40020000u);
    assert(pds[3] == 0x00082000u);
    assert(pds[4] == 0x90000002u);
    assert(pds[5] == 0u && pds[6] == 0u && pds[7] == 0u);
    assert(pds[8] == 0xf0040101u);
    assert(pds[9] == 0xf4000002u);

    // The EOT page carries NOPs at 0 and the 80-byte program at 0x40.
    assert(sizeof(fw::kTq3dClearEotCode) / sizeof(fw::kTq3dClearEotCode[0]) == 20u);
    assert(fw::kTq3dClearEotNop[0] == 0x00ee8004u &&
           fw::kTq3dClearEotNop[1] == 0xfffffff2u);
    assert(fw::kTq3dClearEotCode[0] == 0xc280a046u);
    assert(fw::kTq3dClearEotCode[19] == 0xff000088u);
    assert(fw::kTq3dClearEotOffset + 20u * 4u == 0x90u);

    // Client GPU VA mapping indices; the new PC entries must not collide with
    // the phase-2 test window (PC index 4).
    assert(mmu::pc_index(fw::kPdsPageVa) == 0x368u);
    assert(mmu::pc_index(fw::kUscEotVa) == 0x380u);
    assert(mmu::pd_index(fw::kPdsPageVa) == 0u);
    assert(mmu::pd_index(fw::kUscEotVa) == 0u);
    assert(mmu::pt_index(fw::kPdsPageVa) == 0x10u);
    assert(mmu::pt_index(fw::kUscEotVa) == 0x10u);
    assert(mmu::pc_index(fw::kPdsPageVa) != mmu::pc_index(fw::kClientGpuVaTest));
    assert(mmu::pc_index(fw::kUscEotVa) != mmu::pc_index(fw::kClientGpuVaTest));
    assert(mmu::pc_index(fw::kPdsPageVa) != mmu::pc_index(fw::kUscEotVa));

    // TQ_3D clear register block vs. the vendor clear capture (16x16 RGBA8).
    uint32_t regs[fw::kTq3dRegsWords]{};
    fw::tq3d_clear_regs(fw::kClientGpuVaTest, fw::kClearWidth, fw::kClearHeight,
                        fw::kClearStrideTexels, fw::kClearExpectedWord, regs);
    assert(regs[0x00u / 4u] == 0u);
    assert(regs[0x04u / 4u] == 0x00001ff8u);
    assert(regs[0x08u / 4u] == 0xff4080ffu);
    assert(regs[0x18u / 4u] == 0x00010001u);
    assert(regs[0x20u / 4u] == 0x00023000u);
    assert(regs[0x28u / 4u] == 0x00000202u);
    assert(regs[0x2cu / 4u] == 0x00010020u);
    assert(regs[0x30u / 4u] == 0x00010000u);
    assert(regs[0x34u / 4u] == 3u);
    assert(regs[0x3cu / 4u] == 0x000f000fu);
    assert(regs[0x60u / 4u] == 0x68800000u);
    assert(regs[0x64u / 4u] == 0x0200001cu);
    assert(regs[0x68u / 4u] == 0x0000000fu);
    assert(regs[0x6cu / 4u] == 0x0000000fu);
    for (uint32_t i = 0x6cu / 4u + 1u; i < fw::kTq3dRegsWords; ++i) assert(regs[i] == 0u);
    fw::tq3d_clear_regs(0xc0032800ULL, 64u, 64u, 64u, 0xff4080ffu, regs);
    assert(regs[0x18u / 4u] == 0x00040004u);
    assert(regs[0x64u / 4u] == 0x0200007cu);
    fw::tq3d_clear_regs(0xc0032800ULL, 256u, 128u, 320u, 0xff4080ffu, regs);
    assert(regs[0x18u / 4u] == 0x00100008u);
    assert(regs[0x64u / 4u] == 0x0200027cu);
    assert(regs[0x68u / 4u] == 0x0000007fu);
    assert(regs[0x6cu / 4u] == 0x000000ffu);
    fw::tq3d_clear_regs(0xc0032800ULL, 1280u, 1024u, 1280u, 0xff4080ffu, regs);
    assert(regs[0x18u / 4u] == 0x00500040u);
    assert(regs[0x3cu / 4u] == 0x03ff04ffu);
    assert(regs[0x64u / 4u] == 0x020009fcu);
    assert(regs[0x68u / 4u] == 0x000003ffu);
    assert(regs[0x6cu / 4u] == 0x000004ffu);

    // Mapping formulas for the PDS/USC page-table pages.
    const uint64_t pds_pt_pa = 0x12345000ULL;
    const uint64_t pds_pd_pa = 0x23456000ULL;
    const uint64_t pds_page_pa = 0x34567000ULL;
    assert(mmu::pte_entry(pds_page_pa, mmu::kPteSlcBypass) == 0x34567009ULL);
    assert(mmu::pd_entry(pds_pt_pa) == 0x12345001ULL);
    assert(mmu::pc_entry(pds_pd_pa) == 0x234561u);
}

void test_kick_ccb() {
    assert(fw::kMipsHeapBase + fw::kAuxHeapOffset + fw::kAuxClientCcbCtl == 0xC0110200u);
    assert(fw::kMipsHeapBase + fw::kAuxHeapOffset + fw::kAuxClientCcb == 0xC0110400u);
    assert(fw::kMipsHeapBase + fw::kAuxHeapOffset + fw::kAuxFwTdmCtx == 0xC0110100u);
    assert(fw::kMipsHeapBase + fw::kAuxHeapOffset + fw::kAuxFwMemCtx == 0xC0110000u);
    assert(fw::kMipsHeapBase + fw::kAuxHeapOffset + fw::kAuxContextState == 0xC0114000u);
    assert(fw::kMipsHeapBase + fw::kAuxHeapOffset + fw::kAuxKickUfo == 0xC011F000u);

    std::vector<uint8_t> ccb(40, 0);
    put32(ccb, 0x00 + fw::kFwCcbHeaderType, fw::kFwCcbCmdNull);
    put32(ccb, 0x00 + fw::kFwCcbHeaderSizeField, 0);
    put32(ccb, 0x00 + fw::kFwCcbHeaderExtJobRef, 0);
    put32(ccb, 0x00 + fw::kFwCcbHeaderIntJobRef, 0);
    put32(ccb, 0x10 + fw::kFwCcbHeaderType, fw::kFwCcbCmdUpdate);
    put32(ccb, 0x10 + fw::kFwCcbHeaderSizeField, 8u);
    put32(ccb, 0x10 + fw::kFwCcbHeaderExtJobRef, 0);
    put32(ccb, 0x10 + fw::kFwCcbHeaderIntJobRef, 0);
    put32(ccb, 0x20 + fw::kFwUfoAddr, 0xC011F000u);
    put32(ccb, 0x20 + fw::kFwUfoValue, fw::kKickUfoExpected);

    auto get = [&](size_t off) {
        return static_cast<uint32_t>(ccb[off]) |
               (static_cast<uint32_t>(ccb[off + 1]) << 8) |
               (static_cast<uint32_t>(ccb[off + 2]) << 16) |
               (static_cast<uint32_t>(ccb[off + 3]) << 24);
    };
    assert(get(0x00) == fw::kFwCcbCmdNull);
    assert(get(0x04) == 0);
    assert(get(0x10) == fw::kFwCcbCmdUpdate);
    assert(get(0x14) == 8u);
    assert(get(0x20) == 0xC011F000u);
    assert(get(0x24) == fw::kKickUfoExpected);
}

} // namespace

int main() {
    test_constants();
    test_image();
    test_shader();
    test_phase4();
    test_kick_ccb();
    std::puts("pvr-rogue fw parser: ok");
    return 0;
}
