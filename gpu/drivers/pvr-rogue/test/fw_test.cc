// Host checks for PowerVR Rogue firmware parsing and boot constants
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/pvr-rogue/fw_defs.h"
#include "drivers/pvr-rogue/fw_image.h"
#include "drivers/pvr-rogue/regs.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {

namespace fw = pvr::rogue::fw;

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
    static_assert(fw::kSoftResetMask == 0x00E7FFFFFFFFFC3DULL);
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
    static_assert(fw::kRegMipsIrqClear == 0x08B0u && fw::kRegMipsExceptionStatus == 0x08D0u);
    static_assert(fw::kRegMipsRemapUnmappedStatus == 0x0868u);
    static_assert(fw::kRegBasePhys == 0x18000000ULL && fw::kDefaultCoreClockHz == 594000000u);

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

} // namespace

int main() {
    test_constants();
    test_image();
    test_shader();
    std::puts("pvr-rogue fw parser: ok");
    return 0;
}
