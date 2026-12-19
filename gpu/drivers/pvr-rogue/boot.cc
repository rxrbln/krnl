// PowerVR Rogue (BXE-4-32, JH7110) firmware image load and MIPS boot
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/endian.h"
#include "common/klog.h"
#include "common/read_all.h"
#include "drivers/pvr-rogue/boot.h"
#include "drivers/pvr-rogue/fw_defs.h"
#include "drivers/pvr-rogue/fw_image.h"
#include "drivers/pvr-rogue/regs.h"

namespace pvr::rogue {

namespace {

const char* const kFwPaths[] = {
    "/lib/firmware/rgx.fw.36.50.54.182",
    "/fat/firmware/rgx.fw.36.50.54.182",
    "/fat/rgx.fw.36.50.54.182",
    "/ext2/lib/firmware/rgx.fw.36.50.54.182",
    "/ext2/firmware/rgx.fw.36.50.54.182",
    "/ext2/rgx.fw.36.50.54.182",
    "/lib/firmware/rgx.fw",
    "/fat/firmware/rgx.fw",
    "/fat/rgx.fw",
    "/ext2/rgx.fw",
};

const char* const kShaderPaths[] = {
    "/lib/firmware/rgx.sh.36.50.54.182",
    "/fat/firmware/rgx.sh.36.50.54.182",
    "/fat/rgx.sh.36.50.54.182",
    "/ext2/lib/firmware/rgx.sh.36.50.54.182",
    "/ext2/firmware/rgx.sh.36.50.54.182",
    "/ext2/rgx.sh.36.50.54.182",
    "/lib/firmware/rgx.sh",
    "/fat/firmware/rgx.sh",
    "/fat/rgx.sh",
    "/ext2/rgx.sh",
};

struct DmaBlock {
    uint8_t* va = nullptr;
    uint64_t pa = 0;
    uint32_t pages = 0;
    uint32_t bytes = 0;
};

void put32(uint8_t* p, uint32_t off, uint32_t v) {
    v = abi::cpu_to_le32(v);
    __builtin_memcpy(p + off, &v, sizeof(v));
}

void put64(uint8_t* p, uint32_t off, uint64_t v) {
    v = abi::cpu_to_le64(v);
    __builtin_memcpy(p + off, &v, sizeof(v));
}

uint32_t get32(const uint8_t* p, uint32_t off) {
    uint32_t v = 0;
    __builtin_memcpy(&v, p + off, sizeof(v));
    return abi::le32_to_cpu(v);
}

uint32_t volatile_get32(const uint8_t* p, uint32_t off) {
    return abi::le32_to_cpu(*reinterpret_cast<volatile const uint32_t*>(p + off));
}

bool read_first(abi::IoRing& ring, const char* const* paths, size_t count,
                usr::Vec<char>& out, const char** used_path) {
    for (size_t i = 0; i < count; ++i) {
        if (usr::read_all(ring, paths[i], out)) {
            if (used_path) *used_path = paths[i];
            return true;
        }
    }
    return false;
}

bool alloc_dma(abi::IoRing& ring, DmaBlock& block, uint32_t pages, uint64_t tag) {
    uint64_t pa = 0;
    uint64_t va = 0;
    abi::Sqe q = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, 0,
                               pages * fw::kBlockSize, 0, tag);
    q.aux[0] = reinterpret_cast<uintptr_t>(&pa);
    q.aux[1] = reinterpret_cast<uintptr_t>(&va);
    q.aux[2] = 0;
    const int32_t rc = usr::ring_call(ring, q);
    if (rc != 0 || pa == 0 || va == 0) return false;
    block.va = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(va));
    block.pa = pa;
    block.pages = pages;
    block.bytes = pages * fw::kBlockSize;
    return true;
}

bool flush_range(abi::IoRing& ring, const void* va, size_t bytes) {
    if (!va || bytes == 0) return true;
    asm volatile("fence iorw, iorw" ::: "memory");
    abi::Sqe q = usr::make_sqe(abi::OpCode::kAdvise, 0,
                               reinterpret_cast<uintptr_t>(va),
                               static_cast<uint32_t>(bytes),
                               abi::kAdvCacheFlush, 0);
    return usr::ring_call(ring, q) == abi::kErrOk;
}

struct Mmio {
    uintptr_t base;

    uint32_t rd32(uint32_t off) const {
        return abi::le32_to_cpu(*reinterpret_cast<volatile const uint32_t*>(base + off));
    }
    void wr32(uint32_t off, uint32_t v) const {
        *reinterpret_cast<volatile uint32_t*>(base + off) = abi::cpu_to_le32(v);
    }
    uint64_t rd64(uint32_t off) const {
        return abi::le64_to_cpu(*reinterpret_cast<volatile const uint64_t*>(base + off));
    }
    void wr64(uint32_t off, uint64_t v) const {
        *reinterpret_cast<volatile uint64_t*>(base + off) = abi::cpu_to_le64(v);
    }
};

void mmio_fence() {
    asm volatile("fence iorw, iorw" ::: "memory");
}

void write_remap(const Mmio& mmio, uint32_t cfg1, uint32_t cfg2,
                 uint32_t phys_in, uint64_t phys_out) {
    mmio.wr64(cfg1, static_cast<uint64_t>(phys_in) | fw::kMipsRemapModeEnable);
    mmio.wr64(cfg2, (phys_out & fw::kMipsRemapAddrOutMask) | fw::kMipsRemapSegmentLog2);
}

void start_mips_gpu(abi::IoRing& ring, const Mmio& mmio, uint64_t boot_code_pa,
                    uint64_t boot_data_pa, uint64_t exception_code_pa) {
    // SYS_BUS_SECURE_RESET
    mmio.wr32(fw::kRegSysBusSecure, 0);
    (void)mmio.rd32(fw::kRegSysBusSecure);

    // Put everything into soft reset, then release Rascal/Dust, then
    // everything except the MIPS/Garten domain.
    mmio.wr64(fw::kRegSoftReset, fw::kSoftResetMask);
    (void)mmio.rd64(fw::kRegSoftReset);
    mmio.wr64(fw::kRegSoftReset, fw::kSoftResetMask ^ fw::kSoftResetRascalDusts);
    (void)mmio.rd64(fw::kRegSoftReset);
    mmio.wr64(fw::kRegSoftReset, fw::kSoftResetGarten);
    (void)mmio.rd64(fw::kRegSoftReset);

    // SLC: PVR HASH1, preserve PSG hazard check, bypass burst combiner
    // because the BXE-4-32 SLC line is 512 bits (< 1024 bits).
    uint32_t slc = mmio.rd32(fw::kRegSlcCtrlMisc);
    slc = fw::kSlcCtrlMiscAddrDecodePvrHash1 |
          (slc & fw::kSlcCtrlMiscPsgHazard) |
          fw::kSlcCtrlMiscBypassBurstCombiner;
    mmio.wr32(fw::kRegSlcCtrlMisc, slc);

    // MIPS wrapper: 36-bit physical bus uses the register-bank virtual base.
    mmio.wr32(fw::kRegMipsWrapperConfig, fw::kMipsWrapperConfigValue);

    write_remap(mmio, fw::kRegMipsRemap1Cfg1, fw::kRegMipsRemap1Cfg2,
                fw::kMipsRemapBootPhysIn, boot_code_pa);
    // BRN 63553: 36-bit cores need a second boot remap so unmapped accesses
    // to PA 0 do not walk address 0.
    write_remap(mmio, fw::kRegMipsRemap5Cfg1, fw::kRegMipsRemap5Cfg2,
                0, boot_code_pa);
    write_remap(mmio, fw::kRegMipsRemap2Cfg1, fw::kRegMipsRemap2Cfg2,
                fw::kMipsRemapDataPhysIn, boot_data_pa);
    write_remap(mmio, fw::kRegMipsRemap3Cfg1, fw::kRegMipsRemap3Cfg2,
                fw::kMipsRemapCodePhysIn, exception_code_pa);

    mmio.wr64(fw::kRegGartenWrapperConfig, fw::kGartenIdleCtrlMeta);
    mmio.wr32(fw::kRegMipsDebugConfig, 0);

    // AXI-ACE Lite must be configured before the first BIF transaction.
    mmio.wr64(fw::kRegAxiAceLiteConfig, fw::kAxiAceLiteConfigValue);
    mmio_fence();

    // At least 16 cycles before releasing the FW processor.
    usr::sleep_ms(ring, 1);
    mmio.wr64(fw::kRegSoftReset, 0);
    (void)mmio.rd64(fw::kRegSoftReset);
    usr::sleep_ms(ring, 1);
}

bool wait_sysinit_flag(abi::IoRing& ring, const uint8_t* sysinit, uint32_t off,
                       uint32_t want, uint32_t timeout_ms, uint32_t step_ms,
                       uint32_t& last_value) {
    // Polling sysinit requires a cache clean+invalidate on every sample: the
    // U74 caches are not coherent with the GPU and the CPU has just written
    // this structure.
    uint32_t elapsed = 0;
    for (;;) {
        (void)flush_range(ring, sysinit + off, 4);
        last_value = volatile_get32(sysinit, off);
        if ((last_value & 0xFFu) == want) return true;
        if (elapsed >= timeout_ms) return false;
        usr::sleep_ms(ring, step_ms);
        elapsed += step_ms;
    }
}

} // namespace

const char* boot_phase_name(BootPhase phase) {
    switch (phase) {
        case BootPhase::kNotAttempted: return "not-attempted";
        case BootPhase::kNoFirmware: return "no-firmware";
        case BootPhase::kBadFirmware: return "bad-firmware";
        case BootPhase::kNoMemory: return "no-memory";
        case BootPhase::kBootTimeout: return "boot-timeout";
        case BootPhase::kBooted: return "booted";
        case BootPhase::kError: return "error";
    }
    return "unknown";
}

void boot_firmware(abi::IoRing& ring, uintptr_t mmio_va, uint32_t mmio_size,
                   uint32_t irq, BootStatus& st) {
    st = BootStatus{};
    if (mmio_va == 0 || mmio_size < fw::kRegMipsDebugConfig + 4u) {
        st.phase = BootPhase::kError;
        usr::KlogLine(ring).s("[pvr-rogue] boot: invalid mmio mapping")
            .s(" va=0x").x(static_cast<uint32_t>(mmio_va >> 32))
            .x(static_cast<uint32_t>(mmio_va))
            .s(" size=0x").x(mmio_size);
        return;
    }

    usr::Vec<char> fw_raw;
    const char* fw_path = nullptr;
    if (!read_first(ring, kFwPaths, sizeof(kFwPaths) / sizeof(kFwPaths[0]), fw_raw, &fw_path)) {
        st.phase = BootPhase::kNoFirmware;
        usr::KlogLine(ring).s("[pvr-rogue] boot: firmware image not found");
        return;
    }

    const uint8_t* fw_data = reinterpret_cast<const uint8_t*>(fw_raw.data());
    const size_t fw_bytes = fw_raw.size() ? fw_raw.size() - 1u : 0u; // read_all appends NUL
    fw::Image image{};
    const char* why = nullptr;
    if (!fw::parse_fw(fw_data, fw_bytes, image, &why)) {
        st.phase = BootPhase::kBadFirmware;
        usr::KlogLine(ring).s("[pvr-rogue] boot: bad firmware ").s(fw_path)
            .s(": ").s(why ? why : "parse error");
        return;
    }
    st.fw_major = image.fw_version_major;
    st.fw_minor = image.fw_version_minor;
    st.fw_build = image.fw_version_build;

    usr::KlogLine(ring).s("[pvr-rogue] fw ").s(fw_path)
        .s(" version=").u(image.fw_version_major).s(".").u(image.fw_version_minor)
        .s(" build=").u(image.fw_version_build)
        .s(" bvnc=0x").x(static_cast<uint32_t>(image.bvnc >> 32))
        .x(static_cast<uint32_t>(image.bvnc))
        .s(" code=0x").x(image.code_size)
        .s(" data=0x").x(image.data_size)
        .s(" data_off=0x").x(image.data_heap_offset);

    // Shader firmware is not required for the boot handshake, but validate it
    // when present so bring-up catches a mismatched upload early.
    {
        usr::Vec<char> sh_raw;
        const char* sh_path = nullptr;
        if (read_first(ring, kShaderPaths, sizeof(kShaderPaths) / sizeof(kShaderPaths[0]), sh_raw, &sh_path)) {
            const size_t sh_bytes = sh_raw.size() ? sh_raw.size() - 1u : 0u;
            fw::ShaderHeader sh{};
            if (fw::parse_shader(reinterpret_cast<const uint8_t*>(sh_raw.data()), sh_bytes, sh, &why)) {
                st.shader_ok = true;
                st.shader_version = sh.version;
                st.shader_bytes = static_cast<uint32_t>(sh_bytes);
                usr::KlogLine(ring).s("[pvr-rogue] shader ").s(sh_path)
                    .s(" version=0x").x(sh.version).s(" bytes=").u(st.shader_bytes);
            } else {
                usr::KlogLine(ring).s("[pvr-rogue] bad shader ").s(sh_path)
                    .s(": ").s(why ? why : "parse error");
            }
        } else {
            usr::KlogLine(ring).s("[pvr-rogue] shader image not found (boot continues)");
        }
    }

    if (image.code_size > fw::kAuxHeapOffset ||
        image.data_heap_offset > fw::kAuxHeapOffset ||
        image.data_size > fw::kAuxHeapOffset - image.data_heap_offset) {
        st.phase = BootPhase::kBadFirmware;
        usr::KlogLine(ring).s("[pvr-rogue] boot: firmware heap layout overlaps auxiliary area");
        return;
    }

    const uint32_t code_pages = (image.code_size + fw::kBlockSize - 1u) / fw::kBlockSize;
    const uint32_t data_pages = (image.data_size + fw::kBlockSize - 1u) / fw::kBlockSize;
    const uint32_t config_pages = fw::kFwConfigHeapSize / fw::kBlockSize;
    const uint32_t pt_pages = (fw::kMipsPtBytes + 3u * fw::kBlockSize) / fw::kBlockSize; // 11 pages for 16 KiB alignment

    DmaBlock code{}, data{}, aux{}, config{}, pt_block{};
    if (!alloc_dma(ring, code, code_pages, 0x7101) ||
        !alloc_dma(ring, data, data_pages, 0x7102) ||
        !alloc_dma(ring, aux, fw::kAuxBlockPages, 0x7103) ||
        !alloc_dma(ring, config, config_pages, 0x7104) ||
        !alloc_dma(ring, pt_block, pt_pages, 0x7105)) {
        st.phase = BootPhase::kNoMemory;
        usr::KlogLine(ring).s("[pvr-rogue] boot: DMA allocation failed")
            .s(" code_pages=").u(code_pages)
            .s(" data_pages=").u(data_pages)
            .s(" config_pages=").u(config_pages)
            .s(" pt_pages=").u(pt_pages);
        return;
    }

    const uint64_t pt_align = (uint64_t{1} << fw::kMipsPtLog2PageSize) - 1u;
    const uint64_t pt_pa = (pt_block.pa + pt_align) & ~pt_align;
    const uint32_t pt_off = static_cast<uint32_t>(pt_pa - pt_block.pa);
    uint8_t* const pt = pt_block.va + pt_off;
    if (pt_off + fw::kMipsPtBytes > pt_block.bytes) {
        st.phase = BootPhase::kError;
        usr::KlogLine(ring).s("[pvr-rogue] boot: page table alignment overflow");
        return;
    }

    if (!fw::load_elf(fw_data, fw_bytes, image, code.va, code.bytes, data.va, data.bytes, &why)) {
        st.phase = BootPhase::kBadFirmware;
        usr::KlogLine(ring).s("[pvr-rogue] boot: ELF load failed: ").s(why ? why : "error");
        return;
    }

    // Build the MIPS page table for the 32 MiB firmware heap.
    __builtin_memset(pt, 0, fw::kMipsPtBytes);
    auto map_block = [&](uint32_t heap_off, const DmaBlock& b) -> bool {
        const uint32_t first = fw::mips_pt_index(heap_off);
        if ((heap_off & (fw::kBlockSize - 1u)) != 0 || first + b.pages > fw::kMipsPtEntries) return false;
        for (uint32_t i = 0; i < b.pages; ++i) {
            const uint32_t pte = fw::mips_pte(b.pa + static_cast<uint64_t>(i) * fw::kBlockSize);
            __builtin_memcpy(pt + (first + i) * 4u, &pte, sizeof(pte)); // target is little-endian too
        }
        return true;
    };
    if (!map_block(0u, code) ||
        !map_block(image.data_heap_offset, data) ||
        !map_block(fw::kAuxHeapOffset, aux) ||
        !map_block(fw::kFwConfigHeapOffset, config)) {
        st.phase = BootPhase::kError;
        usr::KlogLine(ring).s("[pvr-rogue] boot: page table population failed");
        return;
    }

    const fw::LayoutEntry* boot_data_le = image.find(fw::kMipsBootData);
    const fw::LayoutEntry* stack_le = image.find(fw::kMipsStack);
    const fw::LayoutEntry* exc_le = image.find(fw::kMipsExceptionsCode);
    const fw::LayoutEntry* boot_le = image.find(fw::kMipsBootCode);
    if (!boot_data_le || !stack_le || !exc_le || !boot_le) {
        st.phase = BootPhase::kBadFirmware;
        return;
    }
    const uint32_t boot_data_off = boot_data_le->alloc_offset;
    uint8_t* const boot_cfg = data.va + boot_data_off;
    put64(boot_cfg, fw::kBootDataStackPhys, data.pa + stack_le->alloc_offset);
    put64(boot_cfg, fw::kBootDataRegBase, fw::kRegBasePhys);
    put64(boot_cfg, fw::kBootDataPtPhys + 0u, pt_pa);
    put64(boot_cfg, fw::kBootDataPtPhys + 8u,
          pt_pa + (uint64_t{1} << fw::kMipsPtLog2PageSize));
    put64(boot_cfg, fw::kBootDataPtPhys + 16u, 0);
    put64(boot_cfg, fw::kBootDataPtPhys + 24u, 0);
    put32(boot_cfg, fw::kBootDataPtLog2PageSize, fw::kMipsPtLog2PageSize);
    put32(boot_cfg, fw::kBootDataPtNumPages, fw::kMipsPtNumPages);
    put32(boot_cfg, fw::kBootDataReserved1, 0);
    put32(boot_cfg, fw::kBootDataReserved2, 0);

    auto fw_addr = [](uint32_t heap_off) -> uint32_t {
        return fw::kMipsHeapBase + heap_off;
    };
    auto aux_fw = [&](uint32_t off) -> uint32_t {
        return fw_addr(fw::kAuxHeapOffset + off);
    };

    // Config heap objects.
    uint8_t* const conn = config.va + fw::kConfigConnectionCtlOffset;
    uint8_t* const osinit = config.va + fw::kConfigOsInitOffset;
    uint8_t* const sysinit = config.va + fw::kConfigSysInitOffset;
    __builtin_memset(conn, 0, fw::kConnSize);
    __builtin_memset(osinit, 0, fw::kOsInitSize);
    __builtin_memset(sysinit, 0, fw::kSysInitSize);

    put32(osinit, fw::kOsInitKccbCtl, aux_fw(fw::kAuxKccbCtl));
    put32(osinit, fw::kOsInitKccb, aux_fw(fw::kAuxKccb));
    put32(osinit, fw::kOsInitKccbRtn, aux_fw(fw::kAuxKccbRtn));
    put32(osinit, fw::kOsInitFwccbCtl, aux_fw(fw::kAuxFwccbCtl));
    put32(osinit, fw::kOsInitFwccb, aux_fw(fw::kAuxFwccb));
    put32(osinit, fw::kOsInitWorkEstCtl, 0);
    put32(osinit, fw::kOsInitWorkEstCcb, 0);
    put32(osinit, fw::kOsInitHwrInfoBuf, aux_fw(fw::kAuxHwrInfoBuf));
    put32(osinit, fw::kOsInitHwrDebugDumpLimit, 0);
    put32(osinit, fw::kOsInitOsData, aux_fw(fw::kAuxOsData));
    const uint32_t comp = fw::kOsInitCompChecks;
    put32(osinit, comp + fw::kCompHwBvnc + fw::kCompBvncLayout, fw::kCompLayoutVersion);
    put32(osinit, comp + fw::kCompFwBvnc + fw::kCompBvncLayout, fw::kCompLayoutVersion);

    // Auxiliary main-heap structures.
    uint8_t* const aux_va = aux.va;
    __builtin_memset(aux_va, 0, aux.bytes);
    for (uint32_t off = 0; off < fw::kBlockSize; off += 4u) {
        put32(aux_va, fw::kAuxFaultPage + off, 0xDEADBEE0u);
    }

    uint8_t* const osdata = aux_va + fw::kAuxOsData;
    put32(osdata, fw::kOsDataFwConfigFlags, fw::kOsDataConfigFlagsValue);
    put32(osdata, fw::kOsDataPowerSync, aux_fw(fw::kAuxPowerSync));

    uint8_t* const sysdata = aux_va + fw::kAuxSysData;
    put32(sysdata, fw::kSysDataConfigFlags, 0);
    put32(sysdata, fw::kSysDataPowState, fw::kSysDataPowOff);

    uint8_t* const runtime = aux_va + fw::kAuxRuntimeCfg;
    put32(runtime, fw::kRuntimeActivePmLatency, 0);
    put32(runtime, fw::kRuntimeCfgFlags, 0);
    put32(runtime, fw::kRuntimeActivePmPersistent, 1);
    put32(runtime, fw::kRuntimeCoreClockSpeed, fw::kDefaultCoreClockHz);
    put32(runtime, fw::kRuntimeDefaultDusts, fw::kDefaultDusts);
    put32(runtime, fw::kRuntimePhrMode, 0);
    put32(runtime, fw::kRuntimeHcsDeadline, fw::kDefaultHcsDeadlineMs);
    put32(runtime, fw::kRuntimeWdgPeriod, 0); // no watchdog in bring-up
    put32(runtime, fw::kRuntimeDriverPriority, 0);
    put32(runtime, fw::kRuntimeDriverIsolation, 0);
    put32(runtime, fw::kRuntimeHwPerfBuf, 0);

    uint8_t* const kccb_ctl = aux_va + fw::kAuxKccbCtl;
    put32(kccb_ctl, fw::kCcbCtlWriteOffset, 0);
    put32(kccb_ctl, fw::kCcbCtlReadOffset, 0);
    put32(kccb_ctl, fw::kCcbCtlWrapMask, fw::kKccbNumCmds - 1u);
    put32(kccb_ctl, fw::kCcbCtlCmdSize, fw::kKccbCmdSize);

    uint8_t* const fwccb_ctl = aux_va + fw::kAuxFwccbCtl;
    put32(fwccb_ctl, fw::kCcbCtlWriteOffset, 0);
    put32(fwccb_ctl, fw::kCcbCtlReadOffset, 0);
    put32(fwccb_ctl, fw::kCcbCtlWrapMask, fw::kFwccbNumCmds - 1u);
    put32(fwccb_ctl, fw::kCcbCtlCmdSize, fw::kFwccbCmdSize);

    // SYSINIT.
    put64(sysinit, fw::kSysInitFaultPhys, aux.pa + fw::kAuxFaultPage);
    put64(sysinit, fw::kSysInitPdsExecBase, fw::kPdsExecHeapBase);
    put64(sysinit, fw::kSysInitUscExecBase, fw::kUscExecHeapBase);
    put64(sysinit, fw::kSysInitFbcdcBase, fw::kFbcdcHeapBase);
    put64(sysinit, fw::kSysInitFbcdcLargeBase, fw::kFbcdcLargeHeapBase);
    put64(sysinit, fw::kSysInitTextureHeapBase, fw::kTextureHeapBase);
    put32(sysinit, fw::kSysInitRuntimeCfg, aux_fw(fw::kAuxRuntimeCfg));
    put32(sysinit, fw::kSysInitTraceBufCtl, aux_fw(fw::kAuxTraceBuf));
    put32(sysinit, fw::kSysInitFwSysData, aux_fw(fw::kAuxSysData));
    put32(sysinit, fw::kSysInitGpuUtilCb, aux_fw(fw::kAuxGpuUtil));
    put32(sysinit, fw::kSysInitAlignChecks, 0);
    put32(sysinit, fw::kSysInitInitialCoreClockSpeed, fw::kDefaultCoreClockHz);
    put32(sysinit, fw::kSysInitInitialActivePmLatency, 0);
    put32(sysinit, fw::kSysInitFirmwareStarted, 0);
    put32(sysinit, fw::kSysInitMarkerVal, 1);
    put32(sysinit, fw::kSysInitFirmwareStartedTimestamp, 0);
    put32(sysinit, fw::kSysInitJonesDisableMask, 0);
    put32(sysinit, fw::kSysInitFirmwarePerf, 0);
    put32(sysinit, fw::kSysInitCoreClockRate, 0);
    put32(sysinit, fw::kSysInitGpioValidationMode, 0);
    put32(sysinit, fw::kSysInitTfbcCompressionControl, 0);

    // Make all firmware memory visible to the GPU before releasing reset.
    flush_range(ring, code.va, code.bytes);
    flush_range(ring, data.va, data.bytes);
    flush_range(ring, aux.va, aux.bytes);
    flush_range(ring, config.va, config.bytes);
    flush_range(ring, pt_block.va, pt_block.bytes);

    const uint64_t boot_code_pa = code.pa + boot_le->alloc_offset;
    const uint64_t boot_data_pa = data.pa + boot_data_le->alloc_offset;
    const uint64_t exception_code_pa = code.pa + exc_le->alloc_offset;

    const Mmio mmio{mmio_va};
    usr::KlogLine(ring).s("[pvr-rogue] boot: starting MIPS fw")
        .s(" code_pa=0x").x(static_cast<uint32_t>(boot_code_pa >> 32))
        .x(static_cast<uint32_t>(boot_code_pa))
        .s(" data_pa=0x").x(static_cast<uint32_t>(boot_data_pa >> 32))
        .x(static_cast<uint32_t>(boot_data_pa))
        .s(" pt_pa=0x").x(static_cast<uint32_t>(pt_pa >> 32))
        .x(static_cast<uint32_t>(pt_pa));
    start_mips_gpu(ring, mmio, boot_code_pa, boot_data_pa, exception_code_pa);

    uint32_t flag = 0;
    const bool started = wait_sysinit_flag(ring, config.va + fw::kConfigSysInitOffset,
                                           fw::kSysInitFirmwareStarted, 1u, 3000u, 5u, flag);
    st.firmware_started = flag;
    flush_range(ring, config.va, config.bytes);
    flush_range(ring, aux.va, aux.bytes);

    st.conn_fw_state = get32(conn, fw::kConnFwState);
    st.conn_os_state = get32(conn, fw::kConnOsState);
    st.pow_state = get32(aux_va + fw::kAuxSysData, fw::kSysDataPowState);
    st.mips_irq_status = mmio.rd32(fw::kRegMipsIrqStatus);
    st.mips_exception_status = mmio.rd32(fw::kRegMipsExceptionStatus);
    st.mips_unmapped_status = mmio.rd32(fw::kRegMipsRemapUnmappedStatus);
    st.firmware_timestamp = get32(sysinit, fw::kSysInitFirmwareStartedTimestamp);

    if (!started) {
        // The bootloader records its progress and exception state in the
        // MIPS_BOOT_DATA page, and the NMI handler copies MIPS state into
        // SYSINIT.  Clean/invalidate before reading those CPU-written pages.
        flush_range(ring, data.va + boot_data_off, fw::kBlockSize);
        flush_range(ring, sysinit, fw::kMipsStateSize);
        st.boot_stage = get32(data.va, boot_data_off + fw::kBootStageOffset);
        st.fw_error_state = get32(data.va, boot_data_off + fw::kBootErrStateOffset);
        st.fw_error_epc = get32(sysinit, fw::kSysInitMipsState + fw::kMipsStateErrorEpc);
        st.fw_sync = get32(sysinit, fw::kSysInitMipsState + fw::kMipsStateSync);
        st.fw_cause = get32(sysinit, fw::kSysInitMipsState + fw::kMipsStateCause);
        st.comp_updated = get32(osinit, comp + fw::kCompUpdated);
        st.phase = BootPhase::kBootTimeout;
        usr::KlogLine(ring).s("[pvr-rogue] firmware boot timeout")
            .s(" stage=").u(st.boot_stage)
            .s(" errstate=0x").x(st.fw_error_state)
            .s(" errpc=0x").x(st.fw_error_epc)
            .s(" cause=0x").x(st.fw_cause)
            .s(" sync=0x").x(st.fw_sync)
            .s(" irq=0x").x(st.mips_irq_status)
            .s(" exc=0x").x(st.mips_exception_status)
            .s(" unmapped=0x").x(st.mips_unmapped_status)
            .s(" fw=0x").x(st.conn_fw_state)
            .s(" os=0x").x(st.conn_os_state)
            .s(" comp=").u(st.comp_updated);
        return;
    }

    // Firmware wrote its compatibility block while starting.  It may set
    // bFirmwareStarted slightly before bUpdated; give it a short grace period.
    uint32_t updated = 0;
    if (!wait_sysinit_flag(ring, osinit, comp + fw::kCompUpdated, 1u, 500u, 5u, updated)) {
        (void)flush_range(ring, osinit + comp, fw::kCompSize);
        updated = get32(osinit, comp + fw::kCompUpdated);
    }
    flush_range(ring, osinit + comp, fw::kCompSize);
    st.comp_updated = updated;
    st.fw_processor_version = get32(osinit, comp + fw::kCompFwProcVer);
    st.ddk_version = get32(osinit, comp + fw::kCompDdkVer);
    st.ddk_build = get32(osinit, comp + fw::kCompDdkBuild);
    st.build_options = get32(osinit, comp + fw::kCompBuildOpts);
    st.comp_hw_bvnc_lo = get32(osinit, comp + fw::kCompHwBvnc + fw::kCompBvncValue);
    st.comp_hw_bvnc_hi = get32(osinit, comp + fw::kCompHwBvnc + fw::kCompBvncValue + 4u);
    st.comp_fw_bvnc_lo = get32(osinit, comp + fw::kCompFwBvnc + fw::kCompBvncValue);
    st.comp_fw_bvnc_hi = get32(osinit, comp + fw::kCompFwBvnc + fw::kCompBvncValue + 4u);
    st.phase = BootPhase::kBooted;

    usr::KlogLine(ring).s("[pvr-rogue] firmware boot ok")
        .s(" ts=").x(st.firmware_timestamp)
        .s(" comp=").u(st.comp_updated)
        .s(" fwproc=0x").x(st.fw_processor_version)
        .s(" ddk=0x").x(st.ddk_version)
        .s(" build=").u(st.ddk_build)
        .s(" hw_bvnc=0x").x(st.comp_hw_bvnc_hi).x(st.comp_hw_bvnc_lo)
        .s(" fw_bvnc=0x").x(st.comp_fw_bvnc_hi).x(st.comp_fw_bvnc_lo)
        .s(" pow=").u(st.pow_state)
        .s(" fw_state=").u(st.conn_fw_state)
        .s(" os_state=").u(st.conn_os_state)
        .s(" irq=").u(irq);
}

} // namespace pvr::rogue
