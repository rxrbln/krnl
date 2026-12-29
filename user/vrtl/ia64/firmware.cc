// vrtl: virtual IA-64 PAL/SAL firmware emulation and ACPI/handoff tables
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "firmware.h"

#include "hw/ia64_vti.h"
#include "libc/string.h"

namespace vrtl::ia64 {

namespace {

uint8_t acpi_checksum(const uint8_t* p, size_t n) {
    uint8_t sum = 0;
    for (size_t i = 0; i < n; ++i) sum = static_cast<uint8_t>(sum + p[i]);
    return static_cast<uint8_t>(0u - sum);
}

void wr16(uint8_t* p, uint16_t v) { memcpy(p, &v, 2); }
void wr32(uint8_t* p, uint32_t v) { memcpy(p, &v, 4); }
void wr64(uint8_t* p, uint64_t v) { memcpy(p, &v, 8); }

void init_sdt(uint8_t* p, const char sig[4], uint32_t len, uint8_t rev) {
    memset(p, 0, len);
    memcpy(p + 0, sig, 4);
    wr32(p + 4, len);
    p[8] = rev;
    memcpy(p + 10, "VRTL64", 6);
    memcpy(p + 16, "IA64VPC ", 8);
    wr32(p + 24, 1u);
    memcpy(p + 28, "KRNL", 4);
    wr32(p + 32, 1u);
}

} // namespace

bool Firmware::install(Vm& vm, uint32_t cpus, uint64_t uart_base, uint32_t uart_irq,
                       uint64_t iosapic_base, uint64_t lsapic_base, uint64_t ecam_base,
                       uint64_t pci_mmio_base, uint64_t pci_io_base, uint64_t /*counter_hz*/,
                       const char* cmdline, uint64_t initrd_start, uint64_t initrd_size) {
    // 1. Assembled IA-64 PAL_PROC & SAL_PROC trampoline bundles:
    //    PAL_PROC: break.m 0x110000;; br.many b0;;
    //    SAL_PROC: break.m 0x110001;; br.ret.sptk.many b0;;
    static constexpr uint64_t kPalStub[4] = {
        0x000002000800000aULL, 0x0004000000000200ULL,
        0x0000000100000019ULL, 0x0080000800000200ULL,
    };
    static constexpr uint64_t kSalStub[4] = {
        0x000002000800080aULL, 0x0004000000000200ULL,
        0x0000000100000019ULL, 0x0084000880000200ULL,
    };
    if (!vm.copy_to(kPalStubAddr, kPalStub, sizeof(kPalStub)) ||
        !vm.copy_to(kSalStubAddr, kSalStub, sizeof(kSalStub))) return false;

    // 1b. NUL-terminated kernel command line at kCmdlineAddr (up to 2047 chars)
    char cmd_buf[2048]{};
    const bool has_cmd = cmdline && cmdline[0] != '\0';
    if (has_cmd) {
        size_t len = strlen(cmdline);
        if (len >= sizeof(cmd_buf)) len = sizeof(cmd_buf) - 1u;
        memcpy(cmd_buf, cmdline, len);
        cmd_buf[len] = '\0';
    }
    if (!vm.copy_to(kCmdlineAddr, cmd_buf, sizeof(cmd_buf))) return false;

    // 1c. Minimal EFI 1.10 System Table + Configuration Table (ACPI 2.0 + SAL System Table)
    //     and EFI Memory Map + Linux/ia64 ia64_boot_param (passed in r28 at kernel entry).
    uint8_t efi_sys[256]{};
    constexpr uint64_t kCfgTableAddr = kEfiSystabAddr + 0x80u;
    wr64(efi_sys + 0x00u, 0x5453595320494249ULL); // EFI_SYSTEM_TABLE_SIGNATURE ("IBI SYST")
    wr32(efi_sys + 0x08u, 0x0001000Au);           // EFI 1.10
    wr32(efi_sys + 0x0Cu, 120u);                  // HeaderSize
    wr32(efi_sys + 0x20u, 1u);                    // FirmwareRevision
    wr64(efi_sys + 0x60u, 2ULL);                  // NumberOfTableEntries = 2
    wr64(efi_sys + 0x68u, kCfgTableAddr);         // ConfigurationTable
    // Entry 0: ACPI 2.0 Table GUID {8868e871-e4f1-11d3-bc22-0080c73c8881}
    static constexpr uint8_t kAcpi20Guid[16] = {
        0x71, 0xe8, 0x68, 0x88, 0xf1, 0xe4, 0xd3, 0x11, 0xbc, 0x22, 0x00, 0x80, 0xc7, 0x3c, 0x88, 0x81,
    };
    // Entry 1: SAL System Table GUID {eb9d2d32-2d88-11d3-9a16-0090273fc14d}
    static constexpr uint8_t kSalGuid[16] = {
        0x32, 0x2d, 0x9d, 0xeb, 0x88, 0x2d, 0xd3, 0x11, 0x9a, 0x16, 0x00, 0x90, 0x27, 0x3f, 0xc1, 0x4d,
    };
    memcpy(efi_sys + 0x80u, kAcpi20Guid, 16);
    wr64(efi_sys + 0x90u, kAcpiBaseAddr);
    memcpy(efi_sys + 0x98u, kSalGuid, 16);
    wr64(efi_sys + 0xA8u, kSalTableAddr);
    if (!vm.copy_to(kEfiSystabAddr, efi_sys, sizeof(efi_sys))) return false;

    // EFI_MEMORY_DESCRIPTOR array (48 bytes each)
    constexpr uint32_t kMemDescSize = 48u;
    constexpr uint64_t kEfiMemWb = 0x0000000000000008ULL;
    constexpr uint64_t kEfiMemUc = 0x0000000000000001ULL;
    constexpr uint64_t kEfiMemRt = 0x8000000000000000ULL;
    uint8_t memmap[5u * kMemDescSize]{};
    auto add_desc = [&](uint32_t idx, uint32_t type, uint64_t pa, uint64_t pages, uint64_t attr) {
        uint8_t* d = memmap + idx * kMemDescSize;
        wr32(d + 0, type);
        wr64(d + 8, pa);
        wr64(d + 16, pa);
        wr64(d + 24, pages);
        wr64(d + 32, attr);
    };
    const uint64_t ram_size = vm.ram_size();
    add_desc(0u, 7u,  0x00000000ULL,  kAcpiBaseAddr >> 12,                     kEfiMemWb);             // Conventional < 0xFC000
    add_desc(1u, 6u,  kAcpiBaseAddr,  (0x100000ULL - kAcpiBaseAddr) >> 12,     kEfiMemWb | kEfiMemRt); // RuntimeServicesData (ACPI/EFI/SAL/PAL)
    add_desc(2u, 7u,  0x100000ULL,    ram_size > 0x100000ULL ? ((ram_size - 0x100000ULL) >> 12) : 0ULL, kEfiMemWb);
    add_desc(3u, 11u, pci_mmio_base,  0x10000000ULL >> 12,                     kEfiMemUc);             // PCI MMIO
    add_desc(4u, 12u, pci_io_base,    0x10000ULL >> 12,                        kEfiMemUc);             // PCI I/O Port Space
    if (!vm.copy_to(kEfiMemmapAddr, memmap, sizeof(memmap))) return false;

    // Linux/ia64 struct ia64_boot_param (96 bytes at kBootParamAddr, passed in r28)
    uint8_t bp[96]{};
    wr64(bp + 0x00u, kCmdlineAddr);          // command_line
    wr64(bp + 0x08u, kEfiSystabAddr);        // efi_systab
    wr64(bp + 0x10u, kEfiMemmapAddr);        // efi_memmap
    wr64(bp + 0x18u, sizeof(memmap));        // efi_memmap_size
    wr64(bp + 0x20u, kMemDescSize);          // efi_memdesc_size
    wr32(bp + 0x28u, 1u);                    // efi_memdesc_version
    wr16(bp + 0x2Cu, 80u);                   // console_info.num_cols
    wr16(bp + 0x2Eu, 25u);                   // console_info.num_rows
    wr64(bp + 0x38u, 0ULL);                  // fpswa
    wr64(bp + 0x40u, initrd_start);          // initrd_start
    wr64(bp + 0x48u, initrd_size);           // initrd_size
    if (!vm.copy_to(kBootParamAddr, bp, sizeof(bp))) return false;

    // 2. ia64-vpc firmware handoff struct at 0xFF000 (recognized by krnl hal/ia64/vpc)
    uint64_t handoff[16]{};
    handoff[0]  = kHandoffMagic;
    handoff[1]  = 1ULL; // version
    handoff[2]  = ram_size;
    handoff[3]  = kAcpiBaseAddr; // RSDP
    handoff[4]  = kPalStubAddr;
    handoff[5]  = kSalStubAddr;
    handoff[6]  = kSalTableAddr;
    handoff[7]  = has_cmd ? kCmdlineAddr : 0ULL;
    handoff[8]  = cpus;
    handoff[9]  = initrd_start;
    handoff[10] = initrd_size;
    handoff[11] = kBootParamAddr;
    if (!vm.copy_to(kHandoffAddr, handoff, sizeof(handoff))) return false;

    // 3. Minimal IA-64 SAL System Table ("SST_") advertising PAL_PROC & SAL_PROC
    uint8_t sst[128]{};
    memcpy(sst + 0, "SST_", 4);
    wr32(sst + 4, 48u + 48u); // header + entry point descriptor
    wr16(sst + 8, 0x0320u);   // SAL rev 3.20
    wr16(sst + 16, 1u);       // 1 entry
    sst[48 + 0] = 0u;         // SAL_DESC_ENTRY_POINT
    wr64(sst + 48 + 8, kPalStubAddr);
    wr64(sst + 48 + 16, kSalStubAddr);
    wr64(sst + 48 + 24, 0ULL);
    sst[9] = acpi_checksum(sst, 96u);
    if (!vm.copy_to(kSalTableAddr, sst, 96u)) return false;

    // 4. ACPI 2.0 tables: RSDP -> XSDT -> MADT (Local SAPIC + IOSAPIC) + SPCR (UART) + MCFG (ECAM)
    uint8_t acpi[4096]{};
    const uint64_t xsdt_pa = kAcpiBaseAddr + 0x100u;
    const uint64_t madt_pa = kAcpiBaseAddr + 0x200u;
    const uint64_t spcr_pa = kAcpiBaseAddr + 0x500u;
    const uint64_t mcfg_pa = kAcpiBaseAddr + 0x600u;

    // MADT
    uint8_t* const madt = acpi + 0x200u;
    uint32_t moff = 44u;
    wr32(madt + 36u, static_cast<uint32_t>(lsapic_base));
    wr32(madt + 40u, 0u);
    // Local SAPIC entry (type 7, len 16) for each vCPU
    for (uint32_t c = 0; c < cpus && moff + 16u < 0x300u; ++c) {
        madt[moff + 0] = 7u;
        madt[moff + 1] = 16u;
        madt[moff + 2] = static_cast<uint8_t>(c);
        madt[moff + 3] = static_cast<uint8_t>(c); // SAPIC ID
        madt[moff + 4] = 0u;                      // SAPIC EID
        wr32(madt + moff + 8, 1u);                // enabled
        moff += 16u;
    }
    // IOSAPIC entry (type 6, len 16)
    madt[moff + 0] = 6u;
    madt[moff + 1] = 16u;
    madt[moff + 2] = 0u;
    wr32(madt + moff + 4, 0u); // GSI base 0
    wr64(madt + moff + 8, iosapic_base);
    moff += 16u;
    // Local SAPIC address override (type 5, len 12)
    madt[moff + 0] = 5u;
    madt[moff + 1] = 12u;
    wr64(madt + moff + 4, lsapic_base);
    moff += 12u;
    init_sdt(madt, "APIC", moff, 2u);
    madt[9] = acpi_checksum(madt, moff);

    // SPCR (80 bytes)
    uint8_t* const spcr = acpi + 0x500u;
    init_sdt(spcr, "SPCR", 80u, 2u);
    spcr[36] = 0u; // full 16550
    spcr[40] = 0u; // MMIO space
    spcr[41] = 8u; // bit width
    spcr[42] = 0u;
    spcr[43] = 1u; // byte access
    wr64(spcr + 44, uart_base);
    spcr[52] = 8u; // IOSAPIC interrupt
    wr32(spcr + 54, uart_irq);
    spcr[58] = 7u; // 115200 baud
    spcr[60] = 1u; // 1 stop bit
    spcr[9] = acpi_checksum(spcr, 80u);

    // MCFG (60 bytes)
    uint8_t* const mcfg = acpi + 0x600u;
    init_sdt(mcfg, "MCFG", 60u, 1u);
    wr64(mcfg + 44, ecam_base);
    wr16(mcfg + 52, 0u);
    mcfg[54] = 0u;
    mcfg[55] = 0u;
    mcfg[9] = acpi_checksum(mcfg, 60u);

    // XSDT (36 + 3*8 = 60 bytes)
    uint8_t* const xsdt = acpi + 0x100u;
    init_sdt(xsdt, "XSDT", 60u, 1u);
    wr64(xsdt + 36, madt_pa);
    wr64(xsdt + 44, spcr_pa);
    wr64(xsdt + 52, mcfg_pa);
    xsdt[9] = acpi_checksum(xsdt, 60u);

    // RSDP (36 bytes at kAcpiBaseAddr)
    memcpy(acpi + 0, "RSD PTR ", 8);
    memcpy(acpi + 9, "VRTL64", 6);
    acpi[15] = 2u;
    wr32(acpi + 20, 36u);
    wr64(acpi + 24, xsdt_pa);
    acpi[8] = acpi_checksum(acpi, 20u);
    acpi[32] = acpi_checksum(acpi, 36u);

    return vm.copy_to(kAcpiBaseAddr, acpi, sizeof(acpi));
}

bool Firmware::handle_pal(abi::VmRun& run, uint32_t vcpu_id, uint64_t counter_hz) {
    using namespace hw::ia64_vti;
    const uint64_t idx = run.pal_args[0];
    const uint64_t a1 = run.pal_args[1];
    uint64_t status = 0, r9 = 0, r10 = 0, r11 = 0;
    bool halt = false;

    switch (idx) {
    case kPalCacheFlush:
    case kPalCacheInit:
        status = 0;
        break;
    case kPalCacheSummary:
        r9 = 2ULL;  // 2 cache levels
        r10 = 3ULL; // 3 unique caches
        break;
    case kPalMemAttrib:
        r9 = 0x91ULL; // WB + UC + WC supported
        break;
    case kPalPtceInfo:
        r9 = 0ULL;
        r10 = (1ULL << 32) | 1ULL; // count1=1, count2=1
        r11 = 0ULL;
        break;
    case kPalVmSummary:
        // vm_info_1: phys_add_size=44, key_size=24, max_pkr=15, hash_tag_id=0, max_dtr=7, max_itr=7, max_unique_tcs=1, num_tc_levels=1
        r9 = (44ULL << 48) | (24ULL << 40) | (15ULL << 32) | (7ULL << 24) | (7ULL << 16) | (1ULL << 8) | 1ULL;
        // vm_info_2: rid_size=24, impl_va_msb=60
        r10 = (24ULL << 8) | 60ULL;
        break;
    case kPalVmPageSize:
        // Supported page sizes: 4K..256M (bits 12..28)
        r9 = 0x15555000ULL;
        r10 = 0x15555000ULL;
        break;
    case kPalVmInfo:
        r9 = (1ULL << 0) | (1ULL << 1); // unified/separate TC info
        r10 = 128ULL;
        break;
    case kPalFreqBase:
        r9 = counter_hz ? counter_hz : 1000000000ULL;
        break;
    case kPalFreqRatios:
        // proc_ratio = 1:1, bus_ratio = 1:1, itc_ratio = 1:1
        r9 = (1ULL << 32) | 1ULL;
        r10 = (1ULL << 32) | 1ULL;
        r11 = (1ULL << 32) | 1ULL;
        break;
    case kPalRseInfo:
        r9 = 96ULL; // 96 stacked physical registers
        r10 = 0ULL;
        break;
    case kPalVersion:
        r9 = (0x01ULL << 16) | 0x01ULL;
        r10 = (0x01ULL << 16) | 0x01ULL;
        break;
    case kPalLogicalToPhysical:
        // Montecito SMT topology: 1 package, 1 thread per core, core = vcpu_id
        if (a1 == ~0ULL || a1 == vcpu_id) {
            r9 = (1ULL << 16) | 1ULL;
            r10 = (static_cast<uint64_t>(vcpu_id) << 32) | 0ULL;
            r11 = vcpu_id;
        } else {
            status = static_cast<uint64_t>(-2); // PAL_STATUS_EINVAL
        }
        break;
    case kPalHaltLight:
        status = 0;
        halt = true;
        break;
    case kPalProcGetFeatures:
        r9 = 0; r10 = 0; r11 = 0;
        break;
    case kPalVpInfo:
        // Do not expose nested VT-i inside guest
        status = static_cast<uint64_t>(-1);
        break;
    default:
        status = static_cast<uint64_t>(-1); // PAL_STATUS_UNIMPLEMENTED
        break;
    }

    run.gr[0] = status; // r8
    run.gr[1] = r9;     // r9
    run.gr[2] = r10;    // r10
    run.gr[3] = r11;    // r11
    run.flags |= abi::kVmRunGprs;
    return halt;
}

void Firmware::handle_sal(abi::VmRun& run, PciBus& pci, uint64_t counter_hz) {
    const uint64_t idx = run.in_args[0];
    uint64_t status = 0, r9 = 0, r10 = 0, r11 = 0;

    switch (idx) {
    case 0x01000012ULL: // SAL_FREQ_BASE
        r9 = counter_hz ? counter_hz : 1000000000ULL;
        break;
    case 0x01000000ULL: // SAL_SET_VECTORS
    case 0x01000003ULL: // SAL_MC_RENDEZ
    case 0x01000004ULL: // SAL_MC_SET_PARAMS
    case 0x01000006ULL: // SAL_CACHE_FLUSH
        status = 0;
        break;
    case 0x01000010ULL: { // SAL_PCI_CONFIG_READ(addr, size, type)
        const uint64_t addr = run.in_args[1];
        const uint32_t sz = static_cast<uint32_t>(run.in_args[2]);
        const uint8_t bus = static_cast<uint8_t>((addr >> 16) & 0xFFu);
        const uint8_t dev = static_cast<uint8_t>((addr >> 11) & 0x1Fu);
        const uint8_t fn  = static_cast<uint8_t>((addr >> 8) & 0x7u);
        const uint16_t reg = static_cast<uint16_t>(addr & 0xFFu);
        const uint32_t ecam_off = (static_cast<uint32_t>(dev) << 15) | (static_cast<uint32_t>(fn) << 12) | reg;
        uint32_t out = 0xFFFFFFFFu;
        if (bus == 0) pci.ecam(ecam_off, true, sz ? sz : 4u, out);
        r9 = out;
        break;
    }
    case 0x01000011ULL: { // SAL_PCI_CONFIG_WRITE(addr, size, val)
        const uint64_t addr = run.in_args[1];
        const uint32_t sz = static_cast<uint32_t>(run.in_args[2]);
        uint32_t val = static_cast<uint32_t>(run.in_args[3]);
        const uint8_t bus = static_cast<uint8_t>((addr >> 16) & 0xFFu);
        const uint8_t dev = static_cast<uint8_t>((addr >> 11) & 0x1Fu);
        const uint8_t fn  = static_cast<uint8_t>((addr >> 8) & 0x7u);
        const uint16_t reg = static_cast<uint16_t>(addr & 0xFFu);
        const uint32_t ecam_off = (static_cast<uint32_t>(dev) << 15) | (static_cast<uint32_t>(fn) << 12) | reg;
        if (bus == 0) pci.ecam(ecam_off, false, sz ? sz : 4u, val);
        break;
    }
    default:
        status = static_cast<uint64_t>(-1);
        break;
    }

    run.gr[0] = status;
    run.gr[1] = r9;
    run.gr[2] = r10;
    run.gr[3] = r11;
    run.flags |= abi::kVmRunGprs;
}

} // namespace vrtl::ia64
