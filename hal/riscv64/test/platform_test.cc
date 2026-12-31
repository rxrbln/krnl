// Host test: what the RISC-V HAL reads from the device trees of its boards
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <utility>
#include <vector>

#include "../common/platform.h"
#include "../mangopi-mq-pro/platform.h"

uintptr_t riscv::phys_ptr(uint64_t pa) { return static_cast<uintptr_t>(pa); }

using Ranges = std::vector<std::pair<uint64_t, uint64_t>>;

int g_checks = 0, g_failed = 0;

void expect(const char* what, uint64_t got, uint64_t want) {
    ++g_checks;
    if (got == want) return;
    ++g_failed;
    std::printf("FAIL %s: 0x%llx, expected 0x%llx\n", what, static_cast<unsigned long long>(got), static_cast<unsigned long long>(want));
}

// visionfive2.dtb, virt.dtb (4 harts, 3 GiB), virt.dtb with 40 reserved ranges,
// d1.dtb and the Milk-V Duo S SG2000 DTB
int main(int argc, char** argv) {
    if (argc != 6) return 2;
    const uint8_t extensions[] = {'i', 0, 'v', 0, 'z', 'v', 'b', 'b', 0};
    expect("V among extensions", riscv::has_vector(extensions, sizeof(extensions)), 1);
    expect("Zvbb alone", riscv::has_vector(extensions + 4, 5), 0);
    expect("truncated extensions", riscv::has_vector(extensions, 3), 0);
    expect("no extension list", riscv::has_vector(nullptr, 0), 0);
    constexpr uint8_t list[] = "i\0m\0zkne\0zbkc\0zknh";
    constexpr uint8_t legacy[] = "rv64imafdc_zknd_zbc";
    constexpr uint8_t vector[] = "rv64gcv_zvkned_zvknha_zkneextra";
    expect("scalar ISA list", riscv::isa_features(list, sizeof(list)),
           abi::kCpuAes | abi::kCpuClmul | abi::kCpuSha256 | abi::kCpuSha512);
    expect("legacy ISA", riscv::isa_features(legacy, sizeof(legacy)), abi::kCpuAesDecrypt | abi::kCpuClmul);
    expect("vector-only ISA", riscv::isa_features(vector, sizeof(vector)), abi::kCpuZvkned | abi::kCpuZvknha);
    constexpr uint8_t full[] = "v\0zvbb\0zvbc\0zvkg\0zvkned\0zvknha\0zvknhb";
    const auto all = riscv::isa_features(full, sizeof(full));
    expect("vector extensions", all, abi::kCpuVectorCrypto);
    constexpr uint8_t bits[] = "zba\0zbb\0zbs\0zicond";
    expect("bit manipulation", riscv::isa_features(bits, sizeof(bits)), abi::kCpuZba | abi::kCpuZbb | abi::kCpuZbs | abi::kCpuZicond);
    constexpr uint8_t b[] = "rv64imafdc_b";
    expect("B", riscv::isa_features(b, sizeof(b)), abi::kCpuZba | abi::kCpuZbb | abi::kCpuZbs);
    expect("no context switching", riscv::user_features(all | abi::kCpuAes, 0), abi::kCpuAes);
    expect("V only", riscv::user_features(0, 16), abi::kCpuRvv);
    expect("common vector extensions", riscv::user_features(all & abi::kCpuZvkg, 32), abi::kCpuRvv | abi::kCpuZvkg);
    expect("truncated ISA", riscv::isa_features(list, sizeof(list) - 1), 0);
    std::vector<char> blobs[5];
    hal::fdt::FdtView trees[5];
    for (int i = 0; i < 5; ++i) {
        std::ifstream f(argv[i + 1], std::ios::binary);
        blobs[i].assign(std::istreambuf_iterator<char>(f), {});
        if (!hal::fdt::FdtView::parse(reinterpret_cast<uintptr_t>(blobs[i].data()), trees[i])) {
            std::printf("FAIL %s is no device tree\n", argv[i + 1]);
            return 1;
        }
    }
    for (uint64_t hart = 1; hart <= 4; ++hart) {
        riscv::Platform hw{};
        Ranges ram;
        riscv::read_platform(trees[0], hart, hw, nullptr, [&](uint64_t b, uint64_t s) { ram.emplace_back(b, s); });
        expect("vf2 context", hw.plic_context, 2 * hart); // hart 0 has no supervisor mode
        expect("vf2 timer", hw.timer_hz, 4000000);
        expect("vf2 uart", hw.uart.base, 0x10000000);
        expect("vf2 uart irq", hw.uart.irq, 32);
        expect("vf2 console", hw.uart.console_kind(), abi::kConsoleDwApbMmio);
        expect("vf2 plic", hw.plic_base, 0x0c000000);
        expect("vf2 plic irqs", hw.plic_irqs, 136);
        expect("vf2 pci", hw.ecam_buses, 0);
        expect("vf2 ram", hw.ram_base, 0x40000000);
        expect("vf2 ram end", hw.ram_end, 0x240000000);
        expect("vf2 ranges", ram.size(), 1);
    }
    for (uint64_t hart = 0; hart < 4; ++hart) {
        riscv::Platform hw{};
        uint32_t nodes = 0;
        static uint32_t* count;
        count = &nodes;
        riscv::read_platform(trees[1], hart, hw,
                             [](const hal::fdt::Node& n, riscv::Platform&) { *count += n.has_compatible("virtio,mmio"); },
                             [](uint64_t, uint64_t) {});
        expect("virt context", hw.plic_context, 2 * hart + 1);
        expect("virt timer", hw.timer_hz, 10000000);
        expect("virt uart irq", hw.uart.irq, 10);
        expect("virt console", hw.uart.console_kind(), abi::kConsole16550Mmio);
        expect("virt pci", hw.ecam_buses, 256);
        expect("virt ram", hw.ram_base, 0x80000000);
        expect("virt ram end", hw.ram_end, 0x140000000);
        expect("virt virtio", nodes, 8);
    }
    expect("context without a description", riscv::plic_context(nullptr, 0, 5, 7), 7);
    Ranges reserved;
    trees[2].for_each_reserved([&](uint64_t b, uint64_t s) { reserved.emplace_back(b, s); });
    expect("reserved ranges", reserved.size(), 41); // one in the reservation block
    for (size_t i = 0; i < reserved.size(); ++i) {
        expect("reserved base", reserved[i].first, i == 0 ? 0x90000000 : 0xa0000000 + (i - 1) * 0x200000);
        expect("reserved size", reserved[i].second, 0x10000);
    }
    {
        riscv::Platform hw{};
        static d1::Platform* d1_ptr;
        d1::Platform d1_plat{};
        d1_ptr = &d1_plat;
        riscv::read_platform(trees[3], 0, hw, [](const hal::fdt::Node& n, riscv::Platform&) { d1_ptr->on_node(n); },
                             [](uint64_t, uint64_t) {});
        expect("d1 thead_mae", hw.thead_mae, 1);
        expect("d1 no ratified V", hw.vector, 0);
        expect("d1 rvv 0.7.1", hw.vector_07, 1);
        expect("d1 timer", hw.timer_hz, 24000000);
        expect("d1 uart", hw.uart.base, 0x02500000);
        expect("d1 uart irq", hw.uart.irq, 18);
        expect("d1 console", hw.uart.console_kind(), abi::kConsoleDwApbMmio);
        expect("d1 plic", hw.plic_base, 0x10000000);
        expect("d1 plic irqs", hw.plic_irqs, 176);
        expect("d1 plic context", hw.plic_context, 1);
        expect("d1 ram", hw.ram_base, 0x40000000);
        expect("d1 ram end", hw.ram_end, 0x80000000);
        // Expect MMC0 (not MMC1), USB0/1 EHCI+OHCI, and EMAC = 6 platform devices.
        expect("d1 device count", d1_plat.count, 6);
        expect("d1 mmc0 kind", d1_plat.devices[0].kind, abi::kPlatformSunxiMmc);
        expect("d1 mmc0 phys", d1_plat.devices[0].phys, 0x04020000);
        expect("d1 mmc0 irq", d1_plat.devices[0].irq, 56);
        expect("d1 usb0 ehci", d1_plat.devices[1].kind, abi::kPlatformEhci);
        expect("d1 usb0 ohci", d1_plat.devices[2].kind, abi::kPlatformOhci);
        expect("d1 usb1 ehci", d1_plat.devices[3].kind, abi::kPlatformEhci);
        expect("d1 usb1 ohci", d1_plat.devices[4].kind, abi::kPlatformOhci);
        expect("d1 emac kind", d1_plat.devices[5].kind, abi::kPlatformSun8iEmac);
        expect("d1 emac mac0", d1_plat.devices[5].mac[0], 0x02);
        expect("d1 emac mac5", d1_plat.devices[5].mac[5], 0x55);
    }
    // Milk-V Duo S (SG2000) device tree
    {
        riscv::Platform hw{};
        Ranges ram;
        riscv::read_platform(trees[4], 0, hw, nullptr, [&](uint64_t b, uint64_t s) { ram.emplace_back(b, s); });
        expect("duos context", hw.plic_context, 1);
        expect("duos timer", hw.timer_hz, 25000000);
        expect("duos uart", hw.uart.base, 0x04140000);
        expect("duos uart irq", hw.uart.irq, 44);
        expect("duos console", hw.uart.console_kind(), abi::kConsoleDwApbMmio);
        expect("duos plic", hw.plic_base, 0x70000000);
        expect("duos plic irqs", hw.plic_irqs, 101);
        expect("duos pci", hw.ecam_buses, 0);
        expect("duos ram", hw.ram_base, 0x80000000);
        expect("duos ram end", hw.ram_end, 0xa0000000);
        expect("duos ranges", ram.size(), 1);
    }
    // ARM64 & RISC-V 64 ACPI + UEFI System Table tests (using non-zero direct_base).
    {
        auto wr16 = [](uint8_t* p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; };
        auto wr32 = [](uint8_t* p, uint32_t v) {
            p[0] = v & 0xFF; p[1] = (v >> 8) & 0xFF; p[2] = (v >> 16) & 0xFF; p[3] = v >> 24;
        };
        auto wr64 = [&](uint8_t* p, uint64_t v) { wr32(p, uint32_t(v)); wr32(p + 4, uint32_t(v >> 32)); };
        auto finish_tbl = [&](uint8_t* p, const char sig[4], uint32_t len) {
            std::memcpy(p, sig, 4);
            wr32(p + 4, len);
            p[8] = 2; // rev
            p[9] = 0;
            uint8_t sum = 0;
            for (uint32_t i = 0; i < len; ++i) sum = uint8_t(sum + p[i]);
            p[9] = uint8_t(-sum);
        };
        auto finish_rsdp = [&](uint8_t* p, uint64_t xsdt_pa) {
            std::memcpy(p, "RSD PTR ", 8);
            p[15] = 2; // ACPI 2.0+
            wr32(p + 20, 36);
            wr64(p + 24, xsdt_pa);
            p[8] = 0;
            uint8_t s1 = 0;
            for (int i = 0; i < 20; ++i) s1 = uint8_t(s1 + p[i]);
            p[8] = uint8_t(-s1);
            p[32] = 0;
            uint8_t s2 = 0;
            for (int i = 0; i < 36; ++i) s2 = uint8_t(s2 + p[i]);
            p[32] = uint8_t(-s2);
        };

        // Allocate a fake physical memory arena and test with direct_base = arena - 0x1000.
        std::vector<uint8_t> arena(16384, 0);
        const uintptr_t direct_base = reinterpret_cast<uintptr_t>(arena.data()) - 0x1000u;
        auto at = [&](uint64_t pa) -> uint8_t* { return reinterpret_cast<uint8_t*>(direct_base + pa); };

        // 1. UEFI EFI_SYSTEM_TABLE -> EFI_ACPI_20_TABLE_GUID -> RSDP at PA 0x1000.
        constexpr uint64_t kEfiStPa = 0x1800, kEfiCfgPa = 0x1900, kArmRsdpPa = 0x1000;
        wr64(at(kEfiStPa), 0x5453595320494249ULL);
        wr64(at(kEfiStPa + 104), 1);
        wr64(at(kEfiStPa + 112), kEfiCfgPa);
        wr64(at(kEfiCfgPa), 0x11d3e4f18868e871ULL);
        wr64(at(kEfiCfgPa + 8), 0x81883cc7800022bcULL);
        wr64(at(kEfiCfgPa + 16), kArmRsdpPa);
        expect("efi acpi20 rsdp", hal::acpi_find_rsdp_efi(kEfiStPa, direct_base), kArmRsdpPa);

        // 2. ARM64 ACPI tables: XSDT(0x1100) -> MADT(0x1200), FADT(0x1400), SPCR(0x1500), GTDT(0x1600), MCFG(0x1700)
        constexpr uint64_t kXsdt = 0x1100, kMadt = 0x1200, kFadt = 0x1400, kSpcr = 0x1500, kGtdt = 0x1600, kMcfg = 0x1700;
        uint8_t* madt = at(kMadt);
        uint32_t off = 44;
        // GICD (type 0x0C, len 24): base 0x08000000, version 3
        madt[off] = 0x0C; madt[off + 1] = 24; wr64(madt + off + 8, 0x08000000ULL); madt[off + 20] = 3; off += 24;
        // GICC #0 (type 0x0B, len 80): enabled, MPIDR=0, GICC=0x08010000
        madt[off] = 0x0B; madt[off + 1] = 80; wr32(madt + off + 12, 1); wr64(madt + off + 32, 0x08010000ULL); wr64(madt + off + 68, 0); off += 80;
        // GICC #1 (type 0x0B, len 80): enabled, MPIDR=1
        madt[off] = 0x0B; madt[off + 1] = 80; wr32(madt + off + 12, 1); wr64(madt + off + 68, 1); off += 80;
        // GICR (type 0x0E, len 16): base 0x080A0000, size 0xF60000
        madt[off] = 0x0E; madt[off + 1] = 16; wr64(madt + off + 4, 0x080A0000ULL); wr32(madt + off + 12, 0xF60000u); off += 16;
        finish_tbl(madt, "APIC", off);

        uint8_t* fadt = at(kFadt);
        wr16(fadt + 129, 0x0003u); // PSCI_COMPLIANT | PSCI_USE_HVC
        finish_tbl(fadt, "FACP", 148);

        uint8_t* spcr = at(kSpcr);
        spcr[36] = 0x03; // PL011
        spcr[40] = 0x00; // MMIO
        spcr[43] = 0x03; // 32-bit
        wr64(spcr + 44, 0x09000000ULL);
        wr32(spcr + 54, 33u);
        finish_tbl(spcr, "SPCR", 80);

        uint8_t* gtdt = at(kGtdt);
        wr32(gtdt + 56, 30u);
        wr32(gtdt + 64, 27u);
        finish_tbl(gtdt, "GTDT", 96);

        uint8_t* mcfg = at(kMcfg);
        wr64(mcfg + 44, 0x4010000000ULL);
        mcfg[54] = 0; mcfg[55] = 255;
        finish_tbl(mcfg, "MCFG", 60);

        uint8_t* xsdt = at(kXsdt);
        wr64(xsdt + 36, kMadt); wr64(xsdt + 44, kFadt); wr64(xsdt + 52, kSpcr);
        wr64(xsdt + 60, kGtdt); wr64(xsdt + 68, kMcfg);
        finish_tbl(xsdt, "XSDT", 36 + 5 * 8);
        finish_rsdp(at(kArmRsdpPa), kXsdt);

        hal::AcpiInfo arm_acpi{};
        expect("arm64 acpi parse", hal::acpi_parse_tables(kArmRsdpPa, 0x10000ULL, arm_acpi, direct_base), 1);
        expect("arm64 gic version", arm_acpi.gic_version, 3);
        expect("arm64 gicd base", arm_acpi.gicd_base, 0x08000000ULL);
        expect("arm64 gicc base", arm_acpi.gicc_base, 0x08010000ULL);
        expect("arm64 gicr count", arm_acpi.gicr_count, 1);
        expect("arm64 gicr base", arm_acpi.gicr_base[0], 0x080A0000ULL);
        expect("arm64 cpu count", arm_acpi.arch_cpu_count, 2);
        expect("arm64 cpu1 mpidr", arm_acpi.arch_cpu_ids[1], 1);
        expect("arm64 psci flags", arm_acpi.arm_boot_arch, 3);
        expect("arm64 spcr base", arm_acpi.spcr_base, 0x09000000ULL);
        expect("arm64 spcr irq", arm_acpi.spcr_irq, 33);
        expect("arm64 spcr iface", arm_acpi.spcr_iface, 3);
        expect("arm64 gtdt el1 irq", arm_acpi.gtdt_el1_irq, 30);
        expect("arm64 gtdt virt irq", arm_acpi.gtdt_virt_irq, 27);
        expect("arm64 ecam base", arm_acpi.ecam_base, 0x4010000000ULL);

        // 3. RISC-V 64 ACPI 6.6 tables: RSDP(0x2000) -> XSDT(0x2100) -> MADT(0x2200), RHCT(0x2400), SPCR(0x2500), MCFG(0x2600)
        constexpr uint64_t kRvRsdp = 0x2000, kRvXsdt = 0x2100, kRvMadt = 0x2200, kRvRhct = 0x2400, kRvSpcr = 0x2500, kRvMcfg = 0x2600;
        uint8_t* rmadt = at(kRvMadt);
        uint32_t roff = 44;
        // RINTC #0 (type 0x18, len 36): enabled, hart 0
        rmadt[roff] = 0x18; rmadt[roff + 1] = 36; wr32(rmadt + roff + 4, 1); wr64(rmadt + roff + 8, 0); roff += 36;
        // RINTC #1 (type 0x18, len 36): enabled, hart 1
        rmadt[roff] = 0x18; rmadt[roff + 1] = 36; wr32(rmadt + roff + 4, 1); wr64(rmadt + roff + 8, 1); roff += 36;
        // PLIC (type 0x1B, len 36): 96 sources, base 0x0C000000, size 0x400000
        rmadt[roff] = 0x1B; rmadt[roff + 1] = 36; wr16(rmadt + roff + 12, 96); wr64(rmadt + roff + 16, 0x0C000000ULL); wr32(rmadt + roff + 24, 0x400000u); roff += 36;
        finish_tbl(rmadt, "APIC", roff);

        uint8_t* rhct = at(kRvRhct);
        wr64(rhct + 40, 10000000ULL);
        finish_tbl(rhct, "RHCT", 56);

        uint8_t* rspcr = at(kRvSpcr);
        rspcr[36] = 0x00; // 16550
        rspcr[40] = 0x00; // MMIO
        rspcr[43] = 0x01; // 8-bit
        wr64(rspcr + 44, 0x10000000ULL);
        wr32(rspcr + 54, 10u);
        finish_tbl(rspcr, "SPCR", 80);

        uint8_t* rmcfg = at(kRvMcfg);
        wr64(rmcfg + 44, 0x30000000ULL);
        rmcfg[54] = 0; rmcfg[55] = 255;
        finish_tbl(rmcfg, "MCFG", 60);

        uint8_t* rxsdt = at(kRvXsdt);
        wr64(rxsdt + 36, kRvMadt); wr64(rxsdt + 44, kRvRhct); wr64(rxsdt + 52, kRvSpcr); wr64(rxsdt + 60, kRvMcfg);
        finish_tbl(rxsdt, "XSDT", 36 + 4 * 8);
        finish_rsdp(at(kRvRsdp), kRvXsdt);

        riscv::Platform rv_hw{};
        hal::AcpiInfo rv_acpi{};
        expect("riscv64 acpi parse", riscv::read_platform_acpi(kRvRsdp, direct_base, 0, rv_hw, rv_acpi), 1);
        expect("riscv64 acpi harts", rv_acpi.arch_cpu_count, 2);
        expect("riscv64 acpi hart1", rv_acpi.arch_cpu_ids[1], 1);
        expect("riscv64 acpi plic", rv_hw.plic_base, 0x0C000000ULL);
        expect("riscv64 acpi plic irqs", rv_hw.plic_irqs, 96);
        expect("riscv64 acpi timer", rv_hw.timer_hz, 10000000ULL);
        expect("riscv64 acpi uart", rv_hw.uart.base, 0x10000000ULL);
        expect("riscv64 acpi uart irq", rv_hw.uart.irq, 10);
        expect("riscv64 acpi ecam", rv_hw.ecam_base, 0x30000000ULL);
        expect("riscv64 acpi buses", rv_hw.ecam_buses, 256);

    }
    std::printf("[platform] %d checks, %d failed\n", g_checks, g_failed);
    return g_failed != 0;
}
