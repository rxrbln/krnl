// What the RISC-V HAL knows about the board, from its board.cc and the device tree
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "abi/vdso.h"
#include "../../common/acpi.h"
#include "../../common/fdt_cpus.h"
#include "../../common/fdt_platform.h"
#include "abi/ring.h"
#include "hal/fdt.h"
#include "hal/hal.h"

namespace hal { class MemMap; }

namespace riscv {

uintptr_t phys_ptr(uint64_t pa);

struct Uart { // 16550 compatible
    uintptr_t base;
    uint32_t irq;
    uint32_t shift; // registers are 1 << shift bytes apart
    uint32_t width; // bytes of an access

    uint32_t console_kind() const {
        if (shift == 0 && width == 1) return abi::kConsole16550Mmio;
        return shift == 2 && width == 4 ? abi::kConsoleDwApbMmio : 0u;
    }
};

// The device tree replaces what it describes.
// Require the ratified V extension. A legacy ISA string alone can also
// describe pre-1.0 vector implementations with incompatible encodings.
inline bool has_ext(const uint8_t* list, uint32_t len, const char* name) {
    if (!list || !len || list[len - 1]) return false;
    for (uint32_t i = 0; i < len;) {
        const uint32_t start = i;
        while (i < len && list[i]) ++i;
        const char* p = name;
        uint32_t j = start;
        while (j < i && *p && list[j] == static_cast<uint8_t>(*p)) ++j, ++p;
        if (j == i && *p == '\0') return true;
        ++i;
    }
    return false;
}

// A single-letter extension in a legacy ISA string, as "rv64imafdch_zicsr"
inline bool isa_has_letter(const uint8_t* isa, char letter) {
    if (!isa) return false;
    for (const uint8_t* p = isa + 4; *p && *p != '_'; ++p)
        if (*p == static_cast<uint8_t>(letter)) return true;
    return false;
}

inline bool has_vector(const uint8_t* list, uint32_t len) { return has_ext(list, len, "v"); }

struct Platform {
    uint64_t ram_base;
    uint64_t ram_end;
    uint64_t timer_hz;
    Uart uart;
    uintptr_t plic_base;
    uint32_t plic_irqs;
    uint32_t plic_context; // of supervisor mode on the boot hart
    uintptr_t aplic_base = 0;
    uint32_t aplic_irqs = 0;
    bool aplic_msi = false;
    uint32_t boot_hart_idx = 0;
    uintptr_t ecam_base;
    uint32_t ecam_buses; // 0 without PCI
    uintptr_t pci_io = 0; // where port 0 of PCI I/O space is in memory, 0: nowhere
    uint32_t cpu_features = 0;
    bool vector = false;
    bool vector_07 = false; // RVV 0.7.1 draft (XTheadVector, e.g. T-Head C906)
    bool thead_mae = false; // T-Head XTheadMae PTE memory attributes (bits 63:59)
    bool hypervisor = false; // the H extension on all harts
};

struct BootFb {
    hal::PhysAddr phys = 0;
    hal::PhysAddr uncached_phys = 0; // optional uncached alias for CPU mappings
    uint32_t width = 0, height = 0, pitch = 0, bpp = 0;
    bool reconfigured = false;
    const char* note = nullptr;
};

struct Board {
    const char* name;
    uint64_t firmware_size; // at the start of RAM, not mapped
    Platform defaults;
    void (*node)(const hal::fdt::Node& n, Platform& hw); // looks for devices only this board has; may be null
    void (*devices)(hal::BootInfo& boot);    // enters them; may be null
    uint64_t (*rtc_secs)();                  // Unix time; null without a clock
    void (*rtc_set_secs)(uint64_t secs) = nullptr;
    bool (*framebuffer)(hal::MemMap& mem, BootFb& fb) = nullptr; // reconfigure/describe the firmware framebuffer
    void (*cache_clean)(hal::PhysAddr pa, size_t len) = nullptr; // write back CPU cache for scanout/device reads
    bool (*pci_addr_valid)(uint8_t bus, uint8_t slot) = nullptr; // false where an ECAM access would hang
    void (*reboot)() = nullptr;              // board reset; null: SBI SRST or power-off
    bool hide_pci_rc_bars = false;           // the ECAM host bridge exposes non-resource BAR0/1
    bool mae_pt_bits = false;                // XuanTie C906 MAE PTE memory-type bits
    bool sv39_only = false;                  // CPU has no Sv48
    uint64_t uncached_dram_offset = 0;       // optional uncached DRAM alias (pa + offset)
};
extern const Board kBoard; // board.cc

// Index of the pair (interrupt controller of the hart, supervisor external interrupt) in interrupts-extended.
inline uint32_t plic_context(const uint8_t* pairs, uint32_t len, uint32_t hart_intc, uint32_t fallback) {
    constexpr uint32_t kSupervisorExternal = 9;
    for (uint32_t i = 0; hart_intc != 0 && (i + 1u) * 8u <= len; ++i)
        if (abi::rd_be32(pairs + i * 8u) == hart_intc && abi::rd_be32(pairs + i * 8u + 4u) == kSupervisorExternal) return i;
    return fallback;
}

// Advertise only named extensions. Full V and kernel support are checked separately.
inline uint32_t isa_features(const uint8_t* data, uint32_t len) {
    if (!data || !len || data[len - 1] != 0) return 0;
    uint32_t mask = 0;
    for (uint32_t pos = 0; pos < len;) {
        const uint32_t start = pos;
        while (pos < len && data[pos] && data[pos] != '_') ++pos;
        auto ext = [&](const char* name) {
            for (uint32_t i = start; i < pos; ++i) {
                if (!*name || data[i] != *name++) return false;
            }
            return *name == 0;
        };
        if (ext("zk") || ext("zkn"))
            mask |= abi::kCpuAes | abi::kCpuAesDecrypt | abi::kCpuClmul | abi::kCpuSha256 | abi::kCpuSha512;
        if (ext("zkne")) mask |= abi::kCpuAes;
        if (ext("zknd")) mask |= abi::kCpuAesDecrypt;
        if (ext("b")) mask |= abi::kCpuZba | abi::kCpuZbb | abi::kCpuZbs;
        if (ext("zba")) mask |= abi::kCpuZba;
        if (ext("zbb")) mask |= abi::kCpuZbb;
        if (ext("zbs")) mask |= abi::kCpuZbs;
        if (ext("zicond")) mask |= abi::kCpuZicond;
        if (ext("zbc") || ext("zbkc")) mask |= abi::kCpuClmul;
        if (ext("zknh")) mask |= abi::kCpuSha256 | abi::kCpuSha512;
        if (ext("zvbb")) mask |= abi::kCpuZvbb;
        if (ext("zvbc")) mask |= abi::kCpuZvbc;
        if (ext("zvkg")) mask |= abi::kCpuZvkg;
        if (ext("zvkned")) mask |= abi::kCpuZvkned;
        if (ext("zvknha")) mask |= abi::kCpuZvknha;
        if (ext("zvknhb")) mask |= abi::kCpuZvknhb;
        ++pos;
    }
    return mask;
}

inline uint32_t user_features(uint32_t common, size_t vlenb) {
    return vlenb ? common | abi::kCpuRvv : common & ~(abi::kCpuRvv | abi::kCpuVectorCrypto);
}

// Reads the device tree and passes each range of RAM to on_memory(base, size).
template <class OnMemory>
void read_platform(const hal::fdt::FdtView& fdt, uint64_t boot_hart, Platform& hw, void (*board_node)(const hal::fdt::Node&, Platform&),
                   OnMemory&& on_memory) {
    using hal::fdt::detail::str_eq;
    using hal::fdt::detail::str_starts_with;
    bool all_vector = true, all_vector_07 = true, all_hypervisor = true;
    uint64_t cpu = ~0ULL, ram_base = ~0ULL, ram_end = 0;
    const uint8_t* plic_pairs = nullptr;
    uint32_t plic_len = 0, hart_intc = 0;
    uint32_t common = ~0u;
    bool found_boot = false;
    bool uart_seen = false;
    fdt.walk([&](const hal::fdt::Node& n) {
        uint64_t addr = 0, size = 0;
        if (n.depth == 2 && n.path_starts_with("/cpus/cpu@")) cpu = n.get_reg(0, addr, size) ? addr : ~0ULL;
        if (n.depth == 3 && cpu == boot_hart && n.path_starts_with("/cpus/cpu@") && n.prop("interrupt-controller"))
            hart_intc = n.phandle;
        if (!n.is_okay()) return;
        if (hal::fdt::is_cpu_node(n)) {
            uint32_t len = 0;
            auto* isa = n.prop("riscv,isa-extensions", &len);
            all_vector &= has_vector(isa, len);
            all_vector_07 &= has_ext(isa, len, "xtheadvector") || n.has_compatible("thead,c906");
            if (has_ext(isa, len, "xtheadmae") || n.has_compatible("thead,c906")) hw.thead_mae = true;
            all_hypervisor &= has_ext(isa, len, "h") || isa_has_letter(n.prop("riscv,isa"), 'h');
            if (!isa) isa = n.prop("riscv,isa", &len);
            common &= isa_features(isa, len);
            if (n.get_reg(0, addr, size) && addr == boot_hart) found_boot = true;
        }
        if (n.depth == 1 && str_eq(n.name, "cpus")) {
            hw.timer_hz = n.prop_u32("timebase-frequency", static_cast<uint32_t>(hw.timer_hz));
        } else if ((n.device_type && str_eq(n.device_type, "memory")) || (n.depth == 1 && str_starts_with(n.name, "memory"))) {
            for (size_t i = 0; i < n.reg_count(); ++i) {
                if (!n.get_reg(i, addr, size) || size == 0) continue;
                if (addr < ram_base) ram_base = addr;
                if (addr + size > ram_end) ram_end = addr + size;
                on_memory(addr, size);
            }
        } else if (!uart_seen && (n.has_compatible("ns16550a") || n.has_compatible("ns16550") ||
                                  n.has_compatible("snps,dw-apb-uart") ||
                                  n.has_compatible("spacemit,k1-uart") ||
                                  n.has_compatible("intel,xscale-uart"))) {
            if (!n.get_reg_phys(0, addr, size) || addr == 0) return;
            hw.uart = Uart{.base = static_cast<uintptr_t>(addr), .irq = hw.uart.irq,
                           .shift = n.prop_u32("reg-shift", 0), .width = n.prop_u32("reg-io-width", 1)};
            uint32_t irq = 0;
            if (n.first_irq(irq) && irq != 0) hw.uart.irq = irq;
            uart_seen = true;
        } else if (n.has_compatible("riscv,aplic")) {
            if (n.get_reg_phys(0, addr, size) && addr != 0) {
                hw.aplic_base = static_cast<uintptr_t>(addr);
                const uint32_t nsrc = n.prop_u32("riscv,num-sources", 512u);
                hw.aplic_irqs = nsrc < 1023u ? nsrc : 1023u;
                hw.aplic_msi = n.prop("msi-parent") != nullptr;
            }
        } else if (n.has_compatible("riscv,plic0") || n.has_compatible("sifive,plic-1.0.0") ||
                   n.has_compatible("allwinner,sun20i-d1-plic") || n.has_compatible("thead,c900-plic") ||
                   n.has_compatible("sophgo,sg2000-plic")) {
            if (n.get_reg_phys(0, addr, size) && addr != 0) hw.plic_base = static_cast<uintptr_t>(addr);
            if (n.irq_count != 0) hw.plic_irqs = n.irq_count < 1023u ? n.irq_count : 1023u;
            plic_pairs = n.prop("interrupts-extended", &plic_len);
        } else if (board_node) {
            board_node(n, hw);
        }
    });
    hal::fdt::DiscoveredEcam ecam{};
    if (hal::fdt::discover_ecam(fdt, ecam)) {
        hw.ecam_base = static_cast<uintptr_t>(ecam.base);
        hw.ecam_buses = ecam.buses;
        if (ecam.io_size) hw.pci_io = static_cast<uintptr_t>(ecam.io_cpu - ecam.io_bus);
    }
    hw.cpu_features = found_boot ? common : 0;
    hw.vector = found_boot && all_vector;
    hw.hypervisor = found_boot && all_hypervisor;
    if (found_boot) hw.vector_07 = !hw.vector && all_vector_07;
    if (ram_end != 0) hw.ram_base = ram_base, hw.ram_end = ram_end;
    // Prefer /chosen/stdout-path UART when explicitly specified by the DTB.
    hal::fdt::DiscoveredUart stdout_uart{};
    if (hal::fdt::discover_stdout_uart(fdt, stdout_uart) && stdout_uart.base != 0) {
        hw.uart = Uart{.base = static_cast<uintptr_t>(stdout_uart.base),
                       .irq = stdout_uart.irq ? stdout_uart.irq : hw.uart.irq,
                       .shift = stdout_uart.reg_shift,
                       .width = stdout_uart.reg_io_width};
    }
    // Without a description: a machine and a supervisor context for every hart.
    hw.plic_context = plic_context(plic_pairs, plic_len, hart_intc, static_cast<uint32_t>(2u * boot_hart + 1u));
}

// Populates RISC-V platform hardware (PLIC, RHCT timer, SPCR UART, MCFG ECAM) from ACPI 6.6 tables.
inline bool read_platform_acpi(uint64_t rsdp_pa, uintptr_t direct_base, uint64_t boot_hart,
                               Platform& hw, hal::AcpiInfo& out) {
    if (!rsdp_pa || !hal::acpi_parse_tables(rsdp_pa, 0x10000000000ULL, out, direct_base)) return false;
    if (out.plic_base != 0) {
        hw.plic_base = static_cast<uintptr_t>(out.plic_base);
        if (out.plic_sources != 0) hw.plic_irqs = out.plic_sources < 1023u ? out.plic_sources : 1023u;
        hw.plic_context = static_cast<uint32_t>(2u * boot_hart + 1u);
    }
    if (out.rhct_timebase_hz != 0) {
        hw.timer_hz = out.rhct_timebase_hz;
    }
    if (out.spcr_valid && out.spcr_space == 0u && out.spcr_base != 0) {
        const uint32_t width = (out.spcr_access_size >= 3u) ? 4u : 1u;
        const uint32_t shift = (out.spcr_access_size >= 3u) ? 2u : 0u;
        hw.uart = Uart{.base = static_cast<uintptr_t>(out.spcr_base),
                       .irq = out.spcr_irq ? out.spcr_irq : hw.uart.irq,
                       .shift = shift,
                       .width = width};
    }
    if (out.ecam_base != 0) {
        hw.ecam_base = static_cast<uintptr_t>(out.ecam_base);
        hw.ecam_buses = (out.ecam_end_bus + 1u) < 256u ? (out.ecam_end_bus + 1u) : 256u;
    }
    return true;
}

} // namespace riscv
