// What the RISC-V HAL knows about the board, from its board.cc and the device tree
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "abi/vdso.h"
#include "../../common/fdt_cpus.h"
#include "abi/ring.h"
#include "hal/fdt.h"
#include "hal/hal.h"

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
inline bool has_vector(const uint8_t* list, uint32_t len) {
    if (!list || !len || list[len - 1]) return false;
    for (uint32_t i = 0; i + 1 < len; ++i)
        if ((!i || !list[i - 1]) && list[i] == 'v' && !list[i + 1]) return true;
    return false;
}

struct Platform {
    uint64_t ram_base;
    uint64_t ram_end;
    uint64_t timer_hz;
    Uart uart;
    uintptr_t plic_base;
    uint32_t plic_irqs;
    uint32_t plic_context; // of supervisor mode on the boot hart
    uintptr_t ecam_base;
    uint32_t ecam_buses; // 0 without PCI
    uint32_t cpu_features = 0;
    bool vector = false;
};

struct Board {
    const char* name;
    uint64_t firmware_size; // at the start of RAM, not mapped
    Platform defaults;
    void (*node)(const hal::fdt::Node& n);   // looks for devices only this board has; may be null
    void (*devices)(hal::BootInfo& boot);    // enters them; may be null
    uint64_t (*rtc_secs)();                  // Unix time; null without a clock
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
inline uint32_t crypto_features(const uint8_t* data, uint32_t len) {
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
void read_platform(const hal::fdt::FdtView& fdt, uint64_t boot_hart, Platform& hw, void (*board_node)(const hal::fdt::Node&),
                   OnMemory&& on_memory) {
    using hal::fdt::detail::str_eq;
    using hal::fdt::detail::str_starts_with;
    bool all_vector = true;
    uint64_t cpu = ~0ULL, ram_base = ~0ULL, ram_end = 0;
    const uint8_t* plic_pairs = nullptr;
    uint32_t plic_len = 0, hart_intc = 0;
    uint32_t common = ~0u;
    bool found_boot = false;
    fdt.walk([&](const hal::fdt::Node& n) {
        uint64_t addr = 0, size = 0;
        if (n.depth == 2 && str_starts_with(n.path, "/cpus/cpu@")) cpu = n.get_reg(0, addr, size) ? addr : ~0ULL;
        if (n.depth == 3 && cpu == boot_hart && str_starts_with(n.path, "/cpus/cpu@") && n.prop("interrupt-controller"))
            hart_intc = n.phandle;
        if (!n.is_okay()) return;
        if (hal::fdt::is_cpu_node(n)) {
            uint32_t len = 0;
            auto* isa = n.prop("riscv,isa-extensions", &len);
            all_vector &= has_vector(isa, len);
            if (!isa) isa = n.prop("riscv,isa", &len);
            common &= crypto_features(isa, len);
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
        } else if (n.has_compatible("ns16550a") || n.has_compatible("ns16550") || n.has_compatible("snps,dw-apb-uart")) {
            if (!n.get_reg(0, addr, size) || addr == 0) return;
            hw.uart = Uart{.base = static_cast<uintptr_t>(addr), .irq = hw.uart.irq,
                           .shift = n.prop_u32("reg-shift", 0), .width = n.prop_u32("reg-io-width", 1)};
            uint32_t irq = 0;
            if (n.first_irq(irq) && irq != 0) hw.uart.irq = irq;
        } else if (n.has_compatible("riscv,plic0") || n.has_compatible("sifive,plic-1.0.0")) {
            if (n.get_reg(0, addr, size) && addr != 0) hw.plic_base = static_cast<uintptr_t>(addr);
            if (n.irq_count != 0) hw.plic_irqs = n.irq_count < 1023u ? n.irq_count : 1023u;
            plic_pairs = n.prop("interrupts-extended", &plic_len);
        } else if (n.has_compatible("pci-host-ecam-generic")) {
            if (!n.get_reg(0, addr, size) || addr == 0) return;
            hw.ecam_base = static_cast<uintptr_t>(addr);
            hw.ecam_buses = (size >> 20) < 256u ? static_cast<uint32_t>(size >> 20) : 256u;
        } else if (board_node) {
            board_node(n);
        }
    });
    hw.cpu_features = found_boot ? common : 0;
    hw.vector = found_boot && all_vector;
    if (ram_end != 0) hw.ram_base = ram_base, hw.ram_end = ram_end;
    // Without a description: a machine and a supervisor context for every hart.
    hw.plic_context = plic_context(plic_pairs, plic_len, hart_intc, static_cast<uint32_t>(2u * boot_hart + 1u));
}

} // namespace riscv
