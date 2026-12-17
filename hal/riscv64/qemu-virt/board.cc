// QEMU virt: VirtIO MMIO devices and the Goldfish RTC
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "../common/platform.h"

namespace {

constexpr uintptr_t kVirtioSlot0 = 0x10001000; // interrupt 1, the next slots follow
constexpr uintptr_t kVirtioStride = 0x1000;
constexpr uintptr_t kGoldfishRtc = 0x00101000;

uintptr_t g_virtio_base = 0; // the lowest slot

void find_virtio(const hal::fdt::Node& n, riscv::Platform& /*hw*/) {
    uint64_t addr = 0, size = 0;
    if (!n.has_compatible("virtio,mmio") || !n.get_reg(0, addr, size) || addr == 0) return;
    if (g_virtio_base == 0 || addr < g_virtio_base) g_virtio_base = static_cast<uintptr_t>(addr);
}

hal::PhysAddr probe_virtio(uint32_t want_dev_id) {
    const uintptr_t first = g_virtio_base ? g_virtio_base : kVirtioSlot0;
    for (uint32_t i = 0; i < 8; ++i) {
        const uintptr_t base = first + i * kVirtioStride;
        const uint32_t magic = *reinterpret_cast<volatile uint32_t*>(riscv::phys_ptr(base + 0x00));
        const uint32_t dev_id = *reinterpret_cast<volatile uint32_t*>(riscv::phys_ptr(base + 0x08));
        if (magic == 0x74726976u && dev_id == want_dev_id) return static_cast<hal::PhysAddr>(base);
    }
    return 0;
}

uint32_t virtio_irq(hal::PhysAddr base) {
    return base ? static_cast<uint32_t>(1 + (base - kVirtioSlot0) / kVirtioStride) : 0;
}

void enter_virtio(hal::BootInfo& boot) {
    boot.blk_mmio_phys = probe_virtio(2);
    boot.net_mmio_phys = probe_virtio(1);
    boot.blk_irq = virtio_irq(boot.blk_mmio_phys);
    boot.net_irq = virtio_irq(boot.net_mmio_phys);
}

// TIME_LOW latches TIME_HIGH, in nanoseconds.
uint64_t goldfish_secs() {
    const uint32_t lo = *reinterpret_cast<const volatile uint32_t*>(riscv::phys_ptr(kGoldfishRtc + 0x00));
    const uint32_t hi = *reinterpret_cast<const volatile uint32_t*>(riscv::phys_ptr(kGoldfishRtc + 0x04));
    const uint64_t sec = ((static_cast<uint64_t>(hi) << 32) | lo) / 1000000000ULL;
    return sec >= 1577836800ULL ? sec : 1767225600ULL;
}

} // namespace

// OpenSBI sits at the start of RAM and grows with the hart count: 2480 KiB for 128 harts.
constinit const riscv::Board riscv::kBoard{
    .name = "qemu-virt",
    .firmware_size = 0x400000,
    .defaults = {.ram_base = 0x80000000, .ram_end = 0, .timer_hz = 10'000'000,
                 .uart = {.base = 0x10000000, .irq = 10, .shift = 0, .width = 1},
                 .plic_base = 0x0c000000, .plic_irqs = 63, .plic_context = 1, .ecam_base = 0x30000000, .ecam_buses = 256},
    .node = find_virtio,
    .devices = enter_virtio,
    .rtc_secs = goldfish_secs,
};
