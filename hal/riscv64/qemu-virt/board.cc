// QEMU virt: VirtIO MMIO devices and the Goldfish RTC
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "../common/platform.h"
#include "../../common/goldfish_rtc.h"
#include "../../common/virtio_mmio.h"

namespace {

constexpr uintptr_t kGoldfishRtc = 0x00101000;

uintptr_t g_virtio_base = 0; // the lowest slot

void find_virtio(const hal::fdt::Node& n, riscv::Platform& /*hw*/) {
    uint64_t addr = 0, size = 0;
    if (!n.has_compatible("virtio,mmio") || !n.get_reg(0, addr, size) || addr == 0) return;
    if (g_virtio_base == 0 || addr < g_virtio_base) g_virtio_base = static_cast<uintptr_t>(addr);
}

void enter_virtio(hal::BootInfo& boot) {
    const hal::VirtioSlots slots{.first = g_virtio_base ? g_virtio_base : 0x10001000u, .count = 8, .stride = 0x1000, .irq = 1};
    const auto read = [](hal::PhysAddr pa) { return *reinterpret_cast<const volatile uint32_t*>(riscv::phys_ptr(pa)); };
    boot.blk_mmio_phys = slots.find(slots.kBlk, read);
    boot.net_mmio_phys = slots.find(slots.kNet, read);
    boot.blk_irq = slots.irq_of(boot.blk_mmio_phys);
    boot.net_irq = slots.irq_of(boot.net_mmio_phys);
}

uint64_t goldfish_secs() { return hal::goldfish_unix_secs(riscv::phys_ptr(kGoldfishRtc)); }
void goldfish_set(uint64_t secs) { hal::goldfish_set_unix_secs(riscv::phys_ptr(kGoldfishRtc), secs); }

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
    .rtc_set_secs = goldfish_set,
};
