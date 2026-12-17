// Milk-V Duo S (Sophgo SG2000 / XuanTie C906): defaults for the shared RISC-V HAL
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "../common/platform.h"

namespace {

void sg2000_devices(hal::BootInfo& boot) {
    boot.net_mmio_phys = 0; // SG2000 MACB/DWMAC 3.70a not wired yet
}

} // namespace

constinit const riscv::Board riscv::kBoard{
    .name = "milkv-duos",
    .firmware_size = 0,
    .defaults = {.ram_base = 0x80000000, .ram_end = 0, .timer_hz = 25'000'000,
                 .uart = {.base = 0x04140000, .irq = 44, .shift = 2, .width = 4},
                 .plic_base = 0x70000000, .plic_irqs = 101, .plic_context = 1,
                 .ecam_base = 0, .ecam_buses = 0},
    .node = nullptr,
    .devices = sg2000_devices,
    .rtc_secs = nullptr,
    .framebuffer = nullptr,
    .pci_addr_valid = nullptr,
    .reboot = nullptr,
    .hide_pci_rc_bars = false,
    .mae_pt_bits = true,
    .sv39_only = true,
};
