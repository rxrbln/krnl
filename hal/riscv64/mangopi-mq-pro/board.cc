// Allwinner D1 / MangoPi MQ-Pro (T-Head XuanTie C906, sun20i-d1)
// Reuses the shared Allwinner MMC, USB EHCI/OHCI, and EMAC drivers.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "platform.h"
#include "../../common/sunxi_rtc.h"

namespace {

d1::Platform g_d1;

void on_node(const hal::fdt::Node& n, riscv::Platform& /*hw*/) { g_d1.on_node(n); }

void on_devices(hal::BootInfo& boot) {
    g_d1.enable();
    boot.platform_devices = g_d1.devices;
    boot.platform_device_count = g_d1.count;
}

uint64_t d1_rtc_secs() {
    const uint64_t base = g_d1.rtc_base ? g_d1.rtc_base : d1::kRtcBase;
    const uint64_t sec = hal::sunxi_rtc_unix_secs(riscv::phys_ptr(base), true);
    return sec >= 1577836800ULL ? sec : (1767225600ULL + sec);
}

} // namespace

constinit const riscv::Board riscv::kBoard{
    .name = "mangopi-mq-pro",
    .firmware_size = 0,
    .defaults = {.ram_base = 0x40000000, .ram_end = 0, .timer_hz = 24'000'000,
                 .uart = {.base = 0x02500000, .irq = 18, .shift = 2, .width = 4},
                 .plic_base = 0x10000000, .plic_irqs = 176, .plic_context = 1,
                 .ecam_base = 0, .ecam_buses = 0, .vector_07 = true, .thead_mae = true},
    .node = on_node,
    .devices = on_devices,
    .rtc_secs = d1_rtc_secs,
};
