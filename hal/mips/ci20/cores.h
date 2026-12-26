// Second core of the JZ4780: start, mailbox interrupts between the cores
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "soc.h"

extern "C" char hal_core_entry[], hal_core_entry_end[];

namespace ci20 {

// CP0 registers shared by both cores, Linux JZ4780 SMP series (ingenic-smp.c): $12 sel 2 holds a core in reset, sel 3 has the
// mailbox requests, sel 4 the reset entry and the mailbox enables, $20 sel n is the mailbox of core n
inline uint32_t core_ctrl() { return MIPS_MFC0(12, 2); }
inline void core_ctrl_set(uint32_t v) { MIPS_MTC0(12, 2, v); }
inline uint32_t core_status() { return MIPS_MFC0(12, 3); }
inline void core_status_set(uint32_t v) { MIPS_MTC0(12, 3, v); }
inline uint32_t core_reim() { return MIPS_MFC0(12, 4); }
inline void core_reim_set(uint32_t v) { MIPS_MTC0(12, 4, v); }
inline uint32_t mailbox(hal::CpuId cpu) { return cpu ? MIPS_MFC0(20, 1) : MIPS_MFC0(20, 0); }
inline void mailbox_set(hal::CpuId cpu, uint32_t v) {
    if (cpu) MIPS_MTC0(20, 1, v);
    else MIPS_MTC0(20, 0, v);
}

constexpr uint32_t kCores = 2u;
constexpr uint32_t kCtrlReset = 1u << 1, kCtrlRpc = 1u << 9; // of core 1
constexpr uint32_t kReimEntry = 0xFFFF0000u;
constexpr uint32_t kCauseIp3 = 1u << 11;                     // mailbox
constexpr uint32_t kMailIpi = 1u << 0, kMailTimer = 1u << 1;
constexpr size_t kEntryAlign = 0x10000u;

// Power and clock of core 1, drivers/clk/ingenic/jz4780-cgu.c:97,101,223-253
constexpr uint32_t kCguLcr = 0x04u, kLcrPdScpu = 1u << 31, kLcrScpus = 1u << 27, kClkgr1Core1 = 1u << 15;
constexpr uint32_t kCorePowerUs = 5000u;

inline kern::SpinLock g_core_lock; // read-modify-write of the shared registers
inline uint8_t* g_core_entry = nullptr;

inline void mail_send(hal::CpuId cpu, uint32_t action) {
    kern::SpinLockGuard guard(g_core_lock);
    mailbox_set(cpu, mailbox(cpu) | action);
}

inline void ipi_send(hal::CpuId cpu) { mail_send(cpu, kMailIpi); }

inline void mail_enable(hal::CpuId cpu) {
    kern::SpinLockGuard guard(g_core_lock);
    core_reim_set(core_reim() | 1u << cpu);
}

// What the other core asked this one for
inline uint32_t mail_take() {
    const hal::CpuId cpu = current_cpu_id();
    kern::SpinLockGuard guard(g_core_lock);
    const uint32_t action = mailbox(cpu);
    mailbox_set(cpu, 0);
    core_status_set(core_status() & ~(1u << cpu));
    return action;
}

// How many cores the kernel can use. The reset entry has the upper 16 address bits only: it gets a block of that alignment.
inline uint32_t cores_init() {
    core_reim_set(core_reim() & ~3u);
    mailbox_set(0, 0);
    mailbox_set(1, 0);
    core_status_set(0);
    const size_t bytes = static_cast<size_t>(hal_core_entry_end - hal_core_entry);
    g_core_entry = static_cast<uint8_t*>(g_mem.alloc(bytes, kRamLow, kEntryAlign));
    if (!g_core_entry || cpus_add(kCores, g_mem) < kCores) return 1;
    memcpy(g_core_entry, hal_core_entry, bytes);
    const hal::PhysAddr pa = virt_to_phys(reinterpret_cast<uintptr_t>(g_core_entry));
    cache_clean(pa, bytes);
    core_reim_set((core_reim() & ~kReimEntry) | (static_cast<uint32_t>(device_ptr(pa)) & kReimEntry));
    mail_enable(0);
    return kCores;
}

inline const char* core_start(hal::CpuId cpu, void (*entry)(hal::CpuId)) {
    if (cpu >= kCores || !g_cpus.has(cpu)) return "no such core";
    {
        kern::SpinLockGuard guard(g_core_lock);
        core_ctrl_set(core_ctrl() | kCtrlReset | kCtrlRpc);
    }
    reg_w(kCguBase + kCguLcr, reg_r(kCguBase + kCguLcr) & ~kLcrPdScpu);
    reg_w(kCguBase + kCguClkgr1, reg_r(kCguBase + kCguClkgr1) & ~kClkgr1Core1);
    for (uint32_t us = 0; reg_r(kCguBase + kCguLcr) & kLcrScpus; us += 10u) {
        if (us >= kCorePowerUs) return "no power";
        delay_us(10);
    }
    secondary_prepare(cpu, entry);
    cache_wb_cpu(); // it starts with empty caches
    kern::SpinLockGuard guard(g_core_lock);
    core_ctrl_set(core_ctrl() & ~kCtrlReset);
    return nullptr;
}

} // namespace ci20
