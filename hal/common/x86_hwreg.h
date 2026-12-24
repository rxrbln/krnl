// x86 HAL hardware monitoring ops: #GP-safe allow-listed rdmsr, CPU topology and AMD sideband reads
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "x86_pstate.h"

// trap.S: returns 0 and stores the MSR, or 1 when the rdmsr at hal_rdmsr_insn faulted.
extern "C" int hal_rdmsr_safe(uint32_t msr, uint64_t* out);
extern "C" char hal_rdmsr_insn[];
extern "C" char hal_rdmsr_fault[];
extern "C" int hal_wrmsr_safe(uint32_t msr, uint64_t value);
extern "C" char hal_wrmsr_insn[];

namespace hal::x86 {

inline CpuidRegs cpuid_native(void*, uint32_t leaf, uint32_t sub) {
    CpuidRegs r{};
    asm volatile("cpuid" : "=a"(r.a), "=b"(r.b), "=c"(r.c), "=d"(r.d) : "a"(leaf), "c"(sub));
    return r;
}

inline bool cpu_has_msr() {
    return (cpuid_native(nullptr, 0, 0).a >= 1) && (cpuid_native(nullptr, 1, 0).d & (1u << 5)) != 0;
}

inline bool rdmsr_native(void*, uint32_t msr, uint64_t* out) {
    return cpu_has_msr() && hal_rdmsr_safe(msr, out) == 0;
}

inline CpuidSource native_source() {
    return CpuidSource{nullptr, cpuid_native, rdmsr_native};
}

// Exception fixup for the trap handlers: resume a faulting hal_rdmsr_safe() or hal_wrmsr_safe() at the error exit.
inline bool rdmsr_fixup(uintptr_t* ip) {
    if (*ip != reinterpret_cast<uintptr_t>(hal_rdmsr_insn) && *ip != reinterpret_cast<uintptr_t>(hal_wrmsr_insn)) return false;
    *ip = reinterpret_cast<uintptr_t>(hal_rdmsr_fault);
    return true;
}

inline bool cpu_topology_op(CpuTopology* out) {
    *out = decode_topology(native_source());
    return true;
}

inline int32_t cpu_reg_read_op(uint32_t reg, uint64_t* out) {
    if (!msr_allowed(reg) && !irtl_allowed(identify(native_source()), reg)) return kHwRegDenied;
    if (!cpu_has_msr()) return kHwRegAbsent;
    return hal_rdmsr_safe(reg, out) == 0 ? kHwRegOk : kHwRegFault;
}

// The AMD K7's SYSCFG and IORRs, which an nForce AGP aperture needs (Linux 7.3 drivers/char/agp/nvidia-agp.c
// nvidia_init_iorr :66-104); for the kernel only, never from a user request. SYSCFG: only MtrrVarDramEn (bit 20) changes.
constexpr uint32_t kMsrK7Syscfg = 0xC0010010u, kMsrK7IorrFirst = 0xC0010016u, kMsrK7IorrLast = 0xC0010019u;
constexpr int32_t k7_reg_check(bool amd, uint32_t family, uint32_t reg, bool write, uint64_t cur, uint64_t val) {
    if (reg != kMsrK7Syscfg && (reg < kMsrK7IorrFirst || reg > kMsrK7IorrLast)) return kHwRegDenied;
    if (!amd || family != 6u) return kHwRegAbsent;
    if (write && reg == kMsrK7Syscfg && ((cur ^ val) & ~uint64_t{1u << 20})) return kHwRegDenied;
    return kHwRegOk;
}

inline int32_t cpu_reg_kernel_op(uint32_t reg, uint64_t* val, bool write) {
    if (!cpu_has_msr()) return kHwRegAbsent;
    const CpuidRegs v = cpuid_native(nullptr, 0, 0);
    const bool amd = v.b == 0x68747541u && v.d == 0x69746e65u && v.c == 0x444d4163u; // AuthenticAMD
    const uint32_t family = cpuid_native(nullptr, 1, 0).a >> 8 & 0xfu;
    if (const int32_t rc = k7_reg_check(amd, family, reg, false, 0, 0); rc != kHwRegOk) return rc;
    uint64_t cur = 0;
    if (hal_rdmsr_safe(reg, &cur) != 0) return kHwRegFault;
    if (!write) return *val = cur, kHwRegOk;
    if (const int32_t rc = k7_reg_check(amd, family, reg, true, cur, *val); rc != kHwRegOk) return rc;
    return hal_wrmsr_safe(reg, *val) == 0 ? kHwRegOk : kHwRegFault;
}

inline int32_t cpu_reg_write_op(uint32_t reg, uint64_t value) {
    if (!msr_writable(reg)) return kHwRegDenied;
    if (!cpu_has_msr()) return kHwRegAbsent;
    if (!msr_value_ok(native_source(), reg, value)) return kHwRegDenied;
    return hal_wrmsr_safe(reg, value) == 0 ? kHwRegOk : kHwRegFault;
}

// Boot self-test: an x2APIC MSR read in xAPIC mode raises #GP, which must come back as an error.
inline bool rdmsr_fault_selftest() {
    uint64_t apic_base = 0, v = 0;
    if (!cpu_has_msr()) return false;
    if (hal_rdmsr_safe(0x1Bu, &apic_base) != 0) return true; // no local APIC: this read faulted and came back
    // x2APIC registers fault in xAPIC mode, and the DFR does not exist in x2APIC mode.
    const bool x2apic = (apic_base & (1u << 10)) != 0;
    return hal_rdmsr_safe(x2apic ? 0x80Eu : 0x802u, &v) != 0;
}

using CfgRead = uint32_t (*)(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset);
using CfgWrite = void (*)(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset, uint32_t val);

// AMD node index/data access; amd_node.c serializes SMN pairs the same way.
struct Sideband {
    static constexpr uint32_t kMaxNodes = 8; // node devices occupy PCI slots 0x18..0x1F
    CfgRead  cfg_read = nullptr;
    CfgWrite cfg_write = nullptr;
    uint32_t lock = 0;
    bool     scanned = false;
    CpuIdent id{};
    uint32_t num_nodes = 0;
    uint32_t num_roots = 0;
    uint32_t mapped = 0;  // nodes with a root complex
    uint8_t  root_bus[kMaxNodes]{};
};

inline constinit Sideband g_sideband{};

inline bool amd_root(Sideband& s, uint32_t bus) {
    const uint32_t vd = s.cfg_read(static_cast<uint8_t>(bus), 0, 0, 0x00);
    const uint16_t vendor = static_cast<uint16_t>(vd & 0xFFFFu);
    return (vendor == 0x1022u || vendor == 0x1D94u) && (s.cfg_read(static_cast<uint8_t>(bus), 0, 0, 0x08) >> 8) == 0x060000u;
}

inline void sideband_scan(Sideband& s) {
    s.scanned = true;
    s.id = identify(native_source());
    if (s.id.vendor != Vendor::kAmd && s.id.vendor != Vendor::kHygon) return;
    while (s.num_nodes < Sideband::kMaxNodes) {
        const uint16_t vendor = static_cast<uint16_t>(s.cfg_read(0, static_cast<uint8_t>(0x18u + s.num_nodes), 3, 0x00));
        if (vendor != 0x1022u && vendor != 0x1D94u) break;
        ++s.num_nodes;
    }
    for (uint32_t bus = 0; bus < 256; ++bus) s.num_roots += amd_root(s, bus) ? 1u : 0u;
    for (uint32_t bus = 0, idx = 0; bus < 256 && s.mapped < s.num_nodes; ++bus) {
        if (!amd_root(s, bus)) continue;
        uint32_t want = 0;
        if (amd_node_root(s.mapped, s.num_nodes, s.num_roots, &want) && want == idx) {
            s.root_bus[s.mapped++] = static_cast<uint8_t>(bus);
        }
        ++idx;
    }
}

inline int32_t sideband_read_op(uint32_t space, uint32_t node, uint32_t addr, uint32_t* out) {
    Sideband& s = g_sideband;
    if (!s.cfg_read || !s.cfg_write) return kHwRegAbsent;
    while (__atomic_exchange_n(&s.lock, 1u, __ATOMIC_ACQUIRE) != 0) asm volatile("pause" ::: "memory");
    if (!s.scanned) sideband_scan(s);
    int32_t rc = kHwRegAbsent;
    uint8_t bus = 0;
    uint16_t index = 0;
    if (space == 0) {
        if (!amd_family_zen(s.id) || s.num_nodes == 0) rc = kHwRegAbsent;
        else if (!smn_allowed(addr)) rc = kHwRegDenied;
        else if (node >= s.mapped) rc = kHwRegAbsent;
        else { bus = s.root_bus[node]; index = 0x60; rc = kHwRegOk; }
    } else if (space == 1) {
        if (!amd_family_f15_nbf0(s.id) || s.num_nodes == 0) rc = kHwRegAbsent;
        else if (!nbf0_allowed(addr)) rc = kHwRegDenied;
        else if (node != 0) rc = kHwRegAbsent;
        else { index = 0xB8; rc = kHwRegOk; }
    } else {
        rc = kHwRegDenied;
    }
    if (rc == kHwRegOk) {
        s.cfg_write(bus, 0, 0, index, addr);
        *out = s.cfg_read(bus, 0, 0, static_cast<uint16_t>(index + 4));
        if (*out == 0xFFFFFFFFu) rc = kHwRegFault;
    }
    __atomic_store_n(&s.lock, 0u, __ATOMIC_RELEASE);
    return rc;
}

inline void sideband_init(CfgRead rd, CfgWrite wr) {
    g_sideband.cfg_read = rd;
    g_sideband.cfg_write = wr;
}

} // namespace hal::x86
