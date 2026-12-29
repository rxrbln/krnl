// Virtual machines on Intel Itanium (IA-64 VT-i): registers, exits, and kVmRun block
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace abi {

// Full architectural state of an IA-64 VT-i virtual processor (guest CPL 0..3).
struct VmRegs {
    uint64_t r[32];         // r0..r31 (r16..r31 = bank-1 when vpsr.bn=1)
    uint64_t bank0[16];     // alternate bank-0 r16..r31
    uint64_t b[8];          // branch registers b0..b7
    uint64_t pr;            // predicate registers p0..p63 (bit 0 always 1)
    uint64_t iip;           // instruction pointer (16-byte bundle address)
    uint64_t vpsr;          // virtual processor status register (guest PSR)
    uint64_t ifs;           // interruption function state (cr.ifs / CFM)
    uint64_t ifa;           // interruption faulting address (cr.ifa)
    uint64_t isr;           // interruption status register (cr.isr)
    uint64_t iim;           // interruption immediate (cr.iim)
    uint64_t itir;          // interruption TLB insertion register (cr.itir)
    uint64_t iipa;          // interruption previous address (cr.iipa)
    uint64_t iha;           // interruption hash address (cr.iha)

    // System & interruption control registers (guest CRs in VPD)
    uint64_t dcr;           // cr.dcr  (cr0)
    uint64_t itm;           // cr.itm  (cr1)
    uint64_t iva;           // cr.iva  (cr2, 32 KiB-aligned guest IVT base)
    uint64_t pta;           // cr.pta  (cr8, guest VHPT base/size/format/enable)
    uint64_t ipsr;          // cr.ipsr (cr16)
    uint64_t lid;           // cr.lid  (cr64, Local SAPIC ID: id in bits[31:24], eid in bits[23:16])
    uint64_t tpr;           // cr.tpr  (cr66, Task Priority Register)
    uint64_t irr[4];        // cr.irr0..3 (cr68..71, 256-bit pending external IRQ bitmap)
    uint64_t isr_vec[4];    // in-service external IRQ bitmap (virtual Local SAPIC)
    uint64_t itv;           // cr.itv  (cr72, Interval Timer Vector)
    uint64_t pmv;           // cr.pmv  (cr73, Performance Monitor Vector)
    uint64_t cmcv;          // cr.cmcv (cr74, Corrected Machine Check Vector)
    uint64_t lrr[2];        // cr.lrr0..1 (cr80..81, Local Redirection Registers)

    // Region registers rr[0..7] and protection keys pkr[0..15]
    uint64_t rr[8];
    uint64_t pkr[16];

    // Application registers (RSE, kernel registers, timing, FP status)
    uint64_t rsc;           // ar.rsc
    uint64_t bsp;           // ar.bsp
    uint64_t bspstore;      // ar.bspstore
    uint64_t rnat;          // ar.rnat
    uint64_t unat;          // ar.unat
    uint64_t ccv;           // ar.ccv
    uint64_t pfs;           // ar.pfs
    uint64_t lc;            // ar.lc
    uint64_t ec;            // ar.ec
    uint64_t fpsr;          // ar.fpsr
    uint64_t itc;           // virtual ar.itc snapshot
    uint64_t itc_offset;    // virtual ar.itc = host ar.itc + itc_offset
    uint64_t kr[8];         // ar.k0..ar.k7

    // Virtualized CPUID registers (returned directly by HW when VAC.a_from_cpuid=1)
    uint64_t cpuid[5];

    // Stacked dirty RSE registers (r32..r127, up to 96 registers)
    uint64_t rse_ndirty;    // bytes in rse_dirty (multiple of 8, <= 768)
    uint64_t rse_dirty[96];

    // Floating-point registers f2..f127 (16-byte hardware stf.spill format)
    struct {
        uint64_t low, high;
    } f[128];
};

// Virtual interrupt delivery flags for kVmRunIrqs / VmRun::irq_set
constexpr uint64_t kVmIrqExt   = 1ULL << 0; // inject vector in VmRun::irq_vector into vcr.irr
constexpr uint64_t kVmIrqTimer = 1ULL << 1; // inject cr.itv timer interrupt
constexpr uint64_t kVmIrqNmi   = 1ULL << 2; // inject NMI (vector 2)
constexpr uint64_t kVmIrqInit  = 1ULL << 3; // deliver INIT / AP wakeup

// Hypercall kinds reported in VmExit::iim on kVmExitVmmcall
constexpr uint64_t kIa64BreakLinuxSyscall = 0x100000ULL; // Linux/ia64 break 0x100000 (or krnl PAL stub)
constexpr uint64_t kIa64BreakPalCall      = 0x110000ULL; // vrtl PAL_PROC firmware hypercall
constexpr uint64_t kIa64BreakSalCall      = 0x110001ULL; // vrtl SAL_PROC firmware hypercall
constexpr uint64_t kIa64BreakVmmCall      = 0x110002ULL; // generic hypercall / poweroff / reboot

struct VmExit {
    uint32_t reason;       // VmExitReason: Mmio, Hlt (PAL_HALT_LIGHT), Intr, Vmmcall, Vendor, Shutdown
    uint8_t  mmio_write;   // kVmExitMmio: 1 = store of mmio_data, 0 = load completed via kVmRunMmio
    uint8_t  mmio_size;    // 1, 2, 4, or 8 bytes (0 = undecodable bundle)
    uint8_t  slot;         // faulting instruction slot (0, 1, or 2)
    uint8_t  reg;          // target register index for MMIO load (1..127)
    uint64_t mmio_gpa;     // faulting guest physical address
    uint64_t mmio_data;    // store value (for writes) or exchange operand
    uint64_t vector;       // VMM IVT interruption vector (0x0C00, 0x1000, 0x2C00, 0x6100, ...)
    uint64_t iip;          // guest bundle IP at exit
    uint64_t ipsr;         // guest vPSR at exit
    uint64_t ifa;          // cr.ifa at exit
    uint64_t isr;          // cr.isr at exit
    uint64_t iim;          // cr.iim (break immediate or virtualization fault info)
    uint64_t bundle[2];    // raw 128-bit faulting bundle (for diagnostics / userspace decode)
};

// VmRun::flags
constexpr uint32_t kVmRunGprs  = 1u << 0; // write gr[] (r8..r11, r15) back to guest before resume
constexpr uint32_t kVmRunMmio  = 1u << 1; // complete MMIO load with `load` (and advance slot + base post-inc)
constexpr uint32_t kVmRunIrqs  = 1u << 2; // apply irq_set / irq_clear / irq_vector before entry
constexpr uint32_t kVmRunFlush = 1u << 3; // purge vCPU shadow TLB / i-cache (remote ptc.ga / self-modifying code)
constexpr uint32_t kVmRunIp    = 1u << 4; // update guest iip and ipsr from VmRun::iip / ipsr
constexpr uint32_t kVmRunWait  = 1u << 5; // with in-kernel irqchip: wait for interrupt before entering guest

struct VmRun {
    uint32_t flags;       // kVmRun*
    uint32_t limit_us;    // exit with kVmExitIntr after this time (0 = until host interrupt)
    uint64_t irq_set;     // kVmIrq* bits to assert
    uint64_t irq_clear;   // kVmIrq* bits to clear
    uint32_t irq_vector;  // external interrupt vector (16..255) when kVmIrqExt is set
    uint32_t pad;
    uint64_t load;        // MMIO load result when kVmRunMmio is set
    uint64_t gr[8];       // r8, r9, r10, r11, r14, r15, r28, r29 (return values & PAL/syscall regs)
    uint64_t pal_args[4]; // r28, r29, r30, r31 (PAL static call inputs)
    uint64_t in_args[8];  // r32..r39 (SAL stacked call args / Linux IA-64 syscall args)
    uint64_t iip;         // out: current guest IIP (in if kVmRunIp)
    uint64_t ipsr;        // out: current guest vPSR (in if kVmRunIp)
    uint64_t itm;         // out: guest cr.itm deadline (0 if masked)
    uint64_t itv;         // out: guest cr.itv
    VmExit   exit;        // out
};

// kVmCreateIrqChip: aux[0] = IOSAPIC MMIO GPA (default 0x80110000), aux[1] = Local SAPIC MMIO GPA (default 0xFEE00000),
// aux[2] = IRQ pin count (default 24).
inline bool vm_exit_writes(const VmExit& e) { return e.mmio_write != 0; }
inline void vm_run_again(VmRun& r) { r.flags = 0; }

} // namespace abi
