// Unified hardware virtualization userspace ABI: what all architectures share; the registers, exits and kVmRun block
// of a guest are those of the host's architecture (vm_x86.h, vm_riscv.h, vm_arm64.h, vm_ppc64.h, vm_ia64.h)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace abi {

enum VmOp : uint32_t {
    kVmQuery     = 0, // addr = VmCaps* -> 0
    kVmCreate    = 1, // addr = kVmCreate* flags -> vm fd, with vCPU 0 (requires kCapSuper / uid 0)
    kVmMapMem    = 2, // handle = vm fd, addr = const VmMapReq* -> 0. Absent pages of kShmLazy objects come without an exit
    kVmGetRegs   = 3, // handle = vm fd, addr = VmRegs*, aux[0] = vCPU -> 0
    kVmSetRegs   = 4, // handle = vm fd, addr = const VmRegs*, aux[0] = vCPU -> 0
    kVmRun       = 5, // handle = vm fd, addr = VmRun* (in and out), aux[0] = vCPU -> 0, kErrInval for an event the guest cannot take, kErrNoMem
    kVmSetLdt    = 7, // handle = vm fd, addr = const VmLdtReq* -> 0, kErrInval for a descriptor that is no code or data of ring 3
    kVmAttachPci = 6, // handle = vm fd, aux[0] = PCI bdf -> 0 (binds IOMMU domain), kErrInval with kShmLazy memory
    kVmCreateVcpu = 8, // handle = vm fd -> number of the new vCPU, in real mode as after a reset
    kVmKick      = 9, // handle = vm fd, aux[0] = vCPU: its kVmRun, or the next one if there is none, exits with kVmExitIntr
    kVmCreateIrqChip = 10, // handle = vm fd, aux[] as the architecture has them (vm_arm64.h) -> 0: the interrupt controller of the guest is the kernel's
    kVmSetIrq    = 11, // handle = vm fd, aux[0] = interrupt of that controller, aux[1] = its level, aux[2] = vCPU of a private one -> 0
    kVmRegisterIoEvent = 12, // handle = vm fd, addr = const VmIoEvent* -> 0: register/unregister in-kernel I/O or MMIO doorbell futex
    kVmMsi       = 13, // handle = vm fd, aux[0] = msi_addr, aux[1] = msi_data -> 0: inject MSI into in-kernel interrupt controller
    // kErrBusy for the registers of a vCPU that another thread runs; memory may change while they run
};

enum VmBackend : uint32_t {
    kVmBackendNone     = 0,
    kVmBackendVm86     = 1, // x86-32 hardware Virtual-8086 mode
    kVmBackendAmdSvm   = 2, // x86-64 AMD SVM (AMD-V) + NPT
    kVmBackendIntelVtx = 3, // Intel VT-x (VMX) + EPT, on x86-32 also with shadow page tables
    kVmBackendRiscvH   = 4, // RISC-V hypervisor extension (HS mode), two-stage translation
    kVmBackendArmEl2   = 5, // AArch64 EL2 (the kernel stays in EL1), two-stage translation
    kVmBackendPaprNested = 6, // 64-bit PowerPC: guests of a pseries partition (H_GUEST_* hypercalls), radix tables
    kVmBackendIntelVti = 7, // Intel Itanium VT-i (PSR.vm, PAL_VP_*, shadow TLB / metaphysical translation)
};

// Capability bitmask in VmCaps::caps
constexpr uint32_t kVmCapRealMode     = 1u << 0; // Native 16-bit real-mode execution
constexpr uint32_t kVmCapProtected32  = 1u << 1; // 32-bit protected mode
constexpr uint32_t kVmCapLong64       = 1u << 2; // 64-bit long mode
constexpr uint32_t kVmCapUser32       = 1u << 8; // VMs of kVmCreateUser32 (without kVmCapProtected32 all): real mode, and protected mode in ring 3, with an LDT (kVmSetLdt) and physical addresses as the linear ones: for a DPMI host
constexpr uint32_t kVmCapNestedPaging = 1u << 3; // Hardware 2D paging (NPT / EPT)
constexpr uint32_t kVmCapIrqInject    = 1u << 4; // Event / IRQ injection
constexpr uint32_t kVmCapCpuid        = 1u << 5; // CPUID intercept
constexpr uint32_t kVmCapMsr          = 1u << 6; // MSR intercept
constexpr uint32_t kVmCapIommu        = 1u << 7; // IOMMU PCI passthrough (AMD-Vi / VT-d)
constexpr uint32_t kVmCapNative       = 1u << 9; // guests of the host's own architecture in its supervisor mode (all but x86, which tells its modes)
constexpr uint32_t kVmCapGicV2        = 1u << 10; // kVmCreateIrqChip makes a GICv2
constexpr uint32_t kVmCapGicV3        = 1u << 11; // kVmCreateIrqChip makes a GICv3
constexpr uint32_t kVmCapXsave        = 1u << 12; // Guest CR4.OSXSAVE / XSETBV / AVX / AVX2 / FMA
constexpr uint32_t kVmCapIoEvent      = 1u << 13; // In-kernel ioeventfd doorbell wakeups (kVmRegisterIoEvent)
constexpr uint32_t kVmCapAvic         = 1u << 14; // Hardware APIC virtualization (AMD AVIC / Intel APICv)
constexpr uint32_t kVmCapLapic        = 1u << 15; // In-kernel split-IRQChip Local APIC (kVmCreateIrqChip + kVmMsi)

// kVmCreate flags
constexpr uint32_t kVmCreateUser32 = 1u << 0; // needs kVmCapUser32

// Backend-normalized VM exit reasons
enum VmExitReason : uint32_t {
    kVmExitNone     = 0,
    kVmExitIo       = 1, // Port I/O: io_port, io_size, io_is_in, io_data
    kVmExitMmio     = 2, // Nested/guest page fault / MMIO: mmio_gpa
    kVmExitHlt      = 3, // Guest executed HLT, or waits for an interrupt (WFI)
    kVmExitInt      = 4, // Software INT n (VM86): mmio_gpa holds vector
    kVmExitCpuid    = 5, // Guest executed CPUID
    kVmExitMsr      = 6, // Guest executed RDMSR/WRMSR: io_is_in = 1 for RDMSR, mmio_gpa = MSR; AArch64: a system register that traps
    kVmExitIntr     = 7, // Host interrupt, limit_us over, or the guest can take an interrupt now
    kVmExitShutdown = 8, // Triple fault / shutdown
    kVmExitVmmcall  = 9, // Hypercall (VMMCALL / VMCALL, an ecall of a RISC-V supervisor, HVC and SMC of AArch64, sc 1 of PowerPC)
    kVmExitVendor   = 10, // Unabstracted backend-specific exit (see vendor_code/vendor_info*)
    kVmExitFpu      = 11, // An x87 instruction waits with an error pending and CR0.NE = 0: a PC raises IRQ 13
    kVmExitFault    = 12, // kVmCapUser32: an exception at rip: mmio_gpa = vector, vendor_info1 = error code
    kVmExitEoi      = 13, // Split-IRQChip level-triggered LAPIC EOI broadcast: mmio_gpa = vector
};

inline const char* vm_backend_name(uint32_t backend) {
    switch (backend) {
    case kVmBackendVm86:     return "vm86";
    case kVmBackendAmdSvm:   return "amd-svm";
    case kVmBackendIntelVtx: return "intel-vtx";
    case kVmBackendRiscvH:   return "riscv-h";
    case kVmBackendArmEl2:   return "arm-el2";
    case kVmBackendPaprNested: return "papr-nested";
    case kVmBackendIntelVti: return "intel-vti";
    default:                 return "none";
    }
}

struct VmCaps {
    uint32_t backend;      // VmBackend
    uint32_t caps;         // kVmCap* bitmask
    uint32_t revision;     // Backend hardware revision (SVM rev, VMCS rev, or 0x86)
    uint32_t max_vcpus;    // of a VM; ~0 = as many as there is memory for
    uint64_t max_gpa;      // Maximum guest physical address (e.g. 1 MiB for VM86, 256 TiB for SVM/VT-x)
    uint32_t iommu_units;  // Active IOMMU hardware units
    uint32_t iommu_faults; // Recorded IOMMU fault count
    uint64_t counter_hz;   // of the counter that guests read without an exit (RISC-V time, PowerPC timebase); 0: none, or not known
};

struct VmMapReq {
    uint64_t gpa;          // Guest physical address (4 KiB aligned)
    uint64_t size;         // Bytes to map (4 KiB aligned; 0 = whole SHM)
    uint32_t shm_id;       // Backing SHM object id
    uint32_t flags;        // kVmMap*
    uint64_t offset;       // of the first byte in the SHM (4 KiB aligned)
};

struct VmLdtReq {
    uint32_t first, count; // entries
    uint64_t descriptors;  // uint64_t[count], 0 = none
};

// VmMapReq::flags
constexpr uint32_t kVmMapWritable = 1u << 0;
constexpr uint32_t kVmMapNone     = 1u << 1; // takes size bytes at gpa away: accesses exit with kVmExitMmio

// In-kernel I/O port or MMIO doorbell notification (kVmRegisterIoEvent)
struct VmIoEvent {
    uint64_t addr;      // I/O port or guest physical MMIO address
    uint32_t size;      // Access width in bytes (0 = any, or 1/2/4/8)
    uint32_t flags;     // kIoEvent*
    uint64_t datamatch; // Matched write value when kIoEventDataMatch is set
    uint64_t futex_va;  // Userspace 32-bit futex word VA incremented and woken on match
};

// VmIoEvent::flags
constexpr uint32_t kIoEventMmio       = 1u << 0; // MMIO GPA (default: x86 I/O port)
constexpr uint32_t kIoEventDataMatch  = 1u << 1; // Only trigger when written data == datamatch
constexpr uint32_t kIoEventUnregister = 1u << 2; // Remove matching registered doorbell

} // namespace abi

#if defined(KRNL_ABI_VM_IA64) || defined(__ia64__)
#include "abi/vm_ia64.h"
#elif defined(__x86_64__) || defined(__i386__)
#include "abi/vm_x86.h"
#elif defined(__riscv) && __riscv_xlen == 64
#include "abi/vm_riscv.h"
#elif defined(__aarch64__)
#include "abi/vm_arm64.h"
#elif defined(__powerpc64__)
#include "abi/vm_ppc64.h"
#else
#include "abi/vm_none.h"
#endif
