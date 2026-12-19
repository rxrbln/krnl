// Unified hardware virtualization userspace ABI (VM86, AMD SVM, Intel VT-x)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace abi {

enum VmOp : uint32_t {
    kVmQuery     = 0, // addr = VmCaps* -> 0
    kVmCreate    = 1, // -> vm fd (requires kCapSuper / uid 0)
    kVmMapMem    = 2, // handle = vm fd, addr = const VmMapReq* -> 0
    kVmGetRegs   = 3, // handle = vm fd, addr = VmRegs* -> 0
    kVmSetRegs   = 4, // handle = vm fd, addr = const VmRegs* -> 0
    kVmRun       = 5, // handle = vm fd, addr = VmExit* -> 0
    kVmAttachPci = 6, // handle = vm fd, aux[0] = PCI bdf -> 0 (binds IOMMU domain)
};

enum VmBackend : uint32_t {
    kVmBackendNone     = 0,
    kVmBackendVm86     = 1, // x86-32 hardware Virtual-8086 mode
    kVmBackendAmdSvm   = 2, // x86-64 AMD SVM (AMD-V) + NPT
    kVmBackendIntelVtx = 3, // x86-64 Intel VT-x (VMX) + EPT
};

// Capability bitmask in VmCaps::caps
constexpr uint32_t kVmCapRealMode     = 1u << 0; // Native 16-bit real-mode execution
constexpr uint32_t kVmCapProtected32  = 1u << 1; // 32-bit protected mode
constexpr uint32_t kVmCapLong64       = 1u << 2; // 64-bit long mode
constexpr uint32_t kVmCapNestedPaging = 1u << 3; // Hardware 2D paging (NPT / EPT)
constexpr uint32_t kVmCapIrqInject    = 1u << 4; // Event / IRQ injection
constexpr uint32_t kVmCapCpuid        = 1u << 5; // CPUID intercept
constexpr uint32_t kVmCapMsr          = 1u << 6; // MSR intercept
constexpr uint32_t kVmCapIommu        = 1u << 7; // IOMMU PCI passthrough (AMD-Vi / VT-d)

// Backend-normalized VM exit reasons
enum VmExitReason : uint32_t {
    kVmExitNone     = 0,
    kVmExitIo       = 1, // Port I/O: io_port, io_size, io_is_in, io_data
    kVmExitMmio     = 2, // Nested/guest page fault / MMIO: mmio_gpa
    kVmExitHlt      = 3, // Guest executed HLT
    kVmExitInt      = 4, // Software INT n (VM86): mmio_gpa holds vector
    kVmExitCpuid    = 5, // Guest executed CPUID
    kVmExitMsr      = 6, // Guest executed RDMSR/WRMSR
    kVmExitIntr     = 7, // Preempted by host interrupt / IRQ window
    kVmExitShutdown = 8, // Triple fault / shutdown
    kVmExitVmmcall  = 9, // Hypercall (VMMCALL / VMCALL)
    kVmExitVendor   = 10, // Unabstracted backend-specific exit (see vendor_code/vendor_info*)
};

inline const char* vm_backend_name(uint32_t backend) {
    switch (backend) {
    case kVmBackendVm86:     return "vm86";
    case kVmBackendAmdSvm:   return "amd-svm";
    case kVmBackendIntelVtx: return "intel-vtx";
    default:                 return "none";
    }
}

struct VmCaps {
    uint32_t backend;      // VmBackend
    uint32_t caps;         // kVmCap* bitmask
    uint32_t revision;     // Backend hardware revision (SVM rev, VMCS rev, or 0x86)
    uint32_t max_vcpus;    // Max vCPUs / ASIDs
    uint64_t max_gpa;      // Maximum guest physical address (e.g. 1 MiB for VM86, 256 TiB for SVM/VT-x)
    uint32_t iommu_units;  // Active IOMMU hardware units
    uint32_t iommu_faults; // Recorded IOMMU fault count
};

struct VmSeg {
    uint16_t selector;
    uint16_t attrib;
    uint32_t limit;
    uint64_t base;
};

struct VmRegs {
    uint64_t rax, rbx, rcx, rdx, rsi, rdi, rbp, rsp;
    uint64_t r8, r9, r10, r11, r12, r13, r14, r15;
    uint64_t rip, rflags;
    uint64_t cr0, cr3, cr4, efer;
    VmSeg    cs, ds, es, ss;
};

struct VmExit {
    uint32_t reason;       // VmExitReason
    uint32_t io_port;      // kVmExitIo: I/O port
    uint32_t io_data;      // kVmExitIo: OUT value
    uint8_t  io_size;      // kVmExitIo: 1, 2, or 4 bytes
    uint8_t  io_is_in;     // kVmExitIo: 1 = IN, 0 = OUT
    uint16_t pad;
    uint64_t mmio_gpa;     // kVmExitMmio: faulting GPA; kVmExitInt: vector
    // Raw vendor details when reason == kVmExitVendor or for diagnostics
    uint64_t vendor_code;  // SVM exitcode / VT-x VM_EXIT_REASON / VM86 vector
    uint64_t vendor_info1; // SVM exitinfo1 / VT-x EXIT_QUALIFICATION / VM86 error_code
    uint64_t vendor_info2; // SVM exitinfo2 / VT-x GUEST_PHYSICAL_ADDRESS / VM86 linear_ip
};

struct VmMapReq {
    uint64_t gpa;          // Guest physical address (4 KiB aligned)
    uint64_t size;         // Bytes to map (4 KiB aligned; 0 = whole SHM)
    uint32_t shm_id;       // Backing SHM object id
    uint32_t flags;        // bit 0: writable
};

} // namespace abi
