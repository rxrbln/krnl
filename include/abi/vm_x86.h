// Virtual machines on x86: registers, exits and the block of kVmRun
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace abi::x86 {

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
    VmSeg    fs, gs, ldtr, tr;
    VmSeg    gdtr, idtr; // limit and base only
};

struct VmExit {
    uint32_t reason;       // VmExitReason
    uint32_t io_port;      // kVmExitIo: I/O port
    uint32_t io_data;      // kVmExitIo: OUT value
    uint8_t  io_size;      // kVmExitIo: 1, 2, or 4 bytes; 0 = INS or OUTS at rip, for the caller to carry out
    uint8_t  io_is_in;     // kVmExitIo: 1 = IN, 0 = OUT
    uint8_t  insn_len;     // Io, Hlt, Cpuid, Msr, Vmmcall, Int: rip is behind this instruction already
    uint8_t  irq_ready;    // the guest can take an external interrupt with the next kVmRun
    uint64_t mmio_gpa;     // kVmExitMmio: faulting GPA; kVmExitInt: vector
    // Raw vendor details when reason == kVmExitVendor or for diagnostics
    uint64_t vendor_code;  // SVM exitcode / VT-x VM_EXIT_REASON / VM86 vector
    uint64_t vendor_info1; // SVM exitinfo1 / VT-x EXIT_QUALIFICATION / VM86 error_code
    uint64_t vendor_info2; // SVM exitinfo2 / VT-x GUEST_PHYSICAL_ADDRESS / VM86 linear_ip
};

// VmRun::event, as SVM and VT-x encode it
constexpr uint32_t kVmEventValid    = 1u << 31;
constexpr uint32_t kVmEventError    = 1u << 11; // event_error is pushed
constexpr uint32_t kVmEventIrq      = kVmEventValid | (0u << 8);
constexpr uint32_t kVmEventNmi      = kVmEventValid | (2u << 8);
constexpr uint32_t kVmEventFault    = kVmEventValid | (3u << 8);
constexpr uint32_t kVmEventSoftInt  = kVmEventValid | (4u << 8); // INT n reported by kVmExitInt

// VmRun::flags
constexpr uint32_t kVmRunGprs          = 1u << 0; // rax, rbx, rcx, rdx and rip go to the guest
constexpr uint32_t kVmRunIrqWindow     = 1u << 1; // exit with kVmExitIntr once irq_ready
constexpr uint32_t kVmRunTrapDpmiInts  = 1u << 2; // VM86: trap INT 1Ch/23h/24h to userspace (DPMI hooks active)
constexpr uint32_t kVmRunFastDpmiInt31 = 1u << 3; // VM86: emulate DPMI INT 31h AX=0900..0902 in-kernel
constexpr uint32_t kVmRunOutBuf        = 1u << 4; // batch fire-and-forget VGA/OPL OUTs in out_buf[0..out_count-1]
constexpr uint32_t kVmRunMmio          = 1u << 5; // decode simple MMIO (io_size != 0): stores advance RIP; loads await kVmRunMmioComplete
constexpr uint32_t kVmRunMmioComplete  = 1u << 6; // apply mmio_data to pending decoded MMIO load and advance RIP

// VmRun::exit_flags (out)
constexpr uint8_t kVmExitFlagOsxsave = 1u << 0; // guest CR4.OSXSAVE is set
constexpr uint8_t kVmExitFlagPause   = 1u << 1; // exit was PAUSE / PLE loop (yield)

struct VmOutEntry {
    uint16_t port;
    uint8_t  size;
    uint8_t  pad;
    uint32_t data;
};
constexpr uint32_t kVmOutBufMax = 32;

struct VmRun {
    uint32_t   flags;      // kVmRun*
    uint32_t   event;      // kVmEvent* | vector to deliver first; 0 = none
    uint32_t   event_error;
    uint32_t   limit_us;   // exit with kVmExitIntr after this time; 0 = only at host interrupts
    uint64_t   rax, rbx, rcx, rdx, rip; // out: always
    uint64_t   rflags;     // out
    VmExit     exit;       // out
    uint8_t    cr8;        // in/out: task priority (CR8[3:0] <-> LAPIC TPR[7:4])
    uint8_t    exit_flags; // out: kVmExitFlag*
    uint8_t    xcr0;       // out: live guest XCR0 low byte when kVmCapXsave is supported
    uint8_t    out_count;  // out: valid entries in out_buf[] (0..kVmOutBufMax)
    uint8_t    pad[4];
    uint64_t   mmio_data;  // out on decoded MMIO write; in with kVmRunMmioComplete on MMIO read
    VmOutEntry out_buf[kVmOutBufMax]; // out: trailing, kernel copies only out_count entries
};

inline bool vm_exit_writes(const VmExit& e) { return e.io_is_in == 0; } // kVmExitMmio
inline void vm_run_again(VmRun& r) { r.event = 0; } // after the kernel filled a page: the vCPU has the event

} // namespace abi::x86

#if defined(__x86_64__) || defined(__i386__)
namespace abi {

using x86::VmSeg;
using x86::VmRegs;
using x86::VmExit;
using x86::VmOutEntry;
using x86::VmRun;
using x86::kVmOutBufMax;
using x86::kVmEventValid;
using x86::kVmEventError;
using x86::kVmEventIrq;
using x86::kVmEventNmi;
using x86::kVmEventFault;
using x86::kVmEventSoftInt;
using x86::kVmRunGprs;
using x86::kVmRunIrqWindow;
using x86::kVmRunTrapDpmiInts;
using x86::kVmRunFastDpmiInt31;
using x86::kVmRunOutBuf;
using x86::kVmRunMmio;
using x86::kVmRunMmioComplete;
using x86::kVmExitFlagOsxsave;
using x86::kVmExitFlagPause;
using x86::vm_exit_writes;
using x86::vm_run_again;

} // namespace abi
#endif
