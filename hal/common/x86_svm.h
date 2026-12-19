// AMD SVM (AMD-V) VMCB, Nested Page Tables (NPT), and vCPU execution helper
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "abi/vm.h"
#include "hal/hal.h"

namespace hal::x86 {

struct SvmGuestRegs {
    uint64_t rbx, rcx, rdx, rsi, rdi, rbp;
    uint64_t r8, r9, r10, r11, r12, r13, r14, r15;
};

extern "C" void hal_svm_vmenter(uint64_t vmcb_pa, SvmGuestRegs* regs, uint64_t host_vmcb_pa);

struct __attribute__((packed)) SvmSegReg {
    uint16_t selector;
    uint16_t attrib;
    uint32_t limit;
    uint64_t base;
};

struct __attribute__((packed, aligned(4096))) SvmVmcb {
    // Control Area (0x000..0x3FF)
    uint32_t intercept_cr;       // 0x000
    uint32_t intercept_dr;       // 0x004
    uint32_t intercept_exc;      // 0x008
    uint32_t intercept_misc1;    // 0x00C
    uint32_t intercept_misc2;    // 0x010
    uint8_t  pad0[0x040 - 0x014];
    uint64_t iopm_base_pa;       // 0x040
    uint64_t msrpm_base_pa;      // 0x048
    uint64_t tsc_offset;         // 0x050
    uint32_t guest_asid;         // 0x058
    uint8_t  tlb_control;        // 0x05C
    uint8_t  pad1[3];
    uint64_t v_tpr_irq;          // 0x060
    uint64_t interrupt_shadow;   // 0x068
    uint64_t exitcode;           // 0x070
    uint64_t exitinfo1;          // 0x078
    uint64_t exitinfo2;          // 0x080
    uint64_t exitintinfo;        // 0x088
    uint64_t np_enable;          // 0x090
    uint8_t  pad2[0x0A8 - 0x098];
    uint64_t eventinj;           // 0x0A8
    uint64_t n_cr3;              // 0x0B0
    uint64_t lbr_virt_enable;    // 0x0B8
    uint32_t clean_bits;         // 0x0C0
    uint32_t pad3;
    uint64_t next_rip;           // 0x0C8
    uint8_t  pad4[0x400 - 0x0D0];

    // State Save Area (0x400..0xFFF)
    SvmSegReg es;                // 0x400
    SvmSegReg cs;                // 0x410
    SvmSegReg ss;                // 0x420
    SvmSegReg ds;                // 0x430
    SvmSegReg fs;                // 0x440
    SvmSegReg gs;                // 0x450
    SvmSegReg gdtr;              // 0x460
    SvmSegReg ldtr;              // 0x470
    SvmSegReg idtr;              // 0x480
    SvmSegReg tr;                // 0x490
    uint8_t   pad5[0x4CB - 0x4A0];
    uint8_t   cpl;               // 0x4CB
    uint32_t  pad6;
    uint64_t  efer;              // 0x4D0
    uint8_t   pad7[0x548 - 0x4D8];
    uint64_t  cr4;               // 0x548
    uint64_t  cr3;               // 0x550
    uint64_t  cr0;               // 0x558
    uint64_t  dr7;               // 0x560
    uint64_t  dr6;               // 0x568
    uint64_t  rflags;            // 0x570
    uint64_t  rip;               // 0x578
    uint8_t   pad8[0x5D8 - 0x580];
    uint64_t  rsp;               // 0x5D8
    uint8_t   pad9[0x5F8 - 0x5E0];
    uint64_t  rax;               // 0x5F8
    uint64_t  star;              // 0x600
    uint64_t  lstar;             // 0x608
    uint64_t  cstar;             // 0x610
    uint64_t  sfmask;            // 0x618
    uint64_t  kernel_gs_base;    // 0x620
    uint64_t  sysenter_cs;       // 0x628
    uint64_t  sysenter_esp;      // 0x630
    uint64_t  sysenter_eip;      // 0x638
    uint64_t  cr2;               // 0x640
    uint8_t   pad10[0x668 - 0x648];
    uint64_t  g_pat;             // 0x668
    uint8_t   pad11[0x1000 - 0x670];
};

static_assert(sizeof(SvmVmcb) == 4096, "VMCB must be 4 KiB");
static_assert(__builtin_offsetof(SvmVmcb, intercept_misc1) == 0x00C, "VMCB intercept_misc1 offset");
static_assert(__builtin_offsetof(SvmVmcb, guest_asid) == 0x058, "VMCB guest_asid offset");
static_assert(__builtin_offsetof(SvmVmcb, exitcode) == 0x070, "VMCB exitcode offset");
static_assert(__builtin_offsetof(SvmVmcb, np_enable) == 0x090, "VMCB np_enable offset");
static_assert(__builtin_offsetof(SvmVmcb, n_cr3) == 0x0B0, "VMCB n_cr3 offset");
static_assert(__builtin_offsetof(SvmVmcb, next_rip) == 0x0C8, "VMCB next_rip offset");
static_assert(__builtin_offsetof(SvmVmcb, cs) == 0x410, "VMCB cs offset");
static_assert(__builtin_offsetof(SvmVmcb, efer) == 0x4D0, "VMCB efer offset");
static_assert(__builtin_offsetof(SvmVmcb, cr0) == 0x558, "VMCB cr0 offset");
static_assert(__builtin_offsetof(SvmVmcb, rip) == 0x578, "VMCB rip offset");
static_assert(__builtin_offsetof(SvmVmcb, rsp) == 0x5D8, "VMCB rsp offset");
static_assert(__builtin_offsetof(SvmVmcb, rax) == 0x5F8, "VMCB rax offset");
static_assert(__builtin_offsetof(SvmVmcb, g_pat) == 0x668, "VMCB g_pat offset");

struct AmdSvm {
    static constexpr size_t   kMaxVms        = 8u;
    static constexpr uint32_t kMsrEfer       = 0xC0000080u;
    static constexpr uint32_t kMsrVmCr       = 0xC0010114u;
    static constexpr uint32_t kMsrVmHsavePa  = 0xC0010117u;
    static constexpr uint64_t kEferSvme      = 1ULL << 12;

    // Intercept misc1 bits (0x00C)
    static constexpr uint32_t kIntCpuid      = 1u << 18;
    static constexpr uint32_t kIntHlt        = 1u << 24;
    static constexpr uint32_t kIntIoio       = 1u << 27;
    static constexpr uint32_t kIntMsr        = 1u << 28;
    static constexpr uint32_t kIntShutdown   = 1u << 31;

    // Intercept misc2 bits (0x010)
    static constexpr uint32_t kIntVmrun      = 1u << 0;
    static constexpr uint32_t kIntVmmcall    = 1u << 1;

    // NPT page table bits (standard x86_64 4-level paging; NPT requires US=1)
    static constexpr uint64_t kNptP          = 1ULL << 0;
    static constexpr uint64_t kNptRw         = 1ULL << 1;
    static constexpr uint64_t kNptUs         = 1ULL << 2;
    static constexpr uint64_t kNptAddrMask   = 0x000FFFFFFFFFF000ULL;

    struct Vm {
        bool         used = false;
        uint32_t     asid = 0;
        uint64_t     vmcb_pa = 0;
        uint64_t     npt_root_pa = 0;
        int32_t      iommu_dom = -1;
        SvmGuestRegs regs{};
    };

    bool     available = false;
    bool     npt_available = false;
    uint32_t svm_rev = 0;
    uint32_t max_asid = 0;
    uint64_t iopm_pa = 0; // 12 KiB contiguous IOPM (all 1s = intercept all ports)
    Vm       vms[kMaxVms]{};

    PhysAddr (*alloc_page)() = nullptr;
    void (*free_page)(PhysAddr) = nullptr;

    static inline uint64_t rdmsr(uint32_t msr) {
        uint32_t lo = 0, hi = 0;
        asm volatile("rdmsr" : "=a"(lo), "=d"(hi) : "c"(msr));
        return (static_cast<uint64_t>(hi) << 32) | lo;
    }
    static inline void wrmsr(uint32_t msr, uint64_t v) {
        asm volatile("wrmsr" : : "c"(msr), "a"(static_cast<uint32_t>(v)), "d"(static_cast<uint32_t>(v >> 32)));
    }
    static inline void cpuid(uint32_t leaf, uint32_t& a, uint32_t& b, uint32_t& c, uint32_t& d) {
        asm volatile("cpuid" : "=a"(a), "=b"(b), "=c"(c), "=d"(d) : "a"(leaf), "c"(0u));
    }

    void init_cpu(uint64_t hsave_pa) {
        if (!available || !hsave_pa) return;
        wrmsr(kMsrEfer, rdmsr(kMsrEfer) | kEferSvme);
        wrmsr(kMsrVmHsavePa, hsave_pa);
    }

    void init(uint8_t* iopm_12k, uint64_t bsp_hsave_pa, PhysAddr (*alloc_fn)(), void (*free_fn)(PhysAddr)) {
        alloc_page = alloc_fn;
        free_page = free_fn;
        available = false;
        npt_available = false;
        svm_rev = 0;
        max_asid = 0;
        if (!iopm_12k || !bsp_hsave_pa) return;

        uint32_t a = 0, b = 0, c = 0, d = 0;
        cpuid(0x80000000u, a, b, c, d);
        if (a < 0x8000000Au) return;
        cpuid(0x80000001u, a, b, c, d);
        if ((c & (1u << 2)) == 0u) return; // CPUID Fn8000_0001_ECX[SVM]

        const uint64_t vm_cr = rdmsr(kMsrVmCr);
        if ((vm_cr & (1ULL << 4)) != 0ULL) return; // VM_CR.SVMDIS locked by BIOS

        cpuid(0x8000000Au, a, b, c, d);
        svm_rev = a & 0xFFu;
        max_asid = b;
        npt_available = (d & 1u) != 0u;
        if (max_asid < 2u || !npt_available) return;

        __builtin_memset(iopm_12k, 0xFF, 12288u); // intercept all I/O ports
        iopm_pa = reinterpret_cast<uintptr_t>(iopm_12k);
        available = true;
        init_cpu(bsp_hsave_pa);
    }

    int32_t create_vm() {
        if (!available || !alloc_page) return -1;
        for (size_t i = 0; i < kMaxVms; ++i) {
            if (vms[i].used) continue;
            const PhysAddr vmcb_pa = alloc_page();
            const PhysAddr npt_pa = alloc_page();
            if (!vmcb_pa || !npt_pa) {
                if (vmcb_pa && free_page) free_page(vmcb_pa);
                if (npt_pa && free_page) free_page(npt_pa);
                return -1;
            }
            auto* vmcb = reinterpret_cast<SvmVmcb*>(static_cast<uintptr_t>(vmcb_pa));
            __builtin_memset(vmcb, 0, sizeof(SvmVmcb));
            __builtin_memset(reinterpret_cast<void*>(static_cast<uintptr_t>(npt_pa)), 0, 4096u);

            // Control area: intercept HLT, IOIO, CPUID, SHUTDOWN, VMRUN, VMMCALL; enable NPT.
            vmcb->intercept_misc1 = kIntCpuid | kIntHlt | kIntIoio | kIntShutdown;
            vmcb->intercept_misc2 = kIntVmrun | kIntVmmcall;
            vmcb->iopm_base_pa = iopm_pa;
            vmcb->guest_asid = static_cast<uint32_t>(i + 1u);
            vmcb->tlb_control = 1u; // flush guest TLB on first VMRUN
            vmcb->np_enable = 1ULL;
            vmcb->n_cr3 = static_cast<uint64_t>(npt_pa);

            // Default guest state: clean 16-bit real mode at CS:IP = 0000:0000
            vmcb->cs = SvmSegReg{0x0000, 0x009B, 0x0000FFFFu, 0};
            vmcb->ds = SvmSegReg{0x0000, 0x0093, 0x0000FFFFu, 0};
            vmcb->es = SvmSegReg{0x0000, 0x0093, 0x0000FFFFu, 0};
            vmcb->ss = SvmSegReg{0x0000, 0x0093, 0x0000FFFFu, 0};
            vmcb->fs = SvmSegReg{0x0000, 0x0093, 0x0000FFFFu, 0};
            vmcb->gs = SvmSegReg{0x0000, 0x0093, 0x0000FFFFu, 0};
            vmcb->gdtr = SvmSegReg{0, 0, 0xFFFFu, 0};
            vmcb->idtr = SvmSegReg{0, 0, 0xFFFFu, 0};
            vmcb->ldtr = SvmSegReg{0, 0x0082, 0xFFFFu, 0};
            vmcb->tr   = SvmSegReg{0, 0x008B, 0xFFFFu, 0};
            vmcb->cr0 = 0x00000010ULL; // ET=1 (real mode)
            vmcb->efer = kEferSvme;    // AMD SVM requires EFER.SVME=1 in VMCB
            vmcb->rflags = 0x2ULL;
            vmcb->dr6 = 0xFFFF0FF0ULL;
            vmcb->dr7 = 0x00000400ULL;
            vmcb->g_pat = 0x0007040600070406ULL;

            vms[i] = Vm{true, static_cast<uint32_t>(i + 1u), static_cast<uint64_t>(vmcb_pa),
                        static_cast<uint64_t>(npt_pa), -1, {}};
            return static_cast<int32_t>(i + 1u);
        }
        return -1;
    }

    void free_npt_rec(uint64_t pa, int level) {
        if (!pa || !free_page) return;
        if (level > 1) {
            const auto* entries = reinterpret_cast<const uint64_t*>(static_cast<uintptr_t>(pa));
            for (size_t i = 0; i < 512u; ++i) {
                if (entries[i] & kNptP) free_npt_rec(entries[i] & kNptAddrMask, level - 1);
            }
        }
        free_page(static_cast<PhysAddr>(pa));
    }

    void destroy_vm(int32_t vm_id) {
        if (vm_id < 1 || static_cast<size_t>(vm_id) > kMaxVms) return;
        Vm& vm = vms[static_cast<size_t>(vm_id - 1)];
        if (!vm.used) return;
        if (vm.vmcb_pa && free_page) free_page(static_cast<PhysAddr>(vm.vmcb_pa));
        if (vm.npt_root_pa) free_npt_rec(vm.npt_root_pa, 4);
        vm = Vm{};
    }

    bool map_npt_page(int32_t vm_id, uint64_t gpa, uint64_t hpa, bool writable) {
        if (!available || !alloc_page || vm_id < 1 || static_cast<size_t>(vm_id) > kMaxVms) return false;
        Vm& vm = vms[static_cast<size_t>(vm_id - 1)];
        if (!vm.used || !vm.npt_root_pa) return false;

        uint64_t tbl = vm.npt_root_pa;
        for (int level = 4; level > 1; --level) {
            const uint32_t idx = static_cast<uint32_t>((gpa >> (12 + (level - 1) * 9)) & 511u);
            auto* entries = reinterpret_cast<uint64_t*>(static_cast<uintptr_t>(tbl));
            if ((entries[idx] & kNptP) == 0) {
                const PhysAddr next = alloc_page();
                if (!next) return false;
                __builtin_memset(reinterpret_cast<void*>(static_cast<uintptr_t>(next)), 0, 4096u);
                entries[idx] = (static_cast<uint64_t>(next) & kNptAddrMask) | kNptP | kNptRw | kNptUs;
            }
            tbl = entries[idx] & kNptAddrMask;
        }
        const uint32_t idx = static_cast<uint32_t>((gpa >> 12) & 511u);
        auto* leaf = reinterpret_cast<uint64_t*>(static_cast<uintptr_t>(tbl));
        leaf[idx] = (hpa & kNptAddrMask) | kNptP | kNptUs | (writable ? kNptRw : 0ULL);
        auto* vmcb = reinterpret_cast<SvmVmcb*>(static_cast<uintptr_t>(vm.vmcb_pa));
        vmcb->tlb_control = 1u;
        return true;
    }

    bool get_regs(int32_t vm_id, abi::VmRegs* out) const {
        if (!out || vm_id < 1 || static_cast<size_t>(vm_id) > kMaxVms) return false;
        const Vm& vm = vms[static_cast<size_t>(vm_id - 1)];
        if (!vm.used) return false;
        const auto* vmcb = reinterpret_cast<const SvmVmcb*>(static_cast<uintptr_t>(vm.vmcb_pa));
        out->rax = vmcb->rax; out->rbx = vm.regs.rbx; out->rcx = vm.regs.rcx; out->rdx = vm.regs.rdx;
        out->rsi = vm.regs.rsi; out->rdi = vm.regs.rdi; out->rbp = vm.regs.rbp; out->rsp = vmcb->rsp;
        out->r8  = vm.regs.r8;  out->r9  = vm.regs.r9;  out->r10 = vm.regs.r10; out->r11 = vm.regs.r11;
        out->r12 = vm.regs.r12; out->r13 = vm.regs.r13; out->r14 = vm.regs.r14; out->r15 = vm.regs.r15;
        out->rip = vmcb->rip; out->rflags = vmcb->rflags;
        out->cr0 = vmcb->cr0; out->cr3 = vmcb->cr3; out->cr4 = vmcb->cr4; out->efer = vmcb->efer;
        auto cp = [](const SvmSegReg& s) { return abi::VmSeg{s.selector, s.attrib, s.limit, s.base}; };
        out->cs = cp(vmcb->cs); out->ds = cp(vmcb->ds); out->es = cp(vmcb->es); out->ss = cp(vmcb->ss);
        return true;
    }

    bool set_regs(int32_t vm_id, const abi::VmRegs& in) {
        if (vm_id < 1 || static_cast<size_t>(vm_id) > kMaxVms) return false;
        Vm& vm = vms[static_cast<size_t>(vm_id - 1)];
        if (!vm.used) return false;
        auto* vmcb = reinterpret_cast<SvmVmcb*>(static_cast<uintptr_t>(vm.vmcb_pa));
        vmcb->rax = in.rax; vm.regs.rbx = in.rbx; vm.regs.rcx = in.rcx; vm.regs.rdx = in.rdx;
        vm.regs.rsi = in.rsi; vm.regs.rdi = in.rdi; vm.regs.rbp = in.rbp; vmcb->rsp = in.rsp;
        vm.regs.r8  = in.r8;  vm.regs.r9  = in.r9;  vm.regs.r10 = in.r10; vm.regs.r11 = in.r11;
        vm.regs.r12 = in.r12; vm.regs.r13 = in.r13; vm.regs.r14 = in.r14; vm.regs.r15 = in.r15;
        vmcb->rip = in.rip; vmcb->rflags = in.rflags | 2ULL;
        vmcb->cr0 = in.cr0; vmcb->cr3 = in.cr3; vmcb->cr4 = in.cr4;
        vmcb->efer = in.efer | kEferSvme;
        auto cp = [](const abi::VmSeg& s) { return SvmSegReg{s.selector, s.attrib, s.limit, s.base}; };
        vmcb->cs = cp(in.cs); vmcb->ds = cp(in.ds); vmcb->es = cp(in.es); vmcb->ss = cp(in.ss);
        return true;
    }

    bool run(int32_t vm_id, uint64_t host_vmcb_pa, abi::VmExit* out) {
        if (!available || !out || !host_vmcb_pa || vm_id < 1 || static_cast<size_t>(vm_id) > kMaxVms) return false;
        Vm& vm = vms[static_cast<size_t>(vm_id - 1)];
        if (!vm.used) return false;
        auto* vmcb = reinterpret_cast<SvmVmcb*>(static_cast<uintptr_t>(vm.vmcb_pa));
        vmcb->clean_bits = 0;

        hal_svm_vmenter(vm.vmcb_pa, &vm.regs, host_vmcb_pa);
        vmcb->tlb_control = 0;

        *out = abi::VmExit{};
        out->vendor_code = vmcb->exitcode;
        out->vendor_info1 = vmcb->exitinfo1;
        out->vendor_info2 = vmcb->exitinfo2;
        switch (vmcb->exitcode) {
        case 0x60ULL: // VMEXIT_INTR
            out->reason = abi::kVmExitIntr;
            break;
        case 0x72ULL: // VMEXIT_CPUID
            out->reason = abi::kVmExitCpuid;
            break;
        case 0x78ULL: // VMEXIT_HLT
            out->reason = abi::kVmExitHlt;
            break;
        case 0x7BULL: { // VMEXIT_IOIO
            out->reason = abi::kVmExitIo;
            const uint64_t info = vmcb->exitinfo1;
            out->io_is_in = static_cast<uint8_t>(info & 1u);
            out->io_size = (info & (1u << 6)) ? 4u : (info & (1u << 5)) ? 2u : 1u;
            out->io_port = static_cast<uint32_t>((info >> 16) & 0xFFFFu);
            out->io_data = static_cast<uint32_t>(vmcb->rax);
            if (vmcb->exitinfo2 != 0) vmcb->rip = vmcb->exitinfo2;
            break;
        }
        case 0x7CULL: // VMEXIT_MSR
            out->reason = abi::kVmExitMsr;
            out->mmio_gpa = vm.regs.rcx & 0xFFFFFFFFu;
            break;
        case 0x7FULL: // VMEXIT_SHUTDOWN
            out->reason = abi::kVmExitShutdown;
            break;
        case 0x81ULL: // VMEXIT_VMMCALL
            out->reason = abi::kVmExitVmmcall;
            break;
        case 0x400ULL: // VMEXIT_NPF
            out->reason = abi::kVmExitMmio;
            out->mmio_gpa = vmcb->exitinfo2;
            break;
        default:
            out->reason = abi::kVmExitVendor;
            break;
        }
        return true;
    }
};

} // namespace hal::x86
