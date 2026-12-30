// AMD SVM (AMD-V) VMCB, Nested Page Tables (NPT), and vCPU execution helper
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "abi/vm.h"
#include "hal/hal.h"
#include "hw/x86_regs.h"
#include "x86_lapic_virt.h"
#include "x86_nested.h"

namespace hal::x86 {

struct SvmGuestRegs {
    uint64_t rbx, rcx, rdx, rsi, rdi, rbp;
    uint64_t r8, r9, r10, r11, r12, r13, r14, r15;
};

extern "C" void hal_svm_vmenter(uint64_t vmcb_pa, SvmGuestRegs* regs);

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
    uint32_t intercept_misc3;    // 0x014
    uint8_t  pad0[0x03C - 0x018];
    uint16_t pause_filter_thresh;// 0x03C
    uint16_t pause_filter_count; // 0x03E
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
    uint8_t  guest_insn_len;     // 0x0D0 (Decode Assists: Number of Bytes Fetched)
    uint8_t  guest_insn_bytes[15]; // 0x0D1..0x0DF
    uint64_t avic_apic_bar;      // 0x0E0
    uint64_t pad4b;              // 0x0E8
    uint64_t avic_backing_page;  // 0x0F0
    uint64_t avic_logical_table; // 0x0F8
    uint64_t avic_physical_table;// 0x100
    uint8_t  pad4c[0x400 - 0x108];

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
static_assert(__builtin_offsetof(SvmVmcb, pause_filter_thresh) == 0x03C, "VMCB pause_filter_thresh offset");
static_assert(__builtin_offsetof(SvmVmcb, pause_filter_count) == 0x03E, "VMCB pause_filter_count offset");
static_assert(__builtin_offsetof(SvmVmcb, iopm_base_pa) == 0x040, "VMCB iopm_base_pa offset");
static_assert(__builtin_offsetof(SvmVmcb, guest_asid) == 0x058, "VMCB guest_asid offset");
static_assert(__builtin_offsetof(SvmVmcb, exitcode) == 0x070, "VMCB exitcode offset");
static_assert(__builtin_offsetof(SvmVmcb, np_enable) == 0x090, "VMCB np_enable offset");
static_assert(__builtin_offsetof(SvmVmcb, n_cr3) == 0x0B0, "VMCB n_cr3 offset");
static_assert(__builtin_offsetof(SvmVmcb, next_rip) == 0x0C8, "VMCB next_rip offset");
static_assert(__builtin_offsetof(SvmVmcb, guest_insn_len) == 0x0D0, "VMCB guest_insn_len offset");
static_assert(__builtin_offsetof(SvmVmcb, avic_apic_bar) == 0x0E0, "VMCB avic_apic_bar offset");
static_assert(__builtin_offsetof(SvmVmcb, avic_backing_page) == 0x0F0, "VMCB avic_backing_page offset");
static_assert(__builtin_offsetof(SvmVmcb, avic_logical_table) == 0x0F8, "VMCB avic_logical_table offset");
static_assert(__builtin_offsetof(SvmVmcb, avic_physical_table) == 0x100, "VMCB avic_physical_table offset");
static_assert(__builtin_offsetof(SvmVmcb, cs) == 0x410, "VMCB cs offset");
static_assert(__builtin_offsetof(SvmVmcb, efer) == 0x4D0, "VMCB efer offset");
static_assert(__builtin_offsetof(SvmVmcb, cr0) == 0x558, "VMCB cr0 offset");
static_assert(__builtin_offsetof(SvmVmcb, rip) == 0x578, "VMCB rip offset");
static_assert(__builtin_offsetof(SvmVmcb, rsp) == 0x5D8, "VMCB rsp offset");
static_assert(__builtin_offsetof(SvmVmcb, rax) == 0x5F8, "VMCB rax offset");
static_assert(__builtin_offsetof(SvmVmcb, g_pat) == 0x668, "VMCB g_pat offset");

struct AmdSvm {
    static constexpr uint32_t kMsrVmCr       = 0xC0010114u;
    static constexpr uint32_t kMsrVmHsavePa  = 0xC0010117u;
    static constexpr size_t   kIopmBytes     = 12288u;
    static constexpr size_t   kMsrpmBytes    = 8192u;

    // Intercept misc1 bits (0x00C)
    static constexpr uint32_t kIntIntr       = 1u << 0;
    static constexpr uint32_t kIntNmi        = 1u << 1;
    static constexpr uint32_t kIntVintr       = 1u << 4;
    static constexpr uint32_t kIntCr0SelWrite = 1u << 5;
    static constexpr uint32_t kIntRdpmc       = 1u << 15;
    static constexpr uint32_t kIntCpuid      = 1u << 18;
    static constexpr uint32_t kIntInvd       = 1u << 22;
    static constexpr uint32_t kIntPause      = 1u << 23;
    static constexpr uint32_t kIntHlt        = 1u << 24;
    static constexpr uint32_t kIntInvlpga    = 1u << 26;
    static constexpr uint32_t kIntIoio       = 1u << 27;
    static constexpr uint32_t kIntMsr        = 1u << 28;
    static constexpr uint32_t kIntFerrFreeze = 1u << 30;
    static constexpr uint32_t kIntShutdown   = 1u << 31;

    // Intercept misc2 bits (0x010): VMRUN, VMMCALL, VMLOAD, VMSAVE, STGI, CLGI, SKINIT; RDTSCP; WBINVD; MONITOR, both MWAITs, XSETBV
    static constexpr uint32_t kIntSvmInsns   = 0x7Fu;
    static constexpr uint32_t kIntRdtscp     = 1u << 7;
    static constexpr uint32_t kIntWbinvd     = 1u << 9;
    static constexpr uint32_t kIntMonitor    = 0xFu << 10;

    static constexpr uint32_t kIntWriteCr0   = 1u << 16;
    static constexpr uint32_t kIntWriteCr4   = 1u << 20;
    static constexpr uint32_t kIntDr0to3     = 0x000F000Fu; // reads and writes

    // v_tpr_irq (0x060)
    static constexpr uint64_t kVirq          = 1ULL << 8;
    static constexpr uint64_t kVirqIgnoreTpr = 1ULL << 20;
    static constexpr uint64_t kVintrMasking  = 1ULL << 24; // the host's IF masks host interrupts, not the guest's
    static constexpr uint64_t kAvicEnable    = 1ULL << 31;

    static constexpr uint8_t  kFlushAll           = 1u; // tlb_control: flush entire TLB
    static constexpr uint8_t  kFlushAsid          = 3u; // tlb_control: flush this guest's ASID (global + non-global + NPT)
    static constexpr uint8_t  kFlushAsidNonGlobal = 7u; // tlb_control: flush this guest's non-global TLB entries only

    // VMCB clean bits (0x0C0): 1 = hardware may keep cached copy, 0 = reload from VMCB
    static constexpr uint32_t kCleanI         = 1u << 0;
    static constexpr uint32_t kCleanIopm      = 1u << 1;
    static constexpr uint32_t kCleanAsid      = 1u << 2;
    static constexpr uint32_t kCleanTpr       = 1u << 3;
    static constexpr uint32_t kCleanNp        = 1u << 4;
    static constexpr uint32_t kCleanCrx       = 1u << 5;
    static constexpr uint32_t kCleanDrx       = 1u << 6;
    static constexpr uint32_t kCleanDt        = 1u << 7;
    static constexpr uint32_t kCleanSeg       = 1u << 8;
    static constexpr uint32_t kCleanCr2       = 1u << 9;
    static constexpr uint32_t kCleanLbr       = 1u << 10;
    static constexpr uint32_t kCleanAvic      = 1u << 11;
    static constexpr uint32_t kCleanSupported = 0x7FFu;

    static constexpr uint64_t kCr0Nw          = 1ULL << 29;
    static constexpr uint64_t kCr0Cd          = 1ULL << 30;
    static constexpr uint64_t kEventMask      = 0x80000FFFu;
    static constexpr uint32_t kMaxInternalExits = 16u;

    static constexpr uint64_t kShadow        = 1u; // interrupt_shadow: after STI and MOV SS
    static constexpr uint64_t kIoString      = 1u << 2;

    enum ExitCode : uint64_t {
        kExitWriteCr0 = 0x10, kExitWriteCr4 = 0x14,
        kExitReadDr0 = 0x20, kExitWriteDr0 = 0x30, kExitDr3 = 0x33, kExitExc0 = 0x40, kExitExcEnd = 0x60,
        kExitIntr = 0x60, kExitNmi = 0x61, kExitVintr = 0x64, kExitCr0SelWrite = 0x65, kExitRdpmc = 0x6F, kExitCpuid = 0x72, kExitInvd = 0x76, kExitPause = 0x77,
        kExitHlt = 0x78, kExitInvlpga = 0x7A, kExitIoio = 0x7B, kExitMsr = 0x7C, kExitFerrFreeze = 0x7E, kExitShutdown = 0x7F, kExitVmrun = 0x80,
        kExitVmmcall = 0x81, kExitSkinit = 0x86, kExitRdtscp = 0x87, kExitWbinvd = 0x89, kExitMonitor = 0x8A, kExitXsetbv = 0x8D, kExitNpf = 0x400,
        kExitAvicIncompleteIpi = 0x401, kExitAvicUnaccelerated = 0x402,
    };

    // NPT page table bits (standard x86_64 4-level paging; NPT requires US=1)
    static constexpr uint64_t kNptP          = 1ULL << 0;
    static constexpr uint64_t kNptRw         = 1ULL << 1;
    static constexpr uint64_t kNptUs         = 1ULL << 2;
    static constexpr uint64_t kNptA          = 1ULL << 5;
    static constexpr uint64_t kNptD          = 1ULL << 6;
    static constexpr uint64_t kNptLarge      = 1ULL << 7;
    static constexpr uint64_t kNptAddrMask   = 0x000FFFFFFFFFF000ULL;

    struct Vcpu;

    // Each in a page of its own
    struct Vm : hal::Vm {
        uint64_t npt_root_pa = 0;
        uint64_t avic_logical_pa = 0;
        uint64_t avic_physical_pa = 0;
        int32_t  iommu_dom = -1;
        uint32_t map_changes = 0; // of the nested page tables, which may leave stale entries in the TLBs
        mutable volatile uint32_t npt_lock = 0;
        Vm*      next = nullptr;
        Vcpu*    vcpus = nullptr;
        VirtIrqChip irqchip{};
    };

    struct Vcpu : hal::Vcpu {
        Vm*          vm = nullptr;
        Vcpu*        next = nullptr;
        uint64_t     vmcb_pa = 0;
        uint64_t     fpu_pa = 0;           // guest FPU state, as in TaskContext
        uint64_t     avic_backing_pa = 0;  // AMD AVIC 4 KiB backing page (when AVIC + irqchip)
        uint64_t     guest_xcr0 = 1ULL;    // guest XCR0 (bit 0 = x87 always set)
        uint64_t     fpu_mask = 0x3ULL;    // union of XCR0 features touched by this vCPU
        uint32_t     cpu = ~0u;            // whose ASID the VMCB has
        uint32_t     map_changes = 0;      // that this ASID knows
        uint64_t     asid_round = 0;
        uint32_t     dirty = kCleanSupported; // VMCB clean_bits groups modified by software
        bool         flush_tlb = false;    // guest CR3 changed via set_regs()
        bool         flush_tlb_global = false; // guest paging mode (CR0/CR4/EFER) changed via set_regs()
        bool         uses_dr = false;      // the guest has touched DR0-DR3
        bool         uses_tsc_aux = false; // the guest has executed RDTSCP and needs hardware IA32_TSC_AUX switched
        uint64_t     tsc_aux = 0;          // guest IA32_TSC_AUX when RDTSCP is passed through
        uint64_t     pending = 0;          // event whose delivery an exit interrupted, as for EVENTINJ
        bool         pending_nmi = false;  // queued NMI deferred until v.pending == 0
        uint64_t     mmio_cached_rip = 0;  // RIP of last mmio_write_info(..., advance=false) decode
        uint8_t      mmio_cached_len = 0;  // instruction length cached for single-decode ioeventfd advance
        PendingMmio  pending_mmio{};       // pending decoded MMIO load awaiting kVmRunMmioComplete
        uint64_t     dr[4]{};
        SvmGuestRegs regs{};
        VirtLapic    lapic{};
    };
    static_assert(sizeof(Vm) <= 4096u, "AmdSvm::Vm must fit in a 4 KiB page");
    static_assert(sizeof(Vcpu) <= 4096u, "AmdSvm::Vcpu must fit in a 4 KiB page");

    // The ASIDs of a CPU tag the TLB entries of its guests. When all are used up, a new round starts with an empty TLB.
    struct CpuAsids {
        uint64_t round;
        uint32_t next;
    };

    bool     available = false;
    bool     npt_available = false;
    bool     next_rip = false;
    bool     vmcb_clean = false;
    bool     flush_by_asid = false;
    bool     decode_assists = false;
    bool     pause_filter = false;
    bool     pause_filter_thresh = false;
    bool     rdtscp_available = false;
    bool     large_1g = false;
    bool     avic_available = false;
    uint32_t svm_rev = 0;
    uint32_t max_asid = 0;
    uint64_t host_xsave_mask = 0ULL;
    uint64_t allowed_cr4 = 0x7FFULL;
    uint64_t iopm_pa = 0;  // I/O permission map, all ports intercepted
    uint64_t msrpm_pa = 0; // MSR permission map: only what VMLOAD and the VMCB switch is the guest's
    uintptr_t phys_base = 0;
    Vm*      vms = nullptr;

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
    static inline void write_xcr0(uint64_t v) {
        asm volatile("xsetbv" : : "c"(0u), "a"(static_cast<uint32_t>(v)), "d"(static_cast<uint32_t>(v >> 32)) : "memory");
    }

    static constexpr bool is_canonical(uint64_t addr) {
        const uint64_t top = addr >> 47;
        return top == 0 || top == 0x1FFFFULL;
    }

    void init_cpu(uint64_t hsave_pa) {
        if (!available || !hsave_pa) return;
        wrmsr(hw::kMsrEfer, rdmsr(hw::kMsrEfer) | hw::kEferSvme);
        wrmsr(kMsrVmHsavePa, hsave_pa);
    }

    static void leave_cpu() {
        const uint64_t efer = rdmsr(hw::kMsrEfer);
        if ((efer & hw::kEferSvme) == 0ULL) return;
        asm volatile("stgi" ::: "memory");
        wrmsr(hw::kMsrEfer, efer & ~hw::kEferSvme);
    }

    // Force fresh ASID allocation and full VMCB reload on every live vCPU across S3/S4 sleep/resume.
    void reset_vcpus_after_sleep() {
        for (Vm* vm = vms; vm; vm = vm->next) {
            for (Vcpu* v = vm->vcpus; v; v = v->next) {
                v->cpu = ~0u;
                v->asid_round = 0;
                v->dirty = kCleanSupported;
                v->flush_tlb = true;
                v->flush_tlb_global = true;
            }
        }
    }

    static void pass_msr(uint8_t* msrpm, uint32_t msr) {
        const uint32_t at = (msr >= 0xC0000000u ? 0x2000u : 0u) + (msr & 0x1FFFu);
        msrpm[at / 4u] &= static_cast<uint8_t>(~(3u << (at % 4u * 2u)));
    }
    static void pass_msr_read(uint8_t* msrpm, uint32_t msr) {
        const uint32_t at = (msr >= 0xC0000000u ? 0x2000u : 0u) + (msr & 0x1FFFu);
        msrpm[at / 4u] &= static_cast<uint8_t>(~(1u << (at % 4u * 2u)));
    }

    // iopm and msrpm: physically contiguous, kIopmBytes and kMsrpmBytes
    void init(uint8_t* iopm, uint8_t* msrpm, uint64_t bsp_hsave_pa, PhysAddr (*alloc_fn)(), void (*free_fn)(PhysAddr), uintptr_t phys_map = 0, uint64_t xsave_mask = 0ULL) {
        phys_base = phys_map;
        alloc_page = alloc_fn;
        free_page = free_fn;
        host_xsave_mask = xsave_mask;
        available = false;
        npt_available = false;
        large_1g = false;
        avic_available = false;
        svm_rev = 0;
        max_asid = 0;
        vms = nullptr;
        if (!iopm || !msrpm || !bsp_hsave_pa) return;

        uint32_t a = 0, b = 0, c = 0, d = 0;
        cpuid(0x80000000u, a, b, c, d);
        if (a < 0x8000000Au) return;
        cpuid(0x80000001u, a, b, c, d);
        if ((c & (1u << 2)) == 0u) return; // CPUID Fn8000_0001_ECX[SVM]
        large_1g = (d & (1u << 26)) != 0u;
        rdtscp_available = (d & (1u << 27)) != 0u;

        const uint64_t vm_cr = rdmsr(kMsrVmCr);
        if ((vm_cr & (1ULL << 4)) != 0ULL) return; // VM_CR.SVMDIS locked by BIOS

        cpuid(0x8000000Au, a, b, c, d);
        svm_rev = a & 0xFFu;
        max_asid = b;
        npt_available = (d & 1u) != 0u;
        next_rip = (d & (1u << 3)) != 0u;
        vmcb_clean = (d & (1u << 5)) != 0u;
        flush_by_asid = (d & (1u << 6)) != 0u;
        decode_assists = (d & (1u << 7)) != 0u;
        pause_filter = (d & (1u << 10)) != 0u;
        pause_filter_thresh = (d & (1u << 12)) != 0u;
        avic_available = (d & (1u << 13)) != 0u;
        if (max_asid < 2u || !npt_available) return;

        allowed_cr4 = 0x7FFULL; // VME..OSXMMEXCPT (standard on all x86-64 SVM CPUs; VMXE stays disallowed)
        if (host_xsave_mask != 0ULL) allowed_cr4 |= hw::kCr4Osxsave;
        cpuid(0u, a, b, c, d);
        const uint32_t max_std = a;
        if (max_std >= 1u) {
            cpuid(1u, a, b, c, d);
            if (c & (1u << 17)) allowed_cr4 |= hw::kCr4Pcide;
        }
        if (max_std >= 7u) {
            cpuid(7u, a, b, c, d);
            if (b & (1u << 0)) allowed_cr4 |= hw::kCr4Fsgsbase;
            if (b & (1u << 7)) allowed_cr4 |= hw::kCr4Smep;
            if (b & (1u << 20)) allowed_cr4 |= hw::kCr4Smap;
            if (c & (1u << 2)) allowed_cr4 |= hw::kCr4Umip;
        }

        memset(iopm, 0xFF, kIopmBytes);
        memset(msrpm, 0xFF, kMsrpmBytes);
        const uint32_t passed[] = {hw::kMsrSysenterCs, hw::kMsrSysenterEsp, hw::kMsrSysenterEip, hw::kMsrPat, hw::kMsrStar, hw::kMsrLstar,
                                   hw::kMsrCstar, hw::kMsrSfmask, hw::kMsrFsBase, hw::kMsrGsBase, hw::kMsrKernelGsBase};
        for (const uint32_t msr : passed) {
            pass_msr(msrpm, msr);
        }
        pass_msr_read(msrpm, hw::kMsrTsc);
        iopm_pa = reinterpret_cast<uintptr_t>(iopm);
        msrpm_pa = reinterpret_cast<uintptr_t>(msrpm);
        available = true;
        init_cpu(bsp_hsave_pa);
    }

    template <class T> T* at(uint64_t pa) const { return reinterpret_cast<T*>(phys_base + static_cast<uintptr_t>(pa)); }
    template <class T> uint64_t phys(const T* p) const { return reinterpret_cast<uintptr_t>(p) - phys_base; }

    Vm* create_vm() {
        if (!available || !alloc_page) return nullptr;
        const PhysAddr pas[] = {alloc_page(), alloc_page()};
        if (!pas[0] || !pas[1]) {
            for (const PhysAddr pa : pas) if (pa) free_page(pa);
            return nullptr;
        }
        Vm* vm = at<Vm>(pas[0]);
        *vm = Vm{};
        vm->npt_root_pa = pas[1];
        memset(at<void>(pas[1]), 0, 4096u);
        vm->next = vms;
        vms = vm;
        return vm;
    }

    Vcpu* create_vcpu(Vm& vm) {
        const PhysAddr pas[] = {alloc_page(), alloc_page(), alloc_page()};
        if (!pas[0] || !pas[1] || !pas[2]) {
            for (const PhysAddr pa : pas) if (pa) free_page(pa);
            return nullptr;
        }
        auto* vmcb = at<SvmVmcb>(pas[1]);
        memset(vmcb, 0, sizeof(SvmVmcb));

        vmcb->intercept_cr = kIntWriteCr4;
        vmcb->intercept_dr = kIntDr0to3;
        // Delivery of #AC and #DB can loop in the CPU forever; a machine check is the host's.
        vmcb->intercept_exc = (1u << hw::kVecDb) | (1u << hw::kVecAc) | (1u << hw::kVecMc);
        vmcb->intercept_misc1 = kIntIntr | kIntNmi | kIntRdpmc | kIntCr0SelWrite | kIntCpuid | kIntInvd | kIntHlt | kIntInvlpga | kIntIoio | kIntMsr | kIntFerrFreeze | kIntShutdown;
        vmcb->intercept_misc2 = kIntSvmInsns | kIntRdtscp | kIntWbinvd | kIntMonitor;
        if (pause_filter) {
            vmcb->pause_filter_count = 3000u;
            if (pause_filter_thresh) vmcb->pause_filter_thresh = 4096u;
        }
        vmcb->v_tpr_irq = kVintrMasking;
        vmcb->msrpm_base_pa = msrpm_pa;
        vmcb->iopm_base_pa = iopm_pa;
        vmcb->np_enable = 1ULL;
        vmcb->n_cr3 = vm.npt_root_pa;

        // Default guest state: clean 16-bit real mode at CS:IP = 0000:0000
        vmcb->cs = SvmSegReg{0x0000, hw::kSegCode16, 0x0000FFFFu, 0};
        vmcb->ds = SvmSegReg{0x0000, hw::kSegData16, 0x0000FFFFu, 0};
        vmcb->es = SvmSegReg{0x0000, hw::kSegData16, 0x0000FFFFu, 0};
        vmcb->ss = SvmSegReg{0x0000, hw::kSegData16, 0x0000FFFFu, 0};
        vmcb->fs = SvmSegReg{0x0000, hw::kSegData16, 0x0000FFFFu, 0};
        vmcb->gs = SvmSegReg{0x0000, hw::kSegData16, 0x0000FFFFu, 0};
        vmcb->gdtr = SvmSegReg{0, 0, 0xFFFFu, 0};
        vmcb->idtr = SvmSegReg{0, 0, 0xFFFFu, 0};
        vmcb->ldtr = SvmSegReg{0, hw::kSegLdt, 0xFFFFu, 0};
        vmcb->tr   = SvmSegReg{0, hw::kSegTss32, 0xFFFFu, 0};
        vmcb->cr0 = hw::kCr0Et; // real mode
        vmcb->efer = hw::kEferSvme;    // AMD SVM requires EFER.SVME=1 in VMCB
        vmcb->rflags = hw::kEflagsFixed;
        vmcb->dr6 = 0xFFFF0FF0ULL;
        vmcb->dr7 = 0x00000400ULL;
        vmcb->g_pat = 0x0007040600070406ULL;

        Vcpu* v = at<Vcpu>(pas[0]);
        *v = Vcpu{};
        v->vm = &vm;
        v->vmcb_pa = pas[1];
        v->fpu_pa = pas[2];
        vm.irqchip.add_vcpu(v->lapic);
        if (vm.irqchip.enabled && avic_available && vm.avic_logical_pa && vm.avic_physical_pa) {
            wire_avic_vcpu(vm, *v);
        }
        v->next = vm.vcpus;
        return vm.vcpus = v;
    }

    void wire_avic_vcpu(Vm& vm, Vcpu& v) {
        if (!alloc_page || !vm.avic_logical_pa || !vm.avic_physical_pa) return;
        if (!v.avic_backing_pa) {
            v.avic_backing_pa = alloc_page();
            if (!v.avic_backing_pa) return;
            memset(at<void>(v.avic_backing_pa), 0, 4096u);
        }
        auto* vmcb = at<SvmVmcb>(v.vmcb_pa);
        vmcb->avic_apic_bar = hw::kLapicBase;
        vmcb->avic_backing_page = v.avic_backing_pa;
        vmcb->avic_logical_table = vm.avic_logical_pa;
        vmcb->avic_physical_table = vm.avic_physical_pa | (VirtIrqChip::kMaxVcpus - 1u);
        v.dirty |= kCleanSupported;
    }

    bool enable_irqchip(Vm& vm, uint64_t tsc_hz, uint64_t timer_hz, uint64_t (*now_fn)(), void (*kick_fn)(uint32_t), uint64_t bus_hz = 0) {
        vm.irqchip.enable(tsc_hz, timer_hz, now_fn, kick_fn, bus_hz);
        if (avic_available && alloc_page && !vm.avic_logical_pa) {
            const PhysAddr log_pa = alloc_page();
            const PhysAddr phy_pa = log_pa ? alloc_page() : 0;
            if (log_pa && phy_pa) {
                memset(at<void>(log_pa), 0, 4096u);
                memset(at<void>(phy_pa), 0, 4096u);
                vm.avic_logical_pa = log_pa;
                vm.avic_physical_pa = phy_pa;
                for (Vcpu* v = vm.vcpus; v; v = v->next) wire_avic_vcpu(vm, *v);
            } else {
                if (log_pa) free_page(log_pa);
                if (phy_pa) free_page(phy_pa);
            }
        }
        return true;
    }

    void free_npt_rec(uint64_t pa, int level) {
        if (level > 1) {
            const auto* entries = at<const uint64_t>(pa);
            for (size_t i = 0; i < 512u; ++i) {
                if ((entries[i] & (kNptP | kNptLarge)) == kNptP) free_npt_rec(entries[i] & kNptAddrMask, level - 1);
            }
        }
        free_page(static_cast<PhysAddr>(pa));
    }

    void destroy_vm(Vm& vm) {
        for (Vm** pp = &vms; *pp; pp = &(*pp)->next) {
            if (*pp == &vm) {
                *pp = vm.next;
                break;
            }
        }
        for (Vcpu *v = vm.vcpus, *next; v; v = next) {
            next = v->next;
            if (v->avic_backing_pa) free_page(v->avic_backing_pa);
            const uint64_t pas[] = {v->vmcb_pa, v->fpu_pa, phys(v)};
            for (const uint64_t pa : pas) free_page(pa);
        }
        if (vm.avic_logical_pa) free_page(vm.avic_logical_pa);
        if (vm.avic_physical_pa) free_page(vm.avic_physical_pa);
        free_npt_rec(vm.npt_root_pa, 4);
        free_page(phys(&vm));
    }

    static void lock_npt(const Vm& vm) {
        while (__atomic_exchange_n(&vm.npt_lock, 1u, __ATOMIC_ACQUIRE) != 0u) asm volatile("pause");
    }
    static void unlock_npt(const Vm& vm) {
        __atomic_store_n(&vm.npt_lock, 0u, __ATOMIC_RELEASE);
    }

    bool map(Vm& vm, uint64_t gpa, uint64_t hpa, size_t pages, bool writable, bool zap_on_oom = false) {
        const uint64_t leaf = kNptP | kNptUs | kNptA | (writable ? (kNptRw | kNptD) : 0ULL);
        bool stale = false;
        lock_npt(vm);
        const bool ok = map_nested(*this, vm.npt_root_pa,
                                   {.table = kNptP | kNptRw | kNptUs | kNptA, .leaf = leaf, .large = kNptLarge,
                                    .address = kNptAddrMask, .large_1g = large_1g},
                                   gpa, hpa, pages, stale, zap_on_oom);
        unlock_npt(vm);
        if (stale) __atomic_fetch_add(&vm.map_changes, 1u, __ATOMIC_SEQ_CST);
        return ok;
    }

    bool get_regs(const Vcpu& v, abi::VmRegs* out) const {
        const auto* vmcb = at<const SvmVmcb>(v.vmcb_pa);
        out->rax = vmcb->rax; out->rbx = v.regs.rbx; out->rcx = v.regs.rcx; out->rdx = v.regs.rdx;
        out->rsi = v.regs.rsi; out->rdi = v.regs.rdi; out->rbp = v.regs.rbp; out->rsp = vmcb->rsp;
        out->r8  = v.regs.r8;  out->r9  = v.regs.r9;  out->r10 = v.regs.r10; out->r11 = v.regs.r11;
        out->r12 = v.regs.r12; out->r13 = v.regs.r13; out->r14 = v.regs.r14; out->r15 = v.regs.r15;
        out->rip = vmcb->rip; out->rflags = vmcb->rflags;
        out->cr0 = vmcb->cr0; out->cr3 = vmcb->cr3; out->cr4 = vmcb->cr4; out->efer = vmcb->efer & ~hw::kEferSvme;
        auto cp = [](const SvmSegReg& s) { return abi::VmSeg{s.selector, s.attrib, s.limit, s.base}; };
        out->cs = cp(vmcb->cs); out->ds = cp(vmcb->ds); out->es = cp(vmcb->es); out->ss = cp(vmcb->ss);
        out->fs = cp(vmcb->fs); out->gs = cp(vmcb->gs); out->ldtr = cp(vmcb->ldtr); out->tr = cp(vmcb->tr);
        out->gdtr = cp(vmcb->gdtr); out->idtr = cp(vmcb->idtr);
        out->ss.attrib = static_cast<uint16_t>((out->ss.attrib & ~0x60u) | static_cast<uint32_t>(vmcb->cpl) << 5); // SYSRET leaves the old level in it
        return true;
    }

    bool set_regs(Vcpu& v, const abi::VmRegs& in) {
        // Validate guest state per AMD APM Vol 2, 15.5 before touching VMCB / VMLOAD fields.
        if (!is_canonical(in.cs.base) || !is_canonical(in.ds.base) || !is_canonical(in.es.base) || !is_canonical(in.ss.base) ||
            !is_canonical(in.fs.base) || !is_canonical(in.gs.base) || !is_canonical(in.ldtr.base) || !is_canonical(in.tr.base) ||
            !is_canonical(in.gdtr.base) || !is_canonical(in.idtr.base)) return false;
        const uint64_t new_cr0 = in.cr0 & ~(kCr0Cd | kCr0Nw);
        const uint64_t new_cr4 = host_xsave_mask ? in.cr4 : (in.cr4 & ~hw::kCr4Osxsave);
        constexpr uint64_t kAllowedEfer = hw::kEferSce | hw::kEferLme | hw::kEferLma | hw::kEferNxe;
        if ((new_cr0 >> 32) != 0 || (new_cr4 & ~allowed_cr4) != 0 || (in.efer & ~kAllowedEfer) != 0) return false;
        if ((new_cr0 & hw::kCr0Pg) && !(new_cr0 & hw::kCr0Pe)) return false;
        const bool paged = (new_cr0 & hw::kCr0Pg) != 0;
        if (paged && (in.efer & hw::kEferLme)) {
            if (!(new_cr4 & hw::kCr4Pae)) return false;
            if ((in.cs.attrib & (hw::kSegLong | hw::kSegDefault32)) == (hw::kSegLong | hw::kSegDefault32)) return false;
        }
        const uint64_t new_efer = (paged && (in.efer & hw::kEferLme) ? (in.efer | hw::kEferLma) : (in.efer & ~hw::kEferLma)) | hw::kEferSvme;
        if ((new_cr4 & hw::kCr4Pcide) && !(new_efer & hw::kEferLma)) return false;
        if ((new_efer & hw::kEferLma) && (!is_canonical(in.rip) || (in.cr3 >> 52) != 0)) return false;

        auto* vmcb = at<SvmVmcb>(v.vmcb_pa);
        const bool mode_changed =
            ((vmcb->cr0 ^ new_cr0) & (hw::kCr0Pg | hw::kCr0Wp)) != 0 ||
            ((vmcb->cr4 ^ new_cr4) & (hw::kCr4Pse | hw::kCr4Pae | hw::kCr4Pge | hw::kCr4Pcide | hw::kCr4Smep | hw::kCr4Smap)) != 0 ||
            ((vmcb->efer ^ new_efer) & (hw::kEferLma | hw::kEferNxe)) != 0;
        if (mode_changed) {
            v.flush_tlb = true;
            v.flush_tlb_global = true;
        } else if (vmcb->cr3 != in.cr3) {
            v.flush_tlb = true;
        }
        const bool crx_changed = vmcb->cr0 != new_cr0 || vmcb->cr3 != in.cr3 || vmcb->cr4 != new_cr4 || vmcb->efer != new_efer;
        auto seg_eq = [](const SvmSegReg& a, const abi::VmSeg& b) {
            return a.selector == b.selector && a.attrib == b.attrib && a.limit == b.limit && a.base == b.base;
        };
        const bool dt_changed = !seg_eq(vmcb->gdtr, in.gdtr) || !seg_eq(vmcb->idtr, in.idtr);
        const uint8_t new_cpl = !(new_cr0 & hw::kCr0Pe) ? 0u : (in.rflags & hw::kEflagsVm) ? 3u : static_cast<uint8_t>((in.ss.attrib >> 5) & 3u);
        const bool seg_changed = !seg_eq(vmcb->cs, in.cs) || !seg_eq(vmcb->ds, in.ds) || !seg_eq(vmcb->es, in.es) || !seg_eq(vmcb->ss, in.ss) || vmcb->cpl != new_cpl;

        vmcb->rax = in.rax; v.regs.rbx = in.rbx; v.regs.rcx = in.rcx; v.regs.rdx = in.rdx;
        v.regs.rsi = in.rsi; v.regs.rdi = in.rdi; v.regs.rbp = in.rbp; vmcb->rsp = in.rsp;
        v.regs.r8  = in.r8;  v.regs.r9  = in.r9;  v.regs.r10 = in.r10; v.regs.r11 = in.r11;
        v.regs.r12 = in.r12; v.regs.r13 = in.r13; v.regs.r14 = in.r14; v.regs.r15 = in.r15;
        vmcb->rip = in.rip; vmcb->rflags = in.rflags | hw::kEflagsFixed;
        vmcb->cr0 = new_cr0; vmcb->cr3 = in.cr3; vmcb->cr4 = new_cr4;
        vmcb->efer = new_efer;
        auto cp = [](const abi::VmSeg& s) { return SvmSegReg{s.selector, s.attrib, s.limit, s.base}; };
        vmcb->cs = cp(in.cs); vmcb->ds = cp(in.ds); vmcb->es = cp(in.es); vmcb->ss = cp(in.ss);
        vmcb->fs = cp(in.fs); vmcb->gs = cp(in.gs); vmcb->ldtr = cp(in.ldtr); vmcb->tr = cp(in.tr);
        vmcb->gdtr = cp(in.gdtr); vmcb->idtr = cp(in.idtr);
        vmcb->cpl = new_cpl;
        vmcb->interrupt_shadow = 0;
        v.pending = 0;
        v.pending_nmi = false;
        v.mmio_cached_len = 0;
        v.pending_mmio.valid = false;
        if (crx_changed) v.dirty |= kCleanCrx;
        if (dt_changed) v.dirty |= kCleanDt;
        if (seg_changed) v.dirty |= kCleanSeg;
        return true;
    }

    // Moves the guest behind the instruction that caused the exit, which ends the shadow of an STI before it.
    static constexpr uint64_t kStep = abi::kVmEventFault | hw::kVecDb;
    uint8_t finish_insn(Vcpu& v, SvmVmcb* vmcb, uint32_t bytes) const {
        const bool have_next = next_rip && vmcb->next_rip > vmcb->rip && (vmcb->next_rip - vmcb->rip) <= 15u;
        return skip_to(v, vmcb, have_next ? vmcb->next_rip : vmcb->rip + bytes);
    }
    // Behind an instruction that was intercepted, after which the CPU does not trap for a guest that single-steps
    static uint8_t skip_to(Vcpu& v, SvmVmcb* vmcb, uint64_t rip) {
        const uint8_t len = static_cast<uint8_t>(rip - vmcb->rip);
        vmcb->rip = rip;
        vmcb->interrupt_shadow &= ~kShadow;
        if (vmcb->rflags & hw::kEflagsRf) vmcb->rflags &= ~hw::kEflagsRf;
        if (vmcb->rflags & hw::kEflagsTf) v.pending = kStep, vmcb->dr6 |= hw::kDr6Bs, v.dirty |= kCleanDrx;
        return len;
    }

    static void load_dr(const uint64_t* v) { asm volatile("mov %0, %%dr0; mov %1, %%dr1; mov %2, %%dr2; mov %3, %%dr3" : : "r"(v[0]), "r"(v[1]), "r"(v[2]), "r"(v[3])); }
    static void save_dr(uint64_t* v) { asm volatile("mov %%dr0, %0; mov %%dr1, %1; mov %%dr2, %2; mov %%dr3, %3" : "=r"(v[0]), "=r"(v[1]), "=r"(v[2]), "=r"(v[3])); }
    static uint64_t read_dr7() {
        uint64_t v = 0;
        asm volatile("mov %%dr7, %0" : "=r"(v));
        return v;
    }
    static void write_dr7(uint64_t v) { asm volatile("mov %0, %%dr7" : : "r"(v)); }

    // Runs the guest up to an exit for the caller. Host interrupts stay pending until the host enables them.
    bool run(Vcpu& v, uint32_t cpu, CpuAsids& asids, uint64_t host_vmcb_pa, bool& host_saved, bool& host_fresh,
             uint64_t host_fs_base, uint64_t host_kgs_base, bool has_fsgsbase, abi::VmRun* io,
             uint64_t tsc_offset = 0, uint64_t* hw_xcr0 = nullptr) {
        auto* vmcb = at<SvmVmcb>(v.vmcb_pa);
        v.mmio_cached_len = 0;
        io->exit_flags = 0;
        if (vmcb->tsc_offset != tsc_offset) {
            vmcb->tsc_offset = tsc_offset;
            v.dirty |= kCleanI;
        }
        v.lapic.tsc_offset = tsc_offset;
        const bool irqchip = v.vm->irqchip.enabled;
        auto irq_ready = [&] { return (vmcb->rflags & hw::kEflagsIf) != 0 && (vmcb->interrupt_shadow & kShadow) == 0 && v.pending == 0; };

        if (io->flags & abi::kVmRunGprs) {
            vmcb->rax = io->rax; v.regs.rbx = io->rbx; v.regs.rcx = io->rcx; v.regs.rdx = io->rdx;
            vmcb->rip = io->rip;
        }

        if (io->flags & abi::kVmRunMmioComplete) {
            if (v.pending_mmio.valid && vmcb->rip == v.pending_mmio.rip) {
                const PendingMmio pm = v.pending_mmio;
                DecodedMmioInsn insn{};
                insn.kind = DecodedMmioInsn::Kind::kLoad;
                insn.size = pm.size;
                insn.dst_size = pm.dst_size;
                insn.reg = pm.reg;
                insn.high_byte = pm.high_byte;
                insn.zero_ext = pm.zero_ext;
                insn.len = pm.len;
                const uint64_t merged = mmio_merge_gpr(read_gpr(v, vmcb, pm.reg), io->mmio_data, insn, pm.mode64);
                write_gpr(v, vmcb, pm.reg, merged);
                (void)skip_to(v, vmcb, vmcb->rip + pm.len);
            }
            v.pending_mmio.valid = false;
        } else {
            v.pending_mmio.valid = false;
        }
        if (irqchip) {
            __atomic_store_n(&v.lapic.waiting, 0u, __ATOMIC_RELAXED);
            __atomic_store_n(&v.lapic.wake, 0u, __ATOMIC_RELAXED);
            __atomic_store_n(&v.lapic.in_guest, cpu + 1u, __ATOMIC_SEQ_CST);
            (void)v.lapic.take_pv_unhalt();
        } else {
            const uint64_t in_tpr = (vmcb->v_tpr_irq & ~0xFFULL) | (io->cr8 & 0xFu);
            if (in_tpr != vmcb->v_tpr_irq) {
                vmcb->v_tpr_irq = in_tpr;
                v.dirty |= kCleanTpr;
            }
        }
        if (io->event & abi::kVmEventValid) {
            if ((io->event & 0x700u) == (abi::kVmEventNmi & 0x700u)) {
                v.pending_nmi = true;
            } else {
                if (v.pending == kStep && (io->event & 0x700u) == (abi::kVmEventFault & 0x700u)) v.pending = 0; // the instruction faults instead
                if (v.pending != 0 || ((io->event & 0x700u) == 0 && !irq_ready())) {
                    if (irqchip) __atomic_store_n(&v.lapic.in_guest, 0u, __ATOMIC_RELEASE);
                    return false;
                }
                v.pending = (io->event & kEventMask) | (static_cast<uint64_t>(io->event_error) << 32);
            }
        }
        abi::VmExit* out = &io->exit;
        bool dr_loaded = false, host_mc = false;
        uint64_t host_dr[4]{}, host_dr7 = 0x400ULL;
        if (v.uses_dr) {
            host_dr7 = read_dr7();
            save_dr(host_dr);
            load_dr(v.dr);
            dr_loaded = true;
        }
        if (!host_saved) {
            asm volatile("clgi\n\tvmsave %%rax" : : "a"(host_vmcb_pa) : "memory");
            host_saved = true;
            host_fresh = true;
        } else if (!host_fresh) {
            auto* host_vmcb = at<SvmVmcb>(host_vmcb_pa);
            host_vmcb->fs.base = host_fs_base;
            asm volatile("clgi" ::: "memory");
            if (has_fsgsbase) {
                uint64_t kgs = 0;
                asm volatile("swapgs\n\trdgsbase %0\n\tswapgs" : "=r"(kgs) :: "memory");
                host_vmcb->kernel_gs_base = kgs;
            } else {
                host_vmcb->kernel_gs_base = host_kgs_base;
            }
            host_fresh = true;
        } else {
            asm volatile("clgi" ::: "memory");
        }
        asm volatile("vmload %%rax" : : "a"(v.vmcb_pa) : "memory");
        const uint64_t host_tsc_aux = static_cast<uint64_t>(cpu);
        bool tsc_aux_switched = false;
        if (rdtscp_available && v.uses_tsc_aux && v.tsc_aux != host_tsc_aux) {
            wrmsr(hw::kMsrTscAux, v.tsc_aux);
            tsc_aux_switched = true;
        }
        uint32_t internal_exits = 0;
        const bool caller_window = (io->flags & abi::kVmRunIrqWindow) != 0;
        for (bool again = true; again;) {
            again = false;
            bool lapic_window = false;
            if (irqchip) {
                if (!apply_init_sipi(v, vmcb)) {
                    *out = abi::VmExit{};
                    out->reason = abi::kVmExitHlt;
                    break;
                }
                v.lapic.tick_timer();
                if (v.lapic.take_pending_nmi()) v.pending_nmi = true;
                const int32_t vec = v.lapic.pending_vector();
                if (vec >= 0) {
                    if (irq_ready()) {
                        v.lapic.ack_vector(static_cast<uint32_t>(vec));
                        v.pending = abi::kVmEventIrq | static_cast<uint32_t>(vec);
                    } else {
                        lapic_window = true;
                    }
                }
            }
            if (v.pending == 0 && v.pending_nmi) {
                if ((vmcb->interrupt_shadow & kShadow) == 0) {
                    v.pending = abi::kVmEventNmi | hw::kVecNmi;
                    v.pending_nmi = false;
                } else {
                    lapic_window = true;
                }
            }
            vmcb->eventinj = v.pending;
            v.pending = 0;
            const bool window = caller_window || lapic_window;
            const bool want_pause = pause_filter && __atomic_load_n(&v.vm->irqchip.count, __ATOMIC_RELAXED) > 1u;
            uint32_t new_misc1 = window ? (vmcb->intercept_misc1 | kIntVintr) : (vmcb->intercept_misc1 & ~kIntVintr);
            new_misc1 = want_pause ? (new_misc1 | kIntPause) : (new_misc1 & ~kIntPause);
            if (new_misc1 != vmcb->intercept_misc1) {
                vmcb->intercept_misc1 = new_misc1;
                v.dirty |= kCleanI;
            }
            const uint64_t tpr_nib = irqchip ? static_cast<uint64_t>((v.lapic.tpr >> 4) & 0xFu) : (vmcb->v_tpr_irq & 0xFu);
            const uint64_t new_tpr = tpr_nib | kVintrMasking | (window ? (kVirq | kVirqIgnoreTpr) : 0u);
            if (new_tpr != vmcb->v_tpr_irq) {
                vmcb->v_tpr_irq = new_tpr;
                v.dirty |= kCleanTpr;
            }
            vmcb->tlb_control = 0;
            const uint32_t changes = __atomic_load_n(&v.vm->map_changes, __ATOMIC_SEQ_CST);
            if (v.cpu != cpu || v.asid_round != asids.round) {
                if (v.cpu != cpu) v.dirty = kCleanSupported;
                if (asids.next == 0 || asids.next >= max_asid) asids.next = 1u, ++asids.round, vmcb->tlb_control = kFlushAll;
                vmcb->guest_asid = asids.next++;
                v.dirty |= kCleanAsid;
                v.cpu = cpu, v.asid_round = asids.round, v.map_changes = changes;
                v.flush_tlb = false;
                v.flush_tlb_global = false;
            } else if (v.map_changes != changes || v.flush_tlb) {
                if (flush_by_asid) {
                    vmcb->tlb_control = (v.map_changes != changes || v.flush_tlb_global) ? kFlushAsid : kFlushAsidNonGlobal;
                } else {
                    if (asids.next == 0 || asids.next >= max_asid) asids.next = 1u, ++asids.round, vmcb->tlb_control = kFlushAll;
                    vmcb->guest_asid = asids.next++;
                    v.dirty |= kCleanAsid;
                }
                v.map_changes = changes;
                v.flush_tlb = false;
                v.flush_tlb_global = false;
            }
            const uint64_t bad_cr4 = host_xsave_mask ? 0ULL : hw::kCr4Osxsave;
            if ((vmcb->cr0 & (kCr0Cd | kCr0Nw)) != 0 || (vmcb->cr4 & bad_cr4) != 0) {
                vmcb->cr0 &= ~(kCr0Cd | kCr0Nw);
                vmcb->cr4 &= ~bad_cr4;
                v.dirty |= kCleanCrx;
            }
            vmcb->clean_bits = vmcb_clean ? (~v.dirty & kCleanSupported) : 0u;
            v.dirty = 0;
            if (v.uses_dr && !dr_loaded) {
                host_dr7 = read_dr7();
                save_dr(host_dr);
                load_dr(v.dr);
                dr_loaded = true;
            }
            if (host_xsave_mask != 0ULL && (vmcb->cr4 & hw::kCr4Osxsave) != 0ULL && hw_xcr0 && *hw_xcr0 != v.guest_xcr0) {
                write_xcr0(v.guest_xcr0);
                *hw_xcr0 = v.guest_xcr0;
            }
            hal_svm_vmenter(v.vmcb_pa, &v.regs);
            if (irqchip) {
                const uint32_t hw_tpr_nib = static_cast<uint32_t>(vmcb->v_tpr_irq & 0xFu);
                if (hw_tpr_nib != ((v.lapic.tpr >> 4) & 0xFu)) v.lapic.tpr = hw_tpr_nib << 4;
            }
            if (vmcb->exitcode == ~0ULL) {
                v.dirty = kCleanSupported;
            } else if (vmcb->exitintinfo & abi::kVmEventValid) {
                v.pending = (vmcb->exitintinfo & kEventMask) |
                            ((vmcb->exitintinfo & abi::kVmEventError) ? (vmcb->exitintinfo & 0xFFFFFFFF00000000ULL) : 0ULL);
            }
            bool buffered_out = false;
            again = resume_after(v, vmcb, io, out, host_mc, host_tsc_aux, tsc_aux_switched, caller_window, hw_xcr0, buffered_out);
            if (host_mc) break;
            if (again && irqchip && __atomic_load_n(&v.vm->irqchip.wakes, __ATOMIC_ACQUIRE) != 0u) {
                *out = abi::VmExit{};
                out->reason = abi::kVmExitNone;
                again = false;
            }
            if (again && !buffered_out && ++internal_exits >= kMaxInternalExits) {
                *out = abi::VmExit{};
                out->reason = abi::kVmExitIntr;
                again = false;
            }
        }
        if (irqchip) __atomic_store_n(&v.lapic.in_guest, 0u, __ATOMIC_RELEASE);
        if (tsc_aux_switched) wrmsr(hw::kMsrTscAux, host_tsc_aux);
        asm volatile("vmsave %%rax" : : "a"(v.vmcb_pa) : "memory");
        asm volatile("vmload %%rax\n\tstgi" : : "a"(host_vmcb_pa) : "memory");
        if (dr_loaded) {
            save_dr(v.dr);
            load_dr(host_dr);
            if (host_dr7 != 0x400ULL) write_dr7(host_dr7);
        }
        if (host_mc) asm volatile("int $18");
        io->rax = vmcb->rax; io->rbx = v.regs.rbx; io->rcx = v.regs.rcx; io->rdx = v.regs.rdx;
        io->rip = vmcb->rip; io->rflags = vmcb->rflags;
        io->cr8 = static_cast<uint8_t>(irqchip ? ((v.lapic.tpr >> 4) & 0xFu) : (vmcb->v_tpr_irq & 0xFu));
        if ((vmcb->cr4 & hw::kCr4Osxsave) != 0ULL) io->exit_flags |= abi::x86::kVmExitFlagOsxsave;
        io->xcr0 = static_cast<uint8_t>(v.guest_xcr0);
        out->irq_ready = irq_ready() ? 1u : 0u;
        return true;
    }

    bool mmio_write_info(Vcpu& v, uint64_t* out_val, uint8_t* out_size, bool advance) {
        auto* vmcb = at<SvmVmcb>(v.vmcb_pa);
        if (advance && !out_val && !out_size && v.mmio_cached_len != 0u && v.mmio_cached_rip == vmcb->rip) {
            const uint8_t len = v.mmio_cached_len;
            v.mmio_cached_len = 0u;
            (void)skip_to(v, vmcb, vmcb->rip + len);
            return true;
        }
        uint8_t buf[15]{};
        bool mode64 = false, def32 = false;
        const size_t avail = fetch_guest_insn(*v.vm, vmcb, buf, mode64, def32);
        DecodedMmioInsn insn{};
        if (!decode_mmio_insn(buf, avail, mode64, def32, insn)) return false;
        if (insn.kind != DecodedMmioInsn::Kind::kStoreReg && insn.kind != DecodedMmioInsn::Kind::kStoreImm) return false;
        const uint64_t gpr_val = (insn.kind == DecodedMmioInsn::Kind::kStoreReg) ? read_gpr(v, vmcb, insn.reg) : 0ULL;
        if (out_val) *out_val = mmio_extract_val(gpr_val, insn);
        if (out_size) *out_size = insn.size;
        if (advance) {
            v.mmio_cached_len = 0u;
            (void)skip_to(v, vmcb, vmcb->rip + insn.len);
        } else {
            v.mmio_cached_rip = vmcb->rip;
            v.mmio_cached_len = insn.len;
        }
        return true;
    }

private:
    static void write_gpr(Vcpu& v, SvmVmcb* vmcb, uint32_t i, uint64_t val) {
        switch (i & 15u) {
        case 0: vmcb->rax = val; break;
        case 1: v.regs.rcx = val; break;
        case 2: v.regs.rdx = val; break;
        case 3: v.regs.rbx = val; break;
        case 4: vmcb->rsp = val; break;
        case 5: v.regs.rbp = val; break;
        case 6: v.regs.rsi = val; break;
        case 7: v.regs.rdi = val; break;
        case 8: v.regs.r8 = val; break;
        case 9: v.regs.r9 = val; break;
        case 10: v.regs.r10 = val; break;
        case 11: v.regs.r11 = val; break;
        case 12: v.regs.r12 = val; break;
        case 13: v.regs.r13 = val; break;
        case 14: v.regs.r14 = val; break;
        default: v.regs.r15 = val; break;
        }
    }

    size_t fetch_guest_insn(const Vm& vm, const SvmVmcb* vmcb, uint8_t buf[15], bool& mode64, bool& def32) const {
        mode64 = (vmcb->efer & hw::kEferLma) != 0 && (vmcb->cs.attrib & hw::kSegLong) != 0;
        def32 = !mode64 && (vmcb->cs.attrib & hw::kSegDefault32) != 0;
        if (decode_assists && vmcb->guest_insn_len > 0u && vmcb->guest_insn_len <= 15u) {
            const size_t n = vmcb->guest_insn_len;
            memcpy(buf, vmcb->guest_insn_bytes, n);
            return n;
        }
        size_t avail = 0;
        const uint64_t off_mask = def32 ? 0xFFFFFFFFULL : 0xFFFFULL;
        while (avail < 15u) {
            const uint64_t off = mode64 ? (vmcb->rip + avail) : ((vmcb->rip + avail) & off_mask);
            const uint64_t bva = mode64 ? off : ((vmcb->cs.base + off) & 0xFFFFFFFFULL);
            size_t chunk = 15u - avail;
            const size_t page_rem = static_cast<size_t>(4096u - (bva & 0xFFFu));
            if (page_rem < chunk) chunk = page_rem;
            if (!mode64) {
                const uint64_t off_rem = (off_mask - off) + 1ULL;
                if (off_rem < chunk) chunk = static_cast<size_t>(off_rem);
            }
            if (!guest_read_va(vm, vmcb, bva, &buf[avail], chunk)) break;
            avail += chunk;
        }
        return avail;
    }

    // Handles pending INIT/SIPI from VirtLapic. Returns false if the vCPU is parked in wait-for-SIPI.
    bool apply_init_sipi(Vcpu& v, SvmVmcb* vmcb) {
        if (__builtin_expect(__atomic_load_n(&v.lapic.pending_init, __ATOMIC_RELAXED) != 0u, 0) &&
            __atomic_exchange_n(&v.lapic.pending_init, 0u, __ATOMIC_ACQ_REL) != 0u) {
            v.lapic.reset();
            v.lapic.wait_for_sipi = true;
            v.pending = 0;
            v.pending_nmi = false;
            v.guest_xcr0 = 1ULL;
            v.mmio_cached_len = 0;
            v.pending_mmio.valid = false;
        }
        if (__builtin_expect(__atomic_load_n(&v.lapic.pending_sipi, __ATOMIC_RELAXED) != 0u, 0)) {
            const uint32_t sipi = __atomic_exchange_n(&v.lapic.pending_sipi, 0u, __ATOMIC_ACQ_REL);
            if (sipi != 0u && v.lapic.wait_for_sipi) {
                const uint32_t vec = sipi & 0xFFu;
                v.lapic.wait_for_sipi = false;
                vmcb->cs = SvmSegReg{static_cast<uint16_t>(vec << 8), hw::kSegCode16, 0xFFFFu, static_cast<uint64_t>(vec) << 12};
                vmcb->ds = vmcb->es = vmcb->ss = vmcb->fs = vmcb->gs = SvmSegReg{0, hw::kSegData16, 0xFFFFu, 0};
                vmcb->gdtr = vmcb->idtr = SvmSegReg{0, 0, 0xFFFFu, 0};
                vmcb->ldtr = SvmSegReg{0, hw::kSegLdt, 0xFFFFu, 0};
                vmcb->tr = SvmSegReg{0, hw::kSegTss32, 0xFFFFu, 0};
                vmcb->cpl = 0;
                vmcb->cr0 = hw::kCr0Et;
                vmcb->cr3 = 0;
                vmcb->cr4 = 0;
                vmcb->efer = hw::kEferSvme;
                vmcb->rip = 0;
                vmcb->rsp = 0;
                vmcb->rax = 0;
                vmcb->rflags = hw::kEflagsFixed;
                vmcb->interrupt_shadow = 0;
                v.regs = SvmGuestRegs{};
                v.guest_xcr0 = 1ULL;
                v.pending = 0;
                v.pending_nmi = false;
                v.mmio_cached_len = 0;
                v.pending_mmio.valid = false;
                v.flush_tlb = true;
                v.flush_tlb_global = true;
                v.dirty |= kCleanCrx | kCleanDt | kCleanSeg;
            }
        }
        return !v.lapic.wait_for_sipi;
    }

    bool handle_lapic_mmio(Vcpu& v, SvmVmcb* vmcb, uint64_t gpa) {
        uint8_t buf[15]{};
        bool mode64 = false, def32 = false;
        const size_t avail = fetch_guest_insn(*v.vm, vmcb, buf, mode64, def32);
        DecodedMmioInsn insn{};
        if (!decode_mmio_insn(buf, avail, mode64, def32, insn)) return false;
        const uint32_t off = static_cast<uint32_t>(gpa - v.lapic.base_addr()) & 0xFFFu;
        switch (insn.kind) {
        case DecodedMmioInsn::Kind::kLoad: {
            const uint32_t val = v.lapic.read_reg(off);
            const uint64_t merged = mmio_merge_gpr(read_gpr(v, vmcb, insn.reg), val, insn, mode64);
            write_gpr(v, vmcb, insn.reg, merged);
            break;
        }
        case DecodedMmioInsn::Kind::kStoreReg:
        case DecodedMmioInsn::Kind::kStoreImm: {
            const uint64_t gpr_val = (insn.kind == DecodedMmioInsn::Kind::kStoreReg) ? read_gpr(v, vmcb, insn.reg) : 0ULL;
            v.lapic.write_reg(off, static_cast<uint32_t>(mmio_extract_val(gpr_val, insn)));
            break;
        }
        case DecodedMmioInsn::Kind::kXchg: {
            const uint64_t gpr_val = read_gpr(v, vmcb, insn.reg);
            const uint32_t old_val = v.lapic.read_reg(off);
            v.lapic.write_reg(off, static_cast<uint32_t>(mmio_extract_val(gpr_val, insn)));
            write_gpr(v, vmcb, insn.reg, mmio_merge_gpr(gpr_val, old_val, insn, mode64));
            break;
        }
        }
        (void)skip_to(v, vmcb, vmcb->rip + insn.len);
        return true;
    }
    static uint64_t read_gpr(const Vcpu& v, const SvmVmcb* vmcb, uint32_t i) {
        switch (i & 15u) {
        case 0: return vmcb->rax;
        case 1: return v.regs.rcx;
        case 2: return v.regs.rdx;
        case 3: return v.regs.rbx;
        case 4: return vmcb->rsp;
        case 5: return v.regs.rbp;
        case 6: return v.regs.rsi;
        case 7: return v.regs.rdi;
        case 8: return v.regs.r8;
        case 9: return v.regs.r9;
        case 10: return v.regs.r10;
        case 11: return v.regs.r11;
        case 12: return v.regs.r12;
        case 13: return v.regs.r13;
        case 14: return v.regs.r14;
        default: return v.regs.r15;
        }
    }

    uint64_t npt_translate(const Vm& vm, uint64_t gpa) const {
        if ((gpa >> 48) != 0) return 0;
        // map_nested never frees intermediate NPT pages while the VM is alive and publishes
        // 64-bit entries with release semantics, so 64-bit reads walk locklessly.
        uint64_t hpa = 0, tbl = vm.npt_root_pa;
        for (int level = 3; level >= 0; --level) {
            const uint64_t entry = __atomic_load_n(&at<const uint64_t>(tbl)[(gpa >> (12 + level * 9)) & 511u], __ATOMIC_ACQUIRE);
            if ((entry & kNptP) == 0) break;
            if (level == 0 || ((entry & kNptLarge) && (level == 1 || level == 2))) {
                const uint64_t mask = (4096ULL << (level * 9)) - 1u;
                hpa = (entry & kNptAddrMask & ~mask) | (gpa & mask);
                break;
            }
            tbl = entry & kNptAddrMask;
        }
        return hpa;
    }

    bool guest_read_phys(const Vm& vm, uint64_t gpa, void* dst, size_t n) const {
        auto* out = static_cast<uint8_t*>(dst);
        while (n != 0) {
            const uint64_t hpa = npt_translate(vm, gpa);
            if (hpa == 0) return false;
            const size_t avail = static_cast<size_t>(4096u - (gpa & 0xFFFu));
            const size_t chunk = avail < n ? avail : n;
            memcpy(out, at<const uint8_t>(hpa), chunk);
            out += chunk;
            gpa += chunk;
            n -= chunk;
        }
        return true;
    }

    bool guest_va_to_gpa(const Vm& vm, const SvmVmcb* vmcb, uint64_t va, uint64_t& gpa) const {
        if (!(vmcb->cr0 & hw::kCr0Pg)) {
            gpa = (vmcb->efer & hw::kEferLma) ? va : (va & 0xFFFFFFFFULL);
            return true;
        }
        if (vmcb->efer & hw::kEferLma) {
            if (!is_canonical(va)) return false;
            uint64_t tbl = vmcb->cr3 & kNptAddrMask;
            for (int level = 3; level >= 0; --level) {
                uint64_t e = 0;
                if (!guest_read_phys(vm, tbl + (((va >> (12 + level * 9)) & 511u) * 8u), &e, 8u) || !(e & 1u)) return false;
                if (level == 0 || ((e & (1ULL << 7)) && (level == 1 || level == 2))) {
                    const uint64_t mask = (4096ULL << (level * 9)) - 1u;
                    gpa = (e & kNptAddrMask & ~mask) | (va & mask);
                    return true;
                }
                tbl = e & kNptAddrMask;
            }
            return false;
        }
        va &= 0xFFFFFFFFULL;
        if (vmcb->cr4 & hw::kCr4Pae) {
            uint64_t pdpte = 0;
            if (!guest_read_phys(vm, (vmcb->cr3 & 0xFFFFFFE0ULL) + (((va >> 30) & 3u) * 8u), &pdpte, 8u) || !(pdpte & 1u)) return false;
            uint64_t tbl = pdpte & kNptAddrMask;
            for (int level = 1; level >= 0; --level) {
                uint64_t e = 0;
                if (!guest_read_phys(vm, tbl + (((va >> (12 + level * 9)) & 511u) * 8u), &e, 8u) || !(e & 1u)) return false;
                if (level == 0 || (e & (1ULL << 7))) {
                    const uint64_t mask = (4096ULL << (level * 9)) - 1u;
                    gpa = (e & kNptAddrMask & ~mask) | (va & mask);
                    return true;
                }
                tbl = e & kNptAddrMask;
            }
            return false;
        }
        uint32_t pde = 0;
        if (!guest_read_phys(vm, (vmcb->cr3 & 0xFFFFF000ULL) + (((va >> 22) & 1023u) * 4u), &pde, 4u) || !(pde & 1u)) return false;
        if ((vmcb->cr4 & hw::kCr4Pse) && (pde & (1u << 7))) {
            gpa = (static_cast<uint64_t>(pde & 0xFFC00000u) | (static_cast<uint64_t>(pde & 0x001FE000u) << 19)) | (va & 0x3FFFFFu);
            return true;
        }
        uint32_t pte = 0;
        if (!guest_read_phys(vm, (pde & 0xFFFFF000ULL) + (((va >> 12) & 1023u) * 4u), &pte, 4u) || !(pte & 1u)) return false;
        gpa = (pte & 0xFFFFF000ULL) | (va & 0xFFFu);
        return true;
    }

    bool guest_read_va(const Vm& vm, const SvmVmcb* vmcb, uint64_t va, void* dst, size_t n) const {
        auto* out = static_cast<uint8_t*>(dst);
        while (n != 0) {
            uint64_t gpa = 0;
            if (!guest_va_to_gpa(vm, vmcb, va, gpa)) return false;
            const size_t avail = static_cast<size_t>(4096u - (va & 0xFFFu));
            const size_t chunk = avail < n ? avail : n;
            if (!guest_read_phys(vm, gpa, out, chunk)) return false;
            out += chunk;
            va += chunk;
            n -= chunk;
        }
        return true;
    }

    bool handle_cr_write(Vcpu& v, SvmVmcb* vmcb, uint32_t cr, bool allow_fast_mov = true) {
        if (vmcb->cpl != 0) {
            v.pending = abi::kVmEventFault | abi::kVmEventError | hw::kVecGp;
            return true;
        }
        const bool mode64 = (vmcb->efer & hw::kEferLma) != 0 && (vmcb->cs.attrib & hw::kSegLong) != 0;
        const bool def32 = !mode64 && (vmcb->cs.attrib & hw::kSegDefault32) != 0;
        uint64_t val = 0;
        uint32_t insn_len = 0;
        const bool fast_mov = allow_fast_mov && decode_assists && next_rip && (vmcb->exitinfo1 & (1ULL << 63)) != 0 &&
                              vmcb->next_rip > vmcb->rip && (vmcb->next_rip - vmcb->rip) <= 15u;
        if (fast_mov) {
            val = read_gpr(v, vmcb, static_cast<uint32_t>(vmcb->exitinfo1 & 0xFu));
            if (!mode64) val &= 0xFFFFFFFFULL;
            insn_len = static_cast<uint32_t>(vmcb->next_rip - vmcb->rip);
        } else {
            uint8_t buf[15]{};
            size_t avail = 0;
            const uint64_t off_mask = def32 ? 0xFFFFFFFFULL : 0xFFFFULL;
            while (avail < 15u) {
                const uint64_t off = mode64 ? (vmcb->rip + avail) : ((vmcb->rip + avail) & off_mask);
                const uint64_t bva = mode64 ? off : ((vmcb->cs.base + off) & 0xFFFFFFFFULL);
                size_t chunk = 15u - avail;
                const size_t page_rem = static_cast<size_t>(4096u - (bva & 0xFFFu));
                if (page_rem < chunk) chunk = page_rem;
                if (!mode64) {
                    const uint64_t off_rem = (off_mask - off) + 1ULL;
                    if (off_rem < chunk) chunk = static_cast<size_t>(off_rem);
                }
                if (!guest_read_va(*v.vm, vmcb, bva, &buf[avail], chunk)) break;
                avail += chunk;
            }
            uint32_t pos = 0;
            uint8_t rex = 0;
            bool addr_override = false, lock_prefix = false;
            int seg_override = -1; // 0=ES, 1=CS, 2=SS, 3=DS, 4=FS, 5=GS
            while (pos < avail) {
                const uint8_t b = buf[pos];
                if (b == 0x66u || b == 0xF2u || b == 0xF3u) { ++pos; continue; }
                if (b == 0x67u) { addr_override = true; ++pos; continue; }
                if (b == 0xF0u) { lock_prefix = true; ++pos; continue; }
                if ((b & 0xE7u) == 0x26u) { seg_override = (b >> 3) & 3; ++pos; continue; }
                if (b == 0x64u || b == 0x65u) { seg_override = b - 0x64u + 4; ++pos; continue; }
                if (mode64 && (b & 0xF0u) == 0x40u) { rex = b; ++pos; continue; }
                break;
            }
            if (pos + 2u > avail || buf[pos] != 0x0Fu) return false;
            const uint8_t op2 = buf[pos + 1u];
            pos += 2u;
            if (cr == 0u && op2 == 0x06u) { // CLTS
                if (lock_prefix) {
                    v.pending = abi::kVmEventFault | hw::kVecUd;
                    return true;
                }
                vmcb->cr0 &= ~hw::kCr0Ts;
                v.dirty |= kCleanCrx;
                (void)finish_insn(v, vmcb, pos);
                return true;
            } else if (op2 == 0x22u) { // MOV CRn, r32/r64 (with LOCK prefix on CR0 = MOV CR8 on AMD64)
                if (pos >= avail) return false;
                const uint8_t modrm = buf[pos++];
                const uint32_t reg_cr = ((modrm >> 3) & 7u) | ((rex & 4u) ? 8u : 0u);
                if (lock_prefix) {
                    if (reg_cr != 0u || cr != 0u) {
                        v.pending = abi::kVmEventFault | hw::kVecUd;
                        return true;
                    }
                    const uint32_t rm = (modrm & 7u) | ((rex & 1u) ? 8u : 0u);
                    const uint64_t cr8_val = read_gpr(v, vmcb, rm);
                    if (cr8_val > 15u) {
                        v.pending = abi::kVmEventFault | abi::kVmEventError | hw::kVecGp;
                        return true;
                    }
                    vmcb->v_tpr_irq = (vmcb->v_tpr_irq & ~0xFULL) | (cr8_val & 0xFULL);
                    if (v.vm->irqchip.enabled) v.lapic.tpr = static_cast<uint32_t>(cr8_val << 4);
                    v.dirty |= kCleanTpr;
                    (void)finish_insn(v, vmcb, pos);
                    return true;
                }
                if (reg_cr != cr) return false;
                const uint32_t rm = (modrm & 7u) | ((rex & 1u) ? 8u : 0u);
                val = read_gpr(v, vmcb, rm);
                if (!mode64) val &= 0xFFFFFFFFULL;
                insn_len = pos;
            } else if (cr == 0u && op2 == 0x01u) { // LMSW r/m16
                if (lock_prefix) {
                    v.pending = abi::kVmEventFault | hw::kVecUd;
                    return true;
                }
                if (pos >= avail) return false;
                const uint8_t modrm = buf[pos++];
                const uint32_t mod = modrm >> 6, field = (modrm >> 3) & 7u, rm_low = modrm & 7u;
                if (field != 6u) return false;
                uint16_t msw = 0;
                if (mod == 3u) {
                    msw = static_cast<uint16_t>(read_gpr(v, vmcb, rm_low | ((rex & 1u) ? 8u : 0u)));
                } else {
                    const bool addr64 = mode64 && !addr_override;
                    const bool addr32 = mode64 ? addr_override : (def32 != addr_override);
                    uint64_t ea = 0;
                    bool use_ss = false;
                    auto fetch_le = [&](size_t bytes, uint64_t& out_v) -> bool {
                        if (pos + bytes > avail) return false;
                        out_v = 0;
                        for (size_t i = 0; i < bytes; ++i) out_v |= static_cast<uint64_t>(buf[pos++]) << (i * 8u);
                        return true;
                    };
                    if (!addr64 && !addr32) {
                        static constexpr uint8_t kBase[8] = {3, 3, 5, 5, 6, 7, 5, 3}, kIdx[8] = {6, 7, 6, 7, 255, 255, 255, 255};
                        if (mod == 0u && rm_low == 6u) {
                            uint64_t disp = 0;
                            if (!fetch_le(2u, disp)) return false;
                            ea = disp;
                        } else {
                            use_ss = (kBase[rm_low] == 5u);
                            ea = read_gpr(v, vmcb, kBase[rm_low]);
                            if (kIdx[rm_low] != 255u) ea += read_gpr(v, vmcb, kIdx[rm_low]);
                            if (mod == 1u) {
                                uint64_t d = 0;
                                if (!fetch_le(1u, d)) return false;
                                ea += static_cast<int64_t>(static_cast<int8_t>(d));
                            } else if (mod == 2u) {
                                uint64_t d = 0;
                                if (!fetch_le(2u, d)) return false;
                                ea += d;
                            }
                        }
                        ea &= 0xFFFFu;
                    } else {
                        bool rip_rel = false;
                        int64_t disp = 0;
                        if (rm_low == 4u) {
                            if (pos >= avail) return false;
                            const uint8_t sib = buf[pos++];
                            const uint32_t scale = sib >> 6;
                            const uint32_t idx = ((sib >> 3) & 7u) | ((rex & 2u) ? 8u : 0u);
                            const uint32_t base = (sib & 7u) | ((rex & 1u) ? 8u : 0u);
                            if (idx != 4u) ea += read_gpr(v, vmcb, idx) << scale;
                            if (mod == 0u && (sib & 7u) == 5u) {
                                uint64_t d = 0;
                                if (!fetch_le(4u, d)) return false;
                                disp = static_cast<int32_t>(d);
                            } else {
                                use_ss = (base == 4u || base == 5u);
                                ea += read_gpr(v, vmcb, base);
                            }
                        } else if (mod == 0u && rm_low == 5u) {
                            uint64_t d = 0;
                            if (!fetch_le(4u, d)) return false;
                            disp = static_cast<int32_t>(d);
                            rip_rel = mode64;
                        } else {
                            const uint32_t base = rm_low | ((rex & 1u) ? 8u : 0u);
                            use_ss = (base == 5u);
                            ea += read_gpr(v, vmcb, base);
                        }
                        if (mod == 1u) {
                            uint64_t d = 0;
                            if (!fetch_le(1u, d)) return false;
                            disp = static_cast<int8_t>(d);
                        } else if (mod == 2u) {
                            uint64_t d = 0;
                            if (!fetch_le(4u, d)) return false;
                            disp = static_cast<int32_t>(d);
                        }
                        ea = (rip_rel ? (vmcb->rip + pos) : ea) + static_cast<uint64_t>(disp);
                        if (addr32) ea &= 0xFFFFFFFFULL;
                    }
                    const int seg = seg_override >= 0 ? seg_override : (use_ss ? 2 : 3);
                    uint64_t seg_base = 0;
                    if (mode64) {
                        if (seg == 4) seg_base = vmcb->fs.base;
                        else if (seg == 5) seg_base = vmcb->gs.base;
                    } else {
                        const SvmSegReg* segs[6] = {&vmcb->es, &vmcb->cs, &vmcb->ss, &vmcb->ds, &vmcb->fs, &vmcb->gs};
                        seg_base = segs[seg]->base;
                    }
                    const uint64_t va = mode64 ? (seg_base + ea) : ((seg_base + ea) & 0xFFFFFFFFULL);
                    if (!guest_read_va(*v.vm, vmcb, va, &msw, 2u)) return false;
                }
                val = (vmcb->cr0 & ~0xEULL) | (msw & 0xFu);
                insn_len = pos;
            } else {
                return false;
            }
        }
        if (cr == 0u) {
            const uint64_t old_cr0 = vmcb->cr0, cr4 = vmcb->cr4, efer = vmcb->efer;
            const bool cs_long = (vmcb->cs.attrib & hw::kSegLong) != 0;
            if ((val >> 32) != 0 || ((val & hw::kCr0Pg) && !(val & hw::kCr0Pe)) ||
                ((val & kCr0Nw) && !(val & kCr0Cd)) ||
                ((val & hw::kCr0Pg) && !(old_cr0 & hw::kCr0Pg) && (efer & hw::kEferLme) && (!(cr4 & hw::kCr4Pae) || cs_long)) ||
                (!(val & hw::kCr0Pg) && (old_cr0 & hw::kCr0Pg) && ((cr4 & hw::kCr4Pcide) || ((efer & hw::kEferLma) && cs_long)))) {
                v.pending = abi::kVmEventFault | abi::kVmEventError | hw::kVecGp;
                return true;
            }
            const uint64_t new_cr0 = val & ~(kCr0Cd | kCr0Nw);
            const uint64_t new_efer = ((new_cr0 & hw::kCr0Pg) && (efer & hw::kEferLme)) ? (efer | hw::kEferLma) : (efer & ~hw::kEferLma);
            if (((old_cr0 ^ new_cr0) & (hw::kCr0Pg | hw::kCr0Wp)) != 0 || ((efer ^ new_efer) & hw::kEferLma) != 0) {
                v.flush_tlb = true;
                v.flush_tlb_global = true;
            }
            vmcb->cr0 = new_cr0;
            vmcb->efer = new_efer;
            v.dirty |= kCleanCrx;
        } else {
            const uint64_t old_cr4 = vmcb->cr4, efer = vmcb->efer;
            if ((val & ~allowed_cr4) != 0 ||
                ((val & hw::kCr4Pcide) && !(efer & hw::kEferLma)) ||
                ((val & hw::kCr4Pcide) && !(old_cr4 & hw::kCr4Pcide) && (vmcb->cr3 & 0xFFFu) != 0) ||
                (!(val & hw::kCr4Pae) && (efer & hw::kEferLma))) {
                v.pending = abi::kVmEventFault | abi::kVmEventError | hw::kVecGp;
                return true;
            }
            if (((old_cr4 ^ val) & (hw::kCr4Pse | hw::kCr4Pae | hw::kCr4Pge | hw::kCr4Pcide | hw::kCr4Smep | hw::kCr4Smap)) != 0) {
                v.flush_tlb = true;
                v.flush_tlb_global = true;
            }
            vmcb->cr4 = val;
            v.dirty |= kCleanCrx;
        }
        (void)finish_insn(v, vmcb, insn_len);
        return true;
    }

    // Fills in the exit; true if it needs nothing from the caller.
    bool resume_after(Vcpu& v, SvmVmcb* vmcb, abi::VmRun* io, abi::VmExit* out, bool& host_mc, uint64_t host_tsc_aux,
                      bool& tsc_aux_switched, bool caller_window, uint64_t* hw_xcr0, bool& buffered_out) {
        const uint64_t code = vmcb->exitcode, info = vmcb->exitinfo1;
        *out = abi::VmExit{};
        out->vendor_code = code;
        out->vendor_info1 = info;
        out->vendor_info2 = vmcb->exitinfo2;
        out->reason = abi::kVmExitVendor;
        if (code == kExitCr0SelWrite || code == kExitWriteCr0 || code == kExitWriteCr4) {
            return handle_cr_write(v, vmcb, code == kExitWriteCr4 ? 4u : 0u, code != kExitCr0SelWrite);
        }
        if (code == kExitXsetbv) {
            if (host_xsave_mask == 0ULL || (vmcb->cr4 & hw::kCr4Osxsave) == 0ULL) {
                v.pending = abi::kVmEventFault | hw::kVecUd;
                return true;
            }
            const uint64_t val = (vmcb->rax & 0xFFFFFFFFu) | (v.regs.rdx << 32);
            const bool valid = vmcb->cpl == 0 &&
                               (v.regs.rcx & 0xFFFFFFFFu) == 0 &&
                               (val & 1ULL) != 0 && (val & ~host_xsave_mask) == 0 &&
                               (!(val & 4ULL) || (val & 2ULL)) &&
                               (!(val & 0xE0ULL) || ((val & 0xE6ULL) == 0xE6ULL));
            if (!valid) {
                v.pending = abi::kVmEventFault | abi::kVmEventError | hw::kVecGp;
                return true;
            }
            v.guest_xcr0 = val;
            if (val > 0x3ULL) v.fpu_mask = host_xsave_mask;
            write_xcr0(val);
            if (hw_xcr0) *hw_xcr0 = val;
            (void)finish_insn(v, vmcb, 3u);
            return true;
        }
        if (code >= kExitReadDr0 && code <= kExitDr3) { // DR0-DR3
            v.uses_dr = true;
            vmcb->intercept_dr = 0;
            v.dirty |= kCleanI;
            return true;
        }
        if (code >= kExitExc0 && code < kExitExcEnd) {
            const uint32_t vector = static_cast<uint32_t>(code - kExitExc0);
            if (vector == hw::kVecMc) {
                host_mc = true;
                return false;
            }
            if (v.pending == 0)
                v.pending = abi::kVmEventFault | vector | (vector == hw::kVecAc ? abi::kVmEventError | (info << 32) : 0u);
            return true;
        }
        if ((code >= kExitVmrun && code <= kExitSkinit && code != kExitVmmcall) || (code >= kExitMonitor && code < kExitXsetbv) || code == kExitInvlpga) {
            v.pending = abi::kVmEventFault | hw::kVecUd; // CPUID does not report them
            return true;
        }
        switch (code) {
        case kExitVintr:
            if (v.vm->irqchip.enabled && !caller_window && v.lapic.pending_vector() >= 0) return true;
            out->reason = abi::kVmExitIntr;
            break;
        case kExitIntr:
        case kExitNmi:
            out->reason = abi::kVmExitIntr;
            break;
        case kExitPause:
            (void)finish_insn(v, vmcb, 2u);
            io->exit_flags |= abi::x86::kVmExitFlagPause;
            out->reason = abi::kVmExitIntr;
            break;
        case kExitRdpmc:
            v.pending = abi::kVmEventFault | abi::kVmEventError | hw::kVecGp;
            return true;
        case kExitInvd: // would drop dirty lines of the host
        case kExitWbinvd: // would stall all CPUs flushing host caches
            if (vmcb->cpl != 0u) {
                v.pending = abi::kVmEventFault | abi::kVmEventError | hw::kVecGp;
                return true;
            }
            (void)finish_insn(v, vmcb, 2u);
            return true;
        case kExitCpuid:
            out->reason = abi::kVmExitCpuid;
            out->insn_len = finish_insn(v, vmcb, 2u);
            break;
        case kExitHlt:
            if (vmcb->cpl != 0u) {
                v.pending = abi::kVmEventFault | abi::kVmEventError | hw::kVecGp;
                return true;
            }
            out->reason = abi::kVmExitHlt;
            out->insn_len = finish_insn(v, vmcb, 1u);
            break;
        case kExitIoio:
            out->reason = abi::kVmExitIo;
            if (info & kIoString) break;
            out->io_is_in = static_cast<uint8_t>(info & 1u);
            out->io_size = (info & (1u << 6)) ? 4u : (info & (1u << 5)) ? 2u : 1u;
            out->io_port = static_cast<uint32_t>((info >> 16) & 0xFFFFu);
            out->io_data = static_cast<uint32_t>(vmcb->rax);
            out->insn_len = skip_to(v, vmcb, vmcb->exitinfo2);
            if (out->io_is_in == 0u && (io->flags & abi::kVmRunOutBuf) != 0u &&
                vm_out_port_batchable(out->io_port, out->io_size) && io->out_count < abi::kVmOutBufMax) {
                const uint32_t masked = (out->io_size == 1u) ? (out->io_data & 0xFFu) : (out->io_data & 0xFFFFu);
                io->out_buf[io->out_count++] = abi::VmOutEntry{
                    static_cast<uint16_t>(out->io_port), out->io_size, 0u, masked};
                buffered_out = true;
                return true;
            }
            break;
        case kExitRdtscp:
            if (!rdtscp_available) {
                v.pending = abi::kVmEventFault | hw::kVecUd;
                return true;
            }
            v.uses_tsc_aux = true;
            vmcb->intercept_misc2 &= ~kIntRdtscp;
            v.dirty |= kCleanI;
            if (!tsc_aux_switched && v.tsc_aux != host_tsc_aux) {
                wrmsr(hw::kMsrTscAux, v.tsc_aux);
                tsc_aux_switched = true;
            }
            return true;
        case kExitMsr: {
            if (vmcb->cpl != 0) {
                v.pending = abi::kVmEventFault | abi::kVmEventError | hw::kVecGp;
                return true;
            }
            const uint32_t msr = static_cast<uint32_t>(v.regs.rcx & 0xFFFFFFFFu);
            if (v.vm->irqchip.enabled && is_lapic_msr(msr)) {
                bool ok = false;
                if (info == 0) {
                    uint64_t val = 0;
                    ok = v.lapic.read_msr(msr, &val);
                    if (ok) {
                        vmcb->rax = val & 0xFFFFFFFFu;
                        v.regs.rdx = val >> 32;
                    }
                } else {
                    const uint64_t val = (vmcb->rax & 0xFFFFFFFFu) | (v.regs.rdx << 32);
                    ok = v.lapic.write_msr(msr, val);
                }
                if (!ok) {
                    v.pending = abi::kVmEventFault | abi::kVmEventError | hw::kVecGp;
                    return true;
                }
                (void)finish_insn(v, vmcb, 2u);
                const int32_t eoi_vec = v.lapic.take_level_eoi();
                if (eoi_vec >= 0) {
                    out->reason = abi::kVmExitEoi;
                    out->mmio_gpa = static_cast<uint64_t>(eoi_vec);
                    return false;
                }
                return true;
            }
            if (rdtscp_available && msr == hw::kMsrTscAux) {
                if (info == 0) {
                    vmcb->rax = v.tsc_aux & 0xFFFFFFFFu;
                    v.regs.rdx = 0;
                } else {
                    const uint64_t val = (vmcb->rax & 0xFFFFFFFFu) | (v.regs.rdx << 32);
                    if ((val >> 32) != 0) {
                        v.pending = abi::kVmEventFault | abi::kVmEventError | hw::kVecGp;
                        return true;
                    }
                    v.tsc_aux = val;
                    if (v.uses_tsc_aux && (tsc_aux_switched || val != host_tsc_aux)) {
                        wrmsr(hw::kMsrTscAux, val);
                        tsc_aux_switched = (val != host_tsc_aux);
                    }
                }
                (void)finish_insn(v, vmcb, 2u);
                return true;
            }
            out->reason = abi::kVmExitMsr;
            out->io_is_in = info == 0 ? 1u : 0u;
            out->mmio_gpa = msr;
            out->insn_len = finish_insn(v, vmcb, 2u);
            break;
        }
        case kExitFerrFreeze:
            out->reason = abi::kVmExitFpu;
            break;
        case kExitShutdown:
            out->reason = abi::kVmExitShutdown;
            break;
        case kExitVmmcall:
            if (v.vm->irqchip.enabled &&
                (vmcb->rax == VirtIrqChip::kKvmHcKickCpu || vmcb->rax == VirtIrqChip::kKvmHcSendIpi)) {
                if (vmcb->cpl != 0u) {
                    vmcb->rax = static_cast<uint64_t>(-1000LL); // KVM_EPERM
                    (void)finish_insn(v, vmcb, 3u);
                    return true;
                }
                if (vmcb->rax == VirtIrqChip::kKvmHcKickCpu) {
                    v.vm->irqchip.kick_vcpu(static_cast<uint32_t>(v.regs.rcx), &v.lapic);
                    vmcb->rax = 0;
                    (void)finish_insn(v, vmcb, 3u);
                    return true;
                }
                v.vm->irqchip.send_ipi_pv(&v.lapic, v.regs.rbx, v.regs.rcx,
                                          static_cast<uint32_t>(v.regs.rdx), static_cast<uint32_t>(v.regs.rsi));
                vmcb->rax = 0;
                (void)finish_insn(v, vmcb, 3u);
                return true;
            }
            out->reason = abi::kVmExitVmmcall;
            out->insn_len = finish_insn(v, vmcb, 3u);
            break;
        case kExitNpf: {
            const uint64_t gpa = vmcb->exitinfo2;
            const bool final_data_access = (info & (1ULL << 32)) != 0ULL && (info & (1u << 4)) == 0u;
            if (final_data_access && v.vm->irqchip.enabled && v.lapic.in_memory()) {
                const uint64_t base = v.lapic.base_addr();
                if (gpa >= base && gpa < base + hw::kLapicBytes && handle_lapic_mmio(v, vmcb, gpa)) {
                    const int32_t eoi_vec = v.lapic.take_level_eoi();
                    if (eoi_vec >= 0) {
                        out->reason = abi::kVmExitEoi;
                        out->mmio_gpa = static_cast<uint64_t>(eoi_vec);
                        return false;
                    }
                    return true;
                }
            }
            out->reason = abi::kVmExitMmio;
            out->mmio_gpa = gpa;
            out->io_is_in = (info & 2u) ? 0u : 1u;
            if (final_data_access && (io->flags & abi::kVmRunMmio) != 0u) {
                uint8_t buf[15]{};
                bool mode64 = false, def32 = false;
                const size_t avail = fetch_guest_insn(*v.vm, vmcb, buf, mode64, def32);
                DecodedMmioInsn insn{};
                if (decode_mmio_insn(buf, avail, mode64, def32, insn) &&
                    !insn.has_lock && !insn.has_seg_override && insn.kind != DecodedMmioInsn::Kind::kXchg &&
                    (gpa & 0xFFFu) + insn.size <= 4096u) {
                    if (out->io_is_in == 0u &&
                        (insn.kind == DecodedMmioInsn::Kind::kStoreReg || insn.kind == DecodedMmioInsn::Kind::kStoreImm)) {
                        const uint64_t gpr_val = (insn.kind == DecodedMmioInsn::Kind::kStoreReg)
                                               ? read_gpr(v, vmcb, insn.reg) : 0ULL;
                        out->io_size = insn.size;
                        out->insn_len = insn.len;
                        io->mmio_data = mmio_extract_val(gpr_val, insn);
                        v.mmio_cached_rip = vmcb->rip;
                        v.mmio_cached_len = insn.len;
                    } else if (out->io_is_in == 1u && insn.kind == DecodedMmioInsn::Kind::kLoad) {
                        v.pending_mmio = PendingMmio{
                            vmcb->rip, insn.reg, insn.size, insn.dst_size, insn.len,
                            true, insn.high_byte, insn.zero_ext, mode64};
                        out->io_size = insn.size;
                        out->insn_len = insn.len;
                    }
                }
            }
            break;
        }
        default:
            break;
        }
        return false;
    }
};

} // namespace hal::x86
