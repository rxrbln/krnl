// Intel VT-x (VMX) for 32 and 64-bit hosts, with EPT and Unrestricted Guest where the CPU has them
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "abi/vm.h"
#include "hal/hal.h"
#include "hw/x86_regs.h"
#include "x86_guest_xsave.h"
#include "x86_nested.h"
#include "x86_shadow.h"
#include "x86_vm86.h"
#include "x86_vmcs.h"

namespace hal::x86 {

struct VmxGuestRegs {
    uint64_t rax, rbx, rcx, rdx, rsi, rdi, rbp;
    uint64_t r8, r9, r10, r11, r12, r13, r14, r15;
};

extern "C" bool hal_vmx_vmenter(VmxGuestRegs* regs, uint32_t launched);
extern "C" void hal_vmx_vmexit_entry();

struct IntelVmx : Vmcs {
    static constexpr bool   kHost64 = sizeof(uintptr_t) == 8;
    // MSRs of SYSCALL and SWAPGS: switched lazily around run_current() when the guest uses 64-bit mode or touches them
    static constexpr uint32_t kSwitched[] = {hw::kMsrStar, hw::kMsrLstar, hw::kMsrCstar, hw::kMsrSfmask, hw::kMsrKernelGsBase};
    static constexpr size_t   kSwitchedCount = sizeof(kSwitched) / sizeof(kSwitched[0]);

    struct [[gnu::packed]] TablePtr {
        uint16_t  limit;
        uintptr_t base;
    };
    static constexpr uint64_t kPatReset = 0x0007040600070406ull;
    static constexpr uint32_t kVmcsVpid = 0x0000u;
    static constexpr uint32_t kPinVirtNmi = 1u << 5;
    static constexpr uint32_t kProcNmiWindow = 1u << 22;
    static constexpr uint32_t kExitNmiWindow = 8u;
    static constexpr uint64_t kIntStateMovSs = 1ULL << 1, kIntStateNmiBlock = 1ULL << 3;
    static constexpr uint64_t kCr0Nw = 1ULL << 29, kCr0Cd = 1ULL << 30;
    static constexpr uint32_t kMaxInternalExits = 16u;

    struct Vcpu;

    // Per-CPU VPID allocator, mirroring AmdSvm::CpuAsids. On wraparound a new round starts with an all-context INVVPID.
    struct CpuVpids {
        uint64_t round;
        uint32_t next;
        uint64_t cstar;
        bool     cstar_valid;
    };

    // Each in a page of its own
    struct Vm : hal::Vm {
        uint64_t ept_root_pa = 0;      // without EPT only the kernel's map from guest to host pages
        uint64_t identity_pd_pa = 0;
        int32_t  iommu_dom = -1;
        uint32_t map_changes = 0;      // of the map, which may leave stale entries in TLBs and shadow tables
        mutable volatile uint32_t ept_lock = 0;
        Vm*      next = nullptr;
        Vcpu*    vcpus = nullptr;
    };

    struct Vcpu : hal::Vcpu {
        GuestXsave   xsave{};
        Vm*          vm = nullptr;
        Vcpu*        next = nullptr;
        bool         vm86_emul = false; // Pre-Westmere VT-x: running real-mode via guest VM86
        bool         unpaged = false;   // so is a guest without paging: it runs on an identity map
        bool         vif = false;       // Virtual IF while vm86_emul is active
        bool         sti_shadow = false; // 1-instruction interrupt shadow after emulated STI in vm86_emul
        uint32_t     kept = 0;          // and kVm86Kept
        uint64_t     vmcs_pa = 0;
        ShadowTables shadow{};             // without EPT: what the CPU runs on
        uint64_t     cr3 = 0, efer = 0;    // of the guest, while the CPU has others
        uint64_t     pat = kPatReset;      // of the guest, if the CPU does not switch it
        uint64_t     fpu_pa = 0;           // guest FPU state, as in TaskContext
        uint64_t     cr2 = 0, cr8 = 0;
        uint32_t     cpu = ~0u;            // that ran it last
        uint32_t     map_changes = 0;      // that CPU and the shadow tables know
        uint16_t     vpid = 0;
        uint64_t     vpid_round = 0;
        bool         launched = false;     // VMCS launch state on loaded_cpu
        uint32_t     loaded_cpu = ~0u;     // physical CPU whose VMCS cache holds vmcs_pa
        uint32_t     host_cpu = ~0u;       // physical CPU whose invariant host state is written in VMCS
        uint32_t     proc_ctls = 0;        // cached VMCS_PROC_CTLS to avoid redundant vmread/vmwrite
        uint32_t     entry_ctls = ~0u;     // cached VMCS_ENTRY_CTLS
        uint32_t     exc_bitmap = ~0u;     // cached VMCS_EXC_BITMAP
        uintptr_t    host_cr3 = 0;
        uint64_t     host_fs_base = ~0ULL;
        TablePtr     host_gdtr{};
        TablePtr     host_idtr{};
        bool         uses_dr = false;      // the guest has touched the debug registers
        bool         uses_syscall_msrs = false; // guest entered long mode or touched STAR/LSTAR/CSTAR/SFMASK/KERNEL_GS_BASE
        bool         msr_bitmap_lm = false;     // VMCS_MSR_BITMAP currently points to msr_bitmap_lm_pa
        bool         entry_int_dirty = true;    // VMCS_ENTRY_INT_INFO bit 31 may still be set
        bool         flush_vpid = false;        // deferred VPID flush on the CPU actually entering the guest
        bool         flush_vpid_global = false; // flush global entries too (paging mode / shadow flush)
        uint64_t     guest_msrs[kSwitchedCount]{};
        uint64_t     tsc_aux = 0;          // guest IA32_TSC_AUX when RDTSCP is passed through
        uint64_t     pending = 0;          // event whose delivery an exit interrupted: info, error code in the upper half
        bool         pending_nmi = false;  // queued NMI deferred until vcpu.pending == 0 and NMI/MOV-SS blocking clears
        uintptr_t    dr[4]{};
        uintptr_t    dr6 = 0xFFFF0FF0u;
        VmxGuestRegs regs{};
    };

    bool     available = false;
    bool     ept_available = false;
    bool     unrestricted_guest = false;
    bool     large_pages = false;
    bool     nx_huge_pages = false;
    bool     vpid_available = false;
    bool     wbinvd_exit = false;
    bool     rdtscp_available = false;
    bool     invpcid_available = false;
    bool     ple_available = false;
    bool     ept_ad = false;
    bool     true_ctls = false;
    bool     virt_nmi = false;
    uint32_t vmcs_rev = 0;
    uint32_t proc_ctls_lo = 0, proc_ctls_hi = 0;
    uint32_t exit_ctls = 0, entry_ctls_32 = 0, entry_ctls_64 = 0;
    uint64_t ept_vpid_cap = 0;
    uint64_t cr0_fixed0 = 0, cr0_fixed1 = 0, cr4_fixed0 = 0, cr4_fixed1 = 0;
    uint64_t msr_bitmap_pa = 0;    // shared read-only MSR bitmap (intercepts syscall MSRs on 64-bit hosts)
    uint64_t msr_bitmap_lm_pa = 0; // shared read-only MSR bitmap (passes syscall MSR reads & KERNEL_GS_BASE through)
    uint64_t host_msrs[4]{};       // host STAR, LSTAR, CSTAR, SFMASK
    Vm*      vms = nullptr;

    uintptr_t phys_base = 0; // where the host maps physical memory
    PhysAddr (*alloc_page)() = nullptr;
    void (*free_page)(PhysAddr) = nullptr;
    void (*clear_remote_vmcs)(uint32_t cpu, uint64_t vmcs_pa) = nullptr;

    template <class T> T* at(uint64_t pa) const { return reinterpret_cast<T*>(phys_base + static_cast<uintptr_t>(pa)); }

    static uintptr_t word(uint64_t v) { return static_cast<uintptr_t>(v); } // a 32-bit guest has no upper halves

    uint64_t eptp(const Vm& vm) const {
        return (vm.ept_root_pa & kEptAddrMask) | 0x1Eu | (ept_ad ? kEptpAd : 0ULL);
    }

    void invept_vm(const Vm& vm) const {
        if (!(ept_vpid_cap & (1ULL << 20))) return;
        if (ept_vpid_cap & (1ULL << 25)) {
            const uint64_t desc[2] = {eptp(vm), 0};
            asm volatile("invept %0, %1" : : "m"(desc), "r"(uintptr_t{1}) : "cc", "memory");
        } else if (ept_vpid_cap & (1ULL << 26)) {
            const uint64_t desc[2] = {0, 0};
            asm volatile("invept %0, %1" : : "m"(desc), "r"(uintptr_t{2}) : "cc", "memory");
        }
    }

    void invvpid_all() const {
        if (!vpid_available) return;
        const uint64_t desc[2] = {0, 0};
        asm volatile("invvpid %0, %1" : : "m"(desc), "r"(uintptr_t{2}) : "cc", "memory");
    }

    void invvpid(uint16_t vpid, bool retain_globals = false) const {
        if (!vpid_available || vpid == 0) return;
        const uint64_t desc[2] = {vpid, 0};
        uintptr_t type = 2u; // all-context fallback
        if (retain_globals && (ept_vpid_cap & (1ULL << 43))) type = 3u;
        else if (ept_vpid_cap & (1ULL << 41)) type = 1u;
        asm volatile("invvpid %0, %1" : : "m"(desc), "r"(type) : "cc", "memory");
    }

    void invvpid_addr(uint16_t vpid, uint64_t addr) const {
        if (!vpid_available || vpid == 0) return;
        if (ept_vpid_cap & (1ULL << 40)) {
            const uint64_t desc[2] = {vpid, addr & ~0xFFFULL};
            asm volatile("invvpid %0, %1" : : "m"(desc), "r"(uintptr_t{0}) : "cc", "memory");
        } else {
            invvpid(vpid, false);
        }
    }

    static inline uint32_t seg_to_vmx_ar(uint16_t attrib) {
        if (attrib == 0) return 0x10000u; // unusable
        return static_cast<uint32_t>(attrib & 0xFFu) | (static_cast<uint32_t>(attrib & 0x0F00u) << 4);
    }
    static inline uint16_t vmx_ar_to_seg(uint32_t ar) {
        if (ar & 0x10000u) return 0;
        return static_cast<uint16_t>((ar & 0xFFu) | ((ar >> 4) & 0x0F00u));
    }

    bool init_cpu(uint64_t vmxon_pa) {
        if (!available || !vmxon_pa) return false;
        uint64_t fc = rdmsr(hw::kMsrFeatureControl);
        if ((fc & 1ULL) == 0ULL) {
            wrmsr(hw::kMsrFeatureControl, fc | 5ULL); // lock + enable VMXON outside SMX
            fc = rdmsr(hw::kMsrFeatureControl);
        }
        if ((fc & 4ULL) == 0ULL) return false;

        uintptr_t cr0 = 0, cr4 = 0;
        asm volatile("mov %%cr0, %0; mov %%cr4, %1" : "=r"(cr0), "=r"(cr4));
        cr0 = static_cast<uintptr_t>((cr0 | cr0_fixed0) & cr0_fixed1);
        cr4 = static_cast<uintptr_t>((cr4 | hw::kCr4Vmxe | cr4_fixed0) & cr4_fixed1);
        asm volatile("mov %0, %%cr0; mov %1, %%cr4" : : "r"(cr0), "r"(cr4) : "memory");

        auto* region = at<uint8_t>(vmxon_pa);
        memset(region, 0, 4096u);
        *reinterpret_cast<uint32_t*>(region) = vmcs_rev;
        return vmxon(vmxon_pa);
    }

    void init(uint64_t bsp_vmxon_pa, PhysAddr (*alloc_fn)(), void (*free_fn)(PhysAddr), uintptr_t phys_map = 0) {
        phys_base = phys_map;
        alloc_page = alloc_fn;
        free_page = free_fn;
        available = false;
        ept_available = false;
        unrestricted_guest = false;
        large_pages = false;
        nx_huge_pages = false;
        vpid_available = false;
        wbinvd_exit = false;
        rdtscp_available = false;
        invpcid_available = false;
        ple_available = false;
        ept_ad = false;
        virt_nmi = false;
        ept_vpid_cap = 0;
        cr0_fixed0 = cr0_fixed1 = cr4_fixed0 = cr4_fixed1 = 0;
        msr_bitmap_pa = 0;
        msr_bitmap_lm_pa = 0;
        vmcs_rev = 0;
        vms = nullptr;
        if (!bsp_vmxon_pa || !alloc_page) return;

        uint32_t a = 0, b = 0, c = 0, d = 0;
        cpuid(1u, a, b, c, d);
        if ((c & (1u << 5)) == 0u) return; // CPUID.01H:ECX[VMX]

        const uint64_t basic = rdmsr(kMsrVmxBasic);
        vmcs_rev = static_cast<uint32_t>(basic & 0x7FFFFFFFu);
        true_ctls = ((basic >> 55) & 1ULL) != 0ULL;
        cr0_fixed0 = rdmsr(kMsrVmxCr0Fixed0);
        cr0_fixed1 = rdmsr(kMsrVmxCr0Fixed1);
        cr4_fixed0 = rdmsr(kMsrVmxCr4Fixed0);
        cr4_fixed1 = rdmsr(kMsrVmxCr4Fixed1);

        uint32_t ea = 0, eb = 0, ec = 0, ed = 0;
        cpuid(0x80000000u, ea, eb, ec, ed);
        bool cpu_rdtscp = false;
        if (ea >= 0x80000001u) {
            cpuid(0x80000001u, ea, eb, ec, ed);
            cpu_rdtscp = (ed & (1u << 27)) != 0u;
        }

        const uint64_t proc = rdmsr(true_ctls ? kMsrVmxTrueProcCtls : kMsrVmxProcCtls);
        proc_ctls_lo = static_cast<uint32_t>(proc);
        proc_ctls_hi = static_cast<uint32_t>(proc >> 32);
        const uint32_t pin_init = adjust_ctl(kPinIntr | kPinNmi | kPinVirtNmi, true_ctls ? kMsrVmxTruePinCtls : kMsrVmxPinCtls);
        virt_nmi = (pin_init & kPinVirtNmi) != 0u;
        exit_ctls = adjust_ctl(kExitDebug | (kHost64 ? kExitHost64 : 0u) | kExitSavePat | kExitLoadPat | kExitSaveEfer | kExitLoadEfer,
                               true_ctls ? kMsrVmxTrueExitCtls : kMsrVmxExitCtls);
        const uint32_t entry_msr = true_ctls ? kMsrVmxTrueEntryCtls : kMsrVmxEntryCtls;
        entry_ctls_32 = adjust_ctl(kEntryDebug | kEntryLoadPat | kEntryLoadEfer, entry_msr);
        entry_ctls_64 = adjust_ctl(kEntryDebug | kEntryLoadPat | kEntryLoadEfer | kEntryGuest64, entry_msr);
        if (((proc >> 32) & (1ULL << 31)) != 0ULL) {
            const uint64_t proc2 = rdmsr(kMsrVmxProcCtls2);
            const uint32_t allowed1 = static_cast<uint32_t>(proc2 >> 32);
            if ((allowed1 & kProc2Ept) || (allowed1 & kProc2Vpid)) ept_vpid_cap = rdmsr(kMsrVmxEptCap);
            // Require 4-level EPT page walk (bit 6) and WB EPT memory type (bit 14).
            ept_available = (allowed1 & kProc2Ept) != 0u &&
                            (ept_vpid_cap & ((1ULL << 6) | (1ULL << 14))) == ((1ULL << 6) | (1ULL << 14));
            unrestricted_guest = ept_available && (allowed1 & kProc2Unrestricted) != 0u;
            wbinvd_exit = (allowed1 & kProc2Wbinvd) != 0u;
            rdtscp_available = cpu_rdtscp && (allowed1 & kProc2Rdtscp) != 0u;
            invpcid_available = ept_available && (allowed1 & kProc2Invpcid) != 0u;
            ple_available = (allowed1 & kProc2Ple) != 0u;
            vpid_available = (allowed1 & kProc2Vpid) != 0u && (ept_vpid_cap & (1ULL << 32)) != 0ULL &&
                             (ept_vpid_cap & (1ULL << 42)) != 0ULL;
            ept_ad = ept_available && (ept_vpid_cap & (1ULL << 21)) != 0ULL;
            const bool has_2m = ept_available && (ept_vpid_cap & (1ULL << 16)) != 0ULL;
            large_pages = has_2m;
            nx_huge_pages = has_2m && !safe_large_pages();
        }
        if (!ept_available && kHost64) return; // the shadow tables reach 4 GiB of host memory

        if (!alloc_zeroed(msr_bitmap_pa) || (kHost64 && !alloc_zeroed(msr_bitmap_lm_pa))) {
            free_all(msr_bitmap_pa, msr_bitmap_lm_pa);
            msr_bitmap_pa = msr_bitmap_lm_pa = 0;
            return;
        }
        auto* bitmap = at<uint8_t>(msr_bitmap_pa);
        memset(bitmap, 0xFF, 4096u);
        const uint32_t passed[] = {hw::kMsrSysenterCs, hw::kMsrSysenterEsp, hw::kMsrSysenterEip, hw::kMsrFsBase, hw::kMsrGsBase};
        for (const uint32_t msr : passed) pass_msr(bitmap, msr);
        if (rdtscp_available) pass_msr_read(bitmap, hw::kMsrTscAux);
        if ((exit_ctls & kExitSavePat) && (exit_ctls & kExitLoadPat) && (entry_ctls_32 & kEntryLoadPat)) pass_msr(bitmap, hw::kMsrPat);
        if constexpr (kHost64) {
            auto* bitmap_lm = at<uint8_t>(msr_bitmap_lm_pa);
            memcpy(bitmap_lm, bitmap, 4096u);
            // Pass RDMSR natively for STAR/LSTAR/CSTAR/SFMASK while trapping rare WRMSR updates,
            // so VM-exit avoids 4 rdmsr calls on every run; pass both RDMSR and WRMSR for KERNEL_GS_BASE.
            for (size_t i = 0; i < 4u; ++i) {
                pass_msr_read(bitmap_lm, kSwitched[i]);
                host_msrs[i] = rdmsr(kSwitched[i]);
            }
            pass_msr(bitmap_lm, hw::kMsrKernelGsBase);
        }

        available = true;
        if (!init_cpu(bsp_vmxon_pa)) {
            free_all(msr_bitmap_pa, msr_bitmap_lm_pa);
            msr_bitmap_pa = msr_bitmap_lm_pa = 0;
            available = false;
            ept_available = false;
            unrestricted_guest = false;
            vpid_available = false;
        }
    }

    // On other CPUs a guest can raise a machine check of the host by changing the size of a page it runs from (CVE-2018-12207).
    static bool safe_large_pages() {
        uint32_t a = 0, b = 0, c = 0, d = 0;
        cpuid(0, a, b, c, d);
        if (a < 7u) return false;
        cpuid(7u, a, b, c, d);
        return (d & 1u << 29) != 0 && (rdmsr(hw::kMsrArchCapabilities) & hw::kArchCapNoPageSizeMc) != 0;
    }

    void write_host_state(Vcpu& vcpu, uint32_t cpu, uint64_t host_fs_base) {
        uintptr_t cr3 = 0;
        asm volatile("mov %%cr3, %0" : "=r"(cr3));
        if (vcpu.host_cpu == cpu) {
            if (cr3 != vcpu.host_cr3) {
                vmwrite(kVmcsHostCr3, cr3);
                vcpu.host_cr3 = cr3;
            }
            if constexpr (kHost64) {
                if (host_fs_base != vcpu.host_fs_base) {
                    vmwrite(kVmcsHostFsBase, host_fs_base);
                    vcpu.host_fs_base = host_fs_base;
                }
            }
            return;
        }
        uintptr_t cr0 = 0, cr4 = 0;
        asm volatile("mov %%cr0, %0; mov %%cr4, %1" : "=r"(cr0), "=r"(cr4));
        TablePtr gdtr{}, idtr{};
        asm volatile("sgdt %0; sidt %1" : "=m"(gdtr), "=m"(idtr));
        uint16_t cs = 0, ss = 0, ds = 0, es = 0, fs = 0, gs = 0, tr = 0;
        asm volatile("mov %%cs, %0; mov %%ss, %1; mov %%ds, %2; mov %%es, %3; mov %%fs, %4; mov %%gs, %5; str %6"
                     : "=rm"(cs), "=rm"(ss), "=rm"(ds), "=rm"(es), "=rm"(fs), "=rm"(gs), "=rm"(tr));

        // The base of the TSS from its descriptor, which has 16 bytes in long mode
        uint64_t tr_base = 0;
        const uint16_t tr_idx = static_cast<uint16_t>(tr & ~7u);
        if (tr_idx + (kHost64 ? 15u : 7u) <= gdtr.limit) {
            const auto* desc = reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(gdtr.base + tr_idx));
            const uint64_t b0 = static_cast<uint64_t>(desc[2]) | (static_cast<uint64_t>(desc[3]) << 8) |
                                (static_cast<uint64_t>(desc[4]) << 16) | (static_cast<uint64_t>(desc[7]) << 24);
            const uint64_t b1 = kHost64 ? *reinterpret_cast<const uint32_t*>(desc + 8) : 0u;
            tr_base = b0 | (b1 << 32);
        }

        vmwrite(kVmcsHostCr0, cr0);
        vmwrite(kVmcsHostCr3, cr3);
        vmwrite(kVmcsHostCr4, cr4);
        vmwrite(kVmcsHostCsSel, cs & 0xF8u);
        vmwrite(kVmcsHostSsSel, ss & 0xF8u);
        vmwrite(kVmcsHostDsSel, ds & 0xF8u);
        vmwrite(kVmcsHostEsSel, es & 0xF8u);
        vmwrite(kVmcsHostFsSel, fs & 0xF8u);
        vmwrite(kVmcsHostGsSel, gs & 0xF8u);
        vmwrite(kVmcsHostTrSel, tr & 0xF8u);
        vmwrite(kVmcsHostFsBase, kHost64 ? host_fs_base : 0u); // a 32-bit kernel runs on flat segments
        vmwrite(kVmcsHostGsBase, kHost64 ? rdmsr(hw::kMsrGsBase) : 0u);
        vmwrite(kVmcsHostTrBase, tr_base);
        vmwrite(kVmcsHostGdtrBase, gdtr.base);
        vmwrite(kVmcsHostIdtrBase, idtr.base);
        vmwrite(kVmcsHostSysenterCs, rdmsr(hw::kMsrSysenterCs));
        vmwrite(kVmcsHostSysenterEsp, rdmsr(hw::kMsrSysenterEsp));
        vmwrite(kVmcsHostSysenterEip, rdmsr(hw::kMsrSysenterEip));
        if (exit_ctls & kExitLoadEfer) vmwrite(kVmcsHostEfer, rdmsr(hw::kMsrEfer));
        if (exit_ctls & kExitLoadPat) vmwrite(kVmcsHostPat, rdmsr(hw::kMsrPat));
        vmwrite(kVmcsHostRip, reinterpret_cast<uintptr_t>(&hal_vmx_vmexit_entry));
        vcpu.host_cpu = cpu;
        vcpu.host_cr3 = cr3;
        vcpu.host_fs_base = kHost64 ? host_fs_base : 0u;
        vcpu.host_gdtr = gdtr;
        vcpu.host_idtr = idtr;
    }

    bool load_vmcs(Vcpu& vcpu, uint32_t cpu, uint64_t& cpu_loaded_pa) {
        if (vcpu.loaded_cpu != cpu) {
            if (vcpu.loaded_cpu != ~0u) {
                if (!clear_remote_vmcs) return false;
                clear_remote_vmcs(vcpu.loaded_cpu, vcpu.vmcs_pa);
                vcpu.loaded_cpu = ~0u;
            }
            vcpu.launched = false;
            vcpu.host_cpu = ~0u;
            vcpu.host_cr3 = 0;
            vcpu.host_fs_base = ~0ULL;
            vcpu.entry_int_dirty = true;
            if (!vmptrld(vcpu.vmcs_pa)) return false;
            vcpu.loaded_cpu = cpu;
            cpu_loaded_pa = vcpu.vmcs_pa;
            return true;
        }
        if (cpu_loaded_pa != vcpu.vmcs_pa) {
            if (!vmptrld(vcpu.vmcs_pa)) return false;
            cpu_loaded_pa = vcpu.vmcs_pa;
        }
        return true;
    }

    struct Mapping {
        uint64_t hpa = 0; // 0 = none
        bool     writable = false;
    };
    Mapping ept_translate(const Vm& vm, uint64_t gpa) const {
        if (gpa >> 48 != 0) return {};
        lock_ept(vm);
        Mapping out{};
        uint64_t tbl = vm.ept_root_pa;
        for (int level = 3;; --level) {
            const uint64_t* slot = &at<const uint64_t>(tbl)[gpa >> (12 + level * 9) & 511u];
            const uint64_t entry = sizeof(uintptr_t) == 8 ? __atomic_load_n(slot, __ATOMIC_ACQUIRE) : *slot;
            if ((entry & kEptR) == 0) break;
            if (level == 0 || (entry & kEptLarge && level == 1)) {
                out = {(entry & kEptAddrMask) | (gpa & ((4096ULL << level * 9) - 1u)), (entry & kEptW) != 0};
                break;
            }
            tbl = entry & kEptAddrMask;
        }
        unlock_ept(vm);
        return out;
    }

    struct ShadowMemory { // for ShadowTables
        const IntelVmx& vmx;
        const Vm&       vm;
        uint64_t translate(uint64_t gpa) const { return vmx.ept_translate(vm, gpa).hpa; }
        bool writable(uint64_t gpa) const { return vmx.ept_translate(vm, gpa).writable; }
        template <class T> T* at(uint64_t hpa) const { return vmx.at<T>(hpa); }
        uint64_t alloc() const { return vmx.alloc_page(); }
        void free(uint64_t hpa) const { vmx.free_page(hpa); }
    };

    void flush_shadow(Vcpu& vcpu, bool global) {
        ShadowMemory memory{*this, *vcpu.vm};
        vcpu.shadow.flush(memory, global);
    }

    struct Vm86Memory { // for Vm86Monitor
        const IntelVmx& vmx;
        const Vm&       vm;
        const uint8_t* map_read(uint32_t gpa) const {
            const Mapping page = vmx.ept_translate(vm, gpa);
            return page.hpa ? vmx.at<const uint8_t>(page.hpa) : nullptr;
        }
        uint8_t* map_write(uint32_t gpa) const {
            const Mapping page = vmx.ept_translate(vm, gpa);
            return page.writable ? vmx.at<uint8_t>(page.hpa) : nullptr;
        }
        bool read(uint32_t gpa, uint8_t& v) const {
            const uint8_t* p = map_read(gpa);
            if (p) v = *p;
            return p != nullptr;
        }
        bool write(uint32_t gpa, uint8_t v) const {
            uint8_t* p = map_write(gpa);
            if (p) *p = v;
            return p != nullptr;
        }
    };
    static uint32_t low(uint32_t field) { return static_cast<uint32_t>(vmread(field) & 0xFFFFu); }
    Vm86Monitor<Vm86Memory> monitor(const Vcpu& vcpu, const Vm86Memory& memory) const {
        return {memory, low(kVmcsGuestRip), low(kVmcsGuestCsSel), low(kVmcsGuestSsSel), low(kVmcsGuestRsp), static_cast<uint32_t>(vmread(kVmcsGuestRflags)) & kVm86Flags,
                vcpu.kept, vcpu.vif, vcpu.sti_shadow, static_cast<uint32_t>(vcpu.regs.rax), static_cast<uint32_t>(vcpu.regs.rdx)};
    }
    static void put_back(Vcpu& vcpu, const Vm86Monitor<Vm86Memory>& m) {
        vcpu.kept = m.kept;
        vcpu.vif = m.vif;
        vcpu.sti_shadow = m.sti_shadow;
        const uint64_t int_state = vmread(kVmcsGuestIntState);
        if (m.sti_shadow) {
            if ((int_state & 1u) == 0) vmwrite(kVmcsGuestIntState, (int_state & ~kShadow) | 1u);
        } else if (int_state & 1u) {
            vmwrite(kVmcsGuestIntState, int_state & ~1ULL);
        }
        vmwrite(kVmcsGuestRip, m.ip);
        vmwrite(kVmcsGuestCsSel, m.cs);
        vmwrite(kVmcsGuestCsBase, m.cs << 4);
        vmwrite(kVmcsGuestRsp, m.sp);
        vmwrite(kVmcsGuestRflags, m.flags | hw::kEflagsVm | hw::kEflagsIf | hw::kEflagsFixed);
    }

    // The registers as the guest sees them
    uint64_t guest_cr0(const Vcpu&) const {
        const uint64_t mask = vmread(kVmcsCr0Mask);
        return (vmread(kVmcsGuestCr0) & ~mask) | (vmread(kVmcsCr0Shadow) & mask);
    }
    uint64_t guest_cr3(const Vcpu& vcpu) const { return vcpu.unpaged || vcpu.shadow.root ? vcpu.cr3 : vmread(kVmcsGuestCr3); }
    uint64_t guest_cr4(const Vcpu&) const {
        const uint64_t mask = vmread(kVmcsCr4Mask);
        return (vmread(kVmcsGuestCr4) & ~mask) | (vmread(kVmcsCr4Shadow) & mask);
    }
    uint64_t guest_efer(const Vcpu& vcpu) const { return vcpu.unpaged || vcpu.shadow.root ? vcpu.efer : vmread(kVmcsGuestEfer); }
    uint64_t guest_rflags(const Vcpu& vcpu) const {
        const uint64_t v = vmread(kVmcsGuestRflags);
        return vcpu.vm86_emul ? (v & ~(hw::kEflagsIf | hw::kEflagsVm)) | (vcpu.vif ? hw::kEflagsIf : 0u) | vcpu.kept : v;
    }

    // VMCLEAR every live vCPU currently loaded on `cpu` and detach its VMCS state before VMXOFF / S3 / S4.
    void clear_cpu_vcpus(uint32_t cpu, uint64_t& cpu_loaded_pa) {
        for (Vm* vm = vms; vm; vm = vm->next) {
            for (Vcpu* v = vm->vcpus; v; v = v->next) {
                if (v->loaded_cpu == cpu) {
                    if (v->vmcs_pa != 0) (void)vmclear(v->vmcs_pa);
                    v->loaded_cpu = ~0u;
                    v->launched = false;
                    v->host_cpu = ~0u;
                    v->host_cr3 = 0;
                    v->host_fs_base = ~0ULL;
                    v->cpu = ~0u;
                    v->vpid = 0;
                    v->vpid_round = 0;
                    v->flush_vpid = false;
                    v->flush_vpid_global = false;
                }
            }
        }
        if (cpu_loaded_pa != 0) {
            (void)vmclear(cpu_loaded_pa);
            cpu_loaded_pa = 0;
        }
    }

    // Defensive pass after all CPUs have left VMX: guarantees no vCPU retains stale loaded/launched/VPID state across sleep/reset.
    void reset_vcpus_after_clear() {
        for (Vm* vm = vms; vm; vm = vm->next) {
            for (Vcpu* v = vm->vcpus; v; v = v->next) {
                v->loaded_cpu = ~0u;
                v->launched = false;
                v->host_cpu = ~0u;
                v->host_cr3 = 0;
                v->host_fs_base = ~0ULL;
                v->cpu = ~0u;
                v->vpid = 0;
                v->vpid_round = 0;
                v->flush_vpid = false;
                v->flush_vpid_global = false;
            }
        }
    }

    // Puts the guest into the mode of these registers. Without unrestricted guest the CPU keeps PE and PG set: real mode
    // is VM86 mode then, and without paging the guest runs on an identity map. Without EPT the CPU pages by the shadow tables.
    void set_mode(Vcpu& vcpu, uint64_t cr0, uint64_t cr3, uint64_t cr4, uint64_t efer, uint64_t rflags) {
        const uint64_t f0 = cr0_fixed0, f4 = cr4_fixed0;
        constexpr uint64_t kModeBits = hw::kCr0Pe | hw::kCr0Pg;
        constexpr uint64_t kPagingCr4 = hw::kCr4Pse | hw::kCr4Pae | hw::kCr4Pge;
        const bool paged = (cr0 & hw::kCr0Pg) != 0, shadowed = vcpu.shadow.root != 0;
        if (shadowed) {
            const bool same = ((cr0 ^ guest_cr0(vcpu)) & (hw::kCr0Pg | hw::kCr0Wp)) == 0 && ((cr4 ^ guest_cr4(vcpu)) & kPagingCr4) == 0;
            if (!same || cr3 != vcpu.cr3) {
                flush_shadow(vcpu, !same);
                vcpu.flush_vpid = true;
                if (!same) vcpu.flush_vpid_global = true;
            }
        }
        if (!kHost64) efer &= ~hw::kEferLme;
        vcpu.vm86_emul = !unrestricted_guest && (cr0 & hw::kCr0Pe) == 0;
        vcpu.unpaged = !unrestricted_guest && !paged;
        vcpu.cr3 = cr3;
        efer = paged && (efer & hw::kEferLme) ? efer | hw::kEferLma : efer & ~hw::kEferLma;
        vcpu.efer = efer;
        if constexpr (kHost64) {
            // Unrestricted Guest can enable CR0.PG in hardware after EFER.LME is set, entering 64-bit mode without an EFER exit.
            if (efer & (hw::kEferLma | hw::kEferLme)) vcpu.uses_syscall_msrs = true;
        }

        const uint64_t force1 = unrestricted_guest ? (f0 & ~kModeBits) : (f0 | kModeBits | (shadowed ? hw::kCr0Wp : 0u));
        // Trap CR0.PG transitions while EFER.LME is armed on Unrestricted Guest so kEntryGuest64 stays in sync with EFER.LMA.
        const uint64_t mask = force1 | kCr0Cd | kCr0Nw | (kHost64 && unrestricted_guest && (efer & hw::kEferLme) ? hw::kCr0Pg : 0ULL);
        vmwrite(kVmcsCr0Mask, mask);
        vmwrite(kVmcsCr0Shadow, cr0);
        vmwrite(kVmcsGuestCr0, ((cr0 & ~(kCr0Cd | kCr0Nw)) | force1) & cr0_fixed1);
        vmwrite(kVmcsCr4Mask, vcpu.unpaged ? ~0ULL : shadowed ? f4 | kPagingCr4 | hw::kCr4Osxsave : f4 | hw::kCr4Osxsave);
        cr4 &= ~vcpu.xsave.forbidden();
        vmwrite(kVmcsCr4Shadow, cr4);
        if (shadowed) {
            cr4 &= ~(kPagingCr4 | hw::kCr4Pcide);
        } else if (vcpu.unpaged) {
            cr4 = (cr4 & ~(hw::kCr4Pae | hw::kCr4Pcide | hw::kCr4Smep | hw::kCr4Smap)) | hw::kCr4Pse;
            efer &= ~hw::kEferLme;
        }
        vmwrite(kVmcsGuestCr4, (cr4 | f4) & cr4_fixed1);
        vmwrite(kVmcsGuestCr3, shadowed ? vcpu.shadow.root : vcpu.unpaged ? kIdentityPdGpa : cr3);
        const uint32_t entryc = entry_ctls(efer);
        if ((entryc & kEntryLoadEfer) || (exit_ctls & kExitSaveEfer)) vmwrite(kVmcsGuestEfer, efer);
        if (entryc != vcpu.entry_ctls) {
            vmwrite(kVmcsEntryCtls, entryc);
            vcpu.entry_ctls = entryc;
        }
        const uint32_t new_proc = (((vcpu.proc_ctls & ~kProcCr3) | (vcpu.unpaged || shadowed ? kProcCr3 : 0u)) | proc_ctls_lo) & proc_ctls_hi;
        if (new_proc != vcpu.proc_ctls) {
            vmwrite(kVmcsProcCtls, new_proc);
            vcpu.proc_ctls = new_proc;
        }
        if (!shadowed && paged && (cr4 & hw::kCr4Pae) && !(efer & hw::kEferLma)) load_pdptes(vcpu, cr3);

        const uint32_t exc_bmp = kExcBitmap | (shadowed ? 1u << hw::kVecPf : 0u) | (vcpu.vm86_emul ? 1u << hw::kVecGp : 0u) | (cr0 & hw::kCr0Ne ? 0u : 1u << hw::kVecMf);
        if (exc_bmp != vcpu.exc_bitmap) {
            vmwrite(kVmcsExcBitmap, exc_bmp);
            vcpu.exc_bitmap = exc_bmp;
        }
        if (!vcpu.vm86_emul) {
            vcpu.sti_shadow = false;
            vmwrite(kVmcsGuestRflags, (rflags & ~hw::kEflagsVm) | hw::kEflagsFixed);
            return;
        }
        vcpu.vif = (rflags & hw::kEflagsIf) != 0;
        vcpu.sti_shadow = false;
        vcpu.kept = static_cast<uint32_t>(rflags) & kVm86Kept;
        vmwrite(kVmcsGuestRflags, (rflags & kVm86Flags) | hw::kEflagsVm | hw::kEflagsIf | hw::kEflagsFixed); // IOPL 0
        set_seg_attribs(0xF3u, 0xF3u); // what VM entry wants for VM86
    }
    static void set_seg_attribs(uint32_t code, uint32_t data) {
        for (uint32_t i = 0; i < 6u; ++i) { // ES CS SS DS FS GS
            vmwrite(kVmcsGuestEsAr + i * 2u, i == 1u ? code : data);
            vmwrite(kVmcsGuestEsLim + i * 2u, 0xFFFFu);
        }
    }
    // The CPU does so only if it executes the MOV to a control register itself.
    void load_pdptes(const Vcpu& vcpu, uint64_t cr3) const {
        for (uint32_t i = 0; i < 4u; ++i) {
            const uint64_t pa = ept_translate(*vcpu.vm, (cr3 & 0xFFFFFFE0u) + i * 8u).hpa;
            vmwrite(kVmcsGuestPdpte0 + i * 2u, pa ? *at<const uint64_t>(pa) : 0u);
        }
    }

    // Zeroed pages; false if there are not enough
    template <class... Pas> bool alloc_zeroed(Pas&... pas) {
        auto one = [this](uint64_t& pa) {
            pa = alloc_page();
            if (pa) memset(at<void>(pa), 0, 4096u);
            return pa != 0;
        };
        return (one(pas) && ...);
    }
    template <class... Pas> void free_all(Pas... pas) {
        ((pas ? free_page(pas) : void()), ...);
    }
    template <class T> uint64_t phys(const T* p) const { return reinterpret_cast<uintptr_t>(p) - phys_base; }

    Vm* create_vm() {
        uint64_t pa = 0, root = 0, identity = 0;
        const bool needs_identity = ept_available && !unrestricted_guest;
        if (!available || !alloc_page || !alloc_zeroed(pa, root) || (needs_identity && !alloc_zeroed(identity))) {
            free_all(pa, root, identity);
            return nullptr;
        }
        Vm* vm = at<Vm>(pa);
        *vm = Vm{};
        vm->ept_root_pa = root;
        vm->identity_pd_pa = identity;
        if (identity) {
            for (uint32_t e = 0; e < 1024u; ++e) at<uint32_t>(identity)[e] = e << 22 | 0xE7u; // 4 MiB page: present, writable, user, accessed, dirty
            if (!map(*vm, kIdentityPdGpa, identity, 1, false)) {
                uint64_t none = 0;
                destroy_vm(*vm, ~0u, none);
                return nullptr;
            }
        }
        vm->next = vms;
        vms = vm;
        return vm;
    }

    void free_vcpu(Vcpu& v, uint32_t cpu, uint64_t& cpu_loaded_pa) {
        if (v.vmcs_pa != 0) {
            if (v.loaded_cpu == cpu) {
                (void)vmclear(v.vmcs_pa);
                if (cpu_loaded_pa == v.vmcs_pa) cpu_loaded_pa = 0;
            } else if (v.loaded_cpu != ~0u && clear_remote_vmcs) {
                clear_remote_vmcs(v.loaded_cpu, v.vmcs_pa);
            }
            v.loaded_cpu = ~0u;
            v.launched = false;
            v.host_cpu = ~0u;
        }
        flush_shadow(v, true);
        free_all(v.vmcs_pa, v.fpu_pa, v.shadow.root, phys(&v));
    }

    Vcpu* create_vcpu(Vm& vm, uint32_t cpu, uint64_t& cpu_loaded_pa) {
        uint64_t pa = 0;
        if (!alloc_zeroed(pa)) return nullptr;
        Vcpu* v = at<Vcpu>(pa);
        *v = Vcpu{};
        v->vm = &vm;
        if (!alloc_zeroed(v->vmcs_pa, v->fpu_pa) || (!ept_available && !alloc_zeroed(v->shadow.root))) return free_vcpu(*v, cpu, cpu_loaded_pa), nullptr;
        *at<uint32_t>(v->vmcs_pa) = vmcs_rev;

        if (!vmclear(v->vmcs_pa) || !vmptrld(v->vmcs_pa)) return free_vcpu(*v, cpu, cpu_loaded_pa), nullptr;
        v->loaded_cpu = cpu;
        v->launched = false;
        v->host_cpu = ~0u;
        cpu_loaded_pa = v->vmcs_pa;

        const uint32_t pin = adjust_ctl(kPinIntr | kPinNmi | (virt_nmi ? kPinVirtNmi : 0u), true_ctls ? kMsrVmxTruePinCtls : kMsrVmxPinCtls);
        const uint32_t want_proc = kProcHlt | kProcMwait | kProcRdpmc | kProcMovDr | kProcIo | kProcMsrBitmap | kProcMonitor | kProcSecondary |
                                   (kHost64 ? kProcCr8 : 0u) | (ept_available ? 0u : kProcInvlpg);
        const uint32_t proc = (want_proc | proc_ctls_lo) & proc_ctls_hi;
        const uint32_t want_proc2 = (ept_available ? kProc2Ept : 0u) | (unrestricted_guest ? kProc2Unrestricted : 0u) |
                                    (vpid_available ? kProc2Vpid : 0u) | (wbinvd_exit ? kProc2Wbinvd : 0u) |
                                    (rdtscp_available ? kProc2Rdtscp : 0u) | (invpcid_available ? kProc2Invpcid : 0u) |
                                    (ple_available ? kProc2Ple : 0u);
        const uint32_t proc2 = !(proc & kProcSecondary) ? 0u : adjust_ctl(want_proc2, kMsrVmxProcCtls2);
        const uint32_t entryc = entry_ctls(0);

        vmwrite(kVmcsPinCtls, pin);
        vmwrite(kVmcsProcCtls, proc);
        v->proc_ctls = proc;
        vmwrite(kVmcsProcCtls2, proc2);
        if (proc2 & kProc2Ple) {
            vmwrite(kVmcsPleGap, 128u);
            vmwrite(kVmcsPleWindow, 4096u);
        }
        vmwrite(kVmcsExitCtls, exit_ctls);
        vmwrite(kVmcsEntryCtls, entryc);
        v->entry_ctls = entryc;
        vmwrite(kVmcsMsrBitmap, msr_bitmap_pa);
        vmwrite(kVmcsExitMsrStoreCount, 0u);
        vmwrite(kVmcsEntryMsrLoadCount, 0u);
        vmwrite(kVmcsExitMsrLoadCount, 0u);
        vmwrite(kVmcsGuestPat, kPatReset);
        // EPTP: WB (6) | 4-level walk ((4-1) << 3 = 0x18) | optional EPT A/D (bit 6)
        vmwrite(kVmcsEptp, eptp(vm));
        vmwrite(kVmcsLinkPtr, 0xFFFFFFFFFFFFFFFFULL);

        // Default 16-bit real-mode guest state
        vmwrite(kVmcsGuestDr7, 0x400u);
        vmwrite(kVmcsGuestRflags, 0x2u);
        vmwrite(kVmcsGuestRip, 0);
        vmwrite(kVmcsGuestRsp, 0x7000u);
        vmwrite(kVmcsGuestEfer, 0);
        vmwrite(kVmcsGuestIntState, 0);
        vmwrite(kVmcsGuestActState, 0);
        vmwrite(kVmcsGuestSysenterCs, 0);
        vmwrite(kVmcsGuestSysenterEsp, 0);
        vmwrite(kVmcsGuestSysenterEip, 0);

        vmwrite(kVmcsGuestCsSel, 0); vmwrite(kVmcsGuestCsBase, 0); vmwrite(kVmcsGuestCsLim, 0xFFFFu); vmwrite(kVmcsGuestCsAr, 0x9Bu);
        vmwrite(kVmcsGuestDsSel, 0); vmwrite(kVmcsGuestDsBase, 0); vmwrite(kVmcsGuestDsLim, 0xFFFFu); vmwrite(kVmcsGuestDsAr, 0x93u);
        vmwrite(kVmcsGuestEsSel, 0); vmwrite(kVmcsGuestEsBase, 0); vmwrite(kVmcsGuestEsLim, 0xFFFFu); vmwrite(kVmcsGuestEsAr, 0x93u);
        vmwrite(kVmcsGuestSsSel, 0); vmwrite(kVmcsGuestSsBase, 0); vmwrite(kVmcsGuestSsLim, 0xFFFFu); vmwrite(kVmcsGuestSsAr, 0x93u);
        vmwrite(kVmcsGuestFsSel, 0); vmwrite(kVmcsGuestFsBase, 0); vmwrite(kVmcsGuestFsLim, 0xFFFFu); vmwrite(kVmcsGuestFsAr, 0x93u);
        vmwrite(kVmcsGuestGsSel, 0); vmwrite(kVmcsGuestGsBase, 0); vmwrite(kVmcsGuestGsLim, 0xFFFFu); vmwrite(kVmcsGuestGsAr, 0x93u);
        vmwrite(kVmcsGuestLdtrSel, 0); vmwrite(kVmcsGuestLdtrBase, 0); vmwrite(kVmcsGuestLdtrLim, 0); vmwrite(kVmcsGuestLdtrAr, 0x10000u);
        vmwrite(kVmcsGuestTrSel, 0); vmwrite(kVmcsGuestTrBase, 0); vmwrite(kVmcsGuestTrLim, 0xFFFFu); vmwrite(kVmcsGuestTrAr, 0x8Bu);
        vmwrite(kVmcsGuestGdtrBase, 0); vmwrite(kVmcsGuestGdtrLim, 0xFFFFu);
        vmwrite(kVmcsGuestIdtrBase, 0); vmwrite(kVmcsGuestIdtrLim, 0xFFFFu);

        set_mode(*v, hw::kCr0Et, 0, 0, 0, hw::kEflagsFixed);
        v->next = vm.vcpus;
        return vm.vcpus = v;
    }

    static void pass_msr(uint8_t* bitmap, uint32_t msr) {
        const uint32_t at = (msr >= 0xC0000000u ? 0x2000u : 0u) + (msr & 0x1FFFu);
        const uint8_t bit = static_cast<uint8_t>(1u << (at & 7u));
        bitmap[at / 8u] &= static_cast<uint8_t>(~bit);         // RDMSR
        bitmap[2048u + at / 8u] &= static_cast<uint8_t>(~bit); // WRMSR
    }
    static void pass_msr_read(uint8_t* bitmap, uint32_t msr) {
        const uint32_t at = (msr >= 0xC0000000u ? 0x2000u : 0u) + (msr & 0x1FFFu);
        const uint8_t bit = static_cast<uint8_t>(1u << (at & 7u));
        bitmap[at / 8u] &= static_cast<uint8_t>(~bit); // RDMSR only (WRMSR stays intercepted)
    }

    static constexpr bool is_canonical(uint64_t addr) {
        const uint64_t top = addr >> 47;
        return top == 0 || top == 0x1FFFFULL;
    }

    static constexpr bool valid_pat(uint64_t v) {
        for (uint32_t i = 0; i < 8u; ++i) {
            const uint32_t t = static_cast<uint32_t>((v >> (i * 8u)) & 0xFFu);
            if (t != 0u && t != 1u && t != 4u && t != 5u && t != 6u && t != 7u) return false;
        }
        return true;
    }

    uint32_t entry_ctls(uint64_t efer) const {
        return (efer & hw::kEferLma) ? entry_ctls_64 : entry_ctls_32;
    }

    void free_ept(uint64_t table, int level) {
        const auto* entries = at<const uint64_t>(table);
        for (size_t i = 0; level > 0 && i < 512u; ++i) if ((entries[i] & kEptR) && !(entries[i] & kEptLarge)) free_ept(entries[i] & kEptAddrMask, level - 1);
        free_page(table);
    }

    void destroy_vm(Vm& vm, uint32_t cpu, uint64_t& cpu_loaded_pa) {
        for (Vm** pp = &vms; *pp; pp = &(*pp)->next) {
            if (*pp == &vm) {
                *pp = vm.next;
                break;
            }
        }
        for (Vcpu *v = vm.vcpus, *next; v; v = next) {
            next = v->next;
            free_vcpu(*v, cpu, cpu_loaded_pa);
        }
        free_ept(vm.ept_root_pa, 3);
        free_all(vm.identity_pd_pa, phys(&vm));
    }

    static void lock_ept(const Vm& vm) {
        while (__atomic_exchange_n(&vm.ept_lock, 1u, __ATOMIC_ACQUIRE) != 0u) asm volatile("pause");
    }
    static void unlock_ept(const Vm& vm) {
        __atomic_store_n(&vm.ept_lock, 0u, __ATOMIC_RELEASE);
    }

    bool map(Vm& vm, uint64_t gpa, uint64_t hpa, size_t pages, bool writable, bool zap_on_oom = false) {
        const uint64_t leaf = kEptR | (writable ? kEptW : 0ULL) | kEptX | kEptMemWb;
        const uint64_t large_leaf = (nx_huge_pages ? (leaf & ~kEptX) : leaf) | kEptLarge;
        bool stale = false;
        lock_ept(vm);
        const bool ok = map_nested(*this, vm.ept_root_pa,
                                   {.table = kEptR | kEptW | kEptX, .leaf = leaf, .large = large_pages ? kEptLarge : 0,
                                    .address = kEptAddrMask, .large_leaf = large_pages ? large_leaf : 0},
                                   gpa, hpa, pages, stale, zap_on_oom);
        unlock_ept(vm);
        if (stale) __atomic_fetch_add(&vm.map_changes, 1u, __ATOMIC_SEQ_CST);
        return ok;
    }

    bool get_regs(Vcpu& vcpu, uint32_t cpu, uint64_t& cpu_loaded_pa, abi::VmRegs* out) {
        if (!load_vmcs(vcpu, cpu, cpu_loaded_pa)) return false;
        out->rax = vcpu.regs.rax; out->rbx = vcpu.regs.rbx; out->rcx = vcpu.regs.rcx; out->rdx = vcpu.regs.rdx;
        out->rsi = vcpu.regs.rsi; out->rdi = vcpu.regs.rdi; out->rbp = vcpu.regs.rbp; out->rsp = vmread(kVmcsGuestRsp);
        out->r8  = vcpu.regs.r8;  out->r9  = vcpu.regs.r9;  out->r10 = vcpu.regs.r10; out->r11 = vcpu.regs.r11;
        out->r12 = vcpu.regs.r12; out->r13 = vcpu.regs.r13; out->r14 = vcpu.regs.r14; out->r15 = vcpu.regs.r15;
        out->rip = vmread(kVmcsGuestRip);
        out->rflags = guest_rflags(vcpu);
        out->cr0 = guest_cr0(vcpu);
        out->cr3 = guest_cr3(vcpu);
        out->cr4 = guest_cr4(vcpu);
        out->efer = guest_efer(vcpu);
        for_segs(*out, [](uint32_t i, abi::VmSeg& seg) {
            seg = {static_cast<uint16_t>(vmread(kVmcsGuestEsSel + i * 2u)), vmx_ar_to_seg(static_cast<uint32_t>(vmread(kVmcsGuestEsAr + i * 2u))),
                   static_cast<uint32_t>(vmread(kVmcsGuestEsLim + i * 2u)), vmread(kVmcsGuestEsBase + i * 2u)};
        });
        out->gdtr = {0, 0, static_cast<uint32_t>(vmread(kVmcsGuestGdtrLim)), vmread(kVmcsGuestGdtrBase)};
        out->idtr = {0, 0, static_cast<uint32_t>(vmread(kVmcsGuestIdtrLim)), vmread(kVmcsGuestIdtrBase)};
        return true;
    }

    // In the order of the VMCS fields
    template <class Regs, class F> static void for_segs(Regs& r, F f) {
        uint32_t i = 0;
        decltype(&r.es) segs[] = {&r.es, &r.cs, &r.ss, &r.ds, &r.fs, &r.gs, &r.ldtr, &r.tr};
        for (auto* seg : segs) f(i++, *seg);
    }

    bool set_regs(Vcpu& vcpu, uint32_t cpu, uint64_t& cpu_loaded_pa, const abi::VmRegs& in) {
        if constexpr (kHost64) {
            if (!is_canonical(in.cs.base) || !is_canonical(in.ds.base) || !is_canonical(in.es.base) || !is_canonical(in.ss.base) ||
                !is_canonical(in.fs.base) || !is_canonical(in.gs.base) || !is_canonical(in.ldtr.base) || !is_canonical(in.tr.base) ||
                !is_canonical(in.gdtr.base) || !is_canonical(in.idtr.base)) return false;
        }
        const uint64_t new_cr0 = in.cr0 & ~(kCr0Cd | kCr0Nw);
        const uint64_t new_cr4 = in.cr4 & ~vcpu.xsave.forbidden();
        constexpr uint64_t kAllowedEfer = hw::kEferSce | hw::kEferLme | hw::kEferLma | hw::kEferNxe;
        if ((new_cr0 >> 32) != 0 || (new_cr4 >> 32) != 0 || (new_cr4 & hw::kCr4Vmxe) != 0 || (in.efer & ~kAllowedEfer) != 0) return false;
        if ((new_cr0 & hw::kCr0Pg) && !(new_cr0 & hw::kCr0Pe)) return false;
        const bool paged = (new_cr0 & hw::kCr0Pg) != 0;
        const uint64_t eff_efer = kHost64 ? in.efer : (in.efer & ~hw::kEferLme);
        if (paged && (eff_efer & hw::kEferLme)) {
            if (!(new_cr4 & hw::kCr4Pae)) return false;
            if ((in.cs.attrib & (hw::kSegLong | hw::kSegDefault32)) == (hw::kSegLong | hw::kSegDefault32)) return false;
        }
        const uint64_t new_efer = paged && (eff_efer & hw::kEferLme) ? (eff_efer | hw::kEferLma) : (eff_efer & ~hw::kEferLma);
        if ((new_cr4 & hw::kCr4Pcide) && !(new_efer & hw::kEferLma)) return false;
        if constexpr (kHost64) {
            if ((new_efer & hw::kEferLma) && !is_canonical(in.rip)) return false;
        }

        if (!load_vmcs(vcpu, cpu, cpu_loaded_pa)) return false;
        const uint64_t old_cr0 = guest_cr0(vcpu), old_cr3 = guest_cr3(vcpu), old_cr4 = guest_cr4(vcpu), old_efer = guest_efer(vcpu);
        const bool mode_changed =
            ((old_cr0 ^ in.cr0) & (hw::kCr0Pg | hw::kCr0Wp)) != 0 ||
            ((old_cr4 ^ in.cr4) & (hw::kCr4Pse | hw::kCr4Pae | hw::kCr4Pge | hw::kCr4Pcide | hw::kCr4Smep | hw::kCr4Smap)) != 0 ||
            ((old_efer ^ new_efer) & (hw::kEferLma | hw::kEferNxe)) != 0;
        const bool cr3_changed = old_cr3 != in.cr3;

        vcpu.regs.rax = word(in.rax); vcpu.regs.rbx = word(in.rbx); vcpu.regs.rcx = word(in.rcx); vcpu.regs.rdx = word(in.rdx);
        vcpu.regs.rsi = word(in.rsi); vcpu.regs.rdi = word(in.rdi); vcpu.regs.rbp = word(in.rbp); vmwrite(kVmcsGuestRsp, in.rsp);
        vcpu.regs.r8  = word(in.r8);  vcpu.regs.r9  = word(in.r9);  vcpu.regs.r10 = word(in.r10); vcpu.regs.r11 = word(in.r11);
        vcpu.regs.r12 = word(in.r12); vcpu.regs.r13 = word(in.r13); vcpu.regs.r14 = word(in.r14); vcpu.regs.r15 = word(in.r15);
        vmwrite(kVmcsGuestRip, in.rip);
        vmwrite(kVmcsGuestIntState, 0);
        vcpu.pending = 0;
        vcpu.pending_nmi = false;
        vcpu.sti_shadow = false;
        for_segs(in, [](uint32_t i, const abi::VmSeg& seg) {
            vmwrite(kVmcsGuestEsSel + i * 2u, seg.selector);
            vmwrite(kVmcsGuestEsBase + i * 2u, seg.base);
            vmwrite(kVmcsGuestEsLim + i * 2u, seg.limit);
            vmwrite(kVmcsGuestEsAr + i * 2u, seg_to_vmx_ar(seg.attrib));
        });
        vmwrite(kVmcsGuestGdtrBase, in.gdtr.base);
        vmwrite(kVmcsGuestGdtrLim, in.gdtr.limit);
        vmwrite(kVmcsGuestIdtrBase, in.idtr.base);
        vmwrite(kVmcsGuestIdtrLim, in.idtr.limit);
        set_mode(vcpu, in.cr0, in.cr3, in.cr4, in.efer, in.rflags);
        if (!vcpu.shadow.root && (mode_changed || cr3_changed)) {
            vcpu.flush_vpid = true;
            if (mode_changed) vcpu.flush_vpid_global = true;
        }
        return true;
    }

    static uint64_t VmxGuestRegs::* gpr(uint32_t i) { // not RSP
        static constexpr uint64_t VmxGuestRegs::* kRegs[] = {
            &VmxGuestRegs::rax, &VmxGuestRegs::rcx, &VmxGuestRegs::rdx, &VmxGuestRegs::rbx, nullptr, &VmxGuestRegs::rbp, &VmxGuestRegs::rsi, &VmxGuestRegs::rdi,
            &VmxGuestRegs::r8, &VmxGuestRegs::r9, &VmxGuestRegs::r10, &VmxGuestRegs::r11, &VmxGuestRegs::r12, &VmxGuestRegs::r13, &VmxGuestRegs::r14, &VmxGuestRegs::r15};
        return kRegs[i & 15u];
    }
    uint64_t read_gpr(const Vcpu& vcpu, uint32_t i) const { return (i & 15u) == 4u ? vmread(kVmcsGuestRsp) : vcpu.regs.*gpr(i); }
    void write_gpr(Vcpu& vcpu, uint32_t i, uint64_t v) {
        if ((i & 15u) == 4u) (void)vmwrite(kVmcsGuestRsp, v);
        else vcpu.regs.*gpr(i) = v;
    }

    // Cached post-exit VMCS values written/read by finish_insn() to avoid redundant vmreads in run_current() epilogue.
    struct ExitCache {
        uint64_t rip = 0, rflags = 0, int_state = 0;
        bool     have_rip = false, have_rflags = false, have_int_state = false;
    };

    // Moves the guest behind the instruction that caused the exit, which ends the shadow of an STI before it.
    static uint8_t finish_insn(ExitCache& ec) {
        const uint64_t len = vmread(kVmcsExitInstrLen);
        const uint64_t rip = vmread(kVmcsGuestRip) + len;
        vmwrite(kVmcsGuestRip, rip);
        ec.rip = rip;
        ec.have_rip = true;
        uint64_t int_state = vmread(kVmcsGuestIntState);
        if (int_state & kShadow) {
            int_state &= ~kShadow;
            vmwrite(kVmcsGuestIntState, int_state);
        }
        ec.int_state = int_state;
        ec.have_int_state = true;
        uint64_t rflags = vmread(kVmcsGuestRflags);
        if (rflags & hw::kEflagsRf) {
            rflags &= ~hw::kEflagsRf;
            vmwrite(kVmcsGuestRflags, rflags);
        }
        ec.rflags = rflags;
        ec.have_rflags = true;
        if (rflags & hw::kEflagsTf) vmwrite(kVmcsGuestPendingDbg, vmread(kVmcsGuestPendingDbg) | hw::kDr6Bs); // the CPU does not trap after intercepted ones
        return static_cast<uint8_t>(len);
    }

    bool irq_ready(const Vcpu& vcpu) const {
        const bool enabled = vcpu.vm86_emul ? (vcpu.vif && !vcpu.sti_shadow) : (vmread(kVmcsGuestRflags) & hw::kEflagsIf) != 0;
        return enabled && (vmread(kVmcsGuestIntState) & kShadow) == 0 && vcpu.pending == 0;
    }

    // Runs the guest up to an exit for the caller. Host interrupts stay pending until the host enables them.
    bool run(Vcpu& vcpu, uint32_t cpu, CpuVpids& vpids, uint64_t& cpu_loaded_pa, uint64_t host_fs_base, abi::VmRun* io,
             bool restore_tr = true, bool host_kgs_known = false, uint64_t host_kgs_val = 0) {
        if (!load_vmcs(vcpu, cpu, cpu_loaded_pa)) return false;
        return run_current(vcpu, cpu, vpids, host_fs_base, io, restore_tr, host_kgs_known, host_kgs_val);
    }

private:
    static size_t switched_msr_index(uint32_t msr) {
        for (size_t i = 0; i < kSwitchedCount; ++i) if (kSwitched[i] == msr) return i;
        return kSwitchedCount;
    }

    static void save_dr(uintptr_t* dr, uintptr_t& dr6) {
        asm volatile("mov %%dr0, %0; mov %%dr1, %1; mov %%dr2, %2; mov %%dr3, %3; mov %%dr6, %4"
                     : "=r"(dr[0]), "=r"(dr[1]), "=r"(dr[2]), "=r"(dr[3]), "=r"(dr6));
    }
    static void load_dr(const uintptr_t* dr, uintptr_t dr6) {
        asm volatile("mov %0, %%dr0; mov %1, %%dr1; mov %2, %%dr2; mov %3, %%dr3; mov %4, %%dr6"
                     : : "r"(dr[0]), "r"(dr[1]), "r"(dr[2]), "r"(dr[3]), "r"(dr6));
    }
    static uintptr_t read_dr7() {
        uintptr_t v = 0;
        asm volatile("mov %%dr7, %0" : "=r"(v));
        return v;
    }
    static void write_dr7(uintptr_t v) { asm volatile("mov %0, %%dr7" : : "r"(v)); }

    // A VM exit sets fixed limits; that of TR cuts off the I/O permission bitmap (SDM 3C, 28.5.2).
    static void restore_tables(const TablePtr& gdt, const TablePtr& idt, bool restore_tr) {
        asm volatile("lgdt %0; lidt %1" : : "m"(gdt), "m"(idt));
        if (!restore_tr) return;
        uint16_t tr = 0;
        asm volatile("str %0" : "=r"(tr));
        reinterpret_cast<volatile uint8_t*>(gdt.base)[(tr & ~7u) + 5u] &= static_cast<uint8_t>(~2u); // LTR takes no busy TSS
        asm volatile("ltr %0" : : "r"(tr) : "memory");
    }

    static void store_ept(uint64_t& entry, uint64_t v) {
        if constexpr (sizeof(uintptr_t) == 8) {
            __atomic_store_n(&entry, v, __ATOMIC_RELEASE);
        } else {
            auto* half = reinterpret_cast<uint32_t*>(&entry);
            __atomic_store_n(&half[0], 0u, __ATOMIC_RELEASE);
            __atomic_store_n(&half[1], static_cast<uint32_t>(v >> 32), __ATOMIC_RELEASE);
            __atomic_store_n(&half[0], static_cast<uint32_t>(v), __ATOMIC_RELEASE);
        }
    }

    enum class SplitNx : uint8_t { kDone, kNotPresent, kNoMem };

    // Split a 2 MiB NX huge page into 512 executable 4 KiB pages on an EPT instruction-fetch violation (CVE-2018-12207).
    SplitNx split_ept_nx(Vm& vm, uint64_t gpa) {
        if ((gpa >> 48) != 0) return SplitNx::kNotPresent;
        bool split_pde = false;
        SplitNx rc = SplitNx::kNotPresent;
        lock_ept(vm);
        uint64_t tbl = vm.ept_root_pa;
        for (int level = 3; level >= 0; --level) {
            uint64_t& entry = at<uint64_t>(tbl)[(gpa >> (12 + level * 9)) & 511u];
            if ((entry & kEptR) == 0) break;
            if (level == 1 && (entry & kEptLarge)) {
                if ((entry & kEptX) == 0) {
                    const uint64_t table = alloc_page();
                    if (table != 0) {
                        const uint64_t base = (entry & ~kEptLarge) | kEptX;
                        auto* pt = at<uint64_t>(table);
                        for (uint64_t i = 0; i < 512u; ++i) pt[i] = base + i * 4096u;
                        store_ept(entry, table | kEptR | kEptW | kEptX);
                        split_pde = true;
                        rc = SplitNx::kDone;
                    } else {
                        rc = SplitNx::kNoMem;
                    }
                } else {
                    rc = SplitNx::kDone; // another vCPU already split/made it executable
                }
                break;
            }
            if (level == 0) {
                if ((entry & kEptX) == 0) store_ept(entry, entry | kEptX);
                rc = SplitNx::kDone;
                break;
            }
            tbl = entry & kEptAddrMask;
        }
        unlock_ept(vm);
        if (split_pde) {
            __atomic_fetch_add(&vm.map_changes, 1u, __ATOMIC_SEQ_CST);
            invept_vm(vm);
        }
        return rc;
    }

    bool run_current(Vcpu& vcpu, uint32_t cpu, CpuVpids& vpids, uint64_t host_fs_base, abi::VmRun* io,
                     bool restore_tr, bool host_kgs_known, uint64_t host_kgs_val) {
        if (io->flags & abi::kVmRunGprs) {
            vcpu.regs.rax = word(io->rax); vcpu.regs.rbx = word(io->rbx); vcpu.regs.rcx = word(io->rcx); vcpu.regs.rdx = word(io->rdx);
            vmwrite(kVmcsGuestRip, io->rip);
        }
        vcpu.cr8 = io->cr8 & 0xFu;
        if (io->event & abi::kVmEventValid) {
            if ((io->event & 0x700u) == (abi::kVmEventNmi & 0x700u)) {
                vcpu.pending_nmi = true;
            } else {
                if (vcpu.pending != 0 || ((io->event & 0x700u) == 0 && !irq_ready(vcpu))) return false;
                vcpu.pending = (io->event & kEventMask) | (static_cast<uint64_t>(io->event_error) << 32);
            }
        }
        bool fresh_vpid = false;
        if (vpid_available && (vcpu.cpu != cpu || vcpu.vpid == 0 || vcpu.vpid_round != vpids.round)) {
            if (vpids.next == 0 || vpids.next >= 0x10000u) {
                vpids.next = 1u;
                ++vpids.round;
                invvpid_all();
            }
            vcpu.vpid = static_cast<uint16_t>(vpids.next++);
            vcpu.vpid_round = vpids.round;
            vmwrite(kVmcsVpid, vcpu.vpid);
            vcpu.flush_vpid = false;
            vcpu.flush_vpid_global = false;
            fresh_vpid = true;
        }
        if (const uint32_t changes = __atomic_load_n(&vcpu.vm->map_changes, __ATOMIC_SEQ_CST); vcpu.cpu != cpu || vcpu.map_changes != changes) {
            if (ept_available) {
                invept_vm(*vcpu.vm);
            } else {
                if (vcpu.map_changes != changes) flush_shadow(vcpu, true);
                if (!fresh_vpid) invvpid(vcpu.vpid, false);
                vcpu.flush_vpid = false;
                vcpu.flush_vpid_global = false;
            }
            vcpu.cpu = cpu, vcpu.map_changes = changes;
        }
        write_host_state(vcpu, cpu, host_fs_base);
        const bool window = (io->flags & abi::kVmRunIrqWindow) != 0;
        uint32_t internal_exits = 0;
        uint64_t host_kgs = host_kgs_val;
        const uint64_t host_tsc_aux = static_cast<uint64_t>(cpu);
        bool syscall_msrs_loaded = false, entered = false, dr_loaded = false, cr2_loaded = false;
        uint32_t host_vec = 0;
        uintptr_t host_dr[4]{}, host_dr6 = 0, host_dr7 = 0x400u, loaded_cr2 = 0;
        ExitCache ec{};
        if (rdtscp_available && vcpu.tsc_aux != host_tsc_aux) wrmsr(hw::kMsrTscAux, vcpu.tsc_aux);
        for (;;) {
            ec = ExitCache{};
            bool want_nmi_window = false;
            if (vcpu.pending_nmi) {
                if (vcpu.pending == 0 && (vcpu.vm86_emul || (vmread(kVmcsGuestIntState) & (kIntStateMovSs | kIntStateNmiBlock)) == 0)) {
                    vcpu.pending = abi::kVmEventNmi | hw::kVecNmi;
                    vcpu.pending_nmi = false;
                } else if (!vcpu.vm86_emul && virt_nmi && (proc_ctls_hi & kProcNmiWindow)) {
                    want_nmi_window = true;
                }
            }
            if (window && vcpu.vm86_emul && irq_ready(vcpu)) {
                io->exit = abi::VmExit{};
                io->exit.reason = abi::kVmExitIntr;
                break;
            }
            const uint32_t want_proc = (vcpu.proc_ctls & ~(kProcIntrWindow | kProcNmiWindow | kProcMovDr)) |
                                       (window && (!vcpu.vm86_emul || (vcpu.vif && vcpu.sti_shadow)) ? kProcIntrWindow : 0u) |
                                       (want_nmi_window ? kProcNmiWindow : 0u) |
                                       (!vcpu.uses_dr ? kProcMovDr : 0u);
            const uint32_t new_proc = (want_proc | proc_ctls_lo) & proc_ctls_hi;
            if (new_proc != vcpu.proc_ctls) {
                vmwrite(kVmcsProcCtls, new_proc);
                vcpu.proc_ctls = new_proc;
            }
            if (vcpu.flush_vpid) {
                if (vpid_available && vcpu.vpid != 0) invvpid(vcpu.vpid, !vcpu.flush_vpid_global);
                vcpu.flush_vpid = false;
                vcpu.flush_vpid_global = false;
            }
            if (vcpu.pending != 0 && vcpu.vm86_emul && !reflect(vcpu, &io->exit)) {
                break;
            }
            if constexpr (kHost64) {
                if (vcpu.uses_syscall_msrs && !syscall_msrs_loaded) {
                    if (!host_kgs_known) host_kgs = rdmsr(hw::kMsrKernelGsBase);
                    for (size_t m = 0; m < 4u; ++m) {
                        if (m == 2u) {
                            if (!vpids.cstar_valid || vpids.cstar != vcpu.guest_msrs[2]) {
                                wrmsr(hw::kMsrCstar, vcpu.guest_msrs[2]);
                                vpids.cstar = vcpu.guest_msrs[2];
                                vpids.cstar_valid = true;
                            }
                        } else if (vcpu.guest_msrs[m] != host_msrs[m]) {
                            wrmsr(kSwitched[m], vcpu.guest_msrs[m]);
                        }
                    }
                    if (vcpu.guest_msrs[4] != host_kgs) wrmsr(hw::kMsrKernelGsBase, vcpu.guest_msrs[4]);
                    if (!vcpu.msr_bitmap_lm) {
                        vmwrite(kVmcsMsrBitmap, msr_bitmap_lm_pa);
                        vcpu.msr_bitmap_lm = true;
                    }
                    syscall_msrs_loaded = true;
                }
            } else {
                (void)host_kgs_known;
            }
            if (vcpu.pending != 0) {
                vmwrite(kVmcsEntryIntInfo, vcpu.pending & kEventMask);
                if (vcpu.pending & abi::kVmEventError) vmwrite(kVmcsEntryIntError, vcpu.pending >> 32);
                vcpu.pending = 0;
                vcpu.entry_int_dirty = true;
            } else if (vcpu.entry_int_dirty) {
                vmwrite(kVmcsEntryIntInfo, 0u);
                vcpu.entry_int_dirty = false;
            }
            if (const uintptr_t want_cr2 = word(vcpu.cr2); !cr2_loaded || want_cr2 != loaded_cr2) {
                asm volatile("mov %0, %%cr2" : : "r"(want_cr2));
                loaded_cr2 = want_cr2;
                cr2_loaded = true;
            }
            if (vcpu.uses_dr && !dr_loaded) {
                if (!entered) host_dr7 = read_dr7();
                save_dr(host_dr, host_dr6);
                load_dr(vcpu.dr, vcpu.dr6);
                dr_loaded = true;
            }
            const bool ok = hal_vmx_vmenter(&vcpu.regs, vcpu.launched ? 1u : 0u);
            entered |= ok;
            loaded_cr2 = read_cr2();
            vcpu.cr2 = loaded_cr2;
            if (!ok) {
                io->exit = abi::VmExit{};
                io->exit.reason = abi::kVmExitVendor;
                io->exit.vendor_code = ~0ULL;
                io->exit.vendor_info1 = vmread(kVmcsInstrErr);
                break;
            }
            vcpu.launched = true;
            const uint32_t full_reason = static_cast<uint32_t>(vmread(kVmcsExitReason));
            const uint32_t raw_reason = full_reason & 0xFFFFu;
            if (full_reason & (1u << 31)) {
                // SDM 3C 26.7: VM-entry failures do NOT clear bit 31 of VMCS_ENTRY_INT_INFO.
                vcpu.entry_int_dirty = true;
                io->exit = abi::VmExit{};
                io->exit.vendor_code = raw_reason;
                io->exit.vendor_info1 = vmread(kVmcsExitQual);
                io->exit.reason = abi::kVmExitVendor;
                break;
            }
            vcpu.entry_int_dirty = false; // Normal VM-exit clears bit 31 of VMCS_ENTRY_INT_INFO
            if (vcpu.vm86_emul && vcpu.sti_shadow && (vmread(kVmcsGuestIntState) & 1u) == 0) vcpu.sti_shadow = false;
            const uint64_t vectoring = vmread(kVmcsIdtVecInfo);
            if (vectoring & abi::kVmEventValid) {
                vcpu.pending = (vectoring & kEventMask) | ((vectoring & abi::kVmEventError) ? vmread(kVmcsIdtVecError) << 32 : 0u);
                vmwrite(kVmcsEntryInstrLen, vmread(kVmcsExitInstrLen)); // for software interrupts
            }
            if (!resume_after(vcpu, raw_reason, &io->exit, syscall_msrs_loaded, dr_loaded, host_vec, ec, vpids)) break;
            if (host_vec != 0) break;
            if (++internal_exits >= kMaxInternalExits) {
                io->exit = abi::VmExit{};
                io->exit.reason = abi::kVmExitIntr;
                break;
            }
        }
        if (dr_loaded) {
            save_dr(vcpu.dr, vcpu.dr6);
            load_dr(host_dr, host_dr6);
            if (host_dr7 != 0x400u) write_dr7(host_dr7);
        }
        if (rdtscp_available && vcpu.tsc_aux != host_tsc_aux) wrmsr(hw::kMsrTscAux, host_tsc_aux);
        if constexpr (kHost64) {
            if (syscall_msrs_loaded) {
                vcpu.guest_msrs[4] = rdmsr(hw::kMsrKernelGsBase);
                for (size_t m = 0; m < 4u; ++m) {
                    if (m != 2u && vcpu.guest_msrs[m] != host_msrs[m]) wrmsr(kSwitched[m], host_msrs[m]);
                }
                if (vcpu.guest_msrs[4] != host_kgs) wrmsr(hw::kMsrKernelGsBase, host_kgs);
            }
        } else {
            (void)host_kgs;
            (void)syscall_msrs_loaded;
        }
        if (entered) restore_tables(vcpu.host_gdtr, vcpu.host_idtr, restore_tr);
        if (host_vec == hw::kVecNmi) asm volatile("int $2");
        else if (host_vec == hw::kVecMc) asm volatile("int $18");
        io->rax = vcpu.regs.rax; io->rbx = vcpu.regs.rbx; io->rcx = vcpu.regs.rcx; io->rdx = vcpu.regs.rdx;
        io->rip = ec.have_rip ? ec.rip : vmread(kVmcsGuestRip);
        const uint64_t raw_rflags = ec.have_rflags ? ec.rflags : vmread(kVmcsGuestRflags);
        io->rflags = vcpu.vm86_emul ? (raw_rflags & ~(hw::kEflagsIf | hw::kEflagsVm)) | (vcpu.vif ? hw::kEflagsIf : 0u) | vcpu.kept : raw_rflags;
        // CR4.OSXSAVE is always masked in set_mode, so the shadow is authoritative.
        if (io->exit.reason == abi::kVmExitCpuid && static_cast<uint32_t>(io->rax) == 1u)
            io->osxsave = (vmread(kVmcsCr4Shadow) & hw::kCr4Osxsave) ? 2u : 1u;
        io->cr8 = static_cast<uint8_t>(vcpu.cr8 & 0xFu);
        const bool irq_en = vcpu.vm86_emul ? (vcpu.vif && !vcpu.sti_shadow) : (raw_rflags & hw::kEflagsIf) != 0;
        io->exit.irq_ready = (irq_en && vcpu.pending == 0 && ((ec.have_int_state ? ec.int_state : vmread(kVmcsGuestIntState)) & kShadow) == 0) ? 1u : 0u;
        return true;
    }

    static uintptr_t read_cr2() {
        uintptr_t v = 0;
        asm volatile("mov %%cr2, %0" : "=r"(v));
        return v;
    }

    // Raises a page fault; one during the delivery of another becomes a double fault, then a triple fault (SDM 3A, 6.15).
    static bool raise_page_fault(Vcpu& vcpu, uint64_t va, uint32_t error) {
        constexpr uint32_t kFault = static_cast<uint32_t>(abi::kVmEventFault);
        const uint32_t during = static_cast<uint32_t>(vcpu.pending) & ~abi::kVmEventError;
        if (during == (kFault | hw::kVecDf)) return false;
        const bool twice = during == (kFault | hw::kVecPf);
        vcpu.cr2 = va;
        vcpu.pending = abi::kVmEventFault | abi::kVmEventError | (twice ? hw::kVecDf : hw::kVecPf) | static_cast<uint64_t>(twice ? 0u : error) << 32;
        return true;
    }

    // A page fault on the shadow tables; true if it needs nothing from the caller
    bool page_fault(Vcpu& vcpu, uint32_t va, uint32_t code, abi::VmExit* out) {
        ShadowMemory memory{*this, *vcpu.vm};
        const GuestPaging paging{guest_cr0(vcpu), vcpu.cr3, guest_cr4(vcpu)};
        const uint32_t access = code & (ShadowTables::kWrite | ShadowTables::kUser);
        uint32_t error = 0;
        uint64_t gpa = 0;
        bool mmio_write = false, replaced = false;
        ShadowTables::Fill fill = vcpu.shadow.fill(memory, paging, va, access, error, gpa, mmio_write, replaced);
        if (fill == ShadowTables::Fill::kNoMemory) {
            flush_shadow(vcpu, true);
            invvpid(vcpu.vpid, false);
            fill = vcpu.shadow.fill(memory, paging, va, access, error, gpa, mmio_write, replaced);
        }
        switch (fill) {
        case ShadowTables::Fill::kDone:
            if (replaced && vpid_available) invvpid_addr(vcpu.vpid, va);
            return true;
        case ShadowTables::Fill::kGuestFault:
            if (raise_page_fault(vcpu, va, error)) return true;
            out->reason = abi::kVmExitShutdown;
            return false;
        case ShadowTables::Fill::kMmio:
            out->reason = abi::kVmExitMmio;
            out->mmio_gpa = gpa;
            out->io_is_in = mmio_write ? 0u : 1u;
            return false;
        case ShadowTables::Fill::kNoMemory:
            break;
        }
        out->reason = abi::kVmExitVendor;
        return false;
    }

    // MSRs that the CPU has in the VMCS or switches by itself, on one without the controls for that.
    // Returns 0 = not handled, 1 = handled (advance RIP), 2 = faulted (#GP(0) queued, do not advance RIP).
    int msr_access(Vcpu& vcpu, bool read) {
        const uint32_t msr = static_cast<uint32_t>(vcpu.regs.rcx);
        const uint32_t field = msr == hw::kMsrSysenterCs ? kVmcsGuestSysenterCs : msr == hw::kMsrSysenterEsp ? kVmcsGuestSysenterEsp : msr == hw::kMsrSysenterEip ? kVmcsGuestSysenterEip : 0u;
        if (field == 0 && msr != hw::kMsrPat) return 0;
        const uint64_t in = (vcpu.regs.rax & 0xFFFFFFFFu) | vcpu.regs.rdx << 32;
        if (read) {
            const uint64_t v = field ? vmread(field) : vcpu.pat;
            vcpu.regs.rax = v & 0xFFFFFFFFu;
            vcpu.regs.rdx = v >> 32;
        } else if (field) {
            if constexpr (kHost64) {
                if ((field == kVmcsGuestSysenterEsp || field == kVmcsGuestSysenterEip) && !is_canonical(in)) {
                    vcpu.pending = abi::kVmEventFault | abi::kVmEventError | hw::kVecGp;
                    return 2;
                }
            }
            vmwrite(field, in);
        } else {
            if (!valid_pat(in)) {
                vcpu.pending = abi::kVmEventFault | abi::kVmEventError | hw::kVecGp;
                return 2;
            }
            vcpu.pat = in;
        }
        return 1;
    }

    // Guest-VM86: enters the guest's real-mode handler of the pending event.
    bool reflect(Vcpu& vcpu, abi::VmExit* out) {
        const Vm86Memory memory{*this, *vcpu.vm};
        auto m = monitor(vcpu, memory);
        if (!m.interrupt(static_cast<uint32_t>(vcpu.pending & 0xFFu))) {
            *out = abi::VmExit{};
            out->reason = abi::kVmExitMmio;
            out->mmio_gpa = m.fault_gpa;
            out->io_is_in = m.fault_write ? 0u : 1u;
            return false;
        }
        vcpu.pending = 0;
        put_back(vcpu, m);
        return true;
    }

    // Fills in the exit; true if it needs nothing from the caller.
    bool resume_after(Vcpu& vcpu, uint32_t raw_reason, abi::VmExit* out, bool syscall_msrs_loaded, bool dr_loaded, uint32_t& host_vec, ExitCache& ec, CpuVpids& vpids) {
        *out = abi::VmExit{};
        out->vendor_code = raw_reason;

        // Pre-Westmere VT-x: handle #GP in guest-VM86 real-mode emulation
        if (raw_reason == kExitException && vcpu.vm86_emul && (vmread(kVmcsExitIntInfo) & 0xFFu) == hw::kVecGp) {
            vcpu.pending = 0; // at most the INT n emulated here, all others go through reflect()
            const Vm86Memory memory{*this, *vcpu.vm};
            auto m = monitor(vcpu, memory);
            const bool done = m.emulate(out);
            put_back(vcpu, m);
            return done || (out->reason == abi::kVmExitVendor && system_insn(vcpu, memory, out));
        }

        switch (raw_reason) {
        case kExitException: {
            const uint32_t info = static_cast<uint32_t>(vmread(kVmcsExitIntInfo)), vector = info & 0xFFu;
            if (vector == hw::kVecMf) { // the CPU itself runs with NE set
                out->reason = abi::kVmExitFpu;
                return false;
            }
            if (vector == hw::kVecPf) {
                const uint64_t qual = vmread(kVmcsExitQual);
                out->vendor_info1 = qual;
                return page_fault(vcpu, static_cast<uint32_t>(qual), static_cast<uint32_t>(vmread(kVmcsExitIntError)), out);
            }
            if (vector == hw::kVecNmi || vector == hw::kVecMc) {
                host_vec = vector;
                return false;
            }
            if (vector == hw::kVecDb) {
                // SDM 3C 27.2.1: #DB VM-exit reports status in Exit Qualification without updating hardware DR6.
                const uint64_t qual = vmread(kVmcsExitQual);
                if (dr_loaded) {
                    uintptr_t cur_dr6 = 0;
                    asm volatile("mov %%dr6, %0" : "=r"(cur_dr6));
                    cur_dr6 = static_cast<uintptr_t>((cur_dr6 & ~0xFull) | (qual & 0x600Full) | 0xFFFF0FF0u);
                    asm volatile("mov %0, %%dr6" : : "r"(cur_dr6));
                    vcpu.dr6 = cur_dr6;
                } else {
                    vcpu.dr6 = static_cast<uintptr_t>((vcpu.dr6 & ~0xFull) | (qual & 0x600Full) | 0xFFFF0FF0u);
                    vcpu.uses_dr = true;
                }
            }
            if (vcpu.pending == 0) {
                vcpu.pending = (info & kEventMask) | ((info & abi::kVmEventError) ? vmread(kVmcsExitIntError) << 32 : 0u);
                if ((info & 0x700u) >= 0x400u) vmwrite(kVmcsEntryInstrLen, vmread(kVmcsExitInstrLen));
            }
            return true;
        }
        case kExitNmiWindow:
            return true;
        case kExitExtInt:
        case kExitIntrWindow:
            out->reason = abi::kVmExitIntr;
            return false;
        case kExitPause:
            (void)finish_insn(ec);
            out->reason = abi::kVmExitIntr;
            return false;
        case kExitXsetbv:
            if (vcpu.xsave.set(guest_cr4(vcpu), vmread(kVmcsGuestCsSel) & 3u, vcpu.regs.rcx,
                               vcpu.regs.rax, vcpu.regs.rdx, vcpu.pending)) (void)finish_insn(ec);
            return true;
        case kExitTripleFault:
            out->reason = abi::kVmExitShutdown;
            return false;
        case kExitCpuid:
            out->reason = abi::kVmExitCpuid;
            out->insn_len = finish_insn(ec);
            return false;
        case kExitHlt:
            out->reason = abi::kVmExitHlt;
            out->insn_len = finish_insn(ec);
            return false;
        case kExitVmcall:
            out->reason = abi::kVmExitVmmcall;
            out->insn_len = finish_insn(ec);
            return false;
        case kExitInvd: // would drop dirty lines of the host
        case kExitWbinvd: // would stall all CPUs flushing host caches
            (void)finish_insn(ec);
            return true;
        case kExitRdpmc:
            vcpu.pending = abi::kVmEventFault | abi::kVmEventError | hw::kVecGp;
            return true;
        case kExitCr: {
            const uint64_t qual = vmread(kVmcsExitQual);
            out->vendor_info1 = qual;
            const uint64_t prev_pending = vcpu.pending;
            if (!cr_access(vcpu, qual)) break;
            if (vcpu.pending == prev_pending) (void)finish_insn(ec);
            return true;
        }
        case kExitInvlpg: {
            const uint64_t qual = vmread(kVmcsExitQual);
            ShadowMemory memory{*this, *vcpu.vm};
            if (vcpu.shadow.invalidate(memory, static_cast<uint32_t>(qual))) invvpid(vcpu.vpid, false);
            else invvpid_addr(vcpu.vpid, qual);
            (void)finish_insn(ec);
            return true;
        }
        case kExitDr:
            vcpu.uses_dr = true;
            return true;
        case kExitIo: {
            const uint64_t qual = vmread(kVmcsExitQual);
            out->vendor_info1 = qual;
            out->reason = abi::kVmExitIo;
            if (qual & (1u << 4)) return false; // string instruction
            out->io_size = static_cast<uint8_t>((qual & 7u) + 1u);
            out->io_is_in = static_cast<uint8_t>((qual >> 3) & 1u);
            out->io_port = static_cast<uint32_t>((qual >> 16) & 0xFFFFu);
            out->io_data = static_cast<uint32_t>(vcpu.regs.rax);
            out->insn_len = finish_insn(ec);
            return false;
        }
        case kExitRdmsr:
        case kExitWrmsr: {
            const uint32_t msr = static_cast<uint32_t>(vcpu.regs.rcx);
            if (rdtscp_available && raw_reason == kExitWrmsr && msr == hw::kMsrTscAux) {
                const uint64_t val = (vcpu.regs.rax & 0xFFFFFFFFu) | (vcpu.regs.rdx << 32);
                if ((val >> 32) != 0) {
                    vcpu.pending = abi::kVmEventFault | abi::kVmEventError | hw::kVecGp;
                    return true;
                }
                vcpu.tsc_aux = val;
                wrmsr(hw::kMsrTscAux, val);
                (void)finish_insn(ec);
                return true;
            }
            if constexpr (kHost64) {
                const size_t sidx = switched_msr_index(msr);
                if (sidx < kSwitchedCount) {
                    if (raw_reason == kExitWrmsr && sidx < 4u) {
                        const uint64_t val = (vcpu.regs.rax & 0xFFFFFFFFu) | (vcpu.regs.rdx << 32);
                        if (((sidx == 1u || sidx == 2u) && !is_canonical(val)) || (sidx == 3u && (val >> 32) != 0)) {
                            vcpu.pending = abi::kVmEventFault | abi::kVmEventError | hw::kVecGp;
                            return true;
                        }
                        vcpu.guest_msrs[sidx] = val;
                        if (syscall_msrs_loaded) {
                            wrmsr(kSwitched[sidx], val);
                            if (sidx == 2u) {
                                vpids.cstar = val;
                                vpids.cstar_valid = true;
                            }
                        }
                        vcpu.uses_syscall_msrs = true;
                        (void)finish_insn(ec);
                        return true;
                    }
                    if (!vcpu.uses_syscall_msrs) {
                        // Activate lazy syscall MSR switching and let the guest re-execute the instruction natively.
                        vcpu.uses_syscall_msrs = true;
                        return true;
                    }
                }
            } else {
                (void)syscall_msrs_loaded;
                (void)vpids;
            }
            if (const int mrc = msr_access(vcpu, raw_reason == kExitRdmsr); mrc != 0) {
                if (mrc == 1) (void)finish_insn(ec);
                return true;
            }
            out->reason = abi::kVmExitMsr;
            out->io_is_in = raw_reason == kExitRdmsr ? 1u : 0u;
            out->mmio_gpa = msr;
            out->insn_len = finish_insn(ec);
            return false;
        }
        case kExitEpt: {
            const uint64_t qual = vmread(kVmcsExitQual);
            const uint64_t gpa = vmread(kVmcsGuestPhysAddr);
            out->vendor_info1 = qual;
            out->vendor_info2 = gpa;
            if (nx_huge_pages && (qual & (2u | 4u | 8u | 32u)) == (4u | 8u)) {
                const SplitNx rc = split_ept_nx(*vcpu.vm, gpa);
                if (rc == SplitNx::kDone) return true;
                if (rc == SplitNx::kNoMem) {
                    out->reason = abi::kVmExitVendor;
                    return false;
                }
            }
            out->reason = abi::kVmExitMmio;
            out->mmio_gpa = gpa;
            out->io_is_in = (qual & 2u) ? 0u : 1u;
            return false;
        }
        default:
            if ((raw_reason >= kExitVmxFirst && raw_reason <= kExitVmxLast) || raw_reason == kExitGetsec || raw_reason == kExitMwaitInsn ||
                raw_reason == kExitMonitorInsn || raw_reason == kExitInvept || raw_reason == kExitInvvpid) {
                vcpu.pending = abi::kVmEventFault | hw::kVecUd; // CPUID does not report them
                return true;
            }
            out->vendor_info1 = vmread(kVmcsExitQual);
            break;
        }
        out->reason = abi::kVmExitVendor;
        return false;
    }

    // MOV to CR0 and CR4 that changes a bit VMX operation wants set, and all of CR8
    bool change_cr0(Vcpu& vcpu, uint64_t cr0) {
        set_mode(vcpu, cr0, guest_cr3(vcpu), guest_cr4(vcpu), guest_efer(vcpu), guest_rflags(vcpu));
        return true;
    }

    bool cr_access(Vcpu& vcpu, uint64_t qual) {
        const uint32_t cr = static_cast<uint32_t>(qual & 15u), access = static_cast<uint32_t>((qual >> 4) & 3u), reg = static_cast<uint32_t>((qual >> 8) & 15u);
        constexpr uint32_t kTo = 0, kFrom = 1, kClts = 2, kLmsw = 3;
        if (access == kFrom && (cr == 8u || cr == 3u)) {
            write_gpr(vcpu, reg, cr == 8u ? vcpu.cr8 : guest_cr3(vcpu));
            return true;
        }
        if (access != kTo && access != kClts && access != kLmsw) return false;
        uint64_t v = access == kTo ? read_gpr(vcpu, reg) : 0u;
        uint64_t cr0 = guest_cr0(vcpu), cr3 = guest_cr3(vcpu), cr4 = guest_cr4(vcpu);
        const uint64_t old_cr0 = cr0, old_cr4 = cr4, efer = guest_efer(vcpu);
        if (access == kClts) cr0 &= ~hw::kCr0Ts;
        else if (access == kLmsw) cr0 = (cr0 & ~0xEULL) | (qual >> 16 & 15u);
        else if (cr == 8u) {
            if ((v >> 4) != 0) {
                vcpu.pending = abi::kVmEventFault | abi::kVmEventError | hw::kVecGp;
                return true;
            }
            vcpu.cr8 = v;
            return true;
        } else if (cr == 2u) {
            vcpu.cr2 = v;
            return true;
        } else if (cr == 0u) {
            const bool cs_long = (vmread(kVmcsGuestCsAr) & (1u << 13)) != 0;
            if ((v >> 32) != 0 || ((v & hw::kCr0Pg) && !(v & hw::kCr0Pe)) ||
                ((v & kCr0Nw) && !(v & kCr0Cd)) ||
                ((v & hw::kCr0Pg) && !(old_cr0 & hw::kCr0Pg) && (efer & hw::kEferLme) && (!(cr4 & hw::kCr4Pae) || cs_long)) ||
                (!(v & hw::kCr0Pg) && (old_cr0 & hw::kCr0Pg) && ((cr4 & hw::kCr4Pcide) || ((efer & hw::kEferLma) && cs_long)))) {
                vcpu.pending = abi::kVmEventFault | abi::kVmEventError | hw::kVecGp;
                return true;
            }
            cr0 = v;
        } else if (cr == 3u) cr3 = v & ~(1ULL << 63);
        else if (cr == 4u) {
            const uint64_t allowed_cr4 = cr4_fixed1 & ~(hw::kCr4Vmxe | vcpu.xsave.forbidden());
            if ((v & ~allowed_cr4) != 0 ||
                ((v & hw::kCr4Pcide) && !(efer & hw::kEferLma)) ||
                ((v & hw::kCr4Pcide) && !(old_cr4 & hw::kCr4Pcide) && (cr3 & 0xFFFu) != 0) ||
                (!(v & hw::kCr4Pae) && (efer & hw::kEferLma))) {
                vcpu.pending = abi::kVmEventFault | abi::kVmEventError | hw::kVecGp;
                return true;
            }
            cr4 = v;
        } else return false;
        if (cr == 3u && vcpu.shadow.root) {
            vcpu.cr3 = cr3;
            flush_shadow(vcpu, false);
            vcpu.flush_vpid = true;
            return true;
        }
        if (cr == 3u && vcpu.unpaged) {
            vcpu.cr3 = cr3;
            return true;
        }
        const bool was_vm86 = vcpu.vm86_emul;
        set_mode(vcpu, cr0, cr3, cr4, efer, guest_rflags(vcpu));
        if (!vcpu.shadow.root &&
            (((old_cr0 ^ cr0) & (hw::kCr0Pg | hw::kCr0Wp)) != 0 ||
             ((old_cr4 ^ cr4) & (hw::kCr4Pse | hw::kCr4Pae | hw::kCr4Pge | hw::kCr4Pcide | hw::kCr4Smep | hw::kCr4Smap)) != 0)) {
            vcpu.flush_vpid = true;
            vcpu.flush_vpid_global = true;
        }
        if (was_vm86 && !vcpu.vm86_emul) { // the segments of real mode stay loaded, for VM entry with an RPL of 0
            set_seg_attribs(0x9Bu, 0x93u);
            for (uint32_t i = 0; i < 6u; ++i) vmwrite(kVmcsGuestEsSel + i * 2u, vmread(kVmcsGuestEsSel + i * 2u) & ~3ULL);
        }
        return true;
    }

    // Real mode as VM86: the privileged instructions behind 0F, by which a guest gets into protected mode (SDM 2A, 2.1)
    bool system_insn(Vcpu& vcpu, const Vm86Memory& memory, abi::VmExit* out) {
        enum : uint32_t { kEs, kCs, kSs, kDs, kFs, kGs, kNone };
        enum : uint32_t { kCx = 1, kBx = 3, kBp = 5, kSi = 6, kDi = 7 };
        const uint32_t start = low(kVmcsGuestRip);
        uint32_t len = 0, seg = kNone;
        bool wide = false, address32 = false, ok = true;
        auto load = [&](uint32_t s, uint32_t offset, uint32_t bytes) {
            uint32_t v = 0;
            for (uint32_t i = 0; i < bytes; ++i) {
                uint8_t b = 0;
                ok = ok && memory.read(static_cast<uint32_t>(vmread(kVmcsGuestEsBase + s * 2u)) + ((offset + i) & 0xFFFFu), b);
                v |= static_cast<uint32_t>(b) << i * 8u;
            }
            return v;
        };
        auto fetch = [&](uint32_t bytes) {
            const uint32_t v = load(kCs, start + len, bytes);
            len += bytes;
            return v;
        };
        auto reg = [&](uint32_t n) { return static_cast<uint32_t>(read_gpr(vcpu, n)); };
        uint32_t op = fetch(1);
        for (constexpr uint32_t kLongest = 15; ok && len < kLongest; op = fetch(1)) {
            if (op == 0x66u) wide = true;
            else if (op == 0x67u) address32 = true;
            else if ((op & 0xE7u) == 0x26u) seg = op >> 3 & 3u;
            else if (op == 0x64u || op == 0x65u) seg = op - 0x64u + kFs;
            else break;
        }
        if (!ok || op != 0x0Fu) return false;
        op = fetch(1);
        auto finish = [&] {
            vcpu.sti_shadow = false;
            vmwrite(kVmcsGuestRip, (start + len) & 0xFFFFu);
            const uint64_t int_state = vmread(kVmcsGuestIntState);
            if (int_state & kShadow) vmwrite(kVmcsGuestIntState, int_state & ~kShadow);
            *out = abi::VmExit{};
            if (vmread(kVmcsGuestRflags) & hw::kEflagsTf) {
                if (vcpu.vm86_emul) {
                    vcpu.pending = abi::kVmEventFault | hw::kVecDb;
                    return reflect(vcpu, out);
                }
                vmwrite(kVmcsGuestPendingDbg, vmread(kVmcsGuestPendingDbg) | hw::kDr6Bs);
            }
            return true;
        };
        if (!ok) return false;
        if (op == 0x08u || op == 0x09u) return finish(); // INVD WBINVD
        if (op == 0x06u) return finish() && change_cr0(vcpu, guest_cr0(vcpu) & ~static_cast<uint64_t>(hw::kCr0Ts)); // CLTS
        if (op == 0x30u || op == 0x32u) { // WRMSR RDMSR
            const bool in = op == 0x32u;
            if (const int mrc = msr_access(vcpu, in); mrc != 0) {
                return mrc == 1 ? finish() : true;
            }
            (void)finish();
            out->reason = abi::kVmExitMsr;
            out->io_is_in = in ? 1u : 0u;
            out->mmio_gpa = reg(kCx);
            out->insn_len = static_cast<uint8_t>(len);
            return false;
        }
        if (op != 0x01u && op != 0x20u && op != 0x22u) return false;
        const uint32_t modrm = fetch(1), mod = modrm >> 6, field = modrm >> 3 & 7u, rm = modrm & 7u;
        if (op != 0x01u) { // MOV from and to a control register
            if (!ok) return false;
            if (op == 0x22u) {
                const uint64_t prev_pending = vcpu.pending;
                if (!cr_access(vcpu, field | rm << 8)) return false;
                return vcpu.pending != prev_pending ? true : finish();
            }
            if (field != 0u && field != 2u && field != 3u && field != 4u) return false;
            const uint64_t v = field == 0u ? guest_cr0(vcpu) : field == 2u ? vcpu.cr2 : field == 3u ? guest_cr3(vcpu) : guest_cr4(vcpu);
            write_gpr(vcpu, rm, v);
            return finish();
        }
        uint32_t at = 0, base = kNone;
        if (mod != 3u && !address32) {
            constexpr uint8_t kBase[8] = {kBx, kBx, kBp, kBp, kSi, kDi, kBp, kBx}, kNoIndex = 0xFF, kIndex[8] = {kSi, kDi, kSi, kDi, kNoIndex, kNoIndex, kNoIndex, kNoIndex};
            if (mod != 0u || rm != 6u) base = kBase[rm], at = reg(base) + (kIndex[rm] != kNoIndex ? reg(kIndex[rm]) : 0u);
            at += mod == 1u ? static_cast<uint32_t>(static_cast<int8_t>(fetch(1))) : mod == 2u || base == kNone ? fetch(2) : 0u;
            at &= 0xFFFFu;
        } else if (mod != 3u) {
            base = rm;
            if (rm == 4u) {
                const uint32_t sib = fetch(1), index = sib >> 3 & 7u;
                base = sib & 7u;
                if (index != 4u) at = reg(index) << (sib >> 6);
            }
            const bool absolute = mod == 0u && base == kBp;
            if (!absolute) at += reg(base);
            at += mod == 1u ? static_cast<uint32_t>(static_cast<int8_t>(fetch(1))) : mod == 2u || absolute ? fetch(4) : 0u;
            if (absolute) base = kNone;
            if (at > 0xFFFFu) return false;
        }
        if (seg == kNone) seg = base == kBp || (address32 && base == 4u) ? kSs : kDs;
        if (field == 6u) { // LMSW
            const uint32_t v = mod == 3u ? reg(rm) : load(seg, at, 2);
            return ok && cr_access(vcpu, 3u << 4 | (v & 15u) << 16) && finish();
        }
        if ((field != 2u && field != 3u) || mod == 3u) return false;
        const uint32_t limit = load(seg, at, 2), table = load(seg, at + 2u, 4) & (wide ? ~0u : 0xFFFFFFu); // LGDT LIDT
        if (!ok) return false;
        vmwrite(field == 2u ? kVmcsGuestGdtrLim : kVmcsGuestIdtrLim, limit);
        vmwrite(field == 2u ? kVmcsGuestGdtrBase : kVmcsGuestIdtrBase, table);
        return finish();
    }
};

} // namespace hal::x86
