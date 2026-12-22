// Intel VT-x (VMX) + EPT + Unrestricted Guest hardware virtualization helper
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "abi/vm.h"
#include "hal/hal.h"

namespace hal::x86 {

struct VmxGuestRegs {
    uint64_t rax, rbx, rcx, rdx, rsi, rdi, rbp;
    uint64_t r8, r9, r10, r11, r12, r13, r14, r15;
};

extern "C" bool hal_vmx_vmenter(VmxGuestRegs* regs, uint32_t launched);
extern "C" void hal_vmx_vmexit_entry();

struct IntelVmx {
    static constexpr size_t   kMaxVms                = 8u;
    static constexpr uint32_t kMsrFeatureControl     = 0x0000003Au;
    static constexpr uint32_t kMsrVmxBasic           = 0x00000480u;
    static constexpr uint32_t kMsrVmxPinCtls         = 0x00000481u;
    static constexpr uint32_t kMsrVmxProcCtls        = 0x00000482u;
    static constexpr uint32_t kMsrVmxExitCtls        = 0x00000483u;
    static constexpr uint32_t kMsrVmxEntryCtls       = 0x00000484u;
    static constexpr uint32_t kMsrVmxCr0Fixed0       = 0x00000486u;
    static constexpr uint32_t kMsrVmxCr0Fixed1       = 0x00000487u;
    static constexpr uint32_t kMsrVmxCr4Fixed0       = 0x00000488u;
    static constexpr uint32_t kMsrVmxCr4Fixed1       = 0x00000489u;
    static constexpr uint32_t kMsrVmxProcCtls2       = 0x0000048Bu;
    static constexpr uint32_t kMsrVmxTruePinCtls     = 0x0000048Du;
    static constexpr uint32_t kMsrVmxTrueProcCtls    = 0x0000048Eu;
    static constexpr uint32_t kMsrVmxTrueExitCtls    = 0x0000048Fu;
    static constexpr uint32_t kMsrVmxTrueEntryCtls   = 0x00000490u;
    static constexpr uint32_t kMsrEfer               = 0xC0000080u;
    static constexpr uint32_t kMsrFsBase             = 0xC0000100u;
    static constexpr uint32_t kMsrGsBase             = 0xC0000101u;
    static constexpr uint32_t kMsrSysenterCs         = 0x00000174u;
    static constexpr uint32_t kMsrSysenterEsp        = 0x00000175u;
    static constexpr uint32_t kMsrSysenterEip        = 0x00000176u;

    // VMCS field encodings
    static constexpr uint64_t kVmcsGuestEsSel        = 0x0800u;
    static constexpr uint64_t kVmcsGuestCsSel        = 0x0802u;
    static constexpr uint64_t kVmcsGuestSsSel        = 0x0804u;
    static constexpr uint64_t kVmcsGuestDsSel        = 0x0806u;
    static constexpr uint64_t kVmcsGuestFsSel        = 0x0808u;
    static constexpr uint64_t kVmcsGuestGsSel        = 0x080Au;
    static constexpr uint64_t kVmcsGuestLdtrSel      = 0x080Cu;
    static constexpr uint64_t kVmcsGuestTrSel        = 0x080Eu;
    static constexpr uint64_t kVmcsHostEsSel         = 0x0C00u;
    static constexpr uint64_t kVmcsHostCsSel         = 0x0C02u;
    static constexpr uint64_t kVmcsHostSsSel         = 0x0C04u;
    static constexpr uint64_t kVmcsHostDsSel         = 0x0C06u;
    static constexpr uint64_t kVmcsHostFsSel         = 0x0C08u;
    static constexpr uint64_t kVmcsHostGsSel         = 0x0C0Au;
    static constexpr uint64_t kVmcsHostTrSel         = 0x0C0Cu;
    static constexpr uint64_t kVmcsEptp              = 0x201Au;
    static constexpr uint64_t kVmcsGuestPhysAddr     = 0x2400u;
    static constexpr uint64_t kVmcsLinkPtr           = 0x2800u;
    static constexpr uint64_t kVmcsGuestEfer         = 0x2806u;
    static constexpr uint64_t kVmcsHostEfer          = 0x2C02u;
    static constexpr uint64_t kVmcsPinCtls           = 0x4000u;
    static constexpr uint64_t kVmcsProcCtls          = 0x4002u;
    static constexpr uint64_t kVmcsExcBitmap         = 0x4004u;
    static constexpr uint64_t kVmcsExitCtls          = 0x400Cu;
    static constexpr uint64_t kVmcsEntryCtls         = 0x4012u;
    static constexpr uint64_t kVmcsProcCtls2         = 0x401Eu;
    static constexpr uint64_t kVmcsInstrErr          = 0x4400u;
    static constexpr uint64_t kVmcsExitReason        = 0x4402u;
    static constexpr uint64_t kVmcsExitIntInfo       = 0x4404u;
    static constexpr uint64_t kVmcsExitInstrLen      = 0x440Cu;
    static constexpr uint64_t kVmcsGuestEsLim        = 0x4800u;
    static constexpr uint64_t kVmcsGuestCsLim        = 0x4802u;
    static constexpr uint64_t kVmcsGuestSsLim        = 0x4804u;
    static constexpr uint64_t kVmcsGuestDsLim        = 0x4806u;
    static constexpr uint64_t kVmcsGuestFsLim        = 0x4808u;
    static constexpr uint64_t kVmcsGuestGsLim        = 0x480Au;
    static constexpr uint64_t kVmcsGuestLdtrLim      = 0x480Cu;
    static constexpr uint64_t kVmcsGuestTrLim        = 0x480Eu;
    static constexpr uint64_t kVmcsGuestGdtrLim      = 0x4810u;
    static constexpr uint64_t kVmcsGuestIdtrLim      = 0x4812u;
    static constexpr uint64_t kVmcsGuestEsAr         = 0x4814u;
    static constexpr uint64_t kVmcsGuestCsAr         = 0x4816u;
    static constexpr uint64_t kVmcsGuestSsAr         = 0x4818u;
    static constexpr uint64_t kVmcsGuestDsAr         = 0x481Au;
    static constexpr uint64_t kVmcsGuestFsAr         = 0x481Cu;
    static constexpr uint64_t kVmcsGuestGsAr         = 0x481Eu;
    static constexpr uint64_t kVmcsGuestLdtrAr       = 0x4820u;
    static constexpr uint64_t kVmcsGuestTrAr         = 0x4822u;
    static constexpr uint64_t kVmcsGuestIntState     = 0x4824u;
    static constexpr uint64_t kVmcsGuestActState     = 0x4826u;
    static constexpr uint64_t kVmcsGuestSysenterCs   = 0x482Au;
    static constexpr uint64_t kVmcsHostSysenterCs    = 0x4C00u;
    static constexpr uint64_t kVmcsCr0Mask           = 0x6000u;
    static constexpr uint64_t kVmcsCr0Shadow         = 0x6004u;
    static constexpr uint64_t kVmcsExitQual          = 0x6400u;
    static constexpr uint64_t kVmcsGuestCr0          = 0x6800u;
    static constexpr uint64_t kVmcsGuestCr3          = 0x6802u;
    static constexpr uint64_t kVmcsGuestCr4          = 0x6804u;
    static constexpr uint64_t kVmcsGuestEsBase       = 0x6806u;
    static constexpr uint64_t kVmcsGuestCsBase       = 0x6808u;
    static constexpr uint64_t kVmcsGuestSsBase       = 0x680Au;
    static constexpr uint64_t kVmcsGuestDsBase       = 0x680Cu;
    static constexpr uint64_t kVmcsGuestFsBase       = 0x680Eu;
    static constexpr uint64_t kVmcsGuestGsBase       = 0x6810u;
    static constexpr uint64_t kVmcsGuestLdtrBase     = 0x6812u;
    static constexpr uint64_t kVmcsGuestTrBase       = 0x6814u;
    static constexpr uint64_t kVmcsGuestGdtrBase     = 0x6816u;
    static constexpr uint64_t kVmcsGuestIdtrBase     = 0x6818u;
    static constexpr uint64_t kVmcsGuestDr7          = 0x681Au;
    static constexpr uint64_t kVmcsGuestRsp          = 0x681Cu;
    static constexpr uint64_t kVmcsGuestRip          = 0x681Eu;
    static constexpr uint64_t kVmcsGuestRflags       = 0x6820u;
    static constexpr uint64_t kVmcsGuestSysenterEsp  = 0x6824u;
    static constexpr uint64_t kVmcsGuestSysenterEip  = 0x6826u;
    static constexpr uint64_t kVmcsHostCr0           = 0x6C00u;
    static constexpr uint64_t kVmcsHostCr3           = 0x6C02u;
    static constexpr uint64_t kVmcsHostCr4           = 0x6C04u;
    static constexpr uint64_t kVmcsHostFsBase        = 0x6C06u;
    static constexpr uint64_t kVmcsHostGsBase        = 0x6C08u;
    static constexpr uint64_t kVmcsHostTrBase        = 0x6C0Au;
    static constexpr uint64_t kVmcsHostGdtrBase      = 0x6C0Cu;
    static constexpr uint64_t kVmcsHostIdtrBase      = 0x6C0Eu;
    static constexpr uint64_t kVmcsHostSysenterEsp   = 0x6C10u;
    static constexpr uint64_t kVmcsHostSysenterEip   = 0x6C12u;
    static constexpr uint64_t kVmcsHostRsp           = 0x6C14u;
    static constexpr uint64_t kVmcsHostRip           = 0x6C16u;

    // EPT page table bits
    static constexpr uint64_t kEptR                  = 1ULL << 0;
    static constexpr uint64_t kEptW                  = 1ULL << 1;
    static constexpr uint64_t kEptX                  = 1ULL << 2;
    static constexpr uint64_t kEptMemWb              = 6ULL << 3;
    static constexpr uint64_t kEptAddrMask           = 0x000FFFFFFFFFF000ULL;
    static constexpr uint64_t kVm86PdGpa             = 0xFFFFF000ULL; // Reserved 32-bit GPA for guest-VM86 identity PD

    struct Vm {
        bool         used = false;
        bool         launched = false;
        bool         vm86_emul = false; // Pre-Westmere VT-x: running real-mode via guest VM86
        bool         vif = false;       // Virtual IF while vm86_emul is active
        uint64_t     vmcs_pa = 0;
        uint64_t     ept_root_pa = 0;
        uint64_t     vm86_pd_pa = 0;
        uint64_t     guest_cr0_shadow = 0;
        int32_t      iommu_dom = -1;
        VmxGuestRegs regs{};
    };

    bool     available = false;
    bool     ept_available = false;
    bool     unrestricted_guest = false;
    bool     true_ctls = false;
    uint32_t vmcs_rev = 0;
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
    static inline bool vmxon(uint64_t pa) {
        uint8_t err = 0;
        asm volatile("vmxon %1; setna %0" : "=rm"(err) : "m"(pa) : "cc", "memory");
        return err == 0;
    }
    static void leave_cpu() {
        uint64_t cr4;
        asm volatile("vmxoff; mov %%cr4, %0" : "=r"(cr4) : : "cc", "memory");
        asm volatile("mov %0, %%cr4" : : "r"(cr4 & ~(1ULL << 13)) : "memory");
    }
    static inline bool vmclear(uint64_t pa) {
        uint8_t err = 0;
        asm volatile("vmclear %1; setna %0" : "=rm"(err) : "m"(pa) : "cc", "memory");
        return err == 0;
    }
    static inline bool vmptrld(uint64_t pa) {
        uint8_t err = 0;
        asm volatile("vmptrld %1; setna %0" : "=rm"(err) : "m"(pa) : "cc", "memory");
        return err == 0;
    }
    static inline bool vmwrite(uint64_t field, uint64_t val) {
        uint8_t err = 0;
        asm volatile("vmwrite %2, %1; setna %0" : "=rm"(err) : "r"(field), "r"(val) : "cc");
        return err == 0;
    }
    static inline uint64_t vmread(uint64_t field) {
        uint64_t val = 0;
        asm volatile("vmread %1, %0" : "=r"(val) : "r"(field) : "cc");
        return val;
    }
    static inline uint32_t adjust_ctl(uint32_t desired, uint32_t msr) {
        const uint64_t v = rdmsr(msr);
        const uint32_t lo = static_cast<uint32_t>(v);
        const uint32_t hi = static_cast<uint32_t>(v >> 32);
        return (desired | lo) & hi;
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
        uint64_t fc = rdmsr(kMsrFeatureControl);
        if ((fc & 1ULL) == 0ULL) {
            wrmsr(kMsrFeatureControl, fc | 5ULL); // lock + enable VMXON outside SMX
            fc = rdmsr(kMsrFeatureControl);
        }
        if ((fc & 4ULL) == 0ULL) return false;

        uint64_t cr0 = 0, cr4 = 0;
        asm volatile("mov %%cr0, %0; mov %%cr4, %1" : "=r"(cr0), "=r"(cr4));
        cr0 = (cr0 | rdmsr(kMsrVmxCr0Fixed0)) & rdmsr(kMsrVmxCr0Fixed1);
        cr4 = ((cr4 | (1ULL << 13)) | rdmsr(kMsrVmxCr4Fixed0)) & rdmsr(kMsrVmxCr4Fixed1);
        asm volatile("mov %0, %%cr0; mov %1, %%cr4" : : "r"(cr0), "r"(cr4) : "memory");

        auto* region = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(vmxon_pa));
        memset(region, 0, 4096u);
        *reinterpret_cast<uint32_t*>(region) = vmcs_rev;
        return vmxon(vmxon_pa);
    }

    void init(uint64_t bsp_vmxon_pa, PhysAddr (*alloc_fn)(), void (*free_fn)(PhysAddr)) {
        alloc_page = alloc_fn;
        free_page = free_fn;
        available = false;
        ept_available = false;
        unrestricted_guest = false;
        vmcs_rev = 0;
        if (!bsp_vmxon_pa) return;

        uint32_t a = 0, b = 0, c = 0, d = 0;
        cpuid(1u, a, b, c, d);
        if ((c & (1u << 5)) == 0u) return; // CPUID.01H:ECX[VMX]

        const uint64_t basic = rdmsr(kMsrVmxBasic);
        vmcs_rev = static_cast<uint32_t>(basic & 0x7FFFFFFFu);
        true_ctls = ((basic >> 55) & 1ULL) != 0ULL;

        const uint64_t proc = rdmsr(true_ctls ? kMsrVmxTrueProcCtls : kMsrVmxProcCtls);
        if (((proc >> 32) & (1ULL << 31)) != 0ULL) {
            const uint64_t proc2 = rdmsr(kMsrVmxProcCtls2);
            const uint32_t allowed1 = static_cast<uint32_t>(proc2 >> 32);
            ept_available = (allowed1 & (1u << 1)) != 0u;
            unrestricted_guest = (allowed1 & (1u << 7)) != 0u;
        }
        if (!ept_available) return;

        available = true;
        if (!init_cpu(bsp_vmxon_pa)) {
            available = false;
            ept_available = false;
            unrestricted_guest = false;
        }
    }

    void write_host_state() {
        uint64_t cr0 = 0, cr3 = 0, cr4 = 0;
        asm volatile("mov %%cr0, %0; mov %%cr3, %1; mov %%cr4, %2" : "=r"(cr0), "=r"(cr3), "=r"(cr4));
        struct __attribute__((packed)) DescPtr { uint16_t limit; uint64_t base; };
        DescPtr gdtr{}, idtr{};
        asm volatile("sgdt %0; sidt %1" : "=m"(gdtr), "=m"(idtr));
        uint16_t cs = 0, ss = 0, ds = 0, es = 0, fs = 0, gs = 0, tr = 0;
        asm volatile("mov %%cs, %0; mov %%ss, %1; mov %%ds, %2; mov %%es, %3; mov %%fs, %4; mov %%gs, %5; str %6"
                     : "=r"(cs), "=r"(ss), "=r"(ds), "=r"(es), "=r"(fs), "=r"(gs), "=r"(tr));

        // Decode 64-bit TSS base from GDT entry for TR
        uint64_t tr_base = 0;
        const uint16_t tr_idx = static_cast<uint16_t>(tr & ~7u);
        if (tr_idx + 15u <= gdtr.limit) {
            const auto* desc = reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(gdtr.base + tr_idx));
            const uint64_t b0 = static_cast<uint64_t>(desc[2]) | (static_cast<uint64_t>(desc[3]) << 8) |
                                (static_cast<uint64_t>(desc[4]) << 16) | (static_cast<uint64_t>(desc[7]) << 24);
            const uint64_t b1 = *reinterpret_cast<const uint32_t*>(desc + 8);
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
        vmwrite(kVmcsHostFsBase, rdmsr(kMsrFsBase));
        vmwrite(kVmcsHostGsBase, rdmsr(kMsrGsBase));
        vmwrite(kVmcsHostTrBase, tr_base);
        vmwrite(kVmcsHostGdtrBase, gdtr.base);
        vmwrite(kVmcsHostIdtrBase, idtr.base);
        vmwrite(kVmcsHostSysenterCs, rdmsr(kMsrSysenterCs));
        vmwrite(kVmcsHostSysenterEsp, rdmsr(kMsrSysenterEsp));
        vmwrite(kVmcsHostSysenterEip, rdmsr(kMsrSysenterEip));
        vmwrite(kVmcsHostEfer, rdmsr(kMsrEfer));
        vmwrite(kVmcsHostRip, reinterpret_cast<uint64_t>(&hal_vmx_vmexit_entry));
    }

    bool ept_translate(const Vm& vm, uint64_t gpa, uint64_t* out_hpa) const {
        if (!vm.ept_root_pa) return false;
        uint64_t tbl = vm.ept_root_pa;
        for (int level = 3; level >= 0; --level) {
            const uint32_t idx = static_cast<uint32_t>((gpa >> (12 + level * 9)) & 511u);
            const auto* entries = reinterpret_cast<const uint64_t*>(static_cast<uintptr_t>(tbl));
            if ((entries[idx] & kEptR) == 0ULL) return false;
            tbl = entries[idx] & kEptAddrMask;
        }
        *out_hpa = tbl | (gpa & 0xFFFu);
        return true;
    }

    bool ept_read_u8(const Vm& vm, uint64_t gpa, uint8_t* out) const {
        uint64_t hpa = 0;
        if (!ept_translate(vm, gpa, &hpa)) return false;
        *out = *reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(hpa));
        return true;
    }

    bool ept_read_u16(const Vm& vm, uint64_t gpa, uint16_t* out) const {
        uint8_t lo = 0, hi = 0;
        if (!ept_read_u8(vm, gpa, &lo) || !ept_read_u8(vm, gpa + 1u, &hi)) return false;
        *out = static_cast<uint16_t>(lo) | (static_cast<uint16_t>(hi) << 8);
        return true;
    }

    bool ept_write_u16(const Vm& vm, uint64_t gpa, uint16_t val) const {
        uint64_t hpa0 = 0, hpa1 = 0;
        if (!ept_translate(vm, gpa, &hpa0) || !ept_translate(vm, gpa + 1u, &hpa1)) return false;
        *reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(hpa0)) = static_cast<uint8_t>(val & 0xFFu);
        *reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(hpa1)) = static_cast<uint8_t>(val >> 8);
        return true;
    }

    void apply_vm86_mode(Vm& vm, uint64_t guest_cr0, uint64_t guest_rflags, uint64_t guest_cr3, uint64_t guest_cr4) {
        const uint64_t cr0_f0 = rdmsr(kMsrVmxCr0Fixed0);
        const uint64_t cr0_f1 = rdmsr(kMsrVmxCr0Fixed1);
        const uint64_t cr4_f0 = rdmsr(kMsrVmxCr4Fixed0);
        const uint64_t cr4_f1 = rdmsr(kMsrVmxCr4Fixed1);
        if (!unrestricted_guest && (guest_cr0 & 1ULL) == 0ULL && vm.vm86_pd_pa != 0ULL) {
            vm.vm86_emul = true;
            vm.guest_cr0_shadow = guest_cr0;
            vm.vif = (guest_rflags & 0x200ULL) != 0ULL;
            vmwrite(kVmcsGuestCr0, ((guest_cr0 | 0x80000001ULL) | cr0_f0) & cr0_f1);
            vmwrite(kVmcsGuestCr3, kVm86PdGpa);
            vmwrite(kVmcsGuestCr4, ((guest_cr4 | (1ULL << 4)) | cr4_f0) & cr4_f1); // PSE=1 for 4 MiB PD[0]
            vmwrite(kVmcsCr0Mask, 0x80000001ULL);
            vmwrite(kVmcsCr0Shadow, guest_cr0);
            vmwrite(kVmcsExcBitmap, 1u << 13); // intercept #GP
            vmwrite(kVmcsGuestRflags, (guest_rflags & 0x00000CD5ULL) | 0x00020202ULL); // VM=1, IF=1, IOPL=0
            // Hardware VM86 VM-entry requires AR = 0xF3 (DPL=3, P=1, RW, Accessed) and limit = 0xFFFF.
            vmwrite(kVmcsGuestCsAr, 0xF3u); vmwrite(kVmcsGuestCsLim, 0xFFFFu);
            vmwrite(kVmcsGuestDsAr, 0xF3u); vmwrite(kVmcsGuestDsLim, 0xFFFFu);
            vmwrite(kVmcsGuestEsAr, 0xF3u); vmwrite(kVmcsGuestEsLim, 0xFFFFu);
            vmwrite(kVmcsGuestSsAr, 0xF3u); vmwrite(kVmcsGuestSsLim, 0xFFFFu);
            vmwrite(kVmcsGuestFsAr, 0xF3u); vmwrite(kVmcsGuestFsLim, 0xFFFFu);
            vmwrite(kVmcsGuestGsAr, 0xF3u); vmwrite(kVmcsGuestGsLim, 0xFFFFu);
        } else {
            vm.vm86_emul = false;
            vm.guest_cr0_shadow = guest_cr0;
            const uint64_t cr0 = unrestricted_guest ? guest_cr0 : ((guest_cr0 | cr0_f0) & cr0_f1);
            vmwrite(kVmcsGuestCr0, cr0);
            vmwrite(kVmcsGuestCr3, guest_cr3);
            vmwrite(kVmcsGuestCr4, (guest_cr4 | cr4_f0) & cr4_f1);
            vmwrite(kVmcsCr0Mask, 0);
            vmwrite(kVmcsCr0Shadow, guest_cr0);
            vmwrite(kVmcsExcBitmap, 0);
            vmwrite(kVmcsGuestRflags, (guest_rflags & ~(1ULL << 17)) | 2ULL);
        }
    }

    int32_t create_vm() {
        if (!available || !alloc_page) return -1;
        for (size_t i = 0; i < kMaxVms; ++i) {
            if (vms[i].used) continue;
            const uint64_t vmcs_pa = alloc_page();
            const uint64_t ept_pa  = alloc_page();
            const uint64_t vm86_pd = unrestricted_guest ? 0ULL : alloc_page();
            if (!vmcs_pa || !ept_pa || (!unrestricted_guest && !vm86_pd)) {
                if (vmcs_pa && free_page) free_page(vmcs_pa);
                if (ept_pa && free_page) free_page(ept_pa);
                if (vm86_pd && free_page) free_page(vm86_pd);
                return -1;
            }
            memset(reinterpret_cast<void*>(static_cast<uintptr_t>(vmcs_pa)), 0, 4096u);
            memset(reinterpret_cast<void*>(static_cast<uintptr_t>(ept_pa)), 0, 4096u);
            if (vm86_pd) {
                auto* pd = reinterpret_cast<uint32_t*>(static_cast<uintptr_t>(vm86_pd));
                memset(pd, 0, 4096u);
                pd[0] = 0x00000087u; // 0..4 MiB 4 MiB PSE identity map (Present | RW | User | PS)
            }
            *reinterpret_cast<uint32_t*>(static_cast<uintptr_t>(vmcs_pa)) = vmcs_rev;

            if (!vmclear(vmcs_pa) || !vmptrld(vmcs_pa)) {
                if (free_page) {
                    free_page(vmcs_pa); free_page(ept_pa);
                    if (vm86_pd) free_page(vm86_pd);
                }
                return -1;
            }

            const uint32_t pin = adjust_ctl(0u, true_ctls ? kMsrVmxTruePinCtls : kMsrVmxPinCtls);
            const uint32_t proc = adjust_ctl((1u << 7) | (1u << 24) | (1u << 31),
                                             true_ctls ? kMsrVmxTrueProcCtls : kMsrVmxProcCtls);
            const uint32_t proc2 = adjust_ctl((1u << 1) | (unrestricted_guest ? (1u << 7) : 0u),
                                              kMsrVmxProcCtls2);
            const uint32_t exitc = adjust_ctl((1u << 9) | (1u << 20) | (1u << 21),
                                              true_ctls ? kMsrVmxTrueExitCtls : kMsrVmxExitCtls);
            const uint32_t entryc = adjust_ctl((1u << 15),
                                               true_ctls ? kMsrVmxTrueEntryCtls : kMsrVmxEntryCtls);

            vmwrite(kVmcsPinCtls, pin);
            vmwrite(kVmcsProcCtls, proc);
            vmwrite(kVmcsProcCtls2, proc2);
            vmwrite(kVmcsExitCtls, exitc);
            vmwrite(kVmcsEntryCtls, entryc);
            // EPTP: WB (6) | 4-level walk ((4-1) << 3 = 0x18)
            vmwrite(kVmcsEptp, (ept_pa & kEptAddrMask) | 0x1Eu);
            vmwrite(kVmcsLinkPtr, 0xFFFFFFFFFFFFFFFFULL);

            // Default 16-bit real-mode guest state
            const uint64_t gcr0 = unrestricted_guest ? 0x00000030ULL : (rdmsr(kMsrVmxCr0Fixed0) & rdmsr(kMsrVmxCr0Fixed1));
            const uint64_t gcr4 = (rdmsr(kMsrVmxCr4Fixed0) & rdmsr(kMsrVmxCr4Fixed1));
            vmwrite(kVmcsGuestCr0, gcr0);
            vmwrite(kVmcsGuestCr3, 0);
            vmwrite(kVmcsGuestCr4, gcr4);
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

            write_host_state();

            vms[i] = Vm{};
            vms[i].used = true;
            vms[i].launched = false;
            vms[i].vmcs_pa = vmcs_pa;
            vms[i].ept_root_pa = ept_pa;
            vms[i].vm86_pd_pa = vm86_pd;
            vms[i].iommu_dom = -1;
            if (vm86_pd) {
                (void)map_ept_page(static_cast<int32_t>(i + 1u), kVm86PdGpa, vm86_pd, false);
                apply_vm86_mode(vms[i], 0x00000030ULL, 0x2ULL, 0, 0);
            }
            return static_cast<int32_t>(i + 1u);
        }
        return -1;
    }

    void destroy_vm(int32_t vm_id) {
        if (vm_id < 1 || static_cast<size_t>(vm_id) > kMaxVms) return;
        Vm& vm = vms[static_cast<size_t>(vm_id - 1)];
        if (!vm.used) return;
        (void)vmclear(vm.vmcs_pa);
        if (free_page) {
            if (vm.vmcs_pa) free_page(vm.vmcs_pa);
            if (vm.ept_root_pa) free_page(vm.ept_root_pa);
            if (vm.vm86_pd_pa) free_page(vm.vm86_pd_pa);
        }
        vm = Vm{};
    }

    bool map_ept_page(int32_t vm_id, uint64_t gpa, uint64_t hpa, bool writable) {
        if (vm_id < 1 || static_cast<size_t>(vm_id) > kMaxVms || !alloc_page) return false;
        Vm& vm = vms[static_cast<size_t>(vm_id - 1)];
        if (!vm.used || !vm.ept_root_pa) return false;
        uint64_t tbl = vm.ept_root_pa;
        for (int level = 3; level >= 1; --level) {
            const uint32_t idx = static_cast<uint32_t>((gpa >> (12 + level * 9)) & 511u);
            auto* entries = reinterpret_cast<uint64_t*>(static_cast<uintptr_t>(tbl));
            if ((entries[idx] & kEptR) == 0ULL) {
                const uint64_t next = alloc_page();
                if (!next) return false;
                memset(reinterpret_cast<void*>(static_cast<uintptr_t>(next)), 0, 4096u);
                entries[idx] = (next & kEptAddrMask) | kEptR | kEptW | kEptX;
            }
            tbl = entries[idx] & kEptAddrMask;
        }
        const uint32_t idx = static_cast<uint32_t>((gpa >> 12) & 511u);
        auto* leaf = reinterpret_cast<uint64_t*>(static_cast<uintptr_t>(tbl));
        leaf[idx] = (hpa & kEptAddrMask) | kEptR | (writable ? kEptW : 0ULL) | kEptX | kEptMemWb;
        return true;
    }

    bool get_regs(int32_t vm_id, abi::VmRegs* out) {
        if (!out || vm_id < 1 || static_cast<size_t>(vm_id) > kMaxVms) return false;
        const Vm& vm = vms[static_cast<size_t>(vm_id - 1)];
        if (!vm.used || !vmptrld(vm.vmcs_pa)) return false;
        out->rax = vm.regs.rax; out->rbx = vm.regs.rbx; out->rcx = vm.regs.rcx; out->rdx = vm.regs.rdx;
        out->rsi = vm.regs.rsi; out->rdi = vm.regs.rdi; out->rbp = vm.regs.rbp; out->rsp = vmread(kVmcsGuestRsp);
        out->r8  = vm.regs.r8;  out->r9  = vm.regs.r9;  out->r10 = vm.regs.r10; out->r11 = vm.regs.r11;
        out->r12 = vm.regs.r12; out->r13 = vm.regs.r13; out->r14 = vm.regs.r14; out->r15 = vm.regs.r15;
        out->rip = vmread(kVmcsGuestRip);
        out->rflags = vm.vm86_emul
            ? ((vmread(kVmcsGuestRflags) & ~(0x200ULL | (1ULL << 17))) | (vm.vif ? 0x200ULL : 0ULL))
            : vmread(kVmcsGuestRflags);
        out->cr0 = vm.vm86_emul ? vm.guest_cr0_shadow : vmread(kVmcsGuestCr0);
        out->cr3 = vm.vm86_emul ? 0ULL : vmread(kVmcsGuestCr3);
        out->cr4 = vmread(kVmcsGuestCr4);
        out->efer = vmread(kVmcsGuestEfer);
        out->cs = {static_cast<uint16_t>(vmread(kVmcsGuestCsSel)), vmx_ar_to_seg(static_cast<uint32_t>(vmread(kVmcsGuestCsAr))),
                   static_cast<uint32_t>(vmread(kVmcsGuestCsLim)), vmread(kVmcsGuestCsBase)};
        out->ds = {static_cast<uint16_t>(vmread(kVmcsGuestDsSel)), vmx_ar_to_seg(static_cast<uint32_t>(vmread(kVmcsGuestDsAr))),
                   static_cast<uint32_t>(vmread(kVmcsGuestDsLim)), vmread(kVmcsGuestDsBase)};
        out->es = {static_cast<uint16_t>(vmread(kVmcsGuestEsSel)), vmx_ar_to_seg(static_cast<uint32_t>(vmread(kVmcsGuestEsAr))),
                   static_cast<uint32_t>(vmread(kVmcsGuestEsLim)), vmread(kVmcsGuestEsBase)};
        out->ss = {static_cast<uint16_t>(vmread(kVmcsGuestSsSel)), vmx_ar_to_seg(static_cast<uint32_t>(vmread(kVmcsGuestSsAr))),
                   static_cast<uint32_t>(vmread(kVmcsGuestSsLim)), vmread(kVmcsGuestSsBase)};
        return true;
    }

    bool set_regs(int32_t vm_id, const abi::VmRegs& in) {
        if (vm_id < 1 || static_cast<size_t>(vm_id) > kMaxVms) return false;
        Vm& vm = vms[static_cast<size_t>(vm_id - 1)];
        if (!vm.used || !vmptrld(vm.vmcs_pa)) return false;
        vm.regs.rax = in.rax; vm.regs.rbx = in.rbx; vm.regs.rcx = in.rcx; vm.regs.rdx = in.rdx;
        vm.regs.rsi = in.rsi; vm.regs.rdi = in.rdi; vm.regs.rbp = in.rbp; vmwrite(kVmcsGuestRsp, in.rsp);
        vm.regs.r8  = in.r8;  vm.regs.r9  = in.r9;  vm.regs.r10 = in.r10; vm.regs.r11 = in.r11;
        vm.regs.r12 = in.r12; vm.regs.r13 = in.r13; vm.regs.r14 = in.r14; vm.regs.r15 = in.r15;
        vmwrite(kVmcsGuestRip, in.rip);
        vmwrite(kVmcsGuestEfer, in.efer);
        const uint32_t entryc = adjust_ctl((1u << 15) | ((in.efer & (1ULL << 10)) ? (1u << 9) : 0u),
                                           true_ctls ? kMsrVmxTrueEntryCtls : kMsrVmxEntryCtls);
        vmwrite(kVmcsEntryCtls, entryc);
        vmwrite(kVmcsGuestCsSel, in.cs.selector); vmwrite(kVmcsGuestCsBase, in.cs.base);
        vmwrite(kVmcsGuestCsLim, in.cs.limit);    vmwrite(kVmcsGuestCsAr, seg_to_vmx_ar(in.cs.attrib));
        vmwrite(kVmcsGuestDsSel, in.ds.selector); vmwrite(kVmcsGuestDsBase, in.ds.base);
        vmwrite(kVmcsGuestDsLim, in.ds.limit);    vmwrite(kVmcsGuestDsAr, seg_to_vmx_ar(in.ds.attrib));
        vmwrite(kVmcsGuestEsSel, in.es.selector); vmwrite(kVmcsGuestEsBase, in.es.base);
        vmwrite(kVmcsGuestEsLim, in.es.limit);    vmwrite(kVmcsGuestEsAr, seg_to_vmx_ar(in.es.attrib));
        vmwrite(kVmcsGuestSsSel, in.ss.selector); vmwrite(kVmcsGuestSsBase, in.ss.base);
        vmwrite(kVmcsGuestSsLim, in.ss.limit);    vmwrite(kVmcsGuestSsAr, seg_to_vmx_ar(in.ss.attrib));
        apply_vm86_mode(vm, in.cr0, in.rflags, in.cr3, in.cr4);
        return true;
    }

    uint64_t read_gpr(const Vm& vm, uint32_t idx) const {
        switch (idx & 15u) {
        case 0: return vm.regs.rax; case 1: return vm.regs.rcx; case 2: return vm.regs.rdx; case 3: return vm.regs.rbx;
        case 4: return vmread(kVmcsGuestRsp); case 5: return vm.regs.rbp; case 6: return vm.regs.rsi; case 7: return vm.regs.rdi;
        case 8: return vm.regs.r8; case 9: return vm.regs.r9; case 10: return vm.regs.r10; case 11: return vm.regs.r11;
        case 12: return vm.regs.r12; case 13: return vm.regs.r13; case 14: return vm.regs.r14; default: return vm.regs.r15;
        }
    }

    bool run(int32_t vm_id, abi::VmExit* out) {
        if (!available || !out || vm_id < 1 || static_cast<size_t>(vm_id) > kMaxVms) return false;
        Vm& vm = vms[static_cast<size_t>(vm_id - 1)];
        if (!vm.used || !vmptrld(vm.vmcs_pa)) return false;

        for (uint32_t emul_step = 0; emul_step < 64u; ++emul_step) {
            write_host_state();
            const bool ok = hal_vmx_vmenter(&vm.regs, vm.launched ? 1u : 0u);
            *out = abi::VmExit{};
            if (!ok) {
                out->reason = abi::kVmExitVendor;
                out->vendor_code = 0xFFFFFFFFFFFFFFFFULL;
                out->vendor_info1 = vmread(kVmcsInstrErr);
                return true;
            }
            vm.launched = true;

            const uint32_t raw_reason = static_cast<uint32_t>(vmread(kVmcsExitReason) & 0xFFFFu);
            const uint64_t qual = vmread(kVmcsExitQual);
            const uint64_t ilen = vmread(kVmcsExitInstrLen);
            out->vendor_code = raw_reason;
            out->vendor_info1 = qual;
            out->vendor_info2 = vmread(kVmcsGuestPhysAddr);

            // Pre-Westmere VT-x: handle #GP in guest-VM86 real-mode emulation
            if (raw_reason == 0u && vm.vm86_emul && (vmread(kVmcsExitIntInfo) & 0xFFu) == 13u) {
                const uint32_t ip = static_cast<uint32_t>(vmread(kVmcsGuestRip) & 0xFFFFu);
                const uint32_t cs_base = static_cast<uint32_t>(vmread(kVmcsGuestCsSel) & 0xFFFFu) << 4;
                uint8_t op = 0;
                if (!ept_read_u8(vm, cs_base + ip, &op)) {
                    out->reason = abi::kVmExitMmio;
                    out->mmio_gpa = cs_base + ip;
                    return true;
                }
                if (op == 0xFAu) { vm.vif = false; vmwrite(kVmcsGuestRip, (ip + 1u) & 0xFFFFu); continue; } // CLI
                if (op == 0xFBu) { vm.vif = true;  vmwrite(kVmcsGuestRip, (ip + 1u) & 0xFFFFu); continue; } // STI
                if (op == 0x9Cu) { // PUSHF
                    const uint16_t sp = static_cast<uint16_t>((vmread(kVmcsGuestRsp) - 2u) & 0xFFFFu);
                    const uint16_t fl = static_cast<uint16_t>((vmread(kVmcsGuestRflags) & 0x0DD5u) | (vm.vif ? 0x200u : 0u) | 2u);
                    const uint32_t ss_base = static_cast<uint32_t>(vmread(kVmcsGuestSsSel) & 0xFFFFu) << 4;
                    if (!ept_write_u16(vm, ss_base + sp, fl)) { out->reason = abi::kVmExitMmio; return true; }
                    vmwrite(kVmcsGuestRsp, sp);
                    vmwrite(kVmcsGuestRip, (ip + 1u) & 0xFFFFu);
                    continue;
                }
                if (op == 0x9Du) { // POPF
                    const uint16_t sp = static_cast<uint16_t>(vmread(kVmcsGuestRsp) & 0xFFFFu);
                    const uint32_t ss_base = static_cast<uint32_t>(vmread(kVmcsGuestSsSel) & 0xFFFFu) << 4;
                    uint16_t fl = 0;
                    if (!ept_read_u16(vm, ss_base + sp, &fl)) { out->reason = abi::kVmExitMmio; return true; }
                    vmwrite(kVmcsGuestRsp, (sp + 2u) & 0xFFFFu);
                    vm.vif = (fl & 0x200u) != 0u;
                    vmwrite(kVmcsGuestRflags, (static_cast<uint64_t>(fl) & 0x00000CD5ULL) | 0x00020202ULL);
                    vmwrite(kVmcsGuestRip, (ip + 1u) & 0xFFFFu);
                    continue;
                }
                if (op == 0xCFu) { // IRET
                    const uint16_t sp = static_cast<uint16_t>(vmread(kVmcsGuestRsp) & 0xFFFFu);
                    const uint32_t ss_base = static_cast<uint32_t>(vmread(kVmcsGuestSsSel) & 0xFFFFu) << 4;
                    uint16_t nip = 0, ncs = 0, nfl = 0;
                    if (!ept_read_u16(vm, ss_base + sp, &nip) ||
                        !ept_read_u16(vm, ss_base + ((sp + 2u) & 0xFFFFu), &ncs) ||
                        !ept_read_u16(vm, ss_base + ((sp + 4u) & 0xFFFFu), &nfl)) {
                        out->reason = abi::kVmExitMmio;
                        return true;
                    }
                    vmwrite(kVmcsGuestRsp, (sp + 6u) & 0xFFFFu);
                    vmwrite(kVmcsGuestRip, nip);
                    vmwrite(kVmcsGuestCsSel, ncs);
                    vmwrite(kVmcsGuestCsBase, static_cast<uint64_t>(ncs) << 4);
                    vm.vif = (nfl & 0x200u) != 0u;
                    vmwrite(kVmcsGuestRflags, (static_cast<uint64_t>(nfl) & 0x00000CD5ULL) | 0x00020202ULL);
                    continue;
                }
                if (op == 0xCDu) { // INT imm8
                    uint8_t vec = 0;
                    if (!ept_read_u8(vm, cs_base + ((ip + 1u) & 0xFFFFu), &vec)) {
                        out->reason = abi::kVmExitMmio;
                        return true;
                    }
                    vmwrite(kVmcsGuestRip, (ip + 2u) & 0xFFFFu);
                    out->reason = abi::kVmExitInt;
                    out->mmio_gpa = vec;
                    return true;
                }
                out->reason = abi::kVmExitVendor;
                out->vendor_info1 = op;
                out->vendor_info2 = cs_base + ip;
                return true;
            }

            // Pre-Westmere VT-x: MOV CR0, reg transitions guest from real-mode VM86 to protected mode
            if (raw_reason == 28u && vm.vm86_emul && (qual & 0xFu) == 0u && ((qual >> 4) & 3u) == 0u) {
                const uint64_t new_cr0 = read_gpr(vm, static_cast<uint32_t>((qual >> 8) & 0xFu));
                vmwrite(kVmcsGuestRip, vmread(kVmcsGuestRip) + ilen);
                apply_vm86_mode(vm, new_cr0, vmread(kVmcsGuestRflags), 0, vmread(kVmcsGuestCr4));
                continue;
            }

            switch (raw_reason) {
            case 1u: // External interrupt
                out->reason = abi::kVmExitIntr;
                return true;
            case 2u: // Triple fault
                out->reason = abi::kVmExitShutdown;
                return true;
            case 10u: // CPUID
                out->reason = abi::kVmExitCpuid;
                return true;
            case 12u: // HLT
                vmwrite(kVmcsGuestRip, vmread(kVmcsGuestRip) + ilen);
                out->reason = abi::kVmExitHlt;
                return true;
            case 18u: // VMCALL
                vmwrite(kVmcsGuestRip, vmread(kVmcsGuestRip) + ilen);
                out->reason = abi::kVmExitVmmcall;
                return true;
            case 30u: { // I/O instruction
                out->reason = abi::kVmExitIo;
                const uint32_t sz_enc = static_cast<uint32_t>(qual & 7u);
                out->io_size = (sz_enc == 3u) ? 4u : (sz_enc == 1u) ? 2u : 1u;
                out->io_is_in = static_cast<uint8_t>((qual >> 3) & 1u);
                out->io_port = static_cast<uint32_t>((qual >> 16) & 0xFFFFu);
                out->io_data = static_cast<uint32_t>(vm.regs.rax);
                vmwrite(kVmcsGuestRip, vmread(kVmcsGuestRip) + ilen);
                return true;
            }
            case 31u: // RDMSR
            case 32u: // WRMSR
                out->reason = abi::kVmExitMsr;
                out->mmio_gpa = vm.regs.rcx & 0xFFFFFFFFu;
                return true;
            case 48u: // EPT violation
                out->reason = abi::kVmExitMmio;
                out->mmio_gpa = out->vendor_info2;
                return true;
            default:
                out->reason = abi::kVmExitVendor;
                return true;
            }
        }
        *out = abi::VmExit{};
        out->reason = abi::kVmExitIntr;
        return true;
    }
};

} // namespace hal::x86
