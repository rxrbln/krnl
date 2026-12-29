// vrtl: CPUID and the model-specific registers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "machine.h"

#include "hw/kvm_para.h"
#include "hw/x86_regs.h"
#include "libc/string.h"

namespace vrtl {

using namespace hw;

#if defined(__x86_64__) || defined(__i386__)
struct HostCpuidLeaf {
    uint32_t a, b, c, d;
};
struct HostCpuidCache {
    HostCpuidLeaf l0, l1, l7_0, ld_0, ld_1, ld_2, ext[9];
};
static const HostCpuidCache& host_cpuid_cache() {
    static HostCpuidCache cache{};
    static uint32_t state = 0;
    if (__builtin_expect(__atomic_load_n(&state, __ATOMIC_ACQUIRE) != 2u, 0)) {
        uint32_t expected = 0;
        if (__atomic_compare_exchange_n(&state, &expected, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            auto raw = [](uint32_t leaf, uint32_t sub) -> HostCpuidLeaf {
                HostCpuidLeaf r{leaf, 0, sub, 0};
                asm volatile("cpuid" : "+a"(r.a), "=b"(r.b), "+c"(r.c), "=d"(r.d));
                return r;
            };
            cache.l0 = raw(0u, 0u);
            cache.l1 = cache.l0.a >= 1u ? raw(1u, 0u) : HostCpuidLeaf{};
            cache.l7_0 = cache.l0.a >= 7u ? raw(7u, 0u) : HostCpuidLeaf{};
            cache.ld_0 = cache.l0.a >= 0xDu ? raw(0xDu, 0u) : HostCpuidLeaf{};
            cache.ld_1 = cache.l0.a >= 0xDu ? raw(0xDu, 1u) : HostCpuidLeaf{};
            cache.ld_2 = cache.l0.a >= 0xDu ? raw(0xDu, 2u) : HostCpuidLeaf{};
            cache.ext[0] = raw(0x80000000u, 0u);
            const uint32_t max_ext = cache.ext[0].a;
            for (uint32_t i = 1u; i < 9u; ++i) {
                cache.ext[i] = max_ext >= 0x80000000u + i ? raw(0x80000000u + i, 0u) : HostCpuidLeaf{};
            }
            __atomic_store_n(&state, 2u, __ATOMIC_RELEASE);
        } else {
            while (__atomic_load_n(&state, __ATOMIC_ACQUIRE) != 2u) asm volatile("pause");
        }
    }
    return cache;
}
#endif

// The host's CPU without what this machine or the kernel's VM does not have: machine check, MTRRs,
// performance counters, nested virtualization. XSAVE/AVX/AVX2/FMA are exposed when kVmCapXsave is present.
// All CPUs are cores of one package.
static void fill_cpuid(const Vm& vm, const Machine& machine, uint32_t cpu_index, bool osxsave, abi::x86::VmRun& r) {
    const uint32_t leaf = static_cast<uint32_t>(r.rax), sub = static_cast<uint32_t>(r.rcx);
    const bool apic = machine.has_apic();
    const bool hw_vm = !vm.software() && vm.caps().backend != abi::kVmBackendVm86;
    const bool hw_pcid = hw_vm && (vm.caps().caps & (abi::kVmCapLong64 | abi::kVmCapNestedPaging)) == (abi::kVmCapLong64 | abi::kVmCapNestedPaging);
    auto bits = [](auto... n) { return ((1u << n) | ...); };
#if defined(__x86_64__) || defined(__i386__)
    const HostCpuidCache& hc_all = host_cpuid_cache();
    const bool hw_xsave = hw_vm && (vm.caps().caps & abi::kVmCapXsave) != 0u &&
                          hc_all.l0.a >= 0xDu && (hc_all.l1.c & bits(26)) != 0u && (hc_all.ld_0.a & 0x3u) == 0x3u;
    const bool hw_avx = hw_xsave && (hc_all.l1.c & bits(28)) != 0u && (hc_all.ld_0.a & 0x7u) == 0x7u;
#else
    const bool hw_xsave = false;
    const bool hw_avx = false;
    (void)osxsave;
#endif
    const uint32_t cpus = machine.cpus(), id_bits = cpus > 1 ? 32u - static_cast<uint32_t>(__builtin_clz(cpus - 1u)) : 0u, ids = 1u << id_bits;
    const uint32_t kMaxLeaf = hw_xsave ? 0xDu : (apic ? 0xBu : 7u);
    constexpr uint32_t kHypervisor = 0x40000000, kTscLeaf = 0x40000010, kKvmLeaf = 0x40000100, kExtended = 0x80000000, kMaxExtended = 0x80000008;
    uint32_t a = leaf, b = 0, c = sub, d = 0;
    if (leaf >= kHypervisor && leaf < kExtended) {
        a = b = c = d = 0;
        if (leaf == kHypervisor) {
            a = kTscLeaf;
            memcpy(&b, "vrtl", 4);
            c = d = b;
        } else if (leaf == kTscLeaf) {
            a = machine.tsc_khz();
        } else if (leaf == kKvmLeaf && apic) { // Linux takes the x2APIC of hypervisors it knows
            a = kKvmLeaf + 1u;
            const char name[13] = "KVMKVMKVM\0\0";
            memcpy(&b, name, 4), memcpy(&c, name + 4, 4), memcpy(&d, name + 8, 4);
        } else if (leaf == kKvmLeaf + 1u && apic) {
            constexpr uint32_t kKvmPvUnhalt = 1u << 7, kKvmPvSendIpi = 1u << 11;
            a = kKvmNopIoDelay | kKvmClock2 | kKvmClockStable | (vm.irqchip() ? (kKvmPvUnhalt | kKvmPvSendIpi) : 0u);
        }
    } else if (vm.software()) {
        // Software x86/x86-64 CPU: x86-64-v2 (SSE..SSE4.2, CX16, MOVBE, POPCNT, LAHF_LM, FXSR, PAE, PGE, CMOV, LM, SYSCALL, NX) + leaf 0x15 TSC.
        a = b = c = d = 0;
        if (leaf == 0) {
            a = 0x15;
            memcpy(&b, "Genu", 4), memcpy(&d, "ineI", 4), memcpy(&c, "ntel", 4);
        } else if (leaf == 1) {
            a = 0x00000683; // family 6, model 8, stepping 3
            b = 0x00000800; // CLFLUSH line size = 64 bytes
            c = bits(0, 9, 13, 19, 20, 22, 23); // SSE3 SSSE3 CX16 SSE4.1 SSE4.2 MOVBE POPCNT
            d = bits(0, 3, 4, 5, 6, 8, 11, 13, 15, 16, 17, 19, 23, 24, 25, 26); // FPU PSE TSC MSR PAE CX8 SEP PGE CMOV PAT PSE36 CLFSH MMX FXSR SSE SSE2
        } else if (leaf == 0x15) {
            a = 1;
            b = 100;
            c = machine.tsc_khz() * 10u;
        } else if (leaf == kExtended) {
            a = kMaxExtended;
        } else if (leaf == 0x80000001) {
            c = bits(0); // LAHF_LM
            d = bits(0, 3, 4, 5, 6, 8, 11, 13, 15, 16, 17, 20, 23, 24, 29); // FPU PSE TSC MSR PAE CX8 SYSCALL PGE CMOV PAT PSE36 NX MMX FXSR LM
        } else if (leaf >= 0x80000002 && leaf <= 0x80000004) {
            static const char kBrand[48] = "vrtl x86-64 Virtual CPU";
            const char* const p = kBrand + (leaf - 0x80000002u) * 16u;
            memcpy(&a, p, 4), memcpy(&b, p + 4, 4), memcpy(&c, p + 8, 4), memcpy(&d, p + 12, 4);
        } else if (leaf == 0x80000007) {
            d = bits(8); // invariant TSC
        } else if (leaf == 0x80000008) {
            a = 0x00003028; // 40-bit phys, 48-bit virt
        }
        if (leaf >= 2 && leaf < kHypervisor) {
            r.rax = a, r.rbx = b, r.rcx = c, r.rdx = d;
            return;
        }
    } else if (leaf > kMaxExtended || (leaf > kMaxLeaf && leaf < kExtended)) {
        a = b = c = d = 0;
    } else {
#if defined(__x86_64__) || defined(__i386__)
        const HostCpuidCache& hc = hc_all;
        if (leaf == 0u) {
            a = hc.l0.a, b = hc.l0.b, c = hc.l0.c, d = hc.l0.d;
        } else if (leaf == 1u) {
            a = hc.l1.a, b = hc.l1.b, c = hc.l1.c, d = hc.l1.d;
        } else if (leaf == 7u) {
            if (sub == 0u) a = hc.l7_0.a, b = hc.l7_0.b, c = hc.l7_0.c, d = hc.l7_0.d;
            else a = b = c = d = 0;
        } else if (leaf == 0xDu) {
            a = b = c = d = 0;
        } else if (leaf >= kExtended && leaf <= kMaxExtended) {
            const HostCpuidLeaf& el = hc.ext[leaf - kExtended];
            a = el.a, b = el.b, c = el.c, d = el.d;
        } else if (leaf == 5u || leaf == 6u || leaf == 8u || leaf == 9u || leaf == 10u || leaf == 0xBu || leaf == 0xCu) {
            a = b = c = d = 0;
        } else {
            asm volatile("cpuid" : "+a"(a), "=b"(b), "+c"(c), "=d"(d));
        }
#else
        a = b = c = d = 0;
        if (leaf == 0) {
            a = 1;
            memcpy(&b, "Genu", 4), memcpy(&d, "ineI", 4), memcpy(&c, "ntel", 4);
        } else if (leaf == 1) {
            a = 0x00000683;
            d = bits(0, 4, 8, 15, 23); // FPU, TSC, CX8, CMOV, MMX
        }
#endif
    }
    switch (leaf) {
    case 0:
        if (vm.software()) a = 0x15;
        else if (a > kMaxLeaf || apic || hw_xsave) a = kMaxLeaf;
        break;
    case 1: {
        b = (b & 0xFF00u) | ids << 16 | cpu_index << 24; // CLFLUSH size, the CPUs and the ID of this one
        c &= ~bits(2, 3, 5, 6, 7, 8, 14, 15, 18, 21, 24, 27); // DTES64 MONITOR VMX SMX EST TM2 xTPR PDCM DCA x2APIC TSC-deadline OSXSAVE
        if (!hw_xsave) c &= ~bits(12, 26, 28, 29); // FMA XSAVE AVX F16C
        else {
            if (!hw_avx) c &= ~bits(12, 28, 29); // FMA AVX F16C require AVX in XCR0
            if (osxsave) c |= bits(27);          // OSXSAVE mirrors guest CR4.OSXSAVE
        }
        if (!hw_pcid) c &= ~bits(17); // PCID requires HW VM with 64-bit long mode and nested paging
        c |= bits(31);
        d &= ~bits(7, 9, 12, 14, 21, 22, 28, 29, 31); // MCE APIC MTRR MCA DS ACPI HTT TM PBE
        if (apic) {
            if (!vm.software()) c |= bits(21, 24);
            d |= bits(9) | (cpus > 1 ? bits(28) : 0u);
        }
        break;
    }
    case 4:
        if ((a & 31u) == 0) break;
        a = (a & 0x3FFFu) | ((a >> 5 & 7u) >= 3 ? ids - 1u : 0u) << 14 | (ids > 64 ? 63u : ids - 1u) << 26; // the last level is shared
        break;
    case 5:
    case 8:
    case 9:
    case 10:
    case 0xC:
        a = b = c = d = 0;
        break;
    case 0xD:
        a = b = c = d = 0;
#if defined(__x86_64__) || defined(__i386__)
        if (hw_xsave) {
            const uint32_t xcr0_mask = hc_all.ld_0.a & (hw_avx ? 0x7u : 0x3u);
            const uint32_t ymm_sz = hc_all.ld_2.a ? hc_all.ld_2.a : 256u;
            const uint32_t ymm_off = hc_all.ld_2.b ? hc_all.ld_2.b : 576u;
            const uint32_t max_sz = (xcr0_mask & 4u) ? (ymm_off + ymm_sz) : 576u;
            if (sub == 0u) {
                a = xcr0_mask;
                b = osxsave ? max_sz : 576u;
                c = max_sz;
                d = 0u;
            } else if (sub == 1u) {
                a = hc_all.ld_1.a & 1u; // XSAVEOPT
                b = c = d = 0u;
            } else if (sub == 2u && (xcr0_mask & 4u) != 0u) {
                a = ymm_sz;
                b = ymm_off;
                c = hc_all.ld_2.c & 3u;
                d = 0u;
            }
        }
#endif
        break;
    case 6:
        a = apic ? bits(2) : 0u; // the APIC's timer never stops
        b = c = d = 0;
        break;
    case 0xB: // threads of a core, cores of the package
        if (!apic) {
            a = b = c = d = 0;
            break;
        }
        a = sub == 1 ? id_bits : 0u;
        b = sub == 0 ? 1u : sub == 1 ? cpus : 0u;
        c = sub | (sub < 2 ? (sub + 1u) << 8 : 0u);
        d = cpu_index;
        break;
    case 7:
        if (sub != 0) {
            a = b = c = d = 0;
            break;
        }
        a = 0;
        b &= bits(0, 3, 7, 8, 9, 18, 19, 20, 23, 24, 29) | (hw_pcid ? bits(10) : 0u) | (hw_avx ? bits(5) : 0u); // FSGSBASE BMI1 [AVX2] SMEP BMI2 ERMS [INVPCID] RDSEED ADX SMAP CLFLUSHOPT CLWB SHA
        c &= bits(2, 8);                                  // UMIP GFNI
        d = 0;
        break;
    case kExtended:
        if (a > kMaxExtended) a = kMaxExtended;
        break;
    case 0x80000001:
        c &= bits(0, 4, 5, 6, 7, 8);      // LAHF CR8 LZCNT SSE4A MISALIGNSSE PREFETCHW
        d &= ~bits(7, 9, 12, 14);         // MCE APIC MTRR MCA
        if (!hw_vm) d &= ~bits(27);       // RDTSCP on HW VM only
        if (apic) d |= bits(9);
        break;
    case 0x80000007:
        a = b = c = 0;
        d &= bits(8); // invariant TSC
        break;
    case 0x80000008:
        b = d = 0;
        c = apic ? (cpus - 1u) | id_bits << 12 : 0u;
        break;
    default:
        break;
    }
    if (leaf == 0x80000001 && !(vm.caps().caps & abi::kVmCapNestedPaging)) d &= ~bits(20); // NX: the kernel's shadow tables have none
    if (leaf == 0x80000001 && !(vm.caps().caps & abi::kVmCapLong64)) d &= ~bits(11, 29);  // SYSCALL LM
    r.rax = a, r.rbx = b, r.rcx = c, r.rdx = d;
}

void Cpu::cpuid(abi::x86::VmRun& r) const {
    const uint32_t leaf = static_cast<uint32_t>(r.rax);
    bool osxsave = false;
    if (!_vm.software() && _vm.caps().backend != abi::kVmBackendVm86 &&
        (_vm.caps().caps & abi::kVmCapXsave) != 0u && (leaf == 1u || leaf == 0xDu)) {
        abi::x86::VmRegs regs{};
        if (const_cast<Cpu*>(this)->get_regs(regs)) osxsave = (regs.cr4 & kCr4Osxsave) != 0u;
    }
    fill_cpuid(_vm, _machine, _index, osxsave, r);
}

void Cpu::cpuid_io(abi::x86::VmRegs& g) const {
    abi::x86::VmRun r{};
    r.rax = g.rax, r.rcx = g.rcx;
    fill_cpuid(_vm, _machine, _index, (g.cr4 & kCr4Osxsave) != 0u, r);
    g.rax = r.rax, g.rbx = r.rbx, g.rcx = r.rcx, g.rdx = r.rdx;
}

bool Cpu::msr_io(uint32_t index, bool read, uint64_t& v, abi::x86::VmRegs& g) {
    if (_machine.has_apic() && (_lapic.msr(index, read, v) || _machine.clock().msr(_vm, index, read, v))) return true;
    auto is_canonical = [](uint64_t addr) { return static_cast<int64_t>(addr << 16) >> 16 == static_cast<int64_t>(addr); };
    auto valid_pat = [](uint64_t pat) {
        for (uint32_t i = 0; i < 8; ++i) {
            const uint8_t mt = static_cast<uint8_t>((pat >> (i * 8u)) & 0xFFu);
            if (mt != 0 && mt != 1 && (mt < 4 || mt > 7)) return false;
        }
        return true;
    };
    auto rw = [&](uint64_t& reg) {
        if (read) v = reg;
        else reg = v;
        return true;
    };
    auto rw_canon = [&](uint64_t& reg) {
        if (read) return v = reg, true;
        if (!is_canonical(v)) return false;
        reg = v;
        return true;
    };
    auto rw_lo32 = [&](uint64_t& reg) {
        if (read) return v = reg, true;
        if (v >> 32) return false;
        reg = v;
        return true;
    };
    switch (index) {
    case kMsrEfer:
        if (read) return v = g.efer, true;
        if (v & ~(kEferSce | kEferLma | (_vm.caps().caps & abi::kVmCapLong64 ? kEferLme : 0u) | (_vm.caps().caps & abi::kVmCapNestedPaging ? kEferNxe : 0u))) return false;
        if ((g.cr0 & kCr0Pg) && ((v ^ g.efer) & kEferLme)) return false; // cannot toggle LME while paging is enabled
        g.efer = (v & ~kEferLma) | ((g.cr0 & kCr0Pg) && (v & kEferLme) ? kEferLma : 0u);
        return true;
    case kMsrStar: return rw(_star);
    case kMsrLstar: return rw_canon(_lstar);
    case kMsrCstar: return rw_canon(_cstar);
    case kMsrSfmask: return rw_lo32(_sfmask);
    case kMsrFsBase: return rw_canon(g.fs.base);
    case kMsrGsBase: return rw_canon(g.gs.base);
    case kMsrKernelGsBase: return rw_canon(_interpreter.state().kernel_gs_base);
    case kMsrTscAux: return rw_lo32(_tsc_aux);
    case kMsrPat:
        if (read) return v = _pat, true;
        if (!valid_pat(v)) return false;
        _pat = v;
        return true;
    case kMsrSysenterCs: return rw(_sysenter_cs);
    case kMsrSysenterEsp: return rw_canon(_sysenter_esp);
    case kMsrSysenterEip: return rw_canon(_sysenter_eip);
    case kMsrTsc:
        if (read) v = rdtsc();
        return true;
    case kMsrApicBase: // no local APIC
        if (read) return v = 0, true;
        return (v & 0x2FFu) == 0 && (v >> 52) == 0;
    case kMsrFeatureControl:
        if (!read) return false; // locked (bit 0 = 1)
        v = 1;
        return true;
    case kMsrPredCmd:
        return !read; // write-only (IBPB)
    case kMsrBiosSignId:
    case kMsrAmdNbConfig: // Linux sets a bit for each CPU
        if (read) v = 0;
        return true;
    case kMsrArchCapabilities:
        if (!read) return false; // read-only
        v = kArchCapNoPageSizeMc;
        return true;
    case kMsrMiscEnable: return rw(_misc_enable);
    default:
        if (read && _machine.firmware() && !_machine.firmware()->linux_user()) return v = 0, true; // DOS CPU probes (e.g. SPEEDSYS)
        return false;
    }
}

bool Cpu::msr(uint32_t index, bool read, uint64_t& v) {
    const bool need_regs = index == kMsrEfer || index == kMsrFsBase || index == kMsrGsBase;
    abi::x86::VmRegs regs{};
    if (need_regs && !get_regs(regs)) return false;
    const bool ok = msr_io(index, read, v, regs);
    return ok && (!need_regs || read || set_regs(regs));
}

} // namespace vrtl
