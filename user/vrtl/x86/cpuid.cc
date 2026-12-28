// vrtl: CPUID and the model-specific registers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "machine.h"

#include "hw/kvm_para.h"
#include "hw/x86_regs.h"
#include "libc/string.h"

namespace vrtl {

using namespace hw;

// The host's CPU without what this machine or the kernel's VM does not have: TSC_AUX, machine check, MTRRs,
// performance counters, nested virtualization (XSAVE/AVX/AVX2 pass through on HW VMs when the host supports them).
// All CPUs are cores of one package.
void Cpu::cpuid(abi::x86::VmRun& r) const {
    const uint32_t leaf = static_cast<uint32_t>(r.rax), sub = static_cast<uint32_t>(r.rcx);
    const bool apic = _machine.has_apic();
    auto bits = [](auto... n) { return ((1u << n) | ...); };
    bool hw_xsave = false;
    uint32_t host_xcr0_lo = 0, host_xsave_max = 576u;
#if defined(__x86_64__) || defined(__i386__)
    if (!_vm.software() && (_vm.caps().caps & (abi::kVmCapProtected32 | abi::kVmCapLong64))) {
        static uint32_t xsave_cache = 0; // bit 0: initialized, bit 1: hw_xsave, bits 2..4: xcr0_lo, bits 16..31: max_size
        uint32_t v = __atomic_load_n(&xsave_cache, __ATOMIC_RELAXED);
        if (__builtin_expect(!(v & 1u), 0)) {
            bool ok = false;
            uint32_t xcr0 = 0, max_sz = 576u;
            uint32_t h0a = 0, h0b = 0, h0c = 0, h0d = 0;
            asm volatile("cpuid" : "+a"(h0a), "=b"(h0b), "+c"(h0c), "=d"(h0d));
            if (h0a >= 0xDu) {
                uint32_t h1a = 1, h1b = 0, h1c = 0, h1d = 0;
                asm volatile("cpuid" : "+a"(h1a), "=b"(h1b), "+c"(h1c), "=d"(h1d));
                if ((h1c & bits(26, 27)) == bits(26, 27)) {
                    uint32_t da = 0xDu, db = 0, dc = 0, dd = 0;
                    asm volatile("cpuid" : "+a"(da), "=b"(db), "+c"(dc), "=d"(dd));
                    xcr0 = da & 0x7u; // x87 | SSE | AVX (no AVX-512 / MPX / PKRU)
                    if ((xcr0 & 0x3u) == 0x3u) {
                        ok = true;
                        if (xcr0 & 0x4u) {
                            uint32_t ysz = 0xDu, yoff = 0, yc = 2u, yd = 0;
                            asm volatile("cpuid" : "+a"(ysz), "=b"(yoff), "+c"(yc), "=d"(yd));
                            max_sz = (ysz && yoff && yoff + ysz <= 0xFFFFu) ? (yoff + ysz) : 832u;
                        }
                    }
                }
            }
            v = 1u | (ok ? 2u : 0u) | (xcr0 << 2) | ((max_sz & 0xFFFFu) << 16);
            __atomic_store_n(&xsave_cache, v, __ATOMIC_RELAXED);
        }
        hw_xsave = (v & 2u) != 0;
        host_xcr0_lo = (v >> 2) & 0x7u;
        host_xsave_max = v >> 16;
    }
#endif
    const uint32_t cpus = _machine.cpus(), id_bits = cpus > 1 ? 32u - static_cast<uint32_t>(__builtin_clz(cpus - 1u)) : 0u, ids = 1u << id_bits;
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
            a = _machine.tsc_khz();
        } else if (leaf == kKvmLeaf && apic) { // Linux takes the x2APIC of hypervisors it knows
            a = kKvmLeaf + 1u;
            const char name[13] = "KVMKVMKVM\0\0";
            memcpy(&b, name, 4), memcpy(&c, name + 4, 4), memcpy(&d, name + 8, 4);
        } else if (leaf == kKvmLeaf + 1u && apic) {
            a = kKvmNopIoDelay | kKvmClock2 | kKvmClockStable;
        }
    } else if (_vm.software()) {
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
            c = _machine.tsc_khz() * 10u;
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
        asm volatile("cpuid" : "+a"(a), "=b"(b), "+c"(c), "=d"(d));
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
        if (_vm.software()) a = 0x15;
        else if (a > kMaxLeaf || apic) a = kMaxLeaf;
        break;
    case 1: {
        b = (b & 0xFF00u) | ids << 16 | _index << 24; // CLFLUSH size, the CPUs and the ID of this one
        c &= ~bits(2, 3, 5, 6, 7, 8, 14, 15, 17, 18, 21, 24); // DTES64 MONITOR VMX SMX EST TM2 xTPR PDCM PCID DCA x2APIC TSC-deadline
        if (!hw_xsave) {
            c &= ~bits(12, 26, 27, 28, 29); // FMA XSAVE OSXSAVE AVX F16C
        } else {
            abi::x86::VmRegs regs{};
            if (const_cast<Cpu*>(this)->get_regs(regs)) {
                if (regs.cr4 & kCr4Osxsave) c |= bits(27);
                else c &= ~bits(27);
            }
        }
        c |= bits(31);
        d &= ~bits(7, 9, 12, 14, 21, 22, 28, 29, 31); // MCE APIC MTRR MCA DS ACPI HTT TM PBE
        if (apic) {
            if (!_vm.software()) c |= bits(21, 24);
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
        d = _index;
        break;
    case 0xD: // XSAVE state enumeration (clamped to x87 + SSE + AVX)
        if (!hw_xsave) {
            a = b = c = d = 0;
            break;
        }
        if (sub == 0) {
            a = host_xcr0_lo;
            d = 0;
            c = host_xsave_max;
            if (b > host_xsave_max) b = host_xsave_max;
            if (b < 576u) b = 576u;
        } else if (sub == 1) {
            a &= bits(0, 1, 2); // XSAVEOPT, XSAVEC, XGETBV_ECX1 (no XSAVES/XSS)
            if (b > host_xsave_max) b = host_xsave_max;
            c = d = 0;
        } else if (sub == 2) {
            if (!(host_xcr0_lo & 0x4u)) a = b = c = d = 0;
        } else {
            a = b = c = d = 0;
        }
        break;
    case 7:
        if (sub != 0) {
            a = b = c = d = 0;
            break;
        }
        a = 0;
        b &= bits(0, 3, 7, 8, 9, 18, 19, 20, 23, 24, 29) | (hw_xsave ? bits(5) : 0u); // FSGSBASE BMI1 [AVX2] SMEP BMI2 ERMS RDSEED ADX SMAP CLFLUSHOPT CLWB SHA
        c &= bits(2, 8);                                                              // UMIP GFNI
        d = 0;
        break;
    case kExtended:
        if (a > kMaxExtended) a = kMaxExtended;
        break;
    case 0x80000001:
        c &= bits(0, 4, 5, 6, 7, 8);      // LAHF CR8 LZCNT SSE4A MISALIGNSSE PREFETCHW
        d &= ~bits(7, 9, 12, 14, 27);     // MCE APIC MTRR MCA RDTSCP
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
    if (leaf == 0x80000001 && !(_vm.caps().caps & abi::kVmCapNestedPaging)) d &= ~bits(20); // NX: the kernel's shadow tables have none
    if (leaf == 0x80000001 && !(_vm.caps().caps & abi::kVmCapLong64)) d &= ~bits(11, 29);  // SYSCALL LM
    r.rax = a, r.rbx = b, r.rcx = c, r.rdx = d;
}

void Cpu::cpuid_io(abi::x86::VmRegs& g) const {
    abi::x86::VmRun r{};
    r.rax = g.rax, r.rcx = g.rcx;
    cpuid(r);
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
