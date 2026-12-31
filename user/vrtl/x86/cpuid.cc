// vrtl: CPUID and the model-specific registers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "machine.h"

#include "abi/endian.h"
#include "hw/kvm_para.h"
#include "hw/x86_cpuid.h"
#include "hw/x86_regs.h"
#include "libc/string.h"

namespace vrtl {

using namespace hw;

#if defined(__x86_64__) || defined(__i386__)
struct HostCpuidLeaf {
    uint32_t a, b, c, d;
};
struct HostCpuidCache {
    HostCpuidLeaf l0, l1, l7_0, ld_0, ld_1, ld_2, ext[cpuid::kExtLeafCount];
};
static const HostCpuidCache& host_cpuid_cache() {
    using namespace cpuid;
    static HostCpuidCache cache{};
    enum : uint32_t { kCacheUninit = 0, kCacheIniting = 1, kCacheReady = 2 };
    static uint32_t state = kCacheUninit;
    if (__builtin_expect(__atomic_load_n(&state, __ATOMIC_ACQUIRE) != kCacheReady, 0)) {
        uint32_t expected = kCacheUninit;
        if (__atomic_compare_exchange_n(&state, &expected, kCacheIniting, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            auto raw = [](uint32_t leaf, uint32_t sub) -> HostCpuidLeaf {
                HostCpuidLeaf r{leaf, 0, sub, 0};
                asm volatile("cpuid" : "+a"(r.a), "=b"(r.b), "+c"(r.c), "=d"(r.d));
                return r;
            };
            cache.l0 = raw(kLeafVendor, 0u);
            cache.l1 = cache.l0.a >= kLeafFeatures ? raw(kLeafFeatures, 0u) : HostCpuidLeaf{};
            cache.l7_0 = cache.l0.a >= kLeafStructuredFeatures ? raw(kLeafStructuredFeatures, 0u) : HostCpuidLeaf{};
            cache.ld_0 = cache.l0.a >= kLeafXsave ? raw(kLeafXsave, xsave::kSubMain) : HostCpuidLeaf{};
            cache.ld_1 = cache.l0.a >= kLeafXsave ? raw(kLeafXsave, xsave::kSubFeatures) : HostCpuidLeaf{};
            cache.ld_2 = cache.l0.a >= kLeafXsave ? raw(kLeafXsave, xsave::kSubYmm) : HostCpuidLeaf{};
            cache.ext[0] = raw(kLeafExtMax, 0u);
            const uint32_t max_ext = cache.ext[0].a;
            for (uint32_t i = 1u; i < kExtLeafCount; ++i) {
                cache.ext[i] = max_ext >= kLeafExtMax + i ? raw(kLeafExtMax + i, 0u) : HostCpuidLeaf{};
            }
            __atomic_store_n(&state, kCacheReady, __ATOMIC_RELEASE);
        } else {
            while (__atomic_load_n(&state, __ATOMIC_ACQUIRE) != kCacheReady) asm volatile("pause");
        }
    }
    return cache;
}

uint64_t host_features() { return uint64_t{host_cpuid_cache().l1.c} << 32 | host_cpuid_cache().l1.d; }
#endif

// The host's CPU without what this machine or the kernel's VM does not have: machine check, MTRRs,
// performance counters, nested virtualization. XSAVE/AVX/AVX2/FMA are exposed when kVmCapXsave is present.
// All CPUs are cores of one package.
static void fill_cpuid(const Vm& vm, const Machine& machine, uint32_t cpu_index, bool osxsave, uint8_t xcr0, abi::x86::VmRun& r) {
    using namespace cpuid;
    constexpr uint32_t kSoftCpuSignature = signature(6, 8, 3);
    constexpr uint32_t kSoftClflushBytes = 64u;
    constexpr uint32_t kSoftTscDenom = 1u, kSoftTscNumer = 100u, kSoftCrystalKhzDiv = 1000u / kSoftTscNumer;
    constexpr uint32_t kSoftPhysAddrBits = 40u, kSoftVirtAddrBits = 48u;

    const uint32_t leaf = static_cast<uint32_t>(r.rax), sub = static_cast<uint32_t>(r.rcx);
    const bool apic = machine.has_apic();
    const bool hw_vm = !vm.software() && vm.caps().backend != abi::kVmBackendVm86;
    const bool hw_pcid = hw_vm && (vm.caps().caps & (abi::kVmCapLong64 | abi::kVmCapNestedPaging)) == (abi::kVmCapLong64 | abi::kVmCapNestedPaging);
#if defined(__x86_64__) || defined(__i386__)
    const HostCpuidCache& hc_all = host_cpuid_cache();
    const bool hw_xsave = hw_vm && (vm.caps().caps & abi::kVmCapXsave) != 0u &&
                          hc_all.l0.a >= kLeafXsave && (hc_all.l1.c & l1_ecx::kXsave) != 0u &&
                          (hc_all.ld_0.a & xsave::kXcr0LegacyMask) == xsave::kXcr0LegacyMask;
    const bool hw_avx = hw_xsave && (hc_all.l1.c & l1_ecx::kAvx) != 0u &&
                        (hc_all.ld_0.a & xsave::kXcr0AvxMask) == xsave::kXcr0AvxMask;
#else
    const bool hw_xsave = false;
    const bool hw_avx = false;
    (void)osxsave;
    (void)xcr0;
#endif
    const uint32_t cpus = machine.cpus(), id_bits = cpus > 1 ? 32u - static_cast<uint32_t>(__builtin_clz(cpus - 1u)) : 0u, ids = 1u << id_bits;
    const uint32_t max_leaf = hw_xsave ? kLeafXsave : (apic ? kLeafTopology : kLeafStructuredFeatures);
    uint32_t a = leaf, b = 0, c = sub, d = 0;
    if (leaf >= kLeafHypervisor && leaf < kLeafExtMax) {
        a = b = c = d = 0;
        if (leaf == kLeafHypervisor) {
            a = kLeafHypervisorTsc;
            b = c = d = fourcc("vrtl");
        } else if (leaf == kLeafHypervisorTsc) {
            a = machine.tsc_khz();
        } else if (leaf == kLeafKvmBase && apic) { // Linux takes the x2APIC of hypervisors it knows
            a = kLeafKvmFeatures;
            static constexpr uint8_t name[13] = "KVMKVMKVM\0\0";
            b = abi::rd_le32(name), c = abi::rd_le32(name + 4), d = abi::rd_le32(name + 8);
        } else if (leaf == kLeafKvmFeatures && apic) {
            a = kKvmNopIoDelay | kKvmClock2 | kKvmClockStable | (vm.irqchip() ? (kKvmPvUnhalt | kKvmPvSendIpi) : 0u);
        }
    } else if (vm.software()) {
        // Software x86/x86-64 CPU: x86-64-v2 (SSE..SSE4.2, CX16, MOVBE, POPCNT, LAHF_LM, FXSR, PAE, PGE, CMOV, LM, SYSCALL, NX) + leaf 0x15 TSC.
        a = b = c = d = 0;
        if (leaf == kLeafVendor) {
            a = kLeafTscCrystal;
            b = kVendorIntelEbx, d = kVendorIntelEdx, c = kVendorIntelEcx;
        } else if (leaf == kLeafFeatures) {
            a = kSoftCpuSignature;
            b = l1_ebx::clflush_bytes(kSoftClflushBytes);
            c = l1_ecx::kSse3 | l1_ecx::kSsse3 | l1_ecx::kCx16 | l1_ecx::kSse41 | l1_ecx::kSse42 | l1_ecx::kMovbe | l1_ecx::kPopcnt;
            d = l1_edx::kFpu | l1_edx::kPse | l1_edx::kTsc | l1_edx::kMsr | l1_edx::kPae | l1_edx::kCx8 | l1_edx::kSep | l1_edx::kPge |
                l1_edx::kCmov | l1_edx::kPat | l1_edx::kPse36 | l1_edx::kClfsh | l1_edx::kMmx | l1_edx::kFxsr | l1_edx::kSse | l1_edx::kSse2;
        } else if (leaf == kLeafTscCrystal) {
            a = kSoftTscDenom;
            b = kSoftTscNumer;
            c = machine.tsc_khz() * kSoftCrystalKhzDiv;
        } else if (leaf == kLeafExtMax) {
            a = kLeafExtAddrSizes;
        } else if (leaf == kLeafExtFeatures) {
            c = ext1_ecx::kLahfLm;
            d = ext1_edx::kFpu | ext1_edx::kPse | ext1_edx::kTsc | ext1_edx::kMsr | ext1_edx::kPae | ext1_edx::kCx8 | ext1_edx::kSyscall |
                ext1_edx::kPge | ext1_edx::kCmov | ext1_edx::kPat | ext1_edx::kPse36 | ext1_edx::kNx | ext1_edx::kMmx | ext1_edx::kFxsr |
                ext1_edx::kLm;
        } else if (leaf >= kLeafBrand0 && leaf <= kLeafBrand2) {
            static constexpr uint8_t kBrand[48] = "vrtl x86-64 Virtual CPU";
            const uint8_t* const p = kBrand + (leaf - kLeafBrand0) * kBrandChunkBytes;
            a = abi::rd_le32(p), b = abi::rd_le32(p + 4), c = abi::rd_le32(p + 8), d = abi::rd_le32(p + 12);
        } else if (leaf == kLeafExtPower) {
            d = ext7_edx::kInvariantTsc;
        } else if (leaf == kLeafExtAddrSizes) {
            a = ext8::addr_sizes(kSoftPhysAddrBits, kSoftVirtAddrBits);
        }
        if (leaf >= kLeafCacheTlb && leaf < kLeafHypervisor) {
            r.rax = a, r.rbx = b, r.rcx = c, r.rdx = d;
            return;
        }
    } else if (leaf > kLeafExtAddrSizes || (leaf > max_leaf && leaf < kLeafExtMax)) {
        a = b = c = d = 0;
    } else {
#if defined(__x86_64__) || defined(__i386__)
        const HostCpuidCache& hc = hc_all;
        if (leaf == kLeafVendor) {
            a = hc.l0.a, b = hc.l0.b, c = hc.l0.c, d = hc.l0.d;
        } else if (leaf == kLeafFeatures) {
            a = hc.l1.a, b = hc.l1.b, c = hc.l1.c, d = hc.l1.d;
        } else if (leaf == kLeafStructuredFeatures) {
            if (sub == 0u) a = hc.l7_0.a, b = hc.l7_0.b, c = hc.l7_0.c, d = hc.l7_0.d;
            else a = b = c = d = 0;
        } else if (leaf == kLeafXsave) {
            a = b = c = d = 0;
        } else if (leaf >= kLeafExtMax && leaf <= kLeafExtAddrSizes) {
            const HostCpuidLeaf& el = hc.ext[leaf - kLeafExtMax];
            a = el.a, b = el.b, c = el.c, d = el.d;
        } else if (leaf == kLeafMonitor || leaf == kLeafThermalPower || leaf == kLeafReserved8 || leaf == kLeafDca ||
                   leaf == kLeafPmu || leaf == kLeafTopology || leaf == kLeafReservedC) {
            a = b = c = d = 0;
        } else {
            asm volatile("cpuid" : "+a"(a), "=b"(b), "+c"(c), "=d"(d));
        }
#else
        a = b = c = d = 0;
        if (leaf == kLeafVendor) {
            a = kLeafFeatures;
            b = kVendorIntelEbx, d = kVendorIntelEdx, c = kVendorIntelEcx;
        } else if (leaf == kLeafFeatures) {
            a = kSoftCpuSignature;
            d = l1_edx::kFpu | l1_edx::kTsc | l1_edx::kCx8 | l1_edx::kCmov | l1_edx::kMmx;
        }
#endif
    }
    switch (leaf) {
    case kLeafVendor:
        if (vm.software()) a = kLeafTscCrystal;
        else if (a > max_leaf || apic || hw_xsave) a = max_leaf;
        break;
    case kLeafFeatures: {
        b = (b & l1_ebx::kClflushSizeMask) | (ids << l1_ebx::kMaxLogicalIdsShift) | (cpu_index << l1_ebx::kInitialApicIdShift);
        c &= ~(l1_ecx::kDtes64 | l1_ecx::kMonitor | l1_ecx::kVmx | l1_ecx::kSmx | l1_ecx::kEst | l1_ecx::kTm2 |
               l1_ecx::kXtpr | l1_ecx::kPdcm | l1_ecx::kDca | l1_ecx::kX2apic | l1_ecx::kTscDeadline | l1_ecx::kOsxsave);
        if (!hw_xsave) c &= ~(l1_ecx::kFma | l1_ecx::kXsave | l1_ecx::kAvx | l1_ecx::kF16c);
        else {
            if (!hw_avx) c &= ~(l1_ecx::kFma | l1_ecx::kAvx | l1_ecx::kF16c); // require AVX in XCR0
            if (osxsave) c |= l1_ecx::kOsxsave;                               // mirrors guest CR4.OSXSAVE
        }
        if (!hw_pcid) c &= ~l1_ecx::kPcid; // requires HW VM with 64-bit long mode and nested paging
        c |= l1_ecx::kHypervisor;
        d &= ~(l1_edx::kMce | l1_edx::kApic | l1_edx::kMtrr | l1_edx::kMca | l1_edx::kDs | l1_edx::kAcpi |
               l1_edx::kHtt | l1_edx::kTm | l1_edx::kPbe);
        if (apic) {
            if (!vm.software()) c |= l1_ecx::kX2apic | l1_ecx::kTscDeadline;
            d |= l1_edx::kApic | (cpus > 1 ? l1_edx::kHtt : 0u);
        }
        break;
    }
    case kLeafCacheParams:
        if ((a & l4_eax::kTypeMask) == 0u) break;
        a = (a & l4_eax::kAttrMask) |
            ((((a >> l4_eax::kLevelShift) & l4_eax::kLevelMask) >= l4_eax::kLlcLevel ? ids - 1u : 0u) << l4_eax::kSharedShift) |
            ((ids > l4_eax::kCoresMax + 1u ? l4_eax::kCoresMax : ids - 1u) << l4_eax::kCoresShift); // the last level is shared
        break;
    case kLeafMonitor:
    case kLeafReserved8:
    case kLeafDca:
    case kLeafPmu:
    case kLeafReservedC:
        a = b = c = d = 0;
        break;
    case kLeafXsave:
        a = b = c = d = 0;
#if defined(__x86_64__) || defined(__i386__)
        if (hw_xsave) {
            const uint32_t xcr0_mask = hc_all.ld_0.a & (hw_avx ? xsave::kXcr0AvxMask : xsave::kXcr0LegacyMask);
            const uint32_t ymm_sz = hc_all.ld_2.a ? hc_all.ld_2.a : xsave::kYmmDefaultSize;
            const uint32_t ymm_off = hc_all.ld_2.b ? hc_all.ld_2.b : xsave::kLegacyAreaSize;
            const uint32_t max_sz = (xcr0_mask & xsave::kXcr0Ymm) ? (ymm_off + ymm_sz) : xsave::kLegacyAreaSize;
            if (sub == xsave::kSubMain) {
                a = xcr0_mask;
                b = ((xcr0 & xsave::kXcr0Ymm) && (xcr0_mask & xsave::kXcr0Ymm)) ? (ymm_off + ymm_sz) : xsave::kLegacyAreaSize;
                c = max_sz;
                d = 0u;
            } else if (sub == xsave::kSubFeatures) {
                a = hc_all.ld_1.a & xsave::kSub1EaxXsaveopt;
                b = c = d = 0u;
            } else if (sub == xsave::kSubYmm && (xcr0_mask & xsave::kXcr0Ymm) != 0u) {
                a = ymm_sz;
                b = ymm_off;
                c = hc_all.ld_2.c & xsave::kCompEcxFlagsMask;
                d = 0u;
            }
        }
#endif
        break;
    case kLeafThermalPower:
        a = apic ? l6_eax::kArat : 0u; // the APIC's timer never stops
        b = c = d = 0;
        break;
    case kLeafTopology: { // threads of a core, cores of the package
        if (!apic) {
            a = b = c = d = 0;
            break;
        }
        const uint32_t level_type = sub == topo::kSubSmt ? topo::kLevelSmt : sub == topo::kSubCore ? topo::kLevelCore : 0u;
        a = sub == topo::kSubCore ? id_bits : 0u;
        b = sub == topo::kSubSmt ? 1u : sub == topo::kSubCore ? cpus : 0u;
        c = sub | (level_type << topo::kLevelTypeShift);
        d = cpu_index;
        break;
    }
    case kLeafStructuredFeatures: {
        if (sub != 0u) {
            a = b = c = d = 0;
            break;
        }
        a = 0;
        const uint32_t priv_cr4_b = (hw_vm || vm.software()) ? (l7_ebx::kFsgsbase | l7_ebx::kSmep | l7_ebx::kSmap) : 0u;
        const uint32_t priv_cr4_c = (hw_vm || vm.software()) ? l7_ecx::kUmip : 0u;
        b &= (priv_cr4_b | l7_ebx::kBmi1 | l7_ebx::kBmi2 | l7_ebx::kErms | l7_ebx::kRdseed |
              l7_ebx::kAdx | l7_ebx::kClflushopt | l7_ebx::kClwb | l7_ebx::kSha) |
             (hw_pcid ? l7_ebx::kInvpcid : 0u) | (hw_avx ? l7_ebx::kAvx2 : 0u);
        c &= priv_cr4_c | l7_ecx::kGfni;
        d = 0;
        break;
    }
    case kLeafExtMax:
        if (a > kLeafExtAddrSizes) a = kLeafExtAddrSizes;
        break;
    case kLeafExtFeatures:
        c &= ext1_ecx::kLahfLm | ext1_ecx::kCr8Legacy | ext1_ecx::kLzcnt | ext1_ecx::kSse4a |
             ext1_ecx::kMisalignSse | ext1_ecx::kPrefetchw;
        d &= ~(ext1_edx::kMce | ext1_edx::kApic | ext1_edx::kMtrr | ext1_edx::kMca);
        if (!hw_vm) d &= ~ext1_edx::kRdtscp; // RDTSCP on HW VM only
        if (apic) d |= ext1_edx::kApic;
        break;
    case kLeafExtPower:
        a = b = c = 0;
        d &= ext7_edx::kInvariantTsc;
        break;
    case kLeafExtAddrSizes:
        b = d = 0;
        c = apic ? (cpus - 1u) | (id_bits << ext8::kApicIdSizeShift) : 0u;
        break;
    default:
        break;
    }
    if (leaf == kLeafExtFeatures && !(vm.caps().caps & abi::kVmCapNestedPaging)) d &= ~ext1_edx::kNx; // shadow tables have no NX
    if (leaf == kLeafExtFeatures && !(vm.caps().caps & abi::kVmCapLong64)) d &= ~(ext1_edx::kSyscall | ext1_edx::kLm);
    r.rax = a, r.rbx = b, r.rcx = c, r.rdx = d;
}

void Cpu::cpuid(abi::x86::VmRun& r, bool osxsave) const {
    fill_cpuid(_vm, _machine, _index, osxsave, r.xcr0 ? r.xcr0 : static_cast<uint8_t>(cpuid::xsave::kXcr0X87), r);
}

void Cpu::cpuid_io(abi::x86::VmRegs& g) const {
    abi::x86::VmRun r{};
    r.rax = g.rax, r.rcx = g.rcx;
    fill_cpuid(_vm, _machine, _index, (g.cr4 & kCr4Osxsave) != 0u, static_cast<uint8_t>(cpuid::xsave::kXcr0X87), r);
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
