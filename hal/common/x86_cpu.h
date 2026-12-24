// x86 CPU identification, Linux-compatible topology decode and hwmon register allow-lists
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "hal/hal.h"

namespace hal::x86 {

struct CpuidRegs {
    uint32_t a, b, c, d;
};

// CPUID and MSR sources, real instructions in the HALs and recorded dumps in host tests.
struct CpuidSource {
    void* ctx;
    CpuidRegs (*cpuid)(void* ctx, uint32_t leaf, uint32_t sub);
    bool (*rdmsr)(void* ctx, uint32_t msr, uint64_t* out);
};

enum class Vendor : uint8_t { kOther, kIntel, kAmd, kHygon, kCentaur, kZhaoxin };

struct CpuIdent {
    Vendor   vendor = Vendor::kOther;
    uint32_t max_leaf = 0;
    uint32_t max_ext = 0;
    uint32_t family = 0;
    uint32_t model = 0;
    uint32_t stepping = 0;
    uint32_t leaf1_ebx = 0, leaf1_ecx = 0, leaf1_edx = 0;
    uint32_t ext1_ebx = 0, ext1_ecx = 0;
};

inline bool vendor_is(const CpuidRegs& r, const char* s) {
    const uint32_t w[3] = {r.b, r.d, r.c};
    for (int i = 0; i < 12; ++i) {
        if (static_cast<char>((w[i / 4] >> ((i % 4) * 8)) & 0xFFu) != s[i]) return false;
    }
    return true;
}

inline CpuIdent identify(const CpuidSource& src) {
    CpuIdent id;
    const CpuidRegs v = src.cpuid(src.ctx, 0, 0);
    id.max_leaf = v.a;
    if (vendor_is(v, "GenuineIntel")) id.vendor = Vendor::kIntel;
    else if (vendor_is(v, "AuthenticAMD")) id.vendor = Vendor::kAmd;
    else if (vendor_is(v, "HygonGenuine")) id.vendor = Vendor::kHygon;
    else if (vendor_is(v, "CentaurHauls")) id.vendor = Vendor::kCentaur;
    else if (vendor_is(v, "  Shanghai  ")) id.vendor = Vendor::kZhaoxin;
    if (id.max_leaf >= 1) {
        const CpuidRegs l1 = src.cpuid(src.ctx, 1, 0);
        id.leaf1_ebx = l1.b;
        id.leaf1_ecx = l1.c;
        id.leaf1_edx = l1.d;
        const uint32_t base_fam = (l1.a >> 8) & 0xFu;
        id.family = base_fam == 0xFu ? base_fam + ((l1.a >> 20) & 0xFFu) : base_fam;
        id.model = (l1.a >> 4) & 0xFu;
        if (id.family >= 6) id.model |= ((l1.a >> 16) & 0xFu) << 4;
        id.stepping = l1.a & 0xFu;
    }
    id.max_ext = src.cpuid(src.ctx, 0x80000000u, 0).a;
    if (id.max_ext < 0x80000000u || id.max_ext > 0x8000FFFFu) id.max_ext = 0;
    if (id.max_ext >= 0x80000001u) {
        const CpuidRegs e1 = src.cpuid(src.ctx, 0x80000001u, 0);
        id.ext1_ebx = e1.b;
        id.ext1_ecx = e1.c;
    }
    return id;
}

// Topology domains in Linux order (arch/x86/include/asm/topology.h).
enum Dom : uint32_t { kDomSmt, kDomCore, kDomModule, kDomTile, kDomDie, kDomDieGrp, kDomPkg, kDomCount };

struct TopoScan {
    uint32_t shift[kDomCount]{};
    uint32_t ncpus[kDomCount]{};
    uint32_t apic = 0;
    uint32_t ebx1_nproc_shift = 0;
    uint32_t nodes_per_pkg = 1;
    uint32_t node_id = 0;
    bool     xtopology = false;
};

// get_count_order(): smallest order with (1 << order) >= n.
inline uint32_t count_order(uint32_t n) {
    uint32_t o = 0;
    while (o < 31 && (1u << o) < n) ++o;
    return o;
}

inline void set_dom(TopoScan& t, uint32_t dom, uint32_t shift, uint32_t ncpus) {
    t.shift[dom] = shift;
    t.ncpus[dom] = ncpus;
    for (++dom; dom < kDomCount; ++dom) {
        t.shift[dom] = t.shift[dom - 1];
        t.ncpus[dom] = t.ncpus[dom - 1];
    }
}

// One subleaf of CPUID 0x0B / 0x1F / 0x80000026 (topology_ext.c topo_subleaf()).
inline bool topo_subleaf(const CpuidSource& src, TopoScan& t, uint32_t leaf, uint32_t sub, uint32_t* last_dom) {
    static constexpr uint32_t kMap0b1f[7] = {0, kDomSmt, kDomCore, kDomModule, kDomTile, kDomDie, kDomDieGrp};
    static constexpr uint32_t kMap26[5] = {0, kDomSmt, kDomCore, kDomTile, kDomDie};
    const uint32_t* map = leaf == 0x80000026u ? kMap26 : kMap0b1f;
    const uint32_t maxtype = leaf == 0x0Bu ? 3u : leaf == 0x1Fu ? 7u : 5u;
    const CpuidRegs r = src.cpuid(src.ctx, leaf, sub);
    const uint32_t nproc = r.b & 0xFFFFu, type = (r.c >> 8) & 0xFFu;
    if (nproc == 0 || type == 0) return false;
    uint32_t dom;
    if (type >= maxtype) {
        dom = *last_dom + 1;
    } else {
        dom = map[type];
        *last_dom = dom;
    }
    if (dom >= kDomCount) dom = kDomPkg;
    if (dom == kDomSmt) t.apic = r.d;
    set_dom(t, dom, r.a & 0x1Fu, nproc);
    return true;
}

inline bool parse_topology_leaf(const CpuidSource& src, TopoScan& t, uint32_t leaf) {
    uint32_t sub = 0, last_dom = 0;
    while (sub < 16 && topo_subleaf(src, t, leaf, sub, &last_dom)) ++sub;
    if (sub == 0) return false;
    if (t.shift[kDomSmt] == 0 && t.ncpus[kDomSmt] > 1) {
        t.shift[kDomSmt] = count_order(t.ncpus[kDomSmt]);
    }
    t.xtopology = true;
    return true;
}

inline bool parse_topology_ext(const CpuidSource& src, const CpuIdent& id, TopoScan& t) {
    if (id.max_leaf >= 0x1Fu && parse_topology_leaf(src, t, 0x1Fu)) return true;
    if (id.max_ext >= 0x80000026u && parse_topology_leaf(src, t, 0x80000026u)) return true;
    return id.max_leaf >= 0x0Bu && parse_topology_leaf(src, t, 0x0Bu);
}

inline void parse_legacy(const CpuidSource& src, const CpuIdent& id, TopoScan& t) {
    uint32_t cores = 1, smt_shift = 0;
    if (id.max_leaf >= 4) {
        const CpuidRegs r = src.cpuid(src.ctx, 4, 0);
        if ((r.a & 0x1Fu) != 0) cores = (r.a >> 26) + 1;
    }
    uint32_t core_shift = count_order(cores);
    if ((id.leaf1_edx & (1u << 28)) != 0) {
        if (t.ebx1_nproc_shift >= core_shift) smt_shift = t.ebx1_nproc_shift - core_shift;
        core_shift += smt_shift;
        cores <<= smt_shift;
    }
    set_dom(t, kDomSmt, smt_shift, 1u << smt_shift);
    set_dom(t, kDomCore, core_shift, cores);
}

inline bool parse_8000_0008(const CpuidSource& src, const CpuIdent& id, TopoScan& t) {
    if (id.max_ext < 0x80000008u) return false;
    const uint32_t c = src.cpuid(src.ctx, 0x80000008u, 0).c;
    const uint32_t nthreads = c & 0xFFu;
    uint32_t sft = (c >> 12) & 0xFu;
    if (sft == 0) sft = count_order(nthreads + 1);
    t.shift[kDomSmt] = 0;
    t.ncpus[kDomSmt] = 1;
    set_dom(t, kDomCore, sft, nthreads + 1);
    return true;
}

inline bool parse_8000_001e(const CpuidSource& src, const CpuIdent& id, TopoScan& t, bool hypervisor) {
    if ((id.ext1_ecx & (1u << 22)) == 0 || id.max_ext < 0x8000001Eu) return false;
    const CpuidRegs r = src.cpuid(src.ctx, 0x8000001Eu, 0);
    if (!t.xtopology) {
        t.apic = r.a;
        if (id.family >= 0x17) {
            const uint32_t nthreads = ((r.b >> 8) & 0xFFu) + 1;
            t.shift[kDomSmt] = count_order(nthreads);
            t.ncpus[kDomSmt] = nthreads;
        }
    }
    t.nodes_per_pkg = ((r.c >> 8) & 0x7u) + 1;
    t.node_id = r.c & 0xFFu;
    if (id.vendor == Vendor::kHygon && !hypervisor && id.model <= 3) {
        set_dom(t, kDomCore, 6, t.ncpus[kDomCore]);
    }
    return true;
}

inline void parse_fam10h_node_id(const CpuidSource& src, const CpuIdent& id, TopoScan& t) {
    uint64_t v = 0;
    if ((id.ext1_ecx & (1u << 19)) == 0 || !src.rdmsr || !src.rdmsr(src.ctx, 0xC001100Cu, &v)) return;
    t.nodes_per_pkg = static_cast<uint32_t>((v >> 3) & 0x7u) + 1;
    t.node_id = static_cast<uint32_t>(v & 0x7u);
}

// Linux cpu_parse_topology() + topo_set_ids() for the calling CPU.
inline CpuTopology decode_topology(const CpuidSource& src) {
    const CpuIdent id = identify(src);
    TopoScan t;
    set_dom(t, kDomSmt, 0, 1);
    set_dom(t, kDomCore, 0, 1);
    CpuTopology out{};
    out.valid = 1;
    if (id.max_leaf < 1) return out;
    t.apic = id.leaf1_ebx >> 24;
    t.ebx1_nproc_shift = count_order((id.leaf1_ebx >> 16) & 0xFFu);
    const bool hypervisor = (id.leaf1_ecx & (1u << 31)) != 0;
    switch (id.vendor) {
    case Vendor::kAmd:
    case Vendor::kHygon:
        if (parse_topology_ext(src, id, t) || parse_8000_0008(src, id, t)) {
            if (!parse_8000_001e(src, id, t, hypervisor)) parse_fam10h_node_id(src, id, t);
        }
        break;
    case Vendor::kCentaur:
    case Vendor::kZhaoxin:
        parse_legacy(src, id, t);
        break;
    case Vendor::kIntel:
        if (!parse_topology_ext(src, id, t)) parse_legacy(src, id, t);
        break;
    default:
        break;
    }
    const uint32_t a = t.apic;
    const uint32_t pkg_mask = t.shift[kDomPkg] >= 32 ? ~0u : (1u << t.shift[kDomPkg]) - 1u;
    out.hw_id = a;
    out.package = a >> t.shift[kDomDieGrp];
    out.die = a >> t.shift[kDomTile];
    out.core = (a & pkg_mask) >> t.shift[kDomSmt];
    out.thread = a & ((1u << t.shift[kDomSmt]) - 1u);
    out.node = t.node_id;
    // cpu_topology_fixup_amd(): pre-Zen core ids are node relative.
    if (id.vendor == Vendor::kAmd && id.family < 0x17 && t.nodes_per_pkg > 1 &&
        t.ncpus[kDomCore] / t.nodes_per_pkg != 0) {
        out.core %= t.ncpus[kDomCore] / t.nodes_per_pkg;
    }
    return out;
}

// MSRs that the power management driver may write; x86_pstate.h checks the values of those that set a voltage.
inline bool msr_writable(uint32_t msr) {
    switch (msr) {
    case 0x199u:      // IA32_PERF_CTL
    case 0x1B0u:      // IA32_ENERGY_PERF_BIAS
    case 0x770u:      // IA32_PM_ENABLE
    case 0x774u:      // IA32_HWP_REQUEST
    case 0xC0000086u: // MSR_K6_EPMR (AMD K6-2+/K6-III+ PowerNow!)
    case 0xC0010041u: // FIDVID_CTL (K8)
    case 0xC0010062u: // PStateCtl
    case 0xC00102B1u: // MSR_AMD_CPPC_ENABLE
    case 0xC00102B3u: // MSR_AMD_CPPC_REQ
        return true;
    default:
        return false;
    }
}

// Energy and idle state counters, limits and what holds the clock back (intel-power). Read only.
inline bool msr_counts_power(uint32_t msr) {
    switch (msr) {
    case 0x010u: // IA32_TIME_STAMP_COUNTER, the unit of the state counters
    case 0x0E2u: // MSR_PKG_CST_CONFIG_CONTROL
    case 0x3F8u: case 0x3F9u: case 0x3FAu: // package C3, C6, C7
    case 0x3FCu: case 0x3FDu: case 0x3FEu: // core C3, C6, C7
    case 0x606u: // MSR_RAPL_POWER_UNIT
    case 0x60Du: // package C2
    case 0x610u: case 0x611u: case 0x614u: // MSR_PKG_POWER_LIMIT, package energy, MSR_PKG_POWER_INFO
    case 0x619u: // DRAM energy
    case 0x630u: case 0x631u: case 0x632u: // package C8, C9, C10
    case 0x639u: case 0x641u: // energy of the cores and of graphics
    case 0x690u: case 0x6B0u: case 0x6B1u: // limit reasons of the cores, graphics and the ring
        return true;
    default:
        return false;
    }
}

// Package interrupt response time limits on Kaby Lake and Whiskey Lake mobile.
inline bool irtl_allowed(const CpuIdent& id, uint32_t msr) {
    return id.vendor == Vendor::kIntel && id.family == 6 && id.model == 0x8E &&
           ((msr >= 0x60A && msr <= 0x60C) || (msr >= 0x633 && msr <= 0x635));
}

// MSRs that hardware monitoring and power management drivers may read.
inline bool msr_allowed(uint32_t msr) {
    if (msr_writable(msr) || msr_counts_power(msr)) return true;
    switch (msr) {
    case 0x0CEu:      // MSR_PLATFORM_INFO, in _CPC of Intel CPUs
    case 0x0E7u:      // IA32_MPERF
    case 0x0E8u:      // IA32_APERF
    case 0x198u:      // IA32_PERF_STATUS
    case 0x771u:      // IA32_HWP_CAPABILITIES
    case 0xC0010042u: // FIDVID_STATUS (K8)
    case 0xC0010061u: // PStateCurLim
    case 0xC0010063u: // PStateStat
    case 0xC00102B0u: // MSR_AMD_CPPC_CAP1
    case 0x017u: // IA32_PLATFORM_ID: mobile/platform bits for the TjMax heuristic
    case 0x0EEu: // MSR_IA32_EXT_CONFIG: TjMax EE bit on Core 2
    case 0x19Cu: // IA32_THERM_STATUS
    case 0x1A2u: // MSR_TEMPERATURE_TARGET
    case 0x1B1u: // IA32_PACKAGE_THERM_STATUS
        return true;
    default:
        return false;
    }
}

// AMD Zen SMN thermal registers (amd-temp): Tctl and up to 12 CCD temperatures per bank.
inline constexpr uint32_t kSmnThmBase = 0x00059800u;
inline bool smn_allowed(uint32_t addr) {
    static constexpr uint32_t kCcdBanks[3] = {0x154u, 0x300u, 0x308u};
    if (addr == kSmnThmBase) return true;
    if ((addr & 3u) != 0) return false;
    for (uint32_t off : kCcdBanks) {
        if (addr >= kSmnThmBase + off && addr < kSmnThmBase + off + 12u * 4u) return true;
    }
    return false;
}

// AMD Fam15h M60h/M70h D0F0xBC_xD820_0C64 (HTC) and _0CA4 (reported temperature).
inline bool nbf0_allowed(uint32_t addr) {
    return addr == 0xD8200C64u || addr == 0xD8200CA4u;
}

inline bool amd_family_zen(const CpuIdent& id) {
    return (id.vendor == Vendor::kAmd && id.family >= 0x17) || (id.vendor == Vendor::kHygon && id.family == 0x18);
}

inline bool amd_family_f15_nbf0(const CpuIdent& id) {
    return id.vendor == Vendor::kAmd && id.family == 0x15 && (id.model & 0xF0u) >= 0x60 && (id.model & 0xF0u) <= 0x70;
}

// amd_smn_init(): root complex index of an AMD node, one root per node out of roots_per_node.
inline bool amd_node_root(uint32_t node, uint32_t num_nodes, uint32_t num_roots, uint32_t* root_index) {
    if (node >= num_nodes || num_roots == 0) return false;
    uint32_t per_node = num_roots / num_nodes;
    if (per_node == 0) per_node = 1;
    const uint32_t idx = node * per_node;
    if (idx >= num_roots) return false;
    *root_index = idx;
    return true;
}

} // namespace hal::x86
