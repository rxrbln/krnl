// Host test: every Intel PCI device ID goes to at most one driver, every listed one to exactly one; ID tables keep
// overlaps to PRM entries before their platform range
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "drivers/fb_drv.h"
#include "drivers/intel-xe/xe.h"
#include "drivers/intel-common/devid.h"
#include "ids.h"
#include <stdio.h>

namespace fb {
// Distinct addresses only, the test never probes
FbDev* probe_intel_i810_pci(abi::IoRing&, const abi::PciDevInfo&) { return reinterpret_cast<FbDev*>(1 * 0); }
FbDev* probe_intel_i915_pci(abi::IoRing&, const abi::PciDevInfo&) { return reinterpret_cast<FbDev*>(2 * 0); }
FbDev* probe_intel_poulsbo_pci(abi::IoRing&, const abi::PciDevInfo&) { return reinterpret_cast<FbDev*>(3 * 0); }
FbDev* probe_intel_i965_pci(abi::IoRing&, const abi::PciDevInfo&) { return reinterpret_cast<FbDev*>(4 * 0); }
FbDev* probe_intel_i740_pci(abi::IoRing&, const abi::PciDevInfo&) { return reinterpret_cast<FbDev*>(6 * 0); }
#ifndef IDS_NO_PLATFORM
FbDev* probe_intel_xe_pci(abi::IoRing&, const abi::PciDevInfo&) { return reinterpret_cast<FbDev*>(5 * 0); }
#endif
} // namespace fb

namespace {

int fails = 0, checks = 0;
void check(bool ok, const char* what, unsigned id = ~0u) {
    ++checks;
    if (ok) return;
    ++fails;
    if (id != ~0u) printf("FAIL %s: device %04x\n", what, id);
    else printf("FAIL %s\n", what);
}

struct Driver {
    fb::Probe probe;
    const char* name;
    bool (*claims)(uint16_t); // by ID range, nullptr for table-only drivers
};
const Driver kDrivers[] = {
    {fb::probe_intel_i810_pci, "i810", nullptr},  {fb::probe_intel_i915_pci, "i915", nullptr},
    {fb::probe_intel_poulsbo_pci, "poulsbo", nullptr}, {fb::probe_intel_i965_pci, "i965", nullptr}, {fb::probe_intel_i740_pci, "i740", nullptr},
    {fb::probe_intel_gen6_pci, "gen6", fb::intel_gen6_claims}, {fb::probe_intel_xe_pci, "xe", fb::intel_xe_claims},
    {fb::probe_intel_gen8_pci, "gen8", fb::intel_gen8_claims},
};
constexpr size_t kNumDrivers = sizeof(kDrivers) / sizeof(kDrivers[0]);

int driver_of(fb::Probe p) {
    for (size_t i = 0; i < kNumDrivers; ++i)
        if (kDrivers[i].probe == p) return static_cast<int>(i);
    return -1;
}

void test_overlap_rule() {
    using fb::intel::IdRange;
    constexpr IdRange<int> kPrmFirst[] = {{0x10, 0x10, 1}, {0x00, 0xff, 2}};
    constexpr IdRange<int> kRangeFirst[] = {{0x00, 0xff, 2}, {0x10, 0x10, 1}};
    constexpr IdRange<int> kPartial[] = {{0x00, 0x7f, 1}, {0x40, 0xff, 2}};
    constexpr IdRange<int> kInverted[] = {{0x20, 0x10, 1}};
    constexpr IdRange<int> kDisjoint[] = {{0x00, 0x0f, 1}, {0x10, 0x1f, 2}};
    static_assert(fb::intel::ids_ok(kPrmFirst) && fb::intel::ids_ok(kDisjoint));
    static_assert(!fb::intel::ids_ok(kRangeFirst) && !fb::intel::ids_ok(kPartial) && !fb::intel::ids_ok(kInverted));
    check(fb::intel::match_id(kPrmFirst, 0x10) == 1 && fb::intel::match_id(kPrmFirst, 0x11) == 2, "PRM entry wins");
    check(fb::intel::match_id(kDisjoint, 0x20, -1) == -1, "no match gives none");
}

} // namespace

int main() {
    test_overlap_rule();
    fb::IntelEntry table[512];
    const size_t nt = fb::intel_table(table, 512);
    check(nt > 0 && nt < 512, "probe.cc Intel table read");
    for (size_t i = 0; i < nt; ++i) check(driver_of(table[i].probe) >= 0, "Intel table entry with an unknown driver", table[i].device);
    // Table entries of one ID agree on the driver
    for (size_t i = 0; i < nt; ++i)
        for (size_t j = i + 1; j < nt; ++j)
            if (table[i].device == table[j].device) check(table[i].probe == table[j].probe, "conflicting table entries", table[i].device);
    unsigned listed = 0, claimed = 0;
    for (unsigned id = 0; id < 0x10000; ++id) {
        const auto did = static_cast<uint16_t>(id);
        // What probe_pci_table maps and probes: the exact entries, else intel_probe_for()
        int table_drv = -1;
        for (size_t i = 0; i < nt; ++i)
            if (table[i].device == id) table_drv = driver_of(table[i].probe);
        const fb::Probe range = fb::intel_dispatch(did);
        if (range) check(driver_of(range) >= 0 && kDrivers[driver_of(range)].claims, "intel_probe_for gives a driver unknown to this test", id);
        // Every driver that would take the ID by its own claim, so no order of intel_probe_for hides an overlap
        bool by[kNumDrivers] = {};
        if (table_drv >= 0) by[table_drv] = true;
        for (size_t k = 0; k < kNumDrivers; ++k)
            if (kDrivers[k].claims && kDrivers[k].claims(did)) by[k] = true;
        unsigned n = 0;
        for (bool b : by) n += b;
        check(n <= 1, "device claimed by more than one driver", id);
        if (table_drv >= 0) ++listed, check(n == 1, "listed device without exactly one driver", id);
        if (table_drv < 0) check((range != nullptr) == (n == 1) && (!range || by[driver_of(range)]), "intel_probe_for disagrees with the claims", id);
        claimed += n != 0;
    }
#ifndef IDS_NO_PLATFORM
    // PRM IDs (TGL and DG1 vol 4, RKL vol 3) and samples of the platform ranges
    struct Want { uint16_t id; fb::xe::Platform p; };
    using P = fb::xe::Platform;
    const Want kWant[] = {
        {0x4905, P::kDg1}, {0x4907, P::kDg1}, {0x4908, P::kDg1}, {0x9a40, P::kTgl}, {0x9a49, P::kTgl}, {0x9a60, P::kTgl},
        {0x9a68, P::kTgl}, {0x9a70, P::kTgl}, {0x9a78, P::kTgl}, {0x9af8, P::kTgl}, {0x4c8a, P::kRkl}, {0x4c9e, P::kRkl},
        {0x4680, P::kAdlS}, {0x4690, P::kAdlS}, {0x46a6, P::kAdlP}, {0x4626, P::kAdlP}, {0x46d1, P::kAdlN},
        {0xa780, P::kRplS}, {0xa7a0, P::kRplP}, {0xa721, P::kRplP}, {0xe212, P::kBmg}, {0xe223, P::kBmg},
    };
    for (const Want& w : kWant) {
        const fb::xe::PlatformInfo* p = fb::xe::platform_for(w.id);
        check(p && p->id == w.p, "platform", w.id);
        if (p) check(p->lmem == (w.p == P::kDg1 || w.p == P::kBmg), "LMEM flag", w.id);
    }
    // Gen6 and older parts stay with their drivers
    static constexpr uint16_t kOld[] = {0x0412, 0x0a16, 0x0126, 0x2a42, 0x2e22, 0x0102};
    for (uint16_t id : kOld)
        check(!fb::xe::platform_for(id), "xe must decline", id);
    check(!fb::xe::platform_for(0xe20b), "xe declines Battlemage IDs without support", 0xe20b);
#endif
    static constexpr uint16_t kNotXe[] = {0x0412, 0x0102, 0xe20b};
    for (uint16_t id : kNotXe) check(!fb::intel_xe_claims(id), "xe claims", id);
    // Gen8 to Gen11: PRM-listed IDs, the platform ranges and the Linux lists of CHV, GLK, EHL and JSL
    static constexpr uint16_t kGen8[] = {0x1616, 0x1622, 0x1912, 0x1932, 0x591c, 0x87c0, 0x87ca, 0x5a85, 0x1a84, 0x3ea0,
                                         0x3e9f, 0x9bc5, 0x8a52, 0x8a71, 0x22b1, 0x3185, 0x4571, 0x4e61};
    for (uint16_t id : kGen8) check(fb::intel_dispatch(id) == fb::probe_intel_gen8_pci, "gen8 takes", id);
    static constexpr uint16_t kNotGen8[] = {0x0412, 0x0a16, 0x5a52, 0x9a49, 0x4905, 0x4c8a, 0x4680, 0x4500, 0x4e00, 0x22b4, 0x3186};
    for (uint16_t id : kNotGen8) check(!fb::intel_gen8_claims(id), "gen8 must decline", id);
    // BAR0 (MMIO plus GGTT) uncached, BAR2 aperture write-combining for xe, gen8 and gen6
    for (uint16_t id : kGen8) check(fb::wc_mask(0x8086, id, fb::intel_dispatch(id)) == 1u << 2, "gen8 BAR0 uncached", id);
    static constexpr uint16_t kXeIds[] = {0x9a49, 0x56a0, 0x4680}, kGen6Ids[] = {0x0412, 0x0126};
    for (uint16_t id : kXeIds) check(fb::wc_mask(0x8086, id, fb::probe_intel_xe_pci) == 1u << 2, "xe BAR0 uncached", id);
    for (uint16_t id : kGen6Ids) check(fb::wc_mask(0x8086, id, fb::intel_dispatch(id)) == 1u << 2, "gen6 BAR0 uncached", id);
    // i740: BAR0 local memory write-combining, BAR1 registers uncached; both IDs of the PCI boards
    static constexpr uint16_t kI740Ids[] = {abi::kPciDevI740Agp, abi::kPciDevI740Pci};
    for (uint16_t id : kI740Ids) check(fb::wc_mask(0x8086, id, fb::probe_intel_i740_pci) == 1u, "i740 BAR1 uncached", id);
    check(fb::wc_mask(abi::kPciVendReal3d, abi::kPciDevI740Pci, fb::probe_intel_i740_pci) == 1u, "i740 PCI BAR1 uncached");
    check(fb::wc_mask(abi::kPciVendNvidia, 0x0a6c, fb::nvidia_dispatch()) == 1u << 1, "GT218 BAR0 uncached, BAR1 write-combining");
    printf("%u listed table IDs, %u IDs claimed by a driver\n", listed, claimed);
    printf("%d checks, %d failed\n", checks, fails);
    return fails != 0;
}
