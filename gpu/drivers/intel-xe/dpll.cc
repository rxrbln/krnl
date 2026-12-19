// Intel Xe (DG1) combo PHY DPLLs: HDMI WRPLL and DP link rate dividers, enable/disable and DDI clock routing
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "display.h"
#include "xe_tables.h"
#include "abi/syscall.h"

namespace fb::xe {

namespace {

struct Params {
    uint32_t dco_integer, dco_fraction, pdiv, kdiv, qdiv_mode, qdiv_ratio;
};

// icl_wrpll_ref_clock(): the DPLL halves a 38.4 MHz reference itself (intel_dpll_mgr.c:2794-2806).
uint32_t wrpll_ref(uint32_t ref) { return ref == 38400 ? 19200 : ref; }

// icl_calc_dpll_state(); Display WA #22010492432 halves the fraction at 38.4 MHz (intel_dpll_mgr.c:2625-2636, 2914-2939).
PllState encode(const Params& p, uint32_t ref) {
    const uint32_t frac = ref == 38400 ? (p.dco_fraction + 1) / 2 : p.dco_fraction;
    PllState s;
    s.cfgcr0 = frac << reg::kCfgcr0DcoFracShift | p.dco_integer;
    s.cfgcr1 = p.qdiv_ratio << reg::kCfgcr1QdivRatioShift | (p.qdiv_mode ? reg::kCfgcr1QdivMode : 0) |
               p.kdiv << reg::kCfgcr1KdivShift | p.pdiv << reg::kCfgcr1PdivShift; // CFSELOVRD_NORMAL_XTAL = 0
    return s;
}

} // namespace

// icl_calc_wrpll() with icl_wrpll_get_multipliers() and icl_wrpll_params_populate() (intel_dpll_mgr.c:2537-2850).
bool wrpll_calc(uint32_t port_clock, uint32_t ref_khz, PllState& out) {
    static constexpr uint8_t kDividers[] = {2,  4,  6,  8,  10, 12, 14, 16, 18, 20, 24, 28, 30, 32, 36, 40,
                                            42, 44, 48, 50, 52, 54, 56, 60, 64, 66, 68, 70, 72, 76, 78, 80,
                                            84, 88, 90, 92, 96, 98, 100, 102, 3, 5, 7, 9, 15, 21};
    constexpr uint32_t kDcoMin = 7998000, kDcoMax = 10000000, kDcoMid = (kDcoMin + kDcoMax) / 2;
    if (!port_clock || port_clock > kDcoMax / 10) return false;
    const uint32_t afe = port_clock * 5;
    uint32_t best_div = 0, best_dco = 0, best_c = ~0u;
    for (uint8_t div : kDividers) {
        const uint32_t dco = afe * div;
        if (dco > kDcoMax || dco < kDcoMin) continue;
        const uint32_t c = dco > kDcoMid ? dco - kDcoMid : kDcoMid - dco;
        if (c < best_c) best_c = c, best_div = div, best_dco = dco;
    }
    if (!best_div) return false;
    uint32_t p = 0, q = 1, k = 1;
    if (best_div % 2 == 0) {
        if (best_div == 2) p = 2, q = 1, k = 1;
        else if (best_div % 4 == 0) p = 2, q = best_div / 4, k = 2;
        else if (best_div % 6 == 0) p = 3, q = best_div / 6, k = 2;
        else if (best_div % 5 == 0) p = 5, q = best_div / 10, k = 2;
        else if (best_div % 14 == 0) p = 7, q = best_div / 14, k = 2;
    } else if (best_div == 3 || best_div == 5 || best_div == 7) {
        p = best_div, q = 1, k = 1;
    } else {
        p = best_div / 3, q = 1, k = 3;
    }
    Params r{};
    r.kdiv = k == 3 ? 4 : k;
    r.pdiv = p == 2 ? 1 : p == 3 ? 2 : p == 5 ? 4 : p == 7 ? 8 : 0;
    if (!r.pdiv) return false;
    r.qdiv_ratio = q;
    r.qdiv_mode = q != 1;
    const uint32_t dco = static_cast<uint32_t>((uint64_t{best_dco} << 15) / wrpll_ref(ref_khz));
    r.dco_integer = dco >> 15;
    r.dco_fraction = dco & 0x7fff;
    out = encode(r, ref_khz);
    return true;
}

// icl_calc_dp_combo_pll(): exact link rate match; the 19.2 MHz table also serves 38.4 MHz (intel_dpll_mgr.c:2723-2743).
bool dp_pll_calc(uint32_t link_rate, uint32_t ref_khz, PllState& out) {
    const auto* t = ref_khz == 24000 ? tables::kDpComboPll24 : tables::kDpComboPll192;
    constexpr size_t n = sizeof(tables::kDpComboPll24) / sizeof(tables::kDpComboPll24[0]);
    static_assert(n == sizeof(tables::kDpComboPll192) / sizeof(tables::kDpComboPll192[0]));
    for (size_t i = 0; i < n; ++i)
        if (t[i].clock == link_rate) {
            out = encode({t[i].dco_integer, t[i].dco_fraction, t[i].pdiv, t[i].kdiv, t[i].qdiv_mode, t[i].qdiv_ratio},
                         ref_khz);
            return true;
        }
    return false;
}

// icl_ddi_combo_pll_get_freq() (intel_dpll_mgr.c:2852-2912).
uint32_t pll_freq(const PllState& s, uint32_t ref_khz) {
    const uint32_t ref = wrpll_ref(ref_khz);
    const uint32_t pd = (s.cfgcr1 & reg::kCfgcr1PdivMask) >> reg::kCfgcr1PdivShift;
    const uint32_t kd = (s.cfgcr1 & reg::kCfgcr1KdivMask) >> reg::kCfgcr1KdivShift;
    const uint32_t p0 = pd == 1 ? 2 : pd == 2 ? 3 : pd == 4 ? 5 : pd == 8 ? 7 : 0;
    const uint32_t p2 = kd == 1 ? 1 : kd == 2 ? 2 : kd == 4 ? 3 : 0;
    const uint32_t p1 = s.cfgcr1 & reg::kCfgcr1QdivMode ? (s.cfgcr1 & reg::kCfgcr1QdivRatioMask) >> reg::kCfgcr1QdivRatioShift : 1;
    uint32_t frac = (s.cfgcr0 & reg::kCfgcr0DcoFracMask) >> reg::kCfgcr0DcoFracShift;
    if (ref_khz == 38400) frac *= 2;
    const uint32_t dco = (s.cfgcr0 & reg::kCfgcr0DcoIntMask) * ref + frac * ref / 0x8000;
    if (!p0 || !p1 || !p2) return 0;
    return dco / (p0 * p1 * p2 * 5);
}

// combo_pll_enable(): power, dividers, enable and lock; CDCLK already covers the voltage (intel_dpll_mgr.c:3961-4033).
bool dpll_enable(Device& d, uint32_t pll, const PllState& s) {
    const uint32_t en = reg::dg1_dpll_enable(pll);
    d.rmw(en, 0, reg::kPllPowerEnable);
    if (!d.wait(en, reg::kPllPowerState, reg::kPllPowerState, 1000)) return d.fail("dpll: power state timeout");
    d.wr(reg::dg1_dpll_cfgcr0(pll), s.cfgcr0);
    d.wr(reg::dg1_dpll_cfgcr1(pll), s.cfgcr1);
    (void)d.rd(reg::dg1_dpll_cfgcr1(pll));
    d.rmw(en, 0, reg::kPllEnable);
    if (!d.wait(en, reg::kPllLock, reg::kPllLock, 1000)) return d.fail("dpll: lock timeout");
    return true;
}

// icl_pll_disable() (intel_dpll_mgr.c:4081-4110).
void dpll_disable(Device& d, uint32_t pll) {
    const uint32_t en = reg::dg1_dpll_enable(pll);
    d.rmw(en, reg::kPllEnable, 0);
    (void)d.wait(en, reg::kPllLock, 0, 1000);
    d.rmw(en, reg::kPllPowerEnable, 0);
    (void)d.wait(en, reg::kPllPowerState, 0, 1000);
}

// dg1_ddi_enable_clock(): select, then clear CLK_OFF in a separate write (intel_ddi.c:1559-1573, 1690-1713).
void ddi_clock_enable(Device& d, uint32_t phy, uint32_t pll) {
    const uint32_t r = reg::dg1_dpclka_cfgcr0(phy), sh = reg::dg1_dpclka_sel_shift(phy);
    d.rmw(r, 3u << sh, (pll % 2) << sh);
    d.rmw(r, reg::dg1_dpclka_off(phy), 0);
}

void ddi_clock_disable(Device& d, uint32_t phy) { d.rmw(reg::dg1_dpclka_cfgcr0(phy), 0, reg::dg1_dpclka_off(phy)); }

} // namespace fb::xe
