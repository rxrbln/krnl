// Host test for the nv-common display code (GF100, G80 and G94 classes): EDID/modes, PLLs, VBIOS tables, init
// opcodes and EVO against a register simulator
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/nv-common/disp.h"
#include "drivers/nv-common/pll.h"
#include "drivers/nv-common/init.h"
#include "drivers/nv-common/ddc.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <utility>
#include <vector>

using namespace fb::nv;
using namespace fb::modes;
using Device = fb::nv::Gpu;

// Hooks as installed by nv-fermi/driver.cc and nv-tesla/driver.cc.
static constexpr ChipOps kOpsGf100 = {"gf100", 0x070000, PllMap::kNone, true, true, pll_prog_gf100, nullptr};
static constexpr ChipOps kOpsNv50 = {"g80", 0x00330c, PllMap::kNv50, false, false, pll_prog_nv50, nullptr};
static constexpr ChipOps kOpsG94 = {"g94", 0x070000, PllMap::kG84, false, true, pll_prog_nv50, nullptr};
using fb::FbDev;

static int g_pass = 0, g_fail = 0;
#define CHECK(c, ...)                                                                                                  \
    do {                                                                                                               \
        if (c) {                                                                                                       \
            ++g_pass;                                                                                                  \
        } else {                                                                                                       \
            ++g_fail;                                                                                                  \
            std::printf("FAIL %s:%d: %s: ", __FILE__, __LINE__, #c);                                                   \
            std::printf(__VA_ARGS__);                                                                                  \
            std::printf("\n");                                                                                         \
        }                                                                                                              \
    } while (0)

// ---------------------------------------------------------------------------------------------------------------
// Reference transliterations (independent of the driver code)

struct RefRaster {
    uint32_t h_active, h_synce, h_blanke, h_blanks, v_active, v_synce, v_blanke, v_blanks, blankus;
};
// nouveau dispnv50/head.c nv50_head_atomic_check_mode(), progressive modes (crtc_hblank_end == htotal).
static RefRaster ref_raster(const ModeTiming& m) {
    RefRaster r{};
    r.h_active = m.htotal;
    r.h_synce = m.hsync_end - m.hsync_start - 1u;
    r.h_blanke = m.htotal - m.hsync_start - 1u;
    r.h_blanks = r.h_blanke + m.hdisplay;
    r.v_active = m.vtotal;
    r.v_synce = m.vsync_end - m.vsync_start - 1u;
    r.v_blanke = m.vtotal - m.vsync_start - 1u;
    r.v_blanks = r.v_blanke + m.vdisplay;
    r.blankus = (r.v_active - m.vdisplay - 2u) * r.h_active * 1000u / m.clock;
    return r;
}

// nouveau nvkm/subdev/clk/pllgt215.c gt215_pll_calc() with pfN != NULL.
static bool ref_pll(const PllLimits& info, uint32_t freq, int& pN, int& pfN, int& pM, int& P) {
    unsigned best_err = ~0u;
    P = static_cast<int>(info.vco1.max / freq);
    if (P > info.max_p) P = info.max_p;
    if (P < info.min_p) P = info.min_p;
    int lM = static_cast<int>((info.refclk + info.vco1.in_max) / info.vco1.in_max);
    lM = std::max(lM, static_cast<int>(info.vco1.min_m));
    int hM = static_cast<int>((info.refclk + info.vco1.in_min) / info.vco1.in_min);
    hM = std::min(hM, static_cast<int>(info.vco1.max_m));
    lM = std::min(lM, hM);
    for (int M = lM; M <= hM; M++) {
        uint32_t tmp = freq * static_cast<uint32_t>(P) * static_cast<uint32_t>(M);
        int N = static_cast<int>(tmp / info.refclk);
        int fN = static_cast<int>(tmp % info.refclk);
        if (fN < static_cast<int>(info.refclk / 2)) N--;
        fN = static_cast<int>(tmp - static_cast<uint32_t>(N) * info.refclk);
        if (N < info.vco1.min_n) continue;
        if (N > info.vco1.max_n) break;
        unsigned err = static_cast<unsigned>(std::abs(static_cast<int>(freq) - static_cast<int>(info.refclk * N / M / P)));
        if (err < best_err) {
            best_err = err;
            pN = N;
            pM = M;
        }
        pfN = ((fN << 13) + static_cast<int>(info.refclk / 2)) / static_cast<int>(info.refclk);
        pfN = (pfN - 4096) & 0xffff;
        return true;
    }
    return false;
}

// nouveau nvkm/subdev/clk/pllnv04.c getMNP_single() / getMNP_double(), BIT major >= 0x60 (MIT).
struct RefMnp {
    int N1 = 0, M1 = 0, N2 = 0, M2 = 0, P = 0, clk = 0;
};
static RefMnp ref_mnp_single(const PllLimits& info, int clk) {
    RefMnp r;
    int minvco = info.vco1.min, maxvco = info.vco1.max;
    int minM = info.vco1.min_m, maxM = info.vco1.max_m;
    int minN = info.vco1.min_n, maxN = info.vco1.max_n;
    int minU = info.vco1.in_min, maxU = info.vco1.in_max;
    int minP = info.min_p, maxP = info.max_p_usable, crystal = info.refclk;
    int M, N, thisP, P, clkP, calcclk, delta, bestdelta = 0x7fffffff, bestclk = 0;
    P = 1 << maxP;
    if ((clk * P) < minvco) {
        minvco = clk * maxP;
        maxvco = minvco * 2;
    }
    if (clk + clk / 200 > maxvco) maxvco = clk + clk / 200;
    for (thisP = minP; thisP <= maxP; thisP++) {
        P = 1 << thisP;
        clkP = clk * P;
        if (clkP < minvco) continue;
        if (clkP > maxvco) goto out;
        for (M = minM; M <= maxM; M++) {
            if (crystal / M < minU) goto out;
            if (crystal / M > maxU) continue;
            N = (clkP * M + crystal / 2) / crystal;
            if (N < minN) continue;
            if (N > maxN) break;
            calcclk = ((N * crystal + P / 2) / P + M / 2) / M;
            delta = std::abs(calcclk - clk);
            if (delta < bestdelta) {
                bestdelta = delta, bestclk = calcclk;
                r.N1 = N, r.M1 = M, r.P = thisP, r.N2 = r.M2 = 1;
                if (delta == 0) goto out;
            }
        }
    }
out:
    r.clk = bestclk;
    return r;
}
static RefMnp ref_mnp_double(const PllLimits& info, int clk, int chip_version) {
    RefMnp r;
    int minvco1 = info.vco1.min, maxvco1 = info.vco1.max, minvco2 = info.vco2.min, maxvco2 = info.vco2.max;
    int minU1 = info.vco1.in_min, minU2 = info.vco2.in_min, maxU1 = info.vco1.in_max, maxU2 = info.vco2.in_max;
    int minM1 = info.vco1.min_m, maxM1 = info.vco1.max_m, minN1 = info.vco1.min_n, maxN1 = info.vco1.max_n;
    int minM2 = info.vco2.min_m, maxM2 = info.vco2.max_m, minN2 = info.vco2.min_n, maxN2 = info.vco2.max_n;
    int maxlog2P = info.max_p_usable, crystal = info.refclk;
    bool fixedgain2 = (minM2 == maxM2 && minN2 == maxN2);
    int M1, N1, M2, N2, log2P, clkP, calcclk1, calcclk2, calcclkout, delta, bestdelta = 0x7fffffff, bestclk = 0;
    int vco2 = (maxvco2 - maxvco2 / 200) / 2;
    for (log2P = 0; clk && log2P < maxlog2P && clk <= (vco2 >> log2P); log2P++)
        ;
    clkP = clk << log2P;
    if (maxvco2 < clk + clk / 200) maxvco2 = clk + clk / 200;
    for (M1 = minM1; M1 <= maxM1; M1++) {
        if (crystal / M1 < minU1) goto out;
        if (crystal / M1 > maxU1) continue;
        for (N1 = minN1; N1 <= maxN1; N1++) {
            calcclk1 = crystal * N1 / M1;
            if (calcclk1 < minvco1) continue;
            if (calcclk1 > maxvco1) break;
            for (M2 = minM2; M2 <= maxM2; M2++) {
                if (calcclk1 / M2 < minU2) break;
                if (calcclk1 / M2 > maxU2) continue;
                N2 = (clkP * M2 + calcclk1 / 2) / calcclk1;
                if (N2 < minN2) continue;
                if (N2 > maxN2) break;
                if (!fixedgain2) {
                    if (chip_version < 0x60)
                        if (N2 / M2 < 4 || N2 / M2 > 10) continue;
                    calcclk2 = calcclk1 * N2 / M2;
                    if (calcclk2 < minvco2) break;
                    if (calcclk2 > maxvco2) continue;
                } else
                    calcclk2 = calcclk1;
                calcclkout = calcclk2 >> log2P;
                delta = std::abs(calcclkout - clk);
                if (delta < bestdelta) {
                    bestdelta = delta, bestclk = calcclkout;
                    r.N1 = N1, r.M1 = M1, r.N2 = N2, r.M2 = M2, r.P = log2P;
                    if (delta == 0) goto out;
                }
            }
        }
    }
out:
    r.clk = bestclk;
    return r;
}

// nouveau nvkm/core/ramht.c nvkm_ramht_hash(), 512 entries.
static uint32_t ref_ramht_hash(uint32_t chid, uint32_t handle) {
    uint32_t hash = 0;
    while (handle) {
        hash ^= handle & 0x1ff;
        handle >>= 9;
    }
    return hash ^ chid << 5;
}

// ---------------------------------------------------------------------------------------------------------------
// EDID builder

struct Dtd {
    uint32_t clock, ha, hb, hso, hsw, va, vb, vso, vsw;
    bool ph, pv;
};
static void put_dtd(uint8_t* p, const Dtd& t) {
    const uint32_t c = t.clock / 10;
    p[0] = c & 0xff, p[1] = static_cast<uint8_t>(c >> 8);
    p[2] = t.ha & 0xff, p[3] = t.hb & 0xff, p[4] = static_cast<uint8_t>((t.ha >> 8) << 4 | t.hb >> 8);
    p[5] = t.va & 0xff, p[6] = t.vb & 0xff, p[7] = static_cast<uint8_t>((t.va >> 8) << 4 | t.vb >> 8);
    p[8] = t.hso & 0xff, p[9] = t.hsw & 0xff, p[10] = static_cast<uint8_t>((t.vso & 0xf) << 4 | (t.vsw & 0xf));
    p[11] = static_cast<uint8_t>((t.hso >> 8) << 6 | (t.hsw >> 8) << 4 | (t.vso >> 4) << 2 | t.vsw >> 4);
    p[17] = static_cast<uint8_t>(0x18 | (t.pv ? 4 : 0) | (t.ph ? 2 : 0));
}
static void checksum(uint8_t* p) {
    uint8_t s = 0;
    for (int i = 0; i < 127; ++i) s = static_cast<uint8_t>(s + p[i]);
    p[127] = static_cast<uint8_t>(0x100 - s);
}

// 1.4 digital panel: 1920x1080 preferred, range 56-76 Hz / 30-83 kHz / 170 MHz, HDMI CEA block with 1280x720.
static std::vector<uint8_t> make_edid() {
    std::vector<uint8_t> e(256, 0);
    const uint8_t hdr[8] = {0, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0};
    std::memcpy(e.data(), hdr, 8);
    e[8] = 0x10, e[9] = 0xac;
    e[18] = 1, e[19] = 4, e[20] = 0xa5, e[24] = 0x03;
    e[35] = 0x20; // 640x480@60
    e[36] = 0x08; // 1024x768@60
    for (int i = 0; i < 8; ++i) e[38 + i * 2] = e[39 + i * 2] = 0x01;
    e[38] = 0x81, e[39] = 0x80; // 1280x1024@60 (5:4)
    put_dtd(&e[54], {148500, 1920, 280, 88, 44, 1080, 45, 4, 5, true, true});
    uint8_t* r = &e[72];
    r[3] = 0xfd, r[5] = 56, r[6] = 76, r[7] = 30, r[8] = 83, r[9] = 17, r[10] = 0x01;
    uint8_t* n = &e[90];
    n[3] = 0xfc;
    std::memcpy(n + 5, "TEST\n       ", 13);
    e[108 + 3] = 0x10;
    e[126] = 1;
    checksum(e.data());
    uint8_t* c = &e[128];
    c[0] = 0x02, c[1] = 0x03, c[2] = 10, c[3] = 0x00;
    const uint8_t vsdb[6] = {0x65, 0x03, 0x0c, 0x00, 0x10, 0x00};
    std::memcpy(c + 4, vsdb, 6);
    put_dtd(c + 10, {74250, 1280, 370, 110, 40, 720, 30, 5, 5, true, true});
    checksum(c);
    return e;
}

static const ModeTiming* find_mode(const EdidInfo& e, uint32_t w, uint32_t h, uint32_t clock) {
    for (size_t i = 0; i < e.modes.size(); ++i)
        if (e.modes[i].hdisplay == w && e.modes[i].vdisplay == h && e.modes[i].clock == clock) return &e.modes[i];
    return nullptr;
}

static bool timing_eq(const ModeTiming& m, uint32_t clock, std::initializer_list<uint32_t> hv, uint16_t flags) {
    const uint32_t* v = hv.begin();
    return m.clock == clock && m.hdisplay == v[0] && m.hsync_start == v[1] && m.hsync_end == v[2] && m.htotal == v[3] &&
           m.vdisplay == v[4] && m.vsync_start == v[5] && m.vsync_end == v[6] && m.vtotal == v[7] && m.flags == flags;
}

static void dump(const char* what, const ModeTiming& m) {
    std::printf("  %s: %u  %u %u %u %u  %u %u %u %u  flags %x\n", what, m.clock, m.hdisplay, m.hsync_start, m.hsync_end,
                m.htotal, m.vdisplay, m.vsync_start, m.vsync_end, m.vtotal, m.flags);
}

static void test_modes() {
    const std::vector<uint8_t> raw = make_edid();
    EdidInfo e;
    CHECK(edid_parse(raw.data(), raw.size(), e), "parse");
    CHECK(e.valid && e.digital && e.hdmi && e.has_range && e.cvt_std && e.revision == 4, "flags");
    CHECK(e.max_clock == 170000 && e.min_vhz == 56 && e.max_vhz == 76 && e.min_hkhz == 30 && e.max_hkhz == 83, "range");
    CHECK(e.modes.size() >= 5 && e.modes[0].preferred, "preferred first, %zu modes", e.modes.size());
    if (!e.modes.empty())
        CHECK(timing_eq(e.modes[0], 148500, {1920, 2008, 2052, 2200, 1080, 1084, 1089, 1125}, kModePHSync | kModePVSync),
              "DTD 1080p");
    const ModeTiming* m720 = find_mode(e, 1280, 720, 74250);
    CHECK(m720 && timing_eq(*m720, 74250, {1280, 1390, 1430, 1650, 720, 725, 730, 750}, kModePHSync | kModePVSync),
          "CEA DTD 720p");
    CHECK(find_mode(e, 640, 480, 25175) != nullptr, "est 640x480");
    CHECK(find_mode(e, 1024, 768, 65000) != nullptr, "est 1024x768");
    CHECK(find_mode(e, 1280, 1024, 108000) != nullptr, "std 1280x1024");
    for (size_t i = 1; i < e.modes.size(); ++i) CHECK(!e.modes[i].preferred, "only one preferred");

    std::vector<uint8_t> bad = raw;
    bad[60] ^= 1;
    EdidInfo e2;
    CHECK(!edid_parse(bad.data(), bad.size(), e2) && !e2.valid, "checksum rejected");
    CHECK(!edid_parse(raw.data(), 100, e2), "short rejected");
    // Corrupt extension block is skipped, base block still parsed.
    bad = raw;
    bad[200] ^= 1;
    CHECK(edid_parse(bad.data(), bad.size(), e2) && !e2.hdmi && !find_mode(e2, 1280, 720, 74250), "bad ext skipped");

    // CVT against X.Org cvt(1) output (libxcvt).
    ModeTiming m;
    struct CvtVec {
        uint32_t w, h;
        bool rb;
        uint32_t clock, t[8];
        uint16_t flags;
    } cvt[] = {
        {1920, 1080, false, 173000, {1920, 2048, 2248, 2576, 1080, 1083, 1088, 1120}, kModeNHSync | kModePVSync},
        // drm_cvt_mode() rounds hsync_start up to the next cell (as xserver xf86CVTMode did); libxcvt gives 1360.
        {1280, 1024, false, 109000, {1280, 1368, 1496, 1712, 1024, 1027, 1034, 1063}, kModeNHSync | kModePVSync},
        {1000, 700, false, 56000, {1000, 1048, 1144, 1288, 700, 703, 713, 727}, kModeNHSync | kModePVSync},
        {1920, 1200, true, 154000, {1920, 1968, 2000, 2080, 1200, 1203, 1209, 1235}, kModePHSync | kModeNVSync},
        {2560, 1600, true, 268500, {2560, 2608, 2640, 2720, 1600, 1603, 1609, 1646}, kModePHSync | kModeNVSync},
        {1280, 800, true, 71000, {1280, 1328, 1360, 1440, 800, 803, 809, 823}, kModePHSync | kModeNVSync},
    };
    for (const CvtVec& v : cvt) {
        const bool ok = mode_cvt(v.w, v.h, 60, v.rb, m) &&
                        timing_eq(m, v.clock, {v.t[0], v.t[1], v.t[2], v.t[3], v.t[4], v.t[5], v.t[6], v.t[7]}, v.flags);
        CHECK(ok, "CVT %ux%u%s", v.w, v.h, v.rb ? "R" : "");
        if (!ok) dump("got", m);
    }

    // DMT rows as generated from drm_edid.c drm_dmt_modes[] (0x52 carries drm's -h -v polarity).
    CHECK(mode_dmt(1024, 768, 60, false, m) &&
              timing_eq(m, 65000, {1024, 1048, 1184, 1344, 768, 771, 777, 806}, kModeNHSync | kModeNVSync),
          "DMT 1024x768");
    CHECK(mode_dmt(1920, 1080, 60, false, m) &&
              timing_eq(m, 148500, {1920, 2008, 2052, 2200, 1080, 1084, 1089, 1125}, kModeNHSync | kModeNVSync),
          "DMT 1080p");
    CHECK(mode_dmt(1280, 800, 60, true, m) && m.clock == 71000, "DMT 1280x800 RB");
    CHECK(!mode_dmt(1000, 700, 60, false, m), "no DMT 1000x700");

    // Mode selection.
    CHECK(mode_pick(&e, 1920, 1080, 165000, m) && m.clock == 148500 && m.preferred, "pick preferred");
    CHECK(mode_pick(&e, 1280, 1024, 165000, m) && m.clock == 108000, "pick std");
    CHECK(mode_pick(&e, 1600, 1200, 165000, m) && m.clock == 162000, "pick DMT within range");
    CHECK(mode_pick(&e, 1920, 1200, 165000, m) && m.clock == 154000, "pick RB DMT for digital sink");
    CHECK(!mode_pick(&e, 2560, 1600, 330000, m), "range max clock rejects 2560x1600");
    CHECK(!mode_pick(&e, 1920, 1080, 100000, m), "output max clock rejects 1080p");
    CHECK(mode_pick(nullptr, 1280, 1024, 165000, m) && m.clock == 108000, "no EDID: DMT");
    CHECK(mode_pick(nullptr, 1000, 700, 165000, m) && m.clock == 56000, "no EDID: CVT");
    CHECK(!mode_pick(nullptr, 1920, 1200, 165000, m), "no EDID: no reduced blanking");
    CHECK(!mode_pick(nullptr, 320, 200, 165000, m), "below minimum pixel clock");

    // EVO raster fields vs nouveau formulas.
    const ModeTiming probes[] = {e.modes[0], *m720};
    for (const ModeTiming& p : probes) {
        EvoRaster r;
        const RefRaster x = ref_raster(p);
        CHECK(evo_raster(p, r) && r.clock == p.clock && r.h_active == x.h_active && r.h_synce == x.h_synce &&
                  r.h_blanke == x.h_blanke && r.h_blanks == x.h_blanks && r.v_active == x.v_active &&
                  r.v_synce == x.v_synce && r.v_blanke == x.v_blanke && r.v_blanks == x.v_blanks &&
                  r.blankus == x.blankus && r.v_blank2s == 1 && r.v_blank2e == 0,
              "raster %ux%u", p.hdisplay, p.vdisplay);
    }
    ModeTiming il = e.modes[0];
    il.flags |= kModeInterlace;
    EvoRaster r;
    CHECK(!evo_raster(il, r), "interlace rejected");
}

// ---------------------------------------------------------------------------------------------------------------
// Synthetic VBIOS

struct Blob {
    std::vector<uint8_t> d = std::vector<uint8_t>(0x8000, 0);
    void w8(uint32_t a, uint32_t v) { d[a] = static_cast<uint8_t>(v); }
    void w16(uint32_t a, uint32_t v) { w8(a, v), w8(a + 1, v >> 8); }
    void w32(uint32_t a, uint32_t v) { w16(a, v), w16(a + 2, v >> 16); }
    void zm_reg(uint32_t a, uint32_t reg, uint32_t val) { w8(a, 0x7a), w32(a + 1, reg), w32(a + 5, val), w8(a + 9, 0x71); }
};

constexpr uint32_t kVpllReg = 0x00612000; // synthetic VPLL0 register block

static Blob make_vbios() {
    Blob b;
    b.w16(0, 0xaa55), b.w8(2, 0x40), b.w16(0x18, 0x80);
    std::memcpy(&b.d[0x80], "PCIR", 4);
    b.w16(0x84, 0x10de), b.w16(0x86, 0x06c0), b.w16(0x8a, 0x18), b.w16(0x90, 0x40), b.w8(0x94, 0), b.w8(0x95, 0x80);
    b.w16(0x36, 0x200); // DCB pointer
    // BIT with 'i', 'C' (PLL), 'U' (display/IED)
    const uint8_t bit[6] = {0xff, 0xb8, 'B', 'I', 'T', 0};
    std::memcpy(&b.d[0x100], bit, 6);
    b.w16(0x106, 0x0100), b.w8(0x108, 12), b.w8(0x109, 6), b.w8(0x10a, 3);
    const uint32_t ents[3][4] = {{'i', 0, 4, 0x180}, {'C', 1, 10, 0x190}, {'U', 1, 2, 0x1a0}};
    for (int i = 0; i < 3; ++i) {
        const uint32_t a = 0x10c + i * 6;
        b.w8(a, ents[i][0]), b.w8(a + 1, ents[i][1]), b.w16(a + 2, ents[i][2]), b.w16(a + 4, ents[i][3]);
    }
    b.w8(0x182, 0xc0), b.w8(0x183, 0x70);
    b.w16(0x198, 0x400);
    b.w16(0x1a0, 0x500);
    // DCB 4.0: TMDS on SOR1 (link A, heads 0/1, CCB 0), CRT on DAC0 (CCB 1), EOL
    b.w8(0x200, 0x40), b.w8(0x201, 0x17), b.w8(0x202, 3), b.w8(0x203, 8), b.w16(0x204, 0x300);
    b.w32(0x206, 0x4edcbdcb), b.w16(0x214, 0x340);
    b.w32(0x217, 0x02000302), b.w32(0x21b, 0x00000010);
    b.w32(0x21f, 0x01001310), b.w32(0x223, 0x00000028);
    b.w32(0x227, 0x0000000e);
    // CCB 4.0 (NVIO bit-bang) and connector table
    b.w8(0x300, 0x40), b.w8(0x301, 5), b.w8(0x302, 2), b.w8(0x303, 4), b.w8(0x304, 0x10);
    b.w32(0x305, 0x05000000), b.w32(0x309, 0x05000001);
    b.w8(0x340, 0x40), b.w8(0x341, 5), b.w8(0x342, 2), b.w8(0x343, 4);
    b.w8(0x345, 0x30), b.w8(0x349, 0x00);
    // PLL limits table 0x40: VPLL0/VPLL1, 27 MHz reference (synthetic limits)
    b.w8(0x400, 0x40), b.w8(0x401, 4), b.w8(0x402, 11), b.w8(0x403, 2);
    for (uint32_t i = 0; i < 2; ++i) {
        const uint32_t a = 0x404 + i * 11;
        b.w8(a, kPllVpll0 + i), b.w16(a + 1, 0x440), b.w32(a + 3, kVpllReg + i * 0x800), b.w16(a + 9, 27);
    }
    b.w16(0x440, 1300), b.w16(0x442, 2600), b.w16(0x444, 13), b.w16(0x446, 54);
    b.w8(0x448, 1), b.w8(0x449, 4), b.w8(0x44a, 8), b.w8(0x44b, 255), b.w8(0x44c, 1), b.w8(0x44d, 32);
    // Display table 0x21 (sub 0x0c) with one IED entry per output
    b.w8(0x500, 0x21), b.w8(0x501, 5), b.w8(0x502, 2), b.w8(0x503, 2), b.w8(0x504, 0x0c);
    b.w16(0x505, 0x520), b.w16(0x507, 0x560);
    b.w16(0x520, 0x0002), b.w32(0x522, 0x01000343);    // TMDS: heads 0/1, link A, SOR0/1; cnt 1 at +5
    b.w16(0x526, 0x600), b.w16(0x528, 0x610), b.w16(0x52a, 0x620);
    b.w8(0x52c, 0x01), b.w8(0x52d, 0), b.w16(0x52e, 0x580), b.w16(0x530, 0x590);
    b.w16(0x580, 10000), b.w16(0x582, 0x630), b.w16(0x584, 0), b.w16(0x586, 0x640);
    b.w16(0x590, 10000), b.w16(0x592, 0x650), b.w16(0x594, 0), b.w16(0x596, 0x660);
    b.w16(0x560, 0x0000), b.w32(0x562, 0x01000301);
    b.w8(0x56c, 0x00);
    // IED scripts: each logs one write into the 0x99xxx scratch range
    b.zm_reg(0x600, 0x00099000, 0xdead);
    b.zm_reg(0x610, 0x40099100, 0x11); // OffInt1, OR-relative
    b.zm_reg(0x620, 0x00099200, 0x22); // OffInt2
    b.zm_reg(0x630, 0x80099300, 0x33); // OnInt2 >= 100 MHz, head-relative
    b.zm_reg(0x640, 0x00099304, 0x34); // OnInt2 < 100 MHz
    b.zm_reg(0x650, 0x00099400, 0x44); // OnInt3 >= 100 MHz
    b.zm_reg(0x660, 0x00099404, 0x45); // OnInt3 < 100 MHz
    return b;
}

static void test_vbios(const Blob& blob) {
    Bios b;
    CHECK(b.data.append(blob.d.data(), blob.d.size()) && bios_parse(b), "bios_parse");
    CHECK(b.major == 0x70 && b.chip == 0xc0 && b.image0_size == 0x8000, "BIT i");
    gpu::Vec<DcbOutput> outs;
    CHECK(dcb_parse(b, outs) && outs.size() == 2, "dcb %zu", outs.size());
    if (outs.size() == 2) {
        const DcbOutput& t = outs[0];
        CHECK(t.type == kDcbTmds && t.or_mask == 2 && t.heads == 3 && t.i2c_index == 0 && t.link == 1 &&
                  !t.duallink && t.location == 0 && t.hasht == 0x0002 && t.hashm == (3 << 8 | 1 << 6 | 2),
              "TMDS entry");
        const DcbOutput& c = outs[1];
        CHECK(c.type == kDcbAnalog && c.or_mask == 1 && c.i2c_index == 1 && c.connector == 1 &&
                  c.crt_maxfreq == 400000,
              "CRT entry");
    }
    CcbEntry e;
    CHECK(ccb_entry(b, 0, e) && e.type == kCcbNvioBit && e.drive == 0 && e.share == kCcbUnused, "ccb 0");
    CHECK(ccb_entry(b, 1, e) && e.drive == 1, "ccb 1");
    CHECK(!ccb_entry(b, 2, e), "ccb out of range");
    CHECK(ccb_default(b, false) == 0 && ccb_default(b, true) == 1, "ccb defaults");
    CHECK(conn_type(b, 0) == 0x30 && conn_type(b, 5) == 0xff, "connector");

    OutpEntry o;
    CHECK(ied_outp_match(b, 0x0002, 0x0142, o) && o.script[0] == 0x600 && o.script[1] == 0x610 &&
              o.script[2] == 0x620 && o.cnt == 1,
          "IED TMDS");
    CHECK(!ied_outp_match(b, 0x0002, 0x0144, o), "IED mask miss (SOR2)");
    OcfgEntry c;
    CHECK(ied_outp_match(b, 0x0002, 0x0142, o) && ied_ocfg_match(b, o, 1, 0, c) && c.clkcmp[0] == 0x580, "ocfg");
    CHECK(!ied_ocfg_match(b, o, 2, 0, c), "ocfg proto miss");
    CHECK(ied_oclk_match(b, 0x580, 148500) == 0x630 && ied_oclk_match(b, 0x580, 65000) == 0x640, "oclk");

    PllLimits l;
    CHECK(pll_limits(b, PllMap::kNone, kPllVpll0, 27000, l) && l.reg == kVpllReg && l.refclk == 27000 && l.vco1.max == 2600000 &&
              l.vco1.in_min == 13000 && l.max_p == 32,
          "pll limits");
    CHECK(pll_limits(b, PllMap::kNone, kVpllReg + 0x800, 27000, l) && l.type == kPllVpll1, "pll by register");
    CHECK(!pll_limits(b, PllMap::kNone, 0x82, 27000, l), "no VPLL2");
}

static void test_pll(const Blob& blob) {
    Bios b;
    (void)b.data.append(blob.d.data(), blob.d.size());
    (void)bios_parse(b);
    PllLimits l;
    (void)pll_limits(b, PllMap::kNone, kPllVpll0, 27000, l);
    const uint32_t clocks[] = {25175, 65000, 74250, 108000, 148500, 162000, 165000, 268500, 330000};
    for (uint32_t khz : clocks) {
        PllCoef c;
        int N = 0, fN = 0, M = 0, P = 0;
        const bool rok = ref_pll(l, khz, N, fN, M, P);
        const bool ok = pll_calc_gt215(l, khz, c);
        CHECK(ok == rok && c.n == N && c.fn == fN && c.m == M && c.p == P, "pll %u: N %d/%d fN %d/%d M %d/%d P %d/%d", khz,
              c.n, N, c.fn, fN, c.m, M, c.p, P);
        // Output frequency with the fractional feedback: refclk * (N + (fN + 4096) / 8192) / (M * P).
        const double f = 27000.0 * (c.n + (static_cast<int16_t>(c.fn) + 4096) / 8192.0) / (c.m * c.p);
        CHECK(f > khz - 2.0 && f < khz + 2.0, "pll %u gives %.1f kHz", khz, f);
    }
}

// ---------------------------------------------------------------------------------------------------------------
// Register / EVO / I2C simulator

constexpr uint64_t kVramSize = 64ull << 20;

struct Sim {
    std::vector<uint32_t> regs = std::vector<uint32_t>(0x1000000 / 4, 0);
    std::vector<uint8_t> vram = std::vector<uint8_t>(kVramSize, 0);
    uint64_t t = 1000;
    std::map<uint32_t, uint32_t> asy;               // last value per core method
    std::vector<std::pair<uint32_t, uint32_t>> log; // core methods since the last UPDATE
    std::vector<std::pair<uint32_t, uint32_t>> scratch; // writes into 0x99000..0x99fff (IED scripts)
    uint32_t notify_ctl = 0, notify_handle = 0, super = 0, stage = 0, jumps = 0, updates = 0, supers = 0;
    bool notify_pending = false;
    // I2C slave on bus 0xe138: EDID at 0x50, segment pointer at 0x30.
    std::vector<uint8_t> edid;
    uint32_t i2c_master = 0x7;
    bool s_sda = true, reading = false, active = false, ack_ok = false;
    uint32_t nbit = 0, byte = 0, addr = 0, seg = 0, off = 0, phase = 0; // phase 0 addr, 1 data

    uint32_t sor = 0x610794; // SOR state mirrors: 0x610794 (G94+), 0x610b70 (G80/G84/GT200)
    uint32_t& r(uint32_t reg) { return regs[reg >> 2]; }
    uint32_t v32(uint64_t a) { uint32_t v; std::memcpy(&v, &vram[a], 4); return v; }
    void w32v(uint64_t a, uint32_t v) { std::memcpy(&vram[a], &v, 4); }

    uint64_t lookup(uint32_t handle, uint64_t& limit) {
        const uint64_t inst = static_cast<uint64_t>(r(0x610010) & ~0xffu) << 8;
        for (uint32_t i = 0, co = ref_ramht_hash(0, handle); i < 512; ++i, co = (co + 1) % 512) {
            if (v32(inst + co * 8) != handle) continue;
            const uint32_t ctx = v32(inst + co * 8 + 4);
            const uint64_t obj = inst + ((ctx & 0x0ffffc00u) >> 10);
            limit = v32(obj + 4) | static_cast<uint64_t>(v32(obj + 12) >> 24) << 32;
            return v32(obj + 8) | static_cast<uint64_t>(v32(obj + 12) & 0xff) << 32;
        }
        limit = 0;
        return ~0ull;
    }
    void notify(uint32_t word) {
        uint64_t limit;
        const uint64_t at = lookup(notify_handle, limit);
        if (at != ~0ull && at + word * 4 + 4 <= limit + 1) w32v(at + word * 4, v32(at + word * 4) | 1);
    }

    void mirrors() {
        for (uint32_t h = 0; h < 2; ++h) {
            const uint32_t m = h * 0x400, o = h * 0x540;
            if (!asy.count(0x804 + m)) continue;
            r(0x610a84 + o) = asy[0x860 + m];
            r(0x610ad0 + o) = asy[0x804 + m] & 0x3fffff;
            r(0x610ae8 + o) = asy[0x81c + m];
            r(0x610af0 + o) = asy[0x820 + m];
            r(0x610af8 + o) = asy[0x814 + m];
            r(0x610b00 + o) = asy[0x818 + m];
        }
        for (uint32_t i = 0; i < 4; ++i)
            if (asy.count(0x600 + i * 0x40)) r(sor + i * 8) = asy[0x600 + i * 0x40];
        for (uint32_t i = 0; i < 3; ++i)
            if (asy.count(0x400 + i * 0x80)) r(0x610b58 + i * 8) = asy[0x400 + i * 0x80];
    }
    void complete() {
        for (uint32_t h = 0; h < 2; ++h) {
            const uint32_t o = h * 0x540;
            for (uint32_t reg : {0x610a84u, 0x610ad0u, 0x610ae8u, 0x610af0u, 0x610af8u, 0x610b00u}) r(reg + o + 4) = r(reg + o);
        }
        for (uint32_t i = 0; i < 4; ++i) r(sor + i * 8 + 4) = r(sor + i * 8);
        for (uint32_t i = 0; i < 3; ++i) r(0x610b58 + i * 8 + 4) = r(0x610b58 + i * 8);
        if (notify_pending) notify(0);
        notify_pending = false;
        stage = 0;
    }
    void update() {
        ++updates;
        uint32_t heads = 0;
        for (auto& [m, v] : log) {
            if (m >= 0x400 && m < 0x800) heads |= 1; // OR routing change: head taken from the methods below
            if (m >= 0x804 && m <= 0x82c) heads |= 1;
            if (m >= 0xc04 && m <= 0xc2c) heads |= 2;
        }
        log.clear();
        notify_pending = (notify_ctl & 0x80000000u) != 0;
        mirrors();
        if (!heads) return complete();
        super = 0;
        for (uint32_t h = 0; h < 2; ++h)
            if (heads & (1u << h)) super |= (0x20u | 0x80u | 0x200u) << h;
        ++supers;
        stage = 1;
        r(0x610030) = super;
        r(0x610024) |= 0x10;
    }
    void method(uint32_t m, uint32_t v) {
        log.emplace_back(m, v);
        asy[m] = v;
        if (m == 0x84) notify_ctl = v;
        if (m == 0x88) notify_handle = v;
        if (m == 0x8c && (notify_ctl & 0x80000000u)) notify(1);
        if (m == 0x80) update();
    }
    void process() {
        const uint64_t base = static_cast<uint64_t>(r(0x610204) & ~1u) << 8;
        uint32_t get = r(0x640004) >> 2;
        const uint32_t put = r(0x640000) >> 2;
        for (uint32_t guard = 0; get != put && guard < 4096; ++guard) {
            const uint32_t w = v32(base + get * 4);
            if ((w & 0xe0000003u) == 0x20000000u) {
                get = (w & 0xffcu) >> 2;
                ++jumps;
                continue;
            }
            const uint32_t n = (w >> 18) & 0x7ff, m = w & 0xffcu;
            for (uint32_t i = 0; i < n; ++i) method(m + i * 4, v32(base + (get + 1 + i) * 4));
            get += 1 + n;
        }
        r(0x640004) = get << 2;
    }

    void i2c(uint32_t v) {
        const bool scl0 = i2c_master & 1, sda0 = (i2c_master & 2) && s_sda;
        i2c_master = v;
        const bool scl = v & 1, sda = (v & 2) && s_sda;
        if (scl0 && scl && sda0 && !sda) { // START / repeated START
            active = true, phase = 0, nbit = 0, byte = 0, reading = false, s_sda = true;
            return;
        }
        if (scl0 && scl && !sda0 && sda) { // STOP; E-DDC resets the segment pointer
            active = false, s_sda = true, seg = 0;
            return;
        }
        if (!active) return;
        if (!scl0 && scl) { // rising: sample
            if (nbit < 8 && !reading) byte = byte << 1 | ((v & 2) ? 1 : 0);
            if (nbit == 8 && reading) ack_ok = !(v & 2);
            ++nbit;
        } else if (scl0 && !scl) { // falling: drive
            if (nbit == 8) {
                if (!reading) {
                    bool ack = true;
                    if (phase == 0) {
                        addr = byte >> 1;
                        ack = addr == 0x50 || addr == 0x30;
                    } else if (addr == 0x30) {
                        seg = byte & 0xff;
                    } else {
                        off = byte & 0xff;
                    }
                    s_sda = !ack;
                    if (!ack) active = false;
                } else {
                    s_sda = true; // master ACK slot
                }
            } else if (nbit == 9) {
                s_sda = true;
                nbit = 0;
                if (phase == 0) {
                    phase = 1;
                    reading = byte & 1;
                } else if (reading && !ack_ok) {
                    active = false;
                    return;
                }
                byte = 0;
                if (reading) {
                    const uint32_t at = seg * 256 + off;
                    byte = at < edid.size() ? edid[at] : 0xff;
                    off = (off + 1) & 0xff;
                    s_sda = byte & 0x80;
                }
            } else if (reading && nbit < 8) {
                s_sda = (byte >> (7 - nbit)) & 1;
            }
        }
    }

    uint32_t rd(uint32_t reg) {
        if (reg == 0x9400) {
            t += 250;
            return static_cast<uint32_t>(t);
        }
        if (reg == 0x9410) return static_cast<uint32_t>(t >> 32);
        if (reg == 0xe138) return (i2c_master & ~2u) | ((i2c_master & 2) && s_sda ? 2u : 0u);
        if (reg >= 0x300000 && reg < 0x400000) return r(reg);
        return r(reg);
    }
    void wr(uint32_t reg, uint32_t v) {
        switch (reg) {
        case 0x610020:
        case 0x610024: r(reg) &= ~v; return;
        case 0x610030:
            if ((v & 0x80000000u) && stage) {
                r(reg) = super;
                if (stage == 1) stage = 2, r(0x610024) |= 0x20;
                else if (stage == 2) stage = 3, r(0x610024) |= 0x40;
                else complete();
            }
            return;
        case 0x610270:
        case 0x610280: r(reg) = v == 1 ? 0x00010001u : v; return;
        case 0x640000: r(reg) = v; process(); return;
        case 0xe138: i2c(v); return;
        default: break;
        }
        if (reg >= 0x99000 && reg < 0x9a000) scratch.emplace_back(reg, v);
        r(reg) = v;
    }
};

static Sim* g_sim = nullptr;
namespace fb::nv {
uint32_t mock_rd(uint32_t reg) { return g_sim->rd(reg); }
void mock_wr(uint32_t reg, uint32_t v) { g_sim->wr(reg, v); }
volatile uint32_t* mock_base() { return g_sim->regs.data(); }
} // namespace fb::nv

constexpr uint64_t kScanout = 0x100000;

// VBIOS boot state: SOR1 drives head 0 with DMT 1024x768 (-h -v), ROM visible through PROM.
static void boot_state(Sim& s, const Blob& rom) {
    for (size_t i = 0; i < rom.d.size(); i += 4) {
        uint32_t w;
        std::memcpy(&w, &rom.d[i], 4);
        s.r(0x300000 + static_cast<uint32_t>(i)) = w;
    }
    s.r(0x101000) = 0x00400000; // 27 MHz crystal strap
    s.r(0x614004) = 0x0f700000;
    s.r(0x610024) = 0x00000100; // VBIOS owns the display
    s.r(0x6194e8) = 0x00000001;
    s.r(0x614200) = 0x3, s.r(0x614b00) = 0x707;
    s.r(0x647008) = 0x3f, s.r(0x648008) = 0x3f;
    ModeTiming boot;
    (void)mode_dmt(1024, 768, 60, false, boot);
    const RefRaster x = ref_raster(boot);
    s.r(0x610ad4) = boot.clock;
    s.r(0x610aec) = x.h_blanke | x.v_blanke << 16;
    s.r(0x610af4) = x.h_blanks | x.v_blanks << 16;
    s.r(0x610afc) = x.h_active | x.v_active << 16;
    s.r(0x610b04) = x.h_synce | x.v_synce << 16;
    s.r(s.sor + 8 + 4) = 0x1 | 1u << 8 | 1u << 12 | 1u << 13;
}

static void make_device(Device& d, Sim& s, uint32_t w, uint32_t h, const ChipOps& ops = kOpsGf100) {
    d.mmio = Mmio(nullptr);
    d.pramin = Pramin(d.mmio);
    d.bar1 = s.vram.data();
    d.bar1_size = d.vram_size = kVramSize;
    d.chipset = &ops == &kOpsGf100 ? 0xc0 : &ops == &kOpsNv50 ? 0x50 : 0x94;
    d.ops = &ops;
    d.crystal = crystal_khz(d.mmio);
    d.cpu_heap.init(d.bar1_size - kCpuPoolSize, kCpuPoolSize);
    d.gpu_heap.init(40ull << 20, 16ull << 20);
    d.scanout_vram = kScanout;
    fb::FbDev& b = d.base;
    b.width = w, b.height = h, b.pitch = w * 4, b.bpp = 32; // w == 0: no boot framebuffer
    b.pixels = reinterpret_cast<volatile uint32_t*>(s.vram.data() + kScanout);
    b.fb_bytes = static_cast<size_t>(b.pitch) * h;
    b.vram_bytes = d.bar1_size - kCpuPoolSize - kScanout;
    for (size_t i = 0; i < b.fb_bytes / 4; ++i) b.pixels[i] = 0xffffffffu;
}

static void test_evo(const Blob& rom) {
    // VBIOS scaling a smaller VESA framebuffer to the armed raster (seen on a G86: 1024x768 on 1920x1200):
    // without EDID the takeover programs the DMT timing for the framebuffer size.
    {
        Sim s;
        g_sim = &s;
        boot_state(s, rom);
        Device d;
        make_device(d, s, 800, 600);
        CHECK(disp_init(d, kDispGf100), "scaled boot mode taken over: %s", d.disp ? d.disp->status : "-");
        disp_hook(d);
        CHECK(d.base.hw_set_mode && d.base.width == 800 && d.base.height == 600 && d.disp->mode.hdisplay == 800 &&
                  d.disp->mode.vdisplay == 600 && d.disp->mode.clock == 40000,
              "800x600 DMT timing: %ux%u %u kHz", d.disp->mode.hdisplay, d.disp->mode.vdisplay, d.disp->mode.clock);
    }

    Sim s;
    g_sim = &s;
    boot_state(s, rom);
    s.edid = make_edid();
    Device d;
    make_device(d, s, 1024, 768);
    const bool ok = disp_init(d, kDispGf100);
    CHECK(ok, "disp_init: %s", d.disp ? d.disp->status : "-");
    if (!ok) return;
    Disp& D = *d.disp;
    fb::FbDev& b = d.base;
    disp_hook(d);
    CHECK(b.hw_set_mode && b.hw_set_scanout && b.hw_cursor && b.hw_cursor_set && b.hw_cursor_move, "hooks");
    CHECK(D.edid.valid && D.edid.hdmi && D.outp == 0 && D.head == 0, "EDID over simulated DDC, output/head");

    // Hand-over, instance memory, channel registers.
    CHECK(s.r(0x610024) == 0 && !(s.r(0x6194e8) & 1), "VBIOS hand-over");
    CHECK(s.r(0x610010) == ((D.inst.vram >> 8) | 9) && !(D.inst.vram & 0xffff), "instance pointer");
    CHECK(s.r(0x61002c) == 0x370 && s.r(0x610028) == 0, "interrupt enables");
    CHECK(s.r(0x610204) == ((D.push.vram >> 8) | 1) && s.r(0x610208) == 0x10000, "push buffer");
    CHECK(s.r(0x610200) == 0x01000013, "core channel control");
    CHECK(s.r(0x610270) == 0x00010001, "cursor channel");
    CHECK(s.r(0x610184) == 0x0f700000, "capability mirror");
    uint64_t lim = 0;
    CHECK(s.lookup(0xf0000000, lim) == D.sync.vram && lim == D.sync.vram + 0xfff, "sync ctxdma via RAMHT");
    CHECK(s.lookup(0xf0000001, lim) == 0 && lim == kVramSize - 1, "vram ctxdma via RAMHT");
    const uint64_t obj = D.inst.vram + 0x1000;
    CHECK(s.v32(obj) == 0x0019003d && s.v32(obj + 0x14) == 0x00020000, "gf100 ctxdma flags");
    CHECK(s.v32(D.sync.vram + 4) & 1, "capabilities notifier");

    // Takeover to the EDID preferred 1920x1080.
    auto& a = s.asy;
    ModeTiming p;
    (void)mode_dmt(1920, 1080, 60, false, p);
    RefRaster x = ref_raster(p);
    CHECK(a[0x804] == (148500u | 2u << 22) && a[0x814] == (x.h_active | x.v_active << 16) &&
              a[0x818] == (x.h_synce | x.v_synce << 16) && a[0x81c] == (x.h_blanke | x.v_blanke << 16) &&
              a[0x820] == (x.h_blanks | x.v_blanks << 16) && a[0x824] == 1 && a[0x828] == x.blankus,
          "head 0 raster");
    CHECK(a[0x860] == kScanout >> 8 && a[0x868] == (1920u | 1080u << 16) && a[0x86c] == (0x1e00u | 1u << 20) &&
              a[0x870] == 0xcf00 && a[0x874] == 0xf0000001,
          "core surface");
    CHECK(a[0x8c8] == (1920u | 1080u << 16) && a[0x8d8] == a[0x8c8] && a[0x8dc] == a[0x8c8] && a[0x900] == 0 &&
              a[0x904] == 0x100 && a[0x8a8] == 1024u << 8,
          "viewport/usage/procamp");
    CHECK(a[0x640] == 0x101, "SOR1 TMDS-A head 0 positive sync: %08x", a[0x640]);
    CHECK(a[0x880] == 0x05000000 && a[0x89c] == 0, "cursor off");
    CHECK(s.r(0x6107a0) == 0x101 && s.r(0x610ad4) == 148500, "armed state");
    CHECK(b.width == 1920 && b.height == 1080 && b.pitch == 7680 && b.fb_bytes == 7680u * 1080u, "fb geometry");
    CHECK(b.pixels[0] == 0 && b.pixels[1920 * 1080 - 1] == 0, "fb cleared");
    const std::vector<std::pair<uint32_t, uint32_t>> take = {{0x99900, 0x11}, {0x99200, 0x22}, {0x99300, 0x33},
                                                              {0x99400, 0x44}};
    CHECK(s.scratch == take, "IED script order (takeover), %zu writes", s.scratch.size());
    for (auto& [reg, v] : s.scratch) std::printf("    script write %05x = %x\n", reg, v);
    auto pll_ok = [&](uint32_t khz) {
        PllLimits l;
        int N, fN, M, P;
        (void)pll_limits(D.bios, PllMap::kNone, kPllVpll0, 27000, l);
        return ref_pll(l, khz, N, fN, M, P) && s.r(kVpllReg + 4) == (uint32_t(P) << 16 | uint32_t(N) << 8 | uint32_t(M)) &&
               s.r(kVpllReg + 0x10) == uint32_t(fN) << 16 && (s.r(kVpllReg + 0xc) & 0x100);
    };
    CHECK(pll_ok(148500), "VPLL0 148.5 MHz");
    CHECK((s.r(0x614200) & 0xf) == 0 && (s.r(0x614b00) & 0x707) == 0, "RG and SOR clock dividers");
    CHECK(D.errors == 0, "no EVO errors");

    // Mode change to 1024x768 (EDID established timing, < 100 MHz scripts).
    s.scratch.clear();
    CHECK(b.hw_set_mode(&b, 1024, 768, 32), "set 1024x768");
    CHECK(a[0x804] == (65000u | 2u << 22) && a[0x86c] == (0x1000u | 1u << 20) && a[0x640] == (0x101u | 3u << 12),
          "1024x768 methods");
    CHECK(pll_ok(65000), "VPLL0 65 MHz");
    const std::vector<std::pair<uint32_t, uint32_t>> lo = {{0x99900, 0x11}, {0x99200, 0x22}, {0x99304, 0x34},
                                                            {0x99404, 0x45}};
    CHECK(s.scratch == lo, "IED script order (65 MHz)");
    CHECK(b.width == 1024 && b.pitch == 4096, "fb geometry 1024x768");

    // Refused modes leave everything unchanged.
    const uint32_t ups = s.updates;
    CHECK(!b.hw_set_mode(&b, 4096, 2160, 32) && !b.hw_set_mode(&b, 1024, 768, 16), "unsupported modes refused");
    CHECK(s.updates == ups && b.width == 1024 && a[0x804] == (65000u | 2u << 22), "state kept after refusal");

    // Page flips: immediate and vsync'ed, alignment/bounds, push buffer wrap.
    const uint32_t sup = s.supers;
    CHECK(b.hw_set_scanout(&b, 0x300000, false) && a[0x860] == (kScanout + 0x300000) >> 8, "flip");
    CHECK(b.hw_set_scanout(&b, 0, true) && a[0x860] == kScanout >> 8, "vsync flip");
    CHECK(!b.hw_set_scanout(&b, 0x10, false) && !b.hw_set_scanout(&b, static_cast<uint32_t>(b.vram_bytes), false),
          "bad flips refused");
    bool flips = true;
    for (uint32_t i = 0; i < 700; ++i) flips &= b.hw_set_scanout(&b, (i & 1) ? 0x400000 : 0, (i % 97) == 0);
    CHECK(flips && s.jumps >= 2 && a[0x860] == (kScanout + 0x400000) >> 8, "flips across wrap, %u jumps", s.jumps);
    CHECK(s.supers == sup, "flips need no supervisor");

    // Block-linear flips (G84+): GOB pitch, kind 0x70 in HEAD_SET_PARAMS and in the ISO context DMA, back to pitch.
    CHECK(s.lookup(0xf0000002, lim) == 0 && lim == kVramSize - 1 && (s.v32(D.inst.vram + 0x1040) >> 22 & 0x7f) == 0x70,
          "block-linear ctxdma via RAMHT, kind %02x", s.v32(D.inst.vram + 0x1040) >> 22 & 0x7f);
    CHECK(disp_flip(d, kScanout + 0x800000, 120, false) && a[0x860] == (kScanout + 0x800000) >> 8 &&
              a[0x86c] == 120u << 8 && a[0x870] == (0xcf00u | 0x70u << 16) && a[0x874] == 0xf0000002 && D.blocks == 120,
          "block-linear flip: %08x %08x %08x", a[0x86c], a[0x870], a[0x874]);
    CHECK(b.hw_set_scanout(&b, 0, false) && a[0x860] == kScanout >> 8 && a[0x86c] == (0x1000u | 1u << 20) &&
              a[0x870] == 0xcf00 && a[0x874] == 0xf0000001 && D.blocks == 0,
          "pitch flip restores the pitch storage");
    CHECK(!disp_flip(d, kScanout + 0x10, 120, false) && !disp_flip(d, kScanout, 0x400, false) && D.blocks == 0,
          "bad block-linear flips refused");

    // Cursor: image upload, hotspot, PIO position, core enable/disable.
    std::vector<uint32_t> img(64 * 64);
    for (uint32_t i = 0; i < img.size(); ++i) img[i] = 0x80000000u | i;
    CHECK(b.hw_cursor_set(&b, img.data(), 5, 7), "cursor set");
    const uint64_t c0 = D.curs.vram + D.curs_idx * kCursorSize;
    CHECK(s.v32(c0) == img[0] && s.v32(c0 + 4095 * 4) == img[4095], "cursor image");
    CHECK(b.hw_cursor_move(&b, 100, 50, true), "cursor move");
    CHECK(s.r(0x647084) == (95u | 43u << 16) && a[0x880] == 0x85000000 && a[0x884] == c0 >> 8 && a[0x89c] == 0xf0000001,
          "cursor on at hotspot-adjusted position");
    CHECK(b.hw_cursor_move(&b, 2, 3, true) && s.r(0x647084) == (0xfffdu | 0xfffcu << 16), "negative position");
    CHECK(b.hw_cursor_set(&b, img.data(), 0, 0), "cursor reupload");
    const uint64_t c1 = D.curs.vram + D.curs_idx * kCursorSize;
    CHECK(c1 != c0 && a[0x884] == c1 >> 8 && s.r(0x647084) == (2u | 3u << 16), "double-buffered cursor image");
    CHECK(b.hw_cursor_move(&b, 10, 10, false) && a[0x880] == 0x05000000 && a[0x89c] == 0, "cursor off");
    CHECK(D.errors == 0 && s.supers == sup, "no errors, no supervisor for cursor");
}

// ---------------------------------------------------------------------------------------------------------------
// Tesla: two-stage PLL tables 0x21/0x30, init opcodes, 507d takeover and a cold start on the 887d class

// G80/G94 image: BIT 'i' chip/major, PLL limits 0x21 (nv50/g84 register map), BIT 'M' RAM config, GPIO table.
static Blob make_vbios_tesla(uint8_t chip) {
    Blob b = make_vbios();
    b.w16(0x86, chip == 0x50 ? 0x0191 : 0x0622);
    b.w8(0x182, chip), b.w8(0x183, 0x60);
    std::fill(b.d.begin() + 0x400, b.d.begin() + 0x480, 0);
    b.w8(0x400, 0x21), b.w8(0x401, 4), b.w8(0x402, 0x23), b.w8(0x403, 2);
    for (uint32_t i = 0; i < 2; ++i) {
        const uint32_t e = 0x404 + i * 0x23;
        b.w32(e, 0x614100 + i * 0x800);
        b.w16(e + 4, 100), b.w16(e + 6, 400), b.w16(e + 8, 400), b.w16(e + 10, 1000); // VCO MHz
        b.w16(e + 12, 2), b.w16(e + 14, 50), b.w16(e + 16, 40), b.w16(e + 18, 400);    // input MHz
        b.w8(e + 20, 1), b.w8(e + 21, 255), b.w8(e + 22, 1), b.w8(e + 23, 255);      // N1, M1
        b.w8(e + 24, 1), b.w8(e + 25, 31), b.w8(e + 26, 1), b.w8(e + 27, 31);        // N2, M2
        b.w8(e + 29, 6), b.w8(e + 30, 0), b.w32(e + 31, 27000);
    }
    // BIT 'M' v1: 3 RAM configurations, strap translation table at 0x1c0 (strap 0 -> group 2).
    b.w8(0x10a, 4);
    b.w8(0x11e, 'M'), b.w8(0x11f, 1), b.w16(0x120, 5), b.w16(0x122, 0x1b0);
    b.w8(0x1b2, 3), b.w16(0x1b3, 0x1c0), b.w8(0x1c0, 2);
    // GPIO table 4.0 behind DCB header +0x0a: line 9 func 0x10 (defs 1, unk0), line 18 func 0x22 (unk1), unused.
    b.w16(0x20a, 0x700);
    b.w8(0x700, 0x40), b.w8(0x701, 4), b.w8(0x702, 3), b.w8(0x703, 4);
    b.w32(0x704, 9u | 0x10u << 8 | 1u << 24 | 1u << 25 | 2u << 27 | 3u << 29);
    b.w32(0x708, 18u | 0x22u << 8 | 1u << 26 | 1u << 27);
    b.w32(0x70c, 0x00u | 0xffu << 8);
    return b;
}

static void test_pll_tesla(const Blob& rom) {
    Bios b;
    CHECK(b.data.append(rom.d.data(), rom.d.size()) && bios_parse(b) && b.chip == 0x50 && b.major == 0x60, "bios");
    PllLimits l;
    CHECK(pll_limits(b, PllMap::kNv50, kPllVpll1, 27000, l) && l.reg == 0x614900 && l.vco1.min == 100000 &&
              l.vco1.max == 400000 && l.vco2.min == 400000 && l.vco2.max == 1000000 && l.vco1.in_min == 2000 &&
              l.vco2.in_min == 50000 && l.vco1.in_max == 40000 && l.vco2.in_max == 400000 && l.vco1.max_n == 255 &&
              l.vco2.max_m == 31 && l.max_p == 6 && l.max_p_usable == 6 && l.refclk == 27000,
          "0x21 table by type through the nv50 map");
    CHECK(pll_limits(b, PllMap::kG84, 0x614100, 27000, l) && l.type == kPllVpll0, "0x21 table by register (g84 map)");
    CHECK(pll_limits(b, PllMap::kNv50, 0x004028, 27000, l) && l.reg == 0x004028 && l.vco1.max == 400000,
          "unlisted register falls back to the first entry as nouveau does");
    CHECK(!pll_limits(b, PllMap::kNone, kPllVpll0, 27000, l), "no map, no entry");

    // Table 0x30: entries carry a pointer to the limits record (nouveau nvbios_pll_parse).
    Blob t = rom;
    t.w8(0x400, 0x30), t.w8(0x401, 4), t.w8(0x402, 7), t.w8(0x403, 1);
    t.w8(0x404, kPllVpll0), t.w16(0x405, 0x460), t.w32(0x407, 0x614100);
    t.w16(0x460, 150), t.w16(0x462, 450), t.w16(0x464, 500), t.w16(0x466, 900), t.w16(0x468, 3), t.w16(0x46a, 60);
    t.w16(0x46c, 30), t.w16(0x46e, 300), t.w8(0x470, 2), t.w8(0x471, 200), t.w8(0x472, 1), t.w8(0x473, 14);
    t.w8(0x474, 4), t.w8(0x475, 40), t.w8(0x476, 1), t.w8(0x477, 6), t.w8(0x479, 5), t.w8(0x47b, 1);
    t.w32(0x47c, 0);
    Bios b3;
    (void)b3.data.append(t.d.data(), t.d.size());
    (void)bios_parse(b3);
    CHECK(pll_limits(b3, PllMap::kNv50, kPllVpll0, 27000, l) && l.reg == 0x614100 && l.vco1.min == 150000 &&
              l.vco2.max == 900000 && l.vco1.min_n == 2 && l.vco1.max_m == 14 && l.vco2.max_n == 40 &&
              l.max_p == 5 && l.bias_p == 1 && l.refclk == 27000,
          "0x30 table, crystal when refclk is 0");

    // nv04_pll_calc against the nouveau transliteration, single and two stage.
    int bad = 0, n = 0;
    for (int pass = 0; pass < 3; ++pass) {
        PllLimits x;
        if (pass == 0) (void)pll_limits(b, PllMap::kNv50, kPllVpll0, 27000, x);
        if (pass == 1) (void)pll_limits(b3, PllMap::kNv50, kPllVpll0, 27000, x);
        if (pass == 2) {
            x = l, x.vco2 = PllVco{}, x.min_p = 0, x.max_p_usable = 6;
            x.vco1 = {200000, 700000, 5000, 30000, 1, 13, 1, 255};
        }
        for (int khz = 20000; khz <= 400000; khz += 997, ++n) {
            PllCoef c;
            const uint32_t got = pll_calc_nv04(x, 0x50, 0x60, static_cast<uint32_t>(khz), c);
            const RefMnp r = x.vco2.max ? ref_mnp_double(x, khz, 0x50) : ref_mnp_single(x, khz);
            if (static_cast<int>(got) != r.clk || (r.clk && (c.n != r.N1 || c.m != r.M1 || c.n2 != r.N2 ||
                                                              c.m2 != r.M2 || c.p != r.P))) {
                if (++bad < 4) std::printf("    pll %d kHz: %u/%d N %d/%d M %d/%d\n", khz, got, r.clk, c.n, r.N1, c.m, r.M1);
            }
        }
    }
    CHECK(bad == 0, "nv04 pll: %d of %d clocks differ from nouveau", bad, n);
}

static void test_init_tesla(const Blob& rom) {
    Sim s;
    g_sim = &s;
    s.r(0x101000) = 0x00400000; // strap 0
    Device d;
    d.mmio = Mmio(nullptr);
    d.pramin = Pramin(d.mmio);
    d.ops = &kOpsNv50;
    d.chipset = 0x50;
    Bios b;
    (void)b.data.append(rom.d.data(), rom.d.size());
    (void)bios_parse(b);
    CHECK(ramcfg_count(b) == 3 && ramcfg_index(b, d.mmio) == 2, "BIT M count / strap translation");
    GpioFunc f;
    CHECK(gpio_parse(b, 0, f) && f.line == 9 && f.func == 0x10 && f.log[0] == 2 && f.log[1] == 3, "gpio 0");
    CHECK(gpio_parse(b, 2, f) && f.func == 0xff && !gpio_parse(b, 3, f), "gpio end");

    // RAM_RESTRICT_ZM_REG_GROUP, RAM_RESTRICT_PLL, GPIO_NE (func 0x10 listed), DONE.
    Blob t = rom;
    uint32_t a = 0x780;
    t.w8(a, 0x8f), t.w32(a + 1, 0x99a00), t.w8(a + 5, 4), t.w8(a + 6, 2), a += 7;
    for (uint32_t i = 0; i < 6; ++i, a += 4) t.w32(a, 0x1000 + i);
    t.w8(a, 0x87), t.w8(a + 1, kPllVpll0), a += 2;
    for (uint32_t khz : {100000u, 120000u, 135000u}) t.w32(a, khz), a += 4;
    t.w8(a, 0xa9), t.w8(a + 1, 1), t.w8(a + 2, 0x10), a += 3;
    t.w8(a, 0x71);
    Bios bt;
    (void)bt.data.append(t.d.data(), t.d.size());
    (void)bios_parse(bt);
    CHECK(bios_init_run(d, bt, 0x780, InitArgs{}), "script ran");
    const std::vector<std::pair<uint32_t, uint32_t>> grp = {{0x99a00, 0x1002}, {0x99a04, 0x1005}};
    CHECK(s.scratch == grp, "RAM_RESTRICT_ZM_REG_GROUP picks group 2 per register (%zu writes)", s.scratch.size());
    PllLimits l;
    (void)pll_limits(bt, PllMap::kNv50, kPllVpll0, 27000, l);
    const RefMnp r = ref_mnp_double(l, 135000, 0x50);
    CHECK(s.r(0x614100) == 0x10000611 && s.r(0x614104) == uint32_t(r.M1 << 16 | r.N1) &&
              s.r(0x614108) == uint32_t(r.P << 28 | r.M2 << 16 | r.N2),
          "RAM_RESTRICT_PLL programs VPLL0 for 135 MHz (nv50_devinit_pll_set)");
    CHECK(s.r(0xe280) == 3u << 8 && s.r(0xe28c) == 1u << 18 && s.r(0xe108) == 0 && s.r(0xe100) == 0,
          "GPIO_NE resets only the unlisted function 0x22");

    // GPIO: every function back to its default (nv50_gpio_reset + nvkm_gpio_set).
    Blob g = rom;
    g.w8(0x780, 0x8e), g.w8(0x781, 0x71);
    Bios bg;
    (void)bg.data.append(g.d.data(), g.d.size());
    (void)bios_parse(bg);
    s.r(0xe280) = s.r(0xe28c) = 0;
    s.r(0xe108) = 0xffffffff;
    CHECK(bios_init_run(d, bg, 0x780, InitArgs{}), "GPIO script ran");
    CHECK(s.r(0xe108) == (0xffffffffu & ~(2u << 4)) && s.r(0xe100) == 1u << 9, "line 9: log[1] drive, unk0 reset");
    CHECK(s.r(0xe280) == 3u << 8 && s.r(0xe28c) == 1u << 18, "line 18: log[0] drive, unk1 reset");
}

static void tesla_device(Device& d, Sim& s, uint32_t w, uint32_t h, const ChipOps& ops) {
    make_device(d, s, w, h, ops);
    if (!w) {
        d.base.width = d.base.height = d.base.pitch = 0;
        d.base.fb_bytes = 0;
    }
}

static void test_evo_g80(const Blob& rom) {
    Sim s;
    s.sor = 0x610b70;
    g_sim = &s;
    boot_state(s, rom);
    s.r(0x614004) = 0x03700000; // 3 DACs, 2 SORs
    s.edid = make_edid();
    Device d;
    tesla_device(d, s, 1024, 768, kOpsNv50);
    const bool ok = disp_init(d, kDispNv50);
    CHECK(ok, "g80 disp_init: %s", d.disp ? d.disp->status : "-");
    if (!ok) return;
    Disp& D = *d.disp;
    disp_hook(d);
    auto& a = s.asy;
    CHECK(D.outp == 0 && D.head == 0 && D.sor_arm[1].outp == 0, "lit SOR1 found through the 0x610b70 mirrors");
    const uint64_t obj = D.inst.vram + 0x1000;
    CHECK(s.v32(obj) == 0x0019003d && s.v32(obj + 0x14) == 0x00010000, "507d ctxdma partition");
    CHECK(a[0x804] == (148500u | 2u << 22) && a[0x860] == kScanout >> 8 && a[0x870] == 0xcf00 && a[0x874] == 0xf0000001,
          "takeover to 1920x1080");
    CHECK(!a.count(0x89c) && !a.count(0x85c), "507d: no cursor/LUT context DMA methods");
    CHECK(a[0x640] == 0x101 && s.r(0x610b78) == 0x101 && s.r(0x610b7c) == 0x101, "SOR1 state through 0x610b70");
    PllLimits l;
    (void)pll_limits(D.bios, PllMap::kNv50, kPllVpll0, 27000, l);
    const RefMnp r = ref_mnp_double(l, 148500, 0x50);
    CHECK(r.clk && s.r(0x614100) == 0x10000611 && s.r(0x614104) == uint32_t(r.M1 << 16 | r.N1) &&
              s.r(0x614108) == uint32_t(r.P << 28 | r.M2 << 16 | r.N2),
          "VPLL0 two-stage 148.5 MHz (%d kHz)", r.clk);
    std::vector<uint32_t> img(64 * 64, 0xff00ff00u);
    CHECK(d.base.hw_cursor_set(&d.base, img.data(), 0, 0) && d.base.hw_cursor_move(&d.base, 10, 20, true) &&
              a[0x880] == 0x85000000 && !a.count(0x89c) && s.r(0x647084) == (10u | 20u << 16),
          "507d cursor through the ISO context DMA");
    CHECK(d.base.hw_set_scanout(&d.base, 0x200000, true) && a[0x860] == (kScanout + 0x200000) >> 8, "flip");
    CHECK(!disp_flip(d, kScanout, 120, false) && D.blocks == 0, "507d keeps the cursor on the ISO DMA: no block-linear flips");
    CHECK(D.errors == 0, "no EVO errors");
}

static void test_evo_cold_g94(const Blob& rom) {
    // Card POSTed by the driver: no armed head, no VBIOS ownership, no boot framebuffer.
    Sim s;
    g_sim = &s;
    for (size_t i = 0; i < rom.d.size(); i += 4) {
        uint32_t w;
        std::memcpy(&w, &rom.d[i], 4);
        s.r(0x300000 + static_cast<uint32_t>(i)) = w;
    }
    s.r(0x101000) = 0x00400000;
    s.r(0x614004) = 0x0f700000;
    s.r(0x647008) = 0x3f;
    Device d;
    tesla_device(d, s, 0, 0, kOpsG94);
    CHECK(!disp_init(d, kDispG94) && std::strstr(d.disp->status, "EDID"), "no monitor: refused (%s)", d.disp->status);
    CHECK(s.r(0x610200) == 0 && s.updates == 0, "no EVO access without a monitor");

    s.edid = make_edid();
    const bool ok = disp_init(d, kDispG94);
    CHECK(ok, "cold disp_init: %s", d.disp->status);
    if (!ok) return;
    Disp& D = *d.disp;
    auto& a = s.asy;
    CHECK(D.outp == 0 && D.head == 0 && d.base.width == 1920 && d.base.height == 1080 && d.base.pitch == 7680,
          "first TMDS output with EDID lit at its preferred mode");
    CHECK(a[0x640] == 0x101 && s.r(0x6107a0) == 0x101 && a[0x89c] == 0 && a[0x860] == kScanout >> 8, "SOR1 attached");
    CHECK(s.r(0x610010) == ((D.inst.vram >> 8) | 9) && s.r(0x610200) == 0x01000013, "core channel");
    const std::vector<std::pair<uint32_t, uint32_t>> on = {{0x99300, 0x33}, {0x99400, 0x44}};
    CHECK(s.scratch == on, "only OnInt2/OnInt3 scripts on a cold head (%zu writes)", s.scratch.size());
    CHECK(!(s.r(0xe840) & 0x80000000u) && !(s.r(0x61c90c) & 1) && !(s.r(0x614b00) & 0x03000000),
          "g94 SOR war_2/war_3 balanced, SPPLL1 off");
    CHECK(s.r(0x614104) != 0 && s.r(0x614100) == 0x10000611, "VPLL0 via the g84 map");
    CHECK(D.errors == 0, "no EVO errors");
}

static void test_gt218_panel() {
    // 8440p text boot: no linear framebuffer, no EDID, armed DP SOR but empty assembly.
    Blob rom = make_vbios_tesla(0xa8);
    rom.w32(0x217, 0x02000306);
    Sim s;
    g_sim = &s;
    boot_state(s, rom);
    Device d;
    tesla_device(d, s, 0, 0, kOpsG94);
    d.chipset = 0xa8;
    // The firmware copy is closer to the end of VRAM than a full PRAMIN window.
    s.r(0x300000) = 0;
    std::memcpy(&s.r(0x7f0000), rom.d.data(), 0x8000);
    s.r(0x619f04) = ((kVramSize - 0x10000) >> 8) | 9;
    s.r(0x7f0090) = 129;
    Bios bios;
    CHECK(!bios_shadow(d, bios), "ROM extending past VRAM rejected");
    s.r(0x7f0090) = 64;
    CHECK(bios_shadow(d, bios), "short ROM near end of VRAM");

    s.r(0x6107a0) = 0x23901;
    CHECK(!disp_init(d, kDispGt215) && !s.updates, "DP link B does not match link A");
    s.r(0x6107a0) = 0x23803;
    CHECK(!disp_init(d, kDispGt215) && !s.updates, "ambiguous DP head");
    s.r(0x6107a0) = 0x23801;
    const bool ok = disp_init(d, kDispGt215);
    CHECK(ok, "firmware DP takeover: %s", d.disp->status);
    if (!ok) return;
    CHECK(s.asy[0x640] == 0x23801 && s.r(0x6107a0) == 0x23801, "restore full DP route");
    CHECK(s.r(0x610a88) == kScanout >> 8 && d.base.width == 1024 && d.base.height == 768, "armed DP surface");
    CHECK(s.scratch.empty() && s.r(0x614b00) == 0x707, "DP link untouched");
    disp_hook(d);
    gpu::Vec<abi::DrmModeInfo> modes;
    if (d.base.hw_get_modes) d.base.hw_get_modes(&d.base, modes);
    CHECK(modes.size() == 1 && modes[0].width == 1024 && modes[0].height == 768 &&
              modes[0].clock_khz == 65000 && (modes[0].flags & abi::kDrmModeFlagPreferred), "only firmware DP timing");
    CHECK(!disp_set_mode(d, 800, 600) && s.updates == 1, "fixed DP raster");
    s.w32v(d.disp->sync.vram, 0);
    CHECK(disp_flip(d, kScanout + 0x400000, 64, false) && (s.v32(d.disp->sync.vram) & 1),
          "GT218 async flip retires the previous surface");
    CHECK(disp_flip(d, kScanout + 0x400000, 64, false) && s.updates == 2, "unchanged GT218 surface needs no update");
    CHECK(disp_flip(d, kScanout + 0x800000, 64, false, true), "GT218 queues a tiled flip");
    // The mock completes immediately. Hold its notifier low to model the interval before vblank.
    s.w32v(d.disp->sync.vram, 0);
    CHECK(disp_pending(d) && !disp_flip(d, kScanout, 0, false, true), "no overwrite of an armed GT218 flip");
    s.notify(0);
    CHECK(!disp_pending(d) && disp_flip(d, kScanout + 0x800000, 64, false) && s.updates == 3,
          "GT218 retires the armed flip without another UPDATE");
    CHECK(disp_flip(d, kScanout, 0, false, true) && disp_flip(d, kScanout, 0, false) && !d.disp->flip_pending,
          "GT218 queues and drains a return to pitch scanout");
}

int main() {
    test_gt218_panel();
    const Blob rom = make_vbios();
    test_modes();
    test_vbios(rom);
    test_pll(rom);
    test_evo(rom);
    const Blob g80 = make_vbios_tesla(0x50);
    test_pll_tesla(g80);
    test_init_tesla(g80);
    test_evo_g80(g80);
    test_evo_cold_g94(make_vbios_tesla(0x94));
    std::printf("nvdisp_test: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
