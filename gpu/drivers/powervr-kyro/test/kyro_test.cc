// Host test of the KYRO II driver on a model of the card: core clock and SDRAM, mode setting, PLL, LUT, DDC and EDID,
// the CH7009 encoder, the cursor, scanout flips and DPMS; 3D scenes on the ISP and TSP model against the software pipe
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#define main fixed_main
#include "gpu-srv/test/fixed_test.cc"
#undef main
#include "drivers/powervr-kyro/driver.cc"
#include "drivers/powervr-kyro/kyro_display.cc"
#include "drivers/powervr-kyro/kyro_3d.cc"
#include "drivers/powervr-kyro/kyro_render.cc"
#include "drivers/powervr-kyro/kyro_ucode.cc"
#include "drivers/powervr-kyro/test/emu.h"
#include "drivers/powervr-kyro/test/pmx2.h"
#include "drivers/common/test/fixed_driver.h"
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>

extern "C" {
char __user_image_end[16]; // for the probe, which is not part of this test
}

namespace {

constexpr uintptr_t kRegsToken = 0x7000;
constexpr uint32_t kVram = 32u << 20;
emu::Kyro g_emu;
uint64_t g_clock = 0;

} // namespace

namespace fb::kyro {
uint32_t r32(uintptr_t regs, uint32_t off) {
    if (regs != kRegsToken) check(false, "register read of %lx", static_cast<unsigned long>(regs));
    return g_emu.read(off);
}
void w32(uintptr_t regs, uint32_t off, uint32_t v) {
    if (regs != kRegsToken) check(false, "register write of %lx", static_cast<unsigned long>(regs));
    g_emu.write(off, v);
}
uint16_t r16(uintptr_t, uint32_t off) { return g_emu.read16(off); }
void w16(uintptr_t, uint32_t off, uint16_t v) { g_emu.write16(off, v); }
void cfg_w16(abi::IoRing*, uint32_t, uint16_t off, uint16_t v) { g_emu.cfg_write16(off, v); }
void tick();
uint64_t now_us(abi::IoRing*) { return g_clock += 3, tick(), g_clock; }
void sleep_ms(abi::IoRing*, uint32_t ms) { g_clock += uint64_t{ms} * 1000, tick(); }
void delay_us(abi::IoRing*, uint32_t us) { g_clock += us, tick(); }
void tick() { g_emu.pcore.tick(g_clock); }
} // namespace fb::kyro

namespace {

namespace K = fb::kyro;
using K::g_kyro;

std::vector<uint8_t> make_edid(uint32_t pixclk_10khz, uint32_t ha, uint32_t hb, uint32_t hfp, uint32_t hs, uint32_t va, uint32_t vb, uint32_t vfp,
                               uint32_t vs, uint8_t flags) {
    std::vector<uint8_t> e(128);
    const uint8_t head[] = {0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00, 0x38, 0xa3, 0x01, 0x00, 0, 0, 0, 0, 1, 20, 1, 3, 0x0e, 30, 23, 0x78, 0x0a};
    memcpy(e.data(), head, sizeof(head));
    uint8_t* d = &e[54];
    d[0] = pixclk_10khz & 0xff, d[1] = pixclk_10khz >> 8;
    d[2] = ha & 0xff, d[3] = hb & 0xff, d[4] = static_cast<uint8_t>((ha >> 8) << 4 | (hb >> 8));
    d[5] = va & 0xff, d[6] = vb & 0xff, d[7] = static_cast<uint8_t>((va >> 8) << 4 | (vb >> 8));
    d[8] = hfp & 0xff, d[9] = hs & 0xff, d[10] = static_cast<uint8_t>((vfp & 15) << 4 | (vs & 15));
    d[11] = static_cast<uint8_t>((hfp >> 8) << 6 | (hs >> 8) << 4 | (vfp >> 4) << 2 | (vs >> 4));
    d[17] = flags;
    for (int i = 72; i < 126; i += 18) e[i + 3] = 0x10;
    uint8_t sum = 0;
    for (int i = 0; i < 127; ++i) sum = static_cast<uint8_t>(sum + e[i]);
    e[127] = static_cast<uint8_t>(-sum);
    return e;
}
// 1024x768@60, both syncs negative (DMT)
std::vector<uint8_t> edid_1024x768() { return make_edid(6500, 1024, 320, 24, 136, 768, 38, 3, 6, 0x18); }
// 1280x1024@60, VSync positive, HSync negative
std::vector<uint8_t> edid_1280x1024() { return make_edid(10800, 1280, 408, 48, 112, 1024, 42, 1, 3, 0x1c); }

constexpr uint32_t kFbPhys = 0xe0000000u, kRegPhys = 0xe8000000u; // the BARs' bus addresses
bool g_ccb = false; // 3D cards open with the firmware running

// The synthetic firmware started, or the images given
bool start_firmware(std::vector<std::vector<uint8_t>>* replace = nullptr, const char** why_out = nullptr) {
    std::vector<std::vector<uint8_t>> bytes;
    for (const pmx2::Image& i : pmx2::images()) bytes.push_back(i.bytes());
    if (replace) bytes = *replace;
    K::UcFile f[K::kUcFiles];
    for (uint32_t i = 0; i < K::kUcFiles; ++i) f[i] = {bytes[i].data(), bytes[i].size()};
    const char* why = nullptr;
    const bool ok = K::ucode_start(&g_kyro, f, why);
    if (why_out) *why_out = why;
    return ok;
}

struct CardCfg {
    uint8_t rev = 0x0f;
    uint16_t subsys = 0x0110, subsys_vendor = 0x104a; // memory type 1, speed 2
    bool fast_clock_fails = false;
    uint32_t vram = kVram;
    std::vector<uint8_t> crt_edid = edid_1024x768(), dvi_edid;
    bool encoder = false;
};

bool open_card(const CardCfg& c = {}) {
    g_emu = emu::Kyro{};
    g_emu.vram.assign(c.vram, 0);
    g_emu.error = [](const std::string& s) { check(false, "card: %s (%s)", s.c_str(), g_where.c_str()); };
    g_emu.ddc.eeprom.edid = c.crt_edid;
    g_emu.encbus.eeprom.edid = c.dvi_edid;
    g_emu.encbus.enc.present = c.encoder;
    g_emu.fast_clock_fails = c.fast_clock_fails;
    K::KyroDev& d = g_kyro;
    d = K::KyroDev{};
    d.regs = kRegsToken, d.rev = c.rev, d.subsys = c.subsys, d.subsys_vendor = c.subsys_vendor;
    d.base.pixels = reinterpret_cast<volatile uint32_t*>(g_emu.vram.data());
    d.base.mode_missing = on_missing;
    d.uc.fb_phys = g_emu.pcore.fb_phys = kFbPhys, d.uc.reg_phys = g_emu.pcore.reg_phys = kRegPhys;
    if (!K::core_init(&d)) return false;
    d.vram = K::vram_detect(&d, c.vram);
    return K::attach(&d);
}

struct PllParts {
    uint32_t r, f, od;
    double hz;
};
PllParts pll_decode(uint32_t w) {
    PllParts p{(w >> 11 & 31) + 2, (w >> 2 & 511) + 2, w & 3, 0};
    p.hz = 14318181.0 / p.r * p.f / (p.od == 3 ? 4 : p.od == 1 ? 2 : 1);
    return p;
}

// Every clock the PLL can make within f/256 is found; the word decodes to the clock within the window, inside the VCO
void test_pll() {
    g_where = "PLL";
    uint32_t bad = 0, missing = 0, n = 0;
    for (uint32_t khz = 20000; khz <= 360000; khz += 125, ++n) {
        const uint32_t hz = khz * 1000;
        bool any = false;
        for (uint32_t od = 0; od < 3 && !any; ++od)
            for (uint32_t r = 2; r <= 33 && !any; ++r)
                for (uint32_t f = 2; f <= 513 && !any; ++f) {
                    const double vco = 14318181.0 / r * f, clk = vco / (1u << od);
                    any = vco >= 100e6 && vco <= 500e6 && std::fabs(clk - hz) <= hz / 256.0;
                }
        K::PllWord w;
        const bool got = K::pll_search(hz, w);
        if (got != any) {
            if (++missing < 4) printf("  %u kHz: search %d, exhaustive %d\n", khz, got, any);
            continue;
        }
        if (!got) continue;
        const PllParts p = pll_decode(w.word);
        const double vco = 14318181.0 / p.r * p.f;
        bad += p.od == 2 || vco < 100e6 || vco > 500e6 || std::fabs(p.hz - hz) > hz / 256.0 || (w.word >> 16);
        bad += std::fabs(p.hz - w.hz) > 2;
    }
    check(!bad && !missing, "PLL: %u bad words, %u clocks found differently of %u", bad, missing, n);
    // Known words: the vendor's fallback of 31.5 MHz and the 25.175 MHz of 640x480
    check(std::fabs(pll_decode(K::kPllFallback).hz - 31.5e6) < 31.5e6 / 256, "PLL: fallback word decodes to %f", pll_decode(K::kPllFallback).hz);
    K::PllWord w;
    check(K::pll_search(25175000, w) && (w.word & 3) != 0, "PLL: 25.175 MHz takes a divider, word %x", w.word);
}

// SetCoreClockPLL: SDRAM from the subsystem id, 100 MHz, then 175 MHz with the SDRAM clock stopped on KYRO II
void test_init() {
    for (const uint8_t rev : {uint8_t{0x0f}, uint8_t{3}}) {
        g_where = rev >= 5 ? "init KYRO II" : "init KYRO";
        CardCfg c;
        c.rev = rev;
        const bool ok = open_card(c);
        const auto& r = g_emu.reg;
        const bool k2 = rev >= 5;
        check(ok, "%s: attach", g_where.c_str());
        check(r[K::kSdramArb / 4] == 0x80 && r[K::kSdramConf1 / 4] == (k2 ? 0x87d2u : 0x8732u) && r[K::kSdramConf0 / 4] == (k2 ? 0x4df1u : 0x49a1u) &&
                  r[K::kSdramConf2 / 4] == 0x31,
              "%s: SDRAM %x %x %x %x", g_where.c_str(), r[K::kSdramArb / 4], r[K::kSdramConf0 / 4], r[K::kSdramConf1 / 4], r[K::kSdramConf2 / 4]);
        check(r[K::kSdramRefresh / 4] == (k2 ? 0x38u : 40u), "%s: refresh %u", g_where.c_str(), r[K::kSdramRefresh / 4]);
        const std::vector<uint16_t> want = k2 ? std::vector<uint16_t>{0xdb, 0xbd} : std::vector<uint16_t>{0xdb};
        check(g_emu.core_plls == want && !g_emu.pll_clock_running, "%s: %zu core PLL words, last %x, clock running %d", g_where.c_str(),
              g_emu.core_plls.size(), g_emu.core_pll, g_emu.pll_clock_running);
        check(g_kyro.core_175 == k2 && r[K::kThread0 / 4] == 0 && r[K::kThread1 / 4] == 0 && r[K::kIntMask / 4] == 0xffff && r[K::kSoftReset / 4] == K::kRstAll,
              "%s: core state", g_where.c_str());
        check(g_kyro.vram == kVram, "%s: %u MB detected", g_where.c_str(), g_kyro.vram >> 20);
    }
    // 175 MHz without a running SDRAM clock: back to 100 MHz and the timing of SetCoreClockPLL
    g_where = "init, 175 MHz fails";
    CardCfg c;
    c.fast_clock_fails = true;
    check(open_card(c) && !g_kyro.core_175 && g_emu.core_pll == K::kCorePll100 && g_emu.reg[K::kSdramRefresh / 4] == 40 &&
              !(g_emu.reg[K::kSdramConf2 / 4] & K::kSdramClockStop) && !g_emu.pll_clock_running,
          "%s: core PLL %x refresh %u conf2 %x", g_where.c_str(), g_emu.core_pll, g_emu.reg[K::kSdramRefresh / 4], g_emu.reg[K::kSdramConf2 / 4]);
    // The board with the captured VBIOS SDRAM words: those before 175 MHz, the saved ones after a failure
    for (const bool fails : {false, true}) {
        g_where = fails ? "init, VBIOS SDRAM words, 175 MHz fails" : "init, VBIOS SDRAM words";
        c = {};
        c.subsys_vendor = K::kSubsysVbiosVendor, c.subsys = K::kSubsysVbiosDevice, c.fast_clock_fails = fails;
        const bool ok = open_card(c);
        const auto& r = g_emu.reg;
        const uint32_t want[5] = {fails ? 0x80u : 0x80u, fails ? 0x4df1u : 0x49a5u, fails ? 0x87d2u : 0x8732u, 0x31u, fails ? 36u : 0x38u};
        check(ok && g_kyro.core_175 == !fails && g_emu.core_pll == (fails ? K::kCorePll100 : K::kCorePll175) && r[K::kSdramArb / 4] == want[0] &&
                  r[K::kSdramConf0 / 4] == want[1] && r[K::kSdramConf1 / 4] == want[2] && r[K::kSdramConf2 / 4] == want[3] && r[K::kSdramRefresh / 4] == want[4],
              "%s: core PLL %x SDRAM %x %x %x %x %u", g_where.c_str(), g_emu.core_pll, r[K::kSdramArb / 4], r[K::kSdramConf0 / 4], r[K::kSdramConf1 / 4],
              r[K::kSdramConf2 / 4], r[K::kSdramRefresh / 4]);
    }
    g_where = "init, unknown memory";
    c = {};
    c.subsys = 0x0050;
    check(!open_card(c), "%s: attach refused", g_where.c_str());
    // 16 MiB that alias at 32: the detection stops at the first alias; firmware, cursor slots and scene at the top
    g_where = "init, 16 MiB";
    c = {};
    c.vram = 16u << 20;
    const bool opened = open_card(c);
    const uint32_t scene = K::scene_bytes(16u << 20);
    check(opened && g_kyro.vram == 16u << 20 && g_kyro.scene_off == (K::kUcodeBase - K::kCursorSlot * 2 - scene) / 0x10000 * 0x10000 &&
              g_kyro.cursor_off == K::kUcodeBase - K::kCursorSlot * 2 && g_kyro.reserved == (16u << 20) - g_kyro.scene_off &&
              g_kyro.base.vram_low_end == g_kyro.scene_off && g_kyro.pb_dwords * 4 + KYRO_SCENE_PB_OFFSET >= scene,
          "%s: open %d, %u MB, heap below %zx", g_where.c_str(), opened, g_kyro.vram >> 20, g_kyro.base.vram_low_end);
}

// The six positions per axis give back the mode
void check_vtg(const fb::modes::ModeTiming& m) {
    const auto& r = g_emu.reg;
    const uint32_t h0 = r[K::kVtgH0 / 4], h1 = r[K::kVtgH1 / 4], h2 = r[K::kVtgH2 / 4], v0 = r[K::kVtgV0 / 4], v1 = r[K::kVtgV1 / 4], v2 = r[K::kVtgV2 / 4];
    const uint32_t ht = h0 & 0xfff, hsw = h0 >> 16, hstart = h1 & 0xfff, hd = (h2 & 0xfff) - hstart;
    const uint32_t vt = v0 & 0xfff, vsw = v0 >> 16, vstart = v1 & 0xfff, vd = (v2 & 0xfff) - vstart;
    const bool borders = (h1 >> 16) == hstart && (h2 >> 16) == (h2 & 0xfff) && (v1 >> 16) == vstart && (v2 >> 16) == (v2 & 0xfff);
    check(ht == m.htotal && hd == m.hdisplay && hsw == uint32_t(m.hsync_end - m.hsync_start) && ht - hstart == m.hsync_start && vt == m.vtotal &&
              vd == m.vdisplay && vsw == uint32_t(m.vsync_end - m.vsync_start) && vt - vstart == m.vsync_start && borders,
          "%s: timing %u/%u/%u/%u %u/%u/%u/%u", g_where.c_str(), hd, ht, hsw, hstart, vd, vt, vsw, vstart);
}

// The order of crt2.o:WriteCRT2ModeRegs from the DAC reset on; the PLL after the timing, the sync control last
void check_order(size_t from) {
    auto at = [&](uint32_t off) {
        for (size_t i = g_emu.log.size(); i-- > from;)
            if (g_emu.log[i].off == off) return static_cast<long>(i);
        return -1L;
    };
    long reset = -1;
    for (size_t i = from; i < g_emu.log.size(); ++i)
        if (g_emu.log[i].off == K::kSoftReset && !(g_emu.log[i].val & K::kRstDac)) reset = static_cast<long>(i);
    const long base = at(K::kScanBase), pll = at(K::kDacPll), burst = at(K::kBurstCtl), stream = at(K::kStreamCtl), sync = at(K::kSyncCtl);
    long timing = 0;
    for (const uint32_t r : {K::kVtgH0, K::kVtgH1, K::kVtgH2, K::kVtgV0, K::kVtgV1, K::kVtgV2, K::kScanSize, K::kDacFormat}) timing = std::max(timing, at(r));
    check(reset >= 0 && reset < base && timing < pll && pll < burst && burst < stream && stream < sync, "%s: order reset %ld base %ld timing %ld PLL %ld burst %ld stream %ld sync %ld",
          g_where.c_str(), reset, base, timing, pll, burst, stream, sync);
}

// The EDID through the DDC lines, its mode at every depth: timing, stride, pixel format, LUT, PLL, polarity
void test_display() {
    for (const bool positive : {false, true}) {
        CardCfg c;
        c.crt_edid = positive ? edid_1280x1024() : edid_1024x768();
        g_where = positive ? "display 1280x1024" : "display 1024x768";
        check(open_card(c), "%s: attach", g_where.c_str());
        const uint32_t w = positive ? 1280 : 1024, h = positive ? 1024 : 768;
        check(g_kyro.edid_info.valid && g_kyro.base.edid_len == 128 && g_kyro.disp.out == K::Output::kCrt, "%s: EDID over DDC", g_where.c_str());
        for (const uint32_t depth : {8u, 15u, 16u, 24u, 32u}) {
            g_where = (positive ? "display 1280x1024 at " : "display 1024x768 at ") + std::to_string(depth);
            const size_t from = g_emu.log.size();
            g_emu.lut_stale = 0;
            const bool ok = g_kyro.base.hw_set_mode(&g_kyro.base, w, h, depth);
            check(ok && g_kyro.base.width == w && g_kyro.base.height == h && g_kyro.base.depth() == depth, "%s: mode set", g_where.c_str());
            if (!ok) continue;
            const fb::modes::ModeTiming& m = g_kyro.disp.mode;
            check_vtg(m), check_order(from);
            const uint32_t cpp = (fb::depth_bpp(depth) + 7) / 8, pitch = g_kyro.base.pitch, size = g_emu.reg[K::kScanSize / 4];
            check(pitch % 128 == 0 && pitch >= w * cpp && (size & 0x7ff) == pitch / 16 && (size >> 12 & 0x7ff) == h - 1 && (size >> 23) == w * cpp / 16 - 1,
                  "%s: scanout size %x pitch %u", g_where.c_str(), size, pitch);
            const uint32_t fmt = g_emu.reg[K::kDacFormat / 4];
            check((fmt & 7) == (depth == 8 ? 0u : depth == 15 ? 1u : depth == 16 ? 2u : depth == 24 ? 3u : 4u) && (fmt >> 8 & 3) == 2, "%s: format %x", g_where.c_str(), fmt);
            uint32_t lut_bad = 0;
            for (uint32_t i = 0; i < 256; ++i) lut_bad += g_emu.lut[i] != fb::dac_ramp(depth, i);
            check(!lut_bad && !g_emu.lut_stale, "%s: %u LUT entries wrong, %u without index", g_where.c_str(), lut_bad, g_emu.lut_stale);
            const PllParts p = pll_decode(g_emu.reg[K::kDacPll / 4]);
            check(std::fabs(p.hz - m.clock * 1000.0) <= m.clock * 1000.0 / 256, "%s: pixel clock %f for %u kHz", g_where.c_str(), p.hz, m.clock);
            const uint32_t sync = g_emu.reg[K::kSyncCtl / 4];
            check(sync == (K::kSyncVtg | (positive ? K::kSyncHNeg : K::kSyncVNeg | K::kSyncHNeg)) && g_emu.reg[K::kStreamCtl / 4] == 1 && g_emu.reg[K::kBurstCtl / 4] == K::kBurstKyro,
                  "%s: sync %x", g_where.c_str(), sync);
        }
    }
    // Out of range: a mode beyond the 650 MB/s of scanout at 32 bpp, and no stride field for 4096 bytes of a row
    CardCfg c;
    c.crt_edid = {};
    g_where = "display without EDID";
    check(open_card(c) && !g_kyro.edid_info.valid && g_kyro.base.width == 1024, "%s: falls back to 1024x768", g_where.c_str());
    check(!g_kyro.base.hw_set_mode(&g_kyro.base, 1920, 1440, 32) && g_kyro.base.width == 1024, "%s: 1920x1440 at 32 bpp refused", g_where.c_str());
    check(g_kyro.base.hw_set_mode(&g_kyro.base, 1600, 1200, 16), "%s: 1600x1200 at 16 bpp", g_where.c_str());
}

// The CH7009 answering with a panel on its bus: DVI with LCDGo's register writes, the mux and DigVidPortCtrl
void test_dvi() {
    CardCfg c;
    c.encoder = true, c.dvi_edid = edid_1280x1024();
    g_where = "DVI";
    check(open_card(c) && g_kyro.ch7009 && g_kyro.disp.out == K::Output::kDvi && g_kyro.base.width == 1280, "%s: panel found", g_where.c_str());
    const std::vector<std::pair<uint8_t, uint8_t>> lcd_go = {{0x48, 0x00}, {0x48, 0x18}, {0x49, 0xff}, {0x49, 0xde}, {0x1c, 0x04}, {0x1d, 0xc6}, {0x1e, 0x30},
                                                             {0x1f, 0x98}, {0x15, 0x00}, {0x31, 0x00}, {0x32, 0x2d}, {0x33, 0x07}, {0x34, 0x26}, {0x35, 0x30},
                                                             {0x36, 0xe0}, {0x37, 0x00}, {0x00, 0x00}};
    const auto& wr = g_emu.encbus.enc.writes;
    check(wr.size() >= lcd_go.size() && std::equal(lcd_go.begin(), lcd_go.end(), wr.end() - static_cast<long>(lcd_go.size())), "%s: %zu encoder writes", g_where.c_str(),
          wr.size());
    const uint32_t mux = g_emu.reg[K::kOutputMux / 4];
    check((mux & K::kMuxLcdSet) == K::kMuxLcdSet && !(mux & K::kMuxLcdClear) && g_emu.reg[K::kDigVidPort / 4] == 0x0c02 && g_emu.reg[K::kSyncCtl / 4] == 0x8000000au,
          "%s: mux %x port %x sync %x", g_where.c_str(), mux, g_emu.reg[K::kDigVidPort / 4], g_emu.reg[K::kSyncCtl / 4]);
    // back to the CRT: the encoder off, the mux on the DAC
    const size_t n = wr.size();
    check(g_kyro.base.hw_set(&g_kyro.base, "dvi", 3, 0), "%s: switch to CRT", g_where.c_str());
    check(wr.size() >= n + 3 && wr[n].first == 0x21 && !(g_emu.reg[K::kOutputMux / 4] & K::kMuxCrtClear) && g_emu.reg[K::kDigVidPort / 4] == 0,
          "%s: CRT routing", g_where.c_str());
    // the encoder alone, no panel: the CRT's EDID decides
    c.dvi_edid = {};
    g_where = "DVI without panel";
    check(open_card(c) && g_kyro.ch7009 && g_kyro.disp.out == K::Output::kCrt && g_kyro.base.width == 1024, "%s: CRT", g_where.c_str());
    c.encoder = false;
    g_where = "no encoder";
    check(open_card(c) && !g_kyro.ch7009 && !g_kyro.base.hw_set(&g_kyro.base, "dvi", 3, 1), "%s: no DVI", g_where.c_str());
}

// The shape in 3:3:2 with the transparent code, the hot spot, moves off the edges by shifting it in the other slot
void test_cursor() {
    g_where = "cursor";
    check(open_card(), "%s: attach", g_where.c_str());
    std::vector<uint32_t> argb(64 * 64, 0);
    for (uint32_t y = 0; y < 20; ++y)
        for (uint32_t x = 0; x <= y && x < 12; ++x) argb[(y + 4) * 64 + x + 6] = x == 0 || x == y ? 0xff000000u : y == 10 ? 0xff0000ffu : 0xffffffffu;
    argb[5 * 64 + 7] = 0xff002000u; // a green that would be the transparent code
    argb[6 * 64 + 7] = 0xff200000u; // a red that would be the invert code
    fb::FbDev& b = g_kyro.base;
    check(b.hw_cursor_set(&b, argb.data(), 6, 4), "%s: shape", g_where.c_str());
    auto expect = [&](int32_t sx, int32_t sy, uint32_t x, uint32_t y) { // the 32x32 window from (6, 4) shifted
        if (x + sx >= 32 || y + sy >= 32) return K::kCursorClear;
        const uint32_t px = argb[(y + sy + 4) * 64 + x + sx + 6];
        uint8_t c = static_cast<uint8_t>((px >> 16 & 0xe0) | (px >> 11 & 0x1c) | (px >> 6 & 3));
        return px >> 24 < 0x80 ? K::kCursorClear : c == K::kCursorClear ? uint8_t{0x08} : c == K::kCursorInvert ? uint8_t{0x40} : c;
    };
    auto shown = [&](int32_t sx, int32_t sy) {
        const uint32_t addr = (g_emu.reg[K::kCursorAddr / 4] & 0x1fffff) << 4;
        uint32_t bad = 0;
        for (uint32_t y = 0; y < 32; ++y)
            for (uint32_t x = 0; x < 32; ++x) bad += g_emu.vram[addr + y * 32 + x] != expect(sx, sy, x, y);
        return bad;
    };
    const size_t from = g_emu.log.size();
    b.hw_cursor_move(&b, 100, 50, true);
    const int ctl = g_emu.last(K::kCursorCtl), addr = g_emu.last(K::kCursorAddr);
    check(g_emu.reg[K::kCursorCtl / 4] == (K::kCursorOn | 100u << 16 | 50u) && !shown(0, 0), "%s: at 100, 50: %x, %u texels wrong", g_where.c_str(),
          g_emu.reg[K::kCursorCtl / 4], shown(0, 0));
    check(ctl >= int(from) && ctl < addr && g_emu.log[addr].vblank, "%s: slot changes after the position, in the blanking", g_where.c_str());
    const uint32_t slot = g_emu.reg[K::kCursorAddr / 4];
    b.hw_cursor_move(&b, 120, 60, true);
    check(g_emu.reg[K::kCursorAddr / 4] == slot && g_emu.reg[K::kCursorCtl / 4] == (K::kCursorOn | 120u << 16 | 60u), "%s: a move keeps the slot", g_where.c_str());
    b.hw_cursor_move(&b, -3, -3, true);
    check(g_emu.reg[K::kCursorAddr / 4] != slot && g_emu.reg[K::kCursorCtl / 4] == K::kCursorOn && !shown(3, 3), "%s: off the top left: %u texels wrong",
          g_where.c_str(), shown(3, 3));
    b.hw_cursor_move(&b, -3, -3, false);
    check(!(g_emu.reg[K::kCursorCtl / 4] & K::kCursorOn), "%s: hidden", g_where.c_str());
    // a shape larger than 32: the part with the hot spot
    std::fill(argb.begin(), argb.end(), 0xffff0000u);
    check(b.hw_cursor_set(&b, argb.data(), 40, 40), "%s: large shape", g_where.c_str());
    b.hw_cursor_move(&b, 200, 200, true);
    check(g_kyro.cursor.hot_x < 32 && g_kyro.cursor.hot_y < 32 && (g_emu.reg[K::kCursorCtl / 4] >> 16 & 0xfff) == 200 - g_kyro.cursor.hot_x,
          "%s: large shape hot spot %u, %u", g_where.c_str(), g_kyro.cursor.hot_x, g_kyro.cursor.hot_y);
}

// Flips in the blanking, refused off the field or unaligned; DPMS values of PMX2DLDpms
void test_scanout_dpms() {
    g_where = "scanout";
    check(open_card(), "%s: attach", g_where.c_str());
    fb::FbDev& b = g_kyro.base;
    check(b.hw_set_scanout(&b, 0x400000, true) && g_emu.reg[K::kScanBase / 4] == 0x40000 && g_emu.log[g_emu.last(K::kScanBase)].vblank, "%s: flip", g_where.c_str());
    check(!b.hw_set_scanout(&b, 0x400008, true) && !b.hw_set_scanout(&b, kVram, false), "%s: bad offsets refused", g_where.c_str());
    g_where = "DPMS";
    const uint32_t s = g_emu.reg[K::kSyncCtl / 4];
    const uint32_t want[4] = {s, s | 0x401, s | 0x404, (s & ~K::kSyncVtg) | 0x405};
    for (uint32_t i : {1u, 2u, 3u, 0u}) {
        check(b.hw_set(&b, "dpms", 4, i) && g_emu.reg[K::kSyncCtl / 4] == want[i], "%s %u: %x", g_where.c_str(), i, g_emu.reg[K::kSyncCtl / 4]);
    }
}


// --- 3D ---

bool open_3d(uint32_t vram = kVram) {
    CardCfg c;
    c.vram = vram;
    const bool ok = open_card(c);
    g_rig.caps = {};
    if (ok) g_kyro.base.pipe_caps(&g_kyro.base, g_rig.caps);
    if (ok && g_ccb) check(start_firmware() && g_kyro.uc.on, "%s: firmware started", g_where.c_str());
    return check(ok && g_kyro.base.draw_tris, "3D card open");
}

emu::Rgba rgba_of(const emu::Color& c) {
    emu::Rgba o;
    for (int k = 0; k < 4; ++k) o.c[k] = static_cast<float>(c.c[k]);
    return o;
}

// The combiners the driver makes of the units' environments, evaluated without the 8 bits between the stages
bool kyro_fragment(const P::State& st, uint32_t units, const emu::Color& primary, const emu::Color* tex, emu::Color& out, const char*& why) {
    uint32_t unit[2], n = 0;
    for (uint32_t u = 0; u < soft::kUnits; ++u)
        if (units >> u & 1) {
            if (n == 2) return why = "texture units", false;
            unit[n++] = u;
        }
    K::drm_kyro_combiner c[2] = {};
    uint32_t constant = 0;
    if (!K::env_combiners(*st.ff, unit, n, c, constant, why)) return false;
    const emu::Rgba prim = rgba_of(primary), cst = rgba_of(emu::unpack(constant));
    emu::Rgba prev = prim;
    std::string err;
    for (uint32_t s = 0; s < n; ++s) prev = emu::combine(K::kyro_combine_word(&c[s]), prim, prev, rgba_of(tex[unit[s]]), cst, true, err, true);
    for (int k = 0; k < 4; ++k) out.c[k] = prev.c[k];
    return err.empty() || (why = "combine word", false);
}

// Whether any combine half of the hardware computes one half of an environment: every source, complement, bias and mode
// against the GL formula at random colours; PREVIOUS of the first stage unrelated to the primary colour
bool half_exists(const abi::PipeTexEnv& e, bool rgb, uint32_t stage) {
    constexpr int kSamples = 48;
    emu::Color src[kSamples][4], other[kSamples];
    double want[kSamples][4];
    for (int i = 0; i < kSamples; ++i) {
        for (int k = 0; k < 4; ++k) {
            emu::Color& c = src[i][k];
            c = random_color();
            if (i < 16) // the corners, where saturated scales show
                for (double& v : c.c) v = i >> k & 1;
            else if (i % 4 == 0) // small values
                for (double& v : c.c) v *= 0.1;
        }
        if (!stage) src[i][3] = src[i][2];
        other[i] = stage ? src[i][3] : random_color();
        for (int k = 0; k < 4; ++k) want[i][k] = env_gl(e, k, src[i]);
    }
    const uint32_t s02 = rgb ? 8 : 4, n = s02 * 4 * s02 * 4 * 16 * 2 * 4;
    std::string err;
    for (uint32_t c = 0; c < n; ++c) {
        uint32_t v = c;
        const uint32_t s0 = v % s02, s1 = (v /= s02) % 4, s2 = (v /= 4) % s02, s3 = (v /= s02) % 4, comp = (v /= 4) % 16, bias = (v /= 16) % 2, mode = v / 2;
        const uint32_t w = rgb ? s3 << 30 | s2 << 27 | s1 << 25 | s0 << 22 | comp << 18 | bias << 17 | mode << 15 : s3 << 13 | s2 << 11 | s1 << 9 | s0 << 7 | comp << 3 | bias << 2 | mode;
        bool same = true;
        for (int i = 0; i < kSamples && same; ++i) {
            const emu::Rgba tex = rgba_of(src[i][0]), cst = rgba_of(src[i][1]), prim = rgba_of(src[i][2]), prev = rgba_of(other[i]);
            for (int k = rgb ? 0 : 3; k < (rgb ? 3 : 4) && same; ++k)
                same = std::fabs(emu::combine_half(w, rgb, k, prim, prev, tex, cst, true, err, true) - want[i][k]) < 1e-5;
        }
        // an identity holds everywhere: thousands more, near the ends of each component's range as often as inside
        for (int i = 0; i < 4000 && same; ++i) {
            emu::Color c[4], o = random_color();
            for (emu::Color& x : c)
                for (double& v : x.c) {
                    const double r = rnd(256) / 255.0;
                    v = std::array<double, 5>{0, 1, r, r * 0.1, 1 - r * 0.1}[rnd(5)];
                }
            if (!stage) c[3] = c[2];
            const emu::Rgba tex = rgba_of(c[0]), cst = rgba_of(c[1]), prim = rgba_of(c[2]), prev = rgba_of(stage ? c[3] : o);
            for (int k = rgb ? 0 : 3; k < (rgb ? 3 : 4) && same; ++k) same = std::fabs(emu::combine_half(w, rgb, k, prim, prev, tex, cst, true, err, true) - env_gl(e, k, c)) < 1e-5;
        }
        if (same) return true;
    }
    return false;
}

// Every mode with every source and operand on both stages against the GL formulas; an environment the solver cannot
// place has to be named, and for a sample of them no combine word of the hardware may exist; the classic environments
// always fit
void test_env_kyro(uint32_t rounds) {
    auto f = std::make_unique<P::Fixed>();
    std::unique_ptr<P::State> st(new_state(*f));
    uint32_t all = 0, missing = 0, searched = 0, found = 0;
    auto run = [&](uint32_t units, uint32_t stage, bool must, int half) {
        ++all;
        for (uint32_t i = 0; i < rounds; ++i) {
            emu::Color src[8 + soft::kUnits] = {{}, {}, random_color()}, want = src[2], got;
            for (uint32_t u = 0; u < 2; ++u) src[8 + u] = random_color();
            const char* why = nullptr;
            if (!kyro_fragment(*st, units, src[2], src + 8, got, why)) {
                check(!must && why && !strcmp(why, "texture environment"), "environment of stage %u missing: %s", stage, why ? why : "");
                ++missing;
                if (half >= 0 && one_in(64)) { // stage 1 sees stage 0's own result as PREVIOUS
                    ++searched;
                    const abi::PipeTexEnv& e = f->unit[stage].env;
                    if (half_exists(e, half == 0, stage)) {
                        ++found;
                        check(false, "stage %u %s op %u src %u %u %u operand %u %u %u shift %u: a combine word exists", stage, half ? "alpha" : "rgb", half ? e.op_a : e.op_rgb,
                              half ? e.src_a[0] : e.src_rgb[0], half ? e.src_a[1] : e.src_rgb[1], half ? e.src_a[2] : e.src_rgb[2], half ? e.operand_a[0] : e.operand_rgb[0],
                              half ? e.operand_a[1] : e.operand_rgb[1], half ? e.operand_a[2] : e.operand_rgb[2], half ? e.shift_a : e.shift_rgb);
                    }
                }
                return;
            }
            for (uint32_t s = 0; s < 2; ++s) {
                if (!(units >> s & 1)) continue;
                src[0] = src[8 + s], src[1] = emu::unpack(argb(f->unit[s].env.constant)), src[3] = want;
                emu::Color o;
                for (int k = 0; k < 4; ++k) o.c[k] = env_gl(f->unit[s].env, k, src);
                want = o;
            }
            double err = 0;
            for (int k = 0; k < 4; ++k) err = std::max(err, std::fabs(got.c[k] - want.c[k]));
            const abi::PipeTexEnv& e = f->unit[stage].env;
            if (!check(err < 1e-5, "stage %u of %u: rgb op %u src %u %u %u operand %u %u %u shift %u, alpha op %u src %u %u %u operand %u %u %u shift %u: error %g", stage, units,
                       e.op_rgb, e.src_rgb[0], e.src_rgb[1], e.src_rgb[2], e.operand_rgb[0], e.operand_rgb[1], e.operand_rgb[2], e.shift_rgb, e.op_a, e.src_a[0], e.src_a[1],
                       e.src_a[2], e.operand_a[0], e.operand_a[1], e.operand_a[2], e.shift_a, err))
                return;
        }
    };
    auto plain = [&](uint32_t units) { // the units' constant is one (A6R5G5B5 exact)
        float cst[4] = {static_cast<float>(rnd(32)) / 31, static_cast<float>(rnd(32)) / 31, static_cast<float>(rnd(32)) / 31, static_cast<float>(rnd(64)) / 63};
        for (uint32_t u = 0; u < 2; ++u) plain_env(f->unit[u].env), memcpy(f->unit[u].env.constant, cst, sizeof(cst)), f->unit[u].flags = units >> u & 1 ? abi::kPipeEnvEnable : 0;
    };
    for (uint32_t stage = 0; stage < 2; ++stage) {
        const uint32_t units = stage ? 3 : 1 + 2 * rnd(2);
        for (uint32_t op = 0; op < 6; ++op) {
            const uint32_t n = op == 0 ? 1 : op == static_cast<uint32_t>(PipeEnvOp::kInterpolate) ? 3 : 2;
            for (uint32_t shift = 0; shift < (op == static_cast<uint32_t>(PipeEnvOp::kSubtract) ? 1u : 3u); ++shift)
                for (uint32_t i = 0; i < 1u << 4 * n; ++i) { // 2 bits of source (texture, constant, primary, previous) and operand
                    plain(units);
                    abi::PipeTexEnv& e = f->unit[stage].env;
                    e.op_rgb = op, e.shift_rgb = shift;
                    for (uint32_t k = 0; k < n; ++k) e.src_rgb[k] = i >> 4 * k & 3, e.operand_rgb[k] = i >> (4 * k + 2) & 3;
                    run(units, stage, false, 0);
                    plain(units), e.op_a = op, e.shift_a = shift, e.op_rgb = static_cast<uint32_t>(PipeEnvOp::kModulate);
                    for (uint32_t k = 0; k < n; ++k) e.src_a[k] = i >> 4 * k & 3, e.operand_a[k] = 2 + (i >> (4 * k + 2) & 1);
                    run(units, stage, false, 1);
                }
        }
        for (const Classic c : {kModulateEnv, kReplaceEnv, kDecal, kBlendEnv, kAddEnv}) {
            plain(units), classic_env(f->unit[stage].env, c, units);
            memcpy(f->unit[stage].env.constant, f->unit[1 - stage].env.constant, sizeof(f->unit[0].env.constant));
            run(units, stage, true, -1);
        }
    }
    // the texture of the other stage, dot products, subtraction with a scale and two constants are not there
    const char* why = nullptr;
    emu::Color src[2] = {random_color(), random_color()}, got;
    auto missing_one = [&](const char* name, const char* reason, auto&& set) {
        plain(3), set(f->unit[0].env, f->unit[1].env), why = nullptr;
        check(!kyro_fragment(*st, 3, src[0], src, got, why) && why && !strcmp(why, reason), "environment %s: %s", name, why ? why : "taken");
    };
    missing_one("other texture", "texture environment", [](abi::PipeTexEnv& a, abi::PipeTexEnv&) { a.src_rgb[0] = static_cast<uint32_t>(PipeEnvSrc::kTexture0) + 1; });
    missing_one("dot3", "texture environment", [](abi::PipeTexEnv& a, abi::PipeTexEnv&) { a.op_rgb = static_cast<uint32_t>(PipeEnvOp::kDot3Rgb); });
    missing_one("subtract x2", "texture environment", [](abi::PipeTexEnv& a, abi::PipeTexEnv&) { a.op_rgb = static_cast<uint32_t>(PipeEnvOp::kSubtract), a.shift_rgb = 1; });
    missing_one("two constants", "texture environment colour of each unit", [](abi::PipeTexEnv& a, abi::PipeTexEnv& b) {
        a.src_rgb[0] = b.src_rgb[0] = static_cast<uint32_t>(PipeEnvSrc::kConstant), a.constant[0] = 0, b.constant[0] = 1;
    });
    printf("%u environments, %u the combiners cannot hold, %u of them searched, %u with a combine word\n", all, missing, searched, found);
}

void setup_rig() {
    g_rig.name = "KYRO II", g_rig.dev = &g_kyro.base, g_rig.vram = &g_emu.vram, g_rig.units = 2;
    g_rig.one_env_color = true;                       // one constant colour in the state block
    g_rig.bias_below = g_rig.bias_above = 4;          // quarter levels
    g_rig.lod_clamps = g_rig.stipple4 = false;
    g_rig.level_note = "texture base level";          // levels below 8 texels or off the 128-byte grid
    g_rig.target_alpha = false;                       // what pack mode 8888 writes to alpha is not known
    g_rig.vertex_color_bits = 8;                      // colours of clipped vertices in 8 bits
    g_rig.texel_slack = 0.5f;                         // texture coordinates as 16-bit floats with 11 bits of mantissa
    g_rig.z24_tolerance = 48;                         // D28S4 truncates to 18 bits of mantissa: 32 unorm24 steps below 1, and float planes
    g_rig.color_fmts = {PipeFmt::kB8G8R8A8Unorm, PipeFmt::kB5G6R5Unorm};
    g_rig.open = [] { open_3d(); };
    g_rig.finish = [] {
        g_kyro.base.hw_wait_idle(&g_kyro.base);
        check(!g_kyro.running && !g_emu.rendering && !g_kyro.dead, "%s: render still running", g_where.c_str());
    };
    // What the card draws without notes: environments the combiners hold, one filter for both directions, biases within
    // the field, fog folded into one stage's colours, no secondary colour with two stages, no alpha test with stencil
    g_rig.scene = [](P::State& st, P::Fixed& f) {
        uint32_t unit[2], n = 0;
        for (uint32_t u = 0; u < g_rig.units; ++u)
            if (f.unit[u].flags & abi::kPipeEnvEnable) unit[n++] = u;
        K::drm_kyro_combiner c[2];
        uint32_t constant;
        const char* why;
        if (n && !K::env_combiners(f, unit, n, c, constant, why))
            for (uint32_t i = 0; i < n; ++i) {
                float keep[4];
                memcpy(keep, f.unit[unit[i]].env.constant, sizeof(keep));
                classic_env(f.unit[unit[i]].env, kModulateEnv, 0), memcpy(f.unit[unit[i]].env.constant, keep, sizeof(keep));
            }
        for (uint32_t i = 0; i < n; ++i) {
            P::Sampler& s = st.tex[1][unit[i]].samp;
            s.min = s.mag;
            for (abi::PipeWrap& w : s.wrap)
                if (w == abi::PipeWrap::kClamp && s.mag == abi::PipeFilter::kLinear) w = abi::PipeWrap::kClampToEdge;
            const bool nearest = s.mip == abi::PipeMipFilter::kNearest;
            s.lod_bias = std::clamp(s.lod_bias, nearest ? -2.25f : -1.75f, nearest ? 1.5f : 2.0f);
        }
        if (n == 2) f.fog = abi::PipeFog::kOff, f.frag_flags &= ~abi::kPipeFragColorSum;
        if (n == 1 && f.fog != abi::PipeFog::kOff) {
            K::Equation rgb;
            bool uses = false;
            const K::FogFold fold = K::env_equation(f.unit[unit[0]].env, true, 0, unit[0], rgb, uses) ? K::fog_fold(rgb) : K::kFoldNone;
            if (fold == K::kFoldNone) f.fog = abi::PipeFog::kOff;
            if (fold == K::kFoldReplace) f.frag_flags &= ~abi::kPipeFragColorSum; // the texel may reach one
        }
        if (st.ds.stencil) f.alpha_func = PipeCompare::kAlways;
    };
    // the fog folded into the vertex colours is exact with one fog factor per triangle; untextured scenes draw a third of
    // the other triangles, whose batches go to software
    g_rig.triangle = [](const P::State& st, fb::tnl::Vertex* v) {
        if (st.ff->fog == abi::PipeFog::kOff || (!fb::tnl::tex_units(st) && one_in(3))) return;
        for (int k = 1; k < 3; ++k) v[k].spec = (v[k].spec & 0xffffffu) | (v[0].spec & 0xff000000u);
        for (int k = 0; k < 3; ++k) // colour sums below one
            for (int b = 0; b < 24; b += 8) {
                const uint32_t p = v[k].argb >> b & 255, sc = v[k].spec >> b & 255;
                if (p + sc > 255) v[k].spec = (v[k].spec & ~(255u << b)) | (255 - p) << b;
            }
    };
    g_rig.counts = [] {
        char s[300];
        auto n = [](uint64_t v) { return static_cast<unsigned long>(v); };
        const K::RenderStats& r = g_kyro.rstats;
        const emu::Isp& i = g_emu.isp;
        snprintf(s, sizeof(s), "%lu renders (%lu full), %lu tiles, %lu objects (%lu quads, %lu two stages, %lu punch-through, %lu translucent, %lu offset), textures %lu linear %lu twiddled %lu mipmapped %lu DXT1, %lu loads",
                 n(r.scenes), n(r.full), n(i.tiles), n(i.objects), n(i.quads), n(i.two_stage), n(i.punch), n(i.translucent), n(i.offset), n(i.linear), n(i.twiddled), n(i.mipmapped), n(i.dxt), n(i.loaded));
        return std::string(s);
    };
}

// Drawing to a single level texture of target use and sampling it in the next draw, with no wait in between; the depth
// test of the first draw against its clear; other textures are twiddled and no target
void test_render_to_texture_kyro(uint32_t rounds) {
    g_rig.open();
    auto f = std::make_unique<P::Fixed>();
    auto target = [](uint32_t w, uint32_t h, uint32_t at) { // drawn to: linear
        P::Texture t;
        t.fmt = PipeFmt::kB8G8R8A8Unorm, t.target = PipeTexTarget::k2D, t.width = w, t.height = h, t.levels = 1, t.driver_layout = true;
        t.use = abi::kTexUseSampled | abi::kTexUseTarget, t.mem = {at, dev()->pipe_tex_size(dev(), t)};
        check(t.mem.size == uint64_t{w} * h * 4, "target texture %ux%u: %lu bytes", w, h, static_cast<unsigned long>(t.mem.size));
        return t;
    };
    const P::Texture tex[2] = {target(128, 64, g_rig.tex_at), target(64, 32, g_rig.tex_at + kTexRoom)};
    const P::Texture mipped = make_texture(PipeTexTarget::k2D, 64, 64, PipeFmt::kB8G8R8A8Unorm, 7, g_rig.tex_at + 2 * kTexRoom);
    for (uint32_t round = 0; round < rounds; ++round) {
        g_where = g_rig.name + ", render to texture " + std::to_string(round);
        g_notes.clear();
        std::unique_ptr<P::State> st(new_state(*f));
        *f = {};
        const P::Texture& t = tex[rnd(2)];
        st->ncolor = 1, st->color[0] = level_of(t, 0, 0);
        P::Texture z;
        z.fmt = rnd(2) ? PipeFmt::kZ16Unorm : PipeFmt::kZ24UnormS8Uint, z.target = PipeTexTarget::k2D;
        z.width = t.width, z.height = t.height, z.driver_layout = true, z.levels = 1;
        z.mem = {g_rig.depth_at, dev()->pipe_tex_size(dev(), z)}, st->zs = level_of(z, 0, 0);
        check(z.mem.size, "depth texture");
        P::Clear c;
        c.mask = abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearNoMasks, c.depth = 0.5f;
        uint32_t want[2];
        for (uint32_t i = 0; i < 2; ++i) {
            const uint32_t bits = 1 + rnd(7);
            float o[4];
            for (int k = 0; k < 4; ++k) o[k] = static_cast<float>(k == 3 ? 1 : bits >> k & 1);
            want[i] = argb(o);
            if (!i) memcpy(c.color, o, sizeof(o));
        }
        const bool ok = dev()->pipe_clear(dev(), *st, c);
        std::vector<float> data;
        const float w = static_cast<float>(t.width), h = static_cast<float>(t.height);
        quad(data, 0, 0, w / 2, h, 0.25f, want[1], nullptr), quad(data, 0, w / 2, w, h, 0.75f, want[1], nullptr);
        st->ds.depth_test = st->ds.depth_write = true, st->ds.depth_func = PipeCompare::kLess;
        fb::tnl::Batch b;
        b.data = data.data(), b.verts = 12, b.stride = 6;
        bool drawn = dev()->draw_tris(dev(), *st, b);
        if (round == 0) { // a texture without target use is twiddled: the draw goes back to the caller
            P::State m = *st;
            m.color[0] = level_of(mipped, 0, 0), m.zs = {}, m.ds = {};
            check(!dev()->draw_tris(dev(), m, b) && dev()->pipe_reason, "%s: target in a twiddled texture declined", g_where.c_str());
        }
        st->color[0] = window(PipeFmt::kB8G8R8A8Unorm, kColorAt), st->zs = {}, st->ds = {};
        f->unit[0].flags = abi::kPipeEnvEnable;
        plain_env(f->unit[0].env), f->unit[0].env.op_rgb = f->unit[0].env.op_a = static_cast<uint32_t>(PipeEnvOp::kReplace);
        P::TexBinding& tb = st->tex[1][0];
        tb.tex = t, tb.samp.mip = abi::PipeMipFilter::kNone, tb.samp.mag = tb.samp.min = abi::PipeFilter::kNearest;
        float tc[4][3] = {};
        corners(t, 0, 0, tc);
        std::vector<float> show;
        quad(show, 1, 0, w, h, 0, ~0u, tc);
        b.data = show.data(), b.verts = 6, b.stride = 10, b.units = 1;
        drawn &= dev()->draw_tris(dev(), *st, b);
        g_rig.finish();
        const std::vector<uint32_t> px = pixels(st->color[0], true);
        uint32_t bad = 0;
        for (uint32_t y = 0; y < static_cast<uint32_t>(h); ++y)
            for (uint32_t x = 0; x < static_cast<uint32_t>(w); ++x) bad += ((px[y * kW + x] ^ want[x < static_cast<uint32_t>(w) / 2]) & 0xffffffu) != 0;
        check(ok && drawn && !bad && g_notes.empty(), "%s: %u wrong pixels", g_where.c_str(), bad);
    }
}

// More triangles than the parameter block holds: the scene renders when full and the next one loads colour, depth and
// stencil; layers of quads, each in front of the one before, the last one shows
// cell: small quads in few layers, or 0: quads over the whole window in many layers (long tile lists)
void test_full_scene(uint32_t vram, uint32_t cell) {
    open_3d(vram);
    g_where = "full parameter block, " + std::to_string(vram >> 20) + " MiB, cells of " + std::to_string(cell);
    auto f = std::make_unique<P::Fixed>();
    std::unique_ptr<P::State> st(new_state(*f));
    st->ncolor = 1, st->color[0] = window(PipeFmt::kB8G8R8A8Unorm, kColorAt), st->zs = window(PipeFmt::kZ24UnormS8Uint, kDepthAt);
    P::Clear c;
    c.mask = abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearStencil | abi::kPipeClearNoMasks, c.depth = 1;
    bool ok = dev()->pipe_clear(dev(), *st, c);
    st->ds.depth_test = st->ds.depth_write = true, st->ds.depth_func = PipeCompare::kLess;
    st->ds.stencil = true, st->ds.front.func = PipeCompare::kAlways, st->ds.front.zpass = abi::PipeStencilOp::kIncrSat, st->ds.front.writemask = 15;
    st->ds.back = st->ds.front;
    const uint32_t kCell = cell ? cell : kW, kLayers = cell ? 24 : 4000;
    auto color = [](uint32_t layer, uint32_t x, uint32_t y) { return 0xff000000u | (layer * 10u & 255) << 16 | (x * 7u & 255) << 8 | (y * 5u & 255); };
    std::vector<float> data;
    for (uint32_t layer = 0; layer < kLayers; ++layer) {
        data.clear();
        const float z = 0.9f - static_cast<float>(layer) * (0.72f / static_cast<float>(kLayers));
        for (uint32_t y = 0; y < kH; y += kCell)
            for (uint32_t x = 0; x < kW; x += kCell)
                for (const int k : {0, 1, 2, 2, 1, 3}) { // the back layers drawn the other way round
                    const fb::tnl::Vertex v = {static_cast<float>(x + (k & 1 ? kCell : 0)), static_cast<float>(y + (k >> 1 ? kCell : 0)), layer & 1 ? z : z, 1.0f, color(layer, x, y), 0xff000000u};
                    const float* p = reinterpret_cast<const float*>(&v);
                    data.insert(data.end(), p, p + 6);
                }
        fb::tnl::Batch b;
        b.data = data.data(), b.verts = static_cast<uint32_t>(data.size() / 6), b.stride = 6;
        ok &= dev()->draw_tris(dev(), *st, b);
    }
    g_rig.finish();
    const std::vector<uint32_t> px = pixels(st->color[0], true), zs = pixels(st->zs, true);
    uint32_t bad = 0, zbad = 0;
    for (uint32_t i = 0; i < kW * kH; ++i) {
        bad += (px[i] & 0xffffffu) != (color(kLayers - 1, i % kW / kCell * kCell, i / kW / kCell * kCell) & 0xffffffu);
        zbad += zs[i] >> 24 != 15; // every layer passed: the increments stop at the top of four bits
    }
    check(ok && !bad && !zbad && g_kyro.rstats.full > 0 && g_notes.empty(), "%s: %u wrong pixels, %u wrong stencil values, %lu full scenes", g_where.c_str(), bad, zbad,
          static_cast<unsigned long>(g_kyro.rstats.full));
}

// A target wider and higher than the 1024 texels of a background: one load background per block, the rest kept
void test_big_target() {
    open_3d();
    g_where = "1600x1200 target";
    constexpr uint32_t kBw = 1600, kBh = 1200, kAt = 4u << 20;
    for (uint32_t i = 0; i < kBw * kBh; ++i) {
        const uint32_t v = 0xff000000u | (i * 2654435761u >> 8);
        memcpy(&g_emu.vram[kAt + size_t{i} * 4], &v, 4);
    }
    const std::vector<uint8_t> before(g_emu.vram.begin() + kAt, g_emu.vram.begin() + kAt + size_t{kBw} * kBh * 4);
    auto f = std::make_unique<P::Fixed>();
    std::unique_ptr<P::State> st(new_state(*f));
    P::Surface s;
    s.fmt = PipeFmt::kB8G8R8A8Unorm, s.width = s.tex_width = kBw, s.height = s.tex_height = kBh, s.pitch = kBw * 4, s.mem = {kAt, uint64_t{kBw} * kBh * 4};
    st->ncolor = 1, st->color[0] = s;
    std::vector<float> data;
    quad(data, 0, 1000, 1100, 1100, 0.5f, 0xff00ff00u, nullptr); // across the blocks' edge at x = 1024
    fb::tnl::Batch b;
    b.data = data.data(), b.verts = 6, b.stride = 6;
    const bool ok = dev()->draw_tris(dev(), *st, b);
    g_rig.finish();
    uint32_t bad = 0;
    for (uint32_t y = 0; y < kBh; ++y)
        for (uint32_t x = 0; x < kBw; ++x) {
            uint32_t v, old;
            memcpy(&v, &g_emu.vram[kAt + (size_t{y} * kBw + x) * 4], 4), memcpy(&old, &before[(size_t{y} * kBw + x) * 4], 4);
            bad += (v & 0xffffffu) != ((x >= 1000 && x < 1100 && y < 1100 ? 0xff00ff00u : old) & 0xffffffu);
        }
    check(ok && !bad && g_emu.isp.loaded > 0, "%s: %u wrong pixels", g_where.c_str(), bad);
}

// Texture coordinates far from zero, a CPU write after a draw that samples, a colour clear after a depth write
void test_order() {
    open_3d();
    auto f = std::make_unique<P::Fixed>();
    std::unique_ptr<P::State> st(new_state(*f));
    st->ncolor = 1, st->color[0] = window(PipeFmt::kB8G8R8A8Unorm, kColorAt), st->zs = window(PipeFmt::kZ24UnormS8Uint, kDepthAt);
    const P::Texture tex = make_texture(PipeTexTarget::k2D, 32, 32, PipeFmt::kB8G8R8A8Unorm, 1, kTexAt);
    bool ok = true;
    auto clear = [&](uint32_t mask) {
        P::Clear c;
        c.mask = mask | abi::kPipeClearNoMasks, c.depth = 1, c.color[2] = 0.5f, c.color[3] = 1;
        ok &= dev()->pipe_clear(dev(), *st, c);
    };
    auto draw = [&](bool textured, float offset, float z, uint32_t color) {
        f->unit[0].flags = textured ? abi::kPipeEnvEnable : 0u;
        plain_env(f->unit[0].env), f->unit[0].env.op_rgb = f->unit[0].env.op_a = static_cast<uint32_t>(PipeEnvOp::kReplace);
        P::TexBinding& tb = st->tex[1][0];
        tb.tex = tex, tb.samp.mip = abi::PipeMipFilter::kNone, tb.samp.mag = tb.samp.min = abi::PipeFilter::kNearest;
        tb.samp.wrap[0] = tb.samp.wrap[1] = abi::PipeWrap::kRepeat;
        float tc[4][3] = {};
        corners(tex, 0, 0, tc);
        for (auto& c : tc) c[0] += offset, c[1] += offset;
        std::vector<float> d;
        quad(d, textured, 0, 64, 64, z, color, tc);
        fb::tnl::Batch b;
        b.data = d.data(), b.verts = 6, b.stride = textured ? 10 : 6, b.units = textured;
        ok &= dev()->draw_tris(dev(), *st, b);
    };
    auto region = [&] {
        g_rig.finish();
        const std::vector<uint32_t> px = pixels(st->color[0], true);
        std::vector<uint32_t> r;
        for (uint32_t y = 0; y < 64; ++y) r.insert(r.end(), px.begin() + y * kW, px.begin() + y * kW + 64);
        return r;
    };
    g_where = "texture coordinates far from zero";
    clear(abi::kPipeClearColor | abi::kPipeClearDepth);
    draw(true, 0, 0.5f, ~0u);
    const std::vector<uint32_t> near = region();
    clear(abi::kPipeClearColor | abi::kPipeClearDepth);
    draw(true, 4096, 0.5f, ~0u);
    check(ok && region() == near && std::count(near.begin(), near.end(), near[0]) < 64 * 64, "%s", g_where.c_str());

    g_where = "texture written after a draw that samples it";
    clear(abi::kPipeClearColor | abi::kPipeClearDepth);
    draw(true, 0, 0.5f, ~0u);
    const std::vector<uint8_t> white(32 * 32 * 4, 0xff);
    ok &= dev()->pipe_tex_write(dev(), tex, 0, 0, 0, 0, 32, 32, white.data());
    check(ok && region() == near, "%s", g_where.c_str());

    g_where = "colour clear after a depth write";
    st->ds.depth_test = st->ds.depth_write = true, st->ds.depth_func = PipeCompare::kLess;
    clear(abi::kPipeClearColor | abi::kPipeClearDepth);
    draw(false, 0, 0.3f, 0xffff0000u);
    clear(abi::kPipeClearColor);
    draw(false, 0, 0.6f, 0xff00ff00u);
    const std::vector<uint32_t> hidden = region();
    check(ok && std::count(hidden.begin(), hidden.end(), 0xff000080u) == 64 * 64, "%s: %08x", g_where.c_str(), hidden[0]);
}

// A texture coordinate 0.8 of a 16-bit code above a code (kyro_uv_half truncates): nearest texels along a row, the
// vertex placed so the pixel centres sit 0.1 texel into theirs; truncated, they fall 0.1 texel into the one before
void test_uv_round() {
    open_3d();
    g_where = "texture coordinates rounded to 16 bits";
    constexpr uint32_t kTw = 512, kTh = 8, kRow = 20;
    auto f = std::make_unique<P::Fixed>();
    std::unique_ptr<P::State> st(new_state(*f));
    st->ncolor = 1, st->color[0] = window(PipeFmt::kB8G8R8A8Unorm, kColorAt);
    const P::Texture tex = make_texture(PipeTexTarget::k2D, kTw, kTh, PipeFmt::kB8G8R8A8Unorm, 1, kTexAt);
    auto texel = [](uint32_t i) { return 0xff000000u | ((i * 37u) & 255) << 16 | ((i * 91u) & 255) << 8 | (i & 255); };
    std::vector<uint32_t> px(kTw * kTh);
    for (uint32_t i = 0; i < px.size(); ++i) px[i] = texel(i % kTw);
    bool ok = dev()->pipe_tex_write(dev(), tex, 0, 0, 0, 0, kTw, kTh, px.data());
    f->unit[0].flags = abi::kPipeEnvEnable;
    plain_env(f->unit[0].env), f->unit[0].env.op_rgb = f->unit[0].env.op_a = static_cast<uint32_t>(PipeEnvOp::kReplace);
    P::TexBinding& tb = st->tex[1][0];
    tb.tex = tex, tb.samp.mip = abi::PipeMipFilter::kNone, tb.samp.mag = tb.samp.min = abi::PipeFilter::kNearest;
    tb.samp.wrap[0] = tb.samp.wrap[1] = abi::PipeWrap::kRepeat;
    const float x0 = 10.6f, x1 = x0 + 256, u0 = 2048.8f / 2048, u1 = u0 + 0.5f, v = 0.5f / kTh;
    std::vector<float> d;
    for (const int k : {0, 1, 2, 2, 1, 3}) {
        const fb::tnl::Vertex vx = {k & 1 ? x1 : x0, static_cast<float>(kRow + (k >> 1 ? 4 : 0)), 0.5f, 1.0f, ~0u, 0xff000000u};
        const size_t at = d.size();
        d.resize(at + 10), memcpy(&d[at], &vx, sizeof(vx));
        d[at + 6] = k & 1 ? u1 : u0, d[at + 7] = v, d[at + 8] = 0, d[at + 9] = 1;
    }
    fb::tnl::Batch b;
    b.data = d.data(), b.verts = 6, b.stride = 10, b.units = 1;
    ok &= dev()->draw_tris(dev(), *st, b);
    g_rig.finish();
    const std::vector<uint32_t> out = pixels(st->color[0], true);
    uint32_t bad = 0;
    for (uint32_t x = 11; x < 266; ++x) {
        const double u = u0 + (x + 0.5 - static_cast<double>(x0)) / 512;
        bad += ((out[(kRow + 1) * kW + x] ^ texel(static_cast<uint32_t>(std::floor(u * kTw)) % kTw)) & 0xffffffu) != 0;
    }
    check(ok && !bad, "%s: %u wrong pixels", g_where.c_str(), bad);
}

// The synthetic PMX2 images link, boot both threads and render through BG3D packets; broken images leave the direct start
void test_firmware() {
    g_where = "firmware";
    open_3d();
    const char* why = nullptr;
    check(start_firmware(nullptr, &why) && g_kyro.uc.on && g_emu.pcore.booted, "%s: started (%s)", g_where.c_str(), why ? why : "");
    check(g_kyro.uc.event_mask == ~0x800u && g_emu.pcore.event_mask == ~0x800u && g_emu.pcore.comif_calls == 1 && g_emu.pcore.dumps == 1,
          "%s: event mask %x", g_where.c_str(), g_kyro.uc.event_mask);
    check(g_kyro.uc.bg3d_api[0] && g_kyro.uc.rt3d_api[3] && g_kyro.uc.t0_entry >= kFbPhys + K::kUcodeBase, "%s: entry points", g_where.c_str());
    auto f = std::make_unique<P::Fixed>();
    std::unique_ptr<P::State> st(new_state(*f));
    st->ncolor = 1, st->color[0] = window(PipeFmt::kB8G8R8A8Unorm, kColorAt);
    std::vector<float> data;
    quad(data, 0, 0, 64, 64, 0.5f, 0xff336699u, nullptr);
    fb::tnl::Batch b;
    b.data = data.data(), b.verts = 6, b.stride = 6;
    for (uint32_t i = 0; i < 3; ++i) check(dev()->draw_tris(dev(), *st, b), "%s: draw %u", g_where.c_str(), i), dev()->hw_flush(dev());
    g_rig.finish();
    const std::vector<uint32_t> px = pixels(st->color[0], true);
    check(g_emu.pcore.renders == 3 && g_emu.isp.renders == 3 && (px[10 * kW + 10] & 0xffffff) == 0x336699 && !g_kyro.rstats.timeouts,
          "%s: %lu BG3D renders, pixel %08x", g_where.c_str(), static_cast<unsigned long>(g_emu.pcore.renders), px[10 * kW + 10]);
    check(dev()->hw_set(dev(), "ccb", 3, 0) && !g_kyro.uc.on && g_emu.vram[K::kUcodeBase] == 0, "%s: stopped", g_where.c_str());
    const bool again = dev()->draw_tris(dev(), *st, b);
    g_rig.finish();
    check(again && g_emu.isp.renders == 4 && g_emu.pcore.renders == 3, "%s: direct start again", g_where.c_str());

    std::vector<std::vector<uint8_t>> good;
    for (const pmx2::Image& i : pmx2::images()) good.push_back(i.bytes());
    auto refused = [&](const char* name, auto&& change) {
        open_3d();
        std::vector<std::vector<uint8_t>> bad = good;
        std::vector<pmx2::Image> img = pmx2::images();
        change(bad, img);
        const bool ok = start_firmware(&bad);
        check(!ok && !g_kyro.uc.on && g_emu.vram[K::kUcodeBase + 4] == 0 && !g_emu.pcore.booted, "%s: %s refused", g_where.c_str(), name);
    };
    refused("images out of order", [](auto& b, auto&) { std::swap(b[0], b[1]); });
    refused("a truncated image", [](auto& b, auto&) { b[2].resize(b[2].size() - 4); });
    refused("a trailing word", [](auto& b, auto&) { b[3].push_back(0), b[3].push_back(0), b[3].push_back(0), b[3].push_back(0); });
    refused("an import without its export", [](auto& b, auto& i) { i[0].exports.pop_back(), b[0] = i[0].bytes(); });
    refused("a register import without its export", [](auto& b, auto& i) { i[0].regexp.clear(), b[0] = i[0].bytes(); });
    refused("a section kind 4", [](auto& b, auto& i) { i[2].sec[0].kind = 4, b[2] = i[2].bytes(); });
    refused("an RT3D of three entries", [](auto& b, auto& i) { i[2].apis.pop_back(), b[2] = i[2].bytes(); });
    refused("a pool beyond the heaps", [](auto& b, auto& i) { i[3].sec[0].pool = 4, b[3] = i[3].bytes(); });
    refused("more registers than a bank holds", [](auto& b, auto& i) { i[0].banks[0].shared = 30, b[0] = i[0].bytes(); });
    refused("a fixup outside its section", [](auto& b, auto& i) { i[1].fixgroups[0].fix[0].dword = 1000, b[1] = i[1].bytes(); });
}

// Clears of a depth buffer without a colour target: the CPU writes D28S4 within the scissor and masks
void test_zs_alone() {
    open_3d();
    g_where = "depth buffer alone";
    constexpr uint32_t kZw = 100, kZh = 60, kAt = 6u << 20;
    auto f = std::make_unique<P::Fixed>();
    std::unique_ptr<P::State> st(new_state(*f));
    P::Surface z;
    z.fmt = PipeFmt::kZ24UnormS8Uint, z.width = kZw, z.height = kZh, z.driver_zs = true;
    z.mem = {kAt, dev()->pipe_zs_size(dev(), z.fmt, kZw, kZh, 1)};
    st->ncolor = 0, st->zs = z;
    P::Clear c;
    c.mask = abi::kPipeClearDepth | abi::kPipeClearStencil | abi::kPipeClearNoMasks, c.depth = 0.75f, c.stencil = 3;
    bool ok = dev()->pipe_clear(dev(), *st, c);
    st->scissor_en = true, st->scissor = {10, 20, 30, 5};
    st->ds.depth_write = false, st->ds.front.writemask = 0x5;
    c.mask = abi::kPipeClearDepth | abi::kPipeClearStencil, c.depth = 0.25f, c.stencil = 0xa;
    ok &= dev()->pipe_clear(dev(), *st, c);
    g_rig.finish();
    const uint32_t pitch = K::zs_pitch(kZw) / 4, outer = K::kyro_depth_pack(std::bit_cast<uint32_t>(0.75f), 3);
    const uint32_t inner = K::kyro_depth_pack(std::bit_cast<uint32_t>(0.75f), (3 & ~5u) | (0xa & 5u));
    uint32_t bad = 0;
    for (uint32_t y = 0; y < kZh; ++y)
        for (uint32_t x = 0; x < kZw; ++x) {
            uint32_t v;
            memcpy(&v, &g_emu.vram[kAt + (size_t{y} * pitch + x) * 4], 4);
            bad += v != (x >= 10 && x < 40 && y >= 20 && y < 25 ? inner : outer);
        }
    check(ok && !bad, "%s: %u wrong words", g_where.c_str(), bad);
}

// Quads over a 1600x1200 target, 3750 tiles each: one triangle's list entries outgrow the merge window's slack
void test_full_big() {
    open_3d();
    g_where = "full parameter block, 1600x1200";
    constexpr uint32_t kBw = 1600, kBh = 1200, kAt = 4u << 20, kQuads = 100;
    auto f = std::make_unique<P::Fixed>();
    std::unique_ptr<P::State> st(new_state(*f));
    P::Surface s;
    s.fmt = PipeFmt::kB8G8R8A8Unorm, s.width = s.tex_width = kBw, s.height = s.tex_height = kBh, s.pitch = kBw * 4, s.mem = {kAt, uint64_t{kBw} * kBh * 4};
    st->ncolor = 1, st->color[0] = s;
    bool ok = true;
    const uint64_t full = g_kyro.rstats.full;
    for (uint32_t i = 0; i < kQuads; ++i) {
        std::vector<float> data;
        quad(data, 0, 0, kBw, kBh, 0.5f, 0xff000000u | i * 0x020301u, nullptr);
        fb::tnl::Batch b;
        b.data = data.data(), b.verts = 6, b.stride = 6;
        ok &= dev()->draw_tris(dev(), *st, b);
    }
    g_rig.finish();
    uint32_t bad = 0;
    for (uint32_t i = 0; i < kBw * kBh; ++i) {
        uint32_t v;
        memcpy(&v, &g_emu.vram[kAt + size_t{i} * 4], 4);
        bad += (v & 0xffffffu) != ((kQuads - 1) * 0x020301u & 0xffffffu);
    }
    check(ok && !bad && g_kyro.rstats.full > full, "%s: %u wrong pixels, %lu full scenes", g_where.c_str(), bad, static_cast<unsigned long>(g_kyro.rstats.full - full));
}

// What the hardware has not is named
void test_notes() {
    open_3d();
    const P::Texture tex = make_texture(PipeTexTarget::k2D, 32, 32, PipeFmt::kB8G8R8A8Unorm, 6, kTexAt);
    auto run = [&](const char* name, bool t, auto&& set) { expect_note(name, t ? &tex : nullptr, [] { return g_kyro.rstats.input; }, set); };
    run("blend equation", false, [](P::State& s, P::Fixed&) { s.blend[0].eq_rgb = s.blend[0].eq_a = abi::PipeBlendEq::kSubtract; });
    run("blend factor", false, [](P::State& s, P::Fixed&) { s.blend[0].src_rgb = s.blend[0].src_a = abi::PipeBlendFactor::kConstColor; });
    run("polygon stipple", false, [](P::State& s, P::Fixed&) { s.rs.flags |= abi::kPipeRsPolyStipple; });
    run("logic operation", false, [](P::State& s, P::Fixed&) { s.blend[0].logic = true, s.blend[0].logic_op = abi::PipeLogicOp::kXor; });
    run("two-sided stencil", false, [](P::State& s, P::Fixed&) { s.ds.stencil = true, s.ds.back.func = PipeCompare::kLess; });
    run("alpha test with stencil", false, [](P::State& s, P::Fixed& f) { s.ds.stencil = true, f.alpha_func = PipeCompare::kGreater; });
    run("texture filter of each direction", true, [](P::State& s, P::Fixed&) {
        s.tex[1][0].samp.min = abi::PipeFilter::kLinear, s.tex[1][0].samp.mag = abi::PipeFilter::kNearest, s.tex[1][0].samp.max_lod = 10;
    });
    run("texture border", true, [](P::State& s, P::Fixed&) { s.tex[1][0].samp.wrap[0] = abi::PipeWrap::kClampToBorder; });
    run("texture environment", true, [](P::State&, P::Fixed& f) { f.unit[0].env.op_rgb = static_cast<uint32_t>(PipeEnvOp::kDot3Rgb); });
    run("level of detail bias", true, [](P::State& s, P::Fixed&) {
        s.tex[1][0].samp.mip = abi::PipeMipFilter::kLinear, s.tex[1][0].samp.lod_bias = 5, s.tex[1][0].samp.max_lod = 10;
    });
    run("fog of this texture environment", true, [](P::State&, P::Fixed& f) { f.fog = abi::PipeFog::kLinear, f.unit[0].env.op_rgb = static_cast<uint32_t>(PipeEnvOp::kAdd); });
    run("fog of this texture environment", true, [](P::State&, P::Fixed& f) { // the primary colour squared: no scale folds into it
        f.fog = abi::PipeFog::kLinear, f.unit[0].env.op_rgb = static_cast<uint32_t>(PipeEnvOp::kModulate);
        f.unit[0].env.src_rgb[0] = f.unit[0].env.src_rgb[1] = static_cast<uint32_t>(abi::PipeEnvSrc::kPrimary);
        f.unit[0].env.operand_rgb[0] = f.unit[0].env.operand_rgb[1] = static_cast<uint32_t>(abi::PipeEnvOperand::kColor);
    });
    for (const PipeEnvOp op : {PipeEnvOp::kReplace, PipeEnvOp::kModulate}) // scaled: GL fogs the clamped result
        run("fog of this texture environment", true, [op](P::State&, P::Fixed& f) {
            f.fog = abi::PipeFog::kLinear, f.unit[0].env.op_rgb = static_cast<uint32_t>(op), f.unit[0].env.shift_rgb = 1;
            f.unit[0].env.src_rgb[0] = static_cast<uint32_t>(abi::PipeEnvSrc::kTexture), f.unit[0].env.src_rgb[1] = static_cast<uint32_t>(abi::PipeEnvSrc::kPrimary);
            f.unit[0].env.operand_rgb[0] = f.unit[0].env.operand_rgb[1] = static_cast<uint32_t>(abi::PipeEnvOperand::kColor);
        });
}

// PMX2 2D CCB blitter (pbPMX22DCode api[0] fill + api[1] blit): multi-bpp, independent pitches, overlap refusal, 3D sync
void test_2d() {
    open_3d();
    g_where = "PMX2 2D blitter";
    fb::FbDev* b = dev();

    // Without 2D firmware, 2D hooks cleanly decline without modifying VRAM
    constexpr uint32_t kSurfA = 4u << 20, kSurfB = 5u << 20;
    std::memset(&g_emu.vram[kSurfA], 0x5A, 65536);
    check(!b->hw_2d_accel && !b->hw_fill_area(b, {kSurfA, 256, 0, 0}, 16, 16, 4, 0x11223344u),
          "%s: fill refused without 2D firmware", g_where.c_str());
    check(!b->hw_copy_area(b, {kSurfB, 256, 0, 0}, {kSurfA, 256, 0, 0}, 16, 16, 4),
          "%s: copy refused without 2D firmware", g_where.c_str());
    check(g_emu.vram[kSurfA] == 0x5A, "%s: VRAM untouched on decline", g_where.c_str());

    // Boot PMX2 with VSYNC + pmx22dpc
    std::vector<std::vector<uint8_t>> base_bytes;
    for (const pmx2::Image& i : pmx2::images()) base_bytes.push_back(i.bytes());
    auto [vs_img, d2_img] = pmx2::images_2d();
    std::vector<uint8_t> vs_bytes = vs_img.bytes(), d2_bytes = d2_img.bytes();
    K::UcFile f[K::kUcFiles] = {};
    for (uint32_t i = 0; i < K::kUcFiles; ++i) f[i] = {base_bytes[i].data(), base_bytes[i].size()};
    K::UcFile vs_f{vs_bytes.data(), vs_bytes.size()}, d2_f{d2_bytes.data(), d2_bytes.size()};
    const char* why = nullptr;
    check(K::ucode_start_with_2d(&g_kyro, f, &vs_f, &d2_f, why) && g_kyro.uc.d2_on && b->hw_2d_accel,
          "%s: 2D firmware started (%s)", g_where.c_str(), why ? why : "");

    // Test 1, 2, 3, and 4 bytes per pixel solid fills + copies with independent pitches
    for (uint32_t bpp : {1u, 2u, 3u, 4u}) {
        const uint32_t sw = 64, sh = 48, spitch = sw * bpp;
        const uint32_t dw = 80, dh = 48, dpitch = dw * bpp;
        std::vector<uint8_t> ref_a(sh * spitch, 0x33u), ref_b(dh * dpitch, 0x77u);
        std::memcpy(&g_emu.vram[kSurfA], ref_a.data(), ref_a.size());
        std::memcpy(&g_emu.vram[kSurfB], ref_b.data(), ref_b.size());

        const uint32_t col = 0xCAFE1234u;
        check(b->hw_fill_area(b, {kSurfA, spitch, 8, 5}, 24, 17, bpp, col),
              "%s: fill %uBpp", g_where.c_str(), bpp);
        for (uint32_t y = 5; y < 22; ++y)
            for (uint32_t x = 8; x < 32; ++x)
                for (uint32_t k = 0; k < bpp; ++k) ref_a[y * spitch + x * bpp + k] = static_cast<uint8_t>(col >> (8u * k));
        check(!std::memcmp(&g_emu.vram[kSurfA], ref_a.data(), ref_a.size()),
              "%s: fill %uBpp pixels match", g_where.c_str(), bpp);

        check(b->hw_copy_area(b, {kSurfB, dpitch, 12, 7}, {kSurfA, spitch, 4, 3}, 30, 20, bpp),
              "%s: copy %uBpp", g_where.c_str(), bpp);
        for (uint32_t y = 0; y < 20; ++y)
            std::memcpy(&ref_b[(7 + y) * dpitch + 12 * bpp], &ref_a[(3 + y) * spitch + 4 * bpp], 30 * bpp);
        check(!std::memcmp(&g_emu.vram[kSurfB], ref_b.data(), ref_b.size()),
              "%s: copy %uBpp pixels match", g_where.c_str(), bpp);
    }

    // Same-surface non-overlapping copy succeeds; overlapping copy is cleanly refused
    const uint32_t pitch4 = 64 * 4;
    std::memset(&g_emu.vram[kSurfA], 0, 32 * pitch4);
    check(b->hw_fill_area(b, {kSurfA, pitch4, 0, 0}, 16, 16, 4, 0x11223344u), "%s: prep rect", g_where.c_str());
    check(b->hw_copy_area(b, {kSurfA, pitch4, 24, 0}, {kSurfA, pitch4, 0, 0}, 16, 16, 4),
          "%s: same-surface disjoint copy accepted", g_where.c_str());
    uint32_t px = 0;
    std::memcpy(&px, &g_emu.vram[kSurfA + 24 * 4], 4);
    check(px == 0x11223344u, "%s: same-surface disjoint copy pixel 0x%08x", g_where.c_str(), px);
    check(!b->hw_copy_area(b, {kSurfA, pitch4, 8, 8}, {kSurfA, pitch4, 0, 0}, 16, 16, 4),
          "%s: overlapping copy refused", g_where.c_str());

    // Screen-pitch wrappers hw_fill_rect and hw_blit_2d
    b->bpp = 32;
    check(b->hw_fill_rect(b, kSurfA, 64, 2, 2, 10, 10, 0x00AABBCCu), "%s: hw_fill_rect", g_where.c_str());
    check(b->hw_blit_2d(b, kSurfB, kSurfA, 64, 4, 4, 2, 2, 10, 10), "%s: hw_blit_2d", g_where.c_str());
    std::memcpy(&px, &g_emu.vram[kSurfB + (4 * 64 + 4) * 4], 4);
    check(px == 0x00AABBCCu, "%s: hw_blit_2d pixel 0x%08x", g_where.c_str(), px);

    // Invalid parameters cleanly refused
    check(!b->hw_fill_area(b, {kSurfA, 65, 0, 0}, 4, 4, 4, 0u), "%s: unaligned pitch refused", g_where.c_str());
    check(!b->hw_fill_area(b, {kSurfA, 64, 0, 0}, 4, 4, 5, 0u), "%s: 5bpp refused", g_where.c_str());
    check(!b->hw_fill_area(b, {kSurfA, 64, 14, 0}, 4, 4, 4, 0u), "%s: x+w > stride refused", g_where.c_str());

    // 3D -> 2D sync: an open 3D clear is flushed before the 2D fill runs
    auto ff = std::make_unique<P::Fixed>();
    std::unique_ptr<P::State> st(new_state(*ff));
    P::Surface surf;
    surf.fmt = PipeFmt::kB8G8R8A8Unorm, surf.width = surf.tex_width = 64, surf.height = surf.tex_height = 64;
    surf.pitch = 64 * 4, surf.mem = {kSurfA, 64 * 64 * 4};
    st->ncolor = 1, st->color[0] = surf;
    P::Clear cl;
    cl.mask = abi::kPipeClearColor | abi::kPipeClearNoMasks, cl.color[0] = 0.0f, cl.color[1] = 1.0f, cl.color[2] = 0.0f, cl.color[3] = 1.0f;
    const uint64_t renders_before = g_emu.pcore.renders;
    check(b->pipe_clear(b, *st, cl), "%s: queue 3D clear", g_where.c_str());
    check(b->hw_fill_area(b, {kSurfA, 64 * 4, 16, 16}, 8, 8, 4, 0xFF0000FFu), "%s: 2D fill after 3D clear", g_where.c_str());
    check(g_emu.pcore.renders == renders_before + 1, "%s: 3D scene flushed before 2D op", g_where.c_str());
    uint32_t bg_px = 0, fg_px = 0;
    std::memcpy(&bg_px, &g_emu.vram[kSurfA + (4 * 64 + 4) * 4], 4);
    std::memcpy(&fg_px, &g_emu.vram[kSurfA + (18 * 64 + 18) * 4], 4);
    check((bg_px & 0xffffffu) == 0x00ff00u && fg_px == 0xFF0000FFu,
          "%s: 3D bg=0x%08x 2D fg=0x%08x", g_where.c_str(), bg_px, fg_px);
    check(g_emu.pcore.d2_fills == 7 && g_emu.pcore.d2_blits == 6 && g_kyro.uc.d2_fills == 7 && g_kyro.uc.d2_blits == 6,
          "%s: counters fills=%lu blits=%lu", g_where.c_str(), static_cast<unsigned long>(g_emu.pcore.d2_fills),
          static_cast<unsigned long>(g_emu.pcore.d2_blits));

    K::ucode_stop(&g_kyro);
    check(!b->hw_2d_accel && !g_kyro.uc.d2_on, "%s: stopped cleanly", g_where.c_str());
}

} // namespace

int main(int argc, char** argv) {
    g_mem = reinterpret_cast<uint8_t*>(g_vram.data()), g_mem_size = g_vram.size() * sizeof(g_vram[0]);
    const uint32_t rounds = argc > 1 ? static_cast<uint32_t>(atoi(argv[1])) : 300;
    g_seed = argc > 2 ? strtoull(argv[2], nullptr, 0) : 1;
    const std::string only = argc > 3 ? argv[3] : "";
    auto want = [&](const char* name) { return only.empty() || only == name; };
    if (want("pll")) test_pll();
    if (want("init")) test_init();
    if (want("display")) test_display();
    if (want("dvi")) test_dvi();
    if (want("cursor")) test_cursor();
    if (want("scanout")) test_scanout_dpms();
    setup_rig();
    if (want("env")) test_env_kyro(20);
    if (want("notes")) test_notes();
    if (want("upload")) test_upload();
    if (want("levels")) test_levels();
    if (want("rtt")) test_render_to_texture_kyro(rounds / 10 + 1);
    if (want("maxlod")) test_max_lod();
    if (want("full"))
        for (const uint32_t cell : {8u, 0u}) test_full_scene(16u << 20, cell), test_full_scene(32u << 20, cell);
    if (want("big")) test_big_target(), test_full_big();
    if (want("zs")) test_zs_alone();
    if (want("order")) test_order();
    if (want("uv")) test_uv_round();
    if (want("pictures")) test_pictures(rounds);
    if (want("firmware")) test_firmware();
    if (want("2d")) test_2d();
    if (want("ccb")) { // the picture, order and full-block tests again, each scene through the BG3D firmware
        g_ccb = true;
        test_order(), test_full_scene(16u << 20, 0), test_render_to_texture_kyro(rounds / 20 + 1), test_pictures(rounds / 4 + 1);
        check(g_emu.pcore.renders && g_emu.pcore.renders == g_emu.isp.renders, "ccb: %lu of %lu renders through BG3D",
              static_cast<unsigned long>(g_emu.pcore.renders), static_cast<unsigned long>(g_emu.isp.renders));
        g_ccb = false;
    }
    printf("KYRO TEST %s (%d checks, %d failed)\n", g_fail ? "FAIL" : "PASS", g_pass + g_fail, g_fail);
    fflush(stdout);
    _Exit(g_fail ? 1 : 0);
}
