// LVDS panel of the GMA 500: video BIOS table, PLL, and the order of a mode set on a model of the display block
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/intel-poulsbo/gtt.h"
#include "drivers/intel-poulsbo/panel.h"
#include "gpu/drivers/nvidia-tegra/test/host_alloc.h"
#include "tests/host/edid_build.h"

#include <cstdio>
#include <cstdlib>
#include <map>
#include <random>


namespace {
using namespace fb::intel_disp;
using namespace fb::poulsbo;
using Timing = fb::modes::ModeTiming;

unsigned g_passed = 0, g_failed = 0;
#define CHECK(c) ((c) ? void(++g_passed) : (++g_failed, void(std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c))))

struct Model {
    std::map<uintptr_t, uint32_t> r;
    uint64_t us = 0, power_at = 0;
    unsigned pll_starts = 0, power_cycles = 0;
    bool on(uintptr_t reg) { return r[reg] >> 31; }
    uint32_t rd(uintptr_t reg) {
        if (reg == kRegPpStatus) { // the panel follows its power request after 200 ms
            if (us >= power_at) r[reg] = r[kRegPpControl] & 1u ? r[reg] | kPpStatusOn : r[reg] & ~kPpStatusOn;
        }
        if (reg == kRegPipeBConf) return r[reg] | (on(reg) ? kPipeConfState : 0u);
        return r[reg];
    }
    void wr(uintptr_t reg, uint32_t v) {
        const uint32_t old = r[reg];
        const bool pipe = on(kRegPipeBConf), lit = rd(kRegPpStatus) >> 31;
        switch (reg) {
        case kRegDpllB: case kRegFpb0: case kRegFpb1: case kRegHTotalB: case kRegHBlankB: case kRegHSyncB:
        case kRegVTotalB: case kRegVBlankB: case kRegVSyncB: case kRegLvds:
            CHECK(!pipe && !lit);
            if (reg == kRegDpllB && v >> 31 && !(old >> 31)) ++pll_starts, CHECK(on(kRegLvds) && (r[kRegLvds] >> 8 & 3) == 3);
            if ((reg == kRegFpb0 || reg == kRegLvds) && v != old) CHECK(reg == kRegFpb0 || !on(kRegDpllB));
            break;
        case kRegPfitCtrl: case kRegPipeBSrc: case kRegDspBSize: CHECK(!pipe); break;
        case kRegPipeBConf: if (v >> 31) CHECK(on(kRegDpllB)); break;
        case kRegDspBCntr: if (v >> 31) CHECK(pipe && on(kRegVgaCntrl)); break;
        case kRegPpControl:
            CHECK(v >> 16 == 0xabcd);
            if ((v ^ old) & 1u) power_at = us + 200000, power_cycles += !(v & 1u);
            if (v & 1u) CHECK(pipe && on(kRegDspBCntr));
            break;
        }
        r[reg] = v;
    }
    void delay_us(uint32_t n) { us += n; }

    // As a BIOS leaves it: the panel's own timing, or the VGA clock
    void firmware(const Timing& m, uint32_t w, uint32_t h, bool vga, bool dual, bool dither) {
        r[kRegLvds] = 0xc0000300u | (dual ? 0x3cu : 0u);
        r[kRegDpllB] = 0x80000000u | (vga ? 0u : kDpllVgaModeDis) | kDpllModeLvds | 0x40020000u;
        r[kRegPipeBConf] = 0x80000000u, r[kRegPpControl] = 1, r[kRegPpStatus] = kPpStatusOn;
        r[kRegVgaCntrl] = vga ? 0u : kVgaDispDisable;
        r[kRegHTotalB] = r[kRegHBlankB] = (m.htotal - 1u) << 16 | (m.hdisplay - 1u);
        r[kRegHSyncB] = (m.hsync_end - 1u) << 16 | (m.hsync_start - 1u);
        r[kRegVTotalB] = r[kRegVBlankB] = (m.vtotal - 1u) << 16 | (m.vdisplay - 1u);
        r[kRegVSyncB] = (m.vsync_end - 1u) << 16 | (m.vsync_start - 1u);
        r[kRegPipeBSrc] = (w - 1u) << 16 | (h - 1u);
        r[kRegPfitCtrl] = (w != m.hdisplay || h != m.vdisplay ? 0x80000660u : 0u) | (dither ? 8u : 0u);
        r[kRegDspBCntr] = vga ? 0u : 0xd9000000u;
    }
    uint32_t dot_khz() {
        const uint32_t fp = r[kRegFpb0], d = r[kRegDpllB];
        const double vco = 96000.0 * (5 * ((fp >> 8 & 63) + 2) + (fp & 63) + 2) / ((fp >> 16 & 63) + 2);
        return static_cast<uint32_t>(vco / (__builtin_ctz(d >> 16 & 0xff) + 1) / (d >> 24 & 1 ? 7 : 14));
    }
};

std::vector<uint8_t> bios(const Timing& m, unsigned type, bool dither, size_t at) {
    std::vector<uint8_t> v(at, 0x5a);
    auto u16 = [&](uint32_t x) { v.push_back(x & 0xff), v.push_back(x >> 8 & 0xff); };
    const char sig[] = "$VBT POULSBO-SCH    ", bdb[] = "BIOS_DATA_BLOCK ";
    v.insert(v.end(), sig, sig + 20);
    u16(100), u16(48), u16(0), u16(0), u16(48), u16(0);
    v.resize(at + 48);
    const size_t start = v.size();
    v.insert(v.end(), bdb, bdb + 16);
    u16(134), u16(22), u16(0);
    v.push_back(254), u16(5), v.insert(v.end(), 5, 40); // a block that looks like others inside
    v.push_back(40), u16(4), v.push_back(uint8_t(type)), v.push_back(0), v.push_back(dither ? 0x20 : 0), v.push_back(0);
    v.push_back(42), u16(16 * 74);
    const size_t data = v.size();
    v.resize(data + 16 * 74);
    if (type < 16) edid_build::put_dtd(&v[data + type * 74 + 46], m);
    v[start + 20] = (v.size() - start) & 0xff, v[start + 21] = uint8_t((v.size() - start) >> 8);
    v.resize(v.size() + 64, 0xff);
    return v;
}

bool same(const Timing& a, const Timing& b, bool clock = true) {
    return a.hdisplay == b.hdisplay && a.hsync_start == b.hsync_start && a.hsync_end == b.hsync_end && a.htotal == b.htotal &&
           a.vdisplay == b.vdisplay && a.vsync_start == b.vsync_start && a.vsync_end == b.vsync_end && a.vtotal == b.vtotal &&
           (!clock || a.clock == b.clock);
}

} // namespace

int main() {
    Timing panels[3];
    CHECK(fb::modes::mode_cvt(1280, 720, 60, true, panels[0]));  // size of the Nokia Booklet 3G
    CHECK(fb::modes::mode_cvt(1600, 768, 60, true, panels[1]));  // of the Sony VAIO P
    CHECK(fb::modes::mode_cvt(1024, 600, 60, false, panels[2]));
    std::mt19937 rnd(1);

    for (const Timing& p : panels) {
        for (unsigned type = 0; type < 17; ++type) {
            const auto rom = bios(p, type, type & 1, 100 + type * 7);
            VbtPanel v;
            const bool ok = vbt_panel(rom.data(), rom.size(), v);
            CHECK(ok == (type < 16));
            if (ok) CHECK(same(v.mode, p) && v.dither == bool(type & 1));
            for (int i = 0; i < 400; ++i) { // damaged tables, the sanitizer watches the bounds
                std::vector<uint8_t> bad(rom.begin(), rom.begin() + rnd() % (rom.size() + 1));
                for (unsigned k = rnd() % 4; k-- && !bad.empty();) bad[rnd() % bad.size()] = uint8_t(rnd());
                bad.shrink_to_fit();
                VbtPanel b;
                if (vbt_panel(bad.data(), bad.size(), b)) CHECK(panel_mode_ok(b.mode));
            }
        }
    }

    for (uint32_t khz = 25000; khz <= 224000; khz += 250) {
        for (bool dual : {false, true}) {
            PanelPll q;
            const bool in = dual ? khz >= 30000 : khz <= 112000;
            const bool ok = panel_pll(khz, dual, q);
            if (in) CHECK(ok);
            if (ok) CHECK(q.p2 == (dual ? 7u : 14u) && q.dot + khz / 50 >= khz && q.dot <= khz + khz / 50 && q.m1 > q.m2);
        }
    }

    for (const Timing& p : panels)
        for (bool dual : {false, true})
            for (bool dither : {false, true})
                for (int start = 0; start < 5; ++start) {
                    Model io;
                    Timing vga = p;
                    vga.hdisplay = 720, vga.vdisplay = 400;
                    // own size, scaled VBE mode, VGA text with the panel's timing and with its own, panel off
                    if (start == 0) io.firmware(p, p.hdisplay, p.vdisplay, false, dual, dither);
                    if (start == 1) io.firmware(p, 800, 600, false, dual, dither);
                    if (start == 2) io.firmware(p, 720, 400, true, dual, dither);
                    if (start == 3) io.firmware(vga, 720, 400, true, dual, dither);
                    if (start == 4 && dual) io.r[kRegLvds] = 0x3cu;
                    const Model before = io;
                    CHECK(panel_running(io, p) == (start < 2));
                    const uint32_t sizes[][2] = {{p.hdisplay, p.vdisplay}, {800, 600}, {640, 480}, {p.hdisplay, p.vdisplay}};
                    for (const auto& s : sizes) {
                        const uint32_t pitch = ((s[0] + 15) & ~15u) * 4;
                        CHECK(panel_set(io, p, false, s[0], s[1], pitch));
                        CHECK(same(live_timing(io, Pipe::kB), p, false) && io.on(kRegPipeBConf) && io.on(kRegDspBCntr) && io.on(kRegPpStatus));
                        CHECK(io.r[kRegPipeBSrc] == ((s[0] - 1) << 16 | (s[1] - 1)) && io.r[kRegDspBStride] == pitch);
                        const bool scale = s[0] != p.hdisplay || s[1] != p.vdisplay;
                        const uint32_t fw = io.r[kRegFwBlc3];
                        CHECK(io.r[kRegDspArb] == 0x3F3E && (fw >> 8 & 0xff) > (fw & 0xff) && (fw & 0xff) >= 100 && (fw >> 8 & 0xff) < 128);
                        CHECK(io.r[kRegPfitCtrl] == ((scale ? 0x80000660u : 0u) | (dither && start < 4 ? 8u : 0u)));
                        CHECK((io.r[kRegLvds] >> 2 & 15) == (dual ? 15u : 0u));
                    }
                    if (start < 2) {
                        CHECK(io.pll_starts == 0 && io.power_cycles == 0);
                        for (uintptr_t reg : {kRegDpllB, kRegFpb0, kRegLvds, kRegHTotalB, kRegVTotalB}) CHECK(io.r[reg] == before.r.count(reg) * (before.r.count(reg) ? before.r.at(reg) : 0));
                    } else {
                        CHECK(io.pll_starts == 1 && io.power_cycles == (start < 4 ? 1u : 0u));
                        CHECK(io.dot_khz() + p.clock / 100 >= p.clock && io.dot_khz() <= p.clock + p.clock / 100);
                    }
                    const auto regs = io.r;
                    CHECK(!panel_set(io, p, false, p.hdisplay + 1u, p.vdisplay, 8192) && !panel_set(io, p, false, 0, 0, 0));
                    CHECK(regs == io.r);
                }
    CHECK(stolen_pages(0x3f800000u, 0x3ffc0001u) == 0x7bfu && stolen_pages(0x3f800000u, 0x3ffc0000u) == 0x7bfu);
    CHECK(!stolen_pages(0, 0x3ffc0001u) && !stolen_pages(0x3f800010u, 0x3ffc0001u) && !stolen_pages(0x3ffc0000u, 0x3ffc0001u));
    CHECK(!stolen_pages(0x3f800000u, 1u) && !stolen_pages(0x10000000u, 0x3ffc0001u) && !stolen_pages(0xfffff000u, 0x3ffc0001u));
    for (int start = 0; start < 4; ++start) { // correct, empty, one repeated page, random entries
        std::vector<uint32_t> table(0x800);
        for (uint32_t i = 0; i < table.size(); ++i)
            table[i] = start == 0 ? (0x3f800000u + i * 4096u) | 1u : start == 1 ? 0u : start == 2 ? 0x3f7ff001u : uint32_t(rnd());
        const std::vector<uint32_t> was = table;
        auto rd = [&](uint32_t i) { return table[i]; };
        auto wr = [&](uint32_t i, uint32_t v) { table[i] = v; };
        const uint32_t fixed = map_stolen(rd, wr, 0x3f800000u, 0x7bfu);
        CHECK(start == 0 ? fixed == 0 : fixed >= 0x7beu);
        bool ok = true;
        for (uint32_t i = 0; i < table.size(); ++i) ok &= i < 0x7bfu ? table[i] == ((0x3f800000u + i * 4096u) | 1u) : table[i] == was[i];
        CHECK(ok);
    }
    std::printf("panel_test: %u passed, %u failed\n", g_passed, g_failed);
    return g_failed != 0;
}
