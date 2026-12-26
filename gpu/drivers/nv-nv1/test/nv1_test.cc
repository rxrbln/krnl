// Host test of the NV1 driver: probe, VBIOS replay, mode setting, palette, cursor, channel 0 and its objects, the 2D
// hooks byte for byte, the texture environment, and pictures of solid triangles and texture patches drawn by a model of the
// card against the software pipe
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#define main fixed_main
#include "gpu-srv/test/fixed_test.cc"
#undef main
#include "drivers/nv-nv1/driver.cc"
#include "drivers/nv-nv1/nv1_display.cc"
#include "drivers/nv-nv1/nv1_2d.cc"
#include "drivers/nv-nv1/nv1_3d.cc"
#include "drivers/nv-nv1/test/emu.h"
#include "drivers/common/test/fixed_driver.h"

extern "C" {
char __user_image_end[16]; // for the probe, which is not part of this test
}

static emu::Card g_emu;

namespace fb::nv1 {
uint32_t r32(uintptr_t regs, uint32_t off) {
    if (regs != g_nv1.regs) check(false, "register base %lx", static_cast<unsigned long>(regs));
    return g_emu.read(off);
}
void w32(uintptr_t regs, uint32_t off, uint32_t v) {
    if (regs != g_nv1.regs) check(false, "register base %lx", static_cast<unsigned long>(regs));
    g_emu.write(off, v);
}
uint32_t fb_r32(volatile uint32_t*, uint32_t off) { return g_emu.fb_read(off); }
void fb_w32(volatile uint32_t*, uint32_t off, uint32_t v) { g_emu.fb_write(off, v); }
} // namespace fb::nv1

namespace {

namespace N = fb::nv1;
using fb::nv1::g_nv1;

constexpr uint32_t kBar = 4u << 20; // local memory the BAR shows

// A card of mib MiB and memory width variant, probed as probe_nv_nv1_pci() does, in 640x480 at depth 15
emu::Card g_total; // counters of the cards before this one

void open_card(uint32_t mib, uint32_t variant, bool erratum = false) {
    for (const auto m : {&emu::Card::words, &emu::Card::binds, &emu::Card::rects, &emu::Card::triangles, &emu::Card::blits, &emu::Card::bitmaps, &emu::Card::patches,
                         &emu::Card::texels, &emu::Card::ctx_loads, &emu::Card::keyed})
        g_total.*m += g_emu.*m;
    g_emu = emu::Card{};
    g_emu.vram.assign(size_t{mib} << 20, 0), g_emu.variant = variant, g_emu.rom = emu::vbios(), g_emu.erratum = erratum;
    std::fill(g_vram.begin(), g_vram.end(), 0);
    g_emu.r(N::kPmcBoot0) = 0x00020100, g_emu.r(N::kPdacRomConfig) = 0x04;
    g_emu.error = [](const std::string& s) { check(false, "card: %s (%s)", s.c_str(), g_where.c_str()); };
    N::Nv1Dev& d = g_nv1;
    d = N::Nv1Dev{};
    d.regs = 0x1000, d.base.name = "nv-nv1", d.vram = kBar;
    (void)d.ramht.resize(N::kRamhtBuckets * N::kRamhtWays);
    d.base.pixels = reinterpret_cast<volatile uint32_t*>(g_emu.vram.data());
    d.base.mode_missing = on_missing;
    check(N::hw_init(&d), "hw_init");
    d.base.vram_bytes = d.inst_lo;
    d.base.hw_flush = N::nv1_flush, d.base.hw_wait_idle = N::nv1_wait_idle;
    N::init_display(d.base), N::init_2d(d.base), N::init_pipe(d.base);
    check(N::nv1_hw_set_mode(&d.base, 640, 480, 15), "mode 640x480 at depth 15");
}

void open_rig() {
    open_card(4, 2);
    g_rig.name = "NV1", g_rig.dev = &g_nv1.base, g_rig.vram = &g_emu.vram, g_rig.units = N::kUnits;
    g_rig.tiled_color = true, g_rig.color_fmts = {PipeFmt::kB5G5R5A1Unorm};
    g_rig.tex_at = 0x140000, g_rig.depth_at = 0, g_rig.second_at = 0x3a0000;
    g_rig.caps = {}, dev()->pipe_caps(dev(), g_rig.caps);
    // no depth buffer; patch edges lie within 0.75 px of the exact ones; cells are shaded in whole 5-bit steps, so
    // logic ops get exact colours
    g_rig.depth_readable = false, g_rig.edge_neighbours = true, g_rig.stipple4 = false, g_rig.color_start = true;
    // tnl's coverage ramps rise by 255 a pixel: patch edges within kTol 0.75 px leave them up to ~190/255 off
    g_rig.smooth_uncompared = "patch edges within 0.75 pixel of one-pixel coverage ramps";
    g_rig.depth_for = [](PipeFmt) { return PipeFmt::kZ16Unorm; };
    g_rig.scene = [](P::State& st, P::Fixed&) {
        using F = abi::PipeBlendFactor;
        st.ds.depth_test = false;
        P::Blend& b = st.blend[0];
        if (!b.enable) return;
        static constexpr F kPairs[][2] = {{F::kSrcAlpha, F::kOneMinusSrcAlpha}, {F::kConstAlpha, F::kOneMinusConstAlpha}, {F::kOne, F::kZero}, {F::kZero, F::kOne}};
        bool pair = false; // other factors: one scene in four in software
        for (const auto& p : kPairs) pair |= b.src_rgb == p[0] && b.dst_rgb == p[1];
        if (!pair && one_in(4)) return;
        const uint32_t k = rnd(4);
        b.src_rgb = b.src_a = kPairs[k][0], b.dst_rgb = b.dst_a = kPairs[k][1];
    };
    g_rig.open = [] { open_rig(); };
    g_rig.finish = [] {
        N::nv1_wait_idle(dev());
        check(!g_nv1.dead && !g_nv1.lockups, "%s: engine locked up", g_where.c_str());
    };
    g_rig.counts = [] {
        char s[200];
        auto n = [](uint64_t emu::Card::*m) { return static_cast<unsigned long>(g_emu.*m + g_total.*m); };
        snprintf(s, sizeof(s), "%lu solid triangles, %lu patches, %lu texels (%lu keyed), %lu rectangles, %lu blits, %lu bitmaps, %lu words, %lu binds, %lu context loads",
                 n(&emu::Card::triangles), n(&emu::Card::patches), n(&emu::Card::texels), n(&emu::Card::keyed), n(&emu::Card::rects), n(&emu::Card::blits),
                 n(&emu::Card::bitmaps), n(&emu::Card::words), n(&emu::Card::binds), n(&emu::Card::ctx_loads));
        return std::string(s);
    };
    // the texel shader's environment chain, as the patches carry it
    g_rig.fragment = [](const P::State& st, uint32_t units, const emu::Color& primary, const emu::Color* tex, emu::Color& out) {
        float prim[4], t[N::kUnits][4] = {}, prev[4];
        for (int c = 0; c < 4; ++c) prim[c] = prev[c] = static_cast<float>(primary.c[c]);
        for (uint32_t u = 0; u < N::kUnits; ++u)
            for (int c = 0; c < 4; ++c) t[u][c] = static_cast<float>(tex[u].c[c]);
        for (uint32_t u = 0; u < N::kUnits; ++u)
            if (units >> u & 1) N::env(st.ff->unit[u].env, u, t, prim, prev);
        for (int c = 0; c < 4; ++c) out.c[c] = prev[c];
        return true;
    };
}

// --- probe ---

void test_probe() {
    struct Board {
        uint32_t mib, variant;
    };
    for (const Board b : {Board{4, 2}, Board{2, 1}, Board{1, 0}}) {
        g_where = "probe of " + std::to_string(b.mib) + " MiB";
        open_card(b.mib, b.variant);
        const N::Nv1Dev& d = g_nv1;
        check(d.variant == b.variant && d.vram == b.mib << 20, "%s: variant %u, %u bytes", g_where.c_str(), d.variant, d.vram);
        check(d.inst_lo == g_emu.inst_lo(), "%s: instance memory from %x, the card has it from %x", g_where.c_str(), d.inst_lo, g_emu.inst_lo());
        check(!d.bus_master_bug && !d.dead, "%s: state", g_where.c_str());
        check((g_emu.dac[0x0c] & 0x0f) == 0x05 && g_emu.dac[0x10] == 12 && g_emu.dac[0x11] == 96, "%s: VBIOS init table on the RAMDAC", g_where.c_str());
        check((g_emu.r(N::kPmcEnable) & 0xffu) == 0x11, "%s: PAUDIO and PDMA out of reset", g_where.c_str());
    }
    g_where = "probe with the erratum";
    open_card(4, 2, true);
    check(g_nv1.bus_master_bug && g_emu.r(N::kPfifoDelay0) == 0xff, "bus master erratum");
    // the MMIO read-modify-write of the table, and none to the channels
    g_where = "VBIOS MMIO";
    g_emu.r(N::kPrm1f20) = 0xabcd5678;
    const std::vector<uint8_t> rom = emu::vbios();
    check(N::vbios_run(&g_nv1, rom.data(), rom.size()) == 0 && g_emu.r(N::kPrm1f20) == 0xabcd1234, "VBIOS MMIO read-modify-write: %x", g_emu.r(N::kPrm1f20));
    const std::vector<uint8_t> bad = emu::vbios(true);
    const uint64_t words = g_emu.words;
    check(N::vbios_run(&g_nv1, bad.data(), bad.size()) == -5 && g_emu.words == words, "VBIOS write to the channels refused");
    std::vector<uint8_t> none = rom;
    none[0] = 0;
    check(N::vbios_run(&g_nv1, none.data(), none.size()) == -1, "no VBIOS signature");
}

// --- display ---

void test_display() {
    open_card(4, 2);
    fb::FbDev& b = g_nv1.base;
    struct Mode {
        uint32_t w, h, khz, m, n, p, canvas;
    };
    for (const Mode& md : {Mode{640, 480, 25175, 12, 25, 1, 1}, Mode{800, 600, 40000, 10, 33, 1, 2}, Mode{1024, 768, 65000, 10, 53, 1, 3}})
        for (const uint32_t depth : {8u, 15u, 32u}) {
            g_where = "mode " + std::to_string(md.w) + "x" + std::to_string(md.h) + " depth " + std::to_string(depth);
            const uint32_t cpp = fb::depth_bpp(depth) / 8, code = cpp == 1 ? 1 : cpp == 2 ? 2 : 3;
            if (md.w * md.h * cpp > N::kStartLimit) { // the display reads the first 2 MiB only
                check(!N::nv1_hw_set_mode(&b, md.w, md.h, depth), "%s: refused", g_where.c_str());
                continue;
            }
            if (!check(N::nv1_hw_set_mode(&b, md.w, md.h, depth), "%s", g_where.c_str())) continue;
            check(b.width == md.w && b.height == md.h && b.pitch == md.w * cpp && b.fb_bytes == md.w * md.h * cpp && b.depth() == depth, "%s: screen", g_where.c_str());
            check(g_emu.r(N::kPdacHdisp) == md.w && g_emu.r(N::kPdacVdisp) == md.h && g_emu.r(N::kPdacPixelFormat) == (md.canvas << 4 | code << 8), "%s: timing", g_where.c_str());
            check(g_emu.dac[N::kDacVpll] == md.m && g_emu.dac[N::kDacVpll + 1] == md.n && g_emu.dac[N::kDacVpll + 3] == md.p && (g_emu.dac[N::kDacPixelFormat] & 3) == code,
                  "%s: RAMDAC PLL and pixel format", g_where.c_str());
            check(std::abs(static_cast<int>(N::pll_khz(md.m, md.n, md.p)) - static_cast<int>(md.khz)) * 50 < static_cast<int>(md.khz), "%s: VBIOS PLL within 2 %%", g_where.c_str());
            uint32_t pal_bad = 0;
            for (uint32_t i = 0; i < 256; ++i) pal_bad += g_emu.palette[i] != (depth == 8 ? fb::rgb332_palette(i) : i * 0x010101u);
            check(!pal_bad, "%s: %u palette entries", g_where.c_str(), pal_bad);
            check((g_emu.r(N::kGrPipeConfig) & N::kPipe16bpp) == (cpp == 2 ? N::kPipe16bpp : 0u), "%s: PGRAPH pixel size", g_where.c_str());
            // a fill of the screen's pixel size through the 2D hook, as the memory holds it
            const uint32_t px = depth == 8 ? 0x5a : depth == 32 ? 0x12345600 : 0x7bcd, at = 4 * b.pitch;
            std::vector<uint8_t> before = g_emu.vram;
            check(b.hw_fill_rect(&b, at, md.w, 3, 2, 5, 4, px), "%s: fill", g_where.c_str());
            N::nv1_wait_idle(&b);
            uint32_t wrong = 0;
            for (uint32_t y = 0; y < 8; ++y)
                for (uint32_t x = 0; x < 12; ++x) {
                    uint32_t v = 0;
                    memcpy(&v, &g_emu.vram[at + y * b.pitch + x * cpp], cpp);
                    wrong += v != (x >= 3 && x < 8 && y >= 2 && y < 6 ? px : 0u);
                }
            check(!wrong, "%s: %u pixels of a fill", g_where.c_str(), wrong);
            std::fill(g_emu.vram.begin(), g_emu.vram.begin() + (2 << 20), 0);
        }
    g_where = "modes";
    check(!N::nv1_hw_set_mode(&b, 640, 480, 16) && !N::nv1_hw_set_mode(&b, 640, 480, 24) && !N::nv1_hw_set_mode(&b, 1280, 1024, 15), "modes the card has not");
    check(N::nv1_hw_set_mode(&b, 640, 480, 15), "back to 640x480");
    check(b.hw_set_scanout(&b, 0x100000, false) && g_emu.r(N::kPdacStart) == 0x200000, "scanout start: %x", g_emu.r(N::kPdacStart));
    check(!b.hw_set_scanout(&b, 0x1c0000, false) && !b.hw_set_scanout(&b, 0x100004, false), "scanout beyond 2 MiB or unaligned");
    gpu::Vec<abi::DrmModeInfo> modes;
    b.hw_get_modes(&b, modes);
    check(modes.size() == 3 && modes[0].htotal == 800 && modes[0].vtotal == 525 && (modes[0].flags & abi::kDrmModeFlagCurrent), "verified modes: %u", static_cast<uint32_t>(modes.size()));
    check(b.hw_set(&b, "extra_modes", 11, 1), "extra modes switch");
    modes.clear(), b.hw_get_modes(&b, modes);
    check(modes.size() == 9, "extra modes: %u", static_cast<uint32_t>(modes.size()));
    (void)b.hw_set(&b, "extra_modes", 11, 0);

    // cursor: 32x32 of the image, the first pixel in bit 0, mask 1 transparent
    g_where = "cursor";
    std::vector<uint32_t> img(64 * 64, 0);
    img[0] = 0xffffffff, img[1] = 0xff000000, img[31 * 64 + 31] = 0xffffffff;
    check(b.hw_cursor_set(&b, img.data(), 3, 4), "cursor image");
    check(g_emu.dac[N::kDacCursorShape] == 0x01 && g_emu.dac[N::kDacCursorMask] == 0xfc && g_emu.dac[N::kDacCursorMask + 1] == 0xff, "cursor bits %x %x",
          g_emu.dac[N::kDacCursorShape], g_emu.dac[N::kDacCursorMask]);
    img[40] = 0xffffffff;
    check(!b.hw_cursor_set(&b, img.data(), 3, 4), "cursor larger than 32x32 refused");
    check(b.hw_cursor_move(&b, 300, 2, true) && g_emu.dac[N::kDacCursorX] == (297 & 0xff) && g_emu.dac[N::kDacCursorX + 1] == 1 && g_emu.dac[N::kDacCursorX + 2] == 0 &&
          g_emu.dac[N::kDacCursorCtrl] == N::kDacCursorOn, "cursor position");
    check(b.hw_cursor_move(&b, 0, 0, false) && g_emu.dac[N::kDacCursorCtrl] == 0, "cursor off");
}

// --- channel 0: objects through RAMHT, rebinding of the least recently used subchannel, free count ---

void test_fifo() {
    open_card(4, 2);
    g_where = "objects";
    N::Nv1Dev* d = &g_nv1;
    N::Canvas c{0, 10, 64, 32};
    for (uint32_t i = 0; i < 200; ++i) {
        const uint32_t mask = i % 13 ? 0x7fffu ^ (1u << (i % 15)) : 0x7fffu;
        check(N::fill_canvas(d, c, i % 60, i % 30, 4, 2, i * 77u, mask), "fill %u", i);
    }
    // contexts of all operations and classes the driver uses
    for (uint32_t op : {N::kOpPlain, N::kOpBeta, N::kOpRopSrcDst})
        for (uint32_t flags = 0; flags < 8; ++flags) {
            const uint32_t ctx = N::ctx_word(N::kHwRect, N::kFmtX1R5G5B5, op | flags << 5);
            const uint32_t v[3] = {0x1234, N::yx(1, 12), 1 << 16 | 1};
            check(N::chan_write(d, ctx, N::kMthdColor, v, 1) && N::chan_write(d, ctx, N::kMthdRectangle, v + 1, 2), "op %x", op | flags << 5);
        }
    N::nv1_wait_idle(&d->base);
    check(g_emu.binds == d->binds && g_emu.words == d->words && d->objs.size() == 24 && !d->lockups, "binds %lu / %lu, words %lu / %lu, %u objects",
          static_cast<unsigned long>(g_emu.binds), static_cast<unsigned long>(d->binds), static_cast<unsigned long>(g_emu.words), static_cast<unsigned long>(d->words),
          static_cast<uint32_t>(d->objs.size()));
    check(!N::chan_write1(d, N::ctx_word(N::kHwRect, 0, N::kOpPlain), 0x20, 0) && !N::chan_write1(d, N::ctx_word(N::kHwRect, 0, N::kOpPlain), 0x2000, 0),
          "writes to the control area and beyond the subchannel refused");
}

// --- 2D: every byte of memory after each hook ---

void put_px(std::vector<uint8_t>& m, uint32_t at, uint32_t v, uint32_t n) { memcpy(&m[at], &v, n); }

void test_2d_nv1(uint32_t rounds) {
    open_card(4, 2);
    fb::FbDev& b = g_nv1.base;
    const uint32_t pitch = b.pitch, n = 2, wpx = pitch / n, limit = 2 << 20;
    std::vector<uint8_t> want = g_emu.vram;
    for (uint32_t round = 0; round < rounds; ++round) {
        const uint32_t op = rnd(5), w = op == 2 ? 8 * (1 + rnd(wpx / 8 - 1)) : 1 + rnd(wpx), h = 1 + rnd(120);
        const uint32_t at = 2 * rnd(limit / 2), from = rnd(2) ? at : 2 * rnd(limit / 2), x = rnd(wpx - w + 1), y = rnd(40), sx = rnd(wpx - w + 1), sy = rnd(40);
        const uint32_t c = rnd(0x8000), c2 = rnd(0x8000);
        g_where = "2D hook " + std::to_string(op) + " round " + std::to_string(round);
        auto px_at = [&](uint32_t base, uint32_t px, uint32_t py) { return base + py * pitch + px * n; };
        if (px_at(at, x + w, y + h) + pitch > g_nv1.inst_lo || px_at(from, sx + w, sy + h) + pitch > g_nv1.inst_lo) continue;
        bool ok = false;
        std::vector<uint32_t> src(size_t{w} * h);
        if (op == 0 || op == 3) {
            const fb::Area a{at, pitch, x, y};
            ok = op == 0 ? b.hw_fill_rect(&b, at, wpx, x, y, w, h, c) : b.hw_fill_area(&b, a, w, h, n, c);
            std::fill(src.begin(), src.end(), c);
        } else if (op == 1 || op == 4) {
            for (uint32_t i = 0; i < 2048; ++i) want[from + rnd((sy + h) * pitch)] = static_cast<uint8_t>(rnd(256));
            g_emu.vram = want;
            for (uint32_t j = 0; j < h; ++j)
                for (uint32_t i = 0; i < w; ++i) memcpy(&src[j * w + i], &want[px_at(from, sx + i, sy + j)], n);
            const fb::Area da{at, pitch, x, y}, sa{from, pitch, sx, sy};
            ok = op == 1 ? b.hw_blit_2d(&b, at, from, wpx, x, y, sx, sy, w, h) : b.hw_copy_area(&b, da, sa, w, h, n);
        } else {
            std::vector<uint8_t> bits(w / 8 * h);
            for (uint32_t i = 0; i < w * h; ++i) {
                if (!(i & 7)) bits[i / 8] = static_cast<uint8_t>(rnd(256));
                src[i] = bits[i / 8] >> (7 - (i & 7)) & 1 ? c : c2;
            }
            ok = b.hw_blit_mono1bpp(&b, at, wpx, x, y, w, h, c, c2, bits.data(), bits.size());
        }
        for (uint32_t j = 0; j < h; ++j)
            for (uint32_t i = 0; i < w; ++i) put_px(want, px_at(at, x + i, y + j), src[j * w + i] & 0x7fffu, n);
        N::nv1_wait_idle(&b);
        check(ok && std::equal(want.begin(), want.begin() + g_nv1.inst_lo, g_emu.vram.begin()), "%s: %ux%u at %u,%u of %x (from %x)", g_where.c_str(), w, h, x, y, at, from);
        want = g_emu.vram;
    }
    // pitches the engine has not, and other pixel sizes, go to the CPU
    check(!b.hw_fill_rect(&b, 0, wpx / 2, 0, 0, 4, 4, 1) && !b.hw_fill_area(&b, fb::Area{0, pitch, 0, 0}, 4, 4, 4, 1), "other pitches and pixel sizes refused");

    // colour buffers in canvas lines through color_2d
    g_where = "color_2d";
    fb::ColorSurf s;
    s.fmt = PipeFmt::kB5G5R5A1Unorm, s.width = 300, s.height = 100, s.use = abi::kTexUseTarget;
    check(b.color_layout(&b, s) && s.tiling == N::kTilingCanvas && s.pitch == pitch && s.bytes >= uint64_t{pitch} * (s.height + 1), "colour layout");
    fb::ColorSurf t = s;
    s.vram_off = 0x10010, t.vram_off = 0x80000;
    fb::ColorOp f;
    f.kind = fb::ColorOpKind::kFill, f.bytes = 2, f.dst = &s, f.x = 10, f.y = 5, f.w = 100, f.h = 50, f.pixel = 0x1234;
    check(b.color_2d(&b, f), "fill");
    fb::ColorOp cp;
    cp.kind = fb::ColorOpKind::kCopy, cp.bytes = 2, cp.dst = &t, cp.src = &s, cp.x = 0, cp.y = 0, cp.sx = 10, cp.sy = 5, cp.w = 100, cp.h = 50;
    check(b.color_2d(&b, cp), "copy");
    fb::CpuRows v;
    const P::Rect r{0, 0, 100, 50};
    check(b.color_cpu_begin(&b, t, r, true, v), "CPU view");
    uint32_t bad = 0;
    for (uint32_t j = 0; j < 50; ++j)
        for (uint32_t i = 0; i < 100; ++i) {
            uint16_t p;
            memcpy(&p, v.at + j * v.pitch + i * 2, 2);
            bad += p != 0x1234;
        }
    b.color_cpu_end(&b, t, r, false);
    check(!bad && N::canvas_start(&g_nv1, t.vram_off) % pitch == 0, "%u pixels of a fill and a copy in canvas lines", bad);
}

// --- what the hardware has not is named, the triangles drawn ---

void test_notes() {
    open_rig();
    auto run = [](const char* name, const std::function<void(P::State&, P::Fixed&)>& set) {
        auto f = std::make_unique<P::Fixed>();
        std::unique_ptr<P::State> st(new_state(*f));
        st->ncolor = 1, st->color[0] = window(PipeFmt::kB5G5R5A1Unorm, kColorAt);
        set(*st, *f);
        Triangles tri;
        auto inside = [&] { // a triangle that draws something
            for (uint32_t i = 0; i < 3; ++i) {
                const float x = tri.data[i * tri.b.stride], y = tri.data[i * tri.b.stride + 1];
                if (x < 0 || y < 0 || x >= kW || y >= kH) return false;
            }
            return true;
        };
        do random_triangles(tri, 1, 0, *st, false, false, false);
        while (!inside());
        g_notes.clear(), g_where = name;
        const uint64_t before = g_emu.triangles + g_emu.patches;
        const bool ok = dev()->draw_tris(dev(), *st, tri.b);
        g_rig.finish();
        check(ok && g_notes.size() == 1 && g_notes.count(name) && g_emu.triangles + g_emu.patches > before, "note \"%s\"", name);
        note_in_software(name, *st, tri);
    };
    run("depth buffer", [](P::State& s, P::Fixed&) { s.ds.depth_test = true, s.ds.depth_func = PipeCompare::kLess; });
    run("stencil", [](P::State& s, P::Fixed&) { s.ds.stencil = true; });
    run("polygon stipple", [](P::State& s, P::Fixed&) { s.rs.flags |= abi::kPipeRsPolyStipple; });
    run("blend factors", [](P::State& s, P::Fixed&) { s.blend[0].enable = true, s.blend[0].src_rgb = s.blend[0].dst_rgb = abi::PipeBlendFactor::kOne; });
    run("blend equation", [](P::State& s, P::Fixed&) {
        s.blend[0].enable = true, s.blend[0].src_rgb = abi::PipeBlendFactor::kSrcAlpha, s.blend[0].dst_rgb = abi::PipeBlendFactor::kOneMinusSrcAlpha;
        s.blend[0].eq_rgb = abi::PipeBlendEq::kSubtract;
    });
    printf("notes: %u states drawn in software\n", g_note_software);
    // targets the engine cannot draw to are declined with a reason
    auto f = std::make_unique<P::Fixed>();
    std::unique_ptr<P::State> st(new_state(*f));
    st->ncolor = 1, st->color[0] = window(PipeFmt::kB5G5R5A1Unorm, kColorAt), st->color[0].fmt = PipeFmt::kB8G8R8A8Unorm;
    Triangles tri;
    random_triangles(tri, 1, 0, *st, false, false, false);
    g_where = "declined target";
    check(!dev()->draw_tris(dev(), *st, tri.b) && dev()->pipe_reason, "a 32-bit target is declined");
}

// SrcAlpha blending with the alpha of texels: the betas interpolate the alpha of the control points, not of each
// texel. The closest mode is noted and differs from GL's per-pixel alpha; with fixed_sw software draws it.
void test_texel_alpha() {
    open_rig(), g_where = "NV1, source alpha of texels";
    auto f = std::make_unique<P::Fixed>();
    std::unique_ptr<P::State> st(new_state(*f));
    *f = {};
    st->ncolor = 1, st->color[0] = window(PipeFmt::kB5G5R5A1Unorm, kColorAt);
    st->tex[1][0].tex = make_texture(PipeTexTarget::k2D, 16, 16, PipeFmt::kB8G8R8A8Unorm, 1, g_rig.tex_at);
    st->tex[1][0].samp.mip = abi::PipeMipFilter::kNone, st->tex[1][0].samp.mag = st->tex[1][0].samp.min = abi::PipeFilter::kNearest;
    f->unit[0].flags = abi::kPipeEnvEnable, plain_env(f->unit[0].env);
    P::Blend& b = st->blend[0];
    b.enable = true, b.src_rgb = b.src_a = abi::PipeBlendFactor::kSrcAlpha, b.dst_rgb = b.dst_a = abi::PipeBlendFactor::kOneMinusSrcAlpha;
    float tc[4][3] = {};
    corners(st->tex[1][0].tex, 0, 0, tc);
    std::vector<float> data;
    quad(data, 1, 0, 128, 128, 0, 0xffffffffu, tc);
    fb::tnl::Batch tri;
    tri.data = data.data(), tri.verts = 6, tri.stride = 10, tri.units = 1, tri.fill = true;
    for (const bool exact : {false, true}) {
        P::Clear c;
        c.mask = abi::kPipeClearColor | abi::kPipeClearNoMasks, c.color[0] = 0.2f, c.color[1] = 0.9f, c.color[2] = 0.4f;
        bool ok = clear_both(*st, c);
        g_notes.clear(), gpusrv::g_fixed_exact_sw = exact;
        ok &= gpusrv::pipe_fixed_tris(dev(), *st, tri, color_surf(st->color[0]));
        gpusrv::g_fixed_exact_sw = true;
        g_rig.finish();
        on_reference(*st, nullptr, &tri);
        const std::vector<uint32_t> hw = pixels(st->color[0], true), sw = pixels(st->color[0], false);
        uint32_t bad = 0;
        for (uint32_t i = 0; i < hw.size(); ++i) bad += distance(PipeFmt::kB5G5R5A1Unorm, hw[i], sw[i]) > 9;
        if (exact) check(ok && g_notes.empty() && bad <= 4, "%s, in software: %u pixels differ", g_where.c_str(), bad);
        else check(ok && g_notes.count("source alpha of texels") && bad > 64, "%s, closest mode: noted, %u pixels differ", g_where.c_str(), bad);
        printf("%s, %s: %u pixels differ\n", g_where.c_str(), exact ? "software" : "closest mode", bad);
    }
}

} // namespace

int main(int argc, char** argv) {
    const uint32_t rounds = argc > 1 ? static_cast<uint32_t>(atoi(argv[1])) : 300;
    g_seed = argc > 2 ? strtoull(argv[2], nullptr, 0) : 1;
    g_mem = reinterpret_cast<uint8_t*>(g_vram.data()), g_mem_size = g_vram.size() * sizeof(g_vram[0]);
    test_probe(), test_display(), test_fifo(), test_2d_nv1(rounds), test_notes();
    open_rig(), test_env(std::max(rounds / 30, 2u));
    test_pictures(rounds), test_texel_alpha();
    printf("NV1 TEST %s (%d checks, %d failed)\n", g_fail ? "FAIL" : "PASS", g_pass + g_fail, g_fail);
    fflush(stdout);
    _Exit(g_fail ? 1 : 0);
}
