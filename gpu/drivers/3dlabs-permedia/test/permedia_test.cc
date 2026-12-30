// Host test of the Permedia 2 and 3 driver: the command DMA it sends to a model of the card gives the picture the
// software pipe draws from the same state and triangles; mode setting, PLLs, DDC, flips and cursor against the registers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#define main fixed_main
#include "gpu-srv/test/fixed_test.cc"
#undef main
#include "drivers/3dlabs-common/glint.cc"
#include "drivers/3dlabs-permedia/driver.cc"
#include "drivers/3dlabs-permedia/pm_display.cc"
#include "drivers/3dlabs-permedia/pm_2d.cc"
#include "drivers/3dlabs-permedia/pm_3d.cc"
namespace fb { using namespace pm; }
#include "drivers/3dlabs-permedia/test/emu.h"
#include "drivers/common/test/ddc_eeprom.h"
#include "drivers/common/test/fixed_driver.h"

extern "C" {
char __user_image_end[16]; // for the probe, which is not part of this test
}

static emu::Card g_emu;
static emu::DdcSlave g_ddc; // the monitor on the DDC lines
static uint32_t g_line = 0; // LineCount of the display
static std::vector<uint8_t> g_dma(8 * 65536); // the slots of the command DMA, at bus address kDmaPa
constexpr uint32_t kDmaPa = 0x10000000;

namespace fb::glint {
uint32_t r32(uintptr_t, uint32_t off) {
    if (off == pm::kDdcData)
        return (g_emu.ctl[off / 4] & ~(pm::kDdcDataIn | pm::kDdcClkIn)) | (g_ddc.line_sda() ? pm::kDdcDataIn : 0u) | (g_ddc.scl ? pm::kDdcClkIn : 0u);
    if (off == pm::kLineCount) return g_line = (g_line + 97) % 806;
    return g_emu.read(off);
}
void w32(uintptr_t, uint32_t off, uint32_t v) {
    if (off == pm::kDdcData) g_ddc.update(v & pm::kDdcClkOut, v & pm::kDdcDataOut); // a set output releases the line
    g_emu.write(off, v);
}
} // namespace fb::glint

namespace {

using fb::g_pm;
using fb::pm::Chip;

constexpr uint32_t kVram = 16u << 20;

const char* chip_name(Chip c) { return c == Chip::kR4 ? "GLINT R4" : c == Chip::kPm3 ? "Permedia 3" : c == Chip::kPm2v ? "Permedia 2v" : "Permedia 2"; }

void open_card(Chip chip) {
    const bool pm3 = fb::pm::is_pm3_chip(chip);
    g_emu = emu::Card{};
    g_emu.pm3 = pm3;
    g_emu.vram.assign(kVram, 0), std::fill(g_vram.begin(), g_vram.end(), 0);
    g_emu.dma = g_dma.data(), g_emu.dma_pa = kDmaPa, g_emu.dma_bytes = g_dma.size();
    g_emu.error = [](const std::string& s) { check(false, "card: %s (%s)", s.c_str(), g_where.c_str()); };
    if (const char* e = getenv("PM_DBG")) { // scene,x,y
        static std::string scene;
        static int dx, dy;
        char buf[64];
        if (sscanf(e, "%63[^,],%d,%d", buf, &dx, &dy) == 3) scene = std::string("scene ") + buf;
        g_emu.dbg = [](int x, int y) { return x == dx && y == dy && g_where.size() >= scene.size() && g_where.compare(g_where.size() - scene.size(), scene.size(), scene) == 0; };
    }
    fb::PmDev& d = g_pm;
    d = fb::PmDev{};
    d.chip = chip, d.mmio = 0x1000, d.vram = g_emu.vram.data(), d.dma_va = reinterpret_cast<uintptr_t>(g_dma.data());
    fb::glint::Ring& r = d.ring;
    r.mmio = d.mmio, r.ctx = &d;
    r.start = fb::glint::pm_start, r.trailer = fb::glint::pm_trailer, r.read_output = fb::glint::pm_read_output;
    r.on_reset = [](fb::glint::Ring&, bool, uint64_t hung) { check(false, "%s: engine reset after batch %u", g_where.c_str(), static_cast<uint32_t>(hung)); };
    check(fb::glint::ring_init(r, g_dma.data(), kDmaPa, 65536, 8), "ring");
    fb::FbDev& b = d.base;
    b.name = chip_name(chip), b.hw_present = b.hw_2d_accel = true;
    b.pixels = reinterpret_cast<volatile uint32_t*>(g_emu.vram.data()), b.vram_bytes = kVram;
    b.width = kW, b.height = kH, b.pitch = kW * 4, b.mode_missing = on_missing;
    b.depths = fb::kDepth8 | fb::kDepth15 | fb::kDepth16 | fb::kDepth32 | (pm3 ? 0u : fb::kDepth24);
    (void)b.set_depth(32);
    b.hw_set_mode = fb::pm::pm_hw_set_mode, b.hw_set_scanout = fb::pm::pm_hw_set_scanout;
    b.hw_queue_scanout = fb::pm::pm_hw_queue_scanout, b.hw_scanout_pending = fb::pm::pm_hw_scanout_pending;
    b.hw_flush = fb::pm::pm_hw_flush, b.hw_wait_idle = fb::pm::pm_wait_idle;
    fb::pm::emit_reset(&d), fb::pm::pm_init_2d(b), fb::pm::pm_init_pipe(b);
    g_rig.name = chip_name(chip), g_rig.dev = &b, g_rig.vram = &g_emu.vram, g_rig.units = pm3 ? 2 : 1;
    g_rig.stipple4 = false, g_rig.any_level = !pm3, g_rig.level_note = "";
    g_rig.classics = 1u << kModulateEnv | 1u << kReplaceEnv | 1u << kDecal | (pm3 ? 1u << kBlendEnv | 1u << kAddEnv | 1u << kCombine : 0u);
    g_rig.depth_for = nullptr;
    if (!pm3) g_rig.depth_for = [](PipeFmt) { return PipeFmt::kZ16Unorm; };
    g_rig.scene = [pm3](P::State& st, P::Fixed& f) {
        uint32_t units = 0;
        for (uint32_t u = 0; u < 2; ++u)
            if (f.unit[u].flags & abi::kPipeEnvEnable) units |= 1u << u;
        // the colour sum is added at the vertices, without textures (see test_color_sum); one in four with textures
        // is drawn in software
        if (!units || !one_in(4)) f.frag_flags &= ~abi::kPipeFragColorSum;
        for (uint32_t u = 0; u < 2; ++u) {
            if (!(units >> u & 1)) continue;
            P::Sampler& s = st.tex[1][u].samp;
            // levels of detail per primitive: Permedia 2 always, Permedia 3 with two textures
            if (!pm3 || units == 3) s.mip = abi::PipeMipFilter::kNone, s.min = s.mag;
            // Permedia 3 nearest mipmaps: one filter on both sides of the level of detail the half level bias moves
            if (pm3 && s.mip == abi::PipeMipFilter::kNearest) s.min = s.mag;
            const P::Texture& t = st.tex[1][u].tex;
            const uint32_t first = std::min(t.base_level, t.levels - 1), last = std::max(first, std::min(t.max_level, t.levels - 1));
            const bool mip = s.mip != abi::PipeMipFilter::kNone && last > first;
            for (uint32_t a = 0; a < 2; ++a) {
                abi::PipeWrap& w = s.wrap[a];
                if (w == abi::PipeWrap::kClamp && (s.min == abi::PipeFilter::kLinear || s.mag == abi::PipeFilter::kLinear)) w = abi::PipeWrap::kClampToBorder;
                // Permedia 3 one texel levels, also the smallest of a mipmap: the repeated texel instead of the border
                const uint32_t size = a ? t.height : t.width;
                if (pm3 && w == abi::PipeWrap::kClampToBorder && (fb::fixed::mip_dim(size, first) == 1 || (mip && fb::fixed::mip_dim(size, last) == 1))) w = abi::PipeWrap::kClampToEdge;
            }
            abi::PipeTexEnv& e = f.unit[u].env;
            if (!pm3) continue;
            // combiner functions of the composite unit: no dot products, alpha interpolants
            if (e.op_rgb >= 6) e.op_rgb = static_cast<uint32_t>(PipeEnvOp::kModulate);
            const bool blend_unit = units != 3 && fb::pm::pm3_env_blend(e, u);
            if (e.op_rgb == static_cast<uint32_t>(PipeEnvOp::kInterpolate) && e.operand_rgb[2] < 2 && !blend_unit) e.operand_rgb[2] += 2;
        }
        if (pm3) return;
        // Permedia 2: alpha per primitive; where vertex alpha matters only one value
        const P::TexBinding& t = st.tex[1][0];
        const abi::PipeTexEnv& e = f.unit[0].env;
        const bool copy = units == 1 && e.op_rgb == static_cast<uint32_t>(PipeEnvOp::kReplace) && e.op_a == static_cast<uint32_t>(PipeEnvOp::kReplace) &&
                          t.tex.fmt != PipeFmt::kB5G6R5Unorm;
        P::Blend& b = st.blend[0];
        using F = abi::PipeBlendFactor;
        const bool pair = (b.src_rgb == F::kSrcAlpha && b.dst_rgb == F::kOneMinusSrcAlpha) || (b.src_rgb == F::kOne && b.dst_rgb == F::kOneMinusSrcAlpha) ||
                          (b.src_rgb == F::kZero && b.dst_rgb == F::kOne) || (b.src_rgb == F::kOne && b.dst_rgb == F::kZero);
        if (b.enable && (!pair || (!copy && b.dst_rgb == F::kOneMinusSrcAlpha))) b.enable = false;
        if (!copy) {
            f.alpha_func = PipeCompare::kAlways;
            if (st.color[0].fmt == PipeFmt::kB8G8R8A8Unorm) b.color_mask &= 7;
        }
    };
    g_rig.caps = {}, b.pipe_caps(dev(), g_rig.caps);
    g_rig.open = [chip] { open_card(chip); };
    g_rig.finish = [] {
        fb::pm::pm_wait_idle(dev());
        check(!g_pm.ring.lost && g_emu.out.empty(), "%s: engine not idle", g_where.c_str());
    };
    g_rig.counts = [] {
        char s[200];
        auto n = [](uint64_t v) { return static_cast<unsigned long>(v); };
        snprintf(s, sizeof(s), "%lu triangles, %lu batches, %lu words, %lu fills, %lu copies, %lu bit masks", n(g_emu.triangles), n(g_emu.batches),
                 n(g_emu.words), n(g_emu.fills), n(g_emu.copies), n(g_emu.monos));
        return std::string(s);
    };
}

// PLL settings within 0.5 % of every clock, inside the VCO ranges of the X drivers
void test_pll() {
    uint32_t bad = 0, worst = 0;
    for (uint32_t khz = 25000; khz <= 300000; khz += 250) {
        uint8_t a, b, c;
        if (khz <= fb::pm::max_clock(Chip::kPm2)) {
            const uint32_t got = fb::pm::tvp_pll(khz, fb::pm::kTvpRefKhz, a, b, c), vco = fb::pm::kTvpRefKhz * a / b;
            worst = std::max(worst, static_cast<uint32_t>(std::abs(static_cast<int>(got) - static_cast<int>(khz)) * 10000ull / khz));
            bad += vco < fb::pm::kTvpVcoMin || vco > fb::pm::kTvpVcoMax || (got >> 0) != (vco >> c);
            const uint32_t half = fb::pm::pm2v_pll(khz / 2, fb::pm::kTvpRefKhz, a, b, c);
            worst = std::max(worst, static_cast<uint32_t>(std::abs(static_cast<int>(2 * half) - static_cast<int>(khz)) * 10000ull / khz));
        }
        const uint32_t got = fb::pm::pm3_pll(khz, fb::pm::kTvpRefKhz, a, b, c);
        const uint64_t vco = 2ull * fb::pm::kTvpRefKhz * b / a;
        worst = std::max(worst, static_cast<uint32_t>(std::abs(static_cast<int>(got) - static_cast<int>(khz)) * 10000ull / khz));
        bad += vco < 200000 || vco > 622000 || fb::pm::kTvpRefKhz / a < 1000 || fb::pm::kTvpRefKhz / a > 2000;
    }
    check(!bad && worst <= 50, "PLL: %u settings outside the ranges, largest error %u/10000", bad, worst);
    // GLINT R4 / Permedia 4 P4RD PLL: fVCO = ref * N / (M + 1) in 200..400 MHz, 1 <= M <= 12, 24 <= N <= 80, 0 <= P <= 3
    uint32_t r4_bad = 0, r4_worst = 0;
    for (uint32_t khz = 25000; khz <= 300000; khz += 250) {
        uint8_t pre = 0, fb_div = 0, post = 0;
        const uint32_t got = fb::pm::pm4_pll(khz, fb::pm::kTvpRefKhz, pre, fb_div, post);
        const uint64_t vco = got ? uint64_t{fb::pm::kTvpRefKhz} * fb_div / (pre + 1) : 0;
        if (!got) ++r4_bad;
        else {
            r4_worst = std::max(r4_worst, static_cast<uint32_t>(std::abs(static_cast<int>(got) - static_cast<int>(khz)) * 10000ull / khz));
            r4_bad += vco < 200000 || vco > 400000 || pre < 1 || pre > 12 || fb_div < 24 || fb_div > 80 || post > 3 || got != (vco >> post);
        }
    }
    check(!r4_bad && r4_worst <= 100, "R4 PLL: %u settings outside the ranges, largest error %u/10000", r4_bad, r4_worst);
    // PCI device ID dispatch
    check(fb::pm::chip_of_device(abi::kPciDev3dlabsPermedia2) == Chip::kPm2 &&
              fb::pm::chip_of_device(abi::kPciDevTiPermedia2) == Chip::kPm2 &&
              fb::pm::chip_of_device(abi::kPciDev3dlabsPermedia2v) == Chip::kPm2v &&
              fb::pm::chip_of_device(abi::kPciDev3dlabsPermedia3) == Chip::kPm3 &&
              fb::pm::chip_of_device(abi::kPciDev3dlabsPermedia4) == Chip::kR4 &&
              fb::pm::chip_of_device(abi::kPciDev3dlabsGlintR4) == Chip::kR4 &&
              fb::pm::chip_of_device(abi::kPciDev3dlabsGlintR4Alt) == Chip::kR4,
          "Permedia / GLINT R4 PCI device dispatch");
}

std::vector<uint8_t> edid_1024x768() {
    std::vector<uint8_t> e(128);
    const uint8_t head[] = {0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00, 0x38, 0xa3, 0x01, 0x00, 0, 0, 0, 0, 1, 20, 1, 3, 0x0e, 30, 23, 0x78, 0x0a};
    memcpy(e.data(), head, sizeof(head));
    const uint8_t dtd[18] = {0x64, 0x19, 0x00, 0x40, 0x41, 0x00, 0x26, 0x30, 0x18, 0x88, 0x36, 0x00, 0x2c, 0x01, 0x11, 0x00, 0x00, 0x18};
    memcpy(&e[54], dtd, sizeof(dtd));
    for (int i = 72; i < 126; i += 18) e[i + 3] = 0x10; // empty descriptors
    uint8_t sum = 0;
    for (int i = 0; i < 127; ++i) sum = static_cast<uint8_t>(sum + e[i]);
    e[127] = static_cast<uint8_t>(-sum);
    return e;
}

// The EDID through the DDC lines, the mode from it at each depth: video timing, RAMDAC, palette, a fill of the screen format
void test_display(Chip chip) {
    open_card(chip);
    g_where = std::string(chip_name(chip)) + ", display";
    g_ddc = emu::DdcSlave{}, g_ddc.edid = edid_1024x768();
    fb::pm::pm_read_edid(&g_pm);
    fb::FbDev& b = g_pm.base;
    check(b.edid_len == 128 && !memcmp(b.edid_data, g_ddc.edid.data(), 128), "%s: EDID through DDC, %u bytes", g_where.c_str(), static_cast<uint32_t>(b.edid_len));
    const bool pm3 = fb::pm::is_pm3_chip(chip);
    for (const uint32_t depth : {8u, 15u, 16u, 24u, 32u}) {
        const bool ok = fb::pm::pm_hw_set_mode(&b, 1024, 768, depth);
        if (pm3 && depth == 24) {
            check(!ok, "%s: no packed 24 bit pixels", g_where.c_str());
            continue;
        }
        check(ok, "%s: mode at depth %u", g_where.c_str(), depth);
        const uint32_t cpp = fb::depth_bpp(depth) / 8, pitch = 1024 * cpp;
        auto C = [](uint32_t off) { return g_emu.ctl[off / 4]; };
        check(b.depth() == depth && b.pitch == pitch && b.fb_bytes == size_t{pitch} * 768, "%s, depth %u: screen format", g_where.c_str(), depth);
        // ScreenStride in 64 (Permedia 2: of half a row) or 128 bit units, the horizontal timing in the units of the video unit
        const uint32_t stride = pm3 ? pitch / 16 : pitch / 8;
        check(C(fb::pm::kScreenStride) == stride && C(fb::pm::kVTotal) == 805 && C(fb::pm::kVbEnd) == 38 && (C(fb::pm::kVideoControl) & 1),
              "%s, depth %u: stride %u, vertical timing %u %u", g_where.c_str(), depth, C(fb::pm::kScreenStride), C(fb::pm::kVTotal), C(fb::pm::kVbEnd));
        if (pm3) {
            const uint32_t size = g_emu.rd[fb::pm::kRdPixelSize], fmt = g_emu.rd[fb::pm::kRdColorFormat], vbits = C(fb::pm::kVideoControl) >> 19 & 3;
            check(size == (cpp == 1 ? 0u : cpp == 2 ? 1u : 2u) && fmt == (cpp == 1 ? 0x2eu : depth == 15 ? 0x61u : depth == 16 ? 0x70u : 0x20u) &&
                      vbits == (cpp == 1 ? 0u : cpp == 2 ? 1u : 2u),
                  "%s, depth %u: RD pixel size %x format %x, video pixel size %u", g_where.c_str(), depth, size, fmt, vbits);
            uint8_t pre, fbk, post;
            if (chip == Chip::kR4) fb::pm::pm4_pll(65000, fb::pm::kTvpRefKhz, pre, fbk, post);
            else fb::pm::pm3_pll(65000, fb::pm::kTvpRefKhz, pre, fbk, post);
            check(g_emu.rd[fb::pm::kRdDClk0Pre] == pre && g_emu.rd[fb::pm::kRdDClk0Feedback] == fbk && g_emu.rd[fb::pm::kRdDClk0Post] == post &&
                      (g_emu.rd[fb::pm::kRdClockControl] & 3) == 3,
                  "%s, depth %u: pixel PLL", g_where.c_str(), depth);
        } else {
            const uint8_t cmr = g_emu.tvp[fb::pm::kTvpCmr];
            const uint8_t want = cpp == 1 ? 0x30 : depth == 15 ? 0xb4 : depth == 16 ? 0xb6 : depth == 24 ? 0xb9 : 0xb8;
            check(cmr == want, "%s, depth %u: TVP4020 colour mode %x", g_where.c_str(), depth, cmr);
            uint8_t m, n, p;
            fb::pm::tvp_pll(65000, fb::pm::kTvpRefKhz, m, n, p);
            check(g_emu.tvp[fb::pm::kTvpClockAM] == m && g_emu.tvp[fb::pm::kTvpClockAN] == n && g_emu.tvp[fb::pm::kTvpClockAP] == (p | 8), "%s, depth %u: pixel PLL",
                  g_where.c_str(), depth);
        }
        uint32_t pal_bad = 0;
        for (uint32_t i = 0; i < 256; ++i) pal_bad += g_emu.palette[i] != (cpp == 1 ? fb::rgb332_palette(i) : i * 0x010101u);
        check(!pal_bad, "%s, depth %u: %u palette entries", g_where.c_str(), depth, pal_bad);
        if (cpp == 3) {
            check(!b.hw_fill_rect(&b, 0, 1024, 3, 2, 5, 4, 0x123456), "%s: no fills of packed 24 bit pixels", g_where.c_str());
            continue;
        }
        // the screen was cleared; the 2D hooks take the screen's pixel size
        const uint32_t px = cpp == 1 ? 0x5a : cpp == 4 ? 0x123456 : 0x7bcd;
        std::fill(g_emu.vram.begin(), g_emu.vram.begin() + (1 << 20), 0xee);
        check(b.hw_fill_rect(&b, 4096, 1024, 3, 2, 5, 4, px), "%s, depth %u: fill", g_where.c_str(), depth);
        fb::pm::pm_wait_idle(&b);
        uint32_t wrong = 0;
        for (uint32_t y = 0; y < 8; ++y)
            for (uint32_t x = 0; x < 12; ++x) {
                uint32_t v = 0, other = 0;
                memcpy(&v, &g_emu.vram[4096 + (y * 1024 + x) * cpp], cpp), memset(&other, 0xee, cpp);
                wrong += v != (x >= 3 && x < 8 && y >= 2 && y < 6 ? px : other);
            }
        check(!wrong, "%s, depth %u: %u pixels of a fill", g_where.c_str(), depth, wrong);
    }
    // scanout now and at the frame blank, after the work queued before
    check(fb::pm::pm_hw_set_scanout(&b, 0x100000, false) && g_emu.ctl[fb::pm::kScreenBase / 4] == 0x100000u >> (pm3 ? 4 : 3), "%s: scanout address", g_where.c_str());
    check(!fb::pm::pm_hw_set_scanout(&b, 0x100004, false), "%s: scanout alignment", g_where.c_str());
    check(fb::pm::pm_hw_queue_scanout(&b, 0x200000) && g_emu.flips == 1 && g_emu.ctl[fb::pm::kScreenBase / 4] == 0x200000u >> (pm3 ? 4 : 3), "%s: flip", g_where.c_str());
    uint32_t polls = 0;
    while (fb::pm::pm_hw_scanout_pending(&b) && polls < 1000) ++polls;
    check(polls > 0 && polls < 1000, "%s: flip latched after %u polls", g_where.c_str(), polls);
    // cursor: two colours, the position of its corner (TVP4020) or hot spot (RD)
    std::vector<uint32_t> img(64 * 64, 0);
    for (uint32_t i = 0; i < 64; ++i) img[i * 64 + i] = 0xffffffffu, img[i * 64 + 63 - i] = 0xff000000u;
    check(fb::pm::pm_hw_cursor_set(&b, img.data(), 3, 5) && fb::pm::pm_hw_cursor_move(&b, 100, 200, true), "%s: cursor", g_where.c_str());
    if (pm3) {
        const uint8_t* rd = g_emu.rd;
        check(rd[fb::pm::kRdCursorXLow] == 100 && rd[fb::pm::kRdCursorYLow] == 200 && rd[fb::pm::kRdCursorHotX] == 3 && rd[fb::pm::kRdCursorHotY] == 5 &&
                  (rd[fb::pm::kRdCursorMode] & fb::pm::kRdCursorEnable) && rd[fb::pm::kRdCursorPattern] == 0x03 && rd[fb::pm::kRdCursorPattern + 15] == 0x80,
              "%s: RD cursor registers", g_where.c_str());
    } else {
        auto C = [](uint32_t off) { return g_emu.ctl[off / 4]; };
        check(C(fb::pm::kDacCursorXLsb) == (100 + 64 - 3) && C(fb::pm::kDacCursorYLsb) == (200 + 64 - 5 - 256) && C(fb::pm::kDacCursorYMsb) == 1 &&
                  (g_emu.tvp[fb::pm::kTvpCursorControl] & 3) == 3,
              "%s: TVP4020 cursor registers", g_where.c_str());
    }
}

// What the hardware has not is named
void test_notes(Chip chip) {
    open_card(chip);
    const bool pm3 = fb::pm::is_pm3_chip(chip);
    const P::Texture tex = make_texture(PipeTexTarget::k2D, 32, 32, PipeFmt::kB8G8R8A8Unorm, 1, kTexAt);
    auto drawn = [] { // primitives with at least one triangle sent
        static uint64_t last = 0, n = 0;
        if (g_emu.triangles != last) last = g_emu.triangles, ++n;
        return n;
    };
    // Permedia 2: written alpha would be the interpolated one
    auto run = [&](const char* name, bool t, auto&& set) {
        expect_note(name, t ? &tex : nullptr, drawn, [&](P::State& s, P::Fixed& f) {
            if (!pm3) s.blend[0].color_mask = 7;
            set(s, f);
        });
    };
    using F = abi::PipeBlendFactor;
    run("blend factor", false, [](P::State& s, P::Fixed&) { s.blend[0].src_rgb = s.blend[0].src_a = F::kConstColor; });
    run("polygon stipple", false, [](P::State& s, P::Fixed&) { s.rs.flags |= abi::kPipeRsPolyStipple; });
    run("colour sum", true, [](P::State&, P::Fixed& f) { f.frag_flags = abi::kPipeFragColorSum; });
    if (pm3) {
        run("two-sided stencil", false, [](P::State& s, P::Fixed&) { s.ds.stencil = true, s.ds.back.func = PipeCompare::kLess; });
        run("texture environment", true, [](P::State&, P::Fixed& f) { f.unit[0].env.op_rgb = 6; });
        printf("notes: %u states drawn in software\n", g_note_software);
        return;
    }
    run("blend equation", false, [](P::State& s, P::Fixed&) { s.blend[0].eq_rgb = s.blend[0].eq_a = abi::PipeBlendEq::kSubtract, s.blend[0].src_rgb = F::kZero, s.blend[0].dst_rgb = F::kOne; });
    run("interpolated alpha", false, [](P::State& s, P::Fixed&) { s.blend[0].src_rgb = s.blend[0].src_a = F::kSrcAlpha, s.blend[0].dst_rgb = s.blend[0].dst_a = F::kOneMinusSrcAlpha; });
    run("texture environment", true, [](P::State&, P::Fixed& f) { classic_env(f.unit[0].env, kBlendEnv, 1); });
    run("wrap mode", true, [](P::State& s, P::Fixed&) { s.tex[1][0].samp.wrap[0] = abi::PipeWrap::kClampToBorder; });
    printf("notes: %u states drawn in software\n", g_note_software);
}

// Permedia 2 alpha: one value per primitive, alpha test on the CPU or through the chroma test, the blend factor pairs
void test_pm2_alpha(uint32_t rounds) {
    open_card(Chip::kPm2);
    std::vector<P::Texture> tex = {make_texture(PipeTexTarget::k2D, 32, 32, PipeFmt::kB8G8R8A8Unorm, 1, kTexAt),
                                   make_texture(PipeTexTarget::k2D, 16, 16, PipeFmt::kB4G4R4A4Unorm, 1, kTexAt + kTexRoom)};
    uint32_t bad_scenes = 0;
    for (uint32_t round = 0; round < rounds; ++round) {
        g_where = "Permedia 2, alpha " + std::to_string(round);
        auto f = std::make_unique<P::Fixed>();
        std::unique_ptr<P::State> st(new_state(*f));
        *f = {};
        st->ncolor = 1, st->color[0] = window(rnd(2) ? PipeFmt::kB8G8R8A8Unorm : PipeFmt::kB5G6R5Unorm, kColorAt);
        P::Clear c;
        c.mask = abi::kPipeClearColor | abi::kPipeClearNoMasks;
        rand4(c.color, 0, 1);
        check(clear_both(*st, c), "%s: clear", g_where.c_str());
        const bool textured = rnd(2);
        if (textured) {
            f->unit[0].flags = abi::kPipeEnvEnable;
            classic_env(f->unit[0].env, rnd(2) ? kModulateEnv : kReplaceEnv, 1);
            st->tex[1][0].tex = tex[rnd(2)], st->tex[1][0].samp.mip = abi::PipeMipFilter::kNone;
            // the filter of the primitive's level of detail (Mesa pm2SelectTexLevel), not per pixel: one for both
            st->tex[1][0].samp.min = st->tex[1][0].samp.mag;
        }
        using F = abi::PipeBlendFactor;
        static constexpr F kPairs[3][2] = {{F::kSrcAlpha, F::kOneMinusSrcAlpha}, {F::kOne, F::kOneMinusSrcAlpha}, {F::kZero, F::kOne}};
        const uint32_t pair = rnd(4);
        if (pair < 3) st->blend[0].enable = true, st->blend[0].src_rgb = st->blend[0].src_a = kPairs[pair][0], st->blend[0].dst_rgb = st->blend[0].dst_a = kPairs[pair][1];
        // ordered comparisons: the reference below has no 8-bit equality
        static constexpr PipeCompare kFuncs[4] = {PipeCompare::kLess, PipeCompare::kLessEqual, PipeCompare::kGreater, PipeCompare::kGreaterEqual};
        if (rnd(3)) f->alpha_func = kFuncs[rnd(4)];
        const uint32_t ref = 32 + rnd(192);
        f->alpha_ref = static_cast<float>(ref) / 255;
        if (st->color[0].fmt == PipeFmt::kB8G8R8A8Unorm) st->blend[0].color_mask = 7;
        // triangles of one vertex alpha each
        Triangles tri;
        random_triangles(tri, 1 + rnd(8), textured ? 1 : 0, *st, false, false, false);
        for (uint32_t i = 0; i < tri.b.verts; i += 3) {
            fb::tnl::Vertex v0;
            memcpy(&v0, &tri.data[size_t{i} * tri.b.stride], sizeof(v0));
            for (uint32_t k = 1; k < 3; ++k) {
                fb::tnl::Vertex v;
                float* o = &tri.data[size_t{i + k} * tri.b.stride];
                memcpy(&v, o, sizeof(v)), v.argb = (v.argb & 0xffffffu) | (v0.argb & 0xff000000u), memcpy(o, &v, sizeof(v));
            }
        }
        g_notes.clear();
        check(dev()->draw_tris(dev(), *st, tri.b), "%s: draw", g_where.c_str());
        check(g_notes.empty(), "%s: %zu notes, first %s", g_where.c_str(), g_notes.size(), g_notes.empty() ? "" : g_notes.begin()->c_str());
        // thresholds between two steps of 8 bits, as in test_pictures
        if (f->alpha_func == PipeCompare::kEqual) f->alpha_func = PipeCompare::kGreaterEqual, f->alpha_ref = (ref - 0.5f) / 255;
        else if (f->alpha_func == PipeCompare::kNotEqual) f->alpha_func = PipeCompare::kLess, f->alpha_ref = (ref - 0.5f) / 255;
        else if (f->alpha_func != PipeCompare::kAlways) {
            const bool below = f->alpha_func == PipeCompare::kLess || f->alpha_func == PipeCompare::kGreaterEqual;
            f->alpha_ref = (static_cast<float>(ref) + (below ? -0.5f : 0.5f)) / 255;
        }
        g_rig.finish();
        // the chroma test sees the filtered texel alpha in 8 bits: modulated, half a step of it is up to va / 255 of
        // half a step of the fragment alpha
        uint32_t va_max = 0;
        for (uint32_t i = 0; i < tri.b.verts; ++i) va_max = std::max(va_max, tri.b.vertex(i).argb >> 24);
        const bool filtered = textured && st->tex[1][0].samp.mag == abi::PipeFilter::kLinear && f->unit[0].env.op_a == static_cast<uint32_t>(PipeEnvOp::kModulate);
        const auto reference = [&] { on_reference(*st, nullptr, &tri.b); };
        const std::vector<bool> undecided = undecided_alpha(*st, *f, filtered ? 0.5f * static_cast<float>(va_max) / (255.0f * 255.0f) : 0.0f, reference);
        reference();
        const std::vector<uint32_t> hw = pixels(st->color[0], true), sw = pixels(st->color[0], false);
        uint32_t differ = 0, at = 0;
        for (size_t i = 0; i < hw.size(); ++i)
            if ((undecided.empty() || !undecided[i]) && distance(st->color[0].fmt, hw[i], sw[i]) > (st->color[0].fmt == PipeFmt::kB5G6R5Unorm ? 20u : 6u))
                ++differ, at = static_cast<uint32_t>(i);
        if (differ) printf("  card %08x software %08x at %u, %u; ref %u\n", hw[at], sw[at], at % kW, at / kW, ref);
        // texel alpha filtered linearly near the threshold, at edges
        bad_scenes += !check(differ <= 8 + hw.size() / 2000, "%s: %u pixels differ (blend %u, alpha %u, textured %d)", g_where.c_str(), differ, pair,
                             static_cast<uint32_t>(f->alpha_func), textured);
    }
    printf("Permedia 2 alpha: %u scenes, %u differ\n", rounds, bad_scenes);
}

// Mipmap levels picked per primitive (Permedia 2, Mesa pm2SelectTexLevel) or per pixel (Permedia 3) for minified quads
void test_lod(Chip chip) {
    open_card(chip);
    g_where = std::string(chip_name(chip)) + ", levels of detail";
    P::TexBinding b;
    b.tex = make_texture(PipeTexTarget::k2D, 64, 64, PipeFmt::kB8G8R8A8Unorm, 7, kTexAt);
    b.samp.mip = abi::PipeMipFilter::kNearest, b.samp.min = b.samp.mag = abi::PipeFilter::kNearest;
    for (uint32_t k = 0; k < 5; ++k) {
        const uint32_t bad = quad_differs(b, 0, 0, static_cast<float>(64 >> k), static_cast<float>(64 >> k), 1);
        check(!bad && g_notes.empty(), "%s: level %u, %u pixels differ", g_where.c_str(), k, bad);
    }
}

// Texture coordinates far beyond the edges of clamped and mirrored maps: the triangles are cut where the units stop
void test_far_coordinates(Chip chip) {
    open_card(chip);
    g_where = std::string(chip_name(chip)) + ", far coordinates";
    P::TexBinding b;
    b.tex = make_texture(PipeTexTarget::k2D, 16, 16, PipeFmt::kB8G8R8A8Unorm, 1, kTexAt);
    b.samp.mip = abi::PipeMipFilter::kNone, b.samp.min = b.samp.mag = abi::PipeFilter::kLinear;
    const abi::PipeWrap modes[] = {abi::PipeWrap::kClampToEdge, abi::PipeWrap::kMirroredRepeat, abi::PipeWrap::kRepeat, abi::PipeWrap::kClampToBorder};
    for (const abi::PipeWrap w : modes) {
        if (!(g_rig.caps.tex_wraps >> static_cast<uint32_t>(w) & 1)) continue;
        b.samp.wrap[0] = b.samp.wrap[1] = w;
        rand_reg(b.samp.border);
        for (const float reach : {3.0f, 20.0f, 100.0f}) {
            auto f = std::make_unique<P::Fixed>();
            std::unique_ptr<P::State> st(new_state(*f));
            *f = {};
            st->ncolor = 1, st->color[0] = window(PipeFmt::kB8G8R8A8Unorm, kColorAt), st->tex[1][0] = b;
            f->unit[0].flags = abi::kPipeEnvEnable;
            plain_env(f->unit[0].env), f->unit[0].env.op_rgb = f->unit[0].env.op_a = static_cast<uint32_t>(PipeEnvOp::kReplace);
            const float tc[4][3] = {{-reach, -reach * 0.7f, 0}, {reach * 0.9f, -reach, 0}, {-reach * 0.8f, reach, 0}, {reach, reach * 1.1f, 0}};
            std::vector<float> data;
            quad(data, 1, 0, kW, kH, 0, ~0u, tc);
            fb::tnl::Batch tri;
            tri.data = data.data(), tri.verts = 6, tri.stride = 10, tri.units = 1;
            g_notes.clear();
            const uint64_t before = g_emu.triangles;
            check(dev()->draw_tris(dev(), *st, tri), "%s: draw", g_where.c_str());
            on_reference(*st, nullptr, &tri);
            g_rig.finish();
            const std::vector<uint32_t> hw = pixels(st->color[0], true), sw = pixels(st->color[0], false);
            uint32_t bad = 0;
            for (size_t i = 0; i < hw.size(); ++i) bad += distance(PipeFmt::kB8G8R8A8Unorm, hw[i], sw[i]) > 3;
            check(bad <= hw.size() / 500 && g_notes.empty(), "%s: wrap %u, coordinates to %g: %u pixels differ, %lu triangles", g_where.c_str(), static_cast<uint32_t>(w), reach, bad,
                  static_cast<unsigned long>(g_emu.triangles - before));
        }
    }
}

// Permedia 3 levels of detail per pixel beyond the coordinates of clamped axes the unit samples right (seed 1 scene 73 on
// a base of other random scenes): a trilinear 5-6-5 mipmap on unit 1 alone, minified, its corners far outside the map
void test_clamp_lod() {
    open_card(Chip::kPm3);
    P::TexBinding b;
    b.tex = make_texture(PipeTexTarget::k2D, 128, 32, PipeFmt::kB5G6R5Unorm, 8, kTexAt);
    b.samp.min = b.samp.mag = abi::PipeFilter::kLinear, b.samp.wrap[0] = b.samp.wrap[1] = abi::PipeWrap::kClampToEdge;
    for (const abi::PipeMipFilter m : {abi::PipeMipFilter::kLinear, abi::PipeMipFilter::kNearest}) {
        g_where = std::string("Permedia 3, levels beyond clamped coordinates, mip filter ") + std::to_string(static_cast<uint32_t>(m));
        b.samp.mip = m;
        auto f = std::make_unique<P::Fixed>();
        std::unique_ptr<P::State> st(new_state(*f));
        *f = {};
        st->ncolor = 1, st->color[0] = window(PipeFmt::kB8G8R8A8Unorm, kColorAt), st->tex[1][1] = b;
        f->unit[1].flags = abi::kPipeEnvEnable;
        plain_env(f->unit[1].env), f->unit[1].env.op_rgb = f->unit[1].env.op_a = static_cast<uint32_t>(PipeEnvOp::kReplace);
        // about 2^4.5 texels of level 0 per pixel, beyond -8 and 8 map units on both axes
        constexpr float kSize = 160, kLo[2] = {-14.0f, -12.0f}, kHi[2] = {13.0f, 15.0f};
        std::vector<float> data;
        for (const int k : {0, 1, 2, 2, 1, 3}) {
            const fb::tnl::Vertex v = {k & 1 ? kSize : 0, k >> 1 ? kSize : 0, 0, 1.0f, ~0u, 0xff000000u};
            const float tc[2][4] = {{0, 0, 0, 1}, {k & 1 ? kHi[0] : kLo[0], k >> 1 ? kHi[1] : kLo[1], 0, 1}};
            const size_t at = data.size();
            data.resize(at + 14), memcpy(&data[at], &v, sizeof(v)), memcpy(&data[at + 6], tc, sizeof(tc));
        }
        fb::tnl::Batch tri;
        tri.data = data.data(), tri.verts = 6, tri.stride = 14, tri.units = 2;
        g_notes.clear();
        check(dev()->draw_tris(dev(), *st, tri), "%s: draw", g_where.c_str());
        on_reference(*st, nullptr, &tri);
        g_rig.finish();
        const std::vector<uint32_t> hw = pixels(st->color[0], true), sw = pixels(st->color[0], false);
        uint32_t bad = 0, at = 0;
        for (uint32_t i = 0; i < kW * kH; ++i)
            if (distance(PipeFmt::kB8G8R8A8Unorm, hw[i], sw[i]) > 5) ++bad, at = i;
        check(bad <= 12 && g_notes.empty(), "%s: %u pixels differ, card %08x software %08x at %u, %u", g_where.c_str(), bad, hw[at], sw[at], at % kW, at / kW);
    }
}

} // namespace

int main(int argc, char** argv) {
    const uint32_t rounds = argc > 1 ? static_cast<uint32_t>(atoi(argv[1])) : 300;
    g_seed = argc > 2 ? strtoull(argv[2], nullptr, 0) : 1;
    g_mem = reinterpret_cast<uint8_t*>(g_vram.data()), g_mem_size = g_vram.size() * sizeof(g_vram[0]);
    test_pll();
    for (const Chip chip : {Chip::kPm2, Chip::kPm3, Chip::kR4}) {
        test_display(chip), test_notes(chip), test_lod(chip), test_far_coordinates(chip);
        if (chip == Chip::kPm2) test_pm2_alpha(rounds / 3);
        if (chip == Chip::kPm3) test_clamp_lod();
        open_card(chip);
        const uint32_t r = chip == Chip::kR4 ? std::min(rounds, 20u) : rounds;
        test_upload(), test_levels(), test_2d(r), test_render_to_texture(r), test_pictures(r), test_max_lod();
    }
    printf("PERMEDIA TEST %s (%d checks, %d failed)\n", g_fail ? "FAIL" : "PASS", g_pass + g_fail, g_fail);
    fflush(stdout);
    _Exit(g_fail ? 1 : 0);
}
