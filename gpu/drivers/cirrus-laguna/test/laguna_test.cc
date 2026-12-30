// Host test of the CL-GD5465 driver: the packets it sends through the data port to a model of the card give the picture the
// software pipe draws from the same state and triangles; mode setting, PLL, DDC and the texture heap against the registers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#define main fixed_main
#include "gpu-srv/test/fixed_test.cc"
#undef main
#include "drivers/cirrus-laguna/driver.cc"
#include "drivers/cirrus-laguna/laguna_display.cc"
#include "drivers/cirrus-laguna/laguna_2d.cc"
#include "drivers/cirrus-laguna/laguna_tex.cc"
#include "drivers/cirrus-laguna/laguna_3d.cc"
namespace fb { using namespace laguna; }
#include "drivers/cirrus-laguna/test/emu.h"
#include "drivers/common/test/ddc_eeprom.h"
#include "drivers/common/test/fixed_driver.h"
#include <map>

extern "C" {
char __user_image_end[16]; // for the probe, which is not part of this test
}

static emu::Card g_emu;
static emu::DdcSlave g_ddc; // the monitor on the DDC lines

namespace fb::laguna {
namespace {
uint32_t mm(uintptr_t base, uintptr_t off) {
    if (base != g_lg.mmio) check(false, "register base %lx", static_cast<unsigned long>(base));
    return static_cast<uint32_t>(off);
}
uint32_t ddc_in() { return (g_ddc.scl ? kDdcScl : 0u) | (g_ddc.line_sda() ? kDdcSda : 0u); }
} // namespace
uint8_t r8(uintptr_t b, uintptr_t off) { return static_cast<uint8_t>(mm(b, off) == kDdcIn ? ddc_in() : g_emu.read(mm(b, off), 1)); }
uint16_t r16(uintptr_t b, uintptr_t off) { return static_cast<uint16_t>(g_emu.read(mm(b, off), 2)); }
uint32_t r32(uintptr_t b, uintptr_t off) { return g_emu.read(mm(b, off), 4); }
void w8(uintptr_t b, uintptr_t off, uint8_t v) {
    if (mm(b, off) == kDdcOut) { // 5465 revision 0 drives the lines inverted
        const bool inv = g_lg.is_5465() && g_lg.rev == 0;
        g_ddc.update(((v & kDdcScl) != 0) != inv, ((v & kDdcSda) != 0) != inv);
    }
    g_emu.write(mm(b, off), v, 1);
}
void w16(uintptr_t b, uintptr_t off, uint16_t v) { g_emu.write(mm(b, off), v, 2); }
void w32(uintptr_t b, uintptr_t off, uint32_t v) { g_emu.write(mm(b, off), v, 4); }
} // namespace fb::laguna

namespace {

using fb::g_lg;

constexpr uint32_t kVram = 8u << 20, kHeapAt = 6u << 20 | 1u << 19;

// gpu-srv's offscreen memory for the driver: first fit above the test's surfaces
std::map<uint64_t, uint64_t> g_free; // offset, bytes
uint64_t g_taken = 0;
bool vram_take(fb::FbDev*, uint64_t bytes, uint64_t align, uint64_t& off) {
    for (auto it = g_free.begin(); it != g_free.end(); ++it) {
        const uint64_t at = (it->first + align - 1) & ~(align - 1), end = it->first + it->second;
        if (at + bytes > end) continue;
        const uint64_t lo = it->first;
        g_free.erase(it);
        if (at > lo) g_free[lo] = at - lo;
        if (at + bytes < end) g_free[at + bytes] = end - at - bytes;
        off = at, g_taken += bytes;
        return true;
    }
    return false;
}
void vram_give(fb::FbDev*, uint64_t off, uint64_t bytes) {
    g_free[off] = bytes, g_taken -= bytes;
    for (auto it = g_free.begin(); it != g_free.end();) { // merge neighbours
        auto next = std::next(it);
        if (next != g_free.end() && it->first + it->second == next->first) it->second += next->second, g_free.erase(next);
        else ++it;
    }
}

void dbg_from_env() {
    if (const char* e = getenv("LAGUNA_DBG")) { // scene,x,y
        static std::string scene;
        static int dx, dy;
        char buf[64];
        if (sscanf(e, "%63[^,],%d,%d", buf, &dx, &dy) == 3) scene = std::string("scene ") + buf;
        g_emu.dbg = [](int x, int y) { return x == dx && y == dy && g_where.size() >= scene.size() && g_where.compare(g_where.size() - scene.size(), scene.size(), scene) == 0; };
    }
}

// The blend factors the engine pairs, its alpha sources, no alpha test, one level and filter per texture, bilinear filters
// of 16 texels or more
void scene(P::State& st, P::Fixed& f) {
    using F = abi::PipeBlendFactor;
    P::Blend& b = st.blend[0];
    if (f.alpha_func != PipeCompare::kNever) f.alpha_func = PipeCompare::kAlways;
    if (b.enable) {
        if (b.src_rgb == F::kSrcAlpha) b.dst_rgb = F::kOneMinusSrcAlpha;
        if (b.dst_rgb == F::kOneMinusSrcAlpha) b.src_rgb = F::kSrcAlpha;
        b.src_a = b.src_rgb, b.dst_a = b.dst_rgb;
    }
    const bool alpha_blend = b.enable && b.src_rgb == F::kSrcAlpha;
    if (b.enable && !(b.src_rgb == F::kOne && b.dst_rgb == F::kZero)) f.fog = abi::PipeFog::kOff;
    if (!(f.unit[0].flags & abi::kPipeEnvEnable)) return;
    abi::PipeTexEnv& e = f.unit[0].env;
    P::TexBinding& tb = st.tex[1][0];
    if (alpha_blend && tb.tex.fmt != PipeFmt::kB5G6R5Unorm && e.op_a == static_cast<uint32_t>(PipeEnvOp::kModulate))
        e.op_a = static_cast<uint32_t>(PipeEnvOp::kReplace), e.src_a[0] = static_cast<uint32_t>(PipeEnvSrc::kTexture), e.operand_a[0] = static_cast<uint32_t>(PipeEnvOperand::kAlpha);
    P::Sampler& s = tb.samp;
    s.mip = abi::PipeMipFilter::kNone, s.min = s.mag;
    for (auto& w : s.wrap)
        if (w == abi::PipeWrap::kClamp && s.mag == abi::PipeFilter::kLinear) w = abi::PipeWrap::kClampToEdge;
    const uint32_t base = std::min(tb.tex.base_level, tb.tex.levels - 1), bw = std::max(tb.tex.width >> base, 1u), bh = std::max(tb.tex.height >> base, 1u);
    if (tb.tex.target != PipeTexTarget::kRect && (bw < 16 || (tb.tex.target != PipeTexTarget::k1D && bh < 16))) s.min = s.mag = abi::PipeFilter::kNearest;
}

void open_card(uint16_t device = fb::kDev5465) {
    g_emu = emu::Card{};
    g_emu.device = device;
    g_emu.vram.assign(kVram, 0), std::fill(g_vram.begin(), g_vram.end(), 0);
    g_emu.error = [](const std::string& s) { check(false, "card: %s (%s)", s.c_str(), g_where.c_str()); };
    dbg_from_env();
    g_free.clear(), g_free[kHeapAt] = kVram - kHeapAt, g_taken = 0;
    forget_textures();
    fb::LgDev& d = g_lg;
    d = fb::LgDev{};
    d.mmio = 0x1000, d.rev = device == fb::kDev5465 ? 3 : 1, d.vram = kVram, d.il = 2, d.device = device;
    d.base.pixels = reinterpret_cast<volatile uint32_t*>(g_emu.vram.data()), d.base.vram_bytes = kVram;
    d.base.mode_missing = getenv("LAGUNA_NOTES") ? [](const fb::FbDev* b, const char* m) { printf("  note %s (%s)\n", m, g_where.c_str()), on_missing(b, m); } : on_missing;
    d.base.vram_take = vram_take, d.base.vram_give = vram_give;
    d.base.depths = fb::kDepth8 | fb::kDepth15 | fb::kDepth16 | fb::kDepth24 | fb::kDepth32;
    d.base.hw_flush = fb::lg_flush, d.base.hw_wait_idle = fb::lg_wait_idle;
    d.base.hw_vram_reclaim = fb::hw_vram_reclaim;
    fb::init_2d(d.base), fb::init_tex(d.base), fb::init_pipe(d.base);
    check(fb::lg_hw_set_mode(&d.base, 1024, 768, 32) && d.pitch == 4096, "mode for the pictures");
    g_rig.name = "Laguna3D", g_rig.dev = &d.base, g_rig.vram = &g_emu.vram, g_rig.units = 1;
    g_rig.color_pitch = d.pitch, g_rig.target_alpha = false;
    g_rig.depth_at = 2u << 20, g_rig.tex_at = 4u << 20, g_rig.second_at = 3u << 20;
    g_rig.persp_mip = g_rig.stipple4 = false;
    g_rig.classics = 1u << kModulateEnv | 1u << kReplaceEnv;
    g_rig.depth_for = [](PipeFmt) { return PipeFmt::kZ16Unorm; };
    g_rig.scene = scene;
    g_rig.caps = {}, d.base.pipe_caps(dev(), g_rig.caps);
    g_rig.open = [] { open_card(); };
    g_rig.finish = [] {
        fb::lg_wait_idle(dev());
        check(!g_lg.dead && !g_emu.pkt_left, "%s: engine not idle", g_where.c_str());
    };
    g_rig.counts = [] {
        char s[200];
        auto n = [](uint64_t v) { return static_cast<unsigned long>(v); };
        snprintf(s, sizeof(s), "%lu triangles, %lu primitives (%lu perspective), %lu packets, %lu pixels, %lu fills, %lu copies, heap %lu KiB",
                 n(g_lg.triangles), n(g_emu.triangles), n(g_emu.perspective), n(g_emu.packets), n(g_emu.pixels), n(g_emu.fills), n(g_emu.copies), n(g_taken >> 10));
        return std::string(s);
    };
}

// PLL settings within 0.5 % inside the vendor's ranges for every clock of its modes
void test_pll() {
    uint32_t bad = 0, worst = 0;
    for (uint32_t khz = 25000; khz <= 229000; khz += 125) {
        uint32_t n, den, post, got;
        if (!fb::pll_values(khz, n, den, post, got)) {
            if (++bad < 5) printf("  no PLL settings for %u kHz\n", khz);
            continue;
        }
        const double vco = 14318.18 * n / den, out = vco / (1 + post);
        worst = std::max(worst, static_cast<uint32_t>(std::fabs(out - khz) * 10000 / khz));
        bad += vco < 49900 || vco > 230100 || n < 8 || n > 126 || den < 2 || den > 33 || (post != 0) != (khz < 50000);
    }
    check(!bad && worst <= 50, "PLL: %u clocks without settings, largest error %u/10000", bad, worst);
    check(fb::fifo_threshold(65000, 2) == 22 && fb::fifo_threshold(94500, 4) == 54 && !fb::fifo_threshold(108000, 4), "FIFO thresholds");
}

std::vector<uint8_t> edid_1024x768() {
    std::vector<uint8_t> e(128);
    const uint8_t head[] = {0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00, 0x38, 0xa3, 0x01, 0x00, 0, 0, 0, 0, 1, 20, 1, 3, 0x0e, 30, 23, 0x78, 0x0a};
    memcpy(e.data(), head, sizeof(head));
    const uint8_t dtd[18] = {0x64, 0x19, 0x00, 0x40, 0x41, 0x00, 0x26, 0x30, 0x18, 0x88, 0x36, 0x00, 0x2c, 0x01, 0x11, 0x00, 0x00, 0x18};
    memcpy(&e[54], dtd, sizeof(dtd));
    for (int i = 72; i < 126; i += 18) e[i + 3] = 0x10;
    uint8_t sum = 0;
    for (int i = 0; i < 127; ++i) sum = static_cast<uint8_t>(sum + e[i]);
    e[127] = static_cast<uint8_t>(-sum);
    return e;
}

// The EDID through the DDC lines, then the native mode at each depth: CRTC and extensions, tiles, fetches, FIFO, PLL
void test_display() {
    for (const uint8_t rev : {0, 3}) {
        open_card();
        g_where = "display";
        g_lg.rev = rev, g_lg.pitch = 0;
        g_ddc = emu::DdcSlave{}, g_ddc.edid = edid_1024x768();
        check(fb::lg_display_init(&g_lg), "display init, revision %u", rev);
        check(g_lg.base.edid_len == 128 && !memcmp(g_lg.base.edid_data, g_ddc.edid.data(), 128), "EDID through DDC, revision %u: %u bytes", rev,
              static_cast<uint32_t>(g_lg.base.edid_len));
    }
    fb::FbDev& b = g_lg.base;
    check(b.width == 1024 && b.height == 768 && b.bpp == 16 && g_lg.pitch == 2048, "preferred mode %ux%u %u bpp", b.width, b.height, b.bpp);
    for (const uint32_t depth : {8u, 15u, 16u, 24u, 32u}) {
        check(fb::lg_hw_set_mode(&b, 1024, 768, depth), "mode at depth %u", depth);
        const uint32_t cpp = fb::depth_bpp(depth) / 8, pitch = cpp == 1 ? 1024 : cpp == 2 ? 2048 : 4096, wide = pitch > 1024;
        auto C = [](uint32_t i) { return g_emu.m8(fb::cr(i)); };
        check(b.pitch == pitch && b.tex_pitch_align == pitch && g_emu.pitch() == pitch && b.fb_bytes == pitch * 768u, "depth %u: pitch %u", depth, g_emu.pitch());
        const uint32_t offset = C(0x13) | (C(0x1b) >> 4 & 1) << 8 | (C(0x1d) & 1) << 9;
        check(offset == pitch / 8 && (C(0x1b) & 0x22) == 0x22, "depth %u: offset %u", depth, offset);
        const uint32_t htotal = (C(0) | (C(0x1e) >> 7 & 1) << 8) + 5, hde = (C(1) | (C(0x1e) >> 6 & 1) << 8) + 1;
        const uint32_t vtotal = (C(6) | (C(7) & 1) << 8 | (C(7) >> 5 & 1) << 9 | (C(0x1e) >> 3 & 1) << 10) + 2;
        check(htotal == 1344 / 8 && hde == 128 && vtotal == 806, "depth %u: timing %u %u %u", depth, htotal, hde, vtotal);
        const uint32_t fetch = 1024 * cpp / 128 - 1, dttc = g_emu.m16(fb::kDttc), thr = fb::fifo_threshold(65000, cpp);
        check((dttc >> 8 & 63) == fetch && (dttc & 63) == thr && dttc >> 14 == 2 && (dttc >> 6 & 1) == (wide && (pitch < 4096 || 65 * cpp > 330)), "depth %u: DTTC %x",
              depth, dttc);
        const uint32_t tile = g_emu.m8(fb::kTile), tctl = g_emu.m16(fb::kTileCtrl), ctl = g_emu.m16(fb::kControl);
        check(tile == (2u << 6 | pitch / (wide ? 256 : 128)) && tctl == (2u << 14 | (pitch / (wide ? 256 : 128)) << 8 | 0x81 | (wide ? 0x40 : 0)) &&
                  ctl == ((cpp - 1) << 13 | (wide ? 0x800u : 0u) | 0x10),
              "depth %u: tiles %x %x %x", depth, tile, tctl, ctl);
        const uint32_t fmt = g_emu.m16(fb::kFormat), want = depth == 8 ? 0x0100 : depth == 15 ? 0x1600 : depth == 16 ? 0x1400 : depth == 24 ? 0x2400 : 0x3400;
        check(fmt == want && (g_emu.m32(fb::kVsc) & (fb::kVscNative | fb::kVscPost)) == (fb::kVscNative | fb::kVscPost), "depth %u: format %x", depth, fmt);
        uint32_t n, den, post, got;
        check(fb::pll_values(65000, n, den, post, got) && g_emu.m16(fb::kSr1e) == n && g_emu.m16(fb::kSr0e) == (den << 1 | post) && (g_emu.m8(fb::kMisc) & 0x0c) == 0x0c,
              "depth %u: VCLK3", depth);
        uint32_t pal_bad = 0;
        for (uint32_t i = 0; i < 256; ++i) pal_bad += g_emu.palette[i] != (depth == 8 ? fb::rgb332_palette(i) : i * 0x010101u);
        check(!pal_bad, "depth %u: %u palette entries", depth, pal_bad);
        // the 2D hooks take the screen's pixel size
        const uint32_t px = depth == 8 ? 0x5a : depth == 24 ? 0x777777 : cpp == 4 ? 0x123456 : 0x7bcd;
        check(cpp == 3 ? b.hw_fill_area(&b, {pitch * 2u, pitch, 3, 2}, 5, 4, 3, px) : b.hw_fill_rect(&b, pitch * 2, pitch / cpp, 3, 2, 5, 4, px), "depth %u: fill", depth);
        fb::lg_wait_idle(&b);
        uint32_t wrong = 0;
        for (uint32_t y = 0; y < 8; ++y)
            for (uint32_t x = 0; x < 12; ++x) {
                uint32_t v = 0;
                memcpy(&v, &g_emu.vram[pitch * (2 + y) + x * cpp], cpp);
                wrong += v != (x >= 3 && x < 8 && y >= 2 && y < 6 ? px : 0u);
            }
        check(!wrong, "depth %u: %u pixels of a fill", depth, wrong);
        std::fill(g_emu.vram.begin(), g_emu.vram.begin() + (1 << 20), 0);
    }
    check(!fb::lg_hw_set_mode(&b, 1280, 1024, 32) && b.depth() == 32, "no mode beyond the pitch of 4096");
    check(fb::lg_hw_set_scanout(&b, 0x300000, false), "scanout");
    auto C = [](uint32_t i) { return g_emu.m8(fb::cr(i)); };
    const uint32_t start = C(0x0d) | C(0x0c) << 8 | (C(0x1b) & 1) << 16 | (C(0x1b) >> 2 & 3) << 17 | (C(0x1d) >> 3 & 3) << 19;
    check(start == 0x300000 / 4 && !fb::lg_hw_set_scanout(&b, 0x300002, false), "scanout address %x", start);
}

// gpu-srv's question for a texture in the driver's layout
bool place(P::Texture& t, fb::BoKind kind = fb::BoKind::kTexLayout) {
    fb::BoPlace q;
    q.kind = kind, q.tex = &t, q.width = t.width, q.height = t.height, q.align = 4096;
    q.bytes = (dev()->pipe_tex_size(dev(), t) + 4095u) & ~uint64_t{4095};
    uint64_t key = 0;
    if (!q.bytes || !dev()->hw_bo_place(dev(), q, key)) return false;
    t.mem = {key, q.bytes};
    return true;
}

// Textures come and go in the heap, empty pages go back, a new pitch keeps their texels, a new one is cleared
void test_heap() {
    open_card();
    g_where = "heap";
    std::vector<P::Texture> tex;
    std::vector<std::vector<uint8_t>> data;
    auto make = [&](uint32_t i) {
        P::Texture t;
        t.fmt = i & 1 ? PipeFmt::kB5G6R5Unorm : PipeFmt::kB8G8R8A8Unorm, t.target = PipeTexTarget::k2D, t.width = 16u << rnd(4), t.height = 8u << rnd(5);
        t.levels = 1 + rnd(3), t.driver_layout = true;
        check(place(t), "place %u", i);
        return t;
    };
    P::Texture t;
    t.fmt = PipeFmt::kB8G8R8A8Unorm, t.target = PipeTexTarget::k2D, t.width = t.height = 32, t.driver_layout = true;
    check(!place(t, fb::BoKind::kTexture) && !place(t, fb::BoKind::kColor), "only textures in the driver's layout are placed");
    for (uint32_t i = 0; i < 40; ++i) {
        t = make(i);
        const uint32_t n = t.width * t.height * P::fmt_info(t.fmt).bytes;
        std::vector<uint8_t> px(n);
        for (uint8_t& v : px) v = static_cast<uint8_t>(rnd(256));
        check(dev()->pipe_tex_write(dev(), t, 0, 0, 0, 0, t.width, t.height, px.data()), "write %u", i);
        tex.push_back(t), data.push_back(px);
    }
    auto verify = [&](const char* what) {
        uint32_t bad = 0;
        for (size_t i = 0; i < tex.size(); ++i) {
            if (!tex[i].mem.size) continue;
            std::vector<uint8_t> back(data[i].size());
            bad += !dev()->pipe_tex_read(dev(), tex[i], 0, 0, 0, 0, tex[i].width, tex[i].height, back.data()) || back != data[i];
        }
        check(!bad, "%s: %u textures differ", what, bad);
    };
    verify("written");
    const uint64_t full = g_taken;
    for (size_t i = 0; i < tex.size(); i += 2) dev()->hw_bo_unplace(dev(), tex[i].mem.vram, tex[i].mem.size), tex[i].mem.size = 0;
    verify("half freed");
    uint32_t dirty = 0;
    for (size_t i = 0; i < tex.size(); i += 2) { // in the lines of the freed ones
        P::Texture n = tex[i];
        check(place(n), "place again %u", static_cast<uint32_t>(i));
        std::vector<uint8_t> back(size_t{n.width} * n.height * P::fmt_info(n.fmt).bytes, 1);
        dirty += !dev()->pipe_tex_read(dev(), n, 0, 0, 0, 0, n.width, n.height, back.data()) || std::any_of(back.begin(), back.end(), [](uint8_t b) { return b; });
        dev()->hw_bo_unplace(dev(), n.mem.vram, n.mem.size);
    }
    check(!dirty, "%u of 20 new textures not cleared", dirty);
    verify("cleared new ones");
    check(fb::lg_hw_set_mode(dev(), 1024, 768, 32) && g_lg.pitch == 4096, "pitch 4096");
    verify("pitch 4096");
    check(fb::lg_hw_set_mode(dev(), 1024, 768, 8) && g_lg.pitch == 1024, "pitch 1024");
    verify("pitch 1024");
    for (size_t i = 1; i < tex.size(); i += 2) dev()->hw_bo_unplace(dev(), tex[i].mem.vram, tex[i].mem.size), tex[i].mem.size = 0;
    while (dev()->hw_vram_reclaim(dev())) {}
    check(!g_taken && g_lg.tex.size() == 0 && !fb::laguna::tex_count(&g_lg), "all pages back: %lu KiB of %lu KiB still taken", static_cast<unsigned long>(g_taken >> 10), static_cast<unsigned long>(full >> 10));
}

// What the hardware has not is named
void test_notes() {
    open_card();
    const P::Texture tex = make_texture(PipeTexTarget::k2D, 32, 32, PipeFmt::kB8G8R8A8Unorm, 6, kTexAt);
    const P::Texture small = make_texture(PipeTexTarget::k2D, 8, 8, PipeFmt::kB8G8R8A8Unorm, 1, kTexAt + kTexRoom);
    const P::Texture npot = make_texture(PipeTexTarget::k2D, 24, 24, PipeFmt::kB8G8R8A8Unorm, 1, kTexAt + 2 * kTexRoom);
    auto count = [] { return g_lg.triangles; };
    using F = abi::PipeBlendFactor;
    auto run = [&](const char* name, const P::Texture* t, auto&& set) { expect_note(name, t, count, set); };
    run("blend factor", nullptr, [](P::State& s, P::Fixed&) { s.blend[0].src_rgb = s.blend[0].src_a = F::kDstColor; });
    run("blend equation", nullptr, [](P::State& s, P::Fixed&) {
        s.blend[0].src_rgb = F::kSrcAlpha, s.blend[0].dst_rgb = F::kOneMinusSrcAlpha, s.blend[0].eq_rgb = abi::PipeBlendEq::kSubtract;
    });
    run("stencil", nullptr, [](P::State& s, P::Fixed&) { s.ds.stencil = true; });
    run("polygon stipple", nullptr, [](P::State& s, P::Fixed&) { s.rs.flags |= abi::kPipeRsPolyStipple; });
    run("logic operation", nullptr, [](P::State& s, P::Fixed&) { s.blend[0].logic = true, s.blend[0].logic_op = abi::PipeLogicOp::kXor; });
    run("colour mask", nullptr, [](P::State& s, P::Fixed&) { s.blend[0].color_mask = 5; });
    run("alpha test", nullptr, [](P::State&, P::Fixed& f) { f.alpha_func = PipeCompare::kLess, f.alpha_ref = 0.5f; });
    run("fog with blending", nullptr, [](P::State& s, P::Fixed& f) {
        s.blend[0].src_rgb = F::kSrcAlpha, s.blend[0].dst_rgb = F::kOneMinusSrcAlpha, f.fog = abi::PipeFog::kLinear;
    });
    run("depth buffer format", nullptr, [](P::State& s, P::Fixed&) { s.ds.depth_test = true; });
    run("texture environment", &tex, [](P::State&, P::Fixed& f) { classic_env(f.unit[0].env, kBlendEnv, 1); });
    run("trilinear filter", &tex, [](P::State& s, P::Fixed&) {
        s.tex[1][0].samp.mip = abi::PipeMipFilter::kLinear, s.tex[1][0].samp.min = s.tex[1][0].samp.mag = abi::PipeFilter::kNearest;
    });
    run("texture level of detail per triangle", &tex, [](P::State& s, P::Fixed&) { s.tex[1][0].samp.mip = abi::PipeMipFilter::kNearest; });
    run("GL_CLAMP with a linear filter", &tex, [](P::State& s, P::Fixed&) { s.tex[1][0].samp.wrap[0] = abi::PipeWrap::kClamp; });
    run("repeat of a texture that is not a power of two", &npot, [](P::State& s, P::Fixed&) { s.tex[1][0].samp.min = s.tex[1][0].samp.mag = abi::PipeFilter::kNearest; });
    run("bilinear filter of a level below 16 texels", &small, [](P::State&, P::Fixed&) {});
}

// Packets after a mode change, a lockup free run of many draws
void test_many() {
    open_card();
    g_where = "many";
    auto f = std::make_unique<P::Fixed>();
    std::unique_ptr<P::State> st(new_state(*f));
    st->ncolor = 1, st->color[0] = window(PipeFmt::kB5G6R5Unorm, kColorAt);
    Triangles tri;
    random_triangles(tri, 50, 0, *st, false, false, false);
    for (uint32_t i = 0; i < 20; ++i) {
        check(dev()->draw_tris(dev(), *st, tri.b), "draw");
        g_rig.finish();
    }
    check(g_lg.lockups == 0 && g_emu.triangles >= 1000, "%u lockups, %u primitives", static_cast<uint32_t>(g_lg.lockups), static_cast<uint32_t>(g_emu.triangles));
}

// CL-GD5464 (00d4, swapped BAR0=MMIO / BAR1=FB) and CL-GD5464BD (00d5, BAR0=FB / BAR1=MMIO):
// BAR mapping, MMIO window size, tile addressing, DTTC tiles-per-line without TILECTRL or 5465 post steps,
// non-inverted DDC on rev 0, 24 bpp 3-line scanout alignment, 2D fills/copies, and 3D triangles.
void test_5464() {
    g_where = "5464/5464BD";
    // Device IDs, BAR mapping and MMIO sizes
    check(!fb::supported_device(fb::kDev5462) && fb::supported_device(fb::kDev5464) &&
              fb::supported_device(fb::kDev5464Bd) && fb::supported_device(fb::kDev5465),
          "supported Laguna device IDs");
    uint32_t fb_bar = 99, mmio_bar = 99;
    fb::bar_indices(fb::kDev5464, fb_bar, mmio_bar);
    check(fb_bar == 1 && mmio_bar == 0 && fb::min_mmio_size(fb::kDev5464) == fb::kMmioSize5464,
          "5464 swapped BAR0=MMIO (32K) / BAR1=FB");
    fb::bar_indices(fb::kDev5464Bd, fb_bar, mmio_bar);
    check(fb_bar == 0 && mmio_bar == 1 && fb::min_mmio_size(fb::kDev5464Bd) == fb::kMmioSize5464,
          "5464BD BAR0=FB / BAR1=MMIO (32K)");
    fb::bar_indices(fb::kDev5465, fb_bar, mmio_bar);
    check(fb_bar == 0 && mmio_bar == 1 && fb::min_mmio_size(fb::kDev5465) == fb::kMmioSize,
          "5465 BAR0=FB / BAR1=MMIO (40K)");

    // Tile physical address divergence past page 512 (4-way interleave, pitch 2048 -> 256B x 8 tiles, tpl=8)
    open_card(fb::kDev5465);
    check(fb::lg_hw_set_mode(&g_lg.base, 1024, 768, 16) && g_lg.pitch == 2048, "5465 pitch 2048");
    const uint32_t a65_lo = fb::tile_phys_addr(&g_lg, 512, 16);   // xt=2, yt=2, page=2, bank=0
    const uint32_t a65_hi = fb::tile_phys_addr(&g_lg, 256, 2048); // xt=1, yt=256, page=513 -> bank=5
    open_card(fb::kDev5464);
    check(fb::lg_hw_set_mode(&g_lg.base, 1024, 768, 16) && g_lg.pitch == 2048, "5464 pitch 2048");
    const uint32_t a64_lo = fb::tile_phys_addr(&g_lg, 512, 16);
    const uint32_t a64_hi = fb::tile_phys_addr(&g_lg, 256, 2048);
    // 5464: tile = ((256>>2)*8)<<2 + (1<<2) + ((1+256)&3) = 2048 + 4 + 1 = 2053 -> 2053*2048 = 0x402800
    // 5465: page = (256/4)*8 + 1 = 513, bank = (513>>9)*4 + (257%4) = 5 -> (5<<20) + (1<<11) = 0x500800
    check(a64_lo == 8u * 2048u && a65_lo == 2u * 2048u, "tile addr low: 5464=%x 5465=%x", a64_lo, a65_lo);
    check(a64_hi == 2053u * 2048u && a65_hi == ((5u << 20) + (1u << 11)), "tile addr high: 5464=%x 5465=%x", a64_hi, a65_hi);

    for (const uint16_t dev_id : {fb::kDev5464, fb::kDev5464Bd}) {
        open_card(dev_id);
        g_where = dev_id == fb::kDev5464 ? "CL-GD5464" : "CL-GD5464BD";
        // DDC on rev 0 is NOT inverted on 5464 / 5464BD (only 5465 rev 0 inverts)
        g_lg.rev = 0, g_lg.pitch = 0;
        g_ddc = emu::DdcSlave{}, g_ddc.edid = edid_1024x768();
        check(fb::lg_display_init(&g_lg), "%s: display init rev 0", g_where.c_str());
        check(g_lg.base.edid_len == 128 && !memcmp(g_lg.base.edid_data, g_ddc.edid.data(), 128),
              "%s: EDID non-inverted on rev 0", g_where.c_str());
        // Mode set at every depth with rev=2 to confirm kCtlRev2 & 5465 post steps stay off
        g_lg.rev = 2;
        fb::FbDev& b = g_lg.base;
        for (const uint32_t depth : {8u, 15u, 16u, 24u, 32u}) {
            check(fb::lg_hw_set_mode(&b, 1024, 768, depth), "%s: mode depth %u", g_where.c_str(), depth);
            const uint32_t cpp = fb::depth_bpp(depth) / 8, pitch = cpp == 1 ? 1024 : cpp == 2 ? 2048 : 4096;
            const bool wide = pitch > 1024;
            const uint32_t tiles = pitch / (wide ? 256u : 128u);
            const uint32_t dttc = g_emu.m16(fb::kDttc), thr = fb::fifo_threshold(65000, cpp);
            check((dttc >> 8 & 63u) == tiles && (dttc & 63u) == thr && (dttc >> 14) == 2u && ((dttc >> 6) & 1u) == (wide ? 1u : 0u),
                  "%s depth %u: DTTC %x (want tiles=%u thr=%u wide=%u)", g_where.c_str(), depth, dttc, tiles, thr, wide ? 1u : 0u);
            check(g_emu.m16(fb::kControl) == ((cpp - 1u) << 13 | (wide ? fb::kCtlTile256 : 0u)),
                  "%s depth %u: CONTROL %x (no kCtlRev2)", g_where.c_str(), depth, g_emu.m16(fb::kControl));
            check((g_emu.m32(fb::kVsc) & (fb::kVscNative | fb::kVscPost)) == fb::kVscNative,
                  "%s depth %u: VSC %x (no kVscPost)", g_where.c_str(), depth, g_emu.m32(fb::kVsc));
            if (depth == 24) {
                check(!fb::lg_hw_set_scanout(&b, pitch, false), "%s 24bpp: 1-line scanout rejected", g_where.c_str());
                check(fb::lg_hw_set_scanout(&b, pitch * 3u, false), "%s 24bpp: 3-line scanout accepted", g_where.c_str());
                check(fb::lg_hw_set_scanout(&b, 0, false), "%s 24bpp: reset scanout 0", g_where.c_str());
            }
            // 2D fill + copy check
            const uint32_t px = depth == 8 ? 0x3c : depth == 24 ? 0x555555 : cpp == 4 ? 0x2468ac : 0x5a5a;
            check(cpp == 3 ? b.hw_fill_area(&b, {pitch * 2u, pitch, 4, 2}, 6, 4, 3, px) : b.hw_fill_rect(&b, pitch * 2u, pitch / cpp, 4, 2, 6, 4, px),
                  "%s depth %u: 2D fill", g_where.c_str(), depth);
            check(cpp == 3 ? b.hw_copy_area(&b, {pitch * 2u, pitch, 14, 2}, {pitch * 2u, pitch, 4, 2}, 6, 4, 3)
                           : b.hw_blit_2d(&b, pitch * 2u, pitch * 2u, pitch / cpp, 14, 2, 4, 2, 6, 4),
                  "%s depth %u: 2D copy", g_where.c_str(), depth);
            fb::lg_wait_idle(&b);
            uint32_t bad = 0;
            for (uint32_t y = 2; y < 6; ++y)
                for (uint32_t x = 14; x < 20; ++x) {
                    uint32_t v = 0;
                    memcpy(&v, &g_emu.vram[pitch * (2 + y) + x * cpp], cpp);
                    bad += v != px;
                }
            check(!bad, "%s depth %u: 2D copy verified (%u bad)", g_where.c_str(), depth, bad);
            std::fill(g_emu.vram.begin(), g_emu.vram.begin() + (1 << 20), 0);
        }
        // 3D draw on 5464 / 5464BD with depth + texture
        check(fb::lg_hw_set_mode(&b, 1024, 768, 32) && g_lg.pitch == 4096, "%s: 3D mode", g_where.c_str());
        const P::Texture tex = make_texture(PipeTexTarget::k2D, 32, 32, PipeFmt::kB5G6R5Unorm, 1, kTexAt);
        auto f = std::make_unique<P::Fixed>();
        std::unique_ptr<P::State> st(new_state(*f));
        st->ncolor = 1, st->color[0] = window(PipeFmt::kB8G8R8A8Unorm, kColorAt);
        st->zs = window(PipeFmt::kZ16Unorm, kDepthAt);
        st->ds.depth_test = st->ds.depth_write = true;
        f->unit[0].flags = abi::kPipeEnvEnable, classic_env(f->unit[0].env, kModulateEnv, 1);
        st->tex[1][0].tex = tex, st->tex[1][0].samp.mip = abi::PipeMipFilter::kNone;
        Triangles tri;
        random_triangles(tri, 20, 1, *st, false, false, false);
        const uint64_t before = g_emu.triangles;
        check(dev()->draw_tris(dev(), *st, tri.b), "%s: 3D textured+Z draw", g_where.c_str());
        g_rig.finish();
        check(g_emu.triangles > before && g_emu.pixels > 0 && g_lg.lockups == 0,
              "%s: 3D rendered %lu prims, %lu pixels", g_where.c_str(),
              static_cast<unsigned long>(g_emu.triangles - before), static_cast<unsigned long>(g_emu.pixels));
    }
}

} // namespace

int main(int argc, char** argv) {
    const uint32_t rounds = argc > 1 ? static_cast<uint32_t>(atoi(argv[1])) : 300;
    g_seed = argc > 2 ? strtoull(argv[2], nullptr, 0) : 1;
    g_mem = reinterpret_cast<uint8_t*>(g_vram.data()), g_mem_size = g_vram.size() * sizeof(g_vram[0]);
    test_pll(), test_display(), test_5464(), test_heap(), test_notes(), test_many();
    open_card();
    test_upload(), test_levels(), test_2d(rounds), test_render_to_texture(rounds), test_pictures(rounds), test_max_lod();
    printf("LAGUNA TEST %s (%d checks, %d failed)\n", g_fail ? "FAIL" : "PASS", g_pass + g_fail, g_fail);
    fflush(stdout);
    _Exit(g_fail ? 1 : 0);
}
