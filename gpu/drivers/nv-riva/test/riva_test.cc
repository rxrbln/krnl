// Host test of the RIVA 128 to GeForce4 driver: the push buffer or PIO methods it writes run on a model of the card
// (RIVA 128ZX, TNT2, GeForce 256, GeForce2 MX, GeForce4 MX, GeForce3 and GeForce4 Ti) and give the picture the software pipe draws from the same
// state and triangles; mode setting, PLL and DDC against the registers; the vertex slot results of nv03-3dtest
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#define main fixed_main
#include "gpu-srv/test/fixed_test.cc"
#undef main
#include "drivers/nv-riva/driver.cc"
#include "drivers/nv-riva/riva_display.cc"
#include "drivers/nv-riva/riva_3d.cc"
#include "drivers/nv-riva/riva_celsius.cc"
#include "drivers/nv-riva/riva_kelvin.cc"
#include "drivers/nv-riva/riva_tile.cc"
#include "drivers/nv-riva/test/emu.h"
#include "drivers/nv-riva/riva_nv3.cc"
#include "drivers/nv-riva/riva_nv3_3d.cc"
#include "drivers/nv-riva/test/emu_nv3.h"
#include "drivers/nv-riva/test/emu_celsius.h"
#include "drivers/nv-riva/test/emu_kelvin.h"
#include "drivers/common/test/fixed_driver.h"

extern "C" {
char __user_image_end[16]; // for the probe, which is not part of this test
}

static emu::Card g_emu;
static emu::Nv3Card g_emu3;
static bool g_drop_native_pitch = false;
static bool g_nv03 = false; // the registers are g_emu3's
static emu::DdcSlave g_ddc; // the monitor on the DDC lines
static emu::Celsius g_celsius;
static emu::Kelvin g_kelvin;

namespace fb::riva {
constexpr uintptr_t kRegs = 0x10000000;
uint32_t r32(uintptr_t base, uintptr_t off) {
    const auto at = static_cast<uint32_t>(base + off - kRegs);
    return g_nv03 ? g_emu3.read(at) : g_emu.read(at);
}
void w32(uintptr_t base, uintptr_t off, uint32_t v) {
    const auto at = static_cast<uint32_t>(base + off - kRegs);
    g_nv03 ? g_emu3.write(at, v) : g_emu.write(at, v);
}
uint8_t r8(uintptr_t base, uintptr_t off) {
    const auto at = static_cast<uint32_t>(base + off - kRegs);
    return g_nv03 ? g_emu3.read8(at) : g_emu.read8(at);
}
void w8(uintptr_t base, uintptr_t off, uint8_t v) {
    const auto at = static_cast<uint32_t>(base + off - kRegs);
    if (g_drop_native_pitch && at == kPrmcio + 0x3d5 && g_emu.cr_i == 0x13 && v == 0xc0) return;
    g_nv03 ? g_emu3.write8(at, v) : g_emu.write8(at, v);
}
} // namespace fb::riva

namespace {

using fb::riva::g_riva;
namespace R = fb::riva;

uint32_t g_chipset = 0x05;
uint64_t g_base_seed = 1;
// RIVA_NOTES: the noted states of each card and how often, with FIXED_CLOSEST the draws of all of them
const bool g_count_notes = getenv("RIVA_NOTES") != nullptr;
std::map<std::string, uint32_t> g_note_counts;
void count_note(const fb::FbDev* d, const char* mode) {
    on_missing(d, mode);
    if (g_count_notes) ++g_note_counts[mode];
}
void print_notes() {
    for (const auto& [mode, n] : g_note_counts) printf("  note %6u  %s\n", n, mode.c_str());
    g_note_counts.clear();
}
bool kelvin() { return g_chipset >= 0x20; }
bool celsius() { return g_chipset >= 0x10 && g_chipset < 0x20; }
uint32_t vram_size() { return (kelvin() ? 64u : 16u) << 20; } // the hierarchical depth buffer of NV25 below the cursor

const char* card_name() {
    return g_chipset == 0x03 ? "RIVA 128ZX" : g_chipset < 0x10 ? "TNT2" : g_chipset == 0x10 ? "GeForce 256" : g_chipset < 0x17 ? "GeForce2 MX" : g_chipset < 0x20 ? "GeForce4 MX" : g_chipset == 0x20 ? "GeForce3" : "GeForce4 Ti";
}
void open_nv3();

// test_env: the combiner words the draw path emits, through the class model's stages and final combiner
template <class M> bool fragment_tcl(M& md, void (*methods)(const fb::FbDev*, const P::Fixed&, uint32_t, uint32_t*), const P::State& st, uint32_t units,
                                     const emu::Color& primary, const emu::Color* tex, emu::Color& out) {
    md.c = &g_emu;
    std::fill(md.m.begin(), md.m.end(), 0u);
    methods(dev(), *st.ff, units, md.m.data());
    if (!md.combiners_ok()) return false;
    typename M::Regs g;
    for (int k = 0; k < 4; ++k) {
        g.r[emu::TC::kRcPrimary].c[k] = primary.c[k];
        for (uint32_t u = 0; u < g_rig.units; ++u) g.r[emu::TC::kRcTexture0 + u].c[k] = tex[u].c[k];
    }
    md.combine(g);
    double o[4];
    md.final(g, o);
    for (int k = 0; k < 4; ++k) out.c[k] = o[k];
    return true;
}

// NV04: the combiner words of the draw path through the model's two stages, each rounded to 8 bits
bool fragment_nv04(const P::State& st, uint32_t units, const emu::Color& primary, const emu::Color* tex, emu::Color& out) {
    std::vector<uint32_t> m(0x400 / 4);
    R::nv04_combiner_methods(dev(), *st.ff, units, m.data());
    using Rgba = emu::Card::Rgba;
    auto to8 = [](const emu::Color& c) {
        Rgba o;
        for (int k = 0; k < 4; ++k) o.c[k] = static_cast<uint32_t>(std::lround(c.c[k] * 255));
        return o;
    };
    Rgba src[8] = {}, c = to8(primary);
    src[R::kCbConstant] = emu::Card::argb(m[R::kTriFactor / 4]), src[R::kCbPrimary] = c;
    src[R::kCbTexture0] = to8(tex[0]), src[R::kCbTexture1] = to8(tex[1]);
    double prim[4];
    for (int k = 0; k < 4; ++k) prim[k] = c.c[k];
    for (uint32_t s = 0; s < 2; ++s) {
        src[R::kCbPrevious] = c;
        for (int k = 0; k < 3; ++k) c.c[k] = g_emu.combine(m[R::tri_combine_c(s) / 4], s, k, src, prim);
        c.c[3] = g_emu.combine(m[R::tri_combine_a(s) / 4], s, 3, src, prim);
    }
    for (int k = 0; k < 4; ++k) out.c[k] = c.c[k] / 255.0;
    return true;
}

// NV04: COMBINE_COLOR and COMBINE_ALPHA make MAP(a0 a1 + a2 a3) of ZERO, CONSTANT (one COMBINE_FACTOR for both
// stages), PRIMARY, PREVIOUS, TEXTURE0 and 1, each inverted or (colour) its alpha; MAP identity, x2, x4, -0.5 and
// (x - 0.5) x 2 (nv4_3d.xml:39-56, 271-297): no SUBTRACT, DOT3, ADD_SIGNED at x4, nor two units of two constants
bool env_noted_nv04(const P::Fixed& f, uint32_t units) {
    bool constant[2] = {};
    for (uint32_t u = 0; u < 2; ++u) {
        if (!(units >> u & 1)) continue;
        const abi::PipeTexEnv& e = f.unit[u].env;
        for (int a = 0; a < 2; ++a) {
            const auto op = static_cast<PipeEnvOp>(a ? e.op_a : e.op_rgb);
            const uint32_t shift = a ? e.shift_a : e.shift_rgb, *src = a ? e.src_a : e.src_rgb;
            if (op == PipeEnvOp::kSubtract || op == PipeEnvOp::kDot3Rgb || op == PipeEnvOp::kDot3Rgba || (op == PipeEnvOp::kAddSigned && shift == 2)) return true;
            const uint32_t n = op == PipeEnvOp::kReplace ? 1 : op == PipeEnvOp::kInterpolate ? 3 : 2;
            for (uint32_t k = 0; k < n; ++k) constant[u] |= src[k] == static_cast<uint32_t>(abi::PipeEnvSrc::kConstant);
        }
    }
    return constant[0] && constant[1] && argb(f.unit[0].env.constant) != argb(f.unit[1].env.constant);
}

void open_card(const abi::PciDevInfo* panel = nullptr) {
    g_nv03 = g_chipset == 0x03;
    if (g_nv03) return open_nv3();
    g_emu = emu::Card{};
    g_emu.chipset = g_chipset, g_emu.ddc = &g_ddc;
    const uint32_t kVram = vram_size();
    g_emu.vram.assign(kVram, 0), std::fill(g_vram.begin(), g_vram.end(), 0);
    g_celsius = emu::Celsius{}, g_kelvin = emu::Kelvin{};
    if (kelvin()) g_kelvin.attach(g_emu);
    else if (celsius()) g_celsius.attach(g_emu);
    g_emu.error = [](const std::string& s) { check(false, "card: %s (%s)", s.c_str(), g_where.c_str()); };
    if (const char* e = getenv("RIVA_DBG")) { // scene,x,y
        static std::string scene;
        static int dx, dy;
        char buf[64];
        if (sscanf(e, "%63[^,],%d,%d", buf, &dx, &dy) == 3) scene = std::string("scene ") + buf;
        g_emu.dbg = [](int x, int y) { return x == dx && y == dy && g_where.size() >= scene.size() && g_where.compare(g_where.size() - scene.size(), scene.size(), scene) == 0; };
    }
    // 13.5 MHz crystal, 64 bit SDRAM at 150 MHz, core at 125 MHz
    g_emu.reg[R::kPextdevBoot0 / 4] = 0, g_emu.reg[R::kPfbCfg1 / 4] = 0x00000032, g_emu.reg[R::kPfbCfg0 / 4] = 0;
    if (kelvin()) g_emu.reg[R::kPfbZcompTags / 4] = 0x7fff; // tags of Z compression: a guess of the model
    g_emu.reg[R::kPramdacMpll / 4] = 1u << 16 | 200u << 8 | 9, g_emu.reg[R::kPramdacNvpll / 4] = 1u << 16 | 250u << 8 | 13;
    R::RivaDev& d = g_riva;
    d = R::RivaDev{};
    d.regs = R::kRegs, d.chipset = g_chipset, d.vram = kVram, d.crystal = 13500, d.has_3d = true;
    d.push_off = kVram - R::kRaminReserve - R::push_bytes(&d), d.scratch_off = d.push_off - R::kScratchBytes, d.cursor_off = d.scratch_off - R::kCursorBytes;
    d.bar1 = kVram;
    if (const uint32_t hz = R::kelvin_hierz_bytes(&d)) d.hierz_off = (d.cursor_off - hz) & ~4095u;
    d.base.name = "nv-riva", d.base.pixels = reinterpret_cast<volatile uint32_t*>(g_emu.vram.data());
    d.base.mode_missing = count_note;
    if (panel) {
        g_emu.reg[R::kPramdacVpll / 4] = 0x123456;
        g_emu.cr[0x28] = 0x83;
        check(R::adopt_panel(&d, *panel), "NV28M firmware mode");
        return;
    }
    R::init_card(&d, 0);
    d.base.width = kW, d.base.height = kH, d.base.pitch = kW * 4, d.base.set_depth(32);
    g_rig.name = card_name(), g_rig.dev = &d.base, g_rig.vram = &g_emu.vram, g_rig.units = 2;
    g_rig.tiled_color = g_chipset >= 0x10 && !getenv("RIVA_LINEAR");
    g_rig.color_fmts = {PipeFmt::kB8G8R8A8Unorm, PipeFmt::kB5G6R5Unorm}, g_rig.persp_mip = true, g_rig.second_at = 12 << 20;
    g_rig.lod_clamps = g_rig.lod_bias = true, g_rig.bias_below = g_rig.bias_above = 8;
    g_rig.mixed_clamps = true, g_rig.stipple4 = false; // a constant colour of each unit in software
    g_rig.classics = 1u << kModulateEnv | 1u << kReplaceEnv | 1u << kDecal | 1u << kBlendEnv | 1u << kAddEnv;
    g_rig.depth_for = [](PipeFmt c) { return P::fmt_info(c).bytes == 4 ? PipeFmt::kZ24UnormS8Uint : PipeFmt::kZ16Unorm; };
    // Filtered texels and the first stage's result are rounded to 8 bits: an alpha half a step off each time, so the
    // alpha test of pixels within a step of the reference is the card's to decide
    g_rig.vertex_color_bits = 7;
    // GL_CLAMP takes the border colour into a linear filter: edge clamps where the scene filters linearly. The +0.5
    // of *_MIPMAP_NEAREST moves the switch to minification by half a level: one filter for both there
    g_rig.scene = [](P::State& st, P::Fixed&) {
        for (uint32_t u = 0; u < 2; ++u) {
            P::Sampler& s = st.tex[1][u].samp;
            if (s.mip == abi::PipeMipFilter::kNearest) s.min = s.mag;
            const bool linear = s.mag == abi::PipeFilter::kLinear || fb::tnl::min_filter(s) == abi::PipeFilter::kLinear;
            for (abi::PipeWrap& w : s.wrap)
                if (w == abi::PipeWrap::kClamp && linear) w = abi::PipeWrap::kClampToEdge;
        }
    };
    // each combiner stage rounds its registers to 1/255; INTERPOLATE at scale 4 in the last of four stages takes the
    // earlier stages' rounding eight times: 6.3/255 measured (300 rounds), a step more
    g_rig.place = nullptr, g_rig.fragment = fragment_nv04, g_rig.env_noted = env_noted_nv04, g_rig.env_error = 7.3 / 255;
    // NV04: the first stage's 8 bit result in both products of the second at scale 4: 4.2/255 measured, a step more
    if (g_chipset < 0x10) g_rig.env_error = 5.2 / 255;
    if (celsius() || kelvin()) g_rig.env_noted = nullptr; // every environment exact
    if (celsius()) { // two units with register combiners, every environment, a colour each
        g_rig.one_env_color = false, g_rig.classics = ~0u, g_rig.bias_below = g_rig.bias_above = 16;
        // GL_CLAMP takes a border colour celsius has none of; the model sums the colours after the interpolators rounded them
        g_rig.scene = [](P::State& st, P::Fixed& f) {
            for (uint32_t u = 0; u < 2; ++u) {
                P::Sampler& s = st.tex[1][u].samp;
                const bool linear = s.mag == abi::PipeFilter::kLinear || fb::tnl::min_filter(s) == abi::PipeFilter::kLinear;
                for (abi::PipeWrap& w : s.wrap)
                    if (w == abi::PipeWrap::kClamp && linear) w = abi::PipeWrap::kClampToEdge;
            }
            if (st.blend[0].logic) f.frag_flags &= ~abi::kPipeFragColorSum;
        };
        g_rig.fragment = [](const P::State& st, uint32_t units, const emu::Color& primary, const emu::Color* tex, emu::Color& out) {
            static emu::Celsius md;
            return fragment_tcl(md, R::celsius::combiner_methods, st, units, primary, tex, out);
        };
    }
    if (kelvin()) { // four units with register combiners, every environment, a colour each, the polygon stipple
        g_rig.units = 4, g_rig.one_env_color = false, g_rig.classics = ~0u, g_rig.bias_below = g_rig.bias_above = 16, g_rig.cube_levels = true;
        g_rig.slice_targets = false; // 3D levels are swizzled boxes, no layout of the render targets
        // the model sums the colours after the interpolators rounded them to 8 bits: a logic operation turns that step into other bits
        g_rig.scene = [](P::State& st, P::Fixed& f) {
            if (st.blend[0].logic) f.frag_flags &= ~abi::kPipeFragColorSum;
        };
        // a depth buffer keeps its format, as gpu-srv allocates them: Z16 apart from the compressed Z24S8 one
        g_rig.place = [](P::Surface& s) {
            if (s.fmt == PipeFmt::kZ16Unorm && s.mem.vram == g_rig.depth_at) s.mem.vram += 1u << 20;
        };
        g_rig.fragment = [](const P::State& st, uint32_t units, const emu::Color& primary, const emu::Color* tex, emu::Color& out) {
            static emu::Kelvin md;
            return fragment_tcl(md, R::kelvin::combiner_methods, st, units, primary, tex, out);
        };
    }
    g_rig.caps = {}, d.base.pipe_caps(dev(), g_rig.caps);
    g_rig.open = [] { open_card(); };
    g_rig.finish = [] {
        R::riva_wait_idle(dev());
        check(!g_emu.busy && !g_riva.dead, "%s: engine not idle", g_where.c_str());
    };
    g_rig.counts = [] {
        char s[200];
        auto n = [](uint64_t v) { return static_cast<unsigned long>(v); };
        snprintf(s, sizeof(s), "%lu triangles, %lu kicks, %lu push words, %lu fills, %lu blits, %lu 3D clears, %lu compressed depth regions", n(g_emu.triangles),
                 n(g_emu.kicks), n(g_emu.words), n(g_emu.fills), n(g_emu.blits), n(g_riva.clears_3d), n(g_emu.zcomp_on));
        return std::string(s);
    };
}

// The VPLL for every clock within 0.5 %, inside the VCO range
void test_pll() {
    uint32_t bad = 0, worst = 0;
    for (const uint32_t crystal : {13500u, 14318u}) {
        for (uint32_t khz = 20000; khz <= 300000; khz += 250) {
            uint32_t pll = 0;
            const uint32_t got = R::vpll_calc(khz, crystal, pll);
            const uint32_t m = pll & 0xff, n = pll >> 8 & 0xff, p = pll >> 16;
            const uint32_t vco = crystal * n / m;
            worst = std::max(worst, static_cast<uint32_t>(std::abs(static_cast<int>(got) - static_cast<int>(khz)) * 10000ull / khz));
            bad += !got || vco < 128000 || vco > 350000 || p > 4 || (vco >> p) != got;
        }
    }
    check(!bad && worst <= 50, "VPLL: %u bad settings, largest error %u/10000", bad, worst);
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

void test_panel() {
    abi::PciDevInfo p{};
    p.fb_boot_bar = 1, p.fb_boot_bpp = 32, p.fb_boot_pitch = 4096;
    p.fb_boot_width = 1024, p.fb_boot_height = 768, p.bar[1].map_size = vram_size();
    open_card(&p);
    auto& b = g_riva.base;
    check(b.width == 1024 && b.height == 768 && b.pitch == 4096 && b.fb_bytes == (3u << 20), "preserved VBE size");
    check(!b.hw_set_mode && !b.hw_set_scanout && b.hw_2d_accel && b.hw_3d_accel, "fixed scanout with acceleration");
    fb::ColorSurf c;
    c.fmt = PipeFmt::kB8G8R8A8Unorm, c.width = 1024, c.height = 768;
    check(!b.color_layout(&b, c) && !b.color_show(&b, c, false), "linear presentation on fixed scanout");
    c.width = 512;
    check(b.color_layout(&b, c) && !c.shows, "offscreen tiles remain available");
    check(b.hw_fill_rect(&b, 0, 1024, 3, 2, 5, 4, 0x123456), "panel fill");
    R::riva_wait_idle(&b);
    check(b.pixels[2 * 1024 + 3] == 0x123456 && !g_riva.lockups, "panel fill completed");
    check(g_emu.cr[0x28] == 0x83 && g_emu.reg[R::kPramdacVpll / 4] == 0x123456, "kept panel routing and VPLL");
    constexpr unsigned fp = 0x682800 / 4;
    g_emu.reg[fp] = 1199, g_emu.reg[fp + 1] = 1234, g_emu.reg[fp + 8] = 1919, g_emu.reg[fp + 9] = 2183;
    g_emu.reg[fp + 18] = 0x10100000;
    g_emu.cr[0x11] = 0x89, g_emu.cr[0x33] = 0x31;
    g_emu.cr[0x53] = 0x0a, g_emu.cr[0x54] = 2;
    check(!R::native_panel(&g_riva), "reject untied heads");
    g_emu.cr[0x44] = 7;
    g_riva.bar1 = 3u << 20;
    check(!R::native_panel(&g_riva), "reject native scanout beyond BAR1");
    g_riva.bar1 = vram_size();
    g_emu.reg[fp + 8] = 1679;
    check(!R::native_panel(&g_riva) && b.width == 1024, "leave other LCD timings alone");
    g_emu.reg[fp + 8] = 1919;
    uint8_t old_cr[256];
    memcpy(old_cr, g_emu.cr, sizeof(old_cr));
    g_drop_native_pitch = true;
    check(!R::native_panel(&g_riva) && b.width == 1024 && b.pitch == 4096 && !memcmp(old_cr, g_emu.cr, sizeof(old_cr)),
          "restore the complete VBE raster after a rejected pitch");
    g_drop_native_pitch = false;
    g_emu.reg[fp + 0x8c / 4] = 0x10000887;
    check(!R::native_panel(&g_riva) && !memcmp(old_cr, g_emu.cr, sizeof(old_cr)) && g_emu.reg[fp + 18] == 0x10100000,
          "reject stale 1024-pixel source even with correct pitch");
    g_emu.reg[fp + 0x8c / 4] = 0x10001000;
    check(R::native_panel(&g_riva) && b.width == 1920 && b.height == 1200 && b.pitch == 7680 && b.fb_bytes == 9216000, "native WUXGA");
    check(g_emu.cr[1] == 239 && g_emu.cr[0x12] == 0xaf && g_emu.cr[0x13] == 0xc0 && (g_emu.cr[0x19] & 0xe0) == 0x60, "native raster and stride");
    check((g_emu.cr[0x11] & 0x80) && g_emu.cr[0x33] == 0x31 && !g_emu.cr[0x53] && !g_emu.cr[0x54] &&
          g_emu.reg[fp + 18] == 0x10100200 &&
          g_emu.reg[R::kPramdacVpll / 4] == 0x123456, "unlock native timings, preserve routing, protection and clock");
    fb::ColorSurf back{};
    back.width = 1920, back.height = 1200, back.fmt = PipeFmt::kB8G8R8A8Unorm;
    check(!b.color_layout(&b, back), "linear WUXGA back buffer");
    check(b.hw_depth24 && b.hw_set_scanout && !b.hw_set_mode, "WUXGA linear flips and Z24S8");
    const uint32_t page = 1920 * 1200 * 4;
    check(b.hw_set_scanout(&b, page, false) && g_emu.reg[0x602800 / 4] == page &&
          g_emu.reg[R::kPcrtcStart / 4] == 0 && g_emu.reg[0x602804 / 4] == 2, "flip only the LCD head");
    check(!b.hw_set_scanout(&b, page + 1, false) && !b.hw_set_scanout(&b, ~31u, false), "reject invalid scanout");
    g_riva.bar1 = page;
    check(!b.hw_set_scanout(&b, page, false) && g_emu.reg[0x602800 / 4] == page, "check panel aperture");
    g_riva.bar1 = vram_size();
    check(b.hw_set_scanout(&b, 0, true) && !g_riva.scan_off && !g_emu.reg[0x602800 / 4], "restore console page");
    check(b.hw_fill_rect(&b, 0, 1920, 1919, 1199, 1, 1, 0xabcdef), "native last pixel");
    R::riva_wait_idle(&b);
    check(b.pixels[1920 * 1200 - 1] == 0xabcdef && !g_riva.lockups, "native full extent");
    p.fb_boot_off = 4096;
    check(!R::adopt_panel(&g_riva, p), "reject nonzero offset");
    p.fb_boot_off = 0, p.fb_boot_pitch = 2048;
    check(!R::adopt_panel(&g_riva, p), "reject short row");
    p.fb_boot_pitch = 4096, p.bar[1].map_size = 1u << 20;
    check(!R::adopt_panel(&g_riva, p), "reject truncated aperture");
}

// EDID through DDC, the preferred mode, the screen formats and the extended CRTC registers, flips
void test_display() {
    open_card();
    g_where = std::string(card_name()) + ", display";
    g_ddc = emu::DdcSlave{}, g_ddc.edid = edid_1024x768();
    check(R::riva_display_init(&g_riva), "display init");
    fb::FbDev& b = g_riva.base;
    check(b.edid_len == 128 && !memcmp(b.edid_data, g_ddc.edid.data(), 128), "EDID through DDC: %u bytes", static_cast<uint32_t>(b.edid_len));
    check(b.width == 1024 && b.height == 768 && b.bpp == 32, "preferred mode %ux%u %u bpp", b.width, b.height, b.bpp);
    for (const uint32_t depth : {8u, 15u, 16u, 32u}) {
        check(R::riva_hw_set_mode(&b, 1024, 768, depth), "mode at depth %u", depth);
        const uint32_t cpp = fb::depth_bpp(depth) / 8, pitch = 1024 * cpp;
        const uint8_t* cr = g_emu.cr;
        check(b.depth() == depth && b.bpp == cpp * 8 && b.pitch == pitch && b.fb_bytes == pitch * 768, "depth %u: screen format", depth);
        check(cr[0x13] == (pitch / 8 & 0xff) && cr[0x19] == (pitch / 8 & 0x700) >> 3 && cr[0x28] == (cpp == 4 ? 3 : cpp) && cr[0x1a] == 4, "depth %u: pitch and pixel registers", depth);
        // 1024x768 at 65 MHz: total 1344x806, sync 1048 and 771
        check(cr[0x00] == (1344 / 8 - 5) && cr[0x01] == 1024 / 8 - 1 && cr[0x06] == ((806 - 2) & 0xff) && cr[0x12] == ((768 - 1) & 0xff), "depth %u: CRTC timing", depth);
        check(cr[0x25] == 0 && cr[0x2d] == 0 && (g_chipset < 0x10 || cr[0x41] == 0), "depth %u: overflow registers %x %x", depth, cr[0x25] | cr[0x2d] << 8);
        check(g_emu.reg[R::kPramdacGeneral / 4] == ((depth == 16 ? 0x00101100u : 0x00100100u) | (depth != 8 ? 0x30u : 0u)), "depth %u: DAC general %x", depth,
              g_emu.reg[R::kPramdacGeneral / 4]);
        uint32_t pll = 0;
        R::vpll_calc(65000, 13500, pll);
        check(g_emu.reg[R::kPramdacVpll / 4] == pll && g_emu.reg[R::kPramdacPllSel / 4] == 0x10000700, "depth %u: VPLL %x", depth, g_emu.reg[R::kPramdacVpll / 4]);
        check(cr[0x20] >= 384 / 8 && cr[0x1b] <= 6, "depth %u: FIFO burst %u low water mark %u", depth, cr[0x1b] | cr[0x20] << 8);
        uint32_t pal_bad = 0;
        for (uint32_t i = 0; i < 256; ++i) pal_bad += g_emu.palette[i] != (depth == 8 ? fb::rgb332_palette(i) : i * 0x010101u);
        check(!pal_bad, "depth %u: %u palette entries", depth, pal_bad);
        const uint32_t px = depth == 8 ? 0x5a : depth == 32 ? 0x123456 : 0x7bcd;
        check(b.hw_fill_rect(&b, 4096, 1024, 3, 2, 5, 4, px), "depth %u: fill", depth);
        R::riva_wait_idle(&b);
        uint32_t wrong = 0;
        for (uint32_t y = 0; y < 8; ++y)
            for (uint32_t x = 0; x < 12; ++x) {
                uint32_t v = 0;
                memcpy(&v, &g_emu.vram[4096 + (y * 1024 + x) * cpp], cpp);
                wrong += v != (x >= 3 && x < 8 && y >= 2 && y < 6 ? px : 0u);
            }
        check(!wrong, "depth %u: %u pixels of a fill", depth, wrong);
        std::fill(g_emu.vram.begin(), g_emu.vram.begin() + (1 << 20), 0);
    }
    check(!R::riva_hw_set_mode(&b, 1024, 768, 24) && b.depth() == 32, "no packed 24 bit pixels");
    check(R::riva_hw_set_scanout(&b, 0x300000, false) && g_emu.reg[R::kPcrtcStart / 4] == 0x300000 && !R::riva_hw_set_scanout(&b, 0x300008, false), "scanout address");
    check(g_emu.cr[0x1f] == 0x57, "extended CRTC registers unlocked");
}

// What the hardware has not is named
void test_notes() {
    open_card();
    const P::Texture tex = make_texture(PipeTexTarget::k2D, 32, 32, PipeFmt::kB8G8R8A8Unorm, 1, kTexAt);
    auto run = [&](const char* name, bool t, auto&& set) { expect_note(name, t ? &tex : nullptr, [] { return g_emu.triangles; }, set); };
    if (kelvin()) {
        run("blend factor", false, [](P::State& s, P::Fixed&) { s.blend[0].dst_rgb = s.blend[0].dst_a = abi::PipeBlendFactor::kSrcAlphaSaturate; });
        run("separate alpha blending", false, [](P::State& s, P::Fixed&) { s.blend[0].eq_a = abi::PipeBlendEq::kMax; });
        run("texture environment", true, [](P::State&, P::Fixed& f) { f.unit[0].env.op_rgb = static_cast<uint32_t>(PipeEnvOp::kBump); });
        run("depth buffer of another size than the colour pixels", false, [](P::State& s, P::Fixed&) { s.zs = window(PipeFmt::kZ16Unorm, kDepthAt), s.ds.depth_test = true; });
        { // cube maps with all their levels
            check(g_rig.caps.features & abi::kPipeFeatTexCube, "%s: cube maps", card_name());
            const P::Texture cube = make_texture(PipeTexTarget::kCube, 32, 32, PipeFmt::kB8G8R8A8Unorm, 6, kTexAt);
            auto f = std::make_unique<P::Fixed>();
            std::unique_ptr<P::State> st(new_state(*f));
            st->ncolor = 1, st->color[0] = window(g_rig.window_fmt, kColorAt), plain_env(f->unit[0].env);
            f->unit[0].flags = abi::kPipeEnvEnable, st->tex[1][0].tex = cube;
            P::Sampler& m = st->tex[1][0].samp;
            m.wrap[0] = m.wrap[1] = m.wrap[2] = abi::PipeWrap::kClampToEdge, m.mip = abi::PipeMipFilter::kLinear;
            g_notes.clear();
            check(cube.mem.size && dev()->fixed_exact(dev(), *st) && g_notes.empty(), "%s: cube map without a note", card_name());
            // 3D textures with all their levels, wrap R of their own
            check((g_rig.caps.features & abi::kPipeFeatTex3d) && !(g_rig.caps.features2 & abi::kPipeFeat2Tex3dTarget), "%s: 3D textures", card_name());
            st->tex[1][0].tex = make_texture(PipeTexTarget::k3D, 16, 8, PipeFmt::kB5G6R5Unorm, 5, kTexAt, 32);
            m.wrap[2] = abi::PipeWrap::kMirroredRepeat;
            g_notes.clear();
            check(st->tex[1][0].tex.mem.size && dev()->fixed_exact(dev(), *st) && g_notes.empty(), "%s: 3D texture without a note", card_name());
        }
        printf("notes: %u states drawn in software\n", g_note_software);
        return;
    }
    if (celsius()) {
        run("blend factor", false, [](P::State& s, P::Fixed&) { s.blend[0].dst_rgb = s.blend[0].dst_a = abi::PipeBlendFactor::kSrcAlphaSaturate; });
        run("separate alpha blending", false, [](P::State& s, P::Fixed&) { s.blend[0].eq_a = abi::PipeBlendEq::kMax; });
        run("polygon stipple", false, [](P::State& s, P::Fixed&) { s.rs.flags |= abi::kPipeRsPolyStipple; });
        run("texture border colour", true, [](P::State& s, P::Fixed&) { s.tex[1][0].samp.wrap[0] = abi::PipeWrap::kClampToBorder; });
        run("texture environment", true, [](P::State&, P::Fixed& f) { f.unit[0].env.op_rgb = static_cast<uint32_t>(PipeEnvOp::kBump); });
        run("depth buffer of another size than the colour pixels", false, [](P::State& s, P::Fixed&) { s.zs = window(PipeFmt::kZ16Unorm, kDepthAt), s.ds.depth_test = true; });
        { // fractional levels of detail and negative biases are the hardware's
            const P::Texture mip = make_texture(PipeTexTarget::k2D, 32, 32, PipeFmt::kB8G8R8A8Unorm, 6, kTexAt);
            auto f = std::make_unique<P::Fixed>();
            std::unique_ptr<P::State> st(new_state(*f));
            st->ncolor = 1, st->color[0] = window(g_rig.window_fmt, kColorAt), plain_env(f->unit[0].env);
            f->unit[0].flags = abi::kPipeEnvEnable, st->tex[1][0].tex = mip;
            P::Sampler& m = st->tex[1][0].samp;
            m.mip = abi::PipeMipFilter::kLinear, m.lod_bias = -1.3f, m.min_lod = 0.5f, m.max_lod = 3.25f;
            g_notes.clear();
            check(dev()->fixed_exact(dev(), *st) && g_notes.empty(), "%s: fractional levels of detail without a note", card_name());
        }
        { // rectangle textures of texel coordinates, with an odd width
            check(g_rig.caps.fixed_flags & abi::kPipeFixedRect, "%s: rectangle textures", card_name());
            const P::Texture rect = make_texture(PipeTexTarget::kRect, 75, 51, PipeFmt::kB8G8R8A8Unorm, 1, kTexAt);
            auto f = std::make_unique<P::Fixed>();
            std::unique_ptr<P::State> st(new_state(*f));
            st->ncolor = 1, st->color[0] = window(g_rig.window_fmt, kColorAt), plain_env(f->unit[0].env);
            f->unit[0].flags = abi::kPipeEnvEnable, st->tex[1][0].tex = rect;
            P::Sampler& m = st->tex[1][0].samp;
            m.wrap[0] = m.wrap[1] = abi::PipeWrap::kClampToEdge, m.mip = abi::PipeMipFilter::kNone;
            g_notes.clear();
            check(dev()->fixed_exact(dev(), *st) && g_notes.empty(), "%s: rectangle texture without a note", card_name());
        }
        if (g_chipset == 0x10) run("logic operation", false, [](P::State& s, P::Fixed&) { s.blend[0].logic = true, s.blend[0].logic_op = abi::PipeLogicOp::kXor; });
        printf("notes: %u states drawn in software\n", g_note_software);
        return;
    }
    run("blend factor", false, [](P::State& s, P::Fixed&) { s.blend[0].src_rgb = s.blend[0].src_a = abi::PipeBlendFactor::kConstColor; });
    run("blend equation", false, [](P::State& s, P::Fixed&) { s.blend[0].eq_rgb = s.blend[0].eq_a = abi::PipeBlendEq::kSubtract; });
    run("separate alpha blending", false, [](P::State& s, P::Fixed&) { s.blend[0].src_a = abi::PipeBlendFactor::kZero; });
    run("logic operation", false, [](P::State& s, P::Fixed&) { s.blend[0].logic = true, s.blend[0].logic_op = abi::PipeLogicOp::kXor; });
    run("polygon stipple", false, [](P::State& s, P::Fixed&) { s.rs.flags |= abi::kPipeRsPolyStipple; });
    run("texture environment", true, [](P::State&, P::Fixed& f) { f.unit[0].env.op_rgb = static_cast<uint32_t>(PipeEnvOp::kSubtract); });
    run("texture border colour", true, [](P::State& s, P::Fixed&) { s.tex[1][0].samp.wrap[0] = abi::PipeWrap::kClampToBorder; });
    run("depth buffer of another size than the colour pixels", false, [](P::State& s, P::Fixed&) { s.zs = window(PipeFmt::kZ16Unorm, kDepthAt), s.ds.depth_test = true; });
    run("texture environment colour of each unit", true, [](P::State& s, P::Fixed& f) {
        f.unit[1] = f.unit[0], s.tex[1][1] = s.tex[1][0];
        classic_env(f.unit[0].env, kBlendEnv, 3), classic_env(f.unit[1].env, kBlendEnv, 3);
        f.unit[0].env.constant[0] = 0, f.unit[1].env.constant[0] = 1;
    });
    printf("notes: %u states drawn in software\n", g_note_software);
}

// Many small fills: the push buffer wraps around many times, each fill lands
void test_wrap() {
    open_card();
    g_where = std::string(card_name()) + ", push buffer wrap";
    const uint32_t pitch = 256, at = kColorAt;
    std::vector<uint32_t> want(size_t{pitch} * 64);
    for (uint32_t i = 0; i < 40000; ++i) {
        const uint32_t x = rnd(pitch - 8), y = rnd(56), w = 1 + rnd(8), h = 1 + rnd(8), c = rnd(~0u) & (g_nv03 ? 0xffffffu : ~0u); // NV03: X8R8G8B8
        check(g_riva.base.hw_fill_rect(&g_riva.base, at, pitch, x, y, w, h, c), "fill %u", i);
        for (uint32_t j = y; j < y + h; ++j)
            for (uint32_t k = x; k < x + w; ++k) want[j * pitch + k] = c;
        if (one_in(500)) g_rig.finish();
    }
    g_rig.finish();
    check(!memcmp(&vram()[at], want.data(), want.size() * 4) && g_riva.lockups == 0, "fills in %lu words", static_cast<unsigned long>(g_riva.words));
}

// Colour buffers of color_layout: eight take a region on first use, the others stay linear, a freed one gives it back
void test_tiles() {
    open_card();
    g_where = std::string(card_name()) + ", tile regions";
    fb::FbDev* fbd = &g_riva.base;
    fb::ColorSurf c;
    c.fmt = PipeFmt::kB8G8R8A8Unorm, c.width = 300, c.height = 150, c.use = abi::kTexUseTarget;
    if (g_chipset < 0x10) {
        check(!fbd->color_layout, "no colour layout before NV10");
        return;
    }
    const bool laid = fbd->color_layout(fbd, c);
    check(laid && c.tiling == R::kTilingRegion && c.pitch == 1280 && !(c.bytes % (32 * c.pitch)) && !(c.bytes % 16384) && c.bytes >= c.pitch * c.height,
          "layout %u %u", c.pitch, static_cast<uint32_t>(c.bytes));
    constexpr uint32_t kBufs = 10;
    std::vector<fb::ColorSurf> bufs(kBufs, c);
    std::vector<std::vector<uint32_t>> want(kBufs, std::vector<uint32_t>(size_t{c.width} * c.height));
    const P::Rect all{0, 0, c.width, c.height};
    auto use = [&](uint32_t i, uint32_t seed) {
        fb::ColorSurf& b = bufs[i];
        fb::CpuRows rows;
        check(fbd->color_cpu_begin(fbd, b, all, false, rows), "view %u", i);
        for (uint32_t y = 0; y < b.height; ++y)
            for (uint32_t x = 0; x < b.width; ++x) {
                want[i][y * b.width + x] = seed * 0x9e3779b9u + y * 977u + x;
                memcpy(rows.at + y * rows.pitch + x * 4, &want[i][y * b.width + x], 4);
            }
        fbd->color_cpu_end(fbd, b, all, true);
        P::State st;
        st.ncolor = 1, st.blend[0].color_mask = 15;
        P::Surface& sf = st.color[0];
        sf.fmt = b.fmt, sf.width = b.width, sf.height = b.height, sf.pitch = b.pitch, sf.tiling = b.tiling, sf.mem.vram = b.vram_off, sf.mem.size = b.bytes;
        P::Clear clr;
        clr.mask = abi::kPipeClearColor | abi::kPipeClearNoMasks, clr.color[0] = 1.0f, clr.color[3] = 1.0f;
        st.scissor_en = true, st.scissor = {10 + i, 20, 100, 50};
        check(fbd->pipe_clear(fbd, st, clr), "clear %u", i);
        for (uint32_t y = 20; y < 70; ++y)
            for (uint32_t x = 10 + i; x < 110 + i; ++x) want[i][y * b.width + x] = 0xffff0000u;
    };
    auto same = [&](uint32_t i) {
        fb::CpuRows rows;
        if (!fbd->color_cpu_begin(fbd, bufs[i], all, true, rows)) return false;
        bool ok = true;
        for (uint32_t y = 0; y < c.height && ok; ++y) ok = !memcmp(rows.at + y * rows.pitch, &want[i][y * c.width], c.width * 4);
        fbd->color_cpu_end(fbd, bufs[i], all, false);
        return ok;
    };
    // memory after a buffer stays linear: the eighth region ends where its buffer does
    const uint64_t step = fb::fixed::align_to(c.bytes, 16384), gap = 0x400000 + 7 * step + c.bytes, gap_end = 0x400000 + 8 * step;
    auto pattern = [](uint64_t i) { return static_cast<uint8_t>(i * 7 + i / 251); }; // not periodic in the model's 256 byte shift
    for (uint64_t i = gap; i < gap_end; ++i) g_emu.vram[i] = pattern(i);
    for (uint32_t i = 0; i < kBufs; ++i) bufs[i].vram_off = 0x400000 + i * step, use(i, i);
    check(g_riva.tile_used == 0xff && g_emu.tiles_on == 8, "regions %x, %u turned on", g_riva.tile_used, static_cast<uint32_t>(g_emu.tiles_on));
    for (uint32_t i = 0; i < kBufs; ++i) check(same(i), "buffer %u", i);
    bool linear = true;
    for (uint64_t i = gap; i < gap_end; ++i) linear &= g_emu.vram[i] == pattern(i);
    check(linear, "%u bytes after a tiled buffer", static_cast<uint32_t>(gap_end - gap));
    // gpu-srv clears a new buffer before it hands it out
    fbd->hw_vram_free(fbd, bufs[3].vram_off, bufs[3].bytes), fbd->hw_vram_free(fbd, bufs[8].vram_off, bufs[8].bytes);
    memset(&g_emu.vram[bufs[3].vram_off], 0, bufs[3].bytes), memset(&g_emu.vram[bufs[8].vram_off], 0, bufs[8].bytes);
    use(8, 80), use(3, 30);
    check(g_riva.tile_used == 0xff && g_emu.tiles_on == 9, "regions after free %x", g_riva.tile_used);
    for (uint32_t i = 0; i < kBufs; ++i) check(same(i), "buffer %u after a free", i);
    g_rig.finish();
    // the model takes pitches FACTOR << SHIFT of PFB TILE STATUS only, 13 from NV25 (nv10_pfb.xml)
    uint32_t refused = 0;
    g_emu.error = [&refused](const std::string& e) { refused += e.find("tile region") != std::string::npos; };
    const uint32_t r7 = R::kPfbTile + 7 * 16, on = g_chipset >= 0x20 ? R::kTileValid20 : R::kTileValid10;
    auto region = [&](uint32_t pitch) {
        const uint32_t was = refused;
        g_emu.write(r7, 0), g_emu.write(r7 + 4, 0x8fffff), g_emu.write(r7 + 8, pitch), g_emu.write(r7, 0x800000 | on);
        return refused == was;
    };
    const bool p9 = region(9 << 8), p13 = region(13 << 8), p7 = region(7 << 9);
    open_card();
    check(!p9 && p13 == (g_chipset >= 0x25) && p7, "model pitches 9, 13, 14 x 256: %u %u %u", p9, p13, p7);
}
#include "drivers/nv-riva/test/nv3_test.h"

// NV2x: depth buffers take tags of Z compression with their region; without tags left, a region without compression
void test_zcomp() {
    if (!kelvin()) return;
    open_card();
    g_where = std::string(card_name()) + ", Z compression";
    const uint32_t pitch = R::tile_pitch(&g_riva, 512 * 4), bytes = static_cast<uint32_t>(R::tile_bytes(&g_riva, pitch, 256)), tags = bytes / 64;
    const bool nv25 = g_chipset >= 0x25;
    auto at = [&](uint32_t i) { return 0x400000 + i * fb::fixed::align_to(bytes, 16384); };
    auto word = [](uint32_t r) { return g_emu.reg[(R::kPfbTile + 16 * r) / 4]; };
    auto zc = [](uint32_t r) { return g_emu.reg[(R::kPfbZcomp + 4 * r) / 4]; };
    const uint32_t z24 = nv25 ? R::kZcompZ24s8_25 : R::kZcompEnable20 | R::kZcompZ24s8_20, z16 = nv25 ? R::kZcompZ16_25 : R::kZcompEnable20;
    for (uint32_t i = 0; i < 5; ++i) R::tile_touch(&g_riva, at(i), bytes, pitch, R::kZetaZ24s8);
    bool ok = g_emu.zcomp_on == 4;
    for (uint32_t r = 0; r < 4; ++r) ok &= (word(r) & 3) == 3 && zc(r) == (z24 | r * tags);
    check(ok && (word(4) & 3) == 1 && !zc(4), "four of five depth buffers compressed: %x %x", word(4), zc(4));
    g_riva.base.hw_vram_free(&g_riva.base, at(1), bytes);
    R::tile_touch(&g_riva, at(5), bytes, pitch, R::kZetaZ16);
    check(zc(1) == (z16 | tags) && (word(1) & 3) == 3 && g_emu.zcomp_on == 5, "tags of a freed buffer again: %x", zc(1));
    g_rig.finish();
}

// Copy a subrectangle from a padded framebuffer into a swizzled texture.
// Use distinct channels and leave a border to catch coordinate and clipping errors.
void test_rect_copy() {
    open_card();
    g_where = "NV28 rectangle copy";
    check(R::ring_words(&g_riva) + 1 == (256u << 10) / 4, "NV28 push buffer size");
    const fb::nv04::Target2d from{kColorAt, 256, 4}, to{kTexAt, 512, 4};
    g_emu.store(kColorAt, 0x12345678, 4);
    g_emu.store(kTexAt, 0xffffffff, 4);
    check(fb::nv04::copy_2d(&g_riva, to, 0, 0, from, 0, 0, 1, 1), "full mask copy");
    check(fb::nv04::fill_2d(&g_riva, to, 0, 0, 1, 1, 0xabcdef01, 0xff00ff00), "masked fill after copy");
    g_rig.finish();
    check(g_emu.load(kTexAt, 4) == 0xab34ef78, "copy restored masked ROP");
    P::Surface src{}, dst{};
    src.fmt = dst.fmt = PipeFmt::kB8G8R8A8Unorm;
    src.width = 80, src.height = 48, src.pitch = 384;
    src.mem = {kColorAt, src.pitch * src.height};
    dst.width = dst.tex_width = 64, dst.height = dst.tex_height = 32;
    dst.mem = {kTexAt, dst.width * dst.height * 4};
    const P::Rect sr{9, 7, 51, 23}, dr{4, 5, sr.w, sr.h};
    auto pixel = [](uint32_t x, uint32_t y) { return (x + y) << 24 | x << 16 | y << 8 | (x ^ y); };
    for (uint32_t y = 0; y < src.height; ++y)
        for (uint32_t x = 0; x < src.width; ++x) g_emu.store(kColorAt + y * src.pitch + x * 4, pixel(x, y), 4);
    for (bool flip : {false, true}) {
        std::fill_n(g_emu.vram.begin() + kTexAt, dst.mem.size, 0x5a);
        const auto before = g_emu.triangles;
        check(dev()->pipe_blit(dev(), dst, dr, src, sr, abi::PipeFilter::kNearest, false, flip), "rectangle copy, flip %u", unsigned(flip));
        g_rig.finish();
        check(g_emu.triangles == before + 2, "rectangle copy did not draw two triangles");
        uint32_t errors = 0;
        for (uint32_t y = 0; y < dst.height; ++y)
            for (uint32_t x = 0; x < dst.width; ++x) {
                const uint32_t dx = x - dr.x, dy = y - dr.y;
                const uint32_t expected = dx < dr.w && dy < dr.h ? pixel(sr.x + dx, sr.y + (flip ? dr.h - 1 - dy : dy)) : 0x5a5a5a5au;
                if (g_emu.load(kTexAt + 4 * emu::Card::swz(dst.width, dst.height, x, y), 4) != expected) ++errors;
            }
        check(!errors, "rectangle copy, flip %u: %u incorrect texels", unsigned(flip), errors);
    }
}

void test_object_draw() {
    open_card();
    P::Fixed f;
    std::unique_ptr<P::State> st(new_state(f));
    st->ncolor = 1, st->color[0] = window(PipeFmt::kB8G8R8A8Unorm, kColorAt);
    st->vp = {0, 0, kW, kH, 0, 1};
    float pos[][3] = {{-1,-1,0}, {0,-1,0}, {-1,0,0}, {0,0,0}, {1,0,0}, {0,1,0}};
    st->nattrib = 1, st->attrib[0] = {abi::kFixedPosition, 0, PipeFmt::kR32G32B32Float, 0};
    st->vb[0] = {{reinterpret_cast<uintptr_t>(pos), sizeof(pos)}, 12, 0};
    st->attrib_value[abi::kFixedColor][0] = st->attrib_value[abi::kFixedColor][3] = 0x3f800000;
    P::Draw draw;
    draw.count = 6;
    fb::tnl::Cursor at;
    uint32_t budget = 4;
    check(fb::tnl::draw(dev(), *st, draw, at, budget) == fb::tnl::Result::kMore && at.pos == 3, "split at triangle");
    check(fb::tnl::draw(dev(), *st, draw, at, budget) == fb::tnl::Result::kDone && !budget, "resume triangle");
    g_rig.finish();
    check(g_riva.transformed == 6 && !g_riva.host_vertices, "object-space vertices");
    auto pixel = [](unsigned x, unsigned y) { return g_emu.load(kColorAt + 4 * (y * kW + x), 4); };
    check(pixel(20, 20) == 0xffff0000 && pixel(180, 120) == 0xffff0000 && !pixel(300, 20), "projected triangles");
    fb::tnl::forget(*st);

    // Compare the indexed display-list layout with the ordinary fetch, including a short record.
    float packed[][7] = {{1,2,3,1,0,0,1}, {4,5,6,1,0,1,0}, {7,8,9,1,1,0,0}};
    uint16_t indices[] = {0,1,0,2};
    f.light_flags = abi::kPipeLtEnable;
    st->attrib[0].fmt = PipeFmt::kR32G32B32A32Float;
    st->nattrib = 2, st->attrib[1] = {abi::kFixedNormal, 0, PipeFmt::kR32G32B32Float, 16};
    st->vb[0] = {{reinterpret_cast<uintptr_t>(packed), sizeof(packed)-4}, 28, 0};
    st->ib.mem = {reinterpret_cast<uintptr_t>(indices), sizeof(indices)};
    st->ib.index_bytes = 2;
    draw.indexed = true, draw.first = 1, draw.count = 3;
    at = {}, budget = 3;
    auto saved = dev()->draw_object;
    static bool seen;
    seen = false;
    dev()->draw_object = [](fb::FbDev*, const P::State&, const fb::tnl::ObjectDraw& b) {
        seen = true;
        check(b.xyzw_normal && b.index16 && b.records == 2, "two complete packed vertices");
        for (unsigned i = 0; i < 3; ++i) {
            fb::tnl::ObjectVertex v;
            b.fetch(b.context, i, v);
            const auto id = abi::rd_le16(b.index16 + 2*i);
            if (id >= b.records) check(i == 2 && v.position[0] == 7 && v.normal[0] == 0, "partial normal fallback");
            else {
                const auto* src = b.xyzw_normal + 28*id;
                check(!__builtin_memcmp(src, v.position, 16) && !__builtin_memcmp(src+16, v.normal, 12) &&
                      b.argb == v.argb, "packed vertex matches fetch");
            }
        }
        return true;
    };
    check(fb::tnl::draw(dev(), *st, draw, at, budget) == fb::tnl::Result::kDone && seen, "packed draw");
    dev()->draw_object = saved;
    fb::tnl::forget(*st);
}

// NV2x: NV25 keeps its hierarchical depth buffer below the cursor, every depth draw points HIERZ at it, and depth
// targets whose pitch (width aligned to 128) × rows overflow it decline; NV20 has none and draws them
void test_hierz() {
    if (!kelvin()) return;
    open_card();
    g_where = std::string(card_name()) + ", hierarchical depth";
    const bool nv25 = g_chipset >= 0x25;
    const uint32_t hz = R::kelvin_hierz_bytes(&g_riva);
    check(nv25 ? hz && !(g_riva.hierz_off & 4095) && g_riva.hierz_off + hz <= g_riva.cursor_off && R::vram_usable(&g_riva) == g_riva.hierz_off
               : !hz && !g_riva.hierz_off && R::vram_usable(&g_riva) == g_riva.cursor_off,
          "area %x of %x below the cursor at %x", g_riva.hierz_off, hz, g_riva.cursor_off);
    P::Fixed f;
    std::unique_ptr<P::State> sp(new_state(f));
    P::State& st = *sp;
    auto draw = [&st](uint32_t w, uint32_t h) {
        for (P::Surface* sf : {&st.color[0], &st.zs}) {
            const uint32_t pitch = (w * 4 + 63) & ~63u;
            sf->width = w, sf->height = h, sf->pitch = pitch, sf->tiling = 0, sf->mem = {sf == &st.zs ? 0x2000000u : 0x400000u, uint64_t{pitch} * h};
            sf->fmt = sf == &st.zs ? PipeFmt::kZ24UnormS8Uint : PipeFmt::kB8G8R8A8Unorm;
        }
        st.ncolor = 1, st.ds.depth_test = st.ds.depth_write = true, st.ds.depth_func = PipeCompare::kLess;
        std::vector<float> d;
        quad(d, 0, 0, 16, 16, 0.5f, 0xff808080u, nullptr);
        fb::tnl::Batch b;
        b.data = d.data(), b.verts = 6, b.stride = 6;
        dev()->pipe_reason = nullptr;
        const bool ok = dev()->draw_tris(dev(), st, b);
        g_rig.finish();
        return ok;
    };
    check(draw(kW, kH), "depth draw: %s", dev()->pipe_reason ? dev()->pipe_reason : "-");
    if (nv25)
        check(g_kelvin.m[emu::KV::kHierzPitch / 4] == fb::fixed::align_to(kW, 128) && g_kelvin.m[emu::KV::kHierzOffset / 4] == g_riva.hierz_off,
              "HIERZ %x at %x", g_kelvin.m[emu::KV::kHierzPitch / 4], g_kelvin.m[emu::KV::kHierzOffset / 4]);
    // wider than 2048 but within the area; one row pair beyond it
    constexpr uint32_t kWide = R::kMaxCoord; // pitch 4096
    check(draw(kWide, R::kv::kHierzMaxH / 2), "depth target %ux%u: %s", kWide, R::kv::kHierzMaxH / 2, dev()->pipe_reason ? dev()->pipe_reason : "-");
    const bool over = draw(kWide, R::kv::kHierzMaxH / 2 + 2);
    check(nv25 ? !over && dev()->pipe_reason && strstr(dev()->pipe_reason, "hierarchical") : over, "depth target %ux%u: %s", kWide,
          R::kv::kHierzMaxH / 2 + 2, dev()->pipe_reason ? dev()->pipe_reason : "drawn");
}

} // namespace

// Each case draws from a stream of its own, so that new cases leave the others' scenes alone; the cases that do not
// open the card themselves get a new one. RIVA_TEST="<case>" runs that case alone; a failed case prints
// RIVA_CASE="<card>, <case>=<seed>" (';' separated list): those alone replay
void run(const char* name, const std::function<void()>& f, bool open = true) {
    const char* only = getenv("RIVA_TEST");
    if (only && strcmp(only, name)) return;
    const std::string key = std::string(card_name()) + ", " + name;
    uint64_t h = 0xcbf29ce484222325ull ^ g_base_seed; // FNV-1a of card and case, then the murmur3 finaliser
    for (const char* q = key.c_str(); *q; ++q) h = (h ^ static_cast<uint8_t>(*q)) * 0x100000001b3ull;
    h ^= h >> 33, h *= 0xff51afd7ed558ccdull, h ^= h >> 33;
    uint64_t cs = h;
    if (const char* replay = getenv("RIVA_CASE")) {
        bool hit = false;
        for (std::string_view l = replay; !l.empty();) {
            const size_t end = std::min(l.find(';'), l.size()), eq = l.substr(0, end).rfind('=');
            if (eq != std::string_view::npos && l.substr(0, eq) == key)
                hit = true, cs = strtoull(std::string(l.substr(eq + 1, end - eq - 1)).c_str(), nullptr, 0);
            l.remove_prefix(std::min(end + 1, l.size()));
        }
        if (!hit) return;
    }
    if (open) open_card();
    g_where = key;
    const int failed = g_fail;
    g_seed = cs;
    f();
    if (g_fail != failed) printf("%s: RIVA_CASE=\"%s=%#llx\"\n", key.c_str(), key.c_str(), static_cast<unsigned long long>(cs));
}

int main(int argc, char** argv) {
    const uint32_t rounds = argc > 1 ? static_cast<uint32_t>(atoi(argv[1])) : 300;
    g_base_seed = argc > 2 ? strtoull(argv[2], nullptr, 0) : 1;
    g_mem = reinterpret_cast<uint8_t*>(g_vram.data()), g_mem_size = g_vram.size() * sizeof(g_vram[0]);
    const char* only = getenv("RIVA_ONLY"); // chipset of the cards alone
    g_chipset = 0x05;
    run("PLL", test_pll, false), run("NV03 PLL", test_pll_nv3, false);
    for (const uint32_t chipset : {0x03u, 0x05u, 0x10u, 0x11u, 0x17u, 0x20u, 0x25u, 0x28u}) {
        g_chipset = chipset;
        if (only && strtoul(only, nullptr, 16) != chipset) continue;
        auto pictures = [rounds] { test_pictures(rounds); };
        auto twod = [rounds] { test_2d(rounds); };
        if (chipset == 0x03) {
            run("display", test_display_nv3, false), run("notes", test_notes_nv3, false), run("push buffer wrap", test_wrap, false);
            run("probe", test_probe_nv3), run("DMA", test_dma_nv3), run("upload", test_upload_nv3), run("levels", test_levels_nv3);
            run("2D", twod), run("pictures", pictures), run("largest level", test_max_lod_nv3);
            continue;
        }
        if (chipset == 0x28) {
            run("firmware panel", test_panel, false);
            run("object draw", test_object_draw, false);
            run("rectangle copy", test_rect_copy, false);
        }
        run("display", test_display, false), run("notes", test_notes, false), run("push buffer wrap", test_wrap, false);
        run("tile regions", [] { test_tiles(); }, false), run("Z compression", test_zcomp, false);
        run("hierarchical depth", test_hierz, false);
        run("upload", test_upload), run("levels", test_levels), run("2D", twod);
        run("render to texture", [rounds] { test_render_to_texture(rounds); }), run("pictures", pictures);
        run("largest level", test_max_lod);
        if (kelvin()) run("DOT3_RGBA alpha", test_dot3_alpha);
        run("environments", [rounds] { test_env(std::max(rounds / 25, 2u)); });
        if (g_count_notes) printf("%s notes:\n", card_name()), print_notes();
    }
    printf("RIVA TEST %s (%d checks, %d failed)\n", g_fail ? "FAIL" : "PASS", g_pass + g_fail, g_fail);
    fflush(stdout);
    _Exit(g_fail ? 1 : 0);
}
