// Host test of the Radeon driver's fixed-function hooks: the packets and registers it sends to an emulated card give the
// picture the software pipe draws from the same state and triangles
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#define main fixed_main
#include "gpu-srv/test/fixed_test.cc"
#undef main
#include "drivers/ati-radeon/driver.cc"
#include "drivers/ati-radeon/radeon_display.cc"
#include "drivers/ati-radeon/radeon_2d.cc"
#include "drivers/ati-radeon/radeon_3d.cc"
#include "drivers/ati-radeon/r200_3d.cc"
namespace fb { using namespace radeon; }
#include "drivers/ati-radeon/test/emu.h"
#include "drivers/common/test/fixed_driver.h"

extern "C" {
char __user_image_end[16]; // for the probe, which is not part of this test
}

static emu::Card g_emu;

namespace fb::radeon {
uint32_t r32(uintptr_t, uintptr_t off) { return g_emu.read(static_cast<uint32_t>(off)); }
void w32(uintptr_t, uintptr_t off, uint32_t v) { g_emu.write(static_cast<uint32_t>(off), v); }
} // namespace fb::radeon

namespace {

using fb::g_radeon;

enum CardKind { kR100Cp, kRv100Cp, kRv200Cp, kRv100Mmio, kRv200Mmio, kR200Cp, kRv250Cp, kRv280Cp, kRv280Mmio, kRs300Mmio, kCards };
using Chip = emu::Card::Chip;
const struct {
    const char* name;
    Chip chip;
    bool ring;
} kCard[kCards] = {{"R100, ring", Chip::kR100, true},       {"RV100, ring", Chip::kRv100, true},     {"RV200, ring", Chip::kRv200, true},
                   {"RV100, registers", Chip::kRv100, false}, {"RV200, registers", Chip::kRv200, false}, {"R200, ring", Chip::kR200, true},
                   {"RV250, ring", Chip::kRv250, true},     {"RV280, ring", Chip::kRv280, true},     {"RV280, registers", Chip::kRv280, false},
                   {"RS300, registers", Chip::kRs300, false}};
const char* const kName[kCards] = {kCard[0].name, kCard[1].name, kCard[2].name, kCard[3].name, kCard[4].name, kCard[5].name, kCard[6].name, kCard[7].name, kCard[8].name, kCard[9].name};
bool has_ring(CardKind k) { return kCard[k].ring; }
bool r200_card(CardKind k) { return kCard[k].chip >= Chip::kR200; }

constexpr uint32_t kMcBase = 0xd0000000;
alignas(4096) uint32_t g_ring_mem[4096];

bool fragment(const P::State& st, uint32_t units, const emu::Color& primary, const emu::Color* tex, emu::Color& out) {
    namespace R = fb::radeon;
    R::Regs r;
    R::combiner_regs(dev(), st, units, r);
    emu::Color hw[8] = {{}, primary, primary, random_color(), {}, tex[0], tex[1], tex[2]};
    for (uint32_t s = 0; s < 3; ++s)
        if (r[R::kPpCntl] & 0x1000u << s) hw[4] = emu::unpack(r.unit(s, R::kTxFactor)), hw[1] = emu::combine(r.unit(s, R::kTxColorBlend), r.unit(s, R::kTxAlphaBlend), hw);
    out = hw[1];
    return (r[R::kPpCntl] & 0x70) == units << 4;
}

// The R200 combiners: textures in the registers of their units, the stages in turn, the result in R0
bool fragment_r200(const P::State& st, uint32_t units, const emu::Color& primary, const emu::Color* tex, emu::Color& out) {
    namespace R = fb::radeon::r200;
    R::Regs r;
    R::combiner_regs(dev(), st, units, r);
    emu::Color reg[R::kUnits];
    uint32_t defined = 0;
    for (uint32_t u = 0; u < R::kUnits; ++u)
        if (units >> u & 1) reg[u] = tex[u], defined |= 1u << u;
    const emu::Color spec = random_color();
    bool ok = true;
    for (uint32_t k = 0; k < R::kUnits && ok; ++k)
        if (r[R::kPpCntl] & 0x1000u << k)
            ok = emu::combine_r200(&r.unit(k, R::kTxCBlend), primary, spec, emu::unpack(r.unit(r.unit(k, R::kTxCBlend2) & 7, R::kTxFactor)), reg, defined,
                                   [](const char* f, uint32_t a) { check(false, f, a); });
    out = reg[0];
    return ok && (defined & 1) && (r[R::kPpCntl] & 0x3f0) == units << 4;
}

// Six registers hold the textures and the result of a stage: later stages that read all six textures leave none for
// it (Mesa draws those in software). Such scenes read their own texture in place of one of another unit.
void scene_r200(P::State& st, P::Fixed& f) {
    namespace R = fb::radeon::r200;
    const uint32_t units = fb::tnl::tex_units(st);
    auto fits = [&] {
        uint32_t busy = 0;
        for (uint32_t u = R::kUnits; u-- > 0;) {
            if (!(units >> u & 1)) continue;
            if (!(~busy & ((1u << R::kUnits) - 1u))) return false;
            busy |= R::env_reads(f.unit[u].env, u);
        }
        return true;
    };
    for (uint32_t u = R::kUnits; u-- > 1 && !fits();)
        for (uint32_t* src : {f.unit[u].env.src_rgb, f.unit[u].env.src_a})
            for (uint32_t i = 0; i < 3; ++i)
                if (src[i] >= static_cast<uint32_t>(PipeEnvSrc::kTexture0)) src[i] = static_cast<uint32_t>(PipeEnvSrc::kTexture);
}

void open_card(CardKind k) {
    g_emu = emu::Card{};
    g_emu.chip = kCard[k].chip;
    g_emu.vram.assign(16u << 20, 0), std::fill(g_vram.begin(), g_vram.end(), 0), std::fill(std::begin(g_ring_mem), std::end(g_ring_mem), 0);
    g_emu.base = kMcBase, g_emu.ring = reinterpret_cast<uint8_t*>(g_ring_mem), g_emu.ring_pa = 0x01000000, g_emu.ring_dwords = fb::kCpRingDwords;
    g_emu.error = [](const std::string& s) { check(false, "card: %s (%s)", s.c_str(), g_where.c_str()); };
    fb::RadeonDev& r = g_radeon;
    r = fb::RadeonDev{};
    r.mmio = 0x1000, r.mc_fb_base = kMcBase;
    r.chipset = static_cast<fb::RadeonChipset>(g_emu.chip);
    r.base.pixels = reinterpret_cast<volatile uint32_t*>(g_emu.vram.data()), r.base.vram_bytes = g_emu.vram.size();
    r.base.width = kW, r.base.height = kH, r.base.pitch = kW * 4, r.base.mode_missing = on_missing;
    r.cp_dma_va = reinterpret_cast<uintptr_t>(g_ring_mem), r.cp_dma_pa = g_emu.ring_pa, r.cp_enabled = has_ring(k);
    // of the probe, which is not part of this test
    r.base.hw_fill_rect = fb::radeon_hw_fill_rect, r.base.hw_blit_2d = fb::radeon_hw_blit_2d, r.base.hw_blit_mono1bpp = fb::radeon_hw_blit_mono1bpp;
    r.base.hw_wait_idle = fb::radeon_wait_idle; // gpu-srv waits with it before the CPU draws (FbDev::fixed_exact)
    fb::radeon_init_2d(&r);
    const bool r200 = fb::radeon_is_r200(r.chipset);
    r200 ? fb::r200_init_pipe(r.base) : fb::radeon_init_pipe(r.base);
    g_rig.name = kName[k], g_rig.dev = &r.base, g_rig.vram = &g_emu.vram;
    g_rig.caps = {};
    r.base.pipe_caps(dev(), g_rig.caps);
    g_rig.open = [k] { open_card(k); };
    // SE_CNTL truncates vertices to 1/8 pixel after the driver's +1/8 (kSubpixel), tested at centres + 0.625: truncation
    // of the positions themselves at the GL centres
    g_rig.subpixel_bits = 3, g_rig.subpixel_floor = true;
    if (r200) {
        g_rig.units = 6, g_rig.bias_below = g_rig.bias_above = 256, g_rig.cube_levels = true, g_rig.fragment = fragment_r200;
        g_rig.dot3_alpha_scale = true;
        g_rig.color_fmts = {PipeFmt::kB8G8R8A8Unorm, PipeFmt::kB5G6R5Unorm, PipeFmt::kB5G5R5A1Unorm, PipeFmt::kB4G4R4A4Unorm}, g_rig.scene = scene_r200;
    } else {
        g_rig.units = 3, g_rig.bias_below = 127.5f, g_rig.bias_above = 31.875f, g_rig.cube_levels = false, g_rig.fragment = fragment;
        g_rig.dot3_alpha_scale = true; // the scale needs the next stage free, else gpu-srv draws in software (test_dot_scale)
        g_rig.color_fmts = {PipeFmt::kB8G8R8A8Unorm, PipeFmt::kB5G6R5Unorm}, g_rig.scene = nullptr;
    }
    g_rig.finish = [] {
        fb::radeon_wait_idle(dev());
        check(g_emu.clean(), "%s: caches not written back", g_where.c_str());
    };
    g_rig.counts = [] {
        char s[120];
        auto n = [](uint64_t v) { return static_cast<unsigned long>(v); };
        snprintf(s, sizeof(s), "%lu triangles, %lu packets, %lu ring writes, %lu fills, %lu blits", n(g_emu.triangles), n(g_emu.packets), n(g_emu.kicks), n(g_emu.fills), n(g_emu.blits));
        return std::string(s);
    };
}

// The depth buffer of a window: gpu-srv sizes it and reads it back through the driver

void test_window_depth(CardKind kind) {
    open_card(kind);
    auto f = std::make_unique<P::Fixed>();
    std::unique_ptr<P::State> st(new_state(*f));
    gpusrv::PipeClient* pc = gpusrv::pipe_client_create();
    const bool fixed = gpusrv::pipe_set_fixed(dev(), *pc);
    check(fixed, "%s: fixed level", kName[kind]);
    for (const PipeFmt fmt : {PipeFmt::kZ16Unorm, PipeFmt::kZ24UnormS8Uint}) {
        const uint32_t cpp = P::fmt_info(fmt).bytes, pitch = kW * cpp;
        gpusrv::BoView v;
        v.in_vram = true, v.vram = kDepthAt, v.width = kW, v.height = kH, v.pitch = pitch, v.bpp = cpp * 8;
        v.flags = cpp == 2 ? abi::kGemFlagDepth : abi::kGemFlagDepth24S8;
        const uint64_t bytes = gpusrv::zs_layout_bytes(dev(), fmt, kW, kH, pitch, pc);
        v.size = std::max(bytes, uint64_t{pitch} * kH);
        check((bytes != 0) == (g_emu.chip != emu::Card::kRv100 && (!g_emu.r200() || pitch % 128 == 0)) && gpusrv::bo_driver_zs(dev(), v, pc) == (bytes != 0), "%s: depth of a window", kName[kind]);
        check(!gpusrv::bo_driver_zs(dev(), v), "%s: depth of a client of the old commands is linear", kName[kind]);
        if (!bytes) continue;
        st->zs = window(fmt, kDepthAt), st->scissor_en = true;
        P::Clear c;
        c.mask = abi::kPipeClearDepth | abi::kPipeClearStencil | abi::kPipeClearNoMasks;
        std::vector<uint32_t> want(size_t{kW} * kH), got(want.size());
        for (uint32_t i = 0; i < 60; ++i) {
            st->scissor = {i ? rnd(kW) : 0, i ? rnd(kH) : 0, i ? 1 + rnd(150) : kW, i ? 1 + rnd(100) : kH};
            const uint32_t z = rnd(0x10000);
            c.depth = static_cast<float>(z) / 65535, c.stencil = static_cast<uint8_t>(i);
            dev()->pipe_clear(dev(), *st, c);
            for (uint32_t y = st->scissor.y; y < std::min(kH, st->scissor.y + st->scissor.h); ++y)
                for (uint32_t x = st->scissor.x; x < std::min(kW, st->scissor.x + st->scissor.w); ++x) want[y * kW + x] = cpp == 2 ? z : z << 8 | z >> 8 | i << 24;
        }
        bool ok = gpusrv::bo_read_zs(dev(), v, {0, 0, kW, kH}, got.data());
        uint32_t bad = 0;
        for (size_t i = 0; i < want.size(); ++i) bad += distance(fmt, got[i], want[i]) > 1;
        check(ok && !bad, "%s: %u pixels of the depth of a window", kName[kind], bad);
        const P::Rect part{33, 17, 100, 50};
        ok = gpusrv::bo_read_zs(dev(), v, part, got.data());
        for (uint32_t y = 0; y < part.h; ++y)
            for (uint32_t x = 0; x < part.w; ++x) bad += distance(fmt, got[y * part.w + x], want[(part.y + y) * kW + part.x + x]) > 1;
        check(ok && !bad, "%s: part of the depth of a window", kName[kind]);
    }
}

// What the probe finds of an R200 family card: the chip of each ID, the memory the CPU sees, and the pixel clock of the modes
void test_probe(CardKind kind) {
    using fb::RadeonChipset;
    static const struct {
        uint16_t id;
        RadeonChipset chip;
    } kIds[] = {{abi::kPciDevAtiRv200, RadeonChipset::kRv200},      {abi::kPciDevAtiR200Bb, RadeonChipset::kR200},     {abi::kPciDevAtiR200Qh, RadeonChipset::kR200},
                {abi::kPciDevAtiR200Ql, RadeonChipset::kR200},      {abi::kPciDevAtiR200Qm, RadeonChipset::kR200},     {abi::kPciDevAtiRv250If, RadeonChipset::kRv250},
                {abi::kPciDevAtiRv250Ig, RadeonChipset::kRv250},    {abi::kPciDevAtiM9Ld, RadeonChipset::kRv250},      {abi::kPciDevAtiM9Lf, RadeonChipset::kRv250},
                {abi::kPciDevAtiM9Lg, RadeonChipset::kRv250},       {abi::kPciDevAtiRv2805960, RadeonChipset::kRv280}, {abi::kPciDevAtiRv2805961, RadeonChipset::kRv280},
                {abi::kPciDevAtiRv2805962, RadeonChipset::kRv280},  {abi::kPciDevAtiRv2805964, RadeonChipset::kRv280}, {abi::kPciDevAtiRv2805965, RadeonChipset::kRv280},
                {abi::kPciDevAtiM9p5c61, RadeonChipset::kRv280},    {abi::kPciDevAtiM9p5c63, RadeonChipset::kRv280},   {abi::kPciDevAtiRs3005834, RadeonChipset::kRs300},
                {abi::kPciDevAtiRs3005835, RadeonChipset::kRs300},  {abi::kPciDevAtiRs3507834, RadeonChipset::kRs300}, {abi::kPciDevAtiRs3507835, RadeonChipset::kRs300}};
    for (const auto& i : kIds) check(fb::radeon_classify(i.id) == i.chip && fb::radeon_chip_name(i.chip) != fb::radeon_chip_name(RadeonChipset::kRv100), "chip of %x", i.id);
    open_card(kind);
    fb::RadeonDev& r = g_radeon;
    const bool igp = r.chipset == RadeonChipset::kRs300, gen2 = r.chipset == RadeonChipset::kRv280;
    constexpr uint32_t kM = 1u << 20;
    const struct {
        uint32_t mem, aper, tom, want;
    } kMem[] = {{64 * kM, 64 * kM, 0x1fff1c00, igp ? 64 * kM : 64 * kM}, {128 * kM, 64 * kM, 0x1fff1e00, igp ? 32 * kM : gen2 ? 128 * kM : 64 * kM},
                {0, 128 * kM, 0x0fff0800, igp ? 128 * kM : 8 * kM}, {32 * kM, 0, 0x0fff0e00, igp ? 32 * kM : 32 * kM}};
    for (const auto& m : kMem) {
        g_emu.reg[0xf8 / 4] = m.mem, g_emu.reg[0x108 / 4] = m.aper, g_emu.reg[0x15c / 4] = m.tom, g_emu.reg[0x130 / 4] = 0;
        const size_t got = fb::radeon::r200_vram_bytes(r);
        const uint32_t mem = igp ? ((m.tom >> 16) - (m.tom & 0xffff) + 1) << 16 : m.mem ? m.mem : 8 * kM;
        check(got == m.want && g_emu.R(0xf8) == mem && ((g_emu.R(0x130) & 1u << 23) != 0) == gen2, "%s: %zu bytes of memory, want %u", kName[kind], got, m.want);
    }
    for (const fb::VesaModeTiming& m : fb::kVesaModes) {
        open_card(kind);
        g_emu.pll[3] = igp ? 7u << 18 | 0x155 : 0;
        const bool ok = fb::radeon_hw_set_mode(dev(), m.w, m.h, 32);
        static constexpr uint32_t kPost[8] = {1, 2, 4, 8, 3, 0, 6, 12};
        const uint32_t ref = igp ? g_emu.pll[3] >> 18 & 0x3ff : g_emu.pll[3] & 0x3ff, fbd = g_emu.pll[7] & 0x7ff, post = kPost[g_emu.pll[7] >> 16 & 7];
        const double khz = (igp ? 14318.0 : 27000.0) * fbd / (ref * std::max(post, 1u)), vco = khz * post;
        check(ok && ref == (igp ? 7 : 12) && (!igp || (g_emu.pll[3] & 0x3ff) == 0x155) && std::fabs(khz - m.dotclk_khz) < m.dotclk_khz * 0.005 && vco >= 125000 && vco <= 350000,
              "%s: %ux%u at %.0f kHz, VCO %.0f kHz", kName[kind], m.w, m.h, khz, vco);
    }
}

void test_notes() {
    open_card(kRv100Cp);
    const P::Texture cube = make_texture(PipeTexTarget::kCube, 32, 32, PipeFmt::kB8G8R8A8Unorm, 6, kTexAt);
    auto run = [&](const char* name, bool tex, auto&& set) { expect_note(name, tex ? &cube : nullptr, [] { return g_emu.triangles; }, set); };
    run("blend factor", false, [](P::State& s, P::Fixed&) { s.blend[0].src_rgb = s.blend[0].src_a = abi::PipeBlendFactor::kConstColor; });
    run("blend equation", false, [](P::State& s, P::Fixed&) { s.blend[0].eq_rgb = s.blend[0].eq_a = abi::PipeBlendEq::kMin; });
    run("separate alpha blending", false, [](P::State& s, P::Fixed&) { s.blend[0].src_a = abi::PipeBlendFactor::kDstColor; });
    run("two-sided stencil", false, [](P::State& s, P::Fixed&) { s.ds.stencil = true, s.ds.back.ref = 3; });
    run("cube map levels", true, [](P::State& s, P::Fixed&) { s.tex[1][0].samp.mip = abi::PipeMipFilter::kNearest; });
    run("filter across cube map edges", true, [](P::State& s, P::Fixed&) { s.tex[1][0].samp.cube_faces = false; });
}

// Units of a picture: textures of 8x8 texels, unit u at the u-th room
void dot_scale_units(P::State& st, P::Fixed& f, uint32_t units) {
    for (uint32_t u = 0; u < 3; ++u) {
        P::TexBinding& b = st.tex[1][u];
        f.unit[u].flags = units >> u & 1 ? abi::kPipeEnvEnable : 0u;
        if (b.bound()) continue;
        b.tex.fmt = PipeFmt::kB8G8R8A8Unorm, b.tex.target = PipeTexTarget::k2D, b.tex.width = b.tex.height = 8, b.tex.depth = b.tex.levels = 1;
        b.tex.driver_layout = true, b.samp.mip = abi::PipeMipFilter::kNone;
        place_texture(b.tex, g_rig.tex_at + u * kTexRoom, dev()->pipe_tex_size(dev(), b.tex));
    }
}

// A quad over the target with the primary colour argb and a colour in each texture, through gpu-srv
uint32_t dot_scale_draw(P::State& st, uint32_t units, uint32_t argb, const emu::Color* tex) {
    const uint32_t n = fb::fixed::log2_floor(units) + 1, stride = 6 + 4 * n;
    for (uint32_t u = 0; u < n; ++u) {
        uint32_t c = 0;
        for (int k = 0; k < 4; ++k) c |= static_cast<uint32_t>(std::lround(tex[u].c[k] * 255)) << (k == 3 ? 24 : 16 - 8 * k);
        const std::vector<uint32_t> px(64, c);
        check(dev()->pipe_tex_write(dev(), st.tex[1][u].tex, 0, 0, 0, 0, 8, 8, px.data()), "dot scale: texture");
    }
    std::vector<float> d;
    for (const int k : {0, 1, 2, 2, 1, 3}) {
        const fb::tnl::Vertex v = {k & 1 ? float(kW) : 0.0f, k >> 1 ? float(kH) : 0.0f, 0.5f, 1.0f, argb, 0xff000000u};
        const size_t at = d.size();
        d.resize(at + stride), memcpy(&d[at], &v, sizeof(v));
        for (uint32_t u = 0; u < n; ++u) d[at + 6 + 4 * u] = 0.5f, d[at + 7 + 4 * u] = 0.5f, d[at + 9 + 4 * u] = 1.0f;
    }
    fb::tnl::Batch b;
    b.data = d.data(), b.verts = 6, b.stride = stride, b.units = n;
    check(gpusrv::pipe_fixed_tris(dev(), st, b, color_surf(st.color[0])), "dot scale: draw");
    g_rig.finish();
    return pixels(st.color[0], true)[kW * (kH / 2) + kW / 2];
}

// R100: the scale of a dot product in the next stage when it has no texture, else in software; against the GL formulas
void test_dot_scale() {
    open_card(kRv100Cp);
    auto f = std::make_unique<P::Fixed>();
    std::unique_ptr<P::State> st(new_state(*f));
    st->ncolor = 1, st->color[0] = window(PipeFmt::kB8G8R8A8Unorm, kColorAt);
    uint32_t cases = 0, software = 0;
    for (uint32_t u = 0; u < 3; ++u)
        for (const PipeEnvOp op : {PipeEnvOp::kDot3Rgb, PipeEnvOp::kDot3Rgba})
            for (uint32_t i = 0; i < 9 * 2; ++i) {
                const uint32_t shift_rgb = i % 3, shift_a = i / 3 % 3, units = 1u << u | (i >= 9 && u < 2 ? 2u << u : 0u) | (u ? 1u : 0u);
                for (uint32_t k = 0; k < 3; ++k) plain_env(f->unit[k].env);
                dot_scale_units(*st, *f, units);
                abi::PipeTexEnv& e = f->unit[u].env;
                e.op_rgb = static_cast<uint32_t>(op), e.shift_rgb = shift_rgb, e.shift_a = shift_a;
                e.src_rgb[0] = static_cast<uint32_t>(PipeEnvSrc::kTexture), e.src_rgb[1] = static_cast<uint32_t>(rnd(2) ? PipeEnvSrc::kPrimary : PipeEnvSrc::kPrevious);
                const bool scaled = shift_rgb || (op == PipeEnvOp::kDot3Rgba && shift_a), free = u < 2 && !(units >> (u + 1) & 1u);
                g_where = "dot scale";
                for (uint32_t round = 0; round < 20; ++round) {
                    emu::Color src[8 + soft::kUnits] = {{}, {}, random_color()}, want = src[2], got;
                    for (uint32_t k = 0; k < 3; ++k) src[8 + k] = random_color();
                    g_notes.clear();
                    const bool ok = g_rig.fragment(*st, units, src[2], src + 8, got);
                    check(ok && g_notes.count("scale of a dot product") == (scaled && !free), "unit %u op %u shift %u %u units %x: note", u,
                          e.op_rgb, shift_rgb, shift_a, units);
                    // what the combiners cannot do gpu-srv draws in software, exactly
                    const bool sw = !dev()->fixed_exact(dev(), *st);
                    check(sw == (scaled && !free), "unit %u op %u shift %u %u units %x: fixed_exact", u, e.op_rgb, shift_rgb, shift_a, units);
                    if (sw && round < 4) {
                        uint32_t argb = 0;
                        for (int k = 0; k < 4; ++k) argb |= static_cast<uint32_t>(std::lround(src[2].c[k] * 255)) << (k == 3 ? 24 : 16 - 8 * k);
                        const uint32_t px = dot_scale_draw(*st, units, argb, src + 8);
                        for (int k = 0; k < 4; ++k) got.c[k] = (px >> (k == 3 ? 24 : 16 - 8 * k) & 255) / 255.0;
                        ++software;
                    } else if (sw) {
                        break;
                    }
                    for (uint32_t s = 0; s < 3; ++s) {
                        if (!(units >> s & 1)) continue;
                        src[0] = src[8 + s], src[1] = emu::unpack(argb(f->unit[s].env.constant)), src[3] = want;
                        emu::Color o;
                        for (int k = 0; k < 4; ++k) o.c[k] = env_gl(f->unit[s].env, k, src);
                        want = o;
                    }
                    double err = 0;
                    for (int k = 0; k < 4; ++k) err = std::max(err, std::fabs(got.c[k] - want.c[k]));
                    const double tol = sw ? 1.5 / 255 : g_rig.env_error; // 8-bit target
                    if (!check(err <= tol, "unit %u op %u shift %u %u units %x%s: error %g", u, e.op_rgb, shift_rgb, shift_a, units, sw ? " (software)" : "", err)) break;
                }
                ++cases;
            }
    printf("R100 dot products with a scale: %u cases, %u pictures in software\n", cases, software);
}

void test_notes_r200() {
    open_card(kRv280Cp);
    const P::Texture t = make_texture(PipeTexTarget::k2D, 32, 32, PipeFmt::kB8G8R8A8Unorm, 1, kTexAt);
    auto run = [&](const char* name, bool tex, auto&& set) { expect_note(name, tex ? &t : nullptr, [] { return g_emu.triangles; }, set); };
    run("two-sided stencil", false, [](P::State& s, P::Fixed&) { s.ds.stencil = true, s.ds.back.ref = 3; });
    run("texture environment registers", true, [&t](P::State& s, P::Fixed& f) { // the first stage's result and six textures for the others
        for (uint32_t u = 1; u < 6; ++u) f.unit[u] = f.unit[0], s.tex[1][u] = s.tex[1][0];
        f.unit[5].env.src_rgb[2] = static_cast<uint32_t>(PipeEnvSrc::kTexture0), f.unit[5].env.op_rgb = static_cast<uint32_t>(PipeEnvOp::kInterpolate);
        (void)t;
    });
}

} // namespace

int main(int argc, char** argv) {
    const uint32_t rounds = argc > 1 ? static_cast<uint32_t>(atoi(argv[1])) : 300;
    g_seed = argc > 2 ? strtoull(argv[2], nullptr, 0) : 1;
    g_mem = reinterpret_cast<uint8_t*>(g_vram.data()), g_mem_size = g_vram.size() * sizeof(g_vram[0]);
    open_card(kRv100Cp), test_env(20);
    test_notes();
    test_dot_scale();
    for (int i = 0; i < kCards; ++i) {
        const auto k = static_cast<CardKind>(i);
        if (r200_card(k)) test_probe(k);
        test_window_depth(k), test_upload(), test_levels();
        test_2d(rounds), test_render_to_texture(rounds), test_pictures(rounds), test_max_lod();
    }
    test_notes_r200();
    printf("RADEON TEST %s (%d checks, %d failed)\n", g_fail ? "FAIL" : "PASS", g_pass + g_fail, g_fail);
    fflush(stdout);
    _Exit(g_fail ? 1 : 0); // the shader cache of card_draw stays
}
