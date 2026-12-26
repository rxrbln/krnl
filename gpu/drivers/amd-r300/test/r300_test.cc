// Host test of the R300 to R500 driver's fixed-function hooks: the packets and registers it sends to an emulated card
// give the picture the software pipe draws from the same state and triangles.
// r300_test [scenes [seed [env rounds [card]]]]
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#define main fixed_main
#include "gpu-srv/test/fixed_test.cc"
#undef main
#include "drivers/amd-r300/driver.cc"
#include "drivers/amd-r300/r300_display.cc"
#include "drivers/amd-r300/r300_2d.cc"
#include "drivers/amd-r300/r300_3d.cc"
#include "drivers/amd-r300/r300_us.cc"
#include "drivers/amd-r300/r300_fs.cc"
#include "drivers/amd-r300/r300_pvs.cc"
#include "drivers/amd-r300/r300_tcl.cc"
#include "drivers/amd-r300/r300_draw.cc"
namespace fb { using namespace r300; }
#include "drivers/amd-r300/test/emu.h"
#include "drivers/common/test/fixed_driver.h"

extern "C" {
char __user_image_end[16]; // for the probe, which is not part of this test
}

static emu::Card g_emu;

namespace fb::r300 {
uint32_t mmio_rd(uintptr_t, uintptr_t off) { return g_emu.read(static_cast<uint32_t>(off)); }
void mmio_wr(uintptr_t, uintptr_t off, uint32_t v) { g_emu.write(static_cast<uint32_t>(off), v); }
} // namespace fb::r300

namespace {

using fb::g_r300;
using fb::r300::R300Family;

enum CardKind { kR300, kRv350, kRs480, kR420, kRv515, kR520, kCards };
const struct {
    const char* name;
    emu::Card::Chip chip;
    R300Family family;
    uint16_t id;
} kCard[kCards] = {{"R300", emu::Card::kR300, R300Family::kR300, 0x4e44},     {"RV350", emu::Card::kRv350, R300Family::kRV350, 0x4150},
                   {"RS480 IGP", emu::Card::kRs480, R300Family::kRS480, 0x5954}, {"R420", emu::Card::kR420, R300Family::kR420, 0x4a49},
                   {"RV515", emu::Card::kRv515, R300Family::kRV515, 0x7142},   {"R520", emu::Card::kR520, R300Family::kR520, 0x7100}};

constexpr uint32_t kMcBase = 0xd0000000, kVram = 16u << 20;

// CP microcode as the firmware file has it: pairs of big-endian words
std::vector<uint8_t> microcode() {
    std::vector<uint8_t> fw(256 * 8);
    for (size_t i = 0; i < fw.size(); ++i) fw[i] = static_cast<uint8_t>(i * 7 + 3);
    return fw;
}

// The program of the state on the card's unit, with the colours and texels in the registers the TEX instructions write
bool fragment(const P::State& st, uint32_t units, const emu::Color& primary, const emu::Color* tex, emu::Color& out) {
    namespace us = fb::r300::us;
    const P::Fixed& ff = *st.ff;
    const bool r500 = g_emu.r500(), fog = ff.fog != abi::PipeFog::kOff;
    us::Program p;
    us::fixed_program({&ff, units, units, P::color_sum(ff), fog, ff.fog_color, r500}, p);
    emu::UsQuad& q = g_emu.quad;
    const emu::Color spec = random_color();
    for (int l = 0; l < emu::kLanes; ++l) {
        std::fill(std::begin(q.t[l]), std::end(q.t[l]), emu::Vec4{});
        for (int k = 0; k < 4; ++k) q.t[l][us::kPrimary].v[k] = primary.c[k], q.t[l][us::kSecondary].v[k] = spec.c[k];
    }
    q.written = 0;
    bool ok = true;
    q.fail = [&ok](const std::string& s) { ok = false, check(false, "fragment program: %s", s.c_str()); };
    q.sample = [&](uint32_t u, uint32_t, const emu::Vec4*, emu::Vec4* o) {
        ok &= (units >> u & 1) != 0;
        for (int l = 0; l < emu::kLanes; ++l)
            for (int k = 0; k < 4; ++k) o[l].v[k] = tex[u].c[k];
    };
    if (r500) {
        gpu::Vec<uint32_t> words;
        if (!us::encode_r500(p, words)) return false;
        std::vector<float> consts(p.consts.data(), p.consts.data() + p.consts.size());
        emu::us_r500({words.data(), 0, static_cast<uint32_t>(words.size() / 6) - 1, consts.data(), static_cast<uint32_t>(consts.size() / 4)}, q);
    } else {
        us::R300Code c;
        if (!us::encode_r300(p, c)) return false;
        std::vector<uint32_t> consts(p.consts.size());
        for (size_t i = 0; i < consts.size(); ++i) consts[i] = us::float24(p.consts[i]);
        emu::us_r300({c.tex, c.rgb_addr, c.alpha_addr, c.rgb_inst, c.alpha_inst, c.ntex, c.nalu, consts.data(), static_cast<uint32_t>(consts.size() / 4)}, q);
    }
    for (int k = 0; k < 4; ++k) out.c[k] = q.out[0].v[k];
    return ok;
}

bool g_hyperz = true; // `set hyperz`

// Clears that may take the zmask since the card was opened: all of a Z24S8 buffer's depth and stencil (pipe_clear)
uint32_t g_fast_clears;
decltype(fb::FbDev::pipe_clear) g_pipe_clear;
bool counted_clear(fb::FbDev* self, P::State& st, const P::Clear& c) {
    constexpr uint32_t kAll = abi::kPipeClearDepth | abi::kPipeClearStencil | abi::kPipeClearNoMasks;
    g_fast_clears += st.zs.fmt == PipeFmt::kZ24UnormS8Uint && (c.mask & kAll) == kAll && !st.scissor_en;
    return g_pipe_clear(self, st, c);
}

void open_card(CardKind k) {
    g_emu = emu::Card{};
    g_emu.chip = kCard[k].chip;
    g_emu.vram.assign(kVram + fb::r300::kTailReserveBytes, 0), std::fill(g_vram.begin(), g_vram.end(), 0);
    g_emu.base = kMcBase;
    g_emu.error = [](const std::string& s) { check(false, "card: %s (%s)", s.c_str(), g_where.c_str()); };
    fb::R300Dev& d = g_r300;
    d = fb::R300Dev{};
    d.mmio = 0x1000, d.mc_fb_base = kMcBase, d.device_id = kCard[k].id;
    d.chip = &fb::r300::r300_chip(d.device_id), d.gen = d.chip->gen, d.is_r500 = d.gen == fb::r300::R300Gen::kR500;
    check(d.chip->family == kCard[k].family, "%s: chip of %x", kCard[k].name, d.device_id);
    d.base.pixels = reinterpret_cast<volatile uint32_t*>(g_emu.vram.data()), d.base.vram_bytes = kVram;
    d.base.width = kW, d.base.height = kH, d.base.pitch = kW * 4, d.base.mode_missing = on_missing;
    d.ring_vram_off = kVram, d.ring_va = reinterpret_cast<uintptr_t>(g_emu.vram.data() + kVram);
    // of the probe, which is not part of this test
    d.base.hw_fill_rect = fb::r300_hw_fill_rect, d.base.hw_blit_2d = fb::r300_hw_blit_2d, d.base.hw_blit_mono1bpp = fb::r300_hw_blit_mono1bpp;
    d.base.hw_wait_idle = fb::r300_hw_wait_idle;
    fb::r300_init_2d(&d);
    const std::vector<uint8_t> fw = microcode();
    check(fb::r300_cp_load(&d, fw.data(), fw.size()), "%s: microcode", kCard[k].name);
    bool same = g_emu.me_ram.size() == fw.size() / 8;
    for (size_t i = 0; same && i < g_emu.me_ram.size(); ++i) same = g_emu.me_ram[i] == (uint64_t{abi::rd_be32(&fw[i * 8])} << 32 | abi::rd_be32(&fw[i * 8 + 4]));
    check(same, "%s: microcode in the ME RAM", kCard[k].name);
    fb::r300_gpu_init(&d), fb::r300_cp_init(&d);
    check(d.cp_enabled, "%s: CP", kCard[k].name);
    fb::r300_ring_start(&d);
    d.base.hw_3d_accel = fb::r300_init_pipe(&d);
    check(d.base.hw_3d_accel, "%s: 3D", kCard[k].name);
    // the fixed-function hooks, which gpu-srv takes without the programmable ones
    d.base.pipe_shader_create = nullptr, d.base.pipe_shader_destroy = nullptr, d.base.pipe_draw = nullptr, d.base.pipe_draw_supported = nullptr;
    check(d.base.hw_set(&d.base, "hyperz", 6, g_hyperz), "%s: set hyperz", kCard[k].name);
    g_pipe_clear = d.base.pipe_clear, d.base.pipe_clear = counted_clear, g_fast_clears = 0;
    forget_textures();
    g_rig.name = kCard[k].name, g_rig.dev = &d.base, g_rig.vram = &g_emu.vram;
    g_rig.caps = {};
    d.base.pipe_caps(dev(), g_rig.caps);
    g_rig.open = [k] { open_card(k); };
    g_rig.units = fb::r300::kUnits, g_rig.cube_levels = true, g_rig.cube_border = true, g_rig.any_level = true;
    g_rig.bias_below = g_rig.bias_above = 32, g_rig.stipple4 = false, g_rig.subpixel = fb::r300::kSubpixels, g_rig.tiled_color = true;
    g_rig.outline_back = true;
    g_rig.subpixel_bits = k == kRs480 ? 4 : 0; // the PVS chips snap before they clip, which the reference does not
    // coordinates of m mantissa bits (fp24 16, R5xx fp32 23) give derivatives within |c| size 2^-m texels, so log2(rho) within log2(1 + |c| size
    // 2^-m / rho); |c| <= 10.25 (fixed_driver: 160 / 64 * 0.9 + 8), rho the least where levels change: lambda + bias 0.5 (nearest), 0 (linear)
    const int m = k == kRv515 || k == kR520 ? 23 : 16;
    g_rig.lod_error_of = [m](const P::TexBinding& b, const LodScene&) {
        const P::Texture& t = b.tex;
        const uint32_t dim = std::max({t.width, t.height, t.target == PipeTexTarget::k3D ? t.depth : 1u}) >> t.base_level;
        const float rho = std::exp2((b.samp.mip == abi::PipeMipFilter::kNearest ? 0.5f : 0.0f) - b.samp.lod_bias);
        return std::log2(1.0f + 10.25f * static_cast<float>(std::max(dim, 1u)) * std::ldexp(1.0f, -m) / rho);
    };
    g_rig.color_fmts = {PipeFmt::kB8G8R8A8Unorm, PipeFmt::kB5G6R5Unorm, PipeFmt::kB5G5R5A1Unorm, PipeFmt::kB4G4R4A4Unorm};
    g_rig.fragment = fragment;
    g_rig.border_in_format = true;
    // float24 constants of the R300/R400 (r3xx US_ALU_CONST_R, 16 bits of mantissa) are off by up to 2^-17 below 1, plus
    // 2^-25 of the float; GL_DOT3 of a constant with itself scales that by up to 4 * 3 * (1/2 + 1/2) = 12
    g_rig.env_error = g_emu.r500() ? 1e-6 : 12 * (0x1p-17 + 0x1p-25);
    g_rig.finish = [] {
        fb::r300_hw_wait_idle(dev());
        check(g_emu.clean(), "%s: caches not written back", g_where.c_str());
    };
    g_rig.counts = [] {
        char s[256];
        auto n = [](uint64_t v) { return static_cast<unsigned long>(v); };
        snprintf(s, sizeof(s), "%lu triangles, %lu quads, %lu packets, %lu ring writes, %lu fills, %lu blits; %lu zmask and %lu HiZ clears, %lu resolves, %lu quads pruned",
                 n(g_emu.triangles), n(g_emu.quads), n(g_emu.packets), n(g_emu.kicks), n(g_emu.fills), n(g_emu.blits), n(g_emu.zmask_clears), n(g_emu.hiz_clears),
                 n(g_emu.resolves), n(g_emu.pruned));
        return std::string(s);
    };
}

// HyperZ through a sequence the scenes of test_pictures rarely make: draws that must end HiZ, a second depth buffer, the
// CPU's access; after every step the card's colour and depth are the software pipe's
void test_hyperz(CardKind kind) {
    open_card(kind);
    auto f = std::make_unique<P::Fixed>();
    std::unique_ptr<P::State> st(new_state(*f));
    st->ncolor = 1, st->color[0] = window(PipeFmt::kB8G8R8A8Unorm, kColorAt);
    const P::Surface za = window(PipeFmt::kZ24UnormS8Uint, kDepthAt), zb = window(PipeFmt::kZ24UnormS8Uint, kDepthAt + (1u << 20));
    st->zs = za;
    const uint64_t pruned = g_emu.pruned;
    g_where = std::string(kCard[kind].name) + ", HyperZ";
    auto compare = [&](const char* step) {
        g_rig.finish();
        g_where = std::string(kCard[kind].name) + ", HyperZ " + step;
        const std::vector<uint32_t> hw = pixels(st->color[0], true), sw = pixels(st->color[0], false);
        const std::vector<uint32_t> hz = pixels(st->zs, true), sz = pixels(st->zs, false);
        uint32_t differ = 0;
        for (size_t i = 0; i < hw.size(); ++i)
            differ += distance(st->color[0].fmt, hw[i], sw[i]) > 0 || distance(st->zs.fmt, hz[i], sz[i]) > g_rig.z24_tolerance;
        check(!differ, "%s: %u pixels differ", g_where.c_str(), differ);
    };
    auto clear = [&](float z, P::Rect part) {
        P::Clear c;
        c.mask = abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearStencil | abi::kPipeClearNoMasks;
        c.depth = z, c.color[0] = 0.25f, c.color[3] = 1;
        st->scissor_en = part.w != kW || part.h != kH, st->scissor = part;
        check(clear_both(*st, c), "%s: clear", kCard[kind].name);
        st->scissor_en = false;
    };
    auto draw = [&](PipeCompare func, bool write, float z, uint32_t color, float x0, float x1, float h) {
        std::vector<float> d;
        quad(d, 0, x0, x1, h, z, color, nullptr);
        fb::tnl::Batch b;
        b.data = d.data(), b.verts = 6, b.stride = 6, b.units = 0;
        st->ds.depth_test = true, st->ds.depth_write = write, st->ds.depth_func = func;
        check(dev()->draw_tris(dev(), *st, b), "%s: draw", kCard[kind].name);
        on_reference(*st, nullptr, &b);
    };
    plain_env(f->unit[0].env);
    clear(1.0f, {0, 0, kW, kH});
    draw(PipeCompare::kLess, true, 0.5f, 0xff0000ffu, 0, kW, kH), compare("less");
    draw(PipeCompare::kAlways, true, 0.9f, 0xff00ff00u, 0, 100, 100), compare("always");
    draw(PipeCompare::kLess, true, 0.7f, 0xffff0000u, 0, 200, 150), compare("less after always");
    clear(1.0f, {0, 0, kW, kH});
    draw(PipeCompare::kGreater, true, 0.3f, 0xff00ffffu, 0, kW, kH), compare("greater");
    draw(PipeCompare::kLess, true, 0.2f, 0xffffff00u, 50, 150, 120), compare("less after greater");
    draw(PipeCompare::kGreaterEqual, true, 0.4f, 0xffff00ffu, 0, kW, 180), compare("gequal after less");
    clear(0.6f, {0, 0, kW, kH});
    clear(0.9f, {40, 30, 120, 80});
    draw(PipeCompare::kLessEqual, true, 0.8f, 0xff808080u, 0, kW, kH), compare("lequal after a partial clear");
    st->ds.stencil = true, st->ds.front.zfail = st->ds.back.zfail = abi::PipeStencilOp::kIncrWrap;
    draw(PipeCompare::kLess, true, 0.95f, 0xff102030u, 0, kW, kH), compare("stencil on depth fails");
    st->ds.stencil = false, st->ds.front.zfail = st->ds.back.zfail = abi::PipeStencilOp::kKeep;
    // a second depth buffer while the first has compressed tiles, and back
    clear(1.0f, {0, 0, kW, kH});
    draw(PipeCompare::kLess, true, 0.4f, 0xff203040u, 0, kW, kH);
    g_rig.finish();
    st->zs = zb;
    clear(0.5f, {0, 0, kW, kH});
    draw(PipeCompare::kLess, true, 0.25f, 0xff405060u, 0, 160, kH), compare("second depth buffer");
    st->zs = za;
    draw(PipeCompare::kLess, true, 0.1f, 0xff706050u, 100, kW, kH), compare("first depth buffer again");
    // the CPU writes depth while the zmask and HiZ describe the buffer
    clear(1.0f, {0, 0, kW, kH});
    draw(PipeCompare::kLess, true, 0.5f, 0xff0000ffu, 0, kW, kH);
    P::Texture t;
    t.fmt = za.fmt, t.width = kW, t.height = kH, t.mem = za.mem, t.pitch = za.pitch, t.driver_zs = true;
    std::vector<uint32_t> zv(size_t{kW} * kH);
    for (uint32_t i = 0; i < zv.size(); ++i) zv[i] = static_cast<uint32_t>((i % kW < kW / 2 ? 0.3 : 0.8) * 16777215.0 + 0.5);
    check(dev()->pipe_tex_write(dev(), t, 0, 0, 0, 0, kW, kH, zv.data()), "%s: depth from the CPU", kCard[kind].name);
    std::vector<uint8_t> raw(zv.size() * 4);
    memcpy(raw.data(), zv.data(), raw.size()), ref_load(za, raw);
    draw(PipeCompare::kLess, true, 0.6f, 0xff00ff00u, 0, kW, kH), compare("less after the CPU wrote depth");
    check(g_emu.pruned > pruned || g_emu.hiz_clears == 0, "%s: HiZ pruned no quads", kCard[kind].name);
}

// The depth buffer of a window: gpu-srv sizes it and reads it back through the driver
// Z24S8 words of PipeFmt with the depth the 16 bits of an R3xx/R4xx sample hold (r300_state.h tx_format), which
// as 24 bits differs by less than 2^-24 from it: the reference compares the depth the card has
uint32_t depth16(uint32_t v) { return (v & 0xffff00u) | (v >> 16 & 0xffu) | (v & 0xff000000u); }

// A depth texture of waves in all 24 bits (z16: in 16, depth16) and stencil at random, written as glTexImage2D does
P::Texture make_depth_texture(PipeTexTarget target, uint32_t w, uint32_t h, uint32_t at, bool z16 = false) {
    P::Texture t;
    t.fmt = PipeFmt::kZ24UnormS8Uint, t.target = target, t.width = w, t.height = h, t.depth = 1, t.levels = 1, t.driver_layout = true;
    const uint64_t size = dev()->pipe_tex_size(dev(), t);
    check(size && size <= kTexRoom, "depth texture %ux%u: %lu bytes", w, h, static_cast<unsigned long>(size));
    place_texture(t, at, std::max(size, uint64_t{w} * h * 4));
    std::vector<uint32_t> px(size_t{w} * h), back(px.size());
    const double fx = 6.2831853 * (1 + rnd(3)) / w, fy = 6.2831853 * (1 + rnd(2)) / h;
    for (uint32_t y = 0; y < h; ++y)
        for (uint32_t x = 0; x < w; ++x) {
            const double v = 0.5 + 0.25 * std::sin(fx * x) + 0.25 * std::cos(fy * y + 1.0);
            const uint32_t z = std::min(static_cast<uint32_t>(v * 16777215.0 + 0.5), 0xffffffu) | static_cast<uint32_t>(rnd(256)) << 24;
            px[size_t{y} * w + x] = z16 ? depth16(z) : z;
        }
    bool ok = dev()->pipe_tex_write(dev(), t, 0, 0, 0, 0, w, h, px.data());
    ok &= dev()->pipe_tex_read(dev(), t, 0, 0, 0, 0, w, h, back.data());
    check(ok && back == px, "depth texture %ux%u read back", w, h);
    memcpy(g_mem + soft::texels_at(t.mem.vram), px.data(), px.size() * 4);
    return t;
}

void test_window_depth(CardKind kind) {
    open_card(kind);
    g_where = std::string(kCard[kind].name) + ", window depth";
    auto f = std::make_unique<P::Fixed>();
    std::unique_ptr<P::State> st(new_state(*f));
    gpusrv::PipeClient* pc = gpusrv::pipe_client_create();
    check(gpusrv::pipe_set_fixed(dev(), *pc), "%s: fixed level", kCard[kind].name);
    for (const PipeFmt fmt : {PipeFmt::kZ16Unorm, PipeFmt::kZ24UnormS8Uint}) {
        const uint32_t cpp = P::fmt_info(fmt).bytes, pitch = kW * cpp;
        gpusrv::BoView v;
        v.in_vram = true, v.vram = kDepthAt, v.width = kW, v.height = kH, v.pitch = pitch, v.bpp = cpp * 8;
        v.flags = cpp == 2 ? abi::kGemFlagDepth : abi::kGemFlagDepth24S8;
        const uint64_t bytes = gpusrv::zs_layout_bytes(dev(), fmt, kW, kH, pitch, pc);
        v.size = std::max(bytes, uint64_t{pitch} * kH);
        // rows of whole tiles of 128 bytes, rows to a whole tile (Mesa r300_texture_desc.c:25-60)
        check(bytes == uint64_t{(pitch + 127) / 128 * 128} * ((kH + 15) / 16 * 16) && gpusrv::bo_driver_zs(dev(), v, pc), "%s: depth of a window", kCard[kind].name);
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
        check(ok && !bad, "%s: %u pixels of the depth of a window", kCard[kind].name, bad);
        const P::Rect part{33, 17, 100, 50};
        ok = gpusrv::bo_read_zs(dev(), v, part, got.data());
        for (uint32_t y = 0; y < part.h; ++y)
            for (uint32_t x = 0; x < part.w; ++x) bad += distance(fmt, got[y * part.w + x], want[(part.y + y) * kW + part.x + x]) > 1;
        check(ok && !bad, "%s: part of the depth of a window", kCard[kind].name);
        if (cpp != 4) continue;
        // glCopyTexImage2D of depth: the words of the window in a depth texture, a part, then all after a fast clear
        const P::Texture dt = make_depth_texture(PipeTexTarget::k2D, 128, 64, kTexAt);
        auto copy = [&](const P::Rect& from) {
            const P::Surface win = window(fmt, kDepthAt);
            check(dev()->pipe_blit(dev(), level_of(dt, 0, 0), {0, 0, from.w, from.h}, win, from, abi::PipeFilter::kNearest, false, false),
                  "%s: copy of window depth", kCard[kind].name);
            std::vector<uint32_t> tex(size_t{from.w} * from.h), win_px(tex.size());
            bool ok2 = dev()->pipe_tex_read(dev(), dt, 0, 0, 0, 0, from.w, from.h, tex.data());
            ok2 &= gpusrv::bo_read_zs(dev(), v, from, win_px.data());
            check(ok2 && tex == win_px, "%s: copy of window depth at %u, %u", kCard[kind].name, from.x, from.y);
        };
        copy({40, 30, 128, 64});
        // Z24S8 words of the card: "24-bit Integer Z, 8 bit Stencil (LSBs)" (r3xx and r5xx ZB_FORMAT), as is
        // ZB_DEPTHCLEARVALUE, the word of a tile with zmask 0 (r5xx ZB_DEPTHCLEARVALUE); the CPU reads PipeFmt words
        st->scissor_en = false, c.depth = 0.375f, c.stencil = 0x5a;
        dev()->pipe_clear(dev(), *st, c);
        const uint32_t word = 6291456u << 8 | 0x5a; // 0.375 * (2^24 - 1) rounded
        const auto& g = *g_r300.pipe;
        check(!g.zmask_live || g.zmask_clear == word, "%s: fast clear word %08x, want %08x", kCard[kind].name, g.zmask_clear, word);
        ok = gpusrv::bo_read_zs(dev(), v, {5, 7, 1, 1}, got.data()); // the clear in memory
        const uint32_t zp = (pitch + 127) / 128 * 128, raw = g_emu.load(g_r300.mc_fb_base + kDepthAt + emu::tile_at(7u * zp + 5u * 4u, zp, true, true), 4);
        check(ok && raw == word && got[0] == (6291456u | 0x5au << 24) && fb::r300::kZ24S8Codec.enc(0.375f) == (word & ~255u),
              "%s: Z24S8 word %08x, read %08x, want %08x", kCard[kind].name, raw, got[0], word);
        c.depth = 0.625f, c.stencil = 0xa5;
        dev()->pipe_clear(dev(), *st, c);
        check(g.zmask_live || !g.hyperz, "%s: fast clear before a copy", kCard[kind].name);
        copy({0, 0, 128, 64}); // the zmask to memory first
    }
}

// --- programmable draws: GLSL programs on the driver's hooks and on the software pipe ---

struct ProgCase {
    const char* name;
    const char* vs; // attributes a_pos, a_col, a_tc0, a_tc1
    const char* fs; // samplers t0, t1
    PipePrim prim;
    uint32_t textures; // units with textures
    bool edges = false; // a precision tie on a pixel moves an edge of the picture (see below)
    uint32_t rs = 0;    // rasterizer flags
    uint32_t draw = 0;  // kDrawIndexed: 16-bit indices with restarts; kDrawConstColor: a_col without an array
    abi::PipePolyMode front = abi::PipePolyMode::kFill, back = abi::PipePolyMode::kFill;
    abi::PipeCull cull = abi::PipeCull::kNone;
    float line_width = 1.0f; // and of points other than 1: their fixed size, without kPipeRsProgPointSize
    bool offset = false; // polygon offset; the depth is compared too
    uint32_t clip = 0;   // enabled clip distances
    bool depth = false;  // the depth is compared
    bool r500 = false;   // R5xx only: the R3xx/R4xx US has no derivatives
    float offset_clamp = 0.0f;
};
// kDrawStencil: two-sided, the stencil compared; kDrawVolume: t0 a mipmapped volume; kDrawShadow: t0 a Z24S8 depth
// texture (1D for sampler1DShadow) with a compare function of shadow samplers and a depth mode; kDrawDepthPass: t0 drawn
// as depth buffer first, after a clear through the zmask, then sampled by a draw without depth buffer; kDrawFixed: the card
// draws through tnl and draw_tris with identity transforms, the program is the reference; kDrawNpot: t0 an NPOT 2D
// texture, with or without levels, clamped
constexpr uint32_t kDrawIndexed = 1, kDrawConstColor = 2, kDrawStencil = 4, kDrawVolume = 8, kDrawShadow = 16, kDrawDepthPass = 32,
                   kDrawFixed = 64, kDrawNpot = 128, kDrawTies = 256; // kDrawTies: vertices on pixel corners or centres, ties on every edge
const char* const kProgVs =
    "#version 120\nattribute vec4 a_pos, a_col, a_tc0, a_tc1; uniform vec4 vk[2]; varying vec4 v0, v1;\n"
    "void main() { gl_Position = a_pos; gl_FrontColor = a_col; gl_TexCoord[0] = a_tc0; gl_TexCoord[1] = a_tc1;\n"
    " v0 = a_tc0 * vk[0] + vk[1]; v1 = a_col.wzyx; gl_PointSize = 1.0 + floor(abs(a_tc1.x) * 48.0) / 8.0; }\n";
const char* const kFixedVs = "#version 120\nattribute vec4 a_pos, a_col; void main() { gl_Position = a_pos; gl_FrontColor = a_col; }\n";
const char* const kInterpVs = // noperspective and flat generic varyings (GLSL 1.30)
    "#version 130\nin vec4 a_pos, a_col, a_tc0, a_tc1; noperspective out vec4 lin; flat out vec4 fl; out vec4 sm;\n"
    "void main() { gl_Position = a_pos; gl_FrontColor = a_col; lin = a_tc0; fl = a_tc1; sm = a_tc0; }\n";
const char* const kTwoVs =
    "#version 120\nattribute vec4 a_pos, a_col, a_tc0, a_tc1;\n"
    "void main() { gl_Position = a_pos; gl_FrontColor = a_col; gl_BackColor = a_col.zxyw; gl_FrontSecondaryColor = a_tc0;\n"
    " gl_BackSecondaryColor = a_tc0.wzyx; gl_TexCoord[0] = a_tc0; gl_PointSize = 3.0; }\n";
const char* const kClipVs =
    "#version 130\nattribute vec4 a_pos, a_col, a_tc0, a_tc1;\n"
    "void main() { gl_Position = a_pos; gl_FrontColor = a_col; gl_ClipDistance[0] = a_tc1.x - 0.5; gl_ClipDistance[1] = a_pos.x + 0.3 * a_pos.w;\n"
    " gl_ClipDistance[4] = 0.6 * a_pos.w - a_pos.y; gl_ClipDistance[6] = a_tc1.z; }\n";
const char* const kDeepVs = // z beyond the near and far planes
    "#version 120\nattribute vec4 a_pos, a_col, a_tc0, a_tc1;\n"
    "void main() { gl_Position = vec4(a_pos.xy, a_pos.z * 2.5, a_pos.w); gl_FrontColor = a_col; }\n";
const ProgCase kProgCases[] = {
    {"colour", kProgVs, "void main() { gl_FragColor = gl_Color; }", PipePrim::kTriangles, 0},
    {"arith", kProgVs,
     "varying vec4 v0, v1; uniform vec4 k[3];\n"
     "void main() { gl_FragColor = clamp((v0 * k[0] + v1.yzwx) * k[1] * 0.5 + vec4(dot(v0.xyz, k[2].xyz)) * 0.25 + 0.5, 0.0, 1.0); }",
     PipePrim::kTriangles, 0},
    {"scalar", kProgVs,
     "varying vec4 v0, v1;\n"
     "void main() { vec4 a = abs(v0) + 0.5; gl_FragColor = vec4(exp2(-a.x), log2(a.y + 1.0) * 0.5, inversesqrt(a.z + 1.0), pow(v1.w, 1.5)); }",
     PipePrim::kTriangles, 0},
    {"branches", kProgVs,
     "varying vec4 v0, v1;\n"
     "void main() { vec4 c = v1; if (v0.x > v0.y) c.rg = vec2(0.25, 0.75); else if (v0.z < 0.3) c = vec4(1.0) - c; if (v1.w < 0.2) discard;\n"
     " gl_FragColor = c; }",
     PipePrim::kTriangles, 0, true},
    {"textures", kProgVs,
     "uniform sampler2D t0, t1; varying vec4 v1;\n"
     "void main() { vec4 a = texture2D(t0, gl_TexCoord[0].xy); gl_FragColor = a * 0.5 + texture2D(t1, gl_TexCoord[1].xy + a.xy * 0.125) * v1; }",
     PipePrim::kTriangles, 3},
    {"volume", kProgVs, "uniform sampler3D t0;\nvoid main() { gl_FragColor = texture3D(t0, gl_TexCoord[0].xyz) * gl_Color; }",
     PipePrim::kTriangles, 1, false, 0, kDrawVolume},
    {"volume projective", kProgVs, "uniform sampler3D t0;\nvoid main() { gl_FragColor = texture3DProj(t0, gl_TexCoord[0]); }",
     PipePrim::kTriangles, 1, false, 0, kDrawVolume},
    {"NPOT", kProgVs, "uniform sampler2D t0;\nvoid main() { gl_FragColor = texture2D(t0, gl_TexCoord[0].xy) * gl_Color; }",
     PipePrim::kTriangles, 1, false, 0, kDrawNpot},
    {"NPOT minified", kProgVs, "uniform sampler2D t0;\nvoid main() { gl_FragColor = texture2D(t0, gl_TexCoord[0].xy, 3.0); }",
     PipePrim::kTriangles, 1, false, 0, kDrawNpot},
    {"projective", kProgVs, "uniform sampler2D t0;\nvoid main() { gl_FragColor = texture2DProj(t0, gl_TexCoord[0].xyw) * gl_Color; }",
     PipePrim::kTriangles, 1},
    {"fragcoord", kProgVs, "void main() { gl_FragColor = vec4(fract(gl_FragCoord.xy / 16.0), gl_FragCoord.z, 1.0); }", PipePrim::kTriangles, 0},
    {"lines", kProgVs, "varying vec4 v1;\nvoid main() { gl_FragColor = v1; }", PipePrim::kLines, 0},
    {"points", kProgVs, "varying vec4 v1;\nvoid main() { gl_FragColor = v1; }", PipePrim::kPoints, 0},
    {"points on ties", kProgVs, "varying vec4 v1;\nvoid main() { gl_FragColor = v1; }", PipePrim::kPoints, 0, false, 0, kDrawTies},
    {"lines on ties", kProgVs, "varying vec4 v1;\nvoid main() { gl_FragColor = v1; }", PipePrim::kLines, 0, false, 0, kDrawTies},
    {"wide lines on ties", kProgVs, "varying vec4 v1;\nvoid main() { gl_FragColor = v1; }", PipePrim::kLines, 0, false, 0, kDrawTies,
     abi::PipePolyMode::kFill, abi::PipePolyMode::kFill, abi::PipeCull::kNone, 2.0f},
    {"sprites", kProgVs, "varying vec4 v1;\nvoid main() { gl_FragColor = vec4(gl_PointCoord, v1.z, 1.0); }", PipePrim::kPoints, 0, false,
     abi::kPipeRsPointSprite},
    {"sprites ll", kProgVs, "varying vec4 v1;\nvoid main() { gl_FragColor = vec4(gl_PointCoord, v1.z, 1.0); }", PipePrim::kPoints, 0, false,
     abi::kPipeRsPointSprite | abi::kPipeRsPointSpriteLowerLeft},
    {"strip", kProgVs, "varying vec4 v1;\nvoid main() { gl_FragColor = v1; }", PipePrim::kTriangleStrip, 0},
    // GL 2.1 3.8.14: the reference clamped to [0, 1], point filters as linear ones compare the filtered depth here
    {"shadow2D", kProgVs, "uniform sampler2DShadow t0;\nvoid main() { gl_FragColor = shadow2D(t0, vec3(gl_TexCoord[0].xy, gl_TexCoord[0].z * 0.6 - 0.1)); }",
     PipePrim::kTriangles, 1, true, 0, kDrawShadow},
    {"shadow2DProj", kProgVs, "uniform sampler2DShadow t0;\nvoid main() { gl_FragColor = shadow2DProj(t0, vec4(gl_TexCoord[0].xy, gl_TexCoord[0].z * 0.4 + 0.3, 1.0) * gl_TexCoord[0].w) * gl_Color; }",
     PipePrim::kTriangles, 1, true, 0, kDrawShadow},
    {"shadow1D", kProgVs, "uniform sampler1DShadow t0;\nvoid main() { gl_FragColor = shadow1D(t0, vec3(gl_TexCoord[0].x, 0.0, gl_TexCoord[0].y * 0.5)); }",
     PipePrim::kTriangles, 1, true, 0, kDrawShadow},
    {"depth texture", kProgVs, "uniform sampler2D t0;\nvoid main() { gl_FragColor = texture2D(t0, gl_TexCoord[0].xy); }",
     PipePrim::kTriangles, 1, true, 0, kDrawShadow},
    {"shadow of drawn depth", kProgVs, "uniform sampler2DShadow t0;\nvoid main() { gl_FragColor = shadow2D(t0, vec3(gl_TexCoord[0].xy * 0.5 + 0.25, gl_TexCoord[0].z * 0.5)); }",
     PipePrim::kTriangles, 1, true, 0, kDrawShadow | kDrawDepthPass},
    {"two-sided stencil", kProgVs, "void main() { gl_FragColor = gl_Color; }", PipePrim::kTriangles, 0, false, 0, kDrawStencil},
    {"two-sided stencil ccw", kProgVs, "void main() { gl_FragColor = gl_Color; }", PipePrim::kTriangleStrip, 0, false, abi::kPipeRsFrontCcw, kDrawStencil},
    {"two-sided stencil culled", kProgVs, "void main() { gl_FragColor = gl_Color; }", PipePrim::kTriangles, 0, false, 0, kDrawStencil,
     abi::PipePolyMode::kFill, abi::PipePolyMode::kFill, abi::PipeCull::kFront},
    {"two-sided stencil lines", kProgVs, "void main() { gl_FragColor = gl_Color; }", PipePrim::kLines, 0, false, 0, kDrawStencil},
    {"two-sided stencil unfilled", kProgVs, "void main() { gl_FragColor = gl_Color; }", PipePrim::kTriangles, 0, false, 0, kDrawStencil,
     abi::PipePolyMode::kLine, abi::PipePolyMode::kPoint},
    {"fixed two-sided stencil unfilled", kFixedVs, "void main() { gl_FragColor = gl_Color; }", PipePrim::kTriangles, 0, false, 0,
     kDrawStencil | kDrawFixed, abi::PipePolyMode::kPoint, abi::PipePolyMode::kPoint},
    {"fan indexed", kProgVs, "varying vec4 v1;\nvoid main() { gl_FragColor = v1; }", PipePrim::kTriangleFan, 0, false, 0, kDrawIndexed},
    {"list indexed", kProgVs, "varying vec4 v0;\nvoid main() { gl_FragColor = clamp(v0 * 0.25 + 0.5, 0.0, 1.0); }", PipePrim::kTriangles, 0, false, 0, kDrawIndexed},
    {"const colour", kProgVs, "varying vec4 v1;\nvoid main() { gl_FragColor = v1; }", PipePrim::kTriangles, 0, false, 0, kDrawConstColor},
    {"line strip", kProgVs, "varying vec4 v1;\nvoid main() { gl_FragColor = v1; }", PipePrim::kLineStrip, 0},
    {"loop indexed", kProgVs, "void main() { gl_FragColor = gl_Color; }", PipePrim::kLineLoop, 0, false, 0, kDrawIndexed},
    {"wide lines", kProgVs, "varying vec4 v1;\nvoid main() { gl_FragColor = v1; }", PipePrim::kLines, 0, false, 0, 0,
     abi::PipePolyMode::kFill, abi::PipePolyMode::kFill, abi::PipeCull::kNone, 3.0f},
    {"flat lines", kProgVs, "void main() { gl_FragColor = gl_Color; }", PipePrim::kLineStrip, 0, false, abi::kPipeRsFlatShade},
    {"quads", kProgVs, "void main() { gl_FragColor = gl_Color; }", PipePrim::kQuads, 0, false, abi::kPipeRsFlatShade},
    {"quad strip", kProgVs, "varying vec4 v1;\nvoid main() { gl_FragColor = v1; }", PipePrim::kQuadStrip, 0},
    {"polygon", kProgVs, "void main() { gl_FragColor = gl_Color; }", PipePrim::kPolygon, 0, false, abi::kPipeRsFlatShade},
    {"flat", kProgVs, "void main() { gl_FragColor = gl_Color; }", PipePrim::kTriangleStrip, 0, false, abi::kPipeRsFlatShade},
    {"two-sided", kTwoVs, "void main() { gl_FragColor = gl_Color * 0.75 + gl_SecondaryColor * 0.25; }", PipePrim::kTriangles, 0, false, abi::kPipeRsTwoSide},
    {"two-sided primary", kTwoVs, "void main() { gl_FragColor = gl_Color; }", PipePrim::kTriangleStrip, 0, false, abi::kPipeRsTwoSide},
    // gl_FragCoord.xy of points: R5xx the RS's pixel position, else the centre and the stuffed (S, T); odd, even and
    // fractional sizes, where pixel centre and corner differ
    {"fragcoord points 3", kProgVs, "void main() { gl_FragColor = vec4(fract(gl_FragCoord.xy / 8.0), gl_FragCoord.z, 1.0); }",
     PipePrim::kPoints, 0, false, 0, 0, abi::PipePolyMode::kFill, abi::PipePolyMode::kFill, abi::PipeCull::kNone, 3.0f},
    {"fragcoord points 4", kProgVs, "void main() { gl_FragColor = vec4(fract(gl_FragCoord.xy / 8.0), gl_FragCoord.z, 1.0); }",
     PipePrim::kPoints, 0, false, 0, 0, abi::PipePolyMode::kFill, abi::PipePolyMode::kFill, abi::PipeCull::kNone, 4.0f},
    {"fragcoord points 5", kProgVs, "void main() { gl_FragColor = vec4(fract(gl_FragCoord.xy / 8.0), gl_PointCoord); }",
     PipePrim::kPoints, 0, false, abi::kPipeRsPointSprite | abi::kPipeRsFragCoordLowerLeft, 0, abi::PipePolyMode::kFill, abi::PipePolyMode::kFill,
     abi::PipeCull::kNone, 5.0f}, // gl_PointCoord: sprites (GLSL 1.20 7.6)
    {"fragcoord points 6.5", kProgVs, "void main() { gl_FragColor = vec4(fract(gl_FragCoord.xy / 8.0), gl_PointCoord); }",
     PipePrim::kPoints, 0, false, abi::kPipeRsPointSprite | abi::kPipeRsPointSpriteLowerLeft, 0, abi::PipePolyMode::kFill, abi::PipePolyMode::kFill,
     abi::PipeCull::kNone, 6.5f},
    {"fragcoord points 5.5", kProgVs, "void main() { gl_FragColor = vec4(fract(gl_FragCoord.xy / 8.0), gl_FragCoord.z, 1.0); }",
     PipePrim::kPoints, 0, false, 0, 0, abi::PipePolyMode::kFill, abi::PipePolyMode::kFill, abi::PipeCull::kNone, 5.5f}, // width 6
    {"fragcoord points ll", kProgVs, "void main() { gl_FragColor = vec4(fract(gl_FragCoord.xy / 8.0), gl_FragCoord.z, 1.0); }",
     PipePrim::kPoints, 0, false, abi::kPipeRsProgPointSize | abi::kPipeRsFragCoordLowerLeft},
    {"fragcoord lines (fbufxy 0)", kProgVs, "void main() { gl_FragColor = vec4(fract(gl_FragCoord.xy / 16.0), gl_FragCoord.z, 1.0); }",
     PipePrim::kLines, 0},
    {"fragcoord lines", kProgVs, "void main() { gl_FragColor = vec4(fract(gl_FragCoord.xy / 16.0), gl_FragCoord.z, 1.0); }", PipePrim::kLines, 0},
    // strips, loops and polygon edges on the CPU vertex stage: GL counts the fragments of the segments before, the GA
    // their subpixels
    {"line stipple", kProgVs, "varying vec4 v1;\nvoid main() { gl_FragColor = v1; }", PipePrim::kLineStrip, 0, false, abi::kPipeRsLineStipple, 0,
     abi::PipePolyMode::kFill, abi::PipePolyMode::kFill, abi::PipeCull::kNone, 1.0f, false},
    {"stippled loop", kProgVs, "void main() { gl_FragColor = gl_Color; }", PipePrim::kLineLoop, 0, false, abi::kPipeRsLineStipple, kDrawIndexed,
     abi::PipePolyMode::kFill, abi::PipePolyMode::kFill, abi::PipeCull::kNone, 1.0f, false},
    {"stippled lines", kProgVs, "void main() { gl_FragColor = gl_Color; }", PipePrim::kLines, 0, false, abi::kPipeRsLineStipple, 0,
     abi::PipePolyMode::kFill, abi::PipePolyMode::kFill, abi::PipeCull::kNone, 3.0f},
    {"stippled edges", kProgVs, "void main() { gl_FragColor = gl_Color; }", PipePrim::kTriangles, 0, false, abi::kPipeRsLineStipple, 0,
     abi::PipePolyMode::kLine, abi::PipePolyMode::kLine, abi::PipeCull::kNone, 1.0f, false},
    {"poly stipple", kProgVs, "uniform sampler2D t0;\nvoid main() { gl_FragColor = texture2D(t0, gl_TexCoord[0].xy) * gl_Color; }",
     PipePrim::kTriangles, 1, false, abi::kPipeRsPolyStipple},
    {"poly stipple ll", kProgVs, "varying vec4 v1;\nvoid main() { gl_FragColor = v1; }", PipePrim::kTriangleStrip, 0, false,
     abi::kPipeRsPolyStipple | abi::kPipeRsFragCoordLowerLeft},
    {"clip distances", kClipVs, "void main() { gl_FragColor = gl_Color; }", PipePrim::kTriangles, 0, true, 0, 0,
     abi::PipePolyMode::kFill, abi::PipePolyMode::kFill, abi::PipeCull::kNone, 1.0f, false, 0x13},
    {"clipped strip", kClipVs, "void main() { gl_FragColor = gl_Color; }", PipePrim::kTriangleStrip, 0, true, 0, kDrawIndexed,
     abi::PipePolyMode::kFill, abi::PipePolyMode::kFill, abi::PipeCull::kNone, 1.0f, false, 0x51},
    {"clipped lines", kClipVs, "void main() { gl_FragColor = gl_Color; }", PipePrim::kLines, 0, true, 0, 0,
     abi::PipePolyMode::kFill, abi::PipePolyMode::kFill, abi::PipeCull::kNone, 1.0f, false, 0x3},
    {"depth clamp", kDeepVs, "void main() { gl_FragColor = gl_Color; }", PipePrim::kTriangles, 0, true, abi::kPipeRsDepthClamp, 0,
     abi::PipePolyMode::kFill, abi::PipePolyMode::kFill, abi::PipeCull::kNone, 1.0f, false, 0, true},
    {"depth clamp coord", kDeepVs, "void main() { gl_FragColor = vec4(gl_FragCoord.z, gl_FragCoord.xy / 512.0, 1.0) * gl_Color; }",
     PipePrim::kTriangleStrip, 0, true, abi::kPipeRsDepthClamp | abi::kPipeRsClipHalfZ, 0, abi::PipePolyMode::kFill, abi::PipePolyMode::kFill,
     abi::PipeCull::kNone, 1.0f, false, 0, true},
    {"depth clamp offset", kDeepVs, "void main() { gl_FragColor = gl_Color; }", PipePrim::kTriangles, 0, true,
     abi::kPipeRsDepthClamp | abi::kPipeRsOffsetFill, 0, abi::PipePolyMode::kFill, abi::PipePolyMode::kFill, abi::PipeCull::kNone, 1.0f, true},
    {"derivatives", kProgVs, "varying vec4 v0, v1;\n"
     "void main() { gl_FragColor = vec4(dFdx(v1.x) * 16.0 + 0.5, dFdy(v1.y) * 16.0 + 0.5, fwidth(v1.z) * 8.0, v1.w); }",
     PipePrim::kTriangles, 0, true, 0, 0, abi::PipePolyMode::kFill, abi::PipePolyMode::kFill, abi::PipeCull::kNone, 1.0f, false, 0,
     false, true},
    {"derivatives ll", kProgVs, "varying vec4 v0, v1;\nvoid main() { gl_FragColor = vec4(dFdy(gl_FragCoord.y) * 0.25 + 0.5, dFdx(v1.x) * 4.0 + 0.5, 0.0, 1.0); }",
     PipePrim::kTriangleStrip, 0, true, abi::kPipeRsFragCoordLowerLeft, 0, abi::PipePolyMode::kFill, abi::PipePolyMode::kFill,
     abi::PipeCull::kNone, 1.0f, false, 0, false, true},
    {"offset clamp", kProgVs, "varying vec4 v1;\nvoid main() { gl_FragColor = v1; }", PipePrim::kTriangles, 0, false, abi::kPipeRsOffsetFill, 0,
     abi::PipePolyMode::kFill, abi::PipePolyMode::kFill, abi::PipeCull::kNone, 1.0f, true, 0, false, false, 0.004f},
    {"offset clamp below", kProgVs, "varying vec4 v1;\nvoid main() { gl_FragColor = v1; }", PipePrim::kTriangles, 0, false, abi::kPipeRsOffsetFill, 0,
     abi::PipePolyMode::kFill, abi::PipePolyMode::kFill, abi::PipeCull::kNone, 1.0f, true, 0, false, false, -0.003f},
    {"back unused", kTwoVs, "void main() { gl_FragColor = gl_Color * 0.5 + gl_SecondaryColor * 0.25 + gl_TexCoord[0] * 0.125; }", PipePrim::kTriangles, 0},
    {"two-sided flat", kTwoVs, "void main() { gl_FragColor = gl_Color * 0.75 + gl_SecondaryColor * 0.25; }", PipePrim::kTriangleFan, 0, false,
     abi::kPipeRsTwoSide | abi::kPipeRsFlatShade},
    {"unfilled", kTwoVs, "void main() { gl_FragColor = gl_Color * 0.75 + gl_SecondaryColor * 0.25; }", PipePrim::kTriangles, 0, false, abi::kPipeRsTwoSide, 0,
     abi::PipePolyMode::kLine, abi::PipePolyMode::kPoint},
    {"unfilled culled", kProgVs, "varying vec4 v1;\nvoid main() { gl_FragColor = v1; }", PipePrim::kTriangleStrip, 0, false, 0, 0,
     abi::PipePolyMode::kFill, abi::PipePolyMode::kLine, abi::PipeCull::kFront},
    // unfilled quads and polygons: VF primitives 13-15 with the edge flags of the exterior edges
    {"unfilled quads", kProgVs, "void main() { gl_FragColor = gl_Color; }", PipePrim::kQuads, 0, false, abi::kPipeRsFlatShade, 0,
     abi::PipePolyMode::kLine, abi::PipePolyMode::kPoint},
    {"unfilled quads first", kProgVs, "void main() { gl_FragColor = gl_Color; }", PipePrim::kQuads, 0, false,
     abi::kPipeRsFlatShade | abi::kPipeRsFlatFirst, 0, abi::PipePolyMode::kLine, abi::PipePolyMode::kLine},
    {"unfilled quad strip", kProgVs, "void main() { gl_FragColor = gl_Color; }", PipePrim::kQuadStrip, 0, false, abi::kPipeRsFlatShade, 0,
     abi::PipePolyMode::kLine, abi::PipePolyMode::kLine},
    {"unfilled quad strip first", kProgVs, "void main() { gl_FragColor = gl_Color; }", PipePrim::kQuadStrip, 0, false,
     abi::kPipeRsFlatShade | abi::kPipeRsFlatFirst, 0, abi::PipePolyMode::kPoint, abi::PipePolyMode::kLine},
    {"unfilled polygon", kProgVs, "void main() { gl_FragColor = gl_Color; }", PipePrim::kPolygon, 0, false,
     abi::kPipeRsFlatShade | abi::kPipeRsFlatFirst, 0, abi::PipePolyMode::kLine, abi::PipePolyMode::kPoint},
    {"fan flat first", kProgVs, "void main() { gl_FragColor = gl_Color; }", PipePrim::kTriangleFan, 0, false,
     abi::kPipeRsFlatShade | abi::kPipeRsFlatFirst},
    // noperspective: written times w by the vertex stage, times 1 / w in the program; flat: R5xx GA_COLOR_CONTROL_PS3
    {"noperspective", kInterpVs, "#version 130\nnoperspective in vec4 lin; in vec4 sm;\nvoid main() { gl_FragColor = vec4(lin.xy, sm.xy) * 0.5 + 0.25; }",
     PipePrim::kTriangles, 0},
    {"noperspective lines", kInterpVs, "#version 130\nnoperspective in vec4 lin;\nvoid main() { gl_FragColor = lin * 0.5 + 0.25; }", PipePrim::kLineStrip, 0},
    {"flat varying", kInterpVs, "#version 130\nflat in vec4 fl; noperspective in vec4 lin;\nvoid main() { gl_FragColor = fl * 0.5 + lin.x * 0.25; }",
     PipePrim::kTriangleStrip, 0},
    {"flat varying first", kInterpVs, "#version 130\nflat in vec4 fl;\nvoid main() { gl_FragColor = fl * 0.5 + gl_Color * 0.25; }",
     PipePrim::kTriangleFan, 0, false, abi::kPipeRsFlatFirst},
    {"culled", kProgVs, "varying vec4 v1;\nvoid main() { gl_FragColor = v1; }", PipePrim::kTriangles, 0, false, 0, 0,
     abi::PipePolyMode::kFill, abi::PipePolyMode::kFill, abi::PipeCull::kBack},
    {"offset", kProgVs, "varying vec4 v1;\nvoid main() { gl_FragColor = v1; }", PipePrim::kTriangles, 0, false, abi::kPipeRsOffsetFill, 0,
     abi::PipePolyMode::kFill, abi::PipePolyMode::kFill, abi::PipeCull::kNone, 1.0f, true},
};

uint64_t g_run_seed = 1;

// Each case draws from a stream of its own, so that new cases leave the pictures of the others alone, and the outer
// stream goes on unchanged after it; R300_CASE="<where>=<seed>;..." replays the seeds failed cases printed
struct CaseStream {
    uint64_t outer = g_seed, seed;
    int failed = g_fail;
    explicit CaseStream(const std::string& where, const uint64_t* pinned = nullptr) {
        seed = g_run_seed ^ 0xcbf29ce484222325ull; // FNV-1a of the name, then the murmur3 finaliser
        for (const char c : where) seed = (seed ^ static_cast<uint8_t>(c)) * 0x100000001b3ull;
        seed ^= seed >> 33, seed *= 0xff51afd7ed558ccdull, seed ^= seed >> 33;
        if (pinned) seed = *pinned;
        if (const char* e = getenv("R300_CASE"))
            for (std::string_view l = e; !l.empty();) {
                const size_t end = std::min(l.find(';'), l.size()), eq = l.substr(0, end).rfind('=');
                if (eq != std::string_view::npos && l.substr(0, eq) == where) seed = strtoull(std::string(l.substr(eq + 1, end - eq - 1)).c_str(), nullptr, 0);
                l.remove_prefix(std::min(end + 1, l.size()));
            }
        g_seed = seed;
    }
    ~CaseStream() {
        if (g_fail != failed) printf("%s: R300_CASE=\"%s=%#llx\"\n", g_where.c_str(), g_where.c_str(), static_cast<unsigned long long>(seed));
        g_seed = outer;
    }
};

// Cases that failed once, replayed by every run with the seed and the rounds of test_programs that showed it
struct Pinned {
    CardKind kind;
    const char* name;
    uint32_t rounds;
    uint64_t seed;
};
constexpr Pinned kPinned[] = {
    {kRv515, "stippled lines", 3, 0x7a1ffc4c82cefae4ull},
    {kRv515, "line stipple", 3, 0x5562e7e73986d888ull},
    {kRs480, "two-sided stencil unfilled", 3, 0xed2479ecd0651d9aull},
    {kRv515, "stippled edges", 3, 0xa395aefa900b7a6cull},
    {kR420, "two-sided stencil lines", 27, 0x9254de5ae92a811ull},
    {kRv515, "wide lines", 27, 0x9d73c2663c8da1f9ull},
    {kRv515, "stippled edges", 27, 0xede033f7927a0199ull},
    {kR300, "two-sided stencil unfilled", 27, 0xdc256b18ccea2b2ull},
    {kRv515, "two-sided stencil unfilled", 27, 0x1a99c79bb7843ce1ull},
    {kRs480, "two-sided stencil lines", 27, 0xeadb61c9f370de82ull},
};

void test_programs(CardKind kind, uint32_t rounds, const Pinned* pin = nullptr) {
    open_card(kind);
    fb::r300::r300_init_programmable(&g_r300);
    namespace S = gpu::shader;
    constexpr uint32_t kVbAt = 10u << 20, kF = 16;
    uint32_t textures = 0, srgb_tex = 0;
    auto f = std::make_unique<P::Fixed>();
    // Depth of t on the card through a clear and triangles of a plain program; the reference takes it after the draw
    const std::unique_ptr<soft::Prog> plain = soft::build(kProgVs, "void main() { gl_FragColor = gl_Color; }");
    P::Shader* plain_hw[2] = {dev()->pipe_shader_create(dev(), plain->p.vs), dev()->pipe_shader_create(dev(), plain->p.fs)};
    auto depth_pass = [&](const P::Texture& t) {
        std::unique_ptr<P::State> zs(new_state(*f));
        zs->ff = nullptr, zs->ncolor = 0, zs->zs = level_of(t, 0, 0);
        zs->vp = {0, 0, static_cast<float>(t.width), static_cast<float>(t.height), 0, 1};
        zs->ds.depth_test = zs->ds.depth_write = true, zs->ds.depth_func = abi::PipeCompare::kLess;
        P::Clear zc;
        zc.mask = abi::kPipeClearDepth | abi::kPipeClearStencil | abi::kPipeClearNoMasks, zc.depth = frnd(0.6f, 1.0f);
        check(dev()->pipe_clear(dev(), *zs, zc), "%s: clear of the depth texture", g_where.c_str());
        check(g_r300.pipe->zmask_live, "%s: clear of the depth texture through the zmask", g_where.c_str());
        constexpr uint32_t kZbAt = (11u << 20), kVerts = 12, kF = 16;
        std::vector<float> v(size_t{kVerts} * kF);
        for (uint32_t i = 0; i < kVerts; ++i) {
            float* o = &v[size_t{i} * kF];
            o[0] = frnd(-1.2f, 1.2f), o[1] = frnd(-1.2f, 1.2f), o[2] = frnd(-0.8f, 0.8f), o[3] = 1.0f;
            for (int k = 4; k < 16; ++k) o[k] = 0.5f;
        }
        memcpy(g_emu.vram.data() + kZbAt, v.data(), v.size() * 4);
        zs->nattrib = 4;
        for (uint32_t a = 0; a < 4; ++a) zs->attrib[a] = {static_cast<uint8_t>(a == 0 ? 0 : a == 1 ? 3 : 6 + a), 0, PipeFmt::kR32G32B32A32Float, 16u * a};
        zs->vs = plain_hw[0], zs->fs = plain_hw[1], zs->vs_ir = &plain->p.vs, zs->fs_ir = &plain->p.fs;
        zs->vb[0] = {{kZbAt, v.size() * 4}, kF * 4, 0};
        P::Draw d;
        d.prim = PipePrim::kTriangles, d.count = kVerts;
        check(dev()->pipe_draw(dev(), *zs, d), "%s: depth pass", g_where.c_str());
    };
    for (const ProgCase& pc : kProgCases) {
        if (pc.r500 && kind != kRv515 && kind != kR520) continue;
        if (pin && strcmp(pc.name, pin->name)) continue;
        g_where = std::string(kCard[kind].name) + ", program " + pc.name + (pin ? ", pinned" : "");
        const CaseStream stream(g_where, pin ? &pin->seed : nullptr);
        const std::unique_ptr<soft::Prog> pr = soft::build(pc.vs, pc.fs);
        P::Shader* hw[2] = {dev()->pipe_shader_create(dev(), pr->p.vs), dev()->pipe_shader_create(dev(), pr->p.fs)};
        void* sw[2] = {gpusrv::g_sw_backend.shader_create(pr->p.vs), gpusrv::g_sw_backend.shader_create(pr->p.fs)};
        if (!check(hw[0] && hw[1] && sw[0] && sw[1], "%s: shaders", g_where.c_str())) continue;
        std::unique_ptr<P::State> st(new_state(*f));
        st->ff = nullptr;
        st->ncolor = 1, st->color[0] = window(PipeFmt::kB8G8R8A8Unorm, kColorAt), st->zs = window(PipeFmt::kZ24UnormS8Uint, kDepthAt);
        st->vp = {0, 0, 512, 256, 0, 1}; // larger than the target: normalized coordinates of grid positions are exact
        // no depth test: overlapping triangles in the order of the draw, without ties of their depths
        st->rs.flags |= ((pc.prim == PipePrim::kPoints && pc.line_width != 1.0f) || (pc.draw & kDrawFixed) ? 0u : abi::kPipeRsProgPointSize) | pc.rs;
        // GL's y against the rows in half the cases, from a bit of the seed so that the stream stays as it was
        if (stream.seed >> 40 & 1) st->rs.flags |= abi::kPipeRsWindowLowerLeft;
        st->rs.clip_mask = pc.clip;
        st->rs.poly_front = pc.front, st->rs.poly_back = pc.back, st->rs.cull = pc.cull, st->rs.line_width = st->rs.point_size = pc.line_width;
        st->rs.line_factor = static_cast<uint16_t>(1u + rnd(3)), st->rs.line_pattern = static_cast<uint16_t>(rnd(0x10000) | 1u);
        for (uint32_t& row : st->rs.poly_stipple) row = static_cast<uint32_t>(rnd(0x10000)) << 16 | static_cast<uint32_t>(rnd(0x10000));
        if (pc.offset || pc.depth) { // the last draw's depth at every pixel
            const float sign = pc.offset_clamp < 0.0f ? -1.0f : 1.0f; // a lower bound clamps offsets toward the viewer
            if (pc.offset) st->rs.offset_factor = 1.5f * sign, st->rs.offset_units = 64.0f * sign, st->rs.offset_clamp = pc.offset_clamp;
            st->ds.depth_test = st->ds.depth_write = true, st->ds.depth_func = abi::PipeCompare::kAlways;
        }
        P::Clear c;
        // the stencil too: the moved edges of an earlier case leave stencil values the reference has not
        c.mask = abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearStencil | abi::kPipeClearNoMasks, c.depth = 1.0f;
        if (pc.draw & kDrawStencil) { // states of each face
            st->ds.stencil = true;
            for (P::Stencil* s : {&st->ds.front, &st->ds.back}) {
                s->func = static_cast<PipeCompare>(rnd(8)), s->ref = static_cast<uint8_t>(rnd(256));
                s->mask = static_cast<uint8_t>(rnd(2) ? 0xff : rnd(256)), s->writemask = static_cast<uint8_t>(rnd(2) ? 0xff : rnd(256));
                s->fail = static_cast<abi::PipeStencilOp>(rnd(8)), s->zfail = static_cast<abi::PipeStencilOp>(rnd(8));
                s->zpass = static_cast<abi::PipeStencilOp>(rnd(8));
            }
            if (rnd(4) == 0) st->ds.back.ref = st->ds.front.ref, st->ds.back.mask = st->ds.front.mask, st->ds.back.writemask = st->ds.front.writemask;
            c.stencil = static_cast<uint8_t>(rnd(256));
        }
        clear_both(*st, c);
        for (uint32_t u = 0; u < 2; ++u)
            if (pc.textures >> u & 1u) {
                const int unit = pr->unit[u];
                if (!check(unit >= 0, "%s: sampler t%u", g_where.c_str(), u)) continue;
                P::TexBinding& b = st->tex[1][unit];
                b.samp.min = b.samp.mag = abi::PipeFilter::kLinear;
                // levels to 1 x 1 x 1, the wrap modes of each axis at random; linear filters, as point filters and
                // nearest levels have ties of fp24 against fp32 (the fixed function scenes take them)
                if (u == 0 && (pc.draw & kDrawShadow)) {
                    const bool one_d = strstr(pc.fs, "sampler1D");
                    b.tex = make_depth_texture(one_d ? PipeTexTarget::k1D : PipeTexTarget::k2D, 64, one_d ? 1 : 32, kTexAt, kind != kRv515 && kind != kR520);
                    b.samp.min = b.samp.mag = abi::PipeFilter::kNearest, b.samp.mip = abi::PipeMipFilter::kNone;
                    constexpr abi::PipeWrap kWraps[4] = {abi::PipeWrap::kRepeat, abi::PipeWrap::kMirroredRepeat, abi::PipeWrap::kClampToEdge,
                                                         abi::PipeWrap::kClampToBorder};
                    for (abi::PipeWrap& w : b.samp.wrap) w = kWraps[rnd(4)];
                    b.samp.border[0] = frnd(0.0f, 1.0f);
                    // mostly functions of pictures with both results
                    constexpr PipeCompare kSplit[4] = {PipeCompare::kLess, PipeCompare::kLessEqual, PipeCompare::kGreater, PipeCompare::kGreaterEqual};
                    const uint32_t func = rnd(4) ? static_cast<uint32_t>(kSplit[rnd(4)]) : static_cast<uint32_t>(rnd(8));
                    b.samp.compare = strstr(pc.fs, "Shadow") ? func : abi::kPipeNone;
                    // GL_DEPTH_TEXTURE_MODE luminance, intensity, alpha, red of (d, 0, 0, 1)
                    constexpr uint8_t kModes[4][4] = {{0, 0, 0, 5}, {0, 0, 0, 0}, {4, 4, 4, 0}, {0, 4, 4, 5}};
                    memcpy(b.tex.swizzle, kModes[rnd(4)], 4);
                    if (pc.draw & kDrawDepthPass) depth_pass(b.tex);
                    continue;
                }
                if (u == 0 && (pc.draw & kDrawNpot)) {
                    constexpr uint32_t kSizes[5][2] = {{45, 70}, {33, 18}, {100, 7}, {21, 64}, {64, 21}};
                    const uint32_t* sz = kSizes[rnd(5)];
                    const uint32_t full = fb::fixed::log2_floor(std::max(sz[0], sz[1])) + 1u, levels = rnd(4) ? full : 1u;
                    b.tex = make_texture(PipeTexTarget::k2D, sz[0], sz[1], rnd(2) ? PipeFmt::kB8G8R8A8Unorm : PipeFmt::kB5G6R5Unorm, levels, kTexAt);
                    // a level of a pyramid alone through the pitch; linear levels, as nearest ones have ties of fp24
                    if (levels > 1u && rnd(3) == 0) b.tex.base_level = 1u + rnd(2);
                    b.samp.mip = rnd(3) ? abi::PipeMipFilter::kLinear : abi::PipeMipFilter::kNone;
                    constexpr abi::PipeWrap kWraps[3] = {abi::PipeWrap::kClampToEdge, abi::PipeWrap::kClampToBorder, abi::PipeWrap::kClamp};
                    for (abi::PipeWrap& w : b.samp.wrap) w = kWraps[rnd(3)];
                    continue;
                }
                if (u == 0 && (pc.draw & kDrawVolume)) {
                    b.tex = make_texture(PipeTexTarget::k3D, 16, 8, PipeFmt::kB8G8R8A8Unorm, 5, kTexAt, 4);
                    b.samp.mip = abi::PipeMipFilter::kLinear;
                    constexpr abi::PipeWrap kWraps[3] = {abi::PipeWrap::kRepeat, abi::PipeWrap::kMirroredRepeat, abi::PipeWrap::kClampToEdge};
                    for (abi::PipeWrap& w : b.samp.wrap) w = kWraps[rnd(3)];
                    continue;
                }
                // every other one sRGB (GL_EXT_texture_sRGB), DXT of each kind among them
                constexpr PipeFmt kSrgb[5] = {PipeFmt::kB8G8R8A8Srgb, PipeFmt::kR8G8B8A8Srgb, PipeFmt::kBc1Srgb, PipeFmt::kBc2Srgb, PipeFmt::kBc3Srgb};
                const PipeFmt tf = textures % 2 ? PipeFmt::kB8G8R8A8Unorm : kSrgb[rnd(5)];
                srgb_tex += P::fmt_info(tf).srgb, textures++;
                b.tex = make_texture(PipeTexTarget::k2D, 32, 16, tf, 1, kTexAt + u * kTexRoom);
                b.samp.mip = abi::PipeMipFilter::kNone;
                b.samp.wrap[0] = b.samp.wrap[1] = abi::PipeWrap::kRepeat;
                // the border colour, which the card stores in the format and decodes with the texels: values it holds
                if (P::fmt_info(tf).srgb && rnd(2)) {
                    b.samp.wrap[0] = b.samp.wrap[1] = abi::PipeWrap::kClampToBorder;
                    for (uint32_t k = 0; k < 4; ++k) b.samp.border[k] = k < 3 ? gpu::sw::srgb8(rnd(256)) : static_cast<float>(rnd(256)) / 255.0f;
                }
            }
        if (pc.draw & kDrawDepthPass) st->zs = {}; // which would take the zmask to memory
        // uniforms: random vec4s for every constant buffer of both stages
        std::vector<std::vector<float>> cb;
        const S::Module* mods[2] = {&pr->p.vs, &pr->p.fs};
        for (uint32_t sgi = 0; sgi < 2; ++sgi)
            for (const S::ConstBuf& b : mods[sgi]->cbufs) {
                cb.emplace_back(b.vec4s * 4u);
                for (float& x : cb.back()) x = frnd(-1.5f, 1.5f);
                st->cb[sgi][b.binding] = {reinterpret_cast<const uint8_t*>(cb.back().data()), {}, static_cast<uint32_t>(cb.back().size() * 4)};
            }
        st->nattrib = 4;
        for (uint32_t a = 0; a < 4; ++a) st->attrib[a] = {static_cast<uint8_t>(a == 0 ? 0 : a == 1 ? 3 : 6 + a), 0, PipeFmt::kR32G32B32A32Float, 16u * a};
        if (pc.draw & kDrawConstColor) {
            st->nattrib = 3, st->attrib[1] = st->attrib[2], st->attrib[2] = st->attrib[3];
            for (uint32_t k = 0; k < 4; ++k) {
                const float f = frnd(0.0f, 1.0f);
                memcpy(&st->attrib_value[3][k], &f, 4);
            }
        }
        const uint32_t per = pc.prim == PipePrim::kTriangles ? 3 : pc.prim == PipePrim::kLines ? 2 : 1;
        const uint32_t n = per * (4 + rounds) + (per == 1 && pc.prim != PipePrim::kPoints ? 2u : 0u);
        std::vector<float> data(size_t{n} * kF);
        // quads and polygons convex, whose split into triangles GL leaves open otherwise
        float cx = 0.0f, cy = 0.0f, rad = 0.0f, a0 = 0.0f, top = 0.0f, bottom = 0.0f;
        auto snap = [](float v) { return std::round(v * 16.0f) / 16.0f; };
        for (uint32_t i = 0; i < n; ++i) {
            float* o = &data[size_t{i} * kF];
            // window positions on the card's subpixel grid, w a power of two: clip coordinates that divide exactly
            // w = 1: stippled lines, as the card interpolates the GA's stipple coordinate with perspective (UNVERIFIED);
            // derivatives, whose coarse (card) and fine (reference) values agree on inputs linear in the window
            const float w = pc.rs & abi::kPipeRsLineStipple || pc.r500 ? 1.0f : static_cast<float>(1u << rnd(3)) * 0.5f;
            float xw = grid(0.0f, kW), yw = grid(0.0f, kH); // in the target: no clipping, which moves vertices off the grid
            if (pc.prim == PipePrim::kQuads) {
                if (i % 4 == 0) cx = frnd(45.0f, kW - 45.0f), cy = frnd(45.0f, kH - 45.0f), rad = frnd(8.0f, 40.0f), a0 = frnd(0.0f, 6.28f);
                const float a = a0 + static_cast<float>(i % 4) * 1.5708f + frnd(-0.4f, 0.4f);
                xw = snap(cx + rad * std::cos(a)), yw = snap(cy + rad * std::sin(a));
            } else if (pc.prim == PipePrim::kQuadStrip) {
                if (i % 2 == 0) top = frnd(4.0f, kH * 0.5f - 4.0f), bottom = frnd(kH * 0.5f + 4.0f, kH - 4.0f);
                xw = snap(4.0f + (kW - 8.0f) * static_cast<float>(i / 2) / static_cast<float>(n / 2)), yw = snap(i % 2 ? bottom : top);
            } else if (pc.prim == PipePrim::kPolygon) {
                const float a = 6.2832f * static_cast<float>(i) / static_cast<float>(n);
                xw = snap(kW * 0.5f + kH * 0.45f * std::cos(a)), yw = snap(kH * 0.5f + kH * 0.45f * std::sin(a));
            }
            // points of tnl a quarter pixel off the centres: no ties of their squares, which tnl rounds as GL does
            if (pc.draw & kDrawFixed) xw = std::floor(xw) + 0.75f, yw = std::floor(yw) + 0.75f;
            if (pc.draw & kDrawTies) xw = std::floor(xw) + (rnd(2) ? 0.5f : 0.0f), yw = std::floor(yw) + (rnd(2) ? 0.5f : 0.0f);
            o[0] = (xw / 256.0f - 1.0f) * w, o[1] = (yw / 128.0f - 1.0f) * w, o[2] = frnd(-0.9f, 0.9f) * w, o[3] = w;
            for (int k = 4; k < 8; ++k) o[k] = frnd(0.0f, 1.0f);
            for (int k = 8; k < 16; ++k) o[k] = frnd(-1.0f, 2.0f);
            o[11] = frnd(0.5f, 1.5f), o[15] = frnd(0.5f, 1.5f);
        }
        memcpy(g_emu.vram.data() + kVbAt, data.data(), data.size() * 4);
        P::Draw d;
        d.prim = pc.prim, d.count = n;
        // indices: each vertex once in random order, restarts between primitives of a strip or fan
        std::vector<uint16_t> ix;
        constexpr uint32_t kIbAt = kVbAt + (2u << 20);
        if (pc.draw & kDrawIndexed) {
            for (uint32_t i = 0; i < n; ++i) ix.push_back(static_cast<uint16_t>(i));
            for (uint32_t i = n; i > 1; --i) std::swap(ix[i - 1], ix[rnd(i)]);
            if (per == 1)
                for (uint32_t i = 5; i + 3 < ix.size(); i += 4 + rnd(4)) ix.insert(ix.begin() + i, 0xffff);
            memcpy(g_emu.vram.data() + kIbAt, ix.data(), ix.size() * 2);
            d.indexed = true, d.count = static_cast<uint32_t>(ix.size());
            st->ib = {{kIbAt, ix.size() * 2}, 2, per == 1, 0xffff, 0};
        }
        st->vs = hw[0], st->fs = hw[1], st->vs_ir = &pr->p.vs, st->fs_ir = &pr->p.fs;
        st->vb[0] = {{kVbAt, data.size() * 4}, kF * 4, 0};
        const bool no_fbuf = strstr(pc.name, "(fbufxy 0)"); // the debug switch
        // the PVS runs the vertex stage of every draw on chips with vertex engines, but FragCoord on lines
        const bool edges_stipple = (pc.rs & abi::kPipeRsLineStipple) && pc.front == abi::PipePolyMode::kLine;
        // offset the SU cannot do (clamped, or with depth clamp): R5xx in the program from derivatives, else the CPU
        const bool r5xx = kind == kRv515 || kind == kR520;
        const bool fs_offset = pc.offset && ((pc.rs & abi::kPipeRsDepthClamp) || pc.offset_clamp != 0.0f);
        const bool strip_stipple = (pc.rs & abi::kPipeRsLineStipple) && (pc.prim == PipePrim::kLineStrip || pc.prim == PipePrim::kLineLoop);
        const bool flat_tex = strstr(pc.fs, "flat in") && !r5xx; // R3xx/R4xx shade colours flat only
        // gl_FragCoord.xy of lines: R5xx from the RS's pixel position, else the CPU (points: the stuffed coordinates)
        const bool frag_xy = strstr(pc.fs, "gl_FragCoord") && pc.prim == PipePrim::kLines && (!r5xx || no_fbuf);
        // the R3xx/R4xx stencil reference of each face, of the facing the CPU's vertex stage gives (face_refs)
        const P::Stencil &sf = st->ds.front, &sb = st->ds.back;
        const bool face_refs = (pc.draw & kDrawStencil) && !r5xx && pc.prim != PipePrim::kLines &&
                               (sf.ref != sb.ref || sf.mask != sb.mask || sf.writemask != sb.writemask);
        const bool tcl = kind != kRs480 && !frag_xy && !edges_stipple && !flat_tex &&
                         !(fs_offset && !r5xx) && !strip_stipple && !face_refs && !(pc.draw & kDrawFixed);
        // the CPU's vertex stage puts what the SU draws on its 1/16 grid after clipping, the PVS before (not modelled)
        st->rs.subpixel_bits = tcl ? 0 : 4;
        const uint64_t tcl_before = g_emu.tcl_vertices;
        if (no_fbuf) check(dev()->hw_set(dev(), "fbufxy", 6, 0), "%s: set fbufxy", g_where.c_str());
        bool ok;
        if (pc.draw & kDrawFixed) {
            P::Fixed ff;
            P::State fst = *st;
            fst.ff = &ff, fst.vs = fst.fs = nullptr, fst.vs_ir = fst.fs_ir = nullptr;
            fst.vb[0] = {{reinterpret_cast<uintptr_t>(data.data()), data.size() * 4}, kF * 4, 0}; // tnl reads CPU memory
            if (d.indexed) fst.ib.mem = {reinterpret_cast<uintptr_t>(ix.data()), ix.size() * 2};
            fb::tnl::Cursor at;
            fb::tnl::Result r;
            do {
                uint32_t budget = 1u << 16;
                r = fb::tnl::draw(dev(), fst, d, at, budget);
            } while (r == fb::tnl::Result::kMore);
            ok = r == fb::tnl::Result::kDone;
        } else {
            ok = dev()->pipe_draw(dev(), *st, d);
        }
        if (no_fbuf) dev()->hw_set(dev(), "fbufxy", 6, 1);
        check(ok, "%s: draw", g_where.c_str());
        // the reference, with the depth the card drew (after the draw, which took the zmask to memory)
        if (pc.draw & kDrawDepthPass) {
            const P::Texture& t = st->tex[1][pr->unit[0]].tex;
            std::vector<uint32_t> px(size_t{t.width} * t.height);
            check(dev()->pipe_tex_read(dev(), t, 0, 0, 0, 0, t.width, t.height, px.data()), "%s: drawn depth", g_where.c_str());
            for (uint32_t& w : px) w = kind != kRv515 && kind != kR520 ? depth16(w) : w;
            memcpy(g_mem + soft::texels_at(t.mem.vram), px.data(), px.size() * 4);
        }
        // shadow compares within the error of the US's coordinates: up to 4 roundings of values up to 2, fp24 (R3xx/R4xx) 2^-14,
        // fp32 2^-21; r against the depth, s and t against the borders of the nearest texels
        const bool shadow = (pc.draw & kDrawShadow) && st->tex[1][pr->unit[0]].samp.compare != abi::kPipeNone;
        const float tc_error = kind == kRv515 || kind == kR520 ? 0x1p-21f : 0x1p-14f;
        const uint32_t r_error = static_cast<uint32_t>(tc_error * 16777216.0f); // in steps of 24-bit depth
        std::vector<uint8_t> start[2];
        if (shadow) start[0] = ref_save(st->color[0]), start[1] = ref_save(st->zs);
        auto rs = std::make_unique<P::State>(*st);
        const auto base = reinterpret_cast<uintptr_t>(g_mem);
        rs->color[0] = soft::tight(st->color[0]), rs->zs = soft::tight(st->zs);
        rs->color[0].mem.vram += base, rs->zs.mem.vram += base;
        rs->vs = static_cast<P::Shader*>(sw[0]), rs->fs = static_cast<P::Shader*>(sw[1]);
        rs->vb[0] = {{reinterpret_cast<uintptr_t>(data.data()), data.size() * 4}, kF * 4, 0};
        if (d.indexed) rs->ib.mem = {reinterpret_cast<uintptr_t>(ix.data()), ix.size() * 2};
        // lines of the GA and the CPU's quads: corners with their end's values, inputs by the major axis (UNVERIFIED for
        // the GA, emu.h ga_line)
        rs->rs.line_major = 1;
        for (uint32_t u = 0; u < P::kMaxUnits; ++u) {
            P::TexBinding& t = rs->tex[1][u];
            if (t.tex.mem.size) t.tex.driver_layout = false, t.tex.mem.vram = soft::texels_at(t.tex.mem.vram) + base;
        }
        check(gpusrv::g_sw_backend.draw(nullptr, ~uint64_t{0}, *rs, d, nullptr, nullptr), "%s: reference", g_where.c_str());
        g_rig.finish();
        check((g_emu.tcl_vertices > tcl_before) == tcl, "%s: vertex stage on the %s", g_where.c_str(), tcl ? "PVS" : "CPU");
        const std::vector<uint32_t> got = pixels(st->color[0], true), want = pixels(st->color[0], false);
        // the references of the results 0 and 1, of r <= d + r_error and r >= d - r_error (d within r_error of r: either result),
        // and with s and t tc_error off
        std::vector<std::vector<uint32_t>> tie;
        std::vector<uint32_t> res[2], near_d[2];
        if (shadow) {
            const std::vector<uint8_t> end[2] = {ref_save(st->color[0]), ref_save(st->zs)};
            auto ref = [&] {
                ref_load(st->color[0], start[0]), ref_load(st->zs, start[1]);
                check(gpusrv::g_sw_backend.draw(nullptr, ~uint64_t{0}, *rs, d, nullptr, nullptr), "%s: reference of shadow ties", g_where.c_str());
                return pixels(st->color[0], false);
            };
            P::TexBinding& t = rs->tex[1][pr->unit[0]];
            const P::TexBinding keep = t;
            for (int k = 0; k < 2; ++k) t.samp.compare = static_cast<uint32_t>(k ? PipeCompare::kAlways : PipeCompare::kNever), res[k] = ref();
            const auto* src = reinterpret_cast<const uint32_t*>(keep.tex.mem.vram);
            std::vector<uint32_t> moved_z(size_t{t.tex.width} * t.tex.height);
            for (int k = 0; k < 2; ++k) {
                for (size_t i = 0; i < moved_z.size(); ++i) {
                    const uint32_t z = src[i] & 0xffffffu;
                    moved_z[i] = (src[i] & 0xff000000u) | (k ? std::min(z + r_error, 0xffffffu) : z > r_error ? z - r_error : 0u);
                }
                t.tex.mem = {reinterpret_cast<uintptr_t>(moved_z.data()), moved_z.size() * 4};
                t.samp.border[0] = keep.samp.border[0] + (k ? tc_error : -tc_error);
                t.samp.compare = static_cast<uint32_t>(k ? PipeCompare::kLessEqual : PipeCompare::kGreaterEqual);
                near_d[k] = ref();
            }
            t = keep;
            std::vector<float> moved_v;
            for (int k = 0; k < 4; ++k) { // a_tc0.st
                moved_v = data;
                for (size_t i = 0; i < moved_v.size(); i += kF) moved_v[i + 8] += k & 1 ? tc_error : -tc_error, moved_v[i + 9] += k & 2 ? tc_error : -tc_error;
                rs->vb[0].mem = {reinterpret_cast<uintptr_t>(moved_v.data()), moved_v.size() * 4};
                tie.push_back(ref());
            }
            rs->vb[0].mem = {reinterpret_cast<uintptr_t>(data.data()), data.size() * 4};
            ref_load(st->color[0], end[0]), ref_load(st->zs, end[1]);
        }
        // clip distances: the reference interpolates at the clipped vertices, the card the whole primitive (one more step)
        const uint32_t tol = (kCard[kind].chip == emu::Card::kRv515 || kCard[kind].chip == emu::Card::kR520 ? 1 : 3) + (pc.clip ? 1 : 0);
        auto err = [](uint32_t a, uint32_t b) {
            uint32_t e = 0;
            for (int k = 0; k < 32; k += 8) e = std::max(e, static_cast<uint32_t>(std::abs(int(a >> k & 255) - int(b >> k & 255))));
            return e;
        };
        // Lines and points: the card has the corners of their squares and parallelograms in steps of 1/16 pixel, the
        // software pipe in steps of 1/256, which decides pixel centres on their edges; branches: fp24 against fp32
        // decides compares near the boundary. A pixel passes when the edge moved by one: its colour is at a neighbour
        // in the other picture, within the colour steps to its neighbours in its own
        const bool edges = pc.edges || pc.prim != PipePrim::kTriangles || pc.front != abi::PipePolyMode::kFill || pc.back != abi::PipePolyMode::kFill;
        auto at = [&](int x, int y) { return x >= 0 && y >= 0 && x < int(kW) && y < int(kH); };
        auto near = [&](const std::vector<uint32_t>& a, const std::vector<uint32_t>& b, size_t i) {
            const int x = static_cast<int>(i % kW), y = static_cast<int>(i / kW);
            uint32_t step = 0;
            for (int dy = -1; dy <= 1; ++dy)
                for (int dx = -1; dx <= 1; ++dx)
                    if (at(x + dx, y + dy) && a[size_t(y + dy) * kW + size_t(x + dx)]) step = std::max(step, err(a[i], a[size_t(y + dy) * kW + size_t(x + dx)]));
            for (int dy = -1; dy <= 1; ++dy)
                for (int dx = -1; dx <= 1; ++dx)
                    if (at(x + dx, y + dy) && err(a[i], b[size_t(y + dy) * kW + size_t(x + dx)]) <= tol + step) return true;
            return false;
        };
        uint32_t bad = 0, drawn = 0, worst = 0, moved = 0, undecided = 0;
        for (size_t i = 0; i < got.size(); ++i) {
            drawn += want[i] != 0u;
            uint32_t e = err(got[i], want[i]);
            if (e > tol && edges && near(got, want, i) && near(want, got, i)) e = 0, ++moved;
            for (size_t k = 0; e > tol && k < tie.size(); ++k)
                if (err(got[i], tie[k][i]) <= tol) e = 0, ++undecided;
            if (e > tol && shadow && near_d[0][i] == res[1][i] && near_d[1][i] == res[1][i] && (err(got[i], res[0][i]) <= tol || err(got[i], res[1][i]) <= tol))
                e = 0, ++undecided;
            if (e > tol && ++bad <= 4 && getenv("R300_DIFF")) printf("  %zu,%zu: %08x want %08x\n", i % kW, i / kW, got[i], want[i]);
            if (e > tol) worst = std::max(worst, e);
        }
        if (pc.offset || pc.depth) {
            const std::vector<uint32_t> hz = pixels(st->zs, true), sz = pixels(st->zs, false);
            // depth from the program: the R3xx/R4xx US computes z / w * scale + offset in fp24, 16 bits of mantissa on
            // terms up to 2: 2^-15
            const bool fp24 = (pc.rs & abi::kPipeRsDepthClamp) && kind != kRv515 && kind != kR520;
            uint32_t zbad = 0;
            for (size_t i = 0; i < hz.size(); ++i)
                if (got[i] == want[i] && distance(st->zs.fmt, hz[i], sz[i]) > std::max(g_rig.z24_tolerance, fp24 ? 0x200u : 0u) &&
                    ++zbad <= 4 && getenv("R300_DIFF"))
                    printf("  %zu,%zu: depth %08x want %08x\n", i % kW, i / kW, hz[i], sz[i]);
            check(zbad == 0, "%s: depth of %u pixels differs", g_where.c_str(), zbad);
        }
        if (pc.draw & kDrawStencil) {
            const std::vector<uint32_t> hz = pixels(st->zs, true), sz = pixels(st->zs, false);
            uint32_t sbad = 0;
            // moved edges, also of fragments that fail the stencil test and leave no colour: the value at a neighbour
            auto snear = [&](const std::vector<uint32_t>& a, const std::vector<uint32_t>& b, size_t i) {
                const int x = static_cast<int>(i % kW), y = static_cast<int>(i / kW);
                for (int dy = -1; dy <= 1; ++dy)
                    for (int dx = -1; dx <= 1; ++dx)
                        if (at(x + dx, y + dy) && a[i] >> 24 == b[size_t(y + dy) * kW + size_t(x + dx)] >> 24) return true;
                return false;
            };
            uint32_t smoved = 0, touched = 0;
            for (size_t i = 0; i < hz.size(); ++i) {
                touched += want[i] != 0u || sz[i] >> 24 != c.stencil;
                if (got[i] == want[i] && hz[i] >> 24 != sz[i] >> 24 && !(edges && snear(hz, sz, i) && snear(sz, hz, i) && ++smoved) &&
                    ++sbad <= 4 && getenv("R300_DIFF"))
                    printf("  %zu,%zu: stencil %02x want %02x\n", i % kW, i / kW, hz[i] >> 24, sz[i] >> 24);
            }
            check(sbad == 0, "%s: stencil of %u pixels differs", g_where.c_str(), sbad);
            check(smoved * 25u <= touched, "%s: stencil of %u of %u pixels on moved edges", g_where.c_str(), smoved, touched);
        }
        printf("%-10s program %-12s %6u pixels, %4u differ (largest %u), %u on moved edges\n", kCard[kind].name, pc.name, drawn, bad, worst, moved);
        check(bad == 0, "%s: %u of %u pixels differ, by up to %u", g_where.c_str(), bad, drawn, worst);
        if (undecided) printf("%s: %u pixels of compares within the error of the coordinates\n", g_where.c_str(), undecided);
        check(undecided <= 4 + drawn / 200, "%s: %u of %u pixels only within the error of the coordinates", g_where.c_str(), undecided, drawn);
        // ties only: up to 2% of the pixels, 4% of thin lines and points
        const bool thin = pc.prim == PipePrim::kLines || pc.prim == PipePrim::kLineStrip || pc.prim == PipePrim::kLineLoop || pc.prim == PipePrim::kPoints ||
                          pc.front != abi::PipePolyMode::kFill || pc.back != abi::PipePolyMode::kFill;
        // fb::fallback cuts stippled lines into dashes whose ends land off the line on the card's 1/16 subpixels: 8%
        const bool dashes = (pc.rs & abi::kPipeRsLineStipple) && !tcl;
        check(moved * (dashes ? 12u : thin ? 25u : 50u) <= drawn, "%s: %u of %u pixels on moved edges", g_where.c_str(), moved, drawn);
        // points, lines and unfilled polygons without stipple follow the reference's tie rules exactly
        if (thin && !(pc.rs & abi::kPipeRsLineStipple)) check(moved == 0, "%s: %u of %u pixels of points or lines moved", g_where.c_str(), moved, drawn);
        // the edge rule of GL's grid decides every tie: none may move (UNVERIFIED: the card's ER_POINT top and bottom)
        if (pc.draw & kDrawTies) check(moved == 0 && drawn > 0, "%s: %u of %u pixels on ties moved", g_where.c_str(), moved, drawn);
        for (P::Shader* h : hw) dev()->pipe_shader_destroy(dev(), h);
        for (void* p : sw) gpusrv::g_sw_backend.shader_destroy(p);
    }
    if (!pin) {
        printf("%-10s program textures: %u, %u of them sRGB\n", kCard[kind].name, textures, srgb_tex);
        check(srgb_tex > 0, "%s: no sRGB textures", kCard[kind].name);
    }
    for (P::Shader* h : plain_hw) dev()->pipe_shader_destroy(dev(), h);
}

// Occlusion queries: the samples of counted draws through HiZ, clears and uncounted draws between them, a draw
// without a depth buffer, and enough intervals that the slots of the counts are collected while queries are open
void test_queries(CardKind kind) {
    open_card(kind);
    g_where = std::string(kCard[kind].name) + ", queries";
    auto f = std::make_unique<P::Fixed>();
    std::unique_ptr<P::State> st(new_state(*f));
    st->ncolor = 1, st->color[0] = window(PipeFmt::kB8G8R8A8Unorm, kColorAt), st->zs = window(PipeFmt::kZ24UnormS8Uint, kDepthAt);
    plain_env(f->unit[0].env);
    auto draw = [&](bool count, float z, uint32_t color, float x0, float x1, float h) {
        std::vector<float> d;
        quad(d, 0, x0, x1, h, z, color, nullptr);
        fb::tnl::Batch b;
        b.data = d.data(), b.verts = 6, b.stride = 6, b.units = 0;
        st->ds.depth_test = st->zs.valid(), st->ds.depth_write = true, st->ds.depth_func = PipeCompare::kLess, st->count_samples = count;
        check(dev()->draw_tris(dev(), *st, b), "%s: draw", g_where.c_str());
        st->count_samples = false;
        on_reference(*st, nullptr, &b);
    };
    auto clear = [&](float z, P::Rect part) {
        P::Clear c;
        c.mask = abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearNoMasks, c.depth = z;
        st->scissor_en = part.w != kW || part.h != kH, st->scissor = part;
        check(clear_both(*st, c), "%s: clear", g_where.c_str());
        st->scissor_en = false;
    };
    auto result = [&](P::Query* q, uint64_t want, const char* what) {
        uint64_t got = ~uint64_t{0};
        check(dev()->pipe_query_result(dev(), q, true, got) == fb::QueryState::kReady && got == want, "%s, %s: %llu samples, want %llu",
              g_where.c_str(), what, static_cast<unsigned long long>(got), static_cast<unsigned long long>(want));
    };
    clear(1.0f, {0, 0, kW, kH});
    P::Query* q = dev()->pipe_query_create(dev(), abi::PipeQueryType::kSamplesPassed, 0);
    check(q && dev()->pipe_query_begin(dev(), q), "%s: begin", g_where.c_str());
    draw(true, 0.5f, 0xff0000ffu, 0, kW, kH);
    draw(true, 0.9f, 0xff00ff00u, 0, 100, 100); // fails the depth test, HiZ prunes it
    clear(0.6f, {40, 30, 120, 80});             // a draw of the 3D engine, not counted
    draw(false, 0.1f, 0xff808080u, 0, 50, 50);  // of another context
    draw(true, 0.2f, 0xffff0000u, 0, 200, 150);
    check(dev()->pipe_query_end(dev(), q), "%s: end", g_where.c_str());
    result(q, uint64_t{kW} * kH + (200 * 150 - 50 * 50), "draws, clears and uncounted draws");
    // the same query again adds to its result
    check(dev()->pipe_query_begin(dev(), q), "%s: begin again", g_where.c_str());
    draw(true, 0.05f, 0xffffff00u, 0, 30, 20);
    check(dev()->pipe_query_end(dev(), q), "%s: end again", g_where.c_str());
    result(q, uint64_t{kW} * kH + (200 * 150 - 50 * 50) + 30 * 20, "a second interval");
    dev()->pipe_query_destroy(dev(), q);
    // without a depth buffer every sample of the draw counts
    const P::Surface zs = st->zs;
    st->zs = {};
    q = dev()->pipe_query_create(dev(), abi::PipeQueryType::kSamplesPassed, 0);
    check(dev()->pipe_query_begin(dev(), q), "%s: begin", g_where.c_str());
    draw(true, 0.5f, 0xff00ffffu, 10, 90, 70);
    check(dev()->pipe_query_end(dev(), q), "%s: end", g_where.c_str());
    result(q, 80 * 70, "no depth buffer");
    dev()->pipe_query_destroy(dev(), q);
    st->zs = zs;
    // intervals of many queries, more than the slots hold
    std::vector<P::Query*> qs(200);
    clear(1.0f, {0, 0, kW, kH});
    const uint64_t writes = g_emu.zpass_writes;
    for (uint32_t round = 0; round < 2; ++round)
        for (uint32_t i = 0; i < qs.size(); ++i) {
            if (!round) qs[i] = dev()->pipe_query_create(dev(), abi::PipeQueryType::kSamplesPassed, 0);
            check(dev()->pipe_query_begin(dev(), qs[i]), "%s: begin %u", g_where.c_str(), i);
            draw(true, 1.0f - static_cast<float>(round * qs.size() + i + 1) / 1024.0f, 0xff000000u | i, 0, 1 + i % kW, 1);
            check(dev()->pipe_query_end(dev(), qs[i]), "%s: end %u", g_where.c_str(), i);
        }
    for (uint32_t i = 0; i < qs.size(); ++i) {
        result(qs[i], 2 * (1 + i % kW), "many intervals");
        dev()->pipe_query_destroy(dev(), qs[i]);
    }
    check(g_emu.zpass_writes - writes == 2 * qs.size() * g_emu.pipes(), "%s: counts of every pipe", g_where.c_str());
}

// Subsample buffers of 2 and 4 samples (r5xx 10.8): each sample against the software pipe, with the sample mask, alpha
// to coverage and the depth of each sample; then colour resolves of a part into a single-sampled target
void test_msaa(CardKind kind) {
    open_card(kind);
    fb::r300::r300_init_programmable(&g_r300);
    abi::PipeCaps caps{};
    dev()->pipe_caps(dev(), caps);
    check(caps.sample_counts == (1u | 2u | 4u), "%s: sample counts %x", kCard[kind].name, caps.sample_counts);
    // 32-bit colour and depth only (r5xx 10.8.1)
    for (const PipeFmt f : {PipeFmt::kB8G8R8A8Unorm, PipeFmt::kB5G6R5Unorm, PipeFmt::kZ24UnormS8Uint, PipeFmt::kZ16Unorm})
        check(!(dev()->pipe_fmt_caps(dev(), f) & abi::kFmtCapMultisample) == (f == PipeFmt::kB5G6R5Unorm), "%s: multisampling of format %u",
              kCard[kind].name, static_cast<uint32_t>(f));
    constexpr uint32_t kMsAt = 6u << 20, kMsZAt = 8u << 20, kVbAt = 10u << 20, kF = 16, kTris = 24;
    const std::unique_ptr<soft::Prog> pr = soft::build(kProgVs, "void main() { gl_FragColor = gl_Color; }");
    // workaround until early_depth is split into explicit and inferred early tests: the software pipe takes the linker's
    // hint as forced early tests also with alpha to coverage, where GL 4.6 17.3.1 drops samples before the depth test
    pr->p.fs.early_depth = false;
    P::Shader* hw[2] = {dev()->pipe_shader_create(dev(), pr->p.vs), dev()->pipe_shader_create(dev(), pr->p.fs)};
    void* sw[2] = {gpusrv::g_sw_backend.shader_create(pr->p.vs), gpusrv::g_sw_backend.shader_create(pr->p.fs)};
    auto f = std::make_unique<P::Fixed>();
    for (const uint32_t n : {2u, 4u})
        for (uint32_t round = 0; round < 4; ++round) {
            g_where = std::string(kCard[kind].name) + ", " + std::to_string(n) + " samples, round " + std::to_string(round);
            const CaseStream stream(g_where);
            // the card's subsample buffers and the reference's planes of samples
            P::Surface ms[2], ref[2];
            std::vector<uint8_t> planes[2];
            for (uint32_t i = 0; i < 2; ++i) {
                P::Texture t;
                t.fmt = i ? PipeFmt::kZ24UnormS8Uint : PipeFmt::kB8G8R8A8Unorm, t.width = kW, t.height = kH, t.samples = n, t.driver_layout = true;
                const uint64_t bytes = dev()->pipe_tex_size(dev(), t);
                check(bytes && bytes <= (2u << 20), "%s: size of the subsample buffer %u", g_where.c_str(), i);
                P::Surface& c = ms[i];
                c.fmt = t.fmt, c.width = c.tex_width = kW, c.height = c.tex_height = kH, c.samples = n, c.mem = {i ? kMsZAt : kMsAt, bytes};
                planes[i].assign(size_t{kW} * kH * 4 * n, 0);
                P::Surface& r = ref[i];
                r.fmt = t.fmt, r.width = kW, r.height = kH, r.samples = n, r.pitch = kW * 4, r.sample_stride = uint64_t{kW} * kH * 4;
                r.mem = {reinterpret_cast<uintptr_t>(planes[i].data()), planes[i].size()};
            }
            std::unique_ptr<P::State> st(new_state(*f));
            st->ff = nullptr, st->ncolor = 1, st->color[0] = ms[0], st->zs = ms[1];
            st->vp = {0, 0, 512, 256, 0, 1};
            st->rs.flags |= abi::kPipeRsMultisample;
            st->ds.depth_test = st->ds.depth_write = true, st->ds.depth_func = PipeCompare::kLess;
            st->ms.mask = round & 1 ? static_cast<uint32_t>(rnd(1u << n)) | 1u << rnd(n) : ~0u;
            st->ms.alpha_to_coverage = round & 2;
            auto rs = std::make_unique<P::State>(*st);
            rs->color[0] = ref[0], rs->zs = ref[1];
            rs->vs = static_cast<P::Shader*>(sw[0]), rs->fs = static_cast<P::Shader*>(sw[1]);
            P::Clear c;
            c.mask = abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearStencil | abi::kPipeClearNoMasks, c.depth = 1.0f;
            for (float& v : c.color) v = static_cast<float>(rnd(256)) / 255.0f;
            check(dev()->pipe_clear(dev(), *st, c), "%s: clear", g_where.c_str());
            check(gpusrv::g_sw_backend.clear(nullptr, ~uint64_t{0}, *rs, c), "%s: reference clear", g_where.c_str());
            // triangles of one colour and depth each, apart in depth: no ties of the depth test; corners on the 1/16 grid in the
            // target, as clipping moves them off it
            std::vector<float> data(size_t{kTris} * 3 * kF);
            for (uint32_t i = 0; i < kTris * 3; ++i) {
                float* o = &data[size_t{i} * kF];
                const float* first = &data[size_t{i / 3 * 3} * kF];
                o[0] = grid(0.0f, kW) / 256.0f - 1.0f, o[1] = grid(0.0f, kH) / 128.0f - 1.0f, o[3] = 1.0f;
                o[2] = i % 3 ? first[2] : 0.9f - 1.6f * static_cast<float>(rnd(kTris * 4)) / static_cast<float>(kTris * 4);
                for (int k = 4; k < 8; ++k) o[k] = i % 3 ? first[k] : static_cast<float>(rnd(256)) / 255.0f;
                if (!st->ms.alpha_to_coverage && i % 3 == 0) o[7] = 1.0f;
                for (int k = 8; k < 16; ++k) o[k] = 0.0f;
            }
            memcpy(g_emu.vram.data() + kVbAt, data.data(), data.size() * 4);
            st->nattrib = rs->nattrib = 4;
            for (uint32_t a = 0; a < 4; ++a) st->attrib[a] = {static_cast<uint8_t>(a == 0 ? 0 : a == 1 ? 3 : 6 + a), 0, PipeFmt::kR32G32B32A32Float, 16u * a};
            for (uint32_t a = 0; a < 4; ++a) rs->attrib[a] = st->attrib[a];
            st->vs = hw[0], st->fs = hw[1], st->vs_ir = rs->vs_ir = &pr->p.vs, st->fs_ir = rs->fs_ir = &pr->p.fs;
            st->vb[0] = {{kVbAt, data.size() * 4}, kF * 4, 0};
            rs->vb[0] = {{reinterpret_cast<uintptr_t>(data.data()), data.size() * 4}, kF * 4, 0};
            P::Draw d;
            d.prim = PipePrim::kTriangles, d.count = kTris * 3;
            check(dev()->pipe_draw(dev(), *st, d), "%s: draw", g_where.c_str());
            check(gpusrv::g_sw_backend.draw(nullptr, ~uint64_t{0}, *rs, d, nullptr, nullptr), "%s: reference", g_where.c_str());
            g_rig.finish();
            // each sample in the model's layout of the buffers (emu.h sample_at), the pitch as the card took it
            const uint32_t cpitch = (g_emu.R(0x4e38) & 0x3ffe) * 4, zpitch = (g_emu.R(0x4f24) & 0x3ffc) * 4;
            uint32_t differ[2] = {}, covered = 0;
            for (uint32_t s = 0; s < n; ++s)
                for (uint32_t y = 0; y < kH; ++y)
                    for (uint32_t x = 0; x < kW; ++x) {
                        uint32_t got[2], want[2];
                        for (uint32_t i = 0; i < 2; ++i) {
                            memcpy(&got[i], &g_emu.vram[ms[i].mem.vram + emu::Card::sample_at(x, y, s, n, i ? zpitch : cpitch, 4)], 4);
                            memcpy(&want[i], &planes[i][s * ref[i].sample_stride + (size_t{y} * kW + x) * 4], 4);
                        }
                        // depth within a step of 24 bits: the card's interpolation against the reference's
                        const int64_t dz = int64_t{got[1] >> 8} - int64_t{want[1] & 0xffffff};
                        differ[0] += got[0] != want[0], differ[1] += dz < -1 || dz > 1;
                        covered += (want[1] & 0xffffff) != 0xffffff;
                    }
            check(!differ[0] && !differ[1] && covered > kW * kH * n / 8, "%s: %u colour and %u depth samples of %u differ, %u drawn", g_where.c_str(),
                  differ[0], differ[1], kW * kH * n, covered);
            // a resolve of a part: red, green and blue the mean of the samples (rounding UNVERIFIED), alpha of sample 0
            // into tiled or linear rows, whose pitch RB3D_AARESOLVE_PITCH gives
            P::Surface dst = window(PipeFmt::kB8G8R8A8Unorm, kColorAt);
            if (round & 1) dst.tiling = 0, dst.pitch = kW * 4 + 32 * static_cast<uint32_t>(rnd(4)), dst.mem.size = uint64_t{dst.pitch} * kH;
            std::unique_ptr<P::State> ds(new_state(*f));
            ds->ncolor = 1, ds->color[0] = dst;
            P::Clear dc;
            dc.mask = abi::kPipeClearColor | abi::kPipeClearNoMasks, dc.color[1] = 1.0f;
            check(clear_both(*ds, dc), "%s: clear of the resolve target", g_where.c_str());
            P::Blit b;
            const int32_t x0 = static_cast<int32_t>(rnd(kW / 2)), y0 = static_cast<int32_t>(rnd(kH / 2));
            b.dst[0] = b.src[0] = x0, b.dst[1] = b.src[1] = y0, b.dst[2] = b.src[2] = x0 + 1 + static_cast<int32_t>(rnd(kW - x0)), b.dst[3] = b.src[3] = kH;
            b.clip = {0, 0, kW, static_cast<uint32_t>(y0 + 1 + rnd(kH - y0))};
            check(dev()->pipe_blit_region(dev(), dst, ms[0], b), "%s: resolve", g_where.c_str());
            g_rig.finish();
            const std::vector<uint32_t> got = pixels(dst, true), before = pixels(dst, false);
            uint32_t wrong = 0;
            for (uint32_t y = 0; y < kH; ++y)
                for (uint32_t x = 0; x < kW; ++x) {
                    const bool in = int32_t(x) >= x0 && int32_t(x) < b.dst[2] && int32_t(y) >= y0 && y < b.clip.h;
                    uint32_t want = before[size_t{y} * kW + x];
                    if (in) {
                        uint32_t sum[3] = {}, a = 0;
                        for (uint32_t s = 0; s < n; ++s) {
                            uint32_t v;
                            memcpy(&v, &planes[0][s * ref[0].sample_stride + (size_t{y} * kW + x) * 4], 4);
                            for (int k = 0; k < 3; ++k) sum[k] += v >> (8 * k) & 255;
                            if (!s) a = v >> 24;
                        }
                        want = a << 24;
                        for (int k = 0; k < 3; ++k) want |= (sum[k] + n / 2) / n << (8 * k);
                    }
                    wrong += got[size_t{y} * kW + x] != want;
                }
            check(!wrong, "%s: %u pixels of the resolve differ", g_where.c_str(), wrong);
            // back into the subsample buffer: each sample the pixel's colour (GL 4.6 18.3.2)
            const P::Rect all{0, 0, kW, kH};
            check(dev()->pipe_blit(dev(), ms[0], all, dst, all, abi::PipeFilter::kNearest, false, false), "%s: blit into the samples", g_where.c_str());
            g_rig.finish();
            wrong = 0;
            for (uint32_t s = 0; s < n; ++s)
                for (uint32_t y = 0; y < kH; ++y)
                    for (uint32_t x = 0; x < kW; ++x) {
                        uint32_t v;
                        memcpy(&v, &g_emu.vram[ms[0].mem.vram + emu::Card::sample_at(x, y, s, n, cpitch, 4)], 4);
                        wrong += v != got[size_t{y} * kW + x];
                    }
            check(!wrong, "%s: %u samples of the blit differ", g_where.c_str(), wrong);
            // no path: depth and stencil of a subsample buffer, moved or scaled resolves
            b.mask = abi::kPipeBlitDepth;
            check(!dev()->pipe_blit_region(dev(), window(PipeFmt::kZ24UnormS8Uint, kDepthAt), ms[1], b), "%s: depth resolve declined", g_where.c_str());
            b.mask = abi::kPipeBlitColor, b.dst[2] += b.dst[2] > b.dst[0] + 1 ? -1 : 1;
            check(!dev()->pipe_blit_region(dev(), dst, ms[0], b), "%s: scaled resolve declined", g_where.c_str());
            // alpha to one: the FG has no path after alpha to mask
            st->ms.alpha_to_one = true;
            check(!dev()->pipe_draw(dev(), *st, d), "%s: alpha to one declined", g_where.c_str());
            (void)stream;
        }
    for (P::Shader* s : hw) dev()->pipe_shader_destroy(dev(), s);
    for (void* s : sw) gpusrv::g_sw_backend.shader_destroy(s);
}

// RGTC as ATI1N and ATI2N of the R5xx (r5xx TX_FORMAT1), unsigned and signed: textures of random blocks with levels,
// each wrap mode and border colours the card's border words hold, against the software pipe; none on the R3xx/R4xx
void test_rgtc(CardKind kind) {
    open_card(kind);
    fb::r300::r300_init_programmable(&g_r300);
    const bool r5xx = kind == kRv515 || kind == kR520;
    constexpr PipeFmt kFmts[4] = {PipeFmt::kBc4Unorm, PipeFmt::kBc4Snorm, PipeFmt::kBc5Unorm, PipeFmt::kBc5Snorm};
    abi::PipeCaps caps{};
    dev()->pipe_caps(dev(), caps);
    check(!(caps.features & abi::kPipeFeatTexRgtc) == !r5xx, "%s: RGTC in the caps", kCard[kind].name);
    for (const PipeFmt f : kFmts) check(supported(PipeTexTarget::k2D, 32, 16, f, 6) == r5xx, "%s: RGTC format %u", kCard[kind].name, static_cast<uint32_t>(f));
    if (!r5xx) return;
    constexpr uint32_t kVbAt = 10u << 20, kF = 16;
    const std::unique_ptr<soft::Prog> pr = soft::build(kProgVs, "uniform sampler2D t0; void main() { gl_FragColor = texture2D(t0, gl_TexCoord[0].xy) * 0.5 + 0.5; }");
    P::Shader* hw[2] = {dev()->pipe_shader_create(dev(), pr->p.vs), dev()->pipe_shader_create(dev(), pr->p.fs)};
    void* sw[2] = {gpusrv::g_sw_backend.shader_create(pr->p.vs), gpusrv::g_sw_backend.shader_create(pr->p.fs)};
    if (!check(hw[0] && hw[1] && sw[0] && sw[1] && pr->unit[0] >= 0, "%s: RGTC shaders", kCard[kind].name)) return;
    auto f = std::make_unique<P::Fixed>();
    for (uint32_t round = 0; round < 16; ++round) {
        const PipeFmt tf = kFmts[round % 4];
        g_where = std::string(kCard[kind].name) + ", RGTC format " + std::to_string(static_cast<uint32_t>(tf)) + ", round " + std::to_string(round);
        const CaseStream stream(g_where);
        std::unique_ptr<P::State> st(new_state(*f));
        st->ff = nullptr, st->ncolor = 1, st->color[0] = window(PipeFmt::kB8G8R8A8Unorm, kColorAt), st->vp = {0, 0, kW, kH, 0, 1};
        P::Clear c;
        c.mask = abi::kPipeClearColor | abi::kPipeClearNoMasks;
        clear_both(*st, c);
        P::TexBinding& b = st->tex[1][pr->unit[0]];
        const uint32_t levels = round & 4 ? 6 : 1;
        b.tex = make_texture(PipeTexTarget::k2D, 32, 16, tf, levels, kTexAt);
        b.samp.min = b.samp.mag = abi::PipeFilter::kLinear, b.samp.mip = levels > 1 ? abi::PipeMipFilter::kLinear : abi::PipeMipFilter::kNone;
        constexpr abi::PipeWrap kWraps[4] = {abi::PipeWrap::kRepeat, abi::PipeWrap::kMirroredRepeat, abi::PipeWrap::kClampToEdge, abi::PipeWrap::kClampToBorder};
        for (abi::PipeWrap& w : b.samp.wrap) w = kWraps[rnd(4)];
        // ATI1N: 4 bits, signed in steps of 2/15; ATI2N: 8 bits
        const bool sign = tf == PipeFmt::kBc4Snorm || tf == PipeFmt::kBc5Snorm, one = tf == PipeFmt::kBc4Unorm || tf == PipeFmt::kBc4Snorm;
        for (float& v : b.samp.border)
            v = one ? (sign ? 2.0f * static_cast<float>(static_cast<int>(rnd(15)) - 7) / 15.0f : static_cast<float>(rnd(16)) / 15.0f)
                    : (sign ? static_cast<float>(static_cast<int>(rnd(255)) - 127) / 127.0f : static_cast<float>(rnd(256)) / 255.0f);
        // two triangles over the target: magnified, or minified over the levels
        const float span = round & 8 ? 24.0f : 3.0f, s0 = frnd(-1.5f, 0.5f), t0 = frnd(-1.5f, 0.5f);
        std::vector<float> data(6 * kF, 0.0f);
        constexpr float kCorner[6][2] = {{0, 0}, {1, 0}, {0, 1}, {1, 0}, {1, 1}, {0, 1}};
        for (int i = 0; i < 6; ++i) {
            float* o = &data[size_t(i) * kF];
            o[0] = kCorner[i][0] * 2 - 1, o[1] = kCorner[i][1] * 2 - 1, o[3] = 1;
            for (int k = 4; k < 8; ++k) o[k] = 1;
            o[8] = s0 + kCorner[i][0] * span, o[9] = t0 + kCorner[i][1] * span * 0.6f, o[11] = 1;
        }
        memcpy(g_emu.vram.data() + kVbAt, data.data(), data.size() * 4);
        st->nattrib = 4;
        for (uint32_t a = 0; a < 4; ++a) st->attrib[a] = {static_cast<uint8_t>(a == 0 ? 0 : a == 1 ? 3 : 6 + a), 0, PipeFmt::kR32G32B32A32Float, 16u * a};
        st->vs = hw[0], st->fs = hw[1], st->vs_ir = &pr->p.vs, st->fs_ir = &pr->p.fs;
        st->vb[0] = {{kVbAt, data.size() * 4}, kF * 4, 0};
        P::Draw d;
        d.prim = PipePrim::kTriangles, d.count = 6;
        check(dev()->pipe_draw(dev(), *st, d), "%s: draw", g_where.c_str());
        auto rs = std::make_unique<P::State>(*st);
        const auto base = reinterpret_cast<uintptr_t>(g_mem);
        rs->color[0] = soft::tight(st->color[0]), rs->color[0].mem.vram += base;
        rs->vs = static_cast<P::Shader*>(sw[0]), rs->fs = static_cast<P::Shader*>(sw[1]);
        rs->vb[0] = {{reinterpret_cast<uintptr_t>(data.data()), data.size() * 4}, kF * 4, 0};
        P::TexBinding& rb = rs->tex[1][pr->unit[0]];
        rb.tex.driver_layout = false, rb.tex.mem.vram = soft::texels_at(rb.tex.mem.vram) + base;
        check(gpusrv::g_sw_backend.draw(nullptr, ~uint64_t{0}, *rs, d, nullptr, nullptr), "%s: reference", g_where.c_str());
        g_rig.finish();
        const std::vector<uint32_t> got = pixels(st->color[0], true), want = pixels(st->color[0], false);
        // the US's filter of the R5xx within a step, half a step of the decoded values after the scale
        uint32_t bad = 0, worst = 0;
        for (size_t i = 0; i < got.size(); ++i) {
            uint32_t e = 0;
            for (int k = 0; k < 32; k += 8) e = std::max(e, static_cast<uint32_t>(std::abs(int(got[i] >> k & 255) - int(want[i] >> k & 255))));
            worst = std::max(worst, e), bad += e > 2;
            if (e > 2 && bad <= 4 && getenv("R300_DIFF")) printf("  %zu,%zu: %08x want %08x\n", i % kW, i / kW, got[i], want[i]);
        }
        check(!bad, "%s: %u pixels differ, by up to %u", g_where.c_str(), bad, worst);
        (void)stream;
    }
    for (P::Shader* h : hw) dev()->pipe_shader_destroy(dev(), h);
    for (void* p : sw) gpusrv::g_sw_backend.shader_destroy(p);
}

// A float texture of random values in [-1.9, 1.9]: halves in steps of 1/64, singles any
P::Texture float_texture(PipeTexTarget target, uint32_t w, uint32_t h, uint32_t depth, PipeFmt fmt, uint32_t levels, uint32_t at) {
    P::Texture t;
    t.fmt = fmt, t.target = target, t.width = w, t.height = h, t.depth = depth, t.levels = levels, t.driver_layout = true;
    const P::FmtInfo& fi = P::fmt_info(fmt);
    const uint64_t size = dev()->pipe_tex_size(dev(), t);
    check(size && size <= kTexRoom, "float texture %ux%ux%u format %u: %lu bytes", w, h, depth, static_cast<uint32_t>(fmt), static_cast<unsigned long>(size));
    place_texture(t, at, std::max(size, P::linear_size(fmt, target, w, h, depth, levels, 1)));
    const bool half = fi.bytes / fi.comps == 2;
    for (uint32_t l = 0; l < levels; ++l)
        for (uint32_t z = 0; z < (target == PipeTexTarget::kCube ? depth : std::max(depth >> l, 1u)); ++z) {
            const uint32_t lw = std::max(w >> l, 1u), lh = std::max(h >> l, 1u);
            std::vector<uint8_t> px(size_t{lw} * lh * fi.bytes);
            for (size_t i = 0; i < px.size(); i += half ? 2 : 4) {
                if (half) {
                    const _Float16 v = static_cast<_Float16>((static_cast<int>(rnd(243)) - 121) / 64.0f);
                    memcpy(&px[i], &v, 2);
                } else {
                    const float v = frnd(-1.9f, 1.9f);
                    memcpy(&px[i], &v, 4);
                }
            }
            bool ok = dev()->pipe_tex_write(dev(), t, l, z, 0, 0, lw, lh, px.data());
            std::vector<uint8_t> back(px.size());
            ok &= dev()->pipe_tex_read(dev(), t, l, z, 0, 0, lw, lh, back.data());
            memcpy(g_mem + soft::texels_at(t.mem.vram) + P::linear_offset(t, l, z), px.data(), px.size());
            check(ok && back == px, "float texture format %u level %u slice %u read back", static_cast<uint32_t>(fmt), l, z);
        }
    return t;
}

uint32_t g_float_steps; // pixels of test_float_tex only a reference at another LOD takes

// Float textures, which the TX only point samples (r5xx 1.2): the R5xx program filters them (fs::Key::femu) for
// every filter, mipmap filter and wrap mode against the software pipe; the R300 and R420 offer none
void test_float_tex(CardKind kind) {
    open_card(kind);
    fb::r300::r300_init_programmable(&g_r300);
    const bool r5xx = kind == kRv515 || kind == kR520;
    constexpr PipeFmt kFmts[6] = {PipeFmt::kR16Float, PipeFmt::kR16G16Float, PipeFmt::kR16G16B16A16Float,
                                  PipeFmt::kR32Float, PipeFmt::kR32G32Float, PipeFmt::kR32G32B32A32Float};
    for (const PipeFmt f : kFmts) check(supported(PipeTexTarget::k2D, 32, 16, f, 6) == r5xx, "%s: float format %u", kCard[kind].name, static_cast<uint32_t>(f));
    if (!r5xx) return;
    constexpr uint32_t kVbAt = 10u << 20, kF = 16;
    // 2D: plain, projected, bias, LOD; 1D, 3D, rectangle; cube map plain and LOD
    constexpr uint32_t kProgs = 9;
    const char* const kFs[kProgs] = {
        "uniform sampler2D t0; void main() { gl_FragColor = texture2D(t0, gl_TexCoord[0].xy) * 0.25 + 0.5; }",
        "uniform sampler2D t0; void main() { gl_FragColor = texture2DProj(t0, vec3(gl_TexCoord[0].xy * 1.5, 1.5)) * 0.25 + 0.5; }",
        "uniform sampler2D t0; void main() { gl_FragColor = texture2D(t0, gl_TexCoord[0].xy, gl_TexCoord[0].z) * 0.25 + 0.5; }",
        "#version 130\nuniform sampler2D t0; void main() { gl_FragColor = textureLod(t0, gl_TexCoord[0].xy, gl_TexCoord[0].z * 3.0 + 1.0) * 0.25 + 0.5; }",
        "uniform sampler1D t0; void main() { gl_FragColor = texture1D(t0, gl_TexCoord[0].x) * 0.25 + 0.5; }",
        "uniform sampler3D t0; void main() { gl_FragColor = texture3D(t0, gl_TexCoord[0].xyw) * 0.25 + 0.5; }",
        "#extension GL_ARB_texture_rectangle : enable\nuniform sampler2DRect t0; void main() { gl_FragColor = texture2DRect(t0, gl_TexCoord[0].xy * vec2(32.0, 16.0)) * 0.25 + 0.5; }",
        "uniform samplerCube t0; void main() { gl_FragColor = textureCube(t0, gl_TexCoord[0].xyz) * 0.25 + 0.5; }",
        "#version 130\nuniform samplerCube t0; void main() { gl_FragColor = textureLod(t0, gl_TexCoord[0].xyz, gl_TexCoord[0].w * 3.0 + 1.0) * 0.25 + 0.5; }",
    };
    const uint32_t rounds = getenv("R300_FLOAT_ROUNDS") ? static_cast<uint32_t>(atoi(getenv("R300_FLOAT_ROUNDS"))) : 10u;
    auto f = std::make_unique<P::Fixed>();
    for (uint32_t prog = 0; prog < kProgs; ++prog) {
        const std::unique_ptr<soft::Prog> pr = soft::build(kProgVs, kFs[prog]);
        P::Shader* hw[2] = {dev()->pipe_shader_create(dev(), pr->p.vs), dev()->pipe_shader_create(dev(), pr->p.fs)};
        void* sw[2] = {gpusrv::g_sw_backend.shader_create(pr->p.vs), gpusrv::g_sw_backend.shader_create(pr->p.fs)};
        if (!check(hw[0] && hw[1] && sw[0] && sw[1] && pr->unit[0] >= 0, "%s: float texture shaders %u", kCard[kind].name, prog)) return;
        const PipeTexTarget target = prog == 4 ? PipeTexTarget::k1D : prog == 5 ? PipeTexTarget::k3D : prog == 6 ? PipeTexTarget::kRect
                                     : prog >= 7 ? PipeTexTarget::kCube : PipeTexTarget::k2D;
        const bool cube = target == PipeTexTarget::kCube;
        for (uint32_t round = 0; round < (prog < 4 || cube ? rounds : (rounds + 1u) / 2u); ++round) {
            const PipeFmt tf = kFmts[rnd(6)];
            g_where = std::string(kCard[kind].name) + ", float texture program " + std::to_string(prog) + ", format " + std::to_string(static_cast<uint32_t>(tf)) +
                      ", round " + std::to_string(round);
            const CaseStream stream(g_where);
            std::unique_ptr<P::State> st(new_state(*f));
            st->ff = nullptr, st->ncolor = 1, st->color[0] = window(PipeFmt::kB8G8R8A8Unorm, kColorAt), st->vp = {0, 0, kW, kH, 0, 1};
            P::Clear c;
            c.mask = abi::kPipeClearColor | abi::kPipeClearNoMasks;
            clear_both(*st, c);
            P::TexBinding& b = st->tex[1][pr->unit[0]];
            const uint32_t w = cube ? 16 : 32, h = target == PipeTexTarget::k1D ? 1 : 16, dep = target == PipeTexTarget::k3D ? 8 : cube ? 6 : 1;
            const uint32_t levels = target == PipeTexTarget::kRect || rnd(4) == 0 ? 1 : target == PipeTexTarget::k3D ? 4 : cube ? 5 : 6;
            b.tex = float_texture(target, w, h, dep, tf, levels, kTexAt);
            P::Sampler& sm = b.samp;
            sm.cube_faces = cube; // GL 2.1: faces filter by themselves
            sm.min = rnd(2) ? abi::PipeFilter::kLinear : abi::PipeFilter::kNearest, sm.mag = rnd(2) ? abi::PipeFilter::kLinear : abi::PipeFilter::kNearest;
            sm.mip = static_cast<abi::PipeMipFilter>(levels > 1 ? rnd(3) : 0);
            constexpr abi::PipeWrap kWraps[6] = {abi::PipeWrap::kRepeat, abi::PipeWrap::kMirroredRepeat, abi::PipeWrap::kClampToEdge,
                                                 abi::PipeWrap::kClampToBorder, abi::PipeWrap::kMirrorClampToEdge, abi::PipeWrap::kClamp};
            for (abi::PipeWrap& wr : sm.wrap) wr = kWraps[target == PipeTexTarget::kRect ? 2 + rnd(2) * (1 + 2 * rnd(2)) : rnd(6)];
            if (rnd(2)) sm.lod_bias = frnd(-1.5f, 1.5f);
            if (rnd(3) == 0) sm.min_lod = frnd(-1, 2), sm.max_lod = sm.min_lod + frnd(0, 3);
            if (levels > 1 && rnd(4) == 0) b.tex.base_level = 1, b.tex.max_level = levels - 2;
            // the border in the format: the software pipe takes it as given (fixed_driver border_in_format)
            const uint32_t comps = P::fmt_info(tf).comps;
            for (uint32_t k = 0; k < 4; ++k) sm.border[k] = k < comps ? frnd(-1.9f, 1.9f) : k == 3 ? 1.0f : 0.0f;
            if (rnd(4) == 0) for (uint8_t& z : b.tex.swizzle) z = static_cast<uint8_t>(rnd(6));
            // two triangles over the target: magnified, or minified over the levels; z the bias or LOD
            const float span = rnd(2) ? 24.0f : 1.5f, s0 = frnd(-1.5f, 0.5f), t0 = frnd(-1.5f, 0.5f);
            std::vector<float> data(6 * kF, 0.0f);
            constexpr float kCorner[6][2] = {{0, 0}, {1, 0}, {0, 1}, {1, 0}, {1, 1}, {0, 1}};
            const float z0 = frnd(-1, 1), z1 = frnd(-1, 1), r0 = frnd(-0.5f, 0.5f);
            for (int i = 0; i < 6; ++i) {
                float* o = &data[size_t(i) * kF];
                o[0] = kCorner[i][0] * 2 - 1, o[1] = kCorner[i][1] * 2 - 1, o[3] = 1;
                for (int k = 4; k < 8; ++k) o[k] = 1;
                o[8] = s0 + kCorner[i][0] * span, o[9] = t0 + kCorner[i][1] * span * 0.6f;
                o[10] = kCorner[i][0] ? z1 : z0, o[11] = r0 + (kCorner[i][0] + kCorner[i][1]) * span * 0.3f;
            }
            // cube maps: directions over the faces, in tie rounds |x| = |y|, |x| = |z|, |y| = |z| or all three on face
            // edges and corners, the same in both interpolators; w the LOD
            const uint32_t tie = rnd(5);
            float cd[3][3];
            for (auto& v : cd)
                for (float& e : v) e = frnd(-1, 1) * (span > 2 ? 4.0f : 1.0f);
            for (int i = 0; cube && i < 6; ++i) {
                float* o = &data[size_t(i) * kF];
                for (int k = 0; k < 3; ++k) o[8 + k] = cd[0][k] + kCorner[i][0] * cd[1][k] + kCorner[i][1] * cd[2][k];
                const float sg[2] = {round & 1 ? -1.0f : 1.0f, round & 2 ? -1.0f : 1.0f};
                if (tie == 1 || tie == 4) o[9] = o[8] * sg[0];
                if (tie == 2 || tie == 4) o[10] = o[8] * sg[1];
                if (tie == 3) o[10] = o[9] * sg[1];
                o[11] = kCorner[i][0] ? z1 : z0;
            }
            memcpy(g_emu.vram.data() + kVbAt, data.data(), data.size() * 4);
            st->nattrib = 4;
            for (uint32_t a = 0; a < 4; ++a) st->attrib[a] = {static_cast<uint8_t>(a == 0 ? 0 : a == 1 ? 3 : 6 + a), 0, PipeFmt::kR32G32B32A32Float, 16u * a};
            st->vs = hw[0], st->fs = hw[1], st->vs_ir = &pr->p.vs, st->fs_ir = &pr->p.fs;
            st->vb[0] = {{kVbAt, data.size() * 4}, kF * 4, 0};
            P::Draw d;
            d.prim = PipePrim::kTriangles, d.count = 6;
            if (!check(dev()->pipe_draw(dev(), *st, d), "%s: draw", g_where.c_str())) continue;
            auto rs = std::make_unique<P::State>(*st);
            const auto base = reinterpret_cast<uintptr_t>(g_mem);
            rs->color[0] = soft::tight(st->color[0]), rs->color[0].mem.vram += base;
            rs->vs = static_cast<P::Shader*>(sw[0]), rs->fs = static_cast<P::Shader*>(sw[1]);
            rs->vb[0] = {{reinterpret_cast<uintptr_t>(data.data()), data.size() * 4}, kF * 4, 0};
            P::TexBinding& rb = rs->tex[1][pr->unit[0]];
            rb.tex.driver_layout = false, rb.tex.mem.vram = soft::texels_at(rb.tex.mem.vram) + base;
            // nearest levels and the switch to magnification are steps in the LOD: references at +-1/64 of it as well
            // take the interpolators' differences to the software pipe
            std::vector<uint32_t> want[3];
            for (int r = 0; r < 3; ++r) {
                rb.samp.lod_bias = sm.lod_bias + (r == 0 ? 0.0f : r == 1 ? -1.0f / 64 : 1.0f / 64);
                check(gpusrv::g_sw_backend.draw(nullptr, ~uint64_t{0}, *rs, d, nullptr, nullptr), "%s: reference", g_where.c_str());
                want[r] = pixels(st->color[0], false);
            }
            g_rig.finish();
            const std::vector<uint32_t> got = pixels(st->color[0], true);
            uint32_t bad = 0, worst = 0, steps = 0;
            for (size_t i = 0; i < got.size(); ++i) {
                uint32_t e = ~0u;
                for (int r = 0; r < 3; ++r) {
                    uint32_t er = 0;
                    for (int k = 0; k < 32; k += 8) er = std::max(er, static_cast<uint32_t>(std::abs(int(got[i] >> k & 255) - int(want[r][i] >> k & 255))));
                    if (r && er <= 1 && e > 1) ++steps;
                    e = std::min(e, er);
                }
                worst = std::max(worst, e), bad += e > 1;
                if (e > 1 && bad <= 4 && getenv("R300_DIFF")) printf("  %zu,%zu: %08x want %08x\n", i % kW, i / kW, got[i], want[0][i]);
            }
            g_float_steps += steps;
            if (bad && getenv("R300_DIFF"))
                printf("  min %u mag %u mip %u wrap %u %u %u levels %u base %u max %u bias %g lod %g..%g swz %u%u%u%u span %g tie %u\n", static_cast<uint32_t>(sm.min), static_cast<uint32_t>(sm.mag),
                       static_cast<uint32_t>(sm.mip), static_cast<uint32_t>(sm.wrap[0]), static_cast<uint32_t>(sm.wrap[1]), static_cast<uint32_t>(sm.wrap[2]), levels,
                       b.tex.base_level, b.tex.max_level, sm.lod_bias, sm.min_lod, sm.max_lod, b.tex.swizzle[0], b.tex.swizzle[1], b.tex.swizzle[2], b.tex.swizzle[3], span, tie);
            check(!bad, "%s: %u pixels differ, by up to %u", g_where.c_str(), bad, worst);
            (void)stream;
        }
        for (P::Shader* hp : hw) dev()->pipe_shader_destroy(dev(), hp);
        for (void* p : sw) gpusrv::g_sw_backend.shader_destroy(p);
    }
    printf("%-18s float textures: %u pixels only a reference at +-1/64 LOD takes\n", kCard[kind].name, g_float_steps), g_float_steps = 0;
    // declined: depth compare of a filtered float, which has no float depth formats here
    {
        const std::unique_ptr<soft::Prog> pr = soft::build(kProgVs, "uniform sampler2DShadow t0; void main() { gl_FragColor = shadow2D(t0, gl_TexCoord[0].xyz); }");
        P::Shader* hw[2] = {dev()->pipe_shader_create(dev(), pr->p.vs), dev()->pipe_shader_create(dev(), pr->p.fs)};
        std::unique_ptr<P::State> st(new_state(*f));
        st->ff = nullptr, st->ncolor = 1, st->color[0] = window(PipeFmt::kB8G8R8A8Unorm, kColorAt), st->vp = {0, 0, kW, kH, 0, 1};
        P::TexBinding& b = st->tex[1][pr->unit[0]];
        b.tex = float_texture(PipeTexTarget::k2D, 16, 16, 1, PipeFmt::kR16G16B16A16Float, 1, kTexAt);
        b.samp.min = b.samp.mag = abi::PipeFilter::kLinear, b.samp.mip = abi::PipeMipFilter::kNone;
        b.samp.compare = static_cast<uint32_t>(abi::PipeCompare::kLess);
        st->nattrib = 1, st->attrib[0] = {0, 0, PipeFmt::kR32G32B32A32Float, 0};
        st->vs = hw[0], st->fs = hw[1], st->vs_ir = &pr->p.vs, st->fs_ir = &pr->p.fs;
        st->vb[0] = {{kVbAt, 6 * 16}, 16, 0};
        P::Draw d;
        d.prim = PipePrim::kTriangles, d.count = 3;
        check(!dev()->pipe_draw(dev(), *st, d), "%s: depth compare of a float texture declined", kCard[kind].name);
        for (P::Shader* hp : hw) dev()->pipe_shader_destroy(dev(), hp);
    }
}

// The bytes of a colour buffer: the card's through the driver's CPU view of its tiles, the reference's linear
std::vector<uint8_t> raw_pixels(const P::Surface& s, bool card) {
    const uint32_t n = P::fmt_info(s.fmt).bytes;
    std::vector<uint8_t> raw(size_t{s.width} * s.height * n);
    if (card && s.tiling) {
        const fb::ColorSurf c = color_surf(s);
        const P::Rect r{0, 0, s.width, s.height};
        fb::CpuRows v;
        if (!check(dev()->color_cpu_begin(dev(), c, r, true, v), "reading a float target")) return raw;
        for (uint32_t y = 0; y < s.height; ++y) memcpy(&raw[size_t{y} * s.width * n], v.at + size_t{y} * v.pitch, s.width * n);
        dev()->color_cpu_end(dev(), c, r, false);
        return raw;
    }
    const P::Surface l = card ? s : soft::tight(s);
    for (uint32_t y = 0; y < s.height; ++y) memcpy(&raw[size_t{y} * s.width * n], (card ? vram().data() : ref_bytes()) + l.mem.vram + y * l.pitch, s.width * n);
    return raw;
}

// Float targets of the R5xx: RGBA16F with blending without clamps, RGBA32F without blending (r5xx 10.1.17), in macro
// tiles; clears and draws of values beyond [0, 1] against the software pipe; the R300 and R420 offer none
void test_float_rt(CardKind kind) {
    open_card(kind);
    fb::r300::r300_init_programmable(&g_r300);
    const bool r5xx = kind == kRv515 || kind == kR520;
    const uint32_t c16 = dev()->pipe_fmt_caps(dev(), PipeFmt::kR16G16B16A16Float), c32 = dev()->pipe_fmt_caps(dev(), PipeFmt::kR32G32B32A32Float);
    check(!(c16 & abi::kFmtCapRender) == !r5xx && !(c16 & abi::kFmtCapBlend) == !r5xx && !(c32 & abi::kFmtCapRender) == !r5xx && !(c32 & abi::kFmtCapBlend) &&
              !(c16 & abi::kFmtCapMultisample) && !(c32 & abi::kFmtCapMultisample),
          "%s: float target caps %x %x", kCard[kind].name, c16, c32);
    if (!r5xx) return;
    constexpr uint32_t kVbAt = 10u << 20, kF = 16;
    const std::unique_ptr<soft::Prog> pr = soft::build(kProgVs, "void main() { gl_FragColor = gl_TexCoord[0] * 2.0 - 1.0; }");
    P::Shader* hw[2] = {dev()->pipe_shader_create(dev(), pr->p.vs), dev()->pipe_shader_create(dev(), pr->p.fs)};
    void* sw[2] = {gpusrv::g_sw_backend.shader_create(pr->p.vs), gpusrv::g_sw_backend.shader_create(pr->p.fs)};
    if (!check(hw[0] && hw[1] && sw[0] && sw[1], "%s: float target shaders", kCard[kind].name)) return;
    auto f = std::make_unique<P::Fixed>();
    using BF = abi::PipeBlendFactor;
    constexpr BF kFactors[15] = {BF::kZero, BF::kOne, BF::kSrcColor, BF::kOneMinusSrcColor, BF::kDstColor, BF::kOneMinusDstColor, BF::kSrcAlpha,
                                 BF::kOneMinusSrcAlpha, BF::kDstAlpha, BF::kOneMinusDstAlpha, BF::kConstColor, BF::kOneMinusConstColor,
                                 BF::kConstAlpha, BF::kOneMinusConstAlpha, BF::kSrcAlphaSaturate};
    for (uint32_t round = 0; round < 24; ++round) {
        const PipeFmt tf = round % 3 == 2 ? PipeFmt::kR32G32B32A32Float : PipeFmt::kR16G16B16A16Float;
        const bool h = tf == PipeFmt::kR16G16B16A16Float;
        g_where = std::string(kCard[kind].name) + ", float target " + std::to_string(static_cast<uint32_t>(tf)) + ", round " + std::to_string(round);
        const CaseStream stream(g_where);
        std::unique_ptr<P::State> st(new_state(*f));
        st->ff = nullptr, st->ncolor = 1, st->color[0] = window(tf, kColorAt), st->vp = {0, 0, kW, kH, 0, 1};
        check(st->color[0].tiling != 0, "%s: float target in tiles", g_where.c_str());
        P::Clear c;
        c.mask = abi::kPipeClearColor | abi::kPipeClearNoMasks;
        for (float& v : c.color) v = frnd(-3, 3);
        check(clear_both(*st, c), "%s: clear", g_where.c_str());
        P::Blend& b = st->blend[0];
        b.enable = h && rnd(4) != 0;
        if (b.enable) {
            b.src_rgb = kFactors[rnd(15)], b.dst_rgb = kFactors[rnd(14)], b.src_a = kFactors[rnd(15)], b.dst_a = kFactors[rnd(14)];
            b.eq_rgb = static_cast<abi::PipeBlendEq>(rnd(5)), b.eq_a = static_cast<abi::PipeBlendEq>(rnd(5));
            // RB3D_CONSTANT_COLOR_AR, _GB hold FP16 for an FP16 target
            for (float& v : st->blend_color) v = ::gpu::sw::h2f(::gpu::sw::f2h(frnd(-1, 2)));
        }
        b.color_mask = static_cast<uint8_t>(rnd(3) ? 15 : rnd(16));
        // two triangles over the target, the second blending onto the first, each of one colour in [-2, 4]: the
        // model's interpolators differ from the software pipe's in the last bits
        std::vector<float> data(6 * kF, 0.0f);
        constexpr float kAt[3][2] = {{-1, -1}, {3, -1}, {-1, 3}};
        float col[2][4];
        for (auto& cv : col)
            for (float& v : cv) v = frnd(-0.5f, 2.5f);
        for (int i = 0; i < 6; ++i) {
            float* o = &data[size_t(i) * kF];
            o[0] = kAt[i % 3][0], o[1] = kAt[i % 3][1], o[3] = 1;
            for (int k = 4; k < 8; ++k) o[k] = 1;
            for (int k = 8; k < 12; ++k) o[k] = col[i / 3][k - 8];
        }
        memcpy(g_emu.vram.data() + kVbAt, data.data(), data.size() * 4);
        st->nattrib = 4;
        for (uint32_t a = 0; a < 4; ++a) st->attrib[a] = {static_cast<uint8_t>(a == 0 ? 0 : a == 1 ? 3 : 6 + a), 0, PipeFmt::kR32G32B32A32Float, 16u * a};
        st->vs = hw[0], st->fs = hw[1], st->vs_ir = &pr->p.vs, st->fs_ir = &pr->p.fs;
        st->vb[0] = {{kVbAt, data.size() * 4}, kF * 4, 0};
        P::Draw d;
        d.prim = PipePrim::kTriangles, d.count = 6;
        if (!check(dev()->pipe_draw(dev(), *st, d), "%s: draw", g_where.c_str())) continue;
        auto rs = std::make_unique<P::State>(*st);
        const auto base = reinterpret_cast<uintptr_t>(g_mem);
        rs->color[0] = soft::tight(st->color[0]), rs->color[0].mem.vram += base;
        rs->vs = static_cast<P::Shader*>(sw[0]), rs->fs = static_cast<P::Shader*>(sw[1]);
        rs->vb[0] = {{reinterpret_cast<uintptr_t>(data.data()), data.size() * 4}, kF * 4, 0};
        check(gpusrv::g_sw_backend.draw(nullptr, ~uint64_t{0}, *rs, d, nullptr, nullptr), "%s: reference", g_where.c_str());
        g_rig.finish();
        const std::vector<uint8_t> got = raw_pixels(st->color[0], true), want = raw_pixels(st->color[0], false);
        // FP16: within two steps of the half (the model rounds the exact result, the software pipe a float's); FP32 1e-5
        uint32_t bad = 0;
        double worst = 0;
        for (size_t i = 0; i < got.size() / (h ? 2 : 4); ++i) {
            double g, w, tol;
            if (h) {
                uint16_t a, e;
                memcpy(&a, &got[i * 2], 2), memcpy(&e, &want[i * 2], 2);
                g = ::gpu::sw::h2f(a), w = ::gpu::sw::h2f(e), tol = std::max(std::ldexp(std::fabs(w), -9), std::ldexp(1.0, -20));
            } else {
                float a, e;
                memcpy(&a, &got[i * 4], 4), memcpy(&e, &want[i * 4], 4);
                g = a, w = e, tol = std::max(std::fabs(w) * 1e-5, 1e-6);
            }
            const double err = std::fabs(g - w);
            if (!(err <= tol)) {
                if (++bad <= 4 && getenv("R300_DIFF")) printf("  pixel %zu comp %zu: %g want %g\n", i / 4 % kW, i % 4, g, w);
                worst = std::max(worst, err);
            }
        }
        if (bad && getenv("R300_DIFF"))
            printf("  blend %d %u %u %u / %u %u %u mask %x k %g %g %g %g col %g %g %g %g / %g %g %g %g clear %g %g %g %g\n", b.enable, unsigned(b.src_rgb), unsigned(b.dst_rgb), unsigned(b.eq_rgb), unsigned(b.src_a),
                   unsigned(b.dst_a), unsigned(b.eq_a), b.color_mask, st->blend_color[0], st->blend_color[1], st->blend_color[2], st->blend_color[3], col[0][0], col[0][1], col[0][2], col[0][3], col[1][0], col[1][1], col[1][2], col[1][3], c.color[0], c.color[1], c.color[2], c.color[3]);
        check(!bad, "%s: %u components differ, by up to %g", g_where.c_str(), bad, worst);
        (void)stream;
    }
    // declined: blending of an FP32 target, logic op on a float target
    for (uint32_t i = 0; i < 2; ++i) {
        std::unique_ptr<P::State> st(new_state(*f));
        st->ff = nullptr, st->ncolor = 1, st->color[0] = window(i ? PipeFmt::kR16G16B16A16Float : PipeFmt::kR32G32B32A32Float, kColorAt), st->vp = {0, 0, kW, kH, 0, 1};
        if (i) st->blend[0].logic = true, st->blend[0].logic_op = abi::PipeLogicOp::kXor;
        else st->blend[0].enable = true, st->blend[0].dst_rgb = abi::PipeBlendFactor::kOne;
        st->nattrib = 4;
        for (uint32_t a = 0; a < 4; ++a) st->attrib[a] = {static_cast<uint8_t>(a == 0 ? 0 : a == 1 ? 3 : 6 + a), 0, PipeFmt::kR32G32B32A32Float, 16u * a};
        st->vs = hw[0], st->fs = hw[1], st->vs_ir = &pr->p.vs, st->fs_ir = &pr->p.fs;
        st->vb[0] = {{kVbAt, 6 * kF * 4}, kF * 4, 0};
        P::Draw d;
        d.prim = PipePrim::kTriangles, d.count = 3;
        check(!dev()->pipe_draw(dev(), *st, d), "%s: float target draw %u declined", kCard[kind].name, i);
    }
    for (P::Shader* hp : hw) dev()->pipe_shader_destroy(dev(), hp);
    for (void* p : sw) gpusrv::g_sw_backend.shader_destroy(p);
}

// The copies of driver layouts through pipe_tex_read and pipe_tex_write
uint32_t g_tex_copies;
decltype(fb::FbDev::pipe_tex_read) g_tex_read;
decltype(fb::FbDev::pipe_tex_write) g_tex_write;
bool counted_read(fb::FbDev* self, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h, void* data) {
    return ++g_tex_copies, g_tex_read(self, t, level, layer, x, y, w, h, data);
}
bool counted_write(fb::FbDev* self, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                   const void* data) {
    return ++g_tex_copies, g_tex_write(self, t, level, layer, x, y, w, h, data);
}

// Derivatives, which the R3xx/R4xx US lacks: gpu-srv draws the program in software into the tiled colour buffer and the
// depth layout in place (fast cleared: its zmask resolved first), sampling a texture with macro tiled levels
// (FbDev::sw_layouts); the RV515 has them in hardware
void test_sw_derivatives(CardKind kind, PipeFmt zf) {
    open_card(kind);
    fb::r300::r300_init_programmable(&g_r300);
    const bool z24 = zf == PipeFmt::kZ24UnormS8Uint; // the zmask takes Z24S8 only
    g_where = std::string(kCard[kind].name) + ", derivatives in software" + (z24 ? "" : ", Z16");
    const std::unique_ptr<soft::Prog> pr = soft::build(kProgVs, "uniform sampler2D t0; varying vec4 v0, v1;\n"
        "void main() { vec4 c = texture2D(t0, v0.xy); gl_FragColor = c * 0.5 + vec4(dFdx(v1.x) * 8.0 + 0.25, dFdy(v1.y) * 8.0 + 0.25, fwidth(v1.z) * 4.0, 0.5); }");
    P::Shader* hw = dev()->pipe_shader_create(dev(), pr->p.fs);
    const bool r5xx = kind == kRv515 || kind == kR520;
    check(!hw == !r5xx, "%s: the program %s", g_where.c_str(), r5xx ? "on the card" : "declined by the card");
    if (hw) dev()->pipe_shader_destroy(dev(), hw);
    if (r5xx) return; // gpu-srv draws it with the card (test_programs, "derivatives")
    void* sw[2] = {gpusrv::g_sw_backend.shader_create(pr->p.vs), gpusrv::g_sw_backend.shader_create(pr->p.fs)};
    if (!check(sw[0] && sw[1] && pr->unit[0] >= 0, "%s: shaders", g_where.c_str())) return;
    constexpr uint32_t kVbAt = 10u << 20, kF = 16, kTris = 24;
    auto f = std::make_unique<P::Fixed>();
    std::unique_ptr<P::State> st(new_state(*f));
    st->ff = nullptr;
    st->ncolor = 1, st->color[0] = window(PipeFmt::kB8G8R8A8Unorm, kColorAt), st->zs = window(zf, kDepthAt);
    check(st->color[0].tiling && st->zs.driver_zs, "%s: tiled colour and depth", g_where.c_str());
    st->vp = {0, 0, kW, kH, 0, 1};
    st->ds.depth_test = st->ds.depth_write = true, st->ds.depth_func = abi::PipeCompare::kLess;
    P::Clear c;
    c.mask = abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearStencil | abi::kPipeClearNoMasks, c.depth = 1.0f, c.color[0] = 0.25f;
    c.color[3] = 1.0f;
    clear_both(*st, c);
    // the card draws the clear depth again with compression: tiles in the zmask the software draw must have in memory
    {
        const std::unique_ptr<soft::Prog> plain = soft::build(kProgVs, "void main() { gl_FragColor = gl_Color; }");
        P::Shader* phw[2] = {dev()->pipe_shader_create(dev(), plain->p.vs), dev()->pipe_shader_create(dev(), plain->p.fs)};
        std::unique_ptr<P::State> zs(new_state(*f));
        zs->ff = nullptr, zs->ncolor = 0, zs->zs = st->zs, zs->vp = st->vp;
        zs->ds.depth_test = zs->ds.depth_write = true, zs->ds.depth_func = abi::PipeCompare::kAlways;
        const float q[6][2] = {{-1, -1}, {1, -1}, {-1, 1}, {-1, 1}, {1, -1}, {1, 1}};
        std::vector<float> v(6 * 16, 0.5f);
        for (uint32_t i = 0; i < 6; ++i) v[i * 16] = q[i][0], v[i * 16 + 1] = q[i][1], v[i * 16 + 2] = v[i * 16 + 3] = 1.0f;
        memcpy(g_emu.vram.data() + kVbAt, v.data(), v.size() * 4);
        zs->nattrib = 4;
        for (uint32_t a = 0; a < 4; ++a) zs->attrib[a] = {static_cast<uint8_t>(a == 0 ? 0 : a == 1 ? 3 : 6 + a), 0, PipeFmt::kR32G32B32A32Float, 16u * a};
        zs->vs = phw[0], zs->fs = phw[1], zs->vs_ir = &plain->p.vs, zs->fs_ir = &plain->p.fs;
        zs->vb[0] = {{kVbAt, v.size() * 4}, 64, 0};
        P::Draw d;
        d.prim = PipePrim::kTriangles, d.count = 6;
        check(phw[0] && phw[1] && dev()->pipe_draw(dev(), *zs, d), "%s: depth on the card", g_where.c_str());
        fb::r300_hw_wait_idle(dev());
        check(!g_hyperz || !z24 || g_emu.zmask_tiles(kW, kH), "%s: depth tiles in the zmask", g_where.c_str());
        for (P::Shader* h : phw) dev()->pipe_shader_destroy(dev(), h);
    }
    // 128 x 64: the larger levels in macro tiles, the smaller in rows
    P::TexBinding& b = st->tex[1][pr->unit[0]];
    b.tex = make_texture(PipeTexTarget::k2D, 128, 64, PipeFmt::kB8G8R8A8Unorm, 7, kTexAt);
    b.samp.min = b.samp.mag = abi::PipeFilter::kLinear, b.samp.mip = abi::PipeMipFilter::kLinear;
    // level 0 in place through an HDP surface, as the texels were written
    P::TexelView v;
    const bool view = dev()->cpu_tex_view(dev(), b.tex, 0, v) && v.pitch >= 128 * 4 && g_emu.mapped(v.off, v.off + v.slice);
    bool same = view;
    for (uint32_t y = 0; same && y < 64; ++y)
        same = !memcmp(g_emu.vram.data() + v.off + size_t{y} * v.pitch, g_mem + soft::texels_at(b.tex.mem.vram) + size_t{y} * 128 * 4, 128 * 4);
    dev()->cpu_views_end(dev());
    check(view && same && !g_emu.mapped(0, kVram), "%s: level 0 through a CPU surface%s", g_where.c_str(), view && !same ? ", other texels" : "");
    std::vector<float> vk(8);
    for (float& x : vk) x = frnd(0.5f, 3.0f);
    st->cb[0][pr->p.vs.cbufs.empty() ? 0 : pr->p.vs.cbufs[0].binding] = {reinterpret_cast<const uint8_t*>(vk.data()), {}, 32};
    st->nattrib = 4;
    for (uint32_t a = 0; a < 4; ++a) st->attrib[a] = {static_cast<uint8_t>(a == 0 ? 0 : a == 1 ? 3 : 6 + a), 0, PipeFmt::kR32G32B32A32Float, 16u * a};
    st->vs = static_cast<P::Shader*>(sw[0]), st->fs = static_cast<P::Shader*>(sw[1]), st->vs_ir = &pr->p.vs, st->fs_ir = &pr->p.fs;
    const fb::ColorSurf colors[P::kMaxTargets] = {color_surf(st->color[0])};
    const uint64_t sw_before = gpusrv::g_pipe_sw_draws;
    check(g_r300.pipe->zmask_live || !g_hyperz || !z24, "%s: fast clear of the depth", g_where.c_str());
    g_tex_read = dev()->pipe_tex_read, g_tex_write = dev()->pipe_tex_write, g_tex_copies = 0;
    dev()->pipe_tex_read = counted_read, dev()->pipe_tex_write = counted_write;
    for (uint32_t pass = 0; pass < 2; ++pass) {
        std::vector<float> data(size_t{kTris} * 3 * kF);
        for (uint32_t i = 0; i < kTris * 3; ++i) {
            float* o = &data[size_t{i} * kF];
            const float w = static_cast<float>(1u << rnd(3)) * 0.5f;
            o[0] = (grid(0.0f, kW) / (kW * 0.5f) - 1.0f) * w, o[1] = (grid(0.0f, kH) / (kH * 0.5f) - 1.0f) * w, o[2] = frnd(-0.9f, 0.9f) * w, o[3] = w;
            for (int k = 4; k < 16; ++k) o[k] = frnd(0.0f, 1.0f);
        }
        memcpy(g_emu.vram.data() + kVbAt, data.data(), data.size() * 4);
        st->vb[0] = {{kVbAt, data.size() * 4}, kF * 4, 0};
        // the second pass within a scissor
        st->scissor_en = pass == 1, st->scissor = {37, 21, 151, 97};
        P::Draw d;
        d.prim = PipePrim::kTriangles, d.count = kTris * 3;
        const char* why = nullptr;
        const int32_t r = gpusrv::pipe_sw_layout_draw(dev(), *st, d, colors, why);
        check(r == 0, "%s: software draw: %d %s", g_where.c_str(), r, r ? why : "");
        auto rs = std::make_unique<P::State>(*st);
        const auto base = reinterpret_cast<uintptr_t>(g_mem);
        rs->color[0] = soft::tight(st->color[0]), rs->zs = soft::tight(st->zs);
        rs->color[0].mem.vram += base, rs->zs.mem.vram += base;
        rs->vb[0] = {{reinterpret_cast<uintptr_t>(data.data()), data.size() * 4}, kF * 4, 0};
        P::TexBinding& t = rs->tex[1][pr->unit[0]];
        t.tex.driver_layout = false, t.tex.mem.vram = soft::texels_at(t.tex.mem.vram) + base;
        check(gpusrv::g_sw_backend.draw(nullptr, ~uint64_t{0}, *rs, d, nullptr, nullptr), "%s: reference", g_where.c_str());
    }
    // a scissored clear of depth and colour through the same access
    st->scissor_en = true, st->scissor = {61, 33, 75, 41};
    P::Clear sc;
    sc.mask = abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearNoMasks, sc.depth = 0.375f, sc.color[1] = 0.75f, sc.color[3] = 1.0f;
    const char* why = nullptr;
    const int32_t cr = gpusrv::pipe_sw_layout_clear(dev(), *st, sc, colors, why);
    check(cr == 0, "%s: software clear: %d %s", g_where.c_str(), cr, cr ? why : "");
    on_reference(*st, &sc, nullptr);
    dev()->pipe_tex_read = g_tex_read, dev()->pipe_tex_write = g_tex_write;
    check(g_tex_copies == 0, "%s: %u copies of the depth layout", g_where.c_str(), g_tex_copies);
    g_rig.finish();
    check(gpusrv::g_pipe_sw_draws == sw_before + 2, "%s: software draws", g_where.c_str());
    check(!g_emu.mapped(0, kVram), "%s: CPU surfaces closed", g_where.c_str());
    const std::vector<uint32_t> got = pixels(st->color[0], true), want = pixels(st->color[0], false);
    const std::vector<uint32_t> gz = pixels(st->zs, true), wz = pixels(st->zs, false);
    uint32_t bad = 0, zbad = 0, drawn = 0;
    const uint32_t zmax = z24 ? 0xffffffu : 0xffffu; // the clear depth 1
    for (size_t i = 0; i < got.size(); ++i) {
        drawn += (wz[i] & zmax) != zmax;
        bad += distance(PipeFmt::kB8G8R8A8Unorm, got[i], want[i]) > 1;
        // the card's codec rounds the float product z * (2^24 - 1) (z24_enc), the software pipe the exact one
        zbad += distance(st->zs.fmt, gz[i], wz[i]) > (z24 ? 1u : 0u);
    }
    printf("%-10s derivatives in software: %u pixels drawn, %u differ, depth of %u\n", kCard[kind].name, drawn, bad, zbad);
    check(drawn > got.size() / 8, "%s: %u pixels drawn", g_where.c_str(), drawn);
    check(bad == 0 && zbad == 0, "%s: %u pixels and the depth of %u differ", g_where.c_str(), bad, zbad);
    for (void* p : sw) gpusrv::g_sw_backend.shader_destroy(p);
}

// The programmable caps: vertex programs on the card's PVS but on the IGP without vertex engines (RS480)
void test_vertex_caps() {
    for (int i = 0; i < kCards; ++i) {
        const auto k = static_cast<CardKind>(i);
        open_card(k);
        fb::r300::r300_init_programmable(&g_r300);
        abi::PipeCaps caps{};
        dev()->pipe_caps(dev(), caps);
        const bool hw = caps.features & abi::kPipeFeatVertexHw;
        check(hw == (k != kRs480), "%s: vertex programs on the %s", kCard[k].name, k != kRs480 ? "GPU" : "CPU");
    }
}

// A software draw into level 0 of a macro tiled texture it samples (GL 4.6 9.3.1): from level 1, no feedback loop, and
// from the texel each fragment writes, defined after a texture barrier; target and texture share the HDP surface
// A cube viewed as a 2D array (pipe::Texture::storage_target): the CPU view of its levels has every face in the layout
// the texture was created in, macro tiled on the R420 for a single level of 32 x 32
void test_view_layout(CardKind kind) {
    open_card(kind);
    g_where = std::string(kCard[kind].name) + ", cube viewed as a 2D array";
    for (const uint32_t levels : {1u, 6u}) {
        const P::Texture t = make_texture(PipeTexTarget::kCube, 32, 32, PipeFmt::kB8G8R8A8Unorm, levels, kTexAt);
        P::Texture a = t;
        a.target = PipeTexTarget::k2DArray, a.storage_target = PipeTexTarget::kCube, a.first_layer = 0, a.layers = 6;
        P::TexelView v;
        const bool view = dev()->cpu_tex_view(dev(), a, 0, v) && v.pitch >= 32 * 4;
        uint32_t bad = 0;
        for (uint32_t z = 0; view && z < 6; ++z)
            for (uint32_t y = 0; y < 32; ++y)
                bad += memcmp(g_emu.vram.data() + v.off + v.slice * z + size_t{y} * v.pitch,
                              g_mem + soft::texels_at(t.mem.vram) + P::linear_offset(t, 0, z) + size_t{y} * 32 * 4, 32 * 4) != 0;
        dev()->cpu_views_end(dev());
        check(view && !bad, "%s: %u levels, %u of 192 rows of the faces differ%s", g_where.c_str(), levels, bad, view ? "" : ", no view");
    }
}

void test_sw_feedback(CardKind kind, bool same) {
    open_card(kind);
    fb::r300::r300_init_programmable(&g_r300);
    g_where = std::string(kCard[kind].name) + (same ? ", feedback from the written texel" : ", feedback from level 1");
    const std::unique_ptr<soft::Prog> pr = soft::build(kProgVs, same ? "#version 130\nuniform sampler2D t0; void main() { gl_FragColor = texelFetch(t0, ivec2(gl_FragCoord.xy), 0).gbra; }"
                                                                     : "#version 130\nuniform sampler2D t0; void main() { gl_FragColor = texelFetch(t0, ivec2(gl_FragCoord.xy) / 2, 0).bgra; }");
    void* sw[2] = {gpusrv::g_sw_backend.shader_create(pr->p.vs), gpusrv::g_sw_backend.shader_create(pr->p.fs)};
    if (!check(sw[0] && sw[1] && pr->unit[0] >= 0, "%s: shaders", g_where.c_str())) return;
    constexpr uint32_t kVbAt = 10u << 20, kF = 16, kTw = 128, kTh = 64;
    auto f = std::make_unique<P::Fixed>();
    std::unique_ptr<P::State> st(new_state(*f));
    st->ff = nullptr;
    P::TexBinding& b = st->tex[1][pr->unit[0]];
    b.tex = make_texture(PipeTexTarget::k2D, kTw, kTh, PipeFmt::kB8G8R8A8Unorm, 7, kTexAt);
    b.samp.min = b.samp.mag = abi::PipeFilter::kNearest, b.samp.mip = abi::PipeMipFilter::kNone;
    b.tex.base_level = b.tex.max_level = same ? 0 : 1;
    st->ncolor = 1, st->color[0] = level_of(b.tex, 0, 0), st->vp = {0, 0, kTw, kTh, 0, 1};
    std::vector<float> vk(8, 0.0f), data(3 * kF, 0.0f);
    st->cb[0][pr->p.vs.cbufs.empty() ? 0 : pr->p.vs.cbufs[0].binding] = {reinterpret_cast<const uint8_t*>(vk.data()), {}, 32};
    st->nattrib = 4;
    for (uint32_t a = 0; a < 4; ++a) st->attrib[a] = {static_cast<uint8_t>(a == 0 ? 0 : a == 1 ? 3 : 6 + a), 0, PipeFmt::kR32G32B32A32Float, 16u * a};
    st->vs = static_cast<P::Shader*>(sw[0]), st->fs = static_cast<P::Shader*>(sw[1]), st->vs_ir = &pr->p.vs, st->fs_ir = &pr->p.fs;
    for (int i = 0; i < 3; ++i) data[i * kF] = i == 1 ? 3.0f : -1.0f, data[i * kF + 1] = i == 2 ? 3.0f : -1.0f, data[i * kF + 3] = 1.0f;
    memcpy(g_emu.vram.data() + kVbAt, data.data(), data.size() * 4);
    st->vb[0] = {{kVbAt, data.size() * 4}, kF * 4, 0};
    std::vector<uint32_t> src(same ? kTw * kTh : kTw * kTh / 4), got(kTw * kTh);
    dev()->pipe_tex_read(dev(), b.tex, same ? 0 : 1, 0, 0, 0, same ? kTw : kTw / 2, same ? kTh : kTh / 2, src.data());
    const fb::ColorSurf colors[P::kMaxTargets] = {};
    P::Draw d;
    d.prim = PipePrim::kTriangles, d.count = 3;
    const char* why = nullptr;
    const int32_t r = gpusrv::pipe_sw_layout_draw(dev(), *st, d, colors, why);
    check(r == 0, "%s: software draw: %d %s", g_where.c_str(), r, r ? why : "");
    g_rig.finish();
    check(!g_emu.mapped(0, kVram), "%s: CPU surfaces closed", g_where.c_str());
    dev()->pipe_tex_read(dev(), b.tex, 0, 0, 0, 0, kTw, kTh, got.data());
    uint32_t bad = 0;
    for (uint32_t i = 0; i < got.size(); ++i) {
        const uint32_t v = same ? src[i] : src[(i / kTw / 2) * (kTw / 2) + i % kTw / 2], R = v >> 16 & 255, G = v >> 8 & 255, B = v & 255;
        bad += got[i] != ((v & 0xff000000u) | (same ? G << 16 | B << 8 | R : B << 16 | G << 8 | R)); // .gbra, .bgra
    }
    check(bad == 0, "%s: %u of %u pixels differ", g_where.c_str(), bad, kTw * kTh);
    for (void* p : sw) gpusrv::g_sw_backend.shader_destroy(p);
}

// The family of each ID (Linux include/drm/drm_pciids.h, lines in the comments)
void test_probe() {
    using F = R300Family;
    static const struct {
        uint16_t id;
        F family;
    } kIds[] = {{0x4144, F::kR300} /* 34 */,  {0x4e48, F::kR350} /* 82 */,  {0x4150, F::kRV350} /* 42 */, {0x5b60, F::kRV380} /* 141 */,
                {0x4a49, F::kR420} /* 57 */,  {0x5549, F::kR423} /* 108 */, {0x5e4c, F::kRV410} /* 161 */, {0x5954, F::kRS480} /* 127 */,
                {0x7142, F::kRV515} /* 388 */, {0x7100, F::kR520} /* 372 */, {0x71c2, F::kRV530} /* 423 */, {0x7291, F::kRV560} /* 464 */,
                {0x7280, F::kRV570} /* 454 */, {0x7249, F::kR580} /* 447 */};
    for (const auto& i : kIds) check(fb::r300::r300_chip(i.id).family == i.family, "family of %x", i.id);
}

void test_notes() {
    open_card(kRv350);
    const P::Texture cube = make_texture(PipeTexTarget::kCube, 32, 32, PipeFmt::kB8G8R8A8Unorm, 6, kTexAt);
    auto run = [&](const char* name, bool tex, auto&& set) { expect_note(name, tex ? &cube : nullptr, [] { return g_emu.triangles; }, set); };
    run("filter across cube map edges", true, [](P::State& s, P::Fixed&) { s.tex[1][0].samp.cube_faces = false, s.tex[1][0].samp.mag = s.tex[1][0].samp.min = abi::PipeFilter::kLinear; });
}

// The fixed function program of every texture unit the fixed caps give (max_fs_units): the combiners of one unit
// through all operations, sources and operands of one half with the other at random give the most instructions of a
// unit; that many in every unit and colour sum and fog fit both encodings, else the caps promise units a draw cannot
// have. Random combinations of all units encode.
void test_fixed_units(uint32_t trials) {
    namespace U = fb::r300::us;
    const float fog[4] = {0.25f, 0.5f, 0.75f, 1.0f};
    for (const bool r500 : {false, true}) {
        open_card(r500 ? kR520 : kR300);
        abi::PipeCaps caps{};
        dev()->pipe_caps(dev(), caps);
        const uint32_t units = caps.max_fs_units;
        const U::Limits& lim = r500 ? U::kR500Limits : U::kR300Limits;
        P::Fixed ff{};
        auto src = [&] { const uint32_t v = rnd(5); return v == 4 ? static_cast<uint32_t>(abi::PipeEnvSrc::kTexture0) + rnd(units) : v; };
        auto random_half = [&](abi::PipeTexEnv& e, bool alpha) {
            (alpha ? e.op_a : e.op_rgb) = rnd(alpha ? 6 : 8), (alpha ? e.shift_a : e.shift_rgb) = rnd(3);
            for (uint32_t i = 0; i < 3; ++i) (alpha ? e.src_a : e.src_rgb)[i] = src(), (alpha ? e.operand_a : e.operand_rgb)[i] = alpha ? 2 + rnd(2) : rnd(4);
        };
        auto size = [&](uint32_t mask) {
            U::Program p;
            U::fixed_program({&ff, mask, 0, true, true, fog, r500}, p);
            return static_cast<uint32_t>(p.alu.size());
        };
        const uint32_t base = size(0);
        uint32_t one = 0;
        for (const bool alpha : {false, true}) {
            const uint32_t ops = alpha ? 6 : 8, srcs = 5, operands = alpha ? 2 : 4, per = srcs * operands;
            for (uint32_t c = 0; c < ops * per * per * per; ++c) {
                abi::PipeTexEnv& e = ff.unit[0].env;
                random_half(e, !alpha);
                uint32_t v = c;
                (alpha ? e.op_a : e.op_rgb) = v % ops, v /= ops;
                for (uint32_t i = 0; i < 3; ++i, v /= per) {
                    const uint32_t sv = v % per % srcs;
                    (alpha ? e.src_a : e.src_rgb)[i] = sv == 4 ? static_cast<uint32_t>(abi::PipeEnvSrc::kTexture0) : sv;
                    (alpha ? e.operand_a : e.operand_rgb)[i] = (alpha ? 2 : 0) + v % per / srcs;
                }
                one = std::max(one, size(1) - base);
            }
        }
        const uint32_t worst = base + units * one;
        check(worst <= lim.alu, "%s fixed programs of %u units: up to %u ALU instructions of %u", r500 ? "R500" : "R300", units, worst, lim.alu);
        uint32_t bad = 0;
        for (uint32_t t = 0; t < trials; ++t) {
            for (uint32_t u = 0; u < units; ++u) random_half(ff.unit[u].env, false), random_half(ff.unit[u].env, true), rand4(ff.unit[u].env.constant, 0, 1);
            const uint32_t mask = (1u << units) - 1u;
            U::Program p;
            U::fixed_program({&ff, mask, rnd(mask + 1u), rnd(2) != 0, rnd(2) != 0, fog, r500}, p);
            U::R300Code c;
            gpu::Vec<uint32_t> w;
            bad += !(r500 ? U::encode_r500(p, w) : U::encode_r300(p, c));
        }
        check(bad == 0, "%s: %u of %u random fixed programs of %u units do not encode", r500 ? "R500" : "R300", bad, trials, units);
        // drawn: every unit with random combiners on the card against GL's equations
        std::unique_ptr<P::State> st(new_state(ff));
        double worst_err = 0;
        for (uint32_t t = 0; t < trials / 10u; ++t) {
            for (uint32_t u = 0; u < units; ++u) { // constants on the 8-bit steps the reference takes them in
                random_half(ff.unit[u].env, false), random_half(ff.unit[u].env, true);
                for (float& c : ff.unit[u].env.constant) c = static_cast<float>(rnd(256)) / 255.0f;
            }
            emu::Color src[8 + soft::kUnits] = {{}, {}, random_color()}, want = src[2], got;
            for (uint32_t u = 0; u < units; ++u) src[8 + u] = random_color();
            g_notes.clear();
            const bool ok = g_rig.fragment(*st, (1u << units) - 1u, src[2], src + 8, got);
            for (uint32_t u = 0; u < units; ++u) {
                src[0] = src[8 + u], src[1] = emu::unpack(argb(ff.unit[u].env.constant)), src[3] = want;
                emu::Color o;
                for (int k = 0; k < 4; ++k) o.c[k] = env_gl(ff.unit[u].env, k, src);
                want = o;
            }
            double err = ok && g_notes.empty() ? 0 : 9;
            for (int k = 0; k < 4; ++k) err = std::max(err, std::fabs(got.c[k] - want.c[k]));
            worst_err = std::max(worst_err, err);
        }
        check(worst_err <= g_rig.env_error * units, "%s: fixed programs of %u units drawn, error %g", r500 ? "R500" : "R300", units, worst_err);
        printf("%s fixed programs of %u units: up to %u ALU instructions (%u of a unit)\n", r500 ? "R500" : "R300", units, worst, one);
    }
}

// R300_CAPS_OUT=file [card]: PipeCaps, the PipeFmt count and the caps of each format of the card with its programmable
// hooks (gl_glsl_test caps)
int dump_caps(const char* path, const char* card) {
    int k = 0;
    while (k < kCards && strcmp(kCard[k].name, card) && !(strncmp(kCard[k].name, card, strlen(card)) == 0 && kCard[k].name[strlen(card)] == ' ')) ++k;
    if (k == kCards) return printf("caps: no card %s\n", card), 1;
    open_card(static_cast<CardKind>(k));
    fb::r300::r300_init_programmable(&g_r300);
    abi::PipeCaps caps{};
    dev()->pipe_caps(dev(), caps);
    FILE* f = fopen(path, "wb");
    if (!f) return 1;
    const uint32_t n = static_cast<uint32_t>(PipeFmt::kCount);
    fwrite(&caps, sizeof(caps), 1, f), fwrite(&n, 4, 1, f);
    for (uint32_t i = 0; i < n; ++i) {
        const uint32_t fc = dev()->pipe_fmt_caps(dev(), static_cast<PipeFmt>(i));
        fwrite(&fc, 4, 1, f);
    }
    return fclose(f) ? 1 : 0;
}

} // namespace

int main(int argc, char** argv) {
    if (const char* out = getenv("R300_CAPS_OUT")) {
        g_mem = reinterpret_cast<uint8_t*>(g_vram.data()), g_mem_size = g_vram.size() * sizeof(g_vram[0]);
        return dump_caps(out, argc > 1 ? argv[1] : "R300");
    }
    const uint32_t rounds = argc > 1 ? static_cast<uint32_t>(atoi(argv[1])) : 200;
    g_seed = g_run_seed = argc > 2 ? strtoull(argv[2], nullptr, 0) : 1;
    g_mem = reinterpret_cast<uint8_t*>(g_vram.data()), g_mem_size = g_vram.size() * sizeof(g_vram[0]);
    test_probe();
    for (const CardKind k : {kR300, kR420, kR520}) open_card(k), test_env(argc > 3 ? static_cast<uint32_t>(atoi(argv[3])) : 4);
    test_notes(), test_fixed_units(rounds * 250);
    for (const CardKind k : {kR300, kR420, kRv515, kRs480}) test_programs(k, rounds / 8 + 2); // RS480: the CPU's vertex stage
    for (const Pinned& p : kPinned) test_programs(p.kind, p.rounds, &p);
    for (const CardKind k : {kR300, kR420, kRv515})
        for (const PipeFmt zf : {PipeFmt::kZ24UnormS8Uint, PipeFmt::kZ16Unorm}) test_sw_derivatives(k, zf);
    for (const CardKind k : {kR300, kRv350, kR420}) test_sw_feedback(k, true), test_sw_feedback(k, false);
    for (const CardKind k : {kR300, kR420}) test_view_layout(k);
    for (const CardKind k : {kR300, kR420, kRv515, kRs480}) test_msaa(k);
    for (const CardKind k : {kR300, kR420, kRv515, kR520}) test_rgtc(k);
    for (const CardKind k : {kR300, kR420, kRv515, kR520}) test_float_tex(k);
    for (const CardKind k : {kR300, kR420, kRv515, kR520}) test_float_rt(k);
    test_vertex_caps();
    const int only = argc > 4 ? atoi(argv[4]) : -1;
    for (int i = 0; i < kCards; ++i) {
        const auto k = static_cast<CardKind>(i);
        if (only >= 0 && only != i) continue;
        test_window_depth(k), test_upload(), test_levels();
        test_2d(rounds), test_render_to_texture(rounds), test_pictures(rounds);
        const bool hiz = kCard[k].chip != emu::Card::kRv350 && kCard[k].chip != emu::Card::kRs480;
        // scenes of Z16 only (Z24S8 in half of them) have no fast clear
        const bool fast = g_fast_clears != 0;
        check(!fast == !g_emu.zmask_clears && (!fast || g_emu.resolves) && (!fast || !hiz) == !g_emu.hiz_clears,
              "%s: HyperZ in the pictures (%u fast clears; %llu zmask clears, %llu resolves, %llu HiZ clears)", kCard[k].name, g_fast_clears,
              (unsigned long long)g_emu.zmask_clears, (unsigned long long)g_emu.resolves, (unsigned long long)g_emu.hiz_clears);
        test_max_lod(), test_alpha_tie(), test_hyperz(k), test_queries(k);
    }
    // the debug switch: depth without zmask and HiZ
    g_hyperz = false;
    test_window_depth(kR420), test_pictures(rounds / 4 + 1);
    check(!g_emu.zmask_clears && !g_emu.hiz_clears, "R420: HyperZ with `set hyperz 0`");
    printf("R300 TEST %s (%d checks, %d failed)\n", g_fail ? "FAIL" : "PASS", g_pass + g_fail, g_fail);
    fflush(stdout);
    _Exit(g_fail ? 1 : 0); // the shader cache of card_draw stays
}
