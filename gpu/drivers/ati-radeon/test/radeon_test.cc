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

enum CardKind { kR100Cp, kRv100Cp, kRv200Cp, kRv100Mmio, kRv200Mmio, kCards };
const char* const kName[kCards] = {"R100, ring", "RV100, ring", "RV200, ring", "RV100, registers", "RV200, registers"};
bool has_ring(CardKind k) { return k <= kRv200Cp; }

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

uint64_t old_hooks();
void open_card(CardKind k) {
    g_emu = emu::Card{};
    g_emu.chip = k == kR100Cp ? emu::Card::kR100 : k == kRv200Cp || k == kRv200Mmio ? emu::Card::kRv200 : emu::Card::kRv100;
    g_emu.vram.assign(16u << 20, 0), std::fill(g_vram.begin(), g_vram.end(), 0), std::fill(std::begin(g_ring_mem), std::end(g_ring_mem), 0);
    g_emu.base = kMcBase, g_emu.ring = reinterpret_cast<uint8_t*>(g_ring_mem), g_emu.ring_pa = 0x01000000, g_emu.ring_dwords = fb::kCpRingDwords;
    g_emu.error = [](const std::string& s) { check(false, "card: %s (%s)", s.c_str(), g_where.c_str()); };
    fb::RadeonDev& r = g_radeon;
    r = fb::RadeonDev{};
    r.mmio = 0x1000, r.mc_fb_base = kMcBase;
    r.chipset = g_emu.chip == emu::Card::kR100 ? fb::RadeonChipset::kR100 : g_emu.chip == emu::Card::kRv200 ? fb::RadeonChipset::kRv200 : fb::RadeonChipset::kRv100;
    r.base.pixels = reinterpret_cast<volatile uint32_t*>(g_emu.vram.data()), r.base.vram_bytes = g_emu.vram.size();
    r.base.width = kW, r.base.height = kH, r.base.pitch = kW * 4, r.base.mode_missing = on_missing;
    r.cp_dma_va = reinterpret_cast<uintptr_t>(g_ring_mem), r.cp_dma_pa = g_emu.ring_pa, r.cp_enabled = has_ring(k);
    // of the probe, which is not part of this test
    r.base.hw_fill_rect = fb::radeon_hw_fill_rect, r.base.hw_blit_2d = fb::radeon_hw_blit_2d, r.base.hw_blit_mono1bpp = fb::radeon_hw_blit_mono1bpp;
    r.base.hw_clear_z16 = fb::radeon_hw_clear_z16, r.base.hw_clear_z24s8 = fb::radeon_hw_clear_z24s8;
    fb::radeon_init_2d(&r), fb::radeon_init_pipe(r.base);
    g_rig.name = kName[k], g_rig.dev = &r.base, g_rig.vram = &g_emu.vram, g_rig.bias_below = 127.5f, g_rig.bias_above = 31.875f;
    g_rig.caps = {}, r.base.pipe_caps(dev(), g_rig.caps);
    g_rig.open = [k] { open_card(k); }, g_rig.fragment = fragment, g_rig.old_hooks = old_hooks;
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

// Draws with the hooks of today's libGL in between, which have to work from any state
uint64_t old_hooks() {
    uint32_t tex[32 * 32];
    for (uint32_t i = 0; i < 1024; ++i) tex[i] = 0xff000000u | i * 0x3779b1u;
    constexpr uint32_t kAt = 12 << 20, kZ = 13 << 20, kT = 14 << 20;
    memcpy(&g_emu.vram[kT], tex, sizeof(tex));
    fb::radeon_hw_set_3d_state(dev(), 0, 0, 0, 0, 0), fb::radeon_hw_set_tex_meta(dev(), 0, 0, 1, nullptr);
    fb::radeon_hw_fill_rect(dev(), kAt, kW, 0, 0, kW, kH, 0x102030), fb::radeon_hw_clear_z16(dev(), kZ, kW, kW, kH, 0xffff);
    fb::radeon_hw_draw_gouraud_tri(dev(), kAt, kW, kZ, true, 10, 10, 20000, 0xffff0000, 300, 50, 30000, 0xff00ff00, 120, 190, 10000, 0xff0000ff);
    abi::GpuWarpVtx1F v[3] = {};
    for (int i = 0; i < 3; ++i) {
        const float f[4] = {i == 1 ? 310.0f : 20.0f, i == 2 ? 180.0f : 5.0f, 0.3f, 1.0f}, uv[2] = {i == 1 ? 3.0f : 0.0f, i == 2 ? 3.0f : 0.0f};
        const uint32_t c[2] = {0xff80c0ff, 0xff000000};
        auto* o = reinterpret_cast<uint8_t*>(&v[i]);
        memcpy(o, f, 16), memcpy(o + 16, c, 8), memcpy(o + 24, uv, 8);
    }
    static_assert(sizeof(abi::GpuWarpVtx1F) == 32);
    const uint64_t before = g_emu.triangles;
    fb::radeon_hw_draw_tex_tris_f(dev(), kAt, kW, kZ, true, kT, 32, 32, v, 1), fb::radeon_wait_idle(dev());
    check(g_emu.triangles > before, "the old hooks draw");
    uint64_t h = 1469598103934665603ull;
    for (const uint32_t at : {kAt, kZ})
        for (uint32_t i = 0; i < kW * kH * (at == kAt ? 4 : 2); ++i) h = (h ^ g_emu.vram[at + i]) * 1099511628211ull;
    return h;
}

// Old and new draws in turn with nothing in between, against the same ones with all registers sent again
void test_mixed(CardKind kind) {
    std::vector<uint8_t> seen[2];
    const uint64_t seed = g_seed;
    for (const bool apart : {true, false}) {
        g_seed = seed, open_card(kind);
        g_where = std::string(kName[kind]) + ", old and new draws";
        auto f = std::make_unique<P::Fixed>();
        std::unique_ptr<P::State> st(new_state(*f));
        st->ncolor = 1, st->color[0] = window(PipeFmt::kB5G6R5Unorm, kColorAt), st->zs = window(PipeFmt::kZ24UnormS8Uint, kDepthAt);
        st->ds.depth_test = st->ds.depth_write = true, st->ds.depth_func = PipeCompare::kGreaterEqual, st->blend[0].color_mask = 5;
        f->fog = abi::PipeFog::kLinear, f->fog_color[0] = 1, f->alpha_func = PipeCompare::kGreater, f->alpha_ref = 0.25f;
        fb::radeon_hw_set_3d_state(dev(), abi::k3dStateAlphaTest, 0, 0, 0, 0), fb::radeon_hw_set_tex_meta(dev(), 0, 0, 1, nullptr);
        for (uint32_t i = 0; i < 6; ++i) {
            auto at = [] { return static_cast<int32_t>(rnd(kH)); };
            fb::radeon_hw_draw_gouraud_tri(dev(), 12 << 20, kW, 13 << 20, true, at(), at(), 20000, 0xffff0000, at(), at(), 30000, 0xff00ff00, at(), at(), 10000, 0xff0000ff);
            if (apart) fb::radeon_invalidate_cache(&g_radeon);
            Triangles tri;
            random_triangles(tri, 2, 0, *st, false, false, false);
            fb::radeon_draw_tris(dev(), *st, tri.b);
            if (apart) fb::radeon_invalidate_cache(&g_radeon);
        }
        g_rig.finish();
        seen[apart] = g_emu.vram;
    }
    check(seen[0] == seen[1], "%s: registers of one are left for the other", g_where.c_str());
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
        check((bytes != 0) == (g_emu.chip != emu::Card::kRv100) && gpusrv::bo_driver_zs(dev(), v, pc) == (bytes != 0), "%s: depth of a window", kName[kind]);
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
            fb::radeon_pipe_clear(dev(), *st, c);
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
    run("scale of a dot product", true, [](P::State&, P::Fixed& f) { f.unit[0].env.op_rgb = static_cast<uint32_t>(PipeEnvOp::kDot3Rgb), f.unit[0].env.shift_rgb = 1; });
}

} // namespace

int main(int argc, char** argv) {
    const uint32_t rounds = argc > 1 ? static_cast<uint32_t>(atoi(argv[1])) : 300;
    g_seed = argc > 2 ? strtoull(argv[2], nullptr, 0) : 1;
    g_mem = reinterpret_cast<uint8_t*>(g_vram.data()), g_mem_size = g_vram.size() * sizeof(g_vram[0]);
    open_card(kRv100Cp), test_env(20);
    test_notes();
    for (int i = 0; i < kCards; ++i) {
        const auto k = static_cast<CardKind>(i);
        test_window_depth(k), test_upload(), test_levels(), test_mixed(k), test_2d(rounds), test_render_to_texture(rounds), test_pictures(rounds), test_max_lod();
    }
    printf("RADEON TEST %s (%d checks, %d failed)\n", g_fail ? "FAIL" : "PASS", g_pass + g_fail, g_fail);
    fflush(stdout);
    _Exit(g_fail ? 1 : 0); // the shader cache of card_draw stays
}
