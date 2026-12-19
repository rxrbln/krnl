// Host test of the Intel Gen3 driver's fixed-function hooks: the commands and pixel shaders it sends to an emulated GPU
// give the picture the software pipe draws from the same state and triangles
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#define main fixed_main
#include "gpu-srv/test/fixed_test.cc"
#undef main
#include "drivers/intel-i915/driver.cc"
#include "drivers/intel-i915/i915_display.cc"
#include "drivers/intel-i915/i915_2d.cc"
#include "drivers/intel-i915/i915_3d.cc"
namespace fb { using namespace i915; }
#include "drivers/intel-i915/test/emu.h"
#include "drivers/common/test/fixed_driver.h"

extern "C" {
char __user_image_end[16]; // for the probe, which is not part of this test
}

static emu::Card g_emu;

namespace fb::i915 {
uint32_t r32(uintptr_t, uintptr_t off) { return g_emu.read(static_cast<uint32_t>(off)); }
void w32(uintptr_t, uintptr_t off, uint32_t v) { g_emu.write(static_cast<uint32_t>(off), v); }
} // namespace fb::i915

namespace {

using fb::g_i915;
constexpr uint32_t kVramBytes = 16u << 20;
alignas(4096) uint8_t g_dma[fb::kDmaTotalBytes];

bool fragment(const P::State& st, uint32_t units, const emu::Color& primary, const emu::Color* tex, emu::Color& out) {
    fb::i915::Commands c;
    fb::i915::fragment_constants(st, units, c);
    const uint32_t at = c.n;
    fb::i915::fragment_program(st, units, 0, c);
    emu::Card card;
    bool ok = true;
    card.error = [&ok](const std::string& s) { ok = false, printf("%s\n", s.c_str()); };
    card.execute(c.dw, at), card.execute(c.dw + at, c.n - at);
    emu::Color t[11] = {};
    t[fb::i915::kTDiffuse] = primary;
    out = card.shader.run(t, card.constants, card.constants_set, [tex](uint32_t unit, uint32_t, bool) { return tex[unit]; });
    return ok && card.shader.declared_s == units;
}

enum Chip { kI915, kI945, kG33, kChips };
void open_gpu(Chip chip) {
    const bool i945 = chip != kI915; // layouts of textures
    g_emu = emu::Card{};
    g_emu.i945 = i945;
    g_emu.vram.assign(kVramBytes, 0), std::fill(g_vram.begin(), g_vram.end(), 0), std::fill(std::begin(g_dma), std::end(g_dma), 0);
    g_emu.status_in_gtt = chip == kG33, g_emu.system = g_dma, g_emu.system_pa = 0x01000000, g_emu.system_size = sizeof(g_dma);
    g_emu.error = [](const std::string& s) { check(false, "GPU: %s (%s)", s.c_str(), g_where.c_str()); };
    fb::I915Dev& d = g_i915;
    d = fb::I915Dev{};
    d.mmio = 0x1000, d.gen = chip == kI915 ? fb::I915Gen::kI915 : chip == kI945 ? fb::I915Gen::kI945 : fb::I915Gen::kG33;
    d.ring_gtt_off = kVramBytes - fb::kRingBytes, d.ring_va = reinterpret_cast<uintptr_t>(g_emu.vram.data()) + d.ring_gtt_off;
    d.dma_va = reinterpret_cast<uintptr_t>(g_dma), d.dma_pa = g_emu.system_pa;
    d.base.pixels = reinterpret_cast<volatile uint32_t*>(g_emu.vram.data()), d.base.vram_bytes = d.ring_gtt_off - fb::kHwsBytes;
    fb::i915_place_status_page(&d, reinterpret_cast<uintptr_t>(g_emu.vram.data()), static_cast<uint32_t>(d.base.vram_bytes));
    d.base.width = kW, d.base.height = kH, d.base.pitch = kW * 4, d.base.mode_missing = on_missing;
    // of the probe, which is not part of this test
    d.base.hw_fill_rect = fb::i915_hw_fill_rect, d.base.hw_blit_2d = fb::i915_hw_blit_2d, d.base.hw_blit_mono1bpp = fb::i915_hw_blit_mono1bpp;
    d.base.hw_clear_z16 = fb::i915_hw_clear_z16, d.base.hw_clear_z24s8 = fb::i915_hw_clear_z24s8;
    fb::i915_init_pipe(d.base);
    check(fb::i915_ring_init(&d), "ring");
    g_rig.name = chip == kI915 ? "i915" : chip == kI945 ? "i945" : "G33", g_rig.dev = &d.base, g_rig.vram = &g_emu.vram, g_rig.units = fb::i915::kUnits;
    g_rig.cube_levels = g_rig.any_level = true, g_rig.cube_border = false, g_rig.level_note = i945 ? "" : fb::i915::kNoteSmallBlocks;
    g_rig.caps = {}, d.base.pipe_caps(dev(), g_rig.caps);
    g_rig.open = [chip] { open_gpu(chip); }, g_rig.fragment = fragment;
    g_rig.finish = [] {
        fb::i915_wait_idle(dev());
        check(g_emu.clean() && !g_i915.ring_reset_count, "%s: caches not written back", g_where.c_str());
    };
    g_rig.counts = [] {
        char s[120];
        auto n = [](uint64_t v) { return static_cast<unsigned long>(v); };
        snprintf(s, sizeof(s), "%lu triangles, %lu commands, %lu ring writes, %lu fills, %lu copies", n(g_emu.triangles), n(g_emu.packets), n(g_emu.kicks), n(g_emu.fills), n(g_emu.blits));
        return std::string(s);
    };
}

// The fence arrives where the chip writes its status page, also after a reset of the ring
void test_status_page() {
    g_where = g_rig.name + ", status page";
    for (int i = 0; i < 3; ++i) {
        const uint32_t resets = g_i915.ring_reset_count;
        fb::i915_wait_idle(dev());
        check(g_i915.ring_reset_count == resets, "%s: fence %d", g_where.c_str(), i);
        if (i == 1) fb::i915_ring_reset(&g_i915);
    }
}

// Draws with the same state send the vertices only, and all of it after a reset of the ring
void test_state_cache() {
    g_rig.open(), g_where = "state cache";
    auto f = std::make_unique<P::Fixed>();
    std::unique_ptr<P::State> st(new_state(*f));
    st->ncolor = 1, st->color[0] = window(PipeFmt::kB8G8R8A8Unorm, kColorAt);
    Triangles tri;
    random_triangles(tri, 1, 0, *st, false, false, false);
    auto sent = [&] {
        const uint64_t before = g_emu.packets;
        check(dev()->draw_tris(dev(), *st, tri.b), "draw");
        return g_emu.packets - before;
    };
    const uint64_t first = sent(), second = sent();
    fb::i915_ring_reset(&g_i915), g_emu.seen = 0;
    const uint64_t third = sent();
    st->blend[0].color_mask = 3;
    const uint64_t fourth = sent();
    check(first > 20 && second <= 2 && third == first && fourth == second + 1, "commands of draws: %lu, %lu, %lu after a reset, %lu with another mask",
          static_cast<unsigned long>(first), static_cast<unsigned long>(second), static_cast<unsigned long>(third), static_cast<unsigned long>(fourth));
    fb::i915_wait_idle(dev());
}

void test_notes() {
    g_rig.open();
    const P::Texture cube = make_texture(PipeTexTarget::kCube, 32, 32, PipeFmt::kB8G8R8A8Unorm, 6, kTexAt), flat = make_texture(PipeTexTarget::k2D, 32, 32, PipeFmt::kB8G8R8A8Unorm, 6, kTexAt + kTexRoom),
                     deep = make_texture(PipeTexTarget::k3D, 16, 16, PipeFmt::kB8G8R8A8Unorm, 5, kTexAt + 2 * kTexRoom, 16);
    auto run = [&](const char* name, const P::Texture* tex, auto&& set) { expect_note(name, tex, [] { return g_emu.triangles; }, set); };
    run("GL_CLAMP with linear filter", &flat, [](P::State& s, P::Fixed&) { s.tex[1][0].samp.wrap[0] = abi::PipeWrap::kClamp, s.tex[1][0].samp.min = s.tex[1][0].samp.mag = abi::PipeFilter::kLinear; });
    run("border of 3D textures", &deep, [](P::State& s, P::Fixed&) { s.tex[1][0].samp.wrap[2] = abi::PipeWrap::kClampToBorder; });
    run("border of cube maps", &cube, [](P::State& s, P::Fixed&) { s.tex[1][0].samp.wrap[1] = abi::PipeWrap::kClampToBorder; });
    run("filter across cube map edges", &cube, [](P::State& s, P::Fixed&) { s.tex[1][0].samp.cube_faces = false, s.tex[1][0].samp.min = s.tex[1][0].samp.mag = abi::PipeFilter::kLinear; });
    run("magnification filter with a base level", &flat, [](P::State& s, P::Fixed&) { s.tex[1][0].tex.base_level = 1, s.tex[1][0].samp.min = abi::PipeFilter::kNearest, s.tex[1][0].samp.mag = abi::PipeFilter::kLinear; });
    run("polygon stipple of more than 4x4 pixels", nullptr, [](P::State& s, P::Fixed&) { s.rs.flags = abi::kPipeRsPolyStipple, s.rs.poly_stipple[5] = 1; });
}

} // namespace

int main(int argc, char** argv) {
    const uint32_t rounds = argc > 1 ? static_cast<uint32_t>(atoi(argv[1])) : 300;
    g_seed = argc > 2 ? strtoull(argv[2], nullptr, 0) : 1;
    g_mem = reinterpret_cast<uint8_t*>(g_vram.data()), g_mem_size = g_vram.size() * sizeof(g_vram[0]);
    open_gpu(kI915), test_env(20);
    for (int chip = 0; chip < kChips; ++chip) {
        open_gpu(static_cast<Chip>(chip));
        test_status_page(), test_state_cache(), test_notes(), test_upload(), test_levels(), test_2d(rounds), test_render_to_texture(rounds), test_pictures(rounds), test_max_lod();
    }
    printf("I915 TEST %s (%d checks, %d failed)\n", g_fail ? "FAIL" : "PASS", g_pass + g_fail, g_fail);
    fflush(stdout);
    _Exit(g_fail ? 1 : 0); // the shader cache of card_draw stays
}
