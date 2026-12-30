// Host check of PM4 packets and Z32 tiling. Link with rdna_draw.cc.
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/amd-rdna/rdna_draw.h"
#include <cassert>
#include <cstdio>

namespace {
using namespace fb::rdna;

void tiling() {
    DepthLayout z;
    assert(!z.init(Isa::kGfx103, ~0u, 64, 64));
    assert(!z.init(Isa::kGfx103, 0x343, 0, 32));
    assert(!z.init(Isa::kGfx103, 0x343, 100, 16385));
    // GFX10.3, eight pipes, eight packers. Crossing a tile boundary
    // changes the address permutation in addition to the macro index.
    assert(z.init(Isa::kGfx103, 0x343, 257, 129) && z.tiles == 3 && z.bytes == 6 * 65536);
    assert(z.offset(0, 0) == 0 && z.offset(7, 7) == 252);
    assert(z.offset(16, 16) == 0x100 && z.offset(32, 32) == 0x8400);
    assert(z.offset(128, 0) == 0x14100 && z.offset(0, 128) == 0x32100);
    assert(z.offset(128, 128) == 0x46000);
    // GFX11 Navi 33 reference addresses from AMD addrlib (Gfx11Lib, SW_64KB_Z_X).
    struct Point { uint32_t x, y, offset; };
    constexpr Point navi33[] = {{0, 0, 0x0}, {7, 7, 0xfc}, {16, 16, 0x100}, {32, 32, 0x8400}, {128, 0, 0x14100},
                                {0, 128, 0x32100}, {128, 128, 0x46000}, {200, 77, 0x1bd88}, {255, 128, 0x4ce54},
                                {3, 100, 0xc494}, {97, 33, 0xa00c}, {256, 128, 0x52100}};
    assert(!z.init(Isa::kGfx11, 0x606, 64, 64) && !z.init(Isa::kGfx101, 0x343, 64, 64));
    assert(z.init(Isa::kGfx11, 0x343, 257, 129) && z.tiles == 3 && z.bytes == 6 * 65536);
    for (const auto& p : navi33) assert(z.offset(p.x, p.y) == p.offset);
    struct Config { Isa isa; uint32_t value; };
    const Config configs[] = {{Isa::kGfx103, 0}, {Isa::kGfx103, 1}, {Isa::kGfx103, 2}, {Isa::kGfx103, 0x101},
                              {Isa::kGfx103, 0x102}, {Isa::kGfx103, 0x103}, {Isa::kGfx103, 0x202}, {Isa::kGfx103, 0x203},
                              {Isa::kGfx103, 0x204}, {Isa::kGfx103, 0x303}, {Isa::kGfx103, 0x304},
                              {Isa::kGfx11, 0}, {Isa::kGfx11, 0x202}, {Isa::kGfx11, 0x303}, {Isa::kGfx11, 0x404}, {Isa::kGfx11, 0x505}};
    for (const auto& config : configs) {
        assert(z.init(config.isa, config.value, 257, 129));
        bool touched[6 * 128 * 128]{};
        for (uint32_t y = 0; y < 256; ++y) {
            for (uint32_t x = 0; x < 384; ++x) {
                const uint32_t off = z.offset(x, y);
                assert(!(off & 3) && off < z.bytes);
                assert(off / 65536 == y / 128 * z.tiles + x / 128);
                assert(!touched[off / 4]);
                touched[off / 4] = true;
            }
        }
    }
}

constexpr uint32_t kRegEnd = 0x31200;

void decode(const DrawState& s, uint32_t* reg, uint32_t* out_events = nullptr, uint32_t* out_gsvs_ring = nullptr) {
    uint32_t words[kDrawMaxDw]{};
    const uint32_t n = emit_draw(words, kDrawMaxDw, s);
    assert(n && n <= kDrawMaxDw);
    bool saw_draw = false, saw_index_type = false;
    uint32_t events = 0;
    for (unsigned i = 0; i < n;) {
        const uint32_t header = words[i++];
        assert((header >> 30) == 3 && !(header & 255));
        const uint32_t size = ((header >> 16) & 0x3fff) + 1;
        assert(size <= n - i);
        const uint32_t op = (header >> 8) & 255;
        if (op == 0x27) {
            assert(saw_index_type && s.index_bytes && size == 5 && i + 5 == n);
            const uint64_t addr = words[i + 1] | (uint64_t{words[i + 2]} << 32);
            assert(addr == s.index_mc && words[i] == s.vertices && words[i + 3] == s.vertices && !words[i + 4]);
            saw_draw = true;
        } else if (op == 0x2d) {
            assert(saw_index_type && !s.index_bytes && size == 2 && i + 2 == n);
            assert(words[i] == s.vertices && words[i + 1] == 2);
            saw_draw = true;
        } else if (op == 0x2f) {
            assert(size == 1 && words[i] == s.instances);
        } else if (op == 0x46) {
            assert(size == 1);
            ++events;
        } else {
            assert(op == 0x69 || op == 0x76 || op == 0x79 || op == 0x7a);
            const uint32_t base = op == 0x69 ? 0x28000 : op == 0x76 ? 0xb000 : 0x30000;
            const uint32_t first = words[i] & 0xffff;
            if (op == 0x7a && first == 0x243) {
                assert(size == 2 && words[i] == 0x20000243 && words[i + 1] == unsigned(s.index_bytes == 4));
                saw_index_type = true;
            } else if (op == 0x7a) {
                assert(size == 2 && words[i] == 0x10000242);
            } else if (op == 0x69 && first == ((0x28b58u - 0x28000u) >> 2)) {
                assert(size == 2 && (words[i] >> 28) == 2u);
            } else {
                assert(!(words[i] >> 28));
            }
            if (op == 0x79 && first == 0x241 && out_gsvs_ring) *out_gsvs_ring = words[i + 1];
            assert(base + (first + size - 1) * 4 < kRegEnd);
            for (unsigned j = 1; j < size; ++j) reg[base / 4 + first + j - 1] = words[i + j];
        }
        i += size;
    }
    if (out_events) *out_events = events;
    assert(saw_draw && reg[0x30928 / 4] == static_cast<uint32_t>(s.base_vertex) && reg[0x3092c / 4] == s.restart);
    words[n - 1] = 0xfeedface;
    assert(!emit_draw(words, n - 1, s) && words[n - 1] == 0xfeedface);
}

void packets() {
    DrawState s;
    s.width = s.x1 = 1901;
    s.height = s.y1 = 1080;
    s.pitch = 1920 * 4;
    s.vs = 0x111234000000;
    s.ps = 0x111234000200;
    s.vertices = 6;
    s.color = 0x111234001000;
    s.depth = 0x111235000000;
    s.depth_write = true;
    s.depth_func = abi::PipeCompare::kGreaterEqual;
    s.ps_user_count = 12;
    s.ps_user[11] = 0x12345678;
    uint32_t reg[kRegEnd / 4]{};
    decode(s, reg);
    assert(reg[0x30908 / 4] == 4);
    assert(reg[0x28818 / 4] == 0x300); // XY and Z in window space, W supplied as 1/w
    assert(reg[0x28b54 / 4] & (1u << 23));
    assert(reg[0x286d8 / 4] == 0x8001);
    assert(reg[0xb12c / 4] == 8 && reg[0xb02c / 4] == 24 && reg[0xb05c / 4] == 0x12345678);
    assert(reg[0xb124 / 4] == 0x11 && reg[0xb024 / 4] == 0x11 && reg[0x28e40 / 4] == 0x11);
    assert(reg[0x28ec0 / 4] == ((1919u << 14) | 1079u));
    assert(reg[0x28040 / 4] == 0x183 && reg[0x28800 / 4] == 0x66);
    assert(reg[0x28068 / 4] == 0x11 && reg[0x28070 / 4] == 0x11);
    uint32_t words[kDrawMaxDw]{};
    auto mixed = s;
    mixed.vertex_point_size = true;
    mixed.clip_mask = 7, mixed.cull_mask = 0xf8;
    decode(mixed, reg);
    assert(reg[0x2870c / 4] == 0x4444); // position, size and both distance vectors
    assert((reg[0x2881c / 4] & 0xffffu) == 0xff07);
    auto ms = s;
    ms.ntargets = 1;
    ms.targets[0].mc = 0x111234010000;
    ms.targets[0].sw_mode = 27;
    ms.samples = 4;
    ms.msaa_en = ms.sample_shading = true;
    decode(ms, reg);
    assert(reg[0x28c74 / 4] == ((2u << 12) | (2u << 15)));
    assert(reg[0x28848 / 4] == 1u << 9);
    ms.sample_shading = false;
    decode(ms, reg);
    assert(!reg[0x28848 / 4]);
    // Adjacent register writes should keep this basic draw within 1 KiB.
    const uint32_t n = emit_draw(words, kDrawMaxDw, s);
    assert(n && n <= 256);
    // Cut through every packet, including multi-register SETs.
    for (uint32_t cap = 0; cap < n; ++cap) {
        for (uint32_t i = cap; i < n; ++i) words[i] = 0xfeedface;
        assert(!emit_draw(words, cap, s));
        for (uint32_t i = cap; i < n; ++i) assert(words[i] == 0xfeedface);
    }
    assert(emit_draw(words, n, s) == n);
    auto bad = s;
    ++bad.pitch;
    assert(!emit_draw(words, kDrawMaxDw, bad));
    bad = s;
    bad.depth += 256;
    assert(!emit_draw(words, kDrawMaxDw, bad));
    bad = s;
    bad.depth = (1ull << 48) - 65536;
    assert(!emit_draw(words, kDrawMaxDw, bad));
    bad = s;
    ++bad.x1;
    assert(!emit_draw(words, kDrawMaxDw, bad));
    bad = s;
    bad.ps_user_count = 13;
    assert(!emit_draw(words, kDrawMaxDw, bad));

    s.native_vs = true;
    s.vp_x = 100;
    s.vp_y = 1024;
    s.vp_w = 1280;
    s.vp_h = -720;
    s.vp_near = 0.75f;
    s.vp_far = 0.25f;
    s.front_ccw = true;
    s.cull = abi::PipeCull::kBack;
    s.flat = true;
    s.prim = abi::PipePrim::kQuadStrip;
    s.vs_vgprs = 81;
    s.vs_user_count = 32;
    s.vs_user[31] = 0x1234abcd;
    decode(s, reg);
    auto fp = [&](unsigned r) { return __builtin_bit_cast(float, reg[r / 4]); };
    assert(reg[0x30908 / 4] == 20);
    assert(reg[0x28818 / 4] == 0x43f);
    assert(reg[0x28810 / 4] == 1u << 24);
    assert(reg[0x28814 / 4] == 0x80002);
    assert(reg[0x28644 / 4] == 1u << 10);
    assert(fp(0x2843c) == 640 && fp(0x28440) == 740);
    assert(fp(0x28444) == -360 && fp(0x28448) == 664);
    assert(fp(0x2844c) == -0.25f && fp(0x28450) == 0.50f);
    assert((reg[0xb128 / 4] & 63) == 10);
    assert(reg[0xb12c / 4] == 1u << 27);
    assert(reg[0xb1ac / 4] == 0x1234abcd);

    s.vs_vgprs = 256;
    s.vs_user_count = 8;
    s.vs_user[7] = 0xdeadbeef;
    s.half_z = true;
    s.cull = abi::PipeCull::kFront;
    s.front_ccw = false;
    s.flat_first = true;
    s.vertices = 8;
    s.prim = abi::PipePrim::kQuads;
    decode(s, reg);
    assert(reg[0x30908 / 4] == 19);
    assert(reg[0x28810 / 4] == 0x1080000);
    assert(reg[0x28814 / 4] == 5);
    assert(fp(0x2844c) == -0.50f && fp(0x28450) == 0.75f);
    assert((reg[0xb128 / 4] & 63) == 31);
    assert(reg[0xb12c / 4] == 16 && reg[0xb14c / 4] == 0xdeadbeef);
    // InstanceID in v3: VGPR_COMP_CNT 3.
    s.instance_id = true;
    decode(s, reg);
    assert((reg[0xb128 / 4] & (3u << 24)) == 3u << 24 && (reg[0xb128 / 4] & 63) == 31);
    s.instance_id = false;

    s.vertices = 5;
    assert(!emit_draw(words, kDrawMaxDw, s));
    s.prim = abi::PipePrim::kQuadStrip;
    assert(!emit_draw(words, kDrawMaxDw, s));
    s.prim = abi::PipePrim::kLines;
    assert(!emit_draw(words, kDrawMaxDw, s));
    s.prim = abi::PipePrim::kPolygon;
    s.flat_first = false;
    decode(s, reg);
    assert(reg[0x30908 / 4] == 21 && reg[0x28814 / 4] == 5);
    s.prim = abi::PipePrim::kTriangleFan;
    decode(s, reg);
    assert(reg[0x30908 / 4] == 5);
    s.prim = abi::PipePrim::kTriangleStrip;
    decode(s, reg);
    assert(reg[0x30908 / 4] == 6);

    // An auto draw between two 32-bit draws must not inherit index state
    // or suppress its reprogramming. Test the last valid halfword address.
    s.index_mc = 0x111234001004;
    s.index_bytes = 4;
    decode(s, reg);
    assert(reg[0x3090c / 4] == 1);
    bad = s;
    bad.index_mc = bad.index_bytes = 0;
    decode(bad, reg);
    assert(!reg[0x3090c / 4]);
    decode(s, reg);
    assert(reg[0x3090c / 4] == 1);
    s.index_bytes = 2;
    s.index_mc = (1ull << 48) - s.vertices * 2;
    decode(s, reg);
    assert(!reg[0x3090c / 4]);
    bad = s;
    bad.index_mc += 2;
    assert(!emit_draw(words, kDrawMaxDw, bad));
    bad.index_mc = 0;
    assert(!emit_draw(words, kDrawMaxDw, bad));
    bad.index_mc = 0x111234001003;
    assert(!emit_draw(words, kDrawMaxDw, bad));
    bad.index_mc--;
    bad.index_bytes = 4;
    assert(!emit_draw(words, kDrawMaxDw, bad));
    bad.index_bytes = 1;
    assert(!emit_draw(words, kDrawMaxDw, bad));
    bad.index_bytes = 0;
    assert(!emit_draw(words, kDrawMaxDw, bad));

    bad = s;
    bad.vs_user_count = 33;
    assert(!emit_draw(words, kDrawMaxDw, bad));
    bad = s;
    bad.vs_vgprs = 257;
    assert(!emit_draw(words, kDrawMaxDw, bad));
    bad.vs_vgprs = 0;
    assert(!emit_draw(words, kDrawMaxDw, bad));
    bad = s;
    bad.vp_h = 0;
    assert(!emit_draw(words, kDrawMaxDw, bad));
    bad.vp_h = 32768;
    assert(!emit_draw(words, kDrawMaxDw, bad));
    bad = s;
    bad.vp_near = __builtin_nanf("");
    assert(!emit_draw(words, kDrawMaxDw, bad));
}
// GFX11 NGG passthrough with the attribute ring and the changed CB/DB fields.
void packets11() {
    DrawState s{.isa = Isa::kGfx11};
    s.width = s.x1 = 64;
    s.height = s.y1 = 64;
    s.pitch = 256;
    s.vs = 0x111234000000;
    s.ps = 0x111234000200;
    s.color = 0x111234001000;
    s.depth = 0x111235000000;
    s.attr_ring = 0x111240000000;
    s.vertices = 3;
    s.depth_write = true;
    for (uint32_t i = 0; i < 4; ++i) s.vs_user[i] = 0x100 + i;
    uint32_t reg[kRegEnd / 4]{};
    decode(s, reg);
    auto r = [&](uint32_t a) { return reg[a / 4]; };
    assert(r(0x28b54) == ((2u << 3) | (1u << 13) | (2u << 15) | (1u << 22) | (1u << 25) | (1u << 26)));
    assert(r(0xb320) == 0x12340000 && r(0xb324) == 0x11);
    assert((r(0xb228) & 63) == 1 && !(r(0xb228) >> 29) && (r(0xb228) & (3u << 25)) == 3u << 25);
    assert(r(0xb22c) == 16 && r(0xb204) == 1 && r(0xb21c) == 0x3fffff);
    // InstanceID in v8: ES_VGPR_COMP_CNT 3, GS_VGPR_COMP_CNT stays 0.
    s.instance_id = true;
    decode(s, reg);
    assert(r(0xb22c) == (16u | 3u << 16) && !(r(0xb228) >> 29));
    s.instance_id = false;
    decode(s, reg);
    for (uint32_t i = 0; i < 4; ++i) assert(r(0xb230 + 4 * i) == 0x100 + i);
    assert(r(0xb240) == 0x40000000 && r(0xb244) == 0xc0101112 && r(0xb248) == ~0u && r(0xb24c) == 0x43ffac);
    assert(r(0x31110) == 0x12355123 && r(0x31114) == 0x1544d);
    assert(r(0x31118) == 0x11124000 && r(0x3111c) == 0x20015);
    assert(r(0x3096c) == (128u | (128u << 9) | (252u << 21)) && r(0x30998) == 2);
    assert(r(0x28708) == 1 && r(0x287fc) == 128 && r(0x28b4c) == 1 && r(0x28838) == 30u << 2);
    assert(r(0x286c4) == 0 && r(0x286d8) == 0x8001 && r(0xb01c) == 0x7fffff);
    assert(r(0x28c70) == (10u | (1u << 11) | (1u << 15) | (1u << 17)) && r(0x28ee0) == 1u << 24);
    assert(r(0x28040) == ((24u << 4) | 3u | (1u << 20)));
    assert(r(0x28c48) == (16u | (1023u << 16)) && r(0x28c50) == 16);
    // Registers without a GFX11 counterpart, and the legacy VS.
    static constexpr uint32_t kGone[] = {0x28038u, 0x2803cu, 0x28c58u, 0xb104u, 0xb118u, 0xb11cu, 0xb120u, 0xb124u, 0xb128u, 0xb12cu, 0xb130u, 0xb1c0u};
    for (uint32_t a : kGone)
        assert(!r(a));

    uint32_t words[kDrawMaxDw]{};
    auto bad = s;
    bad.instance_id = true, bad.vs_vgprs = 8;
    assert(!emit_draw(words, kDrawMaxDw, bad));
    bad.vs_vgprs = 9;
    assert(emit_draw(words, kDrawMaxDw, bad));
    bad = s;
    bad.attr_ring = 0;
    assert(!emit_draw(words, kDrawMaxDw, bad));
    bad.attr_ring = s.attr_ring + 0x8000;
    assert(!emit_draw(words, kDrawMaxDw, bad));
    bad.attr_ring = (1ull << 48) - 0x10000;
    assert(!emit_draw(words, kDrawMaxDw, bad));
    bad = s;
    bad.vs_user_count = 5;
    assert(!emit_draw(words, kDrawMaxDw, bad));
    bad = s;
    bad.vs_vgprs = 5;
    assert(!emit_draw(words, kDrawMaxDw, bad));
    bad = s;
    bad.isa = Isa::kGfx101;
    assert(!emit_draw(words, kDrawMaxDw, bad));
}
// Compiled pixel shader interface, MRT formats, blending and draw parameters.
void general(Isa isa) {
    DrawState s{.isa = isa};
    s.width = s.x1 = 100;
    s.height = s.y1 = 50;
    s.vs = 0x111234000000;
    s.ps = 0x111234000200;
    s.attr_ring = 0x111240000000;
    s.vertices = 6;
    s.ntargets = 3;
    s.targets[0] = {.mc = 0x111234010000, .pitch = 512, .blend = 0x40050504, .format = 16, .number = 0,
                    .swap = 1, .bytes = 2, .mask = 7};
    s.targets[2] = {.mc = 0x111234020000, .pitch = 1792, .blend = 0, .format = 14, .number = 7,
                    .swap = 0, .bytes = 16, .mask = 15};
    s.blend_color[1] = 0.5f;
    s.rop3 = 0x66;
    s.ps_general = true;
    s.ps_vgprs = 41;
    s.ps_input_ena = 0x302;
    s.col_format = 0x904;
    s.z_format = 1;
    s.db_shader = 0x41;
    s.shader_mask = 0xf0f;
    s.vs_params = s.ps_params = 2;
    s.ps_input_cntl[0] = 0;
    s.ps_input_cntl[1] = 0x20 | (1u << 8);
    s.base_vertex = -3;
    s.instances = 4;
    s.restart = true;
    s.restart_index = 0xffff;
    s.index_mc = 0x111234003000;
    s.index_bytes = 2;
    uint32_t reg[kRegEnd / 4]{};
    decode(s, reg);
    auto r = [&](uint32_t a) { return reg[a / 4]; };
    const uint32_t fmt = is_gfx11_plus(isa) ? 0 : 2;
    assert(r(0x28c60) == 0x12340100 && r(0x28c70) == ((16u << fmt) | (1u << 11) | (1u << 15) | (1u << 17)));
    assert(r(0x28ec0) == ((255u << 14) | 49u) && r(0x28780) == (0x40050504u | (is_gfx11_plus(isa) ? 1u << 31 : 0u)));
    assert(r(0x28c60 + 0x78) == 0x12340200 && r(0x28e48) == 0x11);
    assert(r(0x28c70 + 0x78) == ((14u << fmt) | (7u << 8) | (1u << 17) | (1u << 18)));
    assert(r(0x28ec8) == ((111u << 14) | 49u) && !r(0x28c70 + 0x3c) && !r(0x28c70 + 0x3c * 7));
    assert(r(0x28238) == 0xf07 && r(0x2823c) == 0xf0f && r(0x28418) == 0x3f000000);
    assert(r(0x28808) == ((0x66u << 16) | (1u << 4) | 1u));
    assert((r(0xb028) & 63) == 5 && r(0x286cc) == 0x302 && r(0x286d0) == 0x302);
    const uint32_t db15 = is_gfx11_plus(isa) ? 0u : 1u << 15;
    assert(r(0x28714) == 0x904 && r(0x28710) == 1 && r(0x2880c) == (0x41u | (1u << 4) | (1u << 11) | db15));
    assert(r(0x286c4) == 2 && r(0x28644) == 0 && r(0x28648) == 0x120 && r(0x286d8) == 0x8002);
    assert(r(0x2840c) == 0xffff);
    if (is_gfx11_plus(isa)) assert(r(0xb244) == (0x1112u | (32u << 16) | (3u << 30)));
    // EARLY_Z_THEN_LATE_Z without kill or Z export too, as radv (LATE_Z only for memory writes).
    s.db_shader = 0;
    decode(s, reg);
    assert(r(0x2880c) == ((1u << 4) | (1u << 11) | db15));
    s.db_shader = 0x41;

    uint32_t words[kDrawMaxDw]{};
    auto bad = s;
    bad.targets[2].pitch = 1600 + 256;
    assert(!emit_draw(words, kDrawMaxDw, bad));
    bad = s;
    bad.targets[0].bytes = 3;
    assert(!emit_draw(words, kDrawMaxDw, bad));
    bad = s;
    bad.targets[0].mc += 64;
    assert(!emit_draw(words, kDrawMaxDw, bad));
    bad = s;
    bad.ntargets = 9;
    assert(!emit_draw(words, kDrawMaxDw, bad));
    bad = s;
    bad.instances = 0;
    assert(!emit_draw(words, kDrawMaxDw, bad));
    bad = s;
    bad.ps_params = 33;
    assert(!emit_draw(words, kDrawMaxDw, bad));
}

void tess_and_gs() {
    DrawState base;
    base.width = base.x1 = 256;
    base.height = base.y1 = 256;
    base.pitch = 1024;
    base.color = 0x111234001000;
    base.vs = 0x111234000000;
    base.ps = 0x111234000200;
    base.vs_vgprs = 32;
    base.ps_vgprs = 16;

    // 1. GFX10.3 native HW tessellation only (merged LS-HS + TES as VS).
    DrawState ts = base;
    ts.prim = abi::PipePrim::kPatches;
    ts.vertices = 3;
    ts.tess = true;
    ts.hs = 0x111234000400;
    ts.hs_vgprs = 32;
    ts.hs_lds_bytes = 1536; // rounds to 2048 -> lds_gran = 4
    ts.hs_user_count = 8;
    ts.hs_user[6] = 0xdeadbeef;
    ts.vs_user_count = 8;
    ts.ls_hs_config = 10u | (3u << 8) | (3u << 14);
    ts.tf_param = 1u | (2u << 2) | (2u << 5);
    ts.tess_rings_init = true;
    ts.tf_ring_mc = 0x111235080000;
    ts.tf_ring_dw = 32768;
    ts.hs_offchip_param = 15;
    uint32_t reg[kRegEnd / 4]{};
    uint32_t events = 0, gsvs_ring = 0;
    decode(ts, reg, &events, &gsvs_ring);
    auto r = [&](uint32_t a) { return reg[a / 4]; };
    assert(events == 2); // VS_PARTIAL_FLUSH + VGT_FLUSH
    assert(r(0x30938) == 32768 && r(0x3093c) == 15);
    assert(r(0x30940) == 0x12350800 && r(0x30984) == 0x11);
    assert(r(0xb520) == 0x12340004 && r(0xb524) == 0x11);
    assert((r(0xb428) & 63u) == 3 && ((r(0xb428) >> 28) & 3u) == 2 && ((r(0xb428) >> 24) & 7u) == 7);
    assert(r(0xb42c) == ((8u << 1) | (1u << 7) | (4u << 18)));
    assert(r(0xb448) == 0xdeadbeef);
    assert(r(0x28b58) == ts.ls_hs_config && r(0x28b6c) == ts.tf_param);
    assert(r(0x28a18) == 0x42800000u && r(0x28a1c) == 0u);
    assert(((r(0xb128) >> 24) & 3u) == 3 && (r(0xb12c) & (1u << 7))); // TES in VS: VGPR_COMP_CNT=3, OC_LDS_EN
    assert(r(0x28b54) == (1u | (1u << 2) | (1u << 6) | (1u << 8) | (2u << 15) | (1u << 21) | (1u << 23)));
    assert(r(0x30908) == 9); // DI_PT_PATCH
    assert(r(0x3096c) == (10u | (256u << 9) | (1u << 18)));

    // 2. GFX10.3 native HW geometry shader only (merged ES-GS + Copy VS) with adjacency prims.
    DrawState gs = base;
    gs.prim = abi::PipePrim::kTrianglesAdj;
    gs.vertices = 6;
    gs.gs = true;
    gs.esgs = 0x111234000800;
    gs.gs_vgprs = 48;
    gs.gs_lds_bytes = 2048;
    gs.gs_user_count = 8;
    gs.gs_user[7] = 0xcafebabe;
    gs.gs_onchip_cntl = 30u | (30u << 11) | (30u << 22);
    gs.gs_out_prim = 2; // tristrip
    gs.esgs_itemsize = 8;
    gs.gsvs_itemsize = 24;
    gs.gs_vert_itemsize = 8;
    gs.gs_max_vert_out = 3;
    gs.gs_rings_init = true;
    gs.gsvs_ring_size = 8192; // 2 MiB / 256
    gs.vs_user_count = 2;
    decode(gs, reg, &events, &gsvs_ring);
    assert(events == 2 && gsvs_ring == 8192);
    assert(r(0xb320) == 0x12340008 && r(0xb324) == 0x11);
    assert((r(0xb228) & 63u) == 5 && ((r(0xb228) >> 25) & 7u) == 7 && ((r(0xb228) >> 29) & 3u) == 3);
    assert(r(0xb22c) == ((8u << 1) | (3u << 16) | (4u << 19))); // no OC_LDS_EN without tess
    assert(r(0xb24c) == 0xcafebabe);
    assert(r(0x28a40) == (3u | (3u << 4) | (1u << 20) | (1u << 21)));
    assert(r(0x28a44) == gs.gs_onchip_cntl && r(0x28a6c) == 2u && r(0x28a84) == 1u);
    assert(r(0x28aac) == 8 && r(0x28ab0) == 24);
    assert(r(0x28a60) == 24 && r(0x28a64) == 24 && r(0x28a68) == 24);
    assert(r(0x28b5c) == 8 && r(0x28b60) == 0 && r(0x28b64) == 0 && r(0x28b68) == 0);
    assert(r(0x28b38) == 3 && r(0x28a5c) == 2 && r(0x28b90) == 0);
    assert(r(0x30904) == 8192); // VGT_GSVS_RING_SIZE
    assert(!(r(0xb12c) & (1u << 7))); // Copy VS: no OC_LDS_EN
    assert(r(0x28b54) == ((2u << 3) | (1u << 5) | (2u << 6) | (2u << 15) | (1u << 22) | (1u << 23)));
    assert(r(0x30908) == 12); // DI_PT_TRILIST_ADJ
    assert(r(0x3096c) == (30u | (256u << 9)));
    gs.prim = abi::PipePrim::kLinesAdj;
    gs.vertices = 4;
    gs.gs_rings_init = false;
    decode(gs, reg, &events);
    assert(events == 0 && r(0x30908) == 10); // DI_PT_LINELIST_ADJ

    // 3. Combined GFX10.3 Tessellation + Geometry Shader (LS-HS + ES(TES)-GS + Copy VS).
    DrawState tg = ts;
    tg.gs = true;
    tg.esgs = gs.esgs;
    tg.gs_vgprs = gs.gs_vgprs;
    tg.gs_lds_bytes = gs.gs_lds_bytes;
    tg.gs_user_count = 8;
    tg.gs_onchip_cntl = gs.gs_onchip_cntl;
    tg.gs_out_prim = 2;
    tg.esgs_itemsize = 8;
    tg.gsvs_itemsize = 24;
    tg.gs_vert_itemsize = 8;
    tg.gs_max_vert_out = 3;
    tg.gs_rings_init = true;
    tg.gsvs_ring_size = 8192;
    tg.vs_user_count = 2;
    decode(tg, reg, &events, &gsvs_ring);
    assert(events == 2 && gsvs_ring == 8192);
    assert(r(0xb22c) == ((8u << 1) | (1u << 18) | (3u << 16) | (4u << 19))); // OC_LDS_EN on ES-GS when TES+GS
    assert(!(r(0xb12c) & (1u << 7))); // Copy VS does NOT set OC_LDS_EN
    assert(r(0x28b54) == (1u | (1u << 2) | (1u << 3) | (1u << 5) | (2u << 6) | (1u << 8) |
                          (2u << 15) | (1u << 21) | (1u << 22) | (1u << 23)));

    // vksuite geometry-rows has one point, 32 invocations and 32 vertices per invocation.
    auto rows = gs;
    rows.prim = abi::PipePrim::kPoints;
    rows.vertices = 1;
    rows.gs_invocations = rows.gs_max_vert_out = 32;
    rows.gs_onchip_cntl = 32u | (1u << 11) | (32u << 22);
    rows.gsvs_itemsize = 8u * 32u;
    decode(rows, reg);
    assert(r(0x28b90) == (1u | (32u << 2)) && r(0x28b38) == 32);
    assert(r(0x28ab0) == 256 && r(0x28a5c) == 2 && r(0x3096c) == (1u | (256u << 9)));

    // 4. Reject invalid GS states.
    uint32_t words[kDrawMaxDw]{};
    auto bad = gs;
    bad.gs_invocations = 33;
    assert(!emit_draw(words, kDrawMaxDw, bad));
    bad.gs_invocations = 0;
    assert(!emit_draw(words, kDrawMaxDw, bad));
    bad = gs;
    bad.esgs = 0;
    assert(!emit_draw(words, kDrawMaxDw, bad));
    bad = gs;
    bad.gs_max_vert_out = 1025;
    assert(!emit_draw(words, kDrawMaxDw, bad));
    bad = gs;
    bad.gs_out_prim = 3;
    assert(!emit_draw(words, kDrawMaxDw, bad));
    bad = gs;
    bad.gs_rings_init = true;
    bad.gsvs_ring_size = 0;
    assert(!emit_draw(words, kDrawMaxDw, bad));
}
} // namespace

int main() {
    tiling();
    packets();
    packets11();
    general(Isa::kGfx103);
    general(Isa::kGfx11);
    general(Isa::kGfx12);
    tess_and_gs();
    std::puts("RDNA draw tests passed");
}
