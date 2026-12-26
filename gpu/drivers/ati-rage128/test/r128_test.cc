// Host test of the ATI Rage 128 driver: the CCE packets and registers it sends to a model of the card give the pictures
// the software pipe draws from the same state and triangles; modes, DAC, cursor and DDC against the model's registers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#define main fixed_main
#include "gpu-srv/test/fixed_test.cc"
#undef main
#include "drivers/ati-rage128/driver.cc"
#include "drivers/ati-rage128/r128_display.cc"
#include "drivers/ati-rage128/r128_2d.cc"
#include "drivers/ati-rage128/r128_3d.cc"
#include "drivers/ati-rage128/test/emu.h"
#include "drivers/common/test/fixed_driver.h"

#include <map>

extern "C" {
char __user_image_end[16]; // for the probe, which is not part of this test
}

static emu::Card g_emu;

namespace fb::r128 {
uint32_t r32(uintptr_t, uintptr_t off) { return g_emu.read(static_cast<uint32_t>(off)); }
void w32(uintptr_t, uintptr_t off, uint32_t v) { g_emu.write(static_cast<uint32_t>(off), v); }
uint8_t r8(uintptr_t, uintptr_t off) { return g_emu.read8(static_cast<uint32_t>(off)); }
void w8(uintptr_t, uintptr_t off, uint8_t v) { g_emu.write8(static_cast<uint32_t>(off), v); }
} // namespace fb::r128

namespace {

namespace R = fb::r128;
using R::g_r128;

enum CardKind { kPro, kPlain, kProTiles, kRegisters, kCards };
const char* const kName[kCards] = {"Rage 128 Pro", "Rage 128", "Rage 128 Pro, tiles", "Rage 128 Pro, registers"};
constexpr uint16_t kDevice[kCards] = {0x5046, 0x5245, 0x5046, 0x5046};
constexpr uint32_t kDmaPa = 0x01000000, kVram = 16u << 20, kHeapAt = 14u << 20;
alignas(32768) uint8_t g_dma[abi::kDmaAllocMaxPages * 4096];

bool alpha_fmt(PipeFmt f) { return f != PipeFmt::kB5G6R5Unorm; }

// gpu-srv's offscreen memory for the driver: first fit above the test's surfaces
std::map<uint64_t, uint64_t> g_free; // offset, bytes
bool vram_take(fb::FbDev*, uint64_t bytes, uint64_t align, uint64_t& off) {
    for (auto it = g_free.begin(); it != g_free.end(); ++it) {
        const uint64_t at = (it->first + align - 1) & ~(align - 1), end = it->first + it->second;
        if (at + bytes > end) continue;
        const uint64_t lo = it->first;
        g_free.erase(it);
        if (at > lo) g_free[lo] = at - lo;
        if (at + bytes < end) g_free[at + bytes] = end - at - bytes;
        off = at;
        return true;
    }
    return false;
}
void vram_give(fb::FbDev*, uint64_t off, uint64_t bytes) {
    g_free[off] = bytes;
    for (auto it = g_free.begin(); it != g_free.end();) {
        auto next = std::next(it);
        if (next != g_free.end() && it->first + it->second == next->first) it->second += next->second, g_free.erase(next);
        else ++it;
    }
}

P::Surface g_trace_col, g_trace_z;

// R128_TRACE="<card>, scene <n>" prints the triangles of that scene and where card and software differ
void trace_map() {
    const auto hw = pixels(g_trace_col, true), sw = pixels(g_trace_col, false);
    const auto hz = pixels(g_trace_z, true), sz = pixels(g_trace_z, false);
    for (uint32_t y = 0; y < kH; y += 2) {
        bool any = false;
        std::string row;
        for (uint32_t x = 0; x < kW; x += 2) {
            const uint32_t i = y * kW + x;
            const bool dc = hw[i] != sw[i], dz = !hz.empty() && hz[i] != sz[i];
            row += dc && dz ? 'B' : dc ? 'C' : dz ? 'Z' : hw[i] ? '#' : '.';
            any |= hw[i] || dc || dz;
        }
        if (any) printf("%3u %s\n", y, row.c_str());
    }
    for (uint32_t i = 0; i < kW * kH; ++i)
        if (hw[i] != sw[i] || (!hz.empty() && hz[i] != sz[i])) printf("  %u,%u: %08x %08x z %08x %08x\n", i % kW, i / kW, hw[i], sw[i], hz.empty() ? 0 : hz[i], hz.empty() ? 0 : sz[i]);
}

// A random scene the card draws without notes (see the notes of prepare())
void scene(P::State& st, P::Fixed& f) {
    const char* tr = getenv("R128_TRACE");
    g_emu.trace = tr && g_where == tr;
    g_trace_col = st.color[0], g_trace_z = st.zs;
    const uint32_t units = fb::tnl::tex_units(st);
    for (uint32_t u = 0; u < 2; ++u) {
        if (!(units >> u & 1)) continue;
        abi::PipeTexEnv& e = f.unit[u].env;
        // libGL's environments of an RGB texture keep the fragment's alpha (GL 2.1 table 3.22)
        if (!alpha_fmt(st.tex[1][u].tex.fmt) && !e.shift_a)
            e.op_a = static_cast<uint32_t>(PipeEnvOp::kReplace), e.src_a[0] = static_cast<uint32_t>(PipeEnvSrc::kPrevious),
            e.operand_a[0] = static_cast<uint32_t>(PipeEnvOperand::kAlpha);
    }
    // one level of detail bias for both units
    if (units == 3) st.tex[1][1].samp.lod_bias = st.tex[1][0].samp.lod_bias;
}

bool fragment(const P::State&, uint32_t, const emu::Color&, const emu::Color*, emu::Color&) { return false; }

void open_card(CardKind k) {
    g_emu = emu::Card{};
    g_emu.vram.assign(kVram, 0), std::fill(g_vram.begin(), g_vram.end(), 0), memset(g_dma, 0, sizeof(g_dma));
    g_emu.dma = g_dma, g_emu.dma_pa = kDmaPa, g_emu.dma_bytes = sizeof(g_dma);
    g_emu.error = [](const std::string& s) { check(false, "card: %s (%s)", s.c_str(), g_where.c_str()); };
    g_emu.reg[emu::Card::kConfigMemsize / 4] = kVram;
    g_free.clear(), g_free[kHeapAt] = kVram - R::kCursorBytes - kHeapAt;
    R::R128Dev& m = g_r128;
    m = R::R128Dev{};
    m.mmio = 0x1000, m.device_id = kDevice[k];
    m.base.name = R::identify(m, m.device_id);
    g_emu.plain = m.chip == R::Chip::kPlain;
    m.base.pixels = reinterpret_cast<volatile uint32_t*>(g_emu.vram.data()), m.base.vram_bytes = kVram - R::kCursorBytes, m.cursor_off = kVram - R::kCursorBytes;
    m.base.width = kW, m.base.height = kH, m.base.pitch = kW * 4;
    m.base.vram_take = vram_take, m.base.vram_give = vram_give;
    m.base.mode_missing = [](const fb::FbDev* d, const char* s) { // R128_NOTES=1 lists them
        if (getenv("R128_NOTES")) printf("note: %s (%s)\n", s, g_where.c_str());
        on_missing(d, s);
    };
    m.tile_color = k == kProTiles;
    (void)m.base.set_depth(32);
    check(R::batch_init(m), "batch");
    if (k != kRegisters) {
        m.dma_va = reinterpret_cast<uintptr_t>(g_dma), m.dma_pa = kDmaPa, m.dma_bytes = sizeof(g_dma);
        check(R::dma_layout(m) && m.ucode.resize(R::kUcodeWords * 2u), "bus master layout");
        for (uint32_t i = 0; i < m.ucode.size(); ++i) m.ucode[i] = i * 0x9e3779b9u;
        check(R::cce_start(m) && g_emu.cce_running(), "CCE start");
    }
    R::engine_init(&m), R::init_hooks(m);
    m.base.draw_tris = [](fb::FbDev* d, const P::State& st, const fb::tnl::Batch& b) {
        if (g_emu.trace)
            for (uint32_t i = 0; i < b.verts; ++i) {
                const float* v = b.data + size_t{i} * b.stride;
                printf("  batch %u: %.4f %.4f z %.7f rhw %g\n", i, v[0], v[1], v[2], v[3]);
            }
        return R::draw_tris(d, st, b);
    };
    g_rig.name = kName[k], g_rig.dev = &m.base, g_rig.vram = &g_emu.vram;
    g_rig.caps = {};
    if (m.base.pipe_caps) m.base.pipe_caps(dev(), g_rig.caps);
    g_rig.units = 2, g_rig.cube_levels = false, g_rig.lod_clamps = g_rig.lod_bias = true, g_rig.stipple4 = false;
    g_rig.bias_below = g_rig.bias_above = 128;
    g_rig.classics = 1u << kModulateEnv | 1u << kReplaceEnv | 1u << kDecal | 1u << kAddEnv | (m.chip == R::Chip::kPlain ? 0u : 1u << kBlendEnv);
    g_rig.one_env_color = true, g_rig.tiled_color = m.tile_color;
    g_rig.subpixel = 16, g_rig.in_range = true, g_rig.scene = scene;
    g_rig.subpixel_bits = 4, g_rig.subpixel_floor = true; // the setup truncates vertices to 1/16 pixel
    g_rig.open = [k] { open_card(k); }, g_rig.fragment = fragment, g_rig.old_hooks = nullptr;
    g_rig.finish = [] {
        R::hw_wait_idle(dev());
        if (g_emu.trace) trace_map(), g_emu.trace = false;
        check(g_emu.clean(), "%s: the pixel cache was not flushed", g_where.c_str());
    };
    g_rig.counts = [] {
        char s[140];
        auto n = [](uint64_t v) { return static_cast<unsigned long>(v); };
        snprintf(s, sizeof(s), "%lu triangles, %lu kicks, %lu fills, %lu copies, %lu expansions", n(g_emu.triangles), n(g_emu.kicks), n(g_emu.fills), n(g_emu.blits),
                 n(g_emu.expands));
        return std::string(s);
    };
}

// Texture environments the driver takes as exact give what GL gives, through the model's combiners
void test_combine(CardKind card, uint32_t rounds) {
    open_card(card);
    g_where = std::string(kName[card]) + ", texture environments";
    static constexpr PipeFmt kFmts[4] = {PipeFmt::kB8G8R8A8Unorm, PipeFmt::kB5G6R5Unorm, PipeFmt::kB4G4R4A4Unorm, PipeFmt::kB5G5R5A1Unorm};
    P::Texture tex[4];
    for (uint32_t i = 0; i < 4; ++i) tex[i] = make_texture(PipeTexTarget::k2D, 8, 8, kFmts[i], 1, kTexAt + i * kTexRoom);
    auto f = std::make_unique<P::Fixed>();
    uint32_t exact = 0, seen = 0, classic_exact[2][kClassics] = {};
    for (uint32_t round = 0; round < rounds; ++round) {
        std::unique_ptr<P::State> st(new_state(*f));
        *f = {};
        st->ncolor = 1, st->color[0] = window(PipeFmt::kB8G8R8A8Unorm, kColorAt);
        const uint32_t units = 1 + rnd(3);
        Classic kinds[2] = {kModulateEnv, kModulateEnv};
        rand_reg(f->unit[0].env.constant);
        for (uint32_t u = 0; u < 2; ++u) {
            if (!(units >> u & 1)) continue;
            f->unit[u].flags = abi::kPipeEnvEnable;
            kinds[u] = static_cast<Classic>(rnd(kClassics));
            classic_env(f->unit[u].env, kinds[u], units);
            if (one_in(3)) f->unit[u].env.op_a = static_cast<uint32_t>(PipeEnvOp::kReplace), f->unit[u].env.src_a[0] = rnd(4);
            if (one_in(2)) memcpy(f->unit[u].env.constant, f->unit[0].env.constant, sizeof(f->unit[0].env.constant));
            else rand_reg(f->unit[u].env.constant);
            st->tex[1][u].tex = tex[rnd(4)], st->tex[1][u].samp.mip = abi::PipeMipFilter::kNone;
            st->tex[1][u].samp.min = st->tex[1][u].samp.mag = abi::PipeFilter::kLinear;
        }
        R::Draw d;
        bool failed;
        fb::tnl::Batch b{};
        g_notes.clear();
        const bool drawn = R::prepare(&g_r128, *st, b, d, failed);
        ++seen;
        if (!drawn || !g_notes.empty()) continue;
        ++exact;
        if (units != 2) ++classic_exact[units == 3][kinds[0]];
        const emu::Color primary = random_color();
        emu::Color t[2] = {random_color(), random_color()}, want = primary;
        for (uint32_t u = 0; u < 2; ++u) {
            if (!alpha_fmt(st->tex[1][u].tex.fmt)) t[u].c[3] = 1;
            if (!(units >> u & 1)) continue;
            emu::Color src[8 + soft::kUnits] = {t[u], emu::unpack(argb(f->unit[u].env.constant)), primary, want};
            src[8] = t[0], src[9] = t[1];
            emu::Color o;
            for (int k = 0; k < 4; ++k) o.c[k] = env_gl(f->unit[u].env, k, src);
            want = o;
        }
        // the hardware units in order, a texture without alpha has none for the combiners
        emu::Color got = primary;
        const emu::Color cc = emu::unpack(d.r[R::kConst]);
        for (uint32_t k = 0; k < d.n; ++k) {
            const uint32_t gl = d.unit[k].gl;
            emu::Color tx = t[gl];
            if (!alpha_fmt(st->tex[1][gl].tex.fmt)) tx.c[3] = -1;
            got = g_emu.combine(d.r[k ? R::kT1Comb : R::kT0Comb], k, tx, primary, got, cc);
        }
        double err = 0;
        for (int k = 0; k < 4; ++k) err = std::max(err, std::fabs(got.c[k] - want.c[k]));
        // the constant colour goes through 8 bits
        if (!check(err < 1.5 / 255, "units %u, environments %u %u, formats %u %u: error %g", units, kinds[0], kinds[1], static_cast<uint32_t>(st->tex[1][0].tex.fmt),
                   static_cast<uint32_t>(st->tex[1][1].tex.fmt), err))
            for (uint32_t u = 0; u < 2; ++u) {
                const abi::PipeTexEnv& e = f->unit[u].env;
                printf("  unit %u: rgb %u (%u %u %u / %u %u %u) alpha %u (%u %u %u / %u %u %u) shift %u %u\n", u, e.op_rgb, e.src_rgb[0], e.src_rgb[1], e.src_rgb[2], e.operand_rgb[0],
                       e.operand_rgb[1], e.operand_rgb[2], e.op_a, e.src_a[0], e.src_a[1], e.src_a[2], e.operand_a[0], e.operand_a[1], e.operand_a[2], e.shift_rgb, e.shift_a);
            }
    }
    check(classic_exact[0][kModulateEnv] && classic_exact[0][kReplaceEnv] && classic_exact[0][kDecal] && classic_exact[0][kAddEnv], "single texture environments exact");
    check(classic_exact[1][kModulateEnv] && classic_exact[1][kReplaceEnv], "two texture environments exact");
    check(card == kPlain ? !classic_exact[0][kBlendEnv] : classic_exact[0][kBlendEnv] != 0, "GL_BLEND on the Pro only");
    printf("%s: %u of %u texture environments exact\n", kName[card], exact, seen);
}

// Notes for what the card has not, the triangles drawn nearest to it
void test_notes() {
    open_card(kPro);
    const P::Texture mip = make_texture(PipeTexTarget::k2D, 32, 32, PipeFmt::kB8G8R8A8Unorm, 6, kTexAt);
    const P::Texture npot = make_texture(PipeTexTarget::k2D, 24, 16, PipeFmt::kB8G8R8A8Unorm, 1, kTexAt + kTexRoom);
    auto tris = [] { return g_emu.triangles; };
    expect_note("blend equation", nullptr, tris, [](P::State& s, P::Fixed&) { s.blend[0].eq_rgb = s.blend[0].eq_a = abi::PipeBlendEq::kMin; });
    expect_note("blend factor", nullptr, tris, [](P::State& s, P::Fixed&) { s.blend[0].src_rgb = s.blend[0].src_a = abi::PipeBlendFactor::kConstColor; });
    expect_note("separate alpha blending", nullptr, tris, [](P::State& s, P::Fixed&) { s.blend[0].src_a = abi::PipeBlendFactor::kZero; });
    expect_note("logic op", nullptr, tris, [](P::State& s, P::Fixed&) { s.blend[0].logic = true, s.blend[0].logic_op = abi::PipeLogicOp::kXor; });
    expect_note("polygon stipple", nullptr, tris, [](P::State& s, P::Fixed&) { s.rs.flags |= abi::kPipeRsPolyStipple; });
    expect_note("two-sided stencil", nullptr, tris, [](P::State& s, P::Fixed&) { s.ds.stencil = true, s.ds.back.ref = 3; });
    expect_note("LOD bias", &mip, tris, [](P::State& s, P::Fixed&) { s.tex[1][0].samp.lod_bias = 3, s.tex[1][0].samp.mip = abi::PipeMipFilter::kNearest; });
    expect_note("LOD clamps between levels", &mip, tris, [](P::State& s, P::Fixed&) {
        s.tex[1][0].samp.mip = abi::PipeMipFilter::kLinear, s.tex[1][0].samp.min_lod = 0.5f;
    });
    expect_note("texture environment", &mip, tris, [](P::State&, P::Fixed& f) { f.unit[0].env.op_rgb = static_cast<uint32_t>(PipeEnvOp::kDot3Rgb); });
    expect_note("texture wrap mode", &mip, tris, [](P::State& s, P::Fixed&) { s.tex[1][0].samp.wrap[0] = abi::PipeWrap::kClampToBorder; });
    expect_note("texture swizzle", &mip, tris, [](P::State& s, P::Fixed&) { s.tex[1][0].tex.swizzle[0] = 2; });
    // two units: the state alone
    auto two = [&mip](const char* name, auto&& set) {
        auto f = std::make_unique<P::Fixed>();
        std::unique_ptr<P::State> st(new_state(*f));
        st->ncolor = 1, st->color[0] = window(PipeFmt::kB8G8R8A8Unorm, kColorAt);
        for (uint32_t u = 0; u < 2; ++u) {
            plain_env(f->unit[u].env), f->unit[u].flags = abi::kPipeEnvEnable, st->tex[1][u].tex = mip;
            st->tex[1][u].samp.mip = abi::PipeMipFilter::kNearest;
        }
        set(*st, *f);
        R::Draw d;
        bool failed;
        fb::tnl::Batch b{};
        g_notes.clear(), g_where = name;
        check(R::prepare(&g_r128, *st, b, d, failed) && d.n == 2 && g_notes.size() == 1 && g_notes.count(name), "note \"%s\"", name);
    };
    two("LOD bias of two units", [](P::State& s, P::Fixed&) { s.tex[1][1].samp.lod_bias = 0.5f; });
    two("two texture environment colours", [](P::State&, P::Fixed& f) {
        classic_env(f.unit[0].env, kBlendEnv, 3), classic_env(f.unit[1].env, kBlendEnv, 3), f.unit[1].env.constant[0] = 0.25f, f.unit[0].env.constant[0] = 0.75f;
    });
    // a texture the hardware cannot sample is left out, the triangles drawn without it
    g_where = "texture of this size or format";
    expect_note("texture of this size or format", &npot, tris, [](P::State&, P::Fixed&) {});
    open_card(kPlain);
    const P::Texture tex = make_texture(PipeTexTarget::k2D, 8, 8, PipeFmt::kB8G8R8A8Unorm, 1, kTexAt);
    expect_note("texture environment", &tex, tris, [](P::State&, P::Fixed& f) { classic_env(f.unit[0].env, kBlendEnv, 1); });
}

// Screen depths of the 2D hooks: pixel values of the screen format, 24 bpp as three bytes
void test_2d_depths(uint32_t rounds) {
    for (const uint32_t depth : {8u, 15u, 16u, 24u, 32u}) {
        open_card(rnd(2) ? kPro : kRegisters);
        R::R128Dev& m = g_r128;
        const uint32_t bpp = fb::depth_bpp(depth), n = bpp / 8;
        (void)m.base.set_depth(depth);
        g_where = "2D at depth " + std::to_string(depth);
        std::vector<uint8_t> want = g_emu.vram;
        for (uint32_t round = 0; round < rounds; ++round) {
            const uint32_t op = rnd(3), pitch = 8 * (8 + rnd(60)), at = 8 * (1 + rnd(100000)), w = op == 2 ? 8 * (1 + rnd(pitch / 8 - 1)) : 1 + rnd(pitch - 1);
            const uint32_t h = 1 + rnd(60), x = rnd(pitch - w + 1), y = rnd(40), c = static_cast<uint32_t>(rnd(~0u) & ((uint64_t{1} << bpp) - 1)), c2 = static_cast<uint32_t>(rnd(~0u) & ((uint64_t{1} << bpp) - 1));
            auto px = [&](std::vector<uint8_t>& v, uint32_t px_x, uint32_t px_y) { return &v[at + (size_t{px_y} * pitch + px_x) * n]; };
            bool ok;
            if (op == 0) {
                ok = dev()->hw_fill_rect(dev(), at, pitch, x, y, w, h, c);
                for (uint32_t j = 0; j < h; ++j)
                    for (uint32_t i = 0; i < w; ++i) memcpy(px(want, x + i, y + j), &c, n);
            } else if (op == 1) {
                const uint32_t sx = rnd(pitch - w + 1), sy = rnd(40);
                for (uint32_t i = 0; i < 2048; ++i) want[at + rnd((60 + 40) * pitch * n)] = static_cast<uint8_t>(rnd(256));
                g_emu.vram = want;
                std::vector<uint8_t> rows(size_t{w} * h * n);
                for (uint32_t j = 0; j < h; ++j) memcpy(&rows[size_t{j} * w * n], px(want, sx, sy + j), size_t{w} * n);
                ok = dev()->hw_blit_2d(dev(), at, at, pitch, x, y, sx, sy, w, h);
                for (uint32_t j = 0; j < h; ++j) memcpy(px(want, x, y + j), &rows[size_t{j} * w * n], size_t{w} * n);
            } else {
                std::vector<uint8_t> bits(w / 8 * h);
                for (uint8_t& v : bits) v = static_cast<uint8_t>(rnd(256));
                ok = dev()->hw_blit_mono1bpp(dev(), at, pitch, x, y, w, h, c, c2, bits.data(), bits.size());
                if (depth == 24) { // declined: the DDX's 24 bpp expansion is not known to work
                    g_rig.finish();
                    if (!check(!ok && same_memory(want), "%s: colour expansion declined", g_where.c_str())) break;
                    continue;
                }
                for (uint32_t i = 0; i < w * h; ++i) memcpy(px(want, x + i % w, y + i / w), bits[i / 8] >> (7 - i % 8) & 1 ? &c : &c2, n);
            }
            g_rig.finish();
            if (!check(ok && same_memory(want), "%s, operation %u of %ux%u at %u,%u, pitch %u", g_where.c_str(), op, w, h, x, y, pitch)) break;
            want = g_emu.vram;
        }
    }
}

// Tiled colour buffers: 2D fills, copies and expansions in tiles as the CPU reads them back
void test_tiles(uint32_t rounds) {
    open_card(kProTiles);
    g_where = "colour tiles";
    for (uint32_t round = 0; round < rounds; ++round) {
        const PipeFmt fmt = rnd(2) ? PipeFmt::kB8G8R8A8Unorm : PipeFmt::kB5G6R5Unorm;
        const uint32_t n = P::fmt_info(fmt).bytes, w = 8 + rnd(300), h = 1 + rnd(200);
        fb::ColorSurf a, b;
        a.fmt = b.fmt = fmt, a.width = b.width = w, a.height = b.height = h, a.use = b.use = abi::kTexUseTarget;
        if (!check(dev()->color_layout(dev(), a) && dev()->color_layout(dev(), b) && a.tiling, "%s: layout", g_where.c_str())) return;
        a.vram_off = kColorAt, b.vram_off = 8u << 20;
        fb::ColorSurf lin = a;
        lin.use = abi::kTexUseSampled;
        check(!dev()->color_layout(dev(), lin), "%s: sampled buffers stay linear", g_where.c_str());
        std::vector<uint32_t> want(size_t{w} * h);
        auto fill = [&](const fb::ColorSurf& s, uint32_t x, uint32_t y, uint32_t fw, uint32_t fh, uint32_t pixel) {
            fb::ColorOp op;
            op.kind = fb::ColorOpKind::kFill, op.dst = &s, op.x = x, op.y = y, op.w = fw, op.h = fh, op.bytes = n, op.pixel = pixel;
            return dev()->color_2d(dev(), op);
        };
        const uint32_t base = rnd(~0u) & (n == 2 ? 0xffffu : ~0u);
        bool ok = fill(b, 0, 0, w, h, base);
        for (uint32_t& v : want) v = base;
        for (uint32_t k = 0; k < 6; ++k) {
            const uint32_t fw = 1 + rnd(w), fh = 1 + rnd(h), x = rnd(w - fw + 1), y = rnd(h - fh + 1), pixel = rnd(~0u) & (n == 2 ? 0xffffu : ~0u);
            if (k & 1) {
                std::vector<uint8_t> bits(size_t{(fw + 7) / 8 * 8} / 8 * fh);
                for (uint8_t& v : bits) v = static_cast<uint8_t>(rnd(256));
                fb::ColorOp op;
                const uint32_t mw = fw & ~7u ? fw & ~7u : 8u, back = rnd(~0u) & (n == 2 ? 0xffffu : ~0u);
                if (x + mw > w) continue;
                op.kind = fb::ColorOpKind::kMono, op.dst = &b, op.x = x, op.y = y, op.w = mw, op.h = fh, op.bytes = n, op.pixel = pixel, op.back = back;
                op.bits = bits.data(), op.bits_len = bits.size();
                ok &= dev()->color_2d(dev(), op);
                for (uint32_t j = 0; j < fh; ++j)
                    for (uint32_t i = 0; i < mw; ++i) want[size_t{y + j} * w + x + i] = bits[size_t{j} * (mw / 8) + i / 8] >> (7 - i % 8) & 1 ? pixel : back;
            } else {
                ok &= fill(b, x, y, fw, fh, pixel);
                for (uint32_t j = 0; j < fh; ++j)
                    for (uint32_t i = 0; i < fw; ++i) want[size_t{y + j} * w + x + i] = pixel;
            }
        }
        // tiles to tiles, then back through the staging rows
        fb::ColorOp cp;
        cp.kind = fb::ColorOpKind::kCopy, cp.dst = &a, cp.src = &b, cp.w = w, cp.h = h, cp.bytes = n;
        ok &= dev()->color_2d(dev(), cp);
        std::vector<uint8_t> raw(size_t{w} * h * n);
        ok &= dev()->color_read(dev(), a, P::Rect{0, 0, w, h}, raw.data(), w * n);
        g_rig.finish();
        uint32_t bad = 0;
        for (size_t i = 0; i < want.size(); ++i) {
            uint32_t v = 0;
            memcpy(&v, &raw[i * n], n);
            bad += v != want[i];
        }
        if (!check(ok && !bad, "%s: %ux%u format %u, %u pixels differ", g_where.c_str(), w, h, static_cast<uint32_t>(fmt), bad)) return;
    }
}

// An EDID with 1024x768 at 60 Hz preferred and the established VGA and SVGA modes
std::vector<uint8_t> make_edid() {
    std::vector<uint8_t> e(128, 0);
    const uint8_t head[] = {0, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0, 0x04, 0x43, 0x01, 0x00, 0, 0, 0, 0, 1, 20, 1, 3, 0x08, 32, 24, 120, 0x0a};
    memcpy(e.data(), head, sizeof(head));
    e[35] = 0x21, e[36] = 0x08;
    for (int i = 38; i < 54; ++i) e[i] = 1;
    const uint8_t dtd[18] = {0x64, 0x19, 0x00, 0x40, 0x41, 0x00, 0x26, 0x30, 24, 136, 0x36, 0, 0, 0, 0, 0, 0, 0x18};
    memcpy(&e[54], dtd, sizeof(dtd));
    for (int d = 72; d < 126; d += 18) e[d + 3] = 0x10;
    uint8_t sum = 0;
    for (int i = 0; i < 127; ++i) sum = static_cast<uint8_t>(sum + e[i]);
    e[127] = static_cast<uint8_t>(-sum);
    return e;
}

// Mode setting: CRTC, PLL, display FIFO and DAC as the registers of the model hold them; the cursor and DDC
void test_display() {
    open_card(kPro);
    g_where = "display";
    R::R128Dev& m = g_r128;
    constexpr uint32_t kRefDiv = 60;
    g_emu.pll[R::kPllPpllRefDiv] = kRefDiv, g_emu.pll[R::kPllXMpllRefFbDiv] = 60u << 8 | 30u, g_emu.pll[R::kPllXclkCntl] = 1;
    m.mem_cntl = 1;
    R::clocks_init(&m);
    check(m.clk.ref_div == kRefDiv && m.clk.xclk_khz == 118000, "reference divider and XCLK: %u, %u kHz", m.clk.ref_div, m.clk.xclk_khz);
    check(!R::read_edid(&m), "no EDID without a monitor");
    g_emu.ddc.edid = make_edid();
    check(R::read_edid(&m) && m.edid.size() == 128 && m.edid_info.valid && m.edid_info.modes.size() && m.edid_info.modes[0].hdisplay == 1024, "EDID over the VGA port");
    g_emu.ddc = emu::DdcSlave{}, g_emu.ddc.edid = make_edid(), g_emu.ddc_sda = 0, g_emu.ddc_scl = 3, m.edid.clear();
    check(R::read_edid(&m) && m.edid.size() == 128, "EDID over the DVI port");
    static constexpr uint8_t kPost[8] = {1, 2, 4, 8, 3, 0, 6, 12};
    struct Mode {
        uint32_t w, h, depth;
    };
    for (const Mode& md : {Mode{640, 480, 8}, Mode{800, 600, 15}, Mode{1024, 768, 16}, Mode{1024, 768, 24}, Mode{1024, 768, 32}, Mode{640, 480, 32}}) {
        g_where = "mode " + std::to_string(md.w) + "x" + std::to_string(md.h) + "x" + std::to_string(md.depth);
        memset(g_emu.vram.data(), 0x5a, size_t{md.w} * md.h * 4);
        if (!check(dev()->hw_set_mode(dev(), md.w, md.h, md.depth), "%s: set", g_where.c_str())) continue;
        const uint32_t bpp = fb::depth_bpp(md.depth), pitch_px = (md.w + 7) & ~7u;
        const uint32_t ht = g_emu.reg[R::kRegCrtcHTotalDisp / 4], vt = g_emu.reg[R::kRegCrtcVTotalDisp / 4], gen = g_emu.reg[R::kRegCrtcGenCntl / 4];
        check(((ht >> 16 & 0x1ff) + 1) * 8 == md.w && (vt >> 16 & 0x7ff) + 1 == md.h, "%s: CRTC display %x %x", g_where.c_str(), ht, vt);
        check((gen >> 8 & 7) == R::crtc_format(md.depth) && (gen & (R::kCrtcEn | R::kCrtcExtDisp)) == (R::kCrtcEn | R::kCrtcExtDisp), "%s: CRTC_GEN_CNTL %x", g_where.c_str(), gen);
        const uint32_t sel = g_emu.reg[R::kRegClockCntlIndex / 4] >> 8 & 3, div = g_emu.pll[4 + sel], post = kPost[div >> 16 & 7];
        const double khz = post ? 29500.0 * (div & 0x7ff) / (kRefDiv * post) : 0;
        check(sel == 3 && std::fabs(khz - m.disp.mode.clock) < m.disp.mode.clock * 0.01, "%s: pixel clock %u kHz for %u", g_where.c_str(), static_cast<uint32_t>(khz), m.disp.mode.clock);
        const double vco = khz * post;
        check(vco >= m.clk.vco_min && vco <= m.clk.vco_max && g_emu.pll[R::kPllPpllRefDiv] == kRefDiv, "%s: VCO %u kHz", g_where.c_str(), static_cast<uint32_t>(vco));
        check((g_emu.pll[R::kPllVclkEcpCntl] & 3) == 3 && !(g_emu.pll[R::kPllPpllCntl] & 3), "%s: VCLK from the PPLL, out of reset", g_where.c_str());
        const uint32_t dda = g_emu.reg[R::kRegDdaConfig / 4], on_off = g_emu.reg[R::kRegDdaOnOff / 4];
        check((dda & 0x3fff) && (on_off >> 16) < (on_off & 0xffff), "%s: DDA_CONFIG %x, DDA_ON_OFF %x", g_where.c_str(), dda, on_off);
        check(g_emu.reg[R::kRegCrtcPitch / 4] == pitch_px / 8, "%s: CRTC_PITCH %x", g_where.c_str(), g_emu.reg[R::kRegCrtcPitch / 4]);
        check(m.base.bpp == bpp && m.base.pitch == pitch_px * bpp / 8 && m.base.depth() == md.depth, "%s: screen format", g_where.c_str());
        bool dac = (g_emu.reg[R::kRegDacCntl / 4] & R::kDac8Bit) != 0;
        for (uint32_t i = 0; i < 256; ++i) {
            uint32_t want = i * 0x010101u;
            if (md.depth == 8) want = fb::rgb332_palette(i);
            if (md.depth == 15) want = ((i & 0xf8u) | i >> 5) * 0x010101u;
            if (md.depth == 16) want = ((i & 0xf8u) | i >> 5) << 16 | ((i & 0xfcu) | i >> 6) << 8 | ((i & 0xf8u) | i >> 5);
            dac &= (uint32_t{g_emu.dac[i][0]} << 16 | uint32_t{g_emu.dac[i][1]} << 8 | g_emu.dac[i][2]) == want;
        }
        check(dac, "%s: DAC", g_where.c_str());
        const size_t frame = size_t{m.base.pitch} * md.h;
        check(std::all_of(g_emu.vram.begin(), g_emu.vram.begin() + static_cast<ptrdiff_t>(frame), [](uint8_t v) { return v == 0; }), "%s: cleared", g_where.c_str());
        const uint32_t flip = static_cast<uint32_t>((frame + 12287) / 12288 * 12288);
        check(dev()->hw_set_scanout(dev(), flip, true) && g_emu.reg[R::kRegCrtcOffset / 4] == flip, "%s: scanout", g_where.c_str());
        check(md.depth != 24 || !dev()->hw_set_scanout(dev(), 4096, false), "%s: 24 bpp scanout of multiples of 24 bytes", g_where.c_str());
    }
    g_where = "display limits";
    m.base.vram_bytes = (4u << 20) - R::kCursorBytes;
    check(!dev()->hw_set_mode(dev(), 1280, 1024, 32), "%s: 1280x1024x32 in 4 MB", g_where.c_str());
    check(!dev()->hw_set_mode(dev(), 1024, 768, 12), "%s: depth 12", g_where.c_str());
    m.base.vram_bytes = kVram - R::kCursorBytes;

    g_where = "cursor";
    std::vector<uint32_t> img(64 * 64, 0);
    for (uint32_t i = 0; i < img.size(); ++i) img[i] = i % 3 == 0 ? 0 : i % 3 == 1 ? 0xff000000u : 0xffffffffu;
    check(dev()->hw_cursor_set(dev(), img.data(), 3, 4), "%s: image", g_where.c_str());
    bool same = true;
    for (uint32_t i = 0; i < img.size(); ++i) {
        const uint32_t row = i / 64, col = i % 64, bit = 7 - col % 8;
        const uint32_t a = g_emu.vram[m.cursor_off + row * 16 + col / 8] >> bit & 1, x = g_emu.vram[m.cursor_off + row * 16 + 8 + col / 8] >> bit & 1;
        same &= (a << 1 | x) == (i % 3 == 0 ? 2u : i % 3 == 1 ? 0u : 1u);
    }
    check(same, "%s: AND and XOR masks of each row, first pixel in the high bit", g_where.c_str());
    check(g_emu.reg[R::kRegCurClr0 / 4] == 0 && g_emu.reg[R::kRegCurClr1 / 4] == 0xffffff, "%s: colours", g_where.c_str());
    check(dev()->hw_cursor_move(dev(), 103, 54, true) && g_emu.reg[R::kRegCurHorzVertPosn / 4] == (R::kCurLock | 100u << 16 | 50u) &&
              g_emu.reg[R::kRegCurHorzVertOff / 4] == R::kCurLock && g_emu.reg[R::kRegCurOffset / 4] == m.cursor_off &&
              (g_emu.reg[R::kRegCrtcGenCntl / 4] & R::kCrtcCurEn), "%s: position", g_where.c_str());
    check(dev()->hw_cursor_move(dev(), 0, 1, true) && g_emu.reg[R::kRegCurHorzVertOff / 4] == (R::kCurLock | 3u << 16 | 3u) &&
              g_emu.reg[R::kRegCurOffset / 4] == m.cursor_off + 3 * 16, "%s: at the corner", g_where.c_str());
    check(dev()->hw_cursor_move(dev(), 0, 0, false) && !(g_emu.reg[R::kRegCrtcGenCntl / 4] & R::kCrtcCurEn), "%s: hidden", g_where.c_str());

    g_where = "families";
    R::R128Dev probe;
    check(!strcmp(R::identify(probe, 0x4c46), "ati-rage128-mobility") && probe.chip == R::Chip::kMobility && probe.crtc2, "%s: Mobility M3", g_where.c_str());
    check(!strcmp(R::identify(probe, 0x5446), "ati-rage128-pro-ultra") && probe.chip == R::Chip::kPro, "%s: Pro Ultra", g_where.c_str());
    check(!strcmp(R::identify(probe, 0x534b), "ati-rage128-4x") && probe.chip == R::Chip::kPlain, "%s: 4X", g_where.c_str());
}

// An engine stopped in the middle of a batch: the reset brings back the CCE, the next draws work
void test_reset() {
    open_card(kPro);
    g_where = "engine reset";
    R::R128Dev& m = g_r128;
    m.base.gpu_reset = [](fb::FbDev*, const fb::GpuReset& r) { check(r.ok && r.named, "reset reported as recovered"); };
    check(dev()->hw_fill_rect(dev(), 0, kW, 0, 0, 16, 16, 0x123456), "%s: fill", g_where.c_str());
    R::engine_reset(&m);
    check(m.cce && g_emu.cce_running() && !m.base.hw_lost && m.resets == 1, "%s: the CCE runs again", g_where.c_str());
    check(dev()->hw_fill_rect(dev(), 0, kW, 0, 0, 4, 4, 0xabcdef), "%s: fill after the reset", g_where.c_str());
    g_rig.finish();
    uint32_t px = 0;
    memcpy(&px, &g_emu.vram[0], 4);
    check(px == 0xabcdef, "%s: drawn after the reset: %x", g_where.c_str(), px);
}

} // namespace

int main(int argc, char** argv) {
    const uint32_t rounds = argc > 1 ? static_cast<uint32_t>(atoi(argv[1])) : 300;
    g_seed = argc > 2 ? strtoull(argv[2], nullptr, 0) : 1;
    g_mem = reinterpret_cast<uint8_t*>(g_vram.data()), g_mem_size = g_vram.size() * sizeof(g_vram[0]);
    test_combine(kPro, 20000), test_combine(kPlain, 5000);
    test_notes();
    test_display();
    test_reset();
    test_2d_depths(rounds / 3 + 1);
    test_tiles(rounds / 10 + 1);
    for (int i = 0; i < kCards; ++i) {
        g_rig.open = [i] { open_card(static_cast<CardKind>(i)); };
        if (i == kRegisters) {
            test_2d(rounds);
            continue;
        }
        test_upload(), test_levels(), test_2d(rounds), test_render_to_texture(rounds), test_pictures(rounds), test_max_lod();
    }
    printf("RAGE128 TEST %s (%d checks, %d failed)\n", g_fail ? "FAIL" : "PASS", g_pass + g_fail, g_fail);
    fflush(stdout);
    _Exit(g_fail ? 1 : 0);
}
