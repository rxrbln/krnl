// Parts of the host tests of PipeLevel::kFixed drivers that all cards have in common: random state and triangles go to
// the hooks of the driver, which drives a model of its card, and to the software pipe, and the pictures are compared.
// Included after gpu-srv/test/fixed_test.cc.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/util/sw_pipe_fixed.h"
#include "drivers/common/test/model.h"
#include <fcntl.h>
#include <functional>
#include <set>
#include <unistd.h>

using namespace soft;
namespace i2c {
void udelay(uint32_t) {}
} // namespace i2c

namespace {

using abi::PipeCompare;
using abi::PipeEnvOp;
using abi::PipeEnvOperand;
using abi::PipeEnvSrc;
using abi::PipeTexTarget;

constexpr uint32_t kW = 320, kH = 200, kColorAt = 1 << 20, kDepthAt = 2 << 20, kTexAt = 4 << 20, kTexRoom = 0x40000;

// The geometry of a scene a level of detail error may depend on: the range of the vertices' clip w (1 / rhw); for each
// triangle log2(1 + |dW| / W) of a pixel step at its smallest W (W = rhw q, linear on the screen), by which finite
// differences of the texture coordinates lie off the derivatives, fwd_skew the largest
struct LodScene {
    float w_min = 1.0f, w_max = 1.0f;
    std::vector<float> tri_skew;
    float fwd_skew = 0;
};

// The driver with its card
struct Rig {
    std::string name;
    fb::FbDev* dev = nullptr;
    std::vector<uint8_t>* vram = nullptr;
    abi::PipeCaps caps{}; // of the driver
    uint32_t units = 3;
    bool cube_levels = false; // cube maps have levels
    bool cube_border = true;  // and a border
    bool any_level = false;   // the smallest levels can be drawn to
    bool slice_targets = true; // slices of 3D textures can be drawn to (else the card declines them)
    float bias_below = 16, bias_above = 16; // steps of the level of detail bias, of negative and other ones
    std::string level_note; // for levels of a texture that the card has no place for
    bool lod_clamps = true;  // base and largest level, smallest and largest level of detail
    bool lod_bias = true;
    bool dot3_alpha_scale = true; // the card applies ALPHA_SCALE to the dot product of DOT3_RGBA in alpha
    bool stipple4 = true;    // 4x4 patterns without kPipeFixedPolyStipple
    bool outline_back = false; // draw_tris takes the stencil state of points and lines from Batch::back (outlines of back faces)
    bool mixed_clamps = true; // one axis to the edge, the other to the border
    uint32_t classics = ~0u; // texture environments of glTexEnv the pictures use, one bit per Classic
    bool one_env_color = false; // the units share one texture environment colour
    std::function<PipeFmt(PipeFmt color)> depth_for; // the one depth format of a colour format, if the card ties them; kNone: no depth buffer
    std::vector<PipeFmt> color_fmts = {PipeFmt::kB8G8R8A8Unorm, PipeFmt::kB5G6R5Unorm}; // of the pictures, the first one most often
    PipeFmt window_fmt = PipeFmt::kB8G8R8A8Unorm; // the 8888 colour target of the tests of single draws (notes, levels, ...)
    std::function<void(P::State&, P::Fixed&)> scene; // makes a random scene one the card draws without notes
    // makes the three vertices of a random triangle ones the card draws without notes: colours, depth, fog factor (not x, y)
    std::function<void(const P::State&, fb::tnl::Vertex* v)> triangle;
    std::function<void(PipeFmt color)> color_target; // before the clears of a scene, the format it draws to (e.g. the CPU view)
    bool persp_mip = true; // perspective triangles sample mipmaps exactly (else they are drawn with a perspective of 1)
    uint32_t z24_tolerance = 8; // unorm24 steps a Z24 depth may differ from the reference (float depth formats: more)
    uint32_t alpha_bits = 8;    // precision in which the card compares alpha with the alpha test reference
    uint32_t vertex_color_bits = 0; // of the vertex colours the card interpolates, e.g. of clipped vertices; 0: exact
    uint32_t fog_bits = 0;      // precision of the card's fog factor, half a step of it allowed in fogged pictures; 0: exact
    double env_error = 1e-6;    // largest error of the fragment hook against the GL formulas, e.g. of constants in fewer bits
    bool border_in_format = false; // the card keeps the border colour at the precision of the texture's components, the reference too
    // where the windows' depth, the textures and a second surface of copies go, within the memory the card addresses
    uint32_t depth_at = kDepthAt, tex_at = kTexAt, second_at = 12 << 20;
    uint32_t second_depth_at = 0; // a second depth surface of copies, where the card keeps depth (0: at second_at)
    float subpixel = 8;         // steps of a pixel in vertex positions
    uint32_t subpixel_bits = 0; // the card's documented grid of 2^-bits pixel: references snap the vertices of polygons, lines and points to it
    bool subpixel_floor = false; // the card truncates onto that grid instead of rounding to the nearest point
    // the card's own precision where its setup is coarser than GL's, each stated by the rig with its reason (0: none)
    float edge_band = 0;   // pixels within this many rows or columns of a triangle's edges may differ
    float texel_slack = 0; // texels (below 1) texture coordinates may be off: a neighbouring texel's colour is accepted
    float lod_error = 0;   // levels the card's level of detail may be off (an approximated log2): that share of a texel step of
                           // the base level between linear levels; with mipmaps a pixel may also lie between the reference and the
                           // reference with the level of detail biased by it, either way (the coarser levels have larger steps)
    float lod_skew = 0; // levels of detail error per LodScene::tri_skew, where the card's differences lie further from the
                        // reference's coarse 2x2 ones (2 for differences to x + 1 and y + 1 of each pixel): the pixels of
                        // the triangles above 1/16 level may lie within a second pair of references biased by that more
    // the lod_error of a unit's sampling in a scene, where the rig derives it per scene
    std::function<float(const P::TexBinding&, const LodScene&)> lod_error_of;
    bool color_start = false; // colour starts of whole steps: logic ops (which turn one step into any) on exact colours,
                              // alpha tests undecided within a step of the reference
    uint32_t color_mantissa = 0; // mantissa bits of the colour at the conversion to the target, which may then be a step
                                 // off GL's rounding: logic ops on exact colours; 0: exact
    bool sum_steps = false; // colour and secondary colour each in whole steps before their sum: logic ops on exact colours
    bool blend_shift8 = false; // the blender shifts its 8 bit products by 8 without rounding (ONE is 255/256): blended pixels may
                               // also be near a reference that takes each blend's result by 255/256, truncated
    bool trunc8 = false; // colours of 8 bits a channel lose their low bits at the conversion to 565 targets (GL 2.1 4.1.9 without
                         // dither): blended pixels may also be near a reference that keeps 8 bits and truncates after each triangle
    bool modulate_shift8 = false; // modulated alpha is (a b + 128) >> 8 of 8-bit factors: alpha tests of it undecided between the
                                  // reference and the card's nearest threshold, (256 k + 128) / 255, and the factors' half steps
    bool in_range = false;      // vertices within FbDev::tnl_coord_min/max, as tnl keeps them, for setups that take no others
    bool tiled_color = false; // colour windows in the driver's layout (color_layout), read through color_read or a CPU view
    std::function<void(P::Surface&)> place; // moves a window's buffer where the card draws, as its hw_bo_place does
    uint32_t color_pitch = 0; // bytes from row to row of linear colour windows, for cards with one pitch for all; 0: tight
    uint64_t heap_at = 0; // memory from here to FbDev::vram_bytes is FbDev::vram_take's, the driver's scratch; 0: none
    bool target_alpha = true; // draws write the alpha of 8888 targets; false: the hardware's is unknown, it is not compared
    bool depth_readable = true; // false: the card keeps no depth buffer in memory, depth is not compared, colour shows its tests
    bool edge_neighbours = false; // a differing pixel passes with the card's colour at one of its 8 neighbours in the reference: rasterizers without exact edges
    // test_smooth draws but does not compare, for this reason: edges coarser than tnl's one-pixel coverage ramps
    std::string smooth_uncompared;
    bool flat_hue = false; // random triangles of one hue and alpha with an intensity per vertex: cards that shade a base colour by one intensity
    std::function<std::vector<uint32_t>(const P::Surface&)> zs_pixels; // the card's depth for drivers with no readback of it
    // the texels of a level as the card stores them, for cards whose texture memory the CPU cannot read
    std::function<bool(const P::Texture&, uint32_t level, uint32_t layer, uint8_t* out)> tex_pixels;
    std::function<void()> open;   // a new card
    std::function<void()> finish; // what the CPU reads after this is what was drawn
    // What the state makes of the colours of the triangle and the textures
    std::function<bool(const P::State&, uint32_t units, const emu::Color& primary, const emu::Color* tex, emu::Color& out)> fragment;
    // test_env: the environments of the units the card is to note, which it then skips; null: every one exact
    std::function<bool(const P::Fixed&, uint32_t units)> env_noted;
    std::function<uint64_t()> old_hooks; // draws with the triangle commands, returns a hash of the picture
    std::function<std::string()> counts;
} g_rig;
std::string g_where;

fb::FbDev* dev() { return g_rig.dev; }
std::vector<uint8_t>& vram() { return *g_rig.vram; }

// Scene selector: FIXED_SCENE="<card>, scene <n>" reports only that picture scene, ends the test after it and prints
// FIXED_RNG; the scenes before it run in full without output, so it is the full run's scene. FIXED_RNG with it jumps
// there, no other tests.
// FIXED_PASS=<k>: in the k-th test_pictures of that card.
struct SceneSel {
    std::string where;
    uint32_t round = 0, pass = 1;
    bool jump = false;
    uint64_t rng[2] = {}; // at the start of test_pictures and of the scene
};
const SceneSel& scene_sel() {
    static const SceneSel sel = [] {
        SceneSel r;
        const char* w = getenv("FIXED_SCENE");
        if (!w) return r;
        r.where = w;
        const size_t at = r.where.rfind(", scene ");
        r.round = at == std::string::npos ? ~0u : static_cast<uint32_t>(strtoul(r.where.c_str() + at + 8, nullptr, 0));
        if (const char* k = getenv("FIXED_PASS")) r.pass = static_cast<uint32_t>(strtoul(k, nullptr, 0));
        if (const char* j = getenv("FIXED_RNG")) {
            char* e;
            r.rng[0] = strtoull(j, &e, 0);
            if (*e == ':') r.rng[1] = strtoull(e + 1, nullptr, 0), r.jump = true;
        }
        return r;
    }();
    return sel;
}
bool jumping() { return scene_sel().jump; }

std::set<std::string> g_notes;
void on_missing(const fb::FbDev*, const char* mode) { g_notes.insert(mode); }


uint32_t argb(const float* c) {
    uint32_t v = 0;
    for (int i = 0; i < 4; ++i) v |= static_cast<uint32_t>(c[i] * 255 + 0.5f) << (i == 3 ? 24 : 16 - 8 * i);
    return v;
}
template <typename E> E pick(uint32_t mask) { // one of the enumerators with a bit in mask
    uint32_t i;
    do i = rnd(32);
    while (!(mask >> i & 1));
    return static_cast<E>(i);
}

// --- texture environments against the GL formulas ---

double env_gl(const abi::PipeTexEnv& e, int k, const emu::Color* src) { // src: texture, constant, primary, previous, 8: unit 0
    auto arg = [&](int i, int c) {
        const uint32_t s = c == 3 ? e.src_a[i] : e.src_rgb[i], o = c == 3 ? e.operand_a[i] : e.operand_rgb[i];
        const double v = src[s].c[c == 3 || o >= 2 ? 3 : c];
        return o & 1 ? 1 - v : v;
    };
    const auto op = static_cast<PipeEnvOp>(k == 3 && static_cast<PipeEnvOp>(e.op_rgb) != PipeEnvOp::kDot3Rgba ? e.op_a : e.op_rgb);
    if (op == PipeEnvOp::kDot3Rgb || op == PipeEnvOp::kDot3Rgba) {
        double d = 0;
        for (int i = 0; i < 3; ++i) d += 4 * (arg(0, i) - 0.5) * (arg(1, i) - 0.5);
        return emu::sat(d * (1 << (k == 3 ? e.shift_a : e.shift_rgb))); // GL 2.1 3.8.13: ALPHA_SCALE on the alpha of DOT3_RGBA
    }
    const double a = arg(0, k), b = arg(1, k), c = arg(2, k);
    double r = 0;
    switch (op) {
    case PipeEnvOp::kReplace: r = a; break;
    case PipeEnvOp::kModulate: r = a * b; break;
    case PipeEnvOp::kAdd: r = a + b; break;
    case PipeEnvOp::kAddSigned: r = a + b - 0.5; break;
    case PipeEnvOp::kInterpolate: r = a * c + b * (1 - c); break;
    case PipeEnvOp::kSubtract: r = a - b; break;
    default: break;
    }
    return emu::sat(r * (1 << (k == 3 ? e.shift_a : e.shift_rgb)));
}

emu::Color random_color() {
    emu::Color c;
    for (double& v : c.c) v = rnd(256) / 255.0;
    return c;
}
// A colour in steps of 1/255, which the registers hold
void rand_reg(float* o) {
    for (int i = 0; i < 4; ++i) o[i] = static_cast<float>(rnd(256)) / 255;
}
P::State* new_state(P::Fixed& f) {
    auto* s = new P::State;
    s->ff = &f, s->rs.subpixel_bits = g_rig.subpixel_bits, s->rs.snap_floor = g_rig.subpixel_floor;
    return s;
}
void plain_env(abi::PipeTexEnv& e) { // GL_MODULATE
    e = {};
    e.op_rgb = e.op_a = static_cast<uint32_t>(PipeEnvOp::kModulate);
    e.src_rgb[1] = e.src_a[1] = static_cast<uint32_t>(PipeEnvSrc::kPrevious);
    for (uint32_t& o : e.operand_a) o = static_cast<uint32_t>(PipeEnvOperand::kAlpha);
    rand_reg(e.constant);
}
uint32_t rand_src(uint32_t units) { // of an argument: a texture of the units in use too
    const uint32_t s = rnd(4 + g_rig.units);
    return s >= 4 && units >> (s - 4) & 1 ? 8 + s - 4 : s & 3;
}

// Every mode with every source and operand on each of the units
void test_env(uint32_t rounds) {
    if (jumping()) return;
    auto f = std::make_unique<P::Fixed>();
    std::unique_ptr<P::State> st(new_state(*f));
    uint32_t all = 0, skipped = 0;
    double worst = 0;
    auto run = [&](uint32_t units, uint32_t stage) {
        const abi::PipeTexEnv& e = f->unit[stage].env;
        auto report = [&](const char* what) {
            check(false, "unit %u of %u: rgb op %u src %u %u %u operand %u %u %u shift %u, alpha op %u src %u %u %u operand %u %u %u shift %u: %s", stage, units,
                  e.op_rgb, e.src_rgb[0], e.src_rgb[1], e.src_rgb[2], e.operand_rgb[0], e.operand_rgb[1], e.operand_rgb[2], e.shift_rgb, e.op_a, e.src_a[0], e.src_a[1],
                  e.src_a[2], e.operand_a[0], e.operand_a[1], e.operand_a[2], e.shift_a, what);
        };
        g_notes.clear(), ++all;
        for (uint32_t i = 0; i < rounds; ++i) {
            emu::Color src[8 + soft::kUnits] = {{}, {}, random_color()}, want = src[2], got;
            for (uint32_t u = 0; u < g_rig.units; ++u) src[8 + u] = random_color();
            const bool ok = g_rig.fragment(*st, units, src[2], src + 8, got);
            if (g_rig.env_noted && !i) {
                const bool noted = !g_notes.empty(), listed = g_rig.env_noted(*f, units);
                if (noted != listed) return report(noted ? "noted, not in the rig's list" : "in the rig's list, not noted");
                if (noted) return void(++skipped);
            }
            for (uint32_t s = 0; s < g_rig.units; ++s) {
                if (!(units >> s & 1)) continue;
                src[0] = src[8 + s], src[1] = emu::unpack(argb(f->unit[s].env.constant)), src[3] = want;
                emu::Color o;
                for (int k = 0; k < 4; ++k) o.c[k] = env_gl(f->unit[s].env, k, src);
                want = o;
            }
            double err = ok && g_notes.empty() ? 0 : 9;
            for (int k = 0; k < 4; ++k) err = std::max(err, std::fabs(got.c[k] - want.c[k]));
            worst = std::max(worst, err);
            if (err > g_rig.env_error) {
                char what[32];
                snprintf(what, sizeof(what), "error %g", err);
                return report(what);
            }
        }
        ++g_pass;
    };
    for (uint32_t stage = 0; stage < g_rig.units; ++stage)
        for (uint32_t op = 0; op < 8; ++op) {
            const uint32_t n = op == 0 ? 1 : op == static_cast<uint32_t>(PipeEnvOp::kInterpolate) ? 3 : 2, shifts = op < 6 ? 3 : 1;
            for (uint32_t shift = 0; shift < shifts; ++shift)
                for (uint32_t i = 0; i < 1u << 4 * n; ++i) { // 2 bits of source and of operand for each argument
                    const uint32_t units = rnd(1u << g_rig.units) | 1u << stage;
                    for (uint32_t u = 0; u < g_rig.units; ++u) plain_env(f->unit[u].env);
                    abi::PipeTexEnv& e = f->unit[stage].env;
                    e.op_rgb = op, e.shift_rgb = shift;
                    for (uint32_t k = 0; k < n; ++k) e.src_rgb[k] = i >> 4 * k & 3, e.operand_rgb[k] = i >> (4 * k + 2) & 3;
                    if (rnd(2)) e.src_rgb[rnd(n)] = rand_src(units); // a texture of another unit
                    run(units, stage);
                    if (op >= 6) continue;
                    plain_env(e), e.op_a = op, e.shift_a = shift, e.op_rgb = one_in(4) ? 6 : 1;
                    for (uint32_t k = 0; k < n; ++k) e.src_a[k] = i >> 4 * k & 3, e.operand_a[k] = 2 + (i >> (4 * k + 2) & 1);
                    if (rnd(2)) e.src_a[rnd(n)] = rand_src(units);
                    run(units, stage);
                }
        }
    if (g_rig.env_noted) printf("%u environments, %u noted ones skipped, largest error %.3g\n", all, skipped, worst);
    else printf("%u environments, largest error %.3g\n", all, worst);
}

// --- pictures ---

enum Classic { kModulateEnv, kReplaceEnv, kDecal, kBlendEnv, kAddEnv, kCombine, kClassics };
// What libGL makes of glTexEnv for an RGBA texture (GL 2.1 table 3.22)
void classic_env(abi::PipeTexEnv& e, Classic c, uint32_t units) {
    constexpr auto S = [](PipeEnvSrc s) { return static_cast<uint32_t>(s); };
    plain_env(e);
    switch (c) {
    case kReplaceEnv: e.op_rgb = e.op_a = static_cast<uint32_t>(PipeEnvOp::kReplace); break;
    case kDecal:
        e.op_rgb = static_cast<uint32_t>(PipeEnvOp::kInterpolate), e.operand_rgb[2] = static_cast<uint32_t>(PipeEnvOperand::kAlpha);
        e.op_a = static_cast<uint32_t>(PipeEnvOp::kReplace), e.src_a[0] = S(PipeEnvSrc::kPrevious);
        break;
    case kBlendEnv: e.op_rgb = static_cast<uint32_t>(PipeEnvOp::kInterpolate), e.src_rgb[0] = S(PipeEnvSrc::kConstant); break;
    case kAddEnv: e.op_rgb = static_cast<uint32_t>(PipeEnvOp::kAdd); break;
    case kCombine:
        e.op_rgb = rnd(8), e.op_a = rnd(6), e.shift_rgb = e.op_rgb < 6 && one_in(3), e.shift_a = one_in(3);
        if (!g_rig.dot3_alpha_scale && e.op_rgb == static_cast<uint32_t>(PipeEnvOp::kDot3Rgba)) e.shift_a = 0;
        for (int i = 0; i < 3; ++i) e.src_rgb[i] = rand_src(units), e.src_a[i] = rand_src(units), e.operand_rgb[i] = rnd(4), e.operand_a[i] = 2 + rnd(2);
        break;
    default: break;
    }
}

const uint8_t* ref_bytes() { return reinterpret_cast<const uint8_t*>(g_vram.data()); }

// A card that places its driver-layout textures (bo_place_kinds with kTexLayout) gets them by hw_bo_place, as from
// gpu-srv: one live texture at each address of the reference, which finds its texels through soft::g_keyed
bool places_textures() { return dev()->hw_bo_place && (dev()->bo_place_kinds >> static_cast<uint32_t>(fb::BoKind::kTexLayout) & 1u); }
void unplace_at(uint64_t at) {
    for (size_t i = 0; i < soft::g_keyed.size(); ++i)
        if (soft::g_keyed[i].at == at) {
            dev()->hw_bo_unplace(dev(), soft::g_keyed[i].key, soft::g_keyed[i].bytes);
            soft::g_keyed.erase(soft::g_keyed.begin() + static_cast<ptrdiff_t>(i));
            return;
        }
}
void place_texture(P::Texture& t, uint64_t at, uint64_t size) {
    t.mem = {at, size};
    if (!places_textures()) return;
    unplace_at(at);
    fb::BoPlace q;
    q.kind = fb::BoKind::kTexLayout, q.tex = &t, q.width = t.width, q.height = t.height, q.use = t.use;
    q.bytes = (size + 4095u) & ~uint64_t{4095}, q.align = 4096;
    uint64_t key = 0;
    if (!check(dev()->hw_bo_place(dev(), q, key), "%s: placing a texture %ux%u format %u", g_rig.name.c_str(), t.width, t.height, static_cast<uint32_t>(t.fmt))) return;
    soft::g_keyed.push_back({key, at, q.bytes}), t.mem.vram = key;
}
void forget_textures() { soft::g_keyed.clear(); } // a new card

// Whether the card has a texture of this kind
bool supported(PipeTexTarget target, uint32_t w, uint32_t h, PipeFmt fmt, uint32_t levels, uint32_t depth = 1) {
    P::Texture t;
    t.fmt = fmt, t.target = target, t.width = w, t.height = h, t.depth = target == PipeTexTarget::kCube ? 6 : depth, t.levels = levels, t.driver_layout = true;
    return dev()->pipe_tex_size && dev()->pipe_tex_size(dev(), t) != 0;
}

P::Texture make_texture(PipeTexTarget target, uint32_t w, uint32_t h, PipeFmt fmt, uint32_t levels, uint32_t at, uint32_t depth = 1) {
    P::Texture t;
    const bool cube = target == PipeTexTarget::kCube;
    t.fmt = fmt, t.target = target, t.width = w, t.height = h, t.depth = cube ? 6 : depth, t.levels = levels, t.driver_layout = true;
    const P::FmtInfo& fi = P::fmt_info(fmt);
    const uint32_t n = fi.bytes, block = fi.compressed ? 4 : 1;
    const uint64_t size = dev()->pipe_tex_size(dev(), t);
    check(size && size >= P::linear_size(fmt, target, w, h, 1, levels, 1) && size <= kTexRoom, "texture %ux%u format %u: %lu bytes", w, h, static_cast<uint32_t>(fmt), static_cast<unsigned long>(size));
    place_texture(t, at, std::max(size, P::linear_size(fmt, target, w, h, t.depth, levels, 1)));
    for (uint32_t layer = 0; layer < t.depth; ++layer)
        for (uint32_t l = 0; l < levels; ++l) {
            if (!cube && layer >= std::max(depth >> l, 1u)) break;
            const uint32_t lw = std::max(w >> l, 1u), lh = std::max(h >> l, 1u), bw = (lw + block - 1) / block, bh = (lh + block - 1) / block;
            std::vector<uint8_t> px(size_t{bw} * bh * n);
            for (uint32_t y = 0; y < bh; ++y)
                for (uint32_t x = 0; x < bw; ++x) {
                    auto wave = [&](uint32_t v, uint32_t m) { return static_cast<uint32_t>(127.5 + 127.5 * std::sin(6.2831853 * v / m)); };
                    const uint32_t r = wave(x + layer * bw / 6, bw), g = wave(y, bh), b = 128 + 20 * layer, a = fmt == PipeFmt::kB5G5R5A1Unorm ? 255 : 255 - wave(x + y, bw) / 2;
                    const uint32_t c565 = (r >> 3) << 11 | (g >> 2) << 5 | b >> 3;
                    uint8_t* o = &px[(size_t{y} * bw + x) * n];
                    if (block > 1) { // ends close to each other, every index, either order
                        const uint32_t c2 = c565 ^ 0x0841;
                        const uint32_t ends = rnd(2) ? c565 | c2 << 16 : c2 | c565 << 16, pick = rnd(0x10000) | rnd(0x10000) << 16;
                        memcpy(o + n - 8, &ends, 4), memcpy(o + n - 4, &pick, 4);
                        if (n == 16) {
                            for (int i = 0; i < 8; ++i) o[i] = static_cast<uint8_t>(fmt == PipeFmt::kBc2Unorm ? (a >> 4) * 17 : rnd(256));
                            if (fmt == PipeFmt::kBc3Unorm) o[0] = static_cast<uint8_t>(a), o[1] = static_cast<uint8_t>(a > 12 && rnd(2) ? a - 12 : std::min(a + 12, 255u));
                        }
                        continue;
                    }
                    const uint32_t v = n == 4 ? a << 24 | r << 16 | g << 8 | b : fmt == PipeFmt::kB5G6R5Unorm ? c565
                                       : fmt == PipeFmt::kB4G4R4A4Unorm ? (a >> 4) << 12 | (r >> 4) << 8 | (g >> 4) << 4 | b >> 4
                                                                        : (a >> 7) << 15 | (r >> 3) << 10 | (g >> 3) << 5 | b >> 3;
                    memcpy(o, &v, n);
                }
            const uint32_t cut = bh > 1 ? 1 + rnd(bh - 1) : bh; // in pieces, as glTexSubImage2D does
            bool ok = dev()->pipe_tex_write(dev(), t, l, layer, 0, 0, lw, std::min(cut * block, lh), px.data());
            if (cut < bh) ok &= dev()->pipe_tex_write(dev(), t, l, layer, 0, cut * block, lw, lh - cut * block, &px[size_t{cut} * bw * n]);
            std::vector<uint8_t> back(px.size());
            ok &= g_rig.tex_pixels ? g_rig.tex_pixels(t, l, layer, back.data()) : dev()->pipe_tex_read(dev(), t, l, layer, 0, 0, lw, lh, back.data());
            memcpy(g_mem + soft::texels_at(t.mem.vram) + P::linear_offset(t, l, layer), px.data(), px.size());
            check(ok && back == px, "texture %ux%u format %u level %u read back", w, h, static_cast<uint32_t>(fmt), l);
        }
    return t;
}

// The ColorSurf of a colour buffer in the driver's layout
fb::ColorSurf color_surf(const P::Surface& s) {
    fb::ColorSurf c;
    c.vram_off = s.mem.vram, c.fmt = s.fmt, c.width = s.width, c.height = s.height, c.use = abi::kTexUseTarget;
    c.tiling = s.tiling, c.pitch = s.pitch, c.bytes = s.mem.size;
    return c;
}
// A window's buffer, with its depth (and colour, with tiled_color) in tiles where the card wants that
P::Surface window(PipeFmt fmt, uint32_t at) {
    P::Surface s;
    const bool depth = P::fmt_info(fmt).kind == P::kDepth;
    s.fmt = fmt, s.width = s.tex_width = kW, s.height = s.tex_height = kH, s.pitch = kW * P::fmt_info(fmt).bytes;
    if (!depth && g_rig.color_pitch) s.pitch = g_rig.color_pitch;
    const uint64_t tiled = depth && dev()->pipe_zs_size ? dev()->pipe_zs_size(dev(), fmt, kW, kH, s.pitch) : 0;
    s.driver_zs = tiled, s.mem = {at, std::max(tiled, uint64_t{s.pitch} * kH)};
    if (!depth && g_rig.tiled_color) { // as gpu-srv lays out a colour BO for a target
        fb::ColorSurf c;
        c.fmt = fmt, c.width = kW, c.height = kH, c.use = abi::kTexUseTarget;
        const bool ok = dev()->color_layout(dev(), c) && c.tiling && c.pitch && c.bytes && !(at & (c.align - 1));
        check(ok, "colour layout of format %u", static_cast<uint32_t>(fmt));
        if (ok) s.tiling = c.tiling, s.pitch = c.pitch, s.mem = {at, c.bytes};
    }
    if (g_rig.place) g_rig.place(s);
    return s;
}
// A level of a texture, as gpu-srv describes it to a driver with a layout of its own
P::Surface level_of(const P::Texture& t, uint32_t level, uint32_t layer) {
    P::Surface s;
    s.fmt = t.fmt, s.target = t.target, s.width = std::max(t.width >> level, 1u), s.height = std::max(t.height >> level, 1u), s.level = level, s.layer = layer;
    s.tex_width = t.width, s.tex_height = t.height, s.depth = t.depth, s.levels = t.levels, s.mem = t.mem, s.use = t.use;
    return s;
}

// All pixels of a surface: of the card through the driver's hook for reading, of the software linear
std::vector<uint32_t> pixels(const P::Surface& s, bool card) {
    if (!s.valid()) return std::vector<uint32_t>(size_t{kW} * kH); // no depth buffer
    if (card && s.driver_zs && g_rig.zs_pixels) return g_rig.zs_pixels(s);
    const uint32_t n = P::fmt_info(s.fmt).bytes;
    std::vector<uint8_t> raw(size_t{s.width} * s.height * n);
    if (card && s.tiling) { // as gpu-srv reads a colour BO in the driver's layout
        const fb::ColorSurf c = color_surf(s);
        const P::Rect r{0, 0, s.width, s.height};
        fb::CpuRows v;
        bool ok = dev()->color_read && dev()->color_read(dev(), c, r, raw.data(), s.width * n);
        if (!ok && dev()->color_cpu_begin(dev(), c, r, true, v)) {
            for (uint32_t y = 0; y < s.height; ++y) memcpy(&raw[size_t{y} * s.width * n], v.at + size_t{y} * v.pitch, s.width * n);
            dev()->color_cpu_end(dev(), c, r, false), ok = true;
        }
        check(ok, "reading a colour buffer in the driver's layout");
    } else if (card && (!s.pitch || s.driver_zs)) {
        P::Texture t;
        t.fmt = s.fmt, t.target = s.target, t.width = s.tex_width, t.height = s.tex_height, t.depth = s.depth, t.levels = s.levels, t.mem = s.mem;
        t.pitch = s.pitch, t.driver_zs = s.driver_zs, t.driver_layout = !s.pitch, t.use = s.use;
        check(dev()->pipe_tex_read(dev(), t, s.level, s.layer, 0, 0, s.width, s.height, raw.data()), "reading a surface");
    } else {
        const P::Surface l = card ? s : tight(s);
        for (uint32_t y = 0; y < s.height; ++y) memcpy(&raw[size_t{y} * s.width * n], (card ? vram().data() : ref_bytes()) + l.mem.vram + y * l.pitch, s.width * n);
    }
    std::vector<uint32_t> v(size_t{s.width} * s.height);
    for (size_t i = 0; i < v.size(); ++i) memcpy(&v[i], &raw[i * n], n);
    return v;
}
uint32_t distance(PipeFmt f, uint32_t a, uint32_t b, uint32_t b2) { // largest difference of a component from the range b to b2, in 255ths
    uint32_t d = 0;
    auto part = [&](int shift, int bits) {
        const int m = (1 << bits) - 1, x = static_cast<int>(a >> shift & m), y = static_cast<int>(b >> shift & m), y2 = static_cast<int>(b2 >> shift & m);
        d = std::max(d, static_cast<uint32_t>(std::max({0, x - std::max(y, y2), std::min(y, y2) - x}) * 255 / m));
    };
    if (f == PipeFmt::kB5G6R5Unorm) part(11, 5), part(5, 6), part(0, 5);
    else if (f == PipeFmt::kB5G5R5A1Unorm) part(10, 5), part(5, 5), part(0, 5); // the alpha bit is an X1 window's
    else if (f == PipeFmt::kX8B8G8R8Unorm) part(24, 8), part(16, 8), part(8, 8); // the X byte is no colour
    else if (f == PipeFmt::kZ16Unorm) return static_cast<uint32_t>(std::abs(static_cast<int>(a) - static_cast<int>(b)));
    else if (f == PipeFmt::kZ24UnormS8Uint) return a >> 24 != b >> 24 ? 1u << 24 : static_cast<uint32_t>(std::abs(static_cast<int>(a & 0xffffff) - static_cast<int>(b & 0xffffff)));
    else part(16, 8), part(8, 8), part(0, 8), g_rig.target_alpha ? part(24, 8) : void();
    return d;
}
uint32_t distance(PipeFmt f, uint32_t a, uint32_t b) { return distance(f, a, b, b); }
// A blended pixel as a blender that shifts by 8 leaves it: each component by 255/256, truncated
uint32_t blend_shift8(PipeFmt f, uint32_t v) {
    uint32_t r = v;
    auto part = [&](int shift, int bits) {
        const uint32_t m = (1u << bits) - 1, c = (v >> shift & m) * 255 / m * 255 / 256;
        r = (r & ~(m << shift)) | (c * m + 127) / 255 << shift;
    };
    if (f == PipeFmt::kB5G6R5Unorm) part(11, 5), part(5, 6), part(0, 5);
    else if (f == PipeFmt::kB5G5R5A1Unorm) part(10, 5), part(5, 5), part(0, 5), part(15, 1);
    else if (f == PipeFmt::kX8B8G8R8Unorm) part(24, 8), part(16, 8), part(8, 8);
    else part(16, 8), part(8, 8), part(0, 8), part(24, 8);
    return r;
}
// trunc8: a 565 pixel in 8 bits a channel by bit replication, alpha 1, and the top bits of one in 8 bits
uint32_t rgb565_8888(uint32_t v) {
    const uint32_t r = v >> 11 & 31, g = v >> 5 & 63, b = v & 31;
    return 0xff000000u | (r << 3 | r >> 2) << 16 | (g << 2 | g >> 4) << 8 | (b << 3 | b >> 2);
}
uint32_t rgb8888_565(uint32_t v) { return (v >> 19 & 31) << 11 | (v >> 10 & 63) << 5 | (v >> 3 & 31); }
static_assert(uint64_t{kW} * kH * 4 <= kScratch, "trunc8: the 8888 copy fits the scratch memory behind the reference's");

// Largest step between neighbouring texels of the waves of make_texture up to level `to` (in its smallest one), with the
// quantization of the format's narrowest channel
uint32_t texel_step(const P::Texture& t, uint32_t to) {
    const P::FmtInfo& fi = P::fmt_info(t.fmt);
    const uint32_t q = fi.bytes == 2 ? (t.fmt == PipeFmt::kB4G4R4A4Unorm ? 17 : 8) : fi.compressed ? 16 : 1;
    const uint32_t l = std::min(to, t.levels - 1), side = std::max(std::min(t.width >> l, t.height > 1 ? t.height >> l : t.width >> l), 1u);
    return std::min(255u, static_cast<uint32_t>(std::ceil(127.5 * 6.2831853 / side)) + q);
}

struct Triangles {
    std::vector<float> data;
    fb::tnl::Batch b;
};
// the steps of the card; for a truncating card a quarter step above them: on the steps float ulps would decide the truncation,
// testing float noise rather than the driver, and a quarter step off truncation and rounding agree
float grid(float lo, float hi) { return (std::floor(frnd(lo, hi) * g_rig.subpixel) + (g_rig.subpixel_floor ? 0.25f : 0.0f)) / g_rig.subpixel; }
void random_triangles(Triangles& t, uint32_t n, uint32_t units, const P::State& st, bool extreme, bool sum, bool flat_color) {
    t.b = {}, t.b.units = units ? 32 - static_cast<uint32_t>(__builtin_clz(units)) : 0, t.b.stride = 6 + 4 * t.b.units, t.b.verts = n * 3;
    t.data.assign(size_t{t.b.verts} * t.b.stride, 0);
    const float sub = g_rig.subpixel, quarter = g_rig.subpixel_floor ? 0.25f / sub : 0.0f;
    const float lo = std::ceil(dev()->tnl_coord_min * sub) / sub + quarter, hi = std::floor(dev()->tnl_coord_max * sub) / sub - (quarter > 0 ? 1 / sub - quarter : 0.0f);
    for (uint32_t i = 0; i < n; ++i) {
        const P::TexBinding& b0 = st.tex[1][0];
        const bool mip = b0.tex.levels > 1 && b0.samp.mip != abi::PipeMipFilter::kNone;
        const bool persp = t.b.units && rnd(2) && (g_rig.persp_mip || !mip);
        const float cx = frnd(0, kW), cy = frnd(0, kH), size = n > 100 ? frnd(3, 30) : one_in(8) ? 900 : frnd(5, 120);
        const uint32_t flat[2] = {rnd(~0u), rnd(~0u)};
        const float zc = frnd(0.1f, 0.9f), q = one_in(2) ? 1.0f : frnd(0.5f, 2);
        for (uint32_t k = 0; k < 3; ++k) {
            fb::tnl::Vertex v;
            v.x = grid(cx - size, cx + size), v.y = grid(cy - size, cy + size);
            if (g_rig.in_range) v.x = std::clamp(v.x, lo, hi), v.y = std::clamp(v.y, lo, hi);
            v.z = std::clamp(zc + frnd(-0.1f, 0.1f), 0.0f, 1.0f), v.rhw = persp ? frnd(0.3f, 1.5f) : 1.0f;
            const bool one = persp || flat_color; // the card has colours linear on the screen, the software pipe with perspective
            v.argb = one ? flat[0] : rnd(~0u) ^ rnd(~0u) << 9, v.spec = one ? flat[1] : rnd(~0u) ^ rnd(~0u) << 9;
            if (g_rig.flat_hue && !one) { // the triangle's two hues and alpha, an intensity per vertex
                auto shade = [](uint32_t hue, uint32_t lum) {
                    uint32_t c = 0;
                    for (uint32_t b = 0; b < 24; b += 8) c |= ((hue >> b & 255) * lum + 127) / 255 << b;
                    return c;
                };
                const uint32_t lum = rnd(256); // one for both colours: their sum keeps one hue
                v.argb = (flat[0] & 0xff000000u) | shade(flat[0], lum), v.spec = (v.spec & 0xff000000u) | shade(flat[1], lum);
            }
            if (!sum) v.spec &= 0xff000000u;
            if (extreme) // exact colours, the secondary one too
                v.argb = (flat[0] & 1 ? 255u << 24 : 0) | (flat[0] & 2 ? 255u << 16 : 0) | (flat[0] & 4 ? 255u << 8 : 0) | (flat[0] & 8 ? 255u : 0), v.spec &= 0xff000000u;
            float* o = &t.data[size_t{i * 3 + k} * t.b.stride];
            memcpy(o, &v, sizeof(v));
            for (uint32_t u = 0; u < t.b.units; ++u) {
                const P::Texture& tex = st.tex[1][u].tex;
                const float at = u ? 0.9f : 0.6f, so = static_cast<float>(static_cast<int>(flat[0] >> 8 & 15)) - 8;
                float c[4] = {((v.x - cx) / 64 * at + so) * q, ((v.y - cy) / 64 * at - so) * q, 0, q};
                if (tex.target == PipeTexTarget::kRect) {
                    c[0] = (c[0] / q - so) * static_cast<float>(tex.width) * q, c[1] = (c[1] / q + so) * static_cast<float>(tex.height) * q;
                } else if (tex.target == PipeTexTarget::kCube) { // directions around one, away from the zero vector
                    const uint32_t dir = flat[1] >> 8;
                    for (int a = 0; a < 3; ++a) c[a] = (dir >> a & 1 ? 1.0f : -1.0f) * (dir >> 3 & 3) * 0.5f + frnd(-0.9f, 0.9f) + (dir >> 5 & 3) * (a == 1 ? 0.9f : 0.2f);
                    c[3] = 1;
                } else if (tex.target == PipeTexTarget::k3D) {
                    c[2] = (static_cast<float>(flat[1] >> 8 & 15) / 8 + (v.x + v.y + 0.6f) / 200) * q; // pixels are not between texels
                }
                memcpy(o + 6 + 4 * u, c, 16);
            }
        }
        if (g_rig.triangle) {
            fb::tnl::Vertex v[3];
            for (uint32_t k = 0; k < 3; ++k) memcpy(&v[k], &t.data[size_t{i * 3 + k} * t.b.stride], sizeof(v[k]));
            g_rig.triangle(st, v);
            for (uint32_t k = 0; k < 3; ++k) memcpy(&t.data[size_t{i * 3 + k} * t.b.stride], &v[k], sizeof(v[k]));
        }
    }
    t.b.data = t.data.data();
}

// The software pipe addresses its depth buffer in rows
// The software pipe's bytes of a surface, to draw a scene again from the same start
std::vector<uint8_t> ref_save(const P::Surface& s) {
    if (!s.valid()) return {};
    const P::Surface l = tight(s);
    return {ref_bytes() + l.mem.vram, ref_bytes() + l.mem.vram + size_t{l.pitch} * s.height};
}
void ref_load(const P::Surface& s, const std::vector<uint8_t>& v) {
    if (!v.empty()) memcpy(g_mem + tight(s).mem.vram, v.data(), v.size());
}

// The border colour at the precision of the unorm components of up to 8 bits that give each output component through
// the texture's swizzle, rounded to the nearest step
void stored_border(const P::Texture& t, float* c) {
    uint32_t bits[4] = {8, 8, 8, 8};
    switch (t.fmt) {
    case PipeFmt::kB5G6R5Unorm: bits[0] = 5, bits[1] = 6, bits[2] = 5, bits[3] = 0; break;
    case PipeFmt::kB5G5R5A1Unorm: bits[0] = bits[1] = bits[2] = 5, bits[3] = 1; break;
    case PipeFmt::kB4G4R4A4Unorm: bits[0] = bits[1] = bits[2] = bits[3] = 4; break;
    case PipeFmt::kR8Unorm: bits[1] = bits[2] = bits[3] = 0; break;
    case PipeFmt::kR8G8Unorm: bits[2] = bits[3] = 0; break;
    case PipeFmt::kB8G8R8A8Unorm: case PipeFmt::kR8G8B8A8Unorm: case PipeFmt::kBc1Unorm: case PipeFmt::kBc2Unorm: case PipeFmt::kBc3Unorm: break;
    default: return;
    }
    for (int k = 0; k < 4; ++k) {
        const uint32_t n = t.swizzle[k] <= abi::kPipeSwzA ? bits[t.swizzle[k]] : 0u;
        if (!n) continue;
        const float top = static_cast<float>((1u << n) - 1);
        c[k] = static_cast<float>(static_cast<int>(std::clamp(c[k], 0.0f, 1.0f) * top + 0.5f)) / top;
    }
}

void on_reference(P::State& st, const P::Clear* c, const fb::tnl::Batch* b) {
    const bool tiled = st.zs.driver_zs;
    const uint32_t tiling = st.color[0].tiling;
    st.zs.driver_zs = false, st.color[0].tiling = 0;
    std::vector<float> border;
    for (uint32_t u = 0; g_rig.border_in_format && u < g_rig.units; ++u) {
        P::Sampler& s = st.tex[1][u].samp;
        border.insert(border.end(), s.border, s.border + 4);
        stored_border(st.tex[1][u].tex, s.border);
    }
    if (c) card_clear(nullptr, st, *c);
    if (b) card_draw(nullptr, st, *b);
    for (uint32_t u = 0; u < border.size() / 4; ++u) memcpy(st.tex[1][u].samp.border, &border[u * 4], sizeof(float) * 4);
    st.zs.driver_zs = tiled, st.color[0].tiling = tiling;
}
bool clear_both(P::State& st, const P::Clear& c) {
    const bool ok = dev()->pipe_clear(dev(), st, c);
    on_reference(st, &c, nullptr);
    return ok;
}

// A texture written between two draws that have the rest of the state in common
void test_upload() {
    if (jumping()) return;
    g_rig.open();
    g_where = g_rig.name + ", upload";
    auto f = std::make_unique<P::Fixed>();
    std::unique_ptr<P::State> st(new_state(*f));
    st->ncolor = 1, st->color[0] = window(g_rig.window_fmt, kColorAt);
    f->unit[0].flags = abi::kPipeEnvEnable;
    plain_env(f->unit[0].env), f->unit[0].env.op_rgb = f->unit[0].env.op_a = static_cast<uint32_t>(PipeEnvOp::kReplace);
    P::TexBinding& b = st->tex[1][0];
    b.tex = make_texture(PipeTexTarget::k2D, 8, 8, PipeFmt::kB8G8R8A8Unorm, 1, g_rig.tex_at), b.samp.mip = abi::PipeMipFilter::kNone;
    Triangles tri;
    random_triangles(tri, 1, 1, *st, false, false, false);
    const float lo = g_rig.in_range ? std::max(-1.0f, dev()->tnl_coord_min) : -1.0f, at[3][2] = {{lo, lo}, {3 * kW, lo}, {lo, 3 * kH}};
    for (uint32_t i = 0; i < 3; ++i) memcpy(&tri.data[i * tri.b.stride], at[i], 8);
    for (uint32_t i = 0; i < 4; ++i) {
        const std::vector<uint32_t> px(64, rnd(~0u));
        const bool ok = dev()->pipe_tex_write(dev(), b.tex, 0, 0, 0, 0, 8, 8, px.data()) && dev()->draw_tris(dev(), *st, tri.b);
        g_rig.finish();
        std::vector<uint32_t> got = pixels(st->color[0], true);
        const uint32_t keep = g_rig.target_alpha ? ~0u : 0xffffffu;
        for (uint32_t& v : got) v = (v ^ px[0]) & keep;
        check(ok && got == std::vector<uint32_t>(got.size(), 0), "%s %u", g_where.c_str(), i);
    }
}

bool same_memory(const std::vector<uint8_t>& want) { // what follows the memory of the surfaces is of the driver
    const uint64_t end = g_rig.heap_at && g_rig.heap_at < dev()->vram_bytes ? g_rig.heap_at : dev()->vram_bytes;
    return std::equal(want.begin(), want.begin() + static_cast<ptrdiff_t>(end), vram().begin());
}
// A copy in one surface, overlapping or not, or to another one: every byte of the card's memory
void test_blit(const P::Surface& from) {
    if (from.tiling || !dev()->pipe_blit) return; // copies of the driver's layout: color_2d, not the bytes of linear rows
    g_rig.finish(); // the CPU writes the source below: after the engine's last draw, which the closest modes do not read back
    P::Surface to = from;
    if (rnd(2)) to.mem.vram = from.driver_zs && g_rig.second_depth_at ? g_rig.second_depth_at : g_rig.second_at;
    const uint32_t n = P::fmt_info(from.fmt).bytes, w = 1 + rnd(200), h = 1 + rnd(120);
    const P::Rect sr{rnd(kW - w), rnd(kH - h), w, h};
    P::Rect dr{rnd(kW - w), rnd(kH - h), w, h};
    if (rnd(2)) dr.x = std::min(sr.x + rnd(8), kW - w), dr.y = std::min(sr.y + rnd(3), kH - h);
    for (uint32_t i = 0; i < kW * kH * n; ++i) vram()[from.mem.vram + i] = static_cast<uint8_t>(rnd(256));
    std::vector<uint8_t> want = vram();
    for (uint32_t y = 0; y < h; ++y)
        memcpy(&want[to.mem.vram + (dr.y + y) * to.pitch + dr.x * n], &vram()[from.mem.vram + (sr.y + y) * from.pitch + sr.x * n], w * n);
    // tiled depth: copied or declined, the words as the driver reads them; dr of the destination from sr of the source
    std::vector<uint32_t> zwant;
    if (from.driver_zs) {
        const std::vector<uint32_t> src = pixels(from, true);
        zwant = to.mem.vram == from.mem.vram ? src : pixels(to, true);
        for (uint32_t y = 0; y < h; ++y)
            for (uint32_t x = 0; x < w; ++x) zwant[size_t{dr.y + y} * kW + dr.x + x] = src[size_t{sr.y + y} * kW + sr.x + x];
    }
    const bool ok = dev()->pipe_blit(dev(), to, dr, from, sr, abi::PipeFilter::kNearest, false, false);
    g_rig.finish();
    if (from.driver_zs) return (void)check(!ok || pixels(to, true) == zwant, "%s: blit of tiled depth %ux%u from %u,%u to %u,%u", g_where.c_str(), w, h, sr.x, sr.y, dr.x, dr.y);
    check(ok && same_memory(want), "%s: blit of %ux%u from %u,%u to %u,%u", g_where.c_str(), w, h, sr.x, sr.y, dr.x, dr.y);
}

// The hooks of the 2D commands: every byte of the card's memory after each
void test_2d(uint32_t rounds) {
    if (jumping()) return;
    g_rig.open();
    std::vector<uint8_t> want = vram();
    for (uint32_t round = 0; round < rounds; ++round) {
        const uint32_t op = rnd(5), pitch = 32 * (2 + rnd(9)), at = 4 * (1 + rnd(800000)), from = one_in(2) ? at : 4 * (1 + rnd(800000));
        const uint32_t w = op == 2 ? 8 * (1 + rnd(pitch / 8 - 1)) : 4 + rnd(pitch - 4), h = 4 + rnd(150), c = rnd(0x1000000), c2 = rnd(0x1000000);
        const uint32_t x = op >= 3 ? 0 : rnd(pitch - w + 1), y = op >= 3 ? 0 : rnd(50), sx = rnd(pitch - w + 1), sy = rnd(50);
        auto row = [&](std::vector<uint8_t>& v, uint32_t base, uint32_t l) { return &v[base + l * pitch * 4]; };
        std::vector<uint32_t> px(w * h, c);
        bool ok = false;
        g_where = g_rig.name + ", 2D hook " + std::to_string(op);
        // Ops 3 and 4 were the depth clear hooks, gone with the old 3D commands; the random sequence stays
        if (op >= 3 || (op == 2 && !dev()->hw_blit_mono1bpp)) continue;
        if (op == 0) {
            ok = dev()->hw_fill_rect(dev(), at, pitch, x, y, w, h, c);
        } else if (op == 1) {
            if (at != from && at < from + (sy + h) * pitch * 4 && from < at + (y + h) * pitch * 4) continue; // the hook takes whole surfaces
            for (uint32_t i = 0; i < 4096; ++i) want[from + rnd((sy + h) * pitch * 4)] = static_cast<uint8_t>(rnd(256));
            vram() = want;
            for (uint32_t l = 0; l < h; ++l) memcpy(&px[l * w], row(want, from, sy + l) + sx * 4, w * 4);
            ok = dev()->hw_blit_2d(dev(), at, from, pitch, x, y, sx, sy, w, h);
        } else {
            std::vector<uint8_t> bits(w / 8 * h);
            for (uint32_t i = 0; i < w * h; ++i) {
                if (!(i & 7)) bits[i / 8] = static_cast<uint8_t>(rnd(256));
                px[i] = bits[i / 8] >> (7 - (i & 7)) & 1 ? c : c2;
            }
            ok = dev()->hw_blit_mono1bpp(dev(), at, pitch, x, y, w, h, c, c2, bits.data(), bits.size());
        }
        for (uint32_t l = 0; l < h; ++l) memcpy(row(want, at, y + l) + x * 4, &px[l * w], w * 4);
        g_rig.finish();
        check(ok && same_memory(want), "%s, %ux%u at %u,%u of %x, pitch %u", g_where.c_str(), w, h, x, y, at, pitch);
        want = vram();
    }
}

struct Totals {
    uint64_t scenes = 0, drawn = 0, differ = 0, software = 0, closest = 0, closest_sat = 0; // closest_sat: compared
};

void random_sampler(P::Sampler& s, P::Texture& t) {
    s = {};
    const bool rect = t.target == PipeTexTarget::kRect, cube = t.target == PipeTexTarget::kCube;
    constexpr uint32_t kClamps = 1u << static_cast<uint32_t>(abi::PipeWrap::kClampToEdge) | 1u << static_cast<uint32_t>(abi::PipeWrap::kClamp) | 1u << static_cast<uint32_t>(abi::PipeWrap::kClampToBorder);
    const bool volume = t.target == PipeTexTarget::k3D;
    uint32_t modes = g_rig.caps.tex_wraps & (rect || cube ? kClamps : ~0u);
    if (volume || (cube && !g_rig.cube_border)) modes &= ~(1u << static_cast<uint32_t>(abi::PipeWrap::kClampToBorder));
    for (int i = 0; i < (volume ? 3 : 2); ++i) s.wrap[i] = pick<abi::PipeWrap>(modes);
    // the two clamps that see the border need different modes of it for the whole unit
    for (int i = 0; i < 2; ++i)
        if (s.wrap[i] == abi::PipeWrap::kClamp && s.wrap[1 - i] == abi::PipeWrap::kClampToBorder) s.wrap[i] = abi::PipeWrap::kClampToBorder;
    if (!g_rig.mixed_clamps)
        for (int i = 0; i < 2; ++i)
            if (s.wrap[i] == abi::PipeWrap::kClampToEdge && (s.wrap[1 - i] == abi::PipeWrap::kClampToBorder || s.wrap[1 - i] == abi::PipeWrap::kClamp)) s.wrap[i] = s.wrap[1 - i];
    s.min = rnd(4) ? abi::PipeFilter::kLinear : abi::PipeFilter::kNearest, s.mag = rnd(4) ? abi::PipeFilter::kLinear : abi::PipeFilter::kNearest;
    s.mip = rect || cube ? abi::PipeMipFilter::kNone : static_cast<abi::PipeMipFilter>(rnd(3));
    if (cube) s.min = s.mag, s.cube_faces = true;
    for (const abi::PipeWrap w : s.wrap)
        if (w == abi::PipeWrap::kClamp) s.min = s.mag; // the coordinate of GL_CLAMP ends at the edge for both or none
    rand_reg(s.border);
    if (one_in(3) && s.mip != abi::PipeMipFilter::kNone && g_rig.lod_bias) { // in the steps of the card, off their ends
        const int k = static_cast<int>(rnd(180)) - 60;
        s.lod_bias = (static_cast<float>(k) + 0.01f) / (k < 0 ? g_rig.bias_below : g_rig.bias_above);
    }
    if (t.levels <= 3 || s.mip == abi::PipeMipFilter::kNone || !g_rig.lod_clamps) return;
    if (one_in(5)) t.base_level = 1, t.max_level = 2, s.min = s.mag;
    else if (one_in(5)) {
        s.min_lod = static_cast<float>(rnd(2)), s.max_lod = s.min_lod + static_cast<float>(rnd(3));
        if (s.max_lod > 0) s.min = s.mag; // otherwise it is always the filter for magnification
    }
}

// modulate_shift8: the threshold of the card nearest the reference; false without modulated alpha
bool shift8_threshold(const P::State& st, uint32_t units, float& grid) {
    bool mod = false;
    for (uint32_t u = 0; u < g_rig.units; ++u) mod |= (units >> u & 1) && st.ff->unit[u].env.op_a == static_cast<uint32_t>(PipeEnvOp::kModulate);
    grid = static_cast<float>((256 * std::round((st.ff->alpha_ref * 255.0 * 255 - 128) / 256) + 128) / (255.0 * 255));
    return g_rig.modulate_shift8 && mod;
}
// Alpha within this of the reference leaves the alpha test to the card's rounding: half a step of the vertex colours, a
// step of whole colour starts, the texture slack (in 255ths); exact half steps on the threshold from linear filters
// (GL_CLAMP's border and edge texel) or GL_ADD_SIGNED, within the float rounding of the reference (scale: of the shifts)
// (modulate_shift8: from the reference to the card's threshold, around their middle)
float alpha_half(const P::State& st, uint32_t units, uint32_t slack, double scale) {
    bool ties = false;
    for (uint32_t u = 0; u < g_rig.units; ++u) {
        const P::Sampler& s = st.tex[1][u].samp;
        ties |= (units >> u & 1) && (s.min == abi::PipeFilter::kLinear || s.mag == abi::PipeFilter::kLinear || s.mip == abi::PipeMipFilter::kLinear ||
                                     st.ff->unit[u].env.op_a == static_cast<uint32_t>(PipeEnvOp::kAddSigned));
    }
    const float half = std::max({g_rig.vertex_color_bits ? 0.5f / static_cast<float>((1u << g_rig.vertex_color_bits) - 1) : 0.0f, g_rig.color_start ? 1.0f / 255 : 0.0f,
                                 static_cast<float>(slack) / 255, ties ? static_cast<float>(scale) * 0x1p-18f : 0.0f});
    float grid;
    if (!shift8_threshold(st, units, grid)) return half;
    // a product near the threshold has factors of a sum up to 255 + the threshold, each off by half a step
    const float factors = (127.75f + std::max(grid, st.ff->alpha_ref) * 127.5f) / (255.0f * 255);
    return std::fabs(grid - st.ff->alpha_ref) / 2 + std::max(half, factors);
}
// Pixels whose colour or depth differ with the alpha reference, moved by center, half above and below it; reference()
// draws the scene in the software pipe, which is back at its start after this
std::vector<bool> undecided_alpha(P::State& st, P::Fixed& f, float half, const std::function<void()>& reference, float center = 0) {
    if (half <= 0 || f.alpha_func == PipeCompare::kAlways || f.alpha_func == PipeCompare::kNever) return {};
    const float ref0 = f.alpha_ref;
    const std::vector<uint8_t> start[2] = {ref_save(st.color[0]), ref_save(st.zs)};
    std::vector<uint32_t> edge[2][2];
    for (int k = 0; k < 2; ++k) {
        f.alpha_ref = ref0 + center + (k ? half : -half);
        reference();
        edge[k][0] = pixels(st.color[0], false), edge[k][1] = st.zs.valid() ? pixels(st.zs, false) : std::vector<uint32_t>();
        ref_load(st.color[0], start[0]), ref_load(st.zs, start[1]);
    }
    f.alpha_ref = ref0;
    std::vector<bool> undecided(size_t{kW} * kH);
    for (uint32_t i = 0; i < kW * kH; ++i) undecided[i] = edge[0][0][i] != edge[1][0][i] || (!edge[0][1].empty() && edge[0][1][i] != edge[1][1][i]);
    return undecided;
}

LodScene lod_scene(const fb::tnl::Batch& b) {
    LodScene g;
    for (uint32_t i = 0; i < b.verts; ++i) {
        const float w = 1.0f / b.vertex(i).rhw;
        g.w_min = i ? std::min(g.w_min, w) : w, g.w_max = i ? std::max(g.w_max, w) : w;
    }
    for (uint32_t i = 0; i + 3 <= b.verts; i += 3) {
        float skew = 0;
        for (uint32_t u = 0; u < std::max(b.units, 1u); ++u) {
            double x[3], y[3], w[3];
            for (uint32_t k = 0; k < 3; ++k) {
                const fb::tnl::Vertex& v = b.vertex(i + k);
                x[k] = v.x, y[k] = v.y, w[k] = double{v.rhw} * (b.units ? b.tex(i + k, u)[3] : 1.0f);
            }
            const double x1 = x[1] - x[0], y1 = y[1] - y[0], x2 = x[2] - x[0], y2 = y[2] - y[0], area = x1 * y2 - x2 * y1;
            if (area == 0) continue;
            const double w1 = w[1] - w[0], w2 = w[2] - w[0], dx = (w1 * y2 - w2 * y1) / area, dy = (x1 * w2 - x2 * w1) / area;
            const double wmin = std::min({w[0], w[1], w[2]});
            skew = std::max(skew, wmin > 0 ? static_cast<float>(std::log2(1 + std::max(std::fabs(dx), std::fabs(dy)) / wmin)) : 64.0f);
        }
        g.tri_skew.push_back(skew), g.fwd_skew = std::max(g.fwd_skew, skew);
    }
    return g;
}

float lod_error(const P::TexBinding& b, const LodScene& g) { return g_rig.lod_error_of ? g_rig.lod_error_of(b, g) : g_rig.lod_error; }

// The reference with the level of detail of each unit biased by -lod_error() and +lod_error(), for units with mipmaps:
// colours and depths, empty without such units
struct LodRefs {
    std::vector<uint32_t> c[2], z[2];
};
LodRefs lod_refs(P::State& st, uint32_t units, const LodScene& g, const std::function<void()>& reference, float extra = 0) {
    LodRefs r;
    std::vector<float> e(g_rig.units);
    bool any = false;
    for (uint32_t u = 0; u < g_rig.units; ++u) {
        const P::TexBinding& b = st.tex[1][u];
        e[u] = lod_error(b, g) + extra, any |= (units >> u & 1) && b.samp.mip != abi::PipeMipFilter::kNone && e[u] > 0;
    }
    if (!any) return r;
    const std::vector<uint8_t> start[2] = {ref_save(st.color[0]), ref_save(st.zs)};
    for (int k = 0; k < 2; ++k) {
        for (uint32_t u = 0; u < g_rig.units; ++u) st.tex[1][u].samp.lod_bias += k ? 2 * e[u] : -e[u];
        reference();
        r.c[k] = pixels(st.color[0], false), r.z[k] = pixels(st.zs, false);
        ref_load(st.color[0], start[0]), ref_load(st.zs, start[1]);
    }
    for (uint32_t u = 0; u < g_rig.units; ++u) st.tex[1][u].samp.lod_bias -= e[u];
    return r;
}

// The references of lod_refs, and with Rig::lod_skew for the triangles above 1/16 level references biased further by
// their skew, in tiers of up to 1/4, 1, 4 and more levels, each with the pixels its triangles may cover (one around them)
struct LodTier {
    LodRefs refs;
    std::vector<bool> mask;
    float extra = 0; // levels beyond the narrow references
    uint32_t tris = 0;
};
struct LodCheck {
    LodRefs narrow;
    std::vector<LodTier> tiers;
};
LodCheck lod_check(P::State& st, uint32_t units, const fb::tnl::Batch& b, const LodScene& g, const std::function<void()>& reference) {
    LodCheck c;
    c.narrow = lod_refs(st, units, g, reference);
    if (g_rig.lod_skew <= 0 || c.narrow.c[0].empty()) return c;
    static constexpr float kTop[] = {0.25f, 1, 4, 1e9f};
    auto tier_of = [](float e) { uint32_t k = 0; while (e > kTop[k]) ++k; return k; };
    LodTier t[4];
    for (const float k : g.tri_skew) {
        const float e = k * g_rig.lod_skew;
        if (e > 1.0f / 16) t[tier_of(e)].extra = std::max(t[tier_of(e)].extra, std::min(e, 32.0f)), ++t[tier_of(e)].tris;
    }
    auto edge = [](const fb::tnl::Vertex& p, const fb::tnl::Vertex& q, double x, double y) { return (double{q.x} - p.x) * (y - p.y) - (double{q.y} - p.y) * (x - p.x); };
    for (uint32_t n = 0; n < 4; ++n) {
        if (!t[n].tris) continue;
        t[n].refs = lod_refs(st, units, g, reference, t[n].extra), t[n].mask.assign(size_t{kW} * kH, false);
        for (uint32_t i = 0; i < g.tri_skew.size(); ++i) {
            const float e = g.tri_skew[i] * g_rig.lod_skew;
            if (e <= 1.0f / 16 || tier_of(e) != n) continue;
            const fb::tnl::Vertex &v0 = b.vertex(i * 3), &v1 = b.vertex(i * 3 + 1), &v2 = b.vertex(i * 3 + 2);
            const int x0 = std::max(0, static_cast<int>(std::floor(std::min({v0.x, v1.x, v2.x}))) - 1);
            const int x1 = std::min(static_cast<int>(kW) - 1, static_cast<int>(std::max({v0.x, v1.x, v2.x})) + 1);
            const int y0 = std::max(0, static_cast<int>(std::floor(std::min({v0.y, v1.y, v2.y}))) - 1);
            const int y1 = std::min(static_cast<int>(kH) - 1, static_cast<int>(std::max({v0.y, v1.y, v2.y})) + 1);
            for (int y = y0; y <= y1; ++y)
                for (int x = x0; x <= x1; ++x) {
                    const double px = x + 0.5, py = y + 0.5, e0 = edge(v0, v1, px, py), e1 = edge(v1, v2, px, py), e2 = edge(v2, v0, px, py);
                    if (!((e0 >= 0 && e1 >= 0 && e2 >= 0) || (e0 <= 0 && e1 <= 0 && e2 <= 0))) continue;
                    for (int k = 0; k < 9; ++k) {
                        const int nx = x + k % 3 - 1, ny = y + k / 3 - 1;
                        if (nx >= 0 && ny >= 0 && nx < static_cast<int>(kW) && ny < static_cast<int>(kH)) t[n].mask[static_cast<size_t>(ny) * kW + static_cast<size_t>(nx)] = true;
                    }
                }
        }
        c.tiers.push_back(std::move(t[n]));
    }
    return c;
}

// The triangles tnl makes of a draw, kept for the reference and passed on to the card
std::vector<float> g_tnl_tris;
fb::tnl::Batch g_tnl_last;
bool keep_tris(fb::FbDev* d, const P::State& st, const fb::tnl::Batch& b) {
    g_tnl_tris.insert(g_tnl_tris.end(), b.data, b.data + size_t{b.verts} * b.stride), g_tnl_last = b;
    return d->draw_tris(d, st, b);
}

// Smooth lines and points of a card that blends: tnl's alpha ramps (closest modes, noted), drawn as the software draws
// the same triangles; their error against the box filter is fixed_test's (gpu-srv/test). Cards without source alpha
// blending keep the noted aliased primitives.
void test_smooth(uint32_t rounds) {
    using F = abi::PipeBlendFactor;
    const abi::PipeCaps& caps = g_rig.caps;
    if (jumping() || !(caps.blend_src >> static_cast<uint32_t>(F::kSrcAlpha) & 1) || !(caps.blend_dst >> static_cast<uint32_t>(F::kOneMinusSrcAlpha) & 1)) return;
    g_rig.open();
    uint32_t worst = 0, compared = 0;
    std::set<std::string> others;
    for (uint32_t r = 0; r < rounds; ++r) {
        const bool points = r & 1;
        g_where = g_rig.name + (points ? ", smooth points " : ", smooth lines ") + std::to_string(r);
        auto f = std::make_unique<P::Fixed>();
        std::unique_ptr<P::State> st(new_state(*f));
        const PipeFmt cf = g_rig.color_fmts[0], zf = g_rig.depth_for ? g_rig.depth_for(cf) : PipeFmt::kNone; // as the pictures draw
        if (g_rig.color_target) g_rig.color_target(cf);
        st->ncolor = 1, st->color[0] = window(cf, kColorAt), st->vp = {0, 0, kW, kH, 0, 1};
        if (zf != PipeFmt::kNone) st->zs = window(zf, g_rig.depth_at);
        plain_env(f->unit[0].env);
        P::Blend& b = st->blend[0];
        b.enable = true, b.src_rgb = b.src_a = F::kSrcAlpha, b.dst_rgb = b.dst_a = F::kOneMinusSrcAlpha;
        if (r >> 1 & 1) b.src_a = F::kZero, b.dst_a = F::kOne; // the destination alpha kept, for cards that do not blend it
        st->rs.flags |= points ? abi::kPipeRsPointSmooth : abi::kPipeRsLineSmooth;
        st->rs.line_width = frnd(0.5f, 6), st->rs.point_size = frnd(0.5f, 12);
        float color[4];
        rand_reg(color), color[3] = 1;
        for (int k = 0; k < 4; ++k) memcpy(&st->attrib_value[abi::kFixedColor][k], &color[k], 4);
        std::vector<float> pos;
        for (uint32_t i = 0; i < 8; ++i) pos.insert(pos.end(), {frnd(-0.9f, 0.9f), frnd(-0.9f, 0.9f), 0.0f, 1.0f});
        st->nattrib = 1, st->attrib[0] = {static_cast<uint8_t>(abi::kFixedPosition), 0, PipeFmt::kR32G32B32A32Float, 0};
        st->vb[0] = {{reinterpret_cast<uintptr_t>(pos.data()), pos.size() * 4}, 16, 0};
        P::Clear c;
        c.mask = abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearNoMasks, c.depth = 1, rand4(c.color, 0, 1);
        bool ok = clear_both(*st, c);
        P::Draw d;
        d.prim = points ? abi::PipePrim::kPoints : static_cast<abi::PipePrim>(1 + rnd(3)), d.count = 8;
        g_notes.clear(), g_tnl_tris.clear();
        fb::tnl::Cursor at;
        fb::tnl::Result res;
        do {
            uint32_t budget = 1u << 16;
            res = fb::tnl::draw(dev(), *st, d, at, budget, keep_tris);
        } while (res == fb::tnl::Result::kMore);
        g_rig.finish();
        ok &= res == fb::tnl::Result::kDone;
        check(ok && g_notes.erase(points ? "smooth points" : "smooth lines"), "%s: draw", g_where.c_str());
        if (!g_notes.empty()) { // the card draws the ramps in a closest mode of its own (as flat alpha)
            for (const std::string& n : g_notes) others.insert(n);
            continue;
        }
        if (!g_rig.smooth_uncompared.empty()) continue;
        ++compared;
        fb::tnl::Batch all = g_tnl_last;
        all.data = g_tnl_tris.data(), all.verts = static_cast<uint32_t>(g_tnl_tris.size() / std::max(all.stride, 1u));
        if (all.verts) on_reference(*st, nullptr, &all);
        const std::vector<uint32_t> hw = pixels(st->color[0], true), ref = pixels(st->color[0], false);
        // the ramps rise by 255 a pixel: the card's grid of subpixel steps moves them by up to 255 / subpixel
        const uint32_t grid = static_cast<uint32_t>(std::ceil(255.0f / std::max(g_rig.subpixel, 1.0f)));
        const uint32_t tol = (P::fmt_info(st->color[0].fmt).bytes == 2 ? 9 : 2) + grid; // a step of 5 bits
        uint32_t differ = 0, cover = 0;
        for (uint32_t i = 0; i < hw.size(); ++i) {
            const uint32_t dist = distance(st->color[0].fmt, hw[i], ref[i]);
            cover += ref[i] != ref[0], differ += dist > tol, worst = std::max(worst, dist);
        }
        check(differ <= 4 + cover / 100, "%s: %u of %u pixels differ", g_where.c_str(), differ, cover);
    }
    std::string modes;
    for (const std::string& n : others) modes += (modes.empty() ? ", not compared where the card noted: " : ", ") + n;
    if (!g_rig.smooth_uncompared.empty()) modes += ", not compared: " + g_rig.smooth_uncompared;
    printf("%-18s %u scenes of smooth lines and points, %u compared, largest difference %u%s\n", g_rig.name.c_str(), rounds, compared, worst, modes.c_str());
}

void test_pictures(uint32_t rounds) {
    const SceneSel& sel = scene_sel();
    static uint32_t passes;
    if (sel.jump) g_seed = sel.rng[0];
    const uint64_t rng0 = g_seed;
    g_rig.open();
    // the rig names its board in open()
    const bool mine = !sel.where.empty() && sel.where.rfind(g_rig.name + ", scene ", 0) == 0 && ++passes == sel.pass;
    if (sel.jump && !mine) return;
    // the scenes before the selected one without output: stdout to /dev/null
    struct Quiet {
        int saved = -1;
        void on() {
            if (saved >= 0) return;
            fflush(stdout), saved = dup(1);
            const int null = ::open("/dev/null", O_WRONLY);
            if (null >= 0) dup2(null, 1), close(null);
        }
        void off() {
            if (saved < 0) return;
            fflush(stdout), dup2(saved, 1), close(saved), saved = -1;
        }
        ~Quiet() { off(); }
    } quiet;
    g_where = g_rig.name + ", old hooks";
    const uint64_t old = g_rig.old_hooks ? g_rig.old_hooks() : 0;
    const abi::PipeCaps& caps = g_rig.caps;
    const bool two = caps.fixed_flags & abi::kPipeFixedTwoStencil;
    // GL masks the stencil clear value and clamps the reference to the card's stencil bits
    const uint32_t smax = caps.stencil_bits && caps.stencil_bits < 8 ? (1u << caps.stencil_bits) - 1 : 255;
    std::vector<P::Texture> tex;
    auto add = [&](PipeTexTarget target, uint32_t w, uint32_t h, PipeFmt f, uint32_t levels, uint32_t depth = 1) {
        if (!supported(target, w, h, f, levels, depth)) return;
        tex.push_back(make_texture(target, w, h, f, levels, g_rig.tex_at + static_cast<uint32_t>(tex.size()) * kTexRoom, depth));
    };
    add(PipeTexTarget::k2D, 64, 64, PipeFmt::kB8G8R8A8Unorm, 7), add(PipeTexTarget::k2D, 128, 32, PipeFmt::kB5G6R5Unorm, 8);
    add(PipeTexTarget::k2D, 32, 64, PipeFmt::kB4G4R4A4Unorm, 7), add(PipeTexTarget::k2D, 16, 16, PipeFmt::kB5G5R5A1Unorm, 5);
    add(PipeTexTarget::k2D, 64, 32, PipeFmt::kBc1Unorm, 7), add(PipeTexTarget::k2D, 32, 32, PipeFmt::kBc2Unorm, 6), add(PipeTexTarget::k2D, 64, 64, PipeFmt::kBc3Unorm, 7);
    add(PipeTexTarget::kRect, 75, 51, PipeFmt::kB8G8R8A8Unorm, 1), add(PipeTexTarget::kRect, 64, 33, PipeFmt::kB5G6R5Unorm, 1);
    add(PipeTexTarget::kCube, 32, 32, PipeFmt::kB8G8R8A8Unorm, g_rig.cube_levels ? 6 : 1), add(PipeTexTarget::kCube, 64, 64, PipeFmt::kB5G6R5Unorm, g_rig.cube_levels ? 7 : 1);
    add(PipeTexTarget::k1D, 64, 1, PipeFmt::kB8G8R8A8Unorm, 7);
    if (g_rig.cube_levels)
        for (uint32_t l = 0; l < 7; ++l) add(PipeTexTarget::kCube, 1u << l, 1u << l, l & 1 ? PipeFmt::kBc1Unorm : PipeFmt::kBc3Unorm, l + 1);
    if (caps.features & abi::kPipeFeatTex3d)
        add(PipeTexTarget::k3D, 32, 16, PipeFmt::kB8G8R8A8Unorm, 6, 8), add(PipeTexTarget::k3D, 16, 32, PipeFmt::kB5G6R5Unorm, 6, 32), add(PipeTexTarget::k3D, 2, 4, PipeFmt::kB4G4R4A4Unorm, 3, 4);
    if (caps.features & abi::kPipeFeatNpot) add(PipeTexTarget::k2D, 45, 70, PipeFmt::kB8G8R8A8Unorm, 7), add(PipeTexTarget::k2D, 33, 18, PipeFmt::kB5G6R5Unorm, 6);
    if ((caps.features & abi::kPipeFeatNpot) && (caps.features & abi::kPipeFeatTex3d)) add(PipeTexTarget::k3D, 21, 13, PipeFmt::kB8G8R8A8Unorm, 5, 7);
    Totals t;
    auto f = std::make_unique<P::Fixed>();
    if (sel.jump) g_seed = sel.rng[1];
    bool picked = false;
    for (uint32_t round = sel.jump ? sel.round : 0; round < rounds && !picked; ++round) {
        g_where = g_rig.name + ", scene " + std::to_string(round);
        picked = mine && g_where == sel.where;
        if (!sel.where.empty()) picked ? quiet.off() : quiet.on();
        if (picked) g_pass = g_fail = 0; // its checks alone
        if (picked) printf("%s, pass %u: FIXED_RNG=%#llx:%#llx\n", g_where.c_str(), sel.pass, static_cast<unsigned long long>(rng0), static_cast<unsigned long long>(g_seed));
        std::unique_ptr<P::State> st(new_state(*f));
        *f = {};
        const std::vector<PipeFmt>& cfs = g_rig.color_fmts;
        const uint32_t ncf = static_cast<uint32_t>(cfs.size());
        const PipeFmt cf = ncf > 1 && one_in(3) ? cfs[ncf == 2 ? 1 : 1 + rnd(ncf - 1)] : cfs[0];
        const bool c565 = cf == PipeFmt::kB5G6R5Unorm, c16 = P::fmt_info(cf).bytes == 2; // 16 bpp: 5-bit channels
        const PipeFmt zr = rnd(2) ? PipeFmt::kZ24UnormS8Uint : PipeFmt::kZ16Unorm;
        const PipeFmt zf = g_rig.depth_for ? g_rig.depth_for(cf) : zr;
        if (g_rig.color_target) g_rig.color_target(cf);
        st->ncolor = 1, st->color[0] = window(cf, kColorAt), st->zs = zf == PipeFmt::kNone ? P::Surface{} : window(zf, g_rig.depth_at);

        // clears, with the masks they honour
        P::Clear c;
        c.mask = abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearStencil | abi::kPipeClearNoMasks;
        rand4(c.color, 0, 1), c.depth = frnd(0.4f, 1), c.stencil = static_cast<uint8_t>(rnd(256) & smax);
        if (!caps.stencil_ops) c.stencil = 0;
        bool ok = clear_both(*st, c);
        if (one_in(3)) {
            c.mask &= ~abi::kPipeClearNoMasks, c.color[0] = frnd(0, 1), c.depth = frnd(0.4f, 1), c.stencil = static_cast<uint8_t>(rnd(256) & smax);
            if (!caps.stencil_ops) c.stencil = 0;
            st->scissor_en = true, st->scissor = {rnd(kW - 20), rnd(kH - 20), 20 + rnd(200), 20 + rnd(150)};
            st->blend[0].color_mask = static_cast<uint8_t>(rnd(16)), st->ds.depth_write = rnd(2), st->ds.front.writemask = static_cast<uint8_t>(rnd(256));
            if (!(caps.fixed_flags & abi::kPipeFixedColorMask)) st->blend[0].color_mask = 15;
            ok &= clear_both(*st, c);
            st->blend[0].color_mask = 15, st->ds.front.writemask = 255, st->scissor_en = false;
        }

        const uint32_t units = !g_rig.units || one_in(4) ? 0 : 1 + rnd((1u << g_rig.units) - 1);
        double scale = 1;
        for (uint32_t u = 0; u < g_rig.units; ++u) {
            if (!(units >> u & 1)) continue;
            f->unit[u].flags = abi::kPipeEnvEnable;
            abi::PipeTexEnv& e = f->unit[u].env;
            uint32_t kind;
            do kind = rnd(kClassics);
            while (!(g_rig.classics >> kind & 1));
            classic_env(e, static_cast<Classic>(kind), units);
            // DOT3 gains 4; alpha follows op_a with its own shift, except DOT3_RGBA (GL 2.1 3.8.13)
            const bool dot = e.op_rgb >= static_cast<uint32_t>(PipeEnvOp::kDot3Rgb), dot_a = e.op_rgb == static_cast<uint32_t>(PipeEnvOp::kDot3Rgba);
            scale *= std::max((dot ? 4u : 1u) << e.shift_rgb, (dot_a ? 4u : 1u) << e.shift_a);
            P::TexBinding& b = st->tex[1][u];
            b.tex = tex[rnd(static_cast<uint32_t>(tex.size()))];
            random_sampler(b.samp, b.tex);
        }
        if (g_rig.one_env_color)
            for (uint32_t u = 1; u < g_rig.units; ++u) memcpy(f->unit[u].env.constant, f->unit[0].env.constant, sizeof(f->unit[0].env.constant));
        if (rnd(2)) f->fog = abi::PipeFog::kLinear, rand_reg(f->fog_color);
        if (rnd(2)) f->frag_flags = abi::kPipeFragColorSum;
        if (one_in(3)) f->alpha_func = static_cast<PipeCompare>(rnd(8));
        const uint32_t ref = f->alpha_func == PipeCompare::kEqual || f->alpha_func == PipeCompare::kNotEqual ? rnd(2) * 255 : rnd(256);
        f->alpha_ref = static_cast<float>(ref) / 255;

        P::Blend& b = st->blend[0];
        const bool logic = !units && one_in(4) && f->fog == abi::PipeFog::kOff && (caps.fixed_flags & abi::kPipeFixedLogicOp);
        if (logic) {
            b.logic = true, b.logic_op = static_cast<abi::PipeLogicOp>(rnd(16)), b.enable = false;
        } else if (rnd(2)) {
            using F = abi::PipeBlendFactor;
            b.enable = true, b.src_rgb = b.src_a = pick<F>(caps.blend_src), b.dst_rgb = b.dst_a = pick<F>(caps.blend_dst);
            if (one_in(3)) b.eq_rgb = b.eq_a = pick<abi::PipeBlendEq>(caps.blend_eqs);
            if ((caps.fixed_flags & abi::kPipeFixedSepAlpha) && rnd(2)) b.src_a = pick<F>(caps.blend_src), b.dst_a = pick<F>(caps.blend_dst), b.eq_a = pick<abi::PipeBlendEq>(caps.blend_eqs);
            rand_reg(st->blend_color);
        }
        if (one_in(4) && (caps.fixed_flags & abi::kPipeFixedColorMask)) b.color_mask = static_cast<uint8_t>(rnd(16));
        st->ds.depth_test = rnd(4), st->ds.depth_write = rnd(3), st->ds.depth_func = rnd(2) ? PipeCompare::kLessEqual : static_cast<PipeCompare>(rnd(8));
        bool inexact = false;
        if (caps.stencil_ops && zf == PipeFmt::kZ24UnormS8Uint && rnd(2) && st->ds.depth_func != PipeCompare::kNever) {
            auto op = [&] {
                const auto o = static_cast<abi::PipeStencilOp>(rnd(8));
                inexact |= !(caps.stencil_ops >> static_cast<uint32_t>(o) & 1);
                return o;
            };
            auto set = [&](P::Stencil& s) {
                s.func = static_cast<PipeCompare>(rnd(8)), s.fail = op(), s.zfail = op(), s.zpass = op();
                s.ref = static_cast<uint8_t>(rnd(256) & smax), s.mask = static_cast<uint8_t>(rnd(256)), s.writemask = static_cast<uint8_t>(rnd(256) & smax);
            };
            st->ds.stencil = true, set(st->ds.front), st->ds.back = st->ds.front;
            if (two && rnd(2)) set(st->ds.back);
            if (two && rnd(2)) st->rs.flags |= abi::kPipeRsFrontCcw;
        }
        if (one_in(3)) st->scissor_en = true, st->scissor = {rnd(kW), rnd(kH), 1 + rnd(kW), 1 + rnd(kH)};
        const bool stipple = one_in(4) && ((caps.fixed_flags & abi::kPipeFixedPolyStipple) || g_rig.stipple4);
        if (stipple) {
            st->rs.flags |= abi::kPipeRsPolyStipple | (rnd(2) ? abi::kPipeRsFragCoordLowerLeft : 0u);
            for (uint32_t& r : st->rs.poly_stipple) r = rnd(0x10000) | rnd(0x10000) << 16;
            if (!(caps.fixed_flags & abi::kPipeFixedPolyStipple)) // patterns that repeat in 4x4 pixels
                for (uint32_t y = 0; y < 32; ++y) st->rs.poly_stipple[y] = (st->rs.poly_stipple[y & 3] & 15) * 0x11111111u;
        }

        if (g_rig.scene) g_rig.scene(*st, *f);
        if (smax < 255 && st->ds.stencil) // the software's increments stop at 255: all bits written, cut back after each triangle
            for (P::Stencil* s : {&st->ds.front, &st->ds.back}) {
                using O = abi::PipeStencilOp;
                if (s->fail != O::kIncrSat && s->zfail != O::kIncrSat && s->zpass != O::kIncrSat) continue;
                s->writemask = 255;
                for (O* o : {&s->fail, &s->zfail, &s->zpass}) // one above the top would be a wrap or the top: one meaning only
                    if (*o == O::kIncrWrap) *o = O::kIncrSat;
            }
        if (inexact) { // the scene may have replaced the operations the card has not
            auto has = [&](abi::PipeStencilOp o) { return caps.stencil_ops >> static_cast<uint32_t>(o) & 1; };
            inexact = false;
            for (const P::Stencil* s : {&st->ds.front, &st->ds.back}) inexact |= !has(s->fail) || !has(s->zfail) || !has(s->zpass);
        }
        Triangles tri;
        const bool sum = f->frag_flags & abi::kPipeFragColorSum;
        random_triangles(tri, one_in(6) ? 512 : 1 + rnd(12), units, *st, logic && (c565 || g_rig.color_start || g_rig.color_mantissa || (sum && g_rig.sum_steps)), sum, false);
        tri.b.fill = stipple || rnd(2);
        if (g_rig.outline_back && !tri.b.fill && st->ds.stencil) tri.b.back = rnd(2);
        auto copies = [&] {
            if (one_in(3)) { // a depth the CPU cannot read is not checked after a copy either
                const bool color = rnd(3);
                if (color || g_rig.depth_readable) test_blit(color ? st->color[0] : st->zs);
            }
            if (g_rig.old_hooks && one_in(5)) check(g_rig.old_hooks() == old, "%s: the old hooks draw something else", g_where.c_str());
        };
        // the software has no stipple in this path: what it leaves out comes back from a copy
        const std::vector<uint32_t> before[2] = {pixels(st->color[0], false), pixels(st->zs, false)};
        g_notes.clear();
        const bool twice = st->ds.depth_func == PipeCompare::kEqual;
        // as gpu-srv draws: state the card lacks (FbDev::fixed_exact) in software
        const fb::ColorSurf cs = color_surf(st->color[0]);
        const uint64_t sw_before = gpusrv::g_pipe_sw_draws;
        if (twice) st->ds.depth_func = PipeCompare::kAlways;
        ok &= gpusrv::pipe_fixed_tris(dev(), *st, tri.b, cs);
        if (twice) st->ds.depth_func = PipeCompare::kEqual;
        if (twice) ok &= gpusrv::pipe_fixed_tris(dev(), *st, tri.b, cs); // equal depth: the same triangles again
        check(ok, "%s: draw: %s", g_where.c_str(), dev()->pipe_reason ? dev()->pipe_reason : "");
        const bool soft = gpusrv::g_pipe_sw_draws != sw_before;
        if (soft) ++t.software, inexact = false, st->rs.subpixel_bits = 0, st->rs.snap_floor = 0; // gpu-srv's software route has no card grid
        if (caps.stencil_ops != 0xff && st->ds.stencil) check(g_notes.count("stencil operation") == inexact, "%s: note of the stencil operation", g_where.c_str());
        const bool op_note = g_notes.erase("stencil operation");
        if (!gpusrv::g_fixed_exact_sw && dev()->fixed_exact) { // FIXED_CLOSEST: a closest mode is drawn and logged, compared only when it saturates stencil
            check(!g_notes.empty() || op_note || dev()->fixed_exact(dev(), *st), "%s: closest mode without a note", g_where.c_str());
            if (!g_notes.empty()) {
                ++t.closest, copies();
                continue;
            }
            // the drivers' closest wrapping stencil operation saturates: the reference draws it so, compared in full
            if (op_note) {
                using O = abi::PipeStencilOp;
                for (P::Stencil* s : {&st->ds.front, &st->ds.back})
                    for (O* o : {&s->fail, &s->zfail, &s->zpass}) *o = *o == O::kIncrWrap ? O::kIncrSat : *o == O::kDecrWrap ? O::kDecrSat : *o;
                inexact = false, ++t.closest_sat;
            }
        }
        for (const std::string& n : g_notes) check(false, "%s: %s reported missing", g_where.c_str(), n.c_str());
        // the card compares alpha in alpha_bits, the software route in the target's fixed point (alpha_test_steps(), GL 2.1
        // sections 4.1.4 and 2.14.9): thresholds between two steps make the reference do the same
        const float sw_steps = soft ? std::fabs(gpu::sw::alpha_test_steps(st->color[0].fmt)) : 0.0f;
        if ((!soft || sw_steps != 0.0f) && f->alpha_func != PipeCompare::kAlways && f->alpha_func != PipeCompare::kNever) {
            if (f->alpha_func == PipeCompare::kEqual) f->alpha_func = ref ? PipeCompare::kGreaterEqual : PipeCompare::kLessEqual;
            if (f->alpha_func == PipeCompare::kNotEqual) f->alpha_func = ref ? PipeCompare::kLess : PipeCompare::kGreater;
            const bool below = f->alpha_func == PipeCompare::kLess || f->alpha_func == PipeCompare::kGreaterEqual;
            const uint32_t top = soft ? static_cast<uint32_t>(sw_steps) : (1u << g_rig.alpha_bits) - 1, step = (ref * top + 127) / 255;
            f->alpha_ref = (static_cast<float>(step) + (below ? -0.5f : 0.5f)) / static_cast<float>(top);
        }
        // fewer stencil bits: after each triangle the software's values above them are cut back, one above the top (an
        // increment) to the top, others (inverted or wrapped bits) to their low bits; alt: blended pixels by blend_shift8, or
        // with trunc8 drawn in 8 bits a channel to the scratch memory behind the reference's, cut to 565 after each triangle
        auto ref_draw = [&](bool alt) {
            const bool cut = smax != 255 && st->ds.stencil && st->zs.valid();
            if (!cut && !alt) return on_reference(*st, nullptr, &tri.b);
            const bool trunc = alt && g_rig.trunc8 && c565, shift8 = alt && !trunc;
            fb::tnl::Batch one = tri.b;
            const P::Surface z = tight(st->zs), c = tight(st->color[0]);
            const uint32_t n = P::fmt_info(c.fmt).bytes;
            std::unique_ptr<P::State> s8(trunc ? new P::State(*st) : nullptr);
            auto px8 = [&](uint32_t i) -> uint8_t* { return g_mem + kVram + size_t{i} * 4; };
            if (trunc) { // the copy at kVram: the card's addresses and the reference's surfaces end below it
                check(g_rig.vram->size() <= kVram && c.mem.vram + c.mem.size <= kVram && (!z.valid() || z.mem.vram + z.mem.size <= kVram),
                      "%s: trunc8 copy overlaps the reference", g_where.c_str());
                P::Surface& w = s8->color[0];
                w = {}, w.fmt = PipeFmt::kB8G8R8A8Unorm, w.width = w.tex_width = kW, w.height = w.tex_height = kH, w.pitch = kW * 4;
                w.mem = {kVram, uint64_t{kW} * kH * 4};
                const std::vector<uint32_t> now = pixels(st->color[0], false);
                for (uint32_t i = 0; i < kW * kH; ++i) {
                    const uint32_t p = rgb565_8888(now[i]);
                    memcpy(px8(i), &p, 4);
                }
            }
            for (uint32_t v = 0; v + 3 <= tri.b.verts; v += 3) {
                const std::vector<uint32_t> prev = shift8 ? pixels(st->color[0], false) : std::vector<uint32_t>();
                one.data = tri.b.data + size_t{v} * tri.b.stride, one.verts = 3;
                on_reference(trunc ? *s8 : *st, nullptr, &one);
                for (uint32_t i = 0; cut && i < z.width * z.height; ++i) {
                    uint8_t& s = g_mem[z.mem.vram + i * 4 + 3];
                    if (s > smax) s = static_cast<uint8_t>(s == smax + 1 ? smax : s & smax);
                }
                if (trunc) { // within the triangle's bounds
                    float x0 = kW, y0 = kH, x1 = 0, y1 = 0;
                    for (uint32_t k = 0; k < 3; ++k) {
                        const float* q = &one.data[size_t{k} * one.stride];
                        x0 = std::min(x0, q[0]), y0 = std::min(y0, q[1]), x1 = std::max(x1, q[0]), y1 = std::max(y1, q[1]);
                    }
                    const auto lo = [](float a, uint32_t m) { return static_cast<uint32_t>(std::clamp(std::floor(a) - 1, 0.0f, static_cast<float>(m))); };
                    const auto hi = [](float a, uint32_t m) { return static_cast<uint32_t>(std::clamp(std::ceil(a) + 1, 0.0f, static_cast<float>(m))); };
                    for (uint32_t y = lo(y0, kH); y < hi(y1, kH); ++y)
                        for (uint32_t x = lo(x0, kW); x < hi(x1, kW); ++x) {
                            uint32_t p;
                            memcpy(&p, px8(y * kW + x), 4), p = rgb565_8888(rgb8888_565(p)), memcpy(px8(y * kW + x), &p, 4);
                        }
                }
                if (!shift8) continue;
                const std::vector<uint32_t> now = pixels(st->color[0], false);
                for (uint32_t i = 0; i < kW * kH; ++i) {
                    if (now[i] == prev[i]) continue;
                    const uint32_t p = blend_shift8(c.fmt, now[i]);
                    memcpy(g_mem + c.mem.vram + i / kW * c.pitch + i % kW * n, &p, n);
                }
            }
            for (uint32_t i = 0; trunc && i < kW * kH; ++i) {
                uint32_t p;
                memcpy(&p, px8(i), 4), p = rgb8888_565(p);
                memcpy(g_mem + c.mem.vram + i / kW * c.pitch + i % kW * n, &p, n);
            }
        };
        auto reference = [&](bool alt = false) {
            if (twice) st->ds.depth_func = PipeCompare::kAlways;
            ref_draw(alt);
            if (twice) st->ds.depth_func = PipeCompare::kEqual, ref_draw(alt);
        };
        const LodScene geom = lod_scene(tri.b);
        uint32_t slack = 0; // texture coordinates off by a fraction of a texel: a neighbour, or a share of the step to it
        for (uint32_t u = 0; u < g_rig.units && (g_rig.texel_slack > 0 || g_rig.lod_error > 0 || g_rig.lod_error_of); ++u) {
            if (!(units >> u & 1)) continue;
            const P::TexBinding& tb = st->tex[1][u];
            const bool mip = tb.samp.mip != abi::PipeMipFilter::kNone;
            const uint32_t step = texel_step(tb.tex, mip ? tb.tex.max_level : tb.tex.base_level);
            const bool nearest = tb.samp.mag == abi::PipeFilter::kNearest || tb.samp.min == abi::PipeFilter::kNearest;
            if (g_rig.texel_slack > 0) slack = std::max(slack, nearest ? step : static_cast<uint32_t>(std::ceil(step * g_rig.texel_slack)));
            if (tb.samp.mip == abi::PipeMipFilter::kLinear) // a share of a texel step of the base level
                slack = std::max(slack, static_cast<uint32_t>(std::ceil(texel_step(tb.tex, tb.tex.base_level) * lod_error(tb, geom))));
        }
        float grid;
        const float center = shift8_threshold(*st, units, grid) ? (grid - f->alpha_ref) / 2 : 0.0f;
        const std::vector<bool> undecided = undecided_alpha(*st, *f, alpha_half(*st, units, slack, scale), [&] { reference(); }, center);
        LodCheck lod = lod_check(*st, units, tri.b, geom, [&] { reference(); });
        uint64_t lod_out = 0, lod_wide = 0;
        // the reference with the truncation of the blender (a pixel a blend leaves unchanged in GL is not seen there) or the target's
        const bool alt = (g_rig.blend_shift8 && b.enable && b.color_mask == 15 &&
                          (b.src_rgb != abi::PipeBlendFactor::kOne || b.dst_rgb != abi::PipeBlendFactor::kZero || b.src_a != b.src_rgb || b.dst_a != b.dst_rgb)) ||
                         (g_rig.trunc8 && b.enable && c565);
        std::vector<uint32_t> sw8;
        if (alt) {
            const std::vector<uint8_t> start[2] = {ref_save(st->color[0]), ref_save(st->zs)};
            reference(true);
            sw8 = pixels(st->color[0], false);
            ref_load(st->color[0], start[0]), ref_load(st->zs, start[1]);
        }
        reference();
        g_rig.finish();

        const P::Surface& col = st->color[0];
        const std::vector<uint32_t> hw = pixels(col, true), hz_card = g_rig.depth_readable ? pixels(st->zs, true) : std::vector<uint32_t>();
        std::vector<uint32_t> sw = pixels(col, false), sz = pixels(st->zs, false);
        const std::vector<uint32_t>& hz = g_rig.depth_readable ? hz_card : sz;
        uint64_t differ = 0, drawn = 0;
        uint32_t worst = 0, at = 0;
        const uint32_t fog_tol = f->fog != abi::PipeFog::kOff && g_rig.fog_bits ? static_cast<uint32_t>(std::ceil(127.5f / static_cast<float>((1u << g_rig.fog_bits) - 1))) : 0;
        const uint32_t tol = static_cast<uint32_t>((c16 ? 18 : 3) * (logic ? 1 : scale) + (units ? 2 : 0) + slack + fog_tol) * (b.enable && tri.b.verts > 40 ? 3 : b.enable ? 2 : 1);
        double band = 0; // pixels along the edges, within the window
        for (uint32_t i = 0; i < tri.b.verts && g_rig.edge_band > 0; ++i) {
            const float* p = &tri.data[size_t{i} * tri.b.stride];
            const float* q = &tri.data[size_t{i % 3 == 2 ? i - 2 : i + 1} * tri.b.stride];
            auto cx = [](float x) { return std::clamp(x, 0.0f, static_cast<float>(kW)); };
            auto cy = [](float y) { return std::clamp(y, 0.0f, static_cast<float>(kH)); };
            band += g_rig.edge_band * (std::fabs(cx(q[0]) - cx(p[0])) + std::fabs(cy(q[1]) - cy(p[1])) + 1);
        }
        for (uint32_t i = 0; stipple && i < kW * kH; ++i) {
            const uint32_t y = i / kW, row = st->rs.flags & abi::kPipeRsFragCoordLowerLeft ? kH - 1 - y : y;
            if (st->rs.poly_stipple[row & 31] >> (31 - (i % kW & 31)) & 1) continue;
            sw[i] = before[0][i], sz[i] = before[1][i];
            if (alt) sw8[i] = before[0][i];
            for (int k = 0; k < 2 && !lod.narrow.c[0].empty(); ++k) lod.narrow.c[k][i] = before[0][i], lod.narrow.z[k][i] = before[1][i];
            for (LodTier& w : lod.tiers)
                for (int k = 0; k < 2; ++k) w.refs.c[k][i] = before[0][i], w.refs.z[k][i] = before[1][i];
        }
        for (uint32_t i = 0; i < kW * kH; ++i) {
            drawn += sw[i] != before[0][i] || (g_rig.depth_readable && sz[i] != before[1][i]);
            if (!undecided.empty() && undecided[i]) continue;
            uint32_t d = distance(col.fmt, hw[i], sw[i], alt ? sw8[i] : sw[i]);
            const int x = static_cast<int>(i % kW), y = static_cast<int>(i / kW);
            for (int k = 0; g_rig.edge_neighbours && d > tol && k < 9; ++k) {
                const int nx = x + k % 3 - 1, ny = y + k / 3 - 1;
                if (k == 4 || nx < 0 || ny < 0 || nx >= static_cast<int>(kW) || ny >= static_cast<int>(kH)) continue;
                const uint32_t j = static_cast<uint32_t>(ny) * kW + static_cast<uint32_t>(nx);
                d = std::min(d, distance(col.fmt, hw[i], sw[j], alt ? sw8[j] : sw[j]));
            }
            const uint32_t ztol = zf == PipeFmt::kZ16Unorm ? 2u : g_rig.z24_tolerance;
            auto zbad = [&](const std::vector<uint32_t>& z) { return g_rig.depth_readable && !inexact && distance(st->zs.fmt, hz[i], z[i]) > ztol; };
            bool bad = d > tol || zbad(sz);
            // a level or level weight of a level of detail off by up to lod_error(): between the reference and one of its biased ones
            for (int k = 0; bad && k < 2 && !lod.narrow.c[0].empty(); ++k)
                if (distance(col.fmt, hw[i], sw[i], lod.narrow.c[k][i]) <= tol && !zbad(lod.narrow.z[k])) bad = false, ++lod_out;
            // in a triangle whose finite differences lie further off (Rig::lod_skew)
            for (const LodTier& w : lod.tiers)
                for (int k = 0; bad && k < 2 && w.mask[i]; ++k)
                    if (distance(col.fmt, hw[i], sw[i], w.refs.c[k][i]) <= tol && !zbad(w.refs.z[k])) bad = false, ++lod_wide;
            if (bad) ++differ, worst = std::max(worst, d), at = i;
        }
        ++t.scenes;
        if (inexact && twice) continue; // the first drawing left another stencil value for the second
        t.drawn += drawn, t.differ += differ;
        // pixels only a level of detail off by lod_error() explains: those near the levels' borders, not whole levels
        if (lod_wide) {
            std::string tiers;
            for (const LodTier& w : lod.tiers) tiers += ", " + std::to_string(w.tris) + " up to " + std::to_string(w.extra).substr(0, 4);
            printf("%s: %lu of %lu pixels within the larger level of detail error of skewed triangles (%s levels)\n", g_where.c_str(),
                   static_cast<unsigned long>(lod_wide), static_cast<unsigned long>(drawn), tiers.c_str() + 2);
        }
        if (lod_out) {
            printf("%s: %lu of %lu pixels within the level of detail error\n", g_where.c_str(), static_cast<unsigned long>(lod_out), static_cast<unsigned long>(drawn));
            check(lod_out <= 12 + drawn / 4, "%s: %lu of %lu pixels only within the level of detail error", g_where.c_str(), static_cast<unsigned long>(lod_out), static_cast<unsigned long>(drawn));
        }
        if (!check(differ <= 12 + drawn / 200 + static_cast<uint64_t>(band), "%s: %lu of %lu pixels differ, by up to %u (%u, %u), tolerance %u", g_where.c_str(), static_cast<unsigned long>(differ),
                   static_cast<unsigned long>(drawn), worst, at % kW, at / kW, tol) && g_fail < 12) {
            printf("  card %08x software %08x, depth %08x %08x; format %u units %u fog %u sum %u alpha %u blend %d %u %u %u logic %d %u mask %x depth %d %d %u stencil %d stipple %d tris %u%s\n",
                   hw[at], sw[at], hz[at], sz[at], static_cast<uint32_t>(col.fmt), units, static_cast<uint32_t>(f->fog), f->frag_flags, static_cast<uint32_t>(f->alpha_func), b.enable,
                   static_cast<uint32_t>(b.src_rgb), static_cast<uint32_t>(b.dst_rgb), static_cast<uint32_t>(b.eq_rgb), b.logic, static_cast<uint32_t>(b.logic_op), b.color_mask,
                   st->ds.depth_test, st->ds.depth_write, static_cast<uint32_t>(st->ds.depth_func), st->ds.stencil, stipple, tri.b.verts / 3, soft ? ", in software" : "");
            for (uint32_t u = 0; u < g_rig.units; ++u)
                if (units >> u & 1) {
                    const P::TexBinding& q = st->tex[1][u];
                    printf("  unit %u: target %u %ux%u format %u min %u mag %u mip %u wrap %u %u levels %u to %u lod %g to %g bias %g\n", u, static_cast<uint32_t>(q.tex.target), q.tex.width,
                           q.tex.height, static_cast<uint32_t>(q.tex.fmt), static_cast<uint32_t>(q.samp.min), static_cast<uint32_t>(q.samp.mag), static_cast<uint32_t>(q.samp.mip),
                           static_cast<uint32_t>(q.samp.wrap[0]), static_cast<uint32_t>(q.samp.wrap[1]), q.tex.base_level, q.tex.max_level, q.samp.min_lod, q.samp.max_lod, q.samp.lod_bias);
                }
            if (units) printf("%s", fragment_glsl(*f, units).c_str());
        }
        copies();
    }
    quiet.off();
    if (picked) {
        printf("%s: %d checks, %d failed\n", g_where.c_str(), g_pass + g_fail, g_fail);
        fflush(stdout);
        _Exit(g_fail ? 1 : 0);
    }
    char sat[64] = "";
    if (t.closest_sat) snprintf(sat, sizeof(sat), ", %lu of saturating stencil operations", static_cast<unsigned long>(t.closest_sat));
    printf("%-18s %lu scenes (%lu in software, %lu closest%s), %lu pixels drawn, %lu differ; %s\n", g_rig.name.c_str(), static_cast<unsigned long>(t.scenes),
           static_cast<unsigned long>(t.software), static_cast<unsigned long>(t.closest), sat, static_cast<unsigned long>(t.drawn), static_cast<unsigned long>(t.differ),
           g_rig.counts().c_str());
    const uint64_t seed = g_seed; // the tests after keep their scenes
    test_smooth(rounds / 4 + 4), g_seed = seed;
}

// Two triangles from (x0, 0) to (x1, h), the corners with the coordinates tc for unit 0
void quad(std::vector<float>& d, uint32_t units, float x0, float x1, float h, float zv, uint32_t color, const float (*tc)[3]) {
        for (const int k : {0, 1, 2, 2, 1, 3}) {
            const fb::tnl::Vertex v = {k & 1 ? x1 : x0, k >> 1 ? h : 0, zv, 1.0f, color, 0xff000000u};
            const size_t at = d.size();
            d.resize(at + 6 + units * 4), memcpy(&d[at], &v, sizeof(v));
            if (units) memcpy(&d[at + 6], tc[k], 12), d[at + 9] = 1;
        }
}
// lod_scene of an affine quad and of one whose W falls linearly from 1 to 0.3 over 40 pixels
void test_lod_scene() {
    std::vector<float> d;
    const float tc[4][3] = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0}};
    quad(d, 1, 8, 48, 40, 0.5f, ~0u, tc);
    fb::tnl::Batch b;
    b.data = d.data(), b.verts = 6, b.stride = 10, b.units = 1;
    const LodScene flat = lod_scene(b);
    for (uint32_t i = 0; i < 6; ++i)
        if (d[size_t{i} * 10] > 8) d[size_t{i} * 10 + 3] = 0.3f;
    const LodScene ramp = lod_scene(b);
    const double want = std::log2(1 + 0.7 / 40 / 0.3);
    check(flat.fwd_skew == 0 && ramp.tri_skew.size() == 2 && std::fabs(ramp.tri_skew[0] - want) < 1e-5 && std::fabs(ramp.tri_skew[1] - want) < 1e-5,
          "level of detail skew: %g of an affine quad, %g %g of a W ramp, want %g", flat.fwd_skew, ramp.tri_skew.empty() ? -1.0 : ramp.tri_skew[0],
          ramp.tri_skew.size() < 2 ? -1.0 : ramp.tri_skew[1], want);
}
// Coordinates of the corners of a level and face or slice for quad()
void corners(const P::Texture& t, uint32_t level, uint32_t face, float (*tc)[3]) {
    const bool cube = t.target == PipeTexTarget::kCube, volume = t.target == PipeTexTarget::k3D, rect = t.target == PipeTexTarget::kRect;
    const uint32_t slices = std::max(t.depth >> level, 1u);
    const float w = static_cast<float>(t.width), h = static_cast<float>(t.height); // a rectangle has one level
    // corners of the level in the coordinates of the face (GL 2.1 table 3.21)
    static constexpr float kMajor[6][3] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
    static constexpr float kS[6][3] = {{0, 0, -1}, {0, 0, 1}, {1, 0, 0}, {1, 0, 0}, {1, 0, 0}, {-1, 0, 0}}, kT[6][3] = {{0, -1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}, {0, -1, 0}, {0, -1, 0}};
    for (int k = 0; k < 4; ++k)
        for (int i = 0; i < 3; ++i)
            tc[k][i] = cube ? kMajor[face][i] + kS[face][i] * (k & 1 ? 1.0f : -1.0f) + kT[face][i] * (k >> 1 ? 1.0f : -1.0f) : i == 0 ? (k & 1 ? (rect ? w : 1) : 0) : i == 1 ? (k >> 1 ? (rect ? h : 1) : 0) : volume ? (static_cast<float>(face) + 0.5f) / static_cast<float>(slices) : 0;
}

// Linear filters of GL_CLAMP average the border and an edge texel: an alpha on the threshold of the alpha test, which
// only pixels of undecided_alpha may differ on
void test_alpha_tie() {
    if (jumping()) return;
    if (!(g_rig.caps.tex_wraps >> static_cast<uint32_t>(abi::PipeWrap::kClamp) & 1)) return;
    g_rig.open();
    auto f = std::make_unique<P::Fixed>();
    std::unique_ptr<P::State> st(new_state(*f));
    st->ncolor = 1, st->color[0] = window(g_rig.window_fmt, kColorAt);
    f->unit[0].flags = abi::kPipeEnvEnable;
    abi::PipeTexEnv& e = f->unit[0].env; // GL_REPLACE
    e.op_rgb = e.op_a = static_cast<uint32_t>(PipeEnvOp::kReplace);
    for (uint32_t& o : e.operand_a) o = static_cast<uint32_t>(PipeEnvOperand::kAlpha);
    P::TexBinding& b = st->tex[1][0];
    P::Texture& t = b.tex;
    t.fmt = PipeFmt::kB8G8R8A8Unorm, t.target = PipeTexTarget::k2D, t.width = t.height = 32, t.depth = t.levels = 1, t.driver_layout = true;
    place_texture(t, g_rig.tex_at, std::max(dev()->pipe_tex_size(dev(), t), P::linear_size(t.fmt, t.target, 32, 32, 1, 1, 1)));
    b.samp.min = b.samp.mag = abi::PipeFilter::kLinear, b.samp.mip = abi::PipeMipFilter::kNone;
    b.samp.wrap[0] = b.samp.wrap[1] = abi::PipeWrap::kClamp;
    // one texel a pixel, centres on texel centres: the 32 pixels around the texture clamp to its edge
    const float tc[4][3] = {{-1, -1, 0}, {2, -1, 0}, {-1, 2, 0}, {2, 2, 0}};
    std::vector<float> d;
    quad(d, 1, 0, 96, 96, 0.5f, 0xff808080u, tc);
    fb::tnl::Batch tri;
    tri.data = d.data(), tri.verts = 6, tri.stride = 10, tri.units = 1;
    uint32_t ties = 0;
    for (const uint32_t pair : {15u | 198u << 8, 0u | 213u << 8, 254u | 1u << 8, 100u | 101u << 8})
        for (const PipeCompare func : {PipeCompare::kGreater, PipeCompare::kGreaterEqual, PipeCompare::kLess, PipeCompare::kLessEqual}) {
            const uint32_t border = pair & 255, texel = pair >> 8, mid = (border + texel) / 2;
            g_where = g_rig.name + ", alpha tie " + std::to_string(border) + "/" + std::to_string(texel) + " func " + std::to_string(static_cast<uint32_t>(func));
            const std::vector<uint32_t> px(32 * 32, texel << 24 | 0x4080c0u);
            bool ok = dev()->pipe_tex_write(dev(), t, 0, 0, 0, 0, 32, 32, px.data());
            memcpy(g_mem + soft::texels_at(t.mem.vram) + P::linear_offset(t, 0, 0), px.data(), px.size() * 4);
            for (int k = 0; k < 4; ++k) b.samp.border[k] = k == 3 ? static_cast<float>(border) / 255 : 0.25f;
            P::Clear c;
            c.mask = abi::kPipeClearColor | abi::kPipeClearNoMasks;
            ok &= clear_both(*st, c);
            // as test_pictures: the card's reference a step, the software's half a step of alpha_bits beside it
            const bool below = func == PipeCompare::kLess || func == PipeCompare::kGreaterEqual;
            const uint32_t ref = below ? mid + 1 : mid, top = (1u << g_rig.alpha_bits) - 1, step = (ref * top + 127) / 255;
            f->alpha_func = func, f->alpha_ref = static_cast<float>(ref) / 255;
            g_notes.clear();
            ok &= dev()->draw_tris(dev(), *st, tri);
            g_rig.finish();
            check(ok && g_notes.empty(), "%s: draw", g_where.c_str());
            f->alpha_ref = (static_cast<float>(step) + (below ? -0.5f : 0.5f)) / static_cast<float>(top);
            const auto reference = [&] { on_reference(*st, nullptr, &tri); };
            const std::vector<bool> undecided = undecided_alpha(*st, *f, alpha_half(*st, 1, 0, 1), reference);
            reference();
            const std::vector<uint32_t> hw = pixels(st->color[0], true), sw = pixels(st->color[0], false);
            uint32_t differ = 0, open = 0;
            for (uint32_t i = 0; i < kW * kH; ++i) {
                const bool apart = distance(st->color[0].fmt, hw[i], sw[i]) > 3;
                ties += apart;
                if (!undecided.empty() && undecided[i]) ++open;
                else differ += apart;
            }
            // the four strips of 32 x 32 pixels along the edges, not the inside or the corners
            check(differ == 0 && open <= 4 * 32 * 32, "%s: %u pixels differ, %u undecided", g_where.c_str(), differ, open);
        }
    printf("%-18s alpha ties: %u pixels the card's rounding decides\n", g_rig.name.c_str(), ties);
}

// Draws b to w x h pixels with a level and face at the corners of the quad; the pixels that differ from the software pipe
uint32_t quad_differs(const P::TexBinding& b, uint32_t level, uint32_t face, float w, float h, uint32_t tolerance) {
    auto f = std::make_unique<P::Fixed>();
    std::unique_ptr<P::State> st(new_state(*f));
    *f = {};
    st->ncolor = 1, st->color[0] = window(g_rig.window_fmt, kColorAt), st->tex[1][0] = b;
    f->unit[0].flags = abi::kPipeEnvEnable;
    plain_env(f->unit[0].env), f->unit[0].env.op_rgb = f->unit[0].env.op_a = static_cast<uint32_t>(PipeEnvOp::kReplace);
    float tc[4][3] = {};
    corners(b.tex, level, face, tc);
    std::vector<float> data;
    quad(data, 1, 0, w, h, 0, ~0u, tc);
    fb::tnl::Batch tri;
    tri.data = data.data(), tri.verts = 6, tri.stride = 10, tri.units = 1;
    g_notes.clear();
    check(dev()->draw_tris(dev(), *st, tri), "%s: draw", g_where.c_str());
    on_reference(*st, nullptr, &tri);
    g_rig.finish();
    const std::vector<uint32_t> hw = pixels(st->color[0], true), sw = pixels(st->color[0], false);
    uint32_t bad = 0;
    for (uint32_t y = 0; y < static_cast<uint32_t>(h); ++y)
        for (uint32_t x = 0; x < static_cast<uint32_t>(w); ++x) bad += distance(g_rig.window_fmt, hw[y * kW + x], sw[y * kW + x]) > tolerance;
    return bad;
}

// With a level of detail of 0 at most, smaller pictures come from level 0 with the filter for magnification
void test_max_lod() {
    if (jumping()) return;
    g_rig.open(), g_where = g_rig.name + ", largest level of detail 0";
    P::TexBinding b;
    b.tex = make_texture(PipeTexTarget::k2D, 16, 16, PipeFmt::kB8G8R8A8Unorm, 5, g_rig.tex_at);
    b.samp.max_lod = 0;
    for (uint32_t mip = 0; mip < 3; ++mip)
        for (const bool linear : {false, true}) {
            b.samp.mip = static_cast<abi::PipeMipFilter>(mip);
            b.samp.mag = linear ? abi::PipeFilter::kLinear : abi::PipeFilter::kNearest, b.samp.min = linear ? abi::PipeFilter::kNearest : abi::PipeFilter::kLinear;
            const uint32_t bad = quad_differs(b, 0, 0, 7.25f, 5.25f, 2);
            check(!bad && g_notes.empty(), "%s: mipmap filter %u, linear %d: %u pixels differ", g_where.c_str(), mip, linear, bad);
        }
}

// DOT3_RGBA with ALPHA_SCALE 2 on unit 0: the alpha is the scaled dot product (GL 2.1 3.8.13), seen in the
// pixels whose dot product lies between 0 and 0.5
void test_dot3_alpha() {
    if (jumping() || !g_rig.dot3_alpha_scale) return;
    g_rig.open(), g_where = g_rig.name + ", DOT3_RGBA alpha scale";
    auto f = std::make_unique<P::Fixed>();
    std::unique_ptr<P::State> st(new_state(*f));
    *f = {};
    st->ncolor = 1, st->color[0] = window(g_rig.window_fmt, kColorAt);
    st->tex[1][0].tex = make_texture(PipeTexTarget::k2D, 16, 16, PipeFmt::kB8G8R8A8Unorm, 1, g_rig.tex_at);
    st->tex[1][0].samp.mip = abi::PipeMipFilter::kNone, st->tex[1][0].samp.mag = st->tex[1][0].samp.min = abi::PipeFilter::kNearest;
    f->unit[0].flags = abi::kPipeEnvEnable;
    abi::PipeTexEnv& e = f->unit[0].env;
    plain_env(e), e.op_rgb = static_cast<uint32_t>(PipeEnvOp::kDot3Rgba), e.shift_a = 1;
    e.src_rgb[0] = static_cast<uint32_t>(PipeEnvSrc::kTexture), e.src_rgb[1] = static_cast<uint32_t>(PipeEnvSrc::kPrimary);
    e.operand_rgb[0] = e.operand_rgb[1] = static_cast<uint32_t>(PipeEnvOperand::kColor);
    float tc[4][3] = {};
    corners(st->tex[1][0].tex, 0, 0, tc);
    std::vector<float> data;
    quad(data, 1, 0, 64, 64, 0, 0xffc0c0c0u, tc); // primary 0.75: the dot product is the sum of the texel's rgb - 1.5
    fb::tnl::Batch tri;
    tri.data = data.data(), tri.verts = 6, tri.stride = 10, tri.units = 1;
    g_notes.clear();
    check(dev()->draw_tris(dev(), *st, tri), "%s: draw", g_where.c_str());
    on_reference(*st, nullptr, &tri);
    g_rig.finish();
    const std::vector<uint32_t> hw = pixels(st->color[0], true), sw = pixels(st->color[0], false);
    uint32_t bad = 0, between = 0;
    for (uint32_t y = 0; y < 64; ++y)
        for (uint32_t x = 0; x < 64; ++x) {
            const uint32_t a = sw[y * kW + x] >> 24;
            between += a > 0 && a < 255;
            bad += distance(PipeFmt::kB8G8R8A8Unorm, hw[y * kW + x], sw[y * kW + x]) > 2;
        }
    check(!bad && g_notes.empty() && between > 64, "%s: %u pixels differ, %u with the alpha between 0 and 1", g_where.c_str(), bad, between);
}

// Every level, face and slice one to one after all of them were written: they are where the hardware looks for them
void test_levels() {
    if (jumping()) return;
    g_rig.open();
    struct Kind {
        PipeTexTarget target;
        uint32_t w, h, d;
    };
    static constexpr Kind kKinds[] = {{PipeTexTarget::k2D, 128, 32, 1}, {PipeTexTarget::k2D, 16, 64, 1}, {PipeTexTarget::k2D, 1, 8, 1}, {PipeTexTarget::k2D, 45, 70, 1}, {PipeTexTarget::k1D, 64, 1, 1},
                                      {PipeTexTarget::kCube, 64, 64, 6}, {PipeTexTarget::kCube, 32, 32, 6}, {PipeTexTarget::kCube, 16, 16, 6}, {PipeTexTarget::kCube, 8, 8, 6}, {PipeTexTarget::kCube, 4, 4, 6},
                                      {PipeTexTarget::kCube, 2, 2, 6}, {PipeTexTarget::kCube, 1, 1, 6}, {PipeTexTarget::k3D, 32, 16, 16}, {PipeTexTarget::k3D, 21, 13, 7}, {PipeTexTarget::k3D, 2, 4, 8}};
    for (const Kind& k : kKinds)
        for (const PipeFmt fmt : {PipeFmt::kB8G8R8A8Unorm, PipeFmt::kB5G6R5Unorm, PipeFmt::kBc1Unorm, PipeFmt::kBc3Unorm, PipeFmt::kB2G3R3Unorm, PipeFmt::kB8G8R8Unorm,
                                  PipeFmt::kX8B8G8R8Unorm}) {
            if (P::fmt_texture_by_caps(fmt) && !(dev()->pipe_fmt_caps(dev(), fmt) & abi::kFmtCapTexture)) continue; // the screen formats where reported
            const bool cube = k.target == PipeTexTarget::kCube, volume = k.target == PipeTexTarget::k3D;
            P::Texture t;
            t.fmt = fmt, t.target = k.target, t.width = k.w, t.height = k.h, t.depth = k.d, t.levels = 1, t.driver_layout = true;
            while (std::max({k.w, k.h, volume ? k.d : 1}) >> t.levels) ++t.levels;
            if (cube && !g_rig.cube_levels) t.levels = 1;
            if (!dev()->pipe_tex_size(dev(), t)) continue;
            t = make_texture(k.target, k.w, k.h, fmt, t.levels, g_rig.tex_at, k.d);
            for (uint32_t level = 0; level < t.levels; ++level)
                for (uint32_t layer = 0; layer < (cube ? 6 : std::max(k.d >> level, 1u)); ++layer) {
                    P::TexBinding b;
                    b.tex = t, b.tex.base_level = level, b.samp.cube_faces = true, b.samp.mip = abi::PipeMipFilter::kNone, b.samp.mag = b.samp.min = abi::PipeFilter::kNearest;
                    if ((k.w & (k.w - 1)) || (k.h & (k.h - 1))) b.samp.wrap[0] = b.samp.wrap[1] = abi::PipeWrap::kClampToEdge; // cards that repeat powers of two only
                    g_where = g_rig.name + ", levels";
                    const uint32_t bad = quad_differs(b, level, layer, static_cast<float>(std::max(k.w >> level, 1u)), static_cast<float>(std::max(k.h >> level, 1u)), 1);
                    const bool none = g_notes == std::set<std::string>{g_rig.level_note};
                    check(none || g_notes.empty(), "%s: notes", g_where.c_str());
                    if (!check(none || !bad, "%s: target %u %ux%ux%u format %u level %u layer %u: %u pixels differ", g_rig.name.c_str(), static_cast<uint32_t>(k.target), k.w, k.h, k.d,
                               static_cast<uint32_t>(fmt), level, layer, bad)) return;
                }
        }
}

// Drawing to a level or face of a texture and sampling it in the next draw, with no wait in between
void test_render_to_texture(uint32_t rounds) {
    if (jumping()) return;
    g_rig.open();
    auto f = std::make_unique<P::Fixed>();
    std::vector<P::Texture> tex;
    auto add = [&](PipeTexTarget target, uint32_t w, uint32_t h, PipeFmt fmt, uint32_t levels, uint32_t at, uint32_t depth = 1) {
        if (supported(target, w, h, fmt, levels, depth)) tex.push_back(make_texture(target, w, h, fmt, levels, at, depth));
    };
    add(PipeTexTarget::k2D, 128, 64, PipeFmt::kB8G8R8A8Unorm, 8, g_rig.tex_at), add(PipeTexTarget::k2D, 64, 64, PipeFmt::kB5G6R5Unorm, 7, g_rig.tex_at + kTexRoom);
    add(PipeTexTarget::kRect, 100, 60, PipeFmt::kB8G8R8A8Unorm, 1, g_rig.tex_at + 2 * kTexRoom), add(PipeTexTarget::kCube, 64, 64, PipeFmt::kB8G8R8A8Unorm, g_rig.cube_levels ? 7 : 1, g_rig.tex_at + 3 * kTexRoom);
    if (g_rig.caps.features & abi::kPipeFeatTex3d) add(PipeTexTarget::k3D, 64, 32, PipeFmt::kB8G8R8A8Unorm, 7, g_rig.tex_at + 4 * kTexRoom, 8);
    for (uint32_t round = 0; round < rounds; ++round) {
        g_where = g_rig.name + ", render to texture " + std::to_string(round);
        std::unique_ptr<P::State> st(new_state(*f));
        *f = {};
        const P::Texture& t = tex[rnd(static_cast<uint32_t>(tex.size()))];
        const bool cube = t.target == PipeTexTarget::kCube, volume = t.target == PipeTexTarget::k3D, rect = t.target == PipeTexTarget::kRect;
        const uint32_t level = t.levels > 1 ? rnd(g_rig.any_level ? t.levels : 2) : 0, slices = std::max(t.depth >> level, 1u), face = cube ? rnd(6) : volume ? rnd(slices) : 0;
        st->ncolor = 1, st->color[0] = level_of(t, level, face);
        if (volume && !g_rig.slice_targets) {
            std::vector<float> one;
            quad(one, 0, 0, static_cast<float>(st->color[0].width), static_cast<float>(st->color[0].height), 0.5f, ~0u, nullptr);
            fb::tnl::Batch q;
            q.data = one.data(), q.verts = 6, q.stride = 6;
            check(!dev()->draw_tris(dev(), *st, q), "%s: a 3D texture slice as target", g_where.c_str());
            continue;
        }
        P::Texture z;
        z.fmt = rnd(2) ? PipeFmt::kZ16Unorm : PipeFmt::kZ24UnormS8Uint;
        if (g_rig.depth_for) z.fmt = g_rig.depth_for(t.fmt);
        z.width = st->color[0].width, z.height = st->color[0].height, z.driver_layout = true;
        place_texture(z, g_rig.depth_at, dev()->pipe_tex_size(dev(), z)), st->zs = level_of(z, 0, 0);
        check(z.mem.size, "depth texture");
        P::Clear c;
        c.mask = abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearNoMasks, c.depth = 0.5f;
        uint32_t want[2];
        auto color = [&](float* o, uint32_t& px) { // one both formats have
            const uint32_t bits = rnd(16);
            for (int i = 0; i < 4; ++i) o[i] = static_cast<float>(i == 3 && t.fmt == PipeFmt::kB5G6R5Unorm ? 1 : bits >> i & 1);
            px = argb(o);
        };
        color(c.color, want[0]);
        const bool ok = dev()->pipe_clear(dev(), *st, c);
        // the left half in front of the depth buffer, the right half behind it
        float top[4];
        color(top, want[1]);
        std::vector<float> data;
        const float w = static_cast<float>(st->color[0].width), h = static_cast<float>(st->color[0].height);
        quad(data, 0, 0, w / 2, h, 0.25f, want[1], nullptr), quad(data, 0, w / 2, w, h, 0.75f, want[1], nullptr);
        st->ds.depth_test = st->ds.depth_write = true, st->ds.depth_func = PipeCompare::kLess;
        fb::tnl::Batch b;
        b.data = data.data(), b.verts = 12, b.stride = 6;
        bool drawn = dev()->draw_tris(dev(), *st, b);

        st->color[0] = window(g_rig.window_fmt, kColorAt), st->zs = {}, st->ds = {};
        f->unit[0].flags = abi::kPipeEnvEnable;
        plain_env(f->unit[0].env), f->unit[0].env.op_rgb = f->unit[0].env.op_a = static_cast<uint32_t>(PipeEnvOp::kReplace);
        P::TexBinding& tb = st->tex[1][0];
        tb.tex = t, tb.tex.base_level = level, tb.samp.cube_faces = true, tb.samp.mip = abi::PipeMipFilter::kNone, tb.samp.mag = tb.samp.min = abi::PipeFilter::kNearest;
        if (rect) tb.samp.wrap[0] = tb.samp.wrap[1] = abi::PipeWrap::kClampToEdge;
        float tc[4][3] = {};
        corners(t, level, face, tc);
        std::vector<float> show;
        quad(show, 1, 0, w, h, 0, ~0u, tc);
        b.data = show.data(), b.verts = 6, b.stride = 10, b.units = 1;
        drawn &= dev()->draw_tris(dev(), *st, b);
        g_rig.finish();
        const std::vector<uint32_t> px = pixels(st->color[0], true);
        uint32_t bad = 0;
        for (uint32_t y = 0; y < static_cast<uint32_t>(h); ++y)
            for (uint32_t x = 0; x < static_cast<uint32_t>(w); ++x) { // the edge between the halves may lie edge_band off
                const bool near = g_rig.edge_band > 0 && std::fabs(static_cast<float>(x) + 0.5f - w / 2) < g_rig.edge_band + 0.5f;
                bad += ((px[y * kW + x] ^ want[x < static_cast<uint32_t>(w) / 2]) & (g_rig.target_alpha ? ~0u : 0xffffffu)) && !near;
            }
        check(ok && drawn && !bad, "%s: target %u level %u face %u, %u wrong pixels", g_where.c_str(), static_cast<uint32_t>(t.target), level, face, bad);
    }
}

uint32_t g_note_software; // notes note_in_software() saw drawn in software

// A noted state the driver does not keep as a closest mode (FbDev::fixed_exact), or noted vertices of its batch
// (fixed_batch_exact), drawn as gpu-srv does, in software, and compared with the reference
void note_in_software(const char* name, P::State& state, const Triangles& tri) {
    if (!dev()->fixed_exact) return;
    dev()->fixed_batch_check = false;
    if (dev()->fixed_exact(dev(), state) &&
        !(dev()->fixed_batch_exact && dev()->fixed_batch_check && !dev()->fixed_batch_exact(dev(), state, tri.b)))
        return;
    P::State st = state; // without a depth buffer the card has not
    if (st.zs.valid() && !(dev()->pipe_fmt_caps(dev(), st.zs.fmt) & abi::kFmtCapRender)) st.zs = {};
    P::Clear c;
    c.mask = abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearStencil | abi::kPipeClearNoMasks, c.depth = 1, rand4(c.color, 0, 1);
    bool drawn = clear_both(st, c);
    const std::vector<uint32_t> clear = pixels(st.color[0], false);
    const uint64_t sw = gpusrv::g_pipe_sw_draws;
    drawn &= gpusrv::pipe_fixed_tris(dev(), st, tri.b, color_surf(st.color[0]));
    g_rig.finish();
    if (gpusrv::g_pipe_sw_draws == sw) return; // software does not reach the memory: the closest mode
    st.rs.subpixel_bits = 0, st.rs.snap_floor = 0; // nor the card's grid
    on_reference(st, nullptr, &tri.b);
    std::vector<uint32_t> hw = pixels(st.color[0], true), ref = pixels(st.color[0], false);
    const uint32_t tol = P::fmt_info(st.color[0].fmt).bytes == 2 ? 9 : 2; // a step of 5 bits
    uint32_t differ = 0;
    for (uint32_t i = 0; i < hw.size(); ++i) {
        const uint32_t y = i / kW, row = st.rs.flags & abi::kPipeRsFragCoordLowerLeft ? kH - 1 - y : y;
        if (st.rs.flags & abi::kPipeRsPolyStipple && !(st.rs.poly_stipple[row & 31] >> (31 - (i % kW & 31)) & 1)) ref[i] = clear[i]; // the reference has no stipple
        differ += distance(st.color[0].fmt, hw[i], ref[i]) > tol;
    }
    check(drawn && differ <= 4, "\"%s\" in software: %u pixels differ%s", name, differ, drawn ? "" : ", not drawn");
    ++g_note_software;
}

// What the hardware has not is named and the triangles are drawn. textured: with tex on unit 0. Notes the driver does
// not keep are drawn again in software.
void expect_note(const char* name, const P::Texture* tex, const std::function<uint64_t()>& triangles, const std::function<void(P::State&, P::Fixed&)>& set) {
    auto f = std::make_unique<P::Fixed>();
    std::unique_ptr<P::State> st(new_state(*f));
    st->ncolor = 1, st->color[0] = window(g_rig.window_fmt, kColorAt), st->zs = window(PipeFmt::kZ24UnormS8Uint, g_rig.depth_at);
    plain_env(f->unit[0].env), st->blend[0].enable = true;
    if (tex) {
        f->unit[0].flags = abi::kPipeEnvEnable, st->tex[1][0].tex = *tex;
        P::Sampler& m = st->tex[1][0].samp;
        m.cube_faces = true, m.mip = abi::PipeMipFilter::kNone, m.min = m.mag;
    }
    set(*st, *f);
    Triangles tri;
    random_triangles(tri, 1, fb::tnl::tex_units(*st), *st, false, false, false); // coordinates of each unit, as tnl makes them
    tri.b.fill = true;
    g_notes.clear(), g_where = name;
    const uint64_t before = triangles();
    const bool ok = dev()->draw_tris(dev(), *st, tri.b);
    g_rig.finish();
    check(ok && g_notes.size() == 1 && g_notes.count(name) && triangles() == before + 1, "note \"%s\"", name);
    note_in_software(name, *st, tri);
}

} // namespace
