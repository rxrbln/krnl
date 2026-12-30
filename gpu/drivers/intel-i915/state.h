// Fixed-function state of the pipe commands as commands and pixel shaders of Intel Gen3
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/shader/fmath.h"
#include "drivers/common/fixed_util.h"
#include "drivers/common/tnl.h"
#include "drivers/fb_drv.h"

namespace fb::i915 {

namespace pipe = gpu::pipe;
namespace fm = gpu::fmath;
using abi::PipeEnvOp;
using abi::PipeEnvOperand;
using abi::PipeEnvSrc;
using abi::PipeFmt;
using abi::PipeTexTarget;

// Fixed-function uses up to 4 units; programmable pixel shaders support up to 8 units and 32 constants
constexpr uint32_t kUnits = 4, kMaxPipeUnits = 8, kMaxPipeConsts = 32;
constexpr uint32_t kMaxDim = 2048, kMaxDim3d = 256, kMaxCubeDim = 1024, kMaxPitch = 8192;

using namespace fb::fixed;
inline uint32_t max_u(uint32_t a, uint32_t b) { return a > b ? a : b; }

inline uint32_t compare(abi::PipeCompare f) { return (static_cast<uint32_t>(f) + 1u) & 7u; }

// The state of a draw in groups. A group is sent when it is not what the hardware has.
enum Group : uint32_t { kTargets, kImmediate, kDynamic, kMaps, kSamplers, kConstants, kProgram, kGroups };

struct Commands {
    // Targets(14) + Immediate(16) + Dynamic(16) + Maps/Samplers(2*(2+3*8)=52) + Constants(2+4*32=130) + Program(1+3*(27+32+64)=370)
    static constexpr uint32_t kMost = 16 + 16 + 16 + 2 * (2 + 3 * kMaxPipeUnits) + 2 + 4 * kMaxPipeConsts + 1 + 3 * (27 + 32 + 64);
    uint32_t dw[kMost];
    uint32_t end[kGroups] = {};
    uint32_t n = 0;

    void put(uint32_t v) { dw[n++] = v; }
    void close(Group g) { end[g] = n; }
    uint32_t begin(uint32_t g) const { return g ? end[g - 1u] : 0u; }
    bool same(const Commands& o, uint32_t g) const {
        const uint32_t size = end[g] - begin(g);
        return size == o.end[g] - o.begin(g) && !__builtin_memcmp(dw + begin(g), o.dw + o.begin(g), size * 4u);
    }
};

// Sent once, before all others: lines of one pixel, default vertex components, coordinate set n to map n, OpenGL rules
constexpr uint32_t kInvariant[] = {0x66014140u, 0x7d990000u, 0u, 0x7d9a0000u, 0u, 0x7d980000u, 0u,
                                   0x76fac688u, 0x6700a770u, 0x7c880002u, 0x7d070000u, 0u};

// --- Texture layout ---

// MS3 format of a texture format, 0: none
inline uint32_t map_format(PipeFmt f) {
    constexpr uint32_t k16 = 2u << 7, k32 = 3u << 7, kBlocks = 6u << 7;
    switch (f) {
    case PipeFmt::kB8G8R8A8Unorm: return k32;
    case PipeFmt::kB5G6R5Unorm: return k16;
    case PipeFmt::kB5G5R5A1Unorm: return k16 | 1u << 3;
    case PipeFmt::kB4G4R4A4Unorm: return k16 | 2u << 3;
    case PipeFmt::kBc1Unorm: return kBlocks;
    case PipeFmt::kBc2Unorm: return kBlocks | 1u << 3;
    case PipeFmt::kBc3Unorm: return kBlocks | 2u << 3;
    default: return 0u;
    }
}

// Where the hardware finds the images of a texture: one address and one pitch for all
struct Layout {
    struct Place {
        uint32_t x = 0, y = 0; // blocks
    };
    PipeTexTarget target;
    bool i945; // and later
    uint32_t width, height, depth, levels, bytes, block, pitch = 0, rows = 0;

    Layout(const pipe::Texture& t, bool i945_)
        : target(t.target), i945(i945_), width(t.width), height(t.height), depth(t.depth), levels(t.levels), bytes(pipe::fmt_info(t.fmt).bytes),
          block(pipe::fmt_info(t.fmt).compressed ? 4u : 1u) {
        if (target == PipeTexTarget::k3D) i945 ? size_3d_packed() : size_3d_stacked();
        else if (target == PipeTexTarget::kCube) size_cube();
        else size_2d();
    }
    uint64_t size() const { return uint64_t{pitch} * rows; }
    uint64_t offset(uint32_t level, uint32_t layer) const {
        const Place p = place(level, layer);
        return uint64_t{p.y} * pitch + p.x * bytes;
    }
    Place place(uint32_t level, uint32_t layer) const {
        if (target == PipeTexTarget::k3D) return i945 ? place_packed(level, layer) : Place{0, stack(level) + layer * stack(kStackLevels)};
        if (target == PipeTexTarget::kCube) return block > 1u && i945 ? place_cube_blocks(level, layer) : place_cube(level, layer);
        return place_2d(level);
    }
    // Cube maps of blocks on the i915 have no place for levels below one block
    uint32_t sampled_levels() const {
        if (target != PipeTexTarget::kCube || block == 1u || i945) return levels;
        uint32_t n = 1;
        while (n < levels && width >> n >= block) ++n;
        return n;
    }

private:
    static constexpr uint32_t kStackLevels = 9; // a slice has room for these, whatever the texture has

    static uint32_t dim(uint32_t d, uint32_t l) { return d >> l ? d >> l : 1u; }
    uint32_t blocks(uint32_t d, uint32_t l) const { return (dim(d, l) + block - 1u) / block; }
    uint32_t image_rows(uint32_t l) const { return align_to(blocks(height, l), block > 1u ? 1u : 2u); }
    void set_pitch(uint32_t width_blocks) { pitch = align_to(width_blocks * bytes, 64u); } // for render targets

    // Levels below each other; the i945 has those from the third on to the right of the second
    Place place_2d(uint32_t level) const {
        Place p;
        for (uint32_t l = 0; l < level; ++l) {
            if (i945 && l == 1u) p.x = align_to(blocks(width, 1), block > 1u ? 1u : 4u);
            else p.y += image_rows(l);
        }
        return p;
    }
    void size_2d() {
        set_pitch(blocks(width, 0));
        for (uint32_t l = 0; l < levels; ++l) rows = max_u(rows, place_2d(l).y + image_rows(l));
    }

    // i915: every slice has all levels
    uint32_t stack(uint32_t level) const {
        uint32_t y = 0;
        for (uint32_t l = 0; l < level; ++l) y += max_u(image_rows(l), 2u);
        return y;
    }
    void size_3d_stacked() { set_pitch(blocks(width, 0)), rows = stack(kStackLevels) * depth; }

    // i945: the slices of a level side by side, twice as many in the next one
    struct Pack {
        uint32_t x, y, across = 1;
        explicit Pack(const Layout& t) : x(align_to(t.width * t.bytes, 4u) / t.bytes), y(max_u(t.height, 2u)) {}
        void next() {
            if (x > 4u) x >>= 1, across <<= 1;
            if (y > 2u) y >>= 1;
        }
        uint32_t step() const { return align_to(x, 4u); }
        uint32_t row() const { return align_to(y, 2u); }
    };
    Place place_packed(uint32_t level, uint32_t layer) const {
        Pack p(*this);
        uint32_t y = 0;
        for (uint32_t l = 0; l < level; ++l, p.next()) y += (dim(depth, l) + p.across - 1u) / p.across * p.row();
        return {layer % p.across * p.step(), y + layer / p.across * p.row()};
    }
    void size_3d_packed() {
        uint32_t across = width;
        Pack p(*this);
        for (uint32_t l = 0; l < levels; ++l, p.next()) across = max_u(across, p.across * p.step());
        set_pitch(across);
        rows = place_packed(levels, 0).y;
    }

    // The large images of two faces side by side, their small levels below; +z and -z have them on the left
    struct Face {
        uint8_t x, y; // of the first level
        int8_t dx, dy; // to the next one, in sizes of that
    };
    static const Face& face(uint32_t f) {
        static constexpr Face kFaces[6] = {{0, 0, 0, 2}, {0, 2, 0, 2}, {1, 0, -1, 2}, {1, 2, -1, 2}, {1, 1, -1, 1}, {1, 3, -1, 1}}; // +x -x +y -y +z -z
        return kFaces[f];
    }
    static Place moved(Place p, const Face& f, uint32_t d) {
        return {p.x + static_cast<uint32_t>(f.dx) * d, p.y + static_cast<uint32_t>(f.dy) * d};
    }
    Place place_cube(uint32_t level, uint32_t layer) const {
        const Face& f = face(layer);
        const uint32_t n = blocks(width, 0), tree = sampled_levels();
        if (level >= tree) return {0, n * 4u + (level - tree) * 6u + layer};
        Place p{f.x * n, f.y * n};
        for (uint32_t l = 1; l <= level; ++l) p = moved(p, f, n >> l);
        return p;
    }
    // i945, blocks: images of 4x4 texels and less are elsewhere, most of them in a row below the faces
    Place place_cube_blocks(uint32_t level, uint32_t layer) const {
        const Face& f = face(layer);
        const uint32_t axis = layer >> 1, neg = layer & 1u, order = axis + 3u * neg; // +x +y +z -x -y -z
        const uint32_t d = width >> level, below = rows - 1u;
        if (d == 4u && axis == 2u) return {neg * 2u, below};
        if (width <= 2u) return {layer * 2u + level * 12u, below};
        if (d <= 2u) return {4u + order * 2u + (d == 1u ? 12u : 0u), below};
        Place p{f.x * width, f.y * width}; // texels
        for (uint32_t l = 1; l <= level; ++l) {
            const uint32_t n = width >> l;
            if (n == 4u && axis == 1u) p = {p.x - 8u, p.y + 12u};
            else p = moved(p, f, n);
        }
        return {p.x / 4u, p.y / 4u};
    }
    void size_cube() {
        const uint32_t n = blocks(width, 0);
        const bool below = block > 1u && i945;
        set_pitch(below ? max_u(n * 2u, 28u) : n * 2u);
        rows = below ? (width >= 4u ? n * 4u + 1u : 1u) : n * 4u + (levels - sampled_levels()) * 6u;
    }
};

// --- Maps and samplers ---

// Coordinates of a rectangle are texels
inline bool texel_coords(const pipe::TexBinding& b) { return b.tex.target == PipeTexTarget::kRect; }

// Coordinate components a map is sampled with, without q
inline uint32_t coords(PipeTexTarget t) { return t == PipeTexTarget::k3D || t == PipeTexTarget::kCube ? 3u : 2u; }

inline bool texture_ok(const pipe::Texture& t) { return t.driver_layout && map_format(t.fmt); }

inline uint32_t wrap_modes(const FbDev* dev, const pipe::TexBinding& b) {
    constexpr uint32_t kEdge = 2, kMode[6] = {0, 1, kEdge, 4, 5, kEdge};
    const pipe::Sampler& s = b.samp;
    const PipeTexTarget target = b.tex.target;
    if (target == PipeTexTarget::kCube) {
        if (s.wrap[0] == abi::PipeWrap::kClampToBorder || s.wrap[1] == abi::PipeWrap::kClampToBorder) note(dev, "border of cube maps");
        return kEdge << 12 | kEdge << 9 | kEdge << 6;
    }
    const bool lin = s.min == abi::PipeFilter::kLinear || s.mag == abi::PipeFilter::kLinear || s.max_aniso > 1u;
    uint32_t r = 0;
    for (uint32_t i = 0; i < (target == PipeTexTarget::k1D ? 1u : coords(target)); ++i) { // the rows of 1D textures repeat
        const abi::PipeWrap w = s.wrap[i];
        if (w == abi::PipeWrap::kClamp && lin) note(dev, "GL_CLAMP with linear filter");
        if (w == abi::PipeWrap::kClampToBorder && target == PipeTexTarget::k3D) note(dev, "border of 3D textures");
        r |= kMode[static_cast<uint32_t>(w) % 6u] << (12u - 3u * i);
    }
    return r;
}

constexpr const char* kNoteSmallBlocks = "levels of less than a block in a cube map";

// Dwords of one map and of its sampler
inline void texture_state(const FbDev* dev, const pipe::TexBinding& b, uint32_t unit, bool i945, uint32_t* map, uint32_t* sampler) {
    const pipe::Texture& t = b.tex;
    const pipe::Sampler& s = b.samp;
    const Layout layout(t, i945);
    const bool cube = t.target == PipeTexTarget::kCube;
    const uint32_t most = layout.sampled_levels() - 1u, base = t.base_level < most ? t.base_level : most, end = t.max_level < most ? t.max_level : most;
    const bool mip = s.mip != abi::PipeMipFilter::kNone && end > base;
    if (cube && !s.cube_faces && (s.min == abi::PipeFilter::kLinear || s.mag == abi::PipeFilter::kLinear)) note(dev, "filter across cube map edges");
    const abi::PipeFilter minify = tnl::min_filter(s);
    if (base && minify != s.mag) note(dev, "magnification filter with a base level"); // the level of detail counts from level 0
    if (most + 1u < t.levels && t.max_level > most && (t.base_level > most || s.mip != abi::PipeMipFilter::kNone)) note(dev, kNoteSmallBlocks);
    // in steps of 1/16 and 1/4 from level 0 on
    auto lod = [&](float v, float steps) {
        return static_cast<uint32_t>(fm::ifloor(fm::clamp(v + static_cast<float>(base), static_cast<float>(base), static_cast<float>(end)) * steps + 0.5f));
    };
    const uint32_t min_lod = mip ? lod(s.min_lod, 16.0f) : base * 16u;
    uint32_t max_lod = mip ? lod(fm::max(s.max_lod, s.min_lod), 4.0f) : base * 4u;
    const uint32_t mip_filter = mip && max_lod ? (s.mip == abi::PipeMipFilter::kLinear ? 3u : 1u) : base ? 1u : 0u;
    if (!max_lod) max_lod = 1; // at 0 the filter for minification would not be used
    const uint32_t aniso = s.max_aniso > 1u && !cube ? 2u : 0u;
    const uint32_t min = aniso ? aniso : minify == abi::PipeFilter::kLinear, mag = aniso ? aniso : s.mag == abi::PipeFilter::kLinear;
    const auto bias = static_cast<uint32_t>(fm::ifloor(fm::clamp(s.lod_bias, -16.0f, 15.9375f) * 16.0f + 0.5f)) & 0x1ffu;
    constexpr uint32_t kNormalized = 1u << 5, kAllFaces = 0x3fu << 15;
    map[0] = static_cast<uint32_t>(t.mem.vram);
    map[1] = (t.height - 1u) << 21 | (t.width - 1u) << 10 | map_format(t.fmt);
    map[2] = (layout.pitch / 4u - 1u) << 21 | kAllFaces | max_lod << 9 | (t.target == PipeTexTarget::k3D ? t.depth - 1u : 0u);
    sampler[0] = mip_filter << 20 | mag << 17 | min << 14 | bias << 5 | (aniso && s.max_aniso > 2u ? 1u << 3 : 0u);
    sampler[1] = min_lod << 24 | wrap_modes(dev, b) | (texel_coords(b) ? 0u : kNormalized) | unit << 1;
    float border[4];
    pipe::fmt_border(t.fmt, s.border, border);
    sampler[2] = pack_constant(border);
}

// --- Pixel shader ---

enum RegType : uint32_t { kRegR = 0, kRegT = 1, kRegC = 2, kRegS = 3, kRegOut = 4, kRegDepth = 5, kRegU = 6 };
constexpr uint32_t kTDiffuse = 8, kTSpecular = 9, kTFog = 10; // interpolated, after the 8 texture coordinates
enum Op : uint32_t {
    kNop = 0x0, kAdd = 0x1, kMov = 0x2, kMul = 0x3, kMad = 0x4, kDp2Add = 0x5,
    kDp3 = 0x6, kDp4 = 0x7, kFrc = 0x8, kRcp = 0x9, kRsq = 0xa, kExp = 0xb,
    kLog = 0xc, kCmp = 0xd, kMin = 0xe, kMax = 0xf, kFlr = 0x10, kMod = 0x11,
    kTrc = 0x12, kSge = 0x13, kSlt = 0x14,
    kTexld = 0x15, kTexldp = 0x16, kTexldb = 0x17, kTexkill = 0x18, kDcl = 0x19
};
constexpr uint32_t kXyz = 7, kW = 8, kXyzw = 15; // write masks
constexpr uint32_t kOne = 5, kZero = 4;          // selectors besides x to w

// Constants: those of the units, 0.5 and 4, the fog colour
constexpr uint32_t kConstMisc = kUnits, kConstFog = kUnits + 1u, kConsts = kUnits + 2u;

struct Src {
    uint32_t type, nr, sel = 0x0123; // a selector for x, y, z, w each from the top nibble, + 8: negated

    Src swizzle(uint32_t x, uint32_t y, uint32_t z, uint32_t w) const { return {type, nr, pick(x) << 12 | pick(y) << 8 | pick(z) << 4 | pick(w)}; }
    Src all(uint32_t c) const { return swizzle(c, c, c, c); }
    Src operator-() const { return {type, nr, sel ^ 0x8888u}; }
    uint32_t pick(uint32_t c) const { return c < 4u ? sel >> (12u - 4u * c) & 15u : c; }
};

struct Program {
    Commands& out;
    uint32_t head, insts = 0, last = 0; // of `out`: the command, the last instruction
    static constexpr uint32_t kTex0 = 1, kTemp = kTex0 + kUnits; // R0 is the colour so far

    explicit Program(Commands& c) : out(c), head(c.n) { c.put(0); }
    void finish() { out.dw[head] = 0x7d050000u | (insts * 3u - 1u); }

    void inst(uint32_t a, uint32_t b, uint32_t c) { last = out.n, out.put(a), out.put(b), out.put(c), ++insts; }
    void declare(RegType type, uint32_t nr, uint32_t bits) { inst(kDcl << 24 | type << 19 | nr << 14 | bits, 0, 0); }
    void sample(uint32_t dst, uint32_t unit, bool project) {
        inst((project ? kTexldp : kTexld) << 24 | kRegR << 19 | dst << 14 | unit, kRegT << 24 | unit << 17, 0);
    }
    void tex(Op o, RegType dt, uint32_t dst, uint32_t unit, RegType ct, uint32_t cnr) {
        inst(o << 24 | dt << 19 | dst << 14 | (unit & 15u), ct << 24 | cnr << 17, 0);
    }
    void texkill(RegType dt, uint32_t dummy_dst, RegType ct, uint32_t cnr) {
        inst(kTexkill << 24 | dt << 19 | dummy_dst << 14, ct << 24 | cnr << 17, 0);
    }
    void op_dst(Op o, RegType dt, uint32_t dst, uint32_t mask, bool sat, Src a, Src b = {kRegR, 0}, Src c = {kRegR, 0}) {
        inst(o << 24 | (sat ? 1u << 22 : 0u) | dt << 19 | dst << 14 | mask << 10 | a.type << 7 | a.nr << 2,
             a.sel << 16 | b.type << 13 | b.nr << 8 | b.sel >> 8, (b.sel & 255u) << 24 | c.type << 21 | c.nr << 16 | c.sel);
    }
    void op(Op o, uint32_t dst, uint32_t mask, bool sat, Src a, Src b = {kRegR, 0}, Src c = {kRegR, 0}) {
        if (a.type == kRegC && b.type == kRegC && a.nr != b.nr) { // an instruction reads one constant
            op(kMov, kTemp + 2u, kXyzw, false, b);
            b = {kRegR, kTemp + 2u};
        }
        op_dst(o, kRegR, dst, mask, sat, a, b, c);
    }
    // The colour output; the instruction that made all of the colour writes it itself
    void result(const Src& color) {
        constexpr uint32_t kDst = 7u << 19 | 31u << 14 | kXyzw << 10;
        if (color.type == kRegR && !color.nr && (out.dw[last] & kDst) == kXyzw << 10) out.dw[last] |= kRegOut << 19;
        else op(kMov, 0, kXyzw, false, color), out.dw[last] |= kRegOut << 19;
    }
};

// One texture environment: R0 from `prev`, the colour before it
struct Env {
    Program& p;
    const abi::PipeTexEnv& e;
    uint32_t unit;
    Src prev;

    struct Arg {
        Src src;
        bool inverse;
    };
    Arg arg(bool alpha, uint32_t i) const {
        const uint32_t s = alpha ? e.src_a[i] : e.src_rgb[i], operand = alpha ? e.operand_a[i] : e.operand_rgb[i];
        const auto from = static_cast<PipeEnvSrc>(s);
        const uint32_t tex = from >= PipeEnvSrc::kTexture0 ? s - static_cast<uint32_t>(PipeEnvSrc::kTexture0) : unit;
        Src r = from == PipeEnvSrc::kConstant ? Src{kRegC, unit} : from == PipeEnvSrc::kPrimary ? Src{kRegT, kTDiffuse}
              : from == PipeEnvSrc::kPrevious ? prev : Src{kRegR, Program::kTex0 + (tex < kUnits ? tex : unit)};
        if (alpha || operand >= static_cast<uint32_t>(PipeEnvOperand::kAlpha)) r = r.all(3);
        return {r, (operand & 1u) != 0u};
    }
    // The argument itself, in a temporary when it is one minus something
    Src value(const Arg& a, uint32_t mask, uint32_t temp) const {
        if (!a.inverse) return a.src;
        p.op(kAdd, temp, mask, false, -a.src, a.src.all(kOne));
        return {kRegR, temp};
    }
    void combine(bool alpha, uint32_t mask) const {
        constexpr uint32_t t = Program::kTemp;
        const uint32_t shift = alpha ? e.shift_a : e.shift_rgb, dst = shift ? t : 0u;
        const bool sat = !shift;
        const auto op = static_cast<PipeEnvOp>(alpha ? e.op_a : e.op_rgb);
        auto arg_value = [&](uint32_t i) { return value(arg(alpha, i), mask, t + i); };
        const Src half = Src{kRegC, kConstMisc}.all(0);
        switch (op) {
        case PipeEnvOp::kModulate: {
            const Src a = arg_value(0);
            p.op(kMul, dst, mask, sat, a, arg_value(1));
            break;
        }
        case PipeEnvOp::kAdd:
        case PipeEnvOp::kAddSigned:
        case PipeEnvOp::kSubtract: {
            const bool bias = op == PipeEnvOp::kAddSigned;
            const Src a = arg_value(0), b = arg_value(1);
            p.op(kAdd, bias ? t : dst, mask, sat && !bias, a, op == PipeEnvOp::kSubtract ? -b : b);
            if (bias) p.op(kAdd, dst, mask, sat, {kRegR, t}, -half);
            break;
        }
        case PipeEnvOp::kInterpolate: { // a * c + b * (1 - c)
            const Arg c = arg(alpha, 2);
            const Src x = arg_value(c.inverse ? 1 : 0), y = arg_value(c.inverse ? 0 : 1);
            p.op(kAdd, t + 2u, mask, false, x, -y);
            p.op(kMad, dst, mask, sat, c.src, {kRegR, t + 2u}, y);
            break;
        }
        case PipeEnvOp::kDot3Rgb:
        case PipeEnvOp::kDot3Rgba:
            for (uint32_t i = 0; i < 2; ++i) {
                const Arg a = arg(alpha, i);
                p.op(kAdd, t + i, kXyz, false, a.inverse ? -a.src : a.src, a.inverse ? half : -half);
            }
            p.op(kDp3, t, mask, false, {kRegR, t}, {kRegR, t + 1u});
            p.op(kMul, dst, mask, sat, {kRegR, t}, Src{kRegC, kConstMisc}.all(1));
            break;
        default: p.op(kMov, dst, mask, sat, arg_value(0)); break;
        }
        if (shift == 1u) p.op(kAdd, 0, mask, true, {kRegR, t}, {kRegR, t});
        if (shift >= 2u) p.op(kMul, 0, mask, true, {kRegR, t}, Src{kRegC, kConstMisc}.all(1));
    }
    // One operation makes colour and alpha when they differ in the components only
    bool alike() const {
        if (e.op_rgb != e.op_a || e.shift_rgb != e.shift_a || e.op_rgb >= static_cast<uint32_t>(PipeEnvOp::kDot3Rgb)) return false;
        for (uint32_t i = 0; i < (e.op_rgb == static_cast<uint32_t>(PipeEnvOp::kInterpolate) ? 3u : e.op_rgb ? 2u : 1u); ++i)
            if (e.src_rgb[i] != e.src_a[i] || ((e.operand_rgb[i] ^ e.operand_a[i]) & 1u)) return false;
        return true;
    }
    void emit() const {
        if (alike() || e.op_rgb == static_cast<uint32_t>(PipeEnvOp::kDot3Rgba)) return combine(false, kXyzw);
        combine(false, kXyz), combine(true, kW);
    }
};

// Texture environments of the units, colour sum and fog. projected: units whose coordinates have a q
inline void fragment_program(const pipe::State& st, uint32_t units, uint32_t projected, Commands& c) {
    const pipe::Fixed& ff = *st.ff;
    const bool sum = pipe::color_sum(ff), fog = ff.fog != abi::PipeFog::kOff;
    Program p(c);
    p.declare(kRegT, kTDiffuse, kXyzw << 10);
    if (sum) p.declare(kRegT, kTSpecular, kXyz << 10);
    if (fog) p.declare(kRegT, kTFog, kW << 10);
    for (uint32_t u = 0; u < kUnits; ++u) {
        if (!(units >> u & 1u)) continue;
        const PipeTexTarget t = st.tex[1][u].tex.target;
        p.declare(kRegT, u, (projected >> u & 1u ? kXyzw : coords(t) == 3u ? kXyz : 3u) << 10);
        p.declare(kRegS, u, t == PipeTexTarget::kCube ? 1u << 22 : t == PipeTexTarget::k3D ? 2u << 22 : 0u);
    }
    for (uint32_t u = 0; u < kUnits; ++u)
        if (units >> u & 1u) p.sample(Program::kTex0 + u, u, projected >> u & 1u);
    Src color{kRegT, kTDiffuse};
    for (uint32_t u = 0; u < kUnits; ++u) {
        if (!(units >> u & 1u)) continue;
        Env{p, ff.unit[u].env, u, color}.emit();
        color = {kRegR, 0};
    }
    if (sum) p.op(kAdd, 0, kXyzw, true, color, Src{kRegT, kTSpecular}.swizzle(0, 1, 2, kZero)), color = {kRegR, 0};
    if (fog) { // alpha stays: (alpha - 0) * 1 + 0
        const Src to = Src{kRegC, kConstFog}.swizzle(0, 1, 2, kZero);
        p.op(kAdd, Program::kTemp, kXyzw, false, color, -to);
        p.op(kMad, 0, kXyzw, true, Src{kRegT, kTFog}.swizzle(3, 3, 3, kOne), {kRegR, Program::kTemp}, to);
        color = {kRegR, 0};
    }
    p.result(color);
    p.finish();
}

inline void put_constant(Commands& c, const float* v) {
    for (uint32_t i = 0; i < 4; ++i) c.put(fm::bits(fm::clamp(v[i], 0.0f, 1.0f)));
}
inline void fragment_constants(const pipe::State& st, uint32_t units, Commands& c) {
    constexpr float kNone[4] = {};
    c.put(0x7d060000u | kConsts * 4u), c.put((1u << kConsts) - 1u);
    for (uint32_t u = 0; u < kUnits; ++u) put_constant(c, units >> u & 1u ? st.ff->unit[u].env.constant : kNone);
    c.put(fm::bits(0.5f)), c.put(fm::bits(4.0f)), c.put(0), c.put(0);
    put_constant(c, st.ff->fog_color);
}

// --- Fragments and targets ---

// Colour format of DST_BUF_VARS, 0: none
inline uint32_t color_format(PipeFmt f) { return f == PipeFmt::kB8G8R8A8Unorm ? 3u << 8 : f == PipeFmt::kB5G6R5Unorm ? 2u << 8 : 0u; }

constexpr uint32_t kS5Logic = 1u << 0, kS5Stencil = 3u << 2; // test and write
constexpr uint32_t kS6AlphaTest = 1u << 31, kS6DepthTest = 1u << 19, kS6Blend = 1u << 15, kS6DepthWrite = 1u << 3, kS6Color = 1u << 2,
                   kS6LastVertex = 2u;

struct Fragment {
    uint32_t s5 = 0, s6 = kS6LastVertex;
    uint32_t modes4 = 0x6d000000u | 1u << 23 | 0xcu << 18 | 1u << 17 | 1u << 16 | 0xffffu; // copy, all stencil bits
    uint32_t back_ops = 0x68000000u | 1u << 1, back_masks = 0x69000000u | 1u << 17 | 1u << 16 | 0xffffu; // one stencil for both faces
    uint32_t alpha_blend = 0x6b000000u | 1u << 23; // that of the colour
    uint32_t blend_color = 0, stipple = 0;
};

inline uint32_t write_disables(uint32_t color_mask) { // bit 0 red; alpha, red, green, blue from the top bit
    return ((color_mask & 8u ? 0u : 8u) | (color_mask & 1u ? 0u : 4u) | (color_mask & 2u ? 0u : 2u) | (color_mask & 4u ? 0u : 1u)) << 28;
}

inline uint32_t blend_factor(abi::PipeBlendFactor f) {
    constexpr uint8_t kFactor[15] = {1, 2, 3, 4, 9, 10, 5, 6, 7, 8, 12, 13, 14, 15, 11};
    const auto i = static_cast<uint32_t>(f);
    return i < 15u ? kFactor[i] : 2u;
}

inline void blend_state(const pipe::State& st, const pipe::Blend& b, Fragment& f) {
    struct Function {
        uint32_t eq, src, dst;
    };
    auto function = [](abi::PipeBlendEq eq, abi::PipeBlendFactor s, abi::PipeBlendFactor d) -> Function {
        const bool factors = eq < abi::PipeBlendEq::kMin; // GL_MIN and GL_MAX have none
        return {static_cast<uint32_t>(eq) & 7u, factors ? blend_factor(s) : 2u, factors ? blend_factor(d) : 2u};
    };
    const Function c = function(b.eq_rgb, b.src_rgb, b.dst_rgb), a = function(b.eq_a, b.src_a, b.dst_a);
    f.s6 |= kS6Blend | c.eq << 12 | c.src << 8 | c.dst << 4;
    if (a.eq != c.eq || a.src != c.src || a.dst != c.dst)
        f.alpha_blend |= 1u << 22 | 1u << 21 | a.eq << 16 | 1u << 11 | a.src << 6 | 1u << 5 | a.dst;
    f.blend_color = pack_constant(st.blend_color);
}

// Comparison and operations, as they are in S5 above bit 4 and in the state of back faces above bit 2
inline uint32_t stencil_ops(const pipe::Stencil& s) {
    auto op = [](abi::PipeStencilOp o) {
        constexpr uint8_t kOp[8] = {0, 1, 2, 3, 4, 7, 5, 6};
        return uint32_t{kOp[static_cast<uint32_t>(o) & 7u]};
    };
    return compare(s.func) << 9 | op(s.fail) << 6 | op(s.zfail) << 3 | op(s.zpass);
}

inline void stencil_state(const pipe::State& st, bool filled, Fragment& f) {
    // Clockwise triangles are front faces for the hardware; points and lines have no back
    const bool ccw = st.rs.flags & abi::kPipeRsFrontCcw;
    const pipe::Stencil &cw = filled && ccw ? st.ds.back : st.ds.front, &other = filled && !ccw ? st.ds.back : st.ds.front;
    f.s5 |= kS5Stencil | uint32_t{cw.ref} << 16 | stencil_ops(cw) << 4;
    f.modes4 = (f.modes4 & ~0xffffu) | uint32_t{cw.mask} << 8 | cw.writemask;
    if (cw.ref == other.ref && cw.mask == other.mask && cw.writemask == other.writemask && stencil_ops(cw) == stencil_ops(other)) return;
    f.back_ops |= 1u << 23 | uint32_t{other.ref} << 15 | 1u << 14 | stencil_ops(other) << 2 | 1u;
    f.back_masks = (f.back_masks & ~0xffffu) | uint32_t{other.mask} << 8 | other.writemask;
}

// The hardware repeats 4x4 pixels, from the top row and the right column on. Other patterns get one of the same coverage.
inline uint32_t stipple_mask(const FbDev* dev, const pipe::State& st, uint32_t h) {
    const pipe::CoordRows cr = pipe::coord_rows(st.rs.flags, st.rs.coord_row, h);
    uint32_t mask = 0, set = 0;
    bool repeats = true;
    for (uint32_t y = 0; y < 32; ++y) {
        const uint32_t row = st.rs.poly_stipple[static_cast<uint32_t>(fm::ifloor(cr.scale * (static_cast<float>(y) + 0.5f) + cr.offset)) & 31u];
        if (y < 4u) mask |= (row & 15u) << 4u * y;
        repeats = repeats && row == (mask >> 4u * (y & 3u) & 15u) * 0x11111111u;
        set += static_cast<uint32_t>(__builtin_popcount(row));
    }
    if (repeats) return mask;
    note(dev, "polygon stipple of more than 4x4 pixels");
    constexpr uint8_t kOrder[16] = {0, 8, 2, 10, 12, 4, 14, 6, 3, 11, 1, 9, 15, 7, 13, 5};
    mask = 0;
    for (uint32_t i = 0; i < 16; ++i) mask |= set > kOrder[i] * 64u + 32u ? 1u << i : 0u;
    return mask;
}

inline void fragment_state(const FbDev* dev, const pipe::State& st, bool filled, uint32_t h, Fragment& f) {
    const pipe::Blend& b = st.blend[0];
    if (st.ncolor && st.color[0].valid()) {
        f.s6 |= kS6Color, f.s5 |= write_disables(b.color_mask);
        if (b.logic) f.s5 |= kS5Logic, f.modes4 = (f.modes4 & ~(15u << 18)) | logic_rop(b.logic_op) << 18;
        else if (b.enable) blend_state(st, b, f);
    }
    if (st.zs.valid() && st.ds.depth_test) f.s6 |= kS6DepthTest | compare(st.ds.depth_func) << 16 | (st.ds.depth_write ? kS6DepthWrite : 0u);
    if (st.zs.fmt == PipeFmt::kZ24UnormS8Uint && st.zs.valid() && st.ds.stencil) stencil_state(st, filled, f);
    if (st.ff && st.ff->alpha_func != abi::PipeCompare::kAlways)
        f.s6 |= kS6AlphaTest | compare(st.ff->alpha_func) << 28 | unorm8(st.ff->alpha_ref) << 20;
    if (filled && (st.rs.flags & abi::kPipeRsPolyStipple)) f.stipple = 1u << 16 | stipple_mask(dev, st, h);
}

// Vertices: x, y, z, 1/w, the colour, then what the program reads of the secondary colour, fog and coordinates
struct VertexFormat {
    uint32_t s2 = ~0u, s4 = 1u << 23 | 2u << 19 | 1u << 13 | 2u << 6 | 1u << 10, dwords = 5; // no culling
    void specular() { s4 |= 1u << 11, ++dwords; }
    void fog() { s4 |= 1u << 2, ++dwords; }
    void texture(uint32_t unit, uint32_t components) { // 2 to 4
        s2 = (s2 & ~(15u << 4u * unit)) | (components - 2u) << 4u * unit, dwords += components;
    }
};

inline void immediate_state(const VertexFormat& v, const Fragment& f, Commands& c) {
    c.put(0x7d040000u | 0x7cu << 4 | 4u); // S2 to S6
    c.put(v.s2), c.put(0), c.put(v.s4), c.put(f.s5), c.put(f.s6);
    c.close(kImmediate);
}
inline void dynamic_state(const Fragment& f, const pipe::Rect& clip, Commands& c) {
    c.put(f.modes4), c.put(f.back_ops), c.put(f.back_masks);
    c.put(0x7d880000u), c.put(f.blend_color), c.put(f.alpha_blend);
    c.put(0x7d830000u), c.put(f.stipple);
    c.put(0x7c800003u), c.put(0x7d810001u), c.put(clip.y << 16 | clip.x), c.put((clip.y + clip.h - 1u) << 16 | (clip.x + clip.w - 1u));
    c.close(kDynamic);
}

} // namespace fb::i915
