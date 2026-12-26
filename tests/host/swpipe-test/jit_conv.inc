// Host test: the native ROP code of the software pipe against its interpreter bit for bit; float and normalized
// integer conversions round correctly (GL 4.6 section 2.3.5)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/util/sw_pipe_rast_jit.h"

namespace jit_conv {
namespace sd = gpu::sw::detail;
namespace jr = gpu::sw::detail::jit_rop;

// Floats of [0, 1.25] in steps of 2^11 ulps, special values, and neighbours of each rounding boundary
// (k + 1/2) / (2^bits - 1): all boundaries up to 16 bits, every step-th of 24 bits
static std::vector<float> samples(uint32_t bits) {
    std::vector<float> v;
    for (uint32_t u = 0; u < 0x3fa00000u; u += 2048) v.push_back(bf(u));
    for (uint32_t u : {0x80000000u, 0xbf800000u, 0xbe800000u, 0x7f800000u, 0xff800000u, 0x7fc00000u, 0xffc00000u, 0x7f800001u,
                       0x00000001u, 0x3f7fffffu, 0x3f800001u, 0x3effffffu, 0x3f000001u})
        v.push_back(bf(u));
    const uint32_t max = (1u << bits) - 1, step = bits > 16 ? 251 : 1, span = bits > 16 ? 16 : bits > 8 ? 8 : 64;
    for (uint32_t k = 0; k < max; k += step) {
        const uint32_t c = f2u(static_cast<float>((k + 0.5) / max));
        for (uint32_t d = 0; d <= 2 * span; ++d) v.push_back(bf(c - span + d));
    }
    return v;
}

static sd::Rt make_rt(PipeFmt fmt, uint8_t* base, uint32_t pitch, const pipe::Blend& b) {
    sd::Rt rt{};
    rt.base = rt.base0 = base, rt.pitch = pitch, rt.bpp = pipe::fmt_info(fmt).bytes, rt.blend = b, rt.full = true;
    for (uint32_t k = 0; k < rt.bpp; ++k) rt.wmask[k] = 0xff;
    rt.bc[0] = 0.2f, rt.bc[1] = 0.45f, rt.bc[2] = 0.7f, rt.bc[3] = 0.35f;
    return rt;
}

// Colours of the samples through the native quad and group writers and the interpreter's, with destination bytes
// from fill; returns the mismatches
static uint32_t rt_compare(PipeFmt fmt, const pipe::Blend& b, const std::vector<float>& in, const std::function<uint8_t(uint32_t)>& fill,
                           const char* what) {
    sd::RtFn jq = jr::lookup_rt(fmt, b, true), iq = nullptr;
    sd::RtGroupFn jg = jr::lookup_rt_group(fmt, b, true);
    bool unorm = false;
    if (!jq || !sd::select_rt(fmt, b.enable, iq, unorm)) return 0;
    const uint32_t bpp = pipe::fmt_info(fmt).bytes, pitch = 2 * bpp;
    uint8_t ref[32], got[32], grp[32];
    sd::Rt rref = make_rt(fmt, ref, pitch, b), rgot = make_rt(fmt, got, pitch, b), rgrp = make_rt(fmt, grp, pitch, b);
    uint32_t bad = 0, n = 0;
    static const uint32_t kMasks[] = {0xf, 0x1, 0x6, 0xb};
    for (size_t i = 0; i < in.size(); i += 4, ++n) {
        alignas(16) ip::Reg col{}, src1{};
        for (uint32_t c = 0; c < 4; ++c)
            for (uint32_t l = 0; l < 4; ++l) {
                col.v[c][l] = f2u(in[(i + l + 5 * c) % in.size()]);
                src1.v[c][l] = f2u(in[(i + 3 * l + 7 * c + 1) % in.size()]);
            }
        const uint32_t mask = kMasks[n & 3];
        for (uint32_t k = 0; k < 2 * pitch; ++k) ref[k] = got[k] = grp[k] = fill(static_cast<uint32_t>(i) * 16 + k);
        iq(rref, ref, pitch, col, src1, mask);
        jq(rgot, got, pitch, col, src1, mask);
        if (jg) {
            const int32_t xs[1] = {0}, ys[1] = {0};
            jg(rgrp, xs, ys, &col, &src1, mask, 1);
        }
        const bool ok = !memcmp(ref, got, 2 * pitch) && (!jg || !memcmp(ref, grp, 2 * pitch));
        if (!ok && bad++ < 4) {
            printf("  %s mask %x: col %08x %08x %08x %08x lane 0, interpreter", what, mask, col.v[0][0], col.v[1][0], col.v[2][0], col.v[3][0]);
            for (uint32_t k = 0; k < 2 * pitch; ++k) printf(" %02x", ref[k]);
            printf(", native");
            for (uint32_t k = 0; k < 2 * pitch; ++k) printf(" %02x", got[k]);
            if (jg) {
                printf(", group");
                for (uint32_t k = 0; k < 2 * pitch; ++k) printf(" %02x", grp[k]);
            }
            printf("\n");
        }
    }
    return bad;
}

static uint32_t ds_compare(PipeFmt fmt, const std::vector<float>& in) {
    sd::DsFn jd = jr::lookup_ds(fmt, abi::PipeCompare::kAlways, true), id = sd::select_ds(fmt, false);
    if (!jd || !id) return 0;
    const uint32_t bpp = pipe::fmt_info(fmt).bytes, pitch = 2 * bpp;
    uint8_t ref[16], got[16];
    auto make = [&](uint8_t* p) {
        sd::Ds d{};
        d.z = {p, p, 0, pitch, bpp};
        d.test = d.write = true, d.zfunc = abi::PipeCompare::kAlways;
        return d;
    };
    const sd::Ds dref = make(ref), dgot = make(got);
    uint32_t bad = 0;
    for (size_t i = 0; i < in.size(); i += 4) {
        const float z[4] = {in[i], in[(i + 1) % in.size()], in[(i + 2) % in.size()], in[(i + 3) % in.size()]};
        const uint32_t mask = (i / 4) & 1 ? 0x9 : 0xf;
        memset(ref, 0x5a, sizeof(ref)), memset(got, 0x5a, sizeof(got));
        const uint32_t pr = id(dref, 0, 0, z, mask, true), pg = jd(dgot, 0, 0, z, mask, true);
        if ((pr != pg || memcmp(ref, got, 2 * pitch)) && bad++ < 4)
            printf("  depth %u bytes mask %x: z %08x %08x %08x %08x, interpreter %08x native %08x (lane 0)\n", bpp, mask, f2u(z[0]),
                   f2u(z[1]), f2u(z[2]), f2u(z[3]), bpp == 2 ? gpu::sw::ld16(ref) : gpu::sw::ld32(ref), bpp == 2 ? gpu::sw::ld16(got) : gpu::sw::ld32(got));
    }
    return bad;
}

// The x87 JIT of i386 keeps the excess precision of its registers between operations (docs/sw-pipe.md): there only
// single conversions are compared
#if defined(__i386__)
constexpr bool kExcess = true;
#else
constexpr bool kExcess = false;
#endif

// Each float result rounded to its type, also with x87 excess precision
static float r32(float x) {
    volatile float v = x;
    return v;
}

// Varying interpolation of the native code against the interpreter's expressions (sw_pipe_rast.cc flush_impl): every
// product rounds before its sum, on ISAs with fused multiply-add too
static uint32_t interp_compare() {
    const sd::InterpFn fn = jr::lookup_interp(2, 0x2); // varying 1 without perspective
    if (!fn) return 0;
    std::mt19937 rng(11);
    std::uniform_real_distribution<float> uw(0.0f, 1.0f), up(-4.0f, 4.0f), uq(0.05f, 3.0f);
    uint32_t bad = 0;
    for (uint32_t it = 0; it < 4000; ++it) {
        const uint32_t n = 1 + it % ip::kGroups;
        alignas(16) float b1[ip::kGroups][4], b2[ip::kGroups][4], wi[ip::kGroups][4], planes[2 * 4 * 3];
        alignas(16) ip::Reg out[2][ip::kGroups];
        ip::Reg* dst[2] = {out[0], out[1]};
        for (uint32_t g = 0; g < n; ++g)
            for (uint32_t l = 0; l < 4; ++l) b1[g][l] = uw(rng), b2[g][l] = uw(rng) * (1.0f - b1[g][l]);
        for (float& p : planes) p = up(rng);
        const float q0 = uq(rng), q1 = uq(rng), q2 = uq(rng);
        const sd::InterpArgs a{&b1[0][0], &b2[0][0], &wi[0][0], planes, dst, q0, q1, q2, n};
        fn(&a);
        for (uint32_t g = 0; g < n; ++g)
            for (uint32_t l = 0; l < 4; ++l) {
                const float x1 = b1[g][l], x2 = b2[g][l], l1 = r32(x1 * q1), l2 = r32(x2 * q2);
                const float sum = r32(r32(r32(r32(r32(1.0f - x1) - x2) * q0) + l1) + l2), is = r32(1.0f / sum);
                const float w1[2] = {r32(l1 * is), x1}, w2[2] = {r32(l2 * is), x2};
                bool ok = f2u(wi[g][l]) == f2u(sum);
                for (uint32_t v = 0; v < 2; ++v)
                    for (uint32_t c = 0; c < 4; ++c) {
                        const float* pl = planes + (v * 4 + c) * 3;
                        ok &= out[v][g].v[c][l] == f2u(r32(r32(pl[0] + r32(w1[v] * pl[1])) + r32(w2[v] * pl[2])));
                    }
                if (!ok && bad++ < 4) printf("  interpolation group %u lane %u: b1 %08x b2 %08x 1/w %08x, interpreter %08x\n", g, l, f2u(x1), f2u(x2), f2u(wi[g][l]), f2u(sum));
            }
    }
    return bad;
}

// Shader multiply-add and dot products against a separately rounded product and sum
static uint32_t mad_compare() {
    Module m;
    m.stage = Stage::kVertex;
    const uint32_t i0 = m.input(Sem::kGeneric, 0), i1 = m.input(Sem::kGeneric, 1), i2 = m.input(Sem::kGeneric, 2);
    const uint32_t o0 = m.output(Sem::kGeneric, 0), o1 = m.output(Sem::kGeneric, 1), o2 = m.output(Sem::kGeneric, 2);
    m.emit(Op::kMad, odst(o0), isrc(i0), isrc(i1), isrc(i2));
    m.emit(Op::kDp4, odst(o1), isrc(i0), isrc(i1));
    m.emit(Op::kDp3, odst(o2), isrc(i1), isrc(i2));
    ip::Program* p = ip::create(m);
    if (!p) return 1;
    ip::Machine mc;
    mc.bind(p);
    std::mt19937 rng(13);
    std::uniform_real_distribution<float> ux(-2.0f, 2.0f);
    uint32_t bad = 0;
    for (uint32_t it = 0; it < 2000; ++it) {
        float x[3][4][4];
        for (uint32_t k = 0; k < 3; ++k)
            for (uint32_t c = 0; c < 4; ++c)
                for (uint32_t l = 0; l < 4; ++l) mc.in(k)->v[c][l] = f2u(x[k][c][l] = ux(rng));
        mc.run(0xf, false);
        for (uint32_t l = 0; l < 4; ++l) {
            const auto dot = [&](uint32_t a, uint32_t b, uint32_t nc) {
                float d = r32(x[a][0][l] * x[b][0][l]);
                for (uint32_t c = 1; c < nc; ++c) d = r32(r32(x[a][c][l] * x[b][c][l]) + d);
                return d;
            };
            bool ok = mc.out(1)->v[0][l] == f2u(dot(0, 1, 4)) && mc.out(2)->v[0][l] == f2u(dot(1, 2, 3));
            for (uint32_t c = 0; c < 4; ++c) ok &= mc.out(0)->v[c][l] == f2u(r32(r32(x[0][c][l] * x[1][c][l]) + x[2][c][l]));
            if (!ok && bad++ < 4) printf("  shader mad/dp lane %u: mad %08x dp4 %08x dp3 %08x\n", l, mc.out(0)->v[0][l], mc.out(1)->v[0][l], mc.out(2)->v[0][l]);
        }
    }
    ip::destroy(p);
    return bad;
}

static void test() {
    using abi::PipeBlendEq;
    using abi::PipeBlendFactor;
    if (kExcess) printf("jit_conv: x87 JIT, chains of float operations not compared\n");
    const uint32_t bad_mad = kExcess ? 0 : mad_compare();
    CHECKM(bad_mad == 0, "shader multiply-add and dot products: %u lanes differ from separate rounding", bad_mad);
    if (!jr::lookup_rt(PipeFmt::kR8G8B8A8Unorm, pipe::Blend{}, true)) {
        printf("jit_conv: no native code on this host, skipped\n");
        return;
    }
    // Unpacking: every 8-bit value through the vertex fetcher and the nearest 2D sampler
    for (PipeFmt fmt : {PipeFmt::kR8G8B8A8Unorm, PipeFmt::kB8G8R8A8Unorm}) {
        uint32_t bad = 0;
        if (jr::VFetchFn vf = jr::lookup_vfetch(fmt)) {
            uint8_t data[256 * 4];
            for (uint32_t i = 0; i < 256; ++i) data[4 * i] = uint8_t(i), data[4 * i + 1] = uint8_t(255 - i), data[4 * i + 2] = uint8_t(i * 7), data[4 * i + 3] = uint8_t(i ^ 0x5a);
            for (uint32_t v0 = 0; v0 < 256; v0 += 16) {
                uint32_t vids[16];
                alignas(16) ip::Reg dst[4] = {};
                for (uint32_t k = 0; k < 16; ++k) vids[k] = v0 + k;
                const jr::VFetchArgs a{data, sizeof(data), vids, 0, 4, 16, dst};
                vf(&a);
                for (uint32_t k = 0; k < 16; ++k) {
                    float want[4];
                    if (fmt == PipeFmt::kR8G8B8A8Unorm) gpu::sw::Px<PipeFmt::kR8G8B8A8Unorm>::unpack(data + 4 * (v0 + k), want);
                    else gpu::sw::Px<PipeFmt::kB8G8R8A8Unorm>::unpack(data + 4 * (v0 + k), want);
                    for (uint32_t c = 0; c < 4; ++c)
                        if (dst[k / 4].v[c][k % 4] != f2u(want[c]) && bad++ < 4)
                            printf("  vertex fetch fmt %u vertex %u component %u: %08x, interpreter %08x\n", unsigned(fmt), v0 + k, c,
                                   dst[k / 4].v[c][k % 4], f2u(want[c]));
                }
            }
        }
        if (jr::Tex2dFn tf = jr::lookup_tex2d(fmt, false, abi::PipeWrap::kClampToEdge, abi::PipeWrap::kClampToEdge, true)) {
            uint8_t tex[256 * 4];
            for (uint32_t i = 0; i < 256; ++i) tex[4 * i] = uint8_t(i), tex[4 * i + 1] = uint8_t(i * 3), tex[4 * i + 2] = uint8_t(255 - i), tex[4 * i + 3] = uint8_t(i * 11);
            for (uint32_t t0 = 0; t0 < 256; t0 += 4) {
                alignas(16) float u4[4], v4[4] = {0.5f, 0.5f, 0.5f, 0.5f}, out[16];
                for (uint32_t l = 0; l < 4; ++l) u4[l] = static_cast<float>(t0 + l) + 0.5f;
                const jr::Tex2dArgs a{tex, 256, 1, 256 * 4, u4, v4, out};
                tf(&a);
                for (uint32_t l = 0; l < 4; ++l) {
                    float want[4];
                    if (fmt == PipeFmt::kR8G8B8A8Unorm) gpu::sw::Px<PipeFmt::kR8G8B8A8Unorm>::unpack(tex + 4 * (t0 + l), want);
                    else gpu::sw::Px<PipeFmt::kB8G8R8A8Unorm>::unpack(tex + 4 * (t0 + l), want);
                    for (uint32_t c = 0; c < 4; ++c)
                        if (f2u(out[c * 4 + l]) != f2u(want[c]) && bad++ < 8)
                            printf("  nearest texel fmt %u x %u component %u: %08x, interpreter %08x\n", unsigned(fmt), t0 + l, c,
                                   f2u(out[c * 4 + l]), f2u(want[c]));
                }
            }
        }
        CHECKM(bad == 0, "native 8-bit unpacking of format %u: %u values differ from the interpreter", unsigned(fmt), bad);
    }
    // Packing: dense floats through the colour and depth writers
    const std::vector<float> s8 = samples(8), s6 = samples(6), s16 = samples(16), s24 = samples(24);
    auto zero = [](uint32_t) { return uint8_t(0); };
    for (PipeFmt fmt : {PipeFmt::kR8G8B8A8Unorm, PipeFmt::kB8G8R8A8Unorm}) {
        const uint32_t bad = rt_compare(fmt, pipe::Blend{}, s8, zero, "pack");
        CHECKM(bad == 0, "native 8-bit packing of format %u: %u quads differ from the interpreter", unsigned(fmt), bad);
    }
    std::vector<float> s565 = s6;
    s565.insert(s565.end(), s8.begin(), s8.begin() + s8.size() / 4);
    const uint32_t bad565 = rt_compare(PipeFmt::kB5G6R5Unorm, pipe::Blend{}, s565, zero, "565");
    CHECKM(bad565 == 0, "native B5G6R5 packing: %u quads differ from the interpreter", bad565);
    const uint32_t bad16 = ds_compare(PipeFmt::kZ16Unorm, s16), bad24 = ds_compare(PipeFmt::kZ24UnormS8Uint, s24);
    CHECKM(bad16 == 0, "native Z16 depth: %u quads differ from the interpreter", bad16);
    CHECKM(bad24 == 0, "native Z24 depth: %u quads differ from the interpreter", bad24);
    // Blending: unpacked destinations, factors and equations, packed results
    struct Mode {
        PipeBlendFactor s, d;
        PipeBlendEq eq;
    };
    static const Mode kModes[] = {
        {PipeBlendFactor::kSrcAlpha, PipeBlendFactor::kOneMinusSrcAlpha, PipeBlendEq::kAdd},
        {PipeBlendFactor::kOne, PipeBlendFactor::kOne, PipeBlendEq::kAdd},
        {PipeBlendFactor::kDstColor, PipeBlendFactor::kZero, PipeBlendEq::kAdd},
        {PipeBlendFactor::kConstColor, PipeBlendFactor::kOneMinusConstAlpha, PipeBlendEq::kSubtract},
        {PipeBlendFactor::kSrcAlphaSaturate, PipeBlendFactor::kOneMinusDstAlpha, PipeBlendEq::kReverseSubtract},
        {PipeBlendFactor::kSrc1Color, PipeBlendFactor::kOneMinusSrc1Alpha, PipeBlendEq::kAdd},
        {PipeBlendFactor::kOne, PipeBlendFactor::kOne, PipeBlendEq::kMin},
        {PipeBlendFactor::kOne, PipeBlendFactor::kOne, PipeBlendEq::kMax},
    };
    std::vector<float> sb(s8.begin(), s8.begin() + s8.size() / 2);
    std::mt19937 rng(7);
    for (uint32_t i = 0; i < 20000; ++i) sb.push_back(std::uniform_real_distribution<float>(-0.1f, 1.1f)(rng));
    auto bytes = [](uint32_t k) { return uint8_t((k * 2654435761u) >> 13); };
    for (PipeFmt fmt : {PipeFmt::kR8G8B8A8Unorm, PipeFmt::kB8G8R8A8Unorm})
        for (const Mode& m : kModes) {
            if (kExcess) break;
            pipe::Blend b{};
            b.enable = true, b.src_rgb = m.s, b.dst_rgb = m.d, b.eq_rgb = m.eq;
            b.src_a = m.s == PipeBlendFactor::kSrcAlphaSaturate ? PipeBlendFactor::kOne : m.s, b.dst_a = m.d, b.eq_a = m.eq;
            const uint32_t bad = rt_compare(fmt, b, sb, bytes, "blend");
            CHECKM(bad == 0, "native blending of format %u, factors %u %u, equation %u: %u quads differ from the interpreter", unsigned(fmt),
                   unsigned(m.s), unsigned(m.d), unsigned(m.eq), bad);
        }
    const uint32_t bad_interp = kExcess ? 0 : interp_compare();
    CHECKM(bad_interp == 0, "native varying interpolation: %u lanes differ from the interpreter", bad_interp);
}
} // namespace jit_conv
