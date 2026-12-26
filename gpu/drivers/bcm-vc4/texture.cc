// VideoCore IV textures: layout, CPU access and TMU setup words
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/endian.h"
#include "core/util/sw_fmt.h"
#include "core/vec.h"
#include "drivers/bcm-vc4/texture.h"

namespace fb::vc4 {

namespace P = gpu::pipe;
using abi::PipeTexTarget;

namespace {

uint32_t umin(uint32_t a, uint32_t b) { return a < b ? a : b; }

// Texels of the pipe and of the hardware, little endian words both
uint16_t rotate5551(uint16_t v, bool to_tex) {
    return static_cast<uint16_t>(to_tex ? v << 1 | v >> 15 : v >> 1 | v << 15);
}

bool linear(const P::Sampler& s) { return s.min == abi::PipeFilter::kLinear || s.mag == abi::PipeFilter::kLinear; }

// 0 repeat, 1 clamp, 2 mirror, 3 border (reference guide page 42)
uint32_t wrap_of(abi::PipeWrap w, bool filtered) {
    using W = abi::PipeWrap;
    switch (w) {
    case W::kRepeat: return 0;
    case W::kMirroredRepeat: return 2;
    case W::kClampToBorder: return 3;
    case W::kClamp: return filtered ? 3u : 1u;
    default: return 1;
    }
}

uint32_t unorm(float v, uint32_t max) { return v >= 1.0f ? max : v > 0.0f ? static_cast<uint32_t>(v * static_cast<float>(max) + 0.5f) : 0u; }

// The border as the TMU expects it: the texel's components in 8 bits each, their order after Mesa vc4_uniforms.c
// write_texture_border_color
uint32_t border_word(const Format& f, const P::TexBinding& b) {
    float c[4];
    P::fmt_border(b.tex.fmt, b.samp.border, c);
    if (f.zs) return unorm(c[0], 0xffffff) << 8;
    if (f.srgb)
        for (uint32_t i = 0; i < 3; ++i) c[i] = gpu::sw::srgb_encode(c[i]);
    uint32_t w = 0;
    for (uint32_t i = 0; i < 4; ++i) {
        if (f.swizzle[i] > 3) continue;
        uint32_t byte = f.swizzle[i];
        // stored from the most significant bits down as R, G, B, A
        if (f.type == TexType::kRgba4444 || f.type == TexType::kRgba5551) byte = 3 - byte;
        else if (f.type == TexType::kRgb565) byte = 2 - byte;
        w |= unorm(c[i], 255) << (8 * byte);
    }
    return w;
}

} // namespace

bool tex_layout(const P::Texture& t, Layout& l) {
    const Format f = format(t.fmt);
    if (!f.ok() || t.samples > 1 || (f.zs && t.levels > 1 && t.driver_zs)) return false;
    const PipeTexTarget target = P::stored_target(t);
    uint32_t faces = 1;
    switch (target) {
    case PipeTexTarget::k1D: case PipeTexTarget::k2D: case PipeTexTarget::kRect: break;
    case PipeTexTarget::kCube: faces = 6; break;
    default: return false;
    }
    if (t.tiling == kRasterTexels) {
        if (f.cpp != 4 || f.zs || f.type != TexType::kRgba8888 || !t.width || !t.height || t.width > 4096 || t.height > 4096) return false;
        l = {};
        l.level[0] = {0, t.width * 4, t.width, t.height, t.height, Tiling::kRaster};
        l.levels = 1, l.cpp = 4, l.bytes = l.level[0].bytes();
        return true;
    }
    return setup_layout(t.width, target == PipeTexTarget::k1D ? 1 : t.height, t.levels ? t.levels : 1, faces, f.cpp, l);
}

bool tex_copy(const Layout& l, const Format& f, uint8_t* tiled, uint32_t level, uint32_t face, uint32_t x, uint32_t y, uint32_t w,
              uint32_t h, uint8_t* rows, bool to_tex) {
    if (level >= l.levels || face >= l.faces) return false;
    const Level& v = l.level[level];
    if (x > v.w || y > v.h || w > v.w - x || h > v.h - y) return false;
    uint8_t* at = tiled + l.face_stride * face + v.offset;
    if (f.convert == Format::kNone) return copy_rect(v.tiling, at, v.stride, l.cpp, x, y, w, h, rows, w * l.cpp, to_tex), true;
    // One row of microtiles at a time through a buffer
    const uint32_t band = utile_h(l.cpp), src_bytes = f.convert == Format::kZ24S8 ? 4 : 2;
    gpu::Vec<uint8_t> tmp;
    if (!tmp.resize(size_t{w} * band * l.cpp)) return false;
    for (uint32_t done = 0; done < h;) {
        const uint32_t n = umin(band - (y + done) % band, h - done);
        uint8_t* r = rows + size_t{done} * w * src_bytes;
        if (!to_tex) copy_rect(v.tiling, at, v.stride, l.cpp, x, y + done, w, n, tmp.data(), w * l.cpp, false);
        for (uint32_t i = 0; i < w * n; ++i) {
            uint8_t *a = r + size_t{i} * src_bytes, *b = tmp.data() + size_t{i} * l.cpp;
            switch (f.convert) {
            case Format::kRotate5551:
                if (to_tex) abi::wr_le16(b, rotate5551(abi::rd_le16(a), true));
                else abi::wr_le16(a, rotate5551(abi::rd_le16(b), false));
                break;
            case Format::kZ24S8: { // the pipe has the depth in the low bits
                const uint32_t in = abi::rd_le32(to_tex ? a : b);
                if (to_tex) abi::wr_le32(b, in << 8 | in >> 24);
                else abi::wr_le32(a, in >> 8 | in << 24);
                break;
            }
            case Format::kZ16: // the upper 16 bits repeat below, so that 1.0 stays 1.0
                if (to_tex) {
                    const uint32_t z = abi::rd_le16(a);
                    abi::wr_le32(b, z << 16 | (z & 0xff00u));
                } else {
                    const uint32_t z = abi::rd_le32(b) >> 8;
                    abi::wr_le16(a, static_cast<uint16_t>((uint64_t{z} * 0xffffu + 0x7fffffu) / 0xffffffu));
                }
                break;
            case Format::kNone: break;
            }
        }
        if (to_tex) copy_rect(v.tiling, at, v.stride, l.cpp, x, y + done, w, n, tmp.data(), w * l.cpp, true);
        done += n;
    }
    return true;
}

View tex_view(const Layout& l, const P::TexBinding& b) {
    View v;
    const P::Sampler& s = b.samp;
    const uint32_t top = l.levels - 1;
    v.base = umin(b.tex.base_level, top), v.last = umin(b.tex.max_level, top);
    if (v.last < v.base || s.mip == abi::PipeMipFilter::kNone || s.unnormalized || b.tex.target == PipeTexTarget::kRect) v.last = v.base;
    bool limited = false;
    if (v.last > v.base) {
        // a whole largest LOD is a last level, as is any with the nearest one
        if (s.max_lod < static_cast<float>(v.last - v.base)) {
            const float m = s.max_lod > 0.0f ? s.max_lod : 0.0f;
            uint32_t n = static_cast<uint32_t>(m);
            if (s.mip == abi::PipeMipFilter::kNearest) n = static_cast<uint32_t>(m + 0.5f);
            else if (m > static_cast<float>(n)) ++n, limited = true;
            v.last = v.base + umin(n, v.last - v.base);
        }
        limited |= s.min_lod > 0.0f;
    }
    if (v.base) {
        const Level& at = l.level[v.base];
        Layout sub;
        v.rebased = !(at.offset % kPage) && setup_layout(at.w, at.h, v.last - v.base + 1, 1, l.cpp, sub);
        for (uint32_t i = v.base; v.rebased && i <= v.last; ++i) {
            const Level &have = l.level[i], &want = sub.level[i - v.base];
            v.rebased = have.stride == want.stride && have.padded_h == want.padded_h && have.tiling == want.tiling &&
                        at.offset - have.offset == sub.level[0].offset - want.offset;
        }
    }
    if (v.base && !v.rebased) v.lod = v.last == v.base ? TexKey::kFixed : TexKey::kShader;
    if (limited) v.lod = TexKey::kShader;
    return v;
}

TexWords tex_words(const Layout& l, const Format& f, const P::TexBinding& b, const View& v, uint32_t gpu) {
    TexWords t;
    const P::Sampler& s = b.samp;
    if (b.tex.tiling == kRasterTexels) return t.p0 = gpu, t.p1 = l.level[0].stride, t;
    const bool cube = b.tex.target == PipeTexTarget::kCube;
    const Level& top = l.level[v.rebased ? v.base : 0];
    const uint32_t levels = v.rebased ? v.last - v.base : v.last;
    const uint32_t type = static_cast<uint32_t>(f.type);
    t.p0 = (gpu + top.offset) | (cube ? 1u << 9 : 0u) | (type & 15u) << 4 | levels;
    // words of depth and stencil have no filtered values
    const bool lmin = s.min == abi::PipeFilter::kLinear && !f.zs, lmag = s.mag == abi::PipeFilter::kLinear && !f.zs;
    uint32_t minf = lmin ? 0u : 1u;
    if (v.last > v.base || v.lod == TexKey::kFixed) {
        const bool between = s.mip == abi::PipeMipFilter::kLinear && !f.zs && v.lod != TexKey::kFixed;
        minf = (lmin ? 4u : 2u) + (between ? 1u : 0u);
    }
    const bool filtered = linear(s) && !f.zs;
    const uint32_t ws = cube ? 1u : wrap_of(s.wrap[0], filtered), wt = cube ? 1u : wrap_of(s.wrap[1], filtered);
    t.p1 = (type >> 4) << 31 | (top.h & 2047u) << 20 | (top.w & 2047u) << 8 | (lmag ? 0u : 1u) << 7 | minf << 4 | wt << 2 | ws;
    // the word with the bias bit is that of the face stride, a multiple of 4 KiB in bits 29:12 (page 42)
    t.p2 = 1u << 30 | (cube ? l.face_stride : 0u);
    t.border = border_word(f, b);
    return t;
}

void tex_key(const Format& f, const P::TexBinding& b, const View& v, TexKey& k) {
    const P::Sampler& s = b.samp;
    const bool cube = b.tex.target == PipeTexTarget::kCube, filtered = linear(s) && !f.zs;
    using W = abi::PipeWrap;
    k.depth = f.zs, k.srgb = f.srgb, k.rows = b.tex.tiling == kRasterTexels;
    for (uint32_t c = 0; c < 4; ++c) {
        const uint8_t sel = b.tex.swizzle[c];
        k.swizzle[c] = sel <= abi::kPipeSwzA ? f.swizzle[sel] : sel == abi::kPipeSwz1 ? 5 : 4;
    }
    k.compare = f.zs && s.compare != abi::kPipeNone ? static_cast<uint8_t>(s.compare) : 0xff;
    k.lod = v.lod;
    k.lod_bias = s.lod_bias != 0.0f && v.last > v.base;
    if (cube) return;
    k.clamp_s = s.wrap[0] == W::kClamp && filtered, k.clamp_t = s.wrap[1] == W::kClamp && filtered;
    k.mirror_s = s.wrap[0] == W::kMirrorClampToEdge, k.mirror_t = s.wrap[1] == W::kMirrorClampToEdge;
    k.border = wrap_of(s.wrap[0], filtered) == 3 || wrap_of(s.wrap[1], filtered) == 3;
}

uint32_t fmt_caps(abi::PipeFmt fmt) {
    const Format f = format(fmt);
    uint32_t c = attr_words(fmt) ? abi::kFmtCapVertex : 0u;
    if (f.ok() && !f.zs) c |= abi::kFmtCapFilter;
    if (f.zs) c |= abi::kFmtCapRender;
    if (f.target) c |= abi::kFmtCapRender | abi::kFmtCapBlend;
    if (gpu::pipe::fmt_texture_by_caps(fmt) && f.ok()) c |= abi::kFmtCapTexture;
    return c;
}

} // namespace fb::vc4
