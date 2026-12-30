// XGI Volari V3/V3XT/V5/V8 fixed-function 3D: draw_tris, clears, textures, blits via VRAM command queue
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Follows the SiS 315 / Xabre / Volari XG40 command-queue 3D packet stream architecture.

#include "drivers/xgi-volari/volari.h"

namespace fb::volari {

namespace {

bool pow2(uint32_t v) { return v && !(v & (v - 1u)); }

uint32_t color_format(PipeFmt f) {
    if (f == PipeFmt::kB5G6R5Unorm) return sis::kDstRgb565;
    if (f == PipeFmt::kB8G8R8A8Unorm) return sis::kDstArgb8888;
    return 0u;
}

bool depth_format(PipeFmt f) {
    return f == PipeFmt::kZ16Unorm || f == PipeFmt::kZ24UnormS8Uint;
}

uint32_t tex_format(PipeFmt f) {
    switch (f) {
    case PipeFmt::kB5G5R5A1Unorm: return kTexA1R5G5B5;
    case PipeFmt::kB4G4R4A4Unorm: return kTexA4R4G4B4;
    case PipeFmt::kB8G8R8A8Unorm: return kTexA8R8G8B8;
    case PipeFmt::kBc1Unorm: return kTexDxt1;
    case PipeFmt::kBc2Unorm: return kTexDxt3;
    case PipeFmt::kBc3Unorm: return kTexDxt5;
    default: return 0u;
    }
}

uint32_t tex_wrap(abi::PipeWrap w) {
    switch (w) {
    case abi::PipeWrap::kMirroredRepeat: return kWrapMirror;
    case abi::PipeWrap::kClampToEdge: return kWrapClamp;
    case abi::PipeWrap::kClampToBorder: return kWrapBorder;
    default: return kWrapRepeat;
    }
}

uint32_t blend_factor(abi::PipeBlendFactor f) {
    switch (f) {
    case abi::PipeBlendFactor::kZero: return 0u;
    case abi::PipeBlendFactor::kOne: return 1u;
    case abi::PipeBlendFactor::kSrcColor: return 2u;
    case abi::PipeBlendFactor::kOneMinusSrcColor: return 3u;
    case abi::PipeBlendFactor::kSrcAlpha: return 4u;
    case abi::PipeBlendFactor::kOneMinusSrcAlpha: return 5u;
    case abi::PipeBlendFactor::kDstAlpha: return 6u;
    case abi::PipeBlendFactor::kOneMinusDstAlpha: return 7u;
    case abi::PipeBlendFactor::kDstColor: return 8u;
    case abi::PipeBlendFactor::kOneMinusDstColor: return 9u;
    case abi::PipeBlendFactor::kSrcAlphaSaturate: return 10u;
    default: return 1u;
    }
}

uint32_t pack_rgba(const float* c) {
    auto ch = [](float v) { return static_cast<uint32_t>(fm::iround(fm::clamp(v, 0.0f, 1.0f) * 255.0f)); };
    return (ch(c[3]) << 24) | (ch(c[0]) << 16) | (ch(c[1]) << 8) | ch(c[2]);
}

uint32_t pack_color(PipeFmt f, const float* c) {
    if (f != PipeFmt::kB5G6R5Unorm) return pack_rgba(c);
    auto field = [c](uint32_t i, float m) { return static_cast<uint32_t>(fm::iround(fm::clamp(c[i], 0.0f, 1.0f) * m)); };
    return (field(0, 31.0f) << 11) | (field(1, 63.0f) << 5) | field(2, 31.0f);
}

uint32_t color_mask(PipeFmt f, uint32_t m) {
    if (f == PipeFmt::kB5G6R5Unorm)
        return ((m & 1u) ? 0xF800u : 0u) | ((m & 2u) ? 0x07E0u : 0u) | ((m & 4u) ? 0x001Fu : 0u);
    return ((m & 1u) ? 0x00FF0000u : 0u) | ((m & 2u) ? 0x0000FF00u : 0u) |
           ((m & 4u) ? 0x000000FFu : 0u) | ((m & 8u) ? 0xFF000000u : 0u);
}

struct TexLayout {
    PipeFmt fmt;
    uint32_t width, height;
    TexLayout(PipeFmt f, uint32_t w, uint32_t h) : fmt(f), width(w), height(h) {}
    explicit TexLayout(const pipe::Texture& t) : fmt(t.fmt), width(t.width), height(t.height) {}
    static uint32_t dim(uint32_t d, uint32_t l) { return (d >> l) ? (d >> l) : 1u; }
    uint32_t block() const { return pipe::fmt_info(fmt).compressed ? 4u : 1u; }
    uint32_t pitch(uint32_t l) const {
        const uint32_t b = block(), w = (dim(width, l) + b - 1u) / b;
        return fixed::align_to(w * pipe::fmt_info(fmt).bytes, 16u);
    }
    uint32_t rows(uint32_t l) const {
        const uint32_t b = block();
        return (dim(height, l) + b - 1u) / b;
    }
    uint32_t offset(uint32_t level) const {
        uint32_t off = 0u;
        for (uint32_t i = 0; i < level; ++i) off += fixed::align_to(pitch(i) * rows(i), 16u);
        return off;
    }
};

struct Target {
    uint32_t off = 0, pitch = 0;
    PipeFmt fmt = PipeFmt::kNone;
};

bool resolve_target(const FbDev* dev, const pipe::Surface& s, Target& t) {
    t.fmt = s.fmt;
    t.off = static_cast<uint32_t>(s.mem.vram);
    t.pitch = s.pitch;
    if (!s.pitch) {
        const TexLayout l(s.fmt, s.tex_width, s.tex_height);
        t.off += l.offset(s.level);
        t.pitch = l.pitch(s.level);
    }
    const bool ok = s.mem.vram + s.mem.size <= dev->vram_bytes && !(t.off & 15u) && !(t.pitch & 3u) &&
                    t.pitch / 4u <= 0xFFFu && s.width <= kMaxTarget && s.height <= kMaxTarget &&
                    s.samples == 1u && s.layers == 1u && !s.tiling;
    return ok || pipe_decline(*dev, "volari target layout", s.width);
}

bool clip_rect(const pipe::State& st, uint32_t w, uint32_t h, pipe::Rect& out) {
    return fixed::clip_rect(st, w, h, out);
}

bool end_2d(VolariDev& d) {
    if (!d.after_2d) return true;
    if (!q_room(d, 2u * (kEndListCount + kCc8b00Count + 3u))) return false;
    q_end_list(d);
    return true;
}

void cache_clear(VolariDev& d) {
    q_reg(d, kEnable1, d.en1 | kCc8b04);
    q_reg(d, kEnable1, d.en1);
    for (uint32_t i = 0; i < kCc8b00Count; ++i) q_reg(d, kEnable0, d.en0 | kCc8b00);
    q_reg(d, kEnable0, d.en0);
}

constexpr uint32_t kCacheClearDw = 2u * (kCc8b00Count + 3u);
constexpr uint32_t kEndDw = 2u * kEndListCount + kCacheClearDw + 2u;

template <typename Put> bool emit_bursts(VolariDev& d, uint32_t verts, uint32_t vdw, uint32_t prim, Put&& put) {
    const uint32_t per = (kBurstDwords / (3u * vdw)) * 3u;
    for (uint32_t first = 0; first < verts;) {
        const uint32_t n = (verts - first < per) ? (verts - first) : per;
        const uint32_t dw = n * vdw;
        if (!q_room(d, dw + 6u + kEndDw)) return false;
        q_reg(d, kPrim, prim);
        q_even(d);
        q_put(d, kVertexData);
        q_put(d, pkt_len(dw));
        for (uint32_t i = 0; i < n; ++i) put(first + i);
        q_even(d);
        for (uint32_t i = 0; i < kEndListCount; ++i) q_reg(d, kEndList, 2u);
        first += n;
        ++d.bursts;
    }
    cache_clear(d);
    return true;
}

bool volari_pipe_clear(FbDev* self, pipe::State& st, const pipe::Clear& c) {
    VolariDev& d = dev_of(self);
    const bool all = (c.mask & abi::kPipeClearNoMasks) != 0u;
    const pipe::Surface none{};
    const pipe::Surface& color = (st.ncolor && (c.mask & abi::kPipeClearColor)) ? st.color[0] : none;
    pipe::Rect to{};
    if (color.valid() && clip_rect(st, color.width, color.height, to)) {
        Target t{};
        if (!color_format(color.fmt) || !resolve_target(self, color, t)) return false;
        const uint32_t cmask = color_mask(color.fmt, all ? 15u : st.blend[0].color_mask);
        if (cmask == 0xFFFFFFFFu || (color.fmt == PipeFmt::kB5G6R5Unorm && cmask == 0xFFFFu)) {
            const Area a{t.off, t.pitch, to.x, to.y};
            if (!self->hw_fill_area(self, a, to.w, to.h, pipe::fmt_info(color.fmt).bytes, pack_color(color.fmt, c.color)))
                return pipe_decline(*self, "volari clear 2D fill");
        } else if (cmask) {
            if (!end_2d(d) || !q_room(d, 48u + kEndDw)) return false;
            q_reg(d, kEnable0, 0u);
            q_reg(d, kEnable1, kEn1Clear | kEn1CMask);
            q_reg(d, kDstSet, (uint32_t{sis::kRopCopy} << 24) | (color_format(t.fmt) << 16) | (t.pitch / 4u));
            q_reg(d, kDstAddr, t.off >> 1);
            q_reg(d, kDstMask, cmask);
            q_reg(d, kClipY, clip_range(to.y, to.y + to.h - 1u));
            q_reg(d, kClipX, clip_range(to.x, to.x + to.w - 1u));
            q_reg(d, kVtxMask, 0xFu);
            q_reg(d, kVtxSlot0, 0x6210u);
            q_reg(d, kVtx8adc, 0x48u);
            q_reg(d, kVtxStride, 4u << 20);
            d.en0 = 0u;
            d.en1 = kEn1Clear | kEn1CMask;
            const float x0 = static_cast<float>(to.x), x1 = static_cast<float>(to.x + to.w);
            const float y0 = static_cast<float>(to.y), y1 = static_cast<float>(to.y + to.h);
            const float xy[6][2] = {{x1, y0}, {x0, y0}, {x0, y1}, {x1, y0}, {x1, y1}, {x0, y1}};
            const uint32_t argb = pack_rgba(c.color);
            if (!emit_bursts(d, 6u, 4u, kPrimClear, [&](uint32_t i) {
                    q_put(d, fm::bits(xy[i][0]));
                    q_put(d, fm::bits(xy[i][1]));
                    q_put(d, fm::bits(fm::clamp(c.depth, 0.0f, 1.0f)));
                    q_put(d, argb);
                }))
                return false;
        }
    }

    const pipe::Surface& zs = st.zs;
    if (!(c.mask & (abi::kPipeClearDepth | abi::kPipeClearStencil)) || !zs.valid() ||
        !clip_rect(st, zs.width, zs.height, to))
        return true;

    Target zt{};
    if (!depth_format(zs.fmt) || !resolve_target(self, zs, zt)) return false;
    const bool clear_z = (c.mask & abi::kPipeClearDepth) && (all || st.ds.depth_write);
    const bool z24 = (zs.fmt == PipeFmt::kZ24UnormS8Uint);
    const float depth = fm::clamp(c.depth, 0.0f, 1.0f);
    if (!z24) {
        if (!clear_z) return true;
        const Area a{zt.off, zt.pitch, to.x, to.y};
        return self->hw_fill_area(self, a, to.w, to.h, 2u, static_cast<uint32_t>(depth * 65535.0f));
    }
    const uint32_t smask = (c.mask & abi::kPipeClearStencil) ? (all ? 0xFFu : st.ds.front.writemask) : 0u;
    const uint32_t zmask = (clear_z ? 0x00FFFFFFu : 0u) | (smask << 24);
    if (zmask == 0xFFFFFFFFu) {
        const Area a{zt.off, zt.pitch, to.x, to.y};
        return self->hw_fill_area(self, a, to.w, to.h, 4u, (uint32_t{c.stencil} << 24) | z_e7m17(depth));
    }
    return true;
}

bool volari_draw_tris(FbDev* self, const pipe::State& st, const tnl::Batch& b) {
    VolariDev& d = dev_of(self);
    if (!b.verts) return true;

    const pipe::Surface none{};
    const pipe::Surface& color = st.ncolor ? st.color[0] : none;
    const pipe::Surface& zs = st.zs;
    if (!color.valid() && !zs.valid()) return pipe_decline(*self, "volari draw: no target");

    uint32_t wd = kMaxTarget, ht = kMaxTarget;
    if (color.valid()) wd = color.width, ht = color.height;
    if (zs.valid()) {
        if (zs.width < wd) wd = zs.width;
        if (zs.height < ht) ht = zs.height;
    }
    pipe::Rect clip{};
    if (!clip_rect(st, wd, ht, clip)) return true;

    Target ct{}, zt{};
    if (zs.valid()) {
        if (!depth_format(zs.fmt) || !resolve_target(self, zs, zt)) return false;
        ct = zt;
        ct.fmt = (zs.fmt == PipeFmt::kZ16Unorm) ? PipeFmt::kB5G6R5Unorm : PipeFmt::kB8G8R8A8Unorm;
    }
    if (color.valid()) {
        if (!color_format(color.fmt) || !resolve_target(self, color, ct)) return false;
    }

    // Active texture units (up to 2 stages on fixed-function path)
    uint32_t tex_units[kTexStages]{};
    uint32_t ntex = 0u;
    const uint32_t mask_units = tnl::tex_units(st);
    for (uint32_t u = 0; u < abi::kPipeFixedUnits && ntex < kTexStages; ++u) {
        if (!(mask_units & (1u << u))) continue;
        const pipe::TexBinding& tb = st.tex[1][u];
        if (tb.tex.mem.size && tex_format(tb.tex.fmt) && pow2(tb.tex.width) && pow2(tb.tex.height))
            tex_units[ntex++] = u;
    }

    uint32_t en0 = kEn0Base;
    uint32_t en1 = kEn1Base;
    if (ntex) en0 |= kEn0TexA | kEn0TexB | en0_stages(ntex), en1 |= kEn1Texture;
    if (zs.valid() && st.ds.depth_test) en0 |= kEn0ZTest;
    if (zs.valid() && st.ds.depth_write) en0 |= kEn0ZWrite;
    if (zs.valid() && st.ds.stencil) en0 |= kEn0Stencil;
    const bool blend_on = color.valid() && st.blend[0].enable;
    if (blend_on) en0 |= kEn0Blend;
    const pipe::Fixed* ff = st.ff;
    const bool alpha_test = ff && ff->alpha_func != abi::PipeCompare::kAlways;
    if (alpha_test) en0 |= kEn0AlphaTest;
    const bool spec = ff && (ff->fog != abi::PipeFog::kOff || pipe::color_sum(*ff));
    if (ff && ff->fog != abi::PipeFog::kOff) en0 |= kEn0Fog;
    if (ff && pipe::color_sum(*ff)) en1 |= kEn1Specular;

    const uint32_t cmask = color.valid() ? color_mask(color.fmt, st.blend[0].color_mask) : 0u;
    if (cmask != 0xFFFFFFFFu) en1 |= kEn1CMask;

    // Build vertex descriptor
    uint32_t ids[16]{}, nv = 0u;
    ids[nv++] = kVcX;
    ids[nv++] = kVcY;
    ids[nv++] = kVcZ;
    ids[nv++] = kVcRhw;
    ids[nv++] = kVcDiffuse;
    if (spec) ids[nv++] = kVcSpecular;
    for (uint32_t s = 0; s < ntex; ++s) {
        ids[nv++] = kVcS0 + 2u * s;
        ids[nv++] = kVcT0 + 2u * s;
    }
    uint32_t slot[2]{};
    for (uint32_t i = 0; i < nv; ++i) slot[i / 8u] |= ids[i] << (4u * (i % 8u));

    if (!end_2d(d) || !q_room(d, 128u + kCacheClearDw)) return false;

    q_reg(d, kEnable0, en0);
    q_reg(d, kEnable1, en1);
    q_reg(d, kDstSet, (uint32_t{sis::kRopCopy} << 24) | (color_format(ct.fmt) << 16) | (ct.pitch / 4u));
    q_reg(d, kDstAddr, ct.off >> 1);
    q_reg(d, kDstMask, cmask);
    if (zs.valid()) {
        const uint32_t zf = st.ds.depth_test ? sis::compare_code(static_cast<uint32_t>(st.ds.depth_func)) : 3u;
        const uint32_t zcode = (zs.fmt == PipeFmt::kZ24UnormS8Uint) ? kZFmtZ24S8 : kZFmtZ16;
        q_reg(d, kZSet, kZSetBase | (zcode << 20) | (zf << 16) | (zt.pitch / 4u));
        q_reg(d, kZAddr, zt.off >> 2);
        q_reg(d, kZMask, 0xFFFFFFFFu);
    } else {
        q_reg(d, kZSet, kZSetBase);
    }
    if (blend_on) {
        const uint32_t sf = blend_factor(st.blend[0].src_rgb);
        const uint32_t df = blend_factor(st.blend[0].dst_rgb);
        q_reg(d, kBlend, (1u << 20) | (sf << 16) | df);
        q_reg(d, kBlendColor, pack_rgba(st.blend_color));
    } else {
        q_reg(d, kBlend, 0x00100000u);
    }
    if (alpha_test) {
        const uint32_t af = sis::compare_code(static_cast<uint32_t>(ff->alpha_func));
        const uint32_t ref = static_cast<uint32_t>(fm::iround(fm::clamp(ff->alpha_ref, 0.0f, 1.0f) * 255.0f));
        q_reg(d, kAlpha, (af << 24) | (ref << 16));
    }
    q_reg(d, kClipY, clip_range(clip.y, clip.y + clip.h - 1u));
    q_reg(d, kClipX, clip_range(clip.x, clip.x + clip.w - 1u));

    // Texture stage state & combiner (modulate texture * previous/primary)
    for (uint32_t s = 0; s < ntex; ++s) {
        const pipe::TexBinding& tb = st.tex[1][tex_units[s]];
        const TexLayout tl(tb.tex);
        const uint32_t base = tex_stage(s);
        const uint32_t wrap = tex_wrap(tb.samp.wrap[0]) | (tex_wrap(tb.samp.wrap[1]) << 1);
        q_reg(d, base + kTexCtl, (tex_format(tb.tex.fmt) << 24) | (wrap << 16) | (ntex > 1u ? (s ? 0u : 1u) : 4u));
        uint32_t filt = 0u;
        if (tnl::min_filter(tb.samp) == abi::PipeFilter::kLinear) filt |= kFiltMinLin;
        if (tb.samp.mag == abi::PipeFilter::kLinear) filt |= kFiltMagLin;
        q_reg(d, base + kTexFilter, filt);
        q_reg(d, base + kTexSize, (tb.tex.width << 12) | tb.tex.height);
        q_reg(d, base + kTex0c, 0x80808080u);
        q_reg(d, base + kTex10, 0u);
        q_reg(d, base + kTexBorder, pack_rgba(tb.samp.border));
        const uint32_t lvls = tb.tex.levels < kTexLevels ? tb.tex.levels : kTexLevels;
        for (uint32_t l = 0; l < lvls; ++l) q_reg(d, base + tex_level(l), static_cast<uint32_t>(tb.tex.mem.vram) + tl.offset(l));
        for (uint32_t l = 0; l < lvls; l += 2u) {
            const uint32_t p0 = tex_pitch_code(tl.pitch(l));
            const uint32_t p1 = (l + 1u < lvls) ? tex_pitch_code(tl.pitch(l + 1u)) : 0u;
            q_reg(d, base + tex_pitch(l), (p0 << 16) | p1);
        }
        const uint32_t prev = s ? kCsPrevious : kCsPrimary;
        q_reg(d, comb_color(s), comb_cword(carg(kCsTex0 + s, 0), kCZero, carg(prev, 0), kCZero, false, 0, false));
        q_reg(d, comb_alpha(s), comb_aword(aarg(kCsTex0 + s, false), kAZero, aarg(prev, false), kAZero, false, 0));
    }

    q_reg(d, kVtxMask, (1u << nv) - 1u);
    q_reg(d, kVtxSlot0, slot[0]);
    q_reg(d, kVtxSlot1, slot[1]);
    q_reg(d, kVtx8adc, 0u);
    q_reg(d, kVtxStride, nv << 20);
    d.en0 = en0;
    d.en1 = en1;
    cache_clear(d);

    const bool ok = emit_bursts(d, b.verts, nv, kPrimTris, [&](uint32_t i) {
        const tnl::Vertex& v = b.vertex(i);
        q_put(d, fm::bits(v.x - 0.5f));
        q_put(d, fm::bits(v.y - 0.5f));
        q_put(d, fm::bits(v.z));
        q_put(d, fm::bits(v.rhw));
        q_put(d, v.argb);
        if (spec) q_put(d, v.spec);
        for (uint32_t s = 0; s < ntex; ++s) {
            const float* tc = b.tex(i, tex_units[s]);
            q_put(d, fm::bits(tc[0] / tc[3]));
            q_put(d, fm::bits(tc[1] / tc[3]));
        }
    });
    if (!ok) return pipe_decline(*self, "volari draw: command queue stalled");
    d.triangles += b.verts / 3u;
    return true;
}

uint64_t volari_tex_size(FbDev*, const pipe::Texture& t) {
    const bool flat = (t.target == PipeTexTarget::k2D || t.target == PipeTexTarget::k1D) &&
                      t.depth == 1u && t.samples == 1u;
    if (!flat || !t.width || !t.height || t.width > kMaxTex || t.height > kMaxTex || t.levels > kTexLevels)
        return 0u;
    if (depth_format(t.fmt)) return t.levels == 1u ? uint64_t{TexLayout(t).offset(1u)} : 0u;
    if (!tex_format(t.fmt) || ((!pow2(t.width) || !pow2(t.height)) && t.levels > 1u)) return 0u;
    return TexLayout(t).offset(t.levels);
}

uint64_t volari_zs_size(FbDev*, PipeFmt fmt, uint32_t, uint32_t h, uint32_t pitch) {
    return fmt == PipeFmt::kZ24UnormS8Uint && !(pitch & 15u) ? uint64_t{pitch} * h : 0u;
}

void vram_bytes(VolariDev& d, uint64_t at, uint8_t* data, uint32_t n, bool write) {
    while (n) {
        const uint32_t k = static_cast<uint32_t>(at & 3u);
        const uint32_t part = (n < 4u - k) ? n : (4u - k);
        volatile uint32_t& word = d.base.pixels[at >> 2];
        uint8_t b[4]{};
        if (!write || part < 4u) abi::wr_le32(b, word);
        __builtin_memcpy(write ? b + k : data, write ? data : b + k, part);
        if (write) word = abi::rd_le32(b);
        at += part;
        data += part;
        n -= part;
    }
}

bool tex_rows(VolariDev& d, const pipe::Texture& t, uint32_t level, uint32_t x, uint32_t y,
              uint32_t w, uint32_t h, uint8_t* data, bool write) {
    const TexLayout l(t);
    const uint32_t block = l.block(), cpp = pipe::fmt_info(t.fmt).bytes;
    const uint32_t pitch = t.driver_zs ? (t.pitch ? t.pitch : t.width * cpp) : l.pitch(level);
    const uint32_t row = ((w + block - 1u) / block) * cpp;
    const uint32_t rows = (h + block - 1u) / block;
    const uint64_t base = t.mem.vram + (t.driver_zs ? 0u : l.offset(level));
    if (level >= t.levels || base + uint64_t{pitch} * ((y + h + block - 1u) / block) > d.base.vram_bytes)
        return false;
    x /= block;
    y /= block;
    if (!q_wait_idle(d)) return false;
    for (uint32_t j = 0; j < rows; ++j, data += row) {
        vram_bytes(d, base + uint64_t{y + j} * pitch + x * cpp, data, row, write);
    }
    mb();
    return true;
}

bool volari_tex_write(FbDev* self, const pipe::Texture& t, uint32_t level, uint32_t layer,
                      uint32_t x, uint32_t y, uint32_t w, uint32_t h, const void* data) {
    return !layer && tex_rows(dev_of(self), t, level, x, y, w, h,
                              const_cast<uint8_t*>(static_cast<const uint8_t*>(data)), true);
}

bool volari_tex_read(FbDev* self, const pipe::Texture& t, uint32_t level, uint32_t layer,
                     uint32_t x, uint32_t y, uint32_t w, uint32_t h, void* data) {
    return !layer && tex_rows(dev_of(self), t, level, x, y, w, h, static_cast<uint8_t*>(data), false);
}

bool volari_blit(FbDev* self, const pipe::Surface& ds, const pipe::Rect& dr,
                 const pipe::Surface& ss, const pipe::Rect& sr, abi::PipeFilter, bool mx, bool my) {
    Target dt{}, st{};
    if (mx || my || ds.fmt != ss.fmt || dr.w != sr.w || dr.h != sr.h || ds.driver_zs || ss.driver_zs ||
        pipe::fmt_info(ds.fmt).compressed)
        return pipe_decline(*self, "volari blit: unsupported");
    if (!resolve_target(self, ds, dt) || !resolve_target(self, ss, st)) return false;
    const Area to{dt.off, dt.pitch, dr.x, dr.y}, from{st.off, st.pitch, sr.x, sr.y};
    return self->hw_copy_area(self, to, from, sr.w, sr.h, pipe::fmt_info(ds.fmt).bytes);
}

void volari_caps(FbDev*, abi::PipeCaps& c) {
    auto bit = [](auto e) { return 1u << static_cast<uint32_t>(e); };
    c.level = static_cast<uint32_t>(abi::PipeLevel::kFixed);
    c.features = abi::kPipeFeatHw | abi::kPipeFeatTexCompressed;
    c.max_tex_size = kMaxTex;
    c.max_fs_units = kTexStages;
    c.max_targets = 1u;
    c.max_attribs = pipe::kMaxAttribs;
    c.max_point_size = c.max_line_width = fm::bits(pipe::kMaxLineWidth);
    c.env_ops = 0xFFu;
    c.blend_src = 0x3FFu | bit(abi::PipeBlendFactor::kSrcAlphaSaturate);
    c.blend_dst = 0x3FFu;
    c.blend_eqs = bit(abi::PipeBlendEq::kAdd);
    c.stencil_ops = 0xFFu;
    c.tex_wraps = bit(abi::PipeWrap::kRepeat) | bit(abi::PipeWrap::kMirroredRepeat) |
                  bit(abi::PipeWrap::kClampToEdge) | bit(abi::PipeWrap::kClampToBorder);
    c.fixed_flags = abi::kPipeFixedColorMask;
}

uint32_t volari_fmt_caps(FbDev*, PipeFmt f) {
    uint32_t c = pipe::fmt_is_vertex(f) ? abi::kFmtCapVertex : 0u;
    if (tex_format(f)) c |= abi::kFmtCapFilter;
    if (color_format(f)) c |= abi::kFmtCapRender | abi::kFmtCapBlend;
    return depth_format(f) ? (c | abi::kFmtCapRender) : c;
}

} // namespace

void volari_init_pipe(FbDev& b) {
    b.pipe_caps = volari_caps;
    b.pipe_fmt_caps = volari_fmt_caps;
    b.pipe_tex_size = volari_tex_size;
    b.pipe_tex_write = volari_tex_write;
    b.pipe_tex_read = volari_tex_read;
    b.pipe_zs_size = volari_zs_size;
    b.pipe_clear = volari_pipe_clear;
    b.pipe_blit = volari_blit;
    b.draw_tris = volari_draw_tris;
    b.hw_stencil = true;
}

} // namespace fb::volari
