// Intel surface shadows: Y-tiled colour, depth and stencil buffers, Intel 2D mip layout copies of linear textures
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// For surfaces gpu-srv keeps in its tightly packed linear layout: everything where HwCaps::native_layout is not set, else
// colour buffers and textures without a native layout.
// The 3D pipeline needs Y-tiled depth and separate stencil buffers, and mipmapped, arrayed, cube and 3D textures in the Intel 2D
// layout, so the driver keeps shadow copies, converted by RCS texel copy draws (rect_copies):
//  - texture shadows are only read by the GPU: a write to the source marks them stale, and they are
//    refreshed before the next draw samples them;
//  - depth and stencil shadows are written by draws and clears: the linear texels are then stale and are
//    written back before anything else reads or writes the source (CPU, software pipe, sampling, copies);
//  - colour targets draw several times faster into Y tiles. With HwCaps::color_shadows a full clear starts a tiled shadow, so
//    blits, sampling and pixel reads use it directly. Mailbox back buffers can start with an upload instead, preserving
//    pixels on a partial draw. A display resolve keeps their tiles valid until a write to the linear surface.
// UNVERIFIED: shadow level / slice render targets assume linear surfaces accept any 64-byte aligned base address.

#include "render.h"
#include "core/mem.h"
#include "core/util/sw_fmt.h"

namespace fb::INTEL_NS {

namespace {

namespace P = gpu::pipe;

bool overlaps(const P::Mem& a, const P::Mem& b) { return a.vram < b.vram + b.size && b.vram < a.vram + a.size; }

uint32_t align(uint32_t v, uint32_t a) { return (v + a - 1) / a * a; }

uint64_t pool_va(const Device& d, uint64_t vram) { return pool_gtt(d) + vram; }

} // namespace

bool aspect(P::PipeFmt f, ShadowKind kind, Aspect& o) {
    constexpr uint32_t kRgba8Uint = 203;
    o = Aspect{};
    if (kind == ShadowKind::kColor) {
        o.bytes = P::fmt_info(f).bytes, o.view = o.linear = fmt_uint_alias(o.bytes);
        return o.view != kNoSurfaceFormat;
    }
    if (kind == ShadowKind::kStencil) {
        if (!P::fmt_has_stencil(f)) return false;
        o.bytes = 1, o.view = fmt_uint_alias(1), o.linear = kRgba8Uint, o.mask = 0x8, o.channel = 3;
        if (f == P::PipeFmt::kZ32FloatS8X24Uint) o.linear = fmt_uint_alias(8), o.mask = 0x2, o.channel = 1;
        return true;
    }
    switch (f) {
    case P::PipeFmt::kZ16Unorm: o.hw = 5, o.bytes = 2, o.view = o.linear = fmt_uint_alias(2); return true; // D16_UNORM
    case P::PipeFmt::kZ32Float: o.hw = 1, o.bytes = 4, o.view = o.linear = fmt_uint_alias(4); return true; // D32_FLOAT
    case P::PipeFmt::kZ32FloatS8X24Uint: // D32_FLOAT
        o.hw = 1, o.bytes = 4, o.view = fmt_uint_alias(4), o.linear = fmt_uint_alias(8), o.mask = 0x1;
        return true;
    case P::PipeFmt::kZ24UnormS8Uint: // D24_UNORM_X8_UINT
        o.hw = 3, o.bytes = 4, o.view = o.linear = kRgba8Uint, o.mask = 0x7;
        return true;
    default: return false;
    }
}

// One buffer for depth and stencil holds the linear texels as they are, for either kind.
bool target_aspect(P::PipeFmt f, ShadowKind kind, bool combined, Aspect& o) {
    if (!aspect(f, kind, o)) return false;
    if (!combined || kind == ShadowKind::kColor || !P::fmt_has_stencil(f)) return true;
    const bool wide = f == P::PipeFmt::kZ32FloatS8X24Uint;
    if (!aspect(f, ShadowKind::kDepth, o)) return false;
    o.hw = wide ? 0 : 2, o.mask = 0xf; // D32_FLOAT_S8X24_UINT, D24_UNORM_S8_UINT
    if (wide) o.bytes = 8, o.view = o.linear;
    return true;
}

namespace {

void shadow_free(Device& d, Shadow* s) {
    if (!s) return;
    if (s->scanout) return void(s->detached = true);
    if (s->mem) mem_free(d, s->mem);
    gpu::destroy(s);
}

// The GPU must be done with it.
void forget(Device& d, size_t k) {
    Render& r = *d.r3d;
    shadow_free(d, r.shadows[k]);
    r.shadows[k] = r.shadows.back();
    r.shadows.pop();
}

HwSurf linear_view(const Device& d, const Shadow& s, const Aspect& a, uint32_t layer) {
    HwSurf h;
    h.addr = pool_va(d, s.src.vram) + layer * s.layer_stride, h.format = a.linear, h.integer = true;
    h.width = s.width, h.height = s.height, h.pitch = s.src_pitch;
    return h;
}

HwSurf tiled_view(const Shadow& s, const Aspect& a) {
    HwSurf h;
    h.addr = s.mem.gtt, h.format = a.view, h.integer = true, h.tiled_y = !s.linear, h.w_tiled = s.w_tiled;
    h.width = s.width, h.height = s.height, h.pitch = s.pitch;
    if (s.layers > 1) h.depth = s.layers, h.qpitch = s.qpitch, h.mip_rows = s.kind != ShadowKind::kColor;
    return h;
}

// All layers of a target between its linear texels, of which a shadow has some channels, and the Y tiles
bool copy_target(Device& d, const Shadow& s, bool upload) {
    Aspect a;
    if (!target_aspect(s.fmt, s.kind, hw_caps(d).zs_combined, a)) return false;
    bool blt = s.kind == ShadowKind::kColor && d.blt_tiled && !s.linear;
    const HwSurf all = tiled_view(s, a);
    gpu::Vec<CopyRect> list;
    for (uint32_t l = 0; l < s.layers; ++l) {
        const HwSurf linear = linear_view(d, s, a, l), tiled = layer_of(all, l);
        const BltSurf bl{linear.addr, linear.pitch}, bt{tiled.addr, tiled.pitch, true};
        if (blt && (blt = blt_copy(d, a.bytes, upload ? bt : bl, 0, 0, upload ? bl : bt, 0, 0, s.width, s.height))) continue;
        CopyRect c;
        c.dst = upload ? tiled : linear, c.src = upload ? linear : tiled;
        if (upload) c.src.swizzle[0] = static_cast<uint8_t>(4 + a.channel); // SCS_RED ..
        else if (a.channel) c.src.swizzle[a.channel] = 4;
        c.w = s.width, c.h = s.height;
        if (!upload) c.mask = a.mask;
        if (!list.push(c)) return false;
    }
    d.r3d->shadow_bytes += uint64_t{s.width} * s.height * s.layers * a.bytes;
    return list.empty() || rect_copies(d, list.data(), static_cast<uint32_t>(list.size()));
}

// Y-tiled shadow -> its channels of the linear texels.
bool resolve(Device& d, Shadow& s, bool scanout = false) {
    if (s.src_valid) return true;
    if (!copy_target(d, s, false)) return false;
    s.src_valid = true;
    if (s.kind == ShadowKind::kColor && s.layers == 1 && !scanout) s.shadow_valid = false;
    for (Shadow* t : d.r3d->shadows)
        if ((t->kind == ShadowKind::kTexture || t->kind == ShadowKind::kColor || t->kind == s.kind) && t != &s && t->src_valid &&
            overlaps(t->src, s.src))
            t->shadow_valid = false;
    return true;
}

bool upload_target(Device& d, Shadow& s) { return s.shadow_valid = copy_target(d, s, true); }

// Linear texture levels / layers -> Intel layout.
bool upload_tex(Device& d, Shadow& s, const P::Texture& t) {
    const TexLayout y = tex_layout(d, t);
    const P::FmtInfo& fi = P::fmt_info(t.fmt);
    const uint32_t bw = fi.compressed ? 4 : 1; // pixels per element and side
    const uint32_t uf = fmt_uint_alias(fi.bytes);
    gpu::Vec<CopyRect> list;
    for (uint32_t l = 0; l < t.levels; ++l) {
        const uint32_t w = (minify(t.width, l) + bw - 1) / bw, h = (minify(t.height, l) + bw - 1) / bw;
        const uint32_t n = t.target == abi::PipeTexTarget::k3D ? minify(t.depth, l) : layer_count(t);
        for (uint32_t z = 0; z < n; ++z) {
            CopyRect c;
            c.src.addr = pool_va(d, t.mem.vram + P::linear_offset(t, l, z));
            c.src.format = uf, c.src.integer = true, c.src.width = w, c.src.height = h, c.src.pitch = w * fi.bytes;
            const TexImage at = tex_image(d, t, y, l, z);
            c.dst = c.src;
            c.dst.addr = s.mem.gtt + at.offset, c.dst.pitch = at.pitch;
            c.w = w, c.h = h;
            d.r3d->shadow_bytes += uint64_t{w} * h * fi.bytes;
            if (!list.push(c)) return false;
        }
    }
    if (!rect_copies(d, list.data(), static_cast<uint32_t>(list.size()))) return false;
    s.shadow_valid = true;
    return true;
}

// Releases the least recently used shadow the current draw does not use; false when there is none.
bool evict(Device& d, bool pooled = false) {
    Render& r = *d.r3d;
    size_t victim = r.shadows.size();
    for (size_t k = 0; k < r.shadows.size(); ++k)
        if (!r.shadows[k]->scanout && r.shadows[k]->last_use != r.serial && (!pooled || r.shadows[k]->mem.pooled) &&
            (victim == r.shadows.size() || r.shadows[k]->last_use < r.shadows[victim]->last_use))
            victim = k;
    if (victim == r.shadows.size() || !resolve(d, *r.shadows[victim])) return false;
    (void)gpu_idle(d);
    forget(d, victim);
    return true;
}

Mem pool_alloc(Device& d, uint64_t bytes) {
    Mem m;
    uint64_t off = 0;
    bytes = (bytes + kPage - 1) & ~uint64_t{kPage - 1};
    if (!fbdev(d).vram_take || !fbdev(d).vram_take(&fbdev(d), bytes, bytes >= kBigPage ? kBigPage : kPage, off)) return m;
    return pool_mem(d, off, bytes);
}

Shadow* create(Device& d, const P::Mem& src, uint64_t bytes, bool stencil = false, uint32_t alignment = 0) {
    Render& r = *d.r3d;
    Mem m;
    uint64_t off;
    FbDev& fb = fbdev(d);
    if (alignment && fb.vram_take && fb.vram_take(&fb, bytes, alignment, off)) m = pool_mem(d, off, bytes);
    else m = driver_alloc(d, bytes);
    if (!m) return nullptr;
    auto* s = gpu::make<Shadow>();
    if (!s || !r.shadows.push(s)) {
        mem_free(d, m);
        gpu::destroy(s);
        return nullptr;
    }
    s->src = src, s->mem = m;
    ++(stencil ? r.stencil_copies : r.shadows_made);
    return s;
}

Shadow* find(Device& d, uint64_t vram, ShadowKind kind) {
    for (Shadow* s : d.r3d->shadows)
        if (s->src.vram == vram && s->kind == kind) return s;
    return nullptr;
}

void drop(Device& d, Shadow* s) {
    Render& r = *d.r3d;
    for (size_t k = 0; k < r.shadows.size(); ++k)
        if (r.shadows[k] == s) return (void)gpu_idle(d), forget(d, k);
}

// Writes the shadows overlapping m back into linear memory.
bool resolve_range(Device& d, const P::Mem& m, const Shadow* except = nullptr, bool scanout = false) {
    for (Shadow* s : d.r3d->shadows)
        if (s != except && !s->src_valid && overlaps(s->src, m) && !resolve(d, *s, scanout)) return false;
    return true;
}

// The same for one kind: other surfaces may hold some of the layers of m
bool resolve_kind(Device& d, const P::Mem& m, ShadowKind kind, const Shadow* except) {
    for (Shadow* s : d.r3d->shadows)
        if (s != except && s->kind == kind && !s->src_valid && overlaps(s->src, m) && !resolve(d, *s)) return false;
    return true;
}

// Is s the shadow of z?
bool same_target(const Shadow& s, const P::Surface& z) {
    return s.width == z.width && s.height == z.height && s.src_pitch == z.pitch && s.layers == z.layers &&
           (z.layers == 1 || s.layer_stride == z.layer_stride);
}

// A Y tile has 128 bytes x 32 rows (isl_tiled_memcpy.c). A W tile has 64 bytes x 64 rows, of which the pitch counts two.
Shadow* create_tiled(Device& d, const P::Surface& z, ShadowKind kind, uint32_t bytes) {
    const bool w = kStencilW && kind == ShadowKind::kStencil;
    const uint32_t pitch = w ? align(z.width, 64) * 2 : align(z.width * bytes, 128), rows = target_rows(d, kind, z.height);
    const uint32_t all = z.layers > 1 ? rows * z.layers : z.height;
    const FbDev& fb = fbdev(d);
    const bool screen = kind == ShadowKind::kColor && z.layers == 1 && bytes == 4 && z.width == fb.width &&
                        z.height == fb.height && z.pitch == fb.pitch && z.mem.vram;
    Shadow* s = create(d, z.mem, uint64_t{pitch} * (w ? align(all, 64) / 2 : align(all, 32)), false,
                       screen ? fb.scanout_y_align : 0);
    if (!s) return nullptr;
    s->fmt = z.fmt, s->width = z.width, s->height = z.height, s->src_pitch = z.pitch;
    s->pitch = pitch, s->kind = kind, s->w_tiled = w;
    s->linear = kind == ShadowKind::kColor && bytes > hw_caps(d).max_tiled_bytes;
    s->layers = z.layers, s->layer_stride = z.layer_stride, s->qpitch = rows;
    return s;
}

// Small targets gain nothing, and the display shows linear texels as they are drawn.
bool worth_tiling(const Device& d, const P::Surface& s) {
    constexpr uint64_t kMinTexels = 128 * 128;
    return uint64_t{s.width} * s.height >= kMinTexels && s.width <= hw_caps(d).max_dim && s.height <= hw_caps(d).max_dim &&
           !overlaps(s.mem, P::Mem{d.shown, fbdev(d).fb_bytes});
}

// The colour shadow that holds the current texels of a surface at vram with this geometry
Shadow* current_color(Device& d, uint64_t vram, uint32_t pitch, uint32_t bytes) {
    Shadow* s = find(d, vram, ShadowKind::kColor);
    return s && s->shadow_valid && s->src_pitch == pitch && P::fmt_info(s->fmt).bytes == bytes ? s : nullptr;
}

bool needs_shadow(const P::Texture& t) {
    return t.levels > 1 || layer_count(t) > 1 || t.target == abi::PipeTexTarget::k3D ||
           t.target == abi::PipeTexTarget::kCube || t.target == abi::PipeTexTarget::kCubeArray ||
           t.target == abi::PipeTexTarget::k2DArray || t.target == abi::PipeTexTarget::k1DArray;
}

} // namespace

// PipeTexture swizzle selector -> RENDER_SURFACE_STATE shader channel select (SCS_ZERO 0, ONE 1, RED 4 ..)
uint8_t channel_select(uint8_t sel) { return sel < 4 ? static_cast<uint8_t>(4 + sel) : sel == abi::kPipeSwz0 ? 0 : 1; }

bool vram_reclaim(Device& d) {
    ++d.r3d->serial;
    return evict(d, true);
}

// Mapped memory of the driver's own or from the pool; surface copies make room when both are full.
Mem driver_alloc(Device& d, uint64_t bytes, bool cpu_visible) {
    for (;;) {
        if (Mem m = mem_alloc(d, bytes, cpu_visible)) return m;
        if (Mem m = pool_alloc(d, bytes)) return m;
        if (!evict(d)) {
            if (Mem m = hw_caps(d).system_copies ? sys_alloc(d, bytes) : Mem{}) return m;
            d.log("render: no memory left, bytes ", bytes);
            return Mem{};
        }
    }
}

bool has_stencil(const P::Surface& zs) { return P::fmt_has_stencil(zs.fmt); }

bool depth_supported(Device& d, const P::Surface& zs) {
    Aspect a;
    if (!d.r3d) return no(d, "no render engine");
    if (!aspect(zs.fmt, ShadowKind::kDepth, a)) return no(d, "depth target format", pipe_ev(zs.fmt));
    return ((zs.pitch || zs.samples > 1 || is_native(zs)) && zs.width && zs.height && zs.width <= hw_caps(d).max_dim && zs.height <= hw_caps(d).max_dim) ||
           no(d, "depth target pitch or size");
}

bool tex_supported(Device& d, const P::Texture& t) {
    if (fmt_tex(t.fmt) == kNoSurfaceFormat) return no(d, "texture format", pipe_ev(t.fmt));
    if (t.stencil && (!hw_caps(d).stencil_views || !P::fmt_has_stencil(t.fmt))) return no(d, "stencil view", pipe_ev(t.fmt));
    if (t.target == abi::PipeTexTarget::kBuffer) { // RGB32 starts at any component: sampler reads need no aligned base
        const P::FmtInfo& i = P::fmt_info(t.fmt);
        return (t.width && t.width <= kMaxTexelBuffer && !i.compressed && !(t.mem.vram % (P::fmt_is_texture(t.fmt) ? i.bytes : i.bytes / i.comps))) ||
               no(d, "buffer texture range", t.width);
    }
    if (!P::fmt_is_texture(t.fmt)) return no(d, "format of buffers only", pipe_ev(t.fmt));
    if (!t.width || !t.height || t.width > hw_caps(d).max_dim || t.height > hw_caps(d).max_dim) return no(d, "texture size");
    if (is_1d(t) && (P::fmt_info(t.fmt).compressed || t.height != 1)) return no(d, "compressed or tall 1D texture", pipe_ev(t.fmt));
    if ((t.target == abi::PipeTexTarget::kCube || t.target == abi::PipeTexTarget::kCubeArray) && P::view_layers(t) % 6)
        return no(d, "cube map view layers", P::view_layers(t));
    return t.levels <= 15 || no(d, "texture levels", t.levels);
}

bool zs_target(Device& d, const P::Surface& zs, ShadowKind kind, bool write, bool discard, HwSurf& out) {
    Render& r = *d.r3d;
    Aspect a;
    const bool ms = zs.samples > 1;
    if (ms || is_native(zs))
        return (kind != ShadowKind::kDepth || hiz_access(d, native_texture(zs), ms ? 0 : zs.level, 1, zs.layer, zs.layers, write, discard)) &&
               (ms ? ms_target(d, zs, kind, out) : native_surface(d, zs, kind, out));
    if (!target_aspect(zs.fmt, kind, hw_caps(d).zs_combined, a)) return false;
    if (hw_caps(d).zs_combined) kind = ShadowKind::kDepth;
    Shadow* s = find(d, zs.mem.vram, kind);
    if (s && (s->fmt != zs.fmt || !same_target(*s, zs))) {
        if (!resolve(d, *s)) return false;
        drop(d, s);
        s = nullptr;
    }
    if (!resolve_kind(d, zs.mem, kind, s)) return false;
    if (!s) {
        s = create_tiled(d, zs, kind, a.bytes);
        if (!s) return false;
    }
    s->last_use = r.serial;
    if (discard) s->shadow_valid = true;
    if (!s->shadow_valid && !upload_target(d, *s)) return false;
    if (write) {
        s->src_valid = false;
        for (Shadow* t : r.shadows)
            if (t != s && t->kind == kind && overlaps(t->src, zs.mem)) t->shadow_valid = false;
    }
    out = tiled_view(*s, a);
    out.format = a.hw, out.integer = false;
    return true;
}

HwSurf rt_surf(const Device& d, const P::Surface& s) {
    HwSurf h;
    const P::FmtInfo& fi = P::fmt_info(s.fmt);
    h.addr = pool_va(d, s.mem.vram), h.format = fmt_tex(s.fmt), h.width = s.width, h.height = s.height;
    h.pitch = s.pitch, h.integer = fi.kind == P::kUint || fi.kind == P::kSint;
    return h;
}

Shadow* tiled_newer(Device& d, uint64_t vram, uint32_t pitch, uint32_t bytes) {
    Shadow* s = d.blt_tiled && d.bcs->ok ? current_color(d, vram, pitch, bytes) : nullptr;
    return s && !s->src_valid && !s->linear ? s : nullptr;
}

bool color_source(Device& d, const P::Surface& s, HwSurf& out) {
    if (is_native(s)) return native_source(d, s, out);
    out = rt_surf(d, s);
    Shadow* t = current_color(d, s.mem.vram, s.pitch, P::fmt_info(s.fmt).bytes);
    if (!t || s.width > t->width || s.height > t->height) return before_gpu_read(d, s.mem);
    t->last_use = d.r3d->serial;
    out.addr = t->mem.gtt, out.pitch = t->pitch, out.tiled_y = !t->linear;
    return true;
}

bool color_target(Device& d, const P::Surface& s, bool discard, HwSurf& out) {
    if (s.samples > 1) return ms_target(d, s, ShadowKind::kColor, out);
    if (is_native(s)) return native_surface(d, s, ShadowKind::kColor, out);
    const uint32_t bytes = P::fmt_info(s.fmt).bytes;
    Shadow* t = find(d, s.mem.vram, ShadowKind::kColor);
    const bool fits = t && same_target(*t, s) && P::fmt_info(t->fmt).bytes == bytes;
    const bool layered = s.layers > 1; // the surface state needs aligned rows between layers: always in Y tiles
    const HwCaps& hw = hw_caps(d);
    const bool back = fbdev(d).scanout_mailbox && s.width == fbdev(d).width && s.height == fbdev(d).height &&
                      s.pitch == fbdev(d).pitch && s.mem.vram != 0;
    const bool tiled = (layered || (hw.color_shadows && bytes <= hw.max_tiled_bytes && worth_tiling(d, s))) &&
                       fmt_uint_alias(bytes) != kNoSurfaceFormat && (layered || back || discard || (fits && t->shadow_valid));
    if (layered && !tiled) return false;
    out = rt_surf(d, s);
    if (!resolve_range(d, s.mem, tiled && fits ? t : nullptr)) return false;
    if (!tiled) return true;
    if (!fits) {
        if (t) drop(d, t);
        if (!(t = create_tiled(d, s, ShadowKind::kColor, bytes))) return !layered; // no memory: linear
    }
    if (!discard && !t->shadow_valid && !upload_target(d, *t)) return false;
    t->last_use = d.r3d->serial;
    t->shadow_valid = true, t->src_valid = false, t->small_reads = 0;
    out.addr = t->mem.gtt, out.pitch = t->pitch, out.tiled_y = !t->linear;
    if (layered) out.depth = t->layers, out.qpitch = t->qpitch;
    return true;
}

// Clears the Y-tiled buffers; the linear texels follow when something else needs them.
bool depth_clear(Device& d, const P::Surface& zs, const P::Rect& r, bool depth, float z, uint8_t smask, uint8_t sval) {
    if (!depth_supported(d, zs)) return false;
    ++d.r3d->serial;
    const bool full = !r.x && !r.y && r.w >= zs.width && r.h >= zs.height;
    HwSurf t;
    bool sten = smask && has_stencil(zs);
    const bool own = is_native(zs) || zs.samples > 1;
    if (sten && own) stencil_wrote(d, zs.mem);
    if (depth && full && own) {
        const bool both = sten && smask == 0xff;
        if (hiz_clear(d, zs, z, both ? &sval : nullptr)) depth = false, sten = sten && !both;
    }
    // A part of the image is drawn, so that the hierarchical depth stays current
    const bool tied = sten && zs_tied(d, zs);
    if ((depth || tied) && own && hiz_draw(d, zs, t) && t.hiz.bound()) {
        HwSurf st;
        if (sten && !zs_target(d, zs, ShadowKind::kStencil, true, false, st)) return false;
        if (depth) hiz_wrote(d, zs); // before the draws: a later layer may fail
        for (uint32_t l = 0; l < zs.layers; ++l) {
            const HwSurf tl = layer_of(t, l), sl = sten ? layer_of(st, l) : HwSurf{};
            if (!rect_clear_zs(d, &tl, z, sten ? &sl : nullptr, smask, sval, r, depth)) return false;
        }
        return true;
    }
    if (tied) return no(d, "stencil without hierarchical depth");
    if (zs.samples > 1) {
        HwSurf st;
        if ((depth && !zs_target(d, zs, ShadowKind::kDepth, true, full, t)) ||
            (sten && !zs_target(d, zs, ShadowKind::kStencil, true, false, st)))
            return false;
        for (uint32_t l = 0; l < zs.layers; ++l) {
            const HwSurf tl = layer_of(t, l), sl = layer_of(st, l);
            if (!rect_clear_zs(d, depth ? &tl : nullptr, z, sten ? &sl : nullptr, smask, sval, r)) return false;
        }
        return true;
    }
    if (depth) {
        Aspect a;
        const bool one = zs_combined(d, zs), both = one && smask == 0xff;
        if (!target_aspect(zs.fmt, ShadowKind::kDepth, one, a) ||
            !zs_target(d, zs, ShadowKind::kDepth, true, full && (!one || both), t))
            return false;
        const float zc = z < 0.0f ? 0.0f : z > 1.0f ? 1.0f : z;
        uint32_t c[4] = {};
        if (zs.fmt == P::PipeFmt::kZ16Unorm) {
            c[0] = gpu::sw::unorm(zc, 65535);
        } else if (zs.fmt != P::PipeFmt::kZ24UnormS8Uint) {
            __builtin_memcpy(&c[0], &zc, 4);
        } else {
            const uint32_t v = gpu::sw::unorm24(zc);
            c[0] = v & 0xff, c[1] = v >> 8 & 0xff, c[2] = v >> 16 & 0xff;
        }
        t.format = a.view, t.integer = true;
        uint8_t mask = 0xf;
        if (one) {
            const bool wide = zs.fmt == P::PipeFmt::kZ32FloatS8X24Uint;
            c[wide ? 1 : 3] = sval;
            mask = both ? 0xf : wide ? 1 : 7, sten = sten && !both;
        }
        for (uint32_t l = 0; l < zs.layers; ++l)
            if (!rect_clear_color(d, layer_of(t, l), r, c, mask)) return false;
    }
    if (sten) {
        if (!zs_target(d, zs, ShadowKind::kStencil, true, full && smask == 0xff && !zs_combined(d, zs), t)) return false;
        for (uint32_t l = 0; l < zs.layers; ++l) {
            const HwSurf tl = layer_of(t, l);
            if (!rect_clear_zs(d, nullptr, 0, &tl, smask, sval, r)) return false;
        }
    }
    return true;
}

// Stencil in the driver's layout is a surface of its own unless it is in the depth buffer.
static bool stencil_apart(const Device& d, const P::Texture& t) { return (t.samples > 1 || is_native(t)) && !zs_combined(d, t); }

// The stencil as unsigned integer in red, G and B 0, A 1
uint8_t channel_select(const Device& d, const P::Texture& t, uint32_t c) {
    Aspect a;
    if (!t.stencil || t.swizzle[c] > 3 || !aspect(t.fmt, ShadowKind::kStencil, a)) return channel_select(t.swizzle[c]);
    return t.swizzle[c] ? t.swizzle[c] == 3 : static_cast<uint8_t>(4 + (stencil_apart(d, t) ? 0 : a.channel));
}

static bool stencil_view(const Device& d, const P::Texture& t, HwSurf& out) {
    Aspect a;
    if (!aspect(t.fmt, ShadowKind::kStencil, a)) return false;
    out.format = stencil_apart(d, t) ? a.view : a.linear, out.integer = true;
    return true;
}

// The stencil of t from its copy for the sampler
static bool r8_surface(Device& d, const P::Texture& t, HwSurf& out) {
    const bool ms = t.samples > 1;
    Shadow* s = find(d, t.mem.vram, ShadowKind::kTexture);
    if (s && (s->fmt != t.fmt || s->width != t.width || s->height != t.height || s->depth != t.depth || s->levels != t.levels || s->dim != t.samples))
        drop(d, s), s = nullptr;
    if (!s) {
        const uint64_t bytes = ms ? ms_r8_bytes(d, t) : native_r8_bytes(d, t);
        if (!bytes || !(s = create(d, t.mem, bytes, true))) return no(d, "stencil view memory");
        s->fmt = t.fmt, s->width = t.width, s->height = t.height, s->depth = t.depth, s->levels = t.levels, s->dim = t.samples;
    }
    s->last_use = d.r3d->serial;
    if (!s->shadow_valid) d.r3d->stencil_bytes += ms ? ms_r8_bytes(d, t) : native_r8_bytes(d, t);
    if (!s->shadow_valid && !(ms ? ms_r8_copy(d, t, s->mem.gtt) : native_r8_copy(d, t, s->mem.gtt))) return no(d, "stencil view copy");
    s->shadow_valid = true;
    return ms ? ms_r8_surface(d, t, s->mem.gtt, out) : native_r8_surface(d, t, s->mem.gtt, out);
}

bool tex_surface(Device& d, const P::Texture& t, HwSurf& out) {
    Render& r = *d.r3d;
    if (!tex_supported(d, t)) return false;
    const P::FmtInfo& fi = P::fmt_info(t.fmt);
    out = HwSurf{};
    out.format = fmt_tex(t.fmt), out.integer = fi.kind == P::kUint || fi.kind == P::kSint;
    out.width = t.width, out.height = t.height;
    for (uint32_t k = 0; k < 4; ++k) out.swizzle[k] = channel_select(d, t, k);
    if (t.stencil && !stencil_view(d, t, out)) return false;
    if (t.target == abi::PipeTexTarget::kBuffer) {
        out.type = kSurftypeBuffer, out.pitch = fi.bytes, out.bytes = uint64_t{t.width} * fi.bytes;
        out.addr = pool_va(d, t.mem.vram);
        return before_gpu_read(d, t.mem);
    }
    const uint32_t top = t.max_level < t.levels - 1 ? t.max_level : t.levels - 1;
    out.min_lod = t.base_level < t.levels ? t.base_level : t.levels - 1;
    out.levels = top >= out.min_lod ? top - out.min_lod + 1 : 1;
    switch (t.target) {
    case abi::PipeTexTarget::k1D:
    case abi::PipeTexTarget::k1DArray: out.type = kSurftype1D; break;
    case abi::PipeTexTarget::k3D: out.type = kSurftype3D; break;
    case abi::PipeTexTarget::kCube:
    case abi::PipeTexTarget::kCubeArray: out.type = kSurftypeCube; break;
    default: out.type = kSurftype2D; break;
    }
    const bool copy = kStencilW && t.stencil && stencil_apart(d, t);
    if (t.samples > 1)
        return out.depth = P::view_layers(t), out.layer = t.first_layer, copy ? r8_surface(d, t, out) :
               (t.stencil || hiz_access(d, t, 0, 1, t.first_layer, out.depth, false, false)) && ms_tex_surface(d, t, out);
    const bool is3d = t.target == abi::PipeTexTarget::k3D;
    out.depth = P::view_layers(t) ? P::view_layers(t) : 1;
    out.layer = is3d ? 0 : t.first_layer;
    if (copy) return r8_surface(d, t, out);
    if (is_native(t))
        return (t.stencil || hiz_access(d, t, out.min_lod, out.levels, t.first_layer, out.depth, false, false)) && native_tex_surface(d, t, out);
    const uint32_t dim = is3d ? 3 : is_1d(t) ? 1 : 2; // views of one texture share its shadow
    if (!needs_shadow(t)) {
        out.addr = pool_va(d, t.mem.vram);
        out.pitch = (t.width + (fi.compressed ? 3 : 0)) / (fi.compressed ? 4 : 1) * fi.bytes;
        if (t.pitch) out.pitch = t.pitch;
        out.levels = 1, out.min_lod = 0;
        Shadow* c = fi.compressed || is_1d(t) ? nullptr : current_color(d, t.mem.vram, out.pitch, fi.bytes);
        if (!c || t.width > c->width || t.height > c->height) return before_gpu_read(d, t.mem);
        c->last_use = r.serial;
        out.addr = c->mem.gtt, out.pitch = c->pitch, out.tiled_y = !c->linear;
        return true;
    }
    if (!before_gpu_read(d, t.mem)) return false;
    Shadow* s = find(d, t.mem.vram, ShadowKind::kTexture);
    if (s && (!P::fmt_view_ok(s->fmt, t.fmt) || s->width != t.width || s->height != t.height || s->depth != t.depth ||
              s->levels != t.levels || s->dim != dim || s->serial != t.serial)) {
        drop(d, s);
        s = nullptr;
    }
    const TexLayout y = tex_layout(d, t);
    if (!s) {
        s = create(d, t.mem, y.bytes);
        if (!s) return false;
        s->fmt = t.fmt, s->width = t.width, s->height = t.height, s->depth = t.depth, s->levels = t.levels;
        s->dim = dim, s->serial = t.serial, s->pitch = y.pitch;
    }
    s->last_use = r.serial;
    if (!s->shadow_valid && !upload_tex(d, *s, t)) return false;
    out.addr = s->mem.gtt, out.pitch = y.pitch, out.qpitch = y.qpitch, out.mip_rows = y.mip_rows, out.valign = y.valign;
    return true;
}

// Shadows newer than their linear texels are the ones just written: every write resolves the others first.
void shadows_gpu_wrote(Device& d, const P::Mem& m) {
    for (Shadow* s : d.r3d->shadows)
        if (s->src_valid && overlaps(s->src, m)) s->shadow_valid = false;
}

void shadow_drawn(Device& d, const HwSurf& target) {
    for (Shadow* s : d.r3d->shadows)
        if (s->mem.gtt == target.addr) s->shadow_valid = true, s->src_valid = false;
}

void stencil_wrote(Device& d, const P::Mem& m) {
    if (const HwCaps& hw = hw_caps(d); kStencilW && (!hw.zs_combined || hw.zs_apart)) shadows_gpu_wrote(d, m);
}

void shadows_free(Device& d, const P::Mem& m) {
    Render& r = *d.r3d;
    hiz_free(d, m);
    for (size_t k = r.shadows.size(); k-- > 0;)
        if (overlaps(r.shadows[k]->src, m)) forget(d, k);
    for (size_t k = r.stream_pos.size(); k-- > 0;) {
        const uint64_t start = pool_va(d, m.vram);
        if (r.stream_pos[k].start >= start + m.size || r.stream_pos[k].end <= start) continue;
        (void)r.qfree.push(r.stream_pos[k].pos);
        r.stream_pos[k] = r.stream_pos.back();
        r.stream_pos.pop();
    }
}

bool before_gpu_read(Device& d, const P::Mem& m, bool scanout) { return resolve_range(d, m, nullptr, scanout); }

bool before_gpu_write(Device& d, const P::Mem& m) { return resolve_range(d, m); }

bool before_cpu_access(Device& d, const P::Mem& m, bool write) {
    if (!resolve_range(d, m)) return false;
    if (write) shadows_gpu_wrote(d, m);
    return true;
}

// The CPU (software pipe, mapped BOs) may touch any surface afterwards: all shadows become stale.
bool shadows_to_linear(Device& d) {
    if (!d.r3d) return true;
    bool ok = true;
    for (Shadow* s : d.r3d->shadows) {
        if (!s->src_valid) ok &= resolve(d, *s);
        s->shadow_valid = false;
    }
    return ok;
}

} // namespace fb::INTEL_NS
