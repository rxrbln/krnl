// Intel textures and depth buffers in the hardware's own layout
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// The only copy of their texels (FbDev::pipe_tex_size, pipe_zs_size): drawn to, sampled and cleared where they are. Y tiles
// except for 1D colour; depth comes first, its stencil follows as a surface of its own with all levels and layers.
// The CPU never addresses them. Writes travel in the batch, reads go through system memory, and buffers of clients are the
// other side of a copy draw themselves (native_copy).

#include "render.h"
#include "core/mem.h"

namespace fb::INTEL_NS {

namespace {

namespace P = gpu::pipe;

constexpr uint32_t kTileBytes = 128, kTileRows = 32, kTileColumn = 16; // a tile is stored by columns of 16 bytes
constexpr uint32_t kTileW = 64;                                        // W tiles: bytes and rows
constexpr uint32_t kReadSlots = 4, kSlotBytes = 512u << 10;            // the GPU fills some while the CPU empties others
constexpr uint32_t kMaxBulk = 2u << 20;

uint32_t align(uint32_t v, uint32_t a) { return (v + a - 1) / a * a; }

bool is_color(const P::Texture& t) { return P::fmt_info(t.fmt).kind != P::kDepth; }
uint32_t block(const P::Texture& t) { return P::fmt_info(t.fmt).compressed ? 4 : 1; }

// One aspect of a texture
struct Plane {
    TexLayout y;
    uint64_t start = 0; // in the texture
    Aspect a;
    ShadowKind kind = ShadowKind::kColor;
};

bool plane_of(const Device& d, const P::Texture& t, ShadowKind kind, Plane& p) {
    if (!target_aspect(d, t.fmt, kind, p.a)) return false;
    if (hw_caps(d).zs_combined && kind == ShadowKind::kStencil) kind = ShadowKind::kDepth;
    p.kind = kind, p.y = native_layout(d, t, kind, p.a.bytes);
    if (kind == ShadowKind::kStencil)
        if (Aspect z; target_aspect(d, t.fmt, ShadowKind::kDepth, z)) p.start = native_layout(d, t, ShadowKind::kDepth, z.bytes).bytes;
    return p.y.bytes != 0;
}

uint32_t planes(const Device& d, const P::Texture& t, Plane p[2]) {
    uint32_t n = plane_of(d, t, is_color(t) ? ShadowKind::kColor : ShadowKind::kDepth, p[0]);
    if (n && !is_color(t) && P::fmt_has_stencil(t.fmt) && !hw_caps(d).zs_combined) n += plane_of(d, t, ShadowKind::kStencil, p[1]);
    return n;
}

void place(const Device& d, const P::Mem& m, const Plane& p, HwSurf& s) {
    s.addr = pool_gtt(d) + m.vram + p.start, s.bytes = p.y.bytes;
    s.pitch = p.y.pitch, s.qpitch = p.y.qpitch, s.mip_rows = p.y.mip_rows;
    s.halign = p.y.halign, s.valign = p.y.valign, s.tiled_y = p.y.tiled, s.w_tiled = p.y.w_tiled, s.native = true;
}

// One image of a plane for copies of its elements as unsigned integers, where x and y have to be added. Elements are blocks
// for compressed formats, whose levels are parts of one large image as the hardware aligns those of other formats differently.
HwSurf elements(const Device& d, const P::Texture& t, const Plane& p, uint32_t level, uint32_t slice, uint32_t& x, uint32_t& y) {
    HwSurf s;
    place(d, t.mem, p, s);
    s.format = p.a.view, s.integer = true, x = y = 0;
    const uint32_t bw = block(t), w = (minify(t.width, level) + bw - 1) / bw, h = (minify(t.height, level) + bw - 1) / bw;
    if (p.y.tiled && !p.y.w_tiled && !p.y.volume && bw == 1) {
        s.width = t.width, s.height = t.height, s.lod = s.min_lod = level, s.layer = slice;
        return s;
    }
    const TexPos at = native_pos(d, t, p.y, level, slice);
    s.native = false, s.qpitch = 0, s.mip_rows = false, s.halign = s.valign = 4;
    if (!p.y.tiled) {
        s.addr += uint64_t{at.y} * s.pitch + uint64_t{at.x} * p.a.bytes;
        s.pitch = align(w * p.a.bytes, 64), s.width = w, s.height = h, s.bytes = s.pitch;
        return s;
    }
    const uint32_t columns = p.y.w_tiled ? kTileW : kTileBytes / p.a.bytes, rows = p.y.w_tiled ? kTileW : kTileRows;
    s.addr += uint64_t{at.y / rows * kTileRows} * s.pitch + uint64_t{at.x / columns} * (kTileBytes * kTileRows);
    x = at.x % columns, y = at.y % rows;
    s.width = x + w, s.height = y + h, s.bytes = 0;
    return s;
}

P::Rect in_elements(const P::Texture& t, const P::Rect& r) {
    const uint32_t bw = block(t);
    return {r.x / bw, r.y / bw, (r.w + bw - 1) / bw, (r.h + bw - 1) / bw};
}

// Draws between elements r of an image and rows of packed texels from `linear` on. aspect: 0 or abi::kPipeCopy*, whose
// texels have 4 bytes (2 for Z16) or 1.
bool region_draws(const Device& d, const P::Texture& t, uint32_t level, uint32_t slice, const P::Rect& r, uint32_t aspect,
                  const HwSurf& linear, bool to_linear, gpu::Vec<CopyRect>& out) {
    Plane p[2];
    const uint32_t n = planes(d, t, p);
    const bool split = n == 2 || (aspect && P::fmt_has_stencil(t.fmt));
    if (!n || (split && n < 2)) return false;
    for (uint32_t i = 0; i < n; ++i) {
        const bool stencil = p[i].kind == ShadowKind::kStencil;
        if (aspect && stencil != (aspect == abi::kPipeCopyStencil)) continue;
        CopyRect c;
        uint32_t x, y;
        HwSurf tex = elements(d, t, p[i], level, slice, x, y), lin = linear;
        lin.integer = true, lin.width = r.w, lin.height = r.h;
        x += r.x, y += r.y;
        lin.format = aspect ? p[i].a.view : p[i].a.linear;
        if (to_linear) {
            if (!aspect) c.mask = p[i].a.mask;
            if (!aspect && p[i].a.channel) tex.swizzle[p[i].a.channel] = 4; // SCS_RED
            if (aspect && split && !stencil && p[i].a.view != fmt_uint_alias(4)) tex.swizzle[3] = 0; // the byte of the stencil
            c.dst = lin, c.src = tex, c.sx = x, c.sy = y;
        } else {
            if (!aspect) lin.swizzle[0] = static_cast<uint8_t>(4 + p[i].a.channel);
            c.dst = tex, c.src = lin, c.dx = x, c.dy = y;
        }
        c.w = r.w, c.h = r.h;
        if (!out.push(c)) return false;
    }
    return !out.empty();
}

bool whole(const P::Texture& t, uint32_t level, const P::Rect& px) {
    return !px.x && !px.y && px.w >= minify(t.width, level) && px.h >= minify(t.height, level);
}

uint32_t copy_bytes(const P::Texture& t, uint32_t aspect) { // of an element
    if (aspect == abi::kPipeCopyStencil) return 1;
    return aspect && P::fmt_has_stencil(t.fmt) ? 4 : P::fmt_info(t.fmt).bytes;
}

// Small writes into tiles without a draw: the command streamer stores the 16 byte columns
bool store_small(Device& d, const P::Texture& t, uint32_t level, uint32_t slice, const P::Rect& r, const uint8_t* data) {
    Plane p[2];
    const uint32_t n = planes(d, t, p), texel = P::fmt_info(t.fmt).bytes, row = r.w * texel;
    if (!n || uint64_t{row} * r.h > hw_caps(d).max_store) return false;
    uint8_t part[kTileColumn * kTileRows];
    for (uint32_t i = 0; i < n; ++i) // all of it or nothing
        if (p[i].y.w_tiled || (native_pos(d, t, p[i].y, level, slice).x + r.x) * p[i].a.bytes & 3 || r.w * p[i].a.bytes & 3) return false;
    for (uint32_t i = 0; i < n; ++i) {
        const TexPos at = native_pos(d, t, p[i].y, level, slice);
        const uint32_t bytes = p[i].a.bytes, first = (at.x + r.x) * bytes, end = first + r.w * bytes, y0 = at.y + r.y;
        const uint32_t skip = p[i].kind == ShadowKind::kStencil ? p[i].a.channel * (texel == 8 ? 4 : 1) : 0;
        const uint64_t base = pool_gtt(d) + t.mem.vram + p[i].start;
        if (!p[i].y.tiled) {
            for (uint32_t y = 0; y < r.h; ++y)
                if (!open_store(d, base + uint64_t{y0 + y} * p[i].y.pitch + first, row, data + size_t{y} * row, row, 1)) return false;
            continue;
        }
        for (uint32_t y = 0, rows; y < r.h; y += rows) {
            const uint32_t in_tile = (y0 + y) % kTileRows;
            rows = kTileRows - in_tile < r.h - y ? kTileRows - in_tile : r.h - y;
            const uint64_t tiles = base + uint64_t{(y0 + y) / kTileRows * kTileRows} * p[i].y.pitch;
            for (uint32_t x = first, w; x < end; x += w) {
                const uint32_t in_column = x % kTileColumn;
                w = kTileColumn - in_column < end - x ? kTileColumn - in_column : end - x;
                for (uint32_t k = 0; k < rows; ++k) {
                    const uint8_t* from = data + size_t{y + k} * row;
                    if (bytes == texel) __builtin_memcpy(part + size_t{k} * w, from + (x - first), w);
                    else
                        for (uint32_t b = 0; b < w; ++b) part[size_t{k} * w + b] = from[(x - first + b) / bytes * texel + skip + (x - first + b) % bytes];
                }
                const uint64_t to = tiles + x / kTileBytes * (kTileBytes * kTileRows) +
                                    x % kTileBytes / kTileColumn * (kTileColumn * kTileRows) + in_tile * kTileColumn + in_column;
                if (!open_store(d, to, kTileColumn, part, w, rows)) return false;
            }
        }
    }
    return true;
}

// The colour texture and its plane for a copy of the stencil at gtt
bool r8_plane(const Device& d, const P::Texture& t, uint64_t gtt, P::Texture& r, Plane& p) {
    r = t, r.fmt = P::PipeFmt::kR8Uint, r.stencil = false, r.mem.vram = 0;
    if (!plane_of(d, r, ShadowKind::kColor, p)) return false;
    p.start = gtt - pool_gtt(d);
    return true;
}

} // namespace

uint64_t native_r8_bytes(const Device& d, const P::Texture& t) {
    P::Texture r;
    Plane p;
    return r8_plane(d, t, 0, r, p) ? p.y.bytes : 0;
}

bool native_r8_surface(const Device& d, const P::Texture& t, uint64_t gtt, HwSurf& out) {
    P::Texture r;
    Plane p;
    if (!r8_plane(d, t, gtt, r, p)) return false;
    place(d, r.mem, p, out);
    out.native = false, out.format = p.a.view; // min_lod and layer are those of the view already
    return true;
}

bool native_r8_copy(Device& d, const P::Texture& t, uint64_t gtt) {
    P::Texture r;
    Plane from, to;
    if (!plane_of(d, t, ShadowKind::kStencil, from) || !r8_plane(d, t, gtt, r, to)) return false;
    gpu::Vec<CopyRect> list;
    for (uint32_t l = 0; l < t.levels; ++l)
        for (uint32_t k = 0; k < layer_count(t); ++k) {
            CopyRect c;
            c.src = elements(d, t, from, l, k, c.sx, c.sy), c.dst = elements(d, r, to, l, k, c.dx, c.dy);
            c.w = minify(t.width, l), c.h = minify(t.height, l);
            if (!list.push(c)) return false;
        }
    return rect_copies(d, list.data(), static_cast<uint32_t>(list.size()));
}

P::Texture native_texture(const P::Surface& s) {
    P::Texture t;
    t.fmt = s.fmt, t.mem = s.mem, t.driver_layout = !s.driver_zs, t.driver_zs = s.driver_zs;
    t.width = s.width, t.height = s.height;
    if (s.samples > 1) return t.samples = s.samples, t.depth = s.depth, t;
    if (!s.driver_zs) t.target = s.target, t.width = s.tex_width, t.height = s.tex_height, t.depth = s.depth, t.levels = s.levels;
    return t;
}

// Linear memory for reads and moves
bool staging(Device& d, uint64_t bytes) {
    Mem& m = d.r3d->staging;
    if (m && m.size >= bytes) return true;
    if (m) (void)gpu_idle(d), mem_free(d, m);
    m = sys_alloc(d, bytes);
    return m || no(d, "staging memory", static_cast<uint32_t>(bytes));
}

uint64_t native_size(const Device& d, const P::Texture& t) {
    const HwCaps& hw = hw_caps(d);
    const P::FmtInfo& fi = P::fmt_info(t.fmt);
    const uint32_t layers = t.depth ? t.depth : 1;
    if (!hw.native_layout || !d.r3d || t.samples > 1 || fmt_tex(t.fmt) == kNoSurfaceFormat || !fi.bytes || (fi.bytes & (fi.bytes - 1)) ||
        (is_1d(t) && fi.compressed) || t.width > hw.max_dim || t.height > hw.max_dim || layers > hw.max_layers)
        return 0;
    Plane p[2];
    const uint32_t n = planes(d, t, p);
    if (!n) return 0;
    const uint64_t end = p[n - 1].start + p[n - 1].y.bytes, hiz = is_color(t) || hw.zs_combined ? 0 : hiz_size(d, t);
    return hiz ? hiz_start(end) + hiz : end;
}

bool native_hiz(const Device& d, const P::Texture& t, uint32_t level, HwSurf& s) {
    Plane p[2];
    if (is_color(t) || hw_caps(d).zs_combined) return false;
    const uint32_t n = is_native(t) ? planes(d, t, p) : 0;
    const uint64_t end = t.samples > 1 ? ms_plane_bytes(d, t) : n ? p[n - 1].start + p[n - 1].y.bytes : 0;
    const uint64_t bytes = end ? hiz_size(d, t) : 0, start = hiz_start(end);
    if (!bytes || t.mem.size < start + bytes || !hiz_place(d, t, level, s.hiz)) return false;
    s.hiz.addr += pool_gtt(d) + t.mem.vram + start;
    return true;
}

bool native_tex_surface(const Device& d, const P::Texture& t, HwSurf& out) {
    Plane p;
    if (!plane_of(d, t, is_color(t) ? ShadowKind::kColor : t.stencil ? ShadowKind::kStencil : ShadowKind::kDepth, p)) return false;
    place(d, t.mem, p, out);
    out.native = false; // min_lod and layer are those of the view already
    if (!is_color(t) && !t.stencil && t.fmt == P::PipeFmt::kZ32FloatS8X24Uint && !hw_caps(d).zs_combined) out.format = fmt_tex(P::PipeFmt::kZ32Float);
    return true;
}

bool native_surface(const Device& d, const P::Surface& s, ShadowKind kind, HwSurf& out) {
    const P::Texture t = native_texture(s);
    Plane p;
    if (!plane_of(d, t, kind, p)) return false;
    const bool color = kind == ShadowKind::kColor;
    out = HwSurf{};
    if (!p.y.tiled && s.layers == 1) {
        uint32_t x, y;
        out = elements(d, t, p, s.level, s.layer, x, y);
    } else {
        place(d, t.mem, p, out);
        out.width = t.width, out.height = t.height, out.lod = out.min_lod = s.level;
        out.layer = s.layer, out.depth = s.layers;
        if (!p.y.tiled) out.type = kSurftype1D;
        if (p.y.volume) out.type = kSurftype3D, out.volume = t.depth;
    }
    out.format = color ? fmt_tex(s.fmt) : p.a.hw, out.integer = color && P::fmt_is_integer(s.fmt);
    return true;
}

bool native_source(const Device& d, const P::Surface& s, HwSurf& out) {
    if (!native_surface(d, s, ShadowKind::kColor, out)) return false;
    if (!out.volume) return true;
    const P::Texture t = native_texture(s);
    Plane p;
    uint32_t x, y;
    if (block(t) != 1 || !plane_of(d, t, ShadowKind::kColor, p)) return false;
    HwSurf e = elements(d, t, p, s.level, s.layer, x, y);
    e.format = out.format, e.integer = out.integer, e.width -= x, e.height -= y;
    e.x_off = static_cast<uint16_t>(x), e.y_off = static_cast<uint16_t>(y);
    out = e;
    return true;
}

bool native_image(const Device& d, const P::Image& im, HwSurf& out) {
    const P::Texture& t = im.tex;
    if (t.tiling) {
        out.addr = pool_gtt(d) + t.mem.vram, out.bytes = t.mem.size, out.width = t.width, out.height = t.height, out.depth = 1;
        out.pitch = t.pitch, out.integer = true, out.set_tiling(t.tiling);
        return im.level == 0 && out.tiled_y;
    }
    Plane p;
    if (!is_color(t) || is_1d(t) || im.level >= t.levels || !plane_of(d, t, ShadowKind::kColor, p)) return false;
    const bool volume = t.target == abi::PipeTexTarget::k3D && !im.slice;
    place(d, t.mem, p, out);
    out.width = t.width, out.height = t.height, out.lod = out.min_lod = im.level, out.integer = true;
    out.layer = volume ? 0 : t.first_layer, out.depth = volume ? minify(t.depth, im.level) : im.slice ? 1 : P::view_layers(t);
    return out.depth != 0;
}

bool native_write(Device& d, const P::Texture& t, uint32_t level, uint32_t slice, const P::Rect& px, const void* data) {
    const P::Rect r = in_elements(t, px);
    const auto* from = static_cast<const uint8_t*>(data);
    const uint32_t row = r.w * P::fmt_info(t.fmt).bytes;
    if (!r.w || !r.h) return true;
    stencil_wrote(d, t.mem);
    if (!hiz_access(d, t, level, 1, slice, 1, true, whole(t, level, px))) return false;
    if (store_small(d, t, level, slice, r, from)) return true;
    const uint32_t fit = kMaxBulk / row;
    for (uint32_t y = 0, n; y < r.h; y += n) {
        n = r.h - y < fit ? r.h - y : fit;
        HwSurf lin;
        lin.local = true, lin.pitch = row;
        gpu::Vec<CopyRect> list;
        if (!region_draws(d, t, level, slice, {r.x, r.y + y, r.w, n}, 0, lin, false, list) ||
            !rect_copies(d, list.data(), static_cast<uint32_t>(list.size()), from + size_t{y} * row, row * n))
            return no(d, "texture write");
    }
    return true;
}

bool native_read(Device& d, const P::Texture& t, uint32_t level, uint32_t slice, const P::Rect& px, void* data) {
    const P::Rect r = in_elements(t, px);
    const uint32_t row = r.w * P::fmt_info(t.fmt).bytes;
    if (!r.w || !r.h) return true;
    if (row > kSlotBytes || !staging(d, kReadSlots * kSlotBytes) || !hiz_access(d, t, level, 1, slice, 1, false, false)) return false;
    const Mem& m = d.r3d->staging;
    auto* to = static_cast<uint8_t*>(data);
    struct Part { uint32_t seqno, y, n; } parts[kReadSlots]; // by slot
    uint32_t head = 0, tail = 0;                             // parts requested and copied out
    auto take = [&] {
        const uint32_t slot = tail++ % kReadSlots;
        const Part& p = parts[slot];
        if (!engine_wait(*d.rcs, p.seqno)) return false;
        __builtin_memcpy(to + size_t{p.y} * row, const_cast<const uint8_t*>(mem_cpu(d, m)) + size_t{slot} * kSlotBytes, size_t{p.n} * row);
        return true;
    };
    const uint32_t fit = kSlotBytes / row;
    for (uint32_t y = 0, n; y < r.h; y += n) {
        n = r.h - y < fit ? r.h - y : fit;
        if (head - tail == kReadSlots && !take()) return false;
        const uint32_t slot = head % kReadSlots;
        HwSurf lin;
        lin.addr = m.gtt + uint64_t{slot} * kSlotBytes, lin.pitch = row;
        gpu::Vec<CopyRect> list;
        if (!region_draws(d, t, level, slice, {r.x, r.y + y, r.w, n}, 0, lin, true, list) ||
            !rect_copies(d, list.data(), static_cast<uint32_t>(list.size())))
            return no(d, "texture read");
        parts[slot] = {request_seqno(*d.rcs), y, n};
        ++head;
    }
    while (tail != head)
        if (!take()) return false;
    return true;
}

bool native_copy(Device& d, const P::Texture& t, uint32_t level, uint32_t slice, const P::Rect& px, uint32_t aspect, uint64_t vram,
                 uint32_t pitch, bool to_mem) {
    const P::Rect r = in_elements(t, px);
    const uint32_t bytes = copy_bytes(t, aspect), row = r.w * bytes;
    if (!r.w || !r.h) return true;
    if (r.h == 1) pitch = row;
    if ((vram | pitch) & (bytes - 1) || pitch < row || pitch > hw_caps(d).max_pitch) return false;
    const P::Mem m{vram, uint64_t{pitch} * (r.h - 1) + row};
    if (!pool_has(d, vram, m.size) || !(to_mem ? before_gpu_write(d, m) : before_gpu_read(d, m))) return false;
    if (aspect != abi::kPipeCopyStencil && !hiz_access(d, t, level, 1, slice, 1, !to_mem, whole(t, level, px))) return false;
    HwSurf lin;
    lin.addr = pool_gtt(d) + vram, lin.pitch = pitch;
    gpu::Vec<CopyRect> list;
    if (!region_draws(d, t, level, slice, r, aspect, lin, to_mem, list) || !rect_copies(d, list.data(), static_cast<uint32_t>(list.size())))
        return false;
    if (to_mem) shadows_gpu_wrote(d, m);
    else if (aspect != abi::kPipeCopyDepth) stencil_wrote(d, t.mem);
    return true;
}

// Through linear memory, as the parts may overlap
bool native_move(Device& d, const P::Surface& dst, const P::Rect& dr, const P::Surface& src, const P::Rect& sr, uint32_t aspect) {
    const P::Texture to = native_texture(dst), from = native_texture(src);
    const uint32_t row = dr.w * copy_bytes(to, aspect);
    if (!dr.w || !dr.h) return true;
    if (aspect != abi::kPipeCopyDepth) stencil_wrote(d, to.mem);
    if (!staging(d, uint64_t{row} * dr.h)) return false;
    if (aspect != abi::kPipeCopyStencil && (!hiz_access(d, from, src.level, 1, src.layer, 1, false, false) ||
                                            !hiz_access(d, to, dst.level, 1, dst.layer, 1, true, whole(to, dst.level, dr) && !same_image(dst, src))))
        return false;
    HwSurf lin;
    lin.addr = d.r3d->staging.gtt, lin.pitch = row;
    gpu::Vec<CopyRect> out, in;
    return region_draws(d, from, src.level, src.layer, sr, aspect, lin, true, out) && rect_copies(d, out.data(), static_cast<uint32_t>(out.size())) &&
           region_draws(d, to, dst.level, dst.layer, dr, aspect, lin, false, in) && rect_copies(d, in.data(), static_cast<uint32_t>(in.size()));
}

} // namespace fb::INTEL_NS
