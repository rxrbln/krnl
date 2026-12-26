// NVIDIA Tesla programmable pipeline: VRAM transfers, 2D/3D blits, blend shadows, MS resolves, textures and colour BOs
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "pipe_int.h"

namespace fb::nvt::pipe_int {

bool copy_active(const Device& d, uint64_t vram, uint64_t bytes) {
    const Accel& a = *d.accel;
    for (const CSurf& cs : a.cs)
        if (cs.active && overlaps(cs.key, csurf_span(cs), vram, bytes)) return true;
    for (const ZSurf& z : a.zs)
        if (z.active && overlaps(z.key, zeta_span(z), vram, bytes)) return true;
    return false;
}


// Writes the GPU may still access go through the DMA staging and M2MF from this size instead of SIFC data; idle
// ranges take CPU stores into BAR1 below kBar1Max, which need no copy, fence or ordering against 3D
constexpr uint32_t kStageMin = 4096, kBar1Max = 64u << 10;

// Byte runs of the staging slots copied by M2MF behind the queued work (one line each, at most 128 KiB as Mesa
// nv50_m2mf_copy_linear); 3D waits for them as for blits (order_after_2d).
bool staged_write(Device& d, uint64_t vram, const uint8_t* src, uint32_t bytes) {
    constexpr uint32_t run = Staging::kSlotBytes;
    for (uint32_t done = 0; done < bytes;) {
        const uint32_t n = bytes - done < run ? bytes - done : run;
        uint32_t off;
        uint8_t* cpu;
        if (!stage_slot(d, off, cpu)) return false;
        __builtin_memcpy(cpu, src + done, n);
        {
            Pb pb(d, m2mf_words(1));
            if (!pb.ok()) return false;
            m2mf_rect(pb, kVmBase + vram + done, n, kVmSysBase + off, n, n, 1);
        }
        if (!stage_used(d, n)) return false;
        done += n;
    }
    return true;
}

// Writes of bytes nothing on the GPU still accesses go through BAR1 up to kBar1Max, others through the DMA
// staging; without staging or below kStageMin they follow the queued work through SIFC R8 into a pitch view,
// 32 KiB per transfer (Mesa nv50_sifc_linear_u8).
bool pipe_write(FbDev* self, uint64_t dst, const void* data, uint32_t bytes) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    if (!bytes) return true;
    if (!in_fb(d, dst, bytes)) return false;
    const uint64_t vram = d.scanout_vram + dst;
    const auto* src = static_cast<const uint8_t*>(data);
    busy_prune(d, true);
    Staging::Stats& stats = d.stage.stats;
    ++stats.writes;
    const bool idle = d.cpu_visible(vram, bytes) && !copy_active(d, vram, bytes) && !busy_hit(d, vram, bytes, false);
    const bool staged = bytes >= kStageMin && (!idle || bytes >= kBar1Max) && stage_map(d);
    if (!staged && idle) {
        ++stats.bar1;
        csurf_dirty(d, vram, bytes);
        volatile uint8_t* p = d.bar1 + vram;
        uint32_t i = 0;
        for (; i < bytes && ((vram + i) & 3); ++i) p[i] = src[i];
        for (; i + 4 <= bytes; i += 4) {
            uint32_t w;
            __builtin_memcpy(&w, src + i, 4);
            *reinterpret_cast<volatile uint32_t*>(p + i) = w;
        }
        for (; i < bytes; ++i) p[i] = src[i];
        c.mem_dirty = true;
        return true;
    }
    resolve(d, vram, bytes);     // active copies of the range land first
    csurf_dirty(d, vram, bytes); // clean copies of it are stale afterwards
    if (c.busy3d) {
        Pb pb(d, 2);
        if (!pb.ok()) return false;
        pb.mthd(k3d, mSerialize, 0); // draws reading the old bytes finish first
        c.busy3d = false;
    }
    if (staged) {
        if (!staged_write(d, vram, src, bytes)) return false;
        ++stats.staged, stats.staged_bytes += bytes;
        busy_add(d, vram, bytes, true);
        c.mem_dirty = true;
        c.busy2d = true; // draws after the M2MF copies
        return true;
    }
    constexpr uint32_t kChunk = 0x8000, kFmtR8 = 0xf3;
    for (uint32_t done = 0; done < bytes;) {
        const uint32_t n = bytes - done < kChunk ? bytes - done : kChunk;
        const uint64_t at = vram + done, va = kVmBase + (at & ~uint64_t{0xff});
        {
            Pb pb(d, 23);
            if (!pb.ok()) return false;
            pb.mthd(k2d, k2dDstFormat, kFmtR8, 1);
            pb.mthd(k2d, k2dDstFormat + 0x14, 262144, 65536, 1, hi(va), lo(va));
            pb.mthd(k2d, k2dSifcBitmap, 0, kFmtR8);
            pb.mthd(k2d, k2dSifcWidth, n, 1, 0, 1, 0, 1, 0, static_cast<uint32_t>(at & 0xff), 0, 0);
        }
        const uint32_t words = (n + 3) / 4;
        for (uint32_t w = 0; w < words;) {
            const uint32_t k = words - w < kSifcChunk ? words - w : kSifcChunk;
            Pb pb(d, k + 1);
            if (!pb.ok()) return false;
            pb.hdr(k2d, k2dSifcData, k, true);
            for (uint32_t i = 0; i < k; ++i) {
                uint8_t v[4] = {};
                const uint32_t o = (w + i) * 4;
                for (uint32_t b = 0; b < 4 && o + b < n; ++b) v[b] = src[done + o + b];
                pb.word(abi::rd_le32(v));
            }
            w += k;
        }
        done += n;
    }
    busy_add(d, vram, bytes, true);
    c.mem_dirty = c.busy2d = true;
    return true;
}

// New BO ranges clear with 2D fills of 4 KiB rows; the range stays busy for BAR1 writes until they pass, a 2D
// SERIALIZE orders later M2MF copies and draws order after 2D work (busy2d)
bool hw_vram_clear(FbDev* self, uint64_t off, uint64_t bytes) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    constexpr uint32_t kRow = 4096, kRows = 8192;
    const uint64_t vram = d.scanout_vram + off;
    if (!bytes || bytes % kRow || vram & 0xff || !in_fb(d, off, bytes)) return false;
    csurf_dirty(d, vram, bytes);
    for (uint64_t done = 0; done < bytes;) {
        const auto rows = static_cast<uint32_t>((bytes - done) / kRow < kRows ? (bytes - done) / kRow : kRows);
        Pb pb(d, 24);
        if (!pb.ok()) return false;
        surf2d(pb, k2dDstFormat, {kVmBase + vram + done, kRow, kRow / 4, rows, false});
        pb.mthd(k2d, 0x0580, 4, kFmtBgra8, 0);         // DRAW_SHAPE rects, DRAW_COLOR_FORMAT, DRAW_COLOR
        pb.mthd(k2d, 0x0600, 0, 0, kRow / 4, rows);     // DRAW_POINT32_X/Y(0), (1)
        pb.mthd(k2d, mSerialize, 0);
        done += uint64_t{rows} * kRow;
    }
    busy_add(d, vram, bytes, true);
    c.mem_dirty = c.busy2d = true;
    return true;
}

// ---- blits: the 2D engine (Mesa nv50_blit_eng2d), on current colour copies in place ----

constexpr uint32_t kMaxDim = 8192; // 2D surface and blit size limit

enum class View { kFail, kDirect, kStaged };

// 2D view of a blit surface: an active colour copy holds the newest pixels and is used when it covers the rect,
// otherwise it is resolved first. Pitch views need 64-byte pitches and 256-byte aligned bases; a valid surface
// that misses only those is staged.
View blit_view(Device& d, const P::Surface& s, const P::Rect& r, uint32_t fmt, Surf2d& v, CSurf*& cs) {
    if (placed(s)) { // driver layout
        cs = nullptr;
        const BlSlice o = native_slice(d, s);
        v = {o.va, 0, s.width, s.height, true, fmt, o.tile};
        return o.va ? View::kDirect : View::kFail;
    }
    const uint64_t key = d.scanout_vram + s.mem.vram;
    cs = csurf_find(*d.accel, key, s.pitch);
    if (cs && !cs->active) cs = nullptr;
    if (!csurf_unwide(d, cs)) return View::kFail;
    const uint32_t bytes = P::fmt_info(s.fmt).bytes;
    // the copy rows hold cs->w * 4 bytes: texels of the view format
    const uint32_t cw = cs && bytes ? cs->w * 4 / bytes : 0;
    if (cs && r.x + r.w <= cw && r.y + r.h <= cs->h) {
        v = {kVmColorBase + cs->mem.vram, 0, cw, cs->h, true, fmt};
        return View::kDirect;
    }
    if (!in_fb(d, s.mem.vram, s.mem.size) || !bytes || !s.pitch || s.pitch / bytes < s.width || s.width > kMaxDim ||
        s.height > kMaxDim || uint64_t{s.pitch} * s.height > s.mem.size)
        return View::kFail;
    // also a layered copy that holds this layer past its base
    resolve(d, key, uint64_t{s.pitch} * s.height), cs = nullptr;
    v = {kVmBase + key, s.pitch, s.width, s.height, false, fmt};
    return (s.pitch & 63) || (key & 0xff) ? View::kStaged : View::kDirect;
}

// Staging of at least bytes, grown geometrically once the GPU is done with the old one.
bool stage_reserve(Device& d, PipeCtx& c, uint64_t bytes) {
    if (c.stage.size >= bytes) return true;
    uint64_t size = c.stage.size ? c.stage.size : 0x10000;
    while (size < bytes) size *= 2;
    wait_seq(d, c.stage_use);
    if (c.stage.size) d.gpu_heap.release(c.stage.vram, c.stage.size);
    c.stage = d.alloc(d.gpu_heap, size, 0x100);
    return c.stage.size != 0;
}

// Linear byte rectangle copy on M2MF (Mesa nv50_m2mf_transfer_rect, linear in and out), 2047 lines per pass.
void m2mf_rect(Pb& pb, uint64_t dst, uint32_t dpitch, uint64_t src, uint32_t spitch, uint32_t line_bytes, uint32_t lines) {
    pb.mthd(kM2mf, 0x0200, 1);       // LINEAR_IN
    pb.mthd(kM2mf, 0x0314, spitch);  // PITCH_IN
    pb.mthd(kM2mf, 0x021c, 1);       // LINEAR_OUT
    pb.mthd(kM2mf, 0x0318, dpitch);  // PITCH_OUT
    for (uint32_t done = 0; done < lines;) {
        const uint32_t n = lines - done < kM2mfLines ? lines - done : kM2mfLines;
        const uint64_t si = src + uint64_t{done} * spitch, di = dst + uint64_t{done} * dpitch;
        pb.mthd(kM2mf, 0x0238, hi(si), hi(di));                   // OFFSET_IN_HIGH, OFFSET_OUT_HIGH
        pb.mthd(kM2mf, 0x030c, lo(si), lo(di));                   // OFFSET_IN, OFFSET_OUT
        pb.mthd(kM2mf, 0x031c, line_bytes, n, (1 << 8) | 1, 0);   // LINE_LENGTH_IN, LINE_COUNT, FORMAT, BUFFER_NOTIFY
        done += n;
    }
}

// One side of a raw M2MF copy: a driver-layout slice (block-linear) or a pitch range
struct RawSide {
    bool tiled = false;
    uint64_t va = 0, key = 0, bytes = 0;
    uint32_t pitch = 0, wb = 0, h = 0, tile = 0;
};

bool raw_side(Device& d, const P::Surface& s, const P::Rect& r, RawSide& o) {
    const uint32_t bpp = P::fmt_info(s.fmt).bytes;
    if (uint64_t{r.x} + r.w > s.width || uint64_t{r.y} + r.h > s.height) return false;
    o.key = d.scanout_vram + s.mem.vram;
    if (placed(s)) {
        const BlSlice b = native_slice(d, s);
        o.tiled = true, o.va = b.va, o.bytes = s.mem.size, o.wb = b.pitch, o.h = b.rows, o.tile = b.tile;
        return o.va && o.wb <= kM2mfTiledRow;
    }
    if (!in_fb(d, s.mem.vram, s.mem.size) || s.pitch / bpp < s.width || uint64_t{s.pitch} * s.height > s.mem.size)
        return false;
    o.va = kVmBase + o.key + uint64_t{r.y} * s.pitch + uint64_t{r.x} * bpp, o.pitch = s.pitch;
    o.key += uint64_t{r.y} * s.pitch, o.bytes = uint64_t{r.h} * s.pitch;
    return true;
}

// Unscaled copies of 16-byte texels to or from native 3D slices: M2MF moves the bytes (Mesa
// nv50_resource_copy_region). The 2D engine has no 16-byte integer format, and RGBA32_FLOAT copies are not known
// to keep NaN payloads. Tiled to tiled goes through the linear staging buffer.
bool raw_copy_ok(Device& d, const P::Surface& dst, const P::Rect& dr, const P::Surface& src, const P::Rect& sr) {
    RawSide a, b;
    return raw_side(d, dst, dr, a) && raw_side(d, src, sr, b);
}

bool raw_copy(Device& d, const P::Surface& dst, const P::Rect& dr, const P::Surface& src, const P::Rect& sr) {
    PipeCtx& c = ctx(d);
    RawSide ds, ss;
    if (!raw_side(d, dst, dr, ds) || !raw_side(d, src, sr, ss)) return no(d, "raw copy surface");
    const uint32_t bpp = P::fmt_info(src.fmt).bytes, line = dr.w * bpp, lines = dr.h;
    const uint32_t spitch = (line + 63) & ~63u;
    // pitch sides: newer pixels in a colour copy come back first, a written range drops its copies
    if (!ss.tiled) resolve(d, ss.key, ss.bytes);
    if (!ds.tiled) resolve(d, ds.key, ds.bytes), csurf_dirty(d, ds.key, ds.bytes);
    const bool staged = ss.tiled && ds.tiled;
    if (staged && !stage_reserve(d, c, uint64_t{spitch} * lines)) return no(d, "blit staging memory");
    const uint64_t stage_va = kVmBase + c.stage.vram;
    Pb pb(d, 4 + 2 * m2mf_tiled_words(lines));
    if (!pb.ok()) return no(d, "push buffer");
    pb.mthd(k3d, mSerialize, 0); // draws writing the source or reading the destination finish first
    if (staged) {
        m2mf_tiled(pb, ss.va, ss.wb, ss.h, sr.x * bpp, sr.y, stage_va, spitch, line, lines, true, ss.tile);
        m2mf_tiled(pb, ds.va, ds.wb, ds.h, dr.x * bpp, dr.y, stage_va, spitch, line, lines, false, ds.tile);
        c.stage_use = next_seq(d);
    } else if (ss.tiled) {
        m2mf_tiled(pb, ss.va, ss.wb, ss.h, sr.x * bpp, sr.y, ds.va, ds.pitch, line, lines, true, ss.tile);
    } else {
        m2mf_tiled(pb, ds.va, ds.wb, ds.h, dr.x * bpp, dr.y, ss.va, ss.pitch, line, lines, false, ds.tile);
    }
    pb.mthd(k3d, mSerialize, 0); // later draws see the result
    busy_add(d, ss.key, ss.bytes, false);
    busy_add(d, ds.key, ds.bytes, true);
    c.mem_dirty = true;
    return true;
}

// Conversions the 2D engine performs faithfully: none between differing formats except 8-bit RGBA orderings.
// raw: equal formats copy as raw texels of their size (texels wider than 4 bytes as 4-byte ones, mip_chain).
bool blit_formats(PipeFmt df, PipeFmt sf, bool raw, uint32_t& dfmt, uint32_t& sfmt) {
    const P::FmtInfo& fi = P::fmt_info(sf);
    if (raw && df == sf && !fi.compressed && fi.kind != P::kDepth && raw_2d_fmt(fi.bytes)) {
        dfmt = sfmt = raw_2d_fmt(fi.bytes > 4 ? 4 : fi.bytes);
        return true;
    }
    // the 2D engine neither decodes nor encodes sRGB (unfiltered copies within one sRGB format come as unorm)
    if (P::fmt_info(df).srgb || fi.srgb) return false;
    dfmt = tex_fmt(df).rt, sfmt = tex_fmt(sf).rt;
    if (!nv::g80::surf_2d(dfmt) || !nv::g80::surf_2d(sfmt)) return false;
    if (dfmt == sfmt) return true;
    auto rgba8 = [](PipeFmt f) {
        const P::FmtInfo& fi = P::fmt_info(f);
        return fi.comps == 4 && fi.bytes == 4 && fi.kind == P::kUnorm && !fi.compressed;
    };
    return rgba8(df) && rgba8(sf) && !nv::g80::noconv_2d(dfmt) && !nv::g80::noconv_2d(sfmt);
}

// Zeta memory drawn as a colour target and back: the GPU finishes the draws in the other mode first (Mesa nv50_blit_3d)
bool zs_serialize(Device& d) {
    Pb pb(d, 2);
    if (!pb.ok()) return no(d, "push buffer");
    pb.mthd(k3d, mSerialize, 0);
    return true;
}

bool zs_convert(FbDev* self, const P::Surface& dst, const P::Rect& area, const P::Surface& src, const float c0[4],
                uint8_t cmask, abi::PipeFilter filter);

// Draws the source as a texture into area of the destination (Mesa nv50_blit_3d): unnormalized coordinates
// c0.xy * pixel centre + c0.zw, mirrored by negative scales; depth texels as their colour view, cmask per channel.
// Multisampled depth destinations take the value in every sample, drawn in place (rt_view).
bool blit_draw(FbDev* self, const P::Surface& dst, const P::Rect& area, const P::Surface& src, const float c0[4],
               abi::PipeFilter filter, uint8_t cmask) {
    Device& d = dev(self);
    P::Surface dv = dst, sv = src;
    const bool zs = P::fmt_info(dst.fmt).kind == P::kDepth || P::fmt_info(src.fmt).kind == P::kDepth;
    const bool zms = zs && dst.samples > 1;
    if (zs) {
        if (dst.fmt != src.fmt || src.samples > 1 || (sv.fmt = zs_view(dst.fmt)) == PipeFmt::kNone)
            return no(d, "blit formats dst<<8|src", ev(dst.fmt) << 8 | ev(src.fmt));
        // zeta storage and filtered depth are sampled in the depth format
        if (placed(src) || placed(dst) || filter != abi::PipeFilter::kNearest)
            return zs_convert(self, dst, area, src, c0, cmask, filter);
        if (!zms) dv.fmt = sv.fmt;
        // the newest texels may be in zeta or colour copies; the result lands in the pitch surfaces
        resolve(d, d.scanout_vram + src.mem.vram, src.mem.size);
        if (!zms) resolve(d, d.scanout_vram + dst.mem.vram, dst.mem.size);
        else if (!zs_serialize(d)) return false;
    }
    const P::FmtInfo &df = P::fmt_info(rt_view(dv.fmt)), &sf = P::fmt_info(sv.fmt);
    // sRGB sources decode in the TIC and sRGB targets encode, so filtering is linear (sw_pipe_blit_region)
    // a driver-layout slice is laid out as a single-level texture of its size
    const BlSlice so = !placed(src) ? BlSlice{} : native_slice(d, src);
    if (placed(src) && (!so.va || src.samples > 1)) return no(d, "blit source in a driver layout");
    if (df.kind == P::kDepth || sf.kind == P::kDepth || P::fmt_is_integer(dv.fmt) != P::fmt_is_integer(sv.fmt))
        return no(d, "blit formats dst<<8|src", ev(dst.fmt) << 8 | ev(src.fmt));
    Prog *vp = blit_vp(d), *fp = blit_fp(d);
    if (!vp || !fp) return no(d, "blit programs");
    P::State st;
    st.ncolor = 1, st.color[0] = dv;
    st.blend[0].color_mask = cmask;
    st.vp = {static_cast<float>(area.x), static_cast<float>(area.y), static_cast<float>(area.w), static_cast<float>(area.h), 0, 1};
    st.scissor_en = true, st.scissor = area;
    st.vs = reinterpret_cast<P::Shader*>(vp), st.fs = reinterpret_cast<P::Shader*>(fp);
    P::TexBinding& tb = st.tex[1][0];
    tb.tex.mem = sv.mem, tb.tex.fmt = sv.fmt, tb.tex.width = sv.width, tb.tex.height = sv.height, tb.tex.pitch = sv.pitch;
    if (placed(src)) {
        tb.tex.mem = {sv.mem.vram + so.off, sv.mem.size - so.off}, tb.tex.target = abi::PipeTexTarget::kRect, tb.tex.driver_layout = true;
        tb.tex.tiling = src.tiling, tb.tex.pitch = 0;
    }
    tb.samp.wrap[0] = tb.samp.wrap[1] = tb.samp.wrap[2] = abi::PipeWrap::kClampToEdge;
    tb.samp.min = tb.samp.mag = filter, tb.samp.mip = abi::PipeMipFilter::kNone, tb.samp.unnormalized = true;
    st.cb[1][0].cpu = reinterpret_cast<const uint8_t*>(c0), st.cb[1][0].bytes = 16;
    P::Draw draw;
    draw.count = 3;
    if (!pipe_draw(self, st, draw)) return false;
    if (zms) return zs_serialize(d);
    if (zs) resolve_colour(d, d.scanout_vram + dst.mem.vram, dst.mem.size);
    return true;
}

// Format conversions the 2D engine lacks, and copies within a depth format, draw (blit_draw).
bool blit_3d(FbDev* self, const P::Surface& dst, const P::Rect& dr, const P::Surface& src, const P::Rect& sr,
             abi::PipeFilter filter, bool mirror_x, bool mirror_y, uint8_t cmask = 0xf) {
    const float kx = static_cast<float>(sr.w) / static_cast<float>(dr.w), ky = static_cast<float>(sr.h) / static_cast<float>(dr.h);
    const float c0[4] = {mirror_x ? -kx : kx, mirror_y ? -ky : ky,
                         mirror_x ? static_cast<float>(sr.x + sr.w) + static_cast<float>(dr.x) * kx : static_cast<float>(sr.x) - static_cast<float>(dr.x) * kx,
                         mirror_y ? static_cast<float>(sr.y + sr.h) + static_cast<float>(dr.y) * ky : static_cast<float>(sr.y) - static_cast<float>(dr.y) * ky};
    const bool near = filter == abi::PipeFilter::kNearest; // edge ties on the upper texel, as pipe_blit_region
    const float biased[4] = {c0[0], c0[1], c0[2] + (near ? 0.25f / static_cast<float>(dr.w) : 0.0f),
                             c0[3] + (near ? 0.25f / static_cast<float>(dr.h) : 0.0f)};
    return blit_draw(self, dst, dr, src, biased, filter, cmask);
}

// Destination span of one axis of a region blit: the edge pair clipped to [lo, lo + n) and the surface, then to the
// pixels whose source position (centre mapped as sw_pipe_blit_region does) falls inside the source.
bool region_span(int32_t d0, int32_t d1, int32_t s0, int32_t s1, uint32_t lo, uint32_t n, uint32_t dim, uint32_t sdim,
                 uint32_t& p0, uint32_t& p1, float& scale, float& off) {
    int64_t x0 = d0 < d1 ? d0 : d1, x1 = d0 < d1 ? d1 : d0;
    if (x0 < lo) x0 = lo;
    if (x1 > int64_t{lo} + n) x1 = int64_t{lo} + n;
    if (x1 > dim) x1 = dim;
    if (x0 < 0) x0 = 0;
    const double k = double(int64_t{s1} - s0) / double(int64_t{d1} - d0);
    auto in = [&](int64_t p) {
        const double s = s0 + (double(p) + 0.5 - d0) * k;
        return s >= 0.0 && s < double(sdim);
    };
    while (x0 < x1 && !in(x0)) ++x0;
    while (x1 > x0 && !in(x1 - 1)) --x1;
    p0 = static_cast<uint32_t>(x0), p1 = static_cast<uint32_t>(x1);
    scale = static_cast<float>(k), off = static_cast<float>(s0 - d0 * k);
    return x0 < x1;
}

bool ms_blit_region(FbDev* self, const P::Surface& dst, const P::Surface& src, const P::Blit& b);

// Depth blits between depth formats (Mesa nv50_blit_3d ZS modes): the source sampled as depth (and stencil through a
// kSwzStencil view), packed by zs_fp into the colour view of the destination; nearest c0 mapping as blit_draw.
// Destinations in a driver layout or multisampled are drawn in place in their zeta storage type (rt_view).
bool zs_convert(FbDev* self, const P::Surface& dst, const P::Rect& area, const P::Surface& src, const float c0[4],
                uint8_t cmask, abi::PipeFilter filter) {
    Device& d = dev(self);
    P::Surface dv = dst;
    const bool stencil = P::fmt_has_stencil(dst.fmt) && P::fmt_has_stencil(src.fmt);
    const bool inplace = placed(dst) || dst.samples > 1;
    const BlSlice so = placed(src) ? native_slice(d, src) : BlSlice{};
    if (zs_view(dst.fmt) == PipeFmt::kNone || (placed(src) && !so.va) || src.samples > 1)
        return no(d, "depth conversion formats dst<<8|src", ev(dst.fmt) << 8 | ev(src.fmt));
    Prog *vp = blit_vp(d), *fp = zs_fp(d, dst.fmt, stencil, inplace);
    if (!vp || !fp) return no(d, "blit programs");
    resolve(d, d.scanout_vram + src.mem.vram, src.mem.size);
    if (!inplace) dv.fmt = zs_view(dst.fmt), resolve(d, d.scanout_vram + dst.mem.vram, dst.mem.size);
    else if (!zs_serialize(d)) return false;
    P::State st;
    st.ncolor = 1, st.color[0] = dv;
    st.blend[0].color_mask = cmask;
    st.vp = {static_cast<float>(area.x), static_cast<float>(area.y), static_cast<float>(area.w), static_cast<float>(area.h), 0, 1};
    st.scissor_en = true, st.scissor = area;
    st.vs = reinterpret_cast<P::Shader*>(vp), st.fs = reinterpret_cast<P::Shader*>(fp);
    for (uint32_t u = 0; u < (stencil ? 2u : 1u); ++u) {
        P::TexBinding& tb = st.tex[1][u];
        tb.tex.mem = src.mem, tb.tex.fmt = src.fmt, tb.tex.width = src.width, tb.tex.height = src.height;
        tb.tex.pitch = src.pitch;
        if (placed(src)) // the slice as a single-level texture of its size (blit_draw)
            tb.tex.mem = {src.mem.vram + so.off, src.mem.size - so.off}, tb.tex.target = abi::PipeTexTarget::kRect,
            tb.tex.driver_layout = true, tb.tex.pitch = 0;
        if (u) tb.tex.swizzle[0] = nv::g80::kSwzStencil;
        tb.samp.wrap[0] = tb.samp.wrap[1] = tb.samp.wrap[2] = abi::PipeWrap::kClampToEdge;
        tb.samp.min = tb.samp.mag = u ? abi::PipeFilter::kNearest : filter; // depth filters, stencil does not
        tb.samp.mip = abi::PipeMipFilter::kNone, tb.samp.unnormalized = true;
    }
    st.cb[1][0].cpu = reinterpret_cast<const uint8_t*>(c0), st.cb[1][0].bytes = 16;
    P::Draw draw;
    draw.count = 3;
    if (!pipe_draw(self, st, draw)) return false;
    if (inplace) return zs_serialize(d);
    resolve_colour(d, d.scanout_vram + dst.mem.vram, dst.mem.size);
    return true;
}

// Region blits the 2D engine path cannot do (gpu-srv driver_region_blit): single depth/stencil aspects and depth
// copies through colour views with channel masks, and clipped scaled colour blits, drawn with a scissor.
bool pipe_blit_region(FbDev* self, const P::Surface& dst, const P::Surface& src, const P::Blit& b) {
    const bool zs = b.mask & (abi::kPipeBlitDepth | abi::kPipeBlitStencil);
    if (dst.samples > 1 || src.samples > 1) return ms_blit_region(self, dst, src, b);
    uint8_t cmask = 0xf;
    if (zs) {
        // scaled linear blits filter the depth values (mipmaps), stencil has no filter;
        // between depth formats the depth converts and the stencil copies (both formats need stencil for it)
        if (zs_view(dst.fmt) == PipeFmt::kNone || zs_view(src.fmt) == PipeFmt::kNone ||
            (dst.fmt != src.fmt && (b.mask & abi::kPipeBlitStencil) &&
             (!P::fmt_has_stencil(dst.fmt) || !P::fmt_has_stencil(src.fmt))) ||
            (b.filter == abi::PipeFilter::kLinear && !P::unscaled(b) && (b.mask & abi::kPipeBlitStencil)))
            return no(dev(self), "depth region blit formats dst<<8|src", ev(dst.fmt) << 8 | ev(src.fmt));
        if (dst.fmt == PipeFmt::kZ24UnormS8Uint) // depth in bytes 0-2, stencil in byte 3
            cmask = (b.mask & abi::kPipeBlitDepth ? 7 : 0) | (b.mask & abi::kPipeBlitStencil ? 8 : 0);
        else if (dst.fmt == PipeFmt::kZ32FloatS8X24Uint) // depth in word 0, stencil in word 1
            cmask = (b.mask & abi::kPipeBlitDepth ? 1 : 0) | (b.mask & abi::kPipeBlitStencil ? 2 : 0);
        else if (!(b.mask & abi::kPipeBlitDepth))
            return true;
    } else {
        // unscaled or unclipped blits go through pipe_blit and the 2D engine
        auto inside = [](int32_t a, int32_t z, uint32_t lo, uint32_t n, uint32_t dim) {
            const int32_t l = a < z ? a : z, h = a < z ? z : a;
            return l >= 0 && int64_t{l} >= lo && int64_t{h} <= int64_t{lo} + n && uint32_t(h) <= dim;
        };
        if (P::unscaled(b) || (inside(b.dst[0], b.dst[2], b.clip.x, b.clip.w, dst.width) &&
                               inside(b.dst[1], b.dst[3], b.clip.y, b.clip.h, dst.height) &&
                               inside(b.src[0], b.src[2], 0, src.width, src.width) &&
                               inside(b.src[1], b.src[3], 0, src.height, src.height)))
            return false;
    }
    if (b.dst[0] == b.dst[2] || b.dst[1] == b.dst[3] || b.src[0] == b.src[2] || b.src[1] == b.src[3]) return true;
    uint32_t x0, x1, y0, y1;
    float c0[4];
    if (!region_span(b.dst[0], b.dst[2], b.src[0], b.src[2], b.clip.x, b.clip.w, dst.width, src.width, x0, x1, c0[0], c0[2]) ||
        !region_span(b.dst[1], b.dst[3], b.src[1], b.src[3], b.clip.y, b.clip.h, dst.height, src.height, y0, y1, c0[1], c0[3]))
        return true;
    if (x1 - x0 > kMaxDim || y1 - y0 > kMaxDim) return false;
    const bool scaled = !P::unscaled(b);
    const abi::PipeFilter filter = !scaled ? abi::PipeFilter::kNearest : b.filter;
    // GL source positions are multiples of 1 / (2 * extent): a quarter of that keeps edge ties on the upper texel
    // (floor) against float rounding, and moves no other sample across an edge
    if (filter == abi::PipeFilter::kNearest) {
        c0[2] += 0.25f / static_cast<float>(b.dst[2] > b.dst[0] ? b.dst[2] - b.dst[0] : b.dst[0] - b.dst[2]);
        c0[3] += 0.25f / static_cast<float>(b.dst[3] > b.dst[1] ? b.dst[3] - b.dst[1] : b.dst[1] - b.dst[3]);
    }
    if (zs && dst.fmt != src.fmt) return zs_convert(self, dst, {x0, y0, x1 - x0, y1 - y0}, src, c0, cmask, filter);
    return blit_draw(self, dst, {x0, y0, x1 - x0, y1 - y0}, src, c0, filter, cmask);
}

// ---- blending of formats the hardware does not blend: beyond Mesa nv50, which leaves them unblended ----
// 16-bit normalized and 8-bit snorm targets render without blending (hw_blend). A blended draw renders into an
// RGBA32F shadow of each such target, copied in before and converted back after it: values clamp between draws.
// Only the viewport windows are copied, on the GPU. Hardware blending of these formats would make it unnecessary;
// RGBA16F storage would not, it cannot hold every 16-bit unorm value.

uint32_t shadow_mask(const P::State& st) {
    uint32_t m = 0;
    if (st.blend[0].logic) return 0;
    for (uint32_t i = 0; i < st.ncolor && i < P::kMaxTargets; ++i)
        if (blends(st, i) && !hw_blend(st.color[i].fmt)) m |= 1u << i;
    return m;
}

// RGBA32F pitch surface of target i's size, grown once the GPU is done with the old one
bool shadow_surface(Device& d, uint32_t i, const P::Surface& t, P::Surface& sh) {
    PipeCtx& c = ctx(d);
    const uint32_t pitch = (t.width * 16 + 63) & ~63u;
    const uint64_t bytes = uint64_t{pitch} * t.height;
    Mem& m = c.shadow[i];
    if (m.size < bytes) {
        if (m.size) {
            resolve(d, m.vram, m.size); // colour copies of the old shadow land before the memory goes
            wait_seq(d, c.shadow_use[i]);
            d.gpu_heap.release(m.vram, m.size);
        }
        m = d.alloc(d.gpu_heap, bytes, 0x100);
        if (m.size && m.vram < d.scanout_vram) d.gpu_heap.release(m.vram, m.size), m = {};
        if (!m.size) return false;
    }
    sh = {};
    sh.fmt = PipeFmt::kR32G32B32A32Float, sh.width = t.width, sh.height = t.height, sh.pitch = pitch;
    sh.mem = {m.vram - d.scanout_vram, bytes};
    return true;
}

bool shadow_copy(FbDev* self, const P::Surface& dst, const P::Rect& r, const P::Surface& src) {
    const float c0[4] = {1, 1, 0, 0};
    return blit_draw(self, dst, r, src, c0, abi::PipeFilter::kNearest, 0xf);
}

bool draw_shadowed(FbDev* self, P::State& st, const P::Draw& dr, uint32_t mask) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    P::State& ss = c.shadow_st;
    ss = st;
    bool snorm_only = true, all_unorm = true;
    for (uint32_t i = 0; i < st.ncolor; ++i)
        if (st.color[i].valid()) all_unorm = all_unorm && P::fmt_info(st.color[i].fmt).kind == P::kUnorm;
    // Only the union of the viewport windows can change
    uint32_t x0 = 8192, y0 = 8192, x1 = 0, y1 = 0;
    for (uint32_t i = 0; i < st.views; ++i) {
        const P::Rect r = view_window(P::view(st, i), 8192, 8192);
        if (!r.w || !r.h) continue;
        x0 = r.x < x0 ? r.x : x0, y0 = r.y < y0 ? r.y : y0;
        x1 = r.x + r.w > x1 ? r.x + r.w : x1, y1 = r.y + r.h > y1 ? r.y + r.h : y1;
    }
    P::Rect win[P::kMaxTargets];
    for (uint32_t m = mask; m; m &= m - 1) {
        const auto i = static_cast<uint32_t>(__builtin_ctz(m));
        const P::Surface& t = st.color[i];
        P::Surface sh;
        if (t.samples > 1 || t.layers > 1 || (placed(t) && !native_slice_va(d, t)))
            return no(d, "blend shadow of a multisampled or layered target", i);
        if (!shadow_surface(d, i, t, sh)) return no(d, "blend shadow memory", i);
        const uint32_t w1 = x1 < t.width ? x1 : t.width, h1 = y1 < t.height ? y1 : t.height;
        win[i] = {x0, y0, w1 > x0 ? w1 - x0 : 0, h1 > y0 ? h1 - y0 : 0};
        if (win[i].w && win[i].h && !shadow_copy(self, sh, win[i], t)) return false;
        const P::FmtInfo& fi = P::fmt_info(t.fmt);
        ss.color[i] = sh;
        ss.blend[i].color_mask &= static_cast<uint8_t>((1u << fi.comps) - 1); // missing components stay 0, 0, 1
        snorm_only = snorm_only && fi.kind == P::kSnorm;
    }
    // fixed-point targets clamp the constant and the source colour before blending (GL 4.6 section 17.3.6.1):
    // FRAG_COLOR_CLAMP to [0, 1] for unorm targets only, else the program clamps per target
    const float lo = snorm_only ? -1.0f : 0.0f;
    for (float& v : ss.blend_color) v = v < lo ? lo : v > 1.0f ? 1.0f : v;
    if (all_unorm) {
        ss.rs.flags |= abi::kPipeRsClampFragColor;
    } else if (st.fs) {
        for (uint32_t m = mask; m; m &= m - 1) {
            const auto i = static_cast<uint32_t>(__builtin_ctz(m));
            c.fp_clamp |= (P::fmt_info(st.color[i].fmt).kind == P::kSnorm ? 0x100u : 1u) << i;
        }
    }
    const bool drawn = draw_ok(dev(self), ss, dr) && draw_checked(self, ss, dr);
    c.fp_clamp = 0;
    if (!drawn) return false;
    st.so.vertices[0] = ss.so.vertices[0];
    for (uint32_t m = mask; m; m &= m - 1) {
        const auto i = static_cast<uint32_t>(__builtin_ctz(m));
        if (win[i].w && win[i].h && !shadow_copy(self, st.color[i], win[i], ss.color[i])) return false;
        c.shadow_use[i] = next_seq(d);
    }
    return true;
}

// Resolve (Mesa nv50_blit_3d with a multisampled source): the samples are a rectangle (w << sx) x (h << sy), so the
// bilinear filter at the corner shared by the 2 or 4 samples of a pixel averages them. Integer resolves take
// sample 0. Multisampled destinations receive each source sample under its own write mask.
bool ms_resolve(FbDev* self, const P::Surface& dst, const P::Rect& dr, const P::Surface& src, const P::Rect& sr,
                bool mirror_x, bool mirror_y) {
    Device& d = dev(self);
    const P::FmtInfo &df = P::fmt_info(dst.fmt), &sf = P::fmt_info(src.fmt);
    const bool integer = P::fmt_is_integer(src.fmt), nearest = integer || dst.samples > 1;
    MsShape ms;
    if (!ms_shape(src.samples, ms) || ms.sx > 1 || ms.sy > 1 || df.kind == P::kDepth || sf.kind == P::kDepth ||
        integer != P::fmt_is_integer(dst.fmt) || ms_vram(d, src) == ~0ull)
        return no(d, "resolve formats dst<<8|src", ev(dst.fmt) << 8 | ev(src.fmt));
    Prog *vp = blit_vp(d), *fp = blit_fp(d);
    if (!vp || !fp) return no(d, "blit programs");
    P::State st;
    st.ncolor = 1, st.color[0] = dst;
    st.vp = {static_cast<float>(dr.x), static_cast<float>(dr.y), static_cast<float>(dr.w), static_cast<float>(dr.h), 0, 1};
    st.scissor_en = true, st.scissor = dr;
    st.vs = reinterpret_cast<P::Shader*>(vp), st.fs = reinterpret_cast<P::Shader*>(fp);
    P::TexBinding& tb = st.tex[1][0];
    tb.tex.mem = src.mem, tb.tex.fmt = src.fmt, tb.tex.target = abi::PipeTexTarget::kRect;
    tb.tex.width = src.width, tb.tex.height = src.height, tb.tex.depth = src.depth, tb.tex.samples = src.samples;
    tb.tex.first_layer = src.layer, tb.tex.driver_layout = true;
    tb.samp.wrap[0] = tb.samp.wrap[1] = tb.samp.wrap[2] = abi::PipeWrap::kClampToEdge;
    tb.samp.min = tb.samp.mag = nearest ? abi::PipeFilter::kNearest : abi::PipeFilter::kLinear;
    tb.samp.mip = abi::PipeMipFilter::kNone, tb.samp.unnormalized = true;
    // sample space = (source pixel centre) << s; nearest sampling moves half a sample back onto sample 0
    const float kx = static_cast<float>(1u << ms.sx), ky = static_cast<float>(1u << ms.sy);
    const float ax = nearest ? 0.5f : 0.0f, ay = nearest && ms.sy ? 0.5f : 0.0f;
    const float fx = static_cast<float>(dr.x), fy = static_cast<float>(dr.y);
    const float bx = (mirror_x ? static_cast<float>(sr.x + sr.w) + fx : static_cast<float>(sr.x) - fx) * kx - ax;
    const float by = (mirror_y ? static_cast<float>(sr.y + sr.h) + fy : static_cast<float>(sr.y) - fy) * ky - ay;
    // A multisample conversion or mirror must preserve each sample, even when the texture uses nearest filtering.
    const uint32_t n = dst.samples > 1 ? dst.samples : 1;
    for (uint32_t i = 0; i < n; ++i) {
        const float c0[4] = {mirror_x ? -kx : kx, mirror_y ? -ky : ky,
                             bx + static_cast<float>(i & ((1u << ms.sx) - 1)), by + static_cast<float>(i >> ms.sx)};
        st.ms.mask = n > 1 ? 1u << i : ~0u;
        st.cb[1][0].cpu = reinterpret_cast<const uint8_t*>(c0), st.cb[1][0].bytes = sizeof(c0);
        P::Draw draw;
        draw.count = 3;
        if (!pipe_draw(self, st, draw)) return false;
    }
    return true;
}

// Depth resolve to sample 0 (aspects in cmask of the colour view, as pipe_blit_region): the samples are read in their
// zeta format and packed by zs_fp into the colour view of the depth destination, drawn in place in a driver layout.
// Multisampled destinations of the same sample count take one draw per sample, limited to it by the sample mask and
// drawn in place (rt_view).
bool zs_resolve(FbDev* self, const P::Surface& dst, const P::Rect& dr, const P::Surface& src, const P::Rect& sr,
                bool mirror_x, bool mirror_y, uint8_t cmask) {
    Device& d = dev(self);
    MsShape ms;
    P::Surface dv = dst;
    const bool zms = dst.samples > 1, inplace = zms || placed(dst);
    if (dst.fmt != src.fmt || (zms ? dst.samples != src.samples || ms_vram(d, dst) == ~0ull : placed(dst) && !native_slice_va(d, dst)) ||
        zs_view(dst.fmt) == PipeFmt::kNone || !ms_shape(src.samples, ms) || ms.sx > 1 || ms.sy > 1 ||
        ms_vram(d, src) == ~0ull)
        return no(d, "depth resolve formats dst<<8|src", ev(dst.fmt) << 8 | ev(src.fmt));
    Prog *vp = blit_vp(d), *fp = zs_fp(d, src.fmt, P::fmt_has_stencil(src.fmt), inplace);
    if (!vp || !fp) return no(d, "blit programs");
    if (!inplace) dv.fmt = zs_view(dst.fmt), resolve(d, d.scanout_vram + dst.mem.vram, dst.mem.size);
    else if (!zs_serialize(d)) return false;
    P::State st;
    st.ncolor = 1, st.color[0] = dv;
    st.blend[0].color_mask = cmask;
    st.vp = {static_cast<float>(dr.x), static_cast<float>(dr.y), static_cast<float>(dr.w), static_cast<float>(dr.h), 0, 1};
    st.scissor_en = true, st.scissor = dr;
    st.vs = reinterpret_cast<P::Shader*>(vp), st.fs = reinterpret_cast<P::Shader*>(fp);
    if (zms) st.rs.flags |= abi::kPipeRsMultisample;
    for (uint32_t u = 0; u < (P::fmt_has_stencil(src.fmt) ? 2u : 1u); ++u) {
        P::TexBinding& tb = st.tex[1][u];
        tb.tex.mem = src.mem, tb.tex.fmt = src.fmt, tb.tex.target = abi::PipeTexTarget::kRect;
        tb.tex.width = src.width, tb.tex.height = src.height, tb.tex.depth = src.depth, tb.tex.samples = src.samples;
        tb.tex.first_layer = src.layer, tb.tex.driver_layout = true;
        if (u) tb.tex.swizzle[0] = nv::g80::kSwzStencil;
        tb.samp.wrap[0] = tb.samp.wrap[1] = tb.samp.wrap[2] = abi::PipeWrap::kClampToEdge;
        tb.samp.min = tb.samp.mag = abi::PipeFilter::kNearest;
        tb.samp.mip = abi::PipeMipFilter::kNone, tb.samp.unnormalized = true;
    }
    // sample i of the source pixel at its centre in the sample rectangle (ms_shape), from the destination pixel centre
    const float kx = static_cast<float>(1u << ms.sx), ky = static_cast<float>(1u << ms.sy);
    const float fx = static_cast<float>(dr.x), fy = static_cast<float>(dr.y);
    const float bx = (mirror_x ? static_cast<float>(sr.x + sr.w) + fx : static_cast<float>(sr.x) - fx) * kx - 0.5f * kx + 0.5f;
    const float by = (mirror_y ? static_cast<float>(sr.y + sr.h) + fy : static_cast<float>(sr.y) - fy) * ky - 0.5f * ky + 0.5f;
    const uint32_t n = zms ? dst.samples : 1;
    for (uint32_t i = 0; i < n; ++i) {
        const float c0[4] = {mirror_x ? -kx : kx, mirror_y ? -ky : ky, bx + static_cast<float>(i & ((1u << ms.sx) - 1)),
                             by + static_cast<float>(i >> ms.sx)};
        st.ms.mask = zms ? 1u << i : ~0u;
        st.cb[1][0].cpu = reinterpret_cast<const uint8_t*>(c0), st.cb[1][0].bytes = sizeof(c0);
        P::Draw draw;
        draw.count = 3;
        if (!pipe_draw(self, st, draw)) return false;
    }
    if (inplace) return zs_serialize(d);
    resolve_colour(d, d.scanout_vram + dst.mem.vram, dst.mem.size);
    return true;
}

// One axis of an unscaled region blit clipped to [lo, hi) of the destination: start of the destination and source
// spans, their length, and whether the source runs backwards.
bool ms_span(int32_t d0, int32_t d1, int32_t s0, int32_t s1, int64_t lo, int64_t hi, uint32_t src_size, uint32_t& dst,
             uint32_t& src, uint32_t& n, bool& mirror) {
    const int64_t dl = d0 < d1 ? d0 : d1, dh = d0 < d1 ? d1 : d0, sl = s0 < s1 ? s0 : s1, sh = s0 < s1 ? s1 : s0;
    if (dh - dl != sh - sl) return false;
    mirror = (d0 > d1) != (s0 > s1);
    const int64_t a = dl > lo ? dl : lo, b = dh < hi ? dh : hi;
    if (a >= b) return n = 0, true;
    const int64_t first = mirror ? sl + (dh - b) : sl + (a - dl);
    if (first < 0 || first + (b - a) > src_size) return false;
    dst = static_cast<uint32_t>(a), src = static_cast<uint32_t>(first), n = static_cast<uint32_t>(b - a);
    return true;
}

// Multisampled depth and wide colour copies within one format: M2MF moves the sample rectangle out to the linear staging buffer and
// back (Mesa nv50_resource_copy_region; the 2D engine traps in ZF32_X24S8 pages)
bool ms_raw_copy(Device& d, const P::Surface& dst, const P::Rect& dr, const P::Surface& src, const P::Rect& sr,
                const MsShape& ms) {
    PipeCtx& c = ctx(d);
    const uint32_t bpp = P::fmt_info(src.fmt).bytes, line = (dr.w << ms.sx) * bpp, lines = dr.h << ms.sy;
    const uint32_t pitch = (line + 63) & ~63u;
    const uint64_t dva = ms_va(d, dst), sva = ms_va(d, src);
    if (!dva || !sva) return no(d, "multisampled view");
    if (!stage_reserve(d, c, uint64_t{pitch} * lines)) return no(d, "blit staging memory");
    const uint64_t stage_va = kVmBase + c.stage.vram;
    auto wb = [&](const P::Surface& s) { return (((s.width << ms.sx) * bpp) + 63) & ~63u; };
    auto hb = [&](const P::Surface& s) { return ((s.height << ms.sy) + 3) & ~3u; };
    Pb pb(d, 4 + 2 * m2mf_tiled_words(lines));
    if (!pb.ok()) return no(d, "push buffer");
    pb.mthd(k3d, mSerialize, 0);
    m2mf_tiled(pb, sva, wb(src), hb(src), (sr.x << ms.sx) * bpp, sr.y << ms.sy, stage_va, pitch, line, lines, true);
    m2mf_tiled(pb, dva, wb(dst), hb(dst), (dr.x << ms.sx) * bpp, dr.y << ms.sy, stage_va, pitch, line, lines, false);
    pb.mthd(k3d, mSerialize, 0);
    c.stage_use = next_seq(d);
    busy_add(d, ms_vram(d, src), ms_layer_bytes(src.fmt, src.width, src.height, ms), false);
    busy_add(d, ms_vram(d, dst), ms_layer_bytes(dst.fmt, dst.width, dst.height, ms), true);
    c.mem_dirty = true;
    return true;
}

// Multisampled to multisampled copy of one sample count and texel size: the 2D engine copies the sample rectangles
// (Mesa nv50_resource_copy_region shifts the coordinates by ms_x / ms_y). Conversions and mirrors draw.
bool ms_copy(FbDev* self, const P::Surface& dst, const P::Rect& dr, const P::Surface& src, const P::Rect& sr, bool mx,
             bool my) {
    Device& d = dev(self);
    MsShape ms;
    const P::FmtInfo &df = P::fmt_info(dst.fmt), &sf = P::fmt_info(src.fmt);
    const uint32_t fmt = sf.bytes <= 8 ? raw_2d_fmt(sf.bytes) : 0;
    const uint64_t dv = ms_vram(d, dst), sv = ms_vram(d, src);
    const bool zs = df.kind == P::kDepth || sf.kind == P::kDepth;
    if (dst.samples != src.samples || !ms_shape(src.samples, ms) || dv == ~0ull || sv == ~0ull ||
        (zs && (dst.fmt != src.fmt || mx || my)))
        return no(d, "multisampled to multisampled blit dst<<8|src", ev(dst.fmt) << 8 | ev(src.fmt));
    if (zs || (!fmt && dst.fmt == src.fmt && !mx && !my)) return ms_raw_copy(d, dst, dr, src, sr, ms);
    if (dst.fmt != src.fmt || mx || my) return ms_resolve(self, dst, dr, src, sr, mx, my);
    const uint64_t dva = ms_va(d, dst), sva = ms_va(d, src);
    if (!dva || !sva) return no(d, "multisampled view");
    const Surf2d ds{dva, 0, dst.width << ms.sx, dst.height << ms.sy, true, fmt};
    const Surf2d ss{sva, 0, src.width << ms.sx, src.height << ms.sy, true, fmt};
    Pb pb(d, kCopyWords);
    if (!pb.ok()) return no(d, "push buffer");
    copy_rect(pb, ds, ss, dr.x << ms.sx, dr.y << ms.sy, sr.x << ms.sx, sr.y << ms.sy, dr.w << ms.sx, dr.h << ms.sy);
    busy_add(d, sv, ms_layer_bytes(src.fmt, src.width, src.height, ms), false);
    busy_add(d, dv, ms_layer_bytes(dst.fmt, dst.width, dst.height, ms), true);
    ctx(d).mem_dirty = true;
    return true;
}

// Region blits with multisampled surfaces: resolves, copies between multisampled surfaces and single-sampled sources
// drawn into every sample (depth into its zeta storage type in place, rt_view)
bool ms_blit_region(FbDev* self, const P::Surface& dst, const P::Surface& src, const P::Blit& b) {
    Device& d = dev(self);
    const bool zs = b.mask != abi::kPipeBlitColor;
    // whole depth texels copy, single aspects resolve through channel masks of the colour view
    uint8_t cmask = 0xf;
    if (zs && dst.fmt == PipeFmt::kZ24UnormS8Uint)
        cmask = (b.mask & abi::kPipeBlitDepth ? 7 : 0) | (b.mask & abi::kPipeBlitStencil ? 8 : 0);
    else if (zs && dst.fmt == PipeFmt::kZ32FloatS8X24Uint)
        cmask = (b.mask & abi::kPipeBlitDepth ? 1 : 0) | (b.mask & abi::kPipeBlitStencil ? 2 : 0);
    else if (zs && !(b.mask & abi::kPipeBlitDepth))
        return true;
    P::Rect dr, sr;
    bool mx, my;
    const int64_t cx1 = int64_t{b.clip.x} + b.clip.w < dst.width ? int64_t{b.clip.x} + b.clip.w : dst.width;
    const int64_t cy1 = int64_t{b.clip.y} + b.clip.h < dst.height ? int64_t{b.clip.y} + b.clip.h : dst.height;
    if (!ms_span(b.dst[0], b.dst[2], b.src[0], b.src[2], b.clip.x, cx1, src.width, dr.x, sr.x, dr.w, mx) ||
        !ms_span(b.dst[1], b.dst[3], b.src[1], b.src[3], b.clip.y, cy1, src.height, dr.y, sr.y, dr.h, my))
        return no(d, "multisampled blit rectangles");
    if (!dr.w || !dr.h) return true;
    sr.w = dr.w, sr.h = dr.h;
    // whole unmirrored texels between samples copy (M2MF), aspects and mirrors draw per sample
    if (zs && src.samples > 1 && (dst.samples < 2 || cmask != 0xf || mx || my))
        return zs_resolve(self, dst, dr, src, sr, mx, my, cmask);
    if (dst.samples > 1 && src.samples > 1) return ms_copy(self, dst, dr, src, sr, mx, my);
    if (zs) return blit_3d(self, dst, dr, src, sr, abi::PipeFilter::kNearest, mx, my, cmask);
    if (src.samples > 1) return ms_resolve(self, dst, dr, src, sr, mx, my);
    return blit_3d(self, dst, dr, src, sr, abi::PipeFilter::kNearest, mx, my);
}

bool pipe_blit(FbDev* self, const P::Surface& dst, const P::Rect& dr, const P::Surface& src, const P::Rect& sr,
               abi::PipeFilter filter, bool mirror_x, bool mirror_y) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    uint32_t dfmt, sfmt;
    if (!dr.w || !dr.h || !sr.w || !sr.h) return true;
    if (dr.w > kMaxDim || dr.h > kMaxDim) return no(d, "blit size");
    const uint32_t sb = P::fmt_info(src.fmt).bytes, db = P::fmt_info(dst.fmt).bytes;
    // Equal formats copy raw: texels of 8 bytes as two 4-byte texels, 16-byte texels between pitch surfaces as four
    // (mip_chain), to or from the BLOCKLINEAR_128 window of a native 3D slice as RGBA32_FLOAT; scaled or mirrored
    // ones draw (blit_3d)
    const bool plain = dr.w == sr.w && dr.h == sr.h && !mirror_x && !mirror_y;
    const bool raw = (plain || (filter == abi::PipeFilter::kNearest && sb <= 4)) && sb <= 8;
    const uint32_t k = sb == 16 && !placed(src) && !placed(dst) ? 4u : raw && sb == 8 && src.fmt == dst.fmt ? 2u : 1u;
    // sRGB texels copy raw as their linear format unless they are filtered (decoded first, as sw_pipe_blit_region)
    PipeFmt cf = dst.fmt;
    if (dst.fmt == src.fmt && P::fmt_info(cf).srgb &&
        (filter == abi::PipeFilter::kNearest || (dr.w == sr.w && dr.h == sr.h)))
        cf = cf == PipeFmt::kB8G8R8A8Srgb ? PipeFmt::kB8G8R8A8Unorm : cf == PipeFmt::kR8G8B8A8Srgb ? PipeFmt::kR8G8B8A8Unorm : cf;
    // depth in a driver layout as well: its zeta storage types take no 2D copies (zeta_m2mf), others draw (blit_3d)
    if ((sb == 16 || zeta_fmt(dst.fmt) != kZetaFmtNone) && plain && dst.fmt == src.fmt && (placed(src) || placed(dst))) {
        if (raw_copy_ok(d, dst, dr, src, sr)) return raw_copy(d, dst, dr, src, sr);
        // rows past the M2MF limit: RGBA32_FLOAT on the 2D engine for every 16-byte format, as Mesa nv50_2d_format
        if (sb == 16) cf = PipeFmt::kR32G32B32A32Float;
    }
    if (!blit_formats(cf, cf == dst.fmt ? src.fmt : cf, raw, dfmt, sfmt) ||
        (sb == 16 && (dr.w != sr.w || dr.h != sr.h || mirror_x || mirror_y || dr.w * k > kMaxDim)) ||
        (k == 2 && (!plain || dr.w * k > kMaxDim)))
        return blit_3d(self, dst, dr, src, sr, filter, mirror_x, mirror_y);
    if (k > 1) dfmt = sfmt = kFmtBgra8;
    const uint32_t spitch = (sr.w * sb + 63) & ~63u, dpitch = (dr.w * db + 63) & ~63u;
    const uint64_t soff = 0, doff = (uint64_t{spitch} * sr.h + 0xff) & ~uint64_t{0xff};
    Surf2d dv, sv;
    CSurf *dcs, *scs;
    const View svk = blit_view(d, src, sr, sfmt, sv, scs), dvk = blit_view(d, dst, dr, dfmt, dv, dcs);
    if (svk == View::kFail || dvk == View::kFail) return no(d, "blit surface view");
    if ((svk == View::kStaged || dvk == View::kStaged) && !stage_reserve(d, c, doff + uint64_t{dpitch} * dr.h))
        return no(d, "blit staging memory");
    if (k > 1 && ((sv.w *= k) > kMaxDim || (dv.w *= k) > kMaxDim)) return no(d, "blit size");
    const uint64_t dkey = d.scanout_vram + dst.mem.vram, skey = d.scanout_vram + src.mem.vram;
    const uint64_t stage_va = kVmBase + c.stage.vram;
    P::Rect s2 = sr, d2 = dr;
    if (svk == View::kStaged) sv = {stage_va + soff, spitch, sr.w * k, sr.h, false, sfmt}, s2.x = s2.y = 0;
    if (dvk == View::kStaged) dv = {stage_va + doff, dpitch, dr.w * k, dr.h, false, dfmt}, d2.x = d2.y = 0;
    s2.x *= k, s2.w *= k, d2.x *= k, d2.w *= k;
    // A pitch destination changes behind its clean copies and the padded and mip copies of textures
    if (!dcs && !placed(dst)) csurf_dirty(d, dkey + uint64_t{dr.y} * dst.pitch, uint64_t{dr.h} * dst.pitch);
    nv::g80::BlitSpan xs[2], ys[2];
    const bool scaled = dr.w != sr.w || dr.h != sr.h, near = filter == abi::PipeFilter::kNearest;
    const uint32_t nx = nv::g80::blit_axis(d2.x, d2.w, s2.x, s2.w, mirror_x, near, xs),
                   ny = nv::g80::blit_axis(d2.y, dr.h, s2.y, sr.h, mirror_y, near, ys);
    Pb pb(d, 2 * kSurf2dWords + 6 * 2 + 2 + 4 * 13 + m2mf_words(sr.h) + m2mf_words(dr.h));
    if (!pb.ok()) return no(d, "push buffer");
    pb.mthd(k3d, mSerialize, 0); // draws writing the source or reading the destination finish first
    if (svk == View::kStaged) {
        m2mf_rect(pb, stage_va + soff, spitch, kVmBase + skey + uint64_t{sr.y} * src.pitch + uint64_t{sr.x} * sb,
                  src.pitch, sr.w * sb, sr.h);
        pb.mthd(k3d, mSerialize, 0);
    }
    surf2d(pb, k2dDstFormat, dv);
    surf2d(pb, k2dDstFormat + 0x30, sv);
    pb.mthd(k2d, mSerialize, 0);
    pb.mthd(k2d, 0x088c, scaled && filter == abi::PipeFilter::kLinear ? 0x10 : 0); // BLIT_CONTROL, centre origin
    for (uint32_t j = 0; j < ny; ++j)
        for (uint32_t i = 0; i < nx; ++i) {
            const nv::g80::BlitSpan &x = xs[i], &y = ys[j];
            const auto lo = [](int64_t v) { return static_cast<uint32_t>(v); };
            const auto hi = [](int64_t v) { return static_cast<uint32_t>(static_cast<uint64_t>(v) >> 32); };
            pb.mthd(k2d, 0x08b0, x.d0, y.d0, x.n, y.n, lo(x.step), hi(x.step), lo(y.step), hi(y.step), lo(x.o), hi(x.o),
                    lo(y.o), hi(y.o));
        }
    pb.mthd(k2d, mSerialize, 0);
    if (dvk == View::kStaged) {
        pb.mthd(k3d, mSerialize, 0);
        m2mf_rect(pb, kVmBase + dkey + uint64_t{dr.y} * dst.pitch + uint64_t{dr.x} * db, dst.pitch, stage_va + doff,
                  dpitch, dr.w * db, dr.h);
    }
    pb.mthd(k3d, mSerialize, 0); // later draws see the result
    if (svk == View::kStaged || dvk == View::kStaged) c.stage_use = next_seq(d);
    if (scs) scs->last_use = next_seq(d);
    else busy_add(d, skey + uint64_t{sr.y} * src.pitch, uint64_t{sr.h} * src.pitch, false);
    if (dcs) dcs->last_use = next_seq(d);
    else busy_add(d, dkey + uint64_t{dr.y} * dst.pitch, uint64_t{dr.h} * dst.pitch, true);
    c.mem_dirty = true;
    return true;
}

uint64_t pipe_tex_size(FbDev* self, const P::Texture& t) {
    if (t.samples > 1)
        return ms_tex_ok(t.width, t.height, t.fmt, t.samples) && t.levels == 1 &&
                       (t.target == abi::PipeTexTarget::k2D || t.target == abi::PipeTexTarget::k2DArray)
                   ? ms_size_of(t)
                   : 0;
    return native_ok(dev(self), t) ? bl_size(bl_dims(t)) : 0;
}

// Depth BOs without a typed texture (windows, renderbuffers): one block-linear level in their zeta storage type
uint64_t pipe_zs_size(FbDev* self, PipeFmt fmt, uint32_t width, uint32_t height, uint32_t) {
    if (!dev(self).tiling || zeta_fmt(fmt) == kZetaFmtNone || !width || !height || width > 8192 || height > 8192) return 0;
    return bl_size({width, height, 1, 1, P::fmt_info(fmt).bytes, false});
}

// Block-linear slice of a driver-layout texture holding the region, false if it is outside
bool tex_slice(const Device& d, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w,
               uint32_t h, BlSlice& o) {
    const BlDims b = bl_dims(t);
    if (!native_fmt(t) || level >= t.levels || layer >= (b.d3 ? mip(t.depth, level) : t.depth) || !w || !h ||
        uint64_t{x} + w > mip(t.width, level) || uint64_t{y} + h > mip(t.height, level) || bl_size(b) > t.mem.size ||
        !in_fb(d, t.mem.vram, t.mem.size) || ((d.scanout_vram + t.mem.vram) & 0xff))
        return false;
    BlLevel lv;
    o.off = bl_offset(b, level, layer, lv), o.pitch = lv.pitch, o.rows = lv.rows, o.tile = lv.tile;
    o.va = bl_base(t.fmt) + d.scanout_vram + t.mem.vram + o.off;
    return true;
}

// Rows staged in the streaming ring, then copied by the 2D engine into the block-linear slice (as mip_chain).
bool pipe_tex_write(FbDev* self, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y,
                    uint32_t w, uint32_t h, const void* data) {
    Device& d = dev(self);
    Accel& a = *d.accel;
    // 8-byte texels as 4-byte texels of their bytes (mip_chain); 16-byte ones as RGBA32_FLOAT into the
    // BLOCKLINEAR_128 window, which takes only 16-byte formats (envytools g80-surface)
    const uint32_t bpp = P::fmt_info(t.fmt).bytes, cb = bpp > 4 && bpp < 16 ? 4u : bpp, k = bpp / cb, fmt = raw_2d_fmt(cb);
    BlSlice o;
    if (!tex_slice(d, t, level, layer, x, y, w, h, o)) return false;
    const Surf2d dst{o.va, 0, mip(t.width, level) * k, mip(t.height, level), true, fmt, o.tile};
    const uint32_t row = w * bpp, pitch = (row + 63) & ~63u;
    const auto* src = static_cast<const uint8_t*>(data);
    // depth goes on M2MF, the 2D engine traps in ZF32_X24S8 pages (zeta_m2mf)
    const bool zeta = zeta_fmt(t.fmt) != kZetaFmtNone;
    auto rows_in = [&](uint64_t from, uint32_t done, uint32_t n) {
        Pb pb(d, zeta ? 4 + m2mf_tiled_words(n) : kCopyWords);
        if (!pb.ok()) return false;
        if (zeta) { // as raw_copy: draws reading the level finish first, later ones see the rows
            pb.mthd(k3d, mSerialize, 0);
            m2mf_tiled(pb, o.va, o.pitch, o.rows, x * bpp, y + done, from, pitch, row, n, false, o.tile);
            pb.mthd(k3d, mSerialize, 0);
        } else {
            copy_rect(pb, dst, {from, pitch, w * k, n, false, fmt}, x * k, y + done, 0, 0, w * k, n);
        }
        return true;
    };
    // Rows fill staging slots with wide stores; the 2D engine copies each slot into the block-linear level
    if (stage_map(d) && pitch <= Staging::kSlotBytes) {
        const uint32_t per = Staging::kSlotBytes / pitch;
        for (uint32_t done = 0; done < h;) {
            const uint32_t n = h - done < per ? h - done : per;
            uint32_t off;
            uint8_t* cpu;
            if (!stage_slot(d, off, cpu)) return false;
            for (uint32_t r = 0; r < n; ++r) __builtin_memcpy(cpu + r * pitch, src + uint64_t{done + r} * row, row);
            if (!rows_in(kVmSysBase + off, done, n)) return false;
            if (!stage_used(d, n * pitch)) return false;
            done += n;
        }
        ++d.stage.stats.tex;
        return true;
    }
    const uint32_t per = static_cast<uint32_t>(a.vtx.seg_bytes()) / pitch;
    if (!per) return false;
    for (uint32_t done = 0; done < h;) {
        const uint32_t n = h - done < per ? h - done : per;
        uint64_t stage;
        if (!a.vtx.alloc(d, uint64_t{pitch} * n, 256, stage)) return false;
        for (uint32_t r = 0; r < n; ++r) {
            volatile uint8_t* p = d.bar1 + stage + uint64_t{r} * pitch;
            const uint8_t* q = src + uint64_t{done + r} * row;
            uint32_t i = 0;
            for (; i + 4 <= row; i += 4) {
                uint32_t v;
                __builtin_memcpy(&v, q + i, 4);
                *reinterpret_cast<volatile uint32_t*>(p + i) = v;
            }
            for (; i < row; ++i) p[i] = q[i];
        }
        if (!rows_in(kVmBase + stage, done, n)) return false;
        a.vtx.used(d, stage, uint64_t{pitch} * n);
        done += n;
    }
    return true;
}

// Ordered after submitted work: the rows come back through the readback buffer as exact bytes
bool pipe_tex_read(FbDev* self, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w,
                   uint32_t h, void* data) {
    Device& d = dev(self);
    const uint32_t bpp = P::fmt_info(t.fmt).bytes, cb = bpp > 4 && bpp < 16 ? 4u : bpp;
    BlSlice o;
    if (!tex_slice(d, t, level, layer, x, y, w, h, o)) return false;
    return stage_read_tiled(d, o.va, o.pitch, o.rows, o.tile, x * bpp, y, w * bpp, h, raw_2d_fmt(cb), cb,
                            static_cast<uint8_t*>(data));
}

// Region of a driver-layout level to or from rows in VRAM on M2MF, in order with the queued work. Single aspects of
// packed depth/stencil stay with gpu-srv (pipe_tex_read / pipe_tex_write).
bool pipe_tex_copy(FbDev* self, const P::Texture& t, uint32_t level, uint32_t layer, const P::Rect& r, uint32_t aspect,
                   uint64_t vram_off, uint32_t pitch, bool to_mem) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    const uint32_t bpp = P::fmt_info(t.fmt).bytes, row = r.w * bpp;
    BlSlice o;
    if (aspect || !tex_slice(d, t, level, layer, r.x, r.y, r.w, r.h, o) || o.pitch > kM2mfTiledRow || pitch < row ||
        !in_fb(d, vram_off, uint64_t{pitch} * (r.h - 1) + row))
        return false;
    const uint64_t mem = d.scanout_vram + vram_off, bytes = uint64_t{pitch} * (r.h - 1) + row;
    resolve(d, mem, bytes);
    if (to_mem) csurf_dirty(d, mem, bytes);
    Pb pb(d, 4 + m2mf_tiled_words(r.h));
    if (!pb.ok()) return false;
    pb.mthd(k3d, mSerialize, 0); // draws writing the level or reading the rows finish first
    m2mf_tiled(pb, o.va, o.pitch, o.rows, r.x * bpp, r.y, kVmBase + mem, pitch, row, r.h, to_mem, o.tile);
    pb.mthd(k3d, mSerialize, 0); // later draws see the result
    busy_add(d, d.scanout_vram + t.mem.vram, t.mem.size, !to_mem);
    busy_add(d, mem, bytes, to_mem);
    c.mem_dirty = true;
    return true;
}


// ---- colour BOs in the driver layout (FbDev::color_layout): one block-linear level as a single-level 2D texture.
// Shown ones get one GOB per block, the display's block-linear scanout (disp_flip); others Mesa's tile mode.

bool color_layout(FbDev* self, fb::ColorSurf& s) {
    constexpr uint32_t kShown = abi::kTexUseTarget | abi::kTexUseScanout;
    const Device& d = dev(self);
    const bool bgra = s.fmt == PipeFmt::kB8G8R8A8Unorm || s.fmt == PipeFmt::kB8G8R8A8Srgb;
    if (!d.tiling || !(s.use & abi::kTexUseTarget) || !s.width || !s.height || s.width > 8192 || s.height > 8192 ||
        (!bgra && s.fmt != PipeFmt::kR8G8B8A8Unorm && s.fmt != PipeFmt::kR8G8B8A8Srgb))
        return false;
    const bool shown = (s.use & kShown) == kShown && bgra && d.disp && d.disp->cls && d.disp->cls->m827d;
    const uint32_t tile = shown ? 0 : bl_tile(s.height);
    s.tiling = kTiled | tile, s.pitch = bl_align(s.width * 4, 64), s.align = 4096, s.shows = shown;
    s.bytes = uint64_t{s.pitch} * bl_align(s.height, bl_tile_rows(tile));
    return s.pitch / 64 <= 0x3ff || !shown;
}

bool color_queue(FbDev* self, const fb::ColorSurf& s) {
    Device& d = dev(self);
    if (s.tiling != kTiled || !s.shows || !in_fb(d, s.vram_off, s.bytes)) return false;
    if (!fence_wait(d, fence_emit(d))) return false;
    return nv::disp_flip(d, d.scanout_vram + s.vram_off, s.pitch / 64, false, true);
}

bool color_show(FbDev* self, const fb::ColorSurf& s, bool vsync) {
    Device& d = dev(self);
    if (s.tiling != kTiled || !s.shows || !in_fb(d, s.vram_off, s.bytes)) return false;
    // Retiring the armed surface must not wait for subsequent rendering.
    const bool armed = d.disp && d.disp->flip_pending && d.disp->surf == d.scanout_vram + s.vram_off && d.disp->blocks == s.pitch / 64;
    if (!armed && !fence_wait(d, fence_emit(d))) return false;
    return nv::disp_flip(d, d.scanout_vram + s.vram_off, s.pitch / 64, vsync);
}

// The CPU works on a copy of the rectangle in cached memory: read through the staging buffer, written back through
// staging slots by the 2D engine. Uncached BAR1 reads of a linear copy cost milliseconds per small glReadPixels.
bool color_slice(const Device& d, const fb::ColorSurf& s, const P::Rect& r, BlSlice& o) {
    const uint32_t tile = s.tiling & 0xff;
    if ((s.tiling & ~0xffu) != kTiled || !r.w || !r.h || uint64_t{r.x} + r.w > s.width || uint64_t{r.y} + r.h > s.height ||
        !in_fb(d, s.vram_off, s.bytes) || P::fmt_info(s.fmt).bytes != 4)
        return false;
    o.pitch = s.pitch, o.rows = bl_align(s.height, bl_tile_rows(tile)), o.tile = tile;
    o.va = bl_base(s.fmt) + d.scanout_vram + s.vram_off;
    return uint64_t{o.pitch} * o.rows <= s.bytes;
}

bool color_cpu_begin(FbDev* self, const fb::ColorSurf& s, const P::Rect& r, bool keep, fb::CpuRows& out) {
    Device& d = dev(self);
    if (!d.accel || !d.accel->pipe) return false;
    PipeCtx& c = ctx(d);
    BlSlice o;
    const uint32_t row = r.w * 4;
    if (!color_slice(d, s, r, o) || !c.cpu_rows.resize(size_t{row} * r.h)) return false;
    if (keep && !stage_read_tiled(d, o.va, o.pitch, o.rows, o.tile, r.x * 4, r.y, row, r.h, raw_2d_fmt(4), 4,
                                  c.cpu_rows.data()))
        return false;
    out = {c.cpu_rows.data(), row};
    return true;
}

void color_cpu_end(FbDev* self, const fb::ColorSurf& s, const P::Rect& r, bool written) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    BlSlice o;
    const uint32_t row = r.w * 4, pitch = (row + 63) & ~63u;
    if (!written) return;
    if (!color_slice(d, s, r, o) || c.cpu_rows.size() < size_t{row} * r.h || pitch > Staging::kSlotBytes || !stage_map(d))
        return d.log("color_cpu_end: CPU rows not written back, rows", r.h);
    const Surf2d dst{o.va, 0, s.width, o.rows, true, raw_2d_fmt(4), o.tile};
    const uint32_t per = Staging::kSlotBytes / pitch;
    for (uint32_t done = 0; done < r.h;) {
        const uint32_t n = r.h - done < per ? r.h - done : per;
        uint32_t off;
        uint8_t* cpu;
        if (!stage_slot(d, off, cpu)) return d.log("color_cpu_end: no staging, rows lost", r.h - done);
        for (uint32_t i = 0; i < n; ++i) __builtin_memcpy(cpu + i * pitch, c.cpu_rows.data() + size_t{done + i} * row, row);
        {
            Pb pb(d, 2 + kCopyWords);
            if (!pb.ok()) return d.log("color_cpu_end: no push buffer, rows lost", r.h - done);
            pb.mthd(k3d, mSerialize, 0); // draws on the target finish first
            copy_rect(pb, dst, {kVmSysBase + off, pitch, r.w, n, false, raw_2d_fmt(4)}, r.x, r.y + done, 0, 0, r.w, n);
        }
        if (!stage_used(d, n * pitch)) return d.log("color_cpu_end: staging failed, rows lost", r.h - done);
        done += n;
    }
    c.mem_dirty = c.busy2d = true; // later draws order after the copies
}


} // namespace fb::nvt::pipe_int
