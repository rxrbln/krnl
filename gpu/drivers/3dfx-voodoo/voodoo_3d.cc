// 3dfx Voodoo 3D engine: triangles of the shared T&L layer, clears, textures and blits; on Banshee, Voodoo3 and
// VSA-100 colour and depth buffers in tiles by default, the fixed buffers of Voodoo Graphics and Voodoo2 in sst_3d.cc
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// The register setup follows the mesa-remeber tdfx DRI driver (tdfx_state.c, tdfx_texstate.c, tdfx_hw.c), which was
// hardware tested on a Voodoo Banshee; the vendor specifications decide where they differ.

#include "drivers/3dfx-voodoo/voodoo_internal.h"
#include "core/util/sw_tex.h"

namespace fb::voodoo {

namespace fm = gpu::fmath;

namespace {

constexpr uint32_t kMaxWritten = 64;

// A surface: pixel (0, 0) and the bytes of a row, in tiles the first page and a multiple of 128
struct Surf {
    uint64_t off = 0;
    uint32_t stride = 0, cpp = 0, width = 0, height = 0;
    bool tiled = false;
    uint64_t bytes() const { return tiled ? tile_bytes(stride / kTileX, height) : uint64_t{height - 1u} * stride + uint64_t{width} * cpp; }
    uint32_t reg_stride() const { return tiled ? kBufferTiled | stride / kTileX : stride; } // colBufferStride, auxBufferStride
    Plane plane() const { return {off, stride, tiled}; }
};

uint32_t addr_limit(const VoodooDev* d) { return is_vsa(d) ? kBufferAddrMask : 0xffffffu; }

// Depth in tiles of a texture or buffer at vram of size bytes
bool zs_surf(const VoodooDev* d, PipeFmt f, uint32_t w, uint32_t h, uint64_t vram, uint64_t size, Surf& o) {
    const uint64_t need = zs_bytes(f, is_vsa(d), w, h);
    if (!need || size < need) return false;
    o.cpp = pipe::fmt_info(f).bytes, o.width = w, o.height = h, o.tiled = true;
    o.off = zs_base(vram), o.stride = tile_stride(w, o.cpp) * kTileX;
    return true;
}

// tiles: also depth in tiles, which only the 3D engine and the CPU address
bool surface_of(const VoodooDev* d, const pipe::Surface& s, Surf& o, bool tiles = true) {
    if (!s.valid() || s.samples > 1) return false;
    o.cpp = pipe::fmt_info(s.fmt).bytes, o.width = s.width, o.height = s.height;
    if (s.tiling) { // a colour buffer of color_layout
        if (s.tiling != kTiling || s.pitch % kTileX || s.pitch / kTileX > kMaxTileStride || (s.mem.vram & (kTilePage - 1u))) return false;
        o.off = s.mem.vram, o.stride = s.pitch, o.tiled = true;
        if (o.bytes() > s.mem.size) return false;
    } else if (s.driver_zs || (!s.pitch && pipe::fmt_info(s.fmt).kind == pipe::kDepth)) {
        const uint32_t w = s.driver_zs ? s.width : s.tex_width, h = s.driver_zs ? s.height : s.tex_height;
        if (!tiles || s.level || s.layer || !zs_surf(d, s.fmt, w, h, s.mem.vram, s.mem.size, o)) return false;
    } else if (s.pitch) {
        o.off = s.mem.vram, o.stride = s.pitch;
    } else { // a level of a texture in the layout of the TMUs
        pipe::Texture t;
        t.target = s.target, t.fmt = s.fmt, t.width = s.tex_width, t.height = s.tex_height, t.levels = s.levels, t.depth = 1;
        LevelGeom g;
        uint32_t cpp;
        uint64_t size;
        if (s.layer || !tex_geom(t, is_vsa(d), s.level, g, cpp, size)) return false;
        if (g.rep_x != 1 || g.rep_y != 1) return false; // stretched levels: only the texture uploads replicate texels
        o.off = s.mem.vram + g.off, o.stride = g.width * o.cpp;
    }
    return o.width && o.height && o.off + o.bytes() <= d->base.vram_bytes;
}

// Colour and aux buffers of the 3D engine: 16 byte aligned base and stride, in tiles a page
bool target_of(const VoodooDev* d, const pipe::Surface& s, Surf& o) {
    return surface_of(d, s, o) && !(o.off & 15u) && !(o.stride & 15u) && (o.tiled || o.stride <= kBufferStrideMask) && o.off <= addr_limit(d) &&
           o.width <= 2048 && o.height <= 2048;
}

bool render_fmt(const VoodooDev* d, PipeFmt f) { return f == PipeFmt::kB5G6R5Unorm || (is_vsa(d) && f == PipeFmt::kB8G8R8A8Unorm); }
bool depth_fmt(const VoodooDev* d, PipeFmt f) { return zs_fmt(f, is_vsa(d)); }

// Sampled textures: the layout and a format of the TMUs
bool sampled(const VoodooDev* d, const pipe::Texture& t) {
    if (is_sst(d)) return sst_sampled(d, t);
    TexLayout l;
    return t.driver_layout && !t.tiling && tex_layout(t, is_vsa(d), l) && t.mem.size >= l.size;
}

// Glide toggles texBaseAddr around a 3D nop, the nop alone does not flush on Banshee, then a 2D nop
void texel_flush(VoodooDev* d, Regs& r) {
    for (uint32_t t = 0; t < d->tmus; ++t) {
        const uint32_t unit = kTmu0 + t, base = d->shadow[unit][kTexBaseAddr];
        r.raw(pkt1(kTexBaseAddr, 1, kChipOf[unit]), ~base & (kTexBaseMask | 3u));
        r.raw(pkt1(kNopCmd, 1), 0);
        r.raw(pkt1(kTexBaseAddr, 1, kChipOf[unit]), base);
    }
    r.raw(pkt2(k2dCommand), k2dCmdNop | k2dCmdGo);
    d->tex_dirty = false, d->written.clear();
}

bool overlaps_written(const VoodooDev* d, uint64_t off, uint64_t size) {
    for (const Written& w : d->written)
        if (off < w.end && w.off < off + size) return true;
    return false;
}

// The idle TMU samples a 1x1 A8 texture of zeros and passes nothing on (Mesa idleTMU)
TmuRegs idle_tmu(const VoodooDev* d) {
    if (is_sst(d)) return sst_idle_tmu(d);
    TmuRegs t;
    const uint64_t below = static_cast<uint64_t>(level_offset(0, 0)); // the 1x1 level after the 256x256 one
    t.mode = kTmPersp | kTmClampW | kTexA8 << kTmFmtShift | tex_combine(kCuZero, kCuZero);
    t.lod = 32u | 32u << kLodMaxShift | kLodSWider;
    t.base = static_cast<uint32_t>((d->null_tex + 15u - below) & kTexBaseMask);
    return t;
}

// Colour and aux buffers of Banshee, Voodoo3 and VSA-100: anywhere in video memory, in tiles or linear rows
bool targets(VoodooDev* d, const pipe::State& st, Draw3d& p, DrawTargets& t, bool& failed) {
    const FbDev* dev = &d->base;
    Surf cs, zs;
    t.color = st.ncolor && st.color[0].valid(), t.z = st.zs.valid();
    if (t.color && (!render_fmt(d, st.color[0].fmt) || !target_of(d, st.color[0], cs))) return pipe_decline(*dev, "draw: colour target", st.color[0].width);
    if (t.z && (!depth_fmt(d, st.zs.fmt) || !target_of(d, st.zs, zs))) return pipe_decline(*dev, "draw: depth target", st.zs.width);
    if (!t.color && !t.z) return pipe_decline(*dev, "draw: no target");
    failed = false;
    if (t.color && t.z && zs.cpp != cs.cpp) { // the aux buffer has the pixel size of the colour buffer
        note(dev, "depth buffer of another size than the colour buffer");
        t.z = false;
    }
    const Surf& main = t.color ? cs : zs;
    t.w = main.width, t.h = main.height, t.cpp = main.cpp, t.zcpp = zs.cpp;
    if (t.color && t.z) t.w = t.w < zs.width ? t.w : zs.width, t.h = t.h < zs.height ? t.h : zs.height;
    p.col_addr = static_cast<uint32_t>(main.off), p.col_stride = main.reg_stride();
    p.aux_addr = static_cast<uint32_t>(t.z ? zs.off : main.off), p.aux_stride = t.z ? zs.reg_stride() : main.reg_stride();
    if (t.color) p.target_off = cs.off, p.target_bytes = cs.bytes();
    if (t.z) p.aux_off = zs.off, p.aux_bytes = zs.bytes();
    return true;
}

// The registers of a texture binding: address and sampling
bool tex_regs(VoodooDev* d, const pipe::TexBinding& b, uint32_t tc, uint32_t tca, TmuRegs& r) {
    if (is_sst(d)) return sst_tex_regs(d, b, tc, tca, r);
    return b.tex.mem.vram + b.tex.mem.size <= d->base.vram_bytes && tmu_regs(&d->base, b, b.tex.mem.vram, is_vsa(d), tc, tca, r);
}

bool prepare_uncached(VoodooDev* d, const pipe::State& st, bool fill, Draw3d& p, bool& failed) {
    const FbDev* dev = &d->base;
    const bool vsa = is_vsa(d);
    p = Draw3d{};
    failed = true;
    DrawTargets tg;
    if (!(is_sst(d) ? sst_targets(d, st, p, tg, failed) : targets(d, st, p, tg, failed))) return false;
    const bool has_color = tg.color, has_z = tg.z;
    pipe::Rect r;
    if (!clip_rect(st, tg.w, tg.h, r)) return false;
    p.clip_lr = r.x << 16 | (r.x + r.w), p.clip_bt = r.y << 16 | (r.y + r.h);

    uint32_t units = tnl::tex_units(st);
    for (uint32_t n = units; n; n &= n - 1) {
        const auto u = static_cast<uint32_t>(__builtin_ctz(n));
        const pipe::Texture& t = st.tex[1][u].tex;
        if (!sampled(d, t)) {
            note(dev, "texture of this size or format"), units &= ~(1u << u);
            continue;
        }
        const uint32_t lw = fixed::log2_floor(t.width), lh = fixed::log2_floor(t.height), a = lw > lh ? lw - lh : lh - lw;
        if (a > kMaxAspect && t.height > 1 && t.width > 1) note(dev, "texture aspect ratio above 8:1");
    }
    const Combine c = combine(dev, *st.ff, units, d->tmus);
    p.color_path = color_path(c), p.color1 = c.color1;
    for (uint32_t i = 0; i < 2; ++i) {
        p.unit[i] = c.unit[i];
        if (c.unit[i] < 0 || i >= d->tmus) {
            p.tmu[i] = idle_tmu(d);
            continue;
        }
        if (!tex_regs(d, st.tex[1][c.unit[i]], c.tc[i], c.tca[i], p.tmu[i])) return failed = true, pipe_decline(*dev, "draw: texture address", c.unit[i]);
    }
    p.setup = kSetupRgb | kSetupA | kSetupZ | kSetupWfbi;
    p.vdw = 5;
    if (c.texture) p.setup |= kSetupW0 | kSetupSt0, p.vdw += 3;
    if (c.unit[1] >= 0) p.setup |= kSetupW1 | kSetupSt1, p.vdw += 3;

    p.sum = pipe::color_sum(*st.ff);
    if (p.sum && c.texture) note(dev, "colour sum after texturing");
    if (st.ff->fog != abi::PipeFog::kOff) {
        const float fc[4] = {st.ff->fog_color[0], st.ff->fog_color[1], st.ff->fog_color[2], 0.0f};
        p.fog = true, p.fog_mode = kFogEnable | kFogZones, p.fog_color = fixed::pack_constant(fc) & 0xffffffu;
    }
    const bool cpp4 = tg.cpp == 4;
    uint32_t eq = 0;
    p.alpha_mode = alpha_mode(dev, st, vsa, has_color && cpp4, eq);
    p.fog_mode |= eq;

    // fbzMode: depth, stencil, write masks and stipple (Mesa tdfxUpdateFbzMode)
    p.fbz_mode = kFbzClip | tg.fbz;
    const uint32_t cm = has_color ? st.blend[0].color_mask & (cpp4 ? 15u : 7u) : 0u;
    if (cm) p.fbz_mode |= kFbzRgbMask;
    if (cm && cm != (cpp4 ? 15u : 7u) && !vsa) note(dev, "colour mask of single channels");
    const bool stencil = has_z && vsa && tg.zcpp == 4 && st.ds.stencil;
    if (has_z && st.ds.depth_test) {
        p.fbz_mode |= kFbzDepth | static_cast<uint32_t>(st.ds.depth_func) << kFbzDepthShift;
        if (st.ds.depth_write) p.fbz_mode |= kFbzAuxMask;
    } else if (stencil) { // the stencil test reads the aux buffer with depth buffering
        p.fbz_mode |= kFbzDepth | static_cast<uint32_t>(abi::PipeCompare::kAlways) << kFbzDepthShift;
    }
    if (stencil) {
        const pipe::Stencil& f = st.ds.front;
        const pipe::Stencil& b = st.ds.back;
        if (st.rs.cull != abi::PipeCull::kBack && (f.func != b.func || f.ref != b.ref || f.mask != b.mask || f.writemask != b.writemask ||
                                                   f.fail != b.fail || f.zfail != b.zfail || f.zpass != b.zpass))
            note(dev, "two-sided stencil");
        p.stencil_mode = uint32_t{f.ref} | uint32_t{f.mask} << kStencilMaskShift | uint32_t{f.writemask} << kStencilWMaskShift | kStencilEnable |
                         static_cast<uint32_t>(f.func) << kStencilFuncShift;
        p.stencil_op = stencil_op(f.fail) | stencil_op(f.zfail) << kStencilZFailShift | stencil_op(f.zpass) << kStencilZPassShift;
    }
    if (fill && (st.rs.flags & abi::kPipeRsPolyStipple)) {
        if (!stipple_pattern(st, tg.h, p.stipple)) note(dev, "polygon stipple beyond 8x4 pixels");
        p.fbz_mode |= kFbzStipple | kFbzStipplePattern;
    }
    if (vsa) {
        p.render_mode = cpp4 ? kRm32bpp : 0u;
        for (uint32_t i = 0; i < 4; ++i)
            if (st.blend[0].color_mask >> i & 1u) p.render_mode |= kRmMaskR << i;
    }
    p.zscale = has_z && tg.zcpp == 4 ? 16777215.0f : 65535.0f;
    return true;
}

bool prepare(VoodooDev* d, const pipe::State& st, bool fill, bool& failed) {
    if (&st == d->prep_st && st.gen_render && st.gen_render == d->prep_gen && fill == d->prep_fill) {
        failed = d->prep_failed;
        return d->prep_ok;
    }
    const bool ok = prepare_uncached(d, st, fill, d->prep, failed);
    d->prep_st = &st, d->prep_gen = st.gen_render, d->prep_fill = fill, d->prep_ok = ok, d->prep_failed = failed;
    return ok;
}

// The registers of a draw, a flush of the texel cache when sampled memory was written since
bool emit_draw(VoodooDev* d, const pipe::State& st, const Draw3d& p) {
    Regs r{d, {}, 0};
    const bool vsa = is_vsa(d);
    r.put(kFbi, kFbzColorPath, p.color_path);
    r.put(kFbi, kFogMode, p.fog_mode);
    r.put(kFbi, kAlphaMode, p.alpha_mode);
    r.put(kFbi, kFbzMode, p.fbz_mode);
    r.put(kFbi, kClipLeftRight, p.clip_lr);
    r.put(kFbi, kClipBottomTop, p.clip_bt);
    r.put(kFbi, kColor0, 0);
    r.put(kFbi, kColor1, p.color1);
    r.put(kFbi, kZaColor, 0);
    if (!is_sst(d)) { // the fixed buffers of Voodoo Graphics and Voodoo2: the draw buffer of fbzMode
        r.put(kFbi, kColBufferAddr, p.col_addr);
        r.put(kFbi, kColBufferStride, p.col_stride);
        r.put(kFbi, kAuxBufferAddr, p.aux_addr);
        r.put(kFbi, kAuxBufferStride, p.aux_stride);
    }
    if (p.fbz_mode & kFbzStipple) r.put(kFbi, kStipple, p.stipple);
    if (p.fog) {
        r.put(kFbi, kFogColor, p.fog_color);
        uint32_t table[kFogTableRegs];
        fog_table(table);
        for (uint32_t i = 0; i < kFogTableRegs; ++i) r.put(kFbi, kFogTable + i, table[i]);
    }
    if (vsa) {
        r.put(kFbi, kRenderMode, p.render_mode);
        r.put(kFbi, kStencilMode, p.stencil_mode);
        r.put(kFbi, kStencilOp, p.stencil_op);
        r.put(kFbi, kClipLeftRight1, 0); // the secondary clip rectangle stays off
        r.put(kFbi, kClipTopBottom1, 0);
        r.put(kFbi, kCombineMode, 0); // a Glide program may leave the extended combine on (Mesa writes it too)
    }
    bool flush = d->tex_dirty && !is_sst(d); // the TMUs of Voodoo Graphics and Voodoo2 take texels through the FIFO
    for (uint32_t i = 0; i < d->tmus; ++i) {
        const TmuRegs& t = p.tmu[i];
        r.put(kTmu0 + i, kTextureMode, t.mode);
        r.put(kTmu0 + i, kTLod, t.lod);
        r.put(kTmu0 + i, kTDetail, 0);
        r.put(kTmu0 + i, kTexBaseAddr, t.base);
        if (vsa) r.put(kTmu0 + i, kCombineMode, 0);
        if (p.unit[i] >= 0 && !is_sst(d)) {
            const pipe::Texture& tex = st.tex[1][p.unit[i]].tex;
            flush |= overlaps_written(d, tex.mem.vram, tex.mem.size);
        }
    }
    if (flush && (p.color_path & kCpTexture)) texel_flush(d, r);
    return r.send();
}

// The parameters of a vertex in packet 3 order: x, y, ARGB, Z, Wfbi, W0, S0, T0, W1, S1, T1
uint32_t* put_vertex(const Draw3d& p, const tnl::Batch& b, uint32_t i, uint32_t* o) {
    const tnl::Vertex& v = b.vertex(i);
    *o++ = f2u(v.x), *o++ = f2u(v.y);
    *o++ = p.sum ? tnl::color_with_spec(v) : v.argb;
    *o++ = f2u(v.z * p.zscale);
    // with fog Wfbi holds the fog factor, iterated as 1/w the fog table maps back
    *o++ = f2u(p.fog ? fm::max(static_cast<float>(v.spec >> 24) * (1.0f / 255.0f), 1.0f / 65536.0f) : v.rhw);
    for (uint32_t k = 0; k < 2; ++k) {
        if (!(p.setup & (k ? kSetupSt1 : kSetupSt0))) break;
        const float* t = b.tex(i, static_cast<uint32_t>(p.unit[k]));
        *o++ = f2u(t[3] * v.rhw);
        *o++ = p.tmu[k].flat_s ? 0u : f2u(t[0] * p.tmu[k].sscale * v.rhw), *o++ = p.tmu[k].flat_t ? 0u : f2u(t[1] * p.tmu[k].tscale * v.rhw);
    }
    return o;
}

// Voodoo Graphics has no setup unit: the host makes the plane of each packet 3 parameter (Glide's triangle setup) at the
// vertices sorted by y on the 12.4 grid and writes the floating point triangle registers (spec 5.3 to 5.16)
bool sst1_triangle(VoodooDev* d, const Draw3d& p, const tnl::Batch& b, uint32_t i) {
    uint32_t w[3][11] = {};
    for (uint32_t k = 0; k < 3; ++k) put_vertex(p, b, i + k, w[k]);
    uint32_t o[3] = {0, 1, 2};
    auto y_of = [&](uint32_t k) { return fm::floor(__builtin_bit_cast(float, w[k][1]) * 16.0f + 0.5f); };
    for (uint32_t a = 0; a < 2; ++a)
        for (uint32_t c = 0; c + 1 < 3 - a; ++c)
            if (y_of(o[c]) > y_of(o[c + 1])) { const uint32_t t = o[c]; o[c] = o[c + 1], o[c + 1] = t; }
    float x[3], y[3];
    for (uint32_t k = 0; k < 3; ++k) x[k] = fm::floor(__builtin_bit_cast(float, w[o[k]][0]) * 16.0f + 0.5f) / 16.0f, y[k] = y_of(o[k]) / 16.0f;
    const float dxab = x[0] - x[1], dxbc = x[1] - x[2], dyab = y[0] - y[1], dybc = y[1] - y[2], area = dxab * dybc - dxbc * dyab;
    if (area == 0.0f) return true;
    const float inv = 1.0f / area;
    // start at vertex A, d/dx, d/dy of parameter values va, vb, vc
    auto plane = [&](float va, float vb, float vc, uint32_t* s, uint32_t* dx, uint32_t* dy) {
        *s = f2u(va), *dx = f2u(((va - vb) * dybc - (vb - vc) * dyab) * inv), *dy = f2u(((vb - vc) * dxab - (va - vb) * dxbc) * inv);
    };
    auto byte = [&](uint32_t k, uint32_t shift) { return static_cast<float>(w[o[k]][2] >> shift & 255u); };
    auto par = [&](uint32_t k, uint32_t at) { return __builtin_bit_cast(float, w[o[k]][at]); };
    uint32_t buf[7 + 3 * 9 + 2 * 3 * 4 + 2], n = 0;
    buf[n++] = pkt1(kSstFvertexAx / 4u, 6);
    for (uint32_t k = 0; k < 3; ++k) buf[n++] = f2u(x[k]), buf[n++] = f2u(y[k]);
    // FBI: r, g, b, z, a, s, t, w (Wfbi)
    uint32_t* rows[3];
    for (uint32_t r = 0; r < 3; ++r) buf[n] = pkt1((kSstFstartR + 0x20u * r) / 4u, 8, kChipFbi), rows[r] = &buf[n + 1], n += 9;
    static constexpr uint32_t kShift[3] = {16, 8, 0};
    for (uint32_t c = 0; c < 3; ++c) plane(byte(0, kShift[c]), byte(1, kShift[c]), byte(2, kShift[c]), &rows[0][c], &rows[1][c], &rows[2][c]);
    plane(par(0, 3), par(1, 3), par(2, 3), &rows[0][3], &rows[1][3], &rows[2][3]);
    plane(byte(0, 24), byte(1, 24), byte(2, 24), &rows[0][4], &rows[1][4], &rows[2][4]);
    for (uint32_t r = 0; r < 3; ++r) rows[r][5] = rows[r][6] = 0;
    plane(par(0, 4), par(1, 4), par(2, 4), &rows[0][7], &rows[1][7], &rows[2][7]);
    // TMU t: s, t, w of its packet 3 parameters W, S, T
    for (uint32_t t = 0; t < 2 && (p.setup & (t ? kSetupSt1 : kSetupSt0)); ++t) {
        const uint32_t at = 5u + 3u * t;
        for (uint32_t r = 0; r < 3; ++r) buf[n] = pkt1((kSstFstartR + 0x20u * r) / 4u + kSstParS, 3, kChipTmu0 << t), rows[r] = &buf[n + 1], n += 4;
        plane(par(0, at + 1), par(1, at + 1), par(2, at + 1), &rows[0][0], &rows[1][0], &rows[2][0]);
        plane(par(0, at + 2), par(1, at + 2), par(2, at + 2), &rows[0][1], &rows[1][1], &rows[2][1]);
        plane(par(0, at), par(1, at), par(2, at), &rows[0][2], &rows[1][2], &rows[2][2]);
    }
    // the sign of the area as the chip measures it (spec 5.16)
    buf[n++] = pkt1(kSstFtriangleCmd / 4u, 1), buf[n++] = (dxab * dybc - dxbc * dyab) < 0.0f ? 1u << 31 : 0u;
    if (!ring_begin(d, Engine::k3d, n)) return false;
    ring_write(d, buf, n);
    return true;
}

// The colour sum at a vertex beyond 1: the card iterates the clamped sum, not the two colours
bool sum_clamps(const tnl::Vertex& v) {
    for (uint32_t s = 0; s < 24; s += 8)
        if (((v.argb >> s) & 255u) + ((v.spec >> s) & 255u) > 255u) return true;
    return false;
}

// Culled on the host: the setup unit locks up on degenerate and NaN triangles (Mesa tri_culled), measured on the
// 12.4 grid it snaps the vertices to
bool drawable(const tnl::Batch& b, uint32_t i) {
    int64_t p[3][2];
    for (uint32_t k = 0; k < 3; ++k) {
        const tnl::Vertex& v = b.vertex(i + k);
        // NaN or off the signed 12.4 grid: tnl_coord_min/max keep vertices on it, a triangle beyond is never sent unchecked
        if (!(v.x >= -2048.0f && v.x < 2048.0f && v.y >= -2048.0f && v.y < 2048.0f)) return false;
        p[k][0] = static_cast<int64_t>(fm::floor(v.x * 16.0f + 0.5f)), p[k][1] = static_cast<int64_t>(fm::floor(v.y * 16.0f + 0.5f));
    }
    return (p[0][0] - p[1][0]) * (p[1][1] - p[2][1]) != (p[1][0] - p[2][0]) * (p[0][1] - p[1][1]);
}

// One fill of the clip rectangle of a colour buffer (fastfillCMD, without dither)
bool fastfill(VoodooDev* d, const Surf& s, const pipe::Rect& r, uint32_t color1, uint32_t rm_masks) {
    Regs g{d, {}, 0};
    g.put(kFbi, kColBufferAddr, static_cast<uint32_t>(s.off));
    g.put(kFbi, kColBufferStride, s.reg_stride());
    g.put(kFbi, kFbzMode, kFbzClip | kFbzRgbMask);
    g.put(kFbi, kClipLeftRight, r.x << 16 | (r.x + r.w));
    g.put(kFbi, kClipBottomTop, r.y << 16 | (r.y + r.h));
    g.put(kFbi, kColor1, color1);
    if (is_vsa(d)) {
        g.put(kFbi, kRenderMode, (s.cpp == 4 ? kRm32bpp : 0u) | rm_masks);
        g.put(kFbi, kStencilMode, 0);
        g.put(kFbi, kClipLeftRight1, 0);
        g.put(kFbi, kClipTopBottom1, 0);
    }
    g.raw(pkt1(kFastfillCmd, 1), kFastfillNoDither);
    if (!g.send()) return false;
    note_written(d, s.off, s.bytes());
    return true;
}

void fswap(float& a, float& b) {
    const float t = a;
    a = b, b = t;
}

} // namespace

void note_written(VoodooDev* d, uint64_t off, uint64_t bytes) {
    if (!bytes) return;
    for (const Written& w : d->written)
        if (w.off <= off && off + bytes <= w.end) return;
    if (d->written.size() >= kMaxWritten || !d->written.push({off, off + bytes})) d->written.clear(), d->tex_dirty = true;
}

void invalidate_3d(VoodooDev* d) {
    for (auto& u : d->shadow_valid)
        for (uint64_t& v : u) v = 0;
    d->tex_dirty = true, d->written.clear(), d->prep_st = nullptr;
}

bool vd_draw_tris(FbDev* self, const pipe::State& st, const tnl::Batch& b) {
    VoodooDev* d = dev_of(self);
    if (d->base.hw_lost) return pipe_decline(*self, "draw: the engine is lost");
    bool failed;
    if (!prepare(d, st, b.fill, failed)) return !failed;
    const Draw3d& p = d->prep;
    if (is_sst(d)) sst_relay_take(d);
    if (!emit_draw(d, st, p)) return pipe_decline(*self, "draw: engine reset");
    if (d->chip == Chip::kSst1) {
        bool clamps = false;
        for (uint32_t i = 0; i + 3 <= b.verts; i += 3) {
            if (!drawable(b, i)) continue;
            for (uint32_t k = 0; k < 3; ++k) clamps = clamps || (p.sum && sum_clamps(b.vertex(i + k)));
            if (!sst1_triangle(d, p, b, i)) return pipe_decline(*self, "draw: engine reset");
        }
        if (clamps) note(self, "colour sum beyond full intensity");
        return true;
    }
    const uint32_t hdr = kPkt3 | kPkt3Independent | p.setup << 10 | kPkt3PackedColor | kPkt3PingPongOff;
    gpu::Vec<uint32_t>& buf = d->vtx_buf;
    if (buf.size() < 1 + kPkt3MaxVerts * p.vdw && !buf.resize(1 + kPkt3MaxVerts * p.vdw)) return pipe_decline(*self, "draw: out of memory");
    bool clamps = false;
    for (uint32_t i = 0; i + 3 <= b.verts;) {
        uint32_t* o = buf.data() + 1;
        uint32_t n = 0;
        for (; i + 3 <= b.verts && n + 3 <= kPkt3MaxVerts; i += 3) {
            if (!drawable(b, i)) continue;
            for (uint32_t k = 0; k < 3; ++k) {
                clamps = clamps || (p.sum && sum_clamps(b.vertex(i + k)));
                o = put_vertex(p, b, i + k, o);
            }
            n += 3;
        }
        if (!n) continue;
        buf[0] = hdr | n << 6;
        const auto ndw = static_cast<uint32_t>(o - buf.data());
        if (!ring_begin(d, Engine::k3d, ndw)) return pipe_decline(*self, "draw: engine reset");
        ring_write(d, buf.data(), ndw);
    }
    if (clamps) note(self, "colour sum beyond full intensity");
    if (!is_sst(d)) note_written(d, p.target_off, p.target_bytes);
    return true;
}

namespace {

// Stencil under a write mask, with the depth: fastfillCMD writes whole bytes, the stencil unit replaces under its mask
bool stencil_quad(FbDev* self, const pipe::Surface& zs, const pipe::Rect& r, bool z, float depth, uint8_t ref, uint8_t wm) {
    pipe::Fixed ff{};
    pipe::State q{};
    q.ff = &ff, q.zs = zs, q.scissor_en = true, q.scissor = r, q.blend[0].color_mask = 0;
    q.ds.stencil = true, q.ds.depth_test = q.ds.depth_write = z, q.ds.depth_func = abi::PipeCompare::kAlways;
    pipe::Stencil& s = q.ds.front;
    s.func = abi::PipeCompare::kAlways, s.fail = s.zfail = s.zpass = abi::PipeStencilOp::kReplace, s.ref = ref, s.writemask = wm;
    q.ds.back = s;
    const float x0 = static_cast<float>(r.x), y0 = static_cast<float>(r.y), x1 = static_cast<float>(r.x + r.w), y1 = static_cast<float>(r.y + r.h);
    const float at[6][2] = {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y0}, {x1, y1}, {x0, y1}};
    tnl::Vertex v[6];
    for (uint32_t i = 0; i < 6; ++i) v[i] = {at[i][0], at[i][1], depth, 1.0f, 0xffffffffu, 0xff000000u};
    const bool ok = vd_draw_tris(self, q, {reinterpret_cast<const float*>(v), sizeof(tnl::Vertex) / sizeof(float), 6u, 0u, true});
    dev_of(self)->prep_st = nullptr; // the state lives on this stack
    return ok;
}

} // namespace

bool vd_pipe_clear(FbDev* self, pipe::State& st, const pipe::Clear& c) {
    VoodooDev* d = dev_of(self);
    const FbDev* dev = self;
    const bool all = c.mask & abi::kPipeClearNoMasks;
    pipe::Rect r;
    Surf s;
    if (const pipe::Surface& cs = st.color[0]; (c.mask & abi::kPipeClearColor) && st.ncolor && cs.valid()) {
        if (!render_fmt(d, cs.fmt) || !target_of(d, cs, s)) return pipe_decline(*self, "clear: colour target", cs.width);
        const uint32_t cm = all ? 15u : st.blend[0].color_mask;
        uint32_t v = fixed::pack_constant(c.color), masks = 0;
        if (s.cpp == 2) {
            auto field = [&c](uint32_t i, uint32_t max) { return static_cast<uint32_t>(fm::iround(fm::clamp(c.color[i], 0.0f, 1.0f) * static_cast<float>(max))); };
            v = expand565(field(0, 31) << 11 | field(1, 63) << 5 | field(2, 31));
        }
        for (uint32_t i = 0; i < 4; ++i)
            if (cm >> i & 1u) masks |= kRmMaskR << i;
        if ((cm & 7u) && (cm & 7u) != 7u && !is_vsa(d)) note(dev, "colour mask of single channels");
        if ((cm & (s.cpp == 4 ? 15u : 7u)) && clip_rect(st, s.width, s.height, r) && !fastfill(d, s, r, v, masks))
            return pipe_decline(*self, "clear: engine reset");
    }
    if (const pipe::Surface& zs = st.zs; (c.mask & (abi::kPipeClearDepth | abi::kPipeClearStencil)) && zs.valid()) {
        if (!depth_fmt(d, zs.fmt) || !target_of(d, zs, s)) return pipe_decline(*self, "clear: depth target", zs.width);
        const bool z = (c.mask & abi::kPipeClearDepth) && (all || st.ds.depth_write);
        const double depth = static_cast<double>(fm::clamp(c.depth, 0.0f, 1.0f));
        // the aux part of fastfillCMD does not work with SDRAM (spec 8.18, Mesa): the aux buffer is filled as a colour buffer
        if (s.cpp == 2) {
            const auto v = static_cast<uint32_t>(depth * 65535.0 + 0.5);
            if (z && clip_rect(st, s.width, s.height, r) && !fastfill(d, s, r, expand565(v), kRmMasks)) return pipe_decline(*self, "clear: engine reset");
        } else {
            const uint32_t wm = (c.mask & abi::kPipeClearStencil) ? (all ? 255u : st.ds.front.writemask) : 0u;
            if (wm && wm != 255u) {
                if (clip_rect(st, s.width, s.height, r) &&
                    !stencil_quad(self, zs, r, z, static_cast<float>(depth), c.stencil, static_cast<uint8_t>(wm)))
                    return pipe_decline(*self, "clear: engine reset");
                return true;
            }
            const auto v = static_cast<uint32_t>(depth * 16777215.0 + 0.5) | uint32_t{c.stencil} << 24; // tdfx_span.c:683, :1151
            const uint32_t masks = (z ? kRmMaskR | kRmMaskG | kRmMaskB : 0u) | (wm ? kRmMaskA : 0u);
            if (masks && clip_rect(st, s.width, s.height, r) && !fastfill(d, s, r, v, masks)) return pipe_decline(*self, "clear: engine reset");
        }
    }
    return true;
}

namespace {

uint64_t vd_pipe_tex_size(FbDev* self, const pipe::Texture& t) {
    const bool vsa = is_vsa(dev_of(self));
    LevelGeom g;
    uint32_t cpp;
    uint64_t size;
    return tex_geom(t, vsa, 0, g, cpp, size) ? size : zs_texture(t, vsa);
}

// Rows of a level through the aperture: stretched levels repeat each texel rep_x times and each row rep_y times; depth in tiles
bool tex_rows(VoodooDev* d, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint8_t* data,
              bool write) {
    if (t.driver_zs || (t.driver_layout && pipe::fmt_info(t.fmt).kind == pipe::kDepth)) {
        Surf z;
        if (level || layer || x + w > t.width || y + h > t.height || !zs_surf(d, t.fmt, t.width, t.height, t.mem.vram, t.mem.size, z)) return false;
        return tiled_rows(d, z.off, z.stride / kTileX, z.cpp, {x, y, w, h}, data, w * z.cpp, write);
    }
    LevelGeom g;
    uint32_t cpp;
    uint64_t size;
    if (layer || !tex_geom(t, is_vsa(d), level, g, cpp, size)) return false;
    const uint32_t stride = g.width * cpp;
    if ((x + w) * g.rep_x > g.width || (y + h) * g.rep_y > g.height || t.mem.vram + size > d->base.vram_bytes) return false;
    auto* base = reinterpret_cast<volatile uint8_t*>(d->base.pixels) + t.mem.vram + g.off;
    for (uint32_t row = 0; row < h; ++row) {
        uint8_t* line = data + size_t{row} * w * cpp;
        for (uint32_t ry = 0; ry < (write ? g.rep_y : 1u); ++ry) {
            volatile uint8_t* dst = base + size_t{(y + row) * g.rep_y + ry} * stride + size_t{x} * g.rep_x * cpp;
            for (uint32_t i = 0; i < w; ++i)
                for (uint32_t rx = 0; rx < (write ? g.rep_x : 1u); ++rx) px_io(dst + (size_t{i} * g.rep_x + rx) * cpp, line + size_t{i} * cpp, cpp, write);
        }
    }
    return true;
}

bool vd_pipe_tex_write(FbDev* self, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                       const void* data) {
    VoodooDev* d = dev_of(self);
    vd_wait_idle(self); // draws queued before may still sample the old texels
    d->tex_dirty = true;
    const bool ok = tex_rows(d, t, level, layer, x, y, w, h, static_cast<uint8_t*>(const_cast<void*>(data)), true);
    vd_mb();
    return ok;
}

bool vd_pipe_tex_read(FbDev* self, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h, void* data) {
    vd_wait_idle(self);
    return tex_rows(dev_of(self), t, level, layer, x, y, w, h, static_cast<uint8_t*>(data), false);
}

// Same format and size: the 2D engine; scaled, mirrored or converting: a textured quad from a single level texture
bool vd_pipe_blit(FbDev* self, const pipe::Surface& ds, const pipe::Rect& dr, const pipe::Surface& ss, const pipe::Rect& sr, abi::PipeFilter filter,
                  bool mirror_x, bool mirror_y) {
    VoodooDev* d = dev_of(self);
    Surf dst, src;
    // depth in tiles: gpu-srv copies it through pipe_tex_read and pipe_tex_write
    if (!surface_of(d, ds, dst, false) || !surface_of(d, ss, src, false)) return pipe_decline(*self, "blit: surface");
    if (!mirror_x && ds.fmt == ss.fmt && dr.w == sr.w && dr.h == sr.h && dst.cpp <= 4 && dst.cpp != 3) {
        if (copy_2d(d, dst.plane(), dr.x, dr.y, src.plane(), sr.x, sr.y, sr.w, sr.h, dst.cpp, mirror_y)) return true;
        return pipe_decline(*self, "blit: 2D engine limits");
    }
    if (src.tiled) return pipe_decline(*self, "blit: scaled from tiles"); // the TMUs read textures of their own layout
    const uint32_t tw = src.stride / src.cpp, max = is_vsa(d) ? 2048u : 256u;
    uint32_t th = tw >> kMaxAspect ? tw >> kMaxAspect : 1u;
    while (th < src.height) th <<= 1;
    if (!render_fmt(d, ds.fmt) || tex_format(ss.fmt, is_vsa(d)) == kTexNone || src.stride % src.cpp || !fixed::pow2(tw) || tw > max || th > max ||
        th > tw << kMaxAspect || (src.off & 15u) || src.off + uint64_t{tw} * th * src.cpp > d->base.vram_bytes)
        return pipe_decline(*self, "blit: scaled, mirrored or converting");

    pipe::Fixed ff{};
    abi::PipeTexEnv& e = ff.unit[0].env;
    ff.unit[0].flags = abi::kPipeEnvEnable;
    e.op_rgb = e.op_a = static_cast<uint32_t>(abi::PipeEnvOp::kReplace);
    e.src_rgb[0] = e.src_a[0] = static_cast<uint32_t>(abi::PipeEnvSrc::kTexture);
    e.operand_rgb[0] = static_cast<uint32_t>(abi::PipeEnvOperand::kColor), e.operand_a[0] = static_cast<uint32_t>(abi::PipeEnvOperand::kAlpha);
    pipe::State st{};
    st.ff = &ff, st.ncolor = 1, st.color[0] = ds, st.blend[0].color_mask = 0xf;
    pipe::Texture& t = st.tex[1][0].tex;
    t.target = abi::PipeTexTarget::k2D, t.fmt = ss.fmt, t.width = tw, t.height = th, t.depth = 1, t.levels = 1, t.samples = 1;
    t.mem.vram = src.off, t.mem.size = uint64_t{tw} * th * src.cpp, t.driver_layout = true;
    pipe::Sampler& sm = st.tex[1][0].samp;
    sm.min = sm.mag = filter, sm.mip = abi::PipeMipFilter::kNone, sm.wrap[0] = sm.wrap[1] = abi::PipeWrap::kClampToEdge;
    float u0 = static_cast<float>(sr.x) / static_cast<float>(tw), u1 = static_cast<float>(sr.x + sr.w) / static_cast<float>(tw);
    float v0 = static_cast<float>(sr.y) / static_cast<float>(th), v1 = static_cast<float>(sr.y + sr.h) / static_cast<float>(th);
    if (mirror_x) fswap(u0, u1);
    if (mirror_y) fswap(v0, v1);
    const float x0 = static_cast<float>(dr.x), y0 = static_cast<float>(dr.y), x1 = static_cast<float>(dr.x + dr.w), y1 = static_cast<float>(dr.y + dr.h);
    constexpr uint32_t kStride = sizeof(tnl::Vertex) / sizeof(float) + 4u;
    float verts[6 * kStride];
    auto put = [&](uint32_t i, float x, float y, float u, float v) {
        float* o = verts + i * kStride;
        auto& vx = *reinterpret_cast<tnl::Vertex*>(o);
        vx.x = x, vx.y = y, vx.z = 0.0f, vx.rhw = 1.0f, vx.argb = 0xffffffffu, vx.spec = 0xff000000u;
        o[kStride - 4] = u, o[kStride - 3] = v, o[kStride - 2] = 0.0f, o[kStride - 1] = 1.0f;
    };
    put(0, x0, y0, u0, v0), put(1, x1, y0, u1, v0), put(2, x1, y1, u1, v1);
    put(3, x0, y0, u0, v0), put(4, x1, y1, u1, v1), put(5, x0, y1, u0, v1);
    d->tex_dirty = true; // the source may have been written by the 3D engine
    const bool ok = vd_draw_tris(self, st, {verts, kStride, 6u, 1u, true});
    d->prep_st = nullptr; // the state lives on this stack
    return ok;
}

void vd_pipe_caps(FbDev* self, abi::PipeCaps& c) {
    const VoodooDev* d = dev_of(self);
    const bool vsa = is_vsa(d);
    auto bit = [](auto e) { return 1u << static_cast<uint32_t>(e); };
    c.level = static_cast<uint32_t>(abi::PipeLevel::kFixed), c.features = abi::kPipeFeatHw;
    c.max_tex_size = vsa ? 2048u : 256u, c.max_fs_units = d->tmus, c.max_targets = 1, c.max_attribs = pipe::kMaxAttribs;
    c.max_point_size = c.max_line_width = fm::bits(64.0f);
    c.env_ops = bit(PipeEnvOp::kReplace) | bit(PipeEnvOp::kModulate) | bit(PipeEnvOp::kAdd) | bit(PipeEnvOp::kInterpolate);
    // the factors blend_rgb() has: destination colour as source factor and source colour as destination factor on VSA-100
    c.blend_src = bit(PipeBlendFactor::kZero) | bit(PipeBlendFactor::kOne) | bit(PipeBlendFactor::kDstColor) | bit(PipeBlendFactor::kOneMinusDstColor) |
                  bit(PipeBlendFactor::kSrcAlpha) | bit(PipeBlendFactor::kOneMinusSrcAlpha) | bit(PipeBlendFactor::kDstAlpha) |
                  bit(PipeBlendFactor::kOneMinusDstAlpha) | bit(PipeBlendFactor::kSrcAlphaSaturate) |
                  (vsa ? bit(PipeBlendFactor::kSrcColor) | bit(PipeBlendFactor::kOneMinusSrcColor) : 0u);
    c.blend_dst = bit(PipeBlendFactor::kZero) | bit(PipeBlendFactor::kOne) | bit(PipeBlendFactor::kSrcColor) | bit(PipeBlendFactor::kOneMinusSrcColor) |
                  bit(PipeBlendFactor::kSrcAlpha) | bit(PipeBlendFactor::kOneMinusSrcAlpha) | bit(PipeBlendFactor::kDstAlpha) |
                  bit(PipeBlendFactor::kOneMinusDstAlpha) | (vsa ? bit(PipeBlendFactor::kDstColor) | bit(PipeBlendFactor::kOneMinusDstColor) : 0u);
    c.blend_eqs = bit(PipeBlendEq::kAdd) | (vsa ? bit(PipeBlendEq::kSubtract) | bit(PipeBlendEq::kReverseSubtract) : 0u);
    c.stencil_ops = vsa ? 0xffu : 0u;
    c.tex_wraps = bit(abi::PipeWrap::kRepeat) | bit(abi::PipeWrap::kClampToEdge) | bit(abi::PipeWrap::kClamp) | (is_sst(d) ? 0u : bit(abi::PipeWrap::kMirroredRepeat));
    c.fixed_flags = vsa ? abi::kPipeFixedColorMask : 0u;
    c.target_align = 16; // colBufferStride
}

uint32_t vd_pipe_fmt_caps(FbDev* self, PipeFmt f) {
    const VoodooDev* d = dev_of(self);
    uint32_t c = pipe::fmt_is_vertex(f) ? abi::kFmtCapVertex : 0u; // the CPU reads vertices
    if (tex_format(f, is_vsa(d)) != kTexNone) c |= abi::kFmtCapFilter | (pipe::fmt_texture_by_caps(f) ? abi::kFmtCapTexture : 0u);
    if (render_fmt(d, f)) c |= abi::kFmtCapRender | abi::kFmtCapBlend;
    return depth_fmt(d, f) ? c | abi::kFmtCapRender : c;
}

// FbDev::fixed_exact: the notes of prepare, except closest modes of common paths (docs/gpu-3d-interface.md)
bool vd_fixed_exact(FbDev* self, const pipe::State& st) {
    static const char* const kKept[] = {"trilinear filtering", "mipmaps with other filters for minification and magnification", "clamp with the border",
                                        nullptr};
    return fixed_exact_by_notes(*self, [&] {
        Draw3d p;
        bool failed;
        prepare_uncached(dev_of(self), st, true, p, failed);
        self->fixed_batch_check = p.sum;
    }, kKept);
}

// FbDev::fixed_batch_exact: no colour sum of the drawn triangles of b beyond full intensity
bool vd_fixed_batch_exact(FbDev* self, const pipe::State& st, const tnl::Batch& b) {
    Draw3d p;
    bool failed, on = false;
    fixed_exact_by_notes(*self, [&] { on = prepare_uncached(dev_of(self), st, b.fill, p, failed); });
    for (uint32_t i = 0; on && p.sum && i + 3 <= b.verts; i += 3)
        for (uint32_t k = 0; drawable(b, i) && k < 3; ++k)
            if (sum_clamps(b.vertex(i + k))) return pipe_decline(*self, "colour sum beyond full intensity");
    return true;
}

// A texel of a level stored wider than 8:1: the shorter side is repeated up to an eighth of the longer one
void stretched_texel(const pipe::TexelView& v, uint32_t x, uint32_t y, uint32_t, float out[4]) {
    const uint32_t large = (v.width > v.height ? v.width : v.height) >> kMaxAspect, sw = v.width > large ? v.width : large, sh = v.height > large ? v.height : large;
    const uint32_t cpp = pipe::fmt_info(v.fmt).bytes;
    const auto* at = reinterpret_cast<const uint8_t*>(v.ctx) + v.off + (uint64_t{y * (sh / v.height)} * sw + x * (sw / v.width)) * cpp;
    if (!gpu::sw::texel_unpack(v.fmt, at, out)) out[0] = out[1] = out[2] = 0.0f, out[3] = 1.0f;
}

// FbDev::cpu_tex_view: levels in rows, all levels of a texture of more than 8:1 texel by texel
bool vd_cpu_tex_view(FbDev* self, const pipe::Texture& t, uint32_t level, pipe::TexelView& v) {
    LevelGeom g;
    uint32_t cpp;
    uint64_t size;
    if (!sampled(dev_of(self), t) || !tex_geom(t, is_vsa(dev_of(self)), level, g, cpp, size) || t.mem.vram + size > self->vram_bytes) return false;
    const uint32_t lw = fixed::log2_floor(t.width), lh = fixed::log2_floor(t.height);
    v.off = t.mem.vram + g.off, v.slice = size, v.width = g.width / g.rep_x, v.height = g.height / g.rep_y, v.fmt = t.fmt;
    if ((lw > lh ? lw - lh : lh - lw) <= kMaxAspect) v.pitch = g.width * cpp;
    else v.texel = stretched_texel, v.ctx = const_cast<const uint32_t*>(self->pixels);
    return true;
}

} // namespace

void init_pipe(VoodooDev* d) {
    FbDev& b = d->base;
    b.pipe_caps = vd_pipe_caps, b.pipe_fmt_caps = vd_pipe_fmt_caps;
    b.pipe_tex_size = vd_pipe_tex_size, b.pipe_tex_write = vd_pipe_tex_write, b.pipe_tex_read = vd_pipe_tex_read;
    b.pipe_clear = vd_pipe_clear, b.pipe_blit = vd_pipe_blit, b.draw_tris = vd_draw_tris;
    b.fixed_exact = vd_fixed_exact, b.fixed_batch_exact = vd_fixed_batch_exact, b.cpu_tex_view = vd_cpu_tex_view;
    if (is_sst(d)) sst_init_pipe(d);
    else init_tiles(d);
    // vertices are 12.4 fixed point: within -2048 and 2048 with a margin for the setup rounding
    b.tnl_coord_min = -2047.0f, b.tnl_coord_max = 2047.0f;
}

} // namespace fb::voodoo
