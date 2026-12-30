// NVIDIA Tegra20/30 GR3D on the FbDev: power, caps, shaders, draws, clears, layouts, CPU access and fences
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/mem.h"
#include "drivers/nvidia-tegra/accel2d.h"
#include "drivers/nvidia-tegra/gr3d_compute.h"
#include "drivers/nvidia-tegra/gr3d_draw.h"
#include "drivers/nvidia-tegra/gr3d_fallback.h"
#include "drivers/nvidia-tegra/layout.h"

namespace fb::tegra {

namespace gr3d {

namespace P = gpu::pipe;
namespace S = gpu::shader;
using abi::PipeFmt;

namespace {

constexpr uint32_t f2u(float f) { return __builtin_bit_cast(uint32_t, f); }
constexpr uint32_t kMcClient3d = 12, kMcClient3d2 = 13; // Linux tegra30.c TEGRA30_MC_RESET_3D, _3D2
constexpr uint32_t kTexAlign = kFaceAlign;              // cube faces; the sampler drops the low 5 address bits

Gr3d& gs() { return g_gr3d; }

// ---- caps ----

void caps(FbDev*, abi::PipeCaps& c) {
    c.level = c.hw_level = static_cast<uint32_t>(abi::PipeLevel::kSm2);
    c.features = abi::kPipeFeatHw | abi::kPipeFeatVertexHw | abi::kPipeFeatNpot | abi::kPipeFeatTexCube |
                 abi::kPipeFeatTexCompressed | abi::kPipeFeatIndepBlend | abi::kPipeFeatIndepEnable |
                 abi::kPipeFeatShadow | abi::kPipeFeatInstancing | abi::kPipeFeatCompute;
    // grate_screen.c
    c.max_tex_size = c.max_cube_size = kMaxTexSize;
    c.max_tex3d_size = 0, c.max_layers = 1;
    c.max_fs_units = fp::kNumSamplers - 1u; // the last unit is for the logic op table
    c.max_vs_units = 0;
    c.max_targets = fp::kMaxRts;
    c.max_attribs = vp::kAttribs;
    c.max_varyings = vp::kTegra.exports - 1u;
    c.max_cbuf_vec4s = 128 + 8;
    c.max_vs_insts = vp::kTegra.insns, c.max_fs_insts = 0, c.max_temps = 16;
    c.max_point_size = f2u(8192.0f), c.max_line_width = f2u(8192.0f);
    c.point_size_gran = c.line_width_gran = f2u(0.1f);
    c.sample_counts = 1;
    c.max_cs_threads = 256, c.max_cs_size_x = 256, c.max_cs_size_y = 256, c.max_cs_size_z = 1;
    c.max_cs_shared = 0, c.max_cs_storage_bufs = fp::kMaxRts;
}

uint32_t fmt_caps(FbDev*, PipeFmt f) {
    uint32_t caps = 0, hw = 0, type = 0, comps = 0;
    uint8_t swz[4];
    if (rt_format(f, true, hw, swz)) caps |= abi::kFmtCapRender | (f != PipeFmt::kR32G32B32A32Float ? abi::kFmtCapBlend : 0u);
    if (f == PipeFmt::kZ16Unorm || f == PipeFmt::kZ24UnormS8Uint) caps |= abi::kFmtCapRender;
    TexFmt tf;
    if (tex_format(f, tf) && !tf.depth) caps |= abi::kFmtCapFilter;
    if (attrib_format(f, type, comps)) caps |= abi::kFmtCapVertex;
    return caps;
}

// ---- shaders ----

P::Shader* shader_create(FbDev* fb, const S::Module& ir) {
    Gr3d& g = gs();
    if (ir.stage != S::Stage::kVertex && ir.stage != S::Stage::kFragment && ir.stage != S::Stage::kCompute) {
        pipe_decline(*fb, "shader stage");
        return nullptr;
    }
    ShaderObj* o = usr::make<ShaderObj>();
    if (!o) return nullptr;
    o->stage = ir.stage, o->id = new_id(g);
    if (ir.stage == S::Stage::kVertex) {
        o->ok = vp::compile(ir, vp::kTegra, o->vp, &o->why);
        o->colors_clamped = true;
        for (size_t e = 0; o->ok && e < o->vp.exports.size(); ++e) {
            const vp::Export& x = o->vp.exports[e];
            if ((x.sem == S::Sem::kColor || x.sem == S::Sem::kBackColor) && !x.clamped) o->colors_clamped = false;
        }
    } else if (ir.stage == S::Stage::kCompute) {
        o->ok = detail_cs::lower_compute_to_fs(ir, o->cs.fs_ir, o->cs, &o->why);
        if (o->ok) {
            Variant* v = usr::make<Variant>();
            if (v) {
                v->id = new_id(g);
                v->ok = fp::compile(o->cs.fs_ir, v->key, v->prog, &v->why);
                o->ok = v->ok, o->why = v->why;
                if (!o->variants.push(v)) usr::destroy(v), o->ok = false;
            } else {
                o->ok = false;
            }
        }
    } else {
        for (size_t i = 0; i < ir.code.size(); ++i) o->kills |= ir.code[i].op == S::Op::kKill;
        // a first variant for the default state reports what the hardware cannot run at once
        Variant* v = usr::make<Variant>();
        if (v) {
            v->id = new_id(g);
            v->ok = fp::compile(ir, v->key, v->prog, &v->why);
            o->ok = v->ok, o->why = v->why;
            if (!o->variants.push(v)) usr::destroy(v), o->ok = false;
        }
    }
    if (!o->ok) {
        pipe_decline(*fb, o->why ? o->why : "shader");
        for (size_t i = 0; i < o->variants.size(); ++i) usr::destroy(o->variants[i]);
        usr::destroy(o);
        return nullptr;
    }
    return reinterpret_cast<P::Shader*>(o);
}

void shader_destroy(FbDev*, P::Shader* sh) {
    ShaderObj* o = obj(sh);
    if (!o) return;
    fallback_release(*o);
    for (size_t i = 0; i < o->variants.size(); ++i) usr::destroy(o->variants[i]);
    usr::destroy(o);
}

// ---- draws ----

bool draw_hook(FbDev* fb, P::State& st, const P::Draw& d) {
    const char* why = nullptr;
    if (!gs().drv->gr3d_on) return pipe_decline(*fb, "gr3d off");
    if (!draw(gs(), st, d, &why)) return pipe_decline(*fb, why ? why : "draw");
    return true;
}

bool draw_supported_hook(FbDev* fb, const P::State& st, const P::Draw& d) {
    const char* why = nullptr;
    uint32_t val = FbDev::kPipeNoReasonVal;
    if (!gs().drv->gr3d_on) return pipe_decline(*fb, "gr3d off");
    if (!draw_supported(gs(), st, d, &why, val)) return pipe_decline(*fb, why ? why : "draw", val);
    return true;
}

bool dispatch_supported_hook(FbDev* fb, const P::State& st, const P::Dispatch& d) {
    const char* why = nullptr;
    uint32_t groups[3] = {};
    if (!detail_cs::dispatch_validate(gs(), st, d, false, groups, &why))
        return pipe_decline(*fb, why ? why : "dispatch");
    return true;
}

bool dispatch_hook(FbDev* fb, P::State& st, const P::Dispatch& d) {
    const char* why = nullptr;
    if (!detail_cs::dispatch_run(gs(), st, d, &why)) return pipe_decline(*fb, why ? why : "dispatch");
    return true;
}

// ---- clears with the 2D engine ----

uint32_t unorm(float v, uint32_t max) {
    const float c = v <= 0.0f ? 0.0f : v >= 1.0f ? 1.0f : v;
    return static_cast<uint32_t>(c * static_cast<float>(max) + 0.5f);
}

// The colour as the target stores it (in memory order of a little-endian word)
bool pack_color(PipeFmt f, const float* c, uint32_t& out) {
    switch (f) {
    case PipeFmt::kR8G8B8A8Unorm: out = unorm(c[0], 255) | unorm(c[1], 255) << 8 | unorm(c[2], 255) << 16 | unorm(c[3], 255) << 24; return true;
    case PipeFmt::kB8G8R8A8Unorm: out = unorm(c[2], 255) | unorm(c[1], 255) << 8 | unorm(c[0], 255) << 16 | unorm(c[3], 255) << 24; return true;
    case PipeFmt::kB5G6R5Unorm: out = unorm(c[2], 31) | unorm(c[1], 63) << 5 | unorm(c[0], 31) << 11; return true;
    case PipeFmt::kB4G4R4A4Unorm: out = unorm(c[2], 15) | unorm(c[1], 15) << 4 | unorm(c[0], 15) << 8 | unorm(c[3], 15) << 12; return true;
    // stored as A1B5G5R5 (gr3d_tex.cc)
    case PipeFmt::kB5G5R5A1Unorm: out = unorm(c[3], 1) | unorm(c[2], 31) << 1 | unorm(c[1], 31) << 6 | unorm(c[0], 31) << 11; return true;
    case PipeFmt::kR8Unorm: out = unorm(c[0], 255); return true;
    case PipeFmt::kR8G8Unorm: out = unorm(c[0], 255) | unorm(c[1], 255) << 8; return true;
    default: return false;
    }
}

struct Fill {
    Surface s;
    uint32_t value;
};

bool clear_hook(FbDev* fb, P::State& st, const P::Clear& cl) {
    Gr3d& g = gs();
    const bool masks = !(cl.mask & abi::kPipeClearNoMasks);
    gpu::Vec<Fill> fills;
    uint32_t x0 = 0, y0 = 0, x1 = ~0u, y1 = ~0u;
    if (st.scissor_en) {
        x0 = st.scissor.x, y0 = st.scissor.y;
        x1 = st.scissor.x + st.scissor.w, y1 = st.scissor.y + st.scissor.h;
    }
    if (cl.mask & abi::kPipeClearColor)
        for (uint32_t i = 0; i < st.ncolor; ++i) {
            if (!st.color[i].valid()) continue;
            if (masks && st.blend[i].color_mask != 0xf) return pipe_decline(*fb, "masked colour clear");
            Rt r;
            uint32_t v;
            if (!color_rt(*g.drv, st.color[i], r) || !r.s2d.iova) return pipe_decline(*fb, "colour clear target");
            if (!pack_color(st.color[i].fmt, cl.color, v)) return pipe_decline(*fb, "colour clear format");
            if (!fills.push({r.s2d, v})) return false;
        }
    if (cl.mask & (abi::kPipeClearDepth | abi::kPipeClearStencil) && st.zs.valid()) {
        Rt d, s;
        bool has_s = false;
        if (!zs_rt(*g.drv, st.zs, d, s, has_s)) return pipe_decline(*fb, "depth clear target");
        if (cl.mask & abi::kPipeClearDepth && !fills.push({d.s2d, unorm(cl.depth, 0xffff)})) return false;
        if (cl.mask & abi::kPipeClearStencil && has_s) {
            const uint8_t wm = st.ds.front.writemask;
            if (masks && wm != 0xff) return pipe_decline(*fb, "masked stencil clear");
            if (!fills.push({s.s2d, cl.stencil})) return false;
        }
    }
    if (fills.empty()) return true;
    sync_before_2d(g);
    (void)gr2d_flush(*g.drv);
    Device& dev = g.drv->dev;
    Stream s;
    if (!stream_begin(dev, s, static_cast<uint32_t>(fills.size()) * 17u + 4u)) return pipe_decline(*fb, "command stream");
    bool ok = true;
    for (size_t i = 0; i < fills.size() && ok; ++i) {
        const Surface& f = fills[i].s;
        const uint32_t xe = x1 < f.width ? x1 : f.width, ye = y1 < f.height ? y1 : f.height;
        if (x0 >= xe || y0 >= ye) continue;
        ok = gr2d_fill(s, f, x0, y0, xe - x0, ye - y0, fills[i].value);
    }
    if (!s.n) s.push(op::kNop);
    uint32_t fence = 0;
    const bool sent = stream_submit(dev, dev.gr2d, kClassGr2d, s, fence);
    g.pending2d = true;
    if (!ok || !sent) return pipe_decline(*fb, "2D fill");
    return true;
}

// ---- texture and depth layouts, CPU access ----

uint64_t tex_size(FbDev*, const P::Texture& t) {
    TexLayout l;
    return tex_layout(t, l) ? (l.bytes + 4095u) & ~uint64_t{4095u} : 0u;
}
uint64_t tex_align(FbDev*, const P::Texture&) { return kTexAlign; }

uint64_t zs_size(FbDev*, PipeFmt fmt, uint32_t w, uint32_t h, uint32_t) {
    TexLayout l;
    return zs_layout(fmt, w, h, l) ? (l.bytes + 4095u) & ~uint64_t{4095u} : 0u;
}
uint64_t zs_align(FbDev*, PipeFmt, uint32_t, uint32_t, uint32_t) { return kTexAlign; }

bool layout_of(const P::Texture& t, TexLayout& l) {
    if (t.driver_zs) return zs_layout(t.fmt, t.width, t.height, l);
    return tex_layout(t, l);
}

// Rows of a level between the CPU and the texture; Z24S8 is split into the D16 and S8 planes
bool tex_access(FbDev* fb, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w,
                uint32_t h, uint8_t* data, bool to_data) {
    Gr3d& g = gs();
    TexLayout l;
    if (!layout_of(t, l) || level >= l.levels || layer >= l.layers || !w || !h) return pipe_decline(*fb, "texture access");
    const uint32_t lw = l.width >> level ? l.width >> level : 1u, lh = l.height >> level ? l.height >> level : 1u;
    if (x >= lw || w > lw - x || y >= lh || h > lh - y) return pipe_decline(*fb, "texture region");
    if (!idle(g)) return false;
    uint8_t* base = g.drv->cpu(t.mem.vram);
    if (l.compressed) {
        const uint32_t bx = x / 4u, by = y / 4u, bw = (w + 3u) / 4u, bh = (h + 3u) / 4u;
        tex_rows(l, base, level, layer, bx, by, bw, bh, data, bw * l.cpp, to_data);
        return true;
    }
    if (!l.stencil) {
        tex_rows(l, base, level, layer, x, y, w, h, data, w * l.cpp, to_data);
        return true;
    }
    // packed z24 | s8 << 24 words
    gpu::Vec<uint8_t> z, s;
    if (!z.resize(size_t{w} * 2u) || !s.resize(w)) return false;
    for (uint32_t r = 0; r < h; ++r) {
        uint8_t* row = data + size_t{r} * w * 4u;
        if (!to_data)
            for (uint32_t i = 0; i < w; ++i) {
                const uint32_t v = row[i * 4u] | row[i * 4u + 1u] << 8 | row[i * 4u + 2u] << 16 | uint32_t{row[i * 4u + 3u]} << 24;
                const uint32_t z16 = (v & 0xffffffu) >> 8;
                z[i * 2u] = static_cast<uint8_t>(z16), z[i * 2u + 1u] = static_cast<uint8_t>(z16 >> 8);
                s[i] = static_cast<uint8_t>(v >> 24);
            }
        tex_rows(l, base, 0, 0, x, y + r, w, 1, z.data(), w * 2u, to_data);
        tex_rows(l, base, 0, 0, x, y + r, w, 1, s.data(), w, to_data, 1);
        if (to_data)
            for (uint32_t i = 0; i < w; ++i) {
                const uint32_t z16 = z[i * 2u] | z[i * 2u + 1u] << 8;
                const uint32_t v = (z16 << 8 | z16 >> 8) | uint32_t{s[i]} << 24;
                row[i * 4u] = static_cast<uint8_t>(v), row[i * 4u + 1u] = static_cast<uint8_t>(v >> 8);
                row[i * 4u + 2u] = static_cast<uint8_t>(v >> 16), row[i * 4u + 3u] = static_cast<uint8_t>(v >> 24);
            }
    }
    return true;
}

bool tex_write(FbDev* fb, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w,
               uint32_t h, const void* data) {
    return tex_access(fb, t, level, layer, x, y, w, h, const_cast<uint8_t*>(static_cast<const uint8_t*>(data)), false);
}
bool tex_read(FbDev* fb, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w,
              uint32_t h, void* data) {
    return tex_access(fb, t, level, layer, x, y, w, h, static_cast<uint8_t*>(data), true);
}

// ---- colour buffers in 16x16 tiles ----

bool color_layout(FbDev*, ColorSurf& s) {
    uint32_t hw;
    uint8_t swz[4];
    const uint32_t cpp = P::fmt_info(s.fmt).bytes;
    if (!(s.use & abi::kTexUseTarget) || !rt_format(s.fmt, false, hw, swz) || (cpp != 1 && cpp != 2 && cpp != 4) ||
        !s.width || !s.height || s.width > kMaxTexSize || s.height > kMaxTexSize)
        return false;
    s.tiling = kTilingTiled;
    s.pitch = align_up(s.width * cpp, kTiledPitchAlign);
    s.bytes = surface_bytes(s.pitch, s.height, true);
    // the display scans out 32 bit tiles (driver.cc scanout_layout)
    s.shows = (s.use & abi::kTexUseScanout) && s.fmt == PipeFmt::kB8G8R8A8Unorm;
    s.align = s.shows ? 4096u : 1024u;
    return true;
}

bool scanout_layout(uint64_t off, bool& tiled, uint32_t& pitch) {
    const Gr3d& g = gs();
    for (size_t i = 0; i < g.shown.size(); ++i)
        if (g.shown[i].off == off) return tiled = true, pitch = g.shown[i].pitch, true;
    return false;
}

bool color_show(FbDev* fb, const ColorSurf& s, bool vsync) {
    Gr3d& g = gs();
    if (s.tiling != kTilingTiled || s.fmt != PipeFmt::kB8G8R8A8Unorm || s.width != fb->width || s.height != fb->height ||
        !fb->hw_set_scanout || s.vram_off > 0xffffffffu)
        return false;
    bool known = false;
    for (size_t i = 0; i < g.shown.size(); ++i) known |= g.shown[i].off == s.vram_off;
    if (!known && !g.shown.push({s.vram_off, s.bytes, s.pitch})) return false;
    // the display reads the buffer as soon as it latches it
    if (!idle(g)) return false;
    return fb->hw_set_scanout(fb, static_cast<uint32_t>(s.vram_off), vsync);
}

void tiled_rows(const ColorSurf& s, const P::Rect& r, uint8_t* data, bool to_data) {
    const uint32_t cpp = P::fmt_info(s.fmt).bytes;
    uint8_t* base = gs().drv->cpu(s.vram_off);
    const uint32_t row = r.w * cpp;
    for (uint32_t y = 0; y < r.h; ++y)
        for (uint32_t xb = 0; xb < row;) {
            const uint32_t at = r.x * cpp + xb, n0 = kTileBytes - at % kTileBytes, n = n0 < row - xb ? n0 : row - xb;
            uint8_t* p = base + tiled_offset(s.pitch, at, r.y + y);
            uint8_t* d = data + size_t{y} * row + xb;
            if (to_data) __builtin_memcpy(d, p, n);
            else __builtin_memcpy(p, d, n);
            xb += n;
        }
}

bool color_cpu_begin(FbDev*, const ColorSurf& s, const P::Rect& r, bool keep, CpuRows& out) {
    Gr3d& g = gs();
    const uint32_t cpp = P::fmt_info(s.fmt).bytes;
    if (s.tiling != kTilingTiled || !r.w || !r.h || r.x + r.w > s.width || r.y + r.h > s.height) return false;
    if (!idle(g) || !g.staging.resize(size_t{r.w} * cpp * r.h)) return false;
    if (keep) tiled_rows(s, r, g.staging.data(), true);
    out.at = g.staging.data(), out.pitch = r.w * cpp;
    return true;
}

void color_cpu_end(FbDev*, const ColorSurf& s, const P::Rect& r, bool written) {
    Gr3d& g = gs();
    const uint32_t cpp = P::fmt_info(s.fmt).bytes;
    if (written && g.staging.size() >= size_t{r.w} * cpp * r.h) tiled_rows(s, r, g.staging.data(), false);
}

void vram_free(FbDev*, uint64_t off, uint64_t bytes) {
    Gr3d& g = gs();
    for (size_t i = 0; i < g.shown.size();) {
        if (g.shown[i].off >= off && g.shown[i].off - off < bytes) {
            g.shown[i] = g.shown[g.shown.size() - 1];
            g.shown.resize(g.shown.size() - 1);
        } else {
            ++i;
        }
    }
}

// ---- fences over both engines: gr2d sync point value << 32 | gr3d's ----

void flush(FbDev*) {
    Gr3d& g = gs();
    (void)job_submit(g.job);
    (void)gr2d_flush(*g.drv);
}

void wait_idle(FbDev*) { (void)idle(gs()); }

uint64_t fence(FbDev*) {
    Gr3d& g = gs();
    (void)job_submit(g.job);
    const uint32_t f2 = gr2d_flush(*g.drv), f3 = g.drv->dev.gr3d.fence;
    return uint64_t{f2} << 32 | f3;
}

bool fence_passed(FbDev*, uint64_t token) {
    const Device& d = gs().drv->dev;
    return syncpt_passed(syncpt_read(d.host, d.gr2d.syncpt), static_cast<uint32_t>(token >> 32)) &&
           syncpt_passed(syncpt_read(d.host, d.gr3d.syncpt), static_cast<uint32_t>(token));
}

// ---- the 2D hooks of attach_2d, ordered after 3D work ----

bool fill_rect(FbDev* fb, uint32_t off, uint32_t pitch_px, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb) {
    Gr3d& g = gs();
    sync_before_2d(g);
    const bool ok = g.fill_rect(fb, off, pitch_px, x, y, w, h, rgb);
    g.pending2d |= ok;
    return ok;
}

bool blit_2d(FbDev* fb, uint32_t doff, uint32_t soff, uint32_t pitch_px, uint32_t dx, uint32_t dy, uint32_t sx,
             uint32_t sy, uint32_t w, uint32_t h) {
    Gr3d& g = gs();
    sync_before_2d(g);
    const bool ok = g.blit_2d(fb, doff, soff, pitch_px, dx, dy, sx, sy, w, h);
    g.pending2d |= ok;
    return ok;
}

bool fill_area(FbDev* fb, const Area& dst, uint32_t w, uint32_t h, uint32_t bytes, uint32_t pixel) {
    Gr3d& g = gs();
    sync_before_2d(g);
    const bool ok = g.fill_area(fb, dst, w, h, bytes, pixel);
    g.pending2d |= ok;
    return ok;
}

bool copy_area(FbDev* fb, const Area& dst, const Area& src, uint32_t w, uint32_t h, uint32_t bytes) {
    Gr3d& g = gs();
    sync_before_2d(g);
    const bool ok = g.copy_area(fb, dst, src, w, h, bytes);
    g.pending2d |= ok;
    return ok;
}

bool power_up(Driver& drv) {
    const Soc& soc = drv.dev.soc;
    const uint32_t clk = kClkGr3d, clk2 = kClkGr3d2;
    if (!partition_power_up(soc, kPart3d, &clk, 1, soc.t30() ? kMcClient3d : ~0u)) return false;
    // Tegra30: the second pixel unit (both written by broadcast)
    return !soc.t30() || partition_power_up(soc, kPart3d1, &clk2, 1, kMcClient3d2);
}

} // namespace

} // namespace gr3d

void attach_gr3d(FbDev& fb, Driver& drv) {
    using namespace gr3d;
    Gr3d& g = g_gr3d;
    if (!drv.gr3d_on) {
        if (!power_up(drv)) return;
        drv.gr3d_on = true;
    }
    g.fb = &fb, g.drv = &drv;
    g.job.drv = &drv;
    // texel (0, 0, 0, 1) of unbound units, a zero attribute byte at kDummyAttribOffset
    if (!g.dummy.valid()) {
        if (!bo_alloc(drv.dev, kPage, g.dummy)) return;
        __builtin_memset(g.dummy.cpu, 0, kPage);
        g.dummy.cpu[3] = 0xff;
    }
    g.fill_rect = fb.hw_fill_rect, g.blit_2d = fb.hw_blit_2d, g.fill_area = fb.hw_fill_area, g.copy_area = fb.hw_copy_area;
    if (g.fill_rect) fb.hw_fill_rect = gr3d::fill_rect;
    if (g.blit_2d) fb.hw_blit_2d = gr3d::blit_2d;
    if (g.fill_area) fb.hw_fill_area = gr3d::fill_area;
    if (g.copy_area) fb.hw_copy_area = gr3d::copy_area;
    fb.hw_flush = flush, fb.hw_wait_idle = wait_idle;
    fb.hw_fence = fence, fb.hw_fence_passed = fence_passed;
    fb.hw_vram_free = vram_free;
    fb.hw_3d_accel = true, fb.hw_stencil = true;
    fb.pipe_caps = caps, fb.pipe_fmt_caps = fmt_caps;
    fb.pipe_shader_create = shader_create, fb.pipe_shader_destroy = shader_destroy;
    fb.pipe_draw = draw_hook, fb.pipe_draw_supported = draw_supported_hook, fb.pipe_clear = clear_hook;
    fb.pipe_dispatch = dispatch_hook, fb.pipe_dispatch_supported = dispatch_supported_hook;
    fb.pipe_tex_size = tex_size, fb.pipe_tex_align = tex_align;
    fb.pipe_tex_write = tex_write, fb.pipe_tex_read = tex_read;
    fb.pipe_zs_size = zs_size, fb.pipe_zs_align = zs_align;
    fb.color_layout = color_layout, fb.color_show = color_show;
    fb.color_cpu_begin = color_cpu_begin, fb.color_cpu_end = color_cpu_end;
    drv.scanout_layout = scanout_layout;
}

} // namespace fb::tegra
