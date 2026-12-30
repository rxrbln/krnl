// intel-i915: i915_3d
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "pnv_profile.h"
#include "i915_internal.h"
#include "fragment.h"
#include "core/mem.h"
#include "core/shader/arb.h"
#include "core/util/sw_pipe.h"

namespace fb::i915 {

// --- PipeLevel::kFixed: triangles of the shared T&L layer, clears, textures and blits of the pipe commands ---

// Address of the first pixel of a surface and its pitch in bytes
bool i915_surface(const I915Dev* d, const pipe::Surface& s, uint32_t& off, uint32_t& pitch) {
    uint64_t at = s.mem.vram;
    const uint64_t end = vram_end(d->base, at);
    if (d->gen == I915Gen::kPnv && d->lvds_active &&
        (at >= end || s.mem.size > end - at)) return false;
    pitch = s.pitch;
    if (!s.pitch) {
        pipe::Texture t;
        t.fmt = s.fmt, t.target = s.target, t.width = s.tex_width, t.height = s.tex_height, t.depth = s.depth, t.levels = s.levels;
        const Layout layout(t, d->gen != I915Gen::kI915);
        at += layout.offset(s.level, s.layer), pitch = layout.pitch;
    }
    if (d->gen == I915Gen::kPnv && d->lvds_active) {
        const uint32_t row = s.width * pipe::fmt_info(s.fmt).bytes;
        if (!s.width || !s.height || row > pitch || at < s.mem.vram ||
            at - s.mem.vram + uint64_t{pitch} * (s.height - 1u) + row > s.mem.size) return false;
    }
    off = static_cast<uint32_t>(at);
    return !(pitch & 3u) && pitch <= kMaxPitch && s.width <= kMaxDim && s.height <= kMaxDim && at + uint64_t{pitch} * s.height <= end;
}

// Size of the target, false: none. Without a colour buffer the depth buffer is in its place, and not written as one.
bool i915_targets(const I915Dev* d, const pipe::Surface& color, const pipe::Surface& zs, pipe::Rect& size, Commands& c) {
    const pipe::Surface& first = color.valid() ? color : zs;
    uint32_t off, pitch, formats = color.valid() ? color_format(color.fmt) : color_format(PipeFmt::kB8G8R8A8Unorm);
    if (!first.valid()) return pipe_decline(d->base, "draw: no target");
    if (!formats) return pipe_decline(d->base, "draw: colour format", static_cast<uint32_t>(color.fmt));
    if (!i915_surface(d, first, off, pitch)) return pipe_decline(d->base, "draw: colour buffer", first.width);
    size = {0, 0, first.width, first.height};
    c.put(k3dCmdBufInfo), c.put(kBuf3dIdColorBack | pitch), c.put(off);
    if (zs.valid()) {
        if (!i915_surface(d, zs, off, pitch)) return pipe_decline(d->base, "draw: depth buffer", zs.width);
        c.put(k3dCmdBufInfo), c.put(kBuf3dIdDepth | pitch), c.put(off);
        if (zs.fmt == PipeFmt::kZ24UnormS8Uint) formats |= kDepthFrmt24Fixed8Other;
        size.w = size.w < zs.width ? size.w : zs.width, size.h = size.h < zs.height ? size.h : zs.height;
    }
    constexpr uint32_t kLodClampFirst = 1u << 28, kNoDepthOffset = 1u << 30;
    c.put(k3dCmdDstBufVars), c.put(kDstOrgHortBiasHalf | kDstOrgVertBiasHalf | kLodClampFirst | formats);
    c.put(k3dCmdDrawRect), c.put(kNoDepthOffset), c.put(0), c.put((size.h - 1u) << 16 | (size.w - 1u)), c.put(0);
    c.close(kTargets);
    return true;
}
// The shader selects the active units. Keep the last installed table
// through untextured draws. If any live entry differs, reload the complete
// active table so the map and sampler masks always cover the program.
static bool table_installed(I915Dev::Table& table, const uint32_t* packet) {
    const uint32_t mask = packet[1];
    const uint32_t* words = packet + 2;
    bool same = !(mask & ~table.mask);
    for (unsigned u = 0; u < kMaxPipeUnits; ++u) {
        if (!(mask & (1u << u))) continue;
        if (!same || __builtin_memcmp(table.words[u], words, 12)) {
            __builtin_memcpy(table.words[u], words, 12);
            same = false;
        }
        words += 3;
    }
    if (!same) table.mask = mask;
    return same;
}

static void changed_immediate(I915Dev* d, const uint32_t* p, const uint32_t* prev) {
    // immediate_state packs S2..S6 in order. S0/S1 are vertex-buffer state.
    uint32_t load = 0, n = 0;
    for (unsigned i = 0; i < 5; ++i)
        if (p[i + 1] != prev[i + 1]) load |= kI1LoadS2 << i, ++n;
    if (!n) return;
    i915_ring_emit(d, k3dCmdLoadStateImm1 | load | (n - 1u));
    for (unsigned i = 0; i < 5; ++i)
        if (load & (kI1LoadS2 << i)) i915_ring_emit(d, p[i + 1]);
}

static void changed_dynamic(I915Dev* d, const uint32_t* p, const uint32_t* prev) {
    // Match dynamic_state's packet boundaries, including the two-word
    // blend colour and stipple commands and the three-word scissor rectangle.
    constexpr unsigned lengths[] = {1, 1, 1, 2, 1, 2, 1, 3};
    for (unsigned n : lengths) {
        if (__builtin_memcmp(p, prev, n * 4u))
            for (unsigned i = 0; i < n; ++i) i915_ring_emit(d, p[i]);
        p += n;
        prev += n;
    }
}

void i915_pipe_state(I915Dev* d, const Commands& c) {
    const bool all = !d->pipe_valid;
    const bool compact = d->gen == I915Gen::kPnv && (pnvtime::options & 2048u);
    const auto start = d->ring_tail;
    const auto& old = d->pipe_state;
    const bool targets = all || !c.same(old, kTargets);
    // The old target may be a texture now. Do not drop engine transitions.
    if (targets || d->last_engine != 2u) i915_ring_emit(d, kMiFlush);
    if (all || !compact) {
        i915_invalidate_cache(d);
        d->tables[0].mask = d->tables[1].mask = 0;
    }
    if (all)
        for (const uint32_t v : kInvariant) i915_ring_emit(d, v);
    uint32_t saved = 0;
    bool changed = false;
    for (uint32_t g = 0; g < kGroups; ++g) {
        if (g == kTargets ? !targets : !all && c.same(old, g)) continue;
        changed = true;
        const auto* p = c.dw + c.begin(g);
        const uint32_t n = c.end[g] - c.begin(g);
        if (!n) continue;
        const auto before = d->ring_tail;
        if (compact && (g == kMaps || g == kSamplers) && table_installed(d->tables[g - kMaps], p)) {
            saved += n * 4u;
            continue;
        }
        if (compact && !all && g == kImmediate && n == 6 && old.end[g] - old.begin(g) == n)
            changed_immediate(d, p, old.dw + old.begin(g));
        else if (compact && !all && g == kDynamic && n == 12 && old.end[g] - old.begin(g) == n)
            changed_dynamic(d, p, old.dw + old.begin(g));
        else
            for (uint32_t i = 0; i < n; ++i) i915_ring_emit(d, p[i]);
        saved += n * 4u - ((d->ring_tail - before) & (d->ring_bytes - 1u));
    }
    if (pnvtime::s.running) {
        pnvtime::s.state_saved += saved;
        pnvtime::s.state_emitted += (d->ring_tail - start) & (d->ring_bytes - 1u);
        if (d->ring_tail == start) ++pnvtime::s.state_hits;
    }
    if (!compact) d->pipe_state = c;
    else if (changed) {
        __builtin_memcpy(d->pipe_state.dw, c.dw, c.n * 4u);
        __builtin_memcpy(d->pipe_state.end, c.end, sizeof(c.end));
        d->pipe_state.n = c.n;
    }
    d->pipe_valid = true;
    d->last_engine = 2u;
}

// Colour, depth and stencil as one rectangle of the 3D engine, with all masks
bool i915_pipe_clear(FbDev* self, pipe::State& st, const pipe::Clear& c) {
    auto* d = reinterpret_cast<I915Dev*>(self);
    const bool all = c.mask & abi::kPipeClearNoMasks;
    const pipe::Surface none{};
    const pipe::Surface &color = (c.mask & abi::kPipeClearColor) && st.ncolor ? st.color[0] : none;
    const pipe::Surface &zs = c.mask & (abi::kPipeClearDepth | abi::kPipeClearStencil) ? st.zs : none;
    if (!color.valid() && !zs.valid()) return true;
    Commands to;
    Fragment f;
    VertexFormat v;
    pipe::Rect size, clip;
    if (color.valid()) f.s6 |= kS6Color, f.s5 |= write_disables(all ? 15u : st.blend[0].color_mask);
    if (zs.valid() && (c.mask & abi::kPipeClearDepth) && (all || st.ds.depth_write)) f.s6 |= kS6DepthTest | kS6DepthWrite;
    if (zs.fmt == PipeFmt::kZ24UnormS8Uint && (c.mask & abi::kPipeClearStencil)) {
        f.s5 |= kS5Stencil | uint32_t{c.stencil} << 16 | 0222u << 4; // replace in every case
        f.modes4 = (f.modes4 & ~255u) | (all ? 255u : st.ds.front.writemask);
    }
    if (!i915_targets(d, color, zs, size, to)) return false;
    if (!clip_rect(st, size.w, size.h, clip)) return true;
    immediate_state(v, f, to), dynamic_state(f, clip, to);
    to.close(kMaps), to.close(kSamplers);
    to.put(k3dCmdPixelShaderConst | 4u), to.put(1), put_constant(to, c.color), to.close(kConstants);
    Program p(to);
    p.result({kRegC, 0}), p.finish(), to.close(kProgram);
    const float x[2] = {static_cast<float>(clip.x), static_cast<float>(clip.x + clip.w)}, y[2] = {static_cast<float>(clip.y), static_cast<float>(clip.y + clip.h)};
    return i915_pipe_tris(d, to, v.dwords, 6, [&](uint32_t i, auto& put) {
        const uint32_t corner = i < 3u ? i : i - 2u; // 0 1 2, 1 2 3
        put(fm::bits(x[corner & 1u])), put(fm::bits(y[corner >> 1])), put(fm::bits(fm::clamp(c.depth, 0.0f, 1.0f))), put(fm::bits(1.0f)), put(0);
    });
}

static bool draw_batch(FbDev* self, const pipe::State& st, const tnl::Batch& b, const gpu::shader::Module* m,
                       const float (*constants)[4], uint32_t count) {
    pnvtime::Scope timing(pnvtime::Driver);
    auto* d = reinterpret_cast<I915Dev*>(self);
    const pipe::Surface none{};
    const pipe::Fixed& ff = *st.ff;
    Commands c;
    pipe::Rect size, clip;
    if (!i915_targets(d, st.ncolor ? st.color[0] : none, st.zs, size, c)) return false;
    if (!clip_rect(st, size.w, size.h, clip)) return true;

    uint32_t units = tnl::tex_units(st), components[kUnits] = {}, projected = 0;
    if (m && (units >> kUnits || ff.fog != abi::PipeFog::kOff || st.ncolor != 1)) return false;
    if (units >> kUnits) note(self, "another texture unit"), units &= (1u << kUnits) - 1u;
    VertexFormat v;
    const bool sum = pipe::color_sum(ff), fog = ff.fog != abi::PipeFog::kOff;
    if (sum) v.specular();
    if (fog) v.fog();
    uint32_t maps[3 * kUnits], samplers[3 * kUnits], n = 0;
    for (uint32_t u = 0; u < kUnits; ++u) {
        if (!(units >> u & 1u)) continue;
        const pipe::TexBinding& tb = st.tex[1][u];
        if (m && (u >= b.units || !texture_ok(tb.tex) || tb.tex.target != PipeTexTarget::k2D)) return false;
        if (!texture_ok(tb.tex)) {
            note(self, "texture of this size or format"), units &= ~(1u << u);
            continue;
        }
        if (d->gen == I915Gen::kPnv && d->lvds_active) {
            const auto& mem = tb.tex.mem;
            const uint64_t bytes = i915_pipe_tex_size(self, tb.tex);
            const uint64_t end = vram_end(*self, mem.vram);
            if (!bytes || bytes > mem.size || mem.vram >= end || bytes > end - mem.vram)
                return pipe_decline(*self, "draw: texture backing");
        }
        const bool cube = tb.tex.target == PipeTexTarget::kCube;
        bool q = false;
        for (uint32_t i = 0; i < b.verts && !q && !cube; ++i) q = b.tex(i, u)[3] != 1.0f;
        components[u] = m || q ? 4u : coords(tb.tex.target), projected |= uint32_t{q} << u;
        v.texture(u, components[u]);
        texture_state(self, tb, u, d->gen != I915Gen::kI915, maps + n, samplers + n), n += 3u;
    }
    Fragment f;
    fragment_state(self, st, b.fill, size.h, f);
    immediate_state(v, f, c), dynamic_state(f, clip, c);
    auto tables = [&](uint32_t cmd, const uint32_t* dw, Group g) {
        if (n) c.put(cmd | n), c.put(units);
        for (uint32_t i = 0; i < n; ++i) c.put(dw[i]);
        c.close(g);
    };
    tables(k3dCmdMapState, maps, kMaps), tables(k3dCmdSamplerState, samplers, kSamplers);
    if (m) {
        const char* reason = nullptr;
        if (!lower_fragment(c, units, *m, constants, count, &reason)) return pipe_decline(*self, reason);
    } else {
        fragment_constants(st, units, c), c.close(kConstants);
        fragment_program(st, units, projected, c), c.close(kProgram);
    }

    return i915_pipe_tris(d, c, v.dwords, b.verts, [&](uint32_t i, auto& put) {
        const tnl::Vertex& t = b.vertex(i);
        put(fm::bits(t.x)), put(fm::bits(t.y)), put(fm::bits(t.z)), put(fm::bits(t.rhw)), put(t.argb);
        if (sum) put(t.spec);
        if (fog) put(fm::bits(static_cast<float>(t.spec >> 24) * (1.0f / 255.0f)));
        for (uint32_t u = 0; u < kUnits; ++u)
            for (uint32_t k = 0; k < components[u]; ++k) put(fm::bits(b.tex(i, u)[k]));
    });
}

// Test a dependent two-sampler lookup followed by modulation in the scratch page.
// The red lookup offsets U into the green half. Both direct coordinates hit blue.
bool pineview_fragment_test(I915Dev* d, uint32_t test) {
    namespace sh = gpu::shader;
    auto& fb = d->base;
    if (!d->ring_ready || d->gen != I915Gen::kPnv || (test & 4095u) ||
        uint64_t{test} + 4096u > fb.vram_bytes) return false;
    static constexpr char code[] =
        "!!ARBfp1.0\nTEMP lookup, sample;\n"
        "TEX lookup, fragment.texcoord[1], texture[1], 2D;\n"
        "MAD lookup, lookup, program.env[0].w, fragment.texcoord[0];\n"
        "TEX sample, lookup, texture[0], 2D;\n"
        "MUL result.color, sample, program.env[1];\nEND";
    struct Probe {
        pipe::State st;
        pipe::Fixed ff;
        sh::arb::Program fp;
    };
    auto* p = gpu::make<Probe>();
    if (!p) return false;
    auto& st = p->st;
    st.ff = &p->ff;
    st.ncolor = 1;
    auto& color = st.color[0];
    color.mem = {test, 1024};
    color.width = color.height = color.tex_width = color.tex_height = 16;
    color.pitch = 64;
    color.fmt = PipeFmt::kB8G8R8A8Unorm;
    for (unsigned i = 0; i < 2; ++i) {
        auto& u = p->ff.unit[i];
        u.flags = abi::kPipeEnvEnable;
        u.env.operand_a[0] = static_cast<uint32_t>(PipeEnvOperand::kAlpha);
        auto& tex = st.tex[1][i].tex;
        tex.mem = {test + 1024u * (1u + i), 1024};
        tex.width = tex.height = 16;
        tex.fmt = color.fmt;
        tex.driver_layout = true;
    }
    struct Point {
        tnl::Vertex v;
        float uv[8] = {0.25f, 0.25f, 0, 1, 0.25f, 0.25f, 0, 1};
    };
    Point tri[] = {{{0, 0, 0, 1, 0xffffffffu, 0}}, {{16, 0, 0, 1, 0xffffffffu, 0}}, {{0, 16, 0, 1, 0xffffffffu, 0}}};
    const tnl::Batch b{reinterpret_cast<const float*>(tri), sizeof(Point) / sizeof(float), 3, 2};
    auto* pixels = fb.pixels + test / 4u;
    for (unsigned i = 0; i < 256; ++i) {
        pixels[i] = 0x12345678u;
        pixels[768 + i] = 0x12345678u;
        pixels[256 + i] = i % 16 < 8 ? 0xff0000ffu : 0xff00ff00u;
        pixels[512 + i] = 0xffff0000u;
    }
    i915_mb();
    const float env[2][4] = {{0, 0, 0, 0.5f}, {1, 1, 1, 0}};
    st.fs_ir = &p->fp.m;
    st.cb[1][0].cpu = reinterpret_cast<const uint8_t*>(env);
    st.cb[1][0].bytes = sizeof(env);
    const bool ok = sh::arb::compile(sh::Stage::kFragment, code, sizeof(code) - 1, {}, p->fp) &&
                    i915_draw_tris(&fb, st, b);
    i915_wait_idle(&fb);
    gpu::destroy(p);
    i915_invalidate_cache(d);
    if (!ok || !d->ring_ready) return false;
    for (unsigned i = 0; i < 256; ++i) {
        const unsigned sum = i / 16 + i % 16;
        if (pixels[768 + i] != 0x12345678u || pixels[512 + i] != 0xffff0000u ||
            pixels[256 + i] != (i % 16 < 8 ? 0xff0000ffu : 0xff00ff00u) ||
            (sum != 15 && pixels[i] != (sum < 15 ? 0x0000ff00u : 0x12345678u))) return false;
    }
    return true;
}

bool i915_draw_tris(FbDev* self, const pipe::State& st, const tnl::Batch& b) {
    if (st.fs_ir && st.ff) {
        const auto& cb = st.cb[1][0];
        if ((cb.bytes & 15u) || (cb.bytes && (!cb.cpu || (reinterpret_cast<uintptr_t>(cb.cpu) & 3u)))) return false;
        return i915_draw_fragment(self, st, b, *st.fs_ir, reinterpret_cast<const float (*)[4]>(cb.cpu), cb.bytes / 16u);
    }
    return draw_batch(self, st, b, nullptr, nullptr, 0);
}

bool i915_draw_fragment(FbDev* self, const pipe::State& st, const tnl::Batch& b, const gpu::shader::Module& m,
                        const float (*constants)[4], uint32_t count) {
    auto* d = reinterpret_cast<I915Dev*>(self);
    if (d->gen != I915Gen::kPnv || !d->ring_ready || !st.ff || !b.data || b.units > kUnits ||
        b.stride < sizeof(tnl::Vertex) / sizeof(float) + b.units * 4u || b.verts % 3u) return false;
    return draw_batch(self, st, b, &m, constants, count);
}

uint64_t i915_pipe_tex_size(FbDev* self, const pipe::Texture& t) {
    const auto* d = reinterpret_cast<const I915Dev*>(self);
    const bool depth = t.fmt == PipeFmt::kZ16Unorm || t.fmt == PipeFmt::kZ24UnormS8Uint;
    if (t.samples > 1 || !(map_format(t.fmt) || depth)) return 0;
    uint32_t most = kMaxDim, layers = 1;
    switch (t.target) {
    case PipeTexTarget::k1D:
    case PipeTexTarget::k2D:
    case PipeTexTarget::kRect: break;
    case PipeTexTarget::k3D: most = kMaxDim3d, layers = kMaxDim3d; break;
    case PipeTexTarget::kCube:
        most = kMaxCubeDim, layers = 6;
        if (!pow2(t.width) || t.height != t.width || t.depth != 6u) return 0;
        break;
    default: return 0;
    }
    if (t.width > most || t.height > most || t.depth > layers || (depth && (layers > 1u || t.levels > 1u))) return 0;
    if (t.target == PipeTexTarget::k3D && pipe::fmt_info(t.fmt).compressed) return 0;
    return Layout(t, d->gen != I915Gen::kI915).size();
}

// Region of a level in rows of memory order
bool i915_tex_rows(I915Dev* d, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                   uint8_t* data, bool write) {
    const Layout layout(t, d->gen != I915Gen::kI915);
    const uint32_t row = (w + layout.block - 1u) / layout.block * layout.bytes, rows = (h + layout.block - 1u) / layout.block;
    const uint64_t end = vram_end(d->base, t.mem.vram);
    if (t.mem.vram >= end || layout.size() > end - t.mem.vram) return false;
    auto* at = const_cast<uint8_t*>(reinterpret_cast<volatile uint8_t*>(d->base.pixels)) + t.mem.vram + layout.offset(level, layer)
               + y / layout.block * layout.pitch + x / layout.block * layout.bytes;
    for (uint32_t j = 0; j < rows; ++j, data += row, at += layout.pitch) __builtin_memcpy(write ? at : data, write ? data : at, row);
    i915_mb();
    return true;
}

bool pnv_upload = false;

// Called at probe only, after GTT verification and before the BO heap is
// published. Leave the stolen region, HWS, guard and ring untouched.
void pineview_upload_init(FbDev* self) {
    auto* d = reinterpret_cast<I915Dev*>(self);
    constexpr size_t reserve = I915Dev::kUploadSlots * I915Dev::kUploadBytes;
    if (d->gen != I915Gen::kPnv || !d->ring_ready || !d->lvds_active || d->upload_base ||
        !self->vram_heap_start || self->vram_bytes <= self->vram_heap_start ||
        self->vram_bytes - self->vram_heap_start < 2 * reserve || (self->vram_bytes & 4095u)) return;
    self->vram_bytes -= reserve;
    d->upload_base = static_cast<uint32_t>(self->vram_bytes);
}

// The caller has validated the texture box. A detached source slot lets the
// CPU copy immediately while older draws still sample the previous contents.
// Ring order and the 3D/BLT flushes protect both sides of the overwrite.
static bool stage_upload(I915Dev* d, const pipe::Texture& t, uint32_t level, uint32_t layer,
                         uint32_t x, uint32_t y, uint32_t w, uint32_t h, const void* data) {
    if (!d->upload_base || !d->ring_ready || !w || !h || t.target != PipeTexTarget::k2D || layer ||
        t.samples > 1 || level >= t.levels || level >= 32 || !data) return false;
    const Layout l(t, true);
    const uint32_t width = t.width >> level ? t.width >> level : 1u;
    const uint32_t height = t.height >> level ? t.height >> level : 1u;
    const auto end = vram_end(d->base, t.mem.vram);
    if (l.block != 1 || !l.bytes || l.bytes > 4 || w > width || x > width - w || h > height || y > height - h ||
        t.mem.vram >= end || l.size() > end - t.mem.vram || l.pitch >= 0x8000u) return false;
    // Use a byte-exact XRGB+alpha BLT, grouping aligned sub-dword pixels.
    const uint32_t row = w * l.bytes;
    const uint64_t dst = t.mem.vram + l.offset(level, 0);
    if (((dst | row | (x * l.bytes)) & 3u) || !row || h > I915Dev::kUploadBytes / row) return false;
    const uint32_t slot = d->upload_next;
    const uint64_t old = d->upload_fence[slot];
    if (old && !pineview_passed(&d->base, old)) return false;
    if (!i915_ring_wait_space(d, 10u)) return false;
    const uint32_t src = d->upload_base + slot * I915Dev::kUploadBytes;
    __builtin_memcpy(const_cast<uint32_t*>(d->base.pixels) + src / 4u, data, row * h);
    i915_mb();
    if (d->last_engine == 2u) i915_ring_emit(d, kMiFlush);
    i915_ring_emit(d, kXySrcCopyBlt | kBltWriteRgb | kBltWriteAlpha | 6u);
    i915_ring_emit(d, kBltDepth32 | (0xCCu << 16) | l.pitch);
    i915_ring_emit(d, y << 16 | (x * l.bytes / 4u));
    i915_ring_emit(d, (y + h) << 16 | ((x + w) * l.bytes / 4u));
    i915_ring_emit(d, static_cast<uint32_t>(dst));
    i915_ring_emit(d, 0);
    i915_ring_emit(d, row);
    i915_ring_emit(d, src);
    i915_ring_commit(d);
    d->last_engine = 1u;
    d->upload_fence[slot] = submit_fence(d);
    d->upload_next = (slot + 1u) % I915Dev::kUploadSlots;
    return d->upload_fence[slot] != 0;
}

// The flush of the wait is followed by another one before the next draw, which then reads the texture again
bool i915_pipe_tex_write(FbDev* self, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                         const void* data) {
    auto* d = reinterpret_cast<I915Dev*>(self);
    if (pnv_upload && stage_upload(d, t, level, layer, x, y, w, h, data)) return true;
    if (d->upload_base && !d->ring_ready) return false;
    i915_wait_idle(self);
    return i915_tex_rows(reinterpret_cast<I915Dev*>(self), t, level, layer, x, y, w, h, const_cast<uint8_t*>(static_cast<const uint8_t*>(data)), true);
}

bool i915_pipe_tex_read(FbDev* self, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                        void* data) {
    i915_wait_idle(self);
    return i915_tex_rows(reinterpret_cast<I915Dev*>(self), t, level, layer, x, y, w, h, static_cast<uint8_t*>(data), false);
}

// Copies of one format and size; gpu-srv does the others on the CPU
bool i915_pipe_blit(FbDev* self, const pipe::Surface& ds, const pipe::Rect& dr, const pipe::Surface& ss, const pipe::Rect& sr,
                    abi::PipeFilter, bool mirror_x, bool mirror_y) {
    auto* d = reinterpret_cast<I915Dev*>(self);
    const pipe::FmtInfo& fi = pipe::fmt_info(ds.fmt);
    uint32_t dst, dpitch, src, spitch;
    if (mirror_x || mirror_y || ds.fmt != ss.fmt || dr.w != sr.w || dr.h != sr.h) return pipe_decline(*self, "blit: scaled, mirrored or converting");
    if (fi.compressed || (fi.bytes != 2u && fi.bytes != 4u)) return pipe_decline(*self, "blit: format", pipe_ev(ds.fmt));
    if (!i915_surface(d, ds, dst, dpitch) || !i915_surface(d, ss, src, spitch)) return pipe_decline(*self, "blit: layout");
    if (!dr.w || !dr.h) return true;
    if (!i915_ring_wait_space(d, 9u)) return pipe_decline(*self, "blit: no ring");
    if (d->last_engine == 2u) i915_ring_emit(d, kMiFlush);
    i915_ring_emit(d, kXySrcCopyBlt | (fi.bytes == 4u ? kBltWriteRgb | kBltWriteAlpha : 0u) | 6u);
    i915_ring_emit(d, (fi.bytes == 4u ? kBltDepth32 : kBltDepth16) | 0xCCu << 16 | dpitch);
    i915_ring_emit(d, dr.y << 16 | dr.x), i915_ring_emit(d, (dr.y + dr.h) << 16 | (dr.x + dr.w));
    i915_ring_emit(d, dst), i915_ring_emit(d, sr.y << 16 | sr.x), i915_ring_emit(d, spitch), i915_ring_emit(d, src);
    i915_ring_commit(d);
    d->last_engine = 1u;
    return true;
}

// --- Programmable PipeLevel::kSm2 backend (SW vertex transform + Gen3 96-bit pixel shader ISA) ---

struct I915PipeShader {
    static constexpr uint32_t kMagic = 0x39313553u; // "915S"
    uint32_t magic = kMagic;
    gpu::shader::Stage stage = gpu::shader::Stage::kFragment;
    pipe::Shader* sw_sh = nullptr; // used by gpu::sw::prepare_triangles (VS execution & input matching)
    PipeFragment frag{};
};

static const I915PipeShader* as_pipe_shader(const pipe::Shader* p) {
    if (!p) return nullptr;
    const auto* s = reinterpret_cast<const I915PipeShader*>(p);
    return s->magic == I915PipeShader::kMagic ? s : nullptr;
}

gpu::pipe::Shader* i915_pipe_shader_create(FbDev* self, const gpu::shader::Module& ir) {
    namespace sh = gpu::shader;
    if (ir.stage != sh::Stage::kVertex && ir.stage != sh::Stage::kFragment) {
        pipe_decline(*self, "i915: unsupported shader stage");
        return nullptr;
    }
    auto* s = gpu::make<I915PipeShader>();
    if (!s) return nullptr;
    s->stage = ir.stage;
    if (ir.stage == sh::Stage::kFragment) {
        const char* why = nullptr;
        if (!compile_pipe_fragment(ir, s->frag, &why)) {
            pipe_decline(*self, why ? why : "i915: fragment compile failed");
            gpu::destroy(s);
            return nullptr;
        }
    }
    s->sw_sh = gpu::sw::sw_shader_create(ir);
    if (!s->sw_sh) {
        pipe_decline(*self, "i915: sw shader companion failed");
        gpu::destroy(s);
        return nullptr;
    }
    return reinterpret_cast<gpu::pipe::Shader*>(s);
}

void i915_pipe_shader_destroy(FbDev*, gpu::pipe::Shader* ptr) {
    if (!ptr) return;
    auto* s = reinterpret_cast<I915PipeShader*>(ptr);
    if (s->magic != I915PipeShader::kMagic) return;
    if (s->sw_sh) gpu::sw::sw_shader_destroy(s->sw_sh);
    s->magic = 0;
    gpu::destroy(s);
}

bool i915_pipe_draw_supported(FbDev* self, const pipe::State& st, const pipe::Draw& draw) {
    const auto* d = reinterpret_cast<const I915Dev*>(self);
    if (!d->ring_ready) return pipe_decline(*self, "i915: ring not ready");
    if (st.gs || st.gs_ir || st.tcs || st.tcs_ir || st.tes || st.tes_ir || st.so.nbuf)
        return pipe_decline(*self, "i915: GS/tess/SO unsupported");
    if (st.ncolor > 1u || st.views != 1u || pipe::target_samples(st) != 1u)
        return pipe_decline(*self, "i915: MRT/MSAA/multiview unsupported");
    const I915PipeShader* vs = as_pipe_shader(st.vs);
    const I915PipeShader* fs = as_pipe_shader(st.fs);
    if (!vs || vs->stage != gpu::shader::Stage::kVertex || !fs || fs->stage != gpu::shader::Stage::kFragment)
        return pipe_decline(*self, "i915: missing compiled VS/FS");

    const pipe::Surface none{};
    const pipe::Surface& color = st.ncolor ? st.color[0] : none;
    const pipe::Surface& zs = st.zs;
    if (!color.valid() && !zs.valid()) return pipe_decline(*self, "i915: no render target");
    uint32_t off = 0, pitch = 0;
    if (color.valid() && (!color_format(color.fmt) || !i915_surface(d, color, off, pitch)))
        return pipe_decline(*self, "i915: unsupported color target");
    if (zs.valid() && ((zs.fmt != PipeFmt::kZ16Unorm && zs.fmt != PipeFmt::kZ24UnormS8Uint) ||
                       !i915_surface(d, zs, off, pitch)))
        return pipe_decline(*self, "i915: unsupported depth target");
    if (fs->frag.writes_depth && !zs.valid()) return pipe_decline(*self, "i915: oD without depth target");

    // Check constant buffer availability for FS cb[1][0]
    if (fs->frag.const_slots > 0u) {
        const auto& cb = st.cb[pipe::kStageFs][0];
        const uint64_t need = uint64_t{fs->frag.const_slots} * 16u;
        const uint8_t* ptr = cb.cpu ? cb.cpu : (cb.mem.size >= need ? reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(cb.mem.vram)) : nullptr);
        const uint64_t avail = cb.cpu ? cb.bytes : cb.mem.size;
        if (!ptr || avail < need) return pipe_decline(*self, "i915: FS constant buffer too small");
    }

    // Check bound textures referenced by the compiled FS
    for (uint32_t u = 0; u < kMaxPipeUnits; ++u) {
        if (!(fs->frag.tex_mask & (1u << u))) continue;
        const pipe::TexBinding& tb = st.tex[pipe::kStageFs][u];
        if (!tb.bound() || !texture_ok(tb.tex)) return pipe_decline(*self, "i915: unsupported FS texture");
        if (tb.tex.target != fs->frag.tex_target[u]) return pipe_decline(*self, "i915: FS texture target mismatch");
        const uint64_t bytes = i915_pipe_tex_size(self, tb.tex);
        const uint64_t end = vram_end(*self, tb.tex.mem.vram);
        if (!bytes || bytes > tb.tex.mem.size || tb.tex.mem.vram >= end || bytes > end - tb.tex.mem.vram)
            return pipe_decline(*self, "i915: FS texture out of VRAM");
    }

    // Validate shared SW vertex transform compatibility
    pipe::State sw_st = st;
    sw_st.vs = vs->sw_sh;
    sw_st.fs = fs->sw_sh;
    if (!gpu::sw::can_prepare_triangles(sw_st, draw, false, false))
        return pipe_decline(*self, "i915: unsupported vertex/primitive state");
    return true;
}

bool i915_pipe_draw(FbDev* self, pipe::State& st, const pipe::Draw& draw) {
    if (!draw.supported && !i915_pipe_draw_supported(self, st, draw)) return false;
    auto* d = reinterpret_cast<I915Dev*>(self);
    const I915PipeShader* vs = as_pipe_shader(st.vs);
    const I915PipeShader* fs = as_pipe_shader(st.fs);
    if (!vs || !fs) return false;

    const pipe::Surface none{};
    Commands c;
    pipe::Rect size, clip;
    if (!i915_targets(d, st.ncolor ? st.color[0] : none, st.zs, size, c)) return false;
    if (!clip_rect(st, size.w, size.h, clip)) return true;

    // Run SW vertex shader, primitive assembly, clipping, and culling
    gpu::sw::RasterBatch batch;
    batch.limit = 65535u;
    const auto& pf = fs->frag;
    if (pf.varying_count > 0u) {
        batch.input = pf.varying_input[0];
        batch.perspective = !pf.varying_np[0];
        if (pf.varying_count > 1u) {
            batch.ninputs = pf.varying_count;
            for (uint32_t i = 0; i < pf.varying_count; ++i) {
                const uint8_t idx = pf.varying_input[i];
                batch.inputs[i] = {idx, idx, pf.varying_flat[i], pf.varying_np[i]};
            }
        }
    }
    pipe::State sw_st = st;
    sw_st.vs = vs->sw_sh;
    sw_st.fs = fs->sw_sh;
    if (!gpu::sw::prepare_triangles(sw_st, draw, batch, false))
        return pipe_decline(*self, "i915: SW vertex transform failed");
    const uint32_t verts = static_cast<uint32_t>(batch.vertices.size());
    if (!verts) return true;

    // Build Gen3 vertex format: X, Y, Z, RHW, Diffuse(dummy), plus T0..T{varying_count-1} as float4
    VertexFormat v;
    for (uint32_t i = 0; i < pf.varying_count; ++i) v.texture(i, 4u);

    Fragment f;
    fragment_state(self, st, true, size.h, f);
    immediate_state(v, f, c);
    dynamic_state(f, clip, c);

    // Emit 3DSTATE_MAP_STATE and 3DSTATE_SAMPLER_STATE for active FS samplers
    uint32_t maps[3u * kMaxPipeUnits]{}, samplers[3u * kMaxPipeUnits]{}, n = 0;
    for (uint32_t u = 0; u < kMaxPipeUnits; ++u) {
        if (!(pf.tex_mask & (1u << u))) continue;
        texture_state(self, st.tex[pipe::kStageFs][u], u, d->gen != I915Gen::kI915, maps + n, samplers + n);
        n += 3u;
    }
    auto emit_table = [&](uint32_t cmd_hdr, const uint32_t* dw, Group g) {
        if (n) c.put(cmd_hdr | n), c.put(pf.tex_mask);
        for (uint32_t i = 0; i < n; ++i) c.put(dw[i]);
        c.close(g);
    };
    emit_table(k3dCmdMapState, maps, kMaps);
    emit_table(k3dCmdSamplerState, samplers, kSamplers);

    // Emit 3DSTATE_PIXEL_SHADER_CONSTANTS (cb[1][0] + shader immediates)
    const uint32_t total_consts = pf.const_slots + pf.imm_slots;
    if (total_consts > 0u) {
        const uint32_t mask = total_consts == 32u ? 0xFFFFFFFFu : ((1u << total_consts) - 1u);
        c.put(k3dCmdPixelShaderConst | (total_consts * 4u));
        c.put(mask);
        if (pf.const_slots > 0u) {
            const auto& cb = st.cb[pipe::kStageFs][0];
            const uint8_t* src = cb.cpu ? cb.cpu : reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(cb.mem.vram));
            for (uint32_t i = 0; i < pf.const_slots * 4u; ++i) c.put(abi::rd_le32(src + i * 4u));
        }
        for (uint32_t i = 0; i < pf.imm_slots * 4u; ++i) c.put(pf.imm[i]);
    }
    c.close(kConstants);

    // Emit pre-compiled 3DSTATE_PIXEL_SHADER_PROGRAM
    for (uint32_t i = 0; i < pf.program_words; ++i) c.put(pf.program[i]);
    c.close(kProgram);

    const uint32_t extra_stride = pf.varying_count > 1u ? (pf.varying_count - 1u) * 4u : 0u;
    return i915_pipe_tris(d, c, v.dwords, verts, [&](uint32_t i, auto& put) {
        const gpu::sw::RasterVertex& rv = batch.vertices[i];
        put(fm::bits(rv.x));
        put(fm::bits(rv.y));
        put(fm::bits(rv.z));
        put(fm::bits(rv.inv_w));
        put(0xffffffffu); // diffuse slot (unused when varyings are in T0..T3)
        if (pf.varying_count > 0u) {
            for (uint32_t k = 0; k < 4u; ++k) put(fm::bits(rv.value[k]));
            if (extra_stride) {
                const float* ex = batch.extra.data() + size_t{i} * extra_stride;
                for (uint32_t k = 0; k < extra_stride; ++k) put(fm::bits(ex[k]));
            }
        }
    });
}

void i915_pipe_caps(FbDev*, abi::PipeCaps& c) {
    c.level = static_cast<uint32_t>(abi::PipeLevel::kSm2);
    c.hw_level = c.level;
    c.features = abi::kPipeFeatHw | abi::kPipeFeatNpot | abi::kPipeFeatTex3d | abi::kPipeFeatTexCube | abi::kPipeFeatCubeFaces | abi::kPipeFeatTexCompressed;
    c.features2 |= abi::kPipeFeat2Tex3dTarget;
    c.max_tex_size = kMaxDim, c.max_tex3d_size = kMaxDim3d, c.max_cube_size = kMaxCubeDim;
    c.max_fs_units = kMaxPipeUnits, c.max_targets = 1, c.max_attribs = pipe::kMaxAttribs;
    c.max_varyings = PipeFragment::kMaxVaryings;
    c.max_cbuf_vec4s = kMaxPipeConsts;
    c.max_fs_insts = 96u;
    c.max_temps = 12u;
    c.max_point_size = c.max_line_width = fm::bits(64.0f), c.max_aniso = 4;
    c.env_ops = 0xff, c.blend_src = 0x7fff, c.blend_dst = 0x3fff, c.blend_eqs = 0x1f, c.stencil_ops = 0xff;
    c.tex_wraps = 0x1f; // all but GL_CLAMP
    c.fixed_flags = abi::kPipeFixedCrossbar | abi::kPipeFixedSepAlpha | abi::kPipeFixedLogicOp | abi::kPipeFixedColorMask | abi::kPipeFixedTwoStencil | abi::kPipeFixedRect;
    c.target_align = 32; // rows of 64 bytes
}

uint32_t i915_pipe_fmt_caps(FbDev*, PipeFmt f) {
    uint32_t c = pipe::fmt_is_vertex(f) ? abi::kFmtCapVertex : 0u; // the CPU reads vertices
    if (map_format(f)) c |= abi::kFmtCapFilter;
    if (color_format(f)) c |= abi::kFmtCapRender | abi::kFmtCapBlend;
    return f == PipeFmt::kZ16Unorm || f == PipeFmt::kZ24UnormS8Uint ? c | abi::kFmtCapRender : c;
}

void i915_init_pipe(FbDev& b) {
    b.pipe_caps = i915_pipe_caps, b.pipe_fmt_caps = i915_pipe_fmt_caps;
    b.pipe_shader_create = i915_pipe_shader_create, b.pipe_shader_destroy = i915_pipe_shader_destroy;
    b.pipe_draw_supported = i915_pipe_draw_supported, b.pipe_draw = i915_pipe_draw;
    b.pipe_tex_size = i915_pipe_tex_size, b.pipe_tex_write = i915_pipe_tex_write, b.pipe_tex_read = i915_pipe_tex_read;
    b.pipe_clear = i915_pipe_clear, b.pipe_blit = i915_pipe_blit, b.draw_tris = i915_draw_tris;
    b.pipe_buf_sys = true;
}

const char* i915_chip_name(uint16_t dev_id, I915Gen* out_gen) {
    switch (dev_id) {
        case abi::kPciDevIntelI915G:
        case abi::kPciDevIntelI915GV:
        case abi::kPciDevIntelI915GM:
            *out_gen = I915Gen::kI915;
            return "intel-i915";
        case abi::kPciDevIntelI945G:
        case abi::kPciDevIntelI945GM:
        case abi::kPciDevIntelI945GME:
            *out_gen = I915Gen::kI945;
            return "intel-i945";
        case abi::kPciDevIntelQ35:
        case abi::kPciDevIntelG33:
        case abi::kPciDevIntelQ33:
            *out_gen = I915Gen::kG33;
            return "intel-g33";
        case abi::kPciDevIntelPnvD:
        case abi::kPciDevIntelPnvM:
            *out_gen = I915Gen::kPnv;
            return "intel-pnv";
        default:
            *out_gen = I915Gen::kI915;
            return "intel-i915";
    }
}

} // namespace fb::i915
