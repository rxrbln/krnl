// Intel hierarchical depth buffers: which levels and layers have a current one, fast clears and resolves
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// The buffer follows depth and stencil in the memory of the texture. Depth tests read and write both, everything else only
// sees the depth buffer (see HizState). The generation places the buffer and has the operations: hiz_size(), hiz_place(),
// emit_hiz().

#include "render.h"
#include "core/mem.h"
#include "core/util/sw_fmt.h"

namespace fb::INTEL_NS {

namespace {

namespace P = gpu::pipe;

constexpr size_t kMaxOpDwords = 8192; // commands of one batch

constexpr bool needs_resolve(HizState s) { return s == HizState::kCompressed || s == HizState::kClear; }

struct Span {
    uint32_t first = 0, count = 1;
    uint32_t end(uint32_t limit) const { return count < limit - first ? first + count : limit; }
};

void drop(Device& d, const P::Mem& m) {
    gpu::Vec<HizImage*>& v = d.r3d->hiz;
    for (size_t k = v.size(); k-- > 0;) {
        const P::Mem& x = v[k]->tex.mem;
        if (x.vram >= m.vram + m.size || m.vram >= x.vram + x.size) continue;
        gpu::destroy(v[k]);
        v[k] = v.back(), v.pop();
    }
}

HizImage* find(Device& d, const P::Texture& t) {
    Render& r = *d.r3d;
    if (r.hiz_resets != d.rcs->reset_log.count()) { // nobody knows what was done
        r.hiz_resets = d.rcs->reset_log.count();
        for (HizImage* h : r.hiz)
            for (HizState& s : h->state) s = HizState::kInvalid;
    }
    for (HizImage* h : r.hiz)
        if (h->tex.mem.vram == t.mem.vram) return h;
    return nullptr;
}

HizImage* take(Device& d, const P::Texture& t) {
    HizImage* h = find(d, t);
    if (h && h->tex.fmt == t.fmt && h->tex.width == t.width && h->tex.height == t.height && h->tex.levels == t.levels && h->tex.samples == t.samples && h->layers == layer_count(t))
        return h;
    drop(d, t.mem); // of a texture that was here before
    h = gpu::make<HizImage>();
    if (h && h->state.resize(size_t{t.levels} * layer_count(t)) && d.r3d->hiz.push(h)) {
        h->tex = t, h->layers = layer_count(t);
        return h;
    }
    gpu::destroy(h);
    return nullptr;
}

bool surface(const Device& d, const HizImage& h, uint32_t level, ShadowKind kind, HwSurf& s) {
    const P::Texture& t = h.tex;
    P::Surface z;
    z.mem = t.mem, z.fmt = t.fmt, z.target = t.target, z.driver_zs = t.driver_zs, z.level = level;
    z.width = minify(t.width, level), z.height = minify(t.height, level), z.depth = t.depth, z.levels = t.levels;
    z.tex_width = t.width, z.tex_height = t.height, z.samples = t.samples;
    return t.samples > 1 ? ms_target(d, z, kind, s) : native_surface(d, z, kind, s);
}

bool submit_ops(Device& d, Batch& b) {
    if (!b.cmd.size()) return true;
    emit_finish(b);
    const bool ok = render_submit(d, b);
    b.reset();
    return ok;
}

// The operation on the levels and layers whose state wants it; stencil: cleared with them to this value
template <class Want> bool run(Device& d, HizImage& h, Span levels, Span layers, HizOp op, Want want, const uint8_t* stencil = nullptr) {
    Batch b;
    for (uint32_t l = levels.first; l < levels.end(h.tex.levels); ++l) {
        HwSurf z, s;
        bool ready = false;
        for (uint32_t k = layers.first; k < layers.end(h.layers); ++k) {
            HizState& st = h.state[size_t{l} * h.layers + k];
            if (!want(st)) continue;
            if (!ready && (!surface(d, h, l, ShadowKind::kDepth, z) || !native_hiz(d, h.tex, l, z) ||
                           (stencil && !surface(d, h, l, ShadowKind::kStencil, s))))
                return false;
            ready = true;
            z.hiz.clear = h.clear, z.layer = s.layer = k;
            if (!emit_hiz(d, b, z, op, stencil ? &s : nullptr, stencil ? *stencil : 0, !b.cmd.size())) return d.r3d->d16 = -1, false;
            st = op == HizOp::kClear ? HizState::kClear : HizState::kResolved;
            if (b.cmd.size() > kMaxOpDwords && !submit_ops(d, b)) return false;
        }
    }
    return submit_ops(d, b);
}

bool inside(const HizImage& h, const P::Surface& zs) { return zs.level < h.tex.levels && zs.layer < h.layers && zs.layers <= h.layers - zs.layer; }

} // namespace

void hiz_free(Device& d, const P::Mem& m) { drop(d, m); }

bool hiz_access(Device& d, const P::Texture& t, uint32_t level, uint32_t levels, uint32_t layer, uint32_t layers, bool write, bool whole) {
    HizImage* h = d.r3d->hiz.empty() || P::fmt_info(t.fmt).kind != P::kDepth ? nullptr : find(d, t);
    if (!h || level >= h->tex.levels || layer >= h->layers) return true;
    const Span ls{level, levels}, ks{layer, layers};
    if (!(write && whole) && !run(d, *h, ls, ks, HizOp::kResolve, needs_resolve)) return no(d, "depth resolve");
    for (uint32_t l = level; write && l < ls.end(h->tex.levels); ++l)
        for (uint32_t k = layer; k < ks.end(h->layers); ++k) h->state[size_t{l} * h->layers + k] = HizState::kInvalid;
    return true;
}

bool hiz_draw(Device& d, const P::Surface& zs, HwSurf& depth) {
    const P::Texture t = native_texture(zs);
    if (!(zs.samples > 1 ? ms_target(d, zs, ShadowKind::kDepth, depth) : native_surface(d, zs, ShadowKind::kDepth, depth))) return false;
    HwSurf s = depth;
    HizImage* h = d.r3d->use_hiz && native_hiz(d, t, zs.level, s) ? take(d, t) : nullptr;
    if (!h || !inside(*h, zs)) return hiz_access(d, t, zs.level, 1, zs.layer, zs.layers, true, false);
    if (!run(d, *h, {zs.level}, {zs.layer, zs.layers}, HizOp::kAmbiguate, [](HizState x) { return x == HizState::kInvalid; }))
        return no(d, "hierarchical depth");
    depth = s, depth.hiz.clear = h->clear;
    return true;
}

void hiz_wrote(Device& d, const P::Surface& zs) {
    if (HizImage* h = find(d, native_texture(zs)); h && inside(*h, zs))
        for (uint32_t k = 0; k < zs.layers; ++k) h->state[size_t{zs.level} * h->layers + zs.layer + k] = HizState::kCompressed;
}

bool hiz_clear(Device& d, const P::Surface& zs, float z, const uint8_t* stencil) {
    const P::Texture t = native_texture(zs);
    HwSurf s;
    HizImage* h = d.r3d->use_hiz && native_hiz(d, t, zs.level, s) ? take(d, t) : nullptr;
    if (!h || !inside(*h, zs)) return false;
    z = !(z > 0.0f) ? 0.0f : z > 1.0f ? 1.0f : z; // as the format stores it
    if (t.fmt == P::PipeFmt::kZ16Unorm) z = static_cast<float>(gpu::sw::unorm(z, 65535)) / 65535.0f;
    if (t.fmt == P::PipeFmt::kZ24UnormS8Uint) z = static_cast<float>(gpu::sw::unorm24(z)) / 16777215.0f;
    const Span layers{zs.layer, zs.layers};
    if (h->clear != z) { // the only value of the image: no other level or layer may depend on it
        HizState* cleared = &h->state[size_t{zs.level} * h->layers];
        for (uint32_t k = layers.first; k < layers.end(h->layers); ++k) cleared[k] = HizState::kInvalid;
        if (!run(d, *h, {0, t.levels}, {0, h->layers}, HizOp::kResolve, needs_resolve)) return false;
        h->clear = z;
    }
    return run(d, *h, {zs.level}, layers, HizOp::kClear, [&](HizState x) { return stencil || x != HizState::kClear; }, stencil);
}

bool render_set(Device& d, const char* key, size_t len, uint32_t value) {
    if (!d.r3d || len != 3 || __builtin_memcmp(key, "hiz", 3)) return false;
    d.r3d->use_hiz = value != 0;
    return true;
}

} // namespace fb::INTEL_NS
