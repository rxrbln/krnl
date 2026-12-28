// Intel Xe (DG1, Meteor Lake) depth, stencil and hierarchical depth buffers, and the operations on the latter (3DSTATE_WM_HZ_OP)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "render_cmd.h"

namespace fb::xe::XE_GEN {

namespace {

using namespace gx;

uint32_t align(uint32_t v, uint32_t a) { return (v + a - 1) / a * a; }

// The HiZ format has 16 bytes for 8 x 4 pixels, 8 x 8 from Gfx12.5 on (GFX125_HIZ), and levels aligned to 16 x 16 pixels;
// a tile holds 16 x 16 elements (isl_surf_get_hiz_surf, ISL_TILING_HIZ; ACM vol 9 Hierarchical Depth Buffer: QPitch / 4).
constexpr uint32_t kHizRows = XE_VERX10 >= 125 ? 8 : 4;
struct HizShape {
    uint32_t pitch, rows; // bytes; element rows between layers
};
HizShape hiz_shape(const P::Texture& t) {
    constexpr uint32_t kAlign = 16;
    auto w = [&](uint32_t l) { return align(minify(t.width, l), kAlign); };
    auto h = [&](uint32_t l) { return align(minify(t.height, l), kAlign); };
    uint32_t wide = w(0), tall = h(0);
    if (t.levels > 1) { // level 1 is below level 0, the others are in a column on its right
        const uint32_t bottom = w(1) + (t.levels > 2 ? w(2) : 0);
        uint32_t right = 0;
        for (uint32_t l = 2; l < t.levels; ++l) right += h(l);
        wide = bottom > wide ? bottom : wide, tall += right > h(1) ? right : h(1);
    }
    return {align(wide / 8, 16) / 16 * 128, tall / kHizRows};
}

} // namespace

uint64_t hiz_size(const Device&, const P::Texture& t) {
    if (t.target == abi::PipeTexTarget::k3D || t.samples > 1) return 0;
    const HizShape s = hiz_shape(t);
    return uint64_t{s.pitch} * 32 * ((uint64_t{s.rows} * layer_count(t) + 15) / 16);
}

// Gfx11 and later take levels of any size (older ones need multiples of 8 x 4)
bool hiz_place(const Device&, const P::Texture& t, uint32_t, HizSurf& out) {
    const HizShape s = hiz_shape(t);
    out.pitch = s.pitch, out.qpitch = s.rows * kHizRows;
    return true;
}

// D16 needs optimisations of the hierarchical depth off (Wa_14010455700, Wa_1806527549; Gfx12.0 only, Mesa mesa_defs.json)
void depth_workarounds(Device& d, Batch& b, bool d16, uint32_t scratch) {
#if XE_VERX10 >= 125
    (void)d, (void)b, (void)d16, (void)scratch;
#else
    Render& r = *d.r3d;
    if (r.d16 == static_cast<int8_t>(d16)) return;
    end_of_pipe(b, scratch, true);
    COMMON_SLICE_CHICKEN1 c1;
    c1.HIZPlaneOptimizationdisablebit = d16, c1.HIZPlaneOptimizationdisablebitMask = true;
    uint32_t w = 0;
    c1.pack(&w);
    lri(b, COMMON_SLICE_CHICKEN1::kNum, w);
    HIZ_CHICKEN hc;
    hc.HZDepthTestLEGEOptimizationDisable = d16, hc.HZDepthTestLEGEOptimizationDisableMask = true;
    hc.pack(&w);
    lri(b, HIZ_CHICKEN::kNum, w);
    r.d16 = static_cast<int8_t>(d16);
#endif
}

void depth_buffers(Batch& b, const HwSurf* depth, const HwSurf* stencil, uint32_t scratch) {
    T3DSTATE_DEPTH_BUFFER db;
    T3DSTATE_HIER_DEPTH_BUFFER hz;
#if XE_VERX10 < 200
    T3DSTATE_CLEAR_PARAMS clear; // Xe2 has no 3DSTATE_CLEAR_PARAMS: the value goes to 3DSTATE_WM_HZ_OP for clears
#endif
    if (depth) {
        db.SurfaceType = T3DSTATE_DEPTH_BUFFER::SURFTYPE_2D, db.SurfaceFormat = depth->format;
        db.Width = depth->width - 1, db.Height = depth->height - 1, db.SurfacePitch = depth->pitch - 1;
        db.SurfaceBaseAddress = depth->addr, db.DepthWriteEnable = true;
        db.Depth = db.RenderTargetViewExtent = depth->depth - 1, db.SurfaceQPitch = depth->qpitch >> 2;
        db.LOD = depth->lod, db.MinimumArrayElement = depth->layer;
#if XE_VERX10 >= 125
        db.TiledMode = T3DSTATE_DEPTH_BUFFER::TILE4;
#endif
    } else {
        db.SurfaceType = T3DSTATE_DEPTH_BUFFER::SURFTYPE_NULL, db.SurfaceFormat = T3DSTATE_DEPTH_BUFFER::D32_FLOAT;
    }
    if (depth && depth->hiz.bound()) {
        db.HierarchicalDepthBufferEnable = true;
        hz.SurfaceBaseAddress = depth->hiz.addr, hz.SurfacePitch = depth->hiz.pitch - 1, hz.SurfaceQPitch = depth->hiz.qpitch >> 2;
        hz.MOCS = kMocs;
#if XE_VERX10 >= 125
        hz.TiledMode = T3DSTATE_HIER_DEPTH_BUFFER::TILE4; // the only one it supports
#endif
#if XE_VERX10 < 200
        clear.DepthClearValue = depth->hiz.clear, clear.DepthClearValueValid = true;
#endif
    }
    db.MOCS = kMocs;
    put_cmd(b, db);
    T3DSTATE_STENCIL_BUFFER sb;
    if (stencil) {
        sb.SurfaceType = T3DSTATE_STENCIL_BUFFER::SURFTYPE_2D, sb.StencilWriteEnable = true;
        sb.Width = stencil->width - 1, sb.Height = stencil->height - 1, sb.SurfacePitch = stencil->pitch - 1;
        sb.SurfaceBaseAddress = stencil->addr, sb.MOCS = kMocs;
        sb.Depth = sb.RenderTargetViewExtent = stencil->depth - 1, sb.SurfaceQPitch = stencil->qpitch >> 2;
        sb.SurfLOD = stencil->lod, sb.MinimumArrayElement = stencil->layer;
#if XE_VERX10 >= 125
        sb.TiledMode = T3DSTATE_STENCIL_BUFFER::TILE4;
#endif
    } else {
        sb.SurfaceType = T3DSTATE_STENCIL_BUFFER::SURFTYPE_NULL;
    }
    put_cmd(b, sb);
    put_cmd(b, hz);
#if XE_VERX10 < 200
    put_cmd(b, clear);
#endif
    PIPE_CONTROL w; // Wa_1408224581 (applied unconditionally like iris), Wa_14016712196 on Gfx12.5
    w.PostSyncOperation = PIPE_CONTROL::WriteImmediateData;
    pipe_control(b, w, scratch);
}

// The sequence of blorp_emit_hiz_op. The hardware flushes the depth cache at 3DSTATE_WM_HZ_OP itself.
bool emit_hiz(Device& d, Batch& b, const HwSurf& depth, HizOp op, const HwSurf* stencil, uint8_t value, bool first) {
    uint32_t* q = nullptr;
    const uint32_t scratch = b.alloc(16, 16, &q);
    if (!q) return false;
    if (first) base_addresses(b, scratch), put_cmd(b, sample_pattern());
    depth_workarounds(d, b, depth.format == T3DSTATE_DEPTH_BUFFER::D16_UNORM, scratch);
    const uint32_t w = align(depth.level_w(), 8), h = align(depth.level_h(), 4);
    T3DSTATE_DRAWING_RECTANGLE dr;
    dr.ClippedDrawingRectangleXMax = w - 1, dr.ClippedDrawingRectangleYMax = h - 1;
    put_cmd(b, dr);
    put_cmd(b, T3DSTATE_MULTISAMPLE{});
    if (op == HizOp::kClear) { // the clear value has to be in the range of the viewport
        CC_VIEWPORT v;
        v.MinimumDepth = 0.0f, v.MaximumDepth = 1.0f;
        T3DSTATE_VIEWPORT_STATE_POINTERS_CC p;
        p.CCViewportPointer = b.state_of(v, 32);
        put_cmd(b, p);
    }
    put_cmd(b, T3DSTATE_PS{});
    put_cmd(b, T3DSTATE_PS_EXTRA{});
    put_cmd(b, T3DSTATE_WM{});
    HwSurf z = depth, s = stencil ? *stencil : HwSurf{};
    z.depth = s.depth = 1;
    if (!z.lod) z.width = s.width = w, z.height = s.height = h; // whole blocks, where the pitch has room for them
    depth_buffers(b, &z, stencil ? &s : nullptr, scratch);
    T3DSTATE_WM_HZ_OP o;
    o.DepthBufferClearEnable = o.FullSurfaceDepthandStencilClear = op == HizOp::kClear;
    o.DepthBufferResolveEnable = op == HizOp::kResolve, o.HierarchicalDepthBufferResolveEnable = op == HizOp::kAmbiguate;
    o.StencilBufferClearEnable = stencil != nullptr, o.StencilClearValue = value;
    o.ClearRectangleXMax = w, o.ClearRectangleYMax = h, o.SampleMask = 0xffff;
#if XE_VERX10 >= 200
    if (op == HizOp::kClear) {
        o.DepthClearValue = depth.hiz.clear;
        if (o.DepthClearValue != o.DepthClearValue) o.DepthClearValue = 0; // Bspec 56437: a NaN clear value is invalid
    }
#endif
    put_cmd(b, o);
    PIPE_CONTROL pc;
    pc.PostSyncOperation = PIPE_CONTROL::WriteImmediateData;
    pipe_control(b, pc, scratch);
    put_cmd(b, T3DSTATE_WM_HZ_OP{});
#if XE_VERX10 >= 200
    // Bspec 56469 step 8: an empty 3DSTATE_WM_HZ_OP followed by the same PIPE_CONTROL commits the state on Xe2
    PIPE_CONTROL done;
    done.PostSyncOperation = PIPE_CONTROL::WriteImmediateData;
    pipe_control(b, done, scratch);
#endif
    return !b.oom;
}

} // namespace fb::xe::XE_GEN
