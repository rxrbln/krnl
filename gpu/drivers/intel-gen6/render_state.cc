// Intel Haswell 3D pipeline state: one complete Gen7.5 state set and 3DPRIMITIVE per draw
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Field values follow Mesa crocus (crocus_state.c) and isl unless noted. All addresses are in the global GTT.

#include "render_cmd75.h"
#include "render_gen.h"
#include "regs.h"
#include "core/mem.h"
#include "core/util/sw_fmt.h"

namespace fb::gen6 {

using namespace gx75;

namespace {

constexpr uint32_t kEndOfPipeReg = 0x243c, kGpr0 = 0x2600;

// Elements of pitch bytes (isl_buffer_fill_state)
void buffer_size(RENDER_SURFACE_STATE& r, uint32_t elements) {
    const uint32_t n = elements - 1;
    r.Width = n & 0x7f, r.Height = n >> 7 & 0x3fff, r.Depth = n >> 21 & 0x3ff;
}

} // namespace

// Writes after the pipeline go to addr, relative to the batch when local.
void flush(Batch& b, PIPE_CONTROL pc, uint64_t addr, bool local) {
    if (pc.PostSyncOperation) pc.DestinationAddressType = PIPE_CONTROL::DAT_GGTT, pc.Address = addr;
    if (uint32_t* p = put_cmd(b, pc); p && local) b.reloc_cmd(p + 2);
}

void load_mem(Batch& b, uint32_t reg, uint64_t addr, bool local) {
    MI_LOAD_REGISTER_MEM m;
    m.UseGlobalGTT = true, m.RegisterAddress = reg, m.MemoryAddress = addr;
    if (uint32_t* p = put_cmd(b, m); p && local) b.reloc_cmd(p + 2);
}

void store_reg(Batch& b, uint32_t reg, uint64_t addr, bool local) {
    MI_STORE_REGISTER_MEM m;
    m.UseGlobalGTT = true, m.RegisterAddress = reg, m.MemoryAddress = addr;
    if (uint32_t* p = put_cmd(b, m); p && local) b.reloc_cmd(p + 2);
}

// The command streamer waits until everything before is in memory. Haswell needs a read of what the flush wrote
// (crocus_emit_end_of_pipe_sync).
void end_of_pipe(Batch& b) {
    uint32_t* q = nullptr;
    const uint32_t scratch = b.alloc(16, 16, &q);
    PIPE_CONTROL pc;
    pc.RenderTargetCacheFlushEnable = pc.DepthCacheFlushEnable = pc.DCFlushEnable = pc.CommandStreamerStallEnable = true;
    pc.PostSyncOperation = PIPE_CONTROL::WriteImmediateData;
    flush(b, pc, scratch, true);
    load_mem(b, kEndOfPipeReg, scratch, true);
}

void copy_dword(Batch& b, uint32_t to, uint64_t from) {
    load_mem(b, kGpr0, from);
    store_reg(b, kGpr0, to, true);
}

// isl_surf_fill_state for the subset the driver uses
void fill_surface(uint32_t* p, const HwSurf& h, bool rt) {
    RENDER_SURFACE_STATE r;
    r.SurfaceType = h.type, r.MOCS = kMocs;
    r.SurfaceVerticalAlignment = RENDER_SURFACE_STATE::VALIGN_4, r.SurfaceHorizontalAlignment = RENDER_SURFACE_STATE::HALIGN_4;
    if (h.type == kSurftypeNull) {
        r.SurfaceFormat = fmt_uint_alias(4);
        r.TiledSurface = true, r.TileWalk = RENDER_SURFACE_STATE::TILEWALK_YMAJOR;
        r.Width = h.width - 1, r.Height = h.height - 1;
        r.Depth = r.RenderTargetViewExtent = h.depth - 1, r.SurfaceArray = h.depth > 1;
        return r.pack(p);
    }
    r.SurfaceFormat = h.format, r.IntegerSurfaceFormat = h.integer, r.SurfacePitch = h.pitch - 1;
    r.SurfaceBaseAddress = h.addr;
    r.ShaderChannelSelectRed = h.swizzle[0], r.ShaderChannelSelectGreen = h.swizzle[1];
    r.ShaderChannelSelectBlue = h.swizzle[2], r.ShaderChannelSelectAlpha = h.swizzle[3];
    if (h.type == kSurftypeBuffer) {
        buffer_size(r, h.width);
        return r.pack(p);
    }
    r.TiledSurface = h.tiled_y || h.tiled_x;
    r.TileWalk = h.tiled_y ? RENDER_SURFACE_STATE::TILEWALK_YMAJOR : RENDER_SURFACE_STATE::TILEWALK_XMAJOR;
    if (h.halign == 8) r.SurfaceHorizontalAlignment = RENDER_SURFACE_STATE::HALIGN_8;
    r.SurfaceArray = h.type != kSurftype3D;
    r.SurfaceArraySpacing = h.mip_rows ? RENDER_SURFACE_STATE::ARYSPC_FULL : RENDER_SURFACE_STATE::ARYSPC_LOD0;
    r.Width = h.width - 1, r.Height = h.height - 1;
    r.NumberofMultisamples = static_cast<uint32_t>(__builtin_ctz(h.samples));
    if (h.interleaved) r.MultisampledSurfaceStorageFormat = RENDER_SURFACE_STATE::MSFMT_DEPTH_STENCIL;
    r.CubeFaceEnablePositiveX = r.CubeFaceEnableNegativeX = r.CubeFaceEnablePositiveY = true;
    r.CubeFaceEnableNegativeY = r.CubeFaceEnablePositiveZ = r.CubeFaceEnableNegativeZ = true;
    r.MinimumArrayElement = h.layer, r.XOffset = h.x_off / 4, r.YOffset = h.y_off / 2;
    r.Depth = h.type == kSurftypeCube ? h.depth / 6 - 1 : h.depth - 1;
    if (rt && h.volume) r.Depth = h.volume - 1;
    if (rt) r.MIPCountLOD = h.lod, r.RenderTargetViewExtent = h.depth - 1;
    else r.MIPCountLOD = h.levels - 1, r.SurfaceMinLOD = h.min_lod;
    r.pack(p);
}

// RAW buffer surface for pulled constants (isl_buffer_fill_state with stride 1)
void fill_raw(uint32_t* p, uint64_t addr, uint32_t bytes) {
    constexpr uint32_t kRaw = 511;
    const uint32_t a = (bytes + 3) & ~3u;
    RENDER_SURFACE_STATE r;
    r.SurfaceType = kSurftypeBuffer, r.SurfaceFormat = kRaw, r.SurfaceBaseAddress = addr, r.MOCS = kMocs;
    r.SurfaceVerticalAlignment = RENDER_SURFACE_STATE::VALIGN_4, r.SurfaceHorizontalAlignment = RENDER_SURFACE_STATE::HALIGN_4;
    r.ShaderChannelSelectRed = 4, r.ShaderChannelSelectGreen = 5, r.ShaderChannelSelectBlue = 6, r.ShaderChannelSelectAlpha = 7;
    buffer_size(r, a + (a - bytes));
    r.pack(p);
}

// Integer formats have their border colour behind the float one, packed as the texels are (crocus_upload_border_color).
uint32_t border_color(Batch& b, const P::Sampler& s, const HwSurf& t) {
    SAMPLER_BORDER_COLOR_STATE bc;
    if (!t.integer) {
        bc.BorderColorFloatRed = s.border[0], bc.BorderColorFloatGreen = s.border[1];
        bc.BorderColorFloatBlue = s.border[2], bc.BorderColorFloatAlpha = s.border[3];
        return b.state_of(bc, 32);
    }
    uint32_t bits = 0, comps = 0;
    for (uint32_t f = 1; f < pipe_ev(P::PipeFmt::kCount) && !comps; ++f) {
        const P::FmtInfo& i = P::fmt_info(static_cast<P::PipeFmt>(f));
        if (fmt_tex(static_cast<P::PipeFmt>(f)) == t.format && i.comps) comps = i.comps, bits = i.bytes * 8 / i.comps;
    }
    uint32_t c[4] = {0, 0, 0, 1};
    for (uint32_t k = 0; k < comps; ++k) c[k] = fbits(s.border[k]);
    if (t.format == fmt_tex(P::PipeFmt::kR10G10B10A2Uint)) bits = 16;
    if (bits == 8) {
        bc.BorderColor8bitRed = c[0] & 0xff, bc.BorderColor8bitGreen = c[1] & 0xff;
        bc.BorderColor8bitBlue = c[2] & 0xff, bc.BorderColor8bitAlpha = c[3] & 0xff;
    } else if (bits == 16) {
        bc.BorderColor16bitRed = c[0] & 0xffff, bc.BorderColor16bitGreen = c[1] & 0xffff;
        bc.BorderColor16bitBlue = c[2] & 0xffff, bc.BorderColor16bitAlpha = c[3] & 0xffff;
    } else {
        const bool two = comps == 2; // the hardware takes green from the place of blue
        bc.BorderColor32bitRed = c[0], bc.BorderColor32bitGreen = two ? 0 : c[1];
        bc.BorderColor32bitBlue = two ? c[1] : c[2], bc.BorderColor32bitAlpha = c[3];
    }
    return b.state_of(bc, 512);
}

void fill_sampler(uint32_t* p, const P::Sampler& s, const HwSurf& t, uint32_t border_off) {
    constexpr uint32_t kWrap = 0, kClamp = 2;
    auto x = sampler_state<SAMPLER_STATE>(s, t, border_off);
    x.LODPreClampEnable = SAMPLER_STATE::CLAMP_ENABLE_OGL;
    if (t.type == kSurftype1D) x.TCYAddressControlMode = kWrap; // it is looked at
    if (t.type == kSurftypeCube && s.cube_faces) // all three have to agree
        x.TCXAddressControlMode = x.TCYAddressControlMode = x.TCZAddressControlMode = kClamp;
    x.pack(p);
}

// Flush, then the state base addresses of the batch, then nothing cached from before is valid
void emit_base(Batch& b) {
    constexpr uint32_t kTop = 0xfffff000;
    end_of_pipe(b);
    STATE_BASE_ADDRESS a;
    a.GeneralStateBaseAddressModifyEnable = a.SurfaceStateBaseAddressModifyEnable = a.DynamicStateBaseAddressModifyEnable = true;
    a.IndirectObjectBaseAddressModifyEnable = a.InstructionBaseAddressModifyEnable = true;
    a.GeneralStateAccessUpperBoundModifyEnable = a.DynamicStateAccessUpperBoundModifyEnable = true;
    a.IndirectObjectAccessUpperBoundModifyEnable = a.InstructionAccessUpperBoundModifyEnable = true;
    a.DynamicStateAccessUpperBound = kTop; // without a bound border colours are rejected
    a.GeneralStateMOCS = a.StatelessDataPortAccessMOCS = a.SurfaceStateMOCS = a.DynamicStateMOCS = kMocs;
    a.IndirectObjectMOCS = a.InstructionMOCS = kMocs;
    if (uint32_t* p = put_cmd(b, a)) b.reloc_cmd(p + 2), b.reloc_cmd(p + 3);
    PIPE_CONTROL inv;
    inv.InstructionCacheInvalidateEnable = inv.TextureCacheInvalidationEnable = true;
    inv.ConstantCacheInvalidationEnable = inv.StateCacheInvalidationEnable = inv.VFCacheInvalidationEnable = true;
    flush(b, inv);
}

namespace {

constexpr uint32_t kEdgeVb = 30;      // vertex buffer slot of the polygon edge flags
constexpr uint32_t kConstVb = 31;     // of constant attributes and the element with the vertex and instance id
static_assert(P::kMaxVertexBuffers <= kEdgeVb);
constexpr uint32_t kSlotBytes = 16;   // constant attribute bytes per location
constexpr uint32_t kSoPrimsWritten = 0x5200, kSoWriteOffset = 0x5280;

// Threads and URB of a GT (Mesa intel_device_info.c). The URB has half of the L3 cache, see rcs.cc.
struct Limits {
    uint32_t vs_threads, gs_threads, wm_threads;
    UrbLimits urb;
};
constexpr Limits kLimits[3] = {
    {70, 70, 102, {128, 16, 32, 640, 2, 256}},
    {280, 256, 204, {256, 16, 64, 1664, 2, 640}},
    {280, 256, 408, {512, 32, 64, 1664, 2, 640}},
};
const Limits& limits(const Device& d) { return kLimits[d.chip->gt - 1]; }

void stall(Batch& b) {
    PIPE_CONTROL pc;
    pc.CommandStreamerStallEnable = pc.StallAtPixelScoreboard = true;
    flush(b, pc);
}

void store_count(Batch& b, uint32_t kind, uint64_t addr) {
    if (!addr) return;
    if (kind == kCountSamples) {
        PIPE_CONTROL pc;
        pc.DepthStallEnable = true, pc.PostSyncOperation = PIPE_CONTROL::WritePSDepthCount;
        return flush(b, pc, addr);
    }
    const uint32_t reg = kind == kCountGenerated ? CL_INVOCATION_COUNT::kNum : kSoPrimsWritten;
    stall(b);
    for (uint32_t k = 0; k < 8; k += 4) store_reg(b, reg + k, addr + k);
}

T3DSTATE_MULTISAMPLE multisample_state(uint32_t samples) {
    T3DSTATE_MULTISAMPLE m;
    m.PixelLocation = T3DSTATE_MULTISAMPLE::CENTER, m.NumberofMultisamples = static_cast<uint32_t>(__builtin_ctz(samples));
    if (samples == 1) return m.Sample0XOffset = m.Sample0YOffset = 0.5f, m;
    const auto* at = P::sample_positions(samples);
#define SAMPLE(n) m.Sample##n##XOffset = at[n][0], m.Sample##n##YOffset = at[n][1]
    SAMPLE(0), SAMPLE(1), SAMPLE(2), SAMPLE(3);
    if (samples == 8) SAMPLE(4), SAMPLE(5), SAMPLE(6), SAMPLE(7);
#undef SAMPLE
    return m;
}

uint32_t scratch_code(uint32_t bytes) { return static_cast<uint32_t>(__builtin_ctz(bytes)) - 10; } // 1 KiB << code

uint32_t cull_mode(abi::PipeCull c) {
    switch (c) {
    case abi::PipeCull::kNone: return T3DSTATE_SF::CULLMODE_NONE;
    case abi::PipeCull::kFront: return T3DSTATE_SF::CULLMODE_FRONT;
    case abi::PipeCull::kBack: return T3DSTATE_SF::CULLMODE_BACK;
    case abi::PipeCull::kFrontAndBack: return T3DSTATE_SF::CULLMODE_BOTH;
    }
    return T3DSTATE_SF::CULLMODE_NONE;
}

// What all draws of a batch share besides the targets
void emit_shared(Batch& b, const DrawSetup& s, const UrbLimits& l, const UrbSplit& urb, const UrbRows& rows) {
    T3DSTATE_DRAWING_RECTANGLE dr;
    dr.ClippedDrawingRectangleXMax = s.fb_width - 1, dr.ClippedDrawingRectangleYMax = s.fb_height - 1;
    put_cmd(b, dr);
    put_cmd(b, T3DSTATE_AA_LINE_PARAMETERS{});
    put_cmd(b, T3DSTATE_POLY_STIPPLE_OFFSET{});
    put_cmd(b, multisample_state(s.samples));
    T3DSTATE_VF_STATISTICS vst;
    vst.StatisticsEnable = true;
    put_cmd(b, vst);

    // five equal parts, the pixel shader has the rest
    constexpr uint32_t kFirst = 18, kStages = 5;
    const uint32_t part = l.push_kb / kStages;
    for (uint32_t i = 0; i < kStages; ++i) {
        T3DSTATE_PUSH_CONSTANT_ALLOC_VS a;
        a._3DCommandSubOpcode = kFirst + i;
        a.ConstantBufferOffset = part * i, a.ConstantBufferSize = i == kStages - 1 ? l.push_kb - part * i : part;
        put_cmd(b, a);
    }
    T3DSTATE_URB_VS v;
    v.VSNumberofURBEntries = urb.vs, v.VSURBEntryAllocationSize = rows.vs - 1, v.VSURBStartingAddress = urb.vs_start;
    put_cmd(b, v);
    T3DSTATE_URB_HS h; // stages that are off start in the valid range too
    h.HSURBStartingAddress = urb.vs_start;
    put_cmd(b, h);
    T3DSTATE_URB_DS ds;
    ds.DSURBStartingAddress = urb.vs_start;
    put_cmd(b, ds);
    T3DSTATE_URB_GS g;
    g.GSNumberofURBEntries = urb.gs, g.GSURBEntryAllocationSize = rows.gs ? rows.gs - 1 : 0, g.GSURBStartingAddress = urb.gs_start;
    put_cmd(b, g);
}

// In the format of the buffer
uint32_t clear_value(const HwSurf& z) {
    uint32_t v = 0;
    if (z.format == T3DSTATE_DEPTH_BUFFER::D16_UNORM) return gpu::sw::unorm(z.hiz.clear, 65535);
    if (z.format == T3DSTATE_DEPTH_BUFFER::D24_UNORM_X8_UINT) return gpu::sw::unorm24(z.hiz.clear);
    __builtin_memcpy(&v, &z.hiz.clear, 4);
    return v;
}

// The stencil buffer takes size and layers from the depth buffer, which is there without depth for that
// (isl_emit_depth_stencil_hiz).
void emit_depth(Batch& b, const DrawSetup& s) {
    PIPE_CONTROL wait, clean;
    wait.DepthStallEnable = true, clean.DepthCacheFlushEnable = true;
    flush(b, wait), flush(b, clean), flush(b, wait);

    T3DSTATE_DEPTH_BUFFER db;
    db.MOCS = kMocs, db.SurfaceType = T3DSTATE_DEPTH_BUFFER::SURFTYPE_NULL, db.SurfaceFormat = T3DSTATE_DEPTH_BUFFER::D32_FLOAT;
    if (s.has_depth || s.has_stencil) {
        const HwSurf& z = s.has_depth ? s.depth : s.stencil;
        db.SurfaceType = T3DSTATE_DEPTH_BUFFER::SURFTYPE_2D;
        db.Width = z.width - 1, db.Height = z.height - 1, db.MinimumArrayElement = z.layer, db.LOD = z.lod;
        db.Depth = db.RenderTargetViewExtent = z.depth - 1;
        db.StencilWriteEnable = s.has_stencil;
    }
    if (s.has_depth) {
        db.SurfaceFormat = s.depth.format, db.SurfacePitch = s.depth.pitch - 1, db.SurfaceBaseAddress = s.depth.addr;
        db.DepthWriteEnable = true;
    }
    T3DSTATE_HIER_DEPTH_BUFFER hz;
    T3DSTATE_CLEAR_PARAMS clear;
    hz.MOCS = kMocs;
    if (s.has_depth && s.depth.hiz.bound()) {
        db.HierarchicalDepthBufferEnable = true;
        hz.SurfacePitch = s.depth.hiz.pitch - 1, hz.SurfaceBaseAddress = s.depth.hiz.addr;
        clear.DepthClearValue = clear_value(s.depth), clear.DepthClearValueValid = true;
    }
    put_cmd(b, db);
    put_cmd(b, hz);
    T3DSTATE_STENCIL_BUFFER sb;
    sb.MOCS = kMocs;
    if (s.has_stencil)
        sb.StencilBufferEnable = true, sb.SurfacePitch = s.stencil.pitch - 1, sb.SurfaceBaseAddress = s.stencil.addr;
    put_cmd(b, sb);
    put_cmd(b, clear);
}

void emit_viewports(Batch& b, const DrawSetup& s) {
    const P::Viewport& v = s.view[0].vp;
    const bool clamp = s.rs.flags & abi::kPipeRsDepthClamp;
    CC_VIEWPORT cc;
    cc.MinimumDepth = clamp ? minf(v.znear, v.zfar) : 0.0f, cc.MaximumDepth = clamp ? maxf(v.znear, v.zfar) : 1.0f;
    T3DSTATE_VIEWPORT_STATE_POINTERS_CC cp;
    cp.CCViewportPointer = b.state_of(cc, 32);
    put_cmd(b, cp);
    T3DSTATE_VIEWPORT_STATE_POINTERS_SF_CLIP sp;
    sp.SFClipViewportPointer = b.state_of(sf_viewport<SF_CLIP_VIEWPORT>(s, v), 64);
    put_cmd(b, sp);
    T3DSTATE_SCISSOR_STATE_POINTERS scp;
    scp.ScissorRectPointer = b.state_of(scissor_rect<SCISSOR_RECT>(s.view[0], true), 64);
    put_cmd(b, scp);
}

bool emit_blend(Batch& b, const DrawSetup& s) {
    constexpr uint32_t kEntry = BLEND_STATE_ENTRY::kLength;
    const bool a2c = s.ms.alpha_to_coverage, to_one = s.ms.alpha_to_one;
    const uint32_t n = s.nrt ? s.nrt : 1;
    uint32_t* q = nullptr;
    T3DSTATE_BLEND_STATE_POINTERS bp;
    bp.BlendStatePointer = b.alloc(4 * kEntry * n, 64, &q);
    if (!q) return false;
    for (uint32_t i = 0; i < n; ++i) {
        BLEND_STATE_ENTRY e;
        if (i < s.nrt) {
            blend_entry(e, s.blend[i], s.rt[i].integer, s.rt_alpha_one[i], to_one);
            e.IndependentAlphaBlendEnable = indep_alpha(s.blend[i]);
        } else {
            e.WriteDisableRed = e.WriteDisableGreen = e.WriteDisableBlue = e.WriteDisableAlpha = true;
        }
        e.AlphaToCoverageEnable = a2c, e.AlphaToOneEnable = to_one;
        e.pack(q + kEntry * i);
    }
    put_cmd(b, bp);
    COLOR_CALC_STATE cc;
    cc.BlendConstantColorRed = s.blend_color[0], cc.BlendConstantColorGreen = s.blend_color[1];
    cc.BlendConstantColorBlue = s.blend_color[2], cc.BlendConstantColorAlpha = s.blend_color[3];
    cc.StencilReferenceValue = s.ds.front.ref, cc.BackfaceStencilReferenceValue = s.ds.back.ref;
    T3DSTATE_CC_STATE_POINTERS cp;
    cp.ColorCalcStatePointer = b.state_of(cc, 64);
    put_cmd(b, cp);

    DEPTH_STENCIL_STATE ds;
    ds.DepthTestEnable = s.has_depth && s.ds.depth_test;
    ds.DepthBufferWriteEnable = ds.DepthTestEnable && s.ds.depth_write;
    ds.DepthTestFunction = cmp_func(s.ds.depth_func, kCmp);
    if (s.has_stencil && s.ds.stencil) {
        const P::Stencil &f = s.ds.front, &k = s.ds.back;
        ds.StencilTestEnable = ds.DoubleSidedStencilEnable = true;
        ds.StencilBufferWriteEnable = f.writemask || k.writemask;
        ds.StencilTestFunction = cmp_func(f.func, kCmp), ds.BackfaceStencilTestFunction = cmp_func(k.func, kCmp);
        ds.StencilFailOp = stencil_op(f.fail), ds.BackfaceStencilFailOp = stencil_op(k.fail);
        ds.StencilPassDepthFailOp = stencil_op(f.zfail), ds.BackfaceStencilPassDepthFailOp = stencil_op(k.zfail);
        ds.StencilPassDepthPassOp = stencil_op(f.zpass), ds.BackfaceStencilPassDepthPassOp = stencil_op(k.zpass);
        ds.StencilTestMask = f.mask, ds.BackfaceStencilTestMask = k.mask;
        ds.StencilWriteMask = f.writemask, ds.BackfaceStencilWriteMask = k.writemask;
    }
    T3DSTATE_DEPTH_STENCIL_STATE_POINTERS dp;
    dp.PointertoDEPTH_STENCIL_STATE = b.state_of(ds, 64);
    put_cmd(b, dp);
    return !b.oom;
}

template <class T> void put_constants(Batch& b, uint32_t regs, uint32_t data) {
    T c;
    c.ConstantBody.MOCS = kMocs;
    // Buffer 0 would be relative to the dynamic state
    c.ConstantBody.ReadLength[3] = regs, c.ConstantBody.Buffer[3] = regs ? data : 0;
    if (uint32_t* p = put_cmd(b, c); p && regs) b.reloc_cmd(p + 6);
}

bool emit_constants(Batch& b, const DrawSetup& s, StageState st[3]) {
    const eu::Program &vs = s.vs->prog, &fs = s.fs->prog;
    const eu::Program* gs = s.gs ? &s.gs->prog : nullptr;
    const uint32_t base = s.draw.indexed ? static_cast<uint32_t>(s.draw.base_vertex) : s.draw.first;
    const uint32_t vdrv[4] = {base, 0, 0, 0};
    const P::CoordRows fc = P::coord_rows(s.rs.flags, s.rs.coord_row, s.fb_height);
    const uint32_t fdrv[4] = {fbits(fc.scale), fbits(fc.offset), 0, 0};
    bool copied = false;
    if (!push_constants(b, vs, s.stage[0], vdrv, st[0].push, copied, copy_dword) ||
        !push_constants(b, fs, s.stage[1], fdrv, st[1].push, copied, copy_dword) ||
        (gs && !push_constants(b, *gs, *s.gs_stage, fdrv, st[2].push, copied, copy_dword)))
        return false;
    if (copied) { // the copies land before the constants are read
        PIPE_CONTROL pc;
        pc.CommandStreamerStallEnable = pc.StallAtPixelScoreboard = pc.ConstantCacheInvalidationEnable = true;
        flush(b, pc);
    }
    put_constants<T3DSTATE_CONSTANT_VS>(b, vs.push_regs, st[0].push);
    put_constants<T3DSTATE_CONSTANT_GS>(b, gs ? gs->push_regs : 0, st[2].push);
    put_constants<T3DSTATE_CONSTANT_PS>(b, fs.push_regs, st[1].push);
    return !b.oom;
}

bool emit_tables(Batch& b, const DrawSetup& s, StageState st[3], uint32_t null_ss) {
    if (!stage_surfaces<Hw>(b, s, s.stage[0], s.vs->prog, null_ss, st[0]) ||
        !stage_surfaces<Hw>(b, s, s.stage[1], s.fs->prog, null_ss, st[1]) ||
        (s.gs && !stage_surfaces<Hw>(b, s, *s.gs_stage, s.gs->prog, null_ss, st[2])))
        return false;
    T3DSTATE_BINDING_TABLE_POINTERS_VS bv;
    bv.PointertoVSBindingTable = st[0].bt;
    put_cmd(b, bv);
    T3DSTATE_BINDING_TABLE_POINTERS_GS bg;
    bg.PointertoGSBindingTable = st[2].bt;
    put_cmd(b, bg);
    T3DSTATE_BINDING_TABLE_POINTERS_PS bp;
    bp.PointertoPSBindingTable = st[1].bt;
    put_cmd(b, bp);
    T3DSTATE_SAMPLER_STATE_POINTERS_VS sv;
    sv.PointertoVSSamplerState = st[0].samplers;
    put_cmd(b, sv);
    T3DSTATE_SAMPLER_STATE_POINTERS_GS sg;
    sg.PointertoGSSamplerState = st[2].samplers;
    put_cmd(b, sg);
    T3DSTATE_SAMPLER_STATE_POINTERS_PS sp;
    sp.PointertoPSSamplerState = st[1].samplers;
    put_cmd(b, sp);
    return true;
}

// The write positions are registers that memory keeps between the draws.
bool emit_streamout(Batch& b, const DrawSetup& s, const eu::Program& vs) {
    const P::StreamOut& so = s.so;
    if (!so.nbuf) return put_cmd(b, T3DSTATE_STREAMOUT{}) != nullptr; // the clipper discards
    stall(b);
    bool on[abi::kPipeMaxStreamBuffers] = {};
    for (uint32_t i = 0; i < abi::kPipeMaxStreamBuffers; ++i) {
        T3DSTATE_SO_BUFFER x;
        x.SOBufferIndex = i, x.MOCS = kMocs;
        if ((on[i] = i < so.nbuf && so.buf[i].mem.size)) {
            x.SurfacePitch = so.buf[i].stride;
            x.SurfaceBaseAddress = s.so_addr[i], x.SurfaceEndAddress = s.so_addr[i] + (so.buf[i].mem.size & ~uint64_t{3});
            if (so.append) {
                load_mem(b, kSoWriteOffset + 4 * i, s.so_offset[i]);
            } else {
                MI_LOAD_REGISTER_IMM l;
                l.RegisterOffset = kSoWriteOffset + 4 * i;
                put_cmd(b, l);
            }
        }
        put_cmd(b, x);
    }
    gpu::Vec<SO_DECL> decls;
    uint32_t used = 0;
    if (!stream_decls(so, vs, decls, used)) return false;
    T3DSTATE_SO_DECL_LIST l;
    l.DWordLength = 1 + 2 * static_cast<uint32_t>(decls.size());
    l.StreamtoBufferSelects0 = used, l.NumEntries0 = static_cast<uint32_t>(decls.size());
    put_cmd(b, l);
    for (const SO_DECL& d : decls) {
        SO_DECL_ENTRY e;
        e.Stream0Decl = d;
        put_cmd(b, e);
    }
    T3DSTATE_STREAMOUT x;
    x.SOFunctionEnable = x.SOStatisticsEnable = true;
    x.SOBufferEnable0 = on[0], x.SOBufferEnable1 = on[1], x.SOBufferEnable2 = on[2], x.SOBufferEnable3 = on[3];
    // Without rendering nothing reaches the clipper, whose counter the primitive query reads; it discards then
    x.RenderingDisable = (s.rs.flags & abi::kPipeRsDiscard) && !s.count[kCountGenerated].end;
    x.ReorderMode = s.rs.flags & abi::kPipeRsFlatFirst ? T3DSTATE_STREAMOUT::LEADING : T3DSTATE_STREAMOUT::TRAILING;
    x.Stream0VertexReadLength = (vs.vue_slots + 1) / 2 - 1;
    return put_cmd(b, x) != nullptr;
}

void save_stream_pos(Batch& b, const DrawSetup& s) {
    PIPE_CONTROL pc;
    pc.CommandStreamerStallEnable = pc.StallAtPixelScoreboard = pc.PipeControlFlushEnable = pc.DCFlushEnable = true;
    flush(b, pc);
    for (uint32_t i = 0; i < s.so.nbuf; ++i)
        if (s.so_offset[i]) store_reg(b, kSoWriteOffset + 4 * i, s.so_offset[i]);
}

bool stores(const StageBind& bind) {
    bool w = bind.buf_writes;
    for (const ImageSurf& i : bind.images) w |= i.writes;
    return w;
}

void emit_geometry_stages(Device& d, Batch& b, const DrawSetup& s, const StageState st[3]) {
    const Limits& l = limits(d);
    const Render& r = *d.r3d;
    const eu::Program& vs = s.vs->prog;
    T3DSTATE_VS x;
    x.KernelStartPointer = s.vs->ksp, x.BindingTableEntryCount = st[0].nbt, x.SamplerCount = sampler_count(st[0].nsamp);
    x.DispatchGRFStartRegisterForURBData = vs.grf_start, x.VertexURBEntryReadLength = vs.urb_read_regs;
    x.Enable = x.StatisticsEnable = true, x.VSaccessesUAV = stores(s.stage[0]), x.MaximumNumberofThreads = l.vs_threads - 1;
    if (vs.scratch) x.PerThreadScratchSpace = scratch_code(r.scratch_thread[0]), x.ScratchSpaceBasePointer = r.scratch[0].gtt;
    put_cmd(b, x);
    put_cmd(b, T3DSTATE_HS{});
    put_cmd(b, T3DSTATE_TE{});
    put_cmd(b, T3DSTATE_DS{});
    T3DSTATE_GS g;
    g.StatisticsEnable = true;
    if (!s.gs) {
        g.DispatchGRFStartRegisterForURBData = 1, g.IncludeVertexHandles = true;
        put_cmd(b, g);
        return;
    }
    const eu::Program& gs = s.gs->prog;
    g.KernelStartPointer = s.gs->ksp, g.BindingTableEntryCount = st[2].nbt, g.SamplerCount = sampler_count(st[2].nsamp);
    g.Enable = true, g.GSaccessesUAV = stores(*s.gs_stage), g.IncludePrimitiveID = gs.gs_prim_id, g.MaximumNumberofThreads = l.gs_threads - 1;
    g.DispatchMode = gs.gs_dual ? T3DSTATE_GS::DISPATCH_MODE_DUAL_OBJECT
                   : gs.gs_invocations > 1 ? T3DSTATE_GS::DISPATCH_MODE_DUAL_INSTANCE : T3DSTATE_GS::DISPATCH_MODE_SINGLE;
    g.InstanceControl = gs.gs_invocations - 1;
    g.DispatchGRFStartRegisterForURBData = gs.grf_start, g.VertexURBEntryReadLength = gs.urb_read_regs;
    g.OutputTopology = s.gs_out == S::GsPrim::kPoints ? 1 : s.gs_out == S::GsPrim::kLines ? 3 : 5; // list or strips
    g.OutputVertexSize = (gs.vue_slots + 1) / 2 * 2 - 1;
    g.ControlDataFormat = T3DSTATE_GS::GSCTL_CUT, g.ControlDataHeaderSize = gs.gs_ctl_hwords;
    // the provoking vertex of the odd triangles of a strip keeps its place
    g.ReorderMode = s.rs.flags & abi::kPipeRsFlatFirst ? T3DSTATE_GS::LEADING : T3DSTATE_GS::TRAILING;
    if (gs.scratch) g.PerThreadScratchSpace = scratch_code(r.scratch_thread[2]), g.ScratchSpaceBasePointer = r.scratch[2].gtt;
    put_cmd(b, g);
}

void emit_raster(Batch& b, const DrawSetup& s, const eu::Program& last) {
    const eu::Program& fs = s.fs->prog;
    const bool last_pv = !(s.rs.flags & abi::kPipeRsFlatFirst), multisample = s.samples > 1 && (s.rs.flags & abi::kPipeRsMultisample);
    const uint32_t front = s.rs.flags & abi::kPipeRsFrontCcw ? 1 : 0, cull = cull_mode(s.rs.cull);
    T3DSTATE_CLIP c;
    c.ClipEnable = c.EarlyCullEnable = c.GuardbandClipTestEnable = c.StatisticsEnable = true;
    c.FrontWinding = front, c.CullMode = cull;
    c.APIMode = s.rs.flags & abi::kPipeRsClipHalfZ ? T3DSTATE_CLIP::APIMODE_D3D : T3DSTATE_CLIP::APIMODE_OGL;
    c.ViewportXYClipTestEnable = !points_or_lines(s), c.ViewportZClipTestEnable = !(s.rs.flags & abi::kPipeRsDepthClamp);
    c.MinimumPointWidth = 0.125f, c.MaximumPointWidth = kMaxPointSize;
    c.UserClipDistanceClipTestEnableBitmask = s.rs.clip_mask & last.clip_mask;
    c.NonPerspectiveBarycentricEnable = (fs.bary_mask & kBaryNonPersp) != 0;
    c.ForceZeroRTAIndexEnable = s.layers == 1 || !last.layer;
    if (s.rs.flags & abi::kPipeRsDiscard) c.ClipMode = T3DSTATE_CLIP::CLIPMODE_REJECT_ALL;
    c.TriangleStripListProvokingVertexSelect = last_pv ? 2 : 0, c.TriangleFanProvokingVertexSelect = last_pv ? 2 : 1;
    c.LineStripListProvokingVertexSelect = last_pv ? 1 : 0;
    put_cmd(b, c);

    T3DSTATE_SF f;
    f.ViewportTransformEnable = f.StatisticsEnable = true;
    f.FrontWinding = front, f.CullMode = cull, f.ScissorRectangleEnable = true;
    f.FrontFaceFillMode = fill_mode(s.rs.poly_front), f.BackFaceFillMode = fill_mode(s.rs.poly_back);
    f.GlobalDepthOffsetEnableSolid = s.rs.flags & abi::kPipeRsOffsetFill;
    f.GlobalDepthOffsetEnableWireframe = s.rs.flags & abi::kPipeRsOffsetLine;
    f.GlobalDepthOffsetEnablePoint = s.rs.flags & abi::kPipeRsOffsetPoint;
    f.GlobalDepthOffsetConstant = s.rs.offset_units * 2.0f, f.GlobalDepthOffsetScale = s.rs.offset_factor;
    f.GlobalDepthOffsetClamp = s.rs.offset_clamp;
    f.DepthBufferSurfaceFormat = s.has_depth ? s.depth.format : uint32_t{T3DSTATE_SF::D16_UNORM}; // the unit of the offset
    if (multisample) f.MultisampleRasterizationMode = T3DSTATE_WM::MSRASTMODE_ON_PATTERN;
    const bool smooth = (s.rs.flags & abi::kPipeRsLineSmooth) && !multisample;
    f.AntialiasingEnable = smooth, f.AALineDistanceMode = T3DSTATE_SF::AALINEDISTANCE_TRUE;
    f.LineEndCapAntialiasingRegionWidth = smooth ? T3DSTATE_SF::_10pixels : T3DSTATE_SF::_05pixels;
    f.LineStippleEnable = s.rs.flags & abi::kPipeRsLineStipple;
    const float width = smooth || multisample ? s.rs.line_width : roundf_(s.rs.line_width);
    f.LineWidth = width < 1.5f && !multisample ? 0.0f : minf(width, kMaxLineWidth); // 0: one pixel wide
    const bool prog = (s.rs.flags & abi::kPipeRsProgPointSize) && last.point_size;
    f.PointWidthSource = prog ? T3DSTATE_SF::Vertex : T3DSTATE_SF::State;
    f.PointWidth = clampf(s.rs.point_size, kMinPointSize, kMaxPointSize);
    f.TriangleStripListProvokingVertexSelect = c.TriangleStripListProvokingVertexSelect;
    f.TriangleFanProvokingVertexSelect = c.TriangleFanProvokingVertexSelect;
    f.LineStripListProvokingVertexSelect = c.LineStripListProvokingVertexSelect;
    put_cmd(b, f);
    if (s.rs.flags & abi::kPipeRsPolyStipple) {
        T3DSTATE_POLY_STIPPLE_PATTERN pp;
        const bool ll = s.rs.flags & abi::kPipeRsFragCoordLowerLeft;
        for (uint32_t k = 0; k < 32; ++k) pp.PatternRow[k] = s.rs.poly_stipple[(ll ? s.fb_height - 1 - k : k) & 31];
        put_cmd(b, pp);
    }
    if (s.rs.flags & abi::kPipeRsLineStipple) {
        T3DSTATE_LINE_STIPPLE ls;
        ls.LineStipplePattern = s.rs.line_pattern, ls.LineStippleRepeatCount = s.rs.line_factor;
        ls.LineStippleInverseRepeatCount = 1.0f / static_cast<float>(s.rs.line_factor);
        put_cmd(b, ls);
    }
}

bool emit_pixel(Device& d, Batch& b, const DrawSetup& s, const StageState& st, const eu::Program& last) {
    const eu::Program& fs = s.fs->prog;
    const Render& r = *d.r3d;
    T3DSTATE_SBE sbe;
    sbe.NumberofSFOutputAttributes = static_cast<uint32_t>(fs.fs_inputs.size());
    const auto prim_id = [](uint32_t, SF_OUTPUT_ATTRIBUTE_DETAIL& a) {
        a.ComponentOverrideX = a.ComponentOverrideY = a.ComponentOverrideZ = a.ComponentOverrideW = true;
        a.ConstantSource = SF_OUTPUT_ATTRIBUTE_DETAIL::PRIM_ID;
    };
    if (!sbe_attributes(s, last, fs, sbe, sbe.Attribute, prim_id)) return false;
    put_cmd(b, sbe);

    const bool a2c = s.ms.alpha_to_coverage;
    bool writable = false;
    for (uint32_t i = 0; i < s.nrt; ++i) writable |= s.blend[i].color_mask != 0;
    T3DSTATE_WM wm;
    wm.StatisticsEnable = s.statistics;
    wm.BarycentricInterpolationMode = fs.bary_mask;
    wm.PointRasterizationRule = T3DSTATE_WM::RASTRULE_UPPER_RIGHT;
    wm.LineAntialiasingRegionWidth = T3DSTATE_WM::_10pixels, wm.LineEndCapAntialiasingRegionWidth = T3DSTATE_WM::_05pixels;
    wm.LineStippleEnable = s.rs.flags & abi::kPipeRsLineStipple, wm.PolygonStippleEnable = s.rs.flags & abi::kPipeRsPolyStipple;
    wm.PixelShaderUsesSourceDepth = fs.src_depth, wm.PixelShaderUsesSourceW = fs.src_w;
    wm.PixelShaderComputedDepthMode = fs.writes_depth ? T3DSTATE_WM::PSCDEPTH_ON : T3DSTATE_WM::PSCDEPTH_OFF;
    wm.PixelShaderKillsPixel = fs.kills || a2c;
    wm.ThreadDispatchEnable = writable || fs.writes_depth || wm.PixelShaderKillsPixel || fs.stores;
    wm.PSUAVonly = fs.stores && !writable && !fs.writes_depth;
    wm.EarlyDepthStencilControl = fs.early_tests ? T3DSTATE_WM::EDSC_PREPS : fs.stores ? T3DSTATE_WM::EDSC_PSEXEC : T3DSTATE_WM::EDSC_NORMAL;
    if (s.samples > 1) {
        if (s.rs.flags & abi::kPipeRsMultisample) wm.MultisampleRasterizationMode = T3DSTATE_WM::MSRASTMODE_ON_PATTERN;
        wm.MultisampleDispatchMode = T3DSTATE_WM::MSDISPMODE_PERPIXEL;
    }
    put_cmd(b, wm);

    T3DSTATE_SAMPLE_MASK sm;
    sm.SampleMask = s.samples > 1 ? s.ms.mask & ((1u << s.samples) - 1) : 1;
    put_cmd(b, sm);
    T3DSTATE_PS x;
    x.KernelStartPointer0 = s.fs->ksp, x.BindingTableEntryCount = st.nbt, x.SamplerCount = sampler_count(st.nsamp);
    x.MaximumNumberofThreads = limits(d).wm_threads - 1, x.SampleMask = sm.SampleMask;
    x.PushConstantEnable = fs.push_regs > 0, x.AttributeEnable = fs.fs_inputs.size() > 0, x.PSAccessesUAV = fs.stores;
    x.DualSourceBlendEnable = fs.dual_source && s.nrt && s.blend[0].enable && s.blend[0].dual_source();
    x._8PixelDispatchEnable = true, x.DispatchGRFStartRegisterForConstantSetupData0 = fs.grf_start;
    if (fs.simd16) { // beside SIMD8 the 16 pixel kernel is number 2
        x._16PixelDispatchEnable = true, x.KernelStartPointer2 = s.fs->ksp + fs.simd16;
        x.DispatchGRFStartRegisterForConstantSetupData2 = fs.grf_start16;
    }
    if (fs.scratch) x.PerThreadScratchSpace = scratch_code(r.scratch_thread[1]), x.ScratchSpaceBasePointer = r.scratch[1].gtt;
    put_cmd(b, x);
    return true;
}

void put_vb(Batch& b, uint32_t slot, const HwVb& v) {
    VERTEX_BUFFER_STATE x;
    x.VertexBufferIndex = slot, x.AddressModifyEnable = true, x.MOCS = kMocs, x.BufferPitch = v.stride;
    x.NullVertexBuffer = !v.size;
    if (!x.NullVertexBuffer) x.BufferStartingAddress = v.addr, x.EndAddress = v.addr + v.size - 1;
    if (v.divisor) x.BufferAccessType = VERTEX_BUFFER_STATE::INSTANCEDATA, x.InstanceDataStepRate = v.divisor;
    if (uint32_t* p = put_cmd(b, x); p && v.local) b.reloc_cmd(p + 1), b.reloc_cmd(p + 2);
}

void put_element(Batch& b, uint32_t vb, uint32_t format, uint32_t offset, const uint32_t c[4], bool edge = false) {
    VERTEX_ELEMENT_STATE e;
    e.Valid = true, e.VertexBufferIndex = vb, e.SourceElementFormat = format, e.SourceElementOffset = offset, e.EdgeFlagEnable = edge;
    e.Component0Control = c[0], e.Component1Control = c[1], e.Component2Control = c[2], e.Component3Control = c[3];
    put_cmd(b, e);
}

void emit_vertex_fetch(Batch& b, const DrawSetup& s, const eu::Program& vs) {
    constexpr uint32_t kSrc = 1, k0 = 2, k1f = 3, k1i = 4, kVid = 5, kIid = 6; // VFCOMP_STORE_*
    constexpr uint32_t kRgba32Uint = 2, kRg32Uint = 135, kR8Uint = 323;
    HwVb cvb;
    cvb.local = true, cvb.size = P::kMaxAttribs * kSlotBytes;
    cvb.addr = b.put(s.elem_const, cvb.size, 64);

    const auto nattr = static_cast<uint32_t>(vs.vs_attrs.size());
    const bool ids = vs.vertex_id || vs.instance_id || !nattr; // at least one element
    uint32_t used = 0;
    for (const eu::VsAttr& a : vs.vs_attrs)
        if (a.index < P::kMaxAttribs && s.elem_valid[a.index]) used |= 1u << s.elem[a.index].vb;
    const uint32_t nvb = static_cast<uint32_t>(__builtin_popcount(used)) + 1 + s.edge_flags;
    T3DSTATE_VERTEX_BUFFERS vbs;
    vbs.DWordLength = VERTEX_BUFFER_STATE::kLength * nvb + 1 - T3DSTATE_VERTEX_BUFFERS::kBias;
    put_cmd(b, vbs);
    for (uint32_t i = 0; i < P::kMaxVertexBuffers; ++i)
        if (used >> i & 1) put_vb(b, i, s.vb[i]);
    if (s.edge_flags) put_vb(b, kEdgeVb, s.edge);
    put_vb(b, kConstVb, cvb);

    T3DSTATE_VERTEX_ELEMENTS ves;
    ves.DWordLength = VERTEX_ELEMENT_STATE::kLength * (nattr + ids + s.edge_flags) + 1 - T3DSTATE_VERTEX_ELEMENTS::kBias;
    put_cmd(b, ves);
    for (const eu::VsAttr& a : vs.vs_attrs) {
        uint32_t c[4] = {kSrc, kSrc, kSrc, kSrc};
        if (a.index < P::kMaxAttribs && s.elem_valid[a.index]) {
            const HwElem& h = s.elem[a.index];
            for (uint32_t k = h.comps; k < 4; ++k) c[k] = k < 3 ? k0 : h.integer ? k1i : k1f;
            put_element(b, h.vb, h.format, h.offset, c);
        } else {
            put_element(b, kConstVb, kRgba32Uint, (a.index < P::kMaxAttribs ? a.index : 0) * kSlotBytes, c);
        }
    }
    if (ids) {
        const uint32_t c[4] = {k0, k0, vs.vertex_id ? kVid : k0, vs.instance_id ? kIid : k0};
        put_element(b, kConstVb, kRg32Uint, 0, c);
    }
    if (s.edge_flags) { // has to be the last element
        const uint32_t c[4] = {kSrc, k0, k0, k0};
        put_element(b, kEdgeVb, kR8Uint, 0, c, true);
    }
}

// Haswell PRM, "Depth Buffer Clear" and the two sections after it; rectangles want clipping and viewport off ("RECTLIST")
void emit_hiz_state(Batch& b, const DrawSetup& s, HizOp op) {
    T3DSTATE_CLIP c;
    c.ForceZeroRTAIndexEnable = true;
    put_cmd(b, c);
    T3DSTATE_SF f;
    f.CullMode = T3DSTATE_SF::CULLMODE_NONE, f.DepthBufferSurfaceFormat = s.depth.format;
    if (s.samples > 1) f.MultisampleRasterizationMode = T3DSTATE_WM::MSRASTMODE_ON_PATTERN;
    put_cmd(b, f);
    T3DSTATE_WM wm;
    wm.DepthBufferClear = op == HizOp::kClear, wm.DepthBufferResolveEnable = op == HizOp::kResolve;
    wm.HierarchicalDepthBufferResolveEnable = op == HizOp::kAmbiguate;
    if (s.samples > 1) wm.MultisampleRasterizationMode = T3DSTATE_WM::MSRASTMODE_ON_PATTERN, wm.MultisampleDispatchMode = T3DSTATE_WM::MSDISPMODE_PERPIXEL;
    put_cmd(b, wm);
    DEPTH_STENCIL_STATE ds;
    ds.DepthBufferWriteEnable = true, ds.DepthTestEnable = op == HizOp::kResolve;
    ds.DepthTestFunction = cmp_func(abi::PipeCompare::kNever, kCmp);
    if (s.has_stencil) {
        ds.StencilTestEnable = ds.DoubleSidedStencilEnable = ds.StencilBufferWriteEnable = true;
        ds.StencilTestFunction = ds.BackfaceStencilTestFunction = cmp_func(abi::PipeCompare::kAlways, kCmp);
        ds.StencilPassDepthPassOp = ds.BackfaceStencilPassDepthPassOp = stencil_op(abi::PipeStencilOp::kReplace);
        ds.StencilTestMask = ds.BackfaceStencilTestMask = ds.StencilWriteMask = ds.BackfaceStencilWriteMask = 0xff;
    }
    T3DSTATE_DEPTH_STENCIL_STATE_POINTERS dp;
    dp.PointertoDEPTH_STENCIL_STATE = b.state_of(ds, 64);
    put_cmd(b, dp);
}

bool draw_or_op(Device& d, Batch& b, const DrawSetup& s, bool next, const UrbRows& rows, const HizOp* op) {
    if (!s.vs || !s.fs || (s.gs && (!s.gs_stage || s.gs->prog.gs_entry_rows > rows.gs)) || s.vs->prog.vue_slots > 4 * rows.vs)
        return false;
    const eu::Program& last = (s.gs ? s.gs : s.vs)->prog; // feeds stream output, the clipper and the fragment shader
    const UrbLimits& l = limits(d).urb;
    StageState st[3]; // VS, PS, GS

    // binding tables first: their pointers are 64 KB offsets from the surface state base
    st[0].nbt = bt_entries(s.vs->prog, false, 0, s.stage[0].image_end);
    st[1].nbt = bt_entries(s.fs->prog, true, s.nrt, s.stage[1].image_end);
    if (s.gs) st[2].nbt = bt_entries(s.gs->prog, false, 0, s.gs_stage->image_end);
    for (StageState& x : st) {
        uint32_t* q = nullptr;
        x.bt = b.alloc((x.nbt ? x.nbt : 1) * 4, 32, &q);
        if (!q || x.bt >= 0x10000) return false;
    }
    HwSurf none;
    none.type = kSurftypeNull, none.width = s.fb_width, none.height = s.fb_height, none.depth = s.layers;
    uint32_t* nq = nullptr;
    const uint32_t null_ss = b.alloc(Hw::kSurf, Hw::kSurf, &nq);
    if (!nq) return false;
    fill_surface(nq, none, true);

    if (!next) {
        emit_base(b);
        emit_shared(b, s, l, urb_split(l, rows), rows);
        emit_depth(b, s);
    }
    emit_viewports(b, s);
    if (!emit_blend(b, s) || !emit_constants(b, s, st) || !emit_tables(b, s, st, null_ss)) return false;
    emit_geometry_stages(d, b, s, st);
    if (!emit_streamout(b, s, last)) return false;
    emit_raster(b, s, last);
    if (!emit_pixel(d, b, s, st[1], last)) return false;
    if (op) emit_hiz_state(b, s, *op);
    emit_vertex_fetch(b, s, s.vs->prog);

    T3DSTATE_VF vf;
    vf.IndexedDrawCutIndexEnable = s.draw.indexed && s.ib_restart, vf.CutIndex = s.restart_index;
    put_cmd(b, vf);
    if (s.draw.indexed) {
        if (!s.ib_size) return false;
        T3DSTATE_INDEX_BUFFER ib;
        ib.IndexFormat = s.ib_bytes / 2, ib.MOCS = kMocs;
        ib.BufferStartingAddress = s.ib_addr, ib.BufferEndingAddress = s.ib_addr + s.ib_size - 1;
        put_cmd(b, ib);
    }
    for (uint32_t k = 0; k < kCountKinds; ++k) store_count(b, k, s.count[k].begin);
    T3DPRIMITIVE p;
    p.PrimitiveTopologyType = op ? _3DPRIM_RECTLIST : topology(s);
    p.VertexAccessType = s.draw.indexed ? T3DPRIMITIVE::RANDOM : T3DPRIMITIVE::SEQUENTIAL;
    p.VertexCountPerInstance = s.draw.count, p.StartVertexLocation = s.draw.first;
    p.InstanceCount = s.draw.instances, p.StartInstanceLocation = s.draw.base_instance;
    p.BaseVertexLocation = s.draw.indexed ? s.draw.base_vertex : 0;
    put_cmd(b, p);
    if (s.so.nbuf) save_stream_pos(b, s);
    for (uint32_t k = 0; k < kCountKinds; ++k) store_count(b, k, s.count[k].end);
    return !b.oom;
}

bool draw(Device& d, Batch& b, const DrawSetup& s, bool next, const UrbRows& rows) { return draw_or_op(d, b, s, next, rows, nullptr); }

// Written once the commands before it have finished and their targets are flushed
void timestamp(Batch& b, uint64_t addr) {
    PIPE_CONTROL pc;
    pc.RenderTargetCacheFlushEnable = pc.DepthCacheFlushEnable = pc.DCFlushEnable = pc.CommandStreamerStallEnable = true;
    pc.PostSyncOperation = PIPE_CONTROL::WriteTimestamp;
    flush(b, pc, addr);
}

void threads(const Device& d, uint32_t n[3]) {
    const Limits& l = limits(d);
    n[0] = l.vs_threads, n[1] = l.wm_threads, n[2] = l.gs_threads;
}

} // namespace

// emit_depth() has the flushes before the operation, flush and stall are commands of their own
bool emit_hiz75(Device& d, Batch& b, const HwSurf& depth, HizOp op, const HwSurf* stencil, uint8_t value) {
    auto* s = gpu::make<DrawSetup>();
    if (!s) return false;
    const auto n = static_cast<uint32_t>(__builtin_ctz(depth.samples)); // the samples are part of the 8 x 4
    const uint32_t bw = 8u >> ((n + 1) / 2), bh = 4u >> (n / 2);
    const uint32_t w = (depth.level_w() + bw - 1) & ~(bw - 1), h = (depth.level_h() + bh - 1) & ~(bh - 1);
    const float x = static_cast<float>(w), y = static_cast<float>(h);
    const float v[3][4] = {{x, y, 0, 1}, {0, y, 0, 1}, {0, 0, 0, 1}};
    s->vb[0].addr = b.put(v, sizeof(v), 64), s->vb[0].size = sizeof(v), s->vb[0].stride = sizeof(v[0]), s->vb[0].local = true;
    s->elem_valid[0] = true; // R32G32B32A32_FLOAT
    s->vs = d.r3d->rect_vs, s->fs = d.r3d->empty_fs;
    s->draw.prim = abi::PipePrim::kTriangles, s->draw.count = 3, s->draw.instances = 1;
    s->view[0].vp = {0, 0, x, y, 0, 1}, s->fb_width = w, s->fb_height = h;
    s->has_depth = true, s->depth = depth, s->depth.depth = 1, s->samples = depth.samples;
    if (!depth.lod) s->depth.width = w, s->depth.height = h;
    if (stencil) s->has_stencil = true, s->stencil = *stencil, s->ds.front.ref = s->ds.back.ref = value;
    const bool ok = draw_or_op(d, b, *s, false, {}, &op);
    gpu::destroy(s);
    PIPE_CONTROL wait, clean;
    wait.DepthStallEnable = true, clean.DepthCacheFlushEnable = true;
    flush(b, clean), flush(b, wait);
    return ok && !b.oom;
}

constexpr StateGen kState75 = {draw, end_of_pipe, timestamp, threads};

} // namespace fb::gen6
