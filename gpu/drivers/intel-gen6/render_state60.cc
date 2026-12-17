// Intel Sandy Bridge 3D pipeline state: one complete Gen6 state set and 3DPRIMITIVE per draw
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Field values follow Mesa crocus (crocus_state.c) and isl unless noted. All addresses are in the global GTT, whose entries
// choose the caching: the memory object control fields stay 0.

#include "render_cmd60.h"
#include "render_gen.h"
#include "core/util/sw_fmt.h"

namespace fb::gen6 {

namespace {

using namespace gx60;

constexpr uint32_t kEdgeVb = 30;      // vertex buffer slot of the polygon edge flags
constexpr uint32_t kConstVb = 31;     // of constant attributes and the element with the vertex and instance id
static_assert(P::kMaxVertexBuffers <= kEdgeVb);
constexpr uint32_t kSlotBytes = 16;   // constant attribute bytes per location
constexpr uint32_t kClInvocations = 0x2338, kSoPrimsWritten = 0x2288;

// Threads and URB of a GT (Mesa intel_device_info.c); the entries have units of 128 bytes
struct Limits {
    uint32_t vs_threads, gs_threads, wm_threads, urb_kb, entries;
};
constexpr Limits kLimits[2] = {{24, 21, 40, 32, 256}, {60, 60, 80, 64, 256}};
const Limits& limits(const Device& d) { return kLimits[d.chip->gt - 1]; }

// Writes after the pipeline go to addr, relative to the batch when local.
void flush(Batch& b, PIPE_CONTROL pc, uint64_t addr = 0, bool local = false) {
    if (pc.PostSyncOperation) pc.DestinationAddressType = PIPE_CONTROL::DAT_GGTT, pc.Address = addr;
    if (uint32_t* p = put_cmd(b, pc); p && local) b.reloc_cmd(p + 2);
}

// Has to come before flushes of the render cache and depth stalls, also those of state commands
// (crocus_emit_post_sync_nonzero_flush).
void before_flush(Batch& b) {
    PIPE_CONTROL stall, write;
    stall.CommandStreamerStallEnable = stall.StallAtPixelScoreboard = true;
    flush(b, stall);
    uint32_t* q = nullptr;
    write.PostSyncOperation = PIPE_CONTROL::WriteImmediateData;
    flush(b, write, b.alloc(8, 8, &q), true);
}

void store_reg(Batch& b, uint32_t reg, uint64_t addr) {
    MI_STORE_REGISTER_MEM m;
    m.UseGlobalGTT = true, m.RegisterAddress = reg, m.MemoryAddress = addr;
    put_cmd(b, m);
}

// Stalls the command streamer until the pipeline is done with pc
void sync(Batch& b, PIPE_CONTROL pc) {
    uint32_t* q = nullptr;
    before_flush(b);
    pc.CommandStreamerStallEnable = true, pc.PostSyncOperation = PIPE_CONTROL::WriteImmediateData;
    flush(b, pc, b.alloc(8, 8, &q), true);
}

} // namespace

void snb::end_of_pipe(Batch& b) {
    PIPE_CONTROL pc;
    pc.RenderTargetCacheFlushEnable = pc.DepthCacheFlushEnable = true;
    sync(b, pc);
}

namespace {

using namespace snb;

void store_count(Batch& b, uint32_t kind, uint64_t addr) {
    if (!addr) return;
    before_flush(b);
    PIPE_CONTROL pc;
    if (kind == kCountSamples) {
        pc.DepthStallEnable = true, pc.PostSyncOperation = PIPE_CONTROL::WritePSDepthCount;
        return flush(b, pc, addr);
    }
    pc.CommandStreamerStallEnable = pc.StallAtPixelScoreboard = true;
    flush(b, pc);
    for (uint32_t k = 0; k < 8; k += 4) store_reg(b, (kind == kCountGenerated ? kClInvocations : kSoPrimsWritten) + k, addr + k);
}

// Elements of pitch bytes (isl_buffer_fill_state)
void buffer_size(RENDER_SURFACE_STATE& r, uint32_t elements) {
    const uint32_t n = elements - 1;
    r.Width = n & 0x7f, r.Height = n >> 7 & 0x1fff, r.Depth = n >> 20 & 0x7f;
}

} // namespace

// isl_surf_fill_state for the subset the driver uses. The shaders select the channels.
void snb::fill_surface(uint32_t* p, const HwSurf& h, bool rt) {
    RENDER_SURFACE_STATE r;
    r.SurfaceType = h.type;
    if (h.type == kSurftypeNull) {
        r.SurfaceFormat = fmt_uint_alias(4);
        r.TiledSurface = true, r.TileWalk = RENDER_SURFACE_STATE::TILEWALK_YMAJOR;
        r.Width = h.width - 1, r.Height = h.height - 1, r.Depth = r.RenderTargetViewExtent = h.depth - 1;
        return r.pack(p);
    }
    r.SurfaceFormat = h.format, r.SurfacePitch = h.pitch - 1, r.SurfaceBaseAddress = h.addr;
    if (h.type == kSurftypeBuffer) {
        buffer_size(r, h.width);
        return r.pack(p);
    }
    r.TiledSurface = h.tiled_y;
    r.TileWalk = h.tiled_y ? RENDER_SURFACE_STATE::TILEWALK_YMAJOR : RENDER_SURFACE_STATE::TILEWALK_XMAJOR;
    r.SurfaceVerticalAlignment = h.valign == 4 ? RENDER_SURFACE_STATE::VALIGN_4 : RENDER_SURFACE_STATE::VALIGN_2;
    r.Width = h.width - 1, r.Height = h.height - 1;
    if (rt && h.samples > 1 && h.height % 4 == 1) ++r.Height; // same distance of the layers as for the sampler (isl)
    r.NumberofMultisamples = static_cast<uint32_t>(__builtin_ctz(h.samples));
    if (h.type == kSurftypeCube) {
        r.CubeFaceEnablePositiveX = r.CubeFaceEnableNegativeX = r.CubeFaceEnablePositiveY = true;
        r.CubeFaceEnableNegativeY = r.CubeFaceEnablePositiveZ = r.CubeFaceEnableNegativeZ = true;
    }
    r.MinimumArrayElement = h.layer;
    r.Depth = h.type == kSurftypeCube ? h.depth / 6 - 1 : h.depth - 1;
    if (rt) r.MIPCountLOD = h.lod, r.RenderTargetViewExtent = h.depth - 1;
    else r.MIPCountLOD = h.levels - 1, r.SurfaceMinLOD = h.min_lod;
    r.pack(p);
}

// Pulled constants are fetched as vec4 elements (cg.h).
void snb::fill_raw(uint32_t* p, uint64_t addr, uint32_t bytes) {
    constexpr uint32_t kRgba32Float = 0, kVec4 = 16;
    RENDER_SURFACE_STATE r;
    r.SurfaceType = kSurftypeBuffer, r.SurfaceFormat = kRgba32Float, r.SurfaceBaseAddress = addr, r.SurfacePitch = kVec4 - 1;
    buffer_size(r, (bytes + kVec4 - 1) / kVec4);
    r.pack(p);
}

// The colour in every encoding a texel may have (crocus_upload_border_color)
uint32_t snb::border_color(Batch& b, const P::Sampler& s, const HwSurf&) {
    SAMPLER_BORDER_COLOR_STATE bc;
#define CHANNEL(c, v)                                                                                 \
    bc.BorderColorFloat##c = v, bc.BorderColorFloat16##c = gpu::sw::f2h(v);                           \
    bc.BorderColorUnorm##c = gpu::sw::unorm(v, 0xff), bc.BorderColorUnorm16##c = gpu::sw::unorm(v, 0xffff); \
    bc.BorderColorSnorm16##c = static_cast<int32_t>(roundf_(clampf(v, -1.0f, 1.0f) * 32767.0f));      \
    bc.BorderColorSnorm8##c = bc.BorderColorSnorm16##c >> 8
    CHANNEL(Red, s.border[0]);
    CHANNEL(Green, s.border[1]);
    CHANNEL(Blue, s.border[2]);
    CHANNEL(Alpha, s.border[3]);
#undef CHANNEL
    return b.state_of(bc, 32);
}

void snb::fill_sampler(uint32_t* p, const P::Sampler& s, const HwSurf& t, uint32_t border_off) {
    constexpr uint32_t kWrap = 0, kClamp = 2;
    constexpr float kMaxLod = 13.0f;
    auto x = sampler_state<SAMPLER_STATE>(s, t, border_off);
    x.MinLOD = minf(x.MinLOD, kMaxLod), x.MaxLOD = minf(x.MaxLOD, kMaxLod);
    x.BaseMipLevel = static_cast<float>(t.min_lod), x.MinandMagStateNotEqual = x.MinModeFilter != x.MagModeFilter;
    x.LODPreClampEnable = SAMPLER_STATE::CLAMP_ENABLE_OGL;
    if (t.type == kSurftype1D) x.TCYAddressControlMode = kWrap; // it is looked at
    if (t.type == kSurftypeCube && s.cube_faces) // all three have to agree
        x.TCXAddressControlMode = x.TCYAddressControlMode = x.TCZAddressControlMode = kClamp;
    x.pack(p);
}

// Flush, then the state base addresses of the batch, then nothing cached from before is valid
void snb::emit_base(Batch& b) {
    constexpr uint32_t kTop = 0xfffff000;
    end_of_pipe(b);
    STATE_BASE_ADDRESS a;
    a.GeneralStateBaseAddressModifyEnable = a.SurfaceStateBaseAddressModifyEnable = a.DynamicStateBaseAddressModifyEnable = true;
    a.IndirectObjectBaseAddressModifyEnable = a.InstructionBaseAddressModifyEnable = true;
    a.GeneralStateAccessUpperBoundModifyEnable = a.DynamicStateAccessUpperBoundModifyEnable = true;
    a.IndirectObjectAccessUpperBoundModifyEnable = a.InstructionAccessUpperBoundModifyEnable = true;
    a.DynamicStateAccessUpperBound = kTop; // without a bound border colours are rejected
    if (uint32_t* p = put_cmd(b, a)) b.reloc_cmd(p + 2), b.reloc_cmd(p + 3);
    PIPE_CONTROL inv;
    inv.InstructionCacheInvalidateEnable = inv.TextureCacheInvalidationEnable = true;
    inv.ConstantCacheInvalidationEnable = inv.StateCacheInvalidationEnable = inv.VFCacheInvalidationEnable = true;
    sync(b, inv);
}

namespace {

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
void emit_shared(Batch& b, const Limits& l, const DrawSetup& s, const UrbRows& rows) {
    constexpr uint32_t kRowsPerUnit = 2;
    T3DSTATE_DRAWING_RECTANGLE dr;
    dr.ClippedDrawingRectangleXMax = s.fb_width - 1, dr.ClippedDrawingRectangleYMax = s.fb_height - 1;
    put_cmd(b, dr);
    put_cmd(b, T3DSTATE_AA_LINE_PARAMETERS{});
    put_cmd(b, T3DSTATE_POLY_STIPPLE_OFFSET{});
    T3DSTATE_MULTISAMPLE ms;
    ms.PixelLocation = T3DSTATE_MULTISAMPLE::CENTER, ms.NumberofMultisamples = static_cast<uint32_t>(__builtin_ctz(s.samples));
    const auto* at = P::sample_positions(4);
    ms.Sample0XOffset = at[0][0], ms.Sample0YOffset = at[0][1], ms.Sample1XOffset = at[1][0], ms.Sample1YOffset = at[1][1];
    ms.Sample2XOffset = at[2][0], ms.Sample2YOffset = at[2][1], ms.Sample3XOffset = at[3][0], ms.Sample3YOffset = at[3][1];
    put_cmd(b, ms);
    T3DSTATE_VF_STATISTICS vst;
    vst.StatisticsEnable = true;
    put_cmd(b, vst);

    // Halves with a geometry program. The flush before every batch covers the URB changing hands.
    const uint32_t space = l.urb_kb * 1024 / (rows.gs ? 2 : 1);
    const auto units = [](uint32_t r) { return (r + kRowsPerUnit - 1) / kRowsPerUnit; };
    const auto entries = [&](uint32_t size) { return (space / (size * 128) < l.entries ? space / (size * 128) : l.entries) & ~3u; };
    const uint32_t vs = units(rows.vs), gs = rows.gs ? units(rows.gs) : vs; // the size counts without entries too
    T3DSTATE_URB u;
    u.VSURBEntryAllocationSize = vs - 1, u.GSURBEntryAllocationSize = gs - 1;
    u.VSNumberofURBEntries = entries(vs), u.GSNumberofURBEntries = rows.gs ? entries(gs) : 0;
    put_cmd(b, u);
}

// Depth and stencil share a buffer of D24_UNORM_S8_UINT or D32_FLOAT_S8X24_UINT (HwCaps::zs_combined): the stencil buffer of
// its own needs the hierarchical depth buffer.
void emit_depth(Batch& b, const HwSurf* zs) {
    PIPE_CONTROL wait, clean;
    wait.DepthStallEnable = true, clean.DepthCacheFlushEnable = true;
    flush(b, wait), flush(b, clean), flush(b, wait);

    T3DSTATE_DEPTH_BUFFER db;
    db.SurfaceType = T3DSTATE_DEPTH_BUFFER::SURFTYPE_NULL, db.SurfaceFormat = T3DSTATE_DEPTH_BUFFER::D32_FLOAT;
    db.TiledSurface = true, db.TileWalk = T3DSTATE_DEPTH_BUFFER::TILEWALK_YMAJOR;
    if (zs) {
        db.SurfaceType = T3DSTATE_DEPTH_BUFFER::SURFTYPE_2D, db.SurfaceFormat = zs->format;
        db.SurfacePitch = zs->pitch - 1, db.SurfaceBaseAddress = zs->addr;
        db.Width = zs->width - 1, db.Height = zs->height - 1, db.MinimumArrayElement = zs->layer;
        db.Depth = db.RenderTargetViewExtent = zs->depth - 1;
    }
    put_cmd(b, db);
    put_cmd(b, T3DSTATE_HIER_DEPTH_BUFFER{});
    put_cmd(b, T3DSTATE_STENCIL_BUFFER{});
    put_cmd(b, T3DSTATE_CLEAR_PARAMS{});
}

void emit_viewports(Batch& b, const DrawSetup& s) {
    constexpr float kGuardband = 8192.0f;
    struct SfClip : SF_VIEWPORT, CLIP_VIEWPORT {};
    const P::Viewport& v = s.view[0].vp;
    const bool clamp = s.rs.flags & abi::kPipeRsDepthClamp;
    CC_VIEWPORT cc;
    cc.MinimumDepth = clamp ? minf(v.znear, v.zfar) : 0.0f, cc.MaximumDepth = clamp ? maxf(v.znear, v.zfar) : 1.0f;
    const auto sf = sf_viewport<SfClip>(s, v, kGuardband);
    T3DSTATE_VIEWPORT_STATE_POINTERS p;
    p.CLIPViewportStateChange = p.SFViewportStateChange = p.CCViewportStateChange = 1;
    p.PointertoCLIP_VIEWPORT = b.state_of(static_cast<const CLIP_VIEWPORT&>(sf), 32);
    p.PointertoSF_VIEWPORT = b.state_of(static_cast<const SF_VIEWPORT&>(sf), 32);
    p.PointertoCC_VIEWPORT = b.state_of(cc, 32);
    put_cmd(b, p);
    T3DSTATE_SCISSOR_STATE_POINTERS scp;
    scp.ScissorRectPointer = b.state_of(scissor_rect<SCISSOR_RECT>(s.view[0], true), 64);
    put_cmd(b, scp);
}

bool emit_blend(Batch& b, const DrawSetup& s, const HwSurf* zs) {
    constexpr uint32_t kEntry = BLEND_STATE_ENTRY::kLength;
    const bool a2c = s.ms.alpha_to_coverage, to_one = s.ms.alpha_to_one;
    const uint32_t n = s.nrt ? s.nrt : 1;
    uint32_t* q = nullptr;
    T3DSTATE_CC_STATE_POINTERS p;
    p.BLEND_STATEChange = p.DEPTH_STENCIL_STATEChange = p.ColorCalcStatePointerValid = true;
    p.PointertoBLEND_STATE = b.alloc(4 * kEntry * n, 64, &q);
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
    COLOR_CALC_STATE cc;
    cc.BlendConstantColorRed = s.blend_color[0], cc.BlendConstantColorGreen = s.blend_color[1];
    cc.BlendConstantColorBlue = s.blend_color[2], cc.BlendConstantColorAlpha = s.blend_color[3];
    cc.StencilReferenceValue = s.ds.front.ref, cc.BackfaceStencilReferenceValue = s.ds.back.ref;
    p.ColorCalcStatePointer = b.state_of(cc, 64);

    DEPTH_STENCIL_STATE ds;
    ds.DepthTestEnable = zs && s.ds.depth_test;
    ds.DepthBufferWriteEnable = ds.DepthTestEnable && s.ds.depth_write;
    ds.DepthTestFunction = cmp_func(s.ds.depth_func, kCmp);
    const bool stencil = zs && (zs->format == T3DSTATE_DEPTH_BUFFER::D24_UNORM_S8_UINT ||
                                zs->format == T3DSTATE_DEPTH_BUFFER::D32_FLOAT_S8X24_UINT);
    if (stencil && s.ds.stencil) {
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
    p.PointertoDEPTH_STENCIL_STATE = b.state_of(ds, 64);
    put_cmd(b, p);
    return !b.oom;
}

bool gather_constants(Batch& b, const DrawSetup& s, StageState st[3]) {
    const uint32_t base = s.draw.indexed ? static_cast<uint32_t>(s.draw.base_vertex) : s.draw.first;
    const uint32_t vdrv[4] = {base, 0, 0, 0};
    const P::CoordRows fc = P::coord_rows(s.rs.flags, s.rs.coord_row, s.fb_height);
    const uint32_t fdrv[4] = {fbits(fc.scale), fbits(fc.offset), 0, 0};
    bool copied = false;
    const auto none = [](Batch&, uint32_t, uint64_t) {}; // what is in GPU memory is pulled (HwCaps::copy_consts)
    return push_constants(b, s.vs->prog, s.stage[0].cb, vdrv, st[0].push, copied, none) &&
           push_constants(b, s.fs->prog, s.stage[1].cb, fdrv, st[1].push, copied, none) &&
           (!s.gs || push_constants(b, s.gs->prog, s.gs_stage->cb, vdrv, st[2].push, copied, none)) && !copied;
}

// Buffer 0 is relative to the dynamic state.
template <class T> void put_constants(Batch& b, uint32_t regs, uint32_t data) {
    T c;
    if (regs) c.Buffer0Valid = true, c.ConstantBody.ConstantBuffer0ReadLength = regs - 1, c.ConstantBody.PointertoConstantBuffer0 = data;
    put_cmd(b, c);
}

// A typed buffer per output, as many elements as fit completely (crocus emit_sol_surface)
bool stream_surfaces(Batch& b, const DrawSetup& s, const StageState& st) {
    constexpr uint32_t kFloat[4] = {216, 133, 64, 0}; // R32_FLOAT, R32G32_FLOAT, R32G32B32_FLOAT, R32G32B32A32_FLOAT
    for (uint32_t k = 0; k < s.so.ndecl; ++k) {
        const P::StreamDecl& o = s.so.decl[k];
        const P::StreamBuffer& buf = s.so.buf[o.buffer];
        const uint32_t bytes = 4u * o.count;
        if (buf.mem.size < o.offset + bytes) continue; // without room, which the stream index limit tells the program
        const uint64_t n = (buf.mem.size - o.offset - bytes) / buf.stride + 1;
        HwSurf h;
        h.type = kSurftypeBuffer, h.format = kFloat[o.count - 1], h.pitch = buf.stride, h.addr = s.so_addr[o.buffer] + o.offset;
        h.width = n < kMaxTexelBuffer ? static_cast<uint32_t>(n) : kMaxTexelBuffer;
        uint32_t* q = nullptr;
        const uint32_t off = b.alloc(Hw::kSurf, Hw::kSurf, &q);
        if (!q) return false;
        fill_surface(q, h, false);
        b.state[st.bt / 4 + eu::kBtStream + k] = off;
    }
    return true;
}

// The vertex to go on with and the room in all buffers; the other indices count without a limit
void emit_stream_index(Batch& b, const DrawSetup& s) {
    uint32_t room = 0xffffffff;
    for (uint32_t i = 0; i < s.so.nbuf; ++i) {
        const uint64_t n = s.so.buf[i].stride ? s.so.buf[i].mem.size / s.so.buf[i].stride : 0;
        if (n < room) room = static_cast<uint32_t>(n);
    }
    for (uint32_t k = 0; k < 4; ++k) {
        T3DSTATE_GS_SVB_INDEX x;
        x.IndexNumber = k, x.StreamedVertexBufferIndex = k ? 0 : s.so_first, x.MaximumIndex = k ? 0xffffffff : room;
        put_cmd(b, x);
    }
}

bool emit_tables(Batch& b, const DrawSetup& s, StageState st[3], uint32_t null_ss) {
    if (!stage_surfaces<Hw>(b, s, s.stage[0], s.vs->prog, null_ss, st[0]) ||
        !stage_surfaces<Hw>(b, s, s.stage[1], s.fs->prog, null_ss, st[1]) ||
        (s.gs && !stage_surfaces<Hw>(b, s, *s.gs_stage, s.gs->prog, null_ss, st[2])) || !stream_surfaces(b, s, st[2]))
        return false;
    T3DSTATE_BINDING_TABLE_POINTERS bt;
    bt.VSBindingTableChange = bt.GSBindingTableChange = bt.PSBindingTableChange = true;
    bt.PointertoVSBindingTable = st[0].bt, bt.PointertoPSBindingTable = st[1].bt, bt.PointertoGSBindingTable = st[2].bt;
    put_cmd(b, bt);
    T3DSTATE_SAMPLER_STATE_POINTERS sp;
    sp.VSSamplerStateChange = sp.GSSamplerStateChange = sp.PSSamplerStateChange = 1;
    sp.PointertoVSSamplerState = st[0].samplers, sp.PointertoPSSamplerState = st[1].samplers, sp.PointertoGSSamplerState = st[2].samplers;
    put_cmd(b, sp);
    return true;
}

void emit_geometry_stages(Device& d, Batch& b, const DrawSetup& s, const StageState st[3]) {
    const Render& r = *d.r3d;
    const eu::Program& vs = s.vs->prog;
    put_constants<T3DSTATE_CONSTANT_VS>(b, vs.push_regs, st[0].push);
    T3DSTATE_VS x;
    x.KernelStartPointer = s.vs->ksp, x.BindingTableEntryCount = st[0].nbt, x.SamplerCount = sampler_count(st[0].nsamp);
    x.DispatchGRFStartRegisterForURBData = vs.grf_start, x.VertexURBEntryReadLength = vs.urb_read_regs;
    x.Enable = x.StatisticsEnable = true, x.MaximumNumberofThreads = limits(d).vs_threads - 1;
    if (vs.scratch) x.PerThreadScratchSpace = scratch_code(r.scratch_thread[0]), x.ScratchSpaceBasePointer = r.scratch[0].gtt;
    put_cmd(b, x);
    PIPE_CONTROL pc; // the constants of the vertex shader take effect
    pc.DepthStallEnable = pc.InstructionCacheInvalidateEnable = pc.StateCacheInvalidationEnable = true;
    flush(b, pc);

    if (s.so.nbuf) emit_stream_index(b, s);
    put_constants<T3DSTATE_CONSTANT_GS>(b, s.gs ? s.gs->prog.push_regs : 0, st[2].push);
    T3DSTATE_GS g;
    g.DispatchGRFStartRegisterForURBData = 1, g.StatisticsEnable = true, g.RenderingEnabled = 1;
    if (s.gs) {
        const eu::Program& gs = s.gs->prog;
        g.Enable = g.VectorMaskEnable = g.SOStatisticsEnable = g.SVBIPayloadEnable = true;
        g.KernelStartPointer = s.gs->ksp, g.BindingTableEntryCount = st[2].nbt, g.SamplerCount = sampler_count(st[2].nsamp);
        g.DispatchGRFStartRegisterForURBData = gs.grf_start, g.VertexURBEntryReadLength = gs.urb_read_regs;
        g.MaximumNumberofThreads = limits(d).gs_threads - 1;
        if (gs.scratch) g.PerThreadScratchSpace = scratch_code(r.scratch_thread[2]), g.ScratchSpaceBasePointer = r.scratch[2].gtt;
    }
    put_cmd(b, g);
}

bool emit_raster(Batch& b, const DrawSetup& s, const eu::Program& last) {
    const eu::Program& fs = s.fs->prog;
    const bool last_pv = !(s.rs.flags & abi::kPipeRsFlatFirst), multisample = s.samples > 1 && (s.rs.flags & abi::kPipeRsMultisample);
    T3DSTATE_CLIP c;
    c.ClipEnable = c.GuardbandClipTestEnable = c.StatisticsEnable = true;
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
    f.NumberofSFOutputAttributes = static_cast<uint32_t>(fs.fs_inputs.size());
    const auto prim_id = [](uint32_t, SF_OUTPUT_ATTRIBUTE_DETAIL& a) {
        a.ComponentOverrideX = a.ComponentOverrideY = a.ComponentOverrideZ = a.ComponentOverrideW = true;
        a.ConstantSource = SF_OUTPUT_ATTRIBUTE_DETAIL::PRIM_ID;
    };
    if (!sbe_attributes(s, last, fs, f, f.Attribute, prim_id)) return false;
    f.ViewportTransformEnable = f.StatisticsEnable = true;
    f.FrontWinding = s.rs.flags & abi::kPipeRsFrontCcw ? T3DSTATE_SF::FRONTWINDING_CCW : T3DSTATE_SF::FRONTWINDING_CW;
    f.CullMode = cull_mode(s.rs.cull), f.ScissorRectangleEnable = true;
    f.FrontFaceFillMode = fill_mode(s.rs.poly_front), f.BackFaceFillMode = fill_mode(s.rs.poly_back);
    f.GlobalDepthOffsetEnableSolid = s.rs.flags & abi::kPipeRsOffsetFill;
    f.GlobalDepthOffsetEnableWireframe = s.rs.flags & abi::kPipeRsOffsetLine;
    f.GlobalDepthOffsetEnablePoint = s.rs.flags & abi::kPipeRsOffsetPoint;
    f.GlobalDepthOffsetConstant = s.rs.offset_units * 2.0f, f.GlobalDepthOffsetScale = s.rs.offset_factor;
    f.GlobalDepthOffsetClamp = s.rs.offset_clamp;
    if (multisample) f.MultisampleRasterizationMode = T3DSTATE_SF::MSRASTMODE_ON_PATTERN;
    const bool smooth = (s.rs.flags & abi::kPipeRsLineSmooth) && !multisample;
    f.AntialiasingEnable = smooth, f.AALineDistanceMode = T3DSTATE_SF::AALINEDISTANCE_TRUE;
    f.LineEndCapAntialiasingRegionWidth = smooth ? T3DSTATE_SF::_10pixels : T3DSTATE_SF::_05pixels;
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
    return true;
}

void emit_pixel(Device& d, Batch& b, const DrawSetup& s, const StageState& st) {
    const eu::Program& fs = s.fs->prog;
    const Render& r = *d.r3d;
    const bool a2c = s.ms.alpha_to_coverage;
    bool writable = false;
    for (uint32_t i = 0; i < s.nrt; ++i) writable |= s.blend[i].color_mask != 0;
    T3DSTATE_SAMPLE_MASK sm;
    sm.SampleMask = s.samples > 1 ? s.ms.mask & ((1u << s.samples) - 1) : 1;
    put_cmd(b, sm);
    put_constants<T3DSTATE_CONSTANT_PS>(b, fs.push_regs, st.push);

    T3DSTATE_WM x;
    x.StatisticsEnable = s.statistics;
    x.KernelStartPointer0 = s.fs->ksp, x.BindingTableEntryCount = st.nbt, x.SamplerCount = sampler_count(st.nsamp);
    x._8PixelDispatchEnable = true, x.DispatchGRFStartRegisterForConstantSetupData0 = fs.grf_start;
    if (fs.simd16) { // beside SIMD8 the 16 pixel kernel is number 2
        x._16PixelDispatchEnable = true, x.KernelStartPointer2 = s.fs->ksp + fs.simd16;
        x.DispatchGRFStartRegisterForConstantSetupData2 = fs.grf_start16;
    }
    if (fs.scratch) x.PerThreadScratchSpace = scratch_code(r.scratch_thread[1]), x.ScratchSpaceBasePointer = r.scratch[1].gtt;
    x.MaximumNumberofThreads = limits(d).wm_threads - 1;
    x.NumberofSFOutputAttributes = static_cast<uint32_t>(fs.fs_inputs.size());
    x.BarycentricInterpolationMode = fs.bary_mask;
    x.PointRasterizationRule = T3DSTATE_WM::RASTRULE_UPPER_RIGHT;
    x.LineAntialiasingRegionWidth = T3DSTATE_WM::_10pixels, x.LineEndCapAntialiasingRegionWidth = T3DSTATE_WM::_05pixels;
    x.LineStippleEnable = s.rs.flags & abi::kPipeRsLineStipple, x.PolygonStippleEnable = s.rs.flags & abi::kPipeRsPolyStipple;
    x.PixelShaderUsesSourceDepth = fs.src_depth, x.PixelShaderUsesSourceW = fs.src_w, x.PixelShaderComputedDepth = fs.writes_depth;
    x.PixelShaderKillsPixel = fs.kills || a2c;
    x.ThreadDispatchEnable = writable || fs.writes_depth || x.PixelShaderKillsPixel;
    x.DualSourceBlendEnable = fs.dual_source && s.nrt && s.blend[0].enable && s.blend[0].dual_source();
    if (s.samples > 1) {
        if (s.rs.flags & abi::kPipeRsMultisample) x.MultisampleRasterizationMode = T3DSTATE_WM::MSRASTMODE_ON_PATTERN;
        x.MultisampleDispatchMode = T3DSTATE_WM::MSDISPMODE_PERPIXEL;
    }
    put_cmd(b, x);
}

void put_vb(Batch& b, uint32_t slot, const HwVb& v) {
    VERTEX_BUFFER_STATE x;
    x.VertexBufferIndex = slot, x.BufferPitch = v.stride, x.NullVertexBuffer = !v.size;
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

bool draw(Device& d, Batch& b, const DrawSetup& s, bool next, const UrbRows& rows) {
    if (!s.vs || !s.fs || (s.so.nbuf && !s.gs) || s.vs->prog.vue_slots > 4 * rows.vs) return false;
    if (s.gs && s.gs->prog.gs_entry_rows > rows.gs) return false;
    const eu::Program& vs = s.vs->prog;
    StageState st[3]; // VS, PS, GS

    // binding tables first: their pointers are 64 KB offsets from the surface state base
    st[0].nbt = bt_entries(vs, false, 0), st[1].nbt = bt_entries(s.fs->prog, true, s.nrt);
    if (s.gs) st[2].nbt = s.so.ndecl ? eu::kBtStream + s.so.ndecl : bt_entries(s.gs->prog, false, 0);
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

    const HwSurf* zs = s.has_depth ? &s.depth : s.has_stencil ? &s.stencil : nullptr;
    if (!next) emit_base(b);
    before_flush(b);
    if (!next) emit_shared(b, limits(d), s, rows), emit_depth(b, zs);
    emit_viewports(b, s);
    if (!emit_blend(b, s, zs) || !gather_constants(b, s, st) || !emit_tables(b, s, st, null_ss)) return false;
    emit_geometry_stages(d, b, s, st);
    if (!emit_raster(b, s, s.gs ? s.gs->prog : vs)) return false;
    emit_pixel(d, b, s, st[1]);
    emit_vertex_fetch(b, s, vs);

    if (s.draw.indexed) {
        if (!s.ib_size) return false;
        T3DSTATE_INDEX_BUFFER ib;
        ib.IndexFormat = s.ib_bytes / 2, ib.CutIndexEnable = s.ib_restart;
        ib.BufferStartingAddress = s.ib_addr, ib.BufferEndingAddress = s.ib_addr + s.ib_size - 1;
        put_cmd(b, ib);
    }
    for (uint32_t k = 0; k < kCountKinds; ++k) store_count(b, k, s.count[k].begin);
    store_count(b, kCountWritten, s.so_count);
    T3DPRIMITIVE p;
    p.PrimitiveTopologyType = topology(s.draw.prim);
    p.VertexAccessType = s.draw.indexed ? T3DPRIMITIVE::RANDOM : T3DPRIMITIVE::SEQUENTIAL;
    p.VertexCountPerInstance = s.draw.count, p.StartVertexLocation = s.draw.first;
    p.InstanceCount = s.draw.instances, p.StartInstanceLocation = s.draw.base_instance;
    p.BaseVertexLocation = s.draw.indexed ? s.draw.base_vertex : 0;
    put_cmd(b, p);
    for (uint32_t k = 0; k < kCountKinds; ++k) store_count(b, k, s.count[k].end);
    if (s.so_count) store_count(b, kCountWritten, s.so_count + 8);
    return !b.oom;
}

// Written once the commands before it have finished and their targets are flushed
void timestamp(Batch& b, uint64_t addr) {
    before_flush(b);
    PIPE_CONTROL pc;
    pc.RenderTargetCacheFlushEnable = pc.DepthCacheFlushEnable = pc.CommandStreamerStallEnable = true;
    pc.PostSyncOperation = PIPE_CONTROL::WriteTimestamp;
    flush(b, pc, addr);
}

void threads(const Device& d, uint32_t n[3]) {
    const Limits& l = limits(d);
    n[0] = l.vs_threads, n[1] = l.wm_threads, n[2] = l.gs_threads;
}

} // namespace

constexpr StateGen kState60 = {draw, end_of_pipe, timestamp, threads};

} // namespace fb::gen6
