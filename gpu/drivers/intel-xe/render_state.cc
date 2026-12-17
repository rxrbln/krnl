// Intel Xe (DG1) 3D pipeline state: one complete Gen12 state set and 3DPRIMITIVE per batch
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Every batch programs the whole pipeline, in the order of Mesa iris_upload_dirty_render_state
// (src/gallium/drivers/iris/iris_state.c). Field values follow iris / anv / isl unless noted.

#include "render_cmd.h"
#include "regs.h"

namespace fb::xe {

namespace {

using namespace gx;

// DG1 (Mesa intel_device_info.c): 546 VS threads, 768 KB URB in 8 L3 banks, 32 KB push constants
constexpr uint32_t kVsThreads = 546, kPsThreadsPerPsd = 63, kGsThreads = 336, kUrbKb = 768, kL3Banks = 8, kPushKb = 32;
constexpr UrbLimits kUrb = {kUrbKb - 4 * kL3Banks, kPushKb, 64, 3576, 16, 1548};
constexpr uint32_t kEdgeVb = 30;       // vertex buffer slot of the polygon edge flags
constexpr uint32_t kConstVb = 31;       // vertex buffer slot of constant attributes and the SGVS element
static_assert(P::kMaxVertexBuffers <= kEdgeVb);
constexpr uint32_t kSlotBytes = 16;     // constant attribute bytes per location

} // namespace

void pipe_control(Batch& b, const PIPE_CONTROL& pc, uint32_t scratch) {
    if (uint32_t* p = put_cmd(b, pc); p && pc.PostSyncOperation) {
        p[2] = scratch, p[3] = 0;
        b.reloc_cmd(p + 2);
    }
}

// End-of-pipe synchronisation with a post-sync write, as iris_emit_end_of_pipe_sync.
void end_of_pipe(Batch& b, uint32_t scratch, bool depth) {
    PIPE_CONTROL pc;
    pc.RenderTargetCacheFlushEnable = true, pc.DCFlushEnable = true, pc.CommandStreamerStallEnable = true;
    pc.TileCacheFlushEnable = true; // batches of one request see each other's results
    pc.DepthCacheFlushEnable = depth, pc.DepthStallEnable = depth; // Wa_1409600907
    pc.PostSyncOperation = PIPE_CONTROL::WriteImmediateData;
    pipe_control(b, pc, scratch);
}

// iris_emit_end_of_pipe_sync around STATE_BASE_ADDRESS
void base_addresses(Batch& b, uint32_t scratch) {
    end_of_pipe(b, scratch, true);
    STATE_BASE_ADDRESS sba;
    sba.GeneralStateBaseAddressModifyEnable = sba.SurfaceStateBaseAddressModifyEnable = true;
    sba.DynamicStateBaseAddressModifyEnable = sba.IndirectObjectBaseAddressModifyEnable = true;
    sba.InstructionBaseAddressModifyEnable = true;
    sba.GeneralStateMOCS = sba.StatelessDataPortAccessMOCS = sba.SurfaceStateMOCS = sba.DynamicStateMOCS = kMocs;
    sba.IndirectObjectMOCS = sba.InstructionMOCS = sba.BindlessSurfaceStateMOCS = kMocs;
    sba.BindlessSamplerStateMOCS = kMocs;
    sba.InstructionBaseAddress = 0; // kernels are anywhere in the 4 GiB of the GGTT
    sba.GeneralStateBufferSizeModifyEnable = sba.DynamicStateBufferSizeModifyEnable = true;
    sba.IndirectObjectBufferSizeModifyEnable = sba.InstructionBuffersizeModifyEnable = true;
    sba.GeneralStateBufferSize = sba.DynamicStateBufferSize = 0xfffff;
    sba.IndirectObjectBufferSize = sba.InstructionBufferSize = 0xfffff;
    if (uint32_t* x = put_cmd(b, sba)) b.reloc_cmd(x + 4), b.reloc_cmd(x + 6); // chunk start
    PIPE_CONTROL inv;
    inv.CommandStreamerStallEnable = true, inv.TextureCacheInvalidationEnable = true;
    inv.ConstantCacheInvalidationEnable = true, inv.StateCacheInvalidationEnable = true;
    inv.VFCacheInvalidationEnable = true, inv.L3ReadOnlyCacheInvalidationEnable = true;
    inv.PostSyncOperation = PIPE_CONTROL::WriteImmediateData;
    pipe_control(b, inv, scratch);
}

namespace {

// Stores PS_DEPTH_COUNT; gen10+ needs a depth stall of its own first (iris_query.c write_value).
void depth_count(Batch& b, uint64_t addr) {
    PIPE_CONTROL pc;
    pc.DepthStallEnable = true;
    put_cmd(b, pc);
    pc.PostSyncOperation = PIPE_CONTROL::WritePSDepthCount, pc.Address = addr;
    put_cmd(b, pc);
}

// Stores a 64-bit counter of the command streamer once the work before it is done (iris_query.c write_value)
void store_counter(Batch& b, uint32_t reg, uint64_t addr) {
    PIPE_CONTROL pc;
    pc.CommandStreamerStallEnable = pc.StallAtPixelScoreboard = true;
    put_cmd(b, pc);
    for (uint32_t k = 0; k < 8; k += 4) {
        MI_STORE_REGISTER_MEM m;
        m.RegisterAddress = reg + k, m.MemoryAddress = addr + k;
        put_cmd(b, m);
    }
}

void store_count(Batch& b, uint32_t kind, uint64_t addr) {
    if (!addr) return;
    if (kind == kCountSamples) depth_count(b, addr);
    else store_counter(b, kind == kCountGenerated ? reg::kClInvocationCount : reg::kSoNumPrimsWritten0, addr);
}

} // namespace

void lri(Batch& b, uint32_t reg, uint32_t v) {
    MI_LOAD_REGISTER_IMM l;
    l.RegisterOffset = reg, l.DataDWord = v;
    put_cmd(b, l);
}

// RENDER_SURFACE_STATE (isl_genX(surf_fill_state) for the subset the driver uses).
void fill_rss(uint32_t* p, const HwSurf& h, bool rt) {
    RENDER_SURFACE_STATE r;
    r.SurfaceType = h.type;
    if (h.type == kSurftypeNull) {
        r.SurfaceFormat = 215; // R32_UINT (isl_null_fill_state)
        r.TileMode = RENDER_SURFACE_STATE::YMAJOR;
        r.Width = h.width - 1, r.Height = h.height - 1;
        r.Depth = r.RenderTargetViewExtent = h.depth - 1, r.SurfaceArray = h.depth > 1;
        r.pack(p);
        return;
    }
    r.SurfaceFormat = h.format;
    if (h.type == kSurftypeBuffer) { // elements of pitch bytes (isl_buffer_fill_state)
        const uint32_t n = h.width - 1;
        r.SurfaceVerticalAlignment = RENDER_SURFACE_STATE::VALIGN_4, r.SurfaceHorizontalAlignment = RENDER_SURFACE_STATE::HALIGN_4;
        r.Width = n & 0x7f, r.Height = (n >> 7) & 0x3fff, r.Depth = n >> 21;
        r.SurfacePitch = h.pitch - 1, r.MOCS = kMocs;
        r.ShaderChannelSelectRed = h.swizzle[0], r.ShaderChannelSelectGreen = h.swizzle[1];
        r.ShaderChannelSelectBlue = h.swizzle[2], r.ShaderChannelSelectAlpha = h.swizzle[3];
        r.SurfaceBaseAddress = h.addr;
        r.pack(p);
        return;
    }
    r.TileMode = h.tiled_y ? RENDER_SURFACE_STATE::YMAJOR : RENDER_SURFACE_STATE::LINEAR;
    r.SurfaceHorizontalAlignment = RENDER_SURFACE_STATE::HALIGN_4;
    r.SurfaceVerticalAlignment = RENDER_SURFACE_STATE::VALIGN_4;
    r.Width = h.width - 1, r.Height = h.height - 1;
    r.SurfacePitch = h.type == kSurftype1D ? 0 : h.pitch - 1; // ignored for 1D
    r.SurfaceQPitch = h.qpitch >> 2;
    r.NumberofMultisamples = static_cast<uint32_t>(__builtin_ctz(h.samples)); // MSFMT_MSS: a slice per sample
    if (h.interleaved) r.MultisampledSurfaceStorageFormat = RENDER_SURFACE_STATE::MSFMT_DEPTH_STENCIL;
    r.MOCS = kMocs;
    r.EnableUnormPathInColorPipe = !h.integer;
    r.CubeFaceEnablePositiveZ = r.CubeFaceEnableNegativeZ = r.CubeFaceEnablePositiveY = true;
    r.CubeFaceEnableNegativeY = r.CubeFaceEnablePositiveX = r.CubeFaceEnableNegativeX = true;
    r.MipTailStartLOD = 15;
    const uint32_t layers = h.type == kSurftypeCube ? h.depth : h.type == kSurftype3D ? 1 : h.depth;
    r.SurfaceArray = h.type != kSurftype3D && layers > 1; // Wa_1806565034
    if (rt) {
        r.MIPCountLOD = h.lod, r.MinimumArrayElement = h.layer;
        r.Depth = r.RenderTargetViewExtent = h.depth - 1;
    } else {
        r.MIPCountLOD = h.levels - 1, r.SurfaceMinLOD = h.min_lod, r.MinimumArrayElement = h.layer;
        r.Depth = h.type == kSurftypeCube ? h.depth / 6 - 1 : h.depth - 1;
    }
    r.ShaderChannelSelectRed = h.swizzle[0], r.ShaderChannelSelectGreen = h.swizzle[1];
    r.ShaderChannelSelectBlue = h.swizzle[2], r.ShaderChannelSelectAlpha = h.swizzle[3];
    r.SurfaceBaseAddress = h.addr;
    r.pack(p);
}

// RAW buffer surface for pulled constants (isl_buffer_fill_state with stride 1).
void fill_raw(uint32_t* p, uint64_t addr, uint32_t bytes) {
    RENDER_SURFACE_STATE r;
    const uint32_t a = (bytes + 3) & ~3u;
    const uint32_t n = a + (a - bytes) - 1;
    r.SurfaceType = RENDER_SURFACE_STATE::SURFTYPE_BUFFER;
    r.SurfaceFormat = 511; // RAW
    r.SurfaceVerticalAlignment = RENDER_SURFACE_STATE::VALIGN_4;
    r.SurfaceHorizontalAlignment = RENDER_SURFACE_STATE::HALIGN_4;
    r.Width = n & 0x7f, r.Height = (n >> 7) & 0x3fff, r.Depth = n >> 21;
    r.MOCS = kMocs;
    r.ShaderChannelSelectRed = 4, r.ShaderChannelSelectGreen = 5, r.ShaderChannelSelectBlue = 6;
    r.ShaderChannelSelectAlpha = 7;
    r.SurfaceBaseAddress = addr;
    r.pack(p);
}

uint32_t border_color(Batch& b, const P::Sampler& s, const HwSurf&) {
    SAMPLER_BORDER_COLOR_STATE bc;
    bc.BorderColorFloatRed = s.border[0], bc.BorderColorFloatGreen = s.border[1];
    bc.BorderColorFloatBlue = s.border[2], bc.BorderColorFloatAlpha = s.border[3];
    return b.state_of(bc, 64);
}

void fill_sampler(uint32_t* p, const P::Sampler& s, const HwSurf& t, uint32_t border_off) {
    auto x = sampler_state<SAMPLER_STATE>(s, t, border_off);
    x.LODPreClampMode = SAMPLER_STATE::CLAMP_MODE_OGL;
    x.pack(p);
}

namespace {

// Sample locations (intel_sample_positions.h has the same ones)
T3DSTATE_SAMPLE_PATTERN sample_pattern() {
    T3DSTATE_SAMPLE_PATTERN p;
    p._1xSample0XOffset = p._1xSample0YOffset = 0.5f;
#define XE_SAMPLE(n, s) p._##n##xSample##s##XOffset = P::sample_positions(n)[s][0], p._##n##xSample##s##YOffset = P::sample_positions(n)[s][1]
    XE_SAMPLE(2, 0), XE_SAMPLE(2, 1);
    XE_SAMPLE(4, 0), XE_SAMPLE(4, 1), XE_SAMPLE(4, 2), XE_SAMPLE(4, 3);
    XE_SAMPLE(8, 0), XE_SAMPLE(8, 1), XE_SAMPLE(8, 2), XE_SAMPLE(8, 3);
    XE_SAMPLE(8, 4), XE_SAMPLE(8, 5), XE_SAMPLE(8, 6), XE_SAMPLE(8, 7);
    XE_SAMPLE(16, 0), XE_SAMPLE(16, 1), XE_SAMPLE(16, 2), XE_SAMPLE(16, 3);
    XE_SAMPLE(16, 4), XE_SAMPLE(16, 5), XE_SAMPLE(16, 6), XE_SAMPLE(16, 7);
    XE_SAMPLE(16, 8), XE_SAMPLE(16, 9), XE_SAMPLE(16, 10), XE_SAMPLE(16, 11);
    XE_SAMPLE(16, 12), XE_SAMPLE(16, 13), XE_SAMPLE(16, 14), XE_SAMPLE(16, 15);
#undef XE_SAMPLE
    return p;
}

} // namespace

uint32_t scratch_code(uint32_t bytes) { return static_cast<uint32_t>(__builtin_ctz(bytes)) - 10; } // 1 KiB << code

namespace {

uint32_t cull_mode(abi::PipeCull c) {
    switch (c) {
    case abi::PipeCull::kNone: return T3DSTATE_RASTER::CULLMODE_NONE;
    case abi::PipeCull::kFront: return T3DSTATE_RASTER::CULLMODE_FRONT;
    case abi::PipeCull::kBack: return T3DSTATE_RASTER::CULLMODE_BACK;
    case abi::PipeCull::kFrontAndBack: return T3DSTATE_RASTER::CULLMODE_BOTH;
    }
    return T3DSTATE_RASTER::CULLMODE_NONE;
}

} // namespace

// UNVERIFIED: visibility to the push constant fetch after the CS-stall / constant-invalidate PIPE_CONTROL
void copy_dword(Batch& b, uint32_t to, uint64_t from) {
    MI_COPY_MEM_MEM m;
    m.DestinationMemoryAddress = to, m.SourceMemoryAddress = from;
    if (uint32_t* x = put_cmd(b, m)) b.reloc_cmd(x + 1);
}

namespace {

// Stream output stage
bool emit_streamout(Batch& b, const DrawSetup& s, const eu::Program& vs) {
    const P::StreamOut& so = s.so;
    if (!so.nbuf) {
        T3DSTATE_STREAMOUT off;
        off.RenderingDisable = (s.rs.flags & abi::kPipeRsDiscard) && !s.count[kCountGenerated].end;
        put_cmd(b, off);
        return !b.oom;
    }
    for (uint32_t i = 0; i < abi::kPipeMaxStreamBuffers; ++i) {
        T3DSTATE_SO_BUFFER x;
        x._3DCommandOpcode = 0, x._3DCommandSubOpcode = 0x60 + i; // 3DSTATE_SO_BUFFER_INDEX_0.. of gen12
        if (i < so.nbuf && so.buf[i].mem.size) {
            x.SOBufferEnable = true, x.MOCS = kMocs;
            x.SurfaceBaseAddress = s.so_addr[i], x.SurfaceSize = static_cast<uint32_t>(so.buf[i].mem.size / 4 - 1);
            // all ones: go on from the position the hardware stored
            x.StreamOffsetWriteEnable = true, x.StreamOffset = so.append ? 0xffffffffu : 0;
            x.StreamOutputBufferOffsetAddressEnable = true, x.StreamOutputBufferOffsetAddress = s.so_offset[i];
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
    PIPE_CONTROL pc; // required after the list on gen11+
    pc.CommandStreamerStallEnable = true, pc.StallAtPixelScoreboard = true;
    put_cmd(b, pc);
    T3DSTATE_STREAMOUT x;
    x.SOFunctionEnable = x.SOStatisticsEnable = true;
    // Without rendering nothing reaches the clipper, whose counter the primitive query reads; it discards then
    x.RenderingDisable = (s.rs.flags & abi::kPipeRsDiscard) && !s.count[kCountGenerated].end;
    x.ReorderMode = s.rs.flags & abi::kPipeRsFlatFirst ? T3DSTATE_STREAMOUT::LEADING : T3DSTATE_STREAMOUT::TRAILING;
    x.Stream0VertexReadLength = (vs.vue_slots + 1) / 2 - 1;
    x.Buffer0SurfacePitch = so.buf[0].stride, x.Buffer1SurfacePitch = so.nbuf > 1 ? so.buf[1].stride : 0;
    x.Buffer2SurfacePitch = so.nbuf > 2 ? so.buf[2].stride : 0, x.Buffer3SurfacePitch = so.nbuf > 3 ? so.buf[3].stride : 0;
    put_cmd(b, x);
    return !b.oom;
}

bool emit_sbe(Batch& b, const DrawSetup& s, const eu::Program& vs, const eu::Program& fs) {
    T3DSTATE_SBE sbe;
    T3DSTATE_SBE_SWIZ sw;
    uint32_t nattr = static_cast<uint32_t>(fs.fs_inputs.size());
    // gfx9_ps_header_only_workaround: one attribute without inputs and push constants
    if (!nattr && !fs.push_regs) {
        nattr = 1;
        sw.Attribute[0].ComponentOverrideX = sw.Attribute[0].ComponentOverrideY = true;
        sw.Attribute[0].ComponentOverrideZ = sw.Attribute[0].ComponentOverrideW = true;
        sw.Attribute[0].ConstantSource = SF_OUTPUT_ATTRIBUTE_DETAIL::CONST_0000;
    }
    const auto prim_id = [&](uint32_t k, SF_OUTPUT_ATTRIBUTE_DETAIL&) {
        sbe.PrimitiveIDOverrideAttributeSelect = k;
        sbe.PrimitiveIDOverrideComponentX = sbe.PrimitiveIDOverrideComponentY = true;
        sbe.PrimitiveIDOverrideComponentZ = sbe.PrimitiveIDOverrideComponentW = true;
    };
    if (!sbe_attributes<SF_OUTPUT_ATTRIBUTE_DETAIL>(s, vs, fs, sbe, sw.Attribute, prim_id)) return false;
    sbe.NumberofSFOutputAttributes = nattr;
    sbe.ForceVertexURBEntryReadOffset = sbe.ForceVertexURBEntryReadLength = true;
    for (uint32_t& f : sbe.AttributeActiveComponentFormat) f = T3DSTATE_SBE::ACTIVE_COMPONENT_XYZW;
    put_cmd(b, sbe);
    put_cmd(b, sw);
    return true;
}

void emit_vertex_fetch(Batch& b, const DrawSetup& s, const eu::Program& vs) {
    // constant attribute values and the SGVS element source
    uint32_t* q = nullptr;
    const uint32_t cvb = b.alloc(P::kMaxAttribs * kSlotBytes, 64, &q);
    if (!q) return;
    for (uint32_t l = 0; l < P::kMaxAttribs; ++l)
        for (uint32_t c = 0; c < 4; ++c) b.state[cvb / 4 + 4 * l + c] = s.elem_const[l][c];

    const uint32_t nattr = static_cast<uint32_t>(vs.vs_attrs.size());
    const bool sgvs = vs.vertex_id || vs.instance_id;
    uint32_t nel = nattr + (sgvs ? 1 : 0);
    const bool dummy = nel == 0;
    if (dummy) nel = 1;
    if (s.edge_flags) ++nel;

    // vertex buffers referenced by the elements
    uint32_t used = 0;
    for (const eu::VsAttr& a : vs.vs_attrs)
        if (a.index < P::kMaxAttribs && s.elem_valid[a.index]) used |= 1u << s.elem[a.index].vb;
    const uint32_t nvb = static_cast<uint32_t>(__builtin_popcount(used)) + 1 + (s.edge_flags ? 1 : 0);
    T3DSTATE_VERTEX_BUFFERS vbs;
    vbs.DWordLength = 4 * nvb + 1 - T3DSTATE_VERTEX_BUFFERS::kBias;
    put_cmd(b, vbs);
    for (uint32_t i = 0; i < P::kMaxVertexBuffers; ++i) {
        if (!(used >> i & 1)) continue;
        VERTEX_BUFFER_STATE v;
        v.VertexBufferIndex = i, v.AddressModifyEnable = true, v.MOCS = kMocs, v.L3BypassDisable = true;
        v.BufferPitch = s.vb[i].stride, v.BufferStartingAddress = s.vb[i].addr, v.BufferSize = s.vb[i].size;
        v.NullVertexBuffer = !s.vb[i].size;
        if (uint32_t* x = put_cmd(b, v); x && s.vb[i].local) b.reloc_cmd(x + 1);
    }
    if (s.edge_flags) {
        VERTEX_BUFFER_STATE v;
        v.VertexBufferIndex = kEdgeVb, v.AddressModifyEnable = true, v.MOCS = kMocs, v.L3BypassDisable = true;
        v.BufferPitch = s.edge.stride, v.BufferStartingAddress = s.edge.addr, v.BufferSize = s.edge.size;
        put_cmd(b, v);
    }
    VERTEX_BUFFER_STATE cv;
    cv.VertexBufferIndex = kConstVb, cv.AddressModifyEnable = true, cv.MOCS = kMocs, cv.L3BypassDisable = true;
    cv.BufferPitch = 0, cv.BufferStartingAddress = cvb, cv.BufferSize = P::kMaxAttribs * kSlotBytes;
    if (uint32_t* x = put_cmd(b, cv)) b.reloc_cmd(x + 1);

    T3DSTATE_VERTEX_ELEMENTS ves;
    ves.DWordLength = 2 * nel + 1 - T3DSTATE_VERTEX_ELEMENTS::kBias;
    put_cmd(b, ves);
    constexpr uint32_t kSrc = 1, k0 = 2, k1f = 3, k1i = 4;
    for (uint32_t i = 0; i < nattr; ++i) {
        const uint32_t l = vs.vs_attrs[i].index;
        VERTEX_ELEMENT_STATE e;
        e.Valid = true;
        if (l < P::kMaxAttribs && s.elem_valid[l]) {
            const HwElem& h = s.elem[l];
            e.VertexBufferIndex = h.vb, e.SourceElementOffset = h.offset, e.SourceElementFormat = h.format;
            uint32_t cc[4];
            for (uint32_t c = 0; c < 4; ++c) cc[c] = c < h.comps ? kSrc : c == 3 ? (h.integer ? k1i : k1f) : k0;
            e.Component0Control = cc[0], e.Component1Control = cc[1], e.Component2Control = cc[2];
            e.Component3Control = cc[3];
        } else {
            e.VertexBufferIndex = kConstVb, e.SourceElementOffset = (l < P::kMaxAttribs ? l : 0) * kSlotBytes;
            e.SourceElementFormat = 2; // R32G32B32A32_UINT: raw bits
            e.Component0Control = e.Component1Control = e.Component2Control = e.Component3Control = kSrc;
        }
        put_cmd(b, e);
    }
    if (sgvs || dummy) {
        VERTEX_ELEMENT_STATE e;
        e.Valid = true, e.VertexBufferIndex = kConstVb;
        e.SourceElementFormat = dummy ? 0 : 135; // R32G32B32A32_FLOAT / R32G32_UINT, nothing is read
        e.Component0Control = e.Component1Control = e.Component2Control = k0;
        e.Component3Control = dummy ? k1f : k0;
        put_cmd(b, e);
    }
    if (s.edge_flags) { // has to be the last element
        VERTEX_ELEMENT_STATE e;
        e.Valid = true, e.EdgeFlagEnable = true, e.VertexBufferIndex = kEdgeVb, e.SourceElementFormat = 323; // R8_UINT
        e.Component0Control = kSrc, e.Component1Control = e.Component2Control = e.Component3Control = k0;
        put_cmd(b, e);
    }
    for (uint32_t i = 0; i < nel; ++i) {
        T3DSTATE_VF_INSTANCING vi;
        vi.VertexElementIndex = i;
        if (i < nattr) {
            const uint32_t l = vs.vs_attrs[i].index;
            if (l < P::kMaxAttribs && s.elem_valid[l] && s.vb[s.elem[l].vb].divisor) {
                vi.InstancingEnable = true, vi.InstanceDataStepRate = s.vb[s.elem[l].vb].divisor;
            }
        }
        put_cmd(b, vi);
    }
    T3DSTATE_VF_SGVS sg;
    if (sgvs) {
        sg.VertexIDEnable = vs.vertex_id, sg.VertexIDComponentNumber = T3DSTATE_VF_SGVS::COMP_2;
        sg.VertexIDElementOffset = nattr;
        sg.InstanceIDEnable = vs.instance_id, sg.InstanceIDComponentNumber = T3DSTATE_VF_SGVS::COMP_3;
        sg.InstanceIDElementOffset = nattr;
    }
    put_cmd(b, sg);
}

} // namespace

// No pixel hashing table: with all six dual subslices active (mask 0x3f) the three pixel pipes are balanced.
// UNVERIFIED (not applied, unclear for DG1 from i915 / Mesa): the binding table pool in a fresh context,
// Wa_16011448509 and the gen12 A0 buffer workaround.

// Grows a stage's scratch memory to what a program needs; runs before its batch is built. The hardware indexes it by thread
// ID: max_vs_threads, 128 per PSD for 8 subslices, 128 per dual subslice for compute (intel_device_info.c).
bool scratch_grow(Device& d, ScratchStage k, uint32_t need) {
    constexpr uint32_t kIds[kScratchStages] = {kVsThreads, 128 * 8, kGsThreads, 128 * 6};
    Render& r = *d.r3d;
    if (need <= r.scratch_thread[k]) return true;
    uint32_t bytes = 1024;
    while (bytes < need) bytes *= 2;
    if (r.scratch[k]) {
        if (!gpu_idle(d)) return false;
        lmem_free(d, r.scratch[k]);
        r.scratch_thread[k] = 0;
    }
    r.scratch[k] = driver_alloc(d, uint64_t{bytes} * kIds[k]);
    if (!r.scratch[k]) return false;
    r.scratch_thread[k] = bytes;
    return true;
}

bool scratch_ready(Device& d, const DrawSetup& s) {
    return scratch_grow(d, kScratchVs, s.vs->prog.scratch) && scratch_grow(d, kScratchFs, s.fs->prog.scratch) &&
           (!s.gs || scratch_grow(d, kScratchGs, s.gs->prog.scratch));
}

bool emit_draw(Device& d, Batch& b, const DrawSetup& s, bool next, const UrbRows& rows) {
    Render& r = *d.r3d;
    if (!s.vs || !s.fs || (s.gs && (!s.gs_stage || s.gs->prog.gs_entry_rows > rows.gs)) ||
        s.vs->prog.vue_slots > 4 * rows.vs)
        return false;
    const eu::Program& vs = s.vs->prog;
    const eu::Program& fs = s.fs->prog;
    const eu::Program* gs = s.gs ? &s.gs->prog : nullptr;
    const eu::Program& last = gs ? *gs : vs; // feeds stream output, the clipper and the fragment shader
    const UrbSplit urb = urb_split(kUrb, rows);
    StageState st[3]; // VS, PS, GS

    // binding tables first: their pointers are 64 KB offsets from the surface state base
    st[0].nbt = bt_entries(vs, false, 0), st[1].nbt = bt_entries(fs, true, s.nrt);
    if (gs) st[2].nbt = bt_entries(*gs, false, 0);
    for (StageState& x : st) {
        uint32_t* q = nullptr;
        x.bt = b.alloc((x.nbt ? x.nbt : 1) * 4, 32, &q);
        if (!q) return false;
    }
    uint32_t scratch = 0;
    if (!next) {
        uint32_t* q = nullptr;
        scratch = b.alloc(16, 16, &q);
    }
    HwSurf null_surf;
    null_surf.type = kSurftypeNull;
    null_surf.width = s.fb_width, null_surf.height = s.fb_height, null_surf.depth = s.layers;
    uint32_t* nq = nullptr;
    const uint32_t null_ss = b.alloc(64, 64, &nq);
    if (!nq) return false;
    fill_rss(nq, null_surf, true);

    if (!next) {
        // pipeline flush, then state base addresses (iris_emit_end_of_pipe_sync around STATE_BASE_ADDRESS)
        base_addresses(b, scratch);

        // context-level state, re-emitted per batch (iris_init_render_context)
        T3DSTATE_DRAWING_RECTANGLE dr;
        dr.ClippedDrawingRectangleXMax = s.fb_width - 1, dr.ClippedDrawingRectangleYMax = s.fb_height - 1;
        put_cmd(b, dr);
        put_cmd(b, sample_pattern());
        put_cmd(b, T3DSTATE_AA_LINE_PARAMETERS{});
        put_cmd(b, T3DSTATE_WM_CHROMAKEY{});
        put_cmd(b, T3DSTATE_WM_HZ_OP{});
        put_cmd(b, T3DSTATE_POLY_STIPPLE_OFFSET{});
        // push constant split of iris_init_render_context: VS 0/6, HS 6/6, DS 12/6, GS 18/6, PS 24/8 KB
        {
            T3DSTATE_PUSH_CONSTANT_ALLOC_VS a0;
            a0.ConstantBufferOffset = 0, a0.ConstantBufferSize = 6;
            put_cmd(b, a0);
            T3DSTATE_PUSH_CONSTANT_ALLOC_HS a1;
            a1.ConstantBufferOffset = 6, a1.ConstantBufferSize = 6;
            put_cmd(b, a1);
            T3DSTATE_PUSH_CONSTANT_ALLOC_DS a2;
            a2.ConstantBufferOffset = 12, a2.ConstantBufferSize = 6;
            put_cmd(b, a2);
            T3DSTATE_PUSH_CONSTANT_ALLOC_GS a3;
            a3.ConstantBufferOffset = 18, a3.ConstantBufferSize = 6;
            put_cmd(b, a3);
            T3DSTATE_PUSH_CONSTANT_ALLOC_PS a4;
            a4.ConstantBufferOffset = 24, a4.ConstantBufferSize = 8;
            put_cmd(b, a4);
        }
    }

    // viewports and depth ranges
    const bool halfz = s.rs.flags & abi::kPipeRsClipHalfZ, clamp = s.rs.flags & abi::kPipeRsDepthClamp;
    auto sf_clip = [&](uint32_t i) {
        const P::Viewport& v = s.view[i].vp;
        auto vp = sf_viewport<SF_CLIP_VIEWPORT>(s, v);
        const float fw = static_cast<float>(s.fb_width), fh = static_cast<float>(s.fb_height);
        const float vx0 = minf(v.x, v.x + v.w), vx1 = maxf(v.x, v.x + v.w);
        const float vy0 = minf(v.y, v.y + v.h), vy1 = maxf(v.y, v.y + v.h);
        vp.XMinViewPort = clampf(vx0, 0, fw - 1), vp.XMaxViewPort = clampf(vx1, 0, fw) - 1;
        vp.YMinViewPort = clampf(vy0, 0, fh - 1), vp.YMaxViewPort = clampf(vy1, 0, fh) - 1;
        return vp;
    };
    T3DSTATE_VIEWPORT_STATE_POINTERS_SF_CLIP vpp;
    vpp.SFClipViewportPointer = b.states_of(s.views, 64, sf_clip);
    T3DSTATE_VIEWPORT_STATE_POINTERS_CC ccp;
    ccp.CCViewportPointer = b.states_of(s.views, 32, [&](uint32_t i) {
        const P::Viewport& v = s.view[i].vp;
        CC_VIEWPORT ccv;
        ccv.MinimumDepth = clamp ? minf(v.znear, v.zfar) : 0.0f;
        ccv.MaximumDepth = clamp ? maxf(v.znear, v.zfar) : 1.0f;
        return ccv;
    });
    put_cmd(b, ccp);
    put_cmd(b, vpp);

    if (!next) {
        T3DSTATE_URB_VS u;
        u.VSNumberofURBEntries = urb.vs, u.VSURBEntryAllocationSize = rows.vs - 1;
        u.VSURBStartingAddress = urb.vs_start;
        put_cmd(b, u);
        T3DSTATE_URB_HS h; // disabled stages start in the valid range too
        h.HSURBStartingAddress = urb.vs_start;
        put_cmd(b, h);
        T3DSTATE_URB_DS ds;
        ds.DSURBStartingAddress = urb.vs_start;
        put_cmd(b, ds);
        T3DSTATE_URB_GS g;
        g.GSNumberofURBEntries = urb.gs, g.GSURBEntryAllocationSize = rows.gs ? rows.gs - 1 : 0;
        g.GSURBStartingAddress = urb.gs_start;
        put_cmd(b, g);
    }

    const bool multisample = s.samples > 1 && (s.rs.flags & abi::kPipeRsMultisample);
    const bool a2c = s.ms.alpha_to_coverage, to_one = s.ms.alpha_to_one;
    // blend state
    {
        const uint32_t n = s.nrt ? s.nrt : 1;
        BLEND_STATE h;
        bool indep = false;
        for (uint32_t i = 0; i < s.nrt; ++i) indep |= indep_alpha(s.blend[i]);
        h.IndependentAlphaBlendEnable = indep;
        h.AlphaToCoverageEnable = a2c, h.AlphaToOneEnable = to_one;
        uint32_t* q = nullptr;
        const uint32_t off = b.alloc(4 + 8 * n, 64, &q);
        if (!q) return false;
        h.pack(&b.state[off / 4]);
        for (uint32_t i = 0; i < n; ++i) {
            BLEND_STATE_ENTRY e;
            if (i < s.nrt) {
                blend_entry(e, s.blend[i], s.rt[i].integer, s.rt_alpha_one[i], to_one);
            } else {
                e.WriteDisableRed = e.WriteDisableGreen = e.WriteDisableBlue = e.WriteDisableAlpha = true;
            }
            e.pack(&b.state[off / 4 + 1 + 2 * i]);
        }
        T3DSTATE_BLEND_STATE_POINTERS bp;
        bp.BlendStatePointer = off, bp.BlendStatePointerValid = true;
        put_cmd(b, bp);
        COLOR_CALC_STATE cc;
        cc.BlendConstantColorRed = s.blend_color[0], cc.BlendConstantColorGreen = s.blend_color[1];
        cc.BlendConstantColorBlue = s.blend_color[2], cc.BlendConstantColorAlpha = s.blend_color[3];
        T3DSTATE_CC_STATE_POINTERS cp;
        cp.ColorCalcStatePointer = b.state_of(cc, 64), cp.ColorCalcStatePointerValid = true;
        put_cmd(b, cp);
    }

    // constants: all five stages per batch (gen12 push constant workaround), data in buffer slot 3
    {
        const uint32_t base = s.draw.indexed ? static_cast<uint32_t>(s.draw.base_vertex) : s.draw.first;
        const uint32_t vdrv[4] = {base, 0, 0, 0};
        const P::CoordRows fc = P::coord_rows(s.rs.flags, s.rs.coord_row, s.fb_height);
        const uint32_t fdrv[4] = {fbits(fc.scale), fbits(fc.offset), 0, 0};
        bool copied = false;
        if (!push_constants(b, vs, s.stage[0].cb, vdrv, st[0].push, copied, copy_dword) ||
            !push_constants(b, fs, s.stage[1].cb, fdrv, st[1].push, copied, copy_dword) ||
            (gs && !push_constants(b, *gs, s.gs_stage->cb, fdrv, st[2].push, copied, copy_dword)))
            return false;
        if (copied) {
            // the copies above must land before the constant fetch
            PIPE_CONTROL pc;
            pc.CommandStreamerStallEnable = true, pc.ConstantCacheInvalidationEnable = true;
            put_cmd(b, pc);
        }
        T3DSTATE_CONSTANT_VS cv;
        cv.MOCS = kMocs;
        cv.ConstantBody.ReadLength[3] = vs.push_regs, cv.ConstantBody.Buffer[3] = vs.push_regs ? st[0].push : 0;
        if (uint32_t* x = put_cmd(b, cv); x && vs.push_regs) b.reloc_cmd(x + 9);
        put_cmd(b, T3DSTATE_CONSTANT_HS{});
        put_cmd(b, T3DSTATE_CONSTANT_DS{});
        T3DSTATE_CONSTANT_GS cg;
        const uint32_t gs_push = gs ? gs->push_regs : 0;
        if (gs_push) cg.MOCS = kMocs, cg.ConstantBody.ReadLength[3] = gs_push, cg.ConstantBody.Buffer[3] = st[2].push;
        if (uint32_t* x = put_cmd(b, cg); x && gs_push) b.reloc_cmd(x + 9);
        T3DSTATE_CONSTANT_PS cp;
        cp.MOCS = kMocs;
        cp.ConstantBody.ReadLength[3] = fs.push_regs, cp.ConstantBody.Buffer[3] = fs.push_regs ? st[1].push : 0;
        if (uint32_t* x = put_cmd(b, cp); x && fs.push_regs) b.reloc_cmd(x + 9);
    }

    // surfaces, binding tables, samplers
    if (!stage_surfaces<Hw>(b, s, s.stage[0], vs, null_ss, st[0]) || !stage_surfaces<Hw>(b, s, s.stage[1], fs, null_ss, st[1])) return false;
    if (gs && !stage_surfaces<Hw>(b, s, *s.gs_stage, *gs, null_ss, st[2])) return false;
    {
        T3DSTATE_BINDING_TABLE_POINTERS_VS bv;
        bv.PointertoVSBindingTable = st[0].bt;
        put_cmd(b, bv);
        if (gs) {
            T3DSTATE_BINDING_TABLE_POINTERS_GS bg;
            bg.PointertoGSBindingTable = st[2].bt;
            put_cmd(b, bg);
        }
        T3DSTATE_BINDING_TABLE_POINTERS_PS bp;
        bp.PointertoPSBindingTable = st[1].bt;
        put_cmd(b, bp);
        if (!next) {
            PIPE_CONTROL rtc; // render target binding changes (iris, I:5893)
            rtc.RenderTargetCacheFlushEnable = true, rtc.StallAtPixelScoreboard = true;
            put_cmd(b, rtc);
        }
        if (st[0].nsamp) {
            T3DSTATE_SAMPLER_STATE_POINTERS_VS sv;
            sv.PointertoVSSamplerState = st[0].samplers;
            put_cmd(b, sv);
        }
        if (st[2].nsamp) {
            T3DSTATE_SAMPLER_STATE_POINTERS_GS sg;
            sg.PointertoGSSamplerState = st[2].samplers;
            put_cmd(b, sg);
        }
        if (st[1].nsamp) {
            T3DSTATE_SAMPLER_STATE_POINTERS_PS sps;
            sps.PointertoPSSamplerState = st[1].samplers;
            put_cmd(b, sps);
        }
    }
    if (!next) {
        T3DSTATE_MULTISAMPLE ms;
        ms.PixelLocation = T3DSTATE_MULTISAMPLE::CENTER;
        ms.NumberofMultisamples = static_cast<uint32_t>(__builtin_ctz(s.samples));
        put_cmd(b, ms);
    }
    T3DSTATE_SAMPLE_MASK sm;
    sm.SampleMask = s.ms.mask & ((1u << s.samples) - 1);
    put_cmd(b, sm);

    // shader stages
    const bool last_pv = !(s.rs.flags & abi::kPipeRsFlatFirst);
    const uint32_t clip_mask = s.rs.clip_mask & last.clip_mask;
    {
        T3DSTATE_VS x;
        x.KernelStartPointer = s.vs->ksp;
        x.BindingTableEntryCount = st[0].nbt, x.SamplerCount = sampler_count(st[0].nsamp);
        x.DispatchGRFStartRegisterForURBData = vs.grf_start;
        x.VertexURBEntryReadLength = vs.urb_read_regs, x.VertexURBEntryReadOffset = 0;
        x.Enable = x.SIMD8DispatchEnable = x.StatisticsEnable = true;
        x.MaximumNumberofThreads = kVsThreads - 1;
        if (vs.scratch) {
            x.PerThreadScratchSpace = scratch_code(r.scratch_thread[0]);
            x.ScratchSpaceBasePointer = r.scratch[0].gtt;
        }
        if (!gs) x.UserClipDistanceClipTestEnableBitmask = clip_mask, x.UserClipDistanceCullTestEnableBitmask = vs.cull_mask;
        put_cmd(b, x);
        put_cmd(b, T3DSTATE_HS{});
        put_cmd(b, T3DSTATE_TE{});
        put_cmd(b, T3DSTATE_DS{});
        T3DSTATE_GS g;
        if (gs) {
            g.KernelStartPointer = s.gs->ksp;
            g.BindingTableEntryCount = st[2].nbt, g.SamplerCount = sampler_count(st[2].nsamp);
            g.Enable = g.StatisticsEnable = g.IncludeVertexHandles = true, g.IncludePrimitiveID = gs->gs_prim_id;
            g.DispatchMode = T3DSTATE_GS::DISPATCH_MODE_SIMD8, g.MaximumNumberofThreads = kGsThreads - 1;
            g.DispatchGRFStartRegisterForURBData = gs->grf_start & 15, g.DispatchGRFStartRegisterForURBData54 = gs->grf_start >> 4;
            g.ExpectedVertexCount = S::gs_prim_vertices(s.gs_in), g.InstanceControl = gs->gs_invocations - 1;
            g.OutputTopology = s.gs_out == S::GsPrim::kPoints ? 1 : s.gs_out == S::GsPrim::kLines ? 3 : 5; // list or strips
            g.OutputVertexSize = (gs->vue_slots + 1) / 2 * 2 - 1;
            g.ControlDataFormat = s.gs_out == S::GsPrim::kPoints ? T3DSTATE_GS::SID : T3DSTATE_GS::CUT;
            g.ControlDataHeaderSize = gs->gs_ctl_hwords;
            g.StaticOutput = gs->gs_fixed, g.StaticOutputVertexCount = gs->gs_fixed ? gs->gs_vertices : 0;
            g.ReorderMode = last_pv ? T3DSTATE_GS::TRAILING : T3DSTATE_GS::LEADING;
            const uint32_t out = (gs->vue_slots + 1) / 2 - 1;
            g.VertexURBEntryOutputReadOffset = 1, g.VertexURBEntryOutputLength = out ? out : 1;
            g.UserClipDistanceClipTestEnableBitmask = clip_mask, g.UserClipDistanceCullTestEnableBitmask = gs->cull_mask;
            if (gs->scratch) {
                g.PerThreadScratchSpace = scratch_code(r.scratch_thread[2]);
                g.ScratchSpaceBasePointer = r.scratch[2].gtt;
            }
        }
        put_cmd(b, g);
        if (!emit_streamout(b, s, last)) return false;
    }
    {
        T3DSTATE_CLIP c;
        c.ClipEnable = c.EarlyCullEnable = c.GuardbandClipTestEnable = c.StatisticsEnable = true;
        c.APIMode = halfz ? T3DSTATE_CLIP::APIMODE_D3D : T3DSTATE_CLIP::APIMODE_OGL;
        c.ViewportXYClipTestEnable = !points_or_lines(s);
        c.MinimumPointWidth = kMinPointSize, c.MaximumPointWidth = 255.875f;
        c.UserClipDistanceClipTestEnableBitmask = clip_mask, c.ForceUserClipDistanceClipTestEnableBitmask = true;
        c.UserClipDistanceCullTestEnableBitmask = last.cull_mask, c.ForceUserClipDistanceCullTestEnableBitmask = true;
        c.NonPerspectiveBarycentricEnable = (fs.bary_mask & kBaryNonPersp) != 0;
        c.ForceZeroRTAIndexEnable = s.layers == 1 || !last.layer;
        c.MaximumVPIndex = last.viewport ? s.views - 1 : 0; // indices above it read as 0
        if (s.rs.flags & abi::kPipeRsDiscard) c.ClipMode = T3DSTATE_CLIP::CLIPMODE_REJECT_ALL;
        c.TriangleStripListProvokingVertexSelect = last_pv ? 2 : 0;
        c.TriangleFanProvokingVertexSelect = last_pv ? 2 : 1;
        c.LineStripListProvokingVertexSelect = last_pv ? 1 : 0;
        put_cmd(b, c);
    }
    {
        T3DSTATE_RASTER rr;
        rr.FrontWinding = s.rs.flags & abi::kPipeRsFrontCcw ? T3DSTATE_RASTER::CounterClockwise : T3DSTATE_RASTER::Clockwise;
        rr.CullMode = cull_mode(s.rs.cull);
        rr.FrontFaceFillMode = fill_mode(s.rs.poly_front), rr.BackFaceFillMode = fill_mode(s.rs.poly_back);
        rr.GlobalDepthOffsetEnableSolid = s.rs.flags & abi::kPipeRsOffsetFill;
        rr.GlobalDepthOffsetEnableWireframe = s.rs.flags & abi::kPipeRsOffsetLine;
        rr.GlobalDepthOffsetEnablePoint = s.rs.flags & abi::kPipeRsOffsetPoint;
        rr.GlobalDepthOffsetConstant = s.rs.offset_units * 2.0f, rr.GlobalDepthOffsetScale = s.rs.offset_factor;
        rr.GlobalDepthOffsetClamp = s.rs.offset_clamp;
        for (uint32_t i = 0; i < s.views; ++i) rr.ScissorRectangleEnable |= s.view[i].scissor_en;
        rr.ViewportZNearClipTestEnable = rr.ViewportZFarClipTestEnable = !clamp;
        const bool smooth = (s.rs.flags & abi::kPipeRsLineSmooth) && !multisample;
        rr.AntialiasingEnable = smooth, rr.DXMultisampleRasterizationEnable = multisample;
        put_cmd(b, rr);
        T3DSTATE_SF sf;
        sf.ViewportTransformEnable = sf.StatisticsEnable = true;
        sf.AALineDistanceMode = T3DSTATE_SF::AALINEDISTANCE_TRUE;
        sf.LineEndCapAntialiasingRegionWidth = smooth ? T3DSTATE_SF::_10pixels : T3DSTATE_SF::_05pixels;
        const float width = smooth || multisample ? s.rs.line_width : roundf_(s.rs.line_width);
        sf.LineWidth = width < 1.5f && !multisample ? 0.0f : minf(width, kMaxLineWidth); // 0: one pixel wide (iris get_line_width)
        const bool prog_ps = (s.rs.flags & abi::kPipeRsProgPointSize) && last.point_size;
        sf.PointWidthSource = prog_ps ? T3DSTATE_SF::Vertex : T3DSTATE_SF::State;
        sf.PointWidth = clampf(s.rs.point_size, kMinPointSize, kMaxPointSize);
        sf.DerefBlockSize = gs || urb.vs < 192 ? T3DSTATE_SF::PerPolyDerefMode : T3DSTATE_SF::BlockDerefSize32;
        sf.TriangleStripListProvokingVertexSelect = last_pv ? 2 : 0;
        sf.TriangleFanProvokingVertexSelect = last_pv ? 2 : 1;
        sf.LineStripListProvokingVertexSelect = last_pv ? 1 : 0;
        put_cmd(b, sf);
    }
    {
        T3DSTATE_WM wm;
        wm.StatisticsEnable = s.statistics;
        wm.BarycentricInterpolationMode = fs.bary_mask;
        wm.ForceThreadDispatchEnable = fs.kills || fs.sample_mask ? T3DSTATE_WM::ForceON : 0;
        wm.PointRasterizationRule = T3DSTATE_WM::RASTRULE_UPPER_RIGHT;
        wm.LineAntialiasingRegionWidth = T3DSTATE_WM::_10pixels;
        wm.LineStippleEnable = s.rs.flags & abi::kPipeRsLineStipple;
        wm.PolygonStippleEnable = s.rs.flags & abi::kPipeRsPolyStipple;
        put_cmd(b, wm);
        if (wm.PolygonStippleEnable) {
            T3DSTATE_POLY_STIPPLE_PATTERN pp;
            const bool ll = s.rs.flags & abi::kPipeRsFragCoordLowerLeft;
            for (uint32_t k = 0; k < 32; ++k) pp.PatternRow[k] = s.rs.poly_stipple[(ll ? s.fb_height - 1 - k : k) & 31];
            put_cmd(b, pp);
        }
        if (wm.LineStippleEnable) {
            T3DSTATE_LINE_STIPPLE ls;
            ls.LineStipplePattern = s.rs.line_pattern, ls.LineStippleRepeatCount = s.rs.line_factor;
            ls.LineStippleInverseRepeatCount = 1.0f / static_cast<float>(s.rs.line_factor);
            put_cmd(b, ls);
            PIPE_CONTROL pc; // required after 3DSTATE_LINE_STIPPLE (gen11+)
            pc.CommandStreamerStallEnable = true, pc.StallAtPixelScoreboard = true;
            put_cmd(b, pc);
        }
    }
    if (!emit_sbe(b, s, last, fs)) return false;
    {
        T3DSTATE_PS x;
        x.KernelStartPointer0 = s.fs->ksp;
        x.VectorMaskEnable = true;
        x.BindingTableEntryCount = st[1].nbt, x.SamplerCount = sampler_count(st[1].nsamp);
        x.MaximumNumberofThreadsPerPSD = kPsThreadsPerPsd;
        if (fs.scratch) {
            x.PerThreadScratchSpace = scratch_code(r.scratch_thread[1]);
            x.ScratchSpaceBasePointer = r.scratch[1].gtt;
        }
        x.PushConstantEnable = fs.push_regs > 0;
        x._8PixelDispatchEnable = true;
        x.DispatchGRFStartRegisterForConstantSetupData0 = fs.grf_start;
        if (fs.pos_offset) x.PositionXYOffsetSelect = T3DSTATE_PS::POSOFFSET_SAMPLE;
        if (fs.per_sample && fs.simd16) { // only one width can be dispatched per sample
            x._8PixelDispatchEnable = false, x._16PixelDispatchEnable = true;
            x.KernelStartPointer0 = s.fs->ksp + fs.simd16;
            x.DispatchGRFStartRegisterForConstantSetupData0 = fs.grf_start16;
        } else if (fs.simd16) { // beside SIMD8 the 16 pixel kernel is number 2 (brw_fs_simd_width_for_ksp)
            x._16PixelDispatchEnable = true;
            x.KernelStartPointer2 = s.fs->ksp + fs.simd16;
            x.DispatchGRFStartRegisterForConstantSetupData2 = fs.grf_start16;
        }
        put_cmd(b, x);
        T3DSTATE_PS_EXTRA e;
        e.PixelShaderValid = true;
        e.PixelShaderComputedDepthMode = fs.writes_depth ? T3DSTATE_PS_EXTRA::PSCDEPTH_ON : T3DSTATE_PS_EXTRA::PSCDEPTH_OFF;
        e.PixelShaderKillsPixel = fs.kills;
        e.PixelShaderUsesSourceDepth = fs.src_depth, e.PixelShaderUsesSourceW = fs.src_w;
        e.PixelShaderIsPerSample = fs.per_sample, e.PixelShaderPullsBary = fs.pulls_bary;
        e.InputCoverageMaskState = fs.sample_mask_in ? T3DSTATE_PS_EXTRA::ICMS_NORMAL : T3DSTATE_PS_EXTRA::ICMS_NONE;
        e.oMaskPresenttoRenderTarget = fs.sample_mask;
        e.AttributeEnable = fs.fs_inputs.size() || !fs.push_regs;
        put_cmd(b, e);
    }
    {
        T3DSTATE_PS_BLEND pb;
        bool writable = false;
        for (uint32_t i = 0; i < s.nrt; ++i) writable |= s.blend[i].color_mask != 0;
        pb.HasWriteableRT = writable, pb.AlphaToCoverageEnable = a2c;
        if (s.nrt) {
            BLEND_STATE_ENTRY e;
            blend_entry(e, s.blend[0], s.rt[0].integer, s.rt_alpha_one[0], to_one);
            pb.ColorBufferBlendEnable = e.ColorBufferBlendEnable;
            pb.SourceBlendFactor = e.SourceBlendFactor, pb.DestinationBlendFactor = e.DestinationBlendFactor;
            pb.SourceAlphaBlendFactor = e.SourceAlphaBlendFactor;
            pb.DestinationAlphaBlendFactor = e.DestinationAlphaBlendFactor;
            for (uint32_t i = 0; i < s.nrt; ++i) pb.IndependentAlphaBlendEnable |= indep_alpha(s.blend[i]);
        }
        put_cmd(b, pb);
    }
    {
        T3DSTATE_WM_DEPTH_STENCIL ds;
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
            ds.StencilReferenceValue = f.ref, ds.BackfaceStencilReferenceValue = k.ref;
        }
        put_cmd(b, ds);
        put_cmd(b, T3DSTATE_DEPTH_BOUNDS{});
    }
    {
        T3DSTATE_SCISSOR_STATE_POINTERS scp;
        scp.ScissorRectPointer = b.states_of(s.views, 64, [&](uint32_t i) { return scissor_rect<SCISSOR_RECT>(s.view[i]); }); // Wa_1409725701
        put_cmd(b, scp);
    }

    // depth buffer; D16 needs the HiZ plane optimisation off (Wa_14010455700, Wa_1806527549)
    if (!next) {
        const bool d16 = s.has_depth && s.depth.format == T3DSTATE_DEPTH_BUFFER::D16_UNORM;
        if (r.d16 != static_cast<int8_t>(d16)) {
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
        }
        T3DSTATE_DEPTH_BUFFER db;
        if (s.has_depth) {
            db.SurfaceType = T3DSTATE_DEPTH_BUFFER::SURFTYPE_2D, db.SurfaceFormat = s.depth.format;
            db.Width = s.depth.width - 1, db.Height = s.depth.height - 1, db.SurfacePitch = s.depth.pitch - 1;
            db.SurfaceBaseAddress = s.depth.addr, db.DepthWriteEnable = true;
            db.Depth = db.RenderTargetViewExtent = s.depth.depth - 1, db.SurfaceQPitch = s.depth.qpitch >> 2;
        } else {
            db.SurfaceType = T3DSTATE_DEPTH_BUFFER::SURFTYPE_NULL, db.SurfaceFormat = T3DSTATE_DEPTH_BUFFER::D32_FLOAT;
        }
        db.MOCS = kMocs;
        put_cmd(b, db);
        T3DSTATE_STENCIL_BUFFER sb;
        if (s.has_stencil) {
            sb.SurfaceType = T3DSTATE_STENCIL_BUFFER::SURFTYPE_2D, sb.StencilWriteEnable = true;
            sb.Width = s.stencil.width - 1, sb.Height = s.stencil.height - 1, sb.SurfacePitch = s.stencil.pitch - 1;
            sb.SurfaceBaseAddress = s.stencil.addr, sb.MOCS = kMocs;
            sb.Depth = sb.RenderTargetViewExtent = s.stencil.depth - 1, sb.SurfaceQPitch = s.stencil.qpitch >> 2;
        } else {
            sb.SurfaceType = T3DSTATE_STENCIL_BUFFER::SURFTYPE_NULL;
        }
        put_cmd(b, sb);
        put_cmd(b, T3DSTATE_HIER_DEPTH_BUFFER{});
        put_cmd(b, T3DSTATE_CLEAR_PARAMS{});
        PIPE_CONTROL w; // Wa_1408224581 (applied unconditionally like iris)
        w.PostSyncOperation = PIPE_CONTROL::WriteImmediateData;
        pipe_control(b, w, scratch);
    }

    // vertex fetch and the draw
    {
        T3DSTATE_VF_TOPOLOGY t;
        t.PrimitiveTopologyType = topology(s.draw.prim);
        put_cmd(b, t);
    }
    emit_vertex_fetch(b, s, vs);
    {
        T3DSTATE_VF vf;
        vf.IndexedDrawCutIndexEnable = s.draw.indexed && s.ib_restart;
        vf.CutIndex = s.restart_index;
        put_cmd(b, vf);
        T3DSTATE_VF_STATISTICS vst;
        vst.StatisticsEnable = true;
        put_cmd(b, vst);
    }
    if (s.draw.indexed) {
        T3DSTATE_INDEX_BUFFER ib;
        ib.IndexFormat = s.ib_bytes == 1 ? 0 : s.ib_bytes == 2 ? 1 : 2;
        ib.MOCS = kMocs, ib.L3BypassDisable = true;
        ib.BufferStartingAddress = s.ib_addr, ib.BufferSize = s.ib_size;
        put_cmd(b, ib);
    }
    for (uint32_t k = 0; k < kCountKinds; ++k) store_count(b, k, s.count[k].begin);
    {
        T3DPRIMITIVE p;
        p.PrimitiveTopologyType = topology(s.draw.prim);
        p.VertexAccessType = s.draw.indexed ? T3DPRIMITIVE::RANDOM : T3DPRIMITIVE::SEQUENTIAL;
        p.VertexCountPerInstance = s.draw.count, p.StartVertexLocation = s.draw.first;
        p.InstanceCount = s.draw.instances, p.StartInstanceLocation = s.draw.base_instance;
        p.BaseVertexLocation = s.draw.indexed ? s.draw.base_vertex : 0;
        put_cmd(b, p);
    }
    if (s.so.nbuf) { // later batches and the CPU read the buffers
        PIPE_CONTROL pc;
        pc.PipeControlFlushEnable = pc.DCFlushEnable = pc.CommandStreamerStallEnable = true;
        pc.PostSyncOperation = PIPE_CONTROL::WriteImmediateData;
        pipe_control(b, pc, scratch);
    }
    for (uint32_t k = 0; k < kCountKinds; ++k) store_count(b, k, s.count[k].end);
    if (st[0].bt >= 0x10000 || st[1].bt >= 0x10000 || st[2].bt >= 0x10000) return false;
    return !b.oom;
}

// gen12: the constant state pointers must not be reused by the next batch (iris_batch.c)
void emit_finish(Batch& b) {
    PIPE_CONTROL fin;
    fin.IndirectStatePointersDisable = true, fin.StallAtPixelScoreboard = true, fin.CommandStreamerStallEnable = true;
    put_cmd(b, fin);
}

// The flush and invalidation at the start of every draw batch make the stores visible to it.
bool emit_store(Device&, Batch& b, uint64_t va, uint64_t pitch, const void* data, uint32_t row, uint32_t rows, bool first) {
    constexpr uint32_t kHeader = 3, kMaxQwords = 510; // per command, the limit xe_migrate.c uses
    uint32_t* q = nullptr;
    if (first) end_of_pipe(b, b.alloc(16, 16, &q), true);
    const auto* s = static_cast<const uint8_t*>(data);
    for (uint32_t r = 0; r < rows; ++r, va += pitch) {
        uint64_t at = va;
        for (uint32_t bytes = row; bytes;) {
            // qword stores need a qword address, so a dword goes first or last where necessary
            const bool qwords = !(at & 7) && bytes >= 8;
            const uint32_t n = !qwords ? 1 : 2 * (bytes / 8 < kMaxQwords ? bytes / 8 : kMaxQwords);
            uint32_t* p = b.dw(kHeader + n);
            if (!p) return false;
            MI_STORE_DATA_IMM c;
            uint32_t w[MI_STORE_DATA_IMM::kLength];
            c.DWordLength = kHeader + n - MI_STORE_DATA_IMM::kBias, c.StoreQword = qwords, c.Address = at;
            c.ForceWriteCompletionCheck = r + 1 == rows && n * 4 == bytes;
            c.pack(w);
            for (uint32_t i = 0; i < kHeader; ++i) p[i] = w[i];
            for (uint32_t i = 0; i < n; ++i, s += 4) p[kHeader + i] = abi::rd_le32(s);
            at += n * 4, bytes -= n * 4;
        }
    }
    return !b.oom;
}

// Written once the commands before it have finished and their targets are flushed
void timestamp(Device&, Batch& b, uint64_t addr) {
    PIPE_CONTROL pc;
    pc.RenderTargetCacheFlushEnable = pc.DepthCacheFlushEnable = pc.DCFlushEnable = pc.CommandStreamerStallEnable = true;
    pc.DepthStallEnable = true; // Wa_1409600907
    pc.PostSyncOperation = PIPE_CONTROL::WriteTimestamp, pc.Address = addr;
    put_cmd(b, pc);
}

} // namespace fb::xe
