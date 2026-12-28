// Intel Xe (DG1, Meteor Lake) 3D pipeline state: one complete Gen12 or Gfx12.5 state set and 3DPRIMITIVE per batch
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Every batch programs the whole pipeline, in the order of Mesa iris_upload_dirty_render_state
// (src/gallium/drivers/iris/iris_state.c). Field values follow iris / anv / isl unless noted.

#include "render_cmd.h"
#include "regs.h"

namespace fb::xe::XE_GEN {

namespace {

using namespace gx;

// Thread counts, URB and the scratch space thread IDs of the device
struct Limits {
    uint32_t vs, gs, hs, ds, ps_per_psd; // ps_per_psd as programmed
    UrbLimits urb;
    uint32_t scratch_ids[kScratchStages];
};

#if XE_VERX10 >= 125
// gfx125_limits(); scratch is indexed by the thread ID of all stages (Mesa intel_device_info.c init_max_scratch_ids)
Limits limits(const Device& d) {
    const Gfx125Limits& l = gfx125_limits(d);
    Limits r = {l.vs, l.gs, l.hs, l.ds, l.ps_per_psd - 1, {l.urb_kb, l.push_kb, 64, 3576, 16, 1548, 1, 1548, 34, 3576}, {}};
    for (uint32_t& n : r.scratch_ids) n = d.dss_ids * 16 * 8;
    return r;
}
#else
// DG1 (Mesa intel_device_info.c): 768 KB URB in 8 L3 banks, 32 KB push constants; scratch IDs: max_vs_threads, 128 per PSD
// for 8 subslices, 128 per dual subslice for compute
Limits limits(const Device&) {
    constexpr uint32_t kUrbKb = 768, kL3Banks = 8, kPushKb = 32, kHs = 336;
    static_assert(kHs / 2 > S::kMaxPatchVertices); // Wa_1604578095
    return {546, 336, kHs, 546, 63, {kUrbKb - 4 * kL3Banks, kPushKb, 64, 3576, 16, 1548, 1, 1548, 34, 3576}, {546, 128 * 8, 336, 336, 546, 128 * 6, 0}};
}
#endif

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
#if XE_VERX10 >= 200
    // Xe2: ForceDeviceCoherency replaces the data and tile cache flushes (iris pipe_control)
    pc.RenderTargetCacheFlushEnable = true, pc.ForceDeviceCoherency = true, pc.CommandStreamerStallEnable = true;
    pc.HDCPipelineFlushEnable = true;
#else
    pc.RenderTargetCacheFlushEnable = true, pc.DCFlushEnable = true, pc.CommandStreamerStallEnable = true;
    pc.HDCPipelineFlushEnable = pc.TileCacheFlushEnable = true; // batches of one request see each other's results
#endif
    // Wa_1409600907 on Gfx12.0; Gfx12.5 wants the stall after depth clears (ACM vol 9 Depth Buffer Clear) and keeps it too
    pc.DepthCacheFlushEnable = depth, pc.DepthStallEnable = depth;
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
#if XE_VERX10 >= 125
    sba.L1CacheControl = L1CC_WB; // as Mesa (isl_device L1 cache control)
#endif
    sba.InstructionBaseAddress = 0; // kernels are anywhere in the 4 GiB of the GGTT
    sba.GeneralStateBufferSizeModifyEnable = sba.DynamicStateBufferSizeModifyEnable = true;
    sba.IndirectObjectBufferSizeModifyEnable = sba.InstructionBuffersizeModifyEnable = true;
    sba.GeneralStateBufferSize = sba.DynamicStateBufferSize = 0xfffff;
    sba.IndirectObjectBufferSize = sba.InstructionBufferSize = 0xfffff;
    if (uint32_t* x = put_cmd(b, sba)) b.reloc_cmd(x + 4), b.reloc_cmd(x + 6); // chunk start
#if XE_VERX10 >= 200
    // Xe2 always resolves binding table pointers through the binding table pool base; default 0 faults.
    T3DSTATE_BINDING_TABLE_POOL_ALLOC btp;
    btp.MOCS = kMocs;
    btp.BindingTablePoolBufferSize = 1024; // 4 MiB, covers a batch chunk
    if (uint32_t* x = put_cmd(b, btp)) b.reloc_cmd(x + 1); // chunk start
#endif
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

// Values before or after the draw. The registers are read once the draws before are done (iris_query.c write_value).
void store_counts(Batch& b, const DrawSetup& s, bool end) {
    bool done = false;
    for (uint32_t k = 0; k < kCountKinds; ++k) {
        const uint64_t addr = end ? s.count[k].end : s.count[k].begin;
        if (!addr) continue;
        if (k == kCountSamples) {
            depth_count(b, addr);
            continue;
        }
        if (!done) {
            PIPE_CONTROL pc;
            pc.CommandStreamerStallEnable = pc.StallAtPixelScoreboard = done = true;
            put_cmd(b, pc);
        }
        store_counter(b, k, addr);
    }
}

} // namespace

// A 64-bit counter of the command streamer, by CountKind
void store_counter(Batch& b, uint32_t kind, uint64_t addr) {
    // only stream 0 reaches the clipper
    const uint32_t reg = kind >= kCountStats       ? stat_register(kind)
                         : kind == kCountGenerated ? reg::kClInvocationCount
                         : kind < kCountWritten    ? reg::kSoPrimStorageNeeded0 + 8 * (kind - kCountGenerated)
                                                   : reg::kSoNumPrimsWritten0 + 8 * (kind - kCountWritten);
    for (uint32_t k = 0; k < 8; k += 4) {
        MI_STORE_REGISTER_MEM m;
        m.RegisterAddress = reg + k, m.MemoryAddress = addr + k;
        put_cmd(b, m);
    }
}

void lri(Batch& b, uint32_t reg, uint32_t v) {
    MI_LOAD_REGISTER_IMM l;
    l.RegisterOffset = reg, l.DataDWord = v;
    put_cmd(b, l);
}

// RENDER_SURFACE_STATE (isl_genX(surf_fill_state) for the subset the driver uses).
#if XE_VERX10 >= 125
constexpr uint32_t kTiled = RENDER_SURFACE_STATE::TILE4, kHalignBuffer = RENDER_SURFACE_STATE::HALIGN_128;

// In bytes, texels for 24, 48 and 96 bit elements (ACM vol 2d RENDER_SURFACE_STATE Surface Horizontal Alignment): from the
// layout's elements where it has levels, otherwise the least the rules allow for the tiling and element size
uint32_t halign_code(const HwSurf& h) {
    const uint32_t e = fmt_tex_bytes(h.format), odd = e & (e - 1);
    uint32_t bytes = !h.tiled_y ? 128 : odd ? 16 : h.native ? h.halign * e : e >= 8 ? 64 : 32;
    if (bytes < 16) bytes = 16;
    if (bytes > 128) bytes = 128;
    return static_cast<uint32_t>(__builtin_ctz(bytes)) - 4; // HALIGN_16 is 0
}
#else
constexpr uint32_t kTiled = RENDER_SURFACE_STATE::YMAJOR, kHalignBuffer = RENDER_SURFACE_STATE::HALIGN_4;
uint32_t halign_code(const HwSurf& h) { return static_cast<uint32_t>(__builtin_ctz(h.halign)) - 1; } // HALIGN_4 is 1, 8 and 16 follow
#endif

void fill_rss(uint32_t* p, const HwSurf& h, bool rt) {
    RENDER_SURFACE_STATE r;
    r.SurfaceType = h.type;
    if (h.type == kSurftypeNull) {
        r.SurfaceFormat = 215; // R32_UINT (isl_null_fill_state)
        r.TileMode = kTiled;
        r.Width = h.width - 1, r.Height = h.height - 1;
        r.Depth = r.RenderTargetViewExtent = h.depth - 1, r.SurfaceArray = h.depth > 1;
        r.pack(p);
        return;
    }
    r.SurfaceFormat = h.format;
    if (h.type == kSurftypeBuffer) { // elements of pitch bytes (isl_buffer_fill_state)
        const uint32_t n = h.width - 1;
        r.SurfaceVerticalAlignment = RENDER_SURFACE_STATE::VALIGN_4, r.SurfaceHorizontalAlignment = kHalignBuffer;
        r.Width = n & 0x7f, r.Height = (n >> 7) & 0x3fff, r.Depth = n >> 21;
        r.SurfacePitch = h.pitch - 1, r.MOCS = kMocs;
        r.ShaderChannelSelectRed = h.swizzle[0], r.ShaderChannelSelectGreen = h.swizzle[1];
        r.ShaderChannelSelectBlue = h.swizzle[2], r.ShaderChannelSelectAlpha = h.swizzle[3];
        r.SurfaceBaseAddress = h.addr;
        r.pack(p);
        return;
    }
    r.TileMode = h.tiled_y ? kTiled : RENDER_SURFACE_STATE::LINEAR;
    r.SurfaceHorizontalAlignment = halign_code(h);
    r.SurfaceVerticalAlignment = static_cast<uint32_t>(__builtin_ctz(h.valign)) - 1;
    r.Width = h.width - 1, r.Height = h.height - 1;
    r.SurfacePitch = h.type == kSurftype1D && !h.tiled_y ? 0 : h.pitch - 1; // ignored for linear 1D
    r.SurfaceQPitch = h.qpitch >> 2;
    r.NumberofMultisamples = static_cast<uint32_t>(__builtin_ctz(h.samples)); // MSFMT_MSS: a slice per sample
    if (h.interleaved) r.MultisampledSurfaceStorageFormat = RENDER_SURFACE_STATE::MSFMT_DEPTH_STENCIL;
    r.MOCS = kMocs;
#if XE_VERX10 >= 125
    r.L1CacheControl = L1CC_WB;
#else
    r.EnableUnormPathInColorPipe = !h.integer;
#endif
    r.CubeFaceEnablePositiveZ = r.CubeFaceEnableNegativeZ = r.CubeFaceEnablePositiveY = true;
    r.CubeFaceEnableNegativeY = r.CubeFaceEnablePositiveX = r.CubeFaceEnableNegativeX = true;
    r.MipTailStartLOD = 15;
    const uint32_t layers = h.type == kSurftypeCube ? h.depth : h.type == kSurftype3D ? 1 : h.depth;
    r.SurfaceArray = h.type != kSurftype3D && layers > 1; // Wa_1806565034
    if (rt) {
        r.MIPCountLOD = h.lod, r.MinimumArrayElement = h.layer;
        r.Depth = h.depth - 1;
    } else {
        r.MIPCountLOD = h.levels - 1, r.SurfaceMinLOD = h.min_lod, r.MinimumArrayElement = h.layer;
        r.Depth = h.type == kSurftypeCube ? h.depth / 6 - 1 : h.depth - 1;
    }
    r.RenderTargetViewExtent = h.depth - 1; // also of typed access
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
    r.SurfaceType = kSurftypeBuffer;
    r.SurfaceFormat = 511; // RAW
    r.SurfaceVerticalAlignment = RENDER_SURFACE_STATE::VALIGN_4;
    r.SurfaceHorizontalAlignment = kHalignBuffer;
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

// UNVERIFIED: visibility to the push constant fetch after the CS-stall / constant-invalidate PIPE_CONTROL
void copy_dword(Batch& b, uint32_t to, uint64_t from) {
    MI_COPY_MEM_MEM m;
    m.DestinationMemoryAddress = to, m.SourceMemoryAddress = from;
    if (uint32_t* x = put_cmd(b, m)) b.reloc_cmd(x + 1);
}

namespace {

#if XE_VERX10 >= 125
// SURFTYPE_SCRATCH state for Scratch Space Buffer: per-thread pitch, one element per thread ID (ACM vol 2d 3DSTATE_VS_BODY,
// RENDER_SURFACE_STATE Surface Type; isl_buffer_fill_state is_scratch)
uint32_t scratch_buffer(Batch& b, const Render& r, ScratchStage k, uint32_t ids) {
    uint32_t* p = nullptr;
    const uint32_t off = b.alloc(64, 128, &p); // g0.5 bit 10 clear: the a0 descriptors of eu/msg.h scratch_a0() put lengths there
    if (!p) return 0;
    RENDER_SURFACE_STATE x;
    const uint32_t n = ids - 1;
    x.SurfaceType = SURFTYPE_SCRATCH, x.SurfaceFormat = 511; // RAW
    x.SurfaceVerticalAlignment = RENDER_SURFACE_STATE::VALIGN_4, x.SurfaceHorizontalAlignment = kHalignBuffer;
    x.Width = n & 0x7f, x.Height = (n >> 7) & 0x3fff, x.Depth = n >> 21;
    x.SurfacePitch = r.scratch_thread[k] - 1, x.MOCS = kMocs, x.SurfaceBaseAddress = r.scratch[k].gtt;
    x.pack(p);
    return off >> 6;
}
#endif

// Scratch space of a stage's program
template <class T> void set_scratch(T& x, Batch& b, const Render& r, ScratchStage k, const Limits& lim) {
#if XE_VERX10 >= 125
    x.ScratchSpaceBuffer = scratch_buffer(b, r, k, lim.scratch_ids[k]);
#else
    (void)b, (void)lim;
    x.PerThreadScratchSpace = scratch_code(r.scratch_thread[k]), x.ScratchSpaceBasePointer = r.scratch[k].gtt;
#endif
}

// Stream output stage. Off, it would pass the points of all vertex streams on to the rasterizer.
bool emit_streamout(Batch& b, const DrawSetup& s, const eu::Program& vs) {
    const P::StreamOut& so = s.so;
    if (!so.nbuf && vs.gs_streams == 1) {
        T3DSTATE_STREAMOUT off;
        off.RenderingDisable = (s.rs.flags & abi::kPipeRsDiscard) && !s.count[kCountGenerated].end;
        put_cmd(b, off);
        return !b.oom;
    }
    uint32_t off = abi::kPipeMaxStreamBuffers; // a disabled buffer
    for (uint32_t i = 0; i < abi::kPipeMaxStreamBuffers; ++i) {
        T3DSTATE_SO_BUFFER x;
        x._3DCommandOpcode = 0, x._3DCommandSubOpcode = 0x60 + i; // 3DSTATE_SO_BUFFER_INDEX_0.. of gen12
        if (i < so.nbuf && so.buf[i].mem.size) {
            x.SOBufferEnable = true, x.MOCS = kMocs;
            x.SurfaceBaseAddress = s.so_addr[i], x.SurfaceSize = static_cast<uint32_t>(so.buf[i].mem.size / 4 - 1);
            // all ones: go on from the position the hardware stored
            x.StreamOffsetWriteEnable = true, x.StreamOffset = so.append ? 0xffffffffu : 0;
            x.StreamOutputBufferOffsetAddressEnable = true, x.StreamOutputBufferOffsetAddress = s.so_offset[i];
        } else {
            off = i;
        }
        put_cmd(b, x);
    }
    gpu::Vec<SO_DECL> decls[S::kMaxVertexStreams];
    uint32_t used[S::kMaxVertexStreams] = {}, entries = 0;
    for (uint32_t k = 0; k < S::kMaxVertexStreams; ++k) {
        if (!stream_decls(so, vs, decls[k], used[k], k)) return false;
        // A stream without declarations is ignored: with one for a disabled buffer its primitives are counted
        if (k && k < vs.gs_streams && !decls[k].size() && off < abi::kPipeMaxStreamBuffers) {
            SO_DECL none;
            none.OutputBufferSlot = off, none.HoleFlag = true, none.ComponentMask = 1;
            if (!decls[k].push(none)) return false;
            used[k] = 1u << off;
        }
        if (decls[k].size() > entries) entries = static_cast<uint32_t>(decls[k].size());
    }
    T3DSTATE_SO_DECL_LIST l;
    l.DWordLength = 1 + 2 * entries;
    l.StreamtoBufferSelects0 = used[0], l.NumEntries0 = static_cast<uint32_t>(decls[0].size());
    l.StreamtoBufferSelects1 = used[1], l.NumEntries1 = static_cast<uint32_t>(decls[1].size());
    l.StreamtoBufferSelects2 = used[2], l.NumEntries2 = static_cast<uint32_t>(decls[2].size());
    l.StreamtoBufferSelects3 = used[3], l.NumEntries3 = static_cast<uint32_t>(decls[3].size());
    put_cmd(b, l);
    const auto entry = [&](uint32_t k, uint32_t i) { return i < decls[k].size() ? decls[k][i] : SO_DECL{}; };
    for (uint32_t i = 0; i < entries; ++i) {
        SO_DECL_ENTRY e;
        e.Stream0Decl = entry(0, i), e.Stream1Decl = entry(1, i), e.Stream2Decl = entry(2, i), e.Stream3Decl = entry(3, i);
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
    x.Stream0VertexReadLength = x.Stream1VertexReadLength = (vs.vue_slots + 1) / 2 - 1; // RenderStreamSelect stays 0
    x.Stream2VertexReadLength = x.Stream3VertexReadLength = x.Stream0VertexReadLength;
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

// Hull shader, tessellator and domain shader, sent with every draw (Wa_16011107343 wants that of the first before each)
void emit_tessellation(Batch& b, const Render& r, const Limits& lim, const DrawSetup& s, const StageState& hst, const StageState& dst,
                       uint32_t clip_mask) {
    T3DSTATE_HS h;
    T3DSTATE_TE t;
    T3DSTATE_DS d;
    if (s.tes) {
        const eu::Program &hs = s.tcs->prog, &ds = s.tes->prog;
        const uint32_t n = s.patch_vertices;
        h.Enable = h.IncludeVertexHandles = true, h.StatisticsEnable = s.statistics, h.IncludePrimitiveID = hs.gs_prim_id;
        h.KernelStartPointer = s.tcs->ksp, h.BindingTableEntryCount = hst.nbt, h.SamplerCount = sampler_count(hst.nsamp);
#if XE_VERX10 < 200
        h.DispatchMode = T3DSTATE_HS::DISPATCH_MODE_8_PATCH;
#endif
        h.MaximumNumberofThreads = lim.hs - 1;
        h.InstanceCount = hs.gs_invocations - 1;
        h.DispatchGRFStartRegisterForURBData = hs.grf_start & 31, h.DispatchGRFStartRegisterForURBData5 = hs.grf_start >> 5;
        h.PatchCountThreshold = n <= 4 ? 0 : n <= 6 ? 5 : n <= 8 ? 4 : n <= 10 ? 3 : n <= 14 ? 2 : 1; // brw get_patch_count_threshold
        if (hs.scratch) set_scratch(h, b, r, kScratchHs, lim);

        const bool tri = s.domain == S::Domain::kTriangles, lines = s.domain == S::Domain::kIsolines;
        t.TEEnable = true, t.MaximumTessellationFactorOdd = 63.0f, t.MaximumTessellationFactorNotOdd = 64.0f;
        t.TEDomain = tri ? T3DSTATE_TE::TRI : lines ? T3DSTATE_TE::ISOLINE : T3DSTATE_TE::QUAD;
        t.PatchHeaderLayout = tri ? T3DSTATE_TE::REVERSED_TRI_INSIDE_SEPARATE : T3DSTATE_TE::REVERSED;
        t.Partitioning = s.spacing == S::Spacing::kEqual           ? T3DSTATE_TE::INTEGER
                         : s.spacing == S::Spacing::kFractionalOdd ? T3DSTATE_TE::ODD_FRACTIONAL
                                                                   : T3DSTATE_TE::EVEN_FRACTIONAL;
        // the hardware names the winding with v down
        t.OutputTopology = s.point_mode ? T3DSTATE_TE::OUTPUT_POINT : lines ? T3DSTATE_TE::OUTPUT_LINE
                           : s.ccw ? T3DSTATE_TE::OUTPUT_TRI_CW : T3DSTATE_TE::OUTPUT_TRI_CCW;
#if XE_VERX10 >= 200
        // Xe2: two regions per patch, distribution over regions (iris_state.c iris_store_tes_state)
        t.TessellationDistributionLevel = T3DSTATE_TE::TEDLEVEL_REGION, t.NumberOfRegionsPerPatch = 2;
        t.SmallPatchThreshold = 3, t.TargetBlockSize = 8, t.LocalBOPAccumulatorThreshold = 1;
#elif XE_VERX10 >= 125
        // distribution stays off with one geometry pipe (3DSTATE_VF); the thresholds of iris (iris_state.c iris_create_te_state)
        t.TessellationDistributionLevel = T3DSTATE_TE::TEDLEVEL_PATCH, t.SmallPatchThreshold = 3, t.TargetBlockSize = 8;
        t.LocalBOPAccumulatorThreshold = 1;
#endif

        d.Enable = true, d.StatisticsEnable = s.statistics, d.ComputeWCoordinateEnable = tri, d.PrimitiveIDNotRequired = !ds.gs_prim_id;
        d.KernelStartPointer = s.tes->ksp, d.BindingTableEntryCount = dst.nbt, d.SamplerCount = sampler_count(dst.nsamp);
        d.DispatchMode = T3DSTATE_DS::DISPATCH_MODE_SIMD8_SINGLE_PATCH, d.MaximumNumberofThreads = lim.ds - 1;
        d.DispatchGRFStartRegisterForURBData = ds.grf_start;
        if (!s.gs) d.UserClipDistanceClipTestEnableBitmask = clip_mask, d.UserClipDistanceCullTestEnableBitmask = ds.cull_mask;
        if (ds.scratch) set_scratch(d, b, r, kScratchDs, lim);
    }
    put_cmd(b, h);
    put_cmd(b, t);
    put_cmd(b, d);
}

} // namespace

// No pixel hashing table: with all six dual subslices active (mask 0x3f) the three pixel pipes are balanced.
// UNVERIFIED (not applied, unclear for DG1 from i915 / Mesa): the binding table pool in a fresh context,
// Wa_16011448509 and the gen12 A0 buffer workaround.

// Grows a stage's scratch memory to what a program needs; runs before its batch is built. The hardware indexes it by thread
// ID (Limits::scratch_ids). Gfx12.5 takes at most 256 KB per thread (ACM vol 2d RENDER_SURFACE_STATE Surface Pitch).
bool scratch_grow(Device& d, ScratchStage k, uint32_t need) {
    Render& r = *d.r3d;
    if (need <= r.scratch_thread[k]) return true;
    uint32_t bytes = 1024;
    while (bytes < need) bytes *= 2;
    if (XE_VERX10 >= 125 && bytes > 256 * 1024) return false;
    if (r.scratch[k]) {
        if (!gpu_idle(d)) return false;
        lmem_free(d, r.scratch[k]);
        r.scratch_thread[k] = 0;
    }
    r.scratch[k] = driver_alloc(d, uint64_t{bytes} * limits(d).scratch_ids[k]);
    if (!r.scratch[k]) return false;
    r.scratch_thread[k] = bytes;
    return true;
}

bool emit_draw(Device& d, Batch& b, const DrawSetup& s, bool next, const UrbRows& rows) {
    Render& r = *d.r3d;
    if (!s.vs || !s.fs || (s.gs && (!s.gs_stage || s.gs->prog.gs_entry_rows > rows.gs)) ||
        s.vs->prog.vue_slots > 4 * rows.vs)
        return false;
    if (s.tes && (!s.tcs || !s.tess_stage || s.tcs->prog.gs_entry_rows > rows.hs || s.tes->prog.vue_slots > 4 * rows.ds)) return false;
    const eu::Program& vs = s.vs->prog;
    const eu::Program& fs = s.fs->prog;
    const eu::Program* gs = s.gs ? &s.gs->prog : nullptr;
    const eu::Program *hs = s.tes ? &s.tcs->prog : nullptr, *ds = s.tes ? &s.tes->prog : nullptr;
    const eu::Program& last = s.last()->prog;
    const Limits lim = limits(d);
    const UrbSplit urb = urb_split(lim.urb, rows);
    StageState st[5]; // VS, PS, GS, HS, DS

    // binding tables first: their pointers are 64 KB offsets from the surface state base
    st[0].nbt = bt_entries(vs, false, 0, s.stage[0].image_end), st[1].nbt = bt_entries(fs, true, s.nrt, s.stage[1].image_end);
    if (gs) st[2].nbt = bt_entries(*gs, false, 0, s.gs_stage->image_end);
    if (hs) st[3].nbt = bt_entries(*hs, false, 0, s.tess_stage->tcs.image_end), st[4].nbt = bt_entries(*ds, false, 0, s.tess_stage->tes.image_end);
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
        // push constant split of iris_init_render_context: VS 0/6, HS 6/6, DS 12/6, GS 18/6, PS 24/8 KB (none on Gfx12.5)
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
#if XE_VERX10 >= 125
            // no PS allocation: SBE fetches its constants (Intel HSD 1209977789 in Mesa 696163d0e2f, gen125.xml excludes it)
            T3DSTATE_CONSTANT_ALL ca; // Wa_18022330953: zero-length constants of all stages before anything commits
            ca.ShaderUpdateEnable = 0x1f, ca.MOCS = kMocs;
            put_cmd(b, ca);
#else
            T3DSTATE_PUSH_CONSTANT_ALLOC_PS a4;
            a4.ConstantBufferOffset = 24, a4.ConstantBufferSize = 8;
            put_cmd(b, a4);
#endif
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
    ccp.CCViewportPointer = b.states_of(s.views, 32, [&](uint32_t i) { return cc_viewport<CC_VIEWPORT>(s, i); });
    put_cmd(b, ccp);
    put_cmd(b, vpp);

    if (!next) {
#if XE_VERX10 >= 125
        // all stages, task and mesh too (ACM vol 2a 3DSTATE_URB_ALLOC_VS); slice N as slice 0 like iris
        T3DSTATE_URB_ALLOC_VS u;
        u.VSURBEntryAllocationSize = rows.vs - 1;
        u.VSURBStartingAddressSlice0 = u.VSURBStartingAddressSliceN = urb.vs_start;
        u.VSNumberofURBEntriesSlice0 = u.VSNumberofURBEntriesSliceN = urb.vs;
        put_cmd(b, u);
        T3DSTATE_URB_ALLOC_HS h;
        h.HSURBEntryAllocationSize = rows.hs ? rows.hs - 1 : 0;
        h.HSURBStartingAddressSlice0 = h.HSURBStartingAddressSliceN = urb.hs_start;
        h.HSNumberofURBEntriesSlice0 = h.HSNumberofURBEntriesSliceN = urb.hs;
        put_cmd(b, h);
        T3DSTATE_URB_ALLOC_DS e;
        e.DSURBEntryAllocationSize = rows.ds ? rows.ds - 1 : 0;
        e.DSURBStartingAddressSlice0 = e.DSURBStartingAddressSliceN = urb.ds_start;
        e.DSNumberofURBEntriesSlice0 = e.DSNumberofURBEntriesSliceN = urb.ds;
        put_cmd(b, e);
        T3DSTATE_URB_ALLOC_GS g;
        g.GSURBEntryAllocationSize = rows.gs ? rows.gs - 1 : 0;
        g.GSURBStartingAddressSlice0 = g.GSURBStartingAddressSliceN = urb.gs_start;
        g.GSNumberofURBEntriesSlice0 = g.GSNumberofURBEntriesSliceN = urb.gs;
        put_cmd(b, g);
        put_cmd(b, T3DSTATE_URB_ALLOC_TASK{});
        put_cmd(b, T3DSTATE_URB_ALLOC_MESH{});
#else
        T3DSTATE_URB_VS u;
        u.VSNumberofURBEntries = urb.vs, u.VSURBEntryAllocationSize = rows.vs - 1;
        u.VSURBStartingAddress = urb.vs_start;
        put_cmd(b, u);
        T3DSTATE_URB_HS h; // disabled stages start in the valid range too
        h.HSNumberofURBEntries = urb.hs, h.HSURBEntryAllocationSize = rows.hs ? rows.hs - 1 : 0, h.HSURBStartingAddress = urb.hs_start;
        put_cmd(b, h);
        T3DSTATE_URB_DS e;
        e.DSNumberofURBEntries = urb.ds, e.DSURBEntryAllocationSize = rows.ds ? rows.ds - 1 : 0, e.DSURBStartingAddress = urb.ds_start;
        put_cmd(b, e);
        T3DSTATE_URB_GS g;
        g.GSNumberofURBEntries = urb.gs, g.GSURBEntryAllocationSize = rows.gs ? rows.gs - 1 : 0;
        g.GSURBStartingAddress = urb.gs_start;
        put_cmd(b, g);
#endif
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
        if (!push_constants(b, vs, s.stage[0], vdrv, st[0].push, copied, copy_dword) ||
            !push_constants(b, fs, s.stage[1], fdrv, st[1].push, copied, copy_dword) ||
            (gs && !push_constants(b, *gs, *s.gs_stage, fdrv, st[2].push, copied, copy_dword)) ||
            (hs && !push_constants(b, *hs, s.tess_stage->tcs, fdrv, st[3].push, copied, copy_dword)) ||
            (ds && !push_constants(b, *ds, s.tess_stage->tes, fdrv, st[4].push, copied, copy_dword)))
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
        const auto optional = [&b](auto c, const eu::Program* p, uint32_t push) {
            const uint32_t n = p ? p->push_regs : 0;
            if (n) c.MOCS = kMocs, c.ConstantBody.ReadLength[3] = n, c.ConstantBody.Buffer[3] = push;
            if (uint32_t* x = put_cmd(b, c); x && n) b.reloc_cmd(x + 9);
        };
        optional(T3DSTATE_CONSTANT_HS{}, hs, st[3].push);
        optional(T3DSTATE_CONSTANT_DS{}, ds, st[4].push);
        optional(T3DSTATE_CONSTANT_GS{}, gs, st[2].push);
        T3DSTATE_CONSTANT_PS cp;
        cp.MOCS = kMocs;
        cp.ConstantBody.ReadLength[3] = fs.push_regs, cp.ConstantBody.Buffer[3] = fs.push_regs ? st[1].push : 0;
        if (uint32_t* x = put_cmd(b, cp); x && fs.push_regs) b.reloc_cmd(x + 9);
    }

    // surfaces, binding tables, samplers
    if (!stage_surfaces<Hw>(b, s, s.stage[0], vs, null_ss, st[0]) || !stage_surfaces<Hw>(b, s, s.stage[1], fs, null_ss, st[1])) return false;
    if (gs && !stage_surfaces<Hw>(b, s, *s.gs_stage, *gs, null_ss, st[2])) return false;
    if (hs && (!stage_surfaces<Hw>(b, s, s.tess_stage->tcs, *hs, null_ss, st[3]) || !stage_surfaces<Hw>(b, s, s.tess_stage->tes, *ds, null_ss, st[4])))
        return false;
    {
        T3DSTATE_BINDING_TABLE_POINTERS_VS bv;
        bv.PointertoVSBindingTable = st[0].bt;
        put_cmd(b, bv);
        if (hs) {
            T3DSTATE_BINDING_TABLE_POINTERS_HS bh;
            bh.PointertoHSBindingTable = st[3].bt;
            put_cmd(b, bh);
            T3DSTATE_BINDING_TABLE_POINTERS_DS bd;
            bd.PointertoDSBindingTable = st[4].bt;
            put_cmd(b, bd);
        }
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
        if (st[3].nsamp) {
            T3DSTATE_SAMPLER_STATE_POINTERS_HS sh;
            sh.PointertoHSSamplerState = st[3].samplers;
            put_cmd(b, sh);
        }
        if (st[4].nsamp) {
            T3DSTATE_SAMPLER_STATE_POINTERS_DS sd;
            sd.PointertoDSSamplerState = st[4].samplers;
            put_cmd(b, sd);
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
        x.Enable = true, x.StatisticsEnable = s.statistics;
#if XE_VERX10 < 200
        x.SIMD8DispatchEnable = true;
#endif
        x.MaximumNumberofThreads = lim.vs - 1;
        if (vs.scratch) set_scratch(x, b, r, kScratchVs, lim);
        if (&last == &vs) x.UserClipDistanceClipTestEnableBitmask = clip_mask, x.UserClipDistanceCullTestEnableBitmask = vs.cull_mask;
        put_cmd(b, x);
        emit_tessellation(b, r, lim, s, st[3], st[4], ds == &last ? clip_mask : 0);
        T3DSTATE_GS g;
        if (gs) {
            g.KernelStartPointer = s.gs->ksp;
            g.BindingTableEntryCount = st[2].nbt, g.SamplerCount = sampler_count(st[2].nsamp);
            g.Enable = g.IncludeVertexHandles = true, g.StatisticsEnable = s.statistics, g.IncludePrimitiveID = gs->gs_prim_id;
#if XE_VERX10 < 200
            g.DispatchMode = T3DSTATE_GS::DISPATCH_MODE_SIMD8;
#endif
            g.MaximumNumberofThreads = lim.gs - 1;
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
            if (gs->scratch) set_scratch(g, b, r, kScratchGs, lim);
        }
        put_cmd(b, g);
        if (!emit_streamout(b, s, last)) return false;
    }
    {
        T3DSTATE_CLIP c;
        c.ClipEnable = c.EarlyCullEnable = c.GuardbandClipTestEnable = true, c.StatisticsEnable = s.statistics;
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
        rr.CullMode = cull_mode<T3DSTATE_RASTER>(s.rs.cull);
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
        sf.ViewportTransformEnable = true, sf.StatisticsEnable = s.statistics;
        sf.AALineDistanceMode = T3DSTATE_SF::AALINEDISTANCE_TRUE;
        sf.LineEndCapAntialiasingRegionWidth = smooth ? T3DSTATE_SF::_10pixels : T3DSTATE_SF::_05pixels;
        const float width = smooth || multisample ? s.rs.line_width : roundf_(s.rs.line_width);
        sf.LineWidth = width < 1.5f && !multisample ? 0.0f : minf(width, kMaxLineWidth); // 0: one pixel wide (iris get_line_width)
        const bool prog_ps = (s.rs.flags & abi::kPipeRsProgPointSize) && last.point_size;
        sf.PointWidthSource = prog_ps ? T3DSTATE_SF::Vertex : T3DSTATE_SF::State;
        sf.PointWidth = clampf(s.rs.point_size, kMinPointSize, kMaxPointSize);
        sf.DerefBlockSize = gs || (ds ? urb.ds < 324 : urb.vs < 192) ? T3DSTATE_SF::PerPolyDerefMode : T3DSTATE_SF::BlockDerefSize32;
        sf.TriangleStripListProvokingVertexSelect = last_pv ? 2 : 0;
        sf.TriangleFanProvokingVertexSelect = last_pv ? 2 : 1;
        sf.LineStripListProvokingVertexSelect = last_pv ? 1 : 0;
        put_cmd(b, sf);
    }
    {
        T3DSTATE_WM wm;
        wm.StatisticsEnable = s.statistics;
        wm.BarycentricInterpolationMode = fs.bary_mask;
        wm.ForceThreadDispatchEnable = !fs.early_tests && (fs.kills || fs.sample_mask || fs.stores) ? T3DSTATE_WM::ForceON : 0; // not with PREPS
        // tests and their writes before the program when it asks for it, otherwise a program that stores runs for all pixels
        wm.EarlyDepthStencilControl = fs.early_tests ? T3DSTATE_WM::EDSC_PREPS : fs.stores ? T3DSTATE_WM::EDSC_PSEXEC : T3DSTATE_WM::EDSC_NORMAL;
        wm.PointRasterizationRule = T3DSTATE_WM::RASTRULE_UPPER_RIGHT;
        wm.LineAntialiasingRegionWidth = T3DSTATE_WM::_10pixels;
        wm.LineStippleEnable = s.rs.flags & abi::kPipeRsLineStipple;
        wm.PolygonStippleEnable = s.rs.flags & abi::kPipeRsPolyStipple;
        put_cmd(b, wm);
        if (wm.PolygonStippleEnable) emit_poly_stipple<T3DSTATE_POLY_STIPPLE_PATTERN>(b, s);
        if (wm.LineStippleEnable) {
            emit_line_stipple<T3DSTATE_LINE_STIPPLE>(b, s);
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
        x.MaximumNumberofThreadsPerPSD = lim.ps_per_psd;
        if (fs.scratch) set_scratch(x, b, r, kScratchFs, lim);
        x.DispatchGRFStartRegisterForConstantSetupData0 = fs.grf_start;
        if (fs.pos_offset) x.PositionXYOffsetSelect = T3DSTATE_PS::POSOFFSET_SAMPLE;
#if XE_VERX10 >= 200
        // Xe2 dispatches PS kernels as SIMD16 or SIMD32 (no SIMD8): kernel 0 is the primary kernel, kernel 1 the wider one
        x.Kernel0Enable = true, x.Kernel0SIMDWidth = T3DSTATE_PS::PS_SIMD16;
        x.Kernel0PolyPackingPolicy = T3DSTATE_PS::POLY_PACK16_FIXED;
        if (fs.simd16) { // second, SIMD32 kernel (xe2: Program::simd16 is the offset of the wider kernel)
            x.Kernel1Enable = true, x.Kernel1SIMDWidth = T3DSTATE_PS::PS_SIMD32;
            x.KernelStartPointer1 = s.fs->ksp + fs.simd16;
            x.DispatchGRFStartRegisterForConstantSetupData1 = fs.grf_start16;
        }
#else
        x.PushConstantEnable = fs.push_regs > 0;
        x._8PixelDispatchEnable = true;
        if (fs.per_sample && fs.simd16) { // only one width can be dispatched per sample
            x._8PixelDispatchEnable = false, x._16PixelDispatchEnable = true;
            x.KernelStartPointer0 = s.fs->ksp + fs.simd16;
            x.DispatchGRFStartRegisterForConstantSetupData0 = fs.grf_start16;
        } else if (fs.simd16) { // beside SIMD8 the 16 pixel kernel is number 2 (brw_fs_simd_width_for_ksp)
            x._16PixelDispatchEnable = true;
            x.KernelStartPointer2 = s.fs->ksp + fs.simd16;
            x.DispatchGRFStartRegisterForConstantSetupData2 = fs.grf_start16;
        }
#endif
        put_cmd(b, x);
        T3DSTATE_PS_EXTRA e;
        e.PixelShaderValid = true;
        e.PixelShaderComputedDepthMode = fs.writes_depth ? T3DSTATE_PS_EXTRA::PSCDEPTH_ON : T3DSTATE_PS_EXTRA::PSCDEPTH_OFF;
        e.PixelShaderKillsPixel = fs.kills, e.PixelShaderHasUAV = fs.stores;
        e.PixelShaderUsesSourceDepth = fs.src_depth, e.PixelShaderUsesSourceW = fs.src_w;
        e.PixelShaderIsPerSample = fs.per_sample;
#if XE_VERX10 < 200
        e.PixelShaderPullsBary = fs.pulls_bary;
#endif
        e.InputCoverageMaskState = fs.sample_mask_in ? T3DSTATE_PS_EXTRA::ICMS_NORMAL : T3DSTATE_PS_EXTRA::ICMS_NONE;
        e.oMaskPresenttoRenderTarget = fs.sample_mask;
#if XE_VERX10 < 200
        e.AttributeEnable = fs.fs_inputs.size() || !fs.push_regs;
#endif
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

    if (!next) {
        depth_workarounds(d, b, s.has_depth && s.depth.format == T3DSTATE_DEPTH_BUFFER::D16_UNORM, scratch);
        depth_buffers(b, s.has_depth ? &s.depth : nullptr, s.has_stencil ? &s.stencil : nullptr, scratch);
    }

    // vertex fetch and the draw
    {
        T3DSTATE_VF_TOPOLOGY t;
        t.PrimitiveTopologyType = topology(s);
        put_cmd(b, t);
    }
    emit_vertex_fetch(b, s, vs);
    {
        T3DSTATE_VF vf;
        vf.IndexedDrawCutIndexEnable = s.draw.indexed && s.ib_restart;
        vf.CutIndex = s.restart_index;
        put_cmd(b, vf);
        T3DSTATE_VF_STATISTICS vst;
        vst.StatisticsEnable = s.statistics;
        put_cmd(b, vst);
    }
    if (s.draw.indexed) {
        T3DSTATE_INDEX_BUFFER ib;
        ib.IndexFormat = s.ib_bytes == 1 ? 0 : s.ib_bytes == 2 ? 1 : 2;
        ib.MOCS = kMocs, ib.L3BypassDisable = true;
        ib.BufferStartingAddress = s.ib_addr, ib.BufferSize = s.ib_size;
        put_cmd(b, ib);
    }
    store_counts(b, s, false);
    {
        T3DPRIMITIVE p;
        p.PrimitiveTopologyType = topology(s);
        p.VertexAccessType = s.draw.indexed ? T3DPRIMITIVE::RANDOM : T3DPRIMITIVE::SEQUENTIAL;
        p.VertexCountPerInstance = s.draw.count, p.StartVertexLocation = s.draw.first;
        p.InstanceCount = s.draw.instances, p.StartInstanceLocation = s.draw.base_instance;
        p.BaseVertexLocation = s.draw.indexed ? s.draw.base_vertex : 0;
        put_cmd(b, p);
    }
    if (s.so.nbuf) { // later batches and the CPU read the buffers
        PIPE_CONTROL pc;
        pc.PipeControlFlushEnable = pc.CommandStreamerStallEnable = true;
#if XE_VERX10 >= 200
        pc.ForceDeviceCoherency = true;
#else
        pc.DCFlushEnable = true;
#endif
        pc.PostSyncOperation = PIPE_CONTROL::WriteImmediateData;
        pipe_control(b, pc, scratch);
    }
    store_counts(b, s, true);
    for (const StageState& x : st)
        if (x.bt >= 0x10000) return false;
    return !b.oom;
}

// gen12: the constant state pointers must not be reused by the next batch (iris_batch.c)
void emit_finish(Device&, Batch& b) {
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
    pc.RenderTargetCacheFlushEnable = pc.DepthCacheFlushEnable = pc.CommandStreamerStallEnable = true;
#if XE_VERX10 >= 200
    pc.ForceDeviceCoherency = true;
#else
    pc.DCFlushEnable = true;
#endif
    pc.DepthStallEnable = true; // Wa_1409600907
    pc.PostSyncOperation = PIPE_CONTROL::WriteTimestamp, pc.Address = addr;
    put_cmd(b, pc);
}

const StateGen kState = {emit_draw, emit_finish, scratch_grow, emit_store, timestamp, emit_compute, hiz_size, hiz_place, emit_hiz};

} // namespace fb::xe::XE_GEN
