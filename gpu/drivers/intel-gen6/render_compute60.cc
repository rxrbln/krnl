// Intel Sandy Bridge compute: the threads of all workgroups, one MEDIA_OBJECT each
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Media pipeline: PRM volume 2 part 2. What it does not say or says differently was measured, see docs/intel-gen6.md.

#include "render_cmd60.h"
#include "drivers/intel-common/render_compute.h"
#include "render_gen.h"

namespace fb::gen6 {

namespace {

using namespace gx60;
using snb::Hw;

constexpr uint32_t kUrbEntries = 32, kBarriers = 16, kPartBytes = 1u << 20; // of commands in a batch

void select_pipeline(Batch& b, uint32_t pipeline) {
    PIPELINE_SELECT s;
    s.PipelineSelection = pipeline;
    put_cmd(b, s);
}

// Raw buffers in the binding table: the shared memory, and 16 bytes in place of storage buffers and images that are not bound
bool own_surfaces(Batch& b, const ComputeSetup& s, const StageState& st, const Mem& shared) {
    const auto surface = [&](uint32_t bti, uint64_t addr, uint32_t bytes, bool local) {
        uint32_t* q = nullptr;
        const uint32_t off = b.alloc(Hw::kSurf, Hw::kSurf, &q);
        if (!q) return false;
        Hw::raw(q, addr, bytes);
        if (local) b.reloc_state(off + Hw::kAddr);
        b.state[st.bt / 4 + bti] = off;
        return true;
    };
    for (uint32_t k = 0; k < eu::kMaxBufs; ++k) {
        if (!(s.cs->prog.sbuf_mask >> k & 1) || s.stage.buf[k].bytes) continue;
        uint32_t* q = nullptr;
        if (const uint32_t none = b.alloc(16, 16, &q); !q || !surface(eu::kBtBuf + k, none, 16, true)) return false;
    }
    uint32_t* q = nullptr;
    for (uint32_t k = eu::kBtImage; k < s.image_end; ++k) {
        bool bound = false;
        for (const ComputeSetup::ImageSurf& i : s.images) bound |= i.bti == k;
        if (const uint32_t none = bound ? 0 : b.alloc(16, 16, &q); !bound && (!q || !surface(k, none, 16, true))) return false;
    }
    return !s.shared_bytes || surface(eu::kBtShared, shared.gtt, static_cast<uint32_t>(shared.size), false);
}

// Workgroups first to first + count - 1 as a complete batch
bool emit_part(Device& d, Batch& b, const ComputeSetup& s, const ComputeThreads& t, uint64_t first, uint32_t count) {
    const Render& r = *d.r3d;
    const eu::Program& p = s.cs->prog;
    const uint32_t threads = hw_caps(d).cs_threads, regs = 1 + t.ids;
    StageState st;
    uint32_t unused = 0;
    bool copied = false;
    if (!compute_surfaces<Hw>(b, s, st, unused, s.shared_bytes ? eu::kBtShared + 1 : 0)) return false;
    if (!own_surfaces(b, s, st, r.scratch[kScratchShared])) return false;
    if (!compute_payload(b, s, t, st.push, copied, [](Batch&, uint32_t, uint64_t) {}) || copied) return false; // GPU memory is pulled

    // Workgroups with a barrier or shared memory run in rounds, each has a barrier and a part of the memory for itself
    uint32_t side = threads / t.n;
    if (p.barrier && side > kBarriers) side = kBarriers;
    const uint32_t descs = p.barrier ? side : 1;
    const uint32_t idd = b.states_of(descs, 32, [&](uint32_t k) {
        INTERFACE_DESCRIPTOR_DATA x;
        x.KernelStartPointer = s.cs->ksp, x.SamplerCount = sampler_count(st.nsamp), x.SamplerStatePointer = st.samplers;
        x.BindingTableEntryCount = st.nbt < 31 ? st.nbt : 31, x.BindingTablePointer = st.bt;
        x.ConstantURBEntryReadLength = p.push_regs, x.BarrierID = k;
        return x;
    });

    put_cmd(b, T3DSTATE_GS{}); // the state of draws keeps two units for GS threads, also from media threads
    snb::emit_base(b);
    select_pipeline(b, PIPELINE_SELECT::Media);
    MEDIA_VFE_STATE vfe;
    vfe.MaximumNumberofThreads = threads - 1, vfe.NumberofURBEntries = kUrbEntries, vfe.URBEntryAllocationSize = regs;
    vfe.CURBEAllocationSize = p.push_regs ? p.push_regs : 1;
    vfe.BypassGatewayControl = MEDIA_VFE_STATE::BypassingOpenGatewayCloseGatewayprotocol;
    put_cmd(b, vfe);
    if (p.push_regs) {
        MEDIA_CURBE_LOAD c;
        c.CURBETotalDataLength = p.push_regs * 32, c.CURBEDataStartAddress = st.push;
        put_cmd(b, c);
    }
    MEDIA_INTERFACE_DESCRIPTOR_LOAD load;
    load.InterfaceDescriptorTotalLength = descs * INTERFACE_DESCRIPTOR_DATA::kLength * 4, load.InterfaceDescriptorDataStartAddress = idd;
    put_cmd(b, load);

    const uint32_t slice = r.scratch_thread[kScratchShared] / 4, all = (1u << p.simd) - 1;
    const uint32_t scratch = p.scratch ? static_cast<uint32_t>(r.scratch[kScratchCs].gtt) : 0;
    const uint32_t scratch_log = p.scratch ? static_cast<uint32_t>(__builtin_ctz(r.scratch_thread[kScratchCs])) : 0;
    for (uint32_t w = 0; w < count; ++w) {
        const uint32_t i = w % side;
        if (!i && (p.barrier || s.shared_bytes)) {
            MEDIA_STATE_FLUSH idle; // until all threads are free
            idle.ThreadCountWaterMark = threads;
            if (w) put_cmd(b, idle);
            for (uint32_t k = 0; p.barrier && k < side && w + k < count; ++k) {
                MEDIA_GATEWAY_STATE g;
                g.BarrierID = k, g.BarrierThreadCount = t.n;
                put_cmd(b, g);
            }
        }
        const uint64_t n = first + w, row = n / s.groups[0];
        for (uint32_t k = 0; k < t.n; ++k) {
            MEDIA_OBJECT o;
            o.DWordLength = MEDIA_OBJECT::kLength + regs * 8 - MEDIA_OBJECT::kBias, o.InterfaceDescriptorOffset = p.barrier ? i : 0;
            put_cmd(b, o);
            uint32_t* q = b.dw(regs * 8);
            if (!q) return false;
            q[eu::kCsGroup] = static_cast<uint32_t>(n % s.groups[0]), q[eu::kCsGroup + 1] = static_cast<uint32_t>(row % s.groups[1]);
            q[eu::kCsGroup + 2] = static_cast<uint32_t>(row / s.groups[1]), q[eu::kCsShared] = i * slice;
            q[eu::kCsLanes] = k + 1 == t.n ? t.last_mask(p.simd) : all;
            q[eu::kCsScratch] = scratch, q[eu::kCsScratchLog] = scratch_log;
            if (t.ids) __builtin_memcpy(q + 8, &b.state[st.push / 4 + (p.push_regs + k * t.ids) * 8], t.ids * 32);
        }
    }

    snb::end_of_pipe(b); // what the shaders wrote is in memory before the 3D pipeline comes back
    select_pipeline(b, PIPELINE_SELECT::_3D);
    return !b.oom;
}

} // namespace

bool compute60(Device& d, Batch& b, const ComputeSetup& s) {
    ComputeThreads t;
    if (!t.init(s) || t.n > hw_caps(d).cs_threads) return no(d, "workgroup size");
    if (s.shared_bytes && !scratch_grow(d, kScratchShared, s.shared_bytes)) return no(d, "shared memory");
    const uint32_t group = t.n * (MEDIA_OBJECT::kLength + (1 + t.ids) * 8) * 4, most = kPartBytes / group ? kPartBytes / group : 1;
    const uint64_t groups = uint64_t{s.groups[0]} * s.groups[1] * s.groups[2];
    for (uint64_t at = 0; at < groups; at += most) {
        if (at) { // the caller submits the last batch
            if (!render_submit(d, b)) return false;
            b.reset();
        }
        if (!emit_part(d, b, s, t, at, static_cast<uint32_t>(groups - at < most ? groups - at : most))) return false;
    }
    return true;
}

} // namespace fb::gen6
