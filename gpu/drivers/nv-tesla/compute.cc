// NVIDIA Tesla COMPUTE engine (class 0x50c0 / 0x85c0): channel setup and dispatches of IR compute shaders
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Reference: Mesa nv50_compute.c (nv50_screen_compute_setup, nv50_launch_grid) and nv50_compute.xml.h.

#include "accel.h"
#include "../nv-common/units.h"

namespace fb::nvt {

namespace P = gpu::pipe;
using nv::kHwUnits;

namespace {

constexpr uint64_t kSharedBudget = 16ull << 20; // VRAM for the groups of one launch that keep shared memory there

// nv50_compute.xml.h
enum : uint32_t {
    cDmaNotify = 0x0180, cDmaGlobal = 0x01a0, cDmaQuery = 0x01a4, cDmaLocal = 0x01b8, cDmaStack = 0x01bc,
    cDmaCodeCb = 0x01c0, cDmaTsc = 0x01c4, cDmaTic = 0x01c8, cDmaTexture = 0x01cc,
    cStackAddress = 0x0218, cStackSizeLog = 0x0220, cTscAddress = 0x022c, cCbAddr = 0x0238, cCbData = 0x023c,
    cTscFlush = 0x027c, cTicFlush = 0x0280, cUnk0290 = 0x0290, cLocalAddress = 0x0294, cLocalSizeLog = 0x029c,
    cUnk02a0 = 0x02a0, cCbDefAddress = 0x02a4, cBlockAlloc = 0x02b4, cLanes32 = 0x02b8, cRegAllocTemp = 0x02c0,
    cTicAddress = 0x02c4, cBlockdimLatch = 0x02f8, cLocalWarpsLog = 0x02fc, cLocalWarpsNoClamp = 0x0300,
    cStackWarpsLog = 0x0304, cStackWarpsNoClamp = 0x0308, cLaunch = 0x0368, cUserParamCount = 0x0374,
    cLinkedTsc = 0x0378, cCodeCbFlush = 0x0380, cUnk0384 = 0x0384, cGridId = 0x0388, cGridDim = 0x03a4,
    cSharedSize = 0x03a8, cBlockdimXy = 0x03ac, cBlockdimZ = 0x03b0, cStartId = 0x03b4, cRegMode = 0x03b8,
    cTexLimits = 0x03bc, cBindTsc = 0x03c0, cBindTic = 0x03c4, cSetProgramCb = 0x03c8, cTexCacheCtl = 0x03d0,
    cGlobal = 0x0400, cUserParam = 0x0600,
};

} // namespace

uint16_t cp_class(uint32_t chipset) {
    // nv50_screen_compute_setup: NVA3_COMPUTE_CLASS on GT215/GT216/GT218, NV50_COMPUTE_CLASS elsewhere
    return chipset == 0xa3 || chipset == 0xa5 || chipset == 0xa8 ? 0x85c0 : 0x50c0;
}

namespace {

// Channel state of the COMPUTE engine. TLS and stack are the 3D engine's areas, sized for 32 warps per MP
// (tls_bytes) as Mesa's LOCAL/STACK_WARPS_ALLOC; G86 rejects WARPS_LOG 5 (DATA_ERROR 5), so Mesa's 7 / NO_CLAMP.
bool cp_init(Device& d) {
    Accel& a = *d.accel;
    const uint64_t tls = a.tls.va(), stack = a.stack.va(), tic = a.txc.va(), tsc = tic + 0x10000;
    a.cp_cb = d.alloc(d.gpu_heap, kCbStageBytes, 0x10000);
    a.cp_flush = d.alloc(d.gpu_heap, kG80FlushBytes, 0x100);
    if (!a.cp_cb || !a.cp_flush) return false;
    Pb pb(d, 170 + 4 * kCbSlots);
    if (!pb.ok()) return false;
    pb.mthd(kCp, mObject, kHandleCp);
    pb.mthd(kCp, cUnk02a0, 1);
    pb.mthd(kCp, cDmaNotify, kHandleVm);
    pb.mthd(kCp, cDmaStack, kHandleVm);
    pb.mthd(kCp, cStackAddress, hi(stack), lo(stack));
    pb.mthd(kCp, cStackSizeLog, 4);
    pb.mthd(kCp, cUnk0290, 1);
    pb.mthd(kCp, cLanes32, 1);
    pb.mthd(kCp, cRegMode, 2); // STRIPED
    pb.mthd(kCp, cUnk0384, 0x100);
    pb.mthd(kCp, cDmaGlobal, kHandleVm);
    for (uint32_t i = 0; i < kCpGlobals; ++i) pb.mthd(kCp, cGlobal + i * 0x20, 0, 0, 0, 0, 1); // LINEAR, unbound
    pb.mthd(kCp, cLocalWarpsLog, 7);
    pb.mthd(kCp, cLocalWarpsNoClamp, 1);
    pb.mthd(kCp, cStackWarpsLog, 7);
    pb.mthd(kCp, cStackWarpsNoClamp, 1);
    pb.mthd(kCp, cUserParamCount, 0);
    pb.mthd(kCp, cDmaTexture, kHandleVm);
    pb.mthd(kCp, cTexLimits, 0x64); // 16 samplers, 64 TICs (fetch bindings at 32..47)
    pb.mthd(kCp, cLinkedTsc, 0);
    pb.mthd(kCp, cDmaTic, kHandleVm);
    pb.mthd(kCp, cTicAddress, hi(tic), lo(tic), kTexEntries - 1);
    pb.mthd(kCp, cDmaTsc, kHandleVm);
    pb.mthd(kCp, cTscAddress, hi(tsc), lo(tsc), kTexEntries - 1);
    pb.mthd(kCp, cDmaCodeCb, kHandleVm);
    pb.mthd(kCp, cDmaLocal, kHandleVm);
    pb.mthd(kCp, cLocalAddress, hi(tls), lo(tls), static_cast<uint32_t>(__builtin_ctz(a.tls_thread / 8)));
    pb.mthd(kCp, cDmaQuery, kHandleVm);
    // compute constant buffers 48..63 (Mesa uses stage * 16 + slot with stage 3 as well)
    for (uint32_t i = 0; i < kCbSlots; ++i) {
        const uint64_t va = a.cp_cb.va() + cb_offset(0, i);
        pb.mthd(kCp, cCbDefAddress, hi(va), lo(va), cb_index(kStageCp, i) << 16 | (cb_bytes(i) & 0xffff));
    }
    const uint64_t f = a.cp_flush.va();
    pb.mthd(kCp, cGlobal + kG80FlushSlot * 0x20, hi(f), lo(f), 0, kG80FlushBytes - 1, 1);
    return true;
}

} // namespace

// A rejected COMPUTE method raises a PGRAPH error: acknowledged here, PGRAPH continues and 2D/3D stay up
void cp_start(Device& d) {
    Accel& a = *d.accel;
    a.cp_ok = false;
    if (!cp_init(d)) return (void)d.log("accel3d: compute init: no memory");
    const uint32_t seq = fence_emit(d);
    push_kick(d);
    uint32_t err = 0;
    for (uint32_t i = 0; i < 200 && !fence_poll(d, seq, 10 * kMsec); ++i) err |= gr_take_error(d, false);
    err |= gr_take_error(d, false);
    if (!fence_wait(d, seq)) return; // the channel is lost: no 2D/3D either
    a.cp_ok = !err;
    if (err) d.log("accel3d: compute init failed, compute off");
    else d.log("accel3d: compute up, stack ", a.stack.va(), " bytes ", a.stack.size);
}

namespace {

uint64_t va_of(const Device& d, uint64_t vram) { return kVmBase + d.scanout_vram + vram; }
bool in_fb(const Device& d, uint64_t off, uint64_t bytes) {
    return bytes && off <= d.base.vram_bytes && bytes <= d.base.vram_bytes - off;
}

// Shared memory of `want` groups (at least one); fewer when VRAM is short. Returns the groups the area holds.
uint32_t shared_reserve(Device& d, uint32_t group_bytes, uint32_t want) {
    Accel& a = *d.accel;
    if (a.cp_group_bytes == group_bytes && a.cp_groups >= want) return want;
    const uint64_t have = a.cp_shared.size / group_bytes;
    if (have >= want) {
        a.cp_group_bytes = group_bytes, a.cp_groups = static_cast<uint32_t>(have);
        return want;
    }
    gpu_wait_idle(d);
    const uint64_t old = a.cp_shared.size;
    if (old) d.gpu_heap.release(a.cp_shared.vram, old);
    a.cp_shared = {};
    // GLOBAL LIMIT must be a 256-byte multiple - 1, else a DATA_ERROR (G86)
    for (uint32_t n = want; n && !a.cp_shared; n /= 2)
        a.cp_shared = d.alloc(d.gpu_heap, (uint64_t{n} * group_bytes + 0xff) & ~uint64_t{0xff}, 0x100);
    if (!a.cp_shared && old) a.cp_shared = d.alloc(d.gpu_heap, old, 0x100);
    const uint64_t n = a.cp_shared.size / group_bytes;
    a.cp_group_bytes = group_bytes, a.cp_groups = static_cast<uint32_t>(n > want ? want : n);
    d.log("compute: shared area ", a.cp_shared.va(), " bytes ", a.cp_shared.size);
    return a.cp_groups;
}

} // namespace

// Grid launches of a compute shader. A launch covers a 2D rectangle of groups of one z slice; c[0] carries its
// first group and the counts. With shared memory in VRAM, rectangles are sized to the groups the area holds
// and serialized; every launch is serialized since its c[0] words change for the next.
bool cp_dispatch(FbDev* self, P::State& st, const P::Dispatch& dp) {
    Device& d = dev(self);
    Accel& a = *d.accel;
    Prog* base = reinterpret_cast<Prog*>(st.cs);
    if (!base || base->stage != gpu::shader::Stage::kCompute || !st.cs_ir) return nv::no(d, "compute shader");
    const Prog* pr = pipe_cp_variant(d, *base, st);
    if (!pr) return false;
    const G80Program& p = pr->p;
    uint32_t g[3] = {dp.groups[0], dp.groups[1], dp.groups[2]};
    if (dp.indirect.size >= 12) {
        if (!in_fb(d, dp.indirect.vram, 12)) return nv::no(d, "indirect dispatch buffer");
        gpu_wait_idle(d); // the counts may come from earlier GPU work
        for (uint32_t i = 0; i < 3; ++i) g[i] = d.vrd32(d.scanout_vram + dp.indirect.vram + 4 * i);
    }
    if (!g[0] || !g[1] || !g[2]) return true;
    for (uint32_t& n : g) n = n > P::kMaxGroups ? P::kMaxGroups : n; // client undefined behaviour, kept bounded
    const uint32_t* bs = st.cs_ir->local_size;
    pipe_cs_invocations(d, uint64_t{g[0]} * g[1] * g[2] * bs[0] * bs[1] * bs[2]); // counted by the CPU, as Mesa nv50
    batch_flush(d);
    if (!pipe_resident(d, pr)) return nv::no(d, "program larger than its code window");

    // storage buffers g[b]: the c[0] bound checks keep accesses inside, LIMIT is a 256-byte multiple (Mesa)
    uint32_t words[(kG80ImgInfo + kG80MaxImages * kG80ImgInfoStride) / 4] = {};
    uint64_t gva[kG80CsBufs] = {};
    uint32_t glim[kG80CsBufs] = {};
    for (uint32_t b = 0; b < kG80CsBufs; ++b) {
        if (!(p.gmem_mask >> b & 1)) continue;
        const P::Mem& m = st.sbuf[b];
        if (!m.size) {
            gva[b] = a.cp_flush.va(), glim[b] = kG80FlushBytes - 1; // unbound: no access passes the check
            continue;
        }
        if (!in_fb(d, m.vram, m.size) || m.size > 0xffffff00u) return nv::no(d, "storage buffer outside VRAM", b);
        resolve(d, d.scanout_vram + m.vram, m.size);
        gva[b] = va_of(d, m.vram), glim[b] = static_cast<uint32_t>(((m.size + 0xff) & ~uint64_t{0xff}) - 1);
        words[8 + b] = static_cast<uint32_t>(m.size / 4);
    }
    words[4] = g[0], words[5] = g[1], words[6] = g[2];

    // images g[img_slot[k]]: pitch-linear levels as sw_compute init_image; unbound ones are all out of bounds
    uint64_t iva[kG80MaxImages] = {}, ivram[kG80MaxImages] = {}, ibytes[kG80MaxImages] = {};
    uint32_t ilim[kG80MaxImages] = {};
    bool iwrite[kG80MaxImages] = {};
    auto mip = [](uint32_t v, uint32_t l) { return v >> l ? v >> l : 1u; };
    for (uint32_t u = 0, k = 0; u < 32; ++u) {
        if (!(p.img_units >> u & 1)) continue;
        uint32_t* info = words + (kG80ImgInfo + kG80ImgInfoStride * k) / 4;
        const P::Image& im = st.img[u];
        const P::Texture& t = im.tex;
        iva[k] = a.cp_flush.va(), ilim[k] = kG80FlushBytes - 1;
        for (const gpu::shader::Image& si : st.cs_ir->images) iwrite[k] |= si.unit == u && si.writes;
        if (im.bound()) {
            if (t.driver_layout || t.samples > 1) return nv::no(d, "storage image in a driver layout", u);
            const bool is3d = t.target == abi::PipeTexTarget::k3D;
            const uint32_t l = im.level, bpp = P::fmt_info(t.fmt).bytes, w = mip(t.width, l), h = mip(t.height, l);
            const uint32_t layers = is3d ? mip(t.depth ? t.depth : 1, l) : P::view_layers(t);
            if (l >= t.levels || !layers) return nv::no(d, "storage image level", u);
            const uint64_t off = P::linear_offset(t, l, is3d ? 0 : t.first_layer);
            uint64_t slice = P::level_bytes(t.fmt, t.width, t.height, l);
            uint32_t pitch = w * bpp;
            if (t.pitch && t.levels <= 1 && t.target == abi::PipeTexTarget::k2D && t.pitch >= pitch)
                slice = uint64_t{t.pitch} * (h - 1) + pitch, pitch = t.pitch;
            const uint64_t bytes = slice * layers;
            if (!in_fb(d, t.mem.vram, t.mem.size) || off > t.mem.size || bytes > t.mem.size - off)
                return nv::no(d, "storage image outside its memory", u);
            const uint64_t va = va_of(d, t.mem.vram) + off, gbase = va & ~uint64_t{0xff}, span = va - gbase + bytes;
            if (span > 0xffffff00u || pitch >= 1u << 24) return nv::no(d, "storage image too large", u);
            ivram[k] = d.scanout_vram + t.mem.vram + off, ibytes[k] = bytes;
            resolve(d, ivram[k], bytes);
            iva[k] = gbase, ilim[k] = static_cast<uint32_t>(((span + 0xff) & ~uint64_t{0xff}) - 1);
            info[0] = static_cast<uint32_t>(va - gbase), info[1] = pitch, info[2] = static_cast<uint32_t>(slice);
            info[3] = w, info[4] = h, info[5] = layers;
        }
        ++k;
    }

    // launch rectangle
    uint32_t nx = g[0], ny = g[1];
    if (p.vram_shared) {
        const uint64_t all = uint64_t{g[0]} * g[1], budget = kSharedBudget / p.vram_shared;
        const uint64_t cap = budget > g[0] ? budget : g[0]; // at least one row
        const uint32_t n = shared_reserve(d, p.vram_shared, static_cast<uint32_t>(all < cap ? all : cap));
        if (!n) return nv::no(d, "no VRAM for compute shared memory", p.vram_shared);
        nx = n < g[0] ? n : g[0];
        ny = n / nx < g[1] ? n / nx : g[1];
    }

    // constant buffers: c[0] the launch words, c[b + 1] IR binding b from stage 2
    uint32_t objs = 0;
    for (uint32_t b = 1; b < kCbSlots; ++b) {
        if (!(p.cbuf_mask >> b & 1)) continue;
        const P::CBuf& cb = st.cb[2][b - 1];
        if (cb.mem.size) {
            if (!in_fb(d, cb.mem.vram, cb.mem.size)) return nv::no(d, "constant buffer outside VRAM", b);
            pipe_writes_wait(d, d.scanout_vram + cb.mem.vram, cb.mem.size);
            objs |= 1u << b;
            continue;
        }
        const uint32_t n = (cb.bytes + 3) / 4;
        for (uint32_t first = 0; first < n;) {
            const uint32_t k = n - first < 2000 ? n - first : 2000;
            Pb pb(d, 7 + k);
            if (!pb.ok()) return false;
            if (!first) { // the index may still point at a buffer object of an earlier dispatch
                const uint64_t va = a.cp_cb.va() + cb_offset(0, b);
                pb.mthd(kCp, cCbDefAddress, hi(va), lo(va), cb_index(kStageCp, b) << 16 | (cb_bytes(b) & 0xffff));
            }
            pb.mthd(kCp, cCbAddr, first << 8 | cb_index(kStageCp, b));
            pb.hdr(kCp, cCbData, k, true);
            for (uint32_t i = 0; i < k; ++i) {
                uint8_t v[4] = {};
                for (uint32_t j = 0; j < 4 && (first + i) * 4 + j < cb.bytes; ++j) v[j] = cb.cpu[(first + i) * 4 + j];
                pb.word(abi::rd_le32(v));
            }
            first += k;
        }
    }

    uint32_t tic[kG80UnitBinds], tex_mask;
    bool tex_written;
    if (!pipe_cp_textures(d, st, *pr, tic, tex_mask, tex_written)) return false;

    const uint32_t* ls = st.cs_ir->local_size;
    {
        Pb pb(d, 80 + 6 * kCpGlobals + 6 * kCbSlots + 4 + sizeof(words) / 4 + 4 * kG80UnitBinds + 2);
        if (!pb.ok()) return false;
        pipe_order(d, pb);
        pb.mthd(kCp, cCodeCbFlush, 0);
        if (tex_mask) { // nv50_compute_validate_textures / samplers
            const uint64_t tic_va = a.txc.va(), tsc_va = tic_va + 0x10000;
            pb.mthd(kCp, cTicAddress, hi(tic_va), lo(tic_va), kTexEntries - 1);
            pb.mthd(kCp, cTscAddress, hi(tsc_va), lo(tsc_va), kTexEntries - 1);
            if (tex_written) pb.mthd(kCp, cTicFlush, 0), pb.mthd(kCp, cTscFlush, 0);
            pb.mthd(kCp, cTexCacheCtl, 0x20); // texels may have been rendered or uploaded since
            for (uint32_t u = 0; u < kG80UnitBinds; ++u)
                if (tex_mask >> u & 1) {
                    if (u < kHwUnits) pb.mthd(kCp, cBindTsc, tic[u] << 12 | u << 4 | 1);
                    pb.mthd(kCp, cBindTic, tic[u] << 9 | g80_unit_tic(u) << 1 | 1);
                }
            if ((tex_mask >> kHwUnits) && !(tex_mask & 1)) // fetch bindings name TSC 0
                pb.mthd(kCp, cBindTsc, tic[kHwUnits + __builtin_ctz(tex_mask >> kHwUnits)] << 12 | 1);
        }
        // all state per dispatch as Mesa: GLOBAL(15) programmed once at init read a stale base after 3D work (G86)
        cp_local(pb, a);
        pb.mthd(kCp, cStackAddress, hi(a.stack.va()), lo(a.stack.va()));
        if (p.flush_slot) {
            const uint64_t f = a.cp_flush.va();
            pb.mthd(kCp, cGlobal + kG80FlushSlot * 0x20, hi(f), lo(f), 0, kG80FlushBytes - 1, 1);
        }
        for (uint32_t b = 0; b < kG80CsBufs; ++b)
            if (p.gmem_mask >> b & 1) pb.mthd(kCp, cGlobal + b * 0x20, hi(gva[b]), lo(gva[b]), 0, glim[b], 1);
        for (uint32_t k = 0; k < static_cast<uint32_t>(__builtin_popcount(p.img_units)); ++k)
            pb.mthd(kCp, cGlobal + p.img_slot[k] * 0x20u, hi(iva[k]), lo(iva[k]), 0, ilim[k], 1);
        if (p.vram_shared) {
            const uint64_t v = a.cp_shared.va();
            pb.mthd(kCp, cGlobal + kG80SharedSlot * 0x20, hi(v), lo(v), 0, static_cast<uint32_t>(a.cp_shared.size - 1), 1);
        }
        for (uint32_t b = 0; b < kCbSlots; ++b) {
            if (!(p.cbuf_mask >> b & 1)) continue;
            const uint32_t idx = cb_index(kStageCp, b);
            if (objs >> b & 1) {
                const P::CBuf& cb = st.cb[2][b - 1];
                const uint64_t va = va_of(d, cb.mem.vram);
                pb.mthd(kCp, cCbDefAddress, hi(va), lo(va), idx << 16 | (((cb.bytes + 0xff) & ~0xffu) & 0xffff));
            } else {
                const uint64_t va = a.cp_cb.va() + cb_offset(0, b);
                pb.mthd(kCp, cCbDefAddress, hi(va), lo(va), idx << 16 | (cb_bytes(b) & 0xffff));
            }
            pb.mthd(kCp, cSetProgramCb, idx << 12 | b << 8 | 1);
        }
        if (objs) pb.mthd(kCp, cCodeCbFlush, 0); // buffer objects are read through the constant cache
        pb.mthd(kCp, cCbAddr, 0 << 8 | cb_index(kStageCp, 0));
        pb.hdr(kCp, cCbData, sizeof(words) / 4, true);
        for (uint32_t w : words) pb.word(w);
        pb.mthd(kCp, cUserParamCount, 3u << 8); // s[0x10] launch base group, latched per LAUNCH (Mesa grid z)
        pb.mthd(kCp, cStartId, pr->off);
        pb.mthd(kCp, cSharedSize, p.shared_bytes);
        pb.mthd(kCp, cRegAllocTemp, p.alloc_temp);
        pb.mthd(kCp, cBlockdimXy, ls[1] << 16 | ls[0], ls[2]);
        pb.mthd(kCp, cBlockAlloc, 1u << 16 | ls[0] * ls[1] * ls[2]);
        pb.mthd(kCp, cBlockdimLatch, 1);
        pb.mthd(kCp, cGridId, 1);
    }
    for (uint32_t z = 0; z < g[2]; ++z)
        for (uint32_t y = 0; y < g[1]; y += ny)
            for (uint32_t x = 0; x < g[0]; x += nx) {
                const uint32_t w = g[0] - x < nx ? g[0] - x : nx, h = g[1] - y < ny ? g[1] - y : ny;
                // VRAM shared slots are per launch: the previous launch must be done with them
                if (p.vram_shared && (x || y || z)) gpu_wait_idle(d);
                Pb pb(d, 10);
                if (!pb.ok()) return false;
                pb.mthd(kCp, cUserParam, x, y, z);
                pb.mthd(kCp, cGridDim, h << 16 | w);
                pb.mthd(kCp, cLaunch, 0);
                pb.mthd(kCp, mSerialize, 0);
            }
    {
        Pb pb(d, kPipeAfterCpWords);
        if (!pb.ok()) return false;
        pipe_after_cp(d, pb);
    }
    for (uint32_t b = 0; b < kG80CsBufs; ++b) {
        if (!(p.gmem_mask >> b & 1) || !st.sbuf[b].size) continue;
        bool wr = false; // later index and constant buffer reads of the range wait for the dispatch
        for (const gpu::shader::StorageBuf& sb : st.cs_ir->sbufs) wr |= sb.binding == b && sb.writes;
        pipe_busy(d, d.scanout_vram + st.sbuf[b].vram, st.sbuf[b].size, wr);
    }
    for (uint32_t b = 1; b < kCbSlots; ++b)
        if (objs >> b & 1) pipe_busy(d, d.scanout_vram + st.cb[2][b - 1].mem.vram, st.cb[2][b - 1].mem.size);
    for (uint32_t k = 0; k < kG80MaxImages; ++k) {
        if (!ibytes[k]) continue;
        pipe_busy(d, ivram[k], ibytes[k], iwrite[k]);
        if (iwrite[k]) csurf_dirty(d, ivram[k], ibytes[k]); // sampled and render copies are stale
    }
    return true;
}

// TLS growth moves the area for both engines (tls_reserve)
void cp_local(Pb& pb, const Accel& a) {
    pb.mthd(kCp, cLocalAddress, hi(a.tls.va()), lo(a.tls.va()), static_cast<uint32_t>(__builtin_ctz(a.tls_thread / 8)));
}

} // namespace fb::nvt
