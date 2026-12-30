// NVIDIA Turing / Ampere / Ada compute (0xC5C0 / 0xC6C0 / 0xC7C0 / 0xC9C0, QMD V02_02 & V03_00)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Methods of clc5c0.h / clc6c0.h / clc7c0.h / clc9c0.h; QMD V02_02 (Turing) and V03_00 (Ampere/Ada) via qmd.h.

#include "pipe.h"

namespace fb::tur {
namespace {

enum : uint32_t {
    cWaitForIdle = 0x0110,
    cCwdRefCounter = 0x0248,
    cSharedWindowA = 0x02a0,
    cSendPcasA = 0x02b4,
    cSendSignalingPcasB = 0x02bc,  // Turing (0xC5C0): INVALIDATE | SCHEDULE
    cSendSignalingPcas2B = 0x02c0, // Ampere / Ada (0xC6C0 / 0xC7C0 / 0xC9C0): PCAS_ACTION_INVALIDATE_COPY_SCHEDULE
    cLocalNonThrottledA = 0x02e4,
    cSpaVersion = 0x0310,
    cLocalA = 0x0790,
    cLocalWindowA = 0x07b0,
    cShaderCacheCtrl = 0x0d94,
    cSamplerPoolA = 0x155c,
    cHeaderPoolA = 0x1574,
    cInvalidateShaderCaches = 0x1698,
    cBindlessTexture = 0x2608,
};
constexpr uint32_t kPcasInvalidateSchedule = 3; // INVALIDATE|SCHEDULE (V02_02) or INVALIDATE_COPY_SCHEDULE (V03_00)

} // namespace

uint32_t spa_version(uint8_t sm) {
    switch (sm) {
    case 75: return 0x705u;
    case 80: return 0x800u;
    case 86: return 0x806u;
    case 89: return 0x809u;
    default: return 0x705u;
    }
}

void emit_cp_setup(Device& d, Pb& pb) {
    const PipeCtx& c = ctx(d);
    const uint64_t tls = c.tls.va(), per_sm = c.tls.size / (d.gr.topo.tpc_total ? d.gr.topo.tpc_total : 1);
    const uint64_t tic = c.txc.va(), tsc = tic + 0x10000;
    const uint64_t local_win = 0xffull << 24;
    const uint64_t shared_win = 0xfeull << 24;
    pb.sq(kCp, cLocalA, hi(tls), lo(tls));
    pb.sq(kCp, cLocalNonThrottledA, static_cast<uint32_t>(per_sm >> 32) & 0xff, static_cast<uint32_t>(per_sm) & ~0x7fffu, 0xff);
    pb.sq(kCp, cLocalWindowA, hi(local_win), lo(local_win));
    pb.sq(kCp, cSharedWindowA, hi(shared_win), lo(shared_win));
    pb.sq(kCp, cSpaVersion, spa_version(d.chip->sm));
    pb.sq(kCp, cShaderCacheCtrl, 1); // ICACHE_PREFETCH_ENABLE_TRUE
    pb.sq(kCp, cHeaderPoolA, hi(tic), lo(tic), kTexEntries - 1);
    pb.sq(kCp, cSamplerPoolA, hi(tsc), lo(tsc), kTexEntries - 1);
    pb.ni(kCp, cCwdRefCounter, 64);
    for (uint32_t i = 64; i-- > 0;) pb.word(0x38000u | i);
    pb.sq(kCp, cWaitForIdle, 0);
    pb.sq(kCp, cBindlessTexture, 0);
    pb.sq(kCp, cInvalidateShaderCaches, 0x1011);
}

uint32_t storage_aux_words(uint32_t nimg) { return nv::gf100::storage_aux_words(nimg, kTurBufInfo, kTurImgInfo); }

bool storage_aux(Device& d, const Program& p, const P::Mem* sbuf, uint32_t nsbuf, const ImgSlot* img, uint32_t nimg,
                 uint32_t* aux) {
    return nv::gf100::storage_aux(d, p.sbuf_mask, sbuf, nsbuf, img, nimg, kTurBufInfo, kTurImgInfo, aux);
}

const Program* image_program(Device& d, const Program* p, const gpu::shader::Module& ir, const P::Image* bound,
                             uint32_t units, ImgSlot* img, uint32_t& nimg) {
    return nv::gf100::image_program(d, p, ir, bound, units, true, img, nimg,
                                    [&](Program& shell, const nvf::Sm20Image* key) { return program_variant(d, shell, ir, key); });
}

bool pipe_dispatch(FbDev* self, P::State& st, const P::Dispatch& dp) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    const Program* p = st.cs ? prog(st.cs) : nullptr;
    if (!p || p->stage != kStageCs || !st.cs_ir) return nv::no(d, "compute shader");
    ImgSlot img[nvf::kSm20MaxImages];
    uint32_t nimg = 0;
    p = image_program(d, p, *st.cs_ir, st.img, P::kMaxImages, img, nimg);
    if (!p) return false;
    uint32_t g[3] = {dp.groups[0], dp.groups[1], dp.groups[2]};
    if (dp.indirect.size >= 12) {
        if (!nv::gf100::in_fb(d, dp.indirect, 12)) return nv::no(d, "indirect dispatch buffer");
        chans_idle(d);
        for (uint32_t i = 0; i < 3; ++i) g[i] = d.vrd32(d.scanout_vram + dp.indirect.vram + 4 * i);
    }
    if (!g[0] || !g[1] || !g[2]) return true;
    for (uint32_t& n : g) n = n > P::kMaxGroups ? P::kMaxGroups : n;
    const uint32_t* bs = st.cs_ir->local_size;
    const uint32_t threads = bs[0] * bs[1] * bs[2];
    if (!threads || threads > 1024 || bs[2] > 64) return nv::no(d, "workgroup size", threads);
    if (p->shared_bytes > d.chip->shared_max) return nv::no(d, "shared memory", p->shared_bytes);

    uint32_t aux[kAuxBytes / 4] = {};
    if (!storage_aux(d, *p, st.sbuf, P::kMaxStorageBufs, img, nimg, aux)) return false;
    bool tex_written = false;
    for (uint32_t u = 0; u < kTurMaxTex; ++u) {
        if (!(p->tex_mask >> u & 1)) continue;
        const P::TexBinding& tb = st.tex[kStageCs][u];
        if (!tb.bound()) return nv::no(d, "unbound texture unit", u);
        if (!tex_entry(d, kStageCs, u, tb, aux[kTurTexHandles / 4 + u], tex_written)) return false;
    }

    uint32_t cb_size[kCpCbUser]{}, user_bytes = 0;
    uint64_t cb_va[kCpCbUser]{};
    for (uint32_t b = 0; b < P::kMaxCbufs; ++b) {
        if (!(p->cbuf_mask >> b & 1)) continue;
        if (b >= kCpCbUser) return nv::no(d, "compute constant buffer slot", b + 1);
        const P::CBuf& cb = st.cb[kStageCs][b];
        if (cb.mem.size) {
            if (!nv::gf100::cb_bo(d, cb, kCbMax, cb_va[b], cb_size[b])) return false;
            continue;
        }
        if (!cb.cpu || !cb.bytes) return nv::no(d, "constant buffer source");
        cb_size[b] = static_cast<uint32_t>(nv::gf100::align_up(cb.bytes < kCbMax ? cb.bytes : kCbMax, 256));
        user_bytes += cb_size[b];
    }

    const uint64_t bytes = kQmdBytes + kAuxBytes + user_bytes;
    if (bytes > c.launch.seg_bytes()) return nv::no(d, "compute constants larger than a launch segment");
    uint64_t at;
    if (!c.launch.alloc(c.gr, bytes, 256, at)) return nv::no(d, "launch ring");
    const uint64_t qmd_va = kVmBase + at, aux_va = qmd_va + kQmdBytes;
    for (uint32_t i = 0; i < kAuxBytes / 4; ++i) *d.cpu32(at + kQmdBytes + i * 4) = abi::cpu_to_le32(aux[i]);
    uint64_t put = at + kQmdBytes + kAuxBytes;
    for (uint32_t b = 0; b < kCpCbUser; ++b) {
        if (!(p->cbuf_mask >> b & 1) || cb_va[b]) continue;
        const P::CBuf& cb = st.cb[kStageCs][b];
        const uint32_t n = cb.bytes < cb_size[b] ? cb.bytes : cb_size[b];
        for (uint32_t i = 0; i < cb_size[b]; i += 4) {
            uint32_t v = 0;
            if (i < n) __builtin_memcpy(&v, cb.cpu + i, i + 4 <= n ? 4 : n - i);
            *d.cpu32(put + i) = v;
        }
        cb_va[b] = kVmBase + put, put += cb_size[b];
    }

    QmdDesc qd;
    qd.v3_0 = d.chip->ampere();
    qd.program_va = c.code.va() + p->off;
    qd.grid[0] = g[0], qd.grid[1] = g[1], qd.grid[2] = g[2];
    qd.block[0] = bs[0], qd.block[1] = bs[1], qd.block[2] = bs[2];
    qd.shared_bytes = p->shared_bytes;
    qd.shared_max_bytes = d.chip->shared_max;
    qd.local_low_bytes = p->local_bytes;
    qd.crs_bytes = d.chip->ampere() ? 0 : kCrsBytes;
    qd.gprs = p->gprs;
    qd.barriers = p->barriers ? 1 : 0;
    qd.cb[0] = {true, aux_va, kAuxBytes};
    for (uint32_t b = 0; b < kCpCbUser; ++b)
        if (p->cbuf_mask >> b & 1) qd.cb[b + 1] = {true, cb_va[b], cb_size[b]};

    uint32_t q[kQmdWords];
    build_qmd(qd, q);
    for (uint32_t i = 0; i < kQmdWords; ++i) *d.cpu32(at + i * 4) = abi::cpu_to_le32(q[i]);

    serialize_if_busy(d);
    pipe_cs_invocations(d, uint64_t{g[0]} * g[1] * g[2] * threads);
    {
        Pb pb(c.gr, 8);
        if (!pb.ok()) return nv::no(d, "push buffer");
        pb.sq(kCp, cSendPcasA, static_cast<uint32_t>(qmd_va >> 8));
        pb.sq(kCp, d.chip->ampere() ? cSendSignalingPcas2B : cSendSignalingPcasB, kPcasInvalidateSchedule);
        pb.sq(kCp, cWaitForIdle, 0);
    }
    (void)tex_written;
    c.mem_dirty = c.tex_dirty = true;
    return true;
}

} // namespace fb::tur
