// NVIDIA GeForce FX (NV30, Rankine) to GeForce 7 (NV40, Curie): probe, instance memory and objects, PFIFO channel 0
// with its push buffer in video memory, REF_CNT fences, idle
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Chipsets per nouveau nvkm/engine/device/base.c; PGRAPH and PFIFO values of channel 0 without context switches per
// xf86-video-nv 2.1.24 nv_hw.c NVLoadStateExt, its PCI device groups mapped to chipsets as nouveau gr/nv40.c does;
// where nouveau's PGRAPH setup for 3D (gr/nv30.c, gr/nv40.c) differs, nouveau's, and its context of channel 0.

#include "drivers/nv-curie/curie_internal.h"

#include "common/klog.h"
#include "common/pci_client.h"
#include "drivers/nv-common/nv_tile.h"
#include "drivers/nv-common/pll.h"

#include "core/mem.h"

namespace fb::curie {

constinit CurieDev g_curie;

namespace {

constexpr nv::ChipOps kOpsNv30 = {
    .name = "nv30",
    .bar_flush = 0,
    .pll_map = nv::PllMap::kNv04,
    .rom_disp_check = false,
    .i2c_pad = false,
    .pll_prog = nv::pll_prog_nv04,
    .init_mmio = nullptr,
    .pre_nv50 = true,
};
constexpr nv::ChipOps kOpsNv40 = {
    .name = "nv40",
    .bar_flush = 0,
    .pll_map = nv::PllMap::kNv40,
    .rom_disp_check = false,
    .i2c_pad = false,
    .pll_prog = nv::pll_prog_nv04,
    .init_mmio = nullptr,
    .pre_nv50 = true,
};

struct Chip {
    uint8_t chipset;
    const char* name;
};
constexpr Chip kChips[] = {
    {0x30, "NV30"}, {0x31, "NV31"}, {0x34, "NV34"}, {0x35, "NV35"}, {0x36, "NV36"}, {0x40, "NV40"}, {0x41, "NV41"},
    {0x42, "NV42"}, {0x43, "NV43"}, {0x44, "NV44"}, {0x45, "NV45"}, {0x46, "G72"},  {0x47, "G70"},  {0x49, "G71"},
    {0x4a, "NV44A"}, {0x4b, "G73"}, {0x4c, "C61"},  {0x4e, "C51"},  {0x63, "C73"},  {0x67, "C67"},  {0x68, "C68"},
};

const Chip* chip_of(uint32_t chipset) {
    for (const Chip& c : kChips)
        if (c.chipset == chipset) return &c;
    return nullptr;
}

} // namespace

void sleep_ms(CurieDev* d, uint32_t ms) {
    if (d->ring) usr::sleep_ms(*d->ring, ms);
}
uint64_t now_us(CurieDev* d) { return d->ring ? usr::clock_us(*d->ring) : 0; }

uint64_t vram_usable(const CurieDev* d) { return d->usable; }

uint32_t ring_get(CurieDev* d) { return rd(d, kUser + kUserGet) >> 2; }
void ring_put(CurieDev* d, uint32_t words) {
    __atomic_thread_fence(__ATOMIC_SEQ_CST); // the push words leave the write-combining buffers first
    wr(d, kUser + kUserPut, words << 2);
    d->put = words, ++d->kicks;
}
void ring_word(CurieDev* d, uint32_t v) {
    d->base.pixels[(d->push_off >> 2) + d->cur++] = abi::cpu_to_le32(v);
    ++d->words;
}
uint32_t ring_words(const CurieDev*) { return kPushBytes / 4 - 1; } // the last word stays free for the jump back

bool engine_idle(CurieDev* d) { return ring_get(d) == d->put && !rd(d, kGrStatus); }

void lockup(CurieDev* d, const char* where) {
    ++d->lockups;
    d->dead = d->base.hw_lost = true;
    if (!d->ring) return;
    usr::KlogLine(*d->ring).s("[nv-curie] engine lockup ").s(where).s(": GET ").x(ring_get(d)).s(" PUT ").x(d->put).s(" PGRAPH status ")
        .x(rd(d, kGrStatus)).s(" intr ").x(rd(d, kGrIntr)).s(" PFIFO intr ").x(rd(d, kFifoIntr));
}

namespace {

void curie_flush(FbDev* self) { push_kick(dev_of(self)); }

void curie_status(FbDev* self, gpu::Vec<char>& out) {
    const CurieDev* d = dev_of(self);
    auto num = [&](const char* key, uint64_t v) {
        char s[24];
        int n = 0;
        do s[n++] = static_cast<char>('0' + v % 10), v /= 10;
        while (v);
        out.append(" ", 1), out.append(key, __builtin_strlen(key)), out.append("=", 1);
        while (n) out.append(&s[--n], 1);
    };
    num("kicks", d->kicks), num("words", d->words), num("fills", d->fills), num("blits", d->blits), num("lockups", d->lockups);
}

// REF_CNT of channel 0 (nouveau nv10_fence): the pusher stores the value once the methods before it passed PGRAPH. Channel
// 0 never leaves CACHE1, so its REF_CNT register holds it.
constexpr uint32_t kMthdRefCnt = 0x0050, kCache1RefCnt = 0x003248;

uint64_t curie_fence(FbDev* self) {
    CurieDev* d = dev_of(self);
    if (d->dead) return 0;
    push1(d, 0, kMthdRefCnt, ++d->fence_seq);
    push_kick(d);
    return d->fence_seq;
}

// Tokens before the 32-bit counter wrapped are older than half its range
bool curie_fence_passed(FbDev* self, uint64_t token) {
    CurieDev* d = dev_of(self);
    if (d->dead) return true;
    const uint32_t ref = rd(d, kCache1RefCnt);
    return static_cast<int32_t>(ref - static_cast<uint32_t>(token)) >= 0;
}

uint32_t obj_stride(const CurieDev* d) { return is_nv40(d) ? 32 : 16; }
uint32_t obj_at(const CurieDev* d, uint32_t i) {
    if (i == kObjVram) return kObjBase;
    return kObjBase + obj_stride(d) * (i == kObjPush ? kObjCount + 1 : i + 1);
}

// The objects as the X driver precomputes them, so that no method needs a software handler
void init_objects(CurieDev* d) {
    for (uint32_t at = kRamht; at < obj_at(d, kObjAll - 1) + obj_stride(d); at += 4) wr(d, kPramin + at, 0);
    const uint32_t dma = obj_at(d, kObjVram) >> 4;
    static constexpr uint32_t kCls[kObjCount] = {kClsSurf2d10, kClsRop, kClsPattern, kClsClip, kClsBlitSync, kClsGdi};
    for (uint32_t i = 0; i < kObjCount; ++i) {
        const bool mono = kCls[i] == kClsPattern || kCls[i] == kClsGdi; // little-endian monochrome patterns and glyphs
        const bool dma2d = kCls[i] == kClsSurf2d10 || kCls[i] == kClsBlitSync;
        uint32_t w[4];
        if (is_nv40(d)) w[0] = kObjFlags40 | kCls[i], w[1] = mono ? 0x02000000u : 0, w[2] = w[3] = dma2d ? dma : 0;
        else w[0] = kObjFlags30 | kCls[i], w[1] = mono ? 2u : 0, w[2] = dma2d ? dma * 0x10001u : 0, w[3] = 0;
        for (uint32_t k = 0; k < 4; ++k) wr(d, kPramin + obj_at(d, i) + 4 * k, w[k]);
        ramht_insert(d, kHandle + i, (is_nv40(d) ? kCtxGraph40 : kCtxValid | kCtxGraph04) | obj_at(d, i) >> 4);
    }
    const uint32_t vram_dma[4] = {kDmaDw0, d->vram - 1, kDmaRw, kDmaRw};
    const uint32_t push_dma[4] = {kDmaDw0 | 0x2u, kPushBytes - 1, d->push_off | kDmaRw, kDmaRw};
    for (uint32_t k = 0; k < 4; ++k) wr(d, kPramin + obj_at(d, kObjVram) + 4 * k, vram_dma[k]), wr(d, kPramin + obj_at(d, kObjPush) + 4 * k, push_dma[k]);
    // 3D: the engine object (class only, nouveau nv04/nv40_gr_object_bind), DMA objects by handle (usernv04.c)
    const uint32_t cls = !is_nv40(d) ? (d->chipset == 0x34 ? 0x0697u : d->chipset >= 0x35 ? 0x0497u : 0x0397u) : is_nv44(d) ? 0x4497u : 0x4097u;
    wr(d, kPramin + obj_at(d, kObj3d), cls);
    ramht_insert(d, kHandle + kObj3d, (is_nv40(d) ? kCtxGraph40 : kCtxValid | kCtxGraph04) | obj_at(d, kObj3d) >> 4);
    const uint32_t dma3d[4] = {kDmaInMemory | kDmaDw0, d->vram - 1, kDmaRw, kDmaRw};
    const uint32_t sem[4] = {kDmaInMemory | kDmaDw0 | (d->sem_off & 0xfffu) << 20, kSemBytes - 1, (d->sem_off & ~0xfffu) | kDmaRw, (d->sem_off & ~0xfffu) | kDmaRw};
    const uint32_t query[4] = {kDmaInMemory | kDmaDw0 | (d->query_off & 0xfffu) << 20, kQueryBytes - 1, (d->query_off & ~0xfffu) | kDmaRw,
                               (d->query_off & ~0xfffu) | kDmaRw};
    for (uint32_t k = 0; k < 4; ++k) {
        wr(d, kPramin + obj_at(d, kObjDma3d) + 4 * k, dma3d[k]), wr(d, kPramin + obj_at(d, kObjSem) + 4 * k, sem[k]);
        wr(d, kPramin + obj_at(d, kObjQuery) + 4 * k, query[k]);
    }
    for (uint32_t o = kObjDma3d; o <= kObjQuery; ++o) ramht_insert(d, kHandle + o, (is_nv40(d) ? 0 : kCtxValid) | obj_at(d, o) >> 4);
}

// Tile regions (nv_tile.h) all off; Z compression too
void init_tiles(CurieDev* d) {
    const nv::TileRegs t = nv::tile_regs(d->chipset);
    d->tile_regions = t.regions;
    for (uint32_t i = 0; i < t.regions; ++i) nv::tile_set(d, t, i, 0, 0, 0, 0);
}

// The NV4x context program first, no context loaded (nv40.c:295-300)
bool init_ctxprog(CurieDev* d) {
    gpu::Vec<uint32_t> prog;
    gpu::Vec<GrDef> defs;
    uint32_t words = 0;
    if (!nv40_grctx(d->chipset, prog, defs, words)) return false;
    wr(d, kGrCpIndex, 0);
    for (const uint32_t w : prog) wr(d, kGrCpData, w);
    wr(d, kGrCtxCur, 0);
    return true;
}

void init_pgraph(CurieDev* d) {
    const uint32_t c = d->chipset;
    if (is_nv40(d)) d->ctx_3d = init_ctxprog(d);
    else wr(d, kGrCtxTable, kGrCtxTableInst >> 4); // nv30.c:109
    wr(d, kGrDebug0, ~0u), wr(d, kGrDebug0, 0);
    wr(d, kGrIntrEn, 0), wr(d, kGrIntr, ~0u);
    wr(d, kGrCtxCtl, is_nv40(d) ? 0x10010100 : 0x10000100); // NV3x: no context valid, the first method loads channel 0's
    wr(d, kGrState, ~0u), wr(d, kGrFifo, 1);
    wr(d, kGrSurface, (rd(d, kGrSurface) & 0x0007ff00u) | 0x00020100u);
    if (is_nv40(d)) {
        wr(d, kGrDebug1, 0x401287c0), wr(d, kGrDebug3, 0xe0de8055), wr(d, kGrDebug4, 0x00008000); // nv40.c:308
        wr(d, kGrLimitViolPix, 0x00be3c5f);
        wr(d, 0x400bc4, rd(d, 0x400bc4) | 0x8000);
        if (uint32_t units = rd(d, kPmcUnits) & 0xff) wr(d, 0x405000, static_cast<uint32_t>(__builtin_ctz(units))); // first vertex unit
        if (c == 0x40) wr(d, 0x4009b0, 0x83280fff), wr(d, 0x4009b4, 0x000000a0);
        else wr(d, 0x400820, 0x83280eff), wr(d, 0x400824, 0x000000a0);
        switch (c) {
        case 0x40: case 0x45:
            wr(d, 0x4009b8, 0x0078e366), wr(d, 0x4009bc, 0x0000014c);
            wr(d, 0x10033c, rd(d, 0x10033c) & 0xffff7fffu);
            break;
        case 0x41: case 0x42: wr(d, 0x400828, 0x007596ff), wr(d, 0x40082c, 0x00000108); break;
        case 0x43: wr(d, 0x400828, 0x0072cb77), wr(d, 0x40082c, 0x00000108); break;
        case 0x47: case 0x49: case 0x4b: wr(d, 0x400828, 0x07830610), wr(d, 0x40082c, 0x0000016a); break;
        default: break;
        }
        if (is_nv44(d)) {
            // nv44_mc_init: the instance memory window of the NV44 kind ends at the top of video memory
            wr(d, 0x001700, rd(d, kPfbSize)), wr(d, 0x001704, 0), wr(d, 0x001708, 0), wr(d, 0x00170c, rd(d, kPfbSize));
            if (c != 0x63 && c != 0x68) wr(d, 0x400860, 0), wr(d, 0x400864, 0);
        }
        wr(d, 0x400b38, 0x2ffff800), wr(d, 0x400b3c, 0x00006000);
        // tiling (nv40.c:367-386)
        if (c == 0x44 || c == 0x4a) wr(d, 0x400bc4, 0x1003d888), wr(d, 0x400bbc, 0xb7a7b500);
        else if (c == 0x46) wr(d, 0x400bc4, 0x0000e024), wr(d, 0x400bbc, 0xb7a7b520);
        else if (c == 0x4c || c == 0x4e || c == 0x67) wr(d, 0x400bc4, 0x1003d888), wr(d, 0x400bbc, 0xb7a7b540);
        wr(d, 0x400220, 0x00001200);
    } else {
        // nv30.c:115-149
        wr(d, kGrDebug1, 0x401287c0), wr(d, 0x400890, 0x01b463ff), wr(d, kGrDebug3, 0xf2de0475), wr(d, kGrDebug4, 0x00008000);
        wr(d, kGrLimitViolPix, 0xf04bdff6);
        wr(d, 0x400b80, 0x1003d888), wr(d, 0x400b84, 0x0c000000), wr(d, 0x400098, 0), wr(d, 0x40009c, 0x0005ad00);
        wr(d, 0x400b88, 0x62ff00ff), wr(d, 0x4000a0, 0), wr(d, 0x4000a4, 0x00000008), wr(d, 0x4008a8, 0xb784a400);
        wr(d, 0x400ba0, 0x002f8685), wr(d, 0x400ba4, 0x00231f3f), wr(d, 0x4008a4, 0x40000020);
        if (c == 0x34) {
            static constexpr uint32_t kRdi34[][2] = {{0x00ea0004, 0x00200201}, {0x00ea0008, 0x00000008}, {0x00ea0000, 0x00000032}, {0x00e00004, 0x00000002}};
            for (const auto& r : kRdi34) wr(d, kGrRdiIndex, r[0]), wr(d, kGrRdiData, r[1]);
        }
        wr(d, 0x4000c0, 0x00000016), wr(d, 0x40075c, 0x00000001);
    }
    init_tiles(d);
    const uint32_t cfg0 = rd(d, kPfbCfg0), cfg1 = rd(d, kPfbCfg1);
    const uint32_t lim = static_cast<uint32_t>(d->bar1_size - 1); // nv40_gr_init: the size of the aperture
    if (c == 0x40 || !is_nv40(d)) {
        wr(d, 0x4009a4, cfg0), wr(d, 0x4009a8, cfg1);
        if (c == 0x40) wr(d, 0x4069a4, cfg0), wr(d, 0x4069a8, cfg1);
        else if (c != 0x34) wr(d, kGrRdiIndex, 0x00ea0000), wr(d, kGrRdiData, cfg0), wr(d, kGrRdiIndex, 0x00ea0004), wr(d, kGrRdiData, cfg1);
        wr(d, 0x400820, 0), wr(d, 0x400824, 0), wr(d, 0x400864, lim), wr(d, 0x400868, lim);
    } else {
        const bool df0 = c == 0x46 || c == 0x47 || c == 0x49 || c == 0x4b || c == 0x4c || (c & 0xf0) == 0x60; // nouveau gr/nv40.c
        if (df0) wr(d, 0x400df0, cfg0), wr(d, 0x400df4, cfg1);
        else wr(d, 0x4009f0, cfg0), wr(d, 0x4009f4, cfg1);
        wr(d, 0x4069f0, cfg0), wr(d, 0x4069f4, cfg1);
        wr(d, 0x400840, 0), wr(d, 0x400844, 0), wr(d, 0x4008a0, lim), wr(d, 0x4008a4, lim);
    }
    wr(d, 0x400b20, 0), wr(d, 0x400b04, ~0u);
    wr(d, kGrClipMinX, 0), wr(d, kGrClipMinY, 0), wr(d, kGrClipMaxX, 0x7fff), wr(d, kGrClipMaxY, 0x7fff);
}

// The image of channel 0's context with its initial values (grctx.cc). NV4x: the program loads it once (the transfer of
// nv40.c:92-127, the save, in the load direction) and PGRAPH holds it as current, as PFIFO's GRCTX_INST says; NV3x:
// the context table names it, the first method of channel 0 loads it.
bool init_grctx(CurieDev* d) {
    gpu::Vec<uint32_t> prog;
    gpu::Vec<GrDef> defs;
    uint32_t words = 0;
    if (is_nv40(d) ? !d->ctx_3d || !nv40_grctx(d->chipset, prog, defs, words) : !nv30_grctx(d->chipset, defs, words)) return false;
    if (kGrCtxInst + 4ull * words > kRaminTop) return false;
    for (uint32_t i = 0; i < words; ++i) wr(d, kPramin + kGrCtxInst + 4 * i, 0);
    for (const GrDef& g : defs) wr(d, kPramin + kGrCtxInst + 4 * g.word, g.value);
    const uint32_t inst = kGrCtxInst >> 4;
    if (!is_nv40(d)) {
        for (uint32_t i = 0; i < 32; ++i) wr(d, kPramin + kGrCtxTableInst + 4 * i, i ? 0 : inst);
        return true;
    }
    wr(d, kPramin + kGrCtxInst, inst); // nv40.c:85
    wr(d, kGrFifo, 0);
    wr(d, kGrCtxPointer, kGrCtxLoaded | inst), wr(d, kGrCtxNext, kGrCtxLoaded | inst);
    wr(d, kGrCpFlags, rd(d, kGrCpFlags) | kGrCpFlagLoad);
    wr(d, kGrCpXfer, rd(d, kGrCpXfer) | kGrCpXferCtx);
    const bool done = wait_for(d, [](CurieDev* x) { return !(rd(x, kGrCpStat) & 1); }, "context load");
    if (done && d->ring) usr::KlogLine(*d->ring).s("[nv-curie] PGRAPH context ").u(words * 4).s(" bytes, program ").u(static_cast<uint32_t>(prog.size())).s(" words");
    wr(d, kGrCtxCur, kGrCtxLoaded | inst);
    wr(d, kFifoGrCtx, inst);
    wr(d, kGrFifo, 1);
    return done;
}

// Objects bound to their subchannels and the 2D state that stays: plane mask pattern, raster operation
void init_channel(CurieDev* d) {
    for (uint32_t i = 0; i < kPushSkips; ++i) d->base.pixels[(d->push_off >> 2) + i] = 0;
    d->put = d->cur = kPushSkips, d->free = ring_words(d) - d->cur;
    d->s2d = nv04::State2d{};
    static constexpr uint32_t kBind[] = {kScSurf2d, kObjSurf2d, kScRop, kObjRop, kScPattern, kObjPattern, kScClip, kObjClip, kScBlit, kObjBlit, kScGdi, kObjGdi};
    for (uint32_t i = 0; i < sizeof(kBind) / sizeof(kBind[0]); i += 2) push1(d, kBind[i], kMthdObject, kHandle + kBind[i + 1]);
    push1(d, kScRop, kRopRop, kRopMasked);
    const uint32_t pat[] = {2, 0, 1, 0, ~0u, ~0u, ~0u}; // LE mono, 8x8, mono, colour 0, colour 1, all ones
    push(d, kScPattern, kPatMonoFmt, pat, 7);
    push1(d, kScGdi, kGdiMonoFmt, 2);
    push_kick(d);
}

} // namespace

void curie_wait_idle(FbDev* self) {
    CurieDev* d = dev_of(self);
    push_kick(d);
    (void)wait_for(d, engine_idle, "idle");
}

namespace {

// Engine, channel and hooks of a card whose chipset, memory and apertures are known
void init_card(CurieDev* d) {
    wr(d, kPmcIntrEn, 0);
    wr(d, kPmcEnable, 0xffff00ffu), wr(d, kPmcEnable, 0xffffffffu);
    wr(d, kPtimerIntrEn, 0), wr(d, kPtimerIntr, ~0u);
    if (d->chipset >= 0x41) nv::timer_init(d->mmio); // NV30 and NV40 keep the clock the VBIOS gave PTIMER
    init_objects(d);
    init_pgraph(d);
    d->ctx_3d = init_grctx(d);
    init_pfifo(d, obj_at(d, kObjPush) >> 4, is_nv40(d) ? kPush1Dma40 : kPush1Dma30, kFetch);
    init_channel(d);

    FbDev& b = d->base;
    b.vram_bytes = d->usable;
    b.hw_present = b.hw_2d_accel = true;
    b.hw_status = curie_status;
    b.hw_flush = curie_flush, b.hw_wait_idle = curie_wait_idle;
    b.hw_fence = curie_fence, b.hw_fence_passed = curie_fence_passed;
    b.scanout_align = 4096;
    b.depths = kDepth8 | kDepth15 | kDepth16 | kDepth32; // the CRTC scans no packed 24 bit pixels
    nv04::Hooks2d<CurieDev>::attach(b);
    if (d->ctx_3d) attach_3d(d);
    curie_wait_idle(&b); // the channel runs
}

} // namespace

// A card whose registers, aperture and chipset are known (the probe, the host test): memory, engine, display
bool open_card(CurieDev* d) {
    d->base.name = "nv-curie";
    d->ops = d->chipset >= 0x40 ? &kOpsNv40 : &kOpsNv30;
    d->crystal = nv::crystal_khz(d->mmio);
    d->vram = d->mmio.rd(kPfbSize) & 0xff000000u;
    d->vram_size = d->vram;
    if (d->vram < (16u << 20) || d->bar1_size < (16u << 20)) return false;
    // the push buffer and the cursor below the instance memory and within the aperture
    const uint64_t top = d->vram - kRaminTop < d->bar1_size ? d->vram - kRaminTop : d->bar1_size;
    d->push_off = static_cast<uint32_t>(top - kPushBytes) & ~4095u;
    d->cursor_off = (d->push_off - kCursorBytes) & ~2047u;
    d->sem_off = (d->cursor_off - kSemBytes) & ~4095u;
    d->query_off = (d->sem_off - kQueryBytes) & ~4095u;
    d->fp_off = (d->query_off - kFpArenaBytes) & ~4095u;
    d->usable = d->fp_off;
    d->base.pixels = reinterpret_cast<volatile uint32_t*>(d->bar1);
    if (d->ring) usr::KlogLine(*d->ring).s("[nv-curie] ").u(d->vram >> 20).s(" MB, crystal ").u(d->crystal).s(" kHz");
    init_card(d);
    return display_init(d);
}

} // namespace fb::curie

namespace fb {
using namespace curie;

// GeForce FX (NV3x), GeForce 6 and 7 (NV4x, G7x) and their IGPs; others return nullptr
FbDev* probe_nv_curie_pci(abi::IoRing& ring, const abi::PciDevInfo& p) {
    const uintptr_t regs = abi::pci_bar_va(p, 0), fb_va = abi::pci_bar_va(p, 1);
    if (!regs || !fb_va || p.bar[0].map_size < (16u << 20)) return nullptr;
    const nv::Mmio m(reinterpret_cast<volatile uint32_t*>(regs));
    // the GPU stays little-endian: big-endian hosts swap each access (nouveau switches it to the host's order instead)
    if (m.rd(kPmcBoot1)) m.wr(kPmcBoot1, 0);
    const uint32_t boot0 = m.rd(kPmcBoot0);
    const uint32_t chipset = boot0 & 0x1f000000u ? (boot0 & 0x1ff00000u) >> 20 : 0;
    const Chip* chip = chip_of(chipset);
    if (!chip) return nullptr;
    CurieDev& d = g_curie;
    d.~CurieDev();
    new (&d) CurieDev(); // a card before this one may have failed half way
    d.ring = &ring, d.sys.init(&ring);
    d.mmio = m;
    d.chipset = chipset, d.pci_device = p.device;
    d.bar1 = reinterpret_cast<volatile uint8_t*>(fb_va), d.bar1_size = p.bar[1].map_size;
    usr::KlogLine(ring).s("[nv-curie] ").s(chip->name).s(" (").x(p.device, 4).s("), aperture ").u(static_cast<uint32_t>(d.bar1_size >> 20)).s(" MB");
    if (!open_card(&d)) return nullptr;
    return &d.base;
}

} // namespace fb
