// Host test for the NVIDIA Tesla driver: probe, VM/BAR, PFIFO channel, PGRAPH ctxprog (vs. nouveau ctxnv50.c),
// 2D fill/blit/SIFC, M2MF and 3D clears/draws executed by a PFIFO method-stream simulator that walks the driver's
// page tables and objects
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/nv-common/g80_state.h"
#include "fmt_req.h"
#include "drivers/nv-tesla/accel.h"
#include "drivers/nv-tesla/nvt.h"
#include "abi/ring.h"
#include "core/mem.h"
#include "core/pipe.h"
#include "core/shader/glsl.h"
#include "../g80-test/sim.h"
#include "core/shader/spirv.h"
#include "vksuite/shaders.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <algorithm>
#include <map>
#include <string>
#include <vector>

using namespace fb::nvt;
using fb::FbDev;

extern "C" char __user_image_end[1];
char __user_image_end[1];
namespace fb::nvt {
void stage_alloc(Device& d);
}
// Z32_S8_X24_MS1 storage type and window (nvt.h of builds with Z32F_S8X24 zeta copies)
constexpr uint32_t kSimKindZ32S8 = 0x60;
constexpr uint64_t kSimVmZ32S8Base = 0x2c00000000ull;

static int g_pass = 0, g_fail = 0;
#define CHECK(c, ...)                                                                                                  \
    do {                                                                                                               \
        if (c) {                                                                                                       \
            ++g_pass;                                                                                                  \
        } else {                                                                                                       \
            ++g_fail;                                                                                                  \
            std::printf("FAIL %s:%d: %s: ", __FILE__, __LINE__, #c);                                                   \
            std::printf(__VA_ARGS__);                                                                                  \
            std::printf("\n");                                                                                         \
        }                                                                                                              \
    } while (0)

// nouveau ctxnv50.c built verbatim against tests/host/nvt-test/shim (ref_ctxnv50.c).
extern "C" {
struct nvkm_ram {
    int type;
};
struct nvkm_fb {
    nvkm_ram* ram;
};
struct nvkm_device {
    int chipset;
    nvkm_fb* fb;
    uint32_t units;
    uint32_t* prog;
    uint32_t prog_len;
};
struct nvkm_gpuobj {
    uint32_t* data;
    uint32_t words;
};
int nv50_grctx_init(nvkm_device* device, uint32_t* size);
void nv50_grctx_fill(nvkm_device* device, nvkm_gpuobj* mem);
}

// ---------------------------------------------------------------------------------------------------------------
// Register, VRAM, PFIFO and 2D simulator

struct Sim {
    std::vector<uint32_t> regs = std::vector<uint32_t>(0x1000000 / 4, 0);
    std::vector<uint8_t> vram;
    uint64_t t = 1000, stolen = 0;
    uint32_t chipset = 0, units = 0, pd_offset = 0;
    uint32_t gp_get = 0, fills = 0, block_fills = 0, blits = 0, refs = 0, bad = 0, kicks = 0, sifcs = 0;
    uint32_t clears = 0, zclears = 0, zeta_dropped = 0, draws = 0, depth_draws = 0, m2mf = 0, block_blits = 0;
    uint32_t conv_blits = 0, box_blits = 0, wide_blits = 0, sifcs16 = 0, indexed_draws = 0, odd_pitch_2d = 0;
    // Stand-in sample counter: each draw with SAMPLECNT_ENABLE adds kSimSamples (no rasterizer here)
    static constexpr uint32_t kSimSamples = 64;
    uint32_t samples = 0, counted_clears = 0, reports = 0;
    // Stand-in PTIMER: each draw takes kSimDrawNs
    static constexpr uint64_t kSimDrawNs = 0x100000123ull;
    uint64_t sim_ns = 0x7fffff00ull;
    uint32_t time_reports = 0;
    uint64_t prims = 0;     // primitives of the draws, as the PRIMITIVES_GENERATED counter
    uint64_t vertices = 0;  // vertices of the draws, as the VFETCH VERTICES counter
    uint32_t stat_reports = 0;
    uint32_t prim_reports = 0, gp_draws = 0, layered_draws = 0;
    uint32_t long_left = 0, long_subc = 0, long_mthd = 0; // NV50_FIFO_PKHDR_L data still to come from IB entries
    uint32_t idx_skip = 0, idx_left = 0, cb_ptr = 0;
    std::vector<uint32_t> idx, last_idx;  // indices of the open and of the last indexed draw
    std::map<uint32_t, uint32_t> cb;      // constant buffer words: buffer << 16 | word
    uint64_t sifc_px = 0;    // pixels/bytes consumed by a non-bitmap SIFC since its setup
    uint64_t sifc_bit = 0;   // bitmap bits consumed since the last SIFC setup
    int sifc_order = 0;      // data word byte order: 0 first byte in 7:0, 1 in 31:24, 2 neither (bits reversed)
    uint32_t cp_reject = 0; // COMPUTE method answered with a DATA_ERROR
    bool inject_gr_error = false, stall = false; // stall: the channel stops consuming the GPFIFO
    uint64_t trickle_ns = 0, trickle_at = 0;      // while stalled, one GPFIFO entry runs per trickle_ns (a lagging GPU)
    uint32_t run_max = ~0u;
    uint32_t subc_class[8]{};
    std::map<uint32_t, uint32_t> st; // 2D method state
    std::map<uint32_t, uint32_t> st3, stm; // 3D and M2MF method state
    std::map<uint32_t, uint32_t> stc;      // COMPUTE method state
    uint32_t launches = 0, cp_groups = 0, cp_cb_ptr = 0;
    std::map<uint32_t, uint64_t> cp_def;   // COMPUTE CB_DEF: VA << 16 | SIZE
    std::map<uint32_t, uint32_t> cp_prog;  // COMPUTE SET_PROGRAM_CB by slot
    std::string cp_err;
    std::vector<uint32_t> prog;      // ctxprog uploads through 0x400328
    const char* why = "";

    std::vector<uint8_t>* sys = nullptr; // system memory pages behind aperture 2 PTEs, from sys_base
    uint64_t sys_base = 0;
    uint32_t sys_writes = 0;
    uint64_t sys_reads = 0, methods = 0; // engine bytes read from system memory, method words
    uint64_t mhash = 1469598103934665603ull; // FNV-1a over subchannel, method and data of every method word
    uint32_t fence_reports = 0;          // SHORT QUERY_GET sequence reports
    uint32_t cb_flushes = 0;             // CODE_CB_FLUSH
    uint32_t tex_inval = 0;              // TEX_CACHE_CTL
    uint32_t draws_unserialized = 0, tex_inval_early = 0; // 3D draws since SERIALIZE; TEX_CACHE_CTL behind such draws
    std::vector<std::vector<uint32_t>> begins; // RT_FORMAT 0, BLEND_ENABLE 0, FRAG_COLOR_CLAMP, BLEND_COLOR r/g, SCISSOR 0 at VERTEX_BEGIN
    std::map<uint32_t, uint64_t> cb_def; // CB_DEF buffer: VA << 16 | SIZE
    std::map<uint32_t, uint32_t> gr_tic, gr_tsc; // BIND_TIC / BIND_TSC data by hw stage << 8 | slot
    uint32_t vb_total = 0;               // VB_FIRST vertices since VERTEX_BEGIN
    uint32_t adj_draws = 0, adj_vertices = 0;
    std::vector<uint32_t> edge_trace;    // EDGEFLAG values and VB_FIRST ranges (first << 16 | count) in order
    std::map<uint32_t, uint32_t> prog_cb;
    std::map<uint32_t, uint32_t> cp_tic, cp_tsc; // COMPUTE BIND_TIC / BIND_TSC by unit // SET_PROGRAM_CB by program << 4 | slot
    static constexpr uint64_t kSysTag = 1ull << 62; // translate() result in system memory
    explicit Sim(uint64_t vram_bytes) : vram(vram_bytes, 0) {}
    uint32_t& r(uint32_t reg) { return regs[reg >> 2]; }
    uint32_t v32(uint64_t a) {
        if (a & kSysTag) {
            const uint64_t o = (a & ~kSysTag) - sys_base;
            if (!sys || o > sys->size() - 4) return bad++, why = "sysmem read out of range", 0;
            uint32_t v;
            std::memcpy(&v, &(*sys)[o], 4);
            sys_reads += 4;
            return v;
        }
        if (a > vram.size() - 4) return bad++, why = "vram read out of range", 0;
        uint32_t v;
        std::memcpy(&v, &vram[a], 4);
        return v;
    }
    void w32v(uint64_t a, uint32_t v) {
        if (a & kSysTag) {
            const uint64_t o = (a & ~kSysTag) - sys_base;
            if (!sys || o > sys->size() - 4) {
                ++bad, why = "sysmem write out of range";
                return;
            }
            ++sys_writes;
            std::memcpy(&(*sys)[o], &v, 4);
            return;
        }
        if (a > vram.size() - 4) {
            ++bad, why = "vram write out of range";
            return;
        }
        std::memcpy(&vram[a], &v, 4);
    }
    // Byte at a translate() result in VRAM or system memory, nullptr out of range
    uint8_t* byte_at(uint64_t a) {
        if (a & kSysTag) {
            const uint64_t o = (a & ~kSysTag) - sys_base;
            return sys && o < sys->size() ? &(*sys)[o] : nullptr;
        }
        return a < vram.size() ? &vram[a] : nullptr;
    }
    uint64_t v64(uint64_t a) { return v32(a) | uint64_t{v32(a + 4)} << 32; }

    static constexpr uint32_t kAnyBlock = ~0u; // 2D copies reach colour and zeta storage types
    static constexpr uint32_t kAnyM2mf = ~1u;  // M2MF also reaches the multisampled zeta types
    uint32_t last_kind = 0; // storage type of the last VRAM translation
    uint32_t rt_zeta_draws = 0; // colour targets bound on zeta storage types
    // nv50 MMU: PDE 64 KiB pages (0x1), PTE valid, aperture 0 VRAM / 3 stolen system memory, storage type 46:40.
    // Storage type of a VRAM page, ~0 if unmapped
    uint32_t pte_kind(uint64_t va) {
        const uint64_t pde = v64(inst() + pd_offset + (va >> 29) * 8);
        if ((pde & 0xf) != 0x1) return ~0u;
        const uint64_t pte = v64((pde & 0xfffffff000ull) + ((va & ((1u << 29) - 1)) >> 16) * 8);
        return pte & 1 ? static_cast<uint32_t>(pte >> 40) : ~0u;
    }
    uint64_t translate(uint64_t inst, uint64_t va, uint32_t kind = 0) {
        const uint64_t pde = v64(inst + pd_offset + (va >> 29) * 8);
        // 4 KiB page table of 64 KiB (0x63): system memory pages, linear storage type
        if ((pde & 0xff) == 0x63) {
            if (((va & ((1u << 29) - 1)) >> 12) >= 0x10000 / 8) return bad++, why = "beyond the 4 KiB page table", ~0ull;
            const uint64_t pte = v64((pde & 0xfffffff000ull) + ((va & ((1u << 29) - 1)) >> 12) * 8);
            if (!(pte & 1) || (pte >> 40) || ((pte >> 4) & 3) != 2 || kind) return bad++, why = "sys pte", ~0ull;
            return ((pte & 0xfffffff000ull) + (va & 0xfff)) | kSysTag;
        }
        if ((pde & 0xf) != 0x1) return bad++, why = "pde not a 64 KiB VRAM page table", ~0ull;
        const uint64_t pte = v64((pde & 0xfffffff000ull) + ((va & ((1u << 29) - 1)) >> 16) * 8);
        const uint32_t k = static_cast<uint32_t>(pte >> 40);
        last_kind = k;
        const bool any = k == kKindBlockLinear || k == kKindBlockLinear128 || k == kKindZ24S8 || k == kKindZ32 || k == kKindZ32S8;
        const bool zms = (k > kKindZ24S8 && k <= kKindZ24S8 + 3) || (k > kKindZ32 && k <= kKindZ32 + 3) ||
                         (k > kKindZ32S8 && k <= kKindZ32S8 + 3);
        if (!(pte & 1) || (kind == kAnyBlock ? !any : kind == kAnyM2mf ? !any && !zms : k != kind))
            return bad++, why = "pte invalid or wrong storage type", ~0ull;
        uint64_t pa = (pte & 0xffffff0000ull) + (va & 0xffff);
        const uint32_t aper = (pte >> 4) & 3;
        if (aper == 3 && stolen) pa -= stolen;
        else if (aper != 0) return bad++, why = "pte aperture", ~0ull;
        return pa;
    }

    // Channel 1 state as PFIFO finds it: 0x2600 -> RAMFC -> instance, IB, RAMHT.
    uint64_t ramfc() {
        const uint32_t v = r(0x2600 + 4);
        if (!(v & 0x80000000u)) return bad++, why = "channel not started", 0;
        return chipset == 0x50 ? uint64_t{v & 0x7fffffffu} << 12 : uint64_t{v & 0x7fffffffu} << 8;
    }
    uint64_t inst() {
        const uint64_t fc = ramfc();
        return chipset == 0x50 ? fc : uint64_t{v32(fc + 0x98)} << 12;
    }
    // RAMHT lookup (nvkm_ramht_hash) returning the object address and engine.
    uint64_t object(uint32_t handle, uint32_t& engn) {
        const uint64_t fc = ramfc(), in = inst();
        const uint32_t w = v32(fc + 0x80), bits = 9 + ((w >> 27) & 0x1f);
        const uint64_t ht = in + (uint64_t{w & 0x00ffffff} << 4);
        uint32_t hash = 0;
        for (uint32_t h = handle; h; h >>= bits) hash ^= h & ((1u << bits) - 1);
        hash ^= 1u << (bits - 4);
        for (uint32_t i = 0, n = 1u << bits; i < n; ++i, hash = (hash + 1) % n) {
            if (v32(ht + hash * 8) != handle) continue;
            const uint32_t ctx = v32(ht + hash * 8 + 4);
            engn = ctx >> 20;
            return in + (uint64_t{ctx & 0xfffff} << 4);
        }
        return bad++, why = "handle not in RAMHT", 0;
    }
    bool vm_ctxdma(uint32_t handle) {
        uint32_t e = 0;
        const uint64_t o = object(handle, e);
        return e == 0 && v32(o) == 0x7fc0003d && v32(o + 4) == 0xffffffff && v32(o + 8) == 0 &&
               v32(o + 12) == 0xff000000;
    }

    void exec_fill() {
        if (st[0x200] != 0xcf || st[0x580] != 4 || st[0x584] != 0xcf || !vm_ctxdma(st[0x184])) {
            ++bad, why = "fill state";
            return;
        }
        for (uint32_t y = st[0x604]; y < st[0x60c]; ++y)
            for (uint32_t x = st[0x600]; x < st[0x608]; ++x) w32v(surf2d(0x200, x, y), st[0x588]);
        ++fills;
        block_fills += !st[0x204];
    }
    static uint32_t fmt_bpp(uint32_t f) {
        return f == 0xe8 || f == 0xe9 || f == 0xee ? 2 : f == 0xf3 ? 1 : f == 0xc0 ? 16 : f == 0xca ? 8 : 4;
    }
    // Byte offset in a block-linear surface of pitch bytes (envytools g80-surface): GOBs of 64 bytes x 4 rows stored
    // row by row, blocks of 1 << (tile 7:4) GOBs high one GOB wide, in rows of pitch / 64 blocks. GOB depth 1 only.
    static uint64_t bl_off(uint32_t xb, uint32_t y, uint32_t pitch, uint32_t tile) {
        const uint32_t ty = tile >> 4 & 0xf, bh = 4u << ty;
        return (uint64_t{y / bh} * (pitch / 64) + xb / 64) * (256u << ty) + (y % bh) / 4 * 256 + (y % 4) * 64 + xb % 64;
    }
    // Texel (x, y) of a block-linear surface w texels wide
    static uint64_t blk_px(uint32_t x, uint32_t y, uint32_t w, uint32_t bpp = 4, uint32_t tile = 0) {
        return bl_off(x * bpp, y, (w * bpp + 63) & ~63u, tile);
    }
    static bool tile_ok(uint32_t tile) { return !(tile & ~0xf0u) && (tile >> 4) <= 5; }
    uint32_t tiles_seen = 0; // block-linear accesses with GOB heights above 1
    // 2D surface at 0x200 (DST) or 0x230 (SRC): pitch, or block-linear (tile mode, depth 1, layer 0) through a
    // block-linear storage type; its pitch is the width in bytes aligned to 64.
    uint64_t surf2d(uint32_t base, uint32_t x, uint32_t y) {
        const uint64_t va = uint64_t{st[base + 0x20]} << 32 | st[base + 0x24];
        // Pitch surfaces outside the 64-byte pitches of Mesa's nv50 linear layouts, which the driver avoids
        if (st[base + 4] && (st[base + 0x14] & 63)) ++odd_pitch_2d;
        if (st[base + 4]) return translate(inst(), va + y * uint64_t{st[base + 0x14]} + x * uint64_t{fmt_bpp(st[base])});
        if (!tile_ok(st[base + 8]) || st[base + 0xc] != 1 || st[base + 0x10] || x >= st[base + 0x18] || y >= st[base + 0x1c])
            return bad++, why = "block-linear 2D surface", ~0ull;
        const uint32_t bpp = fmt_bpp(st[base]), pitch = (st[base + 0x18] * bpp + 63) & ~63u;
        tiles_seen += st[base + 8] != 0;
        const uint64_t pa = translate(inst(), va + bl_off(x * bpp, y, pitch, st[base + 8]), kAnyBlock);
        // the G86 traps (PROP) on 2D surfaces in ZF32_X24S8 pages
        if (pa != ~0ull && last_kind == kKindZ32S8) return bad++, why = "2D surface in ZF32_X24S8 pages", ~0ull;
        return pa;
    }
    // ARGB8888 <-> BGRA8 / B5G6R5 / BGR5_A1 texels (truncating packs, replicating unpacks)
    uint32_t rd_px(uint32_t base, uint32_t x, uint32_t y) {
        const uint32_t f = st[base];
        if (f == 0xcf) return v32(surf2d(base, x, y));
        const uint64_t a = surf2d(base, x, y);
        if (a > vram.size() - 2) return bad++, why = "2d texel read out of range", 0;
        uint16_t t;
        std::memcpy(&t, &vram[a], 2);
        auto x5 = [](uint32_t v) { return (v << 3) | (v >> 2); };
        if (f == 0xe8) return 0xff000000u | x5(t >> 11) << 16 | ((t >> 5 & 63u) << 2 | (t >> 9 & 3u)) << 8 | x5(t & 31u);
        return (t & 0x8000u ? 0xff000000u : 0u) | x5(t >> 10 & 31u) << 16 | x5(t >> 5 & 31u) << 8 | x5(t & 31u);
    }
    void wr_px(uint32_t base, uint32_t x, uint32_t y, uint32_t c) {
        const uint32_t f = st[base];
        if (f == 0xcf) return w32v(surf2d(base, x, y), c);
        const uint64_t a = surf2d(base, x, y);
        if (a > vram.size() - 2) return void(bad++), void(why = "2d texel write out of range");
        const uint16_t t = static_cast<uint16_t>(f == 0xe8 ? (c >> 19 & 31u) << 11 | (c >> 10 & 63u) << 5 | (c >> 3 & 31u)
                                                           : (c >> 31) << 15 | (c >> 19 & 31u) << 10 | (c >> 11 & 31u) << 5 | (c >> 3 & 31u));
        std::memcpy(&vram[a], &t, 2);
    }
    // Pixel-by-pixel forward copy: an overlapping blit the driver failed to split shows up as corruption.
    // Positions address texel centres (G86 piglit: a 2:1 bilinear blit from origin 0 copies texel 2x, an 80 to 160
    // point-sampled stretch reads texel 80 at pixel 159): nearest rounds, bilinear blends the texels around a position.
    void exec_blit() {
        auto fmt_ok = [](uint32_t f) { return f == 0xcf || f == 0xe8 || f == 0xe9; };
        auto fix = [&](uint32_t m) { return static_cast<int64_t>(static_cast<uint64_t>(st[m + 4]) << 32 | st[m]); };
        const int64_t du = fix(0x8c0), dv = fix(0x8c8), ox = fix(0x8d0), oy = fix(0x8d8);
        const uint32_t ctl = st[0x88c];
        const bool box = ctl == 0x10;
        // RGBA32_FLOAT: unscaled raw copies only (16 bytes a texel; the block surface through BLOCKLINEAR_128)
        if (st[0x200] == 0xc0 && st[0x230] == 0xc0 && !ctl && du == 1ll << 32 && dv == 1ll << 32 && vm_ctxdma(st[0x184]) &&
            vm_ctxdma(st[0x188])) {
            for (uint32_t y = 0; y < st[0x8bc]; ++y)
                for (uint32_t x = 0; x < st[0x8b8]; ++x) {
                    const uint64_t sa = surf2d(0x230, static_cast<uint32_t>(ox >> 32) + x, static_cast<uint32_t>(oy >> 32) + y);
                    const uint64_t da = surf2d(0x200, st[0x8b0] + x, st[0x8b4] + y);
                    for (uint32_t k = 0; k < 16; k += 4) w32v(da + k, v32(sa + k));
                }
            ++blits, ++wide_blits;
            block_blits += !st[0x204] || !st[0x234];
            return;
        }
        if (!fmt_ok(st[0x200]) || !fmt_ok(st[0x230]) || (ctl != 0 && !box) || !vm_ctxdma(st[0x184]) ||
            !vm_ctxdma(st[0x188])) {
            ++bad, why = "blit state";
            return;
        }
        const uint32_t sw = st[0x248] ? st[0x248] : ~0u, sh = st[0x24c] ? st[0x24c] : ~0u; // source surface size
        for (uint32_t y = 0; y < st[0x8bc]; ++y)
            for (uint32_t x = 0; x < st[0x8b8]; ++x) {
                const int64_t px = ox + du * x, py = oy + dv * y;
                if (px < 0 || py < 0) return void(++bad), void(why = "blit position below texel 0");
                uint32_t c = 0;
                if (!box) {
                    c = rd_px(0x230, static_cast<uint32_t>((px + 0x80000000ll) >> 32), static_cast<uint32_t>((py + 0x80000000ll) >> 32));
                } else {
                    const uint32_t x0 = static_cast<uint32_t>(px >> 32), y0 = static_cast<uint32_t>(py >> 32);
                    const uint32_t fx = static_cast<uint32_t>(px >> 24) & 255u, fy = static_cast<uint32_t>(py >> 24) & 255u;
                    const uint32_t x1 = x0 + 1 < sw ? x0 + 1 : x0, y1 = y0 + 1 < sh ? y0 + 1 : y0;
                    const uint32_t p[4] = {rd_px(0x230, x0, y0), rd_px(0x230, x1, y0), rd_px(0x230, x0, y1), rd_px(0x230, x1, y1)};
                    const uint32_t w[4] = {(256 - fx) * (256 - fy), fx * (256 - fy), (256 - fx) * fy, fx * fy};
                    for (uint32_t sh8 = 0; sh8 < 32; sh8 += 8) {
                        uint32_t a = 0;
                        for (uint32_t k = 0; k < 4; ++k) a += (p[k] >> sh8 & 255u) * w[k];
                        c |= (a >> 16) << sh8;
                    }
                }
                wr_px(0x200, st[0x8b0] + x, st[0x8b4] + y, c);
            }
        ++blits;
        block_blits += !st[0x204] || !st[0x234];
        conv_blits += st[0x200] != st[0x230];
        box_blits += box;
    }
    // Non-bitmap SIFC: BGRA8 pixels one per word, R16 texels two per word (first in 15:0), or R8 bytes four per
    // word (Mesa nv50_sifc_linear_u8).
    void exec_sifc_px(uint32_t data) {
        const uint32_t fmt = st[0x804], w = st[0x838], h = st[0x83c];
        if (fmt == 0xee) return exec_sifc_r16(data, w, h);
        if (st[0x200] != fmt || st[0x204] != 1 || (fmt != 0xcf && fmt != 0xf3) || st[0x840] || st[0x844] != 1 ||
            st[0x848] || st[0x84c] != 1 || st[0x850] || st[0x858] || !vm_ctxdma(st[0x184])) {
            ++bad, why = "sifc pixel state";
            return;
        }
        const uint64_t va = uint64_t{st[0x220]} << 32 | st[0x224], in = inst();
        for (uint32_t k = 0; k < (fmt == 0xcf ? 1u : 4u); ++k, ++sifc_px) {
            const uint64_t row = sifc_px / w, col = sifc_px % w;
            if (row >= h) continue;
            const uint64_t a = va + (st[0x85c] + row) * uint64_t{st[0x214]} + (st[0x854] + col) * (fmt == 0xcf ? 4 : 1);
            if (fmt == 0xcf) {
                w32v(translate(in, a), data);
            } else {
                const uint64_t pa = translate(in, a);
                if (pa < vram.size()) vram[pa] = static_cast<uint8_t>(data >> (8 * k));
                else ++bad, why = "sifc byte out of range";
            }
        }
    }
    void exec_sifc_r16(uint32_t data, uint32_t w, uint32_t h) {
        if (st[0x200] != 0xee || st[0x204] != 1 || st[0x840] || st[0x844] != 1 || st[0x848] || st[0x84c] != 1 ||
            st[0x850] || st[0x858] || !vm_ctxdma(st[0x184])) {
            ++bad, why = "sifc r16 state";
            return;
        }
        const uint64_t va = uint64_t{st[0x220]} << 32 | st[0x224], in = inst();
        for (uint32_t k = 0; k < 2; ++k, ++sifc_px) {
            const uint64_t row = sifc_px / w, col = sifc_px % w;
            if (row >= h) continue;
            const uint64_t pa = translate(in, va + (st[0x85c] + row) * uint64_t{st[0x214]} + (st[0x854] + col) * 2);
            if (pa > vram.size() - 2) {
                ++bad, why = "sifc r16 out of range";
                continue;
            }
            const uint16_t t = static_cast<uint16_t>(data >> (16 * k));
            std::memcpy(&vram[pa], &t, 2);
        }
        ++sifcs16;
    }
    // M2MF copy, executed on BUF_NOTIFY. Block-linear sides (LINEAR_IN/OUT 0, tile mode, one slice): TILING_PITCH
    // bytes wide in whole GOBs, addressed from TILING_POSITION.
    void exec_m2mf() {
        const bool tin = stm[0x200] == 0, tout = stm[0x21c] == 0;
        if ((stm[0x200] > 1) || (stm[0x21c] > 1) || !stm[0x320] || stm[0x324] != 0x101 ||
            (tin && (!tile_ok(stm[0x204]) || stm[0x210] != 1 || stm[0x214])) ||
            (tout && (!tile_ok(stm[0x220]) || stm[0x22c] != 1 || stm[0x230]))) {
            ++bad, why = "m2mf state";
            return;
        }
        tiles_seen += (tin && stm[0x204]) || (tout && stm[0x220]);
        const uint64_t s = uint64_t{stm[0x238]} << 32 | stm[0x30c], t = uint64_t{stm[0x23c]} << 32 | stm[0x310];
        auto at = [&](bool tiled, uint64_t base, uint32_t pitch, uint32_t pt, uint32_t pos, uint32_t th, uint32_t tile,
                      uint32_t l, uint32_t i) {
            if (!tiled) return base + uint64_t{l} * pitch + i;
            const uint32_t x = (pos & 0xffff) + i, y = (pos >> 16) + l;
            if (x >= pt || y >= th) return ~uint64_t{0};
            return base + bl_off(x, y, (pt + 63) & ~63u, tile);
        };
        // Lines of LINE_LENGTH_IN bytes, PITCH_IN/PITCH_OUT apart; either side in VRAM or system memory
        for (uint32_t l = 0; l < stm[0x320]; ++l)
            for (uint32_t i = 0; i < stm[0x31c]; ++i) {
                const uint64_t sa = at(tin, s, stm[0x314], stm[0x208], stm[0x218], stm[0x20c], stm[0x204], l, i);
                const uint64_t da = at(tout, t, stm[0x318], stm[0x224], stm[0x234], stm[0x228], stm[0x220], l, i);
                if (sa == ~uint64_t{0} || da == ~uint64_t{0}) return void(++bad), void(why = "m2mf tiled position");
                uint8_t* src = byte_at(translate(inst(), sa, tin ? kAnyM2mf : 0));
                uint8_t* dst = byte_at(translate(inst(), da, tout ? kAnyM2mf : 0));
                if (!src || !dst) return void(++bad), void(why = "m2mf address");
                sys_reads += src < vram.data() || src >= vram.data() + vram.size();
                *dst = *src;
            }
        ++m2mf;
    }
    static float f32(uint32_t u) {
        float f;
        std::memcpy(&f, &u, 4);
        return f;
    }
    static uint32_t unorm(float f, uint32_t max) {
        return f <= 0 ? 0 : f >= 1 ? max : static_cast<uint32_t>(f * static_cast<float>(max) + 0.5f);
    }
    bool rt_linear(uint32_t i = 0) { return st3[0x1240 + 8 * i] & 0x80000000u; }
    // R8 and R8G8 targets hold 1- and 2-byte texels
    static uint32_t rt_bpp(uint32_t f) { return f == 0xf3 ? 1 : f == 0xea ? 2 : 4; }
    // Texel bytes of an RT format, as the driver's format table has them
    static uint32_t rt_bytes(uint32_t f) {
        for (uint32_t i = 1; i < static_cast<uint32_t>(abi::PipeFmt::kCount); ++i)
            if (fb::nv::g80::rt_fmt(static_cast<abi::PipeFmt>(i)) == f) return gpu::pipe::fmt_info(static_cast<abi::PipeFmt>(i)).bytes;
        return 4;
    }
    // RT i address of a pixel: pitch (storage type 0) or block-linear (0x70; RT_HORIZ texels, the pitch their bytes
    // aligned to 64; tile mode in RT_ADDRESS word 3). Layered targets: RT_ARRAY_MODE layers, layer l at
    // RT_ADDRESS + l * (RT_LAYER_STRIDE << 2)
    uint64_t rt_px(uint32_t x, uint32_t y, uint32_t i = 0, uint32_t layer = 0) {
        const uint32_t a = 0x200 + 0x20 * i, hz = 0x1240 + 8 * i;
        const uint64_t va = uint64_t{st3[a]} << 32 | st3[a + 4];
        if (i >= (st3[0x121c] & 0xf) || !va) return bad++, why = "RT not bound", ~0ull;
        const uint32_t f = st3[a + 8];
        if (f != 0xcf && f != 0xd5 && f != 0xe5 && f != 0xea && f != 0xe6 && f != 0xf9 && f != 0xca && f != 0xc0 && f != 0xe4 && f != 0xe3 && f != 0xd9 && f != 0xd6 && f != 0xd0 && f != 0xd2 && f != 0xe0 && f != 0xf3 && f != 0xcd && f != 0xcb) return bad++, why = "RT format", ~0ull;
        if (rt_linear(i)) return translate(inst(), va + y * uint64_t{st3[hz] & 0x7fffffff} + x * uint64_t{rt_bpp(f)});
        const uint32_t nb = rt_bytes(f), pitch = (st3[hz] * nb + 63) & ~63u;
        if (!tile_ok(st3[a + 0xc]) || !st3[0x1224] || st3[0x1224] > 512 || layer >= st3[0x1224] || x >= st3[hz] ||
            y >= st3[hz + 4] || (st3[0x1224] > 1 && (st3[a + 0x10] << 2) < uint64_t{pitch} * st3[hz + 4]))
            return bad++, why = "block RT", ~0ull;
        tiles_seen += st3[a + 0xc] != 0;
        // MULTISAMPLE_MODE MS4/MS8 of 32-bit targets: BLOCKLINEAR_32_MS4/8 (0x78/0x79)
        const uint32_t ms = st3[0x15d0];
        uint32_t kind = f == 0xc0 ? kKindBlockLinear128 : ms >= 2 && f == 0xcf ? 0x78 + (ms - 2) : kKindBlockLinear;
        // depth drawn in place as its colour view: its zeta storage type of this sample count. PROP traps
        // RT_STORAGE_TYPE_MISMATCH (G86) unless Z32 takes R32_FLOAT and Z32_S8_X24 R32G32_FLOAT (Mesa
        // nv50_blit_zeta_to_colour_format)
        const uint32_t pk = pte_kind(va);
        if (f == 0xcb ? pk == kKindZ32S8 + ms : f == 0xd5 ? pk == kKindZ24S8 + ms : f == 0xe5 && pk == kKindZ32 + ms)
            kind = pk, ++rt_zeta_draws;
        return translate(inst(), va + layer * (uint64_t{st3[a + 0x10]} << 2) + bl_off(x * nb, y, pitch, st3[a + 0xc]), kind);
    }
    // Zeta Z24_S8 (format 0x16) through storage type 0x20 with stencil in 31:24, or Z32_FLOAT (0x0a) through storage
    // type 0x40; block-linear of the tile mode in ZETA_ADDRESS word 3, the pitch ZETA_HORIZ texels aligned to 64 bytes.
    // Layered: ZETA_HORIZ layers without bit 16, ZETA_LAYER_STRIDE (<< 2) between them (Mesa nv50_validate_fb)
    uint64_t zeta_px(uint32_t x, uint32_t y, uint32_t layer = 0) {
        uint64_t va = uint64_t{st3[0xfe0]} << 32 | st3[0xfe4];
        const uint32_t f = st3[0xfe8], zl = st3[0x1230] & 0xffff;
        const bool layered = st3[0x1230] != 0x10001;
        // Z32_S8_X24 (0x19, storage type 0x60): 8 bytes, the depth word then the stencil in the low byte
        const uint32_t bpp = f == 0x19 ? 8 : 4, pitch = (st3[0x1228] * bpp + 63) & ~63u;
        if ((f != 0x16 && f != 0x0a && f != 0x19) || !tile_ok(st3[0xfec]) || x >= st3[0x1228] || y >= st3[0x122c] ||
            (layered && (zl < 2 || zl > 512 || (st3[0x1230] >> 16) || (st3[0xff0] << 2) < uint64_t{pitch} * st3[0x122c])) ||
            layer >= zl)
            return bad++, why = "zeta state", ~0ull;
        va += layer * (uint64_t{st3[0xff0]} << 2);
        tiles_seen += st3[0xfec] != 0;
        const uint32_t kind = (f == 0x19 ? kKindZ32S8 : f == 0x0a ? kKindZ32 : kKindZ24S8) + st3[0x15d0]; // Z*_MS1..8
        return translate(inst(), va + bl_off(x * bpp, y, pitch, st3[0xfec]), kind);
    }
    // CLEAR_BUFFERS over the viewport rectangle (CLEAR_FLAGS 0x10). Zeta writes are dropped while RT 0 is
    // linear, as measured on G86.
    void exec_clear(uint32_t mode) {
        const uint32_t x0 = st3[0xc00] & 0xffff, w = st3[0xc00] >> 16, y0 = st3[0xc04] & 0xffff, h = st3[0xc04] >> 16;
        const uint32_t rt = mode >> 6 & 0xf;
        if (st3[0x143c] != 0x10 || (mode >> 10) || (rt && (mode & 3))) {
            ++bad, why = "clear flags";
            return;
        }
        if ((mode & 0x3c) && (st3[0x121c] & 0xf)) {
            if ((mode & 0x3c) != 0x3c) {
                ++bad, why = "partial colour clear";
                return;
            }
            // BGRA8 unorm, R32_UINT raw, RGBA8_UINT from the low bytes of the integer words
            const uint32_t f = st3[0x208 + 0x20 * rt];
            const uint32_t c = f == 0xe4 ? st3[0xd80]
                             : f == 0xd9 ? (st3[0xd80] & 0xff) | (st3[0xd84] & 0xff) << 8 | (st3[0xd88] & 0xff) << 16 | st3[0xd8c] << 24
                                         : unorm(f32(st3[0xd80]), 255) << 16 | unorm(f32(st3[0xd84]), 255) << 8 |
                                               unorm(f32(st3[0xd88]), 255) | unorm(f32(st3[0xd8c]), 255) << 24;
            const uint32_t nb = rt_bpp(f), nc = nb == 4 ? c : unorm(f32(st3[0xd80]), 255) | unorm(f32(st3[0xd84]), 255) << 8;
            for (uint32_t y = y0; y < y0 + h; ++y)
                for (uint32_t x = x0; x < x0 + w; ++x) {
                    const uint64_t a = rt_px(x, y, rt);
                    if (nb == 4) w32v(a, c);
                    else if (a < vram.size() - nb) for (uint32_t k = 0; k < nb; ++k) vram[a + k] = static_cast<uint8_t>(nc >> 8 * k);
                }
            ++clears;
        }
        if ((mode & 3) && st3[0x1538]) {
            if (rt_linear()) {
                ++zeta_dropped;
                return;
            }
            const bool zf = st3[0xfe8] == 0x0a, zs8 = st3[0xfe8] == 0x19;
            if (zs8) {
                for (uint32_t y = y0; y < y0 + h; ++y)
                    for (uint32_t x = x0; x < x0 + w; ++x) {
                        const uint64_t a = zeta_px(x, y);
                        if (mode & 1) w32v(a, st3[0xd90]);
                        if (mode & 2) w32v(a + 4, (v32(a + 4) & ~0xffu) | (st3[0xda0] & 0xff));
                    }
                ++zclears;
                return;
            }
            if (zf && (mode & 2)) {
                ++bad, why = "stencil clear without stencil";
                return;
            }
            const uint32_t z = zf ? st3[0xd90] : unorm(f32(st3[0xd90]), 0xffffff), sv = (st3[0xda0] & 0xff) << 24;
            for (uint32_t y = y0; y < y0 + h; ++y)
                for (uint32_t x = x0; x < x0 + w; ++x) {
                    const uint64_t a = zeta_px(x, y);
                    if (zf) {
                        w32v(a, z);
                        continue;
                    }
                    const uint32_t old = v32(a);
                    w32v(a, (mode & 1 ? z : old & 0xffffff) | (mode & 2 ? sv : old & 0xff000000u));
                }
            ++zclears;
        }
    }
    // A draw: state the hardware needs is present, depth only with a block-linear colour target.
    // QUERY_GET SAMPLECNT report {sequence, count, 64-bit time} (Mesa nv50_hw_query_get 0x0100f002)
    // SHORT fence report {sequence} (Mesa nv50_screen_fence_emit 0x1000f010)
    // Timestamp report {sequence, 0, 64-bit nanoseconds} (Mesa nv50_hw_query_get 0x00005002)
    // Primitive reports {u64 count, u64 time}: generated 0x06805002, written 0x05805002 (none without stream output)
    void exec_query(uint32_t get) {
        const bool pr = get == 0x06805002u || get == 0x05805002u;
        // statistics counters (Mesa nv50_hw_query_begin): TYPE_COUNTER long reports of a unit
        const uint32_t sel = get >> 24 & 15, unit = get >> 12 & 15;
        const bool stat = (get & 0xf0ff0fffu) == 0x00800002u && ((sel <= 1 && unit == 1) || (sel == 2 && unit == 2) ||
                                                              ((sel == 3 || sel == 4) && unit == 6) ||
                                                              ((sel == 7 || sel == 8) && unit == 4) || (sel == 9 && unit == 10));
        if (stat) {
            const uint64_t pa = translate(inst(), uint64_t{st3[0x1b00] & 0xff} << 32 | st3[0x1b04]);
            const uint64_t n = sel == 0 || sel == 2 ? vertices : sel == 1 || sel == 7 || sel == 8 ? prims : 0;
            w32v(pa, static_cast<uint32_t>(n)), w32v(pa + 4, static_cast<uint32_t>(n >> 32));
            w32v(pa + 8, static_cast<uint32_t>(sim_ns)), w32v(pa + 12, static_cast<uint32_t>(sim_ns >> 32));
            return void(++stat_reports);
        }
        if ((get != 0x0100f002u && get != 0x1000f010u && get != 0x00005002u && !pr) || !vm_ctxdma(st3[0x188])) {
            ++bad, why = "query get";
            return;
        }
        const uint64_t pa = translate(inst(), uint64_t{st3[0x1b00] & 0xff} << 32 | st3[0x1b04]);
        if (get == 0x1000f010u) return w32v(pa, st3[0x1b08]), void(++fence_reports);
        if (pr) {
            const uint64_t n = get == 0x06805002u ? prims : 0;
            w32v(pa, static_cast<uint32_t>(n)), w32v(pa + 4, static_cast<uint32_t>(n >> 32));
            w32v(pa + 8, static_cast<uint32_t>(sim_ns)), w32v(pa + 12, static_cast<uint32_t>(sim_ns >> 32));
            return void(++prim_reports);
        }
        if (get == 0x00005002u) {
            w32v(pa, st3[0x1b08]), w32v(pa + 4, 0), w32v(pa + 8, static_cast<uint32_t>(sim_ns));
            w32v(pa + 12, static_cast<uint32_t>(sim_ns >> 32));
            return void(++time_reports);
        }
        w32v(pa, st3[0x1b08]), w32v(pa + 4, samples), w32v(pa + 8, 0), w32v(pa + 12, 0);
        ++reports;
    }
    // GP state of nv50_gmtyprog_validate / nv50_fp_linkage_validate: GP_RESULT_MAP entries within the GP results
    void check_gp() {
        const uint32_t res = st3[0x17a8], n = st3[0x17ac];
        if (st3[0x17b0] < 1 || st3[0x17b0] > 3 || st3[0x1420] < 1 || st3[0x1420] > 1024 || !res || res > 0x80 || !n ||
            n > 0x84)
            return void(++bad), void(why = "gp state");
        for (uint32_t i = 0; i < n; ++i) {
            const uint32_t e = st3[0x17fc + i / 4 * 4] >> (i % 4 * 8) & 0xff;
            if (e >= res && e != 0x80) return void(++bad), void(why = "gp result map");
        }
        ++gp_draws;
    }
    void exec_draw() {
        ++draws, ++draws_unserialized;
        if (st3[0x1798] & 1) check_gp();
        const uint32_t pt = st3[0x15dc] & 0xffff;
        if (pt >= 0xa && pt <= 0xd) { // adjacency primitives: vertices for the GP only
            if (!(st3[0x1798] & 1)) ++bad, why = "adjacency primitive without a GP";
            adj_vertices = idx.empty() ? vb_total : static_cast<uint32_t>(idx.size()), last_idx = idx, ++adj_draws;
            return;
        }
        prims += vb_total / 3, vertices += vb_total;
        sim_ns += kSimDrawNs;
        if (st3[0x1514] && st3[0x1538]) samples += kSimSamples; // the G86 counts nothing while zeta is disabled
        if (!idx.empty() || idx_left) {
            if ((st3[0x15dc] & 0xffff) != 4 || idx.size() % 3 || idx_left) ++bad, why = "indexed draw count";
            last_idx = idx, ++indexed_draws;
        } else if ((st3[0x15dc] & 0xffff) != 4 || !vb_total || vb_total % 3) {
            ++bad, why = "draw primitive/count";
            return;
        }
        const uint32_t layers = rt_linear() ? 1 : st3[0x1224];
        for (uint32_t i = 0; i < (st3[0x121c] & 0xf); ++i)
            if (st3[0x200 + 0x20 * i] || st3[0x204 + 0x20 * i]) (void)rt_px(0, 0, i), (void)rt_px(0, 0, i, layers - 1);
            else if (st3[0x1240 + 8 * i] != 64) ++bad, why = "null RT";
        if (layers > 1) ++layered_draws;
        if (st3[0x1538]) {
            ++depth_draws;
            if (rt_linear()) ++bad, why = "depth draw into a linear RT";
            (void)zeta_px(0, 0), (void)zeta_px(0, 0, (st3[0x1230] & 0xffff) - 1);
        }
    }
    // VB_ELEMENT_U8/U16 with their setup (count, offset into the first word) and VB_ELEMENT_U32
    void index_words(uint32_t data, uint32_t per) {
        for (uint32_t k = 0; k < per; ++k) {
            if (idx_skip) {
                --idx_skip;
                continue;
            }
            if (!idx_left) continue;
            idx.push_back(per == 4 ? data >> (8 * k) & 0xff : data >> (16 * k) & 0xffff), --idx_left;
        }
    }
    void method3d(uint32_t mthd, uint32_t data) {
        st3[mthd] = data;
        if (mthd >= 0x1444 && mthd < 0x1460 && (mthd & 4) == 0) gr_tic[(mthd - 0x1448) / 8 << 8 | (data >> 1 & 0xff)] = data;
        if (mthd >= 0x1444 && mthd < 0x1460 && (mthd & 4)) gr_tsc[(mthd - 0x1444) / 8 << 8 | (data >> 4 & 0xf)] = data;
        if (mthd == 0x15dc) idx.clear(), idx_left = idx_skip = 0;
        if (mthd == 0x15ec) idx_left = data & 0x7fffffff, idx_skip = data >> 31;
        if (mthd == 0x1300) idx_left = data & 0x3fffffff, idx_skip = data >> 30;
        if (mthd == 0x15f0) index_words(data, 2);
        if (mthd == 0x1304) index_words(data, 4);
        if (mthd == 0x15e8) idx.push_back(data);
        if (mthd == 0x0f00) cb_ptr = data;
        if (mthd == 0x1440) ++cb_flushes; // CODE_CB_FLUSH
        if (mthd == 0x0110) draws_unserialized = 0;
        if (mthd == 0x1338) ++tex_inval, tex_inval_early += draws_unserialized != 0;
        if (mthd == 0x15dc) begins.push_back({st3[0x208], st3[0x1360], st3[0x13a8], st3[0x131c], st3[0x1320], st3[0x0e04], st3[0x0e08]});
        if (mthd == 0x1288) {
            if (data & 0xff) bad++, why = "CB_DEF size not in 256-byte units"; // DATA_ERROR on the G86
            cb_def[data >> 16 & 0x7f] = (uint64_t{st3[0x1280]} << 32 | st3[0x1284]) << 16 | (data & 0xffff);
        }
        if (mthd == 0x1694) prog_cb[(data >> 4 & 0xf) << 4 | (data >> 8 & 0xf)] = data;
        if (mthd == 0x0f04) cb[(cb_ptr & 0x7f) << 16 | cb_ptr >> 8] = data, cb_ptr += 0x100;
        if (mthd == 0x19d0) exec_clear(data), counted_clears += st3[0x1514] != 0;
        if (mthd == 0x15e4) edge_trace.push_back(0xe0000000u | data);
        if (mthd == 0x0d78) edge_trace.push_back(st3[0xd74] << 16 | data), vb_total += data;
        if (mthd == 0x15dc) vb_total = 0;
        if (mthd == 0x15e0) exec_draw();
        if (mthd == 0x1530 && (data & 1)) samples = 0;
        if (mthd == 0x1b0c) exec_query(data);
    }
    // SIFC I1 bitmap, ALIGN_BYTE rows, MSB first: one data word expands the next 32 bits of the stream.
    void exec_sifc(uint32_t data) {
        const uint64_t va = uint64_t{st[0x220]} << 32 | st[0x224], in = inst();
        if (st[0x800] != 1 || st[0x804] != 0xcf || st[0x808] != 0 || st[0x80c] || st[0x810] != 1 || st[0x81c] != 1 ||
            st[0x200] != 0xcf || st[0x204] != 1 || st[0x840] || st[0x844] != 1 || st[0x848] || st[0x84c] != 1 ||
            st[0x850] || st[0x858] || !vm_ctxdma(st[0x184])) {
            ++bad, why = "sifc state";
            return;
        }
        const uint32_t w = st[0x838], h = st[0x83c], stride = (w + 7) / 8;
        for (uint32_t k = 0; k < 4; ++k, sifc_bit += 8) {
            uint32_t b = sifc_order == 1 ? data >> (24 - 8 * k) & 0xff : data >> (8 * k) & 0xff;
            if (sifc_order == 2) b = (b * 0x0202020202ull & 0x010884422010ull) % 1023;
            const uint64_t byte = sifc_bit / 8, row = byte / stride;
            if (row >= h) continue;
            for (uint32_t i = 0; i < 8; ++i) {
                const uint64_t col = (byte % stride) * 8 + i;
                if (col >= w) break;
                const uint64_t a = va + (st[0x85c] + row) * uint64_t{st[0x214]} + (st[0x854] + col) * 4ull;
                w32v(translate(in, a), (b & (0x80 >> i)) ? st[0x818] : st[0x814]);
            }
        }
    }
    void method(uint32_t subc, uint32_t mthd, uint32_t data) {
        ++methods;
        mhash = (mhash ^ (subc << 13 | mthd) ^ uint64_t{data} << 32) * 1099511628211ull;
        if (mthd == 0) {
            uint32_t e = 0;
            const uint64_t o = object(data, e);
            subc_class[subc] = o && e == 1 ? v32(o) & 0xffff : 0;
            if (inject_gr_error) r(0x400100) |= 0x00100000;
            return;
        }
        if (mthd == 0x50) {
            r(0xc00000 + 0x2000 + 0x48) = data, ++refs;
            return;
        }
        if (mthd < 0x100) return;
        const uint32_t cls = subc_class[subc];
        if (cls == 0x5039) {
            stm[mthd] = data;
            if (mthd == 0x328) exec_m2mf();
            return;
        }
        if ((cls & 0xff) == 0x97) return method3d(mthd, data);
        if (cls == 0x50c0 || cls == 0x85c0) {
            if (mthd == cp_reject) {
                r(0x400100) |= 0x00100000, r(0x400704) = subc << 16 | mthd, r(0x400708) = data;
                return;
            }
            stc[mthd] = data;
            if (mthd == 0x238) cp_cb_ptr = data;
            if (mthd == 0x23c) { // CB_DATA writes through to the buffer memory
                const uint64_t def = cp_def[cp_cb_ptr & 0x7f], va = (def >> 16) + (cp_cb_ptr >> 8) * 4ull;
                if (!def) ++bad, why = "compute CB_DATA to an undefined buffer";
                else w32v(translate(inst(), va), data);
                cp_cb_ptr += 0x100;
            }
            if (mthd == 0x2ac) {
                if (data & 0xff) bad++, why = "compute CB_DEF size not in 256-byte units";
                cp_def[data >> 16 & 0x7f] = (uint64_t{stc[0x2a4]} << 32 | stc[0x2a8]) << 16 | (data & 0xffff);
            }
            if (mthd == 0x3c8) cp_prog[data >> 8 & 0xf] = data;
            if (mthd == 0x3c4) cp_tic[data >> 1 & 0xff] = data;
            if (mthd == 0x3c0) cp_tsc[data >> 4 & 0xf] = data;
            // DATA_ERROR on G86 for LIMIT 0x513 and WARPS_LOG 5; Mesa only writes LIMIT 0 or k * 256 - 1
            if (mthd >= 0x400 && mthd < 0x600 && (mthd & 0x1f) == 0xc && data && (data & 0xff) != 0xff)
                bad++, why = "compute GLOBAL LIMIT not a 256-byte multiple - 1";
            if ((mthd == 0x2fc || mthd == 0x304) && data < 7) bad++, why = "compute WARPS_LOG_ALLOC below Mesa's 7";
            if (mthd == 0x368) ++launches, exec_launch();
            return;
        }
        if (cls != 0x502d) {
            ++bad, why = "method on a subchannel without an object";
            return;
        }
        if (mthd == 0x860) return st[0x800] ? exec_sifc(data) : exec_sifc_px(data);
        st[mthd] = data;
        if (mthd == 0x85c) sifc_bit = 0, sifc_px = 0, ++sifcs;
        if (mthd == 0x60c) exec_fill();
        if (mthd == 0x8dc) exec_blit();
    }
    // Bytes [va, va + n) of the channel VM, false where unmapped (no error counted)
    bool vm_copy(uint64_t va, uint8_t* dst, const uint8_t* src, uint64_t n) {
        const uint32_t bad0 = bad;
        const char* why0 = why;
        const uint64_t in = inst();
        for (uint64_t o = 0; o < n;) {
            const uint64_t chunk = std::min<uint64_t>(n - o, 0x1000 - ((va + o) & 0xfff));
            uint8_t* p = byte_at(translate(in, va + o));
            if (!p || bad != bad0) return bad = bad0, why = why0, false;
            if (dst) std::memcpy(dst + o, p, chunk);
            else std::memcpy(p, src + o, chunk);
            o += chunk;
        }
        return true;
    }
    // LAUNCH: the blocks of GRIDDIM run on the G80 simulator, quads of a block in turns between barriers
    // COMPUTE lookups of pitch RGBA8 TICs, nearest: texlod at lod 0 and texfetch
    static void cp_tex(void* user, const sim::TexOp& t, uint32_t out[4][4]) {
        Sim& s = *static_cast<Sim*>(user);
        const uint32_t b = s.cp_tic.count(t.unit) ? s.cp_tic[t.unit] : 0, sb = s.cp_tsc.count(t.unit) ? s.cp_tsc[t.unit] : 0;
        if (!(b & 1) || !(sb & 1) || (b >> 9) != (sb >> 12) || (t.kind != 2 && t.kind != 3)) {
            ++s.bad, s.why = "compute texture: unbound unit or unsupported lookup";
            return;
        }
        const uint64_t tic = (uint64_t{s.stc[0x2c4]} << 32 | s.stc[0x2c8]) + (b >> 9) * 32ull;
        uint32_t w[8];
        if (!s.vm_copy(tic, reinterpret_cast<uint8_t*>(w), nullptr, sizeof(w))) return (void)(++s.bad, s.why = "compute TIC");
        const uint64_t va = uint64_t{w[2] & 0xff} << 32 | w[1];
        const uint32_t pitch = w[3], tw = w[4], th = w[5] & 0xffff;
        for (uint32_t l = 0; l < 4; ++l) {
            if (!(t.lanes >> l & 1)) continue;
            int32_t x, y;
            if (t.kind == 3) {
                x = static_cast<int32_t>(t.arg[0][l]), y = static_cast<int32_t>(t.arg[1][l]);
            } else {
                float u, v, lod;
                std::memcpy(&u, &t.arg[0][l], 4), std::memcpy(&v, &t.arg[1][l], 4), std::memcpy(&lod, &t.arg[2][l], 4);
                if (lod != 0.0f) ++s.bad, s.why = "compute texlod not at lod 0";
                x = static_cast<int32_t>(std::floor(u * tw)), y = static_cast<int32_t>(std::floor(v * th));
            }
            x = std::clamp<int32_t>(x, 0, tw - 1), y = std::clamp<int32_t>(y, 0, th - 1);
            uint8_t px[4] = {};
            if (!s.vm_copy(va + y * pitch + x * 4ull, px, nullptr, 4)) ++s.bad, s.why = "compute texel unmapped";
            for (uint32_t k = 0; k < 4; ++k) {
                const float f = px[k] / 255.0f;
                std::memcpy(&out[k][l], &f, 4);
            }
        }
    }
    void exec_launch() {
        std::map<uint32_t, uint32_t>& c = stc;
        // branch targets are FP window offsets: the window from its start, entry at START_ID
        const uint64_t code_va = uint64_t{st3[0x0fa4]} << 32 | st3[0x0fa8];
        std::vector<uint32_t> code;
        for (uint32_t i = 0; i < c[0x3b4] / 4 + 0x4000; ++i) {
            uint32_t w;
            if (!vm_copy(code_va + 4ull * i, reinterpret_cast<uint8_t*>(&w), nullptr, 4)) break;
            code.push_back(w);
        }
        const uint32_t bx = c[0x3ac] & 0xffff, by = c[0x3ac] >> 16, bz = c[0x3b0], gx = c[0x3a4] & 0xffff, gy = c[0x3a4] >> 16;
        const uint32_t threads = bx * by * bz, nq = (threads + 3) / 4;
        if (!threads || threads > 512 || (c[0x2b4] & 0xffff) != threads || !gx || !gy || code.empty()) {
            ++bad, why = "compute launch state";
            return;
        }
        std::vector<uint8_t> cbs[16];
        for (uint32_t i = 0; i < 16; ++i) {
            const uint32_t pb = cp_prog.count(i) ? cp_prog[i] : 0;
            if (!(pb & 1)) continue;
            const uint64_t def = cp_def[pb >> 12 & 0x7f];
            const uint32_t size = def & 0xffff ? def & 0xffff : 0x10000;
            cbs[i].resize(size);
            if (!vm_copy(def >> 16, cbs[i].data(), nullptr, size)) ++bad, why = "compute constant buffer unmapped";
        }
        std::vector<uint8_t> gm[16];
        uint64_t gva[16] = {};
        for (uint32_t i = 0; i < 16; ++i) {
            gva[i] = uint64_t{c[0x400 + 0x20 * i]} << 32 | c[0x404 + 0x20 * i];
            if (!gva[i]) continue;
            gm[i].resize(uint64_t{c[0x40c + 0x20 * i]} + 1);
            if (c[0x410 + 0x20 * i] != 1 || !vm_copy(gva[i], gm[i].data(), nullptr, gm[i].size())) ++bad, why = "compute g[] space";
        }
        for (uint32_t gyi = 0; gyi < gy; ++gyi)
            for (uint32_t gxi = 0; gxi < gx; ++gxi) {
                ++cp_groups;
                std::vector<uint8_t> sh(c[0x3a8], 0xa5);
                const uint16_t h16[8] = {uint16_t(c[0x388]), uint16_t(bx), uint16_t(by), uint16_t(bz), uint16_t(gx), uint16_t(gy),
                                         uint16_t(gxi), uint16_t(gyi)};
                std::memcpy(sh.data(), h16, std::min(sh.size(), sizeof(h16)));
                // USER_PARAM words from s[0x10], latched by LAUNCH
                for (uint32_t i = 0; i < (c[0x374] >> 8 & 0xff) && 0x14 + 4 * i <= sh.size(); ++i) {
                    const uint32_t w = c[0x600 + 4 * i];
                    std::memcpy(&sh[0x10 + 4 * i], &w, 4);
                }
                std::vector<sim::Machine> sm(nq);
                std::vector<uint32_t> lanes(nq, 0);
                std::vector<bool> done(nq, false);
                for (uint32_t q = 0; q < nq; ++q) {
                    sim::Machine& x = sm[q];
                    x.alloc_temp = c[0x2c0], x.local_bytes = 8u << c[0x29c], x.shared = &sh, x.entry = c[0x3b4] / 8;
                    x.tex = cp_tex, x.tex_user = this;
                    for (uint32_t i = 0; i < 16; ++i) x.cbuf[i] = cbs[i], x.gmem[i] = gm[i].empty() ? nullptr : &gm[i];
                    for (uint32_t l = 0; l < 4; ++l) {
                        const uint32_t t = q * 4 + l;
                        if (t >= threads) continue;
                        lanes[q] |= 1u << l;
                        x.r[l][0] = t % bx | (t / bx % by) << 16 | (t / (bx * by)) << 26;
                    }
                }
                for (bool first = true, any = true; any; first = false) {
                    any = false;
                    for (uint32_t q = 0; q < nq; ++q) {
                        if (done[q]) continue;
                        if (!sm[q].run(code.data(), code.size(), lanes[q], 1u << 22, !first)) {
                            char m[160];
                            std::snprintf(m, sizeof(m), "compute: %s at %04x", sm[q].error, sm[q].last_pc);
                            cp_err = m, ++bad, why = cp_err.c_str();
                            return;
                        }
                        done[q] = !sm[q].at_bar, any |= !done[q];
                    }
                }
            }
        for (uint32_t i = 0; i < 16; ++i)
            if (gva[i]) (void)vm_copy(gva[i], nullptr, gm[i].data(), gm[i].size());
    }
    // GPFIFO consumer: IB entries (VA, words << 10) through the channel VM.
    void run() {
        ++kicks;
        if (stall) return;
        const uint64_t fc = ramfc(), in = inst();
        const uint64_t push = in + (uint64_t{v32(fc + 0x48)} << 4);
        if (v32(push) != 0x7fc00002 || v32(push + 4) != 0xffffffff || v32(push + 12) != 0xff000000) {
            ++bad, why = "push buffer context DMA";
            return;
        }
        const uint64_t ib = v32(fc + 0x50) | uint64_t{v32(fc + 0x54) & 0xff} << 32;
        const uint32_t n = 1u << ((v32(fc + 0x54) >> 16) & 0x1f), put = r(0xc0208c);
        for (uint32_t ents = 0; gp_get != put && ents < run_max; gp_get = (gp_get + 1) % n, ++ents) {
            const uint64_t e = ib + gp_get * 8ull;
            const uint32_t e0 = v32(translate(in, e)), e1 = v32(translate(in, e + 4));
            const uint64_t addr = e0 | uint64_t{e1 & 0xff} << 32;
            const uint32_t len = e1 >> 10; // 22 bits on G86: no NO_PREFETCH flag in bit 31
            for (uint32_t i = 0; i < len;) {
                const uint32_t h = v32(translate(in, addr + i * 4ull));
                if (long_left) {
                    method(long_subc, long_mthd, h), --long_left, ++i;
                    continue;
                }
                const uint32_t cnt = (h >> 18) & 0x7ff, subc = (h >> 13) & 7, m = h & 0x1ffc;
                if ((h & 0xffff0003u) == 0x00030000u) { // long non-incrementing: the count word follows
                    long_subc = subc, long_mthd = m, long_left = v32(translate(in, addr + (i + 1) * 4ull)), i += 2;
                    continue;
                }
                if (h & 0xa0000003u) {
                    ++bad, why = "unexpected method header";
                    return;
                }
                for (uint32_t k = 0; k < cnt; ++k)
                    method(subc, (h & 0x40000000u) ? m : m + k * 4, v32(translate(in, addr + (i + 1 + k) * 4ull)));
                i += 1 + cnt;
            }
        }
        r(0xc02088) = gp_get;
    }

    uint32_t rds = 0;     // MMIO reads, timer excluded
    uint32_t gr_busy = 0; // PGRAPH status reads that still report busy after the fences passed
    uint32_t rd(uint32_t reg) {
        if (reg != 0x9400 && reg != 0x9410) ++rds;
        if (reg == 0x400700 && gr_busy) return --gr_busy, 1u;
        if (reg == 0x9400 && stall && trickle_ns && t >= trickle_at) {
            trickle_at = t + trickle_ns, stall = false, run_max = 1;
            run();
            stall = true, run_max = ~0u;
        }
        if (reg == 0x9400) return static_cast<uint32_t>(t += 100);
        if (reg == 0x9410) return static_cast<uint32_t>(t >> 32);
        if (reg >= 0x700000 && reg < 0x800000) return v32((uint64_t{r(0x1700)} << 16) + (reg - 0x700000));
        if (reg == 0x1540) return units;
        return r(reg);
    }
    void wr(uint32_t reg, uint32_t v) {
        if (reg >= 0x700000 && reg < 0x800000) return w32v((uint64_t{r(0x1700)} << 16) + (reg - 0x700000), v);
        switch (reg) {
        case 0x100c80: r(reg) = v & ~1u; return; // TLB flush completes at once
        case 0x0032ec: r(reg) = v & ~0x100u; return;
        case 0x400328: prog.push_back(v); return;
        case 0x400324: prog.clear(); return;
        case 0x002100:
        case 0x400100: r(reg) &= ~v; return; // interrupt status: write 1 to clear
        case 0xc0208c: r(reg) = v; run(); return;
        default: r(reg) = v;
        }
    }
};

static Sim* g_sim = nullptr;
namespace fb::nv {
uint32_t mock_rd(uint32_t reg) { return g_sim->rd(reg); }
void mock_wr(uint32_t reg, uint32_t v) { g_sim->wr(reg, v); }
volatile uint32_t* mock_base() { return g_sim->regs.data(); }
} // namespace fb::nv

// ---------------------------------------------------------------------------------------------------------------

struct Case {
    uint32_t chipset, units;
    bool igp, gddr5;
};

// ctxprog and default context values of the port against nouveau's ctxnv50.c for one chipset/unit mask.
static void test_grctx(const Case& c) {
    Sim s(64ull << 20);
    g_sim = &s;
    s.units = c.units;
    Device d;
    d.mmio = Mmio(nullptr);
    d.pramin = Pramin(d.mmio);
    d.chipset = c.chipset;
    d.gddr5 = c.gddr5;
    d.bar1 = s.vram.data();
    d.bar1_size = s.vram.size();
    uint32_t prog[512], len = 0, bytes = 0;
    const bool ok = grctx_generate(d, prog, 512, len, bytes);

    std::vector<uint32_t> rprog(512);
    nvkm_ram ram{c.gddr5 ? 9 : 0};
    nvkm_fb fb{&ram};
    nvkm_device rd{static_cast<int>(c.chipset), &fb, c.units, rprog.data(), 0};
    uint32_t rbytes = 0;
    (void)nv50_grctx_init(&rd, &rbytes);
    CHECK(ok && len == rd.prog_len && bytes == rbytes && !std::memcmp(prog, rprog.data(), len * 4),
          "chipset %02x units %08x: ctxprog %u/%u words, context %u/%u bytes", c.chipset, c.units, len, rd.prog_len,
          bytes, rbytes);

    std::vector<uint32_t> vals(rbytes / 4, 0);
    nvkm_gpuobj obj{vals.data(), static_cast<uint32_t>(vals.size())};
    nv50_grctx_fill(&rd, &obj);
    grctx_fill(d, 0x100000);
    uint32_t diff = 0, nonzero = 0;
    for (uint32_t i = 0; i < vals.size(); ++i) {
        diff += s.v32(0x100000 + i * 4ull) != vals[i];
        nonzero += vals[i] != 0;
    }
    CHECK(diff == 0 && nonzero > 100, "chipset %02x: %u of %zu context values differ (%u set)", c.chipset, diff,
          vals.size(), nonzero);
}

constexpr uint64_t kVram = 256ull << 20, kBar1 = 64ull << 20;

// Probe with a 1024x768 firmware framebuffer at VRAM 0.
static FbDev* boot(Sim& s, const Case& c) {
    g_sim = &s;
    s.chipset = c.chipset;
    s.units = c.units;
    s.pd_offset = c.chipset == 0x50 ? 0x1400 : 0x200;
    s.r(0x000000) = c.chipset << 20 | 0x000000a1u;
    s.r(0x101000) = 0x00400000;
    s.regs[0x601000 / 4 + 0x3d4 / 4] = 0x01010101; // VGA CR00/CR1A non-zero: POSTed
    if (c.igp) {
        s.stolen = 0x40000000;
        s.r(0x100e10) = static_cast<uint32_t>(s.stolen >> 12);
        s.r(0x100e14) = static_cast<uint32_t>(kVram >> 12);
    } else {
        s.r(0x10020c) = static_cast<uint32_t>(kVram);
        s.r(0x100714) = c.gddr5 ? 4 : 2;
    }
    abi::PciDevInfo p{};
    p.vendor = abi::kPciVendNvidia;
    p.bar[0].flags = p.bar[1].flags = abi::kPciBarMapped;
    p.bar[0].va = reinterpret_cast<uintptr_t>(s.regs.data());
    p.bar[0].map_size = p.bar[0].size = 16u << 20;
    p.bar[1].va = reinterpret_cast<uintptr_t>(s.vram.data());
    p.bar[1].map_size = p.bar[1].size = kBar1;
    p.bar[3].size = 32u << 20;
    p.fb_boot_off = 0;
    p.fb_boot_bar = 1;
    p.fb_boot_width = 1024, p.fb_boot_height = 768, p.fb_boot_pitch = 4096, p.fb_boot_bpp = 32;
    static abi::IoRing ring{}; // unused by the Tesla probe
    return fb::probe_nv_tesla_pci(ring, p);
}

// Full probe, then the channel/2D path through the simulator.
static void test_probe(const Case& c, bool gr_error = false, int sifc_order = 0) {
    Sim s(kVram);
    s.inject_gr_error = gr_error;
    s.sifc_order = sifc_order;
    FbDev* b = boot(s, c);
    if (gr_error) {
        CHECK(b && !b->hw_fill_rect && !b->hw_2d_accel && b->pixels && std::strstr(b->hw_info, "no accel: gr: data error"),
              "PGRAPH error keeps the unaccelerated boot framebuffer: %s", b ? b->hw_info : "null");
        return;
    }
    CHECK(b && b->hw_fill_rect && b->hw_blit_2d && b->hw_wait_idle, "chipset %02x probe: %s", c.chipset,
          b ? b->hw_info : "null");
    if (!b || !b->hw_fill_rect) {
        std::printf("    sim: %s\n", s.why);
        return;
    }
    Device& d = dev(b);
    CHECK(sifc_order == 2 ? !b->hw_blit_mono1bpp && !d.sifc_order : b->hw_blit_mono1bpp && d.sifc_order == sifc_order + 1,
          "SIFC byte order %d measured as %u", sifc_order, d.sifc_order);
    CHECK(b->width == 1024 && b->pitch == 4096 && b->pixels == reinterpret_cast<volatile uint32_t*>(s.vram.data()) &&
              b->vram_bytes == (kBar1 - kCpuPoolSize) && d.vram_size == kVram,
          "boot framebuffer adopted, vram %llu", static_cast<unsigned long long>(d.vram_size));
    CHECK(std::strstr(d.status, ", 2d") || std::strstr(b->hw_info, "boot fb"), "status %s / %s", d.status, b->hw_info);
    {
        // temperature and fan PWM in the ctl line, read without register writes
        s.r(0x20400) = 57, s.r(0xe100) = 1u << 4, s.r(0xe114) = 1000, s.r(0xe118) = 250, s.r(0xe11c) = 7, s.r(0xe120) = 3;
        const std::vector<uint32_t> before = s.regs;
        gpu::Vec<char> st;
        b->hw_status(b, st);
        const std::string line(st.data(), st.size());
        const bool temp = line.find(" gpu_temp=57C") != std::string::npos;
        CHECK((c.chipset == 0x50 ? !temp && line.find("gpu_temp") == std::string::npos : temp) &&
                  line.find(" fan_pwm0=250/1000") != std::string::npos && line.find("fan_pwm1") == std::string::npos &&
                  s.regs == before,
              "chipset %02x thermal status: %s", c.chipset, line.c_str());
        s.r(0x20400) = 0x3fff;
        gpu::Vec<char> st2;
        b->hw_status(b, st2);
        CHECK(c.chipset == 0x50 || std::string(st2.data(), st2.size()).find(" gpu_temp=none") != std::string::npos,
              "out-of-range temperature dropped");
    }

    // BAR VM: 0x1704 instance, BAR1 identity through the page tables, BAR1/BAR3 context DMAs.
    const uint32_t r1704 = s.r(0x1704);
    const uint64_t bar_inst = uint64_t{r1704 & 0x3fffffff} << 12;
    CHECK((r1704 & 0xc0000000u) == 0x40000000u && (s.r(0x1708) & 0x80000000u) && (s.r(0x170c) & 0x80000000u),
          "BAR enables");
    const uint64_t o1 = bar_inst + (uint64_t{s.r(0x1708) & 0x7fffffff} << 4);
    const uint64_t o3 = bar_inst + (uint64_t{s.r(0x170c) & 0x7fffffff} << 4);
    CHECK(s.v32(o1) == 0x7fc00000 && s.v32(o1 + 4) == kBar1 - 1 && s.v32(o1 + 8) == 0 && s.v32(o3 + 8) == 0 &&
              s.v32(o3 + 12) == 0x01000001u && s.v32(o3 + 4) == (32u << 20) - 1,
          "BAR1/BAR3 context DMAs: %08x %08x %08x / %08x %08x %08x", s.v32(o1), s.v32(o1 + 4), s.v32(o1 + 8),
          s.v32(o3 + 4), s.v32(o3 + 8), s.v32(o3 + 12));
    bool ident = true;
    for (uint64_t a = 0; a < kBar1; a += 0x10000 * 37) ident &= s.translate(bar_inst, a + 0x123) == a + 0x123;
    CHECK(ident, "BAR1 VA == VRAM");
    bool lin = true;
    for (uint64_t a = 0; a < d.vm_end; a += 0x10000 * 53) lin &= s.translate(s.inst(), kVmBase + a) == a;
    CHECK(lin && s.bad == 0, "channel VM maps VRAM at 0x0100000000: %s", s.why);

    // Channel, RAMFC (nv50/g84_chan_ramfc_write), engine context, runlist, PGRAPH ctxprog.
    const uint64_t fc = s.ramfc(), in = s.inst();
    CHECK(s.v32(fc + 0x3c) == 0x403f6078 && s.v32(fc + 0x44) == 0x01003fff && s.v32(fc + 0x60) == 0x7fffffff &&
              s.v32(fc + 0x7c) == 0x30000fff && (s.v32(fc + 0x80) >> 24) == 0x04,
          "RAMFC constants");
    CHECK(c.chipset == 0x50 ? fc == in : (fc == in + 0x5400 && s.v32(fc + 0x88) == ((in + 0x4400) >> 10)),
          "RAMFC placement / cache pointer");
    const uint64_t ectx = in + (c.chipset == 0x50 ? 0x200 : 0x20);
    CHECK(s.v32(ectx) == 0x00190000 && s.v32(ectx + 8) == d.chan.grctx.vram &&
              s.v32(ectx + 4) == d.chan.grctx.vram + d.gr.ctx_size - 1,
          "PGRAPH context pointer");
    const uint64_t rl = uint64_t{s.r(0x32f4)} << 12;
    CHECK(s.r(0x32ec) == 1 && s.v32(rl) == 1, "runlist holds channel 1");
    CHECK(s.r(0x400500) == 0x00010001 && s.r(0x40008c) == 4 && !s.prog.empty() &&
              s.prog.size() * 4 <= 2048,
          "PGRAPH init, ctxprog %zu words", s.prog.size());
    CHECK(s.subc_class[4] == 0x502d && s.st[0x2ac] == 3 && s.st[0x26c] == 1 && s.refs >= 1, "2D bound, fence seen");

    // 2D: fill, blit, overlapping blits in both directions, against a CPU reference.
    std::vector<uint32_t> ref(1024 * 768);
    for (uint32_t i = 0; i < ref.size(); ++i) b->pixels[i] = ref[i] = i * 2654435761u;
    auto fill = [&](uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t v) {
        for (uint32_t j = y; j < y + h; ++j)
            for (uint32_t i = x; i < x + w; ++i) ref[j * 1024 + i] = v;
    };
    auto copy = [&](uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
        std::vector<uint32_t> tmp(w * h);
        for (uint32_t j = 0; j < h; ++j)
            for (uint32_t i = 0; i < w; ++i) tmp[j * w + i] = ref[(sy + j) * 1024 + sx + i];
        for (uint32_t j = 0; j < h; ++j)
            for (uint32_t i = 0; i < w; ++i) ref[(dy + j) * 1024 + dx + i] = tmp[j * w + i];
    };
    const uint32_t probe_fills = s.fills; // the probe's SIFC check fills scratch VRAM
    bool ok = b->hw_fill_rect(b, 0, 1024, 10, 20, 300, 200, 0xff336699);
    fill(10, 20, 300, 200, 0xff336699);
    ok &= b->hw_blit_2d(b, 0, 0, 1024, 600, 400, 5, 5, 256, 128);
    copy(600, 400, 5, 5, 256, 128);
    ok &= b->hw_blit_2d(b, 0, 0, 1024, 40, 50, 30, 30, 400, 300); // down/right overlap
    copy(40, 50, 30, 30, 400, 300);
    ok &= b->hw_blit_2d(b, 0, 0, 1024, 100, 100, 107, 100, 500, 60); // left overlap, same rows
    copy(100, 100, 107, 100, 500, 60);
    // Mono expansion: 37 px rows (5 bytes) straddle data words; the 9 px glyph needs no padding word.
    std::vector<uint8_t> bits(5 * 21);
    for (uint32_t i = 0; i < bits.size(); ++i) bits[i] = static_cast<uint8_t>(i * 37 + 11);
    auto mono = [&](uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t fg, uint32_t bg) {
        const uint32_t stride = (w + 7) / 8;
        for (uint32_t j = 0; j < h; ++j)
            for (uint32_t i = 0; i < w; ++i)
                ref[(y + j) * 1024 + x + i] = (bits[j * stride + i / 8] & (0x80 >> (i & 7))) ? fg : bg;
    };
    if (b->hw_blit_mono1bpp) {
        ok &= b->hw_blit_mono1bpp(b, 0, 1024, 700, 600, 37, 21, 0x00c0ffee, 0x00102030, bits.data(), bits.size());
        mono(700, 600, 37, 21, 0x00c0ffee, 0x00102030);
        ok &= b->hw_blit_mono1bpp(b, 0, 1024, 3, 760, 9, 8, 0x00ffffff, 0, bits.data(), 16);
        mono(3, 760, 9, 8, 0x00ffffff, 0);
        CHECK(!b->hw_blit_mono1bpp(b, 0, 1024, 0, 0, 37, 21, 0, 0, bits.data(), bits.size() - 1) &&
                  !b->hw_blit_mono1bpp(b, 0, 1024, 1000, 0, 37, 1, 0, 0, bits.data(), bits.size()),
              "mono requests out of range or short of bits refused");
    }
    b->hw_wait_idle(b);
    bool same = true;
    for (uint32_t i = 0; i < ref.size() && same; ++i) same = b->pixels[i] == ref[i];
    CHECK(ok && same && s.bad == 0 && s.fills == probe_fills + 1 && s.blits > 3, "2D result: %u fills, %u blits, %s", s.fills,
          s.blits, s.why);
    CHECK(!b->hw_fill_rect(b, 0, 1024, 0, 0, 1025, 1, 0) && !b->hw_fill_rect(b, 0, 1024, 0, 0, 1, 20000, 0) &&
              !b->hw_blit_2d(b, static_cast<uint32_t>(b->vram_bytes), 0, 1024, 0, 0, 0, 0, 1, 1),
          "out-of-range requests refused");
    CHECK(!b->hw_fill_rect(b, 0, 83, 5, 2, 29, 9, 0) && !b->hw_fill_rect(b, 64, 1024, 0, 0, 8, 8, 0) &&
              !b->hw_blit_2d(b, 0, 0, 83, 0, 4, 0, 0, 8, 2) && !b->hw_blit_2d(b, 0, 128, 1024, 0, 4, 0, 0, 8, 2) &&
              (!b->hw_blit_mono1bpp || !b->hw_blit_mono1bpp(b, 0, 83, 0, 0, 8, 1, 0, 0, reinterpret_cast<const uint8_t*>("\xff"), 1)),
          "2D surfaces without 64-byte pitch or 256-byte base refused");
    CHECK(d.chan.seq == s.r(0xc02048) && s.kicks > 0, "fence sequence %u vs reference %u", d.chan.seq,
          s.r(0xc02048));
    // A channel that stops: the next wait times out once, then every hook is withdrawn for the software path.
    s.stall = true;
    const uint32_t kicks = s.kicks, working = fb::nv::Sys::working;
    const uint64_t t0 = d.mmio.ns();
    ok = b->hw_fill_rect(b, 0, 1024, 0, 0, 8, 8, 0);
    b->hw_wait_idle(b);
    CHECK(ok && d.chan.lost && !b->hw_2d_accel && !b->hw_fill_rect && !b->hw_blit_2d && !b->hw_blit_mono1bpp &&
              !b->hw_wait_idle && std::strstr(b->hw_info, "fence timeout") && b->hw_lost,
          "stalled channel withdraws the 2D hooks, the device is lost: %s", b->hw_info);
    // the 2 s fence limit still fires, and the clients heard at least every second that the server works
    const uint64_t waited = d.mmio.ns() - t0;
    CHECK(waited >= 2000 * fb::nv::kMsec && waited < 2100 * fb::nv::kMsec && fb::nv::Sys::working - working == 2,
          "fence timeout after %llu ms, %u still-working calls", (unsigned long long)(waited / fb::nv::kMsec),
          fb::nv::Sys::working - working);
    // a wait of the drivers' own (wait_working): its limit and a call per second of it
    const uint32_t w2 = fb::nv::Sys::working;
    const uint64_t t1 = d.mmio.ns();
    uint32_t polls = 0;
    const bool none = fb::nv::wait_working(d.mmio, d.sys, 3500 * fb::nv::kMsec, [&] { return ++polls == 0; });
    const uint64_t w = d.mmio.ns() - t1;
    CHECK(!none && polls > 1000 && w >= 3500 * fb::nv::kMsec && w < 3600 * fb::nv::kMsec && fb::nv::Sys::working - w2 == 3,
          "3.5 s wait_working: %u calls", fb::nv::Sys::working - w2);
    CHECK(!push_reserve(d, 4) && !fence_wait(d, fence_emit(d)) && s.kicks == kicks + 1, "lost channel stays idle: kicks %u -> %u", kicks, s.kicks);
}

// 3D: self-test, depth draws through the block-linear colour and zeta copies, write-back, fallbacks, lost channel.
static void test_3d(const Case& c) {
    namespace P = gpu::pipe;
    Sim s(kVram);
    FbDev* b = boot(s, c);
    CHECK(b && b->hw_3d_accel && b->hw_depth24 && std::strstr(b->hw_info, ", 3d"),
          "chipset %02x 3D hooks: %s (sim %s)", c.chipset, b ? b->hw_info : "null", s.why);
    if (!b || !b->hw_3d_accel) return;
    Device& d = dev(b);
    CHECK(s.zclears >= 2 && s.clears >= 2 && s.zeta_dropped == 0 && s.block_blits >= 2 && s.bad == 0,
          "self-test: %u colour / %u zeta clears, %u dropped, %u block blits, %s", s.clears, s.zclears, s.zeta_dropped,
          s.block_blits, s.why);

    constexpr uint32_t kW = 1024, kH = 768, kZ = 4u << 20;
    auto px = [&](uint64_t a) { return s.v32(a); };
    // Depth-only pipe clears of a Z24S8 BO with the scanout as colour target: active colour and zeta copies
    P::State st;
    st.ncolor = 1;
    st.color[0].fmt = abi::PipeFmt::kB8G8R8A8Unorm, st.color[0].width = kW, st.color[0].height = kH;
    st.color[0].pitch = kW * 4, st.color[0].mem = {0, kW * kH * 4};
    st.zs.fmt = abi::PipeFmt::kZ24UnormS8Uint, st.zs.width = kW, st.zs.height = kH, st.zs.pitch = kW * 4;
    st.zs.mem = {kZ, kW * kH * 4};
    st.vp = {0, 0, kW, kH, 0, 1};
    st.ds.depth_write = true; // clears follow the depth write mask
    P::Clear zc;
    zc.mask = abi::kPipeClearDepth | abi::kPipeClearStencil, zc.depth = 1.0f, zc.stencil = 0x5a;
    bool ok = b->hw_fill_rect(b, 0, kW, 0, 0, kW, kH, 0x00112233);
    const uint32_t zclears = s.zclears;
    ok &= b->pipe_clear(b, st, zc);
    (void)fence_wait(d, fence_emit(d)); // executes the copy into the block copy, which then stays active
    CHECK(ok && d.accel->cs.size() == 1 && d.accel->cs[0].active && d.accel->zs.size() == 1 &&
              d.accel->zs[0].active,
          "depth clear accepted with active colour and zeta copies");
    // Rendering stands in for the GPU: a pixel written into the block copy must reach the pitch target.
    const uint64_t blk = d.accel->cs.size() ? d.accel->cs[0].mem.vram : 0;
    s.w32v(blk + Sim::blk_px(7, 5, kW), 0xffabcdef);
    // Readback through the system memory staging: from the active colour copy, without CPU reads of VRAM
    {
        CHECK(!b->hw_read_rect(b, 0, 0, kW * 4, 0, 4, 32, 8, nullptr), "no staging: gpu-srv reads");
        std::vector<uint8_t> sysmem(260 * 1024); // 256 KiB data, then the report page
        s.sys = &sysmem, s.sys_base = 0x40000000;
        d.stage.cpu = sysmem.data(), d.stage.phys = s.sys_base, d.stage.bytes = 256 * 1024, d.stage.mapped = false;
        d.stage.report = reinterpret_cast<uint32_t*>(sysmem.data() + 256 * 1024), d.stage.report_phys = s.sys_base + 256 * 1024;
        std::vector<uint32_t> rd(32 * 8);
        CHECK(!b->hw_read_rect(b, 0, 0, kW * 4, 0, 4, 16, 3, rd.data()), "small reads stay with gpu-srv");
        const uint32_t sw = s.sys_writes;
        bool rok = b->hw_read_rect(b, 0, 0, kW * 4, 0, 4, 32, 8, rd.data());
        CHECK(rok && rd[32 + 7] == 0xffabcdef && rd[0] == 0x00112233 && rd[255] == 0x00112233 &&
                  s.sys_writes - sw == 32 * 8 + 1 && px((5 * kW + 7) * 4) == 0x00112233 && d.accel->cs[0].active && s.bad == 0,
              "read_rect from the colour copy: %08x %08x, %u sysmem writes, %s", rd[32 + 7], rd[0], s.sys_writes - sw, s.why);
        // More rows than the staging holds: chunks of whole rows
        std::vector<uint32_t> big(size_t{kW} * 100);
        const uint32_t rds = s.rds;
        rok = b->hw_read_rect(b, 0, 0, kW * 4, 0, 0, kW, 100, big.data());
        std::fprintf(stdout, "read_rect %ux%u: %u MMIO reads, 0 BAR1 pixel reads (gpu-srv tex_read: %u)\n", kW, 100,
                     s.rds - rds, kW * 100);
        // Nothing queued since: the region is idle without a new fence
        const uint32_t seq = d.chan.seq;
        CHECK(b->hw_sync_read(b, 8u << 20, 0, 0, 4, 4) && d.chan.seq == seq, "idle sync_read emits no fence: %u", d.chan.seq - seq);
        // A passed fence only means PFIFO handed the work on: a CPU read still waits for PGRAPH idle
        s.gr_busy = 3;
        CHECK(b->hw_sync_read(b, 8u << 20, 0, 0, 4, 4) && s.gr_busy == 0, "sync_read waits for PGRAPH: %u", s.gr_busy);
        s.gr_busy = 0;
        // A sequence number handed out with nothing queued after the last fence still gets its fence
        const uint32_t ahead = next_seq(d);
        CHECK(fence_wait(d, ahead) && d.chan.seq == ahead && !d.chan.lost, "fence ahead emitted: %u %u", d.chan.seq, ahead);
        CHECK(rok && big[5 * kW + 7] == 0xffabcdef && big[99 * kW + 1023] == 0x00112233 && s.bad == 0,
              "read_rect in chunks: %08x %08x, %s", big[5 * kW + 7], big[99 * kW + 1023], s.why);
        // An unaligned pitch surface stays with gpu-srv
        CHECK(!b->hw_read_rect(b, 8u << 20, 0, 30 * 4, 0, 0, 30, 9, rd.data()), "unaligned pitch falls back");
        s.sys = nullptr;
        d.stage = {};
    }
    b->hw_flush(b);
    CHECK(s.zclears == zclears + 1 && s.bad == 0 && px((5 * kW + 7) * 4) == 0xffabcdef && px(0) == 0x00112233 &&
              !d.accel->cs[0].active && d.accel->zs[0].active,
          "flush writes colour back and keeps zeta resident: %08x %08x %08x, %s", px((5 * kW + 7) * 4), px(0), px(kZ),
          s.why);
    // The resolved copy still equals the pitch target: the next depth clear needs no load.
    const uint32_t bb = s.block_blits;
    ok = d.accel->cs[0].clean;
    ok &= b->pipe_clear(b, st, zc);
    (void)fence_wait(d, fence_emit(d));
    CHECK(ok && d.accel->cs[0].active && !d.accel->cs[0].clean && s.block_blits == bb && s.bad == 0,
          "clean copy used again without a load: %u copies", s.block_blits - bb);
    s.w32v(d.accel->zs[0].vram, 0x11223344);
    b->hw_wait_idle(b);
    CHECK(!d.accel->cs[0].active && !d.accel->cs[0].clean, "wait_idle leaves the colour copy to be reloaded");
    CHECK(px(kZ) == 0x11223344 && px(kZ + (kW * kH - 1) * 4) == 0x5affffff && !d.accel->zs[0].active && s.bad == 0,
          "wait_idle writes depth back: %08x %08x, %s", px(kZ), px(kZ + (kW * kH - 1) * 4), s.why);

    // A 2D fill after a depth clear resolves the copy first, so neither write is lost.
    ok = b->pipe_clear(b, st, zc);
    (void)fence_wait(d, fence_emit(d));
    s.w32v(blk + 8 * 4, 0xff445566);
    ok &= b->hw_fill_rect(b, 0, kW, 100, 0, 10, 1, 0x00778899);
    b->hw_wait_idle(b);
    CHECK(ok && px(8 * 4) == 0xff445566 && px(100 * 4) == 0x00778899 && !d.accel->cs[0].active && s.bad == 0 &&
              s.block_fills == 1,
          "fill after a depth clear goes to the active copy: %08x %08x %u, %s", px(8 * 4), px(100 * 4), s.block_fills,
          s.why);

    // Command buffer ends resolve only the displayed surface: a back buffer stays in its colour copy.
    constexpr uint32_t kBack = 8u << 20;
    P::State sb = st;
    sb.color[0].mem = {kBack, kW * kH * 4};
    ok = b->pipe_clear(b, sb, zc);
    b->hw_flush(b);
    const CSurf* back = nullptr;
    for (size_t i = 0; i < d.accel->cs.size(); ++i)
        if (d.accel->cs[i].key == d.scanout_vram + kBack) back = &d.accel->cs[i];
    CHECK(ok && back && back->active && s.bad == 0, "flush keeps a back buffer in its colour copy");
    b->hw_wait_idle(b);
    CHECK(back && !back->active, "wait_idle resolves the back buffer");

    // A stalled channel withdraws the 3D hooks and restores the 2D hooks before they go too.
    s.stall = true;
    ok = b->pipe_clear(b, st, zc);
    b->hw_wait_idle(b);
    CHECK(d.chan.lost && !b->hw_3d_accel && !b->hw_depth24 && !b->hw_fill_rect &&
              !b->hw_set_scanout == !d.accel->set_scanout && d.accel->cs.size() == 0,
          "lost channel drops 3D: %s", b->hw_info);
    CHECK(b->hw_lost && b->pipe_caps && b->pipe_draw && b->pipe_shader_create && b->pipe_clear,
          "the device is lost, its pipe hooks stay for gpu-srv to refuse its work, not draw in software");
}

// Programmable pipe: GLSL programs, buffer writes through SIFC R8, depth draws through the copies, indexed
// draws from buffer memory, clears, unsupported state left to software and the hand-back to fixed function.
static void test_pipe(const Case& c) {
    namespace P = gpu::pipe;
    namespace G = gpu::shader::glsl;
    Sim s(kVram);
    FbDev* b = boot(s, c);
    CHECK(b && b->pipe_draw && b->pipe_clear && b->pipe_write && b->pipe_draw_supported && b->pipe_tex_size && b->pipe_tex_write,
          "chipset %02x pipe hooks", c.chipset);
    if (!b || !b->pipe_draw) return;
    Device& d = dev(b);
    abi::PipeCaps caps{};
    b->pipe_caps(b, caps);
    CHECK(caps.level == static_cast<uint32_t>(abi::PipeLevel::kSm4) && caps.max_fs_units == 16, "pipe caps");
    // Format capabilities: Mesa nv50 "C" targets (16-bit normalized, 8-bit snorm) blend through RGBA32F shadows
    {
        auto fc = [&](abi::PipeFmt f) { return b->pipe_fmt_caps ? b->pipe_fmt_caps(b, f) : 0u; };
        constexpr uint32_t kRB = abi::kFmtCapRender | abi::kFmtCapBlend;
        CHECK((fc(abi::PipeFmt::kR8G8B8A8Unorm) & kRB) == kRB && (fc(abi::PipeFmt::kR16G16B16A16Float) & kRB) == kRB &&
                  (fc(abi::PipeFmt::kR16G16B16A16Unorm) & kRB) == kRB && (fc(abi::PipeFmt::kR8G8Snorm) & kRB) == kRB &&
                  (fc(abi::PipeFmt::kR32Uint) & kRB) == abi::kFmtCapRender &&
                  (fc(abi::PipeFmt::kZ24UnormS8Uint) & kRB) == abi::kFmtCapRender && !(fc(abi::PipeFmt::kBc1Unorm) & kRB) &&
                  (fc(abi::PipeFmt::kBc1Unorm) & abi::kFmtCapFilter) && !(fc(abi::PipeFmt::kR32Uint) & abi::kFmtCapFilter) &&
                  (fc(abi::PipeFmt::kR32G32B32Float) & abi::kFmtCapVertex),
              "format caps: RGBA8 %x RGBA16F %x RGBA16 %x RG8 snorm %x R32UI %x Z24S8 %x BC1 %x",
              fc(abi::PipeFmt::kR8G8B8A8Unorm), fc(abi::PipeFmt::kR16G16B16A16Float), fc(abi::PipeFmt::kR16G16B16A16Unorm),
              fc(abi::PipeFmt::kR8G8Snorm), fc(abi::PipeFmt::kR32Uint), fc(abi::PipeFmt::kZ24UnormS8Uint),
              fc(abi::PipeFmt::kBc1Unorm));
    }

    // One- and two-byte colour formats (GL_R8, GL_RG8 storage): sampled, rendered and blended (Mesa nv50_formats.c
    // R8_UNORM, R8G8_UNORM), and pitch targets of them clear only their own bytes
    {
        auto fc = [&](abi::PipeFmt f) { return b->pipe_fmt_caps ? b->pipe_fmt_caps(b, f) : 0u; };
        constexpr uint32_t kRbf = abi::kFmtCapRender | abi::kFmtCapBlend | abi::kFmtCapFilter;
        constexpr uint32_t kN8 = 44u << 20, kNw = 100, kNh = 6, kNp = 128;
        bool okn = true, bytes_ok = true;
        for (uint32_t nb = 1; nb <= 2; ++nb) {
            for (uint32_t i = 0; i < 2 * kNp * kNh; ++i) s.vram[kN8 + i] = 0xa5;
            P::State sn;
            sn.ncolor = 1;
            P::Surface& c = sn.color[0];
            c.fmt = nb == 1 ? abi::PipeFmt::kR8Unorm : abi::PipeFmt::kR8G8Unorm;
            c.width = kNw, c.height = kNh, c.pitch = kNp * nb, c.mem = {kN8, kNp * nb * kNh};
            sn.vp = {0, 0, kNw, kNh, 0, 1};
            P::Clear cc;
            cc.mask = abi::kPipeClearColor, cc.color[0] = 0.2f, cc.color[1] = 0.4f, cc.color[3] = 1.0f;
            okn &= b->pipe_clear(b, sn, cc);
            b->hw_wait_idle(b);
            for (uint32_t y = 0; y < kNh; ++y)
                for (uint32_t x = 0; x < kNp * nb; ++x) {
                    const uint8_t want = x >= kNw * nb ? 0xa5 : x % nb ? 0x66 : 0x33;
                    bytes_ok &= s.vram[kN8 + y * kNp * nb + x] == want;
                }
        }
        CHECK(okn && bytes_ok && (fc(abi::PipeFmt::kR8Unorm) & kRbf) == kRbf && (fc(abi::PipeFmt::kR8G8Unorm) & kRbf) == kRbf &&
                  s.bad == 0,
              "R8 and RG8 targets: clear %d bytes %d caps %x %x, %s", okn, bytes_ok, fc(abi::PipeFmt::kR8Unorm),
              fc(abi::PipeFmt::kR8G8Unorm), s.why);
    }

    {
        // formats GL 3.x requires colour-renderable, and the depth formats, render
        char miss[512];
        fmtreq::missing([&](abi::PipeFmt f) { return b->pipe_fmt_caps(b, f); }, miss, sizeof(miss));
        CHECK(b->pipe_fmt_caps && !miss[0], "required render formats without kFmtCapRender: %s", miss);
    }

    // Targets whose rows the 2D engine cannot copy in 4-byte texels (odd pitches of 1- and 2-byte texels, 16-byte
    // texels off a 16-byte base) draw through colour copies made on M2MF; the copies keep the bytes beside the rows
    {
        struct Case { abi::PipeFmt fmt; uint32_t bytes, w, pitch, off; };
        const Case cases[] = {{abi::PipeFmt::kR8Unorm, 1, 5, 5, 1}, {abi::PipeFmt::kR8G8Unorm, 2, 3, 6, 2},
                              {abi::PipeFmt::kR32G32B32A32Float, 16, 3, 48, 8}};
        constexpr uint32_t kU8 = 44u << 20, kUh = 3;
        for (const Case& k : cases) {
            const uint32_t span = k.pitch * kUh + 2 * k.off;
            for (uint32_t i = 0; i < span; ++i) s.vram[kU8 + i] = 0xa5;
            P::State su;
            su.ncolor = 1;
            P::Surface& c = su.color[0];
            c.fmt = k.fmt, c.width = k.w, c.height = kUh, c.pitch = k.pitch, c.mem = {kU8 + k.off, k.pitch * kUh};
            su.vp = {0, 0, static_cast<float>(k.w), kUh, 0, 1};
            P::Clear cc;
            cc.mask = abi::kPipeClearColor, cc.color[0] = 0.2f, cc.color[1] = 0.4f, cc.color[2] = 0.6f, cc.color[3] = 1.0f;
            const uint32_t m2 = s.m2mf, sw = s.bad;
            const bool ok = b->pipe_clear(b, su, cc);
            b->hw_wait_idle(b);
            bool bytes_ok = true;
            for (uint32_t i = 0; i < span; ++i) {
                const uint32_t o = i - k.off, x = o % k.pitch;
                uint8_t want = 0xa5;
                if (i >= k.off && o < k.pitch * kUh && x < k.w * k.bytes) {
                    const uint32_t ch = x % k.bytes;
                    if (k.bytes == 16) continue; // RGBA32_FLOAT clears are not modelled
                    want = ch ? 0x66 : 0x33;
                }
                bytes_ok &= s.vram[kU8 + i] == want;
            }
            CHECK(ok && bytes_ok && s.m2mf == m2 + 1 && s.bad == sw, // written back only: the clear fills the copy
                  "unaligned %u-byte target pitch %u at +%u clears through an M2MF copy: clear %d bytes %d, %u copies, %s",
                  k.bytes, k.pitch, k.off, ok, bytes_ok, s.m2mf - m2, s.why);
            if (b->hw_vram_free) b->hw_vram_free(b, kU8 + k.off, k.pitch * kUh); // drops the copy
        }
    }

    static const char vsrc[] = "uniform mat4 mvp; attribute vec4 pos; varying vec2 uv;\n"
                               "void main() { gl_Position = mvp * pos; uv = pos.xy; }\n";
    static const char fsrc[] = "uniform sampler2D t; varying vec2 uv;\n"
                               "void main() { gl_FragColor = texture2D(t, uv); }\n";
    auto* vsh = gpu::make<G::Shader>();
    auto* fsh = gpu::make<G::Shader>();
    auto* prg = gpu::make<G::Program>();
    bool ok = G::compile(gpu::shader::Stage::kVertex, vsrc, sizeof(vsrc) - 1, {}, *vsh) &&
              G::compile(gpu::shader::Stage::kFragment, fsrc, sizeof(fsrc) - 1, {}, *fsh) &&
              G::link(*vsh, *fsh, nullptr, 0, *prg);
    P::Shader* hvs = ok ? b->pipe_shader_create(b, prg->vs) : nullptr;
    P::Shader* hfs = ok ? b->pipe_shader_create(b, prg->fs) : nullptr;
    CHECK(hvs && hfs, "GLSL programs compiled for G80");
    if (!hvs || !hfs) return;

    // Buffers through pipe_write: vertices, 16-bit indices at an odd word offset, texels.
    constexpr uint32_t kC = 20u << 20, kZb = 21u << 20, kVb = 22u << 20, kIb = kVb + 0x1002, kTx = 23u << 20;
    constexpr uint32_t kW = 256, kH = 128;
    const float verts[12] = {0, 0, 0, 1, 1, 0, 0, 1, 0, 1, 0, 1};
    const uint16_t ind[7] = {9, 0, 1, 2, 2, 1, 0};
    const uint8_t ind8[5] = {7, 2, 1, 0, 1};
    const uint32_t ind32[3] = {1, 2, 0};
    std::vector<uint32_t> tex(64 * 64, 0xff204060u);
    const uint32_t sifcs = s.sifcs;
    ok = b->pipe_write(b, kVb, verts, sizeof(verts)) && b->pipe_write(b, kIb, ind, sizeof(ind)) &&
         b->pipe_write(b, kIb + 0x100, ind8, sizeof(ind8)) && b->pipe_write(b, kIb + 0x202, ind32, sizeof(ind32)) &&
         b->pipe_write(b, kTx, tex.data(), static_cast<uint32_t>(tex.size() * 4));
    b->hw_wait_idle(b);
    float vchk[12];
    uint16_t ichk[7];
    std::memcpy(vchk, &s.vram[kVb], sizeof(vchk));
    std::memcpy(ichk, &s.vram[kIb], sizeof(ichk));
    CHECK(ok && !std::memcmp(vchk, verts, sizeof(verts)) && !std::memcmp(ichk, ind, sizeof(ind)) &&
              s.v32(kTx + 4095 * 4) == 0xff204060u && s.v32(kTx + 4096 * 4) == 0 && s.sifcs == sifcs && s.bad == 0,
          "pipe_write of idle ranges through BAR1: %u SIFC transfers, %s", s.sifcs - sifcs, s.why);

    P::State st;
    st.ncolor = 1;
    P::Surface& c0 = st.color[0];
    c0.fmt = abi::PipeFmt::kB8G8R8A8Unorm, c0.width = kW, c0.height = kH, c0.pitch = kW * 4, c0.mem = {kC, kW * kH * 4};
    st.zs.fmt = abi::PipeFmt::kZ24UnormS8Uint, st.zs.width = kW, st.zs.height = kH, st.zs.pitch = kW * 4;
    st.zs.mem = {kZb, kW * kH * 4};
    st.vp = {0, 0, kW, kH, 0, 1};
    st.ds.depth_test = st.ds.depth_write = true;
    st.vs = hvs, st.fs = hfs;
    st.vb[0] = {{kVb, sizeof(verts)}, 16, 0};
    st.nattrib = 1;
    st.attrib[0] = {0, 0, abi::PipeFmt::kR32G32B32A32Float, 0};
    float mvp[16] = {2, 0, 0, 0, 0, 2, 0, 0, 0, 0, 1, 0, -1, -1, 0, 1};
    st.cb[0][0] = {reinterpret_cast<const uint8_t*>(mvp), {}, sizeof(mvp)};
    P::TexBinding& tb = st.tex[1][0];
    tb.tex.fmt = abi::PipeFmt::kB8G8R8A8Unorm, tb.tex.width = tb.tex.height = 64, tb.tex.mem = {kTx, 64 * 64 * 4};
    tb.samp.mip = abi::PipeMipFilter::kNone;

    P::Clear cl;
    cl.mask = abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearStencil;
    cl.color[0] = 1.0f, cl.color[3] = 1.0f, cl.depth = 1.0f, cl.stencil = 0x5a;
    const uint32_t clears = s.clears, zclears = s.zclears;
    ok = b->pipe_clear(b, st, cl);
    P::Draw dr;
    dr.count = 3;
    const uint32_t draws = s.draws, depth_draws = s.depth_draws;
    const uint32_t checks = d.accel->draw_checks;
    P::Draw marked = dr;
    marked.supported = true;
    ok &= b->pipe_draw_supported(b, st, dr) && b->pipe_draw(b, st, marked);
    CHECK(d.accel->draw_checks == checks + 1, "a draw gpu-srv marks as accepted by pipe_draw_supported is checked once");
    P::Draw empty = dr;
    empty.count = 0;
    CHECK(!b->pipe_draw(b, st, empty) && d.accel->draw_checks == checks + 2, "an unmarked draw is checked in pipe_draw");
    // The queued draw samples the texture: a write into it follows the draw through SIFC R8.
    const uint32_t sifcs2 = s.sifcs, texel = 0xff0a0b0cu;
    ok &= b->pipe_write(b, kTx + 8, &texel, 4) && s.v32(kTx + 8) == 0xff204060u;
    (void)fence_wait(d, fence_emit(d));
    const uint32_t vp_buf = cb_index(kStageVp, 1);
    uint32_t m0 = 0, m12 = 0;
    std::memcpy(&m0, &mvp[0], 4), std::memcpy(&m12, &mvp[12], 4);
    const uint32_t tic = s.st3[0x1448 + kStageFp * 8] >> 9;
    const uint64_t tic_at = d.accel->txc.vram + uint64_t{tic} * 32;
    CHECK(ok && s.clears == clears + 1 && s.zclears == zclears + 1 && s.zeta_dropped == 0 && s.draws == draws + 1 &&
              s.depth_draws == depth_draws + 1 && !s.rt_linear() && s.bad == 0,
          "pipe clear and depth draw through the copies: %u/%u clears, %u draws, %s", s.clears - clears,
          s.zclears - zclears, s.draws - draws, s.why);
    CHECK(s.sifcs == sifcs2 + 1 && s.v32(kTx + 8) == texel, "write into a sampled texture ordered after the draw");
    // New BOs clear with queued 2D fills (hw_vram_clear); a write right after it follows the fills
    {
        constexpr uint32_t kNb = 36u << 20, kNbBytes = 80u << 10;
        for (uint32_t i = 0; i < kNbBytes; i += 4) s.w32v(kNb + i, 0xffffffffu);
        const uint32_t fills0 = s.fills, word = 0x12345678u;
        const bool okc = b->hw_vram_clear && b->hw_vram_clear(b, kNb, kNbBytes) && b->pipe_write(b, kNb + 4, &word, 4);
        (void)fence_wait(d, fence_emit(d));
        bool zero = true;
        for (uint32_t i = 0; i < kNbBytes; i += 4) zero &= i == 4 || s.v32(kNb + i) == 0;
        CHECK(okc && zero && s.v32(kNb + 4) == word && s.fills == fills0 + 1 && s.bad == 0,
              "new BO cleared by queued 2D fills, later write kept: ok %d zero %d %08x fills %u, %s", okc, zero,
              s.v32(kNb + 4), s.fills - fills0, s.why);
    }
    CHECK(s.cb[vp_buf << 16 | 0] == m0 && s.cb[vp_buf << 16 | 12] == m12 && (s.st3[0x1448 + kStageFp * 8] & 1) &&
              tic >= kTexAccel && tic < kTexEntries && s.v32(tic_at + 4) == lo(kVmBase + d.scanout_vram + kTx) &&
              s.v32(tic_at + 12) == 256 && s.v32(tic_at + 16) == 64 && s.v32(tic_at + 20) == (0x10000u | 64),
          "uniforms in c[1] of the VP, pitch TIC %u: %08x %08x", tic, s.v32(tic_at + 4), s.v32(tic_at + 12));
    CHECK(s.st3[0x900 + 4] == hi(kVmBase + d.scanout_vram + kVb) && s.st3[0x900 + 8] == lo(kVmBase + d.scanout_vram + kVb) &&
              s.st3[0x900] == (0x20000000u | 16) && (s.st3[0x1ac0] & 0x1f) == 0,
          "vertex fetch from the buffer: %08x %08x", s.st3[0x900], s.st3[0x908]);

    // Uniforms in a buffer object: CB_DEF points c[1] of the VP at the BO (Mesa nv50_constbufs_validate) and the
    // constant cache is flushed; user constants define the driver buffer again.
    {
        constexpr uint32_t kCbo = kVb + 0x8000;
        P::State so = st;
        so.cb[0][0] = {nullptr, {kCbo, 256}, 256}; // whole 256-byte units bind in place
        bool okw = b->pipe_write(b, kCbo, mvp, sizeof(mvp));
        const uint32_t flushes = s.cb_flushes;
        const bool oko = okw && b->pipe_draw_supported(b, so, dr) && b->pipe_draw(b, so, dr);
        (void)fence_wait(d, fence_emit(d));
        const uint64_t va = kVmBase + d.scanout_vram + kCbo;
        const bool def_bo = s.st3[0x1280] == hi(va) && s.st3[0x1284] == lo(va) && s.st3[0x1288] == (vp_buf << 16 | 0x100) &&
                            s.st3[0x1694] == (vp_buf << 12 | 1u << 8 | kProgVp | 1) && s.cb_flushes > flushes;
        const bool okc = b->pipe_draw(b, st, dr);
        (void)fence_wait(d, fence_emit(d));
        const uint64_t dva = d.accel->cb.va() + cb_offset(kStageVp, 1);
        const bool def_drv = s.st3[0x1280] == hi(dva) && s.st3[0x1284] == lo(dva) && s.st3[0x1288] == (vp_buf << 16 | (cb_bytes(1) & 0xffff));
        P::State su = so;
        su.cb[0][0].mem.vram = kCbo + 16; // UBO offsets are 256-byte aligned
        const bool refused = !b->pipe_draw_supported(b, su, dr) && b->pipe_reason &&
                             !std::strcmp(b->pipe_reason, "constant buffer object size or alignment");
        CHECK(oko && def_bo && okc && def_drv && refused && s.bad == 0, "constant buffer object: %08x %08x %08x, %s",
              s.st3[0x1280], s.st3[0x1284], s.st3[0x1288], s.why);
        // Uniform blocks in pipe cbufs 1 and 12 of both stages (hardware slots 2 and 13); their 48-byte ranges
        // end inside a 256-byte unit, so they read from zero-padded copies in the driver buffers
        Prog* const pr[2] = {reinterpret_cast<Prog*>(hvs), reinterpret_cast<Prog*>(hfs)};
        const uint32_t masks[2] = {pr[0]->p.cbuf_mask, pr[1]->p.cbuf_mask};
        P::State sb = st;
        const uint32_t kSlots[2] = {1, 12};
        for (uint32_t st_ = 0; st_ < 2; ++st_) {
            pr[st_]->p.cbuf_mask |= 1u << 2 | 1u << 13;
            for (uint32_t k = 0; k < 2; ++k)
                sb.cb[st_][kSlots[k]] = {nullptr, {kCbo + 0x100 * (1 + st_ * 2 + k), 48}, 48};
        }
        const bool okb = b->pipe_draw_supported(b, sb, dr) && b->pipe_draw(b, sb, dr);
        (void)fence_wait(d, fence_emit(d));
        bool slots = okb;
        const uint32_t stages[2] = {kStageVp, kStageFp}, progs[2] = {kProgVp, kProgFp};
        for (uint32_t st_ = 0; st_ < 2; ++st_)
            for (uint32_t k = 0; k < 2; ++k) {
                const uint32_t hw = kSlots[k] + 1, buf = cb_index(stages[st_], hw);
                const uint64_t bva = d.accel->cb.va() + cb_offset(stages[st_], hw);
                slots &= buf < 128 && s.cb_def[buf] == (bva << 16 | 0x100) &&
                         s.prog_cb[progs[st_] >> 4 << 4 | hw] == (buf << 12 | hw << 8 | progs[st_] | 1);
            }
        for (uint32_t st_ = 0; st_ < 2; ++st_) pr[st_]->p.cbuf_mask = masks[st_];
        CHECK(slots && s.bad == 0, "uniform blocks in cbufs 1 and 12 of the VP and FP: %s, %s",
              b->pipe_reason ? b->pipe_reason : "", s.why);
        // A range ending inside a 256-byte unit: M2MF copies it into the driver buffer and zeros follow up to the unit end
        constexpr uint32_t kU = 34u << 20;
        for (uint32_t i = 0; i < 64; ++i) s.w32v(kU + i * 4, 0x40000000u + i);
        P::State sp = st;
        sp.cb[0][0] = {nullptr, {kU, 20}, 20};
        const uint32_t m2 = s.m2mf;
        bool oku = b->pipe_draw_supported(b, sp, dr) && b->pipe_draw(b, sp, dr);
        (void)fence_wait(d, fence_emit(d));
        const uint64_t pva = uint64_t{s.st3[0x1280]} << 32 | s.st3[0x1284];
        const bool zeros = s.cb[vp_buf << 16 | 5] == 0 && s.cb[vp_buf << 16 | 63] == 0 && !s.cb.count(vp_buf << 16 | 64);
        CHECK(oku && s.m2mf == m2 + 1 && pva == dva && s.st3[0x1288] == (vp_buf << 16 | 256) && zeros &&
                  s.v32(d.accel->cb.vram + cb_offset(kStageVp, 1) + 16) == 0x40000004u && s.bad == 0,
              "partial uniform buffer unit through a padded copy: m2mf %u def %llx %08x, %s", s.m2mf - m2,
              static_cast<unsigned long long>(pva), s.st3[0x1288], s.why);
        oku = b->pipe_draw(b, st, dr);
        (void)fence_wait(d, fence_emit(d));
        CHECK(oku && s.st3[0x1288] == (vp_buf << 16 | (cb_bytes(1) & 0xffff)) && s.cb[vp_buf << 16 | 0] == m0 && s.bad == 0,
              "inline uniforms after the padded copy: def %08x %08x, %s", s.st3[0x1288], s.cb[vp_buf << 16 | 0], s.why);
        // Stream output of gl_Position and uv (pre-NVA0, Mesa nv50_stream_output_validate): one interleaved buffer of
        // 6 components, the captured slots map to STRMOUT_MAP offsets; rasterizer discard clears RASTERIZE_ENABLE
        {
            constexpr uint32_t kSo = 35u << 20;
            const auto& outs = prg->vs.outputs;
            uint8_t uv_sem = 0, uv_idx = 0;
            for (const auto& o : outs)
                if (o.sem != gpu::shader::Sem::kPosition) uv_sem = static_cast<uint8_t>(o.sem), uv_idx = o.index;
            const P::StreamDecl decl[2] = {{gpu::shader::Sem::kPosition, 0, 0, 4, 0, 0},
                                           {static_cast<gpu::shader::Sem>(uv_sem), uv_idx, 0, 2, 0, 16}};
            P::State sx = st;
            sx.so.nbuf = 1, sx.so.ndecl = 2, sx.so.decl = decl;
            sx.so.buf[0] = {{kSo, 24 * 4 + 8}, 24};
            sx.rs.flags |= abi::kPipeRsDiscard;
            const bool okx = b->pipe_draw_supported(b, sx, dr) && b->pipe_draw(b, sx, dr);
            (void)fence_wait(d, fence_emit(d));
            const uint64_t sva = kVmBase + d.scanout_vram + kSo;
            const uint32_t m = s.st3[0x16ac];
            uint32_t offs = 0, seen = 0;
            for (uint32_t c = 0; c < m; ++c) {
                const uint32_t v = s.st3[0x1480 + c / 4 * 4] >> (c % 4 * 8) & 0xff;
                if (v & 0x80) offs |= 1u << (v & 0x7f), ++seen;
            }
            CHECK(okx && s.st3[0x17b8] == 1 && s.st3[0x17b4] == 0 && s.st3[0x1294] == (1u | 24u << 8) &&
                      s.st3[0x1a80] == hi(sva) && s.st3[0x1a84] == lo(sva) && s.st3[0x1a88] == 6 && s.st3[0xda8] == 1 &&
                      offs == 0x3f && seen == 6 && s.bad == 0,
                  "stream output: enable %u raster %u ctrl %08x attribs %u limit %u offsets %x, %s %s", s.st3[0x17b8],
                  s.st3[0x17b4], s.st3[0x1294], s.st3[0x1a88], s.st3[0xda8], offs, s.why, d.status);
            // the next draw without stream output turns it off and rasterizes again
            const bool okn = b->pipe_draw(b, st, dr);
            (void)fence_wait(d, fence_emit(d));
            CHECK(okn && s.st3[0x17b8] == 0 && s.st3[0x17b4] == 1 && s.st3[0xda8] == 0 && s.bad == 0,
                  "stream output off: enable %u raster %u, %s", s.st3[0x17b8], s.st3[0x17b4], s.why);
            // separate buffers whose stride differs from their components are refused
            P::State sy = sx;
            const P::StreamDecl sep[2] = {decl[0], {decl[1].sem, decl[1].index, 0, 2, 1, 0}};
            sy.so.nbuf = 2, sy.so.decl = sep, sy.so.buf[0].stride = 16, sy.so.buf[1] = {{kSo + 4096, 64}, 12};
            CHECK(!b->pipe_draw_supported(b, sy, dr), "separate stream buffer with a gap refused");
        }
    }
    // Uniforms up to 64 KiB (4096 vec4, Mesa max_const_buffer0_size) go to the driver's c[1]
    {
        std::vector<uint32_t> big(0x4000, 0);
        std::memcpy(big.data(), mvp, sizeof(mvp));
        big[0x3fff] = 0x12345678;
        P::State sg = st;
        sg.cb[0][0] = {reinterpret_cast<const uint8_t*>(big.data()), {}, 0x10000};
        const bool okg = b->pipe_draw_supported(b, sg, dr) && b->pipe_draw(b, sg, dr);
        (void)fence_wait(d, fence_emit(d));
        P::State so = sg;
        so.cb[0][0].bytes = 0x10010;
        const bool refused = !b->pipe_draw_supported(b, so, dr);
        CHECK(okg && refused && s.cb[vp_buf << 16 | 0x3fff] == 0x12345678 && s.bad == 0, "64 KiB of uniforms in c[1], %s", s.why);
        (void)b->pipe_draw(b, st, dr);
        (void)fence_wait(d, fence_emit(d));
    }
    // A full code window evicts its programs; their next draw uploads them again at a new START_ID.
    {
        Prog* fp = reinterpret_cast<Prog*>(hfs);
        std::vector<Prog*> fill;
        const uint32_t epoch = d.accel->code_epoch;
        while (d.accel->code_epoch == epoch && fill.size() < 16) {
            Prog* f = gpu::make<Prog>();
            f->stage = gpu::shader::Stage::kFragment, f->evictable = true;
            f->p.code.resize(kCodeStage / 4 / 4); // a quarter window of zero words
            if (!code_upload(d, *f)) break;
            fill.push_back(f);
        }
        const bool evicted = d.accel->code_epoch != epoch && !fp->bytes;
        const bool okr = b->pipe_draw(b, st, dr);
        (void)fence_wait(d, fence_emit(d));
        CHECK(evicted && okr && fp->bytes && s.st3[0x1414] == fp->off && s.bad == 0,
              "code window eviction and re-upload: %zu fills, START_ID %x off %x, %s", fill.size(), s.st3[0x1414],
              fp->off, s.why);
        for (Prog* f : fill) code_free(d, *f), gpu::destroy(f);
    }
    // A program larger than the code window grows it (up to the 16 MiB branch targets reach); code already in the
    // window keeps its offset and moves along, FP_ADDRESS points at the new window.
    {
        Prog* keep = gpu::make<Prog>();
        keep->stage = gpu::shader::Stage::kFragment;
        keep->p.code.resize(16);
        for (uint32_t i = 0; i < 16; ++i) keep->p.code[i] = 0xc0de0000u | i;
        const bool okk = code_upload(d, *keep);
        const uint32_t koff = keep->off;
        Prog* big = gpu::make<Prog>();
        big->stage = gpu::shader::Stage::kFragment, big->evictable = true;
        big->p.code.resize(3 * kCodeStage / 2 / 4);
        big->p.code.back() = 0xb16c0de0u;
        const bool okb = code_upload(d, *big);
        const Mem w = d.accel->code[1];
        const bool moved = okk && okb && w.size == 4 * kCodeStage && d.vrd32(w.vram + koff + 15 * 4) == 0xc0de000fu &&
                           d.vrd32(w.vram + big->off + (big->p.code.size() - 1) * 4) == 0xb16c0de0u;
        const bool okr = b->pipe_draw(b, st, dr);
        (void)fence_wait(d, fence_emit(d));
        Prog* fp = reinterpret_cast<Prog*>(hfs);
        CHECK(moved && okr && s.st3[0x0fa4] == hi(w.va()) && s.st3[0x0fa8] == lo(w.va()) && fp->bytes &&
                  s.st3[0x1414] == fp->off && s.bad == 0,
              "code window growth: window %llx bytes at %llx, FP_ADDRESS %08x%08x, %s", (unsigned long long)w.size,
              (unsigned long long)w.va(), s.st3[0x0fa4], s.st3[0x0fa8], s.why);
        code_free(d, *big), gpu::destroy(big);
        code_free(d, *keep), gpu::destroy(keep);
    }
    // More l[] than the TLS area holds grows it (Mesa nv50_tls_realloc) and points LOCAL_ADDRESS at the new area
    {
        static const char vt[] = "attribute vec4 pos;\nvoid main() { gl_Position = pos; }\n";
        static const char ft[] = "uniform int k;\nvoid main() {\n    vec4 a[1024];\n"
                                 "    for (int i = 0; i < 1024; ++i) a[i] = vec4(float(i));\n    gl_FragColor = a[k];\n}\n";
        auto* sv = gpu::make<G::Shader>();
        auto* sf = gpu::make<G::Shader>();
        auto* pt = gpu::make<G::Program>();
        const bool okg = G::compile(gpu::shader::Stage::kVertex, vt, sizeof(vt) - 1, {}, *sv) &&
                         G::compile(gpu::shader::Stage::kFragment, ft, sizeof(ft) - 1, {}, *sf) && G::link(*sv, *sf, nullptr, 0, *pt);
        const uint32_t before = d.accel->tls_thread;
        P::Shader* ht = okg ? b->pipe_shader_create(b, pt->fs) : nullptr;
        b->hw_wait_idle(b);
        const uint64_t va = d.accel->tls.va();
        const bool grown = ht && before == kTlsThreadMin && d.accel->tls_thread == 0x4000 &&
                           d.accel->tls.size == uint64_t{0x4000} * d.accel->tp2 * d.accel->mps * 32 * 32 &&
                           s.st3[0x12d8] == hi(va) && s.st3[0x12dc] == lo(va) && s.st3[0x12e0] == 11;
        P::State stl = st;
        stl.fs = ht;
        static const int32_t kidx[4] = {5, 0, 0, 0};
        stl.cb[1][0] = {reinterpret_cast<const uint8_t*>(kidx), {}, sizeof(kidx)};
        const bool okd = grown && b->pipe_draw_supported(b, stl, dr) && b->pipe_draw(b, stl, dr);
        b->hw_wait_idle(b);
        // Chips with many MPs need more than the test VRAM: the program is declined, the old area kept
        const uint64_t need = uint64_t{0x4000} * d.accel->tp2 * d.accel->mps * 32 * 32;
        const bool declined = !ht && need > kVram / 2 && d.accel->tls_thread == before && b->pipe_reason &&
                              !std::strcmp(b->pipe_reason, "no VRAM for the program's local memory");
        CHECK(okg && ((grown && okd) || declined) && s.bad == 0,
              "TLS area for 16 KiB per thread (%llu MiB): %u bytes per thread, LOCAL_ADDRESS %08x %08x %x, %s %s",
              static_cast<unsigned long long>(need >> 20), d.accel->tls_thread, s.st3[0x12d8], s.st3[0x12dc],
              s.st3[0x12e0], b->pipe_reason ? b->pipe_reason : "", s.why);
        if (ht) b->pipe_shader_destroy(b, ht);
        gpu::destroy(pt), gpu::destroy(sf), gpu::destroy(sv);
    }

    // The border colour goes into the TSC through the texture swizzle (texwrap bordercolor_swizzled): the TIC
    // swizzle does not apply to it on G80
    {
        P::State sb = st;
        P::TexBinding& bb = sb.tex[1][0];
        bb.tex.swizzle[0] = abi::kPipeSwzB, bb.tex.swizzle[1] = abi::kPipeSwzR, bb.tex.swizzle[2] = abi::kPipeSwzG;
        bb.tex.swizzle[3] = abi::kPipeSwz1;
        bb.samp.wrap[0] = bb.samp.wrap[1] = abi::PipeWrap::kClampToBorder;
        const float bc[4] = {0.1f, 0.9f, 0.5f, 0.8f};
        for (uint32_t k = 0; k < 4; ++k) bb.samp.border[k] = bc[k];
        const uint32_t bad = s.bad;
        const bool okb = b->pipe_draw_supported(b, sb, dr) && b->pipe_draw(b, sb, dr);
        (void)fence_wait(d, fence_emit(d));
        const uint32_t tic = s.st3[0x1448 + kStageFp * 8] >> 9;
        const uint64_t at = d.accel->txc.vram + 0x10000 + uint64_t{tic} * 32;
        float got[4];
        for (uint32_t k = 0; k < 4; ++k) got[k] = __builtin_bit_cast(float, s.v32(at + 16 + k * 4));
        CHECK(okb && got[0] == 0.5f && got[1] == 0.1f && got[2] == 0.9f && got[3] == 1.0f && s.bad == bad,
              "swizzled border colour: TSC %g %g %g %g, %s", got[0], got[1], got[2], got[3], s.why);
        // shadow samplers keep the border depth in R unswizzled (Mesa: the depth mode does not swizzle the border)
        bb.samp.compare = static_cast<uint32_t>(abi::PipeCompare::kLess), bb.tex.fmt = abi::PipeFmt::kZ32Float;
        const bool okc = b->pipe_draw_supported(b, sb, dr) && b->pipe_draw(b, sb, dr);
        (void)fence_wait(d, fence_emit(d));
        const uint32_t tic2 = s.st3[0x1448 + kStageFp * 8] >> 9;
        const uint64_t at2 = d.accel->txc.vram + 0x10000 + uint64_t{tic2} * 32;
        for (uint32_t k = 0; k < 4; ++k) got[k] = __builtin_bit_cast(float, s.v32(at2 + 16 + k * 4));
        CHECK(okc && got[0] == 0.1f && got[1] == 0.9f && got[2] == 0.5f && got[3] == 0.8f && s.bad == bad,
              "shadow sampler border colour: ok %d TSC %g %g %g %g, %s", okc, got[0], got[1], got[2], got[3], s.why);
    }

    // texelFetch reads levels by number: a non-mipmapped sampler still gets every level in the TIC (general-rasterpos
    // glsl_vs_tex1D fetches level 1 with a GL_NEAREST minification filter)
    {
        static const char vt[] = "attribute vec4 pos;\nvoid main() { gl_Position = pos; }\n";
        static const char ft[] = "#version 130\nuniform sampler2D t;\nvoid main() { gl_FragColor = texelFetch(t, ivec2(1, 1), 1); }\n";
        auto* sv = gpu::make<G::Shader>();
        auto* sf = gpu::make<G::Shader>();
        auto* pt = gpu::make<G::Program>();
        G::Options o130;
        o130.max_version = 130;
        const bool okg = G::compile(gpu::shader::Stage::kVertex, vt, sizeof(vt) - 1, {}, *sv) &&
                         G::compile(gpu::shader::Stage::kFragment, ft, sizeof(ft) - 1, o130, *sf) && G::link(*sv, *sf, nullptr, 0, *pt);
        P::Shader* hf = okg ? b->pipe_shader_create(b, pt->fs) : nullptr;
        constexpr uint32_t kTf = 45u << 20;
        P::State sf2 = st;
        sf2.fs = hf, sf2.cb[1][0] = {};
        P::TexBinding& fb2 = sf2.tex[1][0];
        fb2.tex = {}, fb2.tex.fmt = abi::PipeFmt::kB8G8R8A8Unorm, fb2.tex.width = fb2.tex.height = 8, fb2.tex.levels = 2;
        fb2.tex.mem = {kTf, (64 + 16) * 4}, fb2.samp = {}, fb2.samp.mip = abi::PipeMipFilter::kNone;
        for (uint32_t i = 0; i < 64 + 16; ++i) s.w32v(kTf + i * 4, i < 64 ? 0xff000000u : 0xff0000ffu + i);
        const uint32_t bad = s.bad;
        const bool okd = hf && b->pipe_draw_supported(b, sf2, dr) && b->pipe_draw(b, sf2, dr);
        (void)fence_wait(d, fence_emit(d));
        const uint32_t tic = s.st3[0x1448 + kStageFp * 8] >> 9;
        const uint64_t at = d.accel->txc.vram + uint64_t{tic} * 32;
        const uint32_t w5 = s.v32(at + 20);
        CHECK(okd && (w5 >> 28) == 1 && s.bad == bad, "texel fetch of level 1 without a mipmap filter: TIC word 5 %08x, %s %s", w5,
              b->pipe_reason ? b->pipe_reason : "", s.why);
        if (hf) b->pipe_shader_destroy(b, hf);
        gpu::destroy(pt), gpu::destroy(sf), gpu::destroy(sv);
    }

    // Indexed draws: index data fetched from the buffer through a no-prefetch IB entry.
    st.ib = {{kIb, sizeof(ind)}, 2, false, 0xffffffffu};
    dr.indexed = true, dr.first = 1, dr.count = 6;
    const uint32_t idraws = s.indexed_draws;
    ok = b->pipe_draw(b, st, dr);
    (void)fence_wait(d, fence_emit(d));
    const std::vector<uint32_t> want16 = {0, 1, 2, 2, 1, 0};
    bool ok16 = ok && s.last_idx == want16;
    st.ib = {{kIb + 0x100, sizeof(ind8)}, 1, false, 0xffffffffu};
    dr.count = 3;
    ok = b->pipe_draw(b, st, dr);
    (void)fence_wait(d, fence_emit(d));
    const std::vector<uint32_t> want8 = {2, 1, 0};
    bool ok8 = ok && s.last_idx == want8;
    st.ib = {{kIb + 0x202, sizeof(ind32)}, 4, false, 0xffffffffu};
    dr.first = 0;
    ok = b->pipe_draw(b, st, dr);
    (void)fence_wait(d, fence_emit(d));
    const std::vector<uint32_t> want32 = {1, 2, 0};
    CHECK(ok16 && ok8 && ok && s.last_idx == want32 && s.indexed_draws == idraws + 3 && s.bad == 0,
          "indexed draws from buffer memory (u16 odd start, u8, u32): %s", s.why);
    // Primitive restart only with a restart index the index type can hold (GL 4.6 section 10.3.6)
    {
        const struct { uint32_t off, bytes, index, on; } rs[] = {
            {0, 2, 0x10002, 0}, {0, 2, 0xffff, 1}, {0x100, 1, 0x102, 0}, {0x202, 4, 0x10002, 1}};
        bool okr = true;
        for (const auto& r : rs) {
            st.ib = {{kIb + r.off, 12}, r.bytes, true, r.index};
            okr = b->pipe_draw(b, st, dr) && okr;
            (void)fence_wait(d, fence_emit(d));
            okr = okr && s.st3[0x1644] == r.on && (!r.on || s.st3[0x1648] == r.index);
        }
        CHECK(okr && s.bad == 0, "primitive restart only with a restart index of the index type: %s", s.why);
        st.ib.restart = false;
    }
    // Per-vertex edge flags: runs of one flag as VB_FIRST ranges or inline indices, EDGEFLAG between them
    {
        constexpr uint32_t kEf = 41u << 20;
        const uint8_t fl[6] = {1, 1, 0, 0, 1, 1};
        for (uint32_t i = 0; i < 6; ++i) s.vram[d.scanout_vram + kEf + i * 4] = fl[i];
        const P::IndexBuffer ib0 = st.ib;
        const uint32_t bad = s.bad, n = s.draws;
        st.edge = {{kEf, 24}, 4, true};
        dr.indexed = false, dr.first = 0, dr.count = 6;
        s.edge_trace.clear();
        const bool oka = b->pipe_draw_supported(b, st, dr) && b->pipe_draw(b, st, dr);
        (void)fence_wait(d, fence_emit(d));
        const std::vector<uint32_t> wa = {0xe0000001u, 2, 0xe0000000u, 2u << 16 | 2, 0xe0000001u, 4u << 16 | 2, 0xe0000001u};
        const std::vector<uint32_t> ta = s.edge_trace;
        // u16 indices 0 1 2 2 1 0 of ind at kIb + 2: flags 1 1 0 0 1 1
        st.ib = {{kIb, sizeof(ind)}, 2, false, 0xffffffffu};
        dr.indexed = true, dr.first = 1, dr.count = 6;
        s.edge_trace.clear();
        const bool oki = b->pipe_draw(b, st, dr);
        (void)fence_wait(d, fence_emit(d));
        const std::vector<uint32_t> wi = {0xe0000001u, 0xe0000000u, 0xe0000001u, 0xe0000001u};
        CHECK(oka && oki && ta == wa && s.edge_trace == wi && s.last_idx == std::vector<uint32_t>({0, 1, 2, 2, 1, 0}) &&
                  s.draws == n + 2 && s.bad == bad,
              "edge flag runs: ok %d %d trace %zu/%zu entries, %s", oka, oki, ta.size(), s.edge_trace.size(), s.why);
        st.edge = {}, st.ib = ib0;
    }
    // Index data beyond one IB entry (2^21 - 1 words) continues the long header's count in further entries
    {
        constexpr uint32_t kBig = 40u << 20, kN = kIbMaxWords + 4; // a triangle list
        for (uint32_t i = 0; i < kN; ++i) s.w32v(d.scanout_vram + kBig + i * 4ull, i % 3);
        const P::IndexBuffer ib0 = st.ib;
        st.ib = {{kBig, uint64_t{kN} * 4}, 4, false, 0xffffffffu};
        dr.first = 0, dr.count = kN;
        const uint32_t bad = s.bad;
        const bool okb = b->pipe_draw(b, st, dr);
        (void)fence_wait(d, fence_emit(d));
        const bool idx = s.last_idx.size() == kN && s.last_idx[kIbMaxWords - 2] == (kIbMaxWords - 2) % 3 &&
                         s.last_idx[kIbMaxWords - 1] == (kIbMaxWords - 1) % 3 && s.last_idx[kN - 1] == (kN - 1) % 3;
        CHECK(okb && idx && s.bad == bad, "%u indices over two IB entries: ok %d got %zu, %s / %s", kN, okb, s.last_idx.size(), s.why,
              b->pipe_reason ? b->pipe_reason : "");
        st.ib = ib0, dr.count = 3;
    }

    // Rendering stands in for the GPU: the copy reaches the pitch target at wait_idle.
    CSurf* cs = csurf_find(*d.accel, d.scanout_vram + kC, kW * 4);
    CHECK(cs && cs->active, "colour copy active after pipe draws");
    if (cs) s.w32v(cs->mem.vram + Sim::blk_px(5, 3, kW), 0xff00ff00u);
    b->hw_wait_idle(b);
    CHECK(s.v32(kC + (3 * kW + 5) * 4) == 0xff00ff00u && s.v32(kC + (kH * kW - 1) * 4) == 0xffff0000u &&
              (s.v32(kZb) & 0xffffff) == 0xffffff && s.v32(kZb) >> 24 == 0x5a && s.bad == 0,
          "wait_idle resolves colour and zeta: %08x %08x %08x", s.v32(kC + (3 * kW + 5) * 4),
          s.v32(kC + (kH * kW - 1) * 4), s.v32(kZb));

    // gltest 11..16 on the copies: full clear, a scissored draw without depth, depth draws, then 1x1 reads
    // twice each; every read must show the copy's pixel in the pitch target, never older pitch data.
    {
        b->hw_wait_idle(b);
        for (uint32_t i = 0; i < kW * kH; ++i) s.w32v(kC + i * 4, 0x00000000u); // stale pitch: black
        P::Clear cc;
        cc.mask = abi::kPipeClearColor | abi::kPipeClearDepth;
        cc.color[0] = 0.2f, cc.color[1] = 0.4f, cc.color[2] = 0.6f, cc.color[3] = 1.0f, cc.depth = 1.0f;
        bool oks = b->pipe_clear(b, st, cc);
        const uint32_t want = 0xff336699u;
        auto read2 = [&](uint32_t x, uint32_t y, const char* what) {
            for (int k = 0; k < 2; ++k) {
                s.w32v(kC + (y * kW + x) * 4, 0x00000000u);
                const bool r = b->hw_sync_read(b, kC, x, y, 1, 1);
                const uint32_t got = s.v32(kC + (y * kW + x) * 4);
                const CSurf* c2 = csurf_find(*d.accel, d.scanout_vram + kC, kW * 4);
                CHECK(r && got == want && c2 && c2->active && d.accel->cs.size() == 1 && s.bad == 0,
                      "%s read %d at (%u,%u): %08x, %zu copies, %s", what, k, x, y, got, d.accel->cs.size(), s.why);
            }
        };
        P::State sn = st;
        sn.zs = {};
        sn.ds.depth_test = sn.ds.depth_write = false;
        sn.scissor_en = true, sn.scissor = {100, 20, 40, 40};
        P::Draw hd;
        hd.count = 3;
        oks &= b->pipe_draw_supported(b, sn, hd) && b->pipe_draw(b, sn, hd);
        CHECK(oks, "scissored draw without depth on the copy");
        read2(120, 40, "after the scissored draw");
        read2(90, 40, "outside the scissor");
        P::State sd = st;
        sd.vp.znear = 0.0f, sd.vp.zfar = 0.3f;
        oks = b->pipe_draw(b, sd, hd) && b->pipe_draw(b, sn, hd);
        CHECK(oks, "depth-range draw, then without depth");
        read2(60, 100, "after depth draws");
        read2(200, 10, "untouched area");
    }
    // A freed BO takes its copies along: a new BO at its address must not inherit the colour or zeta copy.
    {
        P::Clear fc;
        fc.mask = abi::kPipeClearColor | abi::kPipeClearDepth;
        fc.color[1] = 1.0f, fc.depth = 0.5f;
        P::Draw fd;
        fd.count = 3;
        bool okf = b->pipe_clear(b, st, fc) && b->pipe_draw(b, st, fd);
        CHECK(okf && csurf_find(*d.accel, d.scanout_vram + kC, kW * 4) && zeta_find(*d.accel, d.scanout_vram + kZb),
              "copies of the BOs before the free");
        b->hw_wait_idle(b);
        s.w32v(kC, 0x12345678u), s.w32v(kZb, 0x9abcdef0u);
        CHECK(b->hw_vram_free, "hw_vram_free hook");
        if (b->hw_vram_free) b->hw_vram_free(b, kC, kW * kH * 4), b->hw_vram_free(b, kZb, kW * kH * 4);
        b->hw_wait_idle(b);
        CHECK(!csurf_find(*d.accel, d.scanout_vram + kC, kW * 4) && !zeta_find(*d.accel, d.scanout_vram + kZb) &&
                  s.v32(kC) == 0x12345678u && s.v32(kZb) == 0x9abcdef0u && s.bad == 0,
              "freed BOs drop their copies unresolved: %zu colour, %zu zeta copies, %s", d.accel->cs.size(),
              d.accel->zs.size(), s.why);
        // The new depth BO at the address is half as tall: its zeta copy has the new size
        P::State sh = st;
        sh.zs.height = kH / 2, sh.zs.mem = {kZb, kW * kH * 2};
        sh.color[0].height = kH / 2;
        sh.vp = {0, 0, kW, kH / 2, 0, 1};
        s.w32v(kZb + kW * kH * 2, 0x0badf00du); // past the new BO
        okf = b->pipe_clear(b, sh, fc) && b->pipe_draw(b, sh, fd);
        b->hw_wait_idle(b);
        const ZSurf* nz = zeta_find(*d.accel, d.scanout_vram + kZb);
        CHECK(okf && nz && nz->height == kH / 2 && s.v32(kZb + kW * kH * 2) == 0x0badf00du && s.bad == 0,
              "new BO at the freed address gets its own zeta copy: height %u, %s", nz ? nz->height : 0, s.why);
    }
    // Uploads through the DMA staging: the CPU fills cached slots, M2MF (linear) or the 2D engine (block-linear
    // levels) copies them into VRAM; no texel goes through BAR1 stores or SIFC data words.
    {
        constexpr uint32_t kUp = 30u << 20, kMiB = 1u << 20, kT3 = 32u << 20;
        std::vector<uint8_t> sysmem(260 * 1024); // 256 KiB data, then the report page
        s.sys = &sysmem, s.sys_base = 0x40000000;
        d.stage = {};
        d.stage.cpu = sysmem.data(), d.stage.phys = s.sys_base, d.stage.bytes = 256 * 1024;
        d.stage.report = reinterpret_cast<uint32_t*>(sysmem.data() + 256 * 1024), d.stage.report_phys = s.sys_base + 256 * 1024;
        std::vector<uint8_t> data(kMiB);
        for (uint32_t i = 0; i < kMiB; ++i) data[i] = static_cast<uint8_t>(i * 7 + (i >> 12));
        for (uint32_t i = 0; i < kMiB + 64; i += 4) s.w32v(kUp + i, 0);
        const uint32_t sifcs = s.sifcs, m2 = s.m2mf;
        const uint64_t meth = s.methods, sr = s.sys_reads;
        bool oku = b->pipe_write(b, kUp + 4, data.data(), kMiB);
        b->hw_wait_idle(b);
        bool same = s.v32(kUp) == 0 && s.v32(kUp + kMiB + 4) == 0;
        for (uint32_t i = 0; same && i < kMiB; ++i) same = s.vram[kUp + 4 + i] == data[i];
        std::fprintf(stdout, "staged upload 1 MiB: %llu method words, %u M2MF copies, %llu sysmem bytes read, %u SIFC\n",
                     static_cast<unsigned long long>(s.methods - meth), s.m2mf - m2,
                     static_cast<unsigned long long>(s.sys_reads - sr), s.sifcs - sifcs);
        CHECK(oku && same && s.sifcs == sifcs && s.m2mf - m2 == kMiB / (64 * 1024) && s.sys_reads - sr == kMiB &&
                  s.methods - meth < 64 * 32 && s.bad == 0,
              "1 MiB pipe_write through the staging slots and M2MF: %u copies, %s", s.m2mf - m2, s.why);
        // Rewrite while the old bytes may still be read by the GPU: slots are reused only after their copies
        for (uint32_t i = 0; i < kMiB; ++i) data[i] ^= 0x5a;
        oku = b->pipe_write(b, kUp + 4, data.data(), kMiB / 2) && b->pipe_write(b, kUp + 4 + kMiB / 2, data.data() + kMiB / 2, kMiB / 2);
        b->hw_wait_idle(b);
        same = true;
        for (uint32_t i = 0; same && i < kMiB; ++i) same = s.vram[kUp + 4 + i] == data[i];
        CHECK(oku && same && s.bad == 0, "staging slots reused after their copies: %s", s.why);
        // Small writes stay synchronous CPU stores
        const uint32_t m3 = s.m2mf, small = 0xa1b2c3d4u;
        CHECK(b->pipe_write(b, kUp, &small, 4) && s.v32(kUp) == small && s.m2mf == m3, "small write through BAR1");
        // An idle 16 KiB range takes BAR1 stores; while a draw may read it, it goes through the staging
        b->hw_wait_idle(b);
        const uint32_t m4 = s.m2mf, fr = s.fence_reports;
        CHECK(b->pipe_write(b, kUp + 4, data.data(), 16384) && s.m2mf == m4 && s.vram[kUp + 4 + 16383] == data[16383],
              "idle 16 KiB write through BAR1: %u copies", s.m2mf - m4);
        // With the channel held, a queued 64 KiB copy keeps the range busy: the 16 KiB rewrite must land after it
        std::vector<uint8_t> nb(16384, 0xa5);
        s.stall = true;
        bool okb = b->pipe_write(b, kUp + 4, data.data(), 65536) && b->pipe_write(b, kUp + 4, nb.data(), nb.size());
        s.stall = false;
        b->hw_wait_idle(b);
        okb = okb && s.vram[kUp + 4] == 0xa5 && s.vram[kUp + 4 + 16383] == 0xa5 && s.vram[kUp + 4 + 16384] == data[16384];
        CHECK(okb && s.m2mf == m4 + 2 && s.fence_reports == fr + 2 && !d.chan.lost,
              "busy 16 KiB write through the staging after the queued copy: %u copies, %u reports", s.m2mf - m4,
              s.fence_reports - fr);
        // Slots wrap on report sequences the 3D engine writes, without waiting for PGRAPH idle
        s.gr_busy = 1000;
        for (uint32_t i = 0; i < 2 * d.stage.slots.size(); ++i) (void)b->pipe_write(b, kUp + 4, data.data(), kMiB / 8);
        const uint32_t polls = 1000 - s.gr_busy;
        s.gr_busy = 0;
        b->hw_wait_idle(b);
        same = true;
        for (uint32_t i = 0; same && i < kMiB / 8; ++i) same = s.vram[kUp + 4 + i] == data[i];
        CHECK(same && polls == 0 && s.bad == 0, "slot reuse by report sequence: %u PGRAPH status polls, %s", polls, s.why);
        // A GPU lagging behind (one GPFIFO entry per 0.5 s, 12 queued ahead) still advances: waits for staging slots
        // last as long as it does, without a lost channel
        {
            const uint32_t badt = s.bad;
            s.stall = true;
            for (uint32_t i = 0; i < 12; ++i) (void)b->hw_fence(b); // an entry each
            s.trickle_ns = 500'000'000ull, s.trickle_at = 0;
            bool okt = true;
            for (uint32_t i = 0; i < 2 * d.stage.slots.size() && okt; ++i)
                okt = b->pipe_write && b->pipe_write(b, kUp + 4, data.data(), Staging::kSlotBytes);
            s.stall = false, s.trickle_ns = 0;
            (void)fence_wait(d, fence_emit(d));
            same = true;
            for (uint32_t i = 0; same && i < Staging::kSlotBytes; ++i) same = s.vram[kUp + 4 + i] == data[i];
            CHECK(okt && same && !d.chan.lost && s.bad == badt, "uploads keep waiting for a lagging GPU: ok %d data %d lost %d, %s",
                  okt, same, d.chan.lost, s.why);
            // a fence behind 12 entries of such a GPU passes too; a channel without any progress still times out
            s.stall = true;
            for (uint32_t i = 0; i < 12; ++i) (void)b->hw_fence(b);
            s.trickle_ns = 500'000'000ull, s.trickle_at = 0;
            const bool okf = !d.chan.lost && fence_wait(d, fence_emit(d));
            s.stall = false, s.trickle_ns = 0;
            CHECK(okf && !d.chan.lost && s.bad == badt, "fence wait follows a lagging GPU: ok %d lost %d", okf, d.chan.lost);
        }
        // Colour BOs in the driver layout open for the CPU as cached rows: read through the staging (M2MF), written back
        // by the 2D engine from staging slots; no uncached BAR1 reads (gpu-srv glReadPixels of the window)
        if (b->color_layout && b->color_cpu_begin && b->pipe_draw) {
            constexpr uint32_t kCb = 34u << 20, kCw = 40, kCh = 20;
            fb::ColorSurf cs;
            cs.fmt = abi::PipeFmt::kB8G8R8A8Unorm, cs.width = kCw, cs.height = kCh, cs.use = abi::kTexUseTarget;
            const bool lay = b->color_layout(b, cs);
            cs.vram_off = kCb;
            const uint32_t tile = cs.tiling & 0xff;
            auto at = [&](uint32_t x, uint32_t y) { return kCb + Sim::bl_off(x * 4, y, cs.pitch, tile); };
            for (uint32_t y = 0; y < kCh; ++y)
                for (uint32_t x = 0; x < kCw; ++x) s.w32v(at(x, y), y << 16 | x);
            const P::Rect r{3, 5, 30, 9};
            fb::CpuRows rows;
            const uint32_t m5 = s.m2mf, bad5 = s.bad;
            const bool okr = lay && b->color_cpu_begin(b, cs, r, true, rows);
            bool rd = okr && rows.pitch >= r.w * 4;
            for (uint32_t y = 0; rd && y < r.h; ++y)
                for (uint32_t x = 0; rd && x < r.w; ++x) {
                    uint32_t v;
                    std::memcpy(&v, rows.at + y * rows.pitch + x * 4, 4);
                    rd = v == ((r.y + y) << 16 | (r.x + x));
                }
            const uint32_t m2r = s.m2mf - m5;
            for (uint32_t y = 0; okr && y < r.h; ++y)
                for (uint32_t x = 0; x < r.w; ++x) {
                    const uint32_t v = 0x80000000u | (r.y + y) << 16 | (r.x + x);
                    std::memcpy(rows.at + y * rows.pitch + x * 4, &v, 4);
                }
            if (okr) b->color_cpu_end(b, cs, r, true);
            b->hw_wait_idle(b);
            bool wr = okr;
            for (uint32_t y = 0; wr && y < kCh; ++y)
                for (uint32_t x = 0; wr && x < kCw; ++x) {
                    const bool in = x >= r.x && x < r.x + r.w && y >= r.y && y < r.y + r.h;
                    wr = s.v32(at(x, y)) == ((in ? 0x80000000u : 0) | y << 16 | x);
                }
            CHECK(lay && okr && rd && wr && m2r >= 1 && s.bad == bad5,
                  "colour BO CPU rows through the staging: layout %d tiling %x, read %d (%u M2MF), written back %d, %s", lay,
                  cs.tiling, rd, m2r, wr, s.why);
        }
        // While the GPU lags (channel held), a burst grows the staging by further DMA allocations instead of
        // waiting for slots; the data lands once the channel runs
        {
            std::vector<uint8_t> more(4 * 256 * 1024);
            const uint64_t more_phys = s.sys_base + 260 * 1024; // window offsets then equal physical offsets
            fb::nv::Sys::any_cpu = more.data(), fb::nv::Sys::any_phys = more_phys, fb::nv::Sys::any_left = more.size();
            std::vector<uint8_t>* keep = s.sys;
            // the sim reads system memory from one vector: back both ranges with a joined one
            std::vector<uint8_t> joined(more_phys - s.sys_base + more.size());
            std::memcpy(joined.data(), keep->data(), keep->size());
            s.sys = &joined;
            d.stage.cpu = joined.data(), d.stage.report = reinterpret_cast<uint32_t*>(joined.data() + 256 * 1024);
            for (Staging::Slot& sl : d.stage.slots) sl.cpu = joined.data() + sl.off;
            fb::nv::Sys::any_cpu = joined.data() + (more_phys - s.sys_base);
            d.stage.grow_off = false; // earlier bursts found no DMA memory to grow by
            const uint32_t w0 = d.stage.stats.waits, g0 = d.stage.stats.grown;
            for (uint32_t i = 0; i < kMiB; ++i) data[i] = static_cast<uint8_t>(i * 13 + (i >> 11));
            s.stall = true;
            const bool okg = b->pipe_write(b, kUp + 4, data.data(), kMiB);
            const uint32_t waits = d.stage.stats.waits - w0, grown = d.stage.stats.grown - g0;
            s.stall = false;
            b->hw_wait_idle(b);
            bool sameg = true;
            for (uint32_t i = 0; sameg && i < kMiB; ++i) sameg = s.vram[kUp + 4 + i] == data[i];
            CHECK(okg && sameg && waits == 0 && grown == 3 && d.stage.slots.size() == 16 && s.bad == 0 && !d.chan.lost,
                  "staging grows while the GPU lags: ok %d same %d waits %u grown %u slots %zu, %s", okg, sameg, waits,
                  grown, d.stage.slots.size(), s.why);
            // Grown allocations stay while the GPU lagged recently and go back after a quiet period: per flip or
            // at the next upload burst; a later lagging burst grows again
            {
                const uint64_t pt = d.vm->sys.vram + (256 + 4) * 1024 / 4096 * 8, f0 = fb::nv::Sys::freed;
                stage_shrink(d);
                const size_t early = d.stage.slots.size();
                s.t += 3000000000ull;
                fb::nv::Sys::any_cpu = joined.data() + (more_phys - s.sys_base), fb::nv::Sys::any_phys = more_phys;
                fb::nv::Sys::any_left = more.size();
                for (uint32_t i = 0; i < kMiB; ++i) data[i] = static_cast<uint8_t>(i * 7 + (i >> 9));
                const uint32_t g1 = d.stage.stats.grown;
                s.stall = true;
                const bool okr = b->pipe_write(b, kUp + 4, data.data(), kMiB);
                const uint64_t freed = fb::nv::Sys::freed - f0;
                s.stall = false;
                b->hw_wait_idle(b);
                bool samer = true;
                for (uint32_t i = 0; samer && i < kMiB; ++i) samer = s.vram[kUp + 4 + i] == data[i];
                CHECK(early == 16 && freed == 3 * 256 * 1024 && okr && samer &&
                          d.stage.stats.grown - g1 == 3 && d.stage.slots.size() == 16 && s.bad == 0 && !d.chan.lost,
                      "grown staging shrinks when quiet: slots %zu before the quiet period, freed %llu, regrown %u, %s",
                      early, static_cast<unsigned long long>(freed), d.stage.stats.grown - g1, s.why);
                s.t += 3000000000ull;
                stage_shrink(d);
                CHECK(d.stage.slots.size() == 4 && d.stage.chunks.size() == 0 && s.v64(pt) == 0 &&
                          d.stage.sys_end == 260 * 1024,
                      "shrunk staging unmaps the window: slots %zu pte %llx", d.stage.slots.size(),
                      static_cast<unsigned long long>(s.v64(pt)));
            }
            fb::nv::Sys::any_left = 0;
            // Retire tokens: a staging report after the queued work; it passes only once the engines ran it
            {
                s.stall = true;
                const bool okw = b->pipe_write(b, kUp + 4, data.data(), 65536);
                const uint64_t tok = b->hw_fence ? b->hw_fence(b) : 0;
                const bool early = tok && b->hw_fence_passed(b, tok);
                s.stall = false;
                (void)fence_wait(d, fence_emit(d));
                const bool late = tok && b->hw_fence_passed(b, tok);
                CHECK(okw && tok && !early && late && !d.chan.lost, "BO retire token: %llu passed while held %d, after %d",
                      static_cast<unsigned long long>(tok), early, late);
            }
            d.stage.cpu = keep->data(), d.stage.report = reinterpret_cast<uint32_t*>(keep->data() + 256 * 1024);
            // the grown slots stay with the joined memory, which the rest of this block keeps alive
            std::memcpy(keep->data(), joined.data(), keep->size());
            joined.swap(*keep);
            s.sys = keep;
            d.stage.cpu = keep->data(), d.stage.report = reinterpret_cast<uint32_t*>(keep->data() + 256 * 1024);
            for (Staging::Slot& sl : d.stage.slots) sl.cpu = keep->data() + sl.off;
        }
        // While the GPU keeps up, uploads reuse the slot freed last instead of cycling through all of them, so the
        // CPU writes stay in cache (G86 with a 768 KiB ring: 820 against 1150 MiB/s)
        {
            (void)stage_drain(d);
            for (const Staging::Slot& sl : d.stage.slots) std::memset(const_cast<uint8_t*>(sl.cpu), 0x5a, Staging::kSlotBytes);
            bool okl = true;
            for (uint32_t i = 0; i < 2 * d.stage.slots.size(); ++i) {
                okl &= b->pipe_write(b, kUp + 4, data.data(), Staging::kSlotBytes);
                b->hw_wait_idle(b);
            }
            uint32_t touched = 0;
            for (const Staging::Slot& sl : d.stage.slots) touched += sl.cpu[0] != 0x5a;
            CHECK(okl && touched == 1 && s.bad == 0, "uploads after the GPU caught up reuse one staging slot: %u of %zu touched",
                  touched, d.stage.slots.size());
        }

        // A 3D level through the 2D engine from the staging, in 16-GOB blocks (nv50_tex_choose_tile_dims of 128 rows)
        if (b->pipe_tex_size && b->pipe_tex_write) {
            P::Texture t3;
            t3.fmt = abi::PipeFmt::kB8G8R8A8Unorm, t3.target = abi::PipeTexTarget::k3D;
            t3.width = 256, t3.height = 128, t3.depth = 2, t3.levels = 1;
            const uint64_t size = b->pipe_tex_size(b, t3);
            t3.mem = {kT3, size}, t3.driver_layout = true;
            std::vector<uint32_t> tx(256 * 128);
            for (uint32_t i = 0; i < tx.size(); ++i) tx[i] = 0xff000000u | i;
            const uint32_t bl = s.blits;
            const uint64_t sr2 = s.sys_reads;
            const bool okt = b->pipe_tex_write(b, t3, 0, 1, 0, 0, 256, 128, tx.data());
            b->hw_wait_idle(b);
            const uint64_t l1 = kT3 + size / 2;
            CHECK(okt && s.v32(l1) == tx[0] && s.v32(l1 + Sim::blk_px(255, 127, 256, 4, 0x40)) == tx[127 * 256 + 255] &&
                      s.v32(l1 + Sim::blk_px(3, 9, 256, 4, 0x40)) == tx[9 * 256 + 3] &&
                      s.blits - bl == 128 * 1024 / (64 * 1024) && s.sys_reads - sr2 == 128 * 1024 && s.bad == 0,
                  "3D level write through the staging and 2D copies: %u copies, %s", s.blits - bl, s.why);
        }
        // A client gone in the middle of texture streaming with draws in flight (piglit streaming-texture-leak killed by
        // its timeout on TWO): gpu-srv retires its texture by token, a new client works meanwhile, the range is reused
        // once the token passed; nothing of the old client lands later and the staging recovers
        if (b->pipe_tex_size && b->pipe_tex_write && b->pipe_blit && b->hw_fence && b->hw_vram_free) {
            constexpr uint32_t kTa = 40u << 20, kTb = 41u << 20, kO = 42u << 20, kN = 64;
            P::Texture ta;
            ta.fmt = abi::PipeFmt::kB8G8R8A8Unorm, ta.target = abi::PipeTexTarget::k2D;
            ta.width = ta.height = kN, ta.depth = ta.levels = 1;
            const uint64_t size = b->pipe_tex_size(b, ta);
            ta.mem = {kTa, size}, ta.driver_layout = true;
            P::Texture tb = ta;
            tb.mem = {kTb, size};
            auto surf = [&](const P::Texture& t) {
                P::Surface sf;
                sf.fmt = t.fmt, sf.width = sf.tex_width = kN, sf.height = sf.tex_height = kN, sf.target = t.target;
                sf.depth = sf.levels = 1, sf.mem = t.mem;
                return sf;
            };
            auto out = [&](uint32_t i) {
                P::Surface o;
                o.fmt = ta.fmt, o.width = o.height = kN, o.pitch = kN * 4, o.mem = {kO + i * (kN * kN * 4), kN * kN * 4};
                return o;
            };
            std::vector<uint32_t> img(kN * kN);
            auto fill = [&](uint32_t v) { for (uint32_t i = 0; i < img.size(); ++i) img[i] = v + i; };
            const uint32_t badc = s.bad;
            const P::Rect all{0, 0, kN, kN};
            bool okc = true;
            s.stall = true;
            for (uint32_t i = 0; i < 3; ++i) { // the old client streams and draws within the staging, nothing runs yet
                fill(0x10000000u * (i + 1));
                okc &= b->pipe_tex_write(b, ta, 0, 0, 0, 0, kN, kN, img.data());
                okc &= b->pipe_blit && b->pipe_blit(b, out(0), all, surf(ta), all, abi::PipeFilter::kNearest, false, false);
            }
            const uint64_t tok = b->hw_fence(b); // its file closes: the texture retires by token (gem_close)
            const bool early = tok && b->hw_fence_passed(b, tok);
            fill(0xa0000000u); // a new client meanwhile, on other memory
            okc &= b->pipe_tex_write(b, tb, 0, 0, 0, 0, kN, kN, img.data());
            okc &= b->pipe_blit(b, out(1), all, surf(tb), all, abi::PipeFilter::kNearest, false, false);
            s.stall = false;
            (void)fence_wait(d, fence_emit(d));
            const bool late = tok && b->hw_fence_passed(b, tok);
            b->hw_vram_free(b, kTa, size); // reaped
            fill(0xb0000000u); // the range reused
            okc &= b->pipe_tex_write(b, ta, 0, 0, 0, 0, kN, kN, img.data());
            okc &= b->pipe_blit(b, out(2), all, surf(ta), all, abi::PipeFilter::kNearest, false, false);
            b->hw_wait_idle(b);
            auto px = [&](uint32_t i, uint32_t x, uint32_t y) { return s.v32(kO + i * (kN * kN * 4) + (y * kN + x) * 4); };
            const bool old_last = px(0, 5, 7) == 0x30000000u + 7 * kN + 5, mid = px(1, 63, 63) == 0xa0000000u + kN * kN - 1;
            const bool reuse = px(2, 9, 3) == 0xb0000000u + 3 * kN + 9 && s.v32(kTa) == 0xb0000000u;
            bool slots = true;
            for (const Staging::Slot& sl : d.stage.slots) slots = slots && (!sl.seq || b->hw_fence_passed(b, sl.seq));
            CHECK(okc && tok && !early && late && old_last && mid && reuse && slots && !d.chan.lost && s.bad == badc,
                  "client gone mid-stream: token %llu held %d passed %d, old %08x new %08x reused %08x, slots free %d, %s",
                  static_cast<unsigned long long>(tok), early, late, px(0, 5, 7), px(1, 63, 63), px(2, 9, 3), slots, s.why);
        }
        // Without staging: a range the GPU still accesses goes through SIFC data words (reference numbers)
        d.stage = {};
        (void)b->pipe_write(b, kUp + 4, data.data(), 64 * 1024);
        const uint64_t meth2 = s.methods;
        const uint32_t sifcs2 = s.sifcs;
        const bool oks = b->pipe_write(b, kUp + 4, data.data(), kMiB);
        b->hw_wait_idle(b);
        std::fprintf(stdout, "unstaged upload 1 MiB: %llu method words (%u SIFC transfers), %u uncached BAR1 stores\n",
                     static_cast<unsigned long long>(s.methods - meth2), s.sifcs - sifcs2,
                     s.methods == meth2 ? kMiB / 4 : 0u);
        CHECK(oks && s.bad == 0, "unstaged reference write");
        s.sys = nullptr;
    }

    // A depth-only target of 15 pixels (60-byte pitch, fbo-readpixels-depth-formats) loads and resolves its zeta
    // copy row by row: every row lands at its own offset of the BO.
    {
        constexpr uint32_t kZ15 = 25u << 20, kN = 15;
        for (uint32_t i = 0; i < kN * kN; ++i) s.w32v(kZ15 + i * 4, i == kN * kN - 1 ? 0x11000000u | 0x123456 : 0xa5a5a5a5u);
        P::State sz = st;
        sz.ncolor = 0;
        sz.zs.width = sz.zs.height = kN, sz.zs.pitch = kN * 4, sz.zs.mem = {kZ15, kN * kN * 4};
        sz.vp = {0, 0, kN, kN, 0, 1};
        sz.scissor_en = true, sz.scissor = {0, 0, kN, kN - 1};
        P::Clear zc;
        zc.mask = abi::kPipeClearDepth;
        zc.depth = 0.5f;
        const uint32_t zn = s.zclears, odd = s.odd_pitch_2d;
        const bool okz = b->pipe_clear(b, sz, zc);
        b->hw_wait_idle(b);
        bool rows = true;
        for (uint32_t i = 0; i < kN * (kN - 1); ++i) rows &= (s.v32(kZ15 + i * 4) & 0xffffff) == 0x7fffff || (s.v32(kZ15 + i * 4) & 0xffffff) == 0x800000;
        CHECK(okz && s.zclears == zn + 1 && rows && s.odd_pitch_2d == odd && s.v32(kZ15 + (kN * kN - 1) * 4) == (0x11000000u | 0x123456) &&
                  s.bad == 0,
              "depth-only 60-byte pitch target through the zeta copy: %08x %08x %08x, %s", s.v32(kZ15),
              s.v32(kZ15 + 2 * kN * 4), s.v32(kZ15 + (kN * kN - 1) * 4), s.why);
    }

    // Scaled blits sample at destination pixel centres (fbo-blit-check-limits, fbo-generatemipmap-filtering)
    {
        constexpr uint32_t kSrc = 26u << 20, kDst = 27u << 20, kN = 160, kY = 0xffffff00u, kG = 0xff00ff00u;
        constexpr uint32_t kR = 0xffff0000u;
        for (uint32_t i = 0; i < kN; ++i) s.w32v(kSrc + i * 4, i < kN / 2 ? kY : kG);
        s.w32v(kSrc + kN * 4, kR), s.w32v(kSrc + kN * 4 + 4, kG), s.w32v(kSrc + kN * 4 + 8, kG);
        P::Surface ss, ds;
        ss.fmt = ds.fmt = abi::PipeFmt::kB8G8R8A8Unorm;
        ss.width = ds.width = kN, ss.height = ds.height = 2, ss.pitch = ds.pitch = kN * 4;
        ss.mem = {kSrc, kN * 8}, ds.mem = {kDst, kN * 8};
        const uint32_t bad = s.bad;
        bool okb = b->pipe_blit(b, ds, {0, 0, kN, 1}, ss, {0, 0, kN / 2, 1}, abi::PipeFilter::kNearest, false, false);
        b->hw_wait_idle(b);
        const uint32_t up0 = s.v32(kDst), up158 = s.v32(kDst + 158 * 4), up159 = s.v32(kDst + 159 * 4);
        okb &= b->pipe_blit(b, ds, {0, 0, 1, 1}, ss, {0, 0, kN, 1}, abi::PipeFilter::kNearest, false, false);
        okb &= b->pipe_blit(b, ds, {1, 0, 1, 1}, ss, {0, 1, 2, 1}, abi::PipeFilter::kLinear, false, false);
        okb &= b->pipe_blit(b, ds, {0, 1, 4, 1}, ss, {0, 1, 2, 1}, abi::PipeFilter::kLinear, false, false);
        b->hw_wait_idle(b);
        const uint32_t down = s.v32(kDst), avg = s.v32(kDst + 4), l0 = s.v32(kDst + kN * 4), l1 = s.v32(kDst + kN * 4 + 4),
                       l3 = s.v32(kDst + kN * 4 + 12);
        CHECK(okb && up0 == kY && up158 == kY && up159 == kY && down == kG && avg == 0xff7f7f00u && l0 == kR &&
                  l1 == 0xffbf3f00u && l3 == kG && s.bad == bad,
              "scaled blits: 80->160 %08x %08x %08x, 160->1 %08x, 2->1 %08x, 2->4 %08x %08x %08x, %s", up0, up158, up159,
              down, avg, l0, l1, l3, s.why);
        okb = b->pipe_blit(b, ds, {0, 1, 4, 1}, ss, {0, 1, 2, 1}, abi::PipeFilter::kLinear, true, false);
        b->hw_wait_idle(b);
        CHECK(okb && s.v32(kDst + kN * 4) == kG && s.v32(kDst + kN * 4 + 8) == 0xffbf3f00u && s.v32(kDst + kN * 4 + 12) == kR && s.bad == bad,
              "mirrored: %08x %08x %08x %08x %s", s.v32(kDst + kN * 4), s.v32(kDst + kN * 4 + 4), s.v32(kDst + kN * 4 + 8), s.v32(kDst + kN * 4 + 12), s.why);
    }

    // An R8 pitch texture samples through TIC format R8 (0x1d, UNORM) from its block-linear copy of 1-byte texels
    {
        constexpr uint32_t kR8t = 44u << 20, kRw = 64, kRh = 16;
        for (uint32_t i = 0; i < kRw * kRh; ++i) s.vram[kR8t + i] = static_cast<uint8_t>(i * 3);
        P::State sr = st;
        P::TexBinding& rb = sr.tex[1][0];
        rb.tex = {}, rb.tex.fmt = abi::PipeFmt::kR8Unorm, rb.tex.width = kRw, rb.tex.height = kRh;
        rb.tex.mem = {kR8t, kRw * kRh}, rb.samp.mip = abi::PipeMipFilter::kNone;
        const uint32_t bad = s.bad;
        const bool okr = b->pipe_draw_supported(b, sr, dr) && b->pipe_draw(b, sr, dr);
        (void)fence_wait(d, fence_emit(d));
        const uint32_t tic = s.st3[0x1448 + kStageFp * 8] >> 9;
        const uint64_t at = d.accel->txc.vram + uint64_t{tic} * 32;
        const uint32_t w0 = s.v32(at);
        const uint64_t va = uint64_t{s.v32(at + 8) & 0xff} << 32 | s.v32(at + 4);
        uint64_t pa = s.translate(s.inst(), va, Sim::kAnyBlock);
        if (pa == ~0ull) s.bad = bad, pa = s.translate(s.inst(), va); // a linear texture samples in place
        const bool texels = pa < s.vram.size() - kRw * kRh && s.vram[pa + 5] == 15 && s.vram[pa + 63] == static_cast<uint8_t>(189);
        CHECK(okr && (w0 & 0x3f) == 0x1d && (w0 >> 6 & 7) == 2 && texels && s.bad == bad,
              "R8 texture: TIC %08x at %llx, texels %d, %s", w0, static_cast<unsigned long long>(va), texels, s.why);
    }

    // Driver layout: 3D textures hold the block-linear levels themselves, sampled, blitted and drawn in place
    if (b->pipe_tex_size && b->pipe_tex_write) {
        constexpr uint32_t kT = 28u << 20, kOut = 29u << 20;
        P::Texture t3;
        t3.fmt = abi::PipeFmt::kB8G8R8A8Unorm, t3.target = abi::PipeTexTarget::k3D;
        t3.width = 8, t3.height = 4, t3.depth = 3, t3.levels = 2;
        P::Texture t2 = t3;
        t2.target = abi::PipeTexTarget::k2D, t2.depth = 1;
        const uint64_t size = b->pipe_tex_size(b, t3);
        t3.mem = {kT, size}, t3.driver_layout = true;
        for (uint32_t i = 0; i < 256; ++i) s.w32v(kT + i * 4, 0);
        const uint32_t px[6] = {0xff000001u, 0xff000002u, 0xff000003u, 0xff000004u, 0xff000005u, 0xff000006u};
        const size_t mips = d.accel->mips.size();
        const uint32_t bad = s.bad;
        bool ok3 = size == 3 * 256 + 256 && b->pipe_tex_size(b, t2) == 256 + 256 &&
                   b->pipe_tex_write(b, t3, 0, 1, 2, 1, 3, 2, px) && b->pipe_tex_write(b, t3, 1, 0, 0, 0, 1, 1, px + 5);
        b->hw_wait_idle(b);
        // slice 1 of level 0 is one 256-byte slice (one GOB) in
        const bool wr = s.v32(kT + 256 + Sim::blk_px(2, 1, 8)) == px[0] && s.v32(kT + 256 + Sim::blk_px(4, 2, 8)) == px[5] &&
                        s.v32(kT + 768) == px[5];
        P::State s3 = st;
        P::TexBinding& t3b = s3.tex[1][0];
        t3b.tex = t3, t3b.samp.mip = abi::PipeMipFilter::kLinear;
        ok3 &= b->pipe_draw_supported(b, s3, dr) && b->pipe_draw(b, s3, dr);
        (void)fence_wait(d, fence_emit(d));
        const uint32_t tic3 = s.st3[0x1448 + kStageFp * 8] >> 9;
        const uint64_t at3 = d.accel->txc.vram + uint64_t{tic3} * 32;
        const uint64_t va3 = kVmColorBase + d.scanout_vram + kT;
        const bool tic_ok = s.v32(at3 + 4) == lo(va3) && (s.v32(at3 + 8) & 0x1c0ff) == (0x8000u | hi(va3)) &&
                            s.v32(at3 + 16) == (0x80000000u | 8) && s.v32(at3 + 20) == (1u << 28 | 3u << 16 | 4u);
        // slice 1 of level 0 read back by a blit, then a clear into slice 2 as the colour target
        P::Surface sl;
        sl.fmt = t3.fmt, sl.width = 8, sl.height = 4, sl.target = t3.target, sl.layer = 1, sl.mem = t3.mem;
        sl.tex_width = 8, sl.tex_height = 4, sl.depth = 3, sl.levels = 2;
        P::Surface lin;
        lin.fmt = t3.fmt, lin.width = 16, lin.height = 4, lin.pitch = 64, lin.mem = {kOut, 64 * 4};
        ok3 &= b->pipe_blit(b, lin, {0, 0, 8, 4}, sl, {0, 0, 8, 4}, abi::PipeFilter::kNearest, false, false);
        P::State sc;
        sc.ncolor = 1, sc.color[0] = sl, sc.color[0].layer = 2;
        P::Clear cc;
        cc.mask = abi::kPipeClearColor, cc.color[1] = 1.0f, cc.color[3] = 1.0f;
        ok3 &= b->pipe_clear(b, sc, cc);
        b->hw_wait_idle(b);
        const bool rd = s.v32(kOut + 1 * 64 + 2 * 4) == px[0] && s.v32(kOut + 2 * 64 + 4 * 4) == px[5];
        const bool cl = s.v32(kT + 512) == 0xff00ff00u && s.v32(kT + 512 + Sim::blk_px(7, 3, 8)) == 0xff00ff00u &&
                        s.v32(kT + 768) == px[5];
        // two slices of the texture as targets 0 and 1
        P::State s2t;
        s2t.ncolor = 2, s2t.color[0] = sl, s2t.color[0].layer = 0, s2t.color[1] = sl, s2t.color[1].layer = 2;
        P::Clear cr;
        cr.mask = abi::kPipeClearColor, cr.color[0] = 1.0f, cr.color[3] = 1.0f;
        ok3 &= b->pipe_clear(b, s2t, cr);
        b->hw_wait_idle(b);
        const bool mrt = s.v32(kT) == 0xffff0000u && s.v32(kT + 512 + Sim::blk_px(7, 3, 8)) == 0xffff0000u &&
                         s.v32(kT + 256 + Sim::blk_px(2, 1, 8)) == px[0];
        CHECK(ok3 && mrt && wr && tic_ok && rd && cl && d.accel->mips.size() == mips && s.bad == bad,
              "native 3D: size %llu, write %d, TIC %08x %08x %08x, read %d, clear %08x, copies %zu, %s",
              static_cast<unsigned long long>(size), wr, s.v32(at3 + 4), s.v32(at3 + 8), s.v32(at3 + 20), rd,
              s.v32(kT + 512), d.accel->mips.size() - mips, s.why);
    }

    // Driver layout of all uncompressed colour textures (tiling on): sizes and tile modes as Mesa
    // nv50_miptree_init_layout_tiled with GOB depth 1, written, read back, sampled and drawn in place
    if (b->pipe_tex_size && b->pipe_tex_write && b->pipe_tex_read && b->hw_set) {
        using T = abi::PipeTexTarget;
        // reference: nv50_tex_choose_tile_dims(nx, ny, 1, false), levels and layers as nv50_miptree_init_layout_tiled
        auto ref_tile = [](uint32_t ny) {
            ny *= 2;
            return ny > 64 ? 0x40u : ny > 32 ? 0x30u : ny > 16 ? 0x20u : ny > 8 ? 0x10u : 0u;
        };
        struct Ref {
            uint64_t size = 0, layer_stride = 0;
            std::vector<uint64_t> off;
            std::vector<uint32_t> tile, pitch;
        };
        auto ref_layout = [&](const P::Texture& t) {
            Ref r;
            const uint32_t bpp = gpu::pipe::fmt_info(t.fmt).bytes;
            const bool d3 = t.target == T::k3D;
            uint64_t total = 0;
            for (uint32_t l = 0; l < t.levels; ++l) {
                const uint32_t w = std::max(t.width >> l, 1u), h = std::max(t.height >> l, 1u);
                const uint32_t dd = d3 ? std::max(t.depth >> l, 1u) : 1u, tile = ref_tile(h), tsy = 4u << (tile >> 4);
                const uint32_t pitch = (w * bpp + 63) & ~63u;
                r.off.push_back(total), r.tile.push_back(tile), r.pitch.push_back(pitch);
                total += uint64_t{pitch} * ((h + tsy - 1) / tsy * tsy) * dd;
            }
            r.layer_stride = total, r.size = total;
            if (!d3 && t.depth > 1) {
                const uint64_t ts = 64u << ((r.tile[0] >> 4) + 2);
                r.layer_stride = (total + ts - 1) / ts * ts, r.size = r.layer_stride * t.depth;
            }
            return r;
        };
        auto tex = [](T tg, abi::PipeFmt f, uint32_t w, uint32_t h, uint32_t dd, uint32_t lv) {
            P::Texture t;
            t.target = tg, t.fmt = f, t.width = w, t.height = h, t.depth = dd, t.levels = lv;
            return t;
        };
        const P::Texture shapes[] = {
            tex(T::k2D, abi::PipeFmt::kB8G8R8A8Unorm, 256, 256, 1, 9), tex(T::k2D, abi::PipeFmt::kR8Unorm, 100, 37, 1, 7),
            tex(T::k2DArray, abi::PipeFmt::kR16G16B16A16Float, 64, 32, 5, 3), tex(T::kCube, abi::PipeFmt::kB8G8R8A8Unorm, 128, 128, 6, 8),
            tex(T::kRect, abi::PipeFmt::kR32G32B32A32Float, 300, 70, 1, 1), tex(T::k1D, abi::PipeFmt::kR8G8Unorm, 1000, 1, 1, 10),
            tex(T::k3D, abi::PipeFmt::kB8G8R8A8Unorm, 32, 40, 9, 6), tex(T::k1DArray, abi::PipeFmt::kR32Float, 64, 1, 7, 7)};
        // the G80 class keeps layered textures pitch (its TICs have no first level)
        const bool g80 = d.chip->cls_3d <= 0x5097;
        auto layered = [](T tg) { return tg == T::k1DArray || tg == T::k2DArray || tg == T::kCube; };
        bool sizes = true;
        for (const P::Texture& t : shapes) {
            const uint64_t got = b->pipe_tex_size(b, t), want = g80 && layered(t.target) ? 0 : ref_layout(t).size;
            if (got != want) std::printf("  layout %u %ux%ux%u: %llu, Mesa %llu\n", static_cast<uint32_t>(t.target), t.width, t.height,
                                         t.depth, static_cast<unsigned long long>(got), static_cast<unsigned long long>(want));
            sizes &= got == want;
        }
        // storage images stay pitch; tiling off keeps all but 3D textures pitch
        P::Texture st2 = shapes[0];
        st2.use = abi::kTexUseStorage | abi::kTexUseSampled;
        const bool storage = b->pipe_tex_size(b, st2) == 0;
        const bool set0 = b->hw_set(b, "tiling", 6, 0);
        const bool off = b->pipe_tex_size(b, shapes[0]) == 0 && b->pipe_tex_size(b, shapes[6]) == ref_layout(shapes[6]).size;
        const bool set1 = b->hw_set(b, "tiling", 6, 1) && !b->hw_set(b, "tilin", 5, 1);
        CHECK(sizes && storage && set0 && off && set1 && b->pipe_tex_size(b, shapes[0]) == ref_layout(shapes[0]).size,
              "driver layout sizes as Mesa nv50: %d, storage pitch %d, tiling switch %d %d %d", sizes, storage, set0, off, set1);

        // 2D array 64x32x5 RGBA16F, 3 levels: level 1 (32x16, 16-row blocks) of layer 3 written and read back
        constexpr uint32_t kA = 40u << 20, kAo = 44u << 20;
        if (!g80) {
        P::Texture ta = shapes[2];
        const Ref ra = ref_layout(ta);
        ta.mem = {kA, ra.size}, ta.driver_layout = true;
        for (uint64_t i = 0; i < ra.size; i += 4) s.w32v(kA + i, 0);
        std::vector<uint32_t> in(5 * 7 * 2), back(in.size(), 0);
        for (uint32_t i = 0; i < in.size(); ++i) in[i] = 0x10000000u + i * 0x01010101u;
        const uint32_t bad = s.bad, ts0 = s.tiles_seen;
        bool okw = b->pipe_tex_write(b, ta, 1, 3, 20, 9, 5, 7, in.data());
        b->hw_wait_idle(b);
        // texel (x, y) of the region: 8 bytes in the level's block-linear slice
        auto at_l1 = [&](uint32_t x, uint32_t y) {
            return kA + 3 * ra.layer_stride + ra.off[1] + Sim::bl_off(x * 8, y, ra.pitch[1], ra.tile[1]);
        };
        bool placed = ra.tile[1] == 0x20;
        for (uint32_t y = 0; y < 7; ++y)
            for (uint32_t x = 0; x < 5; ++x)
                placed &= s.v32(at_l1(20 + x, 9 + y)) == in[(y * 5 + x) * 2] && s.v32(at_l1(20 + x, 9 + y) + 4) == in[(y * 5 + x) * 2 + 1];
        // readback buffer of this block only
        std::vector<uint8_t> sysmem(260 * 1024);
        std::vector<uint8_t>* const sys0 = s.sys;
        const uint64_t sys_base0 = s.sys_base;
        const bool own_stage = !d.stage.bytes;
        if (own_stage) {
            s.sys = &sysmem, s.sys_base = 0x40000000;
            d.stage.cpu = sysmem.data(), d.stage.phys = s.sys_base, d.stage.bytes = 256 * 1024, d.stage.mapped = false;
            d.stage.report = reinterpret_cast<uint32_t*>(sysmem.data() + 256 * 1024), d.stage.report_phys = s.sys_base + 256 * 1024;
        }
        const uint32_t m2 = s.m2mf;
        const bool okr = b->pipe_tex_read(b, ta, 1, 3, 20, 9, 5, 7, back.data()) && back == in && s.m2mf > m2;
        CHECK(okw && placed && okr && s.tiles_seen > ts0 && s.bad == bad,
              "driver-layout array level written and read back through block-linear tile mode %02x: write %d placed %d read %d, %s",
              ra.tile[1], okw, placed, okr, s.why);

        // sampled in place: 2D array view of layers 2..4 from level 1, the whole chain with the level range in TIC 7
        P::State sv = st;
        P::TexBinding& vb = sv.tex[1][0];
        vb.tex = ta, vb.tex.first_layer = 2, vb.tex.layers = 3, vb.tex.base_level = 1;
        vb.samp.mip = abi::PipeMipFilter::kNearest;
        const size_t mips = d.accel->mips.size();
        const bool okd = b->pipe_draw_supported(b, sv, dr) && b->pipe_draw(b, sv, dr);
        (void)fence_wait(d, fence_emit(d));
        const uint64_t at = d.accel->txc.vram + uint64_t{s.st3[0x1448 + kStageFp * 8] >> 9} * 32;
        const uint64_t va = kVmColorBase + d.scanout_vram + kA + 2 * ra.layer_stride;
        const uint32_t w2 = s.v32(at + 8);
        const bool tic = s.v32(at + 4) == lo(va) && (w2 & 0xff) == hi(va) && (w2 & 0x7c000) == 0x14000 &&
                         (w2 >> 22 & 7) == (ra.tile[0] >> 4) && s.v32(at + 16) == (0x80000000u | 64) &&
                         s.v32(at + 20) == (2u << 28 | 3u << 16 | 32) && s.v32(at + 28) == (2u << 4 | 1);
        CHECK(okd && tic && d.accel->mips.size() == mips && s.bad == bad,
              "driver-layout array sampled in place: TIC %08x %08x %08x %08x %08x, copies %zu", s.v32(at + 4), w2, s.v32(at + 16),
              s.v32(at + 20), s.v32(at + 28), d.accel->mips.size() - mips);

        // drawn in place: level 0 of layer 1 as the colour target, copied from by the 2D engine and by a scaled draw
        P::Surface sl;
        sl.fmt = ta.fmt, sl.width = 64, sl.height = 32, sl.target = ta.target, sl.layer = 1, sl.mem = ta.mem;
        sl.tex_width = 64, sl.tex_height = 32, sl.depth = 5, sl.levels = 3;
        P::State sc;
        sc.ncolor = 1, sc.color[0] = sl;
        P::Clear cc;
        cc.mask = abi::kPipeClearColor, cc.color[0] = 1.0f, cc.color[3] = 1.0f;
        const bool okc = b->pipe_clear(b, sc, cc);
        b->hw_wait_idle(b);
        const uint64_t l0 = kA + ra.layer_stride + ra.off[0];
        const bool rt = s.st3[0x20c] == ra.tile[0] &&
                        s.v32(l0 + Sim::bl_off(63 * 8, 31, ra.pitch[0], ra.tile[0])) != 0 &&
                        s.v32(l0 + Sim::bl_off(63 * 8, 31, ra.pitch[0], ra.tile[0])) == s.v32(l0);
        P::Surface lin;
        lin.fmt = ta.fmt, lin.width = 32, lin.height = 16, lin.pitch = 32 * 8, lin.mem = {kAo, 32 * 8 * 16};
        for (uint32_t i = 0; i < 32 * 2 * 16; ++i) s.w32v(kAo + i * 4, 0);
        const bool okb = b->pipe_blit(b, lin, {0, 0, 32, 16}, sl, {16, 8, 32, 16}, abi::PipeFilter::kNearest, false, false);
        b->hw_wait_idle(b);
        const bool copied = s.v32(kAo + 5 * 256 + 7 * 8) == s.v32(l0) && s.v32(kAo + 5 * 256 + 7 * 8 + 4) == s.v32(l0 + 4) &&
                            s.v32(kAo + 15 * 256 + 31 * 8) == s.v32(l0);
        P::Blit bl;
        bl.dst[2] = 32, bl.dst[3] = 16, bl.src[2] = 64, bl.src[3] = 32, bl.clip = {0, 0, 20, 10}, bl.filter = abi::PipeFilter::kLinear;
        const uint32_t dr0 = s.draws;
        const bool okd2 = b->pipe_blit_region(b, lin, sl, bl);
        (void)fence_wait(d, fence_emit(d));
        const uint64_t at2 = d.accel->txc.vram + uint64_t{s.st3[0x1448 + kStageFp * 8] >> 9} * 32;
        const uint64_t va2 = kVmColorBase + d.scanout_vram + l0;
        const bool tic2 = s.v32(at2 + 4) == lo(va2) && (s.v32(at2 + 8) & 0x7c000) == 0x1c000 &&
                          (s.v32(at2 + 8) >> 22 & 7) == (ra.tile[0] >> 4) && s.draws == dr0 + 1;
        CHECK(okc && rt && okb && copied && okd2 && tic2 && s.bad == bad,
              "driver-layout layer drawn in place (RT tile %02x) and copied from: clear %d 2D %d %d draw %d TIC %08x %08x, %s",
              s.st3[0x20c], okc, okb, copied, okd2, s.v32(at2 + 4), s.v32(at2 + 8), b->pipe_reason ? b->pipe_reason : "");
        if (own_stage) {
            (void)stage_drain(d);
            d.stage = {}, s.sys = sys0, s.sys_base = sys_base0;
        }
        }

        // depth in its zeta storage type: window BOs (pipe_zs_size) and typed textures in the driver layout, cleared,
        // written, sampled and copied in place without zeta copies; Z16 (no zeta before GT200) stays linear
        {
            constexpr uint32_t kZb = 30u << 20, kZo = 34u << 20, kZt = 38u << 20, kZw = 300, kZh = 200;
            const uint32_t tile = ref_tile(kZh), trows = 4u << (tile >> 4), rows = (kZh + trows - 1) / trows * trows;
            const uint64_t zb = b->pipe_zs_size ? b->pipe_zs_size(b, abi::PipeFmt::kZ24UnormS8Uint, kZw, kZh, kZw * 4) : 0;
            const bool sizes = zb == uint64_t{1216} * rows && !b->pipe_zs_size(b, abi::PipeFmt::kZ16Unorm, kZw, kZh, kZw * 2) &&
                               b->pipe_zs_size(b, abi::PipeFmt::kZ32FloatS8X24Uint, kZw, kZh, kZw * 8) == uint64_t{2432} * rows;
            P::Surface zs;
            zs.fmt = abi::PipeFmt::kZ24UnormS8Uint, zs.width = kZw, zs.height = kZh, zs.pitch = kZw * 4, zs.driver_zs = true;
            zs.mem = {kZb, zb};
            for (uint64_t i = 0; i < zb; i += 4) s.w32v(kZb + i, 0);
            P::State sz;
            sz.zs = zs;
            P::Clear zc;
            zc.mask = abi::kPipeClearDepth | abi::kPipeClearStencil | abi::kPipeClearNoMasks, zc.depth = 1.0f, zc.stencil = 0x5a;
            const uint32_t bad0 = s.bad;
            const size_t zcopies = d.accel->zs.size();
            const bool okc = b->pipe_clear(b, sz, zc);
            b->hw_wait_idle(b);
            const uint64_t zva = kVmZetaBase + d.scanout_vram + kZb;
            const bool bound = (uint64_t{s.st3[0xfe0]} << 32 | s.st3[0xfe4]) == zva && s.st3[0xfec] == tile;
            const uint32_t zpx = s.v32(kZb + Sim::bl_off((kZw - 1) * 4, kZh - 1, 1216, tile));
            const bool cleared = zpx == 0x5affffffu && s.v32(kZb) == zpx && d.accel->zs.size() == zcopies;
            // an unscaled copy to linear rows moves the bytes on M2MF
            P::Surface zl;
            zl.fmt = zs.fmt, zl.width = kZw, zl.height = kZh, zl.pitch = kZw * 4, zl.mem = {kZo, kZw * 4 * kZh};
            for (uint32_t i = 0; i < kZw * kZh; ++i) s.w32v(kZo + i * 4, 0);
            const uint32_t m0 = s.m2mf;
            const bool okb = b->pipe_blit(b, zl, {0, 0, kZw, kZh}, zs, {0, 0, kZw, kZh}, abi::PipeFilter::kNearest, false, false);
            b->hw_wait_idle(b);
            const bool copied = s.m2mf > m0 && s.v32(kZo + ((kZh - 1) * kZw + kZw - 1) * 4) == zpx && s.v32(kZo) == zpx;
            CHECK(sizes && okc && bound && cleared && okb && copied && s.bad == bad0,
                  "depth BO in its zeta storage type: size %llu, clear %d bound %d (tile %02x) %08x, copy %d %d, %s %s",
                  static_cast<unsigned long long>(zb), okc, bound, s.st3[0xfec], zpx, okb, copied, s.why,
                  b->pipe_reason ? b->pipe_reason : "");

            // typed depth texture, 2 levels of Z32_FLOAT_S8X24: level 1 written by M2MF, read back and sampled in place
            P::Texture tz;
            tz.target = abi::PipeTexTarget::k2D, tz.fmt = abi::PipeFmt::kZ32FloatS8X24Uint, tz.width = 64, tz.height = 32;
            tz.levels = 2, tz.use = abi::kTexUseDepth | abi::kTexUseSampled;
            const Ref rz = ref_layout(tz);
            P::Texture z16 = tz;
            z16.fmt = abi::PipeFmt::kZ16Unorm;
            const bool tsize = b->pipe_tex_size(b, tz) == rz.size && !b->pipe_tex_size(b, z16);
            tz.mem = {kZt, rz.size}, tz.driver_layout = true;
            for (uint64_t i = 0; i < rz.size; i += 4) s.w32v(kZt + i, 0);
            std::vector<uint8_t> sysmem(260 * 1024);
            std::vector<uint8_t>* const sys0 = s.sys;
            const uint64_t sys_base0 = s.sys_base;
            const bool own_stage = !d.stage.bytes;
            if (own_stage) {
                s.sys = &sysmem, s.sys_base = 0x40000000;
                d.stage.cpu = sysmem.data(), d.stage.phys = s.sys_base, d.stage.bytes = 256 * 1024, d.stage.mapped = false;
                d.stage.report = reinterpret_cast<uint32_t*>(sysmem.data() + 256 * 1024), d.stage.report_phys = s.sys_base + 256 * 1024;
            }
            std::vector<uint32_t> zin(4 * 3 * 2), zback(zin.size(), 0);
            for (uint32_t i = 0; i < zin.size(); ++i) zin[i] = i & 1 ? i : 0x3f000000u + i;
            const uint32_t m1 = s.m2mf;
            const bool okw = b->pipe_tex_write(b, tz, 1, 0, 5, 3, 4, 3, zin.data());
            b->hw_wait_idle(b);
            bool zplaced = s.m2mf > m1;
            for (uint32_t y = 0; y < 3; ++y)
                for (uint32_t x = 0; x < 4; ++x) {
                    const uint64_t a = kZt + rz.off[1] + Sim::bl_off((5 + x) * 8, 3 + y, rz.pitch[1], rz.tile[1]);
                    zplaced &= s.v32(a) == zin[(y * 4 + x) * 2] && s.v32(a + 4) == zin[(y * 4 + x) * 2 + 1];
                }
            const bool okr = b->pipe_tex_read(b, tz, 1, 0, 5, 3, 4, 3, zback.data()) && zback == zin;
            P::State sv = st;
            P::TexBinding& vb = sv.tex[1][0];
            vb.tex = tz;
            vb.samp.mip = abi::PipeMipFilter::kNearest;
            const size_t mips0 = d.accel->mips.size();
            const bool okd = b->pipe_draw_supported(b, sv, dr) && b->pipe_draw(b, sv, dr);
            (void)fence_wait(d, fence_emit(d));
            const uint64_t at = d.accel->txc.vram + uint64_t{s.st3[0x1448 + kStageFp * 8] >> 9} * 32;
            const uint64_t tva = kVmZ32S8Base + d.scanout_vram + kZt;
            const bool tic = s.v32(at + 4) == lo(tva) && (s.v32(at + 8) & 0xff) == hi(tva) &&
                             (s.v32(at + 8) >> 22 & 7) == (rz.tile[0] >> 4) && d.accel->mips.size() == mips0;
            CHECK(tsize && okw && zplaced && okr && okd && tic && s.bad == bad0,
                  "depth texture in its zeta storage type: size %d, write %d %d, read %d, sampled %d TIC %08x %08x, %s %s",
                  tsize, okw, zplaced, okr, okd, s.v32(at + 4), s.v32(at + 8), s.why, b->pipe_reason ? b->pipe_reason : "");

            // depth only between two window BOs: drawn in place as the colour view, the source sampled as depth
            P::Surface zs2 = zs;
            zs2.mem = {kZo, zb};
            for (uint64_t i = 0; i < zb; i += 4) s.w32v(kZo + i, 0);
            P::Blit zbl;
            zbl.dst[2] = kZw, zbl.dst[3] = kZh, zbl.src[2] = kZw, zbl.src[3] = kZh, zbl.clip = {0, 0, kZw, kZh};
            zbl.mask = abi::kPipeBlitDepth;
            const uint32_t draws0 = s.draws, zd0 = s.rt_zeta_draws;
            const bool okz = b->pipe_blit_region(b, zs2, zs, zbl);
            b->hw_wait_idle(b);
            const uint64_t at2 = d.accel->txc.vram + uint64_t{s.st3[0x1448 + kStageFp * 8] >> 9} * 32;
            const uint64_t rva = uint64_t{s.st3[0x200]} << 32 | s.st3[0x204];
            const bool drawn = s.draws == draws0 + 1 && s.rt_zeta_draws > zd0 && rva == kVmZetaBase + d.scanout_vram + kZo &&
                               s.st3[0x208] == 0xd5 && s.st3[0x20c] == tile && s.st3[0x1a00] == 0x0111 &&
                               s.v32(at2 + 4) == lo(zva) && d.accel->zs.size() == zcopies;
            CHECK(okz && drawn && s.bad == bad0,
                  "depth blit between depth BOs in place: ok %d draws %u zeta RT %u RT %llx %02x tile %02x mask %04x TIC %08x, %s %s",
                  okz, s.draws - draws0, s.rt_zeta_draws - zd0, static_cast<unsigned long long>(rva), s.st3[0x208], s.st3[0x20c],
                  s.st3[0x1a00], s.v32(at2 + 4), s.why, b->pipe_reason ? b->pipe_reason : "");
            // Z32F and Z32F_S8X24 between two window BOs in their storage type: the colour views are R32_FLOAT and
            // R32G32_FLOAT, PROP traps RT_STORAGE_TYPE_MISMATCH for RGBA8 / RG32UI there (G86, getteximage-depth)
            for (const auto& [zfmt, bpp, rtf, base] : {std::tuple{abi::PipeFmt::kZ32Float, 4u, 0xe5u, kVmZ32Base},
                                                       std::tuple{abi::PipeFmt::kZ32FloatS8X24Uint, 8u, 0xcbu, kVmZ32S8Base}}) {
                const uint64_t zfb = b->pipe_zs_size(b, zfmt, kZw, kZh, kZw * bpp);
                P::Surface zf = zs, zf2 = zs;
                zf.fmt = zf2.fmt = zfmt, zf.pitch = zf2.pitch = kZw * bpp, zf.mem = {kZb, zfb}, zf2.mem = {kZo, zfb};
                for (uint64_t i = 0; i < zfb; i += 4) s.w32v(kZo + i, 0);
                const uint32_t bad1 = s.bad, draws1 = s.draws, zd1 = s.rt_zeta_draws;
                const bool okf = zfb && b->pipe_blit_region(b, zf2, zf, zbl);
                b->hw_wait_idle(b);
                const uint64_t fva = uint64_t{s.st3[0x200]} << 32 | s.st3[0x204];
                CHECK(okf && s.draws == draws1 + 1 && s.rt_zeta_draws > zd1 && fva == base + d.scanout_vram + kZo &&
                          s.st3[0x208] == rtf && s.bad == bad1,
                      "Z32F%s depth blit in place: ok %d draws %u zeta RT %u RT %llx %02x, %s %s", bpp == 8 ? "_S8X24" : "", okf, s.draws - draws1,
                      s.rt_zeta_draws - zd1, static_cast<unsigned long long>(fva), s.st3[0x208], s.why,
                      b->pipe_reason ? b->pipe_reason : "");
                s.bad = bad1;
            }
            // texture writes go through the staging copies, idle or sampled (the BAR1 path, set tex_bar1, is gone:
            // wrong texels on the G86)
            {
                P::Texture tc;
                tc.target = abi::PipeTexTarget::k2D, tc.fmt = abi::PipeFmt::kB8G8R8A8Unorm, tc.width = 64, tc.height = 64;
                tc.levels = 1;
                const Ref rc = ref_layout(tc);
                tc.mem = {kZt, rc.size}, tc.driver_layout = true;
                for (uint64_t i = 0; i < rc.size; i += 4) s.w32v(kZt + i, 0);
                b->hw_wait_idle(b);
                const bool on = !b->hw_set(b, "tex_bar1", 8, 1);
                std::vector<uint32_t> cin(10 * 5);
                for (uint32_t i = 0; i < cin.size(); ++i) cin[i] = 0xff000000u | i * 0x010203u;
                auto placed_ok = [&]() {
                    bool ok = true;
                    for (uint32_t y = 0; y < 5; ++y)
                        for (uint32_t x = 0; x < 10; ++x)
                            ok &= s.v32(kZt + Sim::bl_off((30 + x) * 4, 7 + y, rc.pitch[0], rc.tile[0])) == cin[y * 10 + x];
                    return ok;
                };
                const uint32_t cp0 = s.blits;
                const bool okw1 = b->pipe_tex_write(b, tc, 0, 0, 30, 7, 10, 5, cin.data());
                b->hw_wait_idle(b);
                const bool cpu = s.blits > cp0 && placed_ok();
                P::State sb = st;
                sb.tex[1][0].tex = tc;
                const bool okd2 = b->pipe_draw_supported(b, sb, dr) && b->pipe_draw(b, sb, dr);
                for (uint32_t& v : cin) v ^= 0x00ffffffu;
                const bool okw2 = b->pipe_tex_write(b, tc, 0, 0, 30, 7, 10, 5, cin.data());
                b->hw_wait_idle(b);
                const bool staged = placed_ok();
                CHECK(on && okw1 && cpu && okd2 && okw2 && staged && s.bad == bad0,
                      "texture writes staged: no tex_bar1 %d, idle write %d %d, sampled write %d %d %d, %s", on, okw1, cpu, okd2,
                      okw2, staged, s.why);
                // buffer copies on M2MF (pipe_tex_copy): the region to rows 260 bytes apart and other rows back
                bool tcopy = false;
                if (b->pipe_tex_copy) {
                    constexpr uint32_t kRows = kZo, kRp = 260;
                    for (uint32_t i = 0; i < kRp * 5 / 4; ++i) s.w32v(kRows + i * 4, 0);
                    const uint32_t m4 = s.m2mf;
                    const bool to = b->pipe_tex_copy(b, tc, 0, 0, {30, 7, 10, 5}, 0, kRows, kRp, true);
                    b->hw_wait_idle(b);
                    bool rows = s.m2mf > m4;
                    for (uint32_t y = 0; y < 5; ++y)
                        for (uint32_t x = 0; x < 10; ++x) rows &= s.v32(kRows + y * kRp + x * 4) == cin[y * 10 + x];
                    for (uint32_t i = 0; i < 50; ++i) s.w32v(kRows + (i / 10) * kRp + (i % 10) * 4, cin[i] = 0xff00ff00u + i);
                    const bool from = b->pipe_tex_copy(b, tc, 0, 0, {30, 7, 10, 5}, 0, kRows, kRp, false);
                    b->hw_wait_idle(b);
                    const bool aspect = !b->pipe_tex_copy(b, tz, 0, 0, {0, 0, 4, 4}, abi::kPipeCopyStencil, kRows, kRp, true);
                    tcopy = to && rows && from && placed_ok() && aspect;
                    CHECK(tcopy && s.bad == bad0, "driver-layout buffer copies on M2MF: to %d %d from %d %d, aspect left %d, %s", to,
                          rows, from, placed_ok(), aspect, s.why);
                }
            }
            if (own_stage) {
                (void)stage_drain(d);
                d.stage = {}, s.sys = sys0, s.sys_base = sys_base0;
            }
        }
    }

    // CLEAR_BUFFERS ignores the stencil write mask (G86): a partial mask draws a stencil-REPLACE triangle instead.
    {
        P::State sm = st;
        sm.ds.front.writemask = 0x0f;
        P::Clear cs;
        cs.mask = abi::kPipeClearColor | abi::kPipeClearStencil, cs.stencil = 0x1a5;
        cs.color[1] = 1.0f;
        const uint32_t c0n = s.clears, z0n = s.zclears, d0n = s.draws;
        bool okm = b->pipe_clear(b, sm, cs);
        (void)fence_wait(d, fence_emit(d));
        CHECK(okm && s.clears == c0n + 1 && s.zclears == z0n && s.draws == d0n + 1 && s.bad == 0 &&
                  s.st3[0x1380] == 1 && s.st3[0x1384] == 0x1e01 && s.st3[0x1388] == 0x1e01 && s.st3[0x138c] == 0x1e01 &&
                  s.st3[0x1390] == 0x207 && s.st3[0x1394] == 0xa5 && s.st3[0x1398] == 0x0f && s.st3[0x1a00] == 0 &&
                  s.st3[0x12cc] == 0 && s.st3[0xd78] == 3,
              "partial stencil mask clears with a draw: %u clears %u zclears %u draws, %s", s.clears - c0n,
              s.zclears - z0n, s.draws - d0n, s.why);
        sm.ds.front.writemask = 0xff;
        okm = b->pipe_clear(b, sm, cs);
        (void)fence_wait(d, fence_emit(d));
        CHECK(okm && s.clears == c0n + 2 && s.zclears == z0n + 1 && s.draws == d0n + 1 && s.bad == 0,
              "full stencil mask stays on CLEAR_BUFFERS: %s", s.why);
    }

    // Occlusion query: COUNTER_RESET at begin, SAMPLECNT only around counted draws (not the clear's triangle),
    // a report per interval, intervals summed.
    {
        CHECK(caps.samples_bits == 32 && b->pipe_query_create && b->pipe_query_begin && b->pipe_query_end &&
                  b->pipe_query_result && b->pipe_query_destroy, "occlusion query hooks");
        P::Query* q = b->pipe_query_create(b, abi::PipeQueryType::kSamplesPassed, 0);
        P::State sq = st, sm = st;
        sq.count_samples = true;
        sm.ds.front.writemask = 0x0f;
        P::Clear cq;
        cq.mask = abi::kPipeClearColor | abi::kPipeClearStencil;
        dr.indexed = false, dr.first = 0, dr.count = 3;
        const uint32_t r0 = s.reports;
        bool okq = q && b->pipe_draw(b, st, dr) && b->pipe_query_begin(b, q) && b->pipe_draw(b, sq, dr) &&
                   b->pipe_clear(b, sm, cq) && b->pipe_draw(b, st, dr) && b->pipe_draw(b, sq, dr) && b->pipe_query_end(b, q);
        uint64_t v = 0;
        bool avail = okq && (b->pipe_query_result(b, q, false, v) == fb::QueryState::kReady); // the first poll may only submit
        avail = avail || (okq && (b->pipe_query_result(b, q, false, v) == fb::QueryState::kReady));
        CHECK(okq && avail && v == 2 * Sim::kSimSamples && s.reports == r0 + 1 && s.counted_clears == 0 &&
                  s.st3[0x1514] == 0 && s.bad == 0,
              "occlusion interval: %llu samples, %u reports, %u counted clears, %s", (unsigned long long)v,
              s.reports - r0, s.counted_clears, s.why);
        okq = b->pipe_query_begin(b, q) && b->pipe_draw(b, sq, dr) && b->pipe_query_end(b, q) &&
              (b->pipe_query_result(b, q, true, v) == fb::QueryState::kReady);
        CHECK(okq && v == 3 * Sim::kSimSamples && s.reports == r0 + 2 && s.bad == 0,
              "occlusion intervals accumulate: %llu, %s", (unsigned long long)v, s.why);
        okq = b->pipe_query_begin(b, q) && b->pipe_draw(b, sq, dr);
        if (q) b->pipe_query_destroy(b, q); // active: its slot returns without a report
        CHECK(okq && s.bad == 0, "destroy of an active occlusion query");
        P::Query* q2 = b->pipe_query_create(b, abi::PipeQueryType::kSamplesPassed, 0);
        okq = q2 && b->pipe_query_begin(b, q2) && b->pipe_draw(b, sq, dr) && b->pipe_query_end(b, q2) &&
              (b->pipe_query_result(b, q2, true, v) == fb::QueryState::kReady);
        CHECK(okq && v == Sim::kSimSamples && s.bad == 0, "COUNTER_RESET starts a new interval: %llu", (unsigned long long)v);
        P::State sn = sq;
        sn.zs = {};
        okq = q2 && b->pipe_query_begin(b, q2) && b->pipe_draw(b, sn, dr) && b->pipe_query_end(b, q2) &&
              (b->pipe_query_result(b, q2, true, v) == fb::QueryState::kReady);
        CHECK(okq && v == 2 * Sim::kSimSamples && s.st3[0x1538] && !s.st3[0x12cc] && s.bad == 0,
              "counted draw without depth binds a zeta surface: %llu, %s", (unsigned long long)v, s.why);
        if (q2) b->pipe_query_destroy(b, q2);
        st.count_samples = false;
    }

    // Timer query: a timestamp report at begin and at end, the result is their difference summed over intervals;
    // an occlusion interval inside it is independent
    {
        CHECK(caps.timer_bits == 64, "timer bits %u", caps.timer_bits);
        P::Query* t = b->pipe_query_create(b, abi::PipeQueryType::kTimeElapsed, 0);
        P::Query* o = b->pipe_query_create(b, abi::PipeQueryType::kSamplesPassed, 0);
        P::State sq = st;
        sq.count_samples = true;
        dr.indexed = false, dr.first = 0, dr.count = 3;
        const uint32_t t0 = s.time_reports, r0 = s.reports;
        bool okt = t && o && b->pipe_query_begin(b, t) && b->pipe_draw(b, st, dr) && b->pipe_query_begin(b, o) &&
                   b->pipe_draw(b, sq, dr) && b->pipe_query_end(b, o) && b->pipe_query_end(b, t);
        uint64_t v = 0, n = 0;
        okt = okt && (b->pipe_query_result(b, t, true, v) == fb::QueryState::kReady) && (b->pipe_query_result(b, o, true, n) == fb::QueryState::kReady);
        CHECK(okt && v == 2 * Sim::kSimDrawNs && n == Sim::kSimSamples && s.time_reports == t0 + 2 &&
                  s.reports == r0 + 1 && s.bad == 0,
              "time elapsed %llu ns, %u timestamp reports, %llu samples, %s", (unsigned long long)v,
              s.time_reports - t0, (unsigned long long)n, s.why);
        okt = b->pipe_query_begin(b, t) && b->pipe_query_end(b, t);
        bool avail = okt && (b->pipe_query_result(b, t, false, v) == fb::QueryState::kReady);
        avail = avail || (okt && (b->pipe_query_result(b, t, false, v) == fb::QueryState::kReady));
        CHECK(okt && avail && v == 2 * Sim::kSimDrawNs && s.time_reports == t0 + 4 && s.bad == 0,
              "empty interval adds nothing: %llu", (unsigned long long)v);
        okt = b->pipe_query_begin(b, t) && b->pipe_draw(b, st, dr);
        if (t) b->pipe_query_destroy(b, t); // active: the begin report's slot waits for the GPU
        if (o) b->pipe_query_destroy(b, o);
        (void)fence_wait(d, fence_emit(d));
        CHECK(okt && s.time_reports == t0 + 5 && s.bad == 0 && !d.chan.lost, "destroy of an active timer query");
        // Timestamps: one PTIMER report after the work before it (Mesa PIPE_QUERY_TIMESTAMP); the last one counts
        P::Query* ts = b->pipe_query_create(b, abi::PipeQueryType::kTimestamp, 0);
        bool oks = ts && b->pipe_query_begin(b, ts) && b->pipe_query_end(b, ts) && b->pipe_draw(b, st, dr) &&
                   b->pipe_query_begin(b, ts) && b->pipe_query_end(b, ts);
        uint64_t at = 0;
        oks = oks && (b->pipe_query_result(b, ts, true, at) == fb::QueryState::kReady);
        const uint64_t want = s.sim_ns, cpu0 = b->pipe_timestamp ? b->pipe_timestamp(b) : 0, cpu1 = b->pipe_timestamp ? b->pipe_timestamp(b) : 0;
        CHECK(oks && at == want && s.time_reports == t0 + 7 && cpu1 > cpu0 && s.bad == 0,
              "timestamp %llu ns (sim %llu), %u reports, clock %llu then %llu, %s", (unsigned long long)at,
              (unsigned long long)want, s.time_reports - t0, (unsigned long long)cpu0, (unsigned long long)cpu1, s.why);
        if (ts) b->pipe_query_destroy(b, ts);
    }

    // Geometry program: GP state and linkage, the draw's primitive type, a primitive query around it
    {
        CHECK((caps.features & abi::kPipeFeatGeometry) && caps.max_gs_vertices == 1024 && caps.max_gs_vec4s == 256 &&
                  caps.max_gs_inputs == 15 && caps.max_gs_outputs == 16,
              "geometry caps %u %u %u %u", caps.max_gs_vertices, caps.max_gs_vec4s, caps.max_gs_inputs, caps.max_gs_outputs);
        CHECK(caps.sample_pos[0][0] == 0x44 && caps.sample_pos[0][1] == 0xcc && caps.sample_pos[1][0] == 0x26 &&
                  caps.sample_pos[1][3] == 0xea && !gpu::pipe::standard_sample_positions(caps),
              "G80 sample locations (Mesa nv50_context_get_sample_position): %02x %02x", caps.sample_pos[0][0], caps.sample_pos[0][1]);
        static const char gv[] = "#version 150\nin vec4 pos; out vec4 vcol; void main() { gl_Position = pos; vcol = pos.yxwz; }\n";
        static const char gg[] = "#version 150\nlayout(triangles) in; layout(triangle_strip, max_vertices = 3) out;\n"
                                 "in vec4 vcol[]; out vec4 col; flat out int id;\n"
                                 "void main() { for (int i = 0; i < 3; ++i) { gl_Position = gl_in[i].gl_Position;\n"
                                 "  col = vcol[2 - i]; id = gl_PrimitiveIDIn; EmitVertex(); } }\n";
        static const char gf[] = "#version 150\nin vec4 col; flat in int id; out vec4 o; void main() { o = col + float(id); }\n";
        G::Options go;
        go.max_version = 150;
        auto* sv = gpu::make<G::Shader>();
        auto* sg = gpu::make<G::Shader>();
        auto* sf = gpu::make<G::Shader>();
        auto* pg = gpu::make<G::Program>();
        bool okg = G::compile(gpu::shader::Stage::kVertex, gv, sizeof(gv) - 1, go, *sv) &&
                   G::compile(gpu::shader::Stage::kGeometry, gg, sizeof(gg) - 1, go, *sg) &&
                   G::compile(gpu::shader::Stage::kFragment, gf, sizeof(gf) - 1, go, *sf) &&
                   G::link(*sv, *sf, nullptr, 0, *pg, nullptr, 0, {}, sg);
        P::Shader* hv = okg ? b->pipe_shader_create(b, pg->vs) : nullptr;
        P::Shader* hg = okg ? b->pipe_shader_create(b, pg->gs) : nullptr;
        P::Shader* hf = okg ? b->pipe_shader_create(b, pg->fs) : nullptr;
        CHECK(hv && hg && hf, "GLSL geometry program compiled for G80");
        P::State sg2 = st;
        sg2.vs = hv, sg2.gs = hg, sg2.fs = hf;
        dr.indexed = false, dr.first = 0, dr.count = 3, dr.prim = abi::PipePrim::kTriangles;
        P::Query* q = b->pipe_query_create(b, abi::PipeQueryType::kPrimsGenerated, 0);
        const uint32_t g0 = s.gp_draws, pr0 = s.prim_reports;
        okg = hv && hg && hf && q && b->pipe_draw_supported(b, sg2, dr) && b->pipe_query_begin(b, q);
        sg2.count_prims = true;
        okg = okg && b->pipe_draw(b, sg2, dr) && b->pipe_query_end(b, q);
        sg2.count_prims = false;
        okg = okg && b->pipe_draw(b, sg2, dr); // outside the interval
        uint64_t np = ~0ull;
        okg = okg && (b->pipe_query_result(b, q, true, np) == fb::QueryState::kReady);
        const uint32_t vmap = s.st3[mVpResultMap], vsz = s.st3[mVpResultMapSize];
        CHECK(okg && np == 1 && s.prim_reports == pr0 + 2 && s.gp_draws == g0 + 2 && s.st3[mGpEnable] == 1 &&
                  s.st3[mGpOutputPrimitiveType] == 3 && s.st3[mGpVertexOutputCount] == 3 &&
                  (s.st3[mBuiltinAttrEn] & 0x100) && vsz == 8 && vmap == 0x03020100u && s.bad == 0,
              "geometry draw: %llu primitives counted, %u reports, GP_ENABLE %u type %u count %u, VP map %u %08x, %s",
              (unsigned long long)np, s.prim_reports - pr0, s.st3[mGpEnable], s.st3[mGpOutputPrimitiveType],
              s.st3[mGpVertexOutputCount], vsz, vmap, s.why);
        // Statistics: VFETCH and RAST counter pairs around the draws of the interval, compute and tessellation
        // counters kept by the driver
        {
            const abi::PipeQueryType ty[4] = {abi::PipeQueryType::kIaVertices, abi::PipeQueryType::kClipPrims,
                                              abi::PipeQueryType::kTcsPatches, abi::PipeQueryType::kCsInvocations};
            P::Query* sq[4] = {};
            bool oks = (caps.features2 & abi::kPipeFeat2PipelineStats) != 0;
            for (uint32_t i = 0; i < 4; ++i) oks = oks && (sq[i] = b->pipe_query_create(b, ty[i], 0)) && b->pipe_query_begin(b, sq[i]);
            const uint32_t sr0 = s.stat_reports;
            sg2.count_stats = true;
            oks = oks && b->pipe_draw(b, sg2, dr) && b->pipe_draw(b, sg2, dr);
            for (uint32_t i = 0; i < 4; ++i) oks = oks && b->pipe_query_end(b, sq[i]);
            sg2.count_stats = false;
            oks = oks && b->pipe_draw(b, sg2, dr); // outside the intervals
            uint64_t v[4] = {~0ull, ~0ull, ~0ull, ~0ull};
            for (uint32_t i = 0; i < 4; ++i) oks = oks && b->pipe_query_result(b, sq[i], true, v[i]) == fb::QueryState::kReady;
            CHECK(oks && v[0] == 6 && v[1] == 2 && v[2] == 0 && v[3] == 0 && s.stat_reports == sr0 + 8 && s.bad == 0,
                  "statistics queries: vertices %llu, clipped primitives %llu, patches %llu, invocations %llu, %u reports, %s",
                  (unsigned long long)v[0], (unsigned long long)v[1], (unsigned long long)v[2], (unsigned long long)v[3],
                  s.stat_reports - sr0, s.why);
            for (P::Query* q2 : sq)
                if (q2) b->pipe_query_destroy(b, q2);
        }
        // The GP takes triangles only
        P::Draw dp = dr;
        dp.prim = abi::PipePrim::kPoints;
        CHECK(!b->pipe_draw_supported(b, sg2, dp) && b->pipe_draw_supported(b, sg2, dr), "geometry draws: primitive type");
        // Layered colour and depth targets: one block-linear copy of all layers, RT_ARRAY_MODE and the layer
        // strides (Mesa nv50_validate_fb), the layer the GP writes routed through LAYER
        {
            static const char gl[] = "#version 150\nlayout(triangles) in; layout(triangle_strip, max_vertices = 3) out;\n"
                                     "in vec4 vcol[]; out vec4 col; flat out int id;\n"
                                     "void main() { for (int i = 0; i < 3; ++i) { gl_Position = gl_in[i].gl_Position;\n"
                                     "  col = vcol[i]; id = 0; gl_Layer = 1; EmitVertex(); } }\n";
            auto* sgl = gpu::make<G::Shader>();
            auto* pl = gpu::make<G::Program>();
            const bool okl = G::compile(gpu::shader::Stage::kGeometry, gl, sizeof(gl) - 1, go, *sgl) &&
                             G::link(*sv, *sf, nullptr, 0, *pl, nullptr, 0, {}, sgl);
            P::Shader* hl = okl ? b->pipe_shader_create(b, pl->gs) : nullptr;
            P::Shader* hv2 = okl ? b->pipe_shader_create(b, pl->vs) : nullptr;
            P::Shader* hf2 = okl ? b->pipe_shader_create(b, pl->fs) : nullptr;
            constexpr uint32_t kLc = 26u << 20, kLz = 27u << 20, kLw = 64, kLh = 32, kLs = kLw * kLh * 4 + 0x100;
            P::State sl = sg2;
            sl.vs = hv2, sl.gs = hl, sl.fs = hf2;
            P::Surface& lc = sl.color[0];
            lc.width = kLw, lc.height = kLh, lc.pitch = kLw * 4, lc.mem = {kLc, kLs * 2}, lc.layers = 2, lc.layer_stride = kLs;
            sl.zs.width = kLw, sl.zs.height = kLh, sl.zs.pitch = kLw * 4, sl.zs.mem = {kLz, kLs * 2};
            sl.zs.layers = 2, sl.zs.layer_stride = kLs;
            sl.vp = {0, 0, kLw, kLh, 0, 1};
            const uint32_t bl0 = s.blits, ld0 = s.layered_draws;
            bool okd = hl && hv2 && hf2 && b->pipe_draw_supported(b, sl, dr) && b->pipe_draw(b, sl, dr);
            (void)fence_wait(d, fence_emit(d));
            const CSurf* lcs = csurf_find(*d.accel, d.scanout_vram + kLc, kLw * 4);
            const uint32_t loads = s.blits - bl0;
            CHECK(okd && lcs && lcs->layers == 2 && s.st3[mRtArrayMode] == 2 && s.st3[0x200 + 0x10] == lcs->layer_bytes >> 2 &&
                      (s.st3[0x1230] & 0xffff) == 2 && !(s.st3[0x1230] >> 16) && s.st3[mLayer] == 0x10000 &&
                      s.layered_draws == ld0 + 1 && s.bad == 0,
                  "layered draw: copy layers %u, RT_ARRAY_MODE %u, stride %08x, ZETA_HORIZ %08x, LAYER %08x, %u blits, %s",
                  lcs ? lcs->layers : 0, s.st3[mRtArrayMode], s.st3[0x210], s.st3[0x1230], s.st3[mLayer], loads, s.why);
            // Both layers go back to the BO; a single layer bound afterwards takes a copy of its own
            const uint32_t bl1 = s.blits;
            resolve(d, d.scanout_vram + kLc, kLs * 2);
            (void)fence_wait(d, fence_emit(d));
            const uint32_t back = s.blits - bl1;
            P::State s1 = st;
            s1.color[0] = lc, s1.color[0].mem = {kLc + kLs, kLs}, s1.color[0].layers = 1, s1.color[0].layer_stride = 0;
            s1.zs = {}, s1.ds.depth_test = s1.ds.depth_write = false;
            s1.vp = {0, 0, kLw, kLh, 0, 1};
            okd = b->pipe_draw(b, s1, dr);
            (void)fence_wait(d, fence_emit(d));
            const CSurf* stale = csurf_find(*d.accel, d.scanout_vram + kLc, kLw * 4);
            CHECK(okd && back == 2 && (!stale || (!stale->clean && !stale->active)) && s.bad == 0,
                  "layered copy resolved per layer (%u blits), stale after a draw into one layer: %s", back, s.why);
            P::State sb = sl;
            sb.color[0].layer_stride = kLw * 4; // layers overlap
            CHECK(!b->pipe_draw_supported(b, sb, dr), "overlapping layers declined");
            for (P::Shader* h : {hl, hv2, hf2})
                if (h) b->pipe_shader_destroy(b, h);
            gpu::destroy(sgl), gpu::destroy(pl);
        }
        // Triangle strips with adjacency drop the last vertex of an odd count (GL 4.6 section 10.1.13), also per
        // restart; the G80 would take it as the last adjacent vertex
        {
            static const char ga[] = "#version 150\nlayout(triangles_adjacency) in; layout(triangle_strip, max_vertices = 3) out;\n"
                                     "in vec4 vcol[]; out vec4 col; flat out int id;\n"
                                     "void main() { for (int i = 0; i < 6; i += 2) { gl_Position = gl_in[i].gl_Position;\n"
                                     "  col = vcol[i + 1]; id = 0; EmitVertex(); } }\n";
            auto* sga = gpu::make<G::Shader>();
            auto* pa = gpu::make<G::Program>();
            const bool oka = G::compile(gpu::shader::Stage::kGeometry, ga, sizeof(ga) - 1, go, *sga) &&
                             G::link(*sv, *sf, nullptr, 0, *pa, nullptr, 0, {}, sga);
            P::Shader* ha = oka ? b->pipe_shader_create(b, pa->gs) : nullptr;
            P::Shader* hv3 = oka ? b->pipe_shader_create(b, pa->vs) : nullptr;
            P::Shader* hf3 = oka ? b->pipe_shader_create(b, pa->fs) : nullptr;
            P::State sa = st;
            sa.vs = hv3, sa.gs = ha, sa.fs = hf3;
            P::Draw da = dr;
            da.prim = abi::PipePrim::kTriangleStripAdj, da.indexed = false, da.first = 0, da.count = 7;
            const uint32_t a0 = s.adj_draws;
            bool okd = ha && hv3 && hf3 && b->pipe_draw_supported(b, sa, da) && b->pipe_draw(b, sa, da);
            (void)fence_wait(d, fence_emit(d));
            const uint32_t arrays = s.adj_vertices;
            // u16: strips of 7 and 6 vertices, then one of 5 that keeps 4
            static const uint16_t ai[] = {0, 1, 2, 3, 4, 5, 6, 0xffff, 7, 8, 9, 10, 11, 12, 0xffff, 1, 2, 3, 4, 5};
            constexpr uint32_t kAi = (22u << 20) + 0x3000;
            okd = okd && b->pipe_write(b, kAi, ai, sizeof(ai));
            sa.ib = {{kAi, sizeof(ai)}, 2, true, 0xffffu};
            da.indexed = true, da.count = sizeof(ai) / 2;
            okd = okd && b->pipe_draw(b, sa, da);
            (void)fence_wait(d, fence_emit(d));
            const std::vector<uint32_t> want = {0, 1, 2, 3, 4, 5, 0xffff, 7, 8, 9, 10, 11, 12, 0xffff, 1, 2, 3, 4};
            const bool restart_ok = s.last_idx == want;
            sa.ib.restart = false, da.count = 7;
            okd = okd && b->pipe_draw(b, sa, da);
            (void)fence_wait(d, fence_emit(d));
            CHECK(okd && arrays == 6 && restart_ok && s.adj_vertices == 6 && s.adj_draws == a0 + 3 && s.bad == 0,
                  "triangle strip with adjacency: %u array vertices, restart strips %s, %u indexed, %s", arrays,
                  restart_ok ? "trimmed" : "wrong", s.adj_vertices, s.why);
            for (P::Shader* h : {ha, hv3, hf3})
                if (h) b->pipe_shader_destroy(b, h);
            gpu::destroy(sga), gpu::destroy(pa);
        }
        {   // VP results past 0x3f cannot reach the FP: VP_RESULT_MAP takes 0x40 / 0x41 as constants
            auto vs_with = [&](uint32_t generics) {
                gpu::shader::Module m;
                m.stage = gpu::shader::Stage::kVertex;
                const uint32_t in = m.input(gpu::shader::Sem::kGeneric, 0);
                m.emit(gpu::shader::Op::kMov, gpu::shader::odst(m.output(gpu::shader::Sem::kPosition)), gpu::shader::isrc(in));
                for (uint32_t g = 0; g < generics; ++g)
                    m.emit(gpu::shader::Op::kMov, gpu::shader::odst(m.output(gpu::shader::Sem::kGeneric, static_cast<uint8_t>(g))),
                           gpu::shader::isrc(in));
                m.emit(gpu::shader::Op::kRet);
                return b->pipe_shader_create(b, m);
            };
            P::Shader* v15 = vs_with(15);
            P::Shader* v16 = vs_with(16);
            P::State s15 = st, s16 = st;
            s15.vs = v15, s16.vs = v16;
            const bool ok15 = v15 && b->pipe_draw_supported(b, s15, dr);
            const bool no16 = v16 && !b->pipe_draw_supported(b, s16, dr) && b->pipe_reason &&
                              std::strstr(b->pipe_reason, "VP_RESULT_MAP");
            CHECK(ok15 && no16, "VP results: 64 components linked, 68 refused (%s)", b->pipe_reason ? b->pipe_reason : "");
            for (P::Shader* h : {v15, v16})
                if (h) b->pipe_shader_destroy(b, h);
        }
        {   // alpha to coverage on a single-sampled target: MULTISAMPLE_ENABLE with MULTISAMPLE_CTRL (vksuite alpha-to-coverage-1x)
            P::State sa = st;
            sa.ms.alpha_to_coverage = true;
            bool oka = b->pipe_draw(b, sa, dr);
            (void)fence_wait(d, fence_emit(d));
            const uint32_t en = s.st3[0x1534], ctl = s.st3[0x153c], mode = s.st3[0x15d0];
            oka = oka && b->pipe_draw(b, st, dr);
            (void)fence_wait(d, fence_emit(d));
            CHECK(oka && en == 1 && ctl == 1 && mode == 0 && s.st3[0x1534] == 0 && s.st3[0x153c] == 0 && s.bad == 0,
                  "alpha to coverage 1x: MULTISAMPLE_ENABLE %u CTRL %x MODE %u, then %u %x, %s", en, ctl, mode, s.st3[0x1534],
                  s.st3[0x153c], s.why);
        }
        okg = b->pipe_draw(b, st, dr);
        (void)fence_wait(d, fence_emit(d));
        CHECK(okg && s.st3[mGpEnable] == 0 && s.bad == 0, "GP disabled again without a geometry shader");
        if (q) b->pipe_query_destroy(b, q);
        for (P::Shader* h : {hv, hg, hf})
            if (h) b->pipe_shader_destroy(b, h);
        gpu::destroy(sv), gpu::destroy(sg), gpu::destroy(sf), gpu::destroy(pg);
    }

    // State beyond the hardware tier runs in software per draw.
    P::State st2 = st;
    st2.ncolor = 2, st2.color[1] = st.color[0];
    P::State st3 = st;
    st3.tex[1][0].samp.compare = 1; // depth compare
    P::State st4 = st;
    st4.tex[1][0].tex.levels = 0;   // no level to sample
    P::State st5 = st;
    st5.color[0].mem.vram = b->vram_bytes; // past the gpu-srv range
    P::State st6 = st;
    st6.cb[0][0].bytes = 0;
    dr.indexed = false, dr.count = 3;
    CHECK(!b->pipe_draw_supported(b, st2, dr) && !b->pipe_draw_supported(b, st3, dr) &&
              !b->pipe_draw_supported(b, st4, dr) && !b->pipe_draw_supported(b, st5, dr) &&
              !b->pipe_draw_supported(b, st6, dr) && b->pipe_draw_supported(b, st, dr) && !b->pipe_draw(b, st2, dr),
          "unsupported pipe state left to software");
    // Per-vertex edge flags run in software for triangle lists, not for strips
    P::State se = st;
    se.edge.on = true, se.edge.stride = 1;
    P::Draw ds = dr;
    ds.prim = abi::PipePrim::kTriangleStrip;
    CHECK(!b->pipe_draw_supported(b, se, dr) && b->pipe_draw_supported(b, se, ds), "edge flags left to software");

    // Unaligned pitches and mip chains sample a block-linear copy (mip_chain) instead of running in software.
    P::State su = st, sm = st;
    su.tex[1][0].tex.width = 40; // pitch 160 is not 64-byte aligned
    sm.tex[1][0].samp.mip = abi::PipeMipFilter::kLinear, sm.tex[1][0].tex.levels = 3;
    sm.tex[1][0].tex.mem.size = (64 * 64 + 32 * 32 + 16 * 16) * 4;
    const size_t mips0 = d.accel->mips.size();
    const bool okc = b->pipe_draw_supported(b, su, dr) && b->pipe_draw(b, su, dr) &&
                     b->pipe_draw_supported(b, sm, dr) && b->pipe_draw(b, sm, dr);
    CHECK(okc && d.accel->mips.size() == mips0 + 2 && s.bad == 0, "unaligned and mipmapped textures via block-linear copies: %zu %s",
          d.accel->mips.size() - mips0, s.why);

    // 1D, 3D and depth-compare textures sample ONE_D / THREE_D / TWO_D TICs of block-linear copies; the depth
    // copy lives in zeta-kind pages (colour-kind ones trap STORAGE_TYPE_MISMATCH on the G86).
    auto tic_of = [&]() {
        (void)fence_wait(d, fence_emit(d));
        const uint32_t i = s.st3[0x1448 + kStageFp * 8] >> 9;
        const uint64_t at = d.accel->txc.vram + uint64_t{i} * 32;
        return std::vector<uint32_t>{s.v32(at), s.v32(at + 8), s.v32(at + 20), s.v32(at + 0x10000)};
    };
    P::State s1 = st, s3 = st, sz = st;
    s1.tex[1][0].tex.target = abi::PipeTexTarget::k1D, s1.tex[1][0].tex.height = 1;
    s3.tex[1][0].tex.target = abi::PipeTexTarget::k3D, s3.tex[1][0].tex.width = s3.tex[1][0].tex.height = 16;
    s3.tex[1][0].tex.depth = 4;
    sz.tex[1][0].tex.fmt = abi::PipeFmt::kZ24UnormS8Uint;
    sz.tex[1][0].samp.compare = static_cast<uint32_t>(abi::PipeCompare::kGreater);
    const size_t mips1 = d.accel->mips.size();
    bool ok1 = b->pipe_draw_supported(b, s1, dr) && b->pipe_draw(b, s1, dr);
    const std::vector<uint32_t> t1 = tic_of();
    bool ok3 = b->pipe_draw_supported(b, s3, dr) && b->pipe_draw(b, s3, dr);
    const std::vector<uint32_t> t3 = tic_of();
    bool okz = b->pipe_draw_supported(b, sz, dr) && b->pipe_draw(b, sz, dr);
    const std::vector<uint32_t> tz = tic_of();
    const TexMip& m3 = d.accel->mips[mips1 + 1];
    CHECK(ok1 && ok3 && okz && d.accel->mips.size() == mips1 + 3 && s.bad == 0 && (t1[1] & 0x7c000) == 0 &&
              t1[2] == (0x10000u | 1) && (t3[1] & 0x7c000) == 0x8000 && t3[2] == (4u << 16 | 16) && m3.d == 4 &&
              m3.mem.size >= 4u * 16 * 64 && (tz[0] & 0x3f) == 0x2b && (tz[1] & 0x7c000) == 0x4000 &&
              (tz[3] & 0x1e00) == (0x200u | 4u << 10) && (t1[1] & 0xff) == (kVmColorBase >> 32) &&
              (tz[1] & 0xff) == (kVmZetaBase >> 32) && d.accel->mips[mips1 + 2].zeta == kZetaFmtZ24S8,
          "1D, 3D and depth-compare TICs: %08x %08x %08x tsc %08x, %s", t1[1], t3[1], tz[0], tz[3], s.why);
    // BC textures sample a block-linear copy of their blocks (DXT1 TIC format 0x24): 12x8 texels are 3x2 blocks
    // of 8 bytes, level 1 (6x4) 2x1 blocks one 64x4-byte level size after level 0
    {
        constexpr uint32_t kBc = 30u << 20;
        P::State sb = st;
        P::Texture& tb = sb.tex[1][0].tex;
        tb.fmt = abi::PipeFmt::kBc1Unorm, tb.width = 12, tb.height = 8, tb.levels = 2, tb.pitch = 0;
        tb.mem = {kBc, 6 * 8 + 2 * 8};
        sb.tex[1][0].samp.mip = abi::PipeMipFilter::kNearest;
        for (uint32_t i = 0; i < 16; ++i) s.w32v(kBc + i * 4, 0x01010101u * (i + 1));
        const size_t mb = d.accel->mips.size();
        const uint32_t bad = s.bad;
        const bool okb = b->pipe_draw_supported(b, sb, dr) && b->pipe_draw(b, sb, dr);
        const std::vector<uint32_t> tbc = tic_of();
        b->hw_wait_idle(b);
        const TexMip* m = d.accel->mips.size() == mb + 1 ? &d.accel->mips[mb] : nullptr;
        const uint64_t c = m ? m->mem.vram : 0;
        // block rows of 24 bytes for level 0 in a 64-byte GOB row, 16 for level 1, which starts 256 bytes in
        const bool lay = m && m->blk == 4 && s.v32(c) == 0x01010101u && s.v32(c + 20) == 0x06060606u &&
                         s.v32(c + 64) == 0x07070707u && s.v32(c + 84) == 0x0c0c0c0cu && s.v32(c + 256) == 0x0d0d0d0du &&
                         s.v32(c + 268) == 0x10101010u;
        CHECK(okb && lay && s.bad == bad && (tbc[0] & 0x3f) == 0x24 && (tbc[1] & 0x7c000) == 0x4000 &&
                  tbc[2] == (1u << 28 | 1u << 16 | 8u),
              "BC1 texture via a block-linear block copy: TIC %08x %08x %08x, copy %08x %08x %08x, %s", tbc[0], tbc[1], tbc[2],
              c ? s.v32(c + 64) : 0u, c ? s.v32(c + 256) : 0u, c ? s.v32(c + 268) : 0u, s.why);
    }
    // Texture gather and LOD query lowered in the driver: TG4 samples a free unit bound to the same texture with a
    // nearest filtering, non-mipmapped TSC; LODQ reads the sampler state from a driver-filled constant buffer.
    {
        gpu::Vec<uint8_t> blob;
        gpu::shader::Module mg, ml;
        const bool okb = gpu::shader::serialize(prg->fs, blob) && gpu::shader::deserialize(blob.data(), blob.size(), mg) &&
                         gpu::shader::deserialize(blob.data(), blob.size(), ml);
        for (auto& in : mg.code)
            if (in.op == gpu::shader::Op::kTex) in.op = gpu::shader::Op::kTg4, in.src[1] = gpu::shader::msrc(mg.imm_u(1, 0, 0, 0));
        for (auto& in : ml.code)
            if (in.op == gpu::shader::Op::kTex) in.op = gpu::shader::Op::kLodq;
        P::Shader* hg = okb ? b->pipe_shader_create(b, mg) : nullptr;
        P::Shader* hl = okb ? b->pipe_shader_create(b, ml) : nullptr;
        P::State sg = st, sl = st;
        sg.fs = hg, sl.fs = hl;
        sg.tex[1][0].samp.min = sg.tex[1][0].samp.mag = abi::PipeFilter::kLinear;
        sg.tex[1][0].samp.wrap[0] = abi::PipeWrap::kClampToBorder;
        const bool okg = hg && b->pipe_draw_supported(b, sg, dr) && b->pipe_draw(b, sg, dr);
        (void)fence_wait(d, fence_emit(d));
        const uint32_t g0 = s.st3[0x1448 + kStageFp * 8], gs = s.st3[0x1444 + kStageFp * 8];
        const uint64_t at = d.accel->txc.vram + uint64_t{g0 >> 9} * 32;
        const uint32_t tw0 = s.v32(at + 0x10000), tw1 = s.v32(at + 0x10004), tic1 = s.v32(at + 4);
        sl.tex[1][0].samp.mip = abi::PipeMipFilter::kLinear, sl.tex[1][0].tex.levels = 3;
        sl.tex[1][0].tex.mem.size = (64 * 64 + 32 * 32 + 16 * 16) * 4;
        const bool okl = hl && b->pipe_draw_supported(b, sl, dr) && b->pipe_draw(b, sl, dr);
        CHECK(okb && okg && okl && (g0 >> 1 & 0xff) == 1 && (gs >> 4 & 0xff) == 1 && (gs >> 12) == (g0 >> 9) &&
                  (tw1 & 0xff) == 0x51 && (tw0 & 7) == 3 && tic1 == lo(kVmBase + d.scanout_vram + kTx) && s.bad == 0,
              "gather on unit 1 with a nearest TSC (%08x %08x, TIC %08x), LOD query draw %d, %s", tw0, tw1, tic1, okl, s.why);
        b->pipe_shader_destroy(b, hg);
        b->pipe_shader_destroy(b, hl);
    }
    // Pipe sampler units from 16 up take a free hardware binding (G80: 16 TIC / TSC per stage)
    {
        gpu::Vec<uint8_t> blob;
        gpu::shader::Module mu;
        const bool okb = gpu::shader::serialize(prg->fs, blob) && gpu::shader::deserialize(blob.data(), blob.size(), mu);
        for (auto& sp : mu.samplers) sp.unit = static_cast<uint8_t>(sp.unit + 20);
        for (auto& in : mu.code)
            if (gpu::shader::op_info(in.op).cls == gpu::shader::OpClass::kTex) in.unit = static_cast<uint8_t>(in.unit + 20);
        P::Shader* hu = okb ? b->pipe_shader_create(b, mu) : nullptr;
        P::State su = st;
        su.fs = hu;
        su.tex[1][20] = st.tex[1][0];
        su.tex[1][0] = {};
        const bool oku = hu && b->pipe_draw_supported(b, su, dr) && b->pipe_draw(b, su, dr);
        (void)fence_wait(d, fence_emit(d));
        const uint32_t g0 = s.st3[0x1448 + kStageFp * 8];
        const uint64_t at = d.accel->txc.vram + uint64_t{g0 >> 9} * 32;
        CHECK(okb && oku && (g0 >> 1 & 0xff) == 0 && (g0 & 1) && s.v32(at + 4) == lo(kVmBase + d.scanout_vram + kTx) &&
                  s.bad == 0,
              "pipe sampler unit 20 on hardware unit %u, TIC %08x, %s %s", g0 >> 1 & 0xff, s.v32(at + 4),
              b->pipe_reason ? b->pipe_reason : "", s.why);
        if (hu) b->pipe_shader_destroy(b, hu);
    }
    // Buffer textures sample a pitch ONE_D_BUFFER TIC over the buffer in place, with no copy and no 1D width limit.
    {
        P::State sb = st;
        P::Texture& bt = sb.tex[1][0].tex;
        bt = {};
        bt.fmt = abi::PipeFmt::kB8G8R8A8Unorm, bt.target = abi::PipeTexTarget::kBuffer, bt.width = 4096;
        bt.height = bt.depth = bt.levels = bt.layers = 1, bt.mem = {kTx + 16, 4096 * 4};
        const size_t mipsb = d.accel->mips.size();
        const bool okb = b->pipe_draw_supported(b, sb, dr) && b->pipe_draw(b, sb, dr);
        (void)fence_wait(d, fence_emit(d));
        const uint32_t i = s.st3[0x1448 + kStageFp * 8] >> 9;
        const uint64_t at = d.accel->txc.vram + uint64_t{i} * 32;
        P::State sl = sb;
        sl.tex[1][0].tex.width = 8192 + 1, sl.tex[1][0].tex.mem.size = (8192 + 1) * 4;
        CHECK(okb && d.accel->mips.size() == mipsb && s.bad == 0 && s.v32(at + 4) == lo(kVmBase + d.scanout_vram + kTx + 16) &&
                  (s.v32(at + 8) & 0x8007c000u) == 0x58000u && s.v32(at + 12) == 0 && s.v32(at + 16) == 4096 &&
                  s.v32(at + 20) == 0 && b->pipe_draw_supported(b, sl, dr),
              "buffer texture ONE_D_BUFFER TIC: %08x %08x %08x %s", s.v32(at + 8), s.v32(at + 16), s.v32(at + 20), s.why);
    }
    // Cube maps sample a CUBEMAP TIC (depth field 1 cube) of a block-linear copy holding each face's mip chain
    // one layer stride apart; rectangles sample TWO_D_NO_MIPMAP without normalised coordinates.
    {
        P::State sc = st, sr = st, sp = st;
        P::Texture& ct = sc.tex[1][0].tex;
        ct.target = abi::PipeTexTarget::kCube, ct.width = ct.height = 16, ct.depth = 6, ct.levels = 2;
        sc.tex[1][0].samp.mip = abi::PipeMipFilter::kNearest;
        std::vector<uint32_t> faces;
        for (uint32_t l = 0; l < 2; ++l)
            for (uint32_t f = 0; f < 6; ++f)
                for (uint32_t i = 0; i < (16u >> l) * (16u >> l); ++i) faces.push_back(0xff000000u | f << 16 | l << 8 | (i & 0xff));
        ct.mem = {kTx, static_cast<uint64_t>(faces.size() * 4)};
        bool okw = b->pipe_write(b, kTx, faces.data(), static_cast<uint32_t>(faces.size() * 4));
        const size_t mipsc = d.accel->mips.size();
        const bool okcube = okw && b->pipe_draw_supported(b, sc, dr) && b->pipe_draw(b, sc, dr);
        const std::vector<uint32_t> tc = tic_of();
        const TexMip* mc = d.accel->mips.size() == mipsc + 1 ? &d.accel->mips[mipsc] : nullptr;
        // Level 0 is 64 x 16 bytes, level 1 64 x 8: a 1536-byte chain per face
        bool copied = mc && mc->layers == 6 && mc->layer_stride == 1536 && mc->mem.size >= 6 * 1536;
        for (uint32_t f = 0; f < 6 && copied; ++f)
            for (uint32_t l = 0; l < 2; ++l) {
                const uint32_t lw = 16u >> l, x = lw - 1, y = lw / 2;
                const uint64_t va = tex_mip_va(*mc) + f * mc->layer_stride + (l ? 1024u : 0u) + Sim::blk_px(x, y, lw);
                copied &= s.v32(s.translate(s.inst(), va, Sim::kAnyBlock)) == (0xff000000u | f << 16 | l << 8 | ((y * lw + x) & 0xff));
            }
        CHECK(okcube && copied && (tc[1] & 0x7c000) == 0xc000 && (tc[1] & 0x80000000u) &&
                  tc[2] == (1u << 28 | 1u << 16 | 16) && s.bad == 0,
              "cube TIC and face copies: %08x %08x copied %d, %s", tc[1], tc[2], copied, s.why);
        // Seamless cube filtering (pre-NVA0 has none): the program reads the footprint on a free unit bound to the
        // faces as a TWO_D_ARRAY of the same copy, while its parameters in c[] say seamless (not with cube_faces)
        {
            static const char fv[] = "#version 130\nin vec4 pos; void main() { gl_Position = pos; }\n";
            static const char ff[] = "#version 130\nuniform samplerCube t; out vec4 o;\n"
                                     "void main() { o = texture(t, vec3(1.0, gl_FragCoord.xy / 64.0 - 0.5)); }\n";
            G::Options go;
            go.max_version = 130;
            auto* a = gpu::make<G::Shader>();
            auto* f = gpu::make<G::Shader>();
            auto* pp = gpu::make<G::Program>();
            const bool okc = G::compile(gpu::shader::Stage::kVertex, fv, sizeof(fv) - 1, go, *a) &&
                             G::compile(gpu::shader::Stage::kFragment, ff, sizeof(ff) - 1, go, *f) && G::link(*a, *f, nullptr, 0, *pp);
            P::Shader* hv = okc ? b->pipe_shader_create(b, pp->vs) : nullptr;
            P::Shader* hf = okc ? b->pipe_shader_create(b, pp->fs) : nullptr;
            const Prog* pf = hf ? reinterpret_cast<const Prog*>(hf) : nullptr;
            bool okd[2] = {}, arr = true;
            uint32_t flag[2] = {9, 9};
            for (int k = 0; k < 2; ++k) {
                P::State ss = sc;
                ss.vs = hv, ss.fs = hf;
                ss.tex[1][0].samp.min = ss.tex[1][0].samp.mag = abi::PipeFilter::kLinear;
                ss.tex[1][0].samp.cube_faces = k == 1;
                const size_t mips0 = d.accel->mips.size();
                okd[k] = hv && hf && b->pipe_draw_supported(b, ss, dr) && b->pipe_draw(b, ss, dr);
                (void)fence_wait(d, fence_emit(d));
                const uint32_t g = s.st3[0x1448 + kStageFp * 8];
                const uint64_t at = d.accel->txc.vram + uint64_t{g >> 9} * 32;
                arr &= d.accel->mips.size() == mips0 && (g >> 1 & 0xff) == 1 && (s.v32(at + 8) & 0x7c000) == 0x14000 &&
                       (s.v32(at + 20) >> 16 & 0xfff) == 6;
                const uint32_t cbw = cb_index(kStageFp, pf ? pf->lodq_cb : 0) << 16;
                flag[k] = s.cb[cbw | 5];
            }
            CHECK(pf && pf->seam_mask == 2 && okd[0] && okd[1] && arr && flag[0] == 0x3f800000u && flag[1] == 0 && s.bad == 0,
                  "seamless cube unit: mask %x draws %d %d array view %d, seamless %08x faces %08x, %s %s", pf ? pf->seam_mask : 0,
                  okd[0], okd[1], arr, flag[0], flag[1], b->pipe_reason ? b->pipe_reason : "", s.why);
            for (P::Shader* h : {hv, hf})
                if (h) b->pipe_shader_destroy(b, h);
            gpu::destroy(a), gpu::destroy(f), gpu::destroy(pp);
        }
        // Rectangles: a copied one (unaligned pitch) is TWO_D_NO_MIPMAP, the pitch TIC unnormalised as well
        sr.tex[1][0].tex.target = abi::PipeTexTarget::kRect, sr.tex[1][0].tex.width = 40;
        sp.tex[1][0].tex.target = abi::PipeTexTarget::kRect;
        const bool okr = b->pipe_draw_supported(b, sr, dr) && b->pipe_draw(b, sr, dr);
        const std::vector<uint32_t> tr = tic_of();
        const bool okp = b->pipe_draw_supported(b, sp, dr) && b->pipe_draw(b, sp, dr);
        const std::vector<uint32_t> tp = tic_of();
        CHECK(okr && okp && (tr[1] & 0x7c000) == 0x1c000 && !(tr[1] & 0x80000000u) && (tr[2] >> 28) == 0 &&
                  (tp[1] & 0x3c000) == 0x1c000 && (tp[1] & 0x40000) && !(tp[1] & 0x80000000u) && s.bad == 0,
              "rectangle TICs: copy %08x %08x pitch %08x ok %d %d bad %u, %s", tr[1], tr[2], tp[1], okr, okp, s.bad, s.why);
    }
    // 16-byte texels: pitch copies move them as 4-byte texels, native 3D uploads as RGBA32_FLOAT into the
    // BLOCKLINEAR_128 window (RGBA32_FLOAT traps in BLOCKLINEAR on the G86); scaled blits of them draw
    {
        constexpr uint32_t kS = 31u << 20, kD = 32u << 20, kT = 33u << 20;
        for (uint32_t i = 0; i < 64; ++i) s.w32v(kS + i * 4, 0x3f800000u + i), s.w32v(kD + i * 4, 0);
        P::Surface ss, ds;
        ss.fmt = ds.fmt = abi::PipeFmt::kR32G32B32A32Float;
        ss.width = ds.width = 4, ss.height = ds.height = 2, ss.pitch = ds.pitch = 64;
        ss.mem = {kS, 128}, ds.mem = {kD, 128};
        const uint32_t bad = s.bad;
        bool okw = b->pipe_blit(b, ds, {1, 1, 2, 1}, ss, {2, 0, 2, 1}, abi::PipeFilter::kNearest, false, false);
        b->hw_wait_idle(b);
        // a scaled one draws into the linear RGBA32_FLOAT (0xc0) target (blit_3d)
        const uint32_t sdraws = s.draws;
        okw &= b->pipe_blit(b, ds, {0, 0, 4, 1}, ss, {0, 0, 2, 1}, abi::PipeFilter::kNearest, false, false);
        b->hw_wait_idle(b);
        okw &= s.draws == sdraws + 1 && s.st3[0x208] == 0xc0 && s.rt_linear(0);
        // destination texel (1,1) = source texel (2,0): words 8..11 to words 16 + 4..
        const bool cp = s.v32(kD + 64 + 16) == 0x3f800008u && s.v32(kD + 64 + 44) == 0x3f80000fu && s.v32(kD + 64 + 12) == 0 &&
                        s.v32(kD + 64 + 48) == 0;
        P::Texture t;
        t.fmt = abi::PipeFmt::kR32G32B32A32Float, t.target = abi::PipeTexTarget::k3D;
        t.width = 4, t.height = 4, t.depth = 2, t.levels = 1;
        const uint64_t size = b->pipe_tex_size ? b->pipe_tex_size(b, t) : 0;
        t.mem = {kT, size}, t.driver_layout = true;
        for (uint32_t i = 0; i < 64; ++i) s.w32v(kT + i * 4, 0);
        const uint32_t px[8] = {1, 2, 3, 4, 5, 6, 7, 8};
        const uint32_t wb = s.wide_blits;
        okw &= size && b->pipe_tex_write(b, t, 0, 1, 1, 2, 2, 1, px);
        b->hw_wait_idle(b);
        okw &= s.wide_blits == wb + 1; // RGBA32_FLOAT into the BLOCKLINEAR_128 window
        // the Sim's block-linear rows of slice 1 (one 256-byte level size in): 64 bytes, texel (1,2) at 2*64+16
        const bool wr = s.v32(kT + 256 + 2 * 64 + 16) == 1 && s.v32(kT + 256 + 2 * 64 + 44) == 8 && s.v32(kT + 256 + 2 * 64 + 12) == 0;
        CHECK(okw && cp && wr && s.bad == bad, "16-byte texel blit and native 3D write as 4-byte texels: %08x %08x %08x, %s",
              s.v32(kD + 64 + 16), s.v32(kD + 64 + 44), s.v32(kT + 256 + 2 * 64 + 16), s.why);
    }
    // Format conversions the 2D engine lacks draw the source as a texture (Mesa nv50_blit_3d): BGRA8 into a
    // half float slice of a native 3D texture, mirrored
    {
        constexpr uint32_t kS = 34u << 20, kT = 35u << 20;
        P::Surface ss, ds;
        ss.fmt = abi::PipeFmt::kB8G8R8A8Unorm, ss.width = 16, ss.height = 4, ss.pitch = 64, ss.mem = {kS, 256};
        P::Texture t;
        t.fmt = abi::PipeFmt::kR16G16B16A16Float, t.target = abi::PipeTexTarget::k3D;
        t.width = 8, t.height = 4, t.depth = 2, t.levels = 1;
        const uint64_t size = b->pipe_tex_size ? b->pipe_tex_size(b, t) : 0;
        ds.fmt = t.fmt, ds.width = 8, ds.height = 4, ds.pitch = 0, ds.mem = {kT, size}, ds.target = abi::PipeTexTarget::k3D;
        ds.tex_width = 8, ds.tex_height = 4, ds.depth = 2, ds.levels = 1, ds.layer = 1;
        const uint32_t bad = s.bad, n = s.draws;
        const bool okb = size && b->pipe_blit(b, ds, {1, 0, 4, 4}, ss, {8, 0, 8, 4}, abi::PipeFilter::kLinear, true, false);
        b->hw_wait_idle(b);
        const uint64_t va = uint64_t{s.st3[0x200]} << 32 | s.st3[0x204];
        CHECK(okb && s.draws == n + 1 && s.st3[0x208] == 0xca && !s.rt_linear(0) && va >= kVmColorBase + d.scanout_vram + kT &&
                  va < kVmColorBase + d.scanout_vram + kT + size && s.st3[0xe04] == (5u << 16 | 1) && s.st3[0xa00] == 0x40000000u && s.bad == bad,
              "BGRA8 to RGBA16F 3D slice blit draws: ok %d draws %u RT %02x va %llx, %s", okb, s.draws - n, s.st3[0x208],
              (unsigned long long)va, s.why);
        // 16-byte targets render through the BLOCKLINEAR_128 (0x74) window (the ROP traps in BLOCKLINEAR on G86)
        P::Texture t4 = t;
        t4.fmt = abi::PipeFmt::kR32G32B32A32Float;
        const uint64_t size4 = b->pipe_tex_size(b, t4);
        ds.fmt = t4.fmt, ds.mem = {kT, size4};
        const bool ok4 = b->pipe_blit(b, ds, {0, 0, 4, 4}, ss, {0, 0, 4, 4}, abi::PipeFilter::kNearest, false, false);
        b->hw_wait_idle(b);
        const uint64_t va4 = uint64_t{s.st3[0x200]} << 32 | s.st3[0x204];
        CHECK(ok4 && s.draws == n + 2 && s.st3[0x208] == 0xc0 && va4 == kVmColor128Base + d.scanout_vram + kT + (va - kVmColorBase - d.scanout_vram - kT) * 2 &&
                  s.bad == bad,
              "BGRA8 to RGBA32F 3D slice blit through BLOCKLINEAR_128: ok %d draws %u va %llx, %s", ok4, s.draws - n,
              (unsigned long long)va4, s.why);
    }
    // Depth blits draw through colour views of the depth texels (Mesa nv50_blit_zeta_to_colour_format): Z24S8 as
    // RGBA8 with the depth bytes or the stencil byte masked in; clipped scaled colour blits draw with a scissor
    {
        constexpr uint32_t kS = 36u << 20, kD = 37u << 20;
        P::Surface ss, ds;
        ss.fmt = ds.fmt = abi::PipeFmt::kZ24UnormS8Uint;
        ss.width = ds.width = 16, ss.height = ds.height = 8, ss.pitch = ds.pitch = 64;
        ss.mem = {kS, 512}, ds.mem = {kD, 512};
        const uint32_t bad = s.bad, n = s.draws;
        P::Blit bl;
        bl.dst[0] = 12, bl.dst[1] = 0, bl.dst[2] = 4, bl.dst[3] = 8; // mirrored in x
        bl.src[0] = 0, bl.src[1] = 0, bl.src[2] = 8, bl.src[3] = 8;
        bl.clip = {0, 0, 16, 8}, bl.mask = abi::kPipeBlitDepth;
        auto region = [&](const P::Surface& rd, const P::Surface& rs, const P::Blit& rb) {
            return b->pipe_blit_region && b->pipe_blit_region(b, rd, rs, rb);
        };
        const bool okd = region(ds, ss, bl);
        b->hw_wait_idle(b);
        const uint32_t md = s.st3[0x1a00], rtd = s.st3[0x208], scd = s.st3[0xe04];
        const float kxd = std::bit_cast<float>(s.cb[cb_index(kStageFp, 1) << 16 | 0]);
        bl.mask = abi::kPipeBlitStencil;
        const bool oks = region(ds, ss, bl);
        b->hw_wait_idle(b);
        const uint32_t ms = s.st3[0x1a00];
        CHECK(okd && oks && s.draws == n + 2 && rtd == 0xd5 && s.rt_linear(0) && md == 0x0111 && ms == 0x1000 &&
                  scd == (12u << 16 | 4) && kxd == -1.0f && s.bad == bad,
              "Z24S8 depth and stencil aspect blits draw: ok %d %d draws %u RT %02x masks %04x %04x scissor %08x kx %g, %s",
              okd, oks, s.draws - n, rtd, md, ms, scd, kxd, s.why);
        // within one depth format pipe_blit copies the whole texels
        const bool okf = b->pipe_blit(b, ds, {0, 0, 16, 8}, ss, {0, 0, 16, 8}, abi::PipeFilter::kNearest, false, false);
        b->hw_wait_idle(b);
        CHECK(okf && s.draws == n + 3 && s.st3[0x1a00] == 0x1111 && s.st3[0x208] == 0xd5 && s.bad == bad,
              "Z24S8 to Z24S8 blit draws: ok %d draws %u mask %04x, %s", okf, s.draws - n, s.st3[0x1a00], s.why);
        // 2x scaled colour blit with the clip cutting the destination and the source running out at the left
        P::Surface cs = ss, cd = ds;
        cs.fmt = cd.fmt = abi::PipeFmt::kB8G8R8A8Unorm;
        P::Blit cb;
        cb.dst[0] = -4, cb.dst[1] = 0, cb.dst[2] = 12, cb.dst[3] = 8;
        cb.src[0] = -2, cb.src[1] = 0, cb.src[2] = 6, cb.src[3] = 4;
        cb.clip = {0, 2, 10, 4}, cb.filter = abi::PipeFilter::kLinear;
        const bool okc = region(cd, cs, cb);
        b->hw_wait_idle(b);
        // source x = -2 + (x + 0.5 + 4) / 2 >= 0 from x 0; rows 2..5 of the clip
        CHECK(okc && s.draws == n + 4 && s.st3[0x208] == 0xcf && s.st3[0xe04] == (10u << 16 | 0) &&
                  s.st3[0xe08] == (6u << 16 | 2) && s.bad == bad,
              "clipped scaled colour region blit draws: ok %d draws %u scissor %08x %08x, %s", okc, s.draws - n, s.st3[0xe04],
              s.st3[0xe08], s.why);
        // unscaled colour blits stay on the 2D engine
        P::Blit ub = cb;
        ub.src[2] = 14, ub.src[3] = 8;
        ub.src[0] = 0, ub.dst[0] = 2, ub.dst[2] = 16, ub.dst[3] = 8;
        CHECK(!region(cd, cs, ub) && s.draws == n + 4, "unscaled colour region blit left to pipe_blit");
        // Z32_FLOAT_S8X24 through RG32UI: the depth word in R, the stencil word in G (Mesa R32G32 view)
        P::Surface zs = ss, zd = ds;
        zs.fmt = zd.fmt = abi::PipeFmt::kZ32FloatS8X24Uint, zs.pitch = zd.pitch = 128;
        zs.mem = {kS, 1024}, zd.mem = {kD, 1024};
        bl.mask = abi::kPipeBlitStencil;
        const bool okzs = region(zd, zs, bl);
        b->hw_wait_idle(b);
        const uint32_t mzs = s.st3[0x1a00], rtz = s.st3[0x208];
        bl.mask = abi::kPipeBlitDepth;
        const bool okzd = region(zd, zs, bl);
        b->hw_wait_idle(b);
        const uint32_t mzd = s.st3[0x1a00];
        const bool okzf = b->pipe_blit(b, zd, {0, 0, 16, 8}, zs, {0, 0, 16, 8}, abi::PipeFilter::kNearest, false, false);
        b->hw_wait_idle(b);
        CHECK(okzs && okzd && okzf && s.draws == n + 7 && rtz == 0xcd && mzs == 0x0010 && mzd == 0x0001 &&
                  s.st3[0x1a00] == 0x1111 && s.bad == bad,
              "Z32F_S8X24 aspect and texel blits draw: ok %d %d %d draws %u RT %02x masks %04x %04x %04x, %s", okzs, okzd,
              okzf, s.draws - n, rtz, mzs, mzd, s.st3[0x1a00], s.why);
        // between depth formats (copyteximage): the depth converts, sampled as depth, packed into the colour view
        P::Blit cv;
        cv.dst[2] = cv.src[2] = 16, cv.dst[3] = cv.src[3] = 8, cv.clip = {0, 0, 16, 8}, cv.mask = abi::kPipeBlitDepth;
        P::Surface zf = ds, z16 = ds, zfs = zd;
        zf.fmt = abi::PipeFmt::kZ32Float, z16.fmt = abi::PipeFmt::kZ16Unorm, z16.pitch = 64, z16.mem = {kD + 0x1000, 512};
        const bool okc32 = region(zf, ss, cv);
        b->hw_wait_idle(b);
        const uint32_t rt32 = s.st3[0x208], m32 = s.st3[0x1a00], tic32 = s.v32(d.accel->txc.vram + uint64_t{s.st3[0x1448 + kStageFp * 8] >> 9} * 32);
        const bool okc16 = region(z16, ss, cv);
        b->hw_wait_idle(b);
        const uint32_t rt16 = s.st3[0x208];
        cv.mask = abi::kPipeBlitDepth | abi::kPipeBlitStencil;
        const bool okcs = region(zfs, ss, cv);
        b->hw_wait_idle(b);
        const uint32_t rts = s.st3[0x208], ms2 = s.st3[0x1a00];
        cv.mask = abi::kPipeBlitStencil; // Z32F has no stencil
        const bool okcn = region(zf, ss, cv);
        CHECK(okc32 && okc16 && okcs && !okcn && s.draws == n + 10 && rt32 == 0xd5 && m32 == 0x1111 && (tic32 & 0x3f) == 0x2b &&
                  rt16 != 0 && rts == 0xcd && ms2 == 0x0011 && s.bad == bad,
              "depth format conversion blits draw: ok %d %d %d %d draws %u RT %02x %02x %02x masks %04x %04x TIC %08x, %s",
              okc32, okc16, okcs, okcn, s.draws - n, rt32, rt16, rts, m32, ms2, tic32, s.why);
        // scaled linear depth blits (mipmap levels): the depth sampled in its format with a linear filter, packed into
        // the colour view; stencil has no filter
        for (const abi::PipeFmt zf2 : {abi::PipeFmt::kZ24UnormS8Uint, abi::PipeFmt::kZ32FloatS8X24Uint}) {
            const bool z24 = zf2 == abi::PipeFmt::kZ24UnormS8Uint;
            P::Surface lz = z24 ? ss : zs, lh = z24 ? ds : zd;
            P::Blit lb;
            lb.dst[2] = 8, lb.dst[3] = 4, lb.src[2] = 16, lb.src[3] = 8, lb.clip = {0, 0, 8, 4};
            lb.filter = abi::PipeFilter::kLinear, lb.mask = abi::kPipeBlitDepth;
            const uint32_t nl = s.draws, badl = s.bad, fp = kStageFp << 8;
            const bool okl = region(lh, lz, lb);
            b->hw_wait_idle(b);
            auto tsc = [&](uint32_t u) {
                return s.gr_tsc.count(fp | u) ? s.v32(d.accel->txc.vram + 0x10000 + uint64_t{s.gr_tsc[fp | u] >> 12} * 32 + 4) : 0;
            };
            const uint32_t tsc1 = tsc(0), stsc1 = tsc(1);
            lb.mask = abi::kPipeBlitDepth | abi::kPipeBlitStencil;
            const bool oks = !region(lh, lz, lb);
            CHECK(okl && s.draws == nl + 1 && (tsc1 & 3) == 2 && (stsc1 & 3) == 1 && oks && s.bad == badl,
                  "scaled linear depth blit of format %u draws: ok %d draws %u TSC1 depth %08x stencil %08x, stencil refused %d, %s",
                  static_cast<unsigned>(zf2), okl, s.draws - nl, tsc1, stsc1, oks, s.why);
        }
    }
    // sRGB textures: TIC SRGB_CONVERSION, the sRGB-encoded border colour in TSC 2 31:24 and 3 27:12 (Mesa
    // nv50_sampler_state_create), sRGB BC blocks as their BC format
    {
        CHECK(caps.features & abi::kPipeFeatSrgb, "caps: sRGB formats %08x", caps.features);
        P::State sr = st, sb = st;
        sr.tex[1][0].tex.fmt = abi::PipeFmt::kR8G8B8A8Srgb;
        sr.tex[1][0].samp.border[0] = 1.0f, sr.tex[1][0].samp.border[1] = 0.5f, sr.tex[1][0].samp.border[2] = 0.0f;
        sb.tex[1][0].tex.fmt = abi::PipeFmt::kBc1Srgb;
        const uint32_t bad = s.bad;
        auto ts_of = [&]() {
            (void)fence_wait(d, fence_emit(d));
            const uint32_t i = s.st3[0x1448 + kStageFp * 8] >> 9;
            const uint64_t at = d.accel->txc.vram + uint64_t{i} * 32;
            return std::vector<uint32_t>{s.v32(at), s.v32(at + 8), s.v32(at + 0x10000 + 8), s.v32(at + 0x10000 + 12)};
        };
        const bool okr = b->pipe_draw_supported(b, sr, dr) && b->pipe_draw(b, sr, dr);
        const std::vector<uint32_t> tr = ts_of();
        const bool okb = b->pipe_draw_supported(b, sb, dr) && b->pipe_draw(b, sb, dr);
        const std::vector<uint32_t> tb = ts_of();
        CHECK(okr && okb && s.bad == bad && (tr[1] & 0x400) && (tr[2] >> 24) == 0xff && tr[3] == (0xbcu << 12) &&
                  (tb[0] & 0x3f) == 0x24 && (tb[1] & 0x400),
              "sRGB textures: TIC %08x %08x TSC %08x %08x, BC1 %08x %08x, %s", tr[0], tr[1], tr[2], tr[3], tb[0], tb[1], s.why);
    }
    // Within one sRGB format unfiltered blits copy raw texels on the 2D engine as the linear format
    {
        constexpr uint32_t kS = 38u << 20, kD = 39u << 20;
        P::Surface ss, ds;
        ss.fmt = ds.fmt = abi::PipeFmt::kB8G8R8A8Srgb;
        ss.width = ds.width = 16, ss.height = ds.height = 4, ss.pitch = ds.pitch = 64, ss.mem = {kS, 256}, ds.mem = {kD, 256};
        s.w32v(kS + 64 + 8, 0x80402010u), s.w32v(kD + 64 + 8, 0);
        const uint32_t bad = s.bad, n = s.draws, bl = s.blits;
        const bool ok = b->pipe_blit(b, ds, {0, 0, 16, 4}, ss, {0, 0, 16, 4}, abi::PipeFilter::kLinear, false, false);
        b->hw_wait_idle(b);
        CHECK(ok && s.blits > bl && s.draws == n && s.v32(kD + 64 + 8) == 0x80402010u && s.bad == bad,
              "BGRA8_SRGB to BGRA8_SRGB blit copies raw: ok %d blits %u draws %u texel %08x, %s", ok, s.blits - bl, s.draws - n,
              s.v32(kD + 64 + 8), s.why);
        // filtered ones draw: the TIC decodes the source, the sRGB target encodes
        const bool okf = b->pipe_blit(b, ds, {0, 0, 8, 2}, ss, {0, 0, 16, 4}, abi::PipeFilter::kLinear, false, false);
        b->hw_wait_idle(b);
        const uint32_t i = s.st3[0x1448 + kStageFp * 8] >> 9;
        const uint32_t tic2 = s.v32(d.accel->txc.vram + uint64_t{i} * 32 + 8);
        CHECK(okf && s.draws == n + 1 && s.st3[0x208] == 0xd0 && (tic2 & 0x400) && s.bad == bad,
              "scaled linear BGRA8_SRGB blit draws: ok %d draws %u RT %02x TIC2 %08x, %s", okf, s.draws - n, s.st3[0x208], tic2, s.why);
    }
    // Between sRGB and linear formats blits draw: the 2D engine neither decodes nor encodes sRGB
    {
        constexpr uint32_t kS = 38u << 20, kD = 39u << 20;
        P::Surface ss, ds;
        ss.fmt = abi::PipeFmt::kB8G8R8A8Unorm, ds.fmt = abi::PipeFmt::kB8G8R8A8Srgb;
        ss.width = ds.width = 16, ss.height = ds.height = 4, ss.pitch = ds.pitch = 64, ss.mem = {kS, 256}, ds.mem = {kD, 256};
        const uint32_t bad = s.bad, n = s.draws, bl = s.blits;
        const bool ok = b->pipe_blit(b, ds, {0, 0, 16, 4}, ss, {0, 0, 16, 4}, abi::PipeFilter::kNearest, false, false);
        b->hw_wait_idle(b);
        CHECK(ok && s.blits == bl && s.draws > n && s.bad == bad, "BGRA8 to BGRA8_SRGB blit draws: ok %d blits %u draws %u, %s",
              ok, s.blits - bl, s.draws - n, s.why);
    }
    // Packed float textures sample natively (Mesa nv50_formats.c BF10GF11RF11, E5B9G9R9_SHAREDEXP, FLOAT types)
    {
        P::State sp = st, se = st;
        sp.tex[1][0].tex.fmt = abi::PipeFmt::kR11G11B10Float, se.tex[1][0].tex.fmt = abi::PipeFmt::kR9G9B9E5Float;
        const uint32_t bad = s.bad;
        const bool okp = b->pipe_draw_supported(b, sp, dr) && b->pipe_draw(b, sp, dr);
        const std::vector<uint32_t> tp = tic_of();
        const bool oke = b->pipe_draw_supported(b, se, dr) && b->pipe_draw(b, se, dr);
        const std::vector<uint32_t> te = tic_of();
        CHECK(okp && oke && s.bad == bad && (tp[0] & 0x3ffff) == (0x21u | 7u << 6 | 7u << 9 | 7u << 12 | 7u << 15) &&
                  (tp[0] >> 18) == (2u | 3u << 3 | 4u << 6 | 7u << 9) && (te[0] & 0x3f) == 0x20,
              "packed float textures: TIC %08x %08x, %s", tp[0], te[0], s.why);
    }

    // Array textures sample ONE_D_ARRAY / TWO_D_ARRAY TICs (depth field = layers of the view) of a block-linear copy
    // holding each layer's mip chain one layer stride apart; a view starts at its first layer.
    {
        P::State sa = st, s1a = st, sza = st, sbig = st;
        P::Texture& at = sa.tex[1][0].tex;
        at.target = abi::PipeTexTarget::k2DArray, at.width = at.height = 16, at.depth = 3, at.levels = 2;
        at.first_layer = 1, at.layers = 2;
        sa.tex[1][0].samp.mip = abi::PipeMipFilter::kNearest;
        std::vector<uint32_t> img;
        for (uint32_t l = 0; l < 2; ++l)
            for (uint32_t f = 0; f < 3; ++f)
                for (uint32_t i = 0; i < (16u >> l) * (16u >> l); ++i) img.push_back(0xfe000000u | f << 16 | l << 8 | (i & 0xff));
        at.mem = {kTx, static_cast<uint64_t>(img.size() * 4)};
        const bool okw = b->pipe_write(b, kTx, img.data(), static_cast<uint32_t>(img.size() * 4));
        const size_t mipsa = d.accel->mips.size();
        const bool oka = okw && b->pipe_draw_supported(b, sa, dr) && b->pipe_draw(b, sa, dr);
        const std::vector<uint32_t> ta = tic_of();
        const TexMip* ma = d.accel->mips.size() == mipsa + 1 ? &d.accel->mips[mipsa] : nullptr;
        bool copied = ma && ma->layers == 2 && ma->layer_stride == 1536 && ma->mem.size >= 2 * 1536;
        for (uint32_t f = 0; f < 2 && copied; ++f)
            for (uint32_t l = 0; l < 2; ++l) {
                const uint32_t lw = 16u >> l, x = lw - 1, y = lw / 2;
                const uint64_t va = tex_mip_va(*ma) + f * ma->layer_stride + (l ? 1024u : 0u) + Sim::blk_px(x, y, lw);
                copied &= s.v32(s.translate(s.inst(), va, Sim::kAnyBlock)) ==
                          (0xfe000000u | (f + 1) << 16 | l << 8 | ((y * lw + x) & 0xff));
            }
        CHECK(oka && copied && (ta[1] & 0x7c000) == 0x14000 && (ta[1] & 0x80000000u) &&
                  ta[2] == (1u << 28 | 2u << 16 | 16) && s.bad == 0,
              "2D array TIC and layer copies: %08x %08x copied %d, %s", ta[1], ta[2], copied, s.why);
        // 1D array: four layers of one row; shadow 2D array: a depth copy in zeta-kind pages
        P::Texture& a1 = s1a.tex[1][0].tex;
        a1.target = abi::PipeTexTarget::k1DArray, a1.width = 16, a1.height = 1, a1.depth = 4, a1.levels = 1;
        a1.mem = {kTx, 16 * 4 * 4};
        P::Texture& az = sza.tex[1][0].tex;
        az.target = abi::PipeTexTarget::k2DArray, az.fmt = abi::PipeFmt::kZ24UnormS8Uint, az.width = az.height = 16;
        az.depth = 3, az.levels = 1, az.mem = {kTx, 16 * 16 * 4 * 3};
        sza.tex[1][0].samp.compare = static_cast<uint32_t>(abi::PipeCompare::kLessEqual);
        const size_t mips1a = d.accel->mips.size();
        const bool ok1a = b->pipe_draw_supported(b, s1a, dr) && b->pipe_draw(b, s1a, dr);
        const std::vector<uint32_t> t1a = tic_of();
        const bool okza = b->pipe_draw_supported(b, sza, dr) && b->pipe_draw(b, sza, dr);
        const std::vector<uint32_t> tza = tic_of();
        // TIC 5 DEPTH beyond the 512 layers nv50_screen reports runs in software
        P::Texture& ab = sbig.tex[1][0].tex;
        ab.target = abi::PipeTexTarget::k2DArray, ab.width = ab.height = 4, ab.depth = 513, ab.levels = 1;
        ab.mem = {kTx, 4 * 4 * 4 * 513};
        CHECK(ok1a && okza && d.accel->mips.size() == mips1a + 2 && d.accel->mips[mips1a].layers == 4 &&
                  (t1a[1] & 0x7c000) == 0x10000 && t1a[2] == (4u << 16 | 1) && (tza[1] & 0x7c000) == 0x14000 &&
                  tza[2] == (3u << 16 | 16) && (tza[1] & 0xff) == (kVmZetaBase >> 32) && d.accel->mips[mips1a + 1].zeta == kZetaFmtZ24S8 &&
                  !b->pipe_draw_supported(b, sbig, dr) && s.bad == 0,
              "1D array and shadow 2D array TICs: %08x %08x / %08x %08x, %s", t1a[1], t1a[2], tza[1], tza[2], s.why);
        // Z32_FLOAT_S8X24 shadow texture: its copy in ZF32_X24S8 pages, written by M2MF (the 2D engine traps there)
        {
            P::State s8 = sza;
            P::Texture& t8 = s8.tex[1][0].tex;
            t8.target = abi::PipeTexTarget::k2D, t8.fmt = abi::PipeFmt::kZ32FloatS8X24Uint, t8.depth = 1;
            t8.mem = {kTx, 16 * 16 * 8};
            std::vector<uint32_t> zi(16 * 16 * 2);
            for (uint32_t i = 0; i < zi.size(); ++i) zi[i] = 0x3f000000u + i;
            const bool okw8 = b->pipe_write(b, kTx, zi.data(), static_cast<uint32_t>(zi.size() * 4));
            const size_t mips8 = d.accel->mips.size();
            const uint32_t m2 = s.m2mf;
            const bool ok8 = okw8 && b->pipe_draw_supported(b, s8, dr) && b->pipe_draw(b, s8, dr);
            const std::vector<uint32_t> t8w = tic_of();
            const TexMip* m8 = d.accel->mips.size() == mips8 + 1 ? &d.accel->mips[mips8] : nullptr;
            bool c8 = m8 && m8->zeta == kZetaFmtZ32S8 && s.m2mf > m2;
            for (uint32_t i = 0; c8 && i < zi.size(); i += 37)
                c8 &= s.v32(s.translate(s.inst(), tex_mip_va(*m8) + Sim::blk_px(i % 32, i / 32, 32), kKindZ32S8)) == zi[i];
            CHECK(ok8 && c8 && (t8w[0] & 0x3f) == 0x30 && (t8w[1] & 0xff) == (kVmZ32S8Base >> 32) && s.bad == 0,
                  "Z32_FLOAT_S8X24 shadow texture copy: ok %d copied %d tic %08x %08x, %s", ok8, c8, t8w[0], t8w[1], s.why);
        }
        // The refusal names its reason for gpu-srv's software stand-in report
        const bool big_ok = b->pipe_draw_supported(b, sbig, dr);
        const bool why_big = b->pipe_reason && !std::strcmp(b->pipe_reason, "array texture view layers") &&
                             b->pipe_reason_val == 513;
        P::State sca = st;
        sca.tex[1][0].tex.target = abi::PipeTexTarget::kCubeArray, sca.tex[1][0].tex.depth = 6;
        const bool ca_ok = b->pipe_draw_supported(b, sca, dr);
        const bool why_ca = b->pipe_reason && !std::strcmp(b->pipe_reason, "texture target") &&
                            b->pipe_reason_val == static_cast<uint32_t>(abi::PipeTexTarget::kCubeArray);
        CHECK(!big_ok && why_big && !ca_ok && why_ca, "refusal reasons: %s %u", b->pipe_reason ? b->pipe_reason : "-",
              b->pipe_reason_val);
    }

    // Depth-only pass with the null fragment program.
    st.fs = nullptr, st.ncolor = 0;
    b->hw_flush(b); // earlier queued draws are counted at their flush
    const uint32_t fdraws = s.draws;
    ok = b->pipe_draw(b, st, dr);
    b->hw_flush(b);
    CHECK(ok && s.draws == fdraws + 1 && s.bad == 0, "depth-only pipe draw: %u draws, %s", s.draws - fdraws, s.why);

    // A destroyed program's code range may be reused: the next draw re-emits the start addresses.
    b->pipe_shader_destroy(b, hvs);
    hvs = b->pipe_shader_create(b, prg->vs);
    st.vs = hvs, st.fs = hfs, st.ncolor = 1;
    s.st3[0x140c] = 0xdeadbeef;
    ok = hvs && b->pipe_draw(b, st, dr);
    b->hw_wait_idle(b);
    CHECK(ok && s.st3[0x140c] != 0xdeadbeef && s.bad == 0, "program start re-emitted after recreate");

    // Two-sided colours: back colours linked ahead of the front block at BFC0, relinked when the flag drops.
    static const char vtwo[] = "attribute vec4 pos;\n"
                               "void main() { gl_Position = pos; gl_FrontColor = vec4(1.0); gl_BackColor = vec4(0.5); gl_TexCoord[0] = pos; }\n";
    static const char ftwo[] = "void main() { gl_FragColor = gl_Color * gl_TexCoord[0]; }\n";
    auto* v2 = gpu::make<G::Shader>();
    auto* f2 = gpu::make<G::Shader>();
    auto* p2 = gpu::make<G::Program>();
    ok = G::compile(gpu::shader::Stage::kVertex, vtwo, sizeof(vtwo) - 1, {}, *v2) &&
         G::compile(gpu::shader::Stage::kFragment, ftwo, sizeof(ftwo) - 1, {}, *f2) && G::link(*v2, *f2, nullptr, 0, *p2);
    P::Shader* h2v = ok ? b->pipe_shader_create(b, p2->vs) : nullptr;
    P::Shader* h2f = ok ? b->pipe_shader_create(b, p2->fs) : nullptr;
    P::State s2 = st;
    s2.vs = h2v, s2.fs = h2f, s2.rs.flags |= abi::kPipeRsTwoSide;
    ok = h2v && h2f && b->pipe_draw_supported(b, s2, dr) && b->pipe_draw(b, s2, dr);
    b->hw_wait_idle(b);
    auto map_at = [&](uint32_t i) { return s.st3[0x16bc + i / 4 * 4] >> (i % 4 * 8) & 0xffu; };
    const uint32_t sem2 = s.st3[0x1904], ffc = sem2 & 0xff, bfc = sem2 >> 8 & 0xff, nr = sem2 >> 16 & 0xff;
    const bool two_ok = s.st3[0x1688] == 1 && nr == 4 && ffc == bfc + nr && (s.st3[0x1988] >> 8 & 0xff) == ffc &&
                        map_at(bfc) != map_at(ffc) && map_at(bfc) < 0x40 && map_at(ffc) < 0x40;
    // GL_FLAT changes colour interpolation only. Texture coordinates now precede the front colours.
    s2.fs_ir = &p2->fs;
    for (int pass = 0; pass < 2; ++pass) {
        s2.rs.flags |= abi::kPipeRsFlatShade;
        ok = ok && b->pipe_draw_supported(b, s2, dr) && b->pipe_draw(b, s2, dr);
        b->hw_wait_idle(b);
        const uint32_t sem = s.st3[0x1904], ctrl = s.st3[0x1988];
        CHECK(ok && (ctrl & 0xff) == 8 && (ctrl >> 16 & 0xff) == 4 && (sem & 0xff) == ffc + 4 &&
                  (sem >> 8 & 0xff) == bfc && (sem >> 16 & 0xff) == 4 && map_at(bfc) != map_at(ffc + 4) &&
                  reinterpret_cast<Prog*>(h2f)->variants.size() == 1 && !s.bad,
              "flat colour with smooth texture coordinates: semantic %08x, interpolants %08x, %s", sem, ctrl, s.why);
        s2.rs.flags &= ~abi::kPipeRsFlatShade;
        ok = ok && b->pipe_draw(b, s2, dr);
        b->hw_wait_idle(b);
        CHECK(ok && s.st3[0x1904] == sem2 && (s.st3[0x1988] >> 16 & 0xff) == 8 && !s.bad, "smooth colour restored");
    }
    s2.rs.flags &= ~abi::kPipeRsTwoSide;
    ok &= b->pipe_draw(b, s2, dr);
    b->hw_wait_idle(b);
    CHECK(ok && two_ok && s.st3[0x1688] == 0 && (s.st3[0x1904] & 0xff) == (s.st3[0x1904] >> 8 & 0xff) && s.bad == 0,
          "two-sided colour linkage: semantic %08x, back map %02x front %02x, %s", sem2, map_at(bfc), map_at(ffc), s.why);
    // A clip vertex writes eight distances; the linkage carries only the enabled ones (SEMANTIC_CLIP, map size)
    {
        static const char vclip[] = "attribute vec4 pos;\nvoid main() { gl_Position = pos; gl_ClipVertex = pos; }\n";
        auto* v3 = gpu::make<G::Shader>();
        auto* p3 = gpu::make<G::Program>();
        bool okc = G::compile(gpu::shader::Stage::kVertex, vclip, sizeof(vclip) - 1, {}, *v3) &&
                   G::link(*v3, *f2, nullptr, 0, *p3);
        P::Shader* h3v = okc ? b->pipe_shader_create(b, p3->vs) : nullptr;
        P::State s3 = s2;
        s3.vs = h3v, s3.rs.clip_mask = 0;
        okc = okc && h3v && b->pipe_draw(b, s3, dr);
        b->hw_wait_idle(b);
        const uint32_t clip_off = s.st3[0x1908], map_off = s.st3[0x16ac];
        s3.rs.clip_mask = 0x3;
        okc = okc && b->pipe_draw(b, s3, dr);
        b->hw_wait_idle(b);
        CHECK(okc && clip_off == 4 && s.st3[0x1908] == (2u << 8 | 4) && s.st3[0x16ac] == map_off + 2 &&
                  s.st3[0x1510] == 0x3 && s.bad == 0,
              "clip vertex linkage: semantic clip %x then %x, map %u then %u, %s", clip_off, s.st3[0x1908], map_off,
              s.st3[0x16ac], s.why);
        if (h3v) b->pipe_shader_destroy(b, h3v);
    }
    // Fixed-function outputs the fragment shader does not read leave the link: 7 varyings and every compat output
    // fit the 64 VP results only without them
    {
        static const char vmany[] =
            "#version 130\nin vec4 pos;\nout vec4 v0, v1, v2, v3, v4, v5, v6;\nout vec4 gl_TexCoord[8];\nout float gl_ClipDistance[8];\n"
            "void main() { gl_Position = pos; v0 = pos; v1 = pos * 2.0; v2 = pos * 3.0; v3 = pos * 4.0; v4 = pos * 5.0;\n"
            "  v5 = pos * 6.0; v6 = pos * 7.0; gl_FrontColor = pos; gl_BackColor = pos.yxzw; gl_FrontSecondaryColor = pos.zyxw;\n"
            "  gl_BackSecondaryColor = pos.wzyx; for (int i = 0; i < 8; ++i) gl_TexCoord[i] = pos + float(i);\n"
            "  gl_FogFragCoord = pos.x; gl_PointSize = pos.y; for (int i = 0; i < 8; ++i) gl_ClipDistance[i] = pos.z - float(i); }\n";
        static const char fmany[] = "#version 130\nin vec4 v0, v1, v2, v3, v4, v5, v6;\nin vec4 gl_TexCoord[8];\n"
                                    "void main() { gl_FragColor = v0 + v1 + v2 + v3 + v4 + v5 + v6 + gl_TexCoord[7] + gl_Color; }\n";
        G::Options go;
        go.max_version = 130, go.max_varying_vec4s = 15;
        auto* v5 = gpu::make<G::Shader>();
        auto* f5 = gpu::make<G::Shader>();
        auto* p5 = gpu::make<G::Program>();
        bool okm = G::compile(gpu::shader::Stage::kVertex, vmany, sizeof(vmany) - 1, go, *v5) &&
                   G::compile(gpu::shader::Stage::kFragment, fmany, sizeof(fmany) - 1, go, *f5) && G::link(*v5, *f5, nullptr, 0, *p5);
        P::Shader* h5v = okm ? b->pipe_shader_create(b, p5->vs) : nullptr;
        P::Shader* h5f = okm ? b->pipe_shader_create(b, p5->fs) : nullptr;
        P::State s5 = s2;
        s5.vs = h5v, s5.fs = h5f, s5.rs.flags |= abi::kPipeRsTwoSide | abi::kPipeRsProgPointSize, s5.rs.clip_mask = 0xff;
        okm = okm && h5v && h5f && b->pipe_draw_supported(b, s5, dr) && b->pipe_draw(b, s5, dr);
        b->hw_wait_idle(b);
        uint32_t high = 0;
        for (uint32_t i = 0; okm && i < s.st3[0x16ac]; ++i) high += map_at(i) >= 0x40;
        // position, 7 varyings, gl_TexCoord[7], front and back colour, 8 clip distances and the point size
        CHECK(okm && high == 0 && s.st3[0x16ac] == 4 + 28 + 4 + 8 + 8 + 1 && s.bad == 0, "many outputs: %u map entries, %u at or above 0x40, %s%s",
              s.st3[0x16ac], high, okm ? "" : (b->pipe_reason ? b->pipe_reason : "build failed "), s.why);
        for (P::Shader* h : {h5v, h5f})
            if (h) b->pipe_shader_destroy(b, h);
    }
    // Smooth points: POINT_SMOOTH_ENABLE with the sprite off (nv50 never has both); sprites again without it
    {
        P::State s4 = s2;
        s4.rs.flags |= abi::kPipeRsPointSprite | abi::kPipeRsPointSmooth;
        bool okp = b->pipe_draw(b, s4, dr);
        b->hw_wait_idle(b);
        const uint32_t smooth_on = s.st3[0x1658], sprite_on = s.st3[0x1520];
        s4.rs.flags &= ~abi::kPipeRsPointSmooth;
        okp = okp && b->pipe_draw(b, s4, dr);
        b->hw_wait_idle(b);
        CHECK(okp && smooth_on == 1 && sprite_on == 0 && s.st3[0x1658] == 0 && s.st3[0x1520] == 1 && s.bad == 0,
              "point smooth: smooth %u sprite %u, then smooth %u sprite %u, %s", smooth_on, sprite_on, s.st3[0x1658],
              s.st3[0x1520], s.why);
    }
    // Logic op: LOGIC_OP_ENABLE and the GL enum on a unorm target
    for (P::Blend& bl : s2.blend) bl.logic = true, bl.logic_op = abi::PipeLogicOp::kXor;
    ok = b->pipe_draw(b, s2, dr);
    b->hw_wait_idle(b);
    CHECK(ok && s.st3[0x19c4] == 1 && s.st3[0x19c8] == 0x1506 && s.bad == 0, "logic op XOR: %u %04x",
          s.st3[0x19c4], s.st3[0x19c8]);
    // Stipples: LINE_STIPPLE factor - 1 | pattern << 8; polygon rows by hardware y, byte swapped
    s2.rs.flags |= abi::kPipeRsLineStipple | abi::kPipeRsPolyStipple;
    s2.rs.line_factor = 3, s2.rs.line_pattern = 0xf0f1;
    for (uint32_t i = 0; i < 32; ++i) s2.rs.poly_stipple[i] = 0x01020300u | i;
    ok = b->pipe_draw(b, s2, dr);
    b->hw_wait_idle(b);
    // kH = 128: hardware row 0 holds GL row 127 % 32 = 31
    CHECK(ok && s.st3[0x166c] == 1 && s.st3[0x1680] == (0xf0f1u << 8 | 2) && s.st3[0x168c] == 1 &&
              s.st3[0x1700] == __builtin_bswap32(0x0102031fu) && s.st3[0x1704] == __builtin_bswap32(0x0102031eu) &&
              s.bad == 0,
          "stipples: %08x %08x %08x", s.st3[0x1680], s.st3[0x1700], s.st3[0x1704]);
    // Multiple render targets: gl_FragData to targets 0 and 2 with target 1 unbound, per-target enables and
    // masks, clears per target, gl_FragColor broadcast through a program variant, depth through the copies
    {
        constexpr uint32_t kM0 = 26u << 20, kM2 = 27u << 20, kMz = 28u << 20, kMW = 64, kMH = 32;
        static const char mvs[] = "attribute vec4 pos; void main() { gl_Position = pos; }\n";
        static const char mfs[] = "void main() { gl_FragData[0] = vec4(1.0); gl_FragData[2] = vec4(0.5); }\n";
        static const char bfs[] = "void main() { gl_FragColor = vec4(0.25); }\n";
        auto* mv = gpu::make<G::Shader>();
        auto* mf = gpu::make<G::Shader>();
        auto* bf = gpu::make<G::Shader>();
        auto* pm = gpu::make<G::Program>();
        auto* pb2 = gpu::make<G::Program>();
        bool okc = G::compile(gpu::shader::Stage::kVertex, mvs, sizeof(mvs) - 1, {}, *mv) &&
                   G::compile(gpu::shader::Stage::kFragment, mfs, sizeof(mfs) - 1, {}, *mf) &&
                   G::compile(gpu::shader::Stage::kFragment, bfs, sizeof(bfs) - 1, {}, *bf) &&
                   G::link(*mv, *mf, nullptr, 0, *pm) && G::link(*mv, *bf, nullptr, 0, *pb2);
        P::Shader* hmv = okc ? b->pipe_shader_create(b, pm->vs) : nullptr;
        P::Shader* hmf = okc ? b->pipe_shader_create(b, pm->fs) : nullptr;
        P::Shader* hbf = okc ? b->pipe_shader_create(b, pb2->fs) : nullptr;
        P::State sm;
        sm.ncolor = 3;
        for (uint32_t i : {0u, 2u}) {
            P::Surface& c = sm.color[i];
            c.fmt = abi::PipeFmt::kB8G8R8A8Unorm, c.width = kMW, c.height = kMH, c.pitch = kMW * 4;
            c.mem = {i ? kM2 : kM0, kMW * kMH * 4};
        }
        sm.vp = {0, 0, kMW, kMH, 0, 1};
        sm.vs = hmv, sm.fs = hmf, sm.vs_ir = &pm->vs, sm.fs_ir = &pm->fs;
        sm.vb[0] = st.vb[0];
        sm.nattrib = 1;
        sm.attrib[0] = st.attrib[0];
        sm.blend[0].enable = true;
        sm.blend[0].src_rgb = sm.blend[0].src_a = sm.blend[0].dst_rgb = sm.blend[0].dst_a = abi::PipeBlendFactor::kOne;
        sm.blend[2] = sm.blend[0];
        sm.blend[2].color_mask = 0x5;
        P::Clear mc;
        mc.mask = abi::kPipeClearColor | abi::kPipeClearNoMasks, mc.color[2] = 1.0f, mc.color[3] = 1.0f;
        const uint32_t mcl = s.clears, mdr = s.draws;
        bool okm = hmv && hmf && hbf && b->pipe_clear(b, sm, mc);
        b->hw_wait_idle(b);
        const uint64_t va0 = kVmBase + d.scanout_vram + kM0, va2 = kVmBase + d.scanout_vram + kM2;
        CHECK(okm && s.clears == mcl + 2 && s.v32(kM0) == 0xff0000ffu && s.v32(kM2 + (kMW * kMH - 1) * 4) == 0xff0000ffu &&
                  s.bad == 0, "clear of targets 0 and 2: %u clears %08x %08x, %s", s.clears - mcl, s.v32(kM0),
              s.v32(kM2), s.why);
        okm = b->pipe_draw_supported(b, sm, dr) && b->pipe_draw(b, sm, dr);
        b->hw_wait_idle(b);
        CHECK(okm && s.draws == mdr + 1 && s.st3[0x121c] == (0x0fac6880u | 3) && s.st3[0x204] == lo(va0) &&
                  s.st3[0x244] == lo(va2) && s.st3[0x220] == 0 && s.st3[0x224] == 0 && s.st3[0x1248] == 64 &&
                  s.rt_linear(0) && s.rt_linear(2) && s.st3[0x135c] == 0 && s.st3[0x1360] == 1 && s.st3[0x1364] == 0 &&
                  s.st3[0x1368] == 1 && s.st3[0x0f90] == 0 && s.st3[0x1a04] == 0 && s.st3[0x1a08] != 0 &&
                  s.st3[0x1a08] != s.st3[0x1a00] && s.st3[0x1298] >= 12 && s.bad == 0,
              "MRT draw: RT_CONTROL %08x, null RT 1, per-target blend and masks %08x %08x, results %u, %s",
              s.st3[0x121c], s.st3[0x1a00], s.st3[0x1a08], s.st3[0x1298], s.why);
        // One blend function on G86 but per-target enables (BLEND_ENABLE_COMMON 0, Mesa nv50_blend_state_create)
        sm.blend[2].enable = false;
        const bool split_en = b->pipe_draw_supported(b, sm, dr) && b->pipe_draw(b, sm, dr);
        b->hw_wait_idle(b);
        const bool en_ok = s.st3[0x135c] == 0 && s.st3[0x1360] == 1 && s.st3[0x1368] == 0;
        sm.blend[0].enable = false, sm.blend[2].enable = true, sm.blend[2].dst_rgb = abi::PipeBlendFactor::kZero;
        const bool one_fn = b->pipe_draw_supported(b, sm, dr) && b->pipe_draw(b, sm, dr);
        b->hw_wait_idle(b);
        const bool fn_ok = s.st3[0x1360] == 0 && s.st3[0x1368] == 1 && s.st3[0x1348] == 0x4000; // FUNC_DST_RGB ZERO
        sm.blend[0].enable = true;
        const bool split_fn = b->pipe_draw_supported(b, sm, dr);
        sm.blend[2] = sm.blend[0];
        sm.blend[2].color_mask = 0x5;
        CHECK(split_en && en_ok && one_fn && fn_ok && !split_fn && b->pipe_draw_supported(b, sm, dr) && s.bad == 0,
              "per-target blend enables, one function: %d %d %d %d, %s", split_en, en_ok, one_fn, fn_ok, s.why);
        // A target without alpha writes may carry the function with destination alpha folded to 1 (GL for alpha-less
        // formats): its X format reads destination alpha as 1 (fbo-blending-format-quirks)
        {
            P::State sx = sm;
            sx.blend[0].enable = true, sx.blend[0].src_rgb = sx.blend[0].src_a = abi::PipeBlendFactor::kDstAlpha;
            sx.blend[0].dst_rgb = sx.blend[0].dst_a = abi::PipeBlendFactor::kZero, sx.blend[0].color_mask = 0xf;
            sx.blend[2] = sx.blend[0];
            sx.blend[2].src_rgb = sx.blend[2].src_a = abi::PipeBlendFactor::kOne, sx.blend[2].color_mask = 0x7;
            const bool okx = b->pipe_draw_supported(b, sx, dr) && b->pipe_draw(b, sx, dr);
            b->hw_wait_idle(b);
            const bool fx = s.st3[0x208] == 0xcf && s.st3[0x248] == 0xe6 && s.st3[0x1344] == 0x4304;
            sx.blend[2].color_mask = 0xf; // alpha written: no folding
            const bool nox = !b->pipe_draw_supported(b, sx, dr);
            CHECK(okx && fx && nox && s.bad == 0, "folded destination alpha on an X format target: ok %d RT %02x %02x src %04x, %d, %s",
                  okx, s.st3[0x208], s.st3[0x248], s.st3[0x1344], nox, s.why);
        }
        // Dual source blending: the second colour in the result block of target 1 (Mesa nv50_fragprog_assign_slots),
        // SRC1 factors; blending stays off for a program without one
        {
            static const char dfs[] = "#version 130\n#extension GL_ARB_explicit_attrib_location : require\n"
                                      "layout(location = 0) out vec4 c;\n"
                                      "layout(location = 0, index = 1) out vec4 c1;\n"
                                      "void main() { c = vec4(1.0); c1 = vec4(0.5); }\n";
            auto* df = gpu::make<G::Shader>();
            auto* pd = gpu::make<G::Program>();
            G::Options dopt;
            dopt.max_version = 130, dopt.max_dual_source_draw_buffers = 1;
            const bool okd = G::compile(gpu::shader::Stage::kFragment, dfs, sizeof(dfs) - 1, dopt, *df) &&
                             G::link(*mv, *df, nullptr, 0, *pd);
            P::Shader* hdf = okd ? b->pipe_shader_create(b, pd->fs) : nullptr;
            P::State sd = sm;
            sd.ncolor = 1, sd.color[2] = P::Surface{};
            sd.fs = hdf, sd.fs_ir = &pd->fs;
            sd.blend[0].enable = true, sd.blend[0].color_mask = 0xf;
            sd.blend[0].src_rgb = sd.blend[0].src_a = abi::PipeBlendFactor::kOne;
            sd.blend[0].dst_rgb = abi::PipeBlendFactor::kSrc1Color, sd.blend[0].dst_a = abi::PipeBlendFactor::kOneMinusSrc1Alpha;
            const bool dok = hdf && b->pipe_draw_supported(b, sd, dr) && b->pipe_draw(b, sd, dr);
            b->hw_wait_idle(b);
            const Prog* dp = hdf ? reinterpret_cast<const Prog*>(hdf) : nullptr;
            const bool dst = dp && dp->p.dual_source && s.st3[0x1298] >= 8 && (s.st3[0x19a8] & 1) && s.st3[0x1360] == 1 &&
                             s.st3[0x1348] == 0xc900 && s.st3[0x1358] == 0xc903;
            sd.fs = hmf, sd.fs_ir = &pm->fs;
            const bool nok = b->pipe_draw_supported(b, sd, dr) && b->pipe_draw(b, sd, dr);
            b->hw_wait_idle(b);
            CHECK(dok && dst && nok && s.st3[0x1360] == 0 && (caps.features & abi::kPipeFeatDualSrc) && s.bad == 0,
                  "dual source: draw %d, results %u FP_CONTROL %08x factors %04x %04x, without colour 1: %d enable %u, %s",
                  dok, s.st3[0x1298], s.st3[0x19a8], s.st3[0x1348], s.st3[0x1358], nok, s.st3[0x1360], s.why);
            if (hdf) b->pipe_shader_destroy(b, hdf);
            gpu::destroy(pd), gpu::destroy(df);
        }
        CHECK(abi::kPipeFeatIndepEnable == 1u << 19 && (caps.features & abi::kPipeFeatIndepEnable) &&
                  !(caps.features & abi::kPipeFeatIndepBlend),
              "caps: per-target enables (bit 19) without per-target functions: %08x", caps.features);
        // gl_FragColor into three targets compiles a variant writing every result block
        sm.fs = hbf, sm.fs_ir = &pb2->fs;
        okm = b->pipe_draw(b, sm, dr);
        b->hw_wait_idle(b);
        const Prog* bp = reinterpret_cast<const Prog*>(hbf);
        CHECK(okm && bp->bcast[2] && s.st3[0x1414] != 0 && s.st3[0x1298] >= 12 && s.bad == 0,
              "gl_FragColor broadcast variant: results %u, %s", s.st3[0x1298], s.why);
        // With depth both targets render through block-linear copies, written back at wait_idle
        sm.zs.fmt = abi::PipeFmt::kZ24UnormS8Uint, sm.zs.width = kMW, sm.zs.height = kMH, sm.zs.pitch = kMW * 4;
        sm.zs.mem = {kMz, kMW * kMH * 4};
        mc.mask = abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearNoMasks, mc.color[0] = 1.0f, mc.depth = 1.0f;
        const uint32_t mz = s.zclears;
        okm = b->pipe_clear(b, sm, mc) && b->pipe_draw(b, sm, dr);
        b->hw_wait_idle(b);
        const bool block = s.st3[0x1224] == 1 && !s.rt_linear(0) && !s.rt_linear(2);
        CHECK(okm && block && s.zclears == mz + 1 && s.v32(kM0 + 5 * 4) == 0xffff00ffu && s.v32(kM2 + 5 * 4) == 0xffff00ffu &&
                  s.bad == 0, "MRT with depth through the copies: ok %d block %d zclears %u %08x %08x, %s", okm, block, s.zclears - mz, s.v32(kM0 + 20), s.v32(kM2 + 20), s.why);
        // Freeing another BO (hw_vram_retire) waits for the work but keeps the active copies unresolved; freeing a
        // target drops its copy
        {
            okm = b->pipe_draw(b, sm, dr);
            (void)fence_wait(d, fence_emit(d)); // the draw's copies in, as the sim counts executed blits
            okm &= b->pipe_draw(b, sm, dr);
            auto active = [&](uint32_t off) {
                for (const CSurf& c : d.accel->cs)
                    if (c.key == d.scanout_vram + off) return c.active;
                return false;
            };
            auto zactive = [&] {
                for (const ZSurf& z : d.accel->zs)
                    if (z.key == d.scanout_vram + kMz) return z.active;
                return false;
            };
            const bool before = active(kM0) && active(kM2) && zactive();
            const uint32_t blits0 = s.blits, seq = d.chan.seq;
            const bool hook = b->hw_vram_retire != nullptr;
            if (hook) b->hw_vram_retire(b, 36u << 20, 64u << 10);
            const bool kept = active(kM0) && active(kM2) && zactive() && s.blits == blits0 &&
                              static_cast<int32_t>(d.chan.seq_done - seq) >= 0;
            if (hook) b->hw_vram_retire(b, kM2, kMW * kMH * 4);
            bool gone = true;
            for (const CSurf& c : d.accel->cs) gone &= c.key != d.scanout_vram + kM2;
            CHECK(okm && hook && before && kept && gone && active(kM0) && s.bad == 0,
                  "BO retire keeps other copies unresolved: ok %d hook %d before %d kept %d gone %d blits %u, %s", okm,
                  hook, before, kept, gone, s.blits - blits0, s.why);
            b->hw_wait_idle(b);
        }
        // Z32_FLOAT depth (Mesa zeta format 0x0a, storage type Z32_MS1 0x40) through its zeta copy; no stencil
        {
            sm.zs.fmt = abi::PipeFmt::kZ32Float;
            for (uint32_t i = 0; i < kMW * kMH; ++i) s.w32v(kMz + i * 4, 0);
            mc.mask = abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearStencil | abi::kPipeClearNoMasks;
            mc.depth = 0.25f, mc.stencil = 0x55;
            sm.ds.depth_test = true, sm.ds.depth_write = true, sm.ds.stencil = true;
            okm = b->pipe_clear(b, sm, mc);
            b->hw_wait_idle(b);
            const uint64_t zva = uint64_t{s.st3[0xfe0]} << 32 | s.st3[0xfe4];
            const bool zst = s.st3[0xfe8] == 0x0a && zva >= kVmZ32Base && zva < kVmColorBase;
            okm = okm && b->pipe_draw_supported(b, sm, dr) && b->pipe_draw(b, sm, dr);
            b->hw_wait_idle(b);
            CHECK(okm && zst && s.st3[0x1380] == 0 && s.st3[0x12cc] == 1 && s.v32(kMz) == 0x3e800000u &&
                      s.v32(kMz + (kMW * kMH - 1) * 4) == 0x3e800000u && s.bad == 0,
                  "Z32_FLOAT depth: ok %d zeta %d stencil %u %08x, %s", okm, zst, s.st3[0x1380], s.v32(kMz), s.why);
            // depth bounds: DEPTH_BOUNDS_EN and the f32 range (Mesa nv50_zsa_state_create)
            sm.ds.bounds = true, sm.ds.zmin = 0.125f, sm.ds.zmax = 0.75f;
            okm = b->pipe_draw(b, sm, dr);
            b->hw_wait_idle(b);
            const bool bon = s.st3[0x19bc] == 1 && s.st3[0xf9c] == 0x3e000000u && s.st3[0xfa0] == 0x3f400000u;
            sm.ds.bounds = false;
            okm = okm && b->pipe_draw(b, sm, dr);
            b->hw_wait_idle(b);
            CHECK(okm && bon && s.st3[0x19bc] == 0 && s.bad == 0, "depth bounds state: ok %d on %d, %s", okm, bon, s.why);
            // Z32_FLOAT_S8X24 (zeta format 0x19, storage type Z32_S8_X24_MS1 0x60): 8-byte pixels with stencil
            sm.zs.fmt = abi::PipeFmt::kZ32FloatS8X24Uint, sm.zs.pitch = kMW * 8, sm.zs.mem = {kMz, kMW * kMH * 8};
            for (uint32_t i = 0; i < kMW * kMH * 2; ++i) s.w32v(kMz + i * 4, 0);
            mc.depth = 0.5f, mc.stencil = 0x5a;
            okm = b->pipe_clear(b, sm, mc);
            b->hw_wait_idle(b);
            const uint64_t zva8 = uint64_t{s.st3[0xfe0]} << 32 | s.st3[0xfe4];
            const bool zst8 = s.st3[0xfe8] == 0x19 && zva8 >= kVmZ32S8Base;
            okm = okm && b->pipe_draw_supported(b, sm, dr) && b->pipe_draw(b, sm, dr);
            b->hw_wait_idle(b);
            const uint32_t last = (kMW * kMH - 1) * 8;
            CHECK(okm && zst8 && s.st3[0x1380] == 1 && s.v32(kMz) == 0x3f000000u && (s.v32(kMz + 4) & 0xff) == 0x5a &&
                      s.v32(kMz + last) == 0x3f000000u && (s.v32(kMz + last + 4) & 0xff) == 0x5a && s.bad == 0,
                  "Z32_FLOAT_S8X24 depth stencil: ok %d zeta %d stencil %u %08x %08x, %s", okm, zst8, s.st3[0x1380], s.v32(kMz),
                  s.v32(kMz + 4), s.why);
            sm.ds.stencil = false;
            sm.zs.fmt = abi::PipeFmt::kZ24UnormS8Uint, sm.zs.pitch = kMW * 4, sm.zs.mem = {kMz, kMW * kMH * 4};
        }
        // 8-byte colour target with depth: its block-linear copy of raw 4-byte texels binds as kMW / 2 pixels
        {
            P::State s8 = sm;
            s8.ncolor = 1, s8.color[0].fmt = abi::PipeFmt::kR16G16B16A16Float, s8.color[0].width = kMW / 2;
            s8.color[0].height = kMH, s8.color[0].pitch = kMW * 4, s8.color[0].mem = {kM0, kMW * kMH * 4};
            s8.zs.width = kMW / 2;
            okm = b->pipe_draw_supported(b, s8, dr) && b->pipe_draw(b, s8, dr);
            b->hw_wait_idle(b);
            CHECK(okm && s.st3[0x208] == 0xca && s.st3[0x1240] == kMW / 2 && !s.rt_linear(0) && s.bad == 0,
                  "RGBA16F target through its copy: ok %d fmt %02x width %u, %s", okm, s.st3[0x208], s.st3[0x1240], s.why);
        }
        // 4x multisampled colour and depth in the driver layout (Mesa nv50_miptree ms_x/ms_y): (w << 1) x (h << 1)
        // samples through the lazily mapped BLOCKLINEAR_32_MS4 and Z24_S8_MS4 views, MULTISAMPLE_MODE MS4
        {
            constexpr uint32_t kTw = 32, kTh = 16, kMc = 36u << 20, kMzs = 37u << 20, kRs = 38u << 20;
            abi::PipeCaps mc_caps{};
            b->pipe_caps(b, mc_caps);
            P::Texture tc, tz;
            tc.fmt = abi::PipeFmt::kB8G8R8A8Unorm, tz.fmt = abi::PipeFmt::kZ24UnormS8Uint;
            tc.width = tz.width = kTw, tc.height = tz.height = kTh, tc.samples = tz.samples = 4;
            const uint64_t cbytes = b->pipe_tex_size(b, tc), zbytes = b->pipe_tex_size(b, tz);
            P::Texture t8 = tc;
            t8.fmt = abi::PipeFmt::kR32G32B32A32Float;
            // 16-byte texels take BLOCKLINEAR_128 up to MS4, MS8 is refused
            const uint64_t b16 = b->pipe_tex_size(b, t8);
            t8.samples = 8;
            const bool sizes = cbytes == uint64_t{kTw * 2 * 4} * kTh * 2 && zbytes == cbytes && b16 == cbytes * 4 &&
                               !b->pipe_tex_size(b, t8);
            P::State sms = sm;
            P::Surface msc;
            msc.fmt = tc.fmt, msc.width = msc.tex_width = kTw, msc.height = msc.tex_height = kTh, msc.samples = 4;
            msc.mem = {kMc, cbytes};
            P::Surface msz = msc;
            msz.fmt = tz.fmt, msz.mem = {kMzs, zbytes};
            sms.ncolor = 1, sms.color[0] = msc, sms.zs = msz;
            sms.rs.flags |= abi::kPipeRsMultisample, sms.ms.mask = 0x5;
            P::Clear mcl;
            mcl.mask = abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearNoMasks, mcl.depth = 1.0f;
            bool okms = b->pipe_clear(b, sms, mcl) && b->pipe_draw_supported(b, sms, dr) && b->pipe_draw(b, sms, dr);
            b->hw_wait_idle(b);
            const uint64_t rva = uint64_t{s.st3[0x200]} << 32 | s.st3[0x204], zva = uint64_t{s.st3[0xfe0]} << 32 | s.st3[0xfe4];
            const bool views = rva >= kVmViewBase && zva >= kVmViewBase && rva != zva;
            CHECK(okms && sizes && (mc_caps.sample_counts & 4) && views && s.st3[0x15d0] == 2 && s.st3[0x1240] == kTw * 2 &&
                      s.st3[0x1244] == kTh * 2 && s.st3[0x1228] == kTw * 2 && s.st3[0x1534] == 1 && s.st3[0xfbc] == 5 &&
                      s.bad == 0,
                  "4x multisampled colour and depth: ok %d sizes %d views %d mode %u horiz %u %u ms %u mask %x, %s %s", okms,
                  sizes, views, s.st3[0x15d0], s.st3[0x1240], s.st3[0x1244], s.st3[0x1534], s.st3[0xfbc], s.why, d.status);
            // Fetch by sample (texelFetch on sampler2DMS): TWO_D_NO_MIPMAP TIC of the sample image and the sample shape
            // in c[0] of the FP (Mesa nv50 NV50_CB_AUX_TEX_MS_OFFSET / handleTEX isMS)
            {
                static const char fv[] = "#version 150\nin vec4 pos; void main() { gl_Position = pos; }\n";
                static const char ff[] = "#version 150\nuniform sampler2DMS t; out vec4 o;\n"
                                         "void main() { o = texelFetch(t, ivec2(gl_FragCoord.xy), 3) + vec4(textureSize(t).xyxy); }\n";
                G::Options go;
                go.max_version = 150;
                auto* a = gpu::make<G::Shader>();
                auto* f = gpu::make<G::Shader>();
                auto* pp = gpu::make<G::Program>();
                const bool okc = G::compile(gpu::shader::Stage::kVertex, fv, sizeof(fv) - 1, go, *a) &&
                                 G::compile(gpu::shader::Stage::kFragment, ff, sizeof(ff) - 1, go, *f) &&
                                 G::link(*a, *f, nullptr, 0, *pp);
                P::Shader* hv = okc ? b->pipe_shader_create(b, pp->vs) : nullptr;
                P::Shader* hf = okc ? b->pipe_shader_create(b, pp->fs) : nullptr;
                P::State sf = st;
                sf.vs = hv, sf.fs = hf;
                P::TexBinding& mt = sf.tex[1][0];
                mt = {};
                mt.tex = tc, mt.tex.driver_layout = true, mt.tex.target = abi::PipeTexTarget::k2DMS, mt.tex.mem = {kMc, cbytes};
                mt.tex.depth = mt.tex.levels = 1;
                mt.samp.mip = abi::PipeMipFilter::kNone;
                bool okf = hv && hf && (mc_caps.features & abi::kPipeFeatTexMs) && b->pipe_draw_supported(b, sf, dr) &&
                           b->pipe_draw(b, sf, dr);
                (void)fence_wait(d, fence_emit(d));
                const uint32_t tic = s.st3[0x1448 + kStageFp * 8] >> 9;
                const uint64_t at = d.accel->txc.vram + uint64_t{tic} * 32;
                const uint32_t fb = cb_index(kStageFp, 0) << 16;
                const uint32_t sh[4] = {s.cb[fb | 8], s.cb[fb | 9], s.cb[fb | 10], s.cb[fb | 11]};
                CHECK(okf && (s.v32(at + 8) & 0x3c000) == 0x1c000 && s.v32(at + 16) == (0x80000000u | kTw * 2) &&
                          (s.v32(at + 20) & 0xffff) == kTh * 2 && sh[0] == 1 && sh[1] == 1 && sh[2] == 1 && sh[3] == 1 &&
                          s.bad == 0,
                      "texelFetch by sample: ok %d TIC %08x %08x %08x, shape %u %u %u %u, %s", okf, s.v32(at + 8),
                      s.v32(at + 16), s.v32(at + 20), sh[0], sh[1], sh[2], sh[3], s.why);
                P::State sb = sf;
                sb.tex[1][0].tex.depth = 0; // the view's layer is outside the texture
                CHECK(!b->pipe_draw_supported(b, sb, dr), "multisampled view outside its texture declined");
                for (P::Shader* h : {hv, hf})
                    if (h) b->pipe_shader_destroy(b, h);
                gpu::destroy(a), gpu::destroy(f), gpu::destroy(pp);
            }
            // resolve into a pitch surface: one draw sampling the samples as a rectangle, MULTISAMPLE_MODE back to MS1
            P::Surface rs;
            rs.fmt = tc.fmt, rs.width = kTw, rs.height = kTh, rs.pitch = kTw * 4, rs.mem = {kRs, kTw * kTh * 4};
            P::Blit bl;
            bl.dst[2] = bl.src[2] = kTw, bl.dst[3] = bl.src[3] = kTh, bl.clip = {0, 0, kTw, kTh};
            const uint32_t draws0 = s.draws;
            okms = b->pipe_blit_region && b->pipe_blit_region(b, rs, msc, bl);
            b->hw_wait_idle(b);
            const uint32_t tic = s.st3[0x1448 + kStageFp * 8] >> 9;
            const uint64_t tic_at = d.accel->txc.vram + uint64_t{tic} * 32;
            const uint64_t tva = uint64_t{s.v32(tic_at + 8) & 0xff} << 32 | s.v32(tic_at + 4);
            CHECK(okms && s.draws == draws0 + 1 && s.st3[0x15d0] == 0 && tva == rva && (s.v32(tic_at + 16) & 0xffff) == kTw * 2 &&
                      s.bad == 0,
                  "4x resolve through a rectangle of samples: ok %d draws %u mode %u tic va %llx, %s %s", okms,
                  s.draws - draws0, s.st3[0x15d0], static_cast<unsigned long long>(tva), s.why, d.status);
            // depth resolve: sample 0 in the zeta format and the stencil through a G8R24 UINT view, packed into
            // the RGBA8 view of a pitch Z24S8 surface (Mesa NV50_BLIT_MODE_Z24S8)
            P::Surface rz = rs;
            rz.fmt = tz.fmt;
            bl.mask = abi::kPipeBlitDepth | abi::kPipeBlitStencil;
            const uint32_t draws1 = s.draws;
            const bool okz = b->pipe_blit_region(b, rz, msz, bl);
            b->hw_wait_idle(b);
            const uint32_t sic = s.st3[0x1448 + kStageFp * 8];
            const uint32_t stic = s.v32(d.accel->txc.vram + uint64_t{sic >> 9} * 32);
            const uint32_t rtz = s.st3[0x208], mz = s.st3[0x1a00];
            // multisampled to multisampled depth copies the sample rectangles on M2MF through linear staging
            P::Surface msz2 = msz;
            msz2.mem = {kMzs + 0x40000, zbytes};
            const bool okzc = b->pipe_blit_region(b, msz2, msz, bl);
            b->hw_wait_idle(b);
            CHECK(okz && okzc && s.draws == draws1 + 1 && rtz == 0xd5 && mz == 0x1111 && (sic >> 1 & 0xff) == 1 &&
                      (stic & 0x3f) == 0x0d && (stic >> 18 & 7) == 3 && s.bad == 0,
                  "4x depth resolve and copy: ok %d %d draws %u RT %02x mask %04x unit %u stencil TIC %08x, %s %s", okz, okzc,
                  s.draws - draws1, rtz, mz, sic >> 1 & 0xff, stic, s.why, d.status);
            // stencil only between multisampled surfaces: one draw per sample limited by the sample mask, the
            // destination bound in place in its zeta storage type as RGBA8 with only the stencil byte written
            bl.mask = abi::kPipeBlitStencil;
            const uint32_t draws2 = s.draws, zd2 = s.rt_zeta_draws;
            const bool oka = b->pipe_blit_region(b, msz2, msz, bl);
            b->hw_wait_idle(b);
            const uint32_t rta = s.st3[0x208], ma = s.st3[0x1a00], msa = s.st3[0x1534], mka = s.st3[0xfbc], moa = s.st3[0x15d0];
            CHECK(oka && s.draws == draws2 + 4 && s.rt_zeta_draws > zd2 && rta == 0xd5 && ma == 0x1000 && msa == 1 &&
                      mka == 8 && moa == 2 && s.bad == 0,
                  "4x stencil blit per sample: ok %d draws %u zeta RT %u RT %02x mask %04x ms %u sample mask %x mode %u, %s %s",
                  oka, s.draws - draws2, s.rt_zeta_draws - zd2, rta, ma, msa, mka, moa, s.why, d.status);
            // single-sampled depth into every sample: one draw with multisampling off
            bl.mask = abi::kPipeBlitDepth;
            const uint32_t draws3 = s.draws, zd3 = s.rt_zeta_draws;
            const bool okb = b->pipe_blit_region(b, msz2, rz, bl);
            b->hw_wait_idle(b);
            const uint32_t mb = s.st3[0x1a00], msb = s.st3[0x1534];
            CHECK(okb && s.draws == draws3 + 1 && s.rt_zeta_draws > zd3 && s.st3[0x208] == 0xd5 && mb == 0x0111 && msb == 0 &&
                      s.st3[0x15d0] == 2 && s.bad == 0,
                  "depth blit into 4 samples: ok %d draws %u zeta RT %u mask %04x ms %u, %s %s", okb, s.draws - draws3,
                  s.rt_zeta_draws - zd3, mb, msb, s.why, d.status);
        }
        // Integer, sRGB and packed float colour targets render natively (Mesa nv50_formats.c); a target whose
        // pitch or base the 2D engine cannot address draws into a block-linear copy written back row by row
        {
            constexpr uint32_t kUW = 65, kUH = 8, kUp = kUW * 4, kUb = kM0 + 0x40;
            P::State su;
            su.ncolor = 1;
            su.vp = {0, 0, kUW, kUH, 0, 1};
            su.vs = hmv, su.fs = hbf, su.vs_ir = &pm->vs, su.fs_ir = &pb2->fs;
            su.vb[0] = st.vb[0];
            su.nattrib = 1;
            su.attrib[0] = st.attrib[0];
            P::Surface& u = su.color[0];
            u.fmt = abi::PipeFmt::kR32Uint, u.width = kUW, u.height = kUH, u.pitch = kUp, u.mem = {kUb, kUp * kUH};
            su.blend[0].enable = true;
            su.blend[0].src_rgb = su.blend[0].src_a = su.blend[0].dst_rgb = su.blend[0].dst_a = abi::PipeBlendFactor::kOne;
            P::Clear uc;
            uc.mask = abi::kPipeClearColor | abi::kPipeClearNoMasks, uc.color[0] = 1.0f, uc.color_bits[0] = 0x12345678u;
            bool oku = b->pipe_clear(b, su, uc);
            b->hw_wait_idle(b);
            const bool ublk = !s.rt_linear(0) && s.st3[0x208] == 0xe4 && s.st3[0xd80] == 0x12345678u;
            oku = oku && b->pipe_draw_supported(b, su, dr) && b->pipe_draw(b, su, dr);
            b->hw_wait_idle(b);
            const bool unb = s.st3[0x135c] == 1 && s.st3[0x1360] == 0 && s.st3[0x208] == 0xe4;
            CHECK(oku && ublk && unb && s.v32(kUb) == 0x12345678u && s.v32(kUb + (kUH - 1) * kUp + (kUW - 1) * 4) == 0x12345678u &&
                      s.v32(kUb + kUH * kUp) != 0x12345678u && s.bad == 0,
                  "R32_UINT target with a 260-byte pitch: ok %d copy %d no blend %d %08x %08x, %s", oku, ublk, unb,
                  s.v32(kUb), s.v32(kUb + (kUH - 1) * kUp + (kUW - 1) * 4), s.why);
            u.fmt = abi::PipeFmt::kR8G8B8A8Uint, uc.color_bits[0] = 0x11, uc.color_bits[1] = 0x22, uc.color_bits[2] = 0x33,
            uc.color_bits[3] = 0x44;
            oku = b->pipe_clear(b, su, uc);
            b->hw_wait_idle(b);
            CHECK(oku && s.v32(kUb + kUp + 4) == 0x44332211u && s.bad == 0, "RGBA8_UINT clear: %08x, %s", s.v32(kUb + kUp + 4), s.why);
            const abi::PipeFmt fm[] = {abi::PipeFmt::kR8G8B8A8Srgb, abi::PipeFmt::kB8G8R8A8Srgb, abi::PipeFmt::kR11G11B10Float,
                                       abi::PipeFmt::kR10G10B10A2Uint, abi::PipeFmt::kR32Sint};
            const uint32_t code[] = {0xd6, 0xd0, 0xe0, 0xd2, 0xe3};
            u.pitch = kMW * 4, u.mem = {kM0, kMW * 4 * kUH}, u.width = kMW;
            uint32_t okf = 0;
            for (uint32_t k = 0; k < 5; ++k) {
                u.fmt = fm[k];
                const bool okd = b->pipe_draw_supported(b, su, dr) && b->pipe_draw(b, su, dr);
                b->hw_wait_idle(b);
                if (okd && s.st3[0x208] == code[k] && s.rt_linear(0) && s.st3[0x1360] == (k < 3 ? 1u : 0u)) okf |= 1u << k;
            }
            CHECK(okf == 0x1f && s.bad == 0, "sRGB, R11G11B10F and integer targets render natively: %x, %s", okf, s.why);
            // 8-byte texels with depth draw into raw 4-byte block-linear copies; 16-byte ones have none
            {
                constexpr uint32_t kHb = 42u << 20, kHz = 43u << 20;
                P::State sh = su;
                P::Surface& h = sh.color[0];
                h.fmt = abi::PipeFmt::kR16G16B16A16Float, h.pitch = kMW * 8, h.mem = {kHb, kMW * 8 * kUH};
                sh.blend[0].enable = false;
                sh.zs.fmt = abi::PipeFmt::kZ24UnormS8Uint, sh.zs.width = kMW, sh.zs.height = kUH, sh.zs.pitch = kMW * 4;
                sh.zs.mem = {kHz, kMW * 4 * kUH};
                sh.ds.depth_test = sh.ds.depth_write = true;
                const uint32_t n = s.draws;
                const bool okh = b->pipe_draw_supported(b, sh, dr) && b->pipe_draw(b, sh, dr);
                b->hw_wait_idle(b);
                const uint64_t va = uint64_t{s.st3[0x200]} << 32 | s.st3[0x204];
                const bool blk = okh && s.st3[0x208] == 0xca && !s.rt_linear(0) && s.st3[0x1240] == kMW && va >= kVmColorBase &&
                                 va < kVmColor128Base;
                // 16-byte texels: a BLOCKLINEAR_128 copy, loaded and written back as RGBA32_FLOAT
                h.fmt = abi::PipeFmt::kR32G32B32A32Float, h.pitch = kMW * 16, h.mem = {kHb, kMW * 16 * kUH};
                s.w32v(kHb + kMW * 16 + 16 + 4, 0x3f800000u);
                const uint32_t wb = s.wide_blits;
                const bool ok16 = b->pipe_draw_supported(b, sh, dr) && b->pipe_draw(b, sh, dr);
                b->hw_wait_idle(b);
                const uint64_t va16 = uint64_t{s.st3[0x200]} << 32 | s.st3[0x204];
                const bool b16 = ok16 && s.st3[0x208] == 0xc0 && !s.rt_linear(0) && s.st3[0x1240] == kMW && va16 >= kVmColor128Base &&
                                 va16 < kVmSysBase && s.wide_blits >= wb + 2 && s.v32(kHb + kMW * 16 + 16 + 4) == 0x3f800000u;
                CHECK(blk && b16 && s.draws == n + 2 && s.bad == 0,
                      "RGBA16F and RGBA32F pitch targets with depth through block-linear copies: ok %d %d RT %02x horiz %u "
                      "copies %u, %s", okh, ok16, s.st3[0x208], s.st3[0x1240], s.wide_blits - wb, s.why);
            }
        }
        if (hmv) b->pipe_shader_destroy(b, hmv);
        if (hmf) b->pipe_shader_destroy(b, hmf);
        if (hbf) b->pipe_shader_destroy(b, hbf);
        gpu::destroy(mv), gpu::destroy(mf), gpu::destroy(bf), gpu::destroy(pm), gpu::destroy(pb2);
    }
    // Window buffers with depth: back drawn and presented, front read, the new back drawn, the front cleared;
    // every read sees the latest rendering
    {
        static const char wvs[] = "attribute vec4 pos; void main() { gl_Position = pos; }\n";
        static const char wfs[] = "void main() { gl_FragColor = vec4(0.0, 1.0, 0.0, 1.0); }\n";
        auto* wv = gpu::make<G::Shader>();
        auto* wf = gpu::make<G::Shader>();
        auto* wp = gpu::make<G::Program>();
        bool okw = G::compile(gpu::shader::Stage::kVertex, wvs, sizeof(wvs) - 1, {}, *wv) &&
                   G::compile(gpu::shader::Stage::kFragment, wfs, sizeof(wfs) - 1, {}, *wf) &&
                   G::link(*wv, *wf, nullptr, 0, *wp);
        P::Shader* hv = okw ? b->pipe_shader_create(b, wp->vs) : nullptr;
        P::Shader* hf = okw ? b->pipe_shader_create(b, wp->fs) : nullptr;
        const uint32_t W = b->width, H = b->height, Pt = b->pitch;
        const uint32_t kBuf[2] = {30u << 20, 34u << 20}, kWz = 38u << 20;
        auto win = [&](uint32_t buf, bool depth) {
            P::State w;
            w.ncolor = 1;
            P::Surface& c = w.color[0];
            c.fmt = abi::PipeFmt::kB8G8R8A8Unorm, c.width = W, c.height = H, c.pitch = Pt, c.mem = {buf, uint64_t{Pt} * H};
            if (depth) {
                w.zs.fmt = abi::PipeFmt::kZ24UnormS8Uint, w.zs.width = W, w.zs.height = H, w.zs.pitch = W * 4;
                w.zs.mem = {kWz, uint64_t{W} * H * 4};
                w.ds.depth_test = w.ds.depth_write = true;
            }
            w.vp = {0, 0, float(W), float(H), 0, 1};
            w.vs = hv, w.fs = hf, w.vs_ir = &wp->vs, w.fs_ir = &wp->fs;
            w.vb[0] = st.vb[0];
            w.nattrib = 1;
            w.attrib[0] = st.attrib[0];
            return w;
        };
        auto rd = [&](uint32_t buf, uint32_t x, uint32_t y) {
            (void)b->hw_sync_read(b, buf, x, y, 1, 1);
            return s.v32(buf + y * Pt + x * 4);
        };
        P::Draw dr;
        dr.count = 3;
        uint32_t back = 1;
        P::State w0 = win(kBuf[back], true);
        P::Clear wc;
        wc.mask = abi::kPipeClearColor | abi::kPipeClearDepth, wc.color[0] = 1.0f, wc.color[3] = 1.0f, wc.depth = 1.0f;
        okw = hv && hf && b->pipe_clear(b, w0, wc) && b->pipe_draw(b, w0, dr);
        if (b->hw_set_scanout) okw &= b->hw_set_scanout(b, kBuf[back], false);
        else if (b->hw_flush) b->hw_flush(b);
        const uint32_t front = back;
        back ^= 1;
        const uint32_t f0 = rd(kBuf[front], 5, 5);
        P::State w1 = win(kBuf[back], true);
        wc.color[0] = 0.0f, wc.color[2] = 1.0f;
        okw &= b->pipe_clear(b, w1, wc) && b->pipe_draw(b, w1, dr);
        P::State wf1 = win(kBuf[front], true);
        P::Clear fc;
        fc.mask = abi::kPipeClearColor | abi::kPipeClearNoMasks, fc.color[1] = 1.0f, fc.color[3] = 1.0f;
        okw &= b->pipe_clear(b, wf1, fc);
        const uint32_t f1 = rd(kBuf[front], 5, 5), b1 = rd(kBuf[back], 5, 5);
        okw &= b->pipe_draw(b, w1, dr);
        const uint32_t b2 = rd(kBuf[back], 7, 7);
        b->hw_wait_idle(b);
        CHECK(okw && f0 == 0xffff0000u && f1 == 0xff00ff00u && b1 == 0xff0000ffu && b2 == 0xff0000ffu &&
                  s.v32(kBuf[front] + 5 * Pt + 20) == 0xff00ff00u && s.v32(kBuf[back] + 5 * Pt + 20) == 0xff0000ffu &&
                  s.bad == 0,
              "window back/front: presented %08x, front clear %08x, back %08x %08x, %s", f0, f1, b1, b2, s.why);
        if (hv) b->pipe_shader_destroy(b, hv);
        if (hf) b->pipe_shader_destroy(b, hf);
        gpu::destroy(wv), gpu::destroy(wf), gpu::destroy(wp);
    }
    // GL_FRONT_AND_BACK with depth on the boot scanout at VRAM 0 (back as target 0, front as 1), end of command
    // buffer, swap, then single-target pipe and fixed-function work on the new back at VRAM 0 and reads of both
    {
        constexpr uint32_t kWinB = 30u << 20, kWinZ = 31u << 20;
        const uint32_t ww = b->width, wh = b->height, wpt = b->pitch;
        P::State w = st;
        w.ncolor = 2;
        for (uint32_t i = 0; i < 2; ++i) {
            P::Surface& c = w.color[i];
            c.fmt = abi::PipeFmt::kB8G8R8A8Unorm, c.width = ww, c.height = wh, c.pitch = wpt;
            c.mem = {i ? 0u : kWinB, wpt * wh};
        }
        w.blend[1] = w.blend[0];
        w.vs_ir = &prg->vs, w.fs_ir = &prg->fs;
        w.zs.width = ww, w.zs.height = wh, w.zs.pitch = wpt, w.zs.mem = {kWinZ, wpt * wh};
        w.vp = {0, 0, static_cast<float>(ww), static_cast<float>(wh), 0, 1};
        P::Clear wc;
        wc.mask = abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearNoMasks;
        wc.color[0] = wc.color[3] = 1.0f, wc.depth = 1.0f;
        bool okw = d.scanout_vram == 0 && b->pipe_clear(b, w, wc) && b->pipe_draw_supported(b, w, dr) && b->pipe_draw(b, w, dr);
        b->hw_flush(b);
        const CSurf *cf = csurf_find(*d.accel, 0, wpt), *cb = csurf_find(*d.accel, kWinB, wpt);
        CHECK(okw && cf && cb && !cf->active && cf->clean && cb->active && s.st3[0x121c] == (0x0fac6880u | 2) && s.bad == 0,
              "front at VRAM 0 and back with depth: RT_CONTROL %08x, front copy %d, back copy %d, %s", s.st3[0x121c],
              cf ? cf->clean : -1, cb ? cb->active : -1, s.why);
        okw = !b->hw_set_scanout || b->hw_set_scanout(b, kWinB, false);
        P::State w1 = w;
        w1.ncolor = 1, w1.color[0] = w.color[1], w1.color[1] = {};
        w1.scissor_en = true, w1.scissor = {0, 0, 16, 16};
        P::Clear gc;
        gc.mask = abi::kPipeClearColor | abi::kPipeClearNoMasks, gc.color[1] = gc.color[3] = 1.0f;
        okw &= b->pipe_clear(b, w1, gc) && b->pipe_draw(b, w1, dr);
        b->hw_flush(b);
        const bool one = s.st3[0x121c] == 0x0fac6881u && s.st3[0x0f90] == 1 && s.st3[0x1240] == ww;
        okw &= b->hw_sync_read(b, 0, 0, 0, ww, wh) && b->hw_sync_read(b, kWinB, 0, 0, ww, wh);
        const uint32_t f_in = s.v32(4 * 8), f_out = s.v32(4 * 100 + 20 * wpt), bk = s.v32(kWinB + 4 * 100 + 20 * wpt);
        b->hw_wait_idle(b);
        CHECK(okw && one && f_in == 0xff00ff00u && f_out == 0xffff0000u && bk == 0xffff0000u &&
                  s.v32(kWinB + 4 * 8) == 0xffff0000u && s.bad == 0,
              "window draws at VRAM 0 after front and back: one %d front %08x %08x back %08x %08x, %s", one, f_in,
              f_out, bk, s.v32(kWinB + 4 * 8), s.why);
        if (b->hw_set_scanout) b->hw_set_scanout(b, 0, false);
    }
    if (h2v) b->pipe_shader_destroy(b, h2v);
    if (h2f) b->pipe_shader_destroy(b, h2f);
    gpu::destroy(v2), gpu::destroy(f2), gpu::destroy(p2);
    b->pipe_shader_destroy(b, hvs);
    b->pipe_shader_destroy(b, hfs);
    gpu::destroy(vsh), gpu::destroy(fsh), gpu::destroy(prg);    CHECK(!std::strstr(d.status, "overflow") && !d.chan.lost, "pipe pushes within their reservations: %s", d.status);
}

// The staging and its report page fit one kDmaAlloc; a larger request leaves the driver without staging.
// Every vertex PipeFmt (VK 1.0 mandatory vertex buffer formats included) has a VERTEX_ARRAY_ATTRIB_FORMAT encoding
static void test_vtx_formats() {
    uint32_t missing = 0, first = 0;
    for (uint32_t f = 1; f < static_cast<uint32_t>(abi::PipeFmt::kCount); ++f) {
        uint32_t size, type;
        bool bgra;
        const auto pf = static_cast<abi::PipeFmt>(f);
        if (pf == abi::PipeFmt::kR11G11B10Float) continue; // not offered, vtx_code() refuses it
        if (gpu::pipe::fmt_is_vertex(pf) && !fb::nv::g80::vtx_code(pf, size, type, bgra) && !missing++) first = f;
    }
    CHECK(!missing, "vertex formats without a G80 encoding: %u, first %u", missing, first);
    // Mesa nv50 ATTRIB_FORMAT sizes 8 0x1d, 8_8 0x18, 16 0x1b, 16_16_16_16 0x03; types SNORM 1 UNORM 2 SINT 3 UINT 4
    struct Want {
        abi::PipeFmt f;
        uint32_t size, type;
    };
    const Want want[] = {{abi::PipeFmt::kR8Uint, 0x1d, 4},   {abi::PipeFmt::kR8Snorm, 0x1d, 1},
                         {abi::PipeFmt::kR8G8Sint, 0x18, 3}, {abi::PipeFmt::kR16Unorm, 0x1b, 2},
                         {abi::PipeFmt::kR16Sint, 0x1b, 3},  {abi::PipeFmt::kR16G16B16A16Uint, 0x03, 4}};
    for (const Want& w : want) {
        uint32_t size = 0, type = 0;
        bool bgra = true;
        const bool ok = fb::nv::g80::vtx_code(w.f, size, type, bgra);
        CHECK(ok && size == w.size && type == w.type && !bgra, "vertex format %u: size %02x type %u, expected %02x %u",
              static_cast<uint32_t>(w.f), size, type, w.size, w.type);
    }
}

static void test_stage_alloc() {
    Device d;
    // stage_alloc takes kernel-placed DMA memory: the chunk and its report page
    std::vector<uint8_t> mem(Staging::kChunkBytes + Staging::kReportBytes);
    fb::nv::Sys::any_cpu = mem.data(), fb::nv::Sys::any_phys = 0x7e000000, fb::nv::Sys::any_left = mem.size();
    stage_alloc(d);
    fb::nv::Sys::any_left = 0;
    CHECK(d.stage.bytes == 256u * 1024u && d.stage.report && d.stage.report_phys, "staging bytes %u report %p",
          d.stage.bytes, static_cast<void*>(const_cast<uint32_t*>(d.stage.report)));
}

// Compute through the pipe hooks, launches executed by the mock's G80 simulator
// Graphics storage buffers: R32UI buffer TICs at slots 16 + binding, TSC 0 bound for their fetches
static void test_gfx_sbuf(const Case& c) {
    namespace P = gpu::pipe;
    namespace S = gpu::shader;
    Sim s(kVram);
    FbDev* b = boot(s, c);
    if (!b || !b->pipe_draw) return;
    Device& d = dev(b);
    abi::PipeCaps caps{};
    b->pipe_caps(b, caps);
    CHECK(caps.max_gfx_storage_bufs == 16 && caps.max_storage_range == 1u << 29, "chipset %02x graphics storage caps %u %u",
          c.chipset, caps.max_gfx_storage_bufs, caps.max_storage_range);
    S::Module vs, fs;
    vs.stage = S::Stage::kVertex;
    vs.emit(S::Op::kMov, S::odst(vs.output(S::Sem::kPosition)), S::isrc(vs.input(S::Sem::kGeneric, 0)));
    fs.stage = S::Stage::kFragment;
    fs.sbuf(2, false);
    fs.emit(S::Op::kLdG, S::odst(fs.output(S::Sem::kColor, 0)), S::msrc(fs.imm_u(16, 0, 0, 0))).unit = 2;
    const char* err = nullptr;
    CHECK(S::validate(fs, &err), "storage buffer FP: %s", err ? err : "");
    P::Shader* hvs = b->pipe_shader_create(b, vs);
    P::Shader* hfs = b->pipe_shader_create(b, fs);
    CHECK(hvs && hfs, "chipset %02x storage buffer FP compiled", c.chipset);
    if (!hvs || !hfs) return;
    constexpr uint32_t kC = 20u << 20, kVb = 22u << 20, kSb = 24u << 20, kW = 64, kH = 32;
    const float verts[12] = {-1, -1, 0, 1, 3, -1, 0, 1, -1, 3, 0, 1};
    std::memcpy(&s.vram[kVb], verts, sizeof(verts));
    P::State st;
    st.ncolor = 1;
    P::Surface& c0 = st.color[0];
    c0.fmt = abi::PipeFmt::kR32G32B32A32Float, c0.width = kW, c0.height = kH, c0.pitch = kW * 16, c0.mem = {kC, kW * kH * 16};
    st.vp = {0, 0, kW, kH, 0, 1};
    st.vs = hvs, st.fs = hfs;
    st.vb[0] = {{kVb, sizeof(verts)}, 16, 0};
    st.nattrib = 1;
    st.attrib[0] = {0, 0, abi::PipeFmt::kR32G32B32A32Float, 0};
    P::Draw dr;
    dr.count = 3;
    const bool unbound = b->pipe_draw_supported(b, st, dr);
    st.gfx_sbuf[1][2] = {kSb, 80 * 1024};
    s.gr_tic.clear(), s.gr_tsc.clear();
    const bool ok = b->pipe_draw_supported(b, st, dr) && b->pipe_draw(b, st, dr);
    b->hw_wait_idle(b);
    const uint32_t fp = kStageFp << 8;
    const uint32_t bt = s.gr_tic.count(fp | 18) ? s.gr_tic[fp | 18] : 0, bs = s.gr_tsc.count(fp) ? s.gr_tsc[fp] : 0;
    uint32_t w[8] = {};
    const uint64_t at = d.accel->txc.vram + uint64_t{bt >> 9} * 32;
    for (uint32_t k = 0; k < 8; ++k) w[k] = s.v32(at + k * 4);
    P::Texture r32;
    r32.fmt = abi::PipeFmt::kR32Uint, r32.target = abi::PipeTexTarget::kBuffer;
    // ONE_D_BUFFER TIC (make_tic) of the 80 KiB range: 20480 texels
    CHECK(!unbound && ok && (bt & 1) && (bs & 1) && bs >> 12 == bt >> 9 && w[0] == fb::nv::g80::tic_format(r32) &&
              w[4] == 80 * 1024 / 4 && (w[2] & ~0xffu) == 0x40059000u && s.bad == 0,
          "chipset %02x storage buffer TIC: bind %08x tsc %08x, words %08x %08x %08x %08x, %s", c.chipset, bt, bs, w[0], w[1],
          w[2], w[4], s.why);
    b->pipe_shader_destroy(b, hvs);
    b->pipe_shader_destroy(b, hfs);
}

// Units only fetched take TIC slots 32..47 with TSC 0: units 0..13 sampled, 14 and 15 fetched, 16 and 17 sampled
// (move units 14 and 15 to fetch bindings 16 and 17, TIC 32 and 33), unit 18 fetched (binding 18, TIC 34)
static void test_fetch_units(const Case& c) {
    namespace P = gpu::pipe;
    namespace S = gpu::shader;
    Sim s(kVram);
    FbDev* b = boot(s, c);
    if (!b || !b->pipe_draw) return;
    Device& d = dev(b);
    abi::PipeCaps caps{};
    b->pipe_caps(b, caps);
    CHECK(caps.max_fs_units == 16 && caps.max_tex_bindings == 32, "chipset %02x texture binding caps %u %u", c.chipset,
          caps.max_fs_units, caps.max_tex_bindings);
    S::Module vs, fs;
    vs.stage = S::Stage::kVertex;
    vs.emit(S::Op::kMov, S::odst(vs.output(S::Sem::kPosition)), S::isrc(vs.input(S::Sem::kGeneric, 0)));
    fs.stage = S::Stage::kFragment;
    const uint32_t o = fs.output(S::Sem::kColor, 0), t = fs.temp(), acc = fs.temp(), uv = fs.imm_f(0.5f, 0.5f, 0, 0),
                   ic = fs.imm_u(1, 2, 0, 0);
    fs.emit(S::Op::kMov, S::rdst(acc), S::msrc(uv));
    for (uint8_t u = 0; u < 19; ++u) {
        const bool fetch = u == 14 || u == 15 || u == 18;
        fs.sampler(u, S::TexTarget::k2D);
        S::Inst& in = fetch ? fs.emit(S::Op::kTxf, S::rdst(t), S::msrc(ic), S::msrc(ic, S::swz_rep(3)))
                            : fs.emit(S::Op::kTex, S::rdst(t), S::msrc(uv));
        in.unit = u, in.target = S::TexTarget::k2D;
        fs.emit(S::Op::kAdd, S::rdst(acc), S::rsrc(acc), S::rsrc(t));
    }
    fs.emit(S::Op::kMov, S::odst(o), S::rsrc(acc));
    const char* err = nullptr;
    CHECK(S::validate(fs, &err), "19 unit FP: %s", err ? err : "");
    P::Shader* hvs = b->pipe_shader_create(b, vs);
    P::Shader* hfs = b->pipe_shader_create(b, fs);
    CHECK(hvs && hfs, "chipset %02x 19 unit FP compiled", c.chipset);
    if (!hvs || !hfs) return;
    constexpr uint32_t kC = 20u << 20, kVb = 22u << 20, kTx = 24u << 20, kW = 64, kH = 32;
    const float verts[12] = {-1, -1, 0, 1, 3, -1, 0, 1, -1, 3, 0, 1};
    std::memcpy(&s.vram[kVb], verts, sizeof(verts));
    P::State st;
    st.ncolor = 1;
    P::Surface& c0 = st.color[0];
    c0.fmt = abi::PipeFmt::kR32G32B32A32Float, c0.width = kW, c0.height = kH, c0.pitch = kW * 16, c0.mem = {kC, kW * kH * 16};
    st.vp = {0, 0, kW, kH, 0, 1};
    st.vs = hvs, st.fs = hfs;
    st.vb[0] = {{kVb, sizeof(verts)}, 16, 0};
    st.nattrib = 1;
    st.attrib[0] = {0, 0, abi::PipeFmt::kR32G32B32A32Float, 0};
    for (uint32_t u = 0; u < 19; ++u) { // width 16 + u tells the units apart
        P::TexBinding& tb = st.tex[1][u];
        tb.tex.fmt = abi::PipeFmt::kB8G8R8A8Unorm, tb.tex.width = 16 + u, tb.tex.height = 16;
        tb.tex.mem = {kTx + u * 0x10000, (16 + u) * 16 * 4};
        tb.samp.mip = abi::PipeMipFilter::kNone;
    }
    P::Draw dr;
    dr.count = 3;
    s.gr_tic.clear(), s.gr_tsc.clear();
    const bool ok = b->pipe_draw_supported(b, st, dr) && b->pipe_draw(b, st, dr);
    b->hw_wait_idle(b);
    const uint32_t fp = kStageFp << 8;
    auto width = [&](uint32_t slot) -> int {
        if (!s.gr_tic.count(fp | slot)) return -1;
        const uint64_t at = d.accel->txc.vram + uint64_t{s.gr_tic[fp | slot] >> 9} * 32;
        return static_cast<int>(s.v32(at + 16) & 0x3fffffff);
    };
    const int w0 = width(0), w14 = width(14), w15 = width(15), w32 = width(32), w33 = width(33), w34 = width(34);
    const bool tsc15 = s.gr_tsc.count(fp | 15) && s.gr_tsc[fp | 15] >> 12 == s.gr_tic[fp | 15] >> 9;
    const uint32_t lim = s.st3[0x13b4 + kStageFp * 4];
    CHECK(ok && w0 == 16 && w14 == 32 && w15 == 33 && w32 == 30 && w33 == 31 && w34 == 34 && tsc15 && lim == 0x64 && s.bad == 0,
          "chipset %02x fetch bindings: TIC 0 %d, 14 %d, 15 %d, 32 %d, 33 %d, 34 %d (16, 32, 33, 30, 31, 34), TSC 15 %d, "
          "TEX_LIMITS %x, %s", c.chipset, w0, w14, w15, w32, w33, w34, tsc15, lim, s.why);
    b->pipe_shader_destroy(b, hvs);
    b->pipe_shader_destroy(b, hfs);
}

// kS8Uint views (Texture::stencil) of a Z24S8 texture: G8R24 UINT reading G in R, then 0, 0, 1; caps report them
static void test_stencil_view(const Case& c) {
    namespace P = gpu::pipe;
    namespace S = gpu::shader;
    Sim s(kVram);
    FbDev* b = boot(s, c);
    if (!b || !b->pipe_draw) return;
    Device& d = dev(b);
    CHECK(b->pipe_fmt_caps(b, abi::PipeFmt::kS8Uint) == abi::kFmtCapTexture, "chipset %02x stencil view caps", c.chipset);
    S::Module vs, fs;
    vs.stage = S::Stage::kVertex;
    vs.emit(S::Op::kMov, S::odst(vs.output(S::Sem::kPosition)), S::isrc(vs.input(S::Sem::kGeneric, 0)));
    fs.stage = S::Stage::kFragment;
    const uint32_t o = fs.output(S::Sem::kColor, 0), t = fs.temp(), ic = fs.imm_u(1, 2, 0, 0);
    fs.sampler(0, S::TexTarget::k2D, S::TexRet::kUint);
    S::Inst& in = fs.emit(S::Op::kTxf, S::rdst(t), S::msrc(ic), S::msrc(ic, S::swz_rep(3)));
    in.unit = 0, in.target = S::TexTarget::k2D;
    fs.emit(S::Op::kU2F, S::odst(o), S::rsrc(t));
    P::Shader* hvs = b->pipe_shader_create(b, vs);
    P::Shader* hfs = b->pipe_shader_create(b, fs);
    CHECK(hvs && hfs, "chipset %02x stencil view FP compiled", c.chipset);
    if (!hvs || !hfs) return;
    constexpr uint32_t kC = 20u << 20, kVb = 22u << 20, kTx = 24u << 20, kW = 64, kH = 32;
    const float verts[12] = {-1, -1, 0, 1, 3, -1, 0, 1, -1, 3, 0, 1};
    std::memcpy(&s.vram[kVb], verts, sizeof(verts));
    P::State st;
    st.ncolor = 1;
    P::Surface& c0 = st.color[0];
    c0.fmt = abi::PipeFmt::kR32G32B32A32Float, c0.width = kW, c0.height = kH, c0.pitch = kW * 16, c0.mem = {kC, kW * kH * 16};
    st.vp = {0, 0, kW, kH, 0, 1};
    st.vs = hvs, st.fs = hfs;
    st.vb[0] = {{kVb, sizeof(verts)}, 16, 0};
    st.nattrib = 1;
    st.attrib[0] = {0, 0, abi::PipeFmt::kR32G32B32A32Float, 0};
    P::TexBinding& tb = st.tex[1][0];
    tb.tex.fmt = abi::PipeFmt::kZ24UnormS8Uint, tb.tex.width = tb.tex.height = 16, tb.tex.mem = {kTx, 16 * 16 * 4};
    tb.tex.stencil = true;
    tb.samp.mip = abi::PipeMipFilter::kNone;
    P::Draw dr;
    dr.count = 3;
    s.gr_tic.clear(), s.gr_tsc.clear();
    const bool ok = b->pipe_draw_supported(b, st, dr) && b->pipe_draw(b, st, dr);
    b->hw_wait_idle(b);
    const uint32_t fp = kStageFp << 8;
    const uint32_t w0 = s.gr_tic.count(fp) ? s.v32(d.accel->txc.vram + uint64_t{s.gr_tic[fp] >> 9} * 32) : 0;
    const uint32_t want = 0x0du | 4u * (1u << 6 | 1u << 9 | 1u << 12 | 1u << 15) | 3u << 18 | 6u << 27;
    CHECK(ok && w0 == want && s.bad == 0, "chipset %02x stencil view TIC word 0 %08x (%08x), %s", c.chipset, w0, want, s.why);
    b->pipe_shader_destroy(b, hvs);
    b->pipe_shader_destroy(b, hfs);
}

// Viewport arrays: the GP's viewport index (GP_VIEWPORT_ID_ENABLE, SEMANTIC_VIEWPORT), read by the FP, and the
// transform, depth range and scissor of index 1 (Mesa nv50_validate_viewport, nv50_validate_scissor)
static void test_viewports(const Case& c) {
    namespace P = gpu::pipe;
    namespace S = gpu::shader;
    Sim s(kVram);
    FbDev* b = boot(s, c);
    if (!b || !b->pipe_draw) return;
    abi::PipeCaps caps{};
    b->pipe_caps(b, caps);
    CHECK(caps.features2 & abi::kPipeFeat2MultiViewport, "chipset %02x multiple viewports", c.chipset);
    S::Module vs, gs, fs;
    vs.stage = S::Stage::kVertex;
    vs.emit(S::Op::kMov, S::odst(vs.output(S::Sem::kPosition)), S::isrc(vs.input(S::Sem::kGeneric, 0)));
    gs.stage = S::Stage::kGeometry;
    gs.gs_in = S::GsPrim::kTriangles, gs.gs_out = S::GsPrim::kTriangles, gs.gs_max_vertices = 3;
    const uint32_t gi = gs.input(S::Sem::kPosition), gp = gs.output(S::Sem::kPosition);
    const uint32_t gv = gs.output(S::Sem::kViewport, 0, 1), one = gs.imm_u(1, 0, 0, 0);
    for (uint32_t v = 0; v < 3; ++v) {
        gs.emit(S::Op::kMov, S::odst(gp), S::gsrc(v, gi));
        gs.emit(S::Op::kMov, S::odst(gv, 1), S::msrc(one));
        gs.emit(S::Op::kEmit, S::Dst{}, S::Src{});
    }
    fs.stage = S::Stage::kFragment;
    const uint32_t fv = fs.input(S::Sem::kViewport, 0, S::Interp::kFlat, 1), fo = fs.output(S::Sem::kColor, 0);
    fs.emit(S::Op::kU2F, S::odst(fo), S::isrc(fv, S::swz_rep(0)));
    P::Shader* hvs = b->pipe_shader_create(b, vs);
    P::Shader* hgs = b->pipe_shader_create(b, gs);
    P::Shader* hfs = b->pipe_shader_create(b, fs);
    CHECK(hvs && hgs && hfs, "chipset %02x viewport index programs compiled", c.chipset);
    if (!hvs || !hgs || !hfs) return;
    constexpr uint32_t kC = 20u << 20, kVb = 22u << 20, kW = 64, kH = 32;
    const float verts[12] = {-1, -1, 0, 1, 3, -1, 0, 1, -1, 3, 0, 1};
    std::memcpy(&s.vram[kVb], verts, sizeof(verts));
    P::State st;
    st.ncolor = 1;
    P::Surface& c0 = st.color[0];
    c0.fmt = abi::PipeFmt::kR32G32B32A32Float, c0.width = kW, c0.height = kH, c0.pitch = kW * 16, c0.mem = {kC, kW * kH * 16};
    st.vp = {0, 0, 32, 32, 0, 1};
    st.views = 2;
    st.more_views[0].vp = {32, 0, 32, 32, 0.25f, 0.75f};
    st.more_views[0].scissor_en = true, st.more_views[0].scissor = {40, 4, 8, 8};
    st.vs = hvs, st.gs = hgs, st.fs = hfs;
    st.vb[0] = {{kVb, sizeof(verts)}, 16, 0};
    st.nattrib = 1;
    st.attrib[0] = {0, 0, abi::PipeFmt::kR32G32B32A32Float, 0};
    P::Draw dr;
    dr.count = 3;
    const bool ok = b->pipe_draw_supported(b, st, dr) && b->pipe_draw(b, st, dr);
    b->hw_wait_idle(b);
    auto f = [](float x) { uint32_t u; std::memcpy(&u, &x, 4); return u; };
    const uint32_t sem = s.st3[0x0fd4];
    CHECK(ok && s.st3[0x1900] == 1 && sem && sem < s.st3[mGpResultMapSize] && s.st3[0x0a00 + 32] == f(16.0f) &&
              s.st3[0x0a0c + 32] == f(48.0f) && s.st3[0x0a08 + 32] == f(0.25f) && s.st3[0x0c08 + 16] == f(0.0f) &&
              s.st3[0x0c0c + 16] == f(1.0f) && s.st3[0x0e00 + 16] == 1 && s.st3[0x0e04 + 16] == (48u << 16 | 40) &&
              s.st3[0x0e08 + 16] == (12u << 16 | 4) && s.st3[0x0c00 + 16] == kW << 16 && s.bad == 0,
          "chipset %02x viewport 1: GP_VIEWPORT_ID_ENABLE %u SEMANTIC_VIEWPORT %u, scale %08x, scissor %08x %08x, %s",
          c.chipset, s.st3[0x1900], sem, s.st3[0x0a20], s.st3[0x0e14], s.st3[0x0e18], s.why);
    // DEPTH_RANGE discards fragment depth beyond it without depth clamping (G86 glsuite clamped_depth), clamps with it
    st.rs.flags |= abi::kPipeRsDepthClamp;
    const bool okc = b->pipe_draw(b, st, dr);
    b->hw_wait_idle(b);
    CHECK(okc && s.st3[0x0c08 + 16] == f(0.25f) && s.st3[0x0c0c + 16] == f(0.75f) && s.st3[0x0c08] == f(0.0f) &&
              s.st3[0x0c0c] == f(1.0f) && s.st3[0x193c] == 0x1098 && s.bad == 0,
          "chipset %02x depth clamp to the depth range: %08x %08x, view 0 %08x %08x, clip %08x, %s", c.chipset,
          s.st3[0x0c08 + 16], s.st3[0x0c0c + 16], s.st3[0x0c08], s.st3[0x0c0c], s.st3[0x193c], s.why);
    st.rs.flags &= ~abi::kPipeRsDepthClamp;
    // without a viewport index from the GP the selection is off again
    st.gs = nullptr, st.views = 1;
    const bool ok1 = b->pipe_draw(b, st, dr);
    b->hw_wait_idle(b);
    CHECK(ok1 && s.st3[0x1900] == 0 && s.bad == 0, "chipset %02x viewport index off without a GP: %u", c.chipset, s.st3[0x1900]);
    for (P::Shader* h : {hvs, hgs, hfs}) b->pipe_shader_destroy(b, h);
}

// Cull distances after the enabled clip distances in the eight hardware distances: CLIP_DISTANCE_ENABLE,
// CULL in CLIP_DISTANCE_MODE, the result map (Mesa nv50_program.c); a ninth distance is declined
static void test_cull(const Case& c) {
    namespace P = gpu::pipe;
    namespace S = gpu::shader;
    Sim s(kVram);
    FbDev* b = boot(s, c);
    if (!b || !b->pipe_draw) return;
    abi::PipeCaps caps{};
    b->pipe_caps(b, caps);
    CHECK(caps.features2 & abi::kPipeFeat2CullDistance, "chipset %02x cull distances", c.chipset);
    auto vs_with = [](S::Module& vs, uint8_t clip, uint8_t cull1) {
        vs.stage = S::Stage::kVertex;
        const uint32_t in = vs.input(S::Sem::kGeneric, 0), one = vs.imm_f(1, 1, 1, 1);
        vs.emit(S::Op::kMov, S::odst(vs.output(S::Sem::kPosition)), S::isrc(in));
        vs.emit(S::Op::kMov, S::odst(vs.output(S::Sem::kClipDist, 0, clip), clip), S::msrc(one));
        vs.emit(S::Op::kMov, S::odst(vs.output(S::Sem::kCullDist, 0), 0xf), S::isrc(in, S::swz_rep(0)));
        vs.emit(S::Op::kMov, S::odst(vs.output(S::Sem::kCullDist, 1, cull1), cull1), S::isrc(in, S::swz_rep(1)));
    };
    S::Module vs, vs9, fs;
    vs_with(vs, 0x7, 0x1);
    vs_with(vs9, 0xf, 0x1);
    fs.stage = S::Stage::kFragment;
    fs.emit(S::Op::kMov, S::odst(fs.output(S::Sem::kColor, 0)), S::msrc(fs.imm_f(1, 0, 0, 1)));
    P::Shader* hvs = b->pipe_shader_create(b, vs);
    P::Shader* hvs9 = b->pipe_shader_create(b, vs9);
    P::Shader* hfs = b->pipe_shader_create(b, fs);
    CHECK(hvs && hvs9 && hfs, "chipset %02x cull distance programs compiled", c.chipset);
    if (!hvs || !hvs9 || !hfs) return;
    constexpr uint32_t kC = 20u << 20, kVb = 22u << 20, kW = 64, kH = 32;
    const float verts[12] = {-1, -1, 0, 1, 3, -1, 0, 1, -1, 3, 0, 1};
    std::memcpy(&s.vram[kVb], verts, sizeof(verts));
    P::State st;
    st.ncolor = 1;
    P::Surface& c0 = st.color[0];
    c0.fmt = abi::PipeFmt::kR8G8B8A8Unorm, c0.width = kW, c0.height = kH, c0.pitch = kW * 4, c0.mem = {kC, kW * kH * 4};
    st.vp = {0, 0, kW, kH, 0, 1};
    st.rs.clip_mask = 0x7;
    st.vs = hvs, st.fs = hfs;
    st.vb[0] = {{kVb, sizeof(verts)}, 16, 0};
    st.nattrib = 1;
    st.attrib[0] = {0, 0, abi::PipeFmt::kR32G32B32A32Float, 0};
    P::Draw dr;
    dr.count = 3;
    const bool ok = b->pipe_draw_supported(b, st, dr) && b->pipe_draw(b, st, dr);
    b->hw_wait_idle(b);
    CHECK(ok && s.st3[0x1510] == 0xff && s.st3[0x1940] == 0x11111000u && (s.st3[0x1908] >> 8 & 0xff) == 8 && s.bad == 0,
          "chipset %02x 3 clip + 5 cull: CLIP_DISTANCE_ENABLE %02x MODE %08x, %u distances linked, %s", c.chipset,
          s.st3[0x1510], s.st3[0x1940], s.st3[0x1908] >> 8 & 0xff, s.why);
    st.rs.clip_mask = 0xf, st.vs = hvs9;
    CHECK(!b->pipe_draw_supported(b, st, dr), "chipset %02x 4 clip + 5 cull distances declined", c.chipset);
    st.rs.clip_mask = 0, st.vs = hvs;
    const bool ok2 = b->pipe_draw(b, st, dr);
    b->hw_wait_idle(b);
    CHECK(ok2 && s.st3[0x1510] == 0x1f && s.st3[0x1940] == 0x00011111u && s.bad == 0,
          "chipset %02x 5 cull distances alone: ENABLE %02x MODE %08x", c.chipset, s.st3[0x1510], s.st3[0x1940]);
    for (P::Shader* h : {hvs, hvs9, hfs}) b->pipe_shader_destroy(b, h);
}

// Draws without targets (Vulkan subpasses without attachments): RT_CONTROL 0, no zeta, the 8192 window and
// MULTISAMPLE_MODE of State::empty_samples
static void test_no_targets(const Case& c) {
    namespace P = gpu::pipe;
    namespace S = gpu::shader;
    Sim s(kVram);
    FbDev* b = boot(s, c);
    if (!b || !b->pipe_draw) return;
    S::Module vs, fs;
    vs.stage = S::Stage::kVertex;
    vs.emit(S::Op::kMov, S::odst(vs.output(S::Sem::kPosition)), S::isrc(vs.input(S::Sem::kGeneric, 0)));
    fs.stage = S::Stage::kFragment;
    fs.emit(S::Op::kMov, S::odst(fs.output(S::Sem::kColor, 0)), S::msrc(fs.imm_f(1, 0, 0, 1)));
    P::Shader* hvs = b->pipe_shader_create(b, vs);
    P::Shader* hfs = b->pipe_shader_create(b, fs);
    if (!hvs || !hfs) return;
    constexpr uint32_t kVb = 22u << 20;
    const float verts[12] = {-1, -1, 0, 1, 3, -1, 0, 1, -1, 3, 0, 1};
    std::memcpy(&s.vram[kVb], verts, sizeof(verts));
    P::State st;
    st.vp = {0, 0, 16, 16, 0, 1};
    st.vs = hvs, st.fs = hfs;
    st.vb[0] = {{kVb, sizeof(verts)}, 16, 0};
    st.nattrib = 1;
    st.attrib[0] = {0, 0, abi::PipeFmt::kR32G32B32A32Float, 0};
    P::Draw dr;
    dr.count = 3;
    for (uint32_t n : {1u, 4u}) {
        st.empty_samples = n;
        P::Query* q = b->pipe_query_create(b, abi::PipeQueryType::kSamplesPassed, 0);
        st.count_samples = true, st.ms.mask = ~0u;
        const bool ok = q && b->pipe_draw_supported(b, st, dr) && b->pipe_query_begin(b, q) && b->pipe_draw(b, st, dr) &&
                        b->pipe_query_end(b, q);
        if (q) b->pipe_query_destroy(b, q);
        b->hw_wait_idle(b);
        // a counted 4x draw gets a 32x32-sample counting zeta
        CHECK(ok && (s.st3[0x121c] & 0xf) == 0 && s.st3[0x1538] == (n == 4 ? 1u : 0u) &&
                  (n != 4 || (s.st3[0x1228] == 32 && s.st3[0x122c] == 32)) && s.st3[0x0ff4] == 16u << 16 &&
                  s.st3[0x15d0] == (n == 4 ? 2u : 0u) && s.bad == 0,
              "chipset %02x draw without targets, %u samples: RT_CONTROL %08x ZETA_ENABLE %u ZETA_HORIZ %ux%u SCREEN_SCISSOR "
              "%08x MS_MODE %u, %s",
              c.chipset, n, s.st3[0x121c], s.st3[0x1538], s.st3[0x1228], s.st3[0x122c], s.st3[0x0ff4], s.st3[0x15d0], s.why);
    }
    b->pipe_shader_destroy(b, hvs);
    b->pipe_shader_destroy(b, hfs);
}

// TEX_CACHE_CTL invalidates the texture cache before a draw only after texels may have changed (Mesa nv50:
// GPU_WRITING resources, barriers): render to texture, clears, uploads, blits, compute, stream output, fixed function
static void test_tex_cache(const Case& c) {
    namespace P = gpu::pipe;
    namespace S = gpu::shader;
    Sim s(kVram);
    FbDev* b = boot(s, c);
    if (!b || !b->pipe_draw || !b->pipe_dispatch) return;
    Device& d = dev(b);
    // fences only: hw_wait_idle lets the CPU write anywhere, which invalidates as well
    auto sync = [&] { (void)fence_wait(d, fence_emit(d)); };
    S::Module vs, fs, fs0;
    vs.stage = S::Stage::kVertex;
    vs.emit(S::Op::kMov, S::odst(vs.output(S::Sem::kPosition)), S::isrc(vs.input(S::Sem::kGeneric, 0)));
    fs.stage = S::Stage::kFragment;
    {
        const uint32_t t = fs.temp();
        fs.sampler(0, S::TexTarget::k2D);
        S::Inst& in = fs.emit(S::Op::kTex, S::rdst(t), S::msrc(fs.imm_f(0.5f, 0.5f, 0, 0)));
        in.unit = 0, in.target = S::TexTarget::k2D;
        fs.emit(S::Op::kMov, S::odst(fs.output(S::Sem::kColor, 0)), S::rsrc(t));
    }
    fs0.stage = S::Stage::kFragment;
    fs0.emit(S::Op::kMov, S::odst(fs0.output(S::Sem::kColor, 0)), S::msrc(fs0.imm_f(1, 0, 0, 1)));
    P::Shader* hvs = b->pipe_shader_create(b, vs);
    P::Shader* hfs = b->pipe_shader_create(b, fs);
    P::Shader* hfs0 = b->pipe_shader_create(b, fs0);
    CHECK(hvs && hfs && hfs0, "chipset %02x texture cache programs", c.chipset);
    if (!hvs || !hfs || !hfs0) return;
    constexpr uint32_t kC = 20u << 20, kC2 = 21u << 20, kVb = 22u << 20, kTx = 24u << 20, kSrc = 25u << 20, kW = 16;
    const float verts[12] = {-1, -1, 0, 1, 3, -1, 0, 1, -1, 3, 0, 1};
    std::memcpy(&s.vram[kVb], verts, sizeof(verts));
    auto surf = [](uint32_t at) {
        P::Surface sf;
        sf.fmt = abi::PipeFmt::kB8G8R8A8Unorm, sf.width = sf.height = kW, sf.pitch = kW * 4, sf.mem = {at, kW * kW * 4};
        return sf;
    };
    P::State sa; // samples kTx into kC
    sa.ncolor = 1, sa.color[0] = surf(kC);
    sa.vp = {0, 0, kW, kW, 0, 1};
    sa.vs = hvs, sa.fs = hfs;
    sa.vb[0] = {{kVb, sizeof(verts)}, 16, 0};
    sa.nattrib = 1;
    sa.attrib[0] = {0, 0, abi::PipeFmt::kR32G32B32A32Float, 0};
    P::TexBinding& tb = sa.tex[1][0];
    tb.tex.fmt = abi::PipeFmt::kB8G8R8A8Unorm, tb.tex.width = tb.tex.height = kW, tb.tex.mem = {kTx, kW * kW * 4};
    tb.samp.mip = abi::PipeMipFilter::kNone;
    P::State sw = sa; // renders without textures into `to`
    sw.fs = hfs0;
    sw.tex[1][0] = {};
    P::Draw dr;
    dr.count = 3;
    auto draw = [&](const P::State& st) {
        P::State t = st;
        const bool ok = b->pipe_draw(b, t, dr);
        sync();
        return ok;
    };
    // invalidates of a draw sampling kTx after `write`
    auto after = [&](const char* what, bool expect, auto write) {
        const bool wok = write();
        const uint32_t n0 = s.tex_inval;
        const bool ok = draw(sa);
        const uint32_t n = s.tex_inval - n0;
        CHECK(wok && ok && n == (expect ? 1u : 0u) && s.bad == 0, "chipset %02x texture cache after %s: %u invalidates (%u), %s",
              c.chipset, what, n, expect ? 1u : 0u, s.why);
    };
    after("the first draw", true, [] { return true; });
    after("an unchanged draw", false, [] { return true; });
    after("a draw into another target", false, [&] {
        sw.color[0] = surf(kC2);
        return draw(sw);
    });
    after("a draw into the texture", true, [&] {
        sw.color[0] = surf(kTx);
        return draw(sw);
    });
    after("a clear of the texture", true, [&] {
        P::State sc = sw;
        sc.color[0] = surf(kTx);
        P::Clear cl;
        cl.mask = abi::kPipeClearColor | abi::kPipeClearNoMasks;
        const bool ok = b->pipe_clear(b, sc, cl);
        sync();
        return ok;
    });
    after("an upload", true, [&] {
        const uint32_t texels[16] = {};
        return b->pipe_write(b, kTx + 64, texels, sizeof(texels));
    });
    after("a blit", true, [&] {
        const bool ok = b->pipe_blit(b, surf(kTx), {0, 0, kW, kW}, surf(kSrc), {0, 0, kW, kW}, abi::PipeFilter::kNearest,
                                     false, false);
        sync();
        return ok;
    });
    after("stream output", true, [&] {
        const P::StreamDecl decl[1] = {{gpu::shader::Sem::kPosition, 0, 0, 4, 0, 0}};
        P::State so = sw;
        so.color[0] = surf(kC2);
        so.so.nbuf = 1, so.so.ndecl = 1, so.so.decl = decl;
        so.so.buf[0] = {{kTx, 3 * 16}, 16};
        return draw(so);
    });
    after("a dispatch", true, [&] {
        S::Module m;
        m.stage = S::Stage::kCompute;
        m.local_size[0] = 1;
        m.sbuf(0, true);
        const uint32_t z = m.imm_u(0, 0, 0, 0);
        m.emit(S::Op::kStG, S::Dst{S::File::kNone, 1, false, 0, 0, S::kNoRel}, S::msrc(z), S::msrc(z)).unit = 0;
        P::Shader* hc = b->pipe_shader_create(b, m);
        if (!hc) return false;
        P::State st;
        st.cs = hc, st.cs_ir = &m;
        st.sbuf[0] = {kC2, 16};
        P::Dispatch dp;
        dp.groups[0] = dp.groups[1] = dp.groups[2] = 1;
        const bool ok = b->pipe_dispatch(b, st, dp);
        sync();
        b->pipe_shader_destroy(b, hc);
        return ok;
    });
    after("CPU access after hw_wait_idle", true, [&] {
        b->hw_wait_idle(b);
        return true;
    });
    after("an unchanged draw again", false, [] { return true; });
    // texture barrier (kPipeFeat2TargetReads): a draw sampling what the draw just before rendered, no fence between,
    // waits for it with SERIALIZE before the invalidate (Mesa nv50_texture_barrier)
    {
        sw.color[0] = surf(kTx);
        P::State t = sw;
        const bool wok = b->pipe_draw(b, t, dr);
        const uint32_t n0 = s.tex_inval, e0 = s.tex_inval_early;
        t = sa;
        const bool ok = b->pipe_draw(b, t, dr);
        sync();
        CHECK(wok && ok && s.tex_inval - n0 == 1u && s.tex_inval_early == e0 && s.bad == 0,
              "chipset %02x texture barrier: %u invalidates, %u before the draw rendering the texels finished, %s",
              c.chipset, s.tex_inval - n0, s.tex_inval_early - e0, s.why);
    }
    b->pipe_shader_destroy(b, hvs);
    b->pipe_shader_destroy(b, hfs);
    b->pipe_shader_destroy(b, hfs0);
}

// Blending into 16-bit normalized and 8-bit snorm targets, which G80 renders unblended: the draw blends into an RGBA32F
// shadow copied in before and converted back after it; unblended draws and blendable formats draw directly
// Antialiased lines: quads from the line geometry program with the coverage fragment variant, the hardware
// LINE_SMOOTH for stippled strips; the variant and geometry programs are built once and freed with their shaders
static void test_line_aa(const Case& c) {
    namespace P = gpu::pipe;
    namespace S = gpu::shader;
    Sim s(kVram);
    FbDev* b = boot(s, c);
    if (!b || !b->pipe_draw) return;
    S::Module vs, fs;
    vs.stage = S::Stage::kVertex;
    vs.emit(S::Op::kMov, S::odst(vs.output(S::Sem::kPosition)), S::isrc(vs.input(S::Sem::kGeneric, 0)));
    vs.emit(S::Op::kMov, S::odst(vs.output(S::Sem::kColor, 0)), S::isrc(vs.input(S::Sem::kGeneric, 0)));
    fs.stage = S::Stage::kFragment;
    fs.emit(S::Op::kMov, S::odst(fs.output(S::Sem::kColor, 0)), S::isrc(fs.input(S::Sem::kColor, 0)));
    P::Shader* hvs = b->pipe_shader_create(b, vs);
    P::Shader* hfs = b->pipe_shader_create(b, fs);
    if (!hvs || !hfs) return;
    constexpr uint32_t kC = 20u << 20, kVb = 22u << 20, kW = 64;
    const float verts[12] = {-0.5f, 0, 0, 1, 0.5f, 0.25f, 0, 1, 0.5f, -0.5f, 0, 1};
    std::memcpy(&s.vram[kVb], verts, sizeof(verts));
    P::State st;
    st.ncolor = 1;
    P::Surface& c0 = st.color[0];
    c0.fmt = abi::PipeFmt::kR8G8B8A8Unorm, c0.width = c0.height = kW, c0.pitch = kW * 4, c0.mem = {kC, kW * kW * 4};
    st.vp = {0, 0, kW, kW, 0, 1};
    st.vs = hvs, st.fs = hfs, st.fs_ir = &fs;
    st.vb[0] = {{kVb, sizeof(verts)}, 16, 0};
    st.nattrib = 1;
    st.attrib[0] = {0, 0, abi::PipeFmt::kR32G32B32A32Float, 0};
    st.rs.flags |= abi::kPipeRsLineSmooth | abi::kPipeRsTwoSide, st.rs.line_width = 3.0f, st.rs.cull = abi::PipeCull::kBack;
    st.blend[0].enable = true;
    st.blend[0].src_rgb = st.blend[0].src_a = abi::PipeBlendFactor::kSrcAlpha;
    st.blend[0].dst_rgb = st.blend[0].dst_a = abi::PipeBlendFactor::kOne;
    P::Draw dr;
    dr.prim = abi::PipePrim::kLineStrip, dr.count = 3;
    auto sim_ok = [&] { return s.bad == 0 || !std::strcmp(s.why, "draw primitive/count"); }; // the Sim draws triangles only
    const Prog& vp = *reinterpret_cast<const Prog*>(hvs);
    const Prog& fp = *reinterpret_cast<const Prog*>(hfs);
    for (uint32_t pass = 0; pass < 2; ++pass) {
        const uint32_t g0 = s.gp_draws;
        s.bad = 0;
        const bool ok = b->pipe_draw_supported(b, st, dr) && b->pipe_draw(b, st, dr);
        b->hw_wait_idle(b);
        const Prog* v = fp.variants.size() == 1 ? fp.variants[0] : nullptr;
        CHECK(ok && sim_ok() && s.gp_draws == g0 + 1 && s.st3[mGpEnable] == 1 && s.st3[mLineSmooth] == 0 && s.st3[mCullEnable] == 0 && s.st3[mTwoSide] == 0 &&
                  vp.line_gs.size() == 1 && vp.line_gs[0].gs->line_cb == 1 && v && v->variant_key == (kVariantLineAa | 1u << 16) &&
                  v->line_cb == 1,
              "chipset %02x smooth line strip as quads (pass %u): gp draws %u, GP %u, LINE_SMOOTH %u, %zu geometry / %zu fragment variants, %s",
              c.chipset, pass, s.gp_draws - g0, s.st3[mGpEnable], s.st3[mLineSmooth], vp.line_gs.size(), fp.variants.size(), s.why);
    }
    // stippled strips keep the hardware LINE_SMOOTH and stipple; stippled independent lines take the quads
    st.rs.flags |= abi::kPipeRsLineStipple, st.rs.line_factor = 8, st.rs.line_pattern = 0x5555;
    s.bad = 0;
    const bool ok2 = b->pipe_draw(b, st, dr);
    b->hw_wait_idle(b);
    CHECK(ok2 && sim_ok() && s.st3[mGpEnable] == 0 && s.st3[mLineSmooth] == 1, "chipset %02x stippled smooth strip on LINE_SMOOTH: GP %u, %u, %s",
          c.chipset, s.st3[mGpEnable], s.st3[mLineSmooth], s.why);
    dr.prim = abi::PipePrim::kLines, dr.count = 2;
    s.bad = 0;
    const bool ok3 = b->pipe_draw(b, st, dr);
    b->hw_wait_idle(b);
    CHECK(ok3 && sim_ok() && s.st3[mGpEnable] == 1 && s.st3[mLineSmooth] == 0 && vp.line_gs.size() == 1,
          "chipset %02x stippled smooth lines as quads: GP %u, %s", c.chipset, s.st3[mGpEnable], s.why);
    // multisampling replaces smoothing
    st.rs.flags |= abi::kPipeRsMultisample;
    st.color[0].samples = 4;
    const bool ms = b->pipe_draw_supported(b, st, dr) && b->pipe_draw(b, st, dr);
    b->hw_wait_idle(b);
    CHECK(!ms || s.st3[mGpEnable] == 0, "chipset %02x multisampled smooth lines without quads", c.chipset);
    b->pipe_shader_destroy(b, hvs);
    b->pipe_shader_destroy(b, hfs);
}

static void test_blend_shadow(const Case& c) {
    namespace P = gpu::pipe;
    namespace S = gpu::shader;
    Sim s(kVram);
    FbDev* b = boot(s, c);
    if (!b || !b->pipe_draw) return;
    Device& d = dev(b);
    S::Module vs, fs;
    vs.stage = S::Stage::kVertex;
    vs.emit(S::Op::kMov, S::odst(vs.output(S::Sem::kPosition)), S::isrc(vs.input(S::Sem::kGeneric, 0)));
    fs.stage = S::Stage::kFragment;
    fs.emit(S::Op::kMov, S::odst(fs.output(S::Sem::kColor, 0)), S::msrc(fs.imm_f(0.5f, 0.25f, 0, 0.5f)));
    P::Shader* hvs = b->pipe_shader_create(b, vs);
    P::Shader* hfs = b->pipe_shader_create(b, fs);
    if (!hvs || !hfs) return;
    constexpr uint32_t kC = 20u << 20, kVb = 22u << 20, kW = 16;
    const float verts[12] = {-1, -1, 0, 1, 3, -1, 0, 1, -1, 3, 0, 1};
    std::memcpy(&s.vram[kVb], verts, sizeof(verts));
    const uint32_t f32 = fb::nv::g80::rt_fmt(abi::PipeFmt::kR32G32B32A32Float);
    // the Sim rasterizes 4-byte and RGBA32F targets only: other formats count as "RT format" there
    auto sim_ok = [&] { return s.bad == 0 || !std::strcmp(s.why, "RT format"); };
    for (const abi::PipeFmt f : {abi::PipeFmt::kR16G16B16A16Unorm, abi::PipeFmt::kR8G8B8A8Snorm, abi::PipeFmt::kR16Unorm,
                                 abi::PipeFmt::kR8G8B8A8Unorm}) {
        const P::FmtInfo& fi = P::fmt_info(f);
        const bool shadow = fi.kind == P::kSnorm || fi.bytes / fi.comps == 2;
        CHECK(b->pipe_fmt_caps(b, f) & abi::kFmtCapBlend, "chipset %02x format %u reports blending", c.chipset, static_cast<unsigned>(f));
        P::State st;
        st.ncolor = 1;
        P::Surface& t = st.color[0];
        t.fmt = f, t.width = t.height = kW, t.pitch = (kW * fi.bytes + 63) & ~63u, t.mem = {kC, t.pitch * kW};
        st.vp = {0, 0, kW, kW, 0, 1};
        st.vs = hvs, st.fs = hfs, st.fs_ir = &fs;
        st.vb[0] = {{kVb, sizeof(verts)}, 16, 0};
        st.nattrib = 1;
        st.attrib[0] = {0, 0, abi::PipeFmt::kR32G32B32A32Float, 0};
        st.blend[0].enable = true;
        st.blend[0].src_rgb = st.blend[0].src_a = abi::PipeBlendFactor::kSrcAlpha;
        st.blend[0].dst_rgb = st.blend[0].dst_a = abi::PipeBlendFactor::kOneMinusSrcAlpha;
        st.blend_color[0] = 2.0f, st.blend_color[1] = -1.0f;
        P::Draw dr;
        dr.count = 3;
        s.begins.clear(), s.bad = 0;
        const bool ok = b->pipe_draw_supported(b, st, dr) && b->pipe_draw(b, st, dr);
        (void)fence_wait(d, fence_emit(d));
        const uint32_t rt = fb::nv::g80::rt_fmt(f), n = static_cast<uint32_t>(s.begins.size());
        bool seq = n == (shadow ? 3u : 1u);
        const float lo = fi.kind == P::kSnorm ? -1.0f : 0.0f;
        if (seq && shadow) { // copy in, blended draw on the shadow with clamped constant, copy back
            const auto &in = s.begins[0], &dw = s.begins[1], &out = s.begins[2];
            float r, g;
            std::memcpy(&r, &dw[3], 4), std::memcpy(&g, &dw[4], 4);
            seq = in[0] == f32 && in[1] == 0 && dw[0] == f32 && dw[1] == 1 && r == 1.0f && g == lo &&
                  dw[2] == (fi.kind == P::kUnorm ? 0x11111111u : 0u) && out[0] == rt && out[1] == 0 &&
                  in[5] == kW << 16 && in[6] == kW << 16 && out[5] == kW << 16 && out[6] == kW << 16;
        } else if (seq) {
            seq = s.begins[0][0] == rt && s.begins[0][1] == 1;
        }
        CHECK(ok && seq && sim_ok(), "chipset %02x blend into format %u: %u draws, shadow %d, %s", c.chipset,
              static_cast<unsigned>(f), n, shadow, s.why);
        // snorm sources clamp to [-1, 1] before blending (GL 4.6 section 17.3.6.1): a program variant clamps them
        const Prog& base = *reinterpret_cast<const Prog*>(hfs);
        if (fi.kind == P::kSnorm)
            CHECK(base.variants.size() == 1 && base.variants[0]->variant_key == (0x100u | 1u << 16) &&
                      base.variants[0]->p.insns > base.p.insns,
                  "chipset %02x snorm blend shadow with a clamping program: %zu variants", c.chipset, base.variants.size());
        // the copies cover the viewport window only: the scissor within the viewport
        if (shadow) {
            st.scissor_en = true, st.scissor = {4, 2, 20, 6};
            st.vp = {1, 0, 9, kW, 0, 1};
            s.begins.clear(), s.bad = 0;
            const bool ok3 = b->pipe_draw(b, st, dr);
            (void)fence_wait(d, fence_emit(d));
            const bool win = s.begins.size() == 3 && s.begins[0][5] == (10u << 16 | 4) && s.begins[0][6] == (8u << 16 | 2) &&
                             s.begins[2][5] == (10u << 16 | 4) && s.begins[2][6] == (8u << 16 | 2);
            CHECK(ok3 && win && sim_ok(), "chipset %02x blend shadow window of format %u: %zu draws, %08x %08x", c.chipset,
                  static_cast<unsigned>(f), s.begins.size(), s.begins.empty() ? 0u : s.begins[0][5], s.begins.empty() ? 0u : s.begins[0][6]);
            st.scissor_en = false, st.vp = {0, 0, kW, kW, 0, 1};
        }
        // without blending the target is drawn directly
        st.blend[0].enable = false;
        s.begins.clear(), s.bad = 0;
        const bool ok2 = b->pipe_draw(b, st, dr);
        (void)fence_wait(d, fence_emit(d));
        CHECK(ok2 && s.begins.size() == 1 && s.begins[0][0] == rt && sim_ok(), "chipset %02x unblended format %u: %zu draws, %s",
              c.chipset, static_cast<unsigned>(f), s.begins.size(), s.why);
    }
    // fbo-blending-snorm: GL_RGBA8_SNORM texture level 0 in the driver layout as the target, drawn unblended and
    // then blended (ONE_MINUS_SRC_COLOR, ONE): the blended draw goes through the shadow like a pitch target
    {
        P::Texture tx;
        tx.fmt = abi::PipeFmt::kR8G8B8A8Snorm, tx.target = abi::PipeTexTarget::k2D, tx.width = tx.height = kW, tx.depth = 1;
        tx.levels = 1;
        const uint64_t bytes = b->pipe_tex_size ? b->pipe_tex_size(b, tx) : 0;
        P::State st;
        st.ncolor = 1;
        P::Surface& t = st.color[0];
        t.fmt = tx.fmt, t.target = tx.target, t.width = t.height = t.tex_width = t.tex_height = kW, t.depth = 1, t.levels = 1;
        t.mem = {kC, bytes};
        st.vp = {0, 0, kW, kW, 0, 1};
        st.vs = hvs, st.fs = hfs, st.fs_ir = &fs;
        st.vb[0] = {{kVb, sizeof(verts)}, 16, 0};
        st.nattrib = 1;
        st.attrib[0] = {0, 0, abi::PipeFmt::kR32G32B32A32Float, 0};
        P::Draw dr;
        dr.count = 3;
        s.begins.clear(), s.bad = 0;
        const bool ok0 = bytes && b->pipe_draw_supported(b, st, dr) && b->pipe_draw(b, st, dr);
        st.blend[0].enable = true;
        st.blend[0].src_rgb = st.blend[0].src_a = abi::PipeBlendFactor::kOneMinusSrcColor;
        st.blend[0].dst_rgb = st.blend[0].dst_a = abi::PipeBlendFactor::kOne;
        b->pipe_reason = nullptr;
        const bool ok1 = ok0 && b->pipe_draw_supported(b, st, dr) && b->pipe_draw(b, st, dr);
        (void)fence_wait(d, fence_emit(d));
        const uint32_t rt = fb::nv::g80::rt_fmt(tx.fmt), n = static_cast<uint32_t>(s.begins.size());
        const bool seq = n == 4 && s.begins[0][0] == rt && s.begins[0][1] == 0 && s.begins[1][0] == f32 && s.begins[1][1] == 0 &&
                         s.begins[2][0] == f32 && s.begins[2][1] == 1 && s.begins[3][0] == rt && s.begins[3][1] == 0;
        CHECK(ok1 && seq && sim_ok(), "chipset %02x blend into a driver-layout snorm level: %d %d, %u draws, %s %s", c.chipset, ok0,
              ok1, n, s.why, b->pipe_reason ? b->pipe_reason : "");
    }
    b->pipe_shader_destroy(b, hvs);
    b->pipe_shader_destroy(b, hfs);
}

static void test_compute(const Case& c) {
    namespace P = gpu::pipe;
    namespace S = gpu::shader;
    Sim s(kVram);
    FbDev* b = boot(s, c);
    if (!b || !b->pipe_dispatch) {
        CHECK(false, "chipset %02x compute hook", c.chipset);
        return;
    }
    abi::PipeCaps caps{};
    b->pipe_caps(b, caps);
    CHECK((caps.features & abi::kPipeFeatCompute) && caps.max_cs_threads == 512 && caps.max_cs_shared == 16384 &&
              caps.max_cs_storage_bufs == 7 && caps.max_cs_images == 7, "chipset %02x compute caps", c.chipset);
    auto in_of = [](S::Module& m, S::Sem sem) {
        for (uint32_t i = 0; i < m.inputs.size(); ++i)
            if (m.inputs[i].sem == sem) return i;
        return m.input(sem, 0, S::Interp::kSmooth, sem == S::Sem::kLocalIndex ? 1 : 7);
    };
    auto rx = [](uint32_t t, uint8_t k = 0) { return S::rsrc(t, S::swz_rep(k)); };
    auto none = [](uint8_t mask) { return S::Dst{S::File::kNone, mask, false, 0, 0, S::kNoRel}; };

    // ids: per invocation (local id, local index, group id, global x + 1000 y) and an atomic sum of c[1].x
    S::Module a;
    a.stage = S::Stage::kCompute;
    a.local_size[0] = 8, a.local_size[1] = 2;
    a.cbuf(0, 1), a.sbuf(0, true), a.sbuf(1, true);
    {
        const uint32_t li = in_of(a, S::Sem::kLocalIndex), lid = in_of(a, S::Sem::kLocalId), g = in_of(a, S::Sem::kGroupId);
        const uint32_t n = in_of(a, S::Sem::kNumGroups), gid = in_of(a, S::Sem::kGlobalId);
        const uint32_t t = a.temp(), v = a.temp(), k = a.imm_u(16, 8, 1000, 0), sh = a.imm_u(8, 16, 4, 0);
        a.emit(S::Op::kIMul, S::rdst(t, 1), S::isrc(g, S::swz_rep(2)), S::isrc(n, S::swz_rep(1)));
        a.emit(S::Op::kIAdd, S::rdst(t, 1), rx(t), S::isrc(g, S::swz_rep(1)));
        a.emit(S::Op::kIMul, S::rdst(t, 1), rx(t), S::isrc(n, S::swz_rep(0)));
        a.emit(S::Op::kIAdd, S::rdst(t, 1), rx(t), S::isrc(g, S::swz_rep(0)));
        a.emit(S::Op::kIMul, S::rdst(t, 1), rx(t), S::msrc(k, S::swz_rep(0)));
        a.emit(S::Op::kIAdd, S::rdst(t, 1), rx(t), S::isrc(li, S::swz_rep(0)));
        a.emit(S::Op::kShl, S::rdst(t, 2), rx(t), S::msrc(sh, S::swz_rep(2)));
        for (int pass = 0; pass < 2; ++pass) { // .x = c.x | c.y << 8 | c.z << 16 of local id, then of group id
            const uint32_t src = pass ? g : lid;
            a.emit(S::Op::kShl, S::rdst(v, 2), S::isrc(src, S::swz_rep(1)), S::msrc(sh, S::swz_rep(0)));
            a.emit(S::Op::kShl, S::rdst(v, 4), S::isrc(src, S::swz_rep(2)), S::msrc(sh, S::swz_rep(1)));
            a.emit(S::Op::kOr, S::rdst(v, 2), rx(v, 1), rx(v, 2));
            a.emit(S::Op::kOr, S::rdst(v, pass ? 4 : 1), S::isrc(src, S::swz_rep(0)), rx(v, 1));
            if (!pass) a.emit(S::Op::kMov, S::rdst(t, 4), rx(v, 0));
        }
        // v = (local bits, local index, group bits, global x + 1000 y)
        a.emit(S::Op::kMov, S::rdst(v, 1), rx(t, 2));
        a.emit(S::Op::kMov, S::rdst(v, 2), S::isrc(li, S::swz_rep(0)));
        a.emit(S::Op::kIMul, S::rdst(v, 8), S::isrc(gid, S::swz_rep(1)), S::msrc(k, S::swz_rep(2)));
        a.emit(S::Op::kIAdd, S::rdst(v, 8), rx(v, 3), S::isrc(gid, S::swz_rep(0)));
        a.emit(S::Op::kStG, none(0xf), rx(t, 1), S::rsrc(v)).unit = 0;
        S::Inst& at = a.emit(S::Op::kAtomG, S::rdst(v, 1), S::msrc(sh, S::swz_rep(3)), S::csrc(0, 0, S::swz_rep(0)),
                             S::msrc(sh, S::swz_rep(3)));
        at.unit = 1, at.atom = S::AtomOp::kAdd;
    }
    const char* err = nullptr;
    CHECK(S::validate(a, &err), "compute ids module: %s", err ? err : "");
    P::Shader* ha = b->pipe_shader_create(b, a);
    CHECK(ha, "compute shader created");
    if (!ha) return;
    constexpr uint32_t kB0 = 20u << 20, kB1 = 22u << 20, kInd = 23u << 20, kB2 = 24u << 20;
    auto run = [&](const uint32_t g[3], bool indirect) {
        P::State st;
        st.cs = ha, st.cs_ir = &a;
        const uint32_t kc[4] = {3, 0, 0, 0};
        st.cb[2][0] = {reinterpret_cast<const uint8_t*>(kc), {}, sizeof(kc)};
        const uint32_t n = g[0] * g[1] * g[2] * 16;
        std::memset(&s.vram[kB0], 0xee, n * 16 + 64);
        std::memset(&s.vram[kB1], 0, 16);
        st.sbuf[0] = {kB0, n * 16}, st.sbuf[1] = {kB1, 4};
        P::Dispatch dp;
        if (indirect) {
            std::memcpy(&s.vram[kInd], g, 12);
            dp.indirect = {kInd, 12};
        } else {
            dp.groups[0] = g[0], dp.groups[1] = g[1], dp.groups[2] = g[2];
        }
        const uint32_t l0 = s.launches, bad0 = s.bad;
        const bool ok = b->pipe_dispatch(b, st, dp);
        b->hw_wait_idle(b);
        uint32_t wrong = 0;
        for (uint32_t z = 0; z < g[2]; ++z)
            for (uint32_t y = 0; y < g[1]; ++y)
                for (uint32_t x = 0; x < g[0]; ++x)
                    for (uint32_t i = 0; i < 16; ++i) {
                        const uint32_t f = i + 16 * (x + g[0] * (y + g[1] * z));
                        const uint32_t want[4] = {(i % 8) | (i / 8) << 8, i, x | y << 8 | z << 16, x * 8 + i % 8 + 1000 * (y * 2 + i / 8)};
                        wrong += std::memcmp(&s.vram[kB0 + f * 16], want, 16) != 0;
                    }
        CHECK(ok && s.bad == bad0 && wrong == 0 && s.v32(kB0 + n * 16) == 0xeeeeeeeeu && s.v32(kB1) == 3 * n &&
                  s.launches - l0 == g[2],
              "chipset %02x compute %s %ux%ux%u: %u wrong invocations, sum %u, %u launches, %s", c.chipset,
              indirect ? "indirect" : "ids", g[0], g[1], g[2], wrong, s.v32(kB1), s.launches - l0, s.bad == bad0 ? "" : s.why);
    };
    const uint32_t g1[3] = {5, 3, 2}, g2[3] = {2, 1, 3};
    run(g1, false);
    run(g2, true);

    // client constants after a dispatch that read the same binding from a buffer object: CB_DATA goes to the pipe's
    // storage, never into the object
    {
        constexpr uint32_t kObj = 25u << 20;
        const uint32_t g[3] = {2, 1, 1}, n = g[0] * 16, kc[4] = {3, 0, 0, 0};
        uint32_t sums[2] = {}, wrongs = 0;
        bool ok = true;
        std::memset(&s.vram[kObj], 0, 256);
        s.vram[kObj] = 5;
        const uint32_t bad0 = s.bad;
        for (int pass = 0; pass < 2; ++pass) {
            P::State st;
            st.cs = ha, st.cs_ir = &a;
            st.cb[2][0] = pass ? P::CBuf{reinterpret_cast<const uint8_t*>(kc), {}, sizeof(kc)} : P::CBuf{nullptr, {kObj, 256}, 256};
            std::memset(&s.vram[kB1], 0, 16);
            st.sbuf[0] = {kB0, n * 16}, st.sbuf[1] = {kB1, 4};
            P::Dispatch dp;
            dp.groups[0] = g[0], dp.groups[1] = g[1], dp.groups[2] = g[2];
            ok = b->pipe_dispatch(b, st, dp) && ok;
            b->hw_wait_idle(b);
            sums[pass] = s.v32(kB1);
        }
        for (uint32_t i = 1; i < 64; ++i) wrongs += s.v32(kObj + 4 * i) != 0;
        CHECK(ok && s.bad == bad0 && sums[0] == 5 * n && sums[1] == 3 * n && s.v32(kObj) == 5 && !wrongs,
              "chipset %02x compute client constants after a buffer object: sums %u %u (want %u %u), object %u, %u words "
              "overwritten, %s", c.chipset, sums[0], sums[1], 5 * n, 3 * n, s.v32(kObj), wrongs, s.bad == bad0 ? "" : s.why);
    }

    // shared memory in VRAM (atomics): every group counts its threads and sums their indices at both ends
    auto vram_shared = [&](uint32_t bytes, uint32_t gx, uint32_t gy, uint32_t want_launches) {
        S::Module m;
        m.stage = S::Stage::kCompute;
        m.local_size[0] = 4, m.shared_bytes = bytes;
        m.sbuf(0, true);
        {
            const uint32_t li = in_of(m, S::Sem::kLocalIndex), g = in_of(m, S::Sem::kGroupId), n = in_of(m, S::Sem::kNumGroups);
            const uint32_t t = m.temp(), v = m.temp(), k = m.imm_u(0, bytes - 4, 1, 3), k2 = m.imm_u(bytes - 8, 0, 0, 0);
            m.emit(S::Op::kIf, {}, S::isrc(li, S::swz_rep(0)));
            m.emit(S::Op::kElse);
            m.emit(S::Op::kStS, none(1), S::msrc(k, S::swz_rep(0)), S::msrc(k, S::swz_rep(0)));
            m.emit(S::Op::kStS, none(1), S::msrc(k, S::swz_rep(1)), S::msrc(k, S::swz_rep(0)));
            m.emit(S::Op::kEndIf);
            m.emit(S::Op::kBarrier);
            S::Inst& a0 = m.emit(S::Op::kAtomS, S::rdst(v, 1), S::msrc(k, S::swz_rep(0)), S::msrc(k, S::swz_rep(2)), S::msrc(k, S::swz_rep(0)));
            a0.atom = S::AtomOp::kAdd;
            S::Inst& a1 = m.emit(S::Op::kAtomS, S::rdst(v, 1), S::msrc(k, S::swz_rep(1)), S::isrc(li, S::swz_rep(0)), S::msrc(k, S::swz_rep(0)));
            a1.atom = S::AtomOp::kAdd;
            m.emit(S::Op::kBarrier);
            m.emit(S::Op::kLdS, S::rdst(v, 1), S::msrc(k, S::swz_rep(0)));
            m.emit(S::Op::kLdS, S::rdst(v, 2), S::msrc(k2, S::swz_rep(0))); // .y reads the dword after the address
            m.emit(S::Op::kIMul, S::rdst(t, 1), S::isrc(g, S::swz_rep(1)), S::isrc(n, S::swz_rep(0)));
            m.emit(S::Op::kIAdd, S::rdst(t, 1), rx(t), S::isrc(g, S::swz_rep(0)));
            m.emit(S::Op::kShl, S::rdst(t, 1), rx(t), S::msrc(k, S::swz_rep(3)));
            m.emit(S::Op::kStG, none(3), rx(t), S::rsrc(v)).unit = 0;
        }
        CHECK(S::validate(m, &err), "compute shared module: %s", err ? err : "");
        P::Shader* hm = b->pipe_shader_create(b, m);
        CHECK(hm, "compute shader with VRAM shared memory created");
        if (!hm) return;
        {
            P::State st;
            st.cs = hm, st.cs_ir = &m;
            std::memset(&s.vram[kB2], 0xee, gx * gy * 8);
            st.sbuf[0] = {kB2, gx * gy * 8};
            P::Dispatch dp;
            dp.groups[0] = gx, dp.groups[1] = gy;
            const uint32_t l0 = s.launches, g0 = s.cp_groups, bad0 = s.bad;
            const bool ok = b->pipe_dispatch(b, st, dp);
            b->hw_wait_idle(b);
            uint32_t wrong = 0;
            for (uint32_t i = 0; i < gx * gy; ++i) wrong += s.v32(kB2 + i * 8) != 4 || s.v32(kB2 + i * 8 + 4) != 6;
            CHECK(ok && s.bad == bad0 && wrong == 0 && s.launches - l0 == want_launches && s.cp_groups - g0 == gx * gy,
                  "chipset %02x compute shared memory in VRAM (%u bytes): %u wrong groups, %u launches, %u groups, %s", c.chipset, bytes, wrong,
                  s.launches - l0, s.cp_groups - g0, s.bad == bad0 ? "" : s.why);
        }
        b->pipe_shader_destroy(b, hm);
    };
    vram_shared(20, 65, 1, 1);      // first, a fresh area of 1300 bytes: LIMIT rounded to 256 bytes
    vram_shared(16384, 1500, 2, 2); // 16 MiB / 16 KiB = 1024 groups per launch, raised to one row of 1500

    // sampler in compute: texelFetch and an implicit-lod lookup (lod 0) of a pitch RGBA8 texture, CP TIC/TSC binding
    {
        constexpr uint32_t kTw = 16, kTh = 4, kTex = 26u << 20;
        S::Module m3;
        m3.stage = S::Stage::kCompute;
        m3.local_size[0] = kTw, m3.local_size[1] = kTh;
        m3.sbuf(0, true);
        m3.sampler(1, S::TexTarget::k2D);
        const uint32_t li = in_of(m3, S::Sem::kLocalIndex), lid = in_of(m3, S::Sem::kLocalId);
        const uint32_t ic = m3.temp(), uv = m3.temp(), r = m3.temp(), a = m3.temp();
        const uint32_t half = m3.imm_f(0.5f, 0.5f, 0, 0), inv = m3.imm_f(1.0f / kTw, 1.0f / kTh, 0, 0), k8 = m3.imm_u(8, 0, 0, 0);
        m3.emit(S::Op::kMov, S::rdst(ic, 3), S::isrc(lid));
        m3.emit(S::Op::kMov, S::rdst(ic, 4), S::msrc(k8, S::swz_rep(1)));
        S::Inst& f = m3.emit(S::Op::kTxf, S::rdst(r, 1), S::rsrc(ic), S::msrc(k8, S::swz_rep(1)));
        f.unit = 1, f.target = S::TexTarget::k2D;
        m3.emit(S::Op::kI2F, S::rdst(uv, 3), S::isrc(lid));
        m3.emit(S::Op::kAdd, S::rdst(uv, 3), S::rsrc(uv), S::msrc(half));
        m3.emit(S::Op::kMul, S::rdst(uv, 3), S::rsrc(uv), S::msrc(inv));
        S::Inst& t = m3.emit(S::Op::kTex, S::rdst(r, 2), S::rsrc(uv));
        t.unit = 1, t.target = S::TexTarget::k2D;
        m3.emit(S::Op::kIMul, S::rdst(a, 1), S::isrc(li, S::swz_rep(0)), S::msrc(k8, S::swz_rep(0)));
        m3.emit(S::Op::kStG, none(3), rx(a), S::rsrc(r)).unit = 0;
        const char* e3 = nullptr;
        CHECK(S::validate(m3, &e3), "compute sampler module: %s", e3 ? e3 : "");
        P::Shader* h3 = b->pipe_shader_create(b, m3);
        CHECK(h3, "compute shader with a sampler created");
        if (h3) {
            for (uint32_t y = 0; y < kTh; ++y)
                for (uint32_t x = 0; x < kTw; ++x) s.w32v(kTex + (y * kTw + x) * 4, (y * kTw + x) | (255 - y * kTw - x) << 8);
            std::memset(&s.vram[kB0], 0xee, kTw * kTh * 8);
            P::State st;
            st.cs = h3, st.cs_ir = &m3;
            st.sbuf[0] = {kB0, kTw * kTh * 8};
            P::TexBinding& tb = st.tex[2][1];
            tb.tex.fmt = abi::PipeFmt::kR8G8B8A8Unorm, tb.tex.width = kTw, tb.tex.height = kTh, tb.tex.mem = {kTex, kTw * kTh * 4};
            tb.samp.mip = abi::PipeMipFilter::kNone;
            P::Dispatch dp;
            dp.groups[0] = 1;
            const uint32_t bad0 = s.bad;
            const bool ok = b->pipe_dispatch(b, st, dp);
            b->hw_wait_idle(b);
            uint32_t wrong = 0;
            for (uint32_t i = 0; i < kTw * kTh; ++i) {
                float fr, fg;
                const uint32_t vr = s.v32(kB0 + i * 8), vg = s.v32(kB0 + i * 8 + 4);
                std::memcpy(&fr, &vr, 4), std::memcpy(&fg, &vg, 4);
                wrong += fr != i / 255.0f || fg != (255 - i) / 255.0f;
            }
            CHECK(ok && s.bad == bad0 && !wrong, "chipset %02x compute sampler: %u wrong texels, %s", c.chipset, wrong,
                  s.bad == bad0 ? "" : s.why);
            b->pipe_shader_destroy(b, h3);
        }
    }

    // vksuite compute-shared (SPIR-V): 64-thread groups reduce through shared memory, barriers, shared atomics
    {
        S::Module m2;
        S::SpirvOptions so;
        so.stage = S::Stage::kCompute;
        S::SpirvError se;
        const bool tr = S::spirv_to_ir(kSpv_shared_comp, sizeof(kSpv_shared_comp) / 4, so, m2, nullptr, &se);
        CHECK(tr, "vksuite shared.comp translated: %s", se.msg ? se.msg : "");
        P::Shader* h2 = tr ? b->pipe_shader_create(b, m2) : nullptr;
        CHECK(h2, "vksuite shared.comp created");
        if (h2) {
            constexpr uint32_t kGroups = 5;
            P::State st;
            st.cs = h2, st.cs_ir = &m2;
            for (uint32_t i = 0; i < kGroups * 64; ++i) s.w32v(kB0 + i * 4, (i * 37) % 101);
            std::memset(&s.vram[kB1], 0xee, kGroups * 8);
            st.sbuf[0] = {kB0, kGroups * 64 * 4}, st.sbuf[1] = {kB1, kGroups * 8};
            P::Dispatch dp;
            dp.groups[0] = kGroups;
            const uint32_t bad0 = s.bad;
            const bool ok = b->pipe_dispatch(b, st, dp);
            b->hw_wait_idle(b);
            uint32_t wrong = 0;
            for (uint32_t g = 0; g < kGroups; ++g) {
                uint32_t sum = 0, odd = 0;
                for (uint32_t i = 0; i < 64; ++i) sum += (g * 64 + i) * 37 % 101, odd += (g * 64 + i) * 37 % 101 & 1;
                wrong += s.v32(kB1 + g * 8) != sum || s.v32(kB1 + g * 8 + 4) != odd;
            }
            CHECK(ok && s.bad == bad0 && !wrong, "chipset %02x vksuite compute-shared: %u wrong groups (g0 %u %u) %s",
                  c.chipset, wrong, s.v32(kB1), s.v32(kB1 + 4), s.bad == bad0 ? "" : s.why);
            b->pipe_shader_destroy(b, h2);
        }
    }
    // vksuite compute-image (SPIR-V): rgba8 stores, loads of them in a second dispatch and r32ui image atomics
    {
        S::Module mi;
        S::SpirvOptions so;
        so.stage = S::Stage::kCompute;
        S::SpirvError se;
        const bool tr = S::spirv_to_ir(kSpv_image_comp, sizeof(kSpv_image_comp) / 4, so, mi, nullptr, &se);
        CHECK(tr && mi.images.size() == 2, "vksuite image.comp translated: %s", se.msg ? se.msg : "");
        P::Shader* hi = tr ? b->pipe_shader_create(b, mi) : nullptr;
        CHECK(hi, "vksuite image.comp created");
        if (hi && mi.images.size() == 2) {
            constexpr uint32_t kN = 16;
            P::State st;
            st.cs = hi, st.cs_ir = &mi;
            uint32_t pass[4] = {0, 0, 0, 0};
            for (const S::ConstBuf& cb : mi.cbufs) st.cb[2][cb.binding].cpu = reinterpret_cast<const uint8_t*>(pass), st.cb[2][cb.binding].bytes = 16;
            std::memset(&s.vram[kB0], 0xcd, kN * kN * 4);
            std::memset(&s.vram[kB1], 0, 16);
            for (const S::Image& im : mi.images) {
                P::Texture& t = st.img[im.unit].tex;
                const bool hist = im.ret == S::TexRet::kUint;
                t.mem = {hist ? kB1 : kB0, hist ? 16u : kN * kN * 4};
                t.fmt = hist ? abi::PipeFmt::kR32Uint : abi::PipeFmt::kR8G8B8A8Unorm;
                t.width = hist ? 4 : kN, t.height = hist ? 1 : kN;
            }
            P::Dispatch dp;
            dp.groups[0] = dp.groups[1] = kN / 8;
            const uint32_t bad0 = s.bad;
            bool ok = b->pipe_dispatch(b, st, dp);
            pass[0] = 1;
            ok = ok && b->pipe_dispatch(b, st, dp);
            b->hw_wait_idle(b);
            uint32_t wrong = 0, first = 0;
            for (uint32_t y = 0; y < kN; ++y)
                for (uint32_t x = 0; x < kN; ++x) {
                    const uint32_t v = s.v32(kB0 + (y * kN + x) * 4), want = y | x << 8 | 127u << 16 | 255u << 24;
                    if (v != want && !wrong++) first = v;
                }
            CHECK(ok && s.bad == bad0 && !wrong && s.v32(kB1) == 64 && s.v32(kB1 + 12) == 64,
                  "chipset %02x vksuite compute-image: %u wrong texels (first %08x), counts %u %u %s", c.chipset, wrong, first,
                  s.v32(kB1), s.v32(kB1 + 12), s.bad == bad0 ? "" : s.why);
            b->pipe_shader_destroy(b, hi);
        }
    }
    b->pipe_shader_destroy(b, ha);
}

// A COMPUTE method rejected at channel setup leaves 2D/3D running and compute off
static void test_compute_init_error(const Case& c) {
    namespace P = gpu::pipe;
    namespace S = gpu::shader;
    Sim s(kVram);
    s.cp_reject = 0x2fc;
    FbDev* b = boot(s, c);
    abi::PipeCaps caps{};
    if (b && b->pipe_caps) b->pipe_caps(b, caps);
    S::Module m;
    m.stage = S::Stage::kCompute;
    m.local_size[0] = 1;
    m.emit(S::Op::kRet);
    P::Shader* h = b && b->pipe_shader_create ? b->pipe_shader_create(b, m) : nullptr;
    CHECK(b && std::strstr(b->hw_info, ", 3d") && !(caps.features & abi::kPipeFeatCompute) && !h && !s.r(0x400100),
          "chipset %02x compute init error: %s, compute %s", c.chipset, b ? b->hw_info : "no device",
          caps.features & abi::kPipeFeatCompute ? "on" : "off");
    if (h) b->pipe_shader_destroy(b, h);
}

// NVT_CAPS_OUT=file: PipeCaps, then the PipeFmt count and the caps of each format, of the G86 (libvk limit reports)
static int dump_caps(const char* path) {
    Sim s(kVram);
    FbDev* b = boot(s, {0x86, 0x03000001, false, false});
    if (!b || !b->pipe_caps) return 1;
    abi::PipeCaps caps{};
    b->pipe_caps(b, caps);
    FILE* f = std::fopen(path, "wb");
    if (!f) return 1;
    const uint32_t n = static_cast<uint32_t>(abi::PipeFmt::kCount);
    std::fwrite(&caps, sizeof(caps), 1, f);
    std::fwrite(&n, 4, 1, f);
    for (uint32_t i = 0; i < n; ++i) {
        const uint32_t fc = b->pipe_fmt_caps ? b->pipe_fmt_caps(b, static_cast<abi::PipeFmt>(i)) : 0;
        std::fwrite(&fc, 4, 1, f);
    }
    return std::fclose(f) ? 1 : 0;
}

// GPU reset status: the requests of hw_work, the reset a lost channel reports, and query results it took
static fb::GpuReset g_reset;
static uint32_t g_resets = 0;
static void on_reset(FbDev*, const fb::GpuReset& r) { g_reset = r, ++g_resets; }

static void test_reset(const Case& c) {
    namespace P = gpu::pipe;
    using fb::QueryState;
    {
        Sim s(kVram);
        FbDev* b = boot(s, c);
        CHECK(b && b->hw_work && b->pipe_query_create, "chipset %02x reset hooks", c.chipset);
        if (!b || !b->hw_work || !b->pipe_query_create) return;
        Device& d = dev(b);
        b->gpu_reset = on_reset, g_resets = 0;
        b->hw_wait_idle(b);
        (void)fence_done(d, d.chan.seq);
        fb::GpuWork w0, w1, w2, wx;
        const bool one = b->hw_work(b, 0, w0) && !b->hw_work(b, 1, wx);
        CHECK(one && w0.next == d.chan.seq + 1 && w0.last == d.chan.seq && w0.done == d.chan.seq,
              "idle: one engine, next %u last %u done %u, seq %u", w0.next, w0.last, w0.done, d.chan.seq);
        bool ok = b->hw_fill_rect(b, 0, 1024, 0, 0, 8, 8, 0);
        (void)b->hw_work(b, 0, w1);
        CHECK(ok && w1.count != w0.count && w1.next == w0.next && w1.last == w0.last + 1,
              "queued work completes with the next fence: count %u -> %u, last %u", w0.count, w1.count, w1.last);
        const uint32_t seq = fence_emit(d);
        (void)b->hw_work(b, 0, w2);
        CHECK(w2.count == w1.count && seq == w1.last && w2.last == seq && w2.next == seq + 1,
              "the fence itself is no work: count %u -> %u, fence %u", w1.count, w2.count, seq);
        (void)fence_wait(d, seq);
        uint64_t v = 0;
        P::Query* early = b->pipe_query_create(b, abi::PipeQueryType::kTimestamp, 0);
        const bool oke = early && b->pipe_query_begin(b, early) && b->pipe_query_end(b, early) &&
                         b->pipe_query_result(b, early, true, v) == QueryState::kReady;
        // The channel stops with a query, a fence and unfenced work queued
        s.stall = true;
        const uint32_t reached = s.r(0xc02048);
        P::Query* q = b->pipe_query_create(b, abi::PipeQueryType::kTimestamp, 0);
        const bool okq = q && b->pipe_query_begin(b, q) && b->pipe_query_end(b, q);
        const QueryState pend = okq ? b->pipe_query_result(b, q, false, v) : QueryState::kLost;
        (void)fence_emit(d);
        ok = b->hw_fill_rect(b, 0, 1024, 8, 8, 8, 8, 0);
        const uint32_t unfenced = d.chan.seq + 1;
        b->hw_wait_idle(b);
        CHECK(oke && okq && ok && pend == QueryState::kPending && d.chan.lost && g_resets == 1 && !g_reset.ok &&
                  g_reset.named && g_reset.engine == 0 && g_reset.hung == reached + 1 && g_reset.last == unfenced &&
                  d.chan.seq == unfenced,
              "stalled channel reports its reset: %u resets, named %d, hung %u (reached %u), last %u (%u)", g_resets,
              g_reset.named, g_reset.hung, reached, g_reset.last, unfenced);
        fb::GpuWork wl;
        (void)b->hw_work(b, 0, wl);
        CHECK(b->hw_work == hw_work && wl.done == unfenced && wl.last == unfenced && wl.next == unfenced + 1,
              "lost requests count as reached: done %u last %u", wl.done, wl.last);
        const QueryState lost_poll = okq ? b->pipe_query_result(b, q, false, v) : QueryState::kReady;
        const QueryState lost_wait = okq ? b->pipe_query_result(b, q, true, v) : QueryState::kReady;
        const QueryState kept = oke ? b->pipe_query_result(b, early, false, v) : QueryState::kLost;
        CHECK(!b->pipe_query_create && !b->pipe_query_begin && b->pipe_query_result && lost_poll == QueryState::kLost &&
                  lost_wait == QueryState::kLost && kept == QueryState::kReady,
              "queries the reset took are lost without waiting, collected ones stay: %d %d %d",
              static_cast<int>(lost_poll), static_cast<int>(lost_wait), static_cast<int>(kept));
        accel_lost(d);
        CHECK(g_resets == 1, "the channel is given up once: %u resets", g_resets);
        if (q) b->pipe_query_destroy(b, q);
        if (early) b->pipe_query_destroy(b, early);
    }
    {
        // PGRAPH stays busy after the fence passed: the request it works on is not known
        Sim s(kVram);
        FbDev* b = boot(s, c);
        if (!b || !b->hw_3d_accel) return;
        Device& d = dev(b);
        b->gpu_reset = on_reset, g_resets = 0;
        const bool ok = b->hw_fill_rect(b, 0, 1024, 0, 0, 8, 8, 0);
        s.gr_busy = ~0u;
        b->hw_wait_idle(b);
        s.gr_busy = 0;
        CHECK(ok && d.chan.lost && g_resets == 1 && !g_reset.ok && !g_reset.named && !b->hw_3d_accel && !b->hw_fill_rect &&
                  std::strstr(b->hw_info, "pgraph stays busy"),
              "PGRAPH timeout gives the channel up: %u resets, named %d, %s", g_resets, g_reset.named, b->hw_info);
    }
}

// NVT_BENCH=draws: CPU cost of Quake-like draws (texture and lightmap switches, depth, one uniform block), pushbuffer
// words hashed so driver changes can show identical output; profile under perf with an -O2 build
static int bench_draws(uint32_t n) {
    namespace P = gpu::pipe;
    namespace G = gpu::shader::glsl;
    Sim s(kVram);
    const Case c = {0x86, 0x03000001, false, false};
    FbDev* b = boot(s, c);
    if (!b || !b->pipe_draw) return 1;
    Device& d = dev(b);
    static const char vsrc[] = "uniform mat4 mvp; attribute vec4 pos; varying vec2 uv;\n"
                               "void main() { gl_Position = mvp * pos; uv = pos.xy; }\n";
    static const char fsrc[] = "uniform sampler2D t, lm; varying vec2 uv;\n"
                               "void main() { gl_FragColor = texture2D(t, uv) * texture2D(lm, uv.yx); }\n";
    auto* vsh = gpu::make<G::Shader>();
    auto* fsh = gpu::make<G::Shader>();
    auto* prg = gpu::make<G::Program>();
    if (!G::compile(gpu::shader::Stage::kVertex, vsrc, sizeof(vsrc) - 1, {}, *vsh) ||
        !G::compile(gpu::shader::Stage::kFragment, fsrc, sizeof(fsrc) - 1, {}, *fsh) || !G::link(*vsh, *fsh, nullptr, 0, *prg))
        return 1;
    P::Shader* hvs = b->pipe_shader_create(b, prg->vs);
    P::Shader* hfs = b->pipe_shader_create(b, prg->fs);
    if (!hvs || !hfs) return 1;
    constexpr uint32_t kW = 320, kH = 240, kC = 20u << 20, kZb = 22u << 20, kVb = 24u << 20, kTx = 26u << 20;
    P::State st;
    st.ncolor = 1;
    P::Surface& c0 = st.color[0];
    c0.fmt = abi::PipeFmt::kB8G8R8A8Unorm, c0.width = kW, c0.height = kH, c0.pitch = kW * 4, c0.mem = {kC, kW * kH * 4};
    st.zs.fmt = abi::PipeFmt::kZ24UnormS8Uint, st.zs.width = kW, st.zs.height = kH, st.zs.pitch = kW * 4;
    st.zs.mem = {kZb, kW * kH * 4};
    st.vp = {0, 0, kW, kH, 0, 1};
    st.ds.depth_test = st.ds.depth_write = true;
    st.vs = hvs, st.fs = hfs;
    st.vb[0] = {{kVb, 1u << 20}, 16, 0};
    st.nattrib = 1;
    st.attrib[0] = {0, 0, abi::PipeFmt::kR32G32B32A32Float, 0};
    float mvp[16] = {2, 0, 0, 0, 0, 2, 0, 0, 0, 0, 1, 0, -1, -1, 0, 1};
    st.cb[0][0] = {reinterpret_cast<const uint8_t*>(mvp), {}, sizeof(mvp)};
    for (uint32_t u = 0; u < 2; ++u) {
        P::TexBinding& tb = st.tex[1][u];
        tb.tex.fmt = abi::PipeFmt::kB8G8R8A8Unorm, tb.tex.width = tb.tex.height = 64, tb.tex.levels = 1;
        tb.samp.mip = abi::PipeMipFilter::kNone;
    }
    P::Draw dr;
    dr.prim = abi::PipePrim::kTriangleFan;
    uint32_t ok = 0;
    for (uint32_t i = 0; i < n; ++i) {
        // a world surface: its texture of 16, its lightmap of 64, a fan of 4..11 vertices
        st.tex[1][0].tex.mem = {kTx + (i * 7u % 16u) * 0x4000u, 0x4000};
        st.tex[1][1].tex.mem = {kTx + 0x40000u + (i * 13u % 64u) * 0x4000u, 0x4000};
        dr.first = i * 12u % 60000u, dr.count = 4u + i % 8u;
        if (i % 50u == 0u) mvp[12] = float(i % 7u) * 0.01f - 1.0f; // an entity
        ok += b->pipe_draw_supported(b, st, dr) && b->pipe_draw(b, st, dr); // gpu-srv's order, on its state
    }
    (void)fence_wait(d, fence_emit(d));
    std::printf("nvt bench: %u of %u draws, %llu methods, hash %016llx\n", ok, n, (unsigned long long)s.methods,
                (unsigned long long)s.mhash);
    return ok == n ? 0 : 1;
}

int main() {
    if (const char* n = std::getenv("NVT_BENCH")) return bench_draws(static_cast<uint32_t>(std::strtoul(n, nullptr, 0)));
    if (const char* out = std::getenv("NVT_CAPS_OUT")) return dump_caps(out);
    test_vtx_formats();
    test_stage_alloc();
    const Case cases[] = {
        {0x50, 0x00ff00ff, false, false}, {0x84, 0x00030003, false, false}, {0x86, 0x00010001, false, false},
        {0x92, 0x00ff00ff, false, false}, {0x94, 0x000f000f, false, false}, {0x96, 0x00030003, false, false},
        {0x98, 0x00010001, false, false}, {0xa0, 0x03ff03ff, false, false}, {0xa3, 0x00ff00ff, false, true},
        {0xa5, 0x00030003, false, false}, {0xa8, 0x00010001, false, false}, {0xa8, 0x00010001, false, true},
        {0xaa, 0x00010001, true, false},  {0xac, 0x00010001, true, false},  {0xaf, 0x00030003, true, false},
    };
    for (const Case& c : cases) test_grctx(c);
    for (const Case& c : cases) test_probe(c);
    test_probe(cases[10], true);
    test_probe(cases[2], false, 1);
    test_probe(cases[2], false, 2);
    // 3D needs MPs in 0x1540 bits 27:24 (nv50_screen_create)
    const Case c3d[] = {{0x86, 0x03000001, false, false}, {0x50, 0x030000ff, false, false}, {0xa0, 0x0300ffff, false, false}};
    for (const Case& c : c3d) test_3d(c);
    for (const Case& c : c3d) test_pipe(c);
    for (const Case& c : c3d) test_gfx_sbuf(c);
    for (const Case& c : c3d) test_fetch_units(c);
    for (const Case& c : c3d) test_stencil_view(c);
    for (const Case& c : c3d) test_viewports(c);
    for (const Case& c : c3d) test_line_aa(c);
    for (const Case& c : c3d) test_cull(c);
    for (const Case& c : c3d) test_no_targets(c);
    for (const Case& c : c3d) test_compute(c);
    for (const Case& c : c3d) test_tex_cache(c);
    for (const Case& c : c3d) test_blend_shadow(c);
    test_compute_init_error(c3d[0]);
    for (const Case& c : c3d) test_reset(c);
    std::printf("nvt_test: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
