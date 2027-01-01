// amd-gcn compute host checks: dispatches are taken from the captured ring (SH registers, DISPATCH_DIRECT /
// DISPATCH_INDIRECT) and their shaders emulated per workgroup and wave on the fake VRAM, against gpu::sw
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "core/shader/spirv.h"
#include "core/util/sw_fmt.h"
#include "core/util/sw_pool.h"
#include <memory>

namespace cs_blobs {
#include "cs_blobs.inc" // tests/host/cs-test/gen.sh
}

// Typed buffer texels of the emulator with gpu::sw's format conversion: the driver only picks the format
template <P::PipeFmt F> static void cs_fmt_io(bool store, uint8_t* p, uint32_t c[4]) {
    using X = gpu::sw::Px<F>;
    if constexpr (gpu::sw::px_int<F>()) {
        store ? X::pack_i(c, p) : X::unpack_i(p, c);
    } else {
        float f[4];
        for (int i = 0; i < 4; ++i) std::memcpy(&f[i], &c[i], 4);
        if (store) X::pack(f, p);
        else X::unpack(p, f);
        for (int i = 0; i < 4; ++i) std::memcpy(&c[i], &f[i], 4);
    }
}
static bool cs_fmt(uint32_t df, uint32_t nf, bool store, uint8_t* p, uint32_t c[4]) {
    using F = P::PipeFmt;
#define CS_FMT(d, n, f) if (df == d && nf == n) return cs_fmt_io<F::f>(store, p, c), true;
    CS_FMT(1, 0, kR8Unorm) CS_FMT(1, 1, kR8Snorm) CS_FMT(1, 4, kR8Uint) CS_FMT(1, 5, kR8Sint)
    CS_FMT(3, 0, kR8G8Unorm) CS_FMT(3, 1, kR8G8Snorm) CS_FMT(3, 4, kR8G8Uint) CS_FMT(3, 5, kR8G8Sint)
    CS_FMT(10, 0, kR8G8B8A8Unorm) CS_FMT(10, 1, kR8G8B8A8Snorm) CS_FMT(10, 4, kR8G8B8A8Uint) CS_FMT(10, 5, kR8G8B8A8Sint)
    CS_FMT(2, 0, kR16Unorm) CS_FMT(2, 1, kR16Snorm) CS_FMT(2, 4, kR16Uint) CS_FMT(2, 5, kR16Sint) CS_FMT(2, 7, kR16Float)
    CS_FMT(5, 0, kR16G16Unorm) CS_FMT(5, 1, kR16G16Snorm) CS_FMT(5, 4, kR16G16Uint) CS_FMT(5, 5, kR16G16Sint)
    CS_FMT(5, 7, kR16G16Float) CS_FMT(12, 0, kR16G16B16A16Unorm) CS_FMT(12, 1, kR16G16B16A16Snorm)
    CS_FMT(12, 4, kR16G16B16A16Uint) CS_FMT(12, 5, kR16G16B16A16Sint) CS_FMT(12, 7, kR16G16B16A16Float)
    CS_FMT(4, 4, kR32Uint) CS_FMT(4, 5, kR32Sint) CS_FMT(4, 7, kR32Float)
    CS_FMT(11, 4, kR32G32Uint) CS_FMT(11, 5, kR32G32Sint) CS_FMT(11, 7, kR32G32Float)
    CS_FMT(14, 4, kR32G32B32A32Uint) CS_FMT(14, 5, kR32G32B32A32Sint) CS_FMT(14, 7, kR32G32B32A32Float)
    CS_FMT(9, 0, kR10G10B10A2Unorm) CS_FMT(9, 4, kR10G10B10A2Uint) CS_FMT(6, 7, kR11G11B10Float)
#undef CS_FMT
    return false;
}

// Tiled image elements for the emulator: the driver's 1D and 2D tiling (checked against addrlib)
static bool cs_tile_off(uint32_t tile, uint32_t bpe, uint32_t x, uint32_t y, uint32_t z, uint32_t pitch, uint32_t rows,
                        uint64_t& off) {
    if (tile == 13) {
        const uint32_t r8 = (rows + 7u) & ~7u;
        off = uint64_t{z} * pitch * r8 * bpe + gcn_tile1d_off(x, y, pitch, bpe);
        return pitch % 8u == 0u;
    }
    GcnMacroLayout ml;
    GcnTex2d t2;
    if (!gcn_tex_2d(g_d, bpe, ml, t2) || pitch % t2.pitch_align) return false;
    const uint32_t r2 = (rows + t2.height_align - 1u) / t2.height_align * t2.height_align;
    off = gcn_tile2d_off(ml, x, y, z, pitch, r2, bpe);
    return true;
}

// Sampled textures of the kernel being run (CsKernel::run): their T#s go to the emulator's sampling, texels by
// g_cs_tex_fmt (fsres::tex_fmt, set by main); depth textures in the DB layout by the driver's 1D depth addressing
inline const P::State* g_cs_st = nullptr;
inline bool (*g_cs_tex_fmt)(uint32_t df, uint32_t nf, bool store, uint8_t* p, uint32_t c[4]) = nullptr;
static const P::Texture* cs_tex_of(const uint32_t* t) {
    const uint64_t base = (t[0] | uint64_t{t[1] & 0xFFu} << 32) << 8;
    for (uint32_t u = 0; g_cs_st && u < P::kMaxUnits; ++u) {
        const P::Texture& tx = g_cs_st->tex[2][u].tex;
        const uint64_t mc = g_d->vram_mc_base + tx.mem.vram;
        if (tx.mem.size && base >= mc && base < mc + tx.mem.size) return &tx;
    }
    return nullptr;
}
// T#s not of a storage image are sampled ones (textures the driver copied for sampling included)
static bool cs_sampled(const uint32_t* t) {
    const uint64_t base = (t[0] | uint64_t{t[1] & 0xFFu} << 32) << 8;
    for (uint32_t u = 0; g_cs_st && u < P::kMaxImages; ++u) {
        const P::Texture& tx = g_cs_st->img[u].tex;
        const uint64_t mc = g_d->vram_mc_base + tx.mem.vram;
        if (tx.mem.size && base >= mc && base < mc + tx.mem.size) return false;
    }
    return true;
}
static bool cs_any_fmt(uint32_t df, uint32_t nf, bool store, uint8_t* p, uint32_t c[4]) {
    return cs_fmt(df, nf, store, p, c) || (!store && g_cs_tex_fmt && g_cs_tex_fmt(df, nf, store, p, c));
}
// Texel offsets of the T#'s texture after checking its PITCH and TILING_INDEX: linear single levels by the PITCH,
// depth in the DB layout (gcn_zs_level, 1D depth micro tiles); colour chains are not modelled here
static bool cs_tex_addr(const uint32_t* t, uint32_t el, uint32_t level, uint32_t x, uint32_t y, uint32_t z, uint64_t& off) {
    const P::Texture* tx = cs_tex_of(t);
    const uint64_t base = (t[0] | uint64_t{t[1] & 0xFFu} << 32) << 8, mc = tx ? g_d->vram_mc_base + tx->mem.vram : base;
    const uint32_t pitch = (t[4] >> 13 & 0x3FFF) + 1, tile = t[3] >> 20 & 0x1F, type = t[3] >> 28;
    if (!tx || !tx->driver_layout) {
        if (level || base != mc || (tile != kGcnTileLinearGeneral && tile != kGcnTileLinearAligned)) return false;
        const uint32_t rows = type == 8 || type == 12 ? 1u : (t[2] >> 14 & 0x3FFF) + 1;
        off = ((uint64_t{z} * rows + y) * pitch + x) * el;
        return true;
    }
    if (P::fmt_info(tx->fmt).kind != P::kDepth) return false;
    const uint32_t lv = tx->levels ? tx->levels : 1u, n = tx->depth ? tx->depth : 1u;
    GcnZsLayout l0, l;
    if (!gcn_zs_level(tx->fmt, tx->width, tx->height, lv, 0, l0, n) || !gcn_zs_level(tx->fmt, tx->width, tx->height, lv, level, l, n, z))
        return false;
    if (base != mc + l0.z_off || tile != kGcnDbTileModeIndex || pitch != l0.base_pitch_px || el != l.z_bpp) return false;
    off = l.z_off - l0.z_off + gcn_tile1d_off(x, y, l.pitch_px, el);
    return true;
}

// Emulates one dispatch with the SH registers set so far; lds_limit: bytes a workgroup may access (0: LDS_SIZE)
static bool cs_emu_dispatch(const std::map<uint32_t, uint32_t>& reg, const uint32_t g[3], uint32_t lds_limit,
                            std::string& err, uint64_t& steps) {
    auto rg = [&](uint32_t r) {
        const auto it = reg.find(r);
        return it == reg.end() ? 0u : it->second;
    };
    const uint64_t pc_mc = (uint64_t{rg(kShComputePgmLo)} | uint64_t{rg(kShComputePgmLo + 4)} << 32) << 8;
    const uint64_t pc = pc_mc >= g_d->vram_mc_base ? pc_mc - g_d->vram_mc_base : ~0ull;
    const uint32_t rsrc2 = rg(kShComputePgmRsrc1 + 4);
    const uint32_t ls[3] = {rg(kShComputeNumThreadX) & 0xFFFFu, rg(kShComputeNumThreadX + 4) & 0xFFFFu,
                            rg(kShComputeNumThreadX + 8) & 0xFFFFu};
    const uint32_t nuser = (rsrc2 >> 1) & 31u, tidc = (rsrc2 >> 11) & 3u;
    uint32_t lds_bytes = ((rsrc2 >> 15) & 0x1FFu) * 512u;
    if (lds_limit) {
        if (lds_limit > lds_bytes) return err = "LDS_SIZE below the shader's LDS", false;
        lds_bytes = lds_limit;
    }
    const uint32_t threads = ls[0] * ls[1] * ls[2], waves = (threads + 63u) / 64u;
    if (!threads || pc >= g_vram.size()) return err = "dispatch state", false;
    std::vector<uint32_t> code((g_vram.size() - pc) / 4u < 16384u ? (g_vram.size() - pc) / 4u : 16384u);
    std::memcpy(code.data(), &g_vram[pc], code.size() * 4u);
    for (uint32_t gz = 0; gz < g[2]; ++gz)
        for (uint32_t gy = 0; gy < g[1]; ++gy)
            for (uint32_t gx = 0; gx < g[0]; ++gx) {
                std::vector<uint8_t> lds(lds_bytes, 0xA5); // LDS is not cleared between workgroups
                std::vector<std::unique_ptr<GcnEmu>> w;
                for (uint32_t wi = 0; wi < waves; ++wi) {
                    w.push_back(std::make_unique<GcnEmu>());
                    GcnEmu& e = *w.back();
                    e.code = code, e.memp = &g_vram, e.mc_base = g_d->vram_mc_base, e.lds = &lds, e.fmt_io = cs_any_fmt, e.images = true, e.tile_off = cs_tile_off;
                    e.sampling = g_cs_st != nullptr, e.sampled_tsharp = cs_sampled, e.tex_addr = cs_tex_addr;
                    e.bc_base = g_d->bc_off ? g_d->vram_mc_base + g_d->bc_off : 0u;
                    for (uint32_t& r : e.s) r = 0xBADC0DE5u; // nothing the hardware does not set is relied on
                    for (uint32_t& r : e.v) r = 0x7FBADBADu;
                    uint32_t k = 0;
                    for (; k < nuser; ++k) e.s[k] = rg(kShComputeUserData0 + 4 * k);
                    const uint32_t tg[3] = {gx, gy, gz};
                    for (uint32_t c = 0; c < 3; ++c)
                        if (rsrc2 >> (7 + c) & 1u) e.s[k++] = tg[c];
                    if (rsrc2 & 1u) e.s[k++] = wi * g_d->scratch_wave_bytes;
                    e.exec = 0;
                    for (int l = 0; l < GcnEmu::kLanes; ++l) {
                        const uint32_t i = wi * 64u + static_cast<uint32_t>(l);
                        if (i >= threads) break;
                        e.exec |= 1ull << l;
                        e.V(0, l) = i % ls[0];
                        if (tidc >= 1) e.V(1, l) = i / ls[0] % ls[1];
                        if (tidc >= 2) e.V(2, l) = i / (ls[0] * ls[1]);
                    }
                    e.pc = 0;
                }
                // every wave runs to the next barrier before any continues past it
                for (bool left = true; left;) {
                    uint32_t at = 0, done = 0;
                    for (auto& e : w) {
                        if (!e->done && !e->cont()) return err = e->err, false;
                        at += e->at_barrier, done += e->done;
                    }
                    if (at && done) return err = "barrier not reached by every wave", false;
                    left = done < waves;
                }
                for (auto& e : w) steps += e->steps;
            }
    return true;
}

// Runs the captured ring's compute dispatches in order
static bool cs_run_ring(std::string& err, uint32_t lds_limit = 0, uint32_t* ndisp = nullptr, uint64_t* steps = nullptr) {
    std::map<uint32_t, uint32_t> reg;
    uint64_t base = 0, st = 0;
    uint32_t n_d = 0;
    for (size_t i = 0; i < g_ring.size();) {
        const uint32_t h = g_ring[i];
        if ((h & 0xFFFF0000u) == 0xDEAD0000u) { ++i; continue; }
        const uint32_t op = (h >> 8) & 0xFFu, n = ((h >> 16) & 0x3FFFu) + 1u;
        const uint32_t* p = &g_ring[i + 1];
        if (op == kPm4SetShReg) {
            for (uint32_t k = 1; k < n; ++k) reg[kPm4ShRegBase + (p[0] + k - 1) * 4u] = p[k];
        } else if (op == kPm4SetBase && p[0] == 1u) {
            base = p[1] | uint64_t{p[2]} << 32;
        } else if (op == kPm4DispatchDirect || op == kPm4DispatchIndirect) {
            uint32_t g[3];
            for (uint32_t c = 0; c < 3; ++c)
                g[c] = op == kPm4DispatchDirect ? p[c] : rdu(base + p[0] + 4u * c);
            // the last dispatch of the ring is the client's; internal ones use their own LDS
            const bool last = op == kPm4DispatchIndirect || i + 1u + n >= g_ring.size() ||
                              [&] { for (size_t j = i + 1u + n; j < g_ring.size(); j += ((g_ring[j] >> 16) & 0x3FFFu) + 2u)
                                        if (((g_ring[j] >> 8) & 0xFFu) == kPm4DispatchDirect ||
                                            ((g_ring[j] >> 8) & 0xFFu) == kPm4DispatchIndirect) return false;
                                    return true; }();
            if (g[0] > P::kMaxGroups || g[1] > P::kMaxGroups || g[2] > P::kMaxGroups)
                return err = "workgroup count above kMaxGroups", false; // a GPU hang in all but name
            if (i >= g_ring_ran && !cs_emu_dispatch(reg, g, last ? lds_limit : 0u, err, st)) return false;
            ++n_d;
        }
        i += 1u + n;
    }
    g_ring_ran = g_ring.size();
    if (ndisp) *ndisp = n_d;
    if (steps) *steps = st;
    return true;
}

// A compute kernel bound to buffers in the fake VRAM (from 4 MiB) and to host copies for gpu::sw
struct CsKernel {
    S::Module m;
    S::SpirvReflection r;
    P::State st, ref;
    std::vector<std::vector<uint8_t>> host; // per storage buffer unit
    std::vector<uint64_t> at;               // VRAM offsets
    std::vector<uint32_t> sizes;
    std::vector<uint8_t> push;
    std::vector<std::vector<uint8_t>> imhost = std::vector<std::vector<uint8_t>>(P::kMaxImages); // per image unit
    std::vector<uint64_t> iat = std::vector<uint64_t>(P::kMaxImages);
    std::vector<bool> icmp = std::vector<bool>(P::kMaxImages), idrv = std::vector<bool>(P::kMaxImages);
    std::vector<P::Texture> itex = std::vector<P::Texture>(P::kMaxImages);
    GcnPipeShader* sh = nullptr;
    // vec4 results in the buffers: an out-of-bounds image load's alpha may be 0 (GCN) or 1 (gpu::sw), both allowed
    bool oob_alpha = false;
    uint64_t next = 4u << 20;
    bool ok = false;

    bool from_spirv(const unsigned char* spv, unsigned len, const S::SpecEntry* spec = nullptr, uint32_t nspec = 0,
                    const void* sd = nullptr, size_t ss = 0) {
        std::vector<uint32_t> w(len / 4);
        std::memcpy(w.data(), spv, len);
        S::SpirvOptions o;
        o.stage = S::Stage::kCompute, o.spec = spec, o.spec_count = nspec, o.spec_data = sd, o.spec_size = ss;
        S::SpirvError e;
        const char* ve = nullptr;
        return ok = S::spirv_to_ir(w.data(), w.size(), o, m, &r, &e) && S::validate(m, &ve);
    }
    void create() {
        host.assign(P::kMaxStorageBufs, {}), at.assign(P::kMaxStorageBufs, 0);
        sh = gcn_sh(pipe_shader_create_hook(&g_d->base, m));
        st.cs = reinterpret_cast<P::Shader*>(sh), st.cs_ir = &m, ref.cs_ir = &m;
    }
    // storage buffer unit u with bytes; dword aligned in VRAM unless misalign
    void buf(uint32_t u, const void* p, size_t n, uint32_t misalign = 0) {
        host[u].assign(static_cast<const uint8_t*>(p), static_cast<const uint8_t*>(p) + n);
        next = ((next + 255u) & ~uint64_t{255}) + misalign;
        at[u] = next, next += n + 64u;
        std::memcpy(&g_vram[at[u]], p, n);
        st.sbuf[u] = {at[u], n}, ref.sbuf[u] = {reinterpret_cast<uint64_t>(host[u].data()), n};
    }
    // each level and layer of a driver layout texture and its linear copy
    template <class F> static bool each_level(const P::Texture& t, F f) {
        for (uint32_t l = 0; l < (t.levels ? t.levels : 1u); ++l) {
            const uint32_t w = t.width >> l ? t.width >> l : 1u, h = t.height >> l ? t.height >> l : 1u;
            const uint32_t n = t.target == abi::PipeTexTarget::k3D ? (t.depth >> l ? t.depth >> l : 1u) : (t.depth ? t.depth : 1u);
            for (uint32_t z = 0; z < n; ++z)
                if (!f(l, z, w, h)) return false;
        }
        return true;
    }
    // image unit u: level of t with bytes p (t.mem set here) at misalign past 256; cmp: compared after a run. Driver
    // layout textures (t.driver_layout) are uploaded and read back level by level through the texture hooks.
    void img(uint32_t u, P::Texture t, uint32_t level, const void* p, size_t n, uint32_t misalign = 0, bool cmp = true) {
        imhost[u].assign(static_cast<const uint8_t*>(p), static_cast<const uint8_t*>(p) + n);
        next = ((next + 255u) & ~uint64_t{255}) + misalign;
        iat[u] = next, icmp[u] = cmp, idrv[u] = t.driver_layout;
        if (t.driver_layout) {
            const uint64_t sz = pipe_tex_size_hook(&g_d->base, t);
            t.mem = {iat[u], sz};
            next += sz + 64u;
            P::Texture lt = t;
            lt.driver_layout = false;
            CHECK(sz && each_level(t, [&](uint32_t l, uint32_t z, uint32_t w, uint32_t h) {
                return pipe_tex_write_hook(&g_d->base, t, l, z, 0, 0, w, h, imhost[u].data() + P::linear_offset(lt, l, z));
            }));
            itex[u] = t;
        } else {
            next += n + 64u;
            std::memcpy(&g_vram[iat[u]], p, n);
            t.mem = {iat[u], n};
        }
        st.img[u].tex = t, st.img[u].level = level;
        t.mem = {reinterpret_cast<uint64_t>(imhost[u].data()), n}, t.driver_layout = false;
        ref.img[u].tex = t, ref.img[u].level = level;
    }
    void image(uint32_t binding, void* p, P::PipeFmt f, uint32_t w, uint32_t h, uint32_t layers = 1) {
        P::Texture t;
        t.fmt = f, t.width = w, t.height = h, t.depth = layers;
        t.target = layers > 1 ? abi::PipeTexTarget::k2DArray : abi::PipeTexTarget::k2D;
        for (const S::ImageBinding& b : r.images)
            if (b.binding == binding) {
                img(b.unit, t, 0, p, size_t{w} * h * layers * P::fmt_info(f).bytes);
                if (b.size_offset != S::kNoBinding) {
                    if (sizes.size() < b.size_offset / 4 + 4) sizes.resize(b.size_offset / 4 + 4);
                    sizes[b.size_offset / 4] = w, sizes[b.size_offset / 4 + 1] = h, sizes[b.size_offset / 4 + 2] = layers;
                }
            }
    }
    void binding(uint32_t b, const void* p, size_t n) {
        for (const S::SbufBinding& s : r.sbufs)
            if (s.binding == b) {
                buf(s.unit, p, n);
                if (s.size_offset != S::kNoBinding) {
                    if (sizes.size() <= s.size_offset / 4) sizes.resize(s.size_offset / 4 + 4);
                    sizes[s.size_offset / 4] = static_cast<uint32_t>(n);
                }
            }
    }
    void cbufs() {
        for (P::State* s : {&st, &ref}) {
            if (!push.empty()) s->cb[2][0].cpu = push.data(), s->cb[2][0].bytes = static_cast<uint32_t>(push.size());
            if (r.sizes_cbuf) {
                s->cb[2][r.sizes_cbuf].cpu = reinterpret_cast<const uint8_t*>(sizes.data());
                s->cb[2][r.sizes_cbuf].bytes = static_cast<uint32_t>(sizes.size() * 4);
            }
        }
    }
    // GPU dispatch through the driver and emulation, then gpu::sw on the host copies; buffers compared
    bool run(const uint32_t g[3], const uint32_t* ind = nullptr, std::string* why_not = nullptr, uint32_t* ndisp = nullptr) {
        cbufs();
        P::Dispatch d;
        for (uint32_t c = 0; c < 3; ++c) d.groups[c] = g[c];
        std::vector<uint8_t> ihost;
        if (ind) {
            next = (next + 255u) & ~uint64_t{255};
            std::memcpy(&g_vram[next], ind, 12);
            d.indirect = {next, 12};
            next += 64;
        }
        std::string err;
        if (!cs_run_ring(err)) { // the uploads queued so far
            if (why_not) *why_not = "uploads: " + err;
            return false;
        }
        reset();
        g_cs_st = &st;
        const bool ran = pipe_dispatch_hook(&g_d->base, st, d) && cs_run_ring(err, sh->lds_bytes, ndisp);
        g_cs_st = nullptr;
        if (!ran) {
            if (why_not) *why_not = err.empty() ? (g_d->base.pipe_reason ? g_d->base.pipe_reason : "?") : err;
            return false;
        }
        if (ind) {
            ihost.assign(reinterpret_cast<const uint8_t*>(ind), reinterpret_cast<const uint8_t*>(ind) + 12);
            d.indirect = {reinterpret_cast<uint64_t>(ihost.data()), 12};
        }
        if (!gpu::sw::sw_pipe_dispatch(nullptr, ~0ull, ref, d)) return false;
        if (oob_alpha)
            for (uint32_t u = 0; u < P::kMaxStorageBufs; ++u)
                for (size_t k = 12; k + 4 <= host[u].size(); k += 16) {
                    uint32_t sw = 0, gw = 0;
                    std::memcpy(&sw, &host[u][k], 4), std::memcpy(&gw, &g_vram[at[u] + k], 4);
                    if (gw == 0u && (sw == 1u || sw == 0x3F800000u)) std::memset(&host[u][k], 0, 4);
                }
        for (uint32_t u = 0; u < P::kMaxStorageBufs; ++u)
            if (!host[u].empty() && std::memcmp(host[u].data(), &g_vram[at[u]], host[u].size())) {
                if (why_not) {
                    size_t k = 0;
                    while (host[u][k] == g_vram[at[u] + k]) ++k;
                    char b[96];
                    std::snprintf(b, sizeof b, "buffer %u differs at byte %zu: sw %02x gcn %02x", u, k, host[u][k],
                                  g_vram[at[u] + k]);
                    *why_not = b;
                }
                return false;
            }
        for (uint32_t u = 0; u < P::kMaxImages; ++u) {
            if (!icmp[u] || imhost[u].empty() || !idrv[u]) continue;
            P::Texture lt = itex[u];
            lt.driver_layout = false;
            const uint32_t bpp = P::fmt_info(lt.fmt).bytes;
            std::vector<uint8_t> back;
            const bool same = each_level(itex[u], [&](uint32_t l, uint32_t z, uint32_t w, uint32_t h) {
                back.assign(size_t{w} * h * bpp, 0);
                return pipe_tex_read_hook(&g_d->base, itex[u], l, z, 0, 0, w, h, back.data()) &&
                       !std::memcmp(back.data(), imhost[u].data() + P::linear_offset(lt, l, z), back.size());
            });
            if (!same) {
                if (why_not) *why_not = "driver layout image " + std::to_string(u) + " differs";
                return false;
            }
        }
        for (uint32_t u = 0; u < P::kMaxImages; ++u)
            if (icmp[u] && !idrv[u] && !imhost[u].empty() && std::memcmp(imhost[u].data(), &g_vram[iat[u]], imhost[u].size())) {
                if (why_not) {
                    size_t k = 0;
                    while (imhost[u][k] == g_vram[iat[u] + k]) ++k;
                    char b[96];
                    std::snprintf(b, sizeof b, "image %u differs at byte %zu: sw %02x gcn %02x", u, k, imhost[u][k],
                                  g_vram[iat[u] + k]);
                    *why_not = b;
                }
                return false;
            }
        return true;
    }
    uint32_t word(uint32_t u, uint32_t i) const { return rdu(at[u] + 4u * i); }
    void destroy() {
        if (sh) pipe_shader_destroy_hook(&g_d->base, reinterpret_cast<P::Shader*>(sh));
        sh = nullptr;
    }
};

static bool cs_check(CsKernel& k, const uint32_t g[3], const char* name, const uint32_t* ind = nullptr) {
    std::string e;
    const bool r = k.run(g, ind, &e);
    if (!r) std::printf("compute %s: %s\n", name, e.c_str());
    return r;
}

// Random accesses of every kind: unaligned, outside and partly outside dwords, all atomics, several waves and groups
static S::Module cs_random_module(uint32_t seed, uint32_t lsx, uint32_t shared) {
    std::mt19937 rng(seed);
    S::Module m;
    m.stage = S::Stage::kCompute;
    m.local_size[0] = lsx, m.local_size[1] = 1 + seed % 2, m.shared_bytes = shared;
    const uint32_t li = m.input(S::Sem::kLocalIndex), gi = m.input(S::Sem::kGlobalId), ng = m.input(S::Sem::kNumGroups);
    m.sbuf(0, true), m.sbuf(1, true), m.sbuf(2, true);
    const uint32_t a = m.temp(), v = m.temp(), r = m.temp(), o = m.temp(), c = m.temp();
    auto imm = [&](uint32_t x) { return S::msrc(m.imm_u(x, x, x, x)); };
    // output slot of the invocation: 16 bytes per (global x, global y)
    m.emit(S::Op::kIMul, S::rdst(o, 1), S::isrc(gi, S::swz_rep(1)), S::isrc(ng, S::swz_rep(0)));
    m.emit(S::Op::kIMul, S::rdst(o, 1), S::rsrc(o, S::swz_rep(0)), imm(lsx));
    m.emit(S::Op::kIAdd, S::rdst(o, 1), S::rsrc(o, S::swz_rep(0)), S::isrc(gi, S::swz_rep(0)));
    m.emit(S::Op::kShl, S::rdst(o, 1), S::rsrc(o, S::swz_rep(0)), imm(4));
    // shared memory initialized by aligned stores of every invocation, then a barrier
    m.emit(S::Op::kShl, S::rdst(a, 1), S::isrc(li, S::swz_rep(0)), imm(2));
    m.emit(S::Op::kMov, S::rdst(v, 1), S::isrc(li, S::swz_rep(0)));
    m.emit(S::Op::kStS, S::Dst{S::File::kNone, 1, false, 0, 0, S::kNoRel}, S::rsrc(a, S::swz_rep(0)), S::rsrc(v));
    m.emit(S::Op::kBarrier);
    for (uint32_t step = 0; step < 6; ++step) {
        // address: index * mul + add, some lanes unaligned, below 0 or past the end
        const uint32_t mul = 1u + rng() % 9u, add = rng() % 64u - 24u;
        m.emit(S::Op::kIMul, S::rdst(a, 1), S::isrc(li, S::swz_rep(0)), imm(mul));
        m.emit(S::Op::kIAdd, S::rdst(a, 1), S::rsrc(a, S::swz_rep(0)), imm(add));
        m.emit(S::Op::kIAdd, S::rdst(v, 0xF), S::isrc(gi, S::swz_rep(0)), S::msrc(m.imm_u(rng(), rng(), rng(), rng())));
        m.emit(S::Op::kMov, S::rdst(c, 1), S::isrc(li, S::swz_rep(0)));
        const uint32_t kind = rng() % 6u;
        const uint8_t mask = static_cast<uint8_t>(1u + rng() % 15u);
        const bool shm = kind >= 3;
        const S::Op ld = shm ? S::Op::kLdS : S::Op::kLdG, sto = shm ? S::Op::kStS : S::Op::kStG;
        const uint8_t unit = static_cast<uint8_t>(rng() % 2u);
        if (kind % 3 == 0) {
            m.emit(ld, S::rdst(r, mask), S::rsrc(a, S::swz_rep(0))).unit = unit;
            m.emit(S::Op::kStG, S::Dst{S::File::kNone, mask, false, 0, 0, S::kNoRel}, S::rsrc(o, S::swz_rep(0)), S::rsrc(r))
                .unit = 2;
        } else if (kind % 3 == 1) {
            // 16 bytes apart: no two lanes store the same dword, whatever order they run in
            m.emit(S::Op::kShl, S::rdst(a, 1), S::isrc(li, S::swz_rep(0)), imm(4));
            m.emit(S::Op::kIAdd, S::rdst(a, 1), S::rsrc(a, S::swz_rep(0)), imm(add));
            m.emit(sto, S::Dst{S::File::kNone, mask, false, 0, 0, S::kNoRel}, S::rsrc(a, S::swz_rep(0)), S::rsrc(v)).unit = unit;
        } else {
            // per-lane addresses (4 * index + 0..3) keep the returned values independent of the lane order
            m.emit(S::Op::kShl, S::rdst(a, 1), S::isrc(li, S::swz_rep(0)), imm(2));
            if (rng() % 3u == 0) m.emit(S::Op::kIAdd, S::rdst(a, 1), S::rsrc(a, S::swz_rep(0)), imm(rng() % 4u));
            S::Inst& at = m.emit(shm ? S::Op::kAtomS : S::Op::kAtomG, S::rdst(r, 1), S::rsrc(a, S::swz_rep(0)),
                                 S::rsrc(v, S::swz_rep(1)), S::rsrc(v, S::swz_rep(2)));
            at.unit = unit, at.atom = static_cast<S::AtomOp>(rng() % 10u);
            if (at.atom == S::AtomOp::kCmpXchg && rng() % 2u) at.src[2] = S::rsrc(c, S::swz_rep(0)); // some compare equal
            m.emit(S::Op::kStG, S::Dst{S::File::kNone, 1, false, 0, 0, S::kNoRel}, S::rsrc(o, S::swz_rep(0)), S::rsrc(r))
                .unit = 2;
        }
        // the steps run in the same order on both sides; the next one writes another output region
        if (rng() % 2u) m.emit(S::Op::kMemBar);
        m.emit(S::Op::kBarrier);
        m.emit(S::Op::kIAdd, S::rdst(o, 1), S::rsrc(o, S::swz_rep(0)), imm(65536u));
    }
    // shared memory contents to the output after the last barrier
    m.emit(S::Op::kShl, S::rdst(a, 1), S::isrc(li, S::swz_rep(0)), imm(2));
    m.emit(S::Op::kLdS, S::rdst(r, 1), S::rsrc(a, S::swz_rep(0)));
    m.emit(S::Op::kStG, S::Dst{S::File::kNone, 1, false, 0, 0, S::kNoRel}, S::rsrc(o, S::swz_rep(0)), S::rsrc(r)).unit = 2;
    return m;
}

// Storage image of the random image checks: target, format, size and the level and layers it views
struct CsImgCase {
    abi::PipeTexTarget target;
    P::PipeFmt fmt;
    uint32_t w, h, d, levels, level, first, layers, pitch;
    bool drv; // driver layout chain (the T# path)
    S::TexTarget ir() const {
        switch (target) {
            case abi::PipeTexTarget::k1D: return S::TexTarget::k1D;
            case abi::PipeTexTarget::k1DArray: return S::TexTarget::k1DArray;
            case abi::PipeTexTarget::k2DArray: return S::TexTarget::k2DArray;
            case abi::PipeTexTarget::k3D: return S::TexTarget::k3D;
            case abi::PipeTexTarget::kBuffer: return S::TexTarget::kBuffer;
            default: return S::TexTarget::k2D;
        }
    }
    P::Texture tex() const {
        P::Texture t;
        t.target = target, t.fmt = fmt, t.width = w, t.height = h, t.depth = d, t.levels = levels, t.pitch = pitch;
        t.first_layer = first, t.layers = layers, t.driver_layout = drv;
        return t;
    }
    size_t bytes() const {
        return pitch ? size_t{pitch} * h : P::linear_size(fmt, target, w, h, d, levels);
    }
};

static CsImgCase cs_img_case(std::mt19937& rng, bool atomics) {
    using T = abi::PipeTexTarget;
    using F = P::PipeFmt;
    static const F kFmts[] = {F::kR8Unorm, F::kR8G8Snorm, F::kR8G8B8A8Unorm, F::kR8G8B8A8Uint, F::kR8Sint, F::kR16Float,
                              F::kR16G16Unorm, F::kR16G16B16A16Sint, F::kR16G16B16A16Float, F::kR32Float, F::kR32G32Uint,
                              F::kR32G32B32A32Float, F::kR32G32B32A32Sint, F::kR10G10B10A2Unorm, F::kR10G10B10A2Uint,
                              F::kR11G11B10Float, F::kR32Uint, F::kR32Sint, F::kR16Snorm, F::kR8G8Uint};
    static const T kTargets[] = {T::k1D, T::k1DArray, T::k2D, T::k2DArray, T::k3D, T::kBuffer};
    CsImgCase c{};
    c.target = kTargets[rng() % 6u];
    c.fmt = atomics && rng() % 4u ? (rng() % 2u ? F::kR32Uint : F::kR32Sint) : kFmts[rng() % 20u];
    c.w = 3u + rng() % 30u, c.h = 1, c.d = 1, c.levels = 1;
    if (c.target == T::k2D || c.target == T::k2DArray || c.target == T::k3D) c.h = 2u + rng() % 9u;
    if (c.target == T::k1DArray || c.target == T::k2DArray || c.target == T::k3D) c.d = 2u + rng() % 4u;
    if (c.target != T::kBuffer && rng() % 3u == 0) c.levels = 2u + rng() % 2u, c.level = rng() % c.levels;
    if (c.target == T::k1DArray || c.target == T::k2DArray) {
        c.first = rng() % c.d;
        c.layers = rng() % 2u ? 0u : 1u + rng() % (c.d - c.first);
    }
    if (c.target == T::k2D && c.levels == 1 && rng() % 2u)
        c.pitch = rng() % 2u ? (c.w * P::fmt_info(c.fmt).bytes + 255u) & ~255u // LINEAR_GENERAL T#
                             : c.w * P::fmt_info(c.fmt).bytes + 4u * (rng() % 5u);
    if (c.levels > 1u && rng() % 2u) c.drv = true;
    return c;
}

// Loads, stores and atomics on four images at coordinates partly outside: unit 0 read, unit 1 written, unit 2 by
// atomics, unit 3 read and written texel by texel; results to storage buffer 0
static S::Module cs_image_module(uint32_t seed, const CsImgCase* ic) {
    abi::PipeCaps caps{};
    pipe_caps_hook(&g_d->base, caps);
    const bool float_xchg = caps.features2 & abi::kPipeFeat2FloatExchange; // else no exchanges of R32F texels
    std::mt19937 rng(seed);
    S::Module m;
    m.stage = S::Stage::kCompute;
    m.local_size[0] = 8, m.local_size[1] = 4;
    const uint32_t gi = m.input(S::Sem::kGlobalId), li = m.input(S::Sem::kLocalIndex), wg = m.input(S::Sem::kGroupId);
    m.sbuf(0, true);
    for (uint8_t u = 0; u < 4; ++u) {
        const P::FmtInfo& fi = P::fmt_info(ic[u].fmt);
        m.image(static_cast<uint8_t>(u + seed % 5u), ic[u].ir(),
                fi.kind == P::kUint ? S::TexRet::kUint : fi.kind == P::kSint ? S::TexRet::kInt : S::TexRet::kFloat, u != 0);
    }
    const uint32_t c = m.temp(), v = m.temp(), r = m.temp(), o = m.temp(), q = m.temp();
    auto imm = [&](uint32_t x) { return S::msrc(m.imm_u(x, x, x, x)); };
    auto unit = [&](uint8_t u) { return static_cast<uint8_t>(u + seed % 5u); };
    // invocation index (global x + 24 * global y) and its 16-byte output slot per step
    m.emit(S::Op::kIMul, S::rdst(q, 1), S::isrc(gi, S::swz_rep(1)), imm(24));
    m.emit(S::Op::kIAdd, S::rdst(q, 1), S::rsrc(q, S::swz_rep(0)), S::isrc(gi, S::swz_rep(0)));
    m.emit(S::Op::kShl, S::rdst(o, 1), S::rsrc(q, S::swz_rep(0)), imm(4));
    auto out = [&](uint32_t src) {
        m.emit(S::Op::kStG, S::Dst{S::File::kNone, 0xF, false, 0, 0, S::kNoRel}, S::rsrc(o, S::swz_rep(0)), S::rsrc(src))
            .unit = 0;
        m.emit(S::Op::kIAdd, S::rdst(o, 1), S::rsrc(o, S::swz_rep(0)), imm(4096));
    };
    // unit 0: coordinates (x * a + b, y - 1, layer of the group) for every lane, some outside
    for (uint32_t k = 0; k < 2; ++k) {
        const uint32_t a = 1u + rng() % 3u, b = rng() % 8u - 3u;
        m.emit(S::Op::kIMul, S::rdst(c, 1), S::isrc(gi, S::swz_rep(0)), imm(a));
        m.emit(S::Op::kIAdd, S::rdst(c, 1), S::rsrc(c, S::swz_rep(0)), imm(b));
        m.emit(S::Op::kIAdd, S::rdst(c, 2), S::isrc(gi, S::swz_rep(1)), imm(~0u));
        m.emit(S::Op::kIAdd, S::rdst(c, 4), S::isrc(wg, S::swz_rep(0)), imm(rng() % 3u - 1u));
        if (ic[0].ir() == S::TexTarget::k1DArray) m.emit(S::Op::kMov, S::rdst(c, 2), S::rsrc(c, S::swz_rep(2)));
        m.emit(S::Op::kMov, S::rdst(c, 8), imm(0));
        m.emit(S::Op::kLdImg, S::rdst(r, 0xF), S::rsrc(c)).unit = unit(0), m.code.back().target = ic[0].ir();
        out(r);
    }
    // texel of the invocation, one per invocation: (x - s, y, group x - 1), 1D arrays (x - s, y as the layer),
    // 1D and buffers (index - s)
    const uint32_t sh = rng() % 3u;
    m.emit(S::Op::kIAdd, S::rdst(c, 1), S::isrc(gi, S::swz_rep(0)), imm(0u - sh));
    m.emit(S::Op::kMov, S::rdst(c, 2), S::isrc(gi, S::swz_rep(1)));
    m.emit(S::Op::kIAdd, S::rdst(c, 4), S::isrc(wg, S::swz_rep(0)), imm(~0u));
    m.emit(S::Op::kMov, S::rdst(c, 8), imm(0));
    const uint32_t c1 = m.temp(), c0 = m.temp();
    m.emit(S::Op::kMov, S::rdst(c1, 0xF), S::rsrc(c));
    m.emit(S::Op::kMov, S::rdst(c1, 4), imm(0));
    m.emit(S::Op::kIAdd, S::rdst(c0, 0xF), S::rsrc(q, S::swz_rep(0)), S::msrc(m.imm_u(0u - sh, 0, 0, 0)));
    // values: integers of the invocation, or floats within [-1.5, 1.5]
    m.emit(S::Op::kIAdd, S::rdst(v, 0xF), S::rsrc(q, S::swz_rep(0)), S::msrc(m.imm_u(rng() % 64u, 1000u, 70000u, 0x80000003u)));
    const uint32_t vf = m.temp();
    m.emit(S::Op::kU2F, S::rdst(vf, 0xF), S::rsrc(v));
    m.emit(S::Op::kMul, S::rdst(vf, 0xF), S::rsrc(vf), S::msrc(m.imm_f(1.0f / 128.0f, -1.0f / 2048.0f, 1.0f / 65536.0f, 0.25f)));
    m.emit(S::Op::kFract, S::rdst(vf, 0xF), S::rsrc(vf));
    m.emit(S::Op::kMad, S::rdst(vf, 0xF), S::rsrc(vf), S::msrc(m.imm_f(3.0f, 3.0f, 3.0f, 3.0f)),
           S::msrc(m.imm_f(-1.5f, -1.5f, -1.5f, -1.5f)));
    auto at = [&](uint8_t u) {
        const S::TexTarget t = ic[u].ir();
        return S::rsrc(t == S::TexTarget::k1DArray ? c1 : t == S::TexTarget::k1D || t == S::TexTarget::kBuffer ? c0 : c);
    };
    auto vals = [&](uint8_t u) { return P::fmt_is_integer(ic[u].fmt) ? S::rsrc(v) : S::rsrc(vf); };
    m.emit(S::Op::kStImg, S::Dst{S::File::kNone, 0xF, false, 0, 0, S::kNoRel}, at(1), vals(1)).unit = unit(1);
    m.code.back().target = ic[1].ir();
    // unit 2: every atomic op on the invocation's texel, results kept
    for (uint32_t k = 0; k < 3; ++k) {
        S::Inst& a = m.emit(S::Op::kAtomImg, S::rdst(r, 1), at(2), S::rsrc(v, S::swz_rep(k)), S::rsrc(q, S::swz_rep(0)));
        a.unit = unit(2), a.target = ic[2].ir(), a.atom = static_cast<S::AtomOp>(rng() % 10u);
        if (ic[2].fmt == P::PipeFmt::kR32Float && a.atom == S::AtomOp::kXchg && !float_xchg) a.atom = S::AtomOp::kAdd;
        m.emit(S::Op::kMov, S::rdst(r, 0xE), S::rsrc(q, S::swz_rep(0)));
        out(r);
    }
    // unit 3: read, change, write back its own texel
    m.emit(S::Op::kLdImg, S::rdst(r, 0xF), at(3)).unit = unit(3), m.code.back().target = ic[3].ir();
    out(r);
    if (P::fmt_is_integer(ic[3].fmt)) m.emit(S::Op::kIAdd, S::rdst(r, 0xF), S::rsrc(r), S::rsrc(v));
    else m.emit(S::Op::kMul, S::rdst(r, 0xF), S::rsrc(r), S::msrc(m.imm_f(-0.5f, 0.5f, 0.25f, -1.0f)));
    m.emit(S::Op::kStImg, S::Dst{S::File::kNone, 0xF, false, 0, 0, S::kNoRel}, at(3), S::rsrc(r)).unit = unit(3);
    m.code.back().target = ic[3].ir();
    (void)li;
    return m;
}

// Device generation g, the upload shader compiled again for it on next use; returns the previous one
static GcnGen set_gen(GcnGen g) {
    const GcnGen o = g_d->gen;
    g_d->gen = g;
    for (MetaSh m : {kMetaUpload, kMetaDownload}) {
        if (g_d->meta_sh[m]) pipe_shader_destroy_hook(&g_d->base, reinterpret_cast<P::Shader*>(g_d->meta_sh[m]));
        g_d->meta_sh[m] = nullptr;
    }
    return o;
}

// The GPU going idle runs what the ring holds (uploads before a wrap of the vertex pool reuses their staging)
static void cs_idle() {
    std::string e;
    if (!cs_run_ring(e)) std::printf("cs_idle: %s\n", e.c_str());
}

static void compute_tests() {
    FbDev* fb = &g_d->base;
    const GcnGen gen0 = set_gen(GcnGen::kVi); // the emulator runs GFX8 code
    void (*idle0)() = g_on_idle;
    g_on_idle = cs_idle;
    if (g_d->meta_sh[kMetaClampGroups]) pipe_shader_destroy_hook(fb, reinterpret_cast<P::Shader*>(g_d->meta_sh[kMetaClampGroups]));
    g_d->meta_sh[kMetaClampGroups] = nullptr;
    abi::PipeCaps caps{};
    pipe_caps_hook(fb, caps);
    CHECK((caps.features & abi::kPipeFeatCompute) && caps.max_cs_threads == 1024u && caps.max_cs_shared == 32768u);

    { // ssbo.comp: push constant, OpArrayLength, partial dispatch range
        CsKernel k;
        CHECK(k.from_spirv(cs_blobs::spv_ssbo, cs_blobs::spv_ssbo_len));
        k.create();
        CHECK(k.sh && k.sh->sbuf_mask == 3u && k.sh->local_size[0] == 64u);
        std::vector<uint32_t> in(200), out(257, 0xdeadbeefu);
        for (uint32_t i = 0; i < in.size(); ++i) in[i] = i * 3;
        k.binding(0, in.data(), in.size() * 4), k.binding(1, out.data(), out.size() * 4);
        const uint32_t add = 5;
        k.push.assign(reinterpret_cast<const uint8_t*>(&add), reinterpret_cast<const uint8_t*>(&add) + 4);
        const uint32_t g[3] = {4, 1, 1};
        CHECK(cs_check(k, g, "ssbo") && k.word(1, 0) == 200u && k.word(1, 1 + 199) == 199u * 6u + 5u);
        // the dispatch packets: registers, then DISPATCH_DIRECT with the initiator, a CS partial flush after it
        const std::vector<uint32_t> ring = g_ring;
        bool direct = false, flush = false;
        uint32_t rsrc2 = 0, nth = 0;
        for (size_t i = 0; i < ring.size();) {
            const uint32_t op = (ring[i] >> 8) & 0xFFu, n = ((ring[i] >> 16) & 0x3FFFu) + 1u;
            if ((ring[i] & 0xFFFF0000u) == 0xDEAD0000u) { ++i; continue; }
            if (op == kPm4SetShReg && kPm4ShRegBase + ring[i + 1] * 4u == kShComputePgmRsrc1) rsrc2 = ring[i + 3];
            if (op == kPm4SetShReg && kPm4ShRegBase + ring[i + 1] * 4u == kShComputeNumThreadX) nth = ring[i + 2];
            if (op == kPm4DispatchDirect)
                direct = (ring[i] & kPm4ShaderTypeCompute) && ring[i + 1] == 4u && ring[i + 4] == 0x45u;
            if (op == kPm4EventWrite && ring[i + 1] == ((4u << 8) | kEventCsPartialFlush)) flush = direct;
            i += 1u + n;
        }
        CHECK(direct && flush && nth == 64u);
        CHECK(((rsrc2 >> 1) & 31u) == kGcnCsUserSgprs && ((rsrc2 >> 7) & 7u) == 7u && ((rsrc2 >> 11) & 3u) == 0u);
        // nothing runs for an empty or oversized grid
        reset();
        P::Dispatch d0;
        d0.groups[1] = 0;
        CHECK(pipe_dispatch_hook(fb, k.st, d0) && g_ring.empty());
        d0.groups[1] = P::kMaxGroups + 1u;
        CHECK(pipe_dispatch_hook(fb, k.st, d0) && g_ring.empty());
        // storage buffers must be dword aligned
        d0.groups[1] = 1, k.st.sbuf[0].vram += 2;
        CHECK(!pipe_dispatch_hook(fb, k.st, d0) && why(*g_d, "storage buffer alignment", 0));
        k.destroy();
    }
    { // reduce.comp: 128 invocations (two waves), LDS, barriers in a loop
        CsKernel k;
        CHECK(k.from_spirv(cs_blobs::spv_reduce, cs_blobs::spv_reduce_len));
        k.create();
        CHECK(k.sh && k.sh->lds_bytes == 512u);
        std::vector<float> v(128 * 3), sum(3, -1.0f);
        for (uint32_t i = 0; i < v.size(); ++i) v[i] = float(i % 17);
        k.binding(0, v.data(), v.size() * 4), k.binding(1, sum.data(), sum.size() * 4);
        const uint32_t g[3] = {3, 1, 1};
        CHECK(cs_check(k, g, "reduce"));
        k.destroy();
    }
    { // atomics.comp: 8 x 4 groups, buffer and LDS atomics
        CsKernel k;
        CHECK(k.from_spirv(cs_blobs::spv_atomics, cs_blobs::spv_atomics_len));
        k.create();
        CHECK(k.sh && k.sh->tid_comps == 2u);
        uint32_t c[14] = {0, 1000, static_cast<uint32_t>(-1000), 0, ~0u, 0, 0, 0};
        k.binding(0, c, sizeof c);
        const uint32_t g[3] = {3, 2, 1};
        CHECK(cs_check(k, g, "atomics") && k.word(0, 0) == 192u && k.word(0, 7) == 77u);
        k.destroy();
    }
    { // layout.comp: std430 structs and row-major matrices, specialization constant workgroup size
        const uint32_t lx = 16;
        const S::SpecEntry se = {3, 0, 4};
        CsKernel k;
        CHECK(k.from_spirv(cs_blobs::spv_layout, cs_blobs::spv_layout_len, &se, 1, &lx, 4));
        k.create();
        std::vector<float> b(44 + 16 * 4, 0.0f);
        for (uint32_t i = 0; i < b.size(); ++i) b[i] = float(i % 7) - 2.0f;
        k.binding(0, b.data(), b.size() * 4);
        const uint32_t g[3] = {1, 1, 1};
        CHECK(cs_check(k, g, "layout"));
        k.destroy();
    }
    { // indirect.comp: counts from memory through the internal clamping dispatch
        CsKernel k;
        CHECK(k.from_spirv(cs_blobs::spv_indirect, cs_blobs::spv_indirect_len));
        k.create();
        CHECK(k.sh && k.sh->tid_comps == 3u);
        std::vector<uint32_t> o(2 * 3 * 8 * 4, 0);
        k.binding(0, o.data(), o.size() * 4);
        const uint32_t g[3] = {0, 0, 0}, ind[3] = {2, 3, 1};
        uint32_t nd = 0;
        std::string e;
        CHECK(k.run(g, ind, &e, &nd) && nd == 2u && k.word(0, 3) == 6u);
        if (!e.empty()) std::printf("compute indirect: %s\n", e.c_str());
        // the counts the CP reads are clamped by the GPU: one above kMaxGroups runs nothing
        const uint32_t big[3] = {2, P::kMaxGroups + 1u, 1};
        CHECK(cs_check(k, g, "indirect oversized", big));
        const uint32_t zero[3] = {2, 0, 1};
        CHECK(cs_check(k, g, "indirect zero", zero));
        // the indirect buffer is read as dwords
        P::Dispatch d;
        d.indirect = {(4u << 20) + 2u, 12u};
        reset();
        CHECK(!pipe_dispatch_hook(fb, k.st, d) && why(*g_d, "indirect buffer alignment"));
        k.destroy();
    }
    { // image.comp: load RGBA8, store R32F, atomics on R32UI, store into a 2D array layer
        CsKernel k;
        CHECK(k.from_spirv(cs_blobs::spv_image, cs_blobs::spv_image_len));
        k.create();
        CHECK(k.sh && k.sh->img_count == 4u);
        const uint32_t w = 8, h = 4;
        std::vector<uint8_t> src(w * h * 4);
        for (uint32_t i = 0; i < w * h; ++i) src[i * 4] = uint8_t(i * 8), src[i * 4 + 1] = 0, src[i * 4 + 2] = 255, src[i * 4 + 3] = 255;
        std::vector<float> lum(w * h, -1);
        std::vector<uint32_t> hist(4, 0), arr(w * h * 2 * 4, 0);
        k.image(0, src.data(), P::PipeFmt::kR8G8B8A8Unorm, w, h);
        k.image(1, lum.data(), P::PipeFmt::kR32Float, w, h);
        k.image(2, hist.data(), P::PipeFmt::kR32Uint, 4, 1);
        k.image(3, arr.data(), P::PipeFmt::kR32G32B32A32Uint, w, h, 2);
        const uint32_t g[3] = {2, 1, 1};
        CHECK(cs_check(k, g, "image") && rdu(k.iat[k.r.images[3].unit] + (w * h + 9) * 16 + 12) == 9u);
        // formats the typed buffer path has no stores for, and texels off their component alignment
        P::Texture t = k.st.img[k.r.images[1].unit].tex;
        P::Image& im = k.st.img[k.r.images[1].unit];
        im.tex.fmt = P::PipeFmt::kB8G8R8A8Unorm;
        reset();
        CHECK(!k.run(g) && why(*g_d, "storage image format", pipe_ev(P::PipeFmt::kB8G8R8A8Unorm)));
        im.tex = t, im.tex.pitch = w * 4 + 2, im.tex.height = h - 1;
        reset();
        CHECK(!k.run(g) && why(*g_d, "storage image alignment", k.r.images[1].unit));
        im.tex = t;
        k.destroy();
    }
    { // a level of a 2D array in the colour chain layout (POW2_PAD levels) loaded and stored as gpu::sw does linearly
        P::Texture t;
        t.target = abi::PipeTexTarget::k2DArray, t.fmt = P::PipeFmt::kR16G16B16A16Float, t.width = 37, t.height = 6;
        t.depth = 3, t.levels = 3, t.first_layer = 1, t.layers = 2;
        const size_t lin = P::linear_size(t.fmt, t.target, t.width, t.height, t.depth, t.levels);
        GcnTexLevel cl;
        CHECK(gcn_tex_level(8, t.width, t.height, t.depth, false, t.levels, 0, 0, cl));
        const uint64_t total = cl.total;
        std::vector<uint8_t> px(lin);
        std::mt19937 rng(77);
        for (size_t i = 0; i < px.size(); ++i) px[i] = static_cast<uint8_t>(rng() & (i & 1 ? 0xBB : 0xFF)); // no NaN
        CsKernel k;
        S::Module& m = k.m;
        m.stage = S::Stage::kCompute, m.local_size[0] = 8, m.local_size[1] = 4;
        const uint32_t gi = m.input(S::Sem::kGlobalId), wg = m.input(S::Sem::kGroupId);
        m.sbuf(0, true), m.image(3, S::TexTarget::k2DArray, S::TexRet::kFloat, true);
        const uint32_t c = m.temp(), r = m.temp(), o = m.temp();
        m.emit(S::Op::kMov, S::rdst(c, 3), S::isrc(gi));
        // layer and output region by the group's z: groups of one texel would race between its load and store
        m.emit(S::Op::kIAdd, S::rdst(c, 4), S::isrc(wg, S::swz_rep(2)), S::msrc(m.imm_u(~0u, 0, 0, 0)));
        m.emit(S::Op::kMov, S::rdst(c, 8), S::msrc(m.imm_u(0, 0, 0, 0)));
        const uint32_t o2 = m.temp();
        m.emit(S::Op::kIMul, S::rdst(o, 1), S::isrc(gi, S::swz_rep(1)), S::msrc(m.imm_u(64, 0, 0, 0)));
        m.emit(S::Op::kIAdd, S::rdst(o, 1), S::rsrc(o, S::swz_rep(0)), S::isrc(gi, S::swz_rep(0)));
        m.emit(S::Op::kIMul, S::rdst(o2, 1), S::isrc(wg, S::swz_rep(2)), S::msrc(m.imm_u(1024, 0, 0, 0)));
        m.emit(S::Op::kIAdd, S::rdst(o, 1), S::rsrc(o, S::swz_rep(0)), S::rsrc(o2, S::swz_rep(0)));
        m.emit(S::Op::kShl, S::rdst(o, 1), S::rsrc(o, S::swz_rep(0)), S::msrc(m.imm_u(4, 0, 0, 0)));
        m.emit(S::Op::kLdImg, S::rdst(r, 0xF), S::rsrc(c)).unit = 3, m.code.back().target = S::TexTarget::k2DArray;
        m.emit(S::Op::kStG, S::Dst{S::File::kNone, 0xF, false, 0, 0, S::kNoRel}, S::rsrc(o, S::swz_rep(0)), S::rsrc(r)).unit = 0;
        m.emit(S::Op::kMul, S::rdst(r, 0xF), S::rsrc(r), S::msrc(m.imm_f(0.5f, 0.25f, 1.0f, 0.75f)));
        m.emit(S::Op::kStImg, S::Dst{S::File::kNone, 0xF, false, 0, 0, S::kNoRel}, S::rsrc(c), S::rsrc(r)).unit = 3;
        m.code.back().target = S::TexTarget::k2DArray;
        const char* ve = nullptr;
        CHECK(S::validate(m, &ve));
        k.create();
        std::vector<uint8_t> out(4096 * 16, 0xEE);
        k.buf(0, out.data(), out.size());
        k.img(3, t, 1, px.data(), px.size(), 0, false);
        // the chain copy of the linear texels; the driver places it
        k.next = (k.next + 255u) & ~uint64_t{255};
        const uint64_t chain = k.next;
        k.next += total + 256u;
        auto each = [&](auto&& f) {
            for (uint32_t l = 0; l < t.levels; ++l)
                for (uint32_t z = 0; z < t.depth; ++z) {
                    GcnTexLevel lv;
                    gcn_tex_level(8, t.width, t.height, t.depth, false, t.levels, l, z, lv);
                    const uint32_t w = t.width >> l ? t.width >> l : 1, h = t.height >> l ? t.height >> l : 1;
                    P::Texture tl = t;
                    tl.first_layer = 0;
                    const uint64_t lo = P::linear_offset(tl, l, z);
                    for (uint32_t y = 0; y < h; ++y) f(chain + lv.off + uint64_t{y} * lv.pitch_px * 8, lo + uint64_t{y} * w * 8, w * 8);
                }
        };
        each([&](uint64_t co, uint64_t lo, uint32_t n) { std::memcpy(&g_vram[co], &px[lo], n); });
        k.st.img[3].tex.mem = {chain, total}, k.st.img[3].tex.driver_layout = true;
        const uint32_t g[3] = {2, 2, 3};
        g_d->tex_2d = false; // the linear chain laid out above
        CHECK(cs_check(k, g, "colour chain image"));
        g_d->tex_2d = true;
        bool same = true;
        each([&](uint64_t co, uint64_t lo, uint32_t n) { same &= !std::memcmp(&g_vram[co], &k.imhost[3][lo], n); });
        CHECK(same && std::memcmp(px.data(), k.imhost[3].data(), px.size()));
        k.destroy();
    }
    { // textures of compute shaders: formats checked as for draws, unnormalized samplers in the S#
        CHECK(caps.max_gather_comps == 4u);
        CHECK(caps.max_texel_buffer == kGcnMaxTexelBuffer &&
              (caps.features & (abi::kPipeFeatTexCompressed | abi::kPipeFeatTexRgtc | abi::kPipeFeatSrgb |
                                abi::kPipeFeatFmtWide)) == (abi::kPipeFeatTexCompressed | abi::kPipeFeatTexRgtc |
                                                            abi::kPipeFeatSrgb | abi::kPipeFeatFmtWide));
        auto module = [](S::Op op, S::TexTarget t, S::TexRet ret) {
            S::Module m;
            m.stage = S::Stage::kCompute, m.local_size[0] = 64;
            const uint32_t gi = m.input(S::Sem::kGlobalId);
            m.sbuf(0, true);
            m.sampler(0, t, ret);
            const uint32_t c = m.temp(), r = m.temp(), a = m.temp();
            m.emit(S::Op::kU2F, S::rdst(c, 0xF), S::isrc(gi));
            m.emit(S::Op::kMul, S::rdst(c, 0xF), S::rsrc(c), S::msrc(m.imm_f(0.01f, 0.02f, 0.5f, 0.0f)));
            m.emit(op, S::rdst(r), S::rsrc(c), S::msrc(m.imm_u(0, 0, 0, 0))).unit = 0, m.code.back().target = t;
            m.emit(S::Op::kShl, S::rdst(a, 1), S::isrc(gi, S::swz_rep(0)), S::msrc(m.imm_u(4, 0, 0, 0)));
            m.emit(S::Op::kStG, S::Dst{S::File::kNone, 0xF, false, 0, 0, S::kNoRel}, S::rsrc(a, S::swz_rep(0)), S::rsrc(r)).unit = 0;
            return m;
        };
        const uint32_t g[3] = {1, 1, 1};
        std::vector<uint32_t> out(256, 0);
        {
            CsKernel k;
            k.m = module(S::Op::kTg4, S::TexTarget::kCube, S::TexRet::kUint);
            k.create();
            CHECK(k.sh);
            k.buf(0, out.data(), out.size() * 4);
            P::Texture& t = k.st.tex[2][0].tex;
            t.target = abi::PipeTexTarget::kCube, t.fmt = P::PipeFmt::kR8G8B8A8Uint, t.width = t.height = 64, t.depth = 6;
            t.mem = {6u << 20, 64u * 64u * 4u * 6u};
            reset();
            CHECK(pipe_dispatch_hook(fb, k.st, P::Dispatch{{1, 1, 1}, {}}));
            t.fmt = P::PipeFmt::kR32G32B32Uint;
            reset();
            CHECK(!pipe_dispatch_hook(fb, k.st, P::Dispatch{{1, 1, 1}, {}}) &&
                  why(*g_d, "texture format", pipe_ev(P::PipeFmt::kR32G32B32Uint)));
            k.destroy();
        }
        {
            CsKernel k;
            k.m = module(S::Op::kTxl, S::TexTarget::k2D, S::TexRet::kFloat);
            k.create();
            k.buf(0, out.data(), out.size() * 4);
            P::TexBinding& tb = k.st.tex[2][0];
            tb.tex.fmt = P::PipeFmt::kR32G32B32Float, tb.tex.width = tb.tex.height = 64, tb.tex.mem = {6u << 20, 49152u};
            reset();
            CHECK(!pipe_dispatch_hook(fb, k.st, P::Dispatch{{1, 1, 1}, {}}) &&
                  why(*g_d, "texture format", pipe_ev(P::PipeFmt::kR32G32B32Float)));
            tb.tex.fmt = P::PipeFmt::kR8G8B8A8Unorm, tb.samp.unnormalized = true, tb.samp.mip = abi::PipeMipFilter::kNone;
            reset();
            CHECK(pipe_dispatch_hook(fb, k.st, P::Dispatch{{1, 1, 1}, {}}));
            uint64_t tab = 0;
            for (size_t i = 0; i < g_ring.size();) {
                const uint32_t op = (g_ring[i] >> 8) & 0xFFu, n = ((g_ring[i] >> 16) & 0x3FFFu) + 1u;
                if ((g_ring[i] & 0xFFFF0000u) == 0xDEAD0000u) { ++i; continue; }
                if (op == kPm4SetShReg && kPm4ShRegBase + g_ring[i + 1] * 4u == kShComputeUserData0)
                    tab = g_ring[i + 2] | uint64_t{g_ring[i + 3]} << 32;
                i += 1u + n;
            }
            CHECK(tab && (rdu(tab + 32) >> 15 & 1u));
            k.destroy();
        }
        (void)g;
    }
    { // piglit clearbuffer-depth-cs-probe: texelFetch of a 160x160 Z24S8 depth texture (DB layout) by 160x160
      // single-invocation groups, mismatches counted by an atomic counter
        for (uint32_t drv = 0; drv < 2; ++drv) {
            CsKernel k;
            S::Module& m = k.m;
            m.stage = S::Stage::kCompute, m.local_size[0] = m.local_size[1] = m.local_size[2] = 1;
            const uint32_t gi = m.input(S::Sem::kGlobalId);
            m.sbuf(0, true);
            m.sampler(0, S::TexTarget::k2D, S::TexRet::kFloat);
            const uint32_t c = m.temp(), r = m.temp();
            m.emit(S::Op::kMov, S::rdst(c, 3), S::isrc(gi));
            m.emit(S::Op::kTxf, S::rdst(r, 1), S::rsrc(c), S::msrc(m.imm_u(0, 0, 0, 0))).unit = 0, m.code.back().target = S::TexTarget::k2D;
            m.emit(S::Op::kAdd, S::rdst(c, 1), S::rsrc(r, S::swz_rep(0)), S::msrc(m.imm_f(-0.2f, 0, 0, 0)));
            S::Src ac = S::rsrc(c, S::swz_rep(0));
            ac.abs = true;
            m.emit(S::Op::kSgt, S::rdst(r, 1), ac, S::msrc(m.imm_f(0.001f, 0, 0, 0)));
            m.emit(S::Op::kIf, S::Dst{}, S::rsrc(r, S::swz_rep(0)));
            S::Inst& at = m.emit(S::Op::kAtomG, S::rdst(r, 1), S::msrc(m.imm_u(0, 0, 0, 0)), S::msrc(m.imm_u(1, 0, 0, 0)),
                                 S::msrc(m.imm_u(1, 0, 0, 0)));
            at.unit = 0, at.atom = S::AtomOp::kAdd;
            m.emit(S::Op::kEndIf);
            k.create();
            CHECK(k.sh);
            uint32_t count = 0;
            k.buf(0, &count, 4);
            const uint32_t w = 160, h = 160;
            std::vector<uint32_t> z(size_t{w} * h);
            for (uint32_t i = 0; i < w * h; ++i) // 0.2 but in one texel per row, stencil 0x5A
                z[i] = (i % w == i / w ? 0x800000u : static_cast<uint32_t>(0.2 * 0xFFFFFF + 0.5)) | 0x5Au << 24;
            P::Texture t;
            t.fmt = P::PipeFmt::kZ24UnormS8Uint, t.width = w, t.height = h, t.depth = 1, t.levels = 1;
            t.target = abi::PipeTexTarget::k2D, t.driver_layout = drv != 0;
            {
                k.next = ((k.next + 255u) & ~uint64_t{255});
                const uint64_t at0 = k.next;
                if (t.driver_layout) {
                    const uint64_t sz = pipe_tex_size_hook(&g_d->base, t);
                    CHECK(sz != 0);
                    t.mem = {at0, sz};
                    CHECK(pipe_tex_write_hook(&g_d->base, t, 0, 0, 0, 0, w, h, z.data()));
                    k.next += sz + 64u;
                } else {
                    t.mem = {at0, z.size() * 4};
                    std::memcpy(&g_vram[at0], z.data(), z.size() * 4);
                    k.next += z.size() * 4 + 64u;
                }
            }
            k.st.tex[2][0].tex = t;
            P::Texture lt = t;
            lt.driver_layout = false, lt.mem = {reinterpret_cast<uint64_t>(z.data()), z.size() * 4};
            k.ref.tex[2][0].tex = lt;
            for (P::State* sp : {&k.st, &k.ref}) sp->tex[2][0].samp.mip = abi::PipeMipFilter::kNone;
            const uint32_t g[3] = {w, h, 1};
            if (!drv) { // the compute switch refuses dispatches
                g_d->compute = false;
                reset();
                CHECK(!pipe_dispatch_hook(&g_d->base, k.st, P::Dispatch{{1, 1, 1}, {}}) && why(*g_d, "compute switched off"));
                g_d->compute = true;
            }
            std::string why_not;
            const bool ok = k.run(g, nullptr, &why_not);
            uint32_t got = 0;
            std::memcpy(&got, &g_vram[k.at[0]], 4);
            if (!ok || got != w) std::printf("clearbuffer-depth-cs-probe drv %u: %s, counter %u (sw %u)\n", drv, why_not.c_str(), got,
                                             k.host[0].size() >= 4 ? *reinterpret_cast<uint32_t*>(k.host[0].data()) : 0u);
            CHECK(ok && got == w);
            k.destroy();
        }
    }
    { // more images than the table holds
        S::Module m;
        m.stage = S::Stage::kCompute;
        for (uint8_t u = 0; u <= kGcnMaxImages; ++u) m.image(u, S::TexTarget::k2D, S::TexRet::kFloat, false);
        GcnShaderProg prog;
        GcnPipeShader meta;
        CHECK(!gcn_compile_pipe_shader(GcnGen::kVi, m, prog, meta));
        m.images.pop();
        CHECK(gcn_compile_pipe_shader(GcnGen::kVi, m, prog, meta) && meta.img_count == kGcnMaxImages);
        // the last entry within the SI / CIK SMRD offsets
        const uint32_t c = m.temp(), r = m.temp();
        m.local_size[0] = 64, m.images[15].writes = true;
        m.emit(S::Op::kMov, S::rdst(c, 0xF), S::msrc(m.imm_u(1, 2, 0, 0)));
        m.emit(S::Op::kLdImg, S::rdst(r, 0xF), S::rsrc(c)).unit = 15;
        m.emit(S::Op::kStImg, S::Dst{S::File::kNone, 0xF, false, 0, 0, S::kNoRel}, S::rsrc(c), S::rsrc(r)).unit = 15;
        for (GcnGen gen : {GcnGen::kSi, GcnGen::kCik, GcnGen::kVi})
            CHECK(gcn_compile_pipe_shader(gen, m, prog, meta));
    }
    { // MIMG storage image opcodes per generation: load, store, add and cmpswap (GLC, two data registers), DA layers
        for (GcnGen gen : {GcnGen::kSi, GcnGen::kCik, GcnGen::kVi}) {
            S::Module m;
            m.stage = S::Stage::kCompute;
            m.local_size[0] = 64;
            m.image(0, S::TexTarget::k2DArray, S::TexRet::kUint, false);
            m.images[0].writes = true;
            const uint32_t c = m.temp(), r = m.temp();
            m.emit(S::Op::kMov, S::rdst(c, 0xF), S::msrc(m.imm_u(1, 2, 0, 0)));
            m.emit(S::Op::kLdImg, S::rdst(r, 0xF), S::rsrc(c)).unit = 0;
            m.emit(S::Op::kStImg, S::Dst{S::File::kNone, 0xF, false, 0, 0, S::kNoRel}, S::rsrc(c), S::rsrc(r)).unit = 0;
            for (S::AtomOp a : {S::AtomOp::kAdd, S::AtomOp::kCmpXchg}) {
                S::Inst& i = m.emit(S::Op::kAtomImg, S::rdst(r, 1), S::rsrc(c), S::rsrc(r, S::swz_rep(0)), S::rsrc(r, S::swz_rep(1)));
                i.unit = 0, i.atom = a;
            }
            m.emit(S::Op::kStImg, S::Dst{S::File::kNone, 0xF, false, 0, 0, S::kNoRel}, S::rsrc(c), S::rsrc(r)).unit = 0;
            for (S::Inst& i : m.code) i.target = S::TexTarget::k2DArray;
            GcnShaderProg prog;
            GcnPipeShader meta;
            CHECK(gcn_compile_pipe_shader(gen, m, prog, meta));
            const bool vi = gen == GcnGen::kVi;
            const uint32_t want[] = {0x00u << 18 | 0xF00u, 0x08u << 18 | 0xF00u, (vi ? 0x12u : 0x11u) << 18 | 0x2100u,
                                     (vi ? 0x11u : 0x10u) << 18 | 0x2300u};
            uint32_t found = 0;
            for (uint32_t k = 0; k + 1 < prog.count; ++k) {
                const uint32_t w = prog.code[k];
                if ((w & 0xFC000000u) != 0xF0000000u) continue;
                for (uint32_t j = 0; j < 4; ++j)
                    if ((w & (0x7Fu << 18 | 0x2F00u)) == want[j] && (w & 1u << 14) && (w & 1u << 12)) found |= 1u << j;
                ++k;
            }
            CHECK(found == 0xFu);
        }
    }
    { // random image accesses against gpu::sw: targets, formats, levels, layer views, pitches, all atomics
        uint32_t good = 0, runs = 0;
        const uint64_t lanes0 = GcnEmu::image_lanes();
        for (uint32_t seed = 1; seed <= 60; ++seed) {
            std::mt19937 rng(seed * 31u);
            CsImgCase ic[4];
            for (uint8_t u = 0; u < 4; ++u) ic[u] = cs_img_case(rng, u == 2);
            CsKernel k;
            k.m = cs_image_module(seed, ic);
            k.oob_alpha = true;
            const char* ve = nullptr;
            if (!S::validate(k.m, &ve)) {
                std::printf("compute image %u: %s\n", seed, ve);
                continue;
            }
            k.create();
            ++runs;
            if (!k.sh) {
                std::printf("compute image %u: not compiled\n", seed);
                continue;
            }
            for (uint8_t u = 0; u < 4; ++u) {
                std::vector<uint8_t> px(ic[u].bytes());
                for (uint8_t& x : px) x = static_cast<uint8_t>(rng());
                const P::FmtInfo& fi = P::fmt_info(ic[u].fmt);
                if (u == 2 || fi.kind == P::kFloat) // no NaN patterns to convert
                    for (size_t i = 0; i < px.size(); ++i) px[i] &= 0x3F;
                if (fi.kind == P::kFloat && fi.bytes == 4u * fi.comps) // nor f32 denormals the shader flushes
                    for (size_t i = 3; i < px.size(); i += 4) px[i] |= 0x30;
                if (seed % 7u != 3u || u != 1) k.img(static_cast<uint32_t>(u + seed % 5u), ic[u].tex(), ic[u].level, px.data(), px.size());
            }
            std::vector<uint8_t> out(7u * 4096u, 0xEE);
            k.buf(0, out.data(), out.size());
            const uint32_t g[3] = {3, 2, 1};
            std::string e;
            if (k.run(g, nullptr, &e)) ++good;
            else {
                std::printf("compute image %u: %s\n", seed, e.c_str());
                for (uint8_t u = 0; u < 4; ++u)
                    std::printf("  unit %u: target %u fmt %u %ux%ux%u levels %u level %u first %u layers %u pitch %u\n", u,
                                unsigned(ic[u].target), unsigned(ic[u].fmt), ic[u].w, ic[u].h, ic[u].d, ic[u].levels, ic[u].level,
                                ic[u].first, ic[u].layers, ic[u].pitch);
            }
            k.destroy();
        }
        // both descriptor kinds ran: T#s of driver chains and aligned linear levels, V#s of the others
        std::printf("compute image: %llu MIMG lanes\n", static_cast<unsigned long long>(GcnEmu::image_lanes() - lanes0));
        CHECK(runs == 60u && good == runs && GcnEmu::image_lanes() - lanes0 > 1000u);
    }
    { // random accesses against gpu::sw: bounds, alignment, masks, atomics, waves and groups
        uint32_t good = 0, runs = 0;
        // the groups share buffers 0 and 1: gpu::sw runs them in order as the emulator does, on one thread
        const int cpus = gpu::sw_pool::ncpus();
        gpu::sw_pool::detail::Pool::instance().ncpus = 1;
        for (uint32_t seed = 1; seed <= 40; ++seed) {
            const uint32_t lsx = seed % 4 == 0 ? 96 : seed % 4 == 1 ? 64 : seed % 4 == 2 ? 13 : 200;
            const uint32_t threads = lsx * (1 + seed % 2);
            // every dword inside is written before the first barrier (gpu::sw clears shared memory)
            const uint32_t shared = seed % 3 == 0 ? threads * 4 - 4 : seed % 3 == 1 ? threads * 4 : (threads * 2) & ~3u;
            CsKernel k;
            k.m = cs_random_module(seed, lsx, shared);
            const char* ve = nullptr;
            if (!S::validate(k.m, &ve)) {
                std::printf("compute random %u: %s\n", seed, ve);
                continue;
            }
            k.create();
            ++runs;
            if (!k.sh) {
                std::printf("compute random %u: not compiled\n", seed);
                continue;
            }
            std::mt19937 rng(seed * 77u);
            std::vector<uint8_t> b0(1001 + seed % 7), b1(4096 + 3), out(7u * 65536u);
            for (uint8_t& x : b0) x = static_cast<uint8_t>(rng());
            for (uint8_t& x : b1) x = static_cast<uint8_t>(rng());
            k.buf(0, b0.data(), b0.size()), k.buf(1, b1.data(), b1.size()), k.buf(2, out.data(), out.size());
            const uint32_t g[3] = {1 + seed % 3, 1 + seed % 2, 1};
            std::string e;
            uint32_t nd = 0;
            if (k.run(g, nullptr, &e, &nd)) ++good;
            else std::printf("compute random %u (%u x %u, shared %u): %s\n", seed, lsx, k.m.local_size[1], shared, e.c_str());
            k.destroy();
        }
        gpu::sw_pool::detail::Pool::instance().ncpus = cpus;
        CHECK(runs == 40u && good == runs);
    }
    { // 16 waves per workgroup leave each 64 VGPRs: 100 live values spill to the scratch ring, results as gpu::sw
        static uint64_t next_take = 8u << 20;
        fb->vram_take = [](FbDev*, uint64_t bytes, uint64_t align, uint64_t& off) {
            off = (next_take + align - 1u) & ~(align - 1u);
            if (off + bytes > (12u << 20)) return false;
            next_take = off + bytes;
            return true;
        };
        CsKernel k;
        S::Module& m = k.m;
        m.stage = S::Stage::kCompute, m.local_size[0] = 1024;
        const uint32_t gi = m.input(S::Sem::kGlobalId);
        m.sbuf(0, true);
        constexpr uint32_t kLive = 100;
        const uint32_t t = m.temp(kLive), sum = m.temp(), a = m.temp();
        for (uint32_t i = 0; i < kLive; ++i) {
            m.emit(S::Op::kIMul, S::rdst(t + i, 1), S::isrc(gi, S::swz_rep(0)), S::msrc(m.imm_u(i * 2654435761u + 3u, 0, 0, 0)));
            m.emit(S::Op::kXor, S::rdst(t + i, 1), S::rsrc(t + i, S::swz_rep(0)), S::msrc(m.imm_u(i * 40503u, 0, 0, 0)));
        }
        m.emit(S::Op::kMov, S::rdst(sum, 1), S::msrc(m.imm_u(0, 0, 0, 0)));
        for (uint32_t i = kLive; i-- > 0;) {
            m.emit(S::Op::kShl, S::rdst(sum, 1), S::rsrc(sum, S::swz_rep(0)), S::msrc(m.imm_u(1, 0, 0, 0)));
            m.emit(S::Op::kXor, S::rdst(sum, 1), S::rsrc(sum, S::swz_rep(0)), S::rsrc(t + i, S::swz_rep(0)));
        }
        m.emit(S::Op::kShl, S::rdst(a, 1), S::isrc(gi, S::swz_rep(0)), S::msrc(m.imm_u(2, 0, 0, 0)));
        m.emit(S::Op::kStG, S::Dst{S::File::kNone, 1, false, 0, 0, S::kNoRel}, S::rsrc(a, S::swz_rep(0)), S::rsrc(sum)).unit = 0;
        const char* ve = nullptr;
        CHECK(S::validate(m, &ve));
        k.create();
        CHECK(k.sh && k.sh->num_vgprs <= 64u && k.sh->uses_scratch);
        std::vector<uint32_t> out(2048 + 16, 0x55555555u);
        k.buf(0, out.data(), out.size() * 4);
        const uint32_t g[3] = {2, 1, 1};
        CHECK(k.sh && cs_check(k, g, "VGPR pressure") && k.word(0, 2047) != 0x55555555u);
        k.destroy();
        fb->vram_take = nullptr;
    }
    { // workgroups of 16 waves leave each wave at most 64 VGPRs
        S::Module m;
        m.stage = S::Stage::kCompute, m.local_size[0] = 1024;
        GcnShaderProg prog;
        GcnPipeShader meta;
        CHECK(gcn_compile_pipe_shader(GcnGen::kVi, m, prog, meta) && meta.num_vgprs <= 64u);
        m.local_size[1] = 2;
        CHECK(!gcn_compile_pipe_shader(GcnGen::kVi, m, prog, meta)); // more than 1024 invocations
    }
    set_gen(gen0);
    g_on_idle = idle0;
    if (g_d->meta_sh[kMetaClampGroups]) pipe_shader_destroy_hook(fb, reinterpret_cast<P::Shader*>(g_d->meta_sh[kMetaClampGroups]));
    g_d->meta_sh[kMetaClampGroups] = nullptr;
}
