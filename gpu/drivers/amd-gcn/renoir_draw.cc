// Renoir GC 9.3, legacy wave64 VS and PS, one linear or tiled render target.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "drivers/amd-gcn/renoir_draw.h"
#include "core/util/sw_fmt.h"
#include "renoir_layout.h"
#include "drivers/amd-gcn/renoir_texture.h"
#include "drivers/amd-gcn/gcn_pipe_internal.h"
#include "drivers/amd-rdna/rdna_device.h"
#include "drivers/amd-rdna/renoir_cp.h"

namespace fb::rdna {
namespace {
using namespace gcn;
using namespace gcn::pipe_priv;

constexpr uint32_t kPrivate = 2u << 20;
constexpr uint32_t lo(uint64_t v) { return static_cast<uint32_t>(v); }
constexpr uint32_t hi(uint64_t v) { return static_cast<uint32_t>(v >> 32); }
constexpr uint32_t xy(uint32_t x, uint32_t y) { return x | (y << 16); }

#include "renoir_dcc.h"
using renoir_layout::htile_bytes;

// Keep commands and their private uploads alive together until the CP fence.
// The pipe flush hook drains them before a resource is read or overwritten.
struct Batch {
    uint32_t words[kRenoirMaxDwords];
    uint32_t used = 0, upload = 0, sent = 0;
    uint64_t serial = 1;

    bool drain(Device& d) {
        if (!used) return !d.base.hw_lost;
        const uint32_t count = used - sent;
        const auto* start = words + sent;
        sent = 0;
        used = upload = 0;
        ++serial;
        ++d.renoir_batches;
        return renoir_cp_submit(d, start, count);
    }
} batch;

// All offsets are byte addresses (GC 9.3). GFX9 moved the index and IA
// registers to UCONFIG and introduced a separate EPITCH per MRT.
struct Stream {
    uint32_t words[1024];
    uint32_t n;
    void operator()(uint32_t w) {
        if (n < 1024) words[n] = w;
        ++n;
    }
    // Only shadow context state within one batch. Keep a value per dword:
    // writes to DB_Z_INFO and DB_DEPTH_CONTROL overlap longer sequences.
    uint32_t context[1024], valid[32];
    uint32_t programs[2][4], last_offset, last_prim, last_bytes;
    bool bound[2];
    bool changed(uint32_t r, uint32_t v) {
        const uint32_t i = (r - kPm4ContextRegBase) >> 2;
        if (i >= 1024) return true;
        const uint32_t bit = 1u << (i & 31);
        if ((valid[i >> 5] & bit) && context[i] == v) return false;
        context[i] = v;
        valid[i >> 5] |= bit;
        return true;
    }
    void ctx(uint32_t r, uint32_t v) {
        if (changed(r, v)) pm4_set_context_reg(*this, r, v);
    }
    template<unsigned N> void ctx(uint32_t r, const uint32_t (&v)[N]) {
        bool dirty = false;
        for (unsigned i = 0; i < N; ++i) dirty |= changed(r + i * 4, v[i]);
        if (dirty) pm4_set_context_reg_seq(*this, r, v, N);
    }
    void ucfg(uint32_t r, uint32_t v, uint32_t i = 0) {
        (*this)(pm4_type3(i ? 0x7au : kPm4SetUconfigReg, 2));
        (*this)(((r - kPm4UconfigRegBase) >> 2) | (i << 28));
        (*this)(v);
    }

    void begin() {
        n = 0;
        if (batch.used) return;
        bound[0] = bound[1] = false;
        __builtin_memset(valid, 0, sizeof(valid));
        pm4_acquire_mem(*this, kCoherShIcActionEna | kCoherShKcActionEna | kCoherTcActionEna |
                        kCoherTcl1ActionEna | kCoherTcWbActionEna, ~0u, 0xff, 0, 0);
        ctx(0x28b54, 2u << 15); // VGT_SHADER_STAGES_EN, MAX_PRIMGRP_IN_WAVE
        ctx(0x28a40, 0); // VGT_GS_MODE
        ctx(0x28a84, 0); // VGT_PRIMITIVEID_EN
        ctx(0x28b94, 0); // VGT_STRMOUT_CONFIG
        ctx(0x28c58, {14, 16}); // reuse depth, deallocation distance
        ctx(0x28c44, {0, 127u | (1023u << 16)}); // PA_SC_BINNER_CNTL, default bins
        ctx(0x28a48, {0x22, 0x06000109}); // viewport scissor, tile walk, force EOV
        ctx(0x28be4, 0x2d); // pixel center 0.5, round to even, 1/256
        ctx(0x28be8, {0x3f800000, 0x3f800000, 0x3f800000, 0x3f800000});
        ctx(0x28c38, {~0u, ~0u}); // PA_SC_AA_MASK
        ctx(0x2820c, 0xffff); // cliprect rule
        ctx(0x28000, {0, 0, 0, 0x2a}); // disable HiZ, HiS
        ctx(0x28038, {0, 0}); // DB_Z_INFO, DB_STENCIL_INFO
        ctx(0x28800, {0, kGcnDbEqaa, 0xcc0011}); // depth off, single sample, COPY
        ctx(0x2870c, {4, 0, 4}); // POS0 float4, no Z, FP16_ABGR
        ctx(0x286e0, 0); // SPI_BARYC_CNTL
        for (uint32_t i = 1; i < 8; ++i) ctx(0x28c70 + i * 0x3c, 0);
        pm4_set_sh_reg(*this, 0xb118, 0x3fffff); // CU_EN and WAVE_LIMIT, VS and PS
        pm4_set_sh_reg(*this, 0xb11c, 0); // SPI_SHADER_LATE_ALLOC_VS
        pm4_set_sh_reg(*this, 0xb01c, 0x3fffff);
        ucfg(0x30960, 127 | (1u << 20), 4); // IA_MULTI_VGT_PARAM
        ucfg(0x30920, ~0u);
        ucfg(0x30924, 0);
        ucfg(0x3092c, 0); // no primitive restart
        ucfg(0x30968, 0);
    }

    void target(uint64_t mc, uint32_t w, uint32_t h, uint32_t pitch, uint32_t swap, const P::Rect& sc, uint32_t mode = 0, uint64_t size = 0) {
        ctx(0x28030, {0, xy(w, h)});
        ctx(0x28200, {0, 0x80000000u, xy(w, h)});
        ctx(0x28240, {0x80000000u, xy(w, h)});
        ctx(0x28250, {0x80000000u | xy(sc.x, sc.y), xy(sc.x + sc.w, sc.y + sc.h)});
        ctx(0x282d0, {0, 0x3f800000});
        const uint64_t meta = renoir_dcc::address(mc, w, h, pitch, mode, size);
        const uint32_t info = (meta ? 1u << 28 : 0u) | (kGcnCbFmt8_8_8_8 << 2) | (swap << 11) | (1u << 15);
        ctx(0x28c60, {lo(mc >> 8), hi(mc >> 8), (h - 1) | ((w - 1) << 14), 0, info,
                       (1u << 28) | (mode << 18) | (meta ? 3u << 30 : 0u), renoir_dcc::control(meta)});
        renoir_dcc::bind(*this, meta);
        ctx(0x287a0, pitch / 4 - 1);
    }

    void shader(uint32_t reg, uint64_t addr, uint32_t vgprs, uint32_t sgprs, uint32_t comp,
                const uint32_t* user, uint32_t count) {
        const uint32_t rsrc = ((vgprs - 1) >> 2) | (((sgprs - 1) >> 3) << 6) |
                              (0xc0u << 12) | (1u << 21) | (comp << 24);
        const uint32_t prog[] = {lo(addr >> 8), hi(addr >> 8), rsrc, count << 1};
        // Program registers survive draws. User SGPRs point into the
        // per-draw upload area and must be updated independently.
        const unsigned stage = reg == 0xb120 ? 0 : 1;
        if (!bound[stage] || __builtin_memcmp(programs[stage], prog, sizeof(prog))) {
            __builtin_memcpy(programs[stage], prog, sizeof(prog));
            bound[stage] = true;
            pm4_set_sh_reg_seq(*this, reg, prog, 4);
        }
        if (count) pm4_set_sh_reg_seq(*this, reg + 16, user, count);
    }

    bool run(Device& d, uint32_t prim, uint32_t count, uint32_t offset = 0, uint64_t ib = 0, uint32_t bytes = 0, bool queue = false) {
        if (!batch.used || offset != last_offset) ucfg(0x30928, offset);
        if (!batch.used || prim != last_prim) ucfg(0x30908, prim, 1);
        // DRAW_INDEX_AUTO can clobber the index type.
        if (!batch.used || bytes != last_bytes) ucfg(0x3090c, bytes == 4 ? 1 : 0, 2);
        last_offset = offset;
        last_prim = prim;
        last_bytes = bytes;
        if (!batch.used) {
            (*this)(pm4_type3(kPm4NumInstances, 1));
            (*this)(1);
        }
        if (bytes) {
            (*this)(pm4_type3(0x27, 5)); // DRAW_INDEX_2
            (*this)(count); (*this)(lo(ib)); (*this)(hi(ib)); (*this)(count); (*this)(0);
        } else {
            (*this)(pm4_type3(kPm4DrawIndexAuto, 2));
            (*this)(count); (*this)(2);
        }
        if (n > 1024) return false;
        if (!queue) return renoir_cp_submit(d, words, n);
        if (n > kRenoirMaxDwords - batch.used) return false;
        __builtin_memcpy(batch.words + batch.used, words, n * 4);
        batch.used += n;
        // Overlap rasterization with assembly of later draws. The arena
        // stays append-only, even after those earlier packets are visible.
        if (batch.used - batch.sent >= kRenoirPushWords) {
            if (!renoir_cp_push(d, batch.words + batch.sent, batch.used - batch.sent)) return false;
            batch.sent = batch.used;
        }
        return true;
    }
};
Stream cmd;

void upload(Device& d, uint32_t off, const uint32_t* code, uint32_t count) {
    auto* p = reinterpret_cast<volatile uint32_t*>(d.vram + off);
    for (uint32_t i = 0; i < count; ++i) p[i] = abi::cpu_to_le32(code[i]);
}

// SW_64KB_S, 32 bits per pixel. Each 128x128 tile contains 8x8
// microtiles in Morton order, starting with the low bit of the row.
constexpr uint32_t kColorMode = 9;
constexpr uint32_t spread4(uint32_t v) {
    v = (v | (v << 2)) & 0x33;
    return (v | (v << 1)) & 0x55;
}
constexpr uint32_t color_index(uint32_t x, uint32_t y, uint32_t pitch) {
    const uint32_t tile = (y >> 7) * (pitch >> 9) + (x >> 7);
    const uint32_t block = spread4((y >> 3) & 15) | (spread4((x >> 3) & 15) << 1);
    return (tile << 14) | (block << 6) | ((x & 4) << 3) | ((y & 7) << 2) | (x & 3);
}

// A right triangle in a 256x256 private surface. Use vertex id to isolate the
// rasterizer and shaders from the fetch descriptors and the compiler.
const char* triangle(Device& d, uint32_t off) {
    auto* pixels = reinterpret_cast<volatile uint32_t*>(d.vram + off);
    for (uint32_t i = 0; i < 65536; ++i) pixels[i] = 0;
    GcnShaderProg vs, ps;
    vs.gen = ps.gen = GcnGen::kGfx9;
    vs.v_mov_imm32(4, f32_bits(233.f));
    vs.v_mov_imm32(5, f32_bits(13.f));
    vs.v_cmp_u32(2, 129, 0); // VertexID == 1
    vs.v_cndmask_b32(1, 261, 4);
    vs.v_cmp_u32(2, 130, 0); // VertexID == 2
    vs.v_cndmask_b32(2, 261, 4);
    vs.v_mov_b32(3, 128);
    vs.v_mov_b32(4, 242);
    vs.exp_out(12, 1, 2, 3, 4, true, false);
    vs.exp_out(32, 4, 4, 4, 4, false, false);
    vs.s_endpgm();
    ps.v_mov_imm32(0, 0x00003c00); // R=1, G=0
    ps.v_mov_imm32(1, 0x3c000000); // B=0, A=1
    ps.exp_out(0, 0, 1, 0, 0, true, true, 15, true);
    ps.s_endpgm();
    if (vs.overflow || ps.overflow) return "triangle-memory";
    upload(d, off + 0x40000, vs.code.data(), vs.count);
    upload(d, off + 0x40100, ps.code.data(), ps.count);
    cmd.begin();
    cmd.target(d.mc + off, 256, 256, 1024, 1, {31, 77, 177, 132}, kColorMode);
    cmd.ctx(0x28238, {15, 15});
    cmd.ctx(0x28780, 0); // CB_BLEND0_CONTROL
    cmd.ctx(0x2880c, 0x1010);
    cmd.ctx(0x28810, {0x90000, 0, 0x300}); // pre-divided window coordinates
    cmd.ctx(0x286c4, 0);
    cmd.ctx(0x28644, 0);
    cmd.ctx(0x286cc, {2, 2, 0, 1});
    cmd.shader(0xb120, d.mc + off + 0x40000, 8, 8, 0, nullptr, 0);
    cmd.shader(0xb020, d.mc + off + 0x40100, 4, 8, 0, nullptr, 0);
    if (!cmd.run(d, 4, 3)) return "triangle-timeout";
    d.invalidate();
    for (uint32_t y = 0; y < 256; ++y) {
        for (uint32_t x = 0; x < 256; ++x) {
            if (x + y == 245) continue;
            const bool inside = x >= 31 && x < 208 && y >= 77 && y < 209 && x + y < 245;
            if (abi::le32_to_cpu(pixels[color_index(x, y, 1024)]) != (inside ? 0xffff0000u : 0u))
                return inside ? "triangle-color" : "triangle-coverage";
        }
    }
    return nullptr;
}

struct Program {
    mutable uint64_t serial = 0;
    mutable uint32_t offset = 0;
    GcnPipeShader meta;
    GcnShaderProg prog;
};

P::Shader* create(FbDev* b, const S::Module& ir) {
    if (ir.stage != S::Stage::kVertex && ir.stage != S::Stage::kFragment) return nullptr;
    auto* p = gpu::make<Program>();
    if (!p) return nullptr;
    const auto& m = p->meta;
    if (!gcn_compile_pipe_shader(GcnGen::kGfx9, ir, p->prog, p->meta) || !p->prog.count ||
        p->prog.overflow || p->prog.count > 65536 || m.uses_scratch || m.scratch_lane_bytes ||
        m.sbuf_mask || m.img_count || m.writes_mem || m.vs_primid || m.pos_exports != 1 ||
        m.writes_depth || m.writes_mask || m.dual_src || m.interp_sample ||
        (ir.stage == S::Stage::kFragment && m.mrt_mask != 1)) {
        gpu::destroy(p);
        pipe_decline(*b, "Renoir shader");
        return nullptr;
    }
    return reinterpret_cast<P::Shader*>(p);
}

bool client(const FbDev& b, const P::Mem& m) {
    return m.size && m.vram < b.vram_bytes && m.size <= b.vram_bytes - m.vram &&
           (m.vram >= b.vram_heap_start || m.vram + m.size <= b.vram_low_end);
}

// Snapshot host geometry, constants and descriptor tables per draw. Shader
// uploads can be shared until drain() advances the batch serial.
struct Arena {
    Device& d;
    uint32_t next;
    bool emit;
    uint64_t mc(uint32_t off) const { return d.mc + off; }
    uint64_t addr(const P::Mem& mem) const { return mc(d.dcn.fb_off) + mem.vram; }
    volatile uint32_t* ptr(uint32_t off) const {
        return reinterpret_cast<volatile uint32_t*>(d.vram + off);
    }
    uint32_t reserve(uint32_t bytes) {
        if (bytes > d.render + kPrivate - next) return 0;
        uint32_t off = next;
        next += (bytes + 255) & ~255u;
        return off;
    }

    bool vertices(const P::State& st, const GcnPipeShader& vs, uint32_t off, uint32_t last) {
        uint32_t starts[P::kMaxVertexBuffers]{}, ends[P::kMaxVertexBuffers]{}, offsets[P::kMaxVertexBuffers]{};
        for (uint32_t i = 0; i < st.nattrib; ++i) {
            const auto& a = st.attrib[i];
            if (a.location >= 16 || a.slot >= P::kMaxVertexBuffers) return false;
            if (!(vs.attrib_mask & (1u << a.location))) continue;
            const auto& vb = st.vb[a.slot];
            if (vb.divisor || vb.stride >= 16384) return false;
            const uint64_t end = uint64_t{vb.stride} * last + a.offset + P::fmt_info(a.fmt).bytes;
            if (!vb.mem.vram || end > vb.mem.size || end > UINT32_MAX) return false;
            if (!ends[a.slot] || a.offset < starts[a.slot]) starts[a.slot] = a.offset;
            if (end > ends[a.slot]) ends[a.slot] = end;
        }
        for (unsigned i = 0; i < P::kMaxVertexBuffers; ++i) {
            if (!ends[i]) continue;
            const uint32_t bytes = ends[i] - starts[i];
            offsets[i] = reserve(bytes);
            if (!offsets[i]) return false;
            if (emit) __builtin_memcpy(reinterpret_cast<void*>(d.vram + offsets[i]),
                                       reinterpret_cast<const void*>(st.vb[i].mem.vram + starts[i]), bytes);
        }
        auto* vt = ptr(off);
        if (emit)
            for (uint32_t i = 0; i < kGcnVtxTabBytes / 4; ++i) vt[i] = 0;
        uint32_t missing = vs.attrib_mask;
        for (uint32_t i = 0; i < st.nattrib; ++i) {
            const auto& a = st.attrib[i];
            if (a.location >= 16 || a.slot >= P::kMaxVertexBuffers) return false;
            if (!(missing & (1u << a.location))) continue;
            const auto& vb = st.vb[a.slot];
            const auto vf = map_vtx_fmt(a.fmt);
            const uint32_t bytes = P::fmt_info(a.fmt).bytes;
            if (!vf.valid || !offsets[a.slot] ||
                uint64_t{a.offset} + bytes > vb.mem.size) return false;
            const uint32_t avail = ends[a.slot] - a.offset;
            const uint32_t records = vb.stride ? 1 + (avail - bytes) / vb.stride : avail;
            if (emit) write_vsharp(vt + 4 * a.location, mc(offsets[a.slot]) + a.offset - starts[a.slot], vb.stride,
                                   records, vf.data_fmt, vf.num_fmt, vf.swz);
            missing &= ~(1u << a.location);
        }
        if (missing && emit) {
            constexpr uint8_t swz[] = {4, 5, 6, 7};
            for (uint32_t i = 0; i < 16; ++i) {
                if (!(missing & (1u << i))) continue;
                uint32_t c = off + kGcnVtxTabBytes + i * 16;
                upload(d, c, st.attrib_value[i], 4);
                write_vsharp(vt + i * 4, mc(c), 0, 16, kGcnBufFmt32_32_32_32, kGcnBufNumFloat, swz);
            }
        }
        return true;
    }

    bool bind(const P::State& st, uint32_t stage, const Program& p, uint32_t reg, uint32_t vt) {
        const auto& m = p.meta;
        const bool reuse = emit && p.serial == batch.serial;
        const uint32_t code = reuse ? p.offset : reserve(p.prog.count * 4);
        const uint32_t cb = reserve(P::kMaxCbufs * 16);
        const uint32_t tex = reserve(kGcnTexTableDw * 4);
        if (!code || !cb || !tex) return false;
        for (uint32_t i = 0; i < P::kMaxCbufs; ++i) {
            if (!(m.cbuf_mask & (1u << i))) continue;
            const auto& c = st.cb[stage][i];
            if (!c.bytes) return false;
            uint64_t address;
            if (c.cpu) {
                const uint32_t off = reserve(c.bytes);
                if (!off) return false;
                if (emit) __builtin_memcpy(reinterpret_cast<void*>(d.vram + off), c.cpu, c.bytes);
                address = mc(off);
            } else {
                if (!client(d.base, c.mem) || c.bytes > c.mem.size) return false;
                address = addr(c.mem);
            }
            constexpr uint8_t swz[] = {4, 5, 6, 7};
            if (emit) write_vsharp(ptr(cb) + i * 4, address, 0, c.bytes, kGcnBufFmt32_32_32_32, kGcnBufNumFloat, swz);
        }
        for (uint32_t i = 0; i < P::kMaxUnits; ++i) {
            if (!(m.tex_mask & (1u << i))) continue;
            const auto& t = st.tex[stage][i];
            if (!t.bound() || !client(d.base, t.tex.mem) ||
                !renoir_texture(t, addr(t.tex.mem), emit ? ptr(tex) + gcn_tex_dw(i) : nullptr)) return false;
        }
        if (!emit) return true;
        if (!reuse) {
            upload(d, code, p.prog.code.data(), p.prog.count);
            p.serial = batch.serial;
            p.offset = code;
        }
        const auto fc = P::coord_rows(st.rs.flags, st.rs.coord_row, st.color[0].height);
        const uint32_t vs[] = {lo(mc(vt)), hi(mc(vt)), lo(mc(cb)), hi(mc(cb)), lo(mc(tex)), hi(mc(tex)), 0};
        const uint32_t ps[] = {lo(mc(tex)), hi(mc(tex)), lo(mc(cb)), hi(mc(cb)), f32_bits(fc.offset), f32_bits(fc.scale)};
        cmd.shader(reg, mc(code), m.num_vgprs, m.num_sgprs, stage || !m.uses_instance_id ? 0 : 3, stage ? ps : vs, stage ? 6 : 7);
        return true;
    }
};

void raster(const P::State& st, const GcnPipeShader& vs, const GcnPipeShader& fs) {
    const auto& vp = st.vp;
    const auto flags = st.rs.flags;
    const bool half = flags & abi::kPipeRsClipHalfZ;
    const float dz = vp.zfar - vp.znear;
    cmd.ctx(0x2843c, {f32_bits(vp.w * .5f), f32_bits(vp.x + vp.w * .5f),
                      f32_bits(vp.h * .5f), f32_bits(vp.y + vp.h * .5f),
                      f32_bits(half ? dz : dz * .5f), f32_bits(half ? vp.znear : (vp.znear + vp.zfar) * .5f)});
    const auto c = st.rs.cull;
    uint32_t su = (c == abi::PipeCull::kFront || c == abi::PipeCull::kFrontAndBack ? 1u : 0u) |
                  (c == abi::PipeCull::kBack || c == abi::PipeCull::kFrontAndBack ? 2u : 0u) |
                  (flags & abi::kPipeRsFrontCcw ? 0u : 4u) | (flags & abi::kPipeRsFlatFirst ? 0u : 1u << 19);
    if (flags & abi::kPipeRsOffsetFill) {
        su |= 3u << 11;
        const uint32_t scale = f32_bits(st.rs.offset_factor * 16.f);
        const uint32_t units = f32_bits(st.rs.offset_units);
        // All supported depth formats use a D32_FLOAT hardware surface.
        cmd.ctx(kCtxPaSuPolyOffsetDbFmtCntl, {0x1e9, f32_bits(st.rs.offset_clamp), scale, units, scale, units});
    }
    cmd.ctx(0x28810, {half ? 1u << 19 : 0u, su, 0x43f});
    const auto& bl = st.blend[0];
    cmd.ctx(0x28238, {bl.color_mask, 15});
    cmd.ctx(0x28780, bl.enable ? map_blend_factor(bl.src_rgb) | (map_blend_eq(bl.eq_rgb) << 5) |
                                 (map_blend_factor(bl.dst_rgb) << 8) | (map_blend_factor(bl.src_a) << 16) |
                                 (map_blend_eq(bl.eq_a) << 21) | (map_blend_factor(bl.dst_a) << 24) |
                                 (1u << 29) | (1u << 30) : 0u);
    cmd.ctx(kCtxCbBlendRed, {f32_bits(st.blend_color[0]), f32_bits(st.blend_color[1]),
                            f32_bits(st.blend_color[2]), f32_bits(st.blend_color[3])});
    cmd.ctx(0x2880c, (fs.early_depth ? 0x1010u : 16u) | (fs.uses_kill ? 1u << 6 : 0u));
    cmd.ctx(0x286c4, (vs.num_params ? vs.num_params - 1 : 0) << 1);
    cmd.ctx(0x286cc, {fs.ps_input_ena, fs.ps_input_ena, 1, fs.num_params});
    for (uint32_t i = 0; i < fs.num_params; ++i) {
        const auto& in = fs.varyings[i];
        uint32_t match = 0x120;
        for (uint32_t j = 0; j < vs.num_params; ++j) {
            if (vs.varyings[j].sem == in.sem && vs.varyings[j].index == in.index) {
                const bool color = in.sem == S::Sem::kColor || in.sem == S::Sem::kBackColor;
                const bool flat = in.interp == S::Interp::kFlat || (color && (flags & abi::kPipeRsFlatShade));
                match = j | (flat ? 1u << 10 : 0u);
                break;
            }
        }
        cmd.ctx(0x28644 + 4 * i, match);
    }
}

// SW_4KB_Z without pipe or bank XOR. Each tile holds 32x32 D32_FLOAT
// samples. Keep the software stencil plane linear beyond the tiled Z plane.
uint32_t zpitch(uint32_t w) { return (w + 31u) & ~31u; }
uint32_t zindex(uint32_t x, uint32_t y, uint32_t pitch) {
    uint32_t tile = (y >> 5) * (pitch >> 5) + (x >> 5);
    return tile * 1024 + (x & 1) + ((y & 1) << 1) + ((x & 2) << 1) + ((y & 2) << 2) +
           ((y & 4) << 2) + ((x & 4) << 3) + ((y & 8) << 3) + ((x & 8) << 4) +
           ((y & 16) << 4) + ((x & 16) << 5);
}

constexpr uint32_t kExpanded = 0xfffc000f; // full Z range, uncompressed
constexpr uint32_t kMetaAlign = renoir_layout::kAlign;
bool htile(FbDev* b, uint32_t w, uint32_t h) {
    return b && b->init_metadata && renoir_layout::supported(w, h);
}
uint64_t zbytes(P::PipeFmt fmt, uint32_t w, uint32_t h) {
    if (!w || !h || w > 16384 || h > 16384) return 0;
    uint64_t bytes = uint64_t{zpitch(w)} * zpitch(h) * 4;
    if (fmt == P::PipeFmt::kZ24UnormS8Uint) return bytes + w * h;
    return fmt == P::PipeFmt::kZ32Float || fmt == P::PipeFmt::kZ16Unorm ? bytes : 0;
}
uint64_t zs_size(FbDev* b, P::PipeFmt fmt, uint32_t w, uint32_t h, uint32_t) {
    const uint64_t bytes = zbytes(fmt, w, h);
    if (!bytes || !htile(b, w, h)) return bytes;
    return ((bytes + kMetaAlign - 1) & ~uint64_t{kMetaAlign - 1}) + htile_bytes(w, h);
}
void fill_meta(FbDev* b, uint64_t off, uint32_t bytes, uint32_t value) {
    auto* ptr = b->pixels + off / 4;
    for (uint32_t i = 0; i < bytes / 4; ++i) ptr[i] = abi::cpu_to_le32(value);
    reinterpret_cast<Device*>(b)->flush();
}
bool expand_z(Device& d, const P::Texture& t);

bool zs_transfer(FbDev* b, const P::Texture& t, uint32_t level, uint32_t layer,
                 uint32_t x, uint32_t y, uint32_t w, uint32_t h, const void* src, void* dst) {
    const uint64_t size = zs_size(b, t.fmt, t.width, t.height, 0);
    if (!t.driver_zs || !size || size > t.mem.size || !client(*b, t.mem) || level || layer ||
        x > t.width || w > t.width - x || y > t.height || h > t.height - y || (!src && !dst)) return false;
    auto& d = *reinterpret_cast<Device*>(b);
    if (!w || !h) return true;
    if (htile(b, t.width, t.height)) {
        if (!expand_z(d, t)) return false;
    } else if (!batch.drain(d)) {
        return false;
    }
    auto* z = reinterpret_cast<volatile uint32_t*>(d.vram + d.dcn.fb_off + t.mem.vram);
    const uint32_t pitch = zpitch(t.width);
    auto* stencil = reinterpret_cast<volatile uint8_t*>(z + pitch * zpitch(t.height));
    const bool packed = t.fmt == P::PipeFmt::kZ24UnormS8Uint;
    const bool narrow = t.fmt == P::PipeFmt::kZ16Unorm;
    if (dst) d.invalidate();
    for (uint32_t j = 0; j < h; ++j) {
        for (uint32_t i = 0; i < w; ++i) {
            const uint32_t off = (narrow ? 2 : 4) * (j * w + i);
            const uint32_t index = zindex(x + i, y + j, pitch);
            const uint32_t s = (j + y) * t.width + x + i;
            if (src) {
                const auto* in = static_cast<const uint8_t*>(src) + off;
                uint32_t word = narrow ? f32_bits(float(abi::rd_le16(in)) / 65535.f) : abi::rd_le32(in);
                if (packed) {
                    stencil[s] = word >> 24;
                    word = f32_bits(static_cast<float>(word & 0xffffffu) / 16777215.f);
                }
                z[index] = abi::cpu_to_le32(word);
            } else {
                uint32_t word = abi::le32_to_cpu(z[index]);
                if (packed || narrow) {
                    float depth;
                    __builtin_memcpy(&depth, &word, 4);
                    if (narrow) {
                        abi::wr_le16(static_cast<uint8_t*>(dst) + off, gpu::sw::unorm(depth, 65535));
                        continue;
                    }
                    word = gpu::sw::unorm24(depth) | (uint32_t{stencil[s]} << 24);
                }
                abi::wr_le32(static_cast<uint8_t*>(dst) + off, word);
            }
        }
    }
    if (src && htile(b, t.width, t.height)) {
        const auto meta = htile_bytes(t.width, t.height);
        fill_meta(b, t.mem.vram + size - meta, meta, kExpanded);
    } else if (src) d.flush();
    return true;
}
bool renoir_zs_read(FbDev* b, const P::Texture& t, uint32_t level, uint32_t layer,
                    uint32_t x, uint32_t y, uint32_t w, uint32_t h, void* data) {
    return zs_transfer(b, t, level, layer, x, y, w, h, nullptr, data);
}
bool renoir_zs_write(FbDev* b, const P::Texture& t, uint32_t level, uint32_t layer,
                     uint32_t x, uint32_t y, uint32_t w, uint32_t h, const void* data) {
    return zs_transfer(b, t, level, layer, x, y, w, h, data, nullptr);
}

void depth(Device& d, const P::Surface& z, uint32_t control, uint32_t op = 0) {
    const auto width = z.width, height = z.height;
    const uint64_t addr = d.boot_scanout + z.mem.vram;
    const bool meta = htile(&d.base, width, height);
    cmd.ctx(0x28000, meta ? op : 0);
    cmd.ctx(0x2800c, meta ? 0x28 : 0x2a); // automatic HiZ, no HiS
    if (meta) {
        const uint64_t ht = (addr + zs_size(&d.base, z.fmt, width, height, 0) - htile_bytes(width, height)) >> 8;
        cmd.ctx(0x28014, {lo(ht), hi(ht)});
        cmd.ctx(0x28abc, 0xc0002); // full cache, pipe and RB aligned
        cmd.ctx(0x2802c, 0x3f800000); // only fast-clear to 1.0
    }
    const uint64_t base = addr >> 8;
    cmd.ctx(0x2801c, xy(width - 1, height - 1));
    cmd.ctx(0x28038, {3u | (4u << 4) | (1u << 31) | (meta ? 1u << 29 : 0u), 1u << 29, lo(base), hi(base)});
    cmd.ctx(0x28050, {lo(base), hi(base)});
    cmd.ctx(0x28068, zpitch(width) - 1);
    cmd.ctx(0x28800, control);
}

// An oversized triangle clears exactly the scissor, including the edges of
// partially covered tiles. No readback or CPU touches of the depth surface.
bool clear_box(Device& d, const P::Surface* zs, P::Rect r, float value,
               const P::Surface* color = nullptr, const uint8_t* pixel = nullptr, bool expand = false) {
    const auto& target = zs ? *zs : *color;
    if (r.x >= target.width || r.y >= target.height || !r.w || !r.h) return true;
    if (r.w > target.width - r.x) r.w = target.width - r.x;
    if (r.h > target.height - r.y) r.h = target.height - r.y;
    if (uint64_t{r.x} + 2ull * r.w > 16384u || uint64_t{r.y} + 2ull * r.h > 16384u) return false;
    GcnShaderProg vs, ps;
    vs.gen = ps.gen = GcnGen::kGfx9;
    vs.v_mov_imm32(4, f32_bits(float(r.x + r.w * 2)));
    vs.v_mov_imm32(5, f32_bits(float(r.x)));
    vs.v_cmp_u32(2, 129, 0);
    vs.v_cndmask_b32(1, 261, 4);
    vs.v_mov_imm32(4, f32_bits(float(r.y + r.h * 2)));
    vs.v_mov_imm32(5, f32_bits(float(r.y)));
    vs.v_cmp_u32(2, 130, 0);
    vs.v_cndmask_b32(2, 261, 4);
    vs.v_mov_imm32(3, f32_bits(value));
    vs.v_mov_b32(4, 242);
    vs.exp_out(12, 1, 2, 3, 4, true, false);
    vs.exp_out(32, 4, 4, 4, 4, false, false);
    vs.s_endpgm();
    if (color) {
        // Export in storage order without a component swap.
        for (unsigned i = 0; i < 4; ++i) ps.v_mov_imm32(i, f32_bits(float(pixel[i]) / 255.f));
        ps.exp_mrt0_fp16(0, 1, 2, 3);
    } else {
        ps.exp_out(0, 0, 1, 0, 0, true, true, 15, true);
    }
    ps.s_endpgm();
    if (vs.overflow || ps.overflow || vs.count > 64 || ps.count > 64) return false;
    // Append clear programs just like draw uploads. Earlier shaders can
    // still be executing while we build the next part of this batch.
    if ((batch.used > kRenoirMaxDwords - 1024 || batch.upload > kPrivate - 512) && !batch.drain(d)) return false;
    const uint32_t code = d.render + batch.upload;
    upload(d, code, vs.code.data(), vs.count);
    upload(d, code + 256, ps.code.data(), ps.count);
    cmd.begin();
    if (color) {
        cmd.target(d.boot_scanout + color->mem.vram, target.width, target.height, color->pitch, 0, r, color->tiling, color->mem.size);
    } else {
        cmd.target(d.mc + d.render + 4096, target.width, target.height, ((target.width + 63) & ~63u) * 4, 1, r);
        cmd.ctx(0x28c70, 0); // CB_COLOR0_INFO disabled
    }
    cmd.ctx(0x28238, {color ? 15u : 0u, 15});
    cmd.ctx(0x28780, 0);
    cmd.ctx(0x2880c, 0x1010);
    cmd.ctx(0x28810, {0x90000, 0, 0x300});
    cmd.ctx(0x286c4, 0);
    cmd.ctx(0x28644, 0);
    cmd.ctx(0x286cc, {2, 2, 0, 1});
    cmd.shader(0xb120, d.mc + code, 8, 8, 0, nullptr, 0);
    cmd.shader(0xb020, d.mc + code + 256, 4, 8, 0, nullptr, 0);
    if (zs) {
        const bool fast = !expand && value == 1.f && !r.x && !r.y &&
                          r.w == zs->width && r.h == zs->height && htile(&d.base, zs->width, zs->height);
        depth(d, *zs, expand ? 0 : 0x76, expand ? 0x40 : fast ? 1 : 0);
        if (fast) ++d.htile_clears;
        if (expand) ++d.htile_expands;
    } else {
        cmd.ctx(0x28000, 0);
        cmd.ctx(0x28038, {0, 0});
        cmd.ctx(0x28800, 0);
    }
    if (cmd.run(d, 4, 3, 0, 0, 0, true)) {
        batch.upload += 512;
        return true;
    }
    d.base.hw_lost = true;
    return false;
}

// Expand in place before CPU reads or partial writes. The stencil plane
// stays linear. CPU modifications invalidate the previous depth bounds.
bool expand_z(Device& d, const P::Texture& t) {
    P::Surface z{};
    z.width = t.width;
    z.height = t.height;
    z.fmt = t.fmt;
    z.mem = t.mem;
    return !(z.mem.vram & (kMetaAlign - 1)) && batch.drain(d) &&
           clear_box(d, &z, {0, 0, z.width, z.height}, 1.f, nullptr, nullptr, true) && batch.drain(d);
}

bool valid_color(const P::Surface& rt) {
    if (!rt.tiling) return true;
    return rt.tiling == kColorMode && rt.pitch && !(rt.mem.vram & 65535) && !(rt.pitch & 511) &&
           uint64_t{rt.pitch} * ((rt.height + 127u) & ~127u) <= rt.mem.size;
}

// SDMA repeats a 32-bit pixel. A whole tiled Z plane is contiguous.
// Group its 4 KiB tiles into as few packets as the 4 MiB packet limit allows.
bool clear(FbDev* b, P::State& st, const P::Clear& op) {
    if (b->hw_lost || !b->hw_fill_area) return false;
    const bool all = op.mask & abi::kPipeClearNoMasks;
    const auto& z = st.zs;
    const bool dz = z.valid() && (op.mask & abi::kPipeClearDepth) && (all || st.ds.depth_write);
    const uint32_t sm = (op.mask & abi::kPipeClearStencil) ? (all ? 255u : st.ds.front.writemask) : 0;
    const bool ds = sm && z.valid() && z.fmt == P::PipeFmt::kZ24UnormS8Uint;
    if (sm && st.stencil.valid()) return pipe_decline(*b, "Renoir separate stencil");
    const uint32_t tiles = (zpitch(z.width) >> 5) * (zpitch(z.height) >> 5);
    const auto& r = st.scissor;
    const bool partial = st.scissor_en && (r.x || r.y || r.w < z.width || r.h < z.height);
    if (dz || ds) {
        const auto& dev = *reinterpret_cast<const Device*>(b);
        const auto bytes = zs_size(b, z.fmt, z.width, z.height, 0);
        if (!z.driver_zs || !bytes || bytes > z.mem.size || !client(*b, z.mem) || z.samples != 1 ||
            ((dev.boot_scanout + z.mem.vram) & (htile(b, z.width, z.height) ? kMetaAlign - 1 : 4095u))) return pipe_decline(*b, "Renoir Z layout", static_cast<uint32_t>(z.fmt));
        if (ds && (sm != 255 || z.width % 4 || z.height > 2160 || partial))
            return pipe_decline(*b, "Renoir partial stencil clear");
    }
    const auto& rt = st.color[0];
    const uint32_t cm = (op.mask & abi::kPipeClearColor) ? (all ? 15u : st.blend[0].color_mask) : 0;
    if ((op.mask & abi::kPipeClearColor) && st.ncolor > 1) return pipe_decline(*b, "Renoir MRT clear");
    uint8_t pixel[16]{};
    const P::Surface* color = nullptr;
    // SDMA cannot consume or overwrite a surface before graphics retires.
    if ((ds || (dz && !partial && (z.width > 8192 || z.height > 8192)) ||
         (cm && !rt.tiling)) && !batch.drain(*reinterpret_cast<Device*>(b))) return false;
    if (cm && st.ncolor && rt.valid()) {
        if (cm != 15 || rt.samples != 1 || !valid_color(rt) || rt.layers != 1 ||
            P::fmt_info(rt.fmt).bytes != 4 || !client(*b, rt.mem) || rt.width > rt.pitch / 4 ||
            uint64_t{rt.pitch} * rt.height > rt.mem.size || !gpu::sw::sw_pack_clear(rt.fmt, op, pixel))
            return pipe_decline(*b, "Renoir color clear");
        const auto r = st.scissor_en ? st.scissor : P::Rect{0, 0, rt.width, rt.height};
        if (r.x < rt.width && r.y < rt.height && r.w && r.h) {
            const uint32_t w = r.w < rt.width - r.x ? r.w : rt.width - r.x;
            const uint32_t h = r.h < rt.height - r.y ? r.h : rt.height - r.y;
            if (rt.tiling) {
                auto& d = *reinterpret_cast<Device*>(b);
                if (dz && !ds && rt.width == z.width && rt.height == z.height) color = &rt;
                else if (!clear_box(d, nullptr, r, 0, &rt, pixel) || ((dz || ds) && !batch.drain(d))) return false;
            } else if (!b->hw_fill_area(b, {rt.mem.vram, rt.pitch, r.x, r.y}, w, h, 4, abi::rd_le32(pixel))) return false;
        }
    }
    if (dz) {
        float v = gpu::fmath::clamp(op.depth, 0.f, 1.f);
        if (z.fmt == P::PipeFmt::kZ24UnormS8Uint) v = float(gpu::sw::unorm24(v)) / 16777215.f;
        if (z.fmt == P::PipeFmt::kZ16Unorm) v = float(gpu::sw::unorm(v, 65535)) / 65535.f;
        // A graphics clear can retire with subsequent draws. Retain SDMA
        // for combined stencil fills and oversized full-surface triangles.
        if (color || partial || htile(b, z.width, z.height) || (!ds && z.width <= 8192 && z.height <= 8192)) {
            auto& d = *reinterpret_cast<Device*>(b);
            const auto box = partial ? r : P::Rect{0, 0, z.width, z.height};
            if (!clear_box(d, &z, box, v, color, pixel)) return pipe_decline(*b, "Renoir Z rectangle");
            if (ds && (!batch.drain(d) || !b->hw_fill_area(b, {z.mem.vram + 4096ull * tiles, z.width},
                                                             z.width, z.height, 1, op.stencil))) return false;
            ++d.hw_clears;
            return true;
        }
        uint32_t rows = (tiles + 1023) / 1024;
        while (rows < 2160 && tiles % rows) ++rows;
        if (tiles % rows) return false;
        const uint32_t pitch = 4096 * (tiles / rows);
        if (!b->hw_fill_area(b, {z.mem.vram, pitch}, pitch / 4, rows, 4, f32_bits(v))) return false;
    }
    if (ds && !b->hw_fill_area(b, {z.mem.vram + 4096ull * tiles, z.width}, z.width, z.height, 1, op.stencil)) return false;
    ++reinterpret_cast<Device*>(b)->hw_clears;
    return true;
}

bool draw(FbDev* b, const P::State& st, const P::Draw& dr, bool emit) {
    auto& d = *reinterpret_cast<Device*>(b);
    auto reject = [b](const char* reason) { return pipe_decline(*b, reason); };
    if (b->hw_lost || !st.vs || !st.fs || st.gs_ir || st.tcs_ir || st.tes_ir || st.ff ||
        st.count_samples || st.count_prims || st.count_stats || st.so.nbuf || st.gfx_stores ||
        st.edge.on || st.views != 1 || dr.instances != 1 || dr.base_instance) return reject("Renoir stages");
    using Prim = abi::PipePrim;
    if (dr.prim != Prim::kTriangles && dr.prim != Prim::kTriangleFan && dr.prim != Prim::kTriangleStrip &&
        dr.prim != Prim::kQuads && dr.prim != Prim::kQuadStrip) return reject("Renoir primitive");
    constexpr uint32_t unsupported = abi::kPipeRsDepthClamp | abi::kPipeRsDiscard |
                                     abi::kPipeRsTwoSide | abi::kPipeRsPolyStipple;
    if (st.rs.flags & unsupported || st.rs.poly_front != abi::PipePolyMode::kFill ||
        st.rs.poly_back != abi::PipePolyMode::kFill || st.rs.clip_mask || st.ds.stencil ||
        st.ds.bounds || st.blend[0].logic || st.blend[0].dual_source() || st.ms.alpha_to_one ||
        st.ms.alpha_to_coverage || !(st.ms.mask & 1)) return reject("Renoir raster");
    const auto& rt = st.color[0];
    const auto fmt = map_cb_fmt(rt.fmt);
    if (st.ncolor != 1 || !fmt.valid || fmt.internal || fmt.data_fmt != kGcnCbFmt8_8_8_8 ||
        fmt.num_type != kCbNumUnorm || !rt.width || !rt.height || rt.width > 16384 || rt.height > 16384 ||
        rt.samples != 1 || !valid_color(rt) || rt.layers != 1 || rt.layer || rt.pitch < rt.width * 4 || rt.pitch > 65536 ||
        (rt.pitch & 255) || !client(*b, rt.mem) || uint64_t{rt.pitch} * rt.height > rt.mem.size)
        return reject("Renoir color");
    Arena a{d, d.render, emit};
    if (a.addr(rt.mem) & 255) return reject("Renoir color alignment");
    const auto& z = st.zs;
    if (st.ds.depth_test && z.valid()) {
        const uint64_t size = zs_size(b, z.fmt, z.width, z.height, 0);
        if (!z.driver_zs || !size || size > z.mem.size || !client(*b, z.mem) || (a.addr(z.mem) & (htile(b, z.width, z.height) ? kMetaAlign - 1 : 4095u)) ||
            z.samples != 1 || z.width != rt.width || z.height != rt.height) return reject("Renoir depth");
    }
    const auto& ib = st.ib;
    uint64_t indices = 0;
    if (dr.indexed) {
        if ((ib.index_bytes != 2 && ib.index_bytes != 4) || ib.restart || !ib.mem.vram ||
            (ib.mem.vram & (ib.index_bytes - 1)) || uint64_t{dr.first} + dr.count > ib.mem.size / ib.index_bytes)
            return reject("Renoir indices");
    }
    P::Rect sc{0, 0, rt.width, rt.height};
    if (st.scissor_en) {
        sc = st.scissor;
        if (sc.x >= rt.width || sc.y >= rt.height) return true;
        if (sc.w > rt.width - sc.x) sc.w = rt.width - sc.x;
        if (sc.h > rt.height - sc.y) sc.h = rt.height - sc.y;
    }
    if (!sc.w || !sc.h || !dr.count) return true;
    bool prim_ok = false;
    const auto prim = map_prim(dr.prim, &prim_ok);
    if (!prim_ok) return reject("Renoir primitive");
    const auto& vs = *reinterpret_cast<const Program*>(st.vs);
    const auto& ps = *reinterpret_cast<const Program*>(st.fs);
    if (emit) {
        if (batch.used > kRenoirMaxDwords - 1024 && !batch.drain(d)) return false;
        a.next += batch.upload;
        cmd.begin();
    }
    if (!dr.indexed && dr.first > UINT32_MAX - (dr.count - 1)) return reject("Renoir vertex range");
    uint32_t last = dr.first + dr.count - 1;
    if (dr.indexed) {
        if (dr.count > kPrivate / ib.index_bytes) return reject("Renoir index size");
        const auto* src = reinterpret_cast<const uint8_t*>(ib.mem.vram) + uint64_t{dr.first} * ib.index_bytes;
        uint32_t offset = a.reserve(dr.count * ib.index_bytes);
        if (!offset) {
            if (emit && batch.used && batch.drain(d)) return draw(b, st, dr, true);
            return reject("Renoir index space");
        }
        if (emit) __builtin_memcpy(reinterpret_cast<void*>(d.vram + offset), src, dr.count * ib.index_bytes);
        indices = a.mc(offset);
        last = 0;
        for (uint32_t i = 0; i < dr.count; ++i) {
            const uint32_t idx = ib.index_bytes == 2 ? abi::rd_le16(src + i * 2) : abi::rd_le32(src + i * 4);
            const uint32_t vertex = idx + dr.base_vertex;
            if (vertex > last) last = vertex;
        }
    }
    const uint32_t vt = a.reserve(kGcnVtxTabBytes + 16 * 16);
    if (!vt || !a.vertices(st, vs.meta, vt, last) ||
        !a.bind(st, 0, vs, 0xb120, vt) || !a.bind(st, 1, ps, 0xb020, vt)) {
        if (emit) {
            if (batch.used && batch.drain(d)) return draw(b, st, dr, true);
            if (!++batch.serial) batch.serial = 1;
        }
        return reject("Renoir resources");
    }
    if (!emit) return true;
    cmd.target(a.addr(rt.mem), rt.width, rt.height, rt.pitch, fmt.comp_swap, sc, rt.tiling, rt.mem.size);
    if (renoir_dcc::address(a.addr(rt.mem), rt.width, rt.height, rt.pitch, rt.tiling, rt.mem.size)) ++d.dcc_draws;
    if (st.ds.depth_test && z.valid()) {
        if (htile(b, z.width, z.height)) ++d.htile_draws;
        depth(d, z, 2u | (st.ds.depth_write ? 4u : 0u) | (map_cmp(st.ds.depth_func) << 4));
    } else {
        cmd.ctx(0x28000, 0);
        cmd.ctx(0x28038, {0, 0});
        cmd.ctx(0x28800, 0);
    }
    raster(st, vs.meta, ps.meta);
    if (!cmd.run(d, prim, dr.count, dr.indexed ? static_cast<uint32_t>(dr.base_vertex) : dr.first,
                 indices, dr.indexed ? ib.index_bytes : 0, true)) {
        b->hw_lost = true;
        return reject("Renoir timeout");
    }
    batch.upload = a.next - d.render;
    ++d.hw_draws;
    d.direct = (rt.width << 16) | rt.height;
    if (ps.meta.tex_mask) ++d.sampled;
    if (dr.indexed) ++d.indexed;
    return true;
}
#include "renoir_blit.h"
} // namespace

bool renoir_resolve(Device& d, const ColorSurf& src) {
    auto& b = d.base;
    if (!d.resolve_base || b.hw_lost || src.fmt != P::PipeFmt::kB8G8R8A8Unorm ||
        src.tiling != kColorMode || src.width != b.width || src.height != b.height ||
        src.pitch != renoir_layout::color(b.width, b.height).pitch || !batch.drain(d)) return false;
    P::Surface s;
    s.width = b.width;
    s.height = b.height;
    s.pitch = src.pitch;
    s.fmt = P::PipeFmt::kB8G8R8A8Unorm;
    P::Surface dst = s;
    dst.pitch = b.pitch;
    dst.mem = {d.resolve_base + d.resolve_next * b.fb_bytes - d.dcn.fb_off, b.fb_bytes};
    s.mem = {src.vram_off, src.bytes};
    s.tiling = src.tiling;
    const P::Rect r{0, 0, s.width, s.height};
    return blit_impl(&b, dst, r, s, r, abi::PipeFilter::kNearest, false, false, true);
}

const char* renoir_draw_start(Device& d) {
    const uint32_t off = d.alloc(kPrivate, 65536);
    if (!off) return "triangle-vram";
    if (const char* reason = triangle(d, off + 65536)) return reason;
    d.render = off;
    d.render_bytes = kPrivate;
    auto& b = d.base;
    // Validate the texture path in private memory before exposing any BOs.
    P::Surface src, dst;
    src.width = src.height = 64;
    src.pitch = 256;
    src.fmt = P::PipeFmt::kB8G8R8A8Unorm;
    src.mem = {off + 0x8000 - d.dcn.fb_off, 16384};
    dst = src;
    dst.mem.vram += 16384;
    dst.width = dst.height = 32;
    auto* data = reinterpret_cast<volatile uint32_t*>(d.vram + off + 0x8000);
    for (unsigned i = 0; i < 4096; ++i) {
        data[i] = abi::cpu_to_le32(i % 64 < 32 ? 0xffff0000u : 0xff00ff00u);
        data[4096 + i] = 0;
    }
    const auto saved = b.vram_bytes;
    b.vram_bytes = dst.mem.vram + dst.mem.size;
    const bool passed = blit(&b, dst, {0,0,32,32}, src, {0,0,64,64}, abi::PipeFilter::kLinear, false, false);
    b.vram_bytes = saved;
    if (!passed) return "sample-submit";
    d.invalidate();
    for (unsigned y = 0; y < 32; ++y)
        for (unsigned x = 0; x < 32; ++x)
            if (abi::le32_to_cpu(data[4096 + y * 64 + x]) != (x < 16 ? 0xffff0000u : 0xff00ff00u))
                return "sample-pixels";
    // Exercise the exact tiled-to-linear presentation shader. Keep both
    // images away from the shader uploads at the start of the arena.
    src.width = src.height = 256;
    src.pitch = 1024;
    src.tiling = kColorMode;
    src.mem = {off + 65536 - d.dcn.fb_off, 256 * 1024};
    dst = src;
    dst.tiling = 0;
    dst.mem.vram += 5 * 65536;
    b.vram_bytes = dst.mem.vram + dst.mem.size;
    const P::Rect rect{0, 0, 256, 256};
    const bool resolved = blit(&b, dst, rect, src, rect, abi::PipeFilter::kNearest, false, false);
    b.vram_bytes = saved;
    if (!resolved) return "resolve-submit";
    d.invalidate();
    const auto* tiled = reinterpret_cast<volatile uint32_t*>(d.vram + off + 65536);
    const auto* linear = tiled + 5 * 16384;
    for (unsigned y = 0; y < 256; ++y)
        for (unsigned x = 0; x < 256; ++x)
            if (linear[y * 256 + x] != tiled[color_index(x, y, 1024)]) return "resolve-pixels";

    b.color_layout = [](FbDev* self, ColorSurf& s) {
        if (!reinterpret_cast<Device*>(self)->resolve_base || !(s.use & abi::kTexUseScanout) ||
            s.width != self->width || s.height != self->height ||
            s.fmt != P::PipeFmt::kB8G8R8A8Unorm ||
            (reinterpret_cast<Device*>(self)->boot_scanout & 65535)) return false;
        const auto c = renoir_layout::color(s.width, s.height);
        if (!c.pitch) return false;
        s.pitch = c.pitch;
        s.bytes = self->init_metadata ? c.bytes() : c.pixels;
        s.align = 65536;
        s.tiling = kColorMode;
        s.shows = true;
        return true;
    };
    // A 4x8 strip is contiguous even though adjacent strips interleave.
    b.view_tile_w = 16;
    b.view_tile_h = 8;
    b.color_cpu_begin = [](FbDev* self, const ColorSurf& s, const P::Rect& r, bool keep, CpuRows& rows) {
        if (renoir_dcc::active(s)) return false;
        if (!r.w || !r.h || r.x >= s.width || r.y >= s.height || r.w > s.width - r.x || r.h > s.height - r.y ||
            r.w > 4 - (r.x & 3) || r.h > 8 - (r.y & 7) || s.tiling != kColorMode) return false;
        auto& d = *reinterpret_cast<Device*>(self);
        if (!batch.drain(d)) return false;
        if (keep) d.invalidate();
        rows.at = reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(self->pixels)) + s.vram_off + 4ull * color_index(r.x, r.y, s.pitch);
        rows.pitch = 16;
        return true;
    };
    b.color_cpu_end = [](FbDev* self, const ColorSurf&, const P::Rect&, bool written) {
        if (written) reinterpret_cast<Device*>(self)->flush();
    };
    b.pipe_caps = [](FbDev*, abi::PipeCaps& c) {
        c.level = uint32_t(abi::PipeLevel::kSm2);
        c.features = abi::kPipeFeatHw | abi::kPipeFeatVertexHw;
        c.features2 = abi::kPipeFeat2ProgramBatch;
        c.max_tex_size = 16384;
        c.max_fs_units = 16;
        c.max_targets = 1;
        c.max_attribs = 16;
        c.max_varyings = 16;
        c.max_cbuf_vec4s = 256;
        c.max_aniso = 1;
        c.target_align = 256;
    };
    b.pipe_fmt_caps = [](FbDev*, abi::PipeFmt f) {
        uint32_t caps = map_vtx_fmt(f).valid ? abi::kFmtCapVertex : 0u;
        if (f == P::PipeFmt::kB8G8R8A8Unorm || f == P::PipeFmt::kR8G8B8A8Unorm)
            caps |= abi::kFmtCapRender | abi::kFmtCapBlend;
        if (zs_size(nullptr, f, 1, 1, 0)) caps |= abi::kFmtCapRender;
        const auto tf = map_tex_fmt(f);
        if (tf.valid && !tf.internal && !P::fmt_info(f).compressed && P::fmt_info(f).kind != P::kDepth)
            caps |= abi::kFmtCapTexture | abi::kFmtCapFilter;
        return caps;
    };
    b.pipe_shader_create = create;
    b.pipe_shader_destroy = [](FbDev*, P::Shader* sh) { gpu::destroy(reinterpret_cast<Program*>(sh)); };
    b.pipe_draw_supported = [](FbDev* self, const P::State& s, const P::Draw& dr) { return draw(self, s, dr, false); };
    b.pipe_draw = [](FbDev* self, P::State& s, const P::Draw& dr) { return draw(self, s, dr, true); };
    b.pipe_raster_flush = [](FbDev* self, bool) { return batch.drain(*reinterpret_cast<Device*>(self)); };
    b.hw_wait_idle = [](FbDev* self) { batch.drain(*reinterpret_cast<Device*>(self)); };
    b.pipe_batch_clear = true;
    b.pipe_clear = clear;
    b.pipe_blit = blit;
    b.pipe_cpu_upload = true;
    b.pipe_buf_sys = true;
    b.pipe_2d_pitch = 256;
    b.tex_pitch_align = 256;
    if (d.read(kGbAddrConfig) == kRenoirGeometry && d.read(kGbAddrConfigRead) == kRenoirGeometry &&
        !(d.boot_scanout & (kMetaAlign - 1))) {
        if (renoir_layout::display(b.width, b.height, b.pitch)) b.view_tile_w = b.view_tile_h = 0;
        b.init_metadata = [](FbDev* self, uint64_t off, uint64_t bytes, uint32_t w, uint32_t h,
                             P::PipeFmt fmt, const ColorSurf& color) {
            if (renoir_dcc::active(color) && bytes >= color.bytes) {
                const auto c = renoir_layout::color(color.width, color.height);
                fill_meta(self, off + c.pixels, c.dcc, ~0u);
            }
            if (htile(self, w, h) && bytes && bytes == zs_size(self, fmt, w, h, 0)) {
                const auto meta = htile_bytes(w, h);
                fill_meta(self, off + bytes - meta, meta, kExpanded);
            }
        };
        b.pipe_zs_align = [](FbDev* self, P::PipeFmt, uint32_t w, uint32_t h, uint32_t) -> uint64_t {
            return htile(self, w, h) ? kMetaAlign : 4096;
        };
    }
    b.pipe_zs_size = zs_size;
    renoir_texture_attach<renoir_zs_read, renoir_zs_write>(b);
    return nullptr;
}
} // namespace fb::rdna
