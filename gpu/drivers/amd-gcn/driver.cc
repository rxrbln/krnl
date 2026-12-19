// amd-gcn: probe and core glue
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gcn_drv_internal.h"

namespace fb::gcn {


uintptr_t gcn_dma_va_base() {
#if __SIZEOF_POINTER__ == 8 && !defined(__sparc__)
    return driver_fixed_va(0x00000010002C0000ULL);
#elif defined(__i386__)
    return driver_fixed_va(0x20100000U);
#else
    return driver_fixed_va(0x102C0000U);
#endif
}

GcnDev g_gcn{};

// --- Bounded HDP Coherency Flush ---
void gcn_hdp_flush(const GcnDev* d) {
    __atomic_thread_fence(__ATOMIC_SEQ_CST); // write-combined BAR stores reach HDP first
    w32(d, kRegHdpMemCoherencyFlush, 1u); // as amdgpu cik_flush_hdp
    (void)r32(d, kRegHdpMemCoherencyFlush);
    (void)r32(d, kRegHdpRegCoherencyFlush);
    (void)r32(d, kRegHdpNonsurfaceBase);
}

// Shared memory pinned page by page: zeroed, scattered, bus[i] the device address of page i
uint8_t* gcn_dma_alloc(GcnDev* d, uint32_t pages, uint64_t* bus, uint32_t* handle) {
    if (!d->ring || !pages || pages > 0xFFFFFu) return nullptr;
    abi::IoRing& ring = *d->ring;
    const int32_t id = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, pages * 4096u, 0, 0));
    if (id <= 0) return nullptr;
    const uintptr_t va = usr::shm_map(ring, static_cast<uint32_t>(id), pages * 4096u);
    bool ok = va != 0u;
    for (uint32_t i = 0; ok && i < pages; ++i) {
        bus[i] = 0u;
        abi::Sqe pin = usr::make_sqe(abi::OpCode::kDmaAlloc, static_cast<uint32_t>(id), 0, 4096u, 1u, 0);
        pin.offset = uint64_t{i} * 4096u, pin.aux[0] = reinterpret_cast<uintptr_t>(&bus[i]);
        ok = usr::ring_call(ring, pin) >= 0 && bus[i];
    }
    if (!ok) return usr::shm_unmap(ring, static_cast<uint32_t>(id)), nullptr;
    *handle = static_cast<uint32_t>(id);
    return reinterpret_cast<uint8_t*>(va);
}

void gcn_dma_free(GcnDev* d, uint32_t handle) {
    if (d->ring) usr::shm_unmap(*d->ring, handle);
}

// --- Clear Framebuffer VRAM (prevent stale VRAM garbage on modeset) ---
void gcn_clear_vram(GcnDev* d, uint32_t vram_off, uint32_t pitch_px, uint32_t width, uint32_t height) {
    if (!d->base.pixels || pitch_px == 0u || width == 0u || height == 0u) return;
    const size_t need = static_cast<size_t>(vram_off) + static_cast<size_t>(pitch_px) * height * 4u;
    if (need > d->base.vram_bytes) return;
    auto* dst = reinterpret_cast<volatile uint32_t*>(
        reinterpret_cast<uintptr_t>(d->base.pixels) + vram_off);
    for (uint32_t y = 0; y < height; ++y) {
        volatile uint32_t* row = dst + static_cast<size_t>(y) * pitch_px;
        for (uint32_t x = 0; x < width; ++x) row[x] = 0u;
    }
    gcn_hdp_flush(d);
}

// Build GCN Vertex Shader (fetches POS, COLOR, SPEC, optional UV0/UV1 via MUBUF, exports POS0 + PARAM0..3).
// SGPR0..3 = VB float V# (POS/UVs), SGPR4..7 = VB 8_8_8_8_UNORM BGRA V# (COLOR/SPEC), VGPR0 = VertexID.
void gcn_build_vs(GcnDev* d, uint32_t pool_off, uint32_t tex_count) {
    GcnShaderProg p{};
    p.gen = d->gen;
    // Fetch POS (offset 0, float4), COLOR (offset 16, BGRA8->RGBA), SPEC (offset 20, BGRA8->RGBA)
    p.mubuf_load(3u, 4u, 0u, 0u, 0u, true, false);  // v4..v7   = POS (x, y, z, rhw)
    p.mubuf_load(3u, 8u, 0u, 4u, 16u, true, false); // v8..v11  = COLOR (r, g, b, a)
    p.mubuf_load(3u, 12u, 0u, 4u, 20u, true, false);// v12..v15 = SPEC/FOG
    if (tex_count >= 1u) {
        p.mubuf_load(1u, 16u, 0u, 0u, 24u, true, false); // v16..v17 = UV0
    } else {
        p.v_mov_b32(16u, 128u);
        p.v_mov_b32(17u, 128u);
    }
    if (tex_count >= 2u) {
        p.mubuf_load(1u, 18u, 0u, 0u, 32u, true, false); // v18..v19 = UV1
    } else {
        p.v_mov_b32(18u, 128u);
        p.v_mov_b32(19u, 128u);
    }
    p.s_waitcnt(0u, 7u, 15u);
    // Export PARAM0..3 first, then POS0 LAST with DONE=1 (required by GCN/CIK SX/PA)
    p.exp_out(32u, 8u, 9u, 10u, 11u, false, false);   // PARAM0 = COLOR
    p.exp_out(33u, 12u, 13u, 14u, 15u, false, false); // PARAM1 = SPEC/FOG
    p.exp_out(34u, 16u, 17u, 16u, 17u, false, false); // PARAM2 = UV0
    p.exp_out(35u, 18u, 19u, 18u, 19u, false, false); // PARAM3 = UV1
    p.exp_out(12u, 4u, 5u, 6u, 7u, true, false);      // POS0 + DONE
    p.s_endpgm();
    p.upload(d, pool_off, 0x400u);
}

// Solid-fill PS: reads RGBA from SGPR0..3 -> V4..V7 -> EXP MRT0.
void gcn_build_solid_ps(GcnDev* d, uint32_t pool_off) {
    GcnShaderProg p{};
    p.gen = d->gen;
    p.v_mov_b32(4u, 0u);
    p.v_mov_b32(5u, 1u);
    p.v_mov_b32(6u, 2u);
    p.v_mov_b32(7u, 3u);
    p.exp_mrt0_fp16(4u, 5u, 6u, 7u);
    p.s_endpgm();
    p.upload(d, pool_off, 0x400u);
}

// 2D-blit PS: interpolates UV0 (PARAM2) -> samples TEX0 (T# at S4..S11, S# at S12..S15) -> EXP MRT0.
void gcn_build_blit2d_ps(GcnDev* d, uint32_t pool_off) {
    GcnShaderProg p{};
    p.gen = d->gen;
    p.s_mov_b32(124u, 16u); // M0 = s16 (SPI prim_mask)
    p.s_wqm_b64(126u, 126u); // EXEC = WQM(EXEC)
    p.v_interp(0u, 4u, 0u, 2u, 0u);
    p.v_interp(1u, 4u, 1u, 2u, 0u);
    p.v_interp(0u, 5u, 0u, 2u, 1u);
    p.v_interp(1u, 5u, 1u, 2u, 1u);
    p.mimg_sample(8u, 4u, 4u, 12u, 0xFu);
    p.s_waitcnt(0u, 7u, 15u);
    p.exp_mrt0_fp16(8u, 9u, 10u, 11u);
    p.s_endpgm();
    p.upload(d, pool_off, 0x400u);
}

void gcn_init_base_shaders(GcnDev* d) {
    if (d->shaders_inited || d->shader_va == 0) return;
    gcn_build_vs(d, kShVsGouraud, 0u);
    gcn_build_vs(d, kShVsTex1,    1u);
    gcn_build_vs(d, kShVsTex2,    2u);
    gcn_build_solid_ps(d, kShPsSolid);
    gcn_build_blit2d_ps(d, kShPsBlit2d);
    d->shaders_inited = true;
}

uint32_t gcn_compile_dyn_ps(GcnDev* d, uint32_t tex_count, uint32_t tex1_flags, bool* out_uploaded) {
    if (out_uploaded) *out_uploaded = false;
    const uint32_t st = d->state_flags;
    const bool t0_add     = (st & abi::k3dStateTexAdd) != 0u;
    const bool t0_mod2x   = !t0_add && ((st & abi::k3dStateTexMod2x) != 0u);
    const bool t1_decal   = (tex_count >= 2u) && ((tex1_flags & abi::kDualTex1Decal) != 0u);
    const bool t1_add     = (tex_count >= 2u) && !t1_decal && ((tex1_flags & abi::kDualTex1Add) != 0u);
    const bool t1_mod2x   = (tex_count >= 2u) && !t1_decal && !t1_add && ((tex1_flags & abi::kDualTex1Mod2x) != 0u);
    const bool color_sum  = (st & abi::k3dStateColorSum) != 0u;
    const bool fog        = d->fog_enabled;
    const bool alpha_test = (st & abi::k3dStateAlphaTest) != 0u;
    const uint32_t afunc  = alpha_test ? (d->alpha_func & 7u) : 7u;

    const uint32_t key = (tex_count & 3u) |
                         (t0_add ? (1u << 2) : 0u) |
                         (t0_mod2x ? (1u << 3) : 0u) |
                         (t1_decal ? (1u << 4) : 0u) |
                         (t1_add ? (1u << 5) : 0u) |
                         (t1_mod2x ? (1u << 6) : 0u) |
                         (color_sum ? (1u << 7) : 0u) |
                         (fog ? (1u << 8) : 0u) |
                         (afunc << 9);
    if (d->last_ps_key == key) return d->last_ps_off;
    for (size_t i = 0; i < kMaxDynPsCache; ++i) {
        if (d->dyn_ps_valid[i] && d->dyn_ps_keys[i] == key) {
            d->last_ps_key = key;
            d->last_ps_off = kShPsDynBase + static_cast<uint32_t>(i) * kShPsDynStride;
            return d->last_ps_off;
        }
    }

    GcnShaderProg p{};
    p.gen = d->gen;
    p.s_mov_b32(124u, 6u);                 // M0 = s6 (SPI prim_mask)
    p.v_interp_attr4(4u, 0u, 0u, 1u);      // V4..V7 = COLOR
    if (color_sum || fog) p.v_interp_attr4(8u, 1u, 0u, 1u); // V8..V11 = SPEC/FOG

    if (tex_count >= 1u) {
        p.s_load_dwords(3u, 8u, 0u, 0u);   // s[8:15]  = T#0
        p.s_load_dwords(2u, 16u, 0u, 8u);  // s[16:19] = S#0
        p.s_mov_b64(20u, 126u);            // save EXEC -> s[20:21]
        p.s_wqm_b64(126u, 126u);           // EXEC = WQM(EXEC) for UV derivatives
        p.v_interp(0u, 12u, 0u, 2u, 0u);
        p.v_interp(1u, 12u, 1u, 2u, 0u);
        p.v_interp(0u, 13u, 0u, 2u, 1u);
        p.v_interp(1u, 13u, 1u, 2u, 1u);
        p.s_waitcnt(15u, 7u, 0u);          // wait lgkmcnt(0) for T#0/S#0
        p.mimg_sample(16u, 12u, 8u, 16u, 0xFu); // TEX0 -> V16..V19
        p.s_waitcnt(0u, 7u, 15u);          // wait vmcnt(0)
        p.s_mov_b64(126u, 20u);            // restore EXEC
        if (t0_add) {
            for (uint8_t c = 0; c < 3u; ++c) p.v_add_f32(4u + c, 256u + 4u + c, 16u + c);
            p.v_mul_f32(7u, 256u + 7u, 19u);
        } else if (t0_mod2x) {
            for (uint8_t c = 0; c < 4u; ++c) p.v_mul_f32(4u + c, 256u + 4u + c, 16u + c);
            for (uint8_t c = 0; c < 3u; ++c) p.v_add_f32(4u + c, 256u + 4u + c, 4u + c);
        } else {
            for (uint8_t c = 0; c < 4u; ++c) p.v_mul_f32(4u + c, 256u + 4u + c, 16u + c);
        }
    }

    if (tex_count >= 2u) {
        p.s_load_dwords(3u, 8u, 0u, 12u);  // s[8:15]  = T#1
        p.s_load_dwords(2u, 16u, 0u, 20u); // s[16:19] = S#1
        p.s_mov_b64(20u, 126u);            // save EXEC
        p.s_wqm_b64(126u, 126u);           // EXEC = WQM(EXEC)
        p.v_interp(0u, 14u, 0u, 3u, 0u);
        p.v_interp(1u, 14u, 1u, 3u, 0u);
        p.v_interp(0u, 15u, 0u, 3u, 1u);
        p.v_interp(1u, 15u, 1u, 3u, 1u);
        p.s_waitcnt(15u, 7u, 0u);          // wait lgkmcnt(0) for T#1/S#1
        p.mimg_sample(20u, 14u, 8u, 16u, 0xFu); // TEX1 -> V20..V23
        p.s_waitcnt(0u, 7u, 15u);          // wait vmcnt(0)
        p.s_mov_b64(126u, 20u);            // restore EXEC
        if (t1_decal) {
            for (uint8_t c = 0; c < 3u; ++c) {
                p.v_sub_f32(24u + c, 256u + 20u + c, 4u + c);
                p.v_mac_f32(4u + c, 256u + 24u + c, 23u);
            }
        } else if (t1_add) {
            for (uint8_t c = 0; c < 3u; ++c) p.v_add_f32(4u + c, 256u + 4u + c, 20u + c);
            p.v_mul_f32(7u, 256u + 7u, 23u);
        } else if (t1_mod2x) {
            for (uint8_t c = 0; c < 4u; ++c) p.v_mul_f32(4u + c, 256u + 4u + c, 20u + c);
            for (uint8_t c = 0; c < 3u; ++c) p.v_add_f32(4u + c, 256u + 4u + c, 4u + c);
        } else {
            for (uint8_t c = 0; c < 4u; ++c) p.v_mul_f32(4u + c, 256u + 4u + c, 20u + c);
        }
    }

    if (color_sum) {
        for (uint8_t c = 0; c < 3u; ++c) p.v_add_f32(4u + c, 256u + 4u + c, 8u + c);
    }

    if (fog) {
        for (uint8_t c = 0; c < 3u; ++c) {
            p.v_mov_b32(28u + c, 3u + c);                  // V28 = FogRGB[c]
            p.v_sub_f32(24u + c, 256u + 4u + c, 28u + c);  // V24 = Color - FogRGB
            p.v_mov_b32(4u + c, 3u + c);                   // V4  = FogRGB
            p.v_mac_f32(4u + c, 256u + 24u + c, 11u);      // V4  = FogRGB + f * (Color - FogRGB)
        }
    }

    if (alpha_test && afunc != 7u) {
        // v_cmp_OP_f32 vcc, s2 (ref), v7 (alpha) -> pass condition for (alpha OP ref)
        static constexpr uint8_t kVopcForAlpha[8] = {
            0u,  // 0: NEVER   (F)
            4u,  // 1: LESS    (ref > alpha)
            2u,  // 2: EQUAL   (ref == alpha)
            6u,  // 3: LEQUAL  (ref >= alpha)
            1u,  // 4: GREATER (ref < alpha)
            13u, // 5: NOTEQUAL(ref != alpha)
            3u,  // 6: GEQUAL  (ref <= alpha)
            7u,  // 7: ALWAYS
        };
        p.v_cmp_f32(kVopcForAlpha[afunc], 2u, 7u);
        p.s_and_b64(126u, 126u, 106u); // EXEC &= VCC
    }

    p.exp_mrt0_fp16(4u, 5u, 6u, 7u);
    p.s_endpgm();
    const uint32_t slot = d->dyn_ps_next;
    d->dyn_ps_next = (slot + 1u) & static_cast<uint32_t>(kMaxDynPsCache - 1u);
    if (d->dyn_ps_valid[slot]) {
        // Never overwrite a VRAM shader slot that an earlier in-flight draw may still execute.
        gcn_wait_idle(&d->base);
    }
    const uint32_t slot_off = kShPsDynBase + slot * kShPsDynStride;
    if (!p.upload(d, slot_off, kShPsDynStride)) return kShPsSolid;
    d->dyn_ps_valid[slot] = true;
    d->dyn_ps_keys[slot] = key;
    d->last_ps_key = key;
    d->last_ps_off = slot_off;
    if (out_uploaded) *out_uploaded = true;
    return slot_off;
}

// --- CP PM4 Ring Buffer Management (Safe Probe & Bounded Waits) ---
void gcn_ring_emit(GcnDev* d, uint32_t dw) {
    auto* ring_mem = reinterpret_cast<volatile uint32_t*>(d->ring_va);
    ring_mem[d->ring_wptr & kRingMaskDw] = abi::cpu_to_le32(dw);
    d->ring_wptr = (d->ring_wptr + 1u) & kRingMaskDw;
    ++d->ring_work;
}
uint32_t trace_count() {
    uint32_t cnt = 0u;
    for (const auto& rg : kTraceRanges) cnt += (rg[1] - rg[0]) / 4u + 1u;
    return cnt;
}

// Follows the packets of the ring into a copy of the context registers; a draw logs the traced ones
void gcn_trace_ring(GcnDev* d) {
    auto* ring = reinterpret_cast<volatile uint32_t*>(d->ring_va);
    auto at = [&](uint32_t i) { return abi::le32_to_cpu(ring[i & kRingMaskDw]); };
    if (d->trace_ctx.size() != 1024u && !d->trace_ctx.resize(1024u)) return;
    uint32_t i = d->trace_parsed;
    while (((d->ring_wptr - i) & kRingMaskDw) != 0u) {
        const uint32_t h = at(i);
        if (h >> 30 != 3u) { ++i; continue; }
        const uint32_t op = (h >> 8) & 0xFFu, n = ((h >> 16) & 0x3FFFu) + 1u;
        if (op == kPm4SetContextReg)
            for (uint32_t k = 1u, r = at(i + 1u) & 0x3FFu; k < n; ++k, ++r) d->trace_ctx[r & 0x3FFu] = at(i + 1u + k);
        if (op == kPm4DrawIndexAuto || op == kPm4DrawIndex2 || op == 0x35u) {
            const uint32_t cnt = trace_count();
            if (d->trace_log.size() != kTraceDraws * (cnt + 1u) && !d->trace_log.resize(kTraceDraws * (cnt + 1u))) return;
            uint32_t k = d->trace_next++ % kTraceDraws * (cnt + 1u);
            d->trace_log[k++] = d->draw_serial;
            for (const auto& rg : kTraceRanges)
                for (uint32_t r = rg[0]; r <= rg[1]; r += 4u) d->trace_log[k++] = d->trace_ctx[(r - 0x28000u) / 4u];
        }
        i += n + 1u;
    }
    d->trace_parsed = i & kRingMaskDw;
}

// trace= in ctl: per draw serial:REG=value of the traced registers that are not 0
size_t gcn_trace_str(const GcnDev* d, gpu::Vec<char>& out) {
    const uint32_t cnt = trace_count();
    auto hex = [&](uint32_t v) {
        for (int sh = 28; sh >= 0; sh -= 4) (void)out.push("0123456789abcdef"[(v >> sh) & 0xFu]);
    };
    const uint32_t n = d->trace_next < kTraceDraws ? d->trace_next : kTraceDraws;
    for (uint32_t j = 0u; j < n && d->trace_log.size(); ++j) { // oldest first
        const size_t e = (d->trace_next - n + j) % kTraceDraws * (cnt + 1u);
        for (const char* c = " trace="; *c; ++c) (void)out.push(*c);
        hex(d->trace_log[e]);
        size_t k = e + 1u;
        for (const auto& rg : kTraceRanges)
            for (uint32_t r = rg[0]; r <= rg[1]; r += 4u, ++k) {
                if (!d->trace_log[k]) continue;
                (void)out.push(','), hex(r), (void)out.push('='), hex(d->trace_log[k]);
            }
    }
    return out.size();
}

void gcn_ring_commit(GcnDev* d) {
    if (d->ring_wptr == d->ring_committed_wptr) return;
    // CP_RB0_CNTL.RB_BLKSZ = 8 dwords: pad WPTR to an 8-dword boundary so CP always fetches
    // the trailing packets (including EVENT_WRITE_EOP fences) immediately.
    const uint32_t work = d->ring_work; // padding is no work (ring_work, busy tracking)
    while ((d->ring_wptr & 7u) != 0u) gcn_ring_emit(d, pm4_type2());
    d->ring_work = work;
    if (d->dbg_trace) gcn_trace_ring(d);
    gcn_hdp_flush(d);
    w32(d, kRegCpRb0Wptr, d->ring_wptr);
    d->ring_committed_wptr = d->ring_wptr;
}

void gcn_hw_flush(FbDev* self) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (d->ring_ready) {
        gcn_pipe_flush_rt(d);
        gcn_ring_commit(d);
    }
}

void gcn_invalidate_cache(GcnDev* d) {
    d->state_dirty         = true;
    d->tc_dirty            = true;
    d->last_ps_key         = 0xFFFFFFFFu;
    d->last_dst_off        = 0xFFFFFFFFu;
    d->last_z_off          = 0xFFFFFFFFu;
    d->last_pitch          = 0xFFFFFFFFu;
    d->last_tex_count      = 0xFFFFFFFFu;
    d->last_tex0_off       = 0xFFFFFFFFu;
    d->last_tex1_off       = 0xFFFFFFFFu;
    d->last_desc_valid     = false;
    d->last_fog_rgb        = 0xFFFFFFFFu;
    d->last_vs_off         = 0xFFFFFFFFu;
    d->last_ps_bound_off   = 0xFFFFFFFFu;
    d->last_ps_vgprs       = 0xFFFFFFFFu;
    d->last_prim_type      = 0xFFFFFFFFu;
    d->last_ps_sgprs_valid = false;
}

void gcn_emit_cache_sync(GcnDev* d, uint32_t coher_cntl, uint32_t size_256b,
                         uint64_t base_mc) {
    auto emit = [d](uint32_t dw) { gcn_ring_emit(d, dw); };
    if (d->gen == GcnGen::kSi) {
        pm4_surface_sync(emit, coher_cntl, size_256b, static_cast<uint32_t>(base_mc >> 8));
    } else {
        const uint32_t size_hi = (size_256b == 0xFFFFFFFFu && base_mc == 0u) ? 0xFFu : 0u;
        pm4_acquire_mem(emit, coher_cntl, size_256b, size_hi,
                        static_cast<uint32_t>(base_mc >> 8),
                        static_cast<uint32_t>(base_mc >> 40));
    }
}

void gcn_emit_prim_type(GcnDev* d, uint32_t prim) {
    auto emit = [d](uint32_t dw) { gcn_ring_emit(d, dw); };
    if (d->gen == GcnGen::kSi) {
        pm4_set_config_reg(emit, kCfgSiVgtPrimitiveType, prim);
    } else {
        pm4_set_uconfig_reg(emit, kUcfgCikVgtPrimitiveType, prim);
    }
}

const char* gcn_chip_fw_prefix(uint16_t dev_id) {
    if (dev_id >= 0x6780u && dev_id <= 0x679Fu) return "tahiti";
    if (dev_id >= 0x6800u && dev_id <= 0x681Fu) return "pitcairn";
    if (dev_id >= 0x6820u && dev_id <= 0x683Fu) return "verde";
    if (dev_id >= 0x6600u && dev_id <= 0x661Fu) return "oland";
    if (dev_id >= 0x6660u && dev_id <= 0x666Fu) return "hainan";
    if (dev_id >= 0x6640u && dev_id <= 0x665Fu) return "bonaire";
    if (dev_id >= 0x67A0u && dev_id <= 0x67BFu) return "hawaii";
    if (dev_id >= 0x9830u && dev_id <= 0x983Fu) return "kabini";
    if (dev_id >= 0x1304u && dev_id <= 0x131Du) return "kaveri";
    if (dev_id >= 0x9850u && dev_id <= 0x985Fu) return "mullins";
    if (dev_id >= 0x6900u && dev_id <= 0x690Fu) return "topaz";
    if (dev_id >= 0x6920u && dev_id <= 0x693Fu) return "tonga";
    if (dev_id == 0x7300u)                      return "fiji";
    if (dev_id >= 0x9870u && dev_id <= 0x987Fu) return "carrizo";
    if (dev_id == 0x98E4u)                      return "stoney";
    if (dev_id >= 0x67C0u && dev_id <= 0x67DFu) return "polaris10";
    if (dev_id >= 0x67E0u && dev_id <= 0x67FFu) return "polaris11";
    if (dev_id >= 0x6980u && dev_id <= 0x699Fu) return "polaris12";
    return nullptr;
}

void gcn_log_cons(abi::IoRing& ring, const char* msg, size_t len) {
    const int32_t cfd = amd::open_retry(ring, "/dev/cons", abi::kOpenWrite);
    if (cfd < 0) return;
    int32_t r = abi::kErrAgain;
    for (uint32_t retry = 0; retry < 100u && r == abi::kErrAgain; ++retry) {
        r = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(cfd),
                                               reinterpret_cast<uintptr_t>(msg), static_cast<uint32_t>(len), 0, 156));
    }
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(cfd), 0, 0, 0, 156));
}

bool gcn_load_fw_blob(const amd::FirmwareReader& reader, const char* chip, const char* part,
                      GcnFwBlob* out, bool optional) {
    out->release();
    uint8_t* buf = nullptr;
    size_t len = 0;
    bool from_radeon = false;
    reader.load(chip, part, &buf, &len, &from_radeon);
    if (!buf || len < 64u) {
        if (buf) usr::free(buf);
        if (!optional) {
            char m[128]{}; size_t mp = 0;
            mp = usr::append_str(m, mp, "[amd-gcn] fw ");
            mp = usr::append_str(m, mp, part);
            mp = usr::append_str(m, mp, " read fail shm=");
            mp = usr::append_uint(m, mp, reader.shm_id);
            mp = usr::append_str(m, mp, " len=");
            mp = usr::append_uint(m, mp, len);
            mp = usr::append_str(m, mp, "\n");
            gcn_log_cons(reader.ring, m, mp);
        }
        return false;
    }
    AmdgpuGfxFwHdr hdr{};
    if (len >= sizeof(AmdgpuGfxFwHdr)) {
        auto* dst = reinterpret_cast<uint8_t*>(&hdr);
        for (size_t i = 0; i < sizeof(hdr); ++i) dst[i] = buf[i];
        const uint32_t total_sz  = abi::le32_to_cpu(hdr.size_bytes);
        const uint32_t hdr_sz    = abi::le32_to_cpu(hdr.header_size_bytes);
        const uint16_t hdr_maj   = abi::le16_to_cpu(hdr.header_version_major);
        const uint32_t ucode_sz  = abi::le32_to_cpu(hdr.ucode_size_bytes);
        const uint32_t ucode_off = abi::le32_to_cpu(hdr.ucode_array_offset_bytes);
        if (total_sz == len && hdr_sz >= 32u && hdr_maj >= 1u &&
            ucode_sz > 0u && (ucode_sz & 3u) == 0u && (ucode_off & 3u) == 0u &&
            ucode_off <= len && ucode_sz <= len - ucode_off) {
            out->raw = buf;
            out->dwords = reinterpret_cast<const uint32_t*>(buf + ucode_off);
            out->count = ucode_sz / 4u;
            out->ucode_version = abi::le32_to_cpu(hdr.ucode_version);
            out->big_endian = false;
            return true;
        }
    }
    // Legacy headerless radeon/*.bin blobs (SI/CIK raw BE dwords)
    if (from_radeon && (len & 3u) == 0u) {
        out->raw = buf;
        out->dwords = reinterpret_cast<const uint32_t*>(buf);
        out->count = static_cast<uint32_t>(len / 4u);
        out->big_endian = true;
        return true;
    }
    usr::free(buf);
    if (!optional) {
        char m[128]{}; size_t mp = 0;
        mp = usr::append_str(m, mp, "[amd-gcn] fw ");
        mp = usr::append_str(m, mp, part);
        mp = usr::append_str(m, mp, " hdr fail len=");
        mp = usr::append_uint(m, mp, len);
        mp = usr::append_str(m, mp, "\n");
        gcn_log_cons(reader.ring, m, mp);
    }
    return false;
}

namespace {
// APUs (Kaveri, Kabini, Mullins, Carrizo, Stoney): the DRAM row size comes from the DIMM address maps
bool gcn_is_apu(const GcnDev* d) {
    const uint16_t did = d->device_id;
    return (did >= 0x1304u && did <= 0x131Du) || (did >= 0x9830u && did <= 0x985Fu) ||
           (did >= 0x9870u && did <= 0x987Fu) || did == 0x98E4u;
}

// GB_ADDR_CONFIG ROW_SIZE (0: 1 KiB, 1: 2 KiB, 2: 4 KiB) as amdgpu's gfx_v7/v8 gpu_init: APUs take 2 KiB when a
// DIMM address map is 11 (8 GiB), else 1 KiB; boards 4 << NOOFCOLS of MC_ARB_RAMCFG KiB, at most 4
uint32_t gcn_row_size_field(const GcnDev* d, uint32_t golden) {
    if (gcn_is_apu(d)) {
        const uint32_t m0 = r32(d, 0x2844u), m1 = r32(d, 0x2848u); // MC_FUS_DRAM0/1_BANK_ADDR_MAPPING
        const uint32_t maps[4] = {m0 & 0xFu, m0 >> 4 & 0xFu, m1 & 0xFu, m1 >> 4 & 0xFu};
        bool big = false;
        for (uint32_t m : maps) big |= m == 11u;
        return big ? 1u : 0u;
    }
    const uint32_t ramcfg = r32(d, 0x2760u); // MC_ARB_RAMCFG
    if (ramcfg == 0u || ramcfg == 0xFFFFFFFFu) return golden >> 28 & 3u;
    const uint32_t cols = ramcfg >> 9 & 3u; // NOOFCOLS
    return cols >= 2u ? 2u : cols;          // (4 << cols) KiB rows: 1, 2, then 4 KiB
}
} // namespace

uint32_t gcn_gb_addr_config(const GcnDev* d) {
    const uint16_t did = d->device_id;
    uint32_t cfg;
    if (d->gen == GcnGen::kVi) {
        cfg = 0x22011002u; // Polaris 11 / 12
        if ((did >= 0x9870u && did <= 0x987Fu) || did == 0x98E4u) cfg = 0x22010001u;   // Carrizo, Stoney
        else if (did >= 0x6900u && did <= 0x691Fu) cfg = 0x22010001u;                   // Topaz
        else if ((did >= 0x6920u && did <= 0x693Fu) || did == 0x7300u || (did >= 0x67C0u && did <= 0x67DFu))
            cfg = 0x22011003u;                                                          // Tonga, Fiji, Polaris 10
    } else {
        cfg = did >= 0x67A0u && did <= 0x67BFu ? 0x12011003u : 0x12010001u; // Hawaii; Bonaire, Kaveri, Kabini, Mullins
    }
    return (cfg & ~(3u << 28)) | gcn_row_size_field(d, cfg) << 28;
}

// Active CUs: shader engines and CUs per array as amdgpu's gfx_v7/v8 early init (one array per engine), Polaris from
// ATOM GFX_Info there: here at most 4 engines of 16 CUs, as the bitmaps report them
uint32_t gcn_count_cus(const GcnDev* d) {
    const uint16_t did = d->device_id;
    uint32_t se = 4u, cus = 16u; // Polaris 10 / 11 / 12
    if (d->gen == GcnGen::kCik) {
        if (did >= 0x67A0u && did <= 0x67BFu) cus = 11u;                    // Hawaii
        else if (did >= 0x6640u && did <= 0x665Fu) se = 2u, cus = 7u;       // Bonaire
        else if (did >= 0x1304u && did <= 0x131Du) se = 1u, cus = 8u;       // Kaveri
        else se = 1u, cus = 2u;                                             // Kabini, Mullins
    } else if (d->gen == GcnGen::kVi) {
        if ((did >= 0x9870u && did <= 0x987Fu)) se = 1u, cus = 8u;          // Carrizo
        else if (did == 0x98E4u) se = 1u, cus = 3u;                         // Stoney
        else if (did >= 0x6900u && did <= 0x691Fu) se = 1u, cus = 6u;       // Topaz
        else if (did >= 0x6920u && did <= 0x693Fu) cus = 8u;                // Tonga
        else if (did == 0x7300u) cus = 16u;                                 // Fiji
    } else {
        return 0u;
    }
    uint32_t n = 0u;
    for (uint32_t i = 0u; i < se; ++i) {
        w32(d, 0x30800u, 1u << 30 | i << 16); // GRBM_GFX_INDEX: INSTANCE_BROADCAST, SE i, SH 0
        const uint32_t off = (r32(d, 0x89BCu) | r32(d, 0x89C0u)) >> 16; // CC_ / GC_USER_SHADER_ARRAY_CONFIG INACTIVE_CUS
        n += __builtin_popcount(~off & ((1u << cus) - 1u));
    }
    w32(d, 0x30800u, 0xE0000000u);
    return n;
}

void gcn_raster_config(const GcnDev* d, uint32_t* out_rc0, uint32_t* out_rc1) {
    uint32_t rc0 = 0u, rc1 = 0u;
    const uint16_t did = d->device_id;
    if (d->gen == GcnGen::kVi) {
        if (did == 0x7300u) {
            rc0 = 0x3A00161Au; rc1 = 0x0000002Eu; // Fiji
        } else if ((did >= 0x6920u && did <= 0x693Fu) || (did >= 0x67C0u && did <= 0x67DFu)) {
            rc0 = 0x16000012u; rc1 = 0x0000002Au; // Tonga / Polaris 10
        } else if ((did >= 0x67E0u && did <= 0x67FFu) || (did >= 0x6980u && did <= 0x699Fu)) {
            rc0 = 0x16000012u; rc1 = 0x00000000u; // Polaris 11 / Polaris 12
        } else if ((did >= 0x6900u && did <= 0x691Fu) || (did >= 0x9870u && did <= 0x987Fu)) {
            rc0 = 0x00000010u; rc1 = 0x00000000u; // Topaz / Carrizo
        } else {
            rc0 = 0x00000000u; rc1 = 0x00000000u; // Stoney
        }
    } else if (d->gen == GcnGen::kCik) {
        if (did >= 0x67A0u && did <= 0x67BFu) {
            rc0 = 0x3A00161Au; rc1 = 0x0000002Eu; // Hawaii
        } else if (did >= 0x6640u && did <= 0x665Fu) {
            rc0 = 0x16000012u; rc1 = 0x00000000u; // Bonaire
        } else {
            rc0 = 0x00000000u; rc1 = 0x00000000u; // Kabini / Mullins / Kaveri
        }
    }
    *out_rc0 = rc0;
    *out_rc1 = rc1;
}

void gcn_init_gfx_regs(GcnDev* d) {
    if (d->gen == GcnGen::kSi) return;
    w32(d, 0x8000u, 0x000000FFu);  // GRBM_CNTL (READ_TIMEOUT=0xFF)
    w32(d, 0xC400u, 0x00000003u);  // RLC_CGTT_MGCG_OVERRIDE: override MGCG + CGLS
    w32(d, 0xC404u, 0x00000000u);  // RLC_CGCG_CGLS_CTRL: disable CGCG + CGLS
    w32(d, 0xC420u, 0x00000000u);  // RLC_PG_CNTL: disable GFX power gating
    d->num_cu = gcn_count_cus(d);
    w32(d, 0x30800u, 0xE0000000u); // GRBM_GFX_INDEX = SE/SH/INSTANCE broadcast
    w32(d, 0x8C00u, 0x00000000u);  // SQ_CONFIG
    gcn_sh_mem_init(d);
    w32(d, 0x9060u, 0x00000020u);  // SX_DEBUG_1
    w32(d, 0x9100u, 0x00000000u);  // SPI_CONFIG_CNTL
    w32(d, 0x9508u, 0x00010000u);  // TA_CNTL_AUX
    w32(d, 0x9830u, 0x00000000u);  // DB_DEBUG
    w32(d, 0x9834u, 0x00000000u);  // DB_DEBUG2
    w32(d, 0x9838u, 0x00000000u);  // DB_DEBUG3
    w32(d, 0x8A14u, 0x00000007u);  // PA_CL_ENHANCE (CLIP_VTX_REORDER_ENA | NUM_CLIP_SEQ=3)
    d->gb_addr_config = gcn_gb_addr_config(d);
    w32(d, 0x98F8u, d->gb_addr_config); // GB_ADDR_CONFIG
    w32(d, 0x2F4Cu, d->gb_addr_config); // HDP_ADDR_CONFIG
    // GB_TILE_MODE0..31 and GB_MACROTILE_MODE0..15 (but 7) as amdgpu's tiling_mode_table_init
    for (uint32_t i = 0u; i < kGcnTileModes; ++i)
        if (gcn_tile_programmed(d, i)) w32(d, 0x9910u + i * 4u, gcn_tile_mode(d, i));
    for (uint32_t i = 0u; i < kGcnMacroTileModes; ++i)
        if (i != 7u) w32(d, 0x9990u + i * 4u, gcn_macrotile_mode(d, i));
    const uint32_t sc_fifo = (d->gen == GcnGen::kVi)
        ? ((0x20u << 0) | (0x100u << 6) | (0x30u << 15) | (0x130u << 21))
        : ((0x20u << 0) | (0x40u  << 6) | (0x30u << 15) | (0x30u  << 21));
    w32(d, 0x8BCCu, sc_fifo);      // PA_SC_FIFO_SIZE
    w32(d, 0x8B24u, (4095u << 0) | (255u << 16)); // PA_SC_FORCE_EOV_MAX_CNTS
    w32(d, 0x88C4u, (2u << 0) | (2u << 6));       // VGT_CACHE_INVALIDATION (VC_AND_TC | ES_AND_GS_AUTO)
    w32(d, 0x88D4u, 16u);          // VGT_GS_VERTEX_REUSE
    w32(d, 0x8974u, 1u);           // VGT_NUM_INSTANCES
    w32(d, 0x8A60u, 0u);           // PA_SU_LINE_STIPPLE_VALUE
    w32(d, 0x8B10u, 0u);           // PA_SC_LINE_STIPPLE_STATE
    w32(d, 0x913Cu, 4u);           // SPI_CONFIG_CNTL_1 (VTX_DONE_DELAY=4)
    w32(d, 0x90E0u, 0xFFFFFFFFu);  // SPI_STATIC_THREAD_MGMT_1
    w32(d, 0x90E4u, 0xFFFFFFFFu);  // SPI_STATIC_THREAD_MGMT_2
    w32(d, 0x90E8u, 0xFFFFFFFFu);  // SPI_STATIC_THREAD_MGMT_3
    w32(d, 0x90ECu, 0x000001FFu);  // SPI_PS_MAX_WAVE_ID (max 512 waves/SE)
    w32(d, 0xB118u, 0x003FFFFFu);  // SPI_SHADER_PGM_RSRC3_VS
    w32(d, 0xB01Cu, 0x003FFFFFu);  // SPI_SHADER_PGM_RSRC3_PS
}

// Linux smu7_smumgr.c + polaris10_smumgr.c: load SMC + CP/RLC/MEC microcode via SMU7 on VI/Polaris.
bool gcn_vi_smu_load_ucode(abi::IoRing& ring, GcnDev* d, const char* chip,
                           uint16_t dev_id, uint8_t pci_rev,
                           const amd::FirmwareReader& reader,
                           const GcnFwBlob& pfp, const GcnFwBlob& ce, const GcnFwBlob& me,
                           const GcnFwBlob& rlc, const GcnFwBlob& mec, bool rlc_ok, bool mec_ok) {
    // SMU 7.1.3 MMIO byte offsets (dword offsets * 4)
    constexpr uintptr_t kRegSmcIndAccessCntl = 0x0248u; // mmSMC_IND_ACCESS_CNTL (0x92)
    constexpr uintptr_t kRegSmcMessage0      = 0x0250u; // mmSMC_MESSAGE_0 (0x94)
    constexpr uintptr_t kRegSmcResp0         = 0x0254u; // mmSMC_RESP_0 (0x95)
    constexpr uintptr_t kRegSmcMsgArg0       = 0x0290u; // mmSMC_MSG_ARG_0 (0xA4)
    constexpr uintptr_t kRegSmcIndIndex11    = 0x06B0u; // mmSMC_IND_INDEX_11 (0x1AC)
    constexpr uintptr_t kRegSmcIndData11     = 0x06B4u; // mmSMC_IND_DATA_11 (0x1AD)

    // SMC indirect byte addresses
    constexpr uint32_t kIxSmcResetCntl       = 0x80000000u;
    constexpr uint32_t kIxSmcClockCntl0      = 0x80000004u;
    constexpr uint32_t kIxSmcPcC             = 0x80000370u;
    constexpr uint32_t kIxRcuUcEvents        = 0xC0000004u;
    constexpr uint32_t kIxSmuStatus          = 0xE0003088u;
    constexpr uint32_t kIxSmuFirmware        = 0xE00030A4u;
    constexpr uint32_t kIxFirmwareFlags      = 0x0003F000u;
    constexpr uint32_t kSmuFwHeaderLoc       = 0x00020000u;

    auto smc_r32 = [&](uint32_t addr) -> uint32_t {
        w32(d, kRegSmcIndAccessCntl, r32(d, kRegSmcIndAccessCntl) & ~0x800u);
        w32(d, kRegSmcIndIndex11, addr);
        return r32(d, kRegSmcIndData11);
    };
    auto smc_w32 = [&](uint32_t addr, uint32_t val) {
        w32(d, kRegSmcIndAccessCntl, r32(d, kRegSmcIndAccessCntl) & ~0x800u);
        w32(d, kRegSmcIndIndex11, addr);
        w32(d, kRegSmcIndData11, val);
    };
    auto smc_send = [&](uint16_t msg, uint32_t arg, bool has_arg) -> uint32_t {
        for (uint32_t i = 0; i < 1000u; ++i) {
            if (r32(d, kRegSmcResp0) != 0u) break;
            usr::sleep_ms(ring, 1u);
        }
        if (has_arg) w32(d, kRegSmcMsgArg0, arg);
        w32(d, kRegSmcResp0, 0u);
        w32(d, kRegSmcMessage0, msg);
        for (uint32_t i = 0; i < 2000u; ++i) {
            const uint32_t resp = r32(d, kRegSmcResp0);
            if (resp != 0u) return resp;
            usr::sleep_ms(ring, 1u);
        }
        return 0u;
    };

    const bool smc_running = ((smc_r32(kIxSmcClockCntl0) & 1u) == 0u) &&
                             (smc_r32(kIxSmcPcC) >= 0x20100u);
    if (!smc_running) {
        const uint32_t smu_fw_reg = smc_r32(kIxSmuFirmware);
        const bool prot_mode = ((smu_fw_reg >> 16) & 1u) != 0u;
        const bool hard_key  = ((smu_fw_reg >> 17) & 1u) != 0u;

        GcnFwBlob smc{};
        bool smc_ok = false;
        const bool is_p21 = (dev_id == 0x67EFu && (pci_rev == 0xE0u || pci_rev == 0xE5u)) ||
                            (dev_id == 0x67FFu && (pci_rev == 0xCFu || pci_rev == 0xEFu || pci_rev == 0xFFu));
        const bool is_p31 = (dev_id == 0x67EFu && pci_rev == 0xE2u);
        if (hard_key) {
            if (is_p21)      smc_ok = gcn_load_fw_blob(reader, chip, "k_smc",  &smc, true);
            else if (is_p31) smc_ok = gcn_load_fw_blob(reader, chip, "k2_smc", &smc, true);
            if (!smc_ok)     smc_ok = gcn_load_fw_blob(reader, chip, "smc",    &smc, false);
        } else {
            smc_ok = gcn_load_fw_blob(reader, chip, "smc_sk", &smc, true);
            if (!smc_ok) smc_ok = gcn_load_fw_blob(reader, chip, "smc", &smc, false);
        }
        if (!smc_ok || smc.count * 4u > 0x20000u) {
            d->base.hw_warp_info = !smc_ok ? 111u : 112u;
            smc.release();
            return false;
        }

        if (!prot_mode) {
            for (uint32_t i = 0; i < 200000u; ++i) {
                if ((smc_r32(kIxRcuUcEvents) & 0x80u) != 0u) break;
                asm volatile("" ::: "memory");
            }
            smc_w32(kIxFirmwareFlags, 0u);
        }

        // Assert SMC reset and upload SMC image to 0x20000 using AUTO_INCREMENT_IND_11.
        smc_w32(kIxSmcResetCntl, smc_r32(kIxSmcResetCntl) | 1u);
        w32(d, kRegSmcIndIndex11, kSmuFwHeaderLoc);
        w32(d, kRegSmcIndAccessCntl, r32(d, kRegSmcIndAccessCntl) | 0x800u);
        for (uint32_t i = 0; i < smc.count; ++i) {
            w32(d, kRegSmcIndData11, abi::le32_to_cpu(smc.dwords[i]));
        }
        w32(d, kRegSmcIndAccessCntl, r32(d, kRegSmcIndAccessCntl) & ~0x800u);
        smc.release();

        if (prot_mode) {
            smc_w32(kIxSmuStatus, 0u);
            smc_w32(kIxSmcClockCntl0, smc_r32(kIxSmcClockCntl0) & ~1u);
            smc_w32(kIxSmcResetCntl, smc_r32(kIxSmcResetCntl) & ~1u);
            for (uint32_t i = 0; i < 500000u; ++i) {
                if ((smc_r32(kIxRcuUcEvents) & 0x10000u) != 0u) break;
                asm volatile("" ::: "memory");
            }
            (void)smc_send(0x100u, kSmuFwHeaderLoc, true); // PPSMC_MSG_Test(0x20000)
            uint32_t st = 0u;
            for (uint32_t i = 0; i < 500000u; ++i) {
                st = smc_r32(kIxSmuStatus);
                if ((st & 1u) != 0u) break; // SMU_DONE
                asm volatile("" ::: "memory");
            }
            if ((st & 2u) == 0u) { d->base.hw_warp_info = 12u; return false; } // SMU_PASS
            smc_w32(kIxFirmwareFlags, 0u);
            smc_w32(kIxSmcResetCntl, smc_r32(kIxSmcResetCntl) | 1u);
            smc_w32(kIxSmcResetCntl, smc_r32(kIxSmcResetCntl) & ~1u);
        } else {
            smc_w32(0x0u, 0xE0008040u); // jump on start
            smc_w32(kIxSmcClockCntl0, smc_r32(kIxSmcClockCntl0) & ~1u);
            smc_w32(kIxSmcResetCntl, smc_r32(kIxSmcResetCntl) & ~1u);
        }
        bool fw_rdy = false;
        for (uint32_t i = 0; i < 500000u; ++i) {
            if ((smc_r32(kIxFirmwareFlags) & 1u) != 0u) { fw_rdy = true; break; }
            asm volatile("" ::: "memory");
        }
        if (!fw_rdy) { d->base.hw_warp_info = 13u; return false; }
    }

    // Read SoftRegisters base from SMU74_Firmware_Header (offset 0x30) and clear UcodeLoadStatus (+0x6C).
    const uint32_t soft_regs = smc_r32(kSmuFwHeaderLoc + 0x30u);
    if (soft_regs != 0u) smc_w32(soft_regs + 0x6Cu, 0u);

    // Reserve top 800 KiB of vb_pool for SMU DRAM scratch, and stage TOC + ucodes at start of vb_pool.
    constexpr uint32_t kSmuScratchBytes = 200u * 4096u;
    if (d->vb_pool_bytes < kSmuScratchBytes + 1024u * 1024u) { d->base.hw_warp_info = 14u; return false; }
    const uint32_t smu_buf_off = d->vb_pool_bytes - kSmuScratchBytes;
    const uint64_t smu_buf_mc = d->vram_mc_base + d->vb_vram_off + smu_buf_off;
    d->vb_pool_bytes = smu_buf_off;

    const uint32_t r252 = smc_send(0x252u, static_cast<uint32_t>(smu_buf_mc >> 32), true);        // PPSMC_MSG_SMU_DRAM_ADDR_HI
    if (r252 != 1u) { d->base.hw_warp_info = 1450u + (r252 & 0xFFu); return false; }
    (void)smc_send(0x253u, static_cast<uint32_t>(smu_buf_mc & 0xFFFFFFFFu), true); // PPSMC_MSG_SMU_DRAM_ADDR_LO

    struct [[gnu::packed]] SmuEntry {
        uint16_t id;
        uint16_t version;
        uint32_t image_addr_high;
        uint32_t image_addr_low;
        uint32_t meta_data_addr_high;
        uint32_t meta_data_addr_low;
        uint32_t data_size_byte;
        uint16_t flags;
        uint16_t num_register_entries;
    };
    struct [[gnu::packed]] SmuToc {
        uint32_t structure_version;
        uint32_t num_entries;
        SmuEntry entry[12];
    };
    SmuToc toc{};
    toc.structure_version = 1u;
    toc.num_entries = 0u;

    uint32_t stage_off = 4096u; // TOC lives at vb_va + 0..4095, images start at +4096
    uint32_t fw_mask = 0u;
    auto add_ucode = [&](uint16_t id, uint32_t mask, const GcnFwBlob& b, uint16_t flags) {
        const uint32_t bytes = b.count * 4u;
        stage_off = (stage_off + 255u) & ~255u;
        auto* dst = reinterpret_cast<volatile uint32_t*>(d->vb_va + stage_off);
        for (uint32_t i = 0; i < b.count; ++i) dst[i] = b.dwords[i];
        const uint64_t mc = d->vram_mc_base + d->vb_vram_off + stage_off;
        SmuEntry& e = toc.entry[toc.num_entries++];
        e.id = id;
        e.version = static_cast<uint16_t>(b.ucode_version & 0xFFFFu);
        e.image_addr_high = static_cast<uint32_t>(mc >> 32);
        e.image_addr_low  = static_cast<uint32_t>(mc & 0xFFFFFFFFu);
        e.meta_data_addr_high = 0u;
        e.meta_data_addr_low  = 0u;
        e.data_size_byte = bytes;
        e.flags = flags;
        e.num_register_entries = 0u;
        stage_off += bytes;
        fw_mask |= mask;
    };

    if (rlc_ok) add_ucode(10u, 0x0400u, rlc, 1u); // UCODE_ID_RLC_G
    add_ucode(3u, 0x0008u, ce,  0u);              // UCODE_ID_CP_CE
    add_ucode(4u, 0x0010u, pfp, 0u);              // UCODE_ID_CP_PFP
    add_ucode(5u, 0x0020u, me,  0u);              // UCODE_ID_CP_ME
    (void)mec; (void)mec_ok;                      // GFX ring only needs RLC/CE/PFP/ME (MEC needs JT1/JT2)

    const auto* toc_u32 = reinterpret_cast<const uint32_t*>(&toc);
    auto* toc_dst = reinterpret_cast<volatile uint32_t*>(d->vb_va);
    for (size_t i = 0; i < sizeof(toc) / 4u; ++i) toc_dst[i] = toc_u32[i];
    gcn_hdp_flush(d);

    const uint64_t toc_mc = d->vram_mc_base + d->vb_vram_off;
    (void)smc_send(0x250u, static_cast<uint32_t>(toc_mc >> 32), true);        // PPSMC_MSG_DRV_DRAM_ADDR_HI
    (void)smc_send(0x251u, static_cast<uint32_t>(toc_mc & 0xFFFFFFFFu), true); // PPSMC_MSG_DRV_DRAM_ADDR_LO
    const uint32_t lresp = smc_send(0x254u, fw_mask, true);                    // PPSMC_MSG_LoadUcodes
    if (lresp != 1u) { d->base.hw_warp_info = 1500u + (lresp & 0xFFu); return false; }

    if (soft_regs != 0u) {
        bool loaded = false;
        for (uint32_t i = 0; i < 2000u; ++i) {
            if ((smc_r32(soft_regs + 0x6Cu) & fw_mask) == fw_mask) { loaded = true; break; }
            usr::sleep_ms(ring, 1u);
        }
        if (!loaded) { d->base.hw_warp_info = 16u; return false; }
    }
    return true;
}

bool gcn_load_cp_microcode(abi::IoRing& ring, GcnDev* d, uint16_t dev_id, uint8_t pci_rev) {
    const char* chip = gcn_chip_fw_prefix(dev_id);
    if (!chip) return false;

    amd::FirmwareReader reader(ring);
    GcnFwBlob pfp{}, ce{}, me{}, rlc{}, mec{}, mec2{};
    const bool ok = gcn_load_fw_blob(reader, chip, "pfp", &pfp) &&
                    gcn_load_fw_blob(reader, chip, "ce",  &ce) &&
                    gcn_load_fw_blob(reader, chip, "me",  &me);
    const bool rlc_ok = gcn_load_fw_blob(reader, chip, "rlc", &rlc, true);
    const bool mec_ok = (d->gen != GcnGen::kSi) &&
                        gcn_load_fw_blob(reader, chip, "mec", &mec, true);
    const bool mec2_ok = (d->gen == GcnGen::kCik) && mec_ok &&
                         gcn_load_fw_blob(reader, chip, "mec2", &mec2, true);

    if (!ok) {
        pfp.release(); ce.release(); me.release(); rlc.release(); mec.release(); mec2.release();
        return false;
    }

    // VI / GFX8 discrete GPUs (Tonga, Fiji, Polaris) load CP/RLC/MEC microcode via SMU7.
    if (d->gen == GcnGen::kVi) {
        const bool smu_ok = gcn_vi_smu_load_ucode(ring, d, chip, dev_id, pci_rev, reader,
                                                  pfp, ce, me, rlc, mec, rlc_ok, mec_ok);
        pfp.release(); ce.release(); me.release(); rlc.release(); mec.release(); mec2.release();
        if (!smu_ok) return false;
        gcn_init_gfx_regs(d);
        return true;
    }

    auto fw_dw = [](const GcnFwBlob& b, uint32_t i) -> uint32_t {
        return b.big_endian ? abi::be32_to_cpu(b.dwords[i]) : abi::le32_to_cpu(b.dwords[i]);
    };

    // Halt PFP, CE, and ME and soft-reset CP before loading microcode RAM
    const uintptr_t me_cntl_reg = (d->gen == GcnGen::kSi) ? kRegSiCpMeCntl : kRegCikCpMeCntl;
    w32(d, me_cntl_reg, kCpHaltMask);
    (void)r32(d, me_cntl_reg);
    constexpr uint32_t kGrbmResetGfx = 0x000033EBu; // CP|CB|DB|PA|SC|SPI|SX|VGT|IA
    w32(d, kRegGrbmSoftReset, kGrbmResetGfx);
    (void)r32(d, kRegGrbmSoftReset);
    for (uint32_t i = 0; i < 8000u; ++i) asm volatile("" ::: "memory");
    w32(d, kRegGrbmSoftReset, 0u);
    (void)r32(d, kRegGrbmSoftReset);
    for (uint32_t i = 0; i < 8000u; ++i) asm volatile("" ::: "memory");
    w32(d, me_cntl_reg, kCpHaltMask);
    (void)r32(d, me_cntl_reg);
    if (rlc_ok) {
        w32(d, 0xC300u, 0u); // RLC_CNTL = stop
        (void)r32(d, 0xC300u);
        if (d->gen == GcnGen::kSi) {
            w32(d, kRegSiRlcUcodeAddr, 0u);
            for (uint32_t i = 0; i < rlc.count; ++i) w32(d, kRegSiRlcUcodeData, fw_dw(rlc, i));
            w32(d, kRegSiRlcUcodeAddr, 0u);
        } else {
            w32(d, 0xC388u, 0u); // RLC_GPM_UCODE_ADDR
            for (uint32_t i = 0; i < rlc.count; ++i) w32(d, 0xC38Cu, fw_dw(rlc, i));
            w32(d, 0xC388u, 0u);
            w32(d, 0xC400u, 0x00000003u); // RLC_CGTT_MGCG_OVERRIDE
            w32(d, 0xC404u, 0x00000000u); // RLC_CGCG_CGLS_CTRL
            w32(d, 0xC420u, 0x00000000u); // RLC_PG_CNTL
        }
        w32(d, 0xC300u, 1u); // RLC_CNTL = RLC_ENABLE_F32
        (void)r32(d, 0xC300u);
        for (uint32_t i = 0; i < 8000u; ++i) asm volatile("" ::: "memory");
    }
    gcn_init_gfx_regs(d);

    // 1. PFP microcode
    w32(d, kRegCpPfpUcodeAddr, 0u);
    for (uint32_t i = 0; i < pfp.count; ++i) w32(d, kRegCpPfpUcodeData, fw_dw(pfp, i));
    w32(d, kRegCpPfpUcodeAddr, 0u);

    // 2. CE microcode
    w32(d, kRegCpCeUcodeAddr, 0u);
    for (uint32_t i = 0; i < ce.count; ++i) w32(d, kRegCpCeUcodeData, fw_dw(ce, i));
    w32(d, kRegCpCeUcodeAddr, 0u);

    // 3. ME microcode
    w32(d, kRegCpMeRamRaddr, 0u);
    w32(d, kRegCpMeRamWaddr, 0u);
    for (uint32_t i = 0; i < me.count; ++i) w32(d, kRegCpMeRamData, fw_dw(me, i));
    w32(d, kRegCpMeRamRaddr, 0u);
    w32(d, kRegCpMeRamWaddr, 0u);

    // 4. Optional MEC1 / MEC2 compute microcode (CIK / VI)
    if (mec_ok) {
        w32(d, kRegCpMecCntl, (1u << 28) | (1u << 30)); // MEC_ME1_HALT | MEC_ME2_HALT
        w32(d, kRegCpMecMe1UcodeAddr, 0u);
        for (uint32_t i = 0; i < mec.count; ++i) w32(d, kRegCpMecMe1UcodeData, fw_dw(mec, i));
        w32(d, kRegCpMecMe1UcodeAddr, 0u);
        if (mec2_ok) {
            w32(d, kRegCpMecMe2UcodeAddr, 0u);
            for (uint32_t i = 0; i < mec2.count; ++i) w32(d, kRegCpMecMe2UcodeData, fw_dw(mec2, i));
            w32(d, kRegCpMecMe2UcodeAddr, 0u);
            w32(d, kRegCpMecCntl, 0u);
        } else {
            w32(d, kRegCpMecCntl, (1u << 30)); // unhalt MEC1 only
        }
    }

    pfp.release(); ce.release(); me.release(); rlc.release(); mec.release(); mec2.release();

    // Keep PFP, CE, and ME halted until CP_RB0_* is programmed.
    return true;
}

// Safe CP bring-up: if CP is halted, attempts to load modern headered amdgpu/*.bin
// (pfp/ce/me) microcode from VFS/NFS; then verifies ring liveness with a bounded EOP fence.
// Never wedges bare-metal hardware if firmware is absent or CP does not respond.
bool gcn_ring_probe_init(abi::IoRing& ring, GcnDev* d, uint16_t dev_id, uint8_t pci_rev) {
    if (d->ring_va == 0 || d->wb_va == 0) return false;

    const uintptr_t me_cntl_reg = (d->gen == GcnGen::kSi) ? kRegSiCpMeCntl : kRegCikCpMeCntl;
    const uint32_t me_cntl = r32(d, me_cntl_reg);
    const uint32_t grbm_st = r32(d, kRegGrbmStatus);
    if (me_cntl == 0xFFFFFFFFu || grbm_st == 0xFFFFFFFFu) {
        d->base.hw_warp_info = 1u;
        return false;
    }

    const uint64_t ring_mc = d->vram_mc_base + d->ring_vram_off;
    const uint64_t rptr_mc = d->wb_mc + (kWbRptrIdx * 4u);

    // Hot-restart path: if CP is already unhalted, has drained the ring (rptr == wptr),
    // and is configured for our exact ring, adopt the live ring at its current RPTR
    // without halting or soft-resetting CP.
    bool adopt_live_ring = false;
    if ((me_cntl & kCpHaltMask) == 0u &&
        (r32(d, kRegCpRb0Base) == static_cast<uint32_t>(ring_mc >> 8)) &&
        ((r32(d, kRegCpRb0Cntl) & 0xFFFFu) == ((12u << 0) | (2u << 8)))) {
        for (uint32_t i = 0; i < 50000u; ++i) {
            if ((r32(d, kRegCpRb0Rptr) & kRingMaskDw) == (r32(d, kRegCpRb0Wptr) & kRingMaskDw)) {
                adopt_live_ring = true;
                break;
            }
            asm volatile("" ::: "memory");
        }
    }

    bool loaded_ucode = false;
    if (!adopt_live_ring && (me_cntl & kCpHaltMask) == 0u && (grbm_st & (1u << 31)) != 0u) {
        // Wait briefly for any in-flight work to drain to idle before deciding it's stalled.
        for (uint32_t i = 0; i < 50000u; ++i) {
            if ((r32(d, kRegGrbmStatus) & (1u << 31)) == 0u) break;
            asm volatile("" ::: "memory");
        }
    }
    const uint32_t grbm_st2 = r32(d, kRegGrbmStatus);
    if (!adopt_live_ring && (me_cntl & kCpHaltMask) == 0u && (grbm_st2 & (1u << 31)) != 0u) {
        // Issuing GRBM_SOFT_RESET while CP is unhalted and GUI_ACTIVE=1 can wedge
        // Kabini's MMIO fabric on an already-stalled GPU. Bail out safely instead.
        char msg[112]{};
        size_t p = 0;
        p = usr::append_str(msg, p, "[amd-gcn] skip reset: cp active+stalled me_cntl=0x");
        for (int sh = 28; sh >= 0; sh -= 4) {
            const uint32_t nib = (me_cntl >> sh) & 0xFu;
            msg[p++] = static_cast<char>(nib < 10u ? ('0' + nib) : ('a' + nib - 10u));
        }
        p = usr::append_str(msg, p, " grbm=0x");
        for (int sh = 28; sh >= 0; sh -= 4) {
            const uint32_t nib = (grbm_st2 >> sh) & 0xFu;
            msg[p++] = static_cast<char>(nib < 10u ? ('0' + nib) : ('a' + nib - 10u));
        }
        msg[p++] = '\n';
        gcn_log_cons(ring, msg, p);
        d->base.hw_warp_info = 2u;
        return false;
    }
    if ((me_cntl & kCpHaltMask) != 0u) {
        if (!gcn_load_cp_microcode(ring, d, dev_id, pci_rev)) {
            char msg[96]{};
            size_t p = 0;
            p = usr::append_str(msg, p, "[amd-gcn] cp halted me_cntl=0x");
            for (int sh = 28; sh >= 0; sh -= 4) {
                const uint32_t nib = (me_cntl >> sh) & 0xFu;
                msg[p++] = static_cast<char>(nib < 10u ? ('0' + nib) : ('a' + nib - 10u));
            }
            p = usr::append_str(msg, p, " ucode=FAIL\n");
            gcn_log_cons(ring, msg, p);
            d->ring_ready = false;
            if (d->base.hw_warp_info == 0u) d->base.hw_warp_info = 3u;
            return false;
        }
        loaded_ucode = true;
    }

    auto* ring_mem = reinterpret_cast<volatile uint32_t*>(d->ring_va);
    auto* wb = reinterpret_cast<volatile uint32_t*>(d->wb_va);

    if (adopt_live_ring) {
        const uint32_t cur_rptr = r32(d, kRegCpRb0Rptr) & kRingMaskDw;
        for (uint32_t i = 0; i < 64u; ++i) wb[i] = 0u;
        wb[kWbRptrIdx] = abi::cpu_to_le32(cur_rptr);
        gcn_hdp_flush(d);
        d->ring_wptr = cur_rptr;
        d->ring_committed_wptr = cur_rptr;
        d->fence_seq = 1u;
        d->draw_fence = 0u;
    } else {
        for (uint32_t i = 0; i < kRingDwords; ++i) ring_mem[i] = abi::cpu_to_le32(pm4_type2());
        for (uint32_t i = 0; i < 64u; ++i) wb[i] = 0u;
        gcn_hdp_flush(d);

        // Halt CP while programming CP_RB0_* registers so ring starts cleanly at rptr=wptr=0.
        w32(d, me_cntl_reg, kCpHaltMask);
        (void)r32(d, me_cntl_reg);
        gcn_init_gfx_regs(d);

        // Program CP_RB0 (RB_BUFSZ = log2(8192/2)=12)
        // First reset RPTR to 0 via RB_RPTR_WR_ENA (bit 31) + RB_NO_UPDATE (bit 27).
        const uint32_t rb_cntl = (d->gen == GcnGen::kVi)
            ? ((12u << 0) | (10u << 8) | (3u << 15) | (1u << 22)) // RB_BUFSZ=12, BLKSZ=10, MTYPE=3, MIN_IB_AVAILSZ=1
            : ((12u << 0) | (2u << 8));
        w32(d, kRegCpRb0Cntl, rb_cntl | (1u << 27) | (1u << 31));
        w32(d, kRegCpRb0RptrWr, 0u);
        w32(d, kRegCpRb0Wptr, 0u);
        w32(d, kRegCpRb0RptrAddr, static_cast<uint32_t>(rptr_mc & 0xFFFFFFFCu));
        w32(d, kRegCpRb0RptrAddrHi, static_cast<uint32_t>(rptr_mc >> 32));
        w32(d, kRegCpRb0Base, static_cast<uint32_t>(ring_mc >> 8));
        if (d->gen == GcnGen::kVi) {
            w32(d, 0xC2C4u, static_cast<uint32_t>((ring_mc >> 8) >> 32)); // CP_RB0_BASE_HI
            w32(d, 0xC164u, r32(d, 0xC164u) & ~0x40000000u);              // CP_RB_DOORBELL_CONTROL: disable doorbell
            w32(d, 0xC2B8u, 7u);                                          // CP_MAX_CONTEXT
            w32(d, 0xC140u, 0u);                                          // CP_ENDIAN_SWAP
            w32(d, 0xC12Cu, 1u);                                          // CP_DEVICE_ID
        }
        if (d->gen != GcnGen::kSi) {
            w32(d, 0xC1E4u, (0x16u << 8) | 0x30u); // CP_QUEUE_THRESHOLDS
            w32(d, kRegCpMeqThresholds, (0x30u << 16) | 0x60u);
            w32(d, kRegCpRbVmid, 0u);
            w32(d, kRegCpSemWaitTimer, 0u);
            w32(d, kRegCpSemIncompleteTimer, 0u);
            w32(d, kRegCpRbWptrDelay, 0u);
            w32(d, kRegScratchUmsk, 0u);
            w32(d, kRegCpDebug, 0u);
        }
        w32(d, kRegCpRb0Cntl, rb_cntl);
        (void)r32(d, kRegCpRb0Cntl);

        // Unhalt PFP, CE, and ME now that CP_RB0 is configured.
        w32(d, me_cntl_reg, 0u);
        (void)r32(d, me_cntl_reg);

        d->ring_wptr = 0u;
        d->ring_committed_wptr = 0u;
        d->fence_seq = 1u;
        d->draw_fence = 0u;
    }

    // Submit CLEAR_STATE (resets internal CP/SPI/VGT/PA/SC/DB/CB state machines on cold boot)
    // followed by register setup via CP WRITE_DATA and a bounded probe fence.
    auto emit = [d](uint32_t dw) { gcn_ring_emit(d, dw); };
    if (d->gen != GcnGen::kSi) {
        emit(pm4_type3(0x28u, 2u)); // PACKET3_CONTEXT_CONTROL
        emit(0x80000000u);
        emit(0x80000000u);
        emit(pm4_type3(0x12u, 1u)); // PACKET3_CLEAR_STATE
        emit(0u);
        auto pm4_wreg = [&](uint32_t reg_byte_off, uint32_t val) {
            emit(pm4_type3(kPm4WriteData, 4u));
            emit(0u); // DST_SEL=0 (register), ENGINE_SEL=0 (ME)
            emit(reg_byte_off >> 2);
            emit(0u);
            emit(val);
        };
        if (!d->gb_addr_config) d->gb_addr_config = gcn_gb_addr_config(d);
        pm4_wreg(0x98F8u, d->gb_addr_config); // GB_ADDR_CONFIG
        for (uint32_t i = 0u; i < kGcnTileModes; ++i)
            if (gcn_tile_programmed(d, i)) pm4_wreg(0x9910u + i * 4u, gcn_tile_mode(d, i));
        for (uint32_t i = 0u; i < kGcnMacroTileModes; ++i)
            if (i != 7u) pm4_wreg(0x9990u + i * 4u, gcn_macrotile_mode(d, i));
    }
    emit(pm4_type3(kPm4Nop, 1u));
    emit(0u);
    const uint64_t wd_mc = d->wb_mc + ((kWbFenceIdx + 1u) * 4u);
    emit(pm4_type3(kPm4WriteData, 4u));
    emit((5u << 8) | (1u << 20)); // DST_SEL=5 (memory), WR_CONFIRM=1, ENGINE_SEL=0 (ME)
    emit(static_cast<uint32_t>(wd_mc & 0xFFFFFFFCu));
    emit(static_cast<uint32_t>(wd_mc >> 32));
    emit(2u);
    pm4_event_write_eop(emit, kEventBottomOfPipeTs, kEventIdxEop,
                        d->wb_mc + (kWbFenceIdx * 4u), 1u, 0u, d->fence_seq, 0u, 0u);
    while ((d->ring_wptr & 7u) != 0u) emit(pm4_type2());
    gcn_ring_commit(d);

    // Bounded poll for CP response (periodically flush HDP read cache so CPU sees VRAM writeback)
    bool fence_ok = false;
    for (uint32_t spin = 0; spin < 50000u; ++spin) {
        if ((spin & 255u) == 0u) gcn_hdp_flush(d);
        if (abi::le32_to_cpu(wb[kWbFenceIdx]) >= d->fence_seq) {
            fence_ok = true;
            break;
        }
        asm volatile("" ::: "memory");
    }

    {
        auto append_hex = [](char* buf, size_t pos, uint32_t v) -> size_t {
            for (int sh = 28; sh >= 0; sh -= 4) {
                const uint32_t nib = (v >> sh) & 0xFu;
                buf[pos++] = static_cast<char>(nib < 10u ? ('0' + nib) : ('a' + nib - 10u));
            }
            return pos;
        };
        char msg[128]{};
        size_t p = 0;
        p = usr::append_str(msg, p, "[amd-gcn] cp ok=");
        p = usr::append_uint(msg, p, fence_ok ? 1u : 0u);
        p = usr::append_str(msg, p, " rptr=");
        p = usr::append_uint(msg, p, r32(d, kRegCpRb0Rptr));
        p = usr::append_str(msg, p, " grbm=0x");
        p = append_hex(msg, p, r32(d, kRegGrbmStatus));
        p = usr::append_str(msg, p, "\n");
        gcn_log_cons(ring, msg, p);
    }

    if (fence_ok) return gcn_ring_up(d), true;

    // CP did not respond — re-halt if we unhalted it and fall back cleanly.
    if (loaded_ucode) w32(d, me_cntl_reg, kCpHaltMask);
    d->ring_ready = false;
    d->base.hw_warp_info = adopt_live_ring ? 4u : 5u;
    return false;
}

// /dev/fb0/ctl: ring timeouts, the registers of the last one, the GART size
void gcn_hw_status(FbDev* self, gpu::Vec<char>& out) {
    const auto* d = reinterpret_cast<const GcnDev*>(self);
    char buf[480]{};
    size_t p = usr::append_str(buf, 0, " resets=");
    p = usr::append_uint(buf, p, d->reset_count);
    p = usr::append_str(buf, p, " gart_kib=");
    p = usr::append_uint(buf, p, d->gart_bytes >> 10);
    p = usr::append_str(buf, p, " scratch="), p = usr::append_uint(buf, p, d->scratch_waves);
    p = usr::append_str(buf, p, "x"), p = usr::append_uint(buf, p, d->scratch_wave_bytes);
    p = usr::append_str(buf, p, " cus="), p = usr::append_uint(buf, p, d->num_cu);
    p = usr::append_str(buf, p, " ring_flips="), p = usr::append_uint(buf, p, d->cp_flips);
    if (d->mmio && d->base.width) { // the DCE registers: displayed surface and cursor plane
        const uintptr_t o = d->crtc_off;
        const uint64_t prim = uint64_t{r32(d, kRegGrphPrimaryAddrHi + o) & 0xFFu} << 32 | r32(d, kRegGrphPrimaryAddr + o);
        const uint64_t cur = uint64_t{r32(d, kRegCurSurfaceAddrHi + o) & 0xFFu} << 32 | r32(d, kRegCurSurfaceAddr + o);
        auto hex = [&](const char* k, uint64_t v) {
            p = usr::append_str(buf, p, k);
            for (int sh = 36; sh >= 0; sh -= 4) {
                const uint32_t nib = static_cast<uint32_t>(v >> sh) & 0xFu;
                buf[p++] = static_cast<char>(nib < 10u ? ('0' + nib) : ('a' + nib - 10u));
            }
        };
        p = usr::append_str(buf, p, " scanout="), p = usr::append_uint(buf, p, prim - d->vram_mc_base);
        p = usr::append_str(buf, p, ":"), p = usr::append_uint(buf, p, r32(d, kRegGrphPitch + o));
        hex(":", r32(d, kRegGrphControl + o)), hex(":", r32(d, kRegGrphUpdate + o));
        p = usr::append_str(buf, p, ":"), p = usr::append_uint(buf, p, r32(d, kRegGrphXEnd + o));
        p = usr::append_str(buf, p, "x"), p = usr::append_uint(buf, p, r32(d, kRegGrphYEnd + o));
        hex(" cursor=", cur - d->vram_mc_base), hex(":", r32(d, kRegCurControl + o));
        hex(":", r32(d, kRegCurPosition + o)), hex(":", r32(d, kRegCurSize + o));
    }
    if (d->lost.where) buf[p++] = ' ', p = gcn_lost_str(d, buf, p);
    for (size_t i = 0; i < p; ++i) (void)out.push(buf[i]);
    p = usr::append_str(buf, 0, " cpu_waits=");
    for (uint32_t i = 0; i < 4u; ++i) p = usr::append_uint(buf, p, d->cpu_waits[i]), buf[p++] = i < 3u ? ',' : ':';
    for (uint32_t i = 0; i < 64u; ++i)
        if (d->cpu_wait_op[i]) buf[p++] = static_cast<char>(i | 64u), p = usr::append_uint(buf, p, d->cpu_wait_op[i]), buf[p++] = ',';
    for (size_t i = 0; i < p; ++i) (void)out.push(buf[i]);
    if (d->mmio) { // MC_VM_FB_LOCATION, AGP_TOP, AGP_BOT, AGP_BASE, SYSTEM_APERTURE_LOW, _HIGH, _DEFAULT
        char sw[192];
        const size_t n = gcn_settings_str(d, sw, 0u);
        for (size_t i = 0; i < n; ++i) (void)out.push(sw[i]);
        for (const char* c = " mc="; *c; ++c) (void)out.push(*c);
        static constexpr uintptr_t kMc[7] = {kRegMcVmFbLocation, kRegMcVmAgpTop, kRegMcVmAgpBot, 0x2030u,
                                             kRegMcVmSysAperLow, kRegMcVmSysAperHigh, kRegMcVmSysAperDefault};
        for (uint32_t i = 0; i < 7u; ++i) {
            const uint32_t v = r32(d, kMc[i]);
            for (int sh = 28; sh >= 0; sh -= 4) (void)out.push("0123456789abcdef"[(v >> sh) & 0xFu]);
            if (i + 1u < 7u) (void)out.push(':');
        }
        // VGA_RENDER_CONTROL, VGA_HDP_CONTROL, VGA_MEMORY_BASE_ADDRESS(_HIGH), D1..D6VGA_CONTROL
        static constexpr uintptr_t kVga[10] = {kRegVgaRenderControl, kRegVgaHdpControl, 0x0310u, 0x0324u, 0x0330u, 0x0338u,
                                               0x03E0u, 0x03E4u, 0x03E8u, 0x03ECu};
        for (const char* c = " vga="; *c; ++c) (void)out.push(*c);
        for (uint32_t i = 0; i < 10u; ++i) {
            const uint32_t v = r32(d, kVga[i]);
            for (int sh = 28; sh >= 0; sh -= 4) (void)out.push("0123456789abcdef"[(v >> sh) & 0xFu]);
            if (i + 1u < 10u) (void)out.push(':');
        }
    }
    if (d->dbg_trace) {
        (void)gcn_trace_str(d, out);
        for (size_t i = 0; i < d->trace_ops.size(); ++i) (void)out.push(d->trace_ops[i]);
        for (size_t i = 0; i + 1u < d->trace_vb.size() && i < 64u; i += 2u) {
            const volatile uint8_t* m = gcn_mem_cpu(d, d->trace_vb[i], d->trace_vb[i + 1u]);
            uint32_t sum = 0u;
            for (uint64_t k = 0; m && k + 4u <= d->trace_vb[i + 1u]; k += 4u)
                sum += static_cast<uint32_t>(m[k]) | m[k + 1] << 8 | m[k + 2] << 16 | uint32_t{m[k + 3]} << 24;
            char b[24];
            const size_t p2 = usr::append_uint(b, usr::append_str(b, 0, " vbnow="), sum);
            for (size_t k = 0; k < p2; ++k) (void)out.push(b[k]);
        }
    }
    if (d->lost.where && d->lost.draw.set) {
        char note[256];
        gcn_draw_note_text(d->lost.draw, note, sizeof note);
        for (const char* c = " draw="; *c; ++c) (void)out.push(*c);
        for (const char* c = note; *c; ++c) (void)out.push(*c);
        for (const char* c = " tex="; *c; ++c) (void)out.push(*c);
        for (uint32_t i = 0; i < 24u; ++i)
            for (int sh = 28; sh >= -4; sh -= 4) {
                const uint32_t nib = sh < 0 ? 16u : (d->lost.tex[i] >> sh) & 0xFu;
                (void)out.push(nib == 16u ? (i + 1u < 24u ? ',' : ' ') : static_cast<char>(nib < 10u ? '0' + nib : 'a' + nib - 10u));
            }
        if (d->lost_fs.size()) for (const char* c = "fscode="; *c; ++c) (void)out.push(*c);
        for (size_t i = 0; i < d->lost_fs.size(); ++i)
            for (int sh = 28; sh >= -4; sh -= 4) {
                const uint32_t nib = sh < 0 ? 16u : (d->lost_fs[i] >> sh) & 0xFu;
                (void)out.push(nib == 16u ? (i + 1u < d->lost_fs.size() ? ',' : ' ')
                                          : static_cast<char>(nib < 10u ? '0' + nib : 'a' + nib - 10u));
            }
    }
}

bool gcn_hw_work(FbDev* self, uint32_t n, GpuWork& w) {
    const auto* d = reinterpret_cast<const GcnDev*>(self);
    if (n) return false;
    const auto* wb = reinterpret_cast<const volatile uint32_t*>(d->wb_va);
    const uint32_t last = d->fence_seq + (d->ring_wptr != d->fence_wptr ? 1u : 0u);
    w = GpuWork{d->ring_work, d->fence_seq + 1u, last, wb ? abi::le32_to_cpu(wb[kWbFenceIdx]) : d->fence_seq};
    return true;
}

bool gcn_ring_wait_space(GcnDev* d, uint32_t dwords) {
    if (!d->ring_ready) return false;
    const uint32_t need = dwords + 16u;
    auto* wb = reinterpret_cast<volatile uint32_t*>(d->wb_va);
    const uint32_t rptr0 = abi::le32_to_cpu(wb[kWbRptrIdx]) & kRingMaskDw;
    if (((rptr0 - d->ring_wptr - 1u) & kRingMaskDw) >= need) return true;
    // Commit any deferred packets so the CP can drain the ring and free space.
    if (d->ring_wptr != d->ring_committed_wptr) gcn_ring_commit(d);
    if (gcn_poll(d, 5000000u, 63u, [&](uint32_t spin) {
            const uint32_t rptr = abi::le32_to_cpu(wb[kWbRptrIdx]) & kRingMaskDw;
            if (((rptr - d->ring_wptr - 1u) & kRingMaskDw) >= need) return true;
            const uint32_t mmio_rptr = (spin & 4095u) == 4095u ? r32(d, kRegCpRb0Rptr) & kRingMaskDw : rptr;
            return ((mmio_rptr - d->ring_wptr - 1u) & kRingMaskDw) >= need;
        }))
        return true;
    gcn_ring_disable(d, 's');
    return false;
}

void gcn_ih_drain(GcnDev* d) {
    if (!d->ih_enabled) return;
    gcn_hdp_flush(d);
    auto* wb = reinterpret_cast<volatile uint32_t*>(d->wb_va);
    const uint32_t wptr = abi::le32_to_cpu(wb[kWbIhWptrIdx]) & kIhRingMask;
    if (wptr != d->ih_rptr) {
        d->ih_rptr = wptr;
        w32(d, kRegIhRbRptr, d->ih_rptr);
    }
}

void gcn_ih_init(GcnDev* d) {
    if (!d->irq_claimed || !d->ring_ready || d->ih_va == 0 || d->wb_va == 0) return;
    const uint32_t rb_cntl_cur = r32(d, kRegIhRbCntl);
    if (rb_cntl_cur == 0xFFFFFFFFu) return;

    // Disable IH ring before programming base/size
    w32(d, kRegIhRbCntl, rb_cntl_cur & ~1u);
    w32(d, kRegIhCntl, 0u);
    (void)r32(d, kRegIhCntl);

    auto* ih_mem = reinterpret_cast<volatile uint32_t*>(d->ih_va);
    for (uint32_t i = 0; i < (kIhRingBytes >> 2); ++i) ih_mem[i] = 0u;
    auto* wb = reinterpret_cast<volatile uint32_t*>(d->wb_va);
    wb[kWbIhWptrIdx] = 0u;
    gcn_hdp_flush(d);

    const uint64_t ih_mc = d->vram_mc_base + d->ih_vram_off;
    const uint64_t ih_wptr_mc = d->wb_mc + (kWbIhWptrIdx * 4u);

    w32(d, kRegInterruptCntl2, static_cast<uint32_t>(ih_mc >> 8));
    w32(d, kRegInterruptCntl, 0u); // dummy read disabled; write-confirm via MC
    w32(d, kRegIhRbBase, static_cast<uint32_t>(ih_mc >> 8));
    w32(d, kRegIhRbRptr, 0u);
    w32(d, kRegIhRbWptr, 0u);
    w32(d, kRegIhRbWptrAddrLo, static_cast<uint32_t>(ih_wptr_mc & 0xFFFFFFFCu));
    w32(d, kRegIhRbWptrAddrHi, static_cast<uint32_t>(ih_wptr_mc >> 32));

    // RB_ENABLE (bit 0) | RB_SIZE=11 (2^11 dwords = 8192B, bits 5:1) | WPTR_WRITEBACK_ENABLE (bit 8) | WPTR_OVERFLOW_CLEAR (bit 31)
    w32(d, kRegIhRbCntl, (1u << 0) | (11u << 1) | (1u << 8) | (1u << 31));
    // ENABLE_INTR (bit 0) | RPTR_REARM (bit 4) | MC_VMID=0
    w32(d, kRegIhCntl, (1u << 0) | (1u << 4));
    // Enable CP Ring0 EOP timestamp interrupt (TIME_STAMP_INT_ENABLE = bit 26)
    const uint32_t cp_int = r32(d, kRegCpIntCntlRing0);
    if (cp_int != 0xFFFFFFFFu) {
        w32(d, kRegCpIntCntlRing0, cp_int | (1u << 26));
    }
    d->ih_rptr = 0u;
    d->ih_enabled = true;
}

uint64_t gcn_clock_us(const GcnDev* d) { return d->ring ? usr::clock_us(*d->ring) : 0u; }
void gcn_still_working(const GcnDev* d) {
    if (d->ring) usr::still_working(*d->ring);
}

void gcn_wait_idle(FbDev* self) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (!d->ring_ready) {
        gcn_hdp_flush(d);
        return;
    }

    const uint64_t fence_mc = d->wb_mc + (kWbFenceIdx * 4u);
    gcn_op(d, 'i');
    if (!gcn_ring_wait_space(d, 28u)) return;
    const uint32_t seq = ++d->fence_seq, work = d->ring_work;

    auto emit = [d](uint32_t dw) { gcn_ring_emit(d, dw); };
    // Flush CB+DB+TC; the EOP fence flushes CB and DB again at the end of the pipe (amdgpu's gfx fences)
    gcn_emit_cache_sync(d, kCoherAll);
    pm4_event_write_eop(emit, kEventCacheFlushAndInvTs, kEventIdxEop,
                        fence_mc, 1u, 0u, seq, 0u, 0u);
    gcn_ring_commit(d);
    d->ring_work = work, d->fence_wptr = d->ring_wptr, d->fence_work = work; // the fence itself is no work

    auto* wb = reinterpret_cast<volatile uint32_t*>(d->wb_va);
    // Low-latency poll on VRAM writeback fence (avoids 200ms+ kIrqWait stalls on lines without EOP IRQ)
    if (gcn_poll(d, 5000000u, 31u, [&](uint32_t) { return abi::le32_to_cpu(wb[kWbFenceIdx]) >= seq; })) {
        if (d->ih_enabled) gcn_ih_drain(d);
        if (!d->vb_hold) d->vb_write_off = 0u;
        d->last_desc_valid = false;
        d->tc_dirty = true;
        d->pipe_cb_dirty = false;
        d->busy.clear(), d->untracked = false, d->tracked_work = d->ring_work, ++d->idles;
        return;
    }
    gcn_ring_disable(d, 'i');
}

const i2c::BitBangOps kGcnDdcOps = {gcn_ddc_set_lines, gcn_ddc_get_sda, gcn_ddc_get_scl};

} // namespace fb::gcn

namespace fb {
using namespace gcn;

FbDev* probe_amd_gcn_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    using namespace gcn;
    // BAR0 = VRAM aperture, BAR5 (CIK/VI) or BAR2 (SI) = MMIO registers.
    const uintptr_t regs_va = abi::pci_bar_va(pinfo, 5) ? abi::pci_bar_va(pinfo, 5) : abi::pci_bar_va(pinfo, 2);
    if (abi::pci_bar_va(pinfo, 0) == 0 || regs_va == 0) return nullptr;

    GcnDev& d = g_gcn;
    d = GcnDev{};
    d.mmio = regs_va;
    d.ring = &ring;
    d.device_id = pinfo.device;
    d.irq = pinfo.irq;

    const char* name = gcn_chip_name(pinfo.device, &d.gen);

    // Determine GPU MC VRAM base address from MC_VM_FB_LOCATION (fallback to BAR0)
    const uint32_t fb_loc = r32(&d, kRegMcVmFbLocation);
    if (fb_loc != 0u && fb_loc != 0xFFFFFFFFu) {
        d.vram_mc_base = static_cast<uint64_t>(fb_loc & 0xFFFFu) << 24;
        // Preserve BIOS/GOP GMC aperture if already configured; only open if zeroed.
        if (r32(&d, kRegMcVmSysAperHigh) == 0u) {
            const uint64_t fb_top = (static_cast<uint64_t>((fb_loc >> 16) + 1u) << 24) - 1ULL;
            w32(&d, kRegMcVmSysAperLow,     static_cast<uint32_t>(d.vram_mc_base >> 12));
            w32(&d, kRegMcVmSysAperHigh,    static_cast<uint32_t>(fb_top >> 12));
            w32(&d, kRegMcVmSysAperDefault, static_cast<uint32_t>(d.vram_mc_base >> 12));
        }
    } else {
        d.vram_mc_base = pinfo.bar[0].addr;
    }

    const size_t avail_vram = static_cast<size_t>(pinfo.bar[0].map_size);
    const uint32_t vb_pool_sz = (avail_vram >= 64u * 1024u * 1024u) ? (4u * 1024u * 1024u)
                              : (avail_vram >= 16u * 1024u * 1024u) ? (1u * 1024u * 1024u)
                                                                    : (128u * 1024u);
    const size_t total_reserve = static_cast<size_t>(kTailFixedBytes) + vb_pool_sz;
    if (avail_vram <= total_reserve) return nullptr;

    const uint32_t tail_base = static_cast<uint32_t>(avail_vram - kTailFixedBytes);
    const uint32_t vb_base   = tail_base - vb_pool_sz;
    const uintptr_t vram_va  = abi::pci_bar_va(pinfo, 0);

    gcn_detect_active_pipe(&d);
    gcn_vga_off(&d);

    d.base.name       = name;
    d.base.hw_present = true;
    d.base.hw_cursor  = true;
    d.base.pixels     = reinterpret_cast<volatile uint32_t*>(vram_va);
    d.base.vram_bytes = vb_base;

    d.vb_vram_off     = vb_base;
    d.vb_pool_bytes   = vb_pool_sz;
    d.vb_va           = vram_va + d.vb_vram_off;
    d.shader_vram_off = tail_base + kShaderPoolOffRel;
    d.shader_va       = vram_va + d.shader_vram_off;
    d.mono_vram_off   = tail_base + kMonoScratchRel;
    d.mono_va         = vram_va + d.mono_vram_off;
    d.ring_vram_off   = tail_base + kRingOffRel;
    d.ring_va         = vram_va + d.ring_vram_off;
    d.cursor_vram_off = tail_base + kCursorOffRel;
    d.mc_default_off  = tail_base + kMcDefaultPageRel;
    d.cursor_va       = vram_va + d.cursor_vram_off;

    d.base.hw_fill_rect            = gcn_hw_fill_rect;
    d.base.hw_blit_2d              = gcn_hw_blit_2d;
    d.base.hw_blit_mono1bpp        = gcn_hw_blit_mono1bpp;
    d.base.hw_set_mode             = gcn_hw_set_mode;
    d.base.hw_set_scanout          = gcn_hw_set_scanout;
    d.base.hw_flush                = gcn_hw_flush;
    d.base.hw_wait_idle            = gcn_wait_idle;
    d.base.hw_fence                = gcn_fence;
    d.base.hw_fence_passed         = gcn_fence_passed;
    d.base.hw_work                 = gcn_hw_work;
    d.base.hw_status               = gcn_hw_status;
    d.base.hw_clear_z16            = gcn_hw_clear_z16;
    d.base.hw_clear_z24s8          = gcn_hw_clear_z24s8;
    d.base.hw_draw_gouraud_tri     = gcn_hw_draw_gouraud_tri;
    d.base.hw_draw_tex_tri         = gcn_hw_draw_tex_tri;
    d.base.hw_draw_tex_tris        = gcn_hw_draw_tex_tris;
    d.base.hw_draw_dual_tex_tris   = gcn_hw_draw_dual_tex_tris;
    d.base.hw_draw_tex_tris_f      = gcn_hw_draw_tex_tris_f;
    d.base.hw_draw_dual_tex_tris_f = gcn_hw_draw_dual_tex_tris_f;
    d.base.hw_upload_tex           = gcn_hw_upload_tex;
    d.base.hw_upload_tex16         = gcn_hw_upload_tex16;
    d.base.tex_pitch_align         = 256u;
    d.base.hw_set_3d_state         = gcn_hw_set_3d_state;
    d.base.hw_set_alpha_func       = gcn_hw_set_alpha_func;
    d.base.hw_set_fog              = gcn_hw_set_fog;
    d.base.hw_set_stencil          = gcn_hw_set_stencil;
    d.base.hw_set_z_format         = gcn_hw_set_z_format;
    d.base.hw_set_tex_meta         = gcn_hw_set_tex_meta;
    d.base.hw_create_shader        = gcn_hw_create_shader;
    d.base.hw_bind_shader          = gcn_hw_bind_shader;
    d.base.hw_cursor_set           = gcn_hw_cursor_set;
    d.base.hw_cursor_move          = gcn_hw_cursor_move;

    if (pinfo.irq != 0u) {
        if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIrqClaim, pinfo.irq, 0, 0, 0, 152)) == 0) {
            d.irq_claimed = true;
        }
    }

    // Place CP writeback & EOP fence in VRAM tail scratch so GPU MC (VRAM aperture)
    // can write directly without requiring GART/IOMMU system-RAM page tables.
    d.wb_va = vram_va + tail_base + kWbFallbackRel;
    d.wb_mc = d.vram_mc_base + tail_base + kWbFallbackRel;
    d.ih_vram_off = tail_base + kIhRingRel;
    d.ih_va = vram_va + d.ih_vram_off;

    // Safe CP bring-up: load amdgpu/radeon CP/RLC/MEC microcode if halted, enable HW 2D/3D if fence responds
    if (gcn_ring_probe_init(ring, &d, pinfo.device, pinfo.rev)) {
        gcn_ih_init(&d);
        d.base.hw_2d_accel = true;
        d.base.hw_3d_accel = true;
        d.base.hw_warp1    = true;
        d.base.hw_dual_tex = true;
        d.base.hw_tex16    = true;
        d.base.hw_stencil  = true;
        gcn_pipe_attach(&d);
        // GPU-reachable system memory for BOs once VRAM is full, sized like gpu-srv's sys_limit
        if (const char* why = gcn_gart_init(&d, usr::query_system_ram_bytes(ring) / 2u)) {
            char msg[96]{};
            size_t p = usr::append_str(msg, 0, "[amd-gcn] no GART: ");
            p = usr::append_str(msg, p, why);
            p = usr::append_str(msg, p, "\n");
            gcn_log_cons(ring, msg, p);
        }
    }

    // Probe EDID non-destructively so /dev/fb0/edid is available even in GOP/BIOS mode
    static EdidModeInfo s_gcn_edid{};
    s_gcn_edid = EdidModeInfo{};
    if (gcn_probe_edid(&d, &s_gcn_edid)) {
        d.base.edid_data = s_gcn_edid.raw;
        d.base.edid_len  = sizeof(s_gcn_edid.raw);
    }

    // 1. Adopt active BIOS VBE / UEFI GOP 32bpp mode if already configured
    abi::FbBootInfo binfo{};
    if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kDevMap, 0,
                                           reinterpret_cast<uintptr_t>(&binfo),
                                           sizeof(binfo), 6, 111)) == 0 &&
        binfo.present && binfo.width > 0 && binfo.height > 0 && binfo.bpp == 32u) {
        d.base.width    = binfo.width;
        d.base.height   = binfo.height;
        d.base.pitch    = binfo.pitch;
        d.base.bpp      = binfo.bpp;
        d.base.fb_bytes = static_cast<size_t>(binfo.pitch) * binfo.height;
        return &d.base;
    }

    // 2. Adopt active DCE primary surface if firmware already initialized a 32bpp linear mode
    const uintptr_t off = d.crtc_off;
    const uint32_t crtc_ctrl = r32(&d, kRegCrtcControl + off);
    const uint32_t grph_en   = r32(&d, kRegGrphEnable + off);
    const uint32_t grph_ctl  = r32(&d, kRegGrphControl + off);
    if (crtc_ctrl != 0xFFFFFFFFu && (crtc_ctrl & 1u) != 0u &&
        (grph_en & 1u) != 0u && (grph_ctl & 3u) == 2u) {
        const uint32_t x0 = r32(&d, kRegGrphXStart + off) & 0x3FFFu;
        const uint32_t y0 = r32(&d, kRegGrphYStart + off) & 0x3FFFu;
        const uint32_t x1 = r32(&d, kRegGrphXEnd + off) & 0x3FFFu;
        const uint32_t y1 = r32(&d, kRegGrphYEnd + off) & 0x3FFFu;
        const uint32_t pitch_px = r32(&d, kRegGrphPitch + off) & 0x3FFFu;
        const uint32_t w = (x1 > x0) ? (x1 - x0) : 0u;
        const uint32_t h = (y1 > y0) ? (y1 - y0) : 0u;
        const size_t fbb = static_cast<size_t>(pitch_px) * 4u * h;
        if (w >= 640u && w <= 4096u && h >= 480u && h <= 2160u &&
            pitch_px >= w && fbb <= d.base.vram_bytes) {
            d.base.width    = w;
            d.base.height   = h;
            d.base.pitch    = pitch_px * 4u;
            d.base.bpp      = 32u;
            d.base.fb_bytes = fbb;
            // Point DCE scanout to offset 0 of our mapped VRAM and clear it cleanly
            gcn_clear_vram(&d, 0u, pitch_px, w, h);
            (void)gcn_hw_set_scanout(&d.base, 0u, false);
            return &d.base;
        }
    }

    // 3. Set preferred EDID VESA mode (fallback 1024x768)
    uint32_t mode_w = 1024u, mode_h = 768u;
    if (s_gcn_edid.valid) {
        edid_pick_supported_mode(s_gcn_edid, &mode_w, &mode_h);
    }
    if (!gcn_hw_set_mode(&d.base, mode_w, mode_h, 32u)) {
        if (!gcn_hw_set_mode(&d.base, 1024u, 768u, 32u)) return nullptr;
    }
    return &d.base;
}

} // namespace fb
