// AMD Radeon GCN (GFX6 SI / GFX7 CIK / GFX8 VI) 2D/3D GPU & DCE Display driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/drm.h"
#include "common/lru_cache.h"
#include "drivers/amd-gcn/gcn_internal.h"
#include "drivers/common/edid.h"
#include "drivers/common/gpu_util.h"
#include "drivers/common/pm4.h"
#include "drivers/fb_drv.h"

// Generic AMD GCN driver covering GFX6 (Southern Islands: Tahiti, Pitcairn, Verde, Oland, Hainan),
// GFX7 (Sea Islands / CIK: Bonaire, Hawaii, Kabini / HD 8400E, Kaveri, Mullins), and
// GFX8 (Volcanic Islands / VI: Topaz, Tonga, Fiji, Polaris 10/11/12, Carrizo, Stoney):
// - DCE6 / DCE8 / DCE10-11 Display / KMS (active-pipe detection, modeset, page-flip, vblank,
//   64x64 ARGB8888 HW cursor, and DC_GPIO_DDC1..4 I2C EDID probing)
// - MC_VM_FB_LOCATION VRAM base + bounded HDP coherency flush
// - Safe CP PM4 Ring Buffer probe: only engages GPU command submission if CP microcode is already
//   live and responds to a bounded EOP fence; otherwise gracefully falls back to CPU 2D + sw_rast 3D
// - Full GCN ISA Shader Encoder (SOPP, SOP1, VOP1, VOP2, VINTRP, MUBUF, MIMG, EXP) + TGSI PS compiler
// - 2D Acceleration via CP_DMA / DMA_DATA + 3D-quad blits, and full GCN 3D pipeline (CB/DB/PA/SC/SPI/SX/VGT)
//
// BAR0 = linear VRAM aperture (mapped write-combining, driver uses up to 32 MiB).
// BAR5 (CIK/VI) or BAR2 (SI) = 256 KiB MMIO register aperture.

namespace fb {
namespace gcn {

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

inline uint32_t r32(const GcnDev* d, uintptr_t reg) { return mmio_r32(d->mmio, reg); }
inline void     w32(const GcnDev* d, uintptr_t reg, uint32_t v) { mmio_w32(d->mmio, reg, v); }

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

// Dynamically compile GCN 3D Pixel Shader for current pipeline state.
// PS Inputs: V0,V1 = persp barycentric (I, J); S6 = prim_mask (USER_SGPR = 6);
// User SGPRs: S0..S1 = 64-bit VRAM descriptor table ptr (T#0@0, S#0@8, T#1@12, S#1@20),
//             S2 = alpha_ref float, S3..S5 = FogRGB floats.
// Interpolated attributes: V4..V7 = COLOR, V8..V11 = SPEC/FOG, V12..V13 = UV0, V14..V15 = UV1.
void gcn_wait_idle(FbDev* self);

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

// The traced registers: DB_RENDER_CONTROL..DB_DEPTH_SLICE (with the screen scissor), the window offset and scissor,
// the generic and viewport 0 scissors, viewport 0, DB_DEPTH_CONTROL..DB_SHADER_CONTROL, PA_SC_AA_CONFIG,
// CB_COLOR0_BASE..CB_COLOR0_FMASK_SLICE
constexpr uint32_t kTraceRanges[7][2] = {{0x28000u, 0x2805Cu}, {0x28200u, 0x2820Cu}, {0x28240u, 0x28254u}, {0x2843Cu, 0x28450u},
                                         {0x28800u, 0x2880Cu}, {0x28BE0u, 0x28BE0u}, {0x28C60u, 0x28C8Cu}};
constexpr uint32_t kTraceDraws = 12u;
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

// Modern AMDGPU firmware header (common_firmware_header + gfx_firmware_header_v1_0, little-endian)
struct AmdgpuGfxFwHdr {
    uint32_t size_bytes;
    uint32_t header_size_bytes;
    uint16_t header_version_major;
    uint16_t header_version_minor;
    uint16_t ip_version_major;
    uint16_t ip_version_minor;
    uint32_t ucode_version;
    uint32_t ucode_size_bytes;
    uint32_t ucode_array_offset_bytes;
    uint32_t crc32;
    uint32_t ucode_feature_version;
    uint32_t jt_offset;
    uint32_t jt_size;
};
static_assert(sizeof(AmdgpuGfxFwHdr) == 44, "AmdgpuGfxFwHdr must be 44 bytes");

struct GcnFwBlob {
    uint8_t*        raw = nullptr;
    const uint32_t* dwords = nullptr;
    uint32_t        count = 0;
    uint32_t        ucode_version = 0;
    bool            big_endian = false;

    void release() {
        if (raw) { usr::free(raw); raw = nullptr; }
        dwords = nullptr;
        count = 0;
        ucode_version = 0;
        big_endian = false;
    }
};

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

int32_t gcn_open_retry(abi::IoRing& ring, const char* path, uint32_t flags) {
    int32_t fd = abi::kErrAgain;
    for (uint32_t retry = 0; retry < 500u && fd == abi::kErrAgain; ++retry) {
        fd = usr::p9_open(ring, path, flags);
        if (fd == abi::kErrAgain) {
            usr::sleep_ms(ring, 1u);
        }
    }
    return fd;
}

void gcn_log_cons(abi::IoRing& ring, const char* msg, size_t len) {
    const int32_t cfd = gcn_open_retry(ring, "/dev/cons", abi::kOpenWrite);
    if (cfd < 0) return;
    int32_t r = abi::kErrAgain;
    for (uint32_t retry = 0; retry < 100u && r == abi::kErrAgain; ++retry) {
        r = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(cfd),
                                               reinterpret_cast<uintptr_t>(msg), static_cast<uint32_t>(len), 0, 156));
    }
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(cfd), 0, 0, 0, 156));
}

bool gcn_read_fw_file(abi::IoRing& ring, const char* path, uint32_t shm_id,
                      const uint8_t* shm_buf, uint8_t** out_buf, size_t* out_len) {
    *out_buf = nullptr;
    *out_len = 0;
    abi::StatInfo st{};
    int32_t sr = abi::kErrAgain;
    for (uint32_t retry = 0; retry < 500u && sr == abi::kErrAgain; ++retry) {
        abi::Sqe ssq = usr::make_sqe(abi::OpCode::kStat, 0, reinterpret_cast<uintptr_t>(path),
                                     static_cast<uint32_t>(usr::cstr_len(path)), 0, 155);
        ssq.aux[0] = reinterpret_cast<uintptr_t>(&st);
        sr = usr::ring_call(ring, ssq);
        if (sr == abi::kErrAgain) {
            usr::sleep_ms(ring, 1u);
        }
    }
    if (sr != 0 || st.kind != 1u || st.size < 64u || st.size > 1024u * 1024u) return false;
    const size_t target_bytes = static_cast<size_t>(st.size);
    auto* out = static_cast<uint8_t*>(usr::malloc(target_bytes));
    if (!out) return false;

    const int32_t fd = gcn_open_retry(ring, path, abi::kOpenRead);
    if (fd < 0) { usr::free(out); return false; }
    size_t pos = 0;
    bool ok = true;
    while (pos < target_bytes) {
        const size_t rem = target_bytes - pos;
        const size_t chunk = (shm_id != 0u && shm_buf != nullptr)
                                 ? ((rem > 32768u) ? 32768u : rem)
                                 : ((rem > 64u) ? 64u : rem);
        abi::Sqe sq{};
        if (shm_id != 0u && shm_buf != nullptr) {
            sq = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(fd), 0,
                               static_cast<uint32_t>(chunk), 0, 155);
            sq.flags  = abi::kSqeFlagShm;
            sq.aux[0] = shm_id;
            sq.offset = 0;
            sq.aux[1] = static_cast<uint64_t>(pos);
        } else {
            sq = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(fd),
                               reinterpret_cast<uintptr_t>(out + pos),
                               static_cast<uint32_t>(chunk), 0, 155);
            sq.aux[1] = static_cast<uint64_t>(pos);
        }
        int32_t r = abi::kErrAgain;
        for (uint32_t retry = 0; retry < 2000u && r == abi::kErrAgain; ++retry) {
            r = usr::ring_call(ring, sq);
            if (r == abi::kErrAgain) {
                usr::sleep_ms(ring, 1u);
            }
        }
        if (r <= 0) { ok = false; break; }
        const size_t got = (static_cast<size_t>(r) < chunk) ? static_cast<size_t>(r) : chunk;
        if (shm_id != 0u && shm_buf != nullptr) {
            for (size_t i = 0; i < got; ++i) out[pos + i] = shm_buf[i];
        }
        pos += got;
    }
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 155));
    if (!ok || pos != target_bytes) { usr::free(out); return false; }
    *out_buf = out;
    *out_len = pos;
    return true;
}

bool gcn_load_fw_blob(abi::IoRing& ring, const char* chip, const char* part,
                      uint32_t shm_id, const uint8_t* shm_buf,
                      GcnFwBlob* out, bool optional = false) {
    out->release();
    static constexpr const char* kDirs[4] = {
        "/nfs/firmware/amdgpu/",
        "/lib/firmware/amdgpu/",
        "/nfs/firmware/radeon/",
        "/lib/firmware/radeon/",
    };
    uint8_t* buf = nullptr;
    size_t len = 0;
    bool from_radeon = false;
    for (size_t di = 0; di < 4u; ++di) {
        char path[112]{};
        size_t p = 0;
        p = usr::append_str(path, p, kDirs[di]);
        p = usr::append_str(path, p, chip);
        p = usr::append_str(path, p, "_");
        p = usr::append_str(path, p, part);
        p = usr::append_str(path, p, ".bin");
        path[p] = '\0';
        if (gcn_read_fw_file(ring, path, shm_id, shm_buf, &buf, &len)) {
            from_radeon = (di >= 2u);
            break;
        }
    }
    if (!buf || len < 64u) {
        if (buf) usr::free(buf);
        if (!optional) {
            char m[128]{}; size_t mp = 0;
            mp = usr::append_str(m, mp, "[amd-gcn] fw ");
            mp = usr::append_str(m, mp, part);
            mp = usr::append_str(m, mp, " read fail shm=");
            mp = usr::append_uint(m, mp, shm_id);
            mp = usr::append_str(m, mp, " len=");
            mp = usr::append_uint(m, mp, len);
            mp = usr::append_str(m, mp, "\n");
            gcn_log_cons(ring, m, mp);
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
        gcn_log_cons(ring, m, mp);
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
    w32(d, 0x8C28u, 0x00000000u);  // SH_MEM_BASES
    w32(d, 0x8C30u, 0x00000001u);  // SH_MEM_APE1_BASE
    w32(d, 0x8C34u, 0x00000001u);  // SH_MEM_CONFIG (UNALIGNED)
    w32(d, 0x8C38u, 0x00000000u);  // SH_MEM_APE1_LIMIT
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
                           uint32_t shm_id, const uint8_t* shm_buf,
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
            if (is_p21)      smc_ok = gcn_load_fw_blob(ring, chip, "k_smc",  shm_id, shm_buf, &smc, true);
            else if (is_p31) smc_ok = gcn_load_fw_blob(ring, chip, "k2_smc", shm_id, shm_buf, &smc, true);
            if (!smc_ok)     smc_ok = gcn_load_fw_blob(ring, chip, "smc",    shm_id, shm_buf, &smc, false);
        } else {
            smc_ok = gcn_load_fw_blob(ring, chip, "smc_sk", shm_id, shm_buf, &smc, true);
            if (!smc_ok) smc_ok = gcn_load_fw_blob(ring, chip, "smc", shm_id, shm_buf, &smc, false);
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

    uint32_t shm_id = 0;
    const int32_t sid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, 32768u, 0, 154));
    const uint8_t* shm_buf = nullptr;
    if (sid > 0) {
        if (const uintptr_t shm_va = usr::shm_map(ring, static_cast<uint32_t>(sid), 32768u)) {
            shm_id  = static_cast<uint32_t>(sid);
            shm_buf = reinterpret_cast<const uint8_t*>(shm_va);
        } else {
            usr::shm_unmap(ring, static_cast<uint32_t>(sid));
        }
    }

    GcnFwBlob pfp{}, ce{}, me{}, rlc{}, mec{}, mec2{};
    const bool ok = gcn_load_fw_blob(ring, chip, "pfp", shm_id, shm_buf, &pfp) &&
                    gcn_load_fw_blob(ring, chip, "ce",  shm_id, shm_buf, &ce) &&
                    gcn_load_fw_blob(ring, chip, "me",  shm_id, shm_buf, &me);
    const bool rlc_ok = gcn_load_fw_blob(ring, chip, "rlc", shm_id, shm_buf, &rlc, true);
    const bool mec_ok = (d->gen != GcnGen::kSi) &&
                        gcn_load_fw_blob(ring, chip, "mec", shm_id, shm_buf, &mec, true);
    const bool mec2_ok = (d->gen == GcnGen::kCik) && mec_ok &&
                         gcn_load_fw_blob(ring, chip, "mec2", shm_id, shm_buf, &mec2, true);

    if (!ok) {
        if (shm_id != 0u) usr::shm_unmap(ring, shm_id);
        pfp.release(); ce.release(); me.release(); rlc.release(); mec.release(); mec2.release();
        return false;
    }

    // VI / GFX8 discrete GPUs (Tonga, Fiji, Polaris) load CP/RLC/MEC microcode via SMU7.
    if (d->gen == GcnGen::kVi) {
        const bool smu_ok = gcn_vi_smu_load_ucode(ring, d, chip, dev_id, pci_rev, shm_id, shm_buf,
                                                  pfp, ce, me, rlc, mec, rlc_ok, mec_ok);
        if (shm_id != 0u) usr::shm_unmap(ring, shm_id);
        pfp.release(); ce.release(); me.release(); rlc.release(); mec.release(); mec2.release();
        if (!smu_ok) return false;
        gcn_init_gfx_regs(d);
        return true;
    }
    if (shm_id != 0u) {
        usr::shm_unmap(ring, shm_id);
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

    if (fence_ok) {
        d->fence_wptr = d->ring_wptr;
        d->ring_ready = true;
        d->pipeline_inited = false;
        d->gs_rings_dirty = d->tess_rings_dirty = true; // a reset loses the ring registers
        gcn_invalidate_cache(d);
        return true;
    }

    // CP did not respond — re-halt if we unhalted it and fall back cleanly.
    if (loaded_ucode) w32(d, me_cntl_reg, kCpHaltMask);
    d->ring_ready = false;
    d->base.hw_warp_info = adopt_live_ring ? 4u : 5u;
    return false;
}

// "lost=<where>,grbm:..,g2:..,cp:..,sh:..,rptr:..,wptr:..,pkt:..,done:..,wait:.." of the last ring timeout
size_t gcn_lost_str(const GcnDev* d, char* buf, size_t p) {
    auto hex = [&](const char* k, uint32_t v) {
        p = usr::append_str(buf, p, k);
        for (int sh = 28; sh >= 0; sh -= 4) {
            const uint32_t nib = (v >> sh) & 0xFu;
            buf[p++] = static_cast<char>(nib < 10u ? ('0' + nib) : ('a' + nib - 10u));
        }
    };
    const auto& l = d->lost;
    p = usr::append_str(buf, p, "lost=");
    buf[p++] = l.where;
    hex(",grbm:", l.grbm), hex(",g2:", l.grbm2), hex(",cp:", l.cp_stat), hex(",sh:", l.sh);
    p = usr::append_str(buf, p, ",rptr:"), p = usr::append_uint(buf, p, l.rptr);
    p = usr::append_str(buf, p, ",wptr:"), p = usr::append_uint(buf, p, l.wptr);
    hex(",pkt:", l.pkt);
    p = usr::append_str(buf, p, ",done:"), p = usr::append_uint(buf, p, l.done);
    p = usr::append_str(buf, p, ",wait:"), p = usr::append_uint(buf, p, l.wait);
    p = usr::append_str(buf, p, ",ops:");
    for (uint32_t i = 0; i < sizeof(l.ops); ++i)
        if (const char c = l.ops[(l.nops + i) % sizeof(l.ops)]) buf[p++] = c;
    return p;
}

void gcn_ring_disable(GcnDev* d, char where) {
    auto& l = d->lost;
    l.grbm = r32(d, kRegGrbmStatus), l.grbm2 = r32(d, 0x8014u), l.cp_stat = r32(d, kRegCpStat), l.sh = r32(d, 0x9B7Cu);
    l.rptr = r32(d, kRegCpRb0Rptr) & kRingMaskDw, l.wptr = d->ring_wptr, l.where = where, l.wait = d->fence_seq;
    for (uint32_t i = 0; i < sizeof(l.ops); ++i) l.ops[i] = d->ops[i];
    for (uint32_t i = 0; i < sizeof(l.draw); ++i) l.draw[i] = d->dbg_last[i];
    for (uint32_t i = 0; i < 24u; ++i) l.tex[i] = d->dbg_tex[i];
    d->lost_fs.clear();
    for (size_t i = 0; i < d->dbg_fs.size(); ++i) (void)d->lost_fs.push(d->dbg_fs[i]);
    l.nops = d->nops;
    l.pkt = abi::le32_to_cpu(reinterpret_cast<volatile uint32_t*>(d->ring_va)[l.rptr]);
    l.done = d->wb_va ? abi::le32_to_cpu(reinterpret_cast<volatile uint32_t*>(d->wb_va)[kWbFenceIdx]) : 0u;
    if (d->ring) {
        char msg[192]{};
        const size_t p = gcn_lost_str(d, msg, 0);
        msg[p] = '\n';
        gcn_log_cons(*d->ring, msg, p + 1u);
    }
    ++d->reset_count;
    d->ring_ready = false;
    d->base.hw_2d_accel = false;
    d->base.hw_3d_accel = false;
    d->base.hw_warp1    = false;
    // The ring stays down: everything queued is lost and its fences count as reached
    auto* wb = reinterpret_cast<volatile uint32_t*>(d->wb_va);
    if (!wb) return;
    gcn_hdp_flush(d);
    const uint32_t hung = abi::le32_to_cpu(wb[kWbFenceIdx]) + 1u;
    if (d->ring_wptr != d->fence_wptr) ++d->fence_seq, d->fence_wptr = d->ring_wptr;
    wb[kWbFenceIdx] = abi::cpu_to_le32(d->fence_seq);
    wb[kWbDrawIdx] = abi::cpu_to_le32(d->draw_fence);
    d->busy.clear(), d->untracked = true;
    if (d->base.gpu_reset) d->base.gpu_reset(&d->base, {false, true, 0u, hung, d->fence_seq});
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
    if (d->lost.where && d->lost.draw[0]) {
        for (const char* c = " draw="; *c; ++c) (void)out.push(*c);
        for (const char* c = d->lost.draw; *c; ++c) (void)out.push(*c);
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
    for (uint32_t spin = 0; spin < 5000000u; ++spin) {
        if ((spin & 63u) == 0u) gcn_hdp_flush(d);
        const uint32_t rptr = abi::le32_to_cpu(wb[kWbRptrIdx]) & kRingMaskDw;
        const uint32_t free_dw = (rptr - d->ring_wptr - 1u) & kRingMaskDw;
        if (free_dw >= need) return true;
        if ((spin & 4095u) == 4095u) {
            const uint32_t mmio_rptr = r32(d, kRegCpRb0Rptr) & kRingMaskDw;
            if (((mmio_rptr - d->ring_wptr - 1u) & kRingMaskDw) >= need) return true;
        }
        asm volatile("" ::: "memory");
    }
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
    d->ring_work = work, d->fence_wptr = d->ring_wptr; // the fence itself is no work

    auto* wb = reinterpret_cast<volatile uint32_t*>(d->wb_va);
    // Low-latency poll on VRAM writeback fence (avoids 200ms+ kIrqWait stalls on lines without EOP IRQ)
    for (uint32_t spin = 0; spin < 5000000u; ++spin) {
        if ((spin & 31u) == 0u) gcn_hdp_flush(d);
        if (abi::le32_to_cpu(wb[kWbFenceIdx]) >= seq) {
            if (d->ih_enabled) gcn_ih_drain(d);
            if (!d->vb_hold) d->vb_write_off = 0u;
            d->last_desc_valid = false;
            d->tc_dirty = true;
            d->pipe_cb_dirty = false;
            d->busy.clear(), d->untracked = false, d->tracked_work = d->ring_work, ++d->idles;
            return;
        }
        asm volatile("" ::: "memory");
    }
    gcn_ring_disable(d, 'i');
}

// --- DCE6 / DCE8 / DCE10-11 Display / KMS, VBlank, HW Cursor, and I2C EDID ---
struct GcnDdcCtx {
    const GcnDev* dev;
    uintptr_t     base_reg;
};

void gcn_ddc_set_lines(void* ctx, bool sda_hi, bool scl_hi) {
    const auto* c = static_cast<const GcnDdcCtx*>(ctx);
    uint32_t en = 0u;
    if (!scl_hi) en |= kDdcClkBit;
    if (!sda_hi) en |= kDdcDataBit;
    w32(c->dev, c->base_reg + kDdcRegOffEn, en);
    (void)r32(c->dev, c->base_reg + kDdcRegOffEn);
}

bool gcn_ddc_get_sda(void* ctx) {
    const auto* c = static_cast<const GcnDdcCtx*>(ctx);
    return (r32(c->dev, c->base_reg + kDdcRegOffY) & kDdcDataBit) != 0u;
}

bool gcn_ddc_get_scl(void* ctx) {
    const auto* c = static_cast<const GcnDdcCtx*>(ctx);
    return (r32(c->dev, c->base_reg + kDdcRegOffY) & kDdcClkBit) != 0u;
}

const i2c::BitBangOps kGcnDdcOps = {gcn_ddc_set_lines, gcn_ddc_get_sda, gcn_ddc_get_scl};

bool gcn_probe_edid(const GcnDev* d, EdidModeInfo* out) {
    if (!out) return false;
    *out = EdidModeInfo{};
    const uintptr_t ddc1_mask = (d->gen == GcnGen::kVi) ? kRegDcGpioDdc1MaskDce10
                                                        : kRegDcGpioDdc1MaskDce68;
    for (uint32_t port = 0; port < kMaxDdcPorts; ++port) {
        const uintptr_t base = ddc1_mask + static_cast<uintptr_t>(port) * kDdcPortStride;
        const uint32_t saved_mask = r32(d, base);
        const uint32_t saved_en   = r32(d, base + kDdcRegOffEn);
        if (saved_mask == 0xFFFFFFFFu) continue;

        w32(d, base + kDdcRegOffA, 0u);
        w32(d, base + kDdcRegOffEn, 0u);
        w32(d, base, kDdcClkBit | kDdcDataBit);

        GcnDdcCtx ctx{d, base};
        i2c::BitBang ddc;
        edid_ddc_init(ddc, &kGcnDdcOps, &ctx, "dce DDC");
        const bool ok = edid_read(ddc.ad, out);

        // Restore DDC GPIO state so hardware DDC/AUX is untouched
        w32(d, base + kDdcRegOffEn, saved_en);
        w32(d, base, saved_mask);
        if (ok && out->valid) return true;
    }
    return false;
}

void gcn_wait_vblank(const GcnDev* d) {
    const uintptr_t off = d->crtc_off;
    const uint32_t ctrl = r32(d, kRegCrtcControl + off);
    if ((ctrl & 1u) == 0u || ctrl == 0xFFFFFFFFu) return;

    // Wait for exit of current vblank if already in it (bounded)
    for (uint32_t i = 0; i < 100000u; ++i) {
        if ((r32(d, kRegCrtcStatus + off) & 1u) == 0u) break;
        asm volatile("" ::: "memory");
    }
    // Wait for start of next vblank (bounded)
    for (uint32_t i = 0; i < 200000u; ++i) {
        if ((r32(d, kRegCrtcStatus + off) & 1u) != 0u) break;
        const uint32_t pos = r32(d, kRegCrtcStatusPosition + off) & 0xFFFFu;
        const uint32_t vb  = r32(d, kRegCrtcVBlankStartEnd + off) & 0xFFFFu;
        if (vb != 0u && pos >= vb) break;
        asm volatile("" ::: "memory");
    }
}

uintptr_t gcn_pipe_offset(const GcnDev* d, uint32_t pipe) {
    if (pipe >= kMaxDcePipes) return 0u;
    return (d->gen == GcnGen::kVi) ? kDcePipeOffsetsDce10[pipe]
                                   : kDcePipeOffsetsDce68[pipe];
}

// Legacy VGA off when the driver takes the display: its render engine redraws the text buffer into VRAM on a timer
void gcn_vga_off(GcnDev* d) {
    w32(d, kRegVgaHdpControl, r32(d, kRegVgaHdpControl) | (1u << 4));         // VGA_MEMORY_DISABLE
    w32(d, kRegVgaRenderControl, r32(d, kRegVgaRenderControl) & ~0x30000u);  // VGA_VSTATUS_CNTL
}

void gcn_detect_active_pipe(GcnDev* d) {
    d->crtc_id  = 0u;
    d->crtc_off = 0u;
    for (uint32_t pipe = 0; pipe < kMaxDcePipes; ++pipe) {
        const uintptr_t off = gcn_pipe_offset(d, pipe);
        const uint32_t crtc_ctrl = r32(d, kRegCrtcControl + off);
        const uint32_t grph_en   = r32(d, kRegGrphEnable + off);
        if (crtc_ctrl != 0xFFFFFFFFu && grph_en != 0xFFFFFFFFu &&
            (crtc_ctrl & 1u) != 0u && (grph_en & 1u) != 0u) {
            d->crtc_id  = pipe;
            d->crtc_off = off;
            return;
        }
    }
}

bool gcn_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t bpp) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (bpp != 32u) return false;

    const VesaModeTiming* m = find_vesa_mode(width, height);
    if (!m) return false;

    const uint32_t pitch_px = (width + 63u) & ~63u;
    const uint32_t pitch_bytes = pitch_px * 4u;
    const size_t fb_bytes = static_cast<size_t>(pitch_bytes) * height;
    if (fb_bytes > d->base.vram_bytes) return false;

    const uintptr_t off = d->crtc_off;

    // Clear initial framebuffer VRAM before exposing it on scanout
    gcn_clear_vram(d, 0u, pitch_px, width, height);

    // Disable legacy VGA on the active pipe & lock CRTC updates
    const uintptr_t vga_reg = (d->crtc_id < kMaxDcePipes) ? kDceVgaControlRegs[d->crtc_id]
                                                          : kRegD1VgaControl;
    w32(d, vga_reg, r32(d, vga_reg) & ~1u);
    gcn_vga_off(d);
    w32(d, kRegCrtcMasterUpdateLock + off, 1u);
    w32(d, kRegCrtcUpdateLock + off, 1u);

    // Program DCE CRTC timings
    const uint32_t h_blank_start = m->h_total - m->h_sync_start + m->w;
    const uint32_t h_blank_end   = m->h_total - m->h_sync_start;
    const uint32_t v_blank_start = m->v_total - m->v_sync_start + m->h;
    const uint32_t v_blank_end   = m->v_total - m->v_sync_start;

    w32(d, kRegCrtcHTotal + off, m->h_total - 1u);
    w32(d, kRegCrtcHBlankStartEnd + off, (h_blank_end << 16) | (h_blank_start & 0xFFFFu));
    w32(d, kRegCrtcHSyncA + off, (m->h_sync_end - m->h_sync_start) << 16);
    w32(d, kRegCrtcHSyncACntl + off, m->hsync_pos ? 0u : 1u);

    w32(d, kRegCrtcVTotal + off, m->v_total - 1u);
    w32(d, kRegCrtcVBlankStartEnd + off, (v_blank_end << 16) | (v_blank_start & 0xFFFFu));
    w32(d, kRegCrtcVSyncA + off, (m->v_sync_end - m->v_sync_start) << 16);
    w32(d, kRegCrtcVSyncACntl + off, m->vsync_pos ? 0u : 1u);
    w32(d, kRegCrtcInterlaceCntl + off, 0u);
    w32(d, kRegCrtcBlankControl + off, 0u);

    // Program DCE GRPH primary surface (32bpp ARGB8888 linear)
    const uint32_t fb_mc_lo = static_cast<uint32_t>(d->vram_mc_base & 0xFFFFFF00u);
    const uint32_t fb_mc_hi = static_cast<uint32_t>((d->vram_mc_base >> 32) & 0xFFu);
    w32(d, kRegGrphFlipControl + off, 0u);
    w32(d, kRegGrphEnable + off, 1u);
    w32(d, kRegGrphControl + off, (2u << 0) | (0u << 8)); // 32bpp ARGB8888, LINEAR_GENERAL
    w32(d, kRegGrphSwapCntl + off, 0u);
    w32(d, kRegGrphPrimaryAddrHi + off, fb_mc_hi);
    w32(d, kRegGrphPrimaryAddr + off, fb_mc_lo);
    w32(d, kRegGrphSecondaryAddrHi + off, fb_mc_hi);
    w32(d, kRegGrphSecondaryAddr + off, fb_mc_lo);
    w32(d, kRegGrphPitch + off, pitch_px);
    w32(d, kRegGrphSurfOffX + off, 0u);
    w32(d, kRegGrphSurfOffY + off, 0u);
    w32(d, kRegGrphXStart + off, 0u);
    w32(d, kRegGrphYStart + off, 0u);
    w32(d, kRegGrphXEnd + off, width);
    w32(d, kRegGrphYEnd + off, height);

    w32(d, kRegLbDataFormat + off, 0u);
    w32(d, (d->gen == GcnGen::kSi ? kRegDesktopHeightSi : kRegLbDesktopHeight) + off, height);
    w32(d, kRegSclMode + off, 0u);
    w32(d, kRegSclBypassControl + off, 0u);
    w32(d, kRegViewportStart + off, 0u);
    w32(d, kRegViewportSize + off, (width << 16) | ((height + 1u) & ~1u));
    w32(d, kRegSclUpdate + off, 0u);
    w32(d, kRegCrtcMasterUpdateMode + off, 0u);

    w32(d, kRegCrtcControl + off, 1u); // CRTC_MASTER_EN
    w32(d, kRegCrtcUpdateLock + off, 0u);
    w32(d, kRegCrtcMasterUpdateLock + off, 0u);

    // Bounded wait for GRPH update latch
    for (uint32_t i = 0; i < 50000u; ++i) {
        if ((r32(d, kRegGrphUpdate + off) & kGrphSurfaceUpdatePending) == 0u) break;
        asm volatile("" ::: "memory");
    }

    d->base.width    = width;
    d->base.height   = height;
    d->base.pitch    = pitch_bytes;
    d->base.bpp      = 32u;
    d->base.fb_bytes = fb_bytes;
    return true;
}

bool gcn_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (vram_off >= d->base.vram_bytes) return false;
    if (d->dbg_novsync) vsync = false;
    if (vsync && d->ring_ready && !d->dbg_cpu_flip && (r32(d, kRegCrtcControl + d->crtc_off) & 1u) &&
        gcn_ring_wait_space(d, 48u)) {
        // In the ring: the frame drawn and flushed (EOP fence), the address written, then the CP holds later work
        // until the flip is taken at vblank; the caller does not wait
        const uint64_t surf_mc = d->vram_mc_base + vram_off, wb = d->wb_mc + kWbFlipIdx * 4u;
        const uint32_t seq = ++d->flip_seq;
        const uintptr_t o = d->crtc_off;
        auto emit = [d](uint32_t dw) { gcn_ring_emit(d, dw); };
        auto wreg = [&](uintptr_t reg, uint32_t v) {
            emit(pm4_type3(kPm4WriteData, 4u));
            emit(1u << 20); // DST_SEL register, WR_CONFIRM
            emit(static_cast<uint32_t>(reg >> 2));
            emit(0u);
            emit(v);
        };
        w32(d, kRegGrphFlipControl + o, 0u);
        gcn_emit_cache_sync(d, kCoherAll);
        pm4_event_write_eop(emit, kEventCacheFlushAndInvTs, kEventIdxEop, wb, 1u, 0u, seq, 0u, 0u);
        pm4_wait_reg_mem(emit, 3u | 1u << 4, static_cast<uint32_t>(wb), static_cast<uint32_t>(wb >> 32), seq,
                         0xFFFFFFFFu);
        wreg(kRegGrphPrimaryAddrHi + o, static_cast<uint32_t>(surf_mc >> 32) & 0xFFu);
        wreg(kRegGrphSecondaryAddrHi + o, static_cast<uint32_t>(surf_mc >> 32) & 0xFFu);
        wreg(kRegGrphSecondaryAddr + o, static_cast<uint32_t>(surf_mc) & 0xFFFFFF00u);
        wreg(kRegGrphPrimaryAddr + o, static_cast<uint32_t>(surf_mc) & 0xFFFFFF00u);
        pm4_wait_reg_mem(emit, 3u, static_cast<uint32_t>((kRegGrphUpdate + o) >> 2), 0u, 0u, kGrphSurfaceUpdatePending);
        gcn_ring_commit(d);
        ++d->cp_flips;
        return true;
    }

    if (d->ring_ready) gcn_wait_idle(self);
    gcn_hdp_flush(d);
    const uintptr_t off = d->crtc_off;
    const uint64_t surf_mc = d->vram_mc_base + vram_off;
    const uint32_t surf_lo = static_cast<uint32_t>(surf_mc & 0xFFFFFF00u);
    const uint32_t surf_hi = static_cast<uint32_t>((surf_mc >> 32) & 0xFFu);

    w32(d, kRegGrphFlipControl + off, vsync ? 0u : 1u);
    w32(d, kRegGrphUpdate + off, 1u << 16); // LOCK
    w32(d, kRegGrphPrimaryAddrHi + off, surf_hi);
    w32(d, kRegGrphPrimaryAddr + off, surf_lo);
    w32(d, kRegGrphSecondaryAddrHi + off, surf_hi);
    w32(d, kRegGrphSecondaryAddr + off, surf_lo);
    w32(d, kRegGrphUpdate + off, 0u); // UNLOCK

    if (vsync) {
        // GRPH_SURFACE_UPDATE_PENDING clears once the address is taken at vblank
        for (uint32_t i = 0; i < 200000u; ++i) {
            if ((r32(d, kRegGrphUpdate + off) & kGrphSurfaceUpdatePending) == 0u) break;
            asm volatile("" ::: "memory");
        }
    }
    return true;
}

bool gcn_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (d->cursor_va == 0) return false;
    auto* dst = reinterpret_cast<volatile uint32_t*>(d->cursor_va);
    if (argb64x64) {
        for (uint32_t i = 0; i < 64u * 64u; ++i) dst[i] = abi::cpu_to_le32(argb64x64[i]);
    } else {
        for (uint32_t i = 0; i < 64u * 64u; ++i) dst[i] = 0u;
    }
    gcn_hdp_flush(d);

    d->cur_hot_x = hot_x & 63u;
    d->cur_hot_y = hot_y & 63u;

    const uintptr_t off = d->crtc_off;
    const uint64_t cur_mc = d->vram_mc_base + d->cursor_vram_off;
    w32(d, kRegCurUpdate + off, 1u << 16);
    if (d->gen != GcnGen::kSi) {
        w32(d, kRegAlphaControl + off, r32(d, kRegAlphaControl + off) | 1u); // CURSOR_ALPHA_BLND_ENA
    }
    w32(d, kRegCurSurfaceAddrHi + off, static_cast<uint32_t>((cur_mc >> 32) & 0xFFu));
    w32(d, kRegCurSurfaceAddr + off, static_cast<uint32_t>(cur_mc & 0xFFFFFF00u));
    w32(d, kRegCurSize + off, (63u << 16) | 63u);
    w32(d, kRegCurHotSpot + off, (d->cur_hot_x << 16) | d->cur_hot_y);
    w32(d, kRegCurControl + off, (d->cur_visible ? 1u : 0u) | (2u << 8)); // 24bpp + premult alpha
    w32(d, kRegCurUpdate + off, 0u);
    return true;
}

bool gcn_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    d->cur_x = x;
    d->cur_y = y;
    d->cur_visible = visible;

    const uintptr_t off = d->crtc_off;
    int32_t px = x - static_cast<int32_t>(d->cur_hot_x);
    int32_t py = y - static_cast<int32_t>(d->cur_hot_y);
    uint32_t xorig = 0u, yorig = 0u;
    if (px < 0) {
        xorig = (-px > 63) ? 63u : static_cast<uint32_t>(-px);
        px = 0;
    }
    if (py < 0) {
        yorig = (-py > 63) ? 63u : static_cast<uint32_t>(-py);
        py = 0;
    }
    w32(d, kRegCurUpdate + off, 1u << 16);
    w32(d, kRegCurPosition + off, ((static_cast<uint32_t>(px) & 0xFFFFu) << 16) |
                                   (static_cast<uint32_t>(py) & 0xFFFFu));
    w32(d, kRegCurHotSpot + off, (xorig << 16) | yorig);
    w32(d, kRegCurSize + off, (63u << 16) | 63u);
    w32(d, kRegCurControl + off, (visible ? 1u : 0u) | (2u << 8));
    w32(d, kRegCurUpdate + off, 0u);
    return true;
}

// --- Dynamic Vertex Buffer Pool Allocator ---
void gcn_reserve_vb(GcnDev* d, uint32_t bytes) {
    const uint32_t aligned = (bytes + 255u) & ~255u;
    if (d->vb_write_off + aligned > d->vb_pool_bytes) {
        gcn_wait_idle(&d->base);
        d->vb_write_off = 0u;
    }
}

uint64_t gcn_alloc_vb(GcnDev* d, uint32_t bytes, volatile uint32_t** out_cpu) {
    const uint32_t aligned = (bytes + 63u) & ~63u;
    if (d->vb_write_off + aligned > d->vb_pool_bytes) {
        gcn_wait_idle(&d->base);
        d->vb_write_off = 0u;
    }
    const uint32_t off = d->vb_write_off;
    d->vb_write_off += aligned;
    *out_cpu = reinterpret_cast<volatile uint32_t*>(d->vb_va + off);
    return d->vram_mc_base + d->vb_vram_off + off;
}

// --- 3D Pipeline State Helpers ---
uint32_t gcn_map_cmp(uint32_t f) {
    switch (f) {
        case 0u: return kGcnCmpNever;
        case 1u: return kGcnCmpLess;
        case 2u: return kGcnCmpEqual;
        case 3u: return kGcnCmpLEqual;
        case 4u: return kGcnCmpGreater;
        case 5u: return kGcnCmpNotEqual;
        case 6u: return kGcnCmpGEqual;
        default: return kGcnCmpAlways;
    }
}

uint32_t gcn_map_stencil_op(uint32_t op) {
    switch (op) {
        case 1u: return kGcnStencilZero;
        case 2u: return kGcnStencilReplace;
        case 3u: return kGcnStencilIncrClamp;
        case 4u: return kGcnStencilDecrClamp;
        case 5u: return kGcnStencilInvert;
        case 6u: return kGcnStencilIncrWrap;
        case 7u: return kGcnStencilDecrWrap;
        default: return kGcnStencilKeep;
    }
}

uint32_t gcn_map_tex_fmt(uint8_t fmt) {
    switch (fmt) {
        case 1u: return kGcnImgFmt5_6_5;
        case 2u: return kGcnImgFmt4_4_4_4;
        case 3u: return kGcnImgFmt1_5_5_5;
        default: return kGcnImgFmt8_8_8_8;
    }
}

void gcn_emit_static_init(GcnDev* d) {
    if (d->pipeline_inited) return;
    gcn_init_base_shaders(d);
    if (!gcn_ring_wait_space(d, 400u)) return;
    gcn_emit_cache_sync(d, kCoherShIcActionEna | kCoherShKcActionEna |
                           kCoherTcActionEna | kCoherTcl1ActionEna);

    auto emit = [d](uint32_t dw) { gcn_ring_emit(d, dw); };
    // Set CONTEXT_CONTROL (disable shadow load/save) and initialize all 3D context regs explicitly
    emit(pm4_type3(0x28u, 2u)); // PACKET3_CONTEXT_CONTROL
    emit(0x80000000u);
    emit(0x80000000u);
    // Screen-space direct (CLIP_DISABLE | DX_CLIP_SPACE_DEF=bit 19, VTX_XY/Z_FMT; W0 is already 1/W)
    pm4_set_context_reg(emit, kCtxPaClClipCntl, (1u << 16) | (1u << 19));
    pm4_set_context_reg(emit, kCtxPaSuScModeCntl, 0u);
    pm4_set_context_reg(emit, kCtxPaClVteCntl, (1u << 8) | (1u << 9));
    // PIX_CENTER=1 (0.5), ROUND_MODE=2 (ROUND_TO_EVEN), QUANT_MODE=5 (1/256 subpixel precision)
    pm4_set_context_reg(emit, kCtxPaSuVtxCntl, (1u << 0) | (2u << 1) | (5u << 3));
    pm4_set_context_reg(emit, kCtxPaScWindowOffset, 0u);
    pm4_set_context_reg(emit, kCtxPaScVportZmin0, f2u(0.0f));
    pm4_set_context_reg(emit, kCtxPaScVportZmax0, f2u(1.0f));
    pm4_set_context_reg(emit, kCtxPaClVportXscale0, f2u(512.0f));
    pm4_set_context_reg(emit, kCtxPaClVportXoffset0, f2u(512.0f));
    pm4_set_context_reg(emit, kCtxPaClVportYscale0, f2u(384.0f));
    pm4_set_context_reg(emit, kCtxPaClVportYoffset0, f2u(384.0f));
    pm4_set_context_reg(emit, kCtxPaClVportZscale0, f2u(1.0f));
    pm4_set_context_reg(emit, kCtxPaClVportZoffset0, f2u(0.0f));
    pm4_set_context_reg(emit, kCtxVgtMaxVtxIndx, 0xFFFFFFFFu);
    pm4_set_context_reg(emit, kCtxVgtMinVtxIndx, 0u);
    pm4_set_context_reg(emit, kCtxVgtIndxOffset, 0u);

    // Enable all CUs + max wave limit for VS & PS on CIK/VI (default CU_EN=0 / WAVE_LIMIT=0 hangs!)
    if (d->gen != GcnGen::kSi) {
        pm4_set_sh_reg(emit, kShSpiPgmRsrc3Vs, 0x003FFFFFu);
        pm4_set_sh_reg(emit, kShSpiPgmRsrc3Ps, 0x003FFFFFu);
    }
    // Essential PA / SC / DB / VGT defaults
    pm4_set_context_reg(emit, kCtxVgtShaderStagesEn, 0u);
    pm4_set_context_reg(emit, kCtxVgtPrimitiveIdEn, 0u);
    pm4_set_context_reg(emit, 0x28A40u, 0u);     // VGT_GS_MODE
    pm4_set_context_reg(emit, 0x28A94u, 0u);     // VGT_MULTI_PRIM_IB_RESET_EN
    pm4_set_context_reg(emit, 0x28AA0u, 0u);     // VGT_INSTANCE_STEP_RATE_0
    pm4_set_context_reg(emit, 0x28AA4u, 0u);     // VGT_INSTANCE_STEP_RATE_1
    if (d->gen == GcnGen::kCik) {
        pm4_set_uconfig_reg(emit, 0x30960u, 0x7Fu); // CIK IA_MULTI_VGT_PARAM (PRIMGROUP_SIZE=127)
    } else {
        pm4_set_context_reg(emit, 0x28AA8u, 0x7Fu); // SI/VI IA_MULTI_VGT_PARAM (PRIMGROUP_SIZE=127)
    }
    pm4_set_context_reg(emit, 0x28A6Cu, 0u);         // VGT_GS_OUT_PRIM_TYPE
    pm4_set_context_reg(emit, 0x28C40u, 0u);         // PA_SC_SHADER_CONTROL
    for (uint32_t i = 1u; i < 8u; ++i) {
        pm4_set_context_reg(emit, 0x28C70u + i * 0x3Cu, 0u); // CB_COLOR1..7_INFO = INVALID
    }
    pm4_set_context_reg(emit, 0x28AB4u, 0u);     // VGT_REUSE_OFF
    pm4_set_context_reg(emit, 0x28AB8u, 0u);     // VGT_VTX_CNT_EN
    pm4_set_context_reg(emit, 0x28B94u, 0u); // VGT_STRMOUT_CONFIG
    pm4_set_context_reg(emit, 0x28B98u, 0u); // VGT_STRMOUT_BUFFER_CONFIG
    pm4_set_context_reg(emit, 0x28BE8u, f2u(1.0f)); // PA_CL_GB_VERT_CLIP_ADJ
    pm4_set_context_reg(emit, 0x28BECu, f2u(1.0f)); // PA_CL_GB_VERT_DISC_ADJ
    pm4_set_context_reg(emit, 0x28BF0u, f2u(1.0f)); // PA_CL_GB_HORZ_CLIP_ADJ
    pm4_set_context_reg(emit, 0x28BF4u, f2u(1.0f)); // PA_CL_GB_HORZ_DISC_ADJ
    pm4_set_context_reg(emit, 0x286D4u, 0u); // SPI_INTERP_CONTROL_0
    pm4_set_context_reg(emit, 0x286E8u, 0u); // SPI_TMPRING_SIZE
    uint32_t raster_cfg0 = 0u, raster_cfg1 = 0u;
    gcn_raster_config(d, &raster_cfg0, &raster_cfg1);
    pm4_set_context_reg(emit, 0x28350u, raster_cfg0); // PA_SC_RASTER_CONFIG
    pm4_set_context_reg(emit, 0x28354u, raster_cfg1); // PA_SC_RASTER_CONFIG_1
    pm4_set_context_reg(emit, kCtxVgtVertexReuseBlockCntl, 14u);
    pm4_set_context_reg(emit, kCtxVgtOutDeallocCntl, 16u);
    pm4_set_context_reg(emit, kCtxDbRenderControl, 0u);
    pm4_set_context_reg(emit, kCtxDbCountControl, d->gen == GcnGen::kSi ? 1u : 0u); // no sample counting
    pm4_set_context_reg(emit, kCtxDbRenderOverride, (2u << 0) | (2u << 2) | (2u << 4)); // FORCE_HIZ/HIS_DISABLE
    pm4_set_context_reg(emit, 0x28010u, 0u); // DB_RENDER_OVERRIDE2
    pm4_set_context_reg(emit, 0x28020u, f2u(0.0f)); // DB_DEPTH_BOUNDS_MIN
    pm4_set_context_reg(emit, 0x28024u, f2u(1.0f)); // DB_DEPTH_BOUNDS_MAX
    pm4_set_context_reg(emit, 0x28ABCu, 0u); // DB_HTILE_SURFACE
    pm4_set_context_reg(emit, 0x28AC0u, 0u); // DB_PRELOAD_CONTROL
    pm4_set_context_reg(emit, 0x28AC8u, 0u); // DB_SRESULTS_COMPARE_STATE0
    pm4_set_context_reg(emit, 0x28ACCu, 0u); // DB_SRESULTS_COMPARE_STATE1
    pm4_set_context_reg(emit, kCtxDbEqaa, kGcnDbEqaa);
    pm4_set_context_reg(emit, kCtxDbShaderControl, (1u << 4) | (1u << 12)); // EARLY_Z_THEN_LATE_Z | DEPTH_BEFORE_SHADER
    pm4_set_context_reg(emit, kCtxPaClVsOutCntl, 0u);
    pm4_set_context_reg(emit, 0x28820u, 0u); // PA_CL_NANINF_CNTL
    pm4_set_context_reg(emit, 0x28A00u, 0x04000400u); // PA_SU_POINT_SIZE (128x128 px)
    pm4_set_context_reg(emit, 0x28A04u, 0xFFFF0000u); // PA_SU_POINT_MINMAX
    pm4_set_context_reg(emit, kCtxPaSuLineCntl, 0x00000008u);    // 1 pixel wide lines
    pm4_set_context_reg(emit, kCtxPaScLineStipple, 0u);
    pm4_set_context_reg(emit, 0x28B78u, 0u); // PA_SU_POLY_OFFSET_DB_FMT_CNTL
    pm4_set_context_reg(emit, 0x28BD4u, 0u); // PA_SC_CENTROID_PRIORITY_0
    pm4_set_context_reg(emit, 0x28BD8u, 0u); // PA_SC_CENTROID_PRIORITY_1
    pm4_set_context_reg(emit, 0x28BDCu, 0u); // PA_SC_LINE_CNTL
    for (uint32_t i = 0; i < 16u; ++i) {
        pm4_set_context_reg(emit, 0x28BF8u + i * 4u, 0u); // PA_SC_AA_SAMPLE_LOCS_PIXEL_*
    }
    for (uint32_t i = 0; i < 4u; ++i) {
        pm4_set_context_reg(emit, 0x28210u + i * 8u, 0u);          // PA_SC_CLIPRECT_i_TL
        pm4_set_context_reg(emit, 0x28214u + i * 8u, 0x3FFF3FFFu); // PA_SC_CLIPRECT_i_BR
    }
    pm4_set_context_reg(emit, 0x28C7Cu, 0u); // CB_COLOR0_CMASK
    pm4_set_context_reg(emit, 0x28C80u, 0u); // CB_COLOR0_CMASK_SLICE
    pm4_set_context_reg(emit, 0x28C84u, 0u); // CB_COLOR0_FMASK
    pm4_set_context_reg(emit, 0x28C88u, 0u); // CB_COLOR0_FMASK_SLICE
    pm4_set_context_reg(emit, kCtxPaSuHwScreenOffset, 0u);
    pm4_set_context_reg(emit, kCtxPaScCliprectRule, 0xFFFFu);
    pm4_set_context_reg(emit, kCtxPaScEdgerule, 0xAAAAAAAAu);
    pm4_set_context_reg(emit, kCtxPaScModeCntl0, 0u);
    const uint32_t mode1 = gcn_sc_mode_cntl1(gcn_tile_pipes(d), true, false);
    pm4_set_context_reg(emit, kCtxPaScModeCntl1, mode1);
    pm4_set_context_reg(emit, kCtxPaScAaConfig, 0u);
    pm4_set_context_reg(emit, kCtxPaScAaMaskX0Y0X1Y0, 0xFFFFFFFFu);
    pm4_set_context_reg(emit, kCtxPaScAaMaskX0Y1X1Y1, 0xFFFFFFFFu);
    pm4_set_context_reg(emit, 0x28B70u, 0u); // DB_ALPHA_TO_MASK
    d->msaa = GcnMsaaRegs{};
    d->msaa.mode1 = mode1;

    // SPI VS -> PS wiring (4 params: COLOR=0, SPEC=1, UV0=2, UV1=3)
    pm4_set_context_reg(emit, kCtxSpiVsOutConfig, (3u << 1)); // VS_EXPORT_COUNT = 3 (4 params)
    for (uint32_t i = 0; i < 4u; ++i) {
        pm4_set_context_reg(emit, kCtxSpiPsInputCntl0 + i * 4u, i & 0xFFu);
    }
    pm4_set_context_reg(emit, kCtxSpiPsInputEna, (1u << 1));   // PERSP_CENTER_ENA
    pm4_set_context_reg(emit, kCtxSpiPsInputAddr, (1u << 1));  // PERSP_CENTER_ENA
    pm4_set_context_reg(emit, kCtxSpiPsInControl, 4u);         // NUM_INTERP = 4
    pm4_set_context_reg(emit, kCtxSpiBarycCntl, 0u);
    pm4_set_context_reg(emit, kCtxSpiShaderPosFormat, 4u);     // POS0 = SPI_SHADER_4COMP (4)
    pm4_set_context_reg(emit, kCtxSpiShaderZFormat, 0u);
    pm4_set_context_reg(emit, kCtxSpiShaderColFormat, 4u);     // COL0 = SPI_SHADER_FP16_ABGR (4)

    d->pipeline_inited = true;
}

void gcn_emit_cb_surface(GcnDev* d, uint32_t dst_vram_off, uint32_t pitch_px, uint32_t height_px) {
    auto emit = [d](uint32_t dw) { gcn_ring_emit(d, dw); };
    const uint64_t cb_mc = d->vram_mc_base + dst_vram_off;
    const uint32_t pitch_tile = ((pitch_px + 7u) >> 3);
    const uint32_t slice_tile = pitch_tile * ((height_px + 7u) >> 3);
    const uint32_t cb_pitch = (pitch_tile > 0u ? pitch_tile - 1u : 0u) & 0x7FFu;
    const uint32_t cb_slice = (slice_tile > 0u ? slice_tile - 1u : 0u) & 0x3FFFFFu;
    // CB_COLOR0_INFO: FORMAT=8_8_8_8(10<<2), NUMBER_TYPE=UNORM(0<<8),
    //                 COMP_SWAP=SWAP_ALT(1<<11 for BGRA), BLEND_CLAMP(1<<15)
    // Uses CB_COLOR0_ATTRIB.TILE_MODE_INDEX=8 (ARRAY_LINEAR_ALIGNED).
    const uint32_t cb_info = (kGcnCbFmt8_8_8_8 << 2) | (1u << 11) | (1u << 15);

    pm4_set_context_reg(emit, kCtxCbColor0Base, static_cast<uint32_t>(cb_mc >> 8));
    pm4_set_context_reg(emit, kCtxCbColor0Pitch, cb_pitch);
    pm4_set_context_reg(emit, kCtxCbColor0Slice, cb_slice);
    pm4_set_context_reg(emit, kCtxCbColor0View, 0u);
    pm4_set_context_reg(emit, kCtxCbColor0Info, cb_info);
    pm4_set_context_reg(emit, kCtxCbColor0Attrib, 8u); // TILE_MODE_INDEX=8 (LINEAR_ALIGNED)
}

void gcn_emit_vb_user_data(GcnDev* d, uint64_t vb_mc, uint32_t vb_bytes, uint32_t stride) {
    auto emit = [d](uint32_t dw) { gcn_ring_emit(d, dw); };
    uint32_t vdesc[8]{};
    // S0..S3: float4 V# for POS / UV0 / UV1 (DST_SEL = X=4, Y=5, Z=6, W=7)
    vdesc[0] = static_cast<uint32_t>(vb_mc & 0xFFFFFFFFu);
    vdesc[1] = static_cast<uint32_t>((vb_mc >> 32) & 0xFFFFu) | ((stride & 0x3FFFu) << 16);
    vdesc[2] = vb_bytes;
    vdesc[3] = (4u << 0) | (5u << 3) | (6u << 6) | (7u << 9) |
               (kGcnBufNumFloat << 12) | (kGcnBufFmt32_32_32_32 << 15);
    // S4..S7: 8_8_8_8_UNORM BGRA->RGBA V# for COLOR / SPEC (X=R=6, Y=G=5, Z=B=4, W=A=7)
    vdesc[4] = vdesc[0];
    vdesc[5] = vdesc[1];
    vdesc[6] = vdesc[2];
    vdesc[7] = (6u << 0) | (5u << 3) | (4u << 6) | (7u << 9) |
               (0u << 12) | (10u << 15); // NUM_FORMAT=UNORM(0), DATA_FORMAT=8_8_8_8(10)
    pm4_set_sh_reg_seq(emit, kShSpiUserDataVs0, vdesc, 8u);
}

bool gcn_fill_tex_desc(GcnDev* d, uint32_t unit, uint32_t tex_vram_off,
                       uint32_t tex_w, uint32_t tex_h, bool linear,
                       bool clamp_u, bool clamp_v, bool mirror_u, bool mirror_v, bool mipmap,
                       volatile uint32_t* dst12) {
    const uint8_t fmt = d->tex_fmt[unit & 1u];
    const uint32_t img_fmt = gcn_map_tex_fmt(fmt);
    uint64_t tex_mc = d->vram_mc_base + tex_vram_off;
    uint32_t pitch_px = tex_w;
    bool repacked = false;

    // CIK linear 2D texture fetch requires 256-byte row pitch alignment (64 px at 32bpp, 128 px at 16bpp)
    // and 256-byte base address alignment (tdesc[0] = tex_mc >> 8).
    // With tex_pitch_align == 256, gpu-srv allocates and uploads VRAM textures directly at 256-byte row pitch,
    // so zero CPU VRAM readback or per-draw repacking is needed.
    const uint32_t bpp_bytes = (fmt != 0u) ? 2u : 4u;
    const uint32_t align_px = 256u / bpp_bytes;
    if ((tex_w & (align_px - 1u)) != 0u) {
        pitch_px = (tex_w + align_px - 1u) & ~(align_px - 1u);
    }

    // LINEAR_GENERAL (tile mode 9) on GCN/CIK does not support hardware mipmap chains
    // laid out at arbitrary 32-byte-aligned mip_off offsets; sample base level 0 cleanly.
    const uint32_t max_mip = 0u;
    (void)mipmap;

    // 8-dword GCN Image Resource Descriptor (T#) using TILE_MODE_INDEX=9 (LINEAR_GENERAL)
    uint32_t tdesc[8]{};
    tdesc[0] = static_cast<uint32_t>(tex_mc >> 8);
    tdesc[1] = static_cast<uint32_t>((tex_mc >> 40) & 0xFFu) |
               ((img_fmt & 0x3Fu) << 20) | ((kGcnImgNumUnorm & 0xFu) << 26);
    tdesc[2] = ((tex_w - 1u) & 0x3FFFu) | (((tex_h - 1u) & 0x3FFFu) << 14);
    const uint32_t sw = (fmt == 1u)
                            ? ((6u << 0) | (5u << 3) | (4u << 6) | (1u << 9))  // RGB565: Z=R, Y=G, X=B, W=1.0
                            : ((6u << 0) | (5u << 3) | (4u << 6) | (7u << 9)); // ARGB8888/4444/1555: Z=R, Y=G, X=B, W=A
    tdesc[3] = sw | (max_mip << 16) | (9u << 20) | (9u << 28); // TILING_INDEX=9 (LINEAR_GENERAL), TYPE=2D(9)
    tdesc[4] = ((pitch_px > 0u ? (pitch_px - 1u) : 0u) & 0x3FFFu) << 13; // PITCH[26:13], DEPTH[12:0]=0
    tdesc[5] = 0u;
    tdesc[6] = 0u;
    tdesc[7] = 0u;

    auto clamp_mode = [](bool clamp, bool mirror) -> uint32_t {
        if (clamp) return 2u;  // SQ_TEX_CLAMP_LAST_TEXEL
        if (mirror) return 1u; // SQ_TEX_MIRROR
        return 0u;             // SQ_TEX_WRAP
    };
    const uint32_t filt = linear ? 1u : 0u;
    const uint32_t mip_f = (max_mip > 0u) ? (linear ? 2u : 1u) : 0u;
    uint32_t sdesc[4]{};
    sdesc[0] = (clamp_mode(clamp_u, mirror_u) << 0) |
               (clamp_mode(clamp_v, mirror_v) << 3);
    sdesc[1] = (max_mip << 12);
    sdesc[2] = (filt << 20) | (filt << 22) | (mip_f << 24);
    sdesc[3] = 0u;

    for (uint32_t i = 0; i < 8u; ++i) dst12[i] = abi::cpu_to_le32(tdesc[i]);
    for (uint32_t i = 0; i < 4u; ++i) dst12[8u + i] = abi::cpu_to_le32(sdesc[i]);
    return repacked;
}

void gcn_emit_shader_pgm(GcnDev* d, uint32_t lo_reg, uint64_t pgm_mc,
                         uint32_t rsrc1, uint32_t rsrc2) {
    auto emit = [d](uint32_t dw) { gcn_ring_emit(d, dw); };
    uint32_t vals[4] = {
        static_cast<uint32_t>(pgm_mc >> 8),
        static_cast<uint32_t>(pgm_mc >> 40),
        rsrc1,
        rsrc2,
    };
    pm4_set_sh_reg_seq(emit, lo_reg, vals, 4u);
}

void gcn_emit_draw(GcnDev* d, uint32_t prim_type, uint32_t vtx_count) {
    auto emit = [d](uint32_t dw) { gcn_ring_emit(d, dw); };
    if (d->last_prim_type != prim_type) {
        gcn_emit_prim_type(d, prim_type);
        emit(pm4_type3(kPm4NumInstances, 1u));
        emit(1u);
        d->last_prim_type = prim_type;
    }
    emit(pm4_type3(kPm4DrawIndexAuto, 2u));
    emit(vtx_count);
    emit(2u); // VGT_DRAW_INITIATOR: DI_SRC_SEL_AUTO_INDEX
}

void gcn_emit_3d_state(GcnDev* d, uint32_t dst_vram_off, uint32_t pitch_px,
                       uint32_t z_vram_off, bool z_write, uint32_t tex_count,
                       uint32_t tex0_off, uint32_t tex0_w, uint32_t tex0_h,
                       uint32_t tex1_off, uint32_t tex1_w, uint32_t tex1_h,
                       uint32_t tex1_flags, uint64_t vb_mc, uint32_t vb_bytes, uint32_t stride) {
    if (d->pipe_active) {
        gcn_pipe_flush_rt(d);
        d->pipeline_inited = false;
        d->pipe_active = false;
    }
    gcn_emit_static_init(d);
    auto emit = [d](uint32_t dw) { gcn_ring_emit(d, dw); };

    const uint32_t st = d->state_flags;
    const uint32_t fb_h = (d->base.height > 0u) ? d->base.height : 768u;

    bool is_dyn_ps = true;
    uint32_t ps_pool_off = kShPsDynBase;
    if (d->bound_fs_id != 0u) {
        for (size_t i = 0; i < kMaxGcnShaders; ++i) {
            if (d->shader_valid[i] && d->shader_ids[i] == d->bound_fs_id) {
                ps_pool_off = kShPsTgsiBase + static_cast<uint32_t>(i) * kShPsTgsiStride;
                is_dyn_ps = false;
                break;
            }
        }
    }
    if (is_dyn_ps) {
        bool uploaded = false;
        ps_pool_off = gcn_compile_dyn_ps(d, tex_count, tex1_flags, &uploaded);
        if (uploaded) {
            gcn_emit_cache_sync(d, kCoherShIcActionEna | kCoherShKcActionEna |
                                   kCoherTcActionEna | kCoherTcl1ActionEna);
        }
    } else if (d->state_dirty) {
        gcn_emit_cache_sync(d, kCoherShIcActionEna | kCoherShKcActionEna |
                               kCoherTcActionEna | kCoherTcl1ActionEna);
    }

    if (d->state_dirty || d->last_dst_off != dst_vram_off || d->last_pitch != pitch_px) {
        if (d->last_dst_off != 0xFFFFFFFFu && d->last_dst_off != dst_vram_off) {
            gcn_emit_cache_sync(d, kCoherCbActionEna | kCoherCb0DestBaseEna);
        }
        gcn_emit_cb_surface(d, dst_vram_off, pitch_px, fb_h);
        d->last_dst_off = dst_vram_off;
        d->last_pitch = pitch_px;
    }

    const bool z_en = (z_vram_off != 0xFFFFFFFFu && z_vram_off < d->base.vram_bytes) &&
                      ((st & abi::k3dStateDepthTest) != 0u);
    const bool z_wr = (z_vram_off != 0xFFFFFFFFu && z_vram_off < d->base.vram_bytes) &&
                      (z_write || ((st & abi::k3dStateDepthWrite) != 0u));
    const bool st_en = (z_vram_off != 0xFFFFFFFFu && z_vram_off < d->base.vram_bytes) &&
                       d->z24s8 && ((st & abi::k3dStateStencilTest) != 0u);
    bool has_z = (z_en || z_wr || st_en);
    if (d->state_dirty || d->last_z_off != (has_z ? z_vram_off : 0xFFFFFFFFu)) {
        uint32_t z_h = fb_h;
        if (has_z && d->last_z_clear_off == z_vram_off && d->last_z_clear_h > 0u && d->last_z_clear_h < z_h) {
            z_h = d->last_z_clear_h;
        }
        // The depth BO's layout (pipe_zs_size); the depth pitch is taken to match the colour pitch, as before
        GcnZsLayout l;
        const gpu::pipe::PipeFmt zf = d->z24s8 ? gpu::pipe::PipeFmt::kZ24UnormS8Uint : gpu::pipe::PipeFmt::kZ16Unorm;
        const bool z_fits = has_z && gcn_zs_layout(zf, pitch_px, z_h, pitch_px * (d->z24s8 ? 4u : 2u), l) &&
                            static_cast<uint64_t>(z_vram_off) + l.total <= d->base.vram_bytes;
        const uint32_t pitch_tile = l.pitch_px >> 3, height_tile = l.height_px >> 3;
        const uint32_t slice_tile = pitch_tile * height_tile;
        if (z_fits) {
            gcn_zs_seen(d, z_vram_off, zf, pitch_px, z_h, pitch_px * (d->z24s8 ? 4u : 2u));
            const uint64_t db_mc = d->vram_mc_base + z_vram_off;
            const uint64_t st_mc = db_mc + l.s_off;
            pm4_set_context_reg(emit, 0x2803Cu, gcn_db_depth_info(d)); // DB_DEPTH_INFO
            pm4_set_context_reg(emit, kCtxDbZInfo, l.db_fmt | (kGcnDbTileModeIndex << 20));
            pm4_set_context_reg(emit, kCtxDbStencilInfo, l.stencil ? 1u | (kGcnDbTileModeIndex << 20) : 0u);
            pm4_set_context_reg(emit, kCtxDbZReadBase, static_cast<uint32_t>(db_mc >> 8));
            pm4_set_context_reg(emit, kCtxDbZWriteBase, static_cast<uint32_t>(db_mc >> 8));
            pm4_set_context_reg(emit, kCtxDbStencilReadBase, static_cast<uint32_t>(st_mc >> 8));
            pm4_set_context_reg(emit, kCtxDbStencilWriteBase, static_cast<uint32_t>(st_mc >> 8));
            pm4_set_context_reg(emit, kCtxDbDepthSize,
                                ((pitch_tile > 0u ? pitch_tile - 1u : 0u) & 0x7FFu) |
                                (((height_tile > 0u ? height_tile - 1u : 0u) & 0x7FFu) << 11));
            pm4_set_context_reg(emit, kCtxDbDepthSlice, (slice_tile > 0u ? slice_tile - 1u : 0u) & 0x3FFFFFu);
            pm4_set_context_reg(emit, kCtxDbDepthView, 0u);
        } else {
            has_z = false;
            pm4_set_context_reg(emit, kCtxDbZInfo, 0u);
            pm4_set_context_reg(emit, kCtxDbStencilInfo, 0u);
        }
        d->last_z_off = has_z ? z_vram_off : 0xFFFFFFFFu;
        d->state_dirty = true;
    }

    if (d->state_dirty) {
        const uint32_t col_mask = (st & abi::k3dStateNoColorWrite) ? 0u : 0xFu;
        pm4_set_context_reg(emit, kCtxCbTargetMask, col_mask);
        pm4_set_context_reg(emit, kCtxCbShaderMask, 0xFu);

        const bool blend_en = (st & abi::k3dStateBlend) != 0u;
        uint32_t src_b = kGcnBlendSrcAlpha, dst_b = kGcnBlendOneMinusSrcA;
        if (st & abi::k3dStateBlendAdd)         { src_b = kGcnBlendOne; dst_b = kGcnBlendOne; }
        else if (st & abi::k3dStateBlendMul2x)  { src_b = kGcnBlendDstColor; dst_b = kGcnBlendSrcColor; }
        else if (st & abi::k3dStateBlendMul)    { src_b = kGcnBlendDstColor; dst_b = kGcnBlendZero; }
        else if (st & abi::k3dStateBlendSrcCol) { src_b = kGcnBlendOneMinusDstCol; dst_b = kGcnBlendOneMinusSrcCol; }
        else if (st & abi::k3dStateBlendDstA)   { src_b = kGcnBlendDstAlpha; dst_b = kGcnBlendOneMinusDstA; }

        const uint32_t blend_reg = (src_b << 0) | (0u << 5) | (dst_b << 8) |
                                   (src_b << 16) | (0u << 21) | (dst_b << 24) |
                                   (blend_en ? ((1u << 30) | (1u << 31)) : 0u);
        pm4_set_context_reg(emit, kCtxCbBlend0Control, blend_reg);
        pm4_set_context_reg(emit, kCtxCbColorControl, (0xCCu << 16) | (1u << 4)); // CB_NORMAL

        const bool z_en = has_z && ((st & abi::k3dStateDepthTest) != 0u);
        const bool z_wr = has_z && (z_write || ((st & abi::k3dStateDepthWrite) != 0u));
        uint32_t z_func = kGcnCmpLess;
        if (st & abi::k3dStateDepthAlways)    z_func = kGcnCmpAlways;
        else if (st & abi::k3dStateDepthLeq)  z_func = kGcnCmpLEqual;
        else if (st & abi::k3dStateDepthGeq)  z_func = kGcnCmpGEqual;
        else if (st & abi::k3dStateDepthGt)   z_func = kGcnCmpGreater;
        else if (st & abi::k3dStateDepthEq)   z_func = kGcnCmpEqual;
        else if (st & abi::k3dStateDepthNeq)  z_func = kGcnCmpNotEqual;

        const uint32_t db_cntl = (st_en ? (1u << 0) : 0u) |
                                 (z_en ? (1u << 1) : 0u) |
                                 (z_wr ? (1u << 2) : 0u) |
                                 ((z_func & 7u) << 4) |
                                 ((gcn_map_cmp(d->stencil_func) & 7u) << 8);
        pm4_set_context_reg(emit, kCtxDbDepthControl, db_cntl);
        const uint32_t st_ops = (gcn_map_stencil_op(d->stencil_sfail) << 0) |
                                (gcn_map_stencil_op(d->stencil_zpass) << 4) |
                                (gcn_map_stencil_op(d->stencil_zfail) << 8);
        pm4_set_context_reg(emit, kCtxDbStencilControl, st_ops);
        const uint32_t st_ref = static_cast<uint32_t>(d->stencil_ref) |
                                (static_cast<uint32_t>(d->stencil_mask) << 8) |
                                (static_cast<uint32_t>(d->stencil_writemask) << 16);
        pm4_set_context_reg(emit, kCtxDbStencilRefMask, st_ref);
        pm4_set_context_reg(emit, kCtxDbStencilRefMaskBf, st_ref);

        uint32_t sx0 = 0u, sy0 = 0u, sx1 = pitch_px, sy1 = fb_h;
        if ((st & abi::k3dStateScissor) != 0u && d->sc_w > 0u && d->sc_h > 0u) {
            sx0 = d->sc_x;
            sy0 = d->sc_y;
            sx1 = d->sc_x + d->sc_w;
            sy1 = d->sc_y + d->sc_h;
        }
        const uint32_t tl = (sx0 & 0x7FFFu) | ((sy0 & 0x7FFFu) << 16);
        const uint32_t br = (sx1 & 0x7FFFu) | ((sy1 & 0x7FFFu) << 16);
        pm4_set_context_reg(emit, kCtxPaScScreenScissorTl, tl);
        pm4_set_context_reg(emit, kCtxPaScScreenScissorBr, br);
        pm4_set_context_reg(emit, kCtxPaScWindowScissorTl, tl | (1u << 31));
        pm4_set_context_reg(emit, kCtxPaScWindowScissorBr, br);
        pm4_set_context_reg(emit, kCtxPaScGenericScissorTl, tl | (1u << 31));
        pm4_set_context_reg(emit, kCtxPaScGenericScissorBr, br);
        pm4_set_context_reg(emit, kCtxPaScVportScissor0Tl, tl | (1u << 31));
        pm4_set_context_reg(emit, kCtxPaScVportScissor0Br, br);
        const bool alpha_en = (st & abi::k3dStateAlphaTest) != 0u;
        pm4_set_context_reg(emit, kCtxDbShaderControl,
                            (1u << 4) | (alpha_en ? (1u << 6) : 0u)); // EARLY_Z_THEN_LATE_Z | KILL_ENABLE
        d->state_dirty = false;
    }

    // Build or reuse VRAM texture descriptor table (T#0, S#0, T#1, S#1) when texturing is active
    uint64_t desc_mc = 0u;
    if (tex_count >= 1u) {
        constexpr uint32_t kTexDescStateMask =
            abi::k3dStateTexFilterLin | abi::k3dStateTexClampU | abi::k3dStateTexClampV |
            abi::k3dStateTexMirrorU | abi::k3dStateTexMirrorV | abi::k3dStateTexMipmap;
        const uint32_t st_tex = st & kTexDescStateMask;
        const bool desc_hit = d->last_desc_valid && !d->tc_dirty &&
                              d->last_desc_tex_count == tex_count &&
                              d->last_desc_t0_off == tex0_off &&
                              d->last_desc_t0_w == tex0_w && d->last_desc_t0_h == tex0_h &&
                              d->last_desc_fmt0 == d->tex_fmt[0] &&
                              d->last_desc_st == st_tex &&
                              (tex_count < 2u ||
                               (d->last_desc_t1_off == tex1_off &&
                                d->last_desc_t1_w == tex1_w && d->last_desc_t1_h == tex1_h &&
                                d->last_desc_fmt1 == d->tex_fmt[1] &&
                                d->last_desc_t1_flags == tex1_flags));
        if (desc_hit) {
            desc_mc = d->last_desc_mc;
        } else {
            volatile uint32_t* dtab = nullptr;
            desc_mc = gcn_alloc_vb(d, 24u * 4u, &dtab);
            const bool lin = (st & abi::k3dStateTexFilterLin) != 0u;
            bool repacked = gcn_fill_tex_desc(d, 0u, tex0_off, tex0_w, tex0_h, lin,
                                              (st & abi::k3dStateTexClampU) != 0u,
                                              (st & abi::k3dStateTexClampV) != 0u,
                                              (st & abi::k3dStateTexMirrorU) != 0u,
                                              (st & abi::k3dStateTexMirrorV) != 0u,
                                              (st & abi::k3dStateTexMipmap) != 0u,
                                              dtab);
            if (tex_count >= 2u) {
                const bool lin1 = (tex1_flags & abi::kDualTex1FilterLin) != 0u;
                if (gcn_fill_tex_desc(d, 1u, tex1_off, tex1_w, tex1_h, lin1,
                                      (tex1_flags & abi::kDualTex1ClampU) != 0u,
                                      (tex1_flags & abi::kDualTex1ClampV) != 0u,
                                      false, false, false,
                                      dtab + 12u)) {
                    repacked = true;
                }
            }
            if (repacked || d->tc_dirty) {
                gcn_emit_cache_sync(d, kCoherTcActionEna | kCoherTcl1ActionEna);
                d->tc_dirty = false;
            }
            d->last_desc_tex_count = tex_count;
            d->last_desc_t0_off    = tex0_off;
            d->last_desc_t0_w      = tex0_w;
            d->last_desc_t0_h      = tex0_h;
            d->last_desc_fmt0      = d->tex_fmt[0];
            d->last_desc_t1_off    = tex1_off;
            d->last_desc_t1_w      = tex1_w;
            d->last_desc_t1_h      = tex1_h;
            d->last_desc_fmt1      = d->tex_fmt[1];
            d->last_desc_t1_flags  = tex1_flags;
            d->last_desc_st        = st_tex;
            d->last_desc_mc        = desc_mc;
            d->last_desc_valid     = true;
            d->last_tex0_off       = tex0_off;
            if (tex_count >= 2u) d->last_tex1_off = tex1_off;
        }
    }
    d->last_tex_count = tex_count;

    // PS User SGPRs: S0..S1 = desc_mc, S2 = alpha_ref, S3..S5 = FogRGB
    const float inv255 = 1.0f / 255.0f;
    uint32_t ps_sgprs[6] = {
        static_cast<uint32_t>(desc_mc & 0xFFFFFFFFu),
        static_cast<uint32_t>(desc_mc >> 32),
        f2u(static_cast<float>(d->alpha_ref) * inv255),
        f2u(static_cast<float>((d->fog_rgb >> 16) & 0xFFu) * inv255),
        f2u(static_cast<float>((d->fog_rgb >> 8)  & 0xFFu) * inv255),
        f2u(static_cast<float>( d->fog_rgb        & 0xFFu) * inv255),
    };
    bool ps_sgprs_diff = !d->last_ps_sgprs_valid;
    for (uint32_t i = 0; !ps_sgprs_diff && i < 6u; ++i) {
        if (d->last_ps_sgprs[i] != ps_sgprs[i]) ps_sgprs_diff = true;
    }
    if (ps_sgprs_diff) {
        pm4_set_sh_reg_seq(emit, kShSpiUserDataPs0, ps_sgprs, 6u);
        for (uint32_t i = 0; i < 6u; ++i) d->last_ps_sgprs[i] = ps_sgprs[i];
        d->last_ps_sgprs_valid = true;
    }

    // Bind VS & PS programs (only when changed) + VB user data
    const uint32_t vs_off = (tex_count >= 2u) ? kShVsTex2 : (tex_count == 1u ? kShVsTex1 : kShVsGouraud);
    const uint32_t ps_vgprs = is_dyn_ps ? 7u : 15u; // 32 VGPRs for dyn PS, 64 for TGSI PS
    if (d->last_vs_off != vs_off) {
        gcn_emit_shader_pgm(d, kShSpiPgmLoVs, d->vram_mc_base + d->shader_vram_off + vs_off,
                            (7u << 0) | (1u << 6) | (0xC0u << 12), (8u << 1)); // 32 VGPRs, 16 SGPRs, 8 user SGPRs
        d->last_vs_off = vs_off;
    }
    if (d->last_ps_bound_off != ps_pool_off || d->last_ps_vgprs != ps_vgprs) {
        gcn_emit_shader_pgm(d, kShSpiPgmLoPs, d->vram_mc_base + d->shader_vram_off + ps_pool_off,
                            (ps_vgprs << 0) | (2u << 6) | (0xC0u << 12), (6u << 1)); // 24 SGPRs, 6 user SGPRs
        d->last_ps_bound_off = ps_pool_off;
        d->last_ps_vgprs = ps_vgprs;
    }
    gcn_emit_vb_user_data(d, vb_mc, vb_bytes, stride);
}

// --- Hardware 2D Acceleration (CP_DMA / DMA_DATA when CP is live) ---
bool gcn_emit_dma_copy(GcnDev* d, uint64_t dst_mc, uint64_t src_mc, uint32_t bytes) {
    if (!d->ring_ready || bytes == 0u) return false;
    constexpr uint32_t kMaxDmaChunk = 0x1FFFFCu; // 4-byte aligned max <= 21-bit byte count (0x1FFFFF)
    auto emit = [d](uint32_t dw) { gcn_ring_emit(d, dw); };
    uint32_t off = 0u;
    while (off < bytes) {
        const uint32_t chunk = (bytes - off > kMaxDmaChunk) ? kMaxDmaChunk : (bytes - off);
        const uint64_t s = src_mc + off;
        const uint64_t t = dst_mc + off;
        if (!gcn_ring_wait_space(d, 12u)) return false;
        if (d->gen == GcnGen::kSi) {
            // SI PACKET3_CP_DMA (5 payload dwords)
            emit(pm4_type3(kPm4CpDma, 5u));
            emit(static_cast<uint32_t>(s & 0xFFFFFFFFu));
            emit(static_cast<uint32_t>((s >> 32) & 0xFFu) | (1u << 31)); // CP_SYNC
            emit(static_cast<uint32_t>(t & 0xFFFFFFFFu));
            emit(static_cast<uint32_t>((t >> 32) & 0xFFu));
            emit(chunk);
        } else {
            // CIK / VI PACKET3_DMA_DATA (6 payload dwords)
            emit(pm4_type3(kPm4DmaData, 6u));
            emit((0u << 29) | (0u << 20) | (1u << 31)); // SRC=ADDR, DST=ADDR, CP_SYNC
            emit(static_cast<uint32_t>(s & 0xFFFFFFFFu));
            emit(static_cast<uint32_t>(s >> 32));
            emit(static_cast<uint32_t>(t & 0xFFFFFFFFu));
            emit(static_cast<uint32_t>(t >> 32));
            emit(chunk);
        }
        off += chunk;
        if (off < bytes) gcn_ring_commit(d);
    }
    return true;
}

bool gcn_emit_dma_fill(GcnDev* d, uint64_t dst_mc, uint32_t data32, uint32_t bytes) {
    if (!d->ring_ready || bytes == 0u) return false;
    constexpr uint32_t kMaxDmaChunk = 0x1FFFFCu; // 4-byte aligned max <= 21-bit byte count (0x1FFFFF)
    auto emit = [d](uint32_t dw) { gcn_ring_emit(d, dw); };
    uint32_t off = 0u;
    while (off < bytes) {
        const uint32_t chunk = (bytes - off > kMaxDmaChunk) ? kMaxDmaChunk : (bytes - off);
        const uint64_t t = dst_mc + off;
        if (!gcn_ring_wait_space(d, 12u)) return false;
        if (d->gen == GcnGen::kSi) {
            emit(pm4_type3(kPm4CpDma, 5u));
            emit(data32);
            emit((2u << 29) | (1u << 31)); // SRC_SEL=DATA(2), CP_SYNC
            emit(static_cast<uint32_t>(t & 0xFFFFFFFFu));
            emit(static_cast<uint32_t>((t >> 32) & 0xFFu));
            emit(chunk);
        } else {
            emit(pm4_type3(kPm4DmaData, 6u));
            emit((2u << 29) | (0u << 20) | (1u << 31)); // SRC=DATA(2), DST=ADDR(0), CP_SYNC
            emit(data32);
            emit(0u);
            emit(static_cast<uint32_t>(t & 0xFFFFFFFFu));
            emit(static_cast<uint32_t>(t >> 32));
            emit(chunk);
        }
        off += chunk;
        if (off < bytes) gcn_ring_commit(d);
    }
    return true;
}

bool fill_rect_2d(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                      uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (!d->ring_ready || w == 0u || h == 0u || pitch_px == 0u) return false;
    if (dst_vram_off >= d->base.vram_bytes) return false;
    gcn_pipe_flush_rt(d);

    const uint32_t px = rgb & 0x00FFFFFFu;
    if (x == 0u && w == pitch_px) {
        const uint64_t dst_mc = d->vram_mc_base + dst_vram_off + static_cast<uint64_t>(y) * pitch_px * 4u;
        const uint64_t total64 = static_cast<uint64_t>(w) * h * 4u;
        if (total64 <= d->base.vram_bytes - dst_vram_off && total64 <= 0xFFFFFFFFu) {
            if (!gcn_emit_dma_fill(d, dst_mc, px, static_cast<uint32_t>(total64))) return false;
            gcn_emit_cache_sync(d, kCoherCbActionEna | kCoherCb0DestBaseEna);
            return true;
        }
    }
    for (uint32_t row = 0; row < h; ++row) {
        const uint64_t dst_mc = d->vram_mc_base + dst_vram_off +
                                (static_cast<uint64_t>(y + row) * pitch_px + x) * 4u;
        if (!gcn_emit_dma_fill(d, dst_mc, px, w * 4u)) return false;
        if ((row & 63u) == 63u) gcn_ring_commit(d);
    }
    gcn_emit_cache_sync(d, kCoherCbActionEna | kCoherCb0DestBaseEna);
    return true;
}

bool blit_2d_do(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px,
                    uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    gcn_op(d, 'b');
    if (!d->ring_ready || w == 0u || h == 0u || pitch_px == 0u) return false;
    if (dst_vram_off >= d->base.vram_bytes || src_vram_off >= d->base.vram_bytes) return false;
    gcn_pipe_flush_rt(d);
    if (d->blit_draw && gcn_blit_2d_draw(d, dst_vram_off, src_vram_off, pitch_px, dx, dy, sx, sy, w, h)) return true;

    const bool reverse = (dst_vram_off == src_vram_off && dy > sy);
    // Same-scanline right-shift overlap cannot be done safely with forward CP DMA
    if (dst_vram_off == src_vram_off && dy == sy && dx > sx && dx < sx + w) {
        return false;
    }
    if (!reverse && dx == 0u && sx == 0u && w == pitch_px) {
        const uint64_t total64 = static_cast<uint64_t>(w) * h * 4u;
        const uint64_t dst_off = static_cast<uint64_t>(dst_vram_off) + static_cast<uint64_t>(dy) * pitch_px * 4u;
        const uint64_t src_off = static_cast<uint64_t>(src_vram_off) + static_cast<uint64_t>(sy) * pitch_px * 4u;
        if (total64 <= 0xFFFFFFFFu &&
            dst_off + total64 <= d->base.vram_bytes &&
            src_off + total64 <= d->base.vram_bytes) {
            if (!gcn_emit_dma_copy(d, d->vram_mc_base + dst_off, d->vram_mc_base + src_off,
                                   static_cast<uint32_t>(total64))) return false;
            gcn_emit_cache_sync(d, kCoherCbActionEna | kCoherCb0DestBaseEna);
            return true;
        }
    }
    for (uint32_t i = 0; i < h; ++i) {
        const uint32_t row = reverse ? (h - 1u - i) : i;
        const uint64_t dst_mc = d->vram_mc_base + dst_vram_off +
                                (static_cast<uint64_t>(dy + row) * pitch_px + dx) * 4u;
        const uint64_t src_mc = d->vram_mc_base + src_vram_off +
                                (static_cast<uint64_t>(sy + row) * pitch_px + sx) * 4u;
        if (!gcn_emit_dma_copy(d, dst_mc, src_mc, w * 4u)) return false;
        if ((i & 63u) == 63u) gcn_ring_commit(d);
    }
    gcn_emit_cache_sync(d, kCoherCbActionEna | kCoherCb0DestBaseEna);
    return true;
}

// The copy as a tracked operation: CPU writes to its source wait for its fence, to its destination for idle
bool blit_2d(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px,
                    uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    const bool clean = gcn_track_clean(d);
    if (!blit_2d_do(self, dst_vram_off, src_vram_off, pitch_px, dx, dy, sx, sy, w, h)) return false;
    const uint64_t pb = uint64_t{pitch_px} * 4u;
    auto rows = [&](uint32_t off, uint32_t x, uint32_t y) { return uint64_t{off} + y * pb + uint64_t{x} * 4u; };
    const bool ok = gcn_ring_wait_space(d, 6u) && gcn_track_fence(d) && clean &&
                    gcn_track_add(d, rows(src_vram_off, sx, sy), rows(src_vram_off, sx + w, sy + h - 1u), false) &&
                    gcn_track_add(d, rows(dst_vram_off, dx, dy), rows(dst_vram_off, dx + w, dy + h - 1u), true);
    gcn_track_done(d, ok);
    return true;
}

bool gcn_hw_fill_rect(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                      uint32_t rgb) {
    gcn_op(reinterpret_cast<GcnDev*>(self), 'f');
    const bool ok = fill_rect_2d(self, dst_vram_off, pitch_px, x, y, w, h, rgb);
    const uint32_t v[7] = {dst_vram_off, pitch_px, x, y, w, h, rgb};
    gcn_trace_op(reinterpret_cast<GcnDev*>(self), "fill", v, 7u, ok);
    return ok;
}

bool gcn_hw_blit_2d(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px, uint32_t dx, uint32_t dy,
                    uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    const bool ok = blit_2d(self, dst_vram_off, src_vram_off, pitch_px, dx, dy, sx, sy, w, h);
    const uint32_t v[9] = {dst_vram_off, src_vram_off, pitch_px, dx, dy, sx, sy, w, h};
    gcn_trace_op(reinterpret_cast<GcnDev*>(self), "blit2d", v, 9u, ok);
    return ok;
}

bool mono_1bpp(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
               uint32_t fg_rgb, uint32_t bg_rgb, const uint8_t* bits, size_t bits_len) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (!d->ring_ready || !bits || w == 0u || h == 0u || pitch_px == 0u) return false;
    if (dst_vram_off >= d->base.vram_bytes || d->mono_va == 0) return false;
    const size_t row_bytes = (w + 7u) / 8u;
    if (bits_len < row_bytes * h) return false;
    if (static_cast<size_t>(w) * h * 4u > kMonoScratchBytes) return false;
    gcn_pipe_flush_rt(d);

    const uint32_t fg = abi::cpu_to_le32(fg_rgb & 0x00FFFFFFu);
    const uint32_t bg = abi::cpu_to_le32(bg_rgb & 0x00FFFFFFu);
    auto* scratch = reinterpret_cast<volatile uint32_t*>(d->mono_va);
    for (uint32_t row = 0; row < h; ++row) {
        const uint8_t* src_row = bits + row * row_bytes;
        volatile uint32_t* dst_row = scratch + row * w;
        for (uint32_t col = 0; col < w; ++col) {
            const bool set = ((src_row[col >> 3] >> (7u - (col & 7u))) & 1u) != 0u;
            dst_row[col] = set ? fg : bg;
        }
    }
    gcn_hdp_flush(d);

    for (uint32_t row = 0; row < h; ++row) {
        const uint64_t dst_mc = d->vram_mc_base + dst_vram_off +
                                (static_cast<uint64_t>(y + row) * pitch_px + x) * 4u;
        const uint64_t src_mc = d->vram_mc_base + d->mono_vram_off + static_cast<uint64_t>(row) * w * 4u;
        if (!gcn_emit_dma_copy(d, dst_mc, src_mc, w * 4u)) return false;
        if ((row & 63u) == 63u) gcn_ring_commit(d);
    }
    gcn_emit_cache_sync(d, kCoherCbActionEna | kCoherCb0DestBaseEna);
    gcn_ring_commit(d);
    return true;
}

bool gcn_hw_blit_mono1bpp(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px, uint32_t x, uint32_t y, uint32_t w,
                          uint32_t h, uint32_t fg_rgb, uint32_t bg_rgb, const uint8_t* bits, size_t bits_len) {
    const bool ok = mono_1bpp(self, dst_vram_off, pitch_px, x, y, w, h, fg_rgb, bg_rgb, bits, bits_len);
    const uint32_t v[8] = {dst_vram_off, pitch_px, x, y, w, h, fg_rgb, bg_rgb};
    gcn_trace_op(reinterpret_cast<GcnDev*>(self), "mono", v, 8u, ok);
    return ok;
}

bool gcn_hw_clear_z16(FbDev* self, uint32_t z_vram_off, uint32_t pitch_px,
                      uint32_t w, uint32_t h, uint16_t z16) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (!d->ring_ready || w == 0u || h == 0u || pitch_px == 0u || z_vram_off >= d->base.vram_bytes) return false;
    gcn_pipe_flush_rt(d);
    if (d->last_z_clear_off != z_vram_off || d->last_z_clear_h != h) {
        d->last_z_off = 0xFFFFFFFFu;
    }
    d->last_z_clear_off = z_vram_off;
    d->last_z_clear_h   = h;
    // The whole Z plane of the BO's layout (pipe_zs_size): a constant fill does not depend on the tiling
    GcnZsLayout l;
    if (!gcn_zs_layout(gpu::pipe::PipeFmt::kZ16Unorm, w, h, pitch_px * 2u, l) || l.z_bytes > 0xFFFFFFFFu ||
        static_cast<uint64_t>(z_vram_off) + l.z_bytes > d->base.vram_bytes)
        return false;
    const uint32_t zpair = static_cast<uint32_t>(z16) | (static_cast<uint32_t>(z16) << 16);
    if (!gcn_emit_dma_fill(d, d->vram_mc_base + z_vram_off, zpair, static_cast<uint32_t>(l.z_bytes))) return false;
    gcn_emit_cache_sync(d, kCoherDbActionEna | kCoherDbDestBaseEna);
    return true;
}

bool gcn_hw_clear_z24s8(FbDev* self, uint32_t z_vram_off, uint32_t pitch_px,
                        uint32_t w, uint32_t h, uint32_t z24_s8, uint32_t clear_mask) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (!d->ring_ready || w == 0u || h == 0u || pitch_px == 0u || z_vram_off >= d->base.vram_bytes) return false;
    gcn_pipe_flush_rt(d);
    GcnZsLayout l;
    if (!gcn_zs_layout(gpu::pipe::PipeFmt::kZ24UnormS8Uint, w, h, pitch_px * 4u, l) || l.total > 0xFFFFFFFFu ||
        static_cast<uint64_t>(z_vram_off) + l.total > d->base.vram_bytes)
        return false;
    if (d->last_z_clear_off != z_vram_off || d->last_z_clear_h != h) {
        d->last_z_off = 0xFFFFFFFFu;
    }
    d->last_z_clear_off = z_vram_off;
    d->last_z_clear_h   = h;
    // Z_24 words hold the depth in bits 0-23; the stencil plane follows the Z plane
    if ((clear_mask & 1u) &&
        !gcn_emit_dma_fill(d, d->vram_mc_base + z_vram_off, z24_s8 & 0xFFFFFFu, static_cast<uint32_t>(l.z_bytes)))
        return false;
    if ((clear_mask & 2u) && !gcn_emit_dma_fill(d, d->vram_mc_base + z_vram_off + l.s_off, (z24_s8 >> 24) * 0x01010101u,
                                                 static_cast<uint32_t>(l.s_bytes)))
        return false;
    gcn_emit_cache_sync(d, kCoherDbActionEna | kCoherDbDestBaseEna);
    return true;
}

// --- 3D Pipeline State & Draw Hooks ---
void gcn_hw_set_3d_state(FbDev* self, uint32_t state_flags,
                         uint32_t sx, uint32_t sy, uint32_t sw, uint32_t sh) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (d->state_flags == state_flags && d->sc_x == sx && d->sc_y == sy && d->sc_w == sw && d->sc_h == sh) {
        return;
    }
    d->state_flags = state_flags;
    d->sc_x = sx; d->sc_y = sy; d->sc_w = sw; d->sc_h = sh;
    d->state_dirty = true;
}

void gcn_hw_set_alpha_func(FbDev* self, uint32_t func, uint8_t ref8) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (d->alpha_func == func && d->alpha_ref == ref8) return;
    d->alpha_func = func;
    d->alpha_ref = ref8;
    d->state_dirty = true;
}

void gcn_hw_set_fog(FbDev* self, bool enabled, uint32_t rgb) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (d->fog_enabled == enabled && d->fog_rgb == rgb) return;
    d->fog_enabled = enabled;
    d->fog_rgb = rgb;
    d->state_dirty = true;
}

void gcn_hw_set_stencil(FbDev* self, uint32_t func, uint8_t ref, uint8_t mask, uint8_t writemask,
                        uint32_t sfail, uint32_t zfail, uint32_t zpass) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (d->stencil_func == func && d->stencil_ref == ref && d->stencil_mask == mask &&
        d->stencil_writemask == writemask && d->stencil_sfail == sfail &&
        d->stencil_zfail == zfail && d->stencil_zpass == zpass) return;
    d->stencil_func = func;
    d->stencil_ref = ref;
    d->stencil_mask = mask;
    d->stencil_writemask = writemask;
    d->stencil_sfail = sfail;
    d->stencil_zfail = zfail;
    d->stencil_zpass = zpass;
    d->state_dirty = true;
}

void gcn_hw_set_z_format(FbDev* self, bool z24s8) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (d->z24s8 == z24s8) return;
    d->z24s8 = z24s8;
    d->state_dirty = true;
}

void gcn_hw_set_tex_meta(FbDev* self, uint32_t unit, uint8_t fmt,
                         uint8_t mip_levels, const uint32_t* mip_off) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    const uint32_t u = unit & 1u;
    if (d->tex_fmt[u] != fmt) d->last_desc_valid = false;
    d->tex_fmt[u] = fmt;
    d->tex_mips[u] = !mip_off || !mip_levels ? 1u : mip_levels < 5u ? mip_levels : 5u;
    for (uint32_t i = 0; i < 4u; ++i) d->tex_mip_off[u][i] = i + 1u < d->tex_mips[u] ? mip_off[i] : 0u;
}

inline void gcn_copy_vb_dwords(volatile uint32_t* dst, const uint32_t* src, uint32_t total_dw) {
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__ && __SIZEOF_POINTER__ == 8
    auto* d64 = reinterpret_cast<volatile uint64_t*>(dst);
    const auto* s64 = reinterpret_cast<const uint64_t*>(src);
    const uint32_t pairs = total_dw >> 1;
    for (uint32_t i = 0; i < pairs; ++i) d64[i] = s64[i];
    if (total_dw & 1u) dst[total_dw - 1u] = src[total_dw - 1u];
#else
    for (uint32_t i = 0; i < total_dw; ++i) dst[i] = abi::cpu_to_le32(src[i]);
#endif
}

bool gcn_hw_draw_gouraud_tri(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                             uint32_t z_vram_off, bool z_write,
                             int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0,
                             int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1,
                             int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (!d->ring_ready || pitch_px == 0u || dst_vram_off >= d->base.vram_bytes) return false;
    if (z_vram_off != 0xFFFFFFFFu && z_vram_off >= d->base.vram_bytes) return false;

    gcn_reserve_vb(d, 3u * 24u + 1024u);
    volatile uint32_t* vb = nullptr;
    const uint64_t vb_mc = gcn_alloc_vb(d, 3u * 24u, &vb);
    const int32_t xs[3] = {x0, x1, x2};
    const int32_t ys[3] = {y0, y1, y2};
    const int32_t zs[3] = {z0, z1, z2};
    const uint32_t cs[3] = {rgb0, rgb1, rgb2};
    for (uint32_t i = 0; i < 3u; ++i) {
        vb[i * 6u + 0u] = abi::cpu_to_le32(f2u(static_cast<float>(xs[i])));
        vb[i * 6u + 1u] = abi::cpu_to_le32(f2u(static_cast<float>(ys[i])));
        vb[i * 6u + 2u] = abi::cpu_to_le32(f2u(static_cast<float>(zs[i]) / 65535.0f));
        vb[i * 6u + 3u] = abi::cpu_to_le32(f2u(1.0f));
        vb[i * 6u + 4u] = abi::cpu_to_le32(cs[i]);
        vb[i * 6u + 5u] = 0u;
    }

    if (!gcn_ring_wait_space(d, 256u)) return false;
    gcn_emit_3d_state(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                      0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, vb_mc, 3u * 24u, 24u);
    gcn_emit_draw(d, kVgtPrimTriList, 3u);
    return true;
}

bool gcn_hw_draw_tex_tri(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                         uint32_t z_vram_off, bool z_write,
                         uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                         int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0, int32_t u0, int32_t v0, int32_t q0,
                         int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1, int32_t u1, int32_t v1, int32_t q1,
                         int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2, int32_t u2, int32_t v2, int32_t q2) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (!d->ring_ready || pitch_px == 0u || tex_w == 0u || tex_h == 0u) return false;
    if (dst_vram_off >= d->base.vram_bytes || tex_vram_off >= d->base.vram_bytes) return false;
    if (z_vram_off != 0xFFFFFFFFu && z_vram_off >= d->base.vram_bytes) return false;

    const float inv_uv = 1.0f / 65536.0f;
    gcn_reserve_vb(d, 3u * 32u + 132096u);
    volatile uint32_t* vb = nullptr;
    const uint64_t vb_mc = gcn_alloc_vb(d, 3u * 32u, &vb);
    const int32_t xs[3] = {x0, x1, x2}, ys[3] = {y0, y1, y2}, zs[3] = {z0, z1, z2};
    const int32_t us[3] = {u0, u1, u2}, vs[3] = {v0, v1, v2}, qs[3] = {q0, q1, q2};
    const uint32_t cs[3] = {rgb0, rgb1, rgb2};
    for (uint32_t i = 0; i < 3u; ++i) {
        vb[i * 8u + 0u] = abi::cpu_to_le32(f2u(static_cast<float>(xs[i])));
        vb[i * 8u + 1u] = abi::cpu_to_le32(f2u(static_cast<float>(ys[i])));
        vb[i * 8u + 2u] = abi::cpu_to_le32(f2u(static_cast<float>(zs[i]) / 65535.0f));
        vb[i * 8u + 3u] = abi::cpu_to_le32(f2u((qs[i] != 0) ? (static_cast<float>(qs[i]) * inv_uv) : 1.0f));
        vb[i * 8u + 4u] = abi::cpu_to_le32(cs[i]);
        vb[i * 8u + 5u] = 0u;
        vb[i * 8u + 6u] = abi::cpu_to_le32(f2u(static_cast<float>(us[i]) * inv_uv));
        vb[i * 8u + 7u] = abi::cpu_to_le32(f2u(static_cast<float>(vs[i]) * inv_uv));
    }

    if (!gcn_ring_wait_space(d, 256u)) return false;
    gcn_emit_3d_state(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                      1u, tex_vram_off, tex_w, tex_h, 0u, 0u, 0u, 0u, vb_mc, 3u * 32u, 32u);
    gcn_emit_draw(d, kVgtPrimTriList, 3u);
    return true;
}

bool gcn_hw_draw_tex_tris(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                          uint32_t z_vram_off, bool z_write,
                          uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                          const abi::GpuTexVertex3dZ* verts, uint32_t tri_count) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (!d->ring_ready || !verts || tri_count == 0u || pitch_px == 0u || tex_w == 0u || tex_h == 0u) return false;
    if (dst_vram_off >= d->base.vram_bytes || tex_vram_off >= d->base.vram_bytes) return false;
    if (z_vram_off != 0xFFFFFFFFu && z_vram_off >= d->base.vram_bytes) return false;

    const float inv_uv = 1.0f / 65536.0f;
    const uint32_t max_batch = 512u;
    uint32_t done = 0u;
    while (done < tri_count) {
        const uint32_t batch = (tri_count - done > max_batch) ? max_batch : (tri_count - done);
        const uint32_t vcount = batch * 3u;
        gcn_reserve_vb(d, vcount * 32u + 132096u);
        volatile uint32_t* vb = nullptr;
        const uint64_t vb_mc = gcn_alloc_vb(d, vcount * 32u, &vb);
        for (uint32_t i = 0; i < vcount; ++i) {
            const auto& v = verts[done * 3u + i];
            vb[i * 8u + 0u] = abi::cpu_to_le32(f2u(static_cast<float>(v.x)));
            vb[i * 8u + 1u] = abi::cpu_to_le32(f2u(static_cast<float>(v.y)));
            vb[i * 8u + 2u] = abi::cpu_to_le32(f2u(static_cast<float>(v.z) / 65535.0f));
            vb[i * 8u + 3u] = abi::cpu_to_le32(f2u((v.q != 0) ? (static_cast<float>(v.q) * inv_uv) : 1.0f));
            vb[i * 8u + 4u] = abi::cpu_to_le32(v.rgb);
            vb[i * 8u + 5u] = 0u;
            vb[i * 8u + 6u] = abi::cpu_to_le32(f2u(static_cast<float>(v.u) * inv_uv));
            vb[i * 8u + 7u] = abi::cpu_to_le32(f2u(static_cast<float>(v.v) * inv_uv));
        }
        if (!gcn_ring_wait_space(d, 256u)) return false;
        gcn_emit_3d_state(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                          1u, tex_vram_off, tex_w, tex_h, 0u, 0u, 0u, 0u, vb_mc, vcount * 32u, 32u);
        gcn_emit_draw(d, kVgtPrimTriList, vcount);
        done += batch;
    }
    return true;
}

bool gcn_hw_draw_dual_tex_tris(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                               uint32_t z_vram_off, bool z_write,
                               uint32_t tex0_vram_off, uint32_t tex0_w, uint32_t tex0_h,
                               uint32_t tex1_vram_off, uint32_t tex1_w, uint32_t tex1_h,
                               uint32_t tex1_flags,
                               const abi::GpuDualTexVertex3dZ* verts, uint32_t tri_count) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (!d->ring_ready || !verts || tri_count == 0u || pitch_px == 0u) return false;
    if (tex0_w == 0u || tex0_h == 0u || tex1_w == 0u || tex1_h == 0u) return false;
    if (dst_vram_off >= d->base.vram_bytes || tex0_vram_off >= d->base.vram_bytes ||
        tex1_vram_off >= d->base.vram_bytes) return false;
    if (z_vram_off != 0xFFFFFFFFu && z_vram_off >= d->base.vram_bytes) return false;

    const float inv_uv = 1.0f / 65536.0f;
    const uint32_t max_batch = 384u;
    uint32_t done = 0u;
    while (done < tri_count) {
        const uint32_t batch = (tri_count - done > max_batch) ? max_batch : (tri_count - done);
        const uint32_t vcount = batch * 3u;
        gcn_reserve_vb(d, vcount * 40u + 264192u);
        volatile uint32_t* vb = nullptr;
        const uint64_t vb_mc = gcn_alloc_vb(d, vcount * 40u, &vb);
        for (uint32_t i = 0; i < vcount; ++i) {
            const auto& v = verts[done * 3u + i];
            vb[i * 10u + 0u] = abi::cpu_to_le32(f2u(static_cast<float>(v.x)));
            vb[i * 10u + 1u] = abi::cpu_to_le32(f2u(static_cast<float>(v.y)));
            vb[i * 10u + 2u] = abi::cpu_to_le32(f2u(static_cast<float>(v.z) / 65535.0f));
            vb[i * 10u + 3u] = abi::cpu_to_le32(f2u((v.q != 0) ? (static_cast<float>(v.q) * inv_uv) : 1.0f));
            vb[i * 10u + 4u] = abi::cpu_to_le32(v.rgb);
            vb[i * 10u + 5u] = 0u;
            vb[i * 10u + 6u] = abi::cpu_to_le32(f2u(static_cast<float>(v.u0) * inv_uv));
            vb[i * 10u + 7u] = abi::cpu_to_le32(f2u(static_cast<float>(v.v0) * inv_uv));
            vb[i * 10u + 8u] = abi::cpu_to_le32(f2u(static_cast<float>(v.u1) * inv_uv));
            vb[i * 10u + 9u] = abi::cpu_to_le32(f2u(static_cast<float>(v.v1) * inv_uv));
        }
        if (!gcn_ring_wait_space(d, 256u)) return false;
        gcn_emit_3d_state(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                          2u, tex0_vram_off, tex0_w, tex0_h,
                          tex1_vram_off, tex1_w, tex1_h, tex1_flags, vb_mc, vcount * 40u, 40u);
        gcn_emit_draw(d, kVgtPrimTriList, vcount);
        done += batch;
    }
    return true;
}

bool gcn_hw_draw_tex_tris_f(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                            uint32_t z_vram_off, bool z_write,
                            uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                            const abi::GpuWarpVtx1F* verts, uint32_t tri_count) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (!d->ring_ready || !verts || tri_count == 0u || pitch_px == 0u || tex_w == 0u || tex_h == 0u) return false;
    if (dst_vram_off >= d->base.vram_bytes || tex_vram_off >= d->base.vram_bytes) return false;
    if (z_vram_off != 0xFFFFFFFFu && z_vram_off >= d->base.vram_bytes) return false;

    const uint32_t max_batch = 512u;
    uint32_t done = 0u;
    while (done < tri_count) {
        const uint32_t batch = (tri_count - done > max_batch) ? max_batch : (tri_count - done);
        const uint32_t vcount = batch * 3u;
        const uint32_t total_dw = vcount * 8u;
        gcn_reserve_vb(d, total_dw * 4u + 132096u);
        volatile uint32_t* vb = nullptr;
        const uint64_t vb_mc = gcn_alloc_vb(d, total_dw * 4u, &vb);
        const auto* src = reinterpret_cast<const uint32_t*>(verts + done * 3u);
        gcn_copy_vb_dwords(vb, src, total_dw);

        if (!gcn_ring_wait_space(d, 256u)) return false;
        gcn_emit_3d_state(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                          1u, tex_vram_off, tex_w, tex_h, 0u, 0u, 0u, 0u, vb_mc, total_dw * 4u, 32u);
        gcn_emit_draw(d, kVgtPrimTriList, vcount);
        done += batch;
    }
    return true;
}

bool gcn_hw_draw_dual_tex_tris_f(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                                 uint32_t z_vram_off, bool z_write,
                                 uint32_t tex0_vram_off, uint32_t tex0_w, uint32_t tex0_h,
                                 uint32_t tex1_vram_off, uint32_t tex1_w, uint32_t tex1_h,
                                 uint32_t tex1_flags,
                                 const abi::GpuWarpVtx2F* verts, uint32_t tri_count) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (!d->ring_ready || !verts || tri_count == 0u || pitch_px == 0u) return false;
    if (tex0_w == 0u || tex0_h == 0u || tex1_w == 0u || tex1_h == 0u) return false;
    if (dst_vram_off >= d->base.vram_bytes || tex0_vram_off >= d->base.vram_bytes ||
        tex1_vram_off >= d->base.vram_bytes) return false;
    if (z_vram_off != 0xFFFFFFFFu && z_vram_off >= d->base.vram_bytes) return false;

    const uint32_t max_batch = 384u;
    uint32_t done = 0u;
    while (done < tri_count) {
        const uint32_t batch = (tri_count - done > max_batch) ? max_batch : (tri_count - done);
        const uint32_t vcount = batch * 3u;
        const uint32_t total_dw = vcount * 10u;
        gcn_reserve_vb(d, total_dw * 4u + 264192u);
        volatile uint32_t* vb = nullptr;
        const uint64_t vb_mc = gcn_alloc_vb(d, total_dw * 4u, &vb);
        const auto* src = reinterpret_cast<const uint32_t*>(verts + done * 3u);
        gcn_copy_vb_dwords(vb, src, total_dw);

        if (!gcn_ring_wait_space(d, 256u)) return false;
        gcn_emit_3d_state(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                          2u, tex0_vram_off, tex0_w, tex0_h,
                          tex1_vram_off, tex1_w, tex1_h, tex1_flags, vb_mc, total_dw * 4u, 40u);
        gcn_emit_draw(d, kVgtPrimTriList, vcount);
        done += batch;
    }
    return true;
}

bool gcn_hw_upload_tex(FbDev* self, uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                       uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                       const uint32_t* pixels) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (!upload_tex_linear(d->base.pixels, d->base.vram_bytes, tex_vram_off, tex_w, tex_h,
                           x, y, w, h, pixels)) {
        return false;
    }
    d->tc_dirty = true;
    return true;
}

bool gcn_hw_upload_tex16(FbDev* self, uint32_t tex_vram_off, uint32_t tex_stride, uint32_t tex_h,
                         uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                         const uint16_t* pixels) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (!d->base.pixels || !pixels || w == 0u || h == 0u || tex_stride == 0u) return false;
    if (x > tex_stride || w > tex_stride - x || y > tex_h || h > tex_h - y) return false;
    const uint64_t end_bytes = static_cast<uint64_t>(tex_vram_off) +
                               static_cast<uint64_t>(y + h) * tex_stride * 2u;
    if (end_bytes > d->base.vram_bytes) return false;
    auto* base16 = reinterpret_cast<volatile uint16_t*>(
        reinterpret_cast<volatile uint8_t*>(d->base.pixels) + tex_vram_off);
    for (uint32_t row = 0u; row < h; ++row) {
        volatile uint16_t* drow = base16 + static_cast<size_t>(y + row) * tex_stride + x;
        const uint16_t* srow = pixels + static_cast<size_t>(row) * w;
        for (uint32_t col = 0u; col < w; ++col) {
            drow[col] = srow[col];
        }
    }
    d->tc_dirty = true;
    return true;
}

// --- TGSI Fragment Shader -> GCN ISA Compiler ---
// VGPR layout: IN[0]=V4..7 (COLOR), IN[1]=V12..15 (UV0), IN[2]=V16..19 (UV1), IN[3]=V8..11 (SPEC),
//              TEMP[0..7]=V20..51, OUT[0]=V52..55.
bool gcn_map_tgsi_vgpr(const TgsiReg& reg, uint8_t* out_base) {
    switch (reg.file) {
        case TgsiRegFile::kOut:  *out_base = 52u; return true;
        case TgsiRegFile::kTemp: *out_base = static_cast<uint8_t>(20u + ((reg.idx & 7u) * 4u)); return true;
        case TgsiRegFile::kIn:
            if (reg.idx == 0u)      *out_base = 4u;
            else if (reg.idx == 1u) *out_base = 12u;
            else if (reg.idx == 2u) *out_base = 16u;
            else                    *out_base = 8u;
            return true;
        default: return false;
    }
}

bool gcn_hw_create_shader(FbDev* self, uint32_t shader_id, uint32_t stage,
                          const char* tgsi, size_t len) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (stage != 1u || shader_id == 0u || !tgsi || len == 0u || d->shader_va == 0) return false;

    // Pre-pass: parse IMM[n] FLT32 {0x..., 0x..., 0x..., 0x...} declarations and check TEX usage
    uint32_t imm_vals[8][4]{};
    bool uses_tex = false;
    {
        size_t pos = 0u;
        while (pos < len) {
            size_t nl = pos;
            while (nl < len && tgsi[nl] != '\n') ++nl;
            const char* ln = tgsi + pos;
            const size_t ll = nl - pos;
            pos = (nl < len) ? (nl + 1u) : len;
            if (ll >= 4u && ln[0] == 'I' && ln[1] == 'M' && ln[2] == 'M' && ln[3] == '[') {
                size_t k = 4u;
                uint32_t idx = 0u;
                while (k < ll && ln[k] >= '0' && ln[k] <= '9') {
                    idx = idx * 10u + static_cast<uint32_t>(ln[k++] - '0');
                }
                while (k < ll && ln[k] != '{') ++k;
                if (k < ll && ln[k] == '{' && idx < 8u) {
                    ++k;
                    for (uint32_t c = 0u; c < 4u && k < ll; ++c) {
                        while (k < ll && (ln[k] == ' ' || ln[k] == ',' || ln[k] == '\t')) ++k;
                        if (k + 2u <= ll && ln[k] == '0' && (ln[k + 1u] == 'x' || ln[k + 1u] == 'X')) {
                            k += 2u;
                            uint32_t v = 0u;
                            while (k < ll) {
                                const char ch = ln[k];
                                if (ch >= '0' && ch <= '9') v = (v << 4) | static_cast<uint32_t>(ch - '0');
                                else if (ch >= 'a' && ch <= 'f') v = (v << 4) | static_cast<uint32_t>(ch - 'a' + 10);
                                else if (ch >= 'A' && ch <= 'F') v = (v << 4) | static_cast<uint32_t>(ch - 'A' + 10);
                                else break;
                                ++k;
                            }
                            imm_vals[idx][c] = v;
                        }
                    }
                }
            } else {
                TgsiInsn chk{};
                if (tgsi_parse_line(ln, ll, &chk) && chk.op == TgsiOp::kTex) uses_tex = true;
            }
        }
    }

    GcnShaderProg p{};
    p.gen = d->gen;
    p.s_mov_b32(124u, 6u); // M0 = s6 (SPI prim_mask after 6 user SGPRs)
    p.s_wqm_b64(126u, 126u);
    if (uses_tex) {
        p.s_load_dwords(3u, 8u, 0u, 0u);  // s_load_dwordx8 T#0 into s[8:15]
        p.s_load_dwords(2u, 16u, 0u, 8u); // s_load_dwordx4 S#0 into s[16:19]
    }
    p.v_interp_attr4(4u,  0u, 0u, 1u); // IN[0]: COLOR
    p.v_interp_attr4(8u,  1u, 0u, 1u); // IN[3]: SPEC
    p.v_interp_attr4(12u, 2u, 0u, 1u); // IN[1]: UV0
    p.v_interp_attr4(16u, 3u, 0u, 1u); // IN[2]: UV1
    if (uses_tex) p.s_waitcnt(15u, 7u, 0u);

    auto load_src = [&](const TgsiReg& reg, uint8_t scratch, uint8_t* out_base) -> bool {
        if (reg.file == TgsiRegFile::kImm) {
            const uint32_t ii = reg.idx & 7u;
            for (uint8_t c = 0u; c < 4u; ++c) {
                p.v_mov_b32(scratch + c, 255u);
                p.emit(imm_vals[ii][c]);
            }
            *out_base = scratch;
            return true;
        }
        return gcn_map_tgsi_vgpr(reg, out_base);
    };

    size_t pos = 0;
    uint32_t emitted = 0u;
    while (pos < len && p.count + 24u < kShPsTgsiStride / 4u) {
        size_t nl = pos;
        while (nl < len && tgsi[nl] != '\n') ++nl;
        TgsiInsn ins{};
        const bool ok = tgsi_parse_line(tgsi + pos, nl - pos, &ins);
        pos = (nl < len) ? (nl + 1u) : len;
        if (!ok) continue;

        if (ins.op == TgsiOp::kTex && ins.num_ops >= 3u) {
            uint8_t dst = 0, coord = 0;
            if (gcn_map_tgsi_vgpr(ins.ops[0], &dst) && load_src(ins.ops[1], 56u, &coord)) {
                p.mimg_sample(dst, coord, 8u, 16u, 0xFu);
                p.s_waitcnt(0u, 7u, 15u);
                ++emitted;
            }
            continue;
        }

        if (ins.op == TgsiOp::kMad && ins.num_ops >= 4u) {
            uint8_t dst = 0, s0 = 0, s1 = 0, s2 = 0;
            if (gcn_map_tgsi_vgpr(ins.ops[0], &dst) && load_src(ins.ops[1], 56u, &s0) &&
                load_src(ins.ops[2], 60u, &s1) && load_src(ins.ops[3], 56u, &s2)) {
                for (uint8_t c = 0; c < 4u; ++c) {
                    if (((ins.ops[0].mask >> c) & 1u) == 0u) continue;
                    p.v_mov_b32(dst + c, 256u + s2 + ins.ops[3].swiz[c]);
                    p.v_mac_f32(dst + c, 256u + s0 + ins.ops[1].swiz[c], s1 + ins.ops[2].swiz[c]);
                }
                ++emitted;
            }
            continue;
        }

        if ((ins.op == TgsiOp::kDp3 || ins.op == TgsiOp::kDp4) && ins.num_ops >= 3u) {
            uint8_t dst = 0, s0 = 0, s1 = 0;
            if (gcn_map_tgsi_vgpr(ins.ops[0], &dst) && load_src(ins.ops[1], 56u, &s0) &&
                load_src(ins.ops[2], 60u, &s1)) {
                const uint8_t acc = 56u;
                p.v_mul_f32(acc, 256u + s0 + ins.ops[1].swiz[0], s1 + ins.ops[2].swiz[0]);
                p.v_mac_f32(acc, 256u + s0 + ins.ops[1].swiz[1], s1 + ins.ops[2].swiz[1]);
                p.v_mac_f32(acc, 256u + s0 + ins.ops[1].swiz[2], s1 + ins.ops[2].swiz[2]);
                if (ins.op == TgsiOp::kDp4) {
                    p.v_mac_f32(acc, 256u + s0 + ins.ops[1].swiz[3], s1 + ins.ops[2].swiz[3]);
                }
                for (uint8_t c = 0; c < 4u; ++c) {
                    if (((ins.ops[0].mask >> c) & 1u) != 0u) p.v_mov_b32(dst + c, 256u + acc);
                }
                ++emitted;
            }
            continue;
        }

        if (ins.num_ops >= 2u) {
            uint8_t dst = 0, s0 = 0, s1 = 0;
            if (!gcn_map_tgsi_vgpr(ins.ops[0], &dst) || !load_src(ins.ops[1], 56u, &s0)) continue;
            const bool has_s1 = (ins.num_ops >= 3u && load_src(ins.ops[2], 60u, &s1));
            for (uint8_t c = 0; c < 4u; ++c) {
                if (((ins.ops[0].mask >> c) & 1u) == 0u) continue;
                const uint16_t r0 = static_cast<uint16_t>(256u + s0 + ins.ops[1].swiz[c]);
                const uint8_t  r1 = has_s1 ? static_cast<uint8_t>(s1 + ins.ops[2].swiz[c]) : 0u;
                switch (ins.op) {
                    case TgsiOp::kMov: p.v_mov_b32(dst + c, r0); break;
                    case TgsiOp::kAdd: if (has_s1) p.v_add_f32(dst + c, r0, r1); break;
                    case TgsiOp::kSub: if (has_s1) p.v_sub_f32(dst + c, r0, r1); break;
                    case TgsiOp::kMul: if (has_s1) p.v_mul_f32(dst + c, r0, r1); break;
                    case TgsiOp::kMax: if (has_s1) p.v_max_f32(dst + c, r0, r1); break;
                    case TgsiOp::kMin: if (has_s1) p.v_min_f32(dst + c, r0, r1); break;
                    case TgsiOp::kRcp: p.v_rcp_f32(dst + c, r0); break;
                    case TgsiOp::kRsq: p.v_rsq_f32(dst + c, r0); break;
                    default: break;
                }
            }
            ++emitted;
        }
    }

    if (emitted == 0u) return false;
    p.exp_mrt0_fp16(52u, 53u, 54u, 55u);
    p.s_endpgm();

    size_t slot = kMaxGcnShaders;
    for (size_t i = 0; i < kMaxGcnShaders; ++i) {
        if (d->shader_valid[i] && d->shader_ids[i] == shader_id) { slot = i; break; }
        if (!d->shader_valid[i] && slot == kMaxGcnShaders) slot = i;
    }
    if (slot >= kMaxGcnShaders) slot = 0u;
    d->shader_valid[slot] = true;
    d->shader_ids[slot] = shader_id;
    if (d->shader_valid[slot]) gcn_wait_idle(&d->base);
    if (!p.upload(d, kShPsTgsiBase + static_cast<uint32_t>(slot) * kShPsTgsiStride, kShPsTgsiStride)) {
        d->shader_valid[slot] = false;
        return false;
    }
    d->state_dirty = true;
    return true;
}

bool gcn_hw_bind_shader(FbDev* self, uint32_t stage, uint32_t shader_id) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (stage != 1u) return false;
    d->bound_fs_id = shader_id;
    d->state_dirty = true;
    return true;
}

const char* gcn_chip_name(uint16_t did, GcnGen* out_gen) {
    if (did >= 0x6780u && did <= 0x679Fu) { *out_gen = GcnGen::kSi;  return "amd-tahiti"; }
    if (did >= 0x6800u && did <= 0x681Fu) { *out_gen = GcnGen::kSi;  return "amd-pitcairn"; }
    if (did >= 0x6820u && did <= 0x683Fu) { *out_gen = GcnGen::kSi;  return "amd-verde"; }
    if (did >= 0x6600u && did <= 0x663Fu) { *out_gen = GcnGen::kSi;  return "amd-oland"; }
    if (did >= 0x6660u && did <= 0x666Fu) { *out_gen = GcnGen::kSi;  return "amd-hainan"; }
    if (did >= 0x6640u && did <= 0x665Fu) { *out_gen = GcnGen::kCik; return "amd-bonaire"; }
    if (did >= 0x67A0u && did <= 0x67BFu) { *out_gen = GcnGen::kCik; return "amd-hawaii"; }
    if (did >= 0x9830u && did <= 0x983Fu) { *out_gen = GcnGen::kCik; return "amd-kabini"; }
    if (did >= 0x1304u && did <= 0x131Du) { *out_gen = GcnGen::kCik; return "amd-kaveri"; }
    if (did >= 0x9850u && did <= 0x985Fu) { *out_gen = GcnGen::kCik; return "amd-mullins"; }
    if (did >= 0x6900u && did <= 0x691Fu) { *out_gen = GcnGen::kVi;  return "amd-topaz"; }
    if (did >= 0x6920u && did <= 0x693Fu) { *out_gen = GcnGen::kVi;  return "amd-tonga"; }
    if (did == 0x7300u)                   { *out_gen = GcnGen::kVi;  return "amd-fiji"; }
    if (did >= 0x67C0u && did <= 0x67DFu) { *out_gen = GcnGen::kVi;  return "amd-polaris10"; }
    if (did >= 0x67E0u && did <= 0x67FFu) { *out_gen = GcnGen::kVi;  return "amd-polaris11"; }
    if (did >= 0x6980u && did <= 0x699Fu) { *out_gen = GcnGen::kVi;  return "amd-polaris12"; }
    if (did >= 0x9870u && did <= 0x987Fu) { *out_gen = GcnGen::kVi;  return "amd-carrizo"; }
    if (did == 0x98E4u)                   { *out_gen = GcnGen::kVi;  return "amd-stoney"; }
    *out_gen = GcnGen::kCik;
    return "amd-gcn";
}

} // namespace gcn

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
    d.cursor_va       = vram_va + d.cursor_vram_off;

    d.base.hw_fill_rect            = gcn_hw_fill_rect;
    d.base.hw_blit_2d              = gcn_hw_blit_2d;
    d.base.hw_blit_mono1bpp        = gcn_hw_blit_mono1bpp;
    d.base.hw_set_mode             = gcn_hw_set_mode;
    d.base.hw_set_scanout          = gcn_hw_set_scanout;
    d.base.hw_flush                = gcn_hw_flush;
    d.base.hw_wait_idle            = gcn_wait_idle;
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
