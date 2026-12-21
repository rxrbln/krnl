// Intel Gen3 (i915/i945/G33/Pineview) KMS, 2D/3D ring, shaders, and HW cursor driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "pnv_profile.h"
#include "abi/drm.h"
#include "drivers/common/edid.h"
#include "drivers/common/gpu_util.h"
#include "drivers/fb_drv.h"
#include "drivers/intel-common/display_i915.h"
#include "drivers/intel-i915/mmio.h"
#include "drivers/intel-i915/state.h"

// Native Intel Gen3 (i915G/GV/GM, i945G/GM/GME, Q35/G33/Q33, Pineview D/M)
// KMS Modesetting, Primary Ring Buffer (PRB0), Hardware 2D Blitter, 3D Engine with
// Programmable Pixel Shaders, and 64x64 ARGB8888 Hardware Cursor Driver.
// BAR0 = 512 KiB MMIO register aperture (0x00000..0x7FFFF).
// BAR2 = linear GMADR graphics aperture (mapped write-combining, driver uses up to 32 MiB).


#pragma once

namespace fb::i915 {

// A Pineview heap above stolen memory leaves the ring, HWS and guard
// between scanout and BOs. An operation must fit wholly in either region.
inline uint64_t vram_end(const FbDev& fb, uint64_t offset) {
    if (offset >= fb.vram_heap_start) return fb.vram_bytes;
    if (offset < fb.fb_bytes) return fb.fb_bytes;
    return fb.vram_low_end;
}



using namespace i915;
using namespace intel_disp;

// --- Chipset Family ---
enum class I915Gen : uint8_t {
    kI915 = 0, // 915G / 915GV / 915GM (GMA 900)
    kI945 = 1, // 945G / 945GM / 945GME (GMA 950)
    kG33  = 2, // Q35 / G33 / Q33 (GMA 3100)
    kPnv  = 3, // Pineview Desktop / Mobile (GMA 3150)
};

// --- MMIO Register Offsets (BAR0) ---
// Primary Ring Buffer 0 (PRB0) & Interrupt / Status (display regs live in intel-common/display_i915.h)
constexpr uintptr_t kRegPrb0Tail   = 0x02030;
constexpr uintptr_t kRegPrb0Head   = 0x02034;
constexpr uintptr_t kRegPrb0Start  = 0x02038;
constexpr uintptr_t kRegPrb0Ctl    = 0x0203C;
constexpr uintptr_t kRegHwsPga     = 0x02080;
constexpr uintptr_t kRegHwstam     = 0x02098;
constexpr uintptr_t kRegMiMode     = 0x0209C;
constexpr uintptr_t kRegIer        = 0x020A0;
constexpr uintptr_t kRegIir        = 0x020A4;
constexpr uintptr_t kRegImr        = 0x020A8;

// --- Bitfields ---
constexpr uintptr_t kGttMmioOffG33      = 0x80000u; // G33/Pineview GTTMMADR GTT offset

constexpr uint32_t kPrb0CtlValid        = 1u << 0;
constexpr uint32_t kMiModeStopRing      = 1u << 8;
constexpr uint32_t kMiModeIdle          = 1u << 9;
constexpr uint32_t kMiModeMaskStopRing  = 1u << 24;
constexpr uint32_t kIrqUserInterrupt    = 1u << 1;

// --- DMA Allocation Layout (64 KiB contiguous <4 GiB) ---
constexpr uint32_t kDmaTotalBytes  = 65536u;
constexpr uint32_t kRingBytes      = 32768u; // [0x0000..0x7FFF] 8192 dwords (8 pages)
constexpr uint32_t kRingDwords     = kRingBytes >> 2;
constexpr uint32_t kRingMask       = kRingBytes - 1u;
constexpr uint32_t kHwsOffset      = 32768u; // [0x8000..0x8FFF] 4 KiB Hardware Status Page
constexpr uint32_t kHwsBytes       = 4096u;
constexpr uint32_t kHwsFenceIdx    = 0x20u;  // Dword index in HWS for MI_STORE_DATA_INDEX
constexpr uint32_t kCursorDmaOff   = 40960u; // [0xA000..0xDFFF] 16 KiB 64x64 ARGB8888 cursor

// --- MI Command Opcodes ---
constexpr uint32_t kMiNoop            = 0x00000000u;
constexpr uint32_t kMiUserInterrupt   = 0x02u << 23;
constexpr uint32_t kMiFlush           = (0x04u << 23) | (1u << 1) | 1u; // render cache written, instruction and map cache dropped
constexpr uint32_t kMiStoreDataIndex  = (0x21u << 23) | 1u;        // 3 dwords (len-2 = 1)

// --- 2D Blitter Command Opcodes ---
constexpr uint32_t kXyColorBlt        = (0x2u << 29) | (0x50u << 22);
constexpr uint32_t kXySrcCopyBlt      = (0x2u << 29) | (0x53u << 22);
constexpr uint32_t kXyMonoSrcCopyImm  = (0x2u << 29) | (0x71u << 22);
constexpr uint32_t kBltWriteRgb       = 1u << 20;
constexpr uint32_t kBltWriteAlpha     = 1u << 21;
constexpr uint32_t kBltDepth16        = 0x1u << 24;
constexpr uint32_t kBltDepth32        = 0x3u << 24;

// --- 3D Pipeline Command Opcodes ---
constexpr uint32_t k3dCmdMapState          = 0x7D000000u;
constexpr uint32_t k3dCmdSamplerState      = 0x7D010000u;
constexpr uint32_t k3dCmdCoordSetBindings  = 0x7D020000u;
constexpr uint32_t k3dCmdLoadStateImm1     = 0x7D040000u;
constexpr uint32_t k3dCmdPixelShaderProg   = 0x7D050000u;
constexpr uint32_t k3dCmdPixelShaderConst  = 0x7D060000u;
constexpr uint32_t k3dCmdRasterRules       = 0x7D070000u;
constexpr uint32_t k3dCmdModes4            = 0x7D0D0000u;
constexpr uint32_t k3dCmdDrawRect          = 0x7D800003u;
constexpr uint32_t k3dCmdScissorRect0      = 0x7D810001u;
constexpr uint32_t k3dCmdDstBufVars        = 0x7D850000u;
constexpr uint32_t k3dCmdBufInfo           = 0x7D8E0001u;
constexpr uint32_t k3dCmdScissorEnable     = 0x7C100000u;
constexpr uint32_t k3dCmdFogColor          = 0x75000000u;
constexpr uint32_t k3dCmdPrimitive         = 0x7F000000u;

// BUF_INFO IDs
constexpr uint32_t kBuf3dIdColorBack       = 3u << 24;
constexpr uint32_t kBuf3dIdDepth           = 7u << 24;

// DST_BUF_VARS fields
constexpr uint32_t kDstOrgHortBiasHalf     = 0x8u << 20;
constexpr uint32_t kDstOrgVertBiasHalf     = 0x8u << 16;
constexpr uint32_t kColrBufArgb8888        = 3u << 8;
constexpr uint32_t kDepthFrmt16Fixed       = 0u << 2;
constexpr uint32_t kDepthFrmt24Fixed8Other = 2u << 2;

// LOAD_STATE_IMMEDIATE_1 masks (S0..S7)
constexpr uint32_t kI1LoadS2 = 1u << 6;
constexpr uint32_t kI1LoadS4 = 1u << 8;
constexpr uint32_t kI1LoadS5 = 1u << 9;
constexpr uint32_t kI1LoadS6 = 1u << 10;
constexpr uint32_t kI1LoadS7 = 1u << 11;

// S4 Vertex format & cull mode
constexpr uint32_t kS4CullModeNone  = 1u << 13;
constexpr uint32_t kS4VfmtSpecFog   = 1u << 12;
constexpr uint32_t kS4VfmtColor     = 1u << 11;
constexpr uint32_t kS4VfmtXyzw      = 2u << 6;

// S5 Stencil & color write mask
constexpr uint32_t kS5StencilTestEn  = 1u << 7;
constexpr uint32_t kS5StencilWriteEn = 1u << 6;

// S6 Alpha test, depth test/write, blend, color write
constexpr uint32_t kS6AlphaTestEn    = 1u << 31;
constexpr uint32_t kS6DepthTestEn    = 1u << 19;
constexpr uint32_t kS6CbufBlendEn    = 1u << 15;
constexpr uint32_t kS6DepthWriteEn   = 1u << 3;
constexpr uint32_t kS6ColorWriteEn   = 1u << 2;

// Intel Gen3 Blend Factors
constexpr uint32_t kBlendZero        = 1u;
constexpr uint32_t kBlendOne         = 2u;
constexpr uint32_t kBlendSrcColor    = 3u;
constexpr uint32_t kBlendInvSrcColor = 4u;
constexpr uint32_t kBlendSrcAlpha    = 5u;
constexpr uint32_t kBlendInvSrcAlpha = 6u;
constexpr uint32_t kBlendDstAlpha    = 7u;
constexpr uint32_t kBlendInvDstAlpha = 8u;
constexpr uint32_t kBlendDstColor    = 9u;
constexpr uint32_t kBlendInvDstColor = 10u;

// Intel Gen3 Compare Functions (0=ALWAYS, 1=NEVER, 2=LESS, 3=EQUAL, 4=LEQUAL, 5=GREATER, 6=NOTEQUAL, 7=GEQUAL)
constexpr uint32_t kCmpAlways   = 0u;
constexpr uint32_t kCmpNever    = 1u;
constexpr uint32_t kCmpLess     = 2u;
constexpr uint32_t kCmpEqual    = 3u;
constexpr uint32_t kCmpLequal   = 4u;
constexpr uint32_t kCmpGreater  = 5u;
constexpr uint32_t kCmpNotEqual = 6u;
constexpr uint32_t kCmpGequal   = 7u;

// --- Gen3 Pixel Shader ISA Constants ---
constexpr uint32_t kPsRegR     = 0u; // R0..R3 temp
constexpr uint32_t kPsRegT     = 1u; // T_TEX0=0, T_TEX1=1, T_DIFFUSE=8, T_SPECULAR=9, T_FOG_W=10
constexpr uint32_t kPsRegConst = 2u; // C0..C31
constexpr uint32_t kPsRegS     = 3u; // S0..S15 sampler
constexpr uint32_t kPsRegOc    = 4u; // oC output color

constexpr uint32_t kPsTTex0    = 0u;
constexpr uint32_t kPsTTex1    = 1u;
constexpr uint32_t kPsTDiffuse = 8u;
constexpr uint32_t kPsTSpecular = 9u;
constexpr uint32_t kPsTFogW    = 10u;

constexpr uint32_t kPsOpAdd    = 0x01u;
constexpr uint32_t kPsOpMov    = 0x02u;
constexpr uint32_t kPsOpMul    = 0x03u;
constexpr uint32_t kPsOpMad    = 0x04u;
constexpr uint32_t kPsOpDp3    = 0x06u;
constexpr uint32_t kPsOpDp4    = 0x07u;
constexpr uint32_t kPsOpMax    = 0x0Au;
constexpr uint32_t kPsOpMin    = 0x0Bu;
constexpr uint32_t kPsOpRcp    = 0x0Eu;
constexpr uint32_t kPsOpRsq    = 0x0Fu;
constexpr uint32_t kPsOpTexld  = 0x15u;
constexpr uint32_t kPsOpTexkill = 0x17u;
constexpr uint32_t kPsOpDcl    = 0x19u;

constexpr uint32_t kPsSwizX    = 0u;
constexpr uint32_t kPsSwizY    = 1u;
constexpr uint32_t kPsSwizZ    = 2u;
constexpr uint32_t kPsSwizW    = 3u;
constexpr uint32_t kPsSwizZero = 6u;
constexpr uint32_t kPsNegate   = 8u;

constexpr uint32_t kPsMaskRgb  = 0x7u;
constexpr uint32_t kPsMaskA    = 0x8u;
constexpr uint32_t kPsMaskAll  = 0xFu;

using I915ModeTiming = intel_disp::ModeTiming;

struct I915TexMeta {
    uint8_t  fmt = 0;        // 0=ARGB8888, 1=RGB565, 2=ARGB4444, 3=ARGB1555
    uint8_t  mip_levels = 1; // 1..5
    uint32_t mip_off[4]{};
};

struct I915CompiledShader {
    bool     valid = false;
    uint32_t id = 0u;
    uint32_t insn_count = 0u;
    uint32_t dwords[96]{};
};

constexpr size_t kMaxI915Shaders = 16u;

struct I915Dev {
    FbDev        base{};
    uintptr_t    mmio = 0;
    abi::IoRing* ring = nullptr;
    uint16_t     device_id = 0;
    I915Gen      gen = I915Gen::kI915;
    uint32_t     irq = 0;
    bool         irq_claimed = false;

    // Primary Ring Buffer (PRB0 in GTT/GMADR) + HWS page + DMA cursor
    bool         ring_ready = false;
    uintptr_t    dma_va = 0;
    uint32_t     dma_pa = 0;
    uintptr_t    ring_va = 0;
    uintptr_t    hws_va = 0;
    uint32_t     hws_addr = 0; // physical before the G33, then of the graphics memory
    uint32_t     ring_gtt_off = 0;
    uint32_t     ring_bytes = kRingBytes;
    uint32_t     last_head = ~0u;
    uint32_t     ring_tail = 0; // Byte offset into the command ring (always 4-byte aligned, 8-byte on commit)
    uint32_t     published_tail = 0;
    static constexpr uint32_t kVertexSlabs = 16, kVertexBytes = 64u << 10;
    uint32_t vertex_base = 0, vertex_slot = 0, vertex_used = 0;
    uint64_t vertex_fence[kVertexSlabs]{};
    bool vertex_probe = false, vertex_indexed = false;
    uint32_t vertex_probe_draws = 0;
    uint64_t     fence_seq = 0; // HWS receives only the low word
    bool         fence_at_tail = false;
    bool         pnv_batch = false;
    static constexpr uint32_t kUploadSlots = 4, kUploadBytes = 64u << 10;
    uint32_t upload_base = 0, upload_next = 0;
    uint64_t upload_fence[kUploadSlots]{};
    uint32_t     ring_reset_count = 0;
    uint8_t      last_engine = 0; // 0=flushed, 1=2D blitter, 2=3D pipeline

    // Display & HW Cursor state
    uint32_t     scanout_vram_off = 0;
    uint32_t     cursor_vram_off = 0;
    uint32_t     cursor_hot_x = 0, cursor_hot_y = 0;
    bool         cursor_ready = false;
    bool         cursor_visible = false;
    Pipe         display_pipe = Pipe::kA;
    Pipe         display_plane = Pipe::kA;
    bool         lvds_active = false;
    bool         sdvob_active = false;
    bool         sdvoc_active = false;

    // GTT inspection & mapping state
    bool         gtt_enabled = false;
    uintptr_t    gtt_va = 0;
    uint32_t     gtt_max_entries = 0;
    uint32_t     gtt_valid_pages = 0;

    // 3D Pipeline State
    uint32_t     state_flags = 0u;
    uint32_t     sc_x = 0u, sc_y = 0u, sc_w = 0u, sc_h = 0u;
    uint32_t     alpha_func = 4u; // GL_GREATER
    uint8_t      alpha_ref = 16u;
    bool         fog_enabled = false;
    uint32_t     fog_rgb = 0u;
    bool         z_is_24s8 = false;
    uint32_t     stencil_func = 7u; // GL_ALWAYS
    uint8_t      stencil_ref = 0u;
    uint8_t      stencil_mask = 0xFFu;
    uint8_t      stencil_writemask = 0xFFu;
    uint32_t     stencil_sfail = 0u;
    uint32_t     stencil_zfail = 0u;
    uint32_t     stencil_zpass = 0u;
    I915TexMeta  tex_meta[2]{};
    uint32_t     last_ps_key = 0xFFFFFFFFu;
    I915CompiledShader shaders[kMaxI915Shaders]{};
    uint32_t     bound_fs_id = 0u;

    // Dirty-state register cache (avoids re-emitting unchanged 3DSTATE_* commands)
    bool         cache_valid = false;
    uint32_t     last_dst_off = 0xFFFFFFFFu;
    uint32_t     last_pitch = 0xFFFFFFFFu;
    uint32_t     last_z_off = 0xFFFFFFFFu;
    bool         last_z24s8 = false;
    uint32_t     last_s2 = 0u, last_s4 = 0u, last_s5 = 0u, last_s6 = 0u, last_s7 = 0u;
    uint32_t     last_fog_rgb = 0xFFFFFFFFu;
    bool         last_sc_en = false;
    uint32_t     last_sc_xy = 0xFFFFFFFFu, last_sc_wh = 0xFFFFFFFFu;
    uint32_t     last_tex0_off = 0xFFFFFFFFu, last_tex0_w = 0u, last_tex0_h = 0u;
    uint32_t     last_tex1_off = 0xFFFFFFFFu, last_tex1_w = 0u, last_tex1_h = 0u;
    uint32_t     last_tex_flags = 0xFFFFFFFFu;

    // What the pipe commands sent last
    bool         pipe_valid = false;
    Commands     pipe_state;
    // Map and sampler tables persist across draws whose shaders do not sample.
    struct Table {
        uint32_t mask = 0;
        uint32_t words[kUnits][3]{};
    } tables[2];
};

struct PsSrc {
    uint32_t type;
    uint32_t nr;
    uint32_t x, y, z, w; // Each 4-bit: [3]=negate, [2:0]=swizzle
};

struct PsBuilder {
    uint32_t dwords[96]{}; // Up to 32 instructions (3 dwords each)
    uint32_t insn_count = 0u;

    void emit_dcl_t(uint32_t t_nr, uint32_t chan_mask) {
        const uint32_t dw0 = (kPsOpDcl << 24) | (kPsRegT << 19) | ((t_nr & 0x1Fu) << 14) | ((chan_mask & 0xFu) << 10);
        dwords[insn_count * 3u + 0u] = dw0;
        dwords[insn_count * 3u + 1u] = 0u;
        dwords[insn_count * 3u + 2u] = 0u;
        ++insn_count;
    }

    void emit_dcl_s(uint32_t s_nr) {
        // D0_SAMPLE_TYPE_2D = 0 << 22
        const uint32_t dw0 = (kPsOpDcl << 24) | (kPsRegS << 19) | ((s_nr & 0x1Fu) << 14);
        dwords[insn_count * 3u + 0u] = dw0;
        dwords[insn_count * 3u + 1u] = 0u;
        dwords[insn_count * 3u + 2u] = 0u;
        ++insn_count;
    }

    void emit_texld(uint32_t dst_type, uint32_t dst_nr, uint32_t s_nr, uint32_t t_nr) {
        const uint32_t dw0 = (kPsOpTexld << 24) | ((dst_type & 7u) << 19) | ((dst_nr & 0x1Fu) << 14) | (s_nr & 0xFu);
        const uint32_t dw1 = ((kPsRegT & 7u) << 29) | ((t_nr & 0x1Fu) << 24);
        dwords[insn_count * 3u + 0u] = dw0;
        dwords[insn_count * 3u + 1u] = dw1;
        dwords[insn_count * 3u + 2u] = 0u;
        ++insn_count;
    }

    void emit_arith(uint32_t op, uint32_t dst_type, uint32_t dst_nr, uint32_t mask, bool sat,
                    const PsSrc& s0, const PsSrc& s1, const PsSrc& s2) {
        const uint32_t dw0 = (op << 24) |
                             (sat ? (1u << 22) : 0u) |
                             ((dst_type & 7u) << 19) |
                             ((dst_nr & 0x1Fu) << 14) |
                             ((mask & 0xFu) << 10) |
                             ((s0.type & 7u) << 7) |
                             ((s0.nr & 0x1Fu) << 2);
        const uint32_t dw1 = ((s0.x & 0xFu) << 28) |
                             ((s0.y & 0xFu) << 24) |
                             ((s0.z & 0xFu) << 20) |
                             ((s0.w & 0xFu) << 16) |
                             ((s1.type & 7u) << 13) |
                             ((s1.nr & 0x1Fu) << 8) |
                             ((s1.x & 0xFu) << 4) |
                             (s1.y & 0xFu);
        const uint32_t dw2 = ((s1.z & 0xFu) << 28) |
                             ((s1.w & 0xFu) << 24) |
                             ((s2.type & 7u) << 21) |
                             ((s2.nr & 0x1Fu) << 16) |
                             ((s2.x & 0xFu) << 12) |
                             ((s2.y & 0xFu) << 8) |
                             ((s2.z & 0xFu) << 4) |
                             (s2.w & 0xFu);
        dwords[insn_count * 3u + 0u] = dw0;
        dwords[insn_count * 3u + 1u] = dw1;
        dwords[insn_count * 3u + 2u] = dw2;
        ++insn_count;
    }
};

// Sends what the hardware does not have yet; the caller has reserved the space
constexpr uint32_t kPipeStateDwords = Commands::kMost + sizeof(kInvariant) / 4u + 1u;

extern I915Dev g_i915;

uintptr_t i915_dma_va_base();
void i915_invalidate_cache(I915Dev* d);
bool i915_probe_edid_gpio(uintptr_t mmio, uintptr_t gpio_reg, EdidModeInfo* out);
[[maybe_unused]] bool i915_gtt_map_page(I915Dev* d, uint32_t page_idx, uint64_t phys_addr, bool valid);
uint32_t i915_gtt_count_valid_pages(const I915Dev* d, uint32_t max_pages);
void i915_ring_reset(I915Dev* d);
void i915_place_status_page(I915Dev* d, uintptr_t aperture_va, uint32_t gtt_off);
bool i915_ring_init(I915Dev* d);
bool i915_ring_wait_space(I915Dev* d, uint32_t need_dwords);
void i915_ring_commit(I915Dev* d);
void i915_wait_idle(FbDev* self);
uint64_t submit_fence(I915Dev*);
bool pineview_passed(FbDev*, uint64_t);
extern bool pnv_upload;
void pineview_upload_init(FbDev*);
bool i915_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync);
bool i915_adopt_pineview_lvds(I915Dev* d);
bool i915_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t bpp);
uint32_t i915_cursor_hw_base(const I915Dev* d);
bool i915_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y);
bool i915_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible);
bool i915_hw_fill_rect(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                       uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb);
bool pineview_copy_area(FbDev* self, const Area& dst, const Area& src, uint32_t w, uint32_t h, uint32_t bytes);
bool i915_hw_blit_2d(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px,
                     uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h);
bool i915_hw_blit_mono1bpp(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                           uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                           uint32_t fg_rgb, uint32_t bg_rgb,
                           const uint8_t* bits, size_t bits_len);
bool i915_hw_clear_z16(FbDev* self, uint32_t z_vram_off, uint32_t pitch_px,
                       uint32_t w, uint32_t h, uint16_t z16);
bool i915_hw_clear_z24s8(FbDev* self, uint32_t z_vram_off, uint32_t pitch_px,
                         uint32_t w, uint32_t h, uint32_t z24_s8, uint32_t clear_mask);
void i915_hw_set_3d_state(FbDev* self, uint32_t state_flags,
                          uint32_t sx, uint32_t sy, uint32_t sw, uint32_t sh);
void i915_hw_set_alpha_func(FbDev* self, uint32_t func, uint8_t ref8);
void i915_hw_set_fog(FbDev* self, bool enabled, uint32_t rgb);
void i915_hw_set_stencil(FbDev* self, uint32_t func, uint8_t ref, uint8_t mask, uint8_t writemask,
                         uint32_t sfail, uint32_t zfail, uint32_t zpass);
void i915_hw_set_z_format(FbDev* self, bool z24s8);
void i915_hw_set_tex_meta(FbDev* self, uint32_t unit, uint8_t fmt,
                          uint8_t mip_levels, const uint32_t* mip_off);
void i915_emit_pixel_shader(I915Dev* d, uint32_t num_tmus, uint32_t tex1_flags);
void i915_emit_tex_state(I915Dev* d, uint32_t num_tmus,
                         uint32_t tex0_off, uint32_t tex0_w, uint32_t tex0_h,
                         uint32_t tex1_off, uint32_t tex1_w, uint32_t tex1_h,
                         uint32_t tex1_flags);
void i915_emit_3d_pipeline(I915Dev* d, uint32_t dst_vram_off, uint32_t pitch_px,
                           uint32_t z_vram_off, bool z_write,
                           uint32_t num_tmus, bool has_spec_fog,
                           uint32_t tex0_off, uint32_t tex0_w, uint32_t tex0_h,
                           uint32_t tex1_off, uint32_t tex1_w, uint32_t tex1_h,
                           uint32_t tex1_flags);
bool i915_hw_draw_gouraud_tri(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                              uint32_t z_vram_off, bool z_write,
                              int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0,
                              int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1,
                              int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2);
bool i915_hw_draw_tex_tri(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                          uint32_t z_vram_off, bool z_write,
                          uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                          int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0, int32_t u0, int32_t v0, int32_t q0,
                          int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1, int32_t u1, int32_t v1, int32_t q1,
                          int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2, int32_t u2, int32_t v2, int32_t q2);
bool i915_hw_draw_tex_tris(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                           uint32_t z_vram_off, bool z_write,
                           uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                           const abi::GpuTexVertex3dZ* verts, uint32_t tri_count);
bool i915_hw_draw_dual_tex_tris(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                                uint32_t z_vram_off, bool z_write,
                                uint32_t tex0_vram_off, uint32_t tex0_w, uint32_t tex0_h,
                                uint32_t tex1_vram_off, uint32_t tex1_w, uint32_t tex1_h,
                                uint32_t tex1_flags,
                                const abi::GpuDualTexVertex3dZ* verts, uint32_t tri_count);
bool i915_hw_draw_tex_tris_f(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                             uint32_t z_vram_off, bool z_write,
                             uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                             const abi::GpuWarpVtx1F* verts, uint32_t tri_count);
bool i915_hw_draw_dual_tex_tris_f(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                                  uint32_t z_vram_off, bool z_write,
                                  uint32_t tex0_vram_off, uint32_t tex0_w, uint32_t tex0_h,
                                  uint32_t tex1_vram_off, uint32_t tex1_w, uint32_t tex1_h,
                                  uint32_t tex1_flags,
                                  const abi::GpuWarpVtx2F* verts, uint32_t tri_count);
bool i915_hw_upload_tex(FbDev* self, uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                        uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                        const uint32_t* pixels);
bool i915_map_tgsi_reg(const TgsiReg& reg, uint32_t* out_type, uint32_t* out_nr,
                       uint32_t* out_mask, PsSrc* out_src);
bool i915_hw_create_shader(FbDev* self, uint32_t shader_id, uint32_t stage,
                           const char* tgsi, size_t len);
bool i915_hw_bind_shader(FbDev* self, uint32_t stage, uint32_t shader_id);
bool i915_surface(const I915Dev* d, const pipe::Surface& s, uint32_t& off, uint32_t& pitch);
bool i915_clip_rect(const pipe::State& st, uint32_t w, uint32_t h, pipe::Rect& r);
bool i915_targets(const I915Dev* d, const pipe::Surface& color, const pipe::Surface& zs, pipe::Rect& size, Commands& c);
void i915_pipe_state(I915Dev* d, const Commands& c);
bool i915_pipe_clear(FbDev* self, pipe::State& st, const pipe::Clear& c);
bool pineview_fragment_test(I915Dev* d, uint32_t test);
bool i915_draw_fragment(FbDev* self, const pipe::State& st, const tnl::Batch& b, const gpu::shader::Module& m,
                        const float (*constants)[4], uint32_t count);
bool i915_draw_tris(FbDev* self, const pipe::State& st, const tnl::Batch& b);
uint64_t i915_pipe_tex_size(FbDev* self, const pipe::Texture& t);
bool i915_tex_rows(I915Dev* d, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                   uint8_t* data, bool write);
bool i915_pipe_tex_write(FbDev* self, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                         const void* data);
bool i915_pipe_tex_read(FbDev* self, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                        void* data);
bool i915_pipe_blit(FbDev* self, const pipe::Surface& ds, const pipe::Rect& dr, const pipe::Surface& ss, const pipe::Rect& sr,
                    abi::PipeFilter, bool mirror_x, bool mirror_y);
void i915_pipe_caps(FbDev*, abi::PipeCaps& c);
uint32_t i915_pipe_fmt_caps(FbDev*, PipeFmt f);
void i915_init_pipe(FbDev& b);
const char* i915_chip_name(uint16_t dev_id, I915Gen* out_gen);


inline uint32_t f32_to_u32(float f) {
    return f2u(f);
}

inline bool is_g33_or_pnv(I915Gen gen) {
    return gen == I915Gen::kG33 || gen == I915Gen::kPnv;
}

inline void i915_ring_emit(I915Dev* d, uint32_t dw) {
    auto* rb = reinterpret_cast<volatile uint32_t*>(d->ring_va);
    rb[d->ring_tail >> 2] = abi::cpu_to_le32(dw);
    d->ring_tail = (d->ring_tail + 4u) & (d->ring_bytes - 1u);
}

// --- Gen3 3D State & Programmable Pixel Shader Emission ---
inline uint32_t i915_map_cmp_func(uint32_t gl_idx) {
    // 0=NEVER, 1=LESS, 2=EQUAL, 3=LEQUAL, 4=GREATER, 5=NOTEQUAL, 6=GEQUAL, 7=ALWAYS
    static constexpr uint32_t kMap[8] = {
        kCmpNever, kCmpLess, kCmpEqual, kCmpLequal,
        kCmpGreater, kCmpNotEqual, kCmpGequal, kCmpAlways
    };
    return kMap[gl_idx & 7u];
}

inline uint32_t i915_map_stencil_op(uint32_t op) {
    // 0=KEEP, 1=ZERO, 2=REPLACE, 3=INCR, 4=DECR, 5=INVERT
    static constexpr uint32_t kMap[6] = { 0u, 1u, 2u, 3u, 4u, 7u };
    return (op < 6u) ? kMap[op] : 0u;
}

inline uint32_t i915_depth_cmp_func(uint32_t sf) {
    if ((sf & abi::k3dStateDepthAlways) != 0u) return kCmpAlways;
    if ((sf & abi::k3dStateDepthGeq) != 0u)    return kCmpGequal;
    if ((sf & abi::k3dStateDepthGt) != 0u)     return kCmpGreater;
    if ((sf & abi::k3dStateDepthEq) != 0u)     return kCmpEqual;
    if ((sf & abi::k3dStateDepthNeq) != 0u)    return kCmpNotEqual;
    if ((sf & abi::k3dStateDepthLeq) != 0u)    return kCmpLequal;
    return kCmpLess;
}

inline PsSrc ps_src_xyzw(uint32_t type, uint32_t nr, bool neg = false) {
    const uint32_t n = neg ? kPsNegate : 0u;
    return PsSrc{type, nr, kPsSwizX | n, kPsSwizY | n, kPsSwizZ | n, kPsSwizW | n};
}

inline PsSrc ps_src_splat(uint32_t type, uint32_t nr, uint32_t ch, bool neg = false) {
    const uint32_t c = (ch & 7u) | (neg ? kPsNegate : 0u);
    return PsSrc{type, nr, c, c, c, c};
}

inline PsSrc ps_src_zero() {
    return PsSrc{kPsRegR, 0u, kPsSwizZero, kPsSwizZero, kPsSwizZero, kPsSwizZero};
}

} // namespace fb::i915

#include "pineview_vertex.h"

namespace fb::i915 {

// Triangles of verts vertices. vertex(i, put) puts the dwords of one.
template <typename F>
bool i915_pipe_tris(I915Dev* d, const Commands& c, uint32_t vtx_dwords, uint32_t verts, F&& vertex) {
    // The state cache can only reduce the packet size. Budget the actual
    // state, a possible invariant replay and flush, even on the first draw.
    const uint32_t state = d->pnv_batch ? c.n + sizeof(kInvariant) / 4u + 1u : kPipeStateDwords;
    const uint32_t limit = d->pnv_batch ? kRingDwords * 3u / 4u : kRingDwords / 2u;
    const uint32_t most = limit / vtx_dwords / 3u * 3u;
    for (uint32_t done = 0; done < verts;) {
        const uint32_t n = verts - done < most ? verts - done : most;
        if (d->vertex_base && (pnvtime::options & 1024u)) {
            if (pineview_vertices(d, c, state, vtx_dwords, done, n, vertex)) {
                done += n;
                continue;
            }
            if (!d->ring_ready) return pipe_decline(d->base, "draw: vertex stream stopped");
            if (pnvtime::s.running) ++pnvtime::s.vbo_inline;
        }
        if (!i915_ring_wait_space(d, state + 1u + n * vtx_dwords)) return pipe_decline(d->base, "draw: no ring");
        i915_pipe_state(d, c); // again after each wait, which can end in a reset
        i915_ring_emit(d, k3dCmdPrimitive | (n * vtx_dwords - 1u));
        auto put = [d](uint32_t v) { i915_ring_emit(d, v); };
        for (uint32_t i = 0; i < n; ++i) vertex(done + i, put);
        i915_ring_commit(d);
        done += n;
    }
    return true;
}

} // namespace fb::i915
