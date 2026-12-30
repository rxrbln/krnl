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
constexpr uint32_t k3dCmdLoadStateImm1     = 0x7D040000u;
constexpr uint32_t k3dCmdPixelShaderConst  = 0x7D060000u;
constexpr uint32_t k3dCmdDrawRect          = 0x7D800003u;
constexpr uint32_t k3dCmdDstBufVars        = 0x7D850000u;
constexpr uint32_t k3dCmdBufInfo           = 0x7D8E0001u;
constexpr uint32_t k3dCmdPrimitive         = 0x7F000000u;

// BUF_INFO IDs
constexpr uint32_t kBuf3dIdColorBack       = 3u << 24;
constexpr uint32_t kBuf3dIdDepth           = 7u << 24;

// DST_BUF_VARS fields
constexpr uint32_t kDstOrgHortBiasHalf     = 0x8u << 20;
constexpr uint32_t kDstOrgVertBiasHalf     = 0x8u << 16;
constexpr uint32_t kDepthFrmt24Fixed8Other = 2u << 2;

// LOAD_STATE_IMMEDIATE_1 masks (S0..S7)
constexpr uint32_t kI1LoadS2 = 1u << 6;
constexpr uint32_t kI1LoadS5 = 1u << 9;

using I915ModeTiming = intel_disp::ModeTiming;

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

    // What the pipe commands sent last
    bool         pipe_valid = false;
    Commands     pipe_state;
    // Map and sampler tables persist across draws whose shaders do not sample.
    struct Table {
        uint32_t mask = 0;
        uint32_t words[kMaxPipeUnits][3]{};
    } tables[2];
};

// Sends what the hardware does not have yet; the caller has reserved the space
constexpr uint32_t kPipeStateDwords = Commands::kMost + sizeof(kInvariant) / 4u + 1u;

extern I915Dev g_i915;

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
bool i915_surface(const I915Dev* d, const pipe::Surface& s, uint32_t& off, uint32_t& pitch);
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
gpu::pipe::Shader* i915_pipe_shader_create(FbDev* self, const gpu::shader::Module& ir);
void i915_pipe_shader_destroy(FbDev* self, gpu::pipe::Shader* sh);
bool i915_pipe_draw_supported(FbDev* self, const pipe::State& st, const pipe::Draw& draw);
bool i915_pipe_draw(FbDev* self, pipe::State& st, const pipe::Draw& draw);
void i915_pipe_caps(FbDev*, abi::PipeCaps& c);
uint32_t i915_pipe_fmt_caps(FbDev*, PipeFmt f);
void i915_init_pipe(FbDev& b);
const char* i915_chip_name(uint16_t dev_id, I915Gen* out_gen);


inline bool is_g33_or_pnv(I915Gen gen) {
    return gen == I915Gen::kG33 || gen == I915Gen::kPnv;
}

inline void i915_ring_emit(I915Dev* d, uint32_t dw) {
    auto* rb = reinterpret_cast<volatile uint32_t*>(d->ring_va);
    rb[d->ring_tail >> 2] = abi::cpu_to_le32(dw);
    d->ring_tail = (d->ring_tail + 4u) & (d->ring_bytes - 1u);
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
