// AMD Radeon GCN (GFX6 SI / GFX7 CIK / GFX8 VI) 2D/3D GPU & DCE Display driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/drm.h"
#include "common/lru_cache.h"
#include "drivers/amd-gcn/gcn_internal.h"
#include "drivers/common/amd_fw.h"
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


#pragma once

namespace fb::gcn {


// The traced registers: DB_RENDER_CONTROL..DB_DEPTH_SLICE (with the screen scissor), the window offset and scissor,
// the generic and viewport 0 scissors, viewport 0, DB_DEPTH_CONTROL..DB_SHADER_CONTROL, PA_SC_AA_CONFIG,
// CB_COLOR0_BASE..CB_COLOR0_FMASK_SLICE
constexpr uint32_t kTraceRanges[7][2] = {{0x28000u, 0x2805Cu}, {0x28200u, 0x2820Cu}, {0x28240u, 0x28254u}, {0x2843Cu, 0x28450u},
                                         {0x28800u, 0x2880Cu}, {0x28BE0u, 0x28BE0u}, {0x28C60u, 0x28C8Cu}};
constexpr uint32_t kTraceDraws = 12u;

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

// --- DCE6 / DCE8 / DCE10-11 Display / KMS, VBlank, HW Cursor, and I2C EDID ---
struct GcnDdcCtx {
    const GcnDev* dev;
    uintptr_t     base_reg;
};

extern GcnDev g_gcn;
extern const i2c::BitBangOps kGcnDdcOps;

uintptr_t gcn_dma_va_base();
void gcn_hdp_flush(const GcnDev* d);
uint8_t* gcn_dma_alloc(GcnDev* d, uint32_t pages, uint64_t* bus, uint32_t* handle);
void gcn_dma_free(GcnDev* d, uint32_t handle);
void gcn_clear_vram(GcnDev* d, uint32_t vram_off, uint32_t pitch_px, uint32_t width, uint32_t height);
void gcn_build_vs(GcnDev* d, uint32_t pool_off, uint32_t tex_count);
void gcn_build_solid_ps(GcnDev* d, uint32_t pool_off);
void gcn_build_blit2d_ps(GcnDev* d, uint32_t pool_off);
void gcn_init_base_shaders(GcnDev* d);
uint32_t gcn_compile_dyn_ps(GcnDev* d, uint32_t tex_count, uint32_t tex1_flags, bool* out_uploaded);
void gcn_ring_emit(GcnDev* d, uint32_t dw);
uint32_t trace_count();
void gcn_trace_ring(GcnDev* d);
size_t gcn_trace_str(const GcnDev* d, gpu::Vec<char>& out);
void gcn_ring_commit(GcnDev* d);
void gcn_hw_flush(FbDev* self);
void gcn_invalidate_cache(GcnDev* d);
void gcn_emit_cache_sync(GcnDev* d, uint32_t coher_cntl, uint32_t size_256b,
                         uint64_t base_mc);
void gcn_emit_prim_type(GcnDev* d, uint32_t prim);
const char* gcn_chip_fw_prefix(uint16_t dev_id);
void gcn_log_cons(abi::IoRing& ring, const char* msg, size_t len);
bool gcn_load_fw_blob(const amd::FirmwareReader& reader, const char* chip, const char* part,
                      GcnFwBlob* out, bool optional = false);
uint32_t gcn_gb_addr_config(const GcnDev* d);
uint32_t gcn_count_cus(const GcnDev* d);
void gcn_raster_config(const GcnDev* d, uint32_t* out_rc0, uint32_t* out_rc1);
void gcn_init_gfx_regs(GcnDev* d);
bool gcn_vi_smu_load_ucode(abi::IoRing& ring, GcnDev* d, const char* chip,
                           uint16_t dev_id, uint8_t pci_rev,
                           const amd::FirmwareReader& reader,
                           const GcnFwBlob& pfp, const GcnFwBlob& ce, const GcnFwBlob& me,
                           const GcnFwBlob& rlc, const GcnFwBlob& mec, bool rlc_ok, bool mec_ok);
bool gcn_load_cp_microcode(abi::IoRing& ring, GcnDev* d, uint16_t dev_id, uint8_t pci_rev);
bool gcn_ring_probe_init(abi::IoRing& ring, GcnDev* d, uint16_t dev_id, uint8_t pci_rev);
void gcn_hw_status(FbDev* self, gpu::Vec<char>& out);
bool gcn_hw_work(FbDev* self, uint32_t n, GpuWork& w);
bool gcn_ring_wait_space(GcnDev* d, uint32_t dwords);
void gcn_ih_drain(GcnDev* d);
void gcn_ih_init(GcnDev* d);
uint64_t gcn_clock_us(const GcnDev* d);
void gcn_still_working(const GcnDev* d);
void gcn_wait_idle(FbDev* self);
void gcn_ddc_set_lines(void* ctx, bool sda_hi, bool scl_hi);
bool gcn_ddc_get_sda(void* ctx);
bool gcn_ddc_get_scl(void* ctx);
bool gcn_probe_edid(const GcnDev* d, EdidModeInfo* out);
void gcn_wait_vblank(const GcnDev* d);
uintptr_t gcn_pipe_offset(const GcnDev* d, uint32_t pipe);
void gcn_vga_off(GcnDev* d);
void gcn_detect_active_pipe(GcnDev* d);
bool gcn_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t bpp);
bool gcn_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync);
bool gcn_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y);
bool gcn_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible);
void gcn_reserve_vb(GcnDev* d, uint32_t bytes);
uint64_t gcn_alloc_vb(GcnDev* d, uint32_t bytes, volatile uint32_t** out_cpu);
uint32_t gcn_map_cmp(uint32_t f);
uint32_t gcn_map_stencil_op(uint32_t op);
uint32_t gcn_map_tex_fmt(uint8_t fmt);
void gcn_emit_static_init(GcnDev* d);
void gcn_emit_cb_surface(GcnDev* d, uint32_t dst_vram_off, uint32_t pitch_px, uint32_t height_px);
void gcn_emit_vb_user_data(GcnDev* d, uint64_t vb_mc, uint32_t vb_bytes, uint32_t stride);
bool gcn_fill_tex_desc(GcnDev* d, uint32_t unit, uint32_t tex_vram_off,
                       uint32_t tex_w, uint32_t tex_h, bool linear,
                       bool clamp_u, bool clamp_v, bool mirror_u, bool mirror_v, bool mipmap,
                       volatile uint32_t* dst12);
void gcn_emit_shader_pgm(GcnDev* d, uint32_t lo_reg, uint64_t pgm_mc,
                         uint32_t rsrc1, uint32_t rsrc2);
void gcn_emit_draw(GcnDev* d, uint32_t prim_type, uint32_t vtx_count);
void gcn_emit_3d_state(GcnDev* d, uint32_t dst_vram_off, uint32_t pitch_px,
                       uint32_t z_vram_off, bool z_write, uint32_t tex_count,
                       uint32_t tex0_off, uint32_t tex0_w, uint32_t tex0_h,
                       uint32_t tex1_off, uint32_t tex1_w, uint32_t tex1_h,
                       uint32_t tex1_flags, uint64_t vb_mc, uint32_t vb_bytes, uint32_t stride);
bool gcn_emit_dma_copy(GcnDev* d, uint64_t dst_mc, uint64_t src_mc, uint32_t bytes);
bool gcn_emit_dma_fill(GcnDev* d, uint64_t dst_mc, uint32_t data32, uint32_t bytes);
bool fill_rect_2d(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                      uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb);
bool blit_2d_do(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px,
                    uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h);
bool blit_2d(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px,
                    uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h);
bool gcn_hw_fill_rect(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                      uint32_t rgb);
bool gcn_hw_blit_2d(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px, uint32_t dx, uint32_t dy,
                    uint32_t sx, uint32_t sy, uint32_t w, uint32_t h);
bool mono_1bpp(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
               uint32_t fg_rgb, uint32_t bg_rgb, const uint8_t* bits, size_t bits_len);
bool gcn_hw_blit_mono1bpp(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px, uint32_t x, uint32_t y, uint32_t w,
                          uint32_t h, uint32_t fg_rgb, uint32_t bg_rgb, const uint8_t* bits, size_t bits_len);
bool gcn_hw_clear_z16(FbDev* self, uint32_t z_vram_off, uint32_t pitch_px,
                      uint32_t w, uint32_t h, uint16_t z16);
bool gcn_hw_clear_z24s8(FbDev* self, uint32_t z_vram_off, uint32_t pitch_px,
                        uint32_t w, uint32_t h, uint32_t z24_s8, uint32_t clear_mask);
void gcn_hw_set_3d_state(FbDev* self, uint32_t state_flags,
                         uint32_t sx, uint32_t sy, uint32_t sw, uint32_t sh);
void gcn_hw_set_alpha_func(FbDev* self, uint32_t func, uint8_t ref8);
void gcn_hw_set_fog(FbDev* self, bool enabled, uint32_t rgb);
void gcn_hw_set_stencil(FbDev* self, uint32_t func, uint8_t ref, uint8_t mask, uint8_t writemask,
                        uint32_t sfail, uint32_t zfail, uint32_t zpass);
void gcn_hw_set_z_format(FbDev* self, bool z24s8);
void gcn_hw_set_tex_meta(FbDev* self, uint32_t unit, uint8_t fmt,
                         uint8_t mip_levels, const uint32_t* mip_off);
bool gcn_hw_draw_gouraud_tri(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                             uint32_t z_vram_off, bool z_write,
                             int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0,
                             int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1,
                             int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2);
bool gcn_hw_draw_tex_tri(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                         uint32_t z_vram_off, bool z_write,
                         uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                         int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0, int32_t u0, int32_t v0, int32_t q0,
                         int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1, int32_t u1, int32_t v1, int32_t q1,
                         int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2, int32_t u2, int32_t v2, int32_t q2);
bool gcn_hw_draw_tex_tris(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                          uint32_t z_vram_off, bool z_write,
                          uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                          const abi::GpuTexVertex3dZ* verts, uint32_t tri_count);
bool gcn_hw_draw_dual_tex_tris(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                               uint32_t z_vram_off, bool z_write,
                               uint32_t tex0_vram_off, uint32_t tex0_w, uint32_t tex0_h,
                               uint32_t tex1_vram_off, uint32_t tex1_w, uint32_t tex1_h,
                               uint32_t tex1_flags,
                               const abi::GpuDualTexVertex3dZ* verts, uint32_t tri_count);
bool gcn_hw_draw_tex_tris_f(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                            uint32_t z_vram_off, bool z_write,
                            uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                            const abi::GpuWarpVtx1F* verts, uint32_t tri_count);
bool gcn_hw_draw_dual_tex_tris_f(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                                 uint32_t z_vram_off, bool z_write,
                                 uint32_t tex0_vram_off, uint32_t tex0_w, uint32_t tex0_h,
                                 uint32_t tex1_vram_off, uint32_t tex1_w, uint32_t tex1_h,
                                 uint32_t tex1_flags,
                                 const abi::GpuWarpVtx2F* verts, uint32_t tri_count);
bool gcn_hw_upload_tex(FbDev* self, uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                       uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                       const uint32_t* pixels);
bool gcn_hw_upload_tex16(FbDev* self, uint32_t tex_vram_off, uint32_t tex_stride, uint32_t tex_h,
                         uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                         const uint16_t* pixels);
bool gcn_map_tgsi_vgpr(const TgsiReg& reg, uint8_t* out_base);
bool gcn_hw_create_shader(FbDev* self, uint32_t shader_id, uint32_t stage,
                          const char* tgsi, size_t len);
bool gcn_hw_bind_shader(FbDev* self, uint32_t stage, uint32_t shader_id);
const char* gcn_chip_name(uint16_t did, GcnGen* out_gen);


inline uint32_t r32(const GcnDev* d, uintptr_t reg) { return mmio_r32(d->mmio, reg); }
inline void     w32(const GcnDev* d, uintptr_t reg, uint32_t v) { mmio_w32(d->mmio, reg, v); }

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

} // namespace fb::gcn
