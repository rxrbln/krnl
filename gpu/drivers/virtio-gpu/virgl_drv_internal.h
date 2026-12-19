// VirtIO-GPU 2D/3D VirGL and hardware cursor driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/cursor.h"
#include "core/ir/ir.h"
#include "core/util/format.h"
#include "core/util/wait.h"
#include "drivers/fb_drv.h"
#include "drivers/virtio-gpu/virgl_internal.h"

// Native VirtIO-GPU 3D (VirGL) Driver for QEMU virtio-gpu-gl-pci / virtio-vga-gl.
// Implements VirtIO 1.0 modern PCI transport, VirGL context & 3D resources,
// TGSI vertex/fragment shaders (Gouraud + perspective-correct textured + 16-bit Z),
// batched VBO submission, and host-accelerated scanout presentation.


#pragma once

namespace fb::virgl_drv {


constexpr uint16_t kVringDescFNext  = 1u;
constexpr uint16_t kVringDescFWrite = 2u;

// VirtIO-GPU feature bits & commands (linux/virtio_gpu.h)
constexpr uint32_t kVgpuFeatVirgl = 1u << 0;
constexpr uint32_t kVgpuFeatEdid  = 1u << 1;

constexpr uint32_t kVgpuCmdGetDisplayInfo       = 0x0100u;
constexpr uint32_t kVgpuCmdResourceCreate2d     = 0x0101u;
constexpr uint32_t kVgpuCmdResourceUnref        = 0x0102u;
constexpr uint32_t kVgpuCmdSetScanout           = 0x0103u;
constexpr uint32_t kVgpuCmdResourceFlush        = 0x0104u;
constexpr uint32_t kVgpuCmdTransferToHost2d     = 0x0105u;
constexpr uint32_t kVgpuCmdResourceAttachBack   = 0x0106u;
constexpr uint32_t kVgpuCmdGetEdid              = 0x010Au;
constexpr uint32_t kVgpuCmdCtxCreate            = 0x0200u;
constexpr uint32_t kVgpuCmdCtxAttachResource    = 0x0202u;
constexpr uint32_t kVgpuCmdCtxDetachResource    = 0x0203u;
constexpr uint32_t kVgpuCmdResourceCreate3d     = 0x0204u;
constexpr uint32_t kVgpuCmdTransferFromHost3d   = 0x0206u;
constexpr uint32_t kVgpuCmdSubmit3d             = 0x0207u;
constexpr uint32_t kVgpuCmdUpdateCursor         = 0x0300u;
constexpr uint32_t kVgpuCmdMoveCursor           = 0x0301u;
constexpr uint32_t kVgpuFmtB8G8R8A8Unorm2d      = 1u;

constexpr uint32_t kVgpuRespOkNoData      = 0x1100u;
constexpr uint32_t kVgpuRespOkDisplayInfo = 0x1101u;
constexpr uint32_t kVgpuRespOkEdid        = 0x1104u;
constexpr uint32_t kVgpuResFlagY0Top      = 1u << 0;

// VirGL object types & commands (virgl_protocol.h / virgl_hw.h)
constexpr uint32_t kVirglObjBlend          = 1u;
constexpr uint32_t kVirglObjRasterizer     = 2u;
constexpr uint32_t kVirglObjDsa            = 3u;
constexpr uint32_t kVirglObjShader         = 4u;
constexpr uint32_t kVirglObjVertexElements = 5u;
constexpr uint32_t kVirglObjSamplerView    = 6u;
constexpr uint32_t kVirglObjSamplerState   = 7u;
constexpr uint32_t kVirglObjSurface        = 8u;

constexpr uint32_t kVirglCcmdCreateObject        = 1u;
constexpr uint32_t kVirglCcmdBindObject          = 2u;
constexpr uint32_t kVirglCcmdDestroyObject       = 3u;
constexpr uint32_t kVirglCcmdSetViewportState    = 4u;
constexpr uint32_t kVirglCcmdSetFramebufferState = 5u;
constexpr uint32_t kVirglCcmdSetVertexBuffers    = 6u;
constexpr uint32_t kVirglCcmdClear               = 7u;
constexpr uint32_t kVirglCcmdDrawVbo             = 8u;
constexpr uint32_t kVirglCcmdResourceInlineWrite = 9u;
constexpr uint32_t kVirglCcmdSetSamplerViews     = 10u;
constexpr uint32_t kVirglCcmdSetConstantBuffer   = 12u;
constexpr uint32_t kVirglCcmdSetStencilRef       = 13u;
constexpr uint32_t kVirglCcmdSetScissorState     = 15u;
constexpr uint32_t kVirglCcmdBlit                = 16u;
constexpr uint32_t kVirglCcmdBindSamplerStates   = 18u;
constexpr uint32_t kVirglCcmdBindShader          = 31u;

constexpr uint32_t kVirglFmtB8G8R8A8Unorm     = gpu::core::format_info(gpu::core::PixelFormat::kB8G8R8A8Unorm).virgl_fmt;
constexpr uint32_t kVirglFmtB8G8R8X8Unorm     = gpu::core::format_info(gpu::core::PixelFormat::kB8G8R8X8Unorm).virgl_fmt;
constexpr uint32_t kVirglFmtZ24S8Unorm        = 20u; // VIRGL_FORMAT_S8_UINT_Z24_UNORM
constexpr uint32_t kVirglFmtR32G32B32A32Float = gpu::core::format_info(gpu::core::PixelFormat::kR32G32B32A32Float).virgl_fmt;
constexpr uint32_t kVirglFmtR8Unorm           = gpu::core::format_info(gpu::core::PixelFormat::kR8Unorm).virgl_fmt;

constexpr uint32_t kVirglBindDepthStencil  = 1u << 0;
constexpr uint32_t kVirglBindRenderTarget  = 1u << 1;
constexpr uint32_t kVirglBindSamplerView   = 1u << 3;
constexpr uint32_t kVirglBindVertexBuffer  = 1u << 4;
constexpr uint32_t kVirglBindDisplayTarget = 1u << 7;
constexpr uint32_t kVirglBindScanout       = 1u << 18;

constexpr uint32_t kPipeBuffer        = 0u;
constexpr uint32_t kPipeTexture2d     = 2u;
constexpr uint32_t kPipePrimTriangles = 4u;
constexpr uint32_t kPipeShaderVertex  = 0u;
constexpr uint32_t kPipeShaderFrag    = 1u;
constexpr uint32_t kPipeFuncLess      = 1u;
constexpr uint32_t kPipeClearDepth    = 1u << 0;
constexpr uint32_t kPipeClearStencil  = 1u << 1;
constexpr uint32_t kPipeClearColor0   = 1u << 2;

constexpr uint32_t kCtxId        = 1u;
constexpr uint32_t kResFront     = 1u;
constexpr uint32_t kResBack      = 2u;
constexpr uint32_t kResDepth     = 3u;
constexpr uint32_t kResVbo       = 4u;
constexpr uint32_t kResCursor    = 5u;
constexpr uint32_t kResBlitTmp   = 6u;

constexpr uint32_t kSurfFront         = 1u;
constexpr uint32_t kSurfBack          = 2u;
constexpr uint32_t kSurfDepth         = 3u;
constexpr uint32_t kObjBlend          = 4u;
constexpr uint32_t kObjRs             = 5u;
constexpr uint32_t kObjDsaNoZ         = 6u;
constexpr uint32_t kObjDsaDyn         = 7u;
constexpr uint32_t kObjBlendNoColor   = 8u;
constexpr uint32_t kObjVe             = 9u;
constexpr uint32_t kObjVs             = 10u;
constexpr uint32_t kObjFsGouraud      = 11u;
constexpr uint32_t kObjFsTex          = 12u;
constexpr uint32_t kObjFsTexAdd       = 13u;
constexpr uint32_t kObjFsTexMod2x     = 14u;
constexpr uint32_t kObjBlendAlpha     = 15u;
constexpr uint32_t kObjBlendAdd       = 16u;
constexpr uint32_t kObjRsScissor      = 17u;
constexpr uint32_t kObjBlendMul       = 18u;
constexpr uint32_t kObjFsDualMod      = 19u;
constexpr uint32_t kObjFsDualMod2x    = 20u;
constexpr uint32_t kObjBlendMul2x     = 21u;
constexpr uint32_t kObjFsDualAdd      = 22u;
constexpr uint32_t kObjFsDualDecal    = 23u;
constexpr uint32_t kObjSampBase       = 24u; // 8 sampler states: [24..31] = (clampU | clampV<<1 | linear<<2)
constexpr uint32_t kObjUserShaderBase = 32u;
constexpr uint32_t kMaxUserShaders    = 16u;
constexpr uint32_t kObjFsTexFog       = 48u;
constexpr uint32_t kObjFsTexAddFog    = 49u;
constexpr uint32_t kObjFsTexMod2xFog  = 50u;
constexpr uint32_t kObjFsDualModFog   = 51u;
constexpr uint32_t kObjFsDualMod2xFog = 52u;
constexpr uint32_t kObjFsDualAddFog   = 53u;
constexpr uint32_t kObjFsDualDecalFog = 54u;

constexpr uint32_t kVboMaxVerts  = 144u; // 48 triangles per batch (144 * 64 = 9216 bytes)

struct VirtqDesc {
    uint64_t addr;
    uint32_t len;
    uint16_t flags;
    uint16_t next;
};

struct VirtqUsedElem {
    uint32_t id;
    uint32_t len;
};

struct VgpuCtrlHdr {
    uint32_t type;
    uint32_t flags;
    uint64_t fence_id;
    uint32_t ctx_id;
    uint8_t  ring_idx;
    uint8_t  pad[3];
};

struct VgpuRect {
    uint32_t x, y, width, height;
};

struct VgpuDisplayOne {
    VgpuRect r;
    uint32_t enabled, flags;
};

struct VgpuRespDisplayInfo {
    VgpuCtrlHdr    hdr;
    VgpuDisplayOne pmodes[16];
};

struct VgpuGetEdid {
    VgpuCtrlHdr hdr;
    uint32_t    scanout, padding;
};

struct VgpuRespEdid {
    VgpuCtrlHdr hdr;
    uint32_t    size, padding;
    uint8_t     edid[1024];
};

struct VgpuSetScanout {
    VgpuCtrlHdr hdr;
    VgpuRect    r;
    uint32_t    scanout_id, resource_id;
};

struct VgpuResourceFlush {
    VgpuCtrlHdr hdr;
    VgpuRect    r;
    uint32_t    resource_id, pad;
};

struct VgpuCtxCreate {
    VgpuCtrlHdr hdr;
    uint32_t    nlen, context_init;
    char        debug_name[64];
};

struct VgpuCtxResource {
    VgpuCtrlHdr hdr;
    uint32_t    resource_id, pad;
};

struct VgpuResourceUnref {
    VgpuCtrlHdr hdr;
    uint32_t    resource_id, pad;
};

struct VgpuResourceCreate3d {
    VgpuCtrlHdr hdr;
    uint32_t    resource_id, target, format, bind;
    uint32_t    width, height, depth, array_size;
    uint32_t    last_level, nr_samples, flags, pad;
};

struct VgpuCmdSubmit3d {
    VgpuCtrlHdr hdr;
    uint32_t    size, pad;
};

struct VgpuResourceCreate2d {
    VgpuCtrlHdr hdr;
    uint32_t    resource_id, format, width, height;
};

struct VgpuMemEntry {
    uint64_t addr;
    uint32_t length, padding;
};

struct VgpuResourceAttachBacking {
    VgpuCtrlHdr  hdr;
    uint32_t     resource_id, nr_entries;
    VgpuMemEntry entry;
};

struct VgpuTransferToHost2d {
    VgpuCtrlHdr hdr;
    VgpuRect    r;
    uint64_t    offset;
    uint32_t    resource_id, padding;
};

struct VgpuTransferHost3d {
    VgpuCtrlHdr hdr;
    uint32_t x, y, z, width, height, depth;
    uint64_t offset;
    uint32_t resource_id, level, stride, layer_stride;
};

struct VgpuCursorPos {
    uint32_t scanout_id, x, y, padding;
};

struct VgpuUpdateCursor {
    VgpuCtrlHdr   hdr;
    VgpuCursorPos pos;
    uint32_t      resource_id, hot_x, hot_y, padding;
};

struct VirglVertex {
    float x, y, z, w;
    float r, g, b, a;
    float u, v, s2, s3;
    float sr, sg, sb, fog;
};
static_assert(sizeof(VirglVertex) == 64, "VirglVertex must be 64 bytes");

struct VirglTexSlot {
    bool     used = false;
    uint32_t vram_off = 0u, w = 0u, h = 0u, res_id = 0u, sview_id = 0u;
};

struct VgpuSys {
    abi::IoRing* ring = nullptr;
    void yield() const { usr::ring_call(*ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 0)); }
    void sleep_ms(uint32_t ms) const { usr::sleep_ms(*ring, ms); }
    uint64_t now_us() const { return usr::clock_us(*ring); }
};

struct VirtioGpuDev {
    FbDev     base;
    VgpuSys   sys;
    bool      silent = false; // a command took longer than the time limit and is not answered yet
    uintptr_t cfg = 0, notify = 0, isr = 0, dma_va = 0;
    uint64_t  dma_pa = 0;
    uint16_t  qsz = 16, avail_idx = 0, last_used_idx = 0;
    // Cursor queue (virtqueue 1) + 64x64 BGRA DMA backing
    uintptr_t cur_notify = 0, cur_dma_va = 0;
    uint64_t  cur_dma_pa = 0;
    uint16_t  cur_qsz = 0, cur_avail_idx = 0;
    bool      cur_res_created = false;
    bool      blit_tmp_created = false;
    bool      res_attached[2]{};
    bool      res_dirty[2]{};
    uint8_t   edid_buf[1024]{};
    uint32_t  edid_len = 0u;
    uint32_t  cur_hot_x = 0, cur_hot_y = 0;
    uint32_t  next_res = virgl::kDynResStart;
    uint32_t  next_obj = virgl::kDynObjStart;
    gpu::Vec<VirglTexSlot>* tex_slots = nullptr;
    uint32_t  bound_sview[2]{};
    uint32_t  bound_samp[2]{};
    uint32_t  bound_cbuf = 0, bound_fs = 0, bound_dsa = 0;
    uint32_t  bound_blend = 0, bound_rs = 0;
    uint32_t  user_fs = 0;
    uint32_t  state_flags = 0u;
    uint32_t  depth_func = kPipeFuncLess;
    uint32_t  alpha_func = 4u; // PIPE_FUNC_GREATER
    uint8_t   alpha_ref = 128u;
    bool      fog_enabled = false;
    bool      fog_cb_dirty = true;
    uint32_t  fog_rgb = 0u;
    uint32_t  stencil_func = 7u, stencil_sfail = 0u, stencil_zfail = 0u, stencil_zpass = 0u;
    uint8_t   stencil_ref = 0u, stencil_mask = 0xFFu, stencil_wmask = 0xFFu;
    bool      dsa_dyn_valid = false;
    uint32_t  dsa_dyn_s0 = 0u, dsa_dyn_s1 = 0u, dsa_dyn_s3 = 0u;
    bool      user_shader_created[kMaxUserShaders]{};
    bool      bound_zbuf = false;
    bool      pipe_state_active = false;

    // Batched VirGL command buffer & vertex buffer
    uint32_t    cb[3072];
    uint32_t    cb_len = 0;
    VirglVertex verts[kVboMaxVerts];
    uint32_t    vtx_cnt = 0;
    uint32_t    batch_cbuf = 0, batch_fs = 0, batch_dsa = 0;
    uint32_t    batch_dsa_s0 = 0u, batch_dsa_s1 = 0u, batch_dsa_s3 = 0u;
    bool        batch_zbuf = false;
};

constexpr uint32_t kOffDesc  = 0x0000u;
constexpr uint32_t kOffAvail = 0x0200u;
constexpr uint32_t kOffUsed  = 0x0300u;
constexpr uint32_t kOffResp  = 0x0400u;
constexpr uint32_t kMaxRespBytes = 0x0800u; // 2 KiB (fits 1056-byte VgpuRespEdid)
constexpr uint32_t kOffCmd   = 0x0C00u;
constexpr uint32_t kMaxCmdBytes = 0x3800u; // 14 KiB

constexpr uint32_t kOffReadback = kOffCmd + kMaxCmdBytes;
constexpr uint32_t kReadbackBytes = 16384u;

// The host may compile shaders or share its CPU with the guest: far beyond any command that still ends
constexpr uint32_t kVgpuTimeoutUs = 10'000'000u;

extern VirtioGpuDev g_vgpu;

uintptr_t vgpu_dma_va_base();
uintptr_t vgpu_cursor_dma_va();
bool vgpu_wait_used(VirtioGpuDev* d, uintptr_t used_va, uint16_t avail);
bool vgpu_drain_ctrlq(VirtioGpuDev* d);
bool vgpu_send_cmd(VirtioGpuDev* d, const void* req, uint32_t req_len, void* resp, uint32_t resp_len);
bool vgpu_submit_cb(VirtioGpuDev* d);
void emit_set_fb(VirtioGpuDev* d, uint32_t csurf, bool with_z);
void emit_bind_fs(VirtioGpuDev* d, uint32_t fs_handle);
void emit_bind_dsa(VirtioGpuDev* d, uint32_t dsa_handle);
void emit_create_shader(VirtioGpuDev* d, uint32_t handle, uint32_t type, const char* tgsi);
void emit_bind_dsa_state(VirtioGpuDev* d, uint32_t s0, uint32_t s1, uint32_t s3);
void build_dsa_words(const VirtioGpuDev* d, bool use_z, bool z_write,
                     uint32_t& out_s0, uint32_t& out_s1, uint32_t& out_s3);
void emit_bind_sviews(VirtioGpuDev* d, uint32_t sv0, uint32_t sv1);
void emit_bind_samps(VirtioGpuDev* d, uint32_t s0, uint32_t s1);
void vgpu_restore_legacy_state(VirtioGpuDev* d);
void vgpu_flush_verts(VirtioGpuDev* d);
bool vgpu_create_res_3d(VirtioGpuDev* d, uint32_t res_id, uint32_t target, uint32_t fmt,
                        uint32_t bind, uint32_t w, uint32_t h, uint32_t flags);
VirglTexSlot* vgpu_find_tex_slot(VirtioGpuDev* d, uint32_t vram_off, uint32_t tw, uint32_t th);
VirglTexSlot* vgpu_ensure_tex_res(VirtioGpuDev* d, uint32_t vram_off, uint32_t tw, uint32_t th);
void vgpu_invalidate_tex_vram(VirtioGpuDev* d, uint32_t vram_off);
VirglTexSlot* vgpu_resolve_tex_slot(VirtioGpuDev* d, uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h);
void vgpu_emit_blit(VirtioGpuDev* d, uint32_t dst_res, uint32_t dst_level, uint32_t dst_fmt,
                    uint32_t dx, uint32_t dy, uint32_t dz, uint32_t dw, uint32_t dh,
                    uint32_t src_res, uint32_t src_level, uint32_t src_fmt,
                    uint32_t sx, uint32_t sy, uint32_t sz, uint32_t sw, uint32_t sh,
                    uint32_t mask, uint32_t filter);
bool vgpu_hw_blit_2d(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px,
                     uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h);
bool vgpu_hw_blit_mono1bpp(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                           uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                           uint32_t fg_rgb, uint32_t bg_rgb,
                           const uint8_t* bits, size_t bits_len);
bool vgpu_hw_fill_rect(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                       uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb);
bool vgpu_hw_clear_z16(FbDev* self, uint32_t /*z_vram_off*/, uint32_t /*pitch_px*/,
                       uint32_t /*w*/, uint32_t /*h*/, uint16_t z16);
bool vgpu_hw_clear_z24s8(FbDev* self, uint32_t /*z_vram_off*/, uint32_t /*pitch_px*/,
                         uint32_t /*w*/, uint32_t /*h*/, uint32_t z24_s8, uint32_t clear_mask);
bool vgpu_hw_upload_tex(FbDev* self, uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                        uint32_t x, uint32_t y, uint32_t w, uint32_t h, const uint32_t* pixels);
bool vgpu_hw_draw_gouraud_tri(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                              uint32_t z_vram_off, bool z_write,
                              int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0,
                              int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1,
                              int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2);
bool vgpu_hw_draw_tex_tri(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                          uint32_t z_vram_off, bool z_write,
                          uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                          int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0, int32_t u0, int32_t v0, int32_t q0,
                          int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1, int32_t u1, int32_t v1, int32_t q1,
                          int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2, int32_t u2, int32_t v2, int32_t q2);
bool vgpu_hw_draw_dual_tex_tris(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                                uint32_t z_vram_off, bool z_write,
                                uint32_t tex0_vram_off, uint32_t tex0_w, uint32_t tex0_h,
                                uint32_t tex1_vram_off, uint32_t tex1_w, uint32_t tex1_h,
                                uint32_t tex1_flags,
                                const abi::GpuDualTexVertex3dZ* verts, uint32_t tri_count);
bool vgpu_hw_draw_tex_tris_f(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                             uint32_t z_vram_off, bool z_write,
                             uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                             const abi::GpuWarpVtx1F* verts, uint32_t tri_count);
bool vgpu_hw_draw_dual_tex_tris_f(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                                  uint32_t z_vram_off, bool z_write,
                                  uint32_t tex0_vram_off, uint32_t tex0_w, uint32_t tex0_h,
                                  uint32_t tex1_vram_off, uint32_t tex1_w, uint32_t tex1_h,
                                  uint32_t tex1_flags,
                                  const abi::GpuWarpVtx2F* verts, uint32_t tri_count);
void vgpu_hw_set_fog(FbDev* self, bool enabled, uint32_t rgb);
void vgpu_hw_set_alpha_func(FbDev* self, uint32_t func, uint8_t ref8);
void vgpu_hw_set_stencil(FbDev* self, uint32_t func, uint8_t ref, uint8_t mask, uint8_t writemask,
                         uint32_t sfail, uint32_t zfail, uint32_t zpass);
void vgpu_hw_set_3d_state(FbDev* self, uint32_t state_flags,
                          uint32_t sx, uint32_t sy, uint32_t sw, uint32_t sh);
bool vgpu_hw_create_shader(FbDev* self, uint32_t shader_id, uint32_t stage,
                           const char* tgsi, size_t len);
bool vgpu_hw_bind_shader(FbDev* self, uint32_t stage, uint32_t shader_id);
bool vgpu_hw_set_scanout(FbDev* self, uint32_t vram_off, bool /*vsync*/);
bool vgpu_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t bpp);
void vgpu_hw_wait_idle(FbDev* self);
bool vgpu_hw_sync_front(FbDev* self, uint32_t vram_off, uint32_t x, uint32_t y, uint32_t w, uint32_t h);
bool vgpu_init_virgl_pipeline(VirtioGpuDev* d);
bool vgpu_send_cursor_cmd(VirtioGpuDev* d, const VgpuUpdateCursor& cmd);
bool vgpu_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y);
bool vgpu_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible);


inline constexpr uint32_t virgl_cmd0(uint32_t cmd, uint32_t obj, uint32_t len) {
    return (cmd & 0xFFu) | ((obj & 0xFFu) << 8) | ((len & 0xFFFFu) << 16);
}

inline uint32_t f32_bits(float v) {
    union { float f; uint32_t u; } x;
    x.f = v;
    return x.u;
}

inline uint8_t  r8(uintptr_t a)  { return *reinterpret_cast<volatile uint8_t*>(a); }
inline uint16_t r16(uintptr_t a) { return abi::le16_to_cpu(*reinterpret_cast<volatile uint16_t*>(a)); }
inline uint32_t r32(uintptr_t a) { return abi::le32_to_cpu(*reinterpret_cast<volatile uint32_t*>(a)); }
inline void w8(uintptr_t a, uint8_t v)   { *reinterpret_cast<volatile uint8_t*>(a) = v; }
inline void w16(uintptr_t a, uint16_t v) { *reinterpret_cast<volatile uint16_t*>(a) = abi::cpu_to_le16(v); }
inline void w32(uintptr_t a, uint32_t v) { *reinterpret_cast<volatile uint32_t*>(a) = abi::cpu_to_le32(v); }
inline void mb() { __atomic_thread_fence(__ATOMIC_SEQ_CST); }

inline void cb_reserve(VirtioGpuDev* d, uint32_t need) {
    if (d->cb_len + need > sizeof(d->cb) / sizeof(d->cb[0])) {
        vgpu_submit_cb(d);
    }
}

inline void cb_push(VirtioGpuDev* d, uint32_t v) {
    if (d->cb_len < sizeof(d->cb) / sizeof(d->cb[0])) d->cb[d->cb_len++] = v;
}

inline uint32_t csurf_for_vram_off(uint32_t vram_off) {
    return (vram_off == 0u) ? kSurfFront : kSurfBack;
}

} // namespace fb::virgl_drv
