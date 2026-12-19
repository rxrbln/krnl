// virtio-gpu: probe and core glue
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "virgl_drv_internal.h"

namespace fb::virgl_drv {


uintptr_t vgpu_dma_va_base() {
#if __SIZEOF_POINTER__ == 8 && !defined(__sparc__)
    return driver_fixed_va(0x00000010001B0000ULL);
#else
    return driver_fixed_va(0x101B0000U);
#endif
}

uintptr_t vgpu_cursor_dma_va() {
#if __SIZEOF_POINTER__ == 8 && !defined(__sparc__)
    return driver_fixed_va(0x00000010001A0000ULL);
#else
    return driver_fixed_va(0x101A0000U);
#endif
}

VirtioGpuDev g_vgpu{};

// Waits until a virtqueue has used all buffers up to `avail`; a silent device is not waited for again
bool vgpu_wait_used(VirtioGpuDev* d, uintptr_t used_va, uint16_t avail) {
    const auto* used = reinterpret_cast<volatile uint16_t*>(used_va + 2u);
    const auto done = [&] {
        mb();
        return abi::le16_to_cpu(*used) == avail;
    };
    d->silent = !gpu::wait_for(d->sys, done, d->silent ? 0u : kVgpuTimeoutUs);
    if (d->silent) d->base.pipe_reason = "no answer from the device";
    return !d->silent;
}

bool vgpu_drain_ctrlq(VirtioGpuDev* d) {
    if (d->last_used_idx == d->avail_idx) return true;
    if (!vgpu_wait_used(d, d->dma_va + kOffUsed, d->avail_idx)) return false;
    d->last_used_idx = d->avail_idx;
    return true;
}

bool vgpu_send_cmd(VirtioGpuDev* d, const void* req, uint32_t req_len, void* resp, uint32_t resp_len) {
    if (req_len > kMaxCmdBytes || resp_len > kMaxRespBytes) return false;
    if (!vgpu_drain_ctrlq(d)) return false;
    auto* cmd_dst = reinterpret_cast<uint8_t*>(d->dma_va + kOffCmd);
    const auto* req_src = reinterpret_cast<const uint8_t*>(req);
    for (uint32_t i = 0; i < req_len; ++i) cmd_dst[i] = req_src[i];
    auto* resp_dst = reinterpret_cast<uint8_t*>(d->dma_va + kOffResp);
    for (uint32_t i = 0; i < resp_len; ++i) resp_dst[i] = 0;

    auto* desc = reinterpret_cast<volatile VirtqDesc*>(d->dma_va + kOffDesc);
    desc[0].addr  = abi::cpu_to_le64(d->dma_pa + kOffCmd);
    desc[0].len   = abi::cpu_to_le32(req_len);
    desc[0].flags = abi::cpu_to_le16(kVringDescFNext);
    desc[0].next  = abi::cpu_to_le16(1u);

    desc[1].addr  = abi::cpu_to_le64(d->dma_pa + kOffResp);
    desc[1].len   = abi::cpu_to_le32(resp_len);
    desc[1].flags = abi::cpu_to_le16(kVringDescFWrite);
    desc[1].next  = 0;

    auto* avail_idx_ptr = reinterpret_cast<volatile uint16_t*>(d->dma_va + kOffAvail + 2u);
    auto* avail_ring    = reinterpret_cast<volatile uint16_t*>(d->dma_va + kOffAvail + 4u);

    avail_ring[d->avail_idx % d->qsz] = 0;
    ++d->avail_idx;
    mb();
    *avail_idx_ptr = abi::cpu_to_le16(d->avail_idx);
    mb();
    w16(d->notify, 0);

    if (!vgpu_drain_ctrlq(d)) return false;
    auto* out = reinterpret_cast<uint8_t*>(resp);
    for (uint32_t i = 0; resp && i < resp_len; ++i) out[i] = resp_dst[i];
    return true;
}

bool vgpu_submit_cb(VirtioGpuDev* d) {
    if (d->cb_len == 0) return true;
    const uint32_t payload_bytes = d->cb_len * 4u;
    const uint32_t total_bytes = static_cast<uint32_t>(sizeof(VgpuCmdSubmit3d)) + payload_bytes;
    if (total_bytes > kMaxCmdBytes) {
        d->cb_len = 0;
        return false;
    }
    if (!vgpu_drain_ctrlq(d)) {
        d->cb_len = 0;
        return false;
    }

    auto* hdr = reinterpret_cast<VgpuCmdSubmit3d*>(d->dma_va + kOffCmd);
    *hdr = VgpuCmdSubmit3d{};
    hdr->hdr.type   = abi::cpu_to_le32(kVgpuCmdSubmit3d);
    hdr->hdr.ctx_id = abi::cpu_to_le32(kCtxId);
    hdr->size       = abi::cpu_to_le32(payload_bytes);

    auto* dst = reinterpret_cast<uint32_t*>(d->dma_va + kOffCmd + sizeof(VgpuCmdSubmit3d));
    for (uint32_t i = 0; i < d->cb_len; ++i) dst[i] = abi::cpu_to_le32(d->cb[i]);
    d->cb_len = 0;

    auto* resp_dst = reinterpret_cast<uint8_t*>(d->dma_va + kOffResp);
    for (uint32_t i = 0; i < sizeof(VgpuCtrlHdr); ++i) resp_dst[i] = 0;

    auto* desc = reinterpret_cast<volatile VirtqDesc*>(d->dma_va + kOffDesc);
    desc[0].addr  = abi::cpu_to_le64(d->dma_pa + kOffCmd);
    desc[0].len   = abi::cpu_to_le32(total_bytes);
    desc[0].flags = abi::cpu_to_le16(kVringDescFNext);
    desc[0].next  = abi::cpu_to_le16(1u);

    desc[1].addr  = abi::cpu_to_le64(d->dma_pa + kOffResp);
    desc[1].len   = abi::cpu_to_le32(sizeof(VgpuCtrlHdr));
    desc[1].flags = abi::cpu_to_le16(kVringDescFWrite);
    desc[1].next  = 0;

    auto* avail_idx_ptr = reinterpret_cast<volatile uint16_t*>(d->dma_va + kOffAvail + 2u);
    auto* avail_ring    = reinterpret_cast<volatile uint16_t*>(d->dma_va + kOffAvail + 4u);

    avail_ring[d->avail_idx % d->qsz] = 0;
    ++d->avail_idx;
    mb();
    *avail_idx_ptr = abi::cpu_to_le16(d->avail_idx);
    mb();
    w16(d->notify, 0);

    if (!vgpu_drain_ctrlq(d)) return false;
    return abi::le32_to_cpu(reinterpret_cast<const VgpuCtrlHdr*>(resp_dst)->type) == kVgpuRespOkNoData;
}

void emit_set_fb(VirtioGpuDev* d, uint32_t csurf, bool with_z) {
    if (d->bound_cbuf == csurf && d->bound_zbuf == with_z) return;
    cb_reserve(d, 4u);
    cb_push(d, virgl_cmd0(kVirglCcmdSetFramebufferState, 0u, 3u));
    cb_push(d, 1u); // nr_cbufs
    cb_push(d, with_z ? kSurfDepth : 0u);
    cb_push(d, csurf);
    d->bound_cbuf = csurf;
    d->bound_zbuf = with_z;
    d->res_dirty[(csurf == kSurfBack) ? 1u : 0u] = true;
}

void emit_bind_fs(VirtioGpuDev* d, uint32_t fs_handle) {
    if (d->bound_fs == fs_handle) return;
    cb_reserve(d, 3u);
    cb_push(d, virgl_cmd0(kVirglCcmdBindShader, 0u, 2u));
    cb_push(d, fs_handle);
    cb_push(d, kPipeShaderFrag);
    d->bound_fs = fs_handle;
}

void emit_bind_dsa(VirtioGpuDev* d, uint32_t dsa_handle) {
    if (d->bound_dsa == dsa_handle) return;
    cb_reserve(d, 2u);
    cb_push(d, virgl_cmd0(kVirglCcmdBindObject, kVirglObjDsa, 1u));
    cb_push(d, dsa_handle);
    d->bound_dsa = dsa_handle;
}

void emit_create_shader(VirtioGpuDev* d, uint32_t handle, uint32_t type, const char* tgsi) {
    uint32_t slen = 0;
    while (tgsi[slen] != '\0') ++slen;
    ++slen; // include NUL terminator
    const uint32_t str_dwords = (slen + 3u) / 4u;
    const uint32_t pkt_len = 5u + str_dwords;
    cb_reserve(d, pkt_len + 1u);
    cb_push(d, virgl_cmd0(kVirglCcmdCreateObject, kVirglObjShader, pkt_len));
    cb_push(d, handle);
    cb_push(d, type);
    cb_push(d, slen); // VIRGL_OBJ_SHADER_OFFSET_VAL(slen)
    cb_push(d, (slen < 256u) ? 256u : slen);  // num_tokens (virglrenderer allocates this many tgsi_tokens)
    cb_push(d, 0u);   // so_num_outputs = 0
    for (uint32_t i = 0; i < str_dwords; ++i) {
        uint32_t w = 0;
        for (uint32_t b = 0; b < 4u; ++b) {
            const uint32_t idx = i * 4u + b;
            const uint8_t ch = (idx < slen) ? static_cast<uint8_t>(tgsi[idx]) : 0u;
            w |= static_cast<uint32_t>(ch) << (b * 8u);
        }
        cb_push(d, w);
    }
}

void emit_bind_dsa_state(VirtioGpuDev* d, uint32_t s0, uint32_t s1, uint32_t s3) {
    if (s0 == 0u && s1 == 0u) {
        emit_bind_dsa(d, kObjDsaNoZ);
        return;
    }
    if (!d->dsa_dyn_valid || d->dsa_dyn_s0 != s0 || d->dsa_dyn_s1 != s1 || d->dsa_dyn_s3 != s3) {
        if (d->dsa_dyn_valid) {
            if (d->bound_dsa == kObjDsaDyn) emit_bind_dsa(d, kObjDsaNoZ);
            cb_reserve(d, 2u);
            cb_push(d, virgl_cmd0(kVirglCcmdDestroyObject, kVirglObjDsa, 1u));
            cb_push(d, kObjDsaDyn);
        }
        cb_reserve(d, 6u);
        cb_push(d, virgl_cmd0(kVirglCcmdCreateObject, kVirglObjDsa, 5u));
        cb_push(d, kObjDsaDyn);
        cb_push(d, s0);
        cb_push(d, s1);
        cb_push(d, s1); // S2 (apply same stencil state to back face regardless of winding)
        cb_push(d, s3); // S3 (alpha ref float)
        d->dsa_dyn_valid = true;
        d->dsa_dyn_s0 = s0;
        d->dsa_dyn_s1 = s1;
        d->dsa_dyn_s3 = s3;
    }
    emit_bind_dsa(d, kObjDsaDyn);
}

void build_dsa_words(const VirtioGpuDev* d, bool use_z, bool z_write,
                     uint32_t& out_s0, uint32_t& out_s1, uint32_t& out_s3) {
    uint32_t s0 = 0u;
    if (use_z) {
        s0 |= 1u | (z_write ? 2u : 0u) | ((d->depth_func & 7u) << 2);
    }
    if ((d->state_flags & (1u << 6)) != 0u) { // k3dStateAlphaTest
        s0 |= (1u << 8) | ((d->alpha_func & 7u) << 9);
    }
    uint32_t s1 = 0u;
    if ((d->state_flags & (1u << 24)) != 0u) { // k3dStateStencilTest
        auto map_op = [](uint32_t op) -> uint32_t {
            return (op == 5u) ? 7u : (op & 7u); // INVERT=5 -> PIPE_STENCIL_OP_INVERT=7
        };
        s1 = 1u |
             ((d->stencil_func & 7u) << 1) |
             (map_op(d->stencil_sfail) << 4) |
             (map_op(d->stencil_zpass) << 7) |
             (map_op(d->stencil_zfail) << 10) |
             (static_cast<uint32_t>(d->stencil_mask) << 13) |
             (static_cast<uint32_t>(d->stencil_wmask) << 21);
    }
    out_s0 = s0;
    out_s1 = s1;
    out_s3 = f32_bits(static_cast<float>(d->alpha_ref) / 255.0f);
}

void emit_bind_sviews(VirtioGpuDev* d, uint32_t sv0, uint32_t sv1) {
    if (d->bound_sview[0] == sv0 && d->bound_sview[1] == sv1) return;
    const uint32_t cnt = (sv1 != 0u) ? 2u : 1u;
    cb_reserve(d, 3u + cnt);
    cb_push(d, virgl_cmd0(kVirglCcmdSetSamplerViews, 0u, 2u + cnt));
    cb_push(d, kPipeShaderFrag);
    cb_push(d, 0u);
    cb_push(d, sv0);
    if (cnt == 2u) cb_push(d, sv1);
    d->bound_sview[0] = sv0;
    d->bound_sview[1] = sv1;
}

void emit_bind_samps(VirtioGpuDev* d, uint32_t s0, uint32_t s1) {
    if (d->bound_samp[0] == s0 && d->bound_samp[1] == s1) return;
    cb_reserve(d, 5u);
    cb_push(d, virgl_cmd0(kVirglCcmdBindSamplerStates, 0u, 4u));
    cb_push(d, kPipeShaderFrag);
    cb_push(d, 0u);
    cb_push(d, s0);
    cb_push(d, s1);
    d->bound_samp[0] = s0;
    d->bound_samp[1] = s1;
}

void vgpu_restore_legacy_state(VirtioGpuDev* d) {
    if (!d->pipe_state_active) return;
    d->pipe_state_active = false;
    const uint32_t W = d->base.width, H = d->base.height;
    cb_reserve(d, 20u);
    cb_push(d, virgl_cmd0(kVirglCcmdBindShader, 0u, 2u));
    cb_push(d, kObjVs);
    cb_push(d, kPipeShaderVertex);
    cb_push(d, virgl_cmd0(kVirglCcmdBindObject, kVirglObjVertexElements, 1u));
    cb_push(d, kObjVe);
    cb_push(d, virgl_cmd0(kVirglCcmdSetVertexBuffers, 0u, 3u));
    cb_push(d, static_cast<uint32_t>(sizeof(VirglVertex)));
    cb_push(d, 0u);
    cb_push(d, kResVbo);
    cb_push(d, virgl_cmd0(kVirglCcmdSetViewportState, 0u, 7u));
    cb_push(d, 0u);
    cb_push(d, f32_bits(static_cast<float>(W) * 0.5f));
    cb_push(d, f32_bits(static_cast<float>(H) * -0.5f));
    cb_push(d, f32_bits(1.0f));
    cb_push(d, f32_bits(static_cast<float>(W) * 0.5f));
    cb_push(d, f32_bits(static_cast<float>(H) * 0.5f));
    cb_push(d, f32_bits(0.0f));
    d->bound_cbuf = 0u;
    d->bound_zbuf = false;
    d->bound_fs   = 0u;
    d->bound_dsa  = 0u;
    d->bound_blend = 0u;
    d->bound_rs    = 0u;
    d->bound_sview[0] = d->bound_sview[1] = 0u;
    d->bound_samp[0]  = d->bound_samp[1]  = 0u;
    d->fog_cb_dirty   = true;
}

void vgpu_flush_verts(VirtioGpuDev* d) {
    if (d->vtx_cnt == 0) return;
    vgpu_restore_legacy_state(d);
    emit_set_fb(d, d->batch_cbuf, d->batch_zbuf);
    emit_bind_fs(d, d->batch_fs);
    emit_bind_dsa_state(d, d->batch_dsa_s0, d->batch_dsa_s1, d->batch_dsa_s3);
    if (d->fog_enabled && d->fog_cb_dirty) {
        cb_reserve(d, 7u);
        cb_push(d, virgl_cmd0(kVirglCcmdSetConstantBuffer, 0u, 6u));
        cb_push(d, kPipeShaderFrag);
        cb_push(d, 0u);
        cb_push(d, f32_bits(static_cast<float>((d->fog_rgb >> 16) & 0xFFu) / 255.0f));
        cb_push(d, f32_bits(static_cast<float>((d->fog_rgb >> 8) & 0xFFu) / 255.0f));
        cb_push(d, f32_bits(static_cast<float>(d->fog_rgb & 0xFFu) / 255.0f));
        cb_push(d, f32_bits(1.0f));
        d->fog_cb_dirty = false;
    }

    const uint32_t vbytes = d->vtx_cnt * static_cast<uint32_t>(sizeof(VirglVertex));
    const uint32_t vdwords = vbytes / 4u;

    // Upload vertices inline to host VBO resource (res 4), then draw triangles.
    cb_reserve(d, 12u + vdwords + 13u);
    cb_push(d, virgl_cmd0(kVirglCcmdResourceInlineWrite, 0u, 11u + vdwords));
    cb_push(d, kResVbo);
    cb_push(d, 0u); // level
    cb_push(d, 0u); // usage
    cb_push(d, 0u); // stride
    cb_push(d, 0u); // layer_stride
    cb_push(d, 0u); // x
    cb_push(d, 0u); // y
    cb_push(d, 0u); // z
    cb_push(d, vbytes); // w
    cb_push(d, 1u); // h
    cb_push(d, 1u); // d
    const auto* vwords = reinterpret_cast<const uint32_t*>(d->verts);
    for (uint32_t i = 0; i < vdwords; ++i) cb_push(d, vwords[i]);

    cb_push(d, virgl_cmd0(kVirglCcmdDrawVbo, 0u, 12u));
    cb_push(d, 0u);                 // start
    cb_push(d, d->vtx_cnt);         // count
    cb_push(d, kPipePrimTriangles); // mode
    cb_push(d, 0u);                 // indexed
    cb_push(d, 1u);                 // instance_count
    cb_push(d, 0u);                 // index_bias
    cb_push(d, 0u);                 // start_instance
    cb_push(d, 0u);                 // primitive_restart
    cb_push(d, 0u);                 // restart_index
    cb_push(d, 0u);                 // min_index
    cb_push(d, d->vtx_cnt - 1u);    // max_index
    cb_push(d, 0u);                 // count_from_so

    d->vtx_cnt = 0;
}

bool vgpu_create_res_3d(VirtioGpuDev* d, uint32_t res_id, uint32_t target, uint32_t fmt,
                        uint32_t bind, uint32_t w, uint32_t h, uint32_t flags) {
    VgpuResourceCreate3d cr{};
    cr.hdr.type   = abi::cpu_to_le32(kVgpuCmdResourceCreate3d);
    cr.resource_id = abi::cpu_to_le32(res_id);
    cr.target     = abi::cpu_to_le32(target);
    cr.format     = abi::cpu_to_le32(fmt);
    cr.bind       = abi::cpu_to_le32(bind);
    cr.width      = abi::cpu_to_le32(w);
    cr.height     = abi::cpu_to_le32(h);
    cr.depth      = abi::cpu_to_le32(1u);
    cr.array_size = abi::cpu_to_le32(1u);
    cr.last_level = 0u;
    cr.nr_samples = 0u;
    cr.flags      = abi::cpu_to_le32(flags);
    VgpuCtrlHdr resp{};
    if (!vgpu_send_cmd(d, &cr, sizeof(cr), &resp, sizeof(resp)) ||
        abi::le32_to_cpu(resp.type) != kVgpuRespOkNoData) {
        return false;
    }

    VgpuCtxResource att{};
    att.hdr.type    = abi::cpu_to_le32(kVgpuCmdCtxAttachResource);
    att.hdr.ctx_id  = abi::cpu_to_le32(kCtxId);
    att.resource_id = abi::cpu_to_le32(res_id);
    if (!vgpu_send_cmd(d, &att, sizeof(att), &resp, sizeof(resp)) ||
        abi::le32_to_cpu(resp.type) != kVgpuRespOkNoData) {
        return false;
    }
    return true;
}

VirglTexSlot* vgpu_find_tex_slot(VirtioGpuDev* d, uint32_t vram_off, uint32_t tw, uint32_t th) {
    if (!d->tex_slots) return nullptr;
    for (VirglTexSlot& slot : *d->tex_slots) {
        if (slot.used && slot.vram_off == vram_off && slot.w == tw && slot.h == th) {
            return &slot;
        }
    }
    return nullptr;
}

VirglTexSlot* vgpu_ensure_tex_res(VirtioGpuDev* d, uint32_t vram_off, uint32_t tw, uint32_t th) {
    if (!d->tex_slots) return nullptr;
    if (VirglTexSlot* existing = vgpu_find_tex_slot(d, vram_off, tw, th)) return existing;
    vgpu_flush_verts(d);
    vgpu_submit_cb(d);

    auto& slots = *d->tex_slots;
    size_t idx = slots.size();
    for (size_t i = 0u; i < slots.size(); ++i) {
        if (slots[i].used && slots[i].vram_off == vram_off) { idx = i; break; }
    }
    if (idx == slots.size()) {
        for (size_t i = 0u; i < slots.size(); ++i) {
            if (!slots[i].used) { idx = i; break; }
        }
    }
    if (idx == slots.size()) {
        if (!slots.push(VirglTexSlot{})) return nullptr;
    }

    VirglTexSlot& slot = slots[idx];
    if (slot.used) {
        if (d->bound_sview[0] == slot.sview_id || d->bound_sview[1] == slot.sview_id) {
            const uint32_t sv0 = (d->bound_sview[0] == slot.sview_id) ? 0u : d->bound_sview[0];
            const uint32_t sv1 = (d->bound_sview[1] == slot.sview_id) ? 0u : d->bound_sview[1];
            emit_bind_sviews(d, sv0, sv1);
        }
        cb_reserve(d, 2u);
        cb_push(d, virgl_cmd0(kVirglCcmdDestroyObject, kVirglObjSamplerView, 1u));
        cb_push(d, slot.sview_id);
        vgpu_submit_cb(d);

        VgpuCtrlHdr resp{};
        VgpuCtxResource det{};
        det.hdr.type    = abi::cpu_to_le32(kVgpuCmdCtxDetachResource);
        det.hdr.ctx_id  = abi::cpu_to_le32(kCtxId);
        det.resource_id = abi::cpu_to_le32(slot.res_id);
        vgpu_send_cmd(d, &det, sizeof(det), &resp, sizeof(resp));

        VgpuResourceUnref ur{};
        ur.hdr.type    = abi::cpu_to_le32(kVgpuCmdResourceUnref);
        ur.resource_id = abi::cpu_to_le32(slot.res_id);
        vgpu_send_cmd(d, &ur, sizeof(ur), &resp, sizeof(resp));
        slot.used = false;
    }

    const uint32_t res_id = d->next_res++;
    const uint32_t sview_id = d->next_obj++;
    if (!vgpu_create_res_3d(d, res_id, kPipeTexture2d, kVirglFmtB8G8R8A8Unorm,
                            kVirglBindSamplerView, tw, th, 0u)) {
        return nullptr;
    }

    cb_reserve(d, 11u);
    cb_push(d, virgl_cmd0(kVirglCcmdCreateObject, kVirglObjSamplerView, 6u));
    cb_push(d, sview_id);
    cb_push(d, res_id);
    cb_push(d, kVirglFmtB8G8R8A8Unorm);
    cb_push(d, 0u);
    cb_push(d, 0u);
    cb_push(d, 0u | (1u << 3) | (2u << 6) | (3u << 9));

    cb_push(d, virgl_cmd0(kVirglCcmdSetSamplerViews, 0u, 3u));
    cb_push(d, kPipeShaderFrag);
    cb_push(d, 0u);
    cb_push(d, sview_id);
    if (!vgpu_submit_cb(d)) return nullptr;

    slot = VirglTexSlot{true, vram_off, tw, th, res_id, sview_id};
    d->bound_sview[0] = sview_id;
    return &slot;
}

void vgpu_invalidate_tex_vram(VirtioGpuDev* d, uint32_t vram_off) {
    if (!d->tex_slots) return;
    for (VirglTexSlot& slot : *d->tex_slots) {
        if (slot.used && slot.vram_off == vram_off) {
            slot.w = 0u;
            slot.h = 0u;
        }
    }
}

VirglTexSlot* vgpu_resolve_tex_slot(VirtioGpuDev* d, uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h) {
    if (VirglTexSlot* slot = vgpu_find_tex_slot(d, tex_vram_off, tex_w, tex_h)) return slot;
    // Auto-upload textures rendered into guest RAM (e.g. offscreen FBOs) on demand.
    const uint64_t bytes = static_cast<uint64_t>(tex_w) * static_cast<uint64_t>(tex_h) * 4u;
    if (tex_w == 0u || tex_h == 0u || !d->base.pixels ||
        static_cast<uint64_t>(tex_vram_off) + bytes > d->base.vram_bytes) {
        return nullptr;
    }
    const auto* src = reinterpret_cast<const uint32_t*>(
        const_cast<const uint32_t*>(d->base.pixels) + (tex_vram_off >> 2));
    uint32_t tmp[512];
    const uint32_t tw = (tex_w <= 512u) ? tex_w : 512u;
    const uint32_t srows = (tw > 0u) ? (512u / tw) : 1u;
    for (uint32_t sy = 0u; sy < tex_h; sy += srows) {
        const uint32_t rh = (sy + srows <= tex_h) ? srows : (tex_h - sy);
        for (uint32_t sx = 0u; sx < tex_w; sx += tw) {
            const uint32_t rw = (sx + tw <= tex_w) ? tw : (tex_w - sx);
            for (uint32_t rr = 0u; rr < rh; ++rr) {
                for (uint32_t rc = 0u; rc < rw; ++rc) {
                    tmp[rr * rw + rc] = abi::le32_to_cpu(src[(sy + rr) * tex_w + (sx + rc)]);
                }
            }
            if (!vgpu_hw_upload_tex(&d->base, tex_vram_off, tex_w, tex_h, sx, sy, rw, rh, tmp)) {
                return nullptr;
            }
        }
    }
    return vgpu_find_tex_slot(d, tex_vram_off, tex_w, tex_h);
}

void vgpu_emit_blit(VirtioGpuDev* d, uint32_t dst_res, uint32_t dst_level, uint32_t dst_fmt,
                    uint32_t dx, uint32_t dy, uint32_t dz, uint32_t dw, uint32_t dh,
                    uint32_t src_res, uint32_t src_level, uint32_t src_fmt,
                    uint32_t sx, uint32_t sy, uint32_t sz, uint32_t sw, uint32_t sh,
                    uint32_t mask, uint32_t filter) {
    // Enable full-bounds scissor so virglrenderer always uses its Y_0_TOP-aware GLSL blitter
    // (avoiding host glCopyImageSubData / glBlitFramebuffer 1:1 self-blit quirks).
    const uint32_t s0 = (mask & 0xFFu) | ((filter & 3u) << 8) | (1u << 10);
    cb_reserve(d, 22u);
    cb_push(d, virgl_cmd0(kVirglCcmdBlit, 0u, 21u));
    cb_push(d, s0);
    cb_push(d, 0u);                                    // scissor minx|miny = (0, 0)
    cb_push(d, 0x3FFFu | (0x3FFFu << 16));             // scissor maxx|maxy = (16383, 16383)
    cb_push(d, dst_res);
    cb_push(d, dst_level);
    cb_push(d, dst_fmt);
    cb_push(d, dx);
    cb_push(d, dy);
    cb_push(d, dz);
    cb_push(d, dw);
    cb_push(d, dh);
    cb_push(d, 1u); // dst_d
    cb_push(d, src_res);
    cb_push(d, src_level);
    cb_push(d, src_fmt);
    cb_push(d, sx);
    cb_push(d, sy);
    cb_push(d, sz);
    cb_push(d, sw);
    cb_push(d, sh);
    cb_push(d, 1u); // src_d
}

// --- FbDev hardware hooks ---

bool vgpu_hw_blit_2d(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px,
                     uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    auto* d = reinterpret_cast<VirtioGpuDev*>(self);
    if (w == 0u || h == 0u) return true;
    if (pitch_px != d->base.width) {
        vgpu_invalidate_tex_vram(d, dst_vram_off);
        return false;
    }
    vgpu_flush_verts(d);
    const uint32_t dst_res = (dst_vram_off == 0u) ? kResFront : kResBack;
    const uint32_t src_res = (src_vram_off == 0u) ? kResFront : kResBack;
    const bool overlap = (dst_res == src_res) &&
                         (dx < sx + w) && (sx < dx + w) &&
                         (dy < sy + h) && (sy < dy + h);
    if (overlap) {
        if (!d->blit_tmp_created) {
            vgpu_submit_cb(d);
            if (!vgpu_create_res_3d(d, kResBlitTmp, kPipeTexture2d, kVirglFmtB8G8R8X8Unorm,
                                    kVirglBindRenderTarget | kVirglBindSamplerView,
                                    d->base.width, d->base.height, kVgpuResFlagY0Top)) {
                return false;
            }
            d->blit_tmp_created = true;
        }
        vgpu_emit_blit(d, kResBlitTmp, 0u, kVirglFmtB8G8R8X8Unorm, 0u, 0u, 0u, w, h,
                       src_res, 0u, kVirglFmtB8G8R8X8Unorm, sx, sy, 0u, w, h, 0xFu, 0u);
        vgpu_emit_blit(d, dst_res, 0u, kVirglFmtB8G8R8X8Unorm, dx, dy, 0u, w, h,
                       kResBlitTmp, 0u, kVirglFmtB8G8R8X8Unorm, 0u, 0u, 0u, w, h, 0xFu, 0u);
    } else {
        vgpu_emit_blit(d, dst_res, 0u, kVirglFmtB8G8R8X8Unorm, dx, dy, 0u, w, h,
                       src_res, 0u, kVirglFmtB8G8R8X8Unorm, sx, sy, 0u, w, h, 0xFu, 0u);
    }
    d->res_dirty[(dst_res == kResBack) ? 1u : 0u] = true;
    return true;
}

} // namespace fb::virgl_drv

namespace fb {
using namespace virgl_drv;

FbDev* probe_virtio_gpu_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    if (!pinfo.virtio.valid || abi::pci_bar_va(pinfo, pinfo.virtio.bar_idx) == 0) return nullptr;
    VirtioGpuDev& d = g_vgpu;
    d = VirtioGpuDev{};
    d.sys.ring = &ring;

    const uintptr_t bar_va = abi::pci_bar_va(pinfo, pinfo.virtio.bar_idx);
    d.cfg    = bar_va + pinfo.virtio.common_off;
    d.isr    = bar_va + pinfo.virtio.isr_off;
    d.dma_va = vgpu_dma_va_base();

    // Keep the readback window separate from the control queue and command buffers.
    uint64_t pa = 0;
    abi::Sqe dma_sqe = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, d.dma_va, kOffReadback + kReadbackBytes, 0, 130);
    dma_sqe.aux[0] = reinterpret_cast<uintptr_t>(&pa);
    if (usr::ring_call(ring, dma_sqe) != 0 || pa == 0) return nullptr;
    d.dma_pa = pa;

    // VirtIO 1.0 modern feature negotiation: require VIRTIO_F_VERSION_1 + VIRTIO_GPU_F_VIRGL.
    w8(d.cfg + 0x14, 0u); // Reset
    mb();
    w8(d.cfg + 0x14, 1u | 2u); // ACK | DRIVER
    w32(d.cfg + 0x00, 0u); // device_feature_select = 0
    const uint32_t dev_f0 = r32(d.cfg + 0x04);
    if ((dev_f0 & kVgpuFeatVirgl) == 0u) return nullptr; // Require VirGL 3D
    const bool has_edid = (dev_f0 & kVgpuFeatEdid) != 0u;
    w32(d.cfg + 0x08, 0u); w32(d.cfg + 0x0C, kVgpuFeatVirgl | (has_edid ? kVgpuFeatEdid : 0u));
    w32(d.cfg + 0x08, 1u); w32(d.cfg + 0x0C, 1u); // VIRTIO_F_VERSION_1
    w8(d.cfg + 0x14, 1u | 2u | 8u); // FEATURES_OK
    if ((r8(d.cfg + 0x14) & 8u) == 0u) return nullptr;

    // Set up controlq (queue 0).
    w16(d.cfg + 0x16, 0u);
    const uint16_t max_q = r16(d.cfg + 0x18);
    if (max_q < 4u) return nullptr;
    d.qsz = (max_q < 16u) ? max_q : 16u;
    w16(d.cfg + 0x18, d.qsz);
    const uint16_t noff = r16(d.cfg + 0x1E);
    d.notify = bar_va + pinfo.virtio.notify_off + static_cast<uintptr_t>(noff) * pinfo.virtio.notify_mult;

    const uint64_t desc_pa  = d.dma_pa + kOffDesc,
                   avail_pa = d.dma_pa + kOffAvail,
                   used_pa  = d.dma_pa + kOffUsed;
    w32(d.cfg + 0x20, static_cast<uint32_t>(desc_pa));
    w32(d.cfg + 0x24, static_cast<uint32_t>(desc_pa >> 32));
    w32(d.cfg + 0x28, static_cast<uint32_t>(avail_pa));
    w32(d.cfg + 0x2C, static_cast<uint32_t>(avail_pa >> 32));
    w32(d.cfg + 0x30, static_cast<uint32_t>(used_pa));
    w32(d.cfg + 0x34, static_cast<uint32_t>(used_pa >> 32));
    w16(d.cfg + 0x1C, 1u); // queue_enable

    // Set up optional cursorq (queue 1) with 20 KiB DMA (4 KiB rings + 16 KiB 64x64 BGRA backing).
    w16(d.cfg + 0x16, 1u);
    const uint16_t cur_max_q = r16(d.cfg + 0x18);
    if (cur_max_q >= 2u) {
        uint64_t cur_pa = 0;
        const uintptr_t cur_va = vgpu_cursor_dma_va();
        abi::Sqe csqe = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, cur_va, 20480u, 0, 132);
        csqe.aux[0] = reinterpret_cast<uintptr_t>(&cur_pa);
        if (usr::ring_call(ring, csqe) == 0 && cur_pa != 0) {
            d.cur_dma_va = cur_va;
            d.cur_dma_pa = cur_pa;
            d.cur_qsz    = (cur_max_q < 16u) ? cur_max_q : 16u;
            w16(d.cfg + 0x18, d.cur_qsz);
            const uint16_t cnoff = r16(d.cfg + 0x1E);
            d.cur_notify = bar_va + pinfo.virtio.notify_off + static_cast<uintptr_t>(cnoff) * pinfo.virtio.notify_mult;
            const uint64_t cdesc  = cur_pa + 0x0000u;
            const uint64_t cavail = cur_pa + 0x0200u;
            const uint64_t cused  = cur_pa + 0x0300u;
            w32(d.cfg + 0x20, static_cast<uint32_t>(cdesc));
            w32(d.cfg + 0x24, static_cast<uint32_t>(cdesc >> 32));
            w32(d.cfg + 0x28, static_cast<uint32_t>(cavail));
            w32(d.cfg + 0x2C, static_cast<uint32_t>(cavail >> 32));
            w32(d.cfg + 0x30, static_cast<uint32_t>(cused));
            w32(d.cfg + 0x34, static_cast<uint32_t>(cused >> 32));
            w16(d.cfg + 0x1C, 1u); // queue_enable
        }
    }

    w8(d.cfg + 0x14, 1u | 2u | 8u | 4u); // DRIVER_OK

    // Query host display dimensions.
    VgpuCtrlHdr req{};
    req.type = abi::cpu_to_le32(kVgpuCmdGetDisplayInfo);
    VgpuRespDisplayInfo dinfo{};
    uint32_t w = 640u, h = 480u;
    if (vgpu_send_cmd(&d, &req, sizeof(req), &dinfo, sizeof(dinfo)) &&
        abi::le32_to_cpu(dinfo.hdr.type) == kVgpuRespOkDisplayInfo) {
        const uint32_t dw = abi::le32_to_cpu(dinfo.pmodes[0].r.width),
                       dh = abi::le32_to_cpu(dinfo.pmodes[0].r.height);
        if (dw >= 320u && dw <= 1920u && dh >= 200u && dh <= 1200u) {
            w = dw;
            h = dh;
        }
    }

    // Query host EDID if VIRTIO_GPU_F_EDID was negotiated.
    if (has_edid) {
        VgpuGetEdid ereq{};
        ereq.hdr.type = abi::cpu_to_le32(kVgpuCmdGetEdid);
        ereq.scanout  = 0u;
        VgpuRespEdid eresp{};
        if (vgpu_send_cmd(&d, &ereq, sizeof(ereq), &eresp, sizeof(eresp)) &&
            abi::le32_to_cpu(eresp.hdr.type) == kVgpuRespOkEdid) {
            uint32_t esz = abi::le32_to_cpu(eresp.size);
            if (esz > sizeof(d.edid_buf)) esz = sizeof(d.edid_buf);
            if (esz >= 128u) {
                for (uint32_t i = 0u; i < esz; ++i) d.edid_buf[i] = eresp.edid[i];
                d.edid_len = esz;
            }
        }
    }

    // Lazy-map a real backing buffer matching vram_bytes so software fallbacks cannot fault.
    const size_t fb_bytes = static_cast<size_t>(w) * 4u * h;
    constexpr size_t kVgpuVramTarget = (sizeof(uintptr_t) == 8) ? (64u * 1024u * 1024u) : (16u * 1024u * 1024u);
    size_t backing_bytes = (fb_bytes + 4095u) & ~size_t(4095u);
    if (backing_bytes < kVgpuVramTarget) backing_bytes = kVgpuVramTarget;
    uint64_t backing_va = 0;
    abi::Sqe mp = usr::make_sqe(abi::OpCode::kMap, 0, 0, static_cast<uint32_t>(backing_bytes),
                                abi::kProtRead | abi::kProtWrite | abi::kMapLazy, 131);
    mp.aux[0] = reinterpret_cast<uintptr_t>(&backing_va);
    if (usr::ring_call(ring, mp) != 0 || backing_va == 0) {
        backing_bytes = (fb_bytes + 4095u) & ~size_t(4095u);
        if (backing_bytes < 4096u) backing_bytes = 4096u;
        backing_va = 0;
        abi::Sqe mp2 = usr::make_sqe(abi::OpCode::kMap, 0, 0, static_cast<uint32_t>(backing_bytes),
                                     abi::kProtRead | abi::kProtWrite | abi::kMapLazy, 131);
        mp2.aux[0] = reinterpret_cast<uintptr_t>(&backing_va);
        if (usr::ring_call(ring, mp2) != 0 || backing_va == 0) {
            return nullptr;
        }
    }

    d.tex_slots = static_cast<gpu::Vec<VirglTexSlot>*>(usr::malloc(sizeof(gpu::Vec<VirglTexSlot>)));
    if (!d.tex_slots) return nullptr;
    __builtin_memset(static_cast<void*>(d.tex_slots), 0, sizeof(gpu::Vec<VirglTexSlot>));

    d.base.name               = "virtio-virgl";
    d.base.hw_present         = true;
    d.base.hw_2d_accel        = true;
    d.base.hw_3d_accel        = true;
    d.base.hw_dual_tex        = true;
    d.base.hw_warp1           = true;
    d.base.hw_stencil         = true;
    d.base.hw_cursor          = (d.cur_qsz > 0);
    d.base.width              = w;
    d.base.height             = h;
    d.base.bpp                = 32u;
    d.base.pitch              = w * 4u;
    d.base.pixels             = reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(backing_va));
    d.base.fb_bytes           = fb_bytes;
    d.base.vram_bytes         = backing_bytes;
    d.base.hw_fill_rect       = vgpu_hw_fill_rect;
    d.base.hw_blit_2d         = vgpu_hw_blit_2d;
    d.base.hw_blit_mono1bpp   = vgpu_hw_blit_mono1bpp;
    d.base.hw_clear_z16       = vgpu_hw_clear_z16;
    d.base.hw_clear_z24s8     = vgpu_hw_clear_z24s8;
    d.base.hw_upload_tex      = vgpu_hw_upload_tex;
    d.base.hw_draw_gouraud_tri = vgpu_hw_draw_gouraud_tri;
    d.base.hw_draw_tex_tri    = vgpu_hw_draw_tex_tri;
    d.base.hw_draw_dual_tex_tris = vgpu_hw_draw_dual_tex_tris;
    d.base.hw_draw_tex_tris_f = vgpu_hw_draw_tex_tris_f;
    d.base.hw_draw_dual_tex_tris_f = vgpu_hw_draw_dual_tex_tris_f;
    d.base.hw_set_3d_state    = vgpu_hw_set_3d_state;
    d.base.hw_set_alpha_func  = vgpu_hw_set_alpha_func;
    d.base.hw_set_fog         = vgpu_hw_set_fog;
    d.base.hw_set_stencil     = vgpu_hw_set_stencil;
    d.base.hw_create_shader   = vgpu_hw_create_shader;
    d.base.hw_bind_shader     = vgpu_hw_bind_shader;
    d.base.hw_set_mode        = vgpu_hw_set_mode;
    if (d.edid_len >= 128u) {
        d.base.edid_data      = d.edid_buf;
        d.base.edid_len       = d.edid_len;
    }
    d.base.hw_set_scanout     = vgpu_hw_set_scanout;
    d.base.hw_flush           = vgpu_hw_wait_idle;
    d.base.hw_wait_idle       = vgpu_hw_wait_idle;
    d.base.hw_sync_front      = vgpu_hw_sync_front;
    d.base.hw_cursor_set      = vgpu_hw_cursor_set;
    d.base.hw_cursor_move     = vgpu_hw_cursor_move;

    if (!vgpu_init_virgl_pipeline(&d)) return nullptr;
    virgl::attach_pipe_hooks(&d.base);
    return &d.base;
}

namespace virgl {

bool submit_cb(FbDev* dev) {
    return vgpu_submit_cb(reinterpret_cast<VirtioGpuDev*>(dev));
}

void cb_reserve(FbDev* dev, uint32_t need) {
    ::fb::cb_reserve(reinterpret_cast<VirtioGpuDev*>(dev), need);
}

void cb_push(FbDev* dev, uint32_t v) {
    ::fb::cb_push(reinterpret_cast<VirtioGpuDev*>(dev), v);
}

bool create_res_3d(FbDev* dev, uint32_t res_id, uint32_t target, uint32_t fmt,
                   uint32_t bind, uint32_t w, uint32_t h, uint32_t depth,
                   uint32_t array_size, uint32_t last_level, uint32_t flags) {
    auto* d = reinterpret_cast<VirtioGpuDev*>(dev);
    VgpuResourceCreate3d cr{};
    cr.hdr.type    = abi::cpu_to_le32(kVgpuCmdResourceCreate3d);
    cr.resource_id = abi::cpu_to_le32(res_id);
    cr.target      = abi::cpu_to_le32(target);
    cr.format      = abi::cpu_to_le32(fmt);
    cr.bind        = abi::cpu_to_le32(bind);
    cr.width       = abi::cpu_to_le32(w);
    cr.height      = abi::cpu_to_le32(h);
    cr.depth       = abi::cpu_to_le32(depth);
    cr.array_size  = abi::cpu_to_le32(array_size);
    cr.last_level  = abi::cpu_to_le32(last_level);
    cr.nr_samples  = 0u;
    cr.flags       = abi::cpu_to_le32(flags);
    VgpuCtrlHdr resp{};
    if (!vgpu_send_cmd(d, &cr, sizeof(cr), &resp, sizeof(resp)) ||
        abi::le32_to_cpu(resp.type) != kVgpuRespOkNoData) {
        return false;
    }
    VgpuCtxResource att{};
    att.hdr.type    = abi::cpu_to_le32(kVgpuCmdCtxAttachResource);
    att.hdr.ctx_id  = abi::cpu_to_le32(kCtxId);
    att.resource_id = abi::cpu_to_le32(res_id);
    return vgpu_send_cmd(d, &att, sizeof(att), &resp, sizeof(resp)) &&
           abi::le32_to_cpu(resp.type) == kVgpuRespOkNoData;
}

void destroy_res_3d(FbDev* dev, uint32_t res_id) {
    auto* d = reinterpret_cast<VirtioGpuDev*>(dev);
    VgpuCtrlHdr resp{};
    VgpuCtxResource det{};
    det.hdr.type    = abi::cpu_to_le32(kVgpuCmdCtxDetachResource);
    det.hdr.ctx_id  = abi::cpu_to_le32(kCtxId);
    det.resource_id = abi::cpu_to_le32(res_id);
    vgpu_send_cmd(d, &det, sizeof(det), &resp, sizeof(resp));
    VgpuResourceUnref ur{};
    ur.hdr.type    = abi::cpu_to_le32(kVgpuCmdResourceUnref);
    ur.resource_id = abi::cpu_to_le32(res_id);
    vgpu_send_cmd(d, &ur, sizeof(ur), &resp, sizeof(resp));
}

void emit_create_shader_text(FbDev* dev, uint32_t handle, uint32_t type, const char* tgsi) {
    emit_create_shader(reinterpret_cast<VirtioGpuDev*>(dev), handle, type, tgsi);
}

void flush_legacy_for_pipe(FbDev* dev) {
    auto* d = reinterpret_cast<VirtioGpuDev*>(dev);
    vgpu_flush_verts(d);
    d->pipe_state_active = true;
}

void mark_front_back_dirty(FbDev* dev, uint32_t slot) {
    auto* d = reinterpret_cast<VirtioGpuDev*>(dev);
    if (slot < 2u) d->res_dirty[slot] = true;
}

void drop_legacy_texture(FbDev* dev, uint32_t vram_off) {
    vgpu_invalidate_tex_vram(reinterpret_cast<VirtioGpuDev*>(dev), vram_off);
}

uint32_t alloc_res_id(FbDev* dev) {
    return reinterpret_cast<VirtioGpuDev*>(dev)->next_res++;
}

uint32_t alloc_obj_id(FbDev* dev) {
    return reinterpret_cast<VirtioGpuDev*>(dev)->next_obj++;
}

void emit_blit(FbDev* dev, uint32_t dst_res, uint32_t dst_level, uint32_t dst_fmt,
               uint32_t dx, uint32_t dy, uint32_t dz, uint32_t dw, uint32_t dh,
               uint32_t src_res, uint32_t src_level, uint32_t src_fmt,
               uint32_t sx, uint32_t sy, uint32_t sz, uint32_t sw, uint32_t sh,
               uint32_t mask, uint32_t filter) {
    vgpu_emit_blit(reinterpret_cast<VirtioGpuDev*>(dev), dst_res, dst_level, dst_fmt,
                   dx, dy, dz, dw, dh, src_res, src_level, src_fmt, sx, sy, sz, sw, sh, mask, filter);
}

} // namespace virgl

} // namespace fb
