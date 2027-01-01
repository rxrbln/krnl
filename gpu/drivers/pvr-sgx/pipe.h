// Reusable PowerVR SGX535 gpu::pipe Hardware 3D Rasterization Backend
// Connects pvr::sgx::Device to krnl's FbDev pipe_raster / clear / flush / present / resolve hooks.
// Completely bus- and display-agnostic (shared across Intel Poulsbo, ARM, and MIPS SGX boards).
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/util/sw_pipe.h"
#include "drivers/fb_drv.h"
#include "drivers/pvr-sgx/sgx.h"
#include <stdint.h>

namespace pvr::sgx {

class Pipe {
public:
    bool init(Device* dev, bool scanout_in_sgx_surface0);
    void attach(fb::FbDev& fb);

    fb::FbDev::RasterResult clear(fb::FbDev* display, const gpu::pipe::State& st, const gpu::pipe::Clear& op);
    fb::FbDev::RasterResult raster(fb::FbDev* display, const gpu::pipe::State& st, const gpu::pipe::Draw& draw);
    bool flush(fb::FbDev* display, bool slice_end = false);
    fb::FbDev::RasterResult present(fb::FbDev* display, uintptr_t start, uint32_t pitch, const gpu::pipe::Rect& r);
    bool resolve(fb::FbDev* display, uintptr_t start, uint64_t bytes);
    void discard(fb::FbDev* display, uintptr_t start, uint64_t bytes);
    bool wait_idle();
    bool flush_for_flip(uint32_t vram_off);

    // Hardware occlusion query hooks (SGX535 ISP VISTEST_VISIBLE0..7)
    gpu::pipe::Query* query_create(abi::PipeQueryType type, uint32_t stream);
    void query_destroy(gpu::pipe::Query* q);
    bool query_begin(gpu::pipe::Query* q);
    bool query_end(gpu::pipe::Query* q);
    fb::QueryState query_result(fb::FbDev* display, gpu::pipe::Query* q, bool wait, uint64_t& value);

    uint32_t hw_draws() const { return hw_draws_; }
    uint32_t hw_clears() const { return hw_clears_; }
    uint32_t hw_presents() const { return hw_presents_; }
    uint32_t decline_mask() const { return decline_mask_; }
    uint32_t decline_detail() const { return decline_detail_; }
    uint32_t prof_frames() const { return prof_frames_; }
    uint32_t prof_geom_avg_us() const { return prof_frames_ ? static_cast<uint32_t>(prof_geom_us_ / prof_frames_) : 0u; }
    uint32_t prof_vs_avg_us() const { return prof_frames_ ? static_cast<uint32_t>(prof_vs_us_ / prof_frames_) : 0u; }
    uint32_t prof_tex_avg_us() const { return prof_frames_ ? static_cast<uint32_t>(prof_tex_us_ / prof_frames_) : 0u; }
    uint32_t prof_submit_avg_us() const { return prof_frames_ ? static_cast<uint32_t>(prof_submit_us_ / prof_frames_) : 0u; }
    uint32_t prof_present_avg_us() const { return prof_frames_ ? static_cast<uint32_t>(prof_present_us_ / prof_frames_) : 0u; }
    uint32_t prof_zup_avg_us() const { return prof_frames_ ? static_cast<uint32_t>(prof_zup_us_ / prof_frames_) : 0u; }
    uint32_t prof_wait3d_avg_us() const { return prof_frames_ ? static_cast<uint32_t>(prof_wait3d_us_ / prof_frames_) : 0u; }
    uint32_t prof_wait3d_who() const { return prof_wait3d_who_; }
    uint32_t prof_slow_bail() const { return prof_slow_bail_; }
    uint32_t prof_fvs_hits() const { return prof_fvs_hits_; }
    uint32_t prof_fvs_misses() const { return prof_fvs_misses_; }
    uint32_t prof_tcl_hw() const { return prof_tcl_hw_; }
    uint32_t prof_tcl_sw() const { return prof_tcl_sw_; }
    uint32_t prof_tcl_bail() const { return prof_tcl_bail_; }
    uint32_t prof_mvp_hits() const { return prof_mvp_hits_; }
    uint32_t prof_mvp_misses() const { return prof_mvp_misses_; }

private:
    bool complete_pending_3d(bool wait_2d, uint32_t who = 0u);
    bool poll_pending_3d(bool& out_ok);
    void latch_completed_queries(bool ok = true, uint8_t failed_mask = 0u);
    bool try_direct_vram_off(const gpu::pipe::Surface& surf, uint32_t& out_vram_off) const;
    bool execute_pass(bool for_cpu_read = false, bool discard_zs = false, bool async_3d = false);
    bool copy_target_to_host();
    bool copy_target_to_display();
    bool evict_textures(uint64_t start, uint64_t bytes);
    bool copy_depth_to_host();
    bool copy_host_to_target(const gpu::pipe::Surface& surf);
    bool copy_host_to_depth(const gpu::pipe::Surface& zs);
    void reset_pass_buffers();
    bool upload_texture(fb::FbDev* display, const gpu::pipe::TexBinding& binding, DrawTexUnit& out_unit);
    bool try_append_hwtcl_draw(const gpu::pipe::State& st, const gpu::pipe::Draw& draw,
                               const CompiledFrag& cf, FrameDrawDesc& out_dd, uint32_t& out_idx_count);
    bool append_clipped_geom(const gpu::pipe::State& st, const gpu::pipe::Draw& draw,
                             const CompiledFrag& cf, uint32_t& out_vtx_off, uint32_t& out_idx_off,
                             uint32_t& out_idx_count, uint32_t& out_vtx_floats, bool& out_cpu_flat);

    Device*  dev_ = nullptr;
    bool     scanout_at_surf0_ = false;
    uintptr_t fb_cpu_base_ = 0u;
    uint64_t fb_vram_bytes_ = 0u;
    uint64_t fb_fb_bytes_ = 0u;

    // Active batched render pass
    bool                pass_active_ = false;
    gpu::pipe::Surface  pass_color_{};
    gpu::pipe::Surface  pass_zs_{};
    uint32_t            pass_stride_px_ = 0u;
    uint32_t            pass_samples_ = 1u;
    bool                pass_clear_color_en_ = false;
    uint32_t            pass_clear_color_ = 0xFF000000u;
    bool                pass_clear_depth_en_ = false;
    float               pass_clear_depth_ = 1.0f;
    bool                pass_clear_stencil_en_ = false;
    uint8_t             pass_clear_stencil_ = 0u;
    bool                pass_uses_stencil_ = false;
    bool                pass_needs_bg_load_ = false;
    bool                pass_needs_z_load_ = false;
    bool                pass_writes_depth_ = false;
    bool                pass_scissor_en_ = false;
    bool                pass_clear_scissored_ = false;
    gpu::pipe::Rect     pass_scissor_{};

    // Pending deferred clear (not yet flushed to host or GPU)
    bool                deferred_clear_ = false;
    gpu::pipe::State    deferred_clear_st_{};
    gpu::pipe::Clear    deferred_clear_op_{};

    // Resident rendered surface in Device::target_buf() (valid for fast present or host resolve)
    bool                resident_valid_ = false;
    bool                resident_presented_ = false;
    bool                resident_depth_valid_ = false;
    bool                resident_cpu_inval_ = false;
    bool                resident_zs_cpu_inval_ = false;
    gpu::pipe::Surface  resident_color_{};
    gpu::pipe::Surface  resident_zs_{};
    uint32_t            resident_stride_px_ = 0u;

    // Pending 1-frame async 3D present (overlaps SGX 3D raster with next frame's CPU + geom)
    bool                pending_present_ = false;
    fb::FbDev*          pending_present_display_ = nullptr;
    gpu::pipe::Rect     pending_present_rect_{};
    uint32_t            pending_present_src_off_ = 0u;
    uint32_t            pending_present_stride_px_ = 0u;

    // Last direct-VRAM rendered surface (pixels live directly in GTT VRAM BO; resolve only waits for 3D idle)
    bool                direct_vram_valid_ = false;
    gpu::pipe::Surface  direct_vram_color_{};
    uint32_t            direct_vram_off_ = 0u;
    uint32_t            direct_vram_stride_px_ = 0u;

    // Last presented front-buffer surface (allows zero-cost GL_FRONT readback after SwapBuffers)
    bool                last_presented_valid_ = false;
    fb::FbDev*          last_presented_display_ = nullptr;
    gpu::pipe::Surface  last_presented_color_{};
    gpu::pipe::Rect     last_presented_rect_{};

    // Per-frame bump allocators into Device's DMA buffers
    FrameDrawDesc       draws_[kMaxFrameDraws]{};
    uint32_t            ndraws_ = 0u;
    uint32_t            vtx_cursor_ = kVtxDataOff;
    uint32_t            idx_cursor_ = kVtxIdxOff;
    uint32_t            usse_cursor_ = kUsseFragPoolOff;
    uint32_t            vtx_usse_cursor_ = kUsseVtxPoolOff;
    uint32_t            tex_cursor_ = 4096u; // 0..4095 reserved for dummy white texture

    // Per-draw constant buffer copies (up to kMaxFrameDraws * 32 dwords)
    uint32_t            sa_pool_[kMaxFrameDraws][32]{};

    // Persistent triangle/geometry batch buffers (avoid per-draw map/unmap churn)
    gpu::sw::RasterBatch tri_batch_{};
    gpu::sw::GeomBatch   geom_batch_{};

    // Persistent USSE fragment shader cache across frames (keyed by IR + blend state to skip recompilation)
    struct FragCacheEntry {
        const gpu::shader::Module* fs_ir = nullptr;
        uint32_t     ir_code_size = 0u;
        uint32_t     ir_sig = 0u;
        uint32_t     blend_key = 0u;
        uint32_t     blend_const = 0u;
        uint8_t      dst_rgba = 0u;
        CompiledFrag cf{};
        uint32_t     off = 0u;
        uint32_t     size = 0u;
    };
    static constexpr uint32_t kFragCacheSize = 64u;
    FragCacheEntry      frag_cache_[kFragCacheSize]{};
    uint32_t            frag_cache_count_ = 0u;
    bool                usse_dirty_ = false;

    // Cached fast-path simple-MVP vertex shader descriptors (bypasses SwPipe bytecode VM!)
    struct FastVsDesc {
        const gpu::shader::Module* vs_ir = nullptr;
        uint32_t ir_code_size = 0u;
        uint32_t ir_sig = 0u;
        bool     valid = false;
        uint16_t mvp_cb = 0u;
        uint16_t mvp_vec4 = 0u; // 4 consecutive column-major vec4s
        uint8_t  pos_loc = 0u;
        uint8_t  nout = 0u;
        struct OutMap {
            uint8_t  sem = 0u;
            uint8_t  index = 0u;
            uint8_t  in_loc = 0xFFu; // 0xFF = constant default (0,0,0,1)
            bool     sat = false;
            bool     has_mat = false;
            uint16_t mat_cb = 0u;
            uint16_t mat_vec4 = 0u;
        } outs[8]{};
    };
    static constexpr uint32_t kFastVsCacheSize = 16u;
    FastVsDesc          fast_vs_cache_[kFastVsCacheSize]{};
    uint32_t            fast_vs_count_ = 0u;

    // Persistent USSE HW T&L vertex shader cache (keyed by VS IR + FS varying layout)
    struct VertCacheEntry {
        const gpu::shader::Module* vs_ir = nullptr;
        uint32_t     ir_code_size = 0u;
        uint32_t     ir_sig = 0u;
        uint32_t     fs_layout_sig = 0u;
        bool         valid = false;
        CompiledVert cv{};
    };
    static constexpr uint32_t kVertCacheSize = 16u;
    VertCacheEntry      vs_cache_[kVertCacheSize]{};
    uint32_t            vs_cache_count_ = 0u;

    // Per-pass USSE vertex program deduplication (keeps SGX535 USSE i-cache hot across draws sharing MVP!)
    struct VtxDedupEntry {
        const VertCacheEntry* vce = nullptr;
        uint64_t uni_hash = 0u;
        uint32_t off = 0u;
        uint32_t size = 0u;
    };
    static constexpr uint32_t kVtxDedupSize = 16u;
    VtxDedupEntry       vtx_dedup_[kVtxDedupSize]{};
    uint32_t            vtx_dedup_count_ = 0u;

    // Hardware occlusion queries (ISP VISTEST_VISIBLE0..7)
    struct SgxQuery {
        bool     in_use = false;
        bool     active = false;
        bool     has_draws = false;
        bool     resolved = true;
        bool     lost = false;
        int8_t   reg = -1;
        uint64_t start_count = 0u;
        uint64_t accum = 0u;
        uint64_t end_pass_seq = 0u;
    };
    static constexpr uint32_t kMaxQueries = 64u;
    SgxQuery            queries_[kMaxQueries]{};
    SgxQuery*           active_vis_query_ = nullptr;
    uint8_t             pass_vis_used_mask_ = 0u;
    uint8_t             pending_vis_mask_ = 0u;
    uint8_t             next_vis_reg_ = 0u;
    uint64_t            pass_seq_ = 1u;
    uint64_t            completed_pass_seq_ = 0u;

    // Persistent cross-frame texture cache in Device::tex_buf() (invalidated via discard())
    struct TexCacheEntry {
        uintptr_t      mem_start = 0u;
        uint64_t       mem_size = 0u;
        const uint8_t* src_base = nullptr;
        uint32_t       width = 0u;
        uint32_t       height = 0u;
        uint32_t       src_pitch = 0u;
        uint32_t       swz_key = 0u;
        uint32_t       serial = 0u;
        uint16_t       fmt = 0u;
        uint8_t        target = 0u;
        uint8_t        base_level = 0u;
        uint8_t        nlevels = 1u;
        uint8_t        twiddled = 0u;
        uint8_t        hw_fmt = 0u;
        uint32_t       gpu_va = 0u;
    };
    static constexpr uint32_t kTexCacheSize = 256u;
    TexCacheEntry       tex_cache_[kTexCacheSize]{};
    uint32_t            tex_cache_count_ = 0u;
    uint32_t            tex_dirty_start_ = 0u;
    uint32_t            tex_dirty_end_ = 0u;

    // Zero-copy direct GTT VRAM texture clean tracker (avoids re-flushing unchanged static textures)
    struct DirectTexClean {
        uintptr_t mem_start = 0u;
        uint64_t  mem_size = 0u;
        uint32_t  serial = 0u;
    };
    static constexpr uint32_t kDirectCleanSize = 8u;
    DirectTexClean      direct_clean_[kDirectCleanSize]{};
    uint32_t            direct_clean_count_ = 0u;

    uint32_t            hw_draws_ = 0u;
    uint32_t            hw_clears_ = 0u;
    uint32_t            hw_presents_ = 0u;
    uint32_t            decline_mask_ = 0u;
    uint32_t            decline_detail_ = 0u;
    uint64_t            prof_geom_us_ = 0u;
    uint64_t            prof_vs_us_ = 0u;
    uint64_t            prof_tex_us_ = 0u;
    uint64_t            prof_submit_us_ = 0u;
    uint64_t            prof_present_us_ = 0u;
    uint64_t            prof_zup_us_ = 0u;
    uint64_t            prof_wait3d_us_ = 0u;
    uint32_t            prof_wait3d_who_ = 0u;
    uint32_t            prof_frames_ = 0u;
    uint32_t            prof_slow_bail_ = 0u;
    uint32_t            prof_fvs_hits_ = 0u;
    uint32_t            prof_fvs_misses_ = 0u;
    uint32_t            prof_tcl_hw_ = 0u;
    uint32_t            prof_tcl_sw_ = 0u;
    uint32_t            prof_tcl_bail_ = 0u;
    uint32_t            prof_mvp_hits_ = 0u;
    uint32_t            prof_mvp_misses_ = 0u;
};

} // namespace pvr::sgx
