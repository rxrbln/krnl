// Reusable PowerVR SGX535 gpu::pipe Hardware 3D Rasterization Backend Implementation
// Completely bus- and display-agnostic (shared across Intel Poulsbo, ARM, and MIPS SGX boards).
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/pvr-sgx/pipe_internal.h"
#include "core/util/sw_pipe.h"
#include "drivers/common/raster.h"

namespace pvr::sgx {
namespace {

namespace P = gpu::pipe;
using Result = fb::FbDev::RasterResult;
using detail::same_surface;
using detail::overlaps_mem;

Pipe* g_active_pipe = nullptr;

inline uint32_t map_wrap(abi::PipeWrap w, bool& ok) {
    switch (w) {
        case abi::PipeWrap::kRepeat:       return kWrapRepeat;
        case abi::PipeWrap::kClampToEdge:  return kWrapClamp;
        case abi::PipeWrap::kMirroredRepeat: return kWrapMirror;
        default: ok = false; return kWrapClamp;
    }
}

inline uint32_t map_tex_fmt(abi::PipeFmt f, bool& ok) {
    switch (f) {
        case abi::PipeFmt::kB8G8R8A8Unorm:
        case abi::PipeFmt::kB8G8R8A8Srgb:  return kFmt8888;
        case abi::PipeFmt::kR8G8B8A8Unorm:
        case abi::PipeFmt::kR8G8B8A8Srgb:  return kFmtBgr8888;
        case abi::PipeFmt::kB5G6R5Unorm:   return kFmt565;
        case abi::PipeFmt::kB4G4R4A4Unorm: return kFmt4444;
        case abi::PipeFmt::kB5G5R5A1Unorm: return kFmt1555;
        case abi::PipeFmt::kR8Unorm:       return kFmtA8;
        default: ok = false; return kFmt8888;
    }
}

inline bool is_srgb_fmt(abi::PipeFmt f) {
    return f == abi::PipeFmt::kB8G8R8A8Srgb || f == abi::PipeFmt::kR8G8B8A8Srgb;
}

inline bool is_bc_fmt(abi::PipeFmt f) {
    return f == abi::PipeFmt::kBc1Unorm || f == abi::PipeFmt::kBc2Unorm || f == abi::PipeFmt::kBc3Unorm;
}

inline bool can_unpack_rgba8(abi::PipeFmt f) {
    switch (f) {
        case abi::PipeFmt::kB8G8R8A8Unorm:
        case abi::PipeFmt::kB8G8R8A8Srgb:
        case abi::PipeFmt::kR8G8B8A8Unorm:
        case abi::PipeFmt::kR8G8B8A8Srgb:
        case abi::PipeFmt::kB5G6R5Unorm:
        case abi::PipeFmt::kB4G4R4A4Unorm:
        case abi::PipeFmt::kB5G5R5A1Unorm:
        case abi::PipeFmt::kR8Unorm:
        case abi::PipeFmt::kR8G8Unorm:
        case abi::PipeFmt::kBc1Unorm:
        case abi::PipeFmt::kBc2Unorm:
        case abi::PipeFmt::kBc3Unorm:
            return true;
        default:
            return false;
    }
}

inline uint8_t apply_swz_byte(const uint8_t rgba[4], uint8_t sw) {
    switch (sw) {
        case abi::kPipeSwzR: return rgba[0];
        case abi::kPipeSwzG: return rgba[1];
        case abi::kPipeSwzB: return rgba[2];
        case abi::kPipeSwzA: return rgba[3];
        case abi::kPipeSwz0: return 0u;
        case abi::kPipeSwz1: return 255u;
        default:             return rgba[0];
    }
}

inline void unpack_pixel_rgba8(abi::PipeFmt f, const uint8_t* p, uint8_t out[4]) {
    switch (f) {
        case abi::PipeFmt::kB8G8R8A8Unorm:
        case abi::PipeFmt::kB8G8R8A8Srgb:
            out[0] = p[2]; out[1] = p[1]; out[2] = p[0]; out[3] = p[3]; return;
        case abi::PipeFmt::kR8G8B8A8Unorm:
        case abi::PipeFmt::kR8G8B8A8Srgb:
            out[0] = p[0]; out[1] = p[1]; out[2] = p[2]; out[3] = p[3]; return;
        case abi::PipeFmt::kB5G6R5Unorm: {
            const uint16_t v = static_cast<uint16_t>(p[0] | (static_cast<uint16_t>(p[1]) << 8));
            const uint32_t r = (v >> 11) & 31u, g = (v >> 5) & 63u, b = v & 31u;
            out[0] = static_cast<uint8_t>((r << 3) | (r >> 2));
            out[1] = static_cast<uint8_t>((g << 2) | (g >> 4));
            out[2] = static_cast<uint8_t>((b << 3) | (b >> 2));
            out[3] = 255u;
            return;
        }
        case abi::PipeFmt::kB4G4R4A4Unorm: {
            const uint16_t v = static_cast<uint16_t>(p[0] | (static_cast<uint16_t>(p[1]) << 8));
            out[0] = static_cast<uint8_t>(((v >> 8) & 15u) * 17u);
            out[1] = static_cast<uint8_t>(((v >> 4) & 15u) * 17u);
            out[2] = static_cast<uint8_t>((v & 15u) * 17u);
            out[3] = static_cast<uint8_t>(((v >> 12) & 15u) * 17u);
            return;
        }
        case abi::PipeFmt::kB5G5R5A1Unorm: {
            const uint16_t v = static_cast<uint16_t>(p[0] | (static_cast<uint16_t>(p[1]) << 8));
            const uint32_t r = (v >> 10) & 31u, g = (v >> 5) & 31u, b = v & 31u;
            out[0] = static_cast<uint8_t>((r << 3) | (r >> 2));
            out[1] = static_cast<uint8_t>((g << 3) | (g >> 2));
            out[2] = static_cast<uint8_t>((b << 3) | (b >> 2));
            out[3] = (v & 0x8000u) ? 255u : 0u;
            return;
        }
        case abi::PipeFmt::kR8Unorm:
            out[0] = p[0]; out[1] = 0u; out[2] = 0u; out[3] = 255u; return;
        case abi::PipeFmt::kR8G8Unorm:
            out[0] = p[0]; out[1] = p[1]; out[2] = 0u; out[3] = 255u; return;
        default:
            out[0] = out[1] = out[2] = 0u; out[3] = 255u; return;
    }
}

inline void decode_bc_block_rgba8(abi::PipeFmt f, const uint8_t* blk, uint8_t out_px[16][4]) {
    const bool is_dxt1 = (f == abi::PipeFmt::kBc1Unorm);
    const uint8_t* cblk = is_dxt1 ? blk : (blk + 8u);
    const uint16_t c0 = static_cast<uint16_t>(cblk[0] | (static_cast<uint16_t>(cblk[1]) << 8));
    const uint16_t c1 = static_cast<uint16_t>(cblk[2] | (static_cast<uint16_t>(cblk[3]) << 8));
    uint8_t pal[4][4]{};
    auto unpack565 = [](uint16_t c, uint8_t d[4]) {
        const uint32_t r = (c >> 11) & 31u, g = (c >> 5) & 63u, b = c & 31u;
        d[0] = static_cast<uint8_t>((r << 3) | (r >> 2));
        d[1] = static_cast<uint8_t>((g << 2) | (g >> 4));
        d[2] = static_cast<uint8_t>((b << 3) | (b >> 2));
        d[3] = 255u;
    };
    unpack565(c0, pal[0]);
    unpack565(c1, pal[1]);
    if (!is_dxt1 || c0 > c1) {
        for (uint32_t k = 0; k < 3u; ++k) {
            pal[2][k] = static_cast<uint8_t>((2u * pal[0][k] + pal[1][k] + 1u) / 3u);
            pal[3][k] = static_cast<uint8_t>((pal[0][k] + 2u * pal[1][k] + 1u) / 3u);
        }
        pal[2][3] = 255u;
        pal[3][3] = 255u;
    } else {
        for (uint32_t k = 0; k < 3u; ++k) {
            pal[2][k] = static_cast<uint8_t>((pal[0][k] + pal[1][k]) >> 1);
            pal[3][k] = 0u;
        }
        pal[2][3] = 255u;
        pal[3][3] = 0u;
    }
    const uint32_t cidx = static_cast<uint32_t>(cblk[4]) |
                          (static_cast<uint32_t>(cblk[5]) << 8) |
                          (static_cast<uint32_t>(cblk[6]) << 16) |
                          (static_cast<uint32_t>(cblk[7]) << 24);
    uint8_t apal[8]{};
    uint64_t aidx = 0u;
    if (f == abi::PipeFmt::kBc3Unorm) {
        apal[0] = blk[0];
        apal[1] = blk[1];
        if (apal[0] > apal[1]) {
            for (uint32_t k = 1u; k <= 6u; ++k) {
                apal[k + 1u] = static_cast<uint8_t>(((7u - k) * apal[0] + k * apal[1] + 3u) / 7u);
            }
        } else {
            for (uint32_t k = 1u; k <= 4u; ++k) {
                apal[k + 1u] = static_cast<uint8_t>(((5u - k) * apal[0] + k * apal[1] + 2u) / 5u);
            }
            apal[6] = 0u;
            apal[7] = 255u;
        }
        for (uint32_t b = 0; b < 6u; ++b) {
            aidx |= static_cast<uint64_t>(blk[2u + b]) << (b * 8u);
        }
    }
    for (uint32_t i = 0; i < 16u; ++i) {
        const uint32_t ci = (cidx >> (i * 2u)) & 3u;
        out_px[i][0] = pal[ci][0];
        out_px[i][1] = pal[ci][1];
        out_px[i][2] = pal[ci][2];
        if (is_dxt1) {
            out_px[i][3] = pal[ci][3];
        } else if (f == abi::PipeFmt::kBc2Unorm) {
            const uint8_t nib = (blk[i >> 1] >> ((i & 1u) * 4u)) & 15u;
            out_px[i][3] = static_cast<uint8_t>(nib * 17u);
        } else {
            out_px[i][3] = apal[(aidx >> (i * 3u)) & 7u];
        }
    }
}

// Static C-style trampoline hooks for FbDev.
Result hook_raster(fb::FbDev* d, const P::State& st, const P::Draw& draw) {
    return g_active_pipe ? g_active_pipe->raster(d, st, draw) : Result::kDeclined;
}
Result hook_clear(fb::FbDev* d, const P::State& st, const P::Clear& op) {
    return g_active_pipe ? g_active_pipe->clear(d, st, op) : Result::kDeclined;
}
bool hook_flush(fb::FbDev* d, bool slice_end) {
    return g_active_pipe ? g_active_pipe->flush(d, slice_end) : true;
}
Result hook_present(fb::FbDev* d, uintptr_t start, uint32_t pitch, const P::Rect& r) {
    return g_active_pipe ? g_active_pipe->present(d, start, pitch, r) : Result::kDeclined;
}
bool hook_resolve(fb::FbDev* d, uintptr_t start, uint64_t bytes) {
    return g_active_pipe ? g_active_pipe->resolve(d, start, bytes) : true;
}
void hook_discard(fb::FbDev* d, uintptr_t start, uint64_t bytes) {
    if (g_active_pipe) g_active_pipe->discard(d, start, bytes);
}
void hook_caps(fb::FbDev*, abi::PipeCaps& c) {
    // Report the PowerVR SGX's actual hardware capabilities (OpenGL 2.1 / GLSL 1.20),
    // without advertising GL 3.x/4.x features the silicon cannot execute.
    c.level          = static_cast<uint32_t>(abi::PipeLevel::kSm3);
    c.hw_level       = static_cast<uint32_t>(abi::PipeLevel::kSm3);
    c.features       = abi::kPipeFeatHw | abi::kPipeFeatVertexHw | abi::kPipeFeatFallback |
                       abi::kPipeFeatFlowControl | abi::kPipeFeatNpot | abi::kPipeFeatTexCube;
    c.max_tex_size   = 2048u;
    c.max_cube_size  = 2048u;
    c.max_fs_units   = 4u;
    c.max_vs_units   = 0u;
    c.max_targets    = 1u;
    c.max_attribs    = 16u; // OpenGL 2.1 minimum; libGL maps glTexCoord0..3 to attribs 8..11
    c.max_varyings   = 16u;
    c.max_cbuf_vec4s = 256u;
    c.max_vs_insts   = 0u;  // 0 = no fixed instruction limit
    c.max_fs_insts   = 0u;
    c.max_temps      = 32u;
    c.max_point_size = 0x42800000u; // 64.0f
    c.max_line_width = 0x41800000u; // 16.0f
    c.samples_bits   = 32u; // Hardware ISP VISTEST_VISIBLE0..7 (32-bit counters)
    c.sample_counts  = 1u | 4u; // 1x1 and 2x2 (4x MSAA)
    c.max_aniso      = 16u; // Hardware TAG anisotropic filtering up to 16x
    // 2x2 rotated-grid sample positions (in 1/16 pixel, x | y << 4):
    // sample_pos[1] is the 4-sample entry (index 0=2x, 1=4x, 2=8x, 3=16x).
    c.sample_pos[1][0] = static_cast<uint8_t>(6u  | (2u  << 4));
    c.sample_pos[1][1] = static_cast<uint8_t>(14u | (6u  << 4));
    c.sample_pos[1][2] = static_cast<uint8_t>(2u  | (10u << 4));
    c.sample_pos[1][3] = static_cast<uint8_t>(10u | (14u << 4));
}

uint32_t hook_fmt_caps(fb::FbDev*, abi::PipeFmt f) {
    uint32_t c = P::fmt_is_vertex(f) ? abi::kFmtCapVertex : 0u;
    switch (f) {
        case abi::PipeFmt::kB8G8R8A8Unorm:
        case abi::PipeFmt::kR8G8B8A8Unorm:
            return c | abi::kFmtCapRender | abi::kFmtCapBlend | abi::kFmtCapFilter | abi::kFmtCapMultisample;
        case abi::PipeFmt::kZ24UnormS8Uint:
            return c | abi::kFmtCapRender | abi::kFmtCapMultisample;
        case abi::PipeFmt::kB5G6R5Unorm:
        case abi::PipeFmt::kB4G4R4A4Unorm:
        case abi::PipeFmt::kB5G5R5A1Unorm:
        case abi::PipeFmt::kR8Unorm:
        case abi::PipeFmt::kR8G8Unorm:
        case abi::PipeFmt::kB8G8R8A8Srgb:
        case abi::PipeFmt::kR8G8B8A8Srgb:
        case abi::PipeFmt::kBc1Unorm:
        case abi::PipeFmt::kBc2Unorm:
        case abi::PipeFmt::kBc3Unorm:
            return c | abi::kFmtCapFilter;
        default:
            return c;
    }
}

P::Query* hook_query_create(fb::FbDev*, abi::PipeQueryType type, uint32_t stream) {
    return g_active_pipe ? g_active_pipe->query_create(type, stream) : nullptr;
}
void hook_query_destroy(fb::FbDev*, P::Query* q) {
    if (g_active_pipe) g_active_pipe->query_destroy(q);
}
bool hook_query_begin(fb::FbDev*, P::Query* q) {
    return g_active_pipe ? g_active_pipe->query_begin(q) : false;
}
bool hook_query_end(fb::FbDev*, P::Query* q) {
    return g_active_pipe ? g_active_pipe->query_end(q) : false;
}
fb::QueryState hook_query_result(fb::FbDev* d, P::Query* q, bool wait, uint64_t& value) {
    return g_active_pipe ? g_active_pipe->query_result(d, q, wait, value) : fb::QueryState::kLost;
}

} // namespace

bool Pipe::init(Device* dev, bool scanout_in_sgx_surface0) {
    dev_ = dev;
    scanout_at_surf0_ = scanout_in_sgx_surface0;
    pass_active_ = false;
    deferred_clear_ = false;
    resident_valid_ = false;
    resident_depth_valid_ = false;
    resident_cpu_inval_ = false;
    hw_draws_ = 0u;
    hw_clears_ = 0u;
    hw_presents_ = 0u;
    usse_cursor_ = kUsseFragPoolOff;
    frag_cache_count_ = 0u;
    usse_dirty_ = false;
    tex_cursor_ = 4096u;
    tex_cache_count_ = 0u;
    tex_dirty_start_ = 0u;
    tex_dirty_end_ = 0u;
    direct_clean_count_ = 0u;
    pass_samples_ = 1u;
    active_vis_query_ = nullptr;
    pass_vis_used_mask_ = 0u;
    pending_vis_mask_ = 0u;
    next_vis_reg_ = 0u;
    pass_seq_ = 1u;
    completed_pass_seq_ = 0u;
    for (uint32_t i = 0u; i < kMaxQueries; ++i) queries_[i] = {};
    reset_pass_buffers();
    return dev_ && dev_->threed_ready();
}

void Pipe::attach(fb::FbDev& fb) {
    g_active_pipe          = this;
    fb_cpu_base_           = reinterpret_cast<uintptr_t>(fb.pixels);
    fb_vram_bytes_         = fb.vram_bytes;
    fb_fb_bytes_           = fb.fb_bytes;
    if (scanout_at_surf0_) {
        dev_->set_surface_cpu(fb.pixels);
        fb.pipe_tex_row_align = static_cast<uint32_t>(dev_->core().tex_align) * 4u;
    }
    fb.pipe_raster         = hook_raster;
    fb.pipe_raster_clear   = hook_clear;
    fb.pipe_raster_flush   = hook_flush;
    fb.pipe_raster_present = scanout_at_surf0_ ? hook_present : nullptr;
    fb.pipe_resolve_host   = hook_resolve;
    fb.pipe_discard_host   = hook_discard;
    fb.pipe_caps           = hook_caps;
    fb.pipe_fmt_caps       = hook_fmt_caps;
    fb.pipe_query_create   = hook_query_create;
    fb.pipe_query_destroy  = hook_query_destroy;
    fb.pipe_query_begin    = hook_query_begin;
    fb.pipe_query_end      = hook_query_end;
    fb.pipe_query_result   = hook_query_result;
    fb.pipe_buf_sys        = true;
    fb.hw_3d_accel         = true;
    fb.hw_depth24          = true;
}

bool Pipe::try_direct_vram_off(const P::Surface& s, uint32_t& out_vram_off) const {
    if (!dev_ || !scanout_at_surf0_ || fb_cpu_base_ == 0u) return false;
    if (s.fmt != abi::PipeFmt::kB8G8R8A8Unorm || s.samples > 1u) return false;
    // The PBE emits 16x16 tiles and requires rows of whole CoreDesc::tex_align pixels.
    // Restrict direct-VRAM rendering to whole, tile-aligned surfaces so tile overhang never clobbers
    // pixels outside a single-buffered sub-window on surf0.
    if (s.mem.vram < fb_cpu_base_ || s.pitch == 0u || (s.pitch & (dev_->core().tex_align * 4u - 1u)) != 0u) return false;
    const uint64_t off = s.mem.vram - fb_cpu_base_;
    if ((off & 0xFFFu) != 0u || (s.height & 15u) != 0u) return false;
    const bool offscreen_bo = (fb_fb_bytes_ != 0u && off >= fb_fb_bytes_);
    if (!offscreen_bo && (s.width * 4u != s.pitch || (s.width & 15u) != 0u)) return false;
    if (s.pitch < s.width * 4u) return false;
    const uint64_t bytes = static_cast<uint64_t>(s.pitch) * s.height;
    if (bytes == 0u || off + bytes > fb_vram_bytes_ || off + bytes > dev_->surface_mapped_bytes()) {
        return false;
    }
    out_vram_off = static_cast<uint32_t>(off);
    return true;
}

void Pipe::reset_pass_buffers() {
    ndraws_          = 0u;
    vtx_cursor_      = kVtxDataOff;
    idx_cursor_      = kVtxIdxOff;
    vtx_usse_cursor_ = kUsseVtxPoolOff;
    vtx_dedup_count_ = 0u;
}

void Pipe::latch_completed_queries(bool ok, uint8_t failed_mask) {
    if (!dev_) return;
    const uint8_t pmask = pending_vis_mask_ | failed_mask;
    pending_vis_mask_ = 0u;
    completed_pass_seq_ = pass_seq_;
    for (uint32_t i = 0u; i < kMaxQueries; ++i) {
        SgxQuery& q = queries_[i];
        if (!q.in_use || q.resolved) continue;
        if (!ok && q.reg >= 0 && (pmask & (1u << static_cast<uint32_t>(q.reg))) != 0u) {
            q.lost = true;
            if (!q.active) {
                q.resolved = true;
                q.reg = -1;
            }
            continue;
        }
        if (q.active) continue;
        if (q.end_pass_seq <= completed_pass_seq_ && q.reg >= 0) {
            const uint64_t now = dev_->vistest_accum(static_cast<uint32_t>(q.reg));
            if (now >= q.start_count) q.accum += (now - q.start_count);
            q.resolved = true;
            q.reg = -1;
        }
    }
}

bool Pipe::complete_pending_3d(bool wait_2d, uint32_t who) {
    if (!dev_) return true;
    bool ok = true;
    if (dev_->threed_pending()) {
        prof_wait3d_who_ |= who;
        const uint64_t t0 = dev_->time_us();
        ok = dev_->threed_wait_idle();
        const uint64_t dt = dev_->time_us() - t0;
        prof_submit_us_ += dt;
        prof_wait3d_us_ += dt;
        latch_completed_queries(ok);
    }
    if (pending_present_) {
        pending_present_ = false;
        if (ok && pending_present_display_ && pending_present_stride_px_ > 0u) {
            const uint32_t src_off = pending_present_src_off_;
            const uint32_t src_stride = pending_present_stride_px_ * 4u;
            const auto& r = pending_present_rect_;
            const uint64_t t_p0 = dev_->time_us();
            const CopyConfig rect = { .dx = r.x, .dy = r.y, .sx = r.x, .sy = r.y, .w = r.w, .h = r.h };
            (void)dev_->copy_surface(0u, pending_present_display_->pitch, src_off, src_stride, rect, wait_2d);
            prof_present_us_ += dev_->time_us() - t_p0;
            resident_presented_ = true;
        }
    } else if (wait_2d) {
        (void)dev_->copy_wait_idle();
    }
    return ok;
}

bool Pipe::poll_pending_3d(bool& out_ok) {
    out_ok = true;
    if (!dev_ || !dev_->threed_pending()) return true;
    const uint64_t t0 = dev_->time_us();
    if (!dev_->threed_poll_idle(out_ok)) return false;
    const uint64_t dt = dev_->time_us() - t0;
    prof_submit_us_ += dt;
    prof_wait3d_us_ += dt;
    latch_completed_queries(out_ok);
    if (pending_present_) {
        pending_present_ = false;
        if (out_ok && pending_present_display_ && pending_present_stride_px_ > 0u) {
            const uint32_t src_off = pending_present_src_off_;
            const uint32_t src_stride = pending_present_stride_px_ * 4u;
            const auto& r = pending_present_rect_;
            const uint64_t t_p0 = dev_->time_us();
            const CopyConfig rect = { .dx = r.x, .dy = r.y, .sx = r.x, .sy = r.y, .w = r.w, .h = r.h };
            (void)dev_->copy_surface(0u, pending_present_display_->pitch, src_off, src_stride, rect, false);
            prof_present_us_ += dev_->time_us() - t_p0;
            resident_presented_ = true;
        }
    }
    return true;
}

bool Pipe::wait_idle() {
    return complete_pending_3d(true, 1u << 1);
}

bool Pipe::flush_for_flip(uint32_t vram_off) {
    if (!dev_ || !dev_->threed_ready()) return true;
    if (pass_active_) {
        uint32_t pass_vram = 0u;
        const bool same_target = try_direct_vram_off(pass_color_, pass_vram) && pass_vram == vram_off;
        if (!execute_pass(false, same_target, false)) return false;
    }
    if (!complete_pending_3d(true, 1u << 1)) return false;
    // What could not be rendered in place is still in the render target
    if (!resident_valid_ || resident_color_.mem.vram != fb_cpu_base_ + vram_off) return true;
    return copy_target_to_display() || copy_target_to_host();
}

bool Pipe::evict_textures(uint64_t start, uint64_t bytes) {
    for (uint32_t i = 0u; i < tex_cache_count_; ) {
        const auto& e = tex_cache_[i];
        if (e.mem_start < start + bytes && start < e.mem_start + e.mem_size) {
            tex_cache_[i] = tex_cache_[--tex_cache_count_];
        } else {
            ++i;
        }
    }
    bool hit_direct = false;
    for (uint32_t i = 0u; i < direct_clean_count_; ) {
        const auto& e = direct_clean_[i];
        if (e.mem_start < start + bytes && start < e.mem_start + e.mem_size) {
            direct_clean_[i] = direct_clean_[--direct_clean_count_];
            hit_direct = true;
        } else {
            ++i;
        }
    }
    return hit_direct;
}

// By the GPU, for a surface in the display's memory; false leaves the target resident
bool Pipe::copy_target_to_display() {
    const P::Surface& s = resident_color_;
    if (!scanout_at_surf0_ || s.samples > 1u || s.mem.vram < fb_cpu_base_ || s.mem.vram - fb_cpu_base_ >= dev_->surface_mapped_bytes()) return false;
    const CopyConfig rect = { .dx = 0u, .dy = 0u, .sx = 0u, .sy = 0u, .w = s.width, .h = s.height };
    if (!dev_->copy_surface(static_cast<uint32_t>(s.mem.vram - fb_cpu_base_), s.pitch, dev_->target_surface_off(),
                            resident_stride_px_ * 4u, rect, true)) return false;
    evict_textures(s.mem.vram, s.mem.size);
    resident_valid_ = false;
    return true;
}

bool Pipe::copy_target_to_host() {
    if (!complete_pending_3d(true, 1u << 5)) return false;
    if (!resident_valid_ || !dev_ || !dev_->target_buf()) return true;
    const auto& s = resident_color_;
    if (!fb::raster32::valid_surface(s)) {
        resident_valid_ = false;
        return true;
    }
    const uint32_t src_pitch = resident_stride_px_ * 4u;
    const uint8_t* src = dev_->target_buf();
    if (!resident_cpu_inval_) {
        dev_->inval_cache(src, src_pitch * s.height);
        resident_cpu_inval_ = true;
    }
    const uint32_t row_bytes = s.width * 4u;
    const uint32_t planes = (s.samples > 1u && s.sample_stride > 0u) ? s.samples : 1u;
    for (uint32_t sp = 0u; sp < planes; ++sp) {
        const uint64_t plane_off = static_cast<uint64_t>(sp) * s.sample_stride;
        if (plane_off + static_cast<uint64_t>(s.height - 1u) * s.pitch + row_bytes > s.mem.size) break;
        for (uint32_t y = 0; y < s.height; ++y) {
            uint8_t* dst = reinterpret_cast<uint8_t*>(
                static_cast<uintptr_t>(s.mem.vram + plane_off + static_cast<uint64_t>(y) * s.pitch));
            const uint8_t* srow = src + static_cast<size_t>(y) * src_pitch;
            __builtin_memcpy(dst, srow, row_bytes);
        }
    }
    // Host memory for resident_color_ was just updated (e.g. FBO RTT): evict any stale tex_cache_ copies!
    evict_textures(s.mem.vram, s.mem.size);
    resident_valid_ = false;
    return true;
}

bool Pipe::copy_depth_to_host() {
    if (!complete_pending_3d(true, 1u << 6)) return false;
    if (!resident_depth_valid_ || !dev_ || !dev_->depth_buf()) return true;
    const auto& s = resident_zs_;
    if (!fb::raster32::valid_surface(s) || s.fmt != abi::PipeFmt::kZ24UnormS8Uint || s.samples > 1u) {
        resident_depth_valid_ = false;
        return true;
    }
    const uint32_t z_stride_px = dev_->depth_stride_px(s.width);
    const uint32_t src_pitch = z_stride_px * 4u;
    const uint8_t* src = dev_->depth_buf();
    if (!resident_zs_cpu_inval_) {
        dev_->inval_cache(src, src_pitch * ((s.height + 15u) & ~15u));
        resident_zs_cpu_inval_ = true;
    }
    const uint32_t row_bytes = s.width * 4u;
    const uint32_t planes = (s.samples > 1u && s.sample_stride > 0u) ? s.samples : 1u;
    for (uint32_t sp = 0u; sp < planes; ++sp) {
        const uint64_t plane_off = static_cast<uint64_t>(sp) * s.sample_stride;
        if (plane_off + static_cast<uint64_t>(s.height - 1u) * s.pitch + row_bytes > s.mem.size) break;
        for (uint32_t y = 0; y < s.height; ++y) {
            uint8_t* dst = reinterpret_cast<uint8_t*>(
                static_cast<uintptr_t>(s.mem.vram + plane_off + static_cast<uint64_t>(y) * s.pitch));
            const uint8_t* srow = src + static_cast<size_t>(y) * src_pitch;
            __builtin_memcpy(dst, srow, row_bytes);
        }
    }
    resident_depth_valid_ = false;
    return true;
}

bool Pipe::copy_host_to_target(const P::Surface& surf) {
    if (!dev_ || !fb::raster32::valid_surface(surf)) return false;
    (void)dev_->copy_wait_idle();
    const uint32_t sp = dev_->color_stride_px(surf.width);
    const uint32_t bytes = dev_->target_bytes_for(sp, surf.height);
    if (!dev_->ensure_target_buf(bytes)) return false;
    uint8_t* dst = dev_->target_buf();
    const uint32_t dst_pitch = sp * 4u;
    const uint32_t row_bytes = surf.width * 4u;
    for (uint32_t y = 0u; y < surf.height; ++y) {
        const uint8_t* srow = fb::raster32::at(surf, 0u, y);
        __builtin_memcpy(dst + static_cast<size_t>(y) * dst_pitch, srow, row_bytes);
    }
    dev_->clean_cache(dst, static_cast<size_t>(surf.height) * dst_pitch);
    return true;
}

bool Pipe::copy_host_to_depth(const P::Surface& zs) {
    if (!dev_ || !fb::raster32::valid_surface(zs) || zs.fmt != abi::PipeFmt::kZ24UnormS8Uint) return false;
    const uint32_t z_stride_px = dev_->depth_stride_px(zs.width);
    const uint32_t z_h = (zs.height + 15u) & ~15u;
    const uint32_t bytes = z_stride_px * z_h * 4u;
    if (!dev_->ensure_depth_buf(bytes)) return false;
    uint8_t* dst = dev_->depth_buf();
    const uint32_t dst_pitch = z_stride_px * 4u;
    const uint32_t row_bytes = zs.width * 4u;
    for (uint32_t y = 0; y < zs.height; ++y) {
        const uint8_t* srow = fb::raster32::at(zs, 0u, y);
        __builtin_memcpy(dst + static_cast<size_t>(y) * dst_pitch, srow, row_bytes);
    }
    dev_->clean_cache(dst, bytes);
    return true;
}

bool Pipe::execute_pass(bool for_cpu_read, bool discard_zs, bool async_3d) {
    if (!pass_active_ || !dev_) return true;
    if (!complete_pending_3d(false, 1u << 0)) return false;
    if (ndraws_ == 0u && !pass_clear_color_en_ && !pass_clear_depth_en_ && !pass_clear_stencil_en_) {
        pass_active_ = false;
        return true;
    }

    const uint32_t w = pass_color_.width;
    const uint32_t h = pass_color_.height;
    uint32_t direct_vram_off = 0u;
    const bool direct_vram = try_direct_vram_off(pass_color_, direct_vram_off);
    const uint32_t sp = direct_vram ? (pass_color_.pitch / 4u) : pass_stride_px_;
    if (!direct_vram && !dev_->ensure_target_buf(dev_->target_bytes_for(sp, h))) {
        pass_active_ = false;
        reset_pass_buffers();
        return false;
    }
    const uint32_t z_bytes = static_cast<uint32_t>(dev_->depth_bytes_for(w, h, pass_samples_));
    const bool need_z_buf = (pass_samples_ == kMsaa1x) || pass_zs_.valid();
    if (need_z_buf && !dev_->ensure_depth_buf(z_bytes)) {
        pass_active_ = false;
        pass_vis_used_mask_ = 0u;
        reset_pass_buffers();
        return false;
    }

    // If this pass draws over existing host pixels (no clear and not already resident in target_buf),
    // upload the host pixels into target_buf first so SGX's loadback background object preserves them!
    // Direct-VRAM passes already render in-place into the live GTT VRAM BO, so no upload is needed.
    if (!direct_vram && pass_needs_bg_load_) {
        if (!(resident_valid_ && same_surface(resident_color_, pass_color_) && resident_stride_px_ == sp)) {
            const uint64_t t0 = dev_->time_us();
            const bool ok_bg = copy_host_to_target(pass_color_);
            prof_zup_us_ += dev_->time_us() - t0;
            if (!ok_bg) {
                pass_active_ = false;
                reset_pass_buffers();
                return false;
            }
        }
    }

    // If this pass uses depth or stencil without clearing what it reads, and Z/S is not already resident,
    // upload host Z/S to depth_buf and enable ZLS load so untouched aspects/tiles keep their host values!
    bool load_z = pass_needs_z_load_;
    const bool need_zs_load = (!pass_clear_depth_en_) || (pass_uses_stencil_ && !pass_clear_stencil_en_);
    if (pass_samples_ == kMsaa1x && pass_zs_.valid() && need_zs_load && !load_z) {
        const uint64_t t0 = dev_->time_us();
        if (copy_host_to_depth(pass_zs_)) {
            load_z = true;
        }
        prof_zup_us_ += dev_->time_us() - t0;
    }

    // Clean ONLY newly uploaded textures in tex_buf_ (cross-frame persistent cache!).
    if (tex_dirty_end_ > tex_dirty_start_) {
        dev_->clean_tex(tex_dirty_start_, tex_dirty_end_ - tex_dirty_start_);
        tex_dirty_start_ = 0u;
        tex_dirty_end_ = 0u;
    }

    const Layout& va = *dev_->core().layout;
    FrameConfig cfg{};
    cfg.core           = &dev_->core();
    cfg.width          = w;
    cfg.height         = h;
    cfg.stride_px      = sp;
    cfg.target_fmt     = (pass_color_.fmt == abi::PipeFmt::kR8G8B8A8Unorm) ? kFmtBgr8888 : kFmt8888;
    cfg.target_va      = direct_vram ? (va.surface + direct_vram_off) : va.target;
    cfg.depth_va       = va.depth;
    cfg.dummy_tex_va   = va.tex;
    cfg.clear_color_en = pass_clear_color_en_;
    cfg.clear_color    = pass_clear_color_;
    const bool store_z = !discard_zs && pass_zs_.valid() &&
                         (pass_writes_depth_ || pass_clear_depth_en_ || pass_clear_stencil_en_);
    cfg.clear_depth_en   = pass_clear_depth_en_;
    cfg.clear_depth      = pass_clear_depth_;
    cfg.clear_stencil_en = pass_clear_stencil_en_;
    cfg.clear_stencil    = pass_clear_stencil_;
    cfg.store_depth      = store_z;
    cfg.load_depth       = load_z;
    cfg.samples          = pass_samples_;
    cfg.vistest          = (pass_vis_used_mask_ != 0u);
    cfg.scissor_en       = pass_scissor_en_;
    cfg.sc_x             = pass_scissor_.x;
    cfg.sc_y             = pass_scissor_.y;
    cfg.sc_w             = pass_scissor_.w;
    cfg.sc_h             = pass_scissor_.h;
    cfg.vtx_dirty_bytes      = (vtx_cursor_ > kVtxDataOff) ? (vtx_cursor_ - kVtxDataOff) : 0u;
    cfg.idx_dirty_bytes      = (idx_cursor_ > kVtxIdxOff) ? (idx_cursor_ - kVtxIdxOff) : 0u;
    cfg.usse_dirty_bytes     = usse_dirty_ ? (usse_cursor_ - kUsseFragPoolOff) : 0u;
    cfg.vtx_usse_dirty_bytes = (vtx_usse_cursor_ > kUsseVtxPoolOff) ? (vtx_usse_cursor_ - kUsseVtxPoolOff) : 0u;
    cfg.inval_target_cpu     = !direct_vram && for_cpu_read;

    const uint8_t vis_mask = pass_vis_used_mask_;
    const uint64_t t_sub0 = dev_->time_us();
    const bool ok = async_3d ? dev_->submit_3d_async(cfg, draws_, ndraws_)
                             : dev_->submit_3d(cfg, draws_, ndraws_);
    prof_submit_us_ += dev_->time_us() - t_sub0;
    ++prof_frames_;
    usse_dirty_ = false;
    if (ok) {
        if (async_3d) {
            pending_vis_mask_ = vis_mask;
        } else {
            latch_completed_queries(true);
        }
        ++pass_seq_;
        if (direct_vram) {
            direct_vram_valid_     = true;
            direct_vram_color_     = pass_color_;
            direct_vram_off_       = direct_vram_off;
            direct_vram_stride_px_ = sp;
            evict_textures(pass_color_.mem.vram, pass_color_.mem.size);
        } else {
            resident_valid_        = true;
            resident_presented_    = false;
            resident_cpu_inval_    = for_cpu_read;
            resident_color_        = pass_color_;
            resident_stride_px_    = sp;
        }
        if (store_z) {
            resident_depth_valid_  = true;
            resident_zs_cpu_inval_ = false;
            resident_zs_           = pass_zs_;
        } else if (discard_zs) {
            resident_depth_valid_  = false;
        }
    } else if (vis_mask != 0u) {
        latch_completed_queries(false, vis_mask);
    }

    pass_active_ = false;
    pass_samples_ = 1u;
    pass_vis_used_mask_ = 0u;
    pass_clear_color_en_ = false;
    pass_clear_depth_en_ = false;
    pass_clear_stencil_en_ = false;
    pass_clear_scissored_ = false;
    pass_uses_stencil_ = false;
    pass_needs_bg_load_ = false;
    pass_needs_z_load_ = false;
    pass_writes_depth_ = false;
    reset_pass_buffers();
    return ok;
}

bool Pipe::upload_texture(fb::FbDev* display, const P::TexBinding& binding, DrawTexUnit& out_unit) {
    if (!binding.bound() || !dev_) return false;
    const auto& t = binding.tex;
    const auto& s = binding.samp;
    const bool is_cube = (t.target == abi::PipeTexTarget::kCube);
    if ((t.target != abi::PipeTexTarget::k2D && !is_cube) || t.driver_layout || t.driver_zs || t.samples > 1u || t.stencil) {
        decline_mask_ |= 1u << 16;
        return false;
    }
    if (is_cube && P::view_layers(t) < 6u) {
        decline_mask_ |= 1u << 16;
        return false;
    }
    if (s.compare != abi::kPipeNone || s.unnormalized || s.cube_faces ||
        s.lod_bias < -3.875f || s.lod_bias > 4.0f) {
        decline_mask_ |= 1u << 18;
        return false;
    }
    if (t.width == 0u || t.height == 0u || t.width > 2048u || t.height > 2048u || t.base_level >= t.levels) {
        decline_mask_ |= 1u << 20;
        return false;
    }
    if (!t.mem.vram || t.mem.vram > UINTPTR_MAX) {
        decline_mask_ |= 1u << 21;
        return false;
    }

    // If this texture's backing buffer was just rendered to by SGX (FBO RTT), flush & resolve it first
    // and evict any stale cached copy!
    bool rtt_updated = false;
    if (pass_active_ && overlaps_mem(pass_color_.mem, t.mem.vram, t.mem.size)) {
        if (!flush(display, false)) return false;
        rtt_updated = true;
    }
    if (resident_valid_ && overlaps_mem(resident_color_.mem, t.mem.vram, t.mem.size)) {
        if (!copy_target_to_host()) return false;
        rtt_updated = true;
    }
    if (rtt_updated) {
        for (uint32_t i = 0u; i < tex_cache_count_; ) {
            const auto& e = tex_cache_[i];
            if (e.mem_start < t.mem.vram + t.mem.size && t.mem.vram < e.mem_start + e.mem_size) {
                tex_cache_[i] = tex_cache_[--tex_cache_count_];
            } else {
                ++i;
            }
        }
    }

    const uint32_t base_w = (t.width >> t.base_level) ? (t.width >> t.base_level) : 1u;
    const uint32_t base_h = (t.height >> t.base_level) ? (t.height >> t.base_level) : 1u;
    const uint32_t swz_key = (static_cast<uint32_t>(t.swizzle[0]) << 24) |
                             (static_cast<uint32_t>(t.swizzle[1]) << 16) |
                             (static_cast<uint32_t>(t.swizzle[2]) << 8) |
                             static_cast<uint32_t>(t.swizzle[3]);
    const bool identity_swz = (t.swizzle[0] == abi::kPipeSwzR && t.swizzle[1] == abi::kPipeSwzG &&
                               t.swizzle[2] == abi::kPipeSwzB && t.swizzle[3] == abi::kPipeSwzA);

    bool direct_ok = identity_swz;
    const uint32_t direct_fmt = direct_ok ? map_tex_fmt(t.fmt, direct_ok) : kFmtBgr8888;
    const bool needs_convert = !direct_ok;
    if (needs_convert && !can_unpack_rgba8(t.fmt)) {
        decline_mask_ |= 1u << 22;
        decline_detail_ = static_cast<uint32_t>(t.fmt);
        return false;
    }
    const uint32_t hw_fmt = needs_convert ? kFmtBgr8888 : direct_fmt;
    const uint32_t bpp = format_bpp(hw_fmt);

    // Mipmaps & Cube Maps: SGX535 TAG supports mipmapping and cube maps (CEM) on power-of-two twiddled surfaces.
    const bool want_mip = (s.mip != abi::PipeMipFilter::kNone) && (t.levels > t.base_level + 1u) &&
                          (t.max_level > t.base_level);
    const int lw0 = exact_log2_u32(base_w);
    const int lh0 = exact_log2_u32(base_h);
    if (is_cube && (lw0 < 0 || lh0 < 0 || base_w != base_h)) {
        decline_mask_ |= 1u << 20;
        return false;
    }
    const bool use_twiddled = is_cube || (want_mip && (lw0 >= 0 && lh0 >= 0));
    uint32_t nlevels = 1u;
    if (use_twiddled && (want_mip || (is_cube && t.levels > t.base_level + 1u && t.max_level > t.base_level))) {
        const uint32_t last_lvl = (t.max_level < t.levels - 1u) ? t.max_level : (t.levels - 1u);
        nlevels = (last_lvl - t.base_level) + 1u;
        if (nlevels > 12u) nlevels = 12u;
    }
    const uint32_t nfaces = is_cube ? 6u : 1u;

    const uint32_t hw_stride = use_twiddled ? 0u : linear_stride(dev_->core(), hw_fmt, base_w);
    const uint32_t src_pitch0 = P::linear_pitch(t, t.base_level);
    const uint64_t src_off0 = P::linear_offset(t, t.base_level, t.first_layer);
    const auto* src_base0 = reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(t.mem.vram + src_off0));

    // Zero-copy direct GTT VRAM texture sampling: when the texture BO already lives in the SGX
    // linear surface window (va.surface + off) with native aligned linear stride, sample it
    // directly with zero memcpy into tex_buf_ and zero tex_buf_ wraparound 3D stalls!
    uint32_t gpu_va = 0u;
    if (scanout_at_surf0_ && !needs_convert && !use_twiddled && nfaces == 1u && nlevels == 1u &&
        fb_cpu_base_ != 0u && t.mem.vram >= fb_cpu_base_) {
        const uint64_t voff = (t.mem.vram - fb_cpu_base_) + src_off0;
        const uint64_t vbytes = static_cast<uint64_t>(hw_stride) * base_h;
        if (src_pitch0 == hw_stride && (voff & 63u) == 0u && vbytes > 0u &&
            voff + vbytes <= fb_vram_bytes_ && voff + vbytes <= dev_->surface_mapped_bytes()) {
            gpu_va = dev_->core().layout->surface + static_cast<uint32_t>(voff);
            bool already_clean = false;
            for (uint32_t i = 0u; i < direct_clean_count_; ++i) {
                if (direct_clean_[i].mem_start == static_cast<uintptr_t>(t.mem.vram) &&
                    direct_clean_[i].serial == t.serial) {
                    already_clean = true;
                    break;
                }
            }
            if (!already_clean) {
                dev_->clean_cache(src_base0, static_cast<size_t>(vbytes));
                uint32_t slot = direct_clean_count_;
                for (uint32_t i = 0u; i < direct_clean_count_; ++i) {
                    if (direct_clean_[i].mem_start == static_cast<uintptr_t>(t.mem.vram)) {
                        slot = i;
                        break;
                    }
                }
                if (slot == kDirectCleanSize) slot = kDirectCleanSize - 1u;
                else if (slot == direct_clean_count_) ++direct_clean_count_;
                direct_clean_[slot] = { static_cast<uintptr_t>(t.mem.vram), t.mem.size, t.serial };
            }
        }
    }

    // Check persistent cross-frame texture cache (move hit toward front for MRU locality).
    for (uint32_t i = 0u; gpu_va == 0u && i < tex_cache_count_; ++i) {
        const auto& e = tex_cache_[i];
        if (e.src_base == src_base0 && e.width == base_w && e.height == base_h &&
            e.src_pitch == src_pitch0 && e.swz_key == swz_key && e.serial == t.serial &&
            e.fmt == static_cast<uint16_t>(t.fmt) && e.target == static_cast<uint8_t>(t.target) &&
            e.base_level == t.base_level && e.nlevels == nlevels && e.twiddled == (use_twiddled ? 1u : 0u)) {
            gpu_va = e.gpu_va;
            if (i > 0u) {
                TexCacheEntry tmp = tex_cache_[i];
                tex_cache_[i] = tex_cache_[0];
                tex_cache_[0] = tmp;
            }
            break;
        }
    }

    if (gpu_va == 0u) {
        uint32_t face_bytes = 0u;
        uint32_t hw_bytes = 0u;
        if (use_twiddled) {
            face_bytes = twiddle_level_offset(base_w, base_h, nlevels) * bpp;
            if (is_cube) {
                // EURASIA_TAG_CUBEMAP_FACE_ALIGN: 2048-byte face stride for mipmapped cubes above threshold
                // (16 texels at 1 bpp, 8 texels at 2/4 bpp); unmipmapped cubes are packed (sgx_resource.c:215).
                const uint32_t thresh = (bpp == 1u) ? 16u : 8u;
                if (nlevels > 1u && base_w > thresh) {
                    face_bytes = (face_bytes + 2047u) & ~2047u;
                }
            }
            hw_bytes = face_bytes * nfaces;
        } else {
            hw_bytes = hw_stride * base_h;
        }
        uint32_t aligned_off = (tex_cursor_ + 63u) & ~63u;
        if (aligned_off + hw_bytes > dev_->tex_bytes()) {
            // Pool full: flush any pending draws using prior textures, wait for in-flight 3D, then reset pool cleanly.
            if (pass_active_ && ndraws_ > 0u) {
                if (!execute_pass(false)) return false;
            }
            if (!complete_pending_3d(false, 1u << 8)) return false;
            tex_cursor_ = 4096u;
            tex_cache_count_ = 0u;
            tex_dirty_start_ = 0u;
            tex_dirty_end_ = 0u;
            aligned_off = 4096u;
            if (aligned_off + hw_bytes > dev_->tex_bytes()) {
                decline_mask_ |= 1u << 23;
                return false;
            }
        }

        uint8_t* dst_base_all = dev_->tex_buf() + aligned_off;
        const uint32_t src_bpp = P::fmt_info(t.fmt).bytes;
        const bool bc = is_bc_fmt(t.fmt);
        const uint32_t bc_blk_bytes = (t.fmt == abi::PipeFmt::kBc1Unorm) ? 8u : 16u;

        for (uint32_t face = 0u; face < nfaces; ++face) {
            uint8_t* dst_root = dst_base_all + static_cast<size_t>(face) * face_bytes;
            for (uint32_t li = 0u; li < nlevels; ++li) {
                const uint32_t lvl = t.base_level + li;
                const uint32_t lw = (t.width >> lvl) ? (t.width >> lvl) : 1u;
                const uint32_t lh = (t.height >> lvl) ? (t.height >> lvl) : 1u;
                const uint32_t spitch = P::linear_pitch(t, lvl);
                const uint64_t soff = P::linear_offset(t, lvl, t.first_layer + face);
                const uint32_t srows = bc ? ((lh + 3u) >> 2) : lh;
                const uint32_t srow_bytes = bc ? (((lw + 3u) >> 2) * bc_blk_bytes) : (lw * src_bpp);
                if (srows > 0u && soff + static_cast<uint64_t>(srows - 1u) * spitch + srow_bytes > t.mem.size) {
                    decline_mask_ |= 1u << 23;
                    return false;
                }
                const auto* sbase = reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(t.mem.vram + soff));
                uint8_t* dst_lvl = use_twiddled ? (dst_root + twiddle_level_offset(base_w, base_h, li) * bpp) : dst_root;
                const uint32_t log2w = use_twiddled ? static_cast<uint32_t>(exact_log2_u32(lw)) : 0u;
                const uint32_t log2h = use_twiddled ? static_cast<uint32_t>(exact_log2_u32(lh)) : 0u;

                if (!needs_convert && !use_twiddled) {
                    const uint32_t row_bytes = lw * bpp;
                    for (uint32_t y = 0; y < lh; ++y) {
                        __builtin_memcpy(dst_lvl + static_cast<size_t>(y) * hw_stride,
                                         sbase + static_cast<size_t>(y) * spitch, row_bytes);
                    }
                } else if (!needs_convert && use_twiddled) {
                    for (uint32_t y = 0; y < lh; ++y) {
                        const uint8_t* srow = sbase + static_cast<size_t>(y) * spitch;
                        for (uint32_t x = 0; x < lw; ++x) {
                            const uint32_t ti = twiddle_index(x, y, log2w, log2h);
                            __builtin_memcpy(dst_lvl + static_cast<size_t>(ti) * bpp,
                                             srow + static_cast<size_t>(x) * bpp, bpp);
                        }
                    }
                } else if (bc) {
                    const uint32_t bx_cnt = (lw + 3u) >> 2;
                    const uint32_t by_cnt = (lh + 3u) >> 2;
                    for (uint32_t by = 0; by < by_cnt; ++by) {
                        const uint8_t* brow = sbase + static_cast<size_t>(by) * spitch;
                        for (uint32_t bx = 0; bx < bx_cnt; ++bx) {
                            uint8_t px[16][4];
                            decode_bc_block_rgba8(t.fmt, brow + static_cast<size_t>(bx) * bc_blk_bytes, px);
                            for (uint32_t py = 0; py < 4u; ++py) {
                                const uint32_t y = by * 4u + py;
                                if (y >= lh) break;
                                for (uint32_t px_i = 0; px_i < 4u; ++px_i) {
                                    const uint32_t x = bx * 4u + px_i;
                                    if (x >= lw) break;
                                    const uint8_t* c = px[py * 4u + px_i];
                                    uint8_t out_c[4] = {
                                        identity_swz ? c[0] : apply_swz_byte(c, t.swizzle[0]),
                                        identity_swz ? c[1] : apply_swz_byte(c, t.swizzle[1]),
                                        identity_swz ? c[2] : apply_swz_byte(c, t.swizzle[2]),
                                        identity_swz ? c[3] : apply_swz_byte(c, t.swizzle[3]),
                                    };
                                    uint8_t* dp = use_twiddled
                                        ? (dst_lvl + static_cast<size_t>(twiddle_index(x, y, log2w, log2h)) * 4u)
                                        : (dst_lvl + static_cast<size_t>(y) * hw_stride + static_cast<size_t>(x) * 4u);
                                    dp[0] = out_c[0]; dp[1] = out_c[1]; dp[2] = out_c[2]; dp[3] = out_c[3];
                                }
                            }
                        }
                    }
                } else {
                    for (uint32_t y = 0; y < lh; ++y) {
                        const uint8_t* srow = sbase + static_cast<size_t>(y) * spitch;
                        for (uint32_t x = 0; x < lw; ++x) {
                            uint8_t c[4];
                            unpack_pixel_rgba8(t.fmt, srow + static_cast<size_t>(x) * src_bpp, c);
                            uint8_t out_c[4] = {
                                identity_swz ? c[0] : apply_swz_byte(c, t.swizzle[0]),
                                identity_swz ? c[1] : apply_swz_byte(c, t.swizzle[1]),
                                identity_swz ? c[2] : apply_swz_byte(c, t.swizzle[2]),
                                identity_swz ? c[3] : apply_swz_byte(c, t.swizzle[3]),
                            };
                            uint8_t* dp = use_twiddled
                                ? (dst_lvl + static_cast<size_t>(twiddle_index(x, y, log2w, log2h)) * 4u)
                                : (dst_lvl + static_cast<size_t>(y) * hw_stride + static_cast<size_t>(x) * 4u);
                            dp[0] = out_c[0]; dp[1] = out_c[1]; dp[2] = out_c[2]; dp[3] = out_c[3];
                        }
                    }
                }
            }
        }

        gpu_va = dev_->core().layout->tex + aligned_off;
        tex_cursor_ = aligned_off + hw_bytes;
        if (tex_dirty_end_ == 0u || aligned_off < tex_dirty_start_) tex_dirty_start_ = aligned_off;
        if (tex_cursor_ > tex_dirty_end_) tex_dirty_end_ = tex_cursor_;
        if (tex_cache_count_ < kTexCacheSize) {
            TexCacheEntry e{};
            e.mem_start  = static_cast<uintptr_t>(t.mem.vram);
            e.mem_size   = t.mem.size;
            e.src_base   = src_base0;
            e.width      = base_w;
            e.height     = base_h;
            e.src_pitch  = src_pitch0;
            e.swz_key    = swz_key;
            e.serial     = t.serial;
            e.fmt        = static_cast<uint16_t>(t.fmt);
            e.target     = static_cast<uint8_t>(t.target);
            e.base_level = static_cast<uint8_t>(t.base_level);
            e.nlevels    = static_cast<uint8_t>(nlevels);
            e.twiddled   = use_twiddled ? 1u : 0u;
            e.hw_fmt     = static_cast<uint8_t>(hw_fmt);
            e.gpu_va     = gpu_va;
            tex_cache_[tex_cache_count_++] = e;
        }
    }

    bool wrap_ok = true;
    SurfaceDesc sd{};
    sd.w         = base_w;
    sd.h         = base_h;
    sd.stride    = hw_stride;
    sd.format    = hw_fmt;
    sd.umode     = is_cube ? kWrapClamp : map_wrap(s.wrap[0], wrap_ok);
    sd.vmode     = is_cube ? kWrapClamp : map_wrap(s.wrap[1], wrap_ok);
    sd.minfilter = (s.min == abi::PipeFilter::kLinear) ? kFilterLinear : kFilterNearest;
    sd.magfilter = (s.mag == abi::PipeFilter::kLinear) ? kFilterLinear : kFilterNearest;
    sd.lod_bias  = lod_bias_code(s.lod_bias);
    sd.aniso     = aniso_code(s.max_aniso);
    sd.gamma     = is_srgb_fmt(t.fmt) ? 1u : 0u;
    sd.twiddled  = use_twiddled ? 1u : 0u;
    sd.textype   = is_cube ? kTexTypeCem : kTexType2d;
    if (want_mip && nlevels > 1u) {
        sd.nlevels   = nlevels;
        sd.mipfilter = (s.mip == abi::PipeMipFilter::kLinear) ? 1u : 0u;
    } else if (is_cube && nlevels > 1u) {
        // Mipmapped cube sampled without mip filter: clamp to level 0 (sgx_sampler.c:214-231).
        sd.nlevels       = 2u;
        sd.max_level     = 0u;
        sd.max_level_set = true;
        sd.mipfilter     = 0u;
    } else {
        sd.nlevels   = 1u;
        sd.mipfilter = 0u;
    }
    if (!wrap_ok) {
        decline_mask_ |= 1u << 24;
        decline_detail_ = (static_cast<uint32_t>(s.wrap[0]) << 8) | static_cast<uint32_t>(s.wrap[1]);
        return false;
    }

    uint32_t w0 = 0u, w1 = 0u;
    if (!tex_state_mode(dev_->core(), w0, w1, sd, kTexCtlCapture)) {
        decline_mask_ |= 1u << 25;
        return false;
    }

    out_unit.gpu_va = gpu_va;
    out_unit.ctl    = w0;
    out_unit.fmt    = w1;
    return true;
}

} // namespace pvr::sgx
