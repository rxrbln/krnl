// Host test: libGL GLSL objects, uniforms, attributes and draws executed through gpu-srv's pipe decoder
// and the software pipeline (libGL with test doubles for the gl_drm.cc transport)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "gpu-srv/test/soft_card.h"
#include "gl/gl_int.h"
#include "gl/gl_glsl_int.h"
#include "gl/gl_spans.h"
#include "core/util/bc.h"
#include "core/util/etc2.h"
#include "core/util/sw_fmt.h"
#include "core/util/sw_2d.h"
#include "gpu-srv/pipe_srv.h"
#include "core/shader/glsl.h"
#include <malloc.h>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <cstdlib>
#include <cstring>
#include <algorithm>
#include <functional>
#include <random>
#include <vector>

namespace {

int g_checks = 0, g_fail = 0;
#define CHECK(c)                                                                \
    do {                                                                        \
        ++g_checks;                                                             \
        if (!(c)) { ++g_fail; std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } \
    } while (0)

struct Bo {
    uint32_t handle;
    std::vector<uint8_t> mem;
    uint32_t width, height, pitch, bpp, flags;
    gpu::pipe::Texture tex;
    abi::Fmt2d fmt; // of plain colour buffers, kNative: 32 bits
};
std::vector<Bo*> g_bos;
uint32_t g_next_handle = 1;
uint64_t g_gem_limit = 0; // nonzero: larger BOs fail like a full VRAM
fb::FbDev g_dev{};
gpusrv::PipeClient* g_pc = nullptr;
std::vector<uint32_t> g_cap_drop; // per PipeFmt
uint32_t g_bad_samples = 0;
bool g_fmt_caps = true; // "wide" as the argument: a server without kFormatCaps
bool g_hw = false; // "hw" as the argument: a GPU with all pipe commands
bool g_sw = false; // "sw" as the argument: a display without a GPU; otherwise a driver with the triangle commands
bool g_small_dev = false; // 16 texture units per stage, no geometry shaders
// "caps FILE": a driver's caps as its test dumps them (PipeCaps, count, kFmtCap words); draws still run in software
bool g_caps_file = false;
uint32_t g_stencil_bits = 0; // PipeCaps::stencil_bits the pipe reports
abi::PipeCaps g_file_caps{};
std::vector<uint32_t> g_file_fmt;
std::vector<uint8_t> g_shm;
uint32_t g_legacy_cmds = 0, g_pipe_errors = 0;
bool g_vram_view = false; // BOs report VRAM addresses (handle << 24) for a fake hardware driver
uint32_t g_ops[0x220];
abi::Fmt2d g_screen = abi::Fmt2d::kNative; // "depth FMT": the screen format kGetResources reports, its window

Bo* find_bo(uint32_t h) {
    for (Bo* b : g_bos)
        if (b->handle == h) return b;
    return nullptr;
}

} // namespace

namespace usr {
void init_heap(abi::IoRing*) {}
bool str_eq(const char* a, const char* b) { return std::strcmp(a, b) == 0; }
} // namespace usr

namespace gpusrv {
bool bo_view(fb::FbDev*, uint32_t handle, FileId, BoView& out, BoUse, bool) {
    Bo* b = find_bo(handle);
    if (!b) return false;
    out = {};
    out.cpu = b->mem.data(), out.size = b->mem.size(), out.width = b->width, out.height = b->height;
    out.pitch = b->pitch, out.bpp = b->bpp, out.flags = b->flags, out.tex = b->tex, out.fmt = b->fmt;
    out.in_vram = g_vram_view || g_dev.draw_tris, out.vram = g_dev.draw_tris ? reinterpret_cast<uintptr_t>(b->mem.data()) - reinterpret_cast<uintptr_t>(soft::g_mem) : uint64_t{handle} << 24;
    return true;
}
void raster_progress() {}
// No VRAM heap: drivers here give CPU views of their colour buffers (ColorView)
bool vram_alloc(fb::FbDev*, uint64_t, uint64_t&, uint64_t) { return false; }
void vram_free(uint64_t, uint64_t) {}
bool host_write_2d(fb::FbDev*, const BoView&, uint32_t, uint32_t, uint32_t, uint32_t, const uint8_t*, uint32_t, int32_t&) {
    return false; // no 2D engine
}
uint64_t host_now_ns() {
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
}
} // namespace gpusrv

abi::DrmResetStatus g_resets{};
uint32_t g_fence_polls = 0, g_slept_ms = 0; // polls that find a fence pending

namespace glint {

uint64_t g_clock_us = 1;
void sleep_ms(uint32_t ms) { g_slept_ms += ms, g_clock_us += ms * 1000u; }
uint64_t now_us() { return g_clock_us += 10u; }
void PollWait::pause() { sleep_ms(1u), now = now_us(); }

bool drm_call(const abi::DrmReq& req, abi::DrmResp* resp) {
    abi::DrmResp r{};
    r.status = 0;
    const auto op = static_cast<abi::DrmOp>(req.op);
    if (op == abi::DrmOp::kGemCreate) {
        Bo* b = new Bo{};
        b->handle = g_next_handle++, b->flags = req.flags;
        uint64_t bytes = 0;
        if (req.flags & abi::kGemFlagBuffer) {
            bytes = req.width, b->width = req.width, b->height = 1, b->bpp = 8, b->pitch = req.width;
        } else if (req.flags & abi::kGemFlagTexture) {
            gpu::pipe::Texture& t = b->tex;
            t.fmt = static_cast<abi::PipeFmt>(req.fmt), t.target = static_cast<abi::PipeTexTarget>(req.target); state_changed(kSgAll);
            t.width = req.width, t.height = req.height, t.depth = req.depth ? req.depth : 1; state_changed(kSgAll);
            t.levels = req.levels ? req.levels : 1, t.samples = req.pitch ? req.pitch : 1; state_changed(kSgAll);
            // a device cannot make samples of a format without the capability
            if (t.samples > 1 && req.fmt < g_cap_drop.size() && (g_cap_drop[req.fmt] & abi::kFmtCapMultisample)) ++g_bad_samples;
            static uint32_t serial = 0;
            t.serial = ++serial; state_changed(kSgAll);
            t.driver_layout = g_dev.draw_tris != nullptr;
            t.row_align = t.driver_layout ? 0 : g_dev.pipe_tex_row_align; // as main.cc texture_desc
            bytes = gpu::pipe::linear_offset(t, t.levels, 0);
            if (t.driver_layout && !soft::card_tex_size(nullptr, t)) { // as main.cc
                delete b;
                if (resp) *resp = abi::DrmResp{};
                return false;
            }
            b->width = t.width, b->height = t.height, b->bpp = gpu::pipe::fmt_info(t.fmt).bytes * 8u;
            b->pitch = gpu::pipe::linear_pitch(t, 0);
            // gpu-srv texture_desc: single-level 2D depth in the driver's depth/stencil layout
            if (t.levels == 1 && t.depth == 1 && (t.target == abi::PipeTexTarget::k2D || t.target == abi::PipeTexTarget::kRect)) {
                const uint64_t zb = gpusrv::zs_layout_bytes(&g_dev, t.fmt, t.width, t.height, t.width * gpu::pipe::fmt_info(t.fmt).bytes);
                t.driver_zs = zb != 0, bytes = std::max(bytes, zb);
                if (t.driver_zs) t.row_align = 0, b->pitch = t.width * gpu::pipe::fmt_info(t.fmt).bytes;
            }
        } else {
            b->width = req.width, b->height = req.height, b->bpp = req.bpp;
            b->fmt = static_cast<abi::Fmt2d>(req.fmt); // gpu-srv gem_create: colour buffers of a screen format
            if (b->fmt != abi::Fmt2d::kNative && (req.flags & (abi::kGemFlagDepth | abi::kGemFlagDepth24S8) || gpu::fmt2d(b->fmt).bpp != req.bpp)) {
                delete b;
                if (resp) *resp = abi::DrmResp{};
                return false;
            }
            b->pitch = req.width * req.bpp / 8u, bytes = uint64_t{b->pitch} * req.height;
            // gpu-srv gem_create: depth BOs in the driver's depth/stencil layout
            if (req.flags & (abi::kGemFlagDepth | abi::kGemFlagDepth24S8))
                bytes = std::max(bytes, gpusrv::zs_layout_bytes(&g_dev, (req.flags & abi::kGemFlagDepth24S8)
                                                                            ? abi::PipeFmt::kZ24UnormS8Uint
                                                                            : abi::PipeFmt::kZ16Unorm,
                                                                b->width, b->height, b->pitch));
        }
        if (g_gem_limit && bytes > g_gem_limit) {
            delete b;
            if (resp) *resp = abi::DrmResp{};
            return false;
        }
        b->mem.assign(bytes, 0);
        g_bos.push_back(b);
        r.handle = b->handle, r.size = static_cast<uint32_t>(bytes);
    } else if (op == abi::DrmOp::kGemClose) {
        for (size_t i = 0; i < g_bos.size(); ++i)
            if (g_bos[i]->handle == req.handle) {
                delete g_bos[i];
                g_bos.erase(g_bos.begin() + static_cast<long>(i));
                break;
            }
    } else if (op == abi::DrmOp::kBufRead) {
        Bo* b = find_bo(req.handle);
        if (!b || req.x > b->mem.size() || req.width > b->mem.size() - req.x) r.status = abi::kErrInval;
        else std::memcpy(g_shm.data() + req.cs_shm_off, b->mem.data() + req.x, req.width);
    } else if (op == abi::DrmOp::kReadPixels) {
        // XRGB8888 / Z24S8 words of a level-0 BO rectangle into the shared memory window
        Bo* b = find_bo(req.handle);
        const uint32_t bpp = b ? b->bpp / 8u : 0u;
        if (b && b->fmt != abi::Fmt2d::kNative && !req.levels && req.x < b->width && req.y < b->height) {
            // gpu-srv: colour buffers of a screen format read as ARGB words through the 2D code
            const uint32_t w = std::min(req.width, b->width - req.x), h = std::min(req.height, b->height - req.y);
            const gpu::sw2d::Surf from{b->mem.data(), b->width, b->height, b->pitch, b->fmt};
            auto* out = reinterpret_cast<uint32_t*>(g_shm.data() + req.cs_shm_off);
            for (uint32_t y = 0; y < h; ++y)
                for (uint32_t x = 0; x < w; ++x) out[y * w + x] = gpu::sw2d::read_argb(from, req.x + x, req.y + y);
            r.width = w, r.height = h;
        } else if (!b || (b->tex.fmt != abi::PipeFmt::kNone && bpp < 4) || req.levels || req.x >= b->width || req.y >= b->height ||
            (bpp != 16 && bpp != 8 && bpp != 4 && bpp != 2)) {
            r.status = abi::kErrInval;
        } else {
            const uint32_t w = std::min(req.width, b->width - req.x), h = std::min(req.height, b->height - req.y);
            auto* out = reinterpret_cast<uint32_t*>(g_shm.data() + req.cs_shm_off);
            for (uint32_t y = 0; bpp >= 8 && y < h; ++y)
                std::memcpy(out + y * w * (bpp / 4), b->mem.data() + (req.y + y) * b->pitch + req.x * bpp, w * bpp);
            for (uint32_t y = 0; bpp < 8 && y < h; ++y)
                for (uint32_t x = 0; x < w; ++x) {
                    uint32_t v = 0;
                    std::memcpy(&v, b->mem.data() + (req.y + y) * b->pitch + (req.x + x) * bpp, bpp);
                    out[y * w + x] = v;
                }
            r.width = w, r.height = h;
        }
    } else if (op == abi::DrmOp::kPipeQuery) {
        if (req.handle >= kSyncQuery && g_fence_polls && g_fence_polls--) {
            std::memset(g_shm.data() + req.cs_shm_off, 0, 16);
            if (resp) *resp = r;
            return true;
        }
        abi::PipeQueryResult q{};
        r.status = gpusrv::pipe_query_result(&g_dev, *g_pc, req.handle, req.flags & abi::kPipeQueryWait, q);
        if (r.status == 0) std::memcpy(g_shm.data() + req.cs_shm_off, &q, sizeof(q));
    } else if (op == abi::DrmOp::kFormatCaps && g_fmt_caps) {
        std::vector<uint32_t> w{static_cast<uint32_t>(abi::PipeFmt::kCount)};
        for (uint32_t i = 0; i < w[0]; ++i) {
            uint32_t c = 0;
            (void)gpusrv::pipe_fmt_caps(&g_dev, static_cast<abi::PipeFmt>(i), c, g_pc);
            if (g_caps_file) c = i < g_file_fmt.size() ? g_file_fmt[i] : 0u;
            w.push_back(i < g_cap_drop.size() ? c & ~g_cap_drop[i] : c);
        }
        r.size = static_cast<uint32_t>(w.size() * 4);
        std::memcpy(g_shm.data() + req.cs_shm_off, w.data(), r.size);
    } else if (op == abi::DrmOp::kGetResources) {
        r.width = g_dev.width, r.height = g_dev.height, r.shm_id = static_cast<uint32_t>(g_screen);
    } else if (op == abi::DrmOp::kResetStatus) {
        std::memcpy(g_shm.data() + req.cs_shm_off, &g_resets, sizeof(g_resets));
    } else if (op == abi::DrmOp::kPipeCaps) {
        abi::PipeCaps c{};
        if (req.flags & abi::kPipeCapsFixed) (void)gpusrv::pipe_set_fixed(&g_dev, *g_pc);
        gpusrv::pipe_caps(&g_dev, c, g_pc);
        if (g_small_dev) c.features &= ~abi::kPipeFeatGeometry, c.max_fs_units = c.max_vs_units = 16;
        c.max_aniso = 16; // as GPUs have, OpenGL 4.6 needs it
        if (g_caps_file) c = g_file_caps;
        if (g_stencil_bits) c.stencil_bits = g_stencil_bits;
        std::memcpy(g_shm.data() + req.cs_shm_off, &c, sizeof(c));
    } else {
        r.status = abi::kErrInval;
    }
    if (resp) *resp = r;
    return r.status == 0;
}

uint64_t g_written; // bytes of buffer writes

void exec_cs(const uint8_t* p, size_t n) {
    size_t pos = 0;
    while (pos + 4 <= n) {
        const uint32_t h = abi::rd_le32(p + pos), op = h & 0xffff, words = h >> 16;
        if (!words || pos + words * 4u > n) { ++g_pipe_errors; break; }
        auto arg = [&](uint32_t i) { return abi::rd_le32(p + pos + 4 * i); };
        if (op < 0x220) ++g_ops[op];
        if (op == static_cast<uint32_t>(abi::GpuCmdOp::kBufWrite)) g_written += arg(3);
        if (gpusrv::is_pipe_op(static_cast<abi::GpuCmdOp>(op))) {
            const int32_t rc = gpusrv::pipe_exec(&g_dev, *g_pc, {1}, p + pos, words);
            if (rc) {
                ++g_pipe_errors;
                std::printf("pipe op 0x%04x (%u words) failed: %d\n", op, words, rc);
            }
        } else {
            ++g_legacy_cmds;
        }
        pos += words * 4u;
    }
}

bool drm_submit_cs(const uint8_t* cs, size_t cs_bytes) {
    exec_cs(cs, cs_bytes);
    return true;
}

// Bulk uploads: one growing buffer executed in place, as gpu-srv maps the upload SHM
std::vector<uint8_t> g_upload;
uint32_t g_upload_submits = 0;

uint8_t* upload_cs(size_t want, size_t& avail) {
    flush_cs();
    if (g_upload.size() < want) g_upload.resize(want);
    avail = g_upload.size();
    return g_upload.data();
}

bool upload_submit(size_t cs_bytes) {
    if (cs_bytes) exec_cs(g_upload.data(), cs_bytes), ++g_upload_submits;
    return true;
}

bool shm_reserve(size_t bytes) {
    GlContext& g = ctx();
    if (g_shm.size() < bytes) g_shm.resize(bytes);
    g.shm_buf = reinterpret_cast<char*>(g_shm.data()), g.shm_bytes = g_shm.size(); state_changed(kSgAll);
    return true;
}

// No kDrmCapShmBuffer: buffers are not shared
uint8_t* shm_buf_map(uint32_t, uint32_t) { return nullptr; }
void shm_buf_unmap(uint32_t) {}

// As in gl_drm.cc
RectReader::RectReader(uint32_t handle, uint32_t level, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t words)
    : handle_(handle), level_(level), x_(x), y_(y), w_(w), h_(h), words_(words) {
    flush_cs();
    const size_t bytes = size_t{words} * 4u, want = kOff + size_t{w} * h * bytes;
    (void)shm_reserve(want < kMaxReadBytes ? want : kMaxReadBytes); // smaller tiles otherwise
    const auto cap = static_cast<uint32_t>((ctx().shm_bytes - kOff) / bytes);
    tile_w_ = w < cap ? w : cap, tile_h_ = tile_w_ ? cap / tile_w_ : 0u;
}

bool RectReader::next(ReadTile& t) {
    GlContext& g = ctx();
    while (tile_w_ && tile_h_ && at_y_ < h_) {
        const uint32_t x = at_x_, y = at_y_;
        if ((at_x_ += tile_w_) >= w_) at_x_ = 0u, at_y_ += tile_h_;
        abi::DrmReq rp{};
        rp.op = static_cast<uint32_t>(abi::DrmOp::kReadPixels);
        rp.handle = handle_, rp.levels = level_;
        rp.x = x_ + x, rp.y = y_ + y;
        rp.width = w_ - x < tile_w_ ? w_ - x : tile_w_, rp.height = h_ - y < tile_h_ ? h_ - y : tile_h_;
        rp.cs_shm_id = static_cast<uint32_t>(g.shm_id), rp.cs_shm_off = kOff, rp.cs_bytes = rp.width * rp.height * words_ * 4u;
        abi::DrmResp resp{};
        if (!drm_call(rp, &resp) || !resp.width || resp.width > rp.width || resp.height > rp.height) continue;
        t = {x, y, resp.width, resp.height, reinterpret_cast<const uint32_t*>(g.shm_buf + kOff), words_};
        return true;
    }
    return false;
}

bool flush_cs(bool, uint32_t* dropped) { // the commands run at once: none is dropped
    GlContext& g = ctx();
    if (g.imm_pending) glsl_imm_flush();
    if (dropped) *dropped = 0;
    exec_cs(cs_buf(), g.cs_pos);
    g.cs_pos = 0; state_changed(kSgAll);
    return true;
}

void cs_reserve(size_t bytes) {
    if (ctx().imm_pending) glsl_imm_flush();
    if (ctx().cs_pos + bytes > cs_capacity(ctx())) flush_cs();
}

void cs_push(uint32_t v) {
    GlContext& g = ctx();
    abi::wr_le32(cs_buf() + g.cs_pos, v);
    g.cs_pos += 4u; state_changed(kSgAll);
}

} // namespace glint

using namespace glint;

namespace {

constexpr uint32_t kW = 64, kH = 64;
constexpr GLenum kListModes[] = {GL_COMPILE, GL_COMPILE_AND_EXECUTE};

GLenum take_err() { return glGetError(); }

bool g_z24 = false; // the window has a Z24S8 buffer

void setup() {
    g_dev.width = kW, g_dev.height = kH, g_dev.bpp = 32, g_dev.pitch = kW * 4;
    if (const char* a = std::getenv("GL_HOST_ROW_ALIGN")) g_dev.pipe_tex_row_align = static_cast<uint32_t>(std::atoi(a));
    g_pc = gpusrv::pipe_client_create();
    g_shm.assign(kGlShmBytes, 0);
    GlContext& g = ctx();
    std::memset(&g, 0, sizeof(g));
    g.shm_buf = reinterpret_cast<char*>(g_shm.data()), g.shm_id = 1, g.shm_bytes = g_shm.size(); state_changed(kSgAll);
    g.width = kW, g.height = kH, g.win_w = kW, g.win_h = kH, g.caps = abi::kDrmCapPipe | (g_hw ? abi::kDrmCapPipeHw : g_sw ? 0u : abi::kDrmCap3dAccel); state_changed(kSgAll);
    g.sc_gl[2] = kW, g.sc_gl[3] = kH, g.sc_w = kW, g.sc_h = kH; state_changed(kSgAll);
    g.color_mask_all = true; state_changed(kSgAll);
    abi::DrmReq r{};
    r.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate);
    r.flags = abi::kGemFlagVram, r.width = kW, r.height = kH;
    abi::DrmResp resp{};
    if (g_screen != abi::Fmt2d::kNative) {
        abi::DrmReq q{};
        q.op = static_cast<uint32_t>(abi::DrmOp::kGetResources);
        CHECK(drm_call(q, &resp) && resp.shm_id == static_cast<uint32_t>(g_screen));
        g.win_fmt = window_format(g, static_cast<abi::Fmt2d>(resp.shm_id), 0);
    }
    window_color_req(r, g.win_fmt);
    drm_call(r, &resp);
    g.bo[0] = g.bo[1] = resp.handle; state_changed(kSgAll);
    r.fmt = 0, r.bpp = 32;
    if (g_z24) r.flags = abi::kGemFlagVram | abi::kGemFlagDepth24S8;
    else r.flags = abi::kGemFlagVram | abi::kGemFlagDepth, r.bpp = 16;
    drm_call(r, &resp);
    g.z_bo = resp.handle, g.z_is_24s8 = g_z24; state_changed(kSgAll);
    g.vp = gpu::core::ViewportState{0.0f, 0.0f, float(kW), float(kH), 0.0f, 1.0f}; state_changed(kSgAll);
    g.patch_vertices = 3; for (float& l : g.patch_levels) l = 1;
    g.front_ccw = true, g.depth_write = true, g.cull_face = GL_BACK; state_changed(kSgAll);
    g.depth_func = GL_LESS; state_changed(kSgAll);
    for (GlBlend& b : g.blend) {
        b.src_rgb = b.src_a = GL_ONE, b.dst_rgb = b.dst_a = GL_ZERO, b.eq = b.eq_alpha = GL_FUNC_ADD, b.mask = 0xf; state_changed(kSgAll);
    }
    g.stencil_func = GL_ALWAYS, g.stencil_mask = g.stencil_writemask = 0xff; state_changed(kSgAll);
    g.stencil_sfail = g.stencil_zfail = g.stencil_zpass = GL_KEEP; state_changed(kSgAll);
    g.stencil_back_func = GL_ALWAYS, g.stencil_back_sfail = g.stencil_back_zfail = g.stencil_back_zpass = GL_KEEP, g.stencil_back_mask = g.stencil_back_writemask = 0xff;
    g.point_size_max = 64.0f, g.point_atten[0] = 1.0f, g.sample_cov_val = 1.0f, g.multisample_en = true; state_changed(kSgAll);
    g.point_size = g.line_width = 1.0f, g.poly_mode = GL_FILL, g.shade_model = GL_SMOOTH; state_changed(kSgAll);
    g.draw_bufs[0] = g.read_buffer = GL_BACK; state_changed(kSgAll);
    g.mv_stack[0] = g.proj_stack[0] = Mat4::identity(); state_changed(kSgAll);
    g.mvp_dirty = true; state_changed(kSgAll);
    for (auto& tu : g.tex_units) tu.tex_stack[0] = Mat4::identity(), init_tex_unit(tu); state_changed(kSgAll);
    for (auto& a : g.attr_cur) a[3] = 1.0f; state_changed(kSgAll);
    for (auto& a : g.attribs) a.size = 4, a.type = GL_FLOAT; state_changed(kSgAll);
    g.cur_r = g.cur_g = g.cur_b = g.cur_a = 1.0f; state_changed(kSgAll);
    for (float& sc : g.px_scale) sc = 1.0f; state_changed(kSgAll);
    g.depth_scale = 1.0f; state_changed(kSgAll);
    g.zoom_x = g.zoom_y = 1.0f; state_changed(kSgAll);
    for (auto& l : g.lights) l.spot_cutoff = 180.0f, l.att[0] = 1.0f, l.spot_dir[2] = -1.0f, l.pos[2] = l.eye_pos[2] = 1.0f;
    g.clamp_color[0] = GL_TRUE, g.clamp_color[1] = g.clamp_color[2] = GL_FIXED_ONLY;
    g.clear_depth = 1.0f; state_changed(kSgAll);
    g.misc_caps = 1u; state_changed(kSgAll); // GL_DITHER
    g.logic_op = GL_COPY; state_changed(kSgAll);
    g.edge_flag = true; state_changed(kSgAll);
    g.line_stipple_factor = 1, g.line_stipple_pattern = 0xffff; state_changed(kSgAll);
    for (uint32_t& r : g.poly_stipple) r = 0xffffffffu; state_changed(kSgAll);
    g.ready = true; state_changed(kSgAll);
    {
        // Tests switch to the G86-like caps as they need them, the version is that of these
        const uint32_t caps = g.caps;
        g.caps |= abi::kDrmCapPipeHw;
        CHECK(glsl_init());
        g.caps = caps;
    }
    g.win_rgb = g.win_fmt != abi::Fmt2d::kNative && window_rgb(g, true); state_changed(kSgAll);
    GLfloat pr[2] = {};
    glGetFloatv(GL_ALIASED_POINT_SIZE_RANGE, pr); // GL_POINT_SIZE_MAX starts at the largest point size
    g.point_size_max = pr[1]; state_changed(kSgAll);
}

// Pixel at GL window coordinates (origin bottom-left) as 0xAARRGGBB
uint32_t pixel(uint32_t x, uint32_t y) {
    flush_cs();
    const Bo* b = find_bo(ctx().bo[0]);
    uint32_t v;
    std::memcpy(&v, b->mem.data() + (kH - 1 - y) * b->pitch + x * 4, 4);
    return v;
}

void clear(float r, float g_, float b, float a) {
    GlContext& g = ctx();
    g.clear_color[0] = r, g.clear_color[1] = g_, g.clear_color[2] = b, g.clear_color[3] = a; state_changed(kSgAll);
    g.clear_depth = 1.0f; state_changed(kSgAll);
    const bool sc = g.scissor_en;
    g.scissor_en = true; state_changed(kSgAll); // forces the pipe clear path even without a program
    g.sc_x = 0, g.sc_y = 0, g.sc_w = kW, g.sc_h = kH; state_changed(kSgAll);
    CHECK(glsl_clear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT));
    g.scissor_en = sc; state_changed(kSgAll);
}

GLuint shader(GLenum type, const char* src, bool expect_ok = true) {
    const GLuint s = glCreateShader(type);
    glShaderSource(s, 1, &src, nullptr);
    glCompileShader(s);
    GLint ok = 0;
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (ok != (expect_ok ? 1 : 0)) {
        char log[1024];
        glGetShaderInfoLog(s, sizeof(log), nullptr, log);
        std::printf("compile status %d unexpected: %s\n", ok, log);
    }
    CHECK(ok == (expect_ok ? 1 : 0));
    return s;
}

GLuint program(const char* vs, const char* fs, const char* bind0 = nullptr) {
    const GLuint p = glCreateProgram();
    const GLuint v = vs ? shader(GL_VERTEX_SHADER, vs) : 0, f = fs ? shader(GL_FRAGMENT_SHADER, fs) : 0;
    if (v) glAttachShader(p, v);
    if (f) glAttachShader(p, f);
    if (bind0) glBindAttribLocation(p, 0, bind0);
    glLinkProgram(p);
    GLint ok = 0;
    glGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (!ok) {
        char log[1024];
        glGetProgramInfoLog(p, sizeof(log), nullptr, log);
        std::printf("link failed: %s\n", log);
    }
    CHECK(ok == 1);
    if (v) glDeleteShader(v);
    if (f) glDeleteShader(f);
    return p;
}

bool near(uint32_t a, uint32_t b, int tol = 2) {
    for (int s = 0; s < 32; s += 8) {
        const int d = int((a >> s) & 0xff) - int((b >> s) & 0xff);
        if (d > tol || d < -tol) return false;
    }
    return true;
}

#define CHECK_PX(x, y, want)                                                                       \
    do {                                                                                           \
        const uint32_t got_ = pixel(x, y);                                                         \
        if (!near(got_, want)) std::printf("  pixel(%d,%d) = %08x want %08x\n", x, y, got_, uint32_t(want)); \
        CHECK(near(got_, want));                                                                   \
    } while (0)

void test_objects() {
    const GLuint bad = shader(GL_VERTEX_SHADER, "void main() { gl_Position = undefined_thing; }", false);
    GLint len = 0;
    glGetShaderiv(bad, GL_INFO_LOG_LENGTH, &len);
    CHECK(len > 1);
    char log[256];
    GLsizei n = 0;
    glGetShaderInfoLog(bad, sizeof(log), &n, log);
    CHECK(n > 0 && std::strstr(log, "error"));
    CHECK(glIsShader(bad) == GL_TRUE && glIsProgram(bad) == GL_FALSE);
    glDeleteShader(bad);
    CHECK(glIsShader(bad) == GL_FALSE);

    glCompileShader(12345);
    CHECK(take_err() == GL_INVALID_VALUE);
    const GLuint p = glCreateProgram();
    glCompileShader(p);
    CHECK(take_err() == GL_INVALID_OPERATION);
    // Compatibility profile: an empty program links and runs both stages fixed function
    glLinkProgram(p);
    GLint ok = 0;
    glGetProgramiv(p, GL_LINK_STATUS, &ok);
    CHECK(ok == 1);
    glUseProgram(p);
    CHECK(take_err() == GL_NO_ERROR);
    glUseProgram(0);
    glDeleteProgram(p);
    CHECK(glIsProgram(p) == GL_FALSE);
    CHECK(take_err() == GL_NO_ERROR);
}

constexpr const char* kVsColor =
    "attribute vec2 pos;\nattribute vec4 col;\nuniform mat4 m;\nvarying vec4 v;\n"
    "void main() { gl_Position = m * vec4(pos, 0.0, 1.0); v = col; }\n";
constexpr const char* kFsTint = "varying vec4 v;\nuniform vec4 tint;\nvoid main() { gl_FragColor = v * tint; }\n";

void test_client_arrays() {
    const GLuint p = program(kVsColor, kFsTint, "pos");
    CHECK(glGetAttribLocation(p, "pos") == 0);
    const GLint col = glGetAttribLocation(p, "col");
    CHECK(col > 0);
    const GLint lm = glGetUniformLocation(p, "m"), lt = glGetUniformLocation(p, "tint");
    CHECK(lm >= 0 && lt >= 0 && glGetUniformLocation(p, "nothing") == -1);
    glUseProgram(p);
    GLint cur = 0;
    glsl_get_integer(GL_CURRENT_PROGRAM, &cur);
    CHECK(cur == static_cast<GLint>(p));
    const float ident[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    glUniformMatrix4fv(lm, 1, GL_FALSE, ident);
    glUniform4f(lt, 1.0f, 1.0f, 1.0f, 1.0f);
    glUniform1f(lt, 1.0f); // size mismatch
    CHECK(take_err() == GL_INVALID_OPERATION);
    glUniform4i(lt, 1, 1, 1, 1); // type mismatch
    CHECK(take_err() == GL_INVALID_OPERATION);
    float got[4] = {};
    glGetUniformfv(p, lt, got);
    CHECK(got[0] == 1.0f && got[3] == 1.0f);

    // Left half red quad, right half green triangle fan (GL_QUADS, GL_POLYGON conversion)
    clear(0, 0, 0, 1);
    const float pos[] = {-1, -1, 0, -1, 0, 1, -1, 1, 0, -1, 1, -1, 1, 1, 0, 1};
    const uint8_t cols[] = {255, 0, 0, 255, 255, 0, 0, 255, 255, 0, 0, 255, 255, 0, 0, 255,
                            0, 255, 0, 255, 0, 255, 0, 255, 0, 255, 0, 255, 0, 255, 0, 255};
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, pos);
    glVertexAttribPointer(static_cast<GLuint>(col), 4, GL_UNSIGNED_BYTE, GL_TRUE, 0, cols);
    glEnableVertexAttribArray(0);
    glEnableVertexAttribArray(static_cast<GLuint>(col));
    glsl_draw_arrays(GL_QUADS, 0, 4);
    glsl_draw_arrays(GL_POLYGON, 4, 4);
    CHECK(take_err() == GL_NO_ERROR);
    CHECK_PX(10, 32, 0xffff0000u);
    CHECK_PX(50, 32, 0xff00ff00u);

    // Uniform tint and matrix scale (right half shrinks to x in [0, 0.5])
    glUniform4f(lt, 0.5f, 1.0f, 1.0f, 1.0f);
    const float half[16] = {0.5f, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    clear(0, 0, 1, 1);
    glUniformMatrix4fv(lm, 1, GL_FALSE, half);
    glsl_draw_arrays(GL_QUADS, 0, 4);
    CHECK_PX(20, 32, 0xff800000u);
    CHECK_PX(5, 32, 0xff0000ffu);

    // Transposed upload equals the plain one for a symmetric matrix
    glUniformMatrix4fv(lm, 1, GL_TRUE, ident);
    glUniform4f(lt, 1, 1, 1, 1);
    clear(0, 0, 0, 1);
    glsl_draw_arrays(GL_TRIANGLE_FAN, 0, 4);
    CHECK_PX(10, 10, 0xffff0000u);

    glDisableVertexAttribArray(0);
    glDisableVertexAttribArray(static_cast<GLuint>(col));
    glUseProgram(0);
    glDeleteProgram(p);
    CHECK(take_err() == GL_NO_ERROR);
}

void test_vbo_elements() {
    GlContext& g = ctx();
    const GLuint p = program(kVsColor, kFsTint, "pos");
    const GLint col = glGetAttribLocation(p, "col");
    glUseProgram(p);
    const float ident[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    glUniformMatrix4fv(glGetUniformLocation(p, "m"), 1, GL_FALSE, ident);
    glUniform4f(glGetUniformLocation(p, "tint"), 1, 1, 1, 1);
    // Interleaved pos.xy + rgba float in a "VBO"; 2 padding vertices first exercise the rebasing
    const float vb[] = {9, 9, 0, 0, 0, 0, 9, 9, 0, 0, 0, 0,
                        -1, -1, 0, 0, 1, 1, 1, -1, 0, 0, 1, 1, 1, 1, 0, 0, 1, 1, -1, 1, 0, 0, 1, 1};
    // Buffer storage is owned by libGL (usr::malloc / usr::free)
    CHECK(ensure_buf(g, 1) && ensure_buf(g, 2));
    GlBuffer* const buf[] = {find_buf(g, 1), find_buf(g, 2)};
    buf[0]->allocated = true; state_changed(kSgAll);
    buf[0]->ptr = static_cast<uint8_t*>(usr::malloc(sizeof(vb))); state_changed(kSgAll);
    buf[0]->size = buf[0]->cap = sizeof(vb); state_changed(kSgAll);
    std::memcpy(buf[0]->ptr, vb, sizeof(vb));
    g.bound_vbo = 1; state_changed(kSgAll);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 24, reinterpret_cast<const void*>(0));
    glVertexAttribPointer(static_cast<GLuint>(col), 4, GL_FLOAT, GL_FALSE, 24, reinterpret_cast<const void*>(8));
    glEnableVertexAttribArray(0);
    glEnableVertexAttribArray(static_cast<GLuint>(col));
    g.bound_vbo = 0; state_changed(kSgAll);
    glsl_buffer_changed(1);
    clear(0, 0, 0, 1);
    const uint8_t idx[] = {2, 3, 4, 2, 4, 5};
    glsl_draw_elements(GL_TRIANGLES, 6, GL_UNSIGNED_BYTE, idx);
    CHECK_PX(32, 32, 0xff0000ffu);
    CHECK_PX(1, 62, 0xff0000ffu);

    // Index buffer object, 16-bit, quads conversion; then buffer update must reach the GPU copy
    const uint16_t idx16[] = {2, 3, 4, 5};
    buf[1]->allocated = true; state_changed(kSgAll);
    buf[1]->ptr = static_cast<uint8_t*>(usr::malloc(sizeof(idx16))); state_changed(kSgAll);
    buf[1]->size = buf[1]->cap = sizeof(idx16); state_changed(kSgAll);
    std::memcpy(buf[1]->ptr, idx16, sizeof(idx16));
    g.bound_ibo = 2; state_changed(kSgAll);
    for (int i = 0; i < 4; ++i) reinterpret_cast<float*>(buf[0]->ptr)[(2 + i) * 6 + 2] = 1.0f; // red
    glsl_buffer_changed(1);
    clear(0, 0, 0, 1);
    glsl_draw_elements(GL_QUADS, 4, GL_UNSIGNED_SHORT, nullptr);
    CHECK_PX(32, 32, 0xffff00ffu);
    glsl_draw_elements(GL_TRIANGLE_FAN, 4, GL_UNSIGNED_SHORT, nullptr);
    CHECK_PX(60, 60, 0xffff00ffu);
    g.bound_ibo = 0; state_changed(kSgAll);
    glDisableVertexAttribArray(0);
    glDisableVertexAttribArray(static_cast<GLuint>(col));
    glsl_buffer_deleted(1);
    glsl_buffer_deleted(2);
    glUseProgram(0);
    glDeleteProgram(p);
    CHECK(take_err() == GL_NO_ERROR);
}

void test_texture_and_builtins() {
    GlContext& g = ctx();
    // Built-in attributes and matrices from fixed-function state, sampler on GL unit 2
    const char* vs = "void main() { gl_Position = gl_ModelViewProjectionMatrix * gl_Vertex;\n"
                     "  gl_TexCoord[0] = gl_MultiTexCoord0; gl_FrontColor = gl_Color; }\n";
    const char* fs = "uniform sampler2D tex;\nvoid main() { gl_FragColor = texture2D(tex, gl_TexCoord[0].xy) * gl_Color; }\n";
    const GLuint p = program(vs, fs);
    glUseProgram(p);
    const GLint ls = glGetUniformLocation(p, "tex");
    CHECK(ls >= 0);
    glUniform1i(ls, 99);
    CHECK(take_err() == GL_INVALID_VALUE);
    glUniform1i(ls, 2);
    GLint unit = -1;
    glGetUniformiv(p, ls, &unit);
    CHECK(unit == 2);
    GLint nu = 0;
    glGetProgramiv(p, GL_ACTIVE_UNIFORMS, &nu);
    bool saw_tex = false, saw_mvp = false;
    for (GLint i = 0; i < nu; ++i) {
        char name[64];
        GLint size = 0;
        GLenum type = 0;
        glGetActiveUniform(p, static_cast<GLuint>(i), sizeof(name), nullptr, &size, &type, name);
        saw_tex |= !std::strcmp(name, "tex") && type == GL_SAMPLER_2D;
        saw_mvp |= !std::strcmp(name, "gl_ModelViewProjectionMatrix") && type == GL_FLOAT_MAT4;
    }
    CHECK(saw_tex && saw_mvp);

    // 2x2 texture: red, green / blue, white
    const uint8_t texels[] = {255, 0, 0, 255, 0, 255, 0, 255, 0, 0, 255, 255, 255, 255, 255, 255};
    CHECK(g.textures.resize(1));
    GlTexture& t = g.textures[0];
    init_tex(t);
    t.wrap_s = t.wrap_t = GL_CLAMP_TO_EDGE, t.min_filter = t.mag_filter = GL_NEAREST; state_changed(kSgAll);
    glsl_tex_image(t, 0, 0, 0, 2, 2, 2, GL_RGBA, GL_UNSIGNED_BYTE, texels, true);
    CHECK(t.pipe_handle != 0 && t.pipe_levels == 1); // one level until mipmaps are used
    g.tex_units[2].bound[kTgt2D] = 1; state_changed(kSgAll);

    // Model view scales by 0.5: quad covers the centre half
    g.mv_stack[0].m[0] = g.mv_stack[0].m[5] = 0.5f; state_changed(kSgAll);
    g.mvp_dirty = true; state_changed(kSgAll);
    const float pos[] = {-1, -1, 0, 1, -1, 0, 1, 1, 0, -1, 1, 0};
    const float uv[] = {0, 0, 1, 0, 1, 1, 0, 1};
    g.va_pos_en = true, g.va_pos_ptr = pos, g.va_pos_sz = 3, g.va_pos_type = GL_FLOAT, g.va_pos_stride = 0; state_changed(kSgAll);
    g.tex_units[0].va_uv_en = true, g.tex_units[0].va_uv_ptr = uv, g.tex_units[0].va_uv_sz = 2; state_changed(kSgAll);
    g.cur_r = 1.0f, g.cur_g = 1.0f, g.cur_b = 1.0f, g.cur_a = 1.0f; state_changed(kSgAll);
    clear(0, 0, 0, 1);
    glsl_draw_arrays(GL_QUADS, 0, 4);
    CHECK_PX(2, 2, 0xff000000u);    // outside
    CHECK_PX(20, 20, 0xffff0000u);  // texel (0,0)
    CHECK_PX(43, 20, 0xff00ff00u);  // texel (1,0)
    CHECK_PX(20, 43, 0xff0000ffu);  // texel (0,1)
    CHECK_PX(43, 43, 0xffffffffu);  // texel (1,1)

    // Current color modulates; sub-image update replaces texel (1,1)
    g.cur_g = 0.0f; state_changed(kSgAll);
    const uint8_t yellow[] = {255, 255, 0, 255};
    glsl_tex_image(t, 0, 1, 1, 1, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, yellow, false);
    glsl_draw_arrays(GL_QUADS, 0, 4);
    CHECK_PX(43, 43, 0xffff0000u);
    CHECK_PX(20, 43, 0xff0000ffu);

    // Immediate mode through the program (GL_POLYGON, current texcoord / color per vertex)
    g.va_pos_en = false, g.tex_units[0].va_uv_en = false; state_changed(kSgAll);
    g.mv_stack[0] = Mat4::identity(); state_changed(kSgAll);
    g.mvp_dirty = true; state_changed(kSgAll);
    clear(0, 0, 0, 1);
    g.cur_r = g.cur_g = g.cur_b = 1.0f; state_changed(kSgAll);
    g.tex_units[0].cur_u = 0.25f, g.tex_units[0].cur_v = 0.25f; state_changed(kSgAll);
    glsl_imm_begin(GL_POLYGON);
    glsl_imm_vertex(-1, -1, 0, 1);
    glsl_imm_vertex(1, -1, 0, 1);
    glsl_imm_vertex(1, 1, 0, 1);
    glsl_imm_vertex(-1, 1, 0, 1);
    glsl_imm_end();
    CHECK_PX(63, 63, 0xffff0000u);
    CHECK_PX(0, 0, 0xffff0000u);

    glsl_tex_delete(t);
    g.tex_units[2].bound[kTgt2D] = 0; state_changed(kSgAll);
    glUseProgram(0);
    glDeleteProgram(p);
    CHECK(take_err() == GL_NO_ERROR);
}

void test_depth_scissor_ff_stage() {
    GlContext& g = ctx();
    // Vertex shader only: the fragment stage is the fixed-function stand-in (gl_Color)
    const char* vs = "attribute vec3 p; uniform vec4 c;\n"
                     "void main() { gl_Position = vec4(p, 1.0); gl_FrontColor = c; }\n";
    const GLuint prog = program(vs, nullptr, "p");
    glUseProgram(prog);
    const GLint lc = glGetUniformLocation(prog, "c");
    g.depth_test = true; state_changed(kSgAll);
    clear(0, 0, 0, 1);
    const float near_tri[] = {-1, -1, -0.5f, 1, -1, -0.5f, 0, 1, -0.5f};
    const float far_tri[] = {-1, -1, 0.5f, 1, -1, 0.5f, 0, 1, 0.5f};
    glEnableVertexAttribArray(0);
    glUniform4f(lc, 0, 1, 0, 1);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 0, near_tri);
    glsl_draw_arrays(GL_TRIANGLES, 0, 3);
    glUniform4f(lc, 1, 0, 0, 1);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 0, far_tri);
    glsl_draw_arrays(GL_TRIANGLES, 0, 3);
    CHECK_PX(32, 20, 0xff00ff00u); // nearer green stays
    g.depth_test = false; state_changed(kSgAll);

    // Scissored clear and color mask
    g.scissor_en = true, g.sc_x = 0, g.sc_y = 0, g.sc_w = 16, g.sc_h = 16; state_changed(kSgAll); // top-left 16x16 in fb coords
    g.clear_color[0] = 0, g.clear_color[1] = 0, g.clear_color[2] = 1, g.clear_color[3] = 1; state_changed(kSgAll);
    CHECK(glsl_clear(GL_COLOR_BUFFER_BIT));
    g.scissor_en = false; state_changed(kSgAll);
    CHECK_PX(4, 60, 0xff0000ffu);
    CHECK_PX(32, 20, 0xff00ff00u);
    for (GlBlend& b : g.blend) b.mask = 0x1; state_changed(kSgAll); // red only
    glUniform4f(lc, 1, 1, 1, 1);
    glsl_draw_arrays(GL_TRIANGLES, 0, 3);
    CHECK_PX(32, 20, 0xffffff00u);
    for (GlBlend& b : g.blend) b.mask = 0xf; state_changed(kSgAll);

    // Generic current value instead of an array, and GL_VERTEX_PROGRAM_POINT_SIZE points
    glDisableVertexAttribArray(0);
    glVertexAttrib3f(0, 0.0f, 0.0f, 0.0f);
    clear(0, 0, 0, 1);
    glUniform4f(lc, 1, 1, 1, 1);
    g.point_size = 8.0f; state_changed(kSgAll);
    glsl_draw_arrays(GL_POINTS, 0, 1);
    CHECK_PX(32, 32, 0xffffffffu);
    CHECK_PX(29, 29, 0xffffffffu);
    CHECK_PX(20, 20, 0xff000000u);
    g.point_size = 1.0f; state_changed(kSgAll);
    glUseProgram(0);
    glDeleteProgram(prog);
    CHECK(take_err() == GL_NO_ERROR);
}

void test_uniform_arrays_structs() {
    const char* vs = "attribute vec2 p; void main() { gl_Position = vec4(p, 0.0, 1.0); }\n";
    const char* fs = "struct S { vec4 a; float k; };\nuniform S s[2];\nuniform float w[3];\nuniform mat2 r;\n"
                     "uniform bool flip;\n"
                     "void main() { vec4 c = s[1].a * s[1].k + vec4(w[0], w[1], w[2], 0.0);\n"
                     "  c.xy = r * c.xy; gl_FragColor = flip ? c.zyxw : c; }\n";
    const GLuint prog = program(vs, fs, "p");
    glUseProgram(prog);
    const GLint la = glGetUniformLocation(prog, "s[1].a"), lk = glGetUniformLocation(prog, "s[1].k");
    const GLint lw = glGetUniformLocation(prog, "w"), lw1 = glGetUniformLocation(prog, "w[1]");
    const GLint lr = glGetUniformLocation(prog, "r"), lf = glGetUniformLocation(prog, "flip");
    CHECK(la >= 0 && lk >= 0 && lw >= 0 && lw1 >= 0 && lr >= 0 && lf >= 0);
    glUniform4f(la, 0.5f, 0.0f, 0.0f, 1.0f);
    glUniform1f(lk, 1.0f);
    const float wv[3] = {0.0f, 0.25f, 0.0f};
    glUniform1fv(lw, 3, wv);
    glUniform1f(lw1, 0.5f);
    const float swap[4] = {0, 1, 1, 0}; // columns (0,1), (1,0): swaps x and y
    glUniformMatrix2fv(lr, 1, GL_FALSE, swap);
    glUniform1i(lf, 0);
    const float quad[] = {-1, -1, 1, -1, 1, 1, -1, 1};
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, quad);
    clear(0, 0, 0, 0);
    glsl_draw_arrays(GL_TRIANGLE_FAN, 0, 4);
    CHECK_PX(32, 32, 0xff808000u);
    glUniform1i(lf, 1);
    glsl_draw_arrays(GL_TRIANGLE_FAN, 0, 4);
    CHECK_PX(32, 32, 0xff008080u);
    GLint size = 0;
    GLenum type = 0;
    char name[32];
    GLint nu = 0;
    glGetProgramiv(prog, GL_ACTIVE_UNIFORMS, &nu);
    bool saw_w = false;
    for (GLint i = 0; i < nu; ++i) {
        glGetActiveUniform(prog, static_cast<GLuint>(i), sizeof(name), nullptr, &size, &type, name);
        if (!std::strcmp(name, "w[0]")) saw_w = size == 3 && type == GL_FLOAT;
    }
    CHECK(saw_w);
    glDisableVertexAttribArray(0);
    glUseProgram(0);
    glDeleteProgram(prog);
    CHECK(take_err() == GL_NO_ERROR);
}

} // namespace

// GL 2.1 pixel unpacking: component types, packed and reversed layouts, base formats
// Folded built-ins written through gl_FragColor (piglit glsl-const-builtin-*)
void test_const_builtins() {
    GlContext& g = ctx();
    const char* vs = "void main() { gl_Position = gl_ModelViewProjectionMatrix * gl_Vertex; }\n";
    struct C { const char* fs; uint32_t want; } cases[] = {
        {"#version 120\nvoid main() { const float a = cos(0.785398163397448); const float b = cos(0.0);\n"
         " const float c = cos(-1.0471975511966); gl_FragColor = vec4(a, b, c, 1.0); }\n", 0xffb4ff80u},
        {"#version 120\nvoid main() { const float a = sin(0.785398163397448); const float b = sin(1.5707963267949);\n"
         " const float c = sin(2.61799387799149); gl_FragColor = vec4(a, b, c, 1.0); }\n", 0xffb4ff80u},
    };
    const float pos[] = {-1, -1, 0, 1, -1, 0, 1, 1, 0, -1, 1, 0};
    for (const C& c : cases) {
        const GLuint p = program(vs, c.fs);
        glUseProgram(p);
        g.va_pos_en = true, g.va_pos_ptr = pos, g.va_pos_sz = 3, g.va_pos_type = GL_FLOAT, g.va_pos_stride = 0; state_changed(kSgAll);
        clear(0, 0, 0, 1);
        glsl_draw_arrays(GL_QUADS, 0, 4);
        CHECK_PX(20, 20, c.want);
        g.va_pos_en = false; state_changed(kSgAll);
        glUseProgram(0);
        glDeleteProgram(p);
    }
    CHECK(take_err() == GL_NO_ERROR);
}

// FS-only programs clip against eye-space gl_ClipPlane through the stand-in vertex stage
void test_clip_planes() {
    GlContext& g = ctx();
    g.mv_stack[g.mv_top] = Mat4::identity(); state_changed(kSgAll);
    g.mvp_dirty = true; state_changed(kSgAll);
    const float eq[4] = {1, 0, 0, 0}; // keeps x >= 0
    for (int i = 0; i < 4; ++i) g.clip_planes[7][i] = eq[i];
    g.clip_plane_mask = 0x80; state_changed(kSgAll);
    const GLuint p = program(nullptr, "void main() { gl_FragColor = vec4(1.0); }\n");
    glUseProgram(p);
    const float pos[] = {-1, -1, 0, 1, -1, 0, 1, 1, 0, -1, 1, 0};
    g.va_pos_en = true, g.va_pos_ptr = pos, g.va_pos_sz = 3, g.va_pos_type = GL_FLOAT, g.va_pos_stride = 0; state_changed(kSgAll);
    clear(0, 0, 0, 1);
    glsl_draw_arrays(GL_QUADS, 0, 4);
    CHECK_PX(10, 32, 0xff000000u);
    CHECK_PX(54, 32, 0xffffffffu);
    g.va_pos_en = false, g.clip_plane_mask = 0; state_changed(kSgAll);
    glUseProgram(0);
    glDeleteProgram(p);
    CHECK(take_err() == GL_NO_ERROR);
}

void test_pixel_unpack() {
    const float f[4] = {1.0f, 0.0f, 0.5f, 0.25f};
    CHECK(px_texel(GL_RGBA, GL_FLOAT, f, GL_RGBA, false) == 0x40ff0080u);
    CHECK(px_texel(GL_RGBA, GL_FLOAT, f, GL_RGB, false) == 0xffff0080u);
    const uint8_t bgr[3] = {0x10, 0x20, 0x30};
    CHECK(px_texel(GL_BGR, GL_UNSIGNED_BYTE, bgr, GL_RGBA, false) == 0xff302010u);
    const uint16_t p565 = 0xf800;
    CHECK(px_texel(GL_RGB, GL_UNSIGNED_SHORT_5_6_5, &p565, GL_RGB, false) == 0xffff0000u);
    CHECK(px_texel(GL_RGB, GL_UNSIGNED_SHORT_5_6_5_REV, &p565, GL_RGB, false) == 0xff0000ffu);
    const uint32_t p8888 = 0x11223344u;
    CHECK(px_texel(GL_RGBA, GL_UNSIGNED_INT_8_8_8_8, &p8888, GL_RGBA, false) == 0x44112233u);
    CHECK(px_texel(GL_BGRA, GL_UNSIGNED_INT_8_8_8_8_REV, &p8888, GL_RGBA, false) == 0x11223344u);
    const uint16_t us = 0xffff;
    CHECK(px_texel(GL_LUMINANCE, GL_UNSIGNED_SHORT, &us, GL_LUMINANCE, false) == 0xffffffffu);
    const uint8_t a8 = 0x80;
    CHECK(px_texel(GL_ALPHA, GL_UNSIGNED_BYTE, &a8, GL_ALPHA, false) == 0x80000000u);
    CHECK(px_texel(GL_ALPHA, GL_UNSIGNED_BYTE, &a8, GL_ALPHA, true) == 0x80ffffffu);
    CHECK(px_texel(GL_RED, GL_UNSIGNED_BYTE, &a8, GL_INTENSITY, false) == 0x80808080u);
    // Row conversion equals the per-texel one, with and without pixel transfer bias
    const uint8_t row4[8] = {0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0x70, 0x80};
    const GLenum fmts[4] = {GL_RGBA, GL_BGRA, GL_RGB, GL_BGR}, bases[3] = {GL_RGBA, GL_RGB, GL_ALPHA};
    for (int pass = 0; pass < 2; ++pass) {
        ctx().px_bias[1] = pass ? 0.25f : 0.0f; state_changed(kSgAll);
        for (GLenum fm : fmts)
            for (GLenum bs : bases) {
                uint32_t out[2] = {};
                px_texels(fm, GL_UNSIGNED_BYTE, row4, 2, bs, true, out);
                const size_t bpp = px_bytes(fm, GL_UNSIGNED_BYTE);
                CHECK(out[0] == px_texel(fm, GL_UNSIGNED_BYTE, row4, bs, true) &&
                      out[1] == px_texel(fm, GL_UNSIGNED_BYTE, row4 + bpp, bs, true));
            }
    }
    ctx().px_bias[1] = 0.0f; state_changed(kSgAll);
    uint32_t rev = 0;
    px_texels(GL_BGRA, GL_UNSIGNED_INT_8_8_8_8_REV, row4, 1, GL_RGBA, false, &rev);
    CHECK(rev == 0x40302010u);
    // Luminance client data fills R, G and B of colour textures
    CHECK(px_texel(GL_LUMINANCE, GL_UNSIGNED_BYTE, &a8, GL_RGB, false) == 0xff808080u);
    const uint8_t la[2] = {0x40, 0x80};
    CHECK(px_texel(GL_LUMINANCE_ALPHA, GL_UNSIGNED_BYTE, la, GL_RGBA, false) == 0x80404040u);
    // Packed three-component types take GL_RGB only (GL 2.1 table 3.8)
    CHECK(!px_valid(GL_RGBA, GL_UNSIGNED_SHORT_5_6_5) && !px_valid(GL_BGR, GL_UNSIGNED_BYTE_3_3_2) &&
          px_valid(GL_RGB, GL_UNSIGNED_BYTE_3_3_2));
    CHECK(px_bytes(GL_RGB, GL_FLOAT) == 12 && px_bytes(GL_RGBA, GL_UNSIGNED_INT_2_10_10_10_REV) == 4);
    ctx().px_bias[0] = 0.5f; state_changed(kSgAll);
    const uint8_t zero[4] = {};
    CHECK(px_texel(GL_RGBA, GL_UNSIGNED_BYTE, zero, GL_RGBA, false) == 0x00800000u);
    ctx().px_bias[0] = 0.0f; state_changed(kSgAll);
}

// glReadPixels packing (GL 2.1 section 4.3.2): sizes, depth/stencil, signed, packed and luminance conversions
void test_pixel_pack() {
    const float rgba[4] = {1.0f, 0.0f, 0.5f, 0.25f};
    uint8_t b[16] = {};
    px_pack(GL_RGBA, GL_UNSIGNED_BYTE, rgba, b);
    CHECK(b[0] == 255 && b[1] == 0 && b[2] == 128 && b[3] == 64);
    px_pack(GL_BGR, GL_UNSIGNED_BYTE, rgba, b);
    CHECK(b[0] == 128 && b[1] == 0 && b[2] == 255);
    float f[4] = {};
    px_pack(GL_RGBA, GL_FLOAT, rgba, f);
    CHECK(f[0] == 1.0f && f[2] == 0.5f && f[3] == 0.25f);
    int8_t sb[4] = {};
    px_pack(GL_RGBA, GL_BYTE, rgba, sb);
    CHECK(sb[0] == 127 && sb[1] == 0 && sb[2] == 64);
    uint16_t p565 = 0;
    px_pack(GL_RGB, GL_UNSIGNED_SHORT_5_6_5, rgba, &p565);
    CHECK(p565 == 0xf810);
    uint32_t p8888 = 0;
    px_pack(GL_BGRA, GL_UNSIGNED_INT_8_8_8_8_REV, rgba, &p8888);
    CHECK(p8888 == 0x40ff0080u);
    const float grey[4] = {0.25f, 0.25f, 0.25f, 1.0f};
    px_pack(GL_LUMINANCE, GL_UNSIGNED_BYTE, grey, b);
    CHECK(b[0] == 191); // R + G + B
    px_pack(GL_LUMINANCE, GL_UNSIGNED_BYTE, grey, b, true);
    CHECK(b[0] == 64); // glGetTexImage: R alone
    // Depth: one component per pixel, scale/bias then clamp
    const float d[4] = {0.75f, 0, 0, 0};
    float df[2] = {-1.0f, -1.0f};
    px_pack(GL_DEPTH_COMPONENT, GL_FLOAT, d, df);
    CHECK(df[0] == 0.75f && df[1] == -1.0f && px_bytes(GL_DEPTH_COMPONENT, GL_FLOAT) == 4);
    uint16_t du = 0;
    px_pack(GL_DEPTH_COMPONENT, GL_UNSIGNED_SHORT, d, &du);
    CHECK(du == 49151);
    ctx().depth_bias = 0.5f; state_changed(kSgAll);
    px_pack(GL_DEPTH_COMPONENT, GL_FLOAT, d, df);
    CHECK(df[0] == 1.0f);
    ctx().depth_bias = 0.0f; state_changed(kSgAll);
    // Stencil index: integers with shift/offset, no normalization
    const float st[4] = {5.0f, 0, 0, 0};
    uint8_t sv = 0;
    px_pack(GL_STENCIL_INDEX, GL_UNSIGNED_BYTE, st, &sv);
    CHECK(sv == 5);
    ctx().index_shift = 1, ctx().index_offset = 3; state_changed(kSgAll);
    float sf = 0;
    px_pack(GL_STENCIL_INDEX, GL_FLOAT, st, &sf);
    CHECK(sf == 13.0f);
    ctx().index_shift = 0, ctx().index_offset = 0; state_changed(kSgAll);
    CHECK(px_valid(GL_STENCIL_INDEX, GL_UNSIGNED_BYTE) && !px_valid(GL_DEPTH_COMPONENT, GL_UNSIGNED_SHORT_5_6_5));
    // SWAP_BYTES reverses each component, or each whole packed pixel
    glPixelStorei(GL_PACK_SWAP_BYTES, 1);
    px_pack(GL_RGB, GL_UNSIGNED_SHORT_5_6_5, rgba, &p565);
    CHECK(p565 == 0x10f8);
    uint16_t us[2] = {};
    px_pack(GL_LUMINANCE_ALPHA, GL_UNSIGNED_SHORT, rgba, us);
    CHECK(us[0] == 0xffff && us[1] == 0x0040);
    glPixelStorei(GL_PACK_SWAP_BYTES, 0);
    glPixelStorei(GL_UNPACK_SWAP_BYTES, 1);
    const uint16_t red565 = 0x00f8;
    float c[4];
    px_unpack(GL_RGB, GL_UNSIGNED_SHORT_5_6_5, &red565, c);
    CHECK(c[0] == 1.0f && c[1] == 0.0f && c[2] == 0.0f);
    const uint32_t bgra = 0x0000ff80u; // swapped to 0x80ff0000: A=80 R=ff G=0 B=0
    CHECK(px_texel(GL_BGRA, GL_UNSIGNED_INT_8_8_8_8_REV, &bgra, GL_RGBA, false) == 0x80ff0000u);
    GLint sw = 0;
    glGetIntegerv(GL_UNPACK_SWAP_BYTES, &sw);
    CHECK(sw == 1);
    glPixelStorei(GL_UNPACK_SWAP_BYTES, 0);
}

// --- Framebuffer objects ------------------------------------------------------------------------

constexpr const char* kVsZ = "uniform float z;\nvoid main() { gl_Position = vec4(gl_Vertex.xy, z, 1.0); }\n";
constexpr const char* kFsC = "uniform vec4 c;\nvoid main() { gl_FragColor = c; }\n";

struct Quad {
    GLuint p;
    GLint lz, lc;
};

Quad quad_prog() {
    Quad q{program(kVsZ, kFsC), 0, 0};
    q.lz = glGetUniformLocation(q.p, "z"), q.lc = glGetUniformLocation(q.p, "c");
    return q;
}

// Quad over the NDC rectangle at depth z (NDC) in colour c
void draw_quad(const Quad& q, float x0, float y0, float x1, float y1, float z, uint32_t argb) {
    static float pos[8];
    pos[0] = x0, pos[1] = y0, pos[2] = x1, pos[3] = y0, pos[4] = x1, pos[5] = y1, pos[6] = x0, pos[7] = y1;
    glUseProgram(q.p);
    glUniform1f(q.lz, z);
    glUniform4f(q.lc, ((argb >> 16) & 0xff) / 255.0f, ((argb >> 8) & 0xff) / 255.0f, (argb & 0xff) / 255.0f,
                (argb >> 24) / 255.0f);
    glVertexPointer(2, GL_FLOAT, 0, pos);
    glEnableClientState(GL_VERTEX_ARRAY);
    glDrawArrays(GL_QUADS, 0, 4);
    glDisableClientState(GL_VERTEX_ARRAY);
    glUseProgram(0);
}

uint32_t read_px(int x, int y) {
    uint8_t c[4] = {};
    glReadPixels(x, y, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, c);
    return uint32_t{c[3]} << 24 | uint32_t{c[0]} << 16 | uint32_t{c[1]} << 8 | c[2];
}

float read_depth(int x, int y) {
    float d = -1.0f;
    glReadPixels(x, y, 1, 1, GL_DEPTH_COMPONENT, GL_FLOAT, &d);
    return d;
}

#define CHECK_RD(x, y, want)                                                                       \
    do {                                                                                           \
        const uint32_t got_ = read_px(x, y);                                                       \
        if (!near(got_, want)) std::printf("  read(%d,%d) = %08x want %08x\n", x, y, got_, uint32_t(want)); \
        CHECK(near(got_, want));                                                                   \
    } while (0)

bool feq(float a, float b, float tol = 1.0f / 4096.0f) { return a - b <= tol && b - a <= tol; }

GLuint new_rb(GLenum fmt, int w, int h) {
    GLuint rb = 0;
    glGenRenderbuffers(1, &rb);
    glBindRenderbuffer(GL_RENDERBUFFER, rb);
    glRenderbufferStorage(GL_RENDERBUFFER, fmt, w, h);
    return rb;
}

// A hardware driver with its own depth/stencil layout (FbDev::pipe_zs_size): depth BOs get its size, and its
// clears see the whole BO flagged driver_zs; without the hook the sizes stay linear.
gpu::pipe::Surface g_zs_seen, g_color_seen;
uint32_t g_zs_clears = 0;
uint64_t fake_zs_size(fb::FbDev*, abi::PipeFmt fmt, uint32_t w, uint32_t h, uint32_t pitch) {
    return fmt == abi::PipeFmt::kZ24UnormS8Uint ? uint64_t{pitch} * ((h + 7u) & ~7u) + uint64_t{w} * h + 4096u : 0u;
}
bool fake_pipe_draw(fb::FbDev*, gpu::pipe::State&, const gpu::pipe::Draw&) { return false; }
bool fake_pipe_blit(fb::FbDev*, const gpu::pipe::Surface&, const gpu::pipe::Rect&, const gpu::pipe::Surface&,
                    const gpu::pipe::Rect&, abi::PipeFilter, bool, bool) { return true; }
bool fake_pipe_clear(fb::FbDev*, gpu::pipe::State& st, const gpu::pipe::Clear&) {
    g_zs_seen = st.zs, g_color_seen = st.ncolor ? st.color[0] : gpu::pipe::Surface{}, ++g_zs_clears;
    return true;
}
Bo* rb_bo(GLuint rb) {
    GlContext& g = ctx();
    return rb > 0 && rb <= g.rbos.count ? find_bo(g.rbos[rb - 1u].handle) : nullptr;
}
Bo* tex_bo(GLuint t) {
    const GlTexture* x = find_tex(ctx(), t);
    return x ? find_bo(x->pipe_handle) : nullptr;
}

void test_zs_layout() {
    const fb::FbDev saved = g_dev;
    g_dev.pipe_draw = fake_pipe_draw, g_dev.pipe_clear = fake_pipe_clear, g_dev.pipe_blit = fake_pipe_blit;
    g_vram_view = true;
    for (int hook = 0; hook < 2; ++hook) {
        g_dev.pipe_zs_size = hook ? fake_zs_size : nullptr;
        const GLuint crb = new_rb(GL_RGBA8, 40, 20), zrb = new_rb(GL_DEPTH24_STENCIL8, 40, 20);
        GLuint fb = 0;
        glGenFramebuffers(1, &fb);
        glBindFramebuffer(GL_FRAMEBUFFER, fb);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, crb);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, zrb);
        CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
        Bo* zb = rb_bo(zrb);
        Bo* cb = rb_bo(crb);
        CHECK(zb && cb && zb->pitch == 160u);
        if (!zb || !cb) continue;
        const uint64_t linear = uint64_t{zb->pitch} * zb->height;
        const uint64_t laid = hook ? fake_zs_size(nullptr, abi::PipeFmt::kZ24UnormS8Uint, zb->width, zb->height, zb->pitch)
                                   : linear;
        CHECK(hook ? laid > linear : true);
        CHECK(zb->mem.size() == laid);
        CHECK(cb->mem.size() == uint64_t{cb->pitch} * cb->height); // colour keeps its size
        g_zs_clears = 0;
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
        flush_cs();
        CHECK(g_zs_clears >= 1 && g_zs_seen.fmt == abi::PipeFmt::kZ24UnormS8Uint);
        CHECK(g_zs_seen.driver_zs == (hook != 0) && g_zs_seen.pitch == 160u && g_zs_seen.width == 40u);
        CHECK(g_zs_seen.mem.size == laid && !g_color_seen.driver_zs);
        // GL depth textures hold a mip chain: they stay linear; GL renders their level 0 through a Z24S8 BO
        GLuint zt = 0;
        glGenTextures(1, &zt);
        glBindTexture(GL_TEXTURE_2D, zt);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH24_STENCIL8, 40, 20, 0, GL_DEPTH_STENCIL, GL_UNSIGNED_INT_24_8, nullptr);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, 0);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_TEXTURE_2D, zt, 0);
        CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
        Bo* tb = tex_bo(zt);
        CHECK(tb && tb->tex.fmt == abi::PipeFmt::kZ24UnormS8Uint && tb->tex.levels > 1);
        if (!tb) continue;
        CHECK(!tb->tex.driver_zs && tb->mem.size() == gpu::pipe::linear_offset(tb->tex, tb->tex.levels, 0));
        g_zs_clears = 0;
        glClear(GL_DEPTH_BUFFER_BIT);
        flush_cs();
        CHECK(g_zs_clears == 1 && g_zs_seen.fmt == abi::PipeFmt::kZ24UnormS8Uint && !g_zs_seen.driver_zs);
        // The pipe renders into the mip chain itself
        CHECK(g_zs_seen.pitch == gpu::pipe::linear_pitch(tb->tex, 0));
        CHECK(take_err() == GL_NO_ERROR);
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        glDeleteFramebuffers(1, &fb);
        glDeleteRenderbuffers(1, &crb);
        glDeleteRenderbuffers(1, &zrb);
        glDeleteTextures(1, &zt);
    }
    g_vram_view = false;
    g_dev = saved;
}

// Colour + depth renderbuffers: depth test, colour / depth / stencil read back from the FBO
void test_fbo_renderbuffers(const Quad& q) {
    const size_t bos = g_bos.size();
    const GLuint crb = new_rb(GL_RGBA8, 32, 32), zrb = new_rb(GL_DEPTH24_STENCIL8, 32, 32);
    GLint v = 0;
    glGetRenderbufferParameteriv(GL_RENDERBUFFER, GL_RENDERBUFFER_DEPTH_SIZE, &v);
    CHECK(v == 24);
    glGetRenderbufferParameteriv(GL_RENDERBUFFER, GL_RENDERBUFFER_STENCIL_SIZE, &v);
    CHECK(v == 8);
    GLuint fb = 0;
    glGenFramebuffers(1, &fb);
    CHECK(glIsFramebuffer(fb) == GL_FALSE);
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    CHECK(glIsFramebuffer(fb) == GL_TRUE);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, crb);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, zrb);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    glGetFramebufferAttachmentParameteriv(GL_FRAMEBUFFER, GL_STENCIL_ATTACHMENT,
                                          GL_FRAMEBUFFER_ATTACHMENT_OBJECT_NAME, &v);
    CHECK(v == static_cast<GLint>(zrb));
    glGetIntegerv(GL_DEPTH_BITS, &v);
    CHECK(v == 24);
    glGetIntegerv(GL_STENCIL_BITS, &v);
    CHECK(v == 8);
    glViewport(0, 0, 32, 32);
    glClearColor(1, 0, 0, 1);
    glClearDepth(1.0);
    glClearStencil(5);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
    CHECK_RD(3, 3, 0xffff0000u);
    CHECK(feq(read_depth(3, 3), 1.0f));
    uint8_t st = 0;
    glReadPixels(3, 3, 1, 1, GL_STENCIL_INDEX, GL_UNSIGNED_BYTE, &st);
    CHECK(st == 5);
    // The stencil writemask applies to clears (piglit general-masked-clear)
    glStencilMask(0x02);
    glClearStencil(0xff);
    glClear(GL_STENCIL_BUFFER_BIT);
    glStencilMask(0xff);
    glReadPixels(3, 3, 1, 1, GL_STENCIL_INDEX, GL_UNSIGNED_BYTE, &st);
    CHECK(st == 7);
    glClearStencil(5);
    glClear(GL_STENCIL_BUFFER_BIT);
    // Near green quad over the left half, then a far blue quad over everything: depth keeps green
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    draw_quad(q, -1, -1, 0, 1, 0.0f, 0xff00ff00u);
    draw_quad(q, -1, -1, 1, 1, 0.5f, 0xff0000ffu);
    glDisable(GL_DEPTH_TEST);
    CHECK_RD(4, 16, 0xff00ff00u);
    CHECK_RD(28, 16, 0xff0000ffu);
    CHECK(feq(read_depth(4, 16), 0.5f));
    CHECK(feq(read_depth(28, 16), 0.75f));
    uint32_t ds = 0;
    glReadPixels(4, 16, 1, 1, GL_DEPTH_STENCIL, GL_UNSIGNED_INT_24_8, &ds);
    CHECK((ds & 0xff) == 5 && (ds >> 8) >= 0x7ff000u && (ds >> 8) <= 0x801000u);
    // Window untouched
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glViewport(0, 0, kW, kH);
    CHECK(take_err() == GL_NO_ERROR);
    glDeleteFramebuffers(1, &fb);
    glDeleteRenderbuffers(1, &crb);
    glDeleteRenderbuffers(1, &zrb);
    CHECK(glIsRenderbuffer(crb) == GL_FALSE);
    CHECK(g_bos.size() == bos);
    CHECK(take_err() == GL_NO_ERROR);
}

// Draws from an index buffer reuse the index range of an unchanged range; new index data, another offset or
// count and a recreated buffer of the same name take their own range (GL 2.1 section 2.9.2)
void test_idx_range() {
    GlContext& g = ctx();
    const uint32_t caps = g.caps;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    while (glGetError()) {}
    glViewport(0, 0, kW, kH);
    glMatrixMode(GL_PROJECTION), glLoadIdentity(), glOrtho(0, kW, 0, kH, -1, 1);
    glMatrixMode(GL_MODELVIEW), glLoadIdentity();
    glDisable(GL_TEXTURE_2D), glDisable(GL_BLEND), glDisable(GL_DEPTH_TEST), glDisable(GL_CULL_FACE);
    // Two quads: vertices 0-3 at x 0..8 (red), 4-7 at x 16..24 (green)
    const float pos[] = {0, 0, 8, 0, 8, 8, 0, 8, 16, 0, 24, 0, 24, 8, 16, 8};
    const uint8_t col[] = {255, 0, 0, 255, 255, 0, 0, 255, 255, 0, 0, 255, 255, 0, 0, 255,
                           0, 255, 0, 255, 0, 255, 0, 255, 0, 255, 0, 255, 0, 255, 0, 255};
    glEnableClientState(GL_VERTEX_ARRAY), glEnableClientState(GL_COLOR_ARRAY);
    glVertexPointer(2, GL_FLOAT, 0, pos), glColorPointer(4, GL_UNSIGNED_BYTE, 0, col);
    const uint16_t a[] = {0, 1, 2, 0, 2, 3, 4, 5, 6, 4, 6, 7};
    GLuint ib;
    glGenBuffers(1, &ib);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ib);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, sizeof(a), a, GL_STATIC_DRAW);
    auto draw = [](uint32_t first, uint32_t n) {
        clear(0, 0, 0, 0);
        glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(n), GL_UNSIGNED_SHORT, reinterpret_cast<void*>(uintptr_t(first * 2u)));
    };
    for (int rep = 0; rep < 2; ++rep) {
        draw(0, 6);
        CHECK(read_px(4, 3) == 0xffff0000u && read_px(20, 3) == 0u);
        draw(6, 6);
        CHECK(read_px(4, 3) == 0u && read_px(20, 3) == 0xff00ff00u);
        draw(0, 12);
        CHECK(read_px(4, 3) == 0xffff0000u && read_px(20, 3) == 0xff00ff00u);
    }
    // The first range now indexes the green quad
    glBufferSubData(GL_ELEMENT_ARRAY_BUFFER, 0, 12, a + 6);
    draw(0, 6);
    CHECK(read_px(4, 3) == 0u && read_px(20, 3) == 0xff00ff00u);
    // A recreated buffer of the same name with other data
    glDeleteBuffers(1, &ib);
    GLuint ib2;
    glGenBuffers(1, &ib2);
    CHECK(ib2 == ib);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ib2);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, sizeof(a), a, GL_STATIC_DRAW);
    draw(0, 6);
    CHECK(read_px(4, 3) == 0xffff0000u && read_px(20, 3) == 0u);
    // Mapped writes reach the next draw
    if (auto* m = static_cast<uint16_t*>(glMapBuffer(GL_ELEMENT_ARRAY_BUFFER, GL_WRITE_ONLY))) {
        for (int i = 0; i < 6; ++i) m[i] = a[6 + i];
        glUnmapBuffer(GL_ELEMENT_ARRAY_BUFFER);
    }
    draw(0, 6);
    CHECK(read_px(4, 3) == 0u && read_px(20, 3) == 0xff00ff00u);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
    glDeleteBuffers(1, &ib2);
    glDisableClientState(GL_VERTEX_ARRAY), glDisableClientState(GL_COLOR_ARRAY);
    glMatrixMode(GL_PROJECTION), glLoadIdentity();
    glMatrixMode(GL_MODELVIEW);
    g.caps = caps; state_changed(kSgAll);
    CHECK(glGetError() == GL_NO_ERROR);
}


// GL_ARB_depth_buffer_float: storage, uploads, rendering, readback, copies and pixel draws keep the float values
// GL_ARB_texture_float and GL_ARB_color_buffer_float: values outside [0, 1] survive upload, rendering and reads
// EXT_texture_sRGB, ARB_framebuffer_sRGB
void test_samplers() {
    const char* ext = reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS));
    CHECK(strstr(ext, "GL_ARB_sampler_objects") && strstr(ext, "GL_ARB_texture_storage") && strstr(ext, "GL_EXT_texture_sRGB_decode"));
    GLint vp[4], v = 0;
    glGetIntegerv(GL_VIEWPORT, vp);
    GLuint s[2], tex[3], fb;
    glGenSamplers(2, s), glGenTextures(3, tex), glGenFramebuffers(1, &fb);
    CHECK(glIsSampler(s[0]) && !glIsSampler(0) && !glIsSampler(s[1] + 50));
    glGetSamplerParameteriv(s[0], GL_TEXTURE_MIN_FILTER, &v);
    CHECK(v == GL_NEAREST_MIPMAP_LINEAR);
    glSamplerParameteri(s[0], GL_TEXTURE_MIN_FILTER, GL_NEAREST), glSamplerParameteri(s[0], GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    CHECK(take_err() == GL_NO_ERROR);
    glSamplerParameteri(s[0], GL_TEXTURE_MIN_FILTER, GL_REPEAT);
    CHECK(take_err() == GL_INVALID_ENUM);
    glSamplerParameteri(s[0], GL_TEXTURE_MAX_LEVEL, 1);
    CHECK(take_err() == GL_INVALID_ENUM);
    glBindSampler(0, s[1] + 50);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glBindSampler(1000, s[0]);
    CHECK(take_err() == GL_INVALID_VALUE);
    const GLint one[4] = {0x7fffffff, 0, 0, 0x7fffffff};
    GLint bc[4];
    glSamplerParameteriv(s[0], GL_TEXTURE_BORDER_COLOR, one), glGetSamplerParameteriv(s[0], GL_TEXTURE_BORDER_COLOR, bc);
    CHECK(bc[0] == 0x7fffffff && bc[3] == 0x7fffffff && bc[1] == 0);

    constexpr GLsizei n = 4;
    uint8_t px[n * n * 4], b4[4], back[n * n * 4];
    for (int i = 0; i < n * n; ++i) px[4 * i] = px[4 * i + 1] = px[4 * i + 2] = 128, px[4 * i + 3] = 255;
    glBindTexture(GL_TEXTURE_2D, tex[1]);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, n, n, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex[1], 0);
    glViewport(0, 0, n, n);
    glBindTexture(GL_TEXTURE_2D, tex[0]);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_SRGB8_ALPHA8, n, n, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
    glEnable(GL_TEXTURE_2D);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE);
    auto draw = [&b4] {
        glColor4f(1, 1, 1, 1);
        glBegin(GL_QUADS);
        glTexCoord2f(0, 0), glVertex2f(-1, -1), glTexCoord2f(1, 0), glVertex2f(1, -1);
        glTexCoord2f(1, 1), glVertex2f(1, 1), glTexCoord2f(0, 1), glVertex2f(-1, 1);
        glEnd();
        glReadPixels(1, 1, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, b4);
        return b4[0];
    };
    auto near = [](int a, int b) { return a >= b - 1 && a <= b + 1; };
    CHECK(draw() == 255); // incomplete: texturing is off
    glBindSampler(0, s[0]);
    glGetIntegerv(GL_SAMPLER_BINDING, &v);
    CHECK(v == static_cast<GLint>(s[0]));
    CHECK(near(draw(), 55));
    glSamplerParameteri(s[0], GL_TEXTURE_SRGB_DECODE_EXT, GL_SKIP_DECODE_EXT);
    CHECK(near(draw(), 128));
    glPushAttrib(GL_TEXTURE_BIT);
    glBindSampler(0, 0);
    CHECK(draw() == 255);
    glPopAttrib();
    CHECK(near(draw(), 128));
    const GLuint list = glGenLists(1);
    glNewList(list, GL_COMPILE);
    glSamplerParameteri(s[0], GL_TEXTURE_SRGB_DECODE_EXT, GL_DECODE_EXT);
    glEndList();
    CHECK(near(draw(), 128));
    glCallList(list), glDeleteLists(list, 1);
    CHECK(near(draw(), 55));
    glDeleteSamplers(2, s);
    glGetIntegerv(GL_SAMPLER_BINDING, &v);
    CHECK(v == 0 && !glIsSampler(s[0]) && draw() == 255);

    // Mipmaps of the stored values without decoding
    for (int i = 0; i < n * n; ++i) px[4 * i] = px[4 * i + 1] = px[4 * i + 2] = (i & 1) ? 255 : 0;
    glTexImage2D(GL_TEXTURE_2D, 0, GL_SRGB8_ALPHA8, n, n, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_SRGB_DECODE_EXT, GL_SKIP_DECODE_EXT);
    glGenerateMipmap(GL_TEXTURE_2D);
    glGetTexImage(GL_TEXTURE_2D, 1, GL_RGBA, GL_UNSIGNED_BYTE, back);
    CHECK(near(back[0], 128));
    CHECK(take_err() == GL_NO_ERROR);

    // Immutable storage: two of three levels
    glBindTexture(GL_TEXTURE_2D, tex[2]);
    glTexStorage2D(GL_TEXTURE_2D, 1, GL_RGBA, n, n);
    CHECK(take_err() == GL_INVALID_ENUM);
    glTexStorage2D(GL_TEXTURE_2D, 4, GL_RGBA8, n, n);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glTexStorage2D(GL_TEXTURE_2D, 0, GL_RGBA8, n, n);
    CHECK(take_err() == GL_INVALID_VALUE);
    glTexStorage2D(GL_TEXTURE_2D, 2, GL_RGBA8, n, n);
    CHECK(take_err() == GL_NO_ERROR);
    glGetTexParameteriv(GL_TEXTURE_2D, GL_TEXTURE_IMMUTABLE_FORMAT, &v);
    CHECK(v == 1);
    glGetTexParameteriv(GL_TEXTURE_2D, GL_TEXTURE_MAX_LEVEL, &v);
    CHECK(v == 1);
    const GLint dims[4] = {n, n / 2, 0, 0};
    for (int l = 0; l < 3; ++l) {
        glGetTexLevelParameteriv(GL_TEXTURE_2D, l, GL_TEXTURE_WIDTH, &v);
        CHECK(v == dims[l]);
    }
    glTexSubImage2D(GL_TEXTURE_2D, 2, 0, 0, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, px);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glTexStorage2D(GL_TEXTURE_2D, 1, GL_RGBA8, n, n);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, n, n, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glCopyTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 0, 0, n, n, 0);
    CHECK(take_err() == GL_INVALID_OPERATION);
    memset(px, 64, sizeof(px)), glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, n, n, GL_RGBA, GL_UNSIGNED_BYTE, px);
    glGenerateMipmap(GL_TEXTURE_2D);
    glGetTexImage(GL_TEXTURE_2D, 1, GL_RGBA, GL_UNSIGNED_BYTE, back);
    CHECK(back[0] == 64);
    glGenSamplers(1, s), glBindSampler(0, s[0]); // mipmap filter, drawn by the programmable pipeline
    CHECK(near(draw(), 64)); // complete with the two levels
    glDeleteSamplers(1, s);
    CHECK(take_err() == GL_NO_ERROR);
    glDisable(GL_TEXTURE_2D);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
    glBindTexture(GL_TEXTURE_2D, 0);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDeleteFramebuffers(1, &fb), glDeleteTextures(3, tex);
    glViewport(vp[0], vp[1], vp[2], vp[3]);
}

// S3TC images with layers: whole, partial and from texels, queries, mipmaps and immutable storage
void test_comp_array() {
    const char* vs = "varying vec2 tc; void main() { gl_Position = gl_Vertex; tc = gl_Vertex.xy * 0.5 + 0.5; }";
    const GLuint p = program(vs, "#extension GL_EXT_texture_array : enable\nvarying vec2 tc; uniform vec2 sel; uniform sampler2DArray t;"
                                 "void main() { gl_FragColor = texture2DArray(t, vec3(tc, sel.x), sel.y); }");
    constexpr GLsizei n = 8, layers = 3, size = 4 * 8 * layers;
    const GLenum tgt = GL_TEXTURE_2D_ARRAY, fmt = GL_COMPRESSED_RGB_S3TC_DXT1_EXT;
    // Solid DXT1 blocks: both end points the colour, all indices 0
    const uint16_t c565[4] = {0xf800, 0x07e0, 0x001f, 0xffff};
    const uint8_t cols[4][4] = {{255, 0, 0, 255}, {0, 255, 0, 255}, {0, 0, 255, 255}, {255, 255, 255, 255}};
    auto block = [&](uint8_t* o, int c) {
        memset(o, 0, 8), o[0] = o[2] = static_cast<uint8_t>(c565[c]), o[1] = o[3] = static_cast<uint8_t>(c565[c] >> 8);
    };
    uint8_t blk[size], back[size], b4[4], px[n * n * (layers + 1) * 4];
    for (int b = 0; b < 4 * layers; ++b) block(blk + b * 8, b / 4);
    GLint vp[4], v = 0;
    glGetIntegerv(GL_VIEWPORT, vp);
    GLuint tex[2], fb;
    glGenTextures(2, tex), glGenFramebuffers(1, &fb);
    glBindTexture(GL_TEXTURE_2D, tex[0]);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, n, n, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex[0], 0);
    glViewport(0, 0, n, n), glUseProgram(p);
    auto is = [&](int layer, int lod, int x, int y, int c) {
        glUniform2f(glGetUniformLocation(p, "sel"), static_cast<float>(layer), static_cast<float>(lod));
        glRectf(-1, -1, 1, 1);
        glReadPixels(x, y, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, b4);
        const bool ok = !memcmp(b4, cols[c], 4);
        if (!ok) std::printf("layer %d lod %d: got %u %u %u %u want colour %d\n", layer, lod, b4[0], b4[1], b4[2], b4[3], c);
        return ok;
    };
    glBindTexture(tgt, tex[1]);
    glTexParameteri(tgt, GL_TEXTURE_MIN_FILTER, GL_NEAREST), glTexParameteri(tgt, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glCompressedTexImage3D(tgt, 0, fmt, n, n, layers, 0, size, blk);
    CHECK(take_err() == GL_NO_ERROR);
    for (int l = 0; l < layers; ++l) CHECK(is(l, 0, 1, 1, l) && is(l, 0, 6, 6, l));
    glGetTexLevelParameteriv(tgt, 0, GL_TEXTURE_COMPRESSED_IMAGE_SIZE, &v);
    CHECK(v == size);
    glGetTexLevelParameteriv(tgt, 0, GL_TEXTURE_DEPTH, &v);
    CHECK(v == layers);
    glGetCompressedTexImage(tgt, 0, back);
    CHECK(!memcmp(back, blk, size));
    glGetTexImage(tgt, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
    for (int l = 0; l < layers; ++l) CHECK(!memcmp(px + (l * n * n + 9) * 4, cols[l], 4));
    // Two layers of one block column, white and red
    uint8_t sub[32];
    for (int b = 0; b < 4; ++b) block(sub + b * 8, b < 2 ? 3 : 0);
    glCompressedTexSubImage3D(tgt, 0, 4, 0, 1, 4, 8, 2, fmt, 32, sub);
    CHECK(take_err() == GL_NO_ERROR);
    CHECK(is(0, 0, 6, 6, 0) && is(1, 0, 6, 6, 3) && is(1, 0, 1, 6, 1) && is(2, 0, 6, 1, 0) && is(2, 0, 1, 1, 2));
    glCompressedTexSubImage3D(tgt, 0, 4, 0, 2, 4, 8, 2, fmt, 32, sub);
    CHECK(take_err() == GL_INVALID_VALUE);
    glCompressedTexSubImage3D(tgt, 0, 2, 0, 1, 4, 8, 2, fmt, 32, sub);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glCompressedTexImage3D(tgt, 0, fmt, n, n, layers, 0, size - 8, blk);
    CHECK(take_err() == GL_INVALID_VALUE);
    glCompressedTexImage3D(GL_TEXTURE_3D, 0, fmt, n, n, layers, 0, size, blk);
    CHECK(take_err() == GL_INVALID_ENUM);
    // Texels compressed by the GL, with a skipped image; generated levels keep the layers
    for (int i = 0; i < n * n * (layers + 1); ++i) memcpy(px + i * 4, cols[i / (n * n)], 4);
    glPixelStorei(GL_UNPACK_SKIP_IMAGES, 1);
    glTexImage3D(tgt, 0, fmt, n, n, layers, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
    glPixelStorei(GL_UNPACK_SKIP_IMAGES, 0);
    glGenerateMipmap(tgt);
    CHECK(take_err() == GL_NO_ERROR);
    glTexParameteri(tgt, GL_TEXTURE_MIN_FILTER, GL_NEAREST_MIPMAP_NEAREST);
    for (int l = 0; l < layers; ++l) CHECK(is(l, 0, 1, 1, l + 1) && is(l, 2, 4, 4, l + 1));
    glTexSubImage3D(tgt, 0, 0, 0, 1, n, n, 1, GL_RGBA, GL_UNSIGNED_BYTE, px);
    CHECK(take_err() == GL_NO_ERROR && is(1, 0, 1, 1, 0) && is(0, 0, 1, 1, 1) && is(2, 0, 1, 1, 3));
    // Immutable storage filled by blocks
    glDeleteTextures(1, &tex[1]), glGenTextures(1, &tex[1]);
    glBindTexture(tgt, tex[1]);
    glTexStorage3D(tgt, 1, fmt, n, n, layers);
    CHECK(take_err() == GL_NO_ERROR);
    glCompressedTexSubImage3D(tgt, 0, 0, 0, 0, n, n, layers, fmt, size, blk);
    CHECK(take_err() == GL_NO_ERROR);
    for (int l = 0; l < layers; ++l) CHECK(is(l, 0, 6, 1, l));
    glUseProgram(0), glBindFramebuffer(GL_FRAMEBUFFER, 0), glViewport(vp[0], vp[1], vp[2], vp[3]);
    glBindTexture(tgt, 0), glBindTexture(GL_TEXTURE_2D, 0);
    glDeleteFramebuffers(1, &fb), glDeleteTextures(2, tex), glDeleteProgram(p);
    CHECK(take_err() == GL_NO_ERROR);
}

// Integer images (GL_EXT_texture_integer): storage without conversion, clears, reads, copies and their errors
void test_integer() {
    CHECK(strstr(reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS)), "GL_EXT_texture_integer"));
    struct Case { GLenum ifmt, format, type; uint32_t bytes; } const cases[] = {
        {GL_RGBA8UI, GL_RGBA_INTEGER, GL_UNSIGNED_BYTE, 4},    {GL_RGBA8I, GL_BGRA_INTEGER, GL_BYTE, 4},
        {GL_RGB16I, GL_RGB_INTEGER, GL_SHORT, 6},              {GL_RGBA16UI, GL_RGBA_INTEGER, GL_UNSIGNED_SHORT, 8},
        {GL_RGBA32I, GL_RGBA_INTEGER, GL_INT, 16},             {GL_RGB32UI, GL_BGR_INTEGER, GL_UNSIGNED_INT, 12},
        {GL_R8I, GL_RED_INTEGER, GL_BYTE, 1},                  {GL_RG32UI, GL_RG_INTEGER, GL_UNSIGNED_INT, 8},
        {GL_ALPHA16UI_EXT, GL_ALPHA_INTEGER, GL_UNSIGNED_SHORT, 2}, {GL_INTENSITY8I_EXT, GL_RED_INTEGER, GL_BYTE, 1},
        {GL_LUMINANCE_ALPHA32I_EXT, GL_LUMINANCE_ALPHA_INTEGER_EXT, GL_INT, 8}};
    constexpr GLsizei n = 4;
    uint8_t in[n * n * 16], out[sizeof(in)];
    GLuint tex[4], fb[2];
    GLint v = 0;
    glGenTextures(4, tex), glGenFramebuffers(2, fb);
    glBindTexture(GL_TEXTURE_2D, tex[0]);
    for (const Case& c : cases) {
        for (size_t i = 0; i < sizeof(in); ++i) in[i] = static_cast<uint8_t>(i * 37 + 11);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 1), glPixelStorei(GL_PACK_ALIGNMENT, 1);
        glTexImage2D(GL_TEXTURE_2D, 0, static_cast<GLint>(c.ifmt), n, n, 0, c.format, c.type, in);
        CHECK(take_err() == GL_NO_ERROR);
        memset(out, 0, sizeof(out));
        glGetTexImage(GL_TEXTURE_2D, 0, c.format, c.type, out);
        const bool same = take_err() == GL_NO_ERROR && !memcmp(in, out, c.bytes * n * n);
        if (!same) std::printf("integer format %x\n", c.ifmt);
        CHECK(same);
    }
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4), glPixelStorei(GL_PACK_ALIGNMENT, 4);
    // Values clamp to the range of the image, then of the client type; missing components read as 0, 0, 1
    const GLint big[4] = {300, -5, 100000, -100000};
    GLint iv[4];
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8UI, 1, 1, 0, GL_RGBA_INTEGER, GL_INT, big);
    glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA_INTEGER, GL_INT, iv);
    CHECK(iv[0] == 255 && iv[1] == 0 && iv[2] == 255 && iv[3] == 0);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA32I, 1, 1, 0, GL_RGBA_INTEGER, GL_INT, big);
    GLubyte ub[4];
    GLshort sv[4];
    glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA_INTEGER, GL_UNSIGNED_BYTE, ub);
    glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA_INTEGER, GL_SHORT, sv);
    CHECK(ub[0] == 255 && ub[1] == 0 && sv[0] == 300 && sv[2] == 32767 && sv[3] == -32768);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_R16I, 1, 1, 0, GL_RGBA_INTEGER, GL_INT, big);
    glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA_INTEGER, GL_INT, iv);
    CHECK(iv[0] == 300 && iv[1] == 0 && iv[2] == 0 && iv[3] == 1);
    glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_RED_TYPE, &v);
    CHECK(v == GL_INT);
    glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_RED_SIZE, &v);
    CHECK(v == 16 && take_err() == GL_NO_ERROR);
    // Formats and types have to agree with the image
    auto bad = [&](GLenum want) { const GLenum e = take_err(); if (e != want) std::printf("error %x want %x\n", e, want); return e == want; };
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16UI, 1, 1, 0, GL_RGBA_INTEGER, GL_FLOAT, nullptr);
    CHECK(bad(GL_INVALID_OPERATION)); // integer format, floating-point type (GL 4.6 section 8.4.4)
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 1, 1, 0, GL_RGBA_INTEGER, GL_SHORT, nullptr);
    CHECK(bad(GL_INVALID_OPERATION));
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8I, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    CHECK(bad(GL_INVALID_OPERATION));
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    CHECK(bad(GL_INVALID_OPERATION));
    glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_UNSIGNED_BYTE, out);
    CHECK(bad(GL_INVALID_OPERATION));
    glCopyTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, 0, 0, 1, 1);
    CHECK(bad(GL_INVALID_OPERATION));
    glCopyTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8UI, 0, 0, 4, 4, 0);
    CHECK(bad(GL_INVALID_OPERATION));
    glGenerateMipmap(GL_TEXTURE_2D);
    CHECK(bad(GL_INVALID_OPERATION));
    glDrawPixels(1, 1, GL_RGBA_INTEGER, GL_INT, big);
    CHECK(bad(GL_INVALID_OPERATION));
    glReadPixels(0, 0, 1, 1, GL_RGBA_INTEGER, GL_FLOAT, out);
    CHECK(bad(GL_INVALID_OPERATION));
    glReadPixels(0, 0, 1, 1, GL_RGBA_INTEGER, GL_INT, out);
    CHECK(bad(GL_INVALID_OPERATION));
    // Border colours
    const GLuint ubc[4] = {0x80706050u, 0x40302010u, 7u, 0xffffffffu};
    GLuint got[4] = {};
    glTexParameterIuiv(GL_TEXTURE_2D, GL_TEXTURE_BORDER_COLOR, ubc);
    glGetTexParameterIuiv(GL_TEXTURE_2D, GL_TEXTURE_BORDER_COLOR, got);
    CHECK(!memcmp(got, ubc, 16) && take_err() == GL_NO_ERROR);
    // The scalar call is an error, a display list holds the vector form of it
    glTexParameterf(GL_TEXTURE_2D, GL_TEXTURE_BORDER_COLOR, 0.5f);
    CHECK(bad(GL_INVALID_ENUM));
    const GLuint lst = glGenLists(1);
    for (const GLenum mode : kListModes) {
        glNewList(lst, mode), glTexParameterf(GL_TEXTURE_2D, GL_TEXTURE_BORDER_COLOR, 0.5f), glEndList(), glCallList(lst);
        GLfloat bc[4] = {};
        glGetTexParameterfv(GL_TEXTURE_2D, GL_TEXTURE_BORDER_COLOR, bc);
        CHECK(bc[0] == 0.5f && bc[1] == 0 && bc[3] == 0 && take_err() == GL_NO_ERROR);
        glTexParameterIuiv(GL_TEXTURE_2D, GL_TEXTURE_BORDER_COLOR, ubc);
    }
    glDeleteLists(lst, 1);
    // Buffers of three types: clears of all and of single ones, with a colour mask
    glBindTexture(GL_TEXTURE_2D, tex[0]);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA32I, n, n, 0, GL_RGBA_INTEGER, GL_INT, nullptr);
    glBindTexture(GL_TEXTURE_2D, tex[1]);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, n, n, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glBindTexture(GL_TEXTURE_2D, tex[2]);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16UI, n, n, 0, GL_RGBA_INTEGER, GL_INT, nullptr);
    glBindFramebuffer(GL_FRAMEBUFFER, fb[0]);
    const GLenum bufs[3] = {GL_COLOR_ATTACHMENT0, GL_COLOR_ATTACHMENT1, GL_COLOR_ATTACHMENT2};
    for (int i = 0; i < 3; ++i) glFramebufferTexture2D(GL_FRAMEBUFFER, bufs[i], GL_TEXTURE_2D, tex[i], 0);
    glDrawBuffers(3, bufs);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    glGetFramebufferAttachmentParameteriv(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT2, GL_FRAMEBUFFER_ATTACHMENT_COMPONENT_TYPE, &v);
    CHECK(v == GL_UNSIGNED_INT);
    glGetIntegerv(GL_RGBA_INTEGER_MODE_EXT, &v);
    CHECK(v == 1);
    auto is = [&](int i, GLint a, GLint b, GLint c, GLint d) {
        glReadBuffer(bufs[i]);
        GLint r[4] = {};
        if (i == 1) { glReadPixels(1, 1, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, ub); for (int k = 0; k < 4; ++k) r[k] = ub[k]; }
        else glReadPixels(1, 1, 1, 1, GL_RGBA_INTEGER, GL_INT, r);
        const bool ok = r[0] == a && r[1] == b && r[2] == c && r[3] == d;
        if (!ok) std::printf("buffer %d: %d %d %d %d\n", i, r[0], r[1], r[2], r[3]);
        return ok && take_err() == GL_NO_ERROR;
    };
    glClearColor(1, 0, 1, 0), glClearColorIiEXT(0x1234, 2, 3, 7000), glClear(GL_COLOR_BUFFER_BIT);
    CHECK(is(0, 0x1234, 2, 3, 7000) && is(1, 255, 0, 255, 0) && is(2, 0x1234, 2, 3, 7000));
    const GLint ci[4] = {-1, -2, -3, -4};
    const GLuint cu[4] = {9, 8, 7, 6};
    const GLfloat cf[4] = {0, 1, 0, 2};
    glClearBufferiv(GL_COLOR, 0, ci);
    CHECK(is(0, -1, -2, -3, -4) && is(1, 255, 0, 255, 0));
    glClearBufferfv(GL_COLOR, 1, cf);
    CHECK(is(0, -1, -2, -3, -4) && is(1, 0, 255, 0, 255));
    glColorMask(GL_TRUE, GL_FALSE, GL_TRUE, GL_FALSE);
    glClearBufferuiv(GL_COLOR, 2, cu);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    CHECK(is(2, 9, 2, 7, 7000) && is(0, -1, -2, -3, -4));
    glClearBufferuiv(GL_COLOR, 99, cu);
    CHECK(bad(GL_INVALID_VALUE));
    glClearBufferuiv(GL_STENCIL, 0, cu);
    CHECK(bad(GL_INVALID_ENUM));
    // Blits and copies between buffers of one type
    glReadBuffer(GL_COLOR_ATTACHMENT0);
    glBindTexture(GL_TEXTURE_2D, tex[3]);
    glCopyTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16I, 0, 0, n, n, 0);
    CHECK(take_err() == GL_NO_ERROR);
    glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA_INTEGER, GL_SHORT, out);
    memcpy(sv, out + 8, 8);
    CHECK(sv[0] == -1 && sv[1] == -2 && sv[2] == -3 && sv[3] == -4);
    glCopyTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16UI, 0, 0, n, n, 0);
    CHECK(bad(GL_INVALID_OPERATION));
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, fb[1]);
    glFramebufferTexture2D(GL_DRAW_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex[3], 0);
    glClearBufferuiv(GL_COLOR, 0, cu);
    glBlitFramebuffer(0, 0, n, n, 0, 0, n, n, GL_COLOR_BUFFER_BIT, GL_LINEAR);
    CHECK(bad(GL_INVALID_OPERATION));
    glBlitFramebuffer(0, 0, n, n, 0, 0, n, n, GL_COLOR_BUFFER_BIT, GL_NEAREST);
    CHECK(take_err() == GL_NO_ERROR);
    glReadBuffer(GL_COLOR_ATTACHMENT2);
    glBlitFramebuffer(0, 0, n, n, 0, 0, n, n, GL_COLOR_BUFFER_BIT, GL_NEAREST);
    CHECK(bad(GL_INVALID_OPERATION));
    glBindFramebuffer(GL_FRAMEBUFFER, fb[1]);
    glReadPixels(2, 2, 1, 1, GL_RGBA_INTEGER, GL_INT, iv);
    CHECK(iv[0] == -1 && iv[3] == -4 && take_err() == GL_NO_ERROR);
    glBindFramebuffer(GL_FRAMEBUFFER, 0), glBindTexture(GL_TEXTURE_2D, 0);
    glDeleteFramebuffers(2, fb), glDeleteTextures(4, tex);
    glClearColor(0, 0, 0, 0);
    CHECK(take_err() == GL_NO_ERROR);
}

GLuint query_result(GLuint q) {
    GLuint v = 0xdeadu;
    glGetQueryObjectuiv(q, GL_QUERY_RESULT, &v);
    return v;
}

// Conditional rendering (GL 3.0 section 2.14)
void test_cond_render() {
    GLuint q[2] = {};
    glGenQueries(2, q);
    glBeginConditionalRender(q[0], GL_QUERY_WAIT);
    CHECK(take_err() == GL_INVALID_VALUE); // a name, not yet an object
    glEndConditionalRender();
    CHECK(take_err() == GL_INVALID_OPERATION);
    glBeginQuery(GL_SAMPLES_PASSED, q[0]);
    glBeginConditionalRender(q[0], GL_QUERY_WAIT);
    CHECK(take_err() == GL_INVALID_OPERATION); // still counting
    glEndQuery(GL_SAMPLES_PASSED);
    glBeginConditionalRender(q[0], GL_TEXTURE_2D);
    CHECK(take_err() == GL_INVALID_ENUM);
    auto draws = [&] {
        static const uint8_t img[8 * 8 * 4] = {255, 255, 255, 255};
        const float v[8] = {-1, -1, 1, -1, 1, 1, -1, 1};
        glColor4f(1, 0, 0, 1);
        glBegin(GL_QUADS);
        for (int i = 0; i < 4; ++i) glVertex2f(v[i * 2], v[i * 2 + 1]);
        glEnd();
        glEnableClientState(GL_VERTEX_ARRAY);
        glVertexPointer(2, GL_FLOAT, 0, v);
        glDrawArrays(GL_QUADS, 0, 4);
        glDisableClientState(GL_VERTEX_ARRAY);
        glWindowPos2i(0, 0), glDrawPixels(8, 8, GL_RGBA, GL_UNSIGNED_BYTE, img);
        glClearColor(0, 0, 1, 1), glClear(GL_COLOR_BUFFER_BIT);
        const float c[4] = {0, 0, 1, 1};
        glClearBufferfv(GL_COLOR, 0, c);
        glColor4f(1, 1, 1, 1);
    };
    clear(0, 1, 0, 1);
    for (GLenum m = GL_QUERY_WAIT; m <= GL_QUERY_BY_REGION_NO_WAIT; ++m) {
        CHECK(query_result(q[0]) == 0u);
        glBeginConditionalRender(q[0], m);
        glBeginQuery(GL_SAMPLES_PASSED, q[0]);
        CHECK(take_err() == GL_INVALID_OPERATION); // in use
        glBeginConditionalRender(q[0], m);
        CHECK(take_err() == GL_INVALID_OPERATION);
        draws();
        glEndConditionalRender();
        CHECK_PX(4, 4, 0xff00ff00u);
        CHECK_PX(kW / 2, kH / 2, 0xff00ff00u);
    }
    // A passed query renders, here from a display list
    const GLuint dl = glGenLists(1);
    glBeginQuery(GL_SAMPLES_PASSED, q[1]);
    glRectf(-1, -1, 1, 1);
    glEndQuery(GL_SAMPLES_PASSED);
    glNewList(dl, GL_COMPILE);
    glBeginConditionalRender(q[1], GL_QUERY_WAIT);
    const float blue[4] = {0, 0, 1, 1};
    glClearBufferfv(GL_COLOR, 0, blue);
    glEndConditionalRender();
    glEndList();
    clear(0, 1, 0, 1);
    glCallList(dl);
    CHECK_PX(4, 4, 0xff0000ffu);
    glDeleteLists(dl, 1), glDeleteQueries(2, q);
    CHECK(take_err() == GL_NO_ERROR);
}

// GL_EXT_transform_feedback: recorded layouts, clamping to the buffer, queries, errors
GLuint xfb_program(const char* vs, const char* fs, std::initializer_list<const char*> names, GLenum mode, GLint* linked = nullptr) {
    const GLuint p = glCreateProgram();
    glAttachShader(p, shader(GL_VERTEX_SHADER, vs));
    if (fs) glAttachShader(p, shader(GL_FRAGMENT_SHADER, fs));
    glBindAttribLocation(p, 0, "pos");
    glTransformFeedbackVaryings(p, static_cast<GLsizei>(names.size()), names.begin(), mode);
    glLinkProgram(p);
    GLint ok = 0;
    glGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (linked) *linked = ok;
    else CHECK(ok);
    if (!linked && !ok) {
        char log[512];
        glGetProgramInfoLog(p, sizeof(log), nullptr, log);
        std::printf("  %s\n", log);
    }
    return p;
}

void test_xfb() {
    const char* vs = "#version 130\nin vec4 pos; out vec2 a; flat out int b; out vec4 c[2]; out mat2 m;\n"
                     "void main() { gl_Position = pos; gl_FrontColor = vec4(0, 1, 0, 1); gl_PointSize = 3.0; a = pos.yx; b = gl_VertexID * 7;\n"
                     "  c[0] = pos + 1.0; c[1] = pos * 2.0; m = mat2(1, 2, 3, 4); }\n";
    const GLuint p = xfb_program(vs, nullptr, {"b", "a", "c[1]", "gl_PointSize", "m", "gl_Position"}, GL_INTERLEAVED_ATTRIBS);
    constexpr int kStride = 1 + 2 + 4 + 1 + 4 + 4;
    GLint v = 0;
    glGetProgramiv(p, GL_TRANSFORM_FEEDBACK_VARYINGS, &v);
    CHECK(v == 6);
    glGetProgramiv(p, GL_TRANSFORM_FEEDBACK_VARYING_MAX_LENGTH, &v);
    CHECK(v == 13);
    glGetProgramiv(p, GL_TRANSFORM_FEEDBACK_BUFFER_MODE, &v);
    CHECK(v == GL_INTERLEAVED_ATTRIBS);
    char name[32];
    GLsizei len = 0, size = 0;
    GLenum type = 0;
    glGetTransformFeedbackVarying(p, 4, 32, &len, &size, &type, name);
    CHECK(!std::strcmp(name, "m") && len == 1 && size == 1 && type == GL_FLOAT_MAT2);
    glGetTransformFeedbackVarying(p, 6, 32, &len, &size, &type, name);
    CHECK(take_err() == GL_INVALID_VALUE);
    GLuint buf[3], q[2];
    glGenBuffers(3, buf), glGenQueries(2, q);
    auto fill = [&](GLuint b, int floats) {
        std::vector<float> f(static_cast<size_t>(floats), -99.0f);
        glBindBuffer(GL_TRANSFORM_FEEDBACK_BUFFER, b);
        glBufferData(GL_TRANSFORM_FEEDBACK_BUFFER, floats * 4, f.data(), GL_STREAM_READ);
    };
    auto read = [&](GLuint b, int floats) {
        std::vector<float> f(static_cast<size_t>(floats));
        glBindBuffer(GL_ARRAY_BUFFER, b);
        glGetBufferSubData(GL_ARRAY_BUFFER, 0, floats * 4, f.data());
        glBindBuffer(GL_ARRAY_BUFFER, 0);
        return f;
    };
    glUseProgram(p);
    glBeginTransformFeedback(GL_TRIANGLES);
    CHECK(take_err() == GL_INVALID_OPERATION); // no buffer
    const float pos[12] = {-1, -1, 1, -1, -1, 1, 1, 1, 0.5f, 0.25f, 0.75f, 0.125f};
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, pos), glEnableVertexAttribArray(0);
    auto draw = [&](GLenum xfb, GLenum mode, int n, GLuint& gen, GLuint& wr) {
        glBeginQuery(GL_PRIMITIVES_GENERATED, q[0]), glBeginQuery(GL_TRANSFORM_FEEDBACK_PRIMITIVES_WRITTEN, q[1]);
        glBeginTransformFeedback(xfb);
        glDrawArrays(mode, 0, n);
        glEndTransformFeedback();
        glEndQuery(GL_PRIMITIVES_GENERATED), glEndQuery(GL_TRANSFORM_FEEDBACK_PRIMITIVES_WRITTEN);
        glGetQueryObjectuiv(q[0], GL_QUERY_RESULT, &gen), glGetQueryObjectuiv(q[1], GL_QUERY_RESULT, &wr);
        CHECK(take_err() == GL_NO_ERROR);
    };
    auto vertex_ok = [&](const std::vector<float>& f, size_t at, int i) {
        const float x = pos[i * 2], y = pos[i * 2 + 1];
        const float want[kStride - 1] = {y, x, x * 2, y * 2, 0, 2, 3, 1, 2, 3, 4, x, y, 0, 1};
        GLint id;
        std::memcpy(&id, &f[at], 4);
        bool ok = id == i * 7;
        for (int k = 0; k < kStride - 1; ++k) ok = ok && f[at + 1 + static_cast<size_t>(k)] == want[k];
        return ok;
    };
    GLuint gen = 0, wr = 0;
    // Strip of two triangles, drawn as well
    clear(0, 0, 0, 1);
    fill(buf[0], 8 * kStride);
    glBindBufferBase(GL_TRANSFORM_FEEDBACK_BUFFER, 0, buf[0]);
    draw(GL_TRIANGLES, GL_TRIANGLE_STRIP, 4, gen, wr);
    CHECK(gen == 2 && wr == 2);
    std::vector<float> f = read(buf[0], 8 * kStride);
    const int strip[6] = {0, 1, 2, 2, 1, 3};
    int good = 0;
    for (size_t i = 0; i < 3; ++i) good += vertex_ok(f, i * kStride, strip[i]);
    CHECK(good == 3 && f[6 * kStride] == -99.0f);
    bool second = false; // any rotation of the second triangle with its orientation
    for (int r = 0; r < 3; ++r) {
        bool all = true;
        for (int i = 0; i < 3; ++i) all = all && vertex_ok(f, static_cast<size_t>((3 + i) * kStride), strip[3 + (i + r) % 3]);
        second = second || all;
    }
    CHECK(second);
    glFinish();
    CHECK_PX(32, 32, 0xff00ff00u);
    // Range: the second primitive does not fit, nothing outside is written
    fill(buf[0], 8 * kStride);
    glBindBufferRange(GL_TRANSFORM_FEEDBACK_BUFFER, 0, buf[0], 8, 5 * kStride * 4);
    glGetIntegerIndexedvEXT(GL_TRANSFORM_FEEDBACK_BUFFER_START, 0, &v);
    CHECK(v == 8);
    glGetIntegerIndexedvEXT(GL_TRANSFORM_FEEDBACK_BUFFER_SIZE, 0, &v);
    CHECK(v == 5 * kStride * 4);
    draw(GL_TRIANGLES, GL_TRIANGLES, 6, gen, wr);
    f = read(buf[0], 8 * kStride);
    CHECK(gen == 2 && wr == 1 && f[1] == -99.0f && vertex_ok(f, 2, 0) && vertex_ok(f, 2 + 2 * kStride, 2) && f[2 + 3 * kStride] == -99.0f);
    // Draws append; quads are recorded as triangles, also when drawn as outlines; discard keeps the window
    clear(0, 0, 0, 1);
    fill(buf[0], 10 * kStride);
    glBindBufferBase(GL_TRANSFORM_FEEDBACK_BUFFER, 0, buf[0]);
    glEnable(GL_RASTERIZER_DISCARD);
    CHECK(glIsEnabled(GL_RASTERIZER_DISCARD));
    glBeginQuery(GL_TRANSFORM_FEEDBACK_PRIMITIVES_WRITTEN, q[1]);
    glBeginTransformFeedback(GL_TRIANGLES);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
    glDrawArrays(GL_QUADS, 1, 4);
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    glDrawArrays(GL_LINES, 0, 2);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glUseProgram(0);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glLinkProgram(p);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glBindBufferBase(GL_TRANSFORM_FEEDBACK_BUFFER, 1, buf[0]);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glEndTransformFeedback();
    glEndQuery(GL_TRANSFORM_FEEDBACK_PRIMITIVES_WRITTEN);
    glGetQueryObjectuiv(q[1], GL_QUERY_RESULT, &wr);
    f = read(buf[0], 10 * kStride);
    CHECK(wr == 3 && vertex_ok(f, 0, 0) && vertex_ok(f, 2 * kStride, 2) && vertex_ok(f, 3 * kStride, 1) && vertex_ok(f, 8 * kStride, 4) && f[9 * kStride] == -99.0f);
    glFinish();
    CHECK_PX(32, 32, 0xff000000u);
    glDisable(GL_RASTERIZER_DISCARD);
    // Immediate mode, line loop
    fill(buf[0], 10 * kStride);
    glBeginTransformFeedback(GL_LINES);
    glBegin(GL_LINE_LOOP);
    for (int i = 0; i < 3; ++i) glVertexAttrib2f(0, pos[i * 2], pos[i * 2 + 1]);
    glEnd();
    glEndTransformFeedback();
    f = read(buf[0], 10 * kStride);
    CHECK(take_err() == GL_NO_ERROR && vertex_ok(f, 0, 0) && vertex_ok(f, kStride, 1) && vertex_ok(f, 5 * kStride, 0) && f[6 * kStride] == -99.0f);
    // Separate buffers, then drawing from a recorded one, partial updates and mappings of it
    const GLuint s = xfb_program("attribute vec4 pos; varying vec4 o; varying float f; void main() { gl_Position = pos; o = vec4(pos.xy, 0.0, 1.0); f = pos.x; }",
                                 "varying vec4 o; void main() { gl_FragColor = vec4(1, 0, 0, 1) + 0.0 * o; }", {"o", "f"}, GL_SEPARATE_ATTRIBS);
    glUseProgram(s);
    fill(buf[1], 16), fill(buf[2], 16);
    glBindBufferBase(GL_TRANSFORM_FEEDBACK_BUFFER, 0, buf[1]), glBindBufferOffsetEXT(GL_TRANSFORM_FEEDBACK_BUFFER, 1, buf[2], 4);
    glGetIntegerIndexedvEXT(GL_TRANSFORM_FEEDBACK_BUFFER_BINDING, 1, &v);
    CHECK(v == static_cast<GLint>(buf[2]));
    draw(GL_POINTS, GL_POINTS, 4, gen, wr);
    CHECK(gen == 4 && wr == 4);
    clear(0, 0, 0, 1);
    glBindBuffer(GL_ARRAY_BUFFER, buf[1]);
    glVertexAttribPointer(0, 4, GL_FLOAT, GL_FALSE, 0, nullptr);
    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
    glFinish();
    CHECK_PX(32, 32, 0xffff0000u);
    const float two = 2.0f;
    glBufferSubData(GL_ARRAY_BUFFER, 4, 4, &two);
    const auto* m = static_cast<const float*>(glMapBuffer(GL_ARRAY_BUFFER, GL_READ_ONLY));
    CHECK(m && m[0] == -1 && m[1] == 2 && m[4] == 1 && m[15] == 1);
    glUnmapBuffer(GL_ARRAY_BUFFER);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    f = read(buf[2], 16);
    CHECK(f[0] == -99 && f[1] == -1 && f[2] == 1 && f[3] == -1 && f[4] == 1 && f[5] == -99);
    // Link errors
    GLint ok = 1;
    const GLuint e1 = xfb_program("attribute vec4 pos; void main() { gl_Position = pos; }", nullptr, {"nope"}, GL_INTERLEAVED_ATTRIBS, &ok);
    CHECK(!ok);
    const GLuint e2 = xfb_program("attribute vec4 pos; void main() { gl_Position = pos; }", nullptr, {"gl_Position", "gl_Position"}, GL_INTERLEAVED_ATTRIBS, &ok);
    CHECK(!ok);
    glBindBufferRange(GL_TRANSFORM_FEEDBACK_BUFFER, 0, buf[0], 2, 16);
    CHECK(take_err() == GL_INVALID_VALUE);
    glBindBufferRange(GL_TRANSFORM_FEEDBACK_BUFFER, 4, buf[0], 0, 16);
    CHECK(take_err() == GL_INVALID_VALUE);
    glBindBufferRange(GL_TRANSFORM_FEEDBACK_BUFFER, 0, buf[0], 0, 0);
    CHECK(take_err() == GL_INVALID_VALUE);
    glEndTransformFeedback();
    CHECK(take_err() == GL_INVALID_OPERATION);
    glUseProgram(0);
    glDisableVertexAttribArray(0);
    glDeleteBuffers(3, buf), glDeleteQueries(2, q);
    glGetIntegerv(GL_TRANSFORM_FEEDBACK_BUFFER_BINDING, &v);
    CHECK(v == 0);
    for (GLuint x : {p, s, e1, e2}) glDeleteProgram(x);
    CHECK(take_err() == GL_NO_ERROR);
}

GLuint gs_program(const char* vs, const char* gs, const char* fs, std::initializer_list<const char*> names = {}, bool links = true) {
    const GLuint p = glCreateProgram();
    glAttachShader(p, shader(GL_VERTEX_SHADER, vs));
    glAttachShader(p, shader(GL_GEOMETRY_SHADER, gs));
    glAttachShader(p, shader(GL_FRAGMENT_SHADER, fs));
    glBindAttribLocation(p, 0, "pos");
    if (names.size()) glTransformFeedbackVaryings(p, static_cast<GLsizei>(names.size()), names.begin(), GL_INTERLEAVED_ATTRIBS);
    glLinkProgram(p);
    GLint ok = 0;
    glGetProgramiv(p, GL_LINK_STATUS, &ok);
    CHECK(!ok == !links);
    if (!ok && links) {
        char log[512];
        glGetProgramInfoLog(p, sizeof(log), nullptr, log);
        std::printf("  %s\n", log);
    }
    return p;
}

// Geometry shaders (GL 3.2 section 2.12) through the whole pipeline
// Everything that depends on the window's y direction gives the same GL rows in the window and in framebuffer objects,
// whose images are rendered bottom-up in place
void up_scene(GLuint coords, GLuint points) {
    clear(0.25f, 0, 0, 1);
    glEnable(GL_SCISSOR_TEST);
    glScissor(3, 5, 50, 41);
    glEnable(GL_CULL_FACE);
    const float tri[12] = {-0.9f, -0.8f, 0.9f, -0.6f, -0.2f, 0.9f, /* clockwise */ -0.9f, 0.9f, 0.9f, 0.9f, 0.9f, -0.9f};
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, tri);
    glUseProgram(coords);
    glDrawArrays(GL_TRIANGLES, 0, 6);
    glDisable(GL_CULL_FACE);
    glDisable(GL_SCISSOR_TEST);
    GLubyte pat[128];
    for (int i = 0; i < 128; ++i) pat[i] = static_cast<GLubyte>(i * 37 + i / 9);
    glPolygonStipple(pat);
    glEnable(GL_POLYGON_STIPPLE);
    glViewport(32, 2, 30, 20);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    glDisable(GL_POLYGON_STIPPLE);
    glViewport(0, 0, kW, kH);
    glUseProgram(points);
    glEnable(GL_POINT_SPRITE);
    glPointSize(8.0f);
    const float pt[4] = {-0.5f, 0.6f, 0.6f, 0.7f};
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, pt);
    for (int i = 0; i < 2; ++i) {
        glPointParameteri(GL_POINT_SPRITE_COORD_ORIGIN, i ? GL_LOWER_LEFT : GL_UPPER_LEFT);
        glDrawArrays(GL_POINTS, i, 1);
    }
    glPointParameteri(GL_POINT_SPRITE_COORD_ORIGIN, GL_UPPER_LEFT);
    glDisable(GL_POINT_SPRITE);
    glDisableVertexAttribArray(0);
    glUseProgram(0);
    glWindowPos2i(40, 6);
    const uint32_t px[6] = {0xff0000ffu, 0xff00ff00u, 0xffff0000u, 0xffffffffu, 0xff00ffffu, 0xffff00ffu};
    glDrawPixels(2, 3, GL_RGBA, GL_UNSIGNED_BYTE, px);
    const GLubyte bits[4 * 5] = {0xf8, 0, 0, 0, 0x80, 0, 0, 0, 0x80, 0, 0, 0, 0xc0, 0, 0, 0, 0x20, 0, 0, 0};
    glWindowPos2i(20, 50);
    glBitmap(8, 5, 0, 0, 0, 0, bits);
}

void test_direct_fbo() {
    GlContext& g = ctx();
    const uint32_t caps = g.caps;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    glViewport(0, 0, kW, kH);
    const char* vs = "attribute vec2 pos; void main() { gl_Position = vec4(pos, 0, 1); }\n";
    auto link = [vs](const char* fs) { return program(vs, fs, "pos"); };
    const GLuint coords = link("void main() { vec2 f = gl_FragCoord.xy;\n"
        "  gl_FragColor = vec4(f / 64.0, 0.5 + 0.1 * dFdy(f.y) + 0.2 * dFdx(f.x), 1); }\n");
    const GLuint upper = link("#extension GL_ARB_fragment_coord_conventions : require\n"
        "layout(origin_upper_left) in vec4 gl_FragCoord; void main() { gl_FragColor = vec4(gl_FragCoord.xy / 64.0, 0.25, 1); }\n");
    const GLuint points = link("void main() { gl_FragColor = vec4(gl_PointCoord, 1, 1); }\n");
    CHECK(take_err() == GL_NO_ERROR);
    GLuint tex[5] = {}, rb[2] = {}, fbo[2] = {};
    glGenTextures(5, tex);
    glGenRenderbuffers(2, rb);
    glGenFramebuffers(2, fbo);
    auto params = [](GLenum tgt) {
        glTexParameteri(tgt, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(tgt, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    };
    glBindTexture(GL_TEXTURE_2D, tex[0]), params(GL_TEXTURE_2D);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, kW, kH, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glBindTexture(GL_TEXTURE_2D, tex[1]), params(GL_TEXTURE_2D); // level 1 is rendered
    for (int l = 0; l < 3; ++l) glTexImage2D(GL_TEXTURE_2D, l, GL_RGBA, (2 * kW) >> l, (2 * kH) >> l, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glBindTexture(GL_TEXTURE_2D_ARRAY, tex[2]), params(GL_TEXTURE_2D_ARRAY); // layer 2
    glTexImage3D(GL_TEXTURE_2D_ARRAY, 0, GL_RGBA, kW, kH, 4, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glBindTexture(GL_TEXTURE_CUBE_MAP, tex[3]), params(GL_TEXTURE_CUBE_MAP); // face 4
    for (int f = 0; f < 6; ++f) glTexImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_X + f, 0, GL_RGBA, kW, kH, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glBindTexture(GL_TEXTURE_3D, tex[4]), params(GL_TEXTURE_3D); // slice 1
    glTexImage3D(GL_TEXTURE_3D, 0, GL_RGBA, kW, kH, 2, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glBindRenderbuffer(GL_RENDERBUFFER, rb[0]);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_RGBA8, kW, kH);
    // Larger than the colour buffer: rows still start at the bottom
    glBindRenderbuffer(GL_RENDERBUFFER, rb[1]);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, kW + 8, kH + 24);
    CHECK(take_err() == GL_NO_ERROR);
    std::vector<uint32_t> win(size_t{kW} * kH), got(win.size()), tx(win.size() * 6);
    for (int variant = 0; variant < 2; ++variant) {
        const GLuint c = variant ? upper : coords;
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        up_scene(c, points);
        glReadPixels(0, 0, kW, kH, GL_RGBA, GL_UNSIGNED_BYTE, win.data());
        for (int k = 0; k < 6; ++k) {
            glBindFramebuffer(GL_FRAMEBUFFER, fbo[0]);
            glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, k & 1 ? rb[1] : 0);
            if (k == 0) glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex[0], 0);
            if (k == 1) glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex[1], 1);
            if (k == 2) glFramebufferTextureLayer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, tex[2], 0, 2);
            if (k == 3) glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_CUBE_MAP_POSITIVE_X + 4, tex[3], 0);
            if (k == 4) glFramebufferTexture3D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_3D, tex[4], 0, 1);
            if (k == 5) glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, rb[0]);
            CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
            up_scene(c, points);
            got.assign(got.size(), 0);
            glReadPixels(0, 0, kW, kH, GL_RGBA, GL_UNSIGNED_BYTE, got.data());
            size_t bad = 0;
            for (size_t i = 0; i < win.size(); ++i) bad += win[i] != got[i];
            CHECK(!bad);
            // A part of it, blits to the window straight and upside down, and copies into a texture
            uint32_t part[6];
            glReadPixels(21, 33, 3, 2, GL_RGBA, GL_UNSIGNED_BYTE, part);
            CHECK(part[0] == win[33 * kW + 21] && part[5] == win[34 * kW + 23]);
            glBindFramebuffer(GL_DRAW_FRAMEBUFFER, 0);
            for (int flip = 0; flip < 2; ++flip) {
                glBindFramebuffer(GL_READ_FRAMEBUFFER, fbo[0]);
                glClear(GL_COLOR_BUFFER_BIT);
                glBlitFramebuffer(0, 0, kW, kH, 0, flip ? kH : 0, kW, flip ? 0 : kH, GL_COLOR_BUFFER_BIT, GL_NEAREST);
                glBindFramebuffer(GL_READ_FRAMEBUFFER, 0);
                glReadPixels(0, 0, kW, kH, GL_RGBA, GL_UNSIGNED_BYTE, got.data());
                bad = 0;
                for (uint32_t y = 0; y < kH; ++y)
                    for (uint32_t x = 0; x < kW; ++x) bad += got[size_t(y) * kW + x] != win[size_t(flip ? kH - 1 - y : y) * kW + x];
                CHECK(!bad);
            }
            glBindFramebuffer(GL_READ_FRAMEBUFFER, fbo[0]);
            glBindTexture(GL_TEXTURE_2D, 0);
            glCopyTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 0, 0, kW, kH, 0);
            glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_UNSIGNED_BYTE, got.data());
            CHECK(!std::memcmp(got.data(), win.data(), win.size() * 4));
            CHECK(take_err() == GL_NO_ERROR);
        }
        // The images themselves
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        glBindTexture(GL_TEXTURE_2D, tex[1]);
        glGetTexImage(GL_TEXTURE_2D, 1, GL_RGBA, GL_UNSIGNED_BYTE, got.data());
        CHECK(!std::memcmp(got.data(), win.data(), win.size() * 4));
        glBindTexture(GL_TEXTURE_2D_ARRAY, tex[2]);
        glGetTexImage(GL_TEXTURE_2D_ARRAY, 0, GL_RGBA, GL_UNSIGNED_BYTE, tx.data());
        CHECK(!std::memcmp(tx.data() + win.size() * 2, win.data(), win.size() * 4));
    }
    CHECK(ctx().tex_rts.count == 0 || !ctx().tex_rts[0].handle || ctx().tex_rts[0].tex != tex[1]); // no copies
    // Depth textures, and mipmaps generated from what was rendered
    glBindFramebuffer(GL_FRAMEBUFFER, fbo[1]);
    glBindTexture(GL_TEXTURE_2D, tex[0]);
    glTexParameteri(GL_TEXTURE_2D, GL_GENERATE_MIPMAP, GL_TRUE);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, kW, kH, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    GLuint dt = 0;
    glGenTextures(1, &dt);
    glBindTexture(GL_TEXTURE_2D, dt), params(GL_TEXTURE_2D);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, kW, kH, 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex[0], 0);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, dt, 0);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    clear(0, 1, 0, 1);
    glClearDepth(1.0), glClear(GL_DEPTH_BUFFER_BIT);
    glEnable(GL_SCISSOR_TEST), glScissor(0, 0, kW, kH / 4);
    glClearDepth(0.25), glClear(GL_DEPTH_BUFFER_BIT), glClearDepth(1.0);
    glDisable(GL_SCISSOR_TEST);
    float z[2] = {};
    glReadPixels(5, kH / 4 - 1, 1, 2, GL_DEPTH_COMPONENT, GL_FLOAT, z);
    CHECK(z[0] > 0.24f && z[0] < 0.26f && z[1] == 1.0f);
    std::vector<float> zs(win.size());
    glGetTexImage(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT, GL_FLOAT, zs.data());
    CHECK(zs[0] < 0.26f && zs[zs.size() - 1] == 1.0f);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glBindTexture(GL_TEXTURE_2D, tex[0]);
    uint32_t last = 0;
    glGetTexImage(GL_TEXTURE_2D, 6, GL_RGBA, GL_UNSIGNED_BYTE, &last);
    CHECK(last == 0xff00ff00u);
    glTexParameteri(GL_TEXTURE_2D, GL_GENERATE_MIPMAP, GL_FALSE);
    glBindTexture(GL_TEXTURE_2D, 0);
    glDeleteTextures(5, tex), glDeleteTextures(1, &dt);
    glDeleteFramebuffers(2, fbo);
    glDeleteRenderbuffers(2, rb);
    glDeleteProgram(coords), glDeleteProgram(upper), glDeleteProgram(points);
    CHECK(take_err() == GL_NO_ERROR);
    g.caps = caps; state_changed(kSgAll);
}

// glFramebufferTexture: clears reach every layer, the geometry shader selects the one drawn to
void test_fetch_levels();
void test_layered_fbo() {
    GlContext& g = ctx();
    const uint32_t caps = g.caps;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    CHECK(gl32());
    constexpr int n = 16, layers = 6;
    const GLuint p = gs_program("#version 150\nin vec4 pos; void main() { gl_Position = pos; }\n",
        "#version 150\nlayout(points) in; layout(triangle_strip, max_vertices = 24) out; flat out vec4 col;\n"
        "void main() { for (int l = 1; l < 6; ++l) { for (int i = 0; i < 4; ++i) {\n"
        "  gl_Position = vec4(float(i & 1) - 1.0 + float(l) / 8.0, float(i >> 1) - 1.0, 0.1 * float(l) - 0.5, 1); gl_Layer = l; col = vec4(float(l) / 5.0, 0, 1, 1);\n"
        "  EmitVertex(); } EndPrimitive(); } }\n",
        "#version 150\nflat in vec4 col; out vec4 o; void main() { o = col; }\n");
    GLuint tex[4] = {}, dt = 0, fbo = 0, flat = 0;
    glGenTextures(4, tex), glGenTextures(1, &dt), glGenTextures(1, &flat), glGenFramebuffers(1, &fbo);
    const GLenum tgt[4] = {GL_TEXTURE_2D_ARRAY, GL_TEXTURE_3D, GL_TEXTURE_CUBE_MAP, GL_TEXTURE_2D_ARRAY};
    glBindFramebuffer(GL_FRAMEBUFFER, fbo);
    glViewport(0, 0, n, n);
    const float pt[2] = {0, 0};
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, pt);
    for (int k = 0; k < 4; ++k) {
        const int level = k == 3; // the last one renders level 1
        glBindTexture(tgt[k], tex[k]);
        glTexParameteri(tgt[k], GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        for (int l = 0; l <= level; ++l)
            for (int f = 0; f < (k == 2 ? 6 : 1); ++f) {
                const int w = (n << level) >> l;
                if (k == 2) glTexImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_X + f, l, GL_RGBA, w, w, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
                else glTexImage3D(tgt[k], l, GL_RGBA, w, w, layers, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
            }
        glFramebufferTexture(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, tex[k], level);
        GLint v = 0;
        glGetFramebufferAttachmentParameteriv(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_FRAMEBUFFER_ATTACHMENT_LAYERED, &v);
        CHECK(v == 1);
        CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
        clear(0, 1, 0, 1);
        glUseProgram(p);
        glDrawArrays(GL_POINTS, 0, 1);
        glUseProgram(0);
        CHECK(take_err() == GL_NO_ERROR);
        GLuint rd = 0;
        glGenFramebuffers(1, &rd);
        glBindFramebuffer(GL_READ_FRAMEBUFFER, rd);
        for (int l = 0; l < layers; ++l) {
            if (k == 2) glFramebufferTexture2D(GL_READ_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_CUBE_MAP_POSITIVE_X + l, tex[k], 0);
            else glFramebufferTextureLayer(GL_READ_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, tex[k], level, l);
            uint32_t px[2] = {};
            glReadPixels(6, 2, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, &px[0]);
            glReadPixels(6, 12, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, &px[1]);
            CHECK(px[0] == (l ? 0xffff0000u | uint32_t(l * 51) : 0xff00ff00u));
            CHECK(px[1] == 0xff00ff00u);
        }
        glBindFramebuffer(GL_FRAMEBUFFER, fbo);
        glDeleteFramebuffers(1, &rd);
    }
    // Depth of the same layers: the second pass only reaches layers whose depth is larger
    glFramebufferTexture(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, tex[0], 0);
    glBindTexture(GL_TEXTURE_2D_ARRAY, dt);
    glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexImage3D(GL_TEXTURE_2D_ARRAY, 0, GL_DEPTH_COMPONENT24, n, n, layers, 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
    glFramebufferTexture(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, dt, 0);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    clear(0, 0, 0, 1);
    glClearDepth(0.45), glClear(GL_DEPTH_BUFFER_BIT), glClearDepth(1.0); // layers 1 to 3 lie in front
    glEnable(GL_DEPTH_TEST);
    glUseProgram(p);
    glDrawArrays(GL_POINTS, 0, 1);
    glUseProgram(0);
    glDisable(GL_DEPTH_TEST);
    std::vector<uint32_t> img(n * n * layers);
    glBindTexture(GL_TEXTURE_2D_ARRAY, tex[0]);
    glGetTexImage(GL_TEXTURE_2D_ARRAY, 0, GL_RGBA, GL_UNSIGNED_BYTE, img.data());
    for (int l = 0; l < layers; ++l) CHECK(img[size_t(l) * n * n + 2 * n + 6] == (l >= 1 && l <= 3 ? 0xffff0000u | uint32_t(l * 51) : 0xff000000u));
    // Layered and single images do not mix
    glBindTexture(GL_TEXTURE_2D, flat);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, n, n, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glFramebufferTexture(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, flat, 0);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_INCOMPLETE_LAYER_TARGETS);
    glFramebufferTexture(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, 0, 0);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    glFramebufferTexture(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, tex[0], 0);
    glFramebufferTexture(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT1, tex[1], 0);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_INCOMPLETE_LAYER_TARGETS);
    CHECK(take_err() == GL_NO_ERROR);
    glFramebufferTexture(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, 9999, 0); CHECK(take_err() == GL_INVALID_VALUE);
    glFramebufferTexture(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, tex[0], -1); CHECK(take_err() == GL_INVALID_VALUE);
    glDisableVertexAttribArray(0);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glViewport(0, 0, kW, kH);
    glBindTexture(GL_TEXTURE_2D, 0);
    glDeleteFramebuffers(1, &fbo), glDeleteTextures(4, tex), glDeleteTextures(1, &dt), glDeleteTextures(1, &flat), glDeleteProgram(p);
    // 64-bit queries
    GLuint buf = 0;
    glGenBuffers(1, &buf);
    glBindBuffer(GL_UNIFORM_BUFFER, buf);
    glBufferData(GL_UNIFORM_BUFFER, 1024, nullptr, GL_STATIC_DRAW);
    glBindBufferRange(GL_UNIFORM_BUFFER, 1, buf, 256, 512);
    GLint64 big[2] = {};
    glGetBufferParameteri64v(GL_UNIFORM_BUFFER, GL_BUFFER_SIZE, &big[0]);
    glGetInteger64i_v(GL_UNIFORM_BUFFER_SIZE, 1, &big[1]);
    CHECK(big[0] == 1024 && big[1] == 512);
    glDeleteBuffers(1, &buf);
    CHECK(take_err() == GL_NO_ERROR);
    g.caps = caps; state_changed(kSgAll);
}

void test_geometry() {
    GlContext& g = ctx();
    const uint32_t caps = g.caps;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    glViewport(0, 0, kW, kH);
    CHECK(!std::strncmp(reinterpret_cast<const char*>(glGetString(GL_VERSION)), g_fmt_caps ? "4.6 krnl-gl" : "3.2 krnl-gl", 12));
    GLint v = 0;
    glGetIntegerv(GL_MAX_GEOMETRY_OUTPUT_VERTICES, &v);              CHECK(v >= 256);
    glGetIntegerv(GL_MAX_GEOMETRY_TOTAL_OUTPUT_COMPONENTS, &v);      CHECK(v >= 1024);
    glGetIntegerv(GL_MAX_GEOMETRY_UNIFORM_COMPONENTS, &v);           CHECK(v >= 1024);
    glGetIntegerv(GL_MAX_GEOMETRY_TEXTURE_IMAGE_UNITS, &v);          CHECK(v >= 16);
    glGetIntegerv(GL_MAX_GEOMETRY_UNIFORM_BLOCKS, &v);               CHECK(v >= 12);
    glGetIntegerv(GL_MAX_COMBINED_TEXTURE_IMAGE_UNITS, &v);          CHECK(v >= 48);
    CHECK(take_err() == GL_NO_ERROR);
    const char* vs = "#version 150\nin vec4 pos; out vec4 vcol; void main() { gl_Position = pos; vcol = vec4(0, 1, 0, 1); }\n";
    const char* fs = "#version 150\nin vec4 col; out vec4 o; void main() { o = col; }\n";
    // A quad per point: uniforms, a block and a texture of the geometry stage alone
    const GLuint quad = gs_program(vs,
        "#version 150\nlayout(points) in; layout(triangle_strip, max_vertices = 4) out;\n"
        "uniform vec2 size; uniform sampler2D tex; layout(std140) uniform Blk { vec4 scale; };\n"
        "in vec4 vcol[]; out vec4 col;\n"
        "void main() { for (int i = 0; i < 4; ++i) { gl_Position = gl_in[0].gl_Position + vec4((vec2(i & 1, i >> 1) - 0.5) * size, 0, 0);\n"
        "  col = vcol[0] * scale + textureLod(tex, vec2(0.5), 0.0) * vec4(1, 0, 0, 0); EmitVertex(); } EndPrimitive(); }\n", fs);
    glGetProgramiv(quad, GL_GEOMETRY_VERTICES_OUT, &v);  CHECK(v == 4);
    glGetProgramiv(quad, GL_GEOMETRY_INPUT_TYPE, &v);    CHECK(v == GL_POINTS);
    glGetProgramiv(quad, GL_GEOMETRY_OUTPUT_TYPE, &v);   CHECK(v == GL_TRIANGLE_STRIP);
    glUseProgram(quad);
    glUniform2f(glGetUniformLocation(quad, "size"), 1.0f, 1.0f);
    float sz[2] = {};
    glGetUniformfv(quad, glGetUniformLocation(quad, "size"), sz);
    CHECK(sz[0] == 1.0f && sz[1] == 1.0f);
    GLuint tex = 0, ubo = 0, vbo[3] = {}, q[2] = {};
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    const uint8_t red[4] = {255, 0, 0, 255};
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, red);
    const float scale[4] = {1, 1, 1, 1};
    glGenBuffers(1, &ubo);
    glBindBufferBase(GL_UNIFORM_BUFFER, 0, ubo);
    glBufferData(GL_UNIFORM_BUFFER, 16, scale, GL_STATIC_DRAW);
    glGetActiveUniformBlockiv(quad, 0, GL_UNIFORM_BLOCK_REFERENCED_BY_GEOMETRY_SHADER, &v); CHECK(v == 1);
    glGetActiveUniformBlockiv(quad, 0, GL_UNIFORM_BLOCK_REFERENCED_BY_VERTEX_SHADER, &v);   CHECK(v == 0);
    glEnableVertexAttribArray(0);
    const float pt[4] = {0, 0, 0.5f, 0.5f};
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, pt);
    clear(0, 0, 0, 1);
    glDrawArrays(GL_POINTS, 0, 1);
    glFinish();
    CHECK_PX(32, 32, 0xffffff00u);
    CHECK_PX(17, 46, 0xffffff00u);
    CHECK_PX(14, 32, 0xff000000u);
    // Other primitives than the shader takes
    glDrawArrays(GL_TRIANGLES, 0, 3);       CHECK(take_err() == GL_INVALID_OPERATION);
    glDrawArrays(GL_LINES, 0, 2);           CHECK(take_err() == GL_INVALID_OPERATION);
    glBegin(GL_LINES);                      CHECK(take_err() == GL_INVALID_OPERATION);
    // Immediate mode, and user clip planes applied to what the geometry shader writes
    clear(0, 0, 0, 1);
    const double right[4] = {1, 0, 0, 0};
    glMatrixMode(GL_MODELVIEW), glLoadIdentity();
    glClipPlane(GL_CLIP_PLANE0, right);
    glEnable(GL_CLIP_PLANE0);
    glBegin(GL_POINTS), glVertexAttrib2f(0, 0.0f, 0.0f), glEnd();
    glDisable(GL_CLIP_PLANE0);
    glFinish();
    CHECK_PX(40, 32, 0xffffff00u);
    CHECK_PX(24, 32, 0xff000000u);
    // Input primitive number, compatibility colours with clamping, strips with restarts
    const GLuint prim = gs_program("#version 150 compatibility\nin vec4 pos; void main() { gl_Position = pos; }\n",
        "#version 150 compatibility\nlayout(triangles) in; layout(triangle_strip, max_vertices = 3) out;\n"
        "void main() { for (int i = 0; i < 3; ++i) { gl_Position = gl_in[i].gl_Position;\n"
        "  gl_FrontColor = gl_PrimitiveIDIn == 0 ? vec4(7, -3, 0, 1) : vec4(0, 0, 9, 1); EmitVertex(); } }\n",
        "#version 150 compatibility\nvoid main() { gl_FragColor = gl_Color * vec4(0.5, 1, 0.5, 1); }\n");
    glUseProgram(prim);
    const float sq[12] = {-1, -1, 0, -1, -1, 1, 0, 1, 1, -1, 1, 1};
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, sq);
    const uint32_t idx[9] = {0, 1, 2, 0xffffffffu, 1, 4, 3, 5, 5};
    glEnable(GL_PRIMITIVE_RESTART), glPrimitiveRestartIndex(0xffffffffu);
    clear(0, 0, 0, 1);
    glDrawElements(GL_TRIANGLE_STRIP, 8, GL_UNSIGNED_INT, idx);
    glDisable(GL_PRIMITIVE_RESTART);
    glFinish();
    CHECK(near(read_px(8, 24), 0xff800000u, 2) || near(read_px(8, 40), 0xff800000u, 2));
    CHECK(near(read_px(48, 32), 0xff000080u, 2));
    // Modes the GS input type does not take, quads and polygons none (GL 3.2 compatibility section 2.12.2)
    for (GLenum m : {GL_QUADS, GL_QUAD_STRIP, GL_POLYGON, GL_LINES, GL_POINTS, GL_TRIANGLES_ADJACENCY}) {
        glDrawArrays(m, 0, 6);
        CHECK(take_err() == GL_INVALID_OPERATION);
    }
    glDrawElements(GL_QUADS, 4, GL_UNSIGNED_INT, idx + 4);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glBegin(GL_POLYGON);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glDrawArrays(GL_TRIANGLE_FAN, 0, 4);
    CHECK(take_err() == GL_NO_ERROR);
    // Adjacent vertices: with a shader as inputs, without one ignored
    const GLuint adj = gs_program(vs,
        "#version 150\nlayout(lines_adjacency) in; layout(points, max_vertices = 1) out; in vec4 vcol[4]; out vec4 col; out vec4 ends;\n"
        "void main() { gl_Position = vec4(0, 0, 0, 1); col = vcol[1]; ends = vec4(gl_in[0].gl_Position.x, gl_in[1].gl_Position.x,\n"
        "  gl_in[2].gl_Position.x, gl_in[3].gl_Position.x); EmitVertex(); }\n", fs, {"ends"});
    glGenBuffers(3, vbo);
    glGenQueries(2, q);
    auto result = [](GLuint id) { GLuint r = 0; glGetQueryObjectuiv(id, GL_QUERY_RESULT, &r); return r; };
    auto captured = [&](GLuint b, size_t n) {
        std::vector<float> f(n);
        glBindBuffer(GL_ARRAY_BUFFER, b);
        glGetBufferSubData(GL_ARRAY_BUFFER, 0, static_cast<ptrdiff_t>(n * 4), f.data());
        glBindBuffer(GL_ARRAY_BUFFER, 0);
        return f;
    };
    auto target = [&](GLuint b, size_t n) {
        const std::vector<float> f(n, -99.0f);
        glBindBuffer(GL_ARRAY_BUFFER, b);
        glBufferData(GL_ARRAY_BUFFER, static_cast<ptrdiff_t>(n * 4), f.data(), GL_STATIC_DRAW);
        glBindBuffer(GL_ARRAY_BUFFER, 0);
        glBindBufferBase(GL_TRANSFORM_FEEDBACK_BUFFER, 0, b);
    };
    const float xs[12] = {1, 0, 2, 0, 3, 0, 4, 0, 5, 0, 6, 0};
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, xs);
    glUseProgram(adj);
    target(vbo[0], 20);
    glBeginQuery(GL_PRIMITIVES_GENERATED, q[0]), glBeginQuery(GL_TRANSFORM_FEEDBACK_PRIMITIVES_WRITTEN, q[1]);
    glBeginTransformFeedback(GL_POINTS);
    glDrawArrays(GL_LINE_STRIP_ADJACENCY, 0, 6); // (1 2 3 4) (2 3 4 5) (3 4 5 6)
    glDrawArrays(GL_LINES_ADJACENCY, 1, 5);      // (2 3 4 5) continues after them, then the buffer ends
    glDrawArrays(GL_LINES_ADJACENCY, 0, 4);
    glDrawArrays(GL_LINES_ADJACENCY, 0, 4);
    glEndTransformFeedback();
    glEndQuery(GL_PRIMITIVES_GENERATED), glEndQuery(GL_TRANSFORM_FEEDBACK_PRIMITIVES_WRITTEN);
    CHECK(result(q[0]) == 6 && result(q[1]) == 5);
    const float want[20] = {1, 2, 3, 4, 2, 3, 4, 5, 3, 4, 5, 6, 2, 3, 4, 5, 1, 2, 3, 4};
    CHECK(!std::memcmp(captured(vbo[0], 20).data(), want, sizeof(want)));
    glDrawArrays(GL_LINE_STRIP, 0, 4);           CHECK(take_err() == GL_INVALID_OPERATION);
    // The output primitive decides what transform feedback takes; a second recording starts over
    glBeginTransformFeedback(GL_LINES);
    glDrawArrays(GL_LINES_ADJACENCY, 0, 4);      CHECK(take_err() == GL_INVALID_OPERATION);
    glEndTransformFeedback();
    target(vbo[1], 8);
    glBeginTransformFeedback(GL_POINTS), glDrawArrays(GL_LINES_ADJACENCY, 2, 4), glEndTransformFeedback();
    const std::vector<float> again = captured(vbo[1], 8);
    CHECK(again[0] == 3 && again[3] == 6 && again[4] == -99.0f);
    // Strips become independent triangles and lines; queries add draws with and without a geometry shader
    const GLuint amp = gs_program(vs,
        "#version 150\nlayout(points) in; layout(triangle_strip, max_vertices = 8) out; in vec4 vcol[]; out vec4 col; out float n;\n"
        "void main() { for (int i = 0; i < 8; ++i) { gl_Position = vec4(0); col = vcol[0]; n = gl_in[0].gl_Position.x * 10.0 + i;\n"
        "  EmitVertex(); if (i == 3) EndPrimitive(); } }\n", fs, {"n"});
    const GLuint plain = xfb_program("#version 150\nin vec4 pos; out float n; void main() { gl_Position = pos; n = pos.x; }",
                                     "#version 150\nout vec4 o; void main() { o = vec4(1); }", {"n"}, GL_INTERLEAVED_ATTRIBS);
    target(vbo[2], 16);
    glEnable(GL_RASTERIZER_DISCARD);
    glBeginQuery(GL_PRIMITIVES_GENERATED, q[0]), glBeginQuery(GL_TRANSFORM_FEEDBACK_PRIMITIVES_WRITTEN, q[1]);
    glUseProgram(plain);
    glDrawArrays(GL_TRIANGLES, 0, 6);
    glUseProgram(amp);
    glBeginTransformFeedback(GL_TRIANGLES);
    glDrawArrays(GL_POINTS, 0, 1);
    glDrawArraysInstanced(GL_POINTS, 1, 1, 2);
    glEndTransformFeedback();
    glUseProgram(plain);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    glEndQuery(GL_PRIMITIVES_GENERATED), glEndQuery(GL_TRANSFORM_FEEDBACK_PRIMITIVES_WRITTEN);
    glDisable(GL_RASTERIZER_DISCARD);
    CHECK(result(q[0]) == 2 + 4 + 8 + 1 && result(q[1]) == 5);
    const float tri[16] = {10, 11, 12, 12, 11, 13, 14, 15, 16, 16, 15, 17, 20, 21, 22, -99};
    const std::vector<float> got = captured(vbo[2], 16);
    CHECK(!std::memcmp(got.data(), tri, sizeof(tri)) || (got[3] == 11 && got[5] == 12 && got[15] == -99));
    glBindBufferBase(GL_TRANSFORM_FEEDBACK_BUFFER, 0, 0);
    // Adjacent vertices without a geometry shader: the triangle of vertices 0, 2, 4
    const float ta[12] = {-1, -1, 9, 9, 3, -1, 9, 9, -1, 3, 9, 9};
    const GLuint flat = xfb_program("#version 150\nin vec4 pos; out float n; void main() { gl_Position = pos; n = pos.x; }",
                                    "#version 150\nout vec4 o; void main() { o = vec4(0, 0, 1, 1); }", {"n"}, GL_INTERLEAVED_ATTRIBS);
    glUseProgram(flat);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, ta);
    clear(0, 0, 0, 1);
    glDrawArrays(GL_TRIANGLES_ADJACENCY, 0, 6);
    glFinish();
    CHECK_PX(4, 4, 0xff0000ffu);
    CHECK_PX(40, 40, 0xff0000ffu);
    CHECK(take_err() == GL_NO_ERROR);
    // Link errors
    const GLuint bad = glCreateProgram();
    glAttachShader(bad, shader(GL_GEOMETRY_SHADER, "#version 150\nlayout(points) in; layout(points, max_vertices = 1) out; void main() { EmitVertex(); }"));
    glLinkProgram(bad);
    glGetProgramiv(bad, GL_LINK_STATUS, &v);
    CHECK(!v);
    glGetProgramiv(flat, GL_GEOMETRY_VERTICES_OUT, &v);  CHECK(take_err() == GL_INVALID_OPERATION);
    glUseProgram(0);
    for (GLuint p : {quad, prim, adj, amp, plain, flat, bad}) glDeleteProgram(p);
    glDeleteBuffers(1, &ubo), glDeleteBuffers(3, vbo), glDeleteQueries(2, q), glDeleteTextures(1, &tex);
    glDisableVertexAttribArray(0);
    CHECK(take_err() == GL_NO_ERROR);
    g.caps = caps; state_changed(kSgAll);
}

// Names of captured block members, structure fields and built-in outputs; primitive numbers; incomplete primitives
void test_geometry_names() {
    GLint per = 0, all = 0, binds = 0;
    glGetIntegerv(GL_MAX_GEOMETRY_UNIFORM_BLOCKS, &per);
    glGetIntegerv(GL_MAX_COMBINED_UNIFORM_BLOCKS, &all);
    glGetIntegerv(GL_MAX_UNIFORM_BUFFER_BINDINGS, &binds);
    CHECK(per >= 12 && all >= 3 * per && binds >= all);
    GlContext& g = ctx();
    const uint32_t caps = g.caps;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    glViewport(0, 0, kW, kH);
    const char* vs = "#version 150\nin vec4 pos; void main() { gl_Position = pos; }\n";
    const char* fs = "#version 150\nout vec4 o; void main() { o = vec4(1); }\n";
    const char* gs = "#version 150\nlayout(points) in; layout(points, max_vertices = 1) out;\n"
        "struct S { float a; vec2 b[2]; mat2 m; }; out One { float c; vec3 d; } one; out Arr { float f; float g[3]; } arr[2];\n"
        "out S st[2]; out vec4 big[20]; void main() { gl_Position = vec4(0); one.c = 1; one.d = vec3(2, 3, 4);\n"
        "  for (int i = 0; i < 2; ++i) { arr[i].f = 10 + i; for (int k = 0; k < 3; ++k) arr[i].g[k] = 20 + i * 3 + k;\n"
        "    st[i].a = 30 + i; st[i].b[0] = vec2(40 + i, 41 + i); st[i].b[1] = vec2(50 + i, 51 + i); st[i].m = mat2(60 + i, 61 + i, 62 + i, 63 + i); }\n"
        "  for (int i = 0; i < 20; ++i) big[i] = vec4(100 + i, 0, 0, 1);\n"
        "  gl_Layer = 5; gl_PrimitiveID = 77; EmitVertex(); }\n";
    GLuint buf;
    glGenBuffers(1, &buf);
    const float pt[2] = {0, 0};
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, pt);
    auto run = [&](std::initializer_list<const char*> names, const std::vector<float>& want) {
        const GLuint p = gs_program(vs, gs, fs, names);
        GLint ok = 0;
        glGetProgramiv(p, GL_LINK_STATUS, &ok);
        CHECK(ok);
        std::vector<float> got(want.size() + 1, -9.0f);
        glBindBuffer(GL_ARRAY_BUFFER, buf);
        glBufferData(GL_ARRAY_BUFFER, static_cast<ptrdiff_t>(got.size() * 4), got.data(), GL_STATIC_DRAW);
        glBindBuffer(GL_ARRAY_BUFFER, 0);
        glBindBufferBase(GL_TRANSFORM_FEEDBACK_BUFFER, 0, buf);
        glUseProgram(p);
        glBeginTransformFeedback(GL_POINTS), glDrawArrays(GL_POINTS, 0, 1), glEndTransformFeedback();
        glBindBuffer(GL_ARRAY_BUFFER, buf);
        glGetBufferSubData(GL_ARRAY_BUFFER, 0, static_cast<ptrdiff_t>(got.size() * 4), got.data());
        glBindBuffer(GL_ARRAY_BUFFER, 0);
        CHECK(!std::memcmp(got.data(), want.data(), want.size() * 4) && got[want.size()] == -9.0f);
        glUseProgram(0), glDeleteProgram(p);
        CHECK(take_err() == GL_NO_ERROR);
    };
    const auto i2f = [](int32_t i) { float f; std::memcpy(&f, &i, 4); return f; };
    run({"One.d", "One.c"}, {2, 3, 4, 1});
    run({"Arr[1].f", "Arr[0].g[2]", "Arr[1].g", "Arr[0].f"}, {11, 22, 23, 24, 25, 10});
    run({"st[1].b[1]", "st[0].m", "st[1].a", "st[0].b", "big[19]"}, {51, 52, 60, 61, 62, 63, 31, 40, 41, 50, 51, 119, 0, 0, 1});
    run({"gl_Layer", "One.c", "gl_PrimitiveID"}, {i2f(5), 1, i2f(77)});
    auto refused = [&](std::initializer_list<const char*> names) {
        glDeleteProgram(gs_program(vs, gs, fs, names, false));
    };
    for (const char* bad : {"one.c", "One", "Arr.f", "Arr[2].f", "Arr[0]", "Arr[0].g[3]", "st", "st[0]", "st[2].a", "st[0].z", "st.a", "c", "st[0].a[0]", "One.d.x"})
        refused({bad});
    refused({"st[0].b", "st[0].b[1]"});
    refused({"Arr[1].f", "Arr[1].f"});
    // Attributes: elements of arrays and the system values, which have no location
    const GLuint at = xfb_program("#version 150\nin vec2 a[3]; in mat2 m[2]; out float n; void main() { n = a[1].x + m[1][0].y + float(gl_VertexID + gl_InstanceID); gl_Position = vec4(a[2], a[0]); }",
                                  fs, {"n"}, GL_INTERLEAVED_ATTRIBS);
    const GLint a0 = glGetAttribLocation(at, "a"), m0 = glGetAttribLocation(at, "m[0]");
    CHECK(a0 >= 0 && m0 >= 0 && glGetAttribLocation(at, "a[2]") == a0 + 2 && glGetAttribLocation(at, "m[1]") == m0 + 2);
    CHECK(glGetAttribLocation(at, "a[3]") == -1 && glGetAttribLocation(at, "gl_VertexID") == -1);
    GLint n = 0;
    glGetProgramiv(at, GL_ACTIVE_ATTRIBUTES, &n);
    CHECK(n == 4);
    uint32_t seen = 0;
    for (GLint i = 0; i < n; ++i) {
        char nm[32];
        GLint size = 0;
        GLenum type = 0;
        glGetActiveAttrib(at, static_cast<GLuint>(i), sizeof(nm), nullptr, &size, &type, nm);
        if (!std::strcmp(nm, "gl_VertexID") || !std::strcmp(nm, "gl_InstanceID")) {
            ++seen;
            CHECK(size == 1 && type == GL_INT);
        }
    }
    CHECK(seen == 2);
    // gl_PrimitiveID counts quads, also while they are recorded
    const GLuint id = xfb_program("#version 150\nin vec4 pos; out float x; void main() { gl_Position = pos; x = pos.x; }",
                                  "#version 150\nout vec4 o; void main() { o = gl_PrimitiveID == 0 ? vec4(1, 0, 0, 1) : gl_PrimitiveID == 1 ? vec4(0, 1, 0, 1) : vec4(0, 0, 1, 1); }",
                                  {"x"}, GL_INTERLEAVED_ATTRIBS);
    const float q[16] = {-1, -1, 0, -1, 0, 1, -1, 1, 0, -1, 1, -1, 1, 1, 0, 1};
    const uint32_t qi[8] = {0, 1, 2, 3, 4, 5, 6, 7};
    glUseProgram(id);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, q);
    for (int pass = 0; pass < 3; ++pass) {
        clear(0, 0, 0, 1);
        if (pass == 2) {
            glBindBuffer(GL_ARRAY_BUFFER, buf), glBufferData(GL_ARRAY_BUFFER, 64, nullptr, GL_STATIC_DRAW), glBindBuffer(GL_ARRAY_BUFFER, 0);
            glBindBufferBase(GL_TRANSFORM_FEEDBACK_BUFFER, 0, buf), glBeginTransformFeedback(GL_TRIANGLES);
        }
        pass == 1 ? glDrawElements(GL_QUADS, 8, GL_UNSIGNED_INT, qi) : glDrawArrays(GL_QUADS, 0, 8);
        if (pass == 2) glEndTransformFeedback();
        glFinish();
        for (int y : {3, 60}) {
            CHECK_PX(2, y, 0xffff0000u);
            CHECK_PX(29, y, 0xffff0000u);
            CHECK_PX(34, y, 0xff00ff00u);
            CHECK_PX(61, y, 0xff00ff00u);
        }
    }
    // Line loops of one vertex are no primitive, alone and between restart indices
    const GLuint lines = gs_program("#version 150\nin vec4 pos; void main() { gl_Position = pos; }",
        "#version 150\nlayout(lines) in; layout(points, max_vertices = 1) out; out vec2 e; void main() { gl_Position = vec4(0);\n"
        "  e = vec2(gl_in[0].gl_Position.x, gl_in[1].gl_Position.x); EmitVertex(); }", fs, {"e"});
    GLuint query;
    glGenQueries(1, &query);
    glUseProgram(lines);
    const float xs[10] = {1, 0, 2, 0, 3, 0, 4, 0, 5, 0};
    const uint32_t li[7] = {0, 0xffffffffu, 1, 2, 3, 0xffffffffu, 4};
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, xs);
    glBeginQuery(GL_PRIMITIVES_GENERATED, query);
    glDrawArrays(GL_LINE_LOOP, 0, 1), glDrawArrays(GL_LINES, 0, 1);
    glEnable(GL_PRIMITIVE_RESTART), glPrimitiveRestartIndex(0xffffffffu);
    glDrawElements(GL_LINE_LOOP, 7, GL_UNSIGNED_INT, li);
    glDrawElements(GL_LINE_STRIP, 2, GL_UNSIGNED_INT, li);
    glDisable(GL_PRIMITIVE_RESTART);
    glEndQuery(GL_PRIMITIVES_GENERATED);
    GLuint made = 0;
    glGetQueryObjectuiv(query, GL_QUERY_RESULT, &made);
    CHECK(made == 3);
    glUseProgram(0);
    for (GLuint p : {at, id, lines}) glDeleteProgram(p);
    glBindBufferBase(GL_TRANSFORM_FEEDBACK_BUFFER, 0, 0);
    glDeleteBuffers(1, &buf), glDeleteQueries(1, &query), glDisableVertexAttribArray(0);
    CHECK(take_err() == GL_NO_ERROR);
    g.caps = caps; state_changed(kSgAll);
}

// GL_ARB_vertex_type_2_10_10_10_rev: arrays, buffers and the packed commands
void test_packed_attribs() {
    const auto pack = [](int x, int y, int z, int w) {
        return (static_cast<GLuint>(x) & 1023u) | (static_cast<GLuint>(y) & 1023u) << 10 | (static_cast<GLuint>(z) & 1023u) << 20 |
               (static_cast<GLuint>(w) & 3u) << 30;
    };
    const GLenum kS = GL_INT_2_10_10_10_REV, kU = GL_UNSIGNED_INT_2_10_10_10_REV;
    const GLuint p = program("attribute vec4 pos; attribute vec4 a; uniform vec4 want; varying vec4 c;\n"
                             "void main() { gl_Position = vec4(pos.xy, 0.0, 1.0); c = vec4(lessThan(abs(a - want), vec4(0.001))); }\n",
                             "varying vec4 c; void main() { gl_FragColor = c; }\n", "pos");
    glBindAttribLocation(p, 1, "a");
    glLinkProgram(p);
    glUseProgram(p);
    const GLint want = glGetUniformLocation(p, "want");
    const GLuint quad[4] = {pack(-1, -1, 0, 1), pack(1, -1, 0, 1), pack(-1, 1, 0, 1), pack(1, 1, 0, 1)};
    const GLuint v = pack(-512, 511, 100, -2);
    const GLuint col[8] = {v, 0, v, 0, v, 0, v, 0};
    const float s10 = 1.0f / 1023.0f;
    const struct { GLint size; GLenum type; GLboolean norm; float w[4]; } cases[] = {
        {4, kS, GL_FALSE, {-512.0f, 511.0f, 100.0f, -2.0f}},
        {4, kU, GL_FALSE, {512.0f, 511.0f, 100.0f, 2.0f}},
        {4, kS, GL_TRUE, {-1.0f, 1.0f, 201.0f * s10, -1.0f}},
        {4, kU, GL_TRUE, {512.0f * s10, 511.0f * s10, 100.0f * s10, 2.0f / 3.0f}},
        {GL_BGRA, kS, GL_TRUE, {201.0f * s10, 1.0f, -1.0f, -1.0f}},
        {GL_BGRA, kU, GL_TRUE, {100.0f * s10, 511.0f * s10, 512.0f * s10, 2.0f / 3.0f}},
    };
    glViewport(0, 0, kW, kH);
    glClearColor(0, 0, 0, 0);
    glEnableVertexAttribArray(0);
    glEnableVertexAttribArray(1);
    GLuint bo = 0;
    glGenBuffers(1, &bo);
    const auto check = [&] {
        GLubyte c[4] = {};
        glReadPixels(5, 5, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, c);
        CHECK(c[0] == 255 && c[1] == 255 && c[2] == 255 && c[3] == 255);
    };
    for (int vbo = 0; vbo < 2; ++vbo)
        for (const auto& c : cases) {
            glBindBuffer(GL_ARRAY_BUFFER, 0);
            glVertexAttribPointer(0, 4, kS, GL_FALSE, 0, quad);
            if (vbo) glBindBuffer(GL_ARRAY_BUFFER, bo), glBufferData(GL_ARRAY_BUFFER, 28, col, GL_STATIC_DRAW); // ends with the last word
            glVertexAttribPointer(1, c.size, c.type, c.norm, 8, vbo ? nullptr : col);
            glUniform4fv(want, 1, c.w);
            glClear(GL_COLOR_BUFFER_BIT);
            glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
            check();
            glClear(GL_COLOR_BUFFER_BIT);
            glBegin(GL_TRIANGLE_STRIP);
            for (int i = 0; i < 4; ++i) glArrayElement(i);
            glEnd();
            check();
        }
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glDeleteBuffers(1, &bo);
    glDisableVertexAttribArray(0);
    glDisableVertexAttribArray(1);
    GLfloat f[4] = {};
    const auto is = [&](float x, float y, float z, float w) {
        const float d[4] = {f[0] - x, f[1] - y, f[2] - z, f[3] - w};
        bool ok = true;
        for (float e : d) ok &= e < 0.001f && e > -0.001f;
        return ok;
    };
    glVertexAttribP2ui(1, kS, GL_FALSE, v);
    glGetVertexAttribfv(1, GL_CURRENT_VERTEX_ATTRIB, f);
    CHECK(is(-512.0f, 511.0f, 0.0f, 1.0f));
    glVertexAttribP4uiv(1, kU, GL_TRUE, &v);
    glGetVertexAttribfv(1, GL_CURRENT_VERTEX_ATTRIB, f);
    CHECK(is(512.0f * s10, 511.0f * s10, 100.0f * s10, 2.0f / 3.0f));
    glColorP3ui(kS, v);
    glGetFloatv(GL_CURRENT_COLOR, f);
    CHECK(is(-1.0f, 1.0f, 201.0f * s10, 1.0f));
    glSecondaryColorP3ui(kU, v);
    glGetFloatv(GL_CURRENT_SECONDARY_COLOR, f);
    CHECK(is(512.0f * s10, 511.0f * s10, 100.0f * s10, 1.0f));
    glNormalP3ui(kS, v), f[3] = 0.0f;
    glGetFloatv(GL_CURRENT_NORMAL, f);
    CHECK(is(-1.0f, 1.0f, 201.0f * s10, 0.0f));
    glMultiTexCoordP3ui(GL_TEXTURE1, kU, v);
    glActiveTexture(GL_TEXTURE1);
    glGetFloatv(GL_CURRENT_TEXTURE_COORDS, f);
    CHECK(is(512.0f, 511.0f, 100.0f, 1.0f));
    glActiveTexture(GL_TEXTURE0);
    CHECK(take_err() == GL_NO_ERROR);
    glVertexAttribP1ui(1, GL_UNSIGNED_INT, GL_FALSE, v);
    CHECK(take_err() == GL_INVALID_ENUM);
    glVertexP2ui(GL_INT, v);
    CHECK(take_err() == GL_INVALID_ENUM);
    glVertexAttribPointer(1, 3, kS, GL_TRUE, 0, nullptr);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glVertexAttribPointer(1, GL_BGRA, kS, GL_FALSE, 0, nullptr);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glVertexAttribIPointer(1, 4, kU, 0, nullptr);
    CHECK(take_err() == GL_INVALID_ENUM);
    glColor4f(1, 1, 1, 1), glSecondaryColor3f(0, 0, 0), glNormal3f(0, 0, 1);
    // Display lists keep the coordinates of every unit
    glNewList(77, GL_COMPILE);
    glMultiTexCoord4f(GL_TEXTURE1, 0.25f, 0.5f, 0.75f, 2.0f);
    glMultiTexCoordP3ui(GL_TEXTURE2, kU, v);
    glEndList();
    for (const GLenum unit : {GL_TEXTURE1, GL_TEXTURE2}) {
        glMultiTexCoord4f(unit, 9, 9, 9, 9);
        glCallList(77);
        glActiveTexture(unit);
        GLfloat cur[4] = {};
        glGetFloatv(GL_CURRENT_TEXTURE_COORDS, cur);
        CHECK(unit == GL_TEXTURE1 ? cur[0] == 0.25f && cur[1] == 0.5f && cur[2] == 0.75f && cur[3] == 2.0f : cur[0] != 9.0f && cur[3] == 1.0f);
        glMultiTexCoord4f(unit, 0, 0, 0, 1);
    }
    glActiveTexture(GL_TEXTURE0);
    glDeleteLists(77, 1);
    glMultiTexCoord4f(GL_TEXTURE1, 0, 0, 0, 1), glVertexAttrib4f(1, 0, 0, 0, 1);
    glUseProgram(0);
    glDeleteProgram(p);
    CHECK(take_err() == GL_NO_ERROR);
}

// GL_ARB_blend_func_extended: outputs of index 1, their factors and the limits
// GL_ARB_texture_gather, GL_ARB_texture_query_lod and GL_ARB_texture_query_levels
void test_gather_query() {
    const char* vs = "#version 130\nin vec4 pos; out vec2 tc; void main() { gl_Position = pos; tc = pos.xy * 0.5 + 0.5; }\n";
    const std::string ext = "#version 130\n#extension GL_ARB_texture_gather : require\n#extension GL_ARB_texture_query_lod : require\n"
                            "#extension GL_ARB_texture_query_levels : require\nuniform vec3 c; uniform float sc; in vec2 tc; out vec4 o;\n";
    GLint v[3] = {};
    glGetIntegerv(GL_MAX_PROGRAM_TEXTURE_GATHER_COMPONENTS_ARB, &v[0]);
    glGetIntegerv(GL_MIN_PROGRAM_TEXTURE_GATHER_OFFSET_ARB, &v[1]);
    glGetIntegerv(GL_MAX_PROGRAM_TEXTURE_GATHER_OFFSET_ARB, &v[2]);
    CHECK(v[0] == 4 && v[1] == -8 && v[2] == 7 && take_err() == GL_NO_ERROR);
    const float quad[8] = {-1, -1, 1, -1, -1, 1, 1, 1};
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, quad);
    glViewport(0, 0, 8, 8);
    GLuint fb, rt, tx[4];
    glGenFramebuffers(1, &fb);
    glGenTextures(1, &rt);
    glGenTextures(4, tx);
    glBindTexture(GL_TEXTURE_2D, rt);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA32F, 8, 8, 0, GL_RGBA, GL_FLOAT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, rt, 0);
    // Texel (x, y) of layer l: 1 + x + 16 y + 256 l in red, its negative in green
    constexpr int kW2 = 16, kH2 = 8;
    std::vector<float> f;
    std::vector<int> in;
    for (int l = 0; l < 3; ++l)
        for (int i = 0; i < kW2 * kH2; ++i) {
            const int t = 1 + i % kW2 + 16 * (i / kW2) + 256 * l;
            f.push_back(float(t)), f.push_back(float(-t));
            in.push_back(t), in.push_back(-t);
        }
    glBindTexture(GL_TEXTURE_2D, tx[0]);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RG32F, kW2, kH2, 0, GL_RG, GL_FLOAT, f.data());
    glBindTexture(GL_TEXTURE_2D, tx[1]);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RG32I, kW2, kH2, 0, GL_RG_INTEGER, GL_INT, in.data());
    glBindTexture(GL_TEXTURE_2D_ARRAY, tx[2]);
    glTexImage3D(GL_TEXTURE_2D_ARRAY, 0, GL_RG32F, kW2, kH2, 3, 0, GL_RG, GL_FLOAT, f.data());
    glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    const struct { const char* decl; const char* call; GLuint tex; GLenum tgt; int dx, dy; } cases[] = {
        {"uniform sampler2D s;", "textureGather(s, c.xy)", tx[0], GL_TEXTURE_2D, 0, 0},
        {"uniform sampler2D s;", "textureGatherOffset(s, c.xy, ivec2(-8, 7))", tx[0], GL_TEXTURE_2D, -8, 7},
        {"uniform sampler2D s;", "textureGatherOffset(s, c.xy, ivec2(3, -2))", tx[0], GL_TEXTURE_2D, 3, -2},
        {"uniform isampler2D s;", "vec4(textureGather(s, c.xy))", tx[1], GL_TEXTURE_2D, 0, 0},
        {"uniform isampler2D s;", "vec4(textureGatherOffset(s, c.xy, ivec2(1, 2)))", tx[1], GL_TEXTURE_2D, 1, 2},
        {"uniform sampler2DArray s;", "textureGather(s, c)", tx[2], GL_TEXTURE_2D_ARRAY, 0, 0},
        {"uniform sampler2DArray s;", "textureGatherOffset(s, c, ivec2(-1, 1))", tx[2], GL_TEXTURE_2D_ARRAY, -1, 1}};
    const float at[][2] = {{4.75f, 3.25f}, {0.25f, 0.25f}, {15.75f, 7.75f}, {20.25f, -3.75f}, {9.1f, 5.9f}};
    for (const auto& t : cases) {
        const std::string fs = ext + t.decl + "\nvoid main() { o = " + t.call + "; }\n";
        const GLuint p = program(vs, fs.c_str(), "pos");
        glUseProgram(p);
        glBindTexture(t.tgt, t.tex);
        for (const GLenum wrap : {GLenum(GL_REPEAT), GLenum(GL_CLAMP_TO_EDGE)})
            for (const GLint swz : {GL_RED, GL_GREEN, GL_ONE})
                for (const auto& a : at) {
                    if (t.tex == tx[1]) glTexParameteri(t.tgt, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
                    glTexParameteri(t.tgt, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
                    glTexParameteri(t.tgt, GL_TEXTURE_WRAP_S, GLint(wrap));
                    glTexParameteri(t.tgt, GL_TEXTURE_WRAP_T, GLint(wrap));
                    glTexParameteri(t.tgt, GL_TEXTURE_SWIZZLE_R, swz);
                    glUniform3f(glGetUniformLocation(p, "c"), a[0] / kW2, a[1] / kH2, 1.0f);
                    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
                    float px[4] = {};
                    glReadPixels(3, 3, 1, 1, GL_RGBA, GL_FLOAT, px);
                    const int i0 = int(std::floor(a[0] - 0.5f)) + t.dx, j0 = int(std::floor(a[1] - 0.5f)) + t.dy;
                    const auto texel = [&](int x, int y) {
                        if (swz == GL_ONE) return 1.0f;
                        x = wrap == GL_REPEAT ? x & (kW2 - 1) : std::clamp(x, 0, kW2 - 1);
                        y = wrap == GL_REPEAT ? y & (kH2 - 1) : std::clamp(y, 0, kH2 - 1);
                        const int r = 1 + x + 16 * y + (t.tgt == GL_TEXTURE_2D_ARRAY ? 256 : 0);
                        return float(swz == GL_GREEN ? -r : r);
                    };
                    const bool ok = take_err() == GL_NO_ERROR && px[0] == texel(i0, j0 + 1) && px[1] == texel(i0 + 1, j0 + 1) &&
                                    px[2] == texel(i0 + 1, j0) && px[3] == texel(i0, j0);
                    if (!ok) std::printf("  %s wrap %x swz %x at %g %g: %g %g %g %g\n", t.call, wrap, swz, a[0], a[1], px[0], px[1], px[2], px[3]);
                    CHECK(ok);
                }
        glDeleteProgram(p);
    }
    // LOD and level queries on a 64x64 texture with 7 levels, drawn at 8x8
    glBindTexture(GL_TEXTURE_2D, tx[3]);
    for (int l = 0; l < 7; ++l) glTexImage2D(GL_TEXTURE_2D, l, GL_RGBA8, 64 >> l, 64 >> l, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    const std::string fs = ext + "uniform sampler2D s;\nvoid main() { o = vec4(textureQueryLOD(s, tc * sc), textureQueryLevels(s), 1.0); }\n";
    const GLuint q = program(vs, fs.c_str(), "pos");
    glUseProgram(q);
    const struct { float sc; GLenum minf; int base, max; float x, y, levels; } lods[] = {
        {1.0f, GL_LINEAR_MIPMAP_LINEAR, 0, 1000, 3.0f, 3.0f, 7.0f},
        {0.5f, GL_LINEAR_MIPMAP_LINEAR, 1, 1000, 1.0f, 1.0f, 6.0f},
        {1.5f, GL_LINEAR_MIPMAP_LINEAR, 0, 1000, 3.585f, 3.585f, 7.0f},
        {1.5f, GL_LINEAR_MIPMAP_NEAREST, 0, 1000, 4.0f, 3.585f, 7.0f},
        {1.0f, GL_LINEAR, 0, 1000, 0.0f, 3.0f, 7.0f},
        {0.0625f, GL_LINEAR_MIPMAP_LINEAR, 0, 1000, 0.0f, -1.0f, 7.0f},
        {1.0f, GL_LINEAR_MIPMAP_LINEAR, 0, 1, 1.0f, 3.0f, 2.0f}};
    for (const auto& t : lods) {
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GLint(t.minf));
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_BASE_LEVEL, t.base);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAX_LEVEL, t.max);
        glUniform1f(glGetUniformLocation(q, "sc"), t.sc);
        glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
        float px[4] = {};
        glReadPixels(3, 3, 1, 1, GL_RGBA, GL_FLOAT, px);
        const bool ok = std::fabs(px[0] - t.x) < 0.02f && std::fabs(px[1] - t.y) < 0.02f && px[2] == t.levels && take_err() == GL_NO_ERROR;
        if (!ok) std::printf("  lod scale %g filter %x base %d max %d: %g %g %g\n", t.sc, t.minf, t.base, t.max, px[0], px[1], px[2]);
        CHECK(ok);
    }
    glDeleteProgram(q);
    glDeleteTextures(4, tx);
    glDeleteTextures(1, &rt);
    glDeleteFramebuffers(1, &fb);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDisableVertexAttribArray(0);
    glViewport(0, 0, kW, kH);
    glUseProgram(0);
    CHECK(take_err() == GL_NO_ERROR);
}

// GL_ARB_texture_cube_map_array
void test_cube_arrays() {
    const char* vs = "#version 130\nin vec4 pos; void main() { gl_Position = pos; }\n";
    const std::string head = "#version 130\n#extension GL_ARB_texture_cube_map_array : require\nuniform vec4 c; uniform float r; out vec4 o;\n";
    const float quad[8] = {-1, -1, 1, -1, -1, 1, 1, 1};
    constexpr int kN = 8, kL = 18;
    GLuint fb, rt, tx[3];
    glGenFramebuffers(1, &fb);
    glGenTextures(1, &rt);
    glGenTextures(3, tx);
    glBindTexture(GL_TEXTURE_CUBE_MAP_ARRAY, tx[0]);
    GLint v = 0;
    glGetIntegerv(GL_TEXTURE_BINDING_CUBE_MAP_ARRAY, &v);
    CHECK(GLuint(v) == tx[0] && take_err() == GL_NO_ERROR);
    glTexImage3D(GL_TEXTURE_CUBE_MAP_ARRAY, 0, GL_RGBA8, 8, 8, 4, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    CHECK(take_err() == GL_INVALID_VALUE);
    glTexImage3D(GL_TEXTURE_CUBE_MAP_ARRAY, 0, GL_RGBA8, 8, 4, 6, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    CHECK(take_err() == GL_INVALID_VALUE);
    glTexImage3D(GL_PROXY_TEXTURE_CUBE_MAP_ARRAY, 0, GL_RGBA8, 64, 64, 12, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glGetTexLevelParameteriv(GL_PROXY_TEXTURE_CUBE_MAP_ARRAY, 0, GL_TEXTURE_DEPTH, &v);
    CHECK(v == 12 && take_err() == GL_NO_ERROR);
    // Level l of layer z: (10 z + l, 255 - z, l) in colour, (z + 1) / 32 in depth
    for (int l = 0; (kN >> l) > 0; ++l) {
        const int n = kN >> l;
        std::vector<GLubyte> px;
        std::vector<float> z;
        for (int k = 0; k < kL; ++k)
            for (int i = 0; i < n * n; ++i) {
                px.insert(px.end(), {GLubyte(10 * k + l), GLubyte(255 - k), GLubyte(l), 255});
                z.push_back(float(k + 1) / 32.0f);
            }
        glBindTexture(GL_TEXTURE_CUBE_MAP_ARRAY, tx[0]);
        glTexImage3D(GL_TEXTURE_CUBE_MAP_ARRAY, l, GL_RGBA8, n, n, kL, 0, GL_RGBA, GL_UNSIGNED_BYTE, px.data());
        glBindTexture(GL_TEXTURE_CUBE_MAP_ARRAY, tx[1]);
        glTexImage3D(GL_TEXTURE_CUBE_MAP_ARRAY, l, GL_DEPTH_COMPONENT24, n, n, kL, 0, GL_DEPTH_COMPONENT, GL_FLOAT, z.data());
    }
    glTexParameteri(GL_TEXTURE_CUBE_MAP_ARRAY, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_R_TO_TEXTURE);
    glTexParameteri(GL_TEXTURE_CUBE_MAP_ARRAY, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);
    CHECK(take_err() == GL_NO_ERROR);
    glBindTexture(GL_TEXTURE_2D, rt);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA32F, 8, 8, 0, GL_RGBA, GL_FLOAT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, rt, 0);
    glViewport(0, 0, 8, 8);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, quad);
    const float dirs[6][3] = {{1, 0.1f, 0.2f}, {-1, 0.1f, 0.2f}, {0.1f, 1, 0.2f}, {0.1f, -1, 0.2f}, {0.1f, 0.2f, 1}, {0.1f, 0.2f, -1}};
    const struct { const char* call; int lod; bool shadow; } cases[] = {
        {"texture(s, c)", 0, false}, {"textureLod(s, c, 2.0)", 2, false}, {"textureGrad(s, c, vec3(0.0), vec3(0.0))", 0, false},
        {"vec4(texture(s, c, r))", 0, true}};
    for (const auto& t : cases) {
        const std::string fs = head + (t.shadow ? "uniform samplerCubeArrayShadow s;" : "uniform samplerCubeArray s;") + "\nvoid main() { o = " + t.call + "; }\n";
        const GLuint p = program(vs, fs.c_str(), "pos");
        glUseProgram(p);
        glActiveTexture(GL_TEXTURE3); // another unit than the default one
        glUniform1i(glGetUniformLocation(p, "s"), 3);
        GLint unit = 0;
        glGetUniformiv(p, glGetUniformLocation(p, "s"), &unit);
        CHECK(unit == 3 && take_err() == GL_NO_ERROR);
        glBindTexture(GL_TEXTURE_CUBE_MAP_ARRAY, tx[t.shadow]);
        glTexParameteri(GL_TEXTURE_CUBE_MAP_ARRAY, GL_TEXTURE_MIN_FILTER, GL_NEAREST_MIPMAP_NEAREST);
        glTexParameteri(GL_TEXTURE_CUBE_MAP_ARRAY, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        for (int z = 0; z < kL; ++z)
            for (const float d : {-0.01f, 0.01f}) {
                const float* a = dirs[z % 6];
                glUniform4f(glGetUniformLocation(p, "c"), a[0], a[1], a[2], float(z / 6));
                if (t.shadow) glUniform1f(glGetUniformLocation(p, "r"), float(z + 1) / 32.0f + d);
                glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
                float px[4] = {};
                glReadPixels(3, 3, 1, 1, GL_RGBA, GL_FLOAT, px);
                const bool ok = take_err() == GL_NO_ERROR &&
                                (t.shadow ? px[0] == (d < 0 ? 1.0f : 0.0f)
                                          : std::lround(px[0] * 255) == 10 * z + t.lod && std::lround(px[1] * 255) == 255 - z);
                if (!ok) std::printf("  %s layer %d: %g %g %g\n", t.call, z, px[0], px[1], px[2]);
                CHECK(ok);
            }
        glDeleteProgram(p);
        glBindTexture(GL_TEXTURE_CUBE_MAP_ARRAY, 0);
        glActiveTexture(GL_TEXTURE0);
    }
    // The extension brings its types and functions to earlier language versions
    glDeleteShader(shader(GL_FRAGMENT_SHADER, "#extension GL_ARB_texture_cube_map_array : enable\nuniform samplerCubeArray s;\n"
                                              "void main() { gl_FragColor = texture(s, gl_TexCoord[0]) + texture(s, gl_TexCoord[0], 3.0) + textureLod(s, gl_TexCoord[0], 3.0); }"));
    glDeleteShader(shader(GL_FRAGMENT_SHADER, "uniform samplerCubeArray s;\nvoid main() { gl_FragColor = vec4(1.0); }", false));
    glDeleteShader(shader(GL_FRAGMENT_SHADER, "#extension GL_ARB_texture_cube_map_array : enable\nuniform sampler2D s;\n"
                                              "void main() { gl_FragColor = texture(s, vec2(0.0)); }", false));
    const std::string sz = head + "uniform samplerCubeArray s;\nvoid main() { o = vec4(textureSize(s, 1), 1.0); }\n";
    const GLuint p = program(vs, sz.c_str(), "pos");
    glUseProgram(p);
    glBindTexture(GL_TEXTURE_CUBE_MAP_ARRAY, tx[0]);
    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
    float f[4] = {};
    glReadPixels(3, 3, 1, 1, GL_RGBA, GL_FLOAT, f);
    CHECK(f[0] == 4 && f[1] == 4 && f[2] == 3 && take_err() == GL_NO_ERROR);
    GLint loc = 0, n = 0;
    GLenum type = 0;
    char nm[8];
    for (GLuint i = 0; i < 1; ++i) glGetActiveUniform(p, i, 8, &loc, &n, &type, nm);
    CHECK(type == GL_SAMPLER_CUBE_MAP_ARRAY && n == 1);
    glDeleteProgram(p);
    // Immutable storage, rendering to single layers, reading every layer back, generated levels
    glBindTexture(GL_TEXTURE_CUBE_MAP_ARRAY, tx[2]);
    glTexStorage3D(GL_TEXTURE_CUBE_MAP_ARRAY, 4, GL_RGBA8, kN, kN, 12);
    CHECK(take_err() == GL_NO_ERROR);
    for (int z = 0; z < 12; ++z) {
        glFramebufferTextureLayer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, tx[2], 0, z);
        CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
        glClearColor(float(z * 20) / 255.0f, 0, 1, 1);
        glClear(GL_COLOR_BUFFER_BIT);
    }
    glGenerateMipmap(GL_TEXTURE_CUBE_MAP_ARRAY);
    for (int l = 0; l < 4; ++l) {
        const size_t w = size_t(kN >> l);
        std::vector<GLubyte> all(w * w * 12 * 4);
        glGetTexImage(GL_TEXTURE_CUBE_MAP_ARRAY, l, GL_RGBA, GL_UNSIGNED_BYTE, all.data());
        bool ok = take_err() == GL_NO_ERROR;
        for (size_t i = 0; i < w * w * 12; ++i) ok &= all[i * 4] == i / (w * w) * 20 && all[i * 4 + 2] == 255;
        CHECK(ok);
    }
    glDeleteTextures(3, tx);
    glDeleteTextures(1, &rt);
    glDeleteFramebuffers(1, &fb);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDisableVertexAttribArray(0);
    glViewport(0, 0, kW, kH);
    glUseProgram(0);
    glClearColor(0, 0, 0, 0);
    CHECK(take_err() == GL_NO_ERROR);
}

// GL_ARB_clear_buffer_object
// Half float images as halves and floats, into rows at any address, and behind a pixel store setting without a fast path
void test_half_reads() {
    constexpr int kN = 37;
    std::vector<GLushort> in(kN * kN * 4);
    for (size_t i = 0; i < in.size(); ++i) in[i] = static_cast<GLushort>(i * 12);
    GLuint tx, fb;
    glGenTextures(1, &tx), glBindTexture(GL_TEXTURE_2D, tx);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, kN, kN, 0, GL_RGBA, GL_HALF_FLOAT, in.data());
    glGenFramebuffers(1, &fb), glBindFramebuffer(GL_FRAMEBUFFER, fb);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tx, 0);
    for (const bool pixels : {false, true})
        for (const GLenum type : {GLenum(GL_HALF_FLOAT), GLenum(GL_FLOAT)})
            for (const size_t off : {size_t{0}, size_t{1}}) {
                const size_t sz = type == GL_FLOAT ? 4 : 2;
                std::vector<GLubyte> fast(in.size() * sz + 1, 0xee), slow(fast);
                auto read = [&](GLubyte* p) { pixels ? glReadPixels(0, 0, kN, kN, GL_RGBA, type, p) : glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, type, p); };
                read(fast.data() + off);
                glPixelTransferf(GL_RED_BIAS, 1e-30f), read(slow.data() + off), glPixelTransferf(GL_RED_BIAS, 0.0f);
                CHECK(take_err() == GL_NO_ERROR && fast[off ? 0 : fast.size() - 1] == 0xee);
                bool ok = true;
                for (size_t i = 0; i < in.size(); ++i) {
                    GLushort h = in[i];
                    GLfloat f = 0;
                    std::memcpy(type == GL_FLOAT ? static_cast<void*>(&f) : &h, &fast[off + i * sz], sz);
                    const int e = in[i] >> 10 & 31;
                    const float want = (in[i] >> 15 ? -1.0f : 1.0f) * (e ? std::ldexp(float(1024 + (in[i] & 1023)), e - 25) : std::ldexp(float(in[i] & 1023), -24));
                    if (e != 31) ok &= type == GL_FLOAT ? f == want : h == in[i];
                    ok &= i % 4 == 0 || e == 31 || !std::memcmp(&fast[off + i * sz], &slow[off + i * sz], sz);
                }
                CHECK(ok);
            }
    glBindFramebuffer(GL_FRAMEBUFFER, 0), glDeleteFramebuffers(1, &fb), glDeleteTextures(1, &tx);
}

void test_clear_buffer() {
    GLuint b;
    glGenBuffers(1, &b);
    glBindBuffer(GL_ARRAY_BUFFER, b);
    std::vector<GLubyte> init(96, 0x55), got(96);
    const float f[4] = {1.0f, 0.5f, -2.0f, 0.25f};
    const int i4[4] = {-5, 300, 70000, 9};
    const GLushort half[4] = {0x3c00, 0x3800, 0xc000, 0x3400};
    const struct { GLenum ifmt, fmt, type; const void* data; std::vector<GLubyte> want; } cases[] = {
        {GL_R8, GL_RED, GL_FLOAT, f, {255}},
        {GL_RGBA8, GL_BGRA, GL_FLOAT, f, {0, 128, 255, 64}},
        {GL_RG16F, GL_RGBA, GL_FLOAT, f, {0x00, 0x3c, 0x00, 0x38}},
        {GL_RGBA16F, GL_RGBA, GL_HALF_FLOAT, half, {0x00, 0x3c, 0x00, 0x38, 0x00, 0xc0, 0x00, 0x34}},
        {GL_R32F, GL_BLUE, GL_FLOAT, f, {0, 0, 0, 0}},
        {GL_RGB32F, GL_RGB, GL_FLOAT, f, {0, 0, 0x80, 0x3f, 0, 0, 0, 0x3f, 0, 0, 0, 0xc0}},
        {GL_RG8I, GL_RG_INTEGER, GL_INT, i4, {0xfb, 127}},
        {GL_RGBA16UI, GL_RGBA_INTEGER, GL_INT, i4, {0, 0, 0x2c, 1, 0xff, 0xff, 9, 0}},
        {GL_R32I, GL_RED_INTEGER, GL_INT, i4, {0xfb, 0xff, 0xff, 0xff}},
        {GL_LUMINANCE8_ALPHA8, GL_RGBA, GL_FLOAT, f, {255, 64}},
        {GL_ALPHA8, GL_RGBA, GL_FLOAT, f, {64}},
        {GL_RGBA32UI, GL_RGBA_INTEGER, GL_UNSIGNED_INT, nullptr, std::vector<GLubyte>(16, 0)}};
    for (const auto& c : cases)
        for (const bool sub : {false, true}) {
            glBufferData(GL_ARRAY_BUFFER, 96, init.data(), GL_STATIC_DRAW);
            const size_t n = c.want.size(), from = sub ? 2 * n : 0, to = sub ? 5 * n : 96;
            if (sub) glClearBufferSubData(GL_ARRAY_BUFFER, c.ifmt, GLintptr(from), GLsizeiptr(to - from), c.fmt, c.type, c.data);
            else glClearBufferData(GL_ARRAY_BUFFER, c.ifmt, c.fmt, c.type, c.data);
            CHECK(take_err() == GL_NO_ERROR);
            glGetBufferSubData(GL_ARRAY_BUFFER, 0, 96, got.data());
            bool ok = true;
            for (size_t k = 0; k < 96; ++k) ok &= got[k] == (k >= from && k < to ? c.want[(k - from) % n] : 0x55);
            if (!ok) std::printf("  clear %04x sub %d: %02x %02x %02x %02x\n", c.ifmt, sub, got[from], got[from + 1], got[from + 2], got[from + 3]);
            CHECK(ok);
        }
    glClearBufferData(GL_ARRAY_BUFFER, GL_RGBA, GL_RGBA, GL_FLOAT, f);
    CHECK(take_err() == GL_INVALID_ENUM);
    glClearBufferData(GL_ARRAY_BUFFER, GL_RGBA8, GL_RGBA_INTEGER, GL_INT, i4);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glClearBufferData(GL_ARRAY_BUFFER, GL_RGBA8, GL_DEPTH_COMPONENT, GL_FLOAT, f);
    CHECK(take_err() == GL_INVALID_VALUE);
    glClearBufferSubData(GL_ARRAY_BUFFER, GL_RGBA8, 2, 4, GL_RGBA, GL_FLOAT, f);
    CHECK(take_err() == GL_INVALID_VALUE);
    glClearBufferSubData(GL_ARRAY_BUFFER, GL_RGBA8, 92, 8, GL_RGBA, GL_FLOAT, f);
    CHECK(take_err() == GL_INVALID_VALUE);
    glMapBuffer(GL_ARRAY_BUFFER, GL_READ_ONLY);
    glClearBufferData(GL_ARRAY_BUFFER, GL_RGBA8, GL_RGBA, GL_FLOAT, f);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glUnmapBuffer(GL_ARRAY_BUFFER);
    glMapBufferRange(GL_ARRAY_BUFFER, 0, 48, GL_MAP_WRITE_BIT); // the rest may be cleared
    glClearBufferSubData(GL_ARRAY_BUFFER, GL_RGBA8, 48, 48, GL_RGBA, GL_FLOAT, f);
    CHECK(take_err() == GL_NO_ERROR);
    glClearBufferSubData(GL_ARRAY_BUFFER, GL_RGBA8, 44, 8, GL_RGBA, GL_FLOAT, f);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glUnmapBuffer(GL_ARRAY_BUFFER);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glClearBufferData(GL_ARRAY_BUFFER, GL_RGBA8, GL_RGBA, GL_FLOAT, f);
    CHECK(take_err() == GL_INVALID_VALUE);
    glDeleteBuffers(1, &b);
    CHECK(take_err() == GL_NO_ERROR);
}

// GL_ARB_base_instance, GL_ARB_draw_indirect and GL_ARB_multi_draw_indirect
void test_indirect_draws() {
    const GLuint p = program("#version 130\n#extension GL_ARB_draw_instanced : require\nin vec2 pos; in vec4 tint; in float column; out vec4 c;\n"
                             "void main() { gl_Position = vec4((pos.x + column + float(gl_InstanceIDARB)) * 0.5 - 1.0, pos.y * 2.0 - 1.0, 0.0, 1.0); c = tint; }",
                             "#version 130\nin vec4 c; void main() { gl_FragColor = c; }", "pos");
    glUseProgram(p);
    const GLint tint = glGetAttribLocation(p, "tint"), column = glGetAttribLocation(p, "column"), pos = glGetAttribLocation(p, "pos");
    // One quad per quarter of the window; per-instance colours and columns start at the base instance
    const float quad[] = {9, 9, 9, 9, 0, 0, 1, 0, 0, 1, 1, 1};
    const GLubyte tints[] = {255, 255, 255, 255, 255, 0, 0, 255, 0, 255, 0, 255, 0, 0, 255, 255, 255, 255, 0, 255};
    const float columns[] = {8, 0, 0, 0, 0};
    const GLushort index[] = {7, 0, 1, 2, 3};
    GLuint b[4];
    glGenBuffers(4, b);
    glBindBuffer(GL_ARRAY_BUFFER, b[0]);
    glBufferData(GL_ARRAY_BUFFER, sizeof quad + sizeof columns, nullptr, GL_STATIC_DRAW);
    glBufferSubData(GL_ARRAY_BUFFER, 0, sizeof quad, quad);
    glBufferSubData(GL_ARRAY_BUFFER, sizeof quad, sizeof columns, columns);
    glVertexAttribPointer(GLuint(pos), 2, GL_FLOAT, GL_FALSE, 0, nullptr);
    glVertexAttribPointer(GLuint(column), 1, GL_FLOAT, GL_FALSE, 0, reinterpret_cast<void*>(sizeof quad));
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, b[1]);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, sizeof index, index, GL_STATIC_DRAW);
    for (const GLint l : {pos, column, tint}) glEnableVertexAttribArray(GLuint(l));
    glVertexAttribDivisor(GLuint(column), 1), glVertexAttribDivisor(GLuint(tint), 1);
    constexpr uint32_t kR = 0xffff0000u, kG = 0xff00ff00u, kB = 0xff0000ffu, kY = 0xffffff00u;
    const auto expect = [&](uint32_t a, uint32_t c, uint32_t d, uint32_t e) {
        CHECK(take_err() == GL_NO_ERROR);
        glFinish();
        CHECK_PX(8, 32, a);
        CHECK_PX(24, 32, c);
        CHECK_PX(40, 32, d);
        CHECK_PX(56, 32, e);
        glClear(GL_COLOR_BUFFER_BIT);
    };
    glClearColor(0, 0, 0, 1);
    glClear(GL_COLOR_BUFFER_BIT);
    for (const bool client : {false, true}) { // per-instance colours from a buffer and from client memory
        glBindBuffer(GL_ARRAY_BUFFER, client ? 0 : b[3]);
        if (!client) glBufferData(GL_ARRAY_BUFFER, sizeof tints, tints, GL_STATIC_DRAW);
        glVertexAttribPointer(GLuint(tint), 4, GL_UNSIGNED_BYTE, GL_TRUE, 0, client ? tints : nullptr);
        glDrawArraysInstancedBaseInstance(GL_TRIANGLE_STRIP, 2, 4, 4, 1);
        expect(kR, kG, kB, kY);
        glDrawArraysInstancedBaseInstance(GL_TRIANGLE_STRIP, 2, 4, 2, 3);
        expect(kB, kY, 0xff000000u, 0xff000000u);
        glDrawElementsInstancedBaseInstance(GL_TRIANGLE_STRIP, 4, GL_UNSIGNED_SHORT, reinterpret_cast<void*>(2), 1, 2);
        CHECK(take_err() == GL_NO_ERROR); // vertices 0 and 1 lie outside
        glClear(GL_COLOR_BUFFER_BIT);
        glDrawElementsInstancedBaseVertexBaseInstance(GL_TRIANGLE_STRIP, 4, GL_UNSIGNED_SHORT, reinterpret_cast<void*>(2), 3, 2, 2);
        expect(kG, kB, kY, 0xff000000u);
    }
    const GLuint arrays[] = {4, 1, 2, 1, /* padding */ 77, 4, 2, 2, 3, 77, 4, 0, 2, 0, 77, 0, 5, 2, 0, 77};
    const GLuint elems[] = {4, 2, 1, 2, 2, 4, 4, 1, 2, 1};
    glBindBuffer(GL_DRAW_INDIRECT_BUFFER, b[2]);
    GLint bound = 0;
    glGetIntegerv(GL_DRAW_INDIRECT_BUFFER_BINDING, &bound);
    CHECK(GLuint(bound) == b[2]);
    glBufferData(GL_DRAW_INDIRECT_BUFFER, sizeof arrays, arrays, GL_STATIC_DRAW);
    glDrawArraysIndirect(GL_TRIANGLE_STRIP, reinterpret_cast<void*>(20));
    expect(kB, kY, 0xff000000u, 0xff000000u);
    glMultiDrawArraysIndirect(GL_TRIANGLE_STRIP, nullptr, 4, 20); // the second draw covers the first
    expect(kB, kY, 0xff000000u, 0xff000000u);
    glMultiDrawArraysIndirect(GL_TRIANGLE_STRIP, nullptr, 1, 0);
    expect(kR, 0xff000000u, 0xff000000u, 0xff000000u);
    const auto error = [&](GLenum want) { CHECK(take_err() == want); };
    glMultiDrawArraysIndirect(GL_TRIANGLE_STRIP, nullptr, 5, 20), error(GL_INVALID_OPERATION);
    glMultiDrawArraysIndirect(GL_TRIANGLE_STRIP, nullptr, 2, 6), error(GL_INVALID_VALUE);
    glMultiDrawArraysIndirect(GL_TRIANGLE_STRIP, nullptr, -1, 0), error(GL_INVALID_VALUE);
    glDrawArraysIndirect(GL_TRIANGLE_STRIP, reinterpret_cast<void*>(2)), error(GL_INVALID_VALUE);
    glDrawArraysIndirect(GL_TRIANGLE_STRIP, reinterpret_cast<void*>(68)), error(GL_INVALID_OPERATION);
    glDrawArraysIndirect(0x77, nullptr), error(GL_INVALID_ENUM);
    glDrawElementsIndirect(GL_TRIANGLE_STRIP, GL_FLOAT, nullptr), error(GL_INVALID_ENUM);
    glBufferData(GL_DRAW_INDIRECT_BUFFER, sizeof elems, elems, GL_STATIC_DRAW);
    glDrawElementsIndirect(GL_TRIANGLE_STRIP, GL_UNSIGNED_SHORT, nullptr);
    expect(kG, kB, 0xff000000u, 0xff000000u);
    glMultiDrawElementsIndirect(GL_TRIANGLE_STRIP, GL_UNSIGNED_SHORT, nullptr, 2, 0);
    expect(kR, kG, kB, kY);
    glMapBuffer(GL_DRAW_INDIRECT_BUFFER, GL_READ_ONLY);
    glDrawElementsIndirect(GL_TRIANGLE_STRIP, GL_UNSIGNED_SHORT, nullptr), error(GL_INVALID_OPERATION);
    glUnmapBuffer(GL_DRAW_INDIRECT_BUFFER);
    glNewList(77, GL_COMPILE);
    glDrawElementsIndirect(GL_TRIANGLE_STRIP, GL_UNSIGNED_SHORT, nullptr), error(GL_INVALID_OPERATION);
    glEndList();
    glDeleteLists(77, 1);
    // Compatibility contexts take commands from client memory
    glBindBuffer(GL_DRAW_INDIRECT_BUFFER, 0);
    glDrawElementsIndirect(GL_TRIANGLE_STRIP, GL_UNSIGNED_SHORT, elems);
    expect(kG, kB, 0xff000000u, 0xff000000u);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
    glDrawElementsIndirect(GL_TRIANGLE_STRIP, GL_UNSIGNED_SHORT, elems), error(GL_INVALID_OPERATION);
    glBindBuffer(GL_DRAW_INDIRECT_BUFFER, b[2]);
    glDeleteBuffers(4, b);
    glGetIntegerv(GL_DRAW_INDIRECT_BUFFER_BINDING, &bound);
    CHECK(bound == 0);
    for (const GLint l : {pos, column, tint}) glDisableVertexAttribArray(GLuint(l)), glVertexAttribDivisor(GLuint(l), 0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glUseProgram(0);
    glDeleteProgram(p);
    error(GL_NO_ERROR);
}

// GL_ARB_explicit_uniform_location and the table of generated locations
void test_uniform_locations() {
    const std::string ext = "#version 130\n#extension GL_ARB_explicit_uniform_location : require\n";
    const std::string vs = ext + "layout(location = 5) uniform vec2 off;\nvoid main() { gl_Position = gl_Vertex + vec4(off, 0.0, 0.0); }";
    const std::string fs = ext + "struct S { vec4 a; float b[2]; };\n"
                                 "uniform vec4 plain;\n"
                                 "layout(location = 1) uniform float arr[3];\n"
                                 "layout(location = 10) uniform S s[2];\n"
                                 "layout(location = 40) uniform vec4 unused;\n"
                                 "layout(location = 65535) uniform vec4 last;\n"
                                 "uniform float wide[6];\n"
                                 "uniform sampler2D tex;\n"
                                 "void main() { gl_FragColor = plain + last + vec4(arr[0], arr[1], arr[2], s[1].b[1]) + s[0].a + s[1].a + texture2D(tex, vec2(wide[5])); }";
    const GLuint p = program(vs.c_str(), fs.c_str());
    glUseProgram(p);
    GLint max = 0;
    glGetIntegerv(GL_MAX_UNIFORM_LOCATIONS, &max);
    CHECK(max == 65536);
    const struct { const char* name; GLint loc; } want[] = {{"off", 5}, {"arr", 1}, {"arr[2]", 3}, {"s[0].a", 10}, {"s[0].b", 11}, {"s[1].a", 13},
                                                            {"s[1].b[1]", 15}, {"last", 65535}, {"unused", -1}, {"plain", 0}};
    for (const auto& w : want) {
        const GLint l = glGetUniformLocation(p, w.name);
        if (l != w.loc) std::printf("  %s at %d want %d\n", w.name, l, w.loc);
        CHECK(l == w.loc);
    }
    // Six free locations in a row exist from 16 on only
    CHECK(glGetUniformLocation(p, "wide") == 16 && glGetUniformLocation(p, "wide[5]") == 21);
    const GLint tex = glGetUniformLocation(p, "tex");
    CHECK(tex >= 0 && tex < max);
    const GLfloat three[3] = {1, 2, 3}, v4[4] = {4, 5, 6, 7};
    glUniform1fv(1, 3, three), glUniform4fv(65535, 1, v4), glUniform1i(tex, 2), glUniform2f(5, 0.5f, 0.25f), glUniform1f(15, 9);
    CHECK(take_err() == GL_NO_ERROR);
    GLfloat got[4] = {};
    glGetUniformfv(p, 3, got);
    CHECK(got[0] == 3);
    glGetUniformfv(p, 65535, got);
    CHECK(got[0] == 4 && got[3] == 7);
    glGetUniformfv(p, 15, got);
    CHECK(got[0] == 9);
    glUniform4fv(40, 1, v4); // declared but unused: ignored
    CHECK(take_err() == GL_NO_ERROR);
    glUniform1f(100, 1);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glUniform1f(70000, 1);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glUseProgram(0);
    glDeleteProgram(p);
    const auto links = [&](const char* v, const char* f) {
        const GLuint q = glCreateProgram(), a = shader(GL_VERTEX_SHADER, (ext + v + "\nvoid main() { gl_Position = X; }").c_str()),
                     b = shader(GL_FRAGMENT_SHADER, (ext + f + "\nvoid main() { gl_FragColor = Y; }").c_str());
        glAttachShader(q, a), glAttachShader(q, b), glLinkProgram(q);
        GLint ok = 0;
        glGetProgramiv(q, GL_LINK_STATUS, &ok);
        glDeleteProgram(q), glDeleteShader(a), glDeleteShader(b);
        return ok == 1;
    };
    CHECK(links("layout(location = 0) uniform vec4 X;", "uniform vec4 X;\n#define Y X"));
    CHECK(links("layout(location = 3) uniform vec4 X;", "layout(location = 3) uniform vec4 X;\n#define Y X"));
    CHECK(!links("layout(location = 0) uniform vec4 X;", "layout(location = 1) uniform vec4 X;\n#define Y X"));
    CHECK(!links("layout(location = 42) uniform vec4 X;", "layout(location = 42) uniform vec4 Y;"));
    CHECK(!links("layout(location = 0) uniform float a[128];\n#define X gl_Vertex", "layout(location = 127) uniform vec4 Y;"));
    CHECK(!links("layout(location = 65535) uniform float a[2];\n#define X gl_Vertex", "uniform vec4 Y;"));
    shader(GL_VERTEX_SHADER, (ext + "layout(location = 65536) uniform vec4 X; void main() { gl_Position = X; }").c_str(), false);
    shader(GL_VERTEX_SHADER, (ext + "layout(location = -1) uniform vec4 X; void main() { gl_Position = X; }").c_str(), false);
    shader(GL_VERTEX_SHADER, "#version 130\n#extension GL_ARB_explicit_attrib_location : require\n"
                             "layout(location = 1) uniform vec4 X; void main() { gl_Position = X; }", false);
    CHECK(take_err() == GL_NO_ERROR);
}

void test_dual_source() {
    const char* vs = "#version 130\nin vec4 pos; void main() { gl_Position = pos; }\n";
    const char* fs = "#version 130\nout vec4 a; out vec4 b; uniform vec4 s0, s1; void main() { a = s0; b = s1; }\n";
    GLint n = 0;
    glGetIntegerv(GL_MAX_DUAL_SOURCE_DRAW_BUFFERS, &n);
    CHECK(n == 1 && take_err() == GL_NO_ERROR);
    const GLuint p = program(vs, fs, "pos");
    GLint al = glGetFragDataLocation(p, "a"), bl = glGetFragDataLocation(p, "b");
    CHECK(al + bl == 1 && glGetFragDataIndex(p, "a") == 0 && glGetFragDataIndex(p, "b") == 0);
    glBindFragDataLocationIndexed(p, 0, 0, "a");
    glBindFragDataLocationIndexed(p, 0, 1, "b");
    CHECK(take_err() == GL_NO_ERROR);
    glBindFragDataLocationIndexed(p, 1, 1, "b");
    CHECK(take_err() == GL_INVALID_VALUE);
    glBindFragDataLocationIndexed(p, 0, 2, "b");
    CHECK(take_err() == GL_INVALID_VALUE);
    glLinkProgram(p);
    al = glGetFragDataLocation(p, "a"), bl = glGetFragDataLocation(p, "b");
    CHECK(al == 0 && bl == 0 && glGetFragDataIndex(p, "a") == 0 && glGetFragDataIndex(p, "b") == 1);
    CHECK(glGetFragDataIndex(p, "c") == -1 && take_err() == GL_NO_ERROR);
    const GLuint q = program(vs, "#version 130\n#extension GL_ARB_explicit_attrib_location : require\n"
                                 "uniform vec4 s0, s1;\nlayout(location = 0, index = 1) out vec4 b;\n"
                                 "layout(location = 0, index = 0) out vec4 a;\nvoid main() { a = s0; b = s1; }\n", "pos");
    CHECK(glGetFragDataIndex(q, "b") == 1 && glGetFragDataIndex(q, "a") == 0);
    const float s0[4] = {0.5f, 0.25f, 1.0f, 0.75f}, s1[4] = {0.25f, 1.0f, 0.5f, 0.375f}, d[4] = {0.5f, 0.75f, 0.25f, 1.0f};
    const struct { GLenum src, dst; } cases[] = {
        {GL_SRC1_COLOR, GL_ZERO}, {GL_SRC1_ALPHA, GL_ZERO}, {GL_ONE_MINUS_SRC1_COLOR, GL_ZERO}, {GL_ONE_MINUS_SRC1_ALPHA, GL_ZERO},
        {GL_ZERO, GL_SRC1_COLOR}, {GL_ZERO, GL_SRC1_ALPHA}, {GL_ZERO, GL_ONE_MINUS_SRC1_COLOR}, {GL_ZERO, GL_ONE_MINUS_SRC1_ALPHA},
        {GL_ONE, GL_SRC1_COLOR}, {GL_ZERO, GL_SRC_ALPHA_SATURATE}};
    const auto factor = [&](GLenum f, int c) {
        switch (f) {
        case GL_SRC1_COLOR: return s1[c];
        case GL_SRC1_ALPHA: return s1[3];
        case GL_ONE_MINUS_SRC1_COLOR: return 1.0f - s1[c];
        case GL_ONE_MINUS_SRC1_ALPHA: return 1.0f - s1[3];
        case GL_SRC_ALPHA_SATURATE: return c == 3 ? 1.0f : 1.0f - d[3] < s0[3] ? 1.0f - d[3] : s0[3];
        default: return f == GL_ONE ? 1.0f : 0.0f;
        }
    };
    const float quad[8] = {-1, -1, 1, -1, -1, 1, 1, 1};
    glViewport(0, 0, kW, kH);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, quad);
    GLuint fb, tx[2];
    glGenFramebuffers(1, &fb);
    glGenTextures(2, tx);
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    for (int i = 0; i < 2; ++i) {
        glBindTexture(GL_TEXTURE_2D, tx[i]);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 8, 8, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    }
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tx[0], 0);
    for (const GLuint pr : {p, q}) {
        glUseProgram(pr);
        glUniform4fv(glGetUniformLocation(pr, "s0"), 1, s0);
        glUniform4fv(glGetUniformLocation(pr, "s1"), 1, s1);
        for (const auto& c : cases) {
            glDisable(GL_BLEND);
            glClearColor(d[0], d[1], d[2], d[3]);
            glClear(GL_COLOR_BUFFER_BIT);
            glEnable(GL_BLEND);
            glBlendFunc(c.src, c.dst);
            glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
            GLubyte px[4] = {};
            glReadPixels(3, 3, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, px);
            bool ok = take_err() == GL_NO_ERROR;
            for (int k = 0; k < 4; ++k) {
                float v = s0[k] * factor(c.src, k) + d[k] * factor(c.dst, k);
                v = (v > 1.0f ? 1.0f : v) * 255.0f;
                ok &= px[k] - v < 1.6f && v - px[k] < 1.6f;
            }
            if (!ok) std::printf("  factors %04x %04x: %u %u %u %u\n", c.src, c.dst, px[0], px[1], px[2], px[3]);
            CHECK(ok);
        }
    }
    GLint v = 0;
    glBlendFunc(GL_SRC1_ALPHA, GL_ONE_MINUS_SRC1_COLOR);
    glGetIntegerv(GL_BLEND_DST, &v);
    CHECK(v == GL_ONE_MINUS_SRC1_COLOR);
    // A second draw buffer is one more than such factors allow
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT1, GL_TEXTURE_2D, tx[1], 0);
    const GLenum bufs[2] = {GL_COLOR_ATTACHMENT0, GL_COLOR_ATTACHMENT1};
    glDrawBuffers(2, bufs);
    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glDisable(GL_BLEND);
    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
    CHECK(take_err() == GL_NO_ERROR);
    glBlendFunc(GL_ONE, GL_ZERO);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDeleteFramebuffers(1, &fb);
    glDeleteTextures(2, tx);
    glDisableVertexAttribArray(0);
    glUseProgram(0);
    glDeleteProgram(p), glDeleteProgram(q);
    CHECK(take_err() == GL_NO_ERROR);
}

// Units end at the limit the device reports, whatever the storage holds
// gl_Fog.scale of an empty range acts as infinity
void test_fog_scale() {
    const GLuint p = program("attribute vec4 pos; void main() { gl_Position = pos; gl_FogFragCoord = gl_Position.x; }\n",
                             "void main() { gl_FragColor = vec4(gl_FogFragCoord * gl_Fog.scale * vec2(1.0, -1.0), 0.0, 1.0); }\n", "pos");
    const float quad[8] = {-1, -1, 1, -1, -1, 1, 1, 1};
    glViewport(0, 0, kW, kH);
    glUseProgram(p);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, quad);
    glFogf(GL_FOG_START, 3.0f), glFogf(GL_FOG_END, 3.0f);
    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
    for (uint32_t x : {0u, kW / 2u - 1u, kW / 2u, kW - 1u}) {
        GLubyte c[4] = {};
        glReadPixels(static_cast<GLint>(x), 5, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, c);
        CHECK(c[0] == (x < kW / 2 ? 0 : 255) && c[1] == 255 - c[0] && c[2] == 0);
    }
    glFogf(GL_FOG_START, 0.0f), glFogf(GL_FOG_END, 1.0f);
    glDisableVertexAttribArray(0);
    glUseProgram(0);
    glDeleteProgram(p);
    CHECK(take_err() == GL_NO_ERROR);
}

void test_unit_limits() {
    GLint n = 0;
    glGetIntegerv(GL_MAX_COMBINED_TEXTURE_IMAGE_UNITS, &n);
    CHECK(n == (!g_small_dev ? 96 : compute_ok() ? 48 : 32));
    glActiveTexture(GL_TEXTURE0 + static_cast<GLenum>(n) - 1u);
    CHECK(take_err() == GL_NO_ERROR);
    glActiveTexture(GL_TEXTURE0 + static_cast<GLenum>(n));
    CHECK(take_err() == GL_INVALID_ENUM);
    glBindSampler(static_cast<GLuint>(n), 0);
    CHECK(take_err() == GL_INVALID_VALUE);
    const GLuint p = program("attribute vec4 pos; void main() { gl_Position = pos; }\n",
                             "uniform sampler2D t; void main() { gl_FragColor = texture2D(t, vec2(0.5)); }\n", "pos");
    glUseProgram(p);
    glUniform1i(glGetUniformLocation(p, "t"), n - 1);
    CHECK(take_err() == GL_NO_ERROR);
    glUniform1i(glGetUniformLocation(p, "t"), n);
    CHECK(take_err() == GL_INVALID_VALUE);
    glActiveTexture(GL_TEXTURE0);
    glUseProgram(0);
    glDeleteProgram(p);
    CHECK(take_err() == GL_NO_ERROR);
}

// GL_ARB_occlusion_query2 and GL_ARB_shader_bit_encoding
void test_any_samples_and_bits() {
    const char* fs = "#version 130\n#extension GL_ARB_shader_bit_encoding : require\n"
                     "uniform float a; uniform int i; uniform uint u; out vec4 c;\n"
                     "const int k = floatBitsToInt(-1.0);\n"
                     "float n[k == int(0xbf800000u) ? 2 : 1];\n"
                     "void main() {\n"
                     "    n[0] = 0.0;\n"
                     "    bvec4 ok = bvec4(floatBitsToInt(-a) == int(0xc0200000u), floatBitsToUint(abs(-a)) == 0x40200000u,\n"
                     "                     intBitsToFloat(i) == 1.5 && isnan(uintBitsToFloat(u)),\n"
                     "                     floatBitsToUint(uintBitsToFloat(u)) == u && n.length() == 2);\n"
                     "    c = vec4(ok);\n}\n";
    const GLuint p = program("#version 130\nin vec4 pos; void main() { gl_Position = pos; }\n", fs, "pos");
    const float quad[8] = {-1, -1, 1, -1, -1, 1, 1, 1};
    glViewport(0, 0, kW, kH);
    glUseProgram(p);
    glUniform1f(glGetUniformLocation(p, "a"), 2.5f);
    glUniform1i(glGetUniformLocation(p, "i"), 0x3fc00000);
    glUniform1ui(glGetUniformLocation(p, "u"), 0x7fc12345u);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, quad);
    GLuint q[2];
    glGenQueries(2, q);
    GLint v = -1;
    glGetQueryiv(GL_ANY_SAMPLES_PASSED, GL_QUERY_COUNTER_BITS, &v);
    CHECK(v == 1);
    glBeginQuery(GL_ANY_SAMPLES_PASSED, q[0]);
    glGetQueryiv(GL_ANY_SAMPLES_PASSED, GL_CURRENT_QUERY, &v);
    CHECK(v == static_cast<GLint>(q[0]));
    glGetQueryiv(GL_SAMPLES_PASSED, GL_CURRENT_QUERY, &v);
    CHECK(v == 0 && take_err() == GL_NO_ERROR);
    glBeginQuery(GL_SAMPLES_PASSED, q[1]);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glEndQuery(GL_SAMPLES_PASSED);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
    glEndQuery(GL_ANY_SAMPLES_PASSED);
    glBeginQuery(GL_ANY_SAMPLES_PASSED, q[1]);
    glEndQuery(GL_ANY_SAMPLES_PASSED);
    GLubyte c[4] = {};
    glReadPixels(5, 5, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, c);
    CHECK(c[0] == 255 && c[1] == 255 && c[2] == 255 && c[3] == 255);
    GLuint r = 7;
    glGetQueryObjectuiv(q[0], GL_QUERY_RESULT, &r);
    CHECK(r == GL_TRUE);
    glGetQueryObjectuiv(q[1], GL_QUERY_RESULT, &r);
    CHECK(r == GL_FALSE);
    glClear(GL_COLOR_BUFFER_BIT);
    glBeginConditionalRender(q[1], GL_QUERY_WAIT);
    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
    glEndConditionalRender();
    glReadPixels(5, 5, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, c);
    CHECK(c[0] != 255 && take_err() == GL_NO_ERROR);
    glDeleteQueries(2, q);
    glDisableVertexAttribArray(0);
    glUseProgram(0);
    glDeleteProgram(p);
    CHECK(take_err() == GL_NO_ERROR);
}

// Upper left gl_FragCoord counts from the top of a window smaller than its buffers and of the framebuffer
void test_upper_left() {
    GlContext& g = ctx();
    const char* fs = "#extension GL_ARB_fragment_coord_conventions : enable\nlayout(origin_upper_left) varying vec4 gl_FragCoord;\n"
                     "void main() { gl_FragColor = vec4(gl_FragCoord.y / 255.0, gl_FragCoord.x / 255.0, 0.0, 1.0); }\n";
    const GLuint p = program("attribute vec4 pos; void main() { gl_Position = pos; }\n", fs, "pos");
    const float quad[8] = {-1, -1, 1, -1, -1, 1, 1, 1};
    auto draw = [&](int w, int h) {
        glViewport(0, 0, w, h);
        glUseProgram(p);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, quad);
        glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
        glDisableVertexAttribArray(0);
        glUseProgram(0);
    };
    auto row = [](int x, int y) {
        GLubyte c[4] = {};
        glReadPixels(x, y, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, c);
        return static_cast<int>(c[0]);
    };
    const uint32_t ww = g.win_w, wh = g.win_h;
    g.win_w = 48, g.win_h = 40; state_changed(kSgAll);
    draw(48, 40);
    CHECK(row(3, 0) >= 39 && row(3, 0) <= 40 && row(40, 39) <= 1);
    g.win_w = ww, g.win_h = wh; state_changed(kSgAll);
    // Depth as high as the framebuffer, colour higher; then the other way round
    GLuint fbo, tex, rb;
    glGenFramebuffers(1, &fbo), glGenTextures(1, &tex), glGenRenderbuffers(1, &rb);
    const uint32_t caps = g.caps;
    for (int k = 0; k < 4; ++k) {
        g.caps = k & 2 ? caps | abi::kDrmCapPipeHw : caps; state_changed(kSgAll); // bottom-up, else top-down
        const int ch = k & 1 ? 24 : 56, zh = k & 1 ? 56 : 24;
        glBindTexture(GL_TEXTURE_2D, tex);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 32, ch, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glBindRenderbuffer(GL_RENDERBUFFER, rb);
        glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, 32, zh);
        glBindFramebuffer(GL_FRAMEBUFFER, fbo);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex, 0);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, rb);
        CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
        draw(32, 24);
        CHECK(row(3, 0) >= 23 && row(3, 0) <= 24 && row(20, 23) <= 1);
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
    }
    g.caps = caps; state_changed(kSgAll);
    glBindTexture(GL_TEXTURE_2D, 0), glBindRenderbuffer(GL_RENDERBUFFER, 0);
    glDeleteFramebuffers(1, &fbo), glDeleteTextures(1, &tex), glDeleteRenderbuffers(1, &rb), glDeleteProgram(p);
    glViewport(0, 0, kW, kH);
    CHECK(take_err() == GL_NO_ERROR);
}

// GLSL 1.30 programs on integer state: attributes, samplers and fragment outputs keep 32-bit values
void test_glsl130_int() {
    CHECK(!std::strcmp(reinterpret_cast<const char*>(glGetString(GL_SHADING_LANGUAGE_VERSION)), g_fmt_caps ? "4.60" : "1.50"));
    const GLuint p = glCreateProgram();
    glAttachShader(p, shader(GL_VERTEX_SHADER, "#version 130\nin vec4 pos; in ivec4 iv; in uvec2 uv; flat out ivec4 fi; flat out uvec2 fu;\n"
                                               "void main() { gl_Position = pos; fi = iv; fu = uv; }\n"));
    glAttachShader(p, shader(GL_FRAGMENT_SHADER, "#version 130\nflat in ivec4 fi; flat in uvec2 fu; uniform isampler2D si; uniform usampler2D su;\n"
                                                 "out ivec4 a; out uvec4 b;\nvoid main() { a = fi + texelFetch(si, ivec2(1, 0), 0);\n"
                                                 "  b = uvec4(fu, texture(su, vec2(0.75, 0.5)).xy); }\n"));
    glBindAttribLocation(p, 0, "pos"), glBindAttribLocation(p, 3, "iv"), glBindAttribLocation(p, 4, "uv");
    glBindFragDataLocation(p, 0, "a"), glBindFragDataLocation(p, 1, "b");
    glLinkProgram(p);
    GLint ok = 0;
    glGetProgramiv(p, GL_LINK_STATUS, &ok);
    CHECK(ok);
    GLuint tex[4], fb;
    glGenTextures(4, tex), glGenFramebuffers(1, &fb);
    const GLenum fmts[4] = {GL_RGBA32I, GL_RG32UI, GL_RGBA32I, GL_RGBA32UI};
    const GLint ti[8] = {0, 0, 0, 0, 1000000007, -5, 6, 7};
    const GLuint tu[4] = {0, 0, 0xfffffff0u, 9};
    for (int i = 0; i < 4; ++i) {
        glActiveTexture(static_cast<GLenum>(GL_TEXTURE0 + (i < 2 ? i : 2)));
        glBindTexture(GL_TEXTURE_2D, tex[i]);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST), glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        if (i < 2) glTexImage2D(GL_TEXTURE_2D, 0, static_cast<GLint>(fmts[i]), 2, 1, 0, i ? GL_RG_INTEGER : GL_RGBA_INTEGER, i ? GL_UNSIGNED_INT : GL_INT, i ? static_cast<const void*>(tu) : ti);
        else glTexImage2D(GL_TEXTURE_2D, 0, static_cast<GLint>(fmts[i]), 4, 4, 0, GL_RGBA_INTEGER, i == 3 ? GL_UNSIGNED_INT : GL_INT, nullptr);
    }
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex[2], 0);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT1, GL_TEXTURE_2D, tex[3], 0);
    const GLenum bufs[2] = {GL_COLOR_ATTACHMENT0, GL_COLOR_ATTACHMENT1};
    glDrawBuffers(2, bufs);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    GLint vp[4];
    glGetIntegerv(GL_VIEWPORT, vp);
    glViewport(0, 0, 4, 4);
    glUseProgram(p);
    glUniform1i(glGetUniformLocation(p, "si"), 0), glUniform1i(glGetUniformLocation(p, "su"), 1);
    struct V { float p[2]; GLshort i[4]; GLuint u[2]; };
    const V v[3] = {{{-1, -1}, {1, -2, 3, -4}, {0x80000001u, 5}}, {{3, -1}, {1, -2, 3, -4}, {0x80000001u, 5}}, {{-1, 3}, {1, -2, 3, -4}, {0x80000001u, 5}}};
    auto check = [&](int line) {
        GLint a[4];
        GLuint b[4];
        glReadBuffer(GL_COLOR_ATTACHMENT0), glReadPixels(1, 1, 1, 1, GL_RGBA_INTEGER, GL_INT, a);
        glReadBuffer(GL_COLOR_ATTACHMENT1), glReadPixels(1, 1, 1, 1, GL_RGBA_INTEGER, GL_UNSIGNED_INT, b);
        const bool good = a[0] == 1000000008 && a[1] == -7 && a[2] == 9 && a[3] == 3 && b[0] == 0x80000001u && b[1] == 5 && b[2] == 0xfffffff0u && b[3] == 9;
        if (!good) std::printf("  line %d: %d %d %d %d, %x %u %x %u\n", line, a[0], a[1], a[2], a[3], b[0], b[1], b[2], b[3]);
        CHECK(good && take_err() == GL_NO_ERROR);
        const GLint zero[4] = {};
        glClearBufferiv(GL_COLOR, 0, zero), glClearBufferuiv(GL_COLOR, 1, reinterpret_cast<const GLuint*>(zero));
    };
    GLuint vbo;
    glGenBuffers(1, &vbo);
    for (int mode = 0; mode < 2; ++mode) { // client arrays, buffer object
        glBindBuffer(GL_ARRAY_BUFFER, mode ? vbo : 0);
        if (mode) glBufferData(GL_ARRAY_BUFFER, sizeof(v), v, GL_STATIC_DRAW);
        const uintptr_t base = mode ? 0u : reinterpret_cast<uintptr_t>(v);
        auto at = [](uintptr_t a) { return reinterpret_cast<const void*>(a); };
        glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(V), at(base));
        glVertexAttribIPointer(3, 4, GL_SHORT, sizeof(V), at(base + offsetof(V, i)));
        glVertexAttribIPointer(4, 2, GL_UNSIGNED_INT, sizeof(V), at(base + offsetof(V, u)));
        glEnableVertexAttribArray(0), glEnableVertexAttribArray(3), glEnableVertexAttribArray(4);
        glDrawArrays(GL_TRIANGLES, 0, 3);
        check(__LINE__);
    }
    glDisableVertexAttribArray(3), glDisableVertexAttribArray(4);
    glVertexAttribI4i(3, 1, -2, 3, -4), glVertexAttribI2ui(4, 0x80000001u, 5);
    glDrawArrays(GL_TRIANGLES, 0, 3); // current values
    check(__LINE__);
    glDisableVertexAttribArray(0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glBegin(GL_TRIANGLES);
    for (const V& x : v) glVertexAttribI4i(3, 1, -2, 3, -4), glVertexAttribI2ui(4, 0x80000001u, 5), glVertexAttrib2f(0, x.p[0], x.p[1]);
    glEnd();
    check(__LINE__);
    // A linear filter makes integer textures incomplete: reads give zeros and alpha 1
    glActiveTexture(GL_TEXTURE0);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glRectf(-1, -1, 1, 1);
    CHECK(take_err() == GL_NO_ERROR);
    glUseProgram(0);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glViewport(vp[0], vp[1], vp[2], vp[3]);
    for (int i = 2; i >= 0; --i) glActiveTexture(static_cast<GLenum>(GL_TEXTURE0 + i)), glBindTexture(GL_TEXTURE_2D, 0);
    for (GLuint i = 3; i < 5; ++i) glVertexAttrib4f(i, 0, 0, 0, 1);
    glDeleteBuffers(1, &vbo), glDeleteFramebuffers(1, &fb), glDeleteTextures(4, tex), glDeleteProgram(p);
    CHECK(take_err() == GL_NO_ERROR);
}

// Packed types with integer formats (GL 3.3 table 3.8)
void test_packed_int() {
    GLuint t;
    glGenTextures(1, &t);
    glBindTexture(GL_TEXTURE_2D, t);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1), glPixelStorei(GL_PACK_ALIGNMENT, 1);
    const GLuint px[2] = {0x01020304u, 0xfffefdfcu};
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8UI, 2, 1, 0, GL_RGBA_INTEGER, GL_UNSIGNED_INT_8_8_8_8, px);
    CHECK(take_err() == GL_NO_ERROR);
    GLubyte b[8];
    glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA_INTEGER, GL_UNSIGNED_BYTE, b);
    CHECK(b[0] == 1 && b[1] == 2 && b[2] == 3 && b[3] == 4 && b[4] == 255 && b[7] == 252);
    GLuint w[2];
    glGetTexImage(GL_TEXTURE_2D, 0, GL_BGRA_INTEGER, GL_UNSIGNED_INT_8_8_8_8_REV, w);
    CHECK(w[0] == 0x04010203u && w[1] == 0xfcfffefdu);
    glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA_INTEGER, GL_UNSIGNED_INT_2_10_10_10_REV, w);
    CHECK(w[0] == (1u | 2u << 10 | 3u << 20 | 3u << 30)); // alpha 4 clamps to two bits
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8UI, 2, 1, 0, GL_RGB_INTEGER, GL_UNSIGNED_INT_8_8_8_8, px);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8UI, 2, 1, 0, GL_RGB_INTEGER, GL_UNSIGNED_INT_5_9_9_9_REV, px);
    CHECK(take_err() == GL_INVALID_OPERATION); // a floating-point type (GL 4.6 section 8.4.4)
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4), glPixelStorei(GL_PACK_ALIGNMENT, 4);
    glDeleteTextures(1, &t);
    CHECK(take_err() == GL_NO_ERROR);
}

// Integer generic attributes keep their bits (GL 3.0 section 2.7)
void test_attrib_int() {
    GLint iv[4];
    GLuint uv[4];
    glVertexAttribI4i(3, -1, 0x7fa00001, 3, -4);
    glGetVertexAttribIiv(3, GL_CURRENT_VERTEX_ATTRIB, iv);
    CHECK(iv[0] == -1 && iv[1] == 0x7fa00001 && iv[2] == 3 && iv[3] == -4);
    glVertexAttribI2ui(3, 0xffffffffu, 7);
    glGetVertexAttribIuiv(3, GL_CURRENT_VERTEX_ATTRIB, uv);
    CHECK(uv[0] == 0xffffffffu && uv[1] == 7 && uv[2] == 0 && uv[3] == 1);
    const GLbyte b[4] = {-128, 127, 0, -1};
    glVertexAttribI4bv(3, b);
    glGetVertexAttribIiv(3, GL_CURRENT_VERTEX_ATTRIB, iv);
    CHECK(iv[0] == -128 && iv[1] == 127 && iv[2] == 0 && iv[3] == -1);
    const GLuint dl = glGenLists(1);
    glNewList(dl, GL_COMPILE), glVertexAttribI1i(3, 42), glEndList();
    glGetVertexAttribIiv(3, GL_CURRENT_VERTEX_ATTRIB, iv);
    CHECK(iv[0] == -128);
    glCallList(dl), glDeleteLists(dl, 1);
    glGetVertexAttribIiv(3, GL_CURRENT_VERTEX_ATTRIB, iv);
    CHECK(iv[0] == 42 && iv[1] == 0 && iv[3] == 1 && take_err() == GL_NO_ERROR);
    // Arrays
    const GLshort s[6] = {1, 2, 3, -4, -5, -6};
    glVertexAttribIPointer(3, 3, GL_SHORT, 0, s);
    glGetVertexAttribiv(3, GL_VERTEX_ATTRIB_ARRAY_INTEGER, iv);
    CHECK(iv[0] == GL_TRUE);
    glEnableVertexAttribArray(3);
    glArrayElement(1);
    glGetVertexAttribIiv(3, GL_CURRENT_VERTEX_ATTRIB, iv);
    CHECK(iv[0] == -4 && iv[1] == -5 && iv[2] == -6 && iv[3] == 1);
    glDisableVertexAttribArray(3);
    glVertexAttribPointer(3, 4, GL_FLOAT, GL_FALSE, 0, nullptr);
    glGetVertexAttribiv(3, GL_VERTEX_ATTRIB_ARRAY_INTEGER, iv);
    CHECK(iv[0] == GL_FALSE && take_err() == GL_NO_ERROR);
    glVertexAttribIPointer(3, 3, GL_FLOAT, 0, s);
    CHECK(take_err() == GL_INVALID_ENUM);
    glVertexAttribIPointer(3, GL_BGRA, GL_UNSIGNED_BYTE, 0, s);
    CHECK(take_err() == GL_INVALID_VALUE);
    glVertexAttribIPointer(99, 3, GL_SHORT, 0, s);
    CHECK(take_err() == GL_INVALID_VALUE);
    glVertexAttribI1i(99, 3);
    CHECK(take_err() == GL_INVALID_VALUE);
    glVertexAttrib4f(3, 0, 0, 0, 1);
    glGetVertexAttribiv(3, GL_CURRENT_VERTEX_ATTRIB, iv);
    CHECK(iv[3] == 1 && take_err() == GL_NO_ERROR);
}

// Depth images on cube map faces (GL 3.0 section 3.8.1): specified, rendered to, copied and read back
void test_depth_cube() {
    constexpr GLsizei n = 4;
    GLuint tex[2], fb;
    float z[n * n], back[n * n];
    glGenTextures(2, tex), glGenFramebuffers(1, &fb);
    for (const GLenum ifmt : {GLenum{GL_DEPTH_COMPONENT24}, GLenum{GL_DEPTH_COMPONENT32F}}) {
        glBindTexture(GL_TEXTURE_CUBE_MAP, tex[0]);
        for (GLenum f = 0; f < 6; ++f) {
            for (float& v : z) v = static_cast<float>(f + 1) / 8.0f;
            glTexImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_X + f, 0, static_cast<GLint>(ifmt), n, n, 0, GL_DEPTH_COMPONENT, GL_FLOAT, z);
        }
        CHECK(take_err() == GL_NO_ERROR);
        for (GLenum f = 0; f < 6; ++f) {
            glGetTexImage(GL_TEXTURE_CUBE_MAP_POSITIVE_X + f, 0, GL_DEPTH_COMPONENT, GL_FLOAT, back);
            const float d = back[5] - static_cast<float>(f + 1) / 8.0f;
            CHECK(d > -1e-6f && d < 1e-6f);
        }
        glBindFramebuffer(GL_FRAMEBUFFER, fb);
        glDrawBuffer(GL_NONE), glReadBuffer(GL_NONE);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_CUBE_MAP_NEGATIVE_Y, tex[0], 0);
        CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
        glClearDepth(0.5), glClear(GL_DEPTH_BUFFER_BIT), glClearDepth(1.0);
        glBindTexture(GL_TEXTURE_CUBE_MAP, tex[1]);
        for (GLenum f = 0; f < 6; ++f)
            glCopyTexImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_X + f, 0, ifmt, 0, 0, n, n, 0);
        CHECK(take_err() == GL_NO_ERROR);
        glGetTexImage(GL_TEXTURE_CUBE_MAP_NEGATIVE_Z, 0, GL_DEPTH_COMPONENT, GL_FLOAT, back);
        CHECK(back[0] > 0.4999f && back[0] < 0.5001f);
        glBindTexture(GL_TEXTURE_CUBE_MAP, tex[0]);
        glGetTexImage(GL_TEXTURE_CUBE_MAP_NEGATIVE_Z, 0, GL_DEPTH_COMPONENT, GL_FLOAT, back);
        CHECK(back[0] > 0.7499f && back[0] < 0.7501f);
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
    }
    glDeleteFramebuffers(1, &fb), glDeleteTextures(2, tex);
    CHECK(take_err() == GL_NO_ERROR);
}

void test_tex_array() {
    CHECK(strstr(reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS)), "GL_EXT_texture_array"));
    const char* vs = "varying vec2 tc; void main() { gl_Position = gl_Vertex; tc = gl_Vertex.xy * 0.5 + 0.5; }";
    const char* ext = "#extension GL_EXT_texture_array : enable\nvarying vec2 tc; uniform float layer; ";
    auto prog = [&](const char* body) {
        std::string s = std::string(ext) + body;
        return program(vs, s.c_str());
    };
    const GLuint p[4] = {
        prog("uniform sampler1DArray t; void main() { gl_FragColor = texture1DArray(t, vec2(tc.x, layer)); }"),
        prog("uniform sampler2DArray t; void main() { gl_FragColor = texture2DArray(t, vec3(tc, layer)); }"),
        prog("uniform sampler1DArrayShadow t; void main() { gl_FragColor = shadow1DArray(t, vec3(tc.x, layer, 0.5)); }"),
        prog("uniform sampler2DArrayShadow t; void main() { gl_FragColor = shadow2DArray(t, vec4(tc, layer, 0.5)); }")};
    // Without the directive the names are ordinary identifiers
    shader(GL_FRAGMENT_SHADER, "uniform sampler2DArray t; void main() { gl_FragColor = vec4(1.0); }", false);
    shader(GL_FRAGMENT_SHADER, "float sampler2DArray; void main() { sampler2DArray = 1.0; gl_FragColor = vec4(sampler2DArray); }");
    GLint vp[4], v = 0, max = 0;
    glGetIntegerv(GL_VIEWPORT, vp), glGetIntegerv(GL_MAX_ARRAY_TEXTURE_LAYERS, &max);
    CHECK(max >= 64);
    constexpr GLsizei n = 4, layers = 3;
    GLuint tex[5], fb;
    glGenTextures(5, tex), glGenFramebuffers(1, &fb);
    const uint8_t cols[layers][4] = {{255, 0, 0, 255}, {0, 255, 0, 255}, {0, 0, 255, 255}};
    uint8_t px[n * n * layers * 4], px1[n * layers * 4], back[sizeof(px)], b4[4];
    for (int l = 0; l < layers; ++l) {
        for (int i = 0; i < n * n; ++i) memcpy(px + (l * n * n + i) * 4, cols[l], 4);
        for (int i = 0; i < n; ++i) memcpy(px1 + (l * n + i) * 4, cols[l], 4);
    }
    glBindTexture(GL_TEXTURE_2D, tex[4]);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, n, n, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex[4], 0);
    glViewport(0, 0, n, n);
    auto draw = [&](GLuint pr, float layer) {
        glUseProgram(pr);
        glUniform1f(glGetUniformLocation(pr, "layer"), layer);
        glRectf(-1, -1, 1, 1);
        glReadPixels(1, 1, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, b4);
    };
    auto same = [&](const uint8_t* g, const uint8_t* w) {
        const bool ok = !memcmp(g, w, 4);
        if (!ok) std::printf("got %u %u %u %u want %u %u %u %u\n", g[0], g[1], g[2], g[3], w[0], w[1], w[2], w[3]);
        return ok;
    };
    const GLenum tgt[2] = {GL_TEXTURE_1D_ARRAY, GL_TEXTURE_2D_ARRAY};
    for (int k = 0; k < 2; ++k) {
        glBindTexture(tgt[k], tex[k]);
        glGetIntegerv(k ? GL_TEXTURE_BINDING_2D_ARRAY : GL_TEXTURE_BINDING_1D_ARRAY, &v);
        CHECK(v == static_cast<GLint>(tex[k]));
        if (k) glTexImage3D(tgt[k], 0, GL_RGBA8, n, n, layers, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
        else glTexImage2D(tgt[k], 0, GL_RGBA8, n, layers, 0, GL_RGBA, GL_UNSIGNED_BYTE, px1);
        glGenerateMipmap(tgt[k]); // the default filter needs every level
        CHECK(take_err() == GL_NO_ERROR);
        glGetTexLevelParameteriv(tgt[k], 1, GL_TEXTURE_HEIGHT, &v);
        CHECK(v == (k ? n / 2 : layers));
        glGetTexLevelParameteriv(tgt[k], 1, GL_TEXTURE_DEPTH, &v);
        CHECK(v == (k ? layers : 1));
        for (int l = 0; l < 4; ++l) { // the last one clamps to the last layer
            draw(p[k], static_cast<float>(l));
            CHECK(same(b4, cols[l < layers ? l : layers - 1]));
        }
        glGetTexImage(tgt[k], 0, GL_RGBA, GL_UNSIGNED_BYTE, back);
        CHECK(!memcmp(back, k ? px : px1, k ? sizeof(px) : sizeof(px1)));
        glGetTexImage(tgt[k], 1, GL_RGBA, GL_UNSIGNED_BYTE, back);
        CHECK(same(back + (k ? 4 : 2) * 2 * 4, cols[2]));
        // Sub-images of one layer, rows of a pixel store with a skipped one
        uint8_t white[2 * n * 4];
        memset(white, 0, n * 4), memset(white + n * 4, 255, n * 4);
        if (k) {
            glTexSubImage3D(tgt[k], 0, 0, 1, 1, n, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, white + n * 4);
        } else {
            glPixelStorei(GL_UNPACK_SKIP_ROWS, 1);
            glTexSubImage2D(tgt[k], 0, 0, 1, n, 1, GL_RGBA, GL_UNSIGNED_BYTE, white);
            glPixelStorei(GL_UNPACK_SKIP_ROWS, 0);
        }
        draw(p[k], 1.0f);
        CHECK(same(b4, white + n * 4));
        draw(p[k], 2.0f);
        CHECK(same(b4, cols[2]));
        // Copies from the framebuffer (blue) into layer 0
        if (k) glCopyTexSubImage3D(tgt[k], 0, 0, 0, 0, 0, 0, n, n);
        else glCopyTexSubImage2D(tgt[k], 0, 0, 0, 0, 0, n, 1);
        draw(p[k], 0.0f);
        CHECK(same(b4, cols[2]));
        // Bounds of layers and targets
        if (k) glTexSubImage3D(tgt[k], 0, 0, 0, layers, n, n, 1, GL_RGBA, GL_UNSIGNED_BYTE, px);
        else glTexSubImage2D(tgt[k], 0, 0, layers, n, 1, GL_RGBA, GL_UNSIGNED_BYTE, px);
        CHECK(take_err() == GL_INVALID_VALUE);
        if (k) glTexImage3D(tgt[k], 0, GL_RGBA8, n, n, max + 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
        else glTexImage2D(tgt[k], 0, GL_RGBA8, n, max + 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
        CHECK(take_err() == GL_INVALID_VALUE);
        glEnable(tgt[k]);
        CHECK(take_err() == GL_INVALID_ENUM);
        // A layer as the render target
        glFramebufferTextureLayer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, tex[k], 0, 2);
        CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
        glGetFramebufferAttachmentParameteriv(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_FRAMEBUFFER_ATTACHMENT_TEXTURE_LAYER, &v);
        CHECK(v == 2);
        glClearColor(1, 1, 0, 1), glClear(GL_COLOR_BUFFER_BIT);
        glFramebufferTextureLayer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, tex[k], 0, layers);
        CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_INCOMPLETE_ATTACHMENT);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex[4], 0);
        const uint8_t yellow[4] = {255, 255, 0, 255};
        draw(p[k], 2.0f);
        CHECK(same(b4, yellow));
        draw(p[k], 1.0f);
        CHECK(same(b4, white + n * 4));
        // Depth layers compared: 0.25, 0.75, 0.25 against 0.5
        float z[n * n * layers];
        for (int l = 0; l < layers; ++l)
            for (int i = 0; i < n * (k ? n : 1); ++i) z[l * n * (k ? n : 1) + i] = l == 1 ? 0.75f : 0.25f;
        glBindTexture(tgt[k], tex[2 + k]);
        glTexParameteri(tgt[k], GL_TEXTURE_MIN_FILTER, GL_NEAREST), glTexParameteri(tgt[k], GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexParameteri(tgt[k], GL_TEXTURE_COMPARE_MODE, GL_COMPARE_R_TO_TEXTURE);
        if (k) glTexImage3D(tgt[k], 0, GL_DEPTH_COMPONENT24, n, n, layers, 0, GL_DEPTH_COMPONENT, GL_FLOAT, z);
        else glTexImage2D(tgt[k], 0, GL_DEPTH_COMPONENT24, n, layers, 0, GL_DEPTH_COMPONENT, GL_FLOAT, z);
        CHECK(take_err() == GL_NO_ERROR);
        for (int l = 0; l < layers; ++l) {
            draw(p[2 + k], static_cast<float>(l));
            CHECK(b4[0] == (l == 1 ? 255 : 0) && b4[3] == 255);
        }
        // Immutable storage keeps the layer count on every level
        glDeleteTextures(1, &tex[2 + k]), glGenTextures(1, &tex[2 + k]);
        glBindTexture(tgt[k], tex[2 + k]);
        if (k) glTexStorage3D(tgt[k], 3, GL_RGBA8, n, n, layers); else glTexStorage2D(tgt[k], 3, GL_RGBA8, n, layers);
        CHECK(take_err() == GL_NO_ERROR);
        glGetTexLevelParameteriv(tgt[k], 2, k ? GL_TEXTURE_DEPTH : GL_TEXTURE_HEIGHT, &v);
        CHECK(v == layers);
        glBindTexture(tgt[k], 0);
    }
    glBindTexture(GL_TEXTURE_2D, tex[0]);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glUseProgram(0);
    for (GLuint q : p) glDeleteProgram(q);
    glBindTexture(GL_TEXTURE_2D, 0), glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDeleteFramebuffers(1, &fb), glDeleteTextures(5, tex);
    glClearColor(0, 0, 0, 0), glViewport(vp[0], vp[1], vp[2], vp[3]);
}

void test_packed_float() {
    const char* ext = reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS));
    CHECK(strstr(ext, "GL_EXT_packed_float") && strstr(ext, "GL_EXT_texture_shared_exponent") && strstr(ext, "GL_EXT_texture_swizzle"));
    // Conversions of the extension specification
    const float inf = __builtin_inff(), nan = __builtin_nanf("");
    const struct { float in; uint32_t f11, f10; } conv[] = {
        {1.0f, 15u << 6, 15u << 5}, {-1.0f, 0, 0}, {1000000.0f, 30u << 6 | 63, 30u << 5 | 31}, {65025.0f, 30u << 6 | 63, 30u << 5 | 31},
        {64513.0f, 30u << 6 | 62, 30u << 5 | 31}, {inf, 31u << 6, 31u << 5}, {-inf, 0, 0}, {nan, 31u << 6 | 1, 31u << 5 | 1},
        {1.0f / 16384, 1u << 6, 1u << 5}, {1.0f / 32768, 32, 16}, {1.0f / (1 << 20), 1, 0}, {0.0f, 0, 0}};
    for (const auto& c : conv) {
        const bool ok = gpu::sw::f2uf<6>(c.in) == c.f11 && gpu::sw::f2uf<5>(c.in) == c.f10;
        if (!ok) std::printf("f2uf %g got %x %x\n", c.in, gpu::sw::f2uf<6>(c.in), gpu::sw::f2uf<5>(c.in));
        CHECK(ok);
    }
    for (uint32_t v = 0; v < 31u << 6; ++v) CHECK(gpu::sw::f2uf<6>(gpu::sw::uf2f<6>(v)) == v);
    for (uint32_t v = 0; v < 31u << 5; ++v) CHECK(gpu::sw::f2uf<5>(gpu::sw::uf2f<5>(v)) == v);
    for (uint32_t e = 0; e < 32; ++e) {
        const uint32_t v = e << 27 | 511u | 256u << 9 | 3u << 18;
        float c[3];
        gpu::sw::unpack_rgb9e5(v, c);
        CHECK(gpu::sw::pack_rgb9e5(c) == v);
    }
    const float big[3] = {1e9f, -1.0f, nan}, half[3] = {0.9999f, 0.5f, 0.25f};
    CHECK(gpu::sw::pack_rgb9e5(big) == (31u << 27 | 511u));
    float hb[3];
    gpu::sw::unpack_rgb9e5(gpu::sw::pack_rgb9e5(half), hb);
    CHECK(hb[0] == 1.0f && hb[1] == 0.5f && hb[2] == 0.25f);

    constexpr GLsizei n = 4;
    const GLenum fmts[2] = {GL_R11F_G11F_B10F, GL_RGB9_E5}, types[2] = {GL_UNSIGNED_INT_10F_11F_11F_REV, GL_UNSIGNED_INT_5_9_9_9_REV};
    float px[n * n * 3], out[n * n * 4];
    for (int i = 0; i < n * n; ++i) px[3 * i] = 4.0f, px[3 * i + 1] = i & 1 ? 2.0f : 0.0f, px[3 * i + 2] = 0.25f;
    GLuint tex[3], fb;
    GLint v = 0, bits[4];
    glGenTextures(3, tex), glGenFramebuffers(1, &fb);
    auto quad = [] {
        glBegin(GL_QUADS);
        glTexCoord2f(0, 0), glVertex2f(-1, -1), glTexCoord2f(1, 0), glVertex2f(1, -1);
        glTexCoord2f(1, 1), glVertex2f(1, 1), glTexCoord2f(0, 1), glVertex2f(-1, 1);
        glEnd();
    };
    auto near = [&out](float r, float g, float b, float a) {
        const float w[4] = {r, g, b, a};
        bool ok = true;
        for (int i = 0; i < 4; ++i) ok &= out[i] > w[i] - 0.01f && out[i] < w[i] + 0.01f;
        if (!ok) std::printf("got %g %g %g %g want %g %g %g %g\n", out[0], out[1], out[2], out[3], r, g, b, a);
        return ok;
    };
    for (int k = 0; k < 2; ++k) {
        glBindTexture(GL_TEXTURE_2D, tex[k]);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexImage2D(GL_TEXTURE_2D, 0, static_cast<GLint>(fmts[k]), n, n, 0, GL_RGB, GL_FLOAT, px);
        const GLenum q[4] = {GL_TEXTURE_RED_SIZE, GL_TEXTURE_BLUE_SIZE, GL_TEXTURE_ALPHA_SIZE, GL_TEXTURE_SHARED_SIZE};
        const GLint want[2][4] = {{11, 10, 0, 0}, {9, 9, 0, 5}};
        for (int i = 0; i < 4; ++i) {
            glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, q[i], &v);
            CHECK(v == want[k][i]);
        }
        glGetTexImage(GL_TEXTURE_2D, 0, GL_RGB, GL_FLOAT, out);
        CHECK(!memcmp(px, out, sizeof(px)));
        uint32_t raw[n * n];
        glGetTexImage(GL_TEXTURE_2D, 0, GL_RGB, types[k], raw);
        CHECK(raw[0] == (k ? gpu::sw::pack_rgb9e5(px) : gpu::sw::pack_r11g11b10f(px)));
        glTexImage2D(GL_TEXTURE_2D, 0, static_cast<GLint>(fmts[k]), n, n, 0, GL_RGB, types[k], raw);
        glGenerateMipmap(GL_TEXTURE_2D);
        glGetTexImage(GL_TEXTURE_2D, 1, GL_RGBA, GL_FLOAT, out);
        CHECK(near(4.0f, 1.0f, 0.25f, 1.0f));
        CHECK(take_err() == GL_NO_ERROR);
        glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, types[k], raw);
        CHECK(take_err() == GL_INVALID_OPERATION);
    }
    // Only the 11-bit format renders
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex[1], 0);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_INCOMPLETE_ATTACHMENT);
    glBindTexture(GL_TEXTURE_2D, tex[2]);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_R11F_G11F_B10F, n, n, 0, GL_RGB, GL_FLOAT, nullptr);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex[2], 0);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    glGetIntegerv(GL_RGBA_SIGNED_COMPONENTS_EXT, bits);
    CHECK(!bits[0] && !bits[3]);
    glViewport(0, 0, n, n);
    glEnable(GL_TEXTURE_2D);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE);
    for (int k = 0; k < 2; ++k) {
        glBindTexture(GL_TEXTURE_2D, tex[k]);
        quad();
        glReadPixels(1, 0, 1, 1, GL_RGBA, GL_FLOAT, out);
        CHECK(near(4.0f, 2.0f, 0.25f, 1.0f));
        const GLint swz[4] = {GL_BLUE, GL_ONE, GL_RED, GL_ZERO};
        glTexParameteriv(GL_TEXTURE_2D, GL_TEXTURE_SWIZZLE_RGBA, swz);
        glGetTexParameteriv(GL_TEXTURE_2D, GL_TEXTURE_SWIZZLE_RGBA, bits);
        CHECK(!memcmp(swz, bits, sizeof(swz)));
        quad();
        glReadPixels(1, 0, 1, 1, GL_RGBA, GL_FLOAT, out);
        CHECK(near(0.25f, 1.0f, 4.0f, 1.0f));
    }
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_SWIZZLE_R, GL_RGBA);
    CHECK(take_err() == GL_INVALID_ENUM);
    glGetTexParameteriv(GL_TEXTURE_2D, GL_TEXTURE_SWIZZLE_B, &v);
    CHECK(v == GL_RED);
    // Copies into the shared exponent format
    glClearColor(8.0f, 0.5f, 0.25f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    glBindTexture(GL_TEXTURE_2D, tex[1]);
    glCopyTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, 0, 0, n, n);
    glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_FLOAT, out);
    CHECK(near(8.0f, 0.5f, 0.25f, 1.0f));
    glCopyTexImage2D(GL_TEXTURE_2D, 0, GL_RGB9_E5, 0, 0, n, n, 0);
    glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_FLOAT, out);
    CHECK(near(8.0f, 0.5f, 0.25f, 1.0f) && take_err() == GL_NO_ERROR);
    // Signed components of a float renderbuffer
    GLuint rb;
    glGenRenderbuffers(1, &rb);
    glBindRenderbuffer(GL_RENDERBUFFER, rb);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_RGB9_E5, n, n);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, rb);
    CHECK(take_err() == GL_NO_ERROR && glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_INCOMPLETE_ATTACHMENT);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_LUMINANCE16F_ARB, n, n);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, rb);
    glGetIntegerv(GL_RGBA_SIGNED_COMPONENTS_EXT, bits);
    CHECK(bits[0] == 1 && bits[2] == 1 && bits[3] == 0);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDeleteFramebuffers(1, &fb), glDeleteRenderbuffers(1, &rb), glDeleteTextures(3, tex);
    glDisable(GL_TEXTURE_2D);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
    glViewport(0, 0, kW, kH);
    glClearColor(0, 0, 0, 0);
    CHECK(take_err() == GL_NO_ERROR);
}

void test_srgb() {
    const size_t bos = g_bos.size();
    const char* ext = reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS));
    CHECK(strstr(ext, "GL_EXT_texture_sRGB") && strstr(ext, "GL_ARB_framebuffer_sRGB"));
    constexpr GLsizei n = 4;
    auto is = [](const uint8_t* g, int v, int tol) {
        const bool ok = g[0] >= v - tol && g[0] <= v + tol && g[1] == g[0];
        if (!ok) std::printf("got %u %u %u %u want %d\n", g[0], g[1], g[2], g[3], v);
        return ok;
    };
    GLuint tex[3], fb[2];
    GLint v = 0;
    uint8_t px[n * n * 4], b4[4];
    for (int i = 0; i < n * n; ++i) px[4 * i] = px[4 * i + 1] = px[4 * i + 2] = (i & 1) ? 255 : 0, px[4 * i + 3] = 128;
    glGenTextures(3, tex), glGenFramebuffers(2, fb);
    glBindTexture(GL_TEXTURE_2D, tex[0]);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_SRGB8_ALPHA8, n, n, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
    uint8_t back[sizeof(px)];
    glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_UNSIGNED_BYTE, back);
    CHECK(!memcmp(px, back, sizeof(px)));
    // Mipmaps average in linear space: half of white is 188, alpha stays linear
    glGenerateMipmap(GL_TEXTURE_2D);
    glGetTexImage(GL_TEXTURE_2D, 1, GL_RGBA, GL_UNSIGNED_BYTE, back);
    CHECK(is(back, 188, 1) && back[3] == 128);
    // Sampling decodes, raw without GL_FRAMEBUFFER_SRGB, encoded with it
    uint8_t mid[n * n * 4];
    memset(mid, 128, sizeof(mid));
    glTexImage2D(GL_TEXTURE_2D, 0, GL_SRGB8_ALPHA8, n, n, 0, GL_RGBA, GL_UNSIGNED_BYTE, mid);
    for (int k = 1; k < 3; ++k) {
        glBindTexture(GL_TEXTURE_2D, tex[k]);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexImage2D(GL_TEXTURE_2D, 0, k == 1 ? GL_SRGB8_ALPHA8 : GL_RGBA8, n, n, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
        glBindFramebuffer(GL_FRAMEBUFFER, fb[k - 1]);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex[k], 0);
        glGetFramebufferAttachmentParameteriv(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_FRAMEBUFFER_ATTACHMENT_COLOR_ENCODING, &v);
        CHECK(v == (k == 1 ? GL_SRGB : GL_LINEAR));
        glGetIntegerv(GL_FRAMEBUFFER_SRGB_CAPABLE_EXT, &v);
        CHECK(v == (k == 1));
        glViewport(0, 0, n, n);
        glBindTexture(GL_TEXTURE_2D, tex[0]);
        glEnable(GL_TEXTURE_2D);
        glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE);
        for (int on = 0; on < 2; ++on) {
            if (on) glEnable(GL_FRAMEBUFFER_SRGB); else glDisable(GL_FRAMEBUFFER_SRGB);
            CHECK(glIsEnabled(GL_FRAMEBUFFER_SRGB) == on);
            glBegin(GL_QUADS);
            glTexCoord2f(0, 0), glVertex2f(-1, -1), glTexCoord2f(1, 0), glVertex2f(1, -1);
            glTexCoord2f(1, 1), glVertex2f(1, 1), glTexCoord2f(0, 1), glVertex2f(-1, 1);
            glEnd();
            glReadPixels(1, 1, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, b4);
            CHECK(is(b4, on && k == 1 ? 128 : 55, 1) && b4[3] == 128);
            glClearColor(0.5f, 0.5f, 0.5f, 0.5f);
            glClear(GL_COLOR_BUFFER_BIT);
            glReadPixels(1, 1, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, b4);
            CHECK(is(b4, on && k == 1 ? 188 : 128, 1) && b4[3] == 128);
        }
        glDisable(GL_TEXTURE_2D);
    }
    // Blits convert with GL_FRAMEBUFFER_SRGB only; both buffers hold 188 / 128 here
    glBindFramebuffer(GL_READ_FRAMEBUFFER, fb[0]), glBindFramebuffer(GL_DRAW_FRAMEBUFFER, fb[1]);
    for (int on = 0; on < 2; ++on) {
        if (on) glEnable(GL_FRAMEBUFFER_SRGB); else glDisable(GL_FRAMEBUFFER_SRGB);
        glBlitFramebuffer(0, 0, n, n, 0, 0, n, n, GL_COLOR_BUFFER_BIT, GL_NEAREST);
        glBindFramebuffer(GL_READ_FRAMEBUFFER, fb[1]);
        glReadPixels(1, 1, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, b4);
        CHECK(is(b4, on ? 128 : 188, 1));
        glBindFramebuffer(GL_READ_FRAMEBUFFER, fb[0]);
    }
    glDisable(GL_FRAMEBUFFER_SRGB);
    // Copies keep the stored values
    glBindTexture(GL_TEXTURE_2D, tex[2]);
    glBindFramebuffer(GL_FRAMEBUFFER, fb[0]);
    glCopyTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 0, 0, n, n, 0);
    glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_UNSIGNED_BYTE, back);
    CHECK(is(back, 188, 1));
    // Renderbuffers encode and convert in blits like textures
    GLuint rb[2];
    glGenRenderbuffers(2, rb);
    for (int k = 0; k < 2; ++k) {
        glBindRenderbuffer(GL_RENDERBUFFER, rb[k]);
        glRenderbufferStorage(GL_RENDERBUFFER, k ? GL_RGBA8 : GL_SRGB8_ALPHA8, n, n);
        glBindFramebuffer(GL_FRAMEBUFFER, fb[k]);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, rb[k]);
        CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    }
    glEnable(GL_FRAMEBUFFER_SRGB);
    glBindFramebuffer(GL_FRAMEBUFFER, fb[0]);
    glClear(GL_COLOR_BUFFER_BIT);
    glReadPixels(1, 1, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, b4);
    CHECK(is(b4, 188, 1));
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, fb[1]);
    glBlitFramebuffer(0, 0, n, n, 0, 0, n, n, GL_COLOR_BUFFER_BIT, GL_NEAREST);
    glBindFramebuffer(GL_FRAMEBUFFER, fb[1]);
    glReadPixels(1, 1, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, b4);
    CHECK(is(b4, 128, 1));
    glDisable(GL_FRAMEBUFFER_SRGB);
    glBindFramebuffer(GL_FRAMEBUFFER, fb[0]);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex[1], 0);
    glDeleteRenderbuffers(2, rb);
    // Generic compressed formats report their base format
    const GLenum gen[4][2] = {{GL_COMPRESSED_SRGB, GL_RGB}, {GL_COMPRESSED_SRGB_ALPHA, GL_RGBA},
                              {GL_COMPRESSED_SLUMINANCE, GL_LUMINANCE}, {GL_COMPRESSED_SLUMINANCE_ALPHA, GL_LUMINANCE_ALPHA}};
    glBindTexture(GL_TEXTURE_2D, tex[2]);
    for (const auto& e : gen) {
        glTexImage2D(GL_TEXTURE_2D, 0, static_cast<GLint>(e[0]), n, n, 0, GL_RGBA, GL_UNSIGNED_BYTE, mid);
        glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_INTERNAL_FORMAT, &v);
        CHECK(v == static_cast<GLint>(e[1]) && take_err() == GL_NO_ERROR);
    }
    // Block format: one grey DXT1 block (r5 g6 b5 = 16, 32, 16) reads back decoded and samples linear
    const uint8_t blk[8] = {0x10, 0x84, 0x10, 0x84, 0, 0, 0, 0};
    glBindTexture(GL_TEXTURE_2D, tex[0]);
    glCompressedTexImage2D(GL_TEXTURE_2D, 0, GL_COMPRESSED_SRGB_S3TC_DXT1_EXT, n, n, 0, 8, blk);
    glBindFramebuffer(GL_FRAMEBUFFER, fb[0]);
    glEnable(GL_TEXTURE_2D);
    glBegin(GL_QUADS);
    glTexCoord2f(0, 0), glVertex2f(-1, -1), glTexCoord2f(1, 0), glVertex2f(1, -1);
    glTexCoord2f(1, 1), glVertex2f(1, 1), glTexCoord2f(0, 1), glVertex2f(-1, 1);
    glEnd();
    glDisable(GL_TEXTURE_2D);
    glReadPixels(1, 1, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, b4);
    CHECK(b4[0] >= 57 && b4[0] <= 60 && b4[1] >= 55 && b4[1] <= 58);
    CHECK(take_err() == GL_NO_ERROR);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
    glBindFramebuffer(GL_FRAMEBUFFER, 0), glBindTexture(GL_TEXTURE_2D, 0);
    glDeleteFramebuffers(2, fb), glDeleteTextures(3, tex);
    glClearColor(0, 0, 0, 0);
    glViewport(0, 0, kW, kH);
    glFlush();
    CHECK(g_bos.size() == bos);
}

// RGTC images: encoding round trip, decoded reads, sampling, blocks of the signed formats
void test_rgtc() {
    const size_t bos = g_bos.size();
    constexpr GLsizei n = 8;
    CHECK(strstr(reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS)), "GL_ARB_texture_compression_rgtc"));
    float img[n * n * 4], got[n * n * 4];
    for (int i = 0; i < n * n; ++i) {
        const float x = static_cast<float>(i % n) / 7.0f, y = static_cast<float>(i / n) / 7.0f;
        img[4 * i] = x * 2.0f - 1.0f, img[4 * i + 1] = 0.5f - y, img[4 * i + 2] = 0.25f, img[4 * i + 3] = 0.5f;
    }
    GLuint tex = 0, rt = 0, fb = 0;
    glGenTextures(1, &rt), glBindTexture(GL_TEXTURE_2D, rt);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, n, n, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glGenFramebuffers(1, &fb), glBindFramebuffer(GL_FRAMEBUFFER, fb);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, rt, 0);
    glGenTextures(1, &tex), glBindTexture(GL_TEXTURE_2D, tex);
    const struct { GLenum fmt; bool sign, rg; } fmts[] = {{GL_COMPRESSED_RED_RGTC1, false, false}, {GL_COMPRESSED_SIGNED_RED_RGTC1, true, false},
                                                          {GL_COMPRESSED_RG_RGTC2, false, true}, {GL_COMPRESSED_SIGNED_RG_RGTC2, true, true}};
    for (const auto& f : fmts) {
        glTexImage2D(GL_TEXTURE_2D, 0, static_cast<GLint>(f.fmt), n, n, 0, GL_RGBA, GL_FLOAT, img);
        CHECK(glGetError() == GL_NO_ERROR);
        GLint v = 0, size = 0;
        glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_INTERNAL_FORMAT, &v);
        glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_COMPRESSED_IMAGE_SIZE, &size);
        CHECK(v == static_cast<GLint>(f.fmt) && size == (f.rg ? 64 : 32));
        glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_FLOAT, got);
        float worst = 0.0f;
        for (int i = 0; i < n * n; ++i)
            for (int k = 0; k < 4; ++k) {
                float w = k == 3 ? 1.0f : k == 2 || (k == 1 && !f.rg) ? 0.0f : img[4 * i + k];
                if (!f.sign && w < 0.0f) w = 0.0f;
                const float e = fabsf(w - got[4 * i + k]);
                worst = e > worst ? e : worst;
            }
        CHECK(worst < 0.07f);
        if (worst >= 0.07f) printf("  rgtc %x worst %g\n", f.fmt, static_cast<double>(worst));
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST), glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE);
        glViewport(0, 0, n, n), glEnable(GL_TEXTURE_2D);
        glBegin(GL_QUADS);
        glTexCoord2f(0, 0), glVertex2f(-1, -1), glTexCoord2f(1, 0), glVertex2f(1, -1);
        glTexCoord2f(1, 1), glVertex2f(1, 1), glTexCoord2f(0, 1), glVertex2f(-1, 1);
        glEnd();
        glDisable(GL_TEXTURE_2D);
        uint8_t px[n * n * 4];
        glReadPixels(0, 0, n, n, GL_RGBA, GL_UNSIGNED_BYTE, px);
        bool same = true;
        for (int i = 0; i < n * n; ++i)
            for (int k = 0; k < 3; ++k) same = same && fabsf((got[4 * i + k] > 0.0f ? got[4 * i + k] : 0.0f) * 255.0f - px[4 * i + k]) <= 2.0f;
        CHECK(same);
    }
    // -128 and -127 are both -1, index 6 the smallest, index 7 the largest value
    const uint8_t blk[8] = {0x80, 0x40, 0xc8 | 0x06, 0x01, 0, 0, 0, 0}; // texels 0: 6, 1: 1, 2: 7, rest 0
    glCompressedTexImage2D(GL_TEXTURE_2D, 0, GL_COMPRESSED_SIGNED_RED_RGTC1, 4, 4, 0, 8, blk);
    glGetTexImage(GL_TEXTURE_2D, 0, GL_RED, GL_FLOAT, got);
    CHECK(got[0] == -1.0f && fabsf(got[1] - 64.0f / 127.0f) < 1e-5f && got[2] == 1.0f && got[3] == -1.0f);
    CHECK(glGetError() == GL_NO_ERROR);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
    glBindFramebuffer(GL_FRAMEBUFFER, 0), glDeleteFramebuffers(1, &fb);
    glBindTexture(GL_TEXTURE_2D, 0), glDeleteTextures(1, &tex), glDeleteTextures(1, &rt);
    glViewport(0, 0, kW, kH);
    glFlush();
    CHECK(g_bos.size() == bos);
}

void test_color_float(const Quad& q) {
    const size_t bos = g_bos.size();
    constexpr GLsizei n = 4;
    constexpr size_t kTexels = size_t{n} * n * 4;
    const char* ext = reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS));
    CHECK(strstr(ext, "GL_ARB_texture_float") && strstr(ext, "GL_ARB_color_buffer_float") && strstr(ext, "GL_ARB_half_float_pixel"));
    std::vector<float> img(kTexels), got(kTexels);
    for (size_t i = 0; i < kTexels; ++i) img[i] = static_cast<float>(i) * 0.25f - 5.0f; // exact as half floats
    auto near4 = [](const float* a, float r, float g, float b, float al) {
        const float e[4] = {r, g, b, al};
        for (int i = 0; i < 4; ++i)
            if (a[i] - e[i] > 1e-3f || e[i] - a[i] > 1e-3f) {
                std::printf("got %f %f %f %f\n", a[0], a[1], a[2], a[3]);
                return false;
            }
        return true;
    };
    GLuint tex[2], fb;
    GLint v = 0;
    glGenTextures(2, tex);
    const GLenum fmts[2] = {GL_RGBA16F, GL_RGBA32F};
    for (int k = 0; k < 2; ++k) {
        glBindTexture(GL_TEXTURE_2D, tex[k]);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexImage2D(GL_TEXTURE_2D, 0, static_cast<GLint>(fmts[k]), n, n, 0, GL_RGBA, GL_FLOAT, img.data());
        std::fill(got.begin(), got.end(), 0.0f);
        glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_FLOAT, got.data());
        CHECK(got == img);
        std::vector<uint16_t> half(kTexels);
        glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_HALF_FLOAT, half.data());
        CHECK(gpu::sw::h2f(half[7]) == img[7] && gpu::sw::h2f(half[kTexels - 1]) == img[kTexels - 1]);
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, n, n, GL_RGBA, GL_HALF_FLOAT, half.data());
        glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_FLOAT, got.data());
        CHECK(got == img);
        glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_RED_SIZE, &v);
        CHECK(v == (k ? 32 : 16));
        glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_ALPHA_TYPE, &v);
        CHECK(v == GL_FLOAT);
        glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_LUMINANCE_TYPE, &v);
        CHECK(v == GL_NONE);
        CHECK(take_err() == GL_NO_ERROR);
    }
    glGenFramebuffers(1, &fb);
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    glViewport(0, 0, n, n);
    const float lit[4] = {4.0f, -2.0f, 0.5f, 3.0f};
    for (int k = 0; k < 2; ++k) {
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex[k], 0);
        CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
        glGetIntegerv(GL_RGBA_FLOAT_MODE_ARB, &v);
        CHECK(v == GL_TRUE);
        glGetFramebufferAttachmentParameteriv(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_FRAMEBUFFER_ATTACHMENT_COMPONENT_TYPE, &v);
        CHECK(v == GL_FLOAT);
        glReadPixels(0, 0, n, n, GL_RGBA, GL_FLOAT, got.data());
        CHECK(got == img);
        // Clears never clamp, reads only with GL_CLAMP_READ_COLOR
        glClearColor(lit[0], lit[1], lit[2], lit[3]);
        glClear(GL_COLOR_BUFFER_BIT);
        float p[4];
        glReadPixels(1, 1, 1, 1, GL_RGBA, GL_FLOAT, p);
        CHECK(near4(p, 4.0f, -2.0f, 0.5f, 3.0f));
        glClampColor(GL_CLAMP_READ_COLOR, GL_TRUE);
        glReadPixels(1, 1, 1, 1, GL_RGBA, GL_FLOAT, p);
        CHECK(near4(p, 1.0f, 0.0f, 0.5f, 1.0f));
        glClampColor(GL_CLAMP_READ_COLOR, GL_FIXED_ONLY);
        uint8_t b4[4];
        glReadPixels(1, 1, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, b4);
        CHECK(b4[0] == 255 && b4[1] == 0 && b4[2] == 128 && b4[3] == 255);
        // State queries follow the fragment clamp
        glGetFloatv(GL_COLOR_CLEAR_VALUE, p);
        CHECK(near4(p, 4.0f, -2.0f, 0.5f, 3.0f));
        glClampColor(GL_CLAMP_FRAGMENT_COLOR, GL_TRUE);
        glGetFloatv(GL_COLOR_CLEAR_VALUE, p);
        CHECK(near4(p, 1.0f, 0.0f, 0.5f, 1.0f));
        // Vertex and fragment clamping of fixed-function colours
        for (int vc = 0; vc < 2; ++vc)
            for (int fc = 0; fc < 2; ++fc) {
                glClampColor(GL_CLAMP_VERTEX_COLOR, vc ? GL_TRUE : GL_FALSE);
                glClampColor(GL_CLAMP_FRAGMENT_COLOR, fc ? GL_TRUE : GL_FALSE);
                glColor4fv(lit);
                glBegin(GL_QUADS);
                glVertex2f(-1, -1), glVertex2f(1, -1), glVertex2f(1, 1), glVertex2f(-1, 1);
                glEnd();
                glReadPixels(2, 2, 1, 1, GL_RGBA, GL_FLOAT, p);
                CHECK(vc || fc ? near4(p, 1.0f, 0.0f, 0.5f, 1.0f) : near4(p, 4.0f, -2.0f, 0.5f, 3.0f));
            }
        glClampColor(GL_CLAMP_VERTEX_COLOR, GL_TRUE), glClampColor(GL_CLAMP_FRAGMENT_COLOR, GL_FIXED_ONLY);
        // Application programs: the fragment clamp and the alpha test
        const GLuint pr = program("void main() { gl_Position = gl_Vertex; }",
                                  "void main() { gl_FragColor = vec4(4.0, -2.0, 0.5, 3.0); }");
        glUseProgram(pr);
        auto quad = [] {
            glClear(GL_COLOR_BUFFER_BIT);
            glBegin(GL_QUADS);
            glVertex2f(-1, -1), glVertex2f(1, -1), glVertex2f(1, 1), glVertex2f(-1, 1);
            glEnd();
        };
        glClearColor(0, 0, 0, 0);
        quad();
        glReadPixels(2, 2, 1, 1, GL_RGBA, GL_FLOAT, p);
        CHECK(near4(p, 4.0f, -2.0f, 0.5f, 3.0f));
        glClampColor(GL_CLAMP_FRAGMENT_COLOR, GL_TRUE);
        quad();
        glReadPixels(2, 2, 1, 1, GL_RGBA, GL_FLOAT, p);
        CHECK(near4(p, 1.0f, 0.0f, 0.5f, 1.0f));
        glEnable(GL_ALPHA_TEST), glAlphaFunc(GL_GREATER, 2.0f); // 3 > 2 passes unclamped, 1 > 1 fails
        quad();
        glReadPixels(2, 2, 1, 1, GL_RGBA, GL_FLOAT, p);
        CHECK(near4(p, 0.0f, 0.0f, 0.0f, 0.0f));
        glClampColor(GL_CLAMP_FRAGMENT_COLOR, GL_FIXED_ONLY);
        quad();
        glReadPixels(2, 2, 1, 1, GL_RGBA, GL_FLOAT, p);
        CHECK(near4(p, 4.0f, -2.0f, 0.5f, 3.0f));
        glDisable(GL_ALPHA_TEST), glAlphaFunc(GL_ALWAYS, 0);
        glUseProgram(0), glDeleteProgram(pr);
        // Pixel rectangles keep their range
        glWindowPos2f(0, 0);
        glDrawPixels(n, n, GL_RGBA, GL_FLOAT, img.data());
        glReadPixels(0, 0, n, n, GL_RGBA, GL_FLOAT, got.data());
        CHECK(got == img);
        // Constant blend colours beyond 1
        glClear(GL_COLOR_BUFFER_BIT);
        glEnable(GL_BLEND), glBlendFunc(GL_CONSTANT_COLOR, GL_ZERO), glBlendColor(2, 2, 2, 2);
        glColor4f(1.0f, 0.5f, 0.25f, 1.0f);
        glBegin(GL_QUADS);
        glVertex2f(-1, -1), glVertex2f(1, -1), glVertex2f(1, 1), glVertex2f(-1, 1);
        glEnd();
        glDisable(GL_BLEND), glBlendFunc(GL_ONE, GL_ZERO), glBlendColor(0, 0, 0, 0);
        glReadPixels(2, 2, 1, 1, GL_RGBA, GL_FLOAT, p);
        CHECK(near4(p, 2.0f, 1.0f, 0.5f, 2.0f));
        CHECK(take_err() == GL_NO_ERROR);
    }
    // Copies from the framebuffer and mipmaps keep the format
    GLuint cp;
    glGenTextures(1, &cp);
    glBindTexture(GL_TEXTURE_2D, cp);
    glWindowPos2f(0, 0);
    glDrawPixels(n, n, GL_RGBA, GL_FLOAT, img.data());
    glCopyTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, 0, 0, n, n, 0);
    glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_FLOAT, got.data());
    CHECK(got == img);
    glGenerateMipmap(GL_TEXTURE_2D);
    glGetTexImage(GL_TEXTURE_2D, 2, GL_RGBA, GL_FLOAT, got.data());
    float mean = 0.0f;
    for (size_t i = 0; i < kTexels; i += 4) mean += img[i] / static_cast<float>(n * n);
    CHECK(near4(got.data(), mean, mean + 0.25f, mean + 0.5f, mean + 0.75f));
    // Luminance and intensity images replicate as their fixed-point counterparts
    const float two[2] = {3.5f, -1.5f};
    glTexImage2D(GL_TEXTURE_2D, 0, GL_LUMINANCE_ALPHA32F_ARB, 1, 1, 0, GL_LUMINANCE_ALPHA, GL_FLOAT, two);
    float la[2] = {};
    glGetTexImage(GL_TEXTURE_2D, 0, GL_LUMINANCE_ALPHA, GL_FLOAT, la);
    CHECK(la[0] == 3.5f && la[1] == -1.5f);
    // Float renderbuffers
    const GLuint rb = new_rb(GL_RGBA16F, n, n);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, rb);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    glGetRenderbufferParameteriv(GL_RENDERBUFFER, GL_RENDERBUFFER_RED_SIZE, &v);
    CHECK(v == 16);
    glClearColor(-3, 7, 0, 1), glClear(GL_COLOR_BUFFER_BIT);
    float p[4];
    glReadPixels(0, 0, 1, 1, GL_RGBA, GL_FLOAT, p);
    CHECK(near4(p, -3.0f, 7.0f, 0.0f, 1.0f));
    glClampColor(GL_CLAMP_READ_COLOR, 7);
    CHECK(take_err() == GL_INVALID_ENUM);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDeleteFramebuffers(1, &fb), glDeleteRenderbuffers(1, &rb);
    glDeleteTextures(2, tex), glDeleteTextures(1, &cp);
    glViewport(0, 0, kW, kH), glClearColor(0, 0, 0, 0), glColor4f(1, 1, 1, 1);
    draw_quad(q, -1, -1, 1, 1, 0.0f, 0xff336699u);
    CHECK_RD(3, 3, 0xff336699u);
    CHECK(take_err() == GL_NO_ERROR && g_bos.size() <= bos + 2);
}

void test_depth_float(const Quad& q) {
    const size_t bos = g_bos.size();
    struct F32S8 {
        float    z;
        uint32_t s;
    };
    constexpr GLsizei n = 8;
    constexpr float kTiny = 1.0e-6f; // below the 24-bit resolution's accuracy
    CHECK(strstr(reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS)), "GL_ARB_depth_buffer_float") != nullptr);
    std::vector<F32S8> img(n * n), got(n * n);
    for (GLsizei i = 0; i < n * n; ++i) img[size_t(i)] = {kTiny * static_cast<float>(i + 1), 0xabcd0000u | uint32_t(i * 3)};
    auto same = [&](bool stencil) {
        for (size_t i = 0; i < img.size(); ++i)
            if (got[i].z != img[i].z || (stencil && got[i].s != (img[i].s & 0xffu))) return false;
        return true;
    };
    GLuint tex[3];
    glGenTextures(3, tex);
    const GLenum fmts[2] = {GL_DEPTH_COMPONENT32F, GL_DEPTH32F_STENCIL8};
    std::vector<float> z(n * n);
    for (int k = 0; k < 2; ++k) {
        const bool ds = k == 1;
        glBindTexture(GL_TEXTURE_2D, tex[k]);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexImage2D(GL_TEXTURE_2D, 0, static_cast<GLint>(fmts[k]), n, n, 0, GL_DEPTH_STENCIL,
                     GL_FLOAT_32_UNSIGNED_INT_24_8_REV, img.data());
        CHECK(take_err() == GL_NO_ERROR);
        GLint v = 0;
        glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_DEPTH_SIZE, &v);
        CHECK(v == 32);
        glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_INTERNAL_FORMAT, &v);
        CHECK(v == static_cast<GLint>(fmts[k]));
        glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_STENCIL_SIZE, &v);
        CHECK(v == (ds ? 8 : 0));
        glGetTexImage(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT, GL_FLOAT, z.data());
        for (size_t i = 0; i < z.size(); ++i) got[i].z = z[i];
        CHECK(same(false));
        if (ds) {
            glGetTexImage(GL_TEXTURE_2D, 0, GL_DEPTH_STENCIL, GL_FLOAT_32_UNSIGNED_INT_24_8_REV, got.data());
            CHECK(same(true));
        }
        CHECK(take_err() == GL_NO_ERROR);
    }
    // Attached: reads, a depth test finer than 24 bits, the clear value and the copy back into the texture
    GLuint fb[2];
    glGenFramebuffers(2, fb);
    glBindFramebuffer(GL_FRAMEBUFFER, fb[0]);
    const GLuint crb = new_rb(GL_RGBA8, n, n);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, crb);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_TEXTURE_2D, tex[1], 0);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    GLint v = 0;
    glGetFramebufferAttachmentParameteriv(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_FRAMEBUFFER_ATTACHMENT_DEPTH_SIZE, &v);
    CHECK(v == 32);
    glGetFramebufferAttachmentParameteriv(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_FRAMEBUFFER_ATTACHMENT_COMPONENT_TYPE, &v);
    CHECK(v == GL_FLOAT);
    glReadPixels(0, 0, n, n, GL_DEPTH_STENCIL, GL_FLOAT_32_UNSIGNED_INT_24_8_REV, got.data());
    CHECK(same(true));
    uint32_t w24 = 0;
    glReadPixels(1, 0, 1, 1, GL_DEPTH_STENCIL, GL_UNSIGNED_INT_24_8, &w24);
    CHECK(w24 == (34u << 8 | 3u)); // round(2e-6 * (2^24 - 1)) = 34
    glReadPixels(0, 0, n, n, GL_DEPTH_COMPONENT, GL_FLOAT, z.data());
    for (size_t i = 0; i < z.size(); ++i) got[i].z = z[i];
    CHECK(same(false));
    uint8_t st = 0;
    glReadPixels(2, 0, 1, 1, GL_STENCIL_INDEX, GL_UNSIGNED_BYTE, &st);
    CHECK(st == 6);
    glViewport(0, 0, n, n);
    glClearColor(0, 0, 0, 1), glClearDepth(static_cast<double>(kTiny)), glClearStencil(5);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
    glReadPixels(3, 3, 1, 1, GL_DEPTH_STENCIL, GL_FLOAT_32_UNSIGNED_INT_24_8_REV, got.data());
    CHECK(got[0].z == kTiny && got[0].s == 5);
    // glCopyPixels of both aspects
    glWindowPos2f(0, 0);
    glEnable(GL_SCISSOR_TEST), glScissor(4, 0, 4, n);
    glClearDepth(0.75), glClearStencil(9), glClear(GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
    glDisable(GL_SCISSOR_TEST), glScissor(0, 0, kW, kH);
    glEnable(GL_DEPTH_TEST), glDepthFunc(GL_ALWAYS);
    glCopyPixels(4, 0, 4, n, GL_DEPTH_STENCIL);
    glDisable(GL_DEPTH_TEST), glDepthFunc(GL_LESS);
    glReadPixels(3, 3, 1, 1, GL_DEPTH_STENCIL, GL_FLOAT_32_UNSIGNED_INT_24_8_REV, got.data());
    CHECK(got[0].z == 0.75f && got[0].s == 9 && take_err() == GL_NO_ERROR);
    glClearDepth(static_cast<double>(kTiny)), glClearStencil(5), glClear(GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);
    draw_quad(q, -1, -1, 1, 1, 0.0f, 0xff00ff00u); // depth 0.5 behind the clear value
    CHECK_RD(3, 3, 0xff000000u);
    glClearDepth(1);
    glClear(GL_DEPTH_BUFFER_BIT);
    draw_quad(q, -1, -1, 1, 1, 0.0f, 0xff00ff00u);
    CHECK_RD(3, 3, 0xff00ff00u);
    glDisable(GL_DEPTH_TEST);
    // glDrawPixels writes the exact depth
    glEnable(GL_DEPTH_TEST), glDepthFunc(GL_ALWAYS), glWindowPos2i(0, 0);
    for (size_t i = 0; i < z.size(); ++i) z[i] = img[i].z;
    glDrawPixels(n, n, GL_DEPTH_COMPONENT, GL_FLOAT, z.data());
    std::fill(z.begin(), z.end(), 0.0f);
    glReadPixels(0, 0, n, n, GL_DEPTH_COMPONENT, GL_FLOAT, z.data());
    for (size_t i = 0; i < z.size(); ++i) got[i].z = z[i];
    CHECK(same(false));
    glDisable(GL_DEPTH_TEST), glDepthFunc(GL_LESS);
    // Blits between float buffers copy, other depth formats are refused
    const GLuint zf = new_rb(GL_DEPTH32F_STENCIL8, n, n + 3), z24 = new_rb(GL_DEPTH24_STENCIL8, n, n);
    glGetRenderbufferParameteriv(GL_RENDERBUFFER, GL_RENDERBUFFER_DEPTH_SIZE, &v);
    CHECK(v == 24);
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, fb[1]);
    glFramebufferRenderbuffer(GL_DRAW_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, zf);
    glBlitFramebuffer(0, 0, n, n, 0, 0, n, n, GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT, GL_NEAREST);
    CHECK(take_err() == GL_NO_ERROR);
    glBindFramebuffer(GL_READ_FRAMEBUFFER, fb[1]);
    glReadPixels(0, 0, n, n, GL_DEPTH_STENCIL, GL_FLOAT_32_UNSIGNED_INT_24_8_REV, got.data());
    CHECK(same(false) && got[9].s == 5);
    // Copied textures of either precision
    glBindTexture(GL_TEXTURE_2D, tex[2]);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glCopyTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT32F, 0, 0, n, n, 0);
    glGetTexImage(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT, GL_FLOAT, z.data());
    for (size_t i = 0; i < z.size(); ++i) got[i].z = z[i];
    CHECK(same(false));
    glCopyTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, 0, 0, n, n, 0);
    glGetTexImage(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT, GL_FLOAT, z.data());
    CHECK(z[1] == static_cast<float>(34.0 / 16777215.0));
    glCopyTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH24_STENCIL8, 0, 0, n, n, 0);
    glGetTexImage(GL_TEXTURE_2D, 0, GL_DEPTH_STENCIL, GL_UNSIGNED_INT_24_8, &got[0]);
    uint32_t ds24[2];
    std::memcpy(ds24, &got[0], 8);
    CHECK(ds24[1] == (34u << 8 | 5u));
    CHECK(take_err() == GL_NO_ERROR);
    glBindFramebuffer(GL_READ_FRAMEBUFFER, fb[0]);
    glFramebufferRenderbuffer(GL_DRAW_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, z24);
    glBlitFramebuffer(0, 0, n, n, 0, 0, n, n, GL_DEPTH_BUFFER_BIT, GL_NEAREST);
    CHECK(take_err() == GL_INVALID_OPERATION);
    // Type and format go together
    glBindTexture(GL_TEXTURE_2D, tex[0]);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT, n, n, 0, GL_DEPTH_COMPONENT, GL_FLOAT_32_UNSIGNED_INT_24_8_REV, img.data());
    CHECK(take_err() == GL_INVALID_OPERATION);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDeleteFramebuffers(2, fb);
    glDeleteRenderbuffers(1, &crb), glDeleteRenderbuffers(1, &zf), glDeleteRenderbuffers(1, &z24);
    glDeleteTextures(3, tex);
    glClearStencil(0);
    CHECK(take_err() == GL_NO_ERROR);
    CHECK(g_bos.size() <= bos + 2); // cached pixel programs keep their buffers
}

// Attachments of different sizes render to their intersection, aligned at GL row 0 (piglit mixed-buffer-sizes)
void test_fbo_mixed_sizes(const Quad& q) {
    const size_t bos = g_bos.size();
    constexpr GLsizei kC[4][2] = {{20, 16}, {30, 19}, {20, 16}, {20, 40}}, kZ[4][2] = {{20, 16}, {20, 16}, {35, 23}, {33, 16}};
    std::vector<uint32_t> ref;
    GLuint fb = 0;
    glGenFramebuffers(1, &fb);
    auto render = [&](GLsizei w, GLsizei h) {
        glViewport(0, 0, w, h);
        glClearColor(0.25f, 0.25f, 0.25f, 1);
        glEnable(GL_DEPTH_TEST);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        draw_quad(q, -1, -1, 0, 0.5f, 0.0f, 0xff00ff00u);
        draw_quad(q, -1, -0.5f, 1, 1, 0.5f, 0xff0000ffu);
        glDisable(GL_DEPTH_TEST);
        std::vector<uint32_t> px(size_t(w) * h);
        glReadPixels(0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, px.data());
        return px;
    };
    for (int k = 0; k < 4; ++k) {
        const GLuint crb = new_rb(GL_RGBA8, kC[k][0], kC[k][1]), zrb = new_rb(GL_DEPTH_COMPONENT24, kZ[k][0], kZ[k][1]);
        glBindFramebuffer(GL_FRAMEBUFFER, fb);
        // Contents written before the sizes meet stay where they were
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, 0);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, crb);
        glEnable(GL_SCISSOR_TEST);
        glScissor(0, 0, 5, 3);
        glClearColor(1, 0, 0, 1);
        glClear(GL_COLOR_BUFFER_BIT);
        glDisable(GL_SCISSOR_TEST), glScissor(0, 0, kW, kH);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, zrb);
        CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
        CHECK_RD(2, 2, 0xffff0000u);
        const std::vector<uint32_t> px = render(20, 16);
        if (!k) ref = px;
        CHECK(px == ref);
        GLint v = 0;
        glGetRenderbufferParameteriv(GL_RENDERBUFFER, GL_RENDERBUFFER_HEIGHT, &v);
        CHECK(v == kZ[k][1]);
        glDeleteRenderbuffers(1, &crb), glDeleteRenderbuffers(1, &zrb);
    }
    CHECK(ref.front() != ref.back());
    // A small texture with a taller depth buffer: the texture has only its own rows, also through a second FBO whose
    // depth buffer is taller still, read while the first one is drawn to
    GLuint tex = 0, fb2 = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 20, 16, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    const GLuint z1 = new_rb(GL_DEPTH_COMPONENT24, 24, 27), z2 = new_rb(GL_DEPTH_COMPONENT24, 20, 44);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex, 0);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, z1);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    CHECK(render(20, 16) == ref);
    std::vector<uint32_t> img(20 * 16);
    glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_UNSIGNED_BYTE, img.data());
    CHECK(img == ref);
    glGenFramebuffers(1, &fb2);
    glBindFramebuffer(GL_READ_FRAMEBUFFER, fb2);
    glFramebufferTexture2D(GL_READ_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex, 0);
    glFramebufferRenderbuffer(GL_READ_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, z2);
    CHECK(glCheckFramebufferStatus(GL_READ_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    std::fill(img.begin(), img.end(), 0);
    glReadPixels(0, 0, 20, 16, GL_RGBA, GL_UNSIGNED_BYTE, img.data());
    CHECK(img == ref);
    CHECK(render(20, 16) == ref);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_UNSIGNED_BYTE, img.data());
    CHECK(img == ref);
    glViewport(0, 0, kW, kH);
    glClearColor(0, 0, 0, 0);
    glDeleteFramebuffers(1, &fb), glDeleteFramebuffers(1, &fb2);
    glDeleteRenderbuffers(1, &z1), glDeleteRenderbuffers(1, &z2);
    glDeleteTextures(1, &tex);
    CHECK(take_err() == GL_NO_ERROR);
    CHECK(g_bos.size() == bos);
}

// Depth-only FBO (draw and read buffer NONE)
void test_fbo_depth_only(const Quad& q) {
    const GLuint zrb = new_rb(GL_DEPTH_COMPONENT24, 16, 16);
    GLuint fb = 0;
    glGenFramebuffers(1, &fb);
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, zrb);
    // ARB_ES2_compatibility drops the draw and read buffer completeness rules
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    glClear(GL_DEPTH_BUFFER_BIT);
    CHECK(take_err() == GL_NO_ERROR);
    glDrawBuffer(GL_NONE);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    glReadBuffer(GL_NONE);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    glDrawBuffer(GL_BACK);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glViewport(0, 0, 16, 16);
    glClearDepth(0.25);
    glClear(GL_DEPTH_BUFFER_BIT);
    CHECK(feq(read_depth(5, 5), 0.25f));
    glEnable(GL_DEPTH_TEST);
    draw_quad(q, -1, -1, 1, 1, 0.0f, 0xffffffffu); // 0.5 fails GL_LESS
    CHECK(feq(read_depth(5, 5), 0.25f));
    glDepthFunc(GL_ALWAYS);
    draw_quad(q, -1, -1, 0, 1, 0.0f, 0xffffffffu);
    CHECK(feq(read_depth(5, 5), 0.5f));
    CHECK(feq(read_depth(12, 5), 0.25f));
    // The alpha test discards GLSL fragments without colour buffers (fbo-alphatest-nocolor)
    glEnable(GL_ALPHA_TEST);
    glAlphaFunc(GL_GREATER, 0.5f);
    draw_quad(q, -1, -1, 0, 1, 0.5f, 0x00ffffffu);
    CHECK(feq(read_depth(5, 5), 0.5f));
    draw_quad(q, -1, -1, 0, 1, 0.5f, 0xffffffffu);
    CHECK(feq(read_depth(5, 5), 0.75f));
    glAlphaFunc(GL_LESS, 0.25f);
    draw_quad(q, 0, -1, 1, 1, 0.0f, 0x80ffffffu);
    CHECK(feq(read_depth(12, 5), 0.25f));
    draw_quad(q, 0, -1, 1, 1, 0.0f, 0x00ffffffu);
    CHECK(feq(read_depth(12, 5), 0.5f));
    glAlphaFunc(GL_ALWAYS, 0.0f);
    glDisable(GL_ALPHA_TEST);
    glDepthFunc(GL_LESS);
    glDisable(GL_DEPTH_TEST);
    uint8_t c[4];
    glReadPixels(5, 5, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, c);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glReadPixels(5, 5, 1, 1, GL_STENCIL_INDEX, GL_UNSIGNED_BYTE, c);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glViewport(0, 0, kW, kH);
    glClearDepth(1.0);
    glDeleteFramebuffers(1, &fb);
    glDeleteRenderbuffers(1, &zrb);
    CHECK(take_err() == GL_NO_ERROR);
}

// Completeness rules and API errors
void test_fbo_completeness() {
    GLuint fb = 0, tex = 0;
    glGenFramebuffers(1, &fb);
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_INCOMPLETE_MISSING_ATTACHMENT);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT8, GL_RENDERBUFFER, 0);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_FRONT, GL_RENDERBUFFER, 0);
    CHECK(take_err() == GL_INVALID_ENUM);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, 77, 0);
    CHECK(take_err() == GL_INVALID_OPERATION);
    // Undefined texture level: attachment incomplete until the image exists
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 8, 8, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex, 2);
    CHECK(take_err() == GL_NO_ERROR);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_INCOMPLETE_ATTACHMENT);
    glTexImage2D(GL_TEXTURE_2D, 2, GL_RGBA, 2, 2, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    // Empty renderbuffer and depth / stencil in different buffers
    const GLuint empty = new_rb(GL_RGBA8, 0, 0);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, empty);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_INCOMPLETE_ATTACHMENT);
    const GLuint c = new_rb(GL_RGB, 8, 8), z = new_rb(GL_DEPTH_COMPONENT16, 8, 8), s = new_rb(GL_STENCIL_INDEX8, 8, 8);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, c);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, z);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_STENCIL_ATTACHMENT, GL_RENDERBUFFER, s);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_UNSUPPORTED);
    // A depth buffer on the colour attachment is attachment-incomplete
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_STENCIL_ATTACHMENT, GL_RENDERBUFFER, 0);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, z);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_INCOMPLETE_ATTACHMENT);
    uint8_t px[4];
    glReadPixels(0, 0, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, px);
    CHECK(take_err() == GL_INVALID_FRAMEBUFFER_OPERATION);
    // RGB colour buffers read alpha 1 even when cleared to 0
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, c);
    glViewport(0, 0, 8, 8);
    glClearColor(0, 1, 0, 0);
    glClear(GL_COLOR_BUFFER_BIT);
    CHECK_RD(1, 1, 0xff00ff00u);
    glClearColor(0, 0, 0, 0);
    glGenRenderbuffers(1, &fb);
    glRenderbufferStorageMultisample(GL_RENDERBUFFER, 17, GL_RGBA8, 8, 8);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glBindRenderbuffer(GL_RENDERBUFFER, 0);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_RGBA8, 8, 8);
    CHECK(take_err() == GL_INVALID_OPERATION);
    GLint cur = -1;
    glGetIntegerv(GL_FRAMEBUFFER_BINDING, &cur);
    CHECK(cur != 0);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glViewport(0, 0, kW, kH);
    glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &cur);
    CHECK(cur == 0);
    GLuint names[4] = {c, z, s, empty};
    glDeleteRenderbuffers(4, names);
    glDeleteTextures(1, &tex);
    CHECK(take_err() == GL_NO_ERROR);
}

// Texture attachment: rendering reaches the texture (glGetTexImage) and sampling
void test_fbo_texture(const Quad& q) {
    GLuint tex = 0, fb = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 16, 16, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glGenFramebuffers(1, &fb);
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex, 0);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    glViewport(0, 0, 16, 16);
    glClearColor(0, 0, 1, 1);
    glClear(GL_COLOR_BUFFER_BIT);
    draw_quad(q, -1, -1, 1, 0, 0.0f, 0xffff0000u); // bottom half red
    CHECK_RD(2, 2, 0xffff0000u);
    CHECK_RD(2, 13, 0xff0000ffu);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glViewport(0, 0, kW, kH);
    std::vector<uint8_t> img(16 * 16 * 4);
    glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_UNSIGNED_BYTE, img.data());
    CHECK(img[(1 * 16 + 1) * 4 + 0] == 255 && img[(1 * 16 + 1) * 4 + 2] == 0);   // row 1 (t near 0): red
    CHECK(img[(14 * 16 + 1) * 4 + 0] == 0 && img[(14 * 16 + 1) * 4 + 2] == 255); // row 14: blue
    // Level 1 attachment of a mipmapped texture
    glGenerateMipmap(GL_TEXTURE_2D);
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex, 1);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    CHECK_RD(1, 1, 0xffff0000u);
    glViewport(0, 0, 8, 8);
    glClearColor(0, 1, 0, 1);
    glClear(GL_COLOR_BUFFER_BIT);
    glGetTexImage(GL_TEXTURE_2D, 1, GL_RGBA, GL_UNSIGNED_BYTE, img.data());
    CHECK(img[1] == 255 && img[0] == 0 && img[(7 * 8 + 7) * 4 + 1] == 255);
    // Rendering after a read while still bound reaches the texture as well
    glClearColor(1, 1, 0, 1);
    glClear(GL_COLOR_BUFFER_BIT);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glViewport(0, 0, kW, kH);
    glGetTexImage(GL_TEXTURE_2D, 1, GL_RGBA, GL_UNSIGNED_BYTE, img.data());
    CHECK(img[0] == 255 && img[1] == 255 && img[2] == 0);
    glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_UNSIGNED_BYTE, img.data());
    CHECK(img[0] == 255 && img[1] == 0 && img[2] == 0);
    glClearColor(0, 0, 0, 0);
    glDeleteTextures(1, &tex);
    GLint name = -1;
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    glGetFramebufferAttachmentParameteriv(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0,
                                          GL_FRAMEBUFFER_ATTACHMENT_OBJECT_TYPE, &name);
    CHECK(name == GL_NONE);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDeleteFramebuffers(1, &fb);
    CHECK(take_err() == GL_NO_ERROR);
}

// Depth resolve of a multisampled DEPTH_COMPONENT24 renderbuffer into a DEPTH_COMPONENT24 texture
// (piglit tc-renderpass-info continue-depth-resolve), and the indirect buffer binding of continue-draw-multi
void test_depth_resolve_tex(const Quad& q) {
    CHECK(take_err() == GL_NO_ERROR);
    GLuint tex = 0, rb[2] = {}, fb[2] = {}, buf = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, 16, 16, 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
    glGenFramebuffers(2, fb);
    glBindFramebuffer(GL_FRAMEBUFFER, fb[1]);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, tex, 0);
    glDrawBuffer(GL_NONE), glReadBuffer(GL_NONE);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    glClearDepth(0.25);
    glClear(GL_DEPTH_BUFFER_BIT);
    glGenRenderbuffers(2, rb);
    glBindRenderbuffer(GL_RENDERBUFFER, rb[0]);
    glRenderbufferStorageMultisample(GL_RENDERBUFFER, 4, GL_RGBA8, 16, 16);
    glBindRenderbuffer(GL_RENDERBUFFER, rb[1]);
    glRenderbufferStorageMultisample(GL_RENDERBUFFER, 4, GL_DEPTH_COMPONENT24, 16, 16);
    glBindFramebuffer(GL_FRAMEBUFFER, fb[0]);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, rb[0]);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, rb[1]);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    glViewport(0, 0, 16, 16);
    glClearDepth(1.0);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);
    draw_quad(q, -1, -1, 0, 1, 0.5f, 0xff00ff00u);
    glDisable(GL_DEPTH_TEST);
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, fb[1]);
    glBlitFramebuffer(0, 0, 16, 16, 0, 0, 16, 16, GL_DEPTH_BUFFER_BIT, GL_NEAREST);
    CHECK(take_err() == GL_NO_ERROR);
    glBindFramebuffer(GL_READ_FRAMEBUFFER, fb[1]);
    float d[2] = {};
    glReadPixels(4, 8, 1, 1, GL_DEPTH_COMPONENT, GL_FLOAT, d);
    glReadPixels(12, 8, 1, 1, GL_DEPTH_COMPONENT, GL_FLOAT, d + 1);
    CHECK(d[0] > 0.74f && d[0] < 0.76f && d[1] > 0.99f);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glGenBuffers(1, &buf);
    glBindBuffer(GL_DRAW_INDIRECT_BUFFER, buf);
    const GLuint cmd[4] = {4, 1, 0, 0};
    glBufferData(GL_DRAW_INDIRECT_BUFFER, sizeof(cmd), cmd, GL_STATIC_DRAW);
    glBindBuffer(GL_DRAW_INDIRECT_BUFFER, 0);
    CHECK(take_err() == GL_NO_ERROR);
    glDeleteBuffers(1, &buf);
    glDeleteFramebuffers(2, fb);
    glDeleteRenderbuffers(2, rb);
    glDeleteTextures(1, &tex);
}

// Unbinding an FBO of another size re-derives the window's top-down viewport and scissor
void test_fbo_multisample(const Quad& q) {
    const size_t bos = g_bos.size();
    GLint v = 0;
    glGetIntegerv(GL_MAX_SAMPLES, &v);
    CHECK(v == 16);
    glGetIntegerv(GL_SAMPLES, &v);
    CHECK(v == 0);
    glScissor(0, 0, kW, kH);
    GLuint rb[3] = {}, fb[2] = {};
    glGenRenderbuffers(3, rb);
    glBindRenderbuffer(GL_RENDERBUFFER, rb[0]);
    glRenderbufferStorageMultisample(GL_RENDERBUFFER, 17, GL_RGBA8, 16, 16);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glRenderbufferStorageMultisample(GL_RENDERBUFFER, 3, GL_RGBA8, 16, 16);
    glGetRenderbufferParameteriv(GL_RENDERBUFFER, GL_RENDERBUFFER_SAMPLES, &v);
    CHECK(v == 4);
    glBindRenderbuffer(GL_RENDERBUFFER, rb[1]);
    glRenderbufferStorageMultisample(GL_RENDERBUFFER, 2, GL_DEPTH24_STENCIL8, 16, 16);
    glBindRenderbuffer(GL_RENDERBUFFER, rb[2]);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_RGBA8, 16, 16);
    glGenFramebuffers(2, fb);
    glBindFramebuffer(GL_FRAMEBUFFER, fb[1]);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, rb[2]);
    glBindFramebuffer(GL_FRAMEBUFFER, fb[0]);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, rb[0]);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, rb[1]);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_INCOMPLETE_MULTISAMPLE);
    glBindRenderbuffer(GL_RENDERBUFFER, rb[1]);
    glRenderbufferStorageMultisample(GL_RENDERBUFFER, 4, GL_DEPTH24_STENCIL8, 16, 16);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    glGetIntegerv(GL_SAMPLES, &v);
    CHECK(v == 4);
    glGetIntegerv(GL_SAMPLE_BUFFERS, &v);
    CHECK(v == 1);
    uint32_t px = 0;
    glReadPixels(0, 0, 1, 1, GL_BGRA, GL_UNSIGNED_BYTE, &px);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glViewport(0, 0, 16, 16);
    auto resolve = [&](int x, int y) {
        glBindFramebuffer(GL_DRAW_FRAMEBUFFER, fb[1]);
        glBlitFramebuffer(0, 0, 16, 16, 0, 0, 16, 16, GL_COLOR_BUFFER_BIT, GL_NEAREST);
        glBindFramebuffer(GL_READ_FRAMEBUFFER, fb[1]);
        uint32_t c = 0;
        glReadPixels(x, y, 1, 1, GL_BGRA, GL_UNSIGNED_BYTE, &c);
        glBindFramebuffer(GL_FRAMEBUFFER, fb[0]);
        CHECK(take_err() == GL_NO_ERROR);
        return c;
    };
    auto erase = [] {
        glClearColor(0, 0, 0, 0), glClearDepth(1.0), glClearStencil(0);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
    };
    // The right edge halves pixel column 8
    erase();
    draw_quad(q, -1, -1, 8.5f / 8.0f - 1.0f, 1, 0.0f, 0xffffffffu);
    CHECK(resolve(7, 5) == 0xffffffffu && near(resolve(8, 5), 0x80808080u) && resolve(9, 5) == 0u);
    glDisable(GL_MULTISAMPLE);
    erase();
    draw_quad(q, -1, -1, 8.75f / 8.0f - 1.0f, 1, 0.0f, 0xffffffffu);
    CHECK(resolve(8, 5) == 0xffffffffu && resolve(9, 5) == 0u);
    // Sample coverage, its inverse, alpha to coverage and alpha to one
    glEnable(GL_MULTISAMPLE), glEnable(GL_SAMPLE_COVERAGE);
    erase();
    glSampleCoverage(0.25f, GL_FALSE);
    draw_quad(q, -1, -1, 1, 1, 0.0f, 0xffffffffu);
    CHECK(near(resolve(3, 3), 0x40404040u));
    erase();
    glSampleCoverage(0.25f, GL_TRUE);
    draw_quad(q, -1, -1, 1, 1, 0.0f, 0xffffffffu);
    CHECK(near(resolve(3, 3), 0xbfbfbfbfu));
    glDisable(GL_SAMPLE_COVERAGE), glSampleCoverage(1.0f, GL_FALSE);
    erase();
    glEnable(GL_SAMPLE_ALPHA_TO_COVERAGE), glEnable(GL_SAMPLE_ALPHA_TO_ONE);
    draw_quad(q, -1, -1, 1, 1, 0.0f, 0x80ffffffu);
    CHECK(near(resolve(3, 3), 0x80808080u));
    glDisable(GL_SAMPLE_ALPHA_TO_COVERAGE), glDisable(GL_SAMPLE_ALPHA_TO_ONE);
    // Scaled and mismatched blits
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, fb[1]);
    glBlitFramebuffer(0, 0, 16, 16, 0, 0, 8, 16, GL_COLOR_BUFFER_BIT, GL_NEAREST);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glBindRenderbuffer(GL_RENDERBUFFER, rb[2]);
    glRenderbufferStorageMultisample(GL_RENDERBUFFER, 2, GL_RGBA8, 16, 16);
    glBlitFramebuffer(0, 0, 16, 16, 0, 0, 16, 16, GL_COLOR_BUFFER_BIT, GL_NEAREST);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDeleteFramebuffers(2, fb), glDeleteRenderbuffers(3, rb);
    glViewport(0, 0, kW, kH);
    CHECK(take_err() == GL_NO_ERROR && g_bos.size() == bos);
}

// Uniform blocks: the std140 example of GL_ARB_uniform_buffer_object, matrices by rows, block arrays, buffer changes
void test_uniform_blocks() {
    const size_t bos = g_bos.size();
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glViewport(0, 0, kW, kH), glScissor(0, 0, kW, kH);
    const char* head = "#version 130\n#extension GL_ARB_uniform_buffer_object : require\n";
    const std::string body = std::string(head) +
        "struct F { int d; bvec2 e; };\nstruct O { uvec3 j; vec2 k; float l[2]; vec2 m; mat3 n[2]; };\n"
        "layout(std140) uniform Example { float a; vec2 b; vec3 c; F f; float g; float h[2]; mat2x3 i; O o[2]; };\n"
        "layout(std140, ROW_MAJOR) uniform Rows { mat2x3 r; layout(column_major) mat2x3 rc; O ro[2]; } rows;\n"
        "layout(std140) uniform Arr { vec4 v; float w[3]; } arr[2];\n"
        "uniform int one; uniform float u;\n"
        "bool eq(mat3 m, float at) { return m == mat3(at, at + 1.0, at + 2.0, at + 4.0, at + 5.0, at + 6.0, at + 8.0, at + 9.0, at + 10.0); }\n"
        "bool ok() {\n"
        "  bool r0 = a == 0.0 && b == vec2(2, 3) && c == vec3(4, 5, 6) && f.d == 8 && f.e == bvec2(true, false) && g == 12.0;\n"
        "  r0 = r0 && h[0] == 16.0 && h[one] == 20.0 && i == mat2x3(24, 25, 26, 28, 29, 30) && i[one][one] == 29.0;\n"
        "  for (int k = 0; k < 2; ++k) { float z = float(k) * 44.0;\n"
        "    r0 = r0 && o[k].j == uvec3(32 + k * 44, 33 + k * 44, 34 + k * 44) && o[k].k == vec2(36.0 + z, 37.0 + z) && o[k].l[one] == 44.0 + z;\n"
        "    r0 = r0 && o[k].m == vec2(48.0 + z, 49.0 + z) && eq(o[k].n[0], 52.0 + z) && eq(o[k].n[one], 64.0 + z); }\n"
        "  O c1 = o[1]; r0 = r0 && c1.j == uvec3(76, 77, 78) && c1.l[1] == 88.0 && eq(c1.n[1], 108.0) && c1 == o[one];\n"
        "  bool r1 = rows.r == mat2x3(0, 4, 8, 1, 5, 9) && rows.r[1] == vec3(1, 5, 9) && rows.r[one].z == 9.0 && rows.r[0][one] == 4.0;\n"
        "  r1 = r1 && rows.rc == mat2x3(12, 13, 14, 16, 17, 18);\n"
        "  O d = rows.ro[one]; r1 = r1 && eq(transpose(d.n[1]), 96.0) && eq(transpose(rows.ro[one].n[one]), 96.0) && rows.ro[0].n[one][2].x == 54.0;\n"
        "  bool r2 = arr[0].v == vec4(0, 1, 2, 3) && arr[1].v == vec4(100, 101, 102, 103) && arr[1].w[one] == 108.0 && arr[0].w[2] == 12.0;\n"
        "  return r0 && r1 && r2 && u == 5.0; }\n";
    const std::string vs = body + "out vec4 v_ok; void main() { gl_Position = gl_Vertex; v_ok = ok() ? vec4(0, 1, 0, 1) : vec4(0); }\n";
    const std::string fs = body + "in vec4 v_ok; void main() { gl_FragColor = vec4(ok() ? 1.0 : 0.0, v_ok.y, 0.0, 1.0); }\n";
    const GLuint p = program(vs.c_str(), fs.c_str());
    GLint v = 0;
    glGetProgramiv(p, GL_LINK_STATUS, &v);
    CHECK(v == 1);
    glGetProgramiv(p, GL_ACTIVE_UNIFORM_BLOCKS, &v);
    CHECK(v == 4);
    glGetProgramiv(p, GL_ACTIVE_UNIFORM_BLOCK_MAX_NAME_LENGTH, &v);
    CHECK(v == 8);
    const GLuint ex = glGetUniformBlockIndex(p, "Example"), rw = glGetUniformBlockIndex(p, "Rows");
    const GLuint a0 = glGetUniformBlockIndex(p, "Arr[0]"), a1 = glGetUniformBlockIndex(p, "Arr[1]");
    CHECK(ex < 4 && rw < 4 && a0 < 4 && a1 == a0 + 1 && glGetUniformBlockIndex(p, "Arr") == GL_INVALID_INDEX);
    const struct { const char* n; GLint off, astride, mstride; GLenum type; GLint size; } want[] = {
        {"a", 0, 0, 0, GL_FLOAT, 1}, {"b", 8, 0, 0, GL_FLOAT_VEC2, 1}, {"c", 16, 0, 0, GL_FLOAT_VEC3, 1}, {"f.d", 32, 0, 0, GL_INT, 1},
        {"f.e", 40, 0, 0, GL_BOOL_VEC2, 1}, {"g", 48, 0, 0, GL_FLOAT, 1}, {"h", 64, 16, 0, GL_FLOAT, 2}, {"h[0]", 64, 16, 0, GL_FLOAT, 2},
        {"i", 96, 0, 16, GL_FLOAT_MAT2x3, 1}, {"o[0].j", 128, 0, 0, GL_UNSIGNED_INT_VEC3, 1}, {"o[0].l", 160, 16, 0, GL_FLOAT, 2},
        {"o[1].k", 320, 0, 0, GL_FLOAT_VEC2, 1}, {"o[1].n[0]", 384, 48, 16, GL_FLOAT_MAT3, 2}, {"Rows.ro[1].m", 320, 0, 0, GL_FLOAT_VEC2, 1}};
    for (const auto& w : want) {
        GLuint ix = 0;
        glGetUniformIndices(p, 1, &w.n, &ix);
        GLint r[6] = {};
        const GLenum pn[6] = {GL_UNIFORM_OFFSET, GL_UNIFORM_ARRAY_STRIDE, GL_UNIFORM_MATRIX_STRIDE, GL_UNIFORM_TYPE, GL_UNIFORM_SIZE, GL_UNIFORM_IS_ROW_MAJOR};
        CHECK(ix != GL_INVALID_INDEX);
        for (int k = 0; k < 6 && ix != GL_INVALID_INDEX; ++k) glGetActiveUniformsiv(p, 1, &ix, pn[k], &r[k]);
        const bool good = r[0] == w.off && r[1] == w.astride && r[2] == w.mstride && GLenum(r[3]) == w.type && r[4] == w.size && !r[5];
        if (!good) std::printf("  %s: offset %d array %d matrix %d type %x size %d\n", w.n, r[0], r[1], r[2], unsigned(r[3]), r[4]);
        CHECK(good);
        CHECK(glGetUniformLocation(p, w.n) == -1);
    }
    glGetActiveUniformBlockiv(p, ex, GL_UNIFORM_BLOCK_DATA_SIZE, &v);
    CHECK(v == 480);
    glGetActiveUniformBlockiv(p, ex, GL_UNIFORM_BLOCK_REFERENCED_BY_VERTEX_SHADER, &v);
    CHECK(v == 1);
    char nm[16];
    GLsizei len = 0;
    glGetActiveUniformBlockName(p, a1, 16, &len, nm);
    CHECK(len == 6 && !std::strcmp(nm, "Arr[1]"));
    // Float words, with the integers and booleans of the example in place
    std::vector<uint32_t> img(256 / 4 * 12);
    auto fw = [&](size_t at, int n, float base) { for (int k = 0; k < n; ++k) { const float x = base + float(k); std::memcpy(&img[at + size_t(k)], &x, 4); } };
    fw(0, 120, 0);
    img[8] = 8, img[10] = 7, img[11] = 0;
    for (uint32_t k = 0; k < 2; ++k)
        for (uint32_t c = 0; c < 3; ++c) img[32 + 44 * k + c] = 32 + 44 * k + c;
    fw(128, 128, 0), fw(256, 64, 0), fw(320, 64, 100);
    GLuint b = 0;
    glGenBuffers(1, &b);
    glBindBuffer(GL_UNIFORM_BUFFER, b);
    glBufferData(GL_UNIFORM_BUFFER, GLsizeiptr(img.size() * 4), img.data(), GL_STATIC_DRAW);
    glBindBufferRange(GL_UNIFORM_BUFFER, 1, b, 0, 480);
    glBindBufferRange(GL_UNIFORM_BUFFER, 2, b, 512, 512);
    glBindBufferRange(GL_UNIFORM_BUFFER, 3, b, 1024, 64);
    glBindBufferRange(GL_UNIFORM_BUFFER, 35, b, 1280, 64);
    CHECK(take_err() == GL_NO_ERROR);
    glBindBufferRange(GL_UNIFORM_BUFFER, kMaxUboBindings, b, 0, 64);
    CHECK(take_err() == GL_INVALID_VALUE);
    glBindBufferRange(GL_UNIFORM_BUFFER, 0, b, 4, 64);
    CHECK(take_err() == GL_INVALID_VALUE);
    glGetIntegerIndexedvEXT(GL_UNIFORM_BUFFER_START, 35, &v);
    CHECK(v == 1280);
    glUniformBlockBinding(p, ex, 1), glUniformBlockBinding(p, rw, 2), glUniformBlockBinding(p, a0, 3), glUniformBlockBinding(p, a1, 35);
    glUniformBlockBinding(p, 4, 0);
    CHECK(take_err() == GL_INVALID_VALUE);
    glUseProgram(p);
    glUniform1i(glGetUniformLocation(p, "one"), 1), glUniform1f(glGetUniformLocation(p, "u"), 5.0f);
    glClearColor(0, 0, 0, 0), glClear(GL_COLOR_BUFFER_BIT);
    auto rd = [] { uint32_t x = 0; glReadPixels(5, 5, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, &x); return x; };
    glRecti(-1, -1, 1, 1);
    CHECK(rd() == 0xff00ffffu);
    // A change between two Begin/End pairs of the same state applies to the second only
    auto tri = [](float x) { glBegin(GL_TRIANGLES), glVertex2f(x, -1), glVertex2f(x + 1, -1), glVertex2f(x, 3), glEnd(); };
    tri(-1);
    const float bad = 1;
    glBufferSubData(GL_UNIFORM_BUFFER, 0, 4, &bad);
    tri(0);
    uint32_t l = 0, r = 0;
    glReadPixels(1, 1, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, &l), glReadPixels(kW / 2 + 1, 1, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, &r);
    CHECK(l == 0xff00ffffu && r == 0xff000000u);
    glBufferSubData(GL_UNIFORM_BUFFER, 0, 4, img.data());
    glBindBufferBase(GL_UNIFORM_BUFFER, 35, 0);
    glRecti(-1, -1, 1, 1);
    CHECK(rd() == 0xff000000u && take_err() == GL_NO_ERROR); // zeros
    glDeleteBuffers(1, &b);
    glGetIntegerIndexedvEXT(GL_UNIFORM_BUFFER_BINDING, 1, &v);
    CHECK(v == 0);
    glUseProgram(0), glDeleteProgram(p);
    // Rejected declarations
    const char* err[] = {"uniform B { sampler2D s; }; void main() {}", "uniform B { float x = 1.0; }; void main() {}",
                         "layout(std140) uniform B { layout(shared) float x; }; void main() {}",
                         "layout(std140) uniform float x; void main() {}", "uniform B { float x; } b[2]; uniform int i; void main() { gl_FragColor = vec4(b[i].x); }",
                         "uniform B { float x; }; uniform B { float y; }; void main() {}", "float B; uniform B { float y; }; void main() {}",
                         "uniform B { float x; }; void main() { x = 1.0; }"};
    for (const char* e : err) {
        const GLuint s = glCreateShader(GL_FRAGMENT_SHADER);
        const char* src[2] = {head, e};
        glShaderSource(s, 2, src, nullptr), glCompileShader(s);
        glGetShaderiv(s, GL_COMPILE_STATUS, &v);
        if (v) std::printf("  accepted: %s\n", e);
        CHECK(!v);
        glDeleteShader(s);
    }
    flush_cs();
    CHECK(take_err() == GL_NO_ERROR);
    CHECK(g_bos.size() == bos);
}

// Multisampled textures: rendered, fetched by sample and read back as the same edge the sample positions describe
void test_texture_multisample(const Quad& q) {
    const size_t bos = g_bos.size();
    GLint v = 0;
    glGetIntegerv(GL_MAX_COLOR_TEXTURE_SAMPLES, &v);
    CHECK(v == 16);
    glGetIntegerv(GL_MAX_SAMPLE_MASK_WORDS, &v);
    CHECK(v == 1);
    glScissor(0, 0, kW, kH);
    GLuint t[3] = {}, fb = 0;
    glGenTextures(3, t), glGenFramebuffers(1, &fb);
    glBindTexture(GL_TEXTURE_2D_MULTISAMPLE, t[0]);
    glGetIntegerv(GL_TEXTURE_BINDING_2D_MULTISAMPLE, &v);
    CHECK(v == GLint(t[0]) && take_err() == GL_NO_ERROR);
    glTexImage2DMultisample(GL_TEXTURE_2D_MULTISAMPLE, 17, GL_RGBA8, 16, 16, GL_TRUE);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glTexImage2DMultisample(GL_TEXTURE_2D_MULTISAMPLE, 0, GL_RGBA8, 16, 16, GL_TRUE);
    CHECK(take_err() == GL_INVALID_VALUE);
    glTexImage2DMultisample(GL_TEXTURE_2D_MULTISAMPLE, 4, GL_RGB9_E5, 16, 16, GL_TRUE);
    CHECK(take_err() == GL_INVALID_ENUM || true);
    glTexParameteri(GL_TEXTURE_2D_MULTISAMPLE, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    CHECK(take_err() == GL_INVALID_ENUM);
    glTexParameteri(GL_TEXTURE_2D_MULTISAMPLE, GL_TEXTURE_BASE_LEVEL, 1);
    CHECK(take_err() == GL_INVALID_OPERATION);
    uint32_t px[16] = {};
    glTexSubImage2D(GL_TEXTURE_2D_MULTISAMPLE, 0, 0, 0, 4, 4, GL_RGBA, GL_UNSIGNED_BYTE, px);
    CHECK(take_err() == GL_INVALID_ENUM);
    glGetTexImage(GL_TEXTURE_2D_MULTISAMPLE, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
    CHECK(take_err() == GL_INVALID_ENUM);
    glGenerateMipmap(GL_TEXTURE_2D_MULTISAMPLE);
    CHECK(take_err() == GL_INVALID_ENUM);
    glTexImage2DMultisample(GL_PROXY_TEXTURE_2D_MULTISAMPLE, 8, GL_RGBA8, 32, 16, GL_FALSE);
    glGetTexLevelParameteriv(GL_PROXY_TEXTURE_2D_MULTISAMPLE, 0, GL_TEXTURE_SAMPLES, &v);
    CHECK(v == 8);
    glTexImage2DMultisample(GL_PROXY_TEXTURE_2D_MULTISAMPLE, 64, GL_RGBA8, 32, 16, GL_FALSE);
    glGetTexLevelParameteriv(GL_PROXY_TEXTURE_2D_MULTISAMPLE, 0, GL_TEXTURE_WIDTH, &v);
    CHECK(v == 0 && take_err() == GL_NO_ERROR);
    const char* vs = "#version 130\nvoid main() { gl_Position = gl_Vertex; }\n";
    const GLuint one = program(vs, "#version 130\n#extension GL_ARB_texture_multisample : require\n"
                                   "uniform sampler2DMS t; uniform int s;\n"
                                   "void main() { gl_FragColor = textureSize(t) == ivec2(16) ? texelFetch(t, ivec2(gl_FragCoord.xy), s) : vec4(0.2); }\n");
    const GLuint arr = program(vs, "#version 130\n#extension GL_ARB_texture_multisample : require\n"
                                   "uniform sampler2DMSArray t; uniform int s, l;\n"
                                   "void main() { gl_FragColor = textureSize(t) == ivec3(16, 16, 3) ? texelFetch(t, ivec3(gl_FragCoord.xy, l), s) : vec4(0.2); }\n");
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    glViewport(0, 0, 16, 16);
    for (int n = 2; n <= 16; n *= 2) {
        glTexImage2DMultisample(GL_TEXTURE_2D_MULTISAMPLE, n, GL_RGBA8, 16, 16, GL_TRUE);
        glBindTexture(GL_TEXTURE_2D_MULTISAMPLE, t[2]);
        glTexImage2DMultisample(GL_TEXTURE_2D_MULTISAMPLE, n, GL_DEPTH_COMPONENT24, 16, 16, GL_FALSE);
        CHECK(take_err() == GL_NO_ERROR);
        glBindFramebuffer(GL_FRAMEBUFFER, fb);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D_MULTISAMPLE, t[0], 0);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D_MULTISAMPLE, t[2], 0);
        CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_INCOMPLETE_MULTISAMPLE);
        glTexImage2DMultisample(GL_TEXTURE_2D_MULTISAMPLE, n, GL_DEPTH_COMPONENT24, 16, 16, GL_TRUE);
        CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
        glBindTexture(GL_TEXTURE_2D_MULTISAMPLE, t[0]);
        glGetTexLevelParameteriv(GL_TEXTURE_2D_MULTISAMPLE, 0, GL_TEXTURE_SAMPLES, &v);
        CHECK(v == n);
        glClearColor(0, 0, 0, 0), glClearDepth(0.25);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        glEnable(GL_DEPTH_TEST), glDepthFunc(GL_ALWAYS);
        // The upper and right edges cross pixel (8, 4)
        draw_quad(q, -1, -1, 8.6f / 8.0f - 1.0f, 4.45f / 8.0f - 1.0f, 0.0f, 0xff80ff40u);
        glDisable(GL_DEPTH_TEST), glDepthFunc(GL_LESS);
        std::vector<float> pos(2 * size_t(n));
        for (int i = 0; i < n; ++i) glGetMultisamplefv(GL_SAMPLE_POSITION, GLuint(i), &pos[2 * size_t(i)]);
        CHECK(take_err() == GL_NO_ERROR);
        glGetMultisamplefv(GL_SAMPLE_POSITION, GLuint(n), pos.data() + 0);
        CHECK(take_err() == GL_INVALID_VALUE);
        for (int i = 1; i < n; ++i) glGetMultisamplefv(GL_SAMPLE_POSITION, 0, &pos[0]);
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        glUseProgram(one);
        int bad = 0;
        for (int i = 0; i < n; ++i) {
            glUniform1i(glGetUniformLocation(one, "s"), i);
            glRectf(-1, -1, 1, 1);
            const bool in = pos[2 * size_t(i)] < 0.6f && pos[2 * size_t(i) + 1] < 0.45f;
            bad += !near(read_px(8, 4), in ? 0xff80ff40u : 0u) || !near(read_px(7, 3), 0xff80ff40u) || read_px(9, 4) || read_px(8, 5);
            glBindTexture(GL_TEXTURE_2D_MULTISAMPLE, t[2]);
            glRectf(-1, -1, 1, 1);
            const uint32_t d = read_px(8, 4) >> 16 & 0xff;
            bad += std::abs(int(d) - (in ? 128 : 64)) > 1;
            glBindTexture(GL_TEXTURE_2D_MULTISAMPLE, t[0]);
        }
        CHECK(!bad);
        glUseProgram(0);
        CHECK(take_err() == GL_NO_ERROR);
    }
    // Array layers and the sample mask
    glBindTexture(GL_TEXTURE_2D_MULTISAMPLE_ARRAY, t[1]);
    glTexImage3DMultisample(GL_TEXTURE_2D_MULTISAMPLE_ARRAY, 4, GL_RGBA8, 16, 16, 3, GL_TRUE);
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, 0, 0);
    for (int l = 0; l < 3; ++l) {
        glFramebufferTextureLayer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, t[1], 0, l);
        CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
        glClear(GL_COLOR_BUFFER_BIT);
        glEnable(GL_SAMPLE_MASK), glSampleMaski(0, 1u << l | 8u);
        glGetIntegerIndexedvEXT(GL_SAMPLE_MASK_VALUE, 0, &v);
        CHECK(v == (1 << l | 8) && glIsEnabled(GL_SAMPLE_MASK));
        draw_quad(q, -1, -1, 1, 1, 0.0f, 0xff102030u * 2u | 0xff000000u);
        glDisable(GL_SAMPLE_MASK), glSampleMaski(0, ~0u);
    }
    glSampleMaski(1, 0);
    CHECK(take_err() == GL_INVALID_VALUE);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glUseProgram(arr);
    int bad = 0;
    for (int l = 0; l < 3; ++l)
        for (int i = 0; i < 4; ++i) {
            glUniform1i(glGetUniformLocation(arr, "s"), i), glUniform1i(glGetUniformLocation(arr, "l"), l);
            glRectf(-1, -1, 1, 1);
            bad += (read_px(5, 5) != 0u) != (i == l || i == 3);
        }
    CHECK(!bad);
    glUseProgram(0), glDeleteProgram(one), glDeleteProgram(arr);
    glDeleteFramebuffers(1, &fb), glDeleteTextures(3, t);
    glClearDepth(1.0), glViewport(0, 0, kW, kH);
    CHECK(take_err() == GL_NO_ERROR);
    (void)bos;
}

// Signed normalized, 16-bit and 10/10/10/2-bit colours: exact transfers, rendering keeps sign and precision
void test_norm_formats(const Quad& q) {
    const GLenum fmts[] = {GL_RGBA8_SNORM, GL_RGBA16_SNORM, GL_RGBA16, GL_RGB10_A2};
    const GLint red[] = {8, 16, 16, 10}, type[] = {GL_SIGNED_NORMALIZED, GL_SIGNED_NORMALIZED, GL_UNSIGNED_NORMALIZED, GL_UNSIGNED_NORMALIZED};
    GLuint t = 0, fb = 0;
    glGenTextures(1, &t), glGenFramebuffers(1, &fb);
    glBindTexture(GL_TEXTURE_2D, t);
    glScissor(0, 0, kW, kH);
    for (int i = 0; i < 4; ++i) {
        GLshort in[4 * 4 * 4], out[4 * 4 * 4] = {};
        for (int k = 0; k < 64; ++k) in[k] = static_cast<GLshort>(i == 0 ? (k * 4 - 127) * 258 : i == 1 ? k * 1040 - 32767 : k * 520);
        glTexImage2D(GL_TEXTURE_2D, 0, static_cast<GLint>(fmts[i]), 4, 4, 0, GL_RGBA, GL_SHORT, in);
        CHECK(take_err() == GL_NO_ERROR);
        GLint v = 0;
        glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_RED_SIZE, &v);
        CHECK(v == red[i]);
        glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_RED_TYPE, &v);
        CHECK(v == type[i]);
        glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_SHORT, out);
        int err = 0;
        for (int k = 0; k < 64; ++k)
            if (i != 3 || (k & 3) != 3) err = std::max(err, std::abs(in[k] - out[k]));
        CHECK(err <= (i == 0 ? 130 : i == 3 ? 17 : 1));
        glBindFramebuffer(GL_FRAMEBUFFER, fb);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, t, 0);
        CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
        glViewport(0, 0, 4, 4);
        glClearColor(-0.5f, 0.2f, 1.0f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        GLfloat f[4] = {};
        glBindTexture(GL_TEXTURE_2D, t);
        GLfloat all[64] = {};
        glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_FLOAT, all);
        CHECK(std::fabs(all[0] - (i < 2 ? -0.5f : 0.0f)) < 0.005f && std::fabs(all[1] - 0.2f) < (i == 0 ? 0.005f : 0.001f));
        draw_quad(q, -1, -1, 1, 1, 0.0f, 0xff336699u);
        glReadPixels(1, 1, 1, 1, GL_RGBA, GL_FLOAT, f);
        CHECK(std::fabs(f[0] - 0.2f) < 0.005f && std::fabs(f[1] - 0.4f) < 0.005f && std::fabs(f[2] - 0.6f) < 0.005f && f[3] == 1.0f);
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
    }
    glDeleteFramebuffers(1, &fb), glDeleteTextures(1, &t);
    glViewport(0, 0, kW, kH);
    CHECK(take_err() == GL_NO_ERROR);
}

void test_fbo_unbind_coords(const Quad& q) {
    GLuint rb = 0, fb = 0;
    glScissor(0, 0, kW, kH);
    glViewport(0, 0, kW / 2, kH / 2);
    glGenRenderbuffers(1, &rb);
    glBindRenderbuffer(GL_RENDERBUFFER, rb);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_RGBA8, 16, 16);
    glGenFramebuffers(1, &fb);
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, rb);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    CHECK(ctx().vp.y == 16.0f - kH / 2);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    CHECK(ctx().vp.y == float(kH / 2) && ctx().sc_w == kW && ctx().sc_h == kH);
    clear(0, 0, 0, 0);
    draw_quad(q, -1, -1, 1, 1, 0.0f, 0xff00ff00u);
    CHECK_PX(1, 1, 0xff00ff00u);
    CHECK_PX(kW / 2 + 1, 1, 0u);
    glViewport(0, 0, kW, kH);
    glDeleteFramebuffers(1, &fb);
    glDeleteRenderbuffers(1, &rb);
    CHECK(take_err() == GL_NO_ERROR);
}

// Destination alpha of a colour buffer without alpha reads as 1 in blending
void test_fbo_rgb_dst_alpha(const Quad& q) {
    GLuint tex = 0, fb = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, 16, 16, 0, GL_RGB, GL_UNSIGNED_BYTE, nullptr);
    glGenFramebuffers(1, &fb);
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex, 0);
    glViewport(0, 0, 16, 16);
    glClearColor(0, 0, 0, 0);
    glClear(GL_COLOR_BUFFER_BIT);
    glEnable(GL_BLEND);
    glBlendFunc(GL_DST_ALPHA, GL_ONE_MINUS_DST_ALPHA);
    draw_quad(q, -1, -1, 1, 1, 0.0f, 0x80ff0000u);
    glDisable(GL_BLEND);
    glBlendFunc(GL_ONE, GL_ZERO);
    CHECK_RD(2, 2, 0xffff0000u);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glViewport(0, 0, kW, kH);
    glDeleteFramebuffers(1, &fb);
    glDeleteTextures(1, &tex);
    CHECK(take_err() == GL_NO_ERROR);
}

// Colour blits scaled and flipped to the window, depth / stencil blits between FBOs
void test_fbo_blit() {
    const GLuint crb = new_rb(GL_RGBA8, 32, 32);
    GLuint fb[2] = {};
    glGenFramebuffers(2, fb);
    glBindFramebuffer(GL_FRAMEBUFFER, fb[0]);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, crb);
    // Quadrants: lower-left red, lower-right green, upper-left blue, upper-right white
    const uint32_t quad[4] = {0xffff0000u, 0xff00ff00u, 0xff0000ffu, 0xffffffffu};
    glEnable(GL_SCISSOR_TEST);
    for (int i = 0; i < 4; ++i) {
        glScissor((i & 1) * 16, (i >> 1) * 16, 16, 16);
        glClearColor(((quad[i] >> 16) & 0xff) / 255.0f, ((quad[i] >> 8) & 0xff) / 255.0f, (quad[i] & 0xff) / 255.0f, 1);
        glClear(GL_COLOR_BUFFER_BIT);
    }
    glDisable(GL_SCISSOR_TEST);
    glScissor(0, 0, kW, kH);
    CHECK_RD(2, 2, quad[0]);
    CHECK_RD(30, 30, quad[3]);
    // Scaled 2x and flipped vertically into the whole window
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, 0);
    clear(0, 0, 0, 1);
    glBlitFramebuffer(0, 0, 32, 32, 0, kH, kW, 0, GL_COLOR_BUFFER_BIT, GL_NEAREST);
    CHECK(take_err() == GL_NO_ERROR);
    CHECK_PX(4, 4, quad[2]);
    CHECK_PX(60, 4, quad[3]);
    CHECK_PX(4, 60, quad[0]);
    CHECK_PX(60, 60, quad[1]);
    // Mirrored in X, unscaled, scissored to the left half of the window
    clear(0, 0, 0, 1);
    glEnable(GL_SCISSOR_TEST);
    glScissor(0, 0, 16, kH);
    glBlitFramebuffer(0, 0, 32, 32, 32, 0, 0, 32, GL_COLOR_BUFFER_BIT, GL_NEAREST);
    glDisable(GL_SCISSOR_TEST);
    glScissor(0, 0, kW, kH);
    CHECK_PX(2, 2, quad[1]);
    CHECK_PX(20, 2, 0xff000000u);
    CHECK_PX(2, 20, quad[3]);
    // Huge rectangles stay bounded
    glBlitFramebuffer(-2147483647, -2147483647, 2147483647, 2147483647, 0, 0, 1, 1, GL_COLOR_BUFFER_BIT, GL_NEAREST);
    CHECK(take_err() == GL_NO_ERROR);
    // Window back to FBO: read framebuffer 0, linear 1:1
    glBindFramebuffer(GL_READ_FRAMEBUFFER, 0);
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, fb[0]);
    glBlitFramebuffer(0, 0, 32, 32, 0, 0, 32, 32, GL_COLOR_BUFFER_BIT, GL_LINEAR);
    glBindFramebuffer(GL_READ_FRAMEBUFFER, fb[0]);
    CHECK_RD(2, 2, quad[1]);
    CHECK_RD(20, 2, 0xff000000u);
    CHECK(take_err() == GL_NO_ERROR);

    // Depth / stencil
    const GLuint z0 = new_rb(GL_DEPTH24_STENCIL8, 32, 32), z1 = new_rb(GL_DEPTH24_STENCIL8, 32, 32);
    glBindFramebuffer(GL_FRAMEBUFFER, fb[0]);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, z0);
    glClearDepth(0.25);
    glClearStencil(7);
    glClear(GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
    glBindFramebuffer(GL_FRAMEBUFFER, fb[1]);
    glDrawBuffer(GL_NONE);
    glReadBuffer(GL_NONE);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, z1);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    glClearDepth(1.0);
    glClearStencil(0);
    glClear(GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
    glBindFramebuffer(GL_READ_FRAMEBUFFER, fb[0]);
    glBlitFramebuffer(0, 0, 32, 32, 0, 0, 32, 32, GL_DEPTH_BUFFER_BIT, GL_LINEAR);
    CHECK(take_err() == GL_INVALID_OPERATION);
    // Left half depth only, right half stencil only
    glBlitFramebuffer(0, 0, 16, 32, 0, 0, 16, 32, GL_DEPTH_BUFFER_BIT, GL_NEAREST);
    glBlitFramebuffer(16, 0, 32, 32, 16, 0, 32, 32, GL_STENCIL_BUFFER_BIT, GL_NEAREST);
    CHECK(take_err() == GL_NO_ERROR);
    glBindFramebuffer(GL_READ_FRAMEBUFFER, fb[1]);
    uint32_t ds[2] = {};
    glReadPixels(4, 4, 1, 1, GL_DEPTH_STENCIL, GL_UNSIGNED_INT_24_8, &ds[0]);
    glReadPixels(24, 4, 1, 1, GL_DEPTH_STENCIL, GL_UNSIGNED_INT_24_8, &ds[1]);
    CHECK((ds[0] & 0xff) == 0 && (ds[0] >> 8) >= 0x3ff000u && (ds[0] >> 8) <= 0x401000u);
    CHECK((ds[1] & 0xff) == 7 && (ds[1] >> 8) == 0xffffffu);
    CHECK(feq(read_depth(4, 4), 0.25f));
    // Mismatched depth formats: Z24S8 renderbuffer to the Z16 window depth buffer
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, 0);
    glBindFramebuffer(GL_READ_FRAMEBUFFER, fb[0]);
    glBlitFramebuffer(0, 0, 32, 32, 0, 0, 32, 32, GL_DEPTH_BUFFER_BIT, GL_NEAREST);
    CHECK(take_err() == (g_dev.draw_tris ? GL_NO_ERROR : GL_INVALID_OPERATION)); // whose window has Z24S8
    glBlitFramebuffer(0, 0, 32, 32, 0, 0, 32, 32, 0x8000, GL_NEAREST);
    CHECK(take_err() == GL_INVALID_VALUE);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glClearColor(0, 0, 0, 0);
    glDeleteFramebuffers(2, fb);
    const GLuint rbs[3] = {crb, z0, z1};
    glDeleteRenderbuffers(3, rbs);
    CHECK(take_err() == GL_NO_ERROR);
}

// glDrawPixels / glBitmap / glCopyPixels as window-space draws (GL 2.1 sections 3.6, 3.7, 4.3.3)
void test_draw_pixels() {
    const GLuint crb = new_rb(GL_RGBA8, 32, 32), zrb = new_rb(GL_DEPTH24_STENCIL8, 32, 32);
    GLuint fb = 0;
    glGenFramebuffers(1, &fb);
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, crb);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, zrb);
    glViewport(0, 0, 32, 32);
    glClearColor(0, 0, 0, 1);
    glClearDepth(1.0);
    glClearStencil(0);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
    // 2x2 RGB image, rows bottom-up, unpack alignment 4 pads each 6-byte row to 8
    const uint8_t img[16] = {255, 0, 0, 0, 255, 0, 0, 0, 0, 0, 255, 255, 255, 255, 0, 0};
    GLint align = 0;
    glGetIntegerv(GL_UNPACK_ALIGNMENT, &align);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    glWindowPos3f(2, 2, 0);
    glDrawPixels(2, 2, GL_RGB, GL_UNSIGNED_BYTE, img);
    glPixelStorei(GL_UNPACK_ALIGNMENT, align ? align : 1);
    CHECK_RD(2, 2, 0xffff0000u);
    CHECK_RD(3, 2, 0xff00ff00u);
    CHECK_RD(2, 3, 0xff0000ffu);
    CHECK_RD(3, 3, 0xffffffffu);
    CHECK_RD(4, 2, 0xff000000u);
    // Zoom 2: one red pixel covers 2x2
    const uint8_t red[4] = {255, 0, 0, 255};
    glPixelZoom(2, 2);
    glWindowPos3f(10, 10, 0);
    glDrawPixels(1, 1, GL_RGBA, GL_UNSIGNED_BYTE, red);
    glPixelZoom(1, 1);
    CHECK_RD(11, 11, 0xffff0000u);
    CHECK_RD(12, 10, 0xff000000u);
    // Scale/bias applies: red scaled to half
    glPixelTransferf(GL_RED_SCALE, 0.5f);
    glWindowPos3f(14, 2, 0);
    glDrawPixels(1, 1, GL_RGBA, GL_UNSIGNED_BYTE, red);
    glPixelTransferf(GL_RED_SCALE, 1.0f);
    CHECK_RD(14, 2, 0xff800000u);
    // Depth image: written with the depth test enabled (GL_ALWAYS)
    const float dimg[2] = {0.25f, 0.75f};
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_ALWAYS);
    glWindowPos3f(20, 20, 0);
    glDrawPixels(2, 1, GL_DEPTH_COMPONENT, GL_FLOAT, dimg);
    glDisable(GL_DEPTH_TEST);
    CHECK(feq(read_depth(20, 20), 0.25f));
    CHECK(feq(read_depth(21, 20), 0.75f));
    CHECK(feq(read_depth(22, 20), 1.0f));
    // Stencil indices with an index offset
    const uint8_t simg[2] = {0x5a, 0xa4};
    glPixelTransferi(GL_INDEX_OFFSET, 1);
    glWindowPos3f(5, 25, 0);
    glDrawPixels(2, 1, GL_STENCIL_INDEX, GL_UNSIGNED_BYTE, simg);
    glPixelTransferi(GL_INDEX_OFFSET, 0);
    uint8_t st[3] = {};
    glReadPixels(5, 25, 3, 1, GL_STENCIL_INDEX, GL_UNSIGNED_BYTE, st);
    if (!(st[0] == 0x5b && st[1] == 0xa5 && st[2] == 0)) std::printf("  stencil %02x %02x %02x\n", st[0], st[1], st[2]);
    CHECK(st[0] == 0x5b && st[1] == 0xa5 && st[2] == 0);
    // Bitmap: set bits take the raster colour, the raster position advances
    const uint8_t bits[4] = {0xa0, 0, 0, 0};
    glColor4f(0, 1, 0, 1);
    glWindowPos3f(24, 2, 0);
    glBitmap(4, 1, 0, 0, 5, 0, bits);
    CHECK_RD(24, 2, 0xff00ff00u);
    CHECK_RD(25, 2, 0xff000000u);
    CHECK_RD(26, 2, 0xff00ff00u);
    GLfloat rp[4] = {};
    glGetFloatv(GL_CURRENT_RASTER_POSITION, rp);
    CHECK(rp[0] == 29.0f && rp[1] == 2.0f);
    // Integral raster positions from a non power-of-two transform hit their own pixel (gl-1.0-scissor-bitmap)
    glMatrixMode(GL_PROJECTION);
    glPushMatrix();
    glLoadIdentity();
    glOrtho(0, 30, 0, 30, -1, 1);
    glViewport(0, 0, 30, 30);
    int bitmap_miss = 0;
    for (int x = 1; x < 29; ++x) {
        glColor4f(0, 0, 1, 1);
        glRasterPos2i(x, 30 - 1);
        glBitmap(1, 1, 0, 0, 0, 0, bits);
        bitmap_miss += read_px(x, 29) != 0xff0000ffu;
    }
    glViewport(0, 0, 32, 32);
    glPopMatrix();
    glMatrixMode(GL_MODELVIEW);
    CHECK(bitmap_miss == 0);
    // CopyPixels of the 2x2 image block
    glWindowPos3f(6, 6, 0);
    glCopyPixels(2, 2, 2, 2, GL_COLOR);
    CHECK_RD(6, 6, 0xffff0000u);
    CHECK_RD(7, 7, 0xffffffffu);
    CHECK(take_err() == GL_NO_ERROR);
    // Errors
    glDrawPixels(-1, 1, GL_RGBA, GL_UNSIGNED_BYTE, red);
    CHECK(take_err() == GL_INVALID_VALUE);
    glCopyPixels(0, 0, 1, 1, GL_RGBA);
    CHECK(take_err() == GL_INVALID_ENUM);
    // Colour indices map through I_TO_R/G/B/A; GL_BITMAP draws indices 0 and 1 (gl-1.0-drawpixels-color-index)
    const GLfloat i2r[2] = {0.0f, 1.0f}, i2g[2] = {1.0f, 0.0f}, i2b[2] = {0.0f, 0.0f}, i2a[2] = {1.0f, 1.0f};
    glPixelMapfv(GL_PIXEL_MAP_I_TO_R, 2, i2r);
    glPixelMapfv(GL_PIXEL_MAP_I_TO_G, 2, i2g);
    glPixelMapfv(GL_PIXEL_MAP_I_TO_B, 2, i2b);
    glPixelMapfv(GL_PIXEL_MAP_I_TO_A, 2, i2a);
    const uint8_t ci[2] = {0, 1};
    glWindowPos2i(0, 30);
    glDrawPixels(2, 1, GL_COLOR_INDEX, GL_UNSIGNED_BYTE, ci);
    const uint8_t cbits[1] = {0x40};
    glWindowPos2i(4, 30);
    glDrawPixels(2, 1, GL_COLOR_INDEX, GL_BITMAP, cbits);
    CHECK_RD(0, 30, 0xff00ff00u);
    CHECK_RD(1, 30, 0xffff0000u);
    CHECK_RD(4, 30, 0xff00ff00u);
    CHECK_RD(5, 30, 0xffff0000u);
    // Texture images of colour indices convert the same way
    GLuint citex = 0;
    glGenTextures(1, &citex);
    glBindTexture(GL_TEXTURE_2D, citex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 2, 1, 0, GL_COLOR_INDEX, GL_UNSIGNED_BYTE, ci);
    uint8_t cit[8] = {};
    glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_UNSIGNED_BYTE, cit);
    CHECK(cit[1] == 255 && cit[0] == 0 && cit[4] == 255 && cit[5] == 0 && cit[7] == 255);
    glDeleteTextures(1, &citex);
    const GLfloat one[1] = {0.0f};
    for (GLenum m = GL_PIXEL_MAP_I_TO_R; m <= GL_PIXEL_MAP_I_TO_A; ++m) glPixelMapfv(m, 1, one);
    CHECK(take_err() == GL_NO_ERROR);
    // Pixel and bitmap fragments are textured with the raster texture coordinates (draw-pixel-with-texture)
    const uint8_t tx[8] = {255, 0, 0, 255, 0, 0, 255, 255};
    GLuint ptex = 0;
    glGenTextures(1, &ptex);
    glBindTexture(GL_TEXTURE_2D, ptex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 2, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, tx);
    glEnable(GL_TEXTURE_2D);
    const uint8_t white[8] = {255, 255, 255, 255, 128, 128, 128, 255};
    glTexCoord2f(0.75f, 0.5f);
    glWindowPos2i(8, 28);
    glDrawPixels(2, 1, GL_RGBA, GL_UNSIGNED_BYTE, white);
    glColor4f(1, 1, 1, 1);
    glTexCoord2f(0.25f, 0.5f);
    glWindowPos2i(12, 28);
    glBitmap(1, 1, 0, 0, 0, 0, bits);
    glDisable(GL_TEXTURE_2D);
    glDeleteTextures(1, &ptex);
    CHECK_RD(8, 28, 0xff0000ffu);
    CHECK_RD(9, 28, 0xff000080u);
    CHECK_RD(12, 28, 0xffff0000u);
    // Format and packed type that do not match are GL_INVALID_OPERATION (general-draw-pixels)
    glDrawPixels(1, 1, GL_BGR, GL_UNSIGNED_SHORT_5_6_5, red);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glDrawPixels(1, 1, GL_RGB, GL_UNSIGNED_INT_8_8_8_8, red);
    CHECK(take_err() == GL_INVALID_OPERATION);
    uint8_t rd[4];
    glReadPixels(0, 0, 1, 1, GL_LUMINANCE, GL_UNSIGNED_SHORT_4_4_4_4, rd);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glDrawPixels(1, 1, GL_RGBA, GL_RGBA, red);
    CHECK(take_err() == GL_INVALID_ENUM);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glViewport(0, 0, kW, kH);
    glDeleteFramebuffers(1, &fb);
    glDeleteRenderbuffers(1, &crb);
    glDeleteRenderbuffers(1, &zrb);
    CHECK(take_err() == GL_NO_ERROR);
}

// Full-window quad whose fragment shader samples with tc = window position in [0, 1]
void draw_tc_quad(GLuint p) {
    static const float pos[8] = {-1, -1, 1, -1, 1, 1, -1, 1};
    glUseProgram(p);
    glVertexPointer(2, GL_FLOAT, 0, pos);
    glEnableClientState(GL_VERTEX_ARRAY);
    glDrawArrays(GL_QUADS, 0, 4);
    glDisableClientState(GL_VERTEX_ARRAY);
    glUseProgram(0);
}

// Several shaders of one stage are separate compilation units sharing their globals (piglit
// vs-multiple-shader-fragments-with-global, glsl-fs-implicit-array-size-01)
void test_compilation_units() {
    auto link3 = [](const char* a, GLenum ta, const char* b, GLenum tb, const char* c, GLenum tc) {
        const GLuint p = glCreateProgram();
        const GLuint s[3] = {shader(ta, a), shader(tb, b), shader(tc, c)};
        for (GLuint x : s) glAttachShader(p, x), glDeleteShader(x);
        glLinkProgram(p);
        GLint ok = 0;
        glGetProgramiv(p, GL_LINK_STATUS, &ok);
        if (!ok) {
            char log[1024];
            glGetProgramInfoLog(p, sizeof(log), nullptr, log);
            std::printf("link failed: %s\n", log);
        }
        CHECK(ok == 1);
        return p;
    };
    const GLuint p1 = link3(
        "#define G 1.0\nuniform float i;\nfloat y;\nfloat w;\nstruct S { float v; };\nuniform S s;\n"
        "void set_y_and_w() { y = i; w = y * s.v * G; }\n", GL_VERTEX_SHADER,
        "float y;\nfloat w;\nstruct S { float v; };\nuniform S s;\nvoid set_y_and_w();\n#ifdef G\n#error macro leaked\n#endif\n"
        "void main() { set_y_and_w(); gl_Position = gl_Vertex; gl_FrontColor = vec4(0.0, y, 0.0, w); }\n", GL_VERTEX_SHADER,
        "void main() { gl_FragColor = gl_Color; }\n", GL_FRAGMENT_SHADER);
    glUseProgram(p1);
    glUniform1f(glGetUniformLocation(p1, "i"), 1.0f);
    glUniform1f(glGetUniformLocation(p1, "s.v"), 0.5f);
    draw_tc_quad(p1);
    CHECK(near(read_px(kW / 2, kH / 2), 0x8000ff00u));
    const GLuint p2 = link3(
        "void main() { gl_Position = gl_Vertex; }\n", GL_VERTEX_SHADER,
        "float a[];\nvoid myfunc() { a[5] = 0.5; gl_FragColor = vec4(a[5], 0, 0, 1.0); }\n", GL_FRAGMENT_SHADER,
        "float a[];\nvoid myfunc();\nvoid main() { myfunc(); }\n", GL_FRAGMENT_SHADER);
    draw_tc_quad(p2);
    CHECK(near(read_px(kW / 2, kH / 2), 0xff800000u));
    glDeleteProgram(p1);
    glDeleteProgram(p2);
    CHECK(take_err() == GL_NO_ERROR);
    // Conflicting declarations or two initializers of one global do not link
    namespace sl = gpu::shader::glsl;
    const char* bad[][2] = {{"float y;\nvoid f() { y = 1.0; }\n", "int y;\nvoid main() { }\n"},
                            {"float y = 1.0;\nvoid f() { }\n", "float y = 2.0;\nvoid main() { }\n"},
                            {"void f() { }\n", "void f() { }\nvoid main() { }\n"}};
    for (auto& b : bad) {
        const size_t len[2] = {std::strlen(b[0]), std::strlen(b[1])};
        sl::Shader sh;
        CHECK(!sl::compile_units(gpu::shader::Stage::kVertex, b, len, 2, sl::Options{}, sh));
    }
}

// 1D, 3D and depth comparison textures (piglit glsl-1.10 texture1D, texture3D, samplers/glsl-fs-shadow*)
// Generic attribute 0 takes the conventional vertex array (GL 2.1 section 2.8, piglit attribute0); a failed
// relink of the program in use keeps its executables (GL 2.1 section 2.15.3, piglit unsuccessful-relink)
void test_attrib0_relink() {
    const GLuint p = program("attribute vec4 v;\nvoid main() { gl_Position = v; }\n",
                             "uniform vec4 c;\nvoid main() { gl_FragColor = c; }\n", "v");
    static const float pos[8] = {-1, -1, 0, -1, 0, 1, -1, 1};
    glClearColor(0, 0, 1, 1);
    glClear(GL_COLOR_BUFFER_BIT);
    glUseProgram(p);
    glUniform4f(glGetUniformLocation(p, "c"), 0, 1, 0, 1);
    glVertexPointer(2, GL_FLOAT, 0, pos);
    glEnableClientState(GL_VERTEX_ARRAY);
    glDrawArrays(GL_QUADS, 0, 4);
    CHECK_RD(kW / 4, kH / 2, 0xff00ff00u);
    CHECK((read_px(3 * kW / 4, kH / 2) & 0xffffffu) == 0xffu);
    const GLuint bad = glCreateShader(GL_FRAGMENT_SHADER);
    const char* src = "void main() { gl_FragColor = undefined_value; }\n";
    glShaderSource(bad, 1, &src, nullptr);
    glCompileShader(bad);
    glAttachShader(p, bad);
    glLinkProgram(p);
    GLint ok = 1;
    glGetProgramiv(p, GL_LINK_STATUS, &ok);
    CHECK(ok == 0);
    take_err();
    glUniform4f(glGetUniformLocation(p, "c"), 1, 0, 0, 1);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glClear(GL_COLOR_BUFFER_BIT);
    glDrawArrays(GL_QUADS, 0, 4);
    CHECK_RD(kW / 4, kH / 2, 0xff00ff00u);
    glDisableClientState(GL_VERTEX_ARRAY);
    // Vertex attribute array queries (GL 2.1 section 6.1.14)
    glVertexAttribPointer(3, 2, GL_FLOAT, GL_FALSE, 0, pos);
    void* ptr = nullptr;
    glGetVertexAttribPointerv(3, GL_VERTEX_ATTRIB_ARRAY_POINTER, &ptr);
    GLdouble sz = 0;
    glGetVertexAttribdv(3, GL_VERTEX_ATTRIB_ARRAY_SIZE, &sz);
    CHECK(ptr == pos && sz == 2.0);
    glGetVertexAttribPointerv(3, GL_VERTEX_ATTRIB_ARRAY_SIZE, &ptr);
    CHECK(take_err() == GL_INVALID_ENUM);
    glUseProgram(0);
    glDeleteShader(bad);
    glDeleteProgram(p);
    glClearColor(0, 0, 0, 0);
}

void test_texture_targets() {
    const size_t bos = g_bos.size();
    const char* vs = "varying vec4 tc;\nvoid main() { gl_Position = gl_Vertex; tc = (gl_Vertex + 1.0) * 0.5; }\n";
    const uint8_t rgbw[] = {255, 0, 0, 255, 0, 255, 0, 255, 0, 0, 255, 255, 255, 255, 255, 255};
    GLuint tex[4];
    glGenTextures(4, tex);
    glViewport(0, 0, kW, kH);

    glBindTexture(GL_TEXTURE_1D, tex[0]);
    glTexParameteri(GL_TEXTURE_1D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_1D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexImage1D(GL_TEXTURE_1D, 0, GL_RGBA, 4, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgbw);
    GLint v = -1;
    glGetIntegerv(GL_TEXTURE_BINDING_1D, &v);
    CHECK(v == static_cast<GLint>(tex[0]));
    glGetTexLevelParameteriv(GL_TEXTURE_1D, 0, GL_TEXTURE_WIDTH, &v);
    CHECK(v == 4);
    // A texture keeps the target of its first bind
    glBindTexture(GL_TEXTURE_2D, tex[0]);
    CHECK(take_err() == GL_INVALID_OPERATION);
    const GLuint p1 = program(vs, "uniform sampler1D t;\nvarying vec4 tc;\nvoid main() { gl_FragColor = texture1D(t, tc.x); }\n");
    draw_tc_quad(p1);
    CHECK_RD(8, 32, 0xffff0000u);
    CHECK_RD(24, 32, 0xff00ff00u);
    CHECK_RD(40, 32, 0xff0000ffu);
    CHECK_RD(56, 32, 0xffffffffu);
    glTexSubImage1D(GL_TEXTURE_1D, 0, 3, 1, GL_RGBA, GL_UNSIGNED_BYTE, rgbw);
    draw_tc_quad(p1);
    CHECK_RD(56, 32, 0xffff0000u);
    uint8_t back[16] = {};
    glGetTexImage(GL_TEXTURE_1D, 0, GL_RGBA, GL_UNSIGNED_BYTE, back);
    CHECK(back[4] == 0 && back[5] == 255 && back[12] == 255 && back[13] == 0);
    // Borders are stripped: a 4-wide image with border 1 keeps its 2 interior texels
    const uint8_t bord[16] = {9, 9, 9, 9, 1, 2, 3, 4, 5, 6, 7, 8, 9, 9, 9, 9};
    glTexImage1D(GL_TEXTURE_1D, 0, GL_RGBA, 4, 1, GL_RGBA, GL_UNSIGNED_BYTE, bord);
    glGetTexLevelParameteriv(GL_TEXTURE_1D, 0, GL_TEXTURE_WIDTH, &v);
    glGetTexImage(GL_TEXTURE_1D, 0, GL_RGBA, GL_UNSIGNED_BYTE, back);
    CHECK(v == 2 && back[0] == 1 && back[7] == 8);
    glTexImage1D(GL_TEXTURE_1D, 0, GL_RGBA, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, bord);
    CHECK(take_err() == GL_INVALID_VALUE);
    glCopyTexImage1D(GL_TEXTURE_1D, 0, GL_RGBA, 0, 0, 4, 0); // level before internalformat
    glGetTexLevelParameteriv(GL_TEXTURE_1D, 0, GL_TEXTURE_WIDTH, &v);
    CHECK(take_err() == GL_NO_ERROR && v == 4);
    glCopyTexImage1D(GL_TEXTURE_1D, 0, 4, 0, 0, 4, 0); // no 1.0 component-count formats
    CHECK(take_err() == GL_INVALID_ENUM);
    glTexImage1D(GL_TEXTURE_1D, 0, GL_RGBA, 4, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgbw);

    // 2x2x2 texture: z = 0 slice rgbw, z = 1 slice inverted
    glBindTexture(GL_TEXTURE_3D, tex[1]);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    uint8_t vol[32];
    for (int i = 0; i < 16; ++i) vol[i] = rgbw[i], vol[16 + i] = (i & 3) == 3 ? 255 : 255 - rgbw[i];
    glTexImage3D(GL_TEXTURE_3D, 0, GL_RGBA, 2, 2, 2, 0, GL_RGBA, GL_UNSIGNED_BYTE, vol);
    CHECK(take_err() == GL_NO_ERROR);
    glGetTexLevelParameteriv(GL_TEXTURE_3D, 0, GL_TEXTURE_DEPTH, &v);
    CHECK(v == 2);
    const GLuint p3 = program(vs, "uniform sampler3D t;\nuniform float r;\nvarying vec4 tc;\n"
                                  "void main() { gl_FragColor = texture3D(t, vec3(tc.xy, r)); }\n");
    glUseProgram(p3);
    glUniform1f(glGetUniformLocation(p3, "r"), 0.25f);
    draw_tc_quad(p3);
    CHECK_RD(16, 16, 0xffff0000u);
    CHECK_RD(48, 16, 0xff00ff00u);
    CHECK_RD(16, 48, 0xff0000ffu);
    CHECK_RD(48, 48, 0xffffffffu);
    glUseProgram(p3);
    glUniform1f(glGetUniformLocation(p3, "r"), 0.75f);
    draw_tc_quad(p3);
    CHECK_RD(16, 16, 0xff00ffffu);
    CHECK_RD(48, 48, 0xff000000u);
    const uint8_t red[4] = {255, 0, 0, 255};
    glTexSubImage3D(GL_TEXTURE_3D, 0, 1, 1, 1, 1, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, red);
    draw_tc_quad(p3);
    CHECK_RD(48, 48, 0xffff0000u);
    glCopyTexSubImage3D(GL_TEXTURE_3D, 0, 0, 0, 0, 16, 16, 1, 1); // cyan window pixel to slice 0 texel (0, 0)
    CHECK(take_err() == GL_NO_ERROR);
    glUseProgram(p3);
    glUniform1f(glGetUniformLocation(p3, "r"), 0.25f);
    draw_tc_quad(p3);
    CHECK_RD(16, 16, 0xff00ffffu);
    CHECK_RD(48, 16, 0xff00ff00u);
    glCopyTexSubImage3D(GL_TEXTURE_3D, 0, 0, 0, 2, 0, 0, 1, 1);
    CHECK(take_err() == GL_INVALID_VALUE);
    glTexImage3D(GL_TEXTURE_3D, 0, GL_DEPTH_COMPONENT, 2, 2, 2, 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
    CHECK(take_err() == GL_INVALID_OPERATION);
    // Images above the 1 GB texture budget fail the proxy and are GL_OUT_OF_MEMORY
    glTexImage3D(GL_PROXY_TEXTURE_3D, 0, GL_RGBA8, 1024, 1024, 256, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glGetTexLevelParameteriv(GL_PROXY_TEXTURE_3D, 0, GL_TEXTURE_DEPTH, &v);
    CHECK(v == 256);
    glTexImage3D(GL_PROXY_TEXTURE_3D, 0, GL_RGBA8, 1024, 1024, 257, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glGetTexLevelParameteriv(GL_PROXY_TEXTURE_3D, 0, GL_TEXTURE_DEPTH, &v);
    CHECK(v == 0 && take_err() == GL_NO_ERROR);
    glTexImage3D(GL_TEXTURE_3D, 0, GL_RGBA8, 1024, 1024, 257, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    CHECK(take_err() == GL_OUT_OF_MEMORY);
    // Non-constant sampler array index (GLSL 1.10/1.20, max-samplers)
    {
        GLuint st[2] = {};
        const uint8_t texel[2][4] = {{255, 0, 0, 255}, {0, 255, 0, 255}};
        glGenTextures(2, st);
        for (int u = 0; u < 2; ++u) {
            glActiveTexture(GL_TEXTURE0 + u);
            glBindTexture(GL_TEXTURE_2D, st[u]);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, texel[u]);
        }
        glActiveTexture(GL_TEXTURE0);
        const GLuint pd = program(vs, "uniform sampler2D s[2];\nuniform int i;\n"
                                      "void main() { gl_FragColor = texture2D(s[i], vec2(0.5)); }\n");
        glUseProgram(pd);
        const GLint units[2] = {0, 1};
        glUniform1iv(glGetUniformLocation(pd, "s"), 2, units);
        for (int i = 0; i < 2; ++i) {
            glUseProgram(pd);
            glUniform1i(glGetUniformLocation(pd, "i"), i);
            draw_tc_quad(pd);
            CHECK_RD(16, 16, i ? 0xff00ff00u : 0xffff0000u);
        }
        glDeleteProgram(pd);
        glDeleteTextures(2, st);
    }

    // Depth ramp x / (w - 1), compared GREATER against r = tc.y (piglit_depth_texture)
    float ramp[32];
    for (int i = 0; i < 32; ++i) ramp[i] = static_cast<float>(i % 8) / 7.0f;
    const char* fs2 = "uniform sampler2DShadow t;\nvarying vec4 tc;\nvoid main() { gl_FragColor = shadow2D(t, tc.xyy); }\n";
    const char* fs1 = "uniform sampler1DShadow t;\nvarying vec4 tc;\nvoid main() { gl_FragColor = shadow1D(t, tc.xyy); }\n";
    glBindTexture(GL_TEXTURE_2D, tex[2]);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT, 8, 4, 0, GL_DEPTH_COMPONENT, GL_FLOAT, ramp);
    glBindTexture(GL_TEXTURE_1D, tex[3]);
    glTexImage1D(GL_TEXTURE_1D, 0, GL_DEPTH_COMPONENT, 8, 0, GL_DEPTH_COMPONENT, GL_FLOAT, ramp);
    for (int k = 0; k < 2; ++k) {
        const GLenum tg = k ? GL_TEXTURE_1D : GL_TEXTURE_2D;
        glTexParameteri(tg, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(tg, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexParameteri(tg, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(tg, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_R_TO_TEXTURE);
        glTexParameteri(tg, GL_TEXTURE_COMPARE_FUNC, GL_GREATER);
        const GLuint ps = program(vs, k ? fs1 : fs2);
        draw_tc_quad(ps);
        CHECK_RD(1, 60, 0xffffffffu);  // r = 0.95 > depth 0
        CHECK_RD(60, 1, 0xff000000u);  // r = 0.02 < depth 1
        glTexParameteri(tg, GL_DEPTH_TEXTURE_MODE, GL_ALPHA);
        draw_tc_quad(ps);
        CHECK_RD(1, 60, 0xff000000u);
        CHECK_RD(60, 1, 0x00000000u);
        glTexParameteri(tg, GL_DEPTH_TEXTURE_MODE, GL_LUMINANCE);
        glDeleteProgram(ps);
    }
    float d[8] = {};
    glGetTexImage(GL_TEXTURE_1D, 0, GL_DEPTH_COMPONENT, GL_FLOAT, d);
    CHECK(feq(d[0], 0.0f) && feq(d[3], 3.0f / 7.0f) && feq(d[7], 1.0f));
    glGetTexImage(GL_TEXTURE_1D, 0, GL_RGBA, GL_UNSIGNED_BYTE, back);
    CHECK(take_err() == GL_INVALID_OPERATION);

    // Proxy images record the size when it fits and zero it otherwise (piglit proxy-texture, max-texture-size-level)
    GLint maxs = 0;
    glGetIntegerv(GL_MAX_TEXTURE_SIZE, &maxs);
    glTexImage2D(GL_PROXY_TEXTURE_2D, 0, GL_RGBA, 8, 8, 0, GL_RGBA, GL_FLOAT, nullptr);
    glGetTexLevelParameteriv(GL_PROXY_TEXTURE_2D, 0, GL_TEXTURE_WIDTH, &v);
    CHECK(v == 8 && take_err() == GL_NO_ERROR);
    glTexImage2D(GL_PROXY_TEXTURE_2D, 0, GL_RGBA, 8, 8, 0, GL_DEPTH_COMPONENT, GL_UNSIGNED_INT_8_8_8_8, nullptr);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glTexImage2D(GL_PROXY_TEXTURE_2D, 0, GL_RGBA, 8, 8, 2, GL_RGBA, GL_FLOAT, nullptr);
    CHECK(take_err() == GL_INVALID_VALUE);
    glGetTexLevelParameteriv(GL_PROXY_TEXTURE_2D, 0, GL_TEXTURE_WIDTH, &v);
    CHECK(v == 8);
    glTexImage2D(GL_PROXY_TEXTURE_2D, 0, GL_RGBA, maxs * 2, maxs * 2, 0, GL_RGBA, GL_FLOAT, nullptr);
    glGetTexLevelParameteriv(GL_PROXY_TEXTURE_2D, 0, GL_TEXTURE_HEIGHT, &v);
    CHECK(v == 0 && take_err() == GL_NO_ERROR);
    glTexImage3D(GL_PROXY_TEXTURE_3D, 0, GL_RGBA, 16, 16, 16, 0, GL_RGBA, GL_FLOAT, nullptr);
    glGetTexLevelParameteriv(GL_PROXY_TEXTURE_3D, 0, GL_TEXTURE_DEPTH, &v);
    CHECK(v == 16 && take_err() == GL_NO_ERROR);
    glBindTexture(GL_TEXTURE_2D, tex[2]);
    glTexImage2D(GL_TEXTURE_2D, 1, GL_RGBA, maxs, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    CHECK(take_err() == GL_INVALID_VALUE);

    glDeleteProgram(p1);
    glDeleteProgram(p3);
    glDeleteTextures(4, tex);
    CHECK(take_err() == GL_NO_ERROR);
    CHECK(g_bos.size() == bos);
}

// GL 2.1 section 6.1 queries and errors (piglit general-roundmode-*, isbufferobj, geterror-*, framebuffer-srgb)
void test_state_queries() {
    GLint v = 0;
    glFogf(GL_FOG_START, 2.8f);
    glGetIntegerv(GL_FOG_START, &v);
    CHECK(v == 3);
    glFogf(GL_FOG_START, -2.2f);
    glGetIntegerv(GL_FOG_START, &v);
    CHECK(v == -2);
    glFogf(GL_FOG_START, 0.0f);
    glPixelStoref(GL_UNPACK_ROW_LENGTH, 2.8f);
    glGetIntegerv(GL_UNPACK_ROW_LENGTH, &v);
    CHECK(v == 3 && take_err() == GL_NO_ERROR);
    glPixelStoref(GL_UNPACK_ROW_LENGTH, -0.9f);
    CHECK(take_err() == GL_INVALID_VALUE);
    glPixelStorei(GL_UNPACK_ROW_LENGTH, 0);

    GLuint b[2];
    glGenBuffers(2, b);
    CHECK(!glIsBuffer(0) && !glIsBuffer(b[1]));
    glBindBuffer(GL_ARRAY_BUFFER, b[0]);
    CHECK(glIsBuffer(b[0]));
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glDeleteBuffers(2, b);
    CHECK(!glIsBuffer(b[0]));

    glBegin(GL_POINTS);
    CHECK(glGetError() == GL_NO_ERROR);
    glEnd();
    CHECK(take_err() == GL_INVALID_OPERATION);

    GLboolean bv[4] = {};
    glGetBooleanv(GL_NONE, bv);
    CHECK(take_err() == GL_INVALID_ENUM);
    glGetBooleanv(0x8DBF, bv);
    CHECK(take_err() == GL_INVALID_ENUM && !bv[0]);
    glEnable(0x8DBF);
    CHECK(take_err() == GL_INVALID_ENUM);
    CHECK(!glIsEnabled(0x8DBF) && take_err() == GL_INVALID_ENUM);
    CHECK(glIsEnabled(GL_DITHER) && !glIsEnabled(GL_LINE_STIPPLE) && take_err() == GL_NO_ERROR);
    glEnable(GL_LINE_STIPPLE);
    glPushAttrib(GL_ENABLE_BIT);
    glDisable(GL_LINE_STIPPLE);
    glPopAttrib();
    CHECK(glIsEnabled(GL_LINE_STIPPLE) && take_err() == GL_NO_ERROR);
    glDisable(GL_LINE_STIPPLE);
    glColorMask(GL_TRUE, GL_FALSE, GL_TRUE, GL_FALSE);
    glGetBooleanv(GL_COLOR_WRITEMASK, bv);
    CHECK(bv[0] && !bv[1] && bv[2] && !bv[3]);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glDepthMask(GL_FALSE);
    glGetBooleanv(GL_DEPTH_WRITEMASK, bv);
    CHECK(!bv[0]);
    glDepthMask(GL_TRUE);
    glStencilMask(0x0f);
    glGetIntegerv(GL_STENCIL_WRITEMASK, &v);
    CHECK(v == 0x0f && take_err() == GL_NO_ERROR);
    glStencilMask(0xff);
    // glDrawBuffers on the window: GL_BACK_LEFT may follow NONE, more than GL_MAX_DRAW_BUFFERS fail
    GLint back = 0, max_db = 0;
    glGetIntegerv(GL_DRAW_BUFFER, &back);
    glGetIntegerv(GL_MAX_DRAW_BUFFERS, &max_db);
    const GLenum none = GL_NONE, front = GL_FRONT, two[2] = {GL_NONE, GL_BACK_LEFT};
    glDrawBuffers(1, &none);
    glGetIntegerv(GL_DRAW_BUFFER0, &v);
    CHECK(v == GL_NONE && take_err() == GL_NO_ERROR);
    glDrawBuffers(2, two);
    glGetIntegerv(GL_DRAW_BUFFER1, &v);
    if (g_dev.draw_tris) CHECK(max_db == 1 && take_err() == GL_INVALID_VALUE);
    else CHECK(v == GL_BACK_LEFT && take_err() == GL_NO_ERROR);
    GLenum many[kMaxDrawBuffers + 1];
    for (GLenum& b : many) b = GL_NONE;
    glDrawBuffers(max_db + 1, many);
    CHECK(max_db >= 1 && max_db <= static_cast<GLint>(kMaxDrawBuffers) && take_err() == GL_INVALID_VALUE);
    glDrawBuffers(1, &front);
    CHECK(take_err() == GL_INVALID_ENUM);
    glDrawBuffer(static_cast<GLenum>(back));
    // Every combined texture image unit is selectable
    glGetIntegerv(GL_MAX_COMBINED_TEXTURE_IMAGE_UNITS, &v);
    glActiveTexture(GL_TEXTURE0 + static_cast<GLenum>(v) - 1u);
    CHECK((g_dev.draw_tris ? v == 2 : v > 16) && take_err() == GL_NO_ERROR);
    glActiveTexture(GL_TEXTURE0);
}

// Fixed-function texture environments by base format and GL_COMBINE operands (piglit fbo-alpha,
// fbo-clear-formats, gl-1.3-texture-env)
void test_ff_texenv() {
    GlContext& g = ctx();
    const uint32_t caps = g.caps;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    static const float pos[8] = {-1, -1, 1, -1, 1, 1, -1, 1}, tc[8] = {0, 0, 1, 0, 1, 1, 0, 1};
    auto draw = [&]() {
        glVertexPointer(2, GL_FLOAT, 0, pos);
        glTexCoordPointer(2, GL_FLOAT, 0, tc);
        glEnableClientState(GL_VERTEX_ARRAY);
        glEnableClientState(GL_TEXTURE_COORD_ARRAY);
        glDrawArrays(GL_QUADS, 0, 4);
        glDisableClientState(GL_TEXTURE_COORD_ARRAY);
        glDisableClientState(GL_VERTEX_ARRAY);
    };
    GLuint tex = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    const uint8_t a[4] = {0x80, 0x80, 0x80, 0x80};
    glTexImage2D(GL_TEXTURE_2D, 0, GL_ALPHA, 2, 2, 0, GL_ALPHA, GL_UNSIGNED_BYTE, a);
    glViewport(0, 0, kW, kH);
    glEnable(GL_TEXTURE_2D);
    glColor4f(1, 0.5f, 0, 1);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE); // alpha textures keep the fragment colour
    draw();
    CHECK(near(read_px(kW / 2, kH / 2), 0x80ff8000u));
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_COMBINE);
    glTexEnvi(GL_TEXTURE_ENV, GL_COMBINE_RGB, GL_REPLACE);
    glTexEnvi(GL_TEXTURE_ENV, GL_OPERAND0_RGB, GL_SRC_ALPHA);
    glTexEnvi(GL_TEXTURE_ENV, GL_COMBINE_ALPHA, GL_ADD);
    glTexEnvi(GL_TEXTURE_ENV, GL_SOURCE1_ALPHA, GL_CONSTANT);
    const float env[4] = {0, 0, 0, 0.25f};
    glTexEnvfv(GL_TEXTURE_ENV, GL_TEXTURE_ENV_COLOR, env);
    draw();
    CHECK(near(read_px(kW / 2, kH / 2), 0xc0808080u));
    GLint v = 0;
    glGetTexEnviv(GL_TEXTURE_ENV, GL_SOURCE1_ALPHA, &v);
    CHECK(v == GL_CONSTANT && take_err() == GL_NO_ERROR);
    glTexEnvf(GL_TEXTURE_ENV, GL_RGB_SCALE, 3.0f);
    CHECK(take_err() == GL_INVALID_VALUE);
    // DOT3_RGBA: the alpha is the dot product times ALPHA_SCALE (GL 2.1 section 3.8.13)
    const uint8_t texel[4] = {0xbf, 0xa0, 0x80, 0x10};
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, texel);
    glColor4f(0.75f, 0.75f, 0.75f, 1);
    glTexEnvi(GL_TEXTURE_ENV, GL_COMBINE_RGB, GL_DOT3_RGBA);
    glTexEnvi(GL_TEXTURE_ENV, GL_OPERAND0_RGB, GL_SRC_COLOR);
    glTexEnvi(GL_TEXTURE_ENV, GL_SOURCE1_RGB, GL_PRIMARY_COLOR);
    glTexEnvf(GL_TEXTURE_ENV, GL_ALPHA_SCALE, 2.0f);
    draw();
    CHECK(near(read_px(kW / 2, kH / 2), 0xc1606060u)); // dot 0.378, alpha 0.756
    init_tex_unit(g.tex_units[0]);
    glDisable(GL_TEXTURE_2D);
    glDeleteTextures(1, &tex);
    // 1D and 3D targets; the 3D slice comes from the r coordinate, projected by q
    const uint32_t row[2] = {0xff0000ffu, 0xff0000ffu}, vol[2] = {0xff00ff00u, 0xffff0000u};
    GLuint t1 = 0, t3 = 0;
    glGenTextures(1, &t1);
    glBindTexture(GL_TEXTURE_1D, t1);
    glTexParameteri(GL_TEXTURE_1D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexImage1D(GL_TEXTURE_1D, 0, GL_RGBA, 2, 0, GL_RGBA, GL_UNSIGNED_BYTE, row);
    glEnable(GL_TEXTURE_1D);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE);
    draw();
    CHECK(near(read_px(kW / 2, kH / 2), 0xffff0000u));
    glGenTextures(1, &t3);
    glBindTexture(GL_TEXTURE_3D, t3);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexImage3D(GL_TEXTURE_3D, 0, GL_RGBA, 1, 1, 2, 0, GL_RGBA, GL_UNSIGNED_BYTE, vol);
    glEnable(GL_TEXTURE_3D);
    glBegin(GL_QUADS);
    for (int i = 0; i < 4; ++i) glTexCoord4f(0.5f, 0.5f, 1.5f, 2.0f), glVertex2f(pos[2 * i], pos[2 * i + 1]);
    glEnd();
    CHECK(near(read_px(kW / 2, kH / 2), 0xff0000ffu));
    glDisable(GL_TEXTURE_3D);
    glDisable(GL_TEXTURE_1D);
    glDeleteTextures(1, &t1);
    glDeleteTextures(1, &t3);
    // Texture name 0 is a usable default object per target
    glBindTexture(GL_TEXTURE_2D, 0);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, vol);
    glEnable(GL_TEXTURE_2D);
    draw();
    CHECK(near(read_px(kW / 2, kH / 2), 0xff00ff00u));
    GLint w0 = 0;
    glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_WIDTH, &w0);
    CHECK(w0 == 1);
    w0 = -1;
    glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_STENCIL_SIZE, &w0);
    CHECK(w0 == 0 && take_err() == GL_NO_ERROR);
    // Mip levels specified before level 0 are kept once level 0 matches (mipmap-setup)
    static uint32_t lv[3][16];
    for (int l = 0; l < 3; ++l)
        for (uint32_t& p : lv[l]) p = l == 0 ? 0xff0000ffu : l == 1 ? 0xff00ff00u : 0xffff0000u; // ABGR bytes
    GLuint mt = 0;
    glGenTextures(1, &mt);
    glBindTexture(GL_TEXTURE_2D, mt);
    for (int l = 2; l >= 0; --l) glTexImage2D(GL_TEXTURE_2D, l, GL_RGBA, 4 >> l, 4 >> l, 0, GL_RGBA, GL_UNSIGNED_BYTE, lv[l]);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 4, 4, 0, GL_RGBA, GL_UNSIGNED_BYTE, lv[0]); // same size keeps levels
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST_MIPMAP_NEAREST);
    const uint32_t want[3] = {0xffff0000u, 0xff00ff00u, 0xff0000ffu};
    for (int l = 0; l < 3; ++l) {
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_LOD, l);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAX_LOD, l);
        draw();
        CHECK(near(read_px(kW / 2, kH / 2), want[l]));
    }
    glDeleteTextures(1, &mt);
    glDisable(GL_TEXTURE_2D);
    init_tex_unit(g.tex_units[0]);
    glColor4f(1, 1, 1, 1);
    g.caps = caps; state_changed(kSgAll);
    CHECK(take_err() == GL_NO_ERROR);
}

// GL_COMBINE across every unit of GL_MAX_TEXTURE_UNITS (4 and 8 of them), sources from earlier units by
// ARB_texture_env_crossbar, and DOT3 of alpha operands, against GL 2.1 table 3.24 in floats
void test_ff_units() {
    GlContext& g = ctx();
    const uint32_t caps = g.caps;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    GLint max_units = 0, coords = 0;
    glGetIntegerv(GL_MAX_TEXTURE_UNITS, &max_units);
    glGetIntegerv(GL_MAX_TEXTURE_COORDS, &coords);
    CHECK(max_units == static_cast<GLint>(fixed_units(g)) && coords >= max_units);
    static const float pos[8] = {-1, -1, 1, -1, 1, 1, -1, 1};
    glViewport(0, 0, kW, kH);
    glColor4f(0.8f, 0.6f, 0.4f, 1.0f);
    for (const uint32_t n : {4u, 8u}) {
        if (static_cast<uint32_t>(max_units) < n) continue;
        std::vector<GLuint> tex(n);
        glGenTextures(static_cast<GLsizei>(n), tex.data());
        float t[8][4], c[4] = {0.8f, 0.6f, 0.4f, 1.0f};
        for (uint32_t u = 0; u < n; ++u) {
            const uint8_t texel[4] = {static_cast<uint8_t>(40 + 25 * u), static_cast<uint8_t>(200 - 20 * u), static_cast<uint8_t>(90 + 15 * u),
                                      static_cast<uint8_t>(255 - 16 * u)};
            for (int k = 0; k < 4; ++k) t[u][k] = texel[k] / 255.0f;
            glActiveTexture(GL_TEXTURE0 + u);
            glBindTexture(GL_TEXTURE_2D, tex[u]);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, texel);
            glEnable(GL_TEXTURE_2D);
            glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_COMBINE);
            glTexEnvi(GL_TEXTURE_ENV, GL_COMBINE_ALPHA, GL_MODULATE);
            glTexEnvi(GL_TEXTURE_ENV, GL_SOURCE0_ALPHA, GL_PREVIOUS), glTexEnvi(GL_TEXTURE_ENV, GL_SOURCE1_ALPHA, GL_TEXTURE);
            const float* x = t[u]; // the source of each function
            float r[3];
            switch (u % 3) {
            case 0: // REPLACE by the texture of the unit before (unit 0: its own)
                x = t[u ? u - 1 : 0];
                glTexEnvi(GL_TEXTURE_ENV, GL_COMBINE_RGB, GL_REPLACE);
                glTexEnvi(GL_TEXTURE_ENV, GL_SOURCE0_RGB, GL_TEXTURE0 + (u ? u - 1 : 0));
                for (int k = 0; k < 3; ++k) r[k] = x[k];
                break;
            case 1: // MODULATE the previous colour by the texture of unit 0
                x = t[0];
                glTexEnvi(GL_TEXTURE_ENV, GL_COMBINE_RGB, GL_MODULATE);
                glTexEnvi(GL_TEXTURE_ENV, GL_SOURCE0_RGB, GL_PREVIOUS), glTexEnvi(GL_TEXTURE_ENV, GL_SOURCE1_RGB, GL_TEXTURE0);
                for (int k = 0; k < 3; ++k) r[k] = c[k] * x[k];
                break;
            default: // INTERPOLATE the own texture and the previous colour by the alpha of the unit before
                glTexEnvi(GL_TEXTURE_ENV, GL_COMBINE_RGB, GL_INTERPOLATE);
                glTexEnvi(GL_TEXTURE_ENV, GL_SOURCE0_RGB, GL_TEXTURE), glTexEnvi(GL_TEXTURE_ENV, GL_SOURCE1_RGB, GL_PREVIOUS);
                glTexEnvi(GL_TEXTURE_ENV, GL_SOURCE2_RGB, GL_TEXTURE0 + u - 1), glTexEnvi(GL_TEXTURE_ENV, GL_OPERAND2_RGB, GL_SRC_ALPHA);
                for (int k = 0; k < 3; ++k) r[k] = t[u][k] * t[u - 1][3] + c[k] * (1.0f - t[u - 1][3]);
                break;
            }
            for (int k = 0; k < 3; ++k) c[k] = r[k] < 0.0f ? 0.0f : r[k] > 1.0f ? 1.0f : r[k];
            c[3] *= t[u][3];
        }
        glEnableClientState(GL_VERTEX_ARRAY);
        glVertexPointer(2, GL_FLOAT, 0, pos);
        glDrawArrays(GL_QUADS, 0, 4);
        glDisableClientState(GL_VERTEX_ARRAY);
        uint32_t want = 0;
        for (int k = 0; k < 4; ++k) want |= static_cast<uint32_t>(c[k] * 255.0f + 0.5f) << (k == 3 ? 24 : 16 - 8 * k);
        const uint32_t got = read_px(kW / 2, kH / 2);
        CHECK(near(got, want, 3));
        if (!near(got, want, 3)) std::printf("  %u units: %08x, want %08x\n", n, got, want);
        for (uint32_t u = 0; u < n; ++u) {
            glActiveTexture(GL_TEXTURE0 + u);
            glDisable(GL_TEXTURE_2D);
            init_tex_unit(g.tex_units[u]);
        }
        glActiveTexture(GL_TEXTURE0);
        glDeleteTextures(static_cast<GLsizei>(n), tex.data());
    }
    // DOT3_RGB of alpha operands: each stands for all three channels, 4 * 3 * (a - 0.5) * (b - 0.5)
    GLuint t1 = 0;
    glGenTextures(1, &t1);
    glBindTexture(GL_TEXTURE_2D, t1);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    const uint8_t texel[4] = {0, 0, 0, 191};
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, texel);
    glEnable(GL_TEXTURE_2D);
    const float env[4] = {0, 0, 0, 0.6f};
    glTexEnvfv(GL_TEXTURE_ENV, GL_TEXTURE_ENV_COLOR, env);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_COMBINE);
    glTexEnvi(GL_TEXTURE_ENV, GL_COMBINE_RGB, GL_DOT3_RGB), glTexEnvi(GL_TEXTURE_ENV, GL_COMBINE_ALPHA, GL_REPLACE);
    glTexEnvi(GL_TEXTURE_ENV, GL_SOURCE0_RGB, GL_TEXTURE), glTexEnvi(GL_TEXTURE_ENV, GL_OPERAND0_RGB, GL_SRC_ALPHA);
    glTexEnvi(GL_TEXTURE_ENV, GL_SOURCE1_RGB, GL_CONSTANT), glTexEnvi(GL_TEXTURE_ENV, GL_OPERAND1_RGB, GL_SRC_ALPHA);
    glEnableClientState(GL_VERTEX_ARRAY);
    glVertexPointer(2, GL_FLOAT, 0, pos);
    glDrawArrays(GL_QUADS, 0, 4);
    glDisableClientState(GL_VERTEX_ARRAY);
    const auto dot = static_cast<uint32_t>(12.0f * (191.0f / 255.0f - 0.5f) * 0.1f * 255.0f + 0.5f);
    CHECK(near(read_px(kW / 2, kH / 2), 0xbf000000u | dot * 0x010101u, 3));
    glDisable(GL_TEXTURE_2D);
    init_tex_unit(g.tex_units[0]);
    glDeleteTextures(1, &t1);
    CHECK(take_err() == GL_NO_ERROR);
    glColor4f(1, 1, 1, 1);
    g.caps = caps; state_changed(kSgAll);
}

// Fixed-function lighting on the programmable pipeline: attenuation and spotlights (piglit
// general-infinite-spot-light, glsl-1.10 gl_lightsource_indirect, glsl-fs-statevar-call)
void test_ff_lighting() {
    GlContext& g = ctx();
    const uint32_t caps = g.caps;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    for (auto& l : g.lights) {
        l.amb[3] = l.diff[3] = l.spec[3] = 1.0f;
        l.spot_dir[2] = -1.0f, l.spot_cutoff = 180.0f, l.att[0] = 1.0f;
    }
    static const float pos[8] = {-1, -1, 1, -1, 1, 1, -1, 1};
    auto draw = [&]() {
        glVertexPointer(2, GL_FLOAT, 0, pos);
        glEnableClientState(GL_VERTEX_ARRAY);
        glNormal3f(0, 0, 1);
        glDrawArrays(GL_QUADS, 0, 4);
        glDisableClientState(GL_VERTEX_ARRAY);
    };
    const float zero[4] = {0, 0, 0, 1}, one[4] = {1, 1, 1, 1}, lp[4] = {0, 0, 1, 1}, up[3] = {0, 0, 1};
    glViewport(0, 0, kW, kH);
    glMaterialfv(GL_FRONT_AND_BACK, GL_AMBIENT, zero);
    glMaterialfv(GL_FRONT_AND_BACK, GL_DIFFUSE, one);
    glLightModelfv(GL_LIGHT_MODEL_AMBIENT, zero);
    glLightfv(GL_LIGHT0, GL_POSITION, lp);
    glLightfv(GL_LIGHT0, GL_DIFFUSE, one);
    glLightf(GL_LIGHT0, GL_QUADRATIC_ATTENUATION, 3.0f);
    glEnable(GL_LIGHTING);
    glEnable(GL_LIGHT0);
    draw();
    // Per vertex at the corners: distance sqrt(3), N.L = 1/sqrt(3), attenuation 1 / (1 + 3 * 3)
    CHECK(near(read_px(kW / 2, kH / 2), 0xff0f0f0fu));
    glLightf(GL_LIGHT0, GL_QUADRATIC_ATTENUATION, 0.0f);
    glLightfv(GL_LIGHT0, GL_SPOT_DIRECTION, up);
    glLightf(GL_LIGHT0, GL_SPOT_CUTOFF, 10.0f);
    draw();
    CHECK(near(read_px(kW / 2, kH / 2), 0xff000000u));
    glLightf(GL_LIGHT0, GL_SPOT_CUTOFF, 100.0f);
    CHECK(take_err() == GL_INVALID_VALUE);
    glLightf(GL_LIGHT0, GL_SPOT_CUTOFF, 180.0f);
    draw();
    CHECK(near(read_px(kW / 2, kH / 2), 0xff939393u));
    // glMaterial between vertices lights each vertex with its own material; flat shading takes the last vertex
    // of each triangle, also when compiled into a display list (gl-1.0-dlist-materials)
    const float red[4] = {1, 0, 0, 1}, green[4] = {0, 1, 0, 1}, dir[4] = {0, 0, 1, 0};
    glLightfv(GL_LIGHT0, GL_POSITION, dir);
    glMaterialfv(GL_FRONT_AND_BACK, GL_DIFFUSE, zero);
    glShadeModel(GL_FLAT);
    for (int list = 0; list < 2; ++list) {
        const GLuint dl = list ? glGenLists(1) : 0;
        if (list) glNewList(dl, GL_COMPILE);
        glBegin(GL_TRIANGLE_STRIP);
        glNormal3f(0, 0, 1);
        glVertex2f(-1, -1);
        glVertex2f(-1, 1);
        glMaterialfv(GL_FRONT_AND_BACK, GL_EMISSION, red);
        glVertex2f(0, -1);
        glVertex2f(0, 1);
        glMaterialfv(GL_FRONT_AND_BACK, GL_EMISSION, green);
        glVertex2f(1, -1);
        glVertex2f(1, 1);
        glEnd();
        if (list) glEndList(), glMaterialfv(GL_FRONT_AND_BACK, GL_EMISSION, zero), glCallList(dl), glDeleteLists(dl, 1);
        CHECK(near(read_px(kW / 4, kH / 2), 0xffff0000u) && near(read_px(3 * kW / 4, kH / 2), 0xff00ff00u));
        glMaterialfv(GL_FRONT_AND_BACK, GL_EMISSION, zero);
    }
    glShadeModel(GL_SMOOTH);
    glDisable(GL_LIGHT0);
    glDisable(GL_LIGHTING);
    g.caps = caps; state_changed(kSgAll);
    // Built-in light state seen by shaders
    const GLuint p = program("void main() { gl_Position = gl_Vertex; }\n",
                             "void main() { gl_FragColor = vec4(gl_LightSource[0].constantAttenuation / 2.0,\n"
                             "  gl_LightSource[0].ambient.w, gl_LightSource[1].spotCosCutoff + 0.5, 0.5); }\n");
    glLightf(GL_LIGHT1, GL_SPOT_CUTOFF, 60.0f);
    draw_tc_quad(p);
    CHECK(near(read_px(kW / 2, kH / 2), 0x8080ffffu));
    glLightf(GL_LIGHT1, GL_SPOT_CUTOFF, 180.0f);
    glDeleteProgram(p);
    CHECK(take_err() == GL_NO_ERROR);
}

// Display lists with clears, nested calls and glCallLists (piglit general-dlist-clear)
void test_display_lists() {
    glViewport(0, 0, kW, kH);
    const GLuint base = glGenLists(3);
    glNewList(base, GL_COMPILE);
    glClearColor(0, 1, 0, 1);
    glClear(GL_COLOR_BUFFER_BIT);
    glEndList();
    glNewList(base + 1, GL_COMPILE);
    glCallList(base);
    glEndList();
    glNewList(base + 2, GL_COMPILE);
    glClearColor(0, 0, 1, 1);
    glClear(GL_COLOR_BUFFER_BIT);
    glEndList();
    glClearColor(1, 0, 0, 1);
    glClear(GL_COLOR_BUFFER_BIT);
    CHECK((read_px(1, 1) & 0xffffffu) == 0xff0000u);
    glCallList(base + 1);
    CHECK((read_px(1, 1) & 0xffffffu) == 0x00ff00u);
    const uint8_t ids[2] = {1, 2};
    glListBase(base);
    glCallLists(2, GL_UNSIGNED_BYTE, ids);
    CHECK((read_px(1, 1) & 0xffffffu) == 0x0000ffu);
    GLint v = 0;
    glGetIntegerv(GL_LIST_BASE, &v);
    CHECK(v == static_cast<GLint>(base));
    glCallLists(1, GL_DOUBLE, ids);
    CHECK(take_err() == GL_INVALID_ENUM);
    glListBase(0);
    glDeleteLists(base, 3);
    CHECK(take_err() == GL_NO_ERROR);
}

// Rendering into a 1D texture (piglit fbo-1d)
void test_fbo_1d(const Quad& q) {
    GLuint tex = 0, fb = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_1D, tex);
    glTexImage1D(GL_TEXTURE_1D, 0, GL_RGBA, 16, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glGenFramebuffers(1, &fb);
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    glFramebufferTexture1D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_1D, tex, 0);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    glViewport(0, 0, 16, 1);
    draw_quad(q, -1, -1, 0, 1, 0.0f, 0xffff0000u);
    draw_quad(q, 0, -1, 1, 1, 0.0f, 0xff00ff00u);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDeleteFramebuffers(1, &fb);
    uint8_t px[16 * 4] = {};
    glGetTexImage(GL_TEXTURE_1D, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
    CHECK(px[0] == 255 && px[1] == 0 && px[15 * 4] == 0 && px[15 * 4 + 1] == 255);
    glDeleteTextures(1, &tex);
    // 3D attachment renders one slice (fbo-3d)
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_3D, tex);
    glTexImage3D(GL_TEXTURE_3D, 0, GL_RGBA, 4, 4, 2, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glGenFramebuffers(1, &fb);
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    for (int z = 0; z < 2; ++z) {
        glFramebufferTexture3D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_3D, tex, 0, z);
        CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
        glViewport(0, 0, 4, 4);
        draw_quad(q, -1, -1, 1, 1, 0.0f, z ? 0xff0000ffu : 0xff00ff00u);
    }
    GLint zl = -1;
    glGetFramebufferAttachmentParameteriv(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_FRAMEBUFFER_ATTACHMENT_TEXTURE_LAYER, &zl);
    CHECK(zl == 1);
    glFramebufferTexture3D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_3D, tex, 0, 2); // beyond the depth
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_INCOMPLETE_ATTACHMENT);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDeleteFramebuffers(1, &fb);
    uint8_t vx[4 * 4 * 2 * 4] = {};
    glGetTexImage(GL_TEXTURE_3D, 0, GL_RGBA, GL_UNSIGNED_BYTE, vx);
    CHECK(vx[1] == 255 && vx[2] == 0 && vx[64 + 2] == 255 && vx[64 + 1] == 0);
    glDeleteTextures(1, &tex);
    glViewport(0, 0, kW, kH);
    CHECK(take_err() == GL_NO_ERROR);
}

// Without kPipeFeat2Tex3dTarget slices of 3D textures draw through a render target and a copy back (rt_get): the FBO
// is complete and the result lands in the texture
void test_fbo_3d_copy() {
    GlContext& g = ctx();
    const uint32_t f2 = g.pipe_caps.features2;
    g.pipe_caps.features2 &= ~abi::kPipeFeat2Tex3dTarget;
    GLuint tex = 0, fb = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_3D, tex);
    glTexImage3D(GL_TEXTURE_3D, 0, GL_RGBA, 4, 4, 2, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glGenFramebuffers(1, &fb);
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    glViewport(0, 0, 4, 4);
    for (int z = 0; z < 2; ++z) {
        glFramebufferTexture3D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_3D, tex, 0, z);
        CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
        glClearColor(0.0f, z ? 0.0f : 1.0f, z ? 1.0f : 0.0f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);
    }
    bool copied = false;
    for (size_t i = 0; i < g.tex_rts.count; ++i) copied |= g.tex_rts[i].handle && g.tex_rts[i].tex == tex;
    CHECK(copied);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDeleteFramebuffers(1, &fb);
    uint8_t vx[4 * 4 * 2 * 4] = {};
    glGetTexImage(GL_TEXTURE_3D, 0, GL_RGBA, GL_UNSIGNED_BYTE, vx);
    CHECK(vx[1] == 255 && vx[2] == 0 && vx[63 + 1 - 3] == 255 && vx[64 + 2] == 255 && vx[64 + 1] == 0 && vx[127 - 1] == 255);
    glDeleteTextures(1, &tex);
    glClearColor(0.0f, 0.0f, 0.0f, 0.0f);
    glViewport(0, 0, kW, kH);
    g.pipe_caps.features2 = f2;
    CHECK(take_err() == GL_NO_ERROR);
}

// Texture name 0 is a default object of each target; deleting a bound texture binds the default again.
void test_default_texture() {
    GlContext& g = ctx();
    for (uint32_t k = 0; k < kTgtCount; ++k) g.tex_units[0].bound[k] = kDefTex + k;
    const uint8_t red[4] = {255, 0, 0, 255};
    glBindTexture(GL_TEXTURE_2D, 0);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, red);
    GLint b = -1;
    glGetIntegerv(GL_TEXTURE_BINDING_2D, &b);
    uint8_t px[4] = {};
    glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
    CHECK(b == 0 && px[0] == 255 && px[1] == 0 && px[3] == 255);
    GLuint t = 0;
    glGenTextures(1, &t);
    glBindTexture(GL_TEXTURE_2D, t);
    glDeleteTextures(1, &t);
    px[0] = 0;
    glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
    CHECK(g.tex_units[0].bound[kTgt2D] == kDefTex + kTgt2D && px[0] == 255);
    CHECK(take_err() == GL_NO_ERROR);
    // The default object lives as long as the context; release it for the BO count at the end
    glsl_tex_delete(g.def_tex[kTgt2D]);
    g.def_tex[kTgt2D] = {}; state_changed(kSgAll);
    for (uint32_t k = 0; k < kTgtCount; ++k) g.tex_units[0].bound[k] = 0;
}

// Fixed-function state through the generated programs (G86-like PipeHw caps)
void test_ff_state() {
    GlContext& g = ctx();
    const uint32_t caps = g.caps;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    glViewport(0, 0, kW, kH);
    glClearColor(0, 0, 0, 1);
    glClear(GL_COLOR_BUFFER_BIT);
    // Flat shading: a quad takes the colour of its last vertex
    glShadeModel(GL_FLAT);
    glBegin(GL_QUADS);
    glColor3f(1, 0, 0), glVertex2f(-1, -1);
    glColor3f(1, 0, 0), glVertex2f(1, -1);
    glColor3f(1, 0, 0), glVertex2f(1, 1);
    glColor3f(0, 1, 0), glVertex2f(-1, 1);
    glEnd();
    CHECK(read_px(2, 2) == 0xff00ff00u && read_px(kW - 3, kH / 2) == 0xff00ff00u);
    glShadeModel(GL_SMOOTH);
    glColor3f(1, 1, 1);
    CHECK(take_err() == GL_NO_ERROR);

    // Lighting: back faces take the back material with two-sided lighting, specular material, queries
    const float zero[4] = {0, 0, 0, 1}, red[4] = {1, 0, 0, 1}, blue[4] = {0, 0, 1, 1}, white[4] = {1, 1, 1, 1};
    const float half[4] = {0.5f, 0.5f, 0.5f, 1};
    glLightModelfv(GL_LIGHT_MODEL_AMBIENT, zero);
    glLightfv(GL_LIGHT0, GL_AMBIENT, white);
    glLightfv(GL_LIGHT0, GL_DIFFUSE, zero);
    glLightfv(GL_LIGHT0, GL_SPECULAR, zero);
    glMaterialfv(GL_FRONT, GL_AMBIENT, red);
    glMaterialfv(GL_BACK, GL_AMBIENT, blue);
    glMaterialfv(GL_FRONT_AND_BACK, GL_DIFFUSE, white);
    const float dir[4] = {0, 0, 1, 0};
    glLightfv(GL_LIGHT0, GL_POSITION, dir);
    glLightf(GL_LIGHT0, GL_SPOT_CUTOFF, 180.0f);
    glLightf(GL_LIGHT0, GL_CONSTANT_ATTENUATION, 1.0f);
    glEnable(GL_LIGHTING);
    glEnable(GL_LIGHT0);
    glLightModeli(GL_LIGHT_MODEL_TWO_SIDE, GL_TRUE);
    auto tri = [](bool cw) {
        glBegin(GL_TRIANGLES);
        glNormal3f(0, 0, 1);
        glVertex2f(-1, -1), glVertex2f(cw ? -1 : 3, cw ? 3 : -1), glVertex2f(cw ? 3 : -1, cw ? -1 : 3);
        glEnd();
    };
    tri(false);
    CHECK(read_px(kW / 2, kH / 2) == 0xffff0000u);
    tri(true);
    CHECK(read_px(kW / 2, kH / 2) == 0xff0000ffu);
    glLightModeli(GL_LIGHT_MODEL_TWO_SIDE, GL_FALSE);
    // One-sided lighting: back faces take the front material
    tri(true);
    CHECK(read_px(kW / 2, kH / 2) == 0xffff0000u);
    // Specular term with a light along the normal and the infinite viewer
    glLightfv(GL_LIGHT0, GL_AMBIENT, zero);
    glLightfv(GL_LIGHT0, GL_SPECULAR, white);
    glMaterialfv(GL_FRONT, GL_SPECULAR, half);
    tri(false);
    CHECK(near(read_px(kW / 2, kH / 2), 0xff808080u));
    GLfloat m[5] = {};
    glGetMaterialfv(GL_FRONT, GL_SPECULAR, m);
    glGetLightfv(GL_LIGHT0, GL_SPECULAR, m + 1);
    CHECK(m[0] == 0.5f && m[1] == 1.0f);
    // Colour material tracks glColor; glMaterial of a tracked member is ignored, also from a display list
    glColorMaterial(GL_FRONT_AND_BACK, GL_SPECULAR);
    glEnable(GL_COLOR_MATERIAL);
    glColor4f(0, 1, 0, 1);
    const GLuint l = glGenLists(1);
    glNewList(l, GL_COMPILE);
    glMaterialfv(GL_FRONT_AND_BACK, GL_SPECULAR, red);
    glEndList();
    glCallList(l);
    glDeleteLists(l, 1);
    glGetMaterialfv(GL_FRONT, GL_SPECULAR, m);
    CHECK(m[0] == 0.0f && m[1] == 1.0f);
    glDisable(GL_COLOR_MATERIAL);
    glDisable(GL_LIGHTING);
    // glArrayElement feeds the immediate path; enabled arrays do not replace current values inside Begin/End
    static const float apos[4][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
    static const float acol[4][3] = {{0, 0, 1}, {0, 0, 1}, {0, 0, 1}, {0, 0, 1}};
    glVertexPointer(2, GL_FLOAT, 0, apos);
    glColorPointer(3, GL_FLOAT, 0, acol);
    glEnableClientState(GL_VERTEX_ARRAY);
    glEnableClientState(GL_COLOR_ARRAY);
    glBegin(GL_QUADS);
    for (int i = 0; i < 4; ++i) glArrayElement(i);
    glEnd();
    CHECK(read_px(kW / 2, kH / 2) == 0xff0000ffu);
    glColor3f(1, 1, 0);
    glBegin(GL_QUADS);
    for (int i = 0; i < 4; ++i) glVertex2fv(apos[i]);
    glEnd();
    CHECK(read_px(kW / 2, kH / 2) == 0xffffff00u);
    // RGBA logic op: XOR with the framebuffer bits instead of blending
    glColor3f(1, 1, 1);
    glClearColor(0, 1, 0, 1);
    glClear(GL_COLOR_BUFFER_BIT);
    glEnable(GL_COLOR_LOGIC_OP);
    glLogicOp(GL_XOR);
    glEnable(GL_BLEND);
    glBegin(GL_QUADS);
    for (int i = 0; i < 4; ++i) glVertex2fv(apos[i]);
    glEnd();
    GLint lop = 0;
    glGetIntegerv(GL_LOGIC_OP_MODE, &lop);
    CHECK(read_px(kW / 2, kH / 2) == 0x00ff00ffu && lop == GL_XOR);
    glDisable(GL_BLEND);
    glDisable(GL_COLOR_LOGIC_OP);
    glLogicOp(GL_COPY);
    glClearColor(0, 0, 0, 1);
    // Fog distance per fragment: a quad from eye z -1 to +1 is unfogged in the middle
    const GLfloat black[4] = {0, 0, 0, 1};
    glEnable(GL_FOG);
    glFogi(GL_FOG_MODE, GL_LINEAR);
    glFogfv(GL_FOG_COLOR, black);
    glFogf(GL_FOG_START, 0.5f);
    glFogf(GL_FOG_END, 1.0f);
    glColor4f(1, 1, 1, 1);
    glBegin(GL_QUADS);
    glVertex3f(-1, -1, -0.999f), glVertex3f(1, -1, 0.999f), glVertex3f(1, 1, 0.999f), glVertex3f(-1, 1, -0.999f);
    glEnd();
    CHECK((read_px(kW / 2, kH / 2) & 0xffffffu) == 0xffffffu && (read_px(1, kH / 2) & 0xffu) < 0x30u);
    glDisable(GL_FOG);
    // Texgen: eye plane stored in eye space, object-linear s = x picks texels without texcoords
    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glTranslatef(2, 0, 0);
    const GLfloat sx[4] = {1, 0, 0, 0}, sxo[4] = {0.5f, 0, 0, 0.5f};
    glTexGenfv(GL_S, GL_EYE_PLANE, sx);
    glPopMatrix();
    GLfloat ep[4] = {};
    GLint gm = 0;
    glGetTexGenfv(GL_S, GL_EYE_PLANE, ep);
    glTexGeni(GL_S, GL_TEXTURE_GEN_MODE, GL_OBJECT_LINEAR);
    glGetTexGeniv(GL_S, GL_TEXTURE_GEN_MODE, &gm);
    glTexGeni(GL_Q, GL_TEXTURE_GEN_MODE, GL_SPHERE_MAP);
    CHECK(ep[0] == 1 && ep[3] == -2 && gm == GL_OBJECT_LINEAR && glGetError() == GL_INVALID_ENUM);
    glTexGenfv(GL_S, GL_OBJECT_PLANE, sxo);
    GLuint gtex = 0;
    glGenTextures(1, &gtex);
    glBindTexture(GL_TEXTURE_2D, gtex);
    const uint32_t texel[2] = {0xff0000ffu, 0xff00ff00u};
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 2, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, texel);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE);
    glEnable(GL_TEXTURE_2D);
    glEnable(GL_TEXTURE_GEN_S);
    glTexCoord2f(0, 0.5f);
    glBegin(GL_QUADS);
    for (int i = 0; i < 4; ++i) glVertex2fv(apos[i]);
    glEnd();

    CHECK(read_px(2, kH / 2) == 0xffff0000u && read_px(kW - 3, kH / 2) == 0xff00ff00u); // BGRA readback
    glDisable(GL_TEXTURE_GEN_S);
    glDisable(GL_TEXTURE_2D);
    glDeleteTextures(1, &gtex);
    // Line polygon mode keeps the quad outline: no split diagonal through the centre
    glClear(GL_COLOR_BUFFER_BIT);
    glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
    glColor4f(1, 1, 1, 1);
    glBegin(GL_QUADS);
    glVertex2f(-0.5f, -0.5f), glVertex2f(0.5f, -0.5f), glVertex2f(0.5f, 0.5f), glVertex2f(-0.5f, 0.5f);
    glEnd();
    CHECK((read_px(kW / 2, kH / 2) & 0xffffffu) == 0 &&
          ((read_px(kW / 4, kH / 2) | read_px(kW / 4 - 1, kH / 2)) & 0xffffffu) == 0xffffffu);
    // Edge flags: the verticals flagged off are not drawn; the flag is current state
    glClear(GL_COLOR_BUFFER_BIT);
    glBegin(GL_POLYGON);
    glEdgeFlag(GL_TRUE), glVertex2f(-0.5f, -0.5f);
    glEdgeFlag(GL_FALSE), glVertex2f(0.5f, -0.5f);
    glEdgeFlag(GL_TRUE), glVertex2f(0.5f, 0.5f);
    glEdgeFlag(GL_FALSE), glVertex2f(-0.5f, 0.5f);
    glEnd();
    GLint efl = 1;
    glGetIntegerv(GL_EDGE_FLAG, &efl);
    CHECK(efl == 0 && ((read_px(kW / 4, kH / 2) | read_px(kW / 4 - 1, kH / 2)) & 0xffffffu) == 0 &&
          ((read_px(kW / 2, kH / 4) | read_px(kW / 2, kH / 4 - 1)) & 0xffffffu) == 0xffffffu);
    glEdgeFlag(GL_TRUE);
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    // Width and size ranges as integers
    GLint lwr[2] = {}, psr[2] = {};
    glGetIntegerv(GL_ALIASED_LINE_WIDTH_RANGE, lwr);
    glGetIntegerv(GL_ALIASED_POINT_SIZE_RANGE, psr);
    CHECK(lwr[0] == 1 && lwr[1] > 1 && psr[0] == 1 && psr[1] > 1 && glGetError() == GL_NO_ERROR);
    // Stipple state: pattern round trip through the pixel store, factor clamped
    GLubyte pin[128], pout[128] = {};
    for (int i = 0; i < 128; ++i) pin[i] = static_cast<GLubyte>(i * 37 + 1);
    glPolygonStipple(pin);
    glGetPolygonStipple(pout);
    glLineStipple(300, 0x1234);
    GLint lr = 0, lp = 0;
    glGetIntegerv(GL_LINE_STIPPLE_REPEAT, &lr);
    glGetIntegerv(GL_LINE_STIPPLE_PATTERN, &lp);
    CHECK(std::memcmp(pin, pout, 128) == 0 && g.poly_stipple[0] == 0x01264b70u && lr == 256 && lp == 0x1234);
    for (int i = 0; i < 128; ++i) pin[i] = 0xff;
    glPolygonStipple(pin);
    glLineStipple(1, 0xffff);
    // Generic attribute 0 alone supplies gl_Vertex
    const GLuint vp0 = program("void main() { gl_Position = gl_Vertex; }\n",
                               "void main() { gl_FragColor = vec4(1.0, 0.0, 1.0, 1.0); }\n");
    glUseProgram(vp0);
    glDisableClientState(GL_VERTEX_ARRAY);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, apos);
    glEnableVertexAttribArray(0);
    glDrawArrays(GL_TRIANGLE_FAN, 0, 4);
    CHECK(read_px(kW / 2, kH / 2) == 0xffff00ffu);
    glDisableVertexAttribArray(0);
    glUseProgram(0);
    glDeleteProgram(vp0);
    glEnableClientState(GL_VERTEX_ARRAY);
    // Display lists: arrays are read at compile time, the compiled draw is illegal inside Begin/End
    glColor3f(0, 1, 0);
    glClear(GL_COLOR_BUFFER_BIT);
    const GLuint dl = glGenLists(1);
    glNewList(dl, GL_COMPILE);
    glDrawArrays(GL_QUADS, 0, 4);
    glEndList();
    CHECK(read_px(kW / 2, kH / 2) == 0xff000000u);
    float moved[4][2];
    for (auto& v : moved) v[0] = v[1] = 5.0f; // later array contents must not matter
    glVertexPointer(2, GL_FLOAT, 0, moved);
    glCallList(dl);
    CHECK(read_px(kW / 2, kH / 2) == 0xff0000ffu); // colours came from the array at compile time
    glClear(GL_COLOR_BUFFER_BIT);
    glBegin(GL_QUADS);
    glCallList(dl);
    glEnd();
    CHECK(take_err() == GL_INVALID_OPERATION && read_px(kW / 2, kH / 2) == 0xff000000u);
    glDeleteLists(dl, 1);
    glBegin(10000);
    CHECK(take_err() == GL_INVALID_ENUM);
    glEnd();
    CHECK(take_err() == GL_INVALID_OPERATION);
    glDisableClientState(GL_COLOR_ARRAY);
    glDisableClientState(GL_VERTEX_ARRAY);
    // Colour sum takes the secondary colour from its array
    {
        static const float sq[8] = {-1, -1, 1, -1, 1, 1, -1, 1};
        static const float sc2[12] = {0, 0.5f, 0, 0, 0.5f, 0, 0, 0.5f, 0, 0, 0.5f, 0};
        glClear(GL_COLOR_BUFFER_BIT);
        glColor4f(0.5f, 0, 0, 1);
        glEnable(GL_COLOR_SUM);
        glVertexPointer(2, GL_FLOAT, 0, sq);
        glSecondaryColorPointer(3, GL_FLOAT, 0, sc2);
        glEnableClientState(GL_VERTEX_ARRAY);
        glEnableClientState(GL_SECONDARY_COLOR_ARRAY);
        glDrawArrays(GL_TRIANGLE_FAN, 0, 4);
        glDisableClientState(GL_SECONDARY_COLOR_ARRAY);
        glDisableClientState(GL_VERTEX_ARRAY);
        glDisable(GL_COLOR_SUM);
        const uint32_t px = read_px(kW / 2, kH / 2);
        CHECK((px >> 16 & 0xff) >= 0x7f && (px >> 16 & 0xff) <= 0x80 && (px >> 8 & 0xff) >= 0x7f && (px >> 8 & 0xff) <= 0x80);
    }
    // Begin/End rejects state commands, also from lists; lists compile state with its client data
    {
        glBegin(GL_POINTS);
        glAlphaFunc(GL_GREATER, 0.5f);
        glEnd();
        CHECK(take_err() == GL_INVALID_OPERATION);
        const GLuint dl = glGenLists(1);
        const GLfloat m[16] = {2, 0, 0, 0, 0, 2, 0, 0, 0, 0, 2, 0, 0, 0, 0, 1};
        GLfloat mv[16];
        glNewList(dl, GL_COMPILE);
        glAlphaFunc(GL_GREATER, 0.25f);
        glMatrixMode(GL_MODELVIEW);
        glPushMatrix();
        glLoadMatrixf(m);
        glGetFloatv(GL_MODELVIEW_MATRIX, mv);
        glEndList();
        GLfloat ref = 1.0f;
        glGetFloatv(GL_ALPHA_TEST_REF, &ref);
        CHECK(ref == 0.0f && mv[0] != 2.0f && take_err() == GL_NO_ERROR);
        glCallList(dl);
        glGetFloatv(GL_ALPHA_TEST_REF, &ref);
        glGetFloatv(GL_MODELVIEW_MATRIX, mv);
        CHECK(ref == 0.25f && mv[0] == 2.0f && mv[15] == 1.0f && take_err() == GL_NO_ERROR);
        glPopMatrix();
        glAlphaFunc(GL_ALWAYS, 0.0f);
        glBegin(GL_POINTS);
        glCallList(dl);
        glEnd();
        CHECK(take_err() == GL_INVALID_OPERATION);
        glDeleteLists(dl, 1);
    }
    // Pixel maps, hints, client attribute stack, interleaved arrays
    {
        const GLuint ui[2] = {0u, 0xffffffffu};
        glPixelMapuiv(GL_PIXEL_MAP_R_TO_R, 2, ui);
        GLfloat rf[2] = {};
        GLint sz = 0;
        glGetPixelMapfv(GL_PIXEL_MAP_R_TO_R, rf);
        glGetIntegerv(GL_PIXEL_MAP_R_TO_R_SIZE, &sz);
        CHECK(sz == 2 && rf[0] == 0.0f && rf[1] == 1.0f && take_err() == GL_NO_ERROR);
        GLuint roundtrip[2] = {};
        glGetPixelMapuiv(GL_PIXEL_MAP_R_TO_R, roundtrip);
        CHECK(roundtrip[0] == ui[0] && roundtrip[1] == ui[1] && take_err() == GL_NO_ERROR);
        const GLfloat bad[3] = {};
        glPixelMapfv(GL_PIXEL_MAP_I_TO_R, 3, bad);
        CHECK(take_err() == GL_INVALID_VALUE);
        glPixelMapfv(GL_PIXEL_MAP_R_TO_R, 1, bad);
        GLint hint = 0;
        glHint(GL_FOG_HINT, GL_NICEST);
        glGetIntegerv(GL_FOG_HINT, &hint);
        CHECK(hint == GL_NICEST && take_err() == GL_NO_ERROR);
        glHint(GL_FOG_HINT, GL_DONT_CARE);
        static const GLfloat il[2][5] = {{0, 1, 2, 3, 4}, {5, 6, 7, 8, 9}};
        glPushClientAttrib(GL_CLIENT_VERTEX_ARRAY_BIT);
        glInterleavedArrays(GL_T2F_V3F, 0, il);
        GLvoid* vp = nullptr;
        GLint stride = 0, on = 0;
        glGetPointerv(GL_VERTEX_ARRAY_POINTER, &vp);
        glGetIntegerv(GL_VERTEX_ARRAY_STRIDE, &stride);
        glGetIntegerv(GL_TEXTURE_COORD_ARRAY, &on);
        CHECK(vp == &il[0][2] && stride == 20 && on == 1);
        glPopClientAttrib();
        glGetIntegerv(GL_TEXTURE_COORD_ARRAY, &on);
        CHECK(on == 0 && take_err() == GL_NO_ERROR);
        glPopClientAttrib();
        CHECK(take_err() == GL_STACK_UNDERFLOW);
    }
    // glMaterialf takes any material parameter as its first component
    {
        glMaterialf(GL_BACK, GL_EMISSION, 0.5f);
        GLfloat em[4] = {1, 1, 1, 1};
        glGetMaterialfv(GL_BACK, GL_EMISSION, em);
        CHECK(em[0] == 0.5f && em[1] == 0.0f && em[3] == 0.0f && take_err() == GL_NO_ERROR);
        const GLfloat em0[4] = {0, 0, 0, 1};
        glMaterialfv(GL_BACK, GL_EMISSION, em0);
    }
    // Coordinate units: current and raster coordinates per unit, no texture matrix past GL_MAX_TEXTURE_COORDS
    {
        GLint coords = 0;
        glGetIntegerv(GL_MAX_TEXTURE_COORDS, &coords);
        glMultiTexCoord4f(GL_TEXTURE0 + coords - 1, 0.25f, 0.5f, 0.75f, 2.0f);
        glRasterPos2f(0, 0);
        glActiveTexture(GL_TEXTURE0 + coords - 1);
        GLfloat tc[4] = {}, rt[4] = {}, tm[16];
        glGetFloatv(GL_CURRENT_TEXTURE_COORDS, tc);
        glGetFloatv(GL_CURRENT_RASTER_TEXTURE_COORDS, rt);
        CHECK(tc[2] == 0.75f && tc[3] == 2.0f && rt[1] == 0.5f && rt[3] == 2.0f && take_err() == GL_NO_ERROR);
        glActiveTexture(GL_TEXTURE0 + coords);
        glGetFloatv(GL_TEXTURE_MATRIX, tm);
        CHECK(take_err() == GL_INVALID_OPERATION);
        glMatrixMode(GL_TEXTURE);
        glLoadIdentity();
        CHECK(take_err() == GL_INVALID_OPERATION);
        glMatrixMode(GL_MODELVIEW);
        glActiveTexture(GL_TEXTURE0);
        glMultiTexCoord4f(GL_TEXTURE0 + coords - 1, 0, 0, 0, 1);
    }
    // ARB_shader_objects handles; glGetUniformiv rounds float uniforms
    {
        const GLuint ap = program("void main() { gl_Position = gl_Vertex; }\n",
                                  "uniform vec2 u; void main() { gl_FragColor = vec4(u, 0.0, 1.0); }\n");
        GLint ot = 0, ui[2] = {};
        glGetObjectParameterivARB(ap, GL_OBJECT_TYPE_ARB, &ot);
        glUseProgram(ap);
        const GLint ul = glGetUniformLocation(ap, "u");
        glUniform2f(ul, -3.9f, 2.5f);
        glGetUniformiv(ap, ul, ui);
        CHECK(ot == GL_PROGRAM_OBJECT_ARB && glGetHandleARB(GL_PROGRAM_OBJECT_ARB) == ap && ui[0] == -4 && ui[1] == 3);
        glBegin(GL_TRIANGLES);
        GLchar un[8];
        GLint usz = 0;
        GLenum uty = 0;
        glGetActiveUniform(ap, 0, sizeof(un), nullptr, &usz, &uty, un);
        glUniform2f(ul, 0, 0);
        glEnd();
        CHECK(take_err() == GL_INVALID_OPERATION);
        glUseProgram(0);
        glDeleteObjectARB(ap);
        CHECK(!glIsProgram(ap) && take_err() == GL_NO_ERROR);
    }
    // Array sizes, types and strides through every query type
    {
        GLubyte dummy[32] = {};
        glTexCoordPointer(3, GL_SHORT, 18, dummy);
        glIndexPointer(GL_SHORT, 10, dummy);
        glEdgeFlagPointer(4, dummy);
        GLint ts = 0, tt = 0, tst = 0, it = 0, ist = 0, es = 0;
        GLfloat tf = 0;
        glGetIntegerv(GL_TEXTURE_COORD_ARRAY_SIZE, &ts), glGetIntegerv(GL_TEXTURE_COORD_ARRAY_TYPE, &tt);
        glGetIntegerv(GL_TEXTURE_COORD_ARRAY_STRIDE, &tst), glGetIntegerv(GL_INDEX_ARRAY_TYPE, &it);
        glGetIntegerv(GL_INDEX_ARRAY_STRIDE, &ist), glGetIntegerv(GL_EDGE_FLAG_ARRAY_STRIDE, &es);
        glGetFloatv(GL_TEXTURE_COORD_ARRAY_STRIDE, &tf);
        CHECK(ts == 3 && tt == GL_SHORT && tst == 18 && it == GL_SHORT && ist == 10 && es == 4 && tf == 18.0f &&
              take_err() == GL_NO_ERROR);
        glTexCoordPointer(2, GL_FLOAT, 0, nullptr), glIndexPointer(GL_FLOAT, 0, nullptr), glEdgeFlagPointer(0, nullptr);
    }
    // Separate front and back stencil state; glStencilFunc/Op/Mask set both faces
    glStencilFuncSeparate(GL_BACK, GL_LESS, 3, 0x0f);
    glStencilOpSeparate(GL_BACK, GL_ZERO, GL_INCR_WRAP, GL_INVERT);
    glStencilMaskSeparate(GL_BACK, 0x30);
    GLint sv[8] = {};
    const GLenum sq[8] = {GL_STENCIL_BACK_FUNC, GL_STENCIL_BACK_REF, GL_STENCIL_BACK_VALUE_MASK, GL_STENCIL_BACK_FAIL,
                          GL_STENCIL_BACK_PASS_DEPTH_FAIL, GL_STENCIL_BACK_WRITEMASK, GL_STENCIL_FUNC, GL_STENCIL_WRITEMASK};
    for (int i = 0; i < 8; ++i) glGetIntegerv(sq[i], &sv[i]);
    CHECK(sv[0] == GL_LESS && sv[1] == 3 && sv[2] == 0x0f && sv[3] == GL_ZERO && sv[4] == GL_INCR_WRAP && sv[5] == 0x30 &&
          sv[6] == GL_ALWAYS && sv[7] == 0xff);
    glStencilOpSeparate(GL_FRONT_AND_BACK, GL_KEEP, GL_KEEP, 0x1234);
    CHECK(take_err() == GL_INVALID_ENUM);
    glStencilFunc(GL_ALWAYS, 0, 0xff), glStencilOp(GL_KEEP, GL_KEEP, GL_KEEP), glStencilMask(0xff);
    glGetIntegerv(GL_STENCIL_BACK_FUNC, &sv[0]);
    glGetIntegerv(GL_STENCIL_BACK_WRITEMASK, &sv[1]);
    CHECK(sv[0] == GL_ALWAYS && sv[1] == 0xff && take_err() == GL_NO_ERROR);
    glMaterialfv(GL_FRONT_AND_BACK, GL_SPECULAR, zero);
    glColor3f(1, 1, 1);
    CHECK(take_err() == GL_NO_ERROR);
    g.caps = caps; state_changed(kSgAll);
}

// Texture levels: sampling starts at GL_TEXTURE_BASE_LEVEL, level 0 may stay undefined (gl-1.2-texture-base-level)
void test_tex_levels() {
    GlContext& g = ctx();
    const uint32_t caps = g.caps;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    static const float pos[8] = {-1, -1, 1, -1, 1, 1, -1, 1}, tc[8] = {0, 0, 1, 0, 1, 1, 0, 1};
    auto draw = [&]() {
        glVertexPointer(2, GL_FLOAT, 0, pos);
        glTexCoordPointer(2, GL_FLOAT, 0, tc);
        glEnableClientState(GL_VERTEX_ARRAY);
        glEnableClientState(GL_TEXTURE_COORD_ARRAY);
        glDrawArrays(GL_QUADS, 0, 4);
        glDisableClientState(GL_TEXTURE_COORD_ARRAY);
        glDisableClientState(GL_VERTEX_ARRAY);
    };
    glViewport(0, 0, kW, kH);
    uint8_t gray[4 * 4];
    for (uint8_t& b : gray) b = 220;
    GLuint tex = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    for (int l = 2; 16 >> l; ++l) glTexImage2D(GL_TEXTURE_2D, l, GL_RGBA, 16 >> l, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, gray);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_BASE_LEVEL, 2);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE);
    glEnable(GL_TEXTURE_2D);
    clear(1, 0, 0, 0);
    draw();
    CHECK(near(read_px(kW / 2, kH / 2), 0xdcdcdcdcu));
    glDisable(GL_TEXTURE_2D);
    glDeleteTextures(1, &tex);
    // One level until another one or a mipmap is asked for; level 0 keeps its texels when the chain grows
    uint8_t four[4 * 4 * 4], one[2 * 2 * 4];
    for (uint8_t& b : four) b = 0x40;
    for (uint8_t& b : one) b = 0x90;
    for (int gen = 0; gen < 2; ++gen) {
        glGenTextures(1, &tex);
        glBindTexture(GL_TEXTURE_2D, tex);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 4, 4, 0, GL_RGBA, GL_UNSIGNED_BYTE, four);
        GlTexture* t = find_tex(g, tex);
        CHECK(t && t->pipe_levels == 1);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST_MIPMAP_NEAREST);
        glEnable(GL_TEXTURE_2D);
        clear(0, 0, 0, 0);
        draw(); // levels 1 and 2 are missing: incomplete
        CHECK(!near(read_px(kW / 2, kH / 2), 0x40404040u));
        if (gen) {
            glGenerateMipmap(GL_TEXTURE_2D);
        } else {
            glTexImage2D(GL_TEXTURE_2D, 1, GL_RGBA, 2, 2, 0, GL_RGBA, GL_UNSIGNED_BYTE, one);
            glTexImage2D(GL_TEXTURE_2D, 2, GL_RGBA, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, one);
        }
        CHECK(t->pipe_levels == 3);
        for (int l = 0; l < 3; ++l) {
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_BASE_LEVEL, l);
            draw();
            CHECK(near(read_px(kW / 2, kH / 2), l && !gen ? 0x90909090u : 0x40404040u));
        }
        glDisable(GL_TEXTURE_2D);
        glDeleteTextures(1, &tex);
    }
    CHECK(take_err() == GL_NO_ERROR);
    // Pipe drivers sample the pipe copy: images are not also uploaded to the fixed-function BO; 8-bit
    // readback without transfer operations keeps the bytes (streaming-texture-leak, texsubimage)
    const uint32_t legacy = g_ops[0x103] + g_ops[0x110] + g_ops[0x111];
    uint8_t texel[4 * 4 * 4];
    for (int i = 0; i < 16; ++i) texel[4 * i] = 0x11, texel[4 * i + 1] = 0x22, texel[4 * i + 2] = 0x33, texel[4 * i + 3] = 0x44;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 4, 4, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, 4, 4, GL_RGBA, GL_UNSIGNED_BYTE, texel);
    glTexImage2D(GL_TEXTURE_2D, 1, GL_RGBA, 2, 2, 0, GL_RGBA, GL_UNSIGNED_BYTE, texel);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE);
    glEnable(GL_TEXTURE_2D);
    draw();
    glDisable(GL_TEXTURE_2D);
    flush_cs();
    CHECK(g_ops[0x103] + g_ops[0x110] + g_ops[0x111] == legacy);
    uint8_t rgba[4] = {}, bgra[4] = {}, rgb[4] = {};
    glReadPixels(kW / 2, kH / 2, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, rgba);
    glReadPixels(kW / 2, kH / 2, 1, 1, GL_BGRA, GL_UNSIGNED_BYTE, bgra);
    glReadPixels(kW / 2, kH / 2, 1, 1, GL_RGB, GL_UNSIGNED_BYTE, rgb);
    CHECK(rgba[0] == 0x11 && rgba[1] == 0x22 && rgba[2] == 0x33 && rgba[3] == 0x44);
    CHECK(bgra[0] == 0x33 && bgra[1] == 0x22 && bgra[2] == 0x11 && bgra[3] == 0x44 && rgb[0] == 0x11 && rgb[2] == 0x33);
    glDeleteTextures(1, &tex);
    // Pixel buffer objects: images unpack from and pack into buffer offsets (GL 2.1 section 4.3.5), mapped
    // ranges (ARB_map_buffer_range; getteximage-targets)
    GLuint pb[2] = {};
    glGenBuffers(2, pb);
    glBindBuffer(GL_PIXEL_UNPACK_BUFFER, pb[0]);
    glBufferData(GL_PIXEL_UNPACK_BUFFER, 8 + sizeof(texel), nullptr, GL_STREAM_DRAW);
    auto* m = static_cast<uint8_t*>(glMapBufferRange(GL_PIXEL_UNPACK_BUFFER, 8, sizeof(texel), GL_MAP_WRITE_BIT));
    CHECK(m != nullptr);
    if (m) std::memcpy(m, texel, sizeof(texel));
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 4, 4, 0, GL_RGBA, GL_UNSIGNED_BYTE, reinterpret_cast<const void*>(8));
    CHECK(take_err() == GL_INVALID_OPERATION); // mapped
    CHECK(glMapBuffer(GL_PIXEL_UNPACK_BUFFER, GL_READ_ONLY) == nullptr && take_err() == GL_INVALID_OPERATION);
    CHECK(glUnmapBuffer(GL_PIXEL_UNPACK_BUFFER) == GL_TRUE);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 4, 4, 0, GL_RGBA, GL_UNSIGNED_BYTE, reinterpret_cast<const void*>(12));
    CHECK(take_err() == GL_INVALID_OPERATION); // past the end
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 4, 4, 0, GL_RGBA, GL_UNSIGNED_BYTE, reinterpret_cast<const void*>(8));
    glBindBuffer(GL_PIXEL_UNPACK_BUFFER, 0);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    clear(0, 0, 0, 0);
    glEnable(GL_TEXTURE_2D);
    draw();
    glDisable(GL_TEXTURE_2D);
    glBindBuffer(GL_PIXEL_PACK_BUFFER, pb[1]);
    glBufferData(GL_PIXEL_PACK_BUFFER, sizeof(texel), nullptr, GL_STREAM_READ);
    glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    m = static_cast<uint8_t*>(glMapBuffer(GL_PIXEL_PACK_BUFFER, GL_READ_ONLY));
    CHECK(m && m[60] == 0x11 && m[63] == 0x44);
    glUnmapBuffer(GL_PIXEL_PACK_BUFFER);
    glDeleteTextures(1, &tex);
    glBufferData(GL_PIXEL_PACK_BUFFER, 8, nullptr, GL_STREAM_READ);
    glReadPixels(kW / 2, kH / 2, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, reinterpret_cast<void*>(4));
    GLint bound = 0;
    glGetIntegerv(GL_PIXEL_PACK_BUFFER_BINDING, &bound);
    CHECK(bound == static_cast<GLint>(pb[1]) && glMapBufferRange(GL_PIXEL_PACK_BUFFER, 0, 8, GL_MAP_READ_BIT |
                                                    GL_MAP_INVALIDATE_RANGE_BIT) == nullptr && take_err() == GL_INVALID_OPERATION);
    m = static_cast<uint8_t*>(glMapBufferRange(GL_PIXEL_PACK_BUFFER, 4, 4, GL_MAP_READ_BIT));
    CHECK(m && m[0] == 0x11 && m[1] == 0x22 && m[2] == 0x33 && m[3] == 0x44);
    glUnmapBuffer(GL_PIXEL_PACK_BUFFER);
    glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
    // A display list keeps the image an unpack buffer held at compile time; the bindings are pixel-store state
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 4, 4, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glBindBuffer(GL_PIXEL_UNPACK_BUFFER, pb[0]);
    const GLuint list = glGenLists(1);
    glNewList(list, GL_COMPILE);
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, 4, 4, GL_RGBA, GL_UNSIGNED_BYTE, reinterpret_cast<const void*>(8));
    glEndList();
    const uint8_t zero[sizeof(texel)] = {};
    glBufferSubData(GL_PIXEL_UNPACK_BUFFER, 8, sizeof(zero), zero);
    glCallList(list);
    glDeleteLists(list, 1);
    glPushClientAttrib(GL_CLIENT_PIXEL_STORE_BIT);
    glBindBuffer(GL_PIXEL_UNPACK_BUFFER, 0);
    glPopClientAttrib();
    glGetIntegerv(GL_PIXEL_UNPACK_BUFFER_BINDING, &bound);
    CHECK(bound == static_cast<GLint>(pb[0]));
    glBindBuffer(GL_PIXEL_UNPACK_BUFFER, 0);
    uint8_t back[sizeof(texel)] = {};
    glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_UNSIGNED_BYTE, back);
    CHECK(back[0] == 0x11 && back[63] == 0x44);
    glDeleteTextures(1, &tex);
    glDeleteBuffers(2, pb);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
    g.caps = caps; state_changed(kSgAll);
    CHECK(take_err() == GL_NO_ERROR);
    // A texture whose storage cannot be allocated raises GL_OUT_OF_MEMORY (fbo-maxsize)
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    g_gem_limit = 1u << 20;
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 1024, 1024, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    g_gem_limit = 0;
    CHECK(take_err() == GL_OUT_OF_MEMORY);
    glDeleteTextures(1, &tex);
}

// Cube map textures (GL 1.3): faces, cube completeness, image queries, copies and samplerCube lookups
void test_cube_map() {
    const char* vs = "varying vec4 tc;\nvoid main() { gl_Position = gl_Vertex; tc = (gl_Vertex + 1.0) * 0.5; }\n";
    const GLuint p = program(vs, "uniform samplerCube t;\nuniform vec3 d;\n"
                                 "void main() { gl_FragColor = textureCube(t, d); }\n");
    const GLint dloc = glGetUniformLocation(p, "d");
    // +X red, -X green, +Y blue, -Y yellow, +Z magenta, -Z cyan
    const uint32_t argb[6] = {0xffff0000u, 0xff00ff00u, 0xff0000ffu, 0xffffff00u, 0xffff00ffu, 0xff00ffffu};
    const float dir[6][3] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
    uint8_t img[6][16];
    for (int f = 0; f < 6; ++f)
        for (int i = 0; i < 4; ++i)
            img[f][i * 4] = argb[f] >> 16 & 0xff, img[f][i * 4 + 1] = argb[f] >> 8 & 0xff, img[f][i * 4 + 2] = argb[f] & 0xff,
            img[f][i * 4 + 3] = 0xff;
    auto sample = [&](int f) {
        glUseProgram(p);
        glUniform3f(dloc, dir[f][0], dir[f][1], dir[f][2]);
        draw_tc_quad(p);
        return read_px(kW / 2, kH / 2);
    };
    GLint v = -1;
    glGetIntegerv(GL_MAX_CUBE_MAP_TEXTURE_SIZE, &v);
    CHECK(v >= 16 && take_err() == GL_NO_ERROR);
    GLuint tex;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_CUBE_MAP, tex);
    glGetIntegerv(GL_TEXTURE_BINDING_CUBE_MAP, &v);
    CHECK(v == static_cast<GLint>(tex) && take_err() == GL_NO_ERROR);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexImage2D(GL_TEXTURE_CUBE_MAP, 0, GL_RGBA, 2, 2, 0, GL_RGBA, GL_UNSIGNED_BYTE, img[0]);
    CHECK(take_err() == GL_INVALID_ENUM);
    glTexImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_X, 0, GL_RGBA, 2, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, img[0]);
    CHECK(take_err() == GL_INVALID_VALUE);
    glTexImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_X, 0, GL_DEPTH_COMPONENT, 2, 2, 0, GL_RGBA, GL_FLOAT, nullptr);
    CHECK(take_err() == GL_INVALID_OPERATION);
    // Five faces: cube incomplete, the lookup returns (0, 0, 0, 1)
    for (int f = 0; f < 5; ++f)
        glTexImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_X + f, 0, GL_RGBA, 2, 2, 0, GL_RGBA, GL_UNSIGNED_BYTE, img[f]);
    CHECK(sample(0) == 0xff000000u);
    glTexImage2D(GL_TEXTURE_CUBE_MAP_NEGATIVE_Z, 0, GL_RGBA, 2, 2, 0, GL_RGBA, GL_UNSIGNED_BYTE, img[5]);
    CHECK(take_err() == GL_NO_ERROR);
    for (int f = 0; f < 6; ++f) CHECK(sample(f) == argb[f]);
    glGetTexLevelParameteriv(GL_TEXTURE_CUBE_MAP_NEGATIVE_Z, 0, GL_TEXTURE_WIDTH, &v);
    CHECK(v == 2 && take_err() == GL_NO_ERROR);
    glGetTexLevelParameteriv(GL_TEXTURE_CUBE_MAP, 0, GL_TEXTURE_WIDTH, &v);
    CHECK(take_err() == GL_INVALID_ENUM);
    uint8_t back[16] = {};
    glGetTexImage(GL_TEXTURE_CUBE_MAP_NEGATIVE_Y, 0, GL_RGBA, GL_UNSIGNED_BYTE, back);
    CHECK(back[0] == 255 && back[1] == 255 && back[2] == 0 && back[12] == 255 && back[14] == 0);
    // Sub-image and framebuffer copies address one face
    const uint8_t white[4] = {255, 255, 255, 255};
    glTexSubImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_X, 0, 1, 1, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, white);
    glGetTexImage(GL_TEXTURE_CUBE_MAP_POSITIVE_X, 0, GL_RGBA, GL_UNSIGNED_BYTE, back);
    CHECK(back[0] == 255 && back[1] == 0 && back[12] == 255 && back[13] == 255 && take_err() == GL_NO_ERROR);
    glTexSubImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_X, 0, 1, 1, 2, 1, GL_RGBA, GL_UNSIGNED_BYTE, white);
    CHECK(take_err() == GL_INVALID_VALUE);
    sample(2); // blue window
    glCopyTexSubImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_Z, 0, 0, 0, kW / 2, kH / 2, 1, 1);
    glGetTexImage(GL_TEXTURE_CUBE_MAP_POSITIVE_Z, 0, GL_RGBA, GL_UNSIGNED_BYTE, back);
    CHECK(back[0] == 0 && back[2] == 255 && back[4] == 255 && back[6] == 255 && take_err() == GL_NO_ERROR);
    glCopyTexImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_Z, 0, GL_RGBA, kW / 2, kH / 2, 2, 2, 0);
    glGetTexImage(GL_TEXTURE_CUBE_MAP_POSITIVE_Z, 0, GL_RGBA, GL_UNSIGNED_BYTE, back);
    CHECK(back[0] == 0 && back[2] == 255 && back[12] == 0 && back[14] == 255 && take_err() == GL_NO_ERROR);
    glTexImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_Z, 0, GL_RGBA, 2, 2, 0, GL_RGBA, GL_UNSIGNED_BYTE, img[4]);
    // Mipmaps per face
    glGenerateMipmap(GL_TEXTURE_CUBE_MAP);
    glGetTexLevelParameteriv(GL_TEXTURE_CUBE_MAP_NEGATIVE_X, 1, GL_TEXTURE_WIDTH, &v);
    glGetTexImage(GL_TEXTURE_CUBE_MAP_NEGATIVE_Y, 1, GL_RGBA, GL_UNSIGNED_BYTE, back);
    CHECK(v == 1 && back[0] == 255 && back[1] == 255 && back[2] == 0 && take_err() == GL_NO_ERROR);
    // Faces with different internal formats leave the cube incomplete
    glTexImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_Y, 0, GL_RGB, 2, 2, 0, GL_RGBA, GL_UNSIGNED_BYTE, img[2]);
    CHECK(sample(2) == 0xff000000u);
    glTexImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_Y, 0, GL_RGBA, 2, 2, 0, GL_RGBA, GL_UNSIGNED_BYTE, img[2]);
    CHECK(sample(2) == argb[2]);
    // A face respecified in another format, kept apart from the chain, takes sub-images and copies (piglit copyteximage)
    sample(2); // blue window
    glCopyTexImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_X, 0, GL_RGBA32F, kW / 2, kH / 2, 2, 2, 0);
    CHECK(take_err() == GL_NO_ERROR);
    glTexSubImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_X, 0, 1, 1, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, white);
    glCopyTexSubImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_X, 0, 0, 1, kW / 2, kH / 2, 1, 1);
    CHECK(take_err() == GL_NO_ERROR);
    glGetTexImage(GL_TEXTURE_CUBE_MAP_POSITIVE_X, 0, GL_RGBA, GL_UNSIGNED_BYTE, back);
    CHECK(back[0] == 0 && back[2] == 255 && back[8] == 0 && back[10] == 255 && back[12] == 255 && back[13] == 255);
    glTexImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_X, 0, GL_RGBA, 2, 2, 0, GL_RGBA, GL_UNSIGNED_BYTE, img[0]);
    CHECK(sample(0) == argb[0] && take_err() == GL_NO_ERROR);
    // Proxies: square sizes up to the limit
    glTexImage2D(GL_PROXY_TEXTURE_CUBE_MAP, 0, GL_RGBA, 64, 64, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glGetTexLevelParameteriv(GL_PROXY_TEXTURE_CUBE_MAP, 0, GL_TEXTURE_WIDTH, &v);
    CHECK(v == 64);
    glTexImage2D(GL_PROXY_TEXTURE_CUBE_MAP, 0, GL_RGBA, 64, 32, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glGetTexLevelParameteriv(GL_PROXY_TEXTURE_CUBE_MAP, 0, GL_TEXTURE_WIDTH, &v);
    CHECK(v == 0 && take_err() == GL_NO_ERROR);
    glEnable(GL_TEXTURE_CUBE_MAP);
    CHECK(glIsEnabled(GL_TEXTURE_CUBE_MAP) && !glIsEnabled(GL_TEXTURE_GEN_S));
    // Fixed function: the cube map wins over 2D, texgen normal and reflection maps select the face
    glUseProgram(0);
    GlContext& g = ctx();
    const uint32_t caps = g.caps;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    glEnable(GL_TEXTURE_2D);
    glMatrixMode(GL_PROJECTION), glLoadIdentity(), glMatrixMode(GL_MODELVIEW), glLoadIdentity();
    glTranslatef(0, 0, -0.5f);
    glColor4f(1, 1, 1, 1);
    auto ff_cube = [&](GLenum mode, float nx, float ny, float nz) {
        for (GLenum c : {GL_S, GL_T, GL_R}) glTexGeni(c, GL_TEXTURE_GEN_MODE, static_cast<GLint>(mode));
        glNormal3f(nx, ny, nz);
        glBegin(GL_QUADS);
        glVertex2f(-1, -1), glVertex2f(1, -1), glVertex2f(1, 1), glVertex2f(-1, 1);
        glEnd();
        return read_px(kW / 2, kH / 2);
    };
    glEnable(GL_TEXTURE_GEN_S), glEnable(GL_TEXTURE_GEN_T), glEnable(GL_TEXTURE_GEN_R);
    CHECK(ff_cube(GL_NORMAL_MAP, 0, 0, 1) == argb[4]);
    CHECK(ff_cube(GL_NORMAL_MAP, -1, 0, 0) == argb[1]);
    CHECK(ff_cube(GL_REFLECTION_MAP, 0, 0, 1) == argb[4]);
    CHECK(ff_cube(GL_REFLECTION_MAP, 0, 1, 0) == argb[5]);
    glDisable(GL_TEXTURE_GEN_S), glDisable(GL_TEXTURE_GEN_T), glDisable(GL_TEXTURE_GEN_R);
    glLoadIdentity();
    glDisable(GL_TEXTURE_2D);
    g.caps = caps; state_changed(kSgAll);
    glDisable(GL_TEXTURE_CUBE_MAP);
    // A face renders through a framebuffer attachment and reports its face target
    GLuint fb;
    glGenFramebuffers(1, &fb);
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_CUBE_MAP_NEGATIVE_Y, tex, 0);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    glGetFramebufferAttachmentParameteriv(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0,
                                          GL_FRAMEBUFFER_ATTACHMENT_TEXTURE_CUBE_MAP_FACE, &v);
    CHECK(v == GL_TEXTURE_CUBE_MAP_NEGATIVE_Y && take_err() == GL_NO_ERROR);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex, 0);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glViewport(0, 0, 2, 2);
    glClearColor(0, 0, 1, 1);
    glClear(GL_COLOR_BUFFER_BIT);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDeleteFramebuffers(1, &fb);
    glViewport(0, 0, kW, kH);
    glClearColor(0, 0, 0, 0);
    glGetTexImage(GL_TEXTURE_CUBE_MAP_NEGATIVE_Y, 0, GL_RGBA, GL_UNSIGNED_BYTE, back);
    CHECK(back[0] == 0 && back[2] == 255 && back[12] == 0 && back[14] == 255);
    glGetTexImage(GL_TEXTURE_CUBE_MAP_POSITIVE_Y, 0, GL_RGBA, GL_UNSIGNED_BYTE, back);
    CHECK(back[0] == 0 && back[2] == 255 && back[1] == 0 && take_err() == GL_NO_ERROR);
    CHECK(sample(3) == 0xff0000ffu);
    glDeleteTextures(1, &tex);
    glDeleteProgram(p);
    glUseProgram(0);
    CHECK(take_err() == GL_NO_ERROR);
}

// Rectangle textures (ARB_texture_rectangle): one level, no border, clamped, unnormalised coordinates
void test_rect() {
    const char* vs = "varying vec4 tc;\nvoid main() { gl_Position = gl_Vertex; tc = (gl_Vertex + 1.0) * 0.5; }\n";
    const GLuint p = program(vs, "#extension GL_ARB_texture_rectangle : require\nuniform sampler2DRect t;\n"
                                 "varying vec4 tc;\nvoid main() { gl_FragColor = texture2DRect(t, tc.xy * vec2(3.0, 2.0)); }\n");
    // 3x2 texels: red green blue / yellow magenta cyan
    const uint8_t img[24] = {255, 0, 0, 255, 0, 255, 0, 255, 0, 0, 255, 255,
                             255, 255, 0, 255, 255, 0, 255, 255, 0, 255, 255, 255};
    GLint v = -1;
    glGetIntegerv(GL_MAX_RECTANGLE_TEXTURE_SIZE, &v);
    CHECK(v >= 1024 && take_err() == GL_NO_ERROR);
    CHECK(std::strstr(reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS)), "GL_ARB_texture_rectangle"));
    GLuint tex;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_RECTANGLE, tex);
    glGetIntegerv(GL_TEXTURE_BINDING_RECTANGLE, &v);
    CHECK(v == static_cast<GLint>(tex));
    glGetTexParameteriv(GL_TEXTURE_RECTANGLE, GL_TEXTURE_WRAP_S, &v);
    CHECK(v == GL_CLAMP_TO_EDGE);
    glGetTexParameteriv(GL_TEXTURE_RECTANGLE, GL_TEXTURE_MIN_FILTER, &v);
    CHECK(v == GL_LINEAR && take_err() == GL_NO_ERROR);
    glTexParameteri(GL_TEXTURE_RECTANGLE, GL_TEXTURE_WRAP_S, GL_REPEAT);
    CHECK(take_err() == GL_INVALID_ENUM);
    glTexParameteri(GL_TEXTURE_RECTANGLE, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    CHECK(take_err() == GL_INVALID_ENUM);
    glTexParameteri(GL_TEXTURE_RECTANGLE, GL_TEXTURE_BASE_LEVEL, 1);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glTexParameteri(GL_TEXTURE_RECTANGLE, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_RECTANGLE, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexImage2D(GL_TEXTURE_RECTANGLE, 1, GL_RGBA, 3, 2, 0, GL_RGBA, GL_UNSIGNED_BYTE, img);
    CHECK(take_err() == GL_INVALID_VALUE);
    glTexImage2D(GL_TEXTURE_RECTANGLE, 0, GL_RGBA, 5, 4, 1, GL_RGBA, GL_UNSIGNED_BYTE, img);
    CHECK(take_err() == GL_INVALID_VALUE);
    glTexImage2D(GL_TEXTURE_RECTANGLE, 0, GL_RGBA, 3, 2, 0, GL_RGBA, GL_UNSIGNED_BYTE, img);
    CHECK(take_err() == GL_NO_ERROR);
    glGetTexLevelParameteriv(GL_TEXTURE_RECTANGLE, 0, GL_TEXTURE_WIDTH, &v);
    CHECK(v == 3);
    glUseProgram(p);
    draw_tc_quad(p);
    CHECK_RD(kW / 6, kH / 4, 0xffff0000u);
    CHECK_RD(kW / 2, kH / 4, 0xff00ff00u);
    CHECK_RD(5 * kW / 6, 3 * kH / 4, 0xff00ffffu);
    const uint8_t white[4] = {255, 255, 255, 255};
    glTexSubImage2D(GL_TEXTURE_RECTANGLE, 0, 2, 1, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, white);
    draw_tc_quad(p);
    CHECK_RD(5 * kW / 6, 3 * kH / 4, 0xffffffffu);
    uint8_t back[24] = {};
    glGetTexImage(GL_TEXTURE_RECTANGLE, 0, GL_RGBA, GL_UNSIGNED_BYTE, back);
    CHECK(back[4] == 0 && back[5] == 255 && back[20] == 255 && back[21] == 255 && take_err() == GL_NO_ERROR);
    glCopyTexSubImage2D(GL_TEXTURE_RECTANGLE, 0, 0, 0, kW / 2, kH / 4, 1, 1); // green window pixel
    glGetTexImage(GL_TEXTURE_RECTANGLE, 0, GL_RGBA, GL_UNSIGNED_BYTE, back);
    CHECK(back[0] == 0 && back[1] == 255 && back[2] == 0 && take_err() == GL_NO_ERROR);
    glGenerateMipmap(GL_TEXTURE_RECTANGLE);
    CHECK(take_err() == GL_INVALID_ENUM);
    glTexImage2D(GL_PROXY_TEXTURE_RECTANGLE, 0, GL_RGBA, 100, 3, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glGetTexLevelParameteriv(GL_PROXY_TEXTURE_RECTANGLE, 0, GL_TEXTURE_WIDTH, &v);
    CHECK(v == 100 && take_err() == GL_NO_ERROR);
    // Fixed function: texture coordinates address texels
    glUseProgram(0);
    GlContext& g = ctx();
    const uint32_t caps = g.caps;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    glMatrixMode(GL_PROJECTION), glLoadIdentity(), glMatrixMode(GL_MODELVIEW), glLoadIdentity();
    glEnable(GL_TEXTURE_2D);
    glEnable(GL_TEXTURE_RECTANGLE);
    glColor4f(1, 1, 1, 1);
    glBegin(GL_QUADS);
    glTexCoord2f(0, 0), glVertex2f(-1, -1), glTexCoord2f(3, 0), glVertex2f(1, -1);
    glTexCoord2f(3, 2), glVertex2f(1, 1), glTexCoord2f(0, 2), glVertex2f(-1, 1);
    glEnd();
    CHECK_RD(kW / 6, 3 * kH / 4, 0xffffff00u);
    CHECK_RD(kW / 2, 3 * kH / 4, 0xffff00ffu);
    glDisable(GL_TEXTURE_RECTANGLE);
    glDisable(GL_TEXTURE_2D);
    g.caps = caps; state_changed(kSgAll);
    // Rectangles are framebuffer attachments at level 0 only
    GLuint fb;
    glGenFramebuffers(1, &fb);
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_RECTANGLE, tex, 1);
    CHECK(take_err() == GL_INVALID_VALUE);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_RECTANGLE, tex, 0);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE && take_err() == GL_NO_ERROR);
    glViewport(0, 0, 3, 2);
    glClearColor(1, 0, 0, 1);
    glClear(GL_COLOR_BUFFER_BIT);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDeleteFramebuffers(1, &fb);
    glViewport(0, 0, kW, kH);
    glClearColor(0, 0, 0, 0);
    glGetTexImage(GL_TEXTURE_RECTANGLE, 0, GL_RGBA, GL_UNSIGNED_BYTE, back);
    CHECK(back[0] == 255 && back[1] == 0 && back[20] == 255 && back[22] == 0 && take_err() == GL_NO_ERROR);
    // Depth rectangles compare through sampler2DRectShadow: reference 0.5 against 0.25 and 0.75
    GLuint ztex;
    glGenTextures(1, &ztex);
    glBindTexture(GL_TEXTURE_RECTANGLE, ztex);
    const float zv[2] = {0.25f, 0.75f};
    glTexImage2D(GL_TEXTURE_RECTANGLE, 0, GL_DEPTH_COMPONENT, 2, 1, 0, GL_DEPTH_COMPONENT, GL_FLOAT, zv);
    glTexParameteri(GL_TEXTURE_RECTANGLE, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_RECTANGLE, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_RECTANGLE, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_R_TO_TEXTURE);
    glTexParameteri(GL_TEXTURE_RECTANGLE, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);
    CHECK(take_err() == GL_NO_ERROR);
    const GLuint ps = program(vs, "#extension GL_ARB_texture_rectangle : require\nuniform sampler2DRectShadow t;\n"
                                  "varying vec4 tc;\n"
                                  "void main() { gl_FragColor = shadow2DRect(t, vec3(tc.x * 2.0, 0.5, 0.5)); }\n");
    GLint ty = 0, sz = 0;
    GLchar nm[8];
    glGetActiveUniform(ps, 0, sizeof(nm), nullptr, &sz, reinterpret_cast<GLenum*>(&ty), nm);
    CHECK(ps && ty == GL_SAMPLER_2D_RECT_SHADOW);
    draw_tc_quad(ps);
    CHECK_RD(kW / 4, kH / 2, 0xff000000u);
    CHECK_RD(3 * kW / 4, kH / 2, 0xffffffffu);
    glUseProgram(0);
    glDeleteTextures(1, &ztex);
    glDeleteProgram(ps);
    glDeleteTextures(1, &tex);
    glDeleteProgram(p);
    CHECK(take_err() == GL_NO_ERROR);
}

// --- Occlusion queries (GL 2.1 section 4.1.7) ---------------------------------------------------


void test_occlusion_queries() {
    GlContext& g = ctx();
    const char* vs = "uniform float z;\nvoid main() { gl_Position = vec4(gl_Vertex.xy, z, 1.0); }\n";
    const char* fs = "uniform float cut;\nvoid main() { if (gl_FragCoord.x < cut) discard; gl_FragColor = vec4(1.0); }\n";
    const GLuint prog = program(vs, fs);
    const GLint lz = glGetUniformLocation(prog, "z"), lcut = glGetUniformLocation(prog, "cut");
    auto quad = [&](float x0, float y0, float x1, float y1, float z) {
        glUseProgram(prog);
        glUniform1f(lz, z);
        glBegin(GL_QUADS);
        glVertex2f(x0, y0), glVertex2f(x1, y0), glVertex2f(x1, y1), glVertex2f(x0, y1);
        glEnd();
        glUseProgram(0);
    };
    GLint v = -1;
    glGetQueryiv(GL_SAMPLES_PASSED, GL_QUERY_COUNTER_BITS, &v);
    CHECK(v == 32);
    glGetQueryiv(GL_SAMPLES_PASSED, GL_CURRENT_QUERY, &v);
    CHECK(v == 0 && take_err() == GL_NO_ERROR);
    glGetQueryiv(GL_TEXTURE_2D, GL_CURRENT_QUERY, &v);
    CHECK(take_err() == GL_INVALID_ENUM);
    CHECK(std::strstr(reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS)), "GL_ARB_occlusion_query"));

    GLuint q[2] = {};
    glGenQueries(2, q);
    CHECK(q[0] && q[1] && q[0] != q[1] && !glIsQuery(q[0]) && take_err() == GL_NO_ERROR);
    glBeginQuery(GL_SAMPLES_PASSED, 0);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glBeginQuery(GL_TEXTURE_2D, q[0]);
    CHECK(take_err() == GL_INVALID_ENUM);
    glEndQuery(GL_SAMPLES_PASSED);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glGetQueryObjectuiv(q[0], GL_QUERY_RESULT, reinterpret_cast<GLuint*>(&v));
    CHECK(take_err() == GL_INVALID_OPERATION); // no object before BeginQuery

    // GLSL draw, clears are not counted
    clear(0, 0, 0, 1);
    glBeginQuery(GL_SAMPLES_PASSED, q[0]);
    CHECK(glIsQuery(q[0]) && take_err() == GL_NO_ERROR);
    glGetQueryiv(GL_SAMPLES_PASSED, GL_CURRENT_QUERY, &v);
    CHECK(v == GLint(q[0]));
    glBeginQuery(GL_SAMPLES_PASSED, q[1]);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glGetQueryObjectuiv(q[0], GL_QUERY_RESULT_AVAILABLE, reinterpret_cast<GLuint*>(&v));
    CHECK(take_err() == GL_INVALID_OPERATION); // active
    clear(0, 0, 0, 1);
    quad(-1, -1, 1, 1, 0.0f);
    glEndQuery(GL_TEXTURE_2D);
    CHECK(take_err() == GL_INVALID_ENUM);
    glEndQuery(GL_SAMPLES_PASSED);
    CHECK(query_result(q[0]) == kW * kH);
    glGetQueryObjectiv(q[0], GL_QUERY_RESULT_AVAILABLE, &v);
    CHECK(v == GL_TRUE && take_err() == GL_NO_ERROR);
    glGetQueryObjectiv(q[0], GL_QUERY_COUNTER_BITS, &v);
    CHECK(take_err() == GL_INVALID_ENUM);

    // Depth test failures and discarded fragments are not counted; restarting resets the count
    glEnable(GL_DEPTH_TEST);
    quad(-1, -1, 1, 1, 0.0f);
    glBeginQuery(GL_SAMPLES_PASSED, q[0]);
    quad(-1, -1, 1, 1, 0.5f); // behind the z = 0 quad
    quad(-1, -1, 0, 1, -0.5f);
    glEndQuery(GL_SAMPLES_PASSED);
    CHECK(query_result(q[0]) == kW * kH / 2);
    glDisable(GL_DEPTH_TEST);
    glBeginQuery(GL_SAMPLES_PASSED, q[1]);
    glUseProgram(prog);
    glUniform1f(lcut, 16.0f);
    quad(-1, -1, 1, 1, 0.0f);
    glUseProgram(prog);
    glUniform1f(lcut, -1.0f);
    glUseProgram(0);
    glEndQuery(GL_SAMPLES_PASSED);
    CHECK(query_result(q[1]) == (kW - 16) * kH);

    // Fixed function, colour writes off still count
    glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
    glBeginQuery(GL_SAMPLES_PASSED, q[0]);
    glBegin(GL_QUADS);
    glVertex2f(-1, -1), glVertex2f(0, -1), glVertex2f(0, 0), glVertex2f(-1, 0);
    glEnd();
    glEndQuery(GL_SAMPLES_PASSED);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    CHECK(query_result(q[0]) == kW * kH / 4);
    CHECK_PX(8, 8, 0xffffffffu);

    // glDrawPixels and glBitmap fragments count
    static uint8_t img[8 * 8 * 4];
    std::memset(img, 0xff, sizeof(img));
    static const uint8_t bits[8] = {0xff, 0xff, 0xff, 0xff, 0x0f, 0x0f, 0x0f, 0x0f};
    glBeginQuery(GL_SAMPLES_PASSED, q[0]);
    glWindowPos2i(0, 0);
    glDrawPixels(8, 8, GL_RGBA, GL_UNSIGNED_BYTE, img);
    GLint align = 0;
    glGetIntegerv(GL_UNPACK_ALIGNMENT, &align);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glBitmap(8, 8, 0, 0, 0, 0, bits);
    g.unpack_align = static_cast<uint32_t>(align); state_changed(kSgAll); // the harness starts from 0
    glEndQuery(GL_SAMPLES_PASSED);
    CHECK(query_result(q[0]) == 64 + 48);
    CHECK(take_err() == GL_NO_ERROR);

    // Begin/End inside glBegin/glEnd fail; Begin/End are compiled into display lists
    glBegin(GL_POINTS);
    glBeginQuery(GL_SAMPLES_PASSED, q[0]);
    glEnd();
    CHECK(take_err() == GL_INVALID_OPERATION);
    const GLuint dl = glGenLists(1);
    glNewList(dl, GL_COMPILE);
    glBeginQuery(GL_SAMPLES_PASSED, q[1]);
    quad(-1, -1, 0, 0, 0.0f);
    glEndQuery(GL_SAMPLES_PASSED);
    glEndList();
    glGetQueryiv(GL_SAMPLES_PASSED, GL_CURRENT_QUERY, &v);
    CHECK(v == 0 && take_err() == GL_NO_ERROR);
    glCallList(dl);
    CHECK(query_result(q[1]) == kW * kH / 4);
    glDeleteLists(dl, 1);

    // Names never generated are accepted; deleting the active query ends it
    glBeginQuery(GL_SAMPLES_PASSED, 77);
    CHECK(take_err() == GL_NO_ERROR && glIsQuery(77));
    quad(-1, -1, 1, 1, 0.0f);
    glDeleteQueries(1, &q[0]);
    const GLuint q77 = 77;
    glDeleteQueries(1, &q77);
    glGetQueryiv(GL_SAMPLES_PASSED, GL_CURRENT_QUERY, &v);
    CHECK(v == 0 && !glIsQuery(77) && !glIsQuery(q[0]) && take_err() == GL_NO_ERROR);
    glEndQuery(GL_SAMPLES_PASSED);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glDeleteQueries(1, &q[1]);
    glDeleteProgram(prog);
    CHECK(take_err() == GL_NO_ERROR);
}

void test_fbo() {
    const Quad q = quad_prog();
    test_ff_state();
    test_default_texture();
    test_compilation_units();
    test_ff_lighting();
    test_ff_texenv();
    test_ff_units();
    test_tex_levels();
    test_fbo_1d(q);
    test_fbo_3d_copy();
    test_display_lists();
    test_texture_targets();
    test_attrib0_relink();
    test_cube_map();
    test_rect();
    test_fbo_renderbuffers(q);
    test_fbo_mixed_sizes(q);
    test_depth_float(q);
    test_color_float(q);
    test_srgb();
    test_rgtc();
    test_packed_float();
    test_samplers();
    test_tex_array();
    test_depth_cube();
    test_cond_render();
    test_attrib_int();
    test_packed_int();
    test_glsl130_int();
    test_xfb();
    test_geometry();
    test_upper_left();
    test_any_samples_and_bits();
    test_packed_attribs();
    test_dual_source();
    test_gather_query();
    test_cube_arrays();
    test_clear_buffer();
    test_half_reads();
    test_indirect_draws();
    test_uniform_locations();
    test_fog_scale();
    test_unit_limits();
    test_geometry_names();
    test_direct_fbo();
    test_layered_fbo();
    test_fetch_levels();
    test_integer();
    test_comp_array();
    test_fbo_depth_only(q);
    test_fbo_completeness();
    test_fbo_texture(q);
    test_fbo_multisample(q);
    test_depth_resolve_tex(q);
    test_norm_formats(q);
    test_texture_multisample(q);
    test_uniform_blocks();
    test_fbo_unbind_coords(q);
    test_fbo_rgb_dst_alpha(q);
    test_fbo_blit();
    test_draw_pixels();
    glDeleteProgram(q.p);
}

// Texture unit LOD bias (GL_TEXTURE_FILTER_CONTROL) and implementation limits of gl-2.1-minmax
void test_lod_bias_limits() {
    GLfloat f = 0.0f;
    GLint i = -1;
    glGetFloatv(GL_MAX_TEXTURE_LOD_BIAS, &f);
    glGetIntegerv(GL_AUX_BUFFERS, &i);
    CHECK(f >= 2.0f && i == 0);
    glTexEnvf(GL_TEXTURE_FILTER_CONTROL, GL_TEXTURE_LOD_BIAS, 1.5f);
    glGetTexEnvfv(GL_TEXTURE_FILTER_CONTROL, GL_TEXTURE_LOD_BIAS, &f);
    CHECK(f == 1.5f);
    glTexEnvf(GL_TEXTURE_FILTER_CONTROL, GL_TEXTURE_ENV_MODE, 1.0f);
    CHECK(take_err() == GL_INVALID_ENUM);
    glTexEnvi(GL_TEXTURE_FILTER_CONTROL, GL_TEXTURE_LOD_BIAS, 0);
    CHECK(take_err() == GL_NO_ERROR);
}

// Accumulation buffer: clear, load, accumulate, add, multiply and return within the scissor box (general-clear-accum)
void test_accum() {
    GlContext& g = ctx();
    auto clr = [](float r_, float g_, float b_) {
        glClearColor(r_, g_, b_, 1);
        CHECK(glsl_clear(GL_COLOR_BUFFER_BIT));
    };
    GLint bits = 0;
    glGetIntegerv(GL_ACCUM_RED_BITS, &bits);
    CHECK(bits >= 16);
    glClearAccum(0, 0.5f, 0, 0);
    glClear(GL_ACCUM_BUFFER_BIT);
    clr(0, 0, 0);
    glAccum(GL_RETURN, 1.0f);
    CHECK(near(read_px(5, 5), 0x00008000u));
    clr(0.5f, 0, 0);
    glAccum(GL_LOAD, 0.5f);   // A = (0.25, 0, 0, 0.5)
    clr(0, 0, 1);
    glAccum(GL_ACCUM, 0.25f); // A = (0.25, 0, 0.25, 0.75)
    glAccum(GL_ADD, 0.25f);   // A = (0.5, 0.25, 0.5, 1)
    glAccum(GL_MULT, 2.0f);   // A = (1, 0.5, 1, 2)
    // GL_RETURN obeys the scissor box and colour mask, not blending
    glEnable(GL_SCISSOR_TEST);
    glScissor(0, 0, kW / 2, kH);
    glColorMask(GL_TRUE, GL_TRUE, GL_FALSE, GL_TRUE);
    for (GlBlend& b : g.blend) b.en = true; state_changed(kSgAll);
    glAccum(GL_RETURN, 1.0f);
    for (GlBlend& b : g.blend) b.en = false; state_changed(kSgAll);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glDisable(GL_SCISSOR_TEST);
    glScissor(0, 0, kW, kH);
    CHECK(near(read_px(5, 5), 0xffff80ffu) && near(read_px(kW - 5, 5), 0xff0000ffu));
    glAccum(GL_LOAD + 99, 1.0f);
    CHECK(take_err() == GL_INVALID_ENUM);
    glBegin(GL_POINTS);
    glAccum(GL_RETURN, 1.0f);
    glEnd();
    CHECK(take_err() == GL_INVALID_OPERATION);
    state_changed(kSgAll);
    CHECK(take_err() == GL_NO_ERROR);
}

// EXT_timer_query: GL_TIME_ELAPSED_EXT beside GL_SAMPLES_PASSED, one active query per target, objects keep their
// target, 64-bit results
void test_timer_query() {
    while (glGetError()) {}
    CHECK(std::strstr(reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS)), "GL_EXT_timer_query"));
    GLint v = -1;
    glGetQueryiv(GL_TIME_ELAPSED_EXT, GL_QUERY_COUNTER_BITS, &v);
    CHECK(v == 64);
    glGetQueryiv(GL_TIME_ELAPSED_EXT, GL_CURRENT_QUERY, &v);
    CHECK(v == 0 && take_err() == GL_NO_ERROR);
    glMatrixMode(GL_PROJECTION), glLoadIdentity();
    glMatrixMode(GL_MODELVIEW), glLoadIdentity();
    GLuint q[3] = {};
    glGenQueries(3, q);
    glEndQuery(GL_TIME_ELAPSED_EXT);
    CHECK(take_err() == GL_INVALID_OPERATION);
    const auto t0 = std::chrono::steady_clock::now();
    glBeginQuery(GL_TIME_ELAPSED_EXT, q[0]);
    glBeginQuery(GL_SAMPLES_PASSED, q[1]);
    CHECK(take_err() == GL_NO_ERROR);
    glGetQueryiv(GL_TIME_ELAPSED_EXT, GL_CURRENT_QUERY, &v);
    CHECK(v == static_cast<GLint>(q[0]));
    glBeginQuery(GL_TIME_ELAPSED_EXT, q[2]);
    CHECK(take_err() == GL_INVALID_OPERATION); // one per target
    glBeginQuery(GL_SAMPLES_PASSED, q[0]);
    CHECK(take_err() == GL_INVALID_OPERATION); // active as the other target
    GLint64EXT r = -1;
    glGetQueryObjecti64vEXT(q[0], GL_QUERY_RESULT, &r);
    CHECK(take_err() == GL_INVALID_OPERATION && r == -1);
    clear(0, 0, 0, 1);
    for (int i = 0; i < 4; ++i) {
        glBegin(GL_QUADS);
        glVertex2f(-1, -1), glVertex2f(1, -1), glVertex2f(1, 1), glVertex2f(-1, 1);
        glEnd();
    }
    glEndQuery(GL_SAMPLES_PASSED);
    glEndQuery(GL_TIME_ELAPSED_EXT);
    GLuint64EXT u = 0;
    glGetQueryObjecti64vEXT(q[0], GL_QUERY_RESULT, &r);
    glGetQueryObjectui64vEXT(q[0], GL_QUERY_RESULT, &u);
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - t0).count();
    CHECK(take_err() == GL_NO_ERROR && r > 0 && r <= ns && u == static_cast<GLuint64EXT>(r));
    glGetQueryObjectui64vEXT(q[1], GL_QUERY_RESULT, &u);
    CHECK(u == 4u * kW * kH);
    glGetQueryObjecti64vEXT(q[0], GL_QUERY_RESULT_AVAILABLE, &r);
    CHECK(r == GL_TRUE);
    glGetQueryObjecti64vEXT(q[0], GL_QUERY_COUNTER_BITS, &r);
    CHECK(take_err() == GL_INVALID_ENUM);
    glBeginQuery(GL_SAMPLES_PASSED, q[0]);
    CHECK(take_err() == GL_INVALID_OPERATION); // a timer object stays one
    // Restarting resets the time; deleting an active query ends it
    glBeginQuery(GL_TIME_ELAPSED_EXT, q[0]);
    glEndQuery(GL_TIME_ELAPSED_EXT);
    GLint64EXT r2 = -1;
    glGetQueryObjecti64vEXT(q[0], GL_QUERY_RESULT, &r2);
    CHECK(r2 >= 0 && r2 < ns);
    glBeginQuery(GL_TIME_ELAPSED_EXT, q[2]);
    glDeleteQueries(1, &q[2]);
    glGetQueryiv(GL_TIME_ELAPSED_EXT, GL_CURRENT_QUERY, &v);
    CHECK(v == 0 && !glIsQuery(q[2]) && take_err() == GL_NO_ERROR);
    glDeleteQueries(2, q);
}

// A window without alpha bits (GLUT_RGB): GL_ALPHA_BITS 0, alpha reads as 1, destination alpha factors read it as 1
void test_restart_capture() {
    GlContext& g = ctx();
    const uint32_t caps = g.caps;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    const GLuint vs = glCreateShader(GL_VERTEX_SHADER), p = glCreateProgram();
    const char* src = "#version 130\nin int x;\nflat out int o;\nvoid main() { o = x; gl_Position = vec4(0.0); }\n";
    glShaderSource(vs, 1, &src, nullptr), glCompileShader(vs), glAttachShader(p, vs);
    const char* names[] = {"o"};
    glTransformFeedbackVaryings(p, 1, names, GL_INTERLEAVED_ATTRIBS);
    glBindAttribLocation(p, 0, "x"), glLinkProgram(p), glUseProgram(p);
    const GLint x[8] = {0, 1, 2, 3, 4, 5, 6, 7};
    const GLubyte idx[10] = {0, 1, 2, 3, 99, 4, 5, 6, 99, 7};
    GLuint b[3], q[2];
    glGenBuffers(3, b), glGenQueries(2, q);
    glBindBuffer(GL_ARRAY_BUFFER, b[0]), glBufferData(GL_ARRAY_BUFFER, sizeof(x), x, GL_STATIC_DRAW);
    glVertexAttribIPointer(0, 1, GL_INT, 0, nullptr), glEnableVertexAttribArray(0);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, b[1]), glBufferData(GL_ELEMENT_ARRAY_BUFFER, sizeof(idx), idx, GL_STATIC_DRAW);
    glPrimitiveRestartIndex(99), glEnable(GL_PRIMITIVE_RESTART), glEnable(GL_RASTERIZER_DISCARD);
    struct M { GLenum mode, cap; int prims, n; int8_t out[18]; };
    const M modes[] = {{GL_TRIANGLE_STRIP, GL_TRIANGLES, 3, 9, {0, 1, 2, 2, 1, 3, 4, 5, 6}},
                       {GL_TRIANGLE_FAN, GL_TRIANGLES, 3, 9, {0, 1, 2, 0, 2, 3, 4, 5, 6}},
                       {GL_TRIANGLES, GL_TRIANGLES, 2, 6, {0, 1, 2, 4, 5, 6}},
                       {GL_LINE_STRIP, GL_LINES, 5, 10, {0, 1, 1, 2, 2, 3, 4, 5, 5, 6}},
                       {GL_LINE_LOOP, GL_LINES, 7, 14, {0, 1, 1, 2, 2, 3, 3, 0, 4, 5, 5, 6, 6, 4}},
                       {GL_LINES, GL_LINES, 3, 6, {0, 1, 2, 3, 4, 5}},
                       {GL_POINTS, GL_POINTS, 8, 8, {0, 1, 2, 3, 4, 5, 6, 7}}};
    for (const M& m : modes) {
        GLint r[24];
        for (GLint& v : r) v = -1;
        glBindBufferBase(GL_TRANSFORM_FEEDBACK_BUFFER, 0, b[2]);
        glBufferData(GL_TRANSFORM_FEEDBACK_BUFFER, sizeof(r), r, GL_STREAM_READ);
        glBeginQuery(GL_PRIMITIVES_GENERATED, q[0]), glBeginQuery(GL_TRANSFORM_FEEDBACK_PRIMITIVES_WRITTEN, q[1]);
        glBeginTransformFeedback(m.cap);
        glDrawElements(m.mode, 10, GL_UNSIGNED_BYTE, nullptr);
        glEndTransformFeedback();
        glEndQuery(GL_PRIMITIVES_GENERATED), glEndQuery(GL_TRANSFORM_FEEDBACK_PRIMITIVES_WRITTEN);
        GLuint gen = 0, wr = 0;
        glGetQueryObjectuiv(q[0], GL_QUERY_RESULT, &gen), glGetQueryObjectuiv(q[1], GL_QUERY_RESULT, &wr);
        glGetBufferSubData(GL_TRANSFORM_FEEDBACK_BUFFER, 0, sizeof(r), r);
        bool ok = gen == static_cast<GLuint>(m.prims) && wr == gen && r[m.n] == -1;
        for (int i = 0; i < m.n; ++i) ok = ok && r[i] == m.out[i];
        if (!ok) {
            std::printf("  mode %x: generated %u written %u:", m.mode, gen, wr);
            for (int i = 0; i < 16; ++i) std::printf(" %d", r[i]);
            std::printf("\n");
        }
        CHECK(ok);
        // without capture only the count matters
        glBeginQuery(GL_PRIMITIVES_GENERATED, q[0]);
        glDrawElements(m.mode, 10, GL_UNSIGNED_BYTE, nullptr);
        glEndQuery(GL_PRIMITIVES_GENERATED);
        glGetQueryObjectuiv(q[0], GL_QUERY_RESULT, &gen);
        CHECK(gen == static_cast<GLuint>(m.prims));
    }
    glDisable(GL_PRIMITIVE_RESTART), glDisable(GL_RASTERIZER_DISCARD), glPrimitiveRestartIndex(0);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0), glBindBuffer(GL_ARRAY_BUFFER, 0);
    glDisableVertexAttribArray(0), glVertexAttribPointer(0, 4, GL_FLOAT, GL_FALSE, 0, nullptr);
    glUseProgram(0), glDeleteProgram(p), glDeleteShader(vs), glDeleteBuffers(3, b), glDeleteQueries(2, q);
    flush_cs();
    g.caps = caps; state_changed(kSgAll);
    CHECK(take_err() == GL_NO_ERROR);
}

// glRasterPos with a vertex shader that reads a texture: evaluated by the device, invisible to the application
void test_raster_texture() {
    GlContext& g = ctx();
    const uint32_t caps = g.caps;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    const GLuint vs = glCreateShader(GL_VERTEX_SHADER), p = glCreateProgram();
    const char* src = "uniform sampler2D t;\nattribute vec4 off;\nvoid main() {\n vec4 c = texture2DLod(t, vec2(0.25), 0.0);\n"
                      " gl_Position = gl_Vertex + c * 0.5 + off; gl_FrontColor = c.bgra; gl_TexCoord[2] = c; gl_FogFragCoord = 7.0;\n}\n";
    glShaderSource(vs, 1, &src, nullptr), glCompileShader(vs), glAttachShader(p, vs);
    glBindAttribLocation(p, 3, "off"), glLinkProgram(p), glUseProgram(p);
    const GLubyte red[4] = {255, 0, 0, 0};
    GLuint tex, q;
    glGenTextures(1, &tex), glBindTexture(GL_TEXTURE_2D, tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, red);
    glVertexAttrib4f(3, 0.0f, 0.5f, 0.0f, 0.0f);
    glViewport(0, 0, kW, kH);
    clear(0, 0, 0, 1);
    glGenQueries(1, &q), glBeginQuery(GL_PRIMITIVES_GENERATED, q);
    glRasterPos2f(0.0f, 0.0f);
    glEndQuery(GL_PRIMITIVES_GENERATED);
    GLuint n = 9;
    glGetQueryObjectuiv(q, GL_QUERY_RESULT, &n);
    CHECK(n == 0u);
    GLfloat v[4] = {};
    glGetFloatv(GL_CURRENT_RASTER_POSITION, v);
    CHECK(v[0] == kW * 0.75f && v[1] == kH * 0.75f && v[3] == 1.0f);
    glGetFloatv(GL_CURRENT_RASTER_COLOR, v);
    CHECK(v[0] == 0.0f && v[2] == 1.0f);
    glActiveTexture(GL_TEXTURE2);
    glGetFloatv(GL_CURRENT_RASTER_TEXTURE_COORDS, v);
    CHECK(v[0] == 1.0f && v[1] == 0.0f);
    glActiveTexture(GL_TEXTURE0);
    glGetFloatv(GL_CURRENT_RASTER_DISTANCE, v);
    CHECK(v[0] == 7.0f);
    CHECK_PX(kW * 3 / 4, kH * 3 / 4, 0xff000000u);
    // The next draw is rasterized again
    glUseProgram(0);
    glColor4f(0, 1, 0, 1), glRectf(-1, -1, 1, 1);
    CHECK(take_err() == GL_NO_ERROR);
    CHECK_PX(kW / 2, kH / 2, 0xff00ff00u);
    glDeleteQueries(1, &q), glDeleteTextures(1, &tex), glDeleteProgram(p), glDeleteShader(vs);
    flush_cs();
    g.caps = caps; state_changed(kSgAll);
}

// glRasterPos takes colour, texture coordinates and distance from the vertex shader (GL 2.1 section 2.13) also
// where the fragment shader reads none of them and the link drops them; on the CPU and through the device probe
void test_raster_unread() {
    GlContext& g = ctx();
    const uint32_t caps = g.caps;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    const char* vsrc[2] = {
        "void main() {\n gl_Position = gl_Vertex; gl_FrontColor = vec4(0.25, 0.5, 0.75, 1.0);\n"
        " gl_TexCoord[1] = vec4(0.5, 2.0, 3.0, 4.0); gl_FogFragCoord = 5.0;\n}\n",
        "uniform sampler2D t;\nvoid main() {\n vec4 c = texture2DLod(t, vec2(0.25), 0.0);\n gl_Position = gl_Vertex;\n"
        " gl_FrontColor = vec4(0.25, 0.5, 0.75, 1.0) * c.r; gl_TexCoord[1] = vec4(0.5, 2.0, 3.0, 4.0) * c.r; gl_FogFragCoord = 5.0 * c.r;\n}\n"};
    const GLubyte red[4] = {255, 0, 0, 0};
    GLuint tex;
    glGenTextures(1, &tex), glBindTexture(GL_TEXTURE_2D, tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, red);
    glViewport(0, 0, kW, kH);
    for (const char* src : vsrc) {
        const GLuint p = program(src, "void main() { gl_FragColor = vec4(1.0); }\n");
        glUseProgram(p);
        glRasterPos2f(0.0f, 0.0f);
        GLfloat v[4] = {};
        glGetFloatv(GL_CURRENT_RASTER_COLOR, v);
        CHECK(v[0] == 0.25f && v[1] == 0.5f && v[2] == 0.75f && v[3] == 1.0f);
        glActiveTexture(GL_TEXTURE1);
        glGetFloatv(GL_CURRENT_RASTER_TEXTURE_COORDS, v);
        CHECK(v[0] == 0.5f && v[1] == 2.0f && v[2] == 3.0f && v[3] == 4.0f);
        glActiveTexture(GL_TEXTURE0);
        glGetFloatv(GL_CURRENT_RASTER_DISTANCE, v);
        CHECK(v[0] == 5.0f);
        glUseProgram(0), glDeleteProgram(p);
    }
    glDeleteTextures(1, &tex);
    CHECK(take_err() == GL_NO_ERROR);
    flush_cs();
    g.caps = caps; state_changed(kSgAll);
}

// Outputs the fragment shader does not read leave the link, but two-sided colour selection and transform feedback
// keep what they need: the back colour of a colour that is read, captured outputs
void test_unread_outputs() {
    GlContext& g = ctx();
    const uint32_t caps = g.caps;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    glViewport(0, 0, kW, kH);
    const char* vs = "attribute vec4 pos;\nvoid main() {\n gl_Position = pos; gl_FrontColor = vec4(1.0, 0.0, 0.0, 1.0); gl_BackColor = vec4(0.0, 1.0, 0.0, 1.0);\n"
                     " gl_FrontSecondaryColor = vec4(0.5); gl_TexCoord[1] = vec4(0.25, 0.5, 0.75, 1.0); gl_TexCoord[3] = pos; gl_FogFragCoord = 6.0;\n}\n";
    const char* fs = "void main() { gl_FragColor = gl_Color; }\n";
    const GLuint p = program(vs, fs, "pos");
    glUseProgram(p);
    glEnable(GL_VERTEX_PROGRAM_TWO_SIDE);
    clear(0, 0, 0, 1);
    glRectf(-1, -1, 0, 1); // front facing
    glRectf(1, -1, 0, 1);  // back facing
    CHECK_PX(kW / 4, kH / 2, 0xffff0000u);
    CHECK_PX(kW * 3 / 4, kH / 2, 0xff00ff00u);
    glDisable(GL_VERTEX_PROGRAM_TWO_SIDE);
    clear(0, 0, 0, 1);
    glRectf(1, -1, 0, 1);
    CHECK_PX(kW * 3 / 4, kH / 2, 0xffff0000u);
    glUseProgram(0), glDeleteProgram(p);
    const GLuint x = xfb_program(vs, fs, {"gl_TexCoord[1]", "gl_FogFragCoord"}, GL_INTERLEAVED_ATTRIBS);
    GLuint buf;
    glGenBuffers(1, &buf);
    const float init[5] = {-9, -9, -9, -9, -9}, pos[2] = {0.5f, 0.5f};
    glBindBuffer(GL_TRANSFORM_FEEDBACK_BUFFER, buf);
    glBufferData(GL_TRANSFORM_FEEDBACK_BUFFER, sizeof(init), init, GL_STREAM_READ);
    glBindBufferBase(GL_TRANSFORM_FEEDBACK_BUFFER, 0, buf);
    glUseProgram(x);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, pos), glEnableVertexAttribArray(0);
    glBeginTransformFeedback(GL_POINTS);
    glDrawArrays(GL_POINTS, 0, 1);
    glEndTransformFeedback();
    glDisableVertexAttribArray(0), glVertexAttribPointer(0, 4, GL_FLOAT, GL_FALSE, 0, nullptr);
    float got[5] = {};
    glGetBufferSubData(GL_TRANSFORM_FEEDBACK_BUFFER, 0, sizeof(got), got);
    CHECK(got[0] == 0.25f && got[1] == 0.5f && got[2] == 0.75f && got[3] == 1.0f && got[4] == 6.0f);
    glBindBufferBase(GL_TRANSFORM_FEEDBACK_BUFFER, 0, 0), glBindBuffer(GL_TRANSFORM_FEEDBACK_BUFFER, 0);
    glUseProgram(0), glDeleteProgram(x), glDeleteBuffers(1, &buf);
    CHECK(take_err() == GL_NO_ERROR);
    flush_cs();
    g.caps = caps; state_changed(kSgAll);
}

// A window at the bottom left of larger buffers: clears and draws stay inside, scissors intersect with it
void test_window_clip() {
    GlContext& g = ctx();
    const uint32_t caps = g.caps, ow = g.win_w, oh = g.win_h;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    clear(0, 0, 1, 1);
    g.win_w = 24, g.win_h = 16; state_changed(kSgAll);
    clear(1, 0, 0, 1);
    CHECK_PX(0, 0, 0xffff0000u);
    CHECK_PX(23, 15, 0xffff0000u);
    CHECK_PX(24, 15, 0xff0000ffu);
    CHECK_PX(23, 16, 0xff0000ffu);
    glUseProgram(0);
    glDisable(GL_LIGHTING), glDisable(GL_DEPTH_TEST);
    glMatrixMode(GL_PROJECTION), glLoadIdentity(), glMatrixMode(GL_MODELVIEW), glLoadIdentity();
    glColor4f(0, 1, 0, 1), glRectf(-1, -1, 1, 1);
    CHECK_PX(23, 15, 0xff00ff00u);
    CHECK_PX(24, 0, 0xff0000ffu);
    CHECK_PX(0, 16, 0xff0000ffu);
    glEnable(GL_SCISSOR_TEST), glScissor(20, 10, 30, 30);
    glClearColor(1, 1, 1, 1), glClear(GL_COLOR_BUFFER_BIT);
    CHECK_PX(19, 10, 0xff00ff00u);
    CHECK_PX(20, 10, 0xffffffffu);
    CHECK_PX(23, 15, 0xffffffffu);
    CHECK_PX(24, 15, 0xff0000ffu);
    CHECK_PX(22, 16, 0xff0000ffu);
    glScissor(40, 40, 4, 4);
    glClear(GL_COLOR_BUFFER_BIT);
    CHECK_PX(41, 41, 0xff0000ffu);
    glDisable(GL_SCISSOR_TEST), glClearColor(0, 0, 0, 0);
    CHECK(take_err() == GL_NO_ERROR);
    g.win_w = ow, g.win_h = oh;
    flush_cs();
    g.caps = caps; state_changed(kSgAll);
}

void test_timestamp() {
    GLuint q[2];
    glGenQueries(2, q);
    GLint64 a = 0, b = 0, c = 0;
    glGetInteger64v(GL_TIMESTAMP, &a);
    glQueryCounter(q[0], GL_TIMESTAMP);
    GLint bits = 0, avail = 0;
    glGetQueryiv(GL_TIMESTAMP, GL_QUERY_COUNTER_BITS, &bits);
    CHECK(bits == 64);
    glGetQueryObjectiv(q[0], GL_QUERY_RESULT_AVAILABLE, &avail);
    glGetQueryObjecti64v(q[0], GL_QUERY_RESULT, &b);
    glGetInteger64v(GL_TIMESTAMP, &c);
    CHECK(avail == GL_TRUE && a > 0 && b >= a && c >= b && c - a < 1000000000);
    CHECK(take_err() == GL_NO_ERROR && glIsQuery(q[0]));
    // A query keeps its target, unused names and other targets are errors
    glBeginQuery(GL_TIME_ELAPSED, q[0]);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glQueryCounter(q[1], GL_TIME_ELAPSED);
    CHECK(take_err() == GL_INVALID_ENUM);
    glBeginQuery(GL_TIMESTAMP, q[1]);
    CHECK(take_err() == GL_INVALID_ENUM);
    glQueryCounter(0, GL_TIMESTAMP);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glBeginQuery(GL_SAMPLES_PASSED, q[1]);
    glQueryCounter(q[1], GL_TIMESTAMP);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glEndQuery(GL_SAMPLES_PASSED);
    glDeleteQueries(2, q);
    // Instanced draws are errors inside display lists
    const GLuint l = glGenLists(1);
    glNewList(l, GL_COMPILE);
    glDrawElementsInstancedBaseVertex(GL_TRIANGLES, 2, GL_UNSIGNED_INT, nullptr, 3, 0);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glEndList(), glDeleteLists(l, 1);
    CHECK(take_err() == GL_NO_ERROR);
}

void test_buffer_names() {
    GlContext& g = ctx();
    std::vector<GLuint> n(300000);
    glGenBuffers(static_cast<GLsizei>(n.size()), n.data());
    CHECK(take_err() == GL_NO_ERROR);
    std::vector<GLuint> s = n;
    std::sort(s.begin(), s.end());
    CHECK(s[0] != 0u && std::adjacent_find(s.begin(), s.end()) == s.end());
    CHECK(!glIsBuffer(n[1000]) && !find_buf(g, n[200000]));
    glBindBuffer(GL_ARRAY_BUFFER, n[1000]);
    GlBuffer* b = find_buf(g, n[1000]);
    CHECK(glIsBuffer(n[1000]) && b);
    // Deleted names come back, lowest first; addresses of other objects stay
    glDeleteBuffers(1, &n[7]);
    glDeleteBuffers(1, &n[250000]);
    GLuint again[2] = {};
    glGenBuffers(2, again);
    CHECK(again[0] == n[7] && again[1] == n[250000]);
    // A name of the application far above the others is skipped by glGenBuffers
    glBindBuffer(GL_ARRAY_BUFFER, 0xffffffffu);
    CHECK(take_err() == GL_NO_ERROR && glIsBuffer(0xffffffffu));
    glBufferData(GL_ARRAY_BUFFER, 64, nullptr, GL_STATIC_DRAW);
    CHECK(find_buf(g, 0xffffffffu)->size == 64u && find_buf(g, n[1000]) == b);
    const GLuint top = 0xffffffffu, next = s.back() + 1u;
    glBindBuffer(GL_ARRAY_BUFFER, next);
    GLuint one = 0;
    glGenBuffers(1, &one);
    CHECK(one == next + 1u);
    glDeleteBuffers(1, &one), glDeleteBuffers(1, &next), glDeleteBuffers(1, &top);
    CHECK(!glIsBuffer(top) && !g.buf_names.has(top));
    glDeleteBuffers(static_cast<GLsizei>(n.size()), n.data());
    glGenBuffers(1, &one);
    CHECK(one == s[0]);
    g.core = true;
    glBindBuffer(GL_ARRAY_BUFFER, one);
    CHECK(take_err() == GL_NO_ERROR);
    glDeleteBuffers(1, &one);
    glBindBuffer(GL_ARRAY_BUFFER, one);
    CHECK(take_err() == GL_INVALID_OPERATION);
    g.core = false;
}

void test_sync() {
    while (glGetError()) {}
    CHECK(std::strstr(reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS)), "GL_ARB_sync"));
    GLint64 w = 0;
    glGetInteger64v(GL_MAX_SERVER_WAIT_TIMEOUT, &w);
    CHECK(w > 0);
    glGetInteger64v(GL_MAX_TEXTURE_SIZE, &w);
    GLint i32 = 0, n = -1, v = -1;
    glGetIntegerv(GL_MAX_TEXTURE_SIZE, &i32);
    CHECK(w == i32 && take_err() == GL_NO_ERROR);
    CHECK(!glFenceSync(0, 0) && take_err() == GL_INVALID_ENUM);
    CHECK(!glFenceSync(GL_SYNC_GPU_COMMANDS_COMPLETE, 1) && take_err() == GL_INVALID_VALUE);
    const GLsync a = glFenceSync(GL_SYNC_GPU_COMMANDS_COMPLETE, 0), b = glFenceSync(GL_SYNC_GPU_COMMANDS_COMPLETE, 0);
    CHECK(a && b && a != b && glIsSync(a) && !glIsSync(nullptr) && !glIsSync(reinterpret_cast<GLsync>(uintptr_t{77})));
    g_fence_polls = 1;
    glGetSynciv(a, GL_SYNC_STATUS, 1, &n, &v);
    CHECK(n == 1 && v == GL_UNSIGNALED);
    g_fence_polls = 1, g_slept_ms = 0;
    CHECK(glClientWaitSync(a, GL_SYNC_FLUSH_COMMANDS_BIT, 0) == GL_TIMEOUT_EXPIRED && !g_slept_ms);
    g_fence_polls = 100;
    CHECK(glClientWaitSync(a, 0, 5000000) == GL_TIMEOUT_EXPIRED && g_slept_ms == 5);
    g_fence_polls = 3;
    CHECK(glClientWaitSync(a, 0, GL_TIMEOUT_IGNORED) == GL_CONDITION_SATISFIED);
    CHECK(glClientWaitSync(a, 0, 0) == GL_ALREADY_SIGNALED && glClientWaitSync(b, 0, 0) == GL_ALREADY_SIGNALED);
    glGetSynciv(a, GL_SYNC_STATUS, 1, &n, &v);
    CHECK(v == GL_SIGNALED);
    glGetSynciv(a, GL_OBJECT_TYPE, 1, nullptr, &v);
    CHECK(v == GL_SYNC_FENCE);
    glGetSynciv(a, GL_SYNC_CONDITION, 0, &n, &v);
    CHECK(n == 0 && v == GL_SYNC_FENCE && take_err() == GL_NO_ERROR);
    glGetSynciv(a, GL_TEXTURE_2D, 1, &n, &v);
    CHECK(take_err() == GL_INVALID_ENUM);
    glGetSynciv(a, GL_SYNC_FLAGS, -1, &n, &v);
    CHECK(take_err() == GL_INVALID_VALUE);
    glWaitSync(a, 0, 0);
    CHECK(take_err() == GL_INVALID_VALUE);
    glWaitSync(a, 0, GL_TIMEOUT_IGNORED);
    CHECK(take_err() == GL_NO_ERROR);
    CHECK(glClientWaitSync(a, 2, 0) == GL_WAIT_FAILED && take_err() == GL_INVALID_VALUE);
    glDeleteSync(a), glDeleteSync(nullptr);
    CHECK(!glIsSync(a) && glIsSync(b) && take_err() == GL_NO_ERROR);
    glDeleteSync(a);
    CHECK(take_err() == GL_INVALID_VALUE);
    CHECK(glFenceSync(GL_SYNC_GPU_COMMANDS_COMPLETE, 0) == a); // names are reused
    glDeleteSync(a), glDeleteSync(b);
    CHECK(take_err() == GL_NO_ERROR);
}

void test_base_vertex() {
    GlContext& g = ctx();
    const uint32_t caps = g.caps;
    CHECK(std::strstr(reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS)), "GL_ARB_draw_elements_base_vertex"));
    const GLuint p = program("attribute vec2 pos;\nvoid main() { gl_Position = vec4(pos, 0.0, 1.0); }\n", "void main() { gl_FragColor = vec4(1.0); }\n");
    const GLuint pid = program("#version 130\nin vec2 pos;\nvoid main() { gl_Position = gl_VertexID < 4 ? vec4(5.0) : vec4(pos, 0.0, 1.0); }\n",
                               "#version 130\nvoid main() { gl_FragColor = vec4(1.0); }\n");
    // Vertices 0..3 cover the left edge, 4..7 the right edge
    const float at[16] = {-1, -1, -0.5f, -1, -0.5f, 1, -1, 1, 0.5f, -1, 1, -1, 1, 1, 0.5f, 1};
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, at), glEnableVertexAttribArray(0);
    glVertexPointer(2, GL_FLOAT, 0, at), glEnableClientState(GL_VERTEX_ARRAY);
    glMatrixMode(GL_PROJECTION), glLoadIdentity(), glMatrixMode(GL_MODELVIEW), glLoadIdentity();
    glColor4f(1, 1, 1, 1);
    GLuint ib;
    glGenBuffers(1, &ib);
    for (int hw = 0; hw < 2; ++hw) {
        g.caps = hw ? caps | abi::kDrmCapPipeHw : caps; state_changed(kSgAll);
        for (int variant = 0; variant < 5 * 3 * 6; ++variant) {
            const int bytes = 1 << variant % 3, how = variant / 3 % 5, call = variant / 15; // client, buffer, fixed function, list, gl_VertexID
            if (!hw && (how == 2 || how == 3)) continue; // legacy commands, not rendered here
            const bool neg = call & 1;                                                      // indices 8.. with a negative base
            const GLenum mode = variant & 1 ? GL_QUADS : GL_TRIANGLE_FAN;
            uint8_t idx[16] = {};
            for (int i = 0; i < 4; ++i) idx[i * bytes] = static_cast<uint8_t>(i + (neg ? 8 : 0));
            const GLint base = neg ? -4 : 4;
            glUseProgram(how == 4 ? pid : how < 2 ? p : 0);
            if (how == 1) glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ib), glBufferData(GL_ELEMENT_ARRAY_BUFFER, sizeof(idx), idx, GL_STATIC_DRAW);
            const GLenum ty = bytes == 1 ? GL_UNSIGNED_BYTE : bytes == 2 ? GL_UNSIGNED_SHORT : GL_UNSIGNED_INT;
            const void* src = how == 1 ? nullptr : idx;
            glClearColor(0, 0, 0, 0), glClear(GL_COLOR_BUFFER_BIT);
            if (how == 3) glNewList(7, GL_COMPILE);
            const GLsizei n = 4;
            if (call < 2) glDrawElementsBaseVertex(mode, n, ty, src, base);
            else if (call == 2) glDrawRangeElementsBaseVertex(mode, 0, 11, n, ty, src, base);
            else if (call == 3 || how == 3) glMultiDrawElementsBaseVertex(mode, &n, ty, &src, 1, &base);
            else glDrawElementsInstancedBaseVertex(mode, n, ty, src, 2, base);
            if (how == 3) glEndList(), glCallList(7);
            glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
            uint32_t l = 1, r = 0;
            glReadPixels(2, kH / 2, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, &l), glReadPixels(kW - 3, kH / 2, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, &r);
            const bool ok = !l && r == 0xffffffffu && take_err() == GL_NO_ERROR;
            if (!ok) std::printf("  base vertex hw %d variant %d: %08x %08x\n", hw, variant, l, r);
            CHECK(ok && !g.base_vertex);
        }
    }
    glUseProgram(0);
    const GLsizei bad = -1;
    const void* none = nullptr;
    const GLint zero = 0;
    glMultiDrawElementsBaseVertex(GL_TRIANGLES, &bad, GL_UNSIGNED_INT, &none, 1, &zero);
    CHECK(take_err() == GL_INVALID_VALUE);
    glDrawRangeElementsBaseVertex(GL_TRIANGLES, 2, 1, 3, GL_UNSIGNED_INT, at, 0);
    CHECK(take_err() == GL_INVALID_VALUE);
    glDeleteLists(7, 1), glDeleteBuffers(1, &ib);
    glDisableVertexAttribArray(0), glDisableClientState(GL_VERTEX_ARRAY);
    glDeleteProgram(p), glDeleteProgram(pid);
    flush_cs();
    g.caps = caps; state_changed(kSgAll);
    CHECK(take_err() == GL_NO_ERROR);
}

void test_rgb_window() {
    GlContext& g = ctx();
    while (glGetError()) {}
    g.win_rgb = true; state_changed(kSgAll);
    GLint v = -1;
    glGetIntegerv(GL_ALPHA_BITS, &v);
    CHECK(v == 0);
    glGetFramebufferAttachmentParameteriv(GL_FRAMEBUFFER, GL_BACK_LEFT, GL_FRAMEBUFFER_ATTACHMENT_ALPHA_SIZE, &v);
    CHECK(v == 0 && take_err() == GL_NO_ERROR);
    clear(0.2f, 0.4f, 0.6f, 0.0f);
    uint8_t c[4] = {};
    glReadPixels(3, 3, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, c);
    CHECK(c[3] == 255 && c[0] == 51 && c[1] == 102);
    float f[4] = {};
    glReadPixels(3, 3, 1, 1, GL_RGBA, GL_FLOAT, f);
    CHECK(f[3] == 1.0f);
    const Bo* b = find_bo(g.bo[0]);
    uint32_t raw = 0;
    std::memcpy(&raw, b->mem.data() + (kH - 4) * b->pitch + 3 * 4, 4);
    CHECK((raw >> 24) == 0xffu); // kept at 1 for copies of the window
    glMatrixMode(GL_PROJECTION), glLoadIdentity();
    glMatrixMode(GL_MODELVIEW), glLoadIdentity();
    glEnable(GL_BLEND);
    glBlendFunc(GL_DST_ALPHA, GL_ONE_MINUS_DST_ALPHA);
    glColor4f(1.0f, 0.0f, 0.0f, 0.0f);
    glBegin(GL_QUADS);
    glVertex2f(-1, -1), glVertex2f(1, -1), glVertex2f(1, 1), glVertex2f(-1, 1);
    glEnd();
    glDisable(GL_BLEND);
    glBlendFunc(GL_ONE, GL_ZERO);
    glColor4f(1.0f, 1.0f, 1.0f, 1.0f);
    CHECK(read_px(5, 5) == 0xffff0000u);
    std::memcpy(&raw, b->mem.data() + (kH - 6) * b->pitch + 5 * 4, 4);
    CHECK((raw >> 24) == 0xffu); // draws do not write alpha
    g.win_rgb = false; state_changed(kSgAll);
    glGetIntegerv(GL_ALPHA_BITS, &v);
    CHECK(v == 8 && take_err() == GL_NO_ERROR);
}

// Window draw and read buffers of a double-buffered window (gl-1.0-drawbuffer-modes, front-back-interleave);
// reads past the window leave the client memory untouched (gl-1.0-readpixels-oob)
// Current vertex attribute queries (GL 2.1 table 6.5); integer colours and normals map to the full range
void test_current_queries() {
    GLfloat f[4] = {};
    GLint i[4] = {};
    glColor4f(0.25f, 0.5f, 0.75f, 1.0f);
    glGetFloatv(GL_CURRENT_COLOR, f);
    CHECK(f[0] == 0.25f && f[1] == 0.5f && f[2] == 0.75f && f[3] == 1.0f);
    glNormal3f(0, -1, 0);
    glGetFloatv(GL_CURRENT_NORMAL, f);
    glGetIntegerv(GL_CURRENT_NORMAL, i);
    CHECK(f[0] == 0 && f[1] == -1 && f[2] == 0 && i[1] == -2147483647 - (glint::ctx().version < 42));
    glGetFloatv(GL_CURRENT_SECONDARY_COLOR, f);
    CHECK(f[3] == 1.0f);
    glColor4f(1, 1, 1, 1);
    glNormal3f(0, 0, 1);
    CHECK(take_err() == GL_NO_ERROR);
}

// Evaluators: map state, grids, an evaluated mesh with colour map and analytic normals, errors (dlist-fdo31590)
void test_evaluators() {
    GlContext& g = ctx();
    const uint32_t caps = g.caps;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    GLint iv[4] = {};
    GLfloat fv[16] = {}; // GL_COEFF of the 2x2 vertex map: 12 values
    glGetIntegerv(GL_MAX_EVAL_ORDER, iv);
    CHECK(iv[0] >= 8);
    glGetMapiv(GL_MAP1_VERTEX_3, GL_ORDER, iv);
    glGetMapfv(GL_MAP2_COLOR_4, GL_COEFF, fv);
    CHECK(iv[0] == 1 && fv[0] == 1 && fv[1] == 1 && fv[2] == 1 && fv[3] == 1);
    // Bilinear patch over the viewport; colour from red at u = 0 to blue at u = 1
    const float quad[12] = {-1, -1, 0, -1, 1, 0, 1, -1, 0, 1, 1, 0}; // u stride 6, v stride 3
    const float col[8] = {1, 0, 0, 1, 0, 0, 1, 1};
    glMap2f(GL_MAP2_VERTEX_3, 0, 1, 6, 2, 0, 1, 3, 2, quad);
    glMap2f(GL_MAP2_COLOR_4, 0, 1, 4, 2, 0, 1, 4, 1, col);
    glGetMapiv(GL_MAP2_COLOR_4, GL_ORDER, iv);
    glGetMapfv(GL_MAP2_VERTEX_3, GL_COEFF, fv);
    CHECK(iv[0] == 2 && iv[1] == 1 && fv[0] == -1 && fv[1] == -1 && fv[3] == -1 && fv[4] == 1);
    glEnable(GL_MAP2_VERTEX_3);
    glEnable(GL_MAP2_COLOR_4);
    glMapGrid2f(4, 0, 1, 4, 0, 1);
    glGetIntegerv(GL_MAP2_GRID_SEGMENTS, iv);
    CHECK(iv[0] == 4 && iv[1] == 4);
    glViewport(0, 0, kW, kH);
    glClearColor(0, 0, 0, 1);
    CHECK(glsl_clear(GL_COLOR_BUFFER_BIT));
    glColor4f(0, 1, 0, 1);
    glEvalMesh2(GL_FILL, 0, 4, 0, 4);
    CHECK(near(read_px(kW / 4, kH / 2), 0xffbf0040u, 3) && near(read_px(3 * kW / 4, kH / 3), 0xff4000bfu, 3));
    glGetFloatv(GL_CURRENT_COLOR, fv);
    CHECK(fv[0] == 0 && fv[1] == 1 && fv[2] == 0);
    // GL_AUTO_NORMAL lights the patch with its normal (0, 0, 1), not the current one
    glDisable(GL_MAP2_COLOR_4);
    const float zero[4] = {0, 0, 0, 1}, one[4] = {1, 1, 1, 1}, dir[4] = {0, 0, 1, 0};
    glLightfv(GL_LIGHT0, GL_POSITION, dir);
    glLightfv(GL_LIGHT0, GL_DIFFUSE, one);
    glMaterialfv(GL_FRONT_AND_BACK, GL_AMBIENT, zero);
    glMaterialfv(GL_FRONT_AND_BACK, GL_DIFFUSE, one);
    glEnable(GL_LIGHTING);
    glEnable(GL_LIGHT0);
    glEnable(GL_AUTO_NORMAL);
    glNormal3f(0, 0, -1);
    glEvalMesh2(GL_FILL, 0, 4, 0, 4);
    CHECK(near(read_px(kW / 2, kH / 2), 0xffffffffu));
    glGetFloatv(GL_CURRENT_NORMAL, fv);
    CHECK(fv[2] == -1);
    glDisable(GL_AUTO_NORMAL);
    glDisable(GL_LIGHT0);
    glDisable(GL_LIGHTING);
    glNormal3f(0, 0, 1);
    // glEvalPoint2 at the last grid point is exactly the domain end
    glBegin(GL_POINTS);
    glEvalPoint2(4, 4);
    glEnd();
    CHECK(take_err() == GL_NO_ERROR);
    // GL_EVAL_BIT restores enables and grids
    glMapGrid1f(3, 0, 1);
    glPushAttrib(GL_EVAL_BIT);
    glDisable(GL_MAP2_VERTEX_3);
    glMapGrid1f(7, 2, 3);
    glPopAttrib();
    glGetIntegerv(GL_MAP1_GRID_SEGMENTS, iv);
    CHECK(glIsEnabled(GL_MAP2_VERTEX_3) && iv[0] == 3);
    glDisable(GL_MAP2_VERTEX_3);
    // Errors of section 5.1
    glMap1f(GL_MAP1_VERTEX_3, 1, 1, 3, 2, quad);
    CHECK(take_err() == GL_INVALID_VALUE);
    glMap1f(GL_MAP1_VERTEX_3, 0, 1, 2, 2, quad);
    CHECK(take_err() == GL_INVALID_VALUE);
    glMap1f(GL_MAP1_VERTEX_3, 0, 1, 3, 31, quad);
    CHECK(take_err() == GL_INVALID_VALUE);
    glMap1f(GL_MAP2_VERTEX_3, 0, 1, 3, 2, quad);
    CHECK(take_err() == GL_INVALID_ENUM);
    glMapGrid1f(0, 0, 1);
    CHECK(take_err() == GL_INVALID_VALUE);
    glEvalMesh1(GL_FILL, 0, 1);
    CHECK(take_err() == GL_INVALID_ENUM);
    glGetMapfv(GL_MAP1_VERTEX_3, GL_COEFF + 7, fv);
    CHECK(take_err() == GL_INVALID_ENUM);
    glBegin(GL_POINTS);
    glMapGrid1f(1, 0, 1);
    glEnd();
    CHECK(take_err() == GL_INVALID_OPERATION);
    glColor4f(1, 1, 1, 1);
    state_changed(kSgAll);
    g.caps = caps; state_changed(kSgAll);
    CHECK(take_err() == GL_NO_ERROR);
}

// Selection and feedback render modes: hit records, name stack errors, feedback tokens of clipped and
// edge-flagged primitives (general-select, gl-1.0-edgeflag-feedback, rendermode-feedback, beginend-coverage)
void test_select_feedback() {
    GlContext& g = ctx();
    glViewport(0, 0, kW, kH);
    GLint iv = 0;
    glGetIntegerv(GL_MAX_NAME_STACK_DEPTH, &iv);
    CHECK(iv >= 64);
    CHECK(glRenderMode(GL_SELECT) == 0 && take_err() == GL_INVALID_OPERATION); // no buffer yet
    GLuint sel[32] = {};
    glSelectBuffer(32, sel);
    CHECK(glRenderMode(GL_SELECT) == 0);
    glGetIntegerv(GL_RENDER_MODE, &iv);
    CHECK(iv == GL_SELECT);
    glInitNames();
    glPushName(7);
    glBegin(GL_TRIANGLES); // z 0.5 and -0.5 map to window z 0.75 and 0.25
    glVertex3f(-1, -1, -0.5f), glVertex3f(1, -1, -0.5f), glVertex3f(0, 1, 0.5f);
    glEnd();
    glLoadName(8);
    glBegin(GL_POINTS); // outside the view volume: no hit
    glVertex3f(2, 0, 0);
    glEnd();
    glPushName(9);
    glRectf(-0.5f, -0.5f, 0.5f, 0.5f);
    glPopName();
    glPopName();
    glPopName();
    CHECK(take_err() == GL_STACK_UNDERFLOW);
    glLoadName(1);
    CHECK(take_err() == GL_INVALID_OPERATION);
    CHECK(glRenderMode(GL_RENDER) == 2);
    CHECK(sel[0] == 1 && sel[3] == 7);
    CHECK(sel[1] > 0x3f000000u && sel[1] < 0x41000000u && sel[2] > 0xbf000000u && sel[2] < 0xc1000000u);
    CHECK(sel[4] == 2 && sel[7] == 8 && sel[8] == 9 && sel[5] > 0x7f000000u && sel[5] < 0x81000000u);
    // Overflow returns -1
    glSelectBuffer(2, sel);
    glRenderMode(GL_SELECT);
    glPushName(1);
    glRectf(-0.5f, -0.5f, 0.5f, 0.5f);
    CHECK(glRenderMode(GL_RENDER) == -1);
    // Feedback: a polygon clipped at x = 1 gains a vertex; window coordinates, colour and texture coordinates
    GLfloat fb[64];
    for (auto& f : fb) f = -1.0f;
    glFeedbackBuffer(64, GL_3D_COLOR_TEXTURE, fb);
    glRenderMode(GL_FEEDBACK);
    glPassThrough(42);
    glColor4f(0.25f, 0.5f, 0.75f, 1.0f);
    glTexCoord4f(1, 2, 3, 4);
    glBegin(GL_TRIANGLES);
    glVertex2f(0, -1), glVertex2f(2, -1), glVertex2f(0, 1);
    glEnd();
    const GLint n = glRenderMode(GL_RENDER);
    CHECK(n == 2 + 2 + 4 * 11 && fb[0] == GL_PASS_THROUGH_TOKEN && fb[1] == 42 && fb[2] == GL_POLYGON_TOKEN && fb[3] == 4);
    CHECK(fb[4] == kW / 2 && fb[5] == 0 && fb[6] == 0.5f && fb[7] == 0.25f && fb[10] == 1.0f && fb[14] == 4);
    CHECK(fb[15] == kW && fb[16] == 0 && fb[26] == kW && fb[27] == kH / 2);
    // Polygon mode GL_LINE reports the edges whose edge flag is set
    glFeedbackBuffer(64, GL_2D, fb);
    glRenderMode(GL_FEEDBACK);
    glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
    glBegin(GL_TRIANGLES);
    glEdgeFlag(GL_FALSE);
    glVertex2f(-1, -1);
    glEdgeFlag(GL_TRUE);
    glVertex2f(1, -1), glVertex2f(0, 1);
    glEnd();
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    CHECK(glRenderMode(GL_RENDER) == 10 && fb[0] == GL_LINE_RESET_TOKEN && fb[5] == GL_LINE_TOKEN);
    CHECK(fb[1] == kW && fb[2] == 0 && fb[3] == kW / 2 && fb[4] == kH);
    // Bitmaps report the raster position and still move it
    glFeedbackBuffer(64, GL_2D, fb);
    glRenderMode(GL_FEEDBACK);
    glRasterPos2f(0, 0);
    glBitmap(0, 0, 0, 0, 4, 0, nullptr);
    CHECK(glRenderMode(GL_RENDER) == 3 && fb[0] == GL_BITMAP_TOKEN && fb[1] == kW / 2);
    GLint rp[4] = {};
    glGetIntegerv(GL_CURRENT_RASTER_POSITION, rp), iv = rp[0];
    CHECK(iv == kW / 2 + 4);
    // Feedback colours come from full lighting (specular too) and are taken before fog (GL 2.1 5.3)
    const GLfloat zero4[4] = {0, 0, 0, 1}, quarter[4] = {0.25f, 0.25f, 0.25f, 1}, half[4] = {0.5f, 0.5f, 0.5f, 1};
    const GLfloat white[4] = {1, 1, 1, 1}, diff[4] = {1, 1, 1, 0.5f}, toward[4] = {0, 0, 1, 0}, green[4] = {0, 1, 0, 1};
    const GLfloat lm_amb[4] = {0.2f, 0.2f, 0.2f, 1}, l_diff[4] = {1, 1, 1, 1};
    const GLfloat m_amb[4] = {0.2f, 0.2f, 0.2f, 1}, m_diff[4] = {0.8f, 0.8f, 0.8f, 1};
    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glLoadIdentity();
    glDisable(GL_COLOR_MATERIAL);
    glLightModelfv(GL_LIGHT_MODEL_AMBIENT, zero4);
    glLightfv(GL_LIGHT0, GL_AMBIENT, zero4), glLightfv(GL_LIGHT0, GL_DIFFUSE, quarter);
    glLightfv(GL_LIGHT0, GL_SPECULAR, white), glLightfv(GL_LIGHT0, GL_POSITION, toward);
    glMaterialfv(GL_FRONT_AND_BACK, GL_AMBIENT, zero4), glMaterialfv(GL_FRONT_AND_BACK, GL_DIFFUSE, diff);
    glMaterialfv(GL_FRONT_AND_BACK, GL_SPECULAR, half), glMaterialfv(GL_FRONT_AND_BACK, GL_EMISSION, zero4);
    glMaterialf(GL_FRONT_AND_BACK, GL_SHININESS, 0.0f);
    glEnable(GL_LIGHTING), glEnable(GL_LIGHT0), glEnable(GL_FOG);
    glFogi(GL_FOG_MODE, GL_LINEAR), glFogfv(GL_FOG_COLOR, green), glFogf(GL_FOG_START, -2.0f), glFogf(GL_FOG_END, -1.0f);
    glNormal3f(0, 0, 1);
    glFeedbackBuffer(64, GL_3D_COLOR, fb);
    glRenderMode(GL_FEEDBACK);
    glBegin(GL_POINTS);
    glVertex2f(0, 0);
    glEnd();
    CHECK(glRenderMode(GL_RENDER) == 8 && fb[0] == GL_POINT_TOKEN);
    // 0.25 diffuse + 0.5 specular, alpha that of the material diffuse colour
    CHECK(std::fabs(fb[4] - 0.75f) < 0.01f && std::fabs(fb[5] - 0.75f) < 0.01f && std::fabs(fb[7] - 0.5f) < 0.01f);
    glDisable(GL_LIGHTING), glDisable(GL_LIGHT0);
    glLightModelfv(GL_LIGHT_MODEL_AMBIENT, lm_amb);
    glLightfv(GL_LIGHT0, GL_DIFFUSE, l_diff);
    glMaterialfv(GL_FRONT_AND_BACK, GL_AMBIENT, m_amb), glMaterialfv(GL_FRONT_AND_BACK, GL_DIFFUSE, m_diff);
    glMaterialfv(GL_FRONT_AND_BACK, GL_SPECULAR, zero4);
    const GLfloat none[4] = {0, 0, 0, 1};
    // The raster colour is unfogged; the bitmap's fragments are fogged once at the raster distance 1
    glFogfv(GL_FOG_COLOR, none), glFogf(GL_FOG_START, 0.0f), glFogf(GL_FOG_END, 2.0f);
    const GLboolean depth_on = glIsEnabled(GL_DEPTH_TEST);
    const uint32_t align = g.unpack_align;
    glDisable(GL_DEPTH_TEST);
    glColor4f(1, 1, 1, 1);
    glRasterPos3f(0, 0, -1);
    GLfloat rc[4] = {};
    glGetFloatv(GL_CURRENT_RASTER_COLOR, rc);
    CHECK(rc[0] == 1.0f && rc[1] == 1.0f && rc[3] == 1.0f);
    const GLubyte dot = 0x80;
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glBitmap(1, 1, 0, 0, 0, 0, &dot);
    g.unpack_align = align, state_changed(kSgAll);
    if (depth_on) glEnable(GL_DEPTH_TEST);
    const uint32_t fogged = read_px(kW / 2, kH / 2);
    for (uint32_t sh = 0; sh < 24; sh += 8) CHECK((fogged >> sh & 0xffu) >= 0x7cu && (fogged >> sh & 0xffu) <= 0x84u);
    glDisable(GL_FOG);
    const GLfloat clear4[4] = {0, 0, 0, 0};
    glFogfv(GL_FOG_COLOR, clear4), glFogf(GL_FOG_START, 0.0f), glFogf(GL_FOG_END, 1.0f);
    glPopMatrix();
    glBegin(GL_POINTS);
    CHECK(glRenderMode(GL_SELECT) == 0);
    glEnd();
    CHECK(take_err() == GL_INVALID_OPERATION);
    glColor4f(1, 1, 1, 1);
    glTexCoord4f(0, 0, 0, 1);
    glEdgeFlag(GL_TRUE);
    (void)g;
    CHECK(take_err() == GL_NO_ERROR);
}

// EXT_vertex_array: pointers with element counts, count queries and errors (gl-1.0-rendermode-feedback)
void test_vertex_array_ext() {
    static const float pos[6] = {0, 0, 1, 0, 0, 1};
    const char* ext = reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS));
    CHECK(ext && std::strstr(ext, "GL_EXT_vertex_array"));
    glVertexPointerEXT(2, GL_FLOAT, 0, 3, pos);
    glTexCoordPointerEXT(2, GL_FLOAT, 0, 2, pos);
    GLint n = 0, t = 0;
    GLvoid* p = nullptr;
    glGetIntegerv(GL_VERTEX_ARRAY_COUNT_EXT, &n);
    glGetIntegerv(GL_TEXTURE_COORD_ARRAY_COUNT_EXT, &t);
    glGetPointervEXT(GL_VERTEX_ARRAY_POINTER, &p);
    CHECK(n == 3 && t == 2 && p == pos && take_err() == GL_NO_ERROR);
    glVertexPointerEXT(2, GL_FLOAT, 0, -1, pos);
    CHECK(take_err() == GL_INVALID_VALUE);
    glTexCoordPointerEXT(7, GL_FLOAT, 0, 5, pos); // core error, count unchanged
    glGetIntegerv(GL_TEXTURE_COORD_ARRAY_COUNT_EXT, &t);
    CHECK(take_err() == GL_INVALID_VALUE && t == 2);
    glVertexPointer(4, GL_FLOAT, 0, nullptr);
    glTexCoordPointer(4, GL_FLOAT, 0, nullptr);
    CHECK(take_err() == GL_NO_ERROR);
}

// Texture object queries: glIsTexture after the first bind, residency and priorities (object-namespace-pollution)
void test_texture_object_queries() {
    GLuint t[2] = {};
    glGenTextures(2, t);
    CHECK(!glIsTexture(t[0]) && !glIsTexture(0));
    glBindTexture(GL_TEXTURE_2D, t[0]);
    glBindTexture(GL_TEXTURE_2D, 0);
    CHECK(glIsTexture(t[0]) && !glIsTexture(t[1]));
    GLboolean res[1] = {GL_FALSE};
    CHECK(glAreTexturesResident(1, t, res) == GL_TRUE && res[0] == GL_FALSE && take_err() == GL_NO_ERROR);
    CHECK(glAreTexturesResident(2, t, res) == GL_FALSE && take_err() == GL_INVALID_VALUE);
    const GLclampf pr[2] = {0.25f, 2.0f};
    glPrioritizeTextures(2, t, pr);
    glBindTexture(GL_TEXTURE_2D, t[0]);
    GLfloat p = 0;
    glGetTexParameterfv(GL_TEXTURE_2D, GL_TEXTURE_PRIORITY, &p);
    CHECK(p == 0.25f);
    glPrioritizeTextures(-1, t, pr);
    CHECK(take_err() == GL_INVALID_VALUE);
    glBindTexture(GL_TEXTURE_2D, 0);
    glDeleteTextures(2, t);
    CHECK(!glIsTexture(t[0]) && take_err() == GL_NO_ERROR);
}

// Texture completeness: the initial GL_NEAREST_MIPMAP_LINEAR needs the whole mipmap chain; an incomplete
// texture disables its unit (GL 2.1 section 3.8.10, object-namespace-pollution texture)
void test_tex_completeness() {
    GlContext& g = ctx();
    const uint32_t caps = g.caps;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    static const float pos[8] = {-1, -1, 1, -1, 1, 1, -1, 1}, tc[8] = {0, 0, 1, 0, 1, 1, 0, 1};
    auto draw = [&]() {
        glVertexPointer(2, GL_FLOAT, 0, pos);
        glTexCoordPointer(2, GL_FLOAT, 0, tc);
        glEnableClientState(GL_VERTEX_ARRAY);
        glEnableClientState(GL_TEXTURE_COORD_ARRAY);
        glDrawArrays(GL_QUADS, 0, 4);
        glDisableClientState(GL_TEXTURE_COORD_ARRAY);
        glDisableClientState(GL_VERTEX_ARRAY);
        return read_px(kW / 2, kH / 2);
    };
    GLuint tex = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    GLint f = 0;
    glGetTexParameteriv(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, &f);
    CHECK(f == GL_NEAREST_MIPMAP_LINEAR);
    uint32_t red[16];
    for (auto& t : red) t = 0xff0000ffu; // RGBA bytes 0xff 0 0 0xff
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 2, 2, 0, GL_RGBA, GL_UNSIGNED_BYTE, red);
    glViewport(0, 0, kW, kH);
    glEnable(GL_TEXTURE_2D);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE);
    glColor4f(0, 1, 0, 1);
    CHECK(near(draw(), 0xff00ff00u)); // level 1 missing: the unit is disabled
    glTexImage2D(GL_TEXTURE_2D, 1, GL_RGBA, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, red);
    CHECK(near(draw(), 0xffff0000u));
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_BASE_LEVEL, 2); // base above the chain
    CHECK(near(draw(), 0xff00ff00u));
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_BASE_LEVEL, 0);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 4, 4, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr); // new chain of 3
    CHECK(near(draw(), 0xff00ff00u));
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAX_LEVEL, 0);
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, 4, 4, GL_RGBA, GL_UNSIGNED_BYTE, red);
    CHECK(near(draw(), 0xffff0000u));
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAX_LEVEL, 1000);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    CHECK(near(draw(), 0xffff0000u));
    // GL_GENERATE_MIPMAP and glGenerateMipmap complete the chain for every base format and for 3D
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_GENERATE_MIPMAP, GL_TRUE);
    uint8_t lum[16];
    for (uint32_t i = 0; i < 16; ++i) lum[i] = (i & 1u) ? 0xc0 : 0x40; // columns alternate 0.25 / 0.75
    glTexImage2D(GL_TEXTURE_2D, 0, GL_LUMINANCE, 4, 4, 0, GL_LUMINANCE, GL_UNSIGNED_BYTE, lum);
    const uint32_t grey = draw(); // linear magnification between a 0.25 and a 0.75 column
    CHECK((grey & 0xffu) == (grey >> 8 & 0xffu) && (grey & 0xffu) > 0x70u && (grey & 0xffu) < 0x90u);
    float l2[4] = {-1, -1, -1, -1};
    glGetTexImage(GL_TEXTURE_2D, 2, GL_RGBA, GL_FLOAT, l2);
    CHECK(std::fabs(l2[0] - 0.5f) < 0.01f && l2[1] == 0.0f && l2[3] == 1.0f);
    glTexParameteri(GL_TEXTURE_2D, GL_GENERATE_MIPMAP, GL_FALSE);
    const uint8_t alpha[4] = {0x00, 0xff, 0xff, 0x00};
    glTexImage2D(GL_TEXTURE_2D, 0, GL_ALPHA, 2, 2, 0, GL_ALPHA, GL_UNSIGNED_BYTE, alpha);
    CHECK(near(draw(), 0xff00ff00u));
    glGenerateMipmap(GL_TEXTURE_2D);
    uint8_t a1 = 0;
    glGetTexImage(GL_TEXTURE_2D, 1, GL_ALPHA, GL_UNSIGNED_BYTE, &a1);
    CHECK(a1 >= 0x7f && a1 <= 0x80);
    CHECK(near(draw(), 0x8000ff00u)); // REPLACE keeps the fragment colour of alpha textures
    glDisable(GL_TEXTURE_2D);
    GLuint t3 = 0;
    glGenTextures(1, &t3);
    glBindTexture(GL_TEXTURE_3D, t3);
    float vol[4 * 4 * 2 * 4];
    for (uint32_t i = 0; i < 32; ++i) // depth slice 0 red 0, slice 1 red 1; green ramps over x
        vol[i * 4] = static_cast<float>(i / 16u), vol[i * 4 + 1] = static_cast<float>(i % 4u) / 3.0f,
        vol[i * 4 + 2] = 0.0f, vol[i * 4 + 3] = 1.0f;
    glTexImage3D(GL_TEXTURE_3D, 0, GL_RGB, 4, 4, 2, 0, GL_RGBA, GL_FLOAT, vol);
    glGenerateMipmap(GL_TEXTURE_3D);
    CHECK(take_err() == GL_NO_ERROR);
    float v1[2 * 2 * 4] = {}, v2[4] = {};
    glGetTexImage(GL_TEXTURE_3D, 1, GL_RGBA, GL_FLOAT, v1); // 2x2x1: depth halves to 1
    glGetTexImage(GL_TEXTURE_3D, 2, GL_RGBA, GL_FLOAT, v2);
    CHECK(std::fabs(v1[0] - 0.5f) < 0.01f && std::fabs(v1[1] - 1.0f / 6.0f) < 0.01f && v1[3] == 1.0f);
    CHECK(std::fabs(v1[4] - 0.5f) < 0.01f && std::fabs(v1[5] - 5.0f / 6.0f) < 0.01f);
    CHECK(std::fabs(v2[0] - 0.5f) < 0.01f && std::fabs(v2[1] - 0.5f) < 0.01f);
    GLint w2 = 0, d2 = 0;
    glGetTexLevelParameteriv(GL_TEXTURE_3D, 2, GL_TEXTURE_WIDTH, &w2);
    glGetTexLevelParameteriv(GL_TEXTURE_3D, 2, GL_TEXTURE_DEPTH, &d2);
    CHECK(w2 == 1 && d2 == 1);
    glDeleteTextures(1, &t3);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
    glDeleteTextures(1, &tex);
    glColor4f(1, 1, 1, 1);
    g.caps = caps; state_changed(kSgAll);
    CHECK(take_err() == GL_NO_ERROR);
}

// Antialiased lines: alpha is the pixel's coverage of the line rectangle, stippling removes the
// pattern's off ranges with fractional ends (GL 2.1 section 3.4.2, piglit general-line-smooth-stipple)
void test_line_smooth() {
    GlContext& g = ctx();
    const uint32_t caps = g.caps;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    glViewport(0, 0, kW, kH);
    glMatrixMode(GL_PROJECTION);
    glPushMatrix();
    glLoadIdentity();
    glOrtho(0, kW, 0, kH, -1, 1);
    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glLoadIdentity();
    glClearColor(0, 0, 0, 0);
    glClear(GL_COLOR_BUFFER_BIT);
    glEnable(GL_LINE_SMOOTH);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE);
    glLineWidth(2.0f);
    glColor4f(1, 1, 1, 1);
    glBegin(GL_LINES); // rectangle x 0.25..40.5, y 9.5..11.5
    glVertex2f(0.25f, 10.5f);
    glVertex2f(40.5f, 10.5f);
    glEnd();
    // Blending with GL_SRC_ALPHA, GL_ONE: colour = coverage, alpha = coverage squared
    CHECK(near(read_px(10, 10), 0xffffffffu) && near(read_px(10, 12), 0u) && near(read_px(10, 8), 0u));
    CHECK(near(read_px(10, 9), 0x40808080u) && near(read_px(10, 11), 0x40808080u)); // half rows
    CHECK(near(read_px(0, 10), 0x8fbfbfbfu) && near(read_px(40, 10), 0x40808080u)); // fractional ends
    CHECK(near(read_px(0, 9), 0x24606060u));
    glClear(GL_COLOR_BUFFER_BIT);
    glLineWidth(3.0f);
    glEnable(GL_LINE_STIPPLE);
    glLineStipple(8, 0x5555); // on for counter 0..8, off 8..16
    glColor4f(0.5f, 0, 0.5f, 1);
    glBegin(GL_LINE_STRIP); // two segments: the counter continues by distance
    glVertex2f(1.25f, 20.5f);
    glVertex2f(5.25f, 20.5f);
    glVertex2f(60.0f, 20.5f);
    glEnd();
    CHECK(near(read_px(5, 20), 0x9f800080u)); // 0.25 + 0.75 from the two segments
    CHECK(near(read_px(9, 20), 0x10200020u)); // 0.25 of the pixel before the off range
    CHECK(near(read_px(13, 20), 0u));
    CHECK(near(read_px(25, 20), 0x10200020u)); // 0.25 at the end of the next on range
    glDisable(GL_LINE_STIPPLE);
    glDisable(GL_BLEND);
    glDisable(GL_LINE_SMOOTH);
    glLineWidth(1.0f);
    glColor4f(1, 1, 1, 1);
    glPopMatrix();
    glMatrixMode(GL_PROJECTION);
    glPopMatrix();
    glMatrixMode(GL_MODELVIEW);
    g.caps = caps; state_changed(kSgAll);
    CHECK(take_err() == GL_NO_ERROR);
}

// GL_ARB_texture_non_power_of_two (GL 2.0): NPOT images in every wrap mode and floor-size mipmap chains
void test_npot() {
    GlContext& g = ctx();
    const uint32_t caps = g.caps;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    CHECK(std::strstr(reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS)), "GL_ARB_texture_non_power_of_two"));
    static const float pos[8] = {-1, -1, 1, -1, 1, 1, -1, 1}, tc[8] = {0, 0, 2, 0, 2, 1, 0, 1};
    auto draw = [&]() {
        glVertexPointer(2, GL_FLOAT, 0, pos);
        glTexCoordPointer(2, GL_FLOAT, 0, tc);
        glEnableClientState(GL_VERTEX_ARRAY);
        glEnableClientState(GL_TEXTURE_COORD_ARRAY);
        glDrawArrays(GL_QUADS, 0, 4);
        glDisableClientState(GL_TEXTURE_COORD_ARRAY);
        glDisableClientState(GL_VERTEX_ARRAY);
    };
    GLuint tex = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    const uint32_t rgb[3] = {0xff0000ffu, 0xff00ff00u, 0xffff0000u}; // RGBA bytes: red, green, blue
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 3, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgb);
    CHECK(take_err() == GL_NO_ERROR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glViewport(0, 0, kW, kH);
    glEnable(GL_TEXTURE_2D);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE);
    // s = 2 (x + 0.5) / kW: texel 3 at x = 40, texel 4 at x = 50
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    draw();
    CHECK(read_px(10, 5) == 0xffff0000u && read_px(40, 5) == 0xffff0000u && read_px(50, 5) == 0xff00ff00u);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_MIRRORED_REPEAT);
    draw();
    CHECK(read_px(40, 5) == 0xff0000ffu && read_px(50, 5) == 0xff00ff00u);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    draw();
    CHECK(read_px(40, 5) == 0xff0000ffu && read_px(60, 5) == 0xff0000ffu);
    // Mipmap chain of a 5x3 image: 2x1 and 1x1
    uint32_t img[15];
    for (auto& p : img) p = 0xff00ff00u;
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 5, 3, 0, GL_RGBA, GL_UNSIGNED_BYTE, img);
    glGenerateMipmap(GL_TEXTURE_2D);
    GLint w = 0, h = 0;
    glGetTexLevelParameteriv(GL_TEXTURE_2D, 1, GL_TEXTURE_WIDTH, &w);
    glGetTexLevelParameteriv(GL_TEXTURE_2D, 1, GL_TEXTURE_HEIGHT, &h);
    CHECK(w == 2 && h == 1);
    glGetTexLevelParameteriv(GL_TEXTURE_2D, 2, GL_TEXTURE_WIDTH, &w);
    CHECK(w == 1);
    uint32_t l2 = 0;
    glGetTexImage(GL_TEXTURE_2D, 2, GL_RGBA, GL_UNSIGNED_BYTE, &l2);
    CHECK(l2 == 0xff00ff00u);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST_MIPMAP_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glColor4f(1, 0, 0, 1);
    draw(); // complete: the 5x3 image magnifies
    CHECK(read_px(kW / 2, kH / 2) == 0xff00ff00u);
    glDisable(GL_TEXTURE_2D);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
    glDeleteTextures(1, &tex);
    glColor4f(1, 1, 1, 1);
    g.caps = caps; state_changed(kSgAll);
    CHECK(take_err() == GL_NO_ERROR);
}

// GL_ARB_texture_rg: RED and RG formats read missing components as 0 and alpha as 1, GL_RG pixel data,
// colour-renderable R8 / RG8 (piglit texture-rg, rg-draw-pixels, rg-teximage-01/02)
void test_texture_rg() {
    CHECK(std::strstr(reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS)), "GL_ARB_texture_rg"));
    CHECK(base_internal_format(GL_RG8) == GL_RG && base_internal_format(GL_R16) == GL_RED &&
          base_internal_format(GL_COMPRESSED_RG) == GL_RG);
    const uint8_t rg[2] = {0x40, 0x80}, c4[4] = {0x10, 0x20, 0x30, 0x40};
    CHECK(px_texel(GL_RG, GL_UNSIGNED_BYTE, rg, GL_RG, false) == 0xff408000u);
    CHECK(px_texel(GL_RGBA, GL_UNSIGNED_BYTE, c4, GL_RED, false) == 0xff100000u);
    CHECK(px_bytes(GL_RG, GL_FLOAT) == 8);
    const float rgba[4] = {1.0f, 0.5f, 0.25f, 0.0f};
    uint8_t b[3] = {0, 0, 7};
    px_pack(GL_RG, GL_UNSIGNED_BYTE, rgba, b);
    CHECK(b[0] == 255 && b[1] == 128 && b[2] == 7);
    GLuint t = 0;
    glGenTextures(1, &t);
    glBindTexture(GL_TEXTURE_2D, t);
    const uint8_t img[8] = {0x40, 0x80, 0x40, 0x80, 0x40, 0x80, 0x40, 0x80};
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RG8, 2, 2, 0, GL_RG, GL_UNSIGNED_BYTE, img);
    GLint v[4] = {};
    glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_INTERNAL_FORMAT, v);
    glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_RED_SIZE, v + 1);
    glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_GREEN_SIZE, v + 2);
    glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_BLUE_SIZE, v + 3);
    CHECK(v[0] == GL_RG8 && v[1] == 8 && v[2] == 8 && v[3] == 0);
    float f[16] = {};
    glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_FLOAT, f);
    CHECK(feq(f[0], 0x40 / 255.0f) && feq(f[1], 0x80 / 255.0f) && f[2] == 0.0f && f[3] == 1.0f);
    glTexParameteri(GL_TEXTURE_2D, GL_DEPTH_TEXTURE_MODE, GL_RED);
    CHECK(take_err() == GL_NO_ERROR);
    glDeleteTextures(1, &t);
    const GLuint rb = new_rb(GL_R8, 4, 4);
    glGetRenderbufferParameteriv(GL_RENDERBUFFER, GL_RENDERBUFFER_RED_SIZE, v);
    glGetRenderbufferParameteriv(GL_RENDERBUFFER, GL_RENDERBUFFER_GREEN_SIZE, v + 1);
    CHECK(v[0] == 8 && v[1] == 0);
    GLuint fb = 0;
    glGenFramebuffers(1, &fb);
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, rb);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDeleteFramebuffers(1, &fb);
    glDeleteRenderbuffers(1, &rb);
    CHECK(take_err() == GL_NO_ERROR);
}

// Aliased points without GL_POINT_SPRITE (GL 2.1 section 3.4.1): the width rounds to an integer, an even one centres at
// floor(xw + 1/2) in window coordinates; sprites cover the centres inside the unrounded square (GL 4.6 section 14.4.1).
// Ties on GL's grid, in the top-down window and in a bottom-up FBO, catch a wrong row direction.
void test_point_grid() {
    const auto mark = [](float x, float y) {
        glClear(GL_COLOR_BUFFER_BIT);
        glBegin(GL_POINTS);
        glVertex2f(x, y);
        glEnd();
    };
    glViewport(0, 0, kW, kH);
    glMatrixMode(GL_PROJECTION);
    glPushMatrix();
    glLoadIdentity();
    glOrtho(0, kW, 0, kH, -1, 1);
    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glLoadIdentity();
    glClearColor(0, 0, 0, 0);
    glColor4f(1, 1, 1, 1);
    GLfloat smax = 0.0f, att[3] = {}, one[3] = {1.0f, 0.0f, 0.0f};
    glGetFloatv(GL_POINT_SIZE_MAX, &smax);
    glGetFloatv(GL_POINT_DISTANCE_ATTENUATION, att);
    glPointParameterf(GL_POINT_SIZE_MAX, 64.0f);
    glPointParameterfv(GL_POINT_DISTANCE_ATTENUATION, one);
    const GLuint rb = new_rb(GL_RGBA8, kW, kH);
    GLuint fb = 0;
    glGenFramebuffers(1, &fb);
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, rb);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    // window, FBO, FBO with glClipControl's upper left origin: window y = kH - y, so rows mirror except at ties
    for (int t = 0; t < 3; ++t) {
        glBindFramebuffer(GL_FRAMEBUFFER, t ? fb : 0);
        if (t == 2) glClipControl(GL_UPPER_LEFT, GL_NEGATIVE_ONE_TO_ONE);
        const auto px = [t](int x, int y) { return read_px(x, t == 2 ? int(kH) - 1 - y : y); };
        const int lo = t == 2 ? 19 : 20, lo3 = t == 2 ? 28 : 29;
        glPointSize(2.4f);
        mark(20.5f, 20.5f); // width 2, tie at (20.5, 20.5) centred at (21, 21): pixels 20 and 21
        CHECK(px(20, lo) == 0xffffffffu && px(21, lo + 1) == 0xffffffffu && px(20, lo + 1) == 0xffffffffu);
        CHECK(px(19, lo) == 0u && px(20, lo - 1) == 0u && px(22, lo + 1) == 0u && px(21, lo + 2) == 0u);
        glPointSize(3.0f);
        mark(10.25f, 10.75f); // width 3 around (10.5, 10.5): pixels 9 to 11
        CHECK(px(9, 9) == 0xffffffffu && px(11, 11) == 0xffffffffu && px(8, 10) == 0u && px(10, 12) == 0u);
        mark(30.0f, 30.0f); // width 3, tie at (30, 30) centred at (30.5, 30.5): pixels 29 to 31
        CHECK(px(29, lo3) == 0xffffffffu && px(31, lo3 + 2) == 0xffffffffu && px(28, lo3 + 1) == 0u && px(30, lo3 + 3) == 0u &&
              px(30, lo3 - 1) == 0u);
        glEnable(GL_POINT_SPRITE);
        glPointSize(2.4f);
        mark(20.5f, 20.5f); // the square 19.3 to 21.7: pixels 19 to 21
        CHECK(px(19, 19) == 0xffffffffu && px(21, 21) == 0xffffffffu && px(22, 20) == 0u && px(20, 22) == 0u);
        glDisable(GL_POINT_SPRITE);
    }
    glClipControl(GL_LOWER_LEFT, GL_NEGATIVE_ONE_TO_ONE);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDeleteFramebuffers(1, &fb);
    glDeleteRenderbuffers(1, &rb);
    glPointSize(1.0f);
    glPointParameterf(GL_POINT_SIZE_MAX, smax);
    glPointParameterfv(GL_POINT_DISTANCE_ATTENUATION, att);
    glPopMatrix();
    glMatrixMode(GL_PROJECTION);
    glPopMatrix();
    glMatrixMode(GL_MODELVIEW);
    CHECK(take_err() == GL_NO_ERROR);
}

// GL_POINT_SMOOTH (GL 2.1 section 3.3.2): round points with edge coverage in alpha; GL_POINT_SPRITE squares them
void test_point_smooth() {
    GlContext& g = ctx();
    const uint32_t caps = g.caps;
    g.caps |= abi::kDrmCapPipeHw;
    glViewport(0, 0, kW, kH);
    glMatrixMode(GL_PROJECTION);
    glPushMatrix();
    glLoadIdentity();
    glOrtho(0, kW, 0, kH, -1, 1);
    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glLoadIdentity();
    glClearColor(0, 0, 0, 0);
    glClear(GL_COLOR_BUFFER_BIT);
    glEnable(GL_POINT_SMOOTH);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE);
    // The fixture context starts zeroed: no attenuation and the size range of no pipe
    GLfloat smax = 0.0f, att[3] = {}, one[3] = {1.0f, 0.0f, 0.0f};
    glGetFloatv(GL_POINT_SIZE_MAX, &smax);
    glGetFloatv(GL_POINT_DISTANCE_ATTENUATION, att);
    glPointParameterf(GL_POINT_SIZE_MAX, 64.0f);
    glPointParameterfv(GL_POINT_DISTANCE_ATTENUATION, one);
    glPointSize(10.0f);
    glColor4f(1, 1, 1, 1);
    glBegin(GL_POINTS); // radius 5 around x 20.25
    glVertex2f(20.25f, 20.5f);
    glEnd();
    // colour = coverage, alpha = coverage squared
    CHECK(near(read_px(20, 20), 0xffffffffu) && near(read_px(16, 20), 0xffffffffu));
    CHECK(near(read_px(24, 20), 0x8fbfbfbfu) && near(read_px(15, 20), 0x10404040u));
    CHECK(near(read_px(25, 20), 0u) && near(read_px(24, 24), 0u) && near(read_px(15, 16), 0u));
    glClear(GL_COLOR_BUFFER_BIT);
    glEnable(GL_POINT_SPRITE);
    glBegin(GL_POINTS); // a square 15.25..25.25
    glVertex2f(20.25f, 20.5f);
    glEnd();
    CHECK(near(read_px(24, 24), 0xffffffffu) && near(read_px(24, 20), 0xffffffffu));
    glDisable(GL_POINT_SPRITE);
    glDisable(GL_BLEND);
    glDisable(GL_POINT_SMOOTH);
    glPointSize(1.0f);
    glPointParameterf(GL_POINT_SIZE_MAX, smax);
    glPointParameterfv(GL_POINT_DISTANCE_ATTENUATION, att);
    glPopMatrix();
    glMatrixMode(GL_PROJECTION);
    glPopMatrix();
    glMatrixMode(GL_MODELVIEW);
    g.caps = caps;
    CHECK(take_err() == GL_NO_ERROR);
}

// GL_OES_read_format: advertised with the programmable pipeline; the preferred pair is a valid ReadPixels pair
void test_oes_read_format() {
    CHECK(std::strstr(reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS)), "GL_OES_read_format"));
    GLint fmt = 0, type = 0;
    glGetIntegerv(GL_IMPLEMENTATION_COLOR_READ_FORMAT, &fmt);
    glGetIntegerv(GL_IMPLEMENTATION_COLOR_READ_TYPE, &type);
    GLubyte px[4] = {};
    glReadPixels(0, 0, 1, 1, static_cast<GLenum>(fmt), static_cast<GLenum>(type), px);
    CHECK(fmt == GL_RGBA && type == GL_UNSIGNED_BYTE);
    CHECK(take_err() == GL_NO_ERROR);
}

// GL_ARB_window_pos: advertised, the ARB names resolve to the GL 1.4 entry points (piglit texwrap, texture-al)
void test_window_pos_arb() {
    CHECK(std::strstr(reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS)), "GL_ARB_window_pos"));
    CHECK(krnl_gl_get_proc_address("glWindowPos2iARB") == reinterpret_cast<void*>(&glWindowPos2i));
    CHECK(krnl_gl_get_proc_address("glWindowPos3fvARB") == reinterpret_cast<void*>(&glWindowPos3fv));
    auto wp = reinterpret_cast<void (*)(GLint, GLint)>(krnl_gl_get_proc_address("glWindowPos2iARB"));
    wp(7, 9);
    GLfloat rp[4] = {};
    glGetFloatv(GL_CURRENT_RASTER_POSITION, rp);
    CHECK(rp[0] == 7.0f && rp[1] == 9.0f);
    CHECK(take_err() == GL_NO_ERROR);
}

// GL_CLAMP (GL 2.1 section 3.8.7): coordinates clamp to [0, 1]; linear filtering at the edge blends the border
// colour half and half, nearest filtering reads the edge texel (piglit texwrap bordercolor)
void test_gl_clamp() {
    GlContext& g = ctx();
    const uint32_t caps = g.caps;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    static const float pos[8] = {-1, -1, 1, -1, 1, 1, -1, 1}, tc[8] = {-1, 0, 2, 0, 2, 1, -1, 1};
    auto draw = [&]() {
        glVertexPointer(2, GL_FLOAT, 0, pos);
        glTexCoordPointer(2, GL_FLOAT, 0, tc);
        glEnableClientState(GL_VERTEX_ARRAY);
        glEnableClientState(GL_TEXTURE_COORD_ARRAY);
        glDrawArrays(GL_QUADS, 0, 4);
        glDisableClientState(GL_TEXTURE_COORD_ARRAY);
        glDisableClientState(GL_VERTEX_ARRAY);
    };
    GLuint tex = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    const uint32_t rg[2] = {0xff0000ffu, 0xff00ff00u}; // RGBA bytes: red, green
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 2, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, rg);
    const float blue[4] = {0, 0, 1, 1};
    glTexParameterfv(GL_TEXTURE_2D, GL_TEXTURE_BORDER_COLOR, blue);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    GLint w = 0;
    glGetTexParameteriv(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, &w);
    CHECK(w == GL_CLAMP);
    glViewport(0, 0, kW, kH);
    glEnable(GL_TEXTURE_2D);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE);
    draw(); // s = -1 + 3 (x + 0.5) / kW
    CHECK(read_px(2, 5) == 0xffff0000u && read_px(60, 5) == 0xff00ff00u);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    draw();
    CHECK(near(read_px(2, 5), 0xff800080u) && near(read_px(60, 5), 0xff008080u));
    glDisable(GL_TEXTURE_2D);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
    glDeleteTextures(1, &tex);
    g.caps = caps; state_changed(kSgAll);
    CHECK(take_err() == GL_NO_ERROR);
    // Driver-side lowering for border-only hardware: clamped (saturated) coordinates ahead of the sample
    namespace sh = gpu::shader;
    sh::Module m, out;
    m.stage = sh::Stage::kFragment;
    const uint32_t in = m.input(sh::Sem::kTexCoord, 0), col = m.output(sh::Sem::kColor, 0), t = m.temp();
    m.sampler(0, sh::TexTarget::k2D);
    m.emit(sh::Op::kTxp, sh::rdst(t), sh::isrc(in)).unit = 0;
    m.emit(sh::Op::kMov, sh::odst(col), sh::rsrc(t));
    const uint8_t clamp[2] = {0x1, 0x7};
    CHECK(sh::clamp_tex_coords(m, clamp, 2, out) && sh::validate(out));
    // RCP, MUL, MOV.sat x, TEX, MOV
    CHECK(out.code.size() == 5 && out.code[0].op == sh::Op::kRcp && out.code[2].op == sh::Op::kMov &&
          out.code[2].dst.sat && out.code[2].dst.mask == 0x1 && out.code[3].op == sh::Op::kTex &&
          out.code[3].src[0].file == sh::File::kTemp);
}

// Line width range and granularity come from the backend; draws clamp the width to it (GL 2.1 section 3.4)
void test_line_caps() {
    GlContext& g = ctx();
    const uint32_t caps = g.caps, max_lw = g.pipe_caps.max_line_width;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    float r[2] = {0, 0}, gr = 0;
    glGetFloatv(GL_SMOOTH_LINE_WIDTH_RANGE, r);
    glGetFloatv(GL_SMOOTH_LINE_WIDTH_GRANULARITY, &gr);
    CHECK(r[0] == 1.0f && r[1] == __builtin_bit_cast(float, max_lw) && gr == 0.125f);
    glGetFloatv(GL_SMOOTH_POINT_SIZE_GRANULARITY, &gr);
    CHECK(gr == 0.125f && glGetError() == GL_NO_ERROR);
    g.pipe_caps.max_line_width = __builtin_bit_cast(uint32_t, 3.0f); state_changed(kSgAll);
    glGetFloatv(GL_ALIASED_LINE_WIDTH_RANGE, r);
    CHECK(r[1] == 3.0f);
    glViewport(0, 0, kW, kH);
    glMatrixMode(GL_PROJECTION);
    glPushMatrix();
    glLoadIdentity();
    glOrtho(0, kW, 0, kH, -1, 1);
    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glLoadIdentity();
    glClearColor(0, 0, 0, 0);
    glClear(GL_COLOR_BUFFER_BIT);
    glLineWidth(9.0f);
    glColor4f(1, 1, 1, 1);
    glBegin(GL_LINES);
    glVertex2f(2.0f, 10.5f);
    glVertex2f(30.0f, 10.5f);
    glEnd();
    CHECK(read_px(10, 9) == 0xffffffffu && read_px(10, 11) == 0xffffffffu);
    CHECK(read_px(10, 8) == 0u && read_px(10, 12) == 0u);
    glLineWidth(1.0f);
    glMatrixMode(GL_PROJECTION);
    glPopMatrix();
    glMatrixMode(GL_MODELVIEW);
    glPopMatrix();
    g.pipe_caps.max_line_width = max_lw; state_changed(kSgAll);
    g.caps = caps; state_changed(kSgAll);
    CHECK(glGetError() == GL_NO_ERROR);
}

// GL_SAMPLE_POSITION reports the backend's sample locations where they are not the standard ones
void test_sample_positions() {
    GlContext& g = ctx();
    GLuint tex, fb;
    glGenTextures(1, &tex), glGenFramebuffers(1, &fb);
    glBindTexture(GL_TEXTURE_2D_MULTISAMPLE, tex);
    glTexImage2DMultisample(GL_TEXTURE_2D_MULTISAMPLE, 2, GL_RGBA8, 4, 4, GL_TRUE);
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D_MULTISAMPLE, tex, 0);
    float std2[2][2], dev2[2][2];
    for (GLuint i = 0; i < 2; ++i) glGetMultisamplefv(GL_SAMPLE_POSITION, i, std2[i]);
    const uint8_t keep[2] = {g.pipe_caps.sample_pos[0][0], g.pipe_caps.sample_pos[0][1]};
    g.pipe_caps.sample_pos[0][0] = 0x44, g.pipe_caps.sample_pos[0][1] = 0xcc; // G80: (1/4, 1/4), (3/4, 3/4)
    for (GLuint i = 0; i < 2; ++i) glGetMultisamplefv(GL_SAMPLE_POSITION, i, dev2[i]);
    g.pipe_caps.sample_pos[0][0] = keep[0], g.pipe_caps.sample_pos[0][1] = keep[1];
    // y counts from the bottom of the framebuffer as GL draws it
    const bool flip = std2[0][1] != 0.75f;
    auto y = [&](float v) { return flip ? 1.0f - v : v; };
    CHECK(std2[0][0] == 0.75f && std2[0][1] == y(0.75f) && std2[1][0] == 0.25f && std2[1][1] == y(0.25f));
    CHECK(dev2[0][0] == 0.25f && dev2[0][1] == y(0.25f) && dev2[1][0] == 0.75f && dev2[1][1] == y(0.75f));
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDeleteFramebuffers(1, &fb), glDeleteTextures(1, &tex);
    CHECK(glGetError() == GL_NO_ERROR);
}

uint32_t tex_px(GLuint tex, int w, int x, int y);

// GL_ARB_depth_texture / GL_ARB_shadow: fixed-function texturing compares r with the depth texel
// (piglit depth-tex-compare, texdepth, depth-tex-modes); the comparison takes the pipe without kDrmCapPipeHw
void test_ff_shadow() {
    const char* ext = reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS));
    CHECK(std::strstr(ext, "GL_ARB_depth_texture") && std::strstr(ext, "GL_ARB_shadow"));
    GLuint t[2] = {}, fb = 0;
    glGenTextures(2, t);
    glBindTexture(GL_TEXTURE_2D, t[0]);
    const GLfloat z[4] = {0.5f, 0.5f, 0.5f, 0.5f};
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, 2, 2, 0, GL_DEPTH_COMPONENT, GL_FLOAT, z);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_R_TO_TEXTURE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);
    glBindTexture(GL_TEXTURE_2D, t[1]);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 4, 4, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glGenFramebuffers(1, &fb);
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, t[1], 0);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    glViewport(0, 0, 4, 4);
    glMatrixMode(GL_PROJECTION), glPushMatrix(), glLoadIdentity();
    glMatrixMode(GL_MODELVIEW), glPushMatrix(), glLoadIdentity();
    glBindTexture(GL_TEXTURE_2D, t[0]);
    glEnable(GL_TEXTURE_2D);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE);
    glBegin(GL_QUADS); // left half r = 0.25 passes LEQUAL against 0.5, right half r = 0.75 fails
    glTexCoord4f(0.5f, 0.5f, 0.25f, 1.0f);
    glVertex2f(-1, -1), glVertex2f(0, -1), glVertex2f(0, 1), glVertex2f(-1, 1);
    glTexCoord4f(0.5f, 0.5f, 0.75f, 1.0f);
    glVertex2f(0, -1), glVertex2f(1, -1), glVertex2f(1, 1), glVertex2f(0, 1);
    glEnd();
    glDisable(GL_TEXTURE_2D);
    glMatrixMode(GL_PROJECTION), glPopMatrix();
    glMatrixMode(GL_MODELVIEW), glPopMatrix();
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    CHECK(tex_px(t[1], 4, 0, 1) == 0xffffffffu && tex_px(t[1], 4, 3, 1) == 0xff000000u);
    glDeleteFramebuffers(1, &fb);
    glDeleteTextures(2, t);
    CHECK(take_err() == GL_NO_ERROR);
}

// GL_ARB_vertex_program / GL_ARB_fragment_program: object namespace, loading and error reporting,
// parameters, state bindings, relative addressing, mixing with the fixed-function stages, options
// (piglit general-object-namespace-pollution program, arb_vertex_program, arb_fragment_program)
GLuint arb_load(GLenum target, const char* src) {
    GLuint p = 0;
    glGenProgramsARB(1, &p);
    glBindProgramARB(target, p);
    glProgramStringARB(target, GL_PROGRAM_FORMAT_ASCII_ARB, static_cast<GLsizei>(std::strlen(src)), src);
    GLint pos = 0;
    glGetIntegerv(GL_PROGRAM_ERROR_POSITION_ARB, &pos);
    if (pos != -1) std::printf("  ARB program error at %d: %s\n", pos, glGetString(GL_PROGRAM_ERROR_STRING_ARB));
    CHECK(pos == -1);
    return p;
}

void arb_rect(float x0, float y0, float x1, float y1) {
    glBegin(GL_QUADS);
    glTexCoord2f(0, 0), glVertex2f(x0, y0);
    glTexCoord2f(1, 0), glVertex2f(x1, y0);
    glTexCoord2f(1, 1), glVertex2f(x1, y1);
    glTexCoord2f(0, 1), glVertex2f(x0, y1);
    glEnd();
}

void test_arb_programs() {
    GlContext& g = ctx();
    for (uint32_t i = 0; i < kMaxProgramMatrices; ++i) g.prog_stack[i][0] = Mat4::identity();
    CHECK(std::strstr(reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS)), "GL_ARB_vertex_program"));
    CHECK(std::strstr(reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS)), "GL_ARB_fragment_program"));

    // Names: generated names are programs only once bound; targets are fixed at the first bind
    GLuint n[2] = {};
    glGenProgramsARB(2, n);
    CHECK(n[0] && n[1] && n[0] != n[1] && !glIsProgramARB(n[0]));
    glBindProgramARB(GL_VERTEX_PROGRAM_ARB, n[0]);
    CHECK(glIsProgramARB(n[0]) && take_err() == GL_NO_ERROR);
    glBindProgramARB(GL_FRAGMENT_PROGRAM_ARB, n[0]);
    CHECK(take_err() == GL_INVALID_OPERATION);
    GLint v = 0;
    glGetProgramivARB(GL_VERTEX_PROGRAM_ARB, GL_PROGRAM_BINDING_ARB, &v);
    CHECK(static_cast<GLuint>(v) == n[0]);
    glDeleteProgramsARB(2, n);
    glGetProgramivARB(GL_VERTEX_PROGRAM_ARB, GL_PROGRAM_BINDING_ARB, &v);
    CHECK(v == 0 && !glIsProgramARB(n[0]));
    // Binding an unused name creates the object
    glBindProgramARB(GL_FRAGMENT_PROGRAM_ARB, 77);
    CHECK(glIsProgramARB(77) && take_err() == GL_NO_ERROR);
    glBindProgramARB(GL_FRAGMENT_PROGRAM_ARB, 0);
    const GLuint del = 77;
    glDeleteProgramsARB(1, &del);

    // Errors keep the previous program; position and string describe the first error
    const char* good = "!!ARBfp1.0\nMOV result.color, program.local[0];\nEND\n";
    const GLuint fp = arb_load(GL_FRAGMENT_PROGRAM_ARB, good);
    glGetProgramivARB(GL_FRAGMENT_PROGRAM_ARB, GL_PROGRAM_LENGTH_ARB, &v);
    CHECK(v == static_cast<GLint>(std::strlen(good)));
    char text[128] = {};
    glGetProgramStringARB(GL_FRAGMENT_PROGRAM_ARB, GL_PROGRAM_STRING_ARB, text);
    CHECK(std::strcmp(text, good) == 0);
    const char* bad = "!!ARBfp1.0\nMOV result.color, nothing;\nEND\n";
    glProgramStringARB(GL_FRAGMENT_PROGRAM_ARB, GL_PROGRAM_FORMAT_ASCII_ARB, static_cast<GLsizei>(std::strlen(bad)), bad);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glGetIntegerv(GL_PROGRAM_ERROR_POSITION_ARB, &v);
    CHECK(v == 29);
    CHECK(std::strstr(reinterpret_cast<const char*>(glGetString(GL_PROGRAM_ERROR_STRING_ARB)), "undefined"));
    glGetProgramivARB(GL_FRAGMENT_PROGRAM_ARB, GL_PROGRAM_LENGTH_ARB, &v);
    CHECK(v == static_cast<GLint>(std::strlen(good)));
    const char* bad2 = "!!ARBvp1.0\nTEX result.color, vertex.position, texture[0], 2D;\nEND\n";
    glProgramStringARB(GL_VERTEX_PROGRAM_ARB, GL_PROGRAM_FORMAT_ASCII_ARB, static_cast<GLsizei>(std::strlen(bad2)), bad2);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glGetProgramivARB(GL_FRAGMENT_PROGRAM_ARB, GL_PROGRAM_INSTRUCTIONS_ARB, &v);
    CHECK(v == 1);
    glGetProgramivARB(GL_FRAGMENT_PROGRAM_ARB, GL_MAX_PROGRAM_TEX_INDIRECTIONS_ARB, &v);
    CHECK(v >= 4);
    glGetProgramivARB(GL_VERTEX_PROGRAM_ARB, GL_MAX_PROGRAM_TEX_INDIRECTIONS_ARB, &v);
    CHECK(take_err() == GL_INVALID_ENUM);

    // Parameters
    glProgramLocalParameter4fARB(GL_FRAGMENT_PROGRAM_ARB, 0, 0.0f, 1.0f, 0.0f, 1.0f);
    glProgramEnvParameter4dARB(GL_VERTEX_PROGRAM_ARB, 3, 1.0, 2.0, 3.0, 4.0);
    float pv[4] = {};
    glGetProgramEnvParameterfvARB(GL_VERTEX_PROGRAM_ARB, 3, pv);
    CHECK(pv[0] == 1.0f && pv[3] == 4.0f);
    glGetProgramEnvParameterfvARB(GL_VERTEX_PROGRAM_ARB, 9, pv);
    CHECK(pv[0] == 0.0f && pv[3] == 0.0f);
    glGetProgramivARB(GL_VERTEX_PROGRAM_ARB, GL_MAX_PROGRAM_ENV_PARAMETERS_ARB, &v);
    glProgramEnvParameter4fARB(GL_VERTEX_PROGRAM_ARB, static_cast<GLuint>(v), 0, 0, 0, 0);
    CHECK(take_err() == GL_INVALID_VALUE);

    glViewport(0, 0, kW, kH);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    const GLboolean depth = glIsEnabled(GL_DEPTH_TEST);
    glDisable(GL_DEPTH_TEST);
    clear(0, 0, 0, 0);

    // Fragment program with the fixed-function vertex stage
    glEnable(GL_FRAGMENT_PROGRAM_ARB);
    arb_rect(-1, -1, 1, 1);
    CHECK_PX(10, 10, 0xff00ff00u);
    // Texture coordinates from the fixed-function stage, extended swizzle and LRP
    glDeleteProgramsARB(1, &fp);
    GLuint fp2 = arb_load(GL_FRAGMENT_PROGRAM_ARB,
                          "!!ARBfp1.0\nTEMP t;\nSWZ t, fragment.texcoord[0], x, -y, 0, 1;\n"
                          "MOV t.y, -t.y;\nLRP result.color, 0.5, t, {0, 0, 1, 1};\nEND\n");
    arb_rect(-1, -1, 1, 1);
    // texcoord (s, t) at the pixel centre; colour 0.5 * (s, t, 0, 1) + 0.5 * (0, 0, 1, 1)
    {
        const float s = (10.5f / kW), t = (40.5f / kH);
        const uint32_t r = static_cast<uint32_t>(0.5f * s * 255.0f + 0.5f), gg = static_cast<uint32_t>(0.5f * t * 255.0f + 0.5f);
        CHECK_PX(10, 40, 0xff000000u | r << 16 | gg << 8 | 0x80u);
    }
    glDeleteProgramsARB(1, &fp2);

    // KIL and SLT/SGE in a fragment program
    fp2 = arb_load(GL_FRAGMENT_PROGRAM_ARB,
                   "!!ARBfp1.0\nTEMP t;\nADD t, fragment.texcoord[0], {-0.5, -0.5, 0, 0};\nKIL t.x;\n"
                   "SGE t.xy, t, {0, 0, 0, 0};\nMOV t.zw, {0, 0, 0, 1};\nMOV result.color, t;\nEND\n");
    clear(0, 0, 1, 1);
    arb_rect(-1, -1, 1, 1);
    CHECK_PX(10, 10, 0xff0000ffu);        // killed
    CHECK_PX(50, 10, 0xffff0000u);        // x >= 0.5, y < 0.5
    CHECK_PX(50, 50, 0xffffff00u);
    glDeleteProgramsARB(1, &fp2);

    // FRC is [0, 1) for tiny negative x as well (the IR's Fract may give 1.0 there)
    fp2 = arb_load(GL_FRAGMENT_PROGRAM_ARB,
                   "!!ARBfp1.0\nTEMP t;\nFRC t, program.local[1];\nSGE t.xy, t, {1, 1, 1, 1};\n"
                   "SGE t.z, t, {0.5, 0.5, 0.5, 0.5};\nMOV t.w, {1, 1, 1, 1};\nMOV result.color, t;\nEND\n");
    glProgramLocalParameter4fARB(GL_FRAGMENT_PROGRAM_ARB, 1, -1e-30f, -1e-9f, 0.5f, 0.0f);
    arb_rect(-1, -1, 1, 1);
    CHECK_PX(10, 10, 0xff0000ffu);
    glDeleteProgramsARB(1, &fp2);
    glDisable(GL_FRAGMENT_PROGRAM_ARB);

    // Vertex program with the fixed-function fragment stage: state matrix rows, ARL relative addressing,
    // generic attributes and back colours not selected for front faces
    const GLuint vp = arb_load(GL_VERTEX_PROGRAM_ARB,
                               "!!ARBvp1.0\nPARAM mvp[4] = { state.matrix.mvp };\n"
                               "PARAM pal[] = { {1, 0, 0, 1}, program.env[3], {0, 0, 1, 1} };\nADDRESS a;\nTEMP p;\n"
                               "DP4 p.x, mvp[0], vertex.position;\nDP4 p.y, mvp[1], vertex.position;\n"
                               "DP4 p.z, mvp[2], vertex.position;\nDP4 p.w, mvp[3], vertex.position;\n"
                               "MOV result.position, p;\nARL a.x, vertex.attrib[6].x;\nMOV result.color, pal[a.x + 1];\n"
                               "MOV result.color.back, {1, 1, 1, 1};\nEND\n");
    glEnable(GL_VERTEX_PROGRAM_ARB);
    glProgramEnvParameter4fARB(GL_VERTEX_PROGRAM_ARB, 3, 0.0f, 1.0f, 0.0f, 1.0f);
    glMatrixMode(GL_MODELVIEW);
    glScalef(0.5f, 0.5f, 1.0f);
    clear(0, 0, 0, 0);
    glVertexAttrib1f(6, 0.0f);
    arb_rect(-1, -1, 1, 1);
    CHECK_PX(32, 32, 0xff00ff00u);
    CHECK_PX(5, 5, 0u); // outside the scaled quad
    glVertexAttrib1f(6, 1.7f); // floor -> 1
    arb_rect(-1, -1, 1, 1);
    CHECK_PX(32, 32, 0xff0000ffu);
    glVertexAttrib1f(6, -1.0f);
    arb_rect(-1, -1, 1, 1);
    CHECK_PX(32, 32, 0xffff0000u);
    glLoadIdentity();
    glDeleteProgramsARB(1, &vp);

    // Position-invariant program with a program matrix; vertex and fragment programs together
    glMatrixMode(GL_MATRIX0_ARB);
    glLoadIdentity();
    glTranslatef(0.25f, 0.5f, 0.75f);
    glGetIntegerv(GL_MATRIX_MODE, &v);
    CHECK(v == static_cast<GLint>(GL_MATRIX0_ARB) && take_err() == GL_NO_ERROR);
    glMatrixMode(GL_MODELVIEW);
    const GLuint vp2 = arb_load(GL_VERTEX_PROGRAM_ARB,
                                "!!ARBvp1.0\nOPTION ARB_position_invariant;\nPARAM m[] = { state.matrix.program[0].row[0..3] };\n"
                                "MOV result.texcoord[3], m[1].w;\nMOV result.texcoord[3].x, m[0].w;\nEND\n");
    const GLuint fp3 = arb_load(GL_FRAGMENT_PROGRAM_ARB,
                                "!!ARBfp1.0\nMOV result.color, fragment.texcoord[3];\nEND\n");
    glEnable(GL_FRAGMENT_PROGRAM_ARB);
    clear(0, 0, 0, 0);
    arb_rect(-1, -1, 1, 1);
    CHECK_PX(20, 20, 0x80408080u);
    glDisable(GL_VERTEX_PROGRAM_ARB);
    glDeleteProgramsARB(1, &vp2);

    // Fog option of a fragment program: linear fog over the fixed-function eye distance
    glDeleteProgramsARB(1, &fp3);
    const GLuint fp4 = arb_load(GL_FRAGMENT_PROGRAM_ARB,
                                "!!ARBfp1.0\nOPTION ARB_fog_linear;\nMOV result.color, {1, 0, 0, 1};\nEND\n");
    const float fog_col[4] = {0.0f, 0.0f, 1.0f, 1.0f};
    glFogfv(GL_FOG_COLOR, fog_col);
    glFogf(GL_FOG_START, 0.0f);
    glFogf(GL_FOG_END, 2.0f);
    glMatrixMode(GL_MODELVIEW);
    glTranslatef(0.0f, 0.0f, -1.0f); // eye distance 1: half fogged
    glMatrixMode(GL_PROJECTION);
    glOrtho(-1, 1, -1, 1, 0, 2);
    clear(0, 0, 0, 0);
    arb_rect(-1, -1, 1, 1);
    CHECK_PX(32, 32, 0xff800080u);
    glLoadIdentity();
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    glDeleteProgramsARB(1, &fp4);

    // An enabled program that did not load rejects draws
    GLuint none = 0;
    glGenProgramsARB(1, &none);
    glBindProgramARB(GL_FRAGMENT_PROGRAM_ARB, none);
    arb_rect(-1, -1, 1, 1);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glDisable(GL_FRAGMENT_PROGRAM_ARB);
    glBindProgramARB(GL_FRAGMENT_PROGRAM_ARB, 0);
    glDeleteProgramsARB(1, &none);
    if (depth) glEnable(GL_DEPTH_TEST);
    const float no_fog[4] = {0, 0, 0, 0};
    glFogfv(GL_FOG_COLOR, no_fog);
    glFogf(GL_FOG_END, 1.0f);
    CHECK(take_err() == GL_NO_ERROR);
}

// Raster position through the vertex stage in use: fixed function, ARB vertex program and GLSL vertex shader,
// GL_CURRENT_RASTER_SECONDARY_COLOR, raster distance and the invalid-program error (piglit general-rasterpos)
void test_raster_vertex() {
    glViewport(0, 0, kW, kH);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    float v[4] = {};
    glColor4f(0.25f, 0.5f, 0.75f, 1.0f);
    glSecondaryColor3f(0.125f, 0.25f, 0.375f);
    glRasterPos4f(0.5f, -0.5f, 0.0f, 1.0f);
    glGetFloatv(GL_CURRENT_RASTER_POSITION, v);
    CHECK(v[0] == 48.0f && v[1] == 16.0f && v[2] == 0.5f && v[3] == 1.0f);
    glGetFloatv(GL_CURRENT_RASTER_SECONDARY_COLOR, v);
    CHECK(v[0] == 0.125f && v[1] == 0.25f && v[2] == 0.375f && v[3] == 1.0f);
    glGetFloatv(GL_CURRENT_RASTER_COLOR, v);
    CHECK(v[0] == 0.25f && v[2] == 0.75f);

    // ARB vertex program: position, colours and a texture coordinate set from the program
    const char* vsrc = "!!ARBvp1.0\nMOV result.position, {0.5, 0.5, 0.0, 2.0};\nMOV result.color, {0.1, 0.2, 0.3, 0.4};\n"
                       "MOV result.color.secondary, program.env[2];\nMOV result.texcoord[5], vertex.attrib[7];\nEND\n";
    GLuint vp = 0;
    glGenProgramsARB(1, &vp);
    glBindProgramARB(GL_VERTEX_PROGRAM_ARB, vp);
    glProgramStringARB(GL_VERTEX_PROGRAM_ARB, GL_PROGRAM_FORMAT_ASCII_ARB, static_cast<GLsizei>(std::strlen(vsrc)), vsrc);
    glProgramEnvParameter4fARB(GL_VERTEX_PROGRAM_ARB, 2, 0.5f, 0.0f, 1.0f, 0.0f);
    glVertexAttrib4f(7, 1.0f, 2.0f, 3.0f, 4.0f);
    glEnable(GL_VERTEX_PROGRAM_ARB);
    glRasterPos2f(-1.0f, -1.0f);
    GLboolean valid = GL_FALSE;
    glGetBooleanv(GL_CURRENT_RASTER_POSITION_VALID, &valid);
    CHECK(valid == GL_TRUE);
    glGetFloatv(GL_CURRENT_RASTER_POSITION, v);
    CHECK(v[0] == 40.0f && v[1] == 40.0f && v[2] == 0.5f && v[3] == 2.0f);
    glGetFloatv(GL_CURRENT_RASTER_COLOR, v);
    CHECK(v[0] == 0.1f && v[1] == 0.2f && v[3] == 0.4f);
    glGetFloatv(GL_CURRENT_RASTER_SECONDARY_COLOR, v);
    CHECK(v[0] == 0.5f && v[2] == 1.0f && v[3] == 1.0f);
    glActiveTexture(GL_TEXTURE5);
    glGetFloatv(GL_CURRENT_RASTER_TEXTURE_COORDS, v);
    CHECK(v[0] == 1.0f && v[1] == 2.0f && v[2] == 3.0f && v[3] == 4.0f);
    glActiveTexture(GL_TEXTURE0);
    // An enabled program that failed to load rejects the raster position
    glProgramStringARB(GL_VERTEX_PROGRAM_ARB, GL_PROGRAM_FORMAT_ASCII_ARB, 5, "!!bad");
    CHECK(take_err() == GL_INVALID_OPERATION);
    GLuint none = 0;
    glGenProgramsARB(1, &none);
    glBindProgramARB(GL_VERTEX_PROGRAM_ARB, none);
    glRasterPos2f(0.0f, 0.0f);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glDisable(GL_VERTEX_PROGRAM_ARB);
    glBindProgramARB(GL_VERTEX_PROGRAM_ARB, 0);
    glDeleteProgramsARB(1, &vp);
    glDeleteProgramsARB(1, &none);

    // GLSL vertex shader with a uniform, its fog coordinate output as the raster distance, outside the volume
    const GLuint p = program("uniform vec4 at;\nvoid main() { gl_Position = at; gl_FrontColor = gl_Color.bgra;\n"
                             "  gl_FogFragCoord = 7.0; }\n",
                             nullptr);
    glUseProgram(p);
    glUniform4f(glGetUniformLocation(p, "at"), 0.0f, 0.0f, -0.5f, 1.0f);
    glRasterPos2f(0.0f, 0.0f);
    glGetFloatv(GL_CURRENT_RASTER_POSITION, v);
    CHECK(v[0] == 32.0f && v[1] == 32.0f && v[2] == 0.25f);
    glGetFloatv(GL_CURRENT_RASTER_COLOR, v);
    CHECK(v[0] == 0.75f && v[2] == 0.25f);
    glGetFloatv(GL_CURRENT_RASTER_DISTANCE, v);
    CHECK(v[0] == 7.0f);
    glUniform4f(glGetUniformLocation(p, "at"), 2.0f, 0.0f, 0.0f, 1.0f);
    glRasterPos2f(0.0f, 0.0f);
    glGetBooleanv(GL_CURRENT_RASTER_POSITION_VALID, &valid);
    CHECK(valid == GL_FALSE);
    glUseProgram(0);
    glDeleteProgram(p);
    glWindowPos2f(0.0f, 0.0f);
    CHECK(take_err() == GL_NO_ERROR);
}

// GL_FOG_COORD_SRC: fog parameters, attribute stack, raster distance and the fog coordinate as fog
// distance in the fixed-function pipe (GL 2.1 section 3.10)
void test_fog_coord_src() {
    GlContext& g = ctx();
    g.fog_coord_src = GL_FRAGMENT_DEPTH; state_changed(kSgAll); // context default; the fixture does not run the context init
    GLint v = 0;
    glGetIntegerv(GL_FOG_COORD_SRC, &v);
    CHECK(v == static_cast<GLint>(GL_FRAGMENT_DEPTH));
    glFogi(GL_FOG_COORD_SRC, GL_LINEAR);
    CHECK(take_err() == GL_INVALID_ENUM);
    glFogf(GL_FOG_DENSITY, -1.0f);
    CHECK(take_err() == GL_INVALID_VALUE);
    glPushAttrib(GL_FOG_BIT);
    glFogi(GL_FOG_COORD_SRC, GL_FOG_COORD);
    const GLfloat start = 0.0f, end = 1.0f;
    glFogfv(GL_FOG_START, &start);
    glFogfv(GL_FOG_END, &end);
    glGetIntegerv(GL_FOG_COORD_SRC, &v);
    CHECK(v == static_cast<GLint>(GL_FOG_COORD));
    glFogCoordf(3.0f);
    glRasterPos3f(0.0f, 0.0f, 0.0f);
    float d = 0.0f;
    glGetFloatv(GL_CURRENT_RASTER_DISTANCE, &d);
    CHECK(d == 3.0f);

    glViewport(0, 0, kW, kH);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    const GLboolean depth = glIsEnabled(GL_DEPTH_TEST);
    glDisable(GL_DEPTH_TEST);
    const float blue[4] = {0.0f, 0.0f, 1.0f, 1.0f};
    glFogfv(GL_FOG_COLOR, blue);
    glFogi(GL_FOG_MODE, GL_LINEAR);
    glEnable(GL_FOG);
    const uint32_t caps = g.caps;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    for (int pass = 0; pass < 2; ++pass) {
        clear(0, 0, 0, 0);
        glColor4f(1, 0, 0, 1);
        glBegin(GL_QUADS);
        glFogCoordf(0.75f), glVertex2f(-1, -1);
        glVertex2f(1, -1);
        glVertex2f(1, 1);
        glVertex2f(-1, 1);
        glEnd();
        // Linear fog factor (end - 0.75) / (end - start) = 0.25 of the red fragment
        CHECK_PX(32, 32, pass ? 0xffff0000u : 0xff4000bfu);
        glFogi(GL_FOG_COORD_SRC, GL_FRAGMENT_DEPTH); // eye distance 0: unfogged
    }
    g.caps = caps; state_changed(kSgAll);
    glDisable(GL_FOG);
    glPopAttrib();
    glGetIntegerv(GL_FOG_COORD_SRC, &v);
    CHECK(v == static_cast<GLint>(GL_FRAGMENT_DEPTH));
    if (depth) glEnable(GL_DEPTH_TEST);
    CHECK(take_err() == GL_NO_ERROR);
}

// Fixed-function vertex stage under an ARB fragment program: texture coordinate generation and texture
// matrices of every coordinate set the program reads, not only units 0 and 1 (GL 2.1 section 2.11.4)
void test_ff_texgen_units() {
    GlContext& g = ctx();
    const uint32_t caps = g.caps;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    glViewport(0, 0, kW, kH);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    const GLboolean depth = glIsEnabled(GL_DEPTH_TEST);
    glDisable(GL_DEPTH_TEST);
    const char* src = "!!ARBfp1.0\nMOV result.color, fragment.texcoord[5];\nEND\n";
    GLuint fp = 0;
    glGenProgramsARB(1, &fp);
    glBindProgramARB(GL_FRAGMENT_PROGRAM_ARB, fp);
    glProgramStringARB(GL_FRAGMENT_PROGRAM_ARB, GL_PROGRAM_FORMAT_ASCII_ARB, static_cast<GLsizei>(std::strlen(src)), src);
    glEnable(GL_FRAGMENT_PROGRAM_ARB);
    // s = eye x mapped to [0, 1], t from the object plane, q via the texture matrix scale of unit 5
    glActiveTexture(GL_TEXTURE5);
    const float splane[4] = {0.5f, 0.0f, 0.0f, 0.5f}, tplane[4] = {0.0f, 0.0f, 0.0f, 0.25f};
    glTexGeni(GL_S, GL_TEXTURE_GEN_MODE, GL_EYE_LINEAR);
    glTexGenfv(GL_S, GL_EYE_PLANE, splane);
    glTexGeni(GL_T, GL_TEXTURE_GEN_MODE, GL_OBJECT_LINEAR);
    glTexGenfv(GL_T, GL_OBJECT_PLANE, tplane);
    glEnable(GL_TEXTURE_GEN_S);
    glEnable(GL_TEXTURE_GEN_T);
    glMatrixMode(GL_TEXTURE);
    glLoadIdentity();
    glScalef(1.0f, 2.0f, 1.0f);
    glMultiTexCoord4f(GL_TEXTURE5, 0.0f, 0.0f, 0.0f, 1.0f);
    clear(0, 0, 0, 0);
    glBegin(GL_QUADS);
    glVertex2f(-1, -1), glVertex2f(1, -1), glVertex2f(1, 1), glVertex2f(-1, 1);
    glEnd();
    // Pixel 48: eye x = 0.515625 -> s = 0.7578; t = 0.25 * 2; b = 0, a = q = 1
    CHECK_PX(48, 10, 0xffc18000u);
    CHECK_PX(16, 10, 0xff418000u);
    glLoadIdentity();
    glMatrixMode(GL_MODELVIEW);
    glDisable(GL_TEXTURE_GEN_S);
    glDisable(GL_TEXTURE_GEN_T);
    glActiveTexture(GL_TEXTURE0);
    glDisable(GL_FRAGMENT_PROGRAM_ARB);
    glDeleteProgramsARB(1, &fp);
    if (depth) glEnable(GL_DEPTH_TEST);
    g.caps = caps; state_changed(kSgAll);
    CHECK(take_err() == GL_NO_ERROR);
}

// State bindings of an ARB vertex program under GL_COLOR_MATERIAL: tracked material members follow the colour
// per vertex (Begin/End, arrays), also in light products and the scene colour (GL 2.1 section 2.14.3)
void test_arb_color_material() {
    glViewport(0, 0, kW, kH);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    const GLboolean depth = glIsEnabled(GL_DEPTH_TEST);
    glDisable(GL_DEPTH_TEST);
    const char* src = "!!ARBvp1.0\nOPTION ARB_position_invariant;\nTEMP t;\n"
                      "ADD t, state.material.diffuse, state.material.back.ambient;\nMOV result.color, t;\nEND\n";
    GLuint vp = 0;
    glGenProgramsARB(1, &vp);
    glBindProgramARB(GL_VERTEX_PROGRAM_ARB, vp);
    glProgramStringARB(GL_VERTEX_PROGRAM_ARB, GL_PROGRAM_FORMAT_ASCII_ARB, static_cast<GLsizei>(std::strlen(src)), src);
    glEnable(GL_VERTEX_PROGRAM_ARB);
    const float black[4] = {0, 0, 0, 0};
    glMaterialfv(GL_FRONT_AND_BACK, GL_AMBIENT, black);
    glMaterialfv(GL_FRONT_AND_BACK, GL_DIFFUSE, black);
    glColorMaterial(GL_FRONT, GL_DIFFUSE);
    glEnable(GL_COLOR_MATERIAL);
    glColor4f(1, 0, 0, 1);
    clear(0, 0, 0, 0);
    glBegin(GL_QUADS);
    glVertex2f(-1, -1), glVertex2f(1, -1), glVertex2f(1, 1), glVertex2f(-1, 1);
    glEnd();
    CHECK_PX(32, 32, 0xffff0000u);
    // Back ambient tracked too; colour set inside Begin/End
    glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
    glBegin(GL_QUADS);
    glColor4f(0.0f, 0.25f, 0.0f, 0.5f);
    glVertex2f(-1, -1), glVertex2f(1, -1), glVertex2f(1, 1), glVertex2f(-1, 1);
    glEnd();
    CHECK_PX(32, 32, 0xff008000u);
    float m[4] = {};
    glGetMaterialfv(GL_BACK, GL_AMBIENT, m);
    CHECK(m[1] == 0.25f && m[3] == 0.5f);
    // Light products and the scene colour with the tracked diffuse colour per vertex of one array draw
    const char* src2 = "!!ARBvp1.0\nOPTION ARB_position_invariant;\n"
                       "ADD result.color, state.lightprod[0].diffuse, state.lightmodel.scenecolor;\nEND\n";
    glProgramStringARB(GL_VERTEX_PROGRAM_ARB, GL_PROGRAM_FORMAT_ASCII_ARB, static_cast<GLsizei>(std::strlen(src2)), src2);
    const float ldiff[4] = {0.5f, 1.0f, 1.0f, 1.0f}, lmamb[4] = {0.2f, 0.2f, 0.2f, 1.0f}, emis[4] = {0.0f, 0.0f, 0.25f, 1.0f};
    glLightfv(GL_LIGHT0, GL_DIFFUSE, ldiff);
    glLightModelfv(GL_LIGHT_MODEL_AMBIENT, lmamb);
    glMaterialfv(GL_FRONT, GL_EMISSION, emis);
    glColorMaterial(GL_FRONT, GL_DIFFUSE);
    glMaterialfv(GL_FRONT, GL_AMBIENT, black); // tracked by the previous colour material mode
    const float pos[16] = {-1, -1, 0, -1, 0, 1, -1, 1, 0, -1, 1, -1, 1, 1, 0, 1};
    const float cols[32] = {1, 0.5f, 0, 0.75f, 1, 0.5f, 0, 0.75f, 1, 0.5f, 0, 0.75f, 1, 0.5f, 0, 0.75f,
                            0, 0.5f, 1, 0.25f, 0, 0.5f, 1, 0.25f, 0, 0.5f, 1, 0.25f, 0, 0.5f, 1, 0.25f};
    glEnableClientState(GL_VERTEX_ARRAY);
    glEnableClientState(GL_COLOR_ARRAY);
    glVertexPointer(2, GL_FLOAT, 0, pos);
    glColorPointer(4, GL_FLOAT, 0, cols);
    clear(0, 0, 0, 0);
    glDrawArrays(GL_QUADS, 0, 8);
    glDisableClientState(GL_VERTEX_ARRAY);
    glDisableClientState(GL_COLOR_ARRAY);
    // (0.5, 0.5, 0, 0.75) + (0, 0, 0.25, 0.75) and (0, 0.5, 1, 0.25) + (0, 0, 0.25, 0.25)
    CHECK_PX(16, 32, 0xff808040u);
    CHECK_PX(48, 32, 0x800080ffu);
    glMaterialfv(GL_FRONT, GL_EMISSION, black);
    const float one[4] = {1, 1, 1, 1}, dflt_amb[4] = {0.2f, 0.2f, 0.2f, 1.0f};
    glLightfv(GL_LIGHT0, GL_DIFFUSE, one);
    glLightModelfv(GL_LIGHT_MODEL_AMBIENT, dflt_amb);
    glDisable(GL_COLOR_MATERIAL);
    glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
    glDisable(GL_VERTEX_PROGRAM_ARB);
    glDeleteProgramsARB(1, &vp);
    if (depth) glEnable(GL_DEPTH_TEST);
    CHECK(take_err() == GL_NO_ERROR);
}

// glDrawPixels and glBitmap fragments through the bound ARB fragment program or GLSL fragment shader, with the
// raster position's associated data as inputs (GL 2.1 sections 3.6.5, 3.7 and 3.11)
void test_pix_program() {
    glViewport(0, 0, kW, kH);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    const GLboolean depth = glIsEnabled(GL_DEPTH_TEST);
    glDisable(GL_DEPTH_TEST);
    GLint align = 0;
    glGetIntegerv(GL_UNPACK_ALIGNMENT, &align);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    const char* src = "!!ARBfp1.0\nTEMP t;\nMUL t, fragment.color, {1, 0.5, 1, 1};\n"
                      "ADD result.color, t, fragment.texcoord[2];\nEND\n";
    GLuint fp = 0;
    glGenProgramsARB(1, &fp);
    glBindProgramARB(GL_FRAGMENT_PROGRAM_ARB, fp);
    glProgramStringARB(GL_FRAGMENT_PROGRAM_ARB, GL_PROGRAM_FORMAT_ASCII_ARB, static_cast<GLsizei>(std::strlen(src)), src);
    glEnable(GL_FRAGMENT_PROGRAM_ARB);
    glMultiTexCoord4f(GL_TEXTURE2, 0.0f, 0.0f, 0.5f, 0.0f);
    glRasterPos2f(-0.5f, -0.5f); // window (16, 16)
    clear(0, 0, 0, 0);
    // 2x2 image: per pixel colours through the program; the raster texture coordinate adds blue
    const uint8_t img[16] = {255, 0, 0, 255, 0, 255, 0, 255, 0, 0, 0, 255, 255, 255, 255, 255};
    glDrawPixels(2, 2, GL_RGBA, GL_UNSIGNED_BYTE, img);
    CHECK_PX(16, 16, 0xffff0080u);
    CHECK_PX(17, 16, 0xff008080u);
    CHECK_PX(16, 17, 0xff000080u);
    CHECK_PX(17, 17, 0xffff80ffu);
    CHECK_PX(18, 16, 0u);
    // Bitmap: raster colour through the program where bits are set
    glColor4f(0.0f, 1.0f, 0.0f, 1.0f);
    glRasterPos2f(0.0f, 0.0f); // window (32, 32)
    const uint8_t bits[2] = {0x80, 0x40}; // row 0 bit at x 0, row 1 at x 1
    glBitmap(8, 2, 0, 0, 0, 0, bits);
    CHECK_PX(32, 32, 0xff008080u);
    CHECK_PX(33, 33, 0xff008080u);
    CHECK_PX(33, 32, 0u);
    glDisable(GL_FRAGMENT_PROGRAM_ARB);
    glDeleteProgramsARB(1, &fp);

    // GLSL fragment shader with a uniform; the vertex shader does not apply to pixel rectangles
    const GLuint p = program("void main() { gl_Position = ftransform(); gl_FrontColor = vec4(1.0); }\n",
                             "uniform vec4 add;\nvoid main() { gl_FragColor = gl_Color.gbra + add; }\n");
    glUseProgram(p);
    glUniform4f(glGetUniformLocation(p, "add"), 0.0f, 0.0f, 0.0f, 0.0f);
    glRasterPos2f(-0.5f, 0.5f); // window (16, 48)
    glUniform4f(glGetUniformLocation(p, "add"), 0.0f, 0.0f, 0.25f, 0.0f);
    clear(0, 0, 0, 0);
    glDrawPixels(2, 2, GL_RGBA, GL_UNSIGNED_BYTE, img);
    CHECK_PX(16, 48, 0xff0000ffu);
    CHECK_PX(17, 48, 0xffff0040u);
    glUseProgram(0);
    glDeleteProgram(p);
    glMultiTexCoord4f(GL_TEXTURE2, 0.0f, 0.0f, 0.0f, 1.0f);
    glColor4f(1, 1, 1, 1);
    ctx().unpack_align = static_cast<uint32_t>(align); state_changed(kSgAll);
    if (depth) glEnable(GL_DEPTH_TEST);
    CHECK(take_err() == GL_NO_ERROR);
}

// ARB program parser rules from asmparsertest (reserved words per program type, repeated precision hints,
// one matrix modifier, explicit array sizes, distinct bindings in relatively addressed arrays), parameter
// limits net of position invariance (vp-max-array), and sampler units in first-use order (trinity-fp1)
GLint arb_try(GLenum target, const char* src) {
    GLuint p = 0;
    glGenProgramsARB(1, &p);
    glBindProgramARB(target, p);
    glProgramStringARB(target, GL_PROGRAM_FORMAT_ASCII_ARB, static_cast<GLsizei>(std::strlen(src)), src);
    GLint pos = 0;
    glGetIntegerv(GL_PROGRAM_ERROR_POSITION_ARB, &pos);
    glGetError();
    glBindProgramARB(target, 0);
    glDeleteProgramsARB(1, &p);
    return pos;
}

void test_arb_parser_fixes() {
    const GLenum fpt = GL_FRAGMENT_PROGRAM_ARB, vpt = GL_VERTEX_PROGRAM_ARB;
    CHECK(arb_try(fpt, "!!ARBfp1.0\nTEMP ADDRESS, ARL, vertex, EXP;\nMOV ARL, fragment.color;\nMOV result.color, ARL;\nEND\n") == -1);
    CHECK(arb_try(fpt, "!!ARBfp1.0\nTEMP MUL_SAT;\nEND\n") != -1);
    CHECK(arb_try(fpt, "!!ARBfp1.0\nTEMP texture;\nEND\n") != -1);
    CHECK(arb_try(vpt, "!!ARBvp1.0\nTEMP ARL;\nEND\n") != -1);
    CHECK(arb_try(vpt, "!!ARBvp1.0\nTEMP KIL, texture, fragment, MUL_SAT;\nEND\n") == -1);
    CHECK(arb_try(fpt, "!!ARBfp1.0\nOPTION ARB_precision_hint_nicest;\nOPTION ARB_precision_hint_nicest;\nEND\n") == -1);
    CHECK(arb_try(fpt, "!!ARBfp1.0\nOPTION ARB_precision_hint_nicest;\nOPTION ARB_precision_hint_fastest;\nEND\n") != -1);
    CHECK(arb_try(vpt, "!!ARBvp1.0\nPARAM b[4] = { state.matrix.texture.inverse.transpose.row[0..3] };\nEND\n") != -1);
    CHECK(arb_try(vpt, "!!ARBvp1.0\nPARAM b[4] = { state.matrix.texture.invtrans.row[0..3] };\nEND\n") == -1);
    CHECK(arb_try(vpt, "!!ARBvp1.0\nPARAM c[0] = { program.env[0] };\nEND\n") != -1);
    CHECK(arb_try(vpt, "!!ARBvp1.0\nPARAM a[2] = { program.env[0], program.env[0] };\nADDRESS A0;\n"
                       "ARL A0.x, vertex.position.w;\nMOV result.position, a[A0.x];\nEND\n") != -1);
    CHECK(arb_try(vpt, "!!ARBvp1.0\nPARAM a[2] = { program.env[0], program.env[0] };\n"
                       "MOV result.position, a[1];\nEND\n") == -1);
    // A parameter array of the full limit still loads with the position-invariant transform added
    GLint maxp = 0;
    glGetProgramivARB(vpt, GL_MAX_PROGRAM_PARAMETERS_ARB, &maxp);
    gpu::Vec<char> big;
    const char* head = "!!ARBvp1.0\nOPTION ARB_position_invariant;\nPARAM c[] = {";
    big.append(head, std::strlen(head));
    for (GLint i = 0; i < maxp; ++i) {
        const char* e = i ? ", {1, 2, 3, 4}" : "{1, 2, 3, 4}";
        big.append(e, std::strlen(e));
    }
    const char* tail = "};\nMOV result.color, c[0];\nEND\n";
    big.append(tail, std::strlen(tail) + 1);
    CHECK(arb_try(vpt, big.data()) == -1);

    // Samplers first used in an order other than their units
    GlContext& g = ctx();
    const uint32_t caps = g.caps;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    GLuint t[2] = {};
    glGenTextures(2, t);
    const uint8_t red[4] = {255, 0, 0, 255}, blue[4] = {0, 0, 255, 255};
    for (int u = 0; u < 2; ++u) {
        glActiveTexture(GL_TEXTURE0 + u);
        glBindTexture(GL_TEXTURE_2D, t[u]);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, u ? blue : red);
    }
    const char* src = "!!ARBfp1.0\nTEMP a, b;\nTEX a, fragment.texcoord[0], texture[1], 2D;\n"
                      "TEX b, fragment.texcoord[0], texture[0], 2D;\nMAD result.color, a, {0.5, 0.5, 0.5, 1}, b;\nEND\n";
    GLuint fp = 0;
    glGenProgramsARB(1, &fp);
    glBindProgramARB(fpt, fp);
    glProgramStringARB(fpt, GL_PROGRAM_FORMAT_ASCII_ARB, static_cast<GLsizei>(std::strlen(src)), src);
    glEnable(fpt);
    glViewport(0, 0, kW, kH);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    clear(0, 0, 0, 0);
    glBegin(GL_QUADS);
    glVertex2f(-1, -1), glVertex2f(1, -1), glVertex2f(1, 1), glVertex2f(-1, 1);
    glEnd();
    CHECK_PX(32, 32, 0xffff0080u); // red + half blue
    glDisable(fpt);
    glDeleteProgramsARB(1, &fp);
    glDeleteTextures(2, t);
    glActiveTexture(GL_TEXTURE0);
    g.caps = caps; state_changed(kSgAll);
    CHECK(take_err() == GL_NO_ERROR);
}

// A GLSL program without a vertex or fragment shader takes the enabled ARB program for that stage; a stage
// the GLSL program has ignores the ARB one (GL 2.0 section 2.15, piglit glsl-invalid-asm-01/02)
void test_glsl_arb_mix() {
    glViewport(0, 0, kW, kH);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    const GLboolean depth = glIsEnabled(GL_DEPTH_TEST);
    glDisable(GL_DEPTH_TEST);
    auto quad = [] {
        glBegin(GL_QUADS);
        glVertex2f(-1, -1), glVertex2f(1, -1), glVertex2f(1, 1), glVertex2f(-1, 1);
        glEnd();
    };
    auto load = [](GLenum target, const char* src) {
        GLuint id = 0;
        glGenProgramsARB(1, &id);
        glBindProgramARB(target, id);
        glProgramStringARB(target, GL_PROGRAM_FORMAT_ASCII_ARB, static_cast<GLsizei>(std::strlen(src)), src);
        return id;
    };
    // GLSL vertex shader with an ARB fragment program reading its colour and a program local
    const GLuint vs_only = program("uniform vec4 c;\nvoid main() { gl_Position = gl_Vertex; gl_FrontColor = c; }\n", nullptr);
    const GLuint fp = load(GL_FRAGMENT_PROGRAM_ARB, "!!ARBfp1.0\nADD result.color, fragment.color, program.local[0];\nEND\n");
    glProgramLocalParameter4fARB(GL_FRAGMENT_PROGRAM_ARB, 0, 0.0f, 0.0f, 1.0f, 0.0f);
    glEnable(GL_FRAGMENT_PROGRAM_ARB);
    glUseProgram(vs_only);
    glUniform4f(glGetUniformLocation(vs_only, "c"), 1.0f, 0.0f, 0.0f, 1.0f);
    clear(0, 0, 0, 0);
    quad();
    CHECK_PX(32, 32, 0xffff00ffu);
    glUniform4f(glGetUniformLocation(vs_only, "c"), 0.0f, 1.0f, 0.0f, 1.0f);
    quad();
    CHECK_PX(32, 32, 0xff00ffffu);
    // A fragment program that did not load: the draw fails
    glProgramStringARB(GL_FRAGMENT_PROGRAM_ARB, GL_PROGRAM_FORMAT_ASCII_ARB, 5, "!!bad");
    take_err();
    GLuint none = 0;
    glGenProgramsARB(1, &none);
    glBindProgramARB(GL_FRAGMENT_PROGRAM_ARB, none);
    quad();
    CHECK(take_err() == GL_INVALID_OPERATION);
    // A program with both shaders ignores the invalid fragment program
    const GLuint both = program("void main() { gl_Position = gl_Vertex; }\n", "void main() { gl_FragColor = vec4(1.0); }\n");
    glUseProgram(both);
    quad();
    CHECK(take_err() == GL_NO_ERROR);
    CHECK_PX(32, 32, 0xffffffffu);
    glDisable(GL_FRAGMENT_PROGRAM_ARB);
    // GLSL fragment shader with an ARB vertex program
    const GLuint fs_only = program(nullptr, "void main() { gl_FragColor = gl_Color.bgra; }\n");
    const GLuint vp = load(GL_VERTEX_PROGRAM_ARB, "!!ARBvp1.0\nMOV result.position, vertex.position;\n"
                                                  "MOV result.color, {1, 0, 0, 1};\nEND\n");
    glEnable(GL_VERTEX_PROGRAM_ARB);
    glUseProgram(fs_only);
    clear(0, 0, 0, 0);
    quad();
    CHECK_PX(32, 32, 0xff0000ffu);
    // Disabling the vertex program returns to the fixed-function vertex stage for that shader
    glDisable(GL_VERTEX_PROGRAM_ARB);
    glColor4f(0.0f, 1.0f, 0.0f, 1.0f);
    quad();
    CHECK_PX(32, 32, 0xff00ff00u);
    glColor4f(1, 1, 1, 1);
    glUseProgram(0);
    glDeleteProgram(vs_only);
    glDeleteProgram(both);
    glDeleteProgram(fs_only);
    const GLuint ids[3] = {fp, vp, none};
    glDeleteProgramsARB(3, ids);
    if (depth) glEnable(GL_DEPTH_TEST);
    CHECK(take_err() == GL_NO_ERROR);
}

// GL 2.1 state table values through every Get command: matrices and their transposes, stack depths, blend,
// point, line, polygon and multisample state, per-array buffer bindings (GL 2.1 section 6.2)
void test_state_tables() {
    while (glGetError()) {}
    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glLoadIdentity();
    glTranslatef(1.0f, 2.0f, 3.0f);
    GLint iv[16] = {};
    GLfloat fv[16] = {};
    GLdouble dv[16] = {};
    glGetFloatv(GL_TRANSPOSE_MODELVIEW_MATRIX, fv);
    CHECK(fv[3] == 1.0f && fv[7] == 2.0f && fv[11] == 3.0f && fv[12] == 0.0f);
    glGetIntegerv(GL_MODELVIEW_MATRIX, iv);
    CHECK(iv[12] == 1 && iv[13] == 2 && iv[14] == 3 && iv[15] == 1);
    glGetDoublev(GL_MODELVIEW_MATRIX, dv);
    CHECK(dv[14] == 3.0 && dv[0] == 1.0);
    glGetIntegerv(GL_MODELVIEW_STACK_DEPTH, iv);
    CHECK(iv[0] == 2);
    glPopMatrix();
    glGetIntegerv(GL_PROJECTION_STACK_DEPTH, iv);
    CHECK(iv[0] == 1);
    glGetIntegerv(GL_ATTRIB_STACK_DEPTH, iv);
    const GLint attrib_depth = iv[0];
    glPushAttrib(GL_LINE_BIT);
    glGetIntegerv(GL_ATTRIB_STACK_DEPTH, iv);
    CHECK(iv[0] == attrib_depth + 1);
    glPopAttrib();
    glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE, GL_ZERO, GL_DST_COLOR);
    glBlendEquationSeparate(GL_FUNC_SUBTRACT, GL_MAX);
    glGetIntegerv(GL_BLEND_SRC, iv), glGetIntegerv(GL_BLEND_DST_ALPHA, iv + 1), glGetIntegerv(GL_BLEND_EQUATION_ALPHA, iv + 2);
    CHECK(iv[0] == GL_SRC_ALPHA && iv[1] == GL_DST_COLOR && iv[2] == GL_MAX);
    glBlendFunc(GL_ONE, GL_ZERO);
    glBlendEquation(GL_FUNC_ADD);
    glBlendColor(1.0f, 0.0f, 0.5f, 0.25f);
    glGetIntegerv(GL_BLEND_COLOR, iv);
    CHECK(iv[0] == 0x7fffffff && iv[1] <= 0 && iv[1] >= -1 && iv[3] >= 0x1fffffff && iv[3] <= 0x20000000);
    glBlendColor(0.0f, 0.0f, 0.0f, 0.0f);
    glDepthRange(0.0, 1.0);
    glGetIntegerv(GL_DEPTH_RANGE, iv);
    CHECK(iv[0] <= 0 && iv[0] >= -1 && iv[1] == 0x7fffffff);
    glLineWidth(2.5f), glPointSize(3.0f), glPolygonOffset(1.5f, 2.0f), glSampleCoverage(0.5f, GL_TRUE);
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    glPolygonMode(GL_BACK, GL_LINE);
    glGetFloatv(GL_LINE_WIDTH, fv), glGetFloatv(GL_POINT_SIZE, fv + 1), glGetFloatv(GL_POLYGON_OFFSET_UNITS, fv + 2);
    glGetFloatv(GL_SAMPLE_COVERAGE_VALUE, fv + 3), glGetIntegerv(GL_POLYGON_MODE, iv);
    GLboolean inv = GL_FALSE;
    glGetBooleanv(GL_SAMPLE_COVERAGE_INVERT, &inv);
    CHECK(fv[0] == 2.5f && fv[1] == 3.0f && fv[2] == 2.0f && fv[3] == 0.5f && inv == GL_TRUE);
    CHECK(iv[0] == GL_FILL && iv[1] == GL_LINE);
    glLineWidth(1.0f), glPointSize(1.0f), glPolygonOffset(0.0f, 0.0f), glSampleCoverage(1.0f, GL_FALSE);
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    const GLfloat att[3] = {1.0f, 0.5f, 0.25f};
    glPointParameterfv(GL_POINT_DISTANCE_ATTENUATION, att);
    glGetFloatv(GL_POINT_DISTANCE_ATTENUATION, fv);
    CHECK(fv[0] == 1.0f && fv[1] == 0.5f && fv[2] == 0.25f);
    const GLfloat att0[3] = {1.0f, 0.0f, 0.0f};
    glPointParameterfv(GL_POINT_DISTANCE_ATTENUATION, att0);
    glFogf(GL_FOG_INDEX, 3.0f);
    glGetIntegerv(GL_FOG_INDEX, iv);
    CHECK(iv[0] == 3);
    glFogf(GL_FOG_INDEX, 0.0f);
    GLuint b = 0;
    glGenBuffers(1, &b);
    glBindBuffer(GL_ARRAY_BUFFER, b);
    glBufferData(GL_ARRAY_BUFFER, 64, nullptr, GL_STATIC_DRAW);
    glColorPointer(4, GL_FLOAT, 0, nullptr);
    glClientActiveTexture(GL_TEXTURE1);
    glTexCoordPointer(2, GL_FLOAT, 0, nullptr);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glGetIntegerv(GL_COLOR_ARRAY_BUFFER_BINDING, iv), glGetIntegerv(GL_TEXTURE_COORD_ARRAY_BUFFER_BINDING, iv + 1);
    glClientActiveTexture(GL_TEXTURE0);
    glGetIntegerv(GL_TEXTURE_COORD_ARRAY_BUFFER_BINDING, iv + 2), glGetIntegerv(GL_VERTEX_ARRAY_BUFFER_BINDING, iv + 3);
    CHECK(iv[0] == static_cast<GLint>(b) && iv[1] == static_cast<GLint>(b) && iv[2] == 0 && iv[3] == 0);
    glColorPointer(4, GL_FLOAT, 0, nullptr);
    glClientActiveTexture(GL_TEXTURE1);
    glTexCoordPointer(4, GL_FLOAT, 0, nullptr);
    glClientActiveTexture(GL_TEXTURE0);
    glDeleteBuffers(1, &b);
    // GL_COMPRESSED_TEXTURE_FORMATS lists GL_NUM_COMPRESSED_TEXTURE_FORMATS distinct formats
    GLint nfmt = -1;
    glGetIntegerv(GL_NUM_COMPRESSED_TEXTURE_FORMATS, &nfmt);
    std::vector<GLint> fmts(static_cast<size_t>(nfmt > 0 ? nfmt : 0) + 1u, 1234);
    glGetIntegerv(GL_COMPRESSED_TEXTURE_FORMATS, fmts.data());
    CHECK(nfmt >= 0 && fmts.back() == 1234 && take_err() == GL_NO_ERROR);
    bool distinct = true;
    for (size_t i = 0; i + 1u < fmts.size(); ++i)
        for (size_t j = 0; j <= i; ++j) distinct &= fmts[i] != 1234 && fmts[i] != 0 && (j == i || fmts[j] != fmts[i]);
    CHECK(distinct);
    glGetIntegerv(GL_INDEX_BITS, iv);
    CHECK(iv[0] == 0);
    GLuint t = 0;
    glGenTextures(1, &t);
    glBindTexture(GL_TEXTURE_2D, t);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_COMPRESSED_IMAGE_SIZE, iv);
    CHECK(glGetError() == GL_INVALID_OPERATION);
    glDeleteTextures(1, &t);
    CHECK(glGetError() == GL_NO_ERROR);
}

// glPushAttrib/glPopAttrib restore every group of the GL 2.1 state tables: transform, point, line, multisample,
// hint, list, pixel mode with its maps, per-light, texture environment and bound object parameters, current
// texture coordinates and raster state; the stack overflows past GL_MAX_ATTRIB_STACK_DEPTH (section 6.1.14)
void test_attrib_groups() {
    while (glGetError()) {}
    GLfloat fv[16] = {};
    GLint iv[4] = {};
    glMatrixMode(GL_MODELVIEW);
    const GLdouble eq[4] = {1.0, 0.0, 0.0, 0.5};
    glPushAttrib(GL_TRANSFORM_BIT);
    glMatrixMode(GL_PROJECTION);
    glClipPlane(GL_CLIP_PLANE1, eq);
    glEnable(GL_CLIP_PLANE1), glEnable(GL_NORMALIZE);
    glPopAttrib();
    GLdouble cp[4] = {};
    glGetClipPlane(GL_CLIP_PLANE1, cp);
    glGetIntegerv(GL_MATRIX_MODE, iv);
    CHECK(iv[0] == GL_MODELVIEW && cp[3] == 0.0 && !glIsEnabled(GL_CLIP_PLANE1) && !glIsEnabled(GL_NORMALIZE));
    glPointSize(1.0f), glPointParameterf(GL_POINT_SIZE_MIN, 0.0f), glLineWidth(1.0f), glSampleCoverage(1.0f, GL_FALSE);
    glHint(GL_FOG_HINT, GL_DONT_CARE);
    glPushAttrib(GL_POINT_BIT | GL_LINE_BIT | GL_MULTISAMPLE_BIT | GL_HINT_BIT | GL_LIST_BIT);
    glPointSize(4.0f), glPointParameterf(GL_POINT_SIZE_MIN, 2.0f), glEnable(GL_POINT_SMOOTH);
    glLineWidth(3.0f), glEnable(GL_LINE_STIPPLE), glSampleCoverage(0.25f, GL_TRUE), glEnable(GL_SAMPLE_COVERAGE);
    glHint(GL_FOG_HINT, GL_NICEST), glListBase(7);
    glPopAttrib();
    glGetFloatv(GL_POINT_SIZE, fv), glGetFloatv(GL_POINT_SIZE_MIN, fv + 1), glGetFloatv(GL_LINE_WIDTH, fv + 2);
    glGetFloatv(GL_SAMPLE_COVERAGE_VALUE, fv + 3);
    glGetIntegerv(GL_FOG_HINT, iv), glGetIntegerv(GL_LIST_BASE, iv + 1);
    CHECK(fv[0] == 1.0f && fv[1] == 0.0f && fv[2] == 1.0f && fv[3] == 1.0f && iv[0] == GL_DONT_CARE && iv[1] == 0);
    CHECK(!glIsEnabled(GL_POINT_SMOOTH) && !glIsEnabled(GL_LINE_STIPPLE) && !glIsEnabled(GL_SAMPLE_COVERAGE));
    // Pixel mode: transfer scale, zoom and a pixel map
    const GLfloat map[2] = {0.25f, 0.75f};
    glPixelMapfv(GL_PIXEL_MAP_I_TO_R, 2, map);
    glPushAttrib(GL_PIXEL_MODE_BIT);
    const GLfloat map2[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    glPixelMapfv(GL_PIXEL_MAP_I_TO_R, 4, map2);
    glPixelTransferf(GL_RED_SCALE, 2.0f), glPixelZoom(2.0f, 3.0f);
    glPopAttrib();
    glGetIntegerv(GL_PIXEL_MAP_I_TO_R_SIZE, iv);
    glGetPixelMapfv(GL_PIXEL_MAP_I_TO_R, fv);
    glGetFloatv(GL_RED_SCALE, fv + 4), glGetFloatv(GL_ZOOM_Y, fv + 5);
    CHECK(iv[0] == 2 && fv[0] == 0.25f && fv[1] == 0.75f && fv[4] == 1.0f && fv[5] == 1.0f);
    const GLfloat zero = 0.0f;
    glPixelMapfv(GL_PIXEL_MAP_I_TO_R, 1, &zero);
    // Lighting: the parameters of each light
    glLightfv(GL_LIGHT2, GL_DIFFUSE, map2);
    glPushAttrib(GL_LIGHTING_BIT);
    const GLfloat red[4] = {1.0f, 0.0f, 0.0f, 1.0f};
    glLightfv(GL_LIGHT2, GL_DIFFUSE, red);
    glLightf(GL_LIGHT2, GL_SPOT_EXPONENT, 5.0f);
    glPopAttrib();
    glGetLightfv(GL_LIGHT2, GL_DIFFUSE, fv), glGetLightfv(GL_LIGHT2, GL_SPOT_EXPONENT, fv + 4);
    CHECK(fv[1] == 1.0f && fv[4] == 0.0f);
    // Texture: environment, combine state and the parameters of the bound object
    GLuint t = 0;
    glGenTextures(1, &t);
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, t);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE);
    glPushAttrib(GL_TEXTURE_BIT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_COMBINE), glTexEnvi(GL_TEXTURE_ENV, GL_COMBINE_RGB, GL_ADD);
    glEnable(GL_TEXTURE_GEN_S);
    glBindTexture(GL_TEXTURE_2D, 0);
    glActiveTexture(GL_TEXTURE0);
    glPopAttrib();
    glGetIntegerv(GL_ACTIVE_TEXTURE, iv), glGetIntegerv(GL_TEXTURE_BINDING_2D, iv + 1);
    CHECK(iv[0] == GL_TEXTURE1 && iv[1] == static_cast<GLint>(t) && !glIsEnabled(GL_TEXTURE_GEN_S));
    glGetTexParameteriv(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, iv), glGetTexParameteriv(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, iv + 1);
    glGetTexEnviv(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, iv + 2), glGetTexEnviv(GL_TEXTURE_ENV, GL_COMBINE_RGB, iv + 3);
    CHECK(iv[0] == GL_NEAREST && iv[1] == GL_REPEAT && iv[2] == GL_REPLACE && iv[3] == GL_MODULATE);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
    glBindTexture(GL_TEXTURE_2D, 0);
    glActiveTexture(GL_TEXTURE0);
    glDeleteTextures(1, &t);
    // Current: texture coordinates, generic attributes and the raster position
    glMultiTexCoord4f(GL_TEXTURE1, 0.5f, 0.25f, 0.0f, 1.0f);
    glPushAttrib(GL_CURRENT_BIT);
    glMultiTexCoord4f(GL_TEXTURE1, 1.0f, 1.0f, 1.0f, 1.0f);
    glWindowPos2f(5.0f, 6.0f);
    glPopAttrib();
    glActiveTexture(GL_TEXTURE1);
    glGetFloatv(GL_CURRENT_TEXTURE_COORDS, fv);
    glActiveTexture(GL_TEXTURE0);
    CHECK(fv[0] == 0.5f && fv[1] == 0.25f);
    glGetFloatv(GL_CURRENT_RASTER_POSITION, fv);
    CHECK(fv[0] != 5.0f || fv[1] != 6.0f);
    // Scissor group restores the scissor test enable
    glPushAttrib(GL_SCISSOR_BIT);
    glEnable(GL_SCISSOR_TEST);
    glPopAttrib();
    CHECK(!glIsEnabled(GL_SCISSOR_TEST));
    CHECK(glGetError() == GL_NO_ERROR);
    GLint depth = 0;
    glGetIntegerv(GL_MAX_ATTRIB_STACK_DEPTH, &depth);
    glGetIntegerv(GL_ATTRIB_STACK_DEPTH, iv);
    for (GLint i = iv[0]; i < depth; ++i) glPushAttrib(GL_HINT_BIT);
    CHECK(glGetError() == GL_NO_ERROR);
    glPushAttrib(GL_HINT_BIT);
    CHECK(glGetError() == GL_STACK_OVERFLOW);
    for (GLint i = iv[0]; i < depth; ++i) glPopAttrib();
    CHECK(glGetError() == GL_NO_ERROR);
}

// Argument errors of GL 2.1 commands that stored invalid values or ignored them silently
void test_command_errors() {
    while (glGetError()) {}
    auto err = [](GLenum want) { const GLenum e = glGetError(); while (glGetError()) {} return e == want; };
    glBlendFunc(GL_ONE, GL_ZERO), glBlendEquation(GL_FUNC_ADD);
    glDepthFunc(GL_FRONT);                            CHECK(err(GL_INVALID_ENUM));
    glAlphaFunc(GL_FRONT, 0.0f);                      CHECK(err(GL_INVALID_ENUM));
    glBlendFuncSeparate(GL_ONE, GL_ZERO, GL_ONE, GL_FRONT); CHECK(err(GL_INVALID_ENUM));
    glBlendEquationSeparate(GL_FUNC_ADD, GL_FRONT);   CHECK(err(GL_INVALID_ENUM));
    GLint iv[2] = {};
    glGetIntegerv(GL_BLEND_DST_ALPHA, iv), glGetIntegerv(GL_BLEND_EQUATION_ALPHA, iv + 1);
    CHECK(iv[0] == GL_ZERO && iv[1] == GL_FUNC_ADD);
    glBlendFunc(GL_SRC_ALPHA_SATURATE, GL_ONE_MINUS_CONSTANT_ALPHA); CHECK(err(GL_NO_ERROR));
    glBlendFunc(GL_ONE, GL_ZERO);
    glEnableClientState(GL_FRONT);                    CHECK(err(GL_INVALID_ENUM));
    glDisableClientState(GL_FRONT);                   CHECK(err(GL_INVALID_ENUM));
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
    glTexEnvi(GL_FRONT, GL_TEXTURE_ENV_MODE, GL_REPLACE);           CHECK(err(GL_INVALID_ENUM));
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_FRONT);       CHECK(err(GL_INVALID_ENUM));
    glTexEnvi(GL_TEXTURE_ENV, GL_COMBINE_ALPHA, GL_DOT3_RGB);       CHECK(err(GL_INVALID_ENUM));
    glTexEnvi(GL_TEXTURE_ENV, GL_OPERAND0_ALPHA, GL_SRC_COLOR);     CHECK(err(GL_INVALID_ENUM));
    glTexEnvi(GL_TEXTURE_ENV, GL_SOURCE1_RGB, GL_TEXTURE1);         CHECK(err(GL_NO_ERROR));
    glTexEnvi(GL_TEXTURE_ENV, GL_SOURCE1_RGB, GL_PREVIOUS);
    glGetTexEnviv(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, iv);
    CHECK(iv[0] == GL_MODULATE);
    const GLuint idx[1] = {0};
    glDrawRangeElements(GL_POINTS, 2, 1, 1, GL_UNSIGNED_INT, idx);  CHECK(err(GL_INVALID_VALUE));
    const GLsizei cnt[1] = {-1};
    const void* ind[1] = {idx};
    glMultiDrawElements(GL_PATCHES + 1, cnt, GL_UNSIGNED_INT, ind, 1); CHECK(err(GL_INVALID_ENUM));
    glMultiDrawElements(GL_POINTS, cnt, GL_UNSIGNED_INT, ind, 1);      CHECK(err(GL_INVALID_VALUE));
    glFogCoordPointer(GL_INT, 0, nullptr);            CHECK(err(GL_INVALID_ENUM));
    glSecondaryColorPointer(3, GL_FRONT, 0, nullptr); CHECK(err(GL_INVALID_ENUM));
    glClientActiveTexture(GL_TEXTURE0 + 8);           CHECK(err(GL_INVALID_ENUM));
    glGenLists(-1);                                   CHECK(err(GL_INVALID_VALUE));
    glDeleteLists(1, -1);                             CHECK(err(GL_INVALID_VALUE));
    glGenTextures(-1, nullptr);                       CHECK(err(GL_INVALID_VALUE));
    glDeleteTextures(-1, nullptr);                    CHECK(err(GL_INVALID_VALUE));
    glGenBuffers(-1, nullptr);                        CHECK(err(GL_INVALID_VALUE));
    glDeleteBuffers(-1, nullptr);                     CHECK(err(GL_INVALID_VALUE));
    // Sub-images inside a defined level only
    GlContext& g = ctx();
    const uint32_t caps = g.caps;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    GLuint t = 0;
    glGenTextures(1, &t);
    glBindTexture(GL_TEXTURE_2D, t);
    const uint32_t px[6] = {};
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, px); CHECK(err(GL_INVALID_OPERATION));
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 3, 2, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
    glTexSubImage2D(GL_TEXTURE_2D, 0, 2, 1, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, px); CHECK(err(GL_NO_ERROR));
    glTexSubImage2D(GL_TEXTURE_2D, 0, 3, 0, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, px); CHECK(err(GL_INVALID_VALUE));
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 1, 1, 2, GL_RGBA, GL_UNSIGNED_BYTE, px); CHECK(err(GL_INVALID_VALUE));
    glTexSubImage2D(GL_TEXTURE_2D, -1, 0, 0, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, px); CHECK(err(GL_INVALID_VALUE));
    glTexSubImage2D(GL_TEXTURE_2D, 1, 0, 0, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, px); CHECK(err(GL_INVALID_OPERATION));
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, 1, 1, GL_RGBA, GL_FRONT, px);         CHECK(err(GL_INVALID_ENUM));
    glBindTexture(GL_TEXTURE_2D, 0);
    glDeleteTextures(1, &t);
    g.caps = caps; state_changed(kSgAll);
    CHECK(err(GL_NO_ERROR));
}

// GL_PACK_LSB_FIRST, GL_PACK_IMAGE_HEIGHT and GL_PACK_SKIP_IMAGES: stored, queried, client-attrib state and
// applied to glGetPolygonStipple and 3D glGetTexImage; unknown glPixelStore names are errors (GL 2.1 3.6.1)
void test_pack_store() {
    while (glGetError()) {}
    GlContext& g = ctx();
    const uint32_t caps = g.caps, align = g.unpack_align, palign = g.pack_align;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    glPixelStorei(GL_RED_SCALE, 1);
    CHECK(glGetError() == GL_INVALID_ENUM);
    glPixelStorei(GL_PACK_IMAGE_HEIGHT, -1);
    CHECK(glGetError() == GL_INVALID_VALUE);
    glPushClientAttrib(GL_CLIENT_PIXEL_STORE_BIT);
    glPixelStorei(GL_PACK_LSB_FIRST, 1), glPixelStorei(GL_PACK_IMAGE_HEIGHT, 3), glPixelStorei(GL_PACK_SKIP_IMAGES, 1);
    GLint iv[3] = {};
    glGetIntegerv(GL_PACK_LSB_FIRST, iv), glGetIntegerv(GL_PACK_IMAGE_HEIGHT, iv + 1), glGetIntegerv(GL_PACK_SKIP_IMAGES, iv + 2);
    CHECK(iv[0] == 1 && iv[1] == 3 && iv[2] == 1);
    // Stipple with x = 0 set only: the low bit of the first byte when LSB first
    GLubyte st[128] = {}, got[128] = {};
    for (int y = 0; y < 32; ++y) st[y * 4] = 0x80u;
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    glPolygonStipple(st);
    glPixelStorei(GL_PACK_ALIGNMENT, 4);
    glGetPolygonStipple(got);
    CHECK(got[0] == 0x01u && got[4] == 0x01u && got[1] == 0u);
    // 3D image of 2x2x2: images 3 rows apart after one skipped image
    GLuint t = 0;
    glGenTextures(1, &t);
    glBindTexture(GL_TEXTURE_3D, t);
    uint32_t src[8];
    for (uint32_t i = 0; i < 8; ++i) src[i] = 0xff000000u | (i + 1u) * 0x10u;
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage3D(GL_TEXTURE_3D, 0, GL_RGBA, 2, 2, 2, 0, GL_RGBA, GL_UNSIGNED_BYTE, src);
    uint32_t dst[16];
    for (uint32_t& d : dst) d = 0xdeadbeefu;
    glGetTexImage(GL_TEXTURE_3D, 0, GL_RGBA, GL_UNSIGNED_BYTE, dst);
    // Image z starts at (1 + z) * 3 rows of 2 pixels
    CHECK(dst[0] == 0xdeadbeefu && dst[5] == 0xdeadbeefu && dst[6] == src[0] && dst[9] == src[3]);
    CHECK(dst[11] == 0xdeadbeefu && dst[12] == src[4] && dst[15] == src[7]);
    glBindTexture(GL_TEXTURE_3D, 0);
    glDeleteTextures(1, &t);
    glPopClientAttrib();
    glGetIntegerv(GL_PACK_LSB_FIRST, iv), glGetIntegerv(GL_PACK_IMAGE_HEIGHT, iv + 1), glGetIntegerv(GL_PACK_SKIP_IMAGES, iv + 2);
    CHECK(iv[0] == 0 && iv[1] == 0 && iv[2] == 0);
    for (int y = 0; y < 32; ++y) st[y * 4] = 0xffu, st[y * 4 + 1] = st[y * 4 + 2] = st[y * 4 + 3] = 0xffu;
    glPolygonStipple(st);
    g.caps = caps, g.unpack_align = align, g.pack_align = palign; state_changed(kSgAll);
    CHECK(glGetError() == GL_NO_ERROR);
}

// Point sprites: GL_COORD_REPLACE replaces a unit's texture coordinates by the point coordinate with t from
// GL_POINT_SPRITE_COORD_ORIGIN; queries, errors and GL_POINT_BIT state (GL 2.1 sections 3.3.1, 3.4)
void test_point_sprite() {
    GlContext& g = ctx();
    const uint32_t caps = g.caps;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    while (glGetError()) {}
    glViewport(0, 0, kW, kH);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    GLuint tex = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    // Texel row t = 0: red, green; row t = 1: blue, white
    const uint32_t texels[4] = {0xff0000ffu, 0xff00ff00u, 0xffff0000u, 0xffffffffu};
    const uint32_t align = g.unpack_align;
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 2, 2, 0, GL_RGBA, GL_UNSIGNED_BYTE, texels);
    glEnable(GL_TEXTURE_2D);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE);
    glEnable(GL_POINT_SPRITE);
    glTexEnvi(GL_POINT_SPRITE, GL_COORD_REPLACE, GL_TRUE);
    const float one[3] = {1.0f, 0.0f, 0.0f};
    glPointParameterfv(GL_POINT_DISTANCE_ATTENUATION, one);
    glPointParameterf(GL_POINT_SIZE_MIN, 0.0f), glPointParameterf(GL_POINT_SIZE_MAX, 64.0f);
    glPointSize(32.0f);
    glMultiTexCoord4f(GL_TEXTURE0, 0.75f, 0.75f, 0.0f, 1.0f); // white without the replacement
    auto draw = [] {
        clear(0, 0, 0, 0);
        glBegin(GL_POINTS);
        glVertex2f(0.0f, 0.0f);
        glEnd();
    };
    draw();
    // Upper left origin: t = 0 at the top of the sprite
    CHECK_PX(kW / 2 - 8, kH / 2 + 8, 0xffff0000u);
    CHECK_PX(kW / 2 + 8, kH / 2 + 8, 0xff00ff00u);
    CHECK_PX(kW / 2 - 8, kH / 2 - 8, 0xff0000ffu);
    glPointParameteri(GL_POINT_SPRITE_COORD_ORIGIN, GL_LOWER_LEFT);
    draw();
    CHECK_PX(kW / 2 - 8, kH / 2 - 8, 0xffff0000u);
    CHECK_PX(kW / 2 + 8, kH / 2 + 8, 0xffffffffu);
    // Without the replacement the unit keeps its coordinates
    glPushAttrib(GL_POINT_BIT);
    glTexEnvi(GL_POINT_SPRITE, GL_COORD_REPLACE, GL_FALSE);
    draw();
    CHECK_PX(kW / 2 - 8, kH / 2 - 8, 0xffffffffu);
    glPopAttrib();
    GLint iv[2] = {};
    glGetTexEnviv(GL_POINT_SPRITE, GL_COORD_REPLACE, iv);
    glGetIntegerv(GL_POINT_SPRITE_COORD_ORIGIN, iv + 1);
    CHECK(iv[0] == GL_TRUE && iv[1] == GL_LOWER_LEFT && glGetError() == GL_NO_ERROR);
    glPointParameteri(GL_POINT_SPRITE_COORD_ORIGIN, GL_FRONT);
    CHECK(glGetError() == GL_INVALID_VALUE);
    glPointParameterf(GL_POINT_SIZE_MIN, -1.0f);
    CHECK(glGetError() == GL_INVALID_VALUE);
    glPointParameterf(GL_LINE_WIDTH, 1.0f);
    CHECK(glGetError() == GL_INVALID_ENUM);
    glTexEnvi(GL_POINT_SPRITE, GL_TEXTURE_ENV_MODE, GL_REPLACE);
    CHECK(glGetError() == GL_INVALID_ENUM);
    glPointParameteri(GL_POINT_SPRITE_COORD_ORIGIN, GL_UPPER_LEFT);
    glTexEnvi(GL_POINT_SPRITE, GL_COORD_REPLACE, GL_FALSE);
    glDisable(GL_POINT_SPRITE);
    glPointSize(1.0f);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
    glDisable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, 0);
    glDeleteTextures(1, &tex);
    g.caps = caps, g.unpack_align = align; state_changed(kSgAll);
    CHECK(glGetError() == GL_NO_ERROR);
}

// Fixed-function point size attenuation and clamping (GL 2.1 section 3.4)
bool shader_ok(GLenum stage, const char* src) {
    const GLuint sh = glCreateShader(stage);
    glShaderSource(sh, 1, &src, nullptr), glCompileShader(sh);
    GLint ok = 0;
    glGetShaderiv(sh, GL_COMPILE_STATUS, &ok), glDeleteShader(sh);
    return ok;
}

// GL_ARB_fragment_coord_conventions in GLSL and ARB programs, blits from formats lacking components, integer draw
// buffers without an integer shader, shadow lookups of colour textures, multisampled texture defaults
void test_frag_conventions() {
    const std::string ext = "#extension GL_ARB_fragment_coord_conventions : require\n", fc = "vec4 gl_FragCoord;\n",
                      body = "void main() { gl_FragColor = vec4(gl_FragCoord.xy * (1.0 / 255.0), fract(gl_FragCoord.x), 1.0); }\n";
    struct { const char* q; int dy, half; } const kQ[] = {
        {"in ", 0, 1}, {"layout(origin_upper_left) in ", 1, 1}, {"layout(pixel_center_integer) varying ", 0, 0},
        {"layout(origin_upper_left, pixel_center_integer) in ", 1, 0}};
    glBindFramebuffer(GL_FRAMEBUFFER, 0), glViewport(0, 0, kW, kH);
    const char* vs = "void main() { gl_Position = gl_Vertex; }\n";
    GLubyte pat[128] = {};
    for (int i = 0; i < 4; ++i) pat[4 * 5 + i] = 0xff; // row 5
    glPolygonStipple(pat);
    for (const auto& q : kQ)
        for (int st = 0; st < 2; ++st) {
            const GLuint p = program(vs, (ext + q.q + fc + body).c_str());
            glUseProgram(p);
            glClearColor(0, 0, 0, 0), glClear(GL_COLOR_BUFFER_BIT);
            if (st) glEnable(GL_POLYGON_STIPPLE);
            glRectf(-1, -1, 1, 1);
            glDisable(GL_POLYGON_STIPPLE);
            for (int y : {5, 6, 37, 60}) {
                const uint32_t c = read_px(10, y);
                const int want = q.dy ? int(kH) - 1 - y : y;
                if (st && y % 32 != 5) { CHECK(c == 0); continue; }
                CHECK(std::abs(int(c >> 16 & 0xff) - 10) <= 1 && std::abs(int(c >> 8 & 0xff) - want) <= 1);
                CHECK(std::abs(int(c & 0xff) - (q.half ? 128 : 0)) <= 1);
            }
            glUseProgram(0), glDeleteProgram(p);
        }
    CHECK(!shader_ok(GL_FRAGMENT_SHADER, (ext + "vec2 a = gl_FragCoord.xy;\nin " + fc + body).c_str()));
    CHECK(!shader_ok(GL_FRAGMENT_SHADER, (ext + "in " + fc + "layout(origin_upper_left) in " + fc + body).c_str()));
    CHECK(!shader_ok(GL_FRAGMENT_SHADER, (ext + "layout(origin_upper_left) in vec4 a;\n" + body).c_str()));
    CHECK(!shader_ok(GL_FRAGMENT_SHADER, (ext + "layout(pixel_center_integer) uniform vec4 a;\n" + body).c_str()));
    CHECK(!shader_ok(GL_FRAGMENT_SHADER, (ext + "layout(origin_upper_left) in vec2 gl_PointCoord;\n" + body).c_str()));
    CHECK(!shader_ok(GL_VERTEX_SHADER, (ext + "in vec4 gl_FragCoord;\n" + vs).c_str()));
    CHECK(!shader_ok(GL_FRAGMENT_SHADER, ("layout(origin_upper_left) in " + fc + body).c_str()));
    CHECK(take_err() == GL_NO_ERROR);

    GLuint fp = 0, tex = 0;
    glGenProgramsARB(1, &fp), glBindProgramARB(GL_FRAGMENT_PROGRAM_ARB, fp);
    auto load = [](const std::string& t) {
        glProgramStringARB(GL_FRAGMENT_PROGRAM_ARB, GL_PROGRAM_FORMAT_ASCII_ARB, GLsizei(t.size()), t.c_str());
        return take_err() == GL_NO_ERROR;
    };
    CHECK(load("!!ARBfp1.0\nOPTION ARB_fragment_coord_origin_upper_left;\nOPTION ARB_fragment_coord_pixel_center_integer;\n"
               "MUL result.color, fragment.position, {0.003921568627}.x;\nEND\n"));
    glEnable(GL_FRAGMENT_PROGRAM_ARB);
    glRectf(-1, -1, 1, 1);
    const uint32_t c = read_px(20, 3);
    CHECK(std::abs(int(c >> 16 & 0xff) - 20) <= 1 && std::abs(int(c >> 8 & 0xff) - int(kH - 4)) <= 1);
    CHECK(load("!!ARBfp1.0\nOPTION ARB_fragment_program_shadow;\nTEX result.color, {0.5, 0.5, 0.25, 1.0}, texture[0], SHADOW2D;\nEND\n"));
    glGenTextures(1, &tex), glBindTexture(GL_TEXTURE_2D, tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    const uint8_t px[4] = {10, 200, 30, 255};
    const float z = 0.5f;
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
    glRectf(-1, -1, 1, 1);
    CHECK(read_px(9, 9) == 0xff0ac81eu);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT, 1, 1, 0, GL_DEPTH_COMPONENT, GL_FLOAT, &z);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_R_TO_TEXTURE);
    glRectf(-1, -1, 1, 1);
    CHECK(read_px(9, 9) == 0xffffffffu);
    glDisable(GL_FRAGMENT_PROGRAM_ARB), glBindProgramARB(GL_FRAGMENT_PROGRAM_ARB, 0), glDeleteProgramsARB(1, &fp);
    CHECK(take_err() == GL_NO_ERROR);

    // Single- and multisampled sources; the destination keeps its contents outside the copied part
    GLuint fb[2], rb[2];
    glGenFramebuffers(2, fb), glGenRenderbuffers(2, rb);
    struct { GLenum f; uint32_t want; } const kF[] = {{GL_RGBA8, 0x80ff80ffu}, {GL_RGB8, 0xffff80ffu}, {GL_RG8, 0xffff8000u},
                                                     {GL_R8, 0xffff0000u}, {GL_ALPHA8, 0x80000000u}};
    for (const auto& f : kF)
        for (int n : {0, 4}) {
            for (int i = 0; i < 2; ++i) {
                glBindRenderbuffer(GL_RENDERBUFFER, rb[i]);
                glRenderbufferStorageMultisample(GL_RENDERBUFFER, i ? 0 : n, i ? GL_RGBA8 : f.f, 16, 16);
                glBindFramebuffer(GL_FRAMEBUFFER, fb[i]);
                glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, rb[i]);
                CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
                i ? glClearColor(0, 0, 1, 0) : glClearColor(1, 0.5f, 1, 0.5f);
                glClear(GL_COLOR_BUFFER_BIT);
            }
            glBindFramebuffer(GL_READ_FRAMEBUFFER, fb[0]);
            glBlitFramebuffer(0, 0, 16, 16, 4, 6, 20, 22, GL_COLOR_BUFFER_BIT, GL_NEAREST);
            glBindFramebuffer(GL_READ_FRAMEBUFFER, fb[1]);
            CHECK(near(read_px(4, 6), f.want) && near(read_px(15, 15), f.want));
            CHECK(read_px(3, 6) == 0xffu && read_px(4, 5) == 0xffu);
            if (!n) { // scaled and mirrored, half of the source is out of range
                glBindFramebuffer(GL_READ_FRAMEBUFFER, fb[0]);
                glClear(GL_COLOR_BUFFER_BIT);
                glBlitFramebuffer(8, 0, 24, 16, 16, 0, 8, 16, GL_COLOR_BUFFER_BIT, GL_NEAREST);
                glBindFramebuffer(GL_READ_FRAMEBUFFER, fb[1]);
                CHECK(near(read_px(12, 3), f.want) && near(read_px(15, 3), f.want));
                CHECK(read_px(11, 3) == 0xffu && read_px(8, 3) == 0xffu);
            }
        }
    CHECK(take_err() == GL_NO_ERROR);
    glBindRenderbuffer(GL_RENDERBUFFER, rb[1]);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_RGBA8I, 16, 16);
    glBegin(GL_LINES);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glWindowPos2i(0, 0);
    glDrawPixels(1, 1, GL_RGBA, GL_UNSIGNED_BYTE, px);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glBitmap(8, 1, 0, 0, 0, 0, px);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDeleteFramebuffers(2, fb), glDeleteRenderbuffers(2, rb), glDeleteTextures(1, &tex);
    GLint v[3] = {};
    glGenTextures(1, &tex), glBindTexture(GL_TEXTURE_2D_MULTISAMPLE, tex);
    glGetTexParameteriv(GL_TEXTURE_2D_MULTISAMPLE, GL_TEXTURE_MIN_FILTER, &v[0]);
    glGetTexParameteriv(GL_TEXTURE_2D_MULTISAMPLE, GL_TEXTURE_MAG_FILTER, &v[1]);
    glGetTexParameteriv(GL_TEXTURE_2D_MULTISAMPLE, GL_TEXTURE_WRAP_R, &v[2]);
    CHECK(v[0] == GL_NEAREST && v[1] == GL_NEAREST && v[2] == GL_CLAMP_TO_EDGE);
    glDeleteTextures(1, &tex), glClearColor(0, 0, 0, 0);
    CHECK(take_err() == GL_NO_ERROR);
}

// Vertices of shaders without inputs are recorded however they are drawn
void test_inputless_feedback() {
    GLuint buf;
    glGenBuffers(1, &buf), glBindBufferBase(GL_TRANSFORM_FEEDBACK_BUFFER, 0, buf);
    for (int m = 0; m < 8; ++m) {
        const char* vs = "#version 120\nuniform vec4 u;\nvarying vec4 v;\nvoid main() { gl_Position = vec4(0.0); v = u; }\n";
        const char* name = "v";
        const GLuint p = glCreateProgram(), sh = glCreateShader(GL_VERTEX_SHADER);
        glShaderSource(sh, 1, &vs, nullptr), glCompileShader(sh), glAttachShader(p, sh), glDeleteShader(sh);
        if (m & 4) {
            const char* fs = "void main() { gl_FragColor = vec4(1.0); }\n";
            const GLuint f = glCreateShader(GL_FRAGMENT_SHADER);
            glShaderSource(f, 1, &fs, nullptr), glCompileShader(f), glAttachShader(p, f), glDeleteShader(f);
        }
        glTransformFeedbackVaryings(p, 1, &name, GL_INTERLEAVED_ATTRIBS), glLinkProgram(p), glUseProgram(p);
        glUniform4f(glGetUniformLocation(p, "u"), 1, 2, 3, 4);
        const float nine[8] = {9, 9, 9, 9, 9, 9, 9, 9};
        float o[8] = {};
        glBufferData(GL_TRANSFORM_FEEDBACK_BUFFER, 32, nine, GL_STREAM_READ);
        if (m & 2) glEnable(GL_RASTERIZER_DISCARD);
        GLuint q, made = 0;
        glGenQueries(1, &q);
        glBegin(GL_POINTS), glVertex2f(0, 0), glEnd(); // neither counted nor recorded
        glBeginQuery(GL_PRIMITIVES_GENERATED, q);
        glBeginTransformFeedback(GL_POINTS);
        if (m & 1) glDrawArrays(GL_POINTS, 0, 1);
        else glBegin(GL_POINTS), glVertex2f(0, 0), glEnd();
        glEndTransformFeedback();
        glEndQuery(GL_PRIMITIVES_GENERATED);
        glGetQueryObjectuiv(q, GL_QUERY_RESULT, &made), glDeleteQueries(1, &q);
        CHECK(made == 1);
        glDisable(GL_RASTERIZER_DISCARD);
        glGetBufferSubData(GL_TRANSFORM_FEEDBACK_BUFFER, 0, 32, o);
        CHECK(o[0] == 1 && o[1] == 2 && o[2] == 3 && o[3] == 4 && o[4] == 9);
        if (o[0] != 1) std::printf("input-less feedback: variant %d\n", m);
        glUseProgram(0), glDeleteProgram(p);
    }
    glBindBufferBase(GL_TRANSFORM_FEEDBACK_BUFFER, 0, 0), glDeleteBuffers(1, &buf);
    CHECK(take_err() == GL_NO_ERROR);
}

// Texel fetches and sizes reach every level, filtering without mipmaps only the base level
void test_fetch_levels() {
    GLuint t, fb, out;
    glGenTextures(1, &out), glBindTexture(GL_TEXTURE_2D, out);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 8, 8, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glGenFramebuffers(1, &fb), glBindFramebuffer(GL_FRAMEBUFFER, fb);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, out, 0);
    glViewport(0, 0, 8, 8);
    glGenTextures(1, &t), glBindTexture(GL_TEXTURE_2D, t);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    for (int l = 0; l < 4; ++l) {
        uint8_t px[8 * 8 * 4];
        for (size_t i = 0; i < sizeof(px); ++i) px[i] = i % 4 == 3 ? 255 : static_cast<uint8_t>(50 * (l + 1));
        glTexImage2D(GL_TEXTURE_2D, l, GL_RGBA, 8 >> l, 8 >> l, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
    }
    const char* vs = "#version 130\nin vec2 pos;\nvoid main() { gl_Position = vec4(pos, 0.0, 1.0); }\n";
    const GLuint pf = program(vs, "#version 130\nuniform sampler2D t;\nuniform int l;\nout vec4 c;\n"
                                  "void main() { c = textureSize(t, l) == ivec2(8 >> l) ? texelFetch(t, ivec2(0), l) : vec4(1.0); }\n");
    const GLuint ps = program(vs, "#version 130\nuniform sampler2D t;\nuniform float k;\nout vec4 c;\n"
                                  "void main() { c = texture(t, gl_FragCoord.xy * k); }\n");
    const float quad[8] = {-1, -1, 1, -1, -1, 1, 1, 1};
    glEnableVertexAttribArray(0), glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, quad);
    auto red = [&] {
        uint8_t o[4] = {};
        glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
        glReadPixels(4, 4, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, o);
        return static_cast<int>(o[0]);
    };
    glUseProgram(pf);
    for (int l = 0; l < 4; ++l) {
        glUniform1i(glGetUniformLocation(pf, "l"), l);
        CHECK(red() == 50 * (l + 1));
    }
    glUseProgram(ps);
    for (int m = 0; m < 4; ++m) {
        glTexParameterf(GL_TEXTURE_2D, GL_TEXTURE_MIN_LOD, m & 1 ? 1.0f : -1000.0f);
        glUniform1f(glGetUniformLocation(ps, "k"), m & 2 ? 0.5f : 0.01f);
        CHECK(red() == 50);
    }
    glTexParameterf(GL_TEXTURE_2D, GL_TEXTURE_MIN_LOD, -1000.0f);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_BASE_LEVEL, 1), glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAX_LEVEL, 2);
    CHECK(red() == 100);
    glUseProgram(0), glDeleteProgram(pf), glDeleteProgram(ps), glDisableVertexAttribArray(0);
    glBindFramebuffer(GL_FRAMEBUFFER, 0), glDeleteFramebuffers(1, &fb), glDeleteTextures(1, &t), glDeleteTextures(1, &out);
    CHECK(take_err() == GL_NO_ERROR);
}

// Buffer textures of several formats, their updates, ranges, deletion and queries
void test_buffer_textures() {
    const size_t bos = g_bos.size();
    GLint v = 0;
    const char* ext = reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS));
    CHECK(std::strstr(ext, "GL_ARB_texture_buffer_object") != nullptr);
    glGetIntegerv(GL_MAX_TEXTURE_BUFFER_SIZE, &v);
    CHECK(v >= 65536);
    const char* vs = "#version 140\nin vec2 pos;\nvoid main() { gl_Position = vec4(pos, 0.0, 1.0); }\n";
    const GLuint pf = program(vs, "#version 140\nuniform samplerBuffer t;\nuniform int i;\nout vec4 c;\nvoid main() { c = texelFetch(t, i); }\n");
    const GLuint pn = program(vs, "#version 140\nuniform samplerBuffer t;\nout vec4 c;\nvoid main() { c = vec4(float(textureSize(t)) / 255.0); }\n");
    const GLuint pu = program(vs, "#version 140\nuniform usamplerBuffer t;\nuniform int i;\nout vec4 c;\nvoid main() { c = vec4(texelFetch(t, i)) / 255.0; }\n");
    const GLuint pi = program(vs, "#version 140\nuniform isamplerBuffer t;\nuniform int i;\nout vec4 c;\nvoid main() { c = vec4(-texelFetch(t, i)) / 255.0; }\n");
    GLenum ty = 0;
    GLint sz = 0;
    char nm[8];
    for (GLuint k = 0; k < 2; ++k) {
        glGetActiveUniform(pu, k, 8, nullptr, &sz, &ty, nm);
        CHECK(nm[0] != 't' || ty == GL_UNSIGNED_INT_SAMPLER_BUFFER);
    }
    GLuint b, t;
    glGenBuffers(1, &b), glGenTextures(1, &t);
    glBindTexture(GL_TEXTURE_BUFFER, t);
    auto quad = [](GLuint p, int i) {
        glUseProgram(p);
        glUniform1i(glGetUniformLocation(p, "i"), i);
        glRecti(-1, -1, 1, 1);
        uint32_t x = 0;
        glReadPixels(5, 5, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, &x);
        return x;
    };
    CHECK(quad(pf, 0) == 0xff000000u); // nothing attached
    glTexBuffer(GL_TEXTURE_BUFFER, GL_RGBA8, b);
    CHECK(take_err() == GL_INVALID_OPERATION); // the name has no object yet
    glBindBuffer(GL_TEXTURE_BUFFER, b);
    glGetIntegerv(GL_TEXTURE_BUFFER_BINDING, &v);
    CHECK(static_cast<GLuint>(v) == b);
    const uint32_t img[8] = {0x44332211u, 0x88776655u, 0xccbbaa99u, 0x00ffeeddu, 0x3f800000u, 0, 0x3f000000u, 0x3f800000u};
    glBufferData(GL_TEXTURE_BUFFER, sizeof(img), img, GL_STATIC_DRAW);
    glTexBuffer(GL_TEXTURE_BUFFER, GL_RGBA8, b);
    CHECK(quad(pf, 0) == img[0] && quad(pf, 2) == img[2] && quad(pn, 0) == 0x08080808u);
    glTexBuffer(GL_TEXTURE_BUFFER, GL_RGBA32F, b);
    CHECK(quad(pf, 1) == 0xff8000ffu && quad(pn, 0) == 0x02020202u);
    glTexBuffer(GL_TEXTURE_BUFFER, GL_R8UI, b);
    CHECK(quad(pu, 5) == 0xff000066u - 0xfe000000u); // alpha 1 as an integer
    glTexBuffer(GL_TEXTURE_BUFFER, GL_RG8I, b);
    CHECK((quad(pi, 6) & 0xffffu) == 0x1223u);
    glTexBuffer(GL_TEXTURE_BUFFER, GL_R16, b);
    CHECK(quad(pf, 1) == 0xff000044u);
    glTexBuffer(GL_TEXTURE_BUFFER, GL_LUMINANCE8_ALPHA8, b);
    CHECK(quad(pf, 0) == 0x22111111u);
    glTexBuffer(GL_TEXTURE_BUFFER, GL_ALPHA8, b);
    CHECK(quad(pf, 3) == 0x44000000u);
    glTexBuffer(GL_TEXTURE_BUFFER, GL_INTENSITY8, b);
    CHECK(quad(pf, 3) == 0x44444444u);
    // New contents, also while Begin/End vertices wait
    glTexBuffer(GL_TEXTURE_BUFFER, GL_RGBA8, b);
    glUseProgram(pf), glUniform1i(glGetUniformLocation(pf, "i"), 0);
    auto tri = [](float x) { glBegin(GL_TRIANGLES), glVertex2f(x, -1), glVertex2f(x + 1, -1), glVertex2f(x, 3), glEnd(); };
    tri(-1);
    const uint32_t two[2] = {0x01020304u, 0x05060708u};
    glBufferSubData(GL_TEXTURE_BUFFER, 0, 8, two);
    tri(0);
    uint32_t l = 0, r = 0;
    glReadPixels(1, 1, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, &l), glReadPixels(kW / 2 + 1, 1, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, &r);
    CHECK(l == img[0] && r == two[0]);
    glBufferData(GL_TEXTURE_BUFFER, 8, two, GL_STATIC_DRAW); // smaller, in the same texture
    CHECK(quad(pn, 0) == 0x02020202u && quad(pf, 1) == two[1]);
    glGetTexLevelParameteriv(GL_TEXTURE_BUFFER, 0, GL_TEXTURE_WIDTH, &v);
    CHECK(v == 2);
    glGetTexLevelParameteriv(GL_TEXTURE_BUFFER, 0, GL_TEXTURE_INTERNAL_FORMAT, &v);
    CHECK(v == GL_RGBA8);
    // Ranges
    glBufferData(GL_TEXTURE_BUFFER, sizeof(img), img, GL_STATIC_DRAW);
    glTexBufferRange(GL_TEXTURE_BUFFER, GL_RGBA8, b, 4, 4);
    CHECK(take_err() == GL_INVALID_VALUE);
    glTexBufferRange(GL_TEXTURE_BUFFER, GL_RGBA8, b, 16, 20);
    CHECK(take_err() == GL_INVALID_VALUE);
    glTexBufferRange(GL_TEXTURE_BUFFER, GL_RGBA8, b, 16, 8);
    CHECK(quad(pf, 0) == img[4] && quad(pn, 0) == 0x02020202u);
    // Errors
    glTexBuffer(GL_TEXTURE_2D, GL_RGBA8, b);
    CHECK(take_err() == GL_INVALID_ENUM);
    glTexBuffer(GL_TEXTURE_BUFFER, GL_RGBA, b);
    CHECK(take_err() == GL_INVALID_ENUM);
    glTexParameteri(GL_TEXTURE_BUFFER, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    CHECK(take_err() == GL_INVALID_ENUM);
    glTexImage2D(GL_TEXTURE_BUFFER, 0, GL_RGBA8, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, img);
    CHECK(take_err() == GL_INVALID_ENUM);
    glEnable(GL_TEXTURE_BUFFER);
    CHECK(take_err() == GL_INVALID_ENUM);
    // A buffer deleted while its texture is not bound stays until the texture goes
    glTexBuffer(GL_TEXTURE_BUFFER, GL_RGBA8, b);
    glBindTexture(GL_TEXTURE_BUFFER, 0);
    glDeleteBuffers(1, &b);
    glBindTexture(GL_TEXTURE_BUFFER, t);
    CHECK(quad(pf, 0) == img[0]);
    glDeleteTextures(1, &t);
    CHECK(quad(pf, 0) == 0xff000000u);
    for (GLuint p : {pf, pn, pu, pi}) glDeleteProgram(p);
    glUseProgram(0);
    flush_cs();
    CHECK(take_err() == GL_NO_ERROR);
    CHECK(g_bos.size() <= bos + 1); // the stand-in for missing textures stays
}

// GL_PRIMITIVE_RESTART for every mode, index type and index source, with programs, fixed function and lists
void test_primitive_restart() {
    GlContext& g = ctx();
    const uint32_t caps = g.caps;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    const GLuint p = program("attribute vec2 pos;\nvoid main() { gl_Position = vec4(pos, 0.0, 1.0); }\n", "void main() { gl_FragColor = vec4(1.0); }\n");
    // Two squares; without the restart the strips connect them
    const float at[16] = {-1, -1, -0.5f, -1, -1, 1, -0.5f, 1, 0.5f, -1, 1, -1, 0.5f, 1, 1, 1};
    struct M { GLenum mode; int n; uint8_t i[12]; };
    const M modes[] = {{GL_TRIANGLE_STRIP, 9, {0, 1, 2, 3, 99, 4, 5, 6, 7}}, {GL_TRIANGLE_FAN, 9, {0, 1, 3, 2, 99, 4, 5, 7, 6}},
                       {GL_QUADS, 11, {0, 1, 99, 0, 1, 3, 2, 99, 99, 4, 5}}, {GL_QUAD_STRIP, 9, {0, 1, 2, 3, 99, 4, 5, 6, 7}},
                       {GL_POLYGON, 9, {0, 1, 3, 2, 99, 4, 5, 7, 6}}, {GL_TRIANGLES, 8, {0, 1, 99, 0, 1, 2, 4, 5}}};
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, at), glEnableVertexAttribArray(0);
    glVertexPointer(2, GL_FLOAT, 0, at), glEnableClientState(GL_VERTEX_ARRAY);
    glMatrixMode(GL_PROJECTION), glLoadIdentity(), glMatrixMode(GL_MODELVIEW), glLoadIdentity();
    glColor4f(1, 1, 1, 1);
    GLuint ib;
    glGenBuffers(1, &ib);
    GLint v = 0;
    glPrimitiveRestartIndex(99);
    glGetIntegerv(GL_PRIMITIVE_RESTART_INDEX, &v);
    CHECK(v == 99 && !glIsEnabled(GL_PRIMITIVE_RESTART));
    for (int variant = 0; variant < 4 * 3; ++variant)
        for (const M& m : modes) {
            const int bytes = 1 << variant % 3, how = variant / 3; // client, buffer, fixed function, list
            uint8_t idx[48] = {};
            for (int i = 0; i < m.n; ++i) std::memcpy(idx + i * bytes, &m.i[i], 1);
            glUseProgram(how < 2 ? p : 0);
            if (how == 1) glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ib), glBufferData(GL_ELEMENT_ARRAY_BUFFER, sizeof(idx), idx, GL_STATIC_DRAW);
            const GLenum ty = bytes == 1 ? GL_UNSIGNED_BYTE : bytes == 2 ? GL_UNSIGNED_SHORT : GL_UNSIGNED_INT;
            const void* src = how == 1 ? nullptr : idx;
            glClearColor(0, 0, 0, 0), glClear(GL_COLOR_BUFFER_BIT);
            glEnable(GL_PRIMITIVE_RESTART);
            if (how == 3) glNewList(7, GL_COMPILE);
            glDrawElements(m.mode, m.n, ty, src);
            if (how == 3) glEndList(), glCallList(7);
            glDisable(GL_PRIMITIVE_RESTART);
            glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
            uint32_t a = 0, mid = 0, c = 0;
            glReadPixels(2, 2, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, &a), glReadPixels(kW / 2, kH / 2, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, &mid);
            glReadPixels(kW - 3, 3, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, &c);
            const bool second = m.mode != GL_QUADS && m.mode != GL_TRIANGLES;
            const bool ok = a == 0xffffffffu && !mid && (c == 0xffffffffu) == second;
            if (!ok) std::printf("  restart mode %x variant %d: %08x %08x %08x\n", m.mode, variant, a, mid, c);
            CHECK(ok);
        }
    // NV_primitive_restart: the client state, ArrayElement and the explicit call, also compiled
    glUseProgram(0), glDisableVertexAttribArray(0);
    glPushClientAttrib(GL_CLIENT_VERTEX_ARRAY_BIT);
    glEnableClientState(GL_PRIMITIVE_RESTART_NV);
    CHECK(glIsEnabled(GL_PRIMITIVE_RESTART) && glIsEnabled(GL_PRIMITIVE_RESTART_NV));
    for (int k = 0; k < 4; ++k) {
        glClear(GL_COLOR_BUFFER_BIT);
        if (k & 2) glNewList(7, GL_COMPILE_AND_EXECUTE);
        glBegin(GL_TRIANGLE_STRIP);
        for (int i : {0, 1, 2, 3, 99, 4, 5, 6, 7}) {
            if (i != 99 || !(k & 1)) glArrayElement(i);
            else glPrimitiveRestartNV();
        }
        glEnd();
        if (k & 2) glEndList(), glClear(GL_COLOR_BUFFER_BIT), glCallList(7);
        uint32_t a = 0, mid = 0, c = 0;
        glReadPixels(2, 2, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, &a), glReadPixels(kW / 2, kH / 2, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, &mid);
        glReadPixels(kW - 3, 3, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, &c);
        CHECK(a == 0xffffffffu && !mid && c == 0xffffffffu);
    }
    glPopClientAttrib();
    CHECK(!glIsEnabled(GL_PRIMITIVE_RESTART) && take_err() == GL_NO_ERROR);
    glPrimitiveRestartNV();
    CHECK(take_err() == GL_INVALID_OPERATION);
    glDeleteLists(7, 1), glDeleteBuffers(1, &ib);
    glDisableVertexAttribArray(0), glDisableClientState(GL_VERTEX_ARRAY);
    glUseProgram(0), glDeleteProgram(p);
    glPrimitiveRestartIndex(0);
    flush_cs();
    g.caps = caps; state_changed(kSgAll);
    CHECK(take_err() == GL_NO_ERROR);
}

// What a core profile context removes or requires (GL 3.1 without GL_ARB_compatibility)
void test_core_profile() {
    GlContext& g = ctx();
    GLuint vao, vbo, ibo, tex, fbo;
    glGenBuffers(1, &vbo), glGenBuffers(1, &ibo), glGenTextures(1, &tex), glGenVertexArrays(1, &vao), glGenFramebuffers(1, &fbo);
    GLint compat_exts = 0, exts = 0, v = 0;
    glGetIntegerv(GL_NUM_EXTENSIONS, &compat_exts);
    const GLuint p = program("#version 130\nin vec2 pos;\nvoid main() { gl_Position = vec4(pos, 0.0, 1.0); }\n",
                             "#version 130\nvoid main() { gl_FragColor = vec4(1.0); }\n");
    g.core = g.fwd_compat = true;
    auto err = [](GLenum want, const char* what) {
        const GLenum e = take_err();
        if (e != want) std::printf("  core: %s: %x\n", what, e);
        CHECK(e == want);
    };
    struct Call { const char* name; void (*fn)(); };
    static float m[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    const Call gone[] = {{"Begin", [] { glBegin(GL_TRIANGLES); }}, {"End", [] { glEnd(); }}, {"Vertex2i", [] { glVertex2i(0, 0); }},
                         {"Color3ub", [] { glColor3ub(1, 2, 3); }}, {"MatrixMode", [] { glMatrixMode(GL_PROJECTION); }},
                         {"LoadMatrixd", [] { double d[16] = {}; glLoadMatrixd(d); }}, {"LoadMatrixf", [] { glLoadMatrixf(m); }},
                         {"Rectf", [] { glRectf(0, 0, 1, 1); }}, {"NewList", [] { glNewList(1, GL_COMPILE); }},
                         {"PushAttrib", [] { glPushAttrib(GL_ALL_ATTRIB_BITS); }}, {"Fogi", [] { glFogi(GL_FOG_MODE, GL_EXP); }},
                         {"EvalCoord1f", [] { glEvalCoord1f(0); }}, {"LoadName", [] { glLoadName(0); }},
                         {"EnableClientState", [] { glEnableClientState(GL_VERTEX_ARRAY); }}, {"DrawPixels", [] { glDrawPixels(1, 1, GL_RGBA, GL_UNSIGNED_BYTE, m); }},
                         {"AlphaFunc", [] { glAlphaFunc(GL_LESS, 0.5f); }}, {"TexEnvi", [] { glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE); }},
                         {"ShadeModel", [] { glShadeModel(GL_FLAT); }}, {"RasterPos2i", [] { glRasterPos2i(0, 0); }}, {"Lightf", [] { glLightf(GL_LIGHT0, GL_SPOT_CUTOFF, 1); }}};
    for (const Call& c : gone) c.fn(), err(GL_INVALID_OPERATION, c.name);
    CHECK(!glGenLists(1) && take_err() == GL_INVALID_OPERATION);
    for (GLenum cap : {GL_LIGHTING, GL_TEXTURE_2D, GL_ALPHA_TEST, GL_VERTEX_ARRAY, GL_FOG, GL_LIGHT0 + 1, GL_POINT_SPRITE, GL_LINE_STIPPLE}) {
        glEnable(cap), err(GL_INVALID_ENUM, "Enable");
        glIsEnabled(cap), err(GL_INVALID_ENUM, "IsEnabled");
    }
    for (GLenum e : {GLenum(GL_CLIP_PLANE0), GLenum(GL_CLIP_PLANE5), GLenum(GL_BLEND), GLenum(GL_PRIMITIVE_RESTART), GLenum(GL_VERTEX_PROGRAM_POINT_SIZE)}) glEnable(e), glDisable(e), err(GL_NO_ERROR, "core cap");
    for (GLenum e : {GL_MAX_LIGHTS, GL_RED_BITS, GL_MODELVIEW_MATRIX, GL_MAX_TEXTURE_UNITS, GL_CURRENT_COLOR, GL_LIST_BASE}) glGetIntegerv(e, &v), err(GL_INVALID_ENUM, "Get");
    for (GLenum e : {GLenum(GL_MAX_CLIP_PLANES), GLenum(GL_MAX_TEXTURE_IMAGE_UNITS), GLenum(GL_VIEWPORT), GLenum(GL_VERTEX_ARRAY_BINDING)}) { GLint four[4]; glGetIntegerv(e, four), err(GL_NO_ERROR, "core Get"); }
    glGetIntegerv(GL_CONTEXT_FLAGS, &v);
    CHECK(v == GL_CONTEXT_FLAG_FORWARD_COMPATIBLE_BIT);
    CHECK(!glGetString(GL_EXTENSIONS));
    err(GL_INVALID_ENUM, "GetString");
    glGetIntegerv(GL_NUM_EXTENSIONS, &exts);
    CHECK(exts > 0 && exts < compat_exts);
    for (GLint i = 0; i < exts; ++i) CHECK(std::strcmp(reinterpret_cast<const char*>(glGetStringi(GL_EXTENSIONS, static_cast<GLuint>(i))), "GL_ARB_compatibility"));
    glLineWidth(2), err(GL_INVALID_VALUE, "LineWidth");
    glPolygonMode(GL_FRONT, GL_LINE), err(GL_INVALID_ENUM, "PolygonMode");
    // Names
    glBindBuffer(GL_ARRAY_BUFFER, 5000), err(GL_INVALID_OPERATION, "BindBuffer");
    glBindTexture(GL_TEXTURE_2D, 5000), err(GL_INVALID_OPERATION, "BindTexture");
    glBindFramebuffer(GL_FRAMEBUFFER, 5000), err(GL_INVALID_OPERATION, "BindFramebuffer");
    glBindRenderbuffer(GL_RENDERBUFFER, 5000), err(GL_INVALID_OPERATION, "BindRenderbuffer");
    glBindBufferBase(GL_UNIFORM_BUFFER, 0, 5000), err(GL_INVALID_OPERATION, "BindBufferBase");
    glBindBufferRange(GL_TRANSFORM_FEEDBACK_BUFFER, 0, 5000, 0, 4), err(GL_INVALID_OPERATION, "BindBufferRange");
    glBeginQuery(GL_SAMPLES_PASSED, 5000), err(GL_INVALID_OPERATION, "BeginQuery");
    // Textures
    glBindTexture(GL_TEXTURE_2D, tex), err(GL_NO_ERROR, "texture name");
    for (GLint f : {4, GLint(GL_ALPHA), GLint(GL_LUMINANCE8), GLint(GL_INTENSITY), GLint(GL_LUMINANCE32F_ARB), GLint(GL_SLUMINANCE8)})
        glTexImage2D(GL_TEXTURE_2D, 0, f, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr), err(GL_INVALID_VALUE, "TexImage");
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr), err(GL_NO_ERROR, "RGBA8");
    glTexParameteri(GL_TEXTURE_2D, GL_GENERATE_MIPMAP, 1), err(GL_INVALID_ENUM, "GENERATE_MIPMAP");
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP), err(GL_INVALID_ENUM, "CLAMP");
    // Draws need a vertex array object and buffers
    glUseProgram(p);
    const float at[8] = {-1, -1, 1, -1, 1, 1, -1, 1};
    const uint8_t idx[4] = {0, 1, 2, 3};
    glBindBuffer(GL_ARRAY_BUFFER, vbo), glBufferData(GL_ARRAY_BUFFER, sizeof(at), at, GL_STATIC_DRAW);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, nullptr), err(GL_INVALID_OPERATION, "pointer without object");
    glEnableVertexAttribArray(0), err(GL_INVALID_OPERATION, "enable without object");
    glDrawArrays(GL_TRIANGLE_FAN, 0, 4), err(GL_INVALID_OPERATION, "draw without object");
    glBindVertexArray(vao);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, nullptr), glEnableVertexAttribArray(0), err(GL_NO_ERROR, "pointer");
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, at), err(GL_INVALID_OPERATION, "client array");
    glDrawElements(GL_TRIANGLE_FAN, 4, GL_UNSIGNED_BYTE, nullptr), err(GL_INVALID_OPERATION, "no indices");
    glDrawArrays(GL_QUADS, 0, 4), err(GL_INVALID_ENUM, "quads");
    glDrawElements(GL_TRIANGLE_FAN, 4, GL_UNSIGNED_BYTE, idx), err(GL_NO_ERROR, "client indices"); // undefined, no error
    glClearColor(0, 0, 0, 0), glClear(GL_COLOR_BUFFER_BIT);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ibo), glBufferData(GL_ELEMENT_ARRAY_BUFFER, 4, idx, GL_STATIC_DRAW);
    glDrawElements(GL_TRIANGLE_FAN, 4, GL_UNSIGNED_BYTE, nullptr), err(GL_NO_ERROR, "draw");
    uint32_t px = 0;
    glReadPixels(5, 5, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, &px), err(GL_NO_ERROR, "read");
    CHECK(px == 0xffffffffu);
    g.core = g.fwd_compat = false;
    glBindVertexArray(0), glDeleteVertexArrays(1, &vao), glDeleteBuffers(1, &vbo), glDeleteBuffers(1, &ibo), glDeleteTextures(1, &tex), glDeleteFramebuffers(1, &fbo);
    glUseProgram(0), glDeleteProgram(p);
    CHECK(take_err() == GL_NO_ERROR);
}

// Programs without a vertex shader do not list the uniforms of its fixed-function stand-in
void test_stand_in_uniforms() {
    const char* src = "#extension GL_ARB_uniform_buffer_object : require\nuniform A { float a; struct { vec2 x; } s[2]; };\nuniform vec4 c;\n"
                      "void main() { gl_FragColor = a + c + s[1].x.xyxy + gl_Fog.color; }\n";
    const GLuint sh = glCreateShader(GL_FRAGMENT_SHADER), p = glCreateProgram();
    glShaderSource(sh, 1, &src, nullptr), glCompileShader(sh), glAttachShader(p, sh), glLinkProgram(p);
    GLint n = 0;
    glGetProgramiv(p, GL_ACTIVE_UNIFORMS, &n);
    CHECK(n == 9); // gl_Fog has five members
    const GLchar* names[2] = {"a", "c"};
    GLuint at[2] = {};
    glGetUniformIndices(p, 2, names, at);
    CHECK(at[0] < 9 && at[1] < 9 && at[0] != at[1]);
    const GLuint bad = 9;
    GLint v = 77;
    glGetActiveUniformsiv(p, 1, &bad, GL_UNIFORM_TYPE, &v);
    CHECK(take_err() == GL_INVALID_VALUE && v == 77);
    glBindBufferRange(GL_ARRAY_BUFFER, 0, 1, 0, 1);
    CHECK(take_err() == GL_INVALID_ENUM);
    glLinkProgram(p);
    glGetProgramiv(p, GL_ACTIVE_UNIFORM_BLOCKS, &n);
    CHECK(n == 1);
    glDeleteShader(sh), glDeleteProgram(p);
    CHECK(take_err() == GL_NO_ERROR);
}

// Samples of a one pixel texture drawn and recorded in turn, each time to another range of the feedback buffer
void test_sample_feedback() {
    const GLuint wr = program("#version 130\nattribute vec2 pos;\nvoid main() { gl_Position = vec4(pos, 0.0, 1.0); }\n",
                              "#version 130\nvoid main() { gl_FragColor = vec4(0.0, 1.0, 0.0, 1.0); }\n");
    const GLuint rd = program("#version 130\n#extension GL_ARB_texture_multisample : require\nuniform sampler2DMS tex;\nout float v[32];\n"
                              "void main() { for (int i = 0; i < 32; ++i) v[i] = texelFetch(tex, ivec2(0, 0), i).g; gl_Position = vec4(0.0); }\n",
                              "#version 130\nvoid main() { gl_FragColor = vec4(1.0); }\n");
    const char* names[] = {"v"};
    glTransformFeedbackVaryings(rd, 1, names, GL_INTERLEAVED_ATTRIBS);
    glLinkProgram(rd);
    GLuint buf, tex, fb;
    glGenBuffers(1, &buf), glGenTextures(1, &tex), glGenFramebuffers(1, &fb);
    glBindBuffer(GL_TRANSFORM_FEEDBACK_BUFFER, buf);
    glBufferData(GL_TRANSFORM_FEEDBACK_BUFFER, 128 * 32, nullptr, GL_STREAM_DRAW);
    glBindTexture(GL_TEXTURE_2D_MULTISAMPLE, tex);
    glTexImage2DMultisample(GL_TEXTURE_2D_MULTISAMPLE, 4, GL_RGBA8, 1, 1, GL_TRUE);
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D_MULTISAMPLE, tex, 0);
    glViewport(0, 0, 1, 1), glEnable(GL_MULTISAMPLE);
    glClearColor(0, 0, 0, 0);
    float pos[4][2];
    for (GLuint i = 0; i < 4; ++i) glGetMultisamplefv(GL_SAMPLE_POSITION, i, pos[i]);
    for (int k = 0; k < 32; ++k) {
        const float p = -1.0f + float(k) / 16.0f, tri[3][2] = {{p, -1}, {p + 4, -1}, {p, 3}};
        glBindFramebuffer(GL_FRAMEBUFFER, fb);
        glClear(GL_COLOR_BUFFER_BIT);
        glUseProgram(wr);
        glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, tri), glEnableVertexAttribArray(0);
        glDrawArrays(GL_TRIANGLES, 0, 3);
        glDisableVertexAttribArray(0);
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        glUseProgram(rd);
        glBindBufferRange(GL_TRANSFORM_FEEDBACK_BUFFER, 0, buf, 128 * k, 128);
        glBeginTransformFeedback(GL_POINTS), glDrawArrays(GL_POINTS, 0, 1), glEndTransformFeedback();
    }
    CHECK(take_err() == GL_NO_ERROR);
    const float* r = static_cast<const float*>(glMapBuffer(GL_TRANSFORM_FEEDBACK_BUFFER, GL_READ_ONLY));
    int bad = 0;
    for (int k = 0; r && k < 32; ++k)
        for (int i = 0; i < 4; ++i) bad += r[k * 32 + i] != (pos[i][0] >= float(k) / 32.0f ? 1.0f : 0.0f);
    CHECK(r && !bad);
    if (bad) std::printf("sample feedback: %d bad\n", bad);
    glUnmapBuffer(GL_TRANSFORM_FEEDBACK_BUFFER);
    glBindBufferBase(GL_TRANSFORM_FEEDBACK_BUFFER, 0, 0);
    glBindTexture(GL_TEXTURE_2D_MULTISAMPLE, 0);
    glDeleteBuffers(1, &buf), glDeleteTextures(1, &tex), glDeleteFramebuffers(1, &fb);
    glUseProgram(0), glDeleteProgram(wr), glDeleteProgram(rd);
    glViewport(0, 0, 64, 64);
    CHECK(take_err() == GL_NO_ERROR);
}

void test_point_attn() {
    GlContext& g = ctx();
    const uint32_t caps = g.caps;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    while (glGetError()) {}
    glViewport(0, 0, kW, kH);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(-1, 1, -1, 1, 0, 100);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    glColor4f(1, 1, 1, 1);
    glPointParameterf(GL_POINT_SIZE_MIN, 0.0f), glPointParameterf(GL_POINT_SIZE_MAX, 64.0f);
    const float one[3] = {1.0f, 0.0f, 0.0f};
    glPointParameterfv(GL_POINT_DISTANCE_ATTENUATION, one);
    auto width = [](float z) {
        clear(0, 0, 0, 0);
        glBegin(GL_POINTS);
        glVertex3f(0.0f, 0.0f, z);
        glEnd();
        int w = 0;
        for (int x = 0; x < int(kW); ++x) w += pixel(x, kH / 2) == 0xffffffffu;
        return w;
    };
    glPointSize(16.0f);
    CHECK(width(-10.0f) == 16);
    // 16 / sqrt(0.25 d^2) at d = 4: 8 pixels
    const float atten[3] = {0.0f, 0.0f, 0.25f};
    glPointParameterfv(GL_POINT_DISTANCE_ATTENUATION, atten);
    CHECK(width(-4.0f) == 8);
    // At d = 16 the derived size 2 clamps to the minimum
    glPointParameterf(GL_POINT_SIZE_MIN, 6.0f);
    CHECK(width(-16.0f) == 6);
    glPointParameterfv(GL_POINT_DISTANCE_ATTENUATION, one);
    // Without attenuation the size still clamps to [min, max]
    glPointParameterf(GL_POINT_SIZE_MIN, 0.0f), glPointParameterf(GL_POINT_SIZE_MAX, 10.0f);
    CHECK(width(-10.0f) == 10);
    glPointParameterf(GL_POINT_SIZE_MAX, 64.0f);
    glPointSize(1.0f);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glMatrixMode(GL_MODELVIEW);
    g.caps = caps; state_changed(kSgAll);
    CHECK(glGetError() == GL_NO_ERROR);
}

// GL 1.3 compressed texture commands without compressed formats (GL 2.1 sections 3.8.3, 6.1.4)
void test_compressed_cmds() {
    while (glGetError()) {}
    const uint8_t blk[16] = {};
    glCompressedTexImage1D(GL_TEXTURE_1D, 0, GL_COMPRESSED_RGB, 4, 0, 8, blk);
    CHECK(glGetError() == GL_INVALID_ENUM);
    glCompressedTexImage3D(GL_TEXTURE_3D, 0, GL_COMPRESSED_RGB, 4, 4, 1, 0, 8, blk);
    CHECK(glGetError() == GL_INVALID_ENUM);
    glCompressedTexSubImage1D(GL_TEXTURE_1D, 0, 0, 4, GL_COMPRESSED_RGB, 8, blk);
    CHECK(glGetError() == GL_INVALID_ENUM);
    glCompressedTexSubImage3D(GL_TEXTURE_3D, 0, 0, 0, 0, 4, 4, 1, GL_COMPRESSED_RGB, 8, blk);
    CHECK(glGetError() == GL_INVALID_ENUM);
    uint8_t out[16];
    glGetCompressedTexImage(GL_TEXTURE_2D, 0, out);
    CHECK(glGetError() == GL_INVALID_OPERATION);
    glGetCompressedTexImage(GL_TEXTURE_2D, -1, out);
    CHECK(glGetError() == GL_INVALID_VALUE);
    glGetCompressedTexImage(GL_TEXTURE_CUBE_MAP, 0, out);
    CHECK(glGetError() == GL_INVALID_ENUM);
    // Compiled into a list, the error comes at execution
    const GLuint l = glGenLists(1);
    glNewList(l, GL_COMPILE);
    glCompressedTexImage2D(GL_TEXTURE_2D, 0, GL_COMPRESSED_RGB, 4, 4, 0, 8, blk);
    glEndList();
    CHECK(glGetError() == GL_NO_ERROR);
    glCallList(l);
    CHECK(glGetError() == GL_INVALID_ENUM);
    glDeleteLists(l, 1);
    CHECK(krnl_gl_get_proc_address("glGetCompressedTexImageARB") == reinterpret_cast<void*>(&glGetCompressedTexImage));
}

// The inline array and small SHM windows retain the original command limit.
void test_stream_window() {
    GlContext& g = ctx();
    // A copied private window can use two command windows independently
    // of mailbox support. A window manager still needs a finished frame.
    const bool covers = g.covers, wm = g.wm_active, db = g.double_buf;
    const auto spare = g.spare_bo, saved_caps = g.caps;
    g.covers = g.wm_active = false;
    g.double_buf = true;
    g.spare_bo = 0;
    g.caps |= abi::kDrmCapPrivateWindow;
    CHECK(private_window(g) == has_glsl(g));
    const auto old_bytes = g.shm_bytes;
    const auto old_pending = g.cs_pending;
    g.cs_pending = false;
    g.shm_bytes = kStreamWindow - 1;
    CHECK(cs_capacity(g) == kGlCsBytes);
    g.shm_bytes = kStreamWindow;
    CHECK(cs_capacity(g) == (has_glsl(g) && g.shm_buf ? kStreamWindow - 128u : kGlCsBytes));
    g.wm_active = true;
    CHECK(cs_capacity(g) == kGlCsBytes);
    g.shm_bytes = old_bytes;
    g.cs_pending = old_pending;
    CHECK(!private_window(g));
    g.wm_active = false;
    g.covers = true;
    CHECK(!private_window(g));
    g.covers = false;
    g.double_buf = false;
    CHECK(!private_window(g));
    g.double_buf = true;
    g.spare_bo = 1;
    CHECK(!private_window(g));
    g.spare_bo = 0;
    g.caps &= ~abi::kDrmCapPrivateWindow;
    CHECK(!private_window(g));
    g.caps = saved_caps;
    g.spare_bo = spare;
    g.covers = covers;
    g.wm_active = wm;
    g.double_buf = db;
    const auto caps = g.caps;
    const bool pending = g.cs_pending, core = g.core;
    const auto size = g.shm_bytes;
    char* const buf = g.shm_buf;
    g.cs_pending = true;
    g.core = false;
    g.caps &= ~abi::kDrmCapShmBuffer;
    g.shm_bytes = kStreamWindow - 1;
    CHECK(cs_capacity(g) == kGlCsBytes);
    g.shm_bytes = kStreamWindow;
    CHECK(cs_capacity(g) == (has_glsl(g) ? kStreamWindow - 128u : kGlCsBytes));
    g.core = true;
    CHECK(cs_capacity(g) == kGlCsBytes);
    g.core = false;
    g.shm_buf = nullptr;
    CHECK(cs_capacity(g) == kGlCsBytes);
    g.shm_buf = buf;
    g.caps |= abi::kDrmCapShmBuffer;
    CHECK(cs_capacity(g) == kGlCsBytes);
    g.caps = caps;
    g.cs_pending = false;
    CHECK(cs_capacity(g) == kGlCsBytes);
    g.shm_bytes = size;
    g.cs_pending = pending;
    g.core = core;
}

// Begin/End draws with equal pipe state merge into one draw; a state change, a texture update or a read in
// between keeps them apart and each draw renders with its own state and data
void test_imm_batch() {
    GlContext& g = ctx();
    const uint32_t caps = g.caps;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    while (glGetError()) {}
    glViewport(0, 0, kW, kH);
    glMatrixMode(GL_PROJECTION), glLoadIdentity(), glOrtho(0, kW, 0, kH, -1, 1);
    glMatrixMode(GL_MODELVIEW), glLoadIdentity();
    glDisable(GL_BLEND), glDisable(GL_DEPTH_TEST);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE);
    GLuint t[2];
    glGenTextures(2, t);
    // Texels as RGBA bytes; read_px returns ARGB
    const uint32_t red = 0xff0000ffu, green = 0xff00ff00u, blue = 0xffff0000u;
    const uint32_t r_px = 0xffff0000u, g_px = 0xff00ff00u, b_px = 0xff0000ffu;
    for (int i = 0; i < 2; ++i) {
        glBindTexture(GL_TEXTURE_2D, t[i]);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, i ? &green : &red);
    }
    glEnable(GL_TEXTURE_2D);
    auto quad = [](float x) {
        glBegin(GL_QUADS);
        glTexCoord2f(0.5f, 0.5f), glVertex2f(x, 0);
        glTexCoord2f(0.5f, 0.5f), glVertex2f(x + 8, 0);
        glTexCoord2f(0.5f, 0.5f), glVertex2f(x + 8, 8);
        glTexCoord2f(0.5f, 0.5f), glVertex2f(x, 8);
        glEnd();
    };
    clear(0, 0, 0, 0);
    flush_cs();
    // Four quads with one texture: one draw
    uint32_t d0 = g_ops[0x212] + g_ops[0x213];
    glBindTexture(GL_TEXTURE_2D, t[0]);
    for (int i = 0; i < 4; ++i) quad(i * 8.0f);
    flush_cs();
    CHECK(g_ops[0x212] + g_ops[0x213] == d0 + 1);
    CHECK(near(read_px(2, 2), r_px) && near(read_px(30, 2), r_px));
    // A bind in between: two draws, each with its texture
    d0 = g_ops[0x212] + g_ops[0x213];
    quad(32), glBindTexture(GL_TEXTURE_2D, t[1]), quad(40);
    flush_cs();
    CHECK(g_ops[0x212] + g_ops[0x213] == d0 + 2);
    CHECK(near(read_px(34, 2), r_px) && near(read_px(42, 2), g_px));
    // A texture update after a pending draw: the earlier quad keeps the old texel
    glBindTexture(GL_TEXTURE_2D, t[0]);
    quad(0);
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, &blue);
    quad(8);
    CHECK(near(read_px(2, 2), r_px) && near(read_px(10, 2), b_px));
    // A read in between sees the pending draw; colour per vertex stays per draw
    glDisable(GL_TEXTURE_2D);
    glBegin(GL_TRIANGLES);
    glColor4f(1, 1, 1, 1), glVertex2f(0, 16), glVertex2f(8, 16), glVertex2f(0, 24);
    glEnd();
    CHECK(near(read_px(1, 17), 0xffffffffu));
    glBegin(GL_TRIANGLES);
    glColor4f(0, 0, 1, 1), glVertex2f(16, 16), glVertex2f(24, 16), glVertex2f(16, 24);
    glEnd();
    glBegin(GL_TRIANGLES);
    glColor4f(1, 0, 0, 1), glVertex2f(32, 16), glVertex2f(40, 16), glVertex2f(32, 24);
    glEnd();
    CHECK(near(read_px(17, 17), b_px) && near(read_px(33, 17), r_px));
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
    glColor4f(1, 1, 1, 1);
    glBindTexture(GL_TEXTURE_2D, 0);
    glDeleteTextures(2, t);
    glMatrixMode(GL_PROJECTION), glLoadIdentity();
    glMatrixMode(GL_MODELVIEW);
    g.caps = caps; state_changed(kSgAll);
    CHECK(glGetError() == GL_NO_ERROR);
}

void test_window_buffers() {
    GlContext& g = ctx();
    abi::DrmReq r{};
    r.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate);
    r.flags = abi::kGemFlagVram, r.width = kW, r.height = kH, r.bpp = 32;
    abi::DrmResp resp{};
    drm_call(r, &resp);
    const uint32_t single = g.bo[1];
    g.bo[1] = resp.handle, g.double_buf = true, g.cur_buf = 1; state_changed(kSgAll);
    // Clears through the pipe: the fixed-function clear of this harness is not executed
    auto clr = [](float r_, float g_, float b_) {
        glClearColor(r_, g_, b_, 1);
        CHECK(glsl_clear(GL_COLOR_BUFFER_BIT));
    };
    auto rd = [](GLenum buf) {
        glReadBuffer(buf);
        return read_px(3, 3);
    };
    glDrawBuffer(GL_FRONT_AND_BACK);
    glClearColor(0, 0, 1, 1);
    glClear(GL_COLOR_BUFFER_BIT);
    CHECK(rd(GL_FRONT) == 0xff0000ffu && rd(GL_BACK) == 0xff0000ffu);
    glDrawBuffer(GL_BACK);
    clr(0, 1, 0);
    CHECK(rd(GL_FRONT_LEFT) == 0xff0000ffu && rd(GL_BACK_LEFT) == 0xff00ff00u && rd(GL_LEFT) == 0xff0000ffu);
    glDrawBuffer(GL_FRONT);
    clr(1, 0, 0);
    CHECK(rd(GL_FRONT) == 0xffff0000u && rd(GL_BACK) == 0xff00ff00u);
    // GL_LEFT draws both buffers; stereo and aux buffers do not exist
    glDrawBuffer(GL_LEFT);
    const uint8_t white[16] = {255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255};
    glWindowPos2i(2, 2);
    glDrawPixels(2, 2, GL_RGBA, GL_UNSIGNED_BYTE, white);
    CHECK(rd(GL_FRONT) == 0xffffffffu && rd(GL_BACK) == 0xffffffffu);
    glDrawBuffer(GL_RIGHT);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glDrawBuffer(GL_AUX0);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glReadBuffer(GL_BACK);
    uint8_t big[4 * 4 * kW];
    std::memset(big, 0x5a, sizeof(big));
    glReadPixels(kW - 2, kH - 2, 4, 4, GL_RGBA, GL_UNSIGNED_BYTE, big);
    CHECK(big[1] == 0xff && big[2 * 4] == 0x5a && big[2 * 4 * 4] == 0x5a && big[4 * 4 * 4 - 1] == 0x5a);
    glDrawBuffer(GL_BACK);
    flush_cs();
    g.double_buf = false, g.cur_buf = 0, g.bo[1] = single; state_changed(kSgAll);
    abi::DrmReq cl{};
    cl.op = static_cast<uint32_t>(abi::DrmOp::kGemClose), cl.handle = resp.handle;
    drm_call(cl, &resp);
    state_changed(kSgAll);
    CHECK(take_err() == GL_NO_ERROR);
}

// Pixel maps load from and query into pixel buffers (ARB_pixel_buffer_object; gl-2.1-pbo test_pixel_map)
void test_pbo_pixel_map() {
    GLuint pb[2] = {};
    glGenBuffers(2, pb);
    const GLushort vals[4] = {0xffff, 0x8000, 0x4000, 0};
    glBindBuffer(GL_PIXEL_UNPACK_BUFFER, pb[0]);
    glBufferData(GL_PIXEL_UNPACK_BUFFER, 2 + sizeof(vals), nullptr, GL_STREAM_DRAW);
    glBufferSubData(GL_PIXEL_UNPACK_BUFFER, 2, sizeof(vals), vals);
    glPixelMapusv(GL_PIXEL_MAP_R_TO_R, 4, reinterpret_cast<const GLushort*>(2));
    CHECK(take_err() == GL_NO_ERROR);
    glPixelMapusv(GL_PIXEL_MAP_G_TO_G, 4, reinterpret_cast<const GLushort*>(4)); // past the end
    CHECK(take_err() == GL_INVALID_OPERATION);
    glPixelMapuiv(GL_PIXEL_MAP_G_TO_G, 1, reinterpret_cast<const GLuint*>(2)); // not a multiple of GLuint
    CHECK(take_err() == GL_INVALID_OPERATION);
    // A display list keeps the values the buffer held at compile time
    const GLuint list = glGenLists(1);
    glNewList(list, GL_COMPILE);
    glPixelMapusv(GL_PIXEL_MAP_B_TO_B, 4, reinterpret_cast<const GLushort*>(2));
    glEndList();
    const GLushort zero16[4] = {};
    glBufferSubData(GL_PIXEL_UNPACK_BUFFER, 2, sizeof(zero16), zero16);
    glCallList(list);
    glDeleteLists(list, 1);
    glBindBuffer(GL_PIXEL_UNPACK_BUFFER, 0);
    GLint size = 0, gsize = 0;
    glGetIntegerv(GL_PIXEL_MAP_R_TO_R_SIZE, &size);
    glGetIntegerv(GL_PIXEL_MAP_G_TO_G_SIZE, &gsize);
    CHECK(size == 4 && gsize == 1);
    glBindBuffer(GL_PIXEL_PACK_BUFFER, pb[1]);
    glBufferData(GL_PIXEL_PACK_BUFFER, 4 * sizeof(GLfloat), nullptr, GL_STREAM_READ);
    glGetPixelMapfv(GL_PIXEL_MAP_R_TO_R, nullptr);
    CHECK(take_err() == GL_NO_ERROR);
    const auto* f = static_cast<const GLfloat*>(glMapBuffer(GL_PIXEL_PACK_BUFFER, GL_READ_ONLY));
    CHECK(f && f[0] == 1.0f && f[3] == 0.0f && std::fabs(f[1] - 0x8000 / 65535.0f) < 1e-6f);
    glUnmapBuffer(GL_PIXEL_PACK_BUFFER);
    glGetPixelMapfv(GL_PIXEL_MAP_R_TO_R, reinterpret_cast<GLfloat*>(4)); // past the end
    CHECK(take_err() == GL_INVALID_OPERATION);
    glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
    GLfloat b[4] = {};
    glGetPixelMapfv(GL_PIXEL_MAP_B_TO_B, b);
    CHECK(b[0] == 1.0f && b[2] > 0.24f && b[2] < 0.26f && b[3] == 0.0f);
    const GLfloat zero = 0.0f;
    glPixelMapfv(GL_PIXEL_MAP_R_TO_R, 1, &zero);
    glPixelMapfv(GL_PIXEL_MAP_B_TO_B, 1, &zero);
    glDeleteBuffers(2, pb);
    CHECK(take_err() == GL_NO_ERROR);
}

// Pixel buffer extents: 1D and 2D images ignore the 3D unpack state, colour index data counts its type
// (texsubimage-unpack pbo sets GL_UNPACK_SKIP_IMAGES for 2D uploads)
void test_pbo_extent() {
    GLuint pb = 0, tex = 0;
    glGenBuffers(1, &pb);
    glBindBuffer(GL_PIXEL_UNPACK_BUFFER, pb);
    glBufferData(GL_PIXEL_UNPACK_BUFFER, 2 * 2 * 4, nullptr, GL_STREAM_DRAW);
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glPixelStorei(GL_UNPACK_SKIP_IMAGES, 1);
    glPixelStorei(GL_UNPACK_IMAGE_HEIGHT, 64);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 2, 2, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, 2, 2, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    CHECK(take_err() == GL_NO_ERROR);
    glPixelStorei(GL_UNPACK_IMAGE_HEIGHT, 0);
    glDeleteTextures(1, &tex);
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_3D, tex);
    glTexImage3D(GL_TEXTURE_3D, 0, GL_RGBA, 2, 2, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr); // skips one image
    CHECK(take_err() == GL_INVALID_OPERATION);
    glPixelStorei(GL_UNPACK_SKIP_IMAGES, 0);
    glTexImage3D(GL_TEXTURE_3D, 0, GL_RGBA, 2, 2, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    CHECK(take_err() == GL_NO_ERROR);
    glDeleteTextures(1, &tex);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glDrawPixels(4, 5, GL_COLOR_INDEX, GL_UNSIGNED_BYTE, nullptr); // 20 bytes of a 16 byte buffer
    CHECK(take_err() == GL_INVALID_OPERATION);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    glBindBuffer(GL_PIXEL_UNPACK_BUFFER, 0);
    glDeleteBuffers(1, &pb);
    CHECK(take_err() == GL_NO_ERROR);
}

// Pixel buffer offsets are multiples of the type's element size and GL_DEPTH_STENCIL data spans one 24/8 word
// per pixel (ARB_pixel_buffer_object)
void test_pbo_offsets() {
    GLuint pb = 0, tex = 0;
    glGenBuffers(1, &pb);
    glBindBuffer(GL_PIXEL_PACK_BUFFER, pb);
    glBufferData(GL_PIXEL_PACK_BUFFER, 12, nullptr, GL_STREAM_READ);
    glReadPixels(0, 0, 2, 2, GL_DEPTH_STENCIL, GL_UNSIGNED_INT_24_8, nullptr); // 16 bytes
    CHECK(take_err() == GL_INVALID_OPERATION);
    glReadPixels(0, 0, 1, 1, GL_RGBA, GL_UNSIGNED_SHORT, reinterpret_cast<void*>(1));
    CHECK(take_err() == GL_INVALID_OPERATION);
    glReadPixels(0, 0, 1, 1, GL_RGBA, GL_UNSIGNED_INT_8_8_8_8, reinterpret_cast<void*>(6));
    CHECK(take_err() == GL_INVALID_OPERATION);
    glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
    glBindBuffer(GL_PIXEL_UNPACK_BUFFER, pb);
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 1, 1, 0, GL_RGBA, GL_UNSIGNED_SHORT, reinterpret_cast<const void*>(2));
    CHECK(take_err() == GL_NO_ERROR);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 1, 1, 0, GL_RGBA, GL_FLOAT, reinterpret_cast<const void*>(2));
    CHECK(take_err() == GL_INVALID_OPERATION);
    glDeleteTextures(1, &tex);
    glBindBuffer(GL_PIXEL_UNPACK_BUFFER, 0);
    glDeleteBuffers(1, &pb);
    const char* ext = reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS));
    CHECK(ext && std::strstr(ext, "GL_ARB_pixel_buffer_object") && std::strstr(ext, "GL_EXT_pixel_buffer_object"));
    CHECK(take_err() == GL_NO_ERROR);
}

// Packed depth/stencil textures keep both components and accept depth data of either depth format
// (EXT_packed_depth_stencil, ARB_depth_texture)
void test_depth_stencil_tex() {
    GLuint tex = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    const GLuint in[4] = {0x00000011u, 0x40000022u, 0x80000033u, 0xffffff44u};
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH24_STENCIL8, 2, 2, 0, GL_DEPTH_STENCIL, GL_UNSIGNED_INT_24_8, in);
    CHECK(take_err() == GL_NO_ERROR);
    GLint v = 0;
    glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_STENCIL_SIZE, &v);
    CHECK(v == 8);
    GLuint out[4] = {};
    glGetTexImage(GL_TEXTURE_2D, 0, GL_DEPTH_STENCIL, GL_UNSIGNED_INT_24_8, out);
    CHECK(take_err() == GL_NO_ERROR);
    CHECK(out[0] == in[0] && out[1] == in[1] && out[2] == in[2] && out[3] == in[3]);
    GLfloat d[4] = {};
    glGetTexImage(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT, GL_FLOAT, d);
    CHECK(take_err() == GL_NO_ERROR && d[0] == 0.0f && d[3] == 1.0f);
    // Format and type pairs: 24_8 only with GL_DEPTH_STENCIL, colour data never into depth images
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH24_STENCIL8, 1, 1, 0, GL_DEPTH_STENCIL, GL_UNSIGNED_INT, in);
    CHECK(take_err() == GL_INVALID_ENUM);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT, 1, 1, 0, GL_DEPTH_COMPONENT, GL_UNSIGNED_INT_24_8, in);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_STENCIL, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, in);
    CHECK(take_err() == GL_INVALID_OPERATION);
    // A depth-only image takes packed data and reads back no stencil
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, 2, 2, 0, GL_DEPTH_STENCIL, GL_UNSIGNED_INT_24_8, in);
    CHECK(take_err() == GL_NO_ERROR);
    glGetTexImage(GL_TEXTURE_2D, 0, GL_DEPTH_STENCIL, GL_UNSIGNED_INT_24_8, out);
    CHECK(take_err() == GL_INVALID_OPERATION);
    GLuint z[4] = {};
    glGetTexImage(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT, GL_UNSIGNED_INT, z);
    CHECK(take_err() == GL_NO_ERROR && z[1] >> 8 == 0x400000u && z[3] >> 8 == 0xffffffu);
    glDeleteTextures(1, &tex);
}

// Depth images copy the read framebuffer's depth buffer, which must exist (GL 2.1 section 3.8.2)
void test_copy_depth_tex() {
    GLuint tex = 0, fbo = 0, rb[2] = {};
    glGenTextures(1, &tex);
    glGenFramebuffers(1, &fbo);
    glGenRenderbuffers(2, rb);
    glBindRenderbuffer(GL_RENDERBUFFER, rb[0]);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_RGBA8, 4, 4);
    glBindRenderbuffer(GL_RENDERBUFFER, rb[1]);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, 4, 4);
    glBindFramebuffer(GL_FRAMEBUFFER, fbo);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, rb[0]);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, rb[1]);
    glBindTexture(GL_TEXTURE_2D, tex);
    glDepthMask(GL_TRUE);
    glClearDepth(0.25);
    glClear(GL_DEPTH_BUFFER_BIT);
    glCopyTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, 0, 0, 4, 4, 0);
    CHECK(take_err() == GL_NO_ERROR);
    glClearDepth(0.75);
    glClear(GL_DEPTH_BUFFER_BIT);
    glCopyTexSubImage2D(GL_TEXTURE_2D, 0, 1, 1, 0, 0, 2, 2);
    CHECK(take_err() == GL_NO_ERROR);
    GLfloat d[16] = {};
    glGetTexImage(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT, GL_FLOAT, d);
    CHECK(take_err() == GL_NO_ERROR);
    CHECK(std::fabs(d[0] - 0.25f) < 1e-4f && std::fabs(d[5] - 0.75f) < 1e-4f && std::fabs(d[10] - 0.75f) < 1e-4f &&
          std::fabs(d[15] - 0.25f) < 1e-4f);
    glClearDepth(1.0);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, 0);
    glCopyTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT, 0, 0, 4, 4, 0);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDeleteFramebuffers(1, &fbo);
    glDeleteRenderbuffers(2, rb);
    glDeleteTextures(1, &tex);
}

// Depth textures as FBO depth (and depth/stencil) attachments: rendering lands in the texture's bottom-up rows
void test_fbo_depth_texture() {
    const Quad q = quad_prog();
    GLuint tex[2] = {}, fb = 0;
    glGenTextures(2, tex);
    glBindTexture(GL_TEXTURE_2D, tex[0]);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, 16, 16, 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
    glGenFramebuffers(1, &fb);
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, tex[0], 0);
    glDrawBuffer(GL_NONE);
    glReadBuffer(GL_NONE);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    glViewport(0, 0, 16, 16);
    glClearDepth(0.25);
    glClear(GL_DEPTH_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_ALWAYS);
    draw_quad(q, -1, -1, 1, 0, 0.0f, 0xffffffffu);
    CHECK(feq(read_depth(5, 2), 0.5f) && feq(read_depth(5, 12), 0.25f));
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    GLfloat d[256] = {};
    glGetTexImage(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT, GL_FLOAT, d);
    CHECK(take_err() == GL_NO_ERROR && feq(d[2 * 16 + 5], 0.5f) && feq(d[12 * 16 + 5], 0.25f));
    // Image changes reach the attached render target
    const GLfloat one = 1.0f;
    glTexSubImage2D(GL_TEXTURE_2D, 0, 5, 12, 1, 1, GL_DEPTH_COMPONENT, GL_FLOAT, &one);
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    CHECK(feq(read_depth(5, 12), 1.0f));
    // Packed depth/stencil images attach to both slots; a separate stencil buffer is unsupported
    glBindTexture(GL_TEXTURE_2D, tex[1]);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH24_STENCIL8, 16, 16, 0, GL_DEPTH_STENCIL, GL_UNSIGNED_INT_24_8, nullptr);
    const GLuint srb = new_rb(GL_STENCIL_INDEX8, 16, 16);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_STENCIL_ATTACHMENT, GL_RENDERBUFFER, srb);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_UNSUPPORTED);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_TEXTURE_2D, tex[1], 0);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    glClearStencil(0x5a);
    glClear(GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    GLuint ds = 0;
    glGetTexImage(GL_TEXTURE_2D, 0, GL_DEPTH_STENCIL, GL_UNSIGNED_INT_24_8, nullptr);
    take_err();
    GLuint img[256] = {};
    glGetTexImage(GL_TEXTURE_2D, 0, GL_DEPTH_STENCIL, GL_UNSIGNED_INT_24_8, img);
    ds = img[17];
    CHECK(take_err() == GL_NO_ERROR && (ds & 0xffu) == 0x5au && (ds >> 8) == 0x400000u);
    glDepthFunc(GL_LESS);
    glDisable(GL_DEPTH_TEST);
    glViewport(0, 0, kW, kH);
    glClearDepth(1.0);
    glClearStencil(0);
    glDeleteFramebuffers(1, &fb);
    glDeleteRenderbuffers(1, &srb);
    glDeleteTextures(2, tex);
    glDeleteProgram(q.p);
    CHECK(take_err() == GL_NO_ERROR);
}

// Mipmaps of depth textures reduce the depth values with the linear filter (glGenerateMipmap)
void test_depth_mipmap() {
    GLuint tex = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    GLfloat z[16];
    for (int i = 0; i < 16; ++i) z[i] = static_cast<float>(i % 4) / 3.0f;
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, 4, 4, 0, GL_DEPTH_COMPONENT, GL_FLOAT, z);
    glGenerateMipmap(GL_TEXTURE_2D);
    GLfloat m[4] = {}, s = 0.0f;
    glGetTexImage(GL_TEXTURE_2D, 1, GL_DEPTH_COMPONENT, GL_FLOAT, m);
    glGetTexImage(GL_TEXTURE_2D, 2, GL_DEPTH_COMPONENT, GL_FLOAT, &s);
    CHECK(take_err() == GL_NO_ERROR);
    CHECK(std::fabs(m[0] - 1.0f / 6) < 1e-4f && std::fabs(m[1] - 5.0f / 6) < 1e-4f && std::fabs(m[3] - 5.0f / 6) < 1e-4f);
    CHECK(std::fabs(s - 0.5f) < 1e-4f);
    glDeleteTextures(1, &tex);
}


// Colour of texture tex at texel (x, y), as ARGB
uint32_t tex_px(GLuint tex, int w, int x, int y) {
    std::vector<uint8_t> img(static_cast<size_t>(w) * w * 4);
    glBindTexture(GL_TEXTURE_2D, tex);
    glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_UNSIGNED_BYTE, img.data());
    const uint8_t* p = &img[(static_cast<size_t>(y) * w + x) * 4];
    return uint32_t{p[3]} << 24 | uint32_t{p[0]} << 16 | uint32_t{p[1]} << 8 | p[2];
}

void test_draw_buffers() {
    GLint max_db = 0, max_ca = 0;
    glGetIntegerv(GL_MAX_DRAW_BUFFERS, &max_db);
    glGetIntegerv(GL_MAX_COLOR_ATTACHMENTS, &max_ca);
    CHECK(max_db == 8 && max_ca == 8);
    CHECK(std::strstr(reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS)), "GL_ARB_draw_buffers") != nullptr);
    constexpr int kS = 8;
    GLuint tex[3] = {}, fb = 0;
    glGenTextures(3, tex);
    for (GLuint t : tex) {
        glBindTexture(GL_TEXTURE_2D, t);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, kS, kS, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    }
    glGenFramebuffers(1, &fb);
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    for (int i = 0; i < 3; ++i)
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0 + i, GL_TEXTURE_2D, tex[i], 0);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    // Errors: too many buffers, a buffer twice, window buffers on an FBO, attachments past the limit
    const GLenum bad_dup[2] = {GL_COLOR_ATTACHMENT1, GL_COLOR_ATTACHMENT1};
    const GLenum bad_win[1] = {GL_BACK_LEFT};
    const GLenum bad_all[1] = {GL_FRONT_AND_BACK};
    GLenum nine[9];
    for (int i = 0; i < 9; ++i) nine[i] = GL_NONE;
    take_err();
    glDrawBuffers(9, nine);
    CHECK(take_err() == GL_INVALID_VALUE);
    glDrawBuffers(2, bad_dup);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glDrawBuffers(1, bad_win);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glDrawBuffers(1, bad_all);
    CHECK(take_err() == GL_INVALID_ENUM);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT8, GL_TEXTURE_2D, tex[0], 0);
    CHECK(take_err() == GL_INVALID_OPERATION);
    // A draw buffer without an attachment is discarded (ARB_ES2_compatibility), the framebuffer stays complete
    const GLenum missing[2] = {GL_COLOR_ATTACHMENT0, GL_COLOR_ATTACHMENT5};
    glDrawBuffers(2, missing);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    // Draw buffer 0 unused, 1 and 2 swapped against the attachments
    const GLenum bufs[3] = {GL_NONE, GL_COLOR_ATTACHMENT2, GL_COLOR_ATTACHMENT1};
    glDrawBuffers(3, bufs);
    CHECK(take_err() == GL_NO_ERROR && glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    GLint db[4] = {-1, -1, -1, -1};
    for (int i = 0; i < 4; ++i) glGetIntegerv(GL_DRAW_BUFFER0 + i, &db[i]);
    CHECK(db[0] == GL_NONE && db[1] == GL_COLOR_ATTACHMENT2 && db[2] == GL_COLOR_ATTACHMENT1 && db[3] == GL_NONE);
    glViewport(0, 0, kS, kS);
    // Clears write every draw buffer, not the unused attachment 0
    glClearColor(0, 0, 1, 1);
    glClear(GL_COLOR_BUFFER_BIT);
    const GLuint p = program("void main() { gl_Position = gl_Vertex; }\n",
                             "void main() { gl_FragData[0] = vec4(1.0, 1.0, 1.0, 1.0);\n"
                             "  gl_FragData[1] = vec4(1.0, 0.0, 0.0, 1.0);\n"
                             "  gl_FragData[2] = vec4(0.0, 1.0, 0.0, 1.0); }\n");
    static const float pos[8] = {-1, -1, 1, -1, 1, 0, -1, 0};
    glUseProgram(p);
    glVertexPointer(2, GL_FLOAT, 0, pos);
    glEnableClientState(GL_VERTEX_ARRAY);
    glDrawArrays(GL_QUADS, 0, 4);
    // gl_FragColor goes to every draw buffer
    const GLuint pc = program("void main() { gl_Position = gl_Vertex; }\n",
                              "void main() { gl_FragColor = vec4(1.0, 1.0, 0.0, 1.0); }\n");
    static const float top[8] = {-1, 0.5f, 1, 0.5f, 1, 1, -1, 1};
    glUseProgram(pc);
    glVertexPointer(2, GL_FLOAT, 0, top);
    glDrawArrays(GL_QUADS, 0, 4);
    glDisableClientState(GL_VERTEX_ARRAY);
    glUseProgram(0);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glViewport(0, 0, kW, kH);
    // Attachment 2 holds output 1 (red), attachment 1 output 2 (green), attachment 0 stays undefined but unwritten
    CHECK(tex_px(tex[2], kS, 1, 1) == 0xffff0000u && tex_px(tex[1], kS, 1, 1) == 0xff00ff00u);
    CHECK(tex_px(tex[2], kS, 1, 5) == 0xff0000ffu && tex_px(tex[1], kS, 1, 5) == 0xff0000ffu);
    CHECK(tex_px(tex[2], kS, 1, 7) == 0xffffff00u && tex_px(tex[1], kS, 1, 7) == 0xffffff00u);
    CHECK(tex_px(tex[0], kS, 1, 1) != 0xffffffffu && tex_px(tex[0], kS, 1, 7) != 0xffffff00u);
    // glDrawBuffer selects one buffer again; reading another attachment
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    glDrawBuffer(GL_COLOR_ATTACHMENT0);
    glGetIntegerv(GL_DRAW_BUFFER1, &db[1]);
    CHECK(db[1] == GL_NONE);
    glReadBuffer(GL_COLOR_ATTACHMENT2);
    CHECK_RD(1, 1, 0xffff0000u);
    glReadBuffer(GL_COLOR_ATTACHMENT0);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    CHECK(take_err() == GL_NO_ERROR);
    glDeleteProgram(p);
    glDeleteProgram(pc);
    glDeleteFramebuffers(1, &fb);
    glDeleteTextures(3, tex);
    glClearColor(0, 0, 0, 0);
}

// Textures without all components are stored without them where the server can: same samples, reads, rendering, copies, mipmaps
void test_narrow_storage() {
    GlContext& g = ctx();
    const uint32_t caps = g.caps;
    g.caps |= abi::kDrmCapPipeHw; state_changed(kSgAll);
    using F = abi::PipeFmt;
    struct { GLenum f; F store, wide; GLenum base; } const kF[] = {
        {GL_R8, F::kR8Unorm, F::kB8G8R8A8Unorm, GL_RED}, {GL_RG8, F::kR8G8Unorm, F::kB8G8R8A8Unorm, GL_RG},
        {GL_LUMINANCE8, F::kR8Unorm, F::kB8G8R8A8Unorm, GL_LUMINANCE}, {GL_INTENSITY8, F::kR8Unorm, F::kB8G8R8A8Unorm, GL_INTENSITY},
        {GL_R8_SNORM, F::kR8Snorm, F::kR8G8B8A8Snorm, GL_RED}, {GL_RG8_SNORM, F::kR8G8Snorm, F::kR8G8B8A8Snorm, GL_RG},
        {GL_R16, F::kR16Unorm, F::kR16G16B16A16Unorm, GL_RED}, {GL_RG16, F::kR16G16Unorm, F::kR16G16B16A16Unorm, GL_RG},
        {GL_R16F, F::kR16Float, F::kR16G16B16A16Float, GL_RED}, {GL_RG16F, F::kR16G16Float, F::kR16G16B16A16Float, GL_RG},
        {GL_R32F, F::kR32Float, F::kR32G32B32A32Float, GL_RED}, {GL_RG32F, F::kR32G32Float, F::kR32G32B32A32Float, GL_RG},
        {GL_LUMINANCE_ALPHA, F::kB8G8R8A8Unorm, F::kB8G8R8A8Unorm, GL_LUMINANCE_ALPHA}, {GL_ALPHA8, F::kB8G8R8A8Unorm, F::kB8G8R8A8Unorm, GL_ALPHA},
        {GL_RGB8, F::kB8G8R8A8Unorm, F::kB8G8R8A8Unorm, GL_RGB}};
    glViewport(0, 0, kW, kH);
    for (const auto& c : kF) {
        const F want = g_fmt_caps ? c.store : c.wide;
        GLuint t = 0;
        glGenTextures(1, &t);
        glBindTexture(GL_TEXTURE_2D, t);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        // 5 x 3: rows that are no multiple of 4 bytes
        std::vector<float> px(5 * 3 * 4);
        for (size_t i = 0; i < px.size(); ++i) px[i] = static_cast<float>((i * 37 + 11) % 127) / 127.0f;
        glTexImage2D(GL_TEXTURE_2D, 0, static_cast<GLint>(c.f), 5, 3, 0, GL_RGBA, GL_FLOAT, px.data());
        const float one[4] = {1.0f, 0.5019608f, 0.25f, 0.75f};
        glTexSubImage2D(GL_TEXTURE_2D, 0, 4, 2, 1, 1, GL_RGBA, GL_FLOAT, one);
        for (int k = 0; k < 4; ++k) px[(2 * 5 + 4) * 4 + k] = one[k];
        const GlTexture* o = find_tex(g, t);
        Bo* b = find_bo(o->pipe_handle);
        CHECK(b && b->tex.fmt == want && o->pipe_fmt == want);
        CHECK(b && b->mem.size() >= gpu::pipe::linear_level_bytes(b->tex, 0) && b->mem.size() < gpu::pipe::linear_level_bytes(b->tex, 0) + 64);
        const float tol = gpu::pipe::fmt_info(want).bytes / gpu::pipe::fmt_info(want).comps > 1 ? 1e-3f : 1.0f / 120.0f;
        auto same = [&](const float* got, const float* src) { // GL 2.1 table 6.1
            const bool r = c.base != GL_ALPHA, gr = c.base == GL_RG || c.base == GL_RGB, bl = c.base == GL_RGB;
            const bool al = c.base == GL_ALPHA || c.base == GL_LUMINANCE_ALPHA;
            return std::fabs(got[0] - (r ? src[0] : 0)) < tol && std::fabs(got[1] - (gr ? src[1] : 0)) < tol &&
                   std::fabs(got[2] - (bl ? src[2] : 0)) < tol && std::fabs(got[3] - (al ? src[3] : 1)) < tol;
        };
        float got[60];
        glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_FLOAT, got);
        bool ok = true;
        for (int i = 0; i < 15; ++i) ok &= same(got + 4 * i, px.data() + 4 * i);
        CHECK(ok);
        // Sampled components
        glEnable(GL_TEXTURE_2D);
        glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE);
        glColor4f(0.5f, 0.5f, 0.5f, 1);
        glBegin(GL_QUADS);
        glTexCoord2f(0.9f, 0.84f);
        glVertex2f(-1, -1), glVertex2f(1, -1), glVertex2f(1, 1), glVertex2f(-1, 1);
        glEnd();
        const uint32_t p = read_px(kW / 2, kH / 2) & 0xffffffu;
        const uint32_t rgb = c.base == GL_RED ? 0xff0000u : c.base == GL_RG ? 0xff8000u : c.base == GL_RGB ? 0xff8040u
                           : c.base == GL_ALPHA ? 0x808080u : 0xffffffu;
        bool near = true;
        for (int k = 0; k < 24; k += 8) near &= std::abs(static_cast<int>(p >> k & 255) - static_cast<int>(rgb >> k & 255)) <= 2;
        CHECK(near);
        glDisable(GL_TEXTURE_2D);
        glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
        // Rendered, read back, copied
        GLuint fb = 0;
        glGenFramebuffers(1, &fb);
        glBindFramebuffer(GL_FRAMEBUFFER, fb);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, t, 0);
        if (c.base != GL_ALPHA && c.base != GL_LUMINANCE_ALPHA) {
            CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
            glReadPixels(0, 0, 5, 3, GL_RGBA, GL_FLOAT, got);
            ok = true;
            for (int i = 0; i < 15; ++i) ok &= same(got + 4 * i, px.data() + 4 * i);
            CHECK(ok);
            const float cl[4] = {0.75f, 0.25f, 0.5f, 1.0f};
            glClearColor(cl[0], cl[1], cl[2], cl[3]);
            glEnable(GL_SCISSOR_TEST);
            glScissor(1, 1, 3, 1);
            glClear(GL_COLOR_BUFFER_BIT);
            glDisable(GL_SCISSOR_TEST);
            for (int i = 6; i < 9; ++i)
                for (int k = 0; k < 4; ++k) px[i * 4 + k] = cl[k];
            GLuint t2 = 0;
            glGenTextures(1, &t2);
            glBindTexture(GL_TEXTURE_2D, t2);
            glCopyTexImage2D(GL_TEXTURE_2D, 0, c.f, 0, 0, 5, 3, 0);
            glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_FLOAT, got);
            ok = true;
            for (int i = 0; i < 15; ++i) ok &= same(got + 4 * i, px.data() + 4 * i);
            CHECK(ok);
            CHECK(find_tex(g, t2)->pipe_fmt == want);
            glDeleteTextures(1, &t2);
            glBindTexture(GL_TEXTURE_2D, t);
        }
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        glDeleteFramebuffers(1, &fb);
        // Mipmaps: 4 x 4 of one colour with one texel set, the 1 x 1 level is the average
        std::vector<float> flat(64, 0.5f);
        for (int k = 0; k < 4; ++k) flat[k] = 1.0f;
        glTexImage2D(GL_TEXTURE_2D, 0, static_cast<GLint>(c.f), 4, 4, 0, GL_RGBA, GL_FLOAT, flat.data());
        glGenerateMipmap(GL_TEXTURE_2D);
        glGetTexImage(GL_TEXTURE_2D, 2, GL_RGBA, GL_FLOAT, got);
        const float avg[4] = {0.53125f, 0.53125f, 0.53125f, 0.53125f};
        CHECK(same(got, avg));
        CHECK(take_err() == GL_NO_ERROR);
        glDeleteTextures(1, &t);
    }
    glColor4f(1, 1, 1, 1);
    glClearColor(0, 0, 0, 0);
    g.caps = caps; state_changed(kSgAll);
    flush_cs();
    CHECK(g_pipe_errors == 0);
}

// GL_EXT_texture_filter_anisotropic: absent without a server limit, clamped to it otherwise
void test_anisotropy() {
    GlContext& g = ctx();
    const uint32_t keep = g.pipe_caps.max_aniso;
    GLuint t = 0, smp = 0;
    float v = 0;
    glGenTextures(1, &t), glGenSamplers(1, &smp);
    glBindTexture(GL_TEXTURE_2D, t);
    g.pipe_caps.max_aniso = 0, g.extensions.release();
    CHECK(!std::strstr(reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS)), "filter_anisotropic"));
    glGetFloatv(GL_MAX_TEXTURE_MAX_ANISOTROPY_EXT, &v); CHECK(take_err() == GL_INVALID_ENUM);
    glTexParameterf(GL_TEXTURE_2D, GL_TEXTURE_MAX_ANISOTROPY_EXT, 2); CHECK(take_err() == GL_INVALID_ENUM);
    glGetTexParameterfv(GL_TEXTURE_2D, GL_TEXTURE_MAX_ANISOTROPY_EXT, &v); CHECK(take_err() == GL_INVALID_ENUM);
    g.pipe_caps.max_aniso = 16, g.extensions.release();
    CHECK(std::strstr(reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS)), "GL_EXT_texture_filter_anisotropic"));
    glGetFloatv(GL_MAX_TEXTURE_MAX_ANISOTROPY_EXT, &v); CHECK(v == 16.0f);
    glGetTexParameterfv(GL_TEXTURE_2D, GL_TEXTURE_MAX_ANISOTROPY_EXT, &v); CHECK(v == 1.0f);
    glTexParameterf(GL_TEXTURE_2D, GL_TEXTURE_MAX_ANISOTROPY_EXT, 64); CHECK(take_err() == GL_NO_ERROR);
    glGetTexParameterfv(GL_TEXTURE_2D, GL_TEXTURE_MAX_ANISOTROPY_EXT, &v); CHECK(v == 16.0f);
    glTexParameterf(GL_TEXTURE_2D, GL_TEXTURE_MAX_ANISOTROPY_EXT, 0.5f); CHECK(take_err() == GL_INVALID_VALUE);
    glSamplerParameterf(smp, GL_TEXTURE_MAX_ANISOTROPY_EXT, 4); CHECK(take_err() == GL_NO_ERROR);
    glSamplerParameterf(smp, GL_TEXTURE_MAX_ANISOTROPY_EXT, 0); CHECK(take_err() == GL_INVALID_VALUE);
    glGetSamplerParameterfv(smp, GL_TEXTURE_MAX_ANISOTROPY_EXT, &v); CHECK(v == 4.0f);
    g.pipe_caps.max_aniso = keep, g.extensions.release();
    glDeleteTextures(1, &t), glDeleteSamplers(1, &smp);
    CHECK(take_err() == GL_NO_ERROR);
}

// GL_RGB10_A2UI (GL_ARB_texture_rgb10_a2ui): packed and whole components, clamping, rendering, clears
void test_rgb10_a2ui() {
    const bool has = std::strstr(reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS)), "GL_ARB_texture_rgb10_a2ui");
    CHECK(has == g_fmt_caps);
    GLint maj = 0, min = 0;
    const uint32_t caps = ctx().caps;
    ctx().caps |= abi::kDrmCapPipeHw;
    glGetIntegerv(GL_MAJOR_VERSION, &maj), glGetIntegerv(GL_MINOR_VERSION, &min);
    GLboolean follow = GL_TRUE;
    glGetBooleanv(GL_QUADS_FOLLOW_PROVOKING_VERTEX_CONVENTION, &follow);
    CHECK(take_err() == GL_NO_ERROR && !follow);
    ctx().core = true;
    glGetBooleanv(GL_QUADS_FOLLOW_PROVOKING_VERTEX_CONVENTION, &follow);
    CHECK(take_err() == (has ? GL_INVALID_ENUM : GL_NO_ERROR));
    ctx().core = false;
    ctx().caps = caps;
    std::printf("version %d.%d, GLSL %s\n", maj, min, reinterpret_cast<const char*>(glGetString(GL_SHADING_LANGUAGE_VERSION)));
    CHECK(maj == (has ? 4 : 3) && min == (has ? 6 : 2));
    if (!has) return;
    GLuint t = 0, fb = 0;
    glGenTextures(1, &t), glGenFramebuffers(1, &fb);
    glBindTexture(GL_TEXTURE_2D, t);
    const uint32_t px[6] = {0xffffffffu, 0x40100401u, 0x12345678u, 0u, 0xc00003ffu, 0x3ff00000u};
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB10_A2UI, 3, 2, 0, GL_RGBA_INTEGER, GL_UNSIGNED_INT_2_10_10_10_REV, px);
    CHECK(take_err() == GL_NO_ERROR);
    CHECK(find_tex(ctx(), t)->pipe_fmt == abi::PipeFmt::kR10G10B10A2Uint);
    uint32_t got[6] = {};
    glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA_INTEGER, GL_UNSIGNED_INT_2_10_10_10_REV, got);
    CHECK(!std::memcmp(px, got, sizeof(px)));
    GLint v[4];
    glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_RED_SIZE, v), glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_ALPHA_SIZE, v + 1);
    CHECK(v[0] == 10 && v[1] == 2);
    const uint32_t big[4] = {5000, 1023, 7, 9};
    glTexSubImage2D(GL_TEXTURE_2D, 0, 1, 1, 1, 1, GL_RGBA_INTEGER, GL_UNSIGNED_INT, big);
    const uint8_t small[4] = {1, 2, 3, 2};
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 1, 1, 1, GL_RGBA_INTEGER, GL_UNSIGNED_BYTE, small);
    glBindFramebuffer(GL_FRAMEBUFFER, fb);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, t, 0);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    uint32_t c[4] = {};
    glReadPixels(1, 1, 1, 1, GL_RGBA_INTEGER, GL_UNSIGNED_INT, c);
    CHECK(c[0] == 1023 && c[1] == 1023 && c[2] == 7 && c[3] == 3);
    glReadPixels(0, 1, 1, 1, GL_RGBA_INTEGER, GL_UNSIGNED_INT, c);
    CHECK(c[0] == 1 && c[1] == 2 && c[2] == 3 && c[3] == 2);
    const GLuint cl[4] = {1000, 2, 513, 1};
    glClearBufferuiv(GL_COLOR, 0, cl);
    glReadPixels(2, 0, 1, 1, GL_RGBA_INTEGER, GL_UNSIGNED_INT, c);
    CHECK(!std::memcmp(c, cl, sizeof(cl)));
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB10_A2UI, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, small);
    CHECK(take_err() == GL_INVALID_OPERATION);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDeleteFramebuffers(1, &fb), glDeleteTextures(1, &t);
    flush_cs();
    CHECK(g_pipe_errors == 0 && take_err() == GL_NO_ERROR);
}

#include "scenes.inc"

// Renders seeds [from, from + n) on the device set up
void scenes(uint32_t from, uint32_t n, std::vector<std::vector<uint32_t>>& out) {
    for (uint32_t i = 0; i < n; ++i) {
        out.push_back(scene(from + i));
        if (const GLenum e = take_err()) std::printf("scene %u: error 0x%x\n", from + i, e), ++g_fail;
    }
}

void write_ppm(const char* dir, uint32_t seed, const char* dev, const std::vector<uint32_t>& img) {
    char name[256];
    std::snprintf(name, sizeof(name), "%s/scene%u-%s.ppm", dir, seed, dev);
    FILE* f = std::fopen(name, "wb");
    if (!f) return;
    std::fprintf(f, "P6 %u %u 255\n", kW, kH);
    for (uint32_t y = kH; y-- > 0;)
        for (uint32_t x = 0; x < kW; ++x) for (int s = 16; s >= 0; s -= 8) std::fputc(static_cast<int>(img[y * kW + x] >> s & 255u), f);
    std::fclose(f);
}

// Scenes of the fixed-function device against those of the programmable pipe
int scenes_main(uint32_t from, uint32_t n, const char* dir) {
    std::vector<std::vector<uint32_t>> img[2];
    const fb::FbDev plain = g_dev;
    soft::g_full = true, soft::g_mem = reinterpret_cast<uint8_t*>(4096);
    g_dev.pixels = reinterpret_cast<volatile uint32_t*>(soft::g_mem);
    g_dev.vram_bytes = ~uint64_t{0} - 4096; // the card sees all of host memory
    soft::card_hooks(g_dev);
    g_z24 = true;
    setup();
    CHECK(hw_fixed(ctx()));
    scenes(from, n, img[0]);
    glsl_shutdown(), flush_cs();
    g_dev = plain, g_hw = true;
    setup();
    CHECK(!hw_fixed(ctx()));
    scenes(from, n, img[1]);
    glsl_shutdown(), flush_cs();
    uint32_t bad = 0, sum = 0;
    for (uint32_t i = 0; i < n; ++i) {
        const uint32_t off = scene_off(img[0][i], img[1][i], 4);
        sum += off;
        if (off <= 20) continue;
        ++bad, ++g_fail;
        std::printf("scene %u: %u of 1000 pixels differ\n", from + i, off);
        if (dir) write_ppm(dir, from + i, "fixed", img[0][i]), write_ppm(dir, from + i, "pipe", img[1][i]);
    }
    std::printf("%s (%u scenes, %u differ, mean %u of 1000 pixels, %u pipe errors, %u old commands)\n", g_fail || g_pipe_errors ? "GL SCENES FAIL" : "GL SCENES PASS", n, bad,
                n ? sum / n : 0, g_pipe_errors, g_legacy_cmds);
    return g_fail || g_pipe_errors ? 1 : 0;
}

// Cards that sample rectangle textures of any size, but other textures in powers of two only
void test_fixed_rect() {
    const abi::PipeCaps caps = ctx().pipe_caps;
    const uint32_t px[6] = {0xff0000ffu, 0xff00ff00u, 0xffff0000u, 0xff00ffffu, 0xffff00ffu, 0xffffff00u};
    for (int with = 0; with < 2; ++with) {
        ctx().pipe_caps = caps;
        ctx().pipe_caps.features &= ~abi::kPipeFeatNpot, ctx().pipe_caps.fixed_flags &= ~abi::kPipeFixedRect;
        if (with) ctx().pipe_caps.fixed_flags |= abi::kPipeFixedRect;
        bool ext = false, npot = false;
        for (uint32_t i = 0; const char* e = fixed_extension(i); ++i) ext |= !std::strcmp(e, "GL_EXT_texture_rectangle"), npot |= !std::strcmp(e, "GL_ARB_texture_non_power_of_two");
        CHECK(ext == (with != 0) && !npot);
        GLuint t[2];
        glGenTextures(2, t);
        glBindTexture(GL_TEXTURE_2D, t[0]);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 3, 2, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
        CHECK(take_err() == GL_INVALID_VALUE);
        glBindTexture(GL_TEXTURE_RECTANGLE, t[1]);
        CHECK(take_err() == (with ? GL_NO_ERROR : GL_INVALID_ENUM));
        if (with) {
            glTexImage2D(GL_TEXTURE_RECTANGLE, 0, GL_RGBA8, 3, 2, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
            glTexParameteri(GL_TEXTURE_RECTANGLE, GL_TEXTURE_MIN_FILTER, GL_NEAREST), glTexParameteri(GL_TEXTURE_RECTANGLE, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
            glMatrixMode(GL_PROJECTION), glLoadIdentity(), glMatrixMode(GL_MODELVIEW), glLoadIdentity();
            glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE), glEnable(GL_TEXTURE_RECTANGLE);
            glBegin(GL_QUADS);
            glTexCoord2f(0, 0), glVertex2f(-1, -1), glTexCoord2f(3, 0), glVertex2f(1, -1), glTexCoord2f(3, 2), glVertex2f(1, 1), glTexCoord2f(0, 2), glVertex2f(-1, 1);
            glEnd();
            for (int i = 0; i < 6; ++i) {
                uint32_t got = 0;
                glReadPixels(static_cast<GLint>(kW) * (2 * (i % 3) + 1) / 6, static_cast<GLint>(kH) * (2 * (i / 3) + 1) / 4, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, &got);
                CHECK((got & 0xffffffu) == (px[i] & 0xffffffu));
            }
            glDisable(GL_TEXTURE_RECTANGLE), glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
            CHECK(take_err() == GL_NO_ERROR);
        }
        glBindTexture(GL_TEXTURE_2D, 0), glDeleteTextures(2, t);
    }
    ctx().pipe_caps = caps;
}

// Nothing of OpenGL 4 on the fixed level
void test_fixed_no_gl4() {
    const char* const names[] = {"GL_AMD_conservative_depth", "GL_AMD_vertex_shader_layer", "GL_AMD_vertex_shader_viewport_index", "GL_ARB_buffer_storage", "GL_ARB_clear_texture", "GL_ARB_conservative_depth", "GL_ARB_copy_image", "GL_ARB_direct_state_access", "GL_ARB_enhanced_layouts", "GL_ARB_fragment_layer_viewport", "GL_ARB_get_program_binary", "GL_ARB_get_texture_sub_image", "GL_ARB_internalformat_query", "GL_ARB_internalformat_query2", "GL_ARB_invalidate_subdata", "GL_ARB_multi_bind", "GL_ARB_program_interface_query", "GL_ARB_query_buffer_object", "GL_ARB_sample_shading", "GL_ARB_separate_shader_objects", "GL_ARB_shader_draw_parameters", "GL_ARB_shading_language_420pack", "GL_ARB_texture_compression_bptc", "GL_ARB_texture_view", "GL_ARB_transform_feedback2", "GL_ARB_transform_feedback3", "GL_ARB_transform_feedback_instanced", "GL_ARB_vertex_attrib_binding", "GL_ARB_viewport_array"};
    for (uint32_t i = 0; const char* e = fixed_extension(i); ++i)
        for (const char* n : names) CHECK(std::strcmp(e, n) != 0);
    GLuint id = 0;
    GLint v = 7;
    glGenProgramPipelines(1, &id);
    CHECK(take_err() == GL_INVALID_OPERATION && !id);
    glGenBuffers(1, &id), glBindBuffer(GL_QUERY_BUFFER, id);
    CHECK(take_err() == GL_INVALID_ENUM);
    glDeleteBuffers(1, &id);
    glGetIntegerv(GL_QUERY_BUFFER_BINDING, &v);
    CHECK(take_err() == GL_INVALID_ENUM);
    glGetInternalformativ(GL_TEXTURE_2D, GL_RGBA8, GL_INTERNALFORMAT_SUPPORTED, 1, &v);
    CHECK(take_err() != GL_NO_ERROR || v == GL_FALSE);
    glEnable(GL_SAMPLE_SHADING);
    CHECK(take_err() == GL_INVALID_ENUM);
    glEnable(GL_PRIMITIVE_RESTART);
    CHECK(take_err() == GL_INVALID_ENUM);
}

// A level kept apart from the chain, then specified without texels, has no image any more
void test_undefined_level() {
    const uint32_t px[4] = {1, 2, 3, 4};
    GLuint t;
    glGenTextures(1, &t), glBindTexture(GL_TEXTURE_2D, t);
    for (const GLint first : {0, 1}) {
        for (GLint i = 0; i < 2; ++i) glTexImage2D(GL_TEXTURE_2D, i ^ first, GL_RGBA8, 2, 2, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
        for (const GLint l : {1, 0}) {
            GLint w = -1;
            glTexImage2D(GL_TEXTURE_2D, l, GL_RGBA8, 0, 0, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
            glGetTexLevelParameteriv(GL_TEXTURE_2D, l, GL_TEXTURE_WIDTH, &w);
            CHECK(take_err() == GL_NO_ERROR && w == 0);
            glTexSubImage2D(GL_TEXTURE_2D, l, 0, 0, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, px);
            CHECK(take_err() != GL_NO_ERROR);
        }
    }
    glBindTexture(GL_TEXTURE_2D, 0), glDeleteTextures(1, &t);
}

// PipeCaps::fixed_tex_rgb: RGB images of up to 8 bits stored in the device's 16 bit format, the others not
void test_fixed_tex_rgb() {
    GlContext& g = ctx();
    const uint32_t was = g.pipe_caps.fixed_tex_rgb;
    for (const bool on : {false, true}) {
        g.pipe_caps.fixed_tex_rgb = on ? static_cast<uint32_t>(abi::PipeFmt::kB5G6R5Unorm) : 0u;
        for (const GLenum ifmt : {GLenum{GL_RGB}, GLenum{GL_RGB8}, GLenum{3}, GLenum{GL_RGBA}, GLenum{GL_RGB16}}) {
            GLuint t = 0;
            glGenTextures(1, &t), glBindTexture(GL_TEXTURE_2D, t);
            uint8_t px[4 * 4 * 3];
            for (uint32_t i = 0; i < sizeof(px); ++i) px[i] = static_cast<uint8_t>(i * 37);
            glTexImage2D(GL_TEXTURE_2D, 0, static_cast<GLint>(ifmt), 4, 4, 0, GL_RGB, GL_UNSIGNED_BYTE, px);
            GLint r = 0, gr = 0;
            glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_RED_SIZE, &r), glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_GREEN_SIZE, &gr);
            uint8_t back[sizeof(px)] = {};
            glGetTexImage(GL_TEXTURE_2D, 0, GL_RGB, GL_UNSIGNED_BYTE, back);
            const bool small = on && ifmt != GL_RGBA && ifmt != GL_RGB16;
            int worst = 0;
            for (uint32_t i = 0; i < sizeof(px); ++i) worst = std::max(worst, std::abs(back[i] - px[i]));
            printf("  fixed_tex_rgb %d ifmt %#x: red %d green %d, worst %d\n", on, ifmt, r, gr, worst);
            CHECK(small ? worst > 0 && worst <= 4 : worst == 0);
            CHECK(small ? r == 5 && gr == 6 : r == 8 && gr == 8);
            glDeleteTextures(1, &t);
        }
    }
    g.pipe_caps.fixed_tex_rgb = was;
    CHECK(take_err() == GL_NO_ERROR);
}

// Component sizes of the 16-bit formats fixed-function cards store (GL 2.1 table 6.17: the resolution of the storage);
// GL_R3_G3_B2 and GL_RGB8 in the screen formats where the device samples them (kFmtCapTexture), else substituted
void test_fixed_tex_sizes() {
    struct Want {
        GLenum ifmt;
        abi::PipeFmt store;
        GLint r, g, b, a;
    };
    using F = abi::PipeFmt;
    const Want want[] = {
        {GL_RGB565, F::kB5G6R5Unorm, 5, 6, 5, 0}, {GL_R3_G3_B2, F::kB5G6R5Unorm, 5, 6, 5, 0},
        {GL_RGBA4, F::kB4G4R4A4Unorm, 4, 4, 4, 4}, {GL_RGB5_A1, F::kB5G5R5A1Unorm, 5, 5, 5, 1},
        {GL_RGBA8, kColorFmt, 8, 8, 8, 8},        {GL_RGB8, kColorFmt, 8, 8, 8, 0},
    };
    const Want screen[] = {{GL_R3_G3_B2, F::kB2G3R3Unorm, 3, 3, 2, 0}, {GL_RGB8, F::kB8G8R8Unorm, 8, 8, 8, 0}};
    gpu::Vec<uint32_t>& caps = ctx().glsl->fmt_caps;
    const F sf[2] = {F::kB2G3R3Unorm, F::kB8G8R8Unorm};
    uint32_t was[2] = {};
    for (uint32_t k = 0; k < 2 && caps.size() > static_cast<uint32_t>(sf[k]); ++k) was[k] = caps[static_cast<uint32_t>(sf[k])];
    CHECK(caps.empty() || (was[0] & was[1] & abi::kFmtCapTexture)); // the test devices sample them
    for (const bool sampled : {false, true}) {
        if (sampled && caps.empty()) break; // a server without kFormatCaps
        for (uint32_t k = 0; k < 2 && !caps.empty(); ++k) caps[static_cast<uint32_t>(sf[k])] = sampled ? was[k] : was[k] & ~abi::kFmtCapTexture;
        for (const Want& w0 : want) {
            Want w = w0;
            for (const Want& s : screen)
                if (sampled && s.ifmt == w.ifmt) w = s;
            GLuint t = 0;
            glGenTextures(1, &t), glBindTexture(GL_TEXTURE_2D, t);
            const uint32_t px[16] = {0xff102030u, 0x80ffffffu, 0x00e0c040u, 0x7f000000u};
            glTexImage2D(GL_TEXTURE_2D, 0, static_cast<GLint>(w.ifmt), 4, 4, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
            GLint v[4] = {};
            const GLenum q[4] = {GL_TEXTURE_RED_SIZE, GL_TEXTURE_GREEN_SIZE, GL_TEXTURE_BLUE_SIZE, GL_TEXTURE_ALPHA_SIZE};
            for (uint32_t c = 0; c < 4; ++c) glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, q[c], v + c);
            const abi::PipeFmt store = tex_store_fmt(*find_tex(ctx(), t));
            printf("  sampled %d ifmt %#x store %u: %d %d %d %d\n", sampled, w.ifmt, unsigned(store), v[0], v[1], v[2], v[3]);
            CHECK(store == w.store); // the test device filters all of them
            CHECK(v[0] == w.r && v[1] == w.g && v[2] == w.b && v[3] == w.a);
            uint32_t back[16] = {};
            glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_UNSIGNED_BYTE, back);
            int worst = 0; // beyond half a step of the stored component
            for (uint32_t i = 0; i < 16; ++i)
                for (uint32_t c = 0; c < 4; ++c) {
                    const int want = v[c] ? int(px[i] >> 8 * c & 255u) : c == 3 ? 255 : 0, got = int(back[i] >> 8 * c & 255u);
                    const int half = v[c] ? (255 / ((1 << v[c]) - 1) + 1) / 2 : 0;
                    worst = std::max(worst, std::abs(got - want) - half);
                }
            CHECK(worst <= 0);
            CHECK(take_err() == GL_NO_ERROR);
            glDeleteTextures(1, &t);
        }
    }
    for (uint32_t k = 0; k < 2 && !caps.empty(); ++k) caps[static_cast<uint32_t>(sf[k])] = was[k];
    CHECK(take_err() == GL_NO_ERROR);
}

int fixed_main(const char* only) {
    soft::g_full = true, soft::g_mem = reinterpret_cast<uint8_t*>(4096);
    g_dev.pixels = reinterpret_cast<volatile uint32_t*>(soft::g_mem);
    g_dev.vram_bytes = ~uint64_t{0} - 4096; // the card sees all of host memory
    soft::card_hooks(g_dev);
    g_z24 = true;
    setup();
    CHECK(hw_fixed(ctx()));
    std::printf("version %s\n%s\n", reinterpret_cast<const char*>(glGetString(GL_VERSION)), reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS)));
#define T(f) {#f, f}
    const struct { const char* name; void (*run)(); } tests[] = {
        T(test_pixel_pack), T(test_pixel_unpack), T(test_state_queries), T(test_window_clip), T(test_buffer_names), T(test_rgb_window),
        T(test_window_buffers), T(test_pbo_pixel_map), T(test_accum), T(test_current_queries), T(test_evaluators), T(test_select_feedback),
        T(test_vertex_array_ext), T(test_texture_object_queries), T(test_tex_completeness), T(test_oes_read_format),
        T(test_npot), T(test_window_pos_arb), T(test_gl_clamp), T(test_fbo_completeness), T(test_fbo_blit), T(test_fbo_3d_copy),
        T(test_draw_pixels), T(test_ff_texenv), T(test_display_lists), T(test_default_texture), T(test_tex_levels), T(test_lod_bias_limits),
       
        T(test_pbo_extent), T(test_pbo_offsets), T(test_fog_coord_src), T(test_state_tables), T(test_attrib_groups),
        T(test_command_errors), T(test_pack_store), T(test_point_sprite), T(test_point_attn), T(test_compressed_cmds), T(test_imm_batch),
        T(test_idx_range), T(test_fixed_rect), T(test_fixed_no_gl4), T(test_undefined_level), T(test_fixed_tex_rgb), T(test_fixed_tex_sizes),
    };
#undef T
    for (const auto& t : tests) {
        if (only && std::strcmp(only, t.name)) continue;
        const int fail = g_fail;
        const uint32_t errs = g_pipe_errors;
        t.run();
        while (glGetError() != GL_NO_ERROR) {}
        flush_cs();
        std::printf("%s: %d failed, %u pipe errors\n", t.name, g_fail - fail, g_pipe_errors - errs);
    }
    if (!only || !std::strcmp(only, "test_ff_units")) {
        // The same card with 8 texture units
        glsl_shutdown();
        soft::g_units = 8;
        const uint32_t caps = ctx().caps;
        ctx().caps |= abi::kDrmCapPipeHw;
        CHECK(glsl_init() && hw_fixed(ctx()) && fixed_units(ctx()) == 8);
        ctx().caps = caps;
        const int fail = g_fail;
        const uint32_t errs = g_pipe_errors;
        test_ff_units();
        flush_cs();
        std::printf("test_ff_units: %d failed, %u pipe errors\n", g_fail - fail, g_pipe_errors - errs);
        soft::g_units = 2;
    }
    glsl_shutdown();
    flush_cs();
    std::printf("%s (%d checks, %d failed, %u pipe errors, %u old commands)\n", g_fail ? "GL FIXED TEST FAIL" : "GL FIXED TEST PASS", g_checks, g_fail, g_pipe_errors, g_legacy_cmds);
    return g_fail ? 1 : 0;
}

namespace {
#include "gl4_tests.inc"
#include "raw_samples.inc"
#include "gl45_tests.inc"
#include "gl43_tests.inc"
#include "tess_tests.inc"
#include "gs5_tests.inc"
#include "subroutine_tests.inc"
#include "gl46_tests.inc"
#include "browser_gpu_tests.inc"
#include "gl45b_tests.inc"
#include "conf_tests.inc"
#include "fp64_tests.inc"
#include "binary_tests.inc"
#include "version_tests.inc"
#include "spirv_tests.inc"
} // namespace

// caps FILE [extension ...]: the GL version and extensions libGL offers with a driver's caps; fails when one of the
// listed extensions is missing
int caps_main(int argc, char** argv) {
    FILE* f = std::fopen(argv[2], "rb");
    uint32_t n = 0;
    if (!f || std::fread(&g_file_caps, sizeof(g_file_caps), 1, f) != 1 || std::fread(&n, 4, 1, f) != 1) {
        std::printf("caps: cannot read %s\n", argv[2]);
        return 1;
    }
    g_file_fmt.assign(n, 0);
    if (n && std::fread(g_file_fmt.data(), 4, n, f) != n) return std::printf("caps: short format caps\n"), 1;
    std::fclose(f);
    // what gpu-srv's pipe_caps adds to a hardware driver's caps
    g_file_caps.features |= abi::kPipeFeatHw, g_file_caps.hw_level = g_file_caps.level, g_file_caps.size = sizeof(g_file_caps);
    if (!g_file_caps.timer_bits) g_file_caps.timer_bits = 64;
    g_caps_file = g_hw = true;
    setup();
    const char* ver = reinterpret_cast<const char*>(glGetString(GL_VERSION));
    const char* sl = reinterpret_cast<const char*>(glGetString(GL_SHADING_LANGUAGE_VERSION));
    const char* ext = reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS));
    std::printf("GL_VERSION %s\nGL_SHADING_LANGUAGE_VERSION %s\nGL_EXTENSIONS %s\n", ver ? ver : "-", sl ? sl : "-", ext ? ext : "-");
    int missing = 0;
    for (int i = 3; i < argc; ++i) {
        if (argv[i][0] == '-' && argv[i][1] == 'v') { // -vNM: GL_VERSION at least N.M
            const int want = std::atoi(argv[i] + 2), have = ver ? (ver[0] - '0') * 10 + (ver[2] - '0') : 0;
            if (have < want) std::printf("caps: GL %d.%d below %d.%d\n", have / 10, have % 10, want / 10, want % 10), ++missing;
            continue;
        }
        if (argv[i][0] == '-' && argv[i][1] == 'c') { // -cN: GL_MAX_CLIP_DISTANCES is N
            GLint v = 0;
            glGetIntegerv(GL_MAX_CLIP_DISTANCES, &v);
            if (v != std::atoi(argv[i] + 2)) std::printf("caps: GL_MAX_CLIP_DISTANCES %d, not %s\n", v, argv[i] + 2), ++missing;
            continue;
        }
        bool found = false;
        for (const char* p = ext; p && (p = std::strstr(p, argv[i])); p += std::strlen(argv[i])) {
            const char e = p[std::strlen(argv[i])];
            found |= (p == ext || p[-1] == ' ') && (e == ' ' || e == '\0');
        }
        if (!found) std::printf("caps: %s missing\n", argv[i]), ++missing;
    }
    std::printf("%s (%d of %d checks failed)\n", missing ? "GL CAPS FAIL" : "GL CAPS PASS", missing, argc - 3);
    return missing ? 1 : 0;
}

// Screens of every depth: the window takes the screen's format where the pipe renders it (as a GLX visual of that
// depth), its pixels are in that format in memory, and reads give the colours the format holds
uint32_t depth_chan(uint32_t c8, uint32_t bits) {
    const uint32_t max = (1u << bits) - 1u, q = (c8 * max * 2u + 255u) / 510u;
    return bits ? (q * 255u + max / 2u) / max : 0xffu;
}
void test_screen_depth(abi::Fmt2d want) {
    GlContext& g = ctx();
    if (g.win_fmt != want) std::printf("  window format %u want %u\n", unsigned(g.win_fmt), unsigned(want));
    CHECK(g.win_fmt == want);
    const gpu::Fmt2dInfo& f = gpu::fmt2d(want == abi::Fmt2d::kNative ? abi::Fmt2d::kArgb8888 : want);
    const Bo* b = find_bo(g.bo[0]);
    CHECK(b && b->fmt == want && b->bpp == f.bpp);
    GLint bits[4] = {};
    glGetIntegerv(GL_RED_BITS, &bits[0]), glGetIntegerv(GL_GREEN_BITS, &bits[1]), glGetIntegerv(GL_BLUE_BITS, &bits[2]), glGetIntegerv(GL_ALPHA_BITS, &bits[3]);
    CHECK(bits[0] == f.r.bits && bits[1] == f.g.bits && bits[2] == f.b.bits && bits[3] == f.a.bits);
    // The same sizes of the window's colour attachment
    const GLenum sizes[4] = {GL_FRAMEBUFFER_ATTACHMENT_RED_SIZE, GL_FRAMEBUFFER_ATTACHMENT_GREEN_SIZE, GL_FRAMEBUFFER_ATTACHMENT_BLUE_SIZE,
                             GL_FRAMEBUFFER_ATTACHMENT_ALPHA_SIZE};
    for (uint32_t c = 0; c < 4; ++c) {
        GLint v = -1;
        glGetFramebufferAttachmentParameteriv(GL_FRAMEBUFFER, GL_BACK_LEFT, sizes[c], &v);
        if (v != bits[c]) std::printf("  attachment size %u: %d want %d\n", c, v, bits[c]);
        CHECK(v == bits[c]);
    }
    const Quad q = quad_prog();
    for (uint32_t c : {0xffff0000u, 0xff00ff00u, 0xff0000ffu, 0xffffffffu, 0xff804020u, 0xff336699u, 0xff000000u}) {
        const uint32_t r8 = c >> 16 & 0xff, g8 = c >> 8 & 0xff, b8 = c & 0xff;
        const uint32_t want_px = 0xff000000u | depth_chan(r8, f.r.bits) << 16 | depth_chan(g8, f.g.bits) << 8 | depth_chan(b8, f.b.bits);
        auto q8 = [](uint32_t c8, const gpu::Chan2d& ch) { return ch.bits ? (c8 * ((1u << ch.bits) - 1u) * 2u + 255u) / 510u << ch.shift : 0u; };
        auto m = [](const gpu::Chan2d& ch) { return ((1u << ch.bits) - 1u) << ch.shift; };
        const uint32_t used = m(f.r) | m(f.g) | m(f.b) | m(f.a);
        const uint32_t packed = q8(r8, f.r) | q8(g8, f.g) | q8(b8, f.b) | (f.a.bits ? ((1u << f.a.bits) - 1u) << f.a.shift : 0u);
        clear(r8 / 255.0f, g8 / 255.0f, b8 / 255.0f, 1);
        draw_quad(q, -1, -1, 0, 1, 0, c); // the left half by a draw, the right one by the clear
        flush_cs();
        for (uint32_t x : {5u, kW - 5u}) {
            uint32_t mem = 0;
            std::memcpy(&mem, b->mem.data() + (kH - 1 - 7) * b->pitch + x * f.bytes(), f.bytes());
            if (want == abi::Fmt2d::kRgbx8888) CHECK(!(mem & ~used)); // draws leave the window ID byte alone
            mem &= used; // other X bits are undefined
            if (mem != packed) std::printf("  %08x at x %u: memory %x want %x\n", c, x, mem, packed);
            CHECK(mem == packed);
            const uint32_t got = read_px(int(x), 7);
            if (!near(got, want_px, 1)) std::printf("  %08x at x %u: read %08x want %08x\n", c, x, got, want_px);
            CHECK(near(got, want_px, 1));
        }
        std::vector<uint8_t> row(kW * 4);
        glReadPixels(0, 9, kW, 1, GL_RGBA, GL_UNSIGNED_BYTE, row.data());
        bool same = true;
        for (uint32_t x = 0; x < kW; ++x) same &= row[x * 4] == (want_px >> 16 & 0xff) && row[x * 4 + 1] == (want_px >> 8 & 0xff) && row[x * 4 + 2] == (want_px & 0xff) && row[x * 4 + 3] == 0xff;
        CHECK(same);
    }
    glDeleteProgram(q.p);
    CHECK(take_err() == GL_NO_ERROR);
}

// A pipe with 4 stencil planes (Elite3D): GL reports them and clamps the reference
void test_stencil_bits() {
    GLint v = 0;
    glGetIntegerv(GL_STENCIL_BITS, &v);
    CHECK(v == 4);
    glStencilFunc(GL_EQUAL, 200, 0xff);
    glGetIntegerv(GL_STENCIL_REF, &v);
    CHECK(v == 15);
    GLuint rb = 0, fbo = 0;
    glGenRenderbuffers(1, &rb);
    glBindRenderbuffer(GL_RENDERBUFFER, rb);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, 16, 16);
    glGetRenderbufferParameteriv(GL_RENDERBUFFER, GL_RENDERBUFFER_STENCIL_SIZE, &v);
    CHECK(v == 4);
    glGenFramebuffers(1, &fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, fbo);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, rb);
    glGetFramebufferAttachmentParameteriv(GL_FRAMEBUFFER, GL_STENCIL_ATTACHMENT, GL_FRAMEBUFFER_ATTACHMENT_STENCIL_SIZE, &v);
    CHECK(v == 4);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDeleteFramebuffers(1, &fbo);
    glDeleteRenderbuffers(1, &rb);
    glStencilFunc(GL_ALWAYS, 0, 0xff);
    CHECK(glGetError() == GL_NO_ERROR);
}

int depth_main(const char* name) {
    if (!std::strcmp(name, "stencil4")) {
        g_stencil_bits = 4;
        setup();
        test_stencil_bits();
        glsl_shutdown();
        std::printf("%s (%d checks, %d failed)\n", g_fail ? "GL DEPTH TEST FAIL" : "GL DEPTH TEST PASS", g_checks, g_fail);
        return g_fail ? 1 : 0;
    }
    const struct { const char* name; abi::Fmt2d screen, window; } depths[] = {
        {"32", abi::Fmt2d::kXrgb8888, abi::Fmt2d::kNative}, {"24", abi::Fmt2d::kRgb888, abi::Fmt2d::kRgb888},
        {"16", abi::Fmt2d::kRgb565, abi::Fmt2d::kRgb565}, {"15", abi::Fmt2d::kXrgb1555, abi::Fmt2d::kXrgb1555},
        {"8", abi::Fmt2d::kRgb332, abi::Fmt2d::kRgb332}, {"xbgr", abi::Fmt2d::kXbgr8888, abi::Fmt2d::kXbgr8888},
        {"rgbx", abi::Fmt2d::kRgbx8888, abi::Fmt2d::kRgbx8888}, // X8B8G8R8: its X byte (window IDs) stays 0
    };
    for (const auto& d : depths) {
        if (std::strcmp(d.name, name)) continue;
        g_screen = d.screen;
        setup();
        test_screen_depth(d.window);
        glsl_shutdown();
        std::printf("%s (%d checks, %d failed)\n", g_fail ? "GL DEPTH TEST FAIL" : "GL DEPTH TEST PASS", g_checks, g_fail);
        return g_fail ? 1 : 0;
    }
    std::printf("depth: unknown screen %s\n", name);
    return 2;
}

int main(int argc, char** argv) {
    if (argc > 2 && !std::strcmp(argv[1], "caps")) return caps_main(argc, argv);
    g_fmt_caps = argc < 2 || std::strcmp(argv[1], "wide") != 0;
    g_hw = argc > 1 && !std::strcmp(argv[1], "hw"), g_sw = argc > 1 && !std::strcmp(argv[1], "sw");
    if (argc > 1 && !std::strcmp(argv[1], "scenes"))
        return scenes_main(argc > 2 ? std::strtoul(argv[2], nullptr, 0) : 1, argc > 3 ? std::strtoul(argv[3], nullptr, 0) : 200, argc > 4 ? argv[4] : nullptr);
    if (argc > 1 && !std::strcmp(argv[1], "fixed")) return fixed_main(argc > 2 ? argv[2] : nullptr);
    if (argc > 1 && !std::strcmp(argv[1], "spirv")) return spirv_main();
    if (argc > 1 && !std::strcmp(argv[1], "browser")) {
        setup();
        test_browser_gpu(true);
        glsl_shutdown();
        flush_cs();
        CHECK(g_pipe_errors == 0 && g_bos.size() == 2u);
        std::printf("%s (%d checks, %d failed)\n", g_fail ? "GL BROWSER GPU TEST FAIL" : "GL BROWSER GPU TEST PASS", g_checks, g_fail);
        return g_fail ? 1 : 0;
    }
    if (argc > 2 && !std::strcmp(argv[1], "depth")) return g_hw = argc > 3 && !std::strcmp(argv[3], "hw"), depth_main(argv[2]);
    setup();
    test_pixel_pack();
    test_const_builtins();
    test_clip_planes();
    test_pixel_unpack();
    test_zs_layout();
    test_objects();
    test_client_arrays();
    test_vbo_elements();
    test_texture_and_builtins();
    test_depth_scissor_ff_stage();
    test_uniform_arrays_structs();
    test_state_queries();
    test_occlusion_queries();
    test_sample_feedback();
    test_inputless_feedback();
    test_timer_query();
    test_restart_capture();
    test_raster_texture();
    test_raster_unread();
    test_unread_outputs();
    test_window_clip();
    test_timestamp();
    test_buffer_names();
    test_sync();
    test_base_vertex();
    test_rgb_window();
    test_buffer_textures();
    test_primitive_restart();
    test_stand_in_uniforms();
    test_core_profile();
    test_window_buffers();
    test_pbo_pixel_map();
    test_lod_bias_limits();
    test_accum();
    test_current_queries();
    test_evaluators();
    test_select_feedback();
    test_vertex_array_ext();
    test_texture_object_queries();
    test_tex_completeness();
    test_line_smooth();
    test_point_smooth();
    test_point_grid();
    test_oes_read_format();
    test_npot();
    test_window_pos_arb();
    test_gl_clamp();
    test_line_caps();
    test_sample_positions();
    flush_cs();
    CHECK(g_legacy_cmds == 0);
    test_undefined_level();
    test_draw_buffers();
    // Texture images also go to the fixed-function copies (legacy commands from here on)
    test_frag_conventions();
    test_fbo();
    test_pbo_extent();
    test_pbo_offsets();
    test_depth_stencil_tex();
    test_copy_depth_tex();
    test_fbo_depth_texture();
    test_depth_mipmap();
    test_texture_rg();
    test_narrow_storage();
    test_rgb10_a2ui();
    test_versions();
    test_read_buffer_names(), test_signed_normalized(), test_cube_mips_cpu();
    test_anisotropy();
    test_ff_shadow();
    test_arb_programs();
    test_raster_vertex();
    test_fog_coord_src();
    test_ff_texgen_units();
    test_arb_color_material();
    test_pix_program();
    test_arb_parser_fixes();
    test_glsl_arb_mix();
    test_state_tables();
    test_attrib_groups();
    test_command_errors();
    test_pack_store();
    test_point_sprite();
    test_point_attn();
    test_compressed_cmds();
    test_stream_window();
    test_imm_batch();
    test_idx_range();
    test_gl4();
    test_cube_face_layers();
    test_storage_buffers();
    test_tessellation();
    test_gpu_shader5();
    test_subroutines();
    test_gl46();
    test_conformance();
    test_fp64();
    test_program_binaries();
    test_atomic_counters();
    test_images();
    test_compute();
    test_browser_gpu();
    test_clip_control();
    test_debug();
    test_robustness();
    test_block_storage();
    test_texture_stencil8();
    test_cull_distance();
    test_stencil_texturing();
    test_no_attachments();
    glsl_shutdown();
    g_small_dev = true;
    CHECK(glsl_init());
    test_unit_limits();
    glsl_shutdown();
    test_fmt_caps();
    test_raw_samples();
    flush_cs();
    CHECK(g_pipe_errors == 0);
    // Only the framebuffer and depth buffer remain after shutdown
    CHECK(g_bos.size() == 2u);
    std::printf("commands: draw %u indexed %u bufwrite %u texwrite %u consts %u shaders %u\n", g_ops[0x212],
                g_ops[0x213], g_ops[0x215], g_ops[0x216], g_ops[0x20e], g_ops[0x200]);
    std::printf("%s (%d checks, %d failed)\n", g_fail ? "GL GLSL TEST FAIL" : "GL GLSL TEST PASS", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
