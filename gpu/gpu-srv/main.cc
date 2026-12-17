// Framebuffer and DRM command-stream server (/dev/fb0, /dev/drm0)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/cursor.h"
#include "abi/drm.h"
#include "common/lru_cache.h"
#include "common/ring_client.h"
#include "common/stop.h"
#include "core/i2c.h"
#include "core/util/range_heap.h"
#include "core/util/sw_2d.h"
#include "core/util/sw_rast.h"
#include "core/vec.h"
#include "drivers/common/mode.h"
#include "drivers/fb_drv.h"
#include "gpu-srv/draw2d.h"
#include "gpu-srv/vram_zero.h"

namespace {


usr::ShmVaMap g_shm; // Mapping::owner = client pid

bool shm_used_by_gem_bo(uint32_t shm_id);

void unmap_client_shm_id(abi::IoRing& ring, uint32_t shm_id) {
    if (g_shm.find(shm_id) == 0 || shm_used_by_gem_bo(shm_id)) return;
    g_shm.unmap(ring, shm_id);
}

void release_client_shms(abi::IoRing& ring, uint32_t pid) {
    if (pid == 0u) return;
    for (size_t i = g_shm.size(); i-- > 0;) {
        if (g_shm[i].val.owner == pid) unmap_client_shm_id(ring, g_shm[i].id);
    }
}

char* map_client_shm(abi::IoRing& ring, uint32_t shm_id, uint32_t client_pid = 0u) {
    const usr::ShmVaMap::Mapping* e = g_shm.entry(shm_id);
    if (e && client_pid != 0u && e->owner != 0u && e->owner != client_pid && !shm_used_by_gem_bo(shm_id)) {
        // Stale mapping from an exited client whose shm_id was recycled by the kernel.
        unmap_client_shm_id(ring, shm_id);
    }
    char* va = g_shm.map(ring, shm_id, abi::kDrmShmWindowMax);
    if (!va) return nullptr;
    usr::ShmVaMap::Mapping* m = g_shm.entry(shm_id);
    if (m->owner == 0u) m->owner = client_pid;
    return va;
}

bool starts_with(const char* s, size_t len, const char* pre) {
    size_t i = 0;
    while (pre[i] != '\0') {
        if (i >= len || s[i] != pre[i]) return false;
        ++i;
    }
    return true;
}

uint32_t parse_dec(const char* s, size_t len, size_t* pos) {
    while (*pos < len && s[*pos] == ' ') ++(*pos);
    uint32_t v = 0;
    while (*pos < len && s[*pos] >= '0' && s[*pos] <= '9') {
        v = v * 10u + static_cast<uint32_t>(s[*pos] - '0');
        ++(*pos);
    }
    return v;
}

uint32_t parse_hex32(const char* s, size_t len, size_t* pos) {
    while (*pos < len && s[*pos] == ' ') ++(*pos);
    if (*pos + 1 < len && s[*pos] == '0' && (s[*pos + 1] == 'x' || s[*pos + 1] == 'X')) *pos += 2;
    uint32_t v = 0;
    while (*pos < len) {
        const char c = s[*pos];
        uint32_t d = 0;
        if (c >= '0' && c <= '9') d = static_cast<uint32_t>(c - '0');
        else if (c >= 'a' && c <= 'f') d = static_cast<uint32_t>(10 + c - 'a');
        else if (c >= 'A' && c <= 'F') d = static_cast<uint32_t>(10 + c - 'A');
        else break;
        v = (v << 4) | d;
        ++(*pos);
    }
    return v;
}

// Software rendering into VRAM must not race engine work still queued on the same memory.
void cpu_sync(fb::FbDev* dev, bool vram) {
    if (vram && dev && dev->hw_wait_idle) dev->hw_wait_idle(dev);
}

void fb_fill_rect(fb::FbDev* dev, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb) {
    if (!dev || !dev->pixels) return;
    if (x >= dev->width || y >= dev->height) return;
    if (w > dev->width - x) w = dev->width - x;
    if (h > dev->height - y) h = dev->height - y;
    const uint32_t stride = (dev->pitch >= dev->width * 4u) ? (dev->pitch / 4u) : dev->width;
    if (dev->hw_fill_rect && dev->hw_fill_rect(dev, 0u, stride, x, y, w, h, rgb)) {
        if (dev->hw_flush) dev->hw_flush(dev);
        return;
    }
    cpu_sync(dev, true);
    if (x == 0u && y == 0u && w == dev->width && h == dev->height) {
        gpu::core::util::sw_clear_color32({dev->pixels, dev->width, dev->height, stride}, rgb);
        return;
    }
    const uint32_t px = abi::cpu_to_le32(rgb & 0x00FFFFFFu);
    for (uint32_t row = y; row < y + h; ++row) {
        volatile uint32_t* line = dev->pixels + row * stride;
        for (uint32_t col = x; col < x + w; ++col) {
            line[col] = px;
        }
    }
}

void fb_scroll_up(fb::FbDev* dev, uint32_t dy, uint32_t rgb) {
    if (!dev || !dev->pixels || dy == 0) return;
    if (dy >= dev->height) {
        fb_fill_rect(dev, 0, 0, dev->width, dev->height, rgb);
        return;
    }
    const uint32_t stride = (dev->pitch >= dev->width * 4u) ? (dev->pitch / 4u) : dev->width;
    if (dev->hw_blit_2d &&
        dev->hw_blit_2d(dev, 0u, 0u, stride, 0u, 0u, 0u, dy, dev->width, dev->height - dy)) {
        fb_fill_rect(dev, 0, dev->height - dy, dev->width, dy, rgb);
        return;
    }
    cpu_sync(dev, true);
    for (uint32_t row = 0; row + dy < dev->height; ++row) {
        volatile uint32_t* dst = dev->pixels + row * stride;
        const volatile uint32_t* src = dev->pixels + (row + dy) * stride;
        for (uint32_t col = 0; col < dev->width; ++col) {
            dst[col] = src[col];
        }
    }
    fb_fill_rect(dev, 0, dev->height - dy, dev->width, dy, rgb);
}

// --- DRM / GEM / KMS / 2D-3D Command Stream Engine ---

struct GemBo {
    bool      used     = false;
    uint32_t  handle   = 0;
    uint32_t  owner_pid = 0;
    uint32_t  flags    = 0;
    uint32_t  width    = 0;
    uint32_t  height   = 0;
    uint32_t  pitch    = 0;
    uint32_t  bpp      = 32;
    uint32_t  size     = 0;
    uint32_t  shm_id   = 0;
    uint64_t  vram_off = 0;
    uint8_t   tex_fmt  = 0; // 0=ARGB8888, 1=RGB565, 2=ARGB4444, 3=ARGB1555
    abi::Fmt2d fmt    = abi::Fmt2d::kNative; // as a 2D surface; kNative: buffers, depth buffers, pipe textures
    uint8_t   mip_levels = 1;
    uint32_t  mip_rel[abi::kMaxTexLevels - 1]{}; // byte offsets of levels 1.. from the BO start
    bool      is_kmap  = false;
    bool      in_vram  = false; // the GPU reaches it at vram_off; allocated from g_vram_heap (else g_slab_heap or SHM)
    bool      sys      = false; // ... or by hw_sys_take
    uint64_t  alloc    = 0;     // heap range start (VRAM offset or slab VA)
    uint64_t  alloc_sz = 0;
    gpu::pipe::Texture tex;     // kGemFlagTexture metadata
    volatile uint32_t* pixels = nullptr;
};

constexpr uint64_t kPoolMinBytes = 256u * 1024u; // first mapping of system memory for BOs without VRAM
constexpr uint64_t kMaxBoBytes = 0xfffff000u; // sizes and offsets of the ABI are 32-bit, the heaps refuse what does not fit
constinit gpu::RangeHeap g_vram_heap; // [fb_bytes, vram_total): offscreen VRAM
// Freed VRAM BO ranges the GPU may still access: back to g_vram_heap once their fence token passed
struct Retiring {
    uint64_t alloc, alloc_sz, token, vram_off;
    bool sys;
};
gpu::Vec<Retiring> g_retiring;
constinit gpu::RangeHeap g_slab_heap;
bool g_vram_heap_ready = false;
uint32_t g_tex_serial = 0;
constexpr size_t kMaxDrmClients = 32;

struct DrmClientCtx {
    bool         used = false;
    uint32_t     slot_idx = 0u;
    uint32_t     client_pid = 0u;
    uint16_t     client_uid = 0u;
    gpu::Vec<uint32_t> allowed_shms; // sorted SHM ids this client presented or received
    uint32_t     bound_shader[2]{0u, 0u};
    uint32_t     zbuf_handle = 0u, state_flags = 0u;
    uint32_t     sc_x = 0u, sc_y = 0u, sc_w = 0u, sc_h = 0u;
    uint32_t     alpha_func = 4u;
    uint8_t      alpha_ref = 16u;
    bool         fog_enabled = false;
    uint32_t     fog_rgb = 0u;
    uint32_t     stencil_func = 7u, stencil_sfail = 0u, stencil_zfail = 0u, stencil_zpass = 0u;
    uint8_t      stencil_ref = 0u, stencil_mask = 0xFFu, stencil_writemask = 0xFFu;
    bool         z_is_24s8 = false;
    abi::DrmResp last_resp{};
    gpusrv::PipeClient* pipe = nullptr; // pipe command state, created on first use
    gpusrv::Losses losses;
    // Command stream that used up its turn: what followed the unfinished draw and the request to answer
    bool         cs_busy = false;
    gpu::Vec<uint8_t> cs_rest;
    size_t       cs_off = 0; // into cs_rest
    uint32_t     cs_req = 0u, cs_len = 0u;
    uint32_t     shown = 0u;      // surface it showed last
    uint64_t     shown_turn = 0u; // g_shown_turn then, 0: never
};

constinit gpu::Vec<GemBo> g_gem_bos; // grows with the live BO count; freed slots are reused

// Console messages; values are appended as decimals after each label.
void cons_log(abi::IoRing& ring, const char* msg, const char* const* labels = nullptr,
              const uint64_t* vals = nullptr, size_t nv = 0, const char* tail = nullptr) {
    gpu::Vec<char> m;
    auto app = [&](const char* t) { while (t && *t) (void)m.push(*t++); };
    app("[gpu-srv] "), app(msg);
    for (size_t i = 0; i < nv; ++i) {
        char tmp[24]{};
        const size_t n = usr::append_uint(tmp, 0, vals[i]);
        app(labels[i]), (void)m.append(tmp, n);
    }
    app(tail), (void)m.push('\n');
    if (m.failed()) return;
    const int32_t fd = usr::p9_open(ring, "/dev/cons", abi::kOpenWrite);
    if (fd < 0) return;
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd),
                                       reinterpret_cast<uintptr_t>(m.data()), static_cast<uint32_t>(m.size()), 0, 0));
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 0));
}

void warn_bo_alloc(abi::IoRing& ring, const char* what, uint64_t bytes) {
    uint64_t nbo = 0, vram = 0, sys = 0;
    for (const GemBo& bo : g_gem_bos) {
        if (!bo.used) continue;
        ++nbo;
        (bo.in_vram && !bo.sys ? vram : sys) += bo.alloc_sz;
    }
    static constexpr const char* kL[] = {" bytes=", " bos=", " vram_kib=", " sys_kib="};
    const uint64_t v[] = {bytes, nbo, vram >> 10, sys >> 10};
    cons_log(ring, what, kL, v, 4);
}
DrmClientCtx g_drm_clients[kMaxDrmClients];

bool shm_used_by_gem_bo(uint32_t shm_id) {
    if (shm_id == 0u) return false;
    for (size_t i = 0; i < g_gem_bos.size(); ++i) {
        if (g_gem_bos[i].used && g_gem_bos[i].shm_id == shm_id) return true;
    }
    return false;
}
uint32_t     g_next_gem_handle = 1u, g_active_crtc_handle = abi::kDrmHandleScanout,
             g_drm_fence_seq = 0u, g_last_3d_pid = 0u, g_drm_master_pid = 0u;
// Heap bytes of open BOs (VRAM, system memory) and their highest values since the start, for /dev/fb0/ctl
uint64_t g_bo_bytes[2], g_bo_peak[2];

void bo_account(const GemBo& bo, bool add) {
    const size_t k = bo.in_vram && !bo.sys ? 0u : 1u;
    if (!add) return void(g_bo_bytes[k] -= bo.alloc_sz);
    if ((g_bo_bytes[k] += bo.alloc_sz) > g_bo_peak[k]) g_bo_peak[k] = g_bo_bytes[k];
}

bool can_access_scanout(uint32_t pid, uint16_t uid, bool claim_if_none = false) {
    if (claim_if_none && g_drm_master_pid == 0u && pid != 0u) g_drm_master_pid = pid;
    if (uid == 0u) return true;
    return g_drm_master_pid != 0u && pid == g_drm_master_pid;
}

uint64_t g_shown_turn = 0u; // counts surfaces that came onto the screen

void note_shown(DrmClientCtx& c, uint32_t handle) {
    g_active_crtc_handle = c.shown = handle;
    c.shown_turn = ++g_shown_turn;
}

bool bo_accessible(const GemBo& bo, uint32_t pid) {
    return bo.owner_pid != 0u && bo.owner_pid == pid;
}

size_t shm_lower(const gpu::Vec<uint32_t>& v, uint32_t id) {
    size_t lo = 0, hi = v.size();
    while (lo < hi) {
        const size_t mid = lo + (hi - lo) / 2u;
        if (v[mid] < id) lo = mid + 1u; else hi = mid;
    }
    return lo;
}

bool client_can_use_shm(const DrmClientCtx& cctx, uint32_t shm_id) {
    const size_t i = shm_lower(cctx.allowed_shms, shm_id);
    return shm_id > 0u && i < cctx.allowed_shms.size() && cctx.allowed_shms[i] == shm_id;
}

// Client memory of a request, need bytes at cs_shm_off; avail is all from there to the object's end.
// nullptr leaves the reason in status.
uint8_t* client_data(abi::IoRing& ring, const DrmClientCtx& cctx, const abi::DrmReq& req, uint64_t need, int32_t& status,
                     uint64_t* avail = nullptr) {
    status = abi::kErrInval;
    if (!req.cs_shm_id) return nullptr;
    if (!client_can_use_shm(cctx, req.cs_shm_id)) return status = abi::kErrPerm, nullptr;
    char* base = map_client_shm(ring, req.cs_shm_id);
    const uint64_t size = base ? g_shm.entry(req.cs_shm_id)->size : 0u;
    if (!base || req.cs_shm_off > size || need > size - req.cs_shm_off) return nullptr;
    if (avail) *avail = size - req.cs_shm_off;
    status = 0;
    return reinterpret_cast<uint8_t*>(base) + req.cs_shm_off;
}

void allow_client_shm(DrmClientCtx& cctx, uint32_t shm_id) {
    if (shm_id == 0u || client_can_use_shm(cctx, shm_id) || !cctx.allowed_shms.push(shm_id)) return;
    for (size_t i = cctx.allowed_shms.size() - 1u; i > 0 && cctx.allowed_shms[i - 1u] > shm_id; --i) {
        cctx.allowed_shms[i] = cctx.allowed_shms[i - 1u];
        cctx.allowed_shms[i - 1u] = shm_id;
    }
}

uint32_t ns_shader_id(const DrmClientCtx& cctx, uint32_t client_sid) {
    if (client_sid == 0u) return 0u;
    return ((cctx.slot_idx + 1u) << 16) | (client_sid & 0xFFFFu);
}

size_t vram_total(const fb::FbDev* dev) {
    size_t v = dev->vram_bytes ? dev->vram_bytes : dev->fb_bytes;
    if (dev->hw_cursor && v > 16384u) v -= 16384u;
    return v;
}

fb::FbDev* g_dev = nullptr;
gpusrv::WorkLog g_work;

// Work that the device gets meanwhile belongs to this client.
struct WorkScope {
    fb::FbDev* d;
    WorkScope(fb::FbDev* dev, gpusrv::Losses& c) : d(dev) { g_work.enter(d, c); }
    ~WorkScope() { g_work.leave(d); }
};
abi::IoRing* g_ring = nullptr; // the server's ring, for reads outside the request handlers' arguments

DrmClientCtx* find_drm_client(uint32_t pid) {
    for (size_t i = 0; i < kMaxDrmClients; ++i) {
        if (g_drm_clients[i].used && g_drm_clients[i].client_pid == pid) return &g_drm_clients[i];
    }
    return nullptr;
}

DrmClientCtx* claim_drm_client(size_t i, uint32_t pid, uint16_t uid) {
    if (g_drm_clients[i].pipe) gpusrv::pipe_client_destroy(g_dev, g_drm_clients[i].pipe);
    g_work.forget(g_drm_clients[i].losses);
    g_drm_clients[i] = DrmClientCtx{};
    g_drm_clients[i].used = true;
    g_drm_clients[i].slot_idx = static_cast<uint32_t>(i);
    g_drm_clients[i].client_pid = pid;
    g_drm_clients[i].client_uid = uid;
    if (g_drm_master_pid == 0u && pid != 0u) g_drm_master_pid = pid;
    return &g_drm_clients[i];
}

DrmClientCtx* get_drm_client(uint32_t pid, uint16_t uid) {
    if (DrmClientCtx* c = find_drm_client(pid)) {
        c->client_uid = uid;
        return c;
    }
    for (size_t i = 0; i < kMaxDrmClients; ++i) {
        if (!g_drm_clients[i].used) return claim_drm_client(i, pid, uid);
    }
    return nullptr;
}

struct SurfaceView {
    volatile uint32_t* pixels = nullptr;
    uint32_t width    = 0;
    uint32_t height   = 0;
    uint32_t stride   = 0; // pixels per row
    uint32_t bpp      = 32;
    uint32_t size     = 0;
    uint64_t vram_off = 0;
    uint8_t  tex_fmt  = 0;
    uint8_t  mip_levels = 1;
    uint32_t mip_rel[abi::kMaxTexLevels - 1]{};
    bool     is_vram  = false;
};

uint64_t g_flips, g_copies; // presented images
uint32_t g_scanout;         // video memory offset the display reads

bool set_scanout(fb::FbDev* dev, uint32_t off, bool vsync) {
    const bool ok = dev->hw_set_scanout && dev->hw_set_scanout(dev, off, vsync);
    if (ok) g_scanout = off;
    return ok;
}

// The display reads rows of the screen's pitch
bool flippable(const fb::FbDev* dev, const SurfaceView& s) {
    return s.is_vram && dev->hw_set_scanout && s.stride * (s.bpp / 8u) == dev->pitch && s.height >= dev->height;
}

bool valid_surface_bounds(const fb::FbDev* dev, const SurfaceView& s) {
    if (!dev || !s.pixels || s.width == 0u || s.height == 0u || s.stride < s.width) return false;
    const uint32_t bps = (s.bpp >= 8u) ? (s.bpp / 8u) : 4u;
    const uint64_t needed = static_cast<uint64_t>(s.stride) * static_cast<uint64_t>(s.height) * bps;
    if (needed == 0u || needed > s.size) return false;
    if (s.is_vram) {
        const uint64_t vt = vram_total(dev);
        if (s.vram_off > vt || needed > vt - s.vram_off) return false;
    }
    return true;
}

bool valid_zbuf_for_dst(const fb::FbDev* dev, const SurfaceView& dst, const SurfaceView& zbuf) {
    if (!valid_surface_bounds(dev, zbuf)) return false;
    if (zbuf.bpp != 16u && zbuf.bpp != 32u) return false;
    if (zbuf.width < dst.width || zbuf.height < dst.height) return false;
    const uint64_t z_need = static_cast<uint64_t>(dst.stride) * static_cast<uint64_t>(dst.height) * (zbuf.bpp / 8u);
    if (z_need > zbuf.size) return false;
    if (zbuf.is_vram) {
        const uint64_t vt = vram_total(dev);
        if (zbuf.vram_off > vt || z_need > vt - zbuf.vram_off) return false;
    }
    return true;
}

bool clamp_scissor_to_bounds(bool scissor_en, uint32_t sc_x, uint32_t sc_y, uint32_t sc_w, uint32_t sc_h,
                             uint32_t max_w, uint32_t max_h,
                             uint32_t& out_x, uint32_t& out_y, uint32_t& out_w, uint32_t& out_h) {
    if (max_w == 0u || max_h == 0u) {
        out_x = out_y = out_w = out_h = 0u;
        return false;
    }
    if (!scissor_en) {
        out_x = 0u;
        out_y = 0u;
        out_w = max_w;
        out_h = max_h;
        return true;
    }
    const uint64_t x0 = sc_x, y0 = sc_y;
    const uint64_t x1 = x0 + sc_w, y1 = y0 + sc_h;
    const uint64_t cx0 = (x0 < max_w) ? x0 : max_w;
    const uint64_t cy0 = (y0 < max_h) ? y0 : max_h;
    const uint64_t cx1 = (x1 < max_w) ? x1 : max_w;
    const uint64_t cy1 = (y1 < max_h) ? y1 : max_h;
    if (cx0 >= cx1 || cy0 >= cy1) {
        out_x = out_y = out_w = out_h = 0u;
        return false;
    }
    out_x = static_cast<uint32_t>(cx0);
    out_y = static_cast<uint32_t>(cy0);
    out_w = static_cast<uint32_t>(cx1 - cx0);
    out_h = static_cast<uint32_t>(cy1 - cy0);
    return true;
}

bool resolve_surface(fb::FbDev* dev, uint32_t handle, SurfaceView* out, uint32_t client_pid,
                     uint16_t client_uid, bool* out_perm_denied = nullptr) {
    if (out_perm_denied) *out_perm_denied = false;
    if (!dev || !dev->pixels) return false;
    if (handle == abi::kDrmHandleScanout) {
        if (!can_access_scanout(client_pid, client_uid)) {
            if (out_perm_denied) *out_perm_denied = true;
            return false;
        }
        out->pixels   = dev->pixels;
        out->width    = dev->width;
        out->height   = dev->height;
        out->stride   = (dev->pitch >= dev->width * 4u) ? (dev->pitch / 4u) : dev->width;
        out->bpp      = 32u;
        out->size     = static_cast<uint32_t>(dev->fb_bytes);
        out->vram_off = 0u;
        out->tex_fmt  = 0u;
        out->mip_levels = 1u;
        out->is_vram  = dev->hw_present;
        return true;
    }
    for (size_t i = 0; i < g_gem_bos.size(); ++i) {
        if (g_gem_bos[i].used && g_gem_bos[i].handle == handle && g_gem_bos[i].pixels) {
            if (!bo_accessible(g_gem_bos[i], client_pid)) {
                if (out_perm_denied) *out_perm_denied = true;
                return false;
            }
            const uint32_t bps = (g_gem_bos[i].bpp >= 8u) ? (g_gem_bos[i].bpp / 8u) : 4u;
            out->pixels   = g_gem_bos[i].pixels;
            out->width    = g_gem_bos[i].width;
            out->height   = g_gem_bos[i].height;
            out->stride   = (g_gem_bos[i].pitch >= g_gem_bos[i].width * bps)
                                ? (g_gem_bos[i].pitch / bps) : g_gem_bos[i].width;
            out->bpp      = g_gem_bos[i].bpp;
            out->size     = g_gem_bos[i].size;
            out->vram_off = g_gem_bos[i].vram_off;
            out->tex_fmt  = g_gem_bos[i].tex_fmt;
            out->mip_levels = g_gem_bos[i].mip_levels;
            for (uint32_t k = 0; k + 1u < out->mip_levels; ++k) out->mip_rel[k] = g_gem_bos[i].mip_rel[k];
            out->is_vram  = g_gem_bos[i].in_vram && dev->hw_present;
            return true;
        }
    }
    return false;
}

} // namespace

bool gpusrv::bo_view(fb::FbDev* dev, uint32_t handle, uint32_t pid, BoView& out) {
    out = {};
    if (!dev || !dev->pixels) return false;
    if (handle == abi::kDrmHandleScanout) {
        const DrmClientCtx* c = find_drm_client(pid);
        const uint16_t uid = c ? c->client_uid : 1u;
        if (!can_access_scanout(pid, uid)) return false;
        out.cpu = reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(dev->pixels));
        out.in_vram = dev->hw_present, out.size = dev->fb_bytes;
        out.width = dev->width, out.height = dev->height, out.pitch = dev->pitch, out.bpp = 32;
        out.flags = abi::kGemFlagScanout, out.fmt = abi::Fmt2d::kXrgb8888;
        return true;
    }
    for (const GemBo& bo : g_gem_bos) {
        if (!bo.used || bo.handle != handle || !bo.pixels) continue;
        if (!bo_accessible(bo, pid)) return false;
        out.cpu = reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(bo.pixels));
        out.in_vram = bo.in_vram && dev->hw_present, out.vram = bo.vram_off, out.size = bo.size;
        out.width = bo.width, out.height = bo.height, out.pitch = bo.pitch, out.bpp = bo.bpp, out.flags = bo.flags;
        out.tex_fmt = bo.tex_fmt, out.fmt = bo.fmt, out.tex = bo.tex;
        return true;
    }
    return false;
}

namespace {

bool g_hw3d_enabled = true;

void surf_clear_z16(fb::FbDev* dev, const SurfaceView& zbuf, uint16_t z16) {
    if (!zbuf.pixels || zbuf.bpp != 16u || zbuf.width == 0 || zbuf.height == 0) return;
    if (g_hw3d_enabled && zbuf.is_vram && dev && dev->hw_clear_z16 &&
        dev->hw_clear_z16(dev, zbuf.vram_off, zbuf.stride, zbuf.width, zbuf.height, z16)) {
        return;
    }
    gpu::core::util::sw_clear_depth16(
        {reinterpret_cast<volatile uint16_t*>(zbuf.pixels), zbuf.width, zbuf.height, zbuf.stride}, z16);
}

void surf_draw_gouraud_tri(fb::FbDev* dev, const SurfaceView& s, const SurfaceView* zbuf, bool z_write,
                           int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0,
                           int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1,
                           int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2,
                           const gpu::core::util::SwRasterState& rs) {
    if (!valid_surface_bounds(dev, s) || s.bpp != 32u) return;
    const bool has_z = (zbuf != nullptr && valid_zbuf_for_dst(dev, s, *zbuf));
    if (g_hw3d_enabled && s.is_vram && (!has_z || zbuf->is_vram) && dev->hw_draw_gouraud_tri &&
        dev->hw_draw_gouraud_tri(dev, s.vram_off, s.stride,
                                 has_z ? zbuf->vram_off : 0xFFFFFFFFu, z_write,
                                 x0, y0, z0, rgb0, x1, y1, z1, rgb1, x2, y2, z2, rgb2)) {
        return;
    }
    if (s.is_vram && dev && dev->hw_wait_idle) dev->hw_wait_idle(dev);
    const bool use_sw_z = has_z && zbuf->bpp == 16u;
    const gpu::core::util::SwDepthSurface sw_z = use_sw_z
        ? gpu::core::util::SwDepthSurface{reinterpret_cast<volatile uint16_t*>(zbuf->pixels), zbuf->width, zbuf->height, zbuf->stride}
        : gpu::core::util::SwDepthSurface{};
    gpu::core::util::sw_draw_gouraud_tri(
        {s.pixels, s.width, s.height, s.stride}, use_sw_z ? &sw_z : nullptr, z_write,
        x0, y0, z0, rgb0, x1, y1, z1, rgb1, x2, y2, z2, rgb2, rs);
}

void surf_draw_tex_tri(fb::FbDev* dev, const SurfaceView& dst, const SurfaceView& tex, const SurfaceView* zbuf, bool z_write,
                       int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0, int32_t u0, int32_t v0, int32_t q0,
                       int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1, int32_t u1, int32_t v1, int32_t q1,
                       int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2, int32_t u2, int32_t v2, int32_t q2,
                       const gpu::core::util::SwRasterState& rs) {
    if (!valid_surface_bounds(dev, dst) || dst.bpp != 32u || !valid_surface_bounds(dev, tex)) return;
    const bool has_z = (zbuf != nullptr && valid_zbuf_for_dst(dev, dst, *zbuf));
    if (g_hw3d_enabled && dst.is_vram && tex.is_vram && (!has_z || zbuf->is_vram) && dev && dev->hw_draw_tex_tri) {
        if (dev->hw_draw_tex_tri(dev, dst.vram_off, dst.stride,
                                 has_z ? zbuf->vram_off : 0xFFFFFFFFu, z_write,
                                 tex.vram_off, tex.width, tex.height,
                                 x0, y0, z0, rgb0, u0, v0, q0,
                                 x1, y1, z1, rgb1, u1, v1, q1,
                                 x2, y2, z2, rgb2, u2, v2, q2)) {
            return;
        }
    }
    if (tex.bpp != 32u) return;
    if (dst.is_vram && dev && dev->hw_wait_idle) dev->hw_wait_idle(dev);
    const bool use_sw_z = has_z && zbuf->bpp == 16u;
    const gpu::core::util::SwDepthSurface sw_z = use_sw_z
        ? gpu::core::util::SwDepthSurface{reinterpret_cast<volatile uint16_t*>(zbuf->pixels), zbuf->width, zbuf->height, zbuf->stride}
        : gpu::core::util::SwDepthSurface{};
    gpu::core::util::sw_draw_tex_tri(
        {dst.pixels, dst.width, dst.height, dst.stride},
        {tex.pixels, tex.width, tex.height, tex.stride},
        use_sw_z ? &sw_z : nullptr, z_write,
        x0, y0, z0, rgb0, u0, v0, q0, x1, y1, z1, rgb1, u1, v1, q1, x2, y2, z2, rgb2, u2, v2, q2, rs);
}

gpu::core::util::SwRasterState make_sw_rs(const DrmClientCtx& cctx) {
    return gpu::core::util::SwRasterState{
        (cctx.state_flags & abi::k3dStateBlend) != 0u,
        (cctx.state_flags & abi::k3dStateBlendAdd) != 0u,
        (cctx.state_flags & abi::k3dStateScissor) != 0u,
        cctx.sc_x, cctx.sc_y, cctx.sc_w, cctx.sc_h,
        (cctx.state_flags & abi::k3dStateDepthLeq) != 0u,
        (cctx.state_flags & abi::k3dStateAlphaTest) != 0u,
        (cctx.state_flags & abi::k3dStateBlendMul) != 0u,
        (cctx.state_flags & abi::k3dStateTexMod2x) != 0u,
        (cctx.state_flags & abi::k3dStateTexFilterLin) != 0u,
        (cctx.state_flags & abi::k3dStateNoColorWrite) != 0u,
        (cctx.state_flags & abi::k3dStateDepthGeq) != 0u};
}

gpu::core::util::SwRasterState make_sw_rs_tex1(const gpu::core::util::SwRasterState& base, uint32_t tex1_fl) {
    gpu::core::util::SwRasterState rs1 = base;
    rs1.depth_leq = true;
    rs1.blend_en = true;
    rs1.blend_add = (tex1_fl & abi::kDualTex1Add) != 0u;
    rs1.blend_mul = ((tex1_fl & (abi::kDualTex1Add | abi::kDualTex1Decal)) == 0u);
    rs1.tex_mod2x = (tex1_fl & abi::kDualTex1Mod2x) != 0u;
    rs1.tex_filter_lin = (tex1_fl & abi::kDualTex1FilterLin) != 0u;
    rs1.alpha_test = false;
    return rs1;
}

int32_t warp_z_to_z16(float z) {
    if (!(z > 0.0f)) return 0;
    if (z >= 1.0f) return 65535;
    return static_cast<int32_t>(z * 65535.0f + 0.5f);
}

int32_t warp_rhw_to_q16(float rhw) {
    const float scaled = rhw * 65536.0f;
    if (!(scaled >= 1.0f)) return 1;
    if (scaled > 1073741824.0f) return 1073741824;
    return static_cast<int32_t>(scaled + 0.5f);
}

int32_t warp_uv_to_16(float uv) {
    const float scaled = uv * 65536.0f;
    if (!(scaled == scaled)) return 0;
    if (scaled < -1073741824.0f) return -1073741824;
    if (scaled > 1073741824.0f) return 1073741824;
    return static_cast<int32_t>(scaled);
}

void push_hw_3d_state_screen(fb::FbDev* dev, const DrmClientCtx& cctx) {
    if (!dev || !dev->hw_set_3d_state) return;
    uint32_t cx = 0u, cy = 0u, cw = 0u, ch = 0u;
    const bool sc_en = (cctx.state_flags & abi::k3dStateScissor) != 0u;
    clamp_scissor_to_bounds(sc_en, cctx.sc_x, cctx.sc_y, cctx.sc_w, cctx.sc_h,
                            dev->width, dev->height, cx, cy, cw, ch);
    dev->hw_set_3d_state(dev, cctx.state_flags, cx, cy, cw, ch);
}

bool apply_3d_scissor_for_dst(fb::FbDev* dev, const DrmClientCtx& cctx, const SurfaceView& dst,
                              gpu::core::util::SwRasterState& rs_out) {
    uint32_t max_w = dst.width, max_h = dst.height;
    if (dst.vram_off == 0u && dev) {
        if (max_w > dev->width) max_w = dev->width;
        if (max_h > dev->height) max_h = dev->height;
    }
    uint32_t cx = 0u, cy = 0u, cw = 0u, ch = 0u;
    const bool sc_en = (cctx.state_flags & abi::k3dStateScissor) != 0u;
    if (!clamp_scissor_to_bounds(sc_en, cctx.sc_x, cctx.sc_y, cctx.sc_w, cctx.sc_h,
                                 max_w, max_h, cx, cy, cw, ch)) {
        return false;
    }
    rs_out = make_sw_rs(cctx);
    rs_out.scissor_en = true;
    rs_out.sx = cx;
    rs_out.sy = cy;
    rs_out.sw = cw;
    rs_out.sh = ch;
    if (dev && dev->hw_set_3d_state) {
        uint32_t hw_flags = cctx.state_flags;
        if (sc_en || dst.width < dev->width || dst.height < dev->height) {
            hw_flags |= abi::k3dStateScissor;
        }
        dev->hw_set_3d_state(dev, hw_flags, cx, cy, cw, ch);
    }
    return true;
}


// Fixed-function texture levels for the driver: VRAM offsets of levels 1.. like all hook offsets.
void set_tex_meta(fb::FbDev* dev, uint32_t unit, const SurfaceView& t) {
    if (!dev->hw_set_tex_meta) return;
    uint32_t off[abi::kMaxTexLevels - 1];
    for (uint32_t k = 0; k + 1u < t.mip_levels; ++k) off[k] = t.vram_off + t.mip_rel[k];
    dev->hw_set_tex_meta(dev, unit, t.tex_fmt, t.mip_levels, off);
}

// Level geometry of a texture surface: byte offset from the BO start, size and row pitch in texels.
bool tex_level(const SurfaceView& t, uint32_t lvl, uint32_t& off, uint32_t& lw, uint32_t& lh, uint32_t& pitch) {
    lw = (t.width >> lvl) ? (t.width >> lvl) : 1u;
    lh = (t.height >> lvl) ? (t.height >> lvl) : 1u;
    if (lvl == 0u) {
        off = 0u, pitch = t.stride;
        return true;
    }
    if (lvl >= t.mip_levels) return false;
    off = t.mip_rel[lvl - 1u];
    pitch = lw;
    return true;
}

// Bytes of a linear buffer; the GPU copies larger parts of video memory, whose CPU reads cross the bus one by one
void buf_read(fb::FbDev* dev, const gpusrv::BoView& v, uint32_t off, uint32_t n, uint8_t* out) {
    constexpr uint32_t kRow = 16384, kMaxRows = 1024; // as a surface of 32-bit texels
    uint64_t at = v.vram + off;
    uint32_t done = 0;
    while (v.in_vram && dev->hw_read_rect && !((at | reinterpret_cast<uintptr_t>(out)) & 3u) && n - done >= 4u) {
        const uint32_t x = static_cast<uint32_t>(at % kRow), left = n - done;
        const uint32_t h = x || left < kRow ? 1u : left / kRow < kMaxRows ? left / kRow : kMaxRows;
        const uint32_t w = h > 1u || left >= kRow - x ? kRow - x : left & ~3u;
        auto* d = reinterpret_cast<uint32_t*>(out + done);
        if (!dev->hw_read_rect(dev, at - x, 0, kRow, x / 4u, 0, w / 4u, h, d)) break;
        for (uint32_t i = 0; i < w / 4u * h; ++i) d[i] = abi::le32_to_cpu(d[i]);
        at += uint64_t{w} * h, done += w * h;
    }
    if (done == n) return;
    if (v.in_vram && dev->hw_wait_idle) dev->hw_wait_idle(dev);
    const volatile uint8_t* src = v.cpu + off;
    for (; done < n && ((reinterpret_cast<uintptr_t>(src + done) | reinterpret_cast<uintptr_t>(out + done)) & 3u); ++done) out[done] = src[done];
    for (; n - done >= 4u; done += 4u) *reinterpret_cast<uint32_t*>(out + done) = *reinterpret_cast<const volatile uint32_t*>(src + done);
    for (; done < n; ++done) out[done] = src[done];
}

uint32_t texel_from_argb(uint32_t px, uint8_t fmt) {
    const uint32_t a = px >> 24, r = (px >> 16) & 0xffu, g = (px >> 8) & 0xffu, b = px & 0xffu;
    switch (fmt) {
    case 1:  return (r >> 3) << 11 | (g >> 2) << 5 | (b >> 3);
    case 2:  return (a >> 4) << 12 | (r >> 4) << 8 | (g >> 4) << 4 | (b >> 4);
    case 3:  return (a >> 7) << 15 | (r >> 3) << 10 | (g >> 3) << 5 | (b >> 3);
    default: return px;
    }
}

uint32_t texel_to_argb(uint32_t t, uint8_t fmt) {
    auto x5 = [](uint32_t v) { return (v << 3) | (v >> 2); };
    auto x4 = [](uint32_t v) { return v * 17u; };
    switch (fmt) {
    case 1:  return 0xff000000u | x5(t >> 11) << 16 | ((((t >> 5) & 63u) << 2) | (((t >> 5) & 63u) >> 4)) << 8 | x5(t & 31u);
    case 2:  return x4(t >> 12) << 24 | x4((t >> 8) & 15u) << 16 | x4((t >> 4) & 15u) << 8 | x4(t & 15u);
    case 3:  return ((t & 0x8000u) ? 0xff000000u : 0u) | x5((t >> 10) & 31u) << 16 | x5((t >> 5) & 31u) << 8 | x5(t & 31u);
    default: return t;
    }
}

uint32_t tex_read(const SurfaceView& t, uint32_t off, uint32_t idx) {
    const auto* b = reinterpret_cast<const volatile uint8_t*>(t.pixels) + off;
    return t.bpp == 16u ? texel_to_argb(reinterpret_cast<const volatile uint16_t*>(b)[idx], t.tex_fmt)
                        : abi::le32_to_cpu(reinterpret_cast<const volatile uint32_t*>(b)[idx]);
}

// ARGB texel as a fixed-function texture of a GL base format stores it (kTexCopyBase*); alpha textures keep white.
uint32_t texel_to_base(uint32_t argb, uint32_t base) {
    const uint32_t a = argb & 0xff000000u, r = (argb >> 16) & 0xffu, rrr = r << 16 | r << 8 | r;
    switch (base) {
    case abi::kTexCopyBaseRgb:      return argb | 0xff000000u;
    case abi::kTexCopyBaseLum:      return 0xff000000u | rrr;
    case abi::kTexCopyBaseLumAlpha: return a | rrr;
    case abi::kTexCopyBaseAlpha:    return a | 0xffffffu;
    case abi::kTexCopyBaseInt:      return r << 24 | rrr;
    case abi::kTexCopyBaseRed:      return 0xff000000u | (argb & 0xff0000u);
    case abi::kTexCopyBaseRg:       return 0xff000000u | (argb & 0xffff00u);
    default:                        return argb;
    }
}

void tex_store(const SurfaceView& t, uint32_t off, uint32_t idx, uint32_t argb) {
    auto* b = reinterpret_cast<volatile uint8_t*>(t.pixels) + off;
    if (t.bpp == 16u) reinterpret_cast<volatile uint16_t*>(b)[idx] = static_cast<uint16_t>(texel_from_argb(argb, t.tex_fmt));
    else reinterpret_cast<volatile uint32_t*>(b)[idx] = abi::cpu_to_le32(argb);
}

// 2x2 box filter of level lvl - 1 into lvl, through the driver when it can.
bool tex_downsample(fb::FbDev* dev, const SurfaceView& t, uint32_t lvl, bool& synced) {
    uint32_t so, sw, sh, sp, d_o, dw, dh, dp;
    if (!tex_level(t, lvl - 1u, so, sw, sh, sp) || !tex_level(t, lvl, d_o, dw, dh, dp)) return false;
    if (t.is_vram && sp == sw && dev->hw_tex_downsample &&
        dev->hw_tex_downsample(dev, t.vram_off + d_o, t.vram_off + so, sw, sh, t.tex_fmt))
        return true;
    if (t.is_vram && !synced && dev->hw_wait_idle) dev->hw_wait_idle(dev), synced = true;
    for (uint32_t y = 0; y < dh; ++y)
        for (uint32_t x = 0; x < dw; ++x) {
            const uint32_t x0 = x * 2u < sw ? x * 2u : sw - 1u, x1 = x0 + 1u < sw ? x0 + 1u : x0;
            const uint32_t y0 = y * 2u < sh ? y * 2u : sh - 1u, y1 = y0 + 1u < sh ? y0 + 1u : y0;
            const uint32_t p[4] = {tex_read(t, so, y0 * sp + x0), tex_read(t, so, y0 * sp + x1),
                                   tex_read(t, so, y1 * sp + x0), tex_read(t, so, y1 * sp + x1)};
            uint32_t out = 0;
            for (uint32_t c = 0; c < 32u; c += 8u) {
                uint32_t sum = 2u;
                for (uint32_t k = 0; k < 4u; ++k) sum += (p[k] >> c) & 0xffu;
                out |= (sum / 4u) << c;
            }
            tex_store(t, d_o, y * dp + x, out);
        }
    return true;
}

constexpr uint32_t kCsVerts = 4096u; // vertices the server transforms before other clients get their turn

gpu::Vec<uint8_t> g_cmd; // the command that runs, out of reach of the client

// Runs the commands from off on, resume: after finishing the draw the last call left with kPipeMore.
// shared: the client can write to cs meanwhile, so each command is copied before it is checked, upload data excepted.
int32_t exec_drm_cs(fb::FbDev* dev, DrmClientCtx& cctx, const uint8_t* cs, size_t cs_bytes, size_t& off, bool resume, bool shared) {
    if (!dev || (!resume && (!cs || cs_bytes < 4u))) return abi::kErrInval;
    uint32_t slice = kCsVerts;
    struct HwFlushGuard {
        fb::FbDev* d;
        ~HwFlushGuard() { if (d && d->hw_flush) d->hw_flush(d); }
    } flush_guard{dev};
    if (gpusrv::pipe_is_fixed(cctx.pipe)) {
        g_last_3d_pid = 0u; // the registers are no client's of the old commands
    } else if (cctx.client_pid != g_last_3d_pid) {
        push_hw_3d_state_screen(dev, cctx);
        if (dev->hw_set_alpha_func) {
            dev->hw_set_alpha_func(dev, cctx.alpha_func, cctx.alpha_ref);
        }
        if (dev->hw_set_fog) {
            dev->hw_set_fog(dev, cctx.fog_enabled, cctx.fog_rgb);
        }
        if (dev->hw_set_stencil) {
            dev->hw_set_stencil(dev, cctx.stencil_func, cctx.stencil_ref, cctx.stencil_mask,
                                cctx.stencil_writemask, cctx.stencil_sfail, cctx.stencil_zfail,
                                cctx.stencil_zpass);
        }
        if (dev->hw_set_z_format) {
            dev->hw_set_z_format(dev, cctx.z_is_24s8);
        }
        if (dev->hw_bind_shader) {
            dev->hw_bind_shader(dev, 0u, cctx.bound_shader[0]);
            dev->hw_bind_shader(dev, 1u, cctx.bound_shader[1]);
        }
        g_last_3d_pid = cctx.client_pid;
    }
    if (resume)
        if (const int32_t r = gpusrv::pipe_resume(dev, *cctx.pipe, cctx.client_pid, slice)) return r;
    while (off + 4u <= cs_bytes) {
        const uint32_t hdr = abi::rd_le32(cs + off);
        const abi::GpuCmdOp op = abi::gpu_cmd_op(hdr);
        const uint16_t words = abi::gpu_cmd_words(hdr);
        if (words == 0 || off + static_cast<size_t>(words) * 4u > cs_bytes) {
            return abi::kErrInval;
        }
        const uint8_t* cmd = cs + off;
        const uint8_t* payload = nullptr;
        if (shared) {
            const uint32_t head = gpusrv::upload_head(op);
            const bool upload = head && head < words;
            const size_t n = size_t{upload ? head : words} * 4u;
            if (upload) payload = cmd + n;
            g_cmd.clear();
            if (!g_cmd.append(cmd, n)) return abi::kErrNoMem;
            abi::wr_le32(g_cmd.data(), hdr);
            cmd = g_cmd.data();
        }
        auto arg = [&](uint16_t idx) -> uint32_t { return abi::rd_le32(cmd + static_cast<size_t>(idx) * 4u); };
        if (op == abi::GpuCmdOp::kNop) {
            // No-op
        } else if (gpusrv::is_pipe_op(op)) {
            if (!cctx.pipe && !(cctx.pipe = gpusrv::pipe_client_create(&cctx.losses))) return abi::kErrNoMem;
            if (const int32_t r = gpusrv::pipe_exec(dev, *cctx.pipe, cctx.client_pid, cmd, words, &slice, payload)) {
                off += size_t{words} * 4u;
                return r;
            }
        } else if (gpusrv::is_2d_op(op)) {
            if (const int32_t r = gpusrv::exec_2d(dev, cctx.client_pid, cmd, words)) return r;
        } else if (op == abi::GpuCmdOp::kPresent && words >= 6u) {
            SurfaceView dst{}, src{};
            bool perm_denied = false;
            if (!resolve_surface(dev, abi::kDrmHandleScanout, &dst, cctx.client_pid, cctx.client_uid, &perm_denied)) {
                if (perm_denied) return abi::kErrPerm;
            } else if (resolve_surface(dev, arg(1), &src, cctx.client_pid, cctx.client_uid, &perm_denied)) {
                const bool vsync = (words >= 7u) ? ((arg(6) & abi::kPageFlipFlagVsync) != 0u) : true;
                if (flippable(dev, src) && set_scanout(dev, src.vram_off, vsync)) {
                    ++g_flips;
                    note_shown(cctx, arg(1));
                } else if (src.pixels != dst.pixels) {
                    ++g_copies;
                    const uint32_t w = arg(4) ? arg(4) : src.width;
                    const uint32_t h = arg(5) ? arg(5) : src.height;
                    gpusrv::BoView dv, sv;
                    if (gpusrv::bo_view(dev, abi::kDrmHandleScanout, cctx.client_pid, dv) &&
                        gpusrv::bo_view(dev, arg(1), cctx.client_pid, sv))
                        gpusrv::blit_2d(dev, dv, sv, arg(2), arg(3), arg(2), arg(3), w, h);
                }
            } else if (perm_denied) {
                return abi::kErrPerm;
            }
        } else if (op == abi::GpuCmdOp::k3dClear && words >= 3u) {
            gpusrv::BoView dst;
            if (gpusrv::bo_view(dev, arg(1), cctx.client_pid, dst)) {
                gpusrv::fill_2d(dev, dst, 0u, 0u, dst.width, dst.height, arg(2));
            }
        } else if (op == abi::GpuCmdOp::k3dSetState && words >= 3u) {
            cctx.zbuf_handle = arg(1);
            cctx.state_flags = arg(2);
            if (cctx.zbuf_handle != 0u) {
                SurfaceView zb{};
                if (resolve_surface(dev, cctx.zbuf_handle, &zb, cctx.client_pid, cctx.client_uid)) {
                    cctx.z_is_24s8 = (zb.bpp == 32u);
                    if (dev->hw_set_z_format) {
                        dev->hw_set_z_format(dev, cctx.z_is_24s8);
                    }
                }
            }
            push_hw_3d_state_screen(dev, cctx);
        } else if (op == abi::GpuCmdOp::k3dSetScissor && words >= 5u) {
            cctx.sc_x = arg(1);
            cctx.sc_y = arg(2);
            cctx.sc_w = arg(3);
            cctx.sc_h = arg(4);
            push_hw_3d_state_screen(dev, cctx);
        } else if (op == abi::GpuCmdOp::k3dCreateShader && words >= 4u) {
            const uint32_t sid = arg(1), stage = arg(2), tlen = arg(3);
            if (sid != 0u && stage <= 1u && tlen > 0u &&
                tlen <= (static_cast<size_t>(words) - 4u) * 4u && dev->hw_create_shader) {
                dev->hw_create_shader(dev, ns_shader_id(cctx, sid), stage,
                                      reinterpret_cast<const char*>(cmd + 16u), tlen);
            }
        } else if (op == abi::GpuCmdOp::k3dBindShader && words >= 3u) {
            const uint32_t stage = arg(1), sid = arg(2);
            if (stage <= 1u) {
                const uint32_t nsid = ns_shader_id(cctx, sid);
                cctx.bound_shader[stage] = nsid;
                if (dev->hw_bind_shader) {
                    dev->hw_bind_shader(dev, stage, nsid);
                }
            }
        } else if (op == abi::GpuCmdOp::k3dClearDepth && words >= 3u) {
            SurfaceView zbuf{};
            if (resolve_surface(dev, arg(1), &zbuf, cctx.client_pid, cctx.client_uid)) {
                surf_clear_z16(dev, zbuf, static_cast<uint16_t>(arg(2) & 0xFFFFu));
            }
        } else if (op == abi::GpuCmdOp::k3dDrawTris && words >= 3u) {
            SurfaceView dst{};
            const uint32_t tri_cnt = arg(2);
            if (static_cast<uint64_t>(tri_cnt) * 9u <= static_cast<uint64_t>(words - 3u)) {
                if (!resolve_surface(dev, arg(1), &dst, cctx.client_pid, cctx.client_uid) ||
                    dst.bpp != 32u || !valid_surface_bounds(dev, dst)) {
                    return abi::kErrInval;
                }
                gpu::core::util::SwRasterState rs{};
                if (apply_3d_scissor_for_dst(dev, cctx, dst, rs)) {
                    for (uint32_t ti = 0; ti < tri_cnt; ++ti) {
                        const uint16_t b = static_cast<uint16_t>(3u + ti * 9u);
                        surf_draw_gouraud_tri(dev, dst, nullptr, false,
                                              static_cast<int32_t>(arg(b + 0)), static_cast<int32_t>(arg(b + 1)), 0, arg(b + 2),
                                              static_cast<int32_t>(arg(b + 3)), static_cast<int32_t>(arg(b + 4)), 0, arg(b + 5),
                                              static_cast<int32_t>(arg(b + 6)), static_cast<int32_t>(arg(b + 7)), 0, arg(b + 8), rs);
                    }
                }
            }
        } else if (op == abi::GpuCmdOp::k3dDrawTrisZ && words >= 3u) {
            SurfaceView dst{}, zbuf{};
            const uint32_t tri_cnt = arg(2);
            const bool req_z = ((cctx.state_flags & (abi::k3dStateDepthTest | abi::k3dStateStencilTest)) != 0u) &&
                               cctx.zbuf_handle != 0u;
            const bool z_write = (cctx.state_flags & abi::k3dStateDepthWrite) != 0u;
            if (static_cast<uint64_t>(tri_cnt) * 12u <= static_cast<uint64_t>(words - 3u)) {
                if (!resolve_surface(dev, arg(1), &dst, cctx.client_pid, cctx.client_uid) ||
                    dst.bpp != 32u || !valid_surface_bounds(dev, dst)) {
                    return abi::kErrInval;
                }
                if (req_z && (!resolve_surface(dev, cctx.zbuf_handle, &zbuf, cctx.client_pid, cctx.client_uid) ||
                              !valid_zbuf_for_dst(dev, dst, zbuf))) {
                    return abi::kErrInval;
                }
                gpu::core::util::SwRasterState rs{};
                if (apply_3d_scissor_for_dst(dev, cctx, dst, rs)) {
                    for (uint32_t ti = 0; ti < tri_cnt; ++ti) {
                        const uint16_t b = static_cast<uint16_t>(3u + ti * 12u);
                        surf_draw_gouraud_tri(dev, dst, req_z ? &zbuf : nullptr, z_write,
                                              static_cast<int32_t>(arg(b + 0)), static_cast<int32_t>(arg(b + 1)), static_cast<int32_t>(arg(b + 2)),  arg(b + 3),
                                              static_cast<int32_t>(arg(b + 4)), static_cast<int32_t>(arg(b + 5)), static_cast<int32_t>(arg(b + 6)),  arg(b + 7),
                                              static_cast<int32_t>(arg(b + 8)), static_cast<int32_t>(arg(b + 9)), static_cast<int32_t>(arg(b + 10)), arg(b + 11), rs);
                    }
                }
            }
        } else if (op == abi::GpuCmdOp::kTexUpload && words >= 6u) {
            SurfaceView tex{};
            const uint32_t x = arg(2), y = arg(3), w = arg(4), h = arg(5);
            if (w > 0 && h > 0 && static_cast<uint64_t>(w) * static_cast<uint64_t>(h) <= static_cast<uint64_t>(words - 6u) &&
                resolve_surface(dev, arg(1), &tex, cctx.client_pid, cctx.client_uid) && tex.pixels && tex.bpp == 32u &&
                x <= tex.width && w <= tex.width - x && y <= tex.height && h <= tex.height - y) {
                if (tex.is_vram && dev->hw_upload_tex) {
                    uint32_t tmp[512];
                    const uint32_t tw = (w <= 512u) ? w : 512u;
                    const uint32_t srows = (tw > 0u) ? (512u / tw) : 1u;
                    bool hw_ok = true;
                    for (uint32_t sy = 0u; sy < h && hw_ok; sy += srows) {
                        const uint32_t rh = (sy + srows <= h) ? srows : (h - sy);
                        for (uint32_t sx = 0u; sx < w && hw_ok; sx += tw) {
                            const uint32_t rw = (sx + tw <= w) ? tw : (w - sx);
                            for (uint32_t rr = 0u; rr < rh; ++rr) {
                                for (uint32_t rc = 0u; rc < rw; ++rc) {
                                    tmp[rr * rw + rc] = arg(static_cast<uint16_t>(6u + (sy + rr) * w + (sx + rc)));
                                }
                            }
                            if (!dev->hw_upload_tex(dev, tex.vram_off, tex.stride, tex.height,
                                                    x + sx, y + sy, rw, rh, tmp)) {
                                hw_ok = false;
                            }
                        }
                    }
                    if (hw_ok) {
                        off += static_cast<size_t>(words) * 4u;
                        continue;
                    }
                }
                if (tex.is_vram && dev->hw_wait_idle) dev->hw_wait_idle(dev);
                for (uint32_t row = 0; row < h; ++row) {
                    volatile uint32_t* dst_row = tex.pixels + (y + row) * tex.stride + x;
                    for (uint32_t col = 0; col < w; ++col) {
                        const uint32_t px = arg(static_cast<uint16_t>(6u + row * w + col));
                        dst_row[col] = abi::cpu_to_le32(px);
                    }
                }
            }
        } else if (op == abi::GpuCmdOp::k3dDrawTexTris && words >= 4u) {
            SurfaceView dst{}, tex{};
            const uint32_t tri_cnt = arg(3);
            if (static_cast<uint64_t>(tri_cnt) * 18u <= static_cast<uint64_t>(words - 4u)) {
                if (!resolve_surface(dev, arg(1), &dst, cctx.client_pid, cctx.client_uid) ||
                    dst.bpp != 32u || !valid_surface_bounds(dev, dst) ||
                    !resolve_surface(dev, arg(2), &tex, cctx.client_pid, cctx.client_uid) ||
                    !valid_surface_bounds(dev, tex)) {
                    return abi::kErrInval;
                }
                gpu::core::util::SwRasterState rs{};
                if (apply_3d_scissor_for_dst(dev, cctx, dst, rs)) {
                    for (uint32_t ti = 0; ti < tri_cnt; ++ti) {
                        const uint16_t b = static_cast<uint16_t>(4u + ti * 18u);
                        surf_draw_tex_tri(dev, dst, tex, nullptr, false,
                                          static_cast<int32_t>(arg(b + 0)),  static_cast<int32_t>(arg(b + 1)),  0, arg(b + 2),
                                          static_cast<int32_t>(arg(b + 3)),  static_cast<int32_t>(arg(b + 4)),  static_cast<int32_t>(arg(b + 5)),
                                          static_cast<int32_t>(arg(b + 6)),  static_cast<int32_t>(arg(b + 7)),  0, arg(b + 8),
                                          static_cast<int32_t>(arg(b + 9)),  static_cast<int32_t>(arg(b + 10)), static_cast<int32_t>(arg(b + 11)),
                                          static_cast<int32_t>(arg(b + 12)), static_cast<int32_t>(arg(b + 13)), 0, arg(b + 14),
                                          static_cast<int32_t>(arg(b + 15)), static_cast<int32_t>(arg(b + 16)), static_cast<int32_t>(arg(b + 17)), rs);
                    }
                }
            }
        } else if (op == abi::GpuCmdOp::k3dDrawTexTrisZ && words >= 4u) {
            SurfaceView dst{}, tex{}, zbuf{};
            const uint32_t tri_cnt = arg(3);
            const bool req_z = ((cctx.state_flags & (abi::k3dStateDepthTest | abi::k3dStateStencilTest)) != 0u) &&
                               cctx.zbuf_handle != 0u;
            const bool z_write = (cctx.state_flags & abi::k3dStateDepthWrite) != 0u;
            if (static_cast<uint64_t>(tri_cnt) * 21u <= static_cast<uint64_t>(words - 4u)) {
                if (!resolve_surface(dev, arg(1), &dst, cctx.client_pid, cctx.client_uid) ||
                    dst.bpp != 32u || !valid_surface_bounds(dev, dst) ||
                    !resolve_surface(dev, arg(2), &tex, cctx.client_pid, cctx.client_uid) ||
                    !valid_surface_bounds(dev, tex)) {
                    return abi::kErrInval;
                }
                if (req_z && (!resolve_surface(dev, cctx.zbuf_handle, &zbuf, cctx.client_pid, cctx.client_uid) ||
                              !valid_zbuf_for_dst(dev, dst, zbuf))) {
                    return abi::kErrInval;
                }
                gpu::core::util::SwRasterState rs{};
                if (apply_3d_scissor_for_dst(dev, cctx, dst, rs)) {
                    const bool use_z = req_z && zbuf.is_vram;
                    if (g_hw3d_enabled && dst.is_vram && tex.is_vram && (!req_z || zbuf.is_vram) && dev->hw_draw_tex_tris) {
                        set_tex_meta(dev, 0u, tex);
                        if (dev->hw_draw_tex_tris(dev, dst.vram_off, dst.stride,
                                                  use_z ? zbuf.vram_off : 0xFFFFFFFFu, z_write,
                                                  tex.vram_off, tex.width, tex.height,
                                                  reinterpret_cast<const abi::GpuTexVertex3dZ*>(cmd + 16u), tri_cnt)) {
                            off += static_cast<size_t>(words) * 4u;
                            continue;
                        }
                    }
                    for (uint32_t ti = 0; ti < tri_cnt; ++ti) {
                        const uint16_t b = static_cast<uint16_t>(4u + ti * 21u);
                        surf_draw_tex_tri(dev, dst, tex, req_z ? &zbuf : nullptr, z_write,
                                          static_cast<int32_t>(arg(b + 0)),  static_cast<int32_t>(arg(b + 1)),  static_cast<int32_t>(arg(b + 2)),  arg(b + 3),
                                          static_cast<int32_t>(arg(b + 4)),  static_cast<int32_t>(arg(b + 5)),  static_cast<int32_t>(arg(b + 6)),
                                          static_cast<int32_t>(arg(b + 7)),  static_cast<int32_t>(arg(b + 8)),  static_cast<int32_t>(arg(b + 9)),  arg(b + 10),
                                          static_cast<int32_t>(arg(b + 11)), static_cast<int32_t>(arg(b + 12)), static_cast<int32_t>(arg(b + 13)),
                                          static_cast<int32_t>(arg(b + 14)), static_cast<int32_t>(arg(b + 15)), static_cast<int32_t>(arg(b + 16)), arg(b + 17),
                                          static_cast<int32_t>(arg(b + 18)), static_cast<int32_t>(arg(b + 19)), static_cast<int32_t>(arg(b + 20)), rs);
                    }
                }
            }
        } else if (op == abi::GpuCmdOp::k3dDrawDualTexTrisZ && words >= 6u) {
            SurfaceView dst{}, tex0{}, tex1{}, zbuf{};
            const uint32_t tex1_fl = arg(4);
            const uint32_t tri_cnt = arg(5);
            const bool req_z = ((cctx.state_flags & (abi::k3dStateDepthTest | abi::k3dStateStencilTest)) != 0u) &&
                               cctx.zbuf_handle != 0u;
            const bool z_write = (cctx.state_flags & abi::k3dStateDepthWrite) != 0u;
            if (static_cast<uint64_t>(tri_cnt) * 27u <= static_cast<uint64_t>(words - 6u)) {
                if (!resolve_surface(dev, arg(1), &dst, cctx.client_pid, cctx.client_uid) ||
                    dst.bpp != 32u || !valid_surface_bounds(dev, dst) ||
                    !resolve_surface(dev, arg(2), &tex0, cctx.client_pid, cctx.client_uid) ||
                    !valid_surface_bounds(dev, tex0) ||
                    !resolve_surface(dev, arg(3), &tex1, cctx.client_pid, cctx.client_uid) ||
                    !valid_surface_bounds(dev, tex1)) {
                    return abi::kErrInval;
                }
                if (req_z && (!resolve_surface(dev, cctx.zbuf_handle, &zbuf, cctx.client_pid, cctx.client_uid) ||
                              !valid_zbuf_for_dst(dev, dst, zbuf))) {
                    return abi::kErrInval;
                }
                gpu::core::util::SwRasterState rs0{};
                if (apply_3d_scissor_for_dst(dev, cctx, dst, rs0)) {
                    const bool use_z = req_z && zbuf.is_vram;
                    const auto* verts = reinterpret_cast<const abi::GpuDualTexVertex3dZ*>(cmd + 24u);
                    if (g_hw3d_enabled && dst.is_vram && tex0.is_vram && tex1.is_vram && (!req_z || zbuf.is_vram) &&
                        dev->hw_draw_dual_tex_tris) {
                        set_tex_meta(dev, 0u, tex0);
                        set_tex_meta(dev, 1u, tex1);
                        if (dev->hw_draw_dual_tex_tris(dev, dst.vram_off, dst.stride,
                                                       use_z ? zbuf.vram_off : 0xFFFFFFFFu, z_write,
                                                       tex0.vram_off, tex0.width, tex0.height,
                                                       tex1.vram_off, tex1.width, tex1.height,
                                                       tex1_fl, verts, tri_cnt)) {
                            off += static_cast<size_t>(words) * 4u;
                            continue;
                        }
                    }
                    const auto rs1 = make_sw_rs_tex1(rs0, tex1_fl);
                    for (uint32_t ti = 0; ti < tri_cnt; ++ti) {
                        const auto& v0 = verts[ti * 3u + 0u];
                        const auto& v1 = verts[ti * 3u + 1u];
                        const auto& v2 = verts[ti * 3u + 2u];
                        surf_draw_tex_tri(dev, dst, tex0, req_z ? &zbuf : nullptr, z_write,
                                          v0.x, v0.y, v0.z, v0.rgb, v0.u0, v0.v0, v0.q,
                                          v1.x, v1.y, v1.z, v1.rgb, v1.u0, v1.v0, v1.q,
                                          v2.x, v2.y, v2.z, v2.rgb, v2.u0, v2.v0, v2.q, rs0);
                        surf_draw_tex_tri(dev, dst, tex1, req_z ? &zbuf : nullptr, false,
                                          v0.x, v0.y, v0.z, 0xFFFFFFFFu, v0.u1, v0.v1, v0.q,
                                          v1.x, v1.y, v1.z, 0xFFFFFFFFu, v1.u1, v1.v1, v1.q,
                                          v2.x, v2.y, v2.z, 0xFFFFFFFFu, v2.u1, v2.v1, v2.q, rs1);
                    }
                }
            }
        } else if (op == abi::GpuCmdOp::k3dDrawTexTrisF && words >= 4u) {
            SurfaceView dst{}, tex{}, zbuf{};
            const uint32_t tri_cnt = arg(3);
            const bool req_z = ((cctx.state_flags & (abi::k3dStateDepthTest | abi::k3dStateStencilTest)) != 0u) &&
                               cctx.zbuf_handle != 0u;
            const bool z_write = (cctx.state_flags & abi::k3dStateDepthWrite) != 0u;
            if (static_cast<uint64_t>(tri_cnt) * 24u <= static_cast<uint64_t>(words - 4u)) {
                if (!resolve_surface(dev, arg(1), &dst, cctx.client_pid, cctx.client_uid) ||
                    dst.bpp != 32u || !valid_surface_bounds(dev, dst) ||
                    !resolve_surface(dev, arg(2), &tex, cctx.client_pid, cctx.client_uid) ||
                    !valid_surface_bounds(dev, tex)) {
                    return abi::kErrInval;
                }
                if (req_z && (!resolve_surface(dev, cctx.zbuf_handle, &zbuf, cctx.client_pid, cctx.client_uid) ||
                              !valid_zbuf_for_dst(dev, dst, zbuf))) {
                    return abi::kErrInval;
                }
                gpu::core::util::SwRasterState rs{};
                if (apply_3d_scissor_for_dst(dev, cctx, dst, rs)) {
                    const bool use_z = req_z && zbuf.is_vram;
                    const auto* verts = reinterpret_cast<const abi::GpuWarpVtx1F*>(cmd + 16u);
                    if (g_hw3d_enabled && dst.is_vram && tex.is_vram && (!req_z || zbuf.is_vram) && dev->hw_draw_tex_tris_f) {
                        set_tex_meta(dev, 0u, tex);
                        if (dev->hw_draw_tex_tris_f(dev, dst.vram_off, dst.stride,
                                                    use_z ? zbuf.vram_off : 0xFFFFFFFFu, z_write,
                                                    tex.vram_off, tex.width, tex.height,
                                                    verts, tri_cnt)) {
                            off += static_cast<size_t>(words) * 4u;
                            continue;
                        }
                    }
                    for (uint32_t ti = 0; ti < tri_cnt; ++ti) {
                        const auto& v0 = verts[ti * 3u + 0u];
                        const auto& v1 = verts[ti * 3u + 1u];
                        const auto& v2 = verts[ti * 3u + 2u];
                        surf_draw_tex_tri(dev, dst, tex, req_z ? &zbuf : nullptr, z_write,
                                          gpu::core::util::sw_f2i(v0.x), gpu::core::util::sw_f2i(v0.y),
                                          warp_z_to_z16(v0.z), v0.color,
                                          warp_uv_to_16(v0.u0), warp_uv_to_16(v0.v0), warp_rhw_to_q16(v0.rhw),
                                          gpu::core::util::sw_f2i(v1.x), gpu::core::util::sw_f2i(v1.y),
                                          warp_z_to_z16(v1.z), v1.color,
                                          warp_uv_to_16(v1.u0), warp_uv_to_16(v1.v0), warp_rhw_to_q16(v1.rhw),
                                          gpu::core::util::sw_f2i(v2.x), gpu::core::util::sw_f2i(v2.y),
                                          warp_z_to_z16(v2.z), v2.color,
                                          warp_uv_to_16(v2.u0), warp_uv_to_16(v2.v0), warp_rhw_to_q16(v2.rhw), rs);
                    }
                }
            }
        } else if (op == abi::GpuCmdOp::k3dDrawDualTexTrisF && words >= 6u) {
            SurfaceView dst{}, tex0{}, tex1{}, zbuf{};
            const uint32_t tex1_fl = arg(4);
            const uint32_t tri_cnt = arg(5);
            const bool req_z = ((cctx.state_flags & (abi::k3dStateDepthTest | abi::k3dStateStencilTest)) != 0u) &&
                               cctx.zbuf_handle != 0u;
            const bool z_write = (cctx.state_flags & abi::k3dStateDepthWrite) != 0u;
            if (static_cast<uint64_t>(tri_cnt) * 30u <= static_cast<uint64_t>(words - 6u)) {
                if (!resolve_surface(dev, arg(1), &dst, cctx.client_pid, cctx.client_uid) ||
                    dst.bpp != 32u || !valid_surface_bounds(dev, dst) ||
                    !resolve_surface(dev, arg(2), &tex0, cctx.client_pid, cctx.client_uid) ||
                    !valid_surface_bounds(dev, tex0) ||
                    !resolve_surface(dev, arg(3), &tex1, cctx.client_pid, cctx.client_uid) ||
                    !valid_surface_bounds(dev, tex1)) {
                    return abi::kErrInval;
                }
                if (req_z && (!resolve_surface(dev, cctx.zbuf_handle, &zbuf, cctx.client_pid, cctx.client_uid) ||
                              !valid_zbuf_for_dst(dev, dst, zbuf))) {
                    return abi::kErrInval;
                }
                gpu::core::util::SwRasterState rs0{};
                if (apply_3d_scissor_for_dst(dev, cctx, dst, rs0)) {
                    const bool use_z = req_z && zbuf.is_vram;
                    const auto* verts = reinterpret_cast<const abi::GpuWarpVtx2F*>(cmd + 24u);
                    if (g_hw3d_enabled && dst.is_vram && tex0.is_vram && tex1.is_vram && (!req_z || zbuf.is_vram) &&
                        dev->hw_draw_dual_tex_tris_f) {
                        set_tex_meta(dev, 0u, tex0);
                        set_tex_meta(dev, 1u, tex1);
                        if (dev->hw_draw_dual_tex_tris_f(dev, dst.vram_off, dst.stride,
                                                         use_z ? zbuf.vram_off : 0xFFFFFFFFu, z_write,
                                                         tex0.vram_off, tex0.width, tex0.height,
                                                         tex1.vram_off, tex1.width, tex1.height,
                                                         tex1_fl, verts, tri_cnt)) {
                            off += static_cast<size_t>(words) * 4u;
                            continue;
                        }
                    }
                    const auto rs1 = make_sw_rs_tex1(rs0, tex1_fl);
                    for (uint32_t ti = 0; ti < tri_cnt; ++ti) {
                        const auto& v0 = verts[ti * 3u + 0u];
                        const auto& v1 = verts[ti * 3u + 1u];
                        const auto& v2 = verts[ti * 3u + 2u];
                        const int32_t x0 = gpu::core::util::sw_f2i(v0.x), y0 = gpu::core::util::sw_f2i(v0.y),
                                      z0 = warp_z_to_z16(v0.z), q0 = warp_rhw_to_q16(v0.rhw);
                        const int32_t x1 = gpu::core::util::sw_f2i(v1.x), y1 = gpu::core::util::sw_f2i(v1.y),
                                      z1 = warp_z_to_z16(v1.z), q1 = warp_rhw_to_q16(v1.rhw);
                        const int32_t x2 = gpu::core::util::sw_f2i(v2.x), y2 = gpu::core::util::sw_f2i(v2.y),
                                      z2 = warp_z_to_z16(v2.z), q2 = warp_rhw_to_q16(v2.rhw);
                        surf_draw_tex_tri(dev, dst, tex0, req_z ? &zbuf : nullptr, z_write,
                                          x0, y0, z0, v0.color, warp_uv_to_16(v0.u0), warp_uv_to_16(v0.v0), q0,
                                          x1, y1, z1, v1.color, warp_uv_to_16(v1.u0), warp_uv_to_16(v1.v0), q1,
                                          x2, y2, z2, v2.color, warp_uv_to_16(v2.u0), warp_uv_to_16(v2.v0), q2, rs0);
                        surf_draw_tex_tri(dev, dst, tex1, req_z ? &zbuf : nullptr, false,
                                          x0, y0, z0, 0xFFFFFFFFu, warp_uv_to_16(v0.u1), warp_uv_to_16(v0.v1), q0,
                                          x1, y1, z1, 0xFFFFFFFFu, warp_uv_to_16(v1.u1), warp_uv_to_16(v1.v1), q1,
                                          x2, y2, z2, 0xFFFFFFFFu, warp_uv_to_16(v2.u1), warp_uv_to_16(v2.v1), q2, rs1);
                    }
                }
            }
        } else if (op == abi::GpuCmdOp::k3dSetAlphaFunc && words >= 3u) {
            cctx.alpha_func = arg(1);
            cctx.alpha_ref = static_cast<uint8_t>(arg(2) & 0xFFu);
            if (dev->hw_set_alpha_func) {
                dev->hw_set_alpha_func(dev, cctx.alpha_func, cctx.alpha_ref);
            }
        } else if (op == abi::GpuCmdOp::k3dSetFog && words >= 3u) {
            cctx.fog_enabled = (arg(1) != 0u);
            cctx.fog_rgb = arg(2) & 0x00FFFFFFu;
            if (dev->hw_set_fog) {
                dev->hw_set_fog(dev, cctx.fog_enabled, cctx.fog_rgb);
            }
        } else if (op == abi::GpuCmdOp::kTexCopy && words >= 11u) {
            SurfaceView tex{}, src{};
            const uint32_t lvl = arg(2), dx = arg(3), dy = arg(4), sx = arg(6), sy = arg(7), w = arg(8), h = arg(9);
            const bool flip = (arg(10) & abi::kTexCopyFlipY) != 0u;
            const uint32_t base = (arg(10) & abi::kTexCopyBaseMask) >> abi::kTexCopyBaseShift;
            uint32_t to, lw, lh, tp;
            if (!resolve_surface(dev, arg(1), &tex, cctx.client_pid, cctx.client_uid) ||
                !resolve_surface(dev, arg(5), &src, cctx.client_pid, cctx.client_uid) ||
                !valid_surface_bounds(dev, tex) || !valid_surface_bounds(dev, src) || src.bpp != 32u ||
                (tex.bpp != 16u && tex.bpp != 32u) || !tex_level(tex, lvl, to, lw, lh, tp) || !w || !h ||
                dx > lw || w > lw - dx || dy > lh || h > lh - dy || sx > src.width || w > src.width - sx ||
                sy > src.height || h > src.height - sy) {
                return abi::kErrInval;
            }
            const bool hw = base == abi::kTexCopyBaseRgba && tex.is_vram && src.is_vram && dev->hw_tex_copy &&
                            dev->hw_tex_copy(dev, tex.vram_off + to, tp, lh, tex.tex_fmt, dx, dy, src.vram_off,
                                             src.stride, src.height, sx, sy, w, h, flip);
            if (!hw) {
                if ((tex.is_vram || src.is_vram) && dev->hw_wait_idle) dev->hw_wait_idle(dev);
                for (uint32_t r = 0; r < h; ++r) {
                    const volatile uint32_t* srow = src.pixels + uint64_t{sy + (flip ? h - 1u - r : r)} * src.stride + sx;
                    for (uint32_t c = 0; c < w; ++c)
                        tex_store(tex, to, (dy + r) * tp + dx + c, texel_to_base(abi::le32_to_cpu(srow[c]), base));
                }
            }
        } else if (op == abi::GpuCmdOp::kTexGenMips && words >= 2u) {
            SurfaceView tex{};
            if (!resolve_surface(dev, arg(1), &tex, cctx.client_pid, cctx.client_uid) || !valid_surface_bounds(dev, tex) ||
                (tex.bpp != 16u && tex.bpp != 32u)) {
                return abi::kErrInval;
            }
            bool synced = false;
            for (uint32_t l = 1u; l < tex.mip_levels; ++l)
                if (!tex_downsample(dev, tex, l, synced)) break;
        } else if (op == abi::GpuCmdOp::kTexUpload16 && words >= 7u) {
            SurfaceView tex{};
            const uint32_t lvl = arg(2), x = arg(3), y = arg(4), w = arg(5), h = arg(6);
            const uint64_t need_words = (static_cast<uint64_t>(w) * static_cast<uint64_t>(h) + 1u) / 2u;
            if (w > 0u && h > 0u && need_words <= static_cast<uint64_t>(words - 7u) &&
                resolve_surface(dev, arg(1), &tex, cctx.client_pid, cctx.client_uid) && tex.bpp == 16u) {
                const uint32_t lw = (tex.width >> lvl) ? (tex.width >> lvl) : 1u;
                const uint32_t lh = (tex.height >> lvl) ? (tex.height >> lvl) : 1u;
                const uint32_t lstride = (lvl == 0u) ? tex.stride : lw;
                const uint32_t byte_off = (lvl == 0u) ? 0u : tex.mip_rel[lvl - 1u];
                if (lvl < tex.mip_levels &&
                    x <= lw && w <= lw - x && y <= lh && h <= lh - y) {
                    const auto* src16 = reinterpret_cast<const uint16_t*>(cmd + 28u);
                    if (tex.is_vram && dev->hw_upload_tex16 &&
                        dev->hw_upload_tex16(dev, tex.vram_off + byte_off, lstride, lh, x, y, w, h, src16)) {
                        off += static_cast<size_t>(words) * 4u;
                        continue;
                    }
                    if (tex.is_vram && dev->hw_wait_idle) dev->hw_wait_idle(dev);
                    auto* base16 = reinterpret_cast<volatile uint16_t*>(
                        reinterpret_cast<volatile uint8_t*>(tex.pixels) + byte_off);
                    for (uint32_t row = 0; row < h; ++row) {
                        volatile uint16_t* drow = base16 + (y + row) * lstride + x;
                        for (uint32_t col = 0; col < w; ++col) {
                            drow[col] = src16[row * w + col];
                        }
                    }
                }
            }
        } else if (op == abi::GpuCmdOp::kTexUploadLevel && words >= 7u) {
            SurfaceView tex{};
            const uint32_t lvl = arg(2), x = arg(3), y = arg(4), w = arg(5), h = arg(6);
            if (w > 0u && h > 0u &&
                static_cast<uint64_t>(w) * static_cast<uint64_t>(h) <= static_cast<uint64_t>(words - 7u) &&
                resolve_surface(dev, arg(1), &tex, cctx.client_pid, cctx.client_uid) && tex.bpp == 32u) {
                const uint32_t lw = (tex.width >> lvl) ? (tex.width >> lvl) : 1u;
                const uint32_t lh = (tex.height >> lvl) ? (tex.height >> lvl) : 1u;
                const uint32_t lstride = (lvl == 0u) ? tex.stride : lw;
                const uint32_t byte_off = (lvl == 0u) ? 0u : tex.mip_rel[lvl - 1u];
                if (lvl < tex.mip_levels &&
                    x <= lw && w <= lw - x && y <= lh && h <= lh - y) {
                    bool hw_ok = false;
                    if (dev->hw_upload_tex && tex.is_vram) {
                        uint32_t tmp[512];
                        const uint32_t tw = (w <= 512u) ? w : 512u;
                        const uint32_t srows = (tw > 0u) ? (512u / tw) : 1u;
                        hw_ok = true;
                        for (uint32_t sy = 0u; sy < h && hw_ok; sy += srows) {
                            const uint32_t rh = (sy + srows <= h) ? srows : (h - sy);
                            for (uint32_t sx = 0u; sx < w && hw_ok; sx += tw) {
                                const uint32_t rw = (sx + tw <= w) ? tw : (w - sx);
                                for (uint32_t rr = 0u; rr < rh; ++rr) {
                                    for (uint32_t rc = 0u; rc < rw; ++rc) {
                                        tmp[rr * rw + rc] = arg(static_cast<uint16_t>(7u + (sy + rr) * w + (sx + rc)));
                                    }
                                }
                                if (!dev->hw_upload_tex(dev, tex.vram_off + byte_off, lstride, lh,
                                                        x + sx, y + sy, rw, rh, tmp)) {
                                    hw_ok = false;
                                }
                            }
                        }
                    }
                    if (!hw_ok) {
                        if (tex.is_vram && dev->hw_wait_idle) dev->hw_wait_idle(dev);
                        auto* base32 = reinterpret_cast<volatile uint32_t*>(
                            reinterpret_cast<volatile uint8_t*>(tex.pixels) + byte_off);
                        for (uint32_t row = 0; row < h; ++row) {
                            volatile uint32_t* drow = base32 + (y + row) * lstride + x;
                            for (uint32_t col = 0; col < w; ++col) {
                                drow[col] = abi::cpu_to_le32(arg(static_cast<uint16_t>(7u + row * w + col)));
                            }
                        }
                    }
                }
            }
        } else if (op == abi::GpuCmdOp::k3dSetStencil && words >= 8u) {
            cctx.stencil_func = arg(1);
            cctx.stencil_ref = static_cast<uint8_t>(arg(2) & 0xFFu);
            cctx.stencil_mask = static_cast<uint8_t>(arg(3) & 0xFFu);
            cctx.stencil_writemask = static_cast<uint8_t>(arg(4) & 0xFFu);
            cctx.stencil_sfail = arg(5);
            cctx.stencil_zfail = arg(6);
            cctx.stencil_zpass = arg(7);
            if (dev->hw_set_stencil) {
                dev->hw_set_stencil(dev, cctx.stencil_func, cctx.stencil_ref, cctx.stencil_mask,
                                    cctx.stencil_writemask, cctx.stencil_sfail, cctx.stencil_zfail,
                                    cctx.stencil_zpass);
            }
        } else if (op == abi::GpuCmdOp::k3dClearDepthStencil && words >= 4u) {
            SurfaceView zbuf{};
            const uint32_t z24_s8 = arg(2);
            const uint32_t cmask  = arg(3);
            if (resolve_surface(dev, arg(1), &zbuf, cctx.client_pid, cctx.client_uid) && zbuf.bpp == 32u) {
                if (!(g_hw3d_enabled && zbuf.is_vram && dev->hw_clear_z24s8 &&
                      dev->hw_clear_z24s8(dev, zbuf.vram_off, zbuf.stride, zbuf.width, zbuf.height, z24_s8, cmask))) {
                    const uint32_t wmask = ((cmask & 1u) ? 0x00FFFFFFu : 0u) | ((cmask & 2u) ? 0xFF000000u : 0u);
                    if (wmask != 0u && zbuf.pixels) {
                        for (uint32_t row = 0; row < zbuf.height; ++row) {
                            volatile uint32_t* drow = zbuf.pixels + row * zbuf.stride;
                            for (uint32_t col = 0; col < zbuf.width; ++col) {
                                const uint32_t cur = abi::le32_to_cpu(drow[col]);
                                drow[col] = abi::cpu_to_le32((cur & ~wmask) | (z24_s8 & wmask));
                            }
                        }
                    }
                }
            }
        }
        off += static_cast<size_t>(words) * 4u;
    }
    return 0;
}

} // namespace

static void gpu_release(fb::FbDev* dev, uint64_t off, uint64_t bytes, bool sys) {
    if (!sys) return g_vram_heap.release(off, bytes);
    if (dev->hw_sys_give) dev->hw_sys_give(dev, off);
}

// Returns retired ranges, in the order of their tokens, to the heap: those whose token passed, all of them when `all`
// (waiting for the GPU).
// Without the fence hooks (a lost channel withdraws them) the GPU no longer runs.
static void vram_reap(fb::FbDev* dev, bool all) {
    if (all && g_retiring.size() && dev->hw_wait_idle) dev->hw_wait_idle(dev);
    size_t n = 0;
    for (; n < g_retiring.size(); ++n) {
        const Retiring r = g_retiring[n];
        if (!all && dev->hw_fence_passed && !dev->hw_fence_passed(dev, r.token)) break;
        if (dev->hw_vram_free) dev->hw_vram_free(dev, r.vram_off, r.alloc_sz);
        gpu_release(dev, r.alloc, r.alloc_sz, r.sys);
    }
    if (!n) return;
    for (size_t i = n; i < g_retiring.size(); ++i) g_retiring[i - n] = g_retiring[i];
    while (n--) g_retiring.pop();
}

// Also the driver's own allocations: no reaping here, hw_vram_free must not run inside the driver
static bool vram_take(fb::FbDev* dev, uint64_t bytes, uint64_t align, uint64_t& off) {
    if (!dev->pixels) return false;
    if (!g_vram_heap_ready) {
        const uint64_t base = (dev->fb_bytes + 4095u) & ~uint64_t{4095};
        const uint64_t total = vram_total(dev);
        g_vram_heap_ready = true;
        if (total > base && !g_vram_heap.init(base, total - base)) return false;
    }
    off = g_vram_heap.alloc(bytes, align);
    return off != 0;
}

static void vram_give(fb::FbDev*, uint64_t off, uint64_t bytes) { g_vram_heap.release(off, bytes); }

// Offscreen VRAM for BOs and the 2D engine; returns false when the device has none (or it is exhausted).
bool gpusrv::vram_alloc(fb::FbDev* dev, uint64_t bytes, uint64_t& off, uint64_t align) {
    vram_reap(dev, false);
    if (vram_take(dev, bytes, align, off)) return true;
    if (g_retiring.size()) vram_reap(dev, true);
    while (!vram_take(dev, bytes, align, off))
        if (!dev->hw_vram_reclaim || !dev->hw_vram_reclaim(dev)) return false;
    return true;
}

void gpusrv::vram_free(uint64_t off, uint64_t bytes) { g_vram_heap.release(off, bytes); }

namespace {

// The pool grows by committed mappings: a BO the free memory cannot back fails here (GL_OUT_OF_MEMORY) instead of
// a demand fault killing gpu-srv later. Steps stay small so free memory is not tied up ahead of use.
bool slab_alloc(abi::IoRing& ring, uint64_t bytes, uint64_t& va) {
    va = g_slab_heap.alloc(bytes);
    if (va) return true;
    const uint64_t step = bytes < kPoolMinBytes ? kPoolMinBytes : bytes;
    uint64_t sva = 0;
    abi::Sqe mp = usr::make_sqe(abi::OpCode::kMap, 0, 0, static_cast<uint32_t>(step), abi::kProtRead | abi::kProtWrite, 202);
    mp.aux[0] = reinterpret_cast<uintptr_t>(&sva);
    if (usr::ring_call(ring, mp) != 0 || !sva) return false;
    g_slab_heap.release(sva, step);
    va = g_slab_heap.alloc(bytes);
    return va != 0;
}

// Typed pipe texture: validates dimensions and computes the size in the driver's layout.
bool texture_desc(const fb::FbDev* dev, const abi::DrmReq& req, const gpusrv::PipeClient* pc, gpu::pipe::Texture& t, uint64_t& bytes) {
    using abi::PipeTexTarget;
    t = {};
    t.fmt = static_cast<abi::PipeFmt>(req.fmt);
    t.target = static_cast<PipeTexTarget>(req.target);
    t.width = req.width, t.height = req.height ? req.height : 1, t.depth = req.depth ? req.depth : 1;
    t.levels = req.levels ? req.levels : 1, t.samples = req.pitch ? req.pitch : 1;
    if (!gpu::pipe::fmt_is_texture(t.fmt) || t.target > PipeTexTarget::kRect || !t.width || t.width > 16384 ||
        t.height > 16384 || t.depth > 2048)
        return false;
    uint32_t max_levels = 1;
    for (uint32_t m = t.width | t.height | (t.target == PipeTexTarget::k3D ? t.depth : 0); m > 1; m >>= 1) ++max_levels;
    const bool one_d = t.target == PipeTexTarget::k1D || t.target == PipeTexTarget::k1DArray;
    const bool cube = t.target == PipeTexTarget::kCube || t.target == PipeTexTarget::kCubeArray;
    const bool layered = t.target == PipeTexTarget::k1DArray || t.target == PipeTexTarget::k2DArray || cube ||
                         t.target == PipeTexTarget::k3D;
    if (t.levels > max_levels || (one_d && t.height != 1) || (!layered && t.depth != 1) ||
        (cube && (t.width != t.height || t.depth % 6)) || (t.target == PipeTexTarget::kRect && t.levels != 1) ||
        (gpu::pipe::fmt_info(t.fmt).kind == gpu::pipe::kDepth && t.target == PipeTexTarget::k3D))
        return false;
    if (t.samples > 1) {
        abi::PipeCaps caps;
        gpusrv::pipe_caps(const_cast<fb::FbDev*>(dev), caps, pc);
        if (t.samples > gpu::pipe::kMaxSamples || (t.samples & (t.samples - 1)) || !(caps.sample_counts & t.samples) ||
            t.levels != 1 || (t.target != PipeTexTarget::k2D && t.target != PipeTexTarget::k2DArray) ||
            gpu::pipe::fmt_info(t.fmt).compressed)
            return false;
    }
    const bool fixed = gpusrv::pipe_is_fixed(pc);
    bytes = (dev->pipe_draw || fixed) && dev->pipe_tex_size ? dev->pipe_tex_size(const_cast<fb::FbDev*>(dev), t) : 0;
    t.driver_layout = bytes != 0;
    if (!bytes && (fixed || (t.samples > 1 && dev->pipe_draw))) return false;
    if (!t.driver_layout) bytes = gpu::pipe::linear_size(t.fmt, t.target, t.width, t.height, t.depth, t.levels, t.samples);
    // Single-level single-sample 2D depth in the driver's depth/stencil layout
    if (!t.driver_layout && t.levels == 1 && t.depth == 1 && t.samples == 1 &&
        (t.target == PipeTexTarget::k2D || t.target == PipeTexTarget::kRect)) {
        const uint64_t zb = gpusrv::zs_layout_bytes(dev, t.fmt, t.width, t.height,
                                                    t.width * gpu::pipe::fmt_info(t.fmt).bytes);
        t.driver_zs = zb != 0;
        if (zb > bytes) bytes = zb;
    }
    t.serial = ++g_tex_serial;
    return bytes && bytes <= kMaxBoBytes;
}

enum class BoHome : uint8_t { kVram, kSystem, kShm }; // VRAM falls back to system memory, kShm is one page the client maps

// Pipe BOs and 2D surfaces live in VRAM only for a driver that executes pipe draws; the software tier reads system memory.
constexpr BoHome bo_home(uint32_t flags, bool pipe_driver, bool host_2d) {
    if (flags & (abi::kGemFlagVram | abi::kGemFlagScanout | abi::kGemFlagDepth | abi::kGemFlagDepth24S8)) return BoHome::kVram;
    const bool pipe_bo = flags & (abi::kGemFlagBuffer | abi::kGemFlagTexture);
    const bool surface_2d = !pipe_bo && (flags & abi::kGemFlag2d) && !(flags & abi::kGemFlagShm);
    if (pipe_driver && (pipe_bo || (surface_2d && !host_2d))) return BoHome::kVram;
    return pipe_bo || surface_2d ? BoHome::kSystem : BoHome::kShm;
}
static_assert(bo_home(abi::kGemFlagBuffer, false, false) == BoHome::kSystem && bo_home(abi::kGemFlagTexture, false, false) == BoHome::kSystem);
static_assert(bo_home(abi::kGemFlagBuffer, true, true) == BoHome::kVram && bo_home(abi::kGemFlagDepth, false, false) == BoHome::kVram);
static_assert(bo_home(abi::kGemFlag2d, true, true) == BoHome::kSystem && bo_home(abi::kGemFlag2d, true, false) == BoHome::kVram);
static_assert(bo_home(0, false, false) == BoHome::kShm && bo_home(abi::kGemFlag2d | abi::kGemFlagShm, true, false) == BoHome::kShm);

void gem_create(abi::IoRing& ring, fb::FbDev* dev, DrmClientCtx& cctx, const abi::DrmReq& request, abi::DrmResp& resp) {
    abi::DrmReq req = request;
    const bool is_2d = (req.flags & abi::kGemFlag2d) && !(req.flags & (abi::kGemFlagBuffer | abi::kGemFlagTexture));
    // A host GPU takes every VRAM surface of the display's size for its one back buffer.
    const bool host_2d = is_2d && dev->pipe_2d_host;
    if (is_2d) req.flags &= abi::kGemFlag2d | abi::kGemFlagShm | (host_2d ? 0u : abi::kGemFlagVram);
    const bool pipe_bo = (req.flags & (abi::kGemFlagBuffer | abi::kGemFlagTexture)) != 0u;
    uint32_t w = req.width ? req.width : dev->width, h = req.height ? req.height : dev->height;
    uint32_t bpp = 32, pitch = 0;
    uint64_t bytes = 0;
    uint8_t tex_fmt = 0, mip_levels = 1;
    abi::Fmt2d fmt = abi::Fmt2d::kNative;
    uint32_t mip_rel[abi::kMaxTexLevels - 1]{};
    gpu::pipe::Texture tex;
    resp.status = abi::kErrInval;
    if (req.flags & abi::kGemFlagBuffer) {
        bytes = req.width, w = req.width, h = 1, bpp = 8, pitch = req.width;
        if (!bytes || bytes > kMaxBoBytes) return;
    } else if (req.flags & abi::kGemFlagTexture) {
        if (!texture_desc(dev, req, cctx.pipe, tex, bytes)) return;
        w = tex.width, h = tex.height;
        bpp = gpu::pipe::fmt_info(tex.fmt).bytes * 8u;
        pitch = gpu::pipe::fmt_info(tex.fmt).compressed ? 0u : tex.width * gpu::pipe::fmt_info(tex.fmt).bytes;
    } else if (is_2d) {
        fmt = static_cast<abi::Fmt2d>(req.fmt);
        if (!gpu::fmt2d_valid(fmt) || !req.width || !req.height || w > abi::kMaxTexDim || h > abi::kMaxTexDim) return;
        const gpu::Fmt2dInfo& f = gpu::fmt2d(fmt);
        // every renderer takes rows of 256 bytes, the CPU words (24-bit pixels: a multiple of both)
        const uint32_t unit = (dev->pipe_draw ? 256u : 8u) * (f.bpp == 24u ? 3u : 1u);
        pitch = req.pitch ? req.pitch : (static_cast<uint32_t>(f.row_bytes(w)) + unit - 1u) / unit * unit;
        bpp = f.bpp, bytes = uint64_t{pitch} * h;
        if (pitch < f.row_bytes(w) || pitch % f.bytes() || bytes > kMaxBoBytes) return;
    } else {
        tex_fmt = (req.flags & abi::kGemFlagFmtRgb565)   ? 1u
                : (req.flags & abi::kGemFlagFmtArgb4444) ? 2u
                : (req.flags & abi::kGemFlagFmtArgb1555) ? 3u : 0u;
        const bool is_z24s8 = (req.flags & abi::kGemFlagDepth24S8) != 0u;
        bpp = req.bpp ? req.bpp : (is_z24s8 ? 32u : (((req.flags & abi::kGemFlagDepth) || tex_fmt != 0u) ? 16u : 32u));
        if ((bpp != 16u && bpp != 32u) || w == 0 || h == 0 || w > abi::kMaxTexDim || h > abi::kMaxTexDim) return;
        uint64_t pitch64 = (w == dev->width && bpp == dev->bpp && (req.flags & abi::kGemFlagMipmap) == 0u)
                             ? uint64_t{dev->pitch} : uint64_t{w} * (bpp / 8u);
        const bool is_depth_bo = (req.flags & (abi::kGemFlagDepth | abi::kGemFlagDepth24S8)) != 0u;
        if (!is_depth_bo && (req.flags & abi::kGemFlagVram) != 0u && dev->tex_pitch_align > 1u) {
            const uint64_t align = uint64_t{dev->tex_pitch_align};
            pitch64 = (pitch64 + align - 1u) & ~(align - 1u);
        }
        bytes = pitch64 * h;
        // Full chain to 1x1 (GL floor rule); levels start 32-byte aligned
        if ((req.flags & abi::kGemFlagMipmap) != 0u) {
            uint32_t mw = w, mh = h;
            for (uint32_t l = 1u; mw > 1u || mh > 1u; ++l) {
                mw = mw > 1u ? mw >> 1 : 1u, mh = mh > 1u ? mh >> 1 : 1u;
                bytes = (bytes + 31u) & ~uint64_t{31};
                mip_rel[l - 1u] = static_cast<uint32_t>(bytes);
                bytes += uint64_t{mw} * mh * (bpp / 8u);
                mip_levels = static_cast<uint8_t>(l + 1u);
            }
        }
        pitch = static_cast<uint32_t>(pitch64);
        if (is_depth_bo && !(req.flags & abi::kGemFlagMipmap)) {
            const uint64_t zb = gpusrv::zs_layout_bytes(dev, is_z24s8 ? gpu::pipe::PipeFmt::kZ24UnormS8Uint
                                                                       : gpu::pipe::PipeFmt::kZ16Unorm, w, h, pitch, cctx.pipe);
            if (zb > bytes) bytes = zb;
        }
        if (bytes > kMaxBoBytes) return;
        if (!is_depth_bo)
            fmt = bpp == 32u ? ((req.flags & abi::kGemFlagScanout) ? abi::Fmt2d::kXrgb8888 : abi::Fmt2d::kArgb8888)
                : tex_fmt == 2u ? abi::Fmt2d::kArgb4444 : tex_fmt == 3u ? abi::Fmt2d::kArgb1555 : abi::Fmt2d::kRgb565;
    }
    size_t slot = g_gem_bos.size();
    for (size_t i = 0; i < g_gem_bos.size(); ++i)
        if (!g_gem_bos[i].used) { slot = i; break; }
    resp.status = abi::kErrNoMem;
    if (slot == g_gem_bos.size() && !g_gem_bos.push(GemBo{})) return;

    GemBo bo{};
    bo.used = true, bo.owner_pid = cctx.client_pid, bo.flags = req.flags;
    bo.width = w, bo.height = h, bo.pitch = pitch, bo.bpp = bpp, bo.size = static_cast<uint32_t>(bytes);
    bo.tex_fmt = tex_fmt, bo.fmt = fmt, bo.mip_levels = mip_levels, bo.tex = tex;
    for (uint32_t k = 0; k + 1u < mip_levels; ++k) bo.mip_rel[k] = mip_rel[k];
    const uint64_t aligned = (bytes + 4095u) & ~uint64_t{4095};
    // Fixed-function cards sample their own VRAM, the server reads vertices and indices.
    const bool fixed = pipe_bo && gpusrv::pipe_is_fixed(cctx.pipe), fixed_buf = fixed && (req.flags & abi::kGemFlagBuffer);
    const BoHome home = fixed_buf ? BoHome::kSystem : bo_home(req.flags, dev->pipe_draw || fixed, host_2d);
    const bool want_vram = home == BoHome::kVram;
    if (home != BoHome::kShm) {
        uint64_t off = 0, va = 0;
        bool front_taken = false;
        const bool flippable = !pipe_bo && bo.bpp == 32u && bytes >= dev->fb_bytes; // may become the scanout
        for (const GemBo& o : g_gem_bos) front_taken |= o.used && o.in_vram && !o.alloc_sz;
        if ((req.flags & abi::kGemFlagScanout) && !front_taken && bytes <= dev->fb_bytes && dev->pixels &&
            can_access_scanout(cctx.client_pid, cctx.client_uid)) {
            bo.in_vram = true, bo.vram_off = 0; // aliases the boot scanout, not heap-owned
        } else if (want_vram && gpusrv::vram_alloc(dev, aligned, off, flippable ? dev->scanout_align : 4096u)) {
            bo.in_vram = true, bo.alloc = off, bo.alloc_sz = aligned, bo.vram_off = off;
            if (is_2d) bo.flags |= abi::kGemFlagVram;
            // No data from the previous owner; drivers may also round reads up within the 4 KiB allocation.
            gpusrv::vram_zero(dev, off, aligned);
        } else if (uint8_t* cpu = nullptr; want_vram && pipe_bo && dev->hw_sys_take && dev->hw_sys_take(dev, aligned, off, cpu)) {
            static bool warned = false;
            if (!warned) warned = true, warn_bo_alloc(ring, "VRAM full, BO in system memory:", aligned);
            bo.in_vram = bo.sys = true, bo.alloc = bo.vram_off = off, bo.alloc_sz = aligned;
            bo.pixels = reinterpret_cast<volatile uint32_t*>(cpu);
        } else if (!(req.flags & abi::kGemFlagScanout) && !((req.flags & abi::kGemFlagTexture) && (dev->pipe_tex_vram || fixed)) &&
                   slab_alloc(ring, aligned, va)) {
            static bool warned = false;
            if (!warned && want_vram) warned = true, warn_bo_alloc(ring, "VRAM full, BO in system memory:", aligned);
            bo.flags &= ~abi::kGemFlagVram;
            bo.alloc = va, bo.alloc_sz = aligned;
            bo.pixels = reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(va));
            for (uint64_t i = 0; i < aligned / 4; ++i) bo.pixels[i] = 0;
        } else {
            static bool warned = false;
            if (!warned) warned = true, warn_bo_alloc(ring, "BO allocation failed:", aligned);
            return;
        }
        if (bo.in_vram && !bo.sys) {
            bo.pixels = dev->pixels + bo.vram_off / 4u;
        }
    } else {
        // SHM-backed zero-copy CPU-mappable BO (one page)
        if (bytes > 4096u) return;
        const int32_t sid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, 4096, 0, 201));
        char* va = (sid > 0) ? map_client_shm(ring, static_cast<uint32_t>(sid)) : nullptr;
        if (!va) return;
        for (size_t i = 0; i < 4096u; ++i) va[i] = 0;
        bo.flags |= abi::kGemFlagShm;
        bo.shm_id = static_cast<uint32_t>(sid);
        allow_client_shm(cctx, bo.shm_id);
        bo.pixels = reinterpret_cast<volatile uint32_t*>(va);
    }
    bo.handle = g_next_gem_handle++;
    g_gem_bos[slot] = bo;
    bo_account(bo, true);
    resp.status = 0;
    resp.handle = bo.handle, resp.width = bo.width, resp.height = bo.height, resp.pitch = bo.pitch, resp.bpp = bo.bpp;
    resp.size = bo.size, resp.shm_id = bo.shm_id, resp.vram_off = bo.in_vram && !bo.sys ? static_cast<uint32_t>(bo.vram_off) : 0u;
}

int32_t gem_close(abi::IoRing& ring, fb::FbDev* dev, uint32_t pid, uint32_t handle) {
    for (size_t i = 0; i < g_gem_bos.size(); ++i) {
        GemBo& bo = g_gem_bos[i];
        if (!bo.used || bo.handle != handle) continue;
        if (!bo_accessible(bo, pid)) return abi::kErrPerm;
        if (g_active_crtc_handle == handle) {
            g_active_crtc_handle = abi::kDrmHandleScanout;
            if (DrmClientCtx* c = find_drm_client(pid)) c->shown = abi::kDrmHandleScanout;
            if (bo.in_vram) (void)set_scanout(dev, 0u, false);
        }
        // The GPU may still read or write the range; it is reused only once idle.
        const uint64_t vbytes = bo.alloc_sz ? bo.alloc_sz : bo.size;
        bool deferred = false;
        if (bo.in_vram && bo.alloc_sz && dev->hw_fence && dev->hw_fence_passed)
            if (const uint64_t token = dev->hw_fence(dev)) deferred = g_retiring.push({bo.alloc, bo.alloc_sz, token, bo.vram_off, bo.sys});
        if (!deferred && bo.in_vram && dev->hw_vram_retire) {
            dev->hw_vram_retire(dev, bo.vram_off, vbytes);
        } else if (!deferred && bo.in_vram) {
            if (dev->hw_wait_idle) dev->hw_wait_idle(dev);
            if (dev->hw_vram_free) dev->hw_vram_free(dev, bo.vram_off, vbytes);
        }
        if (bo.is_kmap && bo.pixels)
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, reinterpret_cast<uintptr_t>(bo.pixels),
                                               (bo.size + 4095u) & ~4095u, 0, 203));
        if (bo.alloc_sz && !deferred) {
            if (bo.in_vram) gpu_release(dev, bo.alloc, bo.alloc_sz, bo.sys);
            else g_slab_heap.release(bo.alloc, bo.alloc_sz);
        }
        bo_account(bo, false);
        bo = GemBo{};
        return 0;
    }
    return abi::kErrNoEnt;
}

// The client that showed a surface last has gone: back to what the one before it showed.
void show_previous(fb::FbDev* dev) {
    const DrmClientCtx* last = nullptr;
    for (const DrmClientCtx& c : g_drm_clients)
        if (c.used && c.shown_turn != 0u && (!last || c.shown_turn > last->shown_turn)) last = &c;
    SurfaceView s{};
    if (!last || !resolve_surface(dev, last->shown, &s, last->client_pid, last->client_uid)) return;
    g_shown_turn = last->shown_turn;
    if (s.is_vram && set_scanout(dev, s.vram_off, false)) g_active_crtc_handle = last->shown;
}

void cleanup_drm_client(abi::IoRing& ring, fb::FbDev* dev, uint32_t pid) {
    if (pid == 0u) return;
    bool shows = false;
    for (size_t i = 0; i < g_gem_bos.size(); ++i) {
        if (g_gem_bos[i].used && g_gem_bos[i].owner_pid == pid) {
            gem_close(ring, dev, pid, g_gem_bos[i].handle);
        }
    }
    if (DrmClientCtx* c = find_drm_client(pid)) {
        if (c->pipe) gpusrv::pipe_client_destroy(dev, c->pipe);
        if (g_last_3d_pid == pid && dev && dev->hw_bind_shader) {
            dev->hw_bind_shader(dev, 0u, 0u);
            dev->hw_bind_shader(dev, 1u, 0u);
        }
        shows = c->shown_turn != 0u && c->shown_turn == g_shown_turn;
        g_work.forget(c->losses);
        *c = DrmClientCtx{};
    }
    if (shows) show_previous(dev);
    if (g_drm_master_pid == pid) g_drm_master_pid = 0u;
    if (g_last_3d_pid == pid) g_last_3d_pid = 0u;
    release_client_shms(ring, pid);
}

void handle_drm_req(abi::IoRing& ring, fb::FbDev* dev, DrmClientCtx& cctx, const char* buf, size_t len) {
    abi::DrmResp resp{};
    resp.status = abi::kErrInval;
    if (!dev || !buf || len < sizeof(abi::DrmReq)) {
        cctx.last_resp = resp;
        return;
    }
    abi::DrmReq req{};
    auto* dst_b = reinterpret_cast<uint8_t*>(&req);
    for (size_t i = 0; i < sizeof(req); ++i) dst_b[i] = static_cast<uint8_t>(buf[i]);

    resp.op = req.op;
    resp.width = dev->width;
    resp.height = dev->height;
    resp.pitch = dev->pitch;
    resp.bpp = dev->bpp;
    resp.caps = abi::kDrmCapDumbBuffer | abi::kDrmCapVramBo | abi::kDrmCapPageFlip | abi::kDrmCap2dAccel |
                (dev->hw_set_scanout ? abi::kDrmCapHwScanout : 0u) |
                (dev->hw_3d_accel ? abi::kDrmCap3dAccel : 0u) |
                (dev->hw_dual_tex ? abi::kDrmCapDualTex : 0u) |
                (dev->hw_warp1    ? abi::kDrmCapWarp1   : 0u) |
                (dev->hw_tex16    ? abi::kDrmCapTex16   : 0u) |
                (dev->hw_stencil  ? abi::kDrmCapStencil : 0u) |
                (dev->hw_depth24  ? abi::kDrmCapDepth24 : 0u) |
                (dev->hw_tex_any  ? abi::kDrmCapTexAny  : 0u) |
                ((dev->pipe_draw || gpusrv::g_sw_backend.draw) ? abi::kDrmCapPipe : 0u) |
                (dev->pipe_draw   ? abi::kDrmCapPipeHw  : 0u) | abi::kDrmCapComposite |
                (dev->pipe_draw && dev->pipe_2d_pitch ? abi::kDrmCapCompositeHw : 0u);
    const char* dname = dev->name ? dev->name : "none";
    for (size_t i = 0; i < sizeof(resp.driver) - 1 && dname[i] != '\0'; ++i) resp.driver[i] = dname[i];

    const WorkScope scope(dev, cctx.losses);
    const auto op = static_cast<abi::DrmOp>(req.op);
    if (op == abi::DrmOp::kGetResources) {
        resp.status = 0;
        resp.handle = g_active_crtc_handle;
        resp.size = static_cast<uint32_t>(vram_total(dev));
        resp.fence_seq = g_drm_fence_seq;
    } else if (op == abi::DrmOp::kGemCreate) {
        gem_create(ring, dev, cctx, req, resp);
    } else if (op == abi::DrmOp::kGemClose) {
        resp.status = gem_close(ring, dev, cctx.client_pid, req.handle);
    } else if (op == abi::DrmOp::kModeSetCrtc) {
        if (!can_access_scanout(cctx.client_pid, cctx.client_uid)) {
            resp.status = abi::kErrPerm;
            cctx.last_resp = resp;
            return;
        }
        if (req.width != 0 && req.height != 0 &&
            (req.width != dev->width || req.height != dev->height) && dev->hw_set_mode) {
            if (!dev->hw_set_mode(dev, req.width, req.height, req.bpp ? req.bpp : 32u)) {
                resp.status = abi::kErrInval;
                cctx.last_resp = resp;
                return;
            }
            resp.width = dev->width;
            resp.height = dev->height;
            resp.pitch = dev->pitch;
            resp.bpp = dev->bpp;
        }
        SurfaceView s{};
        bool perm_denied = false;
        if (resolve_surface(dev, req.handle, &s, cctx.client_pid, cctx.client_uid, &perm_denied)) {
            note_shown(cctx, req.handle);
            if (s.is_vram) (void)set_scanout(dev, s.vram_off, false);
            ++g_drm_fence_seq;
            resp.status = 0;
            resp.handle = g_active_crtc_handle;
            resp.fence_seq = g_drm_fence_seq;
        } else {
            resp.status = perm_denied ? abi::kErrPerm : abi::kErrNoEnt;
        }
    } else if (op == abi::DrmOp::kPageFlip) {
        SurfaceView dst{}, src{};
        bool perm_denied = false;
        if (resolve_surface(dev, abi::kDrmHandleScanout, &dst, cctx.client_pid, cctx.client_uid, &perm_denied) &&
            resolve_surface(dev, req.handle, &src, cctx.client_pid, cctx.client_uid, &perm_denied)) {
            const bool vsync = (req.flags & abi::kPageFlipFlagVsync) != 0u;
            if (flippable(dev, src) && set_scanout(dev, src.vram_off, vsync)) {
                ++g_flips;
                note_shown(cctx, req.handle);
            } else if (src.pixels != dst.pixels) {
                ++g_copies;
                const uint32_t w = req.width ? req.width : src.width;
                const uint32_t h = req.height ? req.height : src.height;
                gpusrv::BoView dv, sv;
                if (gpusrv::bo_view(dev, abi::kDrmHandleScanout, cctx.client_pid, dv) &&
                    gpusrv::bo_view(dev, req.handle, cctx.client_pid, sv))
                    gpusrv::blit_2d(dev, dv, sv, req.x, req.y, 0, 0, w, h);
            }
            ++g_drm_fence_seq;
            resp.status = 0;
            resp.handle = req.handle;
            resp.fence_seq = g_drm_fence_seq;
        } else {
            resp.status = perm_denied ? abi::kErrPerm : abi::kErrNoEnt;
        }
    } else if (op == abi::DrmOp::kCsSubmit) {
        const uint8_t* cs_ptr = nullptr;
        size_t cs_len = req.cs_bytes;
        if (req.cs_shm_id != 0) {
            cs_ptr = client_data(ring, cctx, req, cs_len, resp.status);
            if (resp.status == abi::kErrPerm) {
                cctx.last_resp = resp;
                return;
            }
        } else if (len >= sizeof(abi::DrmReq) && cs_len <= len - sizeof(abi::DrmReq)) {
            cs_ptr = reinterpret_cast<const uint8_t*>(buf + sizeof(abi::DrmReq));
        }
        size_t off = 0;
        resp.status = exec_drm_cs(dev, cctx, cs_ptr, cs_len, off, false, req.cs_shm_id != 0);
        resp.size = cctx.losses.total();
        while (const char* n = gpusrv::pipe_take_notice()) cons_log(ring, n);
        if (resp.status == gpusrv::kPipeMore) { // the client may change or release its memory before the next turn
            cctx.cs_rest.clear(), cctx.cs_off = 0;
            cctx.cs_busy = cctx.cs_rest.append(cs_ptr + off, cs_len - off);
            if (!cctx.cs_busy) resp.status = abi::kErrNoMem;
        }
        if (resp.status == 0) {
            ++g_drm_fence_seq;
            resp.fence_seq = g_drm_fence_seq;
        }
    } else if (op == abi::DrmOp::kPipeCaps) {
        abi::PipeCaps caps;
        if ((req.flags & abi::kPipeCapsFixed) && (cctx.pipe || (cctx.pipe = gpusrv::pipe_client_create(&cctx.losses))))
            (void)gpusrv::pipe_set_fixed(dev, *cctx.pipe);
        gpusrv::pipe_caps(dev, caps, cctx.pipe);
        if (uint8_t* out = client_data(ring, cctx, req, sizeof(caps), resp.status)) {
            const auto* src = reinterpret_cast<const uint32_t*>(&caps);
            for (size_t i = 0; i < sizeof(caps) / 4; ++i) abi::wr_le32(out + i * 4, src[i]);
            resp.size = sizeof(caps);
        }
    } else if (op == abi::DrmOp::kFormatCaps) {
        constexpr uint32_t n = static_cast<uint32_t>(abi::PipeFmt::kCount);
        uint32_t c;
        uint64_t avail = 0;
        if (!gpusrv::pipe_fmt_caps(dev, abi::PipeFmt::kNone, c, cctx.pipe)) {
            resp.status = abi::kErrNotImpl;
        } else if (uint8_t* out = client_data(ring, cctx, req, 4, resp.status, &avail)) {
            const uint64_t room = req.cs_bytes && req.cs_bytes < avail ? req.cs_bytes : avail;
            const uint64_t slots = room >= 4 ? room / 4 - 1 : 0;
            const uint32_t k = slots < n ? static_cast<uint32_t>(slots) : n;
            abi::wr_le32(out, n);
            for (uint32_t i = 0; i < k; ++i) {
                (void)gpusrv::pipe_fmt_caps(dev, static_cast<abi::PipeFmt>(i), c, cctx.pipe);
                abi::wr_le32(out + 4 + i * 4, c);
            }
            resp.size = 4 + k * 4;
        }
    } else if (op == abi::DrmOp::kPipeQuery) {
        abi::PipeQueryResult r{};
        uint8_t* out = client_data(ring, cctx, req, sizeof(r), resp.status);
        if (out && !cctx.pipe) {
            resp.status = abi::kErrInval;
        } else if (out && (resp.status = gpusrv::pipe_query_result(dev, *cctx.pipe, req.handle,
                                                                   req.flags & abi::kPipeQueryWait, r)) == 0) {
            abi::wr_le32(out, r.size), abi::wr_le32(out + 4, r.available);
            abi::wr_le32(out + 8, static_cast<uint32_t>(r.value)), abi::wr_le32(out + 12, static_cast<uint32_t>(r.value >> 32));
            resp.size = sizeof(r);
        }
    } else if (op == abi::DrmOp::kResetStatus) {
        if (uint8_t* out = client_data(ring, cctx, req, sizeof(abi::DrmResetStatus), resp.status)) {
            const gpusrv::Losses& l = cctx.losses;
            const uint32_t w[] = {sizeof(abi::DrmResetStatus), l.guilty, l.innocent, l.unknown, l.down ? abi::kResetGpuDown : 0u, 0u};
            static_assert(sizeof(w) == sizeof(abi::DrmResetStatus));
            for (size_t i = 0; i < sizeof(w) / 4; ++i) abi::wr_le32(out + i * 4, w[i]);
            resp.size = sizeof(w);
        }
    } else if (op == abi::DrmOp::kShmRelease) {
        // A bulk upload SHM the client replaced: unmapped here, no longer usable by this client
        const size_t i = shm_lower(cctx.allowed_shms, req.cs_shm_id);
        if (!client_can_use_shm(cctx, req.cs_shm_id)) {
            resp.status = abi::kErrPerm;
        } else {
            unmap_client_shm_id(ring, req.cs_shm_id);
            for (size_t k = i + 1; k < cctx.allowed_shms.size(); ++k) cctx.allowed_shms[k - 1] = cctx.allowed_shms[k];
            cctx.allowed_shms.pop();
            resp.status = 0;
        }
    } else if (op == abi::DrmOp::kBufRead) {
        gpusrv::BoView v;
        uint8_t* out = client_data(ring, cctx, req, req.width, resp.status);
        if (out && (!gpusrv::bo_view(dev, req.handle, cctx.client_pid, v) || req.x > v.size || req.width > v.size - req.x)) {
            resp.status = abi::kErrInval;
        } else if (out) {
            buf_read(dev, v, req.x, req.width, out);
            resp.size = req.width;
        }
    } else if (op == abi::DrmOp::kReadPixels) {
        const uint32_t target_h = (req.handle != 0u) ? req.handle : g_active_crtc_handle;
        // Who may use the screen reads what it shows, also the surface of another client.
        uint32_t reader = cctx.client_pid;
        if (req.handle == 0u && can_access_scanout(cctx.client_pid, cctx.client_uid))
            for (const GemBo& bo : g_gem_bos) if (bo.used && bo.handle == target_h) reader = bo.owner_pid;
        SurfaceView s{};
        bool perm_denied = false;
        uint64_t avail = 0;
        uint8_t* data = client_data(ring, cctx, req, 0, resp.status, &avail);
        if (data && !resolve_surface(dev, target_h, &s, reader, cctx.client_uid, &perm_denied)) {
            resp.status = perm_denied ? abi::kErrPerm : abi::kErrInval;
        } else if (data) {
            uint32_t loff = 0, lw = s.width, lh = s.height, lp = s.stride;
            const bool raw = (req.flags & abi::kReadPixelsRaw) != 0u;
            gpusrv::BoView v;
            const bool viewed = gpusrv::bo_view(dev, target_h, reader, v);
            if (req.handle == 0u && v.fmt == abi::Fmt2d::kNative && v.bpp == 32u) v.fmt = abi::Fmt2d::kXrgb8888;
            const bool as_2d = viewed && v.fmt != abi::Fmt2d::kNative && (raw || (v.flags & abi::kGemFlag2d) != 0u);
            const bool driver_zs = viewed && gpusrv::bo_driver_zs(dev, v, cctx.pipe); // only the driver can read it
            const bool fmt_ok = as_2d ? !req.levels && !(raw && s.bpp < 8u && (req.x & 7u))
                                      : !raw && (s.bpp == 128u || s.bpp == 64u || s.bpp == 32u || s.bpp == 16u);
            const uint32_t words = !as_2d && s.bpp > 32u ? s.bpp / 32u : 1u; // of a texel in the client's buffer
            if (!fmt_ok || req.width == 0 || req.height == 0 ||
                !tex_level(s, req.levels, loff, lw, lh, lp) || req.x >= lw || req.y >= lh) {
                resp.status = abi::kErrInval;
            } else {
                const uint32_t rw = (req.width <= lw - req.x) ? req.width : (lw - req.x);
                const uint32_t rh = (req.height <= lh - req.y) ? req.height : (lh - req.y);
                const uint64_t raw_row = as_2d ? gpu::fmt2d(v.fmt).row_bytes(rw) : 0u;
                const uint64_t need64 = raw ? ((raw_row + 3u) & ~uint64_t{3}) * rh : uint64_t{rw} * rh * words * 4u;
                const bool fits = need64 <= avail;
                auto* out = reinterpret_cast<uint32_t*>(data);
                const bool copied = fits && !as_2d && s.is_vram && s.bpp >= 32u && dev->hw_read_rect &&
                                    dev->hw_read_rect(dev, s.vram_off, loff, lp * words * 4u, req.x * words, req.y,
                                                      rw * words, rh, out);
                // Only the read rectangle of level 0 needs to be current; other cases wait for all GPU work
                if (driver_zs && !copied) {
                    const bool read = fits && !req.levels && gpusrv::pipe_is_fixed(cctx.pipe) && gpusrv::bo_read_zs(dev, v, {req.x, req.y, rw, rh}, out);
                    resp.status = read ? 0 : abi::kErrNotImpl;
                    if (read) resp.width = rw, resp.height = rh, resp.size = static_cast<uint32_t>(need64);
                    cctx.last_resp = resp;
                    return;
                }
                const bool region = !copied && s.is_vram && loff == 0 && dev->hw_sync_read &&
                                    dev->hw_sync_read(dev, s.vram_off, req.x, req.y, rw, rh);
                if (!copied && !region && dev->hw_wait_idle) dev->hw_wait_idle(dev);
                if (!fits) {
                    resp.status = abi::kErrNoMem;
                } else {
                    // A virtual GPU may keep the rendered front/back buffer entirely on the host.
                    if (!copied && s.width == dev->width && s.height == dev->height && dev->hw_sync_front &&
                        !dev->hw_sync_front(dev, s.vram_off, req.x, req.y, rw, rh)) {
                        resp.status = abi::kErrIo;
                        cctx.last_resp = resp;
                        return;
                    }
                    const size_t need = static_cast<size_t>(need64);
                    size_t k = 0;
                    const gpu::sw2d::Surf from{v.cpu, v.width, v.height, v.pitch, v.fmt};
                    if (raw) {
                        const auto row = static_cast<uint32_t>(raw_row), out_pitch = (row + 3u) & ~3u;
                        gpu::sw2d::Surf bytes = from;
                        bytes.fmt = abi::Fmt2d::kA8;
                        gpu::sw2d::copy({reinterpret_cast<uint8_t*>(out), out_pitch, rh, out_pitch, abi::Fmt2d::kA8}, 0, 0,
                                        bytes, static_cast<uint32_t>(uint64_t{req.x} * gpu::fmt2d(v.fmt).bpp / 8u), req.y,
                                        row, rh);
                    }
                    for (; copied && k < need / 4u; ++k) out[k] = abi::le32_to_cpu(out[k]);
                    for (uint32_t row = 0; !raw && !copied && row < rh; ++row)
                        for (uint32_t col = 0; col < rw * words; ++col)
                            out[k++] = as_2d ? gpu::sw2d::read_argb(from, req.x + col, req.y + row)
                                             : tex_read(s, loff, ((req.y + row) * lp + req.x) * words + col);
                    resp.status = 0;
                    resp.width = rw;
                    resp.height = rh;
                    resp.size = static_cast<uint32_t>(need);
                }
            }
        }
    } else if (op == abi::DrmOp::kModeGetModes) {
        gpu::Vec<abi::DrmModeInfo> modes;
        auto push_unique = [&](const abi::DrmModeInfo& m) {
            for (const abi::DrmModeInfo& e : modes) {
                if (e.width == m.width && e.height == m.height && e.refresh_hz == m.refresh_hz) return;
            }
            (void)modes.push(m);
        };
        auto from_timing = [](const fb::modes::ModeTiming& t) -> abi::DrmModeInfo {
            abi::DrmModeInfo m{};
            m.width       = t.hdisplay;
            m.height      = t.vdisplay;
            m.refresh_hz  = fb::modes::mode_refresh(t);
            m.clock_khz   = t.clock;
            m.hsync_start = t.hsync_start;
            m.hsync_end   = t.hsync_end;
            m.htotal      = t.htotal;
            m.vsync_start = t.vsync_start;
            m.vsync_end   = t.vsync_end;
            m.vtotal      = t.vtotal;
            uint16_t fl   = 0u;
            if (t.preferred)                      fl |= abi::kDrmModeFlagPreferred;
            if (t.flags & fb::modes::kModePHSync) fl |= abi::kDrmModeFlagPHSync;
            if (t.flags & fb::modes::kModeNHSync) fl |= abi::kDrmModeFlagNHSync;
            if (t.flags & fb::modes::kModePVSync) fl |= abi::kDrmModeFlagPVSync;
            if (t.flags & fb::modes::kModeNVSync) fl |= abi::kDrmModeFlagNVSync;
            m.flags = fl;
            return m;
        };
        if (dev->hw_get_modes) {
            dev->hw_get_modes(dev, modes);
        } else {
            if (dev->edid_data && dev->edid_len >= 128u) {
                fb::modes::EdidInfo ei{};
                if (fb::modes::edid_parse(dev->edid_data, dev->edid_len, ei) && ei.valid) {
                    for (const fb::modes::ModeTiming& t : ei.modes) {
                        const uint64_t need = static_cast<uint64_t>(t.hdisplay) * static_cast<uint64_t>(t.vdisplay) * 4u;
                        if (dev->vram_bytes == 0u || need <= dev->vram_bytes) push_unique(from_timing(t));
                    }
                }
            }
            if (dev->hw_set_mode) {
                static constexpr uint32_t kStdModes[][2] = {
                    {1920u, 1080u}, {1600u, 1200u}, {1280u, 1024u}, {1280u, 800u},
                    {1280u, 720u},  {1024u, 768u},  {800u, 600u},   {640u, 480u},
                };
                for (const auto& sm : kStdModes) {
                    const uint64_t need = static_cast<uint64_t>(sm[0]) * static_cast<uint64_t>(sm[1]) * 4u;
                    if (dev->vram_bytes != 0u && need > dev->vram_bytes) continue;
                    fb::modes::ModeTiming t{};
                    if (fb::modes::mode_dmt(sm[0], sm[1], 60u, false, t) ||
                        fb::modes::mode_cvt(sm[0], sm[1], 60u, false, t)) {
                        push_unique(from_timing(t));
                    } else {
                        abi::DrmModeInfo m{};
                        m.width = sm[0]; m.height = sm[1]; m.refresh_hz = 60u;
                        push_unique(m);
                    }
                }
            }
        }
        bool found_cur = false;
        for (abi::DrmModeInfo& m : modes) {
            if (!found_cur && m.width == dev->width && m.height == dev->height) {
                m.flags |= abi::kDrmModeFlagCurrent;
                found_cur = true;
            }
        }
        if (!found_cur && dev->width != 0u && dev->height != 0u) {
            abi::DrmModeInfo cur{};
            cur.width = dev->width; cur.height = dev->height; cur.refresh_hz = 60u;
            cur.flags = abi::kDrmModeFlagCurrent | (modes.empty() ? abi::kDrmModeFlagPreferred : 0u);
            (void)modes.push(cur);
        }
        const uint32_t total_count = static_cast<uint32_t>(modes.size());
        const uint32_t total_bytes = total_count * static_cast<uint32_t>(sizeof(abi::DrmModeInfo));
        resp.handle = total_count;
        if (req.cs_shm_id == 0u) {
            resp.status = 0;
            resp.size   = total_bytes;
        } else if (uint64_t avail; uint8_t* dst = client_data(ring, cctx, req, 0, resp.status, &avail)) {
            const uint32_t cap = static_cast<uint32_t>(req.cs_bytes != 0u && req.cs_bytes < avail ? req.cs_bytes : avail);
            const uint32_t ncopy = (total_bytes < cap) ? total_bytes : (cap - (cap % static_cast<uint32_t>(sizeof(abi::DrmModeInfo))));
            const auto* src = reinterpret_cast<const uint8_t*>(modes.data());
            for (uint32_t i = 0u; i < ncopy; ++i) dst[i] = src[i];
            resp.size   = ncopy;
        }
    } else if (op == abi::DrmOp::kModeGetEdid) {
        const uint32_t total = (dev->edid_data && dev->edid_len > 0u) ? static_cast<uint32_t>(dev->edid_len) : 0u;
        if (req.cs_shm_id == 0u || total == 0u) {
            resp.status = 0;
            resp.size   = total;
            resp.handle = 0u;
        } else if (uint64_t avail; uint8_t* dst = client_data(ring, cctx, req, 0, resp.status, &avail)) {
            const uint32_t cap = static_cast<uint32_t>(req.cs_bytes != 0u && req.cs_bytes < avail ? req.cs_bytes : avail);
            const uint32_t ncopy = (total < cap) ? total : cap;
            for (uint32_t i = 0u; i < ncopy; ++i) dst[i] = dev->edid_data[i];
            resp.size   = total;
            resp.handle = ncopy;
        }
    }
    cctx.last_resp = resp;
}

void reply(abi::IoRing& ring, uint32_t req_id, int32_t code) {
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcReply, req_id, 0, 0, static_cast<uint32_t>(code), 105));
}

// One more turn of a command stream that did not finish; its request is answered after the last one
void continue_drm_cs(abi::IoRing& ring, fb::FbDev* dev, DrmClientCtx& cctx) {
    const WorkScope scope(dev, cctx.losses);
    const int32_t r = exec_drm_cs(dev, cctx, cctx.cs_rest.data(), cctx.cs_rest.size(), cctx.cs_off, true, false);
    while (const char* n = gpusrv::pipe_take_notice()) cons_log(ring, n);
    if (r == gpusrv::kPipeMore) return;
    cctx.cs_busy = false, cctx.cs_rest.reset();
    cctx.last_resp.status = r, cctx.last_resp.size = cctx.losses.total();
    if (!r) cctx.last_resp.fence_seq = ++g_drm_fence_seq;
    reply(ring, cctx.cs_req, r ? r : static_cast<int32_t>(cctx.cs_len));
}

// Gives the next client with an unfinished command stream its turn; false: there is none
bool continue_any_cs(abi::IoRing& ring, fb::FbDev* dev) {
    static size_t last = 0;
    for (size_t i = 1; i <= kMaxDrmClients; ++i) {
        DrmClientCtx& c = g_drm_clients[(last + i) % kMaxDrmClients];
        if (!c.used || !c.cs_busy) continue;
        last = (last + i) % kMaxDrmClients;
        continue_drm_cs(ring, dev, c);
        return true;
    }
    return false;
}

} // namespace

uint64_t gpusrv::host_now_ns() { return g_ring ? usr::clock_us(*g_ring) * 1000u : 0u; }

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);
    g_ring = &ring;
    const int32_t own_pid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kGetId, 0, 0, 0, 0, 108));
    usr::init_heap(&ring); // drivers allocate dynamic state during probe
    i2c::clock_init(ring);  // calibrated delays for DDC bit-banging

    fb::FbDev* dev = fb::probe_fb(ring);
    g_dev = dev;
    if (dev) dev->vram_take = vram_take, dev->vram_give = vram_give, dev->mode_missing = gpusrv::mode_missing;
    if (dev) dev->gpu_reset = [](fb::FbDev* d, const fb::GpuReset& r) { g_work.reset(d, r); };
    if (dev && dev->hw_sys_take) dev->sys_limit = usr::query_system_ram_bytes(ring) / 2; // the rest stays for programs

    static constexpr char kCtlPath[]   = "/dev/fb0/ctl";
    static constexpr char kDataPath[]  = "/dev/fb0/data";
    static constexpr char kModesPath[] = "/dev/fb0/modes";
    static constexpr char kEdidPath[]  = "/dev/fb0/edid";
    static constexpr char kDrmPath[]   = "/dev/dri/card0";

    // Register ctl first so control writes drain ahead of data reads in kIpcRecvAny.
    const int32_t ep_ctl = usr::ring_call(ring, usr::make_sqe(
        abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(kCtlPath), sizeof(kCtlPath) - 1, 0, 100));
    const int32_t ep_data = usr::ring_call(ring, usr::make_sqe(
        abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(kDataPath), sizeof(kDataPath) - 1, 0, 101));
    const int32_t ep_modes = usr::ring_call(ring, usr::make_sqe(
        abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(kModesPath), sizeof(kModesPath) - 1, 0, 106));
    const int32_t ep_edid = usr::ring_call(ring, usr::make_sqe(
        abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(kEdidPath), sizeof(kEdidPath) - 1, 0, 107));
    const int32_t ep_drm = usr::ring_call(ring, usr::make_sqe(
        abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(kDrmPath), sizeof(kDrmPath) - 1, 0, 102));
    if (ep_ctl < 0 || ep_data < 0 || ep_modes < 0 || ep_edid < 0 || ep_drm < 0)
        cons_log(ring, "cannot register every device path", nullptr, nullptr, 0, "");
    cons_log(ring, "serving /dev/fb0 /dev/dri/card0 drv=", nullptr, nullptr, 0, dev && dev->name ? dev->name : "none");

    constexpr uint32_t kRestMs = 50; // longer than a frame
    if (dev && dev->hw_stop && !usr::take_stop_requests(ring)) cons_log(ring, "no orderly stop", nullptr, nullptr, 0, "");
    abi::IpcMsg msg{};
    for (bool awake = true;;) {
        // unfinished command streams and new requests take turns
        const bool busy = continue_any_cs(ring, dev);
        awake = (awake || busy) && dev && dev->hw_rest;
        abi::Sqe recv = usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny, reinterpret_cast<uintptr_t>(&msg), sizeof(msg), 0, 104);
        if (busy) recv.op_flags = abi::kIpcRecvNoWait;
        else if (awake) recv.op_flags = abi::kIpcRecvTimeout, recv.aux[1] = kRestMs;
        usr::stop_ends_wait(recv);
        const int32_t r = usr::ipc_recv(ring, recv);
        if (usr::stop_requested()) {
            dev->hw_stop(dev);
            cons_log(ring, "stopped", nullptr, nullptr, 0, "");
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kExit, 0, 0, 0, 0, 0));
        }
        if (!busy && awake && r == abi::kErrAgain) { // wakes an idle CPU once after the last request
            awake = !dev->hw_rest(dev);
            vram_reap(dev, false), gpusrv::pipe_reap(dev, false);
        }
        if (r <= 0) continue;
        awake = true;

        const int32_t ep = static_cast<int32_t>(msg.reserved);
        int32_t reply_code = 0;
        if (DrmClientCtx* c = ep == ep_drm && msg.op != static_cast<uint32_t>(abi::OpCode::kClose) ? find_drm_client(msg.client_id)
                                                                                                   : nullptr)
            while (c->cs_busy) continue_drm_cs(ring, dev, *c); // requests of one client keep their order
        char* shm = nullptr;
        if (msg.shm_id != 0) {
            shm = map_client_shm(ring, msg.shm_id, msg.client_id);
            const uint64_t size = shm ? g_shm.entry(msg.shm_id)->size : 0u;
            if (!shm || msg.shm_offset > size || msg.len > size - msg.shm_offset) {
                reply(ring, msg.req_id, abi::kErrInval);
                continue;
            }
        } else if (msg.len > sizeof(msg.data)) {
            msg.len = sizeof(msg.data);
        }
        char* buf = shm ? (shm + msg.shm_offset) : msg.data;

        if (msg.op == static_cast<uint32_t>(abi::OpCode::kClose)) {
            if (ep == ep_drm) {
                cleanup_drm_client(ring, dev, msg.client_id);
            } else {
                if ((ep == ep_ctl || ep == ep_data) && g_drm_master_pid == msg.client_id &&
                    find_drm_client(msg.client_id) == nullptr) {
                    g_drm_master_pid = 0u;
                }
                if (find_drm_client(msg.client_id) == nullptr) {
                    release_client_shms(ring, msg.client_id);
                }
            }
            reply_code = 0;
        } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kRead)) {
            if (msg.shm_id == 0 || !shm) {
                reply_code = abi::kErrInval;
            } else if (ep == ep_ctl && buf) {
                gpu::Vec<char> out;
                auto app_s = [&](const char* t) { while (*t) (void)out.push(*t++); };
                auto app_u = [&](uint64_t v) {
                    char tmp[24]{}; size_t n = usr::append_uint(tmp, 0, v);
                    for (size_t i = 0; i < n; ++i) (void)out.push(tmp[i]);
                };
                if (dev) {
                    app_u(dev->width), app_s("x"), app_u(dev->height), app_s("x"), app_u(dev->bpp);
                    app_s(" pitch="), app_u(dev->pitch);
                    app_s(" fmt=xrgb8888 drv="), app_s(dev->name ? dev->name : "none");
                    app_s(" hw="), app_u(dev->hw_present ? 1u : 0u);
                    app_s(" hw_cursor="), app_u(dev->hw_cursor ? 1u : 0u);
                    app_s(" pid="), app_u(static_cast<uint32_t>(own_pid));
                    if (dev->hw_warp1 || dev->hw_dual_tex) {
                        app_s(" warp=1");
                    } else if (dev->hw_warp_info != 0u) {
                        app_s(" warp_err="), app_u(dev->hw_warp_info);
                    }
                    if (dev->hw_info) {
                        app_s(" info=");
                        for (const char* c = dev->hw_info; *c; ++c) (void)out.push(*c == ' ' ? '_' : *c);
                    }
                    if (dev->hw_status) dev->hw_status(dev, out);
                    uint64_t nbo = 0, vram = 0, sys = 0;
                    for (const GemBo& bo : g_gem_bos) {
                        if (!bo.used) continue;
                        ++nbo;
                        (bo.in_vram && !bo.sys ? vram : sys) += bo.alloc_sz;
                    }
                    app_s(" bos="), app_u(nbo), app_s(" bo_vram_kib="), app_u(vram >> 10);
                    app_s(" bo_sys_kib="), app_u(sys >> 10);
                    app_s(" bo_vram_peak_kib="), app_u(g_bo_peak[0] >> 10), app_s(" bo_sys_peak_kib="), app_u(g_bo_peak[1] >> 10);
                    app_s(" pipe_hw="), app_u(gpusrv::g_pipe_hw_draws), app_s(" pipe_sw="), app_u(gpusrv::g_pipe_sw_draws);
                    app_s(" cs_hw="), app_u(gpusrv::g_pipe_hw_dispatches), app_s(" cs_sw="), app_u(gpusrv::g_pipe_sw_dispatches);
                    gpusrv::pipe_sw_stats(out);
                    app_s(" flips="), app_u(g_flips), app_s(" copies="), app_u(g_copies);
                    app_s(" shown="), app_u(g_scanout), app_s(":"), app_u(dev->pitch);
                    app_s(" draw_hw="), app_u(gpusrv::g_2d_hw), app_s(" draw_sw="), app_u(gpusrv::g_2d_sw);
                } else {
                    app_s("NO-FB");
                }
                const size_t p = out.size();
                // Honour the read offset so readers that continue to EOF (cat) terminate.
                const size_t off = msg.file_offset < p ? static_cast<size_t>(msg.file_offset) : p;
                const size_t n = (p - off < msg.len) ? p - off : msg.len;
                for (size_t i = 0; i < n; ++i) buf[i] = out[off + i];
                if (n < msg.len) buf[n] = '\0';
                reply_code = static_cast<int32_t>(n);
            } else if (ep == ep_modes && buf) {
                gpu::Vec<char> txt;
                auto app_s = [&](const char* s) { while (*s) (void)txt.push(*s++); };
                auto app_u = [&](uint32_t v) {
                    char tmp[16]{}; size_t n = usr::append_uint(tmp, 0, v);
                    for (size_t i = 0; i < n; ++i) (void)txt.push(tmp[i]);
                };
                if (dev) {
                    gpu::Vec<abi::DrmModeInfo> modes;
                    auto push_u = [&](const abi::DrmModeInfo& m) {
                        for (const abi::DrmModeInfo& e : modes)
                            if (e.width == m.width && e.height == m.height && e.refresh_hz == m.refresh_hz) return;
                        (void)modes.push(m);
                    };
                    if (dev->hw_get_modes) {
                        dev->hw_get_modes(dev, modes);
                    } else {
                        if (dev->edid_data && dev->edid_len >= 128u) {
                            fb::modes::EdidInfo ei{};
                            if (fb::modes::edid_parse(dev->edid_data, dev->edid_len, ei) && ei.valid) {
                                for (const fb::modes::ModeTiming& t : ei.modes) {
                                    abi::DrmModeInfo m{};
                                    m.width = t.hdisplay; m.height = t.vdisplay;
                                    m.refresh_hz = fb::modes::mode_refresh(t); m.clock_khz = t.clock;
                                    if (t.preferred) m.flags |= abi::kDrmModeFlagPreferred;
                                    push_u(m);
                                }
                            }
                        }
                        if (dev->hw_set_mode) {
                            static constexpr uint32_t kStdModes[][2] = {
                                {1920u, 1080u}, {1600u, 1200u}, {1280u, 1024u}, {1280u, 800u},
                                {1280u, 720u},  {1024u, 768u},  {800u, 600u},   {640u, 480u},
                            };
                            for (const auto& sm : kStdModes) {
                                const uint64_t need = static_cast<uint64_t>(sm[0]) * static_cast<uint64_t>(sm[1]) * 4u;
                                if (dev->vram_bytes != 0u && need > dev->vram_bytes) continue;
                                abi::DrmModeInfo m{};
                                m.width = sm[0]; m.height = sm[1]; m.refresh_hz = 60u;
                                push_u(m);
                            }
                        }
                    }
                    bool found_cur = false;
                    for (abi::DrmModeInfo& m : modes) {
                        if (!found_cur && m.width == dev->width && m.height == dev->height) {
                            m.flags |= abi::kDrmModeFlagCurrent;
                            found_cur = true;
                        }
                    }
                    if (!found_cur && dev->width != 0u && dev->height != 0u) {
                        abi::DrmModeInfo cur{};
                        cur.width = dev->width; cur.height = dev->height; cur.refresh_hz = 60u;
                        cur.flags = abi::kDrmModeFlagCurrent | (modes.empty() ? abi::kDrmModeFlagPreferred : 0u);
                        (void)modes.push(cur);
                    }
                    for (const abi::DrmModeInfo& m : modes) {
                        app_u(m.width); (void)txt.push('x'); app_u(m.height);
                        (void)txt.push('@'); app_u(m.refresh_hz ? m.refresh_hz : 60u);
                        if (m.flags & (abi::kDrmModeFlagPreferred | abi::kDrmModeFlagCurrent)) {
                            app_s(" (");
                            if (m.flags & abi::kDrmModeFlagPreferred) app_s("preferred");
                            if ((m.flags & (abi::kDrmModeFlagPreferred | abi::kDrmModeFlagCurrent)) ==
                                (abi::kDrmModeFlagPreferred | abi::kDrmModeFlagCurrent)) app_s(",");
                            if (m.flags & abi::kDrmModeFlagCurrent) app_s("current");
                            (void)txt.push(')');
                        }
                        (void)txt.push('\n');
                    }
                }
                const size_t total = txt.size();
                const size_t off = msg.file_offset < total ? static_cast<size_t>(msg.file_offset) : total;
                const size_t n = (total - off < msg.len) ? (total - off) : msg.len;
                for (size_t i = 0; i < n; ++i) buf[i] = txt[off + i];
                reply_code = static_cast<int32_t>(n);
            } else if (ep == ep_edid && buf) {
                const size_t total = (dev && dev->edid_data) ? dev->edid_len : 0u;
                const size_t off = msg.file_offset < total ? static_cast<size_t>(msg.file_offset) : total;
                const size_t n = (total - off < msg.len) ? (total - off) : msg.len;
                for (size_t i = 0; i < n; ++i) buf[i] = static_cast<char>(dev->edid_data[off + i]);
                reply_code = static_cast<int32_t>(n);
            } else if (ep == ep_drm && buf) {
                DrmClientCtx* cctx = get_drm_client(msg.client_id, msg.client_uid);
                if (!cctx) {
                    reply_code = abi::kErrNoMem;
                } else {
                    allow_client_shm(*cctx, msg.shm_id);
                    const size_t n = (sizeof(cctx->last_resp) < msg.len) ? sizeof(cctx->last_resp) : msg.len;
                    const auto* src = reinterpret_cast<const uint8_t*>(&cctx->last_resp);
                    for (size_t i = 0; i < n; ++i) buf[i] = static_cast<char>(src[i]);
                    reply_code = static_cast<int32_t>(n);
                }
            } else if (ep == ep_data && buf && dev && dev->pixels) {
                if (msg.client_uid != 0u && !can_access_scanout(msg.client_id, msg.client_uid)) {
                    reply_code = abi::kErrPerm;
                } else {
                    const size_t off = static_cast<size_t>(msg.file_offset);
                    if (dev->hw_wait_idle) dev->hw_wait_idle(dev); // reads at any offset see queued 2D work
                    const volatile uint8_t* base = reinterpret_cast<const volatile uint8_t*>(dev->pixels);
                    size_t surf_bytes = dev->fb_bytes;
                    uint32_t active_vram = 0u;
                    if (g_active_crtc_handle != abi::kDrmHandleScanout) {
                        for (size_t i = 0; i < g_gem_bos.size(); ++i) {
                            if (g_gem_bos[i].used && g_gem_bos[i].handle == g_active_crtc_handle &&
                                g_gem_bos[i].pixels) {
                                base = reinterpret_cast<const volatile uint8_t*>(g_gem_bos[i].pixels);
                                active_vram = g_gem_bos[i].vram_off;
                                if (g_gem_bos[i].size < surf_bytes) surf_bytes = g_gem_bos[i].size;
                                break;
                            }
                        }
                    }
                    if (off < surf_bytes) {
                        size_t n = msg.len;
                        if (n > surf_bytes - off) n = surf_bytes - off;
                        if (dev->hw_sync_front && dev->pitch > 0u && n > 0u) {
                            const uint32_t y0 = static_cast<uint32_t>(off / dev->pitch);
                            const uint32_t y1 = static_cast<uint32_t>((off + n - 1u) / dev->pitch) + 1u;
                            if (y0 < dev->height) {
                                const uint32_t rh = (y1 <= dev->height) ? (y1 - y0) : (dev->height - y0);
                                dev->hw_sync_front(dev, active_vram, 0u, y0, dev->width, rh);
                            }
                        }
                        const auto* src = base + off;
                        for (size_t i = 0; i < n; ++i) buf[i] = static_cast<char>(src[i]);
                        reply_code = static_cast<int32_t>(n);
                    }
                }
            }
        } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kWrite)) {
            if (ep == ep_ctl && buf && msg.len > 0 && dev) {
                if (!can_access_scanout(msg.client_id, msg.client_uid)) {
                    reply_code = abi::kErrPerm;
                } else if (starts_with(buf, msg.len, "hw3d ")) {
                    size_t pos = 5;
                    const uint32_t v = parse_dec(buf, msg.len, &pos);
                    if (dev->hw_wait_idle) dev->hw_wait_idle(dev);
                    g_hw3d_enabled = (v != 0u);
                    reply_code = static_cast<int32_t>(msg.len);
                } else if (starts_with(buf, msg.len, "set ")) {
                    size_t end = 4;
                    while (end < msg.len && buf[end] > ' ') ++end;
                    size_t pos = end;
                    const uint32_t v = parse_dec(buf, msg.len, &pos);
                    const bool ok = dev->hw_set && dev->hw_set(dev, buf + 4, end - 4, v);
                    reply_code = ok ? static_cast<int32_t>(msg.len) : abi::kErrInval;
                } else if (starts_with(buf, msg.len, "clear ")) {
                    size_t pos = 6;
                    const uint32_t rgb = parse_hex32(buf, msg.len, &pos);
                    fb_fill_rect(dev, 0, 0, dev->width, dev->height, rgb);
                    reply_code = static_cast<int32_t>(msg.len);
                } else if (starts_with(buf, msg.len, "rect ")) {
                    size_t pos = 5;
                    const uint32_t x = parse_dec(buf, msg.len, &pos);
                    const uint32_t y = parse_dec(buf, msg.len, &pos);
                    const uint32_t w = parse_dec(buf, msg.len, &pos);
                    const uint32_t h = parse_dec(buf, msg.len, &pos);
                    const uint32_t rgb = parse_hex32(buf, msg.len, &pos);
                    fb_fill_rect(dev, x, y, w, h, rgb);
                    reply_code = static_cast<int32_t>(msg.len);
                } else if (starts_with(buf, msg.len, "pixel ")) {
                    size_t pos = 6;
                    const uint32_t x = parse_dec(buf, msg.len, &pos);
                    const uint32_t y = parse_dec(buf, msg.len, &pos);
                    const uint32_t rgb = parse_hex32(buf, msg.len, &pos);
                    fb_fill_rect(dev, x, y, 1, 1, rgb);
                    reply_code = static_cast<int32_t>(msg.len);
                } else if (starts_with(buf, msg.len, "scroll ")) {
                    size_t pos = 7;
                    const uint32_t dy = parse_dec(buf, msg.len, &pos);
                    const uint32_t rgb = parse_hex32(buf, msg.len, &pos);
                    fb_scroll_up(dev, dy, rgb);
                    reply_code = static_cast<int32_t>(msg.len);
                } else if (starts_with(buf, msg.len, "mode ")) {
                    size_t pos = 5;
                    const uint32_t mw = parse_dec(buf, msg.len, &pos);
                    const uint32_t mh = parse_dec(buf, msg.len, &pos);
                    if (dev->hw_set_mode && dev->hw_set_mode(dev, mw, mh, 32u)) {
                        g_active_crtc_handle = 0u;
                        reply_code = static_cast<int32_t>(msg.len);
                    } else {
                        reply_code = abi::kErrInval;
                    }
                } else if (starts_with(buf, msg.len, "cursor_shape ") || starts_with(buf, msg.len, "cursor ")) {
                    static uint8_t cur_asset[1280]{};
                    static size_t cur_asset_len = 0;
                    static bool cur_asset_tried = false;
                    static bool cursor_inited = false;
                    auto ensure_cursor_asset = [&]() -> bool {
                        if (cur_asset_tried) return cur_asset_len > 0;
                        cur_asset_tried = true;
                        static constexpr const char* kPaths[3] = {
                            "/ext2/etc/cursor.cur", "/fs/etc/cursor.cur", "/boot/cursor.cur",
                        };
                        for (size_t i = 0; i < 3; ++i) {
                            const int32_t cfd = usr::p9_open(ring, kPaths[i], abi::kOpenRead);
                            if (cfd >= 0) {
                                const int32_t cn = usr::p9_read(ring, cfd, reinterpret_cast<char*>(cur_asset), sizeof(cur_asset));
                                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(cfd), 0, 0, 0, 129));
                                if (cn > 0 && abi::cursor::valid_asset(cur_asset, static_cast<size_t>(cn))) {
                                    cur_asset_len = static_cast<size_t>(cn);
                                    return true;
                                }
                            }
                        }
                        return false;
                    };
                    auto apply_shape = [&](abi::cursor::Shape sh) {
                        if (!dev->hw_cursor || !dev->hw_cursor_set || !ensure_cursor_asset()) return;
                        static uint32_t cbuf[64u * 64u];
                        uint32_t hx = 0, hy = 0;
                        if (abi::cursor::decode_asset_argb64x64(cur_asset, cur_asset_len, sh, cbuf, &hx, &hy)) {
                            dev->hw_cursor_set(dev, cbuf, hx, hy);
                            cursor_inited = true;
                        }
                    };
                    if (starts_with(buf, msg.len, "cursor_shape ")) {
                        size_t pos = 13;
                        const uint32_t sh_id = parse_dec(buf, msg.len, &pos);
                        const auto sh = (sh_id <= 3u) ? static_cast<abi::cursor::Shape>(sh_id) : abi::cursor::Shape::kArrow;
                        apply_shape(sh);
                    } else {
                        size_t pos = 7;
                        const int32_t cx = static_cast<int32_t>(parse_dec(buf, msg.len, &pos));
                        const int32_t cy = static_cast<int32_t>(parse_dec(buf, msg.len, &pos));
                        uint32_t vis = 1u;
                        if (pos < msg.len) vis = parse_dec(buf, msg.len, &pos);
                        if (dev->hw_cursor && dev->hw_cursor_set && dev->hw_cursor_move) {
                            if (!cursor_inited) apply_shape(abi::cursor::Shape::kArrow);
                            dev->hw_cursor_move(dev, cx, cy, vis != 0u);
                        }
                    }
                    reply_code = static_cast<int32_t>(msg.len);
                } else {
                    reply_code = abi::kErrInval;
                }
            } else if (ep == ep_drm && buf) {
                DrmClientCtx* cctx = get_drm_client(msg.client_id, msg.client_uid);
                if (!cctx) {
                    reply_code = abi::kErrNoMem;
                } else {
                    allow_client_shm(*cctx, msg.shm_id);
                    handle_drm_req(ring, dev, *cctx, buf, msg.len);
                    if (cctx->cs_busy) {
                        cctx->cs_req = msg.req_id, cctx->cs_len = msg.len;
                        continue;
                    }
                    reply_code = (cctx->last_resp.status == 0) ? static_cast<int32_t>(msg.len) : cctx->last_resp.status;
                }
            } else if (ep == ep_data && buf && dev && dev->pixels) {
                if (!can_access_scanout(msg.client_id, msg.client_uid)) {
                    reply_code = abi::kErrPerm;
                } else {
                    const size_t off = static_cast<size_t>(msg.file_offset);
                    if (off < dev->fb_bytes) {
                        size_t n = msg.len;
                        if (n > dev->fb_bytes - off) n = dev->fb_bytes - off;
                        if (dev->hw_wait_idle) dev->hw_wait_idle(dev); // CPU writes must not race queued 2D work
                        if ((off & 3u) == 0u && (n & 3u) == 0u) {
                            auto* dst32 = dev->pixels + (off / 4u);
                            const auto* src8 = reinterpret_cast<const uint8_t*>(buf);
                            const size_t words = n / 4u;
                            for (size_t i = 0; i < words; ++i) {
                                dst32[i] = abi::cpu_to_le32(abi::rd_le32(src8 + i * 4u));
                            }
                        } else {
                            auto* dst = reinterpret_cast<volatile uint8_t*>(dev->pixels) + off;
                            for (size_t i = 0; i < n; ++i) dst[i] = static_cast<uint8_t>(buf[i]);
                        }
                        reply_code = static_cast<int32_t>(n);
                    }
                }
            } else {
                reply_code = abi::kErrInval;
            }
        }

        reply(ring, msg.req_id, reply_code);
    }
}
