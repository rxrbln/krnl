// Framebuffer and DRM command-stream server (/dev/fb0, /dev/drm0)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/cursor.h"
#include "abi/drm.h"
#include "common/lru_cache.h"
#include "common/mem.h"
#include "common/ring_client.h"
#include "common/stop.h"
#include "core/i2c.h"
#include "core/util/range_heap.h"
#include "core/util/sw_2d.h"
#include "core/util/sw_rast.h"
#include "core/vec.h"
#include "drivers/common/mode.h"
#include "drivers/fb_drv.h"
#include "gpu-srv/bo_index.h"
#include "gpu-srv/color_view.h"
#include "gpu-srv/pace.h"
#include "gpu-srv/shared_buf.h"
#include "gpu-srv/vram_zero.h"

namespace {


usr::ShmVaMap g_shm; // Mapping::owner = client pid
gpusrv::SharedBufs g_shared;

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
    if (g_shared.has(shm_id)) return nullptr; // for the GPU, not for requests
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
    if (vram && dev) gpusrv::gpu_wait_idle(dev);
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
    uint64_t  geometry_version = 0;
    gpusrv::FileId owner; // the open that made it
    bool      owner_alive = true;
    uint8_t   importer_count = 0;
    gpusrv::FileId importers[4]{}; // other opens granted access via kGemImport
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
    bool      high = false; // GPU-only, no pixels mapping
    bool      in_vram  = false; // the GPU reaches it at vram_off
    bool      sys      = false; // ... or by hw_sys_take, hw_sys_map
    bool      shared   = false; // pages of g_shared
    uint64_t  alloc    = 0;     // heap range start (VRAM offset or slab VA)
    uint64_t  alloc_sz = 0;
    gpu::pipe::Texture tex;     // kGemFlagTexture metadata
    uint32_t  use      = 0;     // abi::kTexUse* hint of textures, VRAM colour and depth buffers (0: not known)
    fb::ColorSurf color;        // tiling != 0: colour buffer in the driver's layout, without pixels
    volatile uint32_t* pixels = nullptr;
};

// Resolved vertex bindings also hold the version. Invalidate them
// before handing a mutable view to the caller, even on a partial write.
void revoke_geometry(GemBo& bo) {
    if (!bo.geometry_version) return;
    bo.geometry_version = 0;
    gpusrv::pipe_bo_invalidated();
}

constexpr uint64_t kPoolMinBytes = 256u * 1024u; // pools of system memory for smaller BOs without VRAM
constexpr uint64_t kMaxBoBytes = 0xfffff000u; // sizes and offsets of the ABI are 32-bit, the heaps refuse what does not fit
constinit gpu::RangeHeap g_vram_heap; // [fb_bytes, vram_total): offscreen VRAM
// Prefer the upper range to leave low addresses for resources with narrower addressing.
constexpr uint64_t kFourGiB = uint64_t{1} << 32;
constinit gpu::RangeHeap g_high[2];
bool g_high_ready = false;
uint64_t g_high_bytes = 0, g_above4g_bytes = 0;
// Freed VRAM BO ranges the GPU may still access: back to g_vram_heap once their fence token passed
struct Retiring {
    uint64_t alloc, alloc_sz, token, vram_off;
    bool sys;
    uint32_t shared; // SHM id of a shared buffer, or 0
};
gpu::Vec<Retiring> g_retiring;
// Rings the driver gave up (FbDev::hw_lost) since the start, and whether it has none now as far as the server noticed
uint32_t g_epoch = 0u;
bool g_lost = false;
constinit gpu::RangeHeap g_slab_heap;
uint64_t g_vram_heap_end = 0; // heap covers [fb_bytes, end); grows when a driver attaches more VRAM
uint32_t g_tex_serial = 0;
// An open of /dev/dri/card0 (kServeOpenNotify): its objects, state and losses. Forks of the opener use it too.
struct DrmClientCtx {
    gpusrv::FileId file;
    uint32_t     slot_idx = 0u;   // namespace of its k3d shader ids, 16 bits
    uint32_t     client_pid = 0u; // the process that opened it
    uint16_t     client_uid = 0u; // of its last request
    gpu::Vec<uint32_t> users;     // other processes that sent requests (forks of the opener)
    uint64_t     cs_turn = 0u;    // when its command stream had its last turn (continue_any_cs)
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
    uint32_t dropped = 0; // superseded by the current command stream
    int32_t flip_error = 0; // asynchronous failure, reported on the next submit
    gpusrv::PipeClient* pipe = nullptr; // pipe command state, created on first use
    gpusrv::Losses losses;
    uint32_t     epoch = 0u; // g_epoch at its open: a file from before a lost ring stays refused
    // Command stream that used up its turn: what followed the unfinished draw and the request to answer
    bool         cs_busy = false;
    gpu::Vec<uint8_t> cs_rest;
    size_t       cs_off = 0; // into cs_rest
    uint32_t     cs_req = 0u, cs_len = 0u;
    bool         cs_held = false; // before a command, for its unfinished GPU work
    gpu::Vec<abi::IpcMsg> waiting; // requests that came meanwhile
    gpusrv::Pace::Client pace;
    uint32_t     shown = 0u;      // surface it showed last
    uint64_t     shown_turn = 0u; // g_shown_turn then, 0: never
    int32_t      reply_pass_fd = -1; // kernel cap fd to transfer on the next kIpcReply
};

constinit gpu::Vec<GemBo> g_gem_bos; // grows with the live BO count; freed slots are reused
constinit gpusrv::BoIndex g_gem_index; // handle to g_gem_bos slot of the live BOs

GemBo* gem_find(uint32_t handle) {
    const size_t i = g_gem_index.find(handle);
    return i < g_gem_bos.size() && g_gem_bos[i].used && g_gem_bos[i].handle == handle ? &g_gem_bos[i] : nullptr;
}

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
gpu::Vec<DrmClientCtx*> g_drm_clients; // open files; their addresses stay, the work log holds their losses
uint32_t g_next_fid = 1u;

bool shm_used_by_gem_bo(uint32_t shm_id) {
    if (shm_id == 0u) return false;
    for (size_t i = 0; i < g_gem_bos.size(); ++i) {
        if (g_gem_bos[i].used && g_gem_bos[i].shm_id == shm_id) return true;
    }
    return false;
}
uint32_t     g_next_gem_handle = 1u, g_active_crtc_handle = abi::kDrmHandleScanout,
             g_drm_fence_seq = 0u, g_drm_master_pid = 0u;
gpusrv::FileId g_last_3d_file; // whose k3d state the registers hold
// Heap bytes of open BOs (VRAM, system memory) and their highest values since the start, for /dev/fb0/ctl
uint64_t g_bo_bytes[2], g_bo_peak[2];

void bo_account(const GemBo& bo, bool add) {
    if (bo.high) {
        const uint64_t delta = add ? bo.alloc_sz : -bo.alloc_sz;
        g_high_bytes += delta;
        if (bo.vram_off >= kFourGiB) g_above4g_bytes += delta;
    }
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

bool bo_accessible(const GemBo& bo, gpusrv::FileId file) {
    if (file.fid == 0u) return false;
    if (bo.owner_alive && bo.owner == file) return true;
    for (uint8_t i = 0; i < bo.importer_count; ++i)
        if (bo.importers[i] == file) return true;
    return false;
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

gpusrv::WorkLog g_work;
gpusrv::Offenders g_offenders;
gpusrv::Pace g_pace;

// Work that the device gets meanwhile belongs to this client.
struct WorkScope {
    fb::FbDev* d;
    WorkScope(fb::FbDev* dev, gpusrv::Losses& c) : d(dev) { g_work.enter(d, c); }
    ~WorkScope() { g_work.leave(d); }
};
abi::IoRing* g_ring = nullptr; // the server's ring, for reads outside the request handlers' arguments

DrmClientCtx* find_drm_file(gpusrv::FileId file) {
    for (DrmClientCtx* c : g_drm_clients)
        if (c->file == file) return c;
    return nullptr;
}

// Whether an open still serves the process, as its opener or as a user (a fork that inherited it): until then its
// mappings stay, open files keep their ids in allowed_shms
bool has_drm_file(uint32_t pid) {
    for (const DrmClientCtx* c : g_drm_clients) {
        if (c->client_pid == pid) return true;
        for (uint32_t u : c->users)
            if (u == pid) return true;
    }
    return false;
}

// Guilty resets of a process: of its open files and of those it closed
uint32_t process_guilty(uint32_t pid) {
    uint32_t n = g_offenders.guilty(pid);
    for (const DrmClientCtx* c : g_drm_clients) n += c->client_pid == pid ? c->losses.guilty : 0u;
    return n;
}
bool process_refused(uint32_t pid) { return process_guilty(pid) >= gpusrv::kMaxGuilty; }
// Its GPU is gone: the driver has no ring, or had none since the file was opened
bool file_lost(const fb::FbDev* dev, const DrmClientCtx& c) { return dev->hw_lost || c.epoch != g_epoch; }

// kOpen: a new file, answered with its fid (> 0) or an error
int32_t open_drm_file(uint32_t pid, uint16_t uid) {
    static uint32_t next_slot = 0;
    if (g_drm_clients.size() >= 0xffffu) return abi::kErrNoMem; // ns_shader_id() has 16 bits for the slot
    auto taken = [](uint32_t slot) {
        for (const DrmClientCtx* c : g_drm_clients)
            if (c->slot_idx == slot) return true;
        return false;
    };
    uint32_t slot = next_slot;
    while (taken(slot)) slot = (slot + 1u) % 0xffffu;
    next_slot = (slot + 1u) % 0xffffu;
    uint32_t fid = g_next_fid;
    while (fid == 0u || fid > 0x7fffffffu || find_drm_file({fid})) fid = fid > 0x7fffffffu ? 1u : fid + 1u;
    DrmClientCtx* c = usr::make<DrmClientCtx>();
    if (!c || !g_drm_clients.push(c)) return usr::destroy(c), abi::kErrNoMem;
    g_next_fid = fid + 1u;
    c->file = {fid}, c->slot_idx = slot, c->client_pid = pid, c->client_uid = uid, c->epoch = g_epoch;
    if (g_drm_master_pid == 0u && pid != 0u) g_drm_master_pid = pid;
    return static_cast<int32_t>(fid);
}

// The file of a request; it also counts the sender as a user. nullptr leaves the reason in status.
DrmClientCtx* drm_file_of(const abi::IpcMsg& msg, int32_t& status) {
    DrmClientCtx* c = find_drm_file({msg.fid});
    status = abi::kErrReset; // a file of the server before this one: its objects are gone
    if (!c) return nullptr;
    bool known = msg.client_id == c->client_pid;
    for (uint32_t u : c->users) known |= u == msg.client_id;
    status = abi::kErrNoMem; // unknown users would lose their mappings while they still use the file
    if (!known && !c->users.push(msg.client_id)) return nullptr;
    c->client_uid = msg.client_uid;
    return c;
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
    bool     raster_present = false; // fixed scanout, same byte layout as kXrgb8888
    fb::ColorSurf color; // as in GemBo
};

uint64_t g_flips, g_copies, g_raster_copies, g_buffered, g_flip_waits, g_cs_reads; // presented and queued images
uint64_t g_overlap, g_two_frames;
// Triple buffering permits one queued image, one on screen and a third
// being rendered. Retire the queued image before reusing either older BO.
struct BufferedFlip {
    DrmClientCtx* client;
    uint32_t handle;
    SurfaceView src;
    uint64_t fence, draws;
    bool overlapped;
} g_flip{}, g_mailbox{};
uint64_t g_dropped = 0;

bool mailbox_supported(const fb::FbDev* dev) {
    return dev->hw_queue_scanout && (dev->scanout_count >= 4 || dev->hw_scanout_frame);
}

bool flip_pending(fb::FbDev* dev) {
    return g_flip.fence ? !dev->hw_fence_passed(dev, g_flip.fence) : dev->hw_scanout_pending(dev);
}

void finish_flip(fb::FbDev* dev);
uint32_t g_scanout;         // video memory offset the display reads
uint32_t g_scanout_pitch;   // of a surface in the driver's layout, 0: the screen's
bool g_tile_scanout = false, g_tile_rt = true; // new colour buffers of clients that flip, or only draw, get the driver's layout
bool g_tile_tex = true;                        // new typed textures get it, where FbDev::linear_tex leaves the choice

bool has_color_layout(const fb::FbDev* dev) {
    return dev->pipe_draw && dev->color_layout && dev->color_show && dev->color_cpu_begin && dev->color_cpu_end;
}

// The driver's layout of a colour buffer for its uses; false: linear rows
bool color_layout(fb::FbDev* dev, abi::Fmt2d fmt, uint32_t w, uint32_t h, uint32_t use, fb::ColorSurf& s) {
    s = {};
    if (!(use & abi::kTexUseTarget) || !(use & abi::kTexUseScanout ? g_tile_scanout : g_tile_rt) || !has_color_layout(dev)) return false;
    s.fmt = gpu::fmt2d(fmt).pipe, s.width = w, s.height = h, s.use = use;
    const bool ok = dev->color_layout(dev, s) && s.tiling && s.pitch && s.bytes && s.bytes <= kMaxBoBytes && !(s.align & (s.align - 1));
    if (!ok) s = {};
    return ok;
}

bool sys_take(abi::IoRing& ring, fb::FbDev* dev, uint64_t bytes, uint64_t& off, uint8_t*& cpu) {
    if (!dev->hw_sys_take) return false;
    if (dev->hw_sys_take(dev, bytes, off, cpu)) return true;
    static constexpr const char* kL[] = {" bytes=", " sys_used="};
    const uint64_t v[] = {bytes, dev->sys_used};
    static bool warned = false;
    if (!warned) warned = true, cons_log(ring, "no system pages for a BO:", kL, v, 2);
    return false;
}

// System pages for a colour BO that video memory has no room for. No plane reads them, so the layout is that of a target only.
bool color_sys_take(abi::IoRing& ring, fb::FbDev* dev, abi::Fmt2d fmt, uint32_t w, uint32_t h, uint32_t use, fb::ColorSurf& s, uint64_t& off) {
    uint8_t* cpu = nullptr;
    if (!color_layout(dev, fmt, w, h, use & ~abi::kTexUseScanout, s) || !sys_take(ring, dev, (s.bytes + 4095u) & ~uint64_t{4095}, off, cpu))
        return false;
    if (!(off & (s.align - 1u))) return true;
    return dev->hw_sys_give(dev, off), false;
}

bool set_scanout(fb::FbDev* dev, uint64_t at, bool vsync) {
    const uint32_t off = static_cast<uint32_t>(at);
    const bool ok = at < vram_total(dev) && dev->hw_set_scanout && dev->hw_set_scanout(dev, off, vsync); // no plane reads system pages
    if (ok) g_scanout = off, g_scanout_pitch = 0;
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

// Only callers that ask for them get surfaces in the driver's layout, which have no pixels for the CPU.
bool resolve_surface(fb::FbDev* dev, uint32_t handle, SurfaceView* out, gpusrv::FileId file, bool* out_perm_denied = nullptr,
                     bool any_layout = false, bool for_present = false, bool readback = false) {
    if (out_perm_denied) *out_perm_denied = false;
    if (!dev || !dev->pixels) return false;
    if (handle == abi::kDrmHandleScanout) {
        const DrmClientCtx* c = find_drm_file(file);
        if (!c || !can_access_scanout(c->client_pid, c->client_uid)) {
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
    GemBo* bo = gem_find(handle);
    if (!bo || (!bo->pixels && !(readback && bo->high) && !(any_layout && bo->color.tiling))) return false;
    if (!bo_accessible(*bo, file)) {
        if (out_perm_denied) *out_perm_denied = true;
        return false;
    }
    revoke_geometry(*bo); // Legacy surface commands can write through pixels.
    // Only bypass host resolution when a bitwise copy has blit_2d's semantics.
    // Textures and buffers (kNative) are not 2D surfaces. Other layouts may
    // need conversion or may be shown directly by a display engine.
    // A flippable VRAM scanout BO will be flushed directly by hw_set_scanout (with dead Z/S discard).
    const bool flip_defer = for_present && dev->pipe_raster_present && dev->hw_set_scanout &&
                            bo->in_vram && dev->hw_present && !bo->color.tiling && bo->bpp == 32 &&
                            bo->pitch == dev->pitch && bo->height >= dev->height;
    out->raster_present = for_present && dev->pipe_raster_present && !flip_defer &&
                          !g_scanout &&
                          bo->pixels && !bo->color.tiling && bo->bpp == 32 &&
                          (bo->fmt == abi::Fmt2d::kArgb8888 || bo->fmt == abi::Fmt2d::kXrgb8888);
    if (!bo->high && !out->raster_present && !flip_defer && dev->pipe_resolve_host &&
        !dev->pipe_resolve_host(dev, reinterpret_cast<uintptr_t>(bo->pixels), bo->size))
        return false;
    const uint32_t bps = (bo->bpp >= 8u) ? (bo->bpp / 8u) : 4u;
    out->pixels   = bo->pixels;
    out->width    = bo->width;
    out->height   = bo->height;
    out->stride   = (bo->pitch >= bo->width * bps) ? (bo->pitch / bps) : bo->width;
    out->bpp      = bo->bpp;
    out->size     = bo->size;
    out->vram_off = bo->vram_off;
    out->tex_fmt  = bo->tex_fmt;
    out->mip_levels = bo->mip_levels;
    for (uint32_t k = 0; k + 1u < out->mip_levels; ++k) out->mip_rel[k] = bo->mip_rel[k];
    out->is_vram  = bo->in_vram && dev->hw_present;
    out->color    = bo->color;
    return true;
}

} // namespace

bool gpusrv::bo_view(fb::FbDev* dev, uint32_t handle, FileId file, BoView& out, BoUse use) {
    const bool raster_attachment = use == BoUse::kRasterAttachment;
    out = {};
    if (!dev || !dev->pixels) return false;
    if (g_flip.client && handle == abi::kDrmHandleScanout) finish_flip(dev);
    if (handle == abi::kDrmHandleScanout) {
        const DrmClientCtx* c = find_drm_file(file);
        if (!c || !can_access_scanout(c->client_pid, c->client_uid)) return false;
        if (!raster_attachment && dev->pipe_raster_flush && !dev->pipe_raster_flush(dev, false)) return false;
        out.cpu = reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(dev->pixels));
        out.in_vram = dev->hw_present, out.size = dev->fb_bytes;
        out.width = dev->width, out.height = dev->height, out.pitch = dev->pitch, out.bpp = 32;
        out.flags = abi::kGemFlagScanout, out.fmt = abi::Fmt2d::kXrgb8888;
        return true;
    }
    GemBo* b = gem_find(handle);
    if (!b || (!b->pixels && !b->color.tiling && !b->high) || !bo_accessible(*b, file)) return false;
    GemBo& bo = *b;
    if (g_flip.client && bo.in_vram && (bo.vram_off == g_scanout || bo.vram_off == g_flip.src.vram_off ||
        (g_mailbox.client && bo.vram_off == g_mailbox.src.vram_off)))
        finish_flip(dev);
    out.high = bo.high;
    if (!bo.high && !raster_attachment && dev->pipe_resolve_host &&
        !dev->pipe_resolve_host(dev, reinterpret_cast<uintptr_t>(bo.pixels), bo.size)) return false;
    if (use == BoUse::kLinear && bo.tex.driver_layout && bo.tex.samples > 1 && dev->pipe_ms_linearize) {
        auto t = bo.tex;
        t.mem = {bo.vram_off, bo.size};
        if (!bo.in_vram || !dev->pipe_ms_linearize(dev, t)) return false;
        bo.tex.driver_layout = false;
        bo.tex.serial = ++g_tex_serial;
        pipe_bo_invalidated();
    }
    // Only a vertex or index fetch is guaranteed read-only. Revoke on
    // every other view, including storage, copies and ordinary BO writes.
    // Tokens are service-wide and never follow recycled handles or pages.
    if (use != BoUse::kGeometry) revoke_geometry(bo);
    else if ((bo.flags & abi::kGemFlagBuffer) && !bo.shm_id && !bo.shared && !bo.in_vram) {
        static uint64_t next = 1;
        if (!bo.geometry_version && next) bo.geometry_version = next++;
        out.geometry_version = bo.geometry_version;
    }
    out.cpu = reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(bo.pixels));
    out.in_vram = bo.in_vram && dev->hw_present, out.vram = bo.vram_off, out.size = bo.size;
    out.width = bo.width, out.height = bo.height, out.pitch = bo.pitch, out.bpp = bo.bpp, out.flags = bo.flags;
    out.tex_fmt = bo.tex_fmt, out.fmt = bo.fmt, out.tex = bo.tex, out.color = bo.color;
    return true;
}

namespace {

bool g_hw3d_enabled = true;

// Makes the display read a surface; false if it cannot
bool show(fb::FbDev* dev, const SurfaceView& s, bool vsync) {
    if (!s.color.tiling) return flippable(dev, s) && set_scanout(dev, s.vram_off, vsync);
    if (!s.color.shows || s.width != dev->width || s.height < dev->height || !dev->color_show(dev, s.color, vsync)) return false;
    g_scanout = static_cast<uint32_t>(s.vram_off), g_scanout_pitch = s.color.pitch;
    return true;
}

// Flips to a surface if it may, or copies w x h pixels from (sx, sy) to (x, y) on the screen
int32_t present(fb::FbDev* dev, DrmClientCtx& cctx, uint32_t handle, const SurfaceView& src, bool may_flip, bool vsync, uint32_t x,
                uint32_t y, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    // A partial present can use retained GPU tiles even on a display
    // with page flips. A flip needs the complete image in its own BO.
    if (src.raster_present) {
        if (may_flip && flippable(dev, src)) {
            if (dev->pipe_raster_flush && !dev->pipe_raster_flush(dev, false)) return abi::kErrInval;
            if (dev->pipe_resolve_host &&
                !dev->pipe_resolve_host(dev, reinterpret_cast<uintptr_t>(src.pixels), src.size)) return abi::kErrInval;
        }
    }
    if (may_flip && show(dev, src, vsync)) return ++g_flips, note_shown(cctx, handle), 0;
    if (src.pixels == dev->pixels) return 0;
    ++g_copies;
    // Try the retained image before bo_view resolves it for CPU access.
    if (src.raster_present &&
        x == sx && y == sy && w && h && x < src.width && w <= src.width - x && y < src.height && h <= src.height - y &&
        x < dev->width && w <= dev->width - x && y < dev->height && h <= dev->height - y) {
        const auto r = dev->pipe_raster_present(dev, reinterpret_cast<uintptr_t>(src.pixels), src.stride * 4u, {x, y, w, h});
        if (r == fb::FbDev::RasterResult::kSubmitted) return ++g_raster_copies, 0;
        if (r == fb::FbDev::RasterResult::kFailed) return abi::kErrInval;
    }
    gpusrv::BoView dv, sv;
    if (!gpusrv::bo_view(dev, abi::kDrmHandleScanout, cctx.file, dv) || !gpusrv::bo_view(dev, handle, cctx.file, sv)) return 0;
    // The client flipped before: the screen goes back to the framebuffer, around a part with the image shown so far
    const bool back = g_scanout && cctx.shown == g_active_crtc_handle;
    const uint32_t cw = w < src.width ? w : src.width, ch = h < src.height ? h : src.height;
    if (back && (x || y || cw < dev->width || ch < dev->height)) {
        gpusrv::BoView shown;
        if (!gpusrv::bo_view(dev, cctx.shown, cctx.file, shown)) return abi::kErrInval;
        if (const int32_t r = gpusrv::blit_2d(dev, dv, shown, 0, 0, 0, 0, dev->width, dev->height)) return r;
    }
    const int32_t r = gpusrv::blit_2d(dev, dv, sv, x, y, sx, sy, w, h);
    if (!r && back && set_scanout(dev, 0u, vsync)) note_shown(cctx, abi::kDrmHandleScanout);
    return r;
}

// Wait only for this image. A newer command stream may already be on
// the same ring. Clear the slot before any fallback resolves a BO.
void retire_flip(fb::FbDev* dev) {
    if (!g_flip.client) return;
    DrmClientCtx& c = *g_flip.client;
    g_flip.client = nullptr;
    if (file_lost(dev, c)) {
        if (!g_flip.fence && dev->hw_set_scanout && dev->hw_set_scanout(dev, 0u, false)) {
            g_scanout = 0;
            g_scanout_pitch = 0;
        }
        c.flip_error = abi::kErrReset;
        return;
    }
    const WorkScope scope(dev, c.losses);
    const uint32_t off = static_cast<uint32_t>(g_flip.src.vram_off);
    // A zero token denotes a display latch already armed at submission.
    const bool shown = g_flip.fence ? dev->hw_flip_fenced(dev, off, g_flip.fence)
                                    : dev->hw_set_scanout(dev, off, false);
    if (shown) {
        g_scanout = off, g_scanout_pitch = 0;
        ++g_flips;
        note_shown(c, g_flip.handle);
    } else {
        c.flip_error = dev->hw_lost ? abi::kErrReset :
            present(dev, c, g_flip.handle, g_flip.src, true, false, 0, 0, 0, 0, dev->width, dev->height);
    }
}

// Only the software slot can be replaced. Never rewrite a shadow address
// while the display may be latching it. A drain also waits for the last
// queued image so reads, explicit vsync and client teardown see it.
void advance_flip(fb::FbDev* dev, bool drain) {
    retire_flip(dev);
    if (!g_mailbox.client) return;
    BufferedFlip next = g_mailbox;
    g_mailbox = {};
    DrmClientCtx& client = *next.client;
    if (client.flip_error) return;
    if (dev->hw_queue_scanout(dev, static_cast<uint32_t>(next.src.vram_off))) {
        g_flip = next;
        if (drain) retire_flip(dev);
    } else {
        client.flip_error = present(dev, client, next.handle, next.src, true, false, 0, 0, 0, 0, dev->width, dev->height);
    }
}

void finish_flip(fb::FbDev* dev) { advance_flip(dev, true); }

// Count only published graphics work, never a CPU-side queued request.
// A second end-of-frame fence before the first completes is stronger
// evidence than just a draw from the following frame.
void check_overlap(fb::FbDev* dev, bool end) {
    if (!g_flip.client || dev->hw_lost || (g_flip.overlapped && !end) ||
        gpusrv::g_pipe_hw_draws == g_flip.draws) return;
    if (g_flip.fence) {
        const uint64_t next = dev->hw_fence(dev);
        if (!next || next == g_flip.fence) return;
    } else if (!end) {
        // Tile draws may only be staged until the next present flushes them.
        return;
    }
    if (!flip_pending(dev)) return;
    if (!g_flip.overlapped) ++g_overlap, g_flip.overlapped = true;
    if (end) ++g_two_frames;
}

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
    if (s.is_vram && dev) gpusrv::gpu_wait_idle(dev);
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
    if (dst.is_vram && dev) gpusrv::gpu_wait_idle(dev);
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
    const uint64_t start = v.vram + off;
    const bool gpu = v.in_vram && dev->hw_read_rect && !dev->hw_lost && !((start | reinterpret_cast<uintptr_t>(out)) & 3u);
    for (uint32_t done = 0, part; done < n; done += part) {
        const uint64_t at = start + done;
        const uint32_t x = static_cast<uint32_t>(at % kRow), left = n - done;
        const uint32_t h = x || left < kRow ? 1u : left / kRow < kMaxRows ? left / kRow : kMaxRows;
        const uint32_t w = h > 1u || left >= kRow - x ? kRow - x : left & ~3u;
        auto* d = reinterpret_cast<uint32_t*>(out + done);
        if (gpu && w && dev->hw_read_rect(dev, at - x, 0, kRow, x / 4u, 0, w / 4u, h, d)) {
            part = w * h;
            for (uint32_t i = 0; i < part / 4u; ++i) d[i] = abi::le32_to_cpu(d[i]);
            continue;
        }
        // drivers leave small parts to the CPU, like the rest of a row that the buffer starts in
        if (v.in_vram) gpusrv::gpu_wait_idle(dev);
        part = gpu && w ? w * h : left;
        const volatile uint8_t* src = v.cpu + off + done;
        uint32_t i = 0;
        for (; i < part && ((reinterpret_cast<uintptr_t>(src + i) | reinterpret_cast<uintptr_t>(out + done + i)) & 3u); ++i) out[done + i] = src[i];
        for (; part - i >= 4u; i += 4u) *reinterpret_cast<uint32_t*>(out + done + i) = *reinterpret_cast<const volatile uint32_t*>(src + i);
        for (; i < part; ++i) out[done + i] = src[i];
    }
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

// Pixels of a colour buffer in the driver's layout: rows of its format padded to words, or a word for each
bool color_read(fb::FbDev* dev, const gpusrv::BoView& v, const gpu::pipe::Rect& r, bool raw, uint32_t* out) {
    constexpr uint32_t kBandBytes = 1u << 20; // stays in the cache of the CPU between the two copies
    const uint32_t row = r.w * (v.bpp / 8u), pitch = (row + 3u) & ~3u, most = row < kBandBytes ? kBandBytes / row : 1u;
    if ((raw || v.bpp == 32u) && dev->color_read && dev->color_read(dev, v.color, r, reinterpret_cast<uint8_t*>(out), pitch)) {
        for (size_t i = 0; !raw && i < size_t{r.w} * r.h; ++i) out[i] = abi::le32_to_cpu(out[i]);
        return true;
    }
    for (uint32_t at = 0, n; at < r.h; at += n) {
        n = r.h - at < most ? r.h - at : most;
        gpusrv::ColorView from;
        if (!from.open(dev, v.color, {r.x, r.y + at, r.w, n}, true)) return false;
        SurfaceView t;
        t.pixels = reinterpret_cast<volatile uint32_t*>(from.at()), t.bpp = v.bpp, t.tex_fmt = v.tex_fmt;
        for (uint32_t y = 0; y < n; ++y, out += raw ? pitch / 4u : r.w) {
            if (raw || v.bpp == 32u) __builtin_memcpy(out, from.at() + size_t{y} * from.pitch(), row);
            for (uint32_t x = 0; !raw && x < r.w; ++x) out[x] = v.bpp == 32u ? abi::le32_to_cpu(out[x]) : tex_read(t, y * from.pitch(), x);
        }
    }
    return true;
}

// n bytes from off on of the rows that the screen would have, of a buffer in the driver's layout
bool color_rows(fb::FbDev* dev, const GemBo& bo, size_t off, size_t n, char* out) {
    const uint32_t y0 = static_cast<uint32_t>(off / dev->pitch), y1 = static_cast<uint32_t>((off + n - 1) / dev->pitch);
    const uint32_t w = bo.width < dev->width ? bo.width : dev->width;
    for (size_t i = 0; i < n; ++i) out[i] = 0;
    if (y0 >= bo.height) return true;
    const uint32_t h = (y1 < bo.height ? y1 + 1u : bo.height) - y0;
    gpusrv::ColorView from;
    if (!from.open(dev, bo.color, {0, y0, w, h}, true)) return false;
    for (uint32_t y = 0; y < h; ++y) {
        const size_t at = size_t{y0 + y} * dev->pitch, end = at + size_t{w} * (bo.bpp / 8u);
        const size_t a = at > off ? at : off, b = end < off + n ? end : off + n;
        if (a < b) __builtin_memcpy(out + (a - off), from.at() + size_t{y} * from.pitch() + (a - at), b - a);
    }
    return true;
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
    if (t.is_vram && !synced) gpusrv::gpu_wait_idle(dev), synced = true;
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

// Runs the commands from off on, resume: after finishing the one the last call left with kPipeMore.
// shared: the client can write to cs meanwhile, so each command is copied before it is checked, upload data excepted.
int32_t run_drm_cs(fb::FbDev* dev, DrmClientCtx& cctx, const uint8_t* cs, size_t cs_bytes, size_t& off, bool resume, bool shared,
                   uint32_t cs_shm_id = 0u, uint64_t cs_shm_base_off = 0u) {
    if (!dev || (!resume && (!cs || cs_bytes < 4u))) return abi::kErrInval;
    if (process_refused(cctx.client_pid)) return abi::kErrReset;
    const bool lost = file_lost(dev, cctx); // only freeing, queries and the display go on
    uint32_t slice = kCsVerts;
    struct HwFlushGuard {
        fb::FbDev* d;
        ~HwFlushGuard() {
            if (d && d->hw_flush && !d->hw_lost) d->hw_flush(d);
            check_overlap(d, false);
        }
    } flush_guard{dev};
    if (lost) {
    } else if (gpusrv::pipe_is_fixed(cctx.pipe)) {
        g_last_3d_file = {}; // the registers are no client's of the old commands
    } else if (!(cctx.file == g_last_3d_file)) {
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
        g_last_3d_file = cctx.file;
    }
    if (resume && lost) return abi::kErrReset;
    const bool held = cctx.cs_held;
    cctx.cs_held = false;
    if (resume && !held)
        if (const int32_t r = gpusrv::pipe_resume(dev, *cctx.pipe, cctx.file, slice)) return r;
    while (off + 4u <= cs_bytes) {
        const uint32_t hdr = abi::rd_le32(cs + off);
        const abi::GpuCmdOp op = abi::gpu_cmd_op(hdr);
        const uint16_t words = abi::gpu_cmd_words(hdr);
        if (words == 0 || off + static_cast<size_t>(words) * 4u > cs_bytes) {
            return abi::kErrInval;
        }
        if (const gpusrv::WorkKind kind = gpusrv::work_kind(op); !lost && kind != gpusrv::WorkKind::kNone && gpusrv::Pace::works(dev))
            if ((cctx.cs_held = !g_pace.next(dev, cctx.pace, kind, gpusrv::host_now_ns))) return gpusrv::kPipeMore;
        const uint8_t* cmd = cs + off;
        const uint8_t* payload = nullptr;
        uint32_t local_cmd[64];
        if (shared) {
            const uint32_t head = gpusrv::upload_head(op);
            const bool upload = head && head < words;
            const size_t n = size_t{upload ? head : words} * 4u;
            if (upload) payload = cmd + n;
            if (n <= sizeof(local_cmd)) {
                __builtin_memcpy(local_cmd, cmd, n);
                abi::wr_le32(reinterpret_cast<uint8_t*>(local_cmd), hdr);
                cmd = reinterpret_cast<const uint8_t*>(local_cmd);
            } else {
                g_cmd.clear();
                if (!g_cmd.append(cmd, n)) return abi::kErrNoMem;
                abi::wr_le32(g_cmd.data(), hdr);
                cmd = g_cmd.data();
            }
        }
        auto arg = [&](uint16_t idx) -> uint32_t { return abi::rd_le32(cmd + static_cast<size_t>(idx) * 4u); };
        // Complete the next frame while DE2 is latching its predecessor.
        // Only the copy path can consume tiles that have not been flushed.
        const bool defer_present_flush = op == abi::GpuCmdOp::kPresent && dev->pipe_raster_present && !dev->hw_queue_scanout;
        if (dev->pipe_raster_flush && !gpusrv::is_pipe_op(op) && !defer_present_flush &&
            !dev->pipe_raster_flush(dev, false)) return abi::kErrInval;
        const bool mailbox = op == abi::GpuCmdOp::kPresent && words >= 7 && mailbox_supported(dev) &&
            (arg(6) & abi::kPageFlipFlagMailbox) && (arg(6) & abi::kPageFlipFlagBuffered) &&
            !(arg(6) & abi::kPageFlipFlagVsync) && !arg(2) && !arg(3) &&
            (!arg(4) || arg(4) >= dev->width) && (!arg(5) || arg(5) >= dev->height) &&
            off + words * 4u == cs_bytes && g_flip.client == &cctx;
        if (g_flip.client && !gpusrv::is_pipe_op(op) && op != abi::GpuCmdOp::kNop) {
            if (op == abi::GpuCmdOp::kPresent) check_overlap(dev, true);
            if (!mailbox) finish_flip(dev);
        }
        if (op == abi::GpuCmdOp::kNop) {
            // No-op
        } else if (lost && gpusrv::is_pipe_op(op)) {
            if (!cctx.pipe && !(cctx.pipe = gpusrv::pipe_client_create(&cctx.losses))) return abi::kErrNoMem;
            if (const int32_t r = gpusrv::pipe_exec_lost(dev, *cctx.pipe, cmd, words)) return off += size_t{words} * 4u, r;
        } else if (lost && !gpusrv::is_2d_op(op) && op != abi::GpuCmdOp::kPresent) {
            return off += size_t{words} * 4u, abi::kErrReset;
        } else if (gpusrv::is_pipe_op(op)) {
            if (!cctx.pipe && !(cctx.pipe = gpusrv::pipe_client_create(&cctx.losses))) return abi::kErrNoMem;
            const uint64_t payload_shm_off = (shared && cs_shm_id && payload)
                ? (cs_shm_base_off + static_cast<uint64_t>(payload - cs)) : 0u;
            if (const int32_t r = gpusrv::pipe_exec(dev, *cctx.pipe, cctx.file, cmd, words, &slice, payload,
                                                    (shared && payload) ? cs_shm_id : 0u, payload_shm_off)) {
                off += size_t{words} * 4u;
                return r;
            }
        } else if (gpusrv::is_2d_op(op)) {
            if (const int32_t r = gpusrv::exec_2d(dev, cctx.file, cmd, words)) return r;
        } else if (op == abi::GpuCmdOp::kPresent && words >= 6u) {
            SurfaceView dst{}, src{};
            bool perm_denied = false;
            if (!resolve_surface(dev, abi::kDrmHandleScanout, &dst, cctx.file, &perm_denied)) {
                if (perm_denied) return abi::kErrPerm;
            } else if (resolve_surface(dev, arg(1), &src, cctx.file, &perm_denied, true, true)) {
                const bool vsync = (words >= 7u) ? ((arg(6) & abi::kPageFlipFlagVsync) != 0u) : true;
                const uint32_t w = arg(4) ? arg(4) : src.width, h = arg(5) ? arg(5) : src.height;
                // around a smaller rectangle the screen stays as it is
                const bool whole = !arg(2) && !arg(3) && w >= dst.width && h >= dst.height;
                const bool buffered = !lost && whole && !vsync && (dev->hw_flip_fenced || dev->hw_queue_scanout) &&
                    (arg(6) & abi::kPageFlipFlagBuffered) && off + words * 4u == cs_bytes &&
                    !src.color.tiling && src.bpp == 32u && src.vram_off < vram_total(dev) && flippable(dev, src);
                if (mailbox && !buffered) finish_flip(dev);
                const uint64_t fence = buffered && dev->hw_flip_fenced ? dev->hw_fence(dev) : 0;
                bool queued = false;
                if (buffered && dev->hw_queue_scanout) {
                    if (dev->pipe_resolve_host &&
                        !dev->pipe_resolve_host(dev, reinterpret_cast<uintptr_t>(src.pixels), src.size)) return abi::kErrInval;
                    if (mailbox && g_mailbox.client) {
                        cctx.dropped = g_mailbox.handle;
                        ++g_dropped;
                        g_mailbox = {};
                    }
                    if (mailbox && !flip_pending(dev)) retire_flip(dev);
                    queued = g_flip.client || dev->hw_queue_scanout(dev, static_cast<uint32_t>(src.vram_off));
                }
                if (fence || queued) {
                    BufferedFlip& slot = g_flip.client ? g_mailbox : g_flip;
                    slot = {&cctx, arg(1), src, fence, gpusrv::g_pipe_hw_draws, false};
                    // Recheck even unchanged bindings for front-buffer aliases.
                    if (cctx.pipe) gpusrv::pipe_invalidate_draw(*cctx.pipe);
                    if (flip_pending(dev)) ++g_flip_waits;
                    ++g_buffered;
                } else if (const int32_t r = present(dev, cctx, arg(1), src, whole, vsync, arg(2), arg(3), arg(2), arg(3), w, h))
                    return r;
            } else if (perm_denied) {
                return abi::kErrPerm;
            }
        } else if (op == abi::GpuCmdOp::k3dClear && words >= 3u) {
            gpusrv::BoView dst;
            if (gpusrv::bo_view(dev, arg(1), cctx.file, dst)) {
                if (const int32_t r = gpusrv::clear_2d(dev, dst, arg(2))) return r;
            }
        } else if (op == abi::GpuCmdOp::k3dSetState && words >= 3u) {
            cctx.zbuf_handle = arg(1);
            cctx.state_flags = arg(2);
            if (cctx.zbuf_handle != 0u) {
                SurfaceView zb{};
                if (resolve_surface(dev, cctx.zbuf_handle, &zb, cctx.file)) {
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
            if (resolve_surface(dev, arg(1), &zbuf, cctx.file)) {
                surf_clear_z16(dev, zbuf, static_cast<uint16_t>(arg(2) & 0xFFFFu));
            }
        } else if (op == abi::GpuCmdOp::k3dDrawTris && words >= 3u) {
            SurfaceView dst{};
            const uint32_t tri_cnt = arg(2);
            if (static_cast<uint64_t>(tri_cnt) * 9u <= static_cast<uint64_t>(words - 3u)) {
                if (!resolve_surface(dev, arg(1), &dst, cctx.file) ||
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
                if (!resolve_surface(dev, arg(1), &dst, cctx.file) ||
                    dst.bpp != 32u || !valid_surface_bounds(dev, dst)) {
                    return abi::kErrInval;
                }
                if (req_z && (!resolve_surface(dev, cctx.zbuf_handle, &zbuf, cctx.file) ||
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
                resolve_surface(dev, arg(1), &tex, cctx.file) && tex.pixels && tex.bpp == 32u &&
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
                if (tex.is_vram) gpusrv::gpu_wait_idle(dev);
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
                if (!resolve_surface(dev, arg(1), &dst, cctx.file) ||
                    dst.bpp != 32u || !valid_surface_bounds(dev, dst) ||
                    !resolve_surface(dev, arg(2), &tex, cctx.file) ||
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
                if (!resolve_surface(dev, arg(1), &dst, cctx.file) ||
                    dst.bpp != 32u || !valid_surface_bounds(dev, dst) ||
                    !resolve_surface(dev, arg(2), &tex, cctx.file) ||
                    !valid_surface_bounds(dev, tex)) {
                    return abi::kErrInval;
                }
                if (req_z && (!resolve_surface(dev, cctx.zbuf_handle, &zbuf, cctx.file) ||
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
                if (!resolve_surface(dev, arg(1), &dst, cctx.file) ||
                    dst.bpp != 32u || !valid_surface_bounds(dev, dst) ||
                    !resolve_surface(dev, arg(2), &tex0, cctx.file) ||
                    !valid_surface_bounds(dev, tex0) ||
                    !resolve_surface(dev, arg(3), &tex1, cctx.file) ||
                    !valid_surface_bounds(dev, tex1)) {
                    return abi::kErrInval;
                }
                if (req_z && (!resolve_surface(dev, cctx.zbuf_handle, &zbuf, cctx.file) ||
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
                if (!resolve_surface(dev, arg(1), &dst, cctx.file) ||
                    dst.bpp != 32u || !valid_surface_bounds(dev, dst) ||
                    !resolve_surface(dev, arg(2), &tex, cctx.file) ||
                    !valid_surface_bounds(dev, tex)) {
                    return abi::kErrInval;
                }
                if (req_z && (!resolve_surface(dev, cctx.zbuf_handle, &zbuf, cctx.file) ||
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
                if (!resolve_surface(dev, arg(1), &dst, cctx.file) ||
                    dst.bpp != 32u || !valid_surface_bounds(dev, dst) ||
                    !resolve_surface(dev, arg(2), &tex0, cctx.file) ||
                    !valid_surface_bounds(dev, tex0) ||
                    !resolve_surface(dev, arg(3), &tex1, cctx.file) ||
                    !valid_surface_bounds(dev, tex1)) {
                    return abi::kErrInval;
                }
                if (req_z && (!resolve_surface(dev, cctx.zbuf_handle, &zbuf, cctx.file) ||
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
            if (!resolve_surface(dev, arg(1), &tex, cctx.file) ||
                !resolve_surface(dev, arg(5), &src, cctx.file) ||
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
                if (tex.is_vram || src.is_vram) gpusrv::gpu_wait_idle(dev);
                for (uint32_t r = 0; r < h; ++r) {
                    const volatile uint32_t* srow = src.pixels + uint64_t{sy + (flip ? h - 1u - r : r)} * src.stride + sx;
                    for (uint32_t c = 0; c < w; ++c)
                        tex_store(tex, to, (dy + r) * tp + dx + c, texel_to_base(abi::le32_to_cpu(srow[c]), base));
                }
            }
        } else if (op == abi::GpuCmdOp::kTexGenMips && words >= 2u) {
            SurfaceView tex{};
            if (!resolve_surface(dev, arg(1), &tex, cctx.file) || !valid_surface_bounds(dev, tex) ||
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
                resolve_surface(dev, arg(1), &tex, cctx.file) && tex.bpp == 16u &&
                lvl < tex.mip_levels) {
                const uint32_t lw = (tex.width >> lvl) ? (tex.width >> lvl) : 1u;
                const uint32_t lh = (tex.height >> lvl) ? (tex.height >> lvl) : 1u;
                const uint32_t lstride = (lvl == 0u) ? tex.stride : lw;
                const uint32_t byte_off = (lvl == 0u) ? 0u : tex.mip_rel[lvl - 1u];
                if (x <= lw && w <= lw - x && y <= lh && h <= lh - y) {
                    const auto* src16 = reinterpret_cast<const uint16_t*>(cmd + 28u);
                    if (tex.is_vram && dev->hw_upload_tex16 &&
                        dev->hw_upload_tex16(dev, tex.vram_off + byte_off, lstride, lh, x, y, w, h, src16)) {
                        off += static_cast<size_t>(words) * 4u;
                        continue;
                    }
                    if (tex.is_vram) gpusrv::gpu_wait_idle(dev);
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
                resolve_surface(dev, arg(1), &tex, cctx.file) && tex.bpp == 32u &&
                lvl < tex.mip_levels) {
                const uint32_t lw = (tex.width >> lvl) ? (tex.width >> lvl) : 1u;
                const uint32_t lh = (tex.height >> lvl) ? (tex.height >> lvl) : 1u;
                const uint32_t lstride = (lvl == 0u) ? tex.stride : lw;
                const uint32_t byte_off = (lvl == 0u) ? 0u : tex.mip_rel[lvl - 1u];
                if (x <= lw && w <= lw - x && y <= lh && h <= lh - y) {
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
                        if (tex.is_vram) gpusrv::gpu_wait_idle(dev);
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
            if (resolve_surface(dev, arg(1), &zbuf, cctx.file) && zbuf.bpp == 32u) {
                if (!(g_hw3d_enabled && zbuf.is_vram && zbuf.vram_off < dev->vram_bytes && dev->hw_clear_z24s8 &&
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

// Retire transient references before yielding, including on a partial
// command stream. Only fully captured private attachments can survive.
int32_t exec_drm_cs(fb::FbDev* dev, DrmClientCtx& cctx, const uint8_t* cs, size_t cs_bytes, size_t& off, bool resume, bool shared,
                    uint32_t cs_shm_id = 0u, uint64_t cs_shm_base_off = 0u) {
    const int32_t result = run_drm_cs(dev, cctx, cs, cs_bytes, off, resume, shared, cs_shm_id, cs_shm_base_off);
    if (dev && dev->pipe_raster_flush && !dev->pipe_raster_flush(dev, result == 0)) return abi::kErrInval;
    return result;
}

} // namespace

static void gpu_release(fb::FbDev* dev, uint64_t off, uint64_t bytes, bool sys, uint32_t shared) {
    if (shared) return g_shared.release(*g_ring, dev, shared);
    if (!sys && off >= dev->high_start && off < dev->high_end)
        return g_high[off >= kFourGiB].release(off, bytes);
    if (!sys && dev->hw_scanout_frame && off >= dev->fb_bytes + dev->scanout_count * dev->scanout_span) {
        const auto slot = (off - dev->fb_bytes) / dev->scanout_span - dev->scanout_count;
        if (slot < 2) dev->hw_scanout_frame(dev, slot, false);
        return;
    }
    if (!sys) return g_vram_heap.release(off, bytes);
    if (dev->hw_sys_give) dev->hw_sys_give(dev, off);
}

// Returns retired ranges, in the order of their tokens, to the heap: those whose token passed, all of them when `all`
// (waiting for the GPU). While the driver has no ring none: the GPU may still use them until it has a new one.
static void vram_reap(fb::FbDev* dev, bool all) {
    if (all && g_retiring.size()) gpusrv::gpu_wait_idle(dev);
    size_t n = 0;
    for (; n < g_retiring.size(); ++n) {
        const Retiring r = g_retiring[n];
        if (!gpusrv::token_passed(dev, r.token, all)) break;
        if (dev->hw_vram_free) dev->hw_vram_free(dev, r.vram_off, r.alloc_sz);
        gpu_release(dev, r.alloc, r.alloc_sz, r.sys, r.shared);
    }
    g_shared.reap(*g_ring, dev);
    if (!n) return;
    for (size_t i = n; i < g_retiring.size(); ++i) g_retiring[i - n] = g_retiring[i];
    while (n--) g_retiring.pop();
}

// Notices that the driver gave its ring up or has a new one. Files open at a loss stay refused (epoch); with the new
// ring the GPU runs nothing from before, so what was held goes.
static void lost_watch(fb::FbDev* dev) {
    if (!dev || dev->hw_lost == g_lost) return;
    g_lost = dev->hw_lost;
    if (g_lost) return void(++g_epoch);
    g_work.revive(), g_shared.revive(), g_pace.reset();
    for (DrmClientCtx* c : g_drm_clients) c->pace = {};
    vram_reap(dev, true), gpusrv::pipe_reap(dev, true);
}

static uint64_t g_vram_heap_base = 0;
static bool vram_mode_fits(fb::FbDev* dev, uint32_t w, uint32_t h, uint32_t bpp) {
    if (!g_vram_heap_end || !w || !h) return true;
    const uint64_t pitch = ((uint64_t{w} + 63u) & ~uint64_t{63}) * (bpp / 8u);
    const uint64_t need = (pitch * h + 4095u) & ~uint64_t{4095};
    if (need <= g_vram_heap_base) return true;
    if (g_retiring.size()) vram_reap(dev, true);
    for (const GemBo& bo : g_gem_bos) {
        if (bo.used && bo.in_vram && !bo.sys && bo.vram_off < need) return false;
    }
    for (const auto& r : g_retiring) {
        if (!r.sys && r.vram_off < need) return false;
    }
    return true;
}

static void vram_mode_commit(fb::FbDev* dev) {
    if (!g_vram_heap_end) return;
    const uint64_t need = (dev->fb_bytes + 4095u) & ~uint64_t{4095};
    if (need > g_vram_heap_base) {
        g_vram_heap.reserve_below(need);
        g_vram_heap_base = need;
    }
}

// Also the driver's own allocations: no reaping here, hw_vram_free must not run inside the driver
static bool vram_take(fb::FbDev* dev, uint64_t bytes, uint64_t align, uint64_t& off) {
    if (!dev->pixels) return false;
    const uint64_t base = (dev->fb_bytes + 4095u) & ~uint64_t{4095};
    // The heap must never hand an unmapped optional slot to a general BO.
    const uint64_t total = dev->hw_scanout_frame ? base + dev->scanout_count * dev->scanout_span : vram_total(dev);
    if (!g_vram_heap_end) {
        g_vram_heap_base = base;
        g_vram_heap_end = base;
        if (total > base && !g_vram_heap.init(base, total - base)) return false;
        g_vram_heap_end = total > base ? total : base;
    } else if (const uint64_t more = total > g_vram_heap_end ? (total - g_vram_heap_end) & ~uint64_t{255} : 0) {
        g_vram_heap.release(g_vram_heap_end, more);
        g_vram_heap_end += more;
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

// Committed mappings: a BO the free memory cannot back fails here (GL_OUT_OF_MEMORY) instead of a demand fault
// killing gpu-srv later. Large BOs have their own, so their memory goes back; small ones share pools.
bool slab_alloc(abi::IoRing& ring, uint64_t bytes, uint64_t& va) {
    const bool own = bytes >= kPoolMinBytes;
    va = own ? 0 : g_slab_heap.alloc(bytes);
    if (va) return true;
    const uint64_t step = own ? bytes : kPoolMinBytes;
    if (step > ~uint32_t{0}) return false;
    void* p = usr::map_pages(ring, static_cast<size_t>(step));
    if (!p) return false;
    va = reinterpret_cast<uintptr_t>(p);
    if (own) return true;
    g_slab_heap.release(va, step);
    va = g_slab_heap.alloc(bytes);
    return va != 0;
}

void slab_free(abi::IoRing& ring, uint64_t va, uint64_t bytes) {
    if (bytes < kPoolMinBytes) return g_slab_heap.release(va, bytes);
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, va, static_cast<uint32_t>(bytes), 0, 202));
}

// Typed pipe texture: validates dimensions and computes the size in the driver's layout.
bool texture_desc(const fb::FbDev* dev, const abi::DrmReq& req, const gpusrv::PipeClient* pc, gpu::pipe::Texture& t, uint64_t& bytes) {
    using abi::PipeTexTarget;
    t = {};
    t.fmt = static_cast<abi::PipeFmt>(req.fmt);
    t.target = static_cast<PipeTexTarget>(req.target);
    t.width = req.width, t.height = req.height ? req.height : 1, t.depth = req.depth ? req.depth : 1;
    t.levels = req.levels ? req.levels : 1, t.samples = req.pitch ? req.pitch : 1, t.use = req.x;
    if (!gpu::pipe::fmt_is_texture(t.fmt) || (t.use & ~abi::kTexUseAll) || t.target > PipeTexTarget::kRect || !t.width ||
        t.width > 16384 || t.height > 16384 || t.depth > 2048)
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
    const bool tile = g_tile_tex || !dev->linear_tex || t.samples > 1;
    bytes = (dev->pipe_draw || fixed) && dev->pipe_tex_size && tile ? dev->pipe_tex_size(const_cast<fb::FbDev*>(dev), t) : 0;
    t.driver_layout = bytes != 0;
    if (t.driver_layout && t.samples > 1 && dev->pipe_ms_linearize) {
        // A tiled depth/stencil pair can be smaller than packed linear texels.
        const uint64_t linear = gpu::pipe::linear_offset(t, t.levels, 0);
        if (bytes < linear) bytes = linear;
    }
    if (!bytes && (fixed || (t.samples > 1 && dev->pipe_draw && !dev->pipe_ms_linear))) return false;
    if (!t.driver_layout) {
        t.row_align = dev->pipe_draw && !fixed ? dev->pipe_tex_row_align : 0;
        bytes = gpu::pipe::linear_offset(t, t.levels, 0);
    }
    // Single-level single-sample 2D depth in the driver's depth/stencil layout
    if (!t.driver_layout && tile && t.levels == 1 && t.depth == 1 && t.samples == 1 &&
        (t.target == PipeTexTarget::k2D || t.target == PipeTexTarget::kRect)) {
        const uint64_t zb = gpusrv::zs_layout_bytes(dev, t.fmt, t.width, t.height,
                                                    t.width * gpu::pipe::fmt_info(t.fmt).bytes);
        t.driver_zs = zb != 0;
        if (zb > bytes) bytes = zb;
        if (t.driver_zs) t.row_align = 0;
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

static uint64_t high_alloc(fb::FbDev* dev, uint64_t bytes) {
    const uint64_t start = dev->high_start, end = dev->high_end;
    if (!dev->high_write || !dev->high_read || !dev->pipe_draw || dev->hw_lost ||
        start < dev->vram_bytes || !start || end <= start || bytes > UINT32_MAX) return 0;
    if (!g_high_ready) {
        const uint64_t split = start > kFourGiB ? start : end < kFourGiB ? end : kFourGiB;
        if ((start < split && !g_high[0].init(start, split - start)) ||
            (split < end && !g_high[1].init(split, end - split))) return 0;
        g_high_ready = true;
    }
    auto take = [&] {
        const uint64_t upper = g_high[1].alloc(bytes);
        return upper ? upper : g_high[0].alloc(bytes);
    };
    vram_reap(dev, false);
    uint64_t off = take();
    if (!off && g_retiring.size()) vram_reap(dev, true), off = take();
    return off;
}

void gem_create(abi::IoRing& ring, fb::FbDev* dev, DrmClientCtx& cctx, const abi::DrmReq& request, abi::DrmResp& resp) {
    abi::DrmReq req = request;
    const bool is_2d = (req.flags & abi::kGemFlag2d) && !(req.flags & (abi::kGemFlagBuffer | abi::kGemFlagTexture));
    // A host GPU takes every VRAM surface of the display's size for its one back buffer.
    const bool host_2d = is_2d && dev->pipe_2d_host;
    if (is_2d) req.flags &= abi::kGemFlag2d | abi::kGemFlagShm | (host_2d ? 0u : abi::kGemFlagVram);
    const bool pipe_bo = (req.flags & (abi::kGemFlagBuffer | abi::kGemFlagTexture)) != 0u;
    const bool shared = (req.flags & abi::kGemFlagBuffer) && (req.flags & abi::kGemFlagShm) && !(req.flags & abi::kGemFlagTexture) &&
                        gpusrv::SharedBufs::offered(dev);
    if (pipe_bo && !shared) req.flags &= ~abi::kGemFlagShm;
    uint32_t w = req.width ? req.width : dev->width, h = req.height ? req.height : dev->height;
    uint32_t bpp = 32, pitch = 0;
    uint64_t bytes = 0;
    uint8_t tex_fmt = 0, mip_levels = 1;
    abi::Fmt2d fmt = abi::Fmt2d::kNative;
    uint32_t mip_rel[abi::kMaxTexLevels - 1]{};
    gpu::pipe::Texture tex;
    resp.status = abi::kErrInval;
    // Uses hint the layout of textures and of the colour and depth buffers clients draw to and flip
    const bool hinted = (req.flags & abi::kGemFlagTexture) ||
                        ((req.flags & (abi::kGemFlagVram | abi::kGemFlagDepth | abi::kGemFlagDepth24S8)) && !pipe_bo &&
                         !is_2d);
    if (hinted && (req.x & ~abi::kTexUseAll)) return;
    if (req.flags & abi::kGemFlagBuffer) {
        bytes = req.width, w = req.width, h = 1, bpp = 8, pitch = req.width;
        if (!bytes || bytes > kMaxBoBytes) return;
    } else if (req.flags & abi::kGemFlagTexture) {
        if (!texture_desc(dev, req, cctx.pipe, tex, bytes)) return;
        w = tex.width, h = tex.height;
        bpp = gpu::pipe::fmt_info(tex.fmt).bytes * 8u;
        pitch = gpu::pipe::fmt_info(tex.fmt).compressed ? 0u : gpu::pipe::linear_pitch(tex, 0);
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
    fb::ColorSurf color;
    size_t slot = g_gem_bos.size();
    size_t owned_bos = 0;
    for (size_t i = 0; i < g_gem_bos.size(); ++i) {
        if (!g_gem_bos[i].used) { if (slot == g_gem_bos.size()) slot = i; }
        else if (g_gem_bos[i].owner == cctx.file) ++owned_bos;
    }
    resp.status = abi::kErrNoMem;
    constexpr size_t kMaxClientBos = 4096u;
    if (owned_bos >= kMaxClientBos || (slot == g_gem_bos.size() && !g_gem_bos.push(GemBo{})) || !g_gem_index.reserve_one()) return;

    GemBo bo{};
    bo.used = true, bo.owner = cctx.file, bo.flags = req.flags & ~abi::kGemFlagScanout;
    bo.width = w, bo.height = h, bo.pitch = pitch, bo.bpp = bpp, bo.size = static_cast<uint32_t>(bytes);
    bo.tex_fmt = tex_fmt, bo.fmt = fmt, bo.mip_levels = mip_levels, bo.tex = tex, bo.use = hinted ? req.x : 0u;
    for (uint32_t k = 0; k + 1u < mip_levels; ++k) bo.mip_rel[k] = mip_rel[k];
    const uint64_t aligned = (bytes + 4095u) & ~uint64_t{4095};
    // Fixed-function cards sample their own VRAM, the server reads vertices and indices.
    const bool fixed = pipe_bo && gpusrv::pipe_is_fixed(cctx.pipe);
    const bool cpu_buf = (fixed || dev->pipe_buf_sys) && (req.flags & abi::kGemFlagBuffer);
    // A host-addressed raster driver can fetch linear buffers and render
    // into resident attachments. Keep sample-only textures close to the
    // interpreter when the driver implements only a subset of samplers.
    const bool raster_bo = dev->pipe_raster && ((req.flags & abi::kGemFlagBuffer) ||
        ((req.flags & abi::kGemFlagTexture) && tex.samples == 1 &&
         (req.x & (abi::kTexUseTarget | abi::kTexUseDepth | abi::kTexUseStorage))));
    const BoHome home = cpu_buf ? BoHome::kSystem : bo_home(req.flags, dev->pipe_draw || fixed || raster_bo, host_2d);
    const bool want_vram = home == BoHome::kVram;
    const bool high_texture = want_vram && (req.flags & abi::kGemFlagTexture) &&
        !(req.flags & (abi::kGemFlagBuffer | abi::kGemFlagScanout | abi::kGemFlag2d | abi::kGemFlagShm)) &&
        !(req.x & (abi::kTexUseDepth | abi::kTexUseScanout)) && tex.samples == 1 &&
        gpu::pipe::fmt_info(tex.fmt).kind != gpu::pipe::kDepth && !tex.driver_layout;
    if (shared) {
        gpusrv::SharedBuf s;
        vram_reap(dev, false);
        int32_t r = g_shared.create(ring, dev, cctx.client_pid, bytes, s);
        if (r == abi::kErrNoMem && g_retiring.size()) vram_reap(dev, true), r = g_shared.create(ring, dev, cctx.client_pid, bytes, s);
        if (r) return void(resp.status = r);
        bo.shared = true, bo.shm_id = s.shm_id, bo.alloc = bo.vram_off = s.off, bo.alloc_sz = s.bytes;
        bo.in_vram = bo.sys = s.off != 0;
        bo.pixels = reinterpret_cast<volatile uint32_t*>(s.cpu);
    } else if (const uint64_t addr = high_texture ? high_alloc(dev, aligned) : 0) {
        if (!dev->high_write(dev, addr, nullptr, static_cast<uint32_t>(aligned))) {
            gpu_release(dev, addr, aligned, false, 0);
            resp.status = abi::kErrIo;
            return;
        }
        bo.high = bo.in_vram = true;
        bo.alloc = bo.vram_off = addr;
        bo.alloc_sz = aligned;
    } else if (home != BoHome::kShm) {
        uint64_t off = 0, va = 0;
        bool front_taken = false;
        const bool depth = hinted && !pipe_bo && (req.flags & (abi::kGemFlagDepth | abi::kGemFlagDepth24S8));
        const bool plain_color = want_vram && hinted && fmt != abi::Fmt2d::kNative && mip_levels == 1;
        const bool gpu_only = (req.flags & abi::kGemFlagTexture) || (hinted && req.x & (abi::kTexUseTarget | abi::kTexUseDepth));
        const auto warn_full = [&](uint64_t n) {
            static bool warned = false;
            if (!warned) warned = true, warn_bo_alloc(ring, "VRAM full, BO in system memory:", n);
        };
        const auto place_color = [&] {
            bo.in_vram = true, bo.alloc = bo.vram_off = color.vram_off = off, bo.alloc_sz = (color.bytes + 4095u) & ~uint64_t{4095};
            bo.color = color, bo.pitch = color.pitch, bo.size = static_cast<uint32_t>(color.bytes);
        };
        const bool flippable = !pipe_bo && bo.bpp == 32u && bytes >= dev->fb_bytes; // may become the scanout
        // Reserved scanout memory consists of whole, tile-padded frames.
        // Keep the original console separate from the drawing buffers.
        const bool spare = dev->scanout_dma && flippable && plain_color && !depth &&
                           (bo.use & abi::kTexUseScanout) && pitch == dev->pitch && w == dev->width && h == dev->height &&
                           aligned <= dev->scanout_span && can_access_scanout(cctx.client_pid, cctx.client_uid);
        const uint64_t allocation = spare ? dev->scanout_span : aligned;
        auto take_extra = [&] {
            if (!spare || !dev->hw_scanout_frame) return false;
            for (unsigned i = 0; i < 2; ++i) {
                if (dev->scanout_extra[i]) continue;
                if (!dev->hw_scanout_frame(dev, i, true)) return false;
                off = dev->fb_bytes + (dev->scanout_count + i) * dev->scanout_span;
                return true;
            }
            return false;
        };
        for (const GemBo& o : g_gem_bos) front_taken |= o.used && o.in_vram && !o.alloc_sz;
        if (!dev->scanout_dma && (req.flags & abi::kGemFlagScanout) && !front_taken && bytes <= dev->fb_bytes && dev->pixels &&
            can_access_scanout(cctx.client_pid, cctx.client_uid)) {
            bo.in_vram = true, bo.vram_off = 0; // aliases the boot scanout, not heap-owned
            bo.flags |= abi::kGemFlagScanout, resp.caps |= abi::kDrmCapBoScanout;
        } else if (plain_color && color_layout(dev, fmt, w, h, req.x, color) &&
                   gpusrv::vram_alloc(dev, (color.bytes + 4095u) & ~uint64_t{4095}, off,
                                      color.shows && dev->scanout_align > color.align ? dev->scanout_align : color.align > 4096u ? color.align : 4096u)) {
            place_color();
            gpusrv::vram_zero(dev, off, bo.alloc_sz);
        } else if (want_vram && (!dev->scanout_dma || spare) &&
                   (gpusrv::vram_alloc(dev, allocation, off, flippable ? dev->scanout_align : 4096u) || take_extra())) {
            bo.in_vram = true, bo.alloc = off, bo.alloc_sz = allocation, bo.vram_off = off;
            if (is_2d) bo.flags |= abi::kGemFlagVram;
            // No data from the previous owner; drivers may also round reads up within the 4 KiB allocation.
            gpusrv::vram_zero(dev, off, allocation);
        } else if (plain_color && !(req.flags & abi::kGemFlagScanout) && color_sys_take(ring, dev, fmt, w, h, req.x, color, off)) {
            place_color(), bo.sys = true, warn_full(bo.alloc_sz);
        } else if (uint8_t* cpu = nullptr; want_vram && (pipe_bo || depth || (plain_color && !(req.flags & abi::kGemFlagScanout))) &&
                   sys_take(ring, dev, aligned, off, cpu)) {
            warn_full(aligned);
            bo.in_vram = bo.sys = true, bo.alloc = bo.vram_off = off, bo.alloc_sz = aligned;
            bo.pixels = reinterpret_cast<volatile uint32_t*>(cpu);
        } else if (!(req.flags & abi::kGemFlagScanout) && !((req.flags & abi::kGemFlagTexture) && fixed) && !(gpu_only && dev->pipe_tex_vram) &&
                   !(high_texture && dev->high_write) &&
                   slab_alloc(ring, aligned, va)) {
            if (want_vram && (!dev->scanout_dma || spare)) warn_full(aligned);
            bo.flags &= ~abi::kGemFlagVram;
            bo.alloc = va, bo.alloc_sz = aligned;
            bo.pixels = reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(va));
            if (aligned < kPoolMinBytes) // new mappings are zero
                for (uint64_t i = 0; i < aligned / 4; ++i) bo.pixels[i] = 0;
        } else {
            static bool warned = false;
            if (!warned) warned = true, warn_bo_alloc(ring, "BO allocation failed:", aligned);
            return;
        }
        if (bo.in_vram && !bo.sys && !bo.color.tiling) {
            bo.pixels = dev->pixels + bo.vram_off / 4u;
        }
    } else {
        // SHM-backed zero-copy CPU-mappable BO (one page)
        if (bytes > 4096u) return;
        const int32_t sid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, cctx.client_pid, 0, 4096, 0, 201));
        char* va = (sid > 0) ? map_client_shm(ring, static_cast<uint32_t>(sid), cctx.client_pid) : nullptr;
        if (!va) {
            if (sid > 0) (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmUnmap, static_cast<uint32_t>(sid), 0, 0, 0, 201));
            return;
        }
        for (size_t i = 0; i < 4096u; ++i) va[i] = 0;
        bo.flags |= abi::kGemFlagShm;
        bo.shm_id = static_cast<uint32_t>(sid);
        allow_client_shm(cctx, bo.shm_id);
        bo.pixels = reinterpret_cast<volatile uint32_t*>(va);
    }
    bo.handle = g_next_gem_handle++;
    (void)g_gem_index.put(bo.handle, slot); // room reserved above
    g_gem_bos[slot] = bo;
    bo_account(bo, true);
    resp.status = 0;
    resp.handle = bo.handle, resp.width = bo.width, resp.height = bo.height, resp.pitch = bo.pitch, resp.bpp = bo.bpp;
    resp.size = bo.size, resp.shm_id = bo.shm_id, resp.vram_off = bo.in_vram && !bo.sys && !bo.high ? static_cast<uint32_t>(bo.vram_off) : 0u;
}

int32_t gem_close(abi::IoRing& ring, fb::FbDev* dev, gpusrv::FileId file, uint32_t handle) {
    if (GemBo* b = gem_find(handle)) {
        GemBo& bo = *b;
        if (!bo_accessible(bo, file)) return abi::kErrPerm;
        if (bo.owner_alive && bo.owner == file) {
            bo.owner_alive = false;
        } else {
            for (uint8_t i = 0; i < bo.importer_count; ++i) {
                if (bo.importers[i] == file) {
                    bo.importers[i] = bo.importers[--bo.importer_count];
                    bo.importers[bo.importer_count] = {};
                    break;
                }
            }
        }
        // Keep VRAM/SHM alive while any importer or owner still holds a reference.
        if (bo.owner_alive || bo.importer_count != 0u) return 0;
        if (g_active_crtc_handle == handle) {
            g_active_crtc_handle = abi::kDrmHandleScanout;
            if (DrmClientCtx* c = find_drm_file(file)) c->shown = abi::kDrmHandleScanout;
            if (bo.in_vram) (void)set_scanout(dev, 0u, false);
        }
        // The GPU may still read or write the range; it is reused only once idle.
        const uint64_t vbytes = bo.alloc_sz ? bo.alloc_sz : bo.size;
        bool deferred = false;
        if (bo.in_vram && bo.alloc_sz && (dev->hw_lost || (dev->hw_fence && dev->hw_fence_passed)))
            if (const uint64_t token = dev->hw_lost ? gpusrv::kHeldToken : dev->hw_fence(dev))
                deferred = g_retiring.push({bo.alloc, bo.alloc_sz, token, bo.vram_off, bo.sys, bo.shared ? bo.shm_id : 0u});
        const bool kept = !deferred && bo.in_vram && dev->hw_lost; // no memory to hold it: stays taken
        if (kept) {
        } else if (!deferred && bo.in_vram && dev->hw_vram_retire) {
            dev->hw_vram_retire(dev, bo.vram_off, vbytes);
        } else if (!deferred && bo.in_vram) {
            gpusrv::gpu_wait_idle(dev);
            if (dev->hw_vram_free) dev->hw_vram_free(dev, bo.vram_off, vbytes);
        }
        if (!bo.high && dev->pipe_discard_host) dev->pipe_discard_host(dev, reinterpret_cast<uintptr_t>(bo.pixels), bo.size);
        if (bo.is_kmap && bo.pixels)
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, reinterpret_cast<uintptr_t>(bo.pixels),
                                               (bo.size + 4095u) & ~4095u, 0, 203));
        if (bo.alloc_sz && !deferred && !kept) {
            if (bo.in_vram || bo.shared) gpu_release(dev, bo.alloc, bo.alloc_sz, bo.sys, bo.shared ? bo.shm_id : 0u);
            else slab_free(ring, bo.alloc, bo.alloc_sz);
        }
        const uint32_t single_shm = (!bo.shared && bo.shm_id != 0u) ? bo.shm_id : 0u;
        const gpusrv::FileId owner_file = bo.owner;
        bo_account(bo, false);
        g_gem_index.erase(handle);
        bo = GemBo{};
        if (single_shm != 0u) {
            unmap_client_shm_id(ring, single_shm);
            if (DrmClientCtx* c = find_drm_file(owner_file)) {
                const size_t idx = shm_lower(c->allowed_shms, single_shm);
                if (idx < c->allowed_shms.size() && c->allowed_shms[idx] == single_shm) {
                    for (size_t k = idx + 1; k < c->allowed_shms.size(); ++k) c->allowed_shms[k - 1] = c->allowed_shms[k];
                    c->allowed_shms.pop();
                }
            }
        }
        gpusrv::pipe_bo_invalidated();
        return 0;
    }
    return abi::kErrNoEnt;
}

// The client that showed a surface last has gone: back to what the one before it showed.
void show_previous(fb::FbDev* dev) {
    const DrmClientCtx* last = nullptr;
    for (const DrmClientCtx* c : g_drm_clients)
        if (c->shown_turn != 0u && (!last || c->shown_turn > last->shown_turn)) last = c;
    SurfaceView s{};
    if (!last || !resolve_surface(dev, last->shown, &s, last->file, nullptr, true)) return;
    g_shown_turn = last->shown_turn;
    if (s.color.tiling ? show(dev, s, false) : s.is_vram && set_scanout(dev, s.vram_off, false)) g_active_crtc_handle = last->shown;
}

bool process_lives(abi::IoRing& ring, uint32_t pid) {
    char path[32] = "/proc/";
    size_t n = usr::append_uint(path, 6, pid);
    for (const char* c = "/status"; *c; ++c) path[n++] = *c;
    const int32_t fd = usr::p9_open(ring, path, 0);
    if (fd >= 0) usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 109));
    return fd >= 0;
}

void reply(abi::IoRing& ring, uint32_t req_id, int32_t code) {
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcReply, req_id, 0, 0, static_cast<uint32_t>(code), 105));
}

// The last descriptor of a file went, maybe in another process than the opener
void close_drm_file(abi::IoRing& ring, fb::FbDev* dev, gpusrv::FileId file) {
    size_t at = 0;
    while (at < g_drm_clients.size() && !(g_drm_clients[at]->file == file)) ++at;
    if (at == g_drm_clients.size()) return;
    DrmClientCtx* c = g_drm_clients[at];
    for (size_t i = 0; i < g_gem_bos.size(); ++i)
        if (g_gem_bos[i].used && bo_accessible(g_gem_bos[i], file)) gem_close(ring, dev, file, g_gem_bos[i].handle);
    if (c->pipe) gpusrv::pipe_client_destroy(dev, c->pipe);
    if (g_last_3d_file == file) {
        if (dev && dev->hw_bind_shader) dev->hw_bind_shader(dev, 0u, 0u), dev->hw_bind_shader(dev, 1u, 0u);
        g_last_3d_file = {};
    }
    const bool shows = c->shown_turn != 0u && c->shown_turn == g_shown_turn;
    g_work.forget(c->losses), g_pace.forget(c->pace);
    if (c->cs_busy) reply(ring, c->cs_req, abi::kErrInval); // its process may live on
    for (const abi::IpcMsg& m : c->waiting) reply(ring, m.req_id, abi::kErrInval);
    const uint32_t pid = c->client_pid;
    if (c->losses.guilty) // the process keeps them for its other and later files
        g_offenders.keep(pid, g_offenders.guilty(pid) + c->losses.guilty, [&](uint32_t p) { return process_lives(ring, p); });
    g_drm_clients[at] = g_drm_clients.back(), g_drm_clients.pop();
    if (shows) show_previous(dev);
    // what a process has as a DRM client goes with its last file
    if (!has_drm_file(pid)) {
        if (g_drm_master_pid == pid) g_drm_master_pid = 0u;
        release_client_shms(ring, pid);
    }
    for (uint32_t u : c->users)
        if (!has_drm_file(u)) release_client_shms(ring, u);
    usr::destroy(c);
}

void handle_drm_req(abi::IoRing& ring, fb::FbDev* dev, DrmClientCtx& cctx, const char* buf, size_t len, int32_t pass_fd = -1) {
    abi::DrmResp resp{};
    resp.status = abi::kErrInval;
    cctx.reply_pass_fd = -1;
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
                (dev->scanout_dma && dev->pipe_raster_present ? abi::kDrmCapPrivateWindow : 0u) |
                (mailbox_supported(dev) ? abi::kDrmCapMailbox : 0u) |
                ((dev->hw_flip_fenced || dev->hw_queue_scanout) ? abi::kDrmCapBufferedFlip : 0u) |
                (dev->hw_3d_accel ? abi::kDrmCap3dAccel : 0u) |
                (dev->hw_dual_tex ? abi::kDrmCapDualTex : 0u) |
                (dev->hw_warp1    ? abi::kDrmCapWarp1   : 0u) |
                (dev->hw_tex16    ? abi::kDrmCapTex16   : 0u) |
                (dev->hw_stencil  ? abi::kDrmCapStencil : 0u) |
                (dev->hw_depth24  ? abi::kDrmCapDepth24 : 0u) |
                (dev->hw_tex_any  ? abi::kDrmCapTexAny  : 0u) |
                ((dev->pipe_draw || gpusrv::g_sw_backend.draw) ? abi::kDrmCapPipe : 0u) |
                ((dev->pipe_draw || dev->pipe_raster) ? abi::kDrmCapPipeHw : 0u) | abi::kDrmCapComposite |
                (dev->pipe_draw && dev->pipe_2d_pitch ? abi::kDrmCapCompositeHw : 0u) |
                (gpusrv::SharedBufs::offered(dev) ? abi::kDrmCapShmBuffer : 0u) |
                (has_color_layout(dev) && g_tile_scanout ? abi::kDrmCapTileScanout : 0u);
    const char* dname = dev->name ? dev->name : "none";
    for (size_t i = 0; i < sizeof(resp.driver) - 1 && dname[i] != '\0'; ++i) resp.driver[i] = dname[i];

    const WorkScope scope(dev, cctx.losses);
    const auto op = static_cast<abi::DrmOp>(req.op);
    if (op != abi::DrmOp::kCsSubmit) finish_flip(dev);
    if (op == abi::DrmOp::kCsSubmit && cctx.flip_error) {
        resp.status = cctx.flip_error;
        cctx.flip_error = 0;
        cctx.last_resp = resp;
        return;
    }
    if (op == abi::DrmOp::kGetResources) {
        resp.status = 0;
        resp.handle = g_active_crtc_handle;
        resp.size = static_cast<uint32_t>(vram_total(dev));
        resp.vram_off = static_cast<uint32_t>(gpusrv::SharedBufs::client_limit(dev) >> 20);
        resp.fence_seq = g_drm_fence_seq;
    } else if (op == abi::DrmOp::kGemCreate) {
        gem_create(ring, dev, cctx, req, resp);
    } else if (op == abi::DrmOp::kGemClose) {
        resp.status = gem_close(ring, dev, cctx.file, req.handle);
    } else if (op == abi::DrmOp::kGemExport) {
        GemBo* bo = gem_find(req.handle);
        if (!bo || !bo->owner_alive || !(bo->owner == cctx.file)) {
            resp.status = bo ? abi::kErrPerm : abi::kErrNoEnt;
        } else {
            const int32_t cfd = usr::cap_mint(ring, static_cast<uint64_t>(bo->handle), 1u);
            if (cfd < 0) {
                resp.status = cfd;
            } else {
                cctx.reply_pass_fd = cfd;
                resp.status = 0;
                resp.handle = bo->handle;
            }
        }
    } else if (op == abi::DrmOp::kGemImport) {
        if (pass_fd < 0) {
            resp.status = abi::kErrBadFd;
        } else {
            uint64_t tag = 0;
            const int32_t rc = usr::cap_inspect(ring, static_cast<uint32_t>(pass_fd), &tag);
            (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(pass_fd), 0, 0, 0, 109));
            if (rc < 0) {
                resp.status = rc;
            } else if (GemBo* bo = gem_find(static_cast<uint32_t>(tag))) {
                bool have = (bo->owner_alive && bo->owner == cctx.file);
                for (uint8_t i = 0; i < bo->importer_count; ++i)
                    if (bo->importers[i] == cctx.file) { have = true; break; }
                if (!have && bo->importer_count >= 4u) {
                    resp.status = abi::kErrNoMem;
                } else {
                    if (!have) bo->importers[bo->importer_count++] = cctx.file;
                    resp.status = 0;
                    resp.handle = bo->handle;
                    resp.width = bo->width;
                    resp.height = bo->height;
                    resp.pitch = bo->pitch;
                    resp.bpp = bo->bpp;
                    resp.size = bo->size;
                    resp.shm_id = bo->shm_id;
                    resp.vram_off = bo->high ? 0u : static_cast<uint32_t>(bo->vram_off);
                }
            } else {
                resp.status = abi::kErrNoEnt;
            }
        }
    } else if (op == abi::DrmOp::kModeSetCrtc) {
        if (!can_access_scanout(cctx.client_pid, cctx.client_uid)) {
            resp.status = abi::kErrPerm;
            cctx.last_resp = resp;
            return;
        }
        if (req.width != 0 && req.height != 0 &&
            (req.width != dev->width || req.height != dev->height) && dev->hw_set_mode) {
            const uint32_t mbpp = req.bpp ? req.bpp : 32u;
            if (!vram_mode_fits(dev, req.width, req.height, mbpp) || !dev->hw_set_mode(dev, req.width, req.height, mbpp)) {
                resp.status = abi::kErrInval;
                cctx.last_resp = resp;
                return;
            }
            vram_mode_commit(dev);
            resp.width = dev->width;
            resp.height = dev->height;
            resp.pitch = dev->pitch;
            resp.bpp = dev->bpp;
        }
        SurfaceView s{};
        bool perm_denied = false;
        if (resolve_surface(dev, req.handle, &s, cctx.file, &perm_denied, true)) {
            resp.status = 0;
            if (s.color.tiling) {
                resp.status = present(dev, cctx, req.handle, s, true, false, 0, 0, 0, 0, s.width, s.height);
            } else {
                note_shown(cctx, req.handle);
                if (s.is_vram) (void)set_scanout(dev, s.vram_off, false);
            }
            ++g_drm_fence_seq;
            resp.handle = g_active_crtc_handle;
            resp.fence_seq = g_drm_fence_seq;
        } else {
            resp.status = perm_denied ? abi::kErrPerm : abi::kErrNoEnt;
        }
    } else if (op == abi::DrmOp::kPageFlip) {
        SurfaceView dst{}, src{};
        bool perm_denied = false;
        if (resolve_surface(dev, abi::kDrmHandleScanout, &dst, cctx.file, &perm_denied) &&
            resolve_surface(dev, req.handle, &src, cctx.file, &perm_denied, true, true)) {
            resp.status = present(dev, cctx, req.handle, src, true, (req.flags & abi::kPageFlipFlagVsync) != 0u, req.x, req.y, 0, 0,
                                  req.width ? req.width : src.width, req.height ? req.height : src.height);
            ++g_drm_fence_seq;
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
        const uint64_t cs_shm_base_off = (req.cs_shm_id && cs_ptr)
            ? static_cast<uint64_t>(reinterpret_cast<uintptr_t>(cs_ptr) - reinterpret_cast<uintptr_t>(g_shm.find(req.cs_shm_id)))
            : 0u;
        size_t off = 0;
        cctx.dropped = 0;
        resp.status = exec_drm_cs(dev, cctx, cs_ptr, cs_len, off, false, req.cs_shm_id != 0, req.cs_shm_id, cs_shm_base_off);
        resp.handle = cctx.dropped;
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
        } else if (out && (resp.status = gpusrv::pipe_query_result(dev, *cctx.pipe, req.handle, req.flags & abi::kPipeQueryWait,
                                                                   r, file_lost(dev, cctx))) == 0) {
            abi::wr_le32(out, r.size), abi::wr_le32(out + 4, r.available);
            abi::wr_le32(out + 8, static_cast<uint32_t>(r.value)), abi::wr_le32(out + 12, static_cast<uint32_t>(r.value >> 32));
            resp.size = sizeof(r);
        }
    } else if (op == abi::DrmOp::kResetStatus) {
        if (uint8_t* out = client_data(ring, cctx, req, sizeof(abi::DrmResetStatus), resp.status)) {
            const gpusrv::Losses& l = cctx.losses;
            const bool down = l.down || process_refused(cctx.client_pid) || file_lost(dev, cctx);
            const uint32_t w[] = {sizeof(abi::DrmResetStatus), l.guilty, l.innocent, l.unknown, down ? abi::kResetGpuDown : 0u, 0u};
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
        if (out && (!gpusrv::bo_view(dev, req.handle, cctx.file, v) || v.tiled() || req.x > v.size || req.width > v.size - req.x)) {
            resp.status = abi::kErrInval;
        } else if (out) {
            if (v.high) {
                gpusrv::gpu_wait_idle(dev);
                if (!dev->high_read(dev, v.vram + req.x, out, req.width)) resp.status = abi::kErrIo;
            } else buf_read(dev, v, req.x, req.width, out);
            if (!resp.status) resp.size = req.width;
        }
    } else if (op == abi::DrmOp::kReadPixels) {
        const uint32_t target_h = (req.handle != 0u) ? req.handle : g_active_crtc_handle;
        // Who may use the screen reads what it shows, also the surface of another client.
        gpusrv::FileId reader = cctx.file;
        if (req.handle == 0u && can_access_scanout(cctx.client_pid, cctx.client_uid))
            if (const GemBo* bo = gem_find(target_h)) reader = bo->owner;
        SurfaceView s{};
        bool perm_denied = false;
        uint64_t avail = 0;
        uint8_t* data = client_data(ring, cctx, req, 0, resp.status, &avail);
        if (data && !resolve_surface(dev, target_h, &s, reader, &perm_denied, true, false, true)) {
            resp.status = perm_denied ? abi::kErrPerm : abi::kErrInval;
        } else if (data) {
            uint32_t loff = 0, lw = s.width, lh = s.height, lp = s.stride;
            const bool raw = (req.flags & abi::kReadPixelsRaw) != 0u;
            gpusrv::BoView v;
            const bool viewed = gpusrv::bo_view(dev, target_h, reader, v);
            if (req.handle == 0u && v.fmt == abi::Fmt2d::kNative && v.bpp == 32u) v.fmt = abi::Fmt2d::kXrgb8888;
            const bool as_2d = viewed && v.fmt != abi::Fmt2d::kNative && (raw || (v.flags & abi::kGemFlag2d) != 0u);
            const bool placed = viewed && dev->pipe_tex_read && gpusrv::bo_driver_layout(dev, v, cctx.pipe);
            if ((placed || v.high) && v.tex.levels > 1u) s.mip_levels = static_cast<uint8_t>(v.tex.levels); // only the size of a level matters
            const bool compressed = viewed && gpu::pipe::fmt_info(v.tex.fmt).compressed;
            const bool fmt_ok = as_2d ? !req.levels && !(raw && s.bpp < 8u && (req.x & 7u))
                                      : !raw && !compressed && (s.bpp == 128u || s.bpp == 64u || s.bpp == 32u || s.bpp == 16u);
            const uint32_t words = !as_2d && s.bpp > 32u ? s.bpp / 32u : 1u; // of a texel in the client's buffer
            const bool drawn = viewed && req.handle != 0u && !(v.flags & abi::kGemFlag2d) && cctx.losses.cut; // 2D goes on with the CPU
            if ((placed || drawn) && file_lost(dev, cctx)) {
                resp.status = abi::kErrReset; // the driver's layout needs the GPU, and rows may lack lost draws
            } else if (!fmt_ok || req.width == 0 || req.height == 0 ||
                !tex_level(s, req.levels, loff, lw, lh, lp) || req.x >= lw || req.y >= lh) {
                resp.status = abi::kErrInval;
            } else {
                const uint32_t rw = (req.width <= lw - req.x) ? req.width : (lw - req.x);
                const uint32_t rh = (req.height <= lh - req.y) ? req.height : (lh - req.y);
                const uint64_t raw_row = as_2d ? gpu::fmt2d(v.fmt).row_bytes(rw) : 0u;
                const uint64_t need64 = raw ? ((raw_row + 3u) & ~uint64_t{3}) * rh : uint64_t{rw} * rh * words * 4u;
                const bool fits = need64 <= avail;
                auto* out = reinterpret_cast<uint32_t*>(data);
                if (v.tiled()) {
                    resp.status = !fits ? abi::kErrNoMem : color_read(dev, v, {req.x, req.y, rw, rh}, raw, out) ? 0 : abi::kErrIo;
                    if (!resp.status) resp.width = rw, resp.height = rh, resp.size = static_cast<uint32_t>(need64);
                    cctx.last_resp = resp;
                    return;
                }
                if (v.high) {
                    gpusrv::gpu_wait_idle(dev);
                    resp.status = fits ? 0 : abi::kErrNoMem;
                    const uint32_t bpp = s.bpp / 8u;
                    loff = static_cast<uint32_t>(gpu::pipe::linear_offset(v.tex, req.levels, 0));
                    lp = gpu::pipe::linear_pitch(v.tex, req.levels) / bpp;
                    for (uint32_t y = 0; !resp.status && y < rh; ++y) {
                        const uint64_t at = loff + (uint64_t{req.y + y} * lp + req.x) * bpp;
                        auto* row = out + y * rw * words;
                        if (at > v.size || rw * bpp > v.size - at ||
                            !dev->high_read(dev, v.vram + at, row, rw * bpp)) resp.status = abi::kErrIo;
                        else if (bpp == 2)
                            for (uint32_t x = rw; x--; ) row[x] = texel_to_argb(reinterpret_cast<uint16_t*>(row)[x], s.tex_fmt);
                        else
                            for (uint32_t x = 0; x < rw * words; ++x) row[x] = abi::le32_to_cpu(row[x]);
                    }
                    if (!resp.status) resp.width = rw, resp.height = rh, resp.size = static_cast<uint32_t>(need64);
                    cctx.last_resp = resp;
                    return;
                }
                if (placed) { // only the driver can read it
                    const bool read = fits && gpusrv::bo_read_zs(dev, v, {req.x, req.y, rw, rh}, out, req.levels);
                    resp.status = read ? 0 : fits ? abi::kErrNotImpl : abi::kErrNoMem;
                    if (read) resp.width = rw, resp.height = rh, resp.size = static_cast<uint32_t>(need64);
                    cctx.last_resp = resp;
                    return;
                }
                const bool copied = fits && !as_2d && s.is_vram && s.bpp >= 32u && dev->hw_read_rect && !dev->hw_lost &&
                                    dev->hw_read_rect(dev, s.vram_off, loff, lp * words * 4u, req.x * words, req.y,
                                                      rw * words, rh, out);
                // Only the read rectangle of level 0 needs to be current; other cases wait for all GPU work
                const bool region = !copied && s.is_vram && loff == 0 && dev->hw_sync_read && !dev->hw_lost &&
                                    dev->hw_sync_read(dev, s.vram_off, req.x, req.y, rw, rh);
                if (!copied && !region) gpusrv::gpu_wait_idle(dev);
                if (!fits) {
                    resp.status = abi::kErrNoMem;
                } else if (!as_2d && (uint64_t{loff} + (uint64_t{req.y + rh - 1u} * lp + req.x + rw) * (s.bpp / 8u) > s.size)) {
                    resp.status = abi::kErrInval;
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

// One more turn of a command stream that did not finish; its request is answered after the last one
void continue_drm_cs(abi::IoRing& ring, fb::FbDev* dev, DrmClientCtx& cctx) {
    const WorkScope scope(dev, cctx.losses);
    const int32_t r = exec_drm_cs(dev, cctx, cctx.cs_rest.data(), cctx.cs_rest.size(), cctx.cs_off, true, false);
    while (const char* n = gpusrv::pipe_take_notice()) cons_log(ring, n);
    if (r == gpusrv::kPipeMore) return;
    cctx.cs_busy = false, cctx.cs_rest.reset();
    cctx.last_resp.handle = cctx.dropped;
    cctx.last_resp.status = r, cctx.last_resp.size = cctx.losses.total();
    if (!r) cctx.last_resp.fence_seq = ++g_drm_fence_seq;
    reply(ring, cctx.cs_req, r ? r : static_cast<int32_t>(cctx.cs_len));
}

// Gives the next file with an unfinished command stream its turn, round-robin over processes, then over
// their files; false: there is none. held: one waits for the GPU to finish work of its client.
bool continue_any_cs(abi::IoRing& ring, fb::FbDev* dev, bool& held) {
    static uint64_t turns = 0;
    auto process_turn = [](uint32_t pid) {
        uint64_t t = 0;
        for (const DrmClientCtx* c : g_drm_clients)
            if (c->client_pid == pid && c->cs_turn > t) t = c->cs_turn;
        return t;
    };
    DrmClientCtx* next = nullptr;
    uint64_t next_pt = 0;
    for (const DrmClientCtx* c : g_drm_clients) held |= c->cs_held;
    if (held && gpusrv::Pace::works(dev)) g_pace.poll(dev, gpusrv::host_now_ns());
    held = false;
    for (DrmClientCtx* c : g_drm_clients) {
        if (!c->cs_busy) continue;
        if (c->cs_held && gpusrv::Pace::works(dev) && !g_pace.ready(c->pace)) {
            held = true;
            continue;
        }
        const uint64_t pt = process_turn(c->client_pid);
        if (!next || pt < next_pt || (pt == next_pt && c->cs_turn < next->cs_turn)) next = c, next_pt = pt;
    }
    if (!next) return false;
    next->cs_turn = ++turns;
    if (g_flip.client != next) finish_flip(dev);
    continue_drm_cs(ring, dev, *next);
    return true;
}

} // namespace

// The oldest request of a file that waited for its command stream and no longer has to
static bool take_waiting(abi::IpcMsg& msg) {
    for (DrmClientCtx* c : g_drm_clients) {
        if (c->cs_busy || c->waiting.empty()) continue;
        msg = c->waiting[0];
        for (size_t i = 1; i < c->waiting.size(); ++i) c->waiting[i - 1] = c->waiting[i];
        return c->waiting.pop(), true;
    }
    return false;
}

// Large software draws can exceed the IPC reply interval even while
// making progress. Keep the kernel's absolute work deadline in force.
void gpusrv::raster_progress() {
    static uint64_t last = 0;
    const uint64_t now = host_now_ns();
    if (now - last >= 1'000'000'000) {
        usr::still_working(*g_ring);
        last = now;
    }
}

uint64_t gpusrv::host_now_ns() {
    static int32_t fd = -1; // stays open: read for each command stream
    if (g_ring && fd < 0) fd = usr::p9_open(*g_ring, "/dev/time", abi::kOpenRead);
    return fd < 0 ? 0u : usr::clock_us_of(*g_ring, fd) * 1000u;
}

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);
    g_ring = &ring;
    const int32_t own_pid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kGetId, 0, 0, 0, 0, 108));
    usr::init_heap(&ring); // drivers allocate dynamic state during probe
    i2c::clock_init(ring);  // calibrated delays for DDC bit-banging

    fb::FbDev* dev = fb::probe_fb(ring);
    if (dev) dev->vram_take = vram_take, dev->vram_give = vram_give, dev->mode_missing = gpusrv::mode_missing;
    if (dev) g_tile_scanout = dev->tile_scanout;
    if (dev) dev->gpu_reset = [](fb::FbDev* d, const fb::GpuReset& r) { g_work.reset(d, r), g_shared.reset(r); };
    if (dev) {
        dev->sys_limit = usr::query_system_ram_bytes(ring) / 2; // the rest stays for programs
        if (dev->sys_reach && dev->sys_reach < dev->sys_limit) dev->sys_limit = dev->sys_reach;
    }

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
        abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(kDrmPath), sizeof(kDrmPath) - 1, abi::kServeOpenNotify, 102));
    if (ep_ctl < 0 || ep_data < 0 || ep_modes < 0 || ep_edid < 0 || ep_drm < 0)
        cons_log(ring, "cannot register every device path", nullptr, nullptr, 0, "");
    cons_log(ring, "serving /dev/fb0 /dev/dri/card0 drv=", nullptr, nullptr, 0, dev && dev->name ? dev->name : "none");

    constexpr uint32_t kRestMs = 50; // longer than a frame
    constexpr uint32_t kHeldMs = 1;  // until it looks again whether the GPU finished work of a held client
    if (dev && dev->hw_stop && !usr::take_stop_requests(ring)) cons_log(ring, "no orderly stop", nullptr, nullptr, 0, "");
    abi::IpcMsg msg{};
    for (bool awake = true;;) {
        if (g_flip.client && (dev->hw_lost || !flip_pending(dev))) advance_flip(dev, false);
        // unfinished command streams and new requests take turns
        bool held = false;
        const bool busy = continue_any_cs(ring, dev, held);
        // A quiet client must still get its last frame. A timeout falls
        // through to the driver's bounded fence wait, including hang recovery.
        held |= g_flip.client != nullptr;
        awake = (awake || busy) && dev && dev->hw_rest;
        abi::Sqe recv = usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny, reinterpret_cast<uintptr_t>(&msg), sizeof(msg), 0, 104);
        if (busy) recv.op_flags = abi::kIpcRecvNoWait;
        else if (held || awake) recv.op_flags = abi::kIpcRecvTimeout, recv.aux[1] = held ? kHeldMs : kRestMs;
        usr::stop_ends_wait(recv);
        const int32_t r = take_waiting(msg) ? 1 : usr::ipc_recv(ring, recv);
        // Display-latched flips (fence == 0) advance non-blockingly at the top
        // of the loop as vblanks arrive; don't stall IPC after the 1 ms poll.
        if (g_flip.client && (usr::stop_requested() || (r <= 0 && (g_flip.fence != 0 || r != abi::kErrAgain)) ||
            (r > 0 && (static_cast<int32_t>(msg.reserved & 0xFFFFu) != ep_drm ||
            msg.fid != g_flip.client->file.fid || msg.client_id != g_flip.client->client_pid ||
            (msg.op != static_cast<uint32_t>(abi::OpCode::kRead) && msg.op != static_cast<uint32_t>(abi::OpCode::kWrite))))))
            finish_flip(dev);
        if (usr::stop_requested()) {
            // A fullscreen client can still own the displayed buffer. The next
            // kernel inherits the boot framebuffer, so flip back while the
            // driver can still drain rendering and wait for the display.
            if (g_scanout && !set_scanout(dev, 0u, true))
                cons_log(ring, "failed to restore scanout", nullptr, nullptr, 0, "");
            dev->hw_stop(dev);
            cons_log(ring, "stopped", nullptr, nullptr, 0, "");
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kExit, 0, 0, 0, 0, 0));
        }
        if (!busy && !held && awake && r == abi::kErrAgain) { // wakes an idle CPU once after the last request
            awake = !dev->hw_rest(dev);
            vram_reap(dev, false), gpusrv::pipe_reap(dev, false);
        }
        lost_watch(dev);
        if (r <= 0) continue;
        awake = true;

        const int32_t ep = static_cast<int32_t>(msg.reserved & 0xFFFFu);
        int32_t reply_code = 0;
        if (DrmClientCtx* c = ep == ep_drm && msg.op != static_cast<uint32_t>(abi::OpCode::kClose) ? find_drm_file({msg.fid}) : nullptr; c && c->cs_busy) {
            constexpr size_t kMaxWaiting = 256u;
            if (c->waiting.size() >= kMaxWaiting || !c->waiting.push(msg)) reply(ring, msg.req_id, abi::kErrNoMem); // requests of one file keep their order
            continue;
        }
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

        if (msg.op == static_cast<uint32_t>(abi::OpCode::kOpen) && ep == ep_drm) {
            reply_code = open_drm_file(msg.client_id, msg.client_uid);
        } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kClose)) {
            if (ep == ep_drm) {
                close_drm_file(ring, dev, {msg.fid}); // also from a process other than the opener
            } else if (!has_drm_file(msg.client_id)) {
                if ((ep == ep_ctl || ep == ep_data) && g_drm_master_pid == msg.client_id) g_drm_master_pid = 0u;
                release_client_shms(ring, msg.client_id);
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
                    app_s(" bo_sys_kib="), app_u(sys >> 10), app_s(" shared_kib="), app_u(g_shared.bytes() >> 10);
                    app_s(" bo_vram_peak_kib="), app_u(g_bo_peak[0] >> 10), app_s(" bo_sys_peak_kib="), app_u(g_bo_peak[1] >> 10);
                    app_s(" pipe_hw="), app_u(gpusrv::g_pipe_hw_draws), app_s(" pipe_sw="), app_u(gpusrv::g_pipe_sw_draws);
                    app_s(" cs_hw="), app_u(gpusrv::g_pipe_hw_dispatches), app_s(" cs_sw="), app_u(gpusrv::g_pipe_sw_dispatches);
                    gpusrv::pipe_sw_stats(out);
                    app_s(" flips="), app_u(g_flips), app_s(" copies="), app_u(g_copies);
                    if (dev->pipe_raster_present) app_s(" raster_copies="), app_u(g_raster_copies);
                    if (dev->hw_flip_fenced || dev->hw_queue_scanout) {
                        app_s(" buffered="), app_u(g_buffered), app_s(" flip_waits="), app_u(g_flip_waits);
                        if (mailbox_supported(dev)) app_s(" dropped="), app_u(g_dropped);
                        if (dev->hw_scanout_frame)
                            app_s(" scanout_extra="), app_u(bool(dev->scanout_extra[0]) + bool(dev->scanout_extra[1]));
                        app_s(" cs_reads="), app_u(g_cs_reads);
                        app_s(" overlap="), app_u(g_overlap), app_s(" two_frames="), app_u(g_two_frames);
                    }
                    if (dev->linear_tex) app_s(" tile_tex="), app_u(g_tile_tex);
                    if (dev->color_layout) {
                        app_s(" tile_scanout="), app_u(g_tile_scanout), app_s(" tile_rt="), app_u(g_tile_rt);
                        uint64_t tiled = 0;
                        for (const GemBo& bo : g_gem_bos) tiled += bo.used && bo.color.tiling;
                        app_s(" tiled="), app_u(tiled);
                    }
                    app_s(" shown="), app_u(g_scanout), app_s(":"), app_u(g_scanout_pitch ? g_scanout_pitch : dev->pitch);
                    app_s(" draw_hw="), app_u(gpusrv::g_2d_hw), app_s(" draw_sw="), app_u(gpusrv::g_2d_sw);
                    if (dev->high_end > dev->high_start) {
                        app_s(" high_total_kib="), app_u((dev->high_end - dev->high_start) >> 10);
                        app_s(" bo_high_kib="), app_u(g_high_bytes >> 10);
                        app_s(" bo_above4g_kib="), app_u(g_above4g_bytes >> 10);
                    }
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
                DrmClientCtx* cctx = drm_file_of(msg, reply_code);
                if (cctx) {
                    allow_client_shm(*cctx, msg.shm_id);
                    if (cctx->last_resp.op == static_cast<uint32_t>(abi::DrmOp::kCsSubmit)) ++g_cs_reads;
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
                    gpusrv::gpu_wait_idle(dev); // reads at any offset see queued 2D work
                    const volatile uint8_t* base = reinterpret_cast<const volatile uint8_t*>(dev->pixels);
                    size_t surf_bytes = dev->fb_bytes;
                    uint32_t active_vram = 0u;
                    const GemBo* tiled = nullptr;
                    bool in_vram = true;
                    if (g_active_crtc_handle != abi::kDrmHandleScanout) {
                        for (size_t i = 0; i < g_gem_bos.size(); ++i) {
                            if (g_gem_bos[i].used && g_gem_bos[i].handle == g_active_crtc_handle && g_gem_bos[i].color.tiling) tiled = &g_gem_bos[i];
                            if (g_gem_bos[i].used && g_gem_bos[i].handle == g_active_crtc_handle &&
                                g_gem_bos[i].pixels) {
                                base = reinterpret_cast<const volatile uint8_t*>(g_gem_bos[i].pixels);
                                active_vram = g_gem_bos[i].vram_off;
                                in_vram = g_gem_bos[i].in_vram;
                                if (g_gem_bos[i].size < surf_bytes) surf_bytes = g_gem_bos[i].size;
                                break;
                            }
                        }
                    }
                    if (off < surf_bytes) {
                        size_t n = msg.len;
                        if (n > surf_bytes - off) n = surf_bytes - off;
                        if (!tiled && dev->hw_sync_front && dev->pitch > 0u && n > 0u) {
                            const uint32_t y0 = static_cast<uint32_t>(off / dev->pitch);
                            const uint32_t y1 = static_cast<uint32_t>((off + n - 1u) / dev->pitch) + 1u;
                            if (y0 < dev->height) {
                                const uint32_t rh = (y1 <= dev->height) ? (y1 - y0) : (dev->height - y0);
                                dev->hw_sync_front(dev, active_vram, 0u, y0, dev->width, rh);
                            }
                        }
                        gpusrv::BoView rows;
                        rows.cpu = const_cast<uint8_t*>(base), rows.vram = active_vram, rows.size = surf_bytes, rows.in_vram = in_vram;
                        if (!tiled) buf_read(dev, rows, static_cast<uint32_t>(off), static_cast<uint32_t>(n), reinterpret_cast<uint8_t*>(buf));
                        const bool ok = !tiled || !n || color_rows(dev, *tiled, off, n, buf);
                        reply_code = ok ? static_cast<int32_t>(n) : abi::kErrIo;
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
                    gpusrv::gpu_wait_idle(dev);
                    g_hw3d_enabled = (v != 0u);
                    reply_code = static_cast<int32_t>(msg.len);
                } else if (starts_with(buf, msg.len, "set ")) {
                    size_t end = 4;
                    while (end < msg.len && buf[end] > ' ') ++end;
                    size_t pos = end;
                    const uint32_t v = parse_dec(buf, msg.len, &pos);
                    const auto key = [&](const char* k) { return starts_with(buf + 4, end - 4, k) && end - 4 == usr::cstr_len(k); };
                    bool* const tile = dev->linear_tex && key("tile_tex") ? &g_tile_tex : !dev->color_layout ? nullptr : key("tile_scanout") ? &g_tile_scanout : key("tile_rt") ? &g_tile_rt : nullptr;
                    if (tile) *tile = v != 0u;
                    const bool ok = tile || (dev->hw_set && dev->hw_set(dev, buf + 4, end - 4, v));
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
                    if (dev->hw_set_mode && vram_mode_fits(dev, mw, mh, 32u) && dev->hw_set_mode(dev, mw, mh, 32u)) {
                        vram_mode_commit(dev);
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
                        static constexpr const char* kPaths[2] = {
                            "/ext2/etc/cursor.cur", "/boot/cursor.cur",
                        };
                        for (size_t i = 0; i < 2; ++i) {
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
                const int32_t pass_fd = ((msg.reserved & abi::kIpcFlagPassFd) != 0 && msg.file_offset != 0xFFFFFFFFull)
                                            ? static_cast<int32_t>(msg.file_offset)
                                            : -1;
                DrmClientCtx* cctx = drm_file_of(msg, reply_code);
                if (cctx) {
                    allow_client_shm(*cctx, msg.shm_id);
                    handle_drm_req(ring, dev, *cctx, buf, msg.len, pass_fd);
                    if (cctx->cs_busy) {
                        cctx->cs_req = msg.req_id, cctx->cs_len = msg.len;
                        continue;
                    }
                    reply_code = (cctx->last_resp.status == 0) ? static_cast<int32_t>(msg.len) : cctx->last_resp.status;
                    if (cctx->reply_pass_fd >= 0) {
                        const int32_t cfd = cctx->reply_pass_fd;
                        cctx->reply_pass_fd = -1;
                        abi::Sqe rs = usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id, 0, 0,
                                                    static_cast<uint32_t>(reply_code), 105);
                        rs.aux[0] = abi::kReplyPassFd;
                        rs.aux[1] = static_cast<uint64_t>(cfd);
                        (void)usr::ring_call(ring, rs);
                        (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(cfd), 0, 0, 0, 109));
                        continue;
                    }
                } else if (pass_fd >= 0) {
                    (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(pass_fd), 0, 0, 0, 109));
                }
            } else if (ep == ep_data && buf && dev && dev->pixels) {
                if (!can_access_scanout(msg.client_id, msg.client_uid)) {
                    reply_code = abi::kErrPerm;
                } else {
                    const size_t off = static_cast<size_t>(msg.file_offset);
                    if (off < dev->fb_bytes) {
                        size_t n = msg.len;
                        if (n > dev->fb_bytes - off) n = dev->fb_bytes - off;
                        gpusrv::gpu_wait_idle(dev); // CPU writes must not race queued 2D work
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
