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
#include "core/vec.h"
#include "drivers/common/mode.h"
#include "drivers/fb_drv.h"
#include "gpu-srv/bo_index.h"
#include "gpu-srv/color_view.h"
#include "gpu-srv/pace.h"
#include "gpu-srv/shared_buf.h"
#include "gpu-srv/vram_zero.h"


#pragma once

namespace gpusrv_int {


// --- DRM / GEM / KMS / 2D-3D Command Stream Engine ---

struct GemBo {
    bool      used     = false;
    uint32_t  handle   = 0;
    uint64_t  read_version = 0; // private geometry and sampled texture contents
    bool      texture_alias = false; // a resolved binding may still write this texture
    gpusrv::FileId owner; // the open that made it
    bool      owner_alive = true;
    uint16_t  owner_refs = 1;
    uint8_t   importer_count = 0;
    gpusrv::FileId importers[4]{}; // other opens granted access via kGemImport
    uint16_t  importer_refs[4]{};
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
    bool      keyed = false; // placed kTexLayout texture: vram_off is the driver's key, only its texture hooks reach it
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

constexpr bool bo_local_vram(const GemBo& bo) {
    return bo.in_vram && !bo.sys && !bo.high && !bo.keyed;
}

inline void bo_residency(const GemBo& bo, abi::DrmResp& resp) {
    const bool local = bo_local_vram(bo);
    resp.vram_off = local ? static_cast<uint32_t>(bo.vram_off) : 0u;
    if (local) resp.caps |= abi::kDrmCapVramBo;
    else resp.caps &= ~abi::kDrmCapVramBo;
}

constexpr uint64_t kPoolMinBytes = 256u * 1024u; // pools of system memory for smaller BOs without VRAM
constexpr uint64_t kMaxBoBytes = 0xfffff000u; // sizes and offsets of the ABI are 32-bit, the heaps refuse what does not fit
// Freed VRAM BO ranges the GPU may still access: back to g_vram_heap once their fence token passed
struct Retiring {
    uint64_t alloc, alloc_sz, token, vram_off;
    bool sys;
    uint32_t shared; // SHM id of a shared buffer, or 0
    bool keyed = false;
};
// An open of /dev/dri/card0 (kServeOpenNotify): its objects, state and losses. Forks of the opener use it too.
struct DrmClientCtx {
    gpusrv::FileId file;
    uint32_t     client_pid = 0u; // the process that opened it
    uint16_t     client_uid = 0u; // of its last request
    gpu::Vec<uint32_t> users;     // other processes that sent requests (forks of the opener)
    uint64_t     cs_turn = 0u;    // when its command stream had its last turn (continue_any_cs)
    gpu::Vec<uint32_t> allowed_shms; // sorted SHM ids this client presented or received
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
    bool         cs_check_losses = false; // kCsSubmitLosses, with the sum the client knows
    uint32_t     cs_known_losses = 0u;
    bool         cs_held = false; // before a command, for its unfinished GPU work
    gpu::Vec<abi::IpcMsg> waiting; // requests that came meanwhile
    gpusrv::Pace::Client pace;
    uint32_t     shown = 0u;      // surface it showed last
    uint64_t     shown_turn = 0u; // g_shown_turn then, 0: never
    bool         cpu_client = false; // hw_cpu_client was called for it
    int32_t      reply_pass_fd = -1; // kernel cap fd to transfer on the next kIpcReply
};

// Work that the device gets meanwhile belongs to this client.
extern gpusrv::WorkLog g_work;

struct WorkScope {
    fb::FbDev* d;
    WorkScope(fb::FbDev* dev, gpusrv::Losses& c) : d(dev) { g_work.enter(d, c); }
    ~WorkScope() { g_work.leave(d); }
};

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
    abi::Fmt2d fmt = abi::Fmt2d::kNative; // as in GemBo
    fb::ColorSurf color; // as in GemBo
};
// Triple buffering permits one queued image, one on screen and a third
// being rendered. Retire the queued image before reusing either older BO.
struct BufferedFlip {
    DrmClientCtx* client;
    uint32_t handle;
    SurfaceView src;
    uint64_t fence, draws;
    bool overlapped;
    bool padded = false;
};
extern BufferedFlip g_flip, g_mailbox;

constexpr uint32_t kCsVerts = 4096u; // vertices the server transforms before other clients get their turn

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

extern usr::ShmVaMap g_shm;
extern gpusrv::SharedBufs g_shared;
extern constinit gpu::RangeHeap g_vram_heap;
constexpr uint64_t kFourGiB = uint64_t{1} << 32;
extern constinit gpu::RangeHeap g_high[2];
extern bool g_high_ready;
extern uint64_t g_high_bytes, g_above4g_bytes;
extern gpu::Vec<Retiring> g_retiring;
struct Placed {
    uint64_t off, bytes;
    bool keyed; // off is a key of hw_bo_place, not an address
};
extern gpu::Vec<Placed> g_placed; // VRAM ranges of BOs that the driver placed (hw_bo_place)
extern uint32_t g_epoch;
extern bool g_lost;
extern constinit gpu::RangeHeap g_slab_heap;
extern uint64_t g_vram_heap_end;
extern uint32_t g_tex_serial;
extern constinit gpu::Vec<GemBo> g_gem_bos;
extern constinit gpusrv::BoIndex g_gem_index;
extern gpu::Vec<DrmClientCtx*> g_drm_clients;
extern gpu::Vec<uint32_t> g_fb_writers; // processes that wrote /dev/fbN/data, for hw_cpu_client and hw_last_client
extern uint32_t g_next_fid;
extern uint32_t g_next_gem_handle;
extern uint32_t g_active_crtc_handle;
extern uint32_t g_drm_fence_seq;

struct CrtcBinding {
    uint32_t handle = 0; // bound GEM handle (0 = primary scanout)
    uint32_t x = 0, y = 0;
    uint32_t scanout_off = 0;
    uint32_t pitch = 0;
    bool     clone = false;
};
extern gpu::Vec<CrtcBinding> g_crtcs;

uint32_t crtc_count(fb::FbDev* dev);
bool crtc_info(fb::FbDev* dev, uint32_t crtc, abi::DrmCrtcInfo& out);
bool crtc_set_secondary(fb::FbDev* dev, uint32_t crtc, uint32_t w, uint32_t h, uint32_t depth,
                        uint32_t handle, uint32_t x, uint32_t y, uint32_t pitch, uint32_t vram_off, bool clone);
void crtc_sync_clones(fb::FbDev* dev, uint32_t vram_off, uint32_t pitch, bool vsync);
void crtc_unbind_bo(fb::FbDev* dev, uint32_t handle);
extern uint32_t g_drm_master_pid;
extern uint64_t g_bo_bytes[2], g_bo_peak[2];
extern uint64_t g_shown_turn;
extern gpusrv::WorkLog g_work;
extern gpusrv::Offenders g_offenders;
extern gpusrv::Pace g_pace;
extern abi::IoRing* g_ring;
extern uint64_t g_flips, g_copies, g_raster_copies, g_buffered, g_flip_waits, g_cs_reads;
extern uint64_t g_overlap, g_two_frames;
extern uint64_t g_dropped;
extern uint32_t g_scanout;
extern uint32_t g_scanout_pitch;
extern bool g_tile_scanout;
extern bool g_tile_rt;
extern bool g_tile_tex;
extern gpu::Vec<uint8_t> g_cmd;
extern uint64_t g_vram_heap_base;

void unmap_client_shm_id(abi::IoRing& ring, uint32_t shm_id);
void release_client_shms(abi::IoRing& ring, uint32_t pid);
char* map_client_shm(abi::IoRing& ring, uint32_t shm_id, uint32_t client_pid = 0u);
bool starts_with(const char* s, size_t len, const char* pre);
uint32_t parse_dec(const char* s, size_t len, size_t* pos);
uint32_t parse_hex32(const char* s, size_t len, size_t* pos);
void cpu_sync(fb::FbDev* dev, bool vram);
void fb_fill_rect(fb::FbDev* dev, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb);
void fb_scroll_up(fb::FbDev* dev, uint32_t dy, uint32_t rgb);
void revoke_read_version(GemBo& bo);
GemBo* gem_find(uint32_t handle);
void cons_log(abi::IoRing& ring, const char* msg, const char* const* labels = nullptr,
              const uint64_t* vals = nullptr, size_t nv = 0, const char* tail = nullptr);
void warn_bo_alloc(abi::IoRing& ring, const char* what, uint64_t bytes);
bool shm_used_by_gem_bo(uint32_t shm_id);
void bo_account(const GemBo& bo, bool add);
bool can_access_scanout(uint32_t pid, uint16_t uid, bool claim_if_none = false);
void note_shown(DrmClientCtx& c, uint32_t handle);
bool bo_accessible(const GemBo& bo, gpusrv::FileId file);
size_t shm_lower(const gpu::Vec<uint32_t>& v, uint32_t id);
bool client_can_use_shm(const DrmClientCtx& cctx, uint32_t shm_id);
uint8_t* client_data(abi::IoRing& ring, const DrmClientCtx& cctx, const abi::DrmReq& req, uint64_t need, int32_t& status,
                     uint64_t* avail = nullptr);
void allow_client_shm(DrmClientCtx& cctx, uint32_t shm_id);
size_t vram_total(const fb::FbDev* dev);
DrmClientCtx* find_drm_file(gpusrv::FileId file);
bool has_drm_file(uint32_t pid);
uint32_t process_guilty(uint32_t pid);
bool process_refused(uint32_t pid);
bool file_lost(const fb::FbDev* dev, const DrmClientCtx& c);
int32_t open_drm_file(uint32_t pid, uint16_t uid);
DrmClientCtx* drm_file_of(const abi::IpcMsg& msg, int32_t& status);
bool mailbox_supported(const fb::FbDev* dev);
bool flip_pending(fb::FbDev* dev);
bool has_color_layout(const fb::FbDev* dev);
bool color_layout(fb::FbDev* dev, abi::Fmt2d fmt, uint32_t w, uint32_t h, uint32_t use, fb::ColorSurf& s);
bool sys_take(abi::IoRing& ring, fb::FbDev* dev, uint64_t bytes, uint64_t& off, uint8_t*& cpu);
bool color_sys_take(abi::IoRing& ring, fb::FbDev* dev, abi::Fmt2d fmt, uint32_t w, uint32_t h, uint32_t use, fb::ColorSurf& s, uint64_t& off);
bool set_scanout(fb::FbDev* dev, uint64_t at, bool vsync);
bool screen_format(const fb::FbDev* dev, const SurfaceView& s); // the display can show its pixels
bool flippable(const fb::FbDev* dev, const SurfaceView& s);
bool valid_surface_bounds(const fb::FbDev* dev, const SurfaceView& s);
bool resolve_surface(fb::FbDev* dev, uint32_t handle, SurfaceView* out, gpusrv::FileId file, bool* out_perm_denied = nullptr,
                     bool any_layout = false, bool for_present = false, bool readback = false);
bool show(fb::FbDev* dev, const SurfaceView& s, bool vsync);
int32_t present(fb::FbDev* dev, DrmClientCtx& cctx, uint32_t handle, const SurfaceView& src, bool may_flip, bool vsync, uint32_t x,
                uint32_t y, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h);
void retire_flip(fb::FbDev* dev);
void advance_flip(fb::FbDev* dev, bool drain);
void finish_flip(fb::FbDev* dev);
void check_overlap(fb::FbDev* dev, bool end);
bool tex_level(const SurfaceView& t, uint32_t lvl, uint32_t& off, uint32_t& lw, uint32_t& lh, uint32_t& pitch);
bool buf_read(fb::FbDev* dev, const gpusrv::BoView& v, uint32_t off, uint32_t n, uint8_t* out);
uint32_t texel_to_argb(uint32_t t, uint8_t fmt);
// GemBo::tex_fmt of a colour buffer format: 1 RGB565, 2 ARGB4444, 3 (X/A)RGB1555, else 0
constexpr uint8_t legacy_tex_fmt(abi::Fmt2d f) {
    using F = abi::Fmt2d;
    return f == F::kRgb565 ? 1 : f == F::kArgb4444 ? 2 : f == F::kArgb1555 || f == F::kXrgb1555 ? 3 : 0;
}
// Read back by texel_to_argb as it is: ARGB words and the 16-bit formats with alpha bits or none at all
constexpr bool legacy_readable(uint32_t bpp, abi::Fmt2d f) {
    return (bpp == 32 && (f == abi::Fmt2d::kNative || gpu::fmt2d_same_layout(f, abi::Fmt2d::kArgb8888))) ||
           (bpp == 16 && f != abi::Fmt2d::kXrgb1555 && f != abi::Fmt2d::kBgr565);
}
uint32_t tex_read(const SurfaceView& t, uint32_t off, uint32_t idx);
bool color_read(fb::FbDev* dev, const gpusrv::BoView& v, const gpu::pipe::Rect& r, bool raw, uint32_t* out);
bool color_rows(fb::FbDev* dev, const GemBo& bo, size_t off, size_t n, char* out);
int32_t run_drm_cs(fb::FbDev* dev, DrmClientCtx& cctx, const uint8_t* cs, size_t cs_bytes, size_t& off, bool resume, bool shared,
                   uint32_t cs_shm_id = 0u, uint64_t cs_shm_base_off = 0u);
int32_t exec_drm_cs(fb::FbDev* dev, DrmClientCtx& cctx, const uint8_t* cs, size_t cs_bytes, size_t& off, bool resume, bool shared,
                    uint32_t cs_shm_id = 0u, uint64_t cs_shm_base_off = 0u);
void gpu_release(fb::FbDev* dev, uint64_t off, uint64_t bytes, bool sys, uint32_t shared, bool keyed = false);
void vram_reap(fb::FbDev* dev, bool all);
void lost_watch(fb::FbDev* dev);
bool vram_mode_fits(fb::FbDev* dev, uint32_t w, uint32_t h, uint32_t depth);
void vram_mode_commit(fb::FbDev* dev);
uint64_t mode_bytes(const fb::FbDev* dev, uint32_t w, uint32_t h); // the frame at the smallest depth the driver has
// Mode at a depth of FbDev::depths (0: the current one); false leaves the screen as it was
bool set_mode(fb::FbDev* dev, uint32_t w, uint32_t h, uint32_t depth);
uint64_t high_take(fb::FbDev*, uint64_t bytes);
bool vram_take(fb::FbDev* dev, uint64_t bytes, uint64_t align, uint64_t& off);
void vram_give(fb::FbDev*, uint64_t off, uint64_t bytes);
bool slab_alloc(abi::IoRing& ring, uint64_t bytes, uint64_t& va);
void slab_free(abi::IoRing& ring, uint64_t va, uint64_t bytes);
bool texture_desc(const fb::FbDev* dev, const abi::DrmReq& req, const gpusrv::PipeClient* pc, gpu::pipe::Texture& t, uint64_t& bytes);
void gem_create(abi::IoRing& ring, fb::FbDev* dev, DrmClientCtx& cctx, const abi::DrmReq& request, abi::DrmResp& resp);
int32_t gem_close(abi::IoRing& ring, fb::FbDev* dev, gpusrv::FileId file, uint32_t handle, bool release_all = false);
void show_previous(fb::FbDev* dev);
bool process_lives(abi::IoRing& ring, uint32_t pid);
void reply(abi::IoRing& ring, uint32_t req_id, int32_t code);
void close_drm_file(abi::IoRing& ring, fb::FbDev* dev, gpusrv::FileId file);
void handle_drm_req(abi::IoRing& ring, fb::FbDev* dev, DrmClientCtx& cctx, const char* buf, size_t len, int32_t pass_fd = -1);
void continue_drm_cs(abi::IoRing& ring, fb::FbDev* dev, DrmClientCtx& cctx);
bool continue_any_cs(abi::IoRing& ring, fb::FbDev* dev, bool& held);
bool take_waiting(abi::IpcMsg& msg);


} // namespace gpusrv_int
