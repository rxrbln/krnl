// gpu-srv programmable pipeline command decoding and per-client state
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/fb_drv.h"
#include "gpu-srv/work_log.h"

namespace gpusrv {

// A GEM object as the pipeline sees it. cpu is null for tiled or GPU-only objects. vram is valid when in_vram.
struct BoView {
    uint8_t* cpu = nullptr;
    uint64_t vram = 0;
    uint64_t size = 0;
    bool in_vram = false;
    uint32_t width = 0, height = 0, pitch = 0, bpp = 0, flags = 0;
    uint8_t tex_fmt = 0;
    abi::Fmt2d fmt = abi::Fmt2d::kNative; // format as a 2D surface; kNative: not one
    gpu::pipe::Texture tex; // typed textures (fmt != kNone)
    fb::ColorSurf color;    // plain colour buffers in the driver's layout
    uint64_t geometry_version = 0;
    bool high = false; // GPU-only VRAM, cpu is null
    bool keyed = false; // vram is the driver's key of a placed texture (GemBo::keyed), cpu is null
    bool tiled() const { return color.tiling != 0; }
};

// An open of /dev/dri/card0, the fid gpu-srv answered its kOpen with: objects belong to it, not to a process
struct FileId {
    uint32_t fid = 0;
    bool operator==(const FileId&) const = default;
};

// Implemented by the server core (BO table owner).
enum class BoUse { kGeneral, kRasterAttachment, kGeometry, kLinear, kSampler, kUpload };
// keyed: also placed driver-layout textures, for callers that hand them only to the driver's texture hooks
bool bo_view(fb::FbDev* dev, uint32_t handle, FileId file, BoView& out, BoUse use = BoUse::kGeneral, bool keyed = false);

// Software execution of the pipeline: for drivers without pipe hooks (Mem = CPU addresses, base nullptr),
// and per draw for shaders a linear-layout driver rejects (Mem relative to base = mapped VRAM).
struct SwBackend {
    void (*caps)(abi::PipeCaps& caps) = nullptr;
    void* (*shader_create)(const gpu::shader::Module& ir) = nullptr;
    void (*shader_destroy)(void* sh) = nullptr;
    // samples: occlusion counter the draw adds its passing samples to, or nullptr; prims likewise
    bool (*draw)(uint8_t* base, uint64_t size, const gpu::pipe::State& st, const gpu::pipe::Draw& d,
                 uint64_t* samples, gpu::pipe::PrimCount* prims) = nullptr;
    bool (*clear)(uint8_t* base, uint64_t size, const gpu::pipe::State& st, const gpu::pipe::Clear& c) = nullptr;
    bool (*blit)(uint8_t* base, uint64_t size, const gpu::pipe::Surface& dst, const gpu::pipe::Rect& dr,
                 const gpu::pipe::Surface& src, const gpu::pipe::Rect& sr, abi::PipeFilter filter) = nullptr;
    bool (*blit_region)(uint8_t* base, uint64_t size, const gpu::pipe::Surface& dst, const gpu::pipe::Surface& src,
                        const gpu::pipe::Blit& b) = nullptr;
    bool (*dispatch)(uint8_t* base, uint64_t size, const gpu::pipe::State& st, const gpu::pipe::Dispatch& d) = nullptr;
    uint32_t (*fmt_caps)(gpu::pipe::PipeFmt fmt) = nullptr;
};
extern const SwBackend g_sw_backend;

// Monotonic CPU clock in nanoseconds for kTimeElapsed queries without a driver timer (gpu-srv: /dev/time)
uint64_t host_now_ns();
void raster_progress();

struct PipeClient;
// Re-resolve bound handles after a BO is closed or a cached read version is revoked.
void pipe_bo_invalidated();
void pipe_invalidate_draw(PipeClient& pc);
// Bytes of a depth BO of the client in the driver's depth/stencil layout (FbDev::pipe_zs_size); 0: linear rows
uint64_t zs_layout_bytes(const fb::FbDev* dev, gpu::pipe::PipeFmt fmt, uint32_t w, uint32_t h, uint32_t pitch, const PipeClient* pc = nullptr);
// Alignment of a texture in the driver's layout or of driver depth (FbDev::pipe_tex_align, pipe_zs_align): at least 4 KiB,
// 0 when the driver gave no power of two
uint64_t layout_align(const fb::FbDev* dev, const gpu::pipe::Texture& t);
uint64_t zs_layout_align(const fb::FbDev* dev, gpu::pipe::PipeFmt fmt, uint32_t w, uint32_t h, uint32_t pitch);
// The BO holds depth in that layout: neither the CPU nor the software pipeline may address its texels.
bool bo_driver_zs(const fb::FbDev* dev, const BoView& v, const PipeClient* pc = nullptr);
// Such a depth BO or a texture in the driver's layout: only the driver can reach the texels
bool bo_driver_layout(const fb::FbDev* dev, const BoView& v, const PipeClient* pc = nullptr);
// Reads a level (first layer) of such a BO through the driver, texels of up to 4 bytes as one word each
bool bo_read_zs(fb::FbDev* dev, const BoView& v, const gpu::pipe::Rect& r, uint32_t* out, uint32_t level = 0);

PipeClient* pipe_client_create(Losses* losses = nullptr); // losses: the client's, they outlive it
// From now on the client gets PipeLevel::kFixed if that is what the hardware has (abi::kPipeCapsFixed); whether it does
bool pipe_set_fixed(const fb::FbDev* dev, PipeClient& pc);
bool pipe_is_fixed(const PipeClient* pc);

// Capabilities of the backend executing the pipe commands of a client on this device.
void pipe_caps(fb::FbDev* dev, abi::PipeCaps& caps, const PipeClient* pc = nullptr);
// abi::kFmtCap* of one format on that backend; false: the hardware driver does not report them
bool pipe_fmt_caps(fb::FbDev* dev, gpu::pipe::PipeFmt fmt, uint32_t& caps, const PipeClient* pc = nullptr);

void pipe_client_destroy(fb::FbDev* dev, PipeClient* pc);
void pipe_reap(fb::FbDev* dev, bool all); // frees shaders the GPU finished with; all: waits for it

// Waits for the GPU's queued work; while the driver has no ring there is none that ever finishes
inline void gpu_wait_idle(fb::FbDev* dev) {
    if (dev->pipe_finish_present) (void)dev->pipe_finish_present(dev);
    if (dev->hw_wait_idle && !dev->hw_lost) dev->hw_wait_idle(dev);
}
// Release token of objects freed while the driver has no ring (FbDev::hw_lost): held until it has a new one
constexpr uint64_t kHeldToken = ~uint64_t{0};
// Whether an object released with token may go now; all: everything but what is held, after a wait for the GPU
inline bool token_passed(fb::FbDev* dev, uint64_t token, bool all) {
    if (dev->hw_lost) return false;
    return token == kHeldToken || all || !dev->hw_fence_passed || dev->hw_fence_passed(dev, token);
}

constexpr bool is_pipe_op(abi::GpuCmdOp op) {
    return op >= abi::GpuCmdOp::kPipeShaderCreate && op <= abi::GpuCmdOp::kPipeSetStorageTexelBuffer;
}

// Executes one validated-length command (words includes the header). Returns 0 or a negative kErr*. Vertex work and
// texel copies of the server are taken off *slice; when it runs out it returns kPipeMore and pipe_resume() goes on.
constexpr int32_t kPipeMore = 1;
int32_t pipe_resume(fb::FbDev* dev, PipeClient& pc, FileId file, uint32_t& slice);
// payload: the data of an upload_head() command, nullptr when it follows its head in cmd.
int32_t pipe_exec(fb::FbDev* dev, PipeClient& pc, FileId file, const uint8_t* cmd, uint32_t words, uint32_t* slice = nullptr,
                  const uint8_t* payload = nullptr, uint32_t payload_shm_id = 0u, uint64_t payload_shm_off = 0u);
// pipe_exec for a client whose GPU is gone (lost ring, or a file from before it): objects are freed, queries and fences
// end lost at once and linear system-memory 2D uploads continue. Other commands return kErrReset.
int32_t pipe_exec_lost(fb::FbDev* dev, PipeClient& pc, FileId file, const uint8_t* cmd, uint32_t words, const uint8_t* payload);
// Words before the data of a command whose data is only copied to a BO, never interpreted; 0: any other command
uint32_t upload_head(abi::GpuCmdOp op);

// FbDev::mode_missing
void mode_missing(const fb::FbDev* dev, const char* mode);

// DrmOp::kPipeQuery: result of an ended query; with wait, blocks until it is available.
// gone: the client's GPU is gone, a result that is not there yet never comes.
int32_t pipe_query_result(fb::FbDev* dev, PipeClient& pc, uint32_t id, bool wait, abi::PipeQueryResult& out, bool gone = false);

// Pending console notices (a client with a mismatched IR wire version, the first software stand-in of each
// reason); each is returned once and stays valid until the next call, then null
const char* pipe_take_notice();

// Pipe draws the GPU executed and those run in software (no driver tier, or state it refused); dispatches likewise
extern uint64_t g_pipe_hw_draws, g_pipe_sw_draws, g_pipe_hw_dispatches, g_pipe_sw_dispatches;

// `set fixed_sw 1`: fixed-function state the card would draw in a closest mode (FbDev::fixed_exact) goes to the software
// pipe. Off by default: early cards draw the closest mode, faster (docs/coding-style.md, "Standards Conformance").
extern bool g_fixed_exact_sw;

// FbDev::draw_tris of a batch, or the software pipe for state the driver would draw in a closest mode (fixed_exact)
bool pipe_fixed_tris(fb::FbDev* dev, const gpu::pipe::State& st, const fb::tnl::Batch& b, const fb::ColorSurf& color);
// The software draw of programs on a vintage card (FbDev::sw_layouts) with targets and textures in the driver's layouts,
// as a draw gets it (driver tests); colors: the ColorSurf of tiled colour targets. why: the reason of a refusal
int32_t pipe_sw_layout_draw(fb::FbDev* dev, const gpu::pipe::State& st, const gpu::pipe::Draw& d, const fb::ColorSurf* colors, const char*& why);
int32_t pipe_sw_layout_clear(fb::FbDev* dev, const gpu::pipe::State& st, const gpu::pipe::Clear& c, const fb::ColorSurf* colors, const char*& why);

// Appends " pipe_sw[<op>:<reason>[:<value>]]=<count>" per software stand-in reason of a hardware driver and
// " pipe_fail[...]=<count>" per reason of driver draws that failed
void pipe_sw_stats(gpu::Vec<char>& out);

} // namespace gpusrv
