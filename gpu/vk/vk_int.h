// libvk internals: Vulkan 1.0 objects over the vendor-neutral gpu::pipe command stream
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <vulkan/vulkan.h>

#include "abi/drm.h"
#include "core/mem.h"
#include "core/pipe.h"
#include "core/shader/ir.h"
#include "core/shader/spirv.h"
#include "core/vec.h"

namespace vki {

using gpu::Vec;

// Non-dispatchable handles are pointers on 64-bit targets and uint64_t on 32-bit ones.
template <class T, class H> inline T* obj(H h) {
    if constexpr (!__is_same(H, uint64_t)) return reinterpret_cast<T*>(h);
    else return reinterpret_cast<T*>(static_cast<uintptr_t>(h));
}
template <class H, class T> inline H handle(T* p) {
    if constexpr (!__is_same(H, uint64_t)) return reinterpret_cast<H>(p);
    else return static_cast<H>(reinterpret_cast<uintptr_t>(p));
}

// Host allocation through VkAllocationCallbacks when given, else the process heap.
void* host_alloc(const VkAllocationCallbacks* a, size_t size, VkSystemAllocationScope scope);
void host_free(const VkAllocationCallbacks* a, void* p);
template <class T> T* make(const VkAllocationCallbacks* a, VkSystemAllocationScope scope = VK_SYSTEM_ALLOCATION_SCOPE_OBJECT) {
    void* m = host_alloc(a, sizeof(T), scope);
    return m ? new (m) T() : nullptr;
}
template <class T> void destroy(const VkAllocationCallbacks* a, T* p) {
    if (!p) return;
    p->~T();
    host_free(a, p);
}

// --- DRM transport (vk_drm.cc on krnl; host tests provide their own) ---
struct Conn {
    uint32_t width = 0, height = 0, caps = 0, vram_bytes = 0;
    uint64_t host_bytes = 256u << 20; // heap of the host-visible type
    char driver[16]{};
    abi::PipeCaps pipe{};
    uint32_t fmt_caps[static_cast<uint32_t>(abi::PipeFmt::kCount)]{}; // abi::kFmtCap* per PipeFmt (DrmOp::kFormatCaps)
    bool has_fmt_caps = false;                                        // false: the pipe does not report them
};
// VkQueueFamilyProperties::timestampValidBits: 0 when the pipe measures no time, else at least 36
inline uint32_t timestamp_bits(const abi::PipeCaps& c) { return c.timer_bits < 36 ? 0 : c.timer_bits < 64 ? c.timer_bits : 64; }
// Bytes of one storage buffer binding in every stage (VkPhysicalDeviceLimits::maxStorageBufferRange); graphics
// stages without storage buffer bindings read them through constant buffers, which may be all but the fragment stage
inline uint32_t storage_range(const abi::PipeCaps& c) {
    const uint32_t r = c.max_storage_range ? c.max_storage_range : gpu::shader::kMaxStorageBufferBytes;
    return !gpu::pipe::gfx_storage_bufs(c, false) && r > gpu::shader::kMaxStorageBufferBytes ? gpu::shader::kMaxStorageBufferBytes : r;
}
bool drm_open(Conn& c);                                       // connects and fills c; refcounted
void drm_close();
// Sleeping lock word: 0 free, 1 held, 2 held and waited for, the usr::Mutex protocol; the transport sleeps and wakes
// (on krnl through usr::heap_ring(), in host tests without krnl futexes)
void lock_wait(volatile uint32_t* w, uint32_t v); // returns after a wake or when *w != v, or for no reason
void lock_wake(volatile uint32_t* w);
struct Lock {
    volatile uint32_t w = 0;
    void lock() {
        uint32_t e = 0;
        if (__atomic_compare_exchange_n(&w, &e, 1u, false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) return;
        while (__atomic_exchange_n(&w, 2u, __ATOMIC_ACQUIRE)) lock_wait(&w, 2);
    }
    void unlock() {
        if (__atomic_exchange_n(&w, 0u, __ATOMIC_RELEASE) == 2) lock_wake(&w);
    }
};
class Guard {
    Lock& l_;

public:
    explicit Guard(Lock& l) : l_(l) { l_.lock(); }
    ~Guard() { l_.unlock(); }
    Guard(const Guard&) = delete;
    Guard& operator=(const Guard&) = delete;
};
inline constexpr size_t kWindowBytes = 64u * 1024u; // of a Window, transports provide this many
// Transport side of Window: get returns the slot that owns the memory, nullptr without one
void* window_get(uint8_t*& data, uint32_t& id, size_t& bytes);
void window_put(void* slot);
struct DrmFile; // an open of the device: a gpu-srv client of its own; nullptr: the instance's
bool window_call(void* slot, DrmFile* f, const abi::DrmReq& req, abi::DrmResp* resp);
// kCsSubmit of the cs_bytes after the request header, with the losses the device knows (kCsSubmitLosses); the answer
// without a read: >= 0 done, else the server's status or the transport's error
int32_t window_submit_inline(void* slot, DrmFile* f, uint32_t cs_bytes, uint32_t losses);
DrmFile* drm_file_open(); // nullptr on failure
void drm_file_close(DrmFile* f);
// A window shared with gpu-srv for the calling thread while it lives; the first sizeof(DrmReq) bytes carry the
// request, requests name it with cs_shm_id = id
struct Window {
    uint8_t* data = nullptr;
    uint32_t id = 0;
    size_t bytes = 0;
    void* slot;
    DrmFile* file;
    explicit Window(DrmFile* f = nullptr) : slot(window_get(data, id, bytes)), file(f) {}
    ~Window() { window_put(slot); }
    Window(const Window&) = delete;
    Window& operator=(const Window&) = delete;
    uint8_t* payload() const { return data + sizeof(abi::DrmReq); }
    size_t payload_bytes() const { return bytes > sizeof(abi::DrmReq) ? bytes - sizeof(abi::DrmReq) : 0; }
    bool call(const abi::DrmReq& req, abi::DrmResp* resp) { return window_call(slot, file, req, resp); } // true: status 0
    int32_t submit_inline(uint32_t cs_bytes, uint32_t losses) { return window_submit_inline(slot, file, cs_bytes, losses); }
};
bool drm_call(const abi::DrmReq& req, abi::DrmResp* resp, DrmFile* f = nullptr); // without payload; true: status 0
uint8_t* buf_map(uint32_t shm_id, size_t bytes);              // pages of a buffer shared with the GPU (kDrmCapShmBuffer)
void buf_unmap(uint32_t shm_id);

// --- Formats ---
enum : uint8_t { kAspColor = 1, kAspDepth = 2, kAspStencil = 4 };
struct FormatInfo {
    abi::PipeFmt pipe = abi::PipeFmt::kNone; // storage format (kNone: unsupported)
    uint8_t bytes = 0;                        // per texel or per 4x4 block
    uint8_t block = 1;                        // 1 or 4
    uint8_t aspects = 0;
    uint8_t swz[4] = {abi::kPipeSwzR, abi::kPipeSwzG, abi::kPipeSwzB, abi::kPipeSwzA}; // view of the storage channels
    bool texture = false, render = false, vertex = false, filter = false, blend = false;
    bool soft = false; // beyond the common hardware formats: needs a software pipe or software fallback
    bool vertex_ext = false; // vertex buffer format only where the pipe reports kFmtCapVertex or takes soft formats
    bool srgb = false; // colour components sRGB encoded
};
const FormatInfo& format_info(VkFormat f);
VkFormatProperties format_props(const Conn& c, VkFormat f);
bool fmt_cap(const Conn& c, abi::PipeFmt f, uint32_t cap);
bool stencil_views(const Conn& c);
// Sample counts of 2D optimal tiling images as attachments and, with sampled, also as textures
VkSampleCountFlags sample_counts(const Conn& c, bool sampled);

// --- Objects ---
struct Memory {
    VkDeviceSize size = 0;
    uint32_t type = 0;
    uint32_t gem = 0;         // linear GEM buffer, created on first buffer use
    uint32_t shm_id = 0;       // host-visible types: the GPU uses the pages at host itself, or else
    uint8_t* host = nullptr;   // host is a copy, uploaded before use and refreshed after GPU writes
    uint8_t* known = nullptr;  // only with a copy: what gem holds without the GPU writes not read back yet, tells who changed a byte
    bool mapped = false, host_dirty = false;
    uint64_t upload_epoch = 0;
    uint64_t map_lo = 0, map_hi = 0;                // currently mapped range [map_lo, map_hi)
    uint64_t dirty_lo = ~uint64_t{0}, dirty_hi = 0; // host-modified range to scan in mem_gem()
    uint64_t gpu_lo = ~uint64_t{0}, gpu_hi = 0;     // range written by the GPU and not read back yet

    void mark_dirty(uint64_t off, uint64_t bytes) {
        const uint64_t lo = off < size ? off : size;
        const uint64_t hi = (bytes == VK_WHOLE_SIZE || bytes > size - lo) ? size : lo + bytes;
        if (lo < dirty_lo) dirty_lo = lo;
        if (hi > dirty_hi) dirty_hi = hi;
        host_dirty = true;
    }
};

struct Buffer {
    VkDeviceSize size = 0;
    VkBufferUsageFlags usage = 0;
    Memory* mem = nullptr;
    VkDeviceSize offset = 0;
};

struct BufferView {
    Buffer* buffer = nullptr;
    VkFormat format = VK_FORMAT_UNDEFINED;
    VkDeviceSize offset = 0, range = 0;
};

struct Image {
    VkImageType type = VK_IMAGE_TYPE_2D;
    VkFormat format = VK_FORMAT_UNDEFINED;
    VkExtent3D extent{1, 1, 1};
    uint32_t levels = 1, layers = 1, samples = 1;
    VkImageTiling tiling = VK_IMAGE_TILING_OPTIMAL;
    VkImageUsageFlags usage = 0;
    VkImageCreateFlags flags = 0;
    abi::PipeTexTarget target = abi::PipeTexTarget::k2D;
    uint32_t gem = 0;       // optimal: typed texture (or scanout BO for swapchain images)
    bool swapchain = false; // GEM owned by the swapchain (legacy 32-bit surface)
    Memory* mem = nullptr;  // linear: texels live in the bound memory
    VkDeviceSize offset = 0;
};

struct ImageView {
    Image* image = nullptr;
    VkImageViewType type = VK_IMAGE_VIEW_TYPE_2D;
    VkFormat format = VK_FORMAT_UNDEFINED;
    VkImageSubresourceRange range{};
    uint8_t swz[4] = {abi::kPipeSwzR, abi::kPipeSwzG, abi::kPipeSwzB, abi::kPipeSwzA};
};

struct Sampler {
    VkSamplerCreateInfo ci{};
};

struct ShaderModule {
    Vec<uint32_t> words;
};

struct DescriptorSetLayoutBinding {
    uint32_t binding = 0, count = 0, first = 0; // first descriptor index in the set
    VkDescriptorType type = VK_DESCRIPTOR_TYPE_SAMPLER;
    VkShaderStageFlags stages = 0;
    uint32_t immutable = 0xffffffffu; // index into DescriptorSetLayout::samplers
    uint32_t dynamic = 0xffffffffu;   // first dynamic offset index within the set
};

struct DescriptorSetLayout {
    Vec<DescriptorSetLayoutBinding> bindings; // sorted by binding
    Vec<Sampler*> samplers;
    uint32_t descriptors = 0, dynamic_count = 0;
    uint32_t refs = 1; // sets and pipeline layouts keep the layout alive
    const DescriptorSetLayoutBinding* find(uint32_t binding) const;
};

struct Descriptor {
    VkDescriptorType type = VK_DESCRIPTOR_TYPE_SAMPLER;
    Sampler* sampler = nullptr;
    ImageView* view = nullptr;
    Buffer* buffer = nullptr;
    VkDeviceSize offset = 0, range = 0;
    BufferView* texel = nullptr;
};

struct DescriptorPool;
struct DescriptorSet {
    DescriptorPool* pool = nullptr;
    DescriptorSetLayout* layout = nullptr;
    Vec<Descriptor> desc;
};

struct DescriptorPool {
    VkDescriptorPoolCreateFlags flags = 0;
    uint32_t max_sets = 0;
    Vec<DescriptorSet*> sets;
};

struct PipelineLayout {
    Vec<DescriptorSetLayout*> sets;
    Vec<uint32_t> dyn_base; // first dynamic offset of each set
    uint32_t dynamic_count = 0;
    Vec<VkPushConstantRange> push;
};

// Attachment indices of a subpass, stored in RenderPass::refs
struct Subpass {
    uint32_t input = 0, ninput = 0, color = 0, ncolor = 0, resolve = ~0u;
    uint32_t ds = VK_ATTACHMENT_UNUSED;
};
struct RenderPass {
    Vec<VkAttachmentDescription> att;
    Vec<uint32_t> first_use; // subpass of the first use of each attachment (load op), or ~0
    Vec<Subpass> subpasses;
    Vec<uint32_t> refs;
};

struct Framebuffer {
    Vec<ImageView*> att;
    uint32_t width = 0, height = 0, layers = 1;
};

struct StageProgram {
    uint32_t id = 0; // gpu::pipe shader id (0: stage absent)
    gpu::shader::SpirvReflection refl;
    bool point_size = false;
};

struct Pipeline {
    VkPipelineBindPoint bind = VK_PIPELINE_BIND_POINT_GRAPHICS;
    PipelineLayout* layout = nullptr;
    StageProgram vs, tcs, tes, gs, fs, cs;
    uint32_t patch_vertices = 3;
    // fixed state; dynamic state bits select the command buffer values instead
    uint32_t dynamic = 0; // 1 << VkDynamicState
    abi::PipePrim prim = abi::PipePrim::kTriangles;
    bool prim_ok = true, restart = false, discard = false;
    uint32_t samples = 1, sample_mask = ~0u, sample_flags = 0; // flags: abi::kPipeMs*
    float min_shading = 0;
    Vec<VkVertexInputBindingDescription> bindings;
    Vec<VkVertexInputAttributeDescription> attribs;
    VkViewport viewport[abi::kPipeMaxViewports]{};
    VkRect2D scissor[abi::kPipeMaxViewports]{};
    uint32_t viewports = 1;
    VkPipelineRasterizationStateCreateInfo rs{};
    VkPipelineDepthStencilStateCreateInfo ds{};
    VkPipelineColorBlendStateCreateInfo cb{};
    Vec<VkPipelineColorBlendAttachmentState> blend;
};

// Translated shader stages by SPIR-V, entry, stage and specialization; records are
// {u64 key[2], u32 bytes, blob padded to 4 bytes}, the blob is the reflection and the IR wire format.
constexpr float kMaxSamplerLodBias = 16.0f; // VkPhysicalDeviceLimits::maxSamplerLodBias, the limit of every sampler
constexpr uint8_t kCacheFormat = 5; // pipelineCacheUUID[11]: bumped when the record blob layout changes
struct PipelineCache {
    uint8_t uuid[VK_UUID_SIZE]{};
    Vec<uint8_t> data;
};

struct Fence {
    bool signaled = false;
};
struct Semaphore {
    bool signaled = false;
};
struct Event {
    bool set = false;   // as the queue sees it
    bool shown = false; // as the host sees it until batch completes
    uint64_t batch = 0; // that changed it last, 0: the host
};

struct QueryPool {
    VkQueryType type = VK_QUERY_TYPE_OCCLUSION;
    uint32_t count = 0;
    uint32_t stats = 0;    // VkQueryPipelineStatisticFlags of a statistics pool
    uint32_t nvals = 1;    // values per query: one per statistic
    Vec<uint64_t> value;   // nvals per query
    Vec<uint8_t> avail;    // QueryState per query
    Vec<uint32_t> ids;     // pipe query id per value (0: not created yet)
};
enum QueryState : uint8_t { kUnavailable, kAvailable, kEnded }; // kEnded: the server has or gets the result

constexpr uint32_t kIdleQuery = 1; // pipe query id of the fence that gpu_idle waits for

// Commands of a submission, or of its part up to a wait for the host, that the GPU may still execute
struct Batch {
    uint64_t seq, sent;     // sent: Stream::sent after its last command
    uint32_t query;         // a fence behind its commands
    Fence* fence;
    bool passed, read_back; // read_back: wrote host-visible memory
};

struct CommandPool {
    VkCommandPoolCreateFlags flags = 0;
    Vec<VkCommandBuffer> bufs;
};

struct Surface {
    VkExtent2D extent{};
};

// A batch of vkQueueSubmit or vkQueuePresentKHR, run in queue order by the queue executor.
struct Swapchain;
struct PresentItem {
    Swapchain* sc;
    uint32_t index;
};
struct Submission {
    Vec<VkCommandBuffer> cbs;
    size_t next = 0; // command buffers started so far
    Vec<Semaphore*> wait, signal;
    Vec<PresentItem> present;
    Fence* fence = nullptr;
};
struct QueueRun;

struct Swapchain {
    VkExtent2D extent{};
    VkFormat format = VK_FORMAT_B8G8R8A8_UNORM;
    VkPresentModeKHR mode = VK_PRESENT_MODE_FIFO_KHR;
    Vec<Image*> images;
    uint32_t next = 0;
    bool flipped = false; // a VRAM image became the scanout: restore the console's on destroy
};

// The connector's current mode, the only one exposed (gpu-srv offers no mode switch to clients)
struct Display {
    VkDisplayModeParametersKHR mode{};
    bool queried = false;
    Lock lock; // of the first query
};

// --- Command stream ---
struct Stream {
    Vec<uint32_t> words;
    uint32_t errors = 0; // server-rejected submissions
    uint64_t sent = 0;   // streams submitted
    bool idle = false;   // the GPU completed all submissions
    bool lost = false;   // a GPU reset took work of the device or the server is gone: it stays lost
    uint32_t losses = 0; // of the process when the device was created (abi::DrmResetStatus)
};

uint32_t f32_bits(float f);

inline void str_copy(char* dst, size_t cap, const char* src) {
    size_t i = 0;
    for (; i + 1 < cap && src[i]; ++i) dst[i] = src[i];
    dst[i] = '\0';
}

// Two-call enumeration: count query or copy with VK_INCOMPLETE when truncated.
template <class T> VkResult fill_array(const T* src, uint32_t n, uint32_t* count, T* out) {
    if (!out) {
        *count = n;
        return VK_SUCCESS;
    }
    const uint32_t c = *count < n ? *count : n;
    for (uint32_t i = 0; i < c; ++i) out[i] = src[i];
    *count = c;
    return c < n ? VK_INCOMPLETE : VK_SUCCESS;
}

} // namespace vki

struct VkInstance_T {
    uintptr_t loader_magic = 0;
    vki::Conn conn;
    bool connected = false;
    bool ext_surface = false, ext_display = false, ext_props2 = false, ext_groups = false;
    struct VkPhysicalDevice_T* phys = nullptr;
    vki::Display display;
    VkAllocationCallbacks alloc{};
    bool has_alloc = false;
};

struct VkPhysicalDevice_T {
    uintptr_t loader_magic = 0;
    VkInstance_T* inst = nullptr;
};

struct VkQueue_T {
    uintptr_t loader_magic = 0;
    struct VkDevice_T* dev = nullptr;
    vki::Vec<vki::Submission*> pending; // submitted batches in order, [head] executing
    size_t head = 0;
    vki::QueueRun* run = nullptr;        // the primary command buffer in progress, null between buffers
};

struct VkDevice_T {
    uintptr_t loader_magic = 0;
    VkPhysicalDevice_T* phys = nullptr;
    VkQueue_T queue{};
    VkAllocationCallbacks alloc{};
    bool has_alloc = false;
    bool ext_swapchain = false;
    VkPhysicalDeviceFeatures features{};
    vki::DrmFile* file = nullptr;             // the device's own gpu-srv client: its objects and losses
    vki::Stream cs;
    uint64_t epoch = 1;                       // number of the batch being recorded
    uint64_t completed = 0;                   // last batch whose results reached the host
    vki::Vec<vki::Batch> batches;             // submitted and not completed, in order
    vki::Vec<uint32_t> batch_queries;         // free fences of batches
    vki::Vec<vki::Memory*> gpu_written;       // host-visible memory with GPU writes not read back yet
    uint32_t scratch = 0;                     // GEM buffer for image to image copies
    uint32_t scratch_bytes = 0;
    vki::Vec<uint32_t> tex_temp;              // per-submission textures (texel buffer copies), closed after flush
    vki::Lock lock;                           // of everything here: entry points touching the device take it
    const VkAllocationCallbacks* a() const { return has_alloc ? &alloc : nullptr; }
};

struct VkCommandBuffer_T {
    uintptr_t loader_magic = 0;
    VkDevice_T* dev = nullptr;
    vki::CommandPool* pool = nullptr;
    VkCommandBufferLevel level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    vki::Vec<uint8_t> cmds; // records: CmdHdr + payload
    bool recording = false;
};

namespace vki {

const VkAllocationCallbacks* pick(VkDevice_T* d, const VkAllocationCallbacks* a);

// Stream helpers (vk_exec.cc)
void cs_words(VkDevice_T& d, const uint32_t* w, size_t n);
void cs_data(VkDevice_T& d, abi::GpuCmdOp op, const uint32_t* args, size_t nargs, const void* data, size_t bytes);
bool cs_flush(VkDevice_T& d);
bool gpu_idle(VkDevice_T& d); // waits until the GPU completed every command; false when it is lost
bool losses_read(VkDevice_T& d); // sets Stream::losses; false when the GPU executes nothing any more or the server is gone
// After commands that began with `errors`; the device lives on when the server refused one
inline VkResult device_status(const VkDevice_T& d, uint32_t errors) {
    return d.cs.lost ? VK_ERROR_DEVICE_LOST : d.cs.errors != errors ? VK_ERROR_UNKNOWN : VK_SUCCESS;
}
uint32_t gem_create(VkDevice_T& d, abi::DrmReq& r);
void gem_close(VkDevice_T& d, uint32_t h);
bool mem_host(VkDevice_T& d, Memory& m);   // host and what belongs to it; mem_release also after a failure
bool mem_gem(VkDevice_T& d, Memory& m);    // ensures the GEM buffer exists and holds the host's data
void mem_release(VkDevice_T& d, Memory& m);
void mem_written(VkDevice_T& d, Memory& m, uint64_t off, uint64_t bytes);
uint32_t upload_shader(VkDevice_T& d, const gpu::shader::Module& mod);
uint32_t upload_wire(VkDevice_T& d, const uint8_t* wire, size_t bytes);
// Queue executor (vk_exec.cc): runs pending batches until done or a command buffer waits for an unset event.
bool queue_pump(VkQueue_T& q);
void queue_drop(VkQueue_T& q);
// Waits until done(ctx) holds, running the queue; timeout in nanoseconds (UINT64_MAX: none).
VkResult queue_wait(VkDevice_T& d, bool (*done)(VkDevice_T&, const void*), const void* ctx, uint64_t timeout_ns);
VkResult present_items(VkDevice_T& d, const PresentItem* items, size_t n); // vk_wsi.cc
void host_sleep_ms(uint32_t ms);                                           // vk_drm.cc
uint64_t host_now_us();
// Pauses between polls of the server: yields for up to 20 ms, then sleeps, which lasts a whole scheduler tick
struct PollWait {
    uint64_t start = host_now_us(), now = start;
    uint32_t polls = 0;
    void pause();
    uint64_t elapsed_us() const { return now - start; }
};
struct CacheKey {
    uint64_t k[2];
};
const uint8_t* cache_find(const PipelineCache& c, const CacheKey& key, uint32_t& bytes);
bool cache_add(PipelineCache& c, const CacheKey& key, const uint8_t* blob, uint32_t bytes);
void shader_destroy(VkDevice_T& d, uint32_t id);
bool image_alloc(VkDevice_T& d, Image& img);
uint32_t image_use(VkImageUsageFlags usage); // abi::kTexUse* hint of the storage
uint64_t image_size(const Image& img);
uint64_t linear_level_offset(const Image& img, uint32_t level, uint32_t layer, VkDeviceSize& row_pitch,
                             VkDeviceSize& layer_pitch);

// Command buffer execution (vk_exec.cc)
void batch_end(VkDevice_T& d, Fence* fence); // the commands so far are a batch that signals fence
// Completes the batches the GPU has finished. Reading results back takes an idle GPU: with wait also while later
// batches run, else the batch stays pending until they have finished.
void batches_poll(VkDevice_T& d, bool wait);
void fence_abandon(VkDevice_T& d, Fence* f);
void batches_release(VkDevice_T& d);
uint32_t query_id(); // a new pipe query id
void query_fetch(VkDevice_T& d, QueryPool& q, uint32_t index, bool wait);
// Values of query k as vkGetQueryPoolResults writes them, then availability by flags; returns the bytes
uint32_t query_bytes(const QueryPool& q, uint32_t k, VkQueryResultFlags flags, uint8_t* dst);
void query_pool_release(VkDevice_T& d, QueryPool& q);

} // namespace vki

#define VKO(T, h) vki::obj<vki::T>(h)
