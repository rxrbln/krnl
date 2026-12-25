// Intel 3D pipeline: batch arena, kernel heap, surface shadows and the gpu::pipe hooks
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "device.h"
#include "core/pipe.h"
#include "drivers/common/shader_cache.h"
#include "drivers/intel-xe/eu/cg.h"

namespace fb::INTEL_NS {

inline constexpr uint32_t kRelocState = 1u << 31, kRelocBulk = 1u << 30;

inline constexpr uint32_t kMaxSlices = 2048; // of 3D textures

// What differs between the generations of a driver
struct HwCaps {
    uint32_t max_dim = 16384, max_layers = 2048; // of surfaces, and the layers of a render target
    uint32_t max_pitch = 1u << 18;               // bytes
    uint32_t max_vs_rows = 16;                   // vertex URB entry, see UrbRows
    uint32_t max_units = 32;                     // textures of a shader stage
    uint32_t max_tiled_bytes = 16;               // pixel size of colour targets in Y tiles
    uint32_t samples = 1;                        // bit mask of the counts
    bool geometry = true, stream_out = true, cube_arrays = true;
    bool surface_swizzle = true; // surfaces select the channels, otherwise the shaders do (CgOptions::tex_swizzle)
    bool copy_consts = true;     // constants in GPU memory can be copied into push buffers, otherwise they are pulled
    bool system_copies = false;  // tiled copies may use system memory when the pool is full
    bool int_borders = true;     // samplers have borders for integer textures, also without half a texel of the edge
    bool edge_quads = true;      // edge flags of quads
    bool any_restart = true;     // any restart index with all primitives, otherwise all ones with lists and strips
    bool zs_combined = false;    // depth and stencil are one buffer
    bool zs_apart = false;       // but not in native textures where hierarchical depth always works, see zs_combined()
    bool any_hiz = true;         // hierarchical depth also for smooth lines and stencil of draws that discard or compute depth
    bool logic_int = true;       // logic operations also on targets that are not UNORM
    bool gather = true;          // gather4 of any channel and format
    bool ms_blocks = false;      // colour samples are interleaved like those of depth, 64 bits a sample at most
    bool compute = true;
    bool polygon_ids = true;     // primitive ids count quads and polygons, otherwise the triangles of them
    uint32_t storage_range = 0;  // bytes of a storage buffer when graphics stages read them, too
    uint32_t raw_images = 0;     // images of shaders are raw buffers aligned to this (eu::ImageAccess::bytes), 0: typed
    uint32_t raw_range = 0x7fffffffu; // bytes of a raw buffer surface
    bool gfx_stores = false;     // graphics stages write storage buffers, read and write images
    bool vertex_storage = true;  // not only fragment programs do and read them
    bool early_rejects = false;  // fragments that fail the depth test never run, unless the shader writes their depth
    bool late_sample_count = false; // PS_DEPTH_COUNT omits discards even with early depth/stencil tests
    bool sample_shading = false; // eu::CgOptions::per_sample and what else programs take from single samples
    bool bptc = false;           // BC6H and BC7 textures
    bool etc2 = false;           // ETC2 and EAC textures
    bool multi_viewport = false; // several viewports, vertex shaders write the layer and viewport index
    uint32_t cs_threads = eu::kMaxCsThreads; // most of a workgroup
    bool cs_indirect = true;     // the GPU reads the counts of indirect dispatches
    bool cull_distance = false;  // Sem::kCullDist
    bool stencil_views = false;  // textures read the stencil of packed depth formats (Texture::stencil)
    bool empty_samples = false;  // multisampled draws without targets (State::empty_samples)
    bool stencil_target = false; // stencil may come from another image than depth
    bool doubles = false;        // shaders compute with doubles
    bool double_fma = false;     // also kDFma
    bool statistics = false;     // the stages count for abi::kPipeFeat2PipelineStats
    uint32_t ps_count_shift = 0; // log2 of what PS_INVOCATION_COUNT adds for a pixel
    bool gs_loops = false;       // one thread runs all invocations of a geometry shader
    bool gs_streams = false;     // geometry programs write stream output, vertices are URB entries of their own
    bool tessellation = false;
    bool tess_domain = false;    // control programs depend on the domain and the spacing of the evaluation shader
    uint32_t vertex_streams = 0; // of geometry shaders, 0: stream 0 only
    bool native_layout = false;  // textures and depth live in the hardware's layout only (render_native.cc)
    bool color_shadows = true;   // linear colour targets are drawn in tiled copies from a full clear on, otherwise where they are
    uint32_t max_store = 16384;  // bytes of an ordered write with store commands, a draw copies more than that faster
    bool level_targets = true;   // targets of different sizes may be levels and slices, otherwise single surfaces in them; a
                                 // depth buffer of a lower level needs colour of the same level and size
};
const HwCaps& hw_caps(const Device& d); // of each driver

// One RCS submission: indirect state and commands are staged in system memory, then copied into an
// arena chunk whose start is the surface / dynamic state base of the batch. Address fields (64 bits, 32 before
// Gen8) holding a chunk-relative address are listed in relocs and rebased when the chunk is known.
struct Batch {
    gpu::Vec<uint32_t> state; // indirect state (offsets relative to the chunk start)
    gpu::Vec<uint32_t> cmd;   // batch commands, placed after the state
    gpu::Vec<uint32_t> relocs; // cmd dword index, or state dword index | kRelocState (| kRelocBulk: bulk-relative)
    const void* bulk = nullptr; // data copied behind the commands at submission
    uint32_t bulk_bytes = 0;
    bool oom = false;
    void reset() { state.clear(), cmd.clear(), relocs.clear(), bulk = nullptr, bulk_bytes = 0, oom = false; }

    void reloc_cmd(const uint32_t* at);  // address at `at` in cmd
    void reloc_state(uint32_t byte_off, bool to_bulk = false); // address at byte_off in state
    uint32_t* dw(uint32_t n);                                // n command dwords
    uint32_t alloc(uint32_t bytes, uint32_t align, uint32_t** p); // state block, returns its offset
    uint32_t put(const void* data, uint32_t bytes, uint32_t align);
    template <class S> void emit(const S& s) {
        if (uint32_t* p = dw(S::kLength)) s.pack(p);
    }
    // n elements get(0) .. get(n - 1) next to each other
    template <class F> uint32_t states_of(uint32_t n, uint32_t align, F&& get) {
        using S = decltype(get(0u));
        uint32_t* p = nullptr;
        const uint32_t off = alloc(S::kLength * 4 * n, align, &p);
        for (uint32_t i = 0; p && i < n; ++i) get(i).pack(p + S::kLength * i);
        return off;
    }
    template <class S> uint32_t state_of(const S& s, uint32_t align) {
        uint32_t* p = nullptr;
        const uint32_t off = alloc(S::kLength * 4, align, &p);
        if (p) s.pack(p);
        return off;
    }
};

// Kernel start pointers are GGTT addresses: the instruction base address is 0
struct KernelChunk {
    Mem mem;
    gpu::RangeHeap heap;
};

// Compiled shader: kernel in the instruction heap plus the compiler's interface description.
struct HwShader {
    eu::Program prog;
    uint64_t ksp = 0;   // offset from the instruction base
    uint64_t size = 0;  // heap bytes
    KernelChunk* chunk = nullptr;
    // Without HwCaps::gather: units in the mask sample the texels of unit gather_src
    uint32_t gather_mask = 0;
    uint8_t gather_src[eu::kMaxTexUnits] = {};
    uint32_t source(uint32_t u) const { return gather_mask >> u & 1 ? gather_src[u] : u; }
};

inline constexpr uint32_t kTilesX = 1, kTilesY = 2; // ColorSurf::tiling

// Hierarchical depth buffer of one level of a depth surface
struct HizSurf {
    uint64_t addr = 0;
    uint32_t pitch = 0, qpitch = 0; // bytes, rows of pixels between layers
    float clear = 0.0f;             // of all texels in blocks that only the hierarchical buffer has cleared
    bool bound() const { return pitch != 0; }
};

// Surface as the 3D pipeline addresses it: render target, texture, RAW buffer or depth buffer.
struct HwSurf {
    uint64_t addr = 0;                   // GPU address, or offset in the batch's bulk data when local
    uint32_t format = 0;                 // SURFACE_FORMAT (depth: 3DSTATE_DEPTH_BUFFER format)
    uint32_t type = 1;                   // SURFTYPE_*
    uint32_t width = 1, height = 1, depth = 1; // depth: array layers, cube faces (6 per cube) or 3D depth
    uint32_t pitch = 0, qpitch = 0;      // bytes, element rows between layers
    uint32_t levels = 1, min_lod = 0;    // sampled: MIP count and base level
    uint32_t lod = 0, layer = 0;         // render target level, first array layer
    uint32_t volume = 0;                 // depth of level 0 where a render target is a 3D surface
    uint16_t x_off = 0, y_off = 0;       // texels from addr to the first one, below a tile (Gen6, Gen7)
    uint32_t samples = 1;
    uint8_t halign = 4, valign = 4;      // elements the levels are aligned to
    bool interleaved = false; // MSFMT_DEPTH_STENCIL
    uint64_t bytes = 0;                  // extent in memory of multisampled and buffer surfaces
    bool tiled_y = false, integer = false, local = false;
    bool w_tiled = false;                // stencil before Gen12
    bool tiled_x = false;                // colour buffers of gen6 for the screen, and its textures with large texels
    void set_tiling(uint32_t tiling) { tiled_x = tiling == kTilesX, tiled_y = tiling == kTilesY; }
    bool mip_rows = false;               // Gen7: layers are apart as if each had mip levels
    bool native = false;                 // in the layout of a texture: width and height are those of level 0, layers count
    uint8_t swizzle[4] = {4, 5, 6, 7};   // SCS_RED .. SCS_ALPHA
    HizSurf hiz;                         // depth buffers
    bool bound() const { return pitch || bytes; } // the pool may start at address 0
    uint32_t level_w() const { return width >> lod ? width >> lod : 1; }
    uint32_t level_h() const { return height >> lod ? height >> lod : 1; }
};

struct HwVb {
    uint64_t addr = 0;                   // GPU address, or batch state offset when local
    uint32_t size = 0, stride = 0, divisor = 0;
    bool local = false;
};

struct HwElem {
    uint32_t vb = 0, offset = 0, format = 0, bytes = 16;
    uint8_t comps = 4;                   // components the format provides
    bool integer = false;                // missing w is 1 as integer
    bool bgra = false;
};

// Constant buffer as the shaders read it: CPU bytes or a GPU range.
struct HwCbuf {
    const uint8_t* cpu = nullptr;
    uint64_t addr = 0;
    uint32_t bytes = 0;
};

struct ImageSurf {
    uint32_t bti = 0;
    HwSurf surf; // format 0 with pitch 1: RAW buffer
    bool writes = false;
};

// Resources of one shader stage
struct StageBind {
    HwSurf tex[eu::kMaxTexUnits];
    gpu::pipe::Sampler samp[eu::kMaxTexUnits];
    HwCbuf cb[gpu::pipe::kMaxCbufs];
    HwCbuf buf[eu::kMaxBufs]; // storage buffers, 0 bytes: unbound
    uint32_t buf_writes = 0;  // those the program writes, a bit each
    gpu::Vec<ImageSurf> images;
    uint32_t image_end = 0;   // binding table entries up to the last image
    // eu::kDriverCb: workgroup counts (graphics stages get their vec4 with the draw), images, sizes of storage buffers
    uint32_t driver[eu::kTexSizes][4] = {};
};

struct TessBind {
    StageBind tcs, tes;
};

// Draws counting what passes them: samples, primitives after the last vertex stage and those streamed out, by vertex stream
enum CountKind : uint32_t {
    kCountSamples,
    kCountGenerated,
    kCountWritten = kCountGenerated + gpu::shader::kMaxVertexStreams,
    kCountStats = kCountWritten + gpu::shader::kMaxVertexStreams, // the statistics of draws, in the order of abi::PipeQueryType
    kCountKinds = kCountStats + abi::kPipeQueryStats - 1,
    kCountDispatched = kCountKinds, // the last statistic: compute shader invocations
    kNoCount
};
constexpr uint32_t stat_kind(abi::PipeQueryType t) { return kCountStats + static_cast<uint32_t>(t) - abi::kPipeQueryStatFirst; }
static_assert(stat_kind(abi::PipeQueryType::kCsInvocations) == kCountDispatched);

struct DrawPart {
    uint32_t first, count;
};

// Counter values at the begin and end of one interval of a query, complete with HwQuery::end_seqno.
struct QuerySlot {
    uint64_t gtt = 0;
    volatile uint32_t* cpu = nullptr;
    uint32_t weight = 1; // of the counted
};

// Complete hardware state of one draw; pipe draws and internal rect draws both build one.
struct DrawSetup {
    const struct HwShader* vs = nullptr;
    const struct HwShader* fs = nullptr;
    const struct HwShader* gs = nullptr;  // optional
    gpu::shader::GsPrim gs_in = gpu::shader::GsPrim::kPoints, gs_out = gpu::shader::GsPrim::kPoints;
    const struct HwShader *tcs = nullptr, *tes = nullptr; // both or none
    gpu::shader::Domain domain = gpu::shader::Domain::kTriangles; // of tes, with the next two
    gpu::shader::Spacing spacing = gpu::shader::Spacing::kEqual;
    bool ccw = false, point_mode = false;
    uint32_t patch_vertices = 0;          // of input patches
    const struct HwShader* last() const { return gs ? gs : tes ? tes : vs; } // feeds stream output, the clipper and fs
    HwSurf rt[gpu::pipe::kMaxTargets];
    bool rt_alpha_one[gpu::pipe::kMaxTargets] = {}; // format without alpha: destination alpha reads 1
    uint32_t nrt = 0;
    gpu::pipe::Blend blend[gpu::pipe::kMaxTargets];
    float blend_color[4] = {};
    bool has_depth = false, has_stencil = false;
    uint32_t loan = 0; // targets that are copies (borrow()): a bit for each colour and kLoanZs
    HwSurf depth, stencil;
    bool shader_zs = false;               // only the fragment program accesses depth, which has both (S::FragmentTests)
    QuerySlot passed;                     // where it counts the samples that pass
    gpu::pipe::DepthStencil ds;
    gpu::pipe::Raster rs;
    gpu::pipe::View view[abi::kPipeMaxViewports];
    uint32_t views = 1;
    uint32_t fb_width = 1, fb_height = 1, samples = 1, layers = 1;
    gpu::pipe::Multisample ms;
    StageBind stage[gpu::pipe::kGfxStages];
    const StageBind* gs_stage = nullptr;  // with gs
    const TessBind* tess_stage = nullptr; // with tcs and tes
    HwVb vb[gpu::pipe::kMaxVertexBuffers];
    HwElem elem[gpu::pipe::kMaxAttribs];  // by VS input location
    bool elem_valid[gpu::pipe::kMaxAttribs] = {};
    uint32_t elem_const[gpu::pipe::kMaxAttribs][4] = {}; // locations without a bound attribute
    HwVb edge;                            // polygon edge flag bytes
    bool edge_flags = false;
    gpu::pipe::StreamOut so;              // addr of its buffers in so_addr
    uint64_t so_addr[abi::kPipeMaxStreamBuffers] = {};
    uint64_t so_offset[abi::kPipeMaxStreamBuffers] = {}; // GPU address of the dword that keeps the write position
    uint64_t so_count = 0;                // HwCaps::gs_streams: where the written primitives are counted, see StreamPos
    uint32_t so_first = 0;                // and the first vertex written
    uint64_t ib_addr = 0;
    uint32_t ib_size = 0, ib_bytes = 0;
    bool ib_restart = false;
    uint32_t restart_index = 0;
    gpu::pipe::Draw draw;
    const DrawPart* part = nullptr; // of it, drawn one by one
    uint32_t parts = 0;
    struct {
        uint64_t begin = 0, end = 0; // GPU addresses of the value before and after the draw, 0: not stored, not counted
    } count[kCountKinds];
    bool statistics = false;              // StatisticsEnable of the stages: PS invocations show that a long draw goes on
};

// A dispatch: program, resources and workgroup counts
struct ComputeSetup {
    const HwShader* cs = nullptr;
    StageBind stage;
    uint32_t groups[3] = {};
    uint64_t indirect = 0;         // GPU address of the counts when set
    uint64_t count = 0;            // and where its invocations before and after it are stored, 0: not counted
    uint32_t local_size[3] = {1, 1, 1}, shared_bytes = 0;
};

struct HwQuery {
    gpu::Vec<QuerySlot> pend; // ended intervals not summed yet
    QuerySlot open;
    bool active = false, counted = false; // counted: a draw stored the begin value
    bool timer = false;                   // kTimeElapsed: timestamps instead of sample counts
    bool fence = false;                   // kFence: only the completion
    bool stamp = false;                   // kTimestamp: the end value alone, near the clock's value expected
    uint64_t expected = 0;
    uint8_t kind = kNoCount;              // CountKind of draws and dispatches
    uint32_t end_seqno = 0; // last work before the end: results become available in submission order
    uint32_t blt_seqno = 0; // of the blitter, for fences
    uint32_t since = 0, blt_since = 0; // resets of both engines when the query was made, a fence begun
    uint64_t total = 0;
};

// Driver copy of a gpu::pipe surface in a layout the 3D pipeline needs: Intel mip layout textures, Y-tiled depth
// and tiled stencil (the hardware keeps the two apart, gpu::pipe packs them in kZ24UnormS8Uint).
enum class ShadowKind : uint8_t { kTexture, kDepth, kStencil, kColor };
struct Shadow {
    gpu::pipe::Mem src;       // linear source range in the pool
    gpu::pipe::PipeFmt fmt = gpu::pipe::PipeFmt::kNone;
    uint32_t width = 0, height = 0, depth = 1, levels = 1, dim = 2, serial = 0;
    uint32_t src_pitch = 0;   // linear row pitch (all but textures)
    uint32_t layers = 1, qpitch = 0; // targets with several layers: rows from one to the next in the shadow
    uint64_t layer_stride = 0;       // and bytes in the linear texels
    Mem mem;                  // shadow storage (GPU only)
    uint32_t pitch = 0;
    ShadowKind kind = ShadowKind::kTexture;
    bool w_tiled = false;
    bool linear = false; // layers of pixels above HwCaps::max_tiled_bytes
    bool src_valid = true;    // the linear source holds the current data
    bool scanout = false, detached = false; // display still owns the tiles after the source goes away
    bool shadow_valid = false;
    uint32_t last_use = 0;    // draw serial, for eviction
    uint32_t small_reads = 0; // since the last write (colour)
};

// Entry sizes the URB is divided by, in rows of 512 bits or 4 VUE slots, the same for all draws of a batch
struct UrbRows {
    uint32_t vs = 8, hs = 0, ds = 0, gs = 0; // 0: without the stage
    bool holds(const UrbRows& r) const { return vs >= r.vs && hs >= r.hs && ds >= r.ds && gs >= r.gs; }
};
inline constexpr uint32_t kMaxGsRows = 512; // of geometry and control shaders
// kScratchShared: Gfx6
enum ScratchStage : uint32_t { kScratchVs, kScratchFs, kScratchGs, kScratchHs, kScratchDs, kScratchCs, kScratchShared, kScratchStages };
inline constexpr uint32_t kCsThreads = 112 * 6; // per dual subslice (Mesa intel_device_info.c)

// Consecutive draws into the same targets share a batch that is submitted when anything else needs the engine.
// Small writes to memory the open draws do not touch run before them, from a batch of their own.
struct OpenDraws {
    struct Range {
        uint64_t start, end; // GPU addresses
    };
    Batch writes, draws;
    bool open = false;
    uint32_t nrt = 0, samples = 1, fb_width = 0, fb_height = 0;
    UrbRows urb;
    HwSurf rt[gpu::pipe::kMaxTargets], depth, stencil;
    bool has_depth = false, has_stencil = false;
    bool depth_written = false, stencil_written = false; // else the draws only test them
    gpu::Vec<Range> reads;   // textures and buffers
    gpu::Vec<Range> stores;  // stream output, storage buffers and images written
};

// What is right about a level and layer of a depth buffer with a hierarchical buffer. Others than depth tests read kInvalid
// and kResolved as they are.
enum class HizState : uint8_t {
    kInvalid,    // depth: the hierarchical buffer is set up before the next depth test
    kResolved,   // both, each on its own
    kCompressed, // only both together, also with cleared blocks
    kClear,      // the same, every texel has the clear value
};
struct HizImage {
    gpu::pipe::Texture tex;
    uint32_t layers = 1;
    float clear = 0.0f;
    bool combined = false;    // not used until the next clear: stencil is in the depth buffer, see zs_combine()
    gpu::Vec<HizState> state; // layers of level 0, of level 1, ...
};

struct Render {
    OpenDraws od;
    Mem arena;                // batch chunks (CPU-visible, GGTT mapped)
    uint64_t arena_head = 0;
    struct Pending {
        uint64_t start, end;
        uint32_t seqno;
    };
    gpu::Vec<Pending> pending; // in submission and arena order, entries before pending_first are done
    size_t pending_first = 0;
    gpu::Vec<KernelChunk*> kernels; // instruction memory, grows by chunks
    ShaderCache shaders;            // those of the pipe hooks
    gpu::Vec<Shadow*> shadows;
    uint64_t shadows_made = 0, shadow_bytes = 0; // since the start: copies of surfaces, bytes converted to and from them
    uint64_t stencil_copies = 0, stencil_bytes = 0; // and those of W tiles for the sampler
    uint64_t shader_tests = 0; // draws with S::FragmentTests
    gpu::Vec<HizImage*> hiz;
    uint32_t hiz_resets = 0;        // of the engine when their states were right
    bool use_hiz = true;            // `set hiz 0`
    bool line_quads = true;         // `set line_quads 0`: smooth lines as the hardware has them
    uint32_t serial = 0;
    HwShader* empty_fs = nullptr; // bound when the pipe state has no fragment shader
    HwShader *rect_vs = nullptr, *rect_sample = nullptr, *rect_fetch = nullptr, *rect_const = nullptr,
             *rect_mono = nullptr, *rect_nearest = nullptr;
    Mem staging;                  // linear memory of reads and moves of native surfaces, grown on demand
    Mem indices;                  // of indices_rewrite(), grown on demand
    Mem loan[gpu::pipe::kMaxTargets + 1]; // targets of borrow(), grown on demand
    HwShader* rect_zs[4] = {};       // + 1: between W tiles, + 2: scaled; all but the first created on first use
    HwShader* rect_depth[2] = {};    // depth from a fetched or filtered texel, created on first use
    HwShader* rect_w[2] = {};        // texel copies from and to W tiles, created on first use
    struct CopyFs {
        uint32_t key;
        HwShader* fs;
    };
    gpu::Vec<CopyFs> rect_swizzled;  // rect_fetch, rect_w and rect_zs with channel selects, without HwCaps::surface_swizzle
    HwShader* rect_resolve[4] = {}; // by log2(samples) - 1, created on first use
    Mem scratch[kScratchStages];  // shader scratch memory, grown on demand
    uint32_t scratch_thread[kScratchStages] = {}; // bytes per thread, a power of two
    HwQuery* query[kNoCount] = {}; // open intervals, by CountKind
    struct StreamPos {
        uint64_t start, end; // of the stream buffer
        QuerySlot pos;
        uint32_t first = 0;  // HwCaps::gs_streams: of the first buffer, pos counts the primitives of the last draw from here on
    };
    gpu::Vec<StreamPos> stream_pos; // where draws that append to stream buffers go on, these do not overlap
    uint32_t clock_hz = 0;        // timestamp frequency
    uint64_t clock_ticks = 0, clock_cpu_us = 0; // a timestamp extended to 64 bits and the CPU time it belongs to
    gpu::Vec<QuerySlot> qfree;
    int8_t d16 = -1;              // D16 workaround registers as last programmed (-1 unknown)
    bool ok = false;
};

// render.cc
bool render_init(Device& d);
void render_hook(Device& d);
bool render_submit(Device& d, Batch& b);     // after the open draws
bool draws_submit(Device& d);                // closes the open draws
bool render_idle(Device& d);
void cpu_write(volatile uint8_t* p, const uint8_t* s, uint32_t bytes); // in the widest accesses
bool gpu_idle(Device& d);                    // both engines idle
bool engine_order(Device& d, Engine& next);  // waits for the other engine before work on `next`

HwShader* shader_create(Device& d, const gpu::shader::Module& ir, const eu::CgOptions& o);
void shader_destroy(HwShader* s); // the GPU must be done with it
bool shaders_trim(Device& d, size_t bytes); // frees unused shaders of the cache until they hold no more; false: nothing freed

// render_state.cc: full pipeline state and the draw command of one DrawSetup
// next: follows another draw into the same targets in this batch, the state they share is kept
bool emit_draw(Device& d, Batch& b, const DrawSetup& s, bool next = false, const UrbRows& rows = {});
void emit_finish(Device& d, Batch& b); // ends a batch of draws
bool scratch_ready(Device& d, const DrawSetup& s);
bool scratch_grow(Device& d, ScratchStage stage, uint32_t need);
// Stores rows of dwords at a GPU address after all earlier work; va, pitch and row are multiples of 4
// (first: the batch is empty).
bool emit_store(Device& d, Batch& b, uint64_t va, uint64_t pitch, const void* data, uint32_t row, uint32_t rows, bool first = true);
inline constexpr uint32_t kMaxTexelBuffer = 1u << 27; // elements, 10 + 14 + 7 bits of depth, height and width
inline constexpr uint32_t kSurftype1D = 0, kSurftype2D = 1, kSurftype3D = 2, kSurftypeCube = 3, kSurftypeBuffer = 4,
                          kSurftypeNull = 7;
inline constexpr float kMinPointSize = 1.0f, kMaxPointSize = 255.875f, kMaxLineWidth = 7.9921875f;

// render_compute.cc: the commands of one dispatch, a batch of their own
bool emit_compute(Device& d, Batch& b, const ComputeSetup& s);

// render_fmt.cc
inline constexpr uint32_t kNoSurfaceFormat = 0xffff;
uint32_t fmt_tex(gpu::pipe::PipeFmt f);
uint32_t fmt_tex_bytes(uint32_t surface); // of an element (block) of a SURFACE_FORMAT fmt_tex() returns, 0: unknown
uint32_t fmt_vtx(gpu::pipe::PipeFmt f);
bool fmt_render(gpu::pipe::PipeFmt f);
bool fmt_filter(gpu::pipe::PipeFmt f);
uint32_t fmt_uint_alias(uint32_t bytes);
bool fmt_image(gpu::pipe::PipeFmt f, bool raw, eu::ImageAccess& a, uint32_t& surface);
uint32_t fmt_caps(const HwCaps& hw, gpu::pipe::PipeFmt f); // abi::kFmtCap* of the pipe_fmt_caps hook

// One level of a linear image as compute shaders address it: texel (x, y, z) at (z * height + y) * row + x from offset on
struct ImageLevel {
    uint64_t offset = 0, texels = 0; // bytes from the start of the texture; up to the end of the last row
    uint32_t width = 0, height = 0, depth = 0, row = 0;
};
bool image_level(const Device& d, const gpu::pipe::Image& im, ImageLevel& l);

// layout.cc of each driver: where the hardware expects the levels and layers of linear textures and tiled targets
struct TexLayout {
    uint32_t pitch = 0;    // bytes
    uint32_t qpitch = 0;   // element rows between array slices (1D on Gen9 and later: elements)
    uint64_t bytes = 0;
    bool mip_rows = false; // HwSurf::mip_rows
    uint8_t halign = 4, valign = 4;
    bool tiled = false;    // Y tiles, or
    bool tiled_x = false;  // X tiles as well, or
    bool w_tiled = false;  // W tiles as well: the pitch counts two rows
    bool volume = false;   // 3D levels are not laid out like arrays (HwSurf::volume)
};
struct TexImage {
    uint64_t offset = 0;
    uint32_t pitch = 0;
};
TexLayout tex_layout(const Device& d, const gpu::pipe::Texture& t);
TexImage tex_image(const Device& d, const gpu::pipe::Texture& t, const TexLayout& y, uint32_t level, uint32_t slice);
// HwCaps::native_layout: colour, depth or stencil of a texture with elements of that size. bytes 0: not possible
TexLayout native_layout(const Device& d, const gpu::pipe::Texture& t, ShadowKind kind, uint32_t bytes);
struct TexPos {
    uint32_t x = 0, y = 0; // elements, element rows of the whole layout
};
TexPos native_pos(const Device& d, const gpu::pipe::Texture& t, const TexLayout& y, uint32_t level, uint32_t slice);
uint32_t target_rows(const Device& d, ShadowKind kind, uint32_t height); // between the layers of a tiled target
HwSurf layer_of(HwSurf s, uint32_t layer);              // one layer of a render target with several

inline bool is_1d(const gpu::pipe::Texture& t) {
    return t.target == abi::PipeTexTarget::k1D || t.target == abi::PipeTexTarget::k1DArray;
}
inline uint32_t layer_count(const gpu::pipe::Texture& t) {
    return t.target == abi::PipeTexTarget::k3D || !t.depth ? 1 : t.depth;
}
inline uint32_t minify(uint32_t v, uint32_t l) { return v >> l ? v >> l : 1; }

// Ordered store of a few dword rows at a GPU address with the writes ahead of the open draws; false: too much or unaligned
bool open_store(Device& d, uint64_t va, uint64_t pitch, const void* data, uint32_t row, uint32_t rows);

// render_shadow.cc: Y-tiled colour / depth / stencil and Intel mip layout copies of linear gpu::pipe surfaces
bool depth_supported(Device& d, const gpu::pipe::Surface& zs);
uint8_t channel_select(uint8_t swizzle); // of a pipe texture, as in HwSurf::swizzle
uint8_t channel_select(const Device& d, const gpu::pipe::Texture& t, uint32_t c); // also where its stencil is
bool gather_surface(HwSurf& s); // Gfx7 and Gfx7.5: changes the surface of a texture to what gather4 needs; false: nothing to change
Mem driver_alloc(Device& d, uint64_t bytes, bool cpu_visible = false);
bool tex_supported(Device& d, const gpu::pipe::Texture& t);
bool has_stencil(const gpu::pipe::Surface& zs);
// One aspect of a surface format: its 3DSTATE_DEPTH_BUFFER format, the UINT view of the tiled texels, and how the packed
// linear texels hold it (UINT view, channels, channel read for the tiled red).
struct Aspect {
    uint32_t hw = 0, bytes = 0, view = 0, linear = 0;
    uint8_t mask = 0xf, channel = 0;
};
bool aspect(gpu::pipe::PipeFmt f, ShadowKind kind, Aspect& o);
// As the tiled buffers of d have it; mask covers all they hold
bool target_aspect(gpu::pipe::PipeFmt f, ShadowKind kind, bool combined, Aspect& o);
// Depth or stencil buffer of zs for a draw. write: the draw updates it; discard: it overwrites every texel.
bool zs_target(Device& d, const gpu::pipe::Surface& zs, ShadowKind kind, bool write, bool discard, HwSurf& out);
bool depth_clear(Device& d, const gpu::pipe::Surface& zs, const gpu::pipe::Rect& r, bool depth, float z,
                 uint8_t stencil_mask, uint8_t stencil);
bool tex_surface(Device& d, const gpu::pipe::Texture& t, HwSurf& out);
HwSurf rt_surf(const Device& d, const gpu::pipe::Surface& s); // linear view
// Colour surface for a write: its Y-tiled copy from a write that overwrites every texel (discard) until something needs
// the linear texels.
bool color_target(Device& d, const gpu::pipe::Surface& s, bool discard, HwSurf& out);
// Colour surface for a read: the Y-tiled copy while it is current
bool color_source(Device& d, const gpu::pipe::Surface& s, HwSurf& out);
// render_pipe.cc: the same for buffers in the driver's layout as well (Surface::tiling), which are used as they are
bool draw_target(Device& d, const gpu::pipe::Surface& s, bool discard, HwSurf& out);
bool read_source(Device& d, const gpu::pipe::Surface& s, HwSurf& out);
// Y-tiled copy that is newer than the linear surface at vram; null if the linear texels are current
Shadow* tiled_newer(Device& d, uint64_t vram, uint32_t pitch, uint32_t bytes);
bool vram_reclaim(Device& d); // gives a surface copy's memory back to gpu-srv
void shadows_free(Device& d, const gpu::pipe::Mem& m);                // the linear range no longer exists
void shadows_gpu_wrote(Device& d, const gpu::pipe::Mem& m);           // linear range written by the GPU
// A target that is a shadow has the newest texels, also after the draw sampled them from the linear range
void shadow_drawn(Device& d, const HwSurf& target);
void stencil_wrote(Device& d, const gpu::pipe::Mem& m);               // in the driver's layout, also by draws
bool before_gpu_read(Device& d, const gpu::pipe::Mem& m, bool scanout = false);             // linear range read by the GPU next
bool before_gpu_write(Device& d, const gpu::pipe::Mem& m);            // ... written next (partially)
bool before_cpu_access(Device& d, const gpu::pipe::Mem& m, bool write);
bool shadows_to_linear(Device& d);                                    // every linear copy current

// render_index.cc: draws without HwCaps::any_restart or edge_quads
struct IndexList {
    uint64_t addr = 0; // indices of 32 bits in Render::indices until the next list
    bool cut = false;  // at ~0
    gpu::pipe::Draw draw; // all of them, drawn in parts: several only for polygons
    gpu::Vec<DrawPart> draws;
};
bool indices_native(const Device& d, const gpu::pipe::State& st, const gpu::pipe::Draw& dr);
bool indices_rewrite(Device& d, const gpu::pipe::State& st, const gpu::pipe::Draw& dr, IndexList& out);

// render_native.cc: single-sampled textures and depth buffers in the driver's layout (FbDev::pipe_tex_size, pipe_zs_size)
inline bool is_native(const gpu::pipe::Texture& t) { return (t.driver_layout || t.driver_zs) && t.samples <= 1; }
inline bool is_native(const gpu::pipe::Surface& s) { return (s.driver_zs || (!s.pitch && s.tex_width)) && s.samples <= 1; }
// May texels of one be those of the other? Levels and layers of a native texture are apart.
inline bool same_image(const gpu::pipe::Surface& a, const gpu::pipe::Surface& b) {
    return a.mem.vram == b.mem.vram && (!is_native(a) || (a.level == b.level && a.layer < b.layer + b.layers && b.layer < a.layer + a.layers));
}
uint64_t native_size(const Device& d, const gpu::pipe::Texture& t); // 0: linear
gpu::pipe::Texture native_texture(const gpu::pipe::Surface& s); // all of the texture that s is an image of
// Depth and stencil are in one buffer: always, or since zs_combine()
bool zs_combined(const Device& d, const gpu::pipe::Texture& t);
bool zs_combined(const Device& d, const gpu::pipe::Surface& s);
bool zs_combine(Device& d, const gpu::pipe::Surface& s); // moves stencil into the depth buffer, until hiz_clear() of both
// Stencil can only be bound with hierarchical depth
inline bool zs_tied(const Device& d, const gpu::pipe::Surface& s) { return hw_caps(d).zs_apart && has_stencil(s) && !zs_combined(d, s); }
bool native_tex_surface(const Device& d, const gpu::pipe::Texture& t, HwSurf& out); // completes tex_surface()
// The sampler reads no W tiles: a copy of the stencil in Y tiles at gtt, which takes r8_bytes(), and its surface for tex_surface()
uint64_t native_r8_bytes(const Device& d, const gpu::pipe::Texture& t);
bool native_r8_copy(Device& d, const gpu::pipe::Texture& t, uint64_t gtt);
bool native_r8_surface(const Device& d, const gpu::pipe::Texture& t, uint64_t gtt, HwSurf& out);
// Level and layers of s as render target, depth or stencil buffer, or for reads of that level
// single: as one surface where HwCaps::level_targets is not set
bool native_surface(const Device& d, const gpu::pipe::Surface& s, ShadowKind kind, HwSurf& out, bool single = true);
bool native_source(const Device& d, const gpu::pipe::Surface& s, HwSurf& out); // colour to sample: a slice of a 3D texture is 2D
bool native_image(const Device& d, const gpu::pipe::Image& im, HwSurf& out); // for typed messages, without a format
bool native_write(Device& d, const gpu::pipe::Texture& t, uint32_t level, uint32_t slice, const gpu::pipe::Rect& r, const void* data);
bool native_read(Device& d, const gpu::pipe::Texture& t, uint32_t level, uint32_t slice, const gpu::pipe::Rect& r, void* data);
// FbDev::pipe_tex_copy
bool native_copy(Device& d, const gpu::pipe::Texture& t, uint32_t level, uint32_t slice, const gpu::pipe::Rect& r, uint32_t aspect,
                 uint64_t vram, uint32_t pitch, bool to_mem);
bool native_hiz(const Device& d, const gpu::pipe::Texture& t, uint32_t level, HwSurf& s); // s.hiz of that level; false: it has none
bool staging(Device& d, uint64_t bytes); // Render::staging has that size
bool index_memory(Device& d, uint64_t bytes); // and Render::indices
// A copy of a target as a surface of that size without other levels, for draws that cannot have it where it is; stencil is with
// depth. Render::loan[slot] has it. The second one writes it back after the draw.
struct TargetSize {
    uint32_t w = 0, h = 0, layers = 1;
};
inline constexpr uint32_t kLoanZs = 1u << gpu::pipe::kMaxTargets;
bool borrow(Device& d, const gpu::pipe::Surface& of, const TargetSize& size, uint32_t slot, HwSurf& out);
bool give_back(Device& d, const gpu::pipe::Surface& to, const HwSurf& loan);
bool native_move(Device& d, const gpu::pipe::Surface& dst, const gpu::pipe::Rect& dr, const gpu::pipe::Surface& src,
                 const gpu::pipe::Rect& sr, uint32_t aspect); // copy within an image; aspect: 0 or abi::kPipeCopy*

// render_hiz.cc: hierarchical depth of textures and depth buffers in the driver's layout, also with samples
void hiz_free(Device& d, const gpu::pipe::Mem& m);
bool hiz_combined(const Device& d, const gpu::pipe::Texture& t); // HizImage::combined
bool hiz_combine(Device& d, const gpu::pipe::Texture& t);
// Before anything but a depth test reads or writes these images as they are in memory. whole: all texels are written.
bool hiz_access(Device& d, const gpu::pipe::Texture& t, uint32_t level, uint32_t levels, uint32_t layer, uint32_t layers, bool write, bool whole);
// Before depth tests: zs, with depth.hiz if it can be used. allowed: by the draw
bool hiz_draw(Device& d, const gpu::pipe::Surface& zs, HwSurf& depth, bool allowed = true);
void hiz_wrote(Device& d, const gpu::pipe::Surface& zs);                // after a draw with depth.hiz that writes depth
bool hiz_clear(Device& d, const gpu::pipe::Surface& zs, float z, const uint8_t* stencil); // the whole image; false: not this way
bool render_set(Device& d, const char* key, size_t len, uint32_t value); // FbDev::hw_set
// Of each driver. The buffer is behind the planes of the texture, aligned to 4 KiB.
enum class HizOp : uint8_t {
    kClear,     // the whole level gets the clear value
    kResolve,   // depth gets what only the hierarchical buffer has
    kAmbiguate, // the hierarchical buffer gets values that are right for any depth
};
uint64_t hiz_size(const Device& d, const gpu::pipe::Texture& t); // 0: the texture has none
inline uint64_t hiz_start(uint64_t bytes) { return (bytes + 4095) & ~uint64_t{4095}; }
bool hiz_place(const Device& d, const gpu::pipe::Texture& t, uint32_t level, HizSurf& out); // addr: offset in the buffer
// On one layer of depth, with everything around it. stencil: cleared to value as well; first: the batch is empty
bool emit_hiz(Device& d, Batch& b, const HwSurf& depth, HizOp op, const HwSurf* stencil, uint8_t value, bool first);

// render_ms.cc: multisampled surfaces, which only exist in the driver's layout
uint64_t ms_tex_size(const Device& d, const gpu::pipe::Texture& t); // 0: not multisampled or unsupported
uint64_t ms_plane_bytes(const Device& d, const gpu::pipe::Texture& t); // without the hierarchical depth
bool ms_tex_surface(const Device& d, const gpu::pipe::Texture& t, HwSurf& out); // completes tex_surface()
uint64_t ms_r8_bytes(const Device& d, const gpu::pipe::Texture& t); // as native_r8_bytes() and so on
bool ms_r8_copy(Device& d, const gpu::pipe::Texture& t, uint64_t gtt);
bool ms_r8_surface(const Device& d, const gpu::pipe::Texture& t, uint64_t gtt, HwSurf& out);
bool ms_target(const Device& d, const gpu::pipe::Surface& s, ShadowKind kind, HwSurf& out);
bool ms_clear_color(Device& d, const gpu::pipe::Surface& s, const gpu::pipe::Rect& r, const uint32_t c[4], uint8_t mask);
bool blit_region(Device& d, const gpu::pipe::Surface& dst, const gpu::pipe::Surface& src, const gpu::pipe::Blit& b);

// rcs.cc of each driver: the clock of the timestamps
uint32_t clock_hz(Device& d);                // 0: unknown
bool clock_read(Device& d, uint64_t& ticks); // valid bits as in stored timestamps

// render_query.cc
void query_hook(Device& d);
void fence_hook(Device& d); // gpu-srv releases memory and shaders later instead of waiting
void work_hook(Device& d); // what gpu-srv needs to tell clients about lost work
uint32_t stat_register(uint32_t kind); // the same from Gen6 to Gen12, for kCountStats to kCountDispatched
bool query_cut(Device& d, HwQuery& h);   // ends the interval of a counting query at its last draw, the next one begins another
bool slot_alloc(Device& d, QuerySlot& s); // 16 bytes of GPU and CPU visible memory, returned to Render::qfree
void timestamp(Device& d, Batch& b, uint64_t addr); // render_state.cc: stores the time the commands before it completed

// render_rect.cc: internal rectangle draws
struct CopyRect {
    HwSurf dst, src;     // single-level 2D views
    uint32_t w = 0, h = 0, dx = 0, dy = 0, sx = 0, sy = 0;
    uint8_t mask = 0xf;  // destination channels written
};
bool rect_init(Device& d);
bool rect_clear_color(Device& d, const HwSurf& dst, const gpu::pipe::Rect& r, const uint32_t c[4], uint8_t mask);
// Depth and stencil written by a draw, all samples; the stencil is kept where smask is 0
// write: depth, otherwise it is only bound
bool rect_clear_zs(Device& d, const HwSurf* depth, float z, const HwSurf* stencil, uint8_t smask, uint8_t v,
                   const gpu::pipe::Rect& r, bool write = true);
// Rows of packed bytes into linear memory at a GPU address; data stays valid until the call returns
bool rect_upload(Device& d, uint64_t va, uint64_t pitch, const uint8_t* data, uint32_t row, uint32_t rows);
// bulk: what local sources hold
bool rect_copies(Device& d, const CopyRect* c, uint32_t n, const void* bulk = nullptr, uint32_t bulk_bytes = 0);
bool rect_blit(Device& d, const HwSurf& dst, const gpu::pipe::Rect& dr, const HwSurf& src, const gpu::pipe::Rect& sr,
               abi::PipeFilter f, bool integer, bool mirror_x, bool mirror_y);
// The pixels dr of the blit b, which read inside the source. depth: into a depth buffer, from a float or UNORM view
bool rect_blit(Device& d, const HwSurf& dst, const gpu::pipe::Rect& dr, const HwSurf& src, const gpu::pipe::Blit& b,
               abi::PipeFilter f, bool integer, bool depth = false);
// Average of the samples of src (filterable format): planes of a single-level array, or HwCaps::ms_blocks. A mirrored axis runs
// from sr's far edge
bool rect_resolve(Device& d, const HwSurf& dst, const gpu::pipe::Rect& dr, const HwSurf& src, uint32_t samples,
                  const gpu::pipe::Rect& sr, bool mirror_x, bool mirror_y);
// Copy of one depth or stencil aspect between UINT views whose texels hold 2^dl x 2^dl2 (source: sl) samples a pixel,
// interleaved in 2x2 pixel blocks
struct ZsCopy {
    HwSurf dst, src;
    gpu::pipe::Rect r;            // destination pixels
    uint32_t dl[2] = {}, sl[2] = {};
    int32_t scale[2] = {1, 1}, offset[2] = {}; // source pixel = scale * destination pixel + offset, scale 1 or -1
    bool scaled = false;
    gpu::pipe::BlitSteps steps[2]; // and this when scaled
    uint8_t mask = 0xf;
};
bool rect_copy_zs(Device& d, const ZsCopy& c);
bool rect_mono(Device& d, const HwSurf& dst, const gpu::pipe::Rect& r, uint32_t fg, uint32_t bg, const uint8_t* bits);

// blt.cc
bool blt_copy_linear(Device& d, uint64_t dst, uint64_t src, uint64_t bytes);
struct BltSurf {
    uint64_t addr = 0; // GPU address
    uint32_t pitch = 0;
    bool tiled_y = false;
};
// Unscaled copy of w x h elements of 1 to 16 bytes; false also for overlapping parts of the same rows
bool blt_copy(Device& d, uint32_t bytes, const BltSurf& dst, uint32_t dx, uint32_t dy, const BltSurf& src, uint32_t sx,
              uint32_t sy, uint32_t w, uint32_t h);
bool blt_fill(Device& d, uint32_t bytes, const BltSurf& dst, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t pixel);
bool blt_blit(Device& d, const gpu::pipe::Surface& ds, const gpu::pipe::Rect& dr, const gpu::pipe::Surface& ss,
              const gpu::pipe::Rect& sr);

} // namespace fb::INTEL_NS
