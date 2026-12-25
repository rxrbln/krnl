// AMD Radeon HD 2000-4000 (R600/R700, TeraScale 1): device state of the driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/drm.h"
#include "core/pipe.h"
#include "core/vec.h"
#include "drivers/common/gpu_util.h"
#include "drivers/common/pm4.h"
#include "drivers/common/tnl.h"
#include "drivers/fb_drv.h"
#include "isa.h"
#include "drivers/amd-r600/mmio.h"
#include "regs.h"
#include "surface.h"

// BAR0 is the VRAM aperture, BAR2 the 64 KiB of registers. All memory the GPU reads or writes is in VRAM: the ring,
// its read pointer and fences, shaders, vertices and staging rows. The CPU never addresses tiled memory.
namespace fb::r600 {

enum class Family : uint8_t { kR600, kRv610, kRv630, kRv670, kRv620, kRv635, kRs780, kRs880, kRv770, kRv730, kRv710,
                              kRv740 };
inline bool is_r700(Family f) { return f >= Family::kRv770; }
// RV6xx parts that need SURFACE_BASE_UPDATE after a surface base write (3D programming guide 5.3.3.9)
inline bool needs_base_update(Family f) { return f != Family::kR600 && !is_r700(f); }

// Per-family limits of Linux radeon r600.c:2005 r600_gpu_init and rv770.c:1192 rv770_gpu_init
struct Config {
    uint8_t pipes, tile_pipes, simds, backends;
    uint16_t gprs, threads, stack, contexts, gs_threads;
    uint16_t sx_export, sx_pos, sx_smx;
    uint8_t cf_insts, sx_sets;
    uint16_t sc_prim, sc_hiz, sc_earlyz;
};
const Config& config(Family f);
const char* chip_name(Family f);
const char* fw_name(Family f); // radeon/<name>_pfp.bin and _me.bin
bool family_of(uint16_t device, Family& f);

// Display registers (AVIVO)
constexpr uintptr_t kRegVgaRenderControl = 0x0300, kRegD1VgaControl = 0x0330;
constexpr uintptr_t kRegP1PllCntl = 0x0400, kRegP1PllFbDiv = 0x0418, kRegP1PllRefDiv = 0x041c,
                    kRegP1PllPostDiv = 0x0420;
constexpr uintptr_t kRegD1CrtcControl = 0x6080, kRegD1CrtcUpdateLock = 0x60e0;
constexpr uintptr_t kRegD1ModeDesktopSize = 0x6530, kRegD1ModeViewportStart = 0x6580,
                    kRegD1ModeViewportSize = 0x6584;

// The driver's own VRAM at the top of the mapped aperture
constexpr uint32_t kRingWords = 16384;                // 64 KiB of PM4
constexpr uint32_t kAreaRing = 0, kAreaWb = 64 << 10;  // write-back page: read pointer, fence, scratch
constexpr uint32_t kWbRptr = 0, kWbFence = 64, kWbScratch = 256;
constexpr uint32_t kAreaShaders = 68 << 10, kShaderBytes = 60 << 10;
constexpr uint32_t kAreaCursor = 128 << 10;            // 64x64 ARGB
constexpr uint32_t kAreaVertices = 144 << 10, kVertexBytes = 1 << 20;
constexpr uint32_t kAreaBytes = kAreaVertices + kVertexBytes;

// A colour buffer of the CB or a texture level of the TEX unit
struct Image {
    uint64_t off = 0;               // VRAM offset of the level and layer
    uint32_t width = 0, height = 0; // in elements
    uint32_t pitch = 0;             // elements per row
    uint32_t bpe = 4;               // bytes per element
    uint32_t rows = 0;              // padded height
    reg::ArrayMode mode = reg::kLinearAligned;
    uint32_t format = reg::kFmt8_8_8_8;
    uint32_t number = reg::kNumUnorm;
    uint32_t swap = 0;                                                  // CB COMP_SWAP
    uint8_t sel[4] = {reg::kSelX, reg::kSelY, reg::kSelZ, reg::kSelW}; // TEX DST_SEL of the format
    // Sampling: SQ_TEX_RESOURCE DIM, TILE_TYPE (1: depth), layers or depth, levels from mip_off on
    uint8_t dim = 1, tile_type = 0;
    uint32_t depth = 1;
    uint8_t base_level = 0, last_level = 0;
    uint64_t mip_off = 0;
    // multisampled colour: CMASK and FMASK offsets, CB_COLOR*_MASK
    uint32_t samples = 1, mask_word = 0, cmask_bytes = 0;
    uint64_t fmask = 0, cmask = 0;
    // layered render targets: CB/DB_*_VIEW, slices from off (slice 0 of the level)
    uint32_t view = 0, slices = 1;
    uint64_t bytes() const { return uint64_t{pitch} * rows * bpe * samples * slices; }
};

// Program-relevant fixed-function state; compared bytewise, so made with its padding zero
enum : uint8_t { kCoord2d, kCoord1d, kCoord3d, kCoordCube, kCoordRect };
struct FixedKey {
    uint8_t units, unnormalized; // masks of units
    uint8_t coord[abi::kPipeFixedUnits];
    bool sum, fog;
    abi::PipeTexEnv env[abi::kPipeFixedUnits]; // constants zero
    FixedKey() { __builtin_memset(this, 0, sizeof(*this)); }
};
struct FixedVs {
    uint32_t mask = 0, off = 0;
    uint8_t gprs = 0;
};
struct FixedPs {
    FixedKey key;
    uint32_t off = 0;
    uint8_t gprs = 0;
};

struct Retired {
    uint64_t off, bytes;
    uint32_t seq;
};

// Colour copy of a Z24S8 or Z32F_S8X24 texture for sampling, laid out like it: the texture unit reads them only from
// COLOR_8_24 / COLOR_X24_8_32_FLOAT tiles (UNVERIFIED in AMD documents; Mesa r600_texture.c:985 samples only Z16/Z32F in place)
struct ZsCopy {
    uint64_t tex = 0, tex_bytes = 0; // the depth texture
    uint64_t off = 0;                // the copy, tex_bytes long
    uint32_t width = 0, height = 0, depth = 0, levels = 0;
    bool dirty = true;               // the DB wrote the texture after the last copy
};

// 32 bytes of VRAM the CP writes: query samples or the filled size of a stream buffer
struct QSlot {
    uint64_t off = 0;
    uint32_t seq = 0; // the fence after the last write
};
// Where the next vertex goes in the stream buffer starting at `start`: the filled size the CP stores at `slot`
struct SoPos {
    uint64_t start = 0, end = 0, slot = 0;
    uint32_t use = 0;
};

struct R600Dev {
    FbDev base{};
    uintptr_t mmio = 0;
    volatile uint8_t* vram = nullptr; // CPU mapping of VRAM offset 0
    abi::IoRing* io = nullptr;
    Family family = Family::kR600;
    uint16_t device_id = 0;
    uint64_t vram_mc_base = 0; // GPU address of VRAM offset 0
    Tiling tiling;
    uint32_t qd_pipes = 1; // shader pipes enabled, for the VGT defaults
    uint32_t ta_cntl_aux = 0; // TA_CNTL_AUX of gpu_init without DISABLE_CUBE_WRAP
    uint32_t area = 0; // VRAM offset of the driver's own memory
    uint64_t (*clock_us)(R600Dev* d) = nullptr;

    // Ring and fences
    bool ready = false;
    uint32_t wptr = 0;          // words, committed
    uint32_t seq = 0;           // last fence emitted
    uint32_t vertex_at = 0;     // into the vertex area
    uint32_t vertex_mark = ~0u; // vertex_at where the data of the draw being built starts, ~0u: none
    gpu::Vec<Retired> retired;  // VRAM to give back once its fence passed
    const char* state = "off";
    gpu::Vec<ZsCopy> zs_copies;
    bool zs_direct = false; // r600.zs_direct=1: Z24S8 sampled in its DB tiles, a hardware-run experiment
    gpu::Vec<uint64_t> qpages;  // 4 KiB pages of slots
    gpu::Vec<uint64_t> qfree;
    gpu::Vec<QSlot> qorphans;   // free once their fence passed
    gpu::Vec<SoPos> so_pos;
    uint32_t so_serial = 0;
    struct MsReady {
        uint64_t cmask;  // of a multisampled colour layer whose CMASK is initialized
        bool compressed; // drawn since the last SPECIAL_EXPAND_SAMPLES
    };
    gpu::Vec<MsReady> ms_ready;
    struct StippleTex { // polygon stipple textures (prim_aa stipple_texels), one per pattern for the driver's life
        uint32_t rows[32];
        uint64_t off;
    };
    gpu::Vec<StippleTex> stipple_tex;
    uint64_t dummy_mask = 0, dummy_mask_bytes = 0; // CMASK and FMASK of R6xx resolve destinations
    // Geometry shader rings (SQ_ESGS_RING_*, SQ_GSVS_RING_*): VRAM offsets and bytes, none before the first use
    uint64_t esgs_ring = 0, esgs_bytes = 0, gsvs_ring = 0, gsvs_bytes = 0;
    bool rings_set = false; // SQ_*_RING_BASE/SIZE hold the rings
    // SQ_GPR_RESOURCE_MGMT and SQ_STACK_RESOURCE_MGMT of PS, VS, GS, ES: as set, and as gpu_init set them first
    uint16_t sq_gprs[4] = {}, sq_gprs_def[4] = {}, sq_stack[4] = {}, sq_stack_def[4] = {};
    uint8_t sq_temps = 0;
    uint8_t engine_gprs = 1; // most GPRs of an engine program (stack 1)

    // Shaders of the engine in the shader area, after them those of fixed-function state
    uint32_t shader_at = 0, engine_end = 0;
    uint32_t code_epoch = 0; // counts the times the fixed-function programs were dropped for room
    bool new_code = false;   // programs written since the last instruction cache invalidation
    gpu::Vec<FixedVs> fixed_vs;
    gpu::Vec<FixedPs> fixed_ps;
    uint32_t vs_rect = 0, vs_clear = 0, ps_fill = 0, ps_copy_int = 0, ps_mono = 0;
    uint32_t ps_resolve_zs[3] = {}; // a sample of multisampled depth: Z16/Z32F, Z24S8, Z32F_S8X24 (msaa.cc)
    uint8_t ps_resolve_zs_gprs[3] = {};
    uint32_t ps_copy_sample = 0; // ps_copy_int with W from constant 0.x: the sample of a 2D_MSAA source (msaa.cc)
    uint8_t ps_copy_sample_gprs = 0;
    uint8_t vs_rect_gprs = 0, vs_clear_gprs = 0, ps_fill_gprs = 0, ps_copy_int_gprs = 0, ps_mono_gprs = 0;

    // Cursor
    uintptr_t cursor_va = 0;
    uint32_t cursor_vram_off = 0;
    int32_t cur_x = 0, cur_y = 0;
    uint32_t cur_hot_x = 0, cur_hot_y = 0;
    bool cur_visible = false;
};
extern R600Dev g_r600;

inline uint32_t r32(const R600Dev* d, uintptr_t reg) { return r32(d->mmio, reg); }
inline void w32(const R600Dev* d, uintptr_t reg, uint32_t v) { w32(d->mmio, reg, v); }
inline isa::Chip chip(const R600Dev* d) { return is_r700(d->family) ? isa::Chip::kR700 : isa::Chip::kR600; }
inline uint64_t mc(const R600Dev* d, uint64_t off) { return d->vram_mc_base + off; }

// PM4 packets into the ring; post() hands them to the CP
struct Commands {
    R600Dev& d;
    uint32_t count = 0;
    bool invalid = false;

    explicit Commands(R600Dev& dev) : d(dev) {}
    void emit(uint32_t v);
    void packet(uint32_t op, uint32_t words) { emit(pm4_type3(op, words)); }
    void set(uint32_t reg, uint32_t value) { set(reg, &value, 1); }
    void set(uint32_t reg, const uint32_t* v, uint32_t n);
    void resource(uint32_t slot, const uint32_t* words); // 7 words
    void sampler(uint32_t slot, const uint32_t* words);  // 3 words
    // Kcache bank `bank` of the PS or VS (or GS): vec4s constants at GPU address at (256-byte aligned)
    void const_buffer(bool ps, uint32_t bank, uint64_t at, uint32_t vec4s, bool gs = false);
    void sync(uint32_t flags, uint64_t off = 0, uint64_t bytes = 0); // SURFACE_SYNC; bytes 0: everything
    void base_update(uint32_t bits);                                 // SURFACE_BASE_UPDATE of the RV6xx
    bool post();
    uint32_t fence(); // EVENT_WRITE_EOP of a new sequence number and post(); 0 on failure
};

// A split of GPRs and stack entries among PS, VS, GS, ES (SQ_GPR_RESOURCE_MGMT, SQ_STACK_RESOURCE_MGMT)
struct SqSplit {
    uint16_t gprs[4] = {}, stack[4] = {};
    bool change = false;
};

// cp.cc
void delay_us(R600Dev* d, uint32_t us);
// The split for programs of these GPRs and stack entries (PS, VS, GS, ES); false if they do not fit together
bool sq_split(const R600Dev* d, const uint32_t* gprs, const uint32_t* stack, SqSplit& s);
void emit_sq_split(Commands& c, const SqSplit& s); // after all work, when s.change
void sq_split_done(R600Dev* d, const SqSplit& s);  // once the commands of emit_sq_split are posted
bool gpu_init(R600Dev* d);
bool cp_start(R600Dev* d, const uint8_t* pfp, size_t pfp_bytes, const uint8_t* me, size_t me_bytes);
bool fence_passed(R600Dev* d, uint32_t seq);
bool fence_wait(R600Dev* d, uint32_t seq);
void wait_idle(FbDev* self);
uint64_t hw_fence(FbDev* self);
bool hw_fence_passed(FbDev* self, uint64_t token);
void hdp_flush(R600Dev* d);
void retire_later(R600Dev* d, uint64_t off, uint64_t bytes);
void retire(R600Dev* d);

// engine.cc: the 3D engine for 2D work, copies and the pipe
bool engine_init(R600Dev* d);
uint64_t vertices(R600Dev* d, uint32_t bytes, volatile uint8_t*& cpu);
// bytes of little-endian words at v (nullptr: none) as vec4s constants in the vertex area, zeros after them up to the end of the kcache
// line; GPU address, 0 without room
uint64_t stage_consts(R600Dev* d, const void* v, uint32_t bytes, uint32_t vec4s);
bool store_program(R600Dev* d, isa::Program& p, uint32_t& off, uint8_t& gprs);
void emit_defaults(Commands& c);
void emit_target(Commands& c, const Image& img, uint32_t slot = 0);
void emit_texture(Commands& c, uint32_t slot, const Image& img);
void emit_scissor(Commands& c, uint32_t x0, uint32_t y0, uint32_t x1, uint32_t y1);
void emit_shaders(Commands& c, uint32_t vs, uint8_t vs_gprs, uint32_t ps, uint8_t ps_gprs, uint32_t interp,
                  uint32_t linear = 0);
struct RectShader {
    uint32_t off = 0;
    uint8_t gprs = 1;
    const float* consts = nullptr; // kcache bank 0 of the PS
    uint32_t nconst = 0;           // at most 4
    const Image* tex = nullptr;    // resource and sampler 0
    uint32_t rop3 = 0xcc;
    const Image* zs = nullptr;     // DEPTH_COPY and STENCIL_COPY of this DB surface instead of the PS colour
    uint32_t zs_format = 0;
    const Image* resolve = nullptr; // SPECIAL_RESOLVE_BOX of this multisampled image into dst
    bool expand = false;            // SPECIAL_EXPAND_SAMPLES of the multisampled dst
    uint32_t sample_mask = 0;       // nonzero: these samples of the multisampled dst alone (PA_SC_AA_MASK)
    const Image* tex2 = nullptr;    // resource 1
    // dst is the DB surface of this format: the PS exports Z (out_depth) and the stencil reference (out_stencil)
    uint32_t zs_out_format = 0;
    bool zs_out = false, out_depth = false, out_stencil = false;
};
bool draw_rects(R600Dev* d, const Image& dst, const RectShader& ps, const uint32_t* rects, uint32_t n);
void emit_cb_info(Commands& c, const Image& img, uint32_t slot, uint32_t info);
uint32_t comp_bits(uint32_t format);
inline bool integer_number(uint32_t n) { return n == reg::kNumUint || n == reg::kNumSint; }
bool blend_float32(const Image& img);

// fixed.cc
bool fixed_vs(R600Dev* d, uint32_t mask, uint32_t& off, uint8_t& gprs);
bool fixed_ps(R600Dev* d, const FixedKey& k, uint32_t& off, uint8_t& gprs);

// pipe.cc
void init_pipe(R600Dev* d);
FixedKey fixed_key(const gpu::pipe::State& st, uint32_t units);
constexpr uint32_t kMaxDim = 8192;
struct FmtDesc {
    uint32_t format, number, swap; // swap: CB COMP_SWAP, ~0: not a colour target
    uint8_t sel[4];
    uint8_t bpe, block;
    bool prog = false; // only on the programmable pipe
};
bool fmt_desc(abi::PipeFmt f, FmtDesc& o);
bool prog_fmt_desc(abi::PipeFmt f, FmtDesc& o);
bool depth_fmt(abi::PipeFmt f, uint32_t& db, uint32_t& bpe);
void make_raw(Image& img);
bool tex_surf(const R600Dev* d, const gpu::pipe::Texture& t, Surf& s);
bool tex_image(const R600Dev* d, const gpu::pipe::Texture& t, uint32_t level, uint32_t layer, bool raw, Image& img);
bool zs_texture(const gpu::pipe::Surface& s, gpu::pipe::Texture& t);
bool target_image(const R600Dev* d, const gpu::pipe::Surface& s, Image& img);
struct Depth {
    Image img;
    uint32_t format = 0;
    bool stencil = false;
};
bool depth_image(const R600Dev* d, const gpu::pipe::Surface& s, Depth& z);
// Z24S8 copies: the DB wrote [off, off + bytes), the BO there goes away
void zs_written(R600Dev* d, uint64_t off, uint64_t bytes);
void zs_forget(R600Dev* d, uint64_t off, uint64_t bytes);
uint32_t rop3(abi::PipeLogicOp op);
uint32_t blend_half(abi::PipeBlendFactor src, abi::PipeBlendFactor dst, abi::PipeBlendEq eq);
uint32_t stencil_op(abi::PipeStencilOp op);
void sampler_words(const gpu::pipe::Sampler& s, uint32_t levels, uint32_t* w);
bool pipe_clear(FbDev* self, gpu::pipe::State& st, const gpu::pipe::Clear& clr);
uint64_t pipe_tex_size(FbDev* self, const gpu::pipe::Texture& t);
uint64_t pipe_tex_align(FbDev* self, const gpu::pipe::Texture& t);
uint32_t pipe_fmt_caps(FbDev*, abi::PipeFmt f);

// query.cc: queries and stream-out positions
constexpr uint32_t kQSlotBytes = 64; // ZPASS_DONE: 16 bytes for each of up to 4 render backends
void init_query(R600Dev* d);
uint32_t next_seq(const R600Dev* d);
bool slot_alloc(R600Dev* d, uint64_t& off);
void slot_orphan(R600Dev* d, uint64_t off, uint32_t seq);
// The slot keeping the write position of the stream buffer [start, end): append continues there, else the draw
// starts over and the slot replaces those of ranges it overlaps
bool so_position(R600Dev* d, uint64_t start, uint64_t end, bool append, uint64_t& slot);
void emit_so_flush(Commands& c);

// msaa.cc: sample locations and counts, CMASK and FMASK of multisampled colour, resolves
// PA_SC_AA_*: samples of the targets, MSAA_ENABLE, the sample mask, alpha to coverage
void emit_msaa(Commands& c, uint32_t samples, bool enable, uint32_t mask, bool a2c, bool line_stipple = false);
bool build_ps_resolve_zs(R600Dev* d);
bool build_ps_copy_sample(R600Dev* d);
// The CMASK of a multisampled image in its initial state before the first draw (CPU, before hdp_flush); written:
// the CB draws into it, which compresses its samples
bool ms_prepare(R600Dev* d, const Image& img, bool written = true);
// One sample per colour of a layer drawn into, for TEX_INST_LD (CB_COLOR_CONTROL SPECIAL_EXPAND_SAMPLES)
bool ms_expand(R600Dev* d, const Image& img);
void ms_forget(R600Dev* d, uint64_t off, uint64_t bytes);
bool prog_blit_region(FbDev* self, const gpu::pipe::Surface& ds, const gpu::pipe::Surface& ss, const gpu::pipe::Blit& b);

// prog.cc: the programmable pipe (pipe_shader_create, pipe_draw) over the hooks of pipe.cc
void wait_3d_idle(Commands& c);
void init_prog(R600Dev* d);

// r600_2d.cc
bool hw_fill_area(FbDev* self, const Area& dst, uint32_t w, uint32_t h, uint32_t bytes, uint32_t pixel);
bool hw_copy_area(FbDev* self, const Area& dst, const Area& src, uint32_t w, uint32_t h, uint32_t bytes);
bool hw_fill_rect(FbDev* self, uint32_t dst, uint32_t pitch_px, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                  uint32_t rgb);
bool hw_blit_2d(FbDev* self, uint32_t dst, uint32_t src, uint32_t pitch_px, uint32_t dx, uint32_t dy, uint32_t sx,
                uint32_t sy, uint32_t w, uint32_t h);
bool hw_blit_mono1bpp(FbDev* self, uint32_t dst, uint32_t pitch_px, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                      uint32_t fg, uint32_t bg, const uint8_t* bits, size_t bits_len);

// r600_display.cc
bool r600_set_pll(R600Dev* d, uint32_t dotclk_khz);
bool r600_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t bpp);
bool r600_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync);
bool r600_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y);
bool r600_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible);

} // namespace fb::r600
