// Intel Gen6 to Gen7.5 driver: device state and interfaces of its parts
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/util/range_heap.h"
#include "core/vec.h"
#include "drivers/common/mode.h"
#include "drivers/fb_drv.h"
#include "drivers/intel-common/dp_link.h"
#include "drivers/intel-common/hang.h"
#include "drivers/intel-common/io.h"

namespace fb::xe::eu {}

namespace fb::gen6 {

namespace eu = xe::eu; // the shader compiler serves both drivers

inline constexpr uint32_t kPage = 4096;
inline constexpr uint32_t kGtEnd = 0x40000; // registers below sleep with the GT

struct Chip {
    uint16_t device;
    uint8_t  verx10; // 60, 70, 75
    uint8_t  gt;     // 1 to 3
    const char* name;
};

enum class Cache : uint8_t { kNone, kLlc };

// Driver memory: CPU-cached system pages, coherent with the engines through the last level cache, or a part of the pool.
// The blitter ring of Sandy Bridge needs explicit flushes.
struct Mem {
    uint8_t* cpu = nullptr;
    uint64_t gtt = 0, size = 0;
    uint32_t handle = 0; // of the system pages
    bool     pooled = false;
    explicit operator bool() const { return size != 0; }
};

// GTT addresses, whole pages
struct GttRange {
    uint64_t at, end;
};

// Pages of a shared buffer, or of a BO the pool had no room for: pool offset, behind the pool
struct SysMap {
    uint64_t off, size;
    uint8_t* cpu;
    uint32_t handle; // of the driver's own pages, 0 = shared
};

struct Device;
struct Render;

// The GPU has read the ring up to at when the fence is reached.
struct RingMark { uint32_t seqno, at; };

// Ring buffer engine. Commands take effect at the next ring_submit(). The blitter writes a fence when somebody waits,
// the render engine behind every batch.
struct Engine {
    const char* name = "";
    Device*  d = nullptr;
    uint32_t base = 0, hws_pga = 0, reset = 0; // reset: its bit in GDRST
    bool     render = false;
    Mem      ring, hws, empty_batch;
    Mem      contexts;            // Haswell: one for draws, then one without any for RC6
    bool     rest_saved = false;  // the latter holds its state
    uint32_t tail = 0, submitted = 0, space = 0; // bytes
    uint32_t seqno = 0;           // last fence
    uint32_t fenced = 0;          // where it starts in the ring
    gpu::Vec<RingMark> marks;     // of the fences since the space was counted, from first_mark on
    size_t   first_mark = 0;
    bool     dirty = false;       // commands behind the last fence
    bool     stale_tlb = false;
    bool     ok = false;
    bool   (*setup)(Device&) = nullptr; // first commands after a start and after the GT may have slept
    bool     setup_due = false;
    intel::HangWatch watch;
    intel::ResetLog reset_log;
    uint32_t work = 0;            // GpuWork::count
    bool     lost = false;        // off since a reset
    uint64_t prologue = 0;        // batch that goes ahead of the next one, 0: none or done
};

// A register that shows X tiles at a pool offset as linear rows in the aperture
struct Fence {
    uint64_t off = 0, bytes = 0; // no bytes: free
    uint32_t pitch = 0, tiling = 0;
    uint64_t last_use = 0;
};

struct Power {
    uint32_t rp0 = 0, rpn = 0;            // fastest and slowest clock in steps of 50 MHz
    uint32_t clock = 0;                   // as requested
    bool     clock_saving = false;        // slowest clock without work
    bool     rc6 = false;                 // the GT sleeps without work
    bool     awake = false;               // forcewake held
    uint32_t wake_reg = 0, ack_reg = 0;   // of forcewake
};

struct Irq {
    uint32_t line = 0;                    // 0: none
    bool     on = false;                  // otherwise waits poll
    uint32_t near = 1;                    // requests whose end a wait polls for; it sleeps during the ones before
    uint32_t missed = 0;                  // sleeps in a row that no interrupt ended
    uint32_t sleeps = 0;
};

// Display ports: A to E are DP_A or the DDIs, B to D the PCH ports of Sandy and Ivy Bridge
enum class Port : uint8_t { kA, kB, kC, kD, kE, kCrt, kLvds, kCount };
enum class Sink : uint8_t { kNone, kVga, kDvi, kHdmi, kDp, kEdp, kLvds };
enum class Pch : uint8_t { kCpt, kLpt, kLptLp }; // Cougar and Panther Point, Lynx Point H and LP

inline bool is_panel(Sink s) { return s == Sink::kLvds || s == Sink::kEdp; }
inline bool is_dp(Sink s) { return s == Sink::kDp || s == Sink::kEdp; }

// A connector and what answers on it
struct Output {
    Sink sink = Sink::kNone;
    uint8_t ddc = 0;                      // GMBUS pin pair, 0: none
    intel::AuxCh aux{};                   // ctl 0: no AUX channel
    intel::DpLink dp;
    modes::EdidInfo edid;
    uint32_t max_clock = 0;               // kHz of the pixel clock
};

struct Display {
    uint32_t pipe = 0, trans = 0;         // offsets of its register blocks
    uint32_t width = 0, height = 0;       // panel size
    uint32_t refresh = 0;                 // Hz
    bool     can_scale = false;
    uint32_t cursor = 0;                  // pool offset of the cursor image
    uint32_t hot_x = 0, hot_y = 0;
    bool     cursor_on = false;
    uint32_t stride = 0;                  // of the surface on the screen
    bool     tiled = false;               // it has X tiles
    bool     self_refresh = false;        // the LP watermarks are on
    bool     underrun = false;            // the FIFO ran empty since then
    bool     crc = false;                 // checksums of frames are on
    Pch      pch = Pch::kCpt;
    Port     pps_port = Port::kCount;     // the panel of the power sequencer
    bool     vdd = false;                 // its VDD forced on by the driver
    uint64_t vdd_off_us = 0;              // when the driver last let it go
    Output   outputs[static_cast<uint32_t>(Port::kCount)]; // by port, the ports of the hardware
    Port     out = Port::kCount;          // the one on the pipe, kCount: not known
    uint32_t dot_max = 0;                 // kHz of the fastest pixel clock of a pipe
};

struct Crc { uint32_t frame, sum[3]; };  // Sandy Bridge has a sum for each colour

struct Device : FbDev, intel::Io {
    const Chip* chip = nullptr;
    uint32_t bdf = 0;                     // PCI address
    uint32_t pte_base = 0;                // of the GTT in BAR0
    uint64_t gtt_size = 0;
    uint32_t scratch_pte = 0;             // entry of everything nobody has allocated
    uint32_t pool = 0;                    // GTT address of FbDev::pixels, inside the CPU aperture
    volatile uint8_t* aperture = nullptr; // CPU view of `pool`
    uint64_t stolen = 0, stolen_size = 0; // memory the firmware set aside
    gpu::RangeHeap gtt_heap;              // addresses behind the aperture
    gpu::Vec<SysMap> sys_maps;            // ascending offsets
    Engine* bcs = nullptr;
    Engine* rcs = nullptr;
    Engine* vcs = nullptr;
    Render* r3d = nullptr;                // 3D pipeline state (pipe hooks)
    uint32_t gs_urb = 0;                  // Sandy Bridge: URB units from which on geometry shaders had entries, 0: none
    Display disp;
    mutable Power power;
    Irq irq;
    uint32_t tries = 0;                   // to get lost engines back
    uint64_t next_try = 0;                // us
    uint64_t shown = 0;                   // pool offset of the surface on the screen
    Mem readback;                         // cached rows for the CPU, one user at a time
    bool copied_rows = false;             // the open view of a tiled surface is in there
    bool overlap = false;                 // the blitter orders overlapping copies itself
    bool overlap_x = false;               // also within X tiles
    bool swizzled = false;                // the GPU exchanges address bits of tiles, no native layouts
    bool tiles_x = false;                 // blitter and fences agree about X tiles
    gpu::Vec<Fence> fences;
    uint64_t fence_use = 0;
    void (*pipe_vram_free)(FbDev*, uint64_t, uint64_t) = nullptr; // the render code's part of hw_vram_free
    bool blt_tiled = false;               // its copies from and to Y tiles passed their self-test
    mutable uint32_t fifo_free = 0;       // GT register writes until the queue has to be looked at again
    char info[256]{};
    size_t info_len = 0;

    bool snb() const { return chip->verx10 == 60; }
    bool gen7() const { return chip->verx10 >= 70; }
    bool hsw() const { return chip->verx10 == 75; }
    bool ulx() const { return (chip->device & 0xff0f) == 0x0a0e; } // Haswell ULX, as the driver's ID table names them

    // The first access to a GT register wakes the GT, it may sleep again after rest_hook().
    [[nodiscard]] uint32_t rd(uint32_t reg) const {
        if (reg < kGtEnd && !power.awake) (void)wake();
        return intel::Io::rd(reg);
    }
    // Writes to GT registers go through a queue that loses them when it is full (__gen6_gt_wait_for_fifo).
    void wr(uint32_t reg, uint32_t v) const {
        if (reg < kGtEnd) {
            if (!power.awake) (void)wake();
            fifo_wait();
        }
        intel::Io::wr(reg, v);
    }
    bool wait(uint32_t reg, uint32_t mask, uint32_t val, uint32_t timeout_us) const {
        return wait_for([&] { return (rd(reg) & mask) == val; }, timeout_us);
    }
    bool wake() const;
    void rmw(uint32_t reg, uint32_t clr, uint32_t set) const { wr(reg, (rd(reg) & ~clr) | set); }
    void fifo_wait() const;
};

inline Device& dev(FbDev* f) { return static_cast<Device&>(*f); }

inline void wmb() { __atomic_thread_fence(__ATOMIC_SEQ_CST); }

// gt.cc
bool forcewake_init(Device& d);
void gt_stop(Device& d); // after the engines: the GT sleeps until the next access
void clocks_init(Device& d);
void rc6_enable(Device& d, bool on);
void clock_floor(Device& d, bool on);
void watermarks(Device& d, bool on);
bool underrun_seen(Device& d);
bool crc_set(Device& d, uint32_t source);
bool crc_read(const Device& d, Crc& c);
void clock_request(Device& d, uint32_t steps);
void power_hook(Device& d);

// irq.cc
void irq_start(Device& d, uint32_t line);
void irq_stop(Device& d);
bool irq_sleep(Engine& e, uint32_t seqno, uint32_t timeout_us); // until the fence; false: not reached yet
bool irq_flip(Device& d, uint32_t at, uint32_t timeout_us);     // shows the surface and sleeps until it is on the screen

// gtt.cc
bool gtt_init(Device& d, uint32_t gmch, uint32_t bdsm);
bool pool_init(Device& d, uint32_t fb_off, uint32_t fb_bytes, uint64_t aperture, uint64_t ram);
bool scanout_map(Device& d, uint64_t bytes, uint64_t aperture); // a scanout at GTT 0 without a firmware one
void cache_flush(const uint8_t* p, size_t n);
bool sysmem_alloc(Device& d, Mem& m, uint64_t bytes, Cache cache = Cache::kLlc);
void sysmem_free(Device& d, Mem& m);
void sys_hooks(Device& d);
const SysMap* sys_map_at(const Device& d, uint64_t off);

// What drivers/intel-common asks for, see its device.h
inline constexpr bool kWideAddr = false;
inline constexpr bool kStencilW = true;
inline constexpr bool kCompute = true; // whether the driver has emit_compute()
inline constexpr uint32_t kBigPage = kPage; // the GTT has one page size
inline constexpr uint32_t kMiBatchEnd = 0xau << 23;
inline uint32_t gfx_ip(const Device& d) { return d.chip->verx10 * 10u; } // graphics IP version x100
inline FbDev& fbdev(Device& d) { return d; }
inline const FbDev& fbdev(const Device& d) { return d; }
inline uint64_t pool_gtt(const Device& d) { return d.pool; }
inline bool pool_has(const Device& d, uint64_t off, uint64_t bytes) {
    if (off <= d.vram_bytes) return bytes <= d.vram_bytes - off;
    const SysMap* m = sys_map_at(d, off);
    return m && bytes <= m->size - (off - m->off);
}
inline volatile uint8_t* pool_cpu(const Device& d, uint64_t off) {
    const SysMap* m = off < d.vram_bytes ? nullptr : sys_map_at(d, off);
    return m ? m->cpu + (off - m->off) : d.aperture + off;
}
inline Mem pool_mem(const Device& d, uint64_t off, uint64_t bytes) { return {nullptr, d.pool + off, bytes, 0, true}; }
inline volatile uint8_t* mem_cpu(const Device& d, const Mem& m) { return m.pooled ? d.aperture + (m.gtt - d.pool) : m.cpu; }
// The driver's own memory is for data the CPU writes; what only the engines use comes from the pool.
inline Mem mem_alloc(Device& d, uint64_t bytes, bool cpu_visible) {
    Mem m;
    if (cpu_visible) (void)sysmem_alloc(d, m, bytes);
    return m;
}
inline Mem sys_alloc(Device& d, uint64_t bytes) { return mem_alloc(d, bytes, true); }
inline void mem_free(Device& d, Mem& m) {
    if (!m.pooled) return sysmem_free(d, m);
    d.vram_give(&d, m.gtt - d.pool, m.size);
    m = Mem{};
}
// Declines a pipe operation with its reason (FbDev::pipe_reason)
inline bool no(const Device& d, const char* why, uint32_t val = FbDev::kPipeNoReasonVal) { return pipe_decline(d, why, val); }
// Declines with why unless a deeper check named its reason
inline bool no_else(const Device& d, const char* why) { return d.pipe_reason ? false : no(d, why); }

// ring.cc
inline constexpr uint32_t kHwsSeqno = 0x40 * 4;  // offset in the status page (I915_GEM_HWS_SEQNO)
inline constexpr uint32_t kHwsScratch = kHwsSeqno + 0x40; // written, never read
bool engines_stop(Device& d); // false: one still runs
bool engine_start(Device& d, Engine& e);
bool ring_begin(Engine& e, uint32_t dwords); // contiguous space, false when the engine is lost
void ring_emit(Engine& e, uint32_t v);
void ring_submit(Engine& e);
bool engine_idle(Engine& e);
bool engines_return(Device& d); // ends FbDev::hw_lost when those lost start again and the others are done
bool engine_wait(Engine& e, uint32_t seqno);
bool engine_finish(Engine& e, uint32_t limit_us); // all work within the time, otherwise the engine is reset: false
uint32_t seqno_done(const Engine& e); // newest fence reached
bool seqno_passed(const Engine& e, uint32_t seqno);
bool engine_poll(Engine& e, uint32_t seqno); // engine_wait() without waiting: whether the fence is reached or lost
bool request_batch(Engine& e, uint64_t gtt); // render engine: runs a batch buffer with a fence behind it
inline bool request_flush(Engine&) { return true; }
inline uint32_t request_seqno(const Engine& e) { return e.seqno + (e.dirty ? 1u : 0u); } // covers everything submitted

// Haswell video. Only driver-built batches, complete on return.
bool vcs_start(Device& d);
bool vcs_submit(Device& d, uint32_t batch_gtt);
bool video_start(Device& d);

// rcs.cc
inline constexpr uint32_t kPipeControlDwords = 4;
struct PipeControl {
    uint32_t dw[kPipeControlDwords];
};
PipeControl pipe_control_words(const Device& d, uint32_t flags, uint32_t gtt = 0, uint32_t value = 0);
void pipe_control(Engine& e, uint32_t flags, uint32_t gtt = 0, uint32_t value = 0);
bool rcs_init(Device& d);
bool rcs_park(Device& d); // before the GT may sleep; false: it must not

// blt.cc
bool blt_init(Device& d);
bool color_2d_hook(FbDev* self, const ColorOp& op);
bool tiles_read(Device& d, const ColorSurf& s, const gpu::pipe::Rect& r, CpuRows& out); // into d.readback
bool tiles_rows(Device& d, const ColorSurf& s, const gpu::pipe::Rect& r, CpuRows& out);
bool tiles_write(Device& d, const ColorSurf& s, const gpu::pipe::Rect& r); // back from there
bool color_read_hook(FbDev* self, const ColorSurf& s, const gpu::pipe::Rect& r, uint8_t* out, uint32_t pitch);

// tiles.cc
inline constexpr uint32_t kTileX = 512, kTileXRows = 8; // bytes wide
inline constexpr uint32_t kTileY = 128, kTileYRows = 32;
uint32_t fence_count(const Device& d);
void fences_clear(Device& d);
void swizzle_off(Device& d);
void fences_drop(Device& d, uint64_t off, uint64_t bytes);
bool fence_take(Device& d, uint64_t off, uint64_t bytes, uint32_t pitch, uint32_t tiling); // until others need its register
bool tiles_draw(Device& d, const ColorSurf& s, const gpu::pipe::Rect& r, uint64_t gtt, uint32_t row, bool write); // Y tiles to rows or back
bool tiles_2d(Device& d, const ColorOp& op); // with Y tiles
void color_hooks(Device& d);

// outputs.cc
void outputs_detect(Device& d);       // sinks on all connectors, EDIDs, the one the firmware lit
void outputs_hooks(Device& d);        // mode list and EDID for gpu-srv
const Output* active_output(const Device& d);
bool panel_vdd(Device& d, bool on);   // panel VDD for AUX without the panel on
bool pipe_port(const Device& d, uint32_t pipe, Port& p); // Sandy and Ivy Bridge: the port a pipe feeds
uint32_t pch_dp(Port p);              // DP control of PCH port B, C or D
// modeset.cc
bool modeset(Device& d, Port port, const modes::ModeTiming& t); // all off on the pipe and the port, then on
bool modeset_wanted(const Device& d, uint32_t w, uint32_t h);   // a new timing rather than the fitter
void planes_off(Device& d, uint32_t pipe);
void fitter_off(Device& d, uint32_t pipe);
bool panel_power(Device& d, bool on);
void pipe_timing(Device& d, uint32_t base, const modes::ModeTiming& t); // at a pipe or transcoder timing block
void link_mn(Device& d, uint32_t base, const intel::DpMn& mn);
void plane_on(Device& d, uint32_t pipe, const modes::ModeTiming& t);
bool dp_config(const Output& o, const modes::ModeTiming& t, intel::DpLink& l);
// modeset_hsw.cc
bool hsw_modeset(Device& d, Port port, const modes::ModeTiming& t);
uint32_t hsw_cdclk(const Device& d); // kHz
// iclk.cc: Lynx Point clocks over the sideband
struct VgaDivs {
    uint8_t divsel, phaseinc; // SSCDIVINTPHASE 7:1 and 14:8
    bool div2;                // SSCAUXDIV finaldiv2sel
};
bool vga_divs(uint32_t khz, VgaDivs& o);
bool vga_clock(Device& d, uint32_t khz); // 0: off
bool clkout_dp_fdi(Device& d, bool on);  // the PCH SSC reference with the FDI mPHY set up
bool pch_ssc_used(const Device& d);
// watermark.cc
void wm0_set(Device& d, uint32_t pipe, const modes::ModeTiming& t);

// display.cc
bool snb_display_init(Device& d, uint32_t fb);
void tiling_log(const Device& d);
uint32_t tiled_planes(const Device& d);
bool display_take(Device& d, uint32_t fb);
bool display_used(const Device& d, gpu::Vec<GttRange>& used);
bool display_make_linear(Device& d, uint32_t fb, bool full); // full: a mode set rather than the firmware's timing
bool display_init(Device& d, bool full);
uint64_t display_cold_bytes(Device& d);    // no firmware framebuffer: sinks found, scanout bytes for the first mode
bool display_cold(Device& d, uint64_t bytes); // and the mode set into the pool at GTT 0
bool show_untiled(Device& d); // shows tiles as if they were rows, to test the checksums
bool color_show_hook(FbDev* self, const ColorSurf& s, bool vsync);

} // namespace fb::gen6
