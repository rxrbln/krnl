// NVIDIA Tesla (NV50 family, G80-GT21x/MCP7x) driver internal device state and subsystem interfaces
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/nv-common/gpu.h"
#include "drivers/nv-common/disp.h"

namespace fb::nvt {

using nv::kCpuPoolSize;
using nv::kMsec;
using nv::kVmBase;
using nv::Mem;
using nv::Mmio;
using nv::Pramin;

// Per-chipset data, mirroring the subdev selection of nouveau nvkm/engine/device/base.c.
struct Chip {
    uint16_t chipset;
    const char* name;
    const nv::ChipOps* ops;
    const nv::DispClass* disp;
    bool g84_fifo;     // g84_chan RAMFC/engine-context layout (all but G80)
    bool igp;          // MCP7x/MCP89: VRAM is stolen system memory (mcp77_ram)
    uint16_t pd_offset; // page directory offset in an instance block (nv50_mmu 0x1400, g84/mcp77 0x200)
    uint16_t cls_3d;    // 3D class of the GR variant
    uint32_t fb_trap;   // 0x100c90 trap reporting value (nv50_fb_func trap)
};

const Chip* chip_find(uint32_t chipset);

// Channel instance block: nouveau nv50/g84_chan_ramfc_write() sub-allocation order, then our objects.
struct InstLayout {
    uint32_t ramfc, eng, ectx, pgd, cache; // ectx: GR context pointer inside `eng` (nv50 0x00, g84 0x20)
};
inline constexpr InstLayout kInstNv50 = {0x0000, 0x0200, 0x0000, 0x1400, 0};
inline constexpr InstLayout kInstG84 = {0x5400, 0x0000, 0x0020, 0x0200, 0x4400};
inline constexpr uint32_t kInstSize = 0x10000;
inline constexpr uint32_t kRamhtOff = 0x6000, kRamhtSize = 0x1000, kRamhtBits = 9;
inline constexpr uint32_t kObjPush = 0x7000, kObjVm = 0x7020, kObj2d = 0x7040; // 16-byte aligned objects
inline constexpr uint32_t kObjM2mf = 0x7060, kObj3d = 0x7080, kObjNotify = 0x70a0, kObjCp = 0x70c0;

// Object handles in the channel RAMHT.
inline constexpr uint32_t kHandleVm = 0xbeef0000; // NV_DMA_IN_MEMORY over the whole channel VM
inline constexpr uint32_t kHandle2d = 0xbeef502d;
inline constexpr uint32_t kHandleM2mf = 0xbeef5039, kHandle3d = 0xbeef5097, kHandleCp = 0xbeef50c0;
inline constexpr uint32_t kHandleNotify = 0xbeef0301; // NV_DMA_IN_MEMORY over the channel's notifier page

// Further channel VM views of all VRAM with block-linear storage types (g80_vm.xml), not bank swizzled so they
// share VRAM with pitch data (nouveau nv50_mem_new type 1): Z24_S8_MS1, Z32_MS1 and Z32_S8_X24_MS1 (Mesa
// nv50_mt_choose_storage_type 0x40 / 0x60 for Z32_FLOAT / Z32_FLOAT_S8X24_UINT) for zeta, BLOCKLINEAR for colour,
// BLOCKLINEAR_128 for the 16-byte texels of native 3D textures (Mesa: 0x74 for 128-bit formats; the ROP traps on
// them in BLOCKLINEAR).
inline constexpr uint64_t kVmZetaBase = 0x2000000000ull, kVmZ32Base = 0x2800000000ull, kVmColorBase = 0x3000000000ull;
inline constexpr uint64_t kVmColor128Base = 0x3400000000ull, kVmZ32S8Base = 0x4000000000ull;
// Channel VM window of system memory pages (snooped), 4 KiB pages
inline constexpr uint64_t kVmSysBase = 0x3800000000ull;
inline constexpr uint32_t kKindZ24S8 = 0x20, kKindZ32 = 0x40, kKindZ32S8 = 0x60, kKindBlockLinear = 0x70;
inline constexpr uint32_t kKindBlockLinear128 = 0x74;
// Views of further storage types (multisampled zeta and colour) are mapped on first use, one per kKindViews entry
inline constexpr uint64_t kVmViewBase = 0x4800000000ull, kVmViewSpan = 0x0800000000ull;
inline constexpr uint8_t kKindViews[] = {0x21, 0x22, 0x23, 0x41, 0x42, 0x43, 0x61, 0x62, 0x63, 0x78, 0x79, 0x7c, 0x7d};

// NV50 PFIFO engine ids for RAMHT contexts (nv04_fifo_runl_ctor): DMA objects 0, PGRAPH 1.
inline constexpr uint32_t kEngnDma = 0, kEngnGr = 1;

struct Chan {
    Mem inst, runlist, push, gpfifo, grctx, notify;
    const InstLayout* lay = nullptr;
    uint32_t id = 1; // nouveau: channel 0 is unusable, 127 means invalid
    uint32_t runl_seg = 0;
    uint32_t gp_put = 0, gp_entries = 0;
    uint32_t push_put = 0, push_words = 0, push_start = 0;
    uint32_t seq = 0, seq_kicked = 0;
    uint32_t seq_done = 0; // last completed sequence read from USERD, refreshed only when it is behind
    bool work = false; // methods or data queued after the last fence
    bool lost = false; // a fence timed out: the channel is not used again
    uint32_t work_count = 0; // GpuWork::count: changes with every push, not with fences
    uint64_t waits = 0, wait_ns = 0, yields = 0, slow = 0; // fence_poll calls that waited, their time, yields, waits over 1 ms
    // Slow waits by what was still busy 1 ms in: PFIFO fetching, PGRAPH, or neither; PGRAPH status and method then
    uint64_t slow_fetch = 0, slow_gr = 0, slow_idle = 0;
    uint32_t slow_gr_status = 0, slow_gr_mthd = 0;
    uint64_t res_c = 0, res_c_bytes = 0, res_z = 0, res_z_bytes = 0; // colour and depth copies written back
};

struct Gr {
    uint32_t ctx_size = 0; // bytes, from the context program generator
};

// Page tables of the BAR1 VM and the channel VM, one per 512 MiB PDE.
struct Vm {
    gpu::Vec<Mem> bar, gpu;
    uint32_t views = 0; // kKindViews entries mapped
    Mem sys; // 4 KiB page table of the kVmSysBase window
};

// Cached system memory the GPU reaches through kVmSysBase: readback without uncached BAR reads, and uploads the
// CPU fills with wide stores for M2MF or 2D copies into VRAM (slots, so filling overlaps copying)
// A separate report page, mapped after the data, holds the sequence the 3D engine writes once earlier PGRAPH work
// is done. Upload slots grow by further DMA allocations while the GPU lags behind a burst of uploads. Copies take
// the free slot used last, so they stay in few cache-warm slots while the GPU keeps up.
struct Staging {
    static constexpr uint32_t kSlotBytes = 64u << 10, kChunkBytes = 256u << 10, kReportBytes = 4096;
    static constexpr uint64_t kShrinkNs = 2000000000ull; // grown allocations go back after this long without lag
    volatile uint8_t* cpu = nullptr; // the first allocation: readback buffer and the first upload slots
    uint64_t phys = 0;
    uint32_t bytes = 0;
    volatile uint32_t* report = nullptr;
    uint64_t report_phys = 0;
    bool mapped = false; // in the channel VM
    struct Slot {
        volatile uint8_t* cpu;
        uint32_t off; // in the kVmSysBase window
        uint32_t seq;      // report sequence after the last copy out of the slot, 0 = free
        uint64_t used = 0; // use counter value of its last copy, 0 = never
    };
    gpu::Vec<Slot> slots;
    uint32_t next_slot = 0; // the slot of the copy in progress
    uint64_t uses = 0;
    uint32_t sys_end = 0;  // end of the mapped kVmSysBase window
    uint64_t burst = 0;    // bytes staged since an upload last found its slot free
    bool grow_off = false; // no further DMA memory or window
    gpu::Vec<uintptr_t> chunks; // CPU addresses of the grown allocations, mapped in order from bytes + kReportBytes
    uint64_t lag_ns = 0;        // PTIMER time the GPU last lagged behind a staged upload
    uint32_t report_seq = 0; // last report sequence emitted
    // Per interval of scanout flips: pipe writes, BAR1 stores, staged writes and bytes, slot waits, PGRAPH idle waits
    struct Stats {
        uint32_t flips, writes, bar1, staged, tex, tex_bar1, waits, idle_waits, grown, shrunk;
        uint64_t staged_bytes;
    } stats{};
};

// The last 2D and M2MF operations for the channel-lost dump: method shadows of both engines and a ring of the
// triggered blits, fills, SIFC transfers and M2MF copies with the function that queued them.
struct EngTrace {
    static constexpr uint32_t kOps = 8, k2dWords = 0x900 / 4, kM2mfWords = 0x340 / 4;
    enum Kind : uint8_t { kBlit, kFill, kSifc, kM2mfCopy };
    struct Op {
        const char* fn;
        uint64_t dst, src, size; // VAs (window = storage kind), w << 32 | h or line bytes << 32 | lines
        uint32_t fmt;            // dst format | dst linear << 8 | src format << 16 | src linear << 24
        uint32_t seq;            // channel fence sequence when queued
        Kind kind;
    };
    uint32_t s2d[k2dWords]{}, sm2mf[kM2mfWords]{};
    Op ops[kOps]{};
    uint32_t count = 0;
};

struct Accel;

struct Device : nv::Gpu {
    const Chip* chip = nullptr;
    uint64_t stolen = 0; // IGP: system address of VRAM 0
    uint64_t bar3_size = 0; // PCI BAR3 (NV50 "BAR2") decoded size
    Vm* vm = nullptr;
    Mem bar_mem;          // BAR VM instance block (nv50_bar mem)
    uint64_t vm_end = 0;  // end of the linear GPU mapping of VRAM at kVmBase
    Chan chan;
    Gr gr;
    bool posted_here = false;
    bool gddr5 = false;   // 0x100714 memory type 4 (nv50_ram_ctor), selects a ctxnv50 default
    uint8_t sifc_order = 0; // SIFC bitmap byte order in a data word, measured by accel_init (0: unusable)
    Accel* accel = nullptr; // 3D context (accel3d.cc), nullptr without 3D
    Staging stage;
    EngTrace trace;
    bool tiling = true; // new textures block-linear in their own storage ("set tiling", pipe_tex_size)
    // small writes to idle block-linear levels as CPU stores in GOB order through BAR1 ("set tex_bar1"), UNVERIFIED
    bool tex_bar1 = false;
};

inline Device& dev(FbDev* self) { return static_cast<Device&>(*reinterpret_cast<nv::Gpu*>(self)); }

// vm.cc
bool vm_init(Device& d);
void vm_join(Device& d, uint64_t inst);
void vm_flush(Device& d, uint32_t engine);
// Channel VM address of VRAM 0 in a view of storage type kind (one of kKindViews), 0 if it cannot be mapped
uint64_t vm_view(Device& d, uint32_t kind);
// Maps the physically contiguous system memory [phys, phys + bytes) at kVmSysBase + off in the channel VM
bool vm_map_sys(Device& d, uint64_t off, uint64_t phys, uint64_t bytes);
void vm_unmap_sys(Device& d, uint64_t off, uint64_t bytes);
// True when a PRAMIN write to VRAM `vram` reads back at the CPU address `cpu`.
bool cpu_shows_vram(Device& d, volatile uint8_t* cpu, uint64_t vram);
bool bar1_linear(Device& d, uint64_t at);
// VRAM behind a firmware framebuffer in a pre-VM BAR window: `vram` (the BAR offset) first, then each MiB.
// The G86 VESA BIOS places its framebuffer in BAR3, whose legacy window shows VRAM 0 at offset 16 MiB.
bool fb_vram_find(Device& d, volatile uint8_t* cpu, uint64_t bytes, uint64_t& vram);

// fifo.cc
bool fifo_init(Device& d);
bool chan_init(Device& d);
bool chan_start(Device& d);
void fifo_poll_errors(Device& d);
uint32_t ramht_hash(uint32_t handle, uint32_t chid);
volatile uint32_t* push_reserve(Device& d, uint32_t words);
void push_commit(Device& d, volatile uint32_t* end);
void push_kick(Device& d);
// Method data read from memory at `va` (nouveau_pushbuf_data): kicks the push buffer, whose last header expects
// the words, then adds an IB entry for them. The data must be final: wait for its writers first.
inline constexpr uint32_t kIbMaxWords = 1u << 21;
inline constexpr uint32_t kNiMaxWords = 0xffffff; // long non-increasing method count (dma-pusher dma_state.mcnt)
bool push_data(Device& d, uint64_t va, uint32_t words);
uint32_t fence_emit(Device& d);
bool fence_wait(Device& d, uint32_t seq, uint64_t timeout_ns = 2000 * kMsec);
[[nodiscard]] bool fence_done(Device& d, uint32_t seq);
[[nodiscard]] bool fence_poll(Device& d, uint32_t seq, uint64_t timeout_ns);
uint32_t fence_reached(Device& d); // reference word of USERD, read now
bool hw_work(FbDev* self, uint32_t n, GpuWork& w);

// gr.cc / grctx.cc
bool gr_init(Device& d);
void gr_tlb_flush(Device& d);
void gr_poll_errors(Device& d);
uint32_t gr_take_error(Device& d, bool fail);
[[nodiscard]] bool gr_idle(Device& d);
// nv50_grctx_init/fill (grctx.cc, port of nouveau ctxnv50.c): context program and default context values.
bool grctx_generate(Device& d, uint32_t* prog, uint32_t prog_max, uint32_t& prog_len, uint32_t& ctx_bytes);
void grctx_fill(Device& d, uint64_t ctx_vram);

// accel.cc
bool accel_init(Device& d);
void accel_hook(Device& d);
// Gives the channel up and reports the reset; named: the request that did not complete is the one after the reached
// fence
void accel_lost(Device& d, bool named = true);
bool gr_drain(Device& d); // fence, then PGRAPH idle; a timeout gives the channel up

// accel3d.cc: 3D (class cls_3d) and M2MF (0x5039); false leaves the device 2D only.
bool accel3d_init(Device& d);
// compute.cc: COMPUTE class of a chipset and its channel state
uint16_t cp_class(uint32_t chipset);
void accel3d_hook(Device& d);
void accel3d_lost(Device& d);
void accel3d_hook_scanout(Device& d); // after nv::disp_hook: flips wait for resolved, finished rendering
// Pitch surface (VRAM address and pitch) whose colour copy at VRAM address copy the display may read
bool accel3d_scanout_copy(Device& d, uint64_t copy, uint64_t& key, uint32_t& pitch);

// Push buffer writer: NV50 method headers (subchannel 13:15, method 2:12, count 18:28; 0x40000000 non-incr).
class Pb {
public:
    Pb(Device& d, uint32_t words, const char* fn = __builtin_FUNCTION())
        : d_(d), p_(push_reserve(d, words)), end_(p_ ? p_ + words : nullptr), fn_(fn) {}
    ~Pb() {
        if (p_ && !over_) push_commit(d_, p_);
    }
    Pb(const Pb&) = delete;
    Pb& operator=(const Pb&) = delete;

    [[nodiscard]] bool ok() const { return p_ != nullptr; }
    void word(uint32_t v) {
        if (p_ < end_) [[likely]] *p_++ = abi::cpu_to_le32(v); // a failed reservation has p_ == end_ == nullptr
        else overflow();
    }
    void words(const uint32_t* v, uint32_t n) {
        for (uint32_t i = 0; i < n; ++i) word(v[i]);
    }
    void hdr(uint32_t subc, uint32_t mthd, uint32_t n, bool ni = false) {
        word((ni ? 0x40000000u : 0u) | n << 18 | subc << 13 | (mthd & 0x1ffc));
    }
    template <class... V> void mthd(uint32_t subc, uint32_t m, V... v) {
        hdr(subc, m, sizeof...(v));
        (word(static_cast<uint32_t>(v)), ...);
        if (subc == 4 || subc == 5) { // SUBC_2D, SUBC_M2MF
            uint32_t at = m;
            ((trace(subc, at, static_cast<uint32_t>(v)), at += 4), ...);
        }
    }

private:
    [[gnu::noinline, gnu::cold]] void overflow() {
        if (p_) over_ = true, d_.fail("push: reservation overflow"); // submission is dropped
    }
    void trace(uint32_t subc, uint32_t m, uint32_t v) {
        EngTrace& t = d_.trace;
        auto hi_lo = [](const uint32_t* s, uint32_t h, uint32_t l) { return uint64_t{s[h / 4] & 0xff} << 32 | s[l / 4]; };
        EngTrace::Op op{fn_, 0, 0, 0, 0, d_.chan.seq + 1, EngTrace::kBlit};
        if (subc == 4) {
            if (m / 4 >= EngTrace::k2dWords) return;
            uint32_t* s = t.s2d;
            s[m / 4] = v;
            if (m != 0x08dc && m != 0x060c && m != 0x085c) return; // BLIT_SRC_Y_INT, FILL rect end, SIFC_DST_Y_INT
            op.kind = m == 0x08dc ? EngTrace::kBlit : m == 0x060c ? EngTrace::kFill : EngTrace::kSifc;
            op.dst = hi_lo(s, 0x220, 0x224), op.src = op.kind == EngTrace::kBlit ? hi_lo(s, 0x250, 0x254) : 0;
            op.size = op.kind == EngTrace::kBlit ? uint64_t{s[0x8b8 / 4]} << 32 | s[0x8bc / 4]
                      : op.kind == EngTrace::kSifc ? uint64_t{s[0x838 / 4]} << 32 | s[0x83c / 4]
                                                   : uint64_t{s[0x608 / 4] - s[0x600 / 4]} << 32 | (s[0x60c / 4] - s[0x604 / 4]);
            op.fmt = (s[0x200 / 4] & 0xff) | (s[0x204 / 4] & 1) << 8 | (s[0x230 / 4] & 0xff) << 16 | (s[0x234 / 4] & 1) << 24;
        } else {
            if (m / 4 >= EngTrace::kM2mfWords) return;
            uint32_t* s = t.sm2mf;
            s[m / 4] = v;
            if (m != 0x0328) return; // BUFFER_NOTIFY ends a copy
            op.kind = EngTrace::kM2mfCopy;
            op.dst = hi_lo(s, 0x23c, 0x310), op.src = hi_lo(s, 0x238, 0x30c);
            op.size = uint64_t{s[0x31c / 4]} << 32 | s[0x320 / 4];
            op.fmt = (s[0x21c / 4] & 1) << 8 | (s[0x200 / 4] & 1) << 24;
        }
        t.ops[t.count++ % EngTrace::kOps] = op;
    }

    Device& d_;
    volatile uint32_t* p_;
    volatile uint32_t* end_;
    const char* fn_;
    bool over_ = false;
};

} // namespace fb::nvt
