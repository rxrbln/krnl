// Intel Xe-LP discrete (DG1) driver internal device state and subsystem interfaces
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/fb_drv.h"
#include "drivers/intel-xe/mmio.h"
#include "core/util/range_heap.h"
#include "core/util/wait.h"
#include "core/vec.h"
#include "abi/syscall.h"

namespace fb::xe {

struct Display;
struct Ppgtt;
struct Engine;
struct Render;

// Forcewake domains, bit layout of tables::kFw*.
inline constexpr uint32_t kFwRender = 1u << 0, kFwGt = 1u << 1, kFwVdbox0 = 1u << 2, kFwVdbox2 = 1u << 3,
                          kFwVebox0 = 1u << 4, kFwDomains = 5;

inline constexpr uint64_t kLmemReserved = 1ull << 20; // legacy low memory (intel_region_lmem.c:156-166)
inline constexpr uint32_t kGsmOffset = 8u << 20;      // GGTT PTEs at BAR0 + 8 MiB (intel_ggtt.c:1190)
inline constexpr uint64_t kPage = 4096, kBigPage = 2ull << 20; // PPGTT page sizes in use

struct Mem {
    uint64_t lmem = 0; // LMEM offset (device address of the local memory region)
    uint64_t size = 0;
    uint64_t gtt = 0;  // GGTT address, 0 if not mapped
    bool pooled = false; // taken from gpu-srv's heap, mapped with the pool
    uint8_t* sys = nullptr; // system memory instead, where the CPU sees it
    [[nodiscard]] explicit operator bool() const { return size != 0; }
};

// System memory both the CPU (cached) and the engines use
struct SysMem {
    uint8_t* cpu = nullptr;
    uint64_t gtt = 0, size = 0; // address in the engines' PPGTT
    uint32_t handle = 0;        // for dma_free
};

// Addresses of system memory for surfaces, which only the PPGTT reaches: the GGTT ends at 4 GiB
inline constexpr uint64_t kSysVa = 1ull << 40, kSysVaBytes = 1ull << 40;

struct Device {
    FbDev base{};
    Mmio mmio;
    Sys sys;
    uint16_t devid = 0;
    uint32_t bdf = 0; // PCI address
    bool bmg = false; // Battlemage (Xe2, 20.x): MTL+ forcewake ack, different engines/display
    bool vf = false;  // SR-IOV VF: no pcode/forcewake access (Linux IS_SRIOV_VF)
    bool gop_fb = false; // scans out the firmware GOP framebuffer inside BAR2 (no Xe2 modeset yet)
    uint32_t gop_w = 0, gop_h = 0, gop_pitch = 0;
    volatile uint8_t* lmem_cpu = nullptr; // BAR2, CPU view of LMEM [0, lmem_bar)
    uint64_t lmem_end = 0;  // end of usable LMEM; above lmem_bar only the GPU reaches it
    uint64_t lmem_bar = 0;                // CPU-mapped bytes of BAR2
    uint64_t lmem_size = 0;               // usable LMEM: [0, GSMBASE)
    uint64_t dsm_base = 0, gsm_base = 0;  // stolen data / GTT memory inside LMEM
    gpu::RangeHeap cpu_heap;              // CPU-visible LMEM [1 MiB, lmem_bar)
    gpu::RangeHeap gpu_heap;              // GPU-only LMEM [lmem_bar, GSMBASE)
    gpu::RangeHeap ggtt_heap;             // GGTT address space
    uint64_t ggtt_size = 0;
    uint32_t fw_count[kFwDomains]{};
    uint32_t fw_present = 0;
    Display* disp = nullptr;
    Ppgtt* ppgtt = nullptr; // shared by every context
    Engine* bcs = nullptr;
    bool blt_narrow = false; // 8 and 16 bpp blitter commands passed their self-test
    bool blt_fast32 = false; // ... and the fast colour fill at 32 bpp
    bool blt_tiled = false;  // ... and block copies from and to Y tiles
    uint64_t shown = 0;      // pool offset of the surface on the screen
    Engine* rcs = nullptr;
    Render* r3d = nullptr;  // RCS 3D pipeline state (pipe hooks)
    Mem scanout;          // driver-owned framebuffer pool behind FbDev::pixels
    SysMem cpu_rows;      // linear rows of a tiled colour buffer for the CPU, grown on demand
    SysMem readback;      // blitter target of pixel reads, allocated on first use
    Mem scratch;          // zeroed page behind every unused GGTT entry
    gpu::RangeHeap sys_heap;   // PPGTT addresses [kSysVa, kSysVa + kSysVaBytes)
    gpu::Vec<SysMem> sys_maps; // live ones
    uint64_t sys_bytes = 0;    // their size
    gpu::Vec<Mem> maps;   // live GGTT mappings, mirrored into the blitter PPGTT
    bool (*on_map)(Device& d, const Mem& m) = nullptr;
    void (*on_unmap)(Device& d, const Mem& m) = nullptr;
    char info[256]{};     // hw_info text
    size_t info_len = 0;
    const char* status = "probe";

    // ---- uncore.cc ----
    [[nodiscard]] uint32_t rd(uint32_t reg) const { return mmio.rd(reg); }
    void wr(uint32_t reg, uint32_t v) const { mmio.wr(reg, v); }
    uint32_t rmw(uint32_t reg, uint32_t clr, uint32_t set) const {
        const uint32_t old = rd(reg);
        wr(reg, (old & ~clr) | set);
        return old;
    }
    // Polls (rd(reg) & mask) == val; spins, then yields between polls, then sleeps scheduler ticks.
    bool wait(uint32_t reg, uint32_t mask, uint32_t val, uint32_t timeout_us) const;
    template <class Cond> bool wait_for(Cond&& cond, uint32_t timeout_us) const { return gpu::wait_for(sys, cond, timeout_us); }
    void delay_us(uint32_t us) const { sys.sleep_ms((us + 999) / 1000); }
    void log(const char* a, uint64_t v = ~0ull, const char* b = nullptr, uint64_t w = ~0ull) const;
    bool fail(const char* why);
};

// uncore.cc
uint32_t fw_domains_for(uint32_t reg);
void fw_init(Device& d);
bool fw_get(Device& d, uint32_t domains);
void fw_put(Device& d, uint32_t domains);
bool pcode_rw(Device& d, uint32_t mbox, uint32_t& data0, uint32_t* data1, uint32_t timeout_ms);
bool pcode_request(Device& d, uint32_t mbox, uint32_t request, uint32_t reply_mask, uint32_t reply,
                   uint32_t timeout_ms);
bool pcode_wait_init(Device& d, uint32_t timeout_ms);

// Holds forcewake domains for a scope.
class FwGuard {
public:
    FwGuard(Device& d, uint32_t domains) : d_(d), dom_(domains), ok_(fw_get(d, domains)) {}
    ~FwGuard() {
        if (ok_) fw_put(d_, dom_);
    }
    FwGuard(const FwGuard&) = delete;
    FwGuard& operator=(const FwGuard&) = delete;
    [[nodiscard]] bool ok() const { return ok_; }

private:
    Device& d_;
    uint32_t dom_;
    bool ok_;
};

// mem.cc
bool lmem_init(Device& d);
bool ggtt_init(Device& d, uint64_t gsm_bytes);
Mem lmem_alloc(Device& d, uint64_t size, uint64_t align, bool cpu_visible);
void lmem_free(Device& d, Mem& m);
bool ggtt_map(Device& d, Mem& m, uint64_t align = kPage);
bool ggtt_map_at(Device& d, Mem& m); // map at the preset m.gtt
void ggtt_flush(Device& d);
[[nodiscard]] inline volatile uint8_t* cpu_ptr(const Device& d, uint64_t lmem) { return d.lmem_cpu + lmem; }
Mem mem_alloc(Device& d, uint64_t bytes, bool cpu_visible); // from the driver's share, mapped

// What drivers/intel-common asks for, see its device.h
inline constexpr bool kWideAddr = true;  // 64-bit addresses in commands and state
inline constexpr bool kStencilW = false; // stencil buffers are Y-tiled
inline constexpr bool kCompute = true;  // whether the driver has emit_compute()
inline uint32_t verx10(const Device&) { return 120; }
inline FbDev& fbdev(Device& d) { return d.base; }
inline const FbDev& fbdev(const Device& d) { return d.base; }
inline uint64_t pool_gtt(const Device& d) { return d.scanout.gtt; }
inline uint64_t sys_pool(const Device& d) { return kSysVa - pool_gtt(d); } // pool offset of the system memory
inline bool pool_has(const Device& d, uint64_t off, uint64_t bytes) {
    const bool sys = off >= sys_pool(d);
    const uint64_t at = sys ? off - sys_pool(d) : off, size = sys ? kSysVaBytes : d.scanout.size;
    return at <= size && bytes <= size - at;
}
volatile uint8_t* pool_cpu(const Device& d, uint64_t off);
Mem sys_alloc(Device& d, uint64_t bytes); // zeroed system memory for the engines
inline Mem pool_mem(const Device& d, uint64_t off, uint64_t bytes) { return {d.scanout.lmem + off, bytes, d.scanout.gtt + off, true}; }
inline volatile uint8_t* mem_cpu(const Device& d, const Mem& m) { return m.sys ? m.sys : cpu_ptr(d, m.lmem); }
inline void mem_free(Device& d, Mem& m) { lmem_free(d, m); }

// display/*.cc
bool display_init(Device& d);
void display_hook(Device& d);
bool display_connected(const Device& d); // a monitor shows the framebuffer

// blt.cc
bool blt_init(Device& d);
void blt_hook(Device& d);
void color_hooks(Device& d); // tiles.cc, after render_hook
bool blt_wait_idle(Device& d);

// engine.cc: gpu-srv's buffers in system memory
void sysmem_hook(Device& d);

// rcs.cc: RCS bring-up (workarounds, MCR steering, L3, initial state) and the PIPE_CONTROL self-test.
bool rcs_init(Device& d);

inline Device& dev(FbDev* self) { return *reinterpret_cast<Device*>(self); }
// Declines a pipe operation with its reason (FbDev::pipe_reason)
inline bool no(const Device& d, const char* why, uint32_t val = FbDev::kPipeNoReasonVal) {
    return pipe_decline(d.base, why, val);
}
// Declines with why unless a deeper check named its reason
inline bool no_else(const Device& d, const char* why) { return d.base.pipe_reason ? false : no(d, why); }

} // namespace fb::xe
