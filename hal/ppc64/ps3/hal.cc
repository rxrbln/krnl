// PlayStation 3 HAL: Cell PPE in an LV1 logical partition, booted by kexec (petitboot), kernel in the RMA
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// LV1 usage follows linux arch/powerpc/platforms/ps3 (documentation, file:line at each use); the GPU
// memory grant search is ported from René's ps3rsx DRM driver (ps3rsx_lv1.c).

#include "hal/hal.h"
#include "hal/fdt.h"
#include "abi/endian.h"
#include "abi/ring.h"
#include "abi/sony_rsx.h"
#include "hw/ps3av.h"
#include "../common/ppc64_hal.h"
#include "../../common/aspace_registry.h"
#include "../../common/boot_mods.h"
#include "../../common/cmdline.h"
#include "../../common/fb_text.h"
#include "../../common/soft_page_table.h"
#include "lv1.h"
#include "repository.h"
#include "sysmgr.h"

extern "C" {
extern char _kernel_end[];
void hal_trap_handler(hal::ppc64::TrapFrame64* frame) { hal::ppc64::trap_dispatch(frame); }
}

namespace {

using hal::ppc64::kUserSlbSegs;
using hal::ppc64::kUserVirtBase;
using hal::ppc64::kUserVirtSize;
using hal::ppc64::phys_ptr;
using ps3::lv1::call;
namespace lv1 = ps3::lv1;
namespace repo = ps3::repo;
namespace sysmgr = ps3::sysmgr;
namespace av = hw::ps3av;

// In the RMA logical partition addresses are real addresses [mm.c ps3_mm_phys_to_lpar]
inline uint64_t lpar_of(const void* p) { return reinterpret_cast<uint64_t>(p); }

uint64_t g_timebase_hz = 0;
uint64_t g_ppe_id = 0, g_lpar_id = 0;
char g_cmdline[512]{};

void delay_us(uint64_t us) {
    const uint64_t end = hal::ppc64::timer_now() + g_timebase_hz / 1000000u * us;
    while (hal::ppc64::timer_now() < end) {}
}

// --- virtual UART ports of the AV and the system manager, polled [ps3-vuart.c:357-431] ---

size_t vuart_write(uint64_t port, const uint8_t* p, size_t n) {
    size_t done = 0;
    for (uint32_t idle = 0; done < n && idle < 1000;) {
        const lv1::Result r = call(lv1::kWriteVirtualUart, port, lpar_of(p + done), n - done);
        if (r.status) break;
        done += r.v[0];
        if (r.v[0]) idle = 0;
        else ++idle, delay_us(1000);
    }
    return done;
}

size_t vuart_read(uint64_t port, uint8_t* p, size_t n, uint32_t timeout_ms) {
    size_t done = 0;
    for (uint64_t waited = 0; done < n;) {
        const lv1::Result r = call(lv1::kReadVirtualUart, port, lpar_of(p + done), n - done);
        if (r.status) break;
        done += r.v[0];
        if (r.v[0]) continue;
        if (waited++ >= timeout_ms) break;
        delay_us(1000);
    }
    return done;
}

void vuart_drain(uint64_t port) {
    uint8_t scratch[64];
    while (vuart_read(port, scratch, sizeof(scratch), 0) == sizeof(scratch)) {}
}

struct AvIo {
    uint64_t port = 0;
    bool write(const uint8_t* p, size_t n) { return vuart_write(port, p, n) == n; }
    size_t read(uint8_t* p, size_t n, uint32_t timeout_ms) { return vuart_read(port, p, n, timeout_ms); }
    void sleep_ms(uint32_t ms) { delay_us(ms * 1000ull); }
};

AvIo g_av_io;
av::Manager<AvIo> g_av{g_av_io};
uint64_t g_sm_port = 2;

// --- address spaces: own virtual address space, HTAB entries through LV1 [htab.c, mm.c:138-193] ---

constexpr uint64_t kHpteValid = 1, kHpteSecondary = 2, kHpteBolted = 0x10;
constexpr uint64_t kRpnRefChange = 0x180, kRpnI = 0x20, kRpnM = 0x10, kRpnG = 0x08, kRpnN = 0x04;
constexpr uint32_t kMaxAspaces = 4096u;
constexpr uint32_t kFlagMask = 0x7Fu; // R, W, X, device, write combining, prot_none

uint64_t g_htab_mask = 0;
uint64_t g_next_vsid = 0x1000;

struct AspaceRec {
    hal::SoftPageTable pt;
    uint64_t vsid_base = 0;
};
static_assert(kUserVirtSize / 4096 <= hal::SoftPageTable::kMaxPages);
hal::AspaceRegistry<AspaceRec> g_aspaces;

hal::MemRegion g_mem_regions[1];
hal::BootModule g_boot_modules[hal::kMaxBootModules];

uint64_t wimg(uint32_t flags) {
    if (!(flags & hal::kMapDevice)) return kRpnM;
    return flags & hal::kMapWriteCombine ? kRpnI : kRpnI | kRpnG;
}

inline uint64_t hpte_v(uint64_t vsid, uint64_t va) { return (vsid << 12) | ((((va >> 12) & 0xFFFFu) >> 11) << 7); }
inline uint64_t hpte_hash(uint64_t vsid, uint64_t va) { return (vsid ^ ((va >> 12) & 0xFFFFu)) & g_htab_mask; }

// LV1 picks a free slot of the primary or secondary group, else evicts an unbolted entry [htab.c:44-91]
bool hpte_insert(uint64_t vsid, uint64_t va, uint64_t r, uint64_t* index = nullptr) {
    const lv1::Result res =
        call(lv1::kInsertHtabEntry, 0, hpte_hash(vsid, va) * 8u, hpte_v(vsid, va) | kHpteValid, r, kHpteBolted, 0);
    if (index) *index = res.v[0];
    return res.status == 0;
}

// The guest cannot read the HTAB, LV1 returns the first words of four entries [htab.c:93-127]
void hpte_remove(uint64_t vsid, uint64_t va) {
    const uint64_t want = hpte_v(vsid, va), hash = hpte_hash(vsid, va);
    for (uint64_t secondary = 0; secondary < 2; ++secondary) {
        const uint64_t group = ((secondary ? ~hash : hash) & g_htab_mask) * 8u;
        for (uint64_t i = 0; i < 8; i += 4) {
            const lv1::Result r = call(lv1::kReadHtabEntries, 0, group + i);
            if (r.status) continue;
            for (uint64_t k = 0; k < 4; ++k) {
                const uint64_t v = r.v[k];
                if ((v & kHpteValid) && (v & ~0x7Full) == want && !!(v & kHpteSecondary) == !!secondary)
                    call(lv1::kWriteHtabEntry, 0, group + i + k, 0, 0);
            }
        }
    }
}

void register_callbacks(const hal::KernelCallbacks* cb) {
    hal::ppc64::g_state.callbacks = cb;
    g_aspaces.init(cb, phys_ptr, kMaxAspaces);
}

hal::AspaceId aspace_create() {
    const hal::AspaceId id = g_aspaces.alloc();
    if (id == hal::kInvalidAspace) return id;
    AspaceRec* r = g_aspaces.get(id);
    if (!r->pt.init(hal::ppc64::g_state.callbacks, phys_ptr)) {
        g_aspaces.release(id);
        return hal::kInvalidAspace;
    }
    r->vsid_base = g_next_vsid;
    g_next_vsid += kUserSlbSegs;
    return id;
}

uint64_t vsid_base_for(hal::AspaceId id) {
    const AspaceRec* r = g_aspaces.get(id);
    return r ? r->vsid_base : 0;
}

inline uint64_t make_vsid(const AspaceRec& r, uint64_t va) { return r.vsid_base + (((va - kUserVirtBase) >> 28) & 3u); }

// VSIDs are never reused, so stale entries of a destroyed space are only evicted later
void aspace_destroy(hal::AspaceId id) {
    AspaceRec* r = g_aspaces.get(id);
    if (!r) return;
    r->pt.release(hal::ppc64::g_state.callbacks, phys_ptr);
    g_aspaces.release(id);
    hal::ppc64::load_user_slb(hal::ppc64::g_state.current_aspace);
}

bool aspace_map_page(hal::AspaceId id, hal::VirtAddr va, hal::PhysAddr pa, uint32_t flags) {
    AspaceRec* r = g_aspaces.get(id);
    if (!r || va < kUserVirtBase || va >= kUserVirtBase + kUserVirtSize) return false;
    const uint32_t idx = static_cast<uint32_t>((va - kUserVirtBase) >> 12);
    if (r->pt.get(idx, phys_ptr)) hpte_remove(make_vsid(*r, va), va);
    return r->pt.set(idx, flags ? (pa & ~0xFFFull) | (flags & kFlagMask) | 0x800u : 0, hal::ppc64::g_state.callbacks,
                     phys_ptr);
}

bool aspace_query_page(hal::AspaceId id, hal::VirtAddr va, hal::PhysAddr* out_pa, uint32_t* out_flags) {
    const AspaceRec* r = g_aspaces.get(id);
    if (!r || va < kUserVirtBase || va >= kUserVirtBase + kUserVirtSize) return false;
    const uint64_t e = r->pt.get(static_cast<uint32_t>((va - kUserVirtBase) >> 12), phys_ptr);
    if (!e) return false;
    if (out_pa) *out_pa = e & ~0xFFFull;
    if (out_flags) *out_flags = static_cast<uint32_t>(e & kFlagMask);
    return true;
}

bool htab_refill(uint64_t va, uint64_t status, bool is_dsi) {
    const AspaceRec* r = g_aspaces.get(hal::ppc64::g_state.current_aspace);
    if (!r || va < kUserVirtBase || va >= kUserVirtBase + kUserVirtSize) return false;
    const uint64_t e = r->pt.get(static_cast<uint32_t>((va - kUserVirtBase) >> 12), phys_ptr);
    if (!e) return false;
    const uint32_t flags = static_cast<uint32_t>(e & kFlagMask);
    if (flags & hal::kMapProtNone) return false;
    if (is_dsi && (status & (1ull << 25)) && !(flags & hal::kMapWrite)) return false;
    if (!is_dsi && !(flags & hal::kMapExec)) return false;
    const uint64_t pp = flags & hal::kMapWrite ? 2u : 3u;
    const uint64_t noexec = flags & hal::kMapExec ? 0 : kRpnN;
    return hpte_insert(make_vsid(*r, va), va, (e & ~0xFFFull) | kRpnRefChange | wimg(flags) | noexec | pp);
}

// Reads a word of a logical partition address outside the RMA through a temporary translation
constexpr uint64_t kPeekEa = 0x00000E0000000000ull, kPeekVsid = 0x800, kPeekSlbIndex = 4;

uint32_t lpar_read32(uint64_t lpar) {
    uint64_t index = 0;
    if (!hpte_insert(kPeekVsid, kPeekEa, (lpar & ~0xFFFull) | kRpnRefChange | kRpnI | kRpnG | kRpnN | 2u, &index))
        return 0xFFFFFFFFu;
    asm volatile("slbmte %0, %1; isync" : : "r"(kPeekVsid << 12), "r"(kPeekEa | (1ull << 27) | kPeekSlbIndex) : "memory");
    uint64_t msr = 0, dr = 0;
    uint32_t v = 0;
    asm volatile("mfmsr %1\n ori %2, %1, 0x10\n mtmsrd %2\n isync\n lwz %0, 0(%3)\n sync\n mtmsrd %1\n isync"
                 : "=&r"(v), "=&r"(msr), "=&r"(dr)
                 : "b"(kPeekEa | (lpar & 0xFFFu))
                 : "memory");
    asm volatile("slbie %0; isync" : : "r"(kPeekEa) : "memory");
    call(lv1::kWriteHtabEntry, 0, index, 0, 0);
    return v;
}

// --- interrupts: per thread status and mask words, outlets on plugs [interrupt.c:76-140, 675-760] ---

struct alignas(64) IrqBitmap {
    volatile uint64_t status;
    uint64_t unused1[3];
    volatile uint64_t mask;
    uint64_t unused2[3];
};
IrqBitmap g_irq_bmp{};
uint64_t g_irq_plugs = 0;
constexpr uint64_t kThread = 0;

inline uint64_t plug_bit(uint32_t plug) { return 1ull << (63u - plug); }

void irq_mask_update() {
    asm volatile("sync" ::: "memory");
    call(lv1::kDidUpdateInterruptMask, g_ppe_id, kThread);
}

// Plug 0 stays unused, IrqId 0 is no interrupt
uint32_t irq_connect(uint64_t outlet) {
    for (uint32_t plug = 1; plug < 64; ++plug) {
        if (g_irq_plugs & plug_bit(plug)) continue;
        if (call(lv1::kConnectIrqPlugExt, g_ppe_id, kThread, plug, outlet, 0).status) return 0;
        g_irq_plugs |= plug_bit(plug);
        return plug;
    }
    return 0;
}

bool irq_enable(hal::IrqId irq) {
    if (irq == 0 || irq > 63 || !(g_irq_plugs & plug_bit(irq))) return false;
    g_irq_bmp.mask = g_irq_bmp.mask | plug_bit(irq);
    irq_mask_update();
    return true;
}

// Masks the plug until the kernel opens it again, then signals the end of the interrupt
void on_external() {
    for (uint64_t pending = g_irq_bmp.status & g_irq_bmp.mask; pending; pending = g_irq_bmp.status & g_irq_bmp.mask) {
        const uint32_t plug = static_cast<uint32_t>(__builtin_clzll(pending));
        g_irq_bmp.mask = g_irq_bmp.mask & ~plug_bit(plug);
        irq_mask_update();
        call(lv1::kEndOfInterruptExt, g_ppe_id, kThread, plug);
        const hal::KernelCallbacks* cb = hal::ppc64::g_state.callbacks;
        if (cb && cb->on_irq) cb->on_irq(plug);
    }
}

// lv1_pause(0) returns on the decrementer or an unmasked plug, MSR.EE has no effect on it [setup.c:164-168]
void wait_for_interrupt() {
    call(lv1::kPause, 0);
    uint64_t msr = 0;
    asm volatile("mfmsr %0" : "=r"(msr));
    asm volatile("addi 1, 1, -512\n sync\n mtmsrd %0, 1\n isync\n mtmsrd %1, 1\n isync\n addi 1, 1, 512"
                 : : "r"(msr | hal::ppc64::kMsrEe), "r"(msr & ~hal::ppc64::kMsrEe) : "memory");
}

[[noreturn]] void ps3_halt() {
    for (;;) call(lv1::kPause, 1);
}

// --- power off and reboot through the system manager [ps3-sys-manager.c:625-698] ---

void sm_send(const uint8_t* packet) { vuart_write(g_sm_port, packet, sysmgr::kPacket); }

[[noreturn]] void sm_finish() {
    uint8_t p[sysmgr::kPacket];
    sysmgr::request_shutdown(p);
    sm_send(p);
    for (uint32_t tries = 0; tries < 100; ++tries) {
        uint8_t h[sysmgr::kHeader], payload[sysmgr::kPayload];
        if (vuart_read(g_sm_port, h, sizeof(h), 100) != sizeof(h)) continue;
        const size_t n = sysmgr::payload_size(h);
        if (!n || vuart_read(g_sm_port, payload, n, 100) != n) continue;
        if (sysmgr::is_shutdown_command(h, payload)) {
            sysmgr::response(p, 0);
            sm_send(p);
        }
    }
    ps3_halt();
}

void shutdown() {
    uint8_t p[sysmgr::kPacket];
    vuart_drain(g_sm_port);
    sysmgr::set_next_op(p, sysmgr::kSysShutdown, 0);
    sm_send(p);
    sm_finish();
}

void reboot() {
    uint8_t p[sysmgr::kPacket];
    vuart_drain(g_sm_port);
    sysmgr::set_attr(p, 0);
    sm_send(p);
    sysmgr::set_next_op(p, sysmgr::kLparReboot, 0);
    sm_send(p);
    sm_finish();
}

// RTC seconds since 2000 plus the offset the boot loader keeps [time.c:40-70, os-area.c:183, 754-783]
int64_t g_rtc_diff = 946684800;

uint64_t rtc_read_epoch() {
    const lv1::Result r = call(lv1::kGetRtc);
    return r.status ? 0 : static_cast<uint64_t>(static_cast<int64_t>(r.v[0]) + g_rtc_diff);
}

// --- RSX: local memory, one context, the XDR pool, boot console by LV1 blits [ps3fb.c:440-476, 985-1140] ---

constexpr uint64_t kDisplaySync = 0x101, kDisplayFlip = 0x102, kFbSetup = 0x600, kFbBlit = 0x601, kFbClose = 0x603;
constexpr uint64_t kSyncVsync = 2, kBlitWait = 1ull << 32;
constexpr uint64_t kIopteRw = 0xC000000000000000ull, kIopteM = 0x2000000000000000ull; // cell-regs.h CBE_IOPTE_*
constexpr uint64_t kFbCommandSize = 2u << 20, kFbStart = 64u << 10;
constexpr uint64_t kTileMaxSize = 0x80000, kZcullRamSize = 0x300000, kTileRegions = 15, kZcullRegions = 8;
constexpr uint32_t kDriverInfoVersion = 0x211;
constexpr uint64_t kDiVersion = 0, kDiMemorySize = 8, kDiIrqOutlet = 0x12b8;
constexpr uint64_t kDriverInfoSize = 128u << 10, kDmaControlSize = 64u << 10;

struct Rsx {
    uint64_t memory = 0, vram_lpar = 0, vram_size = 0;
    bool tiles = false;
    uint64_t context = 0, dma_control = 0, driver_info = 0, reports = 0, reports_size = 0;
    uint64_t xdr = 0, xdr_size = 0;
    uint32_t plug = 0;
    bool console = false;
} g_rsx;

hal::FbText g_text;
// GPU register pages for error recovery, the only lv1_gpu_device_map ids the driver gets: PGRAPH (BAR0 0x400000),
// PFIFO (0x2000), PBUS (0x88000) [ps3rsx_error.c:133-137]
constexpr uint64_t kRsxRegPages[] = {9, 14, 15};
constexpr uint32_t kRsxBaseRegions = 4;
hal::PlatformRegion g_rsx_regions[kRsxBaseRegions + sizeof(kRsxRegPages) / sizeof(kRsxRegPages[0])];
hal::PlatformDevice g_platform_devices[1];
uint32_t g_platform_device_count = 0;

// Local memory size in the driver_info of a throwaway context (LV1 4.46; 3.55 reports the 1 MiB)
uint64_t vram_probe_size() {
    const lv1::Result m = call(lv1::kGpuMemoryAllocate, 1u << 20, 0, 0, 0, 0);
    if (m.status) return 0;
    uint64_t size = 0;
    const lv1::Result c = call(lv1::kGpuContextAllocate, m.v[0], 0);
    if (!c.status) {
        size = lpar_read32(c.v[2] + kDiMemorySize);
        call(lv1::kGpuContextFree, c.v[0]);
    }
    call(lv1::kGpuMemoryFree, m.v[0]);
    return size == 0xFFFFFFFFu ? 0 : size;
}

// With the tile and ZCULL areas GameOS asks for (granted to OtherOS++), else without them as ps3fb
bool vram_try(uint64_t size) {
    g_rsx.tiles = true;
    lv1::Result r = call(lv1::kGpuMemoryAllocate, size, kTileMaxSize, kZcullRamSize, kTileRegions, kZcullRegions);
    if (r.status) {
        g_rsx.tiles = false;
        r = call(lv1::kGpuMemoryAllocate, size, 0, 0, 0, 0);
        if (r.status) return false;
    }
    g_rsx.memory = r.v[0];
    g_rsx.vram_lpar = r.v[1];
    g_rsx.vram_size = size;
    return true;
}

// The largest grant at 1 MiB granularity, or a fixed size in MiB
bool vram_alloc(uint64_t fixed_mb) {
    if (fixed_mb) return vram_try(fixed_mb << 20);
    uint64_t hi = vram_probe_size() >> 20, lo = 0;
    if (hi <= 1) {
        for (hi = 1; hi <= (4096u / 2) && vram_try(hi << 20); hi <<= 1) {
            call(lv1::kGpuMemoryFree, g_rsx.memory);
            lo = hi;
        }
        hi = hi > lo ? hi - 1 : lo;
    }
    while (lo < hi) {
        const uint64_t mid = (lo + hi + 1) / 2;
        if (vram_try(mid << 20)) {
            call(lv1::kGpuMemoryFree, g_rsx.memory);
            lo = mid;
        } else {
            hi = mid - 1;
        }
    }
    return lo && vram_try(lo << 20);
}

void console_blit() {
    uint32_t top = 0, bottom = 0;
    if (!g_rsx.console || !g_text.take_dirty(top, bottom)) return;
    const uint64_t pitch = g_text.stride * 4u, offset = top * pitch;
    call(lv1::kGpuContextAttribute, g_rsx.context, kFbBlit, offset, abi::kRsxIoBase + kFbStart + offset,
         kBlitWait | (uint64_t{g_text.width} << 16) | (bottom - top), pitch);
    for (uint64_t head = 0; head < 2; ++head) call(lv1::kGpuContextAttribute, g_rsx.context, kDisplayFlip, head, 0, 0, 0);
}

void console_write(const char* s, size_t n) {
    if (!g_rsx.console) return;
    g_text.write(s, n);
    console_blit();
}

void console_putc(char c) { console_write(&c, 1); }

void console_end() {
    if (!g_rsx.console) return;
    g_rsx.console = false;
    call(lv1::kGpuContextAttribute, g_rsx.context, kFbClose, 0, 0, 0, 0);
}

// Boot loader's AV multi out setting (u8), as the kernel before kexec stored it in / [os-area.c:194-215, 670-680]
uint64_t g_av_multi_out = 0;

uint32_t pick_mode() {
    uint64_t id = 0;
    if (hal::cmdline_uint(g_cmdline, "ps3av", id) && av::mode(static_cast<uint32_t>(id))) return static_cast<uint32_t>(id);
    return g_av.auto_mode(av::region(static_cast<uint32_t>(g_av_multi_out)));
}

// GPU, AV mode and the console frame; without it the kernel runs blind until a network console exists
void rsx_init(uint64_t rma_top) {
    if (call(lv1::kGpuOpen, 0).status) return;
    for (uint64_t head = 0; head < 2; ++head)
        if (call(lv1::kGpuContextAttribute, 0, kDisplaySync, head, kSyncVsync, 0, 0).status) return;
    uint64_t vram_mb = 0;
    hal::cmdline_uint(g_cmdline, "rsx_vram", vram_mb);
    if (!vram_alloc(vram_mb)) return;
    const lv1::Result c = call(lv1::kGpuContextAllocate, g_rsx.memory, 0);
    if (c.status) return;
    g_rsx.context = c.v[0], g_rsx.dma_control = c.v[1], g_rsx.driver_info = c.v[2];
    g_rsx.reports = c.v[3], g_rsx.reports_size = c.v[4];
    if (lpar_read32(g_rsx.driver_info + kDiVersion) != kDriverInfoVersion) return;
    g_rsx.plug = irq_connect(lpar_read32(g_rsx.driver_info + kDiIrqOutlet));

    // XDR pool at the top of the RMA, 1 MiB aligned, below 0x10000000 in the RSX IO space [ps3fb.c:1012-1019]
    uint64_t xdr_mb = 16;
    hal::cmdline_uint(g_cmdline, "rsx_xdr", xdr_mb);
    if (xdr_mb < 12) xdr_mb = 12;
    if (xdr_mb > 48) xdr_mb = 48;
    g_rsx.xdr_size = xdr_mb << 20;
    g_rsx.xdr = (rma_top - g_rsx.xdr_size) & ~((1ull << 20) - 1u);
    hal::ppc64::phys_zero(g_rsx.xdr, g_rsx.xdr_size);
    if (call(lv1::kGpuContextIomap, g_rsx.context, abi::kRsxIoBase, g_rsx.xdr, g_rsx.xdr_size, kIopteRw | kIopteM).status)
        return;

    g_rsx_regions[0] = {g_rsx.driver_info, kDriverInfoSize, hal::kMapDevice};
    g_rsx_regions[1] = {g_rsx.dma_control, kDmaControlSize, hal::kMapDevice};
    g_rsx_regions[2] = {g_rsx.reports, g_rsx.reports_size, hal::kMapDevice};
    g_rsx_regions[3] = {g_rsx.xdr, g_rsx.xdr_size, 0};
    hal::PlatformDevice& d = g_platform_devices[g_platform_device_count++];
    d.phys = g_rsx.vram_lpar;
    d.size = static_cast<uint32_t>(g_rsx.vram_size);
    d.irq = g_rsx.plug;
    d.kind = abi::kPlatformSonyRsx;
    d.map_flags = hal::kMapDevice | hal::kMapWriteCombine;
    d.regions = g_rsx_regions;
    d.region_count = kRsxBaseRegions;
    // all register pages or none, as ps3rsx_regs_init
    uint32_t pages = 0;
    for (const uint64_t dev_id : kRsxRegPages) {
        const lv1::Result r = call(lv1::kGpuDeviceMap, dev_id);
        if (r.status || !r.v[1]) break;
        g_rsx_regions[kRsxBaseRegions + pages++] = {r.v[0], r.v[1], hal::kMapDevice};
    }
    if (pages == sizeof(kRsxRegPages) / sizeof(kRsxRegPages[0])) d.region_count += pages;
    else
        for (uint32_t i = 0; i < pages; ++i) call(lv1::kGpuDeviceUnmap, kRsxRegPages[i]);
    const char compat[] = "sony,rsx";
    for (size_t i = 0; i < sizeof(compat); ++i) d.compat[i] = compat[i];

    g_av_io.port = repo::vuart_port(g_lpar_id, "avset", 0);
    vuart_drain(g_av_io.port);
    if (!g_av.init()) return;
    const uint32_t id = pick_mode();
    const av::Mode* m = av::mode(id);
    if (!m || kFbStart + uint64_t{m->width} * m->height * 4u > g_rsx.xdr_size || !g_av.set_mode(id)) return;
    if (call(lv1::kGpuContextAttribute, g_rsx.context, kFbSetup, g_rsx.xdr, kFbCommandSize, abi::kRsxIoBase, 0).status)
        return;
    g_text.width = m->width;
    g_text.height = m->height;
    g_text.stride = m->width;
    g_text.attach(static_cast<uintptr_t>(g_rsx.xdr + kFbStart));
    g_rsx.console = true;
    console_blit();
}

// The packages René's ps3rsx sends [ps3rsx_drv.h:108-173]; offsets of 0x001/0x102/0x10b address the context's
// own local memory and IO space, tile 0x300 and ZCULL 0x301 are range-checked by LV1 [lv1-rsx-allocations.md:78,121]
bool rsx_attribute_allowed(uint64_t attr) {
    static constexpr uint64_t kAllowed[] = {0x001, 0x003, 0x101, 0x102, 0x10a, 0x10b, 0x10c, 0x201, 0x300, 0x301};
    for (const uint64_t a : kAllowed)
        if (attr == a) return true;
    return false;
}

// Runs under the kernel lock: every op is one LV1 call that does not wait
int32_t platform_call(const hal::PlatformDevice& dev, abi::PlatformCall& pc, void* data) {
    if (dev.kind != abi::kPlatformSonyRsx || !g_rsx.context) return abi::kErrNotImpl;
    lv1::Result r{};
    switch (pc.op) {
    case abi::kRsxInfo:
        pc.ret[0] = g_av.mode_id;
        pc.ret[1] = 0;
        pc.ret[2] = abi::kRsxIoBase;
        pc.ret[3] = g_rsx.tiles ? 1u : 0u;
        return abi::kErrOk;
    case abi::kRsxAttribute:
        if (!rsx_attribute_allowed(pc.arg[0])) return abi::kErrPerm;
        console_end();
        r = call(lv1::kGpuContextAttribute, g_rsx.context, pc.arg[0], pc.arg[1], pc.arg[2], pc.arg[3], pc.arg[4]);
        break;
    case abi::kRsxIntr:
        r = call(lv1::kGpuContextIntr, g_rsx.context);
        pc.ret[0] = r.v[0];
        break;
    case abi::kRsxAvWrite:
        if (!av::display_packet_ok(static_cast<const uint8_t*>(data), pc.data_len) || pc.arg[0] >= pc.data_len)
            return abi::kErrPerm;
        console_end();
        r = call(lv1::kWriteVirtualUart, g_av_io.port, lpar_of(static_cast<const uint8_t*>(data) + pc.arg[0]),
                 pc.data_len - pc.arg[0]);
        pc.ret[0] = r.v[0];
        break;
    case abi::kRsxAvRead:
        r = call(lv1::kReadVirtualUart, g_av_io.port, lpar_of(data), pc.data_len);
        pc.ret[0] = r.v[0];
        break;
    default:
        return abi::kErrNotImpl;
    }
    pc.ret[3] = static_cast<uint64_t>(r.status);
    return r.status ? abi::kErrIo : abi::kErrOk;
}

void install_cell_vectors() {
    hal::ppc64::install_vectors();
    hal::ppc64::install_vector(0x500, hal_vec_ext);
    static constexpr uintptr_t kOther[] = {0xF00u, 0xF20u, 0x1300u, 0x1600u, 0x1700u, 0x1800u};
    for (const uintptr_t v : kOther) hal::ppc64::install_vector(v, hal_vec_prog);
}

uint32_t pci_read32(uint8_t, uint8_t, uint8_t, uint16_t) { return 0xFFFFFFFFu; }
void pci_write32(uint8_t, uint8_t, uint8_t, uint16_t, uint32_t) {}

} // namespace

// fdt: the copy start.S made of the device tree kexec passed, or 0
extern "C" [[noreturn]] void hal_main(uintptr_t fdt, uintptr_t) {
    hal::ppc64::g_state.hooks = {
        .vsid_base_for = vsid_base_for,
        .aspace_query_page = aspace_query_page,
        .htab_refill = htab_refill,
        .on_dec_poll = nullptr,
        .halt = ps3_halt,
        .dec_clear_msr_mask = hal::ppc64::kMsrEe,
        .cache_line_size = 128u,
        .on_external = on_external,
    };
    hal::ppc64::g_state.has_altivec = true; // Cell PPE: VMX, PVR 0x0070
    install_cell_vectors();

    hal::fdt::FdtView fdt_view;
    const bool have_fdt = fdt && hal::fdt::FdtView::parse(fdt, fdt_view);
    uint64_t fdt_tb = 0, fdt_ram = 0;
    if (have_fdt) {
        hal::fdt::copy_bootargs(fdt_view, g_cmdline, sizeof(g_cmdline));
        (void)hal::fdt::find_memory(fdt_view, 0, 16ull << 20, fdt_ram);
        fdt_view.walk([&](const hal::fdt::Node& n) {
            uint32_t len = 0;
            if (n.depth == 0) {
                if (const uint8_t* p = n.prop("linux,rtc_diff", &len); p && len == 8)
                    g_rtc_diff = static_cast<int64_t>(abi::rd_be64(p));
                if (const uint8_t* p = n.prop("linux,av_multi_out", &len); p && len == 1) g_av_multi_out = p[0];
            }
            if (n.device_type && hal::fdt::detail::str_eq(n.device_type, "cpu") && !fdt_tb)
                fdt_tb = n.prop_u32("timebase-frequency", 0);
        });
    }

    g_lpar_id = repo::current_lpar();
    g_ppe_id = call(lv1::kGetLogicalPpeId).v[0];
    const repo::Value tb = repo::tb_freq();
    g_timebase_hz = tb.ok && tb.v1 ? tb.v1 : fdt_tb;
    const repo::Value rm = repo::rm_size(g_lpar_id, g_ppe_id);
    const uint64_t rma = rm.ok && rm.v1 ? rm.v1 : fdt_ram;
    g_sm_port = repo::vuart_port(g_lpar_id, "sysmgr", 2);

    // Own address space for the user HTAB entries, 1 MiB HTAB, else 256 KiB [mm.c:138-193]
    for (uint64_t log2 = 20; log2 >= 18; --log2) {
        const lv1::Result vas = call(lv1::kConstructVirtualAddressSpace, log2, 2, (24ull << 56) | (16ull << 48));
        if (vas.status) continue;
        if (call(lv1::kSelectVirtualAddressSpace, vas.v[0]).status) {
            call(lv1::kDestructVirtualAddressSpace, vas.v[0]);
            continue;
        }
        g_htab_mask = vas.v[1] / 128u - 1u;
        break;
    }
    call(lv1::kConfigureIrqStateBitmap, g_ppe_id, kThread, lpar_of(&g_irq_bmp));

    const uint64_t kern_end = (reinterpret_cast<uint64_t>(_kernel_end) + 0xFFFFFu) & ~0xFFFFFull;
    if (g_htab_mask && g_timebase_hz && rma > kern_end) rsx_init(rma);
    const uint64_t usable_end = g_rsx.xdr ? g_rsx.xdr : rma;
    g_mem_regions[0] = hal::MemRegion{
        .base = kern_end,
        .size = usable_end > kern_end ? usable_end - kern_end : 0,
        .kind = hal::kMemUsable,
        .reserved = 0,
    };
    if (!g_htab_mask || !g_timebase_hz || !g_mem_regions[0].size) ps3_halt();

    const uint32_t mod_count = hal::fill_boot_modules(g_boot_modules);

    const hal::HalOps ops{
        .console_putc = console_putc,
        .console_write = console_write,
        .console_write_screen = g_rsx.console ? console_write : nullptr,
        .timer_now = hal::ppc64::timer_now,
        .timer_set_next = hal::ppc64::timer_set_next,
        .rtc_read_epoch = rtc_read_epoch,
        .register_callbacks = register_callbacks,
        .irq_enable = irq_enable,
        .aspace_create = aspace_create,
        .aspace_destroy = aspace_destroy,
        .aspace_map_page = aspace_map_page,
        .aspace_switch = hal::ppc64::aspace_switch,
        .phys_write = hal::ppc64::phys_write,
        .phys_zero = hal::ppc64::phys_zero,
        .icache_sync = hal::ppc64::icache_sync,
        .copy_from_user = hal::ppc64::copy_from_user,
        .copy_to_user = hal::ppc64::copy_to_user,
        .task_init_context = hal::ppc64::task_init_context,
        .ctx_get_retval = hal::ppc64::ctx_get_retval,
        .ctx_set_retval = hal::ppc64::ctx_set_retval,
        .ctx_set_tls = hal::ppc64::ctx_set_tls,
        .ctx_get_tls = hal::ppc64::ctx_get_tls,
        .ctx_store = hal::ppc64::ctx_store,
        .ctx_load = hal::ppc64::ctx_load,
        .ctx_reg = hal::ppc64::ctx_reg,
        .ctx_set_reg = hal::ppc64::ctx_set_reg,
        .ctx_set_step = hal::ppc64::ctx_set_step,
        .task_grant_io = hal::ppc64::task_grant_io,
        .task_set_current = hal::ppc64::task_set_current,
        .task_run_current = hal::ppc64::task_run_current,
        .pci_read32 = pci_read32,
        .pci_write32 = pci_write32,
        .cpu_id = hal::ppc64::cpu_id,
        .cpu_start = hal::ppc64::cpu_start,
        .ipi_send = hal::ppc64::ipi_send,
        .cpu_idle = hal::ppc64::cpu_idle,
        .halt = hal::ppc64::halt,
        .shutdown = shutdown,
        .reboot = reboot,
        .aspace_query_page = aspace_query_page,
        .rtc_unix_secs = rtc_read_epoch,
        .wait_for_interrupt = wait_for_interrupt,
        .platform_call = platform_call,
    };

    const hal::BootInfo boot{
        .abi_version = hal::kAbiVersion,
        .word_bits = 64,
        .boot_cpu_id = 0,
        .page_size = 4096,
        .platform_blob = have_fdt ? fdt : 0,
        .timer_freq_hz = g_timebase_hz,
        .user_vbase = kUserVirtBase,
        .user_vsize = kUserVirtSize,
        .mem_regions = g_mem_regions,
        .mem_region_count = 1,
        .modules = g_boot_modules,
        .module_count = mod_count,
        .cpu_count = 1,
        .idle_ticks = true,
        .console_kind = 0,
        .console_io_port = 0,
        .console_irq = 0,
        .reserved_pad = 0,
        .console_phys = 0,
        .blk_mmio_phys = 0,
        .net_mmio_phys = 0,
        .blk_io_port = 0,
        .net_io_port = 0,
        .blk_irq = 0,
        .net_irq = 0,
        .arch_name = "ppc64",
        .platform_name = "ps3",
        .pci_io_phys = 0,
        .call_frame = 32,
        .cmdline = g_cmdline,
        .platform_devices = g_platform_devices,
        .platform_device_count = g_platform_device_count,
        .console_flags = g_rsx.console ? abi::kConsoleScreenKeyboard : 0u,
    };

    kern_main(ops, boot);
}
