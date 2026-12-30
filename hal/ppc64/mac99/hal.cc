// PowerPC 64-bit Mac99 (970) HAL (OpenPIC, SLB/HTAB MMU, UniNorth PCI)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "hal/hal.h"
#include "abi/endian.h"
#include "../common/ppc64_hal.h"
#include "../../common/aspace_registry.h"
#include "../../common/boot_mods.h"
#include "../../common/ieee1275.h"
#include "../../common/ofw_claim.h"
#include "../../common/rtc.h"
#include "../../common/soft_page_table.h"

extern "C" {
extern char hal_bootargs[]; // filled by start.S
extern char _kernel_end[];
void hal_trap_handler(hal::ppc64::TrapFrame64* frame) { hal::ppc64::trap_dispatch(frame); }
}

namespace {

using hal::ieee1275::kEsccCtrl;
using hal::ieee1275::kEsccPage;
using hal::ieee1275::mmio_r8;
constexpr hal::IrqId kConsoleIrq = 1;
using hal::ieee1275::console_putc;
using hal::ieee1275::console_write;
using hal::ieee1275::pci_read32;
using hal::ieee1275::pci_write32;
using hal::ieee1275::shutdown;
using hal::ieee1275::reboot;

using hal::ppc64::kUserSlbSegs;
using hal::ppc64::kUserVirtBase;
using hal::ppc64::kUserVirtSize;
using hal::ppc64::phys_ptr;

// QEMU mac99 PowerPC 970 timebase/decrementer frequency (~33 MHz on G5 / 25 MHz on mac99).
constexpr uint64_t kPpc64TimebaseHz = 25'000'000ULL;

// Each address space owns kUserSlbSegs consecutive VSIDs from kUserVsidBase; the kernel runs
// in real mode without VSIDs. The 970 implements a 65-bit virtual address (37-bit VSID).
constexpr uint64_t kUserVsidBase = 0x1000ULL, kVsidLimit = 1ULL << 37;
constexpr uint64_t kVsidIds = (kVsidLimit - kUserVsidBase) / kUserSlbSegs - 1u;
constexpr uint32_t kMaxAspaces = kVsidIds < 0xFFFFFFFFULL ? static_cast<uint32_t>(kVsidIds) : 0xFFFFFFFFu;

// Hashed page table, 2048 groups of 8 entries: a cache of the page tables of the address spaces, refilled on a miss.
alignas(262144) uint64_t g_htab[32768];

struct AspaceRec {
    hal::SoftPageTable pt;
};
static_assert(kUserVirtSize / 4096 <= hal::SoftPageTable::kMaxPages);
hal::AspaceRegistry<AspaceRec> g_aspaces;

hal::MemRegion  g_mem_regions[1];
hal::BootModule g_boot_modules[hal::kMaxBootModules];

void init_ppc64_mmu() {
    for (size_t i = 0; i < 32768; ++i) g_htab[i] = 0;
    const uint64_t sdr1 = reinterpret_cast<uint64_t>(&g_htab[0]) & ~0x3FFFFULL; // HTABSIZE=0 (256 KiB)
    asm volatile("sync; mtsdr1 %0; isync; slbia; isync" : : "r"(sdr1) : "memory");
}

void register_callbacks(const hal::KernelCallbacks* cb) {
    hal::ppc64::g_state.callbacks = cb;
    g_aspaces.init(cb, phys_ptr, kMaxAspaces);
}

// No driver for the interrupt controller yet: drivers of PCI devices poll.
bool irq_enable(hal::IrqId irq) { return irq == kConsoleIrq; }

hal::BootClock g_clock;
uint64_t rtc_read_epoch() {
    return g_clock.now(hal::ieee1275::cuda_get_time, hal::ppc64::timer_now(), static_cast<uint32_t>(kPpc64TimebaseHz));
}

hal::AspaceId aspace_create() {
    const hal::AspaceId id = g_aspaces.alloc();
    if (id == hal::kInvalidAspace || g_aspaces.get(id)->pt.init(hal::ppc64::g_state.callbacks, phys_ptr)) return id;
    g_aspaces.release(id);
    return hal::kInvalidAspace;
}

uint64_t vsid_base_for(hal::AspaceId id) {
    return g_aspaces.get(id) ? (kUserVsidBase + static_cast<uint64_t>(id) * kUserSlbSegs) : 0ULL;
}

inline uint64_t make_vsid(hal::AspaceId id, uint64_t va) {
    const uint64_t seg = (va - kUserVirtBase) >> 28; // 0..3 (256 MiB segments)
    return kUserVsidBase + static_cast<uint64_t>(id) * kUserSlbSegs + (seg & 3ULL);
}

void aspace_destroy(hal::AspaceId id) {
    AspaceRec* r = g_aspaces.get(id);
    if (!r) return;
    const uint64_t vsid_base = make_vsid(id, kUserVirtBase);
    asm volatile("ptesync" ::: "memory");
    for (size_t i = 0; i < 32768; i += 2) {
        if ((g_htab[i] & 1ULL) == 0) continue;
        const uint64_t vsid = g_htab[i] >> 12;
        if (vsid < vsid_base || vsid >= vsid_base + kUserSlbSegs) continue;
        // Page index: low 11 bits from the PTEG hash, high 5 bits from the AVPN.
        const uint64_t pteg = (i / 16u) ^ (((g_htab[i] & 2ULL) != 0) ? 0x7FFULL : 0ULL);
        const uint64_t pidx = ((pteg ^ vsid) & 0x7FFULL) | (((g_htab[i] >> 7) & 0x1FULL) << 11);
        const uint64_t va = kUserVirtBase + ((vsid - vsid_base) << 28) + (pidx << 12);
        g_htab[i] = 0; // word 1 stays: once V drops, a concurrent insert may take the slot
        asm volatile("ptesync; tlbie %0" : : "r"(va) : "memory");
    }
    // The ID, and with it the VSIDs, becomes reusable only after the TLB is clean.
    asm volatile("eieio; tlbsync; ptesync" ::: "memory");
    r->pt.release(hal::ppc64::g_state.callbacks, phys_ptr);
    g_aspaces.release(id);
    hal::ppc64::load_user_slb(hal::ppc64::g_state.current_aspace); // drops the segments of id, the running task keeps its own
}

size_t page_index(hal::VirtAddr va) { return static_cast<size_t>(va - kUserVirtBase) >> 12; }

bool aspace_query_page(hal::AspaceId aspace, hal::VirtAddr va, hal::PhysAddr* out_pa, uint32_t* out_flags) {
    const AspaceRec* r = g_aspaces.get(aspace);
    if (!r || (va & 0xFFF) != 0 || va < kUserVirtBase || va >= kUserVirtBase + kUserVirtSize) return false;
    const uint64_t e = r->pt.get(page_index(va), phys_ptr);
    if (!e) return false;
    if (out_pa) *out_pa = static_cast<hal::PhysAddr>(e & ~0xFFFULL);
    if (out_flags) {
        const uint32_t fl = static_cast<uint32_t>(e) & 0x7Fu;
        *out_flags = (fl & hal::kMapProtNone)
                         ? hal::kMapProtNone
                         : (hal::kMapRead | hal::kMapExec | (fl & (hal::kMapWrite | hal::kMapDevice | hal::kMapWriteCombine)));
    }
    return true;
}

void tlb_invalidate(uint64_t va) {
    asm volatile("ptesync; tlbie %0; eieio; tlbsync; ptesync" : : "r"(va) : "memory");
}

// Puts page table entry e of va into the hashed table, or takes va out of it if e is 0.
void htab_set(hal::AspaceId aspace, uint64_t va, uint64_t e) {
    const uint64_t vsid = make_vsid(aspace, va), page = (va >> 12) & 0xFFFFULL;
    const uint64_t avpn = (((vsid << 16) | page) >> 11) << 7;
    uint64_t* const group = &g_htab[static_cast<size_t>((vsid ^ page) & 0x7FFu) * 16u];
    uint64_t* at = nullptr;
    for (size_t i = 0; i < 8; ++i) {
        uint64_t* const p = &group[i * 2];
        if ((*p & 1ULL) != 0 && (*p & ~0x7FULL) == avpn) {
            *p = 0;
            tlb_invalidate(va);
        }
        if ((*p & 1ULL) == 0 && !at) at = p;
    }
    if (!e) return;
    if (!at) {
        static uint32_t next = 0;
        at = &group[(next++ & 7u) * 2];
        // Segment and page of the old entry: the group gives the low 11 bits of the page, the tag the others.
        const uint64_t old_vsid = *at >> 12;
        const uint64_t old_page = ((vsid ^ page ^ old_vsid) & 0x7FFULL) | (((*at >> 7) & 0x1FULL) << 11);
        *at = 0;
        tlb_invalidate(kUserVirtBase + (((old_vsid - kUserVsidBase) % kUserSlbSegs) << 28) + (old_page << 12));
    }
    const uint32_t flags = static_cast<uint32_t>(e) & 0xFFFu;
    // MMIO: I|G; write-combining: I only (unguarded, stores may be gathered); memory: M.
    const uint64_t wimg = (flags & hal::kMapDevice) ? ((flags & hal::kMapWriteCombine) ? 0x20ULL : 0x28ULL) : 0x10ULL;
    const uint64_t pp = (flags & hal::kMapWrite) ? 2ULL : 3ULL;
    at[1] = (e & ~0xFFFULL) | (1ULL << 8) | (1ULL << 7) | wimg | pp; // R and C are set already
    asm volatile("eieio" ::: "memory");
    at[0] = avpn | 1ULL; // V=1, H=0, L=0 (4 KiB)
    asm volatile("ptesync" ::: "memory");
}

bool aspace_map_page(hal::AspaceId aspace, hal::VirtAddr va, hal::PhysAddr pa, uint32_t flags) {
    AspaceRec* r = g_aspaces.get(aspace);
    if (!r || va < kUserVirtBase || va >= kUserVirtBase + kUserVirtSize) return false;
    const uint64_t e = flags ? (static_cast<uint64_t>(pa) & ~0xFFFULL) | (flags & 0x7Fu) : 0;
    if (!r->pt.set(page_index(va), e, hal::ppc64::g_state.callbacks, phys_ptr)) return false;
    htab_set(aspace, va & ~0xFFFULL, (flags & hal::kMapProtNone) ? 0ULL : e);
    return true;
}

// A miss of the hashed table (status: DSISR or SRR1) for a page that is mapped.
bool htab_refill(uint64_t va, uint64_t status, bool /*is_dsi*/) {
    const hal::AspaceId cur = hal::ppc64::g_state.current_aspace;
    const AspaceRec* r = g_aspaces.get(cur);
    if (!r || (status & 0x40000000ULL) == 0 || va < kUserVirtBase || va >= kUserVirtBase + kUserVirtSize) return false;
    const uint64_t e = r->pt.get(page_index(va), phys_ptr);
    if (!e || (e & hal::kMapProtNone) != 0) return false;
    htab_set(cur, va & ~0xFFFULL, e);
    return true;
}

void on_dec_poll() {
    // The ESCC has no routed interrupt here. Sample RR0 without consuming data.
    const auto* cb = hal::ppc64::g_state.callbacks;
    if (cb && cb->on_irq && (mmio_r8(kEsccCtrl) & 1u)) cb->on_irq(kConsoleIrq);
}

void wait_for_interrupt() {
    // The interrupt handler puts its frame below r1, past the red zone.
    uint64_t msr;
    asm volatile("mfmsr %0" : "=r"(msr));
    // It may also wake up without one, so interrupts are masked again here.
    const uint64_t mask = hal::ppc64::kMsrPow | hal::ppc64::kMsrEe;
    asm volatile("addi 1, 1, -512; sync; mtmsrd %0; isync; mtmsrd %1; isync; addi 1, 1, 512"
                 : : "r"(msr | mask), "r"(msr & ~mask) : "memory");
}

} // namespace

extern "C" void hal_ofw_call(uint32_t* args);
extern char _kernel_start[];

extern "C" [[noreturn]] void hal_main(uint64_t of_entry) {
    // Flatten OpenBIOS's device tree into memory claimed from it before taking over vectors/MMU, and keep it right
    // after the kernel image, where usable memory then starts behind it.
    const uint64_t kern_end = (reinterpret_cast<uint64_t>(_kernel_end) + 0xFFFFFu) & ~0xFFFFFULL;
    hal::ofw::ClaimedTree tree;
    if (of_entry) {
        const hal::ofw::ClaimRange range{0x4000u, 0xfffff000u, reinterpret_cast<uint64_t>(_kernel_start), kern_end};
        tree = hal::ofw::flatten_claimed<uint32_t>(hal_ofw_call, kern_end, range);
        if (tree.size && tree.base != kern_end)
            memmove(reinterpret_cast<void*>(kern_end), reinterpret_cast<const void*>(uintptr_t{tree.base}), tree.size);
    }
    uint32_t fdt_size = tree.size;

    hal::ppc64::g_state.hooks = {
        .vsid_base_for = vsid_base_for,
        .aspace_query_page = aspace_query_page,
        .htab_refill = htab_refill,
        .on_dec_poll = on_dec_poll,
        .halt = nullptr,
        .dec_clear_msr_mask = hal::ppc64::kMsrPow | hal::ppc64::kMsrEe,
        .cache_line_size = 32u,
    };

    hal::ppc64::install_vectors();

    // Nap, not doze, when MSR.POW is set: the 970 keeps the decrementer running.
    uint64_t hid0;
    asm volatile("mfspr %0, 1008" : "=r"(hid0));
    hid0 = (hid0 & ~(5ULL << 54)) | (1ULL << 54);
    asm volatile("sync; mtspr 1008, %0; mfspr %0, 1008; mfspr %0, 1008; mfspr %0, 1008; isync" : "+r"(hid0) : : "memory");

    init_ppc64_mmu();

    // Usable from behind the device tree to the top of RAM: the Open Firmware memory node, else 128 MiB.
    uint64_t fdt_bytes = (uint64_t{fdt_size} + 4095u) & ~4095ULL;
    uint64_t ram_end = 128ULL << 20;
    hal::fdt::FdtView fdt;
    if (fdt_size && hal::fdt::FdtView::parse(static_cast<uintptr_t>(kern_end), fdt))
        (void)hal::fdt::find_memory(fdt, 0, kern_end + fdt_bytes, ram_end);
    if (kern_end + fdt_bytes > ram_end) fdt_size = 0, fdt_bytes = 0;
    if (tree.tried && !fdt_size) {
        static constexpr char kNone[] = "[hal] Open Firmware device tree: no memory for it: none\n";
        console_write(kNone, sizeof(kNone) - 1u);
    }
    g_mem_regions[0] = hal::MemRegion{
        .base = kern_end + fdt_bytes,
        .size = ram_end - kern_end - fdt_bytes,
        .kind = hal::kMemUsable,
        .reserved = 0,
    };

    hal::ppc64::g_state.has_altivec = hal::ppc64::detect_altivec();
    const uint32_t mod_count = hal::fill_boot_modules(g_boot_modules);

    const hal::HalOps ops{
        .console_putc = console_putc,
        .console_write = console_write,
        .console_write_screen = nullptr,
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
    };

    hal::PhysAddr blk_mmio_phys = 0, net_mmio_phys = 0;
    hal::ieee1275::probe_uninorth_virtio(&blk_mmio_phys, &net_mmio_phys);

    const hal::BootInfo boot{
        .abi_version = hal::kAbiVersion,
        .word_bits = 64,
        .boot_cpu_id = 0,
        .page_size = 4096,
        .platform_blob = fdt_size ? static_cast<hal::PhysAddr>(kern_end) : 0u,
        .timer_freq_hz = kPpc64TimebaseHz,
        .user_vbase = kUserVirtBase,
        .user_vsize = kUserVirtSize,
        .mem_regions = g_mem_regions,
        .mem_region_count = 1,
        .modules = g_boot_modules,
        .module_count = mod_count,
        .cpu_count = 1,
        .idle_ticks = true,
        .console_kind = 4, // kConsoleEsccMmio
        .console_io_port = 0,
        .console_irq = kConsoleIrq,
        .reserved_pad = 0,
        .console_phys = kEsccPage,
        .blk_mmio_phys = blk_mmio_phys,
        .net_mmio_phys = net_mmio_phys,
        .blk_io_port = 0,
        .net_io_port = 0,
        .blk_irq = 0,
        .net_irq = 0,
        .arch_name = "ppc64",
        .platform_name = "mac99",
        .pci_io_phys = hal::ieee1275::kUniNorthPciIo,
        .call_frame = 32, // back chain, CR, link register and TOC
        .cmdline = hal_bootargs,
    };

    kern_main(ops, boot);
}
