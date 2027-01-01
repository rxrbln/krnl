// PowerPC 64-bit POWER8 pseries (PAPR) HAL — supports both ppc64 (BE) and ppc64le (LE)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "hal/hal.h"
#include "hal/fdt.h"
#include "abi/endian.h"
#include "../common/ppc64_hal.h"
#include "../../common/aspace_registry.h"
#include "../../common/boot_mods.h"
#include "../../common/papr_nested.h"
#include "../../common/soft_page_table.h"

extern "C" {
extern char _kernel_end[];
void hal_trap_handler(hal::ppc64::TrapFrame64* frame) { hal::ppc64::trap_dispatch(frame); }
}

namespace {

using hal::ppc64::kUserSlbSegs;
using hal::ppc64::kUserVirtBase;
using hal::ppc64::kUserVirtSize;
using hal::ppc64::phys_ptr;

// PAPR hypercall numbers
constexpr uint64_t kHRemove       = 0x04u;
constexpr uint64_t kHEnter        = 0x08u;
constexpr uint64_t kHRead         = 0x0Cu;
constexpr uint64_t kHPutTermChar  = 0x58u;
constexpr uint64_t kHCede         = 0xE0u;
constexpr uint64_t kHSetMode      = 0x31Cu;

constexpr int64_t  kHSuccess      = 0;
constexpr int64_t  kHBusy         = 1;
constexpr int64_t  kHPtegFull     = -6;
constexpr uint64_t kHAvpn         = 1ULL << 61;

using hal::papr::hcall;

void console_write(const char* s, size_t n) {
    size_t i = 0;
    while (i < n) {
        const size_t chunk = (n - i > 16u) ? 16u : (n - i);
        uint64_t hi = 0, lo = 0;
        for (size_t k = 0; k < chunk; ++k) {
            const uint64_t b = static_cast<uint8_t>(s[i + k]);
            if (k < 8u) hi |= b << (56u - k * 8u);
            else        lo |= b << (56u - (k - 8u) * 8u);
        }
        int64_t rc;
        do { rc = hcall(kHPutTermChar, 0, chunk, hi, lo); } while (rc == kHBusy);
        i += chunk;
    }
}

void console_putc(char c) { console_write(&c, 1); }

// QEMU pseries default timebase frequency (overridden by FDT if present).
uint64_t g_timebase_hz = 512'000'000ULL;
uint64_t g_htab_mask   = (1ULL << (24u - 7u)) - 1ULL; // default 16 MiB HPT
uint32_t g_evict_slot  = 0;

// Monotonic VSID allocation per created address space (POWER8 has 50-bit VSIDs).
uint64_t g_next_vsid = 0x1000ULL;
constexpr uint32_t kMaxAspaces = 4096u;

struct AspaceRec {
    hal::SoftPageTable pt;
    uint64_t vsid_base = 0;
};
static_assert(kUserVirtSize / 4096 <= hal::SoftPageTable::kMaxPages);
hal::AspaceRegistry<AspaceRec> g_aspaces;

hal::MemRegion  g_mem_regions[1];
hal::BootModule g_boot_modules[hal::kMaxBootModules];
char            g_cmdline[256]{};

void register_callbacks(const hal::KernelCallbacks* cb) {
    hal::ppc64::g_state.callbacks = cb;
    g_aspaces.init(cb, phys_ptr, kMaxAspaces);
}

bool irq_enable(hal::IrqId) { return false; }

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
    return r ? r->vsid_base : 0ULL;
}

inline uint64_t make_vsid(const AspaceRec& r, uint64_t va) {
    const uint64_t seg = (va - kUserVirtBase) >> 28;
    return r.vsid_base + (seg & 3ULL);
}

void hpt_remove_va(const AspaceRec& r, uint64_t va) {
    const uint64_t vsid = make_vsid(r, va);
    const uint64_t pidx = (va >> 12) & 0xFFFFULL;
    const uint64_t hash = (vsid ^ pidx) & g_htab_mask;
    const uint64_t pteg_idx = hash * 8ULL;
    const uint64_t avpn = (vsid << 12) | ((pidx >> 11) << 7);
    for (uint64_t s = 0; s < 8u; ++s) {
        hcall(kHRemove, kHAvpn, pteg_idx + s, avpn);
    }
}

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
    if (r->pt.get(idx, phys_ptr)) hpt_remove_va(*r, va);
    const uint64_t val = flags ? ((pa & ~0xFFFULL) | (flags & 0x7Fu) | 0x800u) : 0ULL;
    return r->pt.set(idx, val, hal::ppc64::g_state.callbacks, phys_ptr);
}

bool aspace_query_page(hal::AspaceId id, hal::VirtAddr va, hal::PhysAddr* out_pa, uint32_t* out_flags) {
    const AspaceRec* r = g_aspaces.get(id);
    if (!r || va < kUserVirtBase || va >= kUserVirtBase + kUserVirtSize) return false;
    const uint64_t e = r->pt.get(static_cast<uint32_t>((va - kUserVirtBase) >> 12), phys_ptr);
    if (!e) return false;
    if (out_pa) *out_pa = e & ~0xFFFULL;
    if (out_flags) *out_flags = static_cast<uint32_t>(e & 0x7Fu);
    return true;
}

bool htab_refill(uint64_t va, uint64_t status, bool is_dsi) {
    const AspaceRec* r = g_aspaces.get(hal::ppc64::g_state.current_aspace);
    if (!r || va < kUserVirtBase || va >= kUserVirtBase + kUserVirtSize) return false;
    const uint64_t e = r->pt.get(static_cast<uint32_t>((va - kUserVirtBase) >> 12), phys_ptr);
    if (!e) return false;
    const uint32_t flags = static_cast<uint32_t>(e & 0x7Fu);
    if (flags & hal::kMapProtNone) return false;
    if (is_dsi && (status & (1ULL << 25)) && !(flags & hal::kMapWrite)) return false; // store to RO page
    if (!is_dsi && !(flags & hal::kMapExec)) return false; // instruction fetch from NX page
    const uint64_t pa = e & ~0xFFFULL;
    const uint64_t vsid = make_vsid(*r, va);
    const uint64_t pidx = (va >> 12) & 0xFFFFULL;
    const uint64_t hash = (vsid ^ pidx) & g_htab_mask;
    const uint64_t pteg_idx = hash * 8ULL;
    const uint64_t pte_hi = (vsid << 12) | ((pidx >> 11) << 7) | 1ULL;
    const uint64_t pp = (flags & hal::kMapWrite) ? 2ULL : 3ULL;
    const uint64_t noexec = (flags & hal::kMapExec) ? 0ULL : (1ULL << 2);
    const uint64_t wimg = (flags & hal::kMapDevice) ? ((1ULL << 5) | ((flags & hal::kMapWriteCombine) ? 0ULL : (1ULL << 3))) : (1ULL << 4);
    const uint64_t pte_lo = pa | (1ULL << 8) | (1ULL << 7) | wimg | noexec | pp;

    int64_t rc = hcall(kHEnter, 0, pteg_idx, pte_hi, pte_lo);
    if (rc == kHPtegFull) {
        const uint64_t victim = pteg_idx + (g_evict_slot++ & 7u);
        hcall(kHRemove, 0, victim, 0);
        rc = hcall(kHEnter, 0, pteg_idx, pte_hi, pte_lo);
    }
    return rc == kHSuccess;
}

[[noreturn]] void pseries_halt() { for (;;) hcall(kHCede); }
void shutdown() { hal::ppc64::halt(); }
void reboot() { hal::ppc64::halt(); }

void wait_for_interrupt() {
    // H_CEDE enables interrupts and returns when one is due. r1 is past the ELFv2 288-byte red zone meanwhile.
    register uint64_t r3 asm("r3") = kHCede;
    uint64_t msr = 0;
    asm volatile("mfmsr %0" : "=r"(msr));
    asm volatile("addi 1, 1, -512\n sc 1\n mtmsrd %1, 1\n isync\n addi 1, 1, 512" : "+r"(r3)
                 : "r"(msr & ~hal::ppc64::kMsrEe)
                 : "memory", "r0", "r4", "r5", "r6", "r7", "r8", "r9", "r10", "r11", "r12", "ctr", "xer", "cr0");
}

uint32_t pci_read32(uint8_t, uint8_t, uint8_t, uint16_t) { return 0xFFFFFFFFu; }
void pci_write32(uint8_t, uint8_t, uint8_t, uint16_t, uint32_t) {}

// --- Virtual machines (nested PAPR) ---

hal::papr::Nested g_nested;

hal::papr::Nested::Vcpu& nested_vcpu(hal::Vcpu& v) { return static_cast<hal::papr::Nested::Vcpu&>(v); }

bool vm_query_op(abi::VmCaps* out) {
    *out = abi::VmCaps{};
    if (!g_nested.available) return true;
    out->backend = abi::kVmBackendPaprNested;
    out->caps = abi::kVmCapNative | abi::kVmCapNestedPaging | abi::kVmCapIrqInject;
    out->max_vcpus = hw::papr::kGuestMaxVcpus;
    out->max_gpa = hal::papr::Nested::kMaxGpa;
    out->counter_hz = g_timebase_hz;
    return true;
}

hal::Vm* vm_create_op(uint32_t flags) { return flags ? nullptr : g_nested.create_vm(); }
void vm_destroy_op(hal::Vm& vm) { g_nested.destroy_vm(static_cast<hal::papr::Nested::Vm&>(vm)); }

bool vm_map_op(hal::Vm& vm, uint64_t gpa, hal::PhysAddr hpa, size_t pages, bool writable) {
    return g_nested.map(static_cast<hal::papr::Nested::Vm&>(vm), gpa, hpa, pages, writable, hpa == 0 && writable);
}

hal::Vcpu* vcpu_create_op(hal::Vm& vm) {
    return g_nested.create_vcpu(static_cast<hal::papr::Nested::Vm&>(vm));
}

bool vcpu_get_regs_op(hal::Vcpu& v, abi::VmRegs* out) { return g_nested.get_regs(nested_vcpu(v), out); }
bool vcpu_set_regs_op(hal::Vcpu& v, const abi::VmRegs& in) { return g_nested.set_regs(nested_vcpu(v), in); }

bool vcpu_mmio_write_info_op(hal::Vcpu& v, uint64_t* value, uint8_t* size, bool advance) {
    return g_nested.mmio_write_info(nested_vcpu(v), value, size, advance);
}

// The hypervisor above keeps the host's registers; the host's decrementer, which it stops meanwhile, limits the run.
// It is set again, since QEMU 11 gives it back negated.
bool vcpu_run_op(hal::Vcpu& v, abi::VmRun* run) {
    uint32_t dec = 0;
    asm volatile("mfspr %0, 22" : "=r"(dec));
    const uint64_t now = hal::ppc64::timer_now(), deadline = now + (static_cast<int32_t>(dec) > 0 ? dec : 0);
    const bool ok = g_nested.run(nested_vcpu(v), now, deadline, run);
    hal::ppc64::timer_set_next(deadline);
    return ok;
}

} // namespace

extern "C" [[noreturn]] void hal_main(uintptr_t dtb_pa) {
    // Set hypervisor exception endianness (ILE=1 for ppc64le, ILE=0 for ppc64 BE) and AIL=0.
    hcall(kHSetMode, 0, 2, 0, 0); // AIL = 0 (vectors at 0x0000)
#ifdef __LITTLE_ENDIAN__
    hcall(kHSetMode, 1, 4, 0, 0); // H_SET_MODE_RESOURCE_LE = 1 (little-endian interrupts)
#endif

    hal::ppc64::g_state.hooks = {
        .vsid_base_for = vsid_base_for,
        .aspace_query_page = aspace_query_page,
        .htab_refill = htab_refill,
        .on_dec_poll = nullptr,
        .halt = pseries_halt,
        .dec_clear_msr_mask = hal::ppc64::kMsrEe,
        .cache_line_size = 128u,
    };
    hal::ppc64::g_state.has_altivec = true;

    hal::ppc64::install_vectors();
    g_nested.callbacks = &hal::ppc64::g_state.callbacks;
    g_nested.phys_ptr = phys_ptr;

    // Probe the exact hypervisor-allocated HPT size via H_READ (works with or without FDT).
    uint64_t hpt_ptes = 1ULL << 14; // 256 KiB minimum (16384 PTEs)
    while (hpt_ptes < (1ULL << 30) && hcall(kHRead, 0, hpt_ptes) == kHSuccess) hpt_ptes <<= 1;
    g_htab_mask = (hpt_ptes / 8u) - 1u;

    uint64_t ram_end = 256ULL << 20;
    if (dtb_pa) {
        hal::fdt::FdtView fdt;
        if (hal::fdt::FdtView::parse(dtb_pa, fdt)) {
            hal::fdt::copy_bootargs(fdt, g_cmdline, sizeof(g_cmdline));
            (void)hal::fdt::find_memory(fdt, 0, 64ULL << 20, ram_end);
            fdt.walk([&](const hal::fdt::Node& n) {
                if (n.device_type && hal::fdt::detail::str_eq(n.device_type, "cpu")) {
                    g_timebase_hz = n.prop_u32("timebase-frequency", static_cast<uint32_t>(g_timebase_hz));
                    uint32_t len = 0;
                    if (const auto* pft = n.prop("ibm,pft-size", &len); pft && len >= 8) {
                        const uint32_t pft_shift = abi::rd_be32(pft + 4);
                        if (pft_shift >= 18 && pft_shift <= 46) g_htab_mask = (1ULL << (pft_shift - 7u)) - 1ULL;
                    }
                }
            });
        }
    }

    const uint64_t kern_end = (reinterpret_cast<uint64_t>(_kernel_end) + 0xFFFFFu) & ~0xFFFFFULL;
    const uint64_t usable_base = (kern_end > 0x02000000ULL) ? kern_end : 0x02000000ULL;
    // Keep the top 16 MiB clear of the FDT / SLOF / RTAS area.
    const uint64_t usable_end = (ram_end > usable_base + (32ULL << 20)) ? (ram_end - (16ULL << 20)) : ram_end;
    g_mem_regions[0] = hal::MemRegion{
        .base = usable_base,
        .size = usable_end - usable_base,
        .kind = hal::kMemUsable,
        .reserved = 0,
    };

    const uint32_t mod_count = hal::fill_boot_modules(g_boot_modules);

    g_nested.millisecond = g_timebase_hz / 1000u;
    g_nested.probe();

    const hal::HalOps ops{
        .console_putc = console_putc,
        .console_write = console_write,
        .console_write_screen = nullptr,
        .timer_now = hal::ppc64::timer_now,
        .timer_set_next = hal::ppc64::timer_set_next,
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
        .wait_for_interrupt = wait_for_interrupt,
        .vm_query = vm_query_op,
        .vm_create = vm_create_op,
        .vm_destroy = vm_destroy_op,
        .vm_map = vm_map_op,
        .vcpu_create = vcpu_create_op,
        .vcpu_get_regs = vcpu_get_regs_op,
        .vcpu_set_regs = vcpu_set_regs_op,
        .vcpu_run = vcpu_run_op,
        .vcpu_mmio_write_info = vcpu_mmio_write_info_op,
    };

    const hal::BootInfo boot{
        .abi_version = hal::kAbiVersion,
        .word_bits = 64,
        .boot_cpu_id = 0,
        .page_size = 4096,
        .platform_blob = dtb_pa,
        .timer_freq_hz = g_timebase_hz,
        .user_vbase = kUserVirtBase,
        .user_vsize = kUserVirtSize,
        .mem_regions = g_mem_regions,
        .mem_region_count = 1,
        .modules = g_boot_modules,
        .module_count = mod_count,
        .cpu_count = 1,
        .idle_ticks = true,
        .console_kind = 0, // HAL console (PAPR vterm)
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
#ifdef __LITTLE_ENDIAN__
        .arch_name = "ppc64le",
#else
        .arch_name = "ppc64",
#endif
        .platform_name = "pseries",
        .pci_io_phys = 0,
        .call_frame = 32, // back chain, CR, link register and TOC
        .cmdline = g_cmdline,
    };

    kern_main(ops, boot);
}
