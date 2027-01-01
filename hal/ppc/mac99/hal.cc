// PowerPC 32-bit Mac99 HAL (OpenPIC, Zilog SCC, BAT/hash MMU, UniNorth PCI)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "hal/hal.h"
#include "abi/endian.h"
#include "abi/syscall.h"
#include "../../common/ppc_fpu.h"
#include "../../common/boot_mods.h"
#include "../../common/ieee1275.h"
#include "../../common/rtc.h"
#include "../../common/usercopy.h"
#include "../../common/fdt_platform.h"
#include "../common/hashed_mmu.h"

extern "C" {
extern uint8_t _kernel_end[];
extern char _trap_stack_top[];

void hal_vec_dsi();
void hal_vec_isi();
void hal_vec_prog();
void hal_vec_dec();
void hal_vec_sc();
void hal_vec_trace();
[[noreturn]] void hal_enter_user_mode_asm(uint32_t entry, uint32_t user_sp, uint32_t arg0, uint32_t srr1);
}

namespace {

using hal::ieee1275::kEsccPage;
constexpr hal::IrqId kConsoleIrq = 1;
constexpr uintptr_t kEsccCtrl = kEsccPage + 0x20;
inline uint8_t mmio_r8(uintptr_t addr) { return *reinterpret_cast<const volatile uint8_t*>(addr); }
using hal::ieee1275::console_putc;
using hal::ieee1275::console_write;
using hal::ieee1275::pci_read32;
using hal::ieee1275::pci_write32;
using hal::ieee1275::shutdown;
using hal::ieee1275::reboot;

// QEMU mac99 PowerPC timebase/decrementer frequency (~25 MHz on G4/7400).
constexpr uint64_t kPpcTimebaseHz = 25'000'000ULL;

constexpr uintptr_t kPhysMapBase  = 0xC0000000u; // Higher-half direct map via IBAT0/DBAT0
using hal::ppc::kUserVirtBase, hal::ppc::kUserVirtSize, hal::ppc::kDevAperture;
using hal::ppc::g_htab, hal::ppc::htab_bytes, hal::ppc::init_htab;
using hal::ppc::aspace_create, hal::ppc::aspace_destroy, hal::ppc::aspace_map_page, hal::ppc::aspace_query_page;
using hal::ppc::aspace_switch, hal::ppc::translate_user_page;

constexpr uint32_t kDirectMap = 256u * 1024 * 1024; // IBAT0/DBAT0
uint32_t g_ram_size = 128u * 1024 * 1024;           // without a device tree
uint32_t low_ram() { return g_ram_size < kDirectMap ? g_ram_size : kDirectMap; }

hal::MemRegion g_mem_regions[2];
hal::ppc::PageWindow g_window; // RAM from kDirectMap on
hal::BootModule g_boot_modules[hal::kMaxBootModules];

uint64_t timer_now() {
    uint32_t hi1, lo, hi2;
    do {
        asm volatile("mftbu %0" : "=r"(hi1));
        asm volatile("mftb  %0" : "=r"(lo));
        asm volatile("mftbu %0" : "=r"(hi2));
    } while (hi1 != hi2);
    return (static_cast<uint64_t>(hi1) << 32) | lo;
}

void timer_set_next(uint64_t deadline_ticks) {
    const uint64_t now = timer_now();
    uint64_t delta = (deadline_ticks > now) ? (deadline_ticks - now) : 1;
    if (delta > 0x7FFFFFFFULL) delta = 0x7FFFFFFFULL;
    const uint32_t dec = static_cast<uint32_t>(delta);
    asm volatile("mtdec %0" : : "r"(dec));
}

void install_vector(uintptr_t vec_addr, void (*handler)()) {
    const uint32_t addr = reinterpret_cast<uint32_t>(handler) - kPhysMapBase; // real-mode physical target
    const uintptr_t va = kPhysMapBase + vec_addr;
    auto* dst = reinterpret_cast<volatile uint32_t*>(va);
    dst[0] = 0x7C1043A6u;                         // mtsprg 0, r0
    dst[1] = 0x7C0902A6u;                         // mfctr  r0
    dst[2] = 0x7C1143A6u;                         // mtsprg 1, r0
    dst[3] = 0x3C000000u | ((addr >> 16) & 0xFFFFu); // lis r0, addr@h
    dst[4] = 0x60000000u | (addr & 0xFFFFu);      // ori r0, r0, addr@l
    dst[5] = 0x7C0903A6u;                         // mtctr  r0
    dst[6] = 0x4E800420u;                         // bctr

    for (size_t i = 0; i < 32; i += 4) {
        asm volatile("dcbf 0, %0; sync; icbi 0, %0" : : "r"(va + i) : "memory");
    }
    asm volatile("isync" ::: "memory");
}

void init_ppc_mmu() {
    // Keep IBAT0/DBAT0 (set by start.S for 0xC0000000..0xD0000000) active; configure DBAT1/DBAT2.
    const uint32_t zero = 0;
    asm volatile(
        "mtibatu 1, %0; mtibatl 1, %0\n"
        "mtibatu 2, %0; mtibatl 2, %0\n"
        "mtibatu 3, %0; mtibatl 3, %0\n"
        "mtdbatu 1, %0; mtdbatl 1, %0\n"
        "mtdbatu 2, %0; mtdbatl 2, %0\n"
        "mtdbatu 3, %0; mtdbatl 3, %0\n"
        "isync\n"
        : : "r"(zero));

    // IBAT0/DBAT0: [0xC0000000, 0xD0000000) -> [0, 256 MiB) RAM, Supervisor-only (Vs=1, Vp=0), RW.
    const uint32_t bat0u = 0xC0001FFEu; // BEPI=0xC0000000, BL=256M (0x7FF << 2), Vs=1, Vp=0
    const uint32_t bat0l = 0x00000002u; // BRPN=0, WIMG=0000, PP=2 (RW)
    // DBAT1: [0x80000000, 0x90000000) 256 MiB KeyLargo MMIO, Supervisor-only, CI+G, RW.
    const uint32_t bat1u = 0x80001FFEu;
    const uint32_t bat1l = 0x8000002Au; // WIMG=0101 (I|G), PP=2
    // DBAT2: [0xF0000000, 0x100000000) 256 MiB UniNorth PCI config space, Supervisor-only, CI+G, RW.
    const uint32_t bat2u = 0xF0001FFEu, bat2l = 0xF000002Au;

    asm volatile(
        "mtibatl 0, %0; mtibatu 0, %1\n"
        "mtdbatl 0, %0; mtdbatu 0, %1\n"
        "mtdbatl 1, %2; mtdbatu 1, %3\n"
        "mtdbatl 2, %4; mtdbatu 2, %5\n"
        "isync\n"
        : : "r"(bat0l), "r"(bat0u), "r"(bat1l), "r"(bat1u), "r"(bat2l), "r"(bat2u));

    const uint32_t size = htab_bytes(g_ram_size);
    init_htab(kPhysMapBase, (low_ram() - size) & ~(size - 1u), size, g_ram_size);

    // Enable IR | DR (MMU on in supervisor mode).
    uint32_t msr;
    asm volatile("mfmsr %0" : "=r"(msr));
    msr |= 0x0030u; // IR | DR
    asm volatile("mtmsr %0; isync" : : "r"(msr) : "memory");
}

uintptr_t phys_ptr(hal::PhysAddr pa) { return pa < low_ram() ? (kPhysMapBase + static_cast<uintptr_t>(pa)) : 0u; }

uintptr_t ram_ptr(hal::PhysAddr pa) {
    return pa < kDirectMap ? kPhysMapBase + static_cast<uintptr_t>(pa) : g_window.map(pa, 0);
}
void* high_page(hal::PhysAddr pa) { return reinterpret_cast<void*>(g_window.map(pa, 1)); }

void phys_write(hal::PhysAddr pa, const void* src, size_t len) {
    if (pa < kDirectMap && len <= kDirectMap - pa) return hal::phys_write_bytes(pa, src, len, ram_ptr);
    const auto* s = static_cast<const uint8_t*>(src);
    hal::each_phys_page(pa, len, ram_ptr, [&](uintptr_t at, size_t n) {
        memcpy(reinterpret_cast<void*>(at), s, n);
        s += n;
    });
}

void icache_sync(hal::PhysAddr pa, size_t len) {
    hal::each_phys_page(pa, len, ram_ptr, [](uintptr_t base, size_t n) {
        const uintptr_t start = base & ~31u, end = base + n;
        for (uintptr_t a = start; a < end; a += 32) asm volatile("dcbst 0, %0" : : "r"(a) : "memory");
        asm volatile("sync" ::: "memory");
        for (uintptr_t a = start; a < end; a += 32) asm volatile("icbi 0, %0" : : "r"(a) : "memory");
        asm volatile("sync; isync" ::: "memory");
    });
}

void phys_zero(hal::PhysAddr pa, size_t len) {
    hal::each_phys_page(pa, len, ram_ptr, [](uintptr_t at, size_t n) { memset(reinterpret_cast<void*>(at), 0, n); });
}

bool copy_from_user(void* dst, hal::VirtAddr src_user, size_t len) {
    return hal::user_range_valid(src_user, len, kUserVirtBase, kUserVirtSize) &&
           hal::copy_from_user_pages<4096u>(dst, src_user, len, translate_user_page, ram_ptr);
}

bool copy_to_user(hal::VirtAddr dst_user, const void* src, size_t len) {
    return hal::user_range_valid(dst_user, len, kUserVirtBase, kUserVirtSize) &&
           hal::copy_to_user_pages<4096u>(dst_user, src, len, translate_user_page, ram_ptr);
}

struct TrapFrame {
    uint32_t r[32];
    uint32_t lr, ctr, cr, xer, srr0, srr1, vector, pad;
};

static_assert(sizeof(TrapFrame) <= sizeof(hal::TaskContext), "TaskContext too small");
const hal::KernelCallbacks* g_callbacks = nullptr;
TrapFrame* g_current_task = nullptr;
hal::AspaceId g_current_aspace = hal::kInvalidAspace;

hal::BootClock g_clock;
uint64_t rtc_read_epoch() {
    return g_clock.now(hal::ieee1275::cuda_get_time, timer_now(), static_cast<uint32_t>(kPpcTimebaseHz));
}

void register_callbacks(const hal::KernelCallbacks* callbacks) {
    g_callbacks = callbacks;
    hal::ppc::g_aspaces.init(callbacks, phys_ptr, hal::ppc::kMaxAspaces);
}
// No driver for the interrupt controller yet: drivers of PCI devices poll.
bool irq_enable(hal::IrqId irq) { return irq == kConsoleIrq; }

constexpr uint32_t kMsrVec = 1u << 25;
bool g_has_altivec = false;

bool detect_altivec() {
    uint32_t pvr = 0;
    asm volatile("mfspr %0, 287" : "=r"(pvr));
    const uint16_t ver = static_cast<uint16_t>(pvr >> 16);
    return ver == 0x000Cu || ver == 0x800Cu || (ver >= 0x8000u && ver <= 0x8004u) ||
           ver == 0x0039u || ver == 0x003Cu || ver == 0x0044u || ver == 0x0045u;
}

void task_init_context(hal::TaskContext* ctx, hal::VirtAddr entry, hal::VirtAddr user_sp, hal::Word arg0) {
    auto* f = reinterpret_cast<TrapFrame*>(ctx->storage);
    auto* bytes = reinterpret_cast<uint8_t*>(f);
    for (size_t i = 0; i < sizeof(TrapFrame); ++i) bytes[i] = 0;
    ctx->fpu_valid = 0;
    ctx->altivec.valid = 0;
    ctx->step = false;
    f->r[1] = static_cast<uint32_t>(user_sp);
    f->r[3] = static_cast<uint32_t>(arg0);
    f->srr0 = static_cast<uint32_t>(entry);
    f->srr1 = 0x0000F030u | (g_has_altivec ? kMsrVec : 0u); // EE | PR | FP | ME | IR | DR | (VEC)
}

// Saved user registers in report order for kernel fault logs.
constexpr uint32_t kMsrSe = 0x400; // trap after the next instruction

constexpr hal::RegDesc kCtxRegs[] = {
    {"pc", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, srr0)), 4, hal::RegRole::kPc},
    {"sp", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[1])), 4, hal::RegRole::kSp},
    {"lr", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, lr)), 4, hal::RegRole::kRa},
    {"r0", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[0])), 4, hal::RegRole::kGp},
    {"r2", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[2])), 4, hal::RegRole::kGp},
    {"r3", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[3])), 4, hal::RegRole::kGp},
    {"r4", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[4])), 4, hal::RegRole::kGp},
    {"r5", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[5])), 4, hal::RegRole::kGp},
    {"r6", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[6])), 4, hal::RegRole::kGp},
    {"r7", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[7])), 4, hal::RegRole::kGp},
    {"r8", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[8])), 4, hal::RegRole::kGp},
    {"r9", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[9])), 4, hal::RegRole::kGp},
    {"r10", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[10])), 4, hal::RegRole::kGp},
    {"r11", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[11])), 4, hal::RegRole::kGp},
    {"r12", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[12])), 4, hal::RegRole::kGp},
    {"r13", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[13])), 4, hal::RegRole::kGp},
    {"r14", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[14])), 4, hal::RegRole::kGp},
    {"r15", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[15])), 4, hal::RegRole::kGp},
    {"r16", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[16])), 4, hal::RegRole::kGp},
    {"r17", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[17])), 4, hal::RegRole::kGp},
    {"r18", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[18])), 4, hal::RegRole::kGp},
    {"r19", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[19])), 4, hal::RegRole::kGp},
    {"r20", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[20])), 4, hal::RegRole::kGp},
    {"r21", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[21])), 4, hal::RegRole::kGp},
    {"r22", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[22])), 4, hal::RegRole::kGp},
    {"r23", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[23])), 4, hal::RegRole::kGp},
    {"r24", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[24])), 4, hal::RegRole::kGp},
    {"r25", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[25])), 4, hal::RegRole::kGp},
    {"r26", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[26])), 4, hal::RegRole::kGp},
    {"r27", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[27])), 4, hal::RegRole::kGp},
    {"r28", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[28])), 4, hal::RegRole::kGp},
    {"r29", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[29])), 4, hal::RegRole::kGp},
    {"r30", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[30])), 4, hal::RegRole::kGp},
    {"r31", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[31])), 4, hal::RegRole::kGp},
    {"ctr", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, ctr)), 4, hal::RegRole::kGp},
    {"cr", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, cr)), 4, hal::RegRole::kStatus},
    {"xer", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, xer)), 4, hal::RegRole::kStatus},
    {"msr", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, srr1)), 4, hal::RegRole::kStatus, 0},
};
bool ctx_reg(const hal::TaskContext* ctx, uint32_t idx, hal::CtxReg& out) {
    return hal::ctx_reg_from_table(kCtxRegs, sizeof(kCtxRegs) / sizeof(kCtxRegs[0]), ctx, idx, out);
}
bool ctx_set_reg(hal::TaskContext* ctx, uint32_t idx, hal::Word value) {
    return hal::ctx_set_reg_from_table(kCtxRegs, sizeof(kCtxRegs) / sizeof(kCtxRegs[0]), ctx, idx, value);
}

void ctx_set_step(hal::TaskContext* ctx, bool on) {
    auto* f = reinterpret_cast<TrapFrame*>(ctx);
    f->srr1 = on ? f->srr1 | kMsrSe : f->srr1 & ~static_cast<uint32_t>(kMsrSe);
    ctx->step = on;
}

hal::Word ctx_get_retval(const hal::TaskContext* ctx) {
    return reinterpret_cast<const TrapFrame*>(ctx)->r[3];
}

void ctx_set_retval(hal::TaskContext* ctx, hal::Word value) {
    reinterpret_cast<TrapFrame*>(ctx)->r[3] = value;
}

void task_grant_io(hal::TaskContext*) {}

hal::TaskContext* g_current_ctx = nullptr;
alignas(16) const uint8_t g_zero_fpu[544]{};

alignas(16) const hal::TaskContext::AltiVecState g_zero_altivec{};
using hal::ppc::fpu_save;
using hal::ppc::fpu_restore;
using hal::ppc::altivec_save;
using hal::ppc::altivec_restore;

void ctx_store(hal::TaskContext* ctx) {
    if (!ctx || g_current_ctx != ctx) return;
    fpu_save(ctx->fpu);
    ctx->fpu_valid = 1;
    if (g_has_altivec) altivec_save(ctx->altivec);
}

void ctx_load(const hal::TaskContext* ctx) {
    if (!ctx || g_current_ctx != ctx) return;
    fpu_restore(ctx->fpu_valid ? ctx->fpu : g_zero_fpu);
    if (g_has_altivec) altivec_restore(ctx->altivec.valid ? ctx->altivec : g_zero_altivec);
}

void ctx_set_tls(hal::TaskContext* ctx, hal::Word tls) { reinterpret_cast<TrapFrame*>(ctx->storage)->r[2] = tls; }
hal::Word ctx_get_tls(const hal::TaskContext* ctx) {
    return static_cast<hal::Word>(reinterpret_cast<const TrapFrame*>(ctx->storage)->r[2]);
}

void task_set_current(hal::TaskContext* ctx, hal::AspaceId aspace) {
    const bool changed = g_current_ctx != ctx;
    if (changed) ctx_store(g_current_ctx);
    g_current_ctx = ctx; // none while the scheduler waits for an interrupt
    if (changed) ctx_load(ctx);
    g_current_task = ctx ? reinterpret_cast<TrapFrame*>(ctx->storage) : nullptr;
    g_current_aspace = aspace;
    aspace_switch(aspace);
}

[[noreturn]] void task_run_current() {
    aspace_switch(g_current_aspace);
    hal_enter_user_mode_asm(g_current_task->srr0, g_current_task->r[1], g_current_task->r[3], g_current_task->srr1);
}

hal::CpuId current_cpu_id() { return 0; }
const char* cpu_start(hal::CpuId, void (*)(hal::CpuId)) { return "single CPU platform"; }
void ipi_send(hal::CpuId) {}
[[noreturn]] void halt() { for (;;) {} }
[[noreturn]] void cpu_idle() { halt(); }

constexpr uint32_t kMsrPow = 1u << 18;
constexpr uint32_t kMsrEe = 1u << 15;

void wait_for_interrupt() {
    // A decrementer interrupt here nests inside a user trap. Put its
    // frame below the live kernel stack, then restore the user trap top.
    uint32_t msr, trap_top;
    asm volatile("mfmsr %0" : "=r"(msr));
    // It may also wake up without one, so interrupts are masked again here.
    asm volatile("mfsprg %0, 2; mtsprg 2, 1; sync; mtmsr %1; isync; mtmsr %2; isync; mtsprg 2, %0"
                 : "=&r"(trap_top) : "r"(msr | kMsrPow | kMsrEe), "r"(msr & ~(kMsrPow | kMsrEe)) : "memory");
}

} // namespace

extern "C" void hal_trap_handler(TrapFrame* frame) {
    const bool from_user = (frame->srr1 & (1u << 14)) != 0; // MSR.PR
    if (from_user && g_current_task) *g_current_task = *frame;
    TrapFrame* caller = from_user ? g_current_task : nullptr;

    if (frame->vector == 0x900) { // Decrementer timer interrupt
        if (!from_user) frame->srr1 &= ~(kMsrPow | kMsrEe);
        // The ESCC has no routed interrupt here. Sample RR0 without consuming data.
        if (g_callbacks && g_callbacks->on_irq && (mmio_r8(kEsccCtrl) & 1u)) {
            g_callbacks->on_irq(kConsoleIrq);
        }
        if (g_callbacks && g_callbacks->on_timer_tick) g_callbacks->on_timer_tick();
        if (from_user && g_current_task) *frame = *g_current_task;
        return;
    }

    if (frame->vector == 0xC00) { // System Call (sc)
        if (g_callbacks && g_callbacks->on_syscall) {
            intptr_t res = g_callbacks->on_syscall(frame->r[0], frame->r[3], frame->r[4], frame->r[5]);
            if (caller && g_current_task == caller) caller->r[3] = static_cast<uint32_t>(res);
            else if (!caller) frame->r[3] = static_cast<uint32_t>(res);
        } else if (caller && g_current_task == caller) {
            caller->r[3] = static_cast<uint32_t>(-1);
        }
        if (from_user && g_current_task) *frame = *g_current_task;
        return;
    }

    if (!from_user) halt();

    const bool step = frame->vector == 0xD00, brk = frame->vector == 0x700 && (frame->srr1 & 0x20000u) != 0; // trap instruction
    if ((step || brk) && caller && g_callbacks &&
        g_callbacks->on_debug_trap(step ? hal::DebugTrap::kStep : hal::DebugTrap::kBreakpoint)) {
        *frame = *g_current_task;
        return;
    }

    uint32_t dar = 0;
    asm volatile("mfdar %0" : "=r"(dar));
    if (frame->vector == 0x400u) dar = frame->srr0; // a fetch does not set it
    if (g_callbacks && g_callbacks->on_user_fault) {
        g_callbacks->on_user_fault(frame->vector, frame->srr0, dar);
        if (g_current_task) {
            *frame = *g_current_task;
            return;
        }
    }
    halt();
}

extern "C" char hal_bootargs[]; // filled by start.S
extern "C" uint32_t hal_prom_fdt_phys, hal_prom_fdt_size, hal_prom_fdt_tried; // prom_init.cc

namespace {

// The RAM from address 0 on in the device tree of hal_prom_init, below the PCI memory
void size_ram() {
    hal::fdt::FdtView fdt;
    if (!hal_prom_fdt_size || !hal::fdt::FdtView::parse(kPhysMapBase + hal_prom_fdt_phys, fdt)) return;
    uint64_t end = 0;
    (void)hal::fdt::discover_memory(fdt, 0, [&](uint64_t base, uint64_t size) {
        if (base == end) end += size;
    });
    if (end) g_ram_size = end > 0x80000000u ? 0x80000000u : static_cast<uint32_t>(end);
}

// Bytes after the kernel the device tree of hal_prom_init takes once moved there, 0 without one or when it does not
// fit below the page table; before init_ppc_mmu clears the page table
uint32_t place_prom_fdt(uintptr_t kern_end_pa) {
    const uint32_t bytes = (hal_prom_fdt_size + 4095u) & ~4095u;
    if (!bytes || kern_end_pa + bytes > low_ram() - htab_bytes(g_ram_size)) return 0;
    if (hal_prom_fdt_phys != kern_end_pa)
        memmove(reinterpret_cast<void*>(kPhysMapBase + kern_end_pa), reinterpret_cast<const void*>(kPhysMapBase + hal_prom_fdt_phys),
                hal_prom_fdt_size);
    return bytes;
}

} // namespace

extern "C" [[noreturn]] void hal_main(uint32_t /*of_entry*/) {
    // Store physical kernel trap stack in SPRG2 (used in real mode by hal_trap_common).
    const uint32_t trap_sp = reinterpret_cast<uint32_t>(_trap_stack_top) - kPhysMapBase;
    asm volatile("mtsprg 2, %0" : : "r"(trap_sp));

    install_vector(0x300, hal_vec_dsi);
    install_vector(0x400, hal_vec_isi);
    install_vector(0x500, hal_vec_prog);
    install_vector(0x600, hal_vec_prog);
    install_vector(0x700, hal_vec_prog);
    install_vector(0x800, hal_vec_prog);
    install_vector(0x900, hal_vec_dec);
    install_vector(0xC00, hal_vec_sc);
    install_vector(0xD00, hal_vec_trace);

    // Select 7400 doze mode (HID0.DOZE), keeping the decrementer running.
    uint32_t hid0;
    asm volatile("mfspr %0, 1008" : "=r"(hid0));
    hid0 = (hid0 & ~(3u << 21)) | (1u << 23);
    asm volatile("sync; mtspr 1008, %0; isync" : : "r"(hid0) : "memory");

    // Below are the vectors, the kernel and the device tree, above is the page table.
    const uintptr_t kern_end_pa = reinterpret_cast<uintptr_t>(_kernel_end) - kPhysMapBase;
    size_ram();
    const uint32_t fdt_bytes = place_prom_fdt(kern_end_pa);

    init_ppc_mmu();

    auto say = [](const char* m) {
        size_t n = 0;
        while (m[n]) ++n;
        console_write(m, n);
    };
    if (fdt_bytes) say("[hal] Open Firmware device tree after the kernel\n");
    else if (hal_prom_fdt_size) say("[hal] Open Firmware device tree does not fit below the page table: none\n");
    else if (hal_prom_fdt_tried) say("[hal] Open Firmware device tree: no memory claimed for it: none\n");
    const uintptr_t htab_pa = reinterpret_cast<uintptr_t>(g_htab) - kPhysMapBase;
    g_mem_regions[0] = hal::MemRegion{
        .base = kern_end_pa + fdt_bytes,
        .size = htab_pa - kern_end_pa - fdt_bytes,
        .kind = hal::kMemUsable,
        .reserved = 0,
    };
    if (g_ram_size > kDirectMap) {
        g_mem_regions[1] = {.base = kDirectMap, .size = g_ram_size - kDirectMap, .kind = hal::kMemUsable, .reserved = 0};
        g_window.init();
    }

    g_has_altivec = detect_altivec();
    const uint32_t mod_count = hal::fill_boot_modules(g_boot_modules);

    const hal::HalOps ops{
        .console_putc = console_putc,
        .console_write = console_write,
        .console_write_screen = nullptr,
        .timer_now = timer_now,
        .timer_set_next = timer_set_next,
        .register_callbacks = register_callbacks,
        .irq_enable = irq_enable,
        .aspace_create = aspace_create,
        .aspace_destroy = aspace_destroy,
        .aspace_map_page = aspace_map_page,
        .aspace_switch = aspace_switch,
        .phys_write = phys_write,
        .phys_zero = phys_zero,
        .high_page = high_page,
        .icache_sync = icache_sync,
        .copy_from_user = copy_from_user,
        .copy_to_user = copy_to_user,
        .task_init_context = task_init_context,
        .ctx_get_retval = ctx_get_retval,
        .ctx_set_retval = ctx_set_retval,
        .ctx_set_tls = ctx_set_tls,
        .ctx_get_tls = ctx_get_tls,
        .ctx_store = ctx_store,
        .ctx_load = ctx_load,
        .ctx_reg = ctx_reg,
        .ctx_set_reg = ctx_set_reg,
        .ctx_set_step = ctx_set_step,
        .task_grant_io = task_grant_io,
        .task_set_current = task_set_current,
        .task_run_current = task_run_current,
        .pci_read32 = pci_read32,
        .pci_write32 = pci_write32,
        .cpu_id = current_cpu_id,
        .cpu_start = cpu_start,
        .ipi_send = ipi_send,
        .cpu_idle = cpu_idle,
        .halt = halt,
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
        .word_bits = 32,
        .boot_cpu_id = 0,
        .page_size = 4096,
        .platform_blob = fdt_bytes ? kern_end_pa : 0, // the flattened Open Firmware tree
        .timer_freq_hz = kPpcTimebaseHz,
        .user_vbase = kUserVirtBase,
        .user_vsize = kUserVirtSize,
        .mem_regions = g_mem_regions,
        .mem_region_count = g_ram_size > kDirectMap ? 2u : 1u,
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
        .arch_name = "ppc",
        .platform_name = "mac99",
        .dev_vbase = kUserVirtBase + kUserVirtSize,
        .dev_vsize = kDevAperture,
        .pci_io_phys = hal::ieee1275::kUniNorthPciIo,
        .call_frame = 8, // back chain and link register
        .phys_map_base = kPhysMapBase,
        .high_mem = g_ram_size > kDirectMap ? kDirectMap : 0u,
        .cmdline = hal_bootargs,
    };

    kern_main(ops, boot);
}
