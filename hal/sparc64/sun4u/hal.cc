// SPARC64 Sun4u HAL (Open Firmware, Sabre/Simba PCI, UltraSPARC MMU)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "hal/hal.h"
#include "abi/endian.h"
#include "abi/platform.h"
#include "hw/uart16550.h"
#include "../../common/aspace_registry.h"
#include "../../common/boot_mods.h"
#include "../../common/ieee1275.h"
#include "../../common/ofw_claim.h"
#include "../../common/fdt_platform.h"
#include "../../common/percpu.h"
#include "../../common/report.h"
#include "../../common/rtc.h"
#include "../../common/soft_page_table.h"
#include "../../common/usercopy.h"

extern "C" {
extern char _trap_stack_top[];
extern char _kernel_start[], _kernel_end[];
[[noreturn]] void hal_enter_user_mode_asm(uint64_t entry, uint64_t user_sp, uint64_t arg0);

// Physical address of the root page table of the loaded address space for the TLB miss handlers in trap.S, or 0.
uint64_t g_cur_tte;
// End of the RAM the direct map reaches, for the DTLB miss handler in trap.S.
uint64_t g_direct_end;
extern char hal_probe_insn[], hal_probe_fail[];
uint64_t hal_probe_load(uint64_t va);
}

namespace {

// QEMU sun4u Sabre PBM PCI I/O window (NS16550A COM1 UART at +0x3F8) and PCI config window.
constexpr uint64_t kSabrePciCfg = 0x1FE01000000ULL;
constexpr uint64_t kSabrePciIo  = 0x1FE02000000ULL;
constexpr uint64_t kSabrePciMem = 0x1FF00000000ULL;
constexpr uint64_t kUartBase    = kSabrePciIo + hw::kCom1;
constexpr uint64_t kClockBase   = kSabrePciIo + 0x2000ULL + 0x1FF8ULL; // registers of the M48T59 on the EBus

// QEMU sun4u UltraSPARC %tick frequency (~100 MHz).
constexpr uint64_t kSparcTickHz = 100'000'000ULL;

constexpr uint64_t kUserVirtBase = 0x0000000010000000ULL;
constexpr hal::IrqId kConsoleIrq = 1;
constexpr size_t   kUserVirtSize = 1024u * 1024u * 1024u; // USER_VIRT_SHIFT in trap.S
constexpr size_t   kPageSize     = 8192u;
// All RAM is mapped at kDirectBase + PA, above the VA hole (DIRECT_MAP_SHIFT in trap.S).
constexpr uintptr_t kDirectBase  = ~uintptr_t{0} << 43;
// start.S locks 4 MiB ITLB and DTLB entries over the kernel image; the TLBs have 64 entries each (linker.ld).
constexpr uint64_t kLockedPage   = 4u << 20;
constexpr uint32_t kTlbEntries   = 64, kMinUnlocked = 16;
static_assert(kUserVirtSize / kPageSize <= hal::SoftPageTable::kMaxPages);
// AspaceIds double as 13-bit MMU contexts; context 0 is the kernel's.
constexpr uint32_t kMaxContexts  = (1u << 13) - 1;

// The entries are TTEs, which the TLB miss handlers load as they are.
struct AspaceRec {
    hal::SoftPageTable pt;
};
hal::AspaceRegistry<AspaceRec> g_aspaces;
hal::MemMap     g_mem{~uint64_t{0}, kDirectBase};
hal::BootModule g_boot_modules[hal::kMaxBootModules];

inline uint8_t phys_io_r8(uint64_t addr) {
    uint8_t v = 0;
    asm volatile("lduba [%1] 0x15, %0" : "=r"(v) : "r"(addr) : "memory");
    return v;
}

inline void phys_io_w8(uint64_t addr, uint8_t v) {
    asm volatile("stba %0, [%1] 0x15" : : "r"(v), "r"(addr) : "memory");
}

inline uint32_t phys_io_r32_le(uint64_t addr) {
    uint32_t v = 0;
    asm volatile("lduwa [%1] 0x1D, %0" : "=r"(v) : "r"(addr) : "memory");
    return v;
}

inline void phys_io_w32_le(uint64_t addr, uint32_t v) {
    asm volatile("stwa %0, [%1] 0x1D" : : "r"(v), "r"(addr) : "memory");
}

void uart_putc_raw(char c) {
    for (uint32_t spin = 0; spin < 100000u; ++spin) {
        if ((phys_io_r8(kUartBase + hw::kUartLsr) & hw::kUartLsrThre) != 0u) break;
    }
    phys_io_w8(kUartBase + 0u, static_cast<uint8_t>(c));
}

void console_putc(char c) {
    if (c == '\n') uart_putc_raw('\r');
    uart_putc_raw(c);
}

void console_write(const char* str, size_t len) {
    for (size_t i = 0; i < len; ++i) console_putc(str[i]);
}

uint64_t timer_now() {
    uint64_t t = 0;
    asm volatile("rd %%tick, %0" : "=r"(t));
    return t & 0x7FFFFFFFFFFFFFFFULL;
}

void timer_set_next(uint64_t deadline_ticks) {
    const uint64_t target = deadline_ticks & 0x7FFFFFFFFFFFFFFFULL; // bit 63 = 0 enables PIL 14
    asm volatile("wr %0, 0, %%tick_cmpr" : : "r"(target));
}

struct TrapFrame64 {
    uint64_t g[8];   // 0..63:    g[0]=0, g[1..7] = %g1..%g7
    uint64_t o[8];   // 64..127:  o[0..7] = %o0..%o7 (o[6] = %sp)
    uint64_t l[8];   // 128..191: l[0..7] = %l0..%l7
    uint64_t i[8];   // 192..255: i[0..7] = %i0..%i7 (i[6] = %fp)
    uint64_t tpc;    // 256
    uint64_t tnpc;   // 264
    uint64_t tstate; // 272
    uint64_t y;      // 280
    uint64_t tt;     // 288
    uint64_t sfar;   // 296
    uint64_t pad[2]; // 304..319
};

// Saved user registers in report order for kernel fault logs.
constexpr hal::RegDesc kCtxRegs[] = {
    {"pc", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, tpc)), 8, hal::RegRole::kPc},
    {"npc", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, tnpc)), 8, hal::RegRole::kGp},
    {"sp", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, o[6])), 8, hal::RegRole::kSp},
    {"fp", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, i[6])), 8, hal::RegRole::kFp},
    {"o7", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, o[7])), 8, hal::RegRole::kRa},
    {"g1", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, g[1])), 8, hal::RegRole::kGp},
    {"g2", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, g[2])), 8, hal::RegRole::kGp},
    {"g3", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, g[3])), 8, hal::RegRole::kGp},
    {"g4", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, g[4])), 8, hal::RegRole::kGp},
    {"g5", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, g[5])), 8, hal::RegRole::kGp},
    {"g6", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, g[6])), 8, hal::RegRole::kGp},
    {"g7", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, g[7])), 8, hal::RegRole::kGp},
    {"o0", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, o[0])), 8, hal::RegRole::kGp},
    {"o1", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, o[1])), 8, hal::RegRole::kGp},
    {"o2", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, o[2])), 8, hal::RegRole::kGp},
    {"o3", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, o[3])), 8, hal::RegRole::kGp},
    {"o4", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, o[4])), 8, hal::RegRole::kGp},
    {"o5", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, o[5])), 8, hal::RegRole::kGp},
    {"l0", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, l[0])), 8, hal::RegRole::kGp},
    {"l1", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, l[1])), 8, hal::RegRole::kGp},
    {"l2", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, l[2])), 8, hal::RegRole::kGp},
    {"l3", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, l[3])), 8, hal::RegRole::kGp},
    {"l4", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, l[4])), 8, hal::RegRole::kGp},
    {"l5", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, l[5])), 8, hal::RegRole::kGp},
    {"l6", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, l[6])), 8, hal::RegRole::kGp},
    {"l7", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, l[7])), 8, hal::RegRole::kGp},
    {"i0", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, i[0])), 8, hal::RegRole::kGp},
    {"i1", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, i[1])), 8, hal::RegRole::kGp},
    {"i2", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, i[2])), 8, hal::RegRole::kGp},
    {"i3", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, i[3])), 8, hal::RegRole::kGp},
    {"i4", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, i[4])), 8, hal::RegRole::kGp},
    {"i5", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, i[5])), 8, hal::RegRole::kGp},
    {"i7", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, i[7])), 8, hal::RegRole::kGp},
    {"tstate", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, tstate)), 8, hal::RegRole::kStatus, 0xFF00000000},
    {"y", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, y)), 8, hal::RegRole::kGp},
};
bool ctx_reg(const hal::TaskContext* ctx, uint32_t idx, hal::CtxReg& out) {
    return hal::ctx_reg_from_table(kCtxRegs, sizeof(kCtxRegs) / sizeof(kCtxRegs[0]), ctx, idx, out);
}
bool ctx_set_reg(hal::TaskContext* ctx, uint32_t idx, hal::Word value) {
    return hal::ctx_set_reg_from_table(kCtxRegs, sizeof(kCtxRegs) / sizeof(kCtxRegs[0]), ctx, idx, value);
}
static_assert(sizeof(TrapFrame64) == 320, "TrapFrame64 must be 320 bytes");
static_assert(sizeof(TrapFrame64) <= sizeof(hal::TaskContext::storage), "TaskContext::storage too small for SPARC64");

const hal::KernelCallbacks* g_callbacks = nullptr;
TrapFrame64*  g_current_task   = nullptr;
hal::AspaceId g_current_aspace = 0;

uintptr_t phys_ptr(hal::PhysAddr pa) { return kDirectBase + static_cast<uintptr_t>(pa); }

void register_callbacks(const hal::KernelCallbacks* cb) {
    g_callbacks = cb;
    g_aspaces.init(cb, phys_ptr, kMaxContexts);
}
bool irq_enable(hal::IrqId) { return true; }

// The M48T59 counts its years from 1968 on Sun machines.
uint64_t clock_chip_secs() {
    constexpr uint8_t kRead = 0x40;
    const uint8_t ctl = phys_io_r8(kClockBase);
    phys_io_w8(kClockBase, ctl | kRead); // holds the registers
    uint8_t v[8];
    for (uint32_t i = 1; i < 8; ++i) v[i] = phys_io_r8(kClockBase + i);
    phys_io_w8(kClockBase, ctl);
    const uint32_t sec = hal::bcd_to_bin(v[1] & 0x7Fu), min = hal::bcd_to_bin(v[2] & 0x7Fu), hour = hal::bcd_to_bin(v[3] & 0x3Fu);
    const uint32_t day = hal::bcd_to_bin(v[5] & 0x3Fu), month = hal::bcd_to_bin(v[6] & 0x1Fu), year = 1968u + hal::bcd_to_bin(v[7]);
    if (year < 1970u || month < 1u || month > 12u || day < 1u || day > 31u || hour > 23u || min > 59u || sec > 59u) return 0;
    return abi::civil_to_unix(year, month, day, hour, min, sec);
}

hal::BootClock g_clock;
uint64_t rtc_read_epoch() { return g_clock.now(clock_chip_secs, timer_now(), static_cast<uint32_t>(kSparcTickHz)); }

void set_primary_ctx(uint64_t ctx) {
    asm volatile("stxa %0, [%1] 0x58; membar #Sync" : : "r"(ctx), "r"(0x08ULL) : "memory");
}

void demap_ctx(uint64_t ctx) {
    const uint64_t saved = g_current_aspace;
    set_primary_ctx(ctx);
    // Demap Primary Context (type = 0x40 in bits 6..4, primary = 0x00 in bits 5..4) -> 0x40
    asm volatile(
        "stxa %%g0, [%0] 0x57\n"
        "stxa %%g0, [%0] 0x5F\n"
        "membar #Sync\n"
        : : "r"(0x40ULL) : "memory");
    set_primary_ctx(saved);
}

hal::AspaceId aspace_create() {
    const hal::AspaceId id = g_aspaces.alloc();
    if (id == hal::kInvalidAspace) return id;
    if (!g_aspaces.get(id)->pt.init(g_callbacks, phys_ptr)) {
        g_aspaces.release(id);
        return hal::kInvalidAspace;
    }
    demap_ctx(id);
    return id;
}

void aspace_switch(hal::AspaceId aspace) {
    const AspaceRec* r = g_aspaces.get(aspace);
    g_current_aspace = r ? aspace : 0;
    g_cur_tte = r ? r->pt.root() : 0;
    set_primary_ctx(g_current_aspace);
}

void aspace_destroy(hal::AspaceId id) {
    AspaceRec* r = g_aspaces.get(id);
    if (!r) return;
    if (g_current_aspace == id) aspace_switch(hal::kInvalidAspace);
    demap_ctx(id);
    r->pt.release(g_callbacks, phys_ptr);
    g_aspaces.release(id);
}

constexpr uint64_t kTteValid = 1ULL << 63, kTteWrite = 1ULL << 1, kTtePa = 0x1FFFFFFE000ULL;

// The TTE of a user address, 0 = not mapped.
uint64_t tte_at(hal::AspaceId aspace, uint64_t va) {
    const AspaceRec* r = g_aspaces.get(aspace);
    if (!r || va < kUserVirtBase || va >= kUserVirtBase + kUserVirtSize) return 0;
    return r->pt.get(static_cast<size_t>((va - kUserVirtBase) >> 13), phys_ptr);
}

// Reports a resident user page from the software TTE table the TLB miss handler loads.
bool aspace_query_page(hal::AspaceId aspace, hal::VirtAddr va, hal::PhysAddr* out_pa, uint32_t* out_flags) {
    const uint64_t tte = (va & 0x1FFF) == 0 ? tte_at(aspace, va) : 0;
    if (!tte) return false;
    if (out_pa) *out_pa = static_cast<hal::PhysAddr>(tte & kTtePa);
    if (out_flags) {
        *out_flags = hal::kMapRead | hal::kMapExec |
                     ((tte & kTteWrite) ? hal::kMapWrite : 0u) |
                     ((tte & (1ULL << 3)) ? hal::kMapDevice : 0u);
    }
    return true;
}

bool aspace_map_page(hal::AspaceId aspace, hal::VirtAddr va, hal::PhysAddr pa, uint32_t flags) {
    AspaceRec* r = g_aspaces.get(aspace);
    if (!r) return false;
    if (va < kUserVirtBase || va >= kUserVirtBase + kUserVirtSize) return false;
    uint64_t tte = 0;
    if (flags != 0) {
        // UltraSPARC 8 KiB TTE: V(63) | PA[40:13] | CV(5) | CP(4) | E(3 for device) | W(1)
        tte = kTteValid | (pa & kTtePa);
        if ((flags & hal::kMapDevice) != 0) tte |= (1ULL << 3); // Side-effect, non-cacheable
        else                                tte |= (1ULL << 5) | (1ULL << 4); // CV | CP
        if ((flags & hal::kMapWrite) != 0)  tte |= kTteWrite;
    }
    if (!r->pt.set(static_cast<size_t>((va - kUserVirtBase) >> 13), tte, g_callbacks, phys_ptr)) return false;

    // Demap this page in Primary Context (if active or switch briefly)
    const uint64_t saved = g_current_aspace;
    set_primary_ctx(aspace);
    const uint64_t demap_va = (va & ~0x1FFFULL); // primary context page demap
    asm volatile(
        "stxa %%g0, [%0] 0x57\n"
        "stxa %%g0, [%0] 0x5F\n"
        "membar #Sync\n"
        : : "r"(demap_va) : "memory");
    set_primary_ctx(saved);
    return true;
}

void phys_write(hal::PhysAddr dst, const void* src, size_t len) {
    hal::phys_write_bytes(dst, src, len, phys_ptr);
}

void icache_sync(hal::PhysAddr pa, size_t len) {
    const uintptr_t end = phys_ptr(pa) + len;
    for (uintptr_t a = phys_ptr(pa) & ~uintptr_t{7}; a < end; a += 8) asm volatile("flush %0" : : "r"(a) : "memory");
}

void phys_zero(hal::PhysAddr dst, size_t len) {
    hal::phys_zero_bytes(dst, len, phys_ptr);
}

bool translate_user_page(hal::VirtAddr va, bool write, hal::PhysAddr* out_pa) {
    const uint64_t tte = tte_at(g_current_aspace, va);
    if (!tte || (tte & (1ULL << 3)) != 0 || (write && (tte & kTteWrite) == 0)) return false;
    *out_pa = tte & kTtePa;
    return true;
}

bool copy_from_user(void* dst, hal::VirtAddr src_va, size_t len) {
    if (len == 0) return true;
    return hal::user_range_valid(src_va, len, kUserVirtBase, kUserVirtSize) &&
           hal::copy_from_user_pages<kPageSize>(dst, src_va, len, translate_user_page, phys_ptr);
}

bool copy_to_user(hal::VirtAddr dst_va, const void* src, size_t len) {
    if (len == 0) return true;
    return hal::user_range_valid(dst_va, len, kUserVirtBase, kUserVirtSize) &&
           hal::copy_to_user_pages<kPageSize>(dst_va, src, len, translate_user_page, phys_ptr);
}

bool user_writable(hal::VirtAddr va) { return (tte_at(g_current_aspace, va) & kTteWrite) != 0; }

void task_init_context(hal::TaskContext* ctx, hal::VirtAddr entry, hal::VirtAddr user_sp, hal::Word arg0) {
    auto* f = reinterpret_cast<TrapFrame64*>(ctx);
    *f = TrapFrame64{};
    ctx->fpu_valid = 0;
    f->o[6]   = user_sp - 128u - 2047u; // biased, with the save area of a window below argc, as on Linux
    f->o[0]   = arg0;
    f->tpc    = entry;
    f->tnpc   = entry + 4u;
    f->tstate = 0x1200ULL; // PSTATE = PEF | IE (user mode, PRIV=0)
}

hal::Word ctx_get_retval(const hal::TaskContext* ctx) {
    return reinterpret_cast<const TrapFrame64*>(ctx)->o[0];
}

void task_grant_io(hal::TaskContext*) {}

void ctx_set_tls(hal::TaskContext* ctx, hal::Word tls) { reinterpret_cast<TrapFrame64*>(ctx->storage)->g[7] = tls; }
hal::Word ctx_get_tls(const hal::TaskContext* ctx) {
    return static_cast<hal::Word>(reinterpret_cast<const TrapFrame64*>(ctx->storage)->g[7]);
}

hal::TaskContext* g_current_ctx = nullptr;
alignas(16) const uint8_t g_zero_fpu[544]{};

// Saves all 32 double FP/VIS registers (%f0..%f62), %fsr, and VIS %gsr (272 bytes).
void fpu_save(uint8_t* p) {
    uint64_t fprs = 0, tmp = 0;
    asm volatile(
        "rd %%fprs, %[fprs]\n"
        "wr %%g0, 4, %%fprs\n"
        "std %%f0,  [%[p] +   0]\n" "std %%f2,  [%[p] +   8]\n"
        "std %%f4,  [%[p] +  16]\n" "std %%f6,  [%[p] +  24]\n"
        "std %%f8,  [%[p] +  32]\n" "std %%f10, [%[p] +  40]\n"
        "std %%f12, [%[p] +  48]\n" "std %%f14, [%[p] +  56]\n"
        "std %%f16, [%[p] +  64]\n" "std %%f18, [%[p] +  72]\n"
        "std %%f20, [%[p] +  80]\n" "std %%f22, [%[p] +  88]\n"
        "std %%f24, [%[p] +  96]\n" "std %%f26, [%[p] + 104]\n"
        "std %%f28, [%[p] + 112]\n" "std %%f30, [%[p] + 120]\n"
        "std %%f32, [%[p] + 128]\n" "std %%f34, [%[p] + 136]\n"
        "std %%f36, [%[p] + 144]\n" "std %%f38, [%[p] + 152]\n"
        "std %%f40, [%[p] + 160]\n" "std %%f42, [%[p] + 168]\n"
        "std %%f44, [%[p] + 176]\n" "std %%f46, [%[p] + 184]\n"
        "std %%f48, [%[p] + 192]\n" "std %%f50, [%[p] + 200]\n"
        "std %%f52, [%[p] + 208]\n" "std %%f54, [%[p] + 216]\n"
        "std %%f56, [%[p] + 224]\n" "std %%f58, [%[p] + 232]\n"
        "std %%f60, [%[p] + 240]\n" "std %%f62, [%[p] + 248]\n"
        "stx %%fsr, [%[p] + 256]\n"
        "rd %%asr19, %[tmp]\n"
        "stx %[tmp], [%[p] + 264]\n"
        "wr %[fprs], 0, %%fprs\n"
        : [fprs] "=&r"(fprs), [tmp] "=&r"(tmp)
        : [p] "r"(p)
        : "memory");
}

void fpu_restore(const uint8_t* p) {
    uint64_t tmp = 0;
    asm volatile(
        "wr %%g0, 4, %%fprs\n"
        "ldd [%[p] +   0], %%f0\n"  "ldd [%[p] +   8], %%f2\n"
        "ldd [%[p] +  16], %%f4\n"  "ldd [%[p] +  24], %%f6\n"
        "ldd [%[p] +  32], %%f8\n"  "ldd [%[p] +  40], %%f10\n"
        "ldd [%[p] +  48], %%f12\n" "ldd [%[p] +  56], %%f14\n"
        "ldd [%[p] +  64], %%f16\n" "ldd [%[p] +  72], %%f18\n"
        "ldd [%[p] +  80], %%f20\n" "ldd [%[p] +  88], %%f22\n"
        "ldd [%[p] +  96], %%f24\n" "ldd [%[p] + 104], %%f26\n"
        "ldd [%[p] + 112], %%f28\n" "ldd [%[p] + 120], %%f30\n"
        "ldd [%[p] + 128], %%f32\n" "ldd [%[p] + 136], %%f34\n"
        "ldd [%[p] + 144], %%f36\n" "ldd [%[p] + 152], %%f38\n"
        "ldd [%[p] + 160], %%f40\n" "ldd [%[p] + 168], %%f42\n"
        "ldd [%[p] + 176], %%f44\n" "ldd [%[p] + 184], %%f46\n"
        "ldd [%[p] + 192], %%f48\n" "ldd [%[p] + 200], %%f50\n"
        "ldd [%[p] + 208], %%f52\n" "ldd [%[p] + 216], %%f54\n"
        "ldd [%[p] + 224], %%f56\n" "ldd [%[p] + 232], %%f58\n"
        "ldd [%[p] + 240], %%f60\n" "ldd [%[p] + 248], %%f62\n"
        "ldx [%[p] + 256], %%fsr\n"
        "ldx [%[p] + 264], %[tmp]\n"
        "wr %[tmp], 0, %%asr19\n"
        : [tmp] "=&r"(tmp)
        : [p] "r"(p)
        : "memory");
}

void ctx_store(hal::TaskContext* ctx) {
    if (!ctx || g_current_ctx != ctx) return;
    fpu_save(ctx->fpu);
    ctx->fpu_valid = 1;
}

void ctx_load(const hal::TaskContext* ctx) {
    if (!ctx || g_current_ctx != ctx) return;
    fpu_restore(ctx->fpu_valid ? ctx->fpu : g_zero_fpu);
}

void task_set_current(hal::TaskContext* ctx, hal::AspaceId aspace) {
    const bool changed = g_current_ctx != ctx;
    if (changed) ctx_store(g_current_ctx);
    g_current_ctx = ctx;
    if (changed) ctx_load(ctx);
    g_current_task = ctx ? reinterpret_cast<TrapFrame64*>(ctx) : nullptr;
    g_current_aspace = aspace;
    aspace_switch(aspace);
}

[[noreturn]] void task_run_current() {
    aspace_switch(g_current_aspace);
    hal_enter_user_mode_asm(g_current_task->tpc, g_current_task->o[6], g_current_task->o[0]);
}

uint32_t pci_read32(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset) {
    if (slot >= 32 || func >= 8 || offset >= 0x100u) return 0xFFFFFFFFu;
    const uint64_t addr = kSabrePciCfg + (static_cast<uint64_t>(bus) << 16) + (static_cast<uint64_t>(slot) << 11) +
                          (static_cast<uint64_t>(func) << 8) + (offset & 0xFCu);
    return phys_io_r32_le(addr);
}

void pci_write32(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset, uint32_t val) {
    if (slot >= 32 || func >= 8 || offset >= 0x100u) return;
    const uint64_t addr = kSabrePciCfg + (static_cast<uint64_t>(bus) << 16) + (static_cast<uint64_t>(slot) << 11) +
                          (static_cast<uint64_t>(func) << 8) + (offset & 0xFCu);
    phys_io_w32_le(addr, val);
}

// The root bus has only the two Simba bridges, the cards are behind them.
void probe_virtio(hal::PhysAddr* blk_phys, hal::PhysAddr* net_phys) {
    for (uint8_t func = 0; func < 2; ++func) {
        const uint8_t bus = static_cast<uint8_t>(pci_read32(0, 1, func, 0x18) >> 8); // secondary bus number
        if (bus != 0 && bus != 0xFFu) hal::ieee1275::probe_legacy_virtio(pci_read32, pci_write32, bus, kSabrePciIo, blk_phys, net_phys);
    }
}

hal::CpuId current_cpu_id() { return 0; }
const char* cpu_start(hal::CpuId, void (*)(hal::CpuId)) { return "single CPU platform"; }
void ipi_send(hal::CpuId) {}
[[noreturn]] void halt() { for (;;) {} }
[[noreturn]] void cpu_idle() { halt(); }

void timer_interrupt() {
    // Clear pending %tick_cmpr softint (bit 0 of CLEAR_SOFTINT = %asr21) and disarm %tick_cmpr
    asm volatile("wr %0, 0, %%tick_cmpr\n wr %%g0, 1, %%asr21" : : "r"(1ULL << 63));
    // The UART has no routed interrupt here.
    if (g_callbacks && g_callbacks->on_irq && (phys_io_r8(kUartBase + 5u) & 1u)) g_callbacks->on_irq(kConsoleIrq);
    if (g_callbacks && g_callbacks->on_timer_tick) g_callbacks->on_timer_tick();
}

// UltraSPARC II has no instruction to wait: polls for the softint of the timer with interrupts masked.
void wait_for_interrupt() {
    constexpr uint64_t kTickInt = 1u;
    uint64_t pending = 0;
    while ((pending & kTickInt) == 0) asm volatile("rd %%asr22, %0" : "=r"(pending));
    timer_interrupt();
}

[[noreturn]] void shutdown() {
    // Power register of the EBus in PCI I/O space: bit 24, as one 32-bit big-endian write.
    phys_io_w32_le(0x1FE02007240ULL, 1u);
    halt();
}

} // namespace

// Register windows of the user, taken off the CPU by the kernel entry (SPILL_64_SAVE).
struct UserWindows {
    uint64_t count;
    struct {
        uint64_t regs[16]; // %l0..%l7, %i0..%i7
        uint64_t sp;
    } w[8];
};
extern "C" {
UserWindows hal_user_windows;
}

// Stores the windows on the stack of the running task, which may need its pages first. Afterwards g_current_task
// is another one if the task could not go on.
void store_user_windows() {
    const uint64_t count = hal_user_windows.count;
    hal_user_windows.count = 0;
    const TrapFrame64* const task = g_current_task;
    for (uint64_t k = 0; k < count && g_current_task == task; ++k) {
        const auto& w = hal_user_windows.w[k];
        const uint64_t va = w.sp + 2047u;
        while (!copy_to_user(va, w.regs, sizeof(w.regs))) {
            // The page that is not writable: the first one, or the second of a window that crosses into it.
            const uint64_t at = user_writable(va) ? va + sizeof(w.regs) - 8u : va;
            if (g_callbacks && g_callbacks->on_user_fault) g_callbacks->on_user_fault(0x6C, g_current_task->tpc, at & ~0x1FFFULL);
            if (g_current_task != task) break;
        }
    }
}

extern "C" void hal_trap_handler(TrapFrame64* frame) {
    const bool from_user = (frame->tstate & (0x04ULL << 8)) == 0; // PSTATE.PRIV == 0
    if (from_user && g_current_task) {
        *g_current_task = *frame;
        const TrapFrame64* const task = g_current_task;
        store_user_windows();
        // It is gone, or the store has resolved the fault of a save.
        if (g_current_task != task || ((frame->tt == 0x6C || frame->tt == 0x68) && user_writable(frame->sfar))) {
            if (!g_current_task) halt();
            *frame = *g_current_task;
            return;
        }
    }
    TrapFrame64* caller = from_user ? g_current_task : nullptr;

    if (frame->tt == 0x4E) { // PIL 14: %tick_cmpr timer interrupt
        timer_interrupt();
        if (from_user && g_current_task) *frame = *g_current_task;
        return;
    }

    if (frame->tt == 0x16D) { // ta 0x6d syscall
        // Advance tpc/tnpc past the `ta 0x6d` instruction!
        const uint64_t next_pc = frame->tnpc;
        if (caller) {
            caller->tpc = next_pc;
            caller->tnpc = next_pc + 4u;
        } else {
            frame->tpc = next_pc;
            frame->tnpc = next_pc + 4u;
        }
        if (g_callbacks && g_callbacks->on_syscall) {
            intptr_t res = g_callbacks->on_syscall(frame->g[1], frame->o[0], frame->o[1], frame->o[2]);
            if (caller && g_current_task == caller) caller->o[0] = static_cast<uint64_t>(res);
            else if (!caller) frame->o[0] = static_cast<uint64_t>(res);
        } else if (caller && g_current_task == caller) {
            caller->o[0] = static_cast<uint64_t>(-1);
        }
        if (from_user && g_current_task) *frame = *g_current_task;
        return;
    }

    if (!from_user && frame->tt == 0x68 && frame->tpc == reinterpret_cast<uintptr_t>(hal_probe_insn)) {
        frame->tpc = reinterpret_cast<uintptr_t>(hal_probe_fail);
        frame->tnpc = frame->tpc + 4u;
        return;
    }
    if (!from_user) {
        console_write("[sparc64] KERNEL TRAP tt=0x", 27);
        const char* hex = "0123456789abcdef";
        for (int s = 12; s >= 0; s -= 4) console_putc(hex[(frame->tt >> s) & 0xF]);
        console_write(" pc=0x", 6);
        for (int s = 60; s >= 0; s -= 4) console_putc(hex[(frame->tpc >> s) & 0xF]);
        console_write(" sfar=0x", 8);
        for (int s = 60; s >= 0; s -= 4) console_putc(hex[(frame->sfar >> s) & 0xF]);
        console_putc('\n');
        halt();
    }

    if (frame->tt == 0x101 && caller && g_callbacks && g_callbacks->on_debug_trap(hal::DebugTrap::kBreakpoint)) {
        *frame = *g_current_task;
        return;
    }

    if (g_callbacks && g_callbacks->on_user_fault) {
        const bool fetch = frame->tt == 0x64u || frame->tt == 0x08u; // sfar is of the data MMU
        g_callbacks->on_user_fault(frame->tt, frame->tpc, (fetch ? frame->tpc : frame->sfar) & ~0x1FFFULL);
        if (g_current_task) {
            *frame = *g_current_task;
            return;
        }
    }
    halt();
}

extern "C" char hal_bootargs[]; // filled by start.S
// The flattened device tree, in memory claimed from Open Firmware
static hal::ofw::ClaimedTree g_tree;

// UPA framebuffers: the board apertures from PROM up to and including DFB24B, buffer B (docs/FFB.md)
static constexpr uint32_t kFfbApertureBytes = 0x0b000000u;
static hal::PlatformDevice g_platform_devs[4];
static uint32_t g_platform_dev_count = 0;

static void discover_upa_framebuffers() {
    hal::fdt::FdtView fdt{};
    if (!g_tree.size || !hal::fdt::FdtView::parse(phys_ptr(g_tree.base), fdt)) return;
    fdt.walk([&](const hal::fdt::Node& n) {
        using hal::fdt::detail::str_eq;
        using hal::fdt::detail::str_starts_with;
        static constexpr const char* kCompat[] = {"SUNW,ffb", "SUNW,afb"};
        const char* compat = nullptr;
        for (const char* c : kCompat)
            if (str_eq(n.name, c) || (str_starts_with(n.name, c) && n.name[8] == '@')) compat = c;
        uint64_t base = 0, size = 0;
        if (!compat || g_platform_dev_count >= sizeof(g_platform_devs) / sizeof(g_platform_devs[0]) || !n.is_okay() ||
            !n.get_reg_phys(0, base, size) || !base)
            return;
        hal::PlatformDevice& dev = g_platform_devs[g_platform_dev_count++];
        dev.phys = static_cast<hal::PhysAddr>(base);
        dev.size = kFfbApertureBytes;
        dev.irq = 0;
        dev.kind = abi::kPlatformSunFfb;
        hal::fdt::copy_compat_str(dev.compat, compat);
        dev.fdt_node = n.offset + 1u;
    });
}

// Runs before hal_main with the firmware's trap table and translations, which map claimed memory at VA = PA.
extern "C" void hal_ofw_flatten(uint64_t of_entry) {
    if (!of_entry) return;
    using OfFn = void (*)(uint64_t*);
    const auto fn = reinterpret_cast<OfFn>(static_cast<uintptr_t>(of_entry));
    // No exact claim: OpenBIOS demaps what it releases or maps over, locked 4 MiB entries of the image included.
    // Its claims stay inside RAM (ofmem_claim), so the range has no upper limit.
    const uint64_t image_hi = (reinterpret_cast<uintptr_t>(_kernel_end) + kLockedPage - 1u) & ~(kLockedPage - 1u);
    g_tree = hal::ofw::flatten_claimed<uint64_t>(fn, hal::ofw::kNoClaim,
                                                 {kPageSize, ~uint64_t{0}, reinterpret_cast<uintptr_t>(_kernel_start), image_hi});
}

// RAM from the /memory nodes: what Open Firmware lists as available, without the kernel image and the tree.
void discover_ram() {
    g_direct_end = g_tree.base + g_tree.cap;
    hal::fdt::FdtView fdt{};
    if (!g_tree.size || !hal::fdt::FdtView::parse(phys_ptr(g_tree.base), fdt)) return;
    hal::fdt::discover_memory(fdt, 0, [](uint64_t base, uint64_t size) {
        if (base + size > g_direct_end) g_direct_end = base + size;
    });
    hal::fdt::discover_available_memory(fdt, [](uint64_t base, uint64_t size) {
        const uint64_t skip = base < kPageSize ? kPageSize - base : 0; // physical address 0 means none
        if (size > skip) g_mem.add(base + skip, size - skip);
    });
    const uint64_t kern = reinterpret_cast<uintptr_t>(_kernel_start);
    g_mem.reserve(kern, reinterpret_cast<uintptr_t>(_kernel_end) - kern, kPageSize);
    g_mem.reserve(g_tree.base, g_tree.cap, kPageSize);
}

// Valid, locked entries of the ITLB (ASI 0x55) or DTLB (ASI 0x5D) diagnostic data access.
template <int Asi>
uint32_t tlb_locked() {
    uint32_t n = 0;
    for (uint64_t i = 0; i < kTlbEntries; ++i) {
        uint64_t tte = 0;
        asm volatile("ldxa [%1] %2, %0" : "=r"(tte) : "r"(i << 3), "i"(Asi));
        n += (tte >> 63) != 0 && (tte & 0x40u) != 0;
    }
    return n;
}

uint32_t g_itlb_locked = 0, g_dtlb_locked = 0;
bool g_map_check = false;

// hal_probe_load below D register windows, each with a value live across its call: a resumed fault returns
// through window fills (fill_0) of frames that the trap spilled.
template <int D>
[[gnu::noinline]] uint64_t probe_frames(uint64_t va, uint64_t salt) {
    if constexpr (D == 0) {
        return hal_probe_load(va);
    } else {
        uint64_t mine = salt * 7u + D;
        asm volatile("" : "+r"(mine));
        uint64_t r = probe_frames<D - 1>(va, salt + 1u);
        asm volatile("" : "+r"(r));
        return r * 3u + mine;
    }
}

constexpr int kProbeDepth = 4;
constexpr uint64_t probe_frames_expect(uint64_t loaded, uint64_t salt) {
    uint64_t r = loaded;
    for (int d = 1; d <= kProbeDepth; ++d) r = r * 3u + (salt + static_cast<uint64_t>(kProbeDepth - d)) * 7u + d;
    return r;
}

// The direct map ends with RAM, the identity map with the kernel image: loads past them fault.
bool check_kernel_maps() {
    const uintptr_t past_image = (reinterpret_cast<uintptr_t>(_kernel_end) + kLockedPage - 1u) & ~(kLockedPage - 1u);
    const uintptr_t in_ram = phys_ptr(g_direct_end - 8u), past_ram = phys_ptr(g_direct_end);
    constexpr uint64_t kSalt = 0x5a;
    return g_direct_end > kPageSize && hal_probe_load(in_ram) && !hal_probe_load(past_ram) && !hal_probe_load(past_image) &&
           probe_frames<kProbeDepth>(past_ram, kSalt) == probe_frames_expect(0, kSalt) &&
           probe_frames<kProbeDepth>(in_ram, kSalt) == probe_frames_expect(1, kSalt);
}

void boot_report(void (*put)(const char*, size_t)) {
    hal::Report r{put};
    uint64_t usable = 0;
    for (const hal::MemRegion& m : g_mem) usable += m.size;
    const uint64_t kern = reinterpret_cast<uintptr_t>(_kernel_start), end = reinterpret_cast<uintptr_t>(_kernel_end);
    r.s("[hal] sun4u: kernel ").x(kern).s("-").x(end).s(" locked 4M pages=").u(static_cast<uint32_t>((end - kern + kLockedPage - 1u) / kLockedPage));
    r.s(" itlb/dtlb locked=").u(g_itlb_locked).s("/").u(g_dtlb_locked).s(" of ").u(kTlbEntries).s("\n");
    r.s("[hal] sun4u: direct map end=").x(g_direct_end).s(g_map_check ? " bounds check OK\n" : " bounds check FAILED\n");
    r.s("[hal] sun4u: OF fdt=").x(g_tree.base).s(" size=").u(g_tree.size).s(" buf=").u(g_tree.cap);
    r.s(" usable MiB=").u(static_cast<uint32_t>(usable >> 20)).s(" regions=").u(g_mem.count());
    for (const hal::MemRegion& m : g_mem) r.s(" ").x(m.base).s("+").x(m.size);
    r.s("\n");
    if (kTlbEntries - (g_itlb_locked > g_dtlb_locked ? g_itlb_locked : g_dtlb_locked) < kMinUnlocked)
        r.s("[hal] WARNING: fewer than ").u(kMinUnlocked).s(" unlocked TLB entries\n");
    if (g_mem.lost()) r.s("[hal] WARNING: memory map full, unused KiB=").u(static_cast<uint32_t>(g_mem.lost() >> 10)).s("\n");
}

extern "C" [[noreturn]] void hal_main(uint64_t /*of_entry*/) {
    set_primary_ctx(0);

    // Clear %tick.NPT (bit 63) so user-mode `rd %tick` does not trap (0x11) for vDSO hrtimer.
    {
        uint64_t tick = 0;
        asm volatile("rd %%tick, %0" : "=r"(tick));
        asm volatile("wrpr %0, 0, %%tick" : : "r"(tick & 0x7FFFFFFFFFFFFFFFULL));
    }

    g_itlb_locked = tlb_locked<0x55>();
    g_dtlb_locked = tlb_locked<0x5D>();
    discover_ram();
    g_map_check = check_kernel_maps();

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
        .icache_sync = icache_sync,
        .copy_from_user = copy_from_user,
        .copy_to_user = copy_to_user,
        .task_init_context = task_init_context,
        .ctx_get_retval = ctx_get_retval,
        .ctx_set_retval = [](hal::TaskContext* ctx, hal::Word value) {
            reinterpret_cast<TrapFrame64*>(ctx)->o[0] = value;
        },
        .ctx_set_tls = ctx_set_tls,
        .ctx_get_tls = ctx_get_tls,
        .ctx_store = ctx_store,
        .ctx_load = ctx_load,
        .ctx_reg = ctx_reg,
        .ctx_set_reg = ctx_set_reg,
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
        .reboot = shutdown,
        .aspace_query_page = aspace_query_page,
        .rtc_unix_secs = rtc_read_epoch,
        .wait_for_interrupt = wait_for_interrupt,
        .boot_report = boot_report,
    };

    hal::PhysAddr blk_mmio_phys = 0, net_mmio_phys = 0;
    probe_virtio(&blk_mmio_phys, &net_mmio_phys);
    discover_upa_framebuffers();
    const hal::BootInfo boot{
        .abi_version = hal::kAbiVersion,
        .word_bits = 64,
        .boot_cpu_id = 0,
        .page_size = kPageSize,
        .platform_blob = g_tree.size ? g_tree.base : 0u,
        .timer_freq_hz = kSparcTickHz,
        .user_vbase = kUserVirtBase,
        .user_vsize = kUserVirtSize,
        .mem_regions = g_mem.begin(),
        .mem_region_count = g_mem.count(),
        .modules = g_boot_modules,
        .module_count = mod_count,
        .cpu_count = 1,
        .idle_ticks = true,
        .console_kind = 1, // kConsole16550Mmio (Sabre PCI I/O COM1 UART)
        .console_io_port = 0,
        .console_irq = kConsoleIrq,
        .reserved_pad = 0,
        .console_phys = kUartBase,
        .blk_mmio_phys = blk_mmio_phys,
        .net_mmio_phys = net_mmio_phys,
        .blk_io_port = 0,
        .net_io_port = 0,
        .blk_irq = 0,
        .net_irq = 0,
        .arch_name = "sparc64",
        .platform_name = "sun4u",
        .pci_io_phys = kSabrePciIo,
        .pci_mem_phys = kSabrePciMem,
        .call_frame = 48, // the six register arguments, above the save area of task_init_context
        .phys_map_base = kDirectBase,
        .cmdline = hal_bootargs,
        .platform_devices = g_platform_dev_count ? g_platform_devs : nullptr,
        .platform_device_count = g_platform_dev_count,
    };

    kern_main(ops, boot);
}
