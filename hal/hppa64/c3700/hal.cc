// HP PA-RISC C3700 (64-bit PA 2.0, Astro/Elroy PCI, SuperIO NS16550A serial, PA 2.0 TLB) HAL
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "hal/hal.h"
#include "abi/hppa.h"
#include "abi/ring.h"
#include "abi/vdso.h"
#include "hw/uart16550.h"
#include "../../common/aspace_registry.h"
#include "../../common/boot_mods.h"
#include "../../common/rtc.h"
#include "../../common/soft_page_table.h"
#include "../../common/usercopy.h"

extern "C" {
extern char _kernel_end[];

struct TrapFrame64 {
    uint64_t r[32];      // r[0..31] (r[30] = saved sp)
    uint64_t ipsw;       // cr22
    uint64_t iiaoq0;     // cr18 head (bits 1:0 = PL)
    uint64_t iiaoq1;     // cr18 tail
    uint64_t iir;        // cr19
    uint64_t ior;        // cr21
    uint64_t isr;        // cr20
    uint64_t sar;        // cr11 (wide 6-bit SAR)
    uint64_t cr27;       // 64-bit TLS pointer
    uint64_t vector;     // IVA vector 0..31
    uint64_t sr4;        // user space ID (0 for kernel)
    uint64_t pad[6];
};
static_assert(sizeof(TrapFrame64) == 384);
static_assert(sizeof(TrapFrame64) <= sizeof(hal::TaskContext::storage));

[[noreturn]] void hal_enter_user_mode_asm(const TrapFrame64* frame);
void hppa64_itlb_insert(uint64_t space, uint64_t va, uint64_t pa_field, uint64_t prot);
void hppa64_dtlb_insert(uint64_t space, uint64_t va, uint64_t pa_field, uint64_t prot);
void hppa64_tlb_purge_page(uint64_t space, uint64_t va);
void hppa_fpu_save(void* dst);
void hppa_fpu_load(const void* src);
}

namespace {

constexpr uint32_t kPageSize      = 4096u;
constexpr uint32_t kPageShift     = 12u;
// Keep user addresses below 4 GiB so space IDs in bits 63:32 never collide with VA offset bits.
constexpr uint64_t kUserVirtBase  = 0x10000000ULL;
constexpr size_t   kUserVirtSize  = hal::SoftPageTable::kMaxPages * 4096ULL; // 1 GiB
static_assert(kUserVirtBase + kUserVirtSize - 4096ULL == abi::kVdsoClockAddr,
              "programs read the vDSO page at the top of the user window");

// HP C3700 physical MMIO bases (PA 2.0 64-bit F_EXTEND sign-extended I/O space)
constexpr uint64_t kAstroBase       = 0xFFFFFFFFFED00000ULL; // Astro Runway SBA
constexpr uint64_t kElroy0Base      = 0xFFFFFFFFFED30000ULL; // Elroy 0 PCI host bridge (rope 0)
constexpr uint64_t kElroy0PciAddr   = kElroy0Base + 0x40ULL;
constexpr uint64_t kElroy0PciData   = kElroy0Base + 0x48ULL;
constexpr uint64_t kElroy0PciIoBase = 0xFFFFFFFFFEE00000ULL; // F_EXTEND(IOS_DIST_BASE_ADDR) (rope 0)
constexpr uint64_t kSuperIoSerial   = kElroy0PciIoBase + 0x3F8ULL; // PC87560 SuperIO COM1
constexpr uint32_t kElroyPciMemBus  = 0xF4000000u;           // 64 MiB LMMIO_DIRECT0 window
constexpr uint64_t kElroyPciMemBias = 0xFFFFFFFF00000000ULL; // CPU PA = bias + 32-bit PCI BAR
constexpr uint64_t kDefaultCpuHpa   = 0xFFFFFFFFFFFB0000ULL; // QEMU 11.0 C3700 CPU_HPA (also in cr7)
uint64_t g_uart_phys                = kSuperIoSerial;
uint64_t g_rtc_base                 = kDefaultCpuHpa + 0x10ULL;

constexpr uint64_t kPageZeroMaxMem  = 0x39CULL; // IMM_MAX_MEM of firmware Page Zero

// QEMU C3700 Interval Timer (cr16) runs at 250 MHz (comparator is always 32-bit).
constexpr uint64_t kTimerFreqHz     = 1'000'000ULL; // 1 MHz microsecond ticks

// PA-RISC 2.0 PSW (LSB = bit 0):
//   bit 0  (0x00000001) = I (External interrupt enable)
//   bit 1  (0x00000002) = D (Data address translation)
//   bit 3  (0x00000008) = Q (Collect interruption state)
//   bit 18 (0x00040000) = C (Code address translation)
//   bit 27 (0x08000000) = W (64-bit wide address mode)
constexpr uint64_t kUserPsw         = 0x0804000BULL; // W=1, C=1, Q=1, D=1, I=1

inline uintptr_t id_to_virt(hal::PhysAddr pa) { return static_cast<uintptr_t>(pa); }

inline uint8_t mmio_r8(uint64_t pa) {
    return *reinterpret_cast<const volatile uint8_t*>(pa);
}
inline void mmio_w8(uint64_t pa, uint8_t v) {
    *reinterpret_cast<volatile uint8_t*>(pa) = v;
}
inline uint32_t mmio_r32(uint64_t pa) {
    return *reinterpret_cast<const volatile uint32_t*>(pa);
}
inline void mmio_w32(uint64_t pa, uint32_t v) {
    *reinterpret_cast<volatile uint32_t*>(pa) = v;
}
inline void mmio_w64_le(uint64_t pa, uint64_t v) {
    *reinterpret_cast<volatile uint64_t*>(pa) = __builtin_bswap64(v);
}

inline uint32_t rd_cr16() {
    uint64_t v = 0;
    asm volatile("mfctl %%cr16, %0" : "=r"(v));
    return static_cast<uint32_t>(v);
}
inline void wr_cr16(uint32_t v) {
    asm volatile("mtctl %0, %%cr16" : : "r"(static_cast<uint64_t>(v)));
}
inline uint64_t rd_eirr() {
    uint64_t v = 0;
    asm volatile("mfctl %%cr23, %0" : "=r"(v));
    return v;
}
inline void wr_eirr(uint64_t v) {
    asm volatile("mtctl %0, %%cr23" : : "r"(v));
}
inline void wr_eiem(uint64_t v) {
    asm volatile("mtctl %0, %%cr15" : : "r"(v));
}

struct AspaceRec {
    hal::SoftPageTable pt;
};

hal::AspaceRegistry<AspaceRec> g_aspaces;
hal::MemRegion  g_mem_regions[1];
hal::BootModule g_boot_modules[hal::kMaxBootModules];
char            g_cmdline[256];

const hal::KernelCallbacks* g_callbacks = nullptr;
TrapFrame64*  g_current_task = nullptr;
hal::TaskContext* g_current_ctx = nullptr;
hal::AspaceId g_current_aspace = 0;

uint32_t g_last_it = 0;
uint64_t g_it_accum = 0;
// On PA 2.0 64-bit, EIRR/EIEM are 64-bit; bit 0 (MSB = bit 63) is the Interval Timer.
constexpr uint64_t kEirrTimerBit = 1ULL << 63;
uint64_t g_eiem = kEirrTimerBit;

void init_uart() {
    mmio_w8(g_uart_phys + hw::kUartIer, 0);
    mmio_w8(g_uart_phys + hw::kUartLcr, hw::kUartLcrDlab);
    mmio_w8(g_uart_phys + hw::kUartDll, 1);
    mmio_w8(g_uart_phys + hw::kUartDlm, 0);
    mmio_w8(g_uart_phys + hw::kUartLcr, hw::kUartLcr8);
    mmio_w8(g_uart_phys + hw::kUartFcr, hw::kUartFcrStart);
    mmio_w8(g_uart_phys + hw::kUartMcr, hw::kUartMcrStart);
}

void console_putc(char c) {
    for (uint32_t i = 0; i < 100000u; ++i) {
        if ((mmio_r8(g_uart_phys + hw::kUartLsr) & hw::kUartLsrThre) != 0) break;
    }
    mmio_w8(g_uart_phys + 0, static_cast<uint8_t>(c));
}

void console_write(const char* s, size_t len) {
    for (size_t i = 0; i < len; ++i) {
        if (s[i] == '\n') console_putc('\r');
        console_putc(s[i]);
    }
}

uint64_t read_it_64() {
    const uint32_t cur = rd_cr16();
    g_it_accum += static_cast<uint32_t>(cur - g_last_it);
    g_last_it = cur;
    return g_it_accum;
}

uint64_t timer_now() {
    return read_it_64() / 250ULL; // 250 MHz -> microseconds
}

void timer_set_next(uint64_t deadline_ticks) {
    const uint64_t now = timer_now();
    const uint64_t us = deadline_ticks > now + 100u ? deadline_ticks - now : 100u;
    const uint64_t cycles = (us > 10'000'000ULL ? 10'000'000ULL : us) * 250ULL;
    wr_cr16(rd_cr16() + static_cast<uint32_t>(cycles));
    wr_eiem(g_eiem);
}

uint64_t rtc_read_epoch() {
    return static_cast<uint64_t>(mmio_r32(g_rtc_base));
}

void register_callbacks(const hal::KernelCallbacks* cb) {
    g_callbacks = cb;
    g_aspaces.init(cb, id_to_virt, 65535u);
}

bool irq_enable(hal::IrqId irq) {
    if (irq >= 64u) return false;
    g_eiem |= (kEirrTimerBit >> irq);
    wr_eiem(g_eiem);
    return true;
}

// SoftPageTable entry format (64-bit):
//   bits 63:12 = physical page address (sign-extended for MMIO)
//   bit 0 = Present, bit 1 = Write, bit 2 = Exec, bit 3 = Uncached/MMIO, bit 4 = ProtNone
constexpr uint64_t kSwPresent  = 1ULL << 0;
constexpr uint64_t kSwWrite    = 1ULL << 1;
constexpr uint64_t kSwExec     = 1ULL << 2;
constexpr uint64_t kSwUncached = 1ULL << 3;
constexpr uint64_t kSwProtNone = 1ULL << 4;

void insert_tlb(bool is_inst, uint64_t space, uint64_t va, uint64_t entry) {
    const uint64_t pa = entry & ~0xFFFULL;
    const uint64_t pa_field = pa >> 7; // PA[63:12] >> 7, low 4 bits = 0 (4 KiB page)
    uint64_t ar = 0x0FULL; // Read-only, PL <= 3
    if ((entry & (kSwWrite | kSwExec)) == (kSwWrite | kSwExec)) ar = 0x3FULL;
    else if (entry & kSwExec) ar = 0x2FULL;
    else if (entry & kSwWrite) ar = 0x1FULL;
    uint64_t prot = (ar << 52);                   // PA 2.0 ar_type[58:56], ar_pl1[55:54], ar_pl2[53:52]
    if (entry & kSwWrite) prot |= (1ULL << 60);   // D = 1 (dirty)
    if (entry & kSwUncached) prot |= (1ULL << 51);// U = 1 (uncached MMIO)
    if (is_inst) hppa64_itlb_insert(space, va & ~0xFFFULL, pa_field, prot);
    else         hppa64_dtlb_insert(space, va & ~0xFFFULL, pa_field, prot);
}

hal::AspaceId aspace_create() {
    if (!g_callbacks || !g_callbacks->alloc_pt_page) return hal::kInvalidAspace;
    const hal::AspaceId id = g_aspaces.alloc();
    if (id == hal::kInvalidAspace) return hal::kInvalidAspace;
    AspaceRec* rec = g_aspaces.get(id);
    if (!rec || !rec->pt.init(g_callbacks, id_to_virt)) {
        g_aspaces.release(id);
        return hal::kInvalidAspace;
    }
    return id;
}

void aspace_switch(hal::AspaceId id) {
    g_current_aspace = id;
}

void aspace_destroy(hal::AspaceId id) {
    AspaceRec* rec = g_aspaces.get(id);
    if (!rec) return;
    if (g_current_aspace == id) g_current_aspace = 0;
    rec->pt.for_each(id_to_virt, [&](size_t page, uint64_t) {
        hppa64_tlb_purge_page(static_cast<uint64_t>(id), kUserVirtBase + (static_cast<uint64_t>(page) << kPageShift));
    });
    if (g_callbacks && g_callbacks->free_pt_page) {
        rec->pt.release(g_callbacks, id_to_virt);
    }
    g_aspaces.release(id);
}

bool aspace_map_page(hal::AspaceId id, hal::VirtAddr va, hal::PhysAddr pa, uint32_t flags) {
    AspaceRec* rec = g_aspaces.get(id);
    if (!rec) return false;
    if (va < kUserVirtBase || va >= kUserVirtBase + kUserVirtSize) return false;
    const size_t page_idx = static_cast<size_t>((va - kUserVirtBase) >> kPageShift);
    uint64_t entry = 0;
    if (flags != 0u) {
        entry = (pa & ~0xFFFULL) | kSwPresent;
        if (flags & hal::kMapProtNone) {
            entry |= kSwProtNone;
        } else {
            if (flags & hal::kMapWrite) entry |= kSwWrite;
            if (flags & hal::kMapExec)  entry |= kSwExec;
        }
        if ((flags & hal::kMapDevice) || pa >= 0xF0000000ULL) entry |= kSwUncached;
    }
    if (!rec->pt.set(page_idx, entry, g_callbacks, id_to_virt)) return false;
    hppa64_tlb_purge_page(static_cast<uint64_t>(id), va & ~0xFFFULL);
    return true;
}

bool aspace_query_page(hal::AspaceId id, hal::VirtAddr va, hal::PhysAddr* out_pa, uint32_t* out_flags) {
    AspaceRec* rec = g_aspaces.get(id);
    if (!rec) return false;
    if (va < kUserVirtBase || va >= kUserVirtBase + kUserVirtSize) return false;
    const uint64_t entry = rec->pt.get(static_cast<size_t>((va - kUserVirtBase) >> kPageShift), id_to_virt);
    if ((entry & kSwPresent) == 0ULL) return false;
    if (out_pa) *out_pa = entry & ~0xFFFULL;
    if (out_flags) {
        if (entry & kSwProtNone) {
            *out_flags = hal::kMapProtNone;
        } else {
            uint32_t fl = hal::kMapRead;
            if (entry & kSwWrite)    fl |= hal::kMapWrite;
            if (entry & kSwExec)     fl |= hal::kMapExec;
            if (entry & kSwUncached) fl |= hal::kMapDevice;
            *out_flags = fl;
        }
    }
    return true;
}

void phys_write(hal::PhysAddr dst, const void* src, size_t len) { hal::phys_write_bytes(dst, src, len, id_to_virt); }
void phys_zero(hal::PhysAddr dst, size_t len) { hal::phys_zero_bytes(dst, len, id_to_virt); }

void icache_sync(hal::PhysAddr, size_t) {
    asm volatile("sync" ::: "memory");
}

bool translate_user(hal::VirtAddr va, bool write, hal::PhysAddr* out_pa) {
    hal::PhysAddr pa = 0;
    uint32_t fl = 0;
    if (!aspace_query_page(g_current_aspace, va, &pa, &fl)) return false;
    if ((fl & (hal::kMapDevice | hal::kMapProtNone)) != 0) return false;
    if (write && (fl & hal::kMapWrite) == 0) return false;
    *out_pa = pa;
    return true;
}

bool copy_from_user(void* dst, hal::VirtAddr src, size_t len) {
    return hal::user_range_valid(src, len, kUserVirtBase, kUserVirtSize) &&
           hal::copy_from_user_pages<kPageSize>(dst, src, len, translate_user, id_to_virt);
}

bool copy_to_user(hal::VirtAddr dst, const void* src, size_t len) {
    return hal::user_range_valid(dst, len, kUserVirtBase, kUserVirtSize) &&
           hal::copy_to_user_pages<kPageSize>(dst, src, len, translate_user, id_to_virt);
}

void task_init_context(hal::TaskContext* ctx, hal::VirtAddr entry, hal::VirtAddr user_sp, hal::Word arg0) {
    auto* f = reinterpret_cast<TrapFrame64*>(ctx->storage);
    for (size_t i = 0; i < sizeof(*f); ++i) reinterpret_cast<uint8_t*>(f)[i] = 0;
    for (size_t i = 0; i < sizeof(ctx->fpu); ++i) ctx->fpu[i] = 0;
    // Distinguish raw ELF entry (_hppa64_start in executable .text) from C/C++ function
    // pointers (pthread_create / sigaction) which point to a 32-byte OPD {0, 0, code, gp}
    // in non-executable .opd / RW descriptor memory.
    uint64_t code = entry;
    uint64_t dp = kUserVirtBase;
    hal::PhysAddr epa = 0;
    uint32_t efl = 0;
    if (g_current_aspace != 0 && aspace_query_page(g_current_aspace, entry, &epa, &efl) && (efl & hal::kMapExec) == 0) {
        uint64_t opd[4] = {0, 0, 0, 0};
        if (copy_from_user(opd, entry, sizeof(opd)) && opd[2] != 0) {
            code = opd[2];
            dp = opd[3];
        } else {
            code = 0;
        }
    }
    const uint64_t pc = code | 3ULL; // PL = 3 (user mode)
    f->ipsw   = kUserPsw;
    f->iiaoq0 = pc;
    f->iiaoq1 = pc + 4ULL;
    f->r[26]  = arg0;
    f->r[27]  = dp;
    f->r[30]  = user_sp;
    f->sr4    = static_cast<uint64_t>(g_current_aspace);
    ctx->fpu_valid = 1;
    ctx->step = false;
    ctx->tls = 0;
}

hal::Word ctx_get_retval(const hal::TaskContext* ctx) {
    return reinterpret_cast<const TrapFrame64*>(ctx->storage)->r[28];
}

void ctx_set_retval(hal::TaskContext* ctx, hal::Word value) {
    reinterpret_cast<TrapFrame64*>(ctx->storage)->r[28] = value;
}

void ctx_set_tls(hal::TaskContext* ctx, hal::Word tp) {
    ctx->tls = tp;
    reinterpret_cast<TrapFrame64*>(ctx->storage)->cr27 = tp;
}

hal::Word ctx_get_tls(const hal::TaskContext* ctx) {
    return reinterpret_cast<const TrapFrame64*>(ctx->storage)->cr27;
}

void ctx_store(hal::TaskContext* ctx) {
    if (ctx && ctx == g_current_ctx) hppa_fpu_save(ctx->fpu);
}

void ctx_load(const hal::TaskContext* ctx) {
    if (ctx && ctx == g_current_ctx) hppa_fpu_load(ctx->fpu);
}

constexpr hal::RegDesc kRegs[] = {
    {"pc",   offsetof(TrapFrame64, iiaoq0), 8, hal::RegRole::kPc, ~3ULL},
    {"sp",   offsetof(TrapFrame64, r[30]),  8, hal::RegRole::kSp},
    {"rp",   offsetof(TrapFrame64, r[2]),   8, hal::RegRole::kRa},
    {"npc",  offsetof(TrapFrame64, iiaoq1), 8, hal::RegRole::kGp, ~3ULL},
    {"dp",   offsetof(TrapFrame64, r[27]),  8, hal::RegRole::kGp},
    {"r1",   offsetof(TrapFrame64, r[1]),   8, hal::RegRole::kGp},
    {"r3",   offsetof(TrapFrame64, r[3]),   8, hal::RegRole::kGp},
    {"r4",   offsetof(TrapFrame64, r[4]),   8, hal::RegRole::kGp},
    {"r5",   offsetof(TrapFrame64, r[5]),   8, hal::RegRole::kGp},
    {"r6",   offsetof(TrapFrame64, r[6]),   8, hal::RegRole::kGp},
    {"r7",   offsetof(TrapFrame64, r[7]),   8, hal::RegRole::kGp},
    {"r8",   offsetof(TrapFrame64, r[8]),   8, hal::RegRole::kGp},
    {"r9",   offsetof(TrapFrame64, r[9]),   8, hal::RegRole::kGp},
    {"r10",  offsetof(TrapFrame64, r[10]),  8, hal::RegRole::kGp},
    {"r11",  offsetof(TrapFrame64, r[11]),  8, hal::RegRole::kGp},
    {"r12",  offsetof(TrapFrame64, r[12]),  8, hal::RegRole::kGp},
    {"r13",  offsetof(TrapFrame64, r[13]),  8, hal::RegRole::kGp},
    {"r14",  offsetof(TrapFrame64, r[14]),  8, hal::RegRole::kGp},
    {"r15",  offsetof(TrapFrame64, r[15]),  8, hal::RegRole::kGp},
    {"r16",  offsetof(TrapFrame64, r[16]),  8, hal::RegRole::kGp},
    {"r17",  offsetof(TrapFrame64, r[17]),  8, hal::RegRole::kGp},
    {"r18",  offsetof(TrapFrame64, r[18]),  8, hal::RegRole::kGp},
    {"r19",  offsetof(TrapFrame64, r[19]),  8, hal::RegRole::kGp},
    {"r20",  offsetof(TrapFrame64, r[20]),  8, hal::RegRole::kGp},
    {"r21",  offsetof(TrapFrame64, r[21]),  8, hal::RegRole::kGp},
    {"r22",  offsetof(TrapFrame64, r[22]),  8, hal::RegRole::kGp},
    {"r23",  offsetof(TrapFrame64, r[23]),  8, hal::RegRole::kGp},
    {"r24",  offsetof(TrapFrame64, r[24]),  8, hal::RegRole::kGp},
    {"r25",  offsetof(TrapFrame64, r[25]),  8, hal::RegRole::kGp},
    {"r26",  offsetof(TrapFrame64, r[26]),  8, hal::RegRole::kGp},
    {"r28",  offsetof(TrapFrame64, r[28]),  8, hal::RegRole::kGp},
    {"r29",  offsetof(TrapFrame64, r[29]),  8, hal::RegRole::kGp},
    {"r31",  offsetof(TrapFrame64, r[31]),  8, hal::RegRole::kGp},
    {"ipsw", offsetof(TrapFrame64, ipsw),   8, hal::RegRole::kStatus, 0ULL},
};

bool ctx_reg(const hal::TaskContext* ctx, uint32_t idx, hal::CtxReg& out) {
    if (!hal::ctx_reg_from_table(kRegs, sizeof(kRegs) / sizeof(kRegs[0]), ctx, idx, out)) return false;
    if (kRegs[idx].off == offsetof(TrapFrame64, iiaoq0) || kRegs[idx].off == offsetof(TrapFrame64, iiaoq1))
        out.value &= ~hal::Word{3};
    return true;
}

bool ctx_set_reg(hal::TaskContext* ctx, uint32_t idx, hal::Word value) {
    if (!ctx) return false;
    if (idx == 0) {
        auto* tf = reinterpret_cast<TrapFrame64*>(ctx->storage);
        const uint64_t pc = (value & ~3ULL) | 3ULL;
        tf->iiaoq0 = pc;
        tf->iiaoq1 = ((pc & ~3ULL) + 4ULL) | 3ULL;
        return true;
    }
    return hal::ctx_set_reg_from_table(kRegs, sizeof(kRegs) / sizeof(kRegs[0]), ctx, idx, value);
}

void task_grant_io(hal::TaskContext*) {}
void task_set_current(hal::TaskContext* ctx, hal::AspaceId aspace) {
    const bool changed = g_current_ctx != ctx;
    if (changed) ctx_store(g_current_ctx);
    g_current_ctx = ctx;
    if (changed) ctx_load(ctx);
    g_current_task = ctx ? reinterpret_cast<TrapFrame64*>(ctx->storage) : nullptr;
    if (aspace != hal::kInvalidAspace) g_current_aspace = aspace;
    if (g_current_task) g_current_task->sr4 = static_cast<uint64_t>(g_current_aspace);
}

// Restart an interrupted atomic sequence (abi/hppa.h).
void restart_operation(TrapFrame64& f) {
    constexpr uint64_t kNullify = 0x00200000ULL, kBranchTaken = 0x00080000ULL, kPrivilege = 3ULL;
    const uint64_t start = f.r[31] & ~kPrivilege, len = f.r[29] - KRNL_HPPA_RESTART;
    if (len >= 64ULL || (f.iiaoq0 & ~kPrivilege) - start >= len) return;
    f.iiaoq0 = start | (f.iiaoq0 & kPrivilege);
    f.iiaoq1 = f.iiaoq0 + 4ULL;
    f.ipsw &= ~(kNullify | kBranchTaken);
}

[[noreturn]] void task_run_current() {
    restart_operation(*g_current_task);
    g_current_task->sr4 = static_cast<uint64_t>(g_current_aspace);
    hal_enter_user_mode_asm(g_current_task);
}

// Elroy0 PCI config space (big-endian CPU, little-endian Elroy config addr & data -> bswap32).
uint32_t pci_read32(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset) {
    if (bus != 0 || slot >= 32u || func >= 8u) return 0xFFFFFFFFu;
    const uint32_t addr = (static_cast<uint32_t>(bus) << 16) | (static_cast<uint32_t>(slot) << 11) |
                          (static_cast<uint32_t>(func) << 8) | (offset & 0xFCu);
    mmio_w32(kElroy0PciAddr, __builtin_bswap32(addr));
    return __builtin_bswap32(mmio_r32(kElroy0PciData));
}

void pci_write32(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset, uint32_t val) {
    if (bus != 0 || slot >= 32u || func >= 8u) return;
    const uint32_t addr = (static_cast<uint32_t>(bus) << 16) | (static_cast<uint32_t>(slot) << 11) |
                          (static_cast<uint32_t>(func) << 8) | (offset & 0xFCu);
    mmio_w32(kElroy0PciAddr, __builtin_bswap32(addr));
    mmio_w32(kElroy0PciData, __builtin_bswap32(val));
}

void init_elroy_pci() {
    // Astro enables LMMIO_DIST (64 MiB at 0xFFFFFFFFF4000000 routed to Elroy 0) on reset.
    uint32_t next_mem = kElroyPciMemBus;
    for (uint8_t slot = 0; slot < 32u; ++slot) {
        const uint32_t id0 = pci_read32(0, slot, 0, 0x00);
        if (id0 == 0xFFFFFFFFu || id0 == 0u) continue;
        const uint8_t hdr = static_cast<uint8_t>((pci_read32(0, slot, 0, 0x0C) >> 16) & 0xFFu);
        const uint8_t max_func = (hdr & 0x80u) ? 8u : 1u;
        for (uint8_t func = 0; func < max_func; ++func) {
            const uint32_t id = func == 0 ? id0 : pci_read32(0, slot, func, 0x00);
            if (id == 0xFFFFFFFFu || id == 0u) continue;
            // Preserve SuperIO / ISA / PCI bridges (pc87560-superio uses non-standard I/O BARs).
            const uint8_t base_class = static_cast<uint8_t>(pci_read32(0, slot, func, 0x08) >> 24);
            if (base_class == 0x06u) continue;
            for (uint8_t bar = 0; bar < 6u; ++bar) {
                const uint16_t off = static_cast<uint16_t>(0x10u + bar * 4u);
                const uint32_t orig = pci_read32(0, slot, func, off);
                if ((orig & 1u) != 0u) continue; // I/O BAR (preserve SuperIO)
                pci_write32(0, slot, func, off, 0xFFFFFFFFu);
                const uint32_t mask = pci_read32(0, slot, func, off) & ~0xFu;
                if (mask == 0u || mask == 0xFFFFFFF0u) {
                    pci_write32(0, slot, func, off, orig);
                    continue;
                }
                const uint32_t size = (~mask) + 1u;
                const uint32_t align = size < 4096u ? 4096u : size;
                next_mem = (next_mem + align - 1u) & ~(align - 1u);
                pci_write32(0, slot, func, off, next_mem);
                next_mem += align;
                if ((orig & 0x6u) == 0x4u) { // 64-bit BAR
                    pci_write32(0, slot, func, static_cast<uint16_t>(off + 4u), 0u);
                    ++bar;
                }
            }
            const uint32_t cmd = pci_read32(0, slot, func, 0x04);
            pci_write32(0, slot, func, 0x04, (cmd & 0xFFFFu) | 0x0006u); // MEM + Bus Master
            // HP Diva GSP PCI serial card (103c:1048): BAR0 is MMIO 16550 UART #1 (QEMU <= 11.0 C3700 / A400).
            if (id == 0x1048103Cu) {
                const uint32_t bar0 = pci_read32(0, slot, func, 0x10) & ~0xFu;
                if (bar0 != 0u) g_uart_phys = kElroyPciMemBias | static_cast<uint64_t>(bar0);
            }
        }
    }
}

hal::CpuId current_cpu_id() { return 0; }
const char* cpu_start(hal::CpuId, void (*)(hal::CpuId)) { return "unsupported"; }
void ipi_send(hal::CpuId) {}
void cpu_idle() { asm volatile("nop"); }

void wait_for_interrupt() {
    asm volatile("ssm 0x01, %%r0\n\tnop\n\tnop\n\trsm 0x01, %%r0" ::: "memory");
}

[[noreturn]] void halt() {
    asm volatile("rsm 0x01, %%r0" ::: "memory");
    for (;;) asm volatile("nop");
}

[[noreturn]] void shutdown() {
    asm volatile(".word 0xfffdead0" ::: "memory"); // QEMU HPPA halt/poweroff
    halt();
}

[[noreturn]] void reboot() {
    asm volatile(".word 0xfffdead1" ::: "memory"); // QEMU HPPA reset
    halt();
}

void print_hex64(uint64_t v) {
    static constexpr char hex[] = "0123456789abcdef";
    for (int s = 60; s >= 0; s -= 4) console_putc(hex[(v >> s) & 0xFu]);
}

} // namespace

static void resume_task(TrapFrame64* frame) {
    restart_operation(*g_current_task);
    *frame = *g_current_task;
    frame->sr4 = static_cast<uint64_t>(g_current_aspace);
}

extern "C" void hal_trap_dispatch(TrapFrame64* frame) {
    const bool from_user = (frame->iiaoq0 & 3ULL) != 0ULL;
    TrapFrame64* caller = (from_user && g_current_task) ? g_current_task : nullptr;
    if (caller) *caller = *frame;

    // Fast path: ITLB miss (vector 6) and DTLB miss (vector 15).
    if (from_user && (frame->vector == 6ULL || frame->vector == 15ULL)) {
        const bool is_inst = (frame->vector == 6ULL);
        // On PA 2.0, CR_IOR upper two bits carry the base register's space-select bits;
        // mask to the 62-bit virtual offset (and our user window is below 4 GiB).
        const uint64_t va = is_inst ? (frame->iiaoq0 & ~3ULL) : (frame->ior & 0x3FFFFFFFFFFFFFFFULL);
        AspaceRec* rec = g_aspaces.get(g_current_aspace);
        if (rec && va >= kUserVirtBase && va < kUserVirtBase + kUserVirtSize) {
            const uint64_t entry = rec->pt.get(static_cast<size_t>((va - kUserVirtBase) >> kPageShift), id_to_virt);
            if ((entry & kSwPresent) && !(entry & kSwProtNone)) {
                insert_tlb(is_inst, static_cast<uint64_t>(g_current_aspace), va, entry);
                return;
            }
        }
        if (g_callbacks && g_callbacks->on_user_fault) {
            g_callbacks->on_user_fault(static_cast<uint32_t>(frame->vector), frame->iiaoq0 & ~3ULL, va);
            if (g_current_task) {
                resume_task(frame);
                return;
            }
        }
        halt();
    }

    // Vector 4: External interrupt (EIRR bit 63 = Interval Timer).
    if (frame->vector == 4ULL) {
        uint64_t eirr = rd_eirr() & g_eiem;
        if (eirr) wr_eirr(eirr);
        if (eirr & kEirrTimerBit) {
            (void)read_it_64();
            if (g_callbacks && g_callbacks->on_timer_tick) g_callbacks->on_timer_tick();
            eirr &= ~kEirrTimerBit;
        }
        while (eirr) {
            const uint32_t irq = static_cast<uint32_t>(__builtin_clzll(eirr));
            eirr &= ~(kEirrTimerBit >> irq);
            if (g_callbacks && g_callbacks->on_irq) g_callbacks->on_irq(irq);
        }
        if (from_user && g_current_task) {
            resume_task(frame);
        }
        return;
    }

    // Vector 9: Break instruction trap (break 0, 8 / break 8, 0 = syscall; break 0, 0 = breakpoint).
    if (from_user && frame->vector == 9ULL) {
        const uint32_t iir = static_cast<uint32_t>(frame->iir);
        if (iir == 0x00000008u || iir == 0x00010000u) {
            if (caller) {
                caller->iiaoq0 = caller->iiaoq1;
                caller->iiaoq1 = caller->iiaoq0 + 4ULL;
            }
            if (g_callbacks && g_callbacks->on_syscall) {
                const intptr_t res = g_callbacks->on_syscall(frame->r[20], frame->r[26], frame->r[25], frame->r[24]);
                if (caller && g_current_task == caller) caller->r[28] = static_cast<uint64_t>(res);
            } else if (caller && g_current_task == caller) {
                caller->r[28] = ~0ULL;
            }
            if (g_current_task) {
                resume_task(frame);
            }
            return;
        }
        if (iir == 0u && caller && g_callbacks && g_callbacks->on_debug_trap(hal::DebugTrap::kBreakpoint)) {
            resume_task(frame);
            return;
        }
    }

    if (!from_user) {
        console_write("[hppa64] KERNEL TRAP vec=0x", 27);
        print_hex64(frame->vector);
        console_write(" pc=0x", 6);
        print_hex64(frame->iiaoq0);
        console_write(" ior=0x", 7);
        print_hex64(frame->ior);
        console_write(" iir=0x", 7);
        print_hex64(frame->iir);
        console_putc('\n');
        halt();
    }

    if (g_callbacks && g_callbacks->on_user_fault) {
        const uint64_t fault_va = (frame->vector == 15ULL || frame->vector == 17ULL || frame->vector == 18ULL ||
                                   frame->vector == 20ULL || frame->vector == 26ULL || frame->vector == 28ULL)
                                      ? (frame->ior & 0x3FFFFFFFFFFFFFFFULL)
                                      : (frame->iiaoq0 & ~3ULL);
        g_callbacks->on_user_fault(static_cast<uint32_t>(frame->vector), frame->iiaoq0 & ~3ULL, fault_va);
        if (g_current_task) {
            resume_task(frame);
            return;
        }
    }
    halt();
}

extern "C" [[noreturn]] void hal_main(uint64_t cmdline_pa) {
    // SeaBIOS stores CPU_HPA in cr7 (0xFFFFFFFFFFFB0000 on QEMU 11.0, 0xFFFFFFFFFFFA0000 on newer QEMU).
    register uint64_t cpu_hpa asm("r28") = 0;
    asm volatile(".word 0x00e008bc" : "=r"(cpu_hpa)); // mfctl cr7, %r28
    if (cpu_hpa != 0ULL) g_rtc_base = cpu_hpa + 0x10ULL;

    init_elroy_pci();
    init_uart();
    g_last_it = rd_cr16();
    wr_eiem(g_eiem);

    if (cmdline_pa != 0ULL && cmdline_pa < 0x10000000ULL) {
        const char* src = reinterpret_cast<const char*>(cmdline_pa);
        size_t i = 0;
        while (i + 1u < sizeof(g_cmdline) && src[i] != '\0' && src[i] != '\n') {
            g_cmdline[i] = src[i];
            ++i;
        }
        g_cmdline[i] = '\0';
    }

    const uint64_t k_end_pa = (reinterpret_cast<uint64_t>(_kernel_end) + 0xFFFFFULL) & ~0xFFFFFULL;
    uint64_t total_ram = mmio_r32(kPageZeroMaxMem);
    if (total_ram == 0ULL) total_ram = 256ULL * 1024ULL * 1024ULL;
    if (total_ram > 0xF0000000ULL) total_ram = 0xF0000000ULL;
    g_mem_regions[0] = hal::MemRegion{
        .base = k_end_pa,
        .size = (total_ram > k_end_pa) ? (total_ram - k_end_pa) : 0ULL,
        .kind = hal::kMemUsable,
        .reserved = 0,
    };

    const uint32_t mod_count = hal::fill_boot_modules(g_boot_modules);

    static const hal::HalOps ops{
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
        .ctx_set_retval = ctx_set_retval,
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
        .reboot = reboot,
        .aspace_query_page = aspace_query_page,
        .rtc_unix_secs = rtc_read_epoch,
        .wait_for_interrupt = wait_for_interrupt,
    };

    static const hal::BootInfo boot{
        .abi_version = hal::kAbiVersion,
        .word_bits = 64,
        .boot_cpu_id = 0,
        .page_size = kPageSize,
        .platform_blob = 0,
        .timer_freq_hz = kTimerFreqHz,
        .user_vbase = kUserVirtBase,
        .user_vsize = kUserVirtSize,
        .mem_regions = g_mem_regions,
        .mem_region_count = 1,
        .modules = g_boot_modules,
        .module_count = mod_count,
        .cpu_count = 1,
        .idle_ticks = true,
        .console_kind = abi::kConsole16550Mmio,
        .console_io_port = 0,
        .console_irq = 0,
        .reserved_pad = 0,
        .console_phys = g_uart_phys,
        .blk_mmio_phys = 0,
        .net_mmio_phys = 0,
        .blk_io_port = 0,
        .net_io_port = 0,
        .blk_irq = 0,
        .net_irq = 0,
        .arch_name = "hppa64",
        .platform_name = "c3700",
        .pci_io_phys = kElroy0PciIoBase,
        .pci_mem_phys = kElroyPciMemBias,
        .call_frame = 0,
        .phys_map_base = 0,
        .cmdline = g_cmdline[0] ? g_cmdline : nullptr,
    };

    kern_main(ops, boot);
    halt();
}
