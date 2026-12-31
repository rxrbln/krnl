// HP PA-RISC B160L (32-bit PA 1.1, LASI serial, Dino PCI, software-refilled TLB) HAL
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

struct TrapFrame32 {
    uint32_t r[32];      // r[0..31] (r[30] = saved sp)
    uint32_t ipsw;       // cr22
    uint32_t iiaoq0;     // cr18 head (bits 1:0 = PL)
    uint32_t iiaoq1;     // cr18 tail
    uint32_t iir;        // cr19
    uint32_t ior;        // cr21
    uint32_t isr;        // cr20
    uint32_t sar;        // cr11
    uint32_t cr27;       // TLS pointer
    uint32_t vector;     // IVA vector 0..31
    uint32_t sr4;        // user space ID (0 for kernel)
    uint32_t pad[6];
};
static_assert(sizeof(TrapFrame32) == 192);
static_assert(sizeof(TrapFrame32) <= sizeof(hal::TaskContext::storage));

[[noreturn]] void hal_enter_user_mode_asm(const TrapFrame32* frame);
void hppa_itlb_insert(uint32_t space, uint32_t va, uint32_t pa_field, uint32_t prot);
void hppa_dtlb_insert(uint32_t space, uint32_t va, uint32_t pa_field, uint32_t prot);
void hppa_tlb_purge_page(uint32_t space, uint32_t va);
void hppa_fpu_save(void* dst);
void hppa_fpu_load(const void* src);
}

namespace {

constexpr uint32_t kPageSize      = 4096u;
constexpr uint32_t kPageShift     = 12u;
constexpr uint32_t kUserVirtBase  = 0x10000000u;
constexpr size_t   kUserVirtSize  = hal::SoftPageTable::kMaxPages * 4096u; // 1 GiB
static_assert(kUserVirtBase + kUserVirtSize - 4096 == abi::kVdsoClockAddr,
              "programs read the vDSO page at the top of the user window");

// HP B160L physical MMIO bases
constexpr uint32_t kLasiSerial    = 0xFFD05800u; // NS16550A SERIAL_1
constexpr uint32_t kLasiPower     = 0xFFD0C000u;
constexpr uint32_t kDinoBase      = 0xFFF80000u; // Dino PCI host bridge
constexpr uint32_t kDinoPciAddr   = kDinoBase + 0x064u;
constexpr uint32_t kDinoPciData   = kDinoBase + 0x068u;
constexpr uint32_t kDinoIoAddrEn  = kDinoBase + 0x080u;
constexpr uint32_t kDinoIrqMask   = kDinoBase + 0x004u; // IMR
constexpr uint32_t kDinoIrqReq    = kDinoBase + 0x000u; // IRR0
constexpr uint32_t kDinoPciMem    = 0xF2000000u;
constexpr uint32_t kCpuRtcBase    = 0xFFFB0010u;

constexpr uint32_t kPageZeroMaxMem = 0x39Cu; // IMM_MAX_MEM of the firmware's Page Zero: RAM from address 0 on

// QEMU B160L Interval Timer (cr16) runs at 250 MHz.
constexpr uint64_t kItFreqHz      = 250'000'000ULL;
constexpr uint64_t kTimerFreqHz   = 1'000'000ULL; // 1 MHz microsecond ticks

// PA-RISC 1.1 PSW (LSB = bit 0):
//   bit 0  (0x00000001) = I (External interrupt enable)
//   bit 1  (0x00000002) = D (Data address translation)
//   bit 2  (0x00000004) = P (Protection ID enable)
//   bit 3  (0x00000008) = Q (Collect interruption state)
//   bit 18 (0x00040000) = C (Code address translation)
constexpr uint32_t kUserPsw       = 0x0004000Bu; // C=1, Q=1, D=1, I=1

inline uintptr_t id_to_virt(hal::PhysAddr pa) { return static_cast<uintptr_t>(pa); }

inline uint8_t mmio_r8(uint32_t pa) {
    return *reinterpret_cast<const volatile uint8_t*>(pa);
}
inline void mmio_w8(uint32_t pa, uint8_t v) {
    *reinterpret_cast<volatile uint8_t*>(pa) = v;
}
inline uint32_t mmio_r32(uint32_t pa) {
    return *reinterpret_cast<const volatile uint32_t*>(pa);
}
inline void mmio_w32(uint32_t pa, uint32_t v) {
    *reinterpret_cast<volatile uint32_t*>(pa) = v;
}

inline uint32_t rd_cr16() {
    uint32_t v = 0;
    asm volatile("mfctl %%cr16, %0" : "=r"(v));
    return v;
}
inline void wr_cr16(uint32_t v) {
    asm volatile("mtctl %0, %%cr16" : : "r"(v));
}
inline uint32_t rd_eirr() {
    uint32_t v = 0;
    asm volatile("mfctl %%cr23, %0" : "=r"(v));
    return v;
}
inline void wr_eirr(uint32_t v) {
    asm volatile("mtctl %0, %%cr23" : : "r"(v));
}
inline void wr_eiem(uint32_t v) {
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
TrapFrame32*  g_current_task = nullptr;
hal::TaskContext* g_current_ctx = nullptr; // whose floating-point registers are loaded
hal::AspaceId g_current_aspace = 0;

uint32_t g_last_it = 0;
uint64_t g_it_accum = 0;
uint32_t g_eiem = 0x80000000u; // Bit 0 (MSB) = Interval Timer

void init_uart() {
    mmio_w8(kLasiSerial + hw::kUartIer, 0);
    mmio_w8(kLasiSerial + hw::kUartLcr, hw::kUartLcrDlab);
    mmio_w8(kLasiSerial + hw::kUartDll, 1);
    mmio_w8(kLasiSerial + hw::kUartDlm, 0);
    mmio_w8(kLasiSerial + hw::kUartLcr, hw::kUartLcr8);
    mmio_w8(kLasiSerial + hw::kUartFcr, hw::kUartFcrStart);
    mmio_w8(kLasiSerial + hw::kUartMcr, hw::kUartMcrStart);
}

void console_putc(char c) {
    for (uint32_t i = 0; i < 100000u; ++i) {
        if ((mmio_r8(kLasiSerial + hw::kUartLsr) & hw::kUartLsrThre) != 0) break;
    }
    mmio_w8(kLasiSerial + 0, static_cast<uint8_t>(c));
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
    const uint64_t us = deadline_ticks > now + 100u ? deadline_ticks - now : 100u; // never behind the counter
    const uint64_t cycles = (us > 10'000'000ULL ? 10'000'000ULL : us) * 250ULL;
    wr_cr16(rd_cr16() + static_cast<uint32_t>(cycles));
    wr_eiem(g_eiem);
}

uint64_t rtc_read_epoch() {
    return static_cast<uint64_t>(mmio_r32(kCpuRtcBase));
}

void register_callbacks(const hal::KernelCallbacks* cb) {
    g_callbacks = cb;
    g_aspaces.init(cb, id_to_virt, 65535u);
}

bool irq_enable(hal::IrqId irq) {
    if (irq >= 32u) return false;
    g_eiem |= (0x80000000u >> irq);
    wr_eiem(g_eiem);
    return true;
}

// SoftPageTable entry format (32-bit):
//   bits 31:12 = physical page address
//   bit 0 = Present, bit 1 = Write, bit 2 = Exec, bit 3 = Uncached/MMIO
constexpr uint32_t kSwPresent  = 1u << 0;
constexpr uint32_t kSwWrite    = 1u << 1;
constexpr uint32_t kSwExec     = 1u << 2;
constexpr uint32_t kSwUncached = 1u << 3;
constexpr uint32_t kSwProtNone = 1u << 4;

void insert_tlb(bool is_inst, uint32_t space, uint32_t va, uint32_t entry) {
    const uint32_t pa = entry & ~0xFFFu;
    const uint32_t pa_field = pa >> 7; // PA[31:12] in LSB bits 24..5 (PA-RISC 1.1 iitlba/idtlba)
    uint32_t ar = 0x0Fu; // Read-only, PL <= 3
    if ((entry & (kSwWrite | kSwExec)) == (kSwWrite | kSwExec)) ar = 0x3Fu;
    else if (entry & kSwExec) ar = 0x2Fu;
    else if (entry & kSwWrite) ar = 0x1Fu;
    uint32_t prot = (ar << 20);                  // PA-RISC 1.1 bits 5..11 = LSB 26..20
    if (entry & kSwWrite) prot |= (1u << 28);    // D = 1 (bit 3 = LSB 28, dirty)
    if (entry & kSwUncached) prot |= (1u << 19); // U = 1 (bit 12 = LSB 19, uncached MMIO)
    if (is_inst) hppa_itlb_insert(space, va & ~0xFFFu, pa_field, prot);
    else         hppa_dtlb_insert(space, va & ~0xFFFu, pa_field, prot);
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
    // The next address space gets the number, and with it what the TLB still holds of this one.
    rec->pt.for_each(id_to_virt, [&](size_t page, uint64_t) {
        hppa_tlb_purge_page(static_cast<uint32_t>(id), kUserVirtBase + (static_cast<uint32_t>(page) << kPageShift));
    });
    if (g_callbacks && g_callbacks->free_pt_page) {
        rec->pt.release(g_callbacks, id_to_virt);
    }
    g_aspaces.release(id);
}

bool aspace_map_page(hal::AspaceId id, hal::VirtAddr va, hal::PhysAddr pa, uint32_t flags) {
    AspaceRec* rec = g_aspaces.get(id);
    if (!rec) return false;
    const uint32_t v = static_cast<uint32_t>(va);
    if (v < kUserVirtBase || v >= kUserVirtBase + kUserVirtSize) return false;
    const size_t page_idx = (v - kUserVirtBase) >> kPageShift;
    uint32_t entry = 0;
    if (flags != 0u) {
        entry = (static_cast<uint32_t>(pa) & ~0xFFFu) | kSwPresent;
        if (flags & hal::kMapProtNone) {
            entry |= kSwProtNone;
        } else {
            if (flags & hal::kMapWrite) entry |= kSwWrite;
            if (flags & hal::kMapExec)  entry |= kSwExec;
        }
        if ((flags & hal::kMapDevice) || static_cast<uint32_t>(pa) >= 0xF0000000u) entry |= kSwUncached;
    }
    if (!rec->pt.set(page_idx, entry, g_callbacks, id_to_virt)) return false;
    hppa_tlb_purge_page(static_cast<uint32_t>(id), v & ~0xFFFu);
    return true;
}

bool aspace_query_page(hal::AspaceId id, hal::VirtAddr va, hal::PhysAddr* out_pa, uint32_t* out_flags) {
    AspaceRec* rec = g_aspaces.get(id);
    if (!rec) return false;
    const uint32_t v = static_cast<uint32_t>(va);
    if (v < kUserVirtBase || v >= kUserVirtBase + kUserVirtSize) return false;
    const uint32_t entry = static_cast<uint32_t>(rec->pt.get((v - kUserVirtBase) >> kPageShift, id_to_virt));
    if ((entry & kSwPresent) == 0u) return false;
    if (out_pa) *out_pa = entry & ~0xFFFu;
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
    auto* f = reinterpret_cast<TrapFrame32*>(ctx->storage);
    for (size_t i = 0; i < sizeof(*f); ++i) reinterpret_cast<uint8_t*>(f)[i] = 0;
    for (size_t i = 0; i < sizeof(ctx->fpu); ++i) ctx->fpu[i] = 0;
    // Bit 1 marks the pointer to a function descriptor of a shared library: code, global pointer
    uint32_t desc[2] = {static_cast<uint32_t>(entry), 0};
    if ((entry & 2u) != 0 && !copy_from_user(desc, entry & ~hal::VirtAddr{3}, sizeof(desc))) desc[0] = 0;
    const uint32_t pc = desc[0] | 3u; // PL = 3 (user mode)
    f->ipsw   = kUserPsw;
    f->iiaoq0 = pc;
    f->iiaoq1 = pc + 4u;
    f->r[19]  = desc[1];
    f->r[26]  = static_cast<uint32_t>(arg0);
    f->r[27]  = kUserVirtBase; // $global$ = 0x10000000 (PA-RISC DP)
    f->r[30]  = static_cast<uint32_t>(user_sp);
    f->sr4    = static_cast<uint32_t>(g_current_aspace);
    ctx->fpu_valid = 1; // all zero: round to nearest
    ctx->step = false;
    ctx->tls = 0;
}

hal::Word ctx_get_retval(const hal::TaskContext* ctx) {
    return reinterpret_cast<const TrapFrame32*>(ctx->storage)->r[28];
}

void ctx_set_retval(hal::TaskContext* ctx, hal::Word value) {
    reinterpret_cast<TrapFrame32*>(ctx->storage)->r[28] = static_cast<uint32_t>(value);
}

void ctx_set_tls(hal::TaskContext* ctx, hal::Word tp) {
    ctx->tls = tp;
    reinterpret_cast<TrapFrame32*>(ctx->storage)->cr27 = static_cast<uint32_t>(tp);
}

hal::Word ctx_get_tls(const hal::TaskContext* ctx) {
    return reinterpret_cast<const TrapFrame32*>(ctx->storage)->cr27;
}

void ctx_store(hal::TaskContext* ctx) {
    if (ctx && ctx == g_current_ctx) hppa_fpu_save(ctx->fpu);
}

void ctx_load(const hal::TaskContext* ctx) {
    if (ctx && ctx == g_current_ctx) hppa_fpu_load(ctx->fpu);
}

constexpr hal::RegDesc kRegs[] = {
    {"pc",   offsetof(TrapFrame32, iiaoq0), 4, hal::RegRole::kPc, ~3ULL},
    {"sp",   offsetof(TrapFrame32, r[30]),  4, hal::RegRole::kSp},
    {"rp",   offsetof(TrapFrame32, r[2]),   4, hal::RegRole::kRa},
    {"npc",  offsetof(TrapFrame32, iiaoq1), 4, hal::RegRole::kGp, ~3ULL},
    {"dp",   offsetof(TrapFrame32, r[27]),  4, hal::RegRole::kGp},
    {"r1",   offsetof(TrapFrame32, r[1]),   4, hal::RegRole::kGp},
    {"r3",   offsetof(TrapFrame32, r[3]),   4, hal::RegRole::kGp},
    {"r4",   offsetof(TrapFrame32, r[4]),   4, hal::RegRole::kGp},
    {"r5",   offsetof(TrapFrame32, r[5]),   4, hal::RegRole::kGp},
    {"r6",   offsetof(TrapFrame32, r[6]),   4, hal::RegRole::kGp},
    {"r7",   offsetof(TrapFrame32, r[7]),   4, hal::RegRole::kGp},
    {"r8",   offsetof(TrapFrame32, r[8]),   4, hal::RegRole::kGp},
    {"r9",   offsetof(TrapFrame32, r[9]),   4, hal::RegRole::kGp},
    {"r10",  offsetof(TrapFrame32, r[10]),  4, hal::RegRole::kGp},
    {"r11",  offsetof(TrapFrame32, r[11]),  4, hal::RegRole::kGp},
    {"r12",  offsetof(TrapFrame32, r[12]),  4, hal::RegRole::kGp},
    {"r13",  offsetof(TrapFrame32, r[13]),  4, hal::RegRole::kGp},
    {"r14",  offsetof(TrapFrame32, r[14]),  4, hal::RegRole::kGp},
    {"r15",  offsetof(TrapFrame32, r[15]),  4, hal::RegRole::kGp},
    {"r16",  offsetof(TrapFrame32, r[16]),  4, hal::RegRole::kGp},
    {"r17",  offsetof(TrapFrame32, r[17]),  4, hal::RegRole::kGp},
    {"r18",  offsetof(TrapFrame32, r[18]),  4, hal::RegRole::kGp},
    {"r19",  offsetof(TrapFrame32, r[19]),  4, hal::RegRole::kGp},
    {"r20",  offsetof(TrapFrame32, r[20]),  4, hal::RegRole::kGp},
    {"r21",  offsetof(TrapFrame32, r[21]),  4, hal::RegRole::kGp},
    {"r22",  offsetof(TrapFrame32, r[22]),  4, hal::RegRole::kGp},
    {"r23",  offsetof(TrapFrame32, r[23]),  4, hal::RegRole::kGp},
    {"r24",  offsetof(TrapFrame32, r[24]),  4, hal::RegRole::kGp},
    {"r25",  offsetof(TrapFrame32, r[25]),  4, hal::RegRole::kGp},
    {"r26",  offsetof(TrapFrame32, r[26]),  4, hal::RegRole::kGp},
    {"r28",  offsetof(TrapFrame32, r[28]),  4, hal::RegRole::kGp},
    {"r29",  offsetof(TrapFrame32, r[29]),  4, hal::RegRole::kGp},
    {"r31",  offsetof(TrapFrame32, r[31]),  4, hal::RegRole::kGp},
    {"ipsw", offsetof(TrapFrame32, ipsw),   4, hal::RegRole::kStatus, 0ULL},
};

bool ctx_reg(const hal::TaskContext* ctx, uint32_t idx, hal::CtxReg& out) {
    if (!hal::ctx_reg_from_table(kRegs, sizeof(kRegs) / sizeof(kRegs[0]), ctx, idx, out)) return false;
    if (kRegs[idx].off == offsetof(TrapFrame32, iiaoq0) || kRegs[idx].off == offsetof(TrapFrame32, iiaoq1))
        out.value &= ~hal::Word{3}; // without the privilege level
    return true;
}

bool ctx_set_reg(hal::TaskContext* ctx, uint32_t idx, hal::Word value) {
    if (!ctx) return false;
    if (idx == 0) {
        auto* tf = reinterpret_cast<TrapFrame32*>(ctx->storage);
        const uint32_t pc = (static_cast<uint32_t>(value) & ~3u) | 3u; // keep PL=3 (user mode)
        tf->iiaoq0 = pc;
        tf->iiaoq1 = ((pc & ~3u) + 4u) | 3u;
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
    g_current_task = ctx ? reinterpret_cast<TrapFrame32*>(ctx->storage) : nullptr;
    if (aspace != hal::kInvalidAspace) g_current_aspace = aspace;
    if (g_current_task) g_current_task->sr4 = static_cast<uint32_t>(g_current_aspace);
}

// The program was interrupted in an operation that is to start again (abi/hppa.h). Until it goes on, its state tells where that was.
void restart_operation(TrapFrame32& f) {
    constexpr uint32_t kNullify = 0x00200000u, kBranchTaken = 0x00080000u, kPrivilege = 3u;
    const uint32_t start = f.r[31] & ~kPrivilege, len = f.r[29] - KRNL_HPPA_RESTART;
    if (len >= 64u || (f.iiaoq0 & ~kPrivilege) - start >= len) return;
    f.iiaoq0 = start | (f.iiaoq0 & kPrivilege);
    f.iiaoq1 = f.iiaoq0 + 4u;
    f.ipsw &= ~(kNullify | kBranchTaken);
}

[[noreturn]] void task_run_current() {
    restart_operation(*g_current_task);
    g_current_task->sr4 = static_cast<uint32_t>(g_current_aspace);
    hal_enter_user_mode_asm(g_current_task);
}

// Dino PCI config space (big-endian CPU, little-endian PCI data -> bswap32).
uint32_t pci_read32(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset) {
    if (bus != 0 || slot >= 32u || func >= 8u) return 0xFFFFFFFFu;
    const uint32_t addr = (static_cast<uint32_t>(bus) << 16) | (static_cast<uint32_t>(slot) << 11) |
                          (static_cast<uint32_t>(func) << 8) | (offset & 0xFCu);
    mmio_w32(kDinoPciAddr, addr);
    return __builtin_bswap32(mmio_r32(kDinoPciData));
}

void pci_write32(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset, uint32_t val) {
    if (bus != 0 || slot >= 32u || func >= 8u) return;
    const uint32_t addr = (static_cast<uint32_t>(bus) << 16) | (static_cast<uint32_t>(slot) << 11) |
                          (static_cast<uint32_t>(func) << 8) | (offset & 0xFCu);
    mmio_w32(kDinoPciAddr, addr);
    mmio_w32(kDinoPciData, __builtin_bswap32(val));
}

void init_dino_pci() {
    // Enable Dino PCI MMIO forwarding windows 0xF1000000..0xF7FFFFFF.
    mmio_w32(kDinoIoAddrEn, 0x000000FEu);
    uint32_t next_mem = kDinoPciMem;
    for (uint8_t slot = 0; slot < 16u; ++slot) {
        const uint32_t id = pci_read32(0, slot, 0, 0x00);
        if (id == 0xFFFFFFFFu || id == 0u) continue;
        for (uint8_t bar = 0; bar < 6u; ++bar) {
            const uint16_t off = static_cast<uint16_t>(0x10u + bar * 4u);
            const uint32_t orig = pci_read32(0, slot, 0, off);
            if ((orig & 1u) != 0u) continue; // I/O BAR
            pci_write32(0, slot, 0, off, 0xFFFFFFFFu);
            const uint32_t mask = pci_read32(0, slot, 0, off) & ~0xFu;
            if (mask == 0u || mask == 0xFFFFFFF0u) {
                pci_write32(0, slot, 0, off, orig);
                continue;
            }
            const uint32_t size = (~mask) + 1u;
            const uint32_t align = size < 4096u ? 4096u : size;
            next_mem = (next_mem + align - 1u) & ~(align - 1u);
            pci_write32(0, slot, 0, off, next_mem);
            next_mem += align;
            if ((orig & 0x6u) == 0x4u) { // 64-bit BAR
                pci_write32(0, slot, 0, static_cast<uint16_t>(off + 4u), 0u);
                ++bar;
            }
        }
        const uint32_t cmd = pci_read32(0, slot, 0, 0x04);
        pci_write32(0, slot, 0, 0x04, (cmd & 0xFFFFu) | 0x0006u); // MEM + Bus Master
    }
}

hal::CpuId current_cpu_id() { return 0; }
const char* cpu_start(hal::CpuId, void (*)(hal::CpuId)) { return "unsupported"; }
void ipi_send(hal::CpuId) {}
void cpu_idle() { asm volatile("nop"); }

void wait_for_interrupt() {
    // Enable external interrupts briefly and poll for IT/device IRQ.
    asm volatile("ssm 0x01, %%r0\n\tnop\n\tnop\n\trsm 0x01, %%r0" ::: "memory");
}

[[noreturn]] void halt() {
    asm volatile("rsm 0x01, %%r0" ::: "memory");
    for (;;) asm volatile("nop");
}

[[noreturn]] void shutdown() {
    mmio_w32(kLasiPower, 2u); // power off
    halt();
}
[[noreturn]] void reboot() { halt(); }

void print_hex(uint32_t v) {
    static constexpr char hex[] = "0123456789abcdef";
    for (int s = 28; s >= 0; s -= 4) console_putc(hex[(v >> s) & 0xFu]);
}

} // namespace

static void resume_task(TrapFrame32* frame) {
    restart_operation(*g_current_task);
    *frame = *g_current_task;
    frame->sr4 = static_cast<uint32_t>(g_current_aspace);
}

extern "C" void hal_trap_dispatch(TrapFrame32* frame) {
    const bool from_user = (frame->iiaoq0 & 3u) != 0u;
    TrapFrame32* caller = (from_user && g_current_task) ? g_current_task : nullptr;
    if (caller) *caller = *frame;

    // Fast path: ITLB miss (vector 6) and DTLB miss (vector 15).
    if (from_user && (frame->vector == 6u || frame->vector == 15u)) {
        const bool is_inst = (frame->vector == 6u);
        const uint32_t va = is_inst ? (frame->iiaoq0 & ~3u) : frame->ior;
        AspaceRec* rec = g_aspaces.get(g_current_aspace);
        if (rec && va >= kUserVirtBase && va < kUserVirtBase + kUserVirtSize) {
            const uint32_t entry = static_cast<uint32_t>(rec->pt.get((va - kUserVirtBase) >> kPageShift, id_to_virt));
            if ((entry & kSwPresent) && !(entry & kSwProtNone)) {
                insert_tlb(is_inst, static_cast<uint32_t>(g_current_aspace), va, entry);
                return;
            }
        }
        // Not mapped -> demand fault / user fault.
        if (g_callbacks && g_callbacks->on_user_fault) {
            g_callbacks->on_user_fault(frame->vector, frame->iiaoq0 & ~3u, va);
            if (g_current_task) {
                resume_task(frame);
                return;
            }
        }
        halt();
    }

    // Vector 4: External interrupt (EIRR bit 0 = Interval Timer).
    if (frame->vector == 4u) {
        uint32_t eirr = rd_eirr() & g_eiem;
        if (eirr) wr_eirr(eirr); // Clear handled bits (write-1-to-clear)
        if (eirr & 0x80000000u) {
            (void)read_it_64();
            if (g_callbacks && g_callbacks->on_timer_tick) g_callbacks->on_timer_tick();
            eirr &= ~0x80000000u;
        }
        while (eirr) {
            const uint32_t irq = static_cast<uint32_t>(__builtin_clz(eirr));
            eirr &= ~(0x80000000u >> irq);
            if (g_callbacks && g_callbacks->on_irq) g_callbacks->on_irq(irq);
        }
        if (from_user && g_current_task) {
            resume_task(frame);
        }
        return;
    }

    // Vector 9: Break instruction trap (break 8, 0 / break 0, 8 = syscall; break 0, 0 = breakpoint).
    if (from_user && frame->vector == 9u) {
        if (frame->iir == 0x00000008u || frame->iir == 0x00010000u) {
            // Advance IIAOQ past the break instruction.
            if (caller) {
                caller->iiaoq0 = caller->iiaoq1;
                caller->iiaoq1 = caller->iiaoq0 + 4u;
            }
            if (g_callbacks && g_callbacks->on_syscall) {
                const intptr_t res = g_callbacks->on_syscall(frame->r[20], frame->r[26], frame->r[25], frame->r[24]);
                if (caller && g_current_task == caller) caller->r[28] = static_cast<uint32_t>(res);
            } else if (caller && g_current_task == caller) {
                caller->r[28] = static_cast<uint32_t>(-1);
            }
            if (g_current_task) {
                resume_task(frame);
            }
            return;
        }
        if (frame->iir == 0u && caller && g_callbacks && g_callbacks->on_debug_trap(hal::DebugTrap::kBreakpoint)) {
            resume_task(frame);
            return;
        }
    }

    if (!from_user) {
        console_write("[hppa] KERNEL TRAP vec=0x", 25);
        print_hex(frame->vector);
        console_write(" pc=0x", 6);
        print_hex(frame->iiaoq0);
        console_write(" ior=0x", 7);
        print_hex(frame->ior);
        console_write(" iir=0x", 7);
        print_hex(frame->iir);
        console_putc('\n');
        halt();
    }

    if (g_callbacks && g_callbacks->on_user_fault) {
        const uint32_t fault_va = (frame->vector == 15u || frame->vector == 17u || frame->vector == 18u ||
                                   frame->vector == 20u || frame->vector == 26u || frame->vector == 28u)
                                      ? frame->ior
                                      : (frame->iiaoq0 & ~3u);
        g_callbacks->on_user_fault(frame->vector, frame->iiaoq0 & ~3u, fault_va);
        if (g_current_task) {
            resume_task(frame);
            return;
        }
    }
    halt();
}

extern "C" [[noreturn]] void hal_main(uint32_t cmdline_pa) {
    init_uart();
    g_last_it = rd_cr16();
    wr_eiem(g_eiem);

    if (cmdline_pa != 0u && cmdline_pa < 0x10000000u) {
        const char* src = reinterpret_cast<const char*>(cmdline_pa);
        size_t i = 0;
        while (i + 1u < sizeof(g_cmdline) && src[i] != '\0' && src[i] != '\n') {
            g_cmdline[i] = src[i];
            ++i;
        }
        g_cmdline[i] = '\0';
    }

    init_dino_pci();

    const uint32_t k_end_pa = (reinterpret_cast<uint32_t>(_kernel_end) + 0xFFFFFu) & ~0xFFFFFu;
    uint32_t total_ram = mmio_r32(kPageZeroMaxMem);
    if (total_ram == 0u) total_ram = 128u * 1024u * 1024u;
    if (total_ram > 0xF0000000u) total_ram = 0xF0000000u;
    g_mem_regions[0] = hal::MemRegion{
        .base = k_end_pa,
        .size = (total_ram > k_end_pa) ? (total_ram - k_end_pa) : 0u,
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
        .word_bits = 32,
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
        .console_irq = 0, // polled LASI NS16550A
        .reserved_pad = 0,
        .console_phys = kLasiSerial,
        .blk_mmio_phys = 0,
        .net_mmio_phys = 0,
        .blk_io_port = 0,
        .net_io_port = 0,
        .blk_irq = 0,
        .net_irq = 0,
        .arch_name = "hppa",
        .platform_name = "b160l",
        .pci_io_phys = 0,
        .pci_mem_phys = 0, // Dino PCI MMIO BARs are already in CPU physical address space (0xF2000000+)
        .call_frame = 0,
        .phys_map_base = 0,
        .cmdline = g_cmdline[0] ? g_cmdline : nullptr,
    };

    kern_main(ops, boot);
    halt();
}
