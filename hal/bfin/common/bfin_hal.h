// Blackfin HAL shared by the boards: caches and memory protection, events, core timer, UART console, tasks.
// Blackfin has no address translation: the address spaces differ in the rights to the pages.
// The chip gives kChip, g_dma, dma_channel(), dma_regs(), flag_regs() and flags_done(), the device tree of the board the rest.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "bfin.h"
#include "modules.h"
#include "abi/bfin.h"
#include "abi/platform.h"
#include "abi/ring.h"
#include "abi/spi.h"
#include "hal/hal.h"
#include "../../common/aspace_registry.h"
#include "../../common/percpu.h"
#include "../../common/usercopy.h"

struct BfinChip {
    // system interrupt controller: words of 32 sources
    uint32_t sic_words;
    uint32_t sic_imask, sic_isr, sic_iwr; // of the first word, the second 4 behind
    uint32_t sic_iar, sic_iars;           // 4 bits for each source; registers for a word
    uint32_t copy_dma; // the memory DMA channel for the start: destination, source
    uint32_t dma_count;
    uint32_t flags;    // pins for any use
    uint32_t core_irq = 0u;       // that of another core
    uint32_t port_functions = 0u; // PORTF_FER of the chips that have it, then G, H and PORT_MUX
};

extern "C" {
extern char bfin_kernel_end[], bfin_stack_top[], bfin_fast[], bfin_fast_end[], bfin_fast_load[], bfin_board[];
extern uint32_t bfin_vector15;
void bfin_kernel();
void bfin_take();
[[noreturn]] void bfin_enter_user(const bfin::Frame* frame);
extern const uint8_t bfin_user_code[];
#define BFIN_DECLARE(sym, name, file) extern const uint8_t g_mod_##sym##_start[], g_mod_##sym##_end[];
BFIN_MODULES(BFIN_DECLARE)
#undef BFIN_DECLARE
void hal_relax();
extern const uint32_t bfin_cplb_words[32];
}

namespace {

using bfin::Frame;

constexpr uint32_t kPageSize = 4096u;
constexpr uint32_t kUserBase = KRNL_BFIN_USER_PAGE; // the kernel and its data have the memory below, out of the programs' reach

constexpr uint32_t kPllCtl = 0xFFC00000u, kPllDiv = 0xFFC00004u;
constexpr uint32_t kUartThr = 0x00u, kUartDll = 0x00u, kUartDlh = 0x04u, kUartIer = 0x04u, kUartLcr = 0x0Cu, kUartLsr = 0x14u, kUartGctl = 0x24u;
constexpr uint16_t kLcr8n1 = 0x03u, kLcrDlab = 0x80u, kLsrThre = 0x20u;

// SEQSTAT.EXCAUSE
constexpr uint32_t kExcauseMask = 0x3Fu, kExcStep = 0x10u, kExcSyscall = 0u, kExcRegister = 1u;
constexpr uint32_t kExcCodeRights = 0x2Bu, kExcCodeTwice = 0x2Du; // descriptors of the code; 0x2C there is none

extern const BfinChip kChip;
uint32_t dma_channel(hal::IrqId irq); // dma_count or more: that is none
uint32_t dma_regs(uint32_t channel);
uint32_t flag_regs(uint32_t flag);
void flags_done(uint32_t reg); // the last one written

const hal::KernelCallbacks* g_callbacks = nullptr;
hal::MemMap g_mem{~0ull};
constexpr uint32_t kRightsShift = 25u, kMaxRam = 512u << 20; // what the controller for SDRAM can address
struct AspaceRec {
    uint32_t cpu; // that its program runs on
    uint32_t devices; // bit n: it has mapped the registers of g_board.devices[n]. In front of the rights: trap.S
    uint32_t* rights[kMaxRam >> kRightsShift];
};
static_assert(offsetof(AspaceRec, rights) == offsetof(AspaceRec, devices) + 4u);
hal::AspaceRegistry<AspaceRec> g_aspaces;
constexpr AspaceRec kNoRights{};

struct Cpu {
    Frame* task; // the context storage of its current task
    hal::AspaceId aspace = hal::kInvalidAspace;
    uint64_t deadline = ~0ull;
    bool stale = true; // the descriptors do not follow the rights any more
    bool ipi;
};
Cpu g_cpu[BFIN_CPUS];
uint32_t g_this = 0; // the CPU that the kernel works for

#if BFIN_CPUS > 1
bool second_due(); // whether the kernel of CPU 1 has something to do
enum class Waits : uint8_t { kNothing, kTurn, kInterrupt, kProgram };
void take_turns(Waits waits); // the kernel of the other CPU goes on
[[noreturn]] void run_second();
const char* cpu_start(hal::CpuId, void (*entry)(hal::CpuId));
void page_moves(uint32_t page, bool far);
void aspace_moves(AspaceRec& rec, uint32_t cpu);
uint32_t far_bytes();
#else
constexpr bool second_due() { return false; }
constexpr uint32_t far_bytes() { return 0u; }
const char* cpu_start(hal::CpuId, void (*)(hal::CpuId)) { return "single CPU"; }
#endif

} // namespace

#include "board.h"
#include "rtc.h"

namespace {

hal::BootModule g_modules[] = {
#define BFIN_MODULE(sym, name, file) {name, g_mod_##sym##_start, 0},
    BFIN_MODULES(BFIN_MODULE)
#undef BFIN_MODULE
};

struct Clocks {
    uint32_t core, system;
} g_clocks;

Clocks clocks() {
    const uint32_t ctl = bfin::read16(kPllCtl), div = bfin::read16(kPllDiv);
    const uint32_t msel = (ctl >> 9) & 0x3Fu;
    const uint32_t vco = g_board.clkin_hz / ((ctl & 1u) + 1u) * (msel ? msel : 64u);
    const uint32_t ssel = div & 0xFu;
    return {vco >> ((div >> 4) & 3u), vco / (ssel ? ssel : 1u)};
}

// Console, polled

uint32_t g_uart = 0xFFC00400u;

void uart_init() {
    const uint32_t divisor = (g_clocks.system / 8u / g_board.console_baud + 1u) / 2u;
    bfin::write16(g_uart + kUartGctl, 1u);
    bfin::write16(g_uart + kUartIer, 0u);
    bfin::write16(g_uart + kUartLcr, kLcrDlab | kLcr8n1);
    bfin::write16(g_uart + kUartDll, divisor & 0xFFu);
    bfin::write16(g_uart + kUartDlh, (divisor >> 8) & 0xFFu);
    bfin::write16(g_uart + kUartLcr, kLcr8n1);
}

void console_putc(char c) {
    if (c == '\n') console_putc('\r');
    while (!(bfin::read16(g_uart + kUartLsr) & kLsrThre)) {}
    bfin::write16(g_uart + kUartThr, static_cast<uint8_t>(c));
}

void console_write(const char* s, size_t n) {
    for (size_t i = 0; i < n; ++i) console_putc(s[i]);
}

int32_t platform_call(const hal::PlatformDevice& dev, abi::PlatformCall& call, void* data) {
    if (dev.kind != abi::kPlatformBfinSpi) return abi::kErrNotImpl;
    if (call.arg[0] >= g_board.spi_chip_count) return abi::kErrNoEnt;
    const SpiChip& chip = g_board.spi_chips[call.arg[0]];
    if (call.op == abi::kSpiSelect) {
        flag_write(chip.flag, (call.arg[1] != 0) != chip.active_low);
        return 0;
    }
    if (call.op != abi::kSpiDescribe || call.data_len != sizeof(abi::SpiChip)) return abi::kErrInval;
    abi::SpiChip out{{}, chip.max_hz, chip.mode, {}};
    for (size_t i = 0; chip.name[i] && i + 1u < sizeof(out.name); ++i) out.name[i] = chip.name[i];
    for (size_t i = 0; chip.node[i] && i + 1u < sizeof(out.node); ++i) out.node[i] = chip.node[i];
    memcpy(data, &out, sizeof(out));
    return 0;
}

// Time: the cycle counter; the core timer raises level 6 at the next deadline

uint64_t timer_now() { return bfin::cycles(); }

void timer_set_next(uint64_t deadline) {
    g_cpu[g_this].deadline = deadline;
    const uint64_t now = timer_now();
    for (const Cpu& c : g_cpu) if (c.deadline > now && c.deadline < deadline) deadline = c.deadline; // one that is over is an event already
    uint64_t delta = deadline > now ? deadline - now : 1u;
    if (delta > 0x7FFFFFFFu) delta = 0x7FFFFFFFu;
    bfin::write32(bfin::kTcntl, bfin::kTcntlPower);
    bfin::write32(bfin::kTscale, 0u);
    bfin::write32(bfin::kTperiod, static_cast<uint32_t>(delta)); // loads the count, too
    bfin::write32(bfin::kTcntl, bfin::kTcntlPower | bfin::kTcntlEnable);
}

// Programs can write the cycle counter, but not reach the core timer, which counts down at the same rate
struct {
    uint64_t cycles;
    uint32_t count;
} g_left; // when the program went on

void clock_leave() { g_left = {timer_now(), bfin::read32(bfin::kTcount)}; }
void clock_check() {
    const uint32_t count = bfin::read32(bfin::kTcount);
    const uint64_t due = g_left.cycles + (g_left.count - count);
    if (timer_now() - due > (count ? 64u : 1000u)) bfin::set_cycles(due); // at 0 it stands until its interrupt is taken
}


// Device interrupts: all of them at level 7, told apart by the status of the system interrupt controller. A line is masked
// when it is reported and the kernel opens it again.

bool irq_enable(hal::IrqId irq) {
    if (irq == 0 || irq >= kChip.sic_words * 32u) return false;
    const uint32_t mask = kChip.sic_imask + irq / 32u * 4u;
    bfin::write32(mask, bfin::read32(mask) | 1u << (irq % 32u));
    return true;
}

void irq_init() {
    for (uint32_t w = 0; w < kChip.sic_words; ++w) {
        bfin::write32(kChip.sic_imask + w * 4u, 0u);
        bfin::write32(kChip.sic_iwr + w * 4u, ~0u);
        for (uint32_t k = 0; k < kChip.sic_iars; ++k) bfin::write32(kChip.sic_iar + (w * kChip.sic_iars + k) * 4u, 0u); // 0: level 7
    }
}

// Reports to the CPU that the kernel works for; true if there was anything.
bool events() {
    Cpu& c = g_cpu[g_this];
    const bool tick = c.deadline <= timer_now(), ipi = c.ipi;
    if (tick) {
        timer_set_next(~0ull);
        g_callbacks->on_timer_tick();
    }
    if (ipi) {
        c.ipi = false;
        g_callbacks->on_ipi(g_this);
    }
    return tick || ipi;
}

// The same with the devices, for CPU 0
bool dispatch() {
    if (!g_callbacks) return false;
    // The controller reports no other interrupt before a handler has taken the last one, so that one runs here
    bfin_take();
    bfin::write32(bfin::kIlat, 0xFF40u);
    if (bfin::read32(bfin::kTcntl) & bfin::kTcntlInt) {
        bfin::write32(bfin::kTcntl, bfin::kTcntlPower);
        timer_set_next(g_cpu[0].deadline); // the time was longer than the timer counts, or it is that of the other CPU
    }
    bool any = events();
    for (uint32_t w = 0; w < kChip.sic_words; ++w) {
        const uint32_t mask = kChip.sic_imask + w * 4u;
        const uint32_t not_core = ~(w == kChip.core_irq / 32u ? 1u << kChip.core_irq % 32u : 0u);
        while (const uint32_t bits = bfin::read32(kChip.sic_isr + w * 4u) & bfin::read32(mask) & not_core) {
            const uint32_t bit = static_cast<uint32_t>(__builtin_ctz(bits));
            bfin::write32(mask, bfin::read32(mask) & ~(1u << bit));
            any = true;
            g_callbacks->on_irq(w * 32u + bit);
        }
    }
    return any;
}

// The kernel keeps its interrupts masked, so what arrives stays pending until it is looked for.
void wait_for_interrupt() {
#if BFIN_CPUS > 1
    while (g_this && !events()) take_turns(Waits::kInterrupt);
    if (g_this) return;
#endif
    while (!dispatch()) hal_relax();
}

uintptr_t phys_ptr(hal::PhysAddr pa) { return static_cast<uintptr_t>(pa); }

// Memory protection. Fixed descriptors for the kernel's memory and for L1, those of the programs' pages come with the first access
// (trap.S). The caches write through: DMA out of a program's buffers needs no write-back.

void scratch(uint32_t offset, uint32_t v) { *reinterpret_cast<volatile uint32_t*>((uint32_t{BFIN_SCRATCH} << 16) + offset) = v; }

uint32_t g_data_fixed = BFIN_CPLB_FIXED; // descriptors for data

void drop_descriptors() {
    for (uint32_t n = BFIN_CPLB_FIXED; n < BFIN_CPLB_COUNT; ++n) {
        if (n >= g_data_fixed) *reinterpret_cast<volatile uint32_t*>(bfin::kDcplbData0 + n * 4u) = 0u;
        *reinterpret_cast<volatile uint32_t*>(bfin::kIcplbData0 + n * 4u) = 0u;
    }
    bfin::csync();
    g_cpu[0].stale = true;
}

void rights_changed() {
    for (Cpu& c : g_cpu) c.stale = true;
}

constexpr uint32_t kFastCode = BFIN_CPLB_VALID | BFIN_CPLB_LOCK | BFIN_CPLB_1M;

void protect_memory() {
    using namespace bfin;
    constexpr uint32_t kKernel = BFIN_CPLB_VALID | BFIN_CPLB_LOCK | BFIN_CPLB_DIRTY | BFIN_CPLB_SUPV_WRITE | BFIN_CPLB_4M;
    scratch(BFIN_EVENT, 0u);
    static_assert(BFIN_DEVICES + kMaxDevices * 8u == BFIN_FIRST_AT);
    scratch(BFIN_FIRST_AT, 0u);
    scratch(BFIN_RAM_END, g_board.ram_bytes);
    scratch(BFIN_RIGHTS, reinterpret_cast<uintptr_t>(kNoRights.rights));
    scratch(BFIN_NEXT_CODE, BFIN_CPLB_FIXED);
    for (uint32_t i = 0; i < 32u; ++i) scratch(BFIN_DATA_CPLB + i * 4u, bfin_cplb_words[i]);
    for (uint32_t i = 0; i < g_board.device_count; ++i) {
        Device& d = g_board.devices[i];
        const uint32_t block = d.base & ~(kUserBase - 1u);
        bool open = block >= 0xFFC00000u; // registers of the chip itself need no descriptor
        for (uint32_t n = BFIN_CPLB_FIXED; n < g_data_fixed; ++n) open = open || read32(kDcplbAddr0 + n * 4u) == block;
        if (!open && g_data_fixed < BFIN_CPLB_COUNT / 2u) {
            write32(kDcplbAddr0 + g_data_fixed * 4u, block);
            write32(kDcplbData0 + g_data_fixed++ * 4u, kKernel);
            open = true;
        }
        if (!open) d.size = 0u;
        scratch(BFIN_DEVICES + i * 8u, d.base);
        scratch(BFIN_DEVICES + i * 8u + 4u, d.size);
    }
    write32(kDcplbAddr0, 0u);
    write32(kDcplbData0, kKernel | BFIN_CPLB_CACHE | BFIN_CPLB_WRITE_THROUGH);
    write32(kIcplbAddr0, 0u);
    write32(kIcplbData0, BFIN_CPLB_VALID | BFIN_CPLB_LOCK | BFIN_CPLB_CODE_CACHE | BFIN_CPLB_4M);
    write32(kDcplbAddr0 + 4u, 0xFF800000u);
    write32(kDcplbData0 + 4u, kKernel);
    write32(kIcplbAddr0 + 4u, 0xFFA00000u);
    write32(kIcplbData0 + 4u, kFastCode);
    scratch(BFIN_NEXT_DATA, g_data_fixed);
    scratch(BFIN_DATA_FIXED, g_data_fixed);
    scratch(BFIN_CODE_FIXED, BFIN_CPLB_FIXED);
    drop_descriptors();
    write32(kImemControl, read32(kImemControl) | 1u << 1 | 1u << 2);        // ENICPLB, IMC
    write32(kDmemControl, (read32(kDmemControl) & ~(3u << 12)) | BFIN_DMEM_CACHE);
}

// IFLUSH needs a descriptor, too: a dynamic slot opens the 4 MB around the code for as long as it takes. The loop has the form that
// anomaly 05000491 asks for.
void icache_sync(hal::PhysAddr pa, size_t len) {
    if (!len) return;
    const uint32_t end = static_cast<uint32_t>(pa) + len;
    constexpr uint32_t kSlot = BFIN_CPLB_FIXED * 4u;
    drop_descriptors();
    for (uint32_t a = static_cast<uint32_t>(pa) & ~31u, next; a < end; a = next) {
        const uint32_t base = a & ~(kUserBase - 1u);
        next = end - base > kUserBase ? base + kUserBase : end;
        if (base) {
            bfin::write32(bfin::kIcplbData0 + kSlot, 0u);
            bfin::write32(bfin::kIcplbAddr0 + kSlot, base);
            bfin::write32(bfin::kIcplbData0 + kSlot, BFIN_CPLB_VALID | BFIN_CPLB_CODE_CACHE | BFIN_CPLB_4M);
            bfin::csync();
        }
        asm volatile("SSYNC; LSETUP (1f, 2f) LC0 = %1; 1: IFLUSH [%0++]; NOP; NOP; 2: NOP; SSYNC;"
                     : "+a"(a) : "a"((next - a + 31u) / 32u) : "memory", "LC0", "LT0", "LB0");
        if (base) {
            bfin::write32(bfin::kIcplbData0 + kSlot, 0u);
            bfin::csync();
        }
    }
    rights_changed(); // the code on the other core, too
}

void dcache_drop(uint32_t start, uint32_t bytes = kPageSize) {
    for (uint32_t a = start & ~31u; a < start + bytes; a += 32u) asm volatile("FLUSHINV [%0]; NOP;" :: "a"(a) : "memory");
    bfin::ssync();
}

// DMA channels of the devices: two-dimensional, a row for each part of the ring

constexpr uint32_t kDmaStart = 0x04u, kDmaConfig = 0x08u, kDmaXCount = 0x10u, kDmaXModify = 0x14u, kDmaYCount = 0x18u, kDmaYModify = 0x1Cu;
constexpr uint32_t kDmaStatus = 0x28u, kDmaWord = 0x30u, kDmaRow = 0x38u;
constexpr uint16_t kDmaEnable = 1u << 0, kDmaFromDevice = 1u << 1, kDmaRows = 1u << 4, kDmaInterrupt = 1u << 7, kDmaRowInterrupt = 3u << 6, kDmaAgain = 1u << 12;
constexpr uint16_t kDmaDone = 1u << 0, kDmaError = 1u << 1;

struct DmaChannel {
    hal::DmaRing ring;
    uint32_t next; // the part in work
    hal::DmaProgress progress;
};
extern DmaChannel g_dma[];

void dma_stop(hal::IrqId irq) {
    const uint32_t regs = dma_regs(dma_channel(irq));
    bfin::write16(regs + kDmaConfig, 0u);
    bfin::write16(regs + kDmaStatus, kDmaDone | kDmaError);
    (void)bfin::read16(regs + kDmaStatus); // anomaly 05000302: the write may still wait
}

bool dma_open(hal::IrqId irq, const hal::DmaRing& ring) {
    const uint32_t channel = dma_channel(irq), count = ring.part / ring.unit;
    if (channel >= kChip.dma_count || count < 2u || count > 65535u || ring.parts > 65535u) return false;
    g_dma[channel] = {ring, 0u, {}};
    dma_stop(irq);
    const uint32_t regs = dma_regs(channel);
    bfin::write32(regs + kDmaStart, static_cast<uint32_t>(ring.base));
    bfin::write16(regs + kDmaXCount, static_cast<uint16_t>(count));
    bfin::write16(regs + kDmaXModify, static_cast<uint16_t>(ring.unit));
    bfin::write16(regs + kDmaYCount, static_cast<uint16_t>(ring.parts));
    bfin::write16(regs + kDmaYModify, static_cast<uint16_t>(ring.unit));
    bfin::write16(regs + kDmaConfig, static_cast<uint16_t>(kDmaEnable | (ring.from_device ? kDmaFromDevice : 0u) | __builtin_ctz(ring.unit) << 2 |
                                                           kDmaRows | kDmaRowInterrupt | kDmaAgain));
    return true;
}

hal::DmaProgress dma_progress(hal::IrqId irq) {
    DmaChannel& d = g_dma[dma_channel(irq)];
    const uint32_t regs = dma_regs(dma_channel(irq)), status = bfin::read16(regs + kDmaStatus);
    bfin::write16(regs + kDmaStatus, kDmaDone | kDmaError); // what ends from here on has an interrupt of its own
    (void)bfin::read16(regs + kDmaStatus);
    // At the end of the ring they stay at 0 and 1 until the next word comes.
    const uint32_t words = bfin::read16(regs + kDmaWord), left = bfin::read16(regs + kDmaRow), now = words && left ? d.ring.parts - left : 0u;
    for (; d.next != now; d.next = d.next + 1u < d.ring.parts ? d.next + 1u : 0u, ++d.progress.done)
        if (d.ring.from_device) dcache_drop(static_cast<uint32_t>(d.ring.base) + d.next * d.ring.part, d.ring.part);
    if (status & kDmaError) ++d.progress.errors;
    return d.progress;
}

// Address spaces

void register_callbacks(const hal::KernelCallbacks* cb) {
    g_callbacks = cb;
    g_aspaces.init(cb, phys_ptr, 0u);
}

uint32_t rights_of(const AspaceRec& rec, uint32_t va) {
    const uint32_t* const table = va < kMaxRam ? rec.rights[va >> kRightsShift] : nullptr;
    const uint32_t page = va / kPageSize;
    return table ? table[page / 8u % (kPageSize / 4u)] >> (page % 8u * 4u) & 15u : 0u;
}

// A miss for code in or near a hardware loop breaks it, whatever the silicon (anomaly 05000263, listed until revision 0.3 only): a loop that
// ends in the last 8 bytes of a page fetches ahead into the next one. So the code of programs has megabytes of its own, each with one
// descriptor, and a program that goes on has it already.
constexpr uint32_t kCodeBlock = 1u << 20;
uint32_t g_code_blocks[kMaxRam / kCodeBlock / 32u]; // a bit for each

bool in_code_block(uint32_t va) { return va < kMaxRam && (g_code_blocks[va / kCodeBlock / 32u] >> (va / kCodeBlock % 32u) & 1u); }

void code_block_use(hal::PhysAddr block, bool used) {
    const uint32_t bit = 1u << (block / kCodeBlock % 32u);
    uint32_t& word = g_code_blocks[block / kCodeBlock / 32u];
    word = used ? word | bit : word & ~bit;
    rights_changed();
}

struct CodeDescriptor {
    uint32_t page, word;
};

CodeDescriptor code_descriptor(const Cpu& c) {
    const AspaceRec* const rec = g_aspaces.get(c.aspace);
    const uint32_t word = rec ? bfin_cplb_words[16u + rights_of(*rec, c.task->pc)] : 0u;
    return { c.task->pc & ~((word & BFIN_CPLB_1M ? kCodeBlock : kPageSize) - 1u), word };
}

// Of the program that goes on here
void renew_descriptors() {
    drop_descriptors();
    g_cpu[0].stale = false;
    if (g_cpu[0].task->pc < kUserBase) return;
    const CodeDescriptor d = code_descriptor(g_cpu[0]);
    bfin::write32(bfin::kIcplbAddr0 + BFIN_CPLB_FIXED * 4u, d.page);
    bfin::write32(bfin::kIcplbData0 + BFIN_CPLB_FIXED * 4u, d.word);
    scratch(BFIN_NEXT_CODE, BFIN_CPLB_FIXED + 1u);
}

bool set_rights(AspaceRec& rec, uint32_t va, uint32_t rights) {
    uint32_t*& table = rec.rights[va >> kRightsShift];
    if (!table) {
        const hal::PhysAddr pa = rights ? g_callbacks->alloc_pt_page() : 0u;
        if (pa == 0) return !rights;
        table = reinterpret_cast<uint32_t*>(phys_ptr(pa));
        memset(table, 0, kPageSize); // what it held before would be rights
    }
    const uint32_t page = va / kPageSize, shift = page % 8u * 4u;
    uint32_t& word = table[page / 8u % (kPageSize / 4u)];
    const uint32_t before = word >> shift & 15u;
    if ((rights & BFIN_RIGHT_UNCACHED) && !(before & BFIN_RIGHT_UNCACHED)) dcache_drop(va);
    word = (word & ~(15u << shift)) | rights << shift;
#if BFIN_CPUS > 1
    if (rec.cpu && !before != !rights) {
        page_moves(page, rights != 0);
        dcache_drop(va);
        drop_descriptors();
    }
#endif
    return true;
}

void aspace_destroy(hal::AspaceId id) {
    for (uint32_t i = 0; i < BFIN_CPUS; ++i) {
        if (g_cpu[i].aspace == id) {
            g_cpu[i].aspace = hal::kInvalidAspace;
            g_cpu[i].stale = true;
            if (i == 0) scratch(BFIN_RIGHTS, reinterpret_cast<uintptr_t>(kNoRights.rights));
        }
    }
    if (AspaceRec* const rec = g_aspaces.get(id)) {
#if BFIN_CPUS > 1
        aspace_moves(*rec, 0u);
#endif
        for (uint32_t* const table : rec->rights) if (table) g_callbacks->free_pt_page(reinterpret_cast<uintptr_t>(table));
        *rec = {}; // the chip registers, too: the next program gets the record
    }
    g_aspaces.release(id);
}

hal::AspaceId aspace_create() {
    const hal::AspaceId id = g_aspaces.alloc();
    AspaceRec* const rec = g_aspaces.get(id);
    if (!rec || set_rights(*rec, KRNL_BFIN_USER_PAGE, BFIN_RIGHT_READ | BFIN_RIGHT_EXEC)) return id;
    g_aspaces.release(id);
    return hal::kInvalidAspace;
}

// The device behind a page from KRNL_BFIN_DEVICES on
uint32_t device_at(uint32_t va) { return (va - KRNL_BFIN_DEVICES) / kPageSize; }
uint32_t device_page(uint32_t device) { return KRNL_BFIN_DEVICES + device * kPageSize + g_board.devices[device].base % kPageSize; }

bool aspace_map_page(hal::AspaceId id, hal::VirtAddr va, hal::PhysAddr pa, uint32_t flags) {
    AspaceRec* const rec = g_aspaces.get(id);
    if (!rec || (flags != 0u && va != pa)) return false;
    if (const uint32_t device = device_at(va); device < g_board.device_count) {
        rec->devices = flags ? rec->devices | 1u << device : rec->devices & ~(1u << device);
        return true;
    }
    if (va < kUserBase || va >= g_board.ram_bytes) return flags == 0u;
    uint32_t rights = flags & (hal::kMapRead | hal::kMapWrite | hal::kMapExec); // the same bits
    if ((flags != 0u && rights == 0u) || (flags & (hal::kMapDevice | hal::kMapWriteCombine))) rights |= BFIN_RIGHT_UNCACHED;
    if (in_code_block(va)) {
        if (rights & BFIN_RIGHT_WRITE) return false;
        if (rights & BFIN_RIGHT_EXEC) rights |= BFIN_RIGHT_BLOCK;
    }
    rights_changed();
    return set_rights(*rec, va, rights);
}

bool aspace_query_page(hal::AspaceId id, hal::VirtAddr va, hal::PhysAddr* pa, uint32_t* flags) {
    const AspaceRec* const rec = g_aspaces.get(id);
    if (!rec) return false;
    uint32_t rights = rights_of(*rec, va);
    if (const uint32_t device = device_at(va); device < g_board.device_count && (rec->devices >> device & 1u))
        rights = BFIN_RIGHT_READ | BFIN_RIGHT_WRITE | BFIN_RIGHT_UNCACHED;
    if (!rights) return false;
    if (pa) *pa = va;
    if (flags) {
        static_assert(BFIN_RIGHT_READ == hal::kMapRead && BFIN_RIGHT_WRITE == hal::kMapWrite && BFIN_RIGHT_EXEC == hal::kMapExec);
        *flags = rights & ~BFIN_RIGHT_UNCACHED;
        if ((rights & (BFIN_RIGHT_UNCACHED | BFIN_RIGHT_EXEC)) == BFIN_RIGHT_UNCACHED) *flags |= *flags ? hal::kMapDevice : hal::kMapProtNone;
    }
    return true;
}

void aspace_switch(hal::AspaceId id) {
    Cpu& c = g_cpu[g_this];
    if (id == c.aspace) return;
    [[maybe_unused]] const hal::AspaceId left = c.aspace;
    AspaceRec* const rec = g_aspaces.get(id);
    c.aspace = id;
    c.stale = true;
    if (g_this == 0) scratch(BFIN_RIGHTS, reinterpret_cast<uintptr_t>((rec ? *rec : kNoRights).rights));
#if BFIN_CPUS > 1
    // The kernel may only look into what a program of the other core has: that core keeps it
    const hal::AspaceId other = g_cpu[1u - g_this].aspace;
    if (rec && id != other) aspace_moves(*rec, g_this);
    if (AspaceRec* const kept = left == other ? g_aspaces.get(left) : nullptr) aspace_moves(*kept, 1u - g_this);
#endif
}

// A driver's access to a register from core B, or one that trap.S has refused
bool chip_register(Frame& f) {
    const uint32_t op = f.reg(1), bytes = op & 0xFFu, device = device_at(f.preg(0));
    const AspaceRec* const rec = g_aspaces.get(g_cpu[g_this].aspace);
    if (!rec || device >= g_board.device_count || !(rec->devices >> device & 1u)) return false;
    const uint32_t size = g_board.devices[device].size;
    const uint32_t offset = f.preg(0) - device_page(device), addr = g_board.devices[device].base + offset;
    if ((bytes != 2u && bytes != 4u) || (op & ~0x100u) != bytes || addr % bytes || bytes > size || offset > size - bytes) return false;
    const bool write = (op & 0x100u) != 0u;
    asm volatile("NOP; NOP; NOP; CSYNC;"); // no access before it is certain, nor a read in front of a write
    if (bytes == 2u) write ? bfin::write16(addr, static_cast<uint16_t>(f.reg(0))) : void(f.reg(0) = bfin::read16(addr));
    else write ? bfin::write32(addr, f.reg(0)) : void(f.reg(0) = bfin::read32(addr));
    bfin::ssync();
    if (bfin::read32(bfin::kIlat) & (1u << 5)) {
        bfin::write32(bfin::kIlat, 1u << 5);
        return false;
    }
    return true;
}

void phys_write(hal::PhysAddr dst, const void* src, size_t len) { hal::phys_write_bytes(dst, src, len, phys_ptr); }
void phys_zero(hal::PhysAddr dst, size_t len) { hal::phys_zero_bytes(dst, len, phys_ptr); }

bool user_range(hal::VirtAddr va, size_t n, uint32_t need) {
    if (!hal::user_range_valid(va, n, kUserBase, g_board.ram_bytes - kUserBase)) return false;
    const AspaceRec* const rec = g_aspaces.get(g_cpu[g_this].aspace);
    for (hal::VirtAddr page = va & ~(kPageSize - 1u); page < va + n; page += kPageSize)
        if (!rec || (rights_of(*rec, page) & need) != need) return false;
    return true;
}

bool copy_from_user(void* dst, hal::VirtAddr src, size_t n) {
    if (!user_range(src, n, BFIN_RIGHT_READ)) return false;
    memcpy(dst, reinterpret_cast<const void*>(src), n);
    return true;
}

bool copy_to_user(hal::VirtAddr dst, const void* src, size_t n) {
    if (!user_range(dst, n, BFIN_RIGHT_WRITE)) return false;
    memcpy(reinterpret_cast<void*>(dst), src, n);
    return true;
}

// Tasks

Frame* frame_of(hal::TaskContext* ctx) { return reinterpret_cast<Frame*>(ctx->storage); }
const Frame* frame_of(const hal::TaskContext* ctx) { return reinterpret_cast<const Frame*>(ctx->storage); }

void task_init_context(hal::TaskContext* ctx, hal::VirtAddr entry, hal::VirtAddr sp, hal::Word arg) {
    static_assert(sizeof(Frame) <= sizeof(ctx->storage));
    Frame& f = *frame_of(ctx);
    f = {};
    f.syscfg = BFIN_SYSCFG;
    f.pc = static_cast<uint32_t>(entry);
    f.usp = f.fp = (static_cast<uint32_t>(sp) & ~7u) - 12u; // a caller leaves room for the first three arguments
    f.reg(0) = static_cast<uint32_t>(arg);
    ctx->fpu_valid = 0;
    ctx->step = false;
    ctx->tls = 0;
}

hal::Word ctx_get_retval(const hal::TaskContext* ctx) { return frame_of(ctx)->r[7]; }
void ctx_set_retval(hal::TaskContext* ctx, hal::Word v) { frame_of(ctx)->r[7] = v; }
void ctx_set_tls(hal::TaskContext* ctx, hal::Word tp) {
    ctx->tls = tp;
    frame_of(ctx)->b[0] = static_cast<uint32_t>(tp); // B3
}
hal::Word ctx_get_tls(const hal::TaskContext* ctx) { return ctx->tls; }

#define BFIN_R(n) {"r" #n, offsetof(Frame, r) + (7u - n) * 4u, 4, hal::RegRole::kGp}
#define BFIN_P(n) {"p" #n, offsetof(Frame, p) + (5u - n) * 4u, 4, hal::RegRole::kGp}
constexpr hal::RegDesc kRegs[] = {
    {"pc", offsetof(Frame, pc), 4, hal::RegRole::kPc},
    {"rets", offsetof(Frame, rets), 4, hal::RegRole::kRa},
    {"sp", offsetof(Frame, usp), 4, hal::RegRole::kSp},
    {"fp", offsetof(Frame, fp), 4, hal::RegRole::kFp},
    BFIN_R(0), BFIN_R(1), BFIN_R(2), BFIN_R(3), BFIN_R(4), BFIN_R(5), BFIN_R(6), BFIN_R(7),
    BFIN_P(0), BFIN_P(1), BFIN_P(2), BFIN_P(3), BFIN_P(4), BFIN_P(5),
    {"astat", offsetof(Frame, astat), 4, hal::RegRole::kStatus, 0},
};
#undef BFIN_R
#undef BFIN_P

bool ctx_reg(const hal::TaskContext* ctx, uint32_t index, hal::CtxReg& out) {
    return hal::ctx_reg_from_table(kRegs, sizeof(kRegs) / sizeof(kRegs[0]), ctx, index, out);
}
bool ctx_set_reg(hal::TaskContext* ctx, uint32_t index, hal::Word value) {
    return hal::ctx_set_reg_from_table(kRegs, sizeof(kRegs) / sizeof(kRegs[0]), ctx, index, value);
}
void ctx_set_step(hal::TaskContext* ctx, bool on) {
    ctx->step = on;
    uint32_t& s = frame_of(ctx)->syscfg;
    s = on ? s | 1u : s & ~1u;
}

void sanitize_user_loops(Frame* f) {
    const auto in_user = [](uint32_t a) { return a >= kUserBase && a < g_board.ram_bytes; };
    if (f->lc0 != 0u && (!in_user(f->lb0) || !in_user(f->lt0))) f->lc0 = 0u;
    if (f->lc1 != 0u && (!in_user(f->lb1) || !in_user(f->lt1))) f->lc1 = 0u;
}

void task_grant_io(hal::TaskContext*) {}
void task_set_current(hal::TaskContext* ctx, hal::AspaceId aspace) {
    aspace_switch(aspace);
    g_cpu[g_this].task = ctx ? frame_of(ctx) : nullptr;
}
[[noreturn]] void task_run_current() {
#if BFIN_CPUS > 1
    if (g_this) run_second();
#endif
    sanitize_user_loops(g_cpu[0].task);
    auto* top = reinterpret_cast<Frame*>(bfin_stack_top) - 1;
    *top = *g_cpu[0].task;
    if (g_cpu[0].stale) renew_descriptors();
    clock_leave();
    bfin_enter_user(top);
}

uint32_t pci_read32(uint8_t, uint8_t, uint8_t, uint16_t) { return 0xFFFFFFFFu; }
void pci_write32(uint8_t, uint8_t, uint8_t, uint16_t, uint32_t) {}

uint32_t cpu_id() { return g_this; }
void ipi_send(uint32_t cpu) { g_cpu[cpu].ipi = true; }

[[noreturn]] void halt() {
    while (g_this) hal_relax();
    asm volatile("CLI R0;" ::: "R0");
    for (;;) asm volatile("NOP; NOP; NOP; IDLE;");
}
void cpu_idle() { halt(); }

// The watchdog resets core and devices a few ms later; the boot ROM loads the program of the boot flash again
void reboot() {
    constexpr uint32_t kWdogCtl = 0xFFC00200u, kWdogCnt = 0xFFC00204u;
    bfin::write32(kWdogCnt, 1u << 20);
    bfin::write16(kWdogCtl, 0u);
    halt();
}

void put_hex(const char* name, uint32_t v) {
    while (*name) console_putc(*name++);
    for (int s = 28; s >= 0; s -= 4) console_putc("0123456789abcdef"[(v >> s) & 0xFu]);
}

} // namespace

// regs as trap.S leaves them: P5 to P0, R7 to R0, RETS, ASTAT and the interrupted P5, P4, R7 to R5
extern "C" [[noreturn]] void hal_kernel_fault(uint32_t seqstat, uint32_t pc, const uint32_t* regs) {
    put_hex("\n[hal] kernel fault seqstat=0x", seqstat);
    put_hex(" pc=0x", pc);
    put_hex(" rets=0x", regs[14]);
    put_hex(" data=0x", bfin::read32(bfin::kDcplbFaultAddr));
    put_hex(" code=0x", bfin::read32(bfin::kIcplbFaultAddr));
    console_putc('\n');
    put_hex("[hal] r0-r7 ", regs[13]);
    for (uint32_t i = 1; i < 8; ++i) put_hex(" ", regs[i < 5u ? 13u - i : 25u - i]);
    put_hex("\n[hal] p0-p5 ", regs[5]);
    for (uint32_t i = 1; i < 6; ++i) put_hex(" ", regs[i < 4u ? 5u - i : 21u - i]);
    console_putc('\n');
    halt();
}

namespace {

// Why the program of this CPU has stopped: with BFIN_ASKED only for the kernel to look around
void program_event(uint32_t why, uint32_t seqstat, uint32_t pc, uint32_t data) {
    Cpu& c = g_cpu[g_this];
    Frame* const caller = c.task;
    const uint32_t cause = why == BFIN_HWERROR ? kExcauseMask : seqstat & kExcauseMask; // EXCAUSE is that of the last exception
    if (why == BFIN_ASKED) {
        if (pc - KRNL_BFIN_USER_PAGE < KRNL_BFIN_CODE_END - KRNL_BFIN_USER_PAGE && (pc & 15u) < 8u)
            caller->pc = pc & ~15u; // an atomic operation that has not stored yet starts again
    } else if (cause == kExcSyscall) {
        const intptr_t res = g_callbacks->on_syscall(caller->preg(0), caller->reg(0), caller->reg(1), caller->reg(2));
        if (c.task == caller) caller->reg(0) = static_cast<uint32_t>(res);
    } else if (cause == kExcRegister && chip_register(*caller)) {
    } else if (cause != kExcStep || !g_callbacks->on_debug_trap(hal::DebugTrap::kStep)) {
        const bool code = cause >= kExcCodeRights && cause <= kExcCodeTwice;
        g_callbacks->on_user_fault(seqstat, pc, cause < 16u || cause == kExcauseMask ? 0u : code ? pc : data); // below 16: EXCPT, no address
    }
}

} // namespace

// Of the program on this core: why 0 is an interrupt
extern "C" void hal_trap(Frame* frame, uint32_t why, uint32_t seqstat, uint32_t pc, uint32_t data) {
    Cpu& c = g_cpu[0];
    clock_check();
    if (c.task) *c.task = *frame;
    if (c.task) program_event(why ? why : BFIN_ASKED, seqstat, why ? pc : frame->pc, data);
    while (dispatch(), second_due()) hal_relax();
    if (!c.task) halt();
    sanitize_user_loops(c.task);
    *frame = *c.task;
    if (c.stale) renew_descriptors();
    clock_leave();
}

// GCC calls these for all atomic operations but plain loads and stores. In the kernel nothing can come between.
#define BFIN_ATOMIC(size, type)                                                                                   \
    extern "C" type __atomic_exchange_##size(volatile void* p, type v, int) {                                    \
        auto* q = static_cast<volatile type*>(p);                                                                 \
        const type old = *q;                                                                                      \
        *q = v;                                                                                                   \
        return old;                                                                                               \
    }                                                                                                             \
    extern "C" bool __atomic_compare_exchange_##size(volatile void* p, void* expected, type v, bool, int, int) {  \
        auto* q = static_cast<volatile type*>(p);                                                                 \
        auto* e = static_cast<type*>(expected);                                                                   \
        const type old = *q;                                                                                      \
        if (old == *e) return *q = v, true;                                                                       \
        *e = old;                                                                                                 \
        return false;                                                                                             \
    }                                                                                                             \
    BFIN_FETCH(size, type, add, +)                                                                                \
    BFIN_FETCH(size, type, sub, -)                                                                                \
    BFIN_FETCH(size, type, and, &)                                                                                \
    BFIN_FETCH(size, type, or, |)
#define BFIN_FETCH(size, type, name, op)                                                                          \
    extern "C" type __atomic_fetch_##name##_##size(volatile void* p, type v, int) {                              \
        auto* q = static_cast<volatile type*>(p);                                                                 \
        const type old = *q;                                                                                      \
        *q = static_cast<type>(old op v);                                                                         \
        return old;                                                                                               \
    }
BFIN_ATOMIC(4, unsigned)
BFIN_ATOMIC(1, unsigned char)
extern "C" bool __atomic_test_and_set(volatile void* p, int) {
    auto* q = static_cast<volatile bool*>(p);
    const bool old = *q;
    *q = true;
    return old;
}
#undef BFIN_FETCH
#undef BFIN_ATOMIC

// The code memory of a core takes no stores, only DMA
void load_code(const char* start, const char* end, const char* source) {
    const uint32_t to = kChip.copy_dma, from = to + 0x40u;
    const auto words = static_cast<uint16_t>((end - start) / 4);
    bfin::write32(from + kDmaStart, reinterpret_cast<uintptr_t>(source));
    bfin::write32(to + kDmaStart, reinterpret_cast<uintptr_t>(start));
    for (uint32_t regs = to; regs <= from; regs += 0x40u) bfin::write16(regs + kDmaXCount, words), bfin::write16(regs + kDmaXModify, 4u);
    bfin::write16(from + kDmaConfig, kDmaEnable | 2u << 2);
    bfin::write16(to + kDmaConfig, kDmaEnable | kDmaFromDevice | 2u << 2 | kDmaInterrupt);
    while (!(bfin::read16(to + kDmaStatus) & kDmaDone)) {}
    bfin::write16(to + kDmaStatus, kDmaDone);
}

extern "C" [[noreturn]] void hal_main() {
    load_code(bfin_fast, bfin_fast_end, bfin_fast_load);
    bfin::write32(bfin::kEvt0 + 15u * 4u, reinterpret_cast<uintptr_t>(bfin_kernel));
    read_board(reinterpret_cast<uintptr_t>(bfin_board));
    g_uart = g_board.devices[0].base;
    g_clocks = clocks();
    protect_memory();
    uart_init();
    if (g_board.rtc) rtc_init();
    irq_init();
    asm volatile("SYSCFG = %0;" :: "d"(BFIN_SYSCFG));

    const uintptr_t kernel_end = reinterpret_cast<uintptr_t>(bfin_kernel_end);
    const uint32_t far = far_bytes();
    if (far > kUserBase || kernel_end > kUserBase - far) {
        put_hex("\n[hal] kernel + far table exceeds user base: end=0x", static_cast<uint32_t>(kernel_end));
        put_hex(" far=0x", far);
        put_hex(" limit=0x", kUserBase);
        console_putc('\n');
        halt();
    }

    g_mem.add(0u, g_board.ram_bytes);
    g_mem.reserve(0u, kernel_end + far);
    phys_zero(kernel_end, far);
    g_mem.reserve(KRNL_BFIN_USER_PAGE, kPageSize);
    phys_zero(KRNL_BFIN_USER_PAGE, kPageSize);
    phys_write(KRNL_BFIN_USER_PAGE, bfin_user_code, KRNL_BFIN_CODE_END - KRNL_BFIN_USER_PAGE);
    icache_sync(KRNL_BFIN_USER_PAGE, KRNL_BFIN_CODE_END - KRNL_BFIN_USER_PAGE);

    static const hal::HalOps ops{ // not on the stack, which starts anew with each trap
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
        .ctx_reg = ctx_reg,
        .ctx_set_reg = ctx_set_reg,
        .ctx_set_step = ctx_set_step,
        .task_grant_io = task_grant_io,
        .task_set_current = task_set_current,
        .task_run_current = task_run_current,
        .pci_read32 = pci_read32,
        .pci_write32 = pci_write32,
        .cpu_id = cpu_id,
        .cpu_start = cpu_start,
        .ipi_send = ipi_send,
        .cpu_idle = cpu_idle,
        .halt = halt,
        .shutdown = halt,
        .reboot = reboot,
        .aspace_query_page = aspace_query_page,
        .prot_none_supported = true,
        .flat_memory = true,
        .code_block = kCodeBlock,
        .code_block_use = code_block_use,
        .one_cpu_programs = BFIN_CPUS > 1,
        .dma_open = dma_open,
        .dma_progress = dma_progress,
        .dma_stop = dma_stop,
        .rtc_unix_secs = g_board.rtc ? rtc_unix_secs : nullptr,
        .rtc_set_unix_secs = g_board.rtc ? rtc_set_unix_secs : nullptr,
        .wait_for_interrupt = wait_for_interrupt,
        .platform_call = platform_call,
    };

    static hal::PlatformDevice platform[kMaxDevices];
    static hal::BootInfo boot{};
    boot.abi_version = hal::kAbiVersion;
    boot.word_bits = 32u;
    boot.page_size = kPageSize;
    boot.timer_freq_hz = g_clocks.core;
    boot.user_vbase = kUserBase;
    boot.user_vsize = g_board.ram_bytes - kUserBase;
    boot.mem_regions = g_mem.begin();
    boot.mem_region_count = g_mem.count();
    boot.high_mem = kUserBase; // the kernel's data stays below
    uint32_t modules = 0;
#define BFIN_MODULE(sym, name, file) g_modules[modules++].size = static_cast<size_t>(g_mod_##sym##_end - g_mod_##sym##_start);
    BFIN_MODULES(BFIN_MODULE)
#undef BFIN_MODULE
    boot.modules = g_modules;
    boot.module_count = modules;
    boot.cpu_count = BFIN_CPUS;
    boot.console_irq = g_board.devices[0].irq;
    boot.console_phys = device_page(0);
    boot.console_kind = abi::kConsoleBfinUart;
    for (uint32_t i = 1; i < g_board.device_count; ++i)
        platform[i - 1u] = {.phys = device_page(i), .size = g_board.devices[i].size, .irq = g_board.devices[i].irq, .kind = g_board.devices[i].kind, .clock_khz = g_clocks.system / 1000u, .fdt_node = g_board.devices[i].node};
    boot.platform_devices = platform;
    boot.platform_device_count = g_board.device_count - 1u;
    boot.platform_blob = reinterpret_cast<uintptr_t>(bfin_board);
    boot.cmdline = g_board.cmdline;
    boot.arch_name = "bfin";
    boot.platform_name = g_board.name;
    kern_main(ops, boot);
}
