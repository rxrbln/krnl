// The two cores of the BF561 as two CPUs. Their caches do not see each other's writes and programs cannot use TESTSET, so the kernel runs on
// core A alone: for CPU 1 on a stack of its own, in turns with that for CPU 0. Core B runs the programs of CPU 1 and hands over their
// registers with each exception (core_b.S).
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core_b.h"

extern "C" {
CoreB bfin_core_b;
extern uint8_t bfin_far[]; // behind the kernel, for each page: how many programs of core B have it. Core A keeps it out of its cache (miss.h)
void bfin_switch(uint32_t* from, uint32_t to);
void bfin_begin();
extern char bfin_second_stack_top[];
}

namespace {

// An interrupt of the other core is a bit of SICB_SYSCR
constexpr uint32_t kSicaSyscr = 0xFFC00104u, kSicbSyscr = 0xFFC01104u;
constexpr uint32_t kHoldCoreB = 1u << 5, kRingCoreB = 1u << 7, kRungByCoreB = 1u << 10;

Waits g_waits = Waits::kNothing; // what the kernel of CPU 1 waits for
bool g_stopped, g_asked;         // the program on core B has stopped, is asked to
uint32_t g_sp[2];

void ring_core_b() {
    bfin::ssync();
    bfin::write16(kSicbSyscr, kRingCoreB);
}

bool program_stopped() {
    if (bfin::read32(kChip.sic_isr + kChip.core_irq / 32u * 4u) & 1u << kChip.core_irq % 32u) {
        bfin::write16(kSicbSyscr, kRungByCoreB);
        bfin::ssync();
        g_stopped = true;
    }
    return g_stopped;
}

bool second_due() {
    const bool event = g_cpu[1].ipi || g_cpu[1].deadline <= timer_now();
    return g_waits == Waits::kTurn || (g_waits == Waits::kInterrupt && event) ||
           (g_waits == Waits::kProgram && (program_stopped() || (event && !g_asked)));
}

void take_turns(Waits waits) {
    const uint32_t me = g_this;
    if (me) g_waits = waits;
    g_this = 1u - me;
    bfin_switch(&g_sp[me], g_sp[1u - me]);
}

// Runs the program of CPU 1 until it stops
void run_on_core_b() {
    static uint32_t runs;
    Cpu& c = g_cpu[1];
    CoreB& b = bfin_core_b;
    sanitize_user_loops(c.task);
    b.frame = *c.task;
    b.rights = reinterpret_cast<uintptr_t>(g_aspaces.get(c.aspace)->rights), b.ram_end = g_board.ram_bytes;
    const CodeDescriptor d = code_descriptor(c);
    b.code_page = d.page, b.code = d.word;
    b.cycles = timer_now();
    bfin::ssync(); // a late request to stop may still wake it: the command comes last
    b.command = runs += c.stale ? (runs & 1u) + 1u : 2u - (runs & 1u);
    c.stale = g_stopped = g_asked = false;
    ring_core_b();
    while (take_turns(Waits::kProgram), !program_stopped()) {
        if (g_asked) continue;
        g_asked = true;
        b.halt = b.command;
        ring_core_b();
    }
    dcache_drop(reinterpret_cast<uintptr_t>(&b.why), sizeof(b) - offsetof(CoreB, why));
    *c.task = b.frame;
}

[[noreturn]] void second_main() {
    for (;;) {
        run_on_core_b();
        program_event(bfin_core_b.why, bfin_core_b.frame.seqstat, bfin_core_b.frame.pc, bfin_core_b.address);
        events();
        if (!g_cpu[1].task) halt();
    }
}

// On an empty stack
[[noreturn]] void run_second() {
    asm volatile("SP = %0; SP += -12; CALL (%1);" :: "a"(bfin_second_stack_top), "a"(second_main));
    __builtin_unreachable();
}

const char* cpu_start(hal::CpuId, void (*entry)(hal::CpuId)) {
    load_code(bfin_core_b_code, bfin_core_b_end, bfin_core_b_load);
    auto* const sp = reinterpret_cast<uint32_t*>(bfin_second_stack_top) - 16;
    sp[1] = reinterpret_cast<uintptr_t>(entry), sp[4] = 1u, sp[8] = reinterpret_cast<uintptr_t>(bfin_begin); // P5, R7, RETS of bfin_switch
    g_sp[1] = reinterpret_cast<uintptr_t>(sp);
    g_waits = Waits::kTurn;
    irq_enable(kChip.core_irq);
    bfin::write16(kSicaSyscr, static_cast<uint16_t>(bfin::read16(kSicaSyscr) & ~kHoldCoreB));
    return nullptr;
}

// Off and on, each with an SSYNC: after a CSYNC the lines are still there
void dcache_empty() {
    const uint32_t control = bfin::read32(bfin::kDmemControl);
    asm volatile("SSYNC; [%0] = %1; SSYNC; [%0] = %2; SSYNC;" :: "a"(bfin::kDmemControl), "d"(control & ~0xCu), "d"(control) : "memory");
}

uint32_t far_bytes() { return g_board.ram_bytes / kPageSize; }
void page_moves(uint32_t page, bool far) {
    if (page != KRNL_BFIN_USER_PAGE / kPageSize) bfin_far[page] = static_cast<uint8_t>(bfin_far[page] + (far ? 1 : -1)); // nobody writes that one
}

// A program goes to the other core
void aspace_moves(AspaceRec& rec, uint32_t cpu) {
    if (rec.cpu == cpu) return;
    rec.cpu = cpu;
    for (uint32_t t = 0; t < sizeof(rec.rights) / sizeof(rec.rights[0]); ++t) {
        for (uint32_t w = 0; rec.rights[t] && w < kPageSize / 4u; ++w) {
            uint32_t rights = rec.rights[t][w];
            for (uint32_t page = (t * kPageSize / 4u + w) * 8u; rights; rights >>= 4u, ++page)
                if (rights & 15u) page_moves(page, cpu != 0);
        }
    }
    drop_descriptors();
    if (cpu) dcache_empty();
}

} // namespace

// Whoever waits for the other CPU lets its kernel go on
extern "C" void hal_relax() {
    if (g_this || second_due()) take_turns(Waits::kTurn);
}
