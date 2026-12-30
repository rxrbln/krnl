// Hardware loops at the end of a page of code. The core fetches ahead into the next page; without a descriptor for that one such a loop ends
// early or runs wrong instructions (anomaly 05000263, on silicon 0.5 as well).
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "libc/stdio.h"
#include "libc/sys/mman.h"
#include "libc/sys/wait.h"
#include "libc/time.h"
#include "common/ring_client.h"

// loops.S
extern "C" const char loops[], amid[], pages[];

namespace {

constexpr unsigned kLoops = 4, kPages = 20, kPage = 4096;

unsigned run(const char* code, unsigned count) {
    register unsigned p0 asm("P0") = 0;
    register unsigned p2 asm("P2") = count;
    unsigned r;
    asm volatile("[--SP] = RETS; R0 = 0; CALL (%3); RETS = [SP++]; %0 = R0;"
                 : "=d"(r), "+a"(p0), "+a"(p2) : "a"(code) : "R0", "R3", "LC0", "LT0", "LB0", "CC", "memory");
    return r;
}

abi::IoRing g_ring;

int32_t affinity(uint32_t cpus) { return usr::ring_call(g_ring, usr::make_sqe(abi::OpCode::kSetAffinity, 0, 0, 0, cpus, 1)); }

// Long loops on the first core while another program maps memory on the second one: the kernel comes in between, and the descriptor has to be there again
bool interrupted() {
    constexpr unsigned kCount = 200000u, kWant = (kCount * 5u) ^ (kCount * 4u);
    static const char kArgs[] = "bfin-loops\0map";
    abi::Sqe sp = usr::make_sqe(abi::OpCode::kSpawn, 0, reinterpret_cast<uintptr_t>("bfin-loops"), 10, static_cast<uint32_t>(abi::kSpawnArgv), 1);
    sp.aux[0] = reinterpret_cast<uintptr_t>(kArgs), sp.aux[1] = sizeof(kArgs);
    const pid_t other = usr::ring_call(g_ring, sp);
    if (other <= 0) return false;
    unsigned wrong = 0, runs = 0;
    int status = 1;
    for (; waitpid(other, &status, WNOHANG) == 0; ++runs) wrong += run(runs & 1u ? loops + kPage - 8 : amid, kCount) != kWant;
    printf("[bfin-loops] interrupted: %u of %u wrong, other program %d\n", wrong, runs, status);
    return !wrong && runs > 100u && status == 0;
}

int map_for_a_while() {
    if (affinity(2u) != 0) return 1;
    for (const time_t end = time(nullptr) + 5; time(nullptr) < end;) {
        void* const m = mmap(nullptr, 2 * kPage, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
        if (m == MAP_FAILED || munmap(m, 2 * kPage) != 0) return 1;
    }
    return 0;
}

} // namespace

int main(int argc, char**) {
    usr::ring_init(g_ring);
    if (argc > 1) return map_for_a_while();
    unsigned wrong = 0, runs = 0;
    for (unsigned round = 0; round < 100; ++round)
        for (unsigned k = 0; k < kLoops; ++k)
            for (unsigned first = 0; first < 2; ++first, ++runs) { // the loop's page has been used just before, or not
                for (unsigned i = 0; i < kPages; ++i) run(pages + i * kPage, 1);
                if (first) run(loops + k * 2 * kPage, 1);
                wrong += run(loops + k * 2 * kPage + kPage - 8 - 2 * k, 37) != run(amid + k * 64, 37);
            }
    printf("[bfin-loops] %u of %u wrong\n", wrong, runs);
    if (affinity(2u) == 0 && affinity(1u) == 0 && !interrupted()) wrong = 1;
    return wrong != 0;
}
