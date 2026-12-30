// Kernel syscall numbers and architecture register-calling wrappers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/ring.h"

namespace abi {

// Returns the completions this entry posted to the CQ, also when it waited, the task was switched or a signal handler
// ran first; a negative kErr for a ring it cannot use. After kSigReturn: the result of the interrupted call.
inline intptr_t sys_ring_enter(IoRing* ring, uintptr_t flags) {
#if defined(__riscv)
    register uintptr_t a0 asm("a0") = reinterpret_cast<uintptr_t>(ring);
    register uintptr_t a1 asm("a1") = flags;
    register uintptr_t a7 asm("a7") = static_cast<uintptr_t>(Syscall::kRingEnter);
    asm volatile("ecall"
                 : "+r"(a0)
                 : "r"(a1), "r"(a7)
                 : "memory");
    return static_cast<intptr_t>(a0);
#elif defined(__aarch64__)
    register uintptr_t x0 asm("x0") = reinterpret_cast<uintptr_t>(ring);
    register uintptr_t x1 asm("x1") = flags;
    register uintptr_t x8 asm("x8") = static_cast<uintptr_t>(Syscall::kRingEnter);
    asm volatile("svc #0"
                 : "+r"(x0)
                 : "r"(x1), "r"(x8)
                 : "memory");
    return static_cast<intptr_t>(x0);
#elif defined(__arm__)
    register uintptr_t r0 asm("r0") = reinterpret_cast<uintptr_t>(ring);
    register uintptr_t r1 asm("r1") = flags;
    register uintptr_t r7 asm("r7") = static_cast<uintptr_t>(Syscall::kRingEnter);
    asm volatile("svc #0"
                 : "+r"(r0)
                 : "r"(r1), "r"(r7)
                 : "memory");
    return static_cast<intptr_t>(r0);
#elif defined(__x86_64__)
    uintptr_t ret;
    asm volatile("syscall"
                 : "=a"(ret)
                 : "a"(static_cast<uintptr_t>(Syscall::kRingEnter)),
                   "D"(reinterpret_cast<uintptr_t>(ring)),
                   "S"(flags)
                 : "rcx", "r11", "memory");
    return static_cast<intptr_t>(ret);
#elif defined(__sparc__)
    register intptr_t g1 asm("g1") = static_cast<intptr_t>(Syscall::kRingEnter);
    register intptr_t o0 asm("o0") = reinterpret_cast<intptr_t>(ring);
    register intptr_t o1 asm("o1") = static_cast<intptr_t>(flags);
    asm volatile("ta 0x6d"
                 : "+r"(o0)
                 : "r"(g1), "r"(o1)
                 : "memory", "cc");
    return o0;
#elif defined(__powerpc__)
    register uintptr_t r0 asm("r0") = static_cast<uintptr_t>(Syscall::kRingEnter);
    register uintptr_t r3 asm("r3") = reinterpret_cast<uintptr_t>(ring);
    register uintptr_t r4 asm("r4") = flags;
    asm volatile("sc"
                 : "+r"(r3)
                 : "r"(r0), "r"(r4)
                 : "memory", "cr0");
    return static_cast<intptr_t>(r3);
#elif defined(__mips__)
    register uintptr_t v0 asm("$2") = static_cast<uintptr_t>(Syscall::kRingEnter);
    register uintptr_t a0 asm("$4") = reinterpret_cast<uintptr_t>(ring);
    register uintptr_t a1 asm("$5") = flags;
    asm volatile("syscall"
                 : "+r"(v0)
                 : "r"(a0), "r"(a1)
                 : "memory");
    return static_cast<intptr_t>(v0);
#elif defined(__ia64__)
    register uintptr_t r15 asm("r15") = static_cast<uintptr_t>(Syscall::kRingEnter);
    register uintptr_t r16 asm("r16") = reinterpret_cast<uintptr_t>(ring);
    register uintptr_t r17 asm("r17") = flags;
    register intptr_t r8 asm("r8");
    asm volatile("break 0x80000"
                 : "=r"(r8)
                 : "r"(r15), "r"(r16), "r"(r17)
                 : "memory");
    return r8;
#elif defined(__alpha__)
    register uintptr_t v0 asm("$0") = static_cast<uintptr_t>(Syscall::kRingEnter);
    register uintptr_t a0 asm("$16") = reinterpret_cast<uintptr_t>(ring);
    register uintptr_t a1 asm("$17") = flags;
    asm volatile("call_pal 0x83"
                 : "+r"(v0)
                 : "r"(a0), "r"(a1)
                 : "$1", "$2", "$3", "$4", "$5", "$6", "$7", "$8",
                   "$19", "$20", "$21", "$22", "$23", "$24", "$25", "$27", "$28", "memory");
    return static_cast<intptr_t>(v0);
#elif defined(__hppa__)
    register uintptr_t r20 asm("r20") = static_cast<uintptr_t>(Syscall::kRingEnter);
    register uintptr_t r26 asm("r26") = reinterpret_cast<uintptr_t>(ring);
    register uintptr_t r25 asm("r25") = flags;
    register intptr_t r28 asm("r28");
    asm volatile("break 0, 8"
                 : "=r"(r28)
                 : "r"(r20), "r"(r26), "r"(r25)
                 : "memory");
    return r28;
#elif defined(__m68k__)
    register uintptr_t d0 asm("d0") = static_cast<uintptr_t>(Syscall::kRingEnter);
    register uintptr_t d1 asm("d1") = reinterpret_cast<uintptr_t>(ring);
    register uintptr_t d2 asm("d2") = flags;
    asm volatile("trap #0"
                 : "+d"(d0)
                 : "d"(d1), "d"(d2)
                 : "memory");
    return static_cast<intptr_t>(d0);
#elif defined(__i860__)
    register uintptr_t r28 asm("r28") = static_cast<uintptr_t>(Syscall::kRingEnter);
    register uintptr_t r16 asm("r16") = reinterpret_cast<uintptr_t>(ring);
    register uintptr_t r17 asm("r17") = flags;
    asm volatile("trap %%r0,%%r0,%%r0"
                 : "+r"(r16), "+r"(r28)
                 : "r"(r17)
                 : "memory");
    return static_cast<intptr_t>(r16);
#elif defined(__bfin__)
    register uintptr_t p0 asm("P0") = static_cast<uintptr_t>(Syscall::kRingEnter);
    register uintptr_t r0 asm("R0") = reinterpret_cast<uintptr_t>(ring);
    register uintptr_t r1 asm("R1") = flags;
    asm volatile("EXCPT 0;"
                 : "+d"(r0)
                 : "a"(p0), "d"(r1)
                 : "memory");
    return static_cast<intptr_t>(r0);
#elif defined(__i386__)
    constexpr uintptr_t kX86VdsoAddr = 0xFF000000u;
    uintptr_t ret = static_cast<uintptr_t>(Syscall::kRingEnter);
    uintptr_t arg1 = flags;
    uintptr_t vdso = kX86VdsoAddr;
    asm volatile("call *%2"
                 : "+a"(ret), "+c"(arg1), "+d"(vdso)
                 : "b"(reinterpret_cast<uintptr_t>(ring))
                 : "cc", "memory");
    return static_cast<intptr_t>(ret);
#else
#error "Unsupported architecture for sys_ring_enter"
#endif
}

// Portable 64-bit / 32-bit division without libgcc (__udivdi3/__umoddi3) on 32-bit targets.
inline uint64_t divmod_u64_u32(uint64_t num, uint32_t den, uint32_t* rem_out = nullptr) {
    uint64_t quot = 0;
    uint64_t rem = 0;
    for (int i = 63; i >= 0; --i) {
        rem = (rem << 1) | ((num >> i) & 1ULL);
        if (rem >= den) {
            rem -= den;
            quot |= (1ULL << i);
        }
    }
    if (rem_out) {
        *rem_out = static_cast<uint32_t>(rem);
    }
    return quot;
}

} // namespace abi
