// Protection of the kernel and of the programs from each other without address translation: each copy of this program tries one access
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/mman.h"
#include "libc/sys/wait.h"
#include "libc/unistd.h"
#include "abi/bfin.h"
#include "abi/platform.h"
#include "common/hwio.h"
#include "common/ring_client.h"

namespace {

abi::IoRing g_ring;

constexpr int kRefused = 42; // the kernel turned the call down
constexpr uint32_t kMark = 0x600DF00Du;
constexpr size_t kMany = 2u << 20, kMemory = 64u << 20; // more than a program of this size has; what it asks for

volatile uint32_t* at(uintptr_t a) { return reinterpret_cast<volatile uint32_t*>(a); }

uint32_t peek(uintptr_t a) { return *at(a); }

uint32_t seconds() {
    abi::ClockTime t{};
    (void)usr::ring_call(g_ring, usr::make_sqe(abi::OpCode::kClock, 0, reinterpret_cast<uintptr_t>(&t), sizeof(t), 0, 1));
    return static_cast<uint32_t>(t.sec);
}

// theirs: a word of the program that has started this one
struct Attempt {
    const char* name;
    void (*run)(uintptr_t theirs);
    bool allowed;
    size_t rounds = 1; // the page of a table comes back in one of three
};

// A serial port, which only a program with the rights of a driver gets
constexpr uint32_t kPortStatus = 0x30u;
uintptr_t map_port() {
    abi::PlatformDevInfo dev{};
    abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&dev), sizeof(dev), abi::kDevMapPlatform, 1);
    q.aux[1] = abi::kPlatformBfinSport;
    int32_t rc = 0;
    while ((rc = usr::ring_call(g_ring, q)) == abi::kErrPerm) ++q.aux[0]; // kErrNoEnt after the last one
    if (rc != 0) printf("[bfin-protect] no serial port\n");
    return rc == 0 ? static_cast<uintptr_t>(dev.mmio_va) : 0u;
}

const Attempt kAttempts[] = {
    {"read own memory", [](uintptr_t) { static volatile uint32_t own = kMark; if (own != kMark) abort(); }, true},
    {"read the kernel", [](uintptr_t) { (void)peek(0x1000u); }, false},
    {"write the kernel", [](uintptr_t) { *at(0x3FF000u) = 0; }, false},
    {"read another program", [](uintptr_t theirs) { (void)peek(theirs); }, false},
    {"write another program", [](uintptr_t theirs) { *at(theirs) = 0; }, false},
    {"write own code", [](uintptr_t) { *at(reinterpret_cast<uintptr_t>(&peek) & ~3u) = 0; }, false},
    {"run data", [](uintptr_t) { static uint16_t code[8] = {0, 0, 0, 0, 0x0010}; uint16_t* volatile to = code; reinterpret_cast<void (*)()>(to)(); }, false}, // RTS
    {"read behind the memory", [](uintptr_t) { (void)peek(0x1FFFF000u); }, false},
    {"read the flash", [](uintptr_t) { (void)peek(0x20000000u); }, false},
    {"read L1 memory", [](uintptr_t) { (void)peek(0xFF800000u); }, false},
    {"run the kernel's fast code", [](uintptr_t) { reinterpret_cast<void (*)()>(0xFFA00000u)(); }, false},
    {"read a device register", [](uintptr_t) { (void)peek(0xFFC00414u); }, false},
    {"write a core register", [](uintptr_t) { *at(0xFFE00200u) = 0; }, false},
    {"ask for a device register", [](uintptr_t) { (void)usr::mmio_r16(KRNL_BFIN_DEVICES + 0x414u); }, false},
    {"ask for a register by its real address", [](uintptr_t) { asm volatile("P0 = %0; R1 = 2; EXCPT 1;" :: "d"(0xFFC00414u) : "P0", "R0", "R1"); }, false},
    {"use the own device", [](uintptr_t) { if (const uintptr_t base = map_port()) (void)usr::mmio_r16(base + kPortStatus); }, true},
    {"use another device than the own", [](uintptr_t) { if (!map_port()) exit(kRefused); (void)usr::mmio_r16(KRNL_BFIN_DEVICES + 0x414u); }, false},
    {"reach behind the own device", [](uintptr_t) { if (const uintptr_t base = map_port()) (void)usr::mmio_r16(base + 0x100u); else exit(kRefused); }, false},
    {"set the kernel's clock", [](uintptr_t) { // the first CPU is the kernel's
         (void)usr::ring_call(g_ring, usr::make_sqe(abi::OpCode::kSetAffinity, 0, 0, 0, 1u, 1));
         const uint32_t before = seconds();
         asm volatile("CYCLES = %0; CYCLES2 = %0;" :: "d"(0x40000000u));
         if (seconds() - before < 2u) exit(kRefused);
     }, false},
    {"write the shared page", [](uintptr_t) { *at(KRNL_BFIN_CODE_END) = 0; }, false},
    {"read a page without rights", [](uintptr_t) {
         void* const p = mmap(nullptr, 8192, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
         if (p == MAP_FAILED || mprotect(p, 4096, PROT_NONE) != 0) return;
         *at(reinterpret_cast<uintptr_t>(p) + 4096u) = 1;
         (void)peek(reinterpret_cast<uintptr_t>(p));
     }, false},
    {"fill the tables of rights", [](uintptr_t) {
         if (mmap(nullptr, kMany, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0) == MAP_FAILED) abort();
     }, true},
    {"inherit the rights of the last program", [](uintptr_t) {
         int p[2];
         size_t open = 0;
         if (pipe(p) != 0) return;
         for (uintptr_t a = KRNL_BFIN_USER_PAGE; a < kMemory; a += 4096u) {
             char c;
             if (write(p[1], reinterpret_cast<const void*>(a), 1) == 1 && read(p[0], &c, 1) == 1) open += 4096u;
         }
         if (open < kMany) exit(kRefused);
     }, false, 8},
    {"let the kernel read another program", [](uintptr_t theirs) {
         if (write(1, reinterpret_cast<const void*>(theirs), 4) < 0) exit(kRefused);
     }, false},
    {"let the kernel write another program", [](uintptr_t theirs) {
         int p[2];
         if (pipe(p) != 0 || write(p[1], "abcd", 4) != 4) return;
         if (usr::ring_call(g_ring, usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(p[0]), theirs, 4, 0, 1)) < 0) exit(kRefused);
     }, false},
};

} // namespace

extern "C" int main(int argc, char** argv) {
    constexpr size_t kCount = sizeof(kAttempts) / sizeof(kAttempts[0]);
    usr::ring_init(g_ring);
    if (argc > 2) {
        const size_t i = strtoul(argv[1], nullptr, 0);
        if (i < kCount) kAttempts[i].run(strtoul(argv[2], nullptr, 0));
        return 0;
    }
    static volatile uint32_t mark = kMark;
    int bad = 0;
    for (size_t i = 0, round = 1; i < kCount; ++i) {
        char args[64];
        int n = snprintf(args, sizeof(args), "bfin-protect") + 1;
        n += snprintf(args + n, sizeof(args) - static_cast<size_t>(n), "%u", static_cast<unsigned>(i)) + 1;
        n += snprintf(args + n, sizeof(args) - static_cast<size_t>(n), "%#lx", static_cast<unsigned long>(reinterpret_cast<uintptr_t>(&mark))) + 1;
        abi::Sqe sp = usr::make_sqe(abi::OpCode::kSpawn, 0, reinterpret_cast<uintptr_t>("bfin-protect"), 12, static_cast<uint32_t>(abi::kSpawnArgv), 1);
        sp.aux[0] = reinterpret_cast<uintptr_t>(args), sp.aux[1] = static_cast<uint32_t>(n);
        const pid_t pid = usr::ring_call(g_ring, sp);
        int status = 0;
        const bool ended = pid > 0 && waitpid(pid, &status, 0) == pid;
        const bool stopped = WIFSIGNALED(status) || WEXITSTATUS(status) >= 128 || WEXITSTATUS(status) == kRefused;
        const bool ok = ended && stopped != kAttempts[i].allowed && mark == kMark;
        if (ok && kAttempts[i].rounds > round) {
            ++round, i -= 2; // with the one before
            continue;
        }
        printf("[bfin-protect] %s: %s\n", kAttempts[i].name, !ended ? "not run" : ok ? "ok" : "FAILED");
        bad += !ok;
        mark = kMark;
    }
    printf("[bfin-protect] tests=%u failed=%d\n", static_cast<unsigned>(kCount), bad);
    return bad != 0;
}
