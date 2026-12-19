// RV64 V context test. Run only on a V-enabled guest (VLEN 128..1024).
// SPDX-License-Identifier: GPL-2.0-only
#include "libc/sched.h"
#include "libc/signal.h"
#include <stdint.h>
#include "libc/stdio.h"
#include "libc/sys/wait.h"
#include "libc/unistd.h"

namespace {
alignas(16) uint8_t pattern[4096], actual[4096];
uintptr_t stride;
volatile sig_atomic_t handled;

void load(const uint8_t* p) {
    asm volatile(
        ".option push\n.option arch, +v\n"
        "csrw vstart, zero\n"
        "vl8re8.v v0, (%0)\nadd %0, %0, %1\n"
        "vl8re8.v v8, (%0)\nadd %0, %0, %1\n"
        "vl8re8.v v16, (%0)\nadd %0, %0, %1\n"
        "vl8re8.v v24, (%0)\n"
        "vsetivli zero, 5, e16, m2, tu, mu\n"
        "csrwi vcsr, 5\ncsrwi vstart, 3\n.option pop"
        : "+&r"(p) : "r"(stride) : "memory");
}

bool check(bool fresh = false) {
    uintptr_t vl, type, csr, start;
    auto* p = actual;
    asm volatile(
        ".option push\n.option arch, +v\n"
        "csrrw %1, vstart, zero\ncsrr %2, vl\ncsrr %3, vtype\ncsrr %4, vcsr\n"
        "vs8r.v v0, (%0)\nadd %0, %0, %5\n"
        "vs8r.v v8, (%0)\nadd %0, %0, %5\n"
        "vs8r.v v16, (%0)\nadd %0, %0, %5\n"
        "vs8r.v v24, (%0)\n.option pop"
        : "+&r"(p), "=&r"(start), "=&r"(vl), "=&r"(type), "=&r"(csr)
        : "r"(stride) : "memory");
    for (uintptr_t i = 0; i < stride * 4; ++i)
        if (actual[i] != pattern[i]) return false;
    if (fresh) return !vl && !type && !csr && !start;
    return vl == 5 && type == 9 && csr == 5 && start == 3;
}

void handler(int) {
    asm volatile(".option push\n.option arch, +v\n"
                 "vsetvli t0, zero, e8, m8, ta, ma\nvmv.v.i v0, -1\n"
                 "csrwi vcsr, 0\n.option pop" ::: "t0", "memory");
    handled = 1;
}

void fill(unsigned seed) {
    for (uintptr_t i = 0; i < stride * 4; ++i)
        pattern[i] = static_cast<uint8_t>(seed + i * 13 + (i >> 8));
    load(pattern);
}
} // namespace

extern "C" int main() {
    uintptr_t bytes;
    asm volatile("csrr %0, 0xc22" : "=r"(bytes));
    if (bytes < 16 || bytes > 128) return 1;
    stride = bytes * 8;
    if (!check(true) || signal(SIGINT, handler) == SIG_ERR) return 2;
    fill(42);
    const pid_t child = fork();
    if (child < 0 || !check()) return 3;
    for (unsigned i = 0; i < 128; ++i) {
        fill(i + (child ? 0 : 128));
        sched_yield();
        if (!check()) return 4;
    }
    if (!child) return 0;
    int status = 0;
    if (waitpid(child, &status, 0) != child || status) return 5;
    fill(91);
    if (raise(SIGINT) || !handled || !check()) return 6;
    printf("rvvtest PASS VLEN=%lu\n", static_cast<unsigned long>(bytes * 8));
    return 0;
}
