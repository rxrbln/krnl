// Dynamic linker & shared object verification test (PT_INTERP, DT_NEEDED, TLS, dlopen)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <dlfcn.h>
#include <pthread.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

extern "C" {
extern int g_foo_ctor_ran;
extern int g_foo_value;
int foo_add(int a, int b);
int foo_tls_inc(int delta);
}

static __thread int t_main_tls = 100;

static void* worker_thread(void* arg) {
    int* out = static_cast<int*>(arg);
    const int a = foo_tls_inc(3); // fresh thread starts at 7 -> 10
    t_main_tls += 5;              // fresh thread starts at 100 -> 105
    *out = a * 1000 + t_main_tls;
    return nullptr;
}

extern "C" int main() {
    if (g_foo_ctor_ran != 1 || g_foo_value != 42) {
        printf("[dltest] FAIL ctor=%d val=%d\n", g_foo_ctor_ran, g_foo_value);
        return 1;
    }
    const int sum = foo_add(10, 20); // 10 + 20 + 42 = 72
    if (sum != 72) {
        printf("[dltest] FAIL foo_add=%d\n", sum);
        return 2;
    }
    const int main_t1 = foo_tls_inc(10); // 7 + 10 = 17
    t_main_tls += 23;                    // 100 + 23 = 123
    int worker_res = 0;
    pthread_t th{};
    if (pthread_create(&th, nullptr, worker_thread, &worker_res) != 0 ||
        pthread_join(th, nullptr) != 0) {
        printf("[dltest] FAIL pthread\n");
        return 3;
    }
    // Verify main thread's TLS was untouched by worker thread and worker got initial TLS values.
    if (main_t1 != 17 || foo_tls_inc(0) != 17 || t_main_tls != 123 || worker_res != 10105) {
        printf("[dltest] FAIL tls main=(%d,%d,%d) worker=%d\n",
               main_t1, foo_tls_inc(0), t_main_tls, worker_res);
        return 4;
    }

    // Test dlopen / dlsym / dlclose on libbar.so
    void* h = dlopen("libbar.so", RTLD_NOW);
    if (!h) {
        const char* err = dlerror();
        printf("[dltest] FAIL dlopen: %s\n", err ? err : "null");
        return 5;
    }
    using MulFn = int (*)(int, int);
    auto fn = reinterpret_cast<MulFn>(dlsym(h, "bar_mul"));
    if (!fn) {
        const char* err = dlerror();
        printf("[dltest] FAIL dlsym: %s\n", err ? err : "null");
        return 6;
    }
    const int prod = fn(6, 7); // 6 * 7 + 1 = 43
    if (prod != 43) {
        printf("[dltest] FAIL bar_mul=%d\n", prod);
        return 7;
    }

    // A function pointer leads back to its name, also where it is a descriptor.
    Dl_info info{};
    if (!dladdr(reinterpret_cast<void*>(fn), &info) || !info.dli_sname || strcmp(info.dli_sname, "bar_mul") != 0 ||
        info.dli_saddr != reinterpret_cast<void*>(fn)) {
        printf("[dltest] FAIL dladdr: %s %p\n", info.dli_sname ? info.dli_sname : "null", info.dli_saddr);
        return 12;
    }

    // Verify fork() preserves sealed shared .so text/rodata segments in child.
    const pid_t pid = fork();
    if (pid < 0) {
        printf("[dltest] FAIL fork\n");
        return 9;
    }
    if (pid == 0) {
        const int csum = foo_add(1, 2); // 1 + 2 + 42 = 45
        const int cprod = fn(3, 4);     // 3 * 4 + 1 = 13
        _exit((csum == 45 && cprod == 13) ? 0 : 11);
    }
    int st = -1;
    if (waitpid(pid, &st, 0) != pid || st != 0) {
        printf("[dltest] FAIL fork child st=%d\n", st);
        return 10;
    }

    const auto* init_ran = static_cast<const int*>(dlsym(h, "g_bar_init_ran"));
    auto** fini_ran = static_cast<int**>(dlsym(h, "g_bar_fini_ran"));
    int closed = 0;
    if (!init_ran || *init_ran != 1 || !fini_ran) {
        printf("[dltest] FAIL init\n");
        return 13;
    }
    *fini_ran = &closed;
    if (dlclose(h) != 0 || closed != 1) {
        printf("[dltest] FAIL dlclose fini=%d\n", closed);
        return 8;
    }

    printf("[dltest] PASS (needed=OK ctor=OK tls=OK pthread_tls=OK dlopen=OK fork=OK)\n");
    return 0;
}
