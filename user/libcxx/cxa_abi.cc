// Itanium C++ ABI runtime support (guards, pure virtual, terminate, throw helpers)
// Note: atexit / __cxa_atexit / __cxa_finalize / __dso_handle are owned by libc.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "../libc/lock.h"

#include <cstdio>
#include <cstdlib>
#include <cxxabi.h>
#include <exception>
#include <functional>
#include <memory>
#include <typeinfo>

namespace std {

static terminate_handler g_terminate_handler = nullptr;

terminate_handler set_terminate(terminate_handler f) noexcept {
    return __atomic_exchange_n(&g_terminate_handler, f, __ATOMIC_ACQ_REL);
}

terminate_handler get_terminate() noexcept {
    return __atomic_load_n(&g_terminate_handler, __ATOMIC_ACQUIRE);
}

[[noreturn]] void terminate() noexcept {
    terminate_handler h = get_terminate();
    if (h) h();
    std::abort();
}

bool uncaught_exception() noexcept { return false; }
int uncaught_exceptions() noexcept { return 0; }

[[noreturn]] void rethrow_exception(exception_ptr) { terminate(); }

exception::~exception() noexcept = default;
const char* exception::what() const noexcept { return "std::exception"; }

bad_exception::~bad_exception() noexcept = default;
const char* bad_exception::what() const noexcept { return "std::bad_exception"; }

nested_exception::~nested_exception() noexcept = default;

type_info::~type_info() = default;

bad_cast::~bad_cast() noexcept = default;
const char* bad_cast::what() const noexcept { return "std::bad_cast"; }

bad_typeid::~bad_typeid() noexcept = default;
const char* bad_typeid::what() const noexcept { return "std::bad_typeid"; }

bad_function_call::~bad_function_call() noexcept = default;
const char* bad_function_call::what() const noexcept { return "std::bad_function_call"; }

bad_weak_ptr::~bad_weak_ptr() noexcept = default;
const char* bad_weak_ptr::what() const noexcept { return "std::bad_weak_ptr"; }

[[noreturn]] static void fatal_throw(const char* kind, const char* what) {
    if (what) std::fprintf(stderr, "libcxx: %s: %s\n", kind, what);
    else std::fprintf(stderr, "libcxx: %s\n", kind);
    std::terminate();
}

[[noreturn]] void __throw_bad_alloc() { fatal_throw("bad_alloc", nullptr); }
[[noreturn]] void __throw_bad_array_new_length() { fatal_throw("bad_array_new_length", nullptr); }
[[noreturn]] void __throw_length_error(const char* what) { fatal_throw("length_error", what); }
[[noreturn]] void __throw_out_of_range(const char* what) { fatal_throw("out_of_range", what); }
[[noreturn]] void __throw_logic_error(const char* what) { fatal_throw("logic_error", what); }
[[noreturn]] void __throw_invalid_argument(const char* what) { fatal_throw("invalid_argument", what); }
[[noreturn]] void __throw_runtime_error(const char* what) { fatal_throw("runtime_error", what); }
[[noreturn]] void __throw_overflow_error(const char* what) { fatal_throw("overflow_error", what); }
[[noreturn]] void __throw_range_error(const char* what) { fatal_throw("range_error", what); }
[[noreturn]] void __throw_bad_function_call() { fatal_throw("bad_function_call", nullptr); }
[[noreturn]] void __throw_bad_cast() { fatal_throw("bad_cast", nullptr); }
[[noreturn]] void __throw_bad_typeid() { fatal_throw("bad_typeid", nullptr); }
[[noreturn]] void __throw_bad_optional_access() { fatal_throw("bad_optional_access", nullptr); }
[[noreturn]] void __throw_bad_variant_access(const char* what) { fatal_throw("bad_variant_access", what); }
[[noreturn]] void __throw_bad_weak_ptr() { fatal_throw("bad_weak_ptr", nullptr); }
[[noreturn]] void __throw_ios_failure(const char* what) { fatal_throw("ios_failure", what); }

} // namespace std

namespace __cxxabiv1 {

__fundamental_type_info::~__fundamental_type_info() = default;
__array_type_info::~__array_type_info() = default;
__function_type_info::~__function_type_info() = default;
__enum_type_info::~__enum_type_info() = default;
__class_type_info::~__class_type_info() = default;
__si_class_type_info::~__si_class_type_info() = default;
__vmi_class_type_info::~__vmi_class_type_info() = default;
__pbase_type_info::~__pbase_type_info() = default;
__pointer_type_info::~__pointer_type_info() = default;
__pointer_to_member_type_info::~__pointer_to_member_type_info() = default;

extern "C" {

void* __cxa_allocate_exception(std::size_t sz) noexcept {
    void* p = std::calloc(1, sz ? sz : 1);
    if (!p) std::terminate();
    return p;
}

void __cxa_free_exception(void* p) noexcept { std::free(p); }

[[noreturn]] void __cxa_throw(void*, std::type_info*, void (*)(void*)) {
    std::fprintf(stderr, "libcxx: __cxa_throw called without unwinder\n");
    std::terminate();
}

void* __cxa_begin_catch(void* p) noexcept { return p; }
void __cxa_end_catch() {}
[[noreturn]] void __cxa_rethrow() { std::terminate(); }
void* __cxa_get_exception_ptr(void* p) noexcept { return p; }
std::type_info* __cxa_current_exception_type() noexcept { return nullptr; }
unsigned int __cxa_uncaught_exceptions() noexcept { return 0; }
[[noreturn]] void __cxa_bad_cast() { std::__throw_bad_cast(); }
[[noreturn]] void __cxa_bad_typeid() { std::__throw_bad_typeid(); }
[[noreturn]] void __cxa_throw_bad_array_new_length() { std::__throw_bad_array_new_length(); }

[[noreturn]] void __cxa_pure_virtual() {
    std::fprintf(stderr, "libcxx: pure virtual method called\n");
    std::terminate();
}

[[noreturn]] void __cxa_deleted_virtual() {
    std::fprintf(stderr, "libcxx: deleted virtual method called\n");
    std::terminate();
}

#if defined(__arm__) && !defined(__aarch64__)
// ARM EABI guard is a single 32-bit word (bit 0 = initialized, bit 1 = in-progress); never access +4.
int __cxa_guard_acquire(long long* guard) {
    auto* w = reinterpret_cast<uint32_t*>(guard);
    for (;;) {
        uint32_t cur = __atomic_load_n(w, __ATOMIC_ACQUIRE);
        if (cur & 1u) return 0;
        if ((cur & 2u) == 0u) {
            if (__atomic_compare_exchange_n(w, &cur, cur | 2u, false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) return 1;
        } else {
            asm volatile("yield" ::: "memory");
        }
    }
}

void __cxa_guard_release(long long* guard) {
    auto* w = reinterpret_cast<uint32_t*>(guard);
    __atomic_store_n(w, 1u, __ATOMIC_RELEASE);
}

void __cxa_guard_abort(long long* guard) {
    auto* w = reinterpret_cast<uint32_t*>(guard);
    __atomic_store_n(w, 0u, __ATOMIC_RELEASE);
}
#else
// The compiler reads the first byte: 1 once the object is there. The second word is the lock of its initialization.
static krnl_libc::Lock& guard_lock(long long* guard) {
    return *reinterpret_cast<krnl_libc::Lock*>(reinterpret_cast<unsigned char*>(guard) + 4);
}

int __cxa_guard_acquire(long long* guard) {
    auto* done = reinterpret_cast<unsigned char*>(guard);
    if (__atomic_load_n(done, __ATOMIC_ACQUIRE)) return 0;
    guard_lock(guard).lock();
    if (!__atomic_load_n(done, __ATOMIC_ACQUIRE)) return 1; // held until release or abort
    guard_lock(guard).unlock();
    return 0;
}

void __cxa_guard_release(long long* guard) {
    __atomic_store_n(reinterpret_cast<unsigned char*>(guard), 1, __ATOMIC_RELEASE);
    guard_lock(guard).unlock();
}

void __cxa_guard_abort(long long* guard) { guard_lock(guard).unlock(); }
#endif

void* __dynamic_cast(const void*, const __class_type_info*, const __class_type_info*, std::ptrdiff_t) {
    return nullptr;
}

char* __cxa_demangle(const char*, char*, std::size_t*, int* status) {
    if (status) *status = -2;
    return nullptr;
}

// Generic libatomic fallback for oversized or unaligned atomics (e.g. 64-bit atomics on 32-bit targets).
static krnl_libc::Lock g_atomic_locks[64];

static krnl_libc::Lock& atomic_lock_for(const volatile void* ptr) noexcept {
    const uintptr_t h = reinterpret_cast<uintptr_t>(ptr);
    return g_atomic_locks[(h >> 3) & 63u];
}

void krnl_atomic_load(std::size_t size, const void* ptr, void* ret, int /*memorder*/) asm("__atomic_load");
void krnl_atomic_load(std::size_t size, const void* ptr, void* ret, int /*memorder*/) {
    krnl_libc::Lock& lk = atomic_lock_for(ptr);
    lk.lock();
    __builtin_memcpy(ret, ptr, size);
    lk.unlock();
}

void krnl_atomic_store(std::size_t size, void* ptr, const void* val, int /*memorder*/) asm("__atomic_store");
void krnl_atomic_store(std::size_t size, void* ptr, const void* val, int /*memorder*/) {
    krnl_libc::Lock& lk = atomic_lock_for(ptr);
    lk.lock();
    __builtin_memcpy(ptr, val, size);
    lk.unlock();
}

void krnl_atomic_exchange(std::size_t size, void* ptr, const void* val, void* ret, int /*memorder*/) asm("__atomic_exchange");
void krnl_atomic_exchange(std::size_t size, void* ptr, const void* val, void* ret, int /*memorder*/) {
    krnl_libc::Lock& lk = atomic_lock_for(ptr);
    lk.lock();
    __builtin_memcpy(ret, ptr, size);
    __builtin_memcpy(ptr, val, size);
    lk.unlock();
}

bool krnl_atomic_compare_exchange(std::size_t size, void* ptr, void* expected, const void* desired,
                                  int /*success*/, int /*failure*/) asm("__atomic_compare_exchange");
bool krnl_atomic_compare_exchange(std::size_t size, void* ptr, void* expected, const void* desired,
                                  int /*success*/, int /*failure*/) {
    krnl_libc::Lock& lk = atomic_lock_for(ptr);
    lk.lock();
    const bool eq = (__builtin_memcmp(ptr, expected, size) == 0);
    if (eq) __builtin_memcpy(ptr, desired, size);
    else __builtin_memcpy(expected, ptr, size);
    lk.unlock();
    return eq;
}

} // extern "C"

} // namespace __cxxabiv1
