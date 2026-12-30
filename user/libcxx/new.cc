// C++ dynamic memory management: operator new/delete (aligned, unaligned, sized, nothrow)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <cstdint>
#include <cstdlib>
#include <new>

namespace std {

const nothrow_t nothrow{};

static new_handler g_new_handler = nullptr;

new_handler set_new_handler(new_handler h) noexcept {
    return __atomic_exchange_n(&g_new_handler, h, __ATOMIC_ACQ_REL);
}

new_handler get_new_handler() noexcept {
    return __atomic_load_n(&g_new_handler, __ATOMIC_ACQUIRE);
}

bad_alloc::~bad_alloc() noexcept = default;
const char* bad_alloc::what() const noexcept { return "std::bad_alloc"; }

bad_array_new_length::~bad_array_new_length() noexcept = default;
const char* bad_array_new_length::what() const noexcept { return "std::bad_array_new_length"; }

} // namespace std

namespace {

void* alloc_unaligned(std::size_t sz, bool nothrow_flag) noexcept {
    if (sz == 0) sz = 1;
    for (;;) {
        void* p = std::malloc(sz);
        if (p) return p;
        std::new_handler h = std::get_new_handler();
        if (!h) {
            if (nothrow_flag) return nullptr;
            std::__throw_bad_alloc();
        }
        h();
    }
}

void* alloc_aligned(std::size_t sz, std::align_val_t al, bool nothrow_flag) noexcept {
    std::size_t align = static_cast<std::size_t>(al);
    if (align < sizeof(void*)) align = sizeof(void*);
    if ((align & (align - 1)) != 0) {
        if (nothrow_flag) return nullptr;
        std::__throw_bad_alloc();
    }
    if (sz == 0) sz = 1;
    for (;;) {
        void* p = ::aligned_alloc(align, sz);
        if (p) return p;
        std::new_handler h = std::get_new_handler();
        if (!h) {
            if (nothrow_flag) return nullptr;
            std::__throw_bad_alloc();
        }
        h();
    }
}

void free_aligned(void* p) noexcept {
    std::free(p);
}

} // namespace

void* operator new(std::size_t sz) { return alloc_unaligned(sz, false); }
void* operator new(std::size_t sz, const std::nothrow_t&) noexcept { return alloc_unaligned(sz, true); }
void* operator new[](std::size_t sz) { return alloc_unaligned(sz, false); }
void* operator new[](std::size_t sz, const std::nothrow_t&) noexcept { return alloc_unaligned(sz, true); }

void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, const std::nothrow_t&) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete[](void* p, const std::nothrow_t&) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

void* operator new(std::size_t sz, std::align_val_t al) { return alloc_aligned(sz, al, false); }
void* operator new(std::size_t sz, std::align_val_t al, const std::nothrow_t&) noexcept {
    return alloc_aligned(sz, al, true);
}
void* operator new[](std::size_t sz, std::align_val_t al) { return alloc_aligned(sz, al, false); }
void* operator new[](std::size_t sz, std::align_val_t al, const std::nothrow_t&) noexcept {
    return alloc_aligned(sz, al, true);
}

void operator delete(void* p, std::align_val_t) noexcept { free_aligned(p); }
void operator delete(void* p, std::align_val_t, const std::nothrow_t&) noexcept { free_aligned(p); }
void operator delete(void* p, std::size_t, std::align_val_t) noexcept { free_aligned(p); }
void operator delete[](void* p, std::align_val_t) noexcept { free_aligned(p); }
void operator delete[](void* p, std::align_val_t, const std::nothrow_t&) noexcept { free_aligned(p); }
void operator delete[](void* p, std::size_t, std::align_val_t) noexcept { free_aligned(p); }
