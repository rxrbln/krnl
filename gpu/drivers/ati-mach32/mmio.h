// ATI Mach32 I/O register accessors (shadowed by host test harness)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace fb::mach32 {

struct RegIo {
    void* ctx = nullptr;
    uint8_t (*in8)(void* ctx, uint16_t port) = nullptr;
    void (*out8)(void* ctx, uint16_t port, uint8_t v) = nullptr;
    uint16_t (*in16)(void* ctx, uint16_t port) = nullptr;
    void (*out16)(void* ctx, uint16_t port, uint16_t v) = nullptr;

    bool ok() const { return in8 && out8 && in16 && out16; }
    uint8_t r8(uint16_t p) const { return in8(ctx, p); }
    void w8(uint16_t p, uint8_t v) const { out8(ctx, p, v); }
    uint16_t r16(uint16_t p) const { return in16(ctx, p); }
    void w16(uint16_t p, uint16_t v) const { out16(ctx, p, v); }
};

namespace detail {
#if defined(__i386__) || defined(__x86_64__)
inline uint8_t port_in8(void*, uint16_t p) {
    uint8_t v = 0;
    asm volatile("inb %1, %0" : "=a"(v) : "Nd"(p));
    return v;
}
inline void port_out8(void*, uint16_t p, uint8_t v) { asm volatile("outb %0, %1" : : "a"(v), "Nd"(p)); }
inline uint16_t port_in16(void*, uint16_t p) {
    uint16_t v = 0;
    asm volatile("inw %1, %0" : "=a"(v) : "Nd"(p));
    return v;
}
inline void port_out16(void*, uint16_t p, uint16_t v) { asm volatile("outw %0, %1" : : "a"(v), "Nd"(p)); }
#endif
} // namespace detail

inline RegIo port_io() {
    RegIo io{};
#if defined(__i386__) || defined(__x86_64__)
    io.in8 = detail::port_in8;
    io.out8 = detail::port_out8;
    io.in16 = detail::port_in16;
    io.out16 = detail::port_out16;
#endif
    return io;
}

} // namespace fb::mach32
