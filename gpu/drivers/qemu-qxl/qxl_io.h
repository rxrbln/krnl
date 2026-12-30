// SPICE QXL I/O port access and memory barrier (replaced by shadow header in host tests)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace fb::qxl {

#if defined(__i386__) || defined(__x86_64__)
inline void io_out8(uint16_t port, uint8_t v) {
    asm volatile("outb %0, %1" : : "a"(v), "Nd"(port));
}
inline uint8_t io_in8(uint16_t port) {
    uint8_t v = 0;
    asm volatile("inb %1, %0" : "=a"(v) : "Nd"(port));
    return v;
}
#else
inline void io_out8(uint16_t, uint8_t) {}
inline uint8_t io_in8(uint16_t) { return 0xFFu; }
#endif

inline void io_mb() { __atomic_thread_fence(__ATOMIC_SEQ_CST); }

} // namespace fb::qxl
