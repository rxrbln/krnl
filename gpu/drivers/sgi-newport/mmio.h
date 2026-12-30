// SGI Newport MMIO accessors (shadowed by host test harness)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/common/gpu_util.h"

namespace fb::newport {

inline void mb() { __atomic_thread_fence(__ATOMIC_SEQ_CST); }

inline uint32_t r32(uintptr_t base, uint32_t off) { return mmio_r32(base, off); }
inline void w32(uintptr_t base, uint32_t off, uint32_t v) {
    mmio_w32(base, off, v);
    mb();
}
inline uint16_t r16(uintptr_t base, uint32_t off) {
    return *reinterpret_cast<const volatile uint16_t*>(base + off);
}
inline void w16(uintptr_t base, uint32_t off, uint16_t v) {
    *reinterpret_cast<volatile uint16_t*>(base + off) = v;
    mb();
}
inline uint8_t r8(uintptr_t base, uint32_t off) {
    return *reinterpret_cast<const volatile uint8_t*>(base + off);
}
inline void w8(uintptr_t base, uint32_t off, uint8_t v) {
    *reinterpret_cast<volatile uint8_t*>(base + off) = v;
    mb();
}

} // namespace fb::newport
