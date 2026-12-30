// S3 Trio64 / Vision MMIO accessors (shadowed by host test harness)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/common/gpu_util.h"

namespace fb::trio64 {

inline void mb() { __atomic_thread_fence(__ATOMIC_SEQ_CST); }

inline uint16_t r16(uintptr_t mmio, uint32_t off) {
    return *reinterpret_cast<const volatile uint16_t*>(mmio + off);
}
inline void w16(uintptr_t mmio, uint32_t off, uint16_t v) {
    *reinterpret_cast<volatile uint16_t*>(mmio + off) = v;
    mb();
}
inline uint32_t r32(uintptr_t mmio, uint32_t off) { return mmio_r32(mmio, off); }
inline void w32(uintptr_t mmio, uint32_t off, uint32_t v) {
    mmio_w32(mmio, off, v);
    mb();
}

} // namespace fb::trio64
