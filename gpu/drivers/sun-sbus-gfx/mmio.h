// Sun SBus graphics MMIO accessors (shadowed by host test harness)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/common/gpu_util.h"

namespace fb::sun_sbus {

inline void mb() { __atomic_thread_fence(__ATOMIC_SEQ_CST); }

inline uint32_t r32(uintptr_t base, uint32_t off) { return mmio_r32(base, off); }
inline void w32(uintptr_t base, uint32_t off, uint32_t v) {
    mmio_w32(base, off, v);
    mb();
}

} // namespace fb::sun_sbus
