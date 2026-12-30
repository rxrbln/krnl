// Shadow MMIO header for Sun SBus cg6/TCX host unit test
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace fb::sun_sbus {

struct Emu;
extern Emu* g_emu;

uint32_t emu_r32(uintptr_t base, uint32_t off);
void emu_w32(uintptr_t base, uint32_t off, uint32_t v);

inline void mb() {}
inline uint32_t r32(uintptr_t base, uint32_t off) { return emu_r32(base, off); }
inline void w32(uintptr_t base, uint32_t off, uint32_t v) { emu_w32(base, off, v); }

} // namespace fb::sun_sbus
