// Shadow MMIO header for XGI Volari host unit test
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace fb::volari {

struct Emu;
extern Emu* g_emu;

uint32_t emu_r32(uintptr_t mmio, uint32_t off);
void emu_w32(uintptr_t mmio, uint32_t off, uint32_t v);

inline void mb() {}
inline uint32_t r32(uintptr_t mmio, uint32_t off) { return emu_r32(mmio, off); }
inline void w32(uintptr_t mmio, uint32_t off, uint32_t v) { emu_w32(mmio, off, v); }

} // namespace fb::volari
