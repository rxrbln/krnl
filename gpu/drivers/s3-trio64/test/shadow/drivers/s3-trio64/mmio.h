// Shadow MMIO header for S3 Trio64 / Vision host unit test
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace fb::trio64 {

struct Emu;
extern Emu* g_emu;

uint16_t emu_r16(uintptr_t mmio, uint32_t off);
void emu_w16(uintptr_t mmio, uint32_t off, uint16_t v);
uint32_t emu_r32(uintptr_t mmio, uint32_t off);
void emu_w32(uintptr_t mmio, uint32_t off, uint32_t v);

inline void mb() {}
inline uint16_t r16(uintptr_t mmio, uint32_t off) { return emu_r16(mmio, off); }
inline void w16(uintptr_t mmio, uint32_t off, uint16_t v) { emu_w16(mmio, off, v); }
inline uint32_t r32(uintptr_t mmio, uint32_t off) { return emu_r32(mmio, off); }
inline void w32(uintptr_t mmio, uint32_t off, uint32_t v) { emu_w32(mmio, off, v); }

} // namespace fb::trio64
