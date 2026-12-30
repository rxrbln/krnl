// Register access of the Verite driver in the host test: the model of the card
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/common/gpu_util.h"

namespace fb::verite {

uint8_t r8(uintptr_t base, uint32_t off);
uint16_t r16(uintptr_t base, uint32_t off);
uint32_t r32(uintptr_t base, uint32_t off);
void w8(uintptr_t base, uint32_t off, uint8_t v);
void w16(uintptr_t base, uint32_t off, uint16_t v);
void w32(uintptr_t base, uint32_t off, uint32_t v);

uint8_t io_r8(uint16_t base, uint32_t off);
uint16_t io_r16(uint16_t base, uint32_t off);
uint32_t io_r32(uint16_t base, uint32_t off);
void io_w8(uint16_t base, uint32_t off, uint8_t v);
void io_w16(uint16_t base, uint32_t off, uint16_t v);
void io_w32(uint16_t base, uint32_t off, uint32_t v);
inline constexpr bool kHasPortIo = true;

} // namespace fb::verite
