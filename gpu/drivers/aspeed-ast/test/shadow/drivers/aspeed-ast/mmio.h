// Shadow MMIO header for ASPEED AST host test suite
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace fb::ast {

uint8_t r8(uintptr_t mmio, uintptr_t off);
uint32_t r32(uintptr_t mmio, uintptr_t off);
void w8(uintptr_t mmio, uintptr_t off, uint8_t v);
void w32(uintptr_t mmio, uintptr_t off, uint32_t v);

} // namespace fb::ast
