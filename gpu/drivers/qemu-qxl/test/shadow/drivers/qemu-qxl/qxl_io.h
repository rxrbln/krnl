// Shadow I/O port header for SPICE QXL host test suite
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace fb::qxl {

void io_out8(uint16_t port, uint8_t v);
uint8_t io_in8(uint16_t port);
inline void io_mb() {}

} // namespace fb::qxl
