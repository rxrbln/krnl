// AArch64 kernel direct mapping, shared by the HAL and board MMIO helpers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace aarch64 {

inline constexpr uintptr_t kDirectBase = 0xFFFF000000000000ULL;

} // namespace aarch64
