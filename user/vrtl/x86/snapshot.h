// vrtl: compact binary VM / DOS save-state snapshots (zero-page RLE compressed)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "vm.h"

namespace vrtl {

class Machine;

// Saves/loads a full x86 software-VM/DOS state snapshot (CPU regs, RAM, x87/SSE/MMX).
bool save_snapshot(Machine& machine, const char* path);
bool load_snapshot(Machine& machine, const char* path);

} // namespace vrtl
