// vrtl: compact binary VM / DOS save-state snapshots (v1 DOS & v2 SMP/APIC sparse zero-RLE)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "vm.h"

namespace vrtl {

class Machine;

constexpr uint32_t kSnapshotVersionV1 = 1;
constexpr uint32_t kSnapshotVersionV2 = 2;

// Saves/loads a full x86 VM state snapshot.
// save_snapshot() preserves v1 format for single-vCPU DOS VMs and uses v2 for SMP/APIC VMs.
// load_snapshot() transparently loads both v1 and v2 snapshots.
bool save_snapshot(Machine& machine, const char* path);
bool save_snapshot_v2(Machine& machine, const char* path);
bool load_snapshot(Machine& machine, const char* path);

} // namespace vrtl
