// Persistent PowerVR Rogue runtime: system BO mapping and TQ_3D submission
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/ring.h"
#include "drivers/pvr-rogue/boot.h"
#include <stddef.h>
#include <stdint.h>

namespace pvr::rogue::rt {

bool init(abi::IoRing& ring);
bool ready();
uint64_t sys_va_size();
uint64_t sys_size_for(uint64_t off);

// System memory BOs (hw_sys_take / give) and shared buffers (hw_sys_map / unmap).
bool sys_take(uint64_t bytes, uint64_t& off, uint8_t*& cpu);
void sys_give(uint64_t off);
bool sys_map(const uint64_t* bus, uint32_t count, uint32_t page, uint8_t* cpu, uint64_t& off);
bool sys_map_phys(uint64_t bus, uint64_t bytes, uint8_t* cpu, uint64_t& off, uint64_t& gpu_va);
void sys_unmap(uint64_t off);

// Translate a host pointer inside a mapped BO to its GPU device VA.
bool host_to_gpu(uintptr_t host, uint64_t bytes, uint64_t& gpu);
bool flush_gpu_range(uint64_t gpu_va, uint64_t bytes);
bool flush_cpu(const void* va, size_t bytes);
bool mmu_sync_cache();
bool mmu_pending();
bool slc_flush_inval();
void program_bases();

// Submit a TQ_3D solid clear to a mapped RGBA8 linear target.
bool submit_clear_rgba8(uint64_t gpu_va, uint32_t width, uint32_t height,
                        uint32_t pitch_bytes, uint32_t color_word);

// Synchronous execution: completed work is immediately visible to fences.
uint32_t clear_count();
uint32_t clear_failure_count();
uint32_t clear_retry_count();
uint64_t fence();
bool fence_passed(uint64_t token);
void wait_idle();
bool lost();

} // namespace pvr::rogue::rt
