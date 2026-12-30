// Raw NAND flash: requests on /dev/blk<n>.nand, for uid 0 only
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace abi {

// The disk /dev/blk<n> of the same flash is a read-only view with corrected data. Nothing there or in the driver programs
// or erases: that takes a write at kNandRequest (aux[1]) of a NandRequest in shared memory, one block or some pages each.

// Reads at these positions (aux[1]):
constexpr uint64_t kNandInfoAt = 1ull << 62;  // a NandInfo
constexpr uint64_t kNandStateAt = 1ull << 61; // + number of a block: a NandBlockState byte for each block from there on
constexpr uint64_t kNandRawAt = 1ull << 60;   // + n * (page_bytes + oob_bytes): whole pages with OOB as stored, not corrected
constexpr uint64_t kNandRequest = 1ull << 59;

enum NandBlockState : uint8_t { kNandGood = 0, kNandWorn = 1, kNandReserved = 2, kNandFactoryBad = 3 };

enum NandFlags : uint32_t {
    kNandWritable = 1u << 0,      // the layout of this flash is known for certain and WP# answers
    kNandTableInFlash = 1u << 1,  // the bad blocks come from a table, not from the markers
};

struct NandInfo {
    uint32_t page_bytes, oob_bytes, pages_per_block, blocks;
    uint32_t ecc_step, ecc_strength, ecc_bytes, ecc_offset; // bytes and bits of one step, start of the ECC in the OOB
    uint32_t boot_blocks;                                   // at the start, in the layout of the boot ROM: never written
    uint32_t bits_per_cell, read_modes, flags;
    uint64_t corrected_bits, failed_sectors;                // since the driver started
    uint32_t worst_step, worst_page;                        // most bits corrected in one step so far, and the page of it
    char model[24];
    uint8_t id[8];
};
static_assert(sizeof(NandInfo) == 104);

enum NandOp : uint32_t {
    kNandErase = 1,      // block `first`
    kNandProgram = 2,    // pages from `first` on, which have to be erased; page_bytes for each follow, the ECC is added
    kNandProgramRaw = 3, // the same with page_bytes + oob_bytes for each, stored as they are
    kNandMarkBad = 4,    // block `first`: its data is lost, its marker set, tables that are in the flash updated
};

constexpr uint32_t kNandRequestMagic = 0x4E414E44u; // "NAND"

struct NandRequest {
    uint32_t magic, op, first, count; // count of pages, 1 for a block
};
static_assert(sizeof(NandRequest) == 16);

} // namespace abi
