// Raw flash: requests on /dev/blk<n>.flash, for uid 0 only
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace abi {

// The disk /dev/blk<n> of the same flash is a read-only view with corrected data. Nothing there or in the driver programs
// or erases: that takes a write at kFlashRequest (aux[1]) of a FlashRequest in shared memory, one erase or some pages each.
// The erase of NOR takes long: kErrWouldBlock says that it runs, and the same request again asks for its result.

// Reads at these positions (aux[1]):
constexpr uint64_t kFlashInfoAt = 1ull << 62;  // a FlashInfo
constexpr uint64_t kFlashStateAt = 1ull << 61; // + number of a block: a FlashBlockState byte for each block from there on
constexpr uint64_t kFlashRawAt = 1ull << 60;   // + n * (page_bytes + oob_bytes): whole pages with OOB as stored, not corrected
constexpr uint64_t kFlashRequest = 1ull << 59;

enum FlashBlockState : uint8_t { kFlashGood = 0, kFlashWorn = 1, kFlashReserved = 2, kFlashFactoryBad = 3 };

enum FlashFlags : uint32_t {
    kFlashWritable = 1u << 0,      // the layout of this flash is known for certain and WP# answers
    kFlashTableInFlash = 1u << 1,  // the bad blocks come from a table, not from the markers
};

struct FlashInfo {
    uint32_t page_bytes, oob_bytes, pages_per_block, blocks; // NOR has no OOB, nor what the lines from ECC to boot ROM tell
    uint32_t erase_sizes, program_pages;                    // bytes that one request can erase, powers of two added up; most pages of one
    uint32_t ecc_step, ecc_strength, ecc_bytes, ecc_offset; // bytes and bits of one step, start of the ECC in the OOB
    uint32_t boot_blocks;                                   // at the start, in the layout of the boot ROM: never written
    uint32_t bits_per_cell, read_modes, flags;
    uint64_t corrected_bits, failed_sectors;                // since the driver started
    uint32_t worst_step, worst_page;                        // most bits corrected in one step so far, and the page of it
    char model[24];
    uint8_t id[8];
};
static_assert(sizeof(FlashInfo) == 112);

enum FlashOp : uint32_t {
    kFlashErase = 1,      // blocks from `first` on, together one of the erase sizes and at a multiple of it
    kFlashProgram = 2,    // pages from `first` on, which have to be erased; page_bytes for each follow, the ECC is added
    kFlashProgramRaw = 3, // the same with page_bytes + oob_bytes for each, stored as they are
    kFlashMarkBad = 4,    // block `first`: its data is lost, its marker set, tables that are in the flash updated
};

constexpr uint32_t kFlashRequestMagic = 0x464C5348u; // "FLSH"

struct FlashRequest {
    uint32_t magic, op, first, count; // of pages or blocks
};
static_assert(sizeof(FlashRequest) == 16);

} // namespace abi
