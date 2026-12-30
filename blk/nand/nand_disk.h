// Raw NAND flash as a read-only disk, with the raw operations of abi/flash.h
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/blk_drv.h"
#include "nand/nand.h"

namespace blk::nand {

// Why there is no disk, and the ID bytes
void log_failed(abi::IoRing& ring, const char* driver, const char* why, const Geometry& g);

// Sector n is where it is in the flash: a bad block is not skipped. Its sectors, and those that the ECC cannot correct,
// fail to read.
class Disk : public BlkDev {
public:
    // After Chip::start(). `driver` names the disk and its log lines.
    void init(Chip& chip, const char* driver);
    void describe(abi::IoRing& ring) const;

private:
    static bool read_sectors(BlkDev* dev, abi::IoRing& ring, uint64_t sector, char* buf, size_t len);
    static int32_t read_flash(BlkDev* dev, abi::IoRing& ring, uint64_t at, char* buf, uint32_t len);
    static int32_t change(BlkDev* dev, abi::IoRing& ring, const abi::FlashRequest& req, const char* data);
    static void info(BlkDev* dev, abi::FlashInfo& out) { static_cast<Disk*>(dev)->_chip->info(out); }
    static constexpr FlashOps kFlash{info, read_flash, change};

    Chip* _chip = nullptr;
};

} // namespace blk::nand
