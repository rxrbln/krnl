// Flash chips: their partitions from the device tree, and what of them a request may change
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/blk_drv.h"

namespace blk {

// The fixed-partitions below `node` ("/dev/dt/..."), a chip of so many bytes, for BlkDev::fixed_parts. With an entry that
// makes no sense there are none.
void read_flash_parts(abi::IoRing& ring, const char* node, uint64_t bytes, usr::Vec<FixedPart>& parts);

// FlashOps::check, and that what changes lies in one partition that is not read-only. Without partitions nothing can change.
int32_t check_flash_change(BlkDev* dev, const abi::NandRequest& req, uint32_t len, uint64_t* first, uint64_t* count);

} // namespace blk
