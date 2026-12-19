// PowerVR Rogue BXE-4-32 TA/3D programmable raster bring-up self-test wrapper
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/pvr-rogue/tri.h"
#include "drivers/pvr-rogue/raster.h"

namespace pvr::rogue::tri {

bool selftest(abi::IoRing& ring) {
    return raster::selftest(ring);
}

} // namespace pvr::rogue::tri
