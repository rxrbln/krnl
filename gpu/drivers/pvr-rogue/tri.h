// PowerVR Rogue BXE-4-32 TA/3D triangle bring-up fixture
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/ring.h"

namespace pvr::rogue::tri {

// Replays the captured vendor 16x16 triangle on a TA + 3D render context.
bool selftest(abi::IoRing& ring);

} // namespace pvr::rogue::tri
