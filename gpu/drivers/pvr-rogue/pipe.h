// PowerVR Rogue gpu-srv pipe backend hooks
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

namespace fb { struct FbDev; }

namespace pvr::rogue {

// Installs the hardware raster/clear and system-BO hooks once the firmware
// and runtime self-test have succeeded.
void pipe_attach(fb::FbDev& display);

} // namespace pvr::rogue
