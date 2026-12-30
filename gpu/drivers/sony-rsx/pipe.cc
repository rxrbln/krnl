// PS3 RSX (NV40 / G70 derivative, class 0x4097): the 3D pipe of nv-common/nv40_pipe.h on the LV1 channel
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/sony-rsx/chan.h"

namespace fb::rsx {

void attach_3d(RsxDev& d) { nv40::PipeHooks<RsxDev>::attach(d.base); }

} // namespace fb::rsx
