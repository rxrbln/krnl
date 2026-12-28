// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

namespace fb { struct ColorSurf; }
namespace fb::rdna {
struct Device;
bool renoir_resolve(Device& d, const ColorSurf& src);
const char* renoir_draw_start(Device& d);
}
