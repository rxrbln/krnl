// RDNA firmware authentication and RLC autoload.
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace fb::rdna {

struct Device;
bool renoir_suspend_firmware(Device& d);
const char* renoir_firmware(Device& d);
const char* renoir_graphics_firmware(Device& d);

// A stopped server leaves the authenticated firmware resident. Recover only
// a completed KM ring at the expected MC addresses with no outstanding work.
bool firmware_resident(Device& dev);

// RS64 command processor start addresses from the GFX11 CP headers.
struct Rs64Start {
    uint32_t lo = 0, hi = 0;
};
struct CpStarts {
    Rs64Start pfp, me, mec;
};

// PSP 11 and 13 discrete GPUs. GFX10 files are named after the chip
// prefix, GFX11 files after the discovered IP versions. The caller owns the
// VRAM allocations until device reset, including after a timeout. On
// success wait for RLC boot completion before bringing up any queues.
bool load_firmware(Device& dev, const char* prefix, CpStarts& starts, const char*& error);

// Validate the firmware files and return the RS64 start addresses only, for
// firmware that an earlier server instance has loaded.
bool read_firmware(Device& dev, const char* prefix, CpStarts& starts, const char*& error);

} // namespace fb::rdna
