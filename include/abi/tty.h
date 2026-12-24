// Terminal controls for cons-srv and libc
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace abi {

enum class TtyControl : uint32_t {
    kGetAttributes,
    kSetAttributes,
    kSetAttributesFlush,
    kGetWindow,
    kSetWindow,
    kSetControlling,
    kDetachControlling,
    kSetOwner, // uint32_t uid that may open the pseudo-terminal besides root; only for uid 0
    kSetForeground, // sqe.offset = child PID, or zero to release the terminal
};

enum TtyLocalFlags : uint32_t {
    kTtySignals = 1u,
    kTtyCanonical = 2u,
    kTtyEcho = 8u,
};

struct TtyAttributes {
    uint32_t local_flags;
    uint32_t min_bytes; // 0 or 1 in noncanonical mode
};

struct TtyWindow {
    uint16_t rows, cols, xpixel, ypixel;
};

} // namespace abi
