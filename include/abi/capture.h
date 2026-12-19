// /net/<interface>/capture stream, native byte order, no padding between records
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace abi {

enum class CaptureLink : uint8_t { kEthernet = 1, kRawIp = 101 };
enum class CaptureDirection : uint8_t { kRx, kTx, kLoopback };

struct CaptureHeader {
    uint64_t timestamp_us; // monotonic time at the network server
    uint32_t original;     // bytes presented to or by the driver, or the IP length on lo
    uint32_t captured;     // bytes immediately following this header
    uint32_t dropped;      // cumulative records lost by this reader before this packet
    uint8_t version;
    CaptureLink link;
    CaptureDirection direction;
    uint8_t reserved;
};
static_assert(sizeof(CaptureHeader) == 24);

} // namespace abi
