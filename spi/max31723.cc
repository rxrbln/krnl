// Maxim MAX31722 and MAX31723 thermometers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "spi.h"

namespace spi {
namespace {

constexpr uint8_t kConfig = 0x00u, kWrite = 0x80u;                        // address
constexpr uint8_t kShutdown = 1u << 0, kResolution = 3u << 1, kMode = 1u << 3; // of the configuration

uint32_t channels(hwmon::Device&) { return 1; }

bool info(hwmon::Device&, uint32_t ch, hwmon::ChannelInfo* out) {
    if (ch != 0) return false;
    *out = {};
    return true;
}

int32_t read(hwmon::Device& d, uint32_t, int64_t* value) {
    const Chip& chip = *static_cast<const Chip*>(d.priv);
    uint8_t b[4] = {kConfig, 0, 0, 0}; // configuration, temperature in 1/256 degrees, the low byte first
    if (const int32_t rc = transfer(chip, b, b, sizeof(b)); rc < 0) return rc;
    if (b[1] & 0x80u) return abi::kErrIo; // always 0: no chip answers
    if (b[1] & kShutdown) { // measure from now on; without the bit for its EEPROM
        uint8_t on[2] = {kConfig | kWrite, static_cast<uint8_t>(b[1] & (kResolution | kMode))};
        const int32_t rc = transfer(chip, on, on, sizeof(on));
        return rc < 0 ? rc : static_cast<int32_t>(abi::kErrAgain);
    }
    *value = static_cast<int16_t>(b[3] << 8 | b[2]) * 1000 / 256;
    return hwmon::kOk;
}

} // namespace

const hwmon::DeviceOps kMax31723{channels, info, read};

} // namespace spi
