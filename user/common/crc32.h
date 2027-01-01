// IEEE CRC32 of partition and volume metadata, without final inversion
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace usr {

inline uint32_t crc32(uint32_t crc, const void* data, size_t len) {
    static constexpr uint32_t kCrcTab[16] = {
        0x00000000u, 0x1db71064u, 0x3b6e20c8u, 0x26d930acu,
        0x76dc4190u, 0x6b6b51f4u, 0x4db26158u, 0x5005713cu,
        0xedb88320u, 0xf00f9344u, 0xd6d6a3e8u, 0xcb61b38cu,
        0x9b64c2b0u, 0x86d3d2d4u, 0xa00ae278u, 0xbdbdf21cu,
    };
    const auto* p = static_cast<const uint8_t*>(data);
    for (size_t i = 0; i < len; ++i) {
        crc ^= p[i];
        crc = (crc >> 4) ^ kCrcTab[crc & 0x0Fu];
        crc = (crc >> 4) ^ kCrcTab[crc & 0x0Fu];
    }
    return crc;
}

} // namespace usr
