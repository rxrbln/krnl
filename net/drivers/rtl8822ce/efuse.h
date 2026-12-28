// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace net::rtl8822ce {

struct Efuse {
    // The final 124 bytes of the 512-byte physical array are reserved.
    static constexpr size_t kUsable = 512 - 124;
    uint8_t map[768];

    // Each header selects an eight-byte block and carries an active-low
    // mask of the following words. Later records override earlier words.
    bool decode(const uint8_t* raw, size_t len) {
        if (len > kUsable) return false;
        __builtin_memset(map, 0xff, sizeof(map));
        size_t pos = 0;
        while (pos < len) {
            unsigned header = raw[pos++];
            if (header == 0xff) break;
            unsigned block = header >> 4;
            if ((header & 31) == 15) {
                if (pos == len) return false;
                block = header >> 5;
                header = raw[pos++];
                if (header == 0xff) break;
                block |= (header & 0xf0) >> 1;
            }
            for (unsigned word = 0; word < 4; ++word) {
                if (header & (1u << word)) continue;
                size_t offset = block * 8 + word * 2;
                if (len - pos < 2 || offset + 2 > sizeof(map)) return false;
                map[offset] = raw[pos++];
                map[offset + 1] = raw[pos++];
            }
        }
        return true;
    }

    const uint8_t* mac() const { return map + 0x120; }
    bool valid() const {
        if (map[0] != 0x29 || map[1] != 0x81 || (mac()[0] & 1)) return false;
        for (unsigned i = 0; i < 6; ++i)
            if (mac()[i]) return true;
        return false;
    }
};

} // namespace net::rtl8822ce
