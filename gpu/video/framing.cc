// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "abi/jpeg.h"

namespace abi {
namespace jpeg {
bool next(const uint8_t* data, unsigned size, unsigned& pos, Segment& s) {
    if (pos >= size || data[pos] != 0xff) return false;
    while (pos < size && data[pos] == 0xff) ++pos;
    if (size - pos < 3) return false;
    s.marker = data[pos++];
    if (!s.marker || (s.marker >= 0xd0 && s.marker <= 0xd9)) return false;
    const unsigned n = word(data + pos);
    if (n < 2 || n > size - pos) return false;
    s.payload = data + pos + 2;
    s.length = n - 2;
    pos += n;
    return true;
}

unsigned scan_end(const uint8_t* data, unsigned size, unsigned pos, bool restart) {
    unsigned rst = 0;
    bool entropy = false;
    while (pos < size) {
        if (data[pos++] != 0xff) {
            entropy = true;
            continue;
        }
        while (pos < size && data[pos] == 0xff) ++pos;
        if (pos == size) break;
        unsigned code = data[pos++];
        if (!code) entropy = true; // stuffed FF
        else if (code == 0xd9 && entropy) return pos;
        else if (restart && entropy && code == 0xd0 + (rst & 7)) {
            ++rst;
            entropy = false;
        } else break;
    }
    return 0;
}
} // namespace jpeg

uint32_t jpeg_size(const uint8_t* data, uint32_t size) {
    if (!data || size < 2 || jpeg::word(data) != 0xffd8) return 0;
    unsigned pos = 2;
    jpeg::Segment s{};
    while (jpeg::next(data, size, pos, s))
        if (s.marker == 0xda) return jpeg::scan_end(data, size, pos, true);
    return 0;
}
} // namespace abi
