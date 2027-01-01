// vrtl: Windows RLE8 bitmap tests
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "x86/dib_rle.h"
#include <cassert>
#include <cstdio>
#include <cstring>

int main() {
    // A repeated run, odd-length literal with padding, EOL, delta and EOB.
    const uint8_t data[] = {2, 7, 0, 3, 2, 3, 4, 0, 0, 0, 0, 2, 1, 1, 4, 9, 0, 1};
    uint8_t out[24]{};
    assert(vrtl::dib_rle8(data, sizeof(data), out, 5, 3, 8));
    const uint8_t expected[] = {7,7,2,3,4,0,0,0, 0,0,0,0,0,0,0,0, 0,9,9,9,9,0,0,0};
    assert(!memcmp(out, expected, sizeof(out)));
    for (size_t n = 0; n < sizeof(data); ++n)
        assert(!vrtl::dib_rle8(data, n, out, 5, 3, 8));
    assert(!vrtl::dib_rle8(data, sizeof(data), out, 4, 3, 8));
    assert(!vrtl::dib_rle8(data, sizeof(data), out, 5, 2, 8));
    assert(!vrtl::dib_rle8(data, sizeof(data), out, 5, 3, 4));
    puts("Windows RLE8 tests passed");
}
