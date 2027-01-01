// Verify Mali-400 tile order independently from the PP stream encoder.
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/mali-400/tile_order.h"
#include <cassert>
#include <cstdio>
#include <vector>

namespace {
// Reference distance-to-coordinate conversion, growing out from a point.
// Unlike the driver, this visits every location in the padded square.
unsigned reference(unsigned side, unsigned d) {
    unsigned x = 0, y = 0;
    for (unsigned s = 1; s < side; s *= 2, d >>= 2) {
        const unsigned rx = (d >> 1) & 1, ry = (d ^ rx) & 1;
        if (!ry) {
            const unsigned old = x;
            x = rx ? s - 1 - y : y;
            y = rx ? s - 1 - old : old;
        }
        x += rx * s;
        y += ry * s;
    }
    return x | (y << 8);
}

void check(unsigned cols, unsigned rows, unsigned cores, unsigned mask) {
    auto visible = [=](unsigned x, unsigned y) {
        if (mask == 1) return ((13 * x + 7 * y) % 17) < 3;
        if (mask == 2) return false;
        if (mask == 3) return x + 1 == cols && y + 1 == rows;
        return true;
    };
    unsigned side = 1;
    while (side < cols || side < rows) side *= 2;
    std::vector<unsigned> expected;
    for (unsigned d = 0; d < side * side; ++d) {
        const unsigned p = reference(side, d), x = p & 255, y = p >> 8;
        if (x < cols && y < rows && visible(x, y)) expected.push_back(p);
    }
    unsigned visited = 0, sent = 0, load[2]{};
    const unsigned n = fb::mali::hilbert_tiles(cols, rows, cores,
        [&](unsigned x, unsigned y) {
            assert(x < cols && y < rows);
            ++visited;
            return visible(x, y);
        },
        [&](unsigned x, unsigned y, unsigned pp) {
            assert(pp == sent % cores);
            assert(sent < expected.size() && expected[sent] == (x | (y << 8)));
            ++load[pp];
            ++sent;
        });
    assert(visited == cols * rows && n == expected.size() && sent == n);
    assert(load[0] == (n + cores - 1) / cores && load[1] == (cores == 2 ? n / 2 : 0));
}
} // namespace

int main() {
    for (unsigned cores : {1u, 2u}) {
        for (unsigned mask = 0; mask < 4; ++mask) {
            for (unsigned w = 0; w <= 19; ++w)
                for (unsigned h = 0; h <= 19; ++h) check(w, h, cores, mask);
            check(120, 68, cores, mask);
            check(1, 255, cores, mask);
            check(256, 3, cores, mask);
            check(173, 141, cores, mask);
            check(256, 256, cores, mask);
        }
    }
    auto never = [](unsigned, unsigned) { assert(false); return true; };
    auto emit = [](unsigned, unsigned, unsigned) { assert(false); };
    assert(!fb::mali::hilbert_tiles(257, 10, 1, never, emit));
    assert(!fb::mali::hilbert_tiles(10, 257, 1, never, emit));
    assert(!fb::mali::hilbert_tiles(10, 10, 0, never, emit));
    assert(!fb::mali::hilbert_tiles(10, 10, 3, never, emit));
    std::puts("Mali-400 Hilbert tile order passed");
}
