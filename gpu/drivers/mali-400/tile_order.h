// Hilbert traversal of Mali-400 PP tile streams
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <stdint.h>

namespace fb::mali {
namespace hilbert {
// The four orientations are compositions of two reflections: exchange
// the axes (bit 0) and reverse both (bit 1). Enter the first quadrant
// across the diagonal and leave the last across the opposite diagonal.
struct Point {
    uint8_t x, y;
};

struct Order {
    Point child[4][4]{};
    Point leaf[4][16]{};

    static constexpr unsigned turn(unsigned q) { return q == 0 ? 1 : q == 3 ? 3 : 0; }

    constexpr Order() {
        for (unsigned dir = 0; dir < 4; ++dir) {
            for (unsigned q = 0; q < 4; ++q) {
                unsigned x = q >> 1, y = (q ^ x) & 1;
                if (dir & 2) x ^= 1, y ^= 1;
                child[dir][q] = (dir & 1) ? Point{uint8_t(y), uint8_t(x)} : Point{uint8_t(x), uint8_t(y)};
            }
        }
        for (unsigned dir = 0; dir < 4; ++dir) {
            for (unsigned i = 0; i < 16; ++i) {
                const unsigned q = i >> 2;
                const auto a = child[dir][q], b = child[dir ^ turn(q)][i & 3];
                leaf[dir][i] = {uint8_t(2 * a.x + b.x), uint8_t(2 * a.y + b.y)};
            }
        }
    }
};
inline constexpr Order order{};
} // namespace hilbert

// Walk the smallest enclosing power-of-two square. Reject whole quadrants
// outside the rectangle and use precomputed 4x4 leaves to avoid computing
// a Hilbert index per tile. Only covered tiles advance the PP round robin.
template<class Covered, class Emit>
unsigned hilbert_tiles(unsigned cols, unsigned rows, unsigned cores, Covered covered, Emit emit) {
    // PP stream coordinates are eight bits each.
    if (!cols || !rows || cols > 256 || rows > 256 || !cores || cores > 2) return 0;
    unsigned side = 1;
    while (side < cols || side < rows) side *= 2;
    // At most three deferred siblings per level from 256 down to 4.
    struct Square { unsigned x, y, size, dir; };
    Square stack[1 + 3 * 6];
    stack[0] = {0, 0, side, 0};
    unsigned top = 1, count = 0;
    while (top) {
        const auto [x, y, size, dir] = stack[--top];
        if (size > 4) {
            const unsigned half = size / 2;
            for (unsigned q = 4; q--;) {
                const auto p = hilbert::order.child[dir][q];
                const unsigned u = x + half * p.x, v = y + half * p.y;
                if (u < cols && v < rows)
                    stack[top++] = {u, v, half, dir ^ hilbert::Order::turn(q)};
            }
            continue;
        }
        const auto* points = size == 2 ? hilbert::order.child[dir] : hilbert::order.leaf[dir];
        const bool full = x + size <= cols && y + size <= rows;
        for (unsigned i = 0; i < size * size; ++i) {
            const unsigned u = x + points[i].x, v = y + points[i].y;
            if ((full || (u < cols && v < rows)) && covered(u, v)) {
                emit(u, v, count & (cores - 1));
                ++count;
            }
        }
    }
    return count;
}
} // namespace fb::mali
