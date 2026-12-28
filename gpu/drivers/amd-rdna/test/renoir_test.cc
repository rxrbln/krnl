// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "drivers/amd-rdna/renoir_blit.h"
#include <cassert>
#include <cstdio>

namespace {
struct Ring {
    uint32_t words[16384]{};
    unsigned count = 0;
    void put(uint32_t v) { assert(count < 16384); words[count++] = v; }
    void address(uint64_t a) { put(static_cast<uint32_t>(a)); put(static_cast<uint32_t>(a >> 32)); }
};
}

int main() {
    using fb::Area;
    fb::rdna::renoir::Blit op;
    constexpr uint64_t mc = 0xf400000000ull;
    const Area a{0, 64, 2, 1}, b{512, 80, 1, 1};
    Ring ring;
    assert(op.plan(1024, a, nullptr, 11, 5, 4, 0xdeadbeef));
    op.emit(ring, mc);
    assert(ring.count == 25 && ring.words[0] == 0x8000000b && ring.words[1] == 72 &&
           ring.words[2] == 0xf4 && ring.words[3] == 0xdeadbeef && ring.words[4] == 43);
    assert(op.plan(1024, b, &a, 11, 5, 4, 0) && !op.overlap);
    ring.count = 0;
    op.emit(ring, mc);
    assert(ring.count == 35 && ring.words[0] == 1 && ring.words[1] == 43 &&
           ring.words[3] == 72 && ring.words[5] == 596 && ring.words[10] == 136 && ring.words[12] == 676);
    assert(op.plan(256, {0, 64}, nullptr, 64, 4, 1, 0x52) && op.color == 0x52525252 && op.rows == 1);
    assert(op.plan(256, {0, 64}, nullptr, 32, 4, 2, 0x2345) && op.color == 0x23452345);
    assert(!op.plan(255, {0, 64}, nullptr, 32, 4, 2, 0));
    assert(!op.plan(256, {0, 64}, nullptr, 17, 1, 4, 0));
    assert(!op.plan(256, {2, 64}, nullptr, 4, 1, 4, 0));
    assert(!op.plan(256, {0, 64}, nullptr, 3, 1, 1, 0));
    assert(!op.plan(256, {0, 64}, nullptr, 1, 0, 4, 0));
    assert(!op.plan(256, {UINT64_MAX - 3, 64}, nullptr, 4, 1, 4, 0));
    assert(!op.plan(256, {0, 64, 0, UINT32_MAX}, nullptr, 4, 1, 4, 0));
    const Area top{0, 7680}, bottom{0, 7680, 0, 16};
    constexpr uint32_t chunk = 4u << 20;
    assert(op.plan(8294400, top, nullptr, 1920, 1080, 4, 42));
    ring.count = 0;
    op.emit(ring, mc);
    assert(ring.count == 10 && ring.words[4] == chunk - 1 && ring.words[6] == chunk &&
           ring.words[8] == 42 && ring.words[9] == 8294400 - chunk - 1);
    const Area packed{0, 8192};
    assert(op.plan(32u << 20, {16u << 20, 8192}, &packed, 2048, 1024, 4, 0));
    ring.count = 0;
    op.emit(ring, mc);
    assert(ring.count == 14 && ring.words[8] == chunk - 1 && ring.words[10] == chunk &&
           ring.words[12] == (16u << 20) + chunk);
    assert(op.plan(8294400, top, &bottom, 1920, 1064, 4, 0) && op.overlap);
    assert(op.plan(8294400, bottom, &top, 1920, 1064, 4, 0) && op.overlap);
    assert(!op.plan(8294399, top, &bottom, 1920, 1064, 4, 0));
    assert(op.plan(64u << 20, {32u << 20, 8192}, &top, 1920, 2160, 4, 0));
    ring.count = 0;
    op.emit(ring, mc);
    assert(ring.count + 11 < 16384);
    assert(!op.plan(64u << 20, top, nullptr, 1, 2161, 4, 0));
    std::puts("Renoir SDMA packets and rectangle bounds passed");
}
