// vrtl: Windows bitmap fonts and NE font libraries
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "x86/win_fnt.h"
#include <cassert>
#include <cstdio>
#include <cstring>

using Bytes = std::vector<uint8_t>;

static Bytes font(bool v3) {
    Bytes data(192);
    data[1] = v3 ? 3 : 2;
    data[2] = data.size();
    data[74] = 2;
    data[80] = 1;
    data[83] = 188;
    data[84] = 2;
    data[88] = 3;
    data[95] = data[96] = 'A';
    data[105] = 180;
    memcpy(data.data() + 180, "Test", 5);
    const int table = v3 ? 148 : 118;
    data[table] = 9;
    data[table + 2] = 160;
    data[160] = 0x40;
    data[161] = 0x80;
    data[165] = 0x80;
    return data;
}

int main() {
    unsigned count = 0;
    auto check = [&](const uint8_t* p, size_t n) {
        vrtl::WinFnt face;
        assert(face.read(p, n));
        assert(face.name == "Test" && face.height == 3 && face.ascent == 2);
        assert(face.bold && face.italic && face.first == 'A' && face.last == 'A');
        assert(face.glyphs.size() == 1 && face.glyphs.front().width == 9);
        assert(face.glyphs.front().bits == Bytes({0x40, 0x80, 0, 0, 0, 0x80}));
        ++count;
    };
    auto v2 = font(false), v3 = font(true);
    vrtl::WinFnt::load(v2, check);
    vrtl::WinFnt::load(v3, check);
    assert(count == 2);
    Bytes ne(640);
    memcpy(ne.data(), "MZ", 2);
    ne[60] = 64;
    memcpy(ne.data() + 64, "NE", 2);
    ne[100] = 64;
    ne[102] = 104;
    ne[128] = 4;
    ne[130] = 8;
    ne[131] = 128;
    ne[132] = 2;
    ne[138] = 16;
    ne[140] = 12;
    ne[150] = 28;
    ne[152] = 12;
    memcpy(ne.data() + 256, v2.data(), v2.size());
    memcpy(ne.data() + 448, v3.data(), v3.size());
    vrtl::WinFnt::load(ne, check);
    assert(count == 4);
    ne.resize(639);
    vrtl::WinFnt::load(ne, check);
    assert(count == 5);
    v3[152] = 1; // offset outside the resource in a 32-bit character table
    assert(!vrtl::WinFnt().read(v3.data(), v3.size()));
    v2[120] = 191;
    assert(!vrtl::WinFnt().read(v2.data(), v2.size()));
    std::puts("FNT and FON tests passed");
}
