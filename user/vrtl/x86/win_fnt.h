// vrtl: Windows 2.x/3.x monochrome bitmap font resources
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string>
#include <vector>
#include <utility>

namespace vrtl {
struct WinFnt {
    std::string name;
    unsigned height = 0, ascent = 0, first = 0, last = 0, fallback = 0;
    bool bold = false, italic = false;
    struct Glyph {
        unsigned width = 0;
        std::vector<uint8_t> bits;
    };
    std::vector<Glyph> glyphs;

    static unsigned word(const uint8_t* p) { return p[0] | unsigned(p[1]) << 8; }
    static unsigned dword(const uint8_t* p) { return word(p) | word(p + 2) << 16; }
    bool read(const uint8_t* p, size_t n) {
        name.clear();
        glyphs.clear();
        if (n < 118 || (word(p) != 0x200 && word(p) != 0x300) || (word(p + 66) & 1)) return false;
        const unsigned size = dword(p + 2), face = dword(p + 105);
        const bool v3 = word(p) == 0x300;
        const unsigned table = v3 ? 148 : 118, step = v3 ? 6 : 4;
        height = word(p + 88);
        ascent = word(p + 74);
        bold = word(p + 83) >= 600;
        italic = p[80] != 0;
        first = p[95];
        last = p[96];
        fallback = p[97] <= last - first ? p[97] : 0;
        if (size > n || face >= size || !height || height > 256 || ascent > height ||
            first > last || table + (last - first + 1) * step > size) return false;
        for (unsigned i = face; i < size && p[i] && name.size() < 31; ++i) name += char(p[i]);
        if (name.empty()) return false;
        for (unsigned ch = first; ch <= last; ++ch) {
            const auto* entry = p + table + (ch - first) * step;
            const unsigned w = word(entry), off = v3 ? dword(entry + 2) : word(entry + 2);
            const unsigned bytes = ((w + 7) / 8) * height;
            if (w > 256 || off > size || bytes > size - off) return false;
            Glyph g;
            g.width = w;
            g.bits.assign(p + off, p + off + bytes);
            glyphs.push_back(std::move(g));
        }
        return true;
    }

    // NE FONT resources use offsets and lengths in resource alignment units.
    template<class Add> static void load(const std::vector<uint8_t>& file, Add add) {
        const auto* p = file.data();
        const size_t n = file.size();
        if (n < 64) return;
        if (word(p) != 0x5a4d) { add(p, n); return; }
        const size_t ne = dword(p + 60);
        if (ne > n - 64 || word(p + ne) != 0x454e) return;
        size_t at = ne + word(p + ne + 36);
        const size_t end = ne + word(p + ne + 38);
        if (end > n || at + 2 > end) return;
        const unsigned shift = word(p + at);
        if (shift > 16) return;
        at += 2;
        while (at + 8 <= end && word(p + at)) {
            const unsigned type = word(p + at), count = word(p + at + 2);
            at += 8;
            if (count > (end - at) / 12) return;
            for (unsigned i = 0; i < count; ++i, at += 12) {
                if (type != 0x8008) continue;
                const size_t off = word(p + at) << shift, size = word(p + at + 2) << shift;
                if (off <= n && size <= n - off) add(p + off, size);
            }
        }
    }
};
} // namespace vrtl
