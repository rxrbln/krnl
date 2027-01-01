// Columns of text on a terminal, the same for all that count them and all that draw them
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "copy.h"

#ifndef LIB_UNICODE_COLUMNS_H
#define LIB_UNICODE_COLUMNS_H

#include "graphemes.h"

namespace utf8 {

// Of one character by itself: 0 for combining marks and the like, 2 for the wide characters of East Asia and Emoji
constexpr uint32_t width(uint32_t c) { return c < 0x300u ? 1u : data::grapheme(c).width; }

// Of characters that come one by one. A picture of several Emoji takes two columns, all other characters those of width().
class Columns {
public:
    // The columns that the character adds; 1 with joined() makes the picture before it wide
    constexpr uint32_t feed(uint32_t c) {
        if (c < 0x80u && c - '0' >= 10u && c != '#' && c != '*') return _emoji = Emoji::No, _joined = false, _narrow = false, 1;
        const data::Grapheme& g = data::grapheme(c);
        const uint32_t widened = _narrow;
        const bool picture = (g.flags & data::kPictographic) != 0;
        if ((picture && _emoji == Emoji::Joined) || (g.flags & data::kSkinColor && _emoji == Emoji::Picture) || (c == 0xFE0Fu && _narrow)) {
            if (c != 0xFE0Fu || _emoji != Emoji::No) _emoji = Emoji::Picture;
            _joined = true, _narrow = false;
            return widened;
        }
        if (picture) _emoji = Emoji::Picture;
        else if (g.type == data::Break::ZWJ && _emoji == Emoji::Picture) _emoji = Emoji::Joined;
        else if (g.type != data::Break::EX || _emoji == Emoji::Joined) _emoji = Emoji::No;
        _joined = g.width == 0;
        if (!_joined) _narrow = g.width == 1 && g.flags & data::kEmoji && g.type != data::Break::RI;
        return g.width;
    }
    // Whether the last character belongs to what was drawn before it
    constexpr bool joined() const { return _joined; }

private:
    enum class Emoji : uint8_t { No, Picture, Joined } _emoji = Emoji::No;
    bool _joined = false, _narrow = false; // an Emoji of one column, which U+FE0F makes wide
};

constexpr size_t columns(const char* s, size_t n) {
    Columns columns;
    size_t sum = 0;
    decode(s, n, [&](uint32_t c) { sum += columns.feed(c); });
    return sum;
}

// The bytes of the first and of the last character as people see them
constexpr size_t next(const char* s, size_t n) { return next_grapheme(s, n, 0); }
constexpr size_t last(const char* s, size_t n) { return n - previous_grapheme(s, n, n); }

} // namespace utf8

#endif
