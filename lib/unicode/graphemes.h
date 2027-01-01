// Characters as people see them (grapheme clusters, UAX 29), and sequences of Emoji (UTS 51)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "copy.h"

#ifndef LIB_UNICODE_GRAPHEMES_H
#define LIB_UNICODE_GRAPHEMES_H

#include "data/graphemes.h"

namespace utf8 {

namespace data {
constexpr const Grapheme& grapheme(uint32_t c) { return kGraphemes[GraphemeTable::at(c)]; }
constexpr bool is_control(Break b) { return b == Break::CN || b == Break::CR || b == Break::LF; }

// Rules GB3 to GB9b, which look at two characters only: 1 for an end between them, 0 for none, -1 if other rules decide
constexpr int ends_between(Break a, Break b) {
    if (a == Break::CR && b == Break::LF) return 0;
    if (is_control(a) || is_control(b)) return 1;
    if (b == Break::EX || b == Break::ZWJ || b == Break::SM || a == Break::PP) return 0;
    if (a == Break::L && (b == Break::L || b == Break::V || b == Break::LV || b == Break::LVT)) return 0;
    if ((a == Break::LV || a == Break::V) && (b == Break::V || b == Break::T)) return 0;
    if ((a == Break::LVT || a == Break::T) && b == Break::T) return 0;
    return -1;
}
} // namespace data

// Finds the clusters of characters that come one by one
class Graphemes {
public:
    // Whether a cluster ends before the character; not for the first one
    constexpr bool feed(uint32_t c) {
        const data::Grapheme& g = data::grapheme(c);
        const int rule = _begun ? data::ends_between(_last, g.type) : 0;
        const bool pictographic = (g.flags & data::kPictographic) != 0, joined = _emoji == Emoji::Joined && pictographic;
        const bool linked = _linked && g.conjunct == data::Conjunct::Consonant;
        const bool flag = _odd && g.type == data::Break::RI;
        const bool end = rule > 0 || (rule < 0 && !joined && !linked && !flag); // GB9c, GB11 to GB13, GB999
        _emoji = pictographic ? Emoji::Picture : _emoji == Emoji::Picture && g.type == data::Break::EX ? Emoji::Picture
                 : _emoji == Emoji::Picture && g.type == data::Break::ZWJ ? Emoji::Joined : Emoji::No;
        _linked = g.conjunct == data::Conjunct::Linker || (_linked && g.conjunct == data::Conjunct::Extend);
        _odd = g.type == data::Break::RI && !(_odd && !end);
        _last = g.type, _begun = true;
        return end;
    }

private:
    enum class Emoji : uint8_t { No, Picture, Joined } _emoji = Emoji::No;
    data::Break _last = data::Break::XX;
    bool        _begun = false, _linked = false, _odd = false; // odd: the last one is the first half of a flag
};

// Offsets are of bytes, or of elements in text with one for each character. One call takes time by the clusters it goes over.

// The end of the cluster that begins at `pos`
template <class Char> constexpr size_t next_grapheme(const Char* s, size_t n, size_t pos) {
    if (pos >= n) return n;
    if (n - pos > 1 && static_cast<uint32_t>(s[pos]) - 0x20u < 0x5Fu && static_cast<uint32_t>(s[pos + 1]) < 0x80u) return pos + 1;
    Graphemes g;
    const Char *p = s + pos, *const end = s + n;
    while (p < end) {
        const Char* const from = p;
        if (g.feed(take_any(p, end))) return static_cast<size_t>(from - s);
    }
    return n;
}

namespace data {
// Whether a cluster ends before the character at `pos`, which is `b`
template <class Before> constexpr bool ends_at(size_t pos, const Grapheme& b, Before&& before) {
    const Grapheme* a = before(pos); // and moves pos to it
    const int rule = ends_between(a->type, b.type);
    if (rule >= 0) return rule > 0;
    if (b.type == Break::RI) {
        bool odd = false;
        while (a && a->type == Break::RI) odd = !odd, a = before(pos);
        return !odd;
    }
    if (b.flags & kPictographic && a->type == Break::ZWJ) {
        do a = before(pos); while (a && a->type == Break::EX && !(a->flags & kPictographic));
        return !a || !(a->flags & kPictographic);
    }
    if (b.conjunct != Conjunct::Consonant) return true;
    while (a && a->conjunct == Conjunct::Extend) a = before(pos);
    return !a || a->conjunct != Conjunct::Linker;
}
} // namespace data

// The start of the cluster that ends at `pos`, in text of any kind: back(at) moves `at`, which is not 0, to the character
// before it and returns that
template <class Back> constexpr size_t previous_grapheme(size_t pos, Back&& back) {
    const auto before = [&](size_t& at) { return at != 0 ? &data::grapheme(back(at)) : nullptr; };
    const data::Grapheme* b = before(pos);
    while (pos != 0 && !data::ends_at(pos, *b, before)) b = before(pos);
    return pos;
}
constexpr size_t previous_grapheme(const char* s, size_t n, size_t pos) {
    return previous_grapheme(pos < n ? pos : n, [s](size_t& at) {
        const char *const end = s + at, *p = s + (at = last_start(s, at));
        return take_wtf(p, end);
    });
}

// The bytes at the start that hold only whole clusters, `most` or less
constexpr size_t cut(const char* s, size_t n, size_t most) {
    if (n <= most) return n;
    size_t end = 0;
    for (size_t next = 0; (next = next_grapheme(s, n, end)) <= most;) end = next;
    return end;
}

struct EmojiSequence {
    size_t end;        // pos if there is no picture: one character is one only with Emoji_Presentation
    bool   text_style; // U+FE0E asks for text instead
};

// The sequence of UTS 51 that begins at `pos`, valid or not in RGI_Emoji
template <class Char> constexpr EmojiSequence emoji_sequence(const Char* s, size_t n, size_t pos) {
    if (pos >= n) return {n, false};
    const Char *const end = s + n, *p = s + pos, *done = p;
    const auto next = [&] { // the character at `done`, with p behind it
        p = done;
        return p < end ? take_any(p, end) : 0u;
    };
    for (bool first = true;; first = false) {
        const uint32_t c = next();
        const data::Grapheme& g = data::grapheme(c);
        if (!(g.flags & data::kEmoji)) break; // after ZWJ the sequence ends before that
        const Char* element = p;
        bool picture = (g.flags & data::kPicture) != 0 || !first;
        done = p;
        const uint32_t d = next();
        if (g.type == data::Break::RI) {
            if (d - 0x1F1E6u < 26u) element = p;
        } else if (d == 0xFE0Eu) {
            return {static_cast<size_t>(p - s), true};
        } else if (d == 0xFE0Fu) {
            element = done = p, picture = true;
            if (next() == 0x20E3u) element = p;
        } else if (data::grapheme(d).flags & data::kSkinColor) {
            element = p, picture = true;
        } else if (d - 0xE0020u < 0x5Fu) {
            uint32_t tag = d;
            while (tag - 0xE0020u < 0x5Fu) done = p, tag = next();
            if (tag == 0xE007Fu) element = p, picture = true;
        }
        done = element;
        const bool joined = next() == 0x200Du;
        const Char* const behind = p;
        if (joined && behind < end) {
            const Char* q = behind;
            if (data::grapheme(take_any(q, end)).flags & data::kEmoji) {
                done = behind;
                continue;
            }
        }
        return {picture ? static_cast<size_t>(element - s) : pos, false};
    }
    return {pos, false};
}

} // namespace utf8

#endif
