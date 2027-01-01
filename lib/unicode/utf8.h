// UTF-8 text: characters, checks, UTF-16, and the halves of surrogate pairs that JavaScript allows (WTF-8)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "copy.h"

#ifndef LIB_UNICODE_UTF8_H
#define LIB_UNICODE_UTF8_H

#include <stddef.h>
#include <stdint.h>

// C++17 without allocation and libc. The files of this directory include only each other, by relative path; rivr has a copy.
// Text is bytes and their count; (nullptr, 0) is an empty text. Offsets beyond the end mean the end, nothing reads there.
// Text that is not valid is cut as the Encoding Standard does: one kInvalid for the longest start of a character.
namespace utf8 {

constexpr uint32_t kInvalid     = ~0u;    // bytes or units that are no character
constexpr uint32_t kReplacement = 0xFFFD; // written for them
constexpr size_t   kMostBytes   = 4;      // of a character

constexpr bool is_tail(char c) { return (static_cast<uint8_t>(c) & 0xC0u) == 0x80u; }
constexpr bool is_control(uint32_t c) { return c < 0x20u || (c >= 0x7Fu && c < 0xA0u); }

// Writes up to kMostBytes, and returns how many.
constexpr size_t encode(uint32_t c, char* out) {
    if (c > 0x10FFFFu) c = kReplacement;
    if (c < 0x80u) return out[0] = static_cast<char>(c), 1;
    const size_t tail = c < 0x800u ? 1 : c < 0x10000u ? 2 : 3;
    out[0] = static_cast<char>((0xF80u >> tail & 0xFFu) | c >> (6 * tail));
    for (size_t i = 1; i <= tail; ++i) out[i] = static_cast<char>(0x80u | (c >> (6 * (tail - i)) & 0x3Fu));
    return tail + 1;
}

// Makes characters of bytes that come one by one. The rule for what is valid is only here.
class Decoder {
public:
    // Calls put(character), with kInvalid for bytes that are not valid.
    template <class Put> constexpr void feed(char byte, Put&& put) {
        const uint32_t b = static_cast<uint8_t>(byte);
        if (_left != 0) {
            if (fits(byte)) {
                _char = _char << 6 | (b & 0x3Fu), _least = 0x80, _most = 0xBF;
                if (--_left == 0) put(_char);
                return;
            }
            flush(put);
        }
        if (b < 0x80u) return put(b);
        if (b < 0xC2u || b > 0xF4u) return put(kInvalid);
        _left = b >= 0xF0u ? 3 : b >= 0xE0u ? 2 : 1;
        _char = b & (0x3Fu >> _left);
        _least = b == 0xE0u ? 0xA0 : b == 0xF0u ? 0x90 : 0x80; // not longer than needed
        _most = b == 0xEDu ? 0x9F : b == 0xF4u ? 0x8F : 0xBF;  // no surrogates, nothing above 10FFFF
    }
    // At the end of the text
    template <class Put> constexpr void flush(Put&& put) {
        if (_left != 0) _left = 0, put(kInvalid);
    }
    constexpr bool pending() const { return _left != 0; }
    // Whether the byte continues the pending character
    constexpr bool fits(char byte) const { return static_cast<uint8_t>(byte) >= _least && static_cast<uint8_t>(byte) <= _most; }

private:
    uint32_t _char = 0;
    uint8_t  _left = 0, _least = 0, _most = 0; // bytes to come, and the range of the next one
};

// The first character: no bytes only if there is no text
struct Sequence {
    uint32_t c;     // or kInvalid
    uint8_t  bytes;
    bool     cut;   // the text ends within a character that could still become valid
};
constexpr Sequence sequence(const char* s, size_t n) {
    Decoder d;
    uint32_t c = kInvalid;
    uint8_t i = 0;
    while (i < n) {
        if (d.pending() && !d.fits(s[i])) return {kInvalid, i, false};
        d.feed(s[i++], [&](uint32_t got) { c = got; });
        if (!d.pending()) return {c, i, false};
    }
    return {kInvalid, i, i != 0};
}

constexpr uint32_t take_long(const char*& p, const char* end) {
    if (end - p >= 3) { // the common ones, Decoder judges all others
        const uint32_t a = static_cast<uint8_t>(p[0]), b = static_cast<uint8_t>(p[1]) ^ 0x80u, c = static_cast<uint8_t>(p[2]) ^ 0x80u;
        if (a >= 0xC2u && a < 0xE0u && b < 0x40u) {
            p += 2;
            return (a & 0x1Fu) << 6 | b;
        }
        if (a > 0xE0u && a < 0xF0u && a != 0xEDu && (b | c) < 0x40u) {
            p += 3;
            return (a & 0xFu) << 12 | b << 6 | c;
        }
        if (a == 0xF0u && b >= 0x10u && (b | c) < 0x40u && end - p >= 4 && is_tail(p[3])) {
            p += 4;
            return b << 12 | c << 6 | (static_cast<uint8_t>(p[-1]) & 0x3Fu);
        }
    }
    const Sequence q = sequence(p, static_cast<size_t>(end - p));
    p += q.bytes;
    return q.c;
}
// Takes the first character off the text; kInvalid if it is none, and at the end, where p stays.
constexpr uint32_t take(const char*& p, const char* end) {
    return p < end && static_cast<uint8_t>(*p) < 0x80u ? static_cast<uint8_t>(*p++) : take_long(p, end);
}

template <class Put> constexpr void decode(const char* s, size_t n, Put&& put) {
    for (const char *p = s, *const end = s + n; p < end;) put(take(p, end));
}

// Passes text on that a terminal can show, as put(bytes, count) for each character, with "?" for control characters and what is not valid.
template <class Put> constexpr void printable(const char* s, size_t n, Put&& put) {
    decode(s, n, [&](uint32_t c) {
        char b[kMostBytes]{};
        const size_t bytes = encode(c == kInvalid || is_control(c) ? '?' : c, b);
        put(static_cast<const char*>(b), bytes);
    });
}

// Passes the text on as units of UTF-16; false if it is not valid.
template <class Put> constexpr bool to_utf16(const char* s, size_t n, Put&& put) {
    bool valid = true;
    decode(s, n, [&](uint32_t c) {
        if (c == kInvalid) valid = false;
        else if (c < 0x10000u) put(static_cast<uint16_t>(c));
        else put(static_cast<uint16_t>(0xD800u + ((c - 0x10000u) >> 10))), put(static_cast<uint16_t>(0xDC00u + (c & 0x3FFu)));
    });
    return valid;
}

// Calls put(character) for n units of UTF-16, which at(index) returns.
template <class At, class Put> constexpr void from_utf16(size_t n, At&& at, Put&& put) {
    for (size_t i = 0; i < n; ++i) {
        const uint32_t c = at(i), low = (c & 0xFC00u) == 0xD800u && i + 1 < n ? at(i + 1) : 0u;
        if ((low & 0xFC00u) == 0xDC00u) put(0x10000u + ((c & 0x3FFu) << 10) + (low & 0x3FFu)), ++i;
        else put((c & 0xF800u) == 0xD800u ? kInvalid : c);
    }
}

// --- Checks and order ---

constexpr bool is_surrogate(uint32_t c) { return (c & 0xFFFFF800u) == 0xD800u; }

// Eight bytes, in an order that is the same within a program
constexpr uint64_t eight(const char* s) {
    uint64_t w = 0;
    if (__builtin_is_constant_evaluated()) for (int i = 0; i < 8; ++i) w = w << 8 | static_cast<uint8_t>(s[i]);
    else __builtin_memcpy(&w, s, 8);
    return w;
}

// The bytes at the start that are ASCII
constexpr size_t ascii_prefix(const char* s, size_t n) {
    size_t i = 0;
    while (n - i >= 8 && !(eight(s + i) & 0x8080808080808080u)) i += 8;
    while (i < n && !(static_cast<uint8_t>(s[i]) & 0x80u)) ++i;
    return i;
}

// The bytes at the start that are valid and end with a character
constexpr size_t valid_prefix(const char* s, size_t n) {
    for (size_t i = 0; i < n;) {
        if (!(static_cast<uint8_t>(s[i]) & 0x80u)) {
            i += ascii_prefix(s + i, n - i);
            continue;
        }
        const Sequence q = sequence(s + i, n - i);
        if (q.c == kInvalid) return i;
        i += q.bytes;
    }
    return n;
}
constexpr bool is_valid(const char* s, size_t n) { return valid_prefix(s, n) == n; }

// The bytes at the start that are the same in both
constexpr size_t same_prefix(const char* a, const char* b, size_t n) {
    size_t i = 0;
    while (n - i >= 8 && eight(a + i) == eight(b + i)) i += 8;
    while (i < n && a[i] == b[i]) ++i;
    return i;
}

// By characters, which is the order of the bytes: below, equal to or above 0
constexpr int compare(const char* a, size_t an, const char* b, size_t bn) {
    const size_t least = an < bn ? an : bn, i = same_prefix(a, b, least);
    if (i < least) return static_cast<uint8_t>(a[i]) < static_cast<uint8_t>(b[i]) ? -1 : 1;
    return an < bn ? -1 : an > bn;
}

// --- WTF-8: a half that stands alone has three bytes, and is a character here ---

// Whether the text begins with a half: of the second kind (DC00 to DFFF) or of the first (D800 to DBFF)
constexpr bool is_half(const char* s, size_t n, bool second) {
    return n >= 3 && s[0] == '\xED' && (static_cast<uint8_t>(s[1]) & 0xF0u) == (second ? 0xB0u : 0xA0u) && is_tail(s[2]);
}

constexpr uint32_t take_wtf(const char*& p, const char* end) {
    if (p < end && static_cast<uint8_t>(*p) < 0x80u) return static_cast<uint8_t>(*p++);
    const size_t n = static_cast<size_t>(end - p);
    if (!is_half(p, n, false) && !is_half(p, n, true)) return take(p, end);
    const uint32_t c = 0xD000u | (static_cast<uint8_t>(p[1]) & 0x3Fu) << 6 | (static_cast<uint8_t>(p[2]) & 0x3Fu);
    p += 3;
    return c;
}

// Calls put(character) as text is shown: two halves that met are one character, a half alone and what is not valid are U+FFFD
template <class Put> constexpr void decode_shown(const char* s, size_t n, Put&& put) {
    for (const char *p = s, *const end = s + n; p < end;) {
        const uint32_t c = take_wtf(p, end);
        if ((c & 0xFFFFFC00u) == 0xD800u && is_half(p, static_cast<size_t>(end - p), true)) put(0x10000u + ((c & 0x3FFu) << 10) + (take_wtf(p, end) & 0x3FFu));
        else put(c == kInvalid || is_surrogate(c) ? kReplacement : c);
    }
}

// The first character of text that is not empty, of UTF-8 (WTF-8) or of one element for each character
template <class Char> constexpr uint32_t take_any(const Char*& p, const Char* end) {
    if constexpr (sizeof(Char) == 1) return take_wtf(p, end);
    else return static_cast<uint32_t>(*p++);
}

// Where the last character begins, 0 without text; cuts what is not valid as take_wtf() does from the start
constexpr size_t last_start(const char* s, size_t n) {
    for (size_t k = 1; k <= n && k <= kMostBytes; ++k) {
        if (is_tail(s[n - k])) continue;
        const char* p = s + n - k;
        take_wtf(p, s + n);
        return p == s + n ? n - k : n - 1;
    }
    return n != 0 ? n - 1 : 0;
}

// Whether one of eight bytes is ED, with which each half begins
constexpr bool has_ed(uint64_t w) {
    w ^= 0xEDEDEDEDEDEDEDEDu;
    return ((w - 0x0101010101010101u) & ~w & 0x8080808080808080u) != 0;
}

// The bytes before the first half, n if there is none
constexpr size_t find_half(const char* s, size_t n) {
    for (size_t i = 0; i < n; ++i) {
        while (n - i >= 8 && !has_ed(eight(s + i))) i += 8;
        if (i < n && s[i] == '\xED' && (is_half(s + i, n - i, false) || is_half(s + i, n - i, true))) return i;
    }
    return n;
}

// Joins halves that have met, in place, and returns the new length
constexpr size_t join_halves(char* s, size_t n) {
    size_t i = find_half(s, n), to = i;
    while (i < n) {
        if (!is_half(s + i, n - i, false) || !is_half(s + i + 3, n - i - 3, true)) {
            s[to++] = s[i++];
            continue;
        }
        const char *p = s + i, *const end = s + n;
        const uint32_t high = take_wtf(p, end), low = take_wtf(p, end);
        to += encode(0x10000u + ((high & 0x3FFu) << 10) + (low & 0x3FFu), s + to);
        i += 6;
    }
    return to;
}

// Puts U+FFFD for each half, in place; join them first
constexpr void replace_halves(char* s, size_t n) {
    for (size_t i = find_half(s, n); i < n; i += find_half(s + i, n - i)) i += encode(kReplacement, s + i);
}

// The units of UTF-16 of WTF-8 text, one by one
class Units {
public:
    static constexpr uint32_t kEnd = ~0u;
    constexpr Units(const char* s, size_t n) : _p(s), _end(s + n) {}
    constexpr uint32_t next() { // U+FFFD for what is not valid
        if (_low != 0) {
            const uint32_t low = _low;
            return _low = 0, low;
        }
        if (_p == _end) return kEnd;
        const uint32_t c = take_wtf(_p, _end);
        if (c == kInvalid) return kReplacement;
        if (c < 0x10000u) return c;
        _low = 0xDC00u | (c & 0x3FFu);
        return 0xD800u + ((c - 0x10000u) >> 10);
    }

private:
    const char *_p, *_end;
    uint32_t    _low = 0;
};

// By units of UTF-16, as JavaScript compares: characters above FFFF come before E000 to FFFF.
constexpr int compare_units(const char* a, size_t an, const char* b, size_t bn) {
    size_t i = same_prefix(a, b, an < bn ? an : bn);
    if (i == an && i == bn) return 0;
    while (i > 0 && ((i < an && is_tail(a[i])) || (i < bn && is_tail(b[i])))) --i;
    Units x(a + i, an - i), y(b + i, bn - i);
    for (;;) {
        const uint32_t u = x.next(), v = y.next();
        if (u != v) return u == Units::kEnd ? -1 : v == Units::kEnd ? 1 : u < v ? -1 : 1;
        if (u == Units::kEnd) return 0;
    }
}

// --- Offsets in units of UTF-16, of WTF-8 text ---
// In damaged text each byte but 80 to BF counts as the start of a character: offsets stay within it, but are not those of to_utf16().

struct Place {
    size_t byte = 0;    // where the character begins that has the unit
    bool   low = false; // the unit is its second half
};

constexpr size_t units(const char* s, size_t n) {
    constexpr uint64_t kOnes = 0x0101010101010101u, kEven = 0x00FF00FF00FF00FFu;
    size_t sum = 0, i = 0;
    while (n - i >= 8) {
        uint64_t sums = 0; // a byte of it takes the units of 120 bytes
        for (const size_t end = n - i > 960 ? i + 960 : n; end - i >= 8; i += 8) {
            const uint64_t w = eight(s + i), high = w >> 7;
            sums += ((~high | w >> 6) & kOnes) + (high & w >> 6 & w >> 5 & w >> 4 & kOnes);
        }
        sums = (sums & kEven) + (sums >> 8 & kEven);
        sum += static_cast<size_t>(sums * 0x0001000100010001u >> 48);
    }
    for (; i < n; ++i) sum += static_cast<size_t>(!is_tail(s[i])) + (static_cast<uint8_t>(s[i]) >= 0xF0u);
    return sum;
}

// Where the character begins that has the byte
constexpr size_t start(const char* s, size_t n, size_t byte) {
    if (byte >= n) return n;
    while (byte > 0 && is_tail(s[byte])) --byte;
    return byte;
}

// The first unit of the character that has the byte
constexpr size_t byte_to_unit(const char* s, size_t n, size_t byte) { return units(s, start(s, n, byte)); }

// Counts from `from`, which must be a place in this text or beyond its end
constexpr Place unit_to_byte(const char* s, size_t n, size_t unit, Place from = {}) {
    if (from.byte >= n || unit / 2 > n) return {n, false};
    size_t i = from.byte;
    unit += from.low;
    for (; unit >= 128 && n - i >= 64; i += 64) unit -= units(s + i, 64);
    for (; unit >= 16 && n - i >= 8; i += 8) unit -= units(s + i, 8);
    while (i < n && is_tail(s[i])) ++i; // of a character that is counted
    while (unit > 0 && i < n) {
        if (static_cast<uint8_t>(s[i]) >= 0xF0u && --unit == 0) return {i, true};
        --unit;
        do ++i; while (i < n && is_tail(s[i]));
    }
    return {i, false};
}

// Passes on what is between two places, as put(bytes, count), with a half where a character is cut; nothing if `to` is before `from`
template <class Put> constexpr void between(const char* s, size_t n, Place from, Place to, Put&& put) {
    if (from.byte >= n) return;
    if (to.byte >= n) to = {n, false};
    if (from.byte > to.byte || (from.byte == to.byte && from.low >= to.low)) return;
    const auto half = [&](size_t at, bool second) { // nothing if the character has none
        const uint32_t c = sequence(s + at, n - at).c;
        if (c < 0x10000u || c == kInvalid) return;
        char b[kMostBytes]{};
        const size_t bytes = encode(second ? 0xDC00u | (c & 0x3FFu) : 0xD800u + ((c - 0x10000u) >> 10), b);
        put(static_cast<const char*>(b), bytes);
    };
    size_t i = from.byte;
    if (from.low) {
        half(i, true);
        do ++i; while (i < to.byte && is_tail(s[i]));
    }
    if (i < to.byte) put(s + i, to.byte - i);
    if (to.low) half(to.byte, false);
}

// For many lookups in one long text. The caller keeps the text and the memory for the entries.
class UnitIndex {
public:
    static constexpr size_t kStep = 256;
    using Entry = size_t; // byte << 1 | low: an address has a bit to spare, no object is larger than PTRDIFF_MAX

    static constexpr size_t entries(size_t units) { return units / kStep + 1; }

    // `count` is units(s, n), and there is room for entries(count)
    constexpr UnitIndex(Entry* to, const char* s, size_t n, size_t count) : _s(s), _n(n), _units(count), _entries(to) {
        Place p;
        for (size_t i = 0; i < entries(count); ++i, p = unit_to_byte(s, n, kStep, p)) to[i] = p.byte << 1 | static_cast<Entry>(p.low);
    }
    constexpr size_t units() const { return _units; }
    constexpr Place to_byte(size_t unit) const {
        return unit >= _units ? Place{_n, false} : unit_to_byte(_s, _n, unit % kStep, place(unit / kStep));
    }
    constexpr size_t to_unit(size_t byte) const {
        byte = start(_s, _n, byte);
        size_t lo = 0, hi = entries(_units);
        while (hi - lo > 1) {
            const size_t mid = lo + (hi - lo) / 2;
            (place(mid).byte <= byte ? lo : hi) = mid;
        }
        const Place p = place(lo);
        return lo * kStep + utf8::units(_s + p.byte, byte - p.byte) - p.low;
    }

private:
    constexpr Place place(size_t entry) const { return {_entries[entry] >> 1, (_entries[entry] & 1) != 0}; }

    const char*  _s;
    size_t       _n, _units;
    const Entry* _entries;
};

} // namespace utf8

#endif
