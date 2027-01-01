// Normalization forms C, D, KC and KD (UAX 15)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "copy.h"

#ifndef LIB_UNICODE_NORMALIZE_H
#define LIB_UNICODE_NORMALIZE_H

#include "data/normalization.h"

namespace utf8 {

enum class Form : uint8_t { C, D, KC, KD };

namespace data {

constexpr uint32_t kHangul = 0xAC00, kLead = 0x1100, kVowel = 0x1161, kTail = 0x11A7, kVowels = 21, kTails = 28, kSyllables = 11172;

constexpr const Mark& mark(uint32_t c) { return kMarks[MarkTable::at(c)]; }

struct Bytes {
    const uint8_t* p;
    size_t         n;
};
// All the way down in UTF-8, without bytes if there is no decomposition; not for Hangul
constexpr Bytes decomposition(uint32_t c, bool compatible) {
    const size_t place = DecompositionTable::at(c);
    if (place == 0) return {nullptr, 0};
    const uint8_t* p = kDecompositions + place - 1;
    if (compatible && *p & 0x80u) p += 1 + (*p & 0x3Fu);
    else if (!compatible && !(*p & 0x40u)) return {nullptr, 0};
    return {p + 1, *p & 0x3Fu};
}

template <class T, size_t N> constexpr uint32_t find_pair(const T (&pairs)[N], uint32_t a, uint32_t b) {
    size_t lo = 0, hi = N / 3;
    while (lo < hi) {
        const size_t mid = (lo + hi) / 2;
        const T* p = pairs + mid * 3;
        if (p[0] == a && p[1] == b) return p[2];
        if (p[0] < a || (p[0] == a && p[1] < b)) lo = mid + 1;
        else hi = mid;
    }
    return 0;
}

// The characters of a text, decomposed
class Decomposed {
public:
    constexpr Decomposed(const char* p, const char* end, bool compatible) : _p(p), _end(end), _compatible(compatible) {}
    constexpr bool        done() const { return _p == _end && _more == 0 && _hangul == 0; }
    constexpr bool        between() const { return _more == 0 && _hangul == 0; } // not within a decomposition
    constexpr const char* place() const { return _p; }
    constexpr uint32_t next() {
        if (_hangul != 0) {
            const uint32_t s = _hangul - 1, tail = s % kTails;
            if (_vowel) return _vowel = false, _hangul = tail != 0 ? _hangul : 0, kVowel + s / kTails % kVowels;
            return _hangul = 0, kTail + tail;
        }
        if (_more == 0) {
            const uint32_t c = take_wtf(_p, _end);
            if (c - kHangul < kSyllables) return _hangul = c - kHangul + 1, _vowel = true, kLead + (c - kHangul) / (kVowels * kTails);
            const Bytes d = decomposition(c, _compatible);
            if (d.n == 0) return c;
            _d = d.p, _more = d.n;
        }
        uint32_t c = *_d++; // valid, so there is nothing to check
        size_t tails = c < 0x80u ? 0 : c < 0xE0u ? 1 : c < 0xF0u ? 2 : 3;
        _more -= 1 + tails;
        if (tails != 0) c &= 0x3Fu >> tails;
        for (; tails > 0; --tails) c = c << 6 | (*_d++ & 0x3Fu);
        return c;
    }

private:
    const char *   _p, *_end;
    const uint8_t* _d = nullptr;
    size_t         _more = 0;   // bytes of the decomposition
    uint32_t       _hangul = 0; // 1 + the syllable that has parts to come
    bool           _vowel = false, _compatible;
};

constexpr uint8_t not_yes(Form form) { // the checks that end a part which stays as it is
    return form == Form::C ? kNotC | kMaybeC : form == Form::D ? kNotD : form == Form::KC ? kNotKC | kMaybeKC : kNotKD;
}

} // namespace data

// The one character for two, or 0
constexpr uint32_t compose(uint32_t a, uint32_t b) {
    using namespace data;
    if (a - kLead < 19u && b - kVowel < kVowels) return kHangul + ((a - kLead) * kVowels + (b - kVowel)) * kTails;
    if (a - kHangul < kSyllables && (a - kHangul) % kTails == 0 && b - kTail - 1u < kTails - 1u) return a + (b - kTail);
    return a < 0x10000u && b < 0x10000u ? find_pair(kPairs, a, b) : find_pair(kFarPairs, a, b);
}

// Calls put(character) for each part, or for c itself
template <class Put> constexpr void decompose(uint32_t c, bool compatible, Put&& put) {
    char b[kMostBytes]{};
    data::Decomposed d(b, b + encode(c, b), compatible);
    while (!d.done()) put(d.next());
}

// The bytes at the start that are in this form whatever follows them, by the quick check
constexpr size_t normal_prefix(Form form, const char* s, size_t n) {
    const uint8_t no = data::not_yes(form);
    uint8_t last = 0;     // combining class
    const char *safe = s; // nothing before it changes, and it begins with a character that joins none before
    for (const char *p = s, *const end = s + n; p < end;) {
        if (const size_t ascii = ascii_prefix(p, static_cast<size_t>(end - p))) {
            p += ascii, safe = p - 1, last = 0;
            continue;
        }
        const char* const from = p;
        const uint32_t c = take_wtf(p, end);
        const data::Mark& m = data::mark(c);
        if (m.checks & no || (m.combining_class != 0 && m.combining_class < last)) return static_cast<size_t>(safe - s);
        if (m.combining_class == 0) safe = c == kInvalid ? p : from;
        last = m.combining_class;
    }
    return n;
}

// Passes the text on as put(bytes, count). Halves and what is not valid pass as they are. Needs no memory, and time by the
// length of the text: marks are put in order by going over them once for each combining class that they have.
template <class Put> constexpr void normalize(Form form, const char* s, size_t n, Put&& put) {
    const bool composes = form == Form::C || form == Form::KC, compatible = form == Form::KC || form == Form::KD;
    const uint8_t no = data::not_yes(form);
    const char* const end = s + n;
    const auto write = [&](uint32_t c) {
        char b[kMostBytes]{};
        const size_t bytes = encode(c, b);
        put(static_cast<const char*>(b), bytes);
    };
    for (const char* p = s; p < end;) {
        if (const size_t same = normal_prefix(form, p, static_cast<size_t>(end - p))) {
            put(p, same);
            p += same;
            if (p == end) return;
        }
        // Up to the next character that is as it should be and joins none before
        uint32_t starter = 0;
        bool have = false;
        const auto ends = [&](const data::Decomposed& d) {
            if (d.done()) return true;
            if (!d.between()) return false;
            const char* q = d.place();
            const uint32_t c = take_wtf(q, end);
            const data::Mark& m = data::mark(c);
            return c == kInvalid || (m.combining_class == 0 && !(m.checks & no));
        };
        data::Decomposed at(p, end, compatible);
        for (bool first = true; first || !ends(at); first = false) {
            data::Decomposed behind = at;
            uint32_t c = behind.next();
            const uint8_t type = data::mark(c).combining_class;
            if (type == 0) {
                const uint32_t both = have && composes ? compose(starter, c) : 0;
                if (have && both == 0) write(starter);
                starter = both != 0 ? both : c, have = true;
                at = behind;
            }
            // The marks from `at` on, in order: once to join them with the starter, once to write what is left
            uint32_t joined = starter;
            bool left = false;
            data::Decomposed next = at;
            for (int pass = 0; pass < 2; ++pass) {
                if (pass == 1) {
                    if (!left) break;
                    if (have) write(joined);
                }
                uint32_t with = starter;
                uint8_t kept = 0; // the class of the last mark that did not join
                for (uint32_t now = 0; now < 256;) {
                    uint32_t then = 256;
                    data::Decomposed d = at;
                    while (!ends(d)) {
                        next = d;
                        c = d.next();
                        const uint8_t k = data::mark(c).combining_class;
                        if (k == 0) break;
                        next = d;
                        if (k != now) {
                            if (k > now && k < then) then = k;
                            continue;
                        }
                        const uint32_t both = composes && have && kept < k ? compose(with, c) : 0;
                        if (both != 0) with = both;
                        else if (kept = k, left = true; pass == 1) write(c);
                    }
                    now = then;
                }
                joined = with;
            }
            at = next;
            starter = joined;
            if (left) have = false;
        }
        if (have) write(starter);
        p = at.place();
    }
}

constexpr bool is_normal(Form form, const char* s, size_t n) {
    size_t at = normal_prefix(form, s, n);
    if (at == n) return true;
    bool same = true;
    normalize(form, s + at, n - at, [&](const char* b, size_t bytes) {
        same = same && n - at >= bytes && same_prefix(s + at, b, bytes) == bytes;
        if (same) at += bytes;
    });
    return same && at == n;
}

} // namespace utf8

#endif
