// Capital and small letters: mappings with the rules of languages, and folding for comparisons without regard to case
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "copy.h"

#ifndef LIB_UNICODE_CASE_H
#define LIB_UNICODE_CASE_H

#include "data/case.h"
#include "normalize.h"
#include "properties.h"

namespace utf8 {

enum class Language : uint8_t { Other, Turkish, Lithuanian, Greek }; // Turkish stands for Azerbaijani too

// Of a tag of BCP 47, such as tr-TR
constexpr Language language(const char* tag, size_t n) {
    char low[3]{};
    size_t i = 0;
    for (; i < n && tag[i] != '-' && tag[i] != '_'; ++i) {
        if (i == 3) return Language::Other;
        low[i] = static_cast<char>(tag[i] | 0x20);
    }
    const auto is = [&](const char* two) { return i == 2 && low[0] == two[0] && low[1] == two[1]; };
    if (is("tr") || is("az")) return Language::Turkish;
    return is("lt") ? Language::Lithuanian : is("el") ? Language::Greek : Language::Other;
}

namespace data {

constexpr const Case& letter(uint32_t c) { return kCases[CaseTable::at(c)]; }
constexpr uint32_t    moved(uint32_t c, int32_t distance) { return c + static_cast<uint32_t>(distance); }

enum Mapping : uint8_t { kUpper, kTitle, kFold };
constexpr size_t several(uint32_t c, Mapping mapping, uint32_t (&to)[3]) {
    const Case& l = letter(c);
    if (l.several) {
        size_t lo = 0, hi = sizeof(kSeveral) / sizeof(kSeveral[0]);
        while (hi - lo > 1) {
            const size_t mid = (lo + hi) / 2;
            (kSeveral[mid].c <= c ? lo : hi) = mid;
        }
        size_t n = 0;
        for (const uint16_t part : kSeveral[lo].to[mapping])
            if (part != 0) to[n++] = part;
        if (n != 0) return n;
    }
    to[0] = moved(c, mapping == kUpper ? l.upper : mapping == kTitle ? l.title : l.fold);
    return 1;
}

// Gathers what is written to a Put(bytes, count)
template <class Put> class Writer {
public:
    explicit constexpr Writer(Put& put) : _put(put) {}
    constexpr void add(uint32_t c) {
        if (_n + kMostBytes > sizeof(_b)) flush();
        _n += encode(c, _b + _n);
    }
    constexpr void add(const char* s, size_t n) {
        if (n > sizeof(_b) - _n) flush();
        if (n > sizeof(_b)) return void(_put(s, n));
        for (size_t i = 0; i < n; ++i) _b[_n++] = s[i];
    }
    // The ASCII bytes at the start with `from` to `from` + 25 moved to the other case; returns how many
    constexpr size_t ascii(const char* s, size_t n, char from) {
        if (_n == sizeof(_b)) flush();
        size_t i = 0;
        for (const size_t most = n < sizeof(_b) - _n ? n : sizeof(_b) - _n; i < most && !(static_cast<uint8_t>(s[i]) & 0x80u); ++i)
            _b[_n + i] = static_cast<char>(s[i] ^ (static_cast<uint8_t>(s[i] - from) < 26u ? 0x20 : 0));
        _n += i;
        return i;
    }
    constexpr void flush() {
        if (_n != 0) _put(static_cast<const char*>(_b), _n);
        _n = 0;
    }

private:
    Put&   _put;
    char   _b[128]{};
    size_t _n = 0;
};

// Whether the closest character before `s + at`, or behind it, that is not Case_Ignorable is Cased
constexpr bool cased_before(const char* s, size_t at) {
    while (at != 0) {
        const char *const end = s + at, *p = s + (at = last_start(s, at));
        const uint32_t c = take_wtf(p, end);
        if (!has(c, Property::Case_Ignorable)) return has(c, Property::Cased);
    }
    return false;
}
constexpr bool cased_behind(const char* p, const char* end) {
    while (p < end) {
        const uint32_t c = take_wtf(p, end);
        if (!has(c, Property::Case_Ignorable)) return has(c, Property::Cased);
    }
    return false;
}

// Table 3-17 of the Unicode standard. The marks that count: not those of class 0 and 230 on the way
constexpr uint32_t base_before(const char* s, size_t at) { // 0 without one
    while (at != 0) {
        const char *const end = s + at, *p = s + (at = last_start(s, at));
        const uint32_t c = take_wtf(p, end);
        const uint8_t k = mark(c).combining_class;
        if (k == 0) return c;
        if (k == 230) return 0;
    }
    return 0;
}
constexpr uint32_t above_behind(const char* p, const char* end) { // the first mark of class 230, 0 without one
    while (p < end) {
        const uint32_t c = take_wtf(p, end);
        const uint8_t k = mark(c).combining_class;
        if (k == 230) return c;
        if (k == 0) return 0;
    }
    return 0;
}

// Capitals without accents, but with the dialytika that keeps vowels apart, as ICU makes them
class GreekUpper {
public:
    // Takes a letter with the marks behind it, up to `p`; false if it is no Greek one
    template <class Out> constexpr bool take(uint32_t c, const char*& p, const char* end, Out& out) {
        uint8_t now = 0;
        uint32_t base = 0;
        if ((c - 0x370u < 0x90u || c - 0x1F00u < 0x100u || c == 0x2126u) && category(c) <= Category::Lo && script(c) == Script::Greek) {
            decompose(c, false, [&](uint32_t part) {
                if (base == 0) base = moved(part, letter(part).upper);
                else now = static_cast<uint8_t>(now | (part == 0x308u ? kDialytika : diacritic(part)));
            });
        }
        const bool cased = has(c, Property::Case_Ignorable) ? _cased : has(c, Property::Cased), after = _cased;
        const uint8_t vowel = _vowel;
        _cased = cased, _vowel = 0;
        if (base == 0) return false;
        const bool is_vowel = base == 0x391u || base == 0x395u || base == 0x397u || base == 0x399u || base == 0x39Fu || base == 0x3A5u || base == 0x3A9u;
        if (vowel != 0 && (base == 0x399u || base == 0x3A5u)) now = static_cast<uint8_t>(now | (vowel & kAccent ? kDialytika : kMarkDialytika));
        size_t iotas = now & kIota ? 1 : 0;
        const bool whole = (now & kAccent) != 0;
        for (const char* q = p; q < end; p = q) {
            const uint8_t more = diacritic(take_wtf(q, end));
            if (more == 0) break;
            now = static_cast<uint8_t>(now | more), iotas += (more & kIota) != 0;
        }
        if (is_vowel && now & kAccent && !(now & kDialytika)) _vowel = whole ? kAccent : kOther;
        bool tonos = false;
        if (base == 0x397u && now & kAccent && iotas == 0 && !after && !cased_behind(p, end)) { // the word for "or"
            if (whole) base = 0x389u;
            else tonos = true;
        } else if (now & kDialytika && (base == 0x399u || base == 0x3A5u)) {
            base = base == 0x399u ? 0x3AAu : 0x3ABu, now = 0;
        }
        out.add(base);
        if (now & (kDialytika | kMarkDialytika)) out.add(0x308u);
        if (tonos) out.add(0x301u);
        for (; iotas > 0; --iotas) out.add(0x399u);
        return true;
    }

private:
    static constexpr uint8_t kAccent = 1, kDialytika = 2, kMarkDialytika = 4, kIota = 8, kOther = 16;
    static constexpr uint8_t diacritic(uint32_t c) {
        switch (c) {
        case 0x300: case 0x301: case 0x302: case 0x303: case 0x311: case 0x342: return kAccent;
        case 0x308: return kMarkDialytika;
        case 0x344: return kMarkDialytika | kAccent;
        case 0x345: return kIota;
        case 0x304: case 0x306: case 0x313: case 0x314: case 0x343: return kOther;
        default: return 0;
        }
    }
    bool    _cased = false; // the last one that is not Case_Ignorable
    uint8_t _vowel = 0;     // the last one was a vowel that has lost its accent
};

} // namespace data

// One character for one
constexpr uint32_t simple_upper(uint32_t c) { return data::moved(c, data::letter(c).upper); }
constexpr uint32_t simple_lower(uint32_t c) { return data::moved(c, data::letter(c).lower); }
constexpr uint32_t simple_title(uint32_t c) { return data::moved(c, data::letter(c).title); }
constexpr uint32_t simple_fold(uint32_t c) { return data::moved(c, data::letter(c).fold); }

// Calls put(c, simple_fold(c)) for all that differ
template <class Put> constexpr void each_fold(Put&& put) {
    data::CaseTable::runs([&](uint32_t first, uint32_t last, size_t kind) {
        const int32_t distance = data::kCases[kind].fold;
        for (uint32_t c = first; distance != 0 && c <= last; ++c) put(c, data::moved(c, distance));
    });
}

// One character for up to three, without what depends on language and place; returns how many
constexpr size_t full_upper(uint32_t c, uint32_t (&to)[3]) { return data::several(c, data::kUpper, to); }
constexpr size_t full_title(uint32_t c, uint32_t (&to)[3]) { return data::several(c, data::kTitle, to); }
constexpr size_t full_fold(uint32_t c, uint32_t (&to)[3]) { return data::several(c, data::kFold, to); }
constexpr size_t full_lower(uint32_t c, uint32_t (&to)[3]) {
    to[0] = simple_lower(c), to[1] = 0x307;
    return c == 0x130u ? 2 : 1;
}

// Whole texts, as put(bytes, count). Halves and what is not valid pass as they are.
template <class Put> constexpr void upper(const char* s, size_t n, Put&& put, Language language = Language::Other) {
    data::Writer out(put);
    data::GreekUpper greek;
    const char *p = s, *const end = s + n;
    while (p < end) {
        if (language == Language::Other && !(static_cast<uint8_t>(*p) & 0x80u)) {
            p += out.ascii(p, static_cast<size_t>(end - p), 'a');
            continue;
        }
        const char* const from = p;
        const uint32_t c = take_wtf(p, end);
        uint32_t to[3]{};
        if (language == Language::Greek && greek.take(c, p, end, out)) continue;
        if (c == kInvalid) out.add(from, static_cast<size_t>(p - from));
        else if (language == Language::Turkish && c == 'i') out.add(0x130u);
        else if (language == Language::Lithuanian && c == 0x307u && has(data::base_before(s, static_cast<size_t>(from - s)), Property::Soft_Dotted)) continue;
        else for (size_t i = 0, count = full_upper(c, to); i < count; ++i) out.add(to[i]);
    }
    out.flush();
}

template <class Put> constexpr void lower(const char* s, size_t n, Put&& put, Language language = Language::Other) {
    data::Writer out(put);
    const bool plain = language != Language::Turkish && language != Language::Lithuanian;
    const char *p = s, *const end = s + n;
    while (p < end) {
        if (plain && !(static_cast<uint8_t>(*p) & 0x80u)) {
            p += out.ascii(p, static_cast<size_t>(end - p), 'A');
            continue;
        }
        const char* const from = p;
        const size_t at = static_cast<size_t>(from - s);
        const uint32_t c = take_wtf(p, end);
        if (c == kInvalid) {
            out.add(from, static_cast<size_t>(p - from));
        } else if (c == 0x3A3u) {
            out.add(data::cased_before(s, at) && !data::cased_behind(p, end) ? 0x3C2u : 0x3C3u);
        } else if (language == Language::Turkish && (c == 'I' || c == 0x130u || c == 0x307u)) {
            if (c == 0x130u) out.add('i');
            else if (c == 'I') out.add(data::above_behind(p, end) == 0x307u ? 'i' : 0x131u);
            else if (data::base_before(s, at) != 'I') out.add(c);
        } else if (language == Language::Lithuanian && (c == 0xCCu || c == 0xCDu || c == 0x128u)) {
            out.add('i'), out.add(0x307u), out.add(c == 0xCCu ? 0x300u : c == 0xCDu ? 0x301u : 0x303u);
        } else {
            uint32_t to[3]{};
            for (size_t i = 0, count = full_lower(c, to); i < count; ++i) out.add(to[i]);
            if (language == Language::Lithuanian && (c == 'I' || c == 'J' || c == 0x12Eu) && data::above_behind(p, end) != 0) out.add(0x307u);
        }
    }
    out.flush();
}

// For comparisons without regard to case: the same letters give the same bytes
template <class Put> constexpr void fold(const char* s, size_t n, Put&& put) {
    data::Writer out(put);
    const char *p = s, *const end = s + n;
    while (p < end) {
        if (!(static_cast<uint8_t>(*p) & 0x80u)) {
            p += out.ascii(p, static_cast<size_t>(end - p), 'A');
            continue;
        }
        const char* const from = p;
        const uint32_t c = take_wtf(p, end);
        uint32_t to[3]{};
        if (c == kInvalid) out.add(from, static_cast<size_t>(p - from));
        else for (size_t i = 0, count = full_fold(c, to); i < count; ++i) out.add(to[i]);
    }
    out.flush();
}

// Whether two texts are the same but for case; what is not valid is the same as nothing else
constexpr bool same_letters(const char* a, size_t an, const char* b, size_t bn) {
    const char *const aend = a + an, *const bend = b + bn;
    uint32_t x[3]{}, y[3]{};
    size_t xi = 0, xn = 0, yi = 0, yn = 0;
    for (;; ++xi, ++yi) {
        if (xi == xn && a < aend) {
            const uint32_t c = take_wtf(a, aend);
            if (c == kInvalid) return false;
            xi = 0, xn = full_fold(c, x);
        }
        if (yi == yn && b < bend) {
            const uint32_t c = take_wtf(b, bend);
            if (c == kInvalid) return false;
            yi = 0, yn = full_fold(c, y);
        }
        if (xi == xn || yi == yn) return xi == xn && yi == yn;
        if (x[xi] != y[yi]) return false;
    }
}

} // namespace utf8

#endif
