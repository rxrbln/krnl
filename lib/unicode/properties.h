// Properties of single characters, from the Unicode character database
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "copy.h"

#ifndef LIB_UNICODE_PROPERTIES_H
#define LIB_UNICODE_PROPERTIES_H

#include "data/bidi.h"
#include "data/characters.h"
#include "data/normalization.h"
#include "data/scripts.h"
#include "data/version.h"

// What is no character has the properties of U+FFFD. Each function brings only its own table into a program.
namespace utf8 {

constexpr Category category(uint32_t c) { return data::kCharacters[data::CharacterTable::at(c)].category; }
constexpr bool     has(uint32_t c, Property p) { return (data::kCharacters[data::CharacterTable::at(c)].flags >> static_cast<unsigned>(p) & 1u) != 0; }
constexpr Script   script(uint32_t c) { return static_cast<Script>(data::ScriptTable::at(c)); }
constexpr uint8_t  combining_class(uint32_t c) { return c < 0x300u ? uint8_t{0} : data::kMarks[data::MarkTable::at(c)].combining_class; }
constexpr Bidi     bidi(uint32_t c) { return data::kDirections[data::DirectionTable::at(c)].bidi; }
constexpr Join     joining(uint32_t c) { return data::kDirections[data::DirectionTable::at(c)].join; }

constexpr bool is_mark(uint32_t c) {
    const Category k = category(c);
    return k == Category::Mn || k == Category::Mc || k == Category::Me;
}

namespace data {

constexpr bool lists(const Extension& e, utf8::Script s) {
    for (size_t i = kExtensionStart[e.list]; i < kExtensionStart[e.list + 1]; ++i)
        if (kExtensionScripts[i] == static_cast<uint8_t>(s)) return true;
    return false;
}

} // namespace data

// Whether the script is one of the character's Script_Extensions
constexpr bool in_script(uint32_t c, Script s) {
    size_t lo = 0, hi = sizeof(data::kExtensions) / sizeof(data::kExtensions[0]);
    while (lo < hi) {
        const size_t mid = (lo + hi) / 2;
        const data::Extension& e = data::kExtensions[mid];
        if (c < e.first) hi = mid;
        else if (c - e.first >= e.count) lo = mid + 1;
        else return data::lists(e, s);
    }
    return script(c) == s;
}

// The character with the mirrored picture, or c if there is none
constexpr uint32_t mirrored(uint32_t c) {
    size_t lo = 0, hi = sizeof(data::kMirrored) / sizeof(data::kMirrored[0]) / 2;
    while (lo < hi) {
        const size_t mid = (lo + hi) / 2;
        if (data::kMirrored[mid * 2] == c) return data::kMirrored[mid * 2 + 1];
        if (data::kMirrored[mid * 2] < c) lo = mid + 1;
        else hi = mid;
    }
    return c;
}

// Bidi_Paired_Bracket_Type: the brackets by category that have a mirrored partner, which is the one that they wait for
enum class Bracket : uint8_t { None, Open, Close };
constexpr Bracket bracket(uint32_t c) {
    const Category k = category(c);
    return (k != Category::Ps && k != Category::Pe) || bidi(c) != Bidi::ON || mirrored(c) == c ? Bracket::None : k == Category::Ps ? Bracket::Open : Bracket::Close;
}
// Two that are the same by their decompositions have the same number
constexpr uint32_t bracket_key(uint32_t c) { return c == 0x2329u ? 0x3008u : c == 0x232Au ? 0x3009u : c; }

} // namespace utf8

#endif
