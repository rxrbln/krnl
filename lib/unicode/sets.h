// Properties by their names, as sets of characters, for regular expressions and tools
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "copy.h"

#ifndef LIB_UNICODE_SETS_H
#define LIB_UNICODE_SETS_H

#include "data/sets.h"
#include "properties.h"

namespace utf8 {

struct Set {
    enum class Kind : uint8_t { No, Categories, Script, Extensions, Flag, Listed, Ascii } kind = Kind::No;
    uint32_t value = 0;
    explicit constexpr operator bool() const { return kind != Kind::No; }
};

namespace data {

// The place of a name in a list of names, ~0 if it is not there
constexpr size_t find_name(const char* names, size_t bytes, const char* name, size_t n) {
    size_t index = 0;
    for (size_t i = 0; i < bytes; ++i) {
        if (names[i] == 0) {
            ++index;
            continue;
        }
        size_t end = i;
        while (names[end] != 0) ++end;
        if (end - i == n && same_prefix(names + i, name, n) == n) return index;
        i = end;
    }
    return ~size_t{0};
}
template <size_t N> constexpr size_t find_name(const char (&names)[N], const char* name, size_t n) { return find_name(names, N - 1, name, n); }

constexpr size_t kFlags = 16, kStringSets = (sizeof(kSetStart) / sizeof(kSetStart[0])) - 4; // the first of the three sets for strings

// Calls put(first, last) for the ranges of a list in kSets
template <class Put> constexpr void each_listed(size_t list, Put&& put) {
    uint32_t c = 0, first = 0;
    bool in = false;
    for (size_t i = kSetStart[list]; i < kSetStart[list + 1]; in = !in) {
        uint32_t step = 0;
        for (unsigned shift = 0;; shift += 7) {
            step |= (kSets[i] & 0x7Fu) << shift;
            if (!(kSets[i++] & 0x80u)) break;
        }
        c += step;
        if (in) put(first, c - 1);
        first = c;
    }
}

} // namespace data

// Names as in the database, short and long, with exact capitals; false for none
constexpr Set category_set(const char* name, size_t n) { // of General_Category, with groups such as L and LC
    const size_t i = data::find_name(data::kCategoryNames, name, n);
    return i == ~size_t{0} ? Set{} : Set{Set::Kind::Categories, data::kCategoryMasks[i]};
}
constexpr Set script_set(const char* name, size_t n, bool extensions) {
    const size_t i = data::find_name(data::kScriptNames, name, n);
    return i == ~size_t{0} ? Set{} : Set{extensions ? Set::Kind::Extensions : Set::Kind::Script, static_cast<uint32_t>(i)};
}
// The binary properties that ECMA-262 allows, and no others; with Any, ASCII and Assigned
constexpr Set property_set(const char* name, size_t n) {
    constexpr uint32_t kUnassigned = 1u << static_cast<unsigned>(Category::Cn);
    const size_t i = data::find_name("Any\0\0ASCII\0\0Assigned\0", name, n);
    if (i != ~size_t{0}) return i == 1 ? Set{Set::Kind::Ascii, 0} : Set{Set::Kind::Categories, i == 0 ? ~0u : ~kUnassigned};
    const size_t k = data::find_name(data::kPropertyNames, name, n);
    if (k == ~size_t{0}) return {};
    return k < data::kFlags ? Set{Set::Kind::Flag, static_cast<uint32_t>(k)} : Set{Set::Kind::Listed, static_cast<uint32_t>(k - data::kFlags)};
}

// Calls put(first, last) for the ranges of the set, in order, with others between them
template <class Put> constexpr void each(Set set, Put&& put) {
    uint32_t first = 0, last = ~0u;
    const auto add = [&](uint32_t a, uint32_t b) {
        if (last != ~0u && a == last + 1) return void(last = b);
        if (last != ~0u) put(first, last);
        first = a, last = b;
    };
    switch (set.kind) {
    case Set::Kind::No: return;
    case Set::Kind::Ascii: return put(0u, 0x7Fu);
    case Set::Kind::Listed: return data::each_listed(set.value, put);
    case Set::Kind::Categories:
        data::CharacterTable::runs([&](uint32_t a, uint32_t b, size_t v) {
            if (set.value >> static_cast<unsigned>(data::kCharacters[v].category) & 1u) add(a, b);
        });
        break;
    case Set::Kind::Flag:
        data::CharacterTable::runs([&](uint32_t a, uint32_t b, size_t v) {
            if (data::kCharacters[v].flags >> set.value & 1u) add(a, b);
        });
        break;
    case Set::Kind::Script:
        data::ScriptTable::runs([&](uint32_t a, uint32_t b, size_t v) {
            if (v == set.value) add(a, b);
        });
        break;
    case Set::Kind::Extensions: {
        const data::Extension *e = data::kExtensions, *const end = e + sizeof(data::kExtensions) / sizeof(data::kExtensions[0]);
        uint32_t done = 0; // characters before it are decided
        data::ScriptTable::runs([&](uint32_t a, uint32_t b, size_t v) {
            for (a = a < done ? done : a; a <= b; a = done) {
                while (e != end && e->first + e->count <= a) ++e;
                const bool extended = e != end && e->first <= a;
                done = extended ? e->first + e->count : e != end && e->first <= b ? e->first : b + 1;
                if (extended ? data::lists(*e, static_cast<Script>(set.value)) : v == set.value) add(a, done - 1);
            }
        });
        break;
    }
    }
    if (last != ~0u) put(first, last);
}

constexpr bool contains(Set set, uint32_t c) {
    switch (set.kind) {
    case Set::Kind::No: return false;
    case Set::Kind::Ascii: return c < 0x80u;
    case Set::Kind::Categories: return (set.value >> static_cast<unsigned>(category(c)) & 1u) != 0;
    case Set::Kind::Flag: return has(c, static_cast<Property>(set.value));
    case Set::Kind::Script: return script(c) == static_cast<Script>(set.value);
    case Set::Kind::Extensions: return in_script(c, static_cast<Script>(set.value));
    case Set::Kind::Listed: break;
    }
    bool in = false;
    data::each_listed(set.value, [&](uint32_t a, uint32_t b) { in = in || (c >= a && c <= b); });
    return in;
}

// Properties of strings, such as RGI_Emoji: calls put(characters, count) for each, those of one character too; false for no such name
template <class Put> constexpr bool each_string(const char* name, size_t n, Put&& put) {
    constexpr const char kNames[] = "Basic_Emoji\0\0RGI_Emoji_Modifier_Sequence\0\0RGI_Emoji\0";
    const size_t k = data::find_name(kNames, name, n), list = data::find_name(data::kSequenceNames, name, n);
    if (k == ~size_t{0} && list == ~size_t{0}) return false;
    uint32_t s[16]{};
    const auto chars = [&](size_t set, uint32_t from, uint32_t to) { // each with none or one of from..to behind it
        data::each_listed(data::kStringSets + set, [&](uint32_t a, uint32_t b) {
            for (uint32_t c = a; c <= b; ++c)
                for (uint32_t d = from; d <= to; ++d) s[0] = c, s[1] = d, put(static_cast<const uint32_t*>(s), size_t{d != 0 ? 2u : 1u});
        });
    };
    if (k == 0 || k == 2) chars(0, 0, 0), chars(1, 0xFE0F, 0xFE0F);
    if (k == 1 || k == 2) chars(2, 0x1F3FB, 0x1F3FF);
    for (size_t l = 0; l + 1 < sizeof(data::kSequenceStart) / sizeof(data::kSequenceStart[0]); ++l) {
        if (k != 2 && l != list) continue;
        for (size_t i = data::kSequenceStart[l]; i < data::kSequenceStart[l + 1];) {
            size_t count = data::kSequences[i] >> 4;
            for (size_t more = data::kSequences[i++] & 15u; more > 0; --more) s[count++] = data::kSequenceAlphabet[data::kSequences[i++]];
            put(static_cast<const uint32_t*>(s), count);
        }
    }
    return true;
}

} // namespace utf8

#endif
