// The functions of this directory that make text, for std::string. Halves and what is not valid stay unless it says otherwise
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "case.h"
#include "normalize.h"
#include "segments.h"

#include <string>
#include <string_view>
#include <vector>

namespace utf8 {

inline void append(std::string& to, uint32_t c) {
    char b[kMostBytes];
    to.append(b, encode(c, b));
}

namespace data {
struct Append { // a sink
    std::string& to;
    void operator()(const char* b, size_t n) const { to.append(b, n); }
};
} // namespace data

inline std::string to_upper(std::string_view s, Language language = Language::Other) {
    std::string out;
    out.reserve(s.size());
    upper(s.data(), s.size(), data::Append{out}, language);
    return out;
}
inline std::string to_lower(std::string_view s, Language language = Language::Other) {
    std::string out;
    out.reserve(s.size());
    lower(s.data(), s.size(), data::Append{out}, language);
    return out;
}
inline std::string capitalized(std::string_view s, Language language = Language::Other) {
    std::string out;
    out.reserve(s.size());
    capitalize(s.data(), s.size(), data::Append{out}, language);
    return out;
}
inline std::string normalized(std::string_view s, Form form = Form::C) {
    std::string out;
    out.reserve(s.size());
    normalize(form, s.data(), s.size(), data::Append{out});
    return out;
}
inline std::string folded(std::string_view s) {
    std::string out;
    out.reserve(s.size());
    fold(s.data(), s.size(), data::Append{out});
    return out;
}
// With the offset in `s` for each byte, and at last for the end
inline std::string folded(std::string_view s, std::vector<size_t>& places) {
    std::string out;
    out.reserve(s.size());
    places.clear();
    places.reserve(s.size() + 1);
    for (size_t at = 0; at < s.size();) {
        const size_t bytes = sequence(s.data() + at, s.size() - at).bytes;
        fold(s.data() + at, bytes, data::Append{out});
        places.resize(out.size(), at);
        at += bytes;
    }
    places.push_back(s.size());
    return out;
}

// U+FFFD for halves and for what is not valid
inline std::string well_formed(std::string_view s) {
    if (is_valid(s.data(), s.size())) return std::string(s);
    std::string out;
    out.reserve(s.size());
    for (const char *p = s.data(), *const end = p + s.size(); p < end;) {
        const uint32_t c = take_wtf(p, end);
        append(out, is_surrogate(c) ? kReplacement : c);
    }
    return out;
}

// Of units of UTF-16, with a half where a character is cut
inline std::string slice_units(std::string_view s, size_t from, size_t to) {
    std::string out;
    const Place first = unit_to_byte(s.data(), s.size(), from);
    between(s.data(), s.size(), first, unit_to_byte(s.data(), s.size(), to > from ? to - from : 0, first), data::Append{out});
    return out;
}

} // namespace utf8
