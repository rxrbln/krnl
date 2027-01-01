// International names of hosts: the form of the network (UTS 46, as the URL Standard asks for) and the one for people
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "copy.h"

#ifndef LIB_UNICODE_HOST_H
#define LIB_UNICODE_HOST_H

#include "data/hosts.h"
#include "text.h"

#include <algorithm>

namespace utf8 {

namespace data {

using Label = std::basic_string<char32_t>;
using LabelView = std::basic_string_view<char32_t>;

constexpr bool refused(uint32_t c) {
    const Category k = category(c);
    if (k == Category::Cn || k == Category::Co || k == Category::Cs) return true;
    for (size_t i = 0; i < sizeof(kRefused) / sizeof(kRefused[0]); i += 2)
        if (c >= kRefused[i] && c <= kRefused[i + 1]) return true;
    return false;
}

// Appends what UTS 46 maps a character to that it does not refuse: NFKC_Casefold, but for those that IDNA 2008 has
inline void map_host(uint32_t c, std::string& to) {
    if (c == 0xDFu || c == 0x3C2u || c == 0x200Cu || c == 0x200Du) return append(to, c);
    if (c == 0x1E9Eu) return append(to, 0xDFu);
    if (c == 0x3002u || c == 0xFF61u) return append(to, '.');
    if (c < 0x80u) return append(to, simple_lower(c));
    if (has(c, Property::Default_Ignorable)) return;
    char b[kMostBytes];
    to += normalized(folded(normalized(folded({b, encode(c, b)}), Form::KC)), Form::KC);
}

inline bool stays_in_host(uint32_t c) {
    if (refused(c)) return false;
    std::string before, after;
    append(before, c), map_host(c, after);
    return before == after;
}

// Punycode, RFC 3492
constexpr uint64_t adapted_bias(uint64_t delta, uint64_t count, bool first) {
    delta = first ? delta / 700 : delta / 2;
    delta += delta / count;
    uint64_t k = 0;
    for (; delta > 455; k += 36) delta /= 35;
    return k + 36 * delta / (delta + 38);
}
constexpr uint64_t threshold(uint64_t k, uint64_t bias) { return k <= bias ? 1 : k - bias < 26 ? k - bias : 26; }

inline void to_punycode(const Label& label, std::string& out) {
    size_t basic = 0;
    for (const char32_t c : label)
        if (c < 0x80) out.push_back(static_cast<char>(c)), ++basic;
    if (basic != 0) out.push_back('-');
    uint64_t n = 128, delta = 0, bias = 72;
    for (size_t done = basic; done < label.size(); ++delta, ++n) {
        uint64_t next = UINT32_MAX;
        for (const char32_t c : label)
            if (c >= n && c < next) next = c;
        delta += (next - n) * (done + 1);
        n = next;
        for (const char32_t c : label) {
            if (c < n) ++delta;
            if (c != n) continue;
            uint64_t q = delta;
            for (uint64_t k = 36;; k += 36) {
                const uint64_t t = threshold(k, bias), digit = q < t ? q : t + (q - t) % (36 - t);
                out.push_back(static_cast<char>(digit < 26 ? 'a' + digit : '0' + (digit - 26)));
                if (q < t) break;
                q = (q - t) / (36 - t);
            }
            bias = adapted_bias(delta, done + 1, done == basic);
            delta = 0;
            ++done;
        }
    }
}

inline bool from_punycode(LabelView in, Label& out) {
    if (std::any_of(in.begin(), in.end(), [](char32_t c) { return c >= 0x80; })) return false;
    const size_t dash = in.rfind(U'-');
    size_t p = dash == in.npos || dash == 0 ? 0 : dash + 1; // a first one is no delimiter, and no digit
    out = in.substr(0, p != 0 ? dash : 0);
    uint64_t n = 128, i = 0, bias = 72;
    while (p < in.size()) {
        const uint64_t before = i;
        uint64_t weight = 1;
        for (uint64_t k = 36;; k += 36) {
            if (p == in.size()) return false;
            const char32_t c = in[p++];
            const uint64_t digit = c >= 'a' && c <= 'z' ? c - 'a' : c >= '0' && c <= '9' ? c - '0' + 26 : 36;
            if (digit > 35) return false;
            i += digit * weight;
            if (i > UINT32_MAX) return false;
            const uint64_t t = threshold(k, bias);
            if (digit < t) break;
            weight *= 36 - t;
            if (weight > UINT32_MAX) return false;
        }
        const uint64_t count = out.size() + 1;
        bias = adapted_bias(i - before, count, before == 0);
        n += i / count;
        i %= count;
        if (n > 0x10FFFF || is_surrogate(static_cast<uint32_t>(n))) return false;
        out.insert(static_cast<size_t>(i++), 1, static_cast<char32_t>(n));
    }
    return true;
}

inline bool is_punycode(const Label& label) { return label.compare(0, 4, U"xn--") == 0; }
inline bool is_ascii(const Label& label) {
    return std::all_of(label.begin(), label.end(), [](char32_t c) { return c < 0x80; });
}

// RFC 5892, appendix A: the joiners are for where they change how letters look
inline bool joiner_fits(const Label& label, size_t at) {
    if (at != 0 && combining_class(label[at - 1]) == 9) return true; // virama
    if (label[at] == 0x200D) return false;
    size_t l = at, r = at + 1;
    while (l != 0 && joining(label[l - 1]) == Join::T) --l;
    while (r < label.size() && joining(label[r]) == Join::T) ++r;
    if (l == 0 || r == label.size()) return false;
    const Join left = joining(label[l - 1]), right = joining(label[r]);
    return (left == Join::L || left == Join::D) && (right == Join::R || right == Join::D);
}

inline bool is_host_label(const Label& label) {
    if (label.empty()) return true;
    if (is_punycode(label) || is_mark(label[0])) return false;
    for (size_t i = 0; i < label.size(); ++i) {
        const char32_t c = label[i];
        if (c == '.' || !stays_in_host(c)) return false;
        if ((c == 0x200C || c == 0x200D) && !joiner_fits(label, i)) return false;
    }
    return true;
}

constexpr bool one_of(Bidi b, uint32_t set) { return (set >> static_cast<unsigned>(b) & 1u) != 0; }
template <class... B> constexpr uint32_t bidi_set(B... b) { return ((1u << static_cast<unsigned>(b)) | ...); }

// RFC 5893, section 2, for the labels of a name that has one from right to left
inline bool obeys_bidi_rule(const Label& label) {
    if (label.empty()) return true;
    const Bidi first = bidi(label[0]);
    if (!one_of(first, bidi_set(Bidi::L, Bidi::R, Bidi::AL))) return false;
    const uint32_t either = bidi_set(Bidi::EN, Bidi::ES, Bidi::CS, Bidi::ET, Bidi::ON, Bidi::BN, Bidi::NSM);
    const uint32_t allowed = either | (first == Bidi::L ? bidi_set(Bidi::L) : bidi_set(Bidi::R, Bidi::AL, Bidi::AN));
    uint32_t seen = 0;
    Bidi last = first;
    for (const char32_t c : label) {
        const Bidi b = bidi(c);
        if (!one_of(b, allowed)) return false;
        seen |= bidi_set(b);
        if (b != Bidi::NSM) last = b;
    }
    if (first == Bidi::L) return one_of(last, bidi_set(Bidi::L, Bidi::EN));
    return one_of(last, bidi_set(Bidi::R, Bidi::AL, Bidi::EN, Bidi::AN)) && !(one_of(Bidi::EN, seen) && one_of(Bidi::AN, seen));
}

// The labels as people read them; false if the name is not valid
inline bool host_labels(std::string_view host, std::vector<Label>& labels) {
    std::string text;
    for (const char *p = host.data(), *const end = p + host.size(); p < end;) {
        const uint32_t c = take(p, end);
        if (c == kInvalid || refused(c)) return false;
        map_host(c, text);
    }
    text = normalized(text);
    labels.emplace_back();
    decode(text.data(), text.size(), [&](uint32_t c) {
        if (c == '.') labels.emplace_back();
        else labels.back().push_back(c);
    });
    bool right_to_left = false;
    for (Label& label : labels) {
        if (is_punycode(label)) {
            Label decoded;
            if (!from_punycode(LabelView(label).substr(4), decoded) || is_ascii(decoded)) return false;
            std::string s;
            for (const char32_t c : decoded) append(s, c);
            if (!is_normal(Form::C, s.data(), s.size())) return false;
            label = std::move(decoded);
        }
        if (!is_host_label(label)) return false;
        for (const char32_t c : label) right_to_left = right_to_left || one_of(bidi(c), bidi_set(Bidi::R, Bidi::AL, Bidi::AN));
    }
    return !right_to_left || std::all_of(labels.begin(), labels.end(), obeys_bidi_rule);
}

// Small letters of other scripts that look like Latin ones
inline bool looks_latin(char32_t c) {
    constexpr LabelView kSame = U"\u0430\u0435\u043E\u0440\u0441\u0443\u0445\u0455\u0456\u0458\u04BB\u04BD\u04CF\u0501\u051B\u051D\u0475\u0461\u0432\u043A\u043C\u043D\u0442\u0433\u043F\u044C\u044A\u0437"
                                          U"\u03B1\u03BD\u03BF\u03C1\u03C5\u03B9\u03BA\u03C4\u03C7\u03B3\u03C9\u03F2\u03F3";
    return c < 0x80 || kSame.find(c) != kSame.npos;
}

// One script, or those that are written together, and not a word that only looks like a Latin one
inline bool is_clear(const Label& label) {
    constexpr uint32_t kLatinGroup = 1, kHanGroup = 2, kKanaGroup = 4, kHangulGroup = 8, kBopomofoGroup = 16;
    uint32_t together = 0;
    Script other = Script::Common; // the only one that is not written with others
    bool latin_look = true;
    for (const char32_t c : label) {
        if (c == 0x200C || c == 0x200D || c == 0x0307 || c == 0x0338 || c == 0x2027 || c == 0x30FB || c == 0x00B7) return false;
        const Script s = script(c);
        if (s == Script::Common || s == Script::Inherited) {
            if (c >= 0x80 && !is_mark(c) && c != 0x30FC) return false; // signs and look-alikes of ASCII
            continue;
        }
        latin_look = latin_look && looks_latin(c);
        const uint32_t group = s == Script::Latin ? kLatinGroup : s == Script::Han ? kHanGroup : s == Script::Hiragana || s == Script::Katakana ? kKanaGroup
                               : s == Script::Hangul ? kHangulGroup : s == Script::Bopomofo ? kBopomofoGroup : 0;
        together |= group;
        if (group != 0) continue;
        if (other != Script::Common && other != s) return false;
        other = s;
    }
    if (other != Script::Common) return together == 0 && !latin_look;
    const uint32_t east = together & ~(kLatinGroup | kHanGroup);
    return east == 0 || east == kKanaGroup || east == kHangulGroup || east == kBopomofoGroup;
}

template <class Shown> std::string joined_labels(const std::vector<Label>& labels, Shown&& shown) {
    std::string out;
    for (const Label& label : labels) {
        if (&label != &labels[0]) out.push_back('.');
        if (!is_ascii(label) && !shown(label)) {
            out += "xn--", to_punycode(label, out);
            continue;
        }
        for (const char32_t c : label) append(out, c);
    }
    return out;
}

} // namespace data

// The name in small letters and ASCII, "xn--" where it needs to be. False if this is no name of a host; `out` is empty then
inline bool host_to_ascii(std::string_view host, std::string& out) {
    out.clear();
    std::string name;
    if (ascii_prefix(host.data(), host.size()) == host.size()) name = to_lower(host);
    if (name.empty() || name.compare(0, 4, "xn--") == 0 || name.find(".xn--") != name.npos) {
        std::vector<data::Label> labels;
        if (!data::host_labels(host, labels)) return false;
        name = data::joined_labels(labels, [](const data::Label&) { return false; });
    }
    for (const char c : name)
        if (static_cast<uint8_t>(c) <= 0x20 || c == 0x7F || std::string_view("#/:<>?@[\\]^|%").find(c) != std::string_view::npos) return false;
    out = std::move(name);
    return !out.empty();
}

// With the characters of its language, except labels that could be taken for others: these stay as they are
inline std::string host_for_display(std::string_view host) {
    std::vector<data::Label> labels;
    if (host.find("xn--") == host.npos || !data::host_labels(host, labels)) return std::string(host);
    return data::joined_labels(labels, data::is_clear);
}

} // namespace utf8

#endif
