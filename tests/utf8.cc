// Tests of rivr/lib/unicode/utf8.h, include/abi/utf8.h and cp437.h, against iconv of the host and plain versions written here
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// c++ -std=c++20 -fsanitize=address,undefined -Iinclude tests/utf8.cc -o build/test-utf8 && build/test-utf8

#include "abi/cp437.h"
#include "abi/utf8.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <iconv.h>
#include <memory>
#include <random>
#include <string>
#include <vector>

#define CHECK(x) do { if (!(x)) { printf("FAIL line %d: %s\n", __LINE__, #x); return 1; } } while (0)
#define CHECK_VOID(x) do { if (!(x)) printf("FAIL line %d: %s\n", __LINE__, #x), exit(1); } while (0)

static std::string convert(const char* to, const char* from, const std::string& in, bool& valid) {
    iconv_t cd = iconv_open(to, from);
    std::string out(in.size() * 4 + 16, '\0');
    char *src = const_cast<char*>(in.data()), *dst = out.data();
    size_t left = in.size(), room = out.size();
    valid = iconv(cd, &src, &left, &dst, &room) != size_t(-1) && left == 0;
    iconv_close(cd);
    out.resize(out.size() - room);
    return out;
}

struct Char {
    uint32_t c;
    size_t   at, bytes;
};

// By table 3-7 of the Unicode standard; a half counts as a character with `wtf`
static std::vector<Char> characters(const std::string& s, bool wtf) {
    struct Row { int lead0, lead1, first0, first1, tails; };
    static const Row rows[] = {{0xC2, 0xDF, 0x80, 0xBF, 1}, {0xE0, 0xE0, 0xA0, 0xBF, 2}, {0xE1, 0xEC, 0x80, 0xBF, 2}, {0xED, 0xED, 0x80, 0x9F, 2},
                               {0xEE, 0xEF, 0x80, 0xBF, 2}, {0xF0, 0xF0, 0x90, 0xBF, 3}, {0xF1, 0xF3, 0x80, 0xBF, 3}, {0xF4, 0xF4, 0x80, 0x8F, 3}};
    std::vector<Char> out;
    const auto byte = [&](size_t i) { return i < s.size() ? int(uint8_t(s[i])) : -1; };
    for (size_t i = 0; i < s.size();) {
        const int b = byte(i);
        Char ch{b < 0x80 ? uint32_t(b) : utf8::kInvalid, i, 1};
        for (const Row& r : rows) {
            if (b < r.lead0 || b > r.lead1) continue;
            uint32_t c = uint32_t(b) & (0x3Fu >> r.tails);
            const int last = wtf && b == 0xED ? 0xBF : r.first1;
            int k = 1;
            for (; k <= r.tails; ++k) {
                const int t = byte(i + k);
                if (t < (k == 1 ? r.first0 : 0x80) || t > (k == 1 ? last : 0xBF)) break;
                c = c << 6 | uint32_t(t & 0x3F);
            }
            ch.bytes = size_t(k);
            if (k > r.tails) ch.c = c;
        }
        if (wtf && b == 0xED && ch.c == utf8::kInvalid && byte(i + 1) >= 0xA0) ch.bytes = 1; // a half that is not complete
        out.push_back(ch), i += ch.bytes;
    }
    return out;
}

static std::u16string to_units(const std::vector<Char>& chars) {
    std::u16string u;
    for (const Char& ch : chars) {
        if (ch.c == utf8::kInvalid) u += u'\uFFFD';
        else if (ch.c < 0x10000) u += char16_t(ch.c);
        else u += char16_t(0xD800 + ((ch.c - 0x10000) >> 10)), u += char16_t(0xDC00 + (ch.c & 0x3FF));
    }
    return u;
}

// Text in memory of exactly its size, so that the sanitizer sees each byte read outside
struct Exact {
    explicit Exact(const std::string& s) : n(s.size()), p(n ? new char[n] : nullptr) { s.copy(p.get(), n); }
    size_t                  n;
    std::unique_ptr<char[]> p;
};

static int sign(int v) { return (v > 0) - (v < 0); }

// Damaged text, halves, order, and each offset of short texts
static int test_layer(std::mt19937& random) {
    static const char* const pieces[] = {"a", "\xD1\x8F", "\xE2\x82\xAC", "\xF0\x9F\x98\x80", "\xEE\x80\x80", "\xEF\xBF\xBD", "\xF4\x8F\xBF\xBF", "abcdefgh", "\xED\x9F\xBF",
                                         "\xED\xA0\xBD", "\xED\xB8\x80", "\xED\xAF\xBF", // halves
                                         "\x80", "\xF0", "\xE2\x82", "\xFF", "\xF4\x90", "\xE0\x80\x80", "\xC3", "\xED\xA0", "\xF0\x9F\x98", "\xC0\xAF"};
    constexpr size_t kGood = 9, kWtf = 12, kAll = sizeof(pieces) / sizeof(pieces[0]);
    std::string before;
    for (int round = 0; round < 60000; ++round) {
        const size_t kinds = round % 3 == 0 ? kAll : round % 3 == 1 ? kWtf : kGood;
        std::string s;
        for (unsigned k = random() % (round % 50 ? 9 : 700); k; --k) s += pieces[random() % kinds];
        const std::vector<Char> strict = characters(s, false);
        Exact t(s);
        const char *const p = t.p.get(), *const end = p + t.n;

        size_t k = 0;
        bool same = true, valid = true;
        utf8::decode(p, t.n, [&](uint32_t c) { same = same && k < strict.size() && strict[k++].c == c; });
        CHECK(same && k == strict.size());
        const char* at = p;
        for (const Char& ch : strict) {
            const utf8::Sequence q = utf8::sequence(at, size_t(end - at));
            CHECK(q.c == ch.c && q.bytes == ch.bytes && utf8::take(at, end) == ch.c && at == p + ch.at + ch.bytes);
            CHECK(!q.cut || (at == end && q.c == utf8::kInvalid));
            valid = valid && ch.c != utf8::kInvalid;
        }
        CHECK(at == end && utf8::take(at, end) == utf8::kInvalid && at == end && utf8::is_valid(p, t.n) == valid);
        CHECK(utf8::ascii_prefix(p, t.n) == size_t(std::find_if(s.begin(), s.end(), [](char c) { return c & 0x80; }) - s.begin()));

        std::string joined = s;
        joined.resize(utf8::join_halves(joined.data(), joined.size()));
        const std::vector<Char> chars = characters(joined, true);
        const std::u16string units = to_units(chars);
        CHECK(units == to_units(characters(s, true)));
        CHECK(utf8::compare_units(p, t.n, before.data(), before.size()) == sign(to_units(characters(s, true)).compare(to_units(characters(before, true)))));
        CHECK(utf8::compare(p, t.n, before.data(), before.size()) == sign(s.compare(before)));
        std::string near = s; // differs late
        if (!near.empty()) near.replace(near.size() - 1 - random() % std::min<size_t>(near.size(), 4), 1, pieces[random() % kinds]);
        CHECK(utf8::compare_units(p, t.n, near.data(), near.size()) == sign(to_units(characters(s, true)).compare(to_units(characters(near, true)))));
        CHECK(utf8::compare_units(p, t.n, p, t.n) == 0);
        before = s;

        std::string replaced = joined, want;
        for (const Char& ch : chars) want += utf8::is_surrogate(ch.c) ? "\uFFFD" : joined.substr(ch.at, ch.bytes);
        const size_t half = utf8::find_half(joined.data(), joined.size());
        CHECK((half == joined.size()) == (want == joined) && joined.compare(0, half, want, 0, half) == 0);
        utf8::replace_halves(replaced.data(), replaced.size());
        CHECK(replaced == want);

        // Offsets: exact in WTF-8, within the text in any other
        Exact j(joined);
        const char* const q = j.p.get();
        const size_t count = utf8::units(q, j.n), step = j.n > 200 ? 37 : 1;
        std::vector<utf8::UnitIndex::Entry> entries(utf8::UnitIndex::entries(count));
        const utf8::UnitIndex index(entries.data(), q, j.n, count);
        std::vector<utf8::Place> places;
        for (const Char& ch : chars) {
            places.push_back({ch.at, false});
            if (ch.c >= 0x10000 && ch.c != utf8::kInvalid) places.push_back({ch.at, true});
        }
        CHECK(kinds == kAll || count == units.size());
        for (size_t u = 0; u < count + 3; u += step) {
            const utf8::Place a = utf8::unit_to_byte(q, j.n, u), b = index.to_byte(u);
            CHECK(a.byte == b.byte && a.low == b.low && a.byte <= j.n && (u < count ? a.byte < j.n : a.byte == j.n && !a.low));
            if (kinds == kAll) continue;
            CHECK(u >= count || (a.byte == places[u].byte && a.low == places[u].low));
            for (size_t v = 0; v < count + 3; v += step * 3) {
                std::string part;
                utf8::between(q, j.n, a, index.to_byte(v), [&](const char* x, size_t n) { part.append(x, n); });
                CHECK(to_units(characters(part, true)) == (u < v && u < count ? units.substr(u, v - u) : std::u16string()));
                const utf8::Place c = utf8::unit_to_byte(q, j.n, v, a), d = utf8::unit_to_byte(q, j.n, std::min(u, count) + v);
                CHECK(c.byte == d.byte && c.low == d.low);
            }
        }
        for (size_t b = 0; b < j.n + 3; b += step) {
            const size_t first = utf8::start(q, j.n, b), u = utf8::byte_to_unit(q, j.n, b);
            CHECK(first <= j.n && first <= b && index.to_unit(b) == u && u <= count);
            const utf8::Place back = utf8::unit_to_byte(q, j.n, u);
            CHECK(kinds == kAll || (back.byte == first && !back.low));
            for (bool low : {false, true}) utf8::between(q, j.n, {b, low}, {j.n - std::min(j.n, b / 2), !low}, [&](const char* x, size_t n) { CHECK_VOID(n <= j.n + 3 && x); });
        }
        CHECK(utf8::unit_to_byte(q, j.n, ~size_t{0}).byte == j.n && utf8::unit_to_byte(q, j.n, 1, {~size_t{0}, true}).byte == j.n);
    }

    const char* none = nullptr;
    const utf8::Sequence q = utf8::sequence(none, 0);
    CHECK(q.c == utf8::kInvalid && q.bytes == 0 && !q.cut && utf8::take(none, none) == utf8::kInvalid && utf8::is_valid(none, 0));
    CHECK(utf8::units(none, 0) == 0 && utf8::unit_to_byte(none, 0, 7).byte == 0 && utf8::byte_to_unit(none, 0, 7) == 0 && utf8::find_half(none, 0) == 0);
    CHECK(utf8::compare(none, 0, none, 0) == 0 && utf8::compare(none, 0, "a", 1) < 0 && utf8::compare_units("a", 1, none, 0) > 0);
    CHECK(utf8::compare("\uE000", 3, "😀", 4) < 0 && utf8::compare_units("\uE000", 3, "😀", 4) > 0);
    utf8::UnitIndex::Entry entry = 0;
    CHECK(utf8::UnitIndex(&entry, none, 0, 0).to_byte(5).byte == 0 && utf8::UnitIndex(&entry, none, 0, 0).to_unit(5) == 0);
    static_assert(utf8::units("aя€😀bcdefgh", 17) == 12 && utf8::unit_to_byte("aя€😀b", 11, 4).low && utf8::compare("ab", 2, "aя", 3) < 0);
    static_assert(utf8::is_valid("aя€😀bcdefgh", 17) && !utf8::is_valid("abcdefgh\xFF", 9) && utf8::sequence("\xE2\x82", 2).cut);
    return 0;
}

int main() {
    std::mt19937 random(1);
    if (test_layer(random)) return 1;
    for (uint32_t c = 0; c <= 0x10FFFF; ++c) {
        if (c >= 0xD800 && c <= 0xDFFF) continue;
        char b[utf8::kMostBytes];
        const size_t n = utf8::encode(c, b);
        uint32_t got = 0, calls = 0;
        utf8::decode(b, n, [&](uint32_t d) { got = d, ++calls; });
        CHECK(calls == 1 && got == c && (n == 1) == (c < 0x80));
    }
    unsigned good = 0;
    for (int i = 0; i < 200000; ++i) { // half valid text, half damaged
        std::string s;
        for (unsigned n = random() % 6; n; --n) {
            char b[4];
            const uint32_t c = random() % (random() % 2 ? 0x800 : 0x110000);
            s.append(b, utf8::encode(c >= 0xD800 && c <= 0xDFFF ? 'x' : c, b));
        }
        if (!s.empty() && random() % 2) s[random() % s.size()] = static_cast<char>(random());
        bool valid = false;
        const std::string want = convert("UTF-16LE", "UTF-8", s, valid);
        std::string units;
        const bool ok = utf8::to_utf16(s.data(), s.size(), [&](uint16_t u) { units += static_cast<char>(u), units += static_cast<char>(u >> 8); });
        CHECK(ok == valid);
        if (!ok) continue;
        ++good;
        CHECK(units == want);
        std::string back;
        utf8::from_utf16(units.size() / 2, [&](size_t k) { return uint32_t(uint8_t(units[k * 2]) | uint8_t(units[k * 2 + 1]) << 8); },
                         [&](uint32_t c) { char b[4]; back.append(b, utf8::encode(c, b)); });
        CHECK(back == s);
        size_t steps = 0, at = 0;
        for (; at < s.size(); ++steps) at += utf8::next(s.data() + at, s.size() - at);
        CHECK(at == s.size());
        for (; at > 0; --steps) at -= utf8::last(s.data(), at);
        CHECK(steps == 0);
    }
    CHECK(good > 80000);
    uint32_t lone = 0;
    utf8::from_utf16(3, [](size_t k) { return uint32_t{k == 1 ? 'a' : 0xD800u}; }, [&](uint32_t c) { lone += c == utf8::kInvalid; });
    CHECK(lone == 2);

    // take() has a way of its own for common characters: all texts of four bytes from the limits of the ranges
    const uint8_t limits[] = {0, 0x7F, 0x80, 0x8F, 0x90, 0x9F, 0xA0, 0xBF, 0xC0, 0xC1, 0xC2, 0xDF, 0xE0, 0xE1, 0xEC, 0xED, 0xEE, 0xEF, 0xF0, 0xF1, 0xF3, 0xF4, 0xF5, 0xFF};
    for (size_t k = 0; k < std::size(limits) * std::size(limits) * std::size(limits) * std::size(limits) * 4; ++k) {
        char s[4];
        size_t rest = k / 4;
        for (char& c : s) c = static_cast<char>(limits[rest % std::size(limits)]), rest /= std::size(limits);
        std::vector<uint32_t> want, got;
        utf8::Decoder d;
        for (size_t i = 0; i <= k % 4; ++i) d.feed(s[i], [&](uint32_t c) { want.push_back(c); });
        d.flush([&](uint32_t c) { want.push_back(c); });
        utf8::decode(s, k % 4 + 1, [&](uint32_t c) { got.push_back(c); });
        CHECK(want == got);
    }

    const std::string text = "aäa\u0308\u0301日😀e";
    CHECK(utf8::columns(text.data(), text.size()) == 8);
    const size_t sizes[] = {1, 2, 5, 3, 4, 1};
    size_t at = 0;
    for (size_t n : sizes) {
        CHECK(utf8::next(text.data() + at, text.size() - at) == n);
        at += n;
    }
    for (size_t i = 6; i-- > 0; at -= sizes[i]) CHECK(utf8::last(text.data(), at) == sizes[i]);
    CHECK(utf8::width('a') == 1 && utf8::width(0x200B) == 0 && utf8::width(0xE9) == 1 && utf8::width(0xFF21) == 2 && utf8::width(0x2500) == 1);
    CHECK(utf8::is_control(0x9B) && utf8::is_control(0x7F) && !utf8::is_control(0xA0) && !utf8::is_control(' '));

    for (unsigned i = 128; i < 256; ++i) {
        bool valid = false;
        const std::string want = convert("UTF-8", "CP437", std::string(1, static_cast<char>(i)), valid);
        char b[4];
        CHECK(valid && want == std::string(b, utf8::encode(cp437::decode(static_cast<uint8_t>(i)), b)));
        CHECK(cp437::encode(cp437::decode(static_cast<uint8_t>(i))) == i);
    }
    CHECK(cp437::encode(0x20AC) == 0);
    puts("UTF-8 tests passed");
}
