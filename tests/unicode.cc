// Tests of lib/unicode against the files of the Unicode character database that it is made from
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// make test-unicode UNICODE_SOURCE=icu/source, of the version that lib/unicode/data/version.h names

#include "unicode/columns.h"
#include "unicode/sets.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <memory>
#include <random>
#include <set>
#include <string>
#include <vector>

#define CHECK(x, ...) do { if (!(x)) printf("FAIL line %d: %s ", __LINE__, #x), printf(__VA_ARGS__), puts(""), exit(1); } while (0)

using Strings = std::vector<std::string>;
using Fields = std::map<std::string, std::string>;

static constexpr uint32_t kCount = 0x110000;

static Strings split(const std::string& s, char at) {
    Strings out(1);
    for (char c : s) if (c == at) out.emplace_back(); else out.back() += c;
    return out;
}

static std::vector<uint32_t> characters(const std::string& s) {
    std::vector<uint32_t> out;
    for (const std::string& w : split(s, ' ')) if (!w.empty()) out.push_back(uint32_t(std::stoul(w, nullptr, 16)));
    return out;
}

struct Database {
    std::string                                          version;
    std::vector<std::shared_ptr<Fields>>                 chars; // binary properties have an empty value
    std::map<std::string, std::map<std::string, Strings>> values;
    std::map<std::string, Strings>                       names;

    explicit Database(const std::string& path) {
        std::ifstream in(path);
        CHECK(in, "cannot read %s", path.c_str());
        auto defaults = std::make_shared<Fields>(), block = defaults;
        uint32_t first = 1, last = 0;
        for (std::string line; std::getline(in, line);) {
            const Strings f = split(line, ';');
            if (f[0] == "ucd") version = f[1];
            if (f[0] == "property") names[f[2]] = Strings(f.begin() + 2, f.end());
            if (f[0] == "value") values[f[1]][f[2]] = Strings(f.begin() + 2, f.end());
            if (f[0] != "defaults" && f[0] != "block" && f[0] != "cp" && f[0] != "unassigned") continue;
            const std::vector<uint32_t> range = characters(f[1].substr(0, f[1].find('.')) + " " + f[1].substr(f[1].rfind('.') + 1));
            const uint32_t a = range[0], b = range[1];
            auto p = std::make_shared<Fields>(f[0] == "cp" && a >= first && a <= last ? *block : *defaults); // unassigned ones are not as their block
            for (size_t i = 2; i < f.size(); ++i) {
                const size_t eq = f[i].find('=');
                if (eq != f[i].npos) (*p)[f[i].substr(0, eq)] = f[i].substr(eq + 1);
                else if (f[i][0] == '-') p->erase(f[i].substr(1));
                else (*p)[f[i]] = "";
            }
            if (f[0] == "defaults") defaults = p, chars.assign(kCount, p);
            if (f[0] == "block") block = p, first = a, last = b;
            for (uint32_t c = a; f[0] != "defaults" && c <= b; ++c) chars[c] = p;
        }
    }
    std::string get(uint32_t c, const char* key) const {
        const auto it = chars[c]->find(key);
        return it == chars[c]->end() ? "-" : it->second;
    }
};

template <class In> static void check_set(const std::string& name, utf8::Set set, In&& in) {
    CHECK(set, "%s", name.c_str());
    std::vector<bool> have(kCount);
    uint32_t next = 0;
    utf8::each(set, [&](uint32_t a, uint32_t b) {
        CHECK(a <= b && b < kCount && (next == 0 || a > next) , "%s: %x..%x after %x", name.c_str(), a, b, next);
        for (uint32_t c = a; c <= b; ++c) have[c] = true;
        next = b + 1;
    });
    for (uint32_t c = 0; c < kCount; ++c) CHECK(have[c] == in(c), "%s: %x", name.c_str(), c);
    for (uint32_t c = 0; c < kCount; c += c < 0x3000 ? 7 : 251) CHECK(utf8::contains(set, c) == have[c], "%s: %x", name.c_str(), c);
}

static_assert(utf8::category(0x4E00) == utf8::Category::Lo && utf8::contains(utf8::property_set("XIDC", 4), 'a'), "without a call");

static void test_properties(const Database& db) {
    // Values in the order of the enumerations
    const Strings categories = split("Lu Ll Lt Lm Lo Mn Mc Me Nd Nl No", ' ');
    std::map<utf8::Category, std::string> category;
    std::map<utf8::Script, std::string>   script;
    std::map<utf8::Bidi, std::string>     bidi;
    std::map<utf8::Join, std::string>     join;
    const auto same = [](auto& names, auto value, const std::string& want) { return names.emplace(value, want).first->second == want; };
    const std::pair<utf8::Property, const char*> flags[] = {
        {utf8::Property::Alphabetic, "Alpha"}, {utf8::Property::White_Space, "WSpace"}, {utf8::Property::Uppercase, "Upper"}, {utf8::Property::Lowercase, "Lower"},
        {utf8::Property::Cased, "Cased"}, {utf8::Property::Case_Ignorable, "CI"}, {utf8::Property::Soft_Dotted, "SD"}, {utf8::Property::Default_Ignorable, "DI"},
        {utf8::Property::ID_Start, "IDS"}, {utf8::Property::ID_Continue, "IDC"}, {utf8::Property::Emoji, "Emoji"}, {utf8::Property::Emoji_Presentation, "EPres"},
        {utf8::Property::Emoji_Modifier, "EMod"}, {utf8::Property::Emoji_Modifier_Base, "EBase"}, {utf8::Property::Extended_Pictographic, "ExtPict"},
        {utf8::Property::Regional_Indicator, "RI"}};
    for (uint32_t c = 0; c < kCount; ++c) {
        const std::string gc = db.get(c, "gc");
        CHECK(same(category, utf8::category(c), gc) && same(script, utf8::script(c), db.get(c, "sc")), "%x", c);
        CHECK(same(bidi, utf8::bidi(c), db.get(c, "bc")) && same(join, utf8::joining(c), db.get(c, "jt")), "%x", c);
        CHECK(utf8::is_mark(c) == (gc[0] == 'M'), "%x", c);
        const std::string ccc = db.get(c, "ccc"), bmg = db.get(c, "bmg");
        CHECK(utf8::combining_class(c) == (ccc == "-" ? 0 : atoi(ccc.c_str())), "%x", c);
        CHECK(utf8::mirrored(c) == (bmg == "-" || bmg[0] == '<' ? c : characters(bmg)[0]), "%x", c);
        for (const auto& [p, name] : flags) CHECK(utf8::has(c, p) == (db.get(c, name) != "-"), "%x %s", c, name);
    }
    // One name for each value, and the right one
    CHECK(category[utf8::Category::Lu] == "Lu" && category[utf8::Category::Cn] == "Cn" && category[utf8::Category::Co] == "Co" && category.size() == 30, "%zu", category.size());
    CHECK(bidi[utf8::Bidi::R] == "R" && bidi[utf8::Bidi::AL] == "AL" && bidi[utf8::Bidi::PDI] == "PDI" && bidi.size() == 23, "%zu", bidi.size());
    CHECK(join[utf8::Join::D] == "D" && join[utf8::Join::T] == "T" && join[utf8::Join::U] == "U" && join.size() == 6, "%zu", join.size());
    CHECK(script[utf8::Script::Common] == "Zyyy" && script[utf8::Script::Han] == "Hani" && script[utf8::Script::Arabic] == "Arab", "names");
    std::set<std::string> different;
    for (const auto& [value, name] : script) different.insert(name);
    CHECK(different.size() == script.size() && db.version == utf8::kUnicodeVersion, "%zu", script.size());
    // What is no character
    for (uint32_t c : {utf8::kInvalid, 0x110000u, 0x7FFFFFFFu})
        CHECK(utf8::category(c) == utf8::Category::So && utf8::bidi(c) == utf8::Bidi::ON && utf8::script(c) == utf8::Script::Common && utf8::mirrored(c) == c && utf8::combining_class(c) == 0, "%x", c);
}

static size_t test_sets(const Database& db) {
    size_t count = 0;
    for (const auto& [value, names] : db.values.at("gc"))
        for (const std::string& name : names) {
            const std::string v = value; // a group has the letter that its categories begin with
            check_set(name, utf8::category_set(name.data(), name.size()), [&](uint32_t c) {
                const std::string gc = db.get(c, "gc");
                return gc == v || (v.size() == 1 && gc[0] == v[0]) || (v == "LC" && (gc == "Lu" || gc == "Ll" || gc == "Lt"));
            });
            ++count;
        }
    std::vector<std::string> sc(kCount), scx(kCount);
    std::set<std::string> used;
    for (uint32_t c = 0; c < kCount; ++c) {
        used.insert(sc[c] = db.get(c, "sc"));
        scx[c] = db.get(c, "scx");
        scx[c] = " " + (scx[c] == "<script>" ? sc[c] : scx[c]) + " ";
    }
    for (const auto& [value, names] : db.values.at("sc")) {
        const bool have = used.count(value) != 0;
        CHECK(bool(utf8::script_set(value.data(), value.size(), false)) == have, "%s", value.c_str());
        if (!have) continue;
        for (const std::string& name : names) {
            check_set(name, utf8::script_set(name.data(), name.size(), false), [&](uint32_t c) { return sc[c] == value; });
            check_set(name, utf8::script_set(name.data(), name.size(), true), [&](uint32_t c) { return scx[c].find(" " + value + " ") != std::string::npos; });
            count += 2;
        }
    }
    // Table 68 of ECMA-262: these, and no other binary property
    const Strings ecma = split("AHex Alpha Bidi_C Bidi_M CI Cased CWCF CWCM CWKCF CWL CWT CWU Dash DI Dep Dia Emoji EComp EMod EBase EPres ExtPict Ext Gr_Base Gr_Ext Hex IDSB "
                               "IDST IDC IDS Ideo Join_C LOE Lower Math NChar Pat_Syn Pat_WS QMark Radical RI STerm SD Term UIdeo Upper VS WSpace XIDC XIDS", ' ');
    for (const auto& [key, names] : db.names)
        for (const std::string& name : names) {
            if (name.empty()) continue;
            const bool allowed = std::find(ecma.begin(), ecma.end(), key) != ecma.end();
            const utf8::Set set = utf8::property_set(name.data(), name.size());
            CHECK(bool(set) == allowed, "%s", name.c_str());
            if (allowed) check_set(name, set, [&, k = key](uint32_t c) { return db.chars[c]->count(k) != 0; }), ++count;
        }
    check_set("Any", utf8::property_set("Any", 3), [](uint32_t) { return true; });
    check_set("ASCII", utf8::property_set("ASCII", 5), [](uint32_t c) { return c < 0x80; });
    check_set("Assigned", utf8::property_set("Assigned", 8), [&](uint32_t c) { return db.get(c, "gc") != "Cn"; });
    for (const char* name : {"", "alphabetic", "Alphabeti", "Alphabetic ", "Lu", "Any=Yes"}) CHECK(!utf8::property_set(name, std::string(name).size()), "%s", name);
    CHECK(!utf8::property_set("Any\0", 4) && !utf8::category_set("lu", 2) && !utf8::category_set(nullptr, 0) && !utf8::script_set("latin", 5, true), "names");
    return count + 3;
}

static size_t test_strings(const std::string& dir) {
    std::map<std::string, std::multiset<std::vector<uint32_t>>> want;
    for (const char* name : {"/emoji-sequences.txt", "/emoji-zwj-sequences.txt"}) {
        std::ifstream in(dir + name);
        CHECK(in, "cannot read %s", name);
        for (std::string line; std::getline(in, line);) {
            const Strings f = split(line.substr(0, line.find('#')), ';');
            if (f.size() < 2) continue;
            const std::string kind = split(f[1].substr(1), ' ')[0];
            const size_t dots = f[0].find("..");
            std::vector<uint32_t> s = characters(f[0].substr(0, dots));
            const uint32_t last = dots == f[0].npos ? s[0] : characters(f[0].substr(dots + 2))[0];
            for (; s[0] <= last; ++s[0]) want[kind].insert(s), want["RGI_Emoji"].insert(s);
        }
    }
    size_t count = 0;
    CHECK(want.size() == 7, "%zu", want.size());
    for (const auto& [name, strings] : want) {
        std::multiset<std::vector<uint32_t>> have;
        CHECK(utf8::each_string(name.data(), name.size(), [&](const uint32_t* s, size_t n) { have.emplace(s, s + n); }), "%s", name.c_str());
        CHECK(have == strings, "%s: %zu, not %zu", name.c_str(), have.size(), strings.size());
        count += have.size();
    }
    CHECK(!utf8::each_string("Emoji", 5, [](const uint32_t*, size_t) {}), "Emoji is no property of strings");
    return count;
}

using Text = std::vector<uint32_t>;

static std::string encoded(const Text& text) {
    std::string s;
    for (uint32_t c : text) {
        char b[utf8::kMostBytes];
        s.append(b, utf8::encode(c, b));
    }
    return s;
}

static std::string shown(const Text& text) {
    std::string s;
    for (uint32_t c : text) s += std::to_string(c) + " ";
    return s;
}

// Text in memory of exactly its size, so that the sanitizer sees each byte read outside
struct Exact {
    explicit Exact(const std::string& s) : n(s.size()), p(n ? new char[n] : nullptr) { s.copy(p.get(), n); }
    size_t                  n;
    std::unique_ptr<char[]> p;
};

// UAX 29, rule by rule as they stand there: whether a cluster ends before text[i]
static bool ends_before(const Database& db, const Text& text, size_t i) {
    if (i == 0 || i == text.size()) return true;
    const auto is = [&](size_t k, const char* names) { return (" " + std::string(names) + " ").find(" " + db.get(text[k], "GCB") + " ") != std::string::npos; };
    const auto conjunct = [&](size_t k, const char* name) { return db.get(text[k], "InCB") == name; };
    if (is(i - 1, "CR") && is(i, "LF")) return false;                      // GB3
    if (is(i - 1, "CN CR LF") || is(i, "CN CR LF")) return true;           // GB4, GB5
    if (is(i - 1, "L") && is(i, "L V LV LVT")) return false;               // GB6
    if (is(i - 1, "LV V") && is(i, "V T")) return false;                   // GB7
    if (is(i - 1, "LVT T") && is(i, "T")) return false;                    // GB8
    if (is(i, "EX ZWJ SM") || is(i - 1, "PP")) return false;               // GB9, GB9a, GB9b
    if (conjunct(i, "Consonant")) {                                        // GB9c, as of Unicode 18 without a consonant before
        size_t k = i;
        while (k > 0 && conjunct(k - 1, "Extend")) --k;
        if (k > 0 && conjunct(k - 1, "Linker")) return false;
    }
    if (db.get(text[i], "ExtPict") != "-" && is(i - 1, "ZWJ")) {           // GB11
        size_t k = i - 1;
        while (k > 0 && is(k - 1, "EX")) --k;
        if (k > 0 && db.get(text[k - 1], "ExtPict") != "-") return false;
    }
    size_t flags = 0;                                                      // GB12, GB13
    while (flags < i && is(i - 1 - flags, "RI")) ++flags;
    return !is(i, "RI") || flags % 2 == 0;
}

// All ways to find clusters give these ends, which count characters
static void check_clusters(const Text& text, const std::vector<size_t>& ends) {
    std::vector<size_t> bytes{0};
    for (uint32_t c : text) bytes.push_back(bytes.back() + encoded({c}).size());
    const Exact s(encoded(text));
    size_t at = 0, byte = 0;
    for (size_t end : ends) {
        for (size_t k = at + 1; k <= end; ++k) CHECK(utf8::previous_grapheme(s.p.get(), s.n, bytes[k]) == byte, "%s, before %zu", shown(text).c_str(), k);
        at = utf8::next_grapheme(text.data(), text.size(), at);
        byte = utf8::next_grapheme(s.p.get(), s.n, byte);
        CHECK(at == end && byte == bytes[end], "%s, at %zu, not %zu", shown(text).c_str(), at, end);
        CHECK(utf8::cut(s.p.get(), s.n, bytes[end]) == bytes[end] && utf8::cut(s.p.get(), s.n, bytes[end] - 1) < byte, "%s", shown(text).c_str());
    }
    CHECK(byte == s.n, "%s", shown(text).c_str());
}

// Calls check(characters, where a part ends) for each line of a test file
template <class Check> static size_t each_text(const std::string& path, Check&& check) {
    std::ifstream in(path);
    CHECK(in, "cannot read %s", path.c_str());
    size_t count = 0;
    for (std::string line; std::getline(in, line);) { // ÷ 0020 × 0308 ÷ 0020 ÷
        Text text;
        std::vector<size_t> ends;
        for (const std::string& w : split(line.substr(0, line.find_first_of("\t#")), ' ')) {
            if (w == "÷" && !text.empty()) ends.push_back(text.size());
            if (!w.empty() && isxdigit(uint8_t(w[0]))) text.push_back(uint32_t(std::stoul(w, nullptr, 16)));
        }
        if (!text.empty()) check(text, ends), ++count;
    }
    return count;
}

static size_t test_graphemes(const Database& db, const std::string& path) {
    size_t count = each_text(path, check_clusters);
    CHECK(count > 500, "%zu", count);
    // Random text of a few characters of each kind
    std::map<std::string, Text> kinds;
    for (uint32_t c = 0; c < kCount; ++c) {
        if (utf8::is_surrogate(c)) continue;
        Text& some = kinds[db.get(c, "GCB") + db.get(c, "InCB") + db.get(c, "ExtPict") + db.get(c, "EMod")];
        if (some.size() < 4) some.push_back(c);
    }
    std::vector<Text> all;
    for (const auto& [name, some] : kinds) all.push_back(some);
    const Text often = {0x1F469, 0x200D, 0x2764, 0xFE0F, 0x1F3FD, 0x1F1E9, 0x915, 0x94D, 0x93C, 0x301, 0xAC00, 0x11A8};
    std::mt19937 random(2);
    for (int round = 0; round < 40000; ++round, ++count) {
        Text text;
        for (unsigned n = 1 + random() % 12; n; --n) {
            const Text& some = all[random() % all.size()];
            text.push_back(random() % 2 ? often[random() % often.size()] : some[random() % some.size()]);
        }
        std::vector<size_t> ends;
        for (size_t i = 1; i <= text.size(); ++i) if (ends_before(db, text, i)) ends.push_back(i);
        check_clusters(text, ends);
    }
    // Damaged text: the same ends in both directions, and each offset
    const char* const pieces[] = {"a", "\xCC\x81", "\xE2\x80\x8D", "\xF0\x9F\x91\xA9", "\xF0\x9F\x87\xA9", "\xED\xA0\xBD", "\x80", "\xF0", "\xE2\x82", "\xFF", "\xF4\x90", "\xE0\x80\x80", "\xF0\x9F\x98", "\xED\xA0"};
    for (int round = 0; round < 100000; ++round) {
        std::string text;
        for (unsigned n = random() % 9; n; --n) text += pieces[random() % (sizeof(pieces) / sizeof(pieces[0]))];
        const Exact s(text);
        std::vector<size_t> ends{0};
        while (ends.back() < s.n) ends.push_back(utf8::next_grapheme(s.p.get(), s.n, ends.back()));
        for (size_t i = ends.size(); i-- > 1;) CHECK(utf8::previous_grapheme(s.p.get(), s.n, ends[i]) == ends[i - 1], "round %d", round);
        size_t sum = 0;
        for (size_t i = 1; i < ends.size(); ++i) sum += utf8::columns(s.p.get() + ends[i - 1], ends[i] - ends[i - 1]);
        CHECK(sum == utf8::columns(s.p.get(), s.n), "round %d", round);
        for (size_t at = 0; at < s.n + 3; ++at) {
            const size_t next = utf8::next_grapheme(s.p.get(), s.n, at), before = utf8::previous_grapheme(s.p.get(), s.n, at), end = utf8::emoji_sequence(s.p.get(), s.n, at).end;
            CHECK(next <= s.n && (next > at || at >= s.n) && before <= s.n && (before < at || at == 0) && end <= s.n && (end >= at || at >= s.n), "round %d", round);
            CHECK(utf8::cut(s.p.get(), s.n, at) <= at, "round %d", round);
        }
    }
    CHECK(utf8::next_grapheme(static_cast<const char*>(nullptr), 0, 3) == 0 && utf8::previous_grapheme(nullptr, 0, 3) == 0 && utf8::next("", 0) == 0 && utf8::last("", 0) == 0, "empty");
    return count;
}

static size_t test_emoji(const Database& db, const std::string& path) {
    std::ifstream in(path);
    CHECK(in, "cannot read %s", path.c_str());
    size_t count = 0;
    for (std::string line; std::getline(in, line); ) {
        const Strings f = split(line.substr(0, line.find('#')), ';');
        if (f.size() < 2) continue;
        Text text = characters(f[0]);
        const std::string s = encoded(text), kind = split(f[1].substr(1), ' ')[0];
        const bool one = text.size() == 1, picture = db.get(text[0], "EPres") != "-", keycap = text.back() == 0x20E3 && text.size() == 2;
        const size_t want = (one && !picture) || keycap ? 0 : text.size();
        const utf8::EmojiSequence q = utf8::emoji_sequence(text.data(), text.size(), 0), b = utf8::emoji_sequence(s.data(), s.size(), 0);
        CHECK(q.end == want && b.end == (want ? s.size() : 0) && !q.text_style && !b.text_style, "%s: %zu", line.c_str(), q.end);
        CHECK(utf8::next(s.data(), s.size()) == s.size(), "%s", line.c_str());
        CHECK(utf8::columns(s.data(), s.size()) == (want || db.get(text[0], "ea") == "W" ? 2 : 1), "%s: %zu columns", line.c_str(), utf8::columns(s.data(), s.size()));
        // The same with other text behind it
        for (uint32_t c : {uint32_t('a'), 0x1F600u, 0x1F1E9u}) {
            text.push_back(c);
            CHECK(utf8::emoji_sequence(text.data(), text.size(), 0).end == want, "%s", line.c_str());
            text.pop_back();
        }
        ++count;
    }
    const auto at = [](const Text& t, size_t pos) { return utf8::emoji_sequence(t.data(), t.size(), pos); };
    CHECK(at({0x2764, 0xFE0E, 'a'}, 0).text_style && at({0x2764, 0xFE0E, 'a'}, 0).end == 2 && at({'a', 0x1F600, 'b'}, 1).end == 2 && at({'a', 0x1F600}, 0).end == 0, "style");
    CHECK(at({0x1F469, 0x200D}, 0).end == 1 && at({0x1F469, 0x200D, 'a'}, 0).end == 1 && at({0x1F3F4, 0xE0067, 'a'}, 0).end == 1 && at({'1', 0xFE0F, 'a'}, 0).end == 2, "ends");
    CHECK(count > 3000, "%zu", count);
    return count;
}

static void test_columns(const Database& db) {
    for (uint32_t c = 0x300; c < kCount; ++c) {
        const std::string gc = db.get(c, "gc"), ea = db.get(c, "ea");
        if (gc == "Cn") continue; // as those around them
        const bool zero = gc == "Mn" || gc == "Me" || gc == "Cf" || (c >= 0x1160 && c <= 0x11FF) || (c >= 0xD7B0 && c <= 0xD7FF);
        CHECK(utf8::width(c) == (zero ? 0u : ea == "W" || ea == "F" ? 2u : 1u), "%x", c);
    }
    const std::pair<const char*, size_t> texts[] = {{"", 0}, {"abc", 3}, {"a\u0308\u0301", 1}, {"日本", 4}, {"👩‍👩‍👧", 2}, {"👩🏽", 2}, {"a🏽", 3}, {"🇩🇪🇫🇷", 4}, {"🇩", 1}, {"❤", 1}, {"❤️", 2}, {"❤️‍🔥", 2},
                                                    {"1️⃣", 2}, {"12", 2}, {"©️ ©", 4}, {"👨‍a", 3}, {"👁‍🗨", 2}, {"한글", 4}, {"\u1112\u1161\u11AB", 2}, {"की", 2}, {"a️", 1}, {"☝🏽x", 3}, {"\xFF\xE2\x82", 2}};
    for (const auto& [text, want] : texts) CHECK(utf8::columns(text, std::string(text).size()) == want, "%s: %zu", text, utf8::columns(text, std::string(text).size()));
}

// Time goes by the length of the text: with the square of it these would take hours
static void test_long_runs() {
    for (const char* unit : {"\u0301", "🇩", "👩‍", "👩🏽‍", "\u0915\u094D", "\r\n", "\u1100", "\x80"}) {
        std::string s = "a";
        while (s.size() < 4000000) s += unit;
        size_t clusters = 0;
        for (size_t at = 0; at < s.size(); ++clusters) at = utf8::next_grapheme(s.data(), s.size(), at);
        size_t at = s.size();
        for (size_t k = 0; k < 20 && at; ++k) at = utf8::previous_grapheme(s.data(), s.size(), at);
        CHECK(clusters > 0 && utf8::columns(s.data(), s.size()) > 0 && utf8::emoji_sequence(s.data(), s.size(), 1).end > 0, "%s", unit);
    }
}

int main(int argc, char** argv) {
    if (argc != 2) return printf("usage: %s ICU/source\n", argv[0]), 2;
    const std::string dir = std::string(argv[1]) + "/data/unidata";
    const Database db(dir + "/ppucd.txt");
    test_properties(db);
    const size_t sets = test_sets(db), strings = test_strings(dir);
    printf("Unicode %s: properties of %u characters, %zu names of sets and %zu strings are right\n", db.version.c_str(), kCount, sets, strings);
    const std::string tests = std::string(argv[1]) + "/test/testdata";
    test_columns(db);
    test_long_runs();
    const size_t texts = test_graphemes(db, tests + "/GraphemeBreakTest.txt"), emoji = test_emoji(db, tests + "/emoji-test.txt");
    printf("Graphemes of %zu texts and %zu sequences of Emoji are right\n", texts, emoji);
}
