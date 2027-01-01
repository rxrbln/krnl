// Tests of lib/unicode against the files of the Unicode character database that it is made from
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// make test-unicode UNICODE_SOURCE=icu/source, of the version that lib/unicode/data/version.h names

#include "unicode/bidi.h"
#include "unicode/case.h"
#include "unicode/columns.h"
#include "unicode/host.h"
#include "unicode/normalize.h"
#include "unicode/segments.h"
#include "unicode/sets.h"
#include "unicode/shaping.h"
#include "unicode/text.h"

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
        const std::string bpt = db.get(c, "bpt"); // the file has it for brackets only
        CHECK(utf8::bracket(c) == (bpt == "o" ? utf8::Bracket::Open : bpt == "c" ? utf8::Bracket::Close : utf8::Bracket::None), "%x", c);
        CHECK(utf8::bracket(c) == utf8::Bracket::None || utf8::mirrored(c) == characters(db.get(c, "bpb"))[0], "%x", c);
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

static std::string normalized(utf8::Form form, const std::string& text) {
    const Exact s(text);
    std::string out;
    utf8::normalize(form, s.p.get(), s.n, [&](const char* b, size_t n) { out.append(b, n); });
    CHECK(utf8::is_normal(form, s.p.get(), s.n) == (out == text) && utf8::is_normal(form, out.data(), out.size()), "form %d of %s", int(form), text.c_str());
    CHECK(utf8::normal_prefix(form, s.p.get(), s.n) <= s.n, "prefix");
    return out;
}

static size_t test_normalization(const std::string& path) {
    using utf8::Form;
    std::ifstream in(path);
    CHECK(in, "cannot read %s", path.c_str());
    size_t count = 0;
    std::set<uint32_t> listed;
    bool single = false;
    for (std::string line; std::getline(in, line);) {
        if (line[0] == '@') single = line.rfind("@Part1", 0) == 0;
        const Strings f = split(line.substr(0, line.find('#')), ';');
        if (f.size() < 5) continue;
        std::string c[5];
        for (size_t i = 0; i < 5; ++i) c[i] = encoded(characters(f[i]));
        if (single) listed.insert(characters(f[0])[0]);
        for (size_t i = 0; i < 5; ++i) {
            CHECK(normalized(Form::C, c[i]) == c[i < 3 ? 1 : 3] && normalized(Form::D, c[i]) == c[i < 3 ? 2 : 4], "%s, column %zu", line.c_str(), i);
            CHECK(normalized(Form::KC, c[i]) == c[3] && normalized(Form::KD, c[i]) == c[4], "%s, column %zu", line.c_str(), i);
        }
        ++count;
    }
    CHECK(count > 20000, "%zu", count);
    for (uint32_t c = 0; c < kCount; ++c) {
        if (listed.count(c) || utf8::is_surrogate(c)) continue;
        const std::string s = encoded({c});
        for (Form form : {Form::C, Form::D, Form::KC, Form::KD}) CHECK(normalized(form, s) == s, "%x", c);
    }
    // Halves and damaged bytes stay, and separate what is around them
    for (Form form : {Form::C, Form::D, Form::KC, Form::KD}) {
        CHECK(normalized(form, "").empty() && normalized(form, "e\xFF\u0301") == "e\xFF\u0301" && normalized(form, "\xED\xA0\x80") == "\xED\xA0\x80", "damaged");
        CHECK(normalized(form, "\xE1\u0323\u0307\xCC") == "\xE1\u0323\u0307\xCC" && normalized(form, "\xE1\u0307\u0323\xCC") == "\xE1\u0323\u0307\xCC", "damaged");
    }
    // Many marks in the wrong order, as one run
    for (const char* unit : {"\u0301\u0323", "\u0301", "\u05B0\u0591\u0345\u0327", "\u1100\u1161\u11A8", "\uAC00\u11A8", "\u0344"}) {
        std::string s = "e";
        while (s.size() < 3000000) s += unit;
        const std::string d = normalized(Form::D, s), c = normalized(Form::C, s);
        CHECK(normalized(Form::C, d) == c && normalized(Form::D, c) == d && normalized(Form::KD, c) == d, "%s", unit);
    }
    return count;
}

static std::string joined(const std::vector<size_t>& v) {
    std::string s;
    for (size_t x : v) s += std::to_string(x) + " ";
    return s;
}

template <class Next> static std::vector<size_t> ends_by(const std::string& text, Next&& next) {
    const Exact s(text);
    std::vector<size_t> ends;
    for (size_t at = 0; at < s.n;) {
        const size_t to = next(s.p.get(), s.n, at);
        CHECK(to > at && to <= s.n, "%zu behind %zu", to, at);
        ends.push_back(at = to);
    }
    return ends;
}
static std::vector<size_t> words(const std::string& s) {
    return ends_by(s, [](const char* p, size_t n, size_t at) { return utf8::next_word(p, n, at).to; });
}
static std::vector<size_t> sentences(const std::string& s) { return ends_by(s, utf8::next_sentence); }
static std::vector<size_t> lines_of(const std::string& text) {
    const Exact s(text);
    std::vector<size_t> ends;
    for (utf8::LineBreaks b(s.p.get(), s.n); b.next();) ends.push_back(b.at());
    return ends;
}

template <class Ends> static size_t test_ends(const std::string& path, Ends&& ends) {
    return each_text(path, [&](const Text& text, const std::vector<size_t>& at) {
        const std::string s = encoded(text);
        std::vector<size_t> want;
        for (size_t i : at) want.push_back(encoded(Text(text.begin(), text.begin() + long(i))).size());
        const std::vector<size_t> have = ends(s);
        CHECK(have == want, "%s: %s and not %s", s.c_str(), joined(have).c_str(), joined(want).c_str());
    });
}

static size_t test_segments(const std::string& tests) {
    const size_t w = test_ends(tests + "/WordBreakTest.txt", words), s = test_ends(tests + "/SentenceBreakTest.txt", sentences);
    const size_t l = test_ends(tests + "/LineBreakTest.txt", lines_of);
    CHECK(w > 1500 && s > 400 && l > 15000, "%zu words, %zu sentences, %zu lines", w, s, l);
    CHECK(words("").empty() && sentences("").empty() && lines_of("").empty(), "empty");

    const std::string text = "Don't stop, \u201Cété\u201D 3.14 漢字 😀!";
    std::string letters;
    for (size_t at = 0; at < text.size();) {
        const utf8::Word word = utf8::next_word(text.data(), text.size(), at);
        if (word.letters) letters += text.substr(word.from, word.to - word.from) + "|";
        for (at = word.from; at < word.to; ++at) {
            const utf8::Word same = utf8::word_at(text.data(), text.size(), at);
            CHECK(same.from == word.from && same.to == word.to && same.letters == word.letters, "%zu", at);
        }
    }
    CHECK(letters == "Don't|stop|été|3.14|漢|字|", "%s", letters.c_str());
    CHECK(utf8::word_at(text.data(), text.size(), text.size()).from == text.size() - 1 && utf8::word_at("", 0, 3).to == 0, "at the end");

    const std::string two = "one two\r\n\nthree\n";
    std::string musts;
    for (utf8::LineBreaks b(two.data(), two.size()); b.next();) musts += std::to_string(b.at()) + (b.must() ? "! " : " ");
    CHECK(musts == "4 9! 10! 16! ", "%s", musts.c_str());

    // Whatever the bytes are, all of them are gone over, and long runs take no longer than others
    const char* units[] = {"\u0301", "\u200D", "a:\u0301", "\u05D0\"", "1,", "a.", "a. (", "a. 1", ") ", "\xFF", "\xED\xA0\x80", "\U0001F1E9", "\u00AB ", "漢\u201C", "\r\n", "- ", "A"};
    for (const char* unit : units)
        for (const char* first : {"", "a", "a. ", "1", "\u05D0"}) {
            std::string run = first;
            while (run.size() < 1000000) run += unit;
            for (const auto& ends : {words(run), sentences(run), lines_of(run)}) CHECK(ends.back() == run.size(), "%s", unit);
        }
    return w + s + l;
}

// The places of the characters in `text` from left to right, without those that rule X9 removes
static std::vector<size_t> shown(const utf8::Paragraph& p, const Text& text, size_t from, size_t to) {
    std::vector<size_t> starts, out;
    size_t n = 0;
    for (uint32_t c : text) starts.push_back(n), n += encoded({c}).size();
    p.line(from, to, [&](const utf8::Paragraph::Run& r) {
        const size_t size = out.size();
        for (size_t i = 0; i < text.size(); ++i)
            if (starts[i] >= r.from && starts[i] < r.to && !utf8::data::in(utf8::bidi(text[i]), utf8::data::kRemoved)) out.push_back(i);
        if (r.right()) std::reverse(out.begin() + long(size), out.end());
    });
    return out;
}

static void check_bidi(const Text& text, int base, int want_base, const Strings& levels, const std::vector<size_t>& order, const std::string& line) {
    const std::string s = encoded(text);
    const utf8::Paragraph p(s, base == 0 ? utf8::Direction::Left : base == 1 ? utf8::Direction::Right : utf8::Direction::Auto);
    CHECK(want_base < 0 || p.base() == want_base, "%s", line.c_str());
    // The files have the levels after rule L1, for a line of the whole text
    std::vector<int> have(s.size(), -1);
    p.line(0, s.size(), [&](const utf8::Paragraph::Run& r) { for (size_t i = r.from; i < r.to; ++i) { CHECK(have[i] == -1, "twice"); have[i] = r.level; } });
    size_t at = 0;
    for (size_t i = 0; i < text.size(); at += encoded({text[i]}).size(), ++i)
        CHECK(have[at] >= 0 && (levels[i] == "x" || have[at] == atoi(levels[i].c_str())), "character %zu has level %d: %s, base %d", i, have[at], line.c_str(), base);
    CHECK(shown(p, text, 0, s.size()) == order, "%s, base %d: %s", line.c_str(), base, joined(shown(p, text, 0, s.size())).c_str());
}

static size_t test_bidi(const std::string& tests) {
    const auto words_of = [](const std::string& s) {
        Strings out;
        for (const std::string& w : split(s, s.find('\t') != s.npos ? '\t' : ' ')) for (const std::string& v : split(w, ' ')) if (!v.empty()) out.push_back(v);
        return out;
    };
    const auto numbers = [&](const std::string& s) {
        std::vector<size_t> out;
        for (const std::string& w : words_of(s)) out.push_back(size_t(atoi(w.c_str())));
        return out;
    };
    const std::map<std::string, uint32_t> example = {
        {"L", 'a'}, {"R", 0x5D0}, {"AL", 0x627}, {"EN", '1'}, {"ES", '+'}, {"ET", '#'}, {"AN", 0x661}, {"CS", ','}, {"NSM", 0x300}, {"BN", 0xAD}, {"B", 0x2029}, {"S", '\t'}, {"WS", ' '},
        {"ON", '!'}, {"LRE", 0x202A}, {"RLE", 0x202B}, {"PDF", 0x202C}, {"LRO", 0x202D}, {"RLO", 0x202E}, {"LRI", 0x2066}, {"RLI", 0x2067}, {"FSI", 0x2068}, {"PDI", 0x2069}};
    size_t                    count = 0;
    std::ifstream             classes(tests + "/BidiTest.txt"), chars(tests + "/BidiCharacterTest.txt");
    Strings                   levels;
    std::vector<size_t>       order;
    for (std::string line; std::getline(classes, line);) {
        if (line.empty() || line[0] == '#') continue;
        if (line.rfind("@Levels:", 0) == 0) levels = words_of(line.substr(8));
        if (line.rfind("@Reorder:", 0) == 0) order = numbers(line.substr(9));
        if (line[0] == '@') continue;
        const Strings f = split(line, ';');
        Text text;
        for (const std::string& w : words_of(f[0])) text.push_back(example.at(w));
        const int set = std::stoi(f[1], nullptr, 16);
        for (int base : {2, 0, 1}) // in the order of the bits
            if (set & (base == 2 ? 1 : base == 0 ? 2 : 4)) check_bidi(text, base, base == 2 ? -1 : base, levels, order, line), ++count;
    }
    CHECK(count > 700000, "%zu lines of BidiTest.txt", count);
    const size_t before = count;
    for (std::string line; std::getline(chars, line);) {
        if (line.empty() || line[0] == '#') continue;
        const Strings f = split(line, ';');
        check_bidi(characters(f[0]), atoi(f[1].c_str()), atoi(f[2].c_str()), words_of(f[3]), numbers(f[4]), line), ++count;
    }
    CHECK(count - before > 90000, "%zu lines of BidiCharacterTest.txt", count - before);

    using utf8::Direction, utf8::Paragraph;
    CHECK(Paragraph("Größe 漢 1", Direction::Auto).plain() && Paragraph("", Direction::Left).plain() && !Paragraph("a", Direction::Right).plain(), "plain");
    CHECK(Paragraph("1 א", Direction::Auto).base() == 1 && Paragraph("1 a א", Direction::Auto).base() == 0 && Paragraph("!", Direction::Auto).base() == 0, "base");
    CHECK(utf8::first_strong("\u2067א\u2069 a") == Direction::Left && utf8::first_strong("\u2067a א") == Direction::Auto && utf8::first_strong("12 …\u2029א") == Direction::Auto, "first strong");
    // Lines of one paragraph: spaces at the end of each have the base level, and may be left out
    const std::string two = "abc אבג דהו xyz";
    const Paragraph   p(two, Direction::Left);
    const auto        line = [&](const Paragraph& q, size_t from, size_t to) {
        std::string s;
        q.line(from, to, [&](const Paragraph::Run& r) { s += std::to_string(r.from) + "-" + std::to_string(r.to) + (r.right() ? "< " : "> "); });
        return s;
    };
    CHECK(line(p, 0, two.size()) == "0-4> 4-17< 17-21> " && line(p, 0, 11) == "0-4> 4-10< 10-11> " && line(p, 0, 10) == "0-4> 4-10< " && line(p, 11, 21) == "11-17< 17-21> ", "%s", line(p, 0, 11).c_str());
    CHECK(line(p, 5, 5).empty() && line(p, 17, 99) == "17-21> " && p.level(4) == 1 && p.level(10) == 1 && p.level(17) == 0 && p.level(99) == 0, "parts");
    CHECK(line(Paragraph("abc", Direction::Right), 0, 3) == "0-3> " && line(Paragraph("abc ", Direction::Right), 0, 4) == "3-4< 0-3> ", "base from the right");
    CHECK(line(Paragraph("א\u2029a", Direction::Left), 0, 6) == "0-2< 2-6> ", "behind a separator");
    // Whatever the bytes are, and as deep as it goes
    for (const char* unit : {"\u2067א(", "\u2068", "\u2068a\u2069", "\u202B1", "(א", "א(a)", "\u2066[\u2069]", "א1,", "\xFF\u05D0", "\u202E\xED\xA0\x80", "א \u0300#", "א a ", "\u2067 \u2066"})
        for (Direction base : {Direction::Left, Direction::Right, Direction::Auto}) {
            std::string s;
            while (s.size() < 1000000) s += unit;
            size_t bytes = 0;
            Paragraph(s, base).line(0, s.size(), [&](const Paragraph::Run& r) { bytes += r.to - r.from; });
            CHECK(bytes == s.size(), "%s", unit);
        }
    return count;
}

static size_t test_shaping(const Database& db) {
    using utf8::Join, utf8::JoinedForm;
    // The old characters for letters by their names, as the decompositions say
    size_t count = 0;
    std::map<std::pair<uint32_t, int>, uint32_t> forms, alefs;
    const std::pair<const char*, JoinedForm> names[] = {{"ISOLATED", JoinedForm::Isolated}, {"FINAL", JoinedForm::Final}, {"INITIAL", JoinedForm::Initial}, {"MEDIAL", JoinedForm::Medial}};
    for (uint32_t c = 0xFB50; c < 0xFF00; ++c)
        for (const auto& [word, form] : names) {
            const std::string name = db.get(c, "na"), dm = db.get(c, "dm");
            const Text        to   = dm[0] == '-' || dm[0] == '<' ? Text() : characters(dm);
            if (name.find(std::string(word) + " FORM") == name.npos) continue;
            if (to.size() == 1) forms[{to[0], int(form)}] = c;
            if (to.size() == 2 && to[0] == 0x644 && name.find("LAM WITH ALEF") != name.npos && name.find("MAKSURA") == name.npos) alefs[{to[1], int(form)}] = c;
        }
    for (uint32_t c = 0; c < 0x3000; ++c)
        for (const auto& [word, form] : names) {
            const auto want = forms.find({c, int(form)});
            CHECK(utf8::presentation_form(c, form) == (want == forms.end() ? 0 : want->second), "%x %s", c, word);
            count += want != forms.end();
        }
    CHECK(count > 200 && alefs.size() == 8, "%zu forms, %zu of lam with alef", count, alefs.size());
    for (const auto& [key, c] : alefs)
        CHECK(utf8::lam_alef(key.first, key.second ? JoinedForm::Medial : JoinedForm::Initial) == c && utf8::lam_alef(key.first, JoinedForm::Final) == 0, "%x", c);
    CHECK(utf8::lam_alef(0x628, JoinedForm::Initial) == 0, "no alef");

    // Each form by the rule, against the nearest ones that are no marks; one letter for each way to join
    const uint32_t letters[] = {'a', 0x640, 0x628, 0x627, 0x64E, 0xA872, 0x200D, 0x200C, 0x2067}; // U, C, D, R, T, L, C, U, U
    CHECK(utf8::joining(0xA872) == Join::L && utf8::joining(0x64E) == Join::T && utf8::joining(0x2067) == Join::U, "examples");
    std::mt19937 random(7);
    for (int i = 0; i < 20000; ++i) {
        Text text;
        for (size_t n = random() % 9; n != 0; --n) text.push_back(letters[random() % 9]);
        const std::string s = encoded(text);
        const Exact       e(s);
        Strings           want;
        std::vector<size_t> starts(1, 0);
        for (size_t k = 0; k < text.size(); ++k) {
            const auto near = [&](long step) {
                long j = long(k) + step;
                while (j >= 0 && j < long(text.size()) && utf8::joining(text[size_t(j)]) == Join::T) j += step;
                return j < 0 || j >= long(text.size()) ? Join::U : utf8::joining(text[size_t(j)]);
            };
            const Join me = utf8::joining(text[k]), a = near(-1), b = near(1);
            const auto right = [](Join j) { return j == Join::R || j == Join::D || j == Join::C; };
            const auto left  = [](Join j) { return j == Join::L || j == Join::D || j == Join::C; };
            const bool last = right(me) && left(a), next = left(me) && right(b);
            want.push_back(std::to_string(starts.back()) + "/" + std::to_string(last && next ? 3 : last ? 1 : next ? 2 : 0) + " ");
            starts.push_back(starts.back() + encoded({text[k]}).size());
        }
        for (size_t from = 0; from <= text.size(); ++from)
            for (size_t to = from; to <= text.size(); ++to) {
                std::string have, wanted;
                utf8::joined_forms(e.p.get(), e.n, starts[from], starts[to], [&](size_t at, uint32_t c, JoinedForm f) {
                    have += std::to_string(at) + "/" + std::to_string(int(f)) + " ";
                    CHECK(std::find(text.begin(), text.end(), c) != text.end(), "%x", c);
                });
                for (size_t k = from; k < to; ++k) wanted += want[k];
                CHECK(have == wanted, "%s: %s and not %s", s.c_str(), have.c_str(), wanted.c_str());
            }
    }
    const std::string salam = "سلام";
    CHECK(utf8::joined_form(salam.data(), salam.size(), 2) == JoinedForm::Medial && utf8::joined_form(salam.data(), salam.size(), 6) == JoinedForm::Isolated, "salam");

    const auto runs = [](const std::string& text) {
        const Exact e(text);
        std::string out;
        size_t      last = 0;
        utf8::script_runs(e.p.get(), e.n, [&](size_t from, size_t to, utf8::Script script) {
            CHECK(from == last && to > from, "%zu to %zu", from, to);
            last = to;
            out += text.substr(from, to - from) + "|" + std::to_string(int(script)) + "|";
        });
        CHECK(last == text.size(), "%s", text.c_str());
        return out;
    };
    const auto mark = [](utf8::Script s) { return "|" + std::to_string(int(s)) + "|"; };
    using utf8::Script;
    const std::string latin = mark(Script::Latin), arab = mark(Script::Arabic), greek = mark(Script::Greek), common = mark(Script::Common);
    CHECK(runs("").empty() && runs("12, 3") == "12, 3" + common && runs("1. abc, d!") == "1. abc, d!" + latin, "one script");
    CHECK(runs("a (ب) b") == "a (" + latin + "ب" + arab + ") b" + latin && runs("(ب a) c") == "(ب " + arab + "a" + latin + ") " + arab + "c" + latin, "%s", runs("(ب a) c").c_str());
    CHECK(runs("e\u0301α\u0301 x") == "e\u0301" + latin + "α\u0301 " + greek + "x" + latin, "marks");
    CHECK(runs("か、ー。カ") == "か、ー。" + mark(Script::Hiragana) + "カ" + mark(Script::Katakana) && runs("ب٠ـ") == "ب٠ـ" + arab, "extensions");
    // Long ones, of the worst kind
    for (const char* unit : {"(a", "ب)", "(", "[)", "ب\u064E", "\u064E", "ا", "\xFF(ب"}) {
        std::string s;
        while (s.size() < 1000000) s += unit;
        size_t parts = 0;
        utf8::script_runs(s.data(), s.size(), [&](size_t, size_t, Script) { ++parts; });
        utf8::joined_forms(s.data(), s.size(), 0, s.size(), [&](size_t, uint32_t, JoinedForm) { ++parts; });
        CHECK(parts > 300000, "%s", unit);
    }
    return count;
}

template <class Map> static std::string mapped(const std::string& text, Map&& map) {
    const Exact s(text);
    std::string out;
    map(s.p.get(), s.n, [&](const char* b, size_t n) { out.append(b, n); });
    return out;
}
static std::string upper(const std::string& text, const char* tag = "") {
    return mapped(text, [&](const char* s, size_t n, auto&& put) { utf8::upper(s, n, put, utf8::language(tag, std::string(tag).size())); });
}
static std::string lower(const std::string& text, const char* tag = "") {
    return mapped(text, [&](const char* s, size_t n, auto&& put) { utf8::lower(s, n, put, utf8::language(tag, std::string(tag).size())); });
}
static std::string folded(const std::string& text) {
    return mapped(text, [](const char* s, size_t n, auto&& put) { utf8::fold(s, n, put); });
}

static size_t test_case(const Database& db) {
    std::map<uint32_t, uint32_t> folds;
    utf8::each_fold([&](uint32_t c, uint32_t to) { CHECK(folds.emplace(c, to).second, "%x twice", c); });
    size_t count = 0;
    for (uint32_t c = 0; c < kCount; ++c) {
        const auto want = [&](const std::string& key) { // the file leaves out what is as the simple mapping
            std::string v = db.get(c, key.c_str());
            if (v[0] == '<' && key.size() == 2) v = db.get(c, ("s" + key).c_str());
            return v[0] == '<' ? Text{c} : characters(v);
        };
        uint32_t to[3];
        const auto same = [&](size_t n, const char* key) { return Text(to, to + n) == want(key); };
        CHECK(utf8::simple_upper(c) == want("suc")[0] && utf8::simple_lower(c) == want("slc")[0] && utf8::simple_title(c) == want("stc")[0], "%x", c);
        CHECK(utf8::simple_fold(c) == want("scf")[0] && (folds.count(c) ? folds[c] : c) == want("scf")[0], "%x", c);
        CHECK(same(utf8::full_upper(c, to), "uc") && same(utf8::full_lower(c, to), "lc") && same(utf8::full_title(c, to), "tc") && same(utf8::full_fold(c, to), "cf"), "%x", c);
        if (utf8::is_surrogate(c)) continue;
        const std::string s = encoded({c}), f = encoded(want("cf"));
        CHECK(upper(s) == encoded(want("uc")) && lower(s) == encoded(want("lc")) && folded(s) == f, "%x", c);
        CHECK(utf8::same_letters(s.data(), s.size(), f.data(), f.size()) && !utf8::same_letters(s.data(), s.size(), "?!", 2), "%x", c);
        count += s != f;
    }
    CHECK(count > 1500, "%zu", count);
    // SpecialCasing.txt: places and languages
    const struct { const char *tag, *text, *lower, *upper; } cases[] = {
        {"", "ΟΔΟΣ ΣΑΣ Σ Α.Σ. ΑΣ'Α 'Σ", "οδος σας σ α.ς. ασ'α 'σ", nullptr}, {"", "Straße ﬁ İI", "straße ﬁ i̇i", "STRASSE FI İI"}, {"", "a\xFFÉ\xED\xA0\x80Z", "a\xFFé\xED\xA0\x80z", "A\xFFÉ\xED\xA0\x80Z"},
        {"tr", "Iİiı I\u0307 I\u0323\u0307 I\u0301\u0307", "ıiiı i i\u0323 ı\u0301\u0307", "IİİI I\u0307 I\u0323\u0307 I\u0301\u0307"}, {"AZ-latn", "Ii", "ıi", "Iİ"}, {"trv", "Ii", "ii", "II"},
        {"lt-LT", "Ì Í Ĩ I\u0300 J\u0323\u0303 Į\u0301 IA", "i\u0307\u0300 i\u0307\u0301 i\u0307\u0303 i\u0307\u0300 j\u0307\u0323\u0303 į\u0307\u0301 ia", nullptr},
        {"lt", "i\u0307\u0300 j\u0323\u0307 a\u0307 į\u0307", "i\u0307\u0300 j\u0323\u0307 a\u0307 į\u0307", "I\u0300 J\u0323 A\u0307 Į"},
        {"el", "Άνθρωπος μαΐου ΐ ή ᾳ άυλος ἤ, ήτα", nullptr, "ΑΝΘΡΩΠΟΣ ΜΑΪΟΥ Ϊ Ή ΑΙ ΑΫΛΟΣ Ή, ΗΤΑ"}, {"", "ή ΐ", nullptr, "Ή Ι\u0308\u0301"}};
    for (const auto& c : cases) {
        CHECK(!c.lower || lower(c.text, c.tag) == c.lower, "%s: %s", c.text, lower(c.text, c.tag).c_str());
        CHECK(!c.upper || upper(c.text, c.tag) == c.upper, "%s: %s", c.text, upper(c.text, c.tag).c_str());
    }
    CHECK(folded("ẞ ß SS ς Σ") == "ss ss ss σ σ" && utf8::same_letters("ẞa", 4, "SsA", 3) && !utf8::same_letters("ß", 2, "s", 1) && !utf8::same_letters("\xFF", 1, "\xFF", 1), "folding");
    const auto titled = [](const std::string& text, const char* tag = "") {
        return mapped(text, [&](const char* s, size_t n, auto&& put) { utf8::capitalize(s, n, put, utf8::language(tag, std::string(tag).size())); });
    };
    CHECK(titled("don't \"stop\" été-ǆa ßa ŉa ﬁn 1st iI \xFFé აბ") == "Don't \"Stop\" Été-ǅa Ssa ʼNa Fin 1st II \xFFÉ აბ" && titled("ii", "tr") == "İi", "capitalize");
    // Longer than what is gathered at once, and marks without end
    for (const char* unit : {"Aé", "ß", "Σ", "Σ\u0301", "I\u0323", "ή\u0301", "\xFFx"})
        for (const char* tag : {"", "tr", "lt", "el"}) {
            std::string s, once;
            while (s.size() < 1000000) s += unit;
            CHECK(upper(s, tag).size() > 100000 && lower(s, tag).size() > 100000 && upper(upper(s, tag), tag).size() == upper(s, tag).size(), "%s", unit);
        }
    return count;
}

static void test_text() {
    const std::string text = "aß\xED\xA0\x80Σ😀\xFFİ é ﬁx";
    CHECK(utf8::to_upper("ßi") == "SSI" && utf8::to_lower("IΣ", utf8::Language::Turkish) == "ıς" && utf8::capitalized("ab ßa") == "Ab Ssa", "case");
    CHECK(utf8::normalized("e\u0301") == "é" && utf8::normalized("ﬁ", utf8::Form::KD) == "fi", "normalized");
    CHECK(utf8::well_formed(text) == "aß\uFFFDΣ😀\uFFFDİ é ﬁx" && utf8::well_formed("é") == "é", "well formed");
    CHECK(utf8::well_formed("\xED\xA0\xBD\xED\xB8\x80") == "😀" && utf8::well_formed("\xED\xB8\x80\xED\xA0\xBD\xED\xA0\xBD\xED\xB8\x80") == "\uFFFD\uFFFD😀", "halves that met");
    std::vector<size_t> places;
    const std::string f = utf8::folded(text, places);
    CHECK(f == utf8::folded(text) && places.size() == f.size() + 1 && places.back() == text.size(), "%s", f.c_str());
    CHECK(places[f.find("ss")] == 1 && places[f.find("ss") + 1] == 1 && places[f.find("fi") + 1] == text.find("ﬁ") && places[f.find('x')] == text.find('x'), "places");

    const std::string whole = "aß\xED\xA0\x80Σ😀é"; // offsets are exact only without damage
    std::u16string units;
    utf8::Units u(whole.data(), whole.size());
    for (uint32_t c; (c = u.next()) != utf8::Units::kEnd;) units += char16_t(c);
    for (size_t from = 0; from <= units.size() + 1; ++from)
        for (size_t to = 0; to <= units.size() + 1; ++to) {
            const std::string s = utf8::slice_units(whole, from, to);
            std::u16string have;
            utf8::Units v(s.data(), s.size());
            for (uint32_t c; (c = v.next()) != utf8::Units::kEnd;) have += char16_t(c);
            CHECK(have == (from < to && from < units.size() ? units.substr(from, to - from) : u""), "%zu to %zu", from, to);
        }
}

static std::string trimmed(const std::string& s) {
    const size_t from = s.find_first_not_of(' ');
    return from == s.npos ? "" : s.substr(from, s.find_last_not_of(' ') + 1 - from);
}

static size_t test_hosts(const Database& db, const std::string& dir, const std::string& tests) {
    std::ifstream map(dir + "/norm2/uts46.txt"); // 00E4 >0061, 0600..0605 >FFFD
    CHECK(map, "cannot read uts46.txt");
    std::map<uint32_t, std::string> maps;
    for (std::string line; std::getline(map, line);) {
        const size_t to = line.find('>');
        if (line.empty() || !isxdigit(uint8_t(line[0])) || to == line.npos) continue;
        const uint32_t first = uint32_t(std::stoul(line, nullptr, 16)), last = line[line.find_first_of(". >")] == '.' ? uint32_t(std::stoul(line.substr(line.find("..") + 2), nullptr, 16)) : first;
        const Text text = characters(trimmed(line.substr(to + 1, line.find('#', to) - to - 1)));
        for (uint32_t c = first; c <= last; ++c) maps[c] = encoded(text);
    }
    CHECK(maps.size() > 900000, "%zu", maps.size());
    for (uint32_t c = 0; c < kCount; ++c) {
        if (utf8::is_surrogate(c)) continue;
        const std::string self = encoded({c}), &want = maps.count(c) ? maps[c] : self;
        std::string have = "\uFFFD";
        if (!utf8::data::refused(c)) have.clear(), utf8::data::map_host(c, have);
        CHECK(have == want, "%x: %s and not %s, %s", c, have.c_str(), want.c_str(), db.get(c, "gc").c_str());
        CHECK(utf8::data::stays_in_host(c) == (want == self && c != 0xFFFD), "%x", c);
    }

    std::ifstream in(tests + "/IdnaTestV2.txt");
    CHECK(in, "cannot read IdnaTestV2.txt");
    size_t count = 0, valid = 0;
    for (std::string line; std::getline(in, line);) {
        Strings f = split(line.substr(0, line.find('#')), ';');
        if (f.size() < 5) continue;
        for (std::string& x : f) {
            x = trimmed(x);
            if (x == "\"\"") x = "\"";
            for (size_t i; (i = x.find("\\")) != x.npos;) { // \uXXXX, \x{XXXX}
                const size_t from = x[i + 1] == 'x' ? i + 3 : i + 2, end = x[i + 1] == 'x' ? x.find('}', i) : i + 6;
                x.replace(i, (x[i + 1] == 'x' ? end + 1 : end) - i, encoded({uint32_t(std::stoul(x.substr(from, end - from), nullptr, 16))}));
            }
        }
        if (f[1].empty()) f[1] = f[0];
        if (f[3].empty()) f[3] = f[1];
        if (f[4].empty()) f[4] = f[2];
        const std::string source = f[0] == "\"" ? "" : f[0], want = f[3] == "\"" ? "" : f[3];
        bool good = !want.empty() && want.find_first_of("#/:<>?@[\\]^|% ") == want.npos;
        for (const std::string& code : split(f[4] == "\"" ? "" : f[4], ' ')) { // the URL Standard asks for no others
            std::string c;
            for (char x : code) if (x != '[' && x != ',' && x != ']') c += x;
            if (!c.empty() && c != "V2" && c != "V3" && c != "U1" && c != "A4_1" && c != "A4_2" && c != "X4_2") good = false;
        }
        std::string out = "old";
        const Exact s(source);
        CHECK(utf8::host_to_ascii({s.p.get(), s.n}, out) == good && out == (good ? want : ""), "%s: '%s' and not '%s'", line.c_str(), out.c_str(), good ? want.c_str() : "");
        ++count, valid += good;
    }
    CHECK(count > 6000 && valid > 700, "%zu, %zu valid", count, valid);

    const struct { const char *host, *ascii, *shown; } hosts[] = {
        {"EXAMPLE.com", "example.com", "example.com"}, {"a_b.de", "a_b.de", "a_b.de"}, {"Пример.рф", "xn--e1afmkfd.xn--p1ai", "пример.рф"},
        {"１２３。例え.JP", "123.xn--r8jz45g.jp", "123.例え.jp"}, {"한국.kr", "xn--3e0b707e.kr", "한국.kr"}, {"XN--MLLER-kva.de", "xn--mller-kva.de", "müller.de"},
        {"\u0430рр\u04CF\u0435.com", "xn--80ak6aa92e.com", "xn--80ak6aa92e.com"}, {"p\u0430ypal.com", "xn--pypal-4ve.com", "xn--pypal-4ve.com"},
        {"a b", "", ""}, {"a%b", "", ""}, {"a\xFF", "", ""}, {"a\uFFFD", "", ""}, {"xn--a", "", ""}, {"xn--abc-", "", ""}, {"xn---a", "", ""}, {"xn--ä-", "", ""}, {"xn--😀xn--a", "", ""}, {"\xED\xA0\x80", "", ""}, {"\u00AD", "", ""}};
    for (const auto& h : hosts) {
        std::string out;
        CHECK(utf8::host_to_ascii(h.host, out) == (h.ascii[0] != 0) && out == h.ascii && utf8::host_for_display(out) == h.shown, "%s: %s", h.host, out.c_str());
    }
    return count;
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
    test_text();
    const size_t texts = test_graphemes(db, tests + "/GraphemeBreakTest.txt"), emoji = test_emoji(db, tests + "/emoji-test.txt");
    printf("Words, sentences and lines of %zu texts are right\n", test_segments(tests));
    printf("Writing direction of %zu lines is right\n", test_bidi(tests));
    printf("Runs of scripts, and %zu forms of joined letters are right\n", test_shaping(db));
    printf("Case of %zu letters is right\n", test_case(db));
    printf("Normalization of %zu lines is right\n", test_normalization(dir + "/NormalizationTest.txt"));
    printf("%zu names of hosts are right\n", test_hosts(db, dir, tests));
    printf("Graphemes of %zu texts and %zu sequences of Emoji are right\n", texts, emoji);
}
