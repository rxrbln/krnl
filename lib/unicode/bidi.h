// Writing direction: the Unicode Bidirectional Algorithm (UAX 9), which says where right-to-left text goes in a line
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "copy.h"

#ifndef LIB_UNICODE_BIDI_H
#define LIB_UNICODE_BIDI_H

#include "properties.h"

#include <string_view>
#include <utility>
#include <vector>

namespace utf8 {

enum class Direction : uint8_t { Left, Right, Auto }; // what the text runs from: left to right, right to left, or as its first letter does

namespace data {

template <class... C> constexpr uint32_t classes(C... c) { return ((1u << static_cast<unsigned>(c)) | ...); }
constexpr bool in(Bidi b, uint32_t set) { return (set >> static_cast<unsigned>(b) & 1u) != 0; }

inline constexpr uint32_t kStrong    = classes(Bidi::L, Bidi::R, Bidi::AL);
inline constexpr uint32_t kIsolates  = classes(Bidi::LRI, Bidi::RLI, Bidi::FSI); // that begin one
inline constexpr uint32_t kEmbedding = classes(Bidi::LRE, Bidi::RLE, Bidi::LRO, Bidi::RLO);
inline constexpr uint32_t kRemoved   = kEmbedding | classes(Bidi::PDF, Bidi::BN); // by rule X9
inline constexpr uint32_t kNeutral   = kIsolates | classes(Bidi::B, Bidi::S, Bidi::WS, Bidi::ON, Bidi::PDI);
inline constexpr uint32_t kBlank     = kIsolates | kRemoved | classes(Bidi::WS, Bidi::PDI); // rule L1

// No byte below begins a character that goes from right to left or changes a level: those start with U+0590
constexpr bool all_left(const char* s, size_t n) {
    for (size_t i = 0; i < n; ++i)
        if (static_cast<uint8_t>(s[i]) >= 0xD6u) return false;
    return true;
}

} // namespace data

// Left or Right, Auto if no letter says it (rules P2 and P3, and dir=auto). Goes as far as the first letter that counts
inline Direction first_strong(std::string_view text) {
    size_t depth = 0; // of isolates
    for (const char *p = text.data(), *end = p + text.size(); p < end;) {
        const Bidi b = bidi(take_wtf(p, end));
        if (b == Bidi::B) break;
        if (data::in(b, data::kIsolates)) ++depth;
        else if (b == Bidi::PDI) depth -= depth != 0;
        else if (depth == 0 && data::in(b, data::kStrong)) return b == Bidi::L ? Direction::Left : Direction::Right;
    }
    return Direction::Auto;
}

// One paragraph, with all its lines. The caller keeps the text. All offsets are of its bytes.
// The time to make it is that for its characters; text without right-to-left letters and control characters takes no memory.
class Paragraph {
public:
    struct Run { // characters of one direction; they stay in the order in which they are read
        size_t  from, to;
        uint8_t level;
        bool    right() const { return (level & 1u) != 0; } // from right to left, with mirrored()
    };

    Paragraph(std::string_view text, Direction base) : _text(text) {
        if (base == Direction::Auto) base = data::all_left(text.data(), text.size()) ? Direction::Left : first_strong(text);
        _base = base == Direction::Right ? 1 : 0;
        if (_base != 0 || !data::all_left(text.data(), text.size())) resolve();
    }

    bool    plain() const { return _levels.empty() && _base == 0; } // all of it from left to right
    uint8_t base() const { return _base; }
    // Of the character that has the byte, before a line ends: spaces at the end of a line have the base level. Beyond the end the base level
    uint8_t level(size_t at) const { return at < _levels.size() ? _levels[at] : _base; }

    // Calls run(Run) from left to right for a line, which has the bytes from `from` up to `to`, both where characters begin.
    // The line break and spaces that the layout drops at the end may be left out. The time is that for the bytes, and for the runs at each level
    template <class F> void line(size_t from, size_t to, F&& run) const {
        if (to > _text.size()) to = _text.size();
        if (from >= to) return;
        if (_levels.empty()) return run(Run{from, to, _base});
        size_t end = to; // rule L1: blanks at the end of the line
        while (end > from) {
            const size_t at = from + last_start(_text.data() + from, end - from);
            const char*  p  = _text.data() + at;
            if (!data::in(bidi(take_wtf(p, _text.data() + end)), data::kBlank)) break;
            end = at;
        }
        std::vector<Run> runs;
        uint8_t highest = 0, lowest = 255;
        const auto add = [&](size_t a, size_t b, uint8_t level) {
            if (!runs.empty() && runs.back().level == level) runs.back().to = b;
            else runs.push_back({a, b, level});
            if (level > highest) highest = level;
            if ((level & 1u) != 0 && level < lowest) lowest = level;
        };
        for (size_t a = from; a < end;) {
            size_t b = a + 1;
            while (b < end && _levels[b] == _levels[a]) ++b;
            add(a, b, _levels[a]);
            a = b;
        }
        if (end < to) add(end, to, _base);
        for (unsigned level = highest; level >= lowest; --level) // rule L2
            for (size_t a = 0; a < runs.size();) {
                size_t b = a;
                while (b < runs.size() && runs[b].level >= level) ++b;
                for (size_t i = a, j = b; i + 1 < j;) std::swap(runs[i++], runs[--j]);
                a = b + 1;
            }
        for (const Run& r : runs) run(r);
    }

private:
    static constexpr uint32_t kAround   = data::kIsolates | data::classes(Bidi::PDI);
    static constexpr size_t   kNone     = ~size_t{0};
    static constexpr uint8_t  kDeepest  = 125; // max_depth of the standard
    static constexpr size_t   kBrackets = 63;  // that wait for their partner, by rule BD16

    struct Char {
        uint32_t c;
        Bidi     bidi;  // from the table
        Bidi     now;   // as the rules change it
        uint8_t  level;
    };
    enum class Bracket { None, Open, Close };

    static Bidi direction(unsigned level) { return (level & 1u) != 0 ? Bidi::R : Bidi::L; }
    static uint32_t same(uint32_t c) { return c == 0x2329u ? 0x3008u : c == 0x232Au ? 0x3009u : c; } // by their decompositions
    // Bidi_Paired_Bracket_Type of a neutral character: the brackets by category that have a mirrored partner
    static Bracket bracket(uint32_t c) {
        const Category k = category(c);
        return (k != Category::Ps && k != Category::Pe) || mirrored(c) == c ? Bracket::None : k == Category::Ps ? Bracket::Open : Bracket::Close;
    }

    void resolve() {
        std::vector<Char> chars;
        chars.reserve(_text.size());
        uint32_t seen = 0;
        for (const char *p = _text.data(), *end = p + _text.size(); p < end;) {
            const uint32_t c = take_wtf(p, end);
            const Bidi     b = bidi(c);
            chars.push_back({c, b, b, _base});
            seen |= data::classes(b);
        }
        if (_base == 0 && (seen & (data::kEmbedding | data::kIsolates | data::classes(Bidi::R, Bidi::AL, Bidi::AN))) == 0) return;

        std::vector<size_t> partner(chars.size(), kNone); // the PDI of each isolate that has one, and the other way round
        explicit_levels(chars, partner);
        sequences(chars, partner);

        // What the rules removed goes with the character before it; rule L1 for separators
        uint8_t level = _base;
        size_t  blank = 0;
        for (size_t i = 0; i < chars.size(); ++i) {
            if (data::in(chars[i].bidi, data::kRemoved)) chars[i].level = level;
            level = chars[i].level;
            if (data::in(chars[i].bidi, data::classes(Bidi::B, Bidi::S)))
                for (; blank <= i; ++blank) chars[blank].level = _base;
            else if (!data::in(chars[i].bidi, data::kBlank)) blank = i + 1;
        }
        _levels.reserve(_text.size());
        const char *p = _text.data(), *const end = p + _text.size();
        for (const Char& c : chars) {
            const char* const from = p;
            take_wtf(p, end);
            _levels.insert(_levels.end(), static_cast<size_t>(p - from), c.level);
        }
    }

    // Rules BD9, P2, P3, and X1 to X8
    void explicit_levels(std::vector<Char>& chars, std::vector<size_t>& partner) const {
        struct Isolate {
            size_t at;
            Bidi   first; // strong character in it, ON if there is none
        };
        std::vector<Isolate> open;
        std::vector<bool>    right(chars.size()); // what is in this FSI goes from right to left
        for (size_t i = 0; i < chars.size(); ++i) {
            const Bidi b = chars[i].bidi;
            if (data::in(b, data::kIsolates)) open.push_back({i, Bidi::ON});
            else if (b == Bidi::B) open.clear();
            else if (open.empty()) continue;
            else if (b == Bidi::PDI) partner[open.back().at] = i, partner[i] = open.back().at, open.pop_back();
            else if (data::in(b, data::kStrong) && open.back().first == Bidi::ON) open.back().first = b, right[open.back().at] = b != Bidi::L;
        }

        struct Status {
            uint8_t level;
            Bidi    override_; // ON if there is none
            bool    isolate;
        };
        Status stack[kDeepest + 2] = {{_base, Bidi::ON, false}};
        size_t top = 0, isolates = 0, lost_isolates = 0, lost_embeddings = 0;
        for (size_t i = 0; i < chars.size(); ++i) {
            Char&      ch = chars[i];
            const Bidi b  = ch.bidi;
            const auto begin = [&](bool to_right, Bidi over, bool isolate) {
                const unsigned level = to_right ? (stack[top].level + 1u) | 1u : (stack[top].level + 2u) & ~1u;
                if (level <= kDeepest && lost_isolates == 0 && lost_embeddings == 0) {
                    isolates += isolate;
                    stack[++top] = {static_cast<uint8_t>(level), over, isolate};
                } else if (isolate) {
                    ++lost_isolates;
                } else if (lost_isolates == 0) {
                    ++lost_embeddings;
                }
            };
            const auto place = [&] {
                ch.level = stack[top].level;
                if (stack[top].override_ != Bidi::ON) ch.now = stack[top].override_;
            };
            switch (b) {
            case Bidi::RLE: begin(true, Bidi::ON, false); break;
            case Bidi::LRE: begin(false, Bidi::ON, false); break;
            case Bidi::RLO: begin(true, Bidi::R, false); break;
            case Bidi::LRO: begin(false, Bidi::L, false); break;
            case Bidi::RLI:
            case Bidi::LRI:
            case Bidi::FSI:
                place();
                begin(b == Bidi::RLI || (b == Bidi::FSI && right[i]), Bidi::ON, true);
                break;
            case Bidi::PDI:
                if (lost_isolates != 0) {
                    --lost_isolates;
                } else if (isolates != 0) {
                    lost_embeddings = 0;
                    while (!stack[top].isolate) --top;
                    --top, --isolates;
                }
                place();
                break;
            case Bidi::PDF:
                if (lost_isolates != 0) break;
                if (lost_embeddings != 0) --lost_embeddings;
                else if (!stack[top].isolate && top != 0) --top;
                break;
            case Bidi::B:
                top = isolates = lost_isolates = lost_embeddings = 0;
                ch.level = _base;
                break;
            case Bidi::BN: break;
            default: place();
            }
        }
    }

    // Rule X10: runs of one level, of which those belong together that an isolate separates
    void sequences(std::vector<Char>& chars, const std::vector<size_t>& partner) const {
        struct Sequence {
            size_t  count;
            uint8_t level, before; // `before`: that of the character in front
        };
        std::vector<Sequence> all;
        std::vector<size_t>   of(chars.size(), kNone);
        size_t last = kNone; // character that no rule removed
        for (size_t i = 0; i < chars.size(); ++i) {
            if (data::in(chars[i].bidi, data::kRemoved)) continue;
            const bool begins = last == kNone || chars[last].level != chars[i].level || chars[last].bidi == Bidi::B;
            if (chars[i].bidi == Bidi::PDI && partner[i] != kNone) {
                of[i] = of[partner[i]];
            } else if (begins) {
                of[i] = all.size();
                all.push_back({0, chars[i].level, last == kNone || chars[last].bidi == Bidi::B ? _base : chars[last].level});
            } else {
                of[i] = of[last];
            }
            ++all[of[i]].count;
            last = i;
        }
        // The characters by sequence
        std::vector<size_t> start(all.size() + 1), list;
        for (size_t s = 0; s < all.size(); ++s) start[s + 1] = start[s] + all[s].count;
        list.resize(start.back());
        std::vector<size_t> next(start.begin(), start.end() - 1);
        for (size_t i = 0; i < chars.size(); ++i)
            if (of[i] != kNone) list[next[of[i]]++] = i;
        std::vector<uint8_t> after(chars.size(), _base); // the level of the character behind
        last = kNone;
        for (size_t i = chars.size(); i-- > 0;) {
            if (data::in(chars[i].bidi, data::kRemoved)) continue;
            if (last != kNone && chars[i].bidi != Bidi::B) after[i] = chars[last].level;
            last = i;
        }
        for (size_t s = 0; s < all.size(); ++s) {
            const size_t  end    = list[start[s + 1] - 1];
            const uint8_t level  = all[s].level, behind = data::in(chars[end].bidi, data::kIsolates) ? _base : after[end];
            const Bidi    before = direction(level > all[s].before ? level : all[s].before), then = direction(level > behind ? level : behind);
            weak(chars, list.data() + start[s], all[s].count, before);
            brackets(chars, list.data() + start[s], all[s].count, level, before);
            neutral(chars, list.data() + start[s], all[s].count, level, before, then);
        }
    }

    // Rules W1 to W7
    static void weak(std::vector<Char>& chars, const size_t* at, size_t n, Bidi before) {
        const auto now = [&](size_t k) -> Bidi& { return chars[at[k]].now; };
        Bidi strong = before, last = before; // last: behind W1 only
        for (size_t k = 0; k < n; ++k) {
            if (now(k) == Bidi::NSM) now(k) = last;                              // W1
            last = data::in(now(k), kAround) ? Bidi::ON : now(k);
            if (data::in(now(k), data::kStrong)) strong = now(k);
            if (now(k) == Bidi::EN && strong == Bidi::AL) now(k) = Bidi::AN;     // W2
            if (now(k) == Bidi::AL) now(k) = Bidi::R;                            // W3
        }
        for (size_t k = 1; k + 1 < n; ++k) {                                     // W4
            const Bidi a = now(k - 1), c = now(k);
            if (a == now(k + 1) && ((a == Bidi::EN && c == Bidi::ES) || ((a == Bidi::EN || a == Bidi::AN) && c == Bidi::CS))) now(k) = a;
        }
        for (size_t k = 0; k < n;) {
            size_t to = k;
            while (to < n && now(to) == Bidi::ET) ++to;
            if (to == k) {
                if (now(k) == Bidi::ES || now(k) == Bidi::CS) now(k) = Bidi::ON; // W6
                ++k;
                continue;
            }
            const bool number = (k != 0 && now(k - 1) == Bidi::EN) || (to < n && now(to) == Bidi::EN);
            for (; k < to; ++k) now(k) = number ? Bidi::EN : Bidi::ON;           // W5, W6
        }
        strong = before;
        for (size_t k = 0; k < n; ++k) {
            if (data::in(now(k), data::kStrong)) strong = now(k);
            else if (now(k) == Bidi::EN && strong == Bidi::L) now(k) = Bidi::L;  // W7
        }
    }

    // What a character counts as between neutral ones: numbers go like letters from right to left. ON for those themselves
    static Bidi side(Bidi b) { return b == Bidi::EN || b == Bidi::AN ? Bidi::R : data::in(b, data::kStrong) ? b : Bidi::ON; }

    // Rule N0
    static void brackets(std::vector<Char>& chars, const size_t* at, size_t n, uint8_t level, Bidi before) {
        struct Open {
            uint32_t close; // the character that it waits for
            size_t   at;
            uint32_t sides; // of the letters behind it
        };
        Open                open[kBrackets];
        size_t              waiting = 0;
        std::vector<size_t> close; // for the place of each opening bracket its partner << 2 | sides, once there is a pair
        for (size_t k = 0; k < n; ++k) {
            const Char& ch = chars[at[k]];
            if (const Bidi b = side(ch.now); b != Bidi::ON) {
                if (waiting != 0) open[waiting - 1].sides |= b == Bidi::L ? 1u : 2u;
                continue;
            }
            if (ch.now != Bidi::ON) continue;
            const Bracket kind = bracket(ch.c);
            if (kind == Bracket::Open) {
                if (waiting == kBrackets) break;
                open[waiting++] = {same(mirrored(ch.c)), k, 0};
            } else if (kind == Bracket::Close) {
                size_t   i     = waiting;
                uint32_t sides = 0;
                while (i != 0 && open[i - 1].close != same(ch.c)) sides |= open[--i].sides;
                if (i == 0) continue;
                const Open& o = open[--i];
                if (close.empty()) close.resize(n);
                sides |= o.sides;
                close[o.at] = k << 2 | sides;
                waiting = i;
                if (waiting != 0) open[waiting - 1].sides |= sides;
            }
        }
        if (close.empty()) return;
        const Bidi     own = direction(level);
        const uint32_t ours = own == Bidi::L ? 1u : 2u;
        const auto     put = [&](size_t k, Bidi b) {
            chars[at[k]].now = b;
            while (++k < n && chars[at[k]].bidi == Bidi::NSM) chars[at[k]].now = b;
        };
        Bidi last = before;
        for (size_t k = 0; k < n; ++k) {
            if (const uint32_t sides = close[k] & 3u; sides != 0) {
                const Bidi b = (sides & ours) != 0 ? own : last;
                put(k, b), put(close[k] >> 2, b);
            }
            if (const Bidi b = side(chars[at[k]].now); b != Bidi::ON) last = b;
        }
    }

    // Rules N1, N2, I1 and I2
    static void neutral(std::vector<Char>& chars, const size_t* at, size_t n, uint8_t level, Bidi before, Bidi behind) {
        Bidi last = before;
        for (size_t k = 0; k < n;) {
            size_t to = k;
            while (to < n && data::in(chars[at[to]].now, data::kNeutral)) ++to;
            const Bidi next = to < n ? side(chars[at[to]].now) : behind;
            for (; k < to; ++k) chars[at[k]].now = last == next ? last : direction(level);
            if (k < n) last = next, ++k;
        }
        for (size_t k = 0; k < n; ++k) {
            const Bidi b = chars[at[k]].now;
            if ((level & 1u) == 0) chars[at[k]].level = static_cast<uint8_t>(level + (b == Bidi::R ? 1 : b == Bidi::L ? 0 : 2));
            else chars[at[k]].level = static_cast<uint8_t>(level + (b != Bidi::R));
        }
    }

    std::string_view     _text;
    std::vector<uint8_t> _levels; // for each byte, none if all have the base level
    uint8_t              _base = 0;
};

} // namespace utf8

#endif
