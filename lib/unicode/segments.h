// Where words, sentences (UAX 29) and lines (UAX 14) end. Languages that need a dictionary are split by character
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "copy.h"

#ifndef LIB_UNICODE_SEGMENTS_H
#define LIB_UNICODE_SEGMENTS_H

#include "case.h"
#include "data/segments.h"

namespace utf8 {

namespace data {

constexpr const Segment& segment(uint32_t c) { return kSegments[SegmentTable::at(c)]; }

template <class T, class... U> constexpr bool any(T v, U... of) { return ((v == of) || ...); }

constexpr bool skipped(WordBreak w) { return any(w, WordBreak::Extend, WordBreak::FO, WordBreak::ZWJ); }
constexpr bool letter(WordBreak w) { return any(w, WordBreak::LE, WordBreak::HL); }
constexpr bool newline(WordBreak w) { return any(w, WordBreak::CR, WordBreak::LF, WordBreak::NL); }

} // namespace data

// Offsets are of bytes. The time is that for the characters gone over.

struct Word {
    size_t from, to;
    bool   letters; // or digits, not spaces and punctuation
};

// The word, space or punctuation that begins at `pos`, which is the start of the text or the end of another one
constexpr Word next_word(const char* s, size_t n, size_t pos) {
    using W = data::WordBreak;
    using data::any, data::letter, data::newline, data::skipped;
    if (pos >= n) return {n, n, false};
    const char *p = s + pos, *const end = s + n;
    W before = W::XX, a = W::XX, raw = W::XX; // without the marks behind them; raw: with those
    bool begun = false, letters = false, odd = false;
    while (p < end) {
        const char* const from = p;
        const data::Segment& next = data::segment(take_wtf(p, end));
        const W b = next.word;
        const auto after = [&] { // the next one that counts
            for (const char* q = p; q < end;)
                if (const W w = data::segment(take_wtf(q, end)).word; !skipped(w)) return w;
            return W::XX;
        };
        const auto joins = [&] {
            if (raw == W::CR && b == W::LF) return true;                                                     // WB3
            if (newline(a) || newline(b)) return false;                                                      // WB3a, WB3b
            if (raw == W::ZWJ && next.flags & data::kPictogram) return true;                                 // WB3c
            if ((raw == W::WSegSpace && b == W::WSegSpace) || skipped(b)) return true;                       // WB3d, WB4
            if (letter(a) && (letter(b) || (any(b, W::ML, W::MB, W::SQ) && letter(after())))) return true;   // WB5, WB6
            if (letter(before) && any(a, W::ML, W::MB, W::SQ) && letter(b)) return true;                     // WB7
            if (a == W::HL && (b == W::SQ || (b == W::DQ && after() == W::HL))) return true;                 // WB7a, WB7b
            if (before == W::HL && a == W::DQ && b == W::HL) return true;                                    // WB7c
            if ((a == W::NU || letter(a)) && (b == W::NU || (a == W::NU && letter(b)))) return true;         // WB8 to WB10
            if (before == W::NU && any(a, W::MN, W::MB, W::SQ) && b == W::NU) return true;                   // WB11
            if (a == W::NU && any(b, W::MN, W::MB, W::SQ) && after() == W::NU) return true;                  // WB12
            if (a == W::KA && b == W::KA) return true;                                                       // WB13
            if (b == W::EX && (letter(a) || any(a, W::NU, W::KA, W::EX))) return true;                       // WB13a
            if (a == W::EX && (letter(b) || any(b, W::NU, W::KA))) return true;                              // WB13b
            return odd && b == W::RI;                                                                        // WB15, WB16
        };
        if (begun && !joins()) return {pos, static_cast<size_t>(from - s), letters};
        letters = letters || (next.flags & data::kLetter) != 0;
        raw = b;
        if (begun && skipped(b)) continue;
        odd = b == W::RI && !odd;
        before = a, a = b, begun = true;
    }
    return {pos, n, letters};
}

// The one around `pos`, the last one for the end of the text. Goes there from the start of the text
constexpr Word word_at(const char* s, size_t n, size_t pos) {
    Word w = next_word(s, n, 0);
    while (w.to <= pos && w.to < n) w = next_word(s, n, w.to);
    return w;
}

// The end of the sentence that begins at `pos`, which is the start of the text or the end of another one
constexpr size_t next_sentence(const char* s, size_t n, size_t pos) {
    using S = data::SentenceBreak;
    using data::any;
    if (pos >= n) return n;
    const char *p = s + pos, *const end = s + n;
    enum { No, Term, Close, Space } place = No; // behind a terminator, what closes it, and spaces
    bool full_stop = false, begun = false;
    S before = S::XX, a = S::XX, raw = S::XX;
    while (p < end) {
        const char* const from = p;
        const S b = data::segment(take_wtf(p, end)).sentence;
        const auto small_ahead = [&] {
            for (const char* q = from; q < end;) {
                const S w = data::segment(take_wtf(q, end)).sentence;
                if (any(w, S::LE, S::UP, S::LO, S::SE, S::CR, S::LF, S::ST, S::AT)) return w == S::LO;
            }
            return false;
        };
        const auto joins = [&] {
            if (any(raw, S::SE, S::CR, S::LF)) return raw == S::CR && b == S::LF;                  // SB3, SB4
            if (any(b, S::EX, S::FO) || place == No) return true;                                  // SB5, SB998
            if (full_stop && place == Term && b == S::NU) return true;                             // SB6
            if (full_stop && place == Term && any(before, S::UP, S::LO) && b == S::UP) return true; // SB7
            if (any(b, S::SC, S::ST, S::AT, S::SP, S::SE, S::CR, S::LF)) return true;              // SB8a, SB9, SB10
            if (place != Space && b == S::CL) return true;                                         // SB9
            return full_stop && small_ahead();                                                     // SB8, SB11
        };
        if (begun && !joins()) return static_cast<size_t>(from - s);
        raw = b;
        if (begun && any(b, S::EX, S::FO)) continue;
        if (any(b, S::AT, S::ST)) place = Term, full_stop = b == S::AT;
        else if (place != No && b == S::SP) place = Space;
        else if (any(place, Term, Close) && b == S::CL) place = Close;
        else if (!any(b, S::SE, S::CR, S::LF)) place = No;
        before = a, a = b, begun = true;
    }
    return n;
}

// Goes through the places where a line can or must end, at last the end of the text:
// for (LineBreaks b(s, n); b.next(); from = b.at()) piece(from, b.at(), b.must());
class LineBreaks {
public:
    constexpr LineBreaks(const char* s, size_t n) : _s(s), _p(s), _end(s + n) {
        for (size_t i = 1; i < kAhead; ++i) _u[i] = read(); // nothing is before the first one
    }
    constexpr size_t at() const { return _at; }
    constexpr bool   must() const { return _must; }
    constexpr bool   next() {
        while (_u[1].line != Line::XX) {
            const End end = behind();
            const bool last = _u[2].line == Line::XX;
            _at = _u[2].at;
            for (size_t i = 1; i < kAhead; ++i) _u[i - 1] = _u[i];
            _u[kAhead - 1] = read();
            _must = last || end == End::Must;
            if (last || end != End::No) return true;
        }
        return false;
    }

private:
    using Line = data::Line;
    enum class End : uint8_t { No, Can, Must };
    struct Unit { // a character with the marks behind it
        size_t  at = 0;
        Line    line = Line::XX; // of the start and end of the text
        uint8_t flags = 0;
        bool    dotted = false, joined = false; // U+25CC; the last mark is a ZWJ
        constexpr bool wide() const { return (flags & data::kWide) != 0; }
        constexpr bool aksara() const { return line == Line::AK || line == Line::AS || dotted; }
    };

    static constexpr bool letter(Line l) { return l == Line::AL || l == Line::HL; }
    static constexpr bool hangul(Line l) { return data::any(l, Line::JL, Line::JV, Line::JT, Line::H2, Line::H3); }
    static constexpr bool hard(Line l) { return data::any(l, Line::BK, Line::CR, Line::LF, Line::NL); }
    static constexpr bool mark(Line l) { return l == Line::CM || l == Line::ZWJ; }

    constexpr Unit read() {
        Unit u;
        u.at = static_cast<size_t>(_p - _s);
        if (_p == _end) return u;
        const uint32_t c = take_wtf(_p, _end);
        const data::Segment& first = data::segment(c);
        if (mark(first.line)) u.line = Line::AL, u.joined = first.line == Line::ZWJ; // LB10
        else u.line = first.line, u.flags = first.flags, u.dotted = c == 0x25CCu;
        if (hard(u.line) || u.line == Line::SP || u.line == Line::ZW) return u;
        while (_p < _end) { // LB9
            if (!(static_cast<uint8_t>(*_p) & 0x80u) && static_cast<uint8_t>(*_p) >= 0x20u && *_p != 0x7F) break;
            const char* q = _p;
            const Line l = data::segment(take_wtf(q, _end)).line;
            if (!mark(l)) break;
            u.joined = l == Line::ZWJ, _p = q;
        }
        return u;
    }

    // Takes _u[1] in, and says what is behind it
    constexpr End behind() {
        using L = Line;
        using data::any;
        const Unit &prior = _u[0], &x = _u[1], &y = _u[2];
        const L before = prior.line, a = x.line, b = y.line, c = _u[3].line, d = _u[4].line;
        const bool spaces = a == L::SP;
        if (!spaces) {
            _word = a;
            _opens = a == L::QU && x.flags & data::kInitialQuote && (before == L::XX || hard(before) || any(before, L::OP, L::QU, L::GL, L::SP, L::ZW));
        }
        const bool closed = _number && any(a, L::CL, L::CP);
        _number = a == L::NU || (_number && any(a, L::SY, L::IS));
        _odd = a == L::RI && !_odd;
        if (b == L::XX) return End::Must;                                                                    // LB3
        if (hard(a)) return a == L::CR && b == L::LF ? End::No : End::Must;                                  // LB4, LB5
        if (hard(b) || any(b, L::SP, L::ZW)) return End::No;                                                 // LB6, LB7
        if (_word == L::ZW) return End::Can;                                                                 // LB8
        if (x.joined || a == L::WJ || b == L::WJ || a == L::GL) return End::No;                              // LB8a, LB11, LB12
        if (b == L::GL && !any(a, L::SP, L::HY, L::HH)) return End::No;                                      // LB12a
        if (any(b, L::CL, L::CP, L::EX, L::SY) || _word == L::OP || _opens) return End::No;                  // LB13 to LB15a
        if (b == L::QU && y.flags & data::kFinalQuote && (hard(c) || any(c, L::XX, L::SP, L::GL, L::WJ, L::CL, L::QU, L::CP, L::EX, L::IS, L::SY, L::ZW)))
            return End::No;                                                                                  // LB15b
        if (b == L::IS) return spaces && c == L::NU ? End::Can : End::No;                                    // LB15c, LB15d
        if (any(_word, L::CL, L::CP) && b == L::NS) return End::No;                                          // LB16
        if (_word == L::B2 && b == L::B2) return End::No;                                                    // LB17
        if (spaces) return End::Can;                                                                         // LB18
        if (b == L::QU && (!(y.flags & data::kInitialQuote) || !x.wide() || !_u[3].wide())) return End::No;  // LB19, LB19a
        if (a == L::QU && (!(x.flags & data::kFinalQuote) || !y.wide() || !prior.wide())) return End::No;
        if (a == L::CB || b == L::CB) return End::Can;                                                       // LB20
        if (any(a, L::HY, L::HH) && letter(b) && (hard(before) || any(before, L::XX, L::SP, L::ZW, L::CB, L::GL))) return End::No; // LB20a
        if (any(b, L::BA, L::HH, L::HY, L::NS) || a == L::BB) return End::No;                                // LB21
        if (before == L::HL && any(a, L::HY, L::HH) && b != L::HL) return End::No;                           // LB21a
        if ((a == L::SY && b == L::HL) || b == L::IN) return End::No;                                        // LB21b, LB22
        if ((letter(a) && b == L::NU) || (a == L::NU && letter(b))) return End::No;                          // LB23
        if ((a == L::PR && any(b, L::ID, L::EB, L::EM)) || (any(a, L::ID, L::EB, L::EM) && b == L::PO)) return End::No; // LB23a
        if ((any(a, L::PR, L::PO) && letter(b)) || (letter(a) && any(b, L::PR, L::PO))) return End::No;      // LB24
        if ((closed || _number) && any(b, L::PO, L::PR)) return End::No;                                     // LB25
        if (any(a, L::PO, L::PR) && b == L::OP && (c == L::NU || (c == L::IS && d == L::NU))) return End::No;
        if (b == L::NU && (_number || any(a, L::PO, L::PR, L::HY, L::IS))) return End::No;
        if (a == L::JL && any(b, L::JL, L::JV, L::H2, L::H3)) return End::No;                                // LB26
        if ((any(a, L::JV, L::H2) && any(b, L::JV, L::JT)) || (any(a, L::JT, L::H3) && b == L::JT)) return End::No;
        if ((hangul(a) && b == L::PO) || (a == L::PR && hangul(b))) return End::No;                          // LB27
        if (letter(a) && letter(b)) return End::No;                                                          // LB28
        if (a == L::AP && y.aksara()) return End::No;                                                        // LB28a
        if (x.aksara() && (any(b, L::VF, L::VI) || (y.aksara() && c == L::VF))) return End::No;
        if (a == L::VI && prior.aksara() && (b == L::AK || y.dotted)) return End::No;
        if (a == L::IS && letter(b)) return End::No;                                                         // LB29
        if ((letter(a) || a == L::NU) && b == L::OP && !y.wide()) return End::No;                            // LB30
        if (a == L::CP && !x.wide() && (letter(b) || b == L::NU)) return End::No;
        if (_odd && b == L::RI) return End::No;                                                              // LB30a
        if (b == L::EM && (a == L::EB || x.flags & data::kFuturePicture)) return End::No;                    // LB30b
        return End::Can;                                                                                     // LB31
    }

    static constexpr size_t kAhead = 5;
    const char * _s, *_p, *_end;
    Unit         _u[kAhead]{}; // the one before, the one at hand, and three behind it
    size_t       _at = 0;
    Line         _word = Line::XX; // the last one but for spaces
    bool         _must = false, _number = false, _opens = false, _odd = false; // a number, an opening quote, half a flag ends there
};

// The first letter of each word in title case, as put(bytes, count)
template <class Put> constexpr void capitalize(const char* s, size_t n, Put&& put, Language language = Language::Other) {
    data::Writer out(put);
    for (size_t at = 0; at < n;) {
        const Word word = next_word(s, n, at);
        const char *p = s + at, *const end = s + word.to;
        const uint32_t c = take_wtf(p, end);
        if (word.letters && c != kInvalid) {
            uint32_t to[3]{};
            if (language == Language::Turkish && c == 'i') out.add(0x130u);
            else for (size_t i = 0, count = full_title(c, to); i < count; ++i) out.add(to[i]);
        } else {
            p = s + at;
        }
        out.add(p, static_cast<size_t>(end - p));
        at = word.to;
    }
    out.flush();
}

} // namespace utf8

#endif
