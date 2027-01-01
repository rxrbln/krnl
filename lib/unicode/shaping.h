// What a font needs to know before it can show text: runs of one script, and how Arabic letters join
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "copy.h"

#ifndef LIB_UNICODE_SHAPING_H
#define LIB_UNICODE_SHAPING_H

#include "data/joined.h"
#include "properties.h"

// Text is WTF-8, offsets are of its bytes, and the time is that for the characters gone over.
namespace utf8 {

// --- Scripts (UAX 24, 5.1 and 5.2) ---

// Calls put(from, to, script) for parts that can be shown by the rules of one script. Spaces, punctuation and marks go with what is before them,
// at the start with what follows, and a closing bracket with its partner. Common if nothing in the text has a script
template <class Put> constexpr void script_runs(const char* s, size_t n, Put&& put) {
    struct Open {
        uint32_t close  = 0;
        Script   script = Script::Common;
    };
    constexpr size_t kMost = 64; // brackets that are remembered, the last ones
    Open   open[kMost] = {};
    size_t opened = 0, waiting = 0, from = 0;
    Script now = Script::Common;
    for (const char *p = s, *const end = s + n; p < end;) {
        const size_t   at   = static_cast<size_t>(p - s);
        const uint32_t c    = take_wtf(p, end);
        Script         next = script(c);
        if (next == Script::Common || next == Script::Inherited || in_script(c, now)) next = now;
        const Bracket kind = next == now ? bracket(c) : Bracket::None;
        if (kind == Bracket::Open) {
            open[opened++ % kMost] = {bracket_key(mirrored(c)), now};
            if (waiting < kMost) ++waiting;
        } else if (kind == Bracket::Close) {
            size_t back = 1;
            while (back <= waiting && open[(opened - back) % kMost].close != bracket_key(c)) ++back;
            if (back <= waiting) {
                next = open[(opened - back) % kMost].script;
                opened -= back, waiting -= back;
            }
        }
        if (next == now) continue;
        if (now == Script::Common) {
            for (Open& o : open) if (o.script == Script::Common) o.script = next;
        } else {
            put(from, at, now);
            from = at;
        }
        now = next;
    }
    if (from < n) put(from, n, now);
}

// --- Joined letters (Unicode 9.2, ArabicShaping.txt) ---

enum class JoinedForm : uint8_t { Isolated, Final, Initial, Medial };

namespace data {

constexpr bool joins_next(Join j) { return j == Join::L || j == Join::D || j == Join::C; }
constexpr bool joins_last(Join j) { return j == Join::R || j == Join::D || j == Join::C; }
constexpr JoinedForm form(bool last, bool next) {
    return last && next ? JoinedForm::Medial : last ? JoinedForm::Final : next ? JoinedForm::Initial : JoinedForm::Isolated;
}

} // namespace data

// Calls put(at, character, form) for the characters from `from` up to `to`, in the order in which they are read. The text around them
// counts, also if another font shows it: give the whole paragraph, with its control characters. Marks are Isolated, and nothing joins at an isolate
template <class Put> constexpr void joined_forms(const char* s, size_t n, size_t from, size_t to, Put&& put) {
    Join last = Join::U; // the one before that is no mark
    for (size_t at = from < n ? from : n; at != 0;) {
        at = last_start(s, at);
        const char* p = s + at;
        last = joining(take_wtf(p, s + n));
        if (last != Join::T) break;
        last = Join::U;
    }
    const char* ahead = s + (from < n ? from : n); // behind the next one that is no mark
    Join        next  = Join::U;
    for (const char *p = ahead, *const end = s + n, *const stop = s + (to < n ? to : n); p < stop;) {
        const size_t   at = static_cast<size_t>(p - s);
        const uint32_t c  = take_wtf(p, end);
        const Join     j  = joining(c);
        if (j == Join::T) {
            put(at, c, JoinedForm::Isolated);
            continue;
        }
        if (ahead <= p) {
            ahead = p, next = Join::T;
            while (next == Join::T && ahead < end) next = joining(take_wtf(ahead, end));
        }
        put(at, c, data::form(data::joins_last(j) && data::joins_next(last), data::joins_next(j) && data::joins_last(next)));
        last = j;
    }
}

// That of the character which begins at `at`
constexpr JoinedForm joined_form(const char* s, size_t n, size_t at) {
    JoinedForm form = JoinedForm::Isolated;
    joined_forms(s, n, at, at + 1, [&](size_t, uint32_t, JoinedForm f) { form = f; });
    return form;
}

// For fonts without rules of their own: the character that looks like the letter in this form, 0 if there is none
constexpr uint32_t presentation_form(uint32_t c, JoinedForm form) {
    size_t lo = 0, hi = sizeof(data::kJoined) / sizeof(data::kJoined[0]);
    while (lo < hi) {
        const size_t        mid = (lo + hi) / 2;
        const data::Joined& j   = data::kJoined[mid];
        if (j.letter == c) return j.forms[static_cast<size_t>(form)];
        if (j.letter < c) lo = mid + 1;
        else hi = mid;
    }
    return 0;
}

// The one for lam and this alef behind it, by the form of the lam, 0 if it is no alef or the lam does not join it
constexpr uint32_t lam_alef(uint32_t alef, JoinedForm lam) {
    if (lam == JoinedForm::Initial || lam == JoinedForm::Medial)
        for (const data::Joined& j : data::kLamAlef)
            if (j.letter == alef) return j.forms[lam == JoinedForm::Medial];
    return 0;
}

} // namespace utf8

#endif
