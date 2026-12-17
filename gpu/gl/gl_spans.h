// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "gl/gl_int.h"

namespace glint {

// Changed byte ranges of a buffer, ascending, with more than gap bytes between them. Usable when zeroed.
struct Spans {
    struct Span { size_t lo, hi; };
    DynArray<Span> v;
    size_t slack;

    static constexpr size_t kGap = 512, kMany = 1024;

    size_t gap() const { return slack ? slack : kGap; } // closer ranges cost less together than as two commands

    bool add(size_t lo, size_t hi) {
        size_t i = 0, end = v.count;
        while (i < end) { // the first range that ends at lo or later
            const size_t mid = i + (end - i) / 2u;
            if (v[mid].hi + gap() < lo) i = mid + 1u;
            else end = mid;
        }
        size_t k = i;
        for (; k < v.count && v[k].lo <= hi + gap(); ++k) {
            if (v[k].lo < lo) lo = v[k].lo;
            if (v[k].hi > hi) hi = v[k].hi;
        }
        const size_t tail = v.count - k;
        if (k == i && !v.resize(v.count + 1u)) return false;
        if (k != i + 1u && tail) __builtin_memmove(v.data + i + 1u, v.data + k, tail * sizeof(Span));
        v[i] = {lo, hi};
        v.count = i + 1u + tail;
        while (v.count > kMany) widen();
        return true;
    }

    void clear() { v.count = 0, slack = 0; }
    void release() { v.release(), slack = 0; }

private:
    // Many ranges join over larger gaps, which keeps add() short
    void widen() {
        slack = gap() * 2u;
        size_t n = 0;
        for (size_t i = 1; i < v.count; ++i) {
            if (v[i].lo <= v[n].hi + slack) v[n].hi = v[i].hi;
            else v[++n] = v[i];
        }
        v.count = n + 1u;
    }
};

} // namespace glint
