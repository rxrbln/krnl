// In-place sort for growable arrays
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/vec.h"

namespace usr {

// Shell sort with the gaps 1, 4, 13, 40, ... (Knuth, TAOCP 3, 5.2.1): O(n^1.5) without recursion or extra memory.
// `less(a, b)` tells whether a comes first.
template <class T, class Less> void sort(T* v, size_t n, Less&& less) {
    size_t gap = 1;
    while (gap < n / 3u) gap = 3u * gap + 1u;
    for (; gap > 0; gap /= 3u) {
        for (size_t i = gap; i < n; ++i) {
            const T tmp = v[i];
            size_t j = i;
            for (; j >= gap && less(tmp, v[j - gap]); j -= gap) v[j] = v[j - gap];
            v[j] = tmp;
        }
    }
}

template <class T, class Less> void sort(Vec<T>& v, Less&& less) { sort(v.data(), v.size(), less); }

} // namespace usr
