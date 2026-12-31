// Multibyte characters (UTF-8) and wide characters
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/utf8.h"
#include "libc/errno.h"
#include "libc/stdlib.h"
#include "libc/wchar.h"

static_assert(sizeof(wchar_t) == 4, "a wide character holds any character");

namespace {

constexpr size_t kBad = static_cast<size_t>(-1), kIncomplete = static_cast<size_t>(-2);

size_t to_wide(wchar_t* wc, const char* s, size_t n, mbstate_t& st) {
    for (size_t used = 0; used < n;) {
        st.bytes[st.count++] = static_cast<unsigned char>(s[used++]);
        const utf8::Sequence q = utf8::sequence(reinterpret_cast<const char*>(st.bytes), st.count);
        if (q.cut) continue;
        st.count = 0;
        if (q.c == utf8::kInvalid) return errno = EILSEQ, kBad;
        if (wc) *wc = static_cast<wchar_t>(q.c);
        return q.c == 0 ? 0 : used;
    }
    return kIncomplete;
}

} // namespace

extern "C" {

int mbsinit(const mbstate_t* state) { return !state || state->count == 0; }

size_t mbrtowc(wchar_t* wc, const char* s, size_t n, mbstate_t* state) {
    static thread_local mbstate_t own;
    mbstate_t& st = state ? *state : own;
    if (s) return to_wide(wc, s, n, st);
    return to_wide(nullptr, "", 1, st);
}

size_t mbrlen(const char* s, size_t n, mbstate_t* state) {
    static thread_local mbstate_t own;
    return mbrtowc(nullptr, s, n, state ? state : &own);
}

size_t wcrtomb(char* s, wchar_t wc, mbstate_t* state) {
    if (state) state->count = 0;
    if (!s) return 1;
    const uint32_t c = static_cast<uint32_t>(wc);
    if (c > 0x10FFFFu || (c >= 0xD800u && c <= 0xDFFFu)) return errno = EILSEQ, kBad;
    return utf8::encode(c, s);
}

size_t mbsrtowcs(wchar_t* dst, const char** src, size_t len, mbstate_t* state) {
    static thread_local mbstate_t own;
    mbstate_t& st = state ? *state : own;
    const char* s = *src;
    size_t n = 0;
    for (; !dst || n < len; ++n) {
        const size_t used = to_wide(dst ? dst + n : nullptr, s, utf8::kMostBytes, st);
        if (used == kBad) {
            if (dst) *src = s;
            return kBad;
        }
        if (used == 0) {
            if (dst) *src = nullptr;
            return n;
        }
        s += used;
    }
    *src = s;
    return n;
}

size_t wcsrtombs(char* dst, const wchar_t** src, size_t len, mbstate_t* state) {
    const wchar_t* s = *src;
    size_t n = 0;
    for (;; ++s) {
        char b[utf8::kMostBytes];
        const size_t bytes = wcrtomb(b, *s, state);
        if (bytes == kBad) {
            if (dst) *src = s;
            return kBad;
        }
        if (dst && n + bytes > len) break;
        if (dst) __builtin_memcpy(dst + n, b, bytes);
        if (*s == 0) {
            if (dst) *src = nullptr;
            return n;
        }
        n += bytes;
    }
    *src = s;
    return n;
}

wint_t btowc(int c) { return c >= 0 && c < 0x80 ? static_cast<wint_t>(c) : WEOF; }
int    wctob(wint_t c) { return c < 0x80u ? static_cast<int>(c) : -1; }

size_t wcslen(const wchar_t* s) {
    size_t n = 0;
    while (s[n] != 0) ++n;
    return n;
}

int wcwidth(wchar_t wc) {
    const uint32_t c = static_cast<uint32_t>(wc);
    if (c == 0) return 0;
    return c > 0x10FFFFu || utf8::is_control(c) ? -1 : utf8::width(c);
}

int wcswidth(const wchar_t* s, size_t n) {
    utf8::Columns columns;
    uint32_t sum = 0;
    for (size_t i = 0; i < n && s[i] != 0; ++i) {
        if (wcwidth(s[i]) < 0) return -1;
        sum += columns.feed(static_cast<uint32_t>(s[i]));
    }
    return static_cast<int>(sum);
}

int mbtowc(wchar_t* wc, const char* s, size_t n) {
    if (!s) return 0;
    mbstate_t st{};
    const size_t used = to_wide(wc, s, n, st);
    if (used == kIncomplete) errno = EILSEQ;
    return used >= kIncomplete ? -1 : static_cast<int>(used);
}

int mblen(const char* s, size_t n) { return mbtowc(nullptr, s, n); }

int wctomb(char* s, wchar_t wc) { return s ? static_cast<int>(wcrtomb(s, wc, nullptr)) : 0; }

size_t mbstowcs(wchar_t* dst, const char* src, size_t len) {
    mbstate_t st{};
    return mbsrtowcs(dst, &src, len, &st);
}

size_t wcstombs(char* dst, const wchar_t* src, size_t len) { return wcsrtombs(dst, &src, len, nullptr); }

} // extern "C"
