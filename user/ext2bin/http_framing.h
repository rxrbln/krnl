// Header fields that say where an HTTP/1.x request ends and whether its connection stays (RFC 9112)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#ifdef KRNL_HOST_TEST
#include <cstring>
#else
#include "libc/string.h"
#endif

inline char ascii_lower(char c) { return c >= 'A' && c <= 'Z' ? static_cast<char>(c + ('a' - 'A')) : c; }

// Text without blanks around it
struct HttpText {
    const char *p, *end;

    HttpText(const char* from, const char* to) : p(from), end(to) {
        while (p < end && (*p == ' ' || *p == '\t')) ++p;
        while (end > p && (end[-1] == ' ' || end[-1] == '\t')) --end;
    }
    bool is(const char* lower) const {
        const char* q = p;
        while (q < end && *lower && ascii_lower(*q) == *lower) ++q, ++lower;
        return q == end && !*lower;
    }
};

inline bool http_token(const char* p, const char* end) {
    static constexpr char kChars[] = "abcdefghijklmnopqrstuvwxyz0123456789!#$%&'*+-.^_`|~";
    for (; p < end; ++p)
        if (!memchr(kChars, ascii_lower(*p), sizeof(kChars) - 1)) return false;
    return true;
}

// False for what two servers could read differently, and for a request with a body, which GET and HEAD have no use for
inline bool parse_http_framing(const char* p, const char* end, bool& keep_alive, bool once) {
    bool length_seen = false, close_seen = false;
    while (p < end) {
        const char* nl = static_cast<const char*>(memchr(p, '\n', static_cast<size_t>(end - p)));
        if (!nl) return false;
        const char *const line = p, *const stop = nl > p && nl[-1] == '\r' ? nl - 1 : nl;
        p = nl + 1;
        if (stop == line) continue;
        const char* colon = static_cast<const char*>(memchr(line, ':', static_cast<size_t>(stop - line)));
        if (!colon || colon == line || !http_token(line, colon)) return false; // a continued line starts with a blank
        for (const char* c = colon; c < stop; ++c) {
            const unsigned char ch = static_cast<unsigned char>(*c);
            if ((ch < 0x20u && ch != '\t') || ch == 0x7Fu) return false;
        }
        const HttpText name(line, colon), value(colon + 1, stop);
        if (name.is("transfer-encoding")) return false;
        if (name.is("content-length")) {
            if (length_seen || !value.is("0")) return false;
            length_seen = true;
        } else if (name.is("connection")) {
            bool keep = false;
            for (const char* v = value.p; v < value.end;) {
                const char* comma = static_cast<const char*>(memchr(v, ',', static_cast<size_t>(value.end - v)));
                const HttpText option(v, comma ? comma : value.end);
                close_seen |= option.is("close"), keep |= option.is("keep-alive");
                v = comma ? comma + 1 : value.end;
            }
            if (close_seen) keep_alive = false;
            else if (keep && !once) keep_alive = true;
        }
    }
    return true;
}
