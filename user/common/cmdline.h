// Shared /proc/cmdline reader and exact token parser (no fixed 256-byte truncation)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/read_all.h"

namespace usr {

// Reads the full /proc/cmdline into `out` (NUL-terminated).
inline bool read_cmdline(abi::IoRing& ring, Vec<char>& out) {
    out.clear();
    if (!read_all(ring, "/proc/cmdline", out)) return false;
    while (!out.empty() && (out.back() == '\0' || out.back() == '\n' || out.back() == '\r')) out.pop();
    return out.push('\0');
}

// Invokes `fn(tok, len)` for every whitespace-separated token in `cmdline`.
template <typename Fn>
inline void for_each_cmdline_token(const char* cmdline, Fn&& fn) {
    if (!cmdline) return;
    const char* p = cmdline;
    while (*p) {
        while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') ++p;
        if (!*p) break;
        const char* e = p;
        while (*e && *e != ' ' && *e != '\t' && *e != '\r' && *e != '\n') ++e;
        fn(p, static_cast<size_t>(e - p));
        p = e;
    }
}

// Exact whitespace-delimited token check (unlike prefix match, "foo=bar" does not match "foo").
inline bool cmdline_has_token(const char* cmdline, const char* token) {
    const size_t tlen = cstr_len(token);
    bool found = false;
    for_each_cmdline_token(cmdline, [&](const char* tok, size_t len) {
        if (len == tlen && __builtin_memcmp(tok, token, tlen) == 0) found = true;
    });
    return found;
}

// Extracts the value of the last `key=value` token (where `key_eq` includes the trailing '=').
inline bool cmdline_value(const char* cmdline, const char* key_eq, const char*& val_out, size_t& len_out) {
    const size_t klen = cstr_len(key_eq);
    bool found = false;
    for_each_cmdline_token(cmdline, [&](const char* tok, size_t len) {
        if (len >= klen && __builtin_memcmp(tok, key_eq, klen) == 0) {
            val_out = tok + klen;
            len_out = len - klen;
            found = true;
        }
    });
    return found;
}

// tag as a whole word of /proc/cmdline, e.g. "intel_gen6_modeset=1"
inline bool cmdline_has(abi::IoRing& ring, const char* tag) {
    Vec<char> text;
    if (!read_cmdline(ring, text)) return false;
    return cmdline_has_token(text.data(), tag);
}

} // namespace usr
