// C99 formatted input: scanf/fscanf/sscanf family over strings and FILE streams
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "libc/ctype.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"

#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>

namespace {

struct Input {
    const char* s = nullptr; // string source (nullptr for streams)
    FILE*       f = nullptr;
    size_t      count = 0;   // characters consumed (for %n)

    int get() {
        int c;
        if (s) {
            if (*s == '\0') return EOF;
            c = static_cast<unsigned char>(*s++);
        } else {
            c = fgetc(f);
            if (c == EOF) return EOF;
        }
        ++count;
        return c;
    }
    void unget(int c) {
        if (c == EOF) return;
        --count;
        if (s) --s;
        else ungetc(c, f);
    }
};

// Growable token buffer for numeric conversions.
struct Token {
    char*  p = inl;
    size_t len = 0, cap = sizeof(inl);
    char   inl[64];
    Token() { inl[0] = '\0'; }
    Token(const Token&) = delete;
    Token& operator=(const Token&) = delete;
    ~Token() { if (p != inl) free(p); }
    bool push(char c) {
        if (len + 1 >= cap) {
            const size_t ncap = cap * 2u;
            char* np = static_cast<char*>(malloc(ncap));
            if (!np) return false;
            memcpy(np, p, len);
            if (p != inl) free(p);
            p = np;
            cap = ncap;
        }
        p[len++] = c;
        p[len] = '\0';
        return true;
    }
};

inline bool is_hex(int c) { return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F'); }
inline int lower(int c) { return (c >= 'A' && c <= 'Z') ? c - 'A' + 'a' : c; }

enum Len { kNone, kHH, kH, kL, kLL, kJ, kZ, kT, kLD };

// Reads an integer subject sequence for `base` (0 = auto) into tok, at most `width` chars.
void read_int_token(Input& in, Token& tok, int base, size_t width) {
    size_t left = width ? width : SIZE_MAX;
    int c = in.get();
    if ((c == '+' || c == '-') && left > 0) {
        tok.push(static_cast<char>(c));
        --left;
        c = in.get();
    }
    if (left > 0 && c == '0' && (base == 0 || base == 16)) {
        tok.push('0');
        --left;
        c = in.get();
        if (left > 0 && (c == 'x' || c == 'X')) {
            const int n = in.get();
            if (is_hex(n) && left > 1) {
                tok.push(static_cast<char>(c));
                --left;
                c = n;
                base = 16;
            } else {
                // "0x" not followed by hex digits: only "0" is the subject sequence.
                in.unget(n);
                in.unget(c);
                return;
            }
        } else if (base == 0) {
            base = 8;
        }
    }
    if (base == 0) base = 10;
    while (left > 0 && c != EOF) {
        int d;
        if (c >= '0' && c <= '9') d = c - '0';
        else if (c >= 'a' && c <= 'z') d = c - 'a' + 10;
        else if (c >= 'A' && c <= 'Z') d = c - 'A' + 10;
        else break;
        if (d >= base) break;
        tok.push(static_cast<char>(c));
        --left;
        c = in.get();
    }
    in.unget(c);
}

bool match_word_ci(Input& in, Token& tok, const char* w, size_t& left) {
    for (; *w; ++w) {
        if (left == 0) return false;
        const int c = in.get();
        if (lower(c) != *w) {
            in.unget(c);
            return false;
        }
        tok.push(static_cast<char>(c));
        --left;
    }
    return true;
}

// Reads the longest prefix of a C99 floating point subject sequence (single character pushback).
void read_float_token(Input& in, Token& tok, size_t width) {
    size_t left = width ? width : SIZE_MAX;
    int c = in.get();
    if ((c == '+' || c == '-') && left > 0) {
        tok.push(static_cast<char>(c));
        --left;
        c = in.get();
    }
    if (left == 0) { in.unget(c); return; }
    if (lower(c) == 'i' || lower(c) == 'n') {
        in.unget(c);
        if (lower(c) == 'i') {
            if (match_word_ci(in, tok, "inf", left)) match_word_ci(in, tok, "inity", left);
        } else {
            match_word_ci(in, tok, "nan", left);
        }
        return;
    }
    bool hex = false;
    if (c == '0') {
        tok.push('0');
        --left;
        c = in.get();
        if (left > 0 && (c == 'x' || c == 'X')) {
            tok.push(static_cast<char>(c));
            --left;
            c = in.get();
            hex = true;
        }
    }
    bool dot = false;
    while (left > 0 && c != EOF) {
        if (c == '.' && !dot) {
            dot = true;
        } else if (!(hex ? is_hex(c) : (c >= '0' && c <= '9'))) {
            break;
        }
        tok.push(static_cast<char>(c));
        --left;
        c = in.get();
    }
    if (left > 0 && (hex ? lower(c) == 'p' : lower(c) == 'e')) {
        tok.push(static_cast<char>(c));
        --left;
        c = in.get();
        if (left > 0 && (c == '+' || c == '-')) {
            tok.push(static_cast<char>(c));
            --left;
            c = in.get();
        }
        while (left > 0 && c >= '0' && c <= '9') {
            tok.push(static_cast<char>(c));
            --left;
            c = in.get();
        }
    }
    in.unget(c);
}

void store_int(va_list* ap, Len len, bool is_unsigned, unsigned long long v) {
    switch (len) {
        case kHH: *va_arg(*ap, signed char*) = static_cast<signed char>(v); break;
        case kH:  *va_arg(*ap, short*) = static_cast<short>(v); break;
        case kL:  *va_arg(*ap, long*) = static_cast<long>(v); break;
        case kLL: case kLD: *va_arg(*ap, long long*) = static_cast<long long>(v); break;
        case kJ:  *va_arg(*ap, intmax_t*) = static_cast<intmax_t>(v); break;
        case kZ:  *va_arg(*ap, size_t*) = static_cast<size_t>(v); break;
        case kT:  *va_arg(*ap, ptrdiff_t*) = static_cast<ptrdiff_t>(v); break;
        default:
            if (is_unsigned) *va_arg(*ap, unsigned*) = static_cast<unsigned>(v);
            else *va_arg(*ap, int*) = static_cast<int>(v);
            break;
    }
}

int do_scan(Input& in, const char* fmt, va_list* ap) {
    int assigned = 0;
    bool converted = false; // any conversion attempted with input available
    for (const unsigned char* f = reinterpret_cast<const unsigned char*>(fmt); *f; ++f) {
        if (isspace(*f)) {
            int c;
            while ((c = in.get()) != EOF && isspace(c)) {}
            in.unget(c);
            continue;
        }
        if (*f != '%' || f[1] == '%') {
            if (*f == '%') {
                ++f;
                int c;
                while ((c = in.get()) != EOF && isspace(c)) {}
                in.unget(c);
            }
            const int c = in.get();
            if (c != *f) {
                in.unget(c);
                return (c == EOF && !converted) ? EOF : assigned;
            }
            continue;
        }
        ++f;
        bool suppress = false;
        if (*f == '*') { suppress = true; ++f; }
        size_t width = 0;
        while (*f >= '0' && *f <= '9') width = width * 10u + static_cast<size_t>(*f++ - '0');
        Len len = kNone;
        if (*f == 'h') { ++f; len = kH; if (*f == 'h') { ++f; len = kHH; } }
        else if (*f == 'l') { ++f; len = kL; if (*f == 'l') { ++f; len = kLL; } }
        else if (*f == 'j') { ++f; len = kJ; }
        else if (*f == 'z') { ++f; len = kZ; }
        else if (*f == 't') { ++f; len = kT; }
        else if (*f == 'L' || *f == 'q') { ++f; len = kLD; }
        const unsigned char conv = *f;
        if (conv == '\0') break;

        if (conv == 'n') {
            if (!suppress) store_int(ap, len, false, in.count);
            continue;
        }
        if (conv != 'c' && conv != '[') {
            int c;
            while ((c = in.get()) != EOF && isspace(c)) {}
            in.unget(c);
            if (c == EOF) return converted ? assigned : EOF;
        }

        if (conv == 'c') {
            const size_t n = width ? width : 1u;
            char* dst = suppress ? nullptr : va_arg(*ap, char*);
            size_t got = 0;
            for (; got < n; ++got) {
                const int c = in.get();
                if (c == EOF) break;
                if (dst) dst[got] = static_cast<char>(c);
            }
            if (got == 0) return converted ? assigned : EOF;
            converted = true;
            if (got < n) return assigned;
            if (dst) ++assigned;
        } else if (conv == 's') {
            char* dst = suppress ? nullptr : va_arg(*ap, char*);
            size_t got = 0;
            int c = EOF;
            while ((width == 0 || got < width) && (c = in.get()) != EOF && !isspace(c)) {
                if (dst) dst[got] = static_cast<char>(c);
                ++got;
                c = EOF;
            }
            in.unget(c);
            converted = true;
            if (got == 0) return assigned;
            if (dst) { dst[got] = '\0'; ++assigned; }
        } else if (conv == '[') {
            // Parse the scanset.
            bool set[256] = {};
            ++f;
            bool invert = false;
            if (*f == '^') { invert = true; ++f; }
            if (*f == ']') { set[']'] = true; ++f; }
            while (*f && *f != ']') {
                if (f[1] == '-' && f[2] && f[2] != ']' && f[2] >= f[0]) {
                    for (unsigned ch = f[0]; ch <= f[2]; ++ch) set[ch] = true;
                    f += 3;
                } else {
                    set[*f++] = true;
                }
            }
            if (*f == '\0') return assigned;
            char* dst = suppress ? nullptr : va_arg(*ap, char*);
            size_t got = 0;
            int c = EOF;
            while ((width == 0 || got < width) && (c = in.get()) != EOF && (set[c] != invert)) {
                if (dst) dst[got] = static_cast<char>(c);
                ++got;
                c = EOF;
            }
            in.unget(c);
            if (got == 0) return (c == EOF && !converted) ? EOF : assigned;
            converted = true;
            if (dst) { dst[got] = '\0'; ++assigned; }
        } else if (conv == 'd' || conv == 'i' || conv == 'u' || conv == 'o' || conv == 'x' || conv == 'X' ||
                   conv == 'p') {
            const int base = (conv == 'd' || conv == 'u') ? 10 : (conv == 'i') ? 0 : (conv == 'o') ? 8 : 16;
            Token tok;
            read_int_token(in, tok, base, width);
            converted = true;
            if (tok.len == 0) return assigned;
            char* end = nullptr;
            const bool is_unsigned = (conv != 'd' && conv != 'i');
            unsigned long long v = is_unsigned ? strtoull(tok.p, &end, base)
                                               : static_cast<unsigned long long>(strtoll(tok.p, &end, base));
            if (end == tok.p) return assigned;
            if (!suppress) {
                if (conv == 'p') *va_arg(*ap, void**) = reinterpret_cast<void*>(static_cast<uintptr_t>(v));
                else store_int(ap, len, is_unsigned, v);
                ++assigned;
            }
        } else if (conv == 'f' || conv == 'e' || conv == 'g' || conv == 'a' || conv == 'F' || conv == 'E' ||
                   conv == 'G' || conv == 'A') {
            Token tok;
            read_float_token(in, tok, width);
            converted = true;
            if (tok.len == 0) return assigned;
            char* end = nullptr;
            if (len == kL || len == kLD) {
                const double v = strtod(tok.p, &end);
                if (tok.len == 0 || end == tok.p) return assigned;
                if (!suppress) {
                    if (len == kLD) *va_arg(*ap, long double*) = static_cast<long double>(v);
                    else *va_arg(*ap, double*) = v;
                    ++assigned;
                }
            } else {
                const float v = strtof(tok.p, &end);
                if (tok.len == 0 || end == tok.p) return assigned;
                if (!suppress) {
                    *va_arg(*ap, float*) = v;
                    ++assigned;
                }
            }
        } else {
            return assigned; // unknown conversion
        }
    }
    return assigned;
}

} // namespace

extern "C" {

int vsscanf(const char* str, const char* fmt, va_list ap) {
    if (!str || !fmt) return EOF;
    Input in;
    in.s = str;
    va_list cp;
    va_copy(cp, ap);
    const int n = do_scan(in, fmt, &cp);
    va_end(cp);
    return n;
}

int sscanf(const char* str, const char* fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    const int n = vsscanf(str, fmt, ap);
    va_end(ap);
    return n;
}

int vfscanf(FILE* stream, const char* fmt, va_list ap) {
    if (!stream || !fmt) return EOF;
    Input in;
    in.f = stream;
    va_list cp;
    va_copy(cp, ap);
    flockfile(stream);
    const int n = do_scan(in, fmt, &cp);
    funlockfile(stream);
    va_end(cp);
    return n;
}

int fscanf(FILE* stream, const char* fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    const int n = vfscanf(stream, fmt, ap);
    va_end(ap);
    return n;
}

int vscanf(const char* fmt, va_list ap) { return vfscanf(stdin, fmt, ap); }

int scanf(const char* fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    const int n = vfscanf(stdin, fmt, ap);
    va_end(ap);
    return n;
}

} // extern "C"
