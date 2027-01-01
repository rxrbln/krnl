// Addresses, text formatting, checksums and range lists of the network server
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "net.h"
#include "common/ipv6.h"
#include "common/memops.h"

namespace net {

bool Ip::v4() const {
    for (size_t i = 0; i < 10; ++i) if (b[i]) return false;
    return b[10] == 0xFFu && b[11] == 0xFFu;
}

bool Ip::any() const {
    for (size_t i = v4() ? 12 : 0; i < 16; ++i) if (b[i]) return false;
    return true;
}

bool Ip::loopback() const {
    if (v4()) return b[12] == 127;
    for (size_t i = 0; i < 15; ++i) if (b[i]) return false;
    return b[15] == 1;
}

bool Ip::broadcast() const { return v4() && host4() == 0xFFFFFFFFu; }
bool Ip::multicast() const { return v4() ? (b[12] & 0xF0u) == 0xE0u : b[0] == 0xFFu; }
bool Ip::link_local() const { return v4() ? b[12] == 169 && b[13] == 254 : b[0] == 0xFEu && (b[1] & 0xC0u) == 0x80u; }

Ip ip4(uint32_t host) {
    Ip a;
    a.b[10] = a.b[11] = 0xFFu;
    wr_be32(a.b + 12, host);
    return a;
}

Ip ip_from(const uint8_t* wire, bool v4) {
    if (v4) return ip4(rd_be32(wire));
    Ip a;
    __builtin_memcpy(a.b, wire, 16);
    return a;
}

bool in_prefix(const Ip& a, const Ip& net, uint8_t bits) {
    if (a.v4() != net.v4()) return false;
    for (size_t i = 0; i < 16 && bits; ++i) {
        const uint8_t n = bits < 8 ? bits : 8;
        if ((a.b[i] ^ net.b[i]) & (0xFF00u >> n) & 0xFFu) return false;
        bits = static_cast<uint8_t>(bits - n);
    }
    return true;
}

Ip mask_ip(const Ip& a, uint8_t bits) {
    Ip r = a;
    for (size_t i = 0; i < 16; ++i) {
        const uint8_t n = bits < 8 ? bits : 8;
        r.b[i] &= static_cast<uint8_t>(0xFF00u >> n);
        bits = static_cast<uint8_t>(bits - n);
    }
    return r;
}

Text& Text::bytes(const void* p, size_t n) {
    (void)v.append(static_cast<const char*>(p), n);
    return *this;
}

Text& Text::str(const char* s) { return bytes(s, usr::cstr_len(s)); }

Text& Text::num(uint64_t n) {
    char t[24];
    return bytes(t, usr::append_uint(t, 0, n));
}

Text& Text::hex(uint32_t n, int digits) {
    for (int i = digits - 1; i >= 0; --i) (void)v.push("0123456789abcdef"[(n >> (4 * i)) & 15u]);
    return *this;
}

// IPv6 in the form of RFC 5952: the longest run of zero groups is left out.
Text& Text::ip(const Ip& a) {
    if (a.v4()) {
        for (size_t i = 12; i < 16; ++i) {
            if (i > 12) str(".");
            num(a.b[i]);
        }
        return *this;
    }
    usr::format_ip6(a.b, [&](char c) { (void)v.push(c); });
    return *this;
}

Text& Text::prefix(const Ip& a, uint8_t bits) { return ip(a).str("/").num(a.v4() ? bits - kV4Bits : bits); }

Text& Text::mac(const uint8_t m[6]) {
    for (size_t i = 0; i < 6; ++i) {
        if (i) str(":");
        hex(m[i], 2);
    }
    return *this;
}

bool Words::next(const char** w, size_t* n) {
    auto blank = [](char c) { return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '\0'; };
    while (p < end && blank(*p)) ++p;
    if (p == end) return false;
    const bool quoted = *p == '"';
    if (quoted) ++p;
    *w = p;
    while (p < end && (quoted ? *p != '"' : !blank(*p))) ++p;
    *n = static_cast<size_t>(p - *w);
    if (quoted && p < end) ++p;
    return true;
}

bool Words::next_is(const char* word) {
    const char* const at = p;
    const char* w;
    size_t n;
    if (next(&w, &n) && word_is(w, n, word)) return true;
    p = at;
    return false;
}

bool starts_with(const char* s, size_t n, const char* prefix) {
    for (size_t i = 0; prefix[i]; ++i) if (i >= n || s[i] != prefix[i]) return false;
    return true;
}

bool word_is(const char* s, size_t n, const char* word) { return usr::cstr_len(word) == n && starts_with(s, n, word); }

bool parse_num(const char* s, size_t n, uint32_t max, uint32_t* out) {
    uint32_t v = 0;
    for (size_t i = 0; i < n; ++i) {
        if (s[i] < '0' || s[i] > '9') return false;
        const uint32_t d = static_cast<uint32_t>(s[i] - '0');
        if (v > max / 10u || v * 10u > max - d) return false;
        v = v * 10u + d;
    }
    *out = v;
    return n > 0;
}

namespace {

bool parse_ip4(const char* s, size_t n, Ip* out) {
    uint32_t host = 0;
    size_t at = 0;
    for (int part = 0; part < 4; ++part) {
        size_t e = at;
        while (e < n && s[e] != '.') ++e;
        uint32_t v = 0;
        if (e - at > 3 || !parse_num(s + at, e - at, 255, &v) || (e == n) != (part == 3)) return false;
        host = (host << 8) | v;
        at = e + 1;
    }
    *out = ip4(host);
    return true;
}

}

bool parse_ip(const char* s, size_t n, Ip* out) {
    if (parse_ip4(s, n, out)) return true;
    Ip a;
    if (!usr::parse_ip6(s, n, a.b, [](const char* p, size_t len, uint8_t* tail) {
        Ip ip;
        if (!parse_ip4(p, len, &ip)) return false;
        for (size_t i = 0; i < 4; ++i) tail[i] = ip.b[12 + i];
        return true;
    })) return false;
    *out = a;
    return true;
}

bool parse_prefix(const char* s, size_t n, Ip* out, uint8_t* bits) {
    size_t e = 0;
    while (e < n && s[e] != '/') ++e;
    if (!parse_ip(s, e, out)) return false;
    const uint32_t base = out->v4() ? kV4Bits : 0u;
    uint32_t v = 128u - base;
    if (e < n && !parse_num(s + e + 1, n - e - 1, v, &v)) return false;
    *bits = static_cast<uint8_t>(base + v);
    return true;
}

namespace {

typedef uint16_t __attribute__((may_alias)) Word16;
typedef uint32_t __attribute__((may_alias)) Word32;
typedef uint64_t __attribute__((may_alias)) Word64;

template <class W, size_t kStep> size_t copy_words(uint8_t* d, const uint8_t* s, size_t n) {
    size_t i = 0;
    for (; i + kStep <= n; i += kStep)
        for (size_t k = 0; k < kStep; k += sizeof(W)) *reinterpret_cast<W*>(d + i + k) = *reinterpret_cast<const W*>(s + i + k);
    return i;
}

}

void copy_bytes(void* dst, const void* src, size_t n) {
#if defined(__i386__) || defined(__x86_64__)
    usr::memops::copy_up(dst, src, n);
#else
    auto* d = static_cast<uint8_t*>(dst);
    auto* s = static_cast<const uint8_t*>(src);
#if defined(__aarch64__)
    size_t i = 0;
    for (; i + 16 <= n; i += 16) {
        uint64_t w[2];
        __builtin_memcpy(w, s + i, 16);
        __builtin_memcpy(d + i, w, 16);
    }
#else
    while (n && (reinterpret_cast<uintptr_t>(d) & 7u)) *d++ = *s++, --n;
    const uintptr_t off = reinterpret_cast<uintptr_t>(s) & 7u;
    const size_t i = off == 0 ? copy_words<Word64, 32>(d, s, n) : off == 4 ? copy_words<Word32, 16>(d, s, n)
                   : (off & 1u) == 0 ? copy_words<Word16, 8>(d, s, n) : 0;
#endif
    for (size_t k = i; k < n; ++k) d[k] = s[k];
#endif
}

uint32_t csum_add(uint32_t sum, const void* data, size_t n) {
    auto* p = static_cast<const uint8_t*>(data);
    const bool odd = reinterpret_cast<uintptr_t>(p) & 1u;
    auto lone = [](const uint8_t* q, bool high) { // a byte as the first or second of its 16-bit word
        uint8_t w[2] = {high ? *q : uint8_t{0}, high ? uint8_t{0} : *q};
        uint16_t v;
        __builtin_memcpy(&v, w, 2);
        return v;
    };
#if defined(__i386__)
    uint32_t acc = 0;
    if (odd && n) acc += lone(p, false), ++p, --n;
    if ((reinterpret_cast<uintptr_t>(p) & 2u) && n >= 2) acc += *reinterpret_cast<const Word16*>(p), p += 2, n -= 2;
    if (n >= 32) {
        size_t chunks = n >> 5;
        asm volatile(
            "clc\n\t"
            "1:\n\t"
            "adcl 0(%1), %0\n\t"
            "adcl 4(%1), %0\n\t"
            "adcl 8(%1), %0\n\t"
            "adcl 12(%1), %0\n\t"
            "adcl 16(%1), %0\n\t"
            "adcl 20(%1), %0\n\t"
            "adcl 24(%1), %0\n\t"
            "adcl 28(%1), %0\n\t"
            "leal 32(%1), %1\n\t"
            "decl %2\n\t"
            "jnz 1b\n\t"
            "adcl $0, %0\n\t"
            : "+r"(acc), "+r"(p), "+r"(chunks)
            :
            : "cc", "memory");
        n &= 31u;
    }
    if (n >= 4) {
        size_t words = n >> 2;
        asm volatile(
            "clc\n\t"
            "1:\n\t"
            "adcl (%1), %0\n\t"
            "leal 4(%1), %1\n\t"
            "decl %2\n\t"
            "jnz 1b\n\t"
            "adcl $0, %0\n\t"
            : "+r"(acc), "+r"(p), "+r"(words)
            :
            : "cc", "memory");
        n &= 3u;
    }
    if (n >= 2) {
        const uint32_t w = *reinterpret_cast<const Word16*>(p);
        acc += w;
        if (acc < w) ++acc;
        p += 2, n -= 2;
    }
    if (n) {
        const uint32_t w = lone(p, true);
        acc += w;
        if (acc < w) ++acc;
    }
    uint32_t r = (acc & 0xFFFFu) + (acc >> 16);
    r = (r & 0xFFFFu) + (r >> 16);
#elif defined(__x86_64__)
    uint64_t acc = 0;
    if (odd && n) acc += lone(p, false), ++p, --n;
    if ((reinterpret_cast<uintptr_t>(p) & 2u) && n >= 2) acc += *reinterpret_cast<const Word16*>(p), p += 2, n -= 2;
    if (n >= 64) {
        size_t chunks = n >> 6;
        asm volatile(
            "clc\n\t"
            "1:\n\t"
            "adcq 0(%1), %0\n\t"
            "adcq 8(%1), %0\n\t"
            "adcq 16(%1), %0\n\t"
            "adcq 24(%1), %0\n\t"
            "adcq 32(%1), %0\n\t"
            "adcq 40(%1), %0\n\t"
            "adcq 48(%1), %0\n\t"
            "adcq 56(%1), %0\n\t"
            "leaq 64(%1), %1\n\t"
            "decq %2\n\t"
            "jnz 1b\n\t"
            "adcq $0, %0\n\t"
            : "+r"(acc), "+r"(p), "+r"(chunks)
            :
            : "cc", "memory");
        n &= 63u;
    }
    if (n >= 8) {
        size_t words = n >> 3;
        asm volatile(
            "clc\n\t"
            "1:\n\t"
            "adcq (%1), %0\n\t"
            "leaq 8(%1), %1\n\t"
            "decq %2\n\t"
            "jnz 1b\n\t"
            "adcq $0, %0\n\t"
            : "+r"(acc), "+r"(p), "+r"(words)
            :
            : "cc", "memory");
        n &= 7u;
    }
    for (; n >= 2; p += 2, n -= 2) {
        const uint64_t w = *reinterpret_cast<const Word16*>(p);
        acc += w;
        if (acc < w) ++acc;
    }
    if (n) {
        const uint64_t w = lone(p, true);
        acc += w;
        if (acc < w) ++acc;
    }
    uint32_t r = static_cast<uint32_t>(acc) + static_cast<uint32_t>(acc >> 32);
    if (r < static_cast<uint32_t>(acc)) ++r;
    r = (r & 0xFFFFu) + (r >> 16);
    r = (r & 0xFFFFu) + (r >> 16);
#else
    uint64_t acc = 0;
    if (odd && n) acc += lone(p, false), ++p, --n;
    if ((reinterpret_cast<uintptr_t>(p) & 2u) && n >= 2) acc += *reinterpret_cast<const Word16*>(p), p += 2, n -= 2;
    for (; n >= 16; p += 16, n -= 16) {
        auto* w = reinterpret_cast<const Word32*>(p);
        acc += static_cast<uint64_t>(w[0]) + w[1] + w[2] + w[3];
    }
    for (; n >= 2; p += 2, n -= 2) acc += *reinterpret_cast<const Word16*>(p);
    if (n) acc += lone(p, true);
    uint32_t r = static_cast<uint32_t>(acc) + static_cast<uint32_t>(acc >> 32);
    if (r < static_cast<uint32_t>(acc)) ++r;
    r = (r & 0xFFFFu) + (r >> 16);
    r = (r & 0xFFFFu) + (r >> 16);
#endif
    if (odd) r = abi::bswap16(static_cast<uint16_t>(r));
    sum += r;
    return sum < r ? sum + 1u : sum;
}

uint16_t csum_end(uint32_t sum) {
    sum = (sum & 0xFFFFu) + (sum >> 16);
    sum = (sum & 0xFFFFu) + (sum >> 16);
    return static_cast<uint16_t>(~sum);
}

uint32_t csum_pseudo(const Ip& src, const Ip& dst, uint8_t proto, size_t len) {
    uint8_t tail[8];
    wr_be32(tail, static_cast<uint32_t>(len));
    wr_be32(tail + 4, proto);
    uint32_t sum = csum_add(0, src.wire(), src.wire_len());
    sum = csum_add(sum, dst.wire(), dst.wire_len());
    return csum_add(sum, tail, 8);
}

bool Spans::add(uint32_t base, uint32_t from, uint32_t to) {
    size_t i = 0;
    while (i < v_.size() && v_[i].to - base < from - base) ++i;
    size_t j = i;
    for (; j < v_.size() && v_[j].from - base <= to - base; ++j) {
        if (v_[j].from - base < from - base) from = v_[j].from;
        if (v_[j].to - base > to - base) to = v_[j].to;
    }
    if (i == j) {
        if (v_.size() >= kMax || !v_.push(Span{})) return false;
        for (size_t k = v_.size() - 1; k > i; --k) v_[k] = v_[k - 1];
    } else {
        const size_t gone = j - i - 1;
        for (size_t k = i + 1; k + gone < v_.size(); ++k) v_[k] = v_[k + gone];
        for (size_t k = 0; k < gone; ++k) v_.pop();
    }
    v_[i] = Span{from, to};
    return true;
}

bool Spans::overlaps(uint32_t from, uint32_t to) const {
    for (const Span& s : v_) if (from < s.to && s.from < to) return true;
    return false;
}

bool Spans::take(uint32_t* base) {
    if (v_.empty() || v_[0].from != *base) return false;
    *base = v_[0].to;
    for (size_t k = 1; k < v_.size(); ++k) v_[k - 1] = v_[k];
    v_.pop();
    return true;
}

} // namespace net
