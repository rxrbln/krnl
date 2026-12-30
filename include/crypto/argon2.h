// Argon2i and Argon2id password hashing, version 1.3 (RFC 9106)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "blake2.h"

#if defined(__x86_64__)
#include <cpuid.h>
#endif

namespace crypto {

namespace argon2 {

constexpr size_t kWords = 128, kBlock = 8 * kWords;

using V = uint64_t __attribute__((vector_size(32), may_alias));

struct Block { uint64_t w[kWords]; };

// BLAKE2b's mixing with a multiplication added to each sum, for four columns
__attribute__((always_inline)) inline void mix(V& a, V& b, V& c, V& d) {
    constexpr uint64_t kLow = 0xFFFFFFFFu;
    a += b + 2 * ((a & kLow) * (b & kLow)), d ^= a, d = d >> 32 | d << 32;
    c += d + 2 * ((c & kLow) * (d & kLow)), b ^= c, b = b >> 24 | b << 40;
    a += b + 2 * ((a & kLow) * (b & kLow)), d ^= a, d = d >> 16 | d << 48;
    c += d + 2 * ((c & kLow) * (d & kLow)), b ^= c, b = b >> 63 | b << 1;
}

__attribute__((always_inline)) inline void permute(V& a, V& b, V& c, V& d) {
    mix(a, b, c, d);
    b = __builtin_shufflevector(b, b, 1, 2, 3, 0), c = __builtin_shufflevector(c, c, 2, 3, 0, 1), d = __builtin_shufflevector(d, d, 3, 0, 1, 2);
    mix(a, b, c, d);
    b = __builtin_shufflevector(b, b, 3, 0, 1, 2), c = __builtin_shufflevector(c, c, 2, 3, 0, 1), d = __builtin_shufflevector(d, d, 1, 2, 3, 0);
}

// The compression function G; with `add` the old content of `out` is XORed to the result.
__attribute__((always_inline)) inline void compress_any(Block& out, const Block& x, const Block& y, bool add) {
    alignas(V) Block r;
    for (size_t i = 0; i < kWords; ++i) r.w[i] = x.w[i] ^ y.w[i];
    if (add) for (size_t i = 0; i < kWords; ++i) out.w[i] ^= r.w[i];
    else __builtin_memcpy(&out, &r, sizeof(r));
    for (size_t row = 0; row < kWords; row += 16) {
        V* v = reinterpret_cast<V*>(r.w + row);
        permute(v[0], v[1], v[2], v[3]);
    }
    for (size_t at = 0; at < 16; at += 2) {
        V v[4];
        uint64_t* p = r.w + at;
        for (size_t i = 0; i < 4; ++i, p += 32) v[i] = V{p[0], p[1], p[16], p[17]};
        permute(v[0], v[1], v[2], v[3]);
        p = r.w + at;
        for (size_t i = 0; i < 4; ++i, p += 32) p[0] = v[i][0], p[1] = v[i][1], p[16] = v[i][2], p[17] = v[i][3];
    }
    for (size_t i = 0; i < kWords; ++i) out.w[i] ^= r.w[i];
}

inline void compress(Block& out, const Block& x, const Block& y, bool add) { compress_any(out, x, y, add); }

#if defined(__x86_64__)
__attribute__((target("avx2"))) inline void compress_avx2(Block& out, const Block& x, const Block& y, bool add) { compress_any(out, x, y, add); }

inline bool has_avx2() {
    unsigned a, b, c, d;
    if (!__get_cpuid(1, &a, &b, &c, &d) || !(c & bit_OSXSAVE)) return false;
    asm volatile("xgetbv" : "=a"(a), "=d"(d) : "c"(0)); // does the kernel save the registers?
    return (a & 6) == 6 && __get_cpuid_count(7, 0, &a, &b, &c, &d) && (b & bit_AVX2);
}
#endif

inline void put32(Blake2b& h, uint32_t v) {
    uint8_t b[4];
    abi::wr_le32(b, v);
    h.update(b, sizeof(b));
}

// The hash H' of any length, over `in` and up to two numbers
inline void hash_long(uint8_t* out, uint32_t len, const uint8_t* in, size_t in_len, const uint32_t* numbers = nullptr) {
    constexpr size_t kHalf = Blake2b::kHash / 2;
    uint8_t v[Blake2b::kHash];
    Blake2b first(len < sizeof(v) ? len : sizeof(v));
    put32(first, len);
    first.update(in, in_len);
    for (size_t i = 0; numbers && i < 2; ++i) put32(first, numbers[i]);
    first.final(v);
    for (; len > sizeof(v); out += kHalf) {
        __builtin_memcpy(out, v, kHalf);
        len -= kHalf;
        Blake2b(len < sizeof(v) ? len : sizeof(v)).update(v, sizeof(v)).final(v);
    }
    __builtin_memcpy(out, v, len);
    wipe(v, sizeof(v));
}

} // namespace argon2

struct Argon2 {
    enum Type : uint32_t { kI = 1, kId = 2 };
    Type type;
    uint32_t passes, memory, lanes; // memory in KiB
    const void* secret = nullptr;
    size_t secret_len = 0;
    const void* data = nullptr;
    size_t data_len = 0;

    bool valid() const { return passes && lanes && lanes < 1u << 24 && memory / 8 >= lanes; }
    uint64_t memory_bytes() const { return static_cast<uint64_t>(lane_blocks()) * lanes * argon2::kBlock; }

    // `work` holds memory_bytes(), aligned to 8 bytes, and is erased at the end. each(n, f) calls f(0) to f(n - 1), on as many
    // threads as it likes, and returns once all are done.
    template <class Each>
    void derive(uint8_t* out, uint32_t len, const void* pass, size_t pass_len, const void* salt, size_t salt_len, void* work, Each&& each) const {
        auto* memory_blocks = static_cast<argon2::Block*>(work);
        const uint32_t columns = lane_blocks();
        uint8_t h[Blake2b::kHash], bytes[argon2::kBlock];
        {
            Blake2b first;
            const uint32_t numbers[] = {lanes, len, memory, passes, 0x13, type};
            for (uint32_t v : numbers) argon2::put32(first, v);
            auto field = [&](const void* p, size_t n) { argon2::put32(first, static_cast<uint32_t>(n)), first.update(p, n); };
            field(pass, pass_len), field(salt, salt_len), field(secret, secret_len), field(data, data_len);
            first.final(h);
            wipe(&first, sizeof(first));
        }
        for (uint32_t lane = 0; lane < lanes; ++lane) {
            for (uint32_t i = 0; i < 2; ++i) {
                const uint32_t numbers[] = {i, lane};
                argon2::hash_long(bytes, sizeof(bytes), h, sizeof(h), numbers);
                auto& b = memory_blocks[static_cast<size_t>(lane) * columns + i];
                for (size_t w = 0; w < argon2::kWords; ++w) b.w[w] = abi::rd_le64(bytes + 8 * w);
            }
        }
        auto compress = argon2::compress;
#if defined(__x86_64__)
        if (argon2::has_avx2()) compress = argon2::compress_avx2;
#endif
        for (uint32_t n = 0; n < passes; ++n)
            for (uint32_t slice = 0; slice < 4; ++slice)
                each(lanes, [&, n, slice](uint32_t lane) { segment(memory_blocks, n, slice, lane, compress); });

        argon2::Block& last = memory_blocks[columns - 1];
        for (uint32_t lane = 1; lane < lanes; ++lane)
            for (size_t w = 0; w < argon2::kWords; ++w) last.w[w] ^= memory_blocks[static_cast<size_t>(lane) * columns + columns - 1].w[w];
        for (size_t w = 0; w < argon2::kWords; ++w) abi::wr_le64(bytes + 8 * w, last.w[w]);
        argon2::hash_long(out, len, bytes, sizeof(bytes));
        wipe(work, static_cast<size_t>(memory_bytes()));
        wipe(bytes, sizeof(bytes));
        wipe(h, sizeof(h));
    }

    void derive(uint8_t* out, uint32_t len, const void* pass, size_t pass_len, const void* salt, size_t salt_len, void* work) const {
        derive(out, len, pass, pass_len, salt, salt_len, work, [](uint32_t n, auto&& f) { for (uint32_t i = 0; i < n; ++i) f(i); });
    }

private:
    uint32_t lane_blocks() const { return memory / (4 * lanes) * 4; }

    template <class Compress>
    void segment(argon2::Block* blocks, uint32_t n, uint32_t slice, uint32_t lane, Compress compress) const {
        const uint32_t columns = lane_blocks(), size = columns / 4;
        const bool independent = type == kI || (n == 0 && slice < 2);
        argon2::Block* const own = blocks + static_cast<size_t>(lane) * columns;
        const argon2::Block zero{};
        argon2::Block input{{n, lane, slice, static_cast<uint64_t>(columns) * lanes, passes, type}}, addresses;
        for (uint32_t i = n == 0 && slice == 0 ? 2 : 0; i < size; ++i) {
            const uint32_t at = slice * size + i;
            const argon2::Block& previous = own[at ? at - 1 : columns - 1];
            const size_t word = i % argon2::kWords;
            if (independent && input.w[6] != i / argon2::kWords + 1) {
                input.w[6] = i / argon2::kWords + 1;
                compress(addresses, zero, input, false);
                compress(addresses, zero, addresses, false);
            }
            const uint64_t j = independent ? addresses.w[word] : previous.w[0];
            const uint32_t from = n == 0 && slice == 0 ? lane : static_cast<uint32_t>(j >> 32) % lanes;
            // What is finished and not about to be replaced: in other lanes whole segments, here also the start of this one
            const uint32_t done = n == 0 ? slice * size : columns - size;
            const uint32_t area = from == lane ? done + i - 1 : done - (i == 0);
            const uint64_t x = (j & 0xFFFFFFFFu) * (j & 0xFFFFFFFFu) >> 32;
            const auto back = static_cast<uint32_t>(area * x >> 32);
            const uint32_t start = n == 0 || slice == 3 ? 0 : (slice + 1) * size;
            uint64_t column = static_cast<uint64_t>(start) + area - 1 - back;
            if (column >= columns) column -= columns;
            compress(own[at], previous, blocks[static_cast<size_t>(from) * columns + static_cast<size_t>(column)], n != 0);
        }
        wipe(&input, sizeof(input));
        wipe(&addresses, sizeof(addresses));
    }
};

} // namespace crypto
