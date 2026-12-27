// Differential host tests for shared usr::{Zlib,Lzo1x,Zstd} compressors & decompressors
// against host zlib, liblzo2, and libzstd.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <lzo/lzo1x.h>
#include <zlib.h>
#include <zstd.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <random>
#include <vector>

#include "usr/usr.h"

namespace usr {
void* malloc(size_t n) { return std::malloc(n); }
void free(void* p) { std::free(p); }
} // namespace usr

#include "common/compress.h"

namespace {

using Bytes = std::vector<uint8_t>;
constexpr size_t kMost = usr::ZstdCompressor::kMostInput;

#define CHECK(cond)                                                      \
    do {                                                                 \
        if (!(cond)) {                                                   \
            std::fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #cond); \
            std::exit(1);                                                \
        }                                                                \
    } while (0)

Bytes make_data(std::mt19937& random) {
    Bytes out(1 + random() % (random() % 3 ? 5000 : kMost));
    const unsigned kind = random() % 7, letters = 1 + random() % 256, far = 1 + random() % out.size();
    std::vector<Bytes> words(1 + random() % 300);
    for (Bytes& w : words) {
        w.resize(1 + random() % (random() % 9 ? 12 : 400));
        for (uint8_t& b : w) b = static_cast<uint8_t>(random() % letters);
    }
    for (size_t i = 0; i < out.size();) {
        if (kind == 0) out[i++] = static_cast<uint8_t>(random());
        else if (kind == 1) out[i++] = static_cast<uint8_t>(letters);
        else if (kind == 2) out[i++] = static_cast<uint8_t>(random() % letters & random() % letters);
        else if (kind == 3) out[i] = i >= far && random() % 200 ? out[i - far] : static_cast<uint8_t>(random()), ++i;
        else if (kind == 4) out[i] = static_cast<uint8_t>(i % 4 ? 0 : i / 4 * letters), ++i;
        else {
            const Bytes& w = words[random() % (kind == 5 ? words.size() : 1 + random() % words.size())];
            for (size_t k = 0; k < w.size() && i < out.size(); ++k) out[i++] = w[k];
        }
    }
    return out;
}

void check_zlib(usr::ZlibCompressor& c, const Bytes& in, std::mt19937& random) {
    Bytes out(compressBound(in.size()) + 64), back(in.size());
    // Our compressor -> zlib & our decompressor
    const size_t n = c.compress(in.data(), in.size(), out.data(), out.size());
    CHECK(n > 0 && n <= out.size());
    uLongf zlen = in.size();
    CHECK(uncompress(back.data(), &zlen, out.data(), n) == Z_OK && zlen == in.size() && back == in);
    std::fill(back.begin(), back.end(), 0);
    size_t got = 0;
    CHECK(usr::inflate_zlib(out.data(), n, back.data(), back.size(), &got) && got == in.size() && back == in);

    // Tight room check (no OOB write)
    const size_t less = random() % 2 ? n - 1 : random() % n;
    const std::unique_ptr<uint8_t[]> tight(new uint8_t[less]);
    const size_t again = c.compress(in.data(), in.size(), tight.get(), less);
    CHECK(again <= less && (again == 0 || (usr::inflate_zlib(tight.get(), again, back.data(), back.size(), &got) && got == in.size() && back == in)));

    // Host zlib compressor -> our decompressor
    uLongf hn = out.size();
    CHECK(compress2(out.data(), &hn, in.data(), in.size(), (random() % 9) + 1) == Z_OK);
    std::fill(back.begin(), back.end(), 0);
    CHECK(usr::inflate_zlib(out.data(), hn, back.data(), back.size(), &got) && got == in.size() && back == in);
}

void check_lzo(usr::Lzo1xCompressor& c, const Bytes& in, std::mt19937& random, uint8_t* wrkmem) {
    const size_t bound = in.size() + in.size() / 16 + 64 + 3;
    Bytes out(bound), back(in.size());
    // Our compressor -> liblzo2 & our decompressor
    const size_t n = c.compress(in.data(), in.size(), out.data(), out.size());
    CHECK(n > 0 && n <= out.size());
    lzo_uint llen = in.size();
    CHECK(lzo1x_decompress_safe(out.data(), n, back.data(), &llen, nullptr) == LZO_E_OK && llen == in.size() && back == in);
    std::fill(back.begin(), back.end(), 0);
    size_t got = 0;
    CHECK(usr::decompress_lzo1x(out.data(), n, back.data(), back.size(), &got) && got == in.size() && back == in);

    // Tight room check
    const size_t less = random() % 2 ? n - 1 : random() % n;
    const std::unique_ptr<uint8_t[]> tight(new uint8_t[less]);
    const size_t again = c.compress(in.data(), in.size(), tight.get(), less);
    CHECK(again <= less && (again == 0 || (usr::decompress_lzo1x(tight.get(), again, back.data(), back.size(), &got) && got == in.size() && back == in)));

    // Host liblzo2 compressor -> our decompressor
    lzo_uint hn = out.size();
    CHECK(lzo1x_1_compress(in.data(), in.size(), out.data(), &hn, wrkmem) == LZO_E_OK);
    std::fill(back.begin(), back.end(), 0);
    CHECK(usr::decompress_lzo1x(out.data(), hn, back.data(), back.size(), &got) && got == in.size() && back == in);
}

void check_zstd(usr::ZstdCompressor& c, const Bytes& in, std::mt19937& random) {
    Bytes out(ZSTD_compressBound(in.size()) + 64), back(in.size());
    const size_t n = c.compress(in.data(), in.size(), out.data(), out.size());
    if (n > 0) {
        CHECK(ZSTD_decompress(back.data(), back.size(), out.data(), n) == in.size() && back == in);
        std::fill(back.begin(), back.end(), 0);
        size_t got = 0;
        CHECK(usr::decompress_zstd(out.data(), n, back.data(), back.size(), &got) && got == in.size() && back == in);
    }
    const size_t hn = ZSTD_compress(out.data(), out.size(), in.data(), in.size(), (random() % 5) + 1);
    CHECK(!ZSTD_isError(hn));
    std::fill(back.begin(), back.end(), 0);
    size_t got = 0;
    CHECK(usr::decompress_zstd(out.data(), hn, back.data(), back.size(), &got) && got == in.size() && back == in);
}

} // namespace

int main(int argc, char** argv) {
    CHECK(lzo_init() == LZO_E_OK);
    std::vector<uint8_t> wrkmem(LZO1X_1_MEM_COMPRESS);
    usr::ZlibCompressor zl;
    usr::Lzo1xCompressor lzo;
    usr::ZstdCompressor zs;
    std::mt19937 random(argc > 1 ? static_cast<unsigned>(std::atoi(argv[1])) : 1u);

    // Edge cases: empty & tiny inputs
    uint8_t out[64]{}, back[64]{};
    size_t got = 99;
    const size_t z0 = zl.compress(out, 0, out, sizeof(out));
    CHECK(z0 == 8 && usr::inflate_zlib(out, z0, back, sizeof(back), &got) && got == 0);
    const size_t l0 = lzo.compress(out, 0, out, sizeof(out));
    CHECK(l0 == 3 && usr::decompress_lzo1x(out, l0, back, sizeof(back), &got) && got == 0);
    for (size_t sz : {1u, 2u, 3u, 4u, 5u, 17u, 18u, 19u, 238u, 239u, 273u, 274u, 4096u}) {
        Bytes in(sz);
        for (size_t i = 0; i < sz; ++i) in[i] = static_cast<uint8_t>(random());
        check_zlib(zl, in, random);
        check_lzo(lzo, in, random, wrkmem.data());
        check_zstd(zs, in, random);
        std::fill(in.begin(), in.end(), 0u);
        check_zlib(zl, in, random);
        check_lzo(lzo, in, random, wrkmem.data());
        check_zstd(zs, in, random);
    }

    size_t from = 0, count = 0;
    for (; from < (20u << 20); ++count) {
        const Bytes in = make_data(random);
        from += in.size();
        check_zlib(zl, in, random);
        check_lzo(lzo, in, random, wrkmem.data());
        check_zstd(zs, in, random);
    }
    std::printf("compress_test: %zu buffers (%zu bytes) passed across zlib, lzo1x, and zstd\n", count, from);
    return 0;
}
