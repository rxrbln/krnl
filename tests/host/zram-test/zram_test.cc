// Host test suite for shared LZ4 codec (user/common/compress.h + decompress.h) and zram-srv ZramStore + SlabPool
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace usr {
void* malloc(size_t n) { return std::malloc(n); }
void* realloc(void* p, size_t n) { return std::realloc(p, n); }
void  free(void* p) { std::free(p); }
} // namespace usr

#include "zram_store.h"

namespace {

int g_checks = 0, g_failed = 0;
#define CHECK(c) (++g_checks, (c) ? void() : (++g_failed, void(std::printf("FAIL line %d: %s\n", __LINE__, #c))))

uint32_t xorshift(uint32_t& s) {
    s ^= s << 13;
    s ^= s >> 17;
    s ^= s << 5;
    return s;
}

void test_lz4_codec() {
    usr::Lz4Compressor lz4;
    uint8_t src[4096], cbuf[4608], dec[4096];

    // 1. All zeros (overlapping RLE offset=1 match)
    std::memset(src, 0, sizeof(src));
    size_t clen = lz4.compress(src, sizeof(src), cbuf, sizeof(cbuf));
    CHECK(clen > 0 && clen < 64);
    size_t dlen = 0;
    CHECK(usr::decompress_lz4(cbuf, clen, dec, sizeof(dec), &dlen) && dlen == sizeof(src));
    CHECK(std::memcmp(src, dec, sizeof(src)) == 0);

    // 2. Repeating 3-byte pattern (overlapping offset=3 match)
    for (size_t i = 0; i < sizeof(src); ++i) src[i] = static_cast<uint8_t>('A' + (i % 3));
    clen = lz4.compress(src, sizeof(src), cbuf, sizeof(cbuf));
    CHECK(clen > 0 && clen < 64);
    CHECK(usr::decompress_lz4(cbuf, clen, dec, sizeof(dec), &dlen) && dlen == sizeof(src));
    CHECK(std::memcmp(src, dec, sizeof(src)) == 0);

    // 3. Structured text/code-like RAM page
    for (size_t i = 0; i < sizeof(src); ++i) {
        static constexpr char kSample[] = "kern/swap: zram compressed anonymous page 0x12345678 -> lz4 block!\n";
        src[i] = static_cast<uint8_t>(kSample[i % (sizeof(kSample) - 1u)]);
    }
    clen = lz4.compress(src, sizeof(src), cbuf, sizeof(cbuf));
    CHECK(clen > 0 && clen < 200);
    CHECK(usr::decompress_lz4(cbuf, clen, dec, sizeof(dec), &dlen) && dlen == sizeof(src));
    CHECK(std::memcmp(src, dec, sizeof(src)) == 0);

    // 4. Short inputs (1..20 bytes)
    for (size_t sz = 1; sz <= 20; ++sz) {
        for (size_t i = 0; i < sz; ++i) src[i] = static_cast<uint8_t>(0x30 + i);
        clen = lz4.compress(src, sz, cbuf, sizeof(cbuf));
        CHECK(clen > 0);
        CHECK(usr::decompress_lz4(cbuf, clen, dec, sizeof(dec), &dlen) && dlen == sz);
        CHECK(std::memcmp(src, dec, sz) == 0);
    }

    // 5. Incompressible pseudorandom data
    uint32_t rng = 0xDEADBEEFu;
    for (size_t i = 0; i < sizeof(src); ++i) src[i] = static_cast<uint8_t>(xorshift(rng));
    clen = lz4.compress(src, sizeof(src), cbuf, sizeof(cbuf));
    CHECK(clen > 0 && clen <= sizeof(cbuf));
    CHECK(usr::decompress_lz4(cbuf, clen, dec, sizeof(dec), &dlen) && dlen == sizeof(src));
    CHECK(std::memcmp(src, dec, sizeof(src)) == 0);

    // 6. Corrupt / truncated / offset=0 bounds rejection
    const uint8_t bad_zero_off[] = {0x10, 'X', 0x00, 0x00};
    CHECK(!usr::decompress_lz4(bad_zero_off, sizeof(bad_zero_off), dec, sizeof(dec), &dlen));
    const uint8_t bad_oob_off[] = {0x10, 'X', 0x05, 0x00};
    CHECK(!usr::decompress_lz4(bad_oob_off, sizeof(bad_oob_off), dec, sizeof(dec), &dlen));
    const uint8_t bad_trunc[] = {0xF0, 0xFF};
    CHECK(!usr::decompress_lz4(bad_trunc, sizeof(bad_trunc), dec, sizeof(dec), &dlen));
}

void test_zram_store_algo(zram::Algo algo) {
    zram::ZramStore store;
    constexpr uint64_t kPages = 64u;
    CHECK(store.init(kPages * zram::kPageSize, algo));
    CHECK(store.disk_bytes() == kPages * zram::kPageSize);

    uint8_t pg[zram::kPageSize], out[zram::kPageSize];

    // 1. Unwritten reads return zeros
    std::memset(out, 0xAA, sizeof(out));
    CHECK(store.read(0, out, sizeof(out)));
    for (uint8_t b : out) { if (b != 0) { CHECK(false); break; } }

    // 2. Same-filled non-zero page -> 0 data bytes allocated!
    const uint64_t pat = 0x1122334455667788ull;
    for (size_t i = 0; i < sizeof(pg); i += 8) std::memcpy(pg + i, &pat, 8);
    CHECK(store.write(1u * zram::kPageSize, pg, sizeof(pg)));
    CHECK(store.stats().same_pages == 1u);
    CHECK(store.stats().mem_used == 0u);
    CHECK(store.read(1u * zram::kPageSize, out, sizeof(out)));
    CHECK(std::memcmp(pg, out, sizeof(pg)) == 0);

    // 3. Compressible pages -> high compression ratio in SlabPool
    std::vector<std::vector<uint8_t>> expected(20);
    for (size_t i = 0; i < 20; ++i) {
        expected[i].resize(zram::kPageSize);
        for (size_t j = 0; j < zram::kPageSize; ++j) {
            expected[i][j] = static_cast<uint8_t>((j % 37u) ^ (i * 13u) ^ ((j / 256u) & 3u));
        }
        CHECK(store.write((2u + i) * zram::kPageSize, expected[i].data(), zram::kPageSize));
    }
    auto st = store.stats();
    CHECK(st.comp_pages == 20u);
    CHECK(st.compr_bytes < 20u * zram::kPageSize / 2u); // > 2x compression
    for (size_t i = 0; i < 20; ++i) {
        CHECK(store.read((2u + i) * zram::kPageSize, out, sizeof(out)));
        CHECK(std::memcmp(expected[i].data(), out, sizeof(out)) == 0);
    }

    // 4. Incompressible random page -> raw 4 KiB fallback
    uint32_t rng = 0xCAFEBABEu;
    for (size_t j = 0; j < sizeof(pg); ++j) pg[j] = static_cast<uint8_t>(xorshift(rng));
    CHECK(store.write(30u * zram::kPageSize, pg, sizeof(pg)));
    CHECK(store.stats().raw_pages == 1u);
    CHECK(store.read(30u * zram::kPageSize, out, sizeof(out)));
    CHECK(std::memcmp(pg, out, sizeof(pg)) == 0);

    // 5. Partial 512 B sector read/write crossing a page boundary!
    uint8_t cross[1024];
    for (size_t i = 0; i < sizeof(cross); ++i) cross[i] = static_cast<uint8_t>(0x40u + (i % 29u));
    CHECK(store.write(40u * zram::kPageSize + 3584u, cross, sizeof(cross)));
    uint8_t cross_out[1024]{};
    CHECK(store.read(40u * zram::kPageSize + 3584u, cross_out, sizeof(cross_out)));
    CHECK(std::memcmp(cross, cross_out, sizeof(cross)) == 0);

    // 6. Full discard frees ALL slab chunks and raw pages back to 0 bytes!
    CHECK(store.discard(0, store.disk_bytes()));
    st = store.stats();
    CHECK(st.same_pages == 0u && st.comp_pages == 0u && st.raw_pages == 0u);
    CHECK(st.compr_bytes == 0u && st.mem_used == 0u);
    CHECK(store.read(30u * zram::kPageSize, out, sizeof(out)));
    CHECK(out[0] == 0u && out[4095] == 0u);

    // 7. Memory limit enforcement
    store.set_mem_limit(8192u);
    CHECK(store.write(0, pg, sizeof(pg))); // 4096 B raw -> fits
    CHECK(store.write(zram::kPageSize, pg, sizeof(pg))); // 8192 B raw -> fits
    CHECK(!store.write(2u * zram::kPageSize, pg, sizeof(pg))); // 12288 > 8192 -> rejected cleanly!
}

} // namespace

int main() {
    test_lz4_codec();
    test_zram_store_algo(zram::Algo::kLz4);
    test_zram_store_algo(zram::Algo::kLzo);
    test_zram_store_algo(zram::Algo::kZstd);
    std::printf("zram host tests: %d checks, %d failures\n", g_checks, g_failed);
    return g_failed ? 1 : 0;
}
