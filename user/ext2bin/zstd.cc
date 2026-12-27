// Zstandard stream filter using the filesystem codecs.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/compress.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/unistd.h"

namespace {
using Bytes = usr::Vec<uint8_t>;
constexpr size_t kBlock = usr::ZstdCompressor::kMostInput;

bool output(const uint8_t* src, size_t n) {
    while (n) {
        const auto wrote = write(1, src, n);
        if (wrote <= 0) return false;
        src += wrote;
        n -= static_cast<size_t>(wrote);
    }
    return true;
}

bool encode(int fd) {
    usr::ZstdCompressor codec;
    Bytes src, dst;
    constexpr size_t header = 12;
    if (!src.resize(kBlock) || !dst.resize(header + kBlock)) return false;
    bool first = true;
    for (;;) {
        size_t n = 0;
        while (n < kBlock) {
            const auto got = read(fd, src.data() + n, kBlock - n);
            if (got < 0) return false;
            if (!got) break;
            n += static_cast<size_t>(got);
        }
        if (!first && !n) return true;
        first = false;
        auto* p = dst.data();
        size_t len = codec.compress(src.data(), n, p, dst.size());
        if (!len) {
            // One raw block, including the empty stream (RFC 8878, section 3.1.1).
            abi::wr_le32(p, 0xfd2fb528u);
            p[4] = 0xa0;
            abi::wr_le32(p + 5, static_cast<uint32_t>(n));
            const auto block = static_cast<uint32_t>((n << 3) | 1);
            for (unsigned i = 0; i < 3; ++i) p[9 + i] = static_cast<uint8_t>(block >> (8 * i));
            __builtin_memcpy(p + header, src.data(), n);
            len = header + n;
        }
        if (!output(p, len)) return false;
        if (n < kBlock) return true;
    }
}

bool take(int fd, Bytes& data, size_t n) {
    size_t pos = data.size();
    if (n > SIZE_MAX / 2 - pos || !data.resize(pos + n)) return false;
    while (pos < data.size()) {
        const auto got = read(fd, data.data() + pos, data.size() - pos);
        if (got <= 0) return false;
        pos += static_cast<size_t>(got);
    }
    return true;
}

bool decode(int fd) {
    Bytes frame, dst;
    bool seen = false;
    for (;;) {
        frame.clear();
        uint8_t first;
        const auto got = read(fd, &first, 1);
        if (!got) return seen;
        if (got < 0 || !frame.push(first) || !take(fd, frame, 3)) return false;
        const auto magic = abi::rd_le32(frame.data());
        if ((magic & 0xfffffff0u) == 0x184d2a50u) {
            if (!take(fd, frame, 4)) return false;
            size_t left = abi::rd_le32(frame.data() + 4);
            while (left) {
                frame.clear();
                const size_t n = left < kBlock ? left : kBlock;
                if (!take(fd, frame, n)) return false;
                left -= n;
            }
            seen = true;
            continue;
        }
        if (magic != 0xfd2fb528u || !take(fd, frame, 1)) return false;
        const unsigned flags = frame[4], size_code = flags >> 6;
        const bool single = flags & 32;
        constexpr size_t dict[] = {0, 1, 2, 4};
        const size_t size_bytes = size_code ? 1u << size_code : single;
        if (!take(fd, frame, !single + dict[flags & 3] + size_bytes)) return false;
        // Bound decoded storage by the blocks actually read, independent of the declared size.
        size_t bound = 0;
        for (;;) {
            if (!take(fd, frame, 3)) return false;
            const auto bh = usr::detail::rd_le24(frame.data() + frame.size() - 3);
            const unsigned type = (bh >> 1) & 3;
            const size_t n = bh >> 3;
            if (type == 3 || n > kBlock || bound > SIZE_MAX / 2 - kBlock || !take(fd, frame, type == 1 ? 1 : n))
                return false;
            bound += type == 2 ? kBlock : n;
            if (bh & 1) break;
        }
        if ((flags & 4) && !take(fd, frame, 4)) return false;
        size_t len = 0;
        if (!dst.resize(bound ? bound : 1) ||
            !usr::decompress_zstd(frame.data(), frame.size(), dst.data(), bound, &len) || !output(dst.data(), len))
            return false;
        seen = true;
    }
}
} // namespace

extern "C" int main(int argc, char** argv) {
    bool decompress = false;
    const char* name = nullptr;
    for (int i = 1; i < argc; ++i) {
        if (argv[i][0] == '-' && argv[i][1]) {
            for (const char* opt = argv[i] + 1; *opt; ++opt) {
                if (*opt == 'd') decompress = true;
                else if (*opt != 'c') return fprintf(stderr, "usage: zstd [-dc] [file]\n"), 2;
            }
        } else if (name) return fprintf(stderr, "usage: zstd [-dc] [file]\n"), 2;
        else name = argv[i];
    }
    const int fd = name && strcmp(name, "-") ? open(name, O_RDONLY) : 0;
    const bool ok = fd >= 0 && (decompress ? decode(fd) : encode(fd));
    if (fd > 0) close(fd);
    if (!ok) fprintf(stderr, "zstd: invalid stream, insufficient memory or I/O error\n");
    return ok ? 0 : 1;
}
