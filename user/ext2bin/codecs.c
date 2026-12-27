// Streaming xz and bzip2 filters for the optional compression tools.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <bzlib.h>
#include <lzma.h>

void bz_internal_error(int code) {
    fprintf(stderr, "bzip2: internal error %d\n", code);
    exit(1);
}

static int filter(int fd, int xz, int decode) {
    static unsigned char in[32768], out[32768];
    lzma_stream lz = LZMA_STREAM_INIT;
    bz_stream bz = {0};
    if (xz) {
        lzma_ret status = decode ? lzma_stream_decoder(&lz, UINT64_MAX, LZMA_CONCATENATED)
                                 : lzma_easy_encoder(&lz, 1, LZMA_CHECK_CRC64);
        if (status != LZMA_OK) return 1;
    } else if ((decode ? BZ2_bzDecompressInit(&bz, 0, 1) : BZ2_bzCompressInit(&bz, 1, 0, 30)) != BZ_OK) {
        return 1;
    }

    int eof = 0, ended = 0, result = 1;
    size_t left = 0;
    for (;;) {
        if (!left && !eof) {
            ssize_t n = read(fd, in, sizeof(in));
            if (n < 0) break;
            eof = n == 0;
            left = (size_t)n;
            if (xz) lz.next_in = in;
            else bz.next_in = (char*)in;
        }
        size_t before = left, produced;
        if (xz) {
            lz.avail_in = left;
            lz.next_out = out;
            lz.avail_out = sizeof(out);
            lzma_ret status = lzma_code(&lz, eof ? LZMA_FINISH : LZMA_RUN);
            if (status != LZMA_OK && status != LZMA_STREAM_END) break;
            ended = status == LZMA_STREAM_END;
            left = lz.avail_in;
            produced = sizeof(out) - lz.avail_out;
        } else {
            if (ended) {
                if (eof) { result = 0; break; }
                char* next = bz.next_in;
                BZ2_bzDecompressEnd(&bz);
                if (BZ2_bzDecompressInit(&bz, 0, 1) != BZ_OK) return 1;
                bz.next_in = next;
            }
            bz.avail_in = (unsigned)left;
            bz.next_out = (char*)out;
            bz.avail_out = sizeof(out);
            int status = decode ? BZ2_bzDecompress(&bz) : BZ2_bzCompress(&bz, eof ? BZ_FINISH : BZ_RUN);
            if (status < 0) break;
            ended = status == BZ_STREAM_END;
            left = bz.avail_in;
            produced = sizeof(out) - bz.avail_out;
        }
        for (size_t pos = 0; pos < produced;) {
            ssize_t n = write(1, out + pos, produced - pos);
            if (n <= 0) goto done;
            pos += (size_t)n;
        }
        if (ended && (xz || !decode)) { result = 0; break; }
        if (!ended && before == left && !produced) break;
    }
done:
    if (xz) lzma_end(&lz);
    else if (decode) BZ2_bzDecompressEnd(&bz);
    else BZ2_bzCompressEnd(&bz);
    return result;
}

int main(int argc, char** argv) {
    const char* slash = strrchr(argv[0], '/');
    const char* tool = slash ? slash + 1 : argv[0];
    const char* path = NULL;
    int decode = 0;
    for (int i = 1; i < argc; ++i) {
        if (argv[i][0] == '-' && argv[i][1]) {
            for (const char* p = argv[i] + 1; *p; ++p) {
                if (*p == 'd') decode = 1;
                else if (*p != 'c') goto usage;
            }
        } else if (path) goto usage;
        else path = argv[i];
    }
    int fd = path && strcmp(path, "-") ? open(path, O_RDONLY) : 0;
    int rc = fd < 0 || filter(fd, !strcmp(tool, "xz"), decode);
    if (fd > 0) close(fd);
    if (rc) fprintf(stderr, "%s: invalid stream, insufficient memory or I/O error\n", tool);
    return rc;
usage:
    fprintf(stderr, "usage: %s [-dc] [file]\n", tool);
    return 2;
}
