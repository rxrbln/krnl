// Record fixed-format HDA PCM to a WAV file.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/endian.h"
#include "common/ring_client.h"
#include "libc/fcntl.h"
#include "libc/getopt.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/unistd.h"

namespace {

bool write_all(int fd, const uint8_t* data, size_t bytes) {
    while (bytes) {
        const ssize_t n = write(fd, data, bytes);
        if (n <= 0) return false;
        data += n;
        bytes -= n;
    }
    return true;
}

bool record(int in, int out, uint32_t seconds, uint32_t warmup) {
    constexpr uint32_t rate = 48000;
    uint32_t left = seconds * rate * 4;
    uint8_t header[44] = {'R','I','F','F',0,0,0,0,'W','A','V','E','f','m','t',' ',
                          16,0,0,0,1,0,2,0,0,0,0,0,0,0,0,0,4,0,16,0,'d','a','t','a'};
    abi::wr_le32(header + 4, left + 36);
    abi::wr_le32(header + 24, rate);
    abi::wr_le32(header + 28, rate * 4);
    abi::wr_le32(header + 40, left);
    if (out >= 0 && !write_all(out, header, sizeof(header))) return false;
    uint8_t pcm[4096];
    // Drain the bias transient before measuring or saving the requested frames.
    for (uint32_t skip = warmup * rate * 4; skip;) {
        const ssize_t n = read(in, pcm, skip < sizeof(pcm) ? skip : sizeof(pcm));
        if (n <= 0 || n % 4) return false;
        skip -= n;
    }
    uint32_t peak = 0;
    while (left) {
        const ssize_t n = read(in, pcm, left < sizeof(pcm) ? left : sizeof(pcm));
        if (n <= 0 || n % 4 || (out >= 0 && !write_all(out, pcm, n))) return false;
        for (ssize_t i = 0; i < n; i += 2) {
            const int32_t v = static_cast<int16_t>(abi::rd_le16(pcm + i));
            const uint32_t magnitude = static_cast<uint32_t>(v < 0 ? -v : v);
            if (magnitude > peak) peak = magnitude;
        }
        left -= n;
    }
    printf("%u s, peak %u/32768\n", seconds, peak);
    return true;
}

} // namespace

extern "C" int main(int argc, char** argv) {
    char device[] = "/dev/snd/pcmC0D0c";
    uint32_t seconds = 5, warmup = 0;
    int opt;
    while ((opt = getopt(argc, argv, "c:d:w:")) != -1) {
        if (opt != 'c' && opt != 'd' && opt != 'w') break;
        char* end = nullptr;
        const long n = strtol(optarg, &end, 10);
        if (end == optarg || *end) break;
        if (opt == 'c' && n >= 0 && n <= 3) device[13] = static_cast<char>('0' + n);
        else if (opt == 'w' && n >= 0 && n <= 10) warmup = static_cast<uint32_t>(n);
        else if (opt == 'd' && n > 0 && n <= 3600) seconds = static_cast<uint32_t>(n);
        else break;
    }
    if (opt != -1 || optind + 1 < argc) {
        fprintf(stderr, "usage: arecord [-c card] [-d seconds] [-w warmup_seconds] [output.wav]\n");
        return 2;
    }
    const int in = open(device, O_RDONLY);
    if (in < 0) { perror(device); return 1; }
    if (optind == argc) {
        const bool ok = record(in, -1, seconds, warmup);
        close(in);
        if (!ok) fprintf(stderr, "arecord: capture failed\n");
        return ok ? 0 : 1;
    }
    // libc open currently ignores creation permissions.
    abi::IoRing ring;
    usr::ring_init(ring);
    const int out = usr::p9_open(ring, argv[optind], abi::kOpenWrite | abi::kOpenCreate | abi::kOpenExclusive |
                                                      abi::kCreateMode | (0600u << abi::kCreateModeShift));
    if (out < 0) {
        fprintf(stderr, "arecord: cannot create %s\n", argv[optind]);
        close(in);
        return 1;
    }
    const bool ok = record(in, out, seconds, warmup);
    close(in);
    if (close(out) < 0 || !ok) {
        fprintf(stderr, "arecord: recording failed\n");
        unlink(argv[optind]);
        return 1;
    }
    return 0;
}
