// The shown buffer (/dev/fb0/data) read back as a frame and compared with a reference, with injected faults
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/unistd.h"

#ifndef FBSHOWN_DIR
#define FBSHOWN_DIR "/dev/fb0"
#endif

namespace fbshown {

// Number after key in a /dev/fb0/ctl text, fallback when absent
inline uint32_t field(const char* t, const char* key, uint32_t fallback) {
    const char* p = strstr(t, key);
    if (!p) return fallback;
    p += strlen(key);
    if (*p < '0' || *p > '9') return fallback;
    uint32_t v = 0;
    while (*p >= '0' && *p <= '9') v = v * 10u + static_cast<uint32_t>(*p++ - '0');
    return v;
}

inline bool read_ctl(char* text, size_t size) {
    const int fd = open(FBSHOWN_DIR "/ctl", O_RDONLY);
    if (fd < 0) return false;
    const ssize_t n = read(fd, text, size - 1);
    close(fd);
    text[n > 0 ? n : 0] = '\0';
    return n > 0;
}

// Faults a broken display path would show, applied to the read-back to prove that the checks see them
enum class Fault { kNone, kPitch, kFlip, kStale, kFormat, kTile, kPartial };
inline Fault parse_fault(const char* s) {
    static const char* const kNames[] = {"none", "pitch", "flip", "stale", "format", "tile", "partial"};
    for (int i = 0; i < 7; ++i)
        if (!strcmp(s, kNames[i])) return static_cast<Fault>(i);
    return Fault::kNone;
}

// Top-down 0x00RRGGBB pixels
struct Frame {
    uint32_t w = 0, h = 0;
    uint32_t* px = nullptr;
    Frame() = default;
    Frame(const Frame&) = delete;
    Frame& operator=(const Frame&) = delete;
    ~Frame() { free(px); }
    bool alloc(uint32_t width, uint32_t height) {
        free(px);
        w = width, h = height;
        px = static_cast<uint32_t*>(calloc(size_t{w} * h, 4));
        return px != nullptr;
    }
    uint32_t& at(uint32_t x, uint32_t y) { return px[size_t{y} * w + x]; }
    uint32_t at(uint32_t x, uint32_t y) const { return px[size_t{y} * w + x]; }
    void copy(const Frame& o) { memcpy(px, o.px, size_t{w} * h * 4); }
};

struct Diff {
    uint32_t count = 0, x = 0, y = 0, got = 0, want = 0;
};

// Pixels whose channels differ by more than tol; the first one in scan order
inline Diff compare(const Frame& got, const Frame& want, int tol) {
    Diff d;
    for (uint32_t y = 0; y < want.h; ++y)
        for (uint32_t x = 0; x < want.w; ++x) {
            const uint32_t g = got.at(x, y), e = want.at(x, y);
            bool bad = false;
            for (int s = 0; s < 24; s += 8) {
                const int c = static_cast<int>(g >> s & 0xffu) - static_cast<int>(e >> s & 0xffu);
                bad |= c > tol || -c > tol;
            }
            if (bad && !d.count++) d.x = x, d.y = y, d.got = g, d.want = e;
        }
    return d;
}

// The screen as /dev/fb0/ctl describes it (32-bit xrgb8888 only) and its shown buffer
struct Shown {
    uint32_t w = 0, h = 0, pitch = 0;
    Fault fault = Fault::kNone;
    int fd = -1;
    uint8_t *rows = nullptr, *prev = nullptr; // this and the previous read-back
    char ctl[2048]{};

    Shown() = default;
    Shown(const Shown&) = delete;
    Shown& operator=(const Shown&) = delete;
    ~Shown() {
        if (fd >= 0) close(fd);
        free(rows), free(prev);
    }
    bool open_fb(Fault f) {
        fault = f;
        uint32_t bpp = 0;
        if (!read_ctl(ctl, sizeof(ctl)) || sscanf(ctl, "%ux%ux%u", &w, &h, &bpp) != 3 || bpp != 32 || !w || !h) return false;
        pitch = field(ctl, " pitch=", w * 4);
        const size_t bytes = size_t{pitch} * h;
        rows = static_cast<uint8_t*>(calloc(bytes, 1)), prev = static_cast<uint8_t*>(calloc(bytes, 1));
        fd = open(FBSHOWN_DIR "/data", O_RDONLY);
        return rows && prev && fd >= 0 && pitch >= w * 4;
    }
    // Reads the whole shown buffer into out (w x h), the fault applied
    bool capture(Frame& out) {
        const size_t bytes = size_t{pitch} * h;
        memcpy(prev, rows, bytes);
        for (size_t done = 0; done < bytes;) {
            const ssize_t n = pread(fd, rows + done, bytes - done, static_cast<off_t>(done));
            if (n <= 0) return false;
            done += static_cast<size_t>(n);
        }
        if (out.w != w || out.h != h) return false;
        const uint32_t half = h / 2;
        for (uint32_t y = 0; y < h; ++y)
            for (uint32_t x = 0; x < w; ++x) {
                const uint8_t* base = fault == Fault::kStale || (fault == Fault::kPartial && y >= half) ? prev : rows;
                size_t off = size_t{y} * pitch + size_t{x} * 4;
                if (fault == Fault::kFlip) off = size_t{h - 1 - y} * pitch + size_t{x} * 4;
                if (fault == Fault::kPitch) off = size_t{y} * (pitch + 64) + size_t{x} * 4;
                // linear memory read as 64-byte x 4-row GOBs
                if (fault == Fault::kTile) off = (size_t{y / 4} * (pitch / 64) + x * 4 / 64) * 256 + y % 4 * 64 + x * 4 % 64;
                const uint8_t* p = off + 4 <= bytes ? base + off : base;
                uint32_t v = uint32_t{p[2]} << 16 | uint32_t{p[1]} << 8 | p[0]; // xrgb8888: b, g, r, x
                if (fault == Fault::kFormat) v = uint32_t{p[0]} << 16 | uint32_t{p[1]} << 8 | p[2];
                out.at(x, y) = v;
            }
        return true;
    }
    // What gpu-srv last told the display to read (shown=<offset>:<pitch>) against the driver's readout of the
    // display registers (scanout=), where /dev/fb0/ctl reports both
    bool same_scanout(const char** why) {
        char now[2048];
        if (!read_ctl(now, sizeof(now))) return true;
        if (strstr(now, " scanout_blocklinear=")) return *why = "display reads a surface the driver does not know", false;
        const char *a = strstr(now, " shown="), *b = strstr(now, " scanout=");
        if (!a || !b) return true;
        a += 7, b += 9;
        auto end = [](char ch) { return ch == '\0' || ch == ' ' || ch == '\n'; };
        while (!end(*a) && *a == *b) ++a, ++b;
        if (!end(*a) || !end(*b)) return *why = "display registers differ from the shown buffer", false;
        return true;
    }
};

} // namespace fbshown
