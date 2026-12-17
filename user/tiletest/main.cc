// Colour buffers in the driver's layout: read back through GPU and CPU view, and what the display shows after each flip
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "common/drm2d.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/unistd.h"

namespace {

alignas(4096) abi::IoRing ring;
unsigned checks, failed;

#define CHECK(c, ...) do { ++checks; if (!(c)) ++failed, printf("FAIL %d: %s: ", __LINE__, #c), printf(__VA_ARGS__), printf("\n"); } while (0)

struct Status {
    char text[4096]{};
    Status() {
        const int fd = open("/dev/fb0/ctl", O_RDONLY);
        if (fd >= 0 && read(fd, text, sizeof(text) - 1) < 0) text[0] = 0; // once: each read may wait for a frame
        if (fd >= 0) close(fd);
    }
    const char* at(const char* key) const {
        for (const char* p = text; (p = strstr(p, key)); ++p)
            if (p != text && p[-1] == ' ' && p[strlen(key)] == '=') return p + strlen(key) + 1;
        return nullptr;
    }
    unsigned long num(const char* key) const { const char* p = at(key); return p ? strtoul(p, nullptr, 10) : ~0ul; }
    bool same(const Status& o, const char* key) const {
        const char *a = at(key), *b = o.at(key);
        if (!a || !b) return false;
        const size_t n = strcspn(a, " \n");
        return n == strcspn(b, " \n") && !memcmp(a, b, n);
    }
};

bool set(const char* what) {
    const int fd = open("/dev/fb0/ctl", O_WRONLY);
    const bool ok = fd >= 0 && write(fd, what, strlen(what)) > 0;
    if (fd >= 0) close(fd);
    return ok;
}

uint32_t hash(uint32_t v) { return v ^= v >> 15, v *= 0x2c1b3c6d, v ^= v >> 12, v *= 0x297a2d39, v ^ v >> 15; }
uint32_t rnd(uint32_t n) { static uint32_t s; return hash(++s) % n; }

// Every pixel differs from its neighbours.
void paint(uint32_t* p, uint32_t w, uint32_t h, uint32_t seed) {
    for (uint32_t i = 0; i < w * h; ++i) p[i] = hash(i + seed * 0x01000193);
}

struct Test {
    usr::Drm2d d{ring};
    uint32_t *want = nullptr, *got = nullptr;

    uint32_t buffer(uint32_t w, uint32_t h, bool tiled) {
        if (!tiled) return d.create(abi::Fmt2d::kArgb8888, w, h, w * 4, abi::kGemFlagVram);
        abi::DrmReq q{};
        abi::DrmResp r{};
        q.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate), q.flags = abi::kGemFlagVram, q.width = w, q.height = h;
        q.x = abi::kTexUseTarget | abi::kTexUseScanout;
        const unsigned long before = Status().num("tiled");
        const int32_t s = d.call(q, r);
        const unsigned long after = Status().num("tiled");
        CHECK(!s && after == before + 1, "status %d, tiled buffers %lu then %lu", s, before, after);
        return s ? 0 : r.handle;
    }
    bool write(uint32_t h, uint32_t w, uint32_t rows, const uint32_t* p) { return d.write(h, abi::Fmt2d::kArgb8888, 0, 0, w, rows, p, w * 4); }
    void copy(uint32_t to, uint32_t from, uint32_t x, uint32_t y, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
        d.begin(abi::GpuCmdOp::kBlit2d), d.put(to, from, x, y, sx, sy, w, h), d.end();
    }
    unsigned wrong(uint32_t h, uint32_t w, uint32_t rows, const uint32_t* p) {
        memset(got, 0x55, size_t{w} * rows * 4);
        if (!d.read(h, abi::Fmt2d::kArgb8888, 0, 0, w, rows, got, w * 4)) return ~0u;
        unsigned n = 0;
        for (uint32_t i = 0; i < w * rows; ++i) n += (got[i] ^ p[i]) & 0xffffff ? 1 : 0;
        return n;
    }

    void pixels(uint32_t w, uint32_t h) {
        const uint32_t tiled = buffer(w, h, true), other = buffer(w, h, true), twin = buffer(w, h, false), back = buffer(w, h, false);
        const auto same = [&](uint32_t t, const char* what) {
            const unsigned cpu = wrong(t, w, h, want);
            copy(back, t, 0, 0, 0, 0, w, h);
            const int32_t s = d.submit();
            const unsigned gpu = wrong(back, w, h, want);
            CHECK(!cpu && !s && !gpu, "%ux%u %s: wrong pixels %u through the CPU view, %u through the GPU, status %d", w, h, what, cpu, gpu, s);
        };
        CHECK(tiled && other && twin && back, "%ux%u: buffers", w, h);
        paint(want, w, h, 1);
        CHECK(write(tiled, w, h, want), "upload");
        same(tiled, "upload");
        paint(want, w, h, 2);
        CHECK(write(twin, w, h, want) && !wrong(twin, w, h, want), "linear upload");
        copy(tiled, twin, 0, 0, 0, 0, w, h);
        same(tiled, "copy from linear");
        copy(other, tiled, 0, 0, 0, 0, w, h);
        same(other, "copy from tiled");
        // The same commands on the tiled and on the linear buffer, overlapping copies and clipped ones, too
        for (uint32_t i = 0; i < 200; ++i) {
            const uint32_t bw = 1 + rnd(w), bh = 1 + rnd(h), x = rnd(w), y = rnd(h), sx = rnd(w), sy = rnd(h), kind = rnd(4), c = rnd(1u << 24);
            const uint32_t cw = bw < w - x ? bw : w - x, ch = bh < h - y ? bh : h - y, mw = cw < w - sx ? cw : w - sx, mh = ch < h - sy ? ch : h - sy;
            const uint32_t both[] = {tiled, twin};
            for (const uint32_t t : both) {
                if (kind == 0) d.begin(abi::GpuCmdOp::kFillRect), d.put(t, x, y, cw, ch, c), d.end();
                else if (kind == 1) copy(t, other, x, y, sx, sy, mw, mh);
                else if (kind == 2) copy(t, t, x, y, sx, sy, mw, mh);
                else if (w >= 8 && h >= 8) {
                    d.begin(abi::GpuCmdOp::kBlitMono1bpp), d.put(t, x % (w - 7), y % (h - 7), 8u, 8u, c, ~c & 0xffffff, hash(c), hash(~c)), d.end();
                }
            }
        }
        const int32_t s = d.submit();
        CHECK(!s && d.read(twin, abi::Fmt2d::kArgb8888, 0, 0, w, h, want, w * 4), "commands: status %d", s);
        same(tiled, "200 commands");
        d.destroy(tiled), d.destroy(other), d.destroy(twin), d.destroy(back);
    }

    int32_t flip(uint32_t h) {
        abi::DrmReq q{};
        abi::DrmResp r{};
        q.op = static_cast<uint32_t>(abi::DrmOp::kPageFlip), q.handle = h, q.flags = abi::kPageFlipFlagVsync;
        return d.call(q, r);
    }

    // The registers of the plane against the buffer of each flip
    void flips(uint32_t frames) {
        constexpr uint32_t kN = 4;
        uint32_t h[kN];
        unsigned long at[kN], stride[kN];
        const uint32_t w = d.width, rows = d.height;
        for (uint32_t i = 0; i < kN; ++i) {
            h[i] = buffer(w, rows, i < 3), paint(want, w, rows, 10 + i);
            CHECK(h[i] && write(h[i], w, rows, want), "buffer %u", i);
        }
        unsigned bad = 0;
        for (uint32_t k = 0; k < frames; ++k) {
            const uint32_t i = k < kN ? k : rnd(kN);
            const int32_t s = flip(h[i]);
            const Status now;
            const unsigned long tiled = now.num("plane_tiled"), off = now.num("plane_offset"), pitch = now.num("plane_stride");
            const char* colon = now.at("shown") ? strchr(now.at("shown"), ':') : nullptr;
            bool ok = !s && tiled == (i < 3) && off == now.num("shown") && colon && pitch == strtoul(colon + 1, nullptr, 10);
            if (k < kN) {
                at[i] = off, stride[i] = pitch;
                for (uint32_t j = 0; j < i; ++j) ok = ok && at[j] != off;
                ok = ok && pitch >= w * 4 && (i == 3 || pitch % 512 == 0);
                printf("buffer %u: plane tiled %lu offset %lu stride %lu\n", i, tiled, off, pitch);
                paint(want, w, rows, 10 + i);
                const unsigned n = wrong(0, w, rows, want);
                CHECK(!n, "picture %u on the screen: %u wrong pixels", i, n);
            }
            ok = ok && off == at[i] && pitch == stride[i];
            if (!ok && ++bad <= 5) printf("flip %u to buffer %u: status %d tiled %lu offset %lu stride %lu\n", k, i, s, tiled, off, pitch);
        }
        CHECK(!bad, "%u of %u flips", bad, frames);
        sums(h, w, rows, frames);
        for (const uint32_t b : h) d.destroy(b);
    }

    // Checksums of shown frames, if the driver has them: the same picture in tiles and in rows, then flips between known ones
    void sums(const uint32_t* h, uint32_t w, uint32_t rows, uint32_t frames) {
        if (!set("set crc 1")) return void(printf("checksums of frames: not available\n"));
        const auto still = [&](uint32_t b, Status& s) { // the third frame that ends after the flip
            const int32_t e = flip(b);
            for (uint32_t i = 0; i < 3; ++i) s = Status();
            return !e && s.at("crc");
        };
        static Status a, again, rowsum, pixel, untiled, sum[4], tile2;
        paint(want, w, rows, 20);
        CHECK(write(h[0], w, rows, want) && write(h[3], w, rows, want) && write(h[1], w, rows, want), "pictures");
        CHECK(still(h[0], a) && still(h[1], tile2) && still(h[0], again) && still(h[3], rowsum), "checksums");
        CHECK(a.same(again, "crc"), "the same picture twice");
        const bool still_set = flip(h[0]) == 0 && set("set plane_tiled 0");
        for (uint32_t i = 0; i < 3; ++i) untiled = Status();
        CHECK(still_set && untiled.at("crc") && !untiled.same(a, "crc"), "tiles shown as rows have another checksum");
        want[w * (rows / 2) + w / 3] ^= 0x010000;
        CHECK(write(h[3], w, rows, want) && still(h[3], pixel) && !pixel.same(a, "crc"), "one changed pixel");
        CHECK(a.same(rowsum, "crc"), "the same picture in tiles and in rows");
        CHECK(a.same(tile2, "crc"), "the same picture in two tiled buffers");
        for (uint32_t i = 0; i < 4; ++i) {
            paint(want, w, rows, 30 + i);
            CHECK(write(h[i], w, rows, want) && still(h[i], sum[i]), "picture %u", i);
            for (uint32_t j = 0; j < i; ++j) CHECK(!sum[i].same(sum[j], "crc"), "pictures %u and %u", i, j);
        }
        unsigned foreign = 0, missed = 0;
        unsigned long last = Status().num("crc_frame");
        for (uint32_t k = 0; k < frames; ++k) {
            const int32_t e = flip(h[rnd(4)]);
            const Status s;
            bool known = false;
            for (const Status& p : sum) known = known || s.same(p, "crc");
            foreign += e || !known, missed += s.num("crc_frame") - last - 1, last = s.num("crc_frame");
        }
        CHECK(!foreign, "%u of %u frames are none of the pictures", foreign, frames);
        printf("checksums: %u flips, %u of their frames foreign, %u more frames not looked at\n", frames, foreign, missed);
        CHECK(set("set crc 0"), "off");
    }

    // Shows tiles until it is stopped: for starts of another driver in that state
    bool hold() {
        if (!d.open() || !set("set tile_scanout 1")) return false;
        want = static_cast<uint32_t*>(malloc(size_t{d.width} * d.height * 4));
        const uint32_t h = want ? buffer(d.width, d.height, true) : 0;
        if (want) paint(want, d.width, d.height, 1);
        CHECK(h && write(h, d.width, d.height, want) && !flip(h) && Status().num("plane_tiled") == 1, "shown");
        printf("tiletest: %s\n", failed ? "no tiles on the screen" : "shows tiles"), fflush(stdout);
        for (uint32_t i = 0; !failed && i < 60; ++i) sleep(1);
        return !failed;
    }

    bool run(uint32_t frames) {
        if (!d.open()) return printf("tiletest: no device\n"), false;
        const Status s;
        if (!s.at("tile_scanout") || !s.at("plane_tiled")) return printf("tiletest: %s has no layout of its own\n", d.driver), true;
        const unsigned long was = s.num("tile_scanout");
        const size_t bytes = size_t{d.width} * d.height * 4;
        want = static_cast<uint32_t*>(malloc(bytes)), got = static_cast<uint32_t*>(malloc(bytes));
        if (!want || !got || !set("set tile_scanout 1")) return printf("tiletest: no memory or no right to the settings\n"), false;
        pixels(d.width, d.height);
        pixels(333, 77);
        pixels(129, 9);
        flips(frames);
        if (!was) CHECK(set("set tile_scanout 0"), "setting");
        return true;
    }
};

} // namespace

extern "C" int main(int argc, char** argv) {
    usr::ring_init(ring);
    static Test t;
    if (argc > 1 && !strcmp(argv[1], "hold")) return !t.hold();
    const bool ran = t.run(argc > 1 ? static_cast<uint32_t>(strtoul(argv[1], nullptr, 10)) : 300);
    printf("tiletest: %u checks, %u failed\n", checks, failed);
    return !ran || failed;
}
