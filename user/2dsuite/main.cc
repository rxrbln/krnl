// 2D conformance test: fills, copies, composition and text in every format, checked by read-back against a reference
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "SDL/SDL.h"
#include "common/drm2d.h"
#include "common/fbshown.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/time.h"
#include "libc/unistd.h"

namespace {

using abi::CompOp;
using abi::Fmt2d;
using abi::GpuCmdOp;

alignas(4096) abi::IoRing g_ring;
int g_pass = 0, g_fail = 0, g_group_fail = 0;
unsigned g_wide = 0; // pixels more than one step from the exact result
bool g_verbose = false;
fbshown::Fault g_fault = fbshown::Fault::kNone;

constexpr Fmt2d kFormats[] = {
    Fmt2d::kRgb565, Fmt2d::kBgr565, Fmt2d::kXrgb1555, Fmt2d::kArgb1555, Fmt2d::kArgb4444, Fmt2d::kRgb888, Fmt2d::kBgr888,
    Fmt2d::kXrgb8888, Fmt2d::kArgb8888, Fmt2d::kXbgr8888, Fmt2d::kAbgr8888, Fmt2d::kXrgb2101010, Fmt2d::kArgb2101010,
    Fmt2d::kA8, Fmt2d::kA1};
constexpr int kColorFormats = 14; // all but kA1 can be a destination
const char* const kFmtName[] = {"native", "rgb565", "bgr565", "xrgb1555", "argb1555", "argb4444", "rgb888", "bgr888", "xrgb8888",
                                "argb8888", "xbgr8888", "abgr8888", "xrgb2101010", "argb2101010", "a8", "a1"};
const char* const kOpName[] = {"clear", "src", "dst", "over", "over-reverse", "in", "in-reverse", "out", "out-reverse", "atop",
                               "atop-reverse", "xor", "add"};

const char* name(Fmt2d f) { return kFmtName[static_cast<uint32_t>(f)]; }

uint32_t rnd() {
    static uint32_t s = 0x2545f491u;
    s ^= s << 13, s ^= s >> 17, s ^= s << 5;
    return s;
}

// Component layout (r, g, b, a) of the little-endian pixel word.
struct Layout {
    uint8_t shift[4], bits[4];
};
Layout layout(Fmt2d f) {
    switch (f) {
    case Fmt2d::kRgb565: return {{11, 5, 0, 0}, {5, 6, 5, 0}};
    case Fmt2d::kBgr565: return {{0, 5, 11, 0}, {5, 6, 5, 0}};
    case Fmt2d::kXrgb1555: return {{10, 5, 0, 0}, {5, 5, 5, 0}};
    case Fmt2d::kArgb1555: return {{10, 5, 0, 15}, {5, 5, 5, 1}};
    case Fmt2d::kArgb4444: return {{8, 4, 0, 12}, {4, 4, 4, 4}};
    case Fmt2d::kRgb888:
    case Fmt2d::kXrgb8888: return {{16, 8, 0, 0}, {8, 8, 8, 0}};
    case Fmt2d::kBgr888:
    case Fmt2d::kXbgr8888: return {{0, 8, 16, 0}, {8, 8, 8, 0}};
    case Fmt2d::kArgb8888: return {{16, 8, 0, 24}, {8, 8, 8, 8}};
    case Fmt2d::kAbgr8888: return {{0, 8, 16, 24}, {8, 8, 8, 8}};
    case Fmt2d::kXrgb2101010: return {{20, 10, 0, 0}, {10, 10, 10, 0}};
    case Fmt2d::kArgb2101010: return {{20, 10, 0, 30}, {10, 10, 10, 2}};
    case Fmt2d::kA8: return {{0, 0, 0, 0}, {0, 0, 0, 8}};
    default: return {{0, 0, 0, 0}, {0, 0, 0, 1}};
    }
}

bool same_layout(Fmt2d a, Fmt2d b) {
    const Layout x = layout(a), y = layout(b);
    return usr::fmt2d_bits(a) == usr::fmt2d_bits(b) && !memcmp(x.shift, y.shift, 3) && !memcmp(x.bits, y.bits, 3);
}

struct Color {
    float c[4] = {}; // r, g, b, a
};
Color argb(uint32_t v) {
    Color r;
    for (int k = 0; k < 4; ++k) r.c[k] = static_cast<float>(v >> (k == 3 ? 24 : 16 - 8 * k) & 255u) / 255.0f;
    return r;
}

struct Screen {};

// Surface on the server with a reference copy here, or a window of the visible framebuffer that is restored at the end.
struct Surf {
    usr::Drm2d& d;
    uint32_t h = 0;
    Fmt2d f;
    int w, ht;
    uint32_t pitch;
    uint8_t* px;
    int ox = 0, oy = 0; // window origin
    uint8_t* saved = nullptr;
    Surf(usr::Drm2d& drm, Fmt2d fmt, int width, int height, uint32_t server_pitch = 0)
        : d(drm), f(fmt), w(width), ht(height), pitch((usr::fmt2d_row(fmt, static_cast<uint32_t>(width)) + 3) & ~3u),
          px(static_cast<uint8_t*>(calloc(static_cast<size_t>(height), pitch))) {
        h = d.create(f, static_cast<uint32_t>(w), static_cast<uint32_t>(ht), server_pitch);
        if (px) fill_random();
    }
    Surf(usr::Drm2d& drm, Screen, int width, int height)
        : d(drm), f(Fmt2d::kXrgb8888), w(width), ht(height), pitch(static_cast<uint32_t>(width) * 4),
          px(static_cast<uint8_t*>(calloc(static_cast<size_t>(height), pitch))), ox(48), oy(48) {
        auto* old = static_cast<uint8_t*>(malloc(static_cast<size_t>(height) * pitch));
        if (old && get_rows(old)) saved = old;
        else free(old);
        if (ok()) fill_random();
    }
    ~Surf() {
        if (saved) {
            (void)put_rows(saved);
            d.begin(GpuCmdOp::kPresent), d.put(0u, ox, oy, w, ht), d.end();
            (void)d.submit();
        }
        d.destroy(h), free(px), free(saved);
    }
    Surf(const Surf&) = delete;
    Surf& operator=(const Surf&) = delete;

    bool ok() const { return (h || saved) && px; }
    bool put_rows(const uint8_t* p) {
        return d.write(h, f, static_cast<uint32_t>(ox), static_cast<uint32_t>(oy), static_cast<uint32_t>(w), static_cast<uint32_t>(ht), p, pitch);
    }
    bool get_rows(uint8_t* p) const {
        return d.read(h, f, static_cast<uint32_t>(ox), static_cast<uint32_t>(oy), static_cast<uint32_t>(w), static_cast<uint32_t>(ht), p, pitch);
    }
    // Clip rectangle inside the window, in surface coordinates.
    void put_clip(int x, int y, int cw, int ch) const {
        const int x0 = x > 0 ? x : 0, y0 = y > 0 ? y : 0, x1 = x + cw < w ? x + cw : w, y1 = y + ch < ht ? y + ch : ht;
        d.put(static_cast<uint32_t>(ox + x0), oy + y0, x1 > x0 ? x1 - x0 : 0, y1 > y0 ? y1 - y0 : 0);
    }
    void fill_random() {
        for (uint32_t i = 0; i < pitch * static_cast<uint32_t>(ht); ++i) px[i] = static_cast<uint8_t>(rnd() >> 11);
        if (ok()) (void)put_rows(px);
    }
    uint32_t raw(const uint8_t* base, int x, int y) const {
        const uint8_t* row = base + static_cast<uint32_t>(y) * pitch;
        if (f == Fmt2d::kA1) return row[x >> 3] >> (7 - (x & 7)) & 1u;
        const int n = static_cast<int>(usr::fmt2d_bits(f) / 8);
        uint32_t v = 0;
        for (int b = 0; b < n; ++b) v |= static_cast<uint32_t>(row[x * n + b]) << (8 * b);
        return v;
    }
    void set(uint8_t* base, int x, int y, uint32_t v) const {
        const int n = static_cast<int>(usr::fmt2d_bits(f) / 8);
        for (int b = 0; b < n; ++b) base[static_cast<uint32_t>(y) * pitch + static_cast<uint32_t>(x * n + b)] = static_cast<uint8_t>(v >> (8 * b));
    }
    Color unpack(uint32_t v) const {
        const Layout l = layout(f);
        Color r;
        for (int k = 0; k < 4; ++k) {
            const uint32_t max = (1u << l.bits[k]) - 1u;
            r.c[k] = max ? static_cast<float>(v >> l.shift[k] & max) / static_cast<float>(max) : k == 3 ? 1.0f : 0.0f;
        }
        return r;
    }
    uint32_t pack(const Color& c) const {
        const Layout l = layout(f);
        uint32_t v = 0;
        for (int k = 0; k < 4; ++k) {
            const float max = static_cast<float>((1u << l.bits[k]) - 1u), x = c.c[k] < 0 ? 0 : c.c[k] > 1 ? 1 : c.c[k];
            if (l.bits[k]) v |= static_cast<uint32_t>(x * max + 0.5f) << l.shift[k];
        }
        return v;
    }
    Color get(int x, int y) const { return unpack(raw(px, x, y)); }
};

void group(const char* what) {
    static const char* last = nullptr;
    static int passed = 0;
    if (last) printf("[%s] %s: %d checks, %d failed\n", g_group_fail ? "FAIL" : "PASS", last, g_pass - passed + g_group_fail, g_group_fail);
    last = what, passed = g_pass, g_group_fail = 0;
}

bool result(bool ok) {
    if (ok) ++g_pass;
    else ++g_fail, ++g_group_fail;
    return ok;
}

// Expected image: one value and tolerance per pixel, in steps of the format; untouched pixels and steps 0 are exact.
struct Expect {
    const Surf& s;
    Color* c;
    uint8_t* steps;
    explicit Expect(const Surf& surf)
        : s(surf), c(static_cast<Color*>(calloc(static_cast<size_t>(s.w * s.ht), sizeof(Color)))),
          steps(static_cast<uint8_t*>(calloc(static_cast<size_t>(s.w * s.ht), 1))) {
        for (int y = 0; ok() && y < s.ht; ++y)
            for (int x = 0; x < s.w; ++x) at(x, y) = s.get(x, y);
    }
    ~Expect() { free(c), free(steps); }
    Expect(const Expect&) = delete;
    Expect& operator=(const Expect&) = delete;
    bool ok() const { return c && steps; }
    Color& at(int x, int y) { return c[y * s.w + x]; }
    // One rounding step for the result, one more for a blend unit that rounds colour and factors first.
    static int tolerance(CompOp op, bool linear) {
        return 1 + (op > CompOp::kDst && op < CompOp::kAdd) + linear;
    }
    // A sampler may widen 5 and 6-bit channels to 8 bits by repeating the top ones, up to 2.9 steps of 10 bits off.
    static int widened(Fmt2d src, Fmt2d dst) {
        const int from = layout(src).bits[0], to = layout(dst).bits[0];
        return (from == 5 || from == 6) && to == 10 ? 2 : 0;
    }
    void draw(int x, int y, const Color& v, int tol) {
        Color& o = at(x, y);
        o = v;
        for (float& k : o.c) k = k > 1 ? 1 : k < 0 ? 0 : k;
        steps[y * s.w + x] = static_cast<uint8_t>(steps[y * s.w + x] + tol);
    }
};

// Reads the surface back, compares it and makes the result the new reference.
bool compare(Surf& s, Expect& e, int32_t rc, const char* what) {
    auto* got = static_cast<uint8_t*>(malloc(s.pitch * static_cast<size_t>(s.ht)));
    bool ok = rc == 0 && got && e.ok();
    if (rc) printf("  FAIL %s: command returned %d\n", what, rc);
    if (ok && !s.get_rows(got)) {
        printf("  FAIL %s: read-back\n", what);
        ok = false;
    }
    const Layout l = layout(s.f);
    int bad = 0, x0 = s.w, y0 = s.ht, x1 = -1, y1 = -1;
    for (int y = 0; ok && y < s.ht; ++y)
        for (int x = 0; x < s.w; ++x) {
            bool px_ok = true;
            const uint32_t g = s.raw(got, x, y), w = s.pack(e.at(x, y));
            const Color c = s.unpack(g);
            const int tol = e.steps[y * s.w + x];
            bool wide = false;
            for (int k = 0; k < 4; ++k) {
                if (!l.bits[k]) continue;
                float diff = c.c[k] - e.at(x, y).c[k];
                if (diff < 0) diff = -diff;
                const float step = 1.0f / static_cast<float>((1u << l.bits[k]) - 1u);
                wide |= tol && diff > step + 0.0005f;
                px_ok &= tol ? diff <= step * static_cast<float>(tol) + 0.0005f : (g >> l.shift[k] ^ w >> l.shift[k]) << (32 - l.bits[k]) == 0;
            }
            g_wide += wide;
            if (px_ok) continue;
            if (!bad++) printf("  FAIL %s: pixel %d,%d is %08x, expected %08x within %d\n", what, x, y, g, w, tol);
            x0 = x < x0 ? x : x0, y0 = y < y0 ? y : y0, x1 = x > x1 ? x : x1, y1 = y > y1 ? y : y1;
        }
    // all differing pixels: their count and bounds tell an edge or pitch error from a colour error
    if (bad) printf("  %d pixels differ in %d,%d..%d,%d of %dx%d\n", bad, x0, y0, x1, y1, s.w, s.ht), ok = false;
    if (got) memcpy(s.px, got, s.pitch * static_cast<size_t>(s.ht));
    if (ok && g_verbose) printf("  ok %s\n", what);
    free(got);
    return result(ok);
}

// ---- composition reference ----

struct Rect {
    int dx = 0, dy = 0, dw = 0, dh = 0, sx = 0, sy = 0, sw = 0, sh = 0, mx = 0, my = 0, mw = 0, mh = 0;
};
struct Comp {
    Surf* dst = nullptr;
    const Surf* src = nullptr;
    const Surf* mask = nullptr;
    CompOp op = CompOp::kSrc;
    uint32_t flags = 0, color = 0xffffffffu;
    int cx = 0, cy = 0, cw = 1 << 20, ch = 1 << 20;
};

struct Axis {
    int i0 = 0, i1 = 0;
    float f = 0;
};
bool axis(int p, int d, int dn, int s, int sn, int size, bool linear, Axis& o) {
    int lo = sn < 0 ? s + sn : s, hi = sn < 0 ? s : s + sn;
    lo = lo < 0 ? 0 : lo, hi = hi > size ? size : hi;
    if (!sn || lo >= hi) return false;
    auto floor_div = [](int a, int b) { return a >= 0 ? a / b : -((-a + b - 1) / b); };
    auto clamp = [&](int v) { return v < lo ? lo : v >= hi ? hi - 1 : v; };
    if (!linear) return o.i0 = o.i1 = clamp(s + floor_div((2 * (p - d) + 1) * sn, 2 * dn)), o.f = 0, true;
    // position minus half a pixel, in units of 1 / (2 dn)
    const int t = (2 * (p - d) + 1) * sn - dn, i = floor_div(t, 2 * dn);
    o.f = static_cast<float>(t - i * 2 * dn) / static_cast<float>(2 * dn);
    o.i0 = clamp(s + i), o.i1 = clamp(s + i + 1);
    return true;
}
Color sample(const Surf& s, const Axis& x, const Axis& y) {
    Color r;
    for (int j = 0; j < 2; ++j)
        for (int i = 0; i < 2; ++i) {
            const float w = (i ? x.f : 1 - x.f) * (j ? y.f : 1 - y.f);
            if (w <= 0) continue;
            const Color c = s.get(i ? x.i1 : x.i0, j ? y.i1 : y.i0);
            for (int k = 0; k < 4; ++k) r.c[k] += c.c[k] * w;
        }
    return r;
}
Color blend(CompOp op, const Color& s, const Color& d) {
    const float as = s.c[3], ad = d.c[3];
    float fs = 0, fd = 0;
    switch (op) {
    case CompOp::kSrc: fs = 1; break;
    case CompOp::kDst: fd = 1; break;
    case CompOp::kOver: fs = 1, fd = 1 - as; break;
    case CompOp::kOverReverse: fs = 1 - ad, fd = 1; break;
    case CompOp::kIn: fs = ad; break;
    case CompOp::kInReverse: fd = as; break;
    case CompOp::kOut: fs = 1 - ad; break;
    case CompOp::kOutReverse: fd = 1 - as; break;
    case CompOp::kAtop: fs = ad, fd = 1 - as; break;
    case CompOp::kAtopReverse: fs = 1 - ad, fd = as; break;
    case CompOp::kXor: fs = 1 - ad, fd = 1 - as; break;
    case CompOp::kAdd: fs = fd = 1; break;
    default: break;
    }
    Color r;
    for (int k = 0; k < 4; ++k) r.c[k] = s.c[k] * fs + d.c[k] * fd;
    return r;
}

template <int N> bool composite(const Comp& c, const Rect (&rects)[N], const char* what) {
    Surf& dst = *c.dst;
    const bool linear = c.flags & abi::kCompLinear, straight = c.flags & abi::kCompStraight;
    Expect e(dst);
    if (!e.ok()) return result(false);
    for (const Rect& r : rects)
        for (int y = 0; y < dst.ht; ++y)
            for (int x = 0; x < dst.w; ++x) {
                if (x < r.dx || x >= r.dx + r.dw || y < r.dy || y >= r.dy + r.dh) continue;
                if (x < c.cx || x - c.cx >= c.cw || y < c.cy || y - c.cy >= c.ch) continue;
                Axis u, v;
                Color s = argb(c.color);
                const float a = s.c[3];
                if (c.src) {
                    if (!axis(x, r.dx, r.dw, r.sx, r.sw, c.src->w, linear, u) || !axis(y, r.dy, r.dh, r.sy, r.sh, c.src->ht, linear, v)) continue;
                    Color t = sample(*c.src, u, v);
                    for (int k = 0; k < 3; ++k) t.c[k] *= (straight ? t.c[3] : 1.0f) * s.c[k] * a;
                    t.c[3] *= a;
                    s = t;
                } else if (straight) {
                    for (int k = 0; k < 3; ++k) s.c[k] *= a;
                }
                if (c.mask) {
                    const bool lin = linear && c.mask->f != Fmt2d::kA1;
                    if (!axis(x, r.dx, r.dw, r.mx, r.mw, c.mask->w, lin, u) || !axis(y, r.dy, r.dh, r.my, r.mh, c.mask->ht, lin, v)) continue;
                    const float m = sample(*c.mask, u, v).c[3];
                    for (float& k : s.c) k *= m;
                }
                if (c.op == CompOp::kDst) continue;
                const bool exact = c.op == CompOp::kClear ||
                                   (c.op == CompOp::kSrc && c.src && c.src->f == dst.f && !c.mask && !straight && !linear &&
                                    c.color == 0xffffffffu && r.sw == r.dw && r.sh == r.dh);
                e.draw(x, y, blend(c.op, s, e.at(x, y)), exact ? 0 : e.tolerance(c.op, linear) + (c.src ? e.widened(c.src->f, dst.f) : 0));
            }
    usr::Drm2d& d = dst.d;
    d.begin(GpuCmdOp::kComposite);
    d.put(dst.h, c.src ? c.src->h : abi::kPipeNone, c.mask ? c.mask->h : abi::kPipeNone, static_cast<uint32_t>(c.op), c.flags, 0u,
          c.color);
    dst.put_clip(c.cx, c.cy, c.cw, c.ch);
    for (const Rect& r : rects) {
        d.put(static_cast<uint32_t>(dst.ox + r.dx), dst.oy + r.dy, r.dw, r.dh);
        if (c.src) d.put(static_cast<uint32_t>(r.sx), r.sy, r.sw, r.sh);
        if (c.mask) d.put(static_cast<uint32_t>(r.mx), r.my, r.mw, r.mh);
    }
    d.end();
    return compare(dst, e, d.submit(), what);
}

const char* label(const char* a, const char* b = "", const char* c = "", const char* d = "") {
    static char buf[160];
    snprintf(buf, sizeof(buf), "%s %s %s %s", a, b, c, d);
    return buf;
}

// ---- test groups ----

constexpr int kW = 37, kH = 13;
constexpr uint32_t kPitches[] = {0, 64, 83}; // pixels, 0 = the server's choice
constexpr uint32_t kFilters[] = {0, abi::kCompLinear}, kBackgrounds[] = {0, abi::kTextBackground};
constexpr Fmt2d kAtlasFormats[] = {Fmt2d::kA1, Fmt2d::kA8, Fmt2d::kArgb8888};

void fills_and_copies(usr::Drm2d& d) {
    group("fill");
    for (int i = 0; i < kColorFormats; ++i)
        for (uint32_t pitch_px : kPitches) {
            const Fmt2d f = kFormats[i];
            Surf s(d, f, kW, kH, pitch_px * (usr::fmt2d_bits(f) / 8));
            if (!s.ok()) { result(false), printf("  FAIL create %s\n", name(f)); continue; }
            const uint32_t rgb = rnd() & 0xffffffu;
            Expect e(s);
            Color c = argb(rgb);
            if (f == Fmt2d::kA8) c.c[3] = static_cast<float>(rgb & 255u) / 255.0f;
            for (int y = 2; y < 11; ++y)
                for (int x = 5; x < 34; ++x) e.draw(x, y, c, 0);
            d.begin(GpuCmdOp::kFillRect), d.put(s.h, 5u, 2u, 29u, 9u, rgb), d.end();
            char pitch[24];
            snprintf(pitch, sizeof(pitch), "pitch %u", pitch_px);
            compare(s, e, d.submit(), label("fill", name(f), pitch));
        }

    group("copy between different pitches and scrolling");
    for (int i = 0; i < kColorFormats; ++i) {
        const Fmt2d f = kFormats[i];
        const uint32_t bytes = usr::fmt2d_bits(f) / 8;
        Surf a(d, f, kW, kH, 64 * bytes), b(d, f, 51, 17, 83 * bytes);
        if (!a.ok() || !b.ok()) { result(false); continue; }
        Expect e(a);
        for (int y = 0; y < 9; ++y)
            for (int x = 0; x < 30; ++x) e.draw(3 + x, 2 + y, b.get(11 + x, 5 + y), 0);
        d.begin(GpuCmdOp::kBlit2d), d.put(a.h, b.h, 3u, 2u, 11u, 5u, 30u, 9u), d.end();
        compare(a, e, d.submit(), label("copy", name(f)));
        const int move[4][4] = {{0, 0, 0, 4}, {0, 3, 0, 0}, {5, 0, 0, 0}, {0, 2, 4, 0}}; // dx, dy, sx, sy
        for (const auto& m : move) {
            Expect o(a);
            for (int y = 0; y < 9; ++y)
                for (int x = 0; x < 32; ++x) o.draw(m[0] + x, m[1] + y, a.get(m[2] + x, m[3] + y), 0);
            d.begin(GpuCmdOp::kBlit2d);
            d.put(a.h, a.h, m[0], m[1], m[2], m[3], 32u, 9u), d.end();
            compare(a, o, d.submit(), label("overlapping copy", name(f)));
        }
    }

    group("converting copy");
    for (int i = 0; i < kColorFormats; ++i) {
        Surf a(d, kFormats[i], kW, kH);
        for (int k = 0; a.ok() && k < kColorFormats; ++k) {
            Surf b(d, kFormats[k], kW, kH);
            if (!b.ok()) { result(false); continue; }
            const bool same = same_layout(a.f, b.f); // raw copy, X bits included
            Expect e(a);
            for (int y = 0; y < 10; ++y)
                for (int x = 0; x < 30; ++x)
                    e.draw(4 + x, 1 + y, same ? a.unpack(b.raw(b.px, 2 + x, 3 + y)) : b.get(2 + x, 3 + y), same ? 0 : 1 + e.widened(b.f, a.f));
            d.begin(GpuCmdOp::kBlit2d), d.put(a.h, b.h, 4u, 1u, 2u, 3u, 30u, 10u), d.end();
            compare(a, e, d.submit(), label("copy", name(b.f), "to", name(a.f)));
        }
    }
}

void operators(usr::Drm2d& d) {
    group("operators on every destination");
    Surf src(d, Fmt2d::kArgb8888, 29, 11);
    auto all_ops = [&](Surf& dst, const char* to) {
        if (!dst.ok() || !src.ok()) return void(result(false));
        for (uint32_t op = 0; op < static_cast<uint32_t>(CompOp::kCount); ++op)
            for (uint32_t mode = 0; mode < 4; ++mode) {
                Comp c;
                c.dst = &dst, c.op = static_cast<CompOp>(op);
                if (mode < 2) c.src = &src;
                if (mode & 1) c.flags = abi::kCompStraight;
                if (mode) c.color = mode == 1 ? 0x99ffffffu : 0x80c04020u;
                dst.fill_random();
                composite(c, {Rect{3, 1, 29, 11, 0, 0, 29, 11}}, label(kOpName[op], mode < 2 ? "surface" : "solid", mode & 1 ? "straight" : "premultiplied", to));
            }
    };
    for (int i = 0; i < kColorFormats; ++i) {
        Surf dst(d, kFormats[i], kW, kH);
        all_ops(dst, name(dst.f));
    }
    {
        Surf screen(d, Screen{}, kW, kH);
        all_ops(screen, "screen");
    }
    group("sources and masks of every format");
    Surf dst(d, Fmt2d::kArgb8888, kW, kH), thin(d, Fmt2d::kRgb888, kW, kH), screen(d, Screen{}, kW, kH);
    for (int i = 0; dst.ok() && thin.ok() && screen.ok() && i < kColorFormats; ++i) {
        Surf s(d, kFormats[i], 31, 12);
        if (!s.ok()) { result(false); continue; }
        Surf* const targets[] = {&dst, &thin, &screen};
        for (Surf* to : targets) {
            Comp c;
            c.dst = to, c.src = &s, c.op = CompOp::kOver, c.flags = abi::kCompStraight, c.color = 0xc0ffd0a0u;
            composite(c, {Rect{2, 0, 31, 12, 0, 0, 31, 12}}, label("source", name(s.f), "to", to->saved ? "screen" : name(to->f)));
            c.src = nullptr, c.mask = &s;
            composite(c, {Rect{2, 0, 31, 12, 0, 0, 0, 0, 0, 0, 31, 12}}, label("solid through", name(s.f), "to", to->saved ? "screen" : name(to->f)));
            c.src = &src, c.flags = 0;
            composite(c, {Rect{2, 1, 24, 10, 5, 1, 24, 10, 3, 2, 24, 10}}, label("surface through", name(s.f), "to", to->saved ? "screen" : name(to->f)));
        }
    }
    Surf bits(d, Fmt2d::kA1, 41, 12);
    for (int i = 0; bits.ok() && i < kColorFormats; ++i) {
        Surf to(d, kFormats[i], kW, kH);
        if (!to.ok()) { result(false); continue; }
        Comp c;
        c.dst = &to, c.mask = &bits, c.op = CompOp::kOver, c.color = 0xff80ff40u;
        composite(c, {Rect{1, 1, 33, 11, 0, 0, 0, 0, 7, 0, 33, 11}}, label("solid through a1 to", name(to.f)));
    }
}

void scaling(usr::Drm2d& d) {
    group("scaling, mirroring, clipping, several rectangles");
    Surf dst(d, Fmt2d::kArgb8888, 64, 40), d16(d, Fmt2d::kRgb565, 64, 40), d24(d, Fmt2d::kBgr888, 64, 40),
        screen(d, Screen{}, 64, 40);
    for (int i = 0; i < kColorFormats; ++i) {
        Surf s(d, kFormats[i], 20, 16);
        if (!s.ok() || !dst.ok() || !d16.ok() || !d24.ok() || !screen.ok()) { result(false); continue; }
        Surf* const targets[] = {&dst, &d16, &d24, &screen};
        for (Surf* to : targets)
            for (uint32_t lin : kFilters) {
                Comp c;
                c.dst = to, c.src = &s, c.flags = lin;
                const char* f = lin ? "linear" : "nearest";
                composite(c, {Rect{3, 2, 40, 32, 0, 0, 20, 16}}, label("twice the size", f, name(s.f), to->saved ? "screen" : name(to->f)));
                composite(c, {Rect{3, 2, 10, 8, 0, 0, 20, 16}}, label("half the size", f, name(s.f), to->saved ? "screen" : name(to->f)));
                composite(c, {Rect{0, 0, 18, 21, 4, 3, 6, 7}}, label("3x from an inner rectangle", f, name(s.f), to->saved ? "screen" : name(to->f)));
                composite(c, {Rect{5, 1, 20, 16, 20, 0, -20, 16}}, label("mirrored in x", f, name(s.f), to->saved ? "screen" : name(to->f)));
                composite(c, {Rect{5, 1, 40, 32, 20, 16, -20, -16}}, label("mirrored and scaled", f, name(s.f), to->saved ? "screen" : name(to->f)));
                c.op = CompOp::kOver, c.color = 0x80ffffffu;
                c.cx = 7, c.cy = 5, c.cw = 45, c.ch = 23;
                composite(c, {Rect{-6, -4, 20, 16, 0, 0, 20, 16}, Rect{50, 30, 40, 32, 0, 0, 20, 16}, Rect{12, 8, 24, 16, 2, 2, 12, 8},
                              Rect{20, 12, 20, 16, -5, -3, 20, 16}, Rect{9, 9, 0, 4, 0, 0, 5, 5}, Rect{9, 9, 4, -4, 0, 0, 5, 5}},
                          label("six clipped rectangles", f, name(s.f), to->saved ? "screen" : name(to->f)));
            }
    }
    Surf one(d, Fmt2d::kArgb8888, 1, 1), mask(d, Fmt2d::kA8, 20, 16);
    if (one.ok() && mask.ok()) {
        Comp c;
        c.dst = &dst, c.src = &one, c.flags = abi::kCompLinear;
        composite(c, {Rect{0, 0, 64, 40, 0, 0, 1, 1}}, "1 pixel source over the surface");
        c.src = nullptr, c.mask = &mask, c.op = CompOp::kOver, c.color = 0xff336699u;
        composite(c, {Rect{2, 2, 40, 32, 0, 0, 0, 0, 0, 0, 20, 16}}, "linear a8 mask at twice the size");
    }

    group("source and destination in one surface");
    for (int i = 0; i < kColorFormats; ++i) {
        Surf s(d, kFormats[i], 40, 24);
        if (!s.ok()) { result(false); continue; }
        // the source is read as it was before the command
        Surf before(d, s.f, 40, 24);
        if (!before.ok()) { result(false); continue; }
        memcpy(before.px, s.px, s.pitch * 24u);
        Comp c;
        c.dst = &s, c.src = &before, c.op = CompOp::kOver, c.color = 0xa0ffffffu;
        const uint32_t h = before.h;
        before.h = s.h;
        composite(c, {Rect{4, 3, 30, 18, 0, 0, 30, 18}, Rect{0, 0, 30, 18, 6, 5, 30, 18}}, label("overlap", name(s.f)));
        before.h = h;
    }
}

struct Glyph {
    int x, y, ax, ay, w, h;
    uint32_t fg, bg;
};

// The glyphs as kText runs; consecutive ones of one colour pair share a run.
int32_t draw_text(Surf& dst, const Surf& atlas, const Glyph* g, int n, uint32_t flags, const int clip[4]) {
    usr::Drm2d& d = dst.d;
    d.begin(GpuCmdOp::kText);
    d.put(dst.h, atlas.h, flags, 0u);
    dst.put_clip(clip[0], clip[1], clip[2], clip[3]);
    d.put(0);
    for (int i = 0; i < n;) {
        int k = i + 1;
        while (k < n && g[k].fg == g[i].fg && g[k].bg == g[i].bg) ++k;
        d.put((static_cast<uint32_t>(dst.ox + g[i].x) & 0xffffu) | static_cast<uint32_t>(dst.oy + g[i].y) << 16, static_cast<uint32_t>(k - i), g[i].fg, g[i].bg);
        for (int j = i; j < k; ++j)
            d.put((static_cast<uint32_t>(g[j].x - g[i].x) & 0xffffu) | static_cast<uint32_t>(g[j].y - g[i].y) << 16,
                  static_cast<uint32_t>(g[j].ax | g[j].ay << 16), static_cast<uint32_t>(g[j].w | g[j].h << 16));
        i = k;
    }
    d.end();
    return d.submit();
}

void expect_text(Expect& e, const Surf& atlas, const Glyph* g, int n, bool background, const int clip[4]) {
    for (int i = 0; i < n; ++i)
        for (int y = 0; y < g[i].h; ++y)
            for (int x = 0; x < g[i].w; ++x) {
                const int px = g[i].x + x, py = g[i].y + y;
                if (px < 0 || py < 0 || px >= e.s.w || py >= e.s.ht) continue;
                if (px < clip[0] || py < clip[1] || px - clip[0] >= clip[2] || py - clip[1] >= clip[3]) continue;
                auto over = [](uint32_t c, float m, const Color& to) {
                    Color s = argb(c);
                    for (int k = 0; k < 3; ++k) s.c[k] *= s.c[3];
                    for (float& k : s.c) k *= m;
                    return blend(CompOp::kOver, s, to);
                };
                Color c = e.at(px, py);
                if (background) c = over(g[i].bg, 1, c);
                e.draw(px, py, over(g[i].fg, atlas.get(g[i].ax + x, g[i].ay + y).c[3], c), e.tolerance(CompOp::kOver, false));
            }
}

void text(usr::Drm2d& d) {
    group("batched text");
    const int all[4] = {0, 0, 1 << 20, 1 << 20}, part[4] = {9, 3, 37, 19};
    const Glyph g[] = {{2, 1, 0, 0, 8, 16, 0xffffffffu, 0xff000000u},    {10, 1, 8, 0, 8, 16, 0xffffffffu, 0xff000000u},
                       {18, 1, 24, 16, 8, 16, 0xffffffffu, 0xff000000u}, {26, 3, 3, 5, 7, 11, 0x80ff8000u, 0x4000ff00u},
                       {30, 6, 17, 2, 13, 9, 0x80ff8000u, 0x4000ff00u},  {-3, 14, 16, 16, 8, 16, 0xff2060c0u, 0x00000000u},
                       {50, 20, 0, 16, 16, 16, 0xffc06020u, 0xff101010u}};
    const int n = static_cast<int>(sizeof(g) / sizeof(g[0]));
    for (Fmt2d af : kAtlasFormats) {
        Surf atlas(d, af, 32, 32);
        auto draw = [&](Surf& dst, const char* to) {
            if (!dst.ok() || !atlas.ok()) return void(result(false));
            const int* const clips[] = {all, part};
            for (const int* clip : clips)
                for (uint32_t bg : kBackgrounds) {
                    Expect e(dst);
                    expect_text(e, atlas, g, n, bg, clip);
                    compare(dst, e, draw_text(dst, atlas, g, n, bg, clip), label("glyphs", name(af), bg ? "opaque to" : "to", to));
                }
            // cell numbers, the last one past the atlas
            const int cells = 5, number[cells] = {3, 0, 7, 5, 9};
            Glyph c[cells];
            for (int k = 0; k < cells; ++k) c[k] = {1 + k * 8, 4, number[k] % 4 * 8, number[k] / 4 * 16, 8, 16, 0xff20ff80u, 0xff402010u};
            Expect e(dst);
            expect_text(e, atlas, c, cells - 1, true, all);
            for (int y = 4; y < 20; ++y)
                for (int x = 33; x < 41; ++x) e.draw(x, y, argb(0xff402010u), 1);
            d.begin(GpuCmdOp::kText);
            d.put(dst.h, atlas.h, abi::kTextBackground | abi::kTextCells, 0u, 0u, 0u, 4096u, 4096u, 8u | 16u << 16);
            d.put(static_cast<uint32_t>(dst.ox + 1) | static_cast<uint32_t>(dst.oy + 4) << 16, cells, c[0].fg, c[0].bg, 3u | 0u << 16, 7u | 5u << 16, 9u), d.end();
            compare(dst, e, d.submit(), label("cells", name(af), "to", to));
        };
        for (int i = 0; i < kColorFormats; ++i) {
            Surf dst(d, kFormats[i], 56, 27);
            draw(dst, name(dst.f));
        }
        Surf screen(d, Screen{}, 56, 27);
        draw(screen, "screen");
    }

    group("kBlitMono1bpp");
    auto mono = [&](Surf& dst, const char* to) {
        if (!dst.ok()) return void(result(false));
        uint8_t bits[48];
        for (uint8_t& b : bits) b = static_cast<uint8_t>(rnd() >> 7);
        const uint32_t fg = 0x00e0a060u, bg = 0x00102030u;
        Expect e(dst);
        Color cf = argb(fg), cb = argb(bg);
        if (dst.f == Fmt2d::kA8) cf.c[3] = 0x60 / 255.0f, cb.c[3] = 0x30 / 255.0f;
        for (int y = 0; y < 16; ++y)
            for (int x = 0; x < 24; ++x) e.draw(5 + x, 6 + y, bits[y * 3 + x / 8] >> (7 - x % 8) & 1 ? cf : cb, 0);
        d.begin(GpuCmdOp::kBlitMono1bpp);
        d.put(dst.h, dst.ox + 5, dst.oy + 6, 24u, 16u, fg, bg);
        for (int k = 0; k < 48; k += 4) d.put(abi::rd_le32(bits + k));
        d.end();
        compare(dst, e, d.submit(), label("mono", to));
    };
    for (int i = 0; i < kColorFormats; ++i) {
        Surf dst(d, kFormats[i], 56, 27);
        mono(dst, name(dst.f));
    }
    Surf screen(d, Screen{}, 56, 27);
    mono(screen, "screen");
}

// Fill, copy, composition, text and a scroll of the visible framebuffer in one submission.
void scanout(usr::Drm2d& d) {
    group("mixed commands on the screen");
    constexpr uint32_t kX = 40, kY = 40, kSw = 96, kSh = 48;
    if (d.width < kX + kSw || d.height < kY + kSh) return;
    const Fmt2d f = Fmt2d::kXrgb8888;
    auto* save = static_cast<uint8_t*>(malloc(kSw * kSh * 4)), *got = static_cast<uint8_t*>(malloc(kSw * kSh * 4));
    Surf src(d, Fmt2d::kArgb8888, 32, 16), atlas(d, Fmt2d::kA1, 32, 32);
    if (!save || !got || !src.ok() || !atlas.ok() || !d.read(0, f, kX, kY, kSw, kSh, save, kSw * 4)) {
        result(false), printf("  FAIL scanout setup\n");
    } else {
        d.begin(GpuCmdOp::kFillRect), d.put(0u, kX, kY, kSw, kSh, 0x00204060u), d.end();
        d.begin(GpuCmdOp::kComposite);
        d.put(0u, src.h, abi::kPipeNone, static_cast<uint32_t>(CompOp::kSrc), 0u, 0u, 0xffffffffu, 0u, 0u, d.width, d.height);
        d.put(kX, kY, 32u, 16u, 0u, 0u, 32u, 16u), d.end();
        d.begin(GpuCmdOp::kText);
        d.put(0u, atlas.h, abi::kTextBackground | abi::kTextCells, 0u, 0u, 0u, d.width, d.height, 8u | 16u << 16);
        d.put((kX + 40) | (kY + 8) << 16, 4u, 0xffffff00u, 0xff0000ffu, 0u | 1u << 16, 2u | 3u << 16), d.end();
        d.begin(GpuCmdOp::kBlit2d), d.put(0u, 0u, kX, kY + 24, kX, kY, kSw, 24u), d.end();
        const int32_t rc = d.submit();
        bool ok = rc == 0 && d.read(0, f, kX, kY, kSw, kSh, got, kSw * 4);
        if (!ok) printf("  FAIL scanout commands, status %d\n", rc);
        for (uint32_t y = 0; ok && y < kSh; ++y)
            for (uint32_t x = 0; ok && x < kSw; ++x) {
                const uint32_t v = y % 24;
                uint32_t want = 0x204060u;
                if (x < 32 && v < 16) want = src.raw(src.px, static_cast<int>(x), static_cast<int>(v)) & 0xffffffu;
                if (x >= 40 && x < 72 && v >= 8) want = atlas.raw(atlas.px, static_cast<int>(x - 40), static_cast<int>(v - 8)) ? 0xffff00u : 0x0000ffu;
                const uint32_t g = abi::rd_le32(got + (y * kSw + x) * 4) & 0xffffffu;
                ok = g == want;
                if (!ok) printf("  FAIL scanout pixel %u,%u is %06x, expected %06x\n", x, y, g, want);
            }
        result(ok);
        (void)d.write(0, f, kX, kY, kSw, kSh, save, kSw * 4);
        d.begin(GpuCmdOp::kPresent), d.put(0u, kX, kY, kSw, kSh), d.end();
        (void)d.submit();
    }
    free(save), free(got);
}

// Waits up to 3 s until two reads of the shown buffer 100 ms apart agree, the last one in ref: another client, as
// term redrawing after gpu-srv started, may still be drawing
bool settle(fbshown::Shown& sh, fbshown::Frame& ref, fbshown::Frame& tmp) {
    if (!sh.capture(ref)) return false;
    for (int i = 0; i < 30; ++i) {
        usleep(100000);
        if (!sh.capture(tmp)) return false;
        if (!fbshown::compare(tmp, ref, 0).count) return true;
        for (uint32_t y = 0; y < ref.h; ++y)
            for (uint32_t x = 0; x < ref.w; ++x) ref.at(x, y) = tmp.at(x, y);
    }
    return false;
}

// Drawing on the screen as the display shows it: every step presented, the whole shown buffer read back through
// /dev/fb0/data and compared with a CPU model, so pixels outside the drawn rectangles must stay as they were
void shown(usr::Drm2d& d) {
    group("shown buffer after present");
    fbshown::Shown sh;
    fbshown::Frame want, got;
    const Fmt2d f = Fmt2d::kXrgb8888;
    if (!sh.open_fb(g_fault) || sh.w != d.width || sh.h != d.height || !want.alloc(sh.w, sh.h) || !got.alloc(sh.w, sh.h)) {
        printf("  SKIP no 32-bit /dev/fb0/data matching the screen\n");
        return;
    }
    // odd region inside the screen, at the 48,48 origin of the other screen tests
    const uint32_t rx = 48, ry = 48, rw = (sh.w - 96 < 501 ? sh.w - 96 : 501) | 1, rh = (sh.h - 96 < 299 ? sh.h - 96 : 299) | 1;
    auto* save = static_cast<uint8_t*>(malloc(size_t{rw} * rh * 4));
    Surf src(d, Fmt2d::kArgb8888, 37, 23), small(d, Fmt2d::kXrgb8888, 20, 16), atlas(d, Fmt2d::kA1, 32, 32);
    if (sh.w < 160 || sh.h < 160 || !save || !src.ok() || !small.ok() || !atlas.ok() || !d.read(0, f, rx, ry, rw, rh, save, rw * 4) ||
        !settle(sh, want, got)) {
        printf("  FAIL shown setup%s\n", save && src.ok() ? ": the screen does not settle" : ""), free(save);
        return void(result(false));
    }
    auto fill = [&](uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t c) {
        d.begin(GpuCmdOp::kFillRect), d.put(0u, rx + x, ry + y, w, h, c), d.end();
        for (uint32_t j = 0; j < h; ++j)
            for (uint32_t i = 0; i < w; ++i) want.at(rx + x + i, ry + y + j) = c & 0xffffffu;
    };
    auto copy = [&](uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
        d.begin(GpuCmdOp::kBlit2d), d.put(0u, 0u, rx + dx, ry + dy, rx + sx, ry + sy, w, h), d.end();
        fbshown::Frame tmp;
        if (!tmp.alloc(w, h)) return;
        for (uint32_t j = 0; j < h; ++j)
            for (uint32_t i = 0; i < w; ++i) tmp.at(i, j) = want.at(rx + sx + i, ry + sy + j);
        for (uint32_t j = 0; j < h; ++j)
            for (uint32_t i = 0; i < w; ++i) want.at(rx + dx + i, ry + dy + j) = tmp.at(i, j);
    };
    // nearest composite with an integer scale: destination pixel x shows source pixel x / scale
    auto comp = [&](Surf& s, uint32_t dx, uint32_t dy, uint32_t scale) {
        d.begin(GpuCmdOp::kComposite);
        d.put(0u, s.h, abi::kPipeNone, static_cast<uint32_t>(CompOp::kSrc), 0u, 0u, 0xffffffffu, 0u, 0u, d.width, d.height);
        d.put(rx + dx, ry + dy, s.w * static_cast<int>(scale), s.ht * static_cast<int>(scale), 0, 0, s.w, s.ht), d.end();
        for (uint32_t j = 0; j < uint32_t(s.ht) * scale; ++j)
            for (uint32_t i = 0; i < uint32_t(s.w) * scale; ++i)
                want.at(rx + dx + i, ry + dy + j) = s.raw(s.px, static_cast<int>(i / scale), static_cast<int>(j / scale)) & 0xffffffu;
    };
    // Pixels outside the region change only by another client, or by a present that writes too much. The first
    // time it happens the run starts over on a settled screen; the checks reported already only rebuild their state.
    uint32_t step = 0, reported = 0;
    bool disturbed = false, retried = false;
    auto outside = [&] {
        for (uint32_t y = 0; y < sh.h; ++y)
            for (uint32_t x = 0; x < sh.w; ++x)
                if ((x < rx || x >= rx + rw || y < ry || y >= ry + rh) && got.at(x, y) != want.at(x, y)) return true;
        return false;
    };
    auto check = [&](const char* what) {
        if (disturbed) return;
        d.begin(GpuCmdOp::kPresent), d.put(0u, rx, ry, rw, rh), d.end();
        const int32_t rc = d.submit();
        const char* why = nullptr;
        bool ok = rc == 0 && sh.capture(got) && sh.same_scanout(&why);
        if (ok && !retried && outside()) return void(disturbed = true);
        if (step++ < reported) return;
        ++reported;
        if (!ok) printf("  FAIL shown %s: status %d%s%s\n", what, rc, why ? ", " : "", why ? why : "");
        const fbshown::Diff df = ok ? fbshown::compare(got, want, 0) : fbshown::Diff{};
        if (df.count) {
            ok = false;
            printf("  FAIL shown %s: %u pixels differ, first at %u,%u is %06x, expected %06x\n", what, df.count, df.x, df.y, df.got, df.want);
        } else if (ok && g_verbose) {
            printf("  ok shown %s\n", what);
        }
        result(ok);
    };
    auto run = [&] {
        fill(0, 0, rw, rh, 0x203040u);
        fill(1, 1, 1, 1, 0xff0000u), fill(rw - 2, 0, 2, 1, 0x00ff00u), fill(0, rh - 1, 3, 1, 0x0000ffu), fill(rw - 1, rh - 1, 1, 1, 0xffff00u);
        fill(13, 7, 101, 53, 0xc08040u), fill(127, 3, 1, 97, 0x40c080u), fill(5, 77, 211, 1, 0x8040c0u);
        check("fills");
        // copies overlapping downwards and to the right, then upwards and to the left
        copy(20, 15, 13, 7, 101, 53);
        copy(3, 1, 20, 15, 90, 40);
        copy(130, 3, 127, 3, 1, 97);
        check("overlapping copies");
        comp(src, 241, 9, 1);
        comp(small, 160, 110, 3);
        check("composite and scaled composite");
        d.begin(GpuCmdOp::kText);
        d.put(0u, atlas.h, abi::kTextBackground | abi::kTextCells, 0u, 0u, 0u, d.width, d.height, 8u | 16u << 16);
        d.put((rx + 300) | (ry + 120) << 16, 4u, 0xffffff00u, 0xff0000ffu, 0u | 1u << 16, 2u | 3u << 16), d.end();
        for (uint32_t j = 0; j < 16; ++j)
            for (uint32_t i = 0; i < 32; ++i)
                want.at(rx + 300 + i, ry + 120 + j) = atlas.raw(atlas.px, static_cast<int>(i), static_cast<int>(j)) ? 0xffff00u : 0x0000ffu;
        check("text");
        // frames that move: a stale or half presented frame differs
        for (uint32_t k = 0; k < 4; ++k) {
            // unequal channels, so that swapped colour bytes show too
            fill(0, 0, rw, rh, 0x102040u + 0x201008u * k);
            fill(10 + k * 37, 20 + k * 11, 60, 30, 0xffc080u), fill(rw - 80 - k * 23, rh - 40 - k * 13, 50, 25, 0x2080c0u);
            char what[32];
            snprintf(what, sizeof(what), "moving frame %u", k);
            check(what);
        }
    };
    run();
    if (disturbed) {
        printf("  note: the screen changed outside the test region, run again on a settled screen\n");
        disturbed = false, retried = true, step = 0;
        if (!settle(sh, want, got)) printf("  FAIL shown: the screen does not settle\n"), result(false);
        else run();
    }
    (void)d.write(0, f, rx, ry, rw, rh, save, rw * 4);
    d.begin(GpuCmdOp::kPresent), d.put(0u, rx, ry, rw, rh), d.end();
    (void)d.submit();
    free(save);
}

// The SDL renderer of libSDL on the same commands; the screen is kept in a surface and restored.
void sdl(usr::Drm2d& d) {
    group("SDL renderer");
    const uint32_t keep = d.create(Fmt2d::kXrgb8888, d.width, d.height);
    SDL_Renderer* r = SDL_CreateRenderer(nullptr, -1, 0);
    if (!keep || !r) {
        printf("  FAIL renderer setup\n"), d.destroy(keep), SDL_DestroyRenderer(r);
        return void(result(false));
    }
    auto pixel = [&](const char* what, int x, int y, uint32_t want, int tol) {
        uint32_t got = 0;
        const SDL_Rect at{x, y, 1, 1};
        bool ok = SDL_RenderReadPixels(r, &at, SDL_PIXELFORMAT_ARGB8888, &got, 4) == 0;
        for (int k = 0; k < 24; k += 8) {
            const int diff = static_cast<int>(got >> k & 0xff) - static_cast<int>(want >> k & 0xff);
            ok &= diff <= tol && -diff <= tol;
        }
        if (!ok) printf("  FAIL SDL %s: pixel %d,%d is %06x, expected %06x\n", what, x, y, got & 0xffffffu, want);
        result(ok);
    };
    SDL_SetRenderDrawColor(r, 0x10, 0x20, 0x30, 0xff), SDL_RenderClear(r);
    pixel("clear", 5, 5, 0x102030, 0);
    const uint8_t rgb[2][6] = {{255, 0, 0, 0, 255, 0}, {0, 0, 255, 255, 255, 255}}; // red, green / blue, white
    SDL_Texture* t24 = SDL_CreateTexture(r, SDL_PIXELFORMAT_RGB24, SDL_TEXTUREACCESS_STATIC, 2, 2);
    result(t24 && SDL_UpdateTexture(t24, nullptr, rgb, 6) == 0);
    const SDL_Rect big{10, 10, 8, 8}, right{1, 0, 1, 2}, wide{30, 10, 8, 8}, off{-4, -4, 8, 8};
    result(SDL_RenderCopy(r, t24, nullptr, &big) == 0 && SDL_RenderCopy(r, t24, &right, &wide) == 0 && SDL_RenderCopy(r, t24, nullptr, &off) == 0);
    pixel("scaled copy", 10, 10, 0xff0000, 0), pixel("scaled copy", 17, 13, 0x00ff00, 0);
    pixel("scaled copy", 13, 14, 0x0000ff, 0), pixel("scaled copy", 14, 17, 0xffffff, 0), pixel("scaled copy", 18, 10, 0x102030, 0);
    pixel("source rectangle", 30, 10, 0x00ff00, 0), pixel("source rectangle", 37, 17, 0xffffff, 0);
    pixel("copy over the corner", 0, 0, 0xffffff, 0), pixel("copy over the corner", 4, 0, 0x102030, 0);
    SDL_Texture* t = SDL_CreateTexture(r, SDL_PIXELFORMAT_ARGB8888, SDL_TEXTUREACCESS_STREAMING, 4, 4);
    void* px = nullptr;
    int pitch = 0;
    const SDL_Rect part{1, 2, 2, 1}, at{50, 10, 4, 4};
    if (result(t && SDL_LockTexture(t, nullptr, &px, &pitch) == 0 && pitch >= 16)) {
        for (int y = 0; y < 4; ++y)
            for (int x = 0; x < 4; ++x) static_cast<uint32_t*>(px)[y * pitch / 4 + x] = 0x80ff8040u;
        SDL_UnlockTexture(t);
    }
    if (result(t && SDL_LockTexture(t, &part, &px, &pitch) == 0)) {
        static_cast<uint32_t*>(px)[0] = 0xff112233u, static_cast<uint32_t*>(px)[1] = 0xff445566u;
        SDL_UnlockTexture(t);
    }
    SDL_RenderCopy(r, t, nullptr, &at);
    pixel("copy without blending", 50, 10, 0xff8040, 0);
    pixel("locked part", 51, 12, 0x112233, 0), pixel("locked part", 52, 12, 0x445566, 0), pixel("locked part", 53, 12, 0xff8040, 0);
    const SDL_Rect at2{60, 10, 4, 4}, at3{70, 10, 4, 4}, at4{80, 10, 4, 4};
    result(SDL_SetTextureBlendMode(t, SDL_BLENDMODE_BLEND) == 0), SDL_RenderCopy(r, t, nullptr, &at2);
    pixel("blend", 60, 10, 0x885038, 2);
    result(SDL_SetTextureAlphaMod(t, 128) == 0 && SDL_SetTextureColorMod(t, 255, 0, 255) == 0), SDL_RenderCopy(r, t, nullptr, &at3);
    pixel("alpha and colour modulation", 70, 10, 0x4c1834, 2);
    SDL_SetTextureAlphaMod(t, 255), SDL_SetTextureColorMod(t, 255, 255, 255);
    result(SDL_SetTextureBlendMode(t, SDL_BLENDMODE_ADD) == 0), SDL_RenderCopy(r, t, nullptr, &at4);
    pixel("add", 80, 10, 0x906050, 2);
    const SDL_Rect box{90, 10, 6, 6}, box2{100, 10, 6, 6};
    SDL_SetRenderDrawColor(r, 0xff, 0x80, 0x40, 0x80), SDL_RenderFillRect(r, &box);
    SDL_SetRenderDrawBlendMode(r, SDL_BLENDMODE_BLEND), SDL_RenderFillRect(r, &box2);
    pixel("fill", 95, 15, 0xff8040, 0), pixel("fill outside", 96, 15, 0x102030, 0), pixel("blended fill", 100, 10, 0x885038, 2);
    result(SDL_SetTextureBlendMode(t, static_cast<SDL_BlendMode>(4)) != 0); // unsupported modes are refused
    result(!SDL_CreateTexture(r, 0x12345678u, SDL_TEXTUREACCESS_STATIC, 4, 4));
    // present replaces the whole screen
    d.begin(GpuCmdOp::kBlit2d), d.put(keep, 0u, 0u, 0u, 0u, 0u, d.width, d.height), d.end();
    const bool kept = d.submit() == 0;
    SDL_RenderPresent(r);
    uint8_t shown[2][4];
    result(kept && d.read(0, Fmt2d::kXrgb8888, 5, 5, 1, 1, shown[0], 4) && d.read(0, Fmt2d::kXrgb8888, 10, 10, 1, 1, shown[1], 4) &&
           (abi::rd_le32(shown[0]) & 0xffffffu) == 0x102030u && (abi::rd_le32(shown[1]) & 0xffffffu) == 0xff0000u);
    d.begin(GpuCmdOp::kBlit2d), d.put(0u, keep, 0u, 0u, 0u, 0u, d.width, d.height), d.end();
    d.begin(GpuCmdOp::kPresent), d.put(0u, 0u, 0u, d.width, d.height), d.end();
    (void)d.submit();
    SDL_DestroyTexture(t24);
    SDL_DestroyRenderer(r); // with the remaining texture
    d.destroy(keep);
}

// Commands that must fail without drawing anything.
void invalid(usr::Drm2d& d) {
    group("invalid commands");
    Surf dst(d, Fmt2d::kArgb8888, kW, kH), src(d, Fmt2d::kRgb565, 16, 16), bits(d, Fmt2d::kA1, 16, 16);
    if (!dst.ok() || !src.ok() || !bits.ok()) return void(result(false));
    const uint32_t none = abi::kPipeNone;
    struct {
        const char* what;
        uint32_t w[7]; // dst, src, mask, op, flags, formats, rectangle words
    } const bad[] = {
        {"unknown operator", {dst.h, src.h, none, 99, 0, 0, 8}},
        {"unknown flag", {dst.h, src.h, none, 3, 0x100, 0, 8}},
        {"unknown source handle", {dst.h, 0x7ffffff0u, none, 3, 0, 0, 8}},
        {"unknown destination handle", {0x7ffffff0u, src.h, none, 3, 0, 0, 8}},
        {"format of another pixel size", {dst.h, src.h, none, 3, 0, abi::fmts_2d(Fmt2d::kRgb565), 8}},
        {"a1 destination", {bits.h, src.h, none, 3, 0, 0, 8}},
        {"half a rectangle", {dst.h, src.h, none, 3, 0, 0, 5}},
    };
    for (const auto& b : bad) {
        d.begin(GpuCmdOp::kComposite);
        for (int i = 0; i < 6; ++i) d.put(b.w[i]);
        d.put(0xffffffffu, 0u, 0u, 4096u, 4096u);
        const uint32_t r[8] = {0, 0, 16, 13, 0, 0, 16, 13};
        for (uint32_t i = 0; i < b.w[6]; ++i) d.put(r[i]);
        d.end();
        const int32_t rc = d.submit();
        Expect e(dst);
        if (rc == 0) printf("  FAIL %s was accepted\n", b.what);
        compare(dst, e, rc == 0 ? 1 : 0, b.what);
    }
    const int all[4] = {0, 0, 4096, 4096};
    const Glyph outside = {0, 0, 12, 0, 8, 8, 0xffffffffu, 0};
    const int32_t rc = draw_text(dst, bits, &outside, 1, 0, all);
    Expect e(dst);
    if (rc == 0) printf("  FAIL glyph outside the atlas was accepted\n");
    compare(dst, e, rc == 0 ? 1 : 0, "glyph outside the atlas");
}

uint32_t now_us() {
    struct timeval t{};
    gettimeofday(&t, nullptr);
    return static_cast<uint32_t>(t.tv_sec) * 1000000u + static_cast<uint32_t>(t.tv_usec);
}

// Average time of n calls including the completion of the last one.
template <class F> void time_it(usr::Drm2d& d, uint32_t target, const char* what, int n, F&& f) {
    uint32_t px;
    (void)d.read(target, Fmt2d::kXrgb8888, 0, 0, 1, 1, &px, 4);
    const uint32_t t = now_us();
    for (int i = 0; i < n; ++i) f(i);
    (void)d.read(target, Fmt2d::kXrgb8888, 0, 0, 1, 1, &px, 4);
    printf("[2dsuite] %s: %u us\n", what, (now_us() - t) / static_cast<uint32_t>(n));
}

void bench(usr::Drm2d& d) {
    const uint32_t w = d.width, h = d.height, cols = w / 8, rows = h / 16;
    Surf src(d, Fmt2d::kArgb8888, 512, 512), atlas(d, Fmt2d::kA1, 128, 128);
    const uint32_t dst = d.create(Fmt2d::kXrgb8888, w, h);
    if (!src.ok() || !atlas.ok() || !dst) return void(printf("[2dsuite] bench: no memory\n"));
    printf("[2dsuite] %ux%u offscreen, average per operation\n", w, h);
    time_it(d, dst, "fill", 100, [&](int i) { d.begin(GpuCmdOp::kFillRect), d.put(dst, 0u, 0u, w, h, i * 0x010203), d.end(), (void)d.submit(); });
    time_it(d, dst, "scroll by 16 rows", 100, [&](int) { d.begin(GpuCmdOp::kBlit2d), d.put(dst, dst, 0u, 0u, 0u, 16u, w, h - 16), d.end(), (void)d.submit(); });
    for (uint32_t lin : kFilters)
        time_it(d, dst, lin ? "over, 512x512 source scaled, linear" : "over, 512x512 source scaled, nearest", 50, [&](int) {
            d.begin(GpuCmdOp::kComposite);
            d.put(dst, src.h, abi::kPipeNone, static_cast<uint32_t>(CompOp::kOver), lin, 0u, 0xffffffffu, 0u, 0u, w, h);
            d.put(0u, 0u, w, h, 0u, 0u, 512u, 512u), d.end(), (void)d.submit();
        });
    time_it(d, dst, "text, all character cells", 50, [&](int n) {
        for (uint32_t y = 0; y < rows;) {
            d.begin(GpuCmdOp::kText);
            d.put(dst, atlas.h, abi::kTextBackground | abi::kTextCells, 0u, 0u, 0u, w, h, 8u | 16u << 16);
            for (uint32_t words = abi::kTextRunWords + (cols + 1) / 2; y < rows && d.room() >= words; ++y) {
                d.put(y * 16 << 16, cols, 0xffffffffu, 0xff000040u);
                for (uint32_t x = 0; x < cols; x += 2) d.put(((x + y + static_cast<uint32_t>(n)) & 127u) * 0x10001u);
            }
            d.end();
            if (d.submit() != 0) return;
        }
    });
    d.destroy(dst);
}

void counters(const char* when) {
    char b[1024];
    const int fd = open("/dev/fb0/ctl", O_RDONLY);
    const ssize_t n = fd >= 0 ? read(fd, b, sizeof(b) - 1) : 0;
    if (fd >= 0) close(fd);
    b[n > 0 ? n : 0] = '\0';
    const char *hw = strstr(b, "draw_hw="), *sw = strstr(b, "draw_sw=");
    if (hw && sw) printf("[2dsuite] %s: commands on the GPU %d, on the CPU %d\n", when, atoi(hw + 8), atoi(sw + 8));
}

} // namespace

extern "C" int main(int argc, char** argv) {
    bool timing = false, shown_only = false;
    for (int i = 1; i < argc; ++i) {
        timing |= !strcmp(argv[i], "--bench");
        g_verbose |= !strcmp(argv[i], "-v");
        shown_only |= !strcmp(argv[i], "--shown");
        if (!strncmp(argv[i], "--inject=", 9)) g_fault = fbshown::parse_fault(argv[i] + 9), shown_only = true;
    }
    usr::ring_init(g_ring);
    usr::Drm2d d(g_ring);
    if (!d.open()) {
        printf("[2dsuite] cannot open /dev/dri/card0\n");
        return 1;
    }
    printf("[2dsuite] driver %s %ux%u, composition %s\n", d.driver, d.width, d.height,
           d.caps & abi::kDrmCapCompositeHw ? "on the GPU" : d.caps & abi::kDrmCapComposite ? "on the CPU" : "missing");
    if (!(d.caps & abi::kDrmCapComposite)) return 1;
    if (timing) {
        bench(d);
        return 0;
    }
    // Tests draw into the screen at handle 0, which another program may have replaced by its own surface.
    d.begin(GpuCmdOp::kPresent), d.put(0u, 0, 0, d.width, d.height), d.end();
    if (d.submit() != 0) return printf("[2dsuite] cannot show the screen\n"), 1;
    if (shown_only) {
        shown(d);
        group(nullptr);
        printf("[2dsuite] SUMMARY: %d passed, %d failed\n", g_pass, g_fail);
        return g_fail == 0 ? 0 : 1;
    }
    counters("before");
    fills_and_copies(d);
    operators(d);
    scaling(d);
    text(d);
    scanout(d);
    shown(d);
    sdl(d);
    invalid(d);
    group(nullptr);
    counters("after");
    printf("[2dsuite] pixels more than 1 step from the exact result: %u\n", g_wide);
    printf("[2dsuite] SUMMARY: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
