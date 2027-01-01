// Effects and graphs of them in memory
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "pixel_numbers.h"

#include <algorithm>
#include <cstring>
#include <memory>
#include <vector>

namespace gfx {

namespace {

float* line(const Surface& s, int y) { return reinterpret_cast<float*>(static_cast<uint8_t*>(s.pixels) + static_cast<size_t>(y) * s.pitch); }

bool fits(const Surface& s, const Surface& as) {
    return s.pixels && s.format == Format::RgbaF && s.w == as.w && s.h == as.h && s.pitch % sizeof(float) == 0 &&
           s.pitch >= static_cast<size_t>(s.w) * pixel_bytes(s.format);
}

void copy(const Surface& from, const Surface& to) {
    if (from.pixels == to.pixels) return;
    for (int y = 0; y < to.h; ++y) std::memcpy(line(to, y), line(from, y), static_cast<size_t>(to.w) * 4u * sizeof(float));
}

void move(const Surface& from, const Surface& to, const Offset& o) {
    const int64_t x0 = std::clamp<int64_t>(o.dx, 0, to.w), x1 = std::clamp<int64_t>(int64_t{to.w} + o.dx, x0, to.w);
    const size_t n = static_cast<size_t>(to.w) * 4u;
    const auto one = [&](int y) {
        float* d = line(to, y);
        const int64_t sy = int64_t{y} - o.dy;
        if (sy < 0 || sy >= to.h || x0 >= x1) {
            std::fill(d, d + n, 0.0f);
            return;
        }
        std::memmove(d + x0 * 4, line(from, static_cast<int>(sy)) + (x0 - o.dx) * 4, static_cast<size_t>(x1 - x0) * 4u * sizeof(float));
        std::fill(d, d + x0 * 4, 0.0f);
        std::fill(d + x1 * 4, d + n, 0.0f);
    };
    // In place no row is read after it was written
    if (o.dy > 0) for (int y = to.h; y-- > 0;) one(y);
    else for (int y = 0; y < to.h; ++y) one(y);
}

void cut(const Effect& e, const Surface& out) {
    if (!e.cut) return;
    const int x0 = std::clamp(e.keep.x0, 0, out.w), x1 = std::clamp(e.keep.x1, x0, out.w);
    for (int y = 0; y < out.h; ++y) {
        float* p = line(out, y);
        const bool inside = y >= e.keep.y0 && y < e.keep.y1;
        std::fill(p, p + (inside ? x0 : out.w) * 4, 0.0f);
        if (inside) std::fill(p + x1 * 4, p + out.w * 4, 0.0f);
    }
}

} // namespace

void Composite::factors(float f[6]) const {
    constexpr float kFor[7][4] = {{1, 0, 1, -1}, {0, 1, 0, 0}, {1, -1, 0, 0}, {0, 1, 1, -1}, {1, -1, 1, -1}, {1, 0, 1, 0}, {0, 0, 0, 0}};
    std::copy(kFor[static_cast<size_t>(op)], kFor[static_cast<size_t>(op)] + 4, f);
    f[4] = f[5] = 0.0f;
    if (op == Op::Arithmetic) f[4] = k[0], f[0] = k[1], f[2] = k[2], f[5] = k[3];
}

bool apply(const Effect& e, const Surface& in, const Surface& in2, const Surface& out) {
    if (out.w <= 0 || out.h <= 0 || !fits(out, out) || (e.inputs() > 0 && !fits(in, out)) || (e.inputs() > 1 && !fits(in2, out))) return false;
    switch (e.kind) {
    case Effect::Kind::Caller: return false;
    case Effect::Kind::Blur:
        copy(in, out);
        if (!blur(out, e.blur)) return false;
        break;
    case Effect::Kind::Matrix:
        copy(in, out);
        if (!apply(out, e.matrix)) return false;
        break;
    case Effect::Kind::Offset: move(in, out, e.offset); break;
    case Effect::Kind::Flood:
        for (int y = 0; y < out.h; ++y) {
            float* p = line(out, y);
            for (int x = 0; x < out.w; ++x, p += 4) std::copy(e.flood.c, e.flood.c + 4, p);
        }
        break;
    case Effect::Kind::Composite:
        for (int y = 0; y < out.h; ++y) pixel::composite(line(out, y), line(in, y), line(in2, y), out.w, numbers_of(e.composite));
        break;
    case Effect::Kind::Blend:
        for (int y = 0; y < out.h; ++y) blend(line(out, y), line(in, y), line(in2, y), out.w, e.blend);
        break;
    case Effect::Kind::Transfer:
        for (int y = 0; y < out.h; ++y) pixel::transfer(line(out, y), line(in, y), out.w, numbers_of(e.transfer));
        break;
    case Effect::Kind::Space:
        for (int y = 0; y < out.h; ++y)
            if (e.space == Space::Linear) pixel::to_linear(line(out, y), line(in, y), out.w, {});
            else pixel::to_srgb(line(out, y), line(in, y), out.w, {});
        break;
    }
    cut(e, out);
    return true;
}

bool apply(const Surface& picture, const Effect* effects, size_t n, Steps* steps, size_t max_bytes) {
    if (picture.w <= 0 || picture.h <= 0 || !picture.pixels || picture.format == Format::A8 || n == 0) return false;
    if (picture.pitch < static_cast<size_t>(picture.w) * pixel_bytes(picture.format) || (picture.format == Format::RgbaF && picture.pitch % sizeof(float) != 0)) return false;
    constexpr size_t kNone = ~size_t{0};
    // Which step needs a result last; [0] is the source. Backwards, so that steps nobody needs do not count.
    std::vector<size_t> last(n + 1, kNone);
    last[n] = n;
    for (size_t i = n; i-- > 0;)
        for (int k = 0; k < effects[i].inputs(); ++k) {
            const int at = effects[i].input(k, i);
            if (at == Effect::kBefore) return false;
            size_t& l = last[static_cast<size_t>(at + 1)];
            if (last[i + 1] != kNone && l == kNone) l = i;
        }
    // Places for the results, place 0 is the one of the source
    std::vector<size_t> place(n + 1, 0), spare;
    size_t places = 1;
    for (size_t i = 0; i < n; ++i) {
        const Effect& e = effects[i];
        const int takes = e.inputs();
        if (e.kind == Effect::Kind::Caller && !steps) return false;
        if (last[i + 1] == kNone) continue;
        size_t ended[2], count = 0; // places of inputs that nobody needs after this
        for (int k = 0; k < takes; ++k) {
            const size_t at = static_cast<size_t>(e.input(k, i) + 1);
            if (last[at] == i && (k == 0 || e.input(0, i) != e.input(1, i))) ended[count++] = place[at];
        }
        const bool over = count > 0 && e.kind != Effect::Kind::Caller;
        if (i == 0 && last[0] == kNone) spare.push_back(0);
        if (over) place[i + 1] = ended[--count];
        else if (!spare.empty()) place[i + 1] = spare.back(), spare.pop_back();
        else place[i + 1] = places++;
        spare.insert(spare.end(), ended, ended + count);
    }
    const size_t row = static_cast<size_t>(picture.w) * 4u, size = row * static_cast<size_t>(picture.h);
    if (places > max_bytes / (size * sizeof(float))) return false;

    const bool bytes = picture.format == Format::Rgba8;
    std::vector<std::unique_ptr<float[]>> own(places);
    std::vector<Surface> at(places, picture);
    for (size_t i = bytes ? 0 : 1; i < places; ++i) {
        own[i].reset(new float[size]);
        at[i] = Surface::memory(own[i].get(), picture.w, picture.h, Format::RgbaF);
    }
    if (bytes) for (int y = 0; y < picture.h; ++y) {
        const uint8_t* from = static_cast<const uint8_t*>(picture.pixels) + static_cast<size_t>(y) * picture.pitch;
        float* to = line(at[0], y);
        for (size_t i = 0; i < row; ++i) to[i] = static_cast<float>(from[i]) * (1.0f / 255.0f);
    }
    for (size_t i = 0; i < n; ++i) {
        if (last[i + 1] == kNone) continue;
        const Effect& e = effects[i];
        const Surface& out = at[place[i + 1]];
        const Surface& in = e.inputs() > 0 ? at[place[static_cast<size_t>(e.input(0, i) + 1)]] : out;
        const Surface& in2 = e.inputs() > 1 ? at[place[static_cast<size_t>(e.input(1, i) + 1)]] : out;
        if (e.kind == Effect::Kind::Caller) {
            if (!steps->draw(i, in, in2, out)) return false;
            cut(e, out);
        } else if (!apply(e, in, in2, out)) {
            return false;
        }
    }
    const Surface& result = at[place[n]];
    if (!bytes) copy(result, picture);
    else for (int y = 0; y < picture.h; ++y) {
        uint8_t* to = static_cast<uint8_t*>(picture.pixels) + static_cast<size_t>(y) * picture.pitch;
        const float* from = line(result, y);
        for (size_t i = 0; i < row; ++i) to[i] = static_cast<uint8_t>(std::clamp(from[i], 0.0f, 1.0f) * 255.0f + 0.5f);
    }
    return true;
}

} // namespace gfx
