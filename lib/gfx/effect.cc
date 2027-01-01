// Effects and graphs of them in memory
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "pixel_numbers.h"

#include <algorithm>
#include <cstring>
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
    if (picture.pitch < static_cast<size_t>(picture.w) * pixel_bytes(picture.format)) return false;
    const bool bytes = picture.format == Format::Rgba8;
    const size_t count = static_cast<size_t>(picture.w) * static_cast<size_t>(picture.h) * 4u, row = static_cast<size_t>(picture.w) * 4u;
    // Which step needs a result last; results[0] is the source
    std::vector<size_t> last(n + 1, 0);
    for (size_t i = n; i-- > 0;)
        for (int k = 0; k < effects[i].inputs(); ++k) {
            const int at = effects[i].input(k, i);
            if (at == Effect::kBefore) return false;
            size_t& l = last[static_cast<size_t>(at + 1)];
            if (i + 1 == n || last[i + 1] != 0) l = std::max(l, i);
        }
    std::vector<std::vector<float>> results(n + 1), spare;
    size_t left = max_bytes / (count * sizeof(float)); // pictures
    const auto make = [&](std::vector<float>& v) {
        if (!spare.empty()) v = std::move(spare.back()), spare.pop_back();
        else if (left == 0) return false;
        else --left;
        v.resize(count);
        return true;
    };
    const auto view = [&](std::vector<float>& v) { return Surface::memory(v.data(), picture.w, picture.h, Format::RgbaF); };
    if (!make(results[0])) return false;
    for (int y = 0; y < picture.h; ++y) {
        const uint8_t* from = static_cast<const uint8_t*>(picture.pixels) + static_cast<size_t>(y) * picture.pitch;
        float* to = results[0].data() + static_cast<size_t>(y) * row;
        if (bytes) for (size_t i = 0; i < row; ++i) to[i] = static_cast<float>(from[i]) * (1.0f / 255.0f);
        else std::memcpy(to, from, row * sizeof(float));
    }
    for (size_t i = 0; i < n; ++i) {
        if (i + 1 < n && last[i + 1] == 0) continue; // nobody needs it
        const Effect& e = effects[i];
        const size_t a = e.inputs() > 0 ? static_cast<size_t>(e.input(0, i) + 1) : 0, b = e.inputs() > 1 ? static_cast<size_t>(e.input(1, i) + 1) : 0;
        std::vector<float>& out = results[i + 1];
        const bool call = e.kind == Effect::Kind::Caller;
        const bool over = !call && e.inputs() > 0 && last[a] == i && (e.inputs() < 2 || a != b); // nobody needs the input after this
        if (!over && !make(out)) return false;
        const Surface to = over ? view(results[a]) : view(out);
        const Surface in = e.inputs() > 0 ? view(results[a]) : to, in2 = e.inputs() > 1 ? view(results[b]) : to;
        if (call ? !steps || !steps->draw(i, in, in2, to) : !apply(e, in, in2, to)) return false;
        if (call) cut(e, to);
        if (over) out = std::move(results[a]), results[a].clear();
        for (const size_t r : {a, b})
            if (e.inputs() > (r == a ? 0 : 1) && last[r] == i && !results[r].empty()) spare.push_back(std::move(results[r])), results[r].clear();
    }
    for (int y = 0; y < picture.h; ++y) {
        uint8_t* to = static_cast<uint8_t*>(picture.pixels) + static_cast<size_t>(y) * picture.pitch;
        const float* from = results[n].data() + static_cast<size_t>(y) * row;
        if (bytes) for (size_t i = 0; i < row; ++i) to[i] = static_cast<uint8_t>(std::clamp(from[i], 0.0f, 1.0f) * 255.0f + 0.5f);
        else std::memcpy(to, from, row * sizeof(float));
    }
    return true;
}

} // namespace gfx
