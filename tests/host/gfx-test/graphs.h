// Graphs of effects that the tests draw: those of SVG and CSS filters, and random ones
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "reference.h"

#include <string>
#include <vector>

namespace gfx_test {

struct GraphCase {
    std::string              name;
    std::vector<gfx::Effect> graph;
    int                      w = 0, h = 0, pad = 0;
    gfx::Area                area;
    bool                     spaces = false, repeats = false;
    std::vector<uint8_t>     px;   // w x h
    Plane                    want; // of `area`
};

inline gfx::Effect step(gfx::Effect e, int in, int in2 = gfx::Effect::kSource) {
    e.in = in, e.in2 = in2;
    return e;
}

inline std::vector<GraphCase> graph_cases() {
    using namespace gfx;
    using Op = Composite::Op;
    std::vector<GraphCase> all;
    const auto add = [&](std::string name, std::vector<Effect> g) {
        GraphCase c{std::move(name), std::move(g), 61, 47, 4, {}, false, false, {}, {}};
        for (const Effect& e : c.graph) {
            c.pad += std::max({e.reach_x(), e.reach_y(), e.kind == Effect::Kind::Offset ? std::max(std::abs(e.offset.dx), std::abs(e.offset.dy)) : 0});
            c.spaces = c.spaces || e.kind == Effect::Kind::Space;
            c.repeats = c.repeats || e.repeats();
        }
        c.pad = std::min(c.pad, 200);
        const int k = static_cast<int>(all.size());
        c.area = k % 3 == 0 ? Area{0, 0, c.w, c.h} : k % 3 == 1 ? Area{-4, -4, c.w + 4, c.h + 4} : Area{13, 9, 40, 31};
        c.px = test_picture(c.w, c.h, 4, static_cast<uint32_t>(3 + k));
        c.want = reference_graph(plane_of(c.px, c.w, c.h, 4), c.graph, c.pad, c.area);
        all.push_back(std::move(c));
    };
    const auto cut = [](Effect e, const Area& keep) { e.cut = true, e.keep = keep; return e; };
    const auto blur = [](float s, Edge e = Edge::Zero) { return Effect::of(Blur{s, s, e}); };
    const Effect shade = Effect::of(Matrix{{0, 0, 0, 0, 0.1f, 0, 0, 0, 0, 0.2f, 0, 0, 0, 0, 0.6f, 0, 0, 0, 0.7f, 0}});
    const Effect over = Effect::of(Composite{}), linear = Effect::of(Space::Linear), srgb = Effect::of(Space::Srgb);
    for (const float s : {0.0f, 1.3f, 5.0f, 14.0f}) {
        const std::string n = std::to_string(s);
        add("drop-shadow() " + n, {shade, Effect::of(Offset{6, -3}), blur(s), step(over, Effect::kSource, 2)});
        add("blur in linear light " + n, {linear, blur(s), srgb});
        add("shadow in linear light " + n, {shade, blur(s), Effect::of(Offset{4, 5}), Effect::of(Flood{{0.2f, 0.1f, 0.3f, 0.5f}}), step(Effect::of(Composite{Op::In, {}}), 3, 2),
                                            linear, step(linear, Effect::kSource), step(over, 6, 5), srgb});
        add("inner shadow " + n, {cut(Effect::of(Flood{{0, 0, 0, 1}}), {-20, -20, 81, 67}), step(Effect::of(Composite{Op::Out, {}}), 0, Effect::kSource), blur(s), Effect::of(Offset{-3, 2}),
                                  step(Effect::of(Composite{Op::Atop, {}}), 3, Effect::kSource)});
        add("region " + n, {cut(blur(s), {5, 4, 50, 33}), cut(Effect::of(Offset{9, 9}), {0, 0, 55, 40}), step(over, 1, 0)});
        add("backdrop " + n, {blur(s, Edge::Repeat), Effect::of(Matrix{{1.2f, 0, 0, 0, 0, 0, 0.8f, 0, 0, 0, 0, 0, 1, 0, 0.1f, 0, 0, 0, 1, 0}})});
    }
    for (const Op op : {Op::Over, Op::In, Op::Out, Op::Atop, Op::Xor, Op::Lighter, Op::Arithmetic})
        add("operator " + std::to_string(static_cast<int>(op)), {Effect::of(Offset{11, 7}), step(Effect::of(Composite{op, {-0.5f, 0.9f, 0.7f, 0.05f}}), 0)});
    for (int b = 0; b < kBlends; ++b)
        add("blend mode " + std::to_string(b), {Effect::of(Offset{11, 7}), step(Effect::of(static_cast<Blend>(b)), 0)});
    for (const int dx : {-13, 13, -13}) // three areas, see add()
        add("edges repeated after an offset", {Effect::of(Offset{dx, -1}), blur(0.6f, Edge::Repeat)});
    add("curves", {Effect::of(Transfer{{1.0f, 0.8f, -1.0f, 0.9f}, {2.2f, 0.45f, 1.0f, 0.7f}, {0.0f, 0.1f, 1.0f, 0.05f}})});
    add("flat and falling curves", {Effect::of(Transfer{{0.4f, 0.2f, -0.5f, 1.0f}, {0.0f, -0.5f, 0.0f, 0.0f}, {0.1f, 0.0f, 0.7f, -0.2f}})});
    add("unused steps", {Effect::of(Offset{2, 2}), step(blur(3.0f), 0), step(Effect::of(Matrix{}), Effect::kSource)});
    add("nothing left", {cut(blur(2.0f), {70, 0, 80, 10}), Effect::of(Offset{0, 1})});
    add("moved away", {Effect::of(Offset{1000000000, -1000000000})});
    uint32_t seed = 77;
    const auto random = [&](int n) { return static_cast<int>(((seed = seed * 1664525u + 1013904223u) >> 8) % static_cast<uint32_t>(n)); };
    for (int k = 0; k < 60; ++k) {
        std::vector<Effect> g;
        for (int i = 0, n = 2 + random(6); i < n; ++i) {
            const auto part = [&] { return static_cast<float>(random(101)) * 0.01f; };
            Effect e;
            switch (random(6)) {
            case 0: e = blur(static_cast<float>(random(60)) * 0.1f, random(4) ? Edge::Zero : Edge::Repeat); break;
            case 1: { // gives no more colour than it takes, so that errors do not grow
                Matrix m;
                for (size_t r = 0; r < 3; ++r) for (size_t c = 0; c < 3; ++c) m.m[r * 5 + c] = part() / 3.0f;
                m.m[18] = part();
                e = Effect::of(m);
                break;
            }
            case 2: e = Effect::of(Offset{random(21) - 10, random(21) - 10}); break;
            case 3: { const float a = part(); e = Effect::of(Flood{{a * part(), a * part(), a * part(), a}}); break; }
            case 4: e = Effect::of(Composite{static_cast<Op>(random(6)), {}}); break;
            default: e = Effect::of(Composite{Op::Arithmetic, {part() - 0.5f, part() * 0.5f, part() * 0.5f, part() * 0.1f}}); break;
            }
            if (i > 0) e.in = random(i + 1) - 1, e.in2 = random(i + 1) - 1;
            else e.in = Effect::kSource;
            if (random(4) == 0) { const int x = random(50) - 5, y = random(40) - 5; e = cut(e, {x, y, x + random(50), y + random(40)}); }
            g.push_back(e);
        }
        add("random " + std::to_string(k), std::move(g));
    }
    return all;
}

} // namespace gfx_test
