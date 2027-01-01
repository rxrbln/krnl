// Times of every way of lib/gfx on the graphics cards of this computer, to be run on a real one:
//   sh tests/host/gfx-test/build.sh && objs/host/gfx-test/gfx_bench
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "context.h"
#include "reference.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <set>

using namespace gfx;
using namespace gfx_test;

namespace {

double now_ms() { return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

// Median time of `fn`, which is repeated for about `budget` ms
double time_of(const std::function<void()>& fn, double budget = 150.0) {
    std::vector<double> t;
    for (const double end = now_ms() + budget; t.size() < 3 || (now_ms() < end && t.size() < 400);) {
        const double at = now_ms();
        fn();
        t.push_back(now_ms() - at);
    }
    std::nth_element(t.begin(), t.begin() + static_cast<ptrdiff_t>(t.size() / 2), t.end());
    return t[t.size() / 2];
}

struct Size { int w, h; };
const Size kSizes[] = {{32, 32}, {64, 64}, {128, 128}, {256, 256}, {512, 512}, {1280, 744}, {1920, 1080}, {3840, 2160}};
const float kSigmas[] = {1.5f, 4.0f, 10.0f, 40.0f};

struct Way {
    const char* name;
    bool half;
    std::unique_ptr<Gpu> gpu;
};

void bench(const GlTable& gl, void (*finish)()) {
    Limits l;
    l.scratch_bytes = size_t{1} << 30;
    l.frame_work = ~uint64_t{0} >> 1;
    Way ways[2] = {{"16 bit floats", true, nullptr}, {"8 bits", false, nullptr}};
    for (Way& w : ways) {
        l.half_float = w.half;
        w.gpu = make_gl(gl, l);
        if (!w.gpu) { std::printf("  functions of OpenGL are missing\n"); return; }
        const double at = now_ms();
        const Caps& c = w.gpu->caps();
        finish();
        if (&w == ways) std::printf("  %s\n  OpenGL %s, textures up to %d\n", c.renderer.c_str(), c.version.c_str(), c.max_side);
        std::printf("  passes with %s: %s, test picture off by %d of 255, %.1f ms to start%s%s\n", c.half_float == w.half ? w.name : "floats are not there,", c.blur ? "used" : "NOT used",
                    c.blur_error, now_ms() - at, w.gpu->error().empty() ? "" : ", ", w.gpu->error().c_str());
        if (c.blur) std::printf("    gfx::kStartMs is %.0f: set it to about the time of a start on real cards\n", kStartMs);
        if (!c.blur || c.half_float != w.half) w.gpu->release_all(), w.gpu.reset();
    }
    if (!ways[0].gpu && !ways[1].gpu) return;
    std::printf("\n  ms for a blur                    C++    GPU, texture to texture    GPU with upload and readback    largest\n"
                "  picture       sigma         1 thread     floats     8 bits              floats     8 bits     difference\n");
    int pays_tex = 0, pays_mem = 0;
    for (const Size& z : kSizes) for (const float s : kSigmas) {
        const std::vector<uint8_t> px = test_picture(z.w, z.h, 4, 3);
        const Blur b{s, s, Edge::Zero};
        const Effect e = Effect::of(b);
        std::vector<uint8_t> cpp;
        const double copy = time_of([&] { cpp = px; }, 20.0);
        const double t_cpp = std::max(0.0, time_of([&] { cpp = px; blur(Surface::memory(cpp.data(), z.w, z.h, Format::Rgba8), b); }) - copy);
        unsigned tex[2];
        gl.GenTextures(2, tex);
        for (const unsigned t : tex) {
            gl.BindTexture(0x0DE1, t);
            for (const unsigned p : {0x2800u, 0x2801u}) gl.TexParameteri(0x0DE1, p, 0x2601);
            gl.TexImage2D(0x0DE1, 0, 0x8058, z.w, z.h, 0, 0x1908, 0x1401, px.data());
        }
        double t_tex[2] = {-1, -1}, t_mem[2] = {-1, -1};
        int worst = -1;
        for (int i = 0; i < 2; ++i) {
            Gpu* g = ways[i].gpu.get();
            if (!g) continue;
            bool ok = true;
            constexpr int kTimes = 8; // for one glFinish(), which costs time itself
            t_tex[i] = time_of([&] {
                for (int k = 0; k < kTimes; ++k) {
                    Image im;
                    ok = ok && g->run(Surface::of_texture(tex[0], z.w, z.h, z.w, z.h), {0, 0, z.w, z.h}, &e, 1, im) == Status::Ok &&
                         g->store(im, Surface::of_texture(tex[1], z.w, z.h, z.w, z.h)) == Status::Ok;
                    g->release(im);
                }
                finish();
            }) / kTimes;
            std::vector<uint8_t> got(px.size());
            t_mem[i] = time_of([&] {
                Image im;
                ok = ok && g->run(Surface::memory(const_cast<uint8_t*>(px.data()), z.w, z.h, Format::Rgba8), {0, 0, z.w, z.h}, &e, 1, im) == Status::Ok &&
                     g->store(im, Surface::memory(got.data(), z.w, z.h, Format::Rgba8)) == Status::Ok;
                g->release(im);
            });
            if (!ok) { t_tex[i] = t_mem[i] = -1; continue; }
            for (size_t k = 0; k < got.size(); ++k) worst = std::max(worst, std::abs(static_cast<int>(got[k]) - static_cast<int>(cpp[k])));
        }
        gl.DeleteTextures(2, tex);
        for (Way& w : ways) if (w.gpu) for (int i = 0; i < 70; ++i) w.gpu->new_frame();
        const auto best = [](const double* t) { return t[0] < 0 ? t[1] : t[1] < 0 ? t[0] : std::min(t[0], t[1]); };
        const int area = z.w * z.h;
        if (best(t_tex) >= 0 && best(t_tex) < t_cpp && (!pays_tex || area < pays_tex)) pays_tex = area;
        if (best(t_mem) >= 0 && best(t_mem) < t_cpp && (!pays_mem || area < pays_mem)) pays_mem = area;
        char size[24];
        std::snprintf(size, sizeof(size), "%dx%d", z.w, z.h);
        std::printf("  %-11s %7.1f         %8.3f   %8.3f   %8.3f            %8.3f   %8.3f         %3d\n", size, static_cast<double>(s), t_cpp, t_tex[0], t_tex[1], t_mem[0], t_mem[1], worst);
        std::fflush(stdout);
    }
    const auto from = [](const char* what, int area) {
        if (area) std::printf("  %s: the GPU was faster from %d pixels on\n", what, area);
        else std::printf("  %s: the GPU was never faster\n", what);
    };
    std::printf("\n");
    from("texture to texture", pays_tex);
    from("with upload and readback", pays_mem);
    std::printf("  (-1: refused. There is no way by rivr for the blur: C++ was as fast.)\n");
    for (Way& w : ways) if (w.gpu) w.gpu->release_all();
}

} // namespace

int main() {
    Egl egl;
    if (!egl.load()) {
        std::printf("libEGL.so.1 is missing\n");
        return 1;
    }
    std::set<std::string> seen;
    int done = 0;
    std::vector<void*> displays = egl.displays();
    displays.push_back(egl.get_display(nullptr)); // where no device lets us in
    for (void* d : displays) {
        Context c(egl);
        if (!c.open(d)) continue;
        const GlTable gl = load_table(egl);
        void (*finish)() = nullptr;
        if (!gl.complete() || !Egl::set(finish, egl.get_proc("glFinish"))) continue;
        const std::string who = std::string(reinterpret_cast<const char*>(gl.GetString(0x1F01))) + reinterpret_cast<const char*>(gl.GetString(0x1F02));
        if (!seen.insert(who).second) continue;
        std::printf("Device %d%s\n", ++done, who.find("llvmpipe") != std::string::npos || who.find("softpipe") != std::string::npos ? ": drawn by Mesa in SOFTWARE, says nothing of a card" : "");
        bench(gl, finish);
        std::printf("\n");
    }
    if (!done) std::printf("No device gives an OpenGL context. Is the user in the group of /dev/dri/render*?\n");
    return done ? 0 : 1;
}
