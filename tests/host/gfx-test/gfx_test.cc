// Tests of lib/gfx: every way against the reference in doubles, the limits, a lost context and the GL state it leaves
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "context.h"
#include "graphs.h"

#include "pixel_gen.h"

#include <cstdio>
#include <cstdlib>
#include <functional>
#include <limits>
#include <map>
#include <sys/wait.h>
#include <unistd.h>

using namespace gfx;
using namespace gfx_test;

namespace {

int g_pass = 0, g_fail = 0, g_skipped = 0;
void check(bool ok, const std::string& what) {
    ok ? ++g_pass : ++g_fail;
    if (!ok) std::printf("FAIL %s\n", what.c_str());
}

std::string name_of(const Blur& b, int w, int h) {
    char s[120];
    std::snprintf(s, sizeof(s), "%dx%d sigma %g %g %s", w, h, static_cast<double>(b.sigma_x), static_cast<double>(b.sigma_y), b.edge == Edge::Zero ? "zero" : "repeat");
    return s;
}

const float kSigmas[] = {0.04f, 0.3f, 0.9f, 1.7f, 2.0f, 2.6f, 4.0f, 4.1f, 7.0f, 8.5f, 16.0f, 33.0f, 70.0f};
struct Size { int w, h; };
const Size kSizes[] = {{1, 1}, {7, 90}, {64, 33}, {131, 97}};

void test_cpp() {
    double worst = 0.0;
    for (const Size& z : kSizes) for (const float s : kSigmas) for (const Edge e : {Edge::Zero, Edge::Repeat}) for (const int n : {1, 4}) {
        const Blur b{s, s * 0.7f, e};
        std::vector<uint8_t> px = test_picture(z.w, z.h, n, 7);
        const Plane want = reference_blur(plane_of(px, z.w, z.h, n), {0, 0, z.w, z.h}, b);
        std::vector<float> fl(px.begin(), px.end());
        blur(Surface::memory(px.data(), z.w, z.h, n == 1 ? Format::A8 : Format::Rgba8), b);
        const double d = largest_difference(px, want);
        worst = std::max(worst, d);
        check(d <= 2.0, "C++ " + name_of(b, z.w, z.h) + ": " + std::to_string(d));
        if (n != 4) continue;
        blur(Surface::memory(fl.data(), z.w, z.h, Format::RgbaF), b);
        check(largest_difference(fl, want) <= 2.0, "C++ floats " + name_of(b, z.w, z.h) + ": " + std::to_string(largest_difference(fl, want)));
    }
    std::printf("  C++: largest difference %.2f of 255\n", worst);
    // Rows with a gap behind them
    std::vector<uint8_t> a = test_picture(50, 20, 4, 3), wide(20u * 260u, 77);
    for (size_t y = 0; y < 20; ++y) std::memcpy(wide.data() + y * 260u, a.data() + y * 200u, 200u);
    blur(Surface::memory(a.data(), 50, 20, Format::Rgba8), {3.0f, 3.0f, Edge::Zero});
    blur(Surface::memory(wide.data(), 50, 20, Format::Rgba8, 260u), {3.0f, 3.0f, Edge::Zero});
    bool same = true;
    for (size_t y = 0; y < 20; ++y) for (size_t x = 0; x < 260; ++x) same = same && wide[y * 260u + x] == (x < 200 ? a[y * 200u + x] : 77);
    check(same, "C++ pitch");
    check(!blur(Surface::memory(a.data(), 50, 20, Format::Rgba8, 100u), {3.0f, 3.0f, Edge::Zero}) && !blur(Surface{}, {1.0f, 1.0f, Edge::Zero}), "C++ refuses a wrong surface");
    const Matrix m{{0.4f, 0.5f, -0.2f, 0.1f, 0.05f, 1.3f, -0.4f, 0.0f, 0.0f, 0.1f, 0.0f, 0.2f, 0.7f, 0.3f, -0.1f, 0.2f, 0.0f, 0.0f, 0.6f, 0.1f}};
    std::vector<uint8_t> px = test_picture(50, 20, 4, 3);
    std::vector<float> fl;
    for (const uint8_t v : px) fl.push_back(static_cast<float>(v) / 255.0f);
    const Plane want = reference_matrix(plane_of(px, 50, 20, 4), m);
    check(apply(Surface::memory(px.data(), 50, 20, Format::Rgba8), m) && largest_difference(px, want) <= 0.51, "C++ matrix " + std::to_string(largest_difference(px, want)));
    check(apply(Surface::memory(fl.data(), 50, 20, Format::RgbaF), m), "C++ matrix with floats");
    for (float& v : fl) v *= 255.0f;
    check(largest_difference(fl, want) <= 0.01, "C++ matrix with floats " + std::to_string(largest_difference(fl, want)));
    // The kernel of the shader is the one of the boxes
    for (const float s : kSigmas) {
        const std::vector<float> k = blur_kernel(s);
        const std::vector<double> want = reference_kernel(static_cast<double>(s));
        double d = 0.0;
        for (size_t i = 0; i < want.size() / 2 + 1; ++i) d = std::max(d, std::fabs((i < k.size() ? static_cast<double>(k[i]) : 0.0) - want[want.size() / 2 + i]));
        check(d < 1e-5, "kernel " + std::to_string(s) + ": " + std::to_string(d));
    }
}

std::vector<GraphCase> g_graphs; // drawn once in doubles, before the contexts

void test_graphs_cpp() {
    double worst[2] = {};
    for (const GraphCase& c : g_graphs) {
        if (c.repeats) continue; // the edges of the padded picture are others
        const int w = c.w + 2 * c.pad, h = c.h + 2 * c.pad;
        const Plane wide = crop(plane_of(c.px, c.w, c.h, 4), {-c.pad, -c.pad, c.w + c.pad, c.h + c.pad});
        std::vector<Effect> graph = c.graph;
        for (Effect& e : graph) e.keep = {e.keep.x0 + c.pad, e.keep.y0 + c.pad, e.keep.x1 + c.pad, e.keep.y1 + c.pad};
        const Area at{c.area.x0 + c.pad, c.area.y0 + c.pad, c.area.x1 + c.pad, c.area.y1 + c.pad};
        std::vector<uint8_t> px(wide.v.begin(), wide.v.end());
        std::vector<float> fl;
        for (const double v : wide.v) fl.push_back(static_cast<float>(v / 255.0));
        check(apply(Surface::memory(px.data(), w, h, Format::Rgba8), graph.data(), graph.size()) && apply(Surface::memory(fl.data(), w, h, Format::RgbaF), graph.data(), graph.size()),
              "C++ graph " + c.name);
        for (float& v : fl) v *= 255.0f;
        const double d[2] = {largest_difference(crop(plane_of(px, w, h, 4), at).v, c.want), largest_difference(crop(plane_of(fl, w, h, 4), at).v, c.want)};
        for (int k = 0; k < 2; ++k) {
            worst[k] = std::max(worst[k], d[k]);
            check(d[k] <= (k ? 0.05 : 1.0), "C++ graph " + c.name + (k ? " floats " : " ") + std::to_string(d[k]));
        }
    }
    // A step of the caller between others, its region, and the limit of memory: two results are alive at most
    struct Turn final : Steps {
        int calls = 0;
        bool draw(size_t i, const Surface& in, const Surface& in2, const Surface& out) override {
            ++calls;
            const float *a = static_cast<const float*>(in.pixels), *b = static_cast<const float*>(in2.pixels);
            float* o = static_cast<float*>(out.pixels);
            check(i == 1 && o != a && o != b, "step of the caller");
            for (size_t k = 0; k < static_cast<size_t>(out.w) * static_cast<size_t>(out.h) * 4u; ++k) o[k] = a[k] * 0.25f + b[k] * 0.5f;
            return true;
        }
    } turn;
    std::vector<Effect> own = {Effect::of(Flood{{0.5f, 0.5f, 0.5f, 1.0f}}), Effect::of_caller(2), Effect::of(Offset{1, 0})};
    own[1].cut = true, own[1].keep = {0, 0, 5, 3};
    std::vector<float> px(8 * 4 * 4, 0.5f), was = px;
    const Surface small = Surface::memory(px.data(), 8, 4, Format::RgbaF);
    check(!apply(small, own.data(), own.size()) && !apply(small, own.data(), own.size(), &turn, px.size() * 4 * 2) && px == was, "without steps or memory nothing changes");
    turn.calls = 0;
    check(apply(small, own.data(), own.size(), &turn, px.size() * 4 * 3) && turn.calls == 1, "graph with a step of the caller");
    bool right = true;
    for (size_t y = 0; y < 4; ++y) for (size_t x = 0; x < 8; ++x) right = right && px[(y * 8 + x) * 4] == (y < 3 && x > 0 && x < 6 ? 0.375f : 0.0f);
    check(right, "what the step of the caller has drawn");
    std::printf("  C++ graphs: largest difference %.2f, of floats %.2f of 255\n", worst[0], worst[1]);
}

const char* status_name(Status s) {
    static const char* const kNames[] = {"Ok", "Unsupported", "TooLarge", "OverBudget", "Lost", "Failed"};
    return kNames[static_cast<size_t>(s)];
}

// A picture in a texture of the caller, with other colours around it
unsigned texture_of(const GlTable& gl, const std::vector<uint8_t>& px, int w, int h, int x, int y, int tw, int th) {
    std::vector<uint8_t> all(static_cast<size_t>(tw) * static_cast<size_t>(th) * 4u, 200);
    for (int r = 0; r < h; ++r)
        std::memcpy(all.data() + (static_cast<size_t>(r + y) * static_cast<size_t>(tw) + static_cast<size_t>(x)) * 4u, px.data() + static_cast<size_t>(r) * static_cast<size_t>(w) * 4u, static_cast<size_t>(w) * 4u);
    unsigned t = 0;
    gl.GenTextures(1, &t);
    gl.BindTexture(0x0DE1, t);
    gl.TexImage2D(0x0DE1, 0, 0x1908, tw, th, 0, 0x1908, 0x1401, all.data());
    return t;
}

// Each effect of glsl/ as a shader and as the span that is made from it
template <class Numbers, class Span> void same_source(const GlTable& gl, int glsl, const span::Shader& s, const Numbers& numbers, Span run) {
    const int n = 4096, h = 16, w = n / h;
    std::vector<uint8_t> in[4];
    unsigned tex[4] = {}, to = 0, fbo = 0;
    const std::string version = "#version " + std::to_string(glsl) + "\n";
    const bool old = glsl < 130;
    std::string fs = version + (old ? "" : "out vec4 o_color;\n"), args;
    for (int i = 0; i < s.inputs; ++i) {
        in[i] = test_picture(w, h, 4, static_cast<uint32_t>(11 + i));
        gl.ActiveTexture(0x84C0u + static_cast<unsigned>(i));
        tex[i] = texture_of(gl, in[i], w, h, 0, 0, w, h);
        gl.TexParameteri(0x0DE1, 0x2801, 0x2600);
        gl.TexParameteri(0x0DE1, 0x2800, 0x2600);
        const std::string k = std::to_string(i);
        fs += "uniform sampler2D t" + k + ";\n";
        args += std::string(i ? ", " : "") + (old ? "texture2D" : "texture") + "(t" + k + ", gl_FragCoord.xy / vec2(" + std::to_string(w) + ".0, " + std::to_string(h) + ".0))";
    }
    fs += s.glsl + std::string("void main() { ") + (old ? "gl_FragColor" : "o_color") + " = " + s.name + "(" + args + "); }\n";
    const std::string vs = version + (old ? "attribute" : "in") + " vec2 p;\nvoid main() { gl_Position = vec4(p, 0.0, 1.0); }\n";
    const unsigned prog = gl.CreateProgram();
    for (const auto& [stage, text] : {std::pair<unsigned, const std::string*>{0x8B31, &vs}, {0x8B30, &fs}}) {
        const unsigned sh = gl.CreateShader(stage);
        const char* at = text->c_str();
        gl.ShaderSource(sh, 1, &at, nullptr);
        gl.CompileShader(sh);
        gl.AttachShader(prog, sh);
        gl.DeleteShader(sh);
    }
    gl.BindAttribLocation(prog, 0, "p");
    gl.LinkProgram(prog);
    int ok = 0;
    gl.GetProgramiv(prog, 0x8B82, &ok);
    check(ok, std::string("shader ") + s.name);
    gl.UseProgram(prog);
    for (int i = 0; i < s.inputs; ++i) gl.Uniform1i(gl.GetUniformLocation(prog, ("t" + std::to_string(i)).c_str()), i);
    for (int i = 0; i < s.count; ++i) {
        const span::Number& u = s.numbers[i];
        const float* v = reinterpret_cast<const float*>(reinterpret_cast<const char*>(&numbers) + u.offset);
        const int at = gl.GetUniformLocation(prog, u.name);
        check(at >= 0, std::string("uniform ") + u.name);
        u.rows == 4 ? gl.Uniform4fv(at, u.count, v) : gl.Uniform2fv(at, u.count, v);
    }
    gl.ActiveTexture(0x84C0u + 4u);
    to = texture_of(gl, in[0], w, h, 0, 0, w, h);
    gl.GenFramebuffers(1, &fbo);
    gl.BindFramebuffer(0x8D40, fbo);
    gl.FramebufferTexture2D(0x8D40, 0x8CE0, 0x0DE1, to, 0);
    for (const unsigned cap : {0x0BE2u, 0x0BD0u, 0x0C11u}) gl.Disable(cap);
    gl.Viewport(0, 0, w, h);
    unsigned buffer = 0, array = 0;
    static constexpr float kAll[6] = {-1, -1, 3, -1, -1, 3};
    if (!old) gl.GenVertexArrays(1, &array), gl.BindVertexArray(array);
    gl.GenBuffers(1, &buffer);
    gl.BindBuffer(0x8892, buffer);
    gl.BufferData(0x8892, sizeof(kAll), kAll, 0x88E4);
    gl.VertexAttribPointer(0, 2, 0x1406, 0, 0, nullptr);
    gl.EnableVertexAttribArray(0);
    gl.DrawArrays(4, 0, 3);
    std::vector<uint8_t> shader(static_cast<size_t>(n) * 4u), span(shader.size()), floats(shader.size());
    gl.ReadPixels(0, 0, w, h, 0x1908, 0x1401, shader.data());
    std::vector<float> f[4], fo(shader.size());
    for (int i = 0; i < 4; ++i) for (const uint8_t v : in[i]) f[i].push_back(static_cast<float>(v) / 255.0f);
    const int odd = n - 3; // not a multiple of the lanes
    run(span.data(), in, odd);
    run(fo.data(), f, odd);
    int off = 0, between = 0;
    bool kept = true;
    for (size_t i = 0; i < span.size(); ++i) {
        if (i >= static_cast<size_t>(odd) * 4u) { kept = kept && span[i] == 0 && fo[i] == 0.0f; continue; }
        off = std::max(off, std::abs(static_cast<int>(shader[i]) - static_cast<int>(span[i])));
        between = std::max(between, std::abs(static_cast<int>(std::lround(std::clamp(fo[i], 0.0f, 1.0f) * 255.0f)) - static_cast<int>(span[i])));
    }
    check(off <= 1, std::string(s.name) + ": shader and span differ by " + std::to_string(off));
    check(between <= 1 && kept, std::string(s.name) + ": spans of bytes and floats differ by " + std::to_string(between));
    gl.DeleteTextures(4, tex);
    gl.DeleteTextures(1, &to);
    gl.DeleteFramebuffers(1, &fbo);
    gl.DeleteBuffers(1, &buffer);
    gl.DeleteProgram(prog);
    gl.ActiveTexture(0x84C0u);
}

// The effects that have numbers of their own here; a new one without them does not compile
void numbers_for(pixel::MatrixNumbers& n) {
    const float m[20] = {.5f, .2f, .1f, 0, .1f, .1f, .6f, .1f, 0, .1f, .2f, .2f, 1.5f, 0, -.1f, 0, 0, 0, .9f, .05f};
    for (size_t i = 0; i < 20; ++i) n.matrix[i % 5][i / 5] = m[i];
}
void numbers_for(pixel::CompositeNumbers& n) { n = {{0.6f, -0.3f, 0.9f, -0.8f}, {0.4f, 0.05f}}; }
void numbers_for(pixel::TransferNumbers& n) { n = {{1.0f, 0.8f, -1.0f, 1.0f}, {2.2f, 0.45f, 1.0f, 1.3f}, {0.0f, 0.1f, 1.0f, 0.0f}}; }
template <class N> void numbers_for(N&) { static_assert(sizeof(N) == 1, "its numbers are missing"); }

template <int N, class T, class F> void with_inputs(F f, T* out, const std::vector<T>* in) {
    if constexpr (N == 1) f(out, in[0].data());
    else if constexpr (N == 2) f(out, in[0].data(), in[1].data());
}

void test_same_source(const GlTable& gl, int glsl) {
#define GFX_TEST_SOURCE(name, Name) { \
        pixel::Name##Numbers numbers{}; \
        numbers_for(numbers); \
        same_source(gl, glsl, pixel::name##_shader, numbers, [&](auto* out, const auto* in, int n) { \
            with_inputs<pixel::name##_shader.inputs>([&](auto*... a) { pixel::name(a..., n, numbers); }, out, in); \
        }); \
    }
    GFX_PIXEL_EFFECTS(GFX_TEST_SOURCE)
#undef GFX_TEST_SOURCE
}

// What the contexts have to draw is calculated once, before they start as copies of this process.
std::map<std::string, Plane> g_wanted;
bool g_collect = false;

const Plane& wanted(const Plane& px, const Area& area, const std::vector<Effect>& chain) {
    uint64_t h = 14695981039346656037u;
    for (const double v : px.v) h = (h ^ static_cast<uint64_t>(v)) * 1099511628211u;
    std::string key = std::to_string(h);
    for (const int v : {px.w, px.h, px.n, area.x0, area.y0, area.x1, area.y1}) key += " " + std::to_string(v);
    for (const Effect& e : chain) {
        key += " " + name_of(e.blur, 0, 0);
        if (e.kind == Effect::Kind::Matrix) for (const float v : e.matrix.m) key += " " + std::to_string(v);
    }
    const auto [it, fresh] = g_wanted.try_emplace(key);
    if (!fresh) return it->second;
    Plane want = px;
    Area at{0, 0, px.w, px.h};
    for (size_t i = 0; i < chain.size(); ++i) { // all that the rest of the chain reads
        int mx = 0, my = 0;
        for (size_t k = i + 1; k < chain.size(); ++k) mx += chain[k].reach_x(), my += chain[k].reach_y();
        Area need{area.x0 - mx, area.y0 - my, area.x1 + mx, area.y1 + my};
        if (i + 1 < chain.size() && chain[i + 1].repeats()) need = {0, 0, px.w, px.h};
        const Area in{need.x0 - at.x0, need.y0 - at.y0, need.x1 - at.x0, need.y1 - at.y0};
        want = chain[i].kind == Effect::Kind::Matrix ? reference_matrix(crop(want, in), chain[i].matrix) : reference_blur(want, in, chain[i].blur);
        at = need;
    }
    return it->second = want;
}

double through_gpu(Gpu& gpu, const Surface& src, const Plane& px, const Area& area, const std::vector<Effect>& chain, std::string& why) {
    if (g_collect) return wanted(px, area, chain), 0.0;
    Image image;
    Status s = gpu.run(src, area, chain.data(), chain.size(), image);
    const int w = area.x1 - area.x0, h = area.y1 - area.y0;
    std::vector<uint8_t> got(static_cast<size_t>(w) * static_cast<size_t>(h) * static_cast<size_t>(px.n));
    if (s == Status::Ok) s = gpu.store(image, Surface::memory(got.data(), w, h, src.format));
    gpu.release(image);
    why = status_name(s);
    if (s != Status::Ok) return 1e9;
    return largest_difference(got, wanted(px, area, chain));
}

class NoGpu final : public Gpu {
    Caps none;
    std::string text;
    const Caps& caps() override { return none; }
    Status run(const Surface&, const Area&, const Effect*, size_t, Image&) override { return Status::Unsupported; }
    Status store(const Image&, const Surface&) override { return Status::Unsupported; }
    void release(Image&) override {}
    void new_frame() override {}
    size_t scratch_bytes() const override { return 0; }
    bool lost() override { return false; }
    void forget() override {}
    void release_all() override {}
    const std::string& error() const override { return text; }
};

void test_pictures(Gpu& gpu, const GlTable& gl, double most) {
    double worst = 0.0;
    std::string why;
    for (const Size& z : kSizes) {
        const std::vector<uint8_t> px = test_picture(z.w, z.h, 4, 5);
        const Plane p = plane_of(px, z.w, z.h, 4);
        const unsigned tex = g_collect ? 1u : texture_of(gl, px, z.w, z.h, 9, 5, z.w + 30, z.h + 12);
        Surface src = Surface::of_texture(tex, z.w, z.h, z.w + 30, z.h + 12);
        src.x = 9, src.y = 5;
        for (const float s : kSigmas) for (const Edge e : {Edge::Zero, Edge::Repeat}) {
            const Blur b{s, s * 0.7f, e};
            const int r = std::min(blur_reach(s), 60);
            // All of it, with what spreads beyond it, and a part
            for (const Area& a : {Area{0, 0, z.w, z.h}, Area{-r, -r, z.w + r, z.h + r}, Area{z.w / 3, z.h / 2, z.w / 3 + 1 + z.w / 4, z.h / 2 + 1}}) {
                const double d = through_gpu(gpu, src, p, a, {Effect::of(b)}, why);
                worst = std::max(worst, d);
                check(d <= most, name_of(b, z.w, z.h) + " from " + std::to_string(a.x0) + ": " + std::to_string(d) + " " + why);
            }
            gpu.new_frame();
        }
        if (!g_collect) gl.DeleteTextures(1, &tex);
        check(through_gpu(gpu, Surface::memory(const_cast<uint8_t*>(px.data()), z.w, z.h, Format::Rgba8), p, {0, 0, z.w, z.h}, {Effect::of({2.5f, 9.0f, Edge::Zero})}, why) <= most, "from memory " + why);
        const Matrix odd{{0.4f, 0.5f, -0.2f, 0.1f, 0.05f, 1.3f, -0.4f, 0.0f, 0.0f, 0.1f, 0.0f, 0.2f, 0.7f, 0.3f, -0.1f, 0.2f, 0.0f, 0.0f, 0.6f, 0.1f}};
        const Matrix invert{{-1, 0, 0, 0, 1, 0, -1, 0, 0, 1, 0, 0, -1, 0, 1, 0, 0, 0, 1, 0}};
        const Surface mem = Surface::memory(const_cast<uint8_t*>(px.data()), z.w, z.h, Format::Rgba8);
        double d = through_gpu(gpu, mem, p, {0, 0, z.w, z.h}, {Effect::of(odd)}, why);
        check(d <= 1.0, "matrix " + std::to_string(d) + " " + why);
        d = through_gpu(gpu, mem, p, {-3, -2, z.w + 4, z.h}, {Effect::of(odd)}, why);
        check(d <= 1.0, "matrix beyond the picture " + std::to_string(d) + " " + why);
        // What a list of CSS filters does to a backdrop and to a layer; the matrix makes errors of thin alpha larger
        for (const Edge e : {Edge::Zero, Edge::Repeat}) for (const float s : {1.2f, 3.0f, 9.0f, 30.0f}) {
            d = through_gpu(gpu, mem, p, {0, 0, z.w, z.h}, {Effect::of(invert), Effect::of({s, s, e}), Effect::of(invert)}, why);
            check(d <= most + 1.0, "matrix, blur, matrix " + name_of({s, s, e}, z.w, z.h) + ": " + std::to_string(d) + " " + why);
        }
        d = through_gpu(gpu, mem, p, {0, 0, z.w, z.h}, {Effect::of({8.0f, 8.0f, Edge::Repeat}), Effect::of({2.5f, 2.5f, Edge::Repeat})}, why);
        check(d <= most + 1.0, "two that repeat " + std::to_string(d) + " " + why);
        check(through_gpu(gpu, Surface::memory(const_cast<uint8_t*>(px.data()), z.w, z.h, Format::Rgba8), p, {-9, -9, z.w, z.h},
                          {Effect::of({2.5f, 9.0f, Edge::Zero}), Effect::of({6.0f, 1.0f, Edge::Zero})}, why) <= most + 1.0, "chain of two " + why);
    }
    if (!g_collect) std::printf("  largest difference %.2f of 255\n", worst);
    for (const float s : {1e4f, 1e9f, std::numeric_limits<float>::infinity(), std::numeric_limits<float>::quiet_NaN(), -3.0f}) for (const Edge e : {Edge::Zero, Edge::Repeat}) {
        std::vector<uint8_t> px = test_picture(60, 40, 4, 9), got(px.size());
        Image image;
        const Effect one = Effect::of({s, s, e});
        if (g_collect || gpu.run(Surface::memory(px.data(), 60, 40, Format::Rgba8), {0, 0, 60, 40}, &one, 1, image) != Status::Ok ||
            gpu.store(image, Surface::memory(got.data(), 60, 40, Format::Rgba8)) != Status::Ok) { check(g_collect, "huge sigma"); continue; }
        gpu.release(image);
        blur(Surface::memory(px.data(), 60, 40, Format::Rgba8), one.blur);
        const double off = largest_difference(got, plane_of(px, 60, 40, 4));
        check(off <= 3.0, "sigma " + std::to_string(s) + ": " + std::to_string(off));
    }
    std::vector<uint8_t> cover = test_picture(60, 40, 1, 9);
    const double d = through_gpu(gpu, Surface::memory(cover.data(), 60, 40, Format::A8), plane_of(cover, 60, 40, 1), {-5, -5, 65, 45}, {Effect::of({3.0f, 12.0f, Edge::Zero})}, why);
    check(d <= most || why == "Unsupported", "coverage " + std::to_string(d) + " " + why);
}

void test_graphs(Gpu& gpu, bool half) {
    double worst = 0.0;
    for (const GraphCase& c : g_graphs) {
        const int w = c.area.x1 - c.area.x0, h = c.area.y1 - c.area.y0;
        std::vector<uint8_t> px = c.px, got(static_cast<size_t>(w) * static_cast<size_t>(h) * 4u);
        Image image;
        Status s = gpu.run(Surface::memory(px.data(), c.w, c.h, Format::Rgba8), c.area, c.graph.data(), c.graph.size(), image);
        if (c.spaces && !half) {
            check(s == Status::Unsupported, "graph in linear light with 8 bits " + c.name);
            continue;
        }
        if (s == Status::Ok) s = gpu.store(image, Surface::memory(got.data(), w, h, Format::Rgba8));
        gpu.release(image);
        gpu.new_frame();
        const double d = s == Status::Ok ? largest_difference(got, c.want) : 1e9;
        worst = std::max(worst, d);
        check(d <= (half ? 1.5 : 3.0), "graph " + c.name + ": " + std::to_string(d) + " " + status_name(s) + " " + gpu.error());
    }
    std::printf("  graphs: largest difference %.2f of 255\n", worst);
}

// Everything that glGet tells of the state that drawing 2D pictures uses
std::map<std::string, std::vector<int>> state(const GlTable& gl) {
    static const struct { const char* name; unsigned e; int n; } kState[] = {
        {"program", 0x8B8D, 1}, {"array buffer", 0x8894, 1}, {"vertex array", 0x85B5, 1}, {"draw framebuffer", 0x8CA6, 1}, {"read framebuffer", 0x8CAA, 1},
        {"viewport", 0x0BA2, 4}, {"active texture", 0x84E0, 1}, {"blend", 0x0BE2, 1}, {"scissor", 0x0C11, 1}, {"depth", 0x0B71, 1}, {"stencil", 0x0B90, 1},
        {"cull", 0x0B44, 1}, {"dither", 0x0BD0, 1}, {"color mask", 0x0C23, 4},
        // Not in the list of gl.h from here on
        {"element buffer", 0x8895, 1}, {"scissor box", 0x0C10, 4}, {"blend src", 0x80C9, 1}, {"blend dst", 0x80C8, 1}, {"blend src alpha", 0x80CB, 1},
        {"blend dst alpha", 0x80CA, 1}, {"blend equation", 0x8009, 1}, {"blend color", 0x8005, 4}, {"clear color", 0x0C22, 4}, {"stencil func", 0x0B92, 1},
        {"stencil ref", 0x0B97, 1}, {"stencil mask", 0x0B98, 1}, {"depth mask", 0x0B72, 1}, {"renderbuffer", 0x8CA7, 1},
        {"unpack buffer", 0x88EF, 1}, {"pack buffer", 0x88ED, 1}, {"unpack alignment", 0x0CF5, 1}, {"unpack row", 0x0CF2, 1}, {"unpack skip rows", 0x0CF3, 1},
        {"unpack skip pixels", 0x0CF4, 1}, {"unpack swap", 0x0CF0, 1}, {"pack alignment", 0x0D05, 1}, {"pack row", 0x0D02, 1}, {"pack skip rows", 0x0D03, 1},
        {"pack skip pixels", 0x0D04, 1}, {"pack swap", 0x0D00, 1}};
    std::map<std::string, std::vector<int>> out;
    for (const auto& s : kState) {
        std::vector<int> v(static_cast<size_t>(std::max(s.n, 4)), 0);
        gl.GetIntegerv(s.e, v.data());
        out[s.name] = v;
    }
    int unit = 0;
    gl.GetIntegerv(0x84E0, &unit);
    for (int u = 0; u < 4; ++u) {
        gl.ActiveTexture(0x84C0u + static_cast<unsigned>(u));
        std::vector<int> v(2, 0);
        gl.GetIntegerv(0x8069, &v[0]);
        if (gl.BindSampler) gl.GetIntegerv(0x8919, &v[1]);
        out["texture " + std::to_string(u)] = v;
    }
    gl.ActiveTexture(static_cast<unsigned>(unit));
    while (gl.GetError() != 0) {} // names that this version does not know
    return out;
}

void test_state(const GlTable& gl) {
    static const char* const kListed[] = {"program", "array buffer", "vertex array", "draw framebuffer", "read framebuffer", "viewport", "active texture", "texture 0",
        "blend", "scissor", "depth", "stencil", "cull", "dither", "color mask"};
    // Values that differ from those of a new context and from what the library sets
    unsigned tex[4], buf[3], fbo = 0, fbo_tex = 0;
    gl.GenTextures(4, tex);
    gl.GenBuffers(3, buf);
    fbo_tex = texture_of(gl, std::vector<uint8_t>(4), 1, 1, 0, 0, 32, 32);
    gl.GenFramebuffers(1, &fbo);
    gl.BindFramebuffer(0x8D40, fbo);
    gl.FramebufferTexture2D(0x8D40, 0x8CE0, 0x0DE1, fbo_tex, 0);
    for (unsigned u = 0; u < 4; ++u) gl.ActiveTexture(0x84C0u + u), gl.BindTexture(0x0DE1, tex[u]);
    gl.ActiveTexture(0x84C2);
    const std::vector<uint8_t> junk(1u << 16, 99);
    for (const unsigned target : {0x88ECu, 0x88EBu}) gl.BindBuffer(target, buf[target == 0x88ECu ? 0 : 1]), gl.BufferData(target, static_cast<ptrdiff_t>(junk.size()), junk.data(), 0x88E4);
    unsigned array = 0;
    if (gl.GenVertexArrays) gl.GenVertexArrays(1, &array), gl.BindVertexArray(array);
    gl.BindBuffer(0x8893, buf[2]);
    gl.Viewport(3, 4, 17, 19);
    for (const unsigned cap : {0x0BE2u, 0x0C11u, 0x0B71u, 0x0B90u, 0x0B44u}) gl.Enable(cap);
    gl.ColorMask(0, 1, 0, 1);
    for (const unsigned p : {0x0CF5u, 0x0D05u}) gl.PixelStorei(p, 2);
    for (const unsigned p : {0x0CF2u, 0x0D02u}) gl.PixelStorei(p, 777);
    for (const unsigned p : {0x0CF3u, 0x0CF4u, 0x0D03u, 0x0D04u}) gl.PixelStorei(p, 3);
    for (const unsigned p : {0x0CF0u, 0x0D00u}) gl.PixelStorei(p, 1);
    const auto before = state(gl);

    const std::unique_ptr<Gpu> gpu = make_gl(gl);
    check(gpu->caps().blur, "the test picture is right in a context with other state: " + gpu->error());
    std::vector<uint8_t> px = test_picture(50, 30, 4, 2);
    std::string why;
    check(through_gpu(*gpu, Surface::memory(px.data(), 50, 30, Format::Rgba8), plane_of(px, 50, 30, 4), {0, 0, 50, 30}, {Effect::of({9.0f, 9.0f, Edge::Zero})}, why) <= 4.0, "blur in a context with other state " + why);
    if (gl.GenVertexArrays) gl.BindVertexArray(array); // which the element buffer belongs to
    const auto after = state(gl);
    for (const auto& [name, was] : before) {
        const bool listed = std::find(std::begin(kListed), std::end(kListed), name) != std::end(kListed);
        check(listed || after.at(name) == was, "state changed that is not in the list: " + name);
    }
    gpu->release_all();
    check(gpu->scratch_bytes() == 0, "release_all() frees all");
    for (const unsigned cap : {0x0BE2u, 0x0C11u, 0x0B71u, 0x0B90u, 0x0B44u}) gl.Disable(cap);
    for (const unsigned p : {0x0CF2u, 0x0D02u, 0x0CF3u, 0x0CF4u, 0x0D03u, 0x0D04u, 0x0CF0u, 0x0D00u}) gl.PixelStorei(p, 0);
    for (const unsigned target : {0x88ECu, 0x88EBu}) gl.BindBuffer(target, 0);
    gl.ActiveTexture(0x84C0);
}

void test_limits(const GlTable& gl) {
    std::vector<uint8_t> px = test_picture(300, 200, 4, 2);
    const Surface src = Surface::memory(px.data(), 300, 200, Format::Rgba8);
    const Effect e = Effect::of({6.0f, 6.0f, Edge::Zero});
    Limits l;
    l.scratch_bytes = size_t{3} << 20;
    l.programs = 2;
    const std::unique_ptr<Gpu> gpu = make_gl(gl, l);
    size_t most = 0;
    for (int i = 0; i < 12; ++i) {
        Image image;
        const Effect one = Effect::of({0.3f + static_cast<float>(i) * 1.7f, 1.0f, i % 2 ? Edge::Zero : Edge::Repeat});
        check(gpu->run(src, {0, 0, 100 + i * 17, 100 + i * 8}, &one, 1, image) == Status::Ok, "blur with a small cache " + std::to_string(i));
        gpu->release(image);
        most = std::max(most, gpu->scratch_bytes());
    }
    check(most <= l.scratch_bytes && most > 0, "scratch textures stay below their limit: " + std::to_string(most));
    // Floats do not fit, 8 bits do
    std::vector<uint8_t> big(700u * 400u * 4u, 255);
    Image whole;
    check(gpu->run(Surface::memory(big.data(), 700, 400, Format::Rgba8), {0, 0, 700, 400}, &e, 1, whole) == Status::Ok || gpu->caps().half_float, "a large picture with little memory");
    gpu->release(whole);
    std::vector<Image> held;
    Status s = Status::Ok;
    while (s == Status::Ok && held.size() < 100) {
        held.emplace_back();
        s = gpu->run(src, {0, 0, 300, 200}, &e, 1, held.back());
    }
    check(s == Status::TooLarge && gpu->scratch_bytes() <= l.scratch_bytes, "results that are held count, too");
    for (Image& i : held) gpu->release(i);
    Image image;
    check(gpu->run(src, {0, 0, 300, 200}, &e, 1, image) == Status::Ok, "and come back");
    gpu->release(image);
    const Blur small{1.0f, 1.0f, Edge::Zero};
    const Effect sharp = Effect::of(small);
    check(gpu->run(src, {0, 0, 1 << 20, 10}, &sharp, 1, image) == Status::TooLarge, "an area wider than a texture");
    check(gpu->run(src, {0, 0, 0, 10}, &sharp, 1, image) == Status::Failed && !image.texture, "an empty area");
    for (int i = 0; i < 70; ++i) gpu->new_frame();
    check(gpu->scratch_bytes() == 0, "what nobody uses is freed");
    gpu->release_all();

    l = Limits{};
    l.frame_work = 300u * 200u * 30u;
    const std::unique_ptr<Gpu> slow = make_gl(gl, l);
    check(slow->run(src, {0, 0, 300, 200}, &sharp, 1, image) == Status::Ok, "within the budget");
    slow->release(image);
    for (int i = 0; i < 3 && s != Status::OverBudget; ++i) s = slow->run(src, {0, 0, 300, 200}, &sharp, 1, image), slow->release(image);
    check(s == Status::OverBudget, "beyond the budget");
    slow->new_frame();
    check(slow->run(src, {0, 0, 300, 200}, &sharp, 1, image) == Status::Ok, "a new frame has a new budget");
    slow->release(image);
    slow->release_all();

    GlTable part = gl;
    part.GenFramebuffers = nullptr;
    check(!make_gl(part), "no backend without framebuffer objects");
}

void test_lost(Context& context, const GlTable& gl, int major, int minor, bool core) {
    std::vector<uint8_t> px = test_picture(80, 60, 4, 2);
    const Plane p = plane_of(px, 80, 60, 4);
    const Surface src = Surface::memory(px.data(), 80, 60, Format::Rgba8);
    std::string why;
    GlTable table = gl;
    static unsigned s_reset = 0;
    table.GetGraphicsResetStatus = []() GFX_GLAPI -> unsigned { return s_reset; };
    const std::unique_ptr<Gpu> gpu = make_gl(table);
    check(through_gpu(*gpu, src, p, {0, 0, 80, 60}, {Effect::of({5.0f, 5.0f, Edge::Zero})}, why) <= 4.0, "before the loss");
    s_reset = 0x8255;
    check(gpu->lost(), "the loss is seen");
    context.close_context();
    gpu->forget();
    s_reset = 0;
    check(context.open_context(major, minor, core), "a new context");
    check(!gpu->lost() && gpu->scratch_bytes() == 0, "nothing is left of the old one");
    check(through_gpu(*gpu, src, p, {0, 0, 80, 60}, {Effect::of({5.0f, 5.0f, Edge::Zero})}, why) <= 4.0, "after the loss " + why);
    gpu->release_all();
}

// In a process of its own, as Mesa reads the version to offer from the environment once
void in_child(const char* title, const char* version, const char* glsl, int major, int minor, bool core) {
    std::fflush(nullptr);
    int fd[2];
    if (pipe(fd) != 0) return;
    const pid_t pid = fork();
    if (pid == 0) {
        close(fd[0]);
        alarm(600);
        g_pass = g_fail = 0;
        if (version) setenv("MESA_GL_VERSION_OVERRIDE", version, 1), setenv("MESA_GLSL_VERSION_OVERRIDE", glsl, 1);
        Egl egl;
        Context context(egl);
        const bool ok = egl.load() && context.open(egl.get_display(nullptr), major, minor, core);
        if (ok) {
            const GlTable gl = load_table(egl);
            for (const bool half : {true, false}) {
                Limits l;
                l.half_float = half;
                const std::unique_ptr<Gpu> gpu = make_gl(gl, l);
                if (!gpu) { check(false, "functions are missing"); break; }
                const Caps& c = gpu->caps();
                check(c.blur, "the test picture: " + gpu->error());
                std::printf("%s: %s, OpenGL %s, %s, test picture %d\n", title, c.renderer.c_str(), c.version.c_str(), c.half_float ? "16 bit floats" : "8 bits", c.blur_error);
                if (half && !c.half_float) { gpu->release_all(); continue; }
                test_pictures(*gpu, gl, half ? 2.0 : 3.0);
                test_graphs(*gpu, half);
                gpu->release_all();
            }
            test_limits(gl);
            test_state(gl);
            const char* text = reinterpret_cast<const char*>(gl.GetString(0x8B8C)); // "3.30" or "1.20 Mesa"
            int high = 0, low = 0;
            const bool read = text && std::sscanf(text, "%d.%d", &high, &low) == 2;
            check(read, "version of GLSL");
            if (read) test_same_source(gl, high * 100 + low >= 330 ? 330 : high * 100 + low >= 130 ? 130 : 120);
            test_lost(context, gl, major, minor, core);
        }
        const int res[3] = {ok, g_pass, g_fail};
        const bool sent = write(fd[1], res, sizeof(res)) == static_cast<ssize_t>(sizeof(res));
        std::fflush(nullptr);
        _exit(sent ? 0 : 1);
    }
    close(fd[1]);
    int res[3] = {0, 0, 0}, status = 0;
    const bool got = read(fd[0], res, sizeof(res)) == static_cast<ssize_t>(sizeof(res));
    close(fd[0]);
    waitpid(pid, &status, 0);
    check(got && WIFEXITED(status) && WEXITSTATUS(status) == 0, std::string(title) + " ended early");
    if (got && !res[0]) ++g_skipped, std::printf("SKIPPED %s: no context\n", title);
    g_pass += res[1];
    g_fail += res[2];
}

} // namespace

int main() {
    if (!getenv("GFX_TEST_CARD")) { // the same everywhere
        setenv("LIBGL_ALWAYS_SOFTWARE", "1", 1);
        setenv("EGL_PLATFORM", "surfaceless", 1);
        const char* mesa = "/usr/share/glvnd/egl_vendor.d/50_mesa.json";
        if (access(mesa, R_OK) == 0) setenv("__EGL_VENDOR_LIBRARY_FILENAMES", mesa, 1);
    }
    test_cpp();
    g_graphs = graph_cases();
    test_graphs_cpp();
    {
        NoGpu none;
        g_collect = true;
        const int pass = g_pass;
        test_pictures(none, {}, 0.0);
        g_pass = pass;
        g_collect = false;
    }
    in_child("2.1", "2.1", "120", 0, 0, false);
    in_child("3.0", "3.0", "130", 0, 0, false);
    in_child("3.3 core", nullptr, nullptr, 3, 3, true);
    in_child("default", nullptr, nullptr, 0, 0, false);
    std::printf("gfx: %d passed, %d failed, %d contexts skipped\n", g_pass, g_fail, g_skipped);
    return g_fail ? 1 : 0;
}
